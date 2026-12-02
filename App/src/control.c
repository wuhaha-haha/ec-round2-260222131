/**
 * 控制层：状态机 + 多轴同步插补 + 限位 + 底座定位 + 传感器看门狗 + 状态上报
 *
 * 一条时间线：
 *   每 5ms  底座：按"目标角 - 估算角"算时长，驱动一段再停（时间推算，无编码器）
 *   每 20ms 读 MPU6050 -> 俯仰角 + 掉线判定
 *   每 1ms  插补出一拍 -> 钳位 -> 写三个角度舵机
 *   每 25ms 上报 0x10（40Hz）
 *
 * 底座为什么不用编码器：360° 连续舵机的模拟磁编码器在本机只用到 ADC 半量程、
 * 静止读数抖 ±3°（大于死区）、跨零点饱和，闭环会持续摆动或误判到达。
 * 改成时间推算后不摆不冲，代价是误差会累积、换电池要重新标速度（串口 v/k 可在线改）。
 *
 * 状态机：
 *   MANUAL <-> AUTO        模式下发，故障态下拒绝
 *   MANUAL/AUTO -> HOMING  收 0x21=2，回零完成后回 MANUAL
 *   任意 -> FAULT          急停 0x22=1 / MPU 连续 1.5s 读不到
 *   FAULT -> MANUAL        只认 0x21=3；I2C 类故障在恢复后自动退出
 */
#include "control.h"

#include <string.h>

#include "bsp.h"
#include "config.h"
#include "interp.h"
#include "servo_map.h"

static int16_t      s_cmd[JOINT_COUNT];       /* 插补给出的指令角，0.1° */
static int16_t      s_tgt[JOINT_COUNT];       /* 目标角 */
static int16_t      s_meas[JOINT_COUNT];      /* 上报用 */
static interp_t     s_ip;
static ctrl_state_t s_state;
static int16_t      s_pitch;
static bool         s_sensor_ok;
static bool         s_limit_hit;

static uint32_t s_last_target_ms;
static uint32_t s_last_hb_ms;

static bool     s_i2c_failing;
static uint32_t s_i2c_fail_ms;
static uint8_t  s_ok_streak;
static bool     s_fault_from_i2c;

static bool     s_estop;
static bool     s_auto_got_target;
static uint8_t  s_hb_seq;
static uint32_t s_next_status_ms;

/* ---------------- 底座（时间推算） ---------------- */
static uint16_t s_base_us = BASE_STOP_US;     /* 当前底座脉宽 */
static bool     s_base_settled = true;        /* 底座是否已到位 */
static int32_t  s_base_est;                   /* 估算角度，0.1° */
static int32_t  s_cal_speed = (int32_t)BASE_DEG_PER_SEC;   /* 运行时可调：°/s */
static int32_t  s_cal_start = (int32_t)BASE_START_MS;      /* 运行时可调：启动补偿 ms */

static uint32_t s_last_base_ms;
static uint32_t s_last_tick_ms;
static uint32_t s_last_mpu_ms;
static bool     s_mpu_required;

/* 用途：把四路当前脉宽/角度写进 TIM2 比较寄存器 */
static void apply_pwm(void)
{
    for (uint8_t i = 0; i < JOINT_COUNT; i++) {
        if (g_joint[i].mode == JOINT_CONTINUOUS) {
            bsp_pwm_set_us(i, s_base_us);
        } else {
            bsp_pwm_set_us(i, servo_pulse(&g_joint[i], s_cmd[i]));
        }
    }
}

/* 用途：规划回零：底座回 0°，其余轴回各自 zero */
static void start_homing(void)
{
    for (uint8_t i = 0; i < JOINT_COUNT; i++) {
        /* 底座的角度是相对 zero 的，回零目标就是 0；其它轴回到各自的 zero */
        s_tgt[i] = (g_joint[i].mode == JOINT_CONTINUOUS) ? 0 : g_joint[i].zero;
    }
    interp_plan(&s_ip, s_cmd, s_tgt, 0u, INTERP_S_CURVE);
    s_state = CTRL_HOMING;
}

/* 用途：组装 0x10 状态帧的状态位 */
static uint8_t build_status_bits(uint32_t now)
{
    uint8_t st = 0;
    if (s_state == CTRL_AUTO)   st |= ST_AUTO;
    if (s_state == CTRL_HOMING) st |= ST_HOMING;
    if (s_state == CTRL_FAULT)  st |= ST_FAULT;
    if (interp_running(&s_ip) || !s_base_settled) st |= ST_MOVING;
    if (s_mpu_required && !s_sensor_ok) st |= ST_I2C_FAIL;
    /* 只有自动模式才判指令超时：手动模式本来就没有持续指令 */
    /* 只有自动模式且发过目标之后才判超时 */
    if (s_state == CTRL_AUTO && s_auto_got_target &&
        ((now - s_last_target_ms > CMD_TIMEOUT_MS) ||
         (now - s_last_hb_ms > CMD_TIMEOUT_MS))) st |= ST_CMD_TIMEOUT;
    return st;
}

/* ------------------------------------------------------------------ 底座定位 */

/* 用途：底座时间推算：算误差、走一段、累加估算角 */
static void base_tick(uint32_t dt_ms)
{
    static uint32_t mv_ms;      /* 本次动作已驱动的时间 */
    static uint32_t mv_dur;     /* 本次动作的总时长 */
    static int8_t   mv_dir;     /* 方向 */

    /* 急停/故障：立即停转 */
    if (s_state == CTRL_FAULT || s_estop) {
        s_base_us      = BASE_STOP_US;
        s_base_settled = true;
        return;
    }

    /* 串口 p<脉宽>：手动强控，优先于一切（标定速度、找位置都用它） */
    {
        uint16_t man = bsp_manual_base_pulse();
        if (man != 0u) {
            s_base_us      = man;
            s_base_settled = true;
            return;
        }
    }

    /* 串口 z：把当前位置定为零 */
    if (bsp_zero_requested()) {
        s_base_est = 0;
        bsp_debug_printf("base zero = current\r\n");
    }

    /* 只认最终目标（s_tgt），不跟插补的中间值：
     * 插补在慢慢推目标、底座又按自己节奏点动，两者会互相打架。 */
    int32_t sp = s_tgt[JOINT_BASE];
    if (sp < g_joint[JOINT_BASE].angle_min) sp = g_joint[JOINT_BASE].angle_min;
    if (sp > g_joint[JOINT_BASE].angle_max) sp = g_joint[JOINT_BASE].angle_max;

    if (mv_ms < mv_dur) {                     /* 正在走 */
        uint32_t before = mv_ms;
        uint32_t eff;

        mv_ms += dt_ms;
        /* 起步 s_cal_start 内舵机还在爬速，几乎不转，这段不计入角度 */
        if (before >= (uint32_t)s_cal_start) {
            eff = dt_ms;
        } else if (mv_ms > (uint32_t)s_cal_start) {
            eff = mv_ms - (uint32_t)s_cal_start;
        } else {
            eff = 0u;
        }
        s_base_est += mv_dir * (int32_t)(((float)s_cal_speed * 10.0f * (float)eff) / 1000.0f + 0.5f);

        s_base_us = (mv_dir > 0) ? (uint16_t)(BASE_STOP_US + BASE_TIMED_DRIVE_US)
                                 : (uint16_t)(BASE_STOP_US - BASE_TIMED_DRIVE_US);
        s_base_settled = false;
        return;
    }

    s_base_us = BASE_STOP_US;

    {
        int32_t err = sp - s_base_est;
        if (err > BASE_TIMED_DEAD || err < -BASE_TIMED_DEAD) {
            int32_t a = (err > 0) ? err : -err;      /* 0.1° */
            if (a > 1200) a = 1200;                  /* 单次最多按 120° 算，超了分批走 */

            mv_dir  = (err > 0) ? 1 : -1;
            mv_dur  = (uint32_t)((float)a * 100.0f / (float)s_cal_speed) + (uint32_t)s_cal_start;
            if (mv_dur < 20u)  mv_dur = 20u;
            if (mv_dur > 600u) mv_dur = 600u;        /* 估算错了也只走一段 */
            mv_ms   = 0u;
            s_base_settled = false;
        } else {
            s_base_settled = true;
        }
    }
}

/* ------------------------------------------------------------------ 对外接口 */

/* 用途：模式切换入口（手动/自动/回零/清故障） */
void ctrl_cmd_mode(uint8_t m)
{
    if (m == MODE_CLEAR) {
        if (s_state != CTRL_FAULT) return;
        s_state          = CTRL_MANUAL;
        s_estop          = false;
        s_fault_from_i2c = false;
        s_i2c_failing    = false;
        s_ok_streak      = 0;
        s_limit_hit      = false;
        for (uint8_t i = 0; i < JOINT_COUNT; i++) s_tgt[i] = s_cmd[i];
        return;
    }

    if (s_state == CTRL_FAULT) return;                     /* 故障态只认显式复位 */

    switch (m) {
    case MODE_MANUAL: s_state = CTRL_MANUAL; break;
    case MODE_AUTO:
        s_state = CTRL_AUTO;
        s_auto_got_target = false;
        s_last_target_ms  = bsp_millis();
        s_last_hb_ms      = bsp_millis();
        break;
    case MODE_HOMING: start_homing();        break;
    default: break;
    }
}

/* 用途：上电初始化：定零、探测 MPU、清状态 */
void ctrl_init(void)
{
    uint32_t now = bsp_millis();

    for (uint8_t i = 0; i < JOINT_COUNT; i++) {
        s_cmd[i]  = (g_joint[i].mode == JOINT_CONTINUOUS) ? 0 : g_joint[i].zero;
        s_tgt[i]  = s_cmd[i];
        s_meas[i] = s_cmd[i];
    }
    memset(&s_ip, 0, sizeof(s_ip));

    s_base_us      = BASE_STOP_US;
    s_base_settled = true;
#if BASE_AUTOZERO_BOOT
    /* 上电自动定零：把当前姿态当作 0°，等价于开机就发了一次 z */
    s_base_est = 0;
    bsp_debug_printf("base auto-zero at boot (power-on position = 0)\r\n");
#else
    s_base_est = 0;
    bsp_debug_printf("base zero = power-on position (send 'z' to re-zero)\r\n");
#endif

    s_state        = CTRL_MANUAL;
    s_pitch        = 0;
    s_mpu_required = MPU_ENABLE ? bsp_mpu_init() : false;   /* 探不到就不看门狗 */
    s_sensor_ok    = s_mpu_required;
    if (MPU_ENABLE) {
        bsp_debug_printf("mpu6050 : %s\r\n",
                         s_mpu_required ? "present" : "absent (no pitch, no i2c watchdog)");
    }
    s_limit_hit      = false;
    s_estop          = false;
    s_i2c_failing    = false;
    s_fault_from_i2c = false;
    s_ok_streak      = 0;
    s_hb_seq         = 0;

    apply_pwm();

    s_last_target_ms = now;
    s_last_hb_ms     = now;
    s_next_status_ms = now;
    s_last_base_ms   = now;
    s_last_tick_ms   = now;
    s_last_mpu_ms    = now;
    start_homing();
}

/* 用途：收到目标：钳位后交给插补规划 */
void ctrl_move_to(const int16_t q[4], uint16_t dur_ms, uint8_t profile)
{
    if (s_state == CTRL_FAULT || s_estop) return;          /* 故障态只认显式复位 */

    for (uint8_t i = 0; i < JOINT_COUNT; i++) {
        int16_t a = q[i];
        if (g_joint[i].mode == JOINT_ANGULAR && servo_clamp(&g_joint[i], &a)) {
            s_limit_hit = true;                            /* 越界钳位，T3 判据 */
        }
        s_tgt[i] = a;
    }
    if (profile > INTERP_S_CURVE) profile = INTERP_S_CURVE;
    interp_plan(&s_ip, s_cmd, s_tgt, dur_ms, profile);
}

/* 用途：在线修改底座速度与启动补偿 */
void ctrl_set_base_cal(int32_t deg_per_sec, int32_t start_ms)
{
    if (deg_per_sec > 20) s_cal_speed = deg_per_sec;
    if (start_ms >= 0)    s_cal_start = start_ms;
}

/* 用途：读回当前底座标定值 */
void ctrl_get_base_cal(int32_t *speed, int32_t *start_ms)
{
    if (speed)    *speed    = s_cal_speed;
    if (start_ms) *start_ms = s_cal_start;
}

/* 用途：只动底座（串口 b 命令使用） */
void ctrl_move_base(int16_t deg_dd)
{
    int16_t q[JOINT_COUNT];
    for (uint8_t i = 0; i < JOINT_COUNT; i++) q[i] = s_tgt[i];
    q[JOINT_BASE] = deg_dd;
    ctrl_move_to(q, 600u, INTERP_S_CURVE);
}

/* 用途：协议帧总入口，按类型分发处理 */
void ctrl_on_frame(const proto_msg_t *msg)
{
    uint32_t now = bsp_millis();
    uint8_t  out[PROTO_MAX_FRAME];

    switch (msg->type) {
    case MSG_TARGET: {
        int16_t  q[4];
        uint16_t dur;
        uint8_t  prof;
        if (!proto_parse_target(msg, q, &dur, &prof)) return;
        s_last_target_ms  = now;
        s_auto_got_target = true;
        ctrl_move_to(q, dur, prof);
        break;
    }

    case MSG_MODE:
        if (msg->len < 1u) return;
        ctrl_cmd_mode(msg->payload[0]);
        break;

    case MSG_ESTOP:
        if (msg->len >= 1u && msg->payload[0] == 1u) {
            s_estop   = true;
            s_state   = CTRL_FAULT;
            s_base_us = BASE_STOP_US;                      /* 底座立刻刹住 */
            interp_freeze(&s_ip, s_cmd);
            apply_pwm();
        }
        break;

    case MSG_HEARTBEAT:
        s_last_hb_ms = now;
        if (msg->len >= 1u) {
            uint32_t n = proto_build_heartbeat(out, msg->payload[0]);   /* 原样回发 */
            bsp_link_send(out, (uint16_t)n);
        }
        break;

    case MSG_VERSION: {
        uint32_t n = proto_build_version(out, 1u, 0u);
        bsp_link_send(out, (uint16_t)n);
        break;
    }

    default:
        break;
    }
}

/* 用途：1ms 主节拍：底座、MPU、插补、写舵机、上报 */
void ctrl_tick_1ms(void)
{
    uint32_t now = bsp_millis();

    /* 插补按真实经过时间推进：串口阻塞或 I2C 超时会拖慢主循环，
     * 如果还按"每拍 1ms"算，动作会变慢、一顿一顿。 */
    uint32_t step = now - s_last_tick_ms;
    if (step == 0u) return;
    if (step > 20u) step = 20u;          /* 卡太久就截断，别一下跳到目标 */
    s_last_tick_ms = now;

    /* ---- 1. 底座：只有连续旋转舵机才跑时间推算，角度舵机当普通轴走 ---- */
    uint32_t dt = now - s_last_base_ms;
    if (dt >= BASE_LOOP_MS) {
        s_last_base_ms = now;
        if (g_joint[JOINT_BASE].mode == JOINT_CONTINUOUS) {
            base_tick(dt);
        }
    }

    /* ---- 2. MPU6050：20ms 采一次，带超时和恢复判定 ---- */
    if (MPU_ENABLE && s_mpu_required && (uint32_t)(now - s_last_mpu_ms) >= SENSOR_PERIOD_MS) {
        s_last_mpu_ms = now;
        int16_t p;
        if (bsp_mpu_read_pitch(&p)) {
            s_pitch     = p;
            s_sensor_ok = true;
            if (s_ok_streak < 255u) s_ok_streak++;
            if (s_i2c_failing) s_i2c_failing = false;
            if (s_fault_from_i2c &&
                (uint32_t)s_ok_streak * SENSOR_PERIOD_MS >= I2C_RECOVER_MS) {
                s_fault_from_i2c = false;
                s_estop          = false;
                s_state          = CTRL_MANUAL;
            }
        } else {
            s_sensor_ok = false;
            s_ok_streak = 0;
            if (!s_i2c_failing) {
                s_i2c_failing = true;
                s_i2c_fail_ms = now;
            } else if (FAULT_ENABLE && !s_estop &&
                       (uint32_t)(now - s_i2c_fail_ms) >= I2C_FAULT_MS &&
                       s_state != CTRL_FAULT) {
                s_state          = CTRL_FAULT;             /* 连续读不到，停输出 */
                s_fault_from_i2c = true;
                interp_freeze(&s_ip, s_cmd);
            }
        }
    }

    /* ---- 3. 插补 + 限位 ---- */
    if (s_state != CTRL_FAULT && !s_estop) {
        interp_step(&s_ip, step, s_cmd);
        for (uint8_t i = 0; i < JOINT_COUNT; i++) {
            if (g_joint[i].mode == JOINT_ANGULAR && servo_clamp(&g_joint[i], &s_cmd[i])) {
                s_limit_hit = true;
            }
        }
        /* 底座有自己的估算，不用插补的中间值 */
        if (g_joint[JOINT_BASE].mode == JOINT_CONTINUOUS) {
            s_cmd[JOINT_BASE] = (int16_t)s_base_est;
        }

        if (s_state == CTRL_HOMING && !interp_running(&s_ip) && s_base_settled) {
            s_state = CTRL_MANUAL;
        }
    } else {
        interp_freeze(&s_ip, s_cmd);
    }

    /* ---- 状态变化日志：按键切模式、进故障都能在串口看到 ---- */
    {
        static ctrl_state_t last_state;
        if (s_state != last_state) {
            static const char *nm[] = { "MANUAL", "AUTO", "HOMING", "FAULT" };
            last_state = s_state;
            bsp_debug_printf("state -> %s\r\n", nm[(uint8_t)s_state & 3u]);
        }
    }

    /* ---- 4. 写舵机 ---- */
    apply_pwm();

    /* ---- 5. 40Hz 状态上报 ---- */
    if ((int32_t)(now - s_next_status_ms) >= 0) {
        s_next_status_ms = now + (1000u / STATUS_HZ);
        for (uint8_t i = 0; i < JOINT_COUNT; i++) s_meas[i] = s_cmd[i];
        uint8_t  out[PROTO_MAX_FRAME];
        uint32_t n = proto_build_status(out, s_meas, s_tgt, s_pitch, build_status_bits(now));
        bsp_link_send(out, (uint16_t)n);
    }
}

/* 用途：查询当前状态机状态 */
ctrl_state_t ctrl_state(void) { return s_state; }
/* 用途：查询是否发生过软限位钳位 */
bool ctrl_limit_hit(void)     { return s_limit_hit; }