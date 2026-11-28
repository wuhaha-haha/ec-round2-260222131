/**
 * 控制层：状态机 + 插补 + 限位 + 360° 底座闭环 + 传感器看门狗 + 状态上报
 *
 * 一条时间线（1ms 节拍）：
 *   每 5ms  读 AS5600 -> 底座位置闭环 -> 写底座脉宽
 *   每 20ms 读 MPU6050 -> 俯仰角 + 掉线判定
 *   每 1ms  插补出一拍 -> 钳位 -> 写三个角度舵机
 *   每 25ms 上报 0x10
 *
 * 状态机（T6）：
 *   MANUAL <-> AUTO        模式下发，故障态下拒绝
 *   MANUAL/AUTO -> HOMING  收 0x21=2，回零完成（含底座到位）后回 MANUAL
 *   任意 -> FAULT          急停 0x22=1 / MPU 连续失败 1s / AS5600 连续失败 300ms
 *   FAULT -> MANUAL        只认 0x21=3；传感器类故障在恢复后自动退出
 */
#include "control.h"

#include <string.h>

#include "as5600.h"
#include "base_ctrl.h"
#include "bsp.h"
#include "config.h"
#include "interp.h"
#include "servo_map.h"
#include "tx_ring.h"

static int16_t      s_cmd[JOINT_COUNT];       /* 插补给出的指令角，0.1° */
static int16_t      s_tgt[JOINT_COUNT];       /* 目标角 */
static int16_t      s_meas[JOINT_COUNT];      /* 上报用：能测的用实测，测不了用指令 */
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
static uint8_t  s_hb_seq;
static uint32_t s_next_status_ms;

/* ---------------- 360° 底座 ---------------- */
static as5600_t    s_enc;
static base_ctrl_t s_base;
static int32_t     s_base_angle;      /* 实测，0.1° */
static int32_t     s_base_prev;
static int32_t     s_base_sp_prev;    /* 上一拍设定值，用来算前馈速度 */
static float       s_base_rate;       /* 实测角速度，0.1°/s */
static uint16_t    s_base_us = BASE_STOP_US;
static bool        s_base_settled;
static bool        s_enc_ok;
static uint8_t     s_enc_bad;
static uint8_t     s_enc_good;
static bool        s_fault_from_enc;
static bool        s_enc_required;    /* 开机探测到 AS5600 才要求它必须工作 */
static bool        s_mpu_required;    /* 开机探测到 MPU6050 才要求它必须工作 */
static uint32_t    s_last_base_ms;
static uint32_t    s_last_tick_ms;
static uint32_t    s_runaway_ms;
static uint16_t    s_raw_cnt;
static uint16_t    s_raw_min = 4095u;
static uint16_t    s_raw_max;
static uint32_t    s_sat_ms;
static int32_t     s_timed_est;   /* 无编码器时的角度估算，给状态上报用 */
static int32_t     s_cal_speed = (int32_t)BASE_DEG_PER_SEC;   /* 运行时可调：度/秒 */
static int32_t     s_cal_start = (int32_t)BASE_START_MS;      /* 运行时可调：启动补偿 ms */
static float       s_meas_lpf;
static int8_t      s_base_dir = BASE_DIR;
static uint32_t    s_last_mpu_ms;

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

static void start_homing(void)
{
    for (uint8_t i = 0; i < JOINT_COUNT; i++) {
        /* 底座的角度是相对 zero 的，回零目标就是 0；其它轴回到各自的 zero */
        s_tgt[i] = (g_joint[i].mode == JOINT_CONTINUOUS) ? 0 : g_joint[i].zero;
    }
    interp_plan(&s_ip, s_cmd, s_tgt, 0u, INTERP_S_CURVE);
    s_state = CTRL_HOMING;
}

static uint8_t build_status_bits(uint32_t now)
{
    uint8_t st = 0;
    if (s_state == CTRL_AUTO)   st |= ST_AUTO;
    if (s_state == CTRL_HOMING) st |= ST_HOMING;
    if (s_state == CTRL_FAULT)  st |= ST_FAULT;
    if (interp_running(&s_ip) || !s_base_settled) st |= ST_MOVING;
    if ((s_mpu_required && !s_sensor_ok) || (s_enc_required && !s_enc_ok)) st |= ST_I2C_FAIL;
    /* 只有自动模式才判指令超时：手动模式本来就没有持续指令 */
    if (s_state == CTRL_AUTO &&
        ((now - s_last_target_ms > CMD_TIMEOUT_MS) ||
         (now - s_last_hb_ms > CMD_TIMEOUT_MS))) st |= ST_CMD_TIMEOUT;
    return st;
}

/* ------------------------------------------------------------------ 底座闭环 */

static void base_tick(uint32_t dt_ms)
{
    uint16_t raw;

#if BASE_TIMED_CTRL
    {
        /* 无编码器：回零开关 + 时间推算。见 config.h 的 BASE_TIMED_* */
        static uint8_t  hm_state;     /* 0 未回零 1 找家中 2 就绪 */
        static uint32_t hm_ms;
        static int32_t  est_dd;       /* 估算角度，0.1° */
        static uint32_t mv_ms;
        static uint32_t mv_dur;
        static int8_t   mv_dir;

        /* 急停/故障：立即停转，不再推算 */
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

        if (hm_state != 2u) {
#if BASE_HOME_MODE
            hm_ms += dt_ms;
            if (bsp_home_switch()) {
                est_dd  = 0;
                hm_state = 2u;
                s_base_us = BASE_STOP_US;
                bsp_debug_printf("base homed\r\n");
            } else if (hm_ms >= BASE_HOME_TIMEOUT_MS) {
                est_dd  = 0;
                hm_state = 2u;
                s_base_us = BASE_STOP_US;
                bsp_debug_printf("base home timeout -> 0\r\n");
            } else {
                s_base_us = (uint16_t)(BASE_STOP_US - BASE_TIMED_HOME_US);
            }
#else
            /* 没装开关：上电不动作，认为当前就在 0 位。 */
            est_dd   = 0;
            hm_state = 2u;
            s_base_us = BASE_STOP_US;
            bsp_debug_printf("base zero = power-on position\r\n");
#endif
            s_base_settled = (hm_state == 2u);
            return;
        }

        /* 串口发 z：把当前位置定为零，随时可用 */
        if (bsp_zero_requested()) {
            est_dd = 0;
            bsp_debug_printf("base zero = current\r\n");
        }

        /* 底座只认最终目标（s_tgt），不跟插补的中间值：
         * 插补在慢慢推目标、底座又在按自己节奏点动，两者会互相打架，表现就是乱转。 */
        int32_t sp = s_tgt[JOINT_BASE];
        if (sp < g_joint[JOINT_BASE].angle_min) sp = g_joint[JOINT_BASE].angle_min;
        if (sp > g_joint[JOINT_BASE].angle_max) sp = g_joint[JOINT_BASE].angle_max;
        s_timed_est = est_dd;

        if (mv_ms < mv_dur) {                 /* 正在走 */
            uint32_t before = mv_ms;
            uint32_t eff;

            mv_ms += dt_ms;
            /* 起步 BASE_START_MS 内舵机还在爬速，几乎不转，这段不计入角度 */
            if (before >= (uint32_t)s_cal_start) {
                eff = dt_ms;
            } else if (mv_ms > (uint32_t)s_cal_start) {
                eff = mv_ms - (uint32_t)s_cal_start;
            } else {
                eff = 0u;
            }
            est_dd += mv_dir * (int32_t)(((float)s_cal_speed * 10.0f * (float)eff) / 1000.0f + 0.5f);
            s_base_us = (mv_dir > 0) ? (uint16_t)(BASE_STOP_US + BASE_TIMED_DRIVE_US)
                                     : (uint16_t)(BASE_STOP_US - BASE_TIMED_DRIVE_US);
            s_base_settled = false;
            return;
        }

        s_base_us = BASE_STOP_US;

        int32_t err = sp - est_dd;
        if (err > BASE_TIMED_DEAD || err < -BASE_TIMED_DEAD) {
            int32_t a = (err > 0) ? err : -err;      /* 0.1° */
            if (a > 1200) a = 1200;                  /* 单次最多按 120° 算，超了分批走 */
            mv_dir = (err > 0) ? 1 : -1;
            if (BASE_TIMED_INVERT) mv_dir = (int8_t)-mv_dir;

            /* 用标定速度算时长：a 个 0.1° = a/10 度，
             * 毫秒 = 度 / (°/s) * 1000 = a * 100 / BASE_DEG_PER_SEC。 */
            mv_dur = (uint32_t)((float)a * 100.0f / (float)s_cal_speed) + (uint32_t)s_cal_start;
            if (mv_dur < 20u)   mv_dur = 20u;
            if (mv_dur > 600u)  mv_dur = 600u;   /* 单次最多 600ms，防止估算错误时一路冲到底 */
            mv_ms = 0u;
            s_base_settled = false;
            bsp_debug_printf("base move d=%d dur=%u sp=%ld est=%ld\r\n",
                             (int)mv_dir, (unsigned)mv_dur, (long)sp, (long)est_dd);
        } else {
            s_base_settled = true;
        }
        return;
    }
#endif

    if (bsp_as5600_read(&raw)) {
        s_enc_ok = true;
        s_enc_bad = 0;
        if (s_enc_good < 255u) s_enc_good++;

        s_raw_cnt = raw;
        if (raw < s_raw_min) s_raw_min = raw;
        if (raw > s_raw_max) s_raw_max = raw;

        /* 模拟输出在两端会饱和（接近 3.3V 时 ADC 恒为 4095，≈359.9°）。
         * 这时不要把读数折成 0°，否则闭环以为"到零点了"而突然收手/反向。
         * 饱和期间保持上一次角度，等转出饱和区再继续。 */
        if (raw >= 4085u) {
            /* 饱和：不更新角度，也不更新速度估计 */
            s_sat_ms += dt_ms;
        } else {
            s_sat_ms = 0u;
            s_base_prev  = s_base_angle;
            s_base_angle = as5600_update(&s_enc, raw);

            float rate = (float)(s_base_angle - s_base_prev) * (1000.0f / (float)dt_ms);
            s_base_rate += 0.3f * (rate - s_base_rate);   /* 一阶低通，别让量化噪声进微分项 */
        }

        if (s_fault_from_enc && s_enc_good >= 3u) {      /* 编码器回来 3 拍，自动退出故障 */
            s_fault_from_enc = false;
            s_state          = CTRL_MANUAL;
            s_estop          = false;
            base_ctrl_reset(&s_base, BASE_STOP_US);
        }
    } else {
        s_enc_ok   = false;
        s_enc_good = 0;
        if (s_enc_bad < 255u) s_enc_bad++;
        if (!s_enc_required) {
            /* 没装编码器：底座只输出停转，不把整机拖进故障，其它三轴照常调 */
            s_base_us      = BASE_STOP_US;
            s_base_settled = true;
            base_ctrl_reset(&s_base, BASE_STOP_US);
            return;
        }
        if (!s_estop && s_state != CTRL_FAULT &&
            (uint32_t)s_enc_bad * BASE_LOOP_MS >= BASE_SENSOR_FAULT_MS) {
            s_state          = CTRL_FAULT;               /* 位置反馈没了，底座必须停 */
            s_fault_from_enc = true;
            interp_freeze(&s_ip, s_cmd);
        }
    }

    /* 串口发了 p<脉宽>：强行覆盖。注意要放在读编码器之后，
     * 否则手动模式下 raw 不再更新，就看不到角度变化了。 */
    {
        uint16_t man = bsp_manual_base_pulse();
        if (man != 0u) {
            s_base_us      = man;
            s_base_settled = true;
            return;
        }
    }

    /* 一直待在饱和区（≈359.9°，通常是顶到机械挡块）：停输出，别再较劲。
     * 用手转出来后读数恢复，会自动继续。 */
    if (s_sat_ms >= 800u) {
        s_base_us      = BASE_STOP_US;
        s_base_settled = true;
        base_ctrl_reset(&s_base, BASE_STOP_US);
        return;
    }

    int32_t sp = s_cmd[JOINT_BASE];
    const joint_cfg_t *bcfg = &g_joint[JOINT_BASE];

#if (BASE_DISABLE == 2)
    /* 扫描停转点：每 1.5s 换一档脉宽，串口打印。看到不转的那档就是真 STOP。 */
    {
        static uint32_t acc_ms;
        static uint16_t sweep = 1440u;
        acc_ms += dt_ms;
        if (acc_ms >= 1500u) {
            acc_ms = 0u;
            sweep  = (uint16_t)(sweep + 10u);
            if (sweep > 1560u) sweep = 1440u;
            bsp_debug_printf("sweep stop=%u us\r\n", (unsigned)sweep);
        }
        s_base_us      = sweep;
        s_base_settled = true;
        return;
    }
#endif

    /* 底座有机械限位（转不到 ±180）：先把设定值夹进可用行程，
     * 算误差时**不绕 ±180 的最短路径**——绕过去就撞结构了。 */
    if (sp < bcfg->angle_min) sp = bcfg->angle_min;
    if (sp > bcfg->angle_max) sp = bcfg->angle_max;
    s_cmd[JOINT_BASE] = (int16_t)sp;

    float   ff = (float)(sp - s_base_sp_prev) * (1000.0f / (float)dt_ms);
    s_base_sp_prev = sp;

    if (s_state == CTRL_FAULT || s_estop) {
        s_base_us      = BASE_STOP_US;
        s_base_settled = true;
        base_ctrl_reset(&s_base, BASE_STOP_US);
        return;
    }

#if BASE_DISABLE
    /* 应急：底座完全不闭环，只输出停转，方便手转或先调其它三轴 */
    s_base_us      = BASE_STOP_US;
    s_base_settled = true;
    (void)dt_ms;
    return;
#endif

    /* 实测角低通：磁铁偏心/模拟噪声会让读数抖，直接进误差就会让输出抖 */
    s_meas_lpf += 0.12f * ((float)s_base_angle - s_meas_lpf);

    int32_t err = sp - as5600_wrap180((int32_t)s_meas_lpf - bcfg->zero);
    s_base_settled = (err <= BASE_SETTLE_DD && err >= -BASE_SETTLE_DD);

    /* 跑飞保护：误差连续 1s 大于 90°，说明方向反了或舵机类型不对，
     * 直接停输出并报故障，别让它一直顶着机械限位较劲。 */
    if (err > 2400 || err < -2400) {
        s_runaway_ms += dt_ms;
        if (s_runaway_ms >= 2000u) {
            s_state          = CTRL_FAULT;
            s_fault_from_enc = true;
            s_base_us        = BASE_STOP_US;
            s_base_settled   = true;
            base_ctrl_reset(&s_base, BASE_STOP_US);
            interp_freeze(&s_ip, s_cmd);
            return;
        }
    } else {
        s_runaway_ms = 0;
    }

#if BASE_BURST_CTRL
    /* 点动模式（默认）：走一小段 -> 停 -> 用编码器核对 -> 再走一小段。
     * 每次点动最长 300ms，点完必须停 150ms 重新测，所以物理上不可能连续冲车；
     * 如果发现"点完误差反而变大"，就自动把方向反过来，不需要人工试。 */
    {
        static uint8_t  phase;      /* 0 待命 1 点动中 2 停稳 3 停用 */
        static uint32_t t_ms;
        static int8_t   dir;
        static uint32_t dur_ms;
        static int32_t  err_before;

        int32_t ae = (err < 0) ? -err : err;

        switch (phase) {
        case 0:                                  /* 待命：误差够大才点一下 */
            if (ae > BASE_BURST_DEAD) {
                /* 走这段该用多久：按 25°/s 估算，限幅 60~300ms */
                uint32_t need = (uint32_t)((float)ae * 100.0f / BASE_DEG_PER_SEC);   /* 按标定速度算 */
                if (need < 25u)  need = 25u;
                if (need > 250u) need = 250u;

                dir        = (err > 0) ? 1 : -1;
                dur_ms     = need;
                t_ms       = 0u;
                err_before = err;
                phase      = 1u;
            } else {
                s_base_us = BASE_STOP_US;
                base_ctrl_reset(&s_base, BASE_STOP_US);
            }
            break;

        case 1:                                  /* 点动中：固定方向固定脉宽 */
            t_ms += dt_ms;
            s_base_us = (dir > 0) ? (uint16_t)(BASE_STOP_US + BASE_BURST_DRIVE)
                                  : (uint16_t)(BASE_STOP_US - BASE_BURST_DRIVE);
            if (t_ms >= dur_ms) { phase = 2u; t_ms = 0u; s_base_us = BASE_STOP_US; }
            break;

        case 2:                                  /* 停稳：等它停住再量 */
            s_base_us = BASE_STOP_US;
            t_ms += dt_ms;
            if (t_ms >= BASE_BURST_SETTLE_MS) {
                t_ms = 0u;
                /* 点完误差反而变大 → 方向反了，永久翻一次 */
                if ((ae > (err_before > 0 ? err_before : -err_before)) &&
                    (ae - (err_before > 0 ? err_before : -err_before) > 50)) {
                    s_base_dir = (int8_t)-s_base_dir;
                    bsp_debug_printf("base dir flipped to %d\r\n", (int)s_base_dir);
                }
                phase = 0u;
            }
            break;

        default:
            s_base_us = BASE_STOP_US;
            break;
        }
    }
#elif BASE_SIMPLE_CTRL
    /* 爬行模式：误差大于 5° 就给固定小速度，进 5° 立即停。 */
    {
        int32_t ae = (err < 0) ? -err : err;
        if (ae <= BASE_SIMPLE_DEAD) {
            s_base_us = BASE_STOP_US;
            base_ctrl_reset(&s_base, BASE_STOP_US);
        } else {
            s_base_us = (err > 0)
                        ? (uint16_t)(BASE_STOP_US + BASE_SIMPLE_DRIVE)
                        : (uint16_t)(BASE_STOP_US - BASE_SIMPLE_DRIVE);
        }
    }
#else
    s_base_us = base_ctrl_step(&s_base, err, s_base_rate, ff, (float)dt_ms / 1000.0f);
#endif

if (s_base_dir < 0) {
        /* 方向反了：以 STOP 为中心镜像输出 */
        s_base_us = (uint16_t)((int32_t)BASE_STOP_US -
                               ((int32_t)s_base_us - (int32_t)BASE_STOP_US));
    }
}

#if BASE_AUTOTUNE && !defined(HOST_TEST)
/* 给一档脉宽、等一段时间，返回角度变化了多少（带符号，过 0 点折算） */
static int32_t base_probe_move(uint16_t us, uint32_t wait_ms)
{
    uint16_t r0 = 0, r1 = 0;

    bsp_pwm_set_us(JOINT_BASE, us);
    if (!bsp_as5600_read(&r0)) return 0;

    uint32_t t0 = bsp_millis();
    while ((uint32_t)(bsp_millis() - t0) < wait_ms) { }

    if (!bsp_as5600_read(&r1)) return 0;

    int32_t d = (int32_t)r1 - (int32_t)r0;
    if (d > 2048)  d -= 4096;
    if (d < -2048) d += 4096;
    return d;
}

/* 开机自动找停转点：全量程粗扫一遍，再在最小值附近细扫。
 * 360 舵机的真实停点可能离 1500 很远（±300µs 都有），所以不能只扫中间。 */
static uint16_t base_autotune_stop(void)
{
    uint16_t best      = BASE_STOP_US;
    int32_t  best_move = 0x7FFFFFFF;

    /* 粗扫：1000~2000µs，步长 20µs，每档 120ms */
    for (uint16_t us = 1000u; us <= 2000u; us = (uint16_t)(us + 20u)) {
        int32_t d = base_probe_move(us, 120u);
        if (d < 0) d = -d;
        if (d < best_move) { best_move = d; best = us; }
    }
    bsp_debug_printf("coarse stop=%u us (d=%ld)\r\n", (unsigned)best, (long)best_move);

    /* 细扫：粗扫结果 ±20µs，步长 4µs */
    {
        uint16_t lo = (best >= 20u) ? (uint16_t)(best - 20u) : 1000u;
        uint16_t hi = (best <= 1980u) ? (uint16_t)(best + 20u) : 2000u;
        for (uint16_t us = lo; us <= hi; us = (uint16_t)(us + 4u)) {
            int32_t d = base_probe_move(us, 120u);
            if (d < 0) d = -d;
            if (d < best_move) { best_move = d; best = us; }
        }
    }

    bsp_pwm_set_us(JOINT_BASE, best);
    bsp_debug_printf("auto stop = %u us (delta=%ld)\r\n", (unsigned)best, (long)best_move);
    return best;
}
#endif

/* ------------------------------------------------------------------ 对外接口 */

void ctrl_cmd_mode(uint8_t m)
{
    if (m == MODE_CLEAR) {
        if (s_state != CTRL_FAULT) return;
        s_state          = CTRL_MANUAL;
        s_estop          = false;
        s_fault_from_i2c = false;
        s_fault_from_enc = false;
        s_i2c_failing    = false;
        s_enc_bad        = 0;
        s_ok_streak      = 0;
        s_limit_hit      = false;
        base_ctrl_reset(&s_base, BASE_STOP_US);
        for (uint8_t i = 0; i < JOINT_COUNT; i++) s_tgt[i] = s_cmd[i];
        return;
    }

    if (s_state == CTRL_FAULT) return;                     /* 故障态只认显式复位 */

    switch (m) {
    case MODE_MANUAL: s_state = CTRL_MANUAL; break;
    case MODE_AUTO:   s_state = CTRL_AUTO;   break;
    case MODE_HOMING: start_homing();        break;
    default: break;
    }
}

void ctrl_init(void)
{
    uint32_t now = bsp_millis();

    for (uint8_t i = 0; i < JOINT_COUNT; i++) {
        s_cmd[i]  = (g_joint[i].mode == JOINT_CONTINUOUS) ? 0 : g_joint[i].zero;
        s_tgt[i]  = s_cmd[i];
        s_meas[i] = g_joint[i].zero;
    }
    memset(&s_ip, 0, sizeof(s_ip));

    as5600_init(&s_enc);
    base_ctrl_init(&s_base);
    s_base_us      = BASE_STOP_US;
    s_base_settled = true;
    s_enc_ok       = false;
    s_base_angle   = g_joint[JOINT_BASE].zero;
    s_base_prev    = s_base_angle;
    s_base_sp_prev = s_base_angle;
    s_meas_lpf     = (float)s_base_angle;

#if BASE_ENCODER_AUTODETECT
    {
        uint16_t raw;
        s_enc_required = bsp_as5600_read(&raw);
        if (s_enc_required) {
            /* 开机就拿到绝对角度：不用回零也知道底座在哪 */
            s_base_angle = as5600_update(&s_enc, raw);
            s_base_prev  = s_base_angle;
            s_base_sp_prev = s_base_angle;
    s_meas_lpf     = (float)s_base_angle;
            s_enc_ok     = true;

#if BASE_AUTODIR && !defined(HOST_TEST)
            /* 开机自动判方向（闭环自检，不看绝对值只看趋势）：
             * 1) 给 STOP+120µs 走 300ms，看角度变化 d1；
             * 2) 若 d1 几乎为 0（可能顶在限位上），反向给 STOP-120µs 再试一次；
             * 3) 用变化的方向决定是否镜像输出。两边都不动就保留默认值。 */
            if (g_joint[JOINT_BASE].mode == JOINT_CONTINUOUS) {
                int32_t d = 0;
                uint16_t r0 = 0, r1 = 0;
                uint32_t t0;

                for (uint8_t attempt = 0; attempt < 2u; attempt++) {
                    int16_t off = (attempt == 0) ? 120 : -120;

                    (void)bsp_as5600_read(&r0);
                    bsp_pwm_set_us(JOINT_BASE, (uint16_t)((int32_t)BASE_STOP_US + off));
                    t0 = bsp_millis();
                    while ((uint32_t)(bsp_millis() - t0) < 300u) { }
                    bsp_pwm_set_us(JOINT_BASE, BASE_STOP_US);
                    (void)bsp_as5600_read(&r1);

                    d = (int32_t)r1 - (int32_t)r0;
                    if (d > 2048)  d -= 4096;
                    if (d < -2048) d += 4096;

                    bsp_debug_printf("dir probe %d: off=%d delta=%ld\r\n",
                                     (int)attempt, (int)off, (long)d);
                    if (d > 6 || d < -6) break;      /* 动了，不用再试 */
                }

                if (d > 6)       s_base_dir = 1;     /* 正脉宽 -> 正角度 */
                else if (d < -6) s_base_dir = -1;    /* 正脉宽 -> 负角度，镜像 */
                bsp_debug_printf("base dir = %d\r\n", (int)s_base_dir);
            }
#endif

#if BASE_AUTOTUNE && !defined(HOST_TEST)
            /* 自动找停转点：360 舵机个体差异大，1500 经常不是真停点 */
            if (g_joint[JOINT_BASE].mode == JOINT_CONTINUOUS) {
                uint16_t stop = base_autotune_stop();
                s_base.stop_us = stop;
                s_base_us      = stop;
                s_base_angle   = as5600_update(&s_enc, raw);
                s_base_prev    = s_base_angle;
                s_base_sp_prev = s_base_angle;
    s_meas_lpf     = (float)s_base_angle;
            }
#endif
        }
    }
#else
    s_enc_required = true;
#endif

    /* 上板第一眼就能确认编码器通没通：接好线重新上电，串口会打这一行。
     * 这里不用 %f —— 会把 newlib 的浮点 printf 拉进来，白白多占 3KB Flash。 */
    {
        int32_t a = s_base_angle;
        const char *sign = (a < 0) ? "-" : "";
        if (a < 0) a = -a;
        bsp_debug_printf("as5600  : %s, angle=%s%ld.%ld deg\r\n",
                         BASE_TIMED_CTRL ? "not used (timed mode)" : (s_enc_required ? "present" : "absent"),
                         sign, (long)(a / 10), (long)(a % 10));
    }

    s_state      = CTRL_MANUAL;
    s_pitch      = 0;
    s_mpu_required = MPU_ENABLE ? bsp_mpu_init() : false;      /* 探不到就不看门狗，先让机械臂能玩 */
    s_sensor_ok    = s_mpu_required;
    if (MPU_ENABLE) bsp_debug_printf("mpu6050 : %s\r\n",
                     s_mpu_required ? "present" : "absent (no pitch, no i2c watchdog)");
    s_limit_hit  = false;
    s_estop      = false;
    s_i2c_failing    = false;
    s_fault_from_i2c = false;
    s_fault_from_enc = false;
    s_ok_streak      = 0;
    s_hb_seq         = 0;

    /* 先按零位输出一次，再走一次回零；底座靠 AS5600 直接找到零点，不用限位开关 */
    int16_t probe[4];
    for (uint8_t i = 0; i < JOINT_COUNT; i++) probe[i] = s_cmd[i];
    interp_plan(&s_ip, probe, s_tgt, 0u, INTERP_STEP);
    apply_pwm();

    s_last_target_ms = now;
    s_last_hb_ms     = now;
    s_next_status_ms = now;
    s_last_base_ms   = now;
    s_last_tick_ms   = now;
    s_last_mpu_ms    = now;
    start_homing();
}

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
void ctrl_set_base_cal(int32_t deg_per_sec, int32_t start_ms)
{
    if (deg_per_sec > 20)  s_cal_speed = deg_per_sec;
    if (start_ms >= 0)     s_cal_start = start_ms;
}

void ctrl_get_base_cal(int32_t *speed, int32_t *start_ms)
{
    if (speed)    *speed    = s_cal_speed;
    if (start_ms) *start_ms = s_cal_start;
}

void ctrl_move_base(int16_t deg_dd)
{
    int16_t q[JOINT_COUNT];
    for (uint8_t i = 0; i < JOINT_COUNT; i++) q[i] = s_tgt[i];
    q[JOINT_BASE] = deg_dd;
    ctrl_move_to(q, 600u, INTERP_S_CURVE);
}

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
        s_last_target_ms = now;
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

void ctrl_tick_1ms(void)
{
    uint32_t now = bsp_millis();

    /* 插补按真实经过时间推进：串口阻塞或 I2C 超时会拖慢主循环，
     * 如果还按"每拍 1ms"算，动作会变慢、一顿一顿（就是"便秘"的根源）。 */
    uint32_t step = now - s_last_tick_ms;
    if (step == 0u) return;
    if (step > 20u) step = 20u;          /* 卡太久就截断，别一下跳到目标 */
    s_last_tick_ms = now;

    /* ---- 1. 底座：只有连续旋转舵机才跑闭环；180° 舵机当普通角度轴走 ---- */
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
                s_state          = CTRL_FAULT;             /* 连续 1s 读不到，停输出 */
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
        /* 底座在时间模式下有自己的估算，覆盖插补写进来的中间值 */
        if (g_joint[JOINT_BASE].mode == JOINT_CONTINUOUS) {
            s_cmd[JOINT_BASE] = (int16_t)s_timed_est;
        }

        if (s_state == CTRL_HOMING && !interp_running(&s_ip) && s_base_settled) {
            s_state = CTRL_MANUAL;
        }
    } else {
        interp_freeze(&s_ip, s_cmd);
    }

    /* ---- 4. 写舵机 ---- */
    apply_pwm();

    /* ---- 5. 40Hz 状态上报：能测的报实测 ---- */
    if ((int32_t)(now - s_next_status_ms) >= 0) {
        s_next_status_ms = now + (1000u / STATUS_HZ);
        for (uint8_t i = 0; i < JOINT_COUNT; i++) s_meas[i] = s_cmd[i];
        if (g_joint[JOINT_BASE].mode == JOINT_CONTINUOUS && s_enc_ok) {
            s_meas[JOINT_BASE] = (int16_t)as5600_wrap180(s_base_angle - g_joint[JOINT_BASE].zero);
        }
        uint8_t  out[PROTO_MAX_FRAME];
        uint32_t n = proto_build_status(out, s_meas, s_tgt, s_pitch, build_status_bits(now));
        bsp_link_send(out, (uint16_t)n);
    }

#if DEBUG_BASE_ANGLE
    /* 标定用：每 0.5s 打一行，raw 是磁铁绝对角，rel 是相对 zero 的角度 */
    {
        static uint32_t dbg_ms;
        if ((uint32_t)(now - dbg_ms) >= 500u) {
            dbg_ms = now;
            int32_t rawv = s_base_angle;
            int32_t relv = as5600_wrap180(rawv - g_joint[JOINT_BASE].zero);
            const char *rs = (rawv < 0) ? "-" : "";
            const char *ls = (relv < 0) ? "-" : "";
            int32_t ra = (rawv < 0) ? -rawv : rawv;
            int32_t la = (relv < 0) ? -relv : relv;
            bsp_debug_printf("base raw=%s%ld.%ld rel=%s%ld.%ld adc=%u [%u..%u]\r\n",
                             rs, (long)(ra / 10), (long)(ra % 10),
                             ls, (long)(la / 10), (long)(la % 10),
                             (unsigned)s_raw_cnt,
                             (unsigned)s_raw_min, (unsigned)s_raw_max);
        }
    }
#endif
}

ctrl_state_t ctrl_state(void) { return s_state; }
bool ctrl_limit_hit(void)     { return s_limit_hit; }
