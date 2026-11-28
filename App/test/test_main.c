/**
 * 上板前先把逻辑在 PC 上跑一遍：协议、映射、插补、状态机、看门狗。
 * 编译：cmake -S . -B build && cmake --build build && ./build/test_core
 * 这些用例全绿，才谈得上"上板调波形"。
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "bsp_stub.h"
#include "config.h"
#include "control.h"
#include "interp.h"
#include "protocol.h"
#include "servo_map.h"
#include "tx_ring.h"

static int g_fail = 0;
static int g_check = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        g_check++;                                                           \
        if (!(cond)) {                                                       \
            printf("    FAIL  line %d: %s\n", __LINE__, #cond);              \
            g_fail++;                                                        \
        }                                                                    \
    } while (0)

static int hex2bin(const char *s, uint8_t *out, int max)
{
    int n = 0;
    const char *p = s;
    while (*p != '\0' && n < max) {
        unsigned v;
        if (*p == ' ') { p++; continue; }
        if (sscanf(p, "%2x", &v) != 1) break;
        out[n++] = (uint8_t)v;
        p += 2;
    }
    return n;
}

static int frame_eq(const uint8_t *buf, uint32_t len, const char *hex)
{
    uint8_t exp[64];
    int n = hex2bin(hex, exp, (int)sizeof(exp));
    return ((int)len == n) && memcmp(buf, exp, (size_t)n) == 0;
}

/* ---------------------------------------------------------------- CRC */
static void t_crc(void)
{
    static const uint8_t vec[] = "123456789";
    CHECK(crc8(vec, 9) == 0xF4);                 /* CRC-8/ATM 标准校验值 */
    CHECK(crc8(vec, 0) == 0x00);
    printf("  crc8: poly 0x07 / init 0x00，标准向量 0xF4\n");
}

/* --------------------------------------------------------------- 帧编码 */
static void t_encode(void)
{
    uint8_t f[PROTO_MAX_FRAME];
    uint32_t n;
    int16_t q[4] = { 900, 1400, 1200, 300 };

    n = proto_build_target(f, q, 500, INTERP_S_CURVE);
    CHECK(frame_eq(f, n, "A5 20 0B 84 03 78 05 B0 04 2C 01 F4 01 02 AB"));

    /* 任务书示例帧（pitch 已按勘误修正成 7B 00） */
    n = proto_build_status(f, q, q, 123, 0x01);
    CHECK(frame_eq(f, n, "A5 10 13 84 03 78 05 B0 04 2C 01 84 03 78 05 B0 04 2C 01 7B 00 01 A8"));

    n = proto_build_version(f, 1, 0);
    CHECK(frame_eq(f, n, "A5 24 02 01 00 4B"));

    n = proto_build_heartbeat(f, 5);
    CHECK(n == 5u);
    CHECK(f[0] == 0xA5 && f[1] == 0x23 && f[2] == 1 && f[3] == 5);
    CHECK(f[4] == crc8(f, 4));
}

/* --------------------------------------------------------------- 帧解析 */
static void t_parse(void)
{
    proto_parser_t p;
    proto_msg_t m;
    uint8_t raw[64];
    int n;
    int got = 0;

    proto_parser_reset(&p);
    n = hex2bin("A5 10 13 84 03 78 05 B0 04 2C 01 84 03 78 05 B0 04 2C 01 7B 00 01 A8",
                raw, (int)sizeof(raw));
    for (int i = 0; i < n; i++) {
        if (proto_parser_feed(&p, raw[i], &m)) {
            got++;
            CHECK(m.type == MSG_STATUS);
            CHECK(m.len == 19);
            CHECK(m.payload[0] == 0x84 && m.payload[1] == 0x03);   /* 小端 900 */
            CHECK(m.payload[18] == 0x01);
        }
    }
    CHECK(got == 1);

    /* 帧前塞垃圾：应能重新同步，只捞到一帧 */
    proto_parser_reset(&p);
    got = 0;
    {
        const uint8_t junk[] = { 0x00, 0x11, 0xA5, 0xFF };
        for (size_t i = 0; i < sizeof(junk); i++) {
            if (proto_parser_feed(&p, junk[i], &m)) got++;
        }
        uint8_t good[64];
        int gn = hex2bin("A5 20 0B 84 03 78 05 B0 04 2C 01 F4 01 02 AB", good, 64);
        for (int i = 0; i < gn; i++) {
            if (proto_parser_feed(&p, good[i], &m)) got++;
        }
    }
    CHECK(got == 1);

    /* CRC 错的帧必须整帧丢弃，且不能吞掉后面那帧 */
    proto_parser_reset(&p);
    got = 0;
    {
        uint8_t bad[64], good[64];
        int bn = hex2bin("A5 20 0B 84 03 78 05 B0 04 2C 01 F4 01 02 AB", bad, 64);
        int gn = hex2bin("A5 21 01 02 82", good, 64);
        bad[4] ^= 0x01;                                    /* 弄坏一个载荷字节 */
        for (int i = 0; i < bn; i++) if (proto_parser_feed(&p, bad[i], &m)) got++;
        for (int i = 0; i < gn; i++) if (proto_parser_feed(&p, good[i], &m)) got++;
    }
    CHECK(got == 1);
}

/* ----------------------------------------------------------- 角度/脉宽 */
static void t_servo(void)
{
    const joint_cfg_t *b = &g_joint[JOINT_SHOULDER];
    joint_cfg_t rev = { JOINT_ANGULAR, 2500u, 500u, 0, 1800, 900, 600u };   /* 反向安装 */

    CHECK(servo_pulse(b, b->angle_min) == b->pulse_min_us);
    CHECK(servo_pulse(b, b->angle_max) == b->pulse_max_us);
    CHECK(servo_pulse(b, 900) == 1500u);                   /* 1800 的行程，正中 = 1500µs */

    for (int16_t a = 0; a <= 1800; a += 100) {
        CHECK(servo_angle(b, servo_pulse(b, a)) == a);     /* 一来一回不漂 */
    }

    int16_t over = 2400;
    CHECK(servo_clamp(b, &over) == true);
    CHECK(over == b->angle_max);

    int16_t under = -300;
    CHECK(servo_clamp(b, &under) == true);
    CHECK(under == b->angle_min);

    CHECK(servo_pulse_safe(100) == SERVO_PULSE_MIN_US);
    CHECK(servo_pulse_safe(9999) == SERVO_PULSE_MAX_US);

    CHECK(servo_pulse(&rev, 0) == 2500u);                  /* 反向：0° 对应 2500µs */
    CHECK(servo_pulse(&rev, 1800) == 500u);
}

/* --------------------------------------------------------------- 插补 */
static void t_interp(void)
{
    interp_t ip;
    int16_t from[4] = { 0, 0, 0, 0 };
    int16_t to[4]   = { 300, 300, 300, 300 };
    int16_t out[4]  = { 0, 0, 0, 0 };
    int16_t prev[4] = { 0, 0, 0, 0 };
    uint32_t ticks = 0;
    int16_t max_step = 0;
    int16_t first_step = 0;

    /* 30°、要求 500ms、S 曲线：vmax=60°/s 时最短 525ms，规划器应自动拉长 */
    interp_plan(&ip, from, to, 500, INTERP_S_CURVE);
    CHECK(ip.dur_ms >= 525u);
    CHECK(interp_running(&ip) == true);

    while (interp_running(&ip)) {
        interp_step(&ip, 1, out);
        ticks++;
        for (int i = 0; i < 4; i++) {
            CHECK(out[i] >= prev[i]);                       /* 单调，不往回走 */
            CHECK(out[i] <= to[i]);                         /* 不超调 */
            int16_t d = (int16_t)(out[i] - prev[i]);
            if (d > max_step) max_step = d;
            if (ticks == 1) first_step = d;
            prev[i] = out[i];
        }
        CHECK(out[0] == out[1] && out[1] == out[2] && out[2] == out[3]);  /* 四轴同步 */
        if (ticks > 5000) break;
    }
    CHECK(ticks >= 500u && ticks <= 700u);
    CHECK(prev[0] == 300);
    CHECK(max_step <= 1);                                   /* 60°/s = 0.6 单位/ms，取整后 ≤1 */
    CHECK(first_step <= 1);                                 /* 软起步，没有第一拍就冲出去 */

    /* 阶跃：一拍到位 */
    interp_plan(&ip, from, to, 0, INTERP_STEP);
    CHECK(interp_running(&ip) == false);
    interp_step(&ip, 1, out);
    CHECK(out[0] == 300 && out[3] == 300);

    /* 冻结：急停后必须原地不动 */
    interp_plan(&ip, from, to, 0, INTERP_S_CURVE);
    interp_step(&ip, 60, out);
    int16_t held = out[0];
    CHECK(held > 0 && held < 300);
    interp_freeze(&ip, out);
    for (int i = 0; i < 50; i++) interp_step(&ip, 1, out);
    CHECK(out[0] == held);
}

/* ------------------------------------------------------------ 发送缓冲 */
static void t_ring(void)
{
    tx_ring_t r;
    uint8_t in[600];
    uint8_t out[600];

    tx_ring_init(&r);
    for (int i = 0; i < 600; i++) in[i] = (uint8_t)i;
    CHECK(tx_ring_push(&r, in, 600) == false);              /* 溢出过，返回值要能看出来 */
    CHECK(tx_ring_dropped(&r) == 600u - TX_RING_SIZE);
    CHECK(tx_ring_count(&r) == TX_RING_SIZE);
    CHECK(tx_ring_pop(&r, out, 600) == TX_RING_SIZE);
    CHECK(out[TX_RING_SIZE - 1] == in[599]);                /* 保新丢旧 */
    CHECK(tx_ring_count(&r) == 0);
}

/* --------------------------------------------------------------- 控制层 */
static void feed(uint8_t *frame, uint32_t n)
{
    proto_parser_t p;
    proto_msg_t m;
    proto_parser_reset(&p);
    for (uint32_t i = 0; i < n; i++) {
        if (proto_parser_feed(&p, frame[i], &m)) ctrl_on_frame(&m);
    }
}

static int count_status_frames(void)
{
    proto_parser_t p;
    proto_msg_t m;
    int cnt = 0;
    proto_parser_reset(&p);
    for (uint32_t i = 0; i < g_usb_len; i++) {
        if (proto_parser_feed(&p, g_usb_buf[i], &m) && m.type == MSG_STATUS) cnt++;
    }
    return cnt;
}

static uint8_t last_status_bits(void)
{
    proto_parser_t p;
    proto_msg_t m;
    uint8_t bits = 0;
    proto_parser_reset(&p);
    for (uint32_t i = 0; i < g_usb_len; i++) {
        if (proto_parser_feed(&p, g_usb_buf[i], &m) && m.type == MSG_STATUS) bits = m.payload[18];
    }
    return bits;
}

static int16_t last_status_qact(uint8_t idx)
{
    proto_parser_t p;
    proto_msg_t m;
    int16_t v = 0;
    proto_parser_reset(&p);
    for (uint32_t i = 0; i < g_usb_len; i++) {
        if (proto_parser_feed(&p, g_usb_buf[i], &m) && m.type == MSG_STATUS) {
            v = (int16_t)((uint16_t)m.payload[2u * idx] |
                          ((uint16_t)m.payload[2u * idx + 1u] << 8));
        }
    }
    return v;
}

static void t_control(void)
{
    uint8_t f[PROTO_MAX_FRAME];
    uint32_t n;
    int16_t q[4] = { 0, 1200, 900, 0 };
    const uint8_t SH = JOINT_SHOULDER;

    stub_reset();
    g_enc_raw = 1024;                                        /* AS5600 读数 ≈ 90° */
    ctrl_init();
    stub_run_ms(60);
    CHECK(ctrl_state() == CTRL_MANUAL);                      /* 上电回零做完就回手动 */
    CHECK(g_pulses[SH] == servo_pulse(&g_joint[SH], g_joint[SH].zero));
    /* 底座：无编码器时按时间推算，这里只查它没乱动 */
    CHECK(g_pulses[JOINT_BASE] <= BASE_STOP_US + BASE_TIMED_DRIVE_US);
    CHECK(last_status_qact(JOINT_BASE) == 0);

    /* 目标角度 -> 应移动到对应脉宽 */
    n = proto_build_target(f, q, 300, INTERP_S_CURVE);
    feed(f, n);
    stub_run_ms(700);                                        /* 300ms 请求会被限速拉长到 525ms */
    CHECK(g_pulses[SH] == servo_pulse(&g_joint[SH], 1200));
    CHECK(count_status_frames() >= 20);                      /* 700ms / 25ms */
    CHECK((last_status_bits() & ST_FAULT) == 0);

    /* 越界目标必须钳位，不输出超程脉宽 */
    q[1] = 3000;
    n = proto_build_target(f, q, 200, INTERP_S_CURVE);
    feed(f, n);
    stub_run_ms(1300);
    CHECK(ctrl_limit_hit() == true);
    CHECK(g_pulses[SH] <= SERVO_PULSE_MAX_US);
    CHECK(g_pulses[SH] == servo_pulse(&g_joint[SH], g_joint[SH].angle_max));

    /* 急停：脉宽立刻冻结，且只认 0x21=3 复位 */
    {
        uint8_t stop[64];
        int sn = hex2bin("A5 22 01 01 36", stop, 64);
        uint16_t held = g_pulses[SH];
        feed(stop, (uint32_t)sn);
        CHECK(ctrl_state() == CTRL_FAULT);
        stub_run_ms(200);
        CHECK(g_pulses[SH] == held);
        CHECK(g_pulses[JOINT_BASE] == BASE_STOP_US);         /* 底座同时刹住 */

        q[1] = 900;
        n = proto_build_target(f, q, 200, INTERP_S_CURVE);
        feed(f, n);                                          /* 故障态里目标应被忽略 */
        stub_run_ms(200);
        CHECK(g_pulses[SH] == held);
        CHECK((last_status_bits() & ST_FAULT) != 0);

        n = proto_build_mode(f, MODE_CLEAR);
        feed(f, n);
        CHECK(ctrl_state() == CTRL_MANUAL);
        stub_run_ms(60);                                     /* 让重建的状态帧发出来 */
        CHECK((last_status_bits() & ST_FAULT) == 0);
    }

#if FAULT_ENABLE
    /* MPU 掉线：1s 内必须停输出并进故障；恢复后自动回到手动 */
    {
        uint16_t held;
        g_mpu_ok = false;
        stub_run_ms(1800);
        CHECK(ctrl_state() == CTRL_FAULT);
        CHECK((last_status_bits() & ST_FAULT) != 0);
        CHECK((last_status_bits() & ST_I2C_FAIL) != 0);
        held = g_pulses[SH];
        stub_run_ms(100);
        CHECK(g_pulses[SH] == held);                         /* 停输出 */

        g_mpu_ok = true;
        stub_run_ms(400);
        CHECK(ctrl_state() == CTRL_MANUAL);                  /* 重新接入可恢复 */
        CHECK((last_status_bits() & ST_FAULT) == 0);
    }
#endif

}

/* --------------------------------------------------------- AS5600 展开 */

/* ------------------------------------------- 没装编码器时也不能拖垮整机 */
static void t_no_mpu(void)
{
    /* 1. 开机没探测到 AS5600：不进故障，底座只停转，上报照常 */
    stub_reset();
    ctrl_init();
    stub_run_ms(500);
    CHECK(ctrl_state() == CTRL_MANUAL);
    CHECK((last_status_bits() & ST_FAULT) == 0);
    CHECK(g_pulses[JOINT_BASE] == BASE_STOP_US);
    CHECK(last_status_qact(JOINT_BASE) == 0);              /* 没编码器时上报指令值（底座相对角 0） */

    /* 4. 开机就没有 MPU6050：也不能进故障，机械臂要能动 */
    stub_reset();
    g_mpu_ok = false;
    ctrl_init();
    {
        int16_t q[4] = { 0, 1200, 900, 0 };
        uint8_t f[PROTO_MAX_FRAME];
        uint32_t n = proto_build_target(f, q, 300, INTERP_S_CURVE);
        stub_run_ms(100);
        feed(f, n);
        stub_run_ms(700);
    }
    CHECK(ctrl_state() != CTRL_FAULT);
    CHECK((last_status_bits() & ST_FAULT) == 0);
    CHECK(g_pulses[JOINT_SHOULDER] == servo_pulse(&g_joint[JOINT_SHOULDER], 1200));
}

int main(void)
{
    printf("== CVIR 电控二轮 · 核心逻辑自测 ==\n");
    t_crc();
    t_encode();
    t_parse();
    t_servo();
    t_interp();
    t_ring();
    t_control();
    t_no_mpu();

    printf("\n检查项 %d 个，失败 %d 个 -> %s\n", g_check, g_fail, g_fail ? "不通过" : "全部通过");
    return g_fail ? 1 : 0;
}