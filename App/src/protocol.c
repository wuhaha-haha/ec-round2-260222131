#include "protocol.h"

#include <string.h>

/* 用途：CRC8 校验（poly 0x07，init 0x00） */
uint8_t crc8(const uint8_t *buf, uint32_t len)
{
    uint8_t crc = 0x00u;                  /* poly 0x07, init 0x00, 不反射, 输出不异或 */
    while (len--) {
        crc ^= *buf++;
        for (uint8_t i = 0; i < 8u; i++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* 用途：按小端写入 int16 */
static void put_i16(uint8_t *p, int16_t v)
{
    p[0] = (uint8_t)((uint16_t)v & 0xFFu);
    p[1] = (uint8_t)(((uint16_t)v >> 8) & 0xFFu);
}

/* 用途：按小端读取 int16 */
static int16_t get_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* 用途：组一帧：头 + 类型 + 长度 + 载荷 + CRC */
uint32_t proto_build(uint8_t *out, uint8_t type, const uint8_t *payload, uint8_t len)
{
    out[0] = PROTO_HEAD;
    out[1] = type;
    out[2] = len;
    if (len) memcpy(&out[3], payload, len);
    out[3 + len] = crc8(out, (uint32_t)3u + len);
    return (uint32_t)3u + len + 1u;
}

/* 用途：组 0x10 状态帧（19 字节） */
uint32_t proto_build_status(uint8_t *out, const int16_t q_act[4], const int16_t q_tgt[4],
                            int16_t pitch_dd, uint8_t status)
{
    uint8_t p[19];
    for (uint8_t i = 0; i < 4u; i++) put_i16(&p[2u * i], q_act[i]);
    for (uint8_t i = 0; i < 4u; i++) put_i16(&p[8u + 2u * i], q_tgt[i]);
    put_i16(&p[16], pitch_dd);
    p[18] = status;
    return proto_build(out, MSG_STATUS, p, (uint8_t)sizeof(p));
}

/* 用途：组 0x20 目标帧（11 字节） */
uint32_t proto_build_target(uint8_t *out, const int16_t q[4], uint16_t dur_ms, uint8_t profile)
{
    uint8_t p[11];
    for (uint8_t i = 0; i < 4u; i++) put_i16(&p[2u * i], q[i]);
    p[8]  = (uint8_t)(dur_ms & 0xFFu);
    p[9]  = (uint8_t)((dur_ms >> 8) & 0xFFu);
    p[10] = profile;
    return proto_build(out, MSG_TARGET, p, (uint8_t)sizeof(p));
}

/* 用途：组 0x24 版本帧 */
uint32_t proto_build_version(uint8_t *out, uint8_t major, uint8_t minor)
{
    uint8_t p[2] = { major, minor };
    return proto_build(out, MSG_VERSION, p, 2u);
}

/* 用途：组 0x23 心跳帧 */
uint32_t proto_build_heartbeat(uint8_t *out, uint8_t seq)
{
    return proto_build(out, MSG_HEARTBEAT, &seq, 1u);
}

/* 用途：组 0x21 模式帧 */
uint32_t proto_build_mode(uint8_t *out, uint8_t mode)
{
    return proto_build(out, MSG_MODE, &mode, 1u);
}

/* 用途：组 0x22 急停帧 */
uint32_t proto_build_estop(uint8_t *out)
{
    const uint8_t one = 1u;
    return proto_build(out, MSG_ESTOP, &one, 1u);
}

/* 用途：复位接收解析器状态 */
void proto_parser_reset(proto_parser_t *p)
{
    p->n    = 0;
    p->need = 0;
}

/* 用途：逐字节喂入，凑满一帧返回 true */
bool proto_parser_feed(proto_parser_t *p, uint8_t byte, proto_msg_t *msg)
{
    if (p->n == 0u) {
        if (byte != PROTO_HEAD) return false;      /* 没对上帧头就丢，天然能重同步 */
        p->buf[p->n++] = byte;
        return false;
    }

    if (p->n == 2u) {                              /* 这个位置是长度字段 */
        if (byte > PROTO_MAX_PAYLOAD) {            /* 长度离谱：这个 0xA5 是假的 */
            p->n    = 0;
            p->need = 0;
            /* 当前字节本身就可能是真帧头，别跟着假帧一起丢掉 */
            if (byte == PROTO_HEAD) {
                p->buf[0] = byte;
                p->n = 1;
            }
            return false;
        }
        p->buf[p->n++] = byte;
        p->need = (uint8_t)(3u + byte + 1u);
    } else {
        p->buf[p->n++] = byte;
    }

    if (p->need != 0u && p->n == p->need) {
        uint8_t crc = crc8(p->buf, (uint32_t)p->need - 1u);
        bool ok = (crc == p->buf[p->need - 1u]);
        if (ok) {
            msg->type = p->buf[1];
            msg->len  = p->buf[2];
            if (msg->len) memcpy(msg->payload, &p->buf[3], msg->len);
        }
        p->n    = 0;
        p->need = 0;
        return ok;
    }
    return false;
}

/* 用途：解析 0x20 载荷（四角度 + 时长 + 曲线） */
bool proto_parse_target(const proto_msg_t *msg, int16_t q[4], uint16_t *dur_ms, uint8_t *profile)
{
    if (msg->type != MSG_TARGET || msg->len != 11u) return false;
    for (uint8_t i = 0; i < 4u; i++) q[i] = get_i16(&msg->payload[2u * i]);
    *dur_ms  = (uint16_t)((uint16_t)msg->payload[8] | ((uint16_t)msg->payload[9] << 8));
    *profile = msg->payload[10];
    return true;
}
