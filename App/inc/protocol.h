#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

/* ---------------- 帧格式（任务书附件一 V1.0） ----------------
 * 0xA5 | type | len | payload[len] | crc8(前 3+len 字节)
 * 多字节字段一律小端；角度单位 0.1°，int16。
 * ---------------------------------------------------------- */
#define PROTO_HEAD         0xA5u
#define PROTO_MAX_PAYLOAD  64u
#define PROTO_MAX_FRAME    (3u + PROTO_MAX_PAYLOAD + 1u)

#define MSG_STATUS     0x10u   /* 设备 -> 上位机，19 字节，20~50Hz */
#define MSG_TARGET     0x20u   /* 上位机 -> 设备，11 字节 */
#define MSG_MODE       0x21u   /* 1 字节：0 手动/1 自动/2 回零/3 清除故障 */
#define MSG_ESTOP      0x22u   /* 1 字节：1 急停 */
#define MSG_HEARTBEAT  0x23u   /* 1 字节：自增序号，原样回发 */
#define MSG_VERSION    0x24u   /* 2 字节：major, minor */

/* status 位定义 */
#define ST_AUTO         0x01u
#define ST_HOMING       0x02u
#define ST_FAULT        0x04u
#define ST_MOVING       0x08u
#define ST_I2C_FAIL     0x10u
#define ST_CMD_TIMEOUT  0x20u

/* 0x21 模式码 */
#define MODE_MANUAL  0u
#define MODE_AUTO    1u
#define MODE_HOMING  2u
#define MODE_CLEAR   3u

typedef struct {
    uint8_t type;
    uint8_t len;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} proto_msg_t;

typedef struct {
    uint8_t buf[PROTO_MAX_FRAME];         /* 边收边攒，攒满一帧再统一校验，省得逐字节维护 CRC */
    uint8_t n;                            /* 已收字节数 */
    uint8_t need;                         /* 本帧总长，收到长度字段后才知道 */
} proto_parser_t;

uint8_t  crc8(const uint8_t *buf, uint32_t len);

uint32_t proto_build(uint8_t *out, uint8_t type, const uint8_t *payload, uint8_t len);
uint32_t proto_build_status(uint8_t *out, const int16_t q_act[4], const int16_t q_tgt[4],
                            int16_t pitch_dd, uint8_t status);
uint32_t proto_build_target(uint8_t *out, const int16_t q[4], uint16_t dur_ms, uint8_t profile);
uint32_t proto_build_version(uint8_t *out, uint8_t major, uint8_t minor);
uint32_t proto_build_heartbeat(uint8_t *out, uint8_t seq);
uint32_t proto_build_mode(uint8_t *out, uint8_t mode);
uint32_t proto_build_estop(uint8_t *out);

void proto_parser_reset(proto_parser_t *p);

/** 逐字节喂，凑满一帧返回 true。CRC 错/长度非法时丢字节自动重同步。 */
bool proto_parser_feed(proto_parser_t *p, uint8_t byte, proto_msg_t *msg);

/** 解析 0x20 载荷 */
bool proto_parse_target(const proto_msg_t *msg, int16_t q[4], uint16_t *dur_ms, uint8_t *profile);

#endif /* PROTOCOL_H */
