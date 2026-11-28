#ifndef CONTROL_H
#define CONTROL_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"

typedef enum {
    CTRL_MANUAL = 0,
    CTRL_AUTO,
    CTRL_HOMING,
    CTRL_FAULT
} ctrl_state_t;

void ctrl_init(void);

/* 协议层每收到一帧就调一次（可以在 USB 中断里调） */
void ctrl_on_frame(const proto_msg_t *msg);

/* 本地控制（按键）用：等价于收到一帧 0x21。故障态下只有 MODE_CLEAR 有效。 */
void ctrl_cmd_mode(uint8_t mode);

/* 1kHz 节拍：由 1ms 定时器中断调用，里面只做换算和写 CCR，不做阻塞 IO */
void ctrl_tick_1ms(void);

ctrl_state_t ctrl_state(void);

/* 本地下发目标角：等价于收到一帧 0x20。q 单位 0.1°。 */
void ctrl_move_to(const int16_t q[4], uint16_t dur_ms, uint8_t profile);

/* 运行时改底座标定：度/秒、启动补偿 ms（串口 v/k 用，不用重烧） */
void ctrl_set_base_cal(int32_t deg_per_sec, int32_t start_ms);
void ctrl_get_base_cal(int32_t *speed, int32_t *start_ms);

/* 只动底座：串口 b<角度> 用，单位 0.1°，其它三轴保持不动 */
void ctrl_move_base(int16_t deg_dd);

/* 目标是否曾经越界被钳位过（T3 的观察点，也是设计说明里要写的东西） */
bool ctrl_limit_hit(void);

#endif /* CONTROL_H */
