#ifndef BSP_STUB_H
#define BSP_STUB_H

#include <stdint.h>
#include <stdbool.h>

/* PC 上跑测试用的假板子：记录脉宽、模拟时间和传感器故障 */

extern uint16_t g_pulses[4];
extern uint32_t g_ms;
extern bool     g_mpu_ok;
extern int16_t  g_pitch;
extern bool     g_enc_ok;
extern uint16_t g_enc_raw;          /* AS5600 原始 12 位角度 */

extern uint8_t  g_usb_buf[8192];
extern uint32_t g_usb_len;
extern uint32_t g_usb_drops;

void stub_reset(void);

/* 让时间往前走 n 毫秒，每个毫秒调一次 ctrl_tick_1ms */
void stub_run_ms(uint32_t n);

#endif /* BSP_STUB_H */
