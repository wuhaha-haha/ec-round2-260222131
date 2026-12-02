#include "bsp_stub.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "bsp.h"
#include "control.h"

uint16_t g_pulses[4];
uint32_t g_ms;
bool     g_mpu_ok = true;
int16_t  g_pitch  = 0;

uint8_t  g_usb_buf[8192];
uint32_t g_usb_len;
uint32_t g_usb_drops;

/* 用途：主机自测用：复位假板子的全部状态 */
void stub_reset(void)
{
    memset(g_pulses, 0, sizeof(g_pulses));
    g_ms        = 0;
    g_mpu_ok    = true;
    g_pitch     = 123;
    g_usb_len   = 0;
    g_usb_drops = 0;
    memset(g_usb_buf, 0, sizeof(g_usb_buf));
}

/* 用途：主机自测用：推进 n 毫秒并驱动控制节拍 */
void stub_run_ms(uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        g_ms++;
        ctrl_tick_1ms();
    }
}

/* 用途：主机自测桩函数 */
void bsp_init(void) {}
/* 用途：主机自测：返回可控的假时间 */
uint32_t bsp_millis(void) { return g_ms; }

/* 用途：主机自测：记录每路写入的脉宽 */
void bsp_pwm_set_us(uint8_t joint, uint16_t us)
{
    if (joint < 4u) g_pulses[joint] = us;
}

/* 用途：主机自测：假装 MPU 存在 */
bool bsp_mpu_init(void) { return g_mpu_ok; }

/* 用途：主机自测：返回设定的假俯仰角 */
bool bsp_mpu_read_pitch(int16_t *pitch_dd)
{
    if (!g_mpu_ok) return false;
    *pitch_dd = g_pitch;
    return true;
}

/* 用途：主机自测：把发送数据收进缓冲供断言 */
int bsp_usb_send(const uint8_t *data, uint16_t len)
{
    if (g_usb_len + len > sizeof(g_usb_buf)) { g_usb_drops++; return -1; }
    memcpy(&g_usb_buf[g_usb_len], data, len);
    g_usb_len += len;
    return 0;
}

/* 测试里两条链路都落到同一个捕获缓冲，用来数帧 */
void bsp_link_send(const uint8_t *data, uint16_t len) { (void)bsp_usb_send(data, len); }
void bsp_link_poll(void) {}
void bsp_uart_on_rx(const uint8_t *data, uint32_t len) { (void)data; (void)len; }

void bsp_debug_putc(char c) { putchar(c); }

uint16_t bsp_manual_base_pulse(void) { return 0u; }

void bsp_usb_poll(void) {}

/* 用途：主机自测：忽略 LED */
void bsp_led_set(bool on) { (void)on; }
/* 用途：主机自测：恒返回 false */
bool bsp_zero_requested(void) { return false; }
/* 用途：主机自测：恒返回未按下 */
bool bsp_key_pressed(void) { return false; }

/* 用途：主机自测：调试打印走 printf */
void bsp_debug_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
}
