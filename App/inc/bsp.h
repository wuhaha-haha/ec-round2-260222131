#ifndef BSP_H
#define BSP_H

#include <stdint.h>
#include <stdbool.h>

/* 板级接口：上板时由 bsp_f103.c 用 HAL 实现；
 * 在 PC 上跑测试时由 port/bsp_stub.c 实现。协议/插补/状态机都不碰 HAL。 */

void     bsp_init(void);
uint32_t bsp_millis(void);

/* 节拍约定：bsp_millis() 每 1ms 变一次，调用方（main 的 while(1)）在它变化时调一次
 * ctrl_tick_1ms()。不在中断里做 I2C，避免阻塞 HAL 的 1ms 时基。 */

/* 把某关节的脉宽写进定时器比较寄存器（约定：内部只算 CCR，不做任何角度运算） */
void bsp_pwm_set_us(uint8_t joint, uint16_t us);

/* 初始化 MPU6050 并做静止零偏校准；返回 false 表示器件没应答 */
bool bsp_mpu_init(void);

/* 读一次俯仰角（0.1°）。失败（NAK/超时/断线）返回 false，必须在本函数内部带超时，
 * 绝不能阻塞到控制节拍断掉。 */
bool bsp_mpu_read_pitch(int16_t *pitch_dd);

/* 读 AS5600 原始 12 位角度（0~4095）。失败返回 false，同样不能阻塞。 */
bool bsp_as5600_read(uint16_t *raw_12bit);

/* ---------------- 链路层：USB CDC 与 USART1 双通道 ----------------
 * 同一条协议帧同时入两个发送队列，接收侧两条链路各自解析并交给同一个 ctrl_on_frame。
 * 这样上位机既可以用 CDC（USB 口），也可以用串口兜底（CH340 + PA9/PA10），
 * 协议、插补、状态机都不用改一份。 */

/* 把一帧同时发给两条链路（只入队，不阻塞） */
void bsp_link_send(const uint8_t *data, uint16_t len);

/* 主循环每圈调一次：先把两个队列里的数据推出去 */
void bsp_link_poll(void);

/* 单个实现仍保留，便于单独调试某条链路 */
int  bsp_usb_send(const uint8_t *data, uint16_t len);
void bsp_usb_poll(void);
void bsp_usb_on_rx(const uint8_t *data, uint32_t len);
void bsp_usb_reset(void);

/* USART1 收到字节时由中断回调调用 */
void bsp_uart_on_rx(const uint8_t *data, uint32_t len);

/* 手工脉宽覆盖：串口发 "p1450" 就强行给底座 1450µs，发 "p" 或 "p0" 取消。
 * 返回 0 表示不覆盖（走闭环）。用来手找 360 舵机的真实停转点。 */
uint16_t bsp_manual_base_pulse(void);

/* 回零开关：一端 PB5、一端 GND（内部上拉）。压到返回 true。 */
bool bsp_home_switch(void);

/* 串口发 z 回车：请求把当前位置定为零（取一次即清） */
bool bsp_zero_requested(void);

void bsp_led_set(bool on);
bool bsp_key_pressed(void);

/* 调试打印走 USART1（printf 重定向），不许走 USB —— 任务书 T5a 明令禁止。
 * 和协议帧共用同一个发送队列，避免把帧切碎。 */
void bsp_debug_printf(const char *fmt, ...);
void bsp_debug_putc(char c);

#endif /* BSP_H */
