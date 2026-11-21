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

/* USB CDC 发送：只入队，绝不阻塞、绝不在中断里直接发 USB。
 * 缓冲满时丢最旧数据并返回 -1。真正发出去由 bsp_usb_poll() 在主循环里做。 */
int bsp_usb_send(const uint8_t *data, uint16_t len);

/* 主循环里每圈调一次：把队列里的数据推给 USB。 */
void bsp_usb_poll(void);

/* USB 收到数据时由 CDC_Receive_FS 调用，喂给协议解析器。 */
void bsp_usb_on_rx(const uint8_t *data, uint32_t len);

/* 重新枚举（CDC_Init_FS）时调用：清掉发送队列残留 */
void bsp_usb_reset(void);

void bsp_led_set(bool on);
bool bsp_key_pressed(void);

/* 调试打印走 USART1（printf 重定向），不许走 USB —— 任务书 T5a 明令禁止 */
void bsp_debug_printf(const char *fmt, ...);

#endif /* BSP_H */
