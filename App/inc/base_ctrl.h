#ifndef BASE_CTRL_H
#define BASE_CTRL_H

#include <stdint.h>
#include <stdbool.h>

/**
 * 360° 连续旋转舵机的位置闭环（配合 AS5600）
 *
 * 为什么不能只上 P + 死区：死区把"小误差"直接变成 0 输出，误差会停在死区边缘不动（静态误差），
 * 一到死区外又全速冲，于是形成低频极限环 —— 这就是"能定住但方向随机、一直晃"的根因。
 * 这里用 PI + 微分抑制 + 死区补偿：
 *   - I 项吃掉静态误差，不需要靠大 Kp 硬压；
 *   - 死区做补偿：只要决定要动，就直接给出 >= 死区的驱动量，不卡在死区里；
 *   - 微分作用在测量值上（rate），避免目标突变时输出被打爆；
 *   - 输出做斜率限制，保护舵机齿轮和电源。
 */
typedef struct {
    float kp;                  /* µs / 0.1° */
    float ki;                  /* µs / (0.1°·s) */
    float kd;                  /* µs / (0.1°/s) */
    float kff;                 /* µs / (0.1°/s)，设定值速度前馈 */
    float integ;               /* 0.1°·s 累积 */
    uint16_t stop_us;          /* 停转脉宽 */
    uint16_t dead_us;          /* 死区半宽 */
    uint16_t span_us;          /* 满速时的脉宽偏移量 */
    float slew_us_per_s;       /* 输出斜率限制 */
    uint16_t last_us;
    bool  driving;             /* 迟滞：出死区才动，进半死区才停 */
    uint16_t over_cnt;         /* 误差连续超出死区的拍数，用来滤掉噪声尖峰 */
} base_ctrl_t;

void     base_ctrl_init(base_ctrl_t *c);
void     base_ctrl_reset(base_ctrl_t *c, uint16_t current_us);

/**
 * err_dd    : 目标 - 实测，已折到 [-1800,1800)
 * rate_ddps : 实测角速度估计（0.1°/s），做微分抑制
 * ff_ddps   : 设定值的变化速度（0.1°/s），做速度前馈，压掉跟随滞后
 * dt_s      : 步长（秒）
 * 返回应当输出的脉宽（µs）
 */
uint16_t base_ctrl_step(base_ctrl_t *c, int32_t err_dd, float rate_ddps,
                        float ff_ddps, float dt_s);

#endif /* BASE_CTRL_H */
