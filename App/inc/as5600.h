#ifndef AS5600_H
#define AS5600_H

#include <stdint.h>
#include <stdbool.h>

/* AS5600 磁编码器：I2C 地址 0x36，12 位绝对角度（0~4095 对应 0~360°） */
#define AS5600_I2C_ADDR    0x36u
#define AS5600_REG_STATUS  0x0Bu
#define AS5600_REG_ANGLE   0x0Eu   /* 0x0E 高 4 位 + 0x0F 低 8 位 */

/* 连续角度累加器：把 0..4095 的锯齿展开成不跳变的 0.1° 角，支持多圈 */
typedef struct {
    int32_t acc_raw;        /* 累计原始计数，可正可负 */
    int32_t zero_raw;       /* 零点偏移，标定时写一次 */
    uint16_t last_raw;
    bool     primed;
} as5600_t;

void    as5600_init(as5600_t *s);
int32_t as5600_update(as5600_t *s, uint16_t raw);   /* 返回连续角度，0.1° */
int32_t as5600_angle(const as5600_t *s);            /* 不更新，只取值 */
void    as5600_set_zero(as5600_t *s);               /* 把当前角度记为 0° */

/* 把任意角度差折到 [-1800, 1800)（0.1°），用于走最短路径 */
int32_t as5600_wrap180(int32_t dd);

#endif /* AS5600_H */
