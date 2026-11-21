#ifndef SERVO_MAP_H
#define SERVO_MAP_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

/* 角度(0.1°) -> 脉宽(µs)。超出软限位会被钳位。 */
uint16_t servo_pulse(const joint_cfg_t *cfg, int16_t angle_dd);

/* 脉宽(µs) -> 角度(0.1°)，标定和上电自检时用 */
int16_t servo_angle(const joint_cfg_t *cfg, uint16_t pulse_us);

/* 就地把角度钳到软限位内，返回 true 表示发生了钳位（T3 要置状态位） */
bool servo_clamp(const joint_cfg_t *cfg, int16_t *angle_dd);

/* 钳位到舵机允许的绝对脉宽范围（防止映射表填错时输出超程脉宽） */
uint16_t servo_pulse_safe(uint16_t pulse_us);

#endif /* SERVO_MAP_H */
