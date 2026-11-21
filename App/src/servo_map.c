#include "servo_map.h"

uint16_t servo_pulse_safe(uint16_t pulse_us)
{
    if (pulse_us < SERVO_PULSE_MIN_US) return SERVO_PULSE_MIN_US;
    if (pulse_us > SERVO_PULSE_MAX_US) return SERVO_PULSE_MAX_US;
    return pulse_us;
}

uint16_t servo_pulse(const joint_cfg_t *cfg, int16_t angle_dd)
{
    int32_t span_a = (int32_t)cfg->angle_max - (int32_t)cfg->angle_min;
    int32_t span_p = (int32_t)cfg->pulse_max_us - (int32_t)cfg->pulse_min_us;
    if (span_a == 0) return servo_pulse_safe(cfg->pulse_min_us);

    int32_t a = angle_dd;
    if (a < cfg->angle_min) a = cfg->angle_min;
    if (a > cfg->angle_max) a = cfg->angle_max;

    /* 四舍五入：分母为正，把 num 补上半个分母再除 */
    int32_t num = (a - cfg->angle_min) * span_p;
    int32_t us = (int32_t)cfg->pulse_min_us +
                 (num >= 0 ? (num + span_a / 2) / span_a
                           : (num - span_a / 2) / span_a);
    return servo_pulse_safe((uint16_t)us);
}

int16_t servo_angle(const joint_cfg_t *cfg, uint16_t pulse_us)
{
    int32_t span_p = (int32_t)cfg->pulse_max_us - (int32_t)cfg->pulse_min_us;
    int32_t span_a = (int32_t)cfg->angle_max - (int32_t)cfg->angle_min;
    if (span_p == 0) return cfg->angle_min;

    int32_t p = pulse_us;
    int32_t num = (p - (int32_t)cfg->pulse_min_us) * span_a;
    int32_t a = (int32_t)cfg->angle_min +
                (num >= 0 ? (num + span_p / 2) / span_p
                          : (num - span_p / 2) / span_p);
    if (a < cfg->angle_min) a = cfg->angle_min;
    if (a > cfg->angle_max) a = cfg->angle_max;
    return (int16_t)a;
}

bool servo_clamp(const joint_cfg_t *cfg, int16_t *angle_dd)
{
    if (*angle_dd < cfg->angle_min) { *angle_dd = cfg->angle_min; return true; }
    if (*angle_dd > cfg->angle_max) { *angle_dd = cfg->angle_max; return true; }
    return false;
}
