#include "as5600.h"

/* 12 位 -> 0.1°：raw * 3600 / 4096 = raw * 225 / 256，纯整数，无浮点误差累积 */
static int32_t raw_to_dd(int32_t raw)
{
    int32_t n = raw * 225;
    return (n >= 0) ? (n + 128) / 256 : (n - 128) / 256;
}

void as5600_init(as5600_t *s)
{
    s->acc_raw  = 0;
    s->zero_raw = 0;
    s->last_raw = 0;
    s->primed   = false;
}

int32_t as5600_update(as5600_t *s, uint16_t raw)
{
    raw &= 0x0FFFu;

    if (!s->primed) {                 /* 第一次读：直接把原始计数值当成绝对位置 */
        s->acc_raw  = raw;
        s->last_raw = raw;
        s->primed   = true;
        return raw_to_dd(s->acc_raw - s->zero_raw);
    }

    int32_t delta = (int32_t)raw - (int32_t)s->last_raw;
    if (delta > 2048)  delta -= 4096;  /* 过 0 点往正方向翻 */
    if (delta < -2048) delta += 4096;  /* 过 0 点往负方向翻 */

    s->acc_raw += delta;
    s->last_raw = raw;
    return raw_to_dd(s->acc_raw - s->zero_raw);
}

int32_t as5600_angle(const as5600_t *s)
{
    return raw_to_dd(s->acc_raw - s->zero_raw);
}

void as5600_set_zero(as5600_t *s)
{
    s->zero_raw = s->acc_raw;
}

int32_t as5600_wrap180(int32_t dd)
{
    while (dd >= 1800)  dd -= 3600;
    while (dd < -1800)  dd += 3600;
    return dd;
}
