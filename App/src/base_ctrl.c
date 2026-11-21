#include "base_ctrl.h"

#include "config.h"

void base_ctrl_init(base_ctrl_t *c)
{
    c->kp            = BASE_KP;
    c->ki            = BASE_KI;
    c->kd            = BASE_KD;
    c->kff           = BASE_KFF;
    c->integ         = 0.0f;
    c->stop_us       = BASE_STOP_US;
    c->dead_us       = BASE_DEAD_US;
    c->span_us       = BASE_SPAN_US;
    c->slew_us_per_s = BASE_SLEW_US_PER_S;
    c->last_us       = BASE_STOP_US;
}

void base_ctrl_reset(base_ctrl_t *c, uint16_t current_us)
{
    c->integ   = 0.0f;
    c->last_us = current_us;
}

uint16_t base_ctrl_step(base_ctrl_t *c, int32_t err_dd, float rate_ddps,
                        float ff_ddps, float dt_s)
{
    float   e  = (float)err_dd;
    int32_t ae = (err_dd < 0) ? -err_dd : err_dd;
    float   limit = (float)c->span_us;

    /* 误差进死区：直接停。这一步是防"低误差来回抖"的关键，
     * 只补偿输出死区是不行的 —— 补偿量是常速，低误差时必然冲过头。 */
    if (ae <= BASE_ERR_DEAD_DD) {
        c->integ  *= 0.90f;
        c->last_us = c->stop_us;
        return c->stop_us;
    }

    /* PF + 微分抑制 + 速度前馈 */
    float integ_new = c->integ + e * dt_s;
    float u = c->kp * e + c->ki * integ_new
              - c->kd * rate_ddps + c->kff * ff_ddps;

    /* 死区前馈：只要决定要动，就先给出能克服死区的驱动量，否则永远卡在死区边缘 */
    u += (e > 0.0f) ? (float)(c->dead_us + BASE_DEAD_KICK_US)
                    : -(float)(c->dead_us + BASE_DEAD_KICK_US);

    if (u > limit)  { u = limit;  if (e > 0.0f) integ_new = c->integ; }
    if (u < -limit) { u = -limit; if (e < 0.0f) integ_new = c->integ; }
    c->integ = integ_new;

    /* 输出斜率限制，保护齿轮和电源 */
    float target_us = (float)c->stop_us + u;
    float max_step  = c->slew_us_per_s * dt_s;
    float delta     = target_us - (float)c->last_us;
    if (delta > max_step)  delta = max_step;
    if (delta < -max_step) delta = -max_step;

    c->last_us = (uint16_t)((float)c->last_us + delta);
    return c->last_us;
}
