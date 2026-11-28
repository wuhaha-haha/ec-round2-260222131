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
    c->driving       = false;
    c->over_cnt      = 0u;
}

void base_ctrl_reset(base_ctrl_t *c, uint16_t current_us)
{
    c->integ   = 0.0f;
    c->last_us = current_us;
    c->driving = false;
    c->over_cnt = 0u;
}

uint16_t base_ctrl_step(base_ctrl_t *c, int32_t err_dd, float rate_ddps,
                        float ff_ddps, float dt_s)
{
    float   e  = (float)err_dd;
    int32_t ae = (err_dd < 0) ? -err_dd : err_dd;
    float   limit = (float)c->span_us;

    /* 抗噪声：误差必须连续超出死区 5 拍（25ms）才允许起转。
     * 模拟读数静止时会跳 ±2~3°，单拍超过阈值就动手等于在追噪声。 */
    if (ae > (int32_t)BASE_ERR_DEAD_DD) {
        if (c->over_cnt < 60000u) c->over_cnt++;
    } else {
        c->over_cnt = 0u;
    }

    if (ae <= (int32_t)(BASE_ERR_DEAD_DD / 2)) {
        c->driving = false;
    } else if (c->over_cnt >= 5u) {
        c->driving = true;
    }

    if (!c->driving || c->over_cnt == 0u) {
        c->integ  *= 0.90f;
        c->last_us = c->stop_us;
        return c->stop_us;
    }

    /* PF + 微分抑制 + 速度前馈。接近目标（10° 内）改用小增益：
     * 远处要快要力，近处必须慢，否则一到死区边缘就冲过头，形成来回摆。 */
    float kp_use = (ae < 100) ? BASE_KP_NEAR : c->kp;
    float integ_new = c->integ + e * dt_s;
    float u = kp_use * e + c->ki * integ_new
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
