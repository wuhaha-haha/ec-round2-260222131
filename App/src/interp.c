/**
 * 多轴同步插补（T2）
 *
 * 做法：把每轴位移归一化到 0..1，所有轴共用一条曲线 s(u)，u = t/T。
 *   pos_i(t) = start_i + dist_i * s(u)
 * 这样每个轴的角速度 = dist_i/T * s'(u)，比例恒定，自然同起同停；
 * 曲线本身连续可导（S 曲线在端点 s'=0），所以相邻两拍不会有阶跃。
 *
 * 归一化曲线（d = 加速段时长占比，要求 d <= 0.5）：
 *   u <= d        : s = 1/(1-d) * d * F(u/d)
 *   d < u <= 1-d  : s = 1/(1-d) * (d/2 + u - d)
 *   u > 1-d       : s = 1 - 1/(1-d) * d * F((1-u)/d)
 * 其中 F 是速度形状 f 的积分：
 *   梯形 f(x)=x          -> F(x)=x²/2
 *   S 曲线 f(x)=3x²-2x³  -> F(x)=x³-x⁴/2
 * 峰值归一化速度 = 1/(1-d)，所以 d 越小越快、越硬。
 */
#include "interp.h"

/* 用途：归一化曲线：阶跃 / 梯形 / S 曲线 */
static float shape_F(float x, uint8_t shape)
{
    if (x <= 0.0f) return 0.0f;
    if (x >= 1.0f) return 0.5f;                  /* 两种形状都是 ∫0^1 f = 1/2 */
    if (shape == INTERP_S_CURVE) {
        float x2 = x * x;
        return x2 * x - 0.5f * x2 * x2;          /* x³ - x⁴/2 */
    }
    return 0.5f * x * x;
}

/* 用途：按比例取曲线值（0~1） */
static float s_norm(float u, float d, uint8_t shape)
{
    if (u <= 0.0f) return 0.0f;
    if (u >= 1.0f) return 1.0f;
    float inv = 1.0f / (1.0f - d);
    if (u <= d)        return inv * d * shape_F(u / d, shape);
    if (u <= 1.0f - d) return inv * (0.5f * d + (u - d));
    return 1.0f - inv * d * shape_F((1.0f - u) / d, shape);
}

/* 用途：插补是否还在进行 */
bool interp_running(const interp_t *ip) { return ip->running; }

/* 用途：立即冻结插补，锁定当前输出 */
void interp_freeze(interp_t *ip, const int16_t now[])
{
    for (uint8_t i = 0; i < JOINT_COUNT; i++) {
        ip->start[i] = now[i];
        ip->dist[i]  = 0;
    }
    ip->running = false;
}

/* 用途：规划一次多轴插补：算总时长与各轴位移 */
void interp_plan(interp_t *ip, const int16_t from[], const int16_t to[],
                 uint32_t want_ms, uint8_t shape)
{
    uint32_t path_max = 0;

    for (uint8_t i = 0; i < JOINT_COUNT; i++) {
        int32_t d = (int32_t)to[i] - (int32_t)from[i];
        ip->start[i] = from[i];
        ip->dist[i]  = (int16_t)d;
        uint32_t ad = (uint32_t)(d < 0 ? -d : d);
        if (ad > path_max) path_max = ad;
    }

    if (shape == INTERP_STEP || path_max == 0) {
        for (uint8_t i = 0; i < JOINT_COUNT; i++) {
            ip->start[i] = to[i];
            ip->dist[i]  = 0;
        }
        ip->running = false;
        return;
    }

    /* 1) 由各轴 vmax 反推最短时长，留 5% 余量，避免和限速顶死 */
    uint32_t t_min = 1;
    for (uint8_t i = 0; i < JOINT_COUNT; i++) {
        uint32_t ad = (uint32_t)(ip->dist[i] < 0 ? -ip->dist[i] : ip->dist[i]);
        uint16_t v  = g_joint[i].vmax_ddps;
        if (ad == 0 || v == 0) continue;
        uint32_t need = ad * 1050u / v;          /* ad/(v) 秒 = ad*1000/v 毫秒，再乘 1.05 */
        if (need > t_min) t_min = need;
    }
    uint32_t dur = (want_ms > t_min) ? want_ms : t_min;
    if (dur == 0) dur = 1;

    /* 2) 峰值速度约束：peak_i = dist_i / (dur*(1-d)) <= vmax_i  =>  d <= 1 - dist_i/(dur*vmax_i) */
    float d = 0.25f;                              /* 默认加速段占 25%，手感最稳 */
    for (uint8_t i = 0; i < JOINT_COUNT; i++) {
        uint32_t ad = (uint32_t)(ip->dist[i] < 0 ? -ip->dist[i] : ip->dist[i]);
        uint16_t v  = g_joint[i].vmax_ddps;
        if (ad == 0 || v == 0) continue;
        float need = (float)ad * 1000.0f / ((float)dur * (float)v);   /* = dist/(T*vmax) */
        float lim  = 1.0f - need;
        if (lim < d) d = lim;
    }
    if (d < 0.02f) d = 0.02f;
    if (d > 0.5f)  d = 0.5f;

    ip->r       = d;
    ip->shape   = shape;
    ip->dur_ms  = dur;
    ip->t_ms    = 0;
    ip->running = true;
}

/* 用途：推进一拍插补，输出四轴当前角度 */
int interp_step(interp_t *ip, uint32_t dt_ms, int16_t out[])
{
    if (!ip->running) {
        for (uint8_t i = 0; i < JOINT_COUNT; i++) out[i] = ip->start[i];
        return 0;
    }

    ip->t_ms += dt_ms;
    bool done = (ip->t_ms >= ip->dur_ms);
    float u = done ? 1.0f : (float)ip->t_ms / (float)ip->dur_ms;
    float s = s_norm(u, ip->r, ip->shape);

    for (uint8_t i = 0; i < JOINT_COUNT; i++) {
        float v = (float)ip->dist[i] * s;
        int32_t r = (int32_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);   /* 手动四舍五入，避开 libm */
        out[i] = (int16_t)(ip->start[i] + r);
    }

    if (done) {
        for (uint8_t i = 0; i < JOINT_COUNT; i++) {
            int16_t fin = (int16_t)(ip->start[i] + ip->dist[i]);
            out[i] = fin;
            /* 到位后把终点收进 start，dist 清零：后面空闲拍继续输出终点，不会弹回起点 */
            ip->start[i] = fin;
            ip->dist[i]  = 0;
        }
        ip->running = false;
        return 0;
    }
    return 1;
}
