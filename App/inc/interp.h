#ifndef INTERP_H
#define INTERP_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

/* 协议 0x20 的 profile 字段取值 */
#define INTERP_STEP       0u   /* 阶跃：直接跳过去 */
#define INTERP_TRAPEZOID  1u   /* 梯形：匀加速-匀速-匀减速 */
#define INTERP_S_CURVE    2u   /* S 曲线：加速段用 smoothstep，速度起点/终点为 0 */

typedef struct {
    bool     running;
    uint32_t dur_ms;                  /* 本次运动总时长 */
    uint32_t t_ms;                    /* 已经走了多久 */
    float    r;                       /* 加速段占单侧总时长的比例，<=0.5 */
    uint8_t  shape;
    int16_t  start[JOINT_COUNT];      /* 起点、总位移，单位 0.1° */
    int16_t  dist[JOINT_COUNT];
} interp_t;

/**
 * 规划一次多轴联动。
 * from/to 必须是已经钳位过的角度。want_ms=0 表示按各关节 vmax 自动算最短时长；
 * 给的时长太短会被自动拉长（否则一定丢步/憋舵机）。
 * 所有轴共用同一条归一化曲线，所以天然同起同停。
 */
void interp_plan(interp_t *ip, const int16_t from[], const int16_t to[],
                 uint32_t want_ms, uint8_t shape);

/** 推进 dt_ms 毫秒，把当前指令角度写进 out[]。返回 1=还在跑，0=已到位。 */
int interp_step(interp_t *ip, uint32_t dt_ms, int16_t out[]);

/** 急停：冻结在当前位置。 */
void interp_freeze(interp_t *ip, const int16_t now[]);

bool interp_running(const interp_t *ip);

#endif /* INTERP_H */
