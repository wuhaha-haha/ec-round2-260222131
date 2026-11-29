#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>
#include <stdbool.h>

/* ---------------- 关节 ---------------- */
enum {
    JOINT_BASE = 0,     /* 底座旋转：360° 连续舵机，时间推算定位 */
    JOINT_SHOULDER,     /* 肩：SG90，开环 */
    JOINT_ELBOW,        /* 肘：SG90，开环 */
    JOINT_GRIPPER,      /* 夹爪：SG90，开环 */
    JOINT_COUNT = 4
};

typedef enum {
    JOINT_ANGULAR    = 0,   /* 角度舵机：脉宽 -> 角度 */
    JOINT_CONTINUOUS = 1    /* 连续旋转：脉宽 -> 转速，靠时间推算定位 */
} joint_mode_t;

/* 角度单位统一为 0.1°（和协议 0x10/0x20 的 int16 一致） */
typedef struct {
    uint8_t  mode;
    uint16_t pulse_min_us;   /* 角度舵机：angle_min 对应的脉宽；连续舵机：输出下限 */
    uint16_t pulse_max_us;   /* 角度舵机：angle_max 对应的脉宽；连续舵机：输出上限 */
    int16_t  angle_min;      /* 软限位下限，0.1° */
    int16_t  angle_max;      /* 软限位上限，0.1° */
    int16_t  zero;           /* 回零角，0.1° */
    uint16_t vmax_ddps;      /* 最大角速度，0.1°/s；0 = 不限 */
} joint_cfg_t;

extern joint_cfg_t g_joint[JOINT_COUNT];

/* ---------------- 底座（360° 连续舵机，无位置反馈） ----------------
 * 脉宽是"转速"不是"角度"，所以用时间推算：
 *   驱动一段固定时间 -> 按标定速度累加估算角 -> 误差小于死区就停。
 * 标定值可以串口在线改：v<速度> / k<启动ms> / c 查看，改完立即生效。
 * 为什么不用编码器：模拟磁编码器只用到 ADC 半量程、静止读数抖 ±3°、
 * 跨零点饱和，闭环会持续摆动或误判到达（详见 docs/设计说明.md 第 4 节）。 */
#define BASE_STOP_US        1500u     /* 实测的停转脉宽 */
#define BASE_TIMED_DRIVE_US 200u      /* 驱动量：远离死区，速度才稳定（1700µs） */
#define BASE_DEG_PER_SEC    317.0f    /* 标定速度 °/s（p1700 实测 + 落点微调） */
#define BASE_START_MS       21        /* 启动补偿：舵机爬速期不产生位移 */
#define BASE_TIMED_DEAD     50        /* 误差死区 5°，小于它不动 */
#define BASE_LOOP_MS        5u        /* 底座 200Hz */
/* 1 = 上电就把当前姿态当作 0°（等价于一上电自动发一次 z）。
 * 前提：每次上电前把底座摆在同一个位置。0 = 保留上次思路需手动 z。 */
#define BASE_AUTOZERO_BOOT  1

/* ---------------- 故障检测开关 ---------------- */
#define FAULT_ENABLE        1     /* 1 = 检测 MPU 掉线并进故障（T5 要演示） */
#define MPU_ENABLE          1     /* 0 = 完全不读 MPU6050，I2C 一次都不碰 */

/* ---------------- 时间与频率 ---------------- */
#define TIMEBASE_HZ        1000u   /* 控制节拍 1kHz，由 1ms 定时器驱动 */
#define STATUS_HZ          40u     /* 0x10 上报频率，任务书要求 20~50Hz */
#define UART_BAUD          115200u  /* USART1(CH340) 波特率，和 CubeMX 一致 */
#define SENSOR_PERIOD_MS   20u     /* MPU6050 采样周期 */
#define CMD_TIMEOUT_MS     3000u   /* 自动模式 3s 没收到 0x20 / 心跳 -> 置 bit5 */
#define I2C_FAULT_MS       1500u   /* MPU 连续失败 1.5s -> 停输出 + 置 bit4/bit2 */
#define I2C_RECOVER_MS     200u    /* 传感器恢复 200ms 后自动退出故障 */

/* ---------------- 舵机 ---------------- */
#define SERVO_HZ           50u
#define SERVO_PERIOD_US    20000u
#define SERVO_PULSE_MIN_US 500u
#define SERVO_PULSE_MAX_US 2500u   /* SG90 实测常到 2400 就顶死，标定后按实测收窄 */

/* ---------------- 引脚对照（在 CubeMX 里配，这里只写清楚） ----------------
 * PWM   底座 PA15 / TIM2_CH1，肩 PB3 / CH2，肘 PA2 / CH3，夹爪 PA3 / CH4
 *       （TIM2 部分重映射 1 的实际映射就是 PA15 / PB3 / PA2 / PA3，
 *         不是 PB10/PB11 —— 那是"完全重映射"才有的。
 *         PA15/PB3 原本是 JTAG 脚，SYS 里 Debug 选 Serial Wire 才能让出来）
 *       预分频 71、ARR 19999 -> 计数即微秒，CCR 直接写脉宽
 * 调试  USART1 PA9/PA10，115200 8N1
 * 传感  I2C1 PB6(SCL) / PB7(SDA)：MPU6050(0x68)
 * USB   PA11 / PA12，CDC 虚拟串口
 * LED   PA0 输出（低电平亮）   按键 PB0 上拉，按下为低
 * 注意：TIM1_CH1~CH4 是 PA8~PA11，会和 USB 抢 PA11/PA12，所以四路舵机放 TIM2。
 * ---------------------------------------------------------------------- */

#endif /* CONFIG_H */
