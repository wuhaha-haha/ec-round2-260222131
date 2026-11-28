#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>
#include <stdbool.h>

/* ---------------- 关节 ---------------- */
enum {
    JOINT_BASE = 0,     /* 底座旋转：360° 连续舵机 + AS5600 闭环 */
    JOINT_SHOULDER,     /* 肩：SG90，开环 */
    JOINT_ELBOW,        /* 肘：SG90，开环 */
    JOINT_GRIPPER,      /* 夹爪：SG90，开环 */
    JOINT_COUNT = 4
};

typedef enum {
    JOINT_ANGULAR    = 0,   /* 角度舵机：脉宽 -> 角度 */
    JOINT_CONTINUOUS = 1    /* 连续旋转：脉宽 -> 转速，靠编码器闭环定位 */
} joint_mode_t;

/* 角度单位统一为 0.1°（和协议 0x10/0x20 的 int16 一致） */
typedef struct {
    uint8_t  mode;
    uint16_t pulse_min_us;   /* 角度舵机：angle_min 对应的脉宽；连续舵机：输出下限 */
    uint16_t pulse_max_us;   /* 角度舵机：angle_max 对应的脉宽；连续舵机：输出上限 */
    int16_t  angle_min;      /* 软限位下限，0.1°（连续舵机填 ±1800 走最短路径） */
    int16_t  angle_max;      /* 软限位上限，0.1° */
    int16_t  zero;           /* 回零角，0.1° */
    uint16_t vmax_ddps;      /* 最大角速度，0.1°/s；0 = 不限 */
} joint_cfg_t;

extern joint_cfg_t g_joint[JOINT_COUNT];

/* ---------------- 360° 底座闭环参数（配 AS5600） ---------------- */
/* 调参顺序：先让 STOP 真的停住，再调 KP 到有响应但不过冲，最后加 KI 消静差。
 * DEAD 一定要实测：给 1490/1510 看它动不动，动则死区小于该值。 */
#define BASE_STOP_US        1500u
#define BASE_DEAD_US        25u      /* 死区半宽（实测 1490/1510 看动不动） */
#define BASE_DEAD_KICK_US   8u       /* 死区前馈额外多推的量，保证"想动就真动" */
#define BASE_ERR_DEAD_DD    25       /* 误差死区 1.5°：小于它就不动，防模拟噪声引起抽搐 */
#define BASE_SPAN_US        200u      /* 满速时脉宽相对 STOP 的偏移 */
#define BASE_KP             0.30f     /* µs / 0.1°，远处用 */
#define BASE_KP_NEAR        0.30f     /* 进入 10° 以内改用这个小增益，防冲过头 */
#define BASE_KI             0.10f     /* µs / (0.1°·s) */
#define BASE_KD             0.000f    /* µs / (0.1°/s) */
#define BASE_KFF            0.00f     /* 速度前馈：µs / (0.1°/s)，压掉跟随滞后 */
#define BASE_SLEW_US_PER_S  40000.0f
#define BASE_SETTLE_DD      30        /* 误差 ≤1.5° 且持续 100ms 算到位 */
#define BASE_LOOP_MS        5u        /* 底座闭环 200Hz */
#define BASE_SENSOR_FAULT_MS 300u     /* 编码器连续读失败多久进故障 */
/* 底座方向：装好后如果发 +角度它反而往负方向走（误差越走越大、顶住抽搐），改成 -1 */
#define BASE_DIR            1        /* 初始方向；下面会自动判一次并覆盖 */
#define BASE_AUTODIR        0        /* 开机自动判方向（两边各试一次） */
/* 1 = 爬行模式：只在误差 >5° 时给一个固定小速度，进 5° 就停。不会摆，但慢、停位约 5°。
 * 0 = PI 闭环（快、准，但容易摆）。 */
/* ============ 底座：无编码器方案（回零开关 + 时间推算） ============
 * 360 度连续舵机没有位置反馈，AS5600 又不可靠。改用：
 *   上电先慢慢转，直到压到回零开关 -> 角度清零
 *   之后按"脉宽 与 转速"的标定值，用时间推算角度
 * 需要接一个开关：一端 PB5，另一端 GND（内部上拉，压到为低）。 */
#define FAULT_ENABLE        0     /* 0 = 关掉故障检测（调试期） */
#define MPU_ENABLE          0     /* 0 = 完全不读 MPU6050，I2C 一次都不碰（没有传感器也能跑） */     /* 1 = 开启传感器掉线/跑飞故障检测；0 = 调试时全关（交付前必须改回 1） */
#define BASE_TIMED_CTRL     1
/* 回零方式：1 = 用 PB5 上的开关自动找家；0 = 不找家，上电认为当前就是 0，
 * 需要你先把底座摆到正前方；运行中随时发 z 回车可把当前位置定为零。 */
#define BASE_HOME_MODE      0
#define BASE_TIMED_DRIVE_US 200u      /* 巡航偏移：远离死区，速度稳定（+200us = 1700us） */
#define BASE_TIMED_HOME_US  120u     /* 回零时的慢速偏移 */
#define BASE_DEG_PER_SEC    381.0f    /* 标定值：在 +200us 驱动量下是多少度/秒，用 p1700 实测 5 秒算出来 */
#define BASE_TIMED_DEAD     50
/* 启动补偿：舵机从静止到全速要几十毫秒，这段几乎不转。
 * 短距离全靠它补，长距离影响很小。实测偏短就加大，偏长就减小。 */
#define BASE_START_MS       21       /* 启动补偿毫秒数：短距离偏短就加大，偏长就减小 */
#define BASE_HOME_TIMEOUT_MS 12000u  /* 找家最多转多久 */
#define BASE_TIMED_INVERT   0        /* 发现 +角度 反而往负方向走，改 1 */
#define BASE_BURST_CTRL     0     /* 1 = 点动模式（默认，最稳）：走一小段→停→核对→再走 */
#define BASE_BURST_DRIVE    120u  /* 点动时的脉宽偏移 */
#define BASE_BURST_DEAD     40    /* 误差小于 5° 就不点 */
#define BASE_BURST_SETTLE_MS 200u /* 每次点动后停多久再量 */
#define BASE_SIMPLE_CTRL    0
#define BASE_SIMPLE_DEAD    50      /* 5° */
#define BASE_SIMPLE_DRIVE   90u     /* 爬行驱动的脉宽偏移，µs */
/* 开机自动扫停转点（1400~1600µs，约 4 秒）：探到 AS5600 时执行，
 * 串口会打印 auto stop = xxx us。装好后保持 1，基线不稳再手动定。 */
#define BASE_AUTOTUNE       0
/* 应急开关：0 = 正常闭环；1 = 底座只输出 STOP（手转/排障）；
 * 2 = 自动扫描停转点：每 1.5s 把脉宽从 1440 步进到 1560 再回头，串口打印当前值，
 *     看到底座不动的那一档就是真正的 STOP，填回 BASE_STOP_US。 */
#define BASE_DISABLE        0
/* 开机探测 AS5600：探到了就必须工作（掉了进故障）；没探到就退化成"底座只输出停转"，
 * 不拖累其它三轴调试。周二装上编码器后重新上电即自动切闭环，无需改代码。 */
#define BASE_ENCODER_AUTODETECT 0
/* 标定用：串口每 0.5 秒打印一次底座实测角，标完改回 0 */
#define DEBUG_BASE_ANGLE     0

/* AS5600 接口类型：
 *   1 = 模拟输出（OUT）版，只有 GND/+5V/OUT 三根线，用 ADC 读 PA1
 *   0 = I2C 版（SDA/SCL），挂在 PB6/PB7 上
 * 两种都输出 0~360° 的 12 位量，上层代码不用改。 */
#define AS5600_IFACE_ADC     1
/* 1:1，不缩放。ADC 本来就用满 0~4095（实测能到 2258/4095）。
 * 若以后换模块发现量程明显偏小，再改这两个数（NUM/DEN）。 */
#define AS5600_RAW_GAIN_NUM  4096u
#define AS5600_RAW_GAIN_DEN  4096u

/* ---------------- 时间与频率 ---------------- */
#define TIMEBASE_HZ        1000u   /* 控制节拍 1kHz，由 1ms 定时器驱动 */
#define STATUS_HZ          40u     /* 0x10 上报频率，任务书要求 20~50Hz */
#define UART_BAUD          115200u  /* USART1(CH340) 波特率，和 CubeMX 一致 */
#define SENSOR_PERIOD_MS   20u     /* MPU6050 采样周期 */
#define CMD_TIMEOUT_MS     3000u   /* 3s 没收到 0x20 / 心跳 -> 保持姿态并置 bit5 */
#define I2C_FAULT_MS       1000u   /* MPU 连续失败 1s -> 停输出 + 置 bit4/bit2 */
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
 * 传感  I2C1 PB6(SCL) / PB7(SDA)，400kHz：MPU6050(0x68) + AS5600(0x36) 共用
 * USB   PA11 / PA12，CDC 虚拟串口
 * LED   PA0 输出（低电平亮，你板上就是这么接的）   按键 PB0 上拉，按下为低
 * 注意：TIM1_CH1~CH4 是 PA8~PA11，会和 USB 抢 PA11/PA12，所以四路舵机放 TIM2。
 * ---------------------------------------------------------------------- */

#endif /* CONFIG_H */
