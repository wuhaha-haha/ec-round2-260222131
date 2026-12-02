/**
 * STM32F103C8T6 板级实现（模板）
 *
 * 这份文件要挂进你自己的 CubeMX 工程里编译，所以里面的句柄名必须和 CubeMX 生成的一致：
 *   htim2  —— 四路舵机 PWM   htim3 —— 1kHz 控制节拍
 *   hi2c1  —— MPU6050        huart1 —— 调试串口
 *   hUsbDeviceFS —— USB CDC
 *
 * 需要你做的三件事：
 *   1. bsp_init() 在 MX_xxx_Init() 之后调用一次；
 *   2. TIM3 的更新中断里调 ctrl_tick_1ms()；
 *   3. while(1) 里每圈调 bsp_usb_poll()。
 */
#include "bsp.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "config.h"
#include "main.h"
#include "protocol.h"
#include "tx_ring.h"
#include "usbd_cdc_if.h"

extern TIM_HandleTypeDef  htim2;
extern I2C_HandleTypeDef  hi2c1;
extern UART_HandleTypeDef huart1;
extern USBD_HandleTypeDef hUsbDeviceFS;

/* ---------------------------------------------------------------- PWM */

/* 用途：按微秒写某一路 TIM2 比较值 */
void bsp_pwm_set_us(uint8_t joint, uint16_t us)
{
    uint32_t ch;
    switch (joint) {
    case JOINT_BASE:     ch = TIM_CHANNEL_1; break;
    case JOINT_SHOULDER: ch = TIM_CHANNEL_2; break;
    case JOINT_ELBOW:    ch = TIM_CHANNEL_3; break;
    case JOINT_GRIPPER:  ch = TIM_CHANNEL_4; break;
    default: return;
    }
    /* 前提：TIM2 预分频 71、ARR 19999，计数单位就是 1µs，CCR 直接写脉宽 */
    __HAL_TIM_SET_COMPARE(&htim2, ch, us);
}

/* ------------------------------------------------------------ MPU6050 */

#define MPU_ADDR        0x68u      /* 兼容片（WHO_AM_I=0x70）通常也是这个地址 */
#define MPU_REG_PWR     0x6Bu
#define MPU_REG_SMPL    0x19u
#define MPU_REG_CONFIG  0x1Au
#define MPU_REG_GYRO    0x1Bu
#define MPU_REG_ACCEL   0x1Cu
#define MPU_REG_ACCEL_X 0x3Bu
#define MPU_REG_WHOAMI  0x75u

#define I2C_TIMEOUT_MS  2u         /* 关键：宁可读失败，也绝不允许阻塞控制节拍 */

static float g_pitch_zero = 0.0f;
static float g_pitch_lpf  = 0.0f;
static bool  g_lpf_inited = false;

/* 用途：给 MPU6050 写一个寄存器（2ms 超时） */
static bool i2c_write(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(MPU_ADDR << 1), reg,
                             I2C_MEMADD_SIZE_8BIT, &val, 1u, I2C_TIMEOUT_MS) == HAL_OK;
}

/* 用途：从 MPU6050 读若干寄存器（2ms 超时） */
static bool i2c_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(MPU_ADDR << 1), reg,
                            I2C_MEMADD_SIZE_8BIT, buf, len, I2C_TIMEOUT_MS) == HAL_OK;
}

/* 用途：初始化 MPU6050，并把上电姿态记为倾角零点 */
bool bsp_mpu_init(void)
{
    uint8_t who = 0;

    (void)i2c_read(MPU_REG_WHOAMI, &who, 1u);   /* 0x68 正牌 / 0x70 常见兼容片，都当能用 */

    (void)i2c_write(MPU_REG_PWR, 0x80u);        /* 软复位 */
    HAL_Delay(50);
    (void)i2c_write(MPU_REG_PWR, 0x01u);        /* 时钟选陀螺 X 轴 PLL */
    (void)i2c_write(MPU_REG_SMPL, 9u);          /* 1kHz/(1+9) = 100Hz 采样 */
    (void)i2c_write(MPU_REG_CONFIG, 0x03u);     /* DLPF 44Hz */
    (void)i2c_write(MPU_REG_GYRO, 0x00u);       /* ±250°/s */
    (void)i2c_write(MPU_REG_ACCEL, 0x00u);      /* ±2g */

    /* 静止零偏校准：上电后必须让机械臂静止，这里取 32 次平均 */
    float sum = 0.0f;
    int   ok  = 0;
    for (int i = 0; i < 32; i++) {
        uint8_t b[6];
        if (i2c_read(MPU_REG_ACCEL_X, b, 6u)) {
            int16_t ax = (int16_t)((b[0] << 8) | b[1]);
            int16_t ay = (int16_t)((b[2] << 8) | b[3]);
            int16_t az = (int16_t)((b[4] << 8) | b[5]);
            float axf = (float)ax / 16384.0f, ayf = (float)ay / 16384.0f, azf = (float)az / 16384.0f;
            float pitch = atan2f(-axf, sqrtf(ayf * ayf + azf * azf)) * 57.29578f;
            sum += pitch;
            ok++;
        }
        HAL_Delay(5);
    }
    if (ok == 0) return false;

    g_pitch_zero = sum / (float)ok;
    g_pitch_lpf  = g_pitch_zero;
    g_lpf_inited = false;
    return true;
}

/* 用途：读加速度算俯仰角（0.1°，含低通滤波） */
bool bsp_mpu_read_pitch(int16_t *pitch_dd)
{
    uint8_t b[6];
    /* 偶发丢包很常见，读三次再判失败，避免一次抖动就进故障 */
    if (!i2c_read(MPU_REG_ACCEL_X, b, 6u) &&
        !i2c_read(MPU_REG_ACCEL_X, b, 6u) &&
        !i2c_read(MPU_REG_ACCEL_X, b, 6u)) return false;

    int16_t ax = (int16_t)((b[0] << 8) | b[1]);
    int16_t ay = (int16_t)((b[2] << 8) | b[3]);
    int16_t az = (int16_t)((b[4] << 8) | b[5]);

    float axf = (float)ax / 16384.0f;
    float ayf = (float)ay / 16384.0f;
    float azf = (float)az / 16384.0f;
    float pitch = atan2f(-axf, sqrtf(ayf * ayf + azf * azf)) * 57.29578f - g_pitch_zero;

    /* 一阶低通，抑制舵机抖动带来的加速度噪声；系数越小越平滑但越滞后 */
    if (!g_lpf_inited) { g_pitch_lpf = pitch; g_lpf_inited = true; }
    else               { g_pitch_lpf += 0.25f * (pitch - g_pitch_lpf); }

    *pitch_dd = (int16_t)(g_pitch_lpf * 10.0f);
    return true;
}


/* ------------------------------------------------------------- USB CDC */

static tx_ring_t     g_tx;
static uint8_t       g_txbuf[64];
static uint16_t      g_txlen;
static uint16_t      g_txoff;

/* 用途：复位 USB 发送队列（拔插后调用） */
void bsp_usb_reset(void)
{
    tx_ring_init(&g_tx);
    g_txlen = 0;
    g_txoff = 0;
}

/* 用途：CDC 发送：先入队，非阻塞 */
int bsp_usb_send(const uint8_t *data, uint16_t len)
{
    return tx_ring_push(&g_tx, data, len) ? 0 : -1;
}

/* 用途：把 CDC 发送队列推给主机 */
void bsp_usb_poll(void)
{
    /* 拔掉/还没枚举：清掉残留直接返回。这一步是 T5a"拔插 1 秒内自动重连"的关键，
     * 否则 CDC 的 TxState 会一直为 1，之后所有包都发不出去。 */
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
        bsp_usb_reset();
        return;
    }

    /* 上一包还没发完，先别塞新的 */
    if (g_txoff < g_txlen) {
        if (CDC_Transmit_FS(&g_txbuf[g_txoff], (uint16_t)(g_txlen - g_txoff)) != USBD_OK) return;
        g_txoff = g_txlen;
    }

    uint16_t n = tx_ring_pop(&g_tx, g_txbuf, (uint16_t)sizeof(g_txbuf));
    if (n == 0u) return;
    g_txlen = n;
    g_txoff = 0;
    if (CDC_Transmit_FS(g_txbuf, n) == USBD_OK) g_txoff = g_txlen;
}

/* ------------------------------------------------- USART1（CH340 兜底链路） */

static tx_ring_t g_utx;
static uint8_t   g_uart_rx_byte;

static void console_feed(char c);

/* 用途：串口收到字节：先解析文本命令，再喂协议 */
void bsp_uart_on_rx(const uint8_t *data, uint32_t len)
{
    static proto_parser_t parser;
    static bool           inited;
    proto_msg_t           msg;

    if (!inited) { proto_parser_reset(&parser); inited = true; }
    for (uint32_t i = 0; i < len; i++) {
        console_feed((char)data[i]);
        if (proto_parser_feed(&parser, data[i], &msg)) {
            extern void ctrl_on_frame(const proto_msg_t *msg);
            ctrl_on_frame(&msg);
        }
    }
}

/* 用途：USART1 接收中断回调，重新武装接收 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        bsp_uart_on_rx(&g_uart_rx_byte, 1u);
        (void)HAL_UART_Receive_IT(&huart1, &g_uart_rx_byte, 1u);
    }
}

/* ---- 串口文本命令：p<脉宽> 强行覆盖底座脉宽，p/p0 取消 ---- */
static uint16_t g_manual_us;

/* 用途：取手动脉宽覆盖值（串口 p 命令） */
uint16_t bsp_manual_base_pulse(void) { return g_manual_us; }

static bool g_zero_req;

/* 用途：取一次“定零”请求（串口 z 命令） */
bool bsp_zero_requested(void)
{
    if (!g_zero_req) return false;
    g_zero_req = false;
    return true;
}

/* 用途：串口文本命令解析：p/z/b/v/k/c */
static void console_feed(char c)
{
    static char line[16];
    static uint8_t n;

    if (c == '\r') return;
    if (c != '\n') {
        if (c < 32 || c > 126) { n = 0u; return; }   /* 二进制帧里的字节直接丢弃 */
        if (n < (uint8_t)(sizeof(line) - 1u)) line[n++] = c;
        return;
    }
    line[n] = '\0';
    n = 0;

    if ((line[0] == 'v') || (line[0] == 'V') || (line[0] == 'k') || (line[0] == 'K') ||
        (line[0] == 'c') || (line[0] == 'C')) {   /* v<速度> k<启动ms> c 查看 */
        extern void ctrl_set_base_cal(int32_t, int32_t);
        extern void ctrl_get_base_cal(int32_t *, int32_t *);
        int32_t v = 0;
        uint8_t i2 = 1;
        int32_t spd = 0, st = -1;
        while (line[i2] >= '0' && line[i2] <= '9') { v = v * 10 + (line[i2] - '0'); i2++; }
        ctrl_get_base_cal(&spd, &st);
        if (line[0] == 'v' || line[0] == 'V') { if (i2 > 1u) ctrl_set_base_cal(v, -1); }
        else if (line[0] == 'k' || line[0] == 'K') { if (i2 > 1u) ctrl_set_base_cal(0, v); }
        ctrl_get_base_cal(&spd, &st);
        bsp_debug_printf("base cal: speed=%ld deg/s start=%ld ms\r\n", (long)spd, (long)st);
        return;
    }

    if ((line[0] == 'b') || (line[0] == 'B')) {   /* b<角度>：只动底座 */
        int32_t v = 0;
        uint8_t k = 1;
        while (line[k] >= '0' && line[k] <= '9') { v = v * 10 + (line[k] - '0'); k++; }
        if (k > 1u) {
            extern void ctrl_move_base(int16_t deg_dd);
            ctrl_move_base((int16_t)(v * 10));
            bsp_debug_printf("base -> %ld deg\r\n", (long)v);
        }
        return;
    }

    if ((line[0] == 'z') || (line[0] == 'Z')) {   /* 当前位置定为零 */
        g_zero_req = true;
        bsp_debug_printf("zero requested\r\n");
        return;
    }

    if (line[0] != 'p' && line[0] != 'P') return;

    uint32_t v = 0;
    uint8_t  i = 1;
    while (line[i] >= '0' && line[i] <= '9') { v = v * 10u + (uint32_t)(line[i] - '0'); i++; }
    if (i == 1u) return;                      /* 只有 p 没有数字，忽略 */

    if (v >= 500u && v <= 2500u) {
        g_manual_us = (uint16_t)v;
        bsp_debug_printf("manual base = %u us\r\n", (unsigned)g_manual_us);
    } else {
        g_manual_us = 0u;
        bsp_debug_printf("manual base off\r\n");
    }
}

/* CubeMX 没在 .ioc 里开 USART1 中断，这里自己开，省得动 .ioc */
/* 用途：USART1 中断入口，交给 HAL 处理 */
void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart1);
}

/* 和之前的可用版本保持一致：直接用 HAL 的阻塞发送，不自己轮询寄存器。
 * 一帧 23 字节在 115200 下约 2ms，20~40Hz 只占几个百分点的 CPU，够用且不会出怪问题。 */
/* 用途：阻塞发送一个字节 */
static void uart_putc_blocking(char c)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&c, 1u, 10u);
}

/* 用途：阻塞发送一个字符串 */
static void uart_puts_blocking(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 50u);
}

/* 用途：把串口发送队列全部推出去 */
static void uart_drain(void)
{
    uint8_t  buf[32];
    uint16_t n;
    while ((n = tx_ring_pop(&g_utx, buf, (uint16_t)sizeof(buf))) > 0u) {
        HAL_UART_Transmit(&huart1, buf, n, 20u);
    }
}

/* ------------------------------------------------------------- 链路层 */

/* 用途：一帧同时入 USB 与串口两个队列 */
void bsp_link_send(const uint8_t *data, uint16_t len)
{
    (void)tx_ring_push(&g_tx, data, len);      /* USB CDC */
    (void)tx_ring_push(&g_utx, data, len);     /* USART1  */
}

/* 用途：主循环推进两条链路的发送 */
void bsp_link_poll(void)
{
    bsp_usb_poll();
    uart_drain();
}

/* ------------------------------------------------------------- 杂项 */

/* 用途：板级初始化：时基、PWM、串口、I2C 探针 */
void bsp_init(void)
{
    tx_ring_init(&g_tx);
    g_txlen = 0;
    g_txoff = 0;

    tx_ring_init(&g_utx);

    /* 编译时间戳：上电就能看出烧的是不是最新那份 */
    bsp_debug_printf("[fw] built %s %s\r\n", __DATE__, __TIME__);

    {   /* I2C 探针：读 MPU 的 WHO_AM_I。刚上电总线还没稳，重试几次再下结论 */
        uint8_t who = 0;
        bool ok = false;
        for (uint8_t i = 0; i < 5u; i++) {
            if (HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(0x68u << 1), 0x75u,
                                 I2C_MEMADD_SIZE_8BIT, &who, 1u, 20u) == HAL_OK) {
                ok = true;
                break;
            }
            HAL_Delay(5u);
        }
        if (ok) {
            bsp_debug_printf("[i2c] mpu whoami=0x%02X\r\n", (unsigned)who);
        } else {
            bsp_debug_printf("[i2c] mpu NO resp: PB6=SCL PB7=SDA 3V3 AD0=GND\r\n");
        }
    }


    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

    /* USART1 接收中断：CubeMX 里没开 NVIC，这里补上 */
    HAL_NVIC_SetPriority(USART1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    (void)HAL_UART_Receive_IT(&huart1, &g_uart_rx_byte, 1u);

    /* 开机第一行，直写串口。看到这一行 = 代码在跑 + USART1 通 + 端口对；
     * 看不到就说明问题在烧录/接线/端口，跟后面的业务代码无关。 */
    uart_puts_blocking("\r\n[uart] direct ok, 115200 8N1\r\n");

    /* 节拍不用额外定时器：main 里 while(1) 每 1ms 调一次 ctrl_tick_1ms() 即可
     * （HAL 的 SysTick 就是那个 1ms 时基，不额外占用 TIM3，也不在中断里做 I2C）。 */
}

/* 用途：毫秒时基（HAL_GetTick） */
uint32_t bsp_millis(void) { return HAL_GetTick(); }


/* 用途：按极性点亮/熄灭 LED */
void bsp_led_set(bool on)
{
    /* 蓝板 PC13 是低电平点亮 */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/* 用途：读按键，按下返回 true */
bool bsp_key_pressed(void)
{
    return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_RESET;
}

/* 调试打印直发（阻塞）。理由是：printf 只在开机和按键时出现，
 * 让它在任何状态下都能出字，比"省这点时间"重要得多。 */
/* 用途：printf 重定向后的单字节输出 */
void bsp_debug_putc(char c)
{
    uart_putc_blocking(c);
}

/* 用途：阻塞式调试打印（走 USART1） */
void bsp_debug_printf(const char *fmt, ...)
{
    char    buf[128];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)n, 50u);
    }
}

/* ---- USB 收到的字节，直接喂给协议解析器 ---- */
/* 用途：USB 收到的数据交给文本命令与协议解析 */
void bsp_usb_on_rx(const uint8_t *data, uint32_t len)
{
    static proto_parser_t parser;
    static bool           inited;
    proto_msg_t           msg;

    if (!inited) { proto_parser_reset(&parser); inited = true; }

    for (uint32_t i = 0; i < len; i++) {
        console_feed((char)data[i]);
        if (proto_parser_feed(&parser, data[i], &msg)) {
            extern void ctrl_on_frame(const proto_msg_t *msg);
            ctrl_on_frame(&msg);
        }
    }
}