# 固件骨架（STM32F103C8T6 · 四自由度 + 360° 底座闭环）

协议层、插补、标定、状态机、AS5600 闭环全部与硬件解耦，在 PC 上就能跑完 4830 项自检；
板级部分只留一层 `bsp_*` 接口，由你的 CubeMX 工程实现。

## 目录

```
inc/            对外头文件（config.h 里全是标定参数和时序常量）
src/            纯逻辑，不 include 任何 HAL 头
  protocol.c    帧编解码 + CRC8（与任务书附件一逐字节对齐）
  servo_map.c   角度 <-> 脉宽，软限位（三个角度舵机用）
  interp.c      多轴同步插补：阶跃 / 梯形 / S 曲线
  as5600.c      磁编码器 12 位角度 -> 连续 0.1°，跨 0 点展开 + 最短路径
  base_ctrl.c   360° 连续舵机的位置闭环（PI + 死区前馈 + 误差死区）
  control.c     状态机 + 底座闭环调度 + 看门狗 + 40Hz 上报 + 急停
  tx_ring.c     USB 发送环形缓冲（满了丢最旧，不阻塞节拍）
  config.c      关节标定表（T3 的分基本在这张表）
port/
  bsp_f103.c    上板用（HAL 模板，挂进你的工程编译）
  bsp_stub.c    PC 测试用假板子
test/
  test_main.c   用例：CRC、帧、重同步、映射、插补同步性、AS5600 展开、
                底座闭环仿真、限位、急停、MPU/编码器掉线
```

## 一、先在本机跑通

```powershell
powershell -ExecutionPolicy Bypass -File .\build_test.ps1
```

期望最后一行：`检查项 4830 个，失败 0 个 -> 全部通过`，
并且中间会打印一行底座闭环仿真结果：到位时间、稳态误差、过冲、换向次数。

## 二、合并进你的 CubeMX 工程

CubeMX 生成的是 CMake 工程，**不要改 `cmake/stm32cubemx/CMakeLists.txt`**（任务书 2.4 第 5 条）。
在根目录 `CMakeLists.txt` 里加：

```cmake
    ${CMAKE_SOURCE_DIR}/src/config.c
    ${CMAKE_SOURCE_DIR}/src/protocol.c
    ${CMAKE_SOURCE_DIR}/src/servo_map.c
    ${CMAKE_SOURCE_DIR}/src/interp.c
    ${CMAKE_SOURCE_DIR}/src/as5600.c
    ${CMAKE_SOURCE_DIR}/src/base_ctrl.c
    ${CMAKE_SOURCE_DIR}/src/tx_ring.c
    ${CMAKE_SOURCE_DIR}/src/control.c
    ${CMAKE_SOURCE_DIR}/port/bsp_f103.c
    # 以及 target_include_directories 里加 ${CMAKE_SOURCE_DIR}/inc
    # target_link_libraries 里加 m（用了 atan2f/sqrtf）
```

## 三、CubeMX 里要配的东西

| 外设 | 配置 | 说明 |
| --- | --- | --- |
| TIM2 | PWM CH1~CH4，PSC=71，ARR=19999，**部分重映射 1** | 实际引脚：PA15 / PB3 / PA2 / PA3 |
| SYS | Debug = **Serial Wire** | PA15/PB3 原本是 JTAG 脚，选 Serial Wire 才能让给 TIM2 |
| I2C1 | Fast Mode 400kHz | PB6=SCL，PB7=SDA；MPU6050(0x68) 与 AS5600(0x36) 同总线 |
| USART1 | 115200 8N1 | PA9/PA10，接 CH340，调试打印 |
| USB | Device FS，CDC | PA11/PA12 |
| GPIO | PA0 输出（LED，低电平亮）、PB0 上拉输入（按键） | 按你现有接法 |

> 节拍不需要额外定时器：HAL 的 SysTick 本来就在 1ms 跳一次，`while(1)` 里靠它驱动
> `ctrl_tick_1ms()` 就行（插补 1kHz、底座闭环 200Hz）。这样 I2C 不会在中断里阻塞时基。

> 你现在 `.ioc` 里 TIM2_CH1 被配到了 **PA15（部分重映射 1）**，只开了一路。
> 四路一起用时 PA15/PB3 会和 SWD 抢引脚，建议改回默认映射用 PA0~PA3，只留 SWD。

AS5600 接线：VCC→3.3V（别接 5V）、GND→GND、SCL→PB6、SDA→PB7，磁铁装在底座转轴上，
轴向对正、间隙 1~3mm。**一定要先读一次 0x0E 确认读数随转动连续变化**，再谈闭环。

## 四、三处挂钩

```c
/* main.c */
#include "bsp.h"
#include "control.h"

int main(void) {
    HAL_Init(); SystemClock_Config();
    MX_GPIO_Init(); MX_TIM2_Init(); MX_TIM3_Init();
    MX_I2C1_Init(); MX_USART1_UART_Init(); MX_USB_DEVICE_Init();

    bsp_init();          /* 起四路 PWM */
    ctrl_init();         /* 上电回零（底座靠 AS5600 直接定位） */

    uint32_t tick = HAL_GetTick();
    while (1) {
        /* 1ms 节拍：插补 + 底座闭环 + 上报全在这里面 */
        uint32_t now = HAL_GetTick();
        if (now != tick) { tick = now; ctrl_tick_1ms(); }
        bsp_usb_poll();  /* 把队列里的状态帧推给 USB */
    }
}
```

`bsp_f103.c` 里已写好 `bsp_usb_on_rx()`，在 `usbd_cdc_if.c` 的 `CDC_Receive_FS()` 里调用它即可。
注意你 `main.c` 里原有的 `crc8()` 要删掉（和 `protocol.c` 重名），`__io_putchar()` 保留没问题。

## 五、底座闭环怎么调（AS5600 + 360° 舵机）

顺序不要乱：

> AS5600 没到也能跑：开机探测不到编码器时，底座只输出停转信号，其它三轴和上报完全正常；
> 编码器装上后**重新上电**就自动切闭环，不用改代码也不用重编译。

1. **STOP 实测**：发 1500µs，看它是不是真停。不停就左右挪 5µs 找真正的停转点，改 `BASE_STOP_US`。
2. **DEAD 实测**：发 1495 / 1505 看动不动，动就说明死区小于 5µs；一般 SG90 类连续舵机在 ±10~30µs。
3. **KP**：从 0.5 开始加，加到"给 10° 能明显转过去"但不来回晃。太大就是你现在遇到的那种低频摆。
4. **KI**：加 0.5 左右消静差；如果出现缓慢爬行后过冲，说明 KI 偏大。
5. **误差死区** `BASE_ERR_DEAD_DD`：决定停得多准，默认 0.4°，想更准就减小，但太小会轻微抖。

仿真里这套参数的表现：90° 阶跃 **690ms 到位，稳态误差 0.31°，过冲 0**，无换向抖动。
真实舵机有齿轮间隙和静摩擦，误差会比仿真差一点，验收判据 ≤1° 是够的。

## 六、代码行为（答辩要能讲）

- **插补**：四轴共用一条归一化曲线，天然同起同停；时长太短自动拉长到各轴 vmax 允许的最短时间。
- **底座**：插补给出角度设定值，200Hz 闭环跟；上报的底座角度是 **AS5600 实测值**，不是指令值。
- **限位**：角度关节先钳到软限位再规划，脉宽再夹到 500~2500µs，双保险。
- **超时**：3s 没收到 `0x20` 或心跳 → 保持姿态并置 bit5。
- **MPU 掉线**：连续 1s → 停输出 + bit4/bit2 + 故障态；恢复 200ms 后自动退出。
- **AS5600 掉线**：连续 300ms → 底座立刻回 STOP + 故障态；连续 3 拍读回来自动恢复。
- **急停**：`0x22=1` 立即冻结脉宽 + 底座刹停，只认 `0x21=3` 复位。

## 八、验收对照：每一条判据的代码在哪

| 编号 | 判据 | 代码位置 | 怎么验 |
| --- | --- | --- | --- |
| T0 | 编译烧录、串口自检（工程名/时钟/复位原因）、LED 1Hz、按键 | `main.c` 的 `boot_selfcheck()` / 主循环 | 上电看串口那五行；短按按键看 `LED mode:` 打印 |
| T1 | 四路 50Hz，500~2500µs，分辨率 <1µs | `servo_map.c` + `bsp_pwm_set_us()` | 示波器四通道，分别发 500/1500/2500 |
| T2 | 同起同停、角速度无跳变、插补 ≥200Hz | `interp.c` | 上位机波形；单测里已断言同步与单调 |
| T3 | 越界钳位、零位/方向/软限位参数、上电回零 | `servo_map.c` 的 `servo_clamp()` + `config.c` 表 + `start_homing()` | 发 3000 看是否停在限位；断电重启对比零位 |
| T4 | 倾角误差 ≤3°、拔线 1s 停机并上报 | `bsp_mpu_read_pitch()` + `control.c` 看门狗 | 手扳小臂看上位机 pitch；拔 SDA 停 2 秒 |
| T5a | 40Hz 定长帧、拔插重连、坏帧丢弃 | `protocol.c` + `tx_ring.c` + `bsp_usb_poll()` | 连跑 10 分钟看帧计数；拔插 USB；发坏 CRC |
| T6（选做） | 四态、按键切换、故障显式复位 | `control.c` 状态机 + `main.c` 长按逻辑 | 长按 1.2s 看 `mode:` 打印；急停后长按清除 |

**没做的选做项**：T5b（Custom HID）需要在 CubeMX 里加 HID 类并重写报告描述符，
协议层已经和传输层分离，接的时候只改 `bsp`，协议与业务不用动。
A1（逆解）需要连杆长度和末端坐标系定义，协议里也没有 xyz 指令帧，属于要单独加协议扩展的工作。

## 九、上位机联调顺序

1. 只发 `0x21 = 01`（自动），看状态帧 bit0 变 1；
2. 再发 `0x20`，四个关节给同一组角度，看 3D 模型动；
3. 逐步加大行程，观察波形有没有台阶（有台阶说明 duration 太短，被限速拉长了）；
4. 最后测急停 `0x22=01`，确认上位机故障位亮、机械臂立刻停。

## 十、已知限制（写进设计说明，别藏着）

1. 肩/肘/夹爪是 SG90 开环，"实际角度"就是最后一次下发的角度，没有真实位置反馈。
2. 底座有 AS5600 绝对角度，断电重启位置不丢，这是它比另外三轴强的地方。
3. 任务书没给"目标越限"专门的状态位（bit6/7 要求填 0），越限只做钳位不置位；
   `ctrl_limit_hit()` 留给调试与设计说明引用，答辩时主动说明这个取舍。
4. `port/bsp_f103.c` 的句柄名要与你的 `.ioc` 对齐；已在本机用你的工程编译链接通过。
5. 底座参数是按仿真模型整定的，真机必须重测 STOP / 死区 / Kp，不能直接信默认值。
