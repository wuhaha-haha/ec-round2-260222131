# 电控二轮考核 · 四自由度舵机机械臂（ec-round2-260222131）

STM32F103C8T6 + CubeMX/CMake 工程，实现四路 50Hz 舵机 PWM、多轴同步插补、协议 V1.0 二进制通信、
状态机与故障处理。底座为 360° 连续舵机，采用时间推算定位（方案取舍见设计说明第 3 节）。

## 一、环境与构建

| 项 | 版本 |
| --- | --- |
| MCU | STM32F103C8T6，72MHz（APB1 36MHz） |
| CubeMX | 6.12 及以上（`.ioc` 在仓库根目录，可用它重新生成对照） |
| CMake | 3.22 及以上 + Ninja |
| 编译器 | arm-none-eabi-gcc 14.2.1（STM32CubeCLT / Arm GNU Toolchain） |
| C 标准 | C17（`CMAKE_C_STANDARD 17`） |

构建预设见 `CMakePresets.json`，提供 **Debug / Release** 两个预设：

```powershell
cd <仓库根目录>
cmake --build --preset Debug      # 产物 build/Debug/robot_arm.elf
cmake --build --preset Release
```

主机自测（不依赖硬件，验证协议/插补/限位/状态机）：

```powershell
powershell -ExecutionPolicy Bypass -File .\App\build_test.ps1
# 期望：检查项 4816 个，失败 0 个 -> 全部通过
```

## 二、接线表

| 功能 | 引脚 | 外设配置 | 说明 |
| --- | --- | --- | --- |
| 底座 PWM | PA15 | TIM2_CH1 | 360° 连续舵机（脉宽=转速），部分重映射 1 |
| 肩 PWM | PB3 | TIM2_CH2 | 角度舵机 |
| 肘 PWM | PA2 | TIM2_CH3 | 角度舵机 |
| 夹爪 PWM | PA3 | TIM2_CH4 | 角度舵机 |
| 调试串口 | PA9 / PA10 | USART1 | 115200 8N1，接 CH340 |
| MPU6050 | PB6 / PB7 | I2C1 | SCL/SDA，地址 0x68（AD0→GND） |
| 上位机 | PA11 / PA12 | USB CDC | 与串口共用同一套协议解析 |
| 下载调试 | PA13 / PA14 | SWD | ST-Link，只接 SWDIO/SWCLK/GND |
| LED | PA0 | GPIO 输出 | 外接 LED（板上仅有电源指示灯） |
| 按键 | PB0 | GPIO 输入上拉 | 外接轻触开关到 GND |

供电：舵机用**独立 5V/2A 电源**（与主控单点共地），主控由 USB-C 5V 供电、板载 LDO 转 3.3V。
详细依据见《供电与接口安全检查表》。

## 三、协议实现说明

- 帧格式：`0xA5 | type | len | payload | CRC8`，多字节小端，角度单位 0.1°（int16），CRC8 多项式 0x07、初值 0x00。
- 帧类型：`0x10` 状态帧（19B，40Hz）、`0x20` 目标帧（11B）、`0x21` 模式（0 手动/1 自动/2 回零/3 清故障）、
  `0x22` 急停、`0x23` 心跳（原样回发）、`0x24` 版本。
- 双链路：USB CDC 与 USART1 各自维护解析器，收到后调用同一个 `ctrl_on_frame()`，协议与传输层解耦。
- 解析容错：非帧头字节直接丢弃可重同步；长度字段非法时丢弃并保留当前字节（它可能是真帧头）；
  CRC 错误整帧丢弃、不回复、不计超时。
- 实现位置：`App/src/protocol.c`；勘误与 CRC 复算见 `App/docs/协议勘误.md`。

## 四、提交物索引

| 内容 | 文件 |
| --- | --- |
| 提交清单（逐项对应任务书） | [`App/docs/提交清单.md`](App/docs/提交清单.md) |
| 设计说明（1~2 页，5.3） | [`App/docs/submit/1-设计说明（2页）.pdf`](App/docs/submit/1-设计说明（2页）.pdf) |
| 设计说明（详细版，附录用） | [`App/docs/submit/1b-设计说明（详细）.pdf`](App/docs/submit/1b-设计说明（详细）.pdf) |
| 供电与接口安全检查表（1.5） | [`App/docs/submit/2-供电与接口安全检查表.pdf`](App/docs/submit/2-供电与接口安全检查表.pdf) |
| 标注过的开发板原理图（1.5） | [`App/docs/submit/3-主控板原理图（已标注）.pdf`](App/docs/submit/3-主控板原理图（已标注）.pdf) |
| 状态机迁移图（T6） | [`App/docs/submit/状态机迁移图.png`](App/docs/submit/状态机迁移图.png) |
| 系统框图 | [`App/docs/submit/系统框图.png`](App/docs/submit/系统框图.png) |
| 函数速查表（85 个函数） | [`App/docs/函数速查表.md`](App/docs/函数速查表.md) |

## 五、演示视频

- 链接：⟨填写视频链接；若现场演练则注明"现场演示"⟩

## 六、AI 使用记录

AI 参与范围、采用/未采用方案、验证方式与对应提交号，全部记录在仓库根目录
[`AI.MD`](AI.MD)。未在 AI.MD 中记录或记录与实际不符的部分，按任务书附件三第 5 节处理。

## 七、目录结构

```
Core/ Drivers/ Middlewares/ USB_DEVICE/   CubeMX 生成
App/inc App/src App/port                  应用逻辑与板级实现
App/test App/build_test.ps1               主机自测
App/docs/                                 设计与检查文档（Markdown）
App/docs/submit/                          提交用 PDF / 图
robot_arm.ioc                             CubeMX 工程文件
CMakeLists.txt CMakePresets.json          构建配置
AI.MD                                     AI 使用记录
```
