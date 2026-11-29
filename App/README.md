# App —— 固件源码（STM32F103C8T6，四自由度机械臂）

协议层、插补、限位、状态机全部与硬件解耦，可以在 PC 上跑完 4800+ 项自检；
板级只留一层 `bsp_*` 接口，由 CubeMX 工程实现。

## 目录

```
inc/            头文件（config.h 集中所有标定参数与时序常量）
src/            纯逻辑，不 include 任何 HAL 头
  protocol.c    帧编解码 + CRC8（与任务书附件一逐字节对齐）
  servo_map.c   角度 <-> 脉宽、软限位（三个角度舵机）
  interp.c      多轴同步插补：阶跃 / 梯形 / S 曲线
  control.c     状态机 + 底座时间推算 + 看门狗 + 40Hz 上报 + 急停 + 串口命令
  tx_ring.c     发送环形缓冲（满了丢最旧，不阻塞节拍）
  config.c      关节标定表（T3 的分基本在这张表）
port/
  bsp_f103.c    上板实现（PWM / I2C / USB CDC / USART1 / 串口命令）
  bsp_stub.c    PC 自测用的假板子
test/
  test_main.c   CRC、帧、重同步、映射、插补同步、限位、急停、MPU 掉线
```

**底座说明**：360° 连续舵机的脉宽是转速不是角度，原 AS5600 磁编码器闭环在本机不可用
（模拟输出半量程、噪声 ±3°、跨零点饱和），改为**时间推算 + 上电自动定零**。
详见 `docs/设计说明.md` 第 4 节、`docs/底座标定.md`。

## 一、本机自检

```powershell
powershell -ExecutionPolicy Bypass -File .\build_test.ps1
```

期望最后一行：`检查项 4816 个，失败 0 个 -> 全部通过`。

## 二、编译固件

```powershell
cd D:\robot_arm\robot_arm
cmake --build --preset Debug
# 产物：build/Debug/robot_arm.elf
```

## 三、串口命令（115200 文本模式，每条带回车）

| 命令 | 作用 |
| --- | --- |
| `z` | 把当前位置定为零 |
| `b90` | 只让底座转到 90° |
| `p1500` / `p0` | 强制底座输出某脉宽 / 取消 |
| `v317` | 在线改底座速度 °/s |
| `k21` | 在线改启动补偿 ms |
| `c` | 查看当前标定值 |

## 四、文档

| 文件 | 内容 |
| --- | --- |
| `docs/设计说明.md` | 架构、插补、底座方案与取舍、失效处理 |
| `docs/状态机.md` | 四态迁移图与条件表 |
| `docs/协议勘误.md` | 任务书附件一的两处勘误 |
| `docs/底座标定.md` | 底座定零与速度标定流程 |
| `docs/代码导读.md` | 一周读懂代码的顺序与高频问答 |
| `docs/演示脚本.md` | 5 分钟演示分镜 |
| `docs/待办.md` | 还没做的小改动 |
