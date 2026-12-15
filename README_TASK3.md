# Robomini F401CCU6 — 任务三 双轴总线舵机角度控制

## 当前状态

- 目标：在 STM32F401CCU6 空白 CubeIDE 工程中实现任务三“云台动力设备角度控制”的双轴演示版本。
- 当前控制 **总线舵机 000 + 001**：本说明先约定 000 为水平/底座轴、001 为俯仰轴；机械上哪根装哪轴由你决定，软件只按 ID 控制。
- 单轴 000 已经在实物上验证通过；双轴代码已通过 `arm-none-eabi-gcc` 编译链接，**001 和双轴同步动作尚待上电实测**。
- 时钟保留空白工程的 **HSI 16 MHz**，USART1/USART2 均为 **115200 8N1**。空白工程原时钟配置未改动。
- 上电后**不会自动发送舵机位置命令**，必须由电脑发送命令后才动作。

## 接线

### 1. PC 调试串口（USB-TTL → F401 USART1）

| USB-TTL | F401CCU6 | 说明 |
|---|---|---|
| TXD | PA10 / USART1_RX | 交叉连接 |
| RXD | PA9 / USART1_TX | 交叉连接 |
| GND | GND | 必须共地 |
| VCC/3V3 | 不接（除非只由该模块给板子供电） | 板子已由 ST-Link/USB 供电时不要重复供电 |

- USB-TTL 模块的 TX/RX 逻辑电平需为 **3.3V**；若模块有 3V3/5V 跳线，选 3V3。
- 只接 TX、RX、GND 三根线即可。串口软件设 **115200、8N1、无流控**。

### 2. ZLink 总线转接板（F401 USART2 → ZLink TTL）

| F401CCU6 | ZLink TTL 口 | 说明 |
|---|---|---|
| PA2 / USART2_TX | RXD | F401 发，ZLink 收 |
| PA3 / USART2_RX | TXD | ZLink 发，F401 收 |
| GND | GND | 必须共地 |
| — | 5V | 不接 F401 的 3.3V 电源 |

- ZLink 红色跳线必须选 **功能二：TTL 串口 ↔ 总线（TTL↔ZX）**。
- ZLink 的电源/总线口接 8.4V 模块输出；总线舵机 000、001 依次串联到 ZLink 总线口（GND/VIN/DAT）。
- 加装 001 前先断电，确认 001 的 ID 不是 000 的重复 ID；可用 `PID 1` 检查，如果读不到/返回 000 说明 ID 不对。
- ZLink 的 TTL 信号若实测为 5V，需加 3.3V 电平转换；不要长期把 5V 直接接到 F401。

### 3. ST-Link V2（SWD 烧录/调试）

| ST-Link | F401CCU6 |
|---|---|
| SWDIO | PA13 |
| SWCLK | PA14 |
| GND | GND |
| 3.3V | 仅作为电源或电压参考，按板子供电方式只保留一个电源 |

- 板子已用 USB/其他 3.3V 供电时，ST-Link 的 3.3V 不要和板载 3.3V 对着供电；只接 GND、SWDIO、SWCLK。
- 也可以用板载 Micro-USB/Type-C 供电，但烧录使用 ST-Link。

### 4. 舵机供电

```text
4S 锂电池 → 晒邦 8.4V/5A DC-DC → ZLink 电源 + 总线舵机 000/001 VIN
F401、ZLink、8.4V 模块、舵机必须共地
```

- 总线舵机不能靠电脑 USB 5V 或 F401 3.3V 供电。
- 4S 平衡头（5 针）只用于充电，工作时悬空、绝缘。
- 舵机默认按 **270° 位置模式、P 500~2500、中位 1500** 处理；若 `PMOD` 返回 5~8，说明舵机在 360° 马达模式，先改回 1。

## 串口命令（PC → F401）

```text
HELP / ?                     显示命令
STATUS                       显示两轴最近命令状态
A <P> [T]                   轴 000，例：A 1600 1000
B <P> [T]                   轴 001，例：B 1400 1000
AANGLE <deg> [T]            轴 000 相对中位的角度，-135..+135
BANGLE <deg> [T]            轴 001 相对中位的角度，-135..+135
BOTH <P0> <P1> [T]           两轴同步到 P0/P1，使用同一个 T
BOTHANGLE <deg0> <deg1> [T]  两轴同步按角度运动
CENTER [0|1] / HOME          不写轴号时两轴一起回中，写 0/1 只回一轴
MOVE <P> [T]                 兼容旧命令，等价于 A <P> [T]
ANGLE <deg> [T]              兼容旧命令，等价于 AANGLE
T <ms>                       设置默认 T，1..9999
STOP                         广播停止 #255PDST!
VER / PID / PRAD / PMOD [0|1] 查询一个轴，默认 000
LIMIT [0|1]                  显示软件限位
#... / {...} / $...          原样转发给 ZLink（调试用）
```

- `A`/`B`/`AANGLE`/`BANGLE` 不写 T 时，程序根据该轴 P 变化量估算一个 400~3000 ms 的 T。
- `BOTH`/`BOTHANGLE` 不写 T 时，取两轴估算时间的较大值；两轴使用同一个 T，保证同时开始、同时结束。
- `BOTH` 发送的是 `{#000P....T....!#001P....T....!}` 组命令；两轴不同 T 时不算同步。
- `T 0` 在位置模式下不推荐，软件只接受 1~9999 ms。
- 360° 模式下手动位置控制不成立；先 `PMOD` 确认模式。
- 位置命令 `#000P1500T1000!` 按手册**不返回数据**；判断通信是否正常用 `VER`/`PID`/`PRAD`（这些查询会返回 `#...!`）。

## 代码文件

- `Core/Src/app.c`：USART1/USART2 初始化、双轴命令解析、P/T 转换、同步组命令、查询、停止。
- `Core/Inc/app.h`：应用入口声明。
- `Core/Src/main.c`：只增加了 `#include "app.h"`、`App_Init()`、`App_Loop()`。
- `Core/Inc/stm32f4xx_hal_conf.h`：启用 `HAL_UART_MODULE_ENABLED`。
- `Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c`：从同板串口例程补齐的 HAL UART 驱动。
- `Robomini.ioc`：已登记 USART1/USART2 和 SWD 引脚。

## 编译/烧录

- CubeIDE 打开 `D:\STM32\Robomini`，Build Debug/Release，再用 ST-Link 下载。
- 双轴预编译文件（最新）：
  `C:\Users\朋朋\Desktop\云台控制\build_f401_dual\Robomini.hex`
- 单轴旧版备份（不要和双轴混用）：
  `C:\Users\朋朋\Desktop\云台控制\build_f401\Robomini.hex`
- 若 CubeMX 重新生成代码：USER CODE 区域的调用会保留；如重新生成后出现 `MX_USART1_UART_Init`/`MX_USART2_UART_Init`，本项目的 `App_Init()` 仍会按 PA9/PA10、PA2/PA3 初始化串口。

## 首次上电建议顺序

1. 断电状态把 001 串联到 000 后面，确认 001 的 ID 正确；再上 8.4V 电源并共地。
2. 用 ST-Link 烧录双轴固件，确认 USB-TTL 收到 `Robomini ready: F401 task-3 dual-axis...`。
3. 发送 `VER`、`VER 1`、`PID 1`、`PMOD 1`，确认两个轴都在线且都是位置模式。
4. 先单轴验证：`A 1500 1000`、`B 1500 1000`，再 `A 1600 1000`、`B 1400 1000`，分别用 `PRAD`、`PRAD 1` 回读。
5. 双轴同步：`BOTH 1500 1500 1000` → `BOTH 1600 1400 1000` → `BOTHANGLE 30 -30 1500`，观察是否同时启动/同时到位。
6. 急停：`STOP`；异常立即断电。第一次双轴动作建议用 `T=2000~3000` 慢速。
