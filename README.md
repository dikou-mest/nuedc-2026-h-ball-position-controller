# 2026 电赛 H 题 · 滚珠位置控制系统（STM32F407VET6）

> 全国大学生电子设计竞赛 2026 年 H 题控制端。
> MaixCAM2 视觉反馈 → **位置 / 速度双环串级 PID** → Emm_V5 闭环步进电机 → 丝杠/水管执行机构，
> 配合 MPU6050 加速度前馈抑制车体加减速带来的滚珠偏移，完成题目要求的 6 个任务。
> **获省级一等奖。**

开发环境：Keil MDK (uVision5) · STM32F4xx 标准外设库 (SPL) · 状态机 + 定时中断调度
团队成员：2 人共同开发

---

## 一、硬件平台与引脚分配

| 模块 | 接口 | 引脚 | 说明 |
| :--- | :--- | :--- | :--- |
| 视觉模组 | USART3 | PB10 (TX) / PB11 (RX) | MaixCAM2，115200，11 字节定长帧 |
| 闭环步进电机 | UART5 | PC12 (TX) / PD2 (RX) | 张大头 Emm_V5 驱动，115200 |
| 姿态传感器 | I2C3 | — | MPU6050，任务 4/5/6 的加速度前馈源 |
| 备用姿态传感器 | SPI | — | ICM42688 驱动已实现 |
| 电磁铁 / 继电器 | GPIO | PC12 | 见「已知限制」第 2 条 |
| OLED 显示屏 | 软件 I2C | PC13 (SCL) / PE6 (SDA) | 菜单、参数与状态显示 |
| 按键 | GPIO | PE0 / PE1 / PE3 / PE2 | 下拉输入，低电平按下，20 ms 消抖 |
| PC 调试串口 | USART1 | PA9 / PA10 | 115200，**环形缓冲 + 发送中断**输出 |

定时：TIM5 计数时钟 1 MHz，中断周期 **10 ms**（`SYSTEM/config.h`）。

---

## 二、软件结构

```
STM32F407VET6/
├── HARDWARE/            ← 自研功能代码
│   ├── Control.c/.h          控制主体：6 个任务、双环串级 PID、前馈、补偿状态机
│   ├── PID.c/.h              位置式 / 增量式 PID，含积分限幅、输出限幅、微分滤波参数
│   ├── vision.c/.h           MaixCAM 11 字节帧解析 + 多字节同步状态机
│   ├── mpu6050.c/.h          MPU6050 驱动
│   ├── icm42688.c/.h         ICM42688 驱动（备用姿态源）
│   ├── Emm_V5.c/.h           步进电机闭环驱动协议（厂商代码，作者 ZHANGDATOU）
│   ├── MOSFET.c/.h           电磁铁 / 继电器开关控制
│   ├── Key.c/.h              按键扫描（20 ms 消抖 + 1 s 长按判定）
│   ├── oled.c/.h  oled_font.h  display.c/.h    屏幕与菜单
├── SYSTEM/              ← 系统层
│   ├── system.c/.h           系统初始化、主循环更新、MPU6050 标定与定时采样
│   ├── interrupt.c/.h        TIM5 控制中断、USART1 调试中断、USART3 视觉中断
│   ├── config.h              全部引脚宏与周期常量集中定义
│   ├── debug_uart.c/.h       调试串口：环形缓冲 + 发送中断 + 1 Hz 打印节流
│   ├── soft_iic.c/.h  delay.c/.h  common_typedef.h
├── MY/                  ← 入口与中断向量
│   ├── main.c  main.h  stm32f4xx_it.c/.h  stm32f4xx_conf.h
├── Project/             ← Keil 工程（STM32F407.uvprojx / .uvoptx）与调试配置
└── STM32/               ← STM32F4xx 标准外设库 + CMSIS
```

---

## 三、控制方案

### 1. 位置—速度双环串级

```
MaixCAM 视觉 error_cx (像素) ──► 位置环(PID) ──► 目标速度
                                                  │
MaixCAM 视觉 ball_vx (像素/30ms) ──► 速度环(PID) ──┴──► 电机位置增量 → Emm_V5
```

| 环路 | 周期 | 说明 |
| :--- | :--- | :--- |
| 速度内环 | 20 ms | 每次 TIM5 中断分频 2 拍触发 |
| 位置外环 | 40 ms | 分频 2（`CONTROL_CASCADE_POSITION_DIVIDER`），外环输出在两次更新间保持 |

`Control.h` 中通过 `CONTROL_LOOP_MODE` 可在 **纯位置环**（`CONTROL_MODE_POSITION_ONLY`，20 ms）
与 **串级模式**（`CONTROL_MODE_CASCADE`）之间切换；位置环周期的倍数也是配置项（40 ms / 60 ms）。

死区处理：`|position_error| ≤ 15 像素` 时直接置零，避免小球静止时电机来回抖动。

### 2. 加速度前馈（任务 4 / 5 / 6）

车体加减速会让滚珠相对水管产生惯性偏移，纯反馈控制在负载突变时滞后。
因此把 MPU6050 的 X 轴加速度经 **一阶低通（α = 0.20）滤波**后，按 `pulse/g` 增益前馈叠加到位置环输出上，
各任务独立配置增益与限幅：

| 任务 | 前馈增益 (pulse/g) | 前馈限幅 (pulse) |
| :--- | ---: | ---: |
| 任务 4 | −300 | 200 |
| 任务 5 | −110 | 70 |
| 任务 6 | −110 | 70 |

上电标定：静置采集 **200 个样本**（间隔 2 ms，最多重试 400 次）建立零偏，
失败则回退到预设零偏并置无效标志，前馈自动退出，不影响反馈环工作。

### 3. KEY4 一次性补偿状态机

按键触发后进入 `ARMED`，当位置误差小于触发阈值（−12 像素）时切换到 `ACTIVE`，
持续 450 ms 输出 +30 pulse 的补偿脉冲，到时自动回到 `OFF`——用于题目中要求的定点补偿动作。

### 4. 六个任务

`task1()` – `task6()` 分别对应题目要求的 6 种工况，通过 OLED 菜单选择（`tasknum`）。
其中任务 2 带 7 秒计时上限（`TASK_2_TIMER_LIMIT_S`）与固定的 −15 像素目标偏置。

---

## 四、通信协议（MaixCAM → STM32）

- 链路：USART3 @ 115200 8N1，**11 字节定长小端帧**
- 格式：Python `struct.pack("<BBiiB", 0x55, detected, error_cx_x10, ball_vx_x10, 0x77)`

| 偏移 | 字段 | 类型 | 含义 |
| :---: | :--- | :--- | :--- |
| 0 | 帧头 | `uint8` | 固定 `0x55` |
| 1 | 检测状态 | `uint8` | `1` = 检测到，`0` = 丢失 |
| 2–5 | 位置误差 | `int32` | 实际值 = `error_cx_x10 / 10.0f`（像素） |
| 6–9 | 滚珠速度 | `int32` | 实际值 = `ball_vx_x10 / 10.0f`（像素 / 30 ms） |
| 10 | 帧尾 | `uint8` | 固定 `0x77` |

接收端在 USART3 中断内以状态机逐字节同步，并显式处理 **ORE / NE / FE / PE** 错误标志，
一旦出现错误帧立即复位同步状态，避免错位后长期收不到数据。
视觉侧代码见 [maixcam2-ball-tracking](https://gitee.com/woll-to/maixcam2-ball-tracking)。

---

## 五、若干工程处理

- **不在中断里做阻塞打印**：调试串口 `debug_uart.c` 采用环形缓冲区 + 发送中断（`UART0_TxIRQHandler`），
  打印请求由定时器以 1 Hz 节流（`UART0_TimerTick` / `UART0_TakePrintRequest`），
  避免 `printf` 在中断中被阻塞而拖垮控制周期。主循环用 `__get_PRIMASK / __disable_irq / __enable_irq`
  对视觉数据做原子快照，防止中断与主循环读写撕裂。
- **模块化引脚管理**：所有引脚、周期、阈值集中在 `SYSTEM/config.h`，改硬件不必翻代码。
- **双模式可切换**：纯位置环与串级环两套控制结构通过宏切换，便于现场对比调试。

---

## 六、运行状态与已知限制

**赛果**：本控制端配合整车完成 2026 年电赛 H 题全部任务，**获省级一等奖**。

1. **`MY/main.c`（已恢复）**：交付快照中 `System_Init()` 与 `System_Update()` 两行被注释、
   `main()` 只剩一个空循环——这是现场为分模块单独调试而临时改的，实现本身是完整的
   （初始化在 `SYSTEM/system.c`，控制逻辑在 `HARDWARE/Control.c`）。
   本仓库已解除这两行注释，工程可直接编译运行。
2. **PC12 引脚复用**：`SYSTEM/config.h` 中 `MOSFET_GPIO_PIN` 与 `EMM_V5_TX_GPIO_PIN`
   都定义为 `GPIO_Pin_12`。二者不可同时启用，实际接线需按整机方案确认——
   这也是把引脚集中到 `config.h` 的意义：改一处即可重新分配。
3. **调试串口命名**：代码中 `UART0` 指板上丝印的调试串口（USART1 / PA9 / PA10），
   与芯片编号 USART1 对应，阅读时注意区分「逻辑名」与「外设名」。
4. `Project/Objects/`、`Project/Listings/`、`Project/build/`、`Project/.cmsis/`、
   `Project/.eide/` 为构建产物与机器相关的 IDE 缓存，已通过 `.gitignore` 排除。

---

## 七、构建与烧录


1. **Keil uVision5**：打开 `Project/STM32F407.uvprojx` → 目标配置选 `Debug` → Build
   （Arm Compiler 5 与 6 均可，见第六节第 3 条）
2. **VS Code + EIDE**：打开 `Project/STM32F407.code-workspace`
3. 目标芯片 STM32F407VET6；`STM32/` 下已包含标准外设库与 CMSIS，无需额外配置。
   `Project/.cmsis/` 是 EIDE 自动解包的 CMSIS 包缓存（机器相关，未入库），EIDE 会重新解包
4. `Project/.eide/eide.yml` 中的 `../Drive/Include` 指向一个不存在的目录，属模板残留，
   不影响编译
5. 烧录：J-Link / ST-Link（调试配置见 `Project/DebugConfig/`）

---

## 八、第三方代码

- `HARDWARE/Emm_V5.c/.h`：张大头 Emm_V5 闭环步进电机驱动协议，版权归原作者所有。
- `STM32/`：STMicroelectronics STM32F4xx 标准外设库与 ARM CMSIS，BSD-3-Clause，随库保留原始许可声明。
- `STM32/CMSIS/Include/core_cmFunc.h` 有**一处本地修改**（`"vfpcc"` → `"cc"`，
  用于兼容 Arm Compiler 6，详见第六节第 3 条）；除此之外未改动 ST 与 ARM 的原始文件。
- `HARDWARE/Control.c`、`vision.c`、`PID.c`、`SYSTEM/` 等为本项目自研。
