# 二驱平衡车 · BalanceCar

> STM32F103C8T6 两轮自平衡车：MPU6050 姿态 + 双编码器测速 + 角度/速度/转向三环 PID，支持摇杆遥控、串口调参和航点导航。

本仓库保存 **BalanceCar** 的调试过程版本（`versions/`）以及当前最新完整工程（`BalanceCar/`）。

---

## 1. 项目功能

- **自平衡**：角度环 100Hz，MPU6050 互补滤波，上电自动标定陀螺零偏，并在标定时记录平衡零点（AngleTrim）
- **速度控制**：速度环 20Hz（编码器测速），支持按键 / 串口 / 摇杆 / 导航给速度，松手有减速斜坡
- **转向**：转向环 20Hz，差速驱动原地转向
- **摇杆遥控**：`joystick,LH,LV,RH,RV` 协议（左摇杆前后 = 速度，右摇杆左右 = 转向）
- **航点导航**：编码器里程计 + 陀螺航向，单点/多点（≤8 个）、回原点、到点与超时事件
- **串口调试**：9600 波特率，参数在线调整（`[slider,...]`、`[S]`、`[T]`…）、状态快照 `[Q]/[E]/[P]`、100ms 波形 `[plot,...]`
- **OLED 显示**：2 页（姿态/速度、PID 参数），K2 长按翻页
- **按键**：K1 启停 / 长按重标定，K2/K3 调速，K4 长按停止
- **安全保护**：启动前角度检查、陀螺零偏标定、倒地保护（>60° 自动停）、信号野值滤波

---

## 2. 硬件配置

### 2.1 主要器件

| 器件 | 型号 / 参数 |
|---|---|
| 主控 | STM32F103C8T6（72MHz，SPL 标准外设库） |
| 姿态传感器 | MPU6050（6 轴，软件 I2C） |
| 电机 | JGB37-520 减速电机 330 转/分，减速比 30:1 |
| 编码器 | 霍尔编码器 11 线，×4 倍频 × 30 = **1320 计数/圈** |
| 轮子 | 外径 6.8 cm，周长 0.2136 m |
| 驱动 | TB6612 / DRV8833 等双路直流电机驱动（TIM1 PWM） |
| 显示 | 0.96" OLED（SSD1306，软件 I2C） |
| 串口 | USART3，9600 8N1（可接 USB-TTL 或蓝牙模块） |
| 按键 | 4 个（K1~K4，上拉输入） |
| 指示灯 | PC13 LED |

### 2.2 引脚分配

| 功能 | 引脚 | 说明 |
|---|---|---|
| PWM | PA8 / PA9 | TIM1 CH1 / CH2（PSC 36、ARR 100 → 20kHz） |
| 电机方向 | PA10 / PA11 | 左 / 右方向（`Motor_SetPWM` 控制） |
| 左编码器 | PA0 / PA1 | TIM2 编码器模式 |
| 右编码器 | PA6 / PA7 | TIM3 编码器模式 |
| MPU6050 | PB12(SCL) / PB13(SDA) | 软件 I2C |
| OLED | PB8(SCL) / PB9(SDA) | 软件 I2C |
| 串口 | PB10(TX) / PB11(RX) | USART3 |
| 按键 | PA2 / PA3 / PA4 / PA5 | K1 / K2 / K3 / K4 |
| LED | PC13 | 运行亮，停止灭 |
| SWD 下载 | PA13(SWDIO) / PA14(SWCLK) | ST-Link / DAP-Link |

### 2.3 机械参数（`User/Control.h`）

| 宏 | 值 | 含义 |
|---|---|---|
| `ENC_COUNTS_PER_REV` | 1320 | 每圈编码器计数 |
| `WHEEL_CIRC` | 0.2136 m | 轮周长（速度换算用） |
| `WHEEL_BASE` | 0.176 m | 左右轮距（航向融合用） |

> 速度单位是**转/秒（电机输出轴）**：`SpeedSet[m/s] / 0.2136 = 转/秒`。

> PCB 工程：`PCB/BalanceCar_PCB.epro2`（立创 EDA Pro 工程文件，可直接打开查看/修改布线与元件）。

---

## 3. 工程目录

```
BalanceCar/                    最新完整工程（V0.80），Keil 直接打开 Project.uvprojx
├── Project.uvprojx / .uvoptx  Keil 工程文件（目标名 BalanceCar）
├── README.md                  本工程详细说明（引脚 / 命令 / 参数）
├── VERSION.txt                版本标记
├── User/                      main.c、Control.h、PID、Attitude、Navigation、Display、Telemetry
├── Hardware/                  Motor、PWM、Encoder、Key、Serial、MPU6050、MyI2C、OLED、OLED_Data、LED
├── System/                    Delay、Timer（TIM4 1ms）
├── Start/                     STM32F10x 启动文件、CMSIS、stm32f10x.h
├── Library/                   ST 标准外设库
└── keilkill.bat               清理编译产物
versions/                      每个调试版本一份完整工程（可单独编译）
└── V0.01/ … V0.80/           每版：完整源码 + Project.uvprojx + 版本说明.md
PCB/                           PCB 工程文件 BalanceCar_PCB.epro2（立创 EDA Pro）
report/                        技术报告.pdf、技术报告.md（含图片）
tools/                         蓝牙串口.exe（串口/摇杆调试上位机）
```

| 目录/文件 | 作用 |
|---|---|
| `User/main.c` | 启停、主循环、1ms 中断（10ms 角度环 / 50ms 速度、转向环） |
| `User/Control.h` | 机械参数、周期、保护阈值、全局声明 |
| `User/Attitude.c` | 互补滤波、陀螺标定、角度与航向 |
| `User/PID.c` | 通用位置式 PID（微分先行、积分分离、死区补偿、限幅） |
| `User/Telemetry.c` | 串口协议、参数在线调整、数据上报 |
| `User/Navigation.c` | 里程计 + 航点状态机 |
| `User/Display.c` | OLED 两页显示 |
| `Hardware/Encoder.c` | 编码器读取（方向宏：`ENCODER_*_INVERT`） |
| `Hardware/Motor.c` | PWM + 方向（方向宏：`MOTOR_*_REVERSE`） |

---

## 4. 编译与烧录

### 4.1 环境

- **Keil MDK5**（uVision5）
- **Keil 器件包**：`STM32F1xx_DFP`（安装后选器件 `STM32F103C8`）
- **编译器**：工程使用 **ARM Compiler 5（AC5）**；若只装了 AC6，需在 `Options for Target → Target → ARM Compiler` 安装/选择 v5，或把工程改用 AC6（未验证）
- 工程自带 STM32F10x SPL 库（`Start/`、`Library/`），**不需要额外安装固件库**

### 4.2 编译

1. Keil 打开 `BalanceCar/Project.uvprojx`
2. 左上角 Target 选 **`BalanceCar`**
3. `Project → Build Target`（F7）编译；底部应显示 `0 Error(s)`
4. 编译产物在 `Objects/`（源码目录下的中间文件/hex 可在 `Options for Target → Output` 查看）

### 4.3 烧录（SWD）

1. ST-Link / DAP-Link 接 SWD：`SWDIO→PA13`、`SWCLK→PA14`、`3.3V`、`GND`
2. `Options for Target → Debug` 选对应的调试器（ST-Link Debugger / CMSIS-DAP）
3. `Settings → Flash Download` 勾 `Reset and Run`
4. `Flash → Download`（F8）；下载完复位运行
5. 连接不上时检查：供电是否正常、SWD 线序、`Debug → Settings` 是否能识别到芯片（`Cortex-M3` / `0x1BA01477`）

> 本板 PWM 占用 PA8/PA9，USART1（PA9/PA10）不可用，因此**不能走串口 ISP**，用 SWD 下载。

### 4.4 串口连接

- USART3：**PB10 = TX、PB11 = RX**，9600、8N1
- USB-TTL / 蓝牙模块：模块的 TX 接 PB11（RX），RX 接 PB10（TX），**必须共地**
- 串口助手发命令（方括号包起来，或不换行的裸文本）：

```
[P]            打印 9 个 PID 参数
[Q]            调试快照（角度/速度/三环）
[S,0.3]        速度给定 0.3 m/s
[G,1.0,0.5]    航点：往前 1m、往左 0.5m
[slider,SpeedKp,2.0]   在线调参
```

完整命令表见 [`BalanceCar/README.md`](BalanceCar/README.md)。

**模拟按键**：`key,1,down` / `key,1,up`（也可发方括号 `[key,1,down]`、`[key,1,up]`）——
按住 `down` 到 `up` 的时长决定短按（<1s）还是长按（≥1s），对应 K1~K4（1~4 短按，11~14 长按），
和物理按键走同一套处理。例如按住 1 秒再松开发 `key,1,down` → 1 秒后 `key,1,up`，就相当于长按 K1（下次启动重标）。

---

## 5. 快速开始

1. 用 Keil5 打开 `BalanceCar/Project.uvprojx`（Target `BalanceCar`），编译、SWD 下载
2. **把车扶正放稳**，按 **K1** 启动（首次启动会先做陀螺零偏标定，约 1.9s，手离开、不要碰）
3. 启动成功后 LED 亮、OLED 显示 `RUN`；串口会回 `[arm,ok,trim=..]`
4. 操作：
   - 按键：K2 / K3 速度 ±0.10 m/s（上限 0.45 m/s）
   - 摇杆：`joystick,LH,LV,RH,RV`，`LV/25` = 速度（转/秒），`RH/40` = 转向差速
   - 串口：`[A]` 启动、`[S,0.3]` 设速度、`[G,x,y]` 去航点、`[Q]` 看快照
5. 停止：**K1 短按**，或 **K4 长按 ≥1s**（防误触）

按键：

| 按键 | 短按 | 长按 |
|---|---|---|
| K1 | 启动 / 停止 | 下次启动重新标定（同时更新目标平衡角） |
| K2 | 速度 +0.10 m/s | 换 OLED 页 |
| K3 | 速度 −0.10 m/s | — |
| K4 | 忽略（防误触） | 停止（≥1s） |

> 摇杆若转向不对可调 `RH` 符号，或看 `Control.h` 的 `NAV_TURN_FEED`（导航方向）。

---

## 6. 使用注意事项

**上电与标定**

- 启动前车必须基本直立：`|Angle| < ARM_ANGLE(50°)`，否则拒启动（串口 `[err,not upright,...]`）
- **本次上电第一次按 K1 会标定陀螺零偏**：约 1.9 秒，期间保持静止、手离开；失败会回 `[err,keep still]`，再按 K1 重试
- 标定完成后 `AngleTrim`（平衡目标角）就固定了；之后按 K1 **只启停、不改目标角**，不必每次扶正
- 想重新确定平衡角（换板/传感器移位/被撞歪）：**长按 K1**（回 `[ok,recal on next start]`）→ 按 K1 重新标定
- 标定/启动时不要把车拿在手里晃；也不要在车倒下（大角度）时按 K1

**运行**

- 倒地保护：`|Angle−AngleTrim| > 60°` 自动停（电机断、`RunFlag=0`，串口 `[err,fall,...]`）；把车扶正后再按 K1
- 停止方式只有 **K1 短按** 和 **K4 长按 ≥1s**；串口 `[D]` 已禁用
- LED 亮 = 运行；OLED 第 1 页有 `RUN/STOP`、角度、目标、速度、PWM，第 2 页是 PID 参数
- 首次测试建议手扶、空旷地面、低速（`[S,0.2]`）；轮子不要离地太久空转
- 电机堵转/长时间卡住会发热，注意断电
- 电池电压偏低时平衡会变弱、抖动变大，及时充电

**参数与串口**

- 参数（PID 等）**在线修改后不保存**，断电/复位会回到代码里的默认值；要永久生效改 `User/main.c` 顶部的 PID 初值
- 串口 9600：自动 `[plot,Angle,Target]` 每 100ms 一帧；要看 `[st]` 状态帧发 `[N,1]`（默认关，省带宽）
- 摇杆用裸行 `joystick,0,50,0,0\r\n`，发送频率别太高（10~20Hz 即可），否则 9600 会挤
- OLED、MPU 各自独立 I2C（PB8/PB9 与 PB12/PB13），接线不要接错

**方向 / 符号（没装反就不用动）**

- 推车向前：左右编码器计数都应为正（不对改 `Hardware/Encoder.c` 的 `ENCODER_*_INVERT`）
- 电机方向：`MOTOR_L_REVERSE=1`、`MOTOR_R_REVERSE=0`
- 速度环方向：`Control.h` 的 `SPEED_LOOP_DIR = -1`
- 若车往一个方向一直加速/跑飞：先检查上面几个方向宏和 `SPEED_LOOP_DIR`

**代码/版本**

- 改了代码要重新编译下载；`versions/V0.xx/` 是历史存档，`BalanceCar/` 是最新
- 舵机/传感器固定螺丝要拧紧（震动会让角度野值变多）

---

## 7. 主要参数（V0.80）

| 项 | 值 |
|---|---|
| 角度环 | Kp 5 / Ki 0.1 / Kd 5 / Out ±100 / OutOffset 3 / ErrorInt ±600 |
| 速度环 | Kp 2.0 / Ki 0.05 / Kd 0 / Out ±20（输出=目标倾角）/ 积分分离 1.0 / ErrorInt ±150 |
| 转向环 | Kp 3.0 / Ki 0.6 / Kd 0 / Out ±25 / 积分分离 1.0 / ErrorInt ±20 |
| 周期 | 角度环 10ms（100Hz）/ 速度、转向环 50ms（20Hz） |
| 机械 | ENC 1320、WHEEL_CIRC 0.2136、WHEEL_BASE 0.176 |
| 保护 | FALL_ANGLE 60°、ARM_ANGLE 50°、FALL_PROTECT 1 |
| 速度 | SPEED_SET_MAX 0.45 m/s、SPEED_STEP 0.10 |
| 滤波 | SPEED_LPF_A 0.5、编码器 3 点中值 + 变化率限幅、姿态野值限幅 300°/s、10° |
| 减速/停止 | SPEED_DECEL_STEP 1.5 转/秒/50ms、STOP_SPEED_TOL 0.15 转/秒 |

---

## 8. 版本管理

- 版本号 **V0.01 → V0.80**，按时间顺序（每一条对应一次调试改动）
- 每个版本在 `versions/V0.xx/` 有一份**完整工程**（含 `Project.uvprojx`），可直接用 Keil 打开
- 每次提交都打了对应的 **git tag**（`V0.01` … `V0.80`），可用 `git checkout V0.4x` 回到任一版本
- 最新版在 `BalanceCar/`
- 说明：**V0.01 ~ V0.56 的代码是由补丁脚本重放重建出来的**（原逐版源码当时未保存），其中 V0.11/V0.13/V0.14/V0.15/V0.22/V0.52/V0.54/V0.56 为近似（原脚本缺失）。V0.57 之后是当时真实存档。

## 版本索引

| 版本 | 内容 |
|---|---|
| V0.01 | 创建 BalanceCar（只角度环） |
| V0.02 | 电机方向：左轮反转 |
| V0.03 | ARM_ANGLE 10→50 |
| V0.04 | 目标角 = 按 K1 时的角度 |
| V0.05 | FALL_ANGLE 50→90 |
| V0.06 | 角度环 Kp/Kd 3→5 |
| V0.07 | 串口调参 [AP][AI][AD] |
| V0.08 | 滑条协议 [slider,AP,5] |
| V0.09 | 滑条命名 AngleKp/AngleKi/AngleKd |
| V0.10 | 加回速度环 |
| V0.11 | 上位机数据加 [] |
| V0.12 | 倒地保护调试打印 |
| V0.13 | 回退到只有角度环 |
| V0.14 | 还原到下午那一版 |
| V0.15 | 再次加回速度环 |
| V0.16 | 启动后立刻停机 → 加 [E] 调试 |
| V0.17 | 关闭倒地自动停机 |
| V0.18 | 关闭串口 [D] 停止 |
| V0.19 | 启动/停止/复位原因打印 |
| V0.20 | 关闭 plot 波形 |
| V0.21 | 去掉速度斜坡 |
| V0.22 | 编码器方向：右轮取反 |
| V0.23 | 三环算法（加转向环） |
| V0.24 | 结合我们车的实际参数 |
| V0.25 | 采用完整逻辑 |
| V0.26 | 陀螺零偏恢复现场标定 |
| V0.27 | 测速换算改回 1320 |
| V0.28 | 摇杆协议 |
| V0.29 | 按键防弹跳 + [key,n] 打印 |
| V0.30 | 恢复向上位机发 Angle |
| V0.31 | [key,n] 带键名 |
| V0.32 | 把 AngleTrim 加回 |
| V0.33 | OLED 第 1 页加目标角 |
| V0.34 | 串口 plot 加目标角 |
| V0.35 | 修启动瞬间的微分冲击 |
| V0.36 | 调试快照 [Q] |
| V0.37 | 状态帧 [st] 自动 500ms |
| V0.38 | 按实测数据修符号 |
| V0.39 | 遥测只在 RUN 时发 |
| V0.40 | 角度死区 ±5° |
| V0.41 | 死区改 ±2° |
| V0.42 | 倒地保护 70° |
| V0.43 | 去掉角度死区 |
| V0.44 | Target 只在摇杆时偏移 |
| V0.45 | 速度环常开 + 取反 |
| V0.46 | 转向变慢 |
| V0.47 | 防“抽一下” |
| V0.48 | 编码器野值过滤 |
| V0.49 | 摇杆回显 + 遥测开关 |
| V0.50 | 默认关闭主动遥测 |
| V0.51 | 保留 plot 只关 [st] |
| V0.52 | 接入航点导航 |
| V0.53 | 尝试编码器刻度 9.27666（后撤回） |
| V0.54 | 改回 1320 刻度 |
| V0.55 | 轮子外径 6.8cm |
| V0.56 | 航点：每次 [G] 重置原点 |
| V0.57 | 航点精度优化 + 到点提示 |
| V0.58 | 加滤波（速度/差速低通 + 角度野值剔除） |
| V0.59 | 编码器中值滤波 |
| V0.60 | 加回速度目标斜坡 |
| V0.61 | 去掉速度目标斜坡 |
| V0.62 | 速度环积分分离 |
| V0.63 | 空闲时积分慢衰减 |
| V0.64 | 按键消抖加强 |
| V0.65 | K4 改成长按停 |
| V0.66 | 静止时目标角固定 AngleTrim |
| V0.67 | 撤销 V0.66（速度环恢复一直参与） |
| V0.68 | 修复倒地保护不触发 |
| V0.69 | 转向环积分分离 |
| V0.70 | 空闲积分衰减只看双命令为零 |
| V0.71 | 重新按 K1 清状态（导航/速度设定） |
| V0.72 | AngleTrim 只在标定时记一次 |
| V0.73 | 松手减速斜坡 |
| V0.74 | 减速斜坡调短 |
| V0.75 | plot 帧加 Acc/Gro/GyroY |
| V0.76 | 撤回 V0.75（plot 恢复 2 个量） |
| V0.77 | 停稳后目标角直接回 AngleTrim |
| V0.78 | 去掉速度变化率限幅 |
| V0.79 | 去掉 3 点中值滤波 |
| V0.80 | 恢复中值与变化率限幅 |
