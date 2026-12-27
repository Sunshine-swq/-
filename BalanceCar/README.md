# BalanceCar —— 三环逻辑版（角度 + 速度 + 转向）

> 控制逻辑照你给的参考代码：姿态 `AngleAcc+=0.5`、互补滤波 α=0.01（陀螺零偏改成现场标定）；
> 三环 + 混控 + 倒地保护 + 串口调参 / 速度设定 / 显示 / 按键。

## 参数与实现

| 项 | 值 / 说明 |
|---|---|
| 陀螺零偏 | **现场标定**（K1 启动时 500 点平均，代替写死的 `GY-=16`） |
| 目标角零点 | **AngleTrim = 按 K1 时的 Angle**（摇杆给的是在它上面的偏移） |
| 角度零点 | `AngleAcc = -atan2(AX,AZ)/π*180 + 0.5` |
| 互补滤波 | `Angle = 0.01*AngleAcc + 0.99*AngleGro`，`AngleGro = Angle + GY/32768*2000*0.01` |
| 角度环 | `Kp=5, Ki=0.1, Kd=5, OutOffset=3, Out±100, ErrorInt±600` |
| 速度环 | `Kp=2.0, Ki=0.05, Kd=0, Out±20`（输出=目标倾角） |
| 转向环 | `Kp=4, Ki=3, Kd=0, Out±50, ErrorInt±20` |
| 测速 | **我们的轮子**：`Encoder_Get / 1320 / 0.05`（11 线×4×减速比 30，转/秒） |
| 混控 | `Left = AvePWM + DifPWM/2`，`Right = AvePWM - DifPWM/2` |
| 角度环目标 | `AnglePID.Target = SpeedPID.Out + AngleTrim`（**AngleTrim = 按 K1 时的角度**） |
| 倒地保护 | `|Angle| > 50° → RunFlag = 0` |
| 控制周期 | 角度环 10ms，速度/转向环 50ms |
| `SPEED_LOOP_DIR` | 速度环符号：`-1` = `Target = -SpeedPID.Out`（这台车实测要 -1）；原版是 +Out |
| `SpeedSet` / `[S,0.3]` / K2K3 | 速度给定 = `SpeedSet / WHEEL_CIRC` → `SpeedPID.Target` |
| `[T,0.3]` | 转向给定 → `TurnPID.Target`（左右速度差，转/秒） |
| 串口调参 | `[slider,AngleKp,..]`、`SpeedKp`、`TurnKp`、`Offset` 等 |
| OLED 2 页 | K2 长按翻页 |
| `[E]` / `[P]` / `[A]` | 调试 / 打印参数 / 串口启动 |

> 说明：`[D]` 仍是关掉的（停止用 K1 / K4）；倒地保护这次按重新打开了（`|Angle|>50°` 自动停，串口会打 `[err,fall,Ang=..]`）。

## 参数

`User/main.c` 顶部三个 PID：

```c
PID_t AnglePID = { .Kp=5, .Ki=0.1, .Kd=5, .OutOffset=3, ... };
PID_t SpeedPID = { .Kp=2.0, .Ki=0.05, .Kd=0, ... };
PID_t TurnPID  = { .Kp=4, .Ki=3, .Kd=0, ... };
```

> `TurnPID.Ki=3` 是原值（很大），要注意转向环积分饱和。

## 按键

| 键 | 短按 | 长按 |
|---|---|---|
| K1 | 启动 / 停止 | 下次启动重新标定零偏 |
| K2 | 加速 +0.10 m/s | 换显示页 |
| K3 | 减速 −0.10 m/s | — |
| K4 | 忽略（防误触） | 停止（长按 ≥1s） |

每 100ms 会向上位机发一帧 `[plot,Angle,Target]`（默认方括号；`[F,1]` 切 `plot:Angle,Target`）。
只在 `RunFlag=1`（RUN）时才发这两类数据。

每 500ms 还会自动发一帧状态 `[st,Ang=..,Trim=..,Tgt=..,AO=..,PWM=L/R,LSp=..,RSp=..,SpT=..,SpO=..,TuO=..,Run=..]`。

每次按下按键，串口会发一条提示：`[key,1,K1]`（也支持长按：`[key,12,K2-long]` 等）。

## 串口命令（9600，方括号）

| 命令 | 作用 |
|---|---|
| `[slider,AngleKp,5]` / `[AP,5]` | 角度环 Kp |
| `[slider,AngleKi,0.1]` / `[AI,0.1]` | 角度环 Ki |
| `[slider,AngleKd,5]` / `[AD,5]` | 角度环 Kd |
| `[slider,SpeedKp,2.0]` / `[SP,2.0]` | 速度环 Kp |
| `[slider,SpeedKi,0.05]` / `[SI,0.05]` | 速度环 Ki |
| `[slider,SpeedKd,0]` / `[SD,0]` | 速度环 Kd |
| `[slider,TurnKp,4]` / `[TP,4]` | 转向环 Kp |
| `[slider,TurnKi,3]` / `[TI,3]` | 转向环 Ki |
| `[slider,TurnKd,0]` / `[TD,0]` | 转向环 Kd |
| `[slider,Offset,3]` | 角度环死区补偿 OutOffset |
| `[S,0.3]` | 速度给定 0.3 m/s |
| `[joystick,LH,LV,RH,RV]` | 摇杆：`LV/25` → 速度(转/秒)，`RH/25` → 转向(差速)；也可裸文本行 `joystick,...`（回车结尾） |
| `[T,0.3]` | 转向给定 0.3 转/秒（左右差速） |
| `[G,1.0,0.0]` | 航点：以**当前静止位置**为原点、车头为 +X 走到 (1.0, 0.0) 米（每次 [G] 都重设原点） |
| `[G,x1,y1,x2,y2,...]` | 多点巡航（最多 8 个点） |
| 到点提示 | 串口会发 `[arrived]` + 一行 `get the point` |
| `[RETURN]` | 回原点并转回初始朝向 |
| `[Z]` | 位置/航向清零 |
| `[K,1.05]` | 里程计比例校准（实际走的比算的长 → K 调大；默认 1.0） |
| `[N,0]` / `[N,1]` | 关/开 `[st]` 状态帧（plot 不受影响） |
| `[P]` | 打印 9 个 PID 参数 |
| `[E]` | 打印 `L,R,Ave,Dif,Ang,SpO,SpT,ApT,TuO` |
| `[Q]` | 调试快照（三行）：角度/目标/陀螺、PWM/速度、三个环的 Target/Out |
| `[A]` | 启动（`[D]` 已禁用；停止用 K1 / K4） |

## 航点导航（从 BalanceCar 移植）

- 坐标系：原点 = 按 K1 启动时的位置；+X = 当时车头方向；+Y = 左侧
- 航向：`Yaw`（陀螺）+ 编码器差速融合（`WHEEL_BASE=0.130m`、`YAW_ENC_K=0.02`）
- 位置环参数：到点 5cm、超时 30s、巡航 0.45m/s（和 BalanceCar 一样）
- 事件提示：`[wp,1,1]`、`[arrived]`、`[err,nav timeout]`
- 导航中发 `[S]` / 摇杆 / `[T]` 会 `Navigation_Stop()` 退回手动

⚠️ 若导航时车往**反方向**拐：把 `Control.h` 的 `NAV_TURN_FEED` 从 1 改成 -1。

## ⚠️ 编码器方向

- 现在 `ENCODER_L_INVERT = 0`、`ENCODER_R_INVERT = 1`（实测右轮反）
- 推车向前时 `L`、`R` 都应为正；不对就改 `Hardware\Encoder.c` 的宏

## 文件

- `User/main.c` — 三环 + 启停 + 调速
- `User/Attitude.c/.h` — 式姿态（`GY-=16`、`+0.5`、α=0.01）
- `User/Control.h` — 周期、保护、参数、全局
- `User/Display.c/.h` — 2 页 OLED
- `User/Telemetry.c/.h` — 串口命令
- `User/Navigation.c/.h` — 航点导航（从 BalanceCar 移植）
- `Hardware/Encoder.c/.h` — 编码器（TIM2 左 / TIM3 右）

## 引脚（与全功能版相同）

PWM PA8/PA9（TIM1）、方向 PA10/PA11、编码器 PA0/PA1（TIM2 左）、PA6/PA7（TIM3 右）、
按键 PA2~PA5、OLED PB8/PB9、MPU6050 PB12/PB13、串口 USART3 PB10/PB11、LED PC13、TIM4 1ms。


## 滤波（2026-12-24）

- 速度 / 差速反馈一阶低通：`SPEED_LPF_A = 0.5`（每 50ms），抑制编码器量化抖动
- 角度野值限幅（`Attitude.c`）：|陀螺| > 300°/s 或 10ms 内 Angle 变化 > 10° → 钳到限值（不是丢帧，防止快速倒下时角度被冻结、倒地保护不触发）
- 原有：MPU6050 DLPF（42/44Hz）、互补滤波 α=0.01、编码器输入滤波 0xF、速度野值过滤、Yaw 融合 0.02

- 编码器速度 3 点中值滤波（`Med3`）+ 变化率限幅 4 转/秒/50ms（V0.80 恢复；V0.78/V0.79 曾去掉）


- 速度环**积分分离**：`PID_t.ErrorIntSep = SPEED_INT_SEP (1.0 转/秒)`，|Error0| 大于它时只走 P 项不积分（防撞墙后积分饱和来回摆）

- 空闲时积分慢衰减：目标=0 且误差 <0.30 时，速度/转向环 `ErrorInt *= 0.97`（每 50ms）——消除静止时 SpOut/TuOut 的残留偏置

- 按键消抖加强：按下至少 3 个采样(60ms)、松手后再确认 1 个采样、触发后冷却 320ms（`Key.c` 的 `KEY_HOLD_MIN/KEY_COOLDOWN`）


## 文档

- `Docs\完整工程解读.md` —— 从 main、1ms 中断、三个环到串口命令的逐步说明
- `Docs\工程解读.md` —— 按当前代码的整套工程解读（上电、定时中断、三环、协议、导航、参数）
- `Docs\调试记录.md` —— 调试过程记录（现象 / 原因 / 改动，附关键串口数据）
- `Docs\航点导航说明.md` —— 航点原理

- 转向环也加积分分离：`TURN_INT_SEP=1.0` 转/秒（|Error0| 大于它时只走 P 项）

- 每次 K1 启动：PID 积分清零（原有）、`Navigation_Reset()` 无条件回 MANUAL 并清 `NavSpeedCmd/NavTurnCmd/NavEvent`、`SpeedSet=0`

- **AngleTrim 只在标定时记一次**（和陀螺零偏一起固定）：之后 K1 只启停不再改；想改长按 K1 重标定

- **松手减速斜坡**：命令非 0 时 `SpeedPID.Target = NavSpeedCmd` 直给；命令归 0 后 `SpeedCmdEff` 每 50ms 最多降 `SPEED_DECEL_STEP=1.5` 转/秒，刹车倾角不突反

- 停稳判定 `STOP_SPEED_TOL=0.15` 转/秒：无速度命令且 |AveSpeed|<它 → 目标角直接回 `AngleTrim`（不再让刹车输出把目标角压在 -14 一侧，避免过冲后反向走一段）
