# BalanceCar_BalanceOnly —— 只做直立平衡的极简版

> 从全功能版 `BalanceCar`（V1.13）剪出来的。**只保留角度环**，负责“站着别倒”。
> 全功能版还在原处，没有动。

## 和全功能版的区别

| 功能 | 全功能版 BalanceCar | 本版本 BalanceOnly |
|---|---|---|
| 角度环（直立环） | ✓ | **✓（唯一控制的环）** |
| 速度环 | ✓ | ✗ |
| 转向环 / 差速 | ✓ | ✗ |
| 编码器测速 | ✓ | ✗（文件已删） |
| 定点 / 多点导航 | ✓ | ✗（文件已删） |
| 摇杆 | ✓ | ✗ |
| 参数存 Flash | ✓ | ✗（文件已删） |
| OLED | 3 页 | **1 页**（姿态 + 角度环） |
| 串口遥测 | FireWater / 江协两版 | FireWater（`plot:Angle,AngleAcc,AngleGro,Out`） |
| 陀螺零偏标定 | ✓（K1 启动时，500 点平均） | ✓ 同全功能版 |
| 倒地保护（>50° 停机） | ✓ | ✓ |
| 启动检查（|Angle|<10°） | ✓ | ✓ |
| 启动 / 停止 / 急停 | K1 / K1 / K4 | K1 / K1 / K4（K2、K3 本版没用） |

## 控制（`main.c`）

```
1ms 中断（TIM4）：
    1ms   TickMs++、Key_Tick()
    10ms  Attitude_Update()  → 互补滤波
          |Angle| > 50° → RunFlag = 0，PWM = 0
          AnglePID.Actual = Angle → PID_Update
          AvePWM = -AnglePID.Out
          LeftPWM = RightPWM = AvePWM（限幅 ±100）→ Motor_SetPWM
主循环：
    按键（K1 / K4 / K1 长按）、LED、OLED（5Hz）、Telemetry_Update（100ms）
```

## 目标角度

`App_Arm()` 里：

```c
AnglePID.Target = Angle;   /* 目标角度 = 按 K1 启动这一下的车体姿态 */
```

也就是说**目标不是死写的 0°**，而是你按 K1 时（且标定完成后）的角度读数。
板子装不到绝对 0° 时，把车摆到正常直立姿态再按 K1 就行。
倒地保护也改成相对目标角：`|Angle − Target| > 50°` 就停。

## 调参

只改 `User/main.c` 顶部的 `AnglePID`：

```c
PID_t AnglePID = {
    .Kp = 3,
    .Ki = 0.1,
    .Kd = 3,
    ...
};
```

`Kp` 大 → 回正快但容易抖；`Kd` 是阻尼，越大越不抖（太大噪声会大）；`Ki` 很小，用来消掉固定的静差。

## 用法

1. 把车扶正（|Angle| < 10°），K1 短按 → 会先标定陀螺零偏（屏幕 `Calibrating...`，约 2 秒，别动）
2. 标定完自动开始平衡；K1 再按 = 停止；K4 = 直接停
3. 长按 K1 = 下次启动重新标定（本次上电只标一次）

⚠️ **只有角度环时车会自己慢慢溜**（因为没有人管速度）——这是正常的，它验证的是直立环本身。
需要“站着还能保持位置/速度”的，请用全功能版 `BalanceCar`。

## 文件

- `User/main.c` — 角度环 + 启停
- `User/Control.h` — 周期、保护阈值、全局
- `User/Attitude.c/.h`、`User/PID.c/.h` — 姿态与 PID
- `User/Display.c/.h` — 单页 OLED
- `User/Telemetry.c/.h` — 每 100ms 的 FireWater 波形
- `Hardware/`（除 Encoder 外）、`System/`、`Start/`、`Library/` — 与全功能版一致

## 引脚（与全功能版相同）

PWM PA8/PA9（TIM1）、方向 PA10/PA11、按键 PA2~PA5、OLED PB8/PB9（软件 I2C）、
MPU6050 PB12/PB13（软件 I2C）、串口 USART3 PB10/PB11、LED PC13、TIM4 1ms 节拍。
