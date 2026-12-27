#ifndef __CONTROL_H
#define __CONTROL_H

#include "stm32f10x.h"
#include "PID.h"

/*==============================================================================
 *  Control.h —— 三环版的参数和全局状态（角度 + 速度 + 转向）
 *============================================================================*/

/* ---- 机械参数（按我们自己的轮子/编码器） ---- */
#define ENC_COUNTS_PER_REV	1320.0f		/* 11 线 × 4 倍频 × 减速比 30（JGB37-520 330转/分 那款） */
#define WHEEL_CIRC			0.2136f		/* 轮子外径 6.8cm → π×0.068 ≈ 0.2136 m */
#define METERS_PER_COUNT	(WHEEL_CIRC / ENC_COUNTS_PER_REV)
#define WHEEL_BASE			0.130f		/* 左右轮距（米） */
#define YAW_ENC_K			0.02f		/* 编码器航向和陀螺航向融合系数 */
#define NAV_TURN_FEED		1			/* NavTurnCmd → TurnPID.Target 符号；导航拐反了改 -1 */

/* ---- 控制周期 ---- */
#define PERIOD_ANGLE_MS		10			/* 角度环 100Hz */
#define PERIOD_SPEED_MS		50			/* 速度环 20Hz */
#define SPEED_LPF_A			0.5f		/* 速度/差速反馈一阶低通系数（每 50ms；越大越快） */
#define SPEED_INT_SEP		1.0f		/* 速度环积分分离阈值（转/秒）：|误差|>它时不积分 */
#define TURN_INT_SEP		1.0f		/* 转向环积分分离阈值（转/秒）：|误差|>它时不积分 */
#define SPEED_DECEL_STEP	1.50f		/* 松手减速斜坡：每 50ms 最多降这么多 转/秒 */
#define STOP_SPEED_TOL		0.15f		/* 停在原地判据（转/秒）：无命令且|速度|<它 → 目标角直接回 AngleTrim */
#define JOY_TIMEOUT_MS		400		/* 摇杆超时(ms)：超过这么久没收到 joystick 包 → 认为松手，命令归零 */

/* ---- 保护（参考：|Angle| > 50° 判定倒地，自动停） ---- */
#define FALL_ANGLE			70.0f
#define ARM_ANGLE			50.0f		/* 启动时车必须基本立正 */

/* 倒地自动停机开关：1 = 原版（|Angle|>50° 自动停）；0 = 关闭，只有 K1/K4 能停 */
#define FALL_PROTECT		1

/* ---- 速度给定 ---- */
#define SPEED_SET_MAX		0.45f		/* 手动速度上限（m/s） */
#define SPEED_STEP			0.10f		/* 按键一次 ±（m/s） */

/* ---- 速度环方向 ----
 * 参考代码是 AnglePID.Target = SpeedPID.Out（+1）。
 * 我们这台车之前实测 +1 会往一个方向跑，-1 才大致站住，所以先留 -1。 */
#define SPEED_LOOP_DIR		-1

/* ---- 环的实例（定义在 main.c） ---- */
extern PID_t AnglePID;
extern PID_t SpeedPID;
extern PID_t TurnPID;

extern uint8_t RunFlag;				/* 1 = 正在平衡 */

/* ---- 输出量 ---- */
extern int16_t LeftPWM, RightPWM;	/* 左右轮最终 PWM */
extern int16_t AvePWM;				/* 平均 PWM */
extern int16_t DifPWM;				/* 差速 PWM（转向环输出） */

/* ---- 速度 ---- */
extern float LeftSpeed, RightSpeed;	/* 转/秒 */
extern float AveSpeed;
extern float DifSpeed;				/* 左右速度差（转/秒） */
extern float SpeedSet;				/* 手动速度设定（m/s） */
extern float SpeedCmdEff;		/* 松手减速斜坡后的目标速度（转/秒） */
extern volatile uint16_t LastJoyTick;	/* 最后一次收到摇杆包的 TickMs */
extern uint8_t JoyActive;			/* 1 = 速度命令来自摇杆，超时后自动归零 */
extern float OdoScale;				/* 里程计比例校准（默认 1.0） */
extern float AngleTrim;				/* 平衡目标角 = 按 K1 标定时的 Angle */

/* ---- 开机毫秒数（1ms 中断里累加） ---- */
extern volatile uint16_t TickMs;

/* ---- 启停 / 调速 ---- */
void App_Arm(void);
void App_Disarm(void);
void App_SetSpeed(float mps);

#endif
