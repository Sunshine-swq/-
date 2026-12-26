#ifndef __CONTROL_H
#define __CONTROL_H

#include "stm32f10x.h"
#include "PID.h"

/*==============================================================================
 *  Control.h —— “直立 + 速度环”版的参数和全局状态
 *  （在 OnlyBalanceCar 的角度环上把速度环加回来；没有转向环 / 导航 / 摇杆）
 *============================================================================*/

/* ---- 机械参数 ---- */
#define ENC_COUNTS_PER_REV	1320.0f		/* 11 线 x 4 倍频 x 减速比 30 */
#define WHEEL_CIRC			0.2042f		/* 轮子外周长（米） */
#define METERS_PER_COUNT	(WHEEL_CIRC / ENC_COUNTS_PER_REV)

/* ---- 控制周期 ---- */
#define PERIOD_ANGLE_MS		10			/* 角度环 100Hz */
#define PERIOD_SPEED_MS		50			/* 速度环 20Hz */

/* ---- 保护 ---- */
#define FALL_ANGLE			90.0f		/* 偏离目标角超过这个值判定倒地，立即停 */
#define ARM_ANGLE			50.0f		/* 启动时车必须基本立正 */

/* ---- 速度给定 ---- */
#define SPEED_RAMP_STEP		0.10f		/* 每 50ms 最多变化多少（转/秒） */
#define SPEED_SET_MAX		0.45f		/* 手动速度上限（m/s） */
#define SPEED_STEP			0.10f		/* 按键一次 ±（m/s） */

/* ---- 环的实例（定义在 main.c） ---- */
extern PID_t AnglePID;
extern PID_t SpeedPID;

extern uint8_t RunFlag;				/* 1 = 正在平衡 */

/* ---- 输出量 ---- */
extern int16_t LeftPWM, RightPWM;	/* 左右轮最终 PWM */
extern int16_t AvePWM;				/* 平均 PWM */

/* ---- 角度零点 / 速度 ---- */
extern float AngleTrim;				/* 平衡目标角：按 K1 时的 Angle */
extern float LeftSpeed, RightSpeed;	/* 转/秒 */
extern float AveSpeed;
extern float SpeedCmdRamp;			/* 斜坡后的速度给定（转/秒） */
extern float SpeedSet;				/* 手动速度设定（m/s） */

/* ---- 开机毫秒数（1ms 中断里累加） ---- */
extern volatile uint16_t TickMs;

/* ---- 启停 / 调速 ---- */
void App_Arm(void);
void App_Disarm(void);
void App_SetSpeed(float mps);

#endif
