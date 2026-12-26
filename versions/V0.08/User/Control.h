#ifndef __CONTROL_H
#define __CONTROL_H

#include "stm32f10x.h"
#include "PID.h"

/*==============================================================================
 *  Control.h —— “只做直立平衡”版本共用的参数和全局状态
 *  （这个版本只有角度环，没有速度环 / 转向环 / 导航）
 *============================================================================*/

/* ---- 控制周期 ---- */
#define PERIOD_ANGLE_MS		10			/* 角度环 100Hz */

/* ---- 保护 ---- */
#define FALL_ANGLE			90.0f		/* 偏离目标角超过这个值判定倒地，立即停（原 50，太早就停，改 90） */
#define ARM_ANGLE			50.0f		/* 启动时车必须基本立正（原 10°，板子摆不到 0° 所以放宽） */

/* ---- 角度环实例（定义在 main.c） ---- */
extern PID_t AnglePID;

extern uint8_t RunFlag;				/* 1 = 正在平衡 */

/* ---- 输出量 ---- */
extern int16_t LeftPWM, RightPWM;	/* 左右轮最终 PWM */
extern int16_t AvePWM;				/* 平均 PWM */

/* ---- 开机毫秒数（1ms 中断里累加） ---- */
extern volatile uint16_t TickMs;

/* ---- 启停（按键都调这两个函数） ---- */
void App_Arm(void);
void App_Disarm(void);

#endif
