#ifndef __NAVIGATION_H
#define __NAVIGATION_H

/* 导航状态 */
#define NAV_MANUAL		0		/* 手动：速度/转向由串口或摇杆给 */
#define NAV_GOTO		1		/* 正在前往目标点 */
#define NAV_ARRIVED		2		/* 已到达 */
#define NAV_TIMEOUT		3		/* 超时放弃 */
#define NAV_ALIGN		4		/* 已到点，正在转到指定朝向 */

#define NAV_MAX_WPTS	8		/* 多点巡航最多几个点 */

extern uint8_t NavState;

/* ---- 导航事件：主循环取走去发串口提示 ---- */
extern volatile uint8_t NavEvent;	/* 位掩码: bit0=到点(每个点) bit1=最终到达 bit2=超时 */
extern volatile uint8_t NavEventIdx;	/* 第几个点（1 起） */
extern volatile uint8_t NavEventCnt;	/* 总点数 */

extern float PosX, PosY;			/* 当前位置（米） */
extern float OdoDist;				/* 累计里程（米） */
extern float NavTargetX, NavTargetY;/* 目标点（米） */
extern float NavDist;				/* 距离目标的直线距离 */
extern float NavHeadingErr;			/* 目标方位 - 当前航向 */

/* 导航算出来的两个给定，单位都是"转/秒"，直接喂给速度和转向环 */
extern float NavSpeedCmd;
extern float NavTurnCmd;

void Navigation_Init(void);
void Navigation_Reset(void);
void Navigation_SetTarget(float x, float y);		/* 单点（清空多点队列） */
void Navigation_SetPath(const float *xy, uint8_t count);	/* 多点：xy={x0,y0,x1,y1,...} */
void Navigation_ReturnHome(void);	/* 回原点，并转回初始朝向(Yaw=0) */
uint8_t Navigation_WpIndex(void);	uint8_t Navigation_WpCount(void);
void Navigation_Stop(void);
void Navigation_Update(float dl_m, float dr_m);
char *Navigation_StateName(void);

#endif
