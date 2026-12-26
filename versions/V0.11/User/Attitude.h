#ifndef __ATTITUDE_H
#define __ATTITUDE_H

/* 对外只暴露"结果"，读的人不用关心滤波细节 */
extern float Angle;			/* 俯仰角（度）：融合后的结果，进角度环 */
extern float AngleAcc;		/* 只用加速度计算出来的角 */
extern float AngleGro;		/* 只用陀螺积分出来的角 */
extern float GyroY;			/* 俯仰角速度（度/秒） */
extern float Yaw;			/* 航向角（度），±180，会缓慢漂移 */
extern uint8_t CalibDone;		/* 1=本次上电已标定（清零它就强制下次启动重标） */

void Attitude_Init(void);
uint8_t Attitude_Calibrate(void);	/* 现场标定零偏（约 1.9s，自动重试），1=成功 */
void Attitude_Update(void);
void Attitude_ResetYaw(void);

#endif
