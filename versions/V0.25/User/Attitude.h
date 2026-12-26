#ifndef __ATTITUDE_H
#define __ATTITUDE_H

/* 对外只暴露"结果" */
extern float Angle;			/* 俯仰角（度）：融合后的结果，进角度环 */
extern float AngleAcc;		/* 只用加速度计算出来的角 */
extern float AngleGro;		/* 只用陀螺积分出来的角 */
extern float GyroY;			/* 俯仰角速度（度/秒） */
extern float Yaw;			/* 航向角（度） */

void Attitude_Init(void);
void Attitude_Update(void);
void Attitude_ResetYaw(void);

#endif
