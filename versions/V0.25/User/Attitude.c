#include "stm32f10x.h"                  // Device header
#include "MPU6050.h"
#include "Delay.h"
#include "Attitude.h"
#include "Serial.h"
#include <math.h>

/**
  * 姿态解算：按江协代码的逻辑
  *
  *   GY -= 16;                                     // 陀螺零偏（原始值）
  *   AngleAcc = -atan2(AX, AZ)/3.14159*180 + 0.5;  // 加速度计角（+0.5 是角度零点）
  *   AngleGro = Angle + GY/32768*2000*0.01;        // 陀螺积分
  *   Angle    = 0.01*AngleAcc + 0.99*AngleGro;     // 互补滤波
  *
  * 江协原版就是这样写死的两个偏移（16 和 0.5），不再做运行时陀螺标定。
  * 如果以后换板子/换陀螺，这两个数要重新对。
  */
#define ATT_DT			0.01f
#define ATT_ALPHA		0.01f
#define GYRO_BIAS_Y		16			/* 江协代码里写死的陀螺零偏 */
#define ANGLE_OFFSET	0.5f		/* 江协代码里写死的角度零点 */

float Angle, AngleAcc, AngleGro, GyroY, Yaw;

int16_t AX, AY, AZ, GX, GY, GZ;

void Attitude_Init(void)
{
	MPU6050_Init();
	Delay_ms(100);
	
	MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
	AngleAcc = -atan2f(AX, AZ) / 3.1415926f * 180.0f + ANGLE_OFFSET;
	AngleGro = AngleAcc;
	Angle    = AngleAcc;
	Yaw      = 0;
	GyroY    = 0;
}

void Attitude_Update(void)
{
	MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
	
	GY -= GYRO_BIAS_Y;
	
	AngleAcc = -atan2f(AX, AZ) / 3.1415926f * 180.0f + ANGLE_OFFSET;
	GyroY    = GY / 32768.0f * 2000.0f;
	AngleGro = Angle + GyroY * ATT_DT;
	Angle    = ATT_ALPHA * AngleAcc + (1.0f - ATT_ALPHA) * AngleGro;
}

void Attitude_ResetYaw(void)
{
	Yaw = 0;
}
