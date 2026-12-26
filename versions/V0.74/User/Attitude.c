#include "stm32f10x.h"                  // Device header
#include "MPU6050.h"
#include "Delay.h"
#include "Attitude.h"
#include "Serial.h"
#include <math.h>

/**
  * 姿态解算：加速度计 + 陀螺互补滤波（江协的公式 + 我们的现场标定）
  *
  *   AngleAcc = -atan2(AX, AZ) / π * 180 + 0.5     加速度计解算（+0.5 = 江协的角度零点）
  *   AngleGro = Angle + GyroY * DT                 陀螺积分
  *   Angle    = ALPHA*AngleAcc + (1-ALPHA)*AngleGro
  *
  *   陀螺零偏：按 K1 启动时现场标定（Attitude_Calibrate）——
  *   这次改成标定而不是江协的写死 GY-=16（换板子/换陀螺也能用）。
  */
#define ATT_DT			0.01f
#define ATT_ALPHA		0.01f
#define ANGLE_OFFSET	0.5f		/* 江协代码里的角度零点 */
#define ATT_GYRO_LIMIT	300.0f		/* |陀螺| 超过它（°/s）就认为野值，丢弃这一帧 */
#define ATT_ANGLE_JUMP	10.0f		/* 10ms 内 Angle 跳超过它（°）丢弃 */

#define GYRO_LSB		16.38f		/* ±2000dps：32768/2000 */
#define GYRO_BIAS_NUM	500			/* 每次采样次数 */
#define GYRO_STILL_RANGE	300		/* 采样期间允许的抖动（counts） */
#define CAL_WAIT_MS		800			/* 按完 K1 先等这么久让手稳住 */
#define CAL_RETRY		3

float Angle, AngleAcc, AngleGro, GyroY, Yaw;
uint8_t CalibDone = 0;

static float GyroBiasY, GyroBiasZ;

int16_t AX, AY, AZ, GX, GY, GZ;

void Attitude_Init(void)
{
	MPU6050_Init();
	Delay_ms(100);
	
	GyroBiasY = 0;
	GyroBiasZ = 0;
	
	MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
	AngleAcc = -atan2f(AX, AZ) / 3.1415926f * 180.0f + ANGLE_OFFSET;
	AngleGro = AngleAcc;
	Angle    = AngleAcc;
	Yaw      = 0;
	GyroY    = 0;
}

uint8_t Attitude_Calibrate(void)
{
	uint8_t  t, ok = 0;
	uint16_t i;
	float sumY, sumZ, bY = 0, bZ = 0;
	int16_t minY, maxY, minZ, maxZ;
	
	TIM_ITConfig(TIM4, TIM_IT_Update, DISABLE);
	
	for (t = 0; t < CAL_RETRY; t++)
	{
		Delay_ms(CAL_WAIT_MS);
		
		sumY = 0;  sumZ = 0;
		minY = 32767;  maxY = -32768;
		minZ = 32767;  maxZ = -32768;
		
		for (i = 0; i < GYRO_BIAS_NUM; i++)
		{
			MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
			sumY += GY;
			sumZ += GZ;
			if (GY < minY) { minY = GY; }
			if (GY > maxY) { maxY = GY; }
			if (GZ < minZ) { minZ = GZ; }
			if (GZ > maxZ) { maxZ = GZ; }
			Delay_ms(2);
		}
		
		bY = sumY / GYRO_BIAS_NUM;
		bZ = sumZ / GYRO_BIAS_NUM;
		
		if (((int)maxY - (int)minY <= GYRO_STILL_RANGE) &&
		    ((int)maxZ - (int)minZ <= GYRO_STILL_RANGE))
		{
			ok = 1;
			break;
		}
	}
	
	if (ok)
	{
		GyroBiasY = bY;
		GyroBiasZ = bZ;
		CalibDone = 1;
		
		AngleAcc = -atan2f(AX, AZ) / 3.1415926f * 180.0f + ANGLE_OFFSET;
		AngleGro = AngleAcc;
		Angle    = AngleAcc;
		GyroY    = 0;
	}
	
	TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);
	
	if (ok)
	{
		BlueSerial_Printf("[cal,%.2f,%.2f]\r\n", GyroBiasY / GYRO_LSB, GyroBiasZ / GYRO_LSB);
	}
	return ok;
}

void Attitude_Update(void)
{
	MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
	
	{
		float gyroY = (GY - GyroBiasY) / GYRO_LSB;
		float gyroZ = (GZ - GyroBiasZ) / GYRO_LSB;
		float newAngle;
		
		/* 野值限幅（不是丢帧！）：陀螺单帧过大就把这一帧钳到 ±ATT_GYRO_LIMIT。
		 * 以前是直接 return 丢帧 —— 快速倒下时陀螺超过 300°/s 会被一直丢，
		 * Angle 被“冻住”过不了 70°，倒地保护就起不来了。 */
		if (gyroY >  ATT_GYRO_LIMIT) { gyroY =  ATT_GYRO_LIMIT; }
		if (gyroY < -ATT_GYRO_LIMIT) { gyroY = -ATT_GYRO_LIMIT; }
		if (gyroZ >  ATT_GYRO_LIMIT) { gyroZ =  ATT_GYRO_LIMIT; }
		if (gyroZ < -ATT_GYRO_LIMIT) { gyroZ = -ATT_GYRO_LIMIT; }
		
		GyroY = gyroY;
		
		AngleAcc = -atan2f(AX, AZ) / 3.1415926f * 180.0f + ANGLE_OFFSET;
		
		AngleGro = Angle + gyroY * ATT_DT;
		
		newAngle = ATT_ALPHA * AngleAcc + (1 - ATT_ALPHA) * AngleGro;
		
		/* 10ms 内角度变化限幅（同样不丢帧）：快速倒下仍然能跟踪到 70° */
		if ((newAngle - Angle) >  ATT_ANGLE_JUMP) { newAngle = Angle + ATT_ANGLE_JUMP; }
		if ((newAngle - Angle) < -ATT_ANGLE_JUMP) { newAngle = Angle - ATT_ANGLE_JUMP; }
		
		Angle = newAngle;
		
		Yaw += gyroZ * ATT_DT;
		while (Yaw > 180.0f)  { Yaw -= 360.0f; }
		while (Yaw < -180.0f) { Yaw += 360.0f; }
	}
}

void Attitude_ResetYaw(void)
{
	Yaw = 0;
}
