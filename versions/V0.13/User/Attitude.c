#include "stm32f10x.h"                  // Device header
#include "MPU6050.h"
#include "Delay.h"
#include "Attitude.h"
#include "Serial.h"
#include <math.h>

/**
  * 姿态解算：加速度计 + 陀螺互补滤波
  *
  * 【为什么两个都要】
  *   陀螺：短时间准，积分就是角度，但零偏会让角度一直漂；
  *   加速度计：长时间准（重力不漂），但电机一转就抖，而且只能测重力方向。
  *   互补滤波 = 陀螺管"快"，加速度计管"准"。
  *
  * 【公式】
  *   AngleAcc = -atan2(AX, AZ) / π * 180        加速度计解算
  *   AngleGro = Angle + GyroY * DT              陀螺积分（在上一次角度上加）
  *   Angle    = ALPHA*AngleAcc + (1-ALPHA)*AngleGro
  *
  *   ALPHA = 0.01 表示 99% 相信陀螺、1% 相信加速度计，
  *   等效时间常数约 1 秒。想更跟手就把 ALPHA 调小。
  *
  * 【注意】
  *   1. 陀螺零偏**不在上电时标定**，而是在按 K1 启动时现场标定
  *      （Attitude_Calibrate，约 1.9 秒）——上电后你可以慢慢扶正再按 K1。
  *   2. 标定期间车要拿稳不动，晃动了会判定失败，重新按 K1 即可。
  *   3. 如果车一启动就往一个方向冲，多半是角度符号反了：
  *      把 AngleAcc 前面的负号去掉（或者翻转电机方向）即可。
  */
#define ATT_DT			0.01f		/* 角度环周期 10ms，必须和 PERIOD_ANGLE_MS 一致 */
#define ATT_ALPHA		0.01f		/* 互补滤波系数 */

#define GYRO_LSB		16.38f		/* ±2000dps：32768/2000 */
#define GYRO_BIAS_NUM	500			/* 每次采样次数（×2ms ≈ 1.1 秒） */
#define GYRO_STILL_RANGE	300		/* 采样期间允许的抖动（counts），约 18°/s */
#define CAL_WAIT_MS		800			/* 按完 K1 先等这么久让手稳住（毫秒） */
#define CAL_RETRY		3			/* 不稳就自动重试几次 */

float Angle, AngleAcc, AngleGro, GyroY, Yaw;
uint8_t CalibDone = 0;				/* 本次上电是否已经标定过零偏 */

static float GyroBiasY, GyroBiasZ;	/* 只标定俯仰和航向两轴的零偏 */

int16_t AX, AY, AZ, GX, GY, GZ;

void Attitude_Init(void)
{
	MPU6050_Init();
	Delay_ms(100);					/* 等芯片稳定 */
	
	GyroBiasY = 0;					/* 上电先不标定，启动时 Attitude_Calibrate() 再算 */
	GyroBiasZ = 0;
	
	/* ---- 用加速度计给出初始角度，避免开机瞬间从 0 跳变 ---- */
	MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
	AngleAcc = -atan2f(AX, AZ) / 3.1415926f * 180.0f;
	AngleGro = AngleAcc;
	Angle    = AngleAcc;
	Yaw      = 0;
	GyroY    = 0;
}

/**
  * @brief  现场标定陀螺零偏（按 K1 启动时调用）
  * @note   按键是松手才触发的，但松手时手还会带一下，所以先等 CAL_WAIT_MS
  *         再采样；采样期间车要拿稳不动。不稳会自动重试 CAL_RETRY 次。
  *         这期间关掉 TIM4 中断，免得 10ms 中断和这里抢 I2C。
  * @retval 1=成功  0=试了几次都不稳
  */
uint8_t Attitude_Calibrate(void)
{
	uint8_t  t, ok = 0;
	uint16_t i;
	float sumY, sumZ, bY = 0, bZ = 0;
	int16_t minY, maxY, minZ, maxZ;
	
	TIM_ITConfig(TIM4, TIM_IT_Update, DISABLE);
	
	for (t = 0; t < CAL_RETRY; t++)
	{
		Delay_ms(CAL_WAIT_MS);			/* 先等手稳下来（按下/松手的抖动） */
		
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
			break;						/* 这次是稳的，就用它 */
		}
	}
	
	if (ok)
	{
		GyroBiasY = bY;
		GyroBiasZ = bZ;
		CalibDone = 1;					/* 本次上电已标定，后续启动不再重复 */
		
		/* 顺手用加速度计把角度初值也刷新一下 */
		AngleAcc = -atan2f(AX, AZ) / 3.1415926f * 180.0f;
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

/**
  * @brief  姿态更新，角度环里每 10ms 调用一次
  */
void Attitude_Update(void)
{
	/* 1. 读原始数据（同时读 14 字节，比逐个寄存器读快 6 倍） */
	MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
	
	/* 2. 去掉零偏，换成度/秒 */
	{
		float gyroY = (GY - GyroBiasY) / GYRO_LSB;	/* 俯仰角速度 */
		float gyroZ = (GZ - GyroBiasZ) / GYRO_LSB;	/* 航向角速度 */
		
		GyroY = gyroY;
		
		/* 3. 加速度计解算俯仰角 */
		AngleAcc = -atan2f(AX, AZ) / 3.1415926f * 180.0f;
		
		/* 4. 陀螺积分（在上一次结果上累加） */
		AngleGro = Angle + gyroY * ATT_DT;
		
		/* 5. 互补滤波 */
		Angle = ATT_ALPHA * AngleAcc + (1 - ATT_ALPHA) * AngleGro;
		
		/* 6. 航向角：只能靠陀螺积分，会漂，用 Z 键清零 */
		Yaw += gyroZ * ATT_DT;
		while (Yaw > 180.0f)  { Yaw -= 360.0f; }
		while (Yaw < -180.0f) { Yaw += 360.0f; }
	}
}

void Attitude_ResetYaw(void)
{
	Yaw = 0;
}
