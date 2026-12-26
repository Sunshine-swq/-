#include "stm32f10x.h"                  // Device header
#include "PWM.h"

/**
  * 电机方向 + 调速
  *   方向：PA10（左） PA11（右）
  *   调速：PA8 / PA9 上的 PWM（见 PWM.c）
  *
  * 驱动芯片是 PH/EN 接口（DRV8701）：
  *   方向脚(PH) 决定正反转，PWM 脚(EN) 的占空比决定速度。
  *   PWM=0 时 EN 被拉低，桥臂全关 —— 车轮滑行，不是刹车。
  *
  * 如果某个轮子装反了，把下面 MOTOR_L_REVERSE / MOTOR_R_REVERSE 改成 1。
  */
#define DIR_L_IN		GPIO_Pin_10
#define DIR_R_IN		GPIO_Pin_11

#define MOTOR_L_REVERSE		0
#define MOTOR_R_REVERSE		0

void Motor_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = DIR_L_IN | DIR_R_IN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_ResetBits(GPIOA, DIR_L_IN | DIR_R_IN);
	
	PWM_Init();
}

/**
  * @param  n    1=左电机  2=右电机
  * @param  PWM  -100 ~ +100，正数前进，负数后退，0 滑行
  */
void Motor_SetPWM(uint8_t n, int16_t PWM)
{
#if (MOTOR_L_REVERSE != 0)
	if (n == 1) { PWM = -PWM; }
#endif
#if (MOTOR_R_REVERSE != 0)
	if (n == 2) { PWM = -PWM; }
#endif
	
	if (PWM > 100)  { PWM = 100; }
	if (PWM < -100) { PWM = -100; }
	
	if (n == 1)		//左电机
	{
		if (PWM >= 0)
		{
			GPIO_ResetBits(GPIOA, DIR_L_IN);
			PWM_SetCompare1(PWM);
		}
		else
		{
			GPIO_SetBits(GPIOA, DIR_L_IN);
			PWM_SetCompare1(-PWM);
		}
	}
	else if (n == 2)	//右电机
	{
		if (PWM >= 0)
		{
			GPIO_ResetBits(GPIOA, DIR_R_IN);
			PWM_SetCompare2(PWM);
		}
		else
		{
			GPIO_SetBits(GPIOA, DIR_R_IN);
			PWM_SetCompare2(-PWM);
		}
	}
}
