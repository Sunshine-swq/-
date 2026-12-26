#include "stm32f10x.h"                  // Device header

/**
  * 编码器接口（定时器硬件编码器模式，4 倍频）
  *   左：TIM2  CH1=PA0  CH2=PA1
  *   右：TIM3  CH1=PA6  CH2=PA7
  *
  * 硬件自动判向加减 CNT，软件只需要"读一次清一次"，得到这段时间的增量。
  * JGB37-520：11 线编码器 x 4 倍频 x 减速比 30 = 1320 计数/输出圈。
  *
  * 如果某个轮子推车向前时读数是负的，把 ENCODER_x_INVERT 改成 1。
  */
#define ENCODER_L_INVERT	0
#define ENCODER_R_INVERT	0

#define ENC_L_A_PIN		GPIO_Pin_0
#define ENC_L_B_PIN		GPIO_Pin_1
#define ENC_R_A_PIN		GPIO_Pin_6
#define ENC_R_B_PIN		GPIO_Pin_7

static void Encoder_TIM_Init(TIM_TypeDef *TIMx, uint16_t Polarity1)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period = 65536 - 1;	//ARR：16 位满量程
	TIM_TimeBaseInitStructure.TIM_Prescaler = 1 - 1;	//PSC
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIMx, &TIM_TimeBaseInitStructure);
	
	TIM_ICInitTypeDef TIM_ICInitStructure;
	TIM_ICStructInit(&TIM_ICInitStructure);
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;
	TIM_ICInitStructure.TIM_ICFilter = 0xF;			//输入滤波，抑制电机换向毛刺
	TIM_ICInit(TIMx, &TIM_ICInitStructure);
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
	TIM_ICInit(TIMx, &TIM_ICInitStructure);
	
	/* 编码器模式 3：TI1、TI2 都计数（4 倍频） */
	TIM_EncoderInterfaceConfig(TIMx, TIM_EncoderMode_TI12,
	                           Polarity1, TIM_ICPolarity_Rising);
	
	TIM_SetCounter(TIMx, 0);
	TIM_Cmd(TIMx, ENABLE);
}

void Encoder_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM3, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = ENC_L_A_PIN | ENC_L_B_PIN | ENC_R_A_PIN | ENC_R_B_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
#if (ENCODER_L_INVERT != 0)
	Encoder_TIM_Init(TIM2, TIM_ICPolarity_Falling);
#else
	Encoder_TIM_Init(TIM2, TIM_ICPolarity_Rising);
#endif
	
#if (ENCODER_R_INVERT != 0)
	Encoder_TIM_Init(TIM3, TIM_ICPolarity_Falling);
#else
	Encoder_TIM_Init(TIM3, TIM_ICPolarity_Rising);
#endif
}

/**
  * @brief  读取并清零编码器计数（差量测速）
  * @param  n  1=左  2=右
  * @retval 上次调用以来走过的计数，正数=前进
  */
int16_t Encoder_Get(uint8_t n)
{
	int16_t Temp;
	
	if (n == 1)
	{
		Temp = (int16_t)TIM_GetCounter(TIM2);
		TIM_SetCounter(TIM2, 0);
		return Temp;
	}
	else if (n == 2)
	{
		Temp = (int16_t)TIM_GetCounter(TIM3);
		TIM_SetCounter(TIM3, 0);
		return Temp;
	}
	
	return 0;
}
