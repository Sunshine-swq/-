#include "stm32f10x.h"                  // Device header

/**
  * 按键：PA2 / PA3 / PA4 / PA5（内部上拉，按下为低）
  * 必须每 1ms 调用一次 Key_Tick()（放在定时器中断里），
  * 它内部 20ms 采样一次做消抖，松手时把键号存进 Key_Num，
  * 主循环用 Key_GetNum() 取走（取完自动清零，不会重复触发）。
  *
  * ★短按 / 长按：
  *   松手时判断按了多久——
  *   短按：返回 1~4
  *   长按（按住 ≥ 1 秒）：返回 键号 + 10，即 11~14
  *   这样只有 4 个键也能"一个键两个功能"。
  *
  * 现在的用法（见 main.c）：
  *   K1 短按  启动/停止      K1 长按  强制下次启动重新标定
  *   K2 短按  加速           K2 长按  换显示页
  *   K3 短按  减速           K3 长按  位置清零
  *   K4 短按  急停           K4 长按  （未用）
  */
#define KEY1_PIN		GPIO_Pin_2
#define KEY2_PIN		GPIO_Pin_3
#define KEY3_PIN		GPIO_Pin_4
#define KEY4_PIN		GPIO_Pin_5

#define KEY_LONG_CNT	50			/* 50 × 20ms = 1 秒算长按 */
#define KEY_HOLD_MIN	3			/* 至少 3 个采样(60ms) 按下才算 */
#define KEY_COOLDOWN	16			/* 触发后 16×20ms=320ms 内不再触发 */

uint8_t Key_Num;

void Key_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = KEY1_PIN | KEY2_PIN | KEY3_PIN | KEY4_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
}

/**
  * @retval 0=没按键  1~4=短按  11~14=长按（键号+10）
  */
uint8_t Key_GetNum(void)
{
	uint8_t Temp;
	if (Key_Num)
	{
		Temp = Key_Num;
		Key_Num = 0;
		return Temp;
	}
	return 0;
}

static uint8_t Key_GetState(void)
{
	if (GPIO_ReadInputDataBit(GPIOA, KEY4_PIN) == 0) { return 4; }
	if (GPIO_ReadInputDataBit(GPIOA, KEY3_PIN) == 0) { return 3; }
	if (GPIO_ReadInputDataBit(GPIOA, KEY2_PIN) == 0) { return 2; }
	if (GPIO_ReadInputDataBit(GPIOA, KEY1_PIN) == 0) { return 1; }
	return 0;
}

/**
  * @brief  按键扫描，必须在 1ms 定时中断里调用
  */
void Key_Tick(void)
{
	static uint8_t  Count;
	static uint8_t  CurrState, PrevState;
	static uint16_t HoldCount;			/* 按住走了多少个 20ms 采样 */
	static uint8_t  Cooldown;			/* 触发一次事件后冷静几个采样（防弹跳/干扰） */
	static uint8_t  Pending;			/* 上一拍刚松手，等下一拍确认 */
	static uint8_t  PendingKey;
	static uint16_t PendingCnt;
	
	Count++;
	if (Count >= 20)			//20ms 采样
	{
		Count = 0;
		
		PrevState = CurrState;
		CurrState = Key_GetState();
		
		/* 确认松手：上一拍松了，这一拍仍然没有键 → 才算一次按键结束
		 * （之前是松手立刻算，噪声突然掉一下就会误触发） */
		if (Pending)
		{
			if (CurrState == 0)
			{
				if ((Cooldown == 0) && (PendingCnt >= KEY_HOLD_MIN))
				{
					if (PendingCnt >= KEY_LONG_CNT) { Key_Num = (uint8_t)(PendingKey + 10); }
					else                             { Key_Num = PendingKey; }
					Cooldown = KEY_COOLDOWN;
				}
			}
			Pending = 0;
		}
		
		if (CurrState != 0)			//还按着：累计时长
		{
			if (CurrState != PrevState) { HoldCount = 1; }	/* 换了一个键，重新计时 */
			else                        { HoldCount++; }
		}
		else
		{
			if (PrevState != 0)		//刚松开：先记下，下一拍确认
			{
				Pending    = 1;
				PendingKey = PrevState;
				PendingCnt = HoldCount;
			}
			HoldCount = 0;
		}
		
		if (Cooldown > 0) { Cooldown--; }
	}
}
