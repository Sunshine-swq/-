#include "stm32f10x.h"                  // Device header
#include <stdio.h>
#include <stdarg.h>
#include "Control.h"		/* TickMs：裸行空闲结束判断 */

/**
  * 蓝牙串口：USART3，PB10=TX，PB11=RX
  *
  * 两套数据：
  *   发送：BlueSerial_Printf("[plot,%f,%f,%f]", ...)  -> VOFA+ 的 FireWater 协议
  *   接收：中断里按 "[ ... ]" 收包，收到一包就把 BlueSerial_RxFlag 置 1，
  *         内容放在 BlueSerial_RxPacket 里（不含方括号），主循环自己解析。
  *
  * 波特率：默认 9600（HC-05/06 蓝牙模块出厂就是这个）。
  * 如果换成 USB-TTL，可以改成 115200，VOFA+ 的波形会顺很多。
  */
#define SERIAL_BAUD		9600

#define SERIAL_TX_PIN	GPIO_Pin_10
#define SERIAL_RX_PIN	GPIO_Pin_11

char BlueSerial_RxPacket[100];
uint8_t BlueSerial_RxFlag;
static volatile uint8_t  RxState = 0;	/* 0=空闲 1=[..] 2=裸行 */
static volatile uint8_t  pRxPacket = 0;
static volatile uint16_t RxLastTick = 0;	/* 最后一次收到字节的时刻 */

void BlueSerial_Init(void)
{
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = SERIAL_TX_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = SERIAL_RX_PIN;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	USART_InitTypeDef USART_InitStructure;
	USART_InitStructure.USART_BaudRate = SERIAL_BAUD;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART3, &USART_InitStructure);
	
	USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
	
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
	NVIC_Init(&NVIC_InitStructure);
	
	USART_Cmd(USART3, ENABLE);
}

void BlueSerial_SendByte(uint8_t Byte)
{
	USART_SendData(USART3, Byte);
	while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
}

void BlueSerial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i++)
	{
		BlueSerial_SendByte(Array[i]);
	}
}

void BlueSerial_SendString(char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i++)
	{
		BlueSerial_SendByte(String[i]);
	}
}

uint32_t BlueSerial_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;
	while (Y--)
	{
		Result *= X;
	}
	return Result;
}

void BlueSerial_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i++)
	{
		BlueSerial_SendByte(Number / BlueSerial_Pow(10, Length - i - 1) % 10 + '0');
	}
}

/* printf 重定向（printf 会从串口出来） */
int fputc(int ch, FILE *f)
{
	BlueSerial_SendByte((uint8_t)ch);
	return ch;
}

void BlueSerial_Printf(char *format, ...)
{
	char String[200];
	va_list arg;
	va_start(arg, format);
	vsnprintf(String, sizeof(String), format, arg);
	va_end(arg);
	BlueSerial_SendString(String);
}

/**
  * @brief  接收中断：支持两种收包格式
  *          1) [ 内容 ]            —— 常规命令
  *          2) joystick,...\r\n    —— VOFA+ 摇杆（裸文本行，不带方括号）
  * @note   收到一包就把 BlueSerial_RxFlag 置 1，主循环处理完要自己清零
  */
void USART3_IRQHandler(void)
{
	
	if (USART_GetITStatus(USART3, USART_IT_RXNE) == SET)
	{
		uint8_t RxData = (uint8_t)USART_ReceiveData(USART3);
		RxLastTick = TickMs;
		
		if (RxState == 0)
		{
			if (RxData == '[' && BlueSerial_RxFlag == 0)
			{
				RxState = 1;
				pRxPacket = 0;
			}
			else if ((RxData == 'j' || RxData == 'J' || RxData == 'r' || RxData == 'R' || RxData == 'k' || RxData == 'K')
			         && BlueSerial_RxFlag == 0)
			{
				/* 裸文本行：joystick,... / return / key,1,down */
				RxState = 2;
				pRxPacket = 0;
				BlueSerial_RxPacket[pRxPacket] = (char)RxData;
				pRxPacket = 1;
			}
		}
		else if (RxState == 1)
		{
			if (RxData == ']')
			{
				RxState = 0;
				BlueSerial_RxPacket[pRxPacket] = '\0';
				BlueSerial_RxFlag = 1;
			}
			else
			{
				if (pRxPacket < sizeof(BlueSerial_RxPacket) - 1)
				{
					BlueSerial_RxPacket[pRxPacket] = RxData;
					pRxPacket++;
				}
			}
		}
		else if (RxState == 2)
		{
			if (RxData == '\r' || RxData == '\n')
			{
				RxState = 0;
				BlueSerial_RxPacket[pRxPacket] = '\0';
				BlueSerial_RxFlag = 1;
			}
			else
			{
				if (pRxPacket < sizeof(BlueSerial_RxPacket) - 1)
				{
					BlueSerial_RxPacket[pRxPacket] = RxData;
					pRxPacket++;
				}
			}
		}
		
		USART_ClearITPendingBit(USART3, USART_IT_RXNE);
	}
	
	/* 溢出错误：读一下 DR 清标志，否则会一直进中断 */
	if (USART_GetFlagStatus(USART3, USART_FLAG_ORE) == SET)
	{
		(void)USART_ReceiveData(USART3);
	}
}

/**
  * @brief  裸行没有换行时：空闲 20ms 就认为这一包结束（主循环每圈调用）
  */
void BlueSerial_IdlePoll(void)
{
	if ((RxState == 2) && (BlueSerial_RxFlag == 0) && (pRxPacket > 0) &&
	    ((uint16_t)(TickMs - RxLastTick) >= 20u))
	{
		BlueSerial_RxPacket[pRxPacket] = '\0';
		BlueSerial_RxFlag = 1;
		RxState = 0;
	}
}
