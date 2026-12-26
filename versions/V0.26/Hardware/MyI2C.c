#include "stm32f10x.h"                  // Device header
#include "Delay.h"

/**
  * 软件 I2C（第 1 条总线）：SCL = PB12，SDA = PB13，**只接 MPU6050**
  *
  * ★为什么要分成两条总线：
  *   OLED 用的是 OLED.c 里自己那套 I2C（PB8/PB9），和这里完全独立。
  *   这样"主循环刷屏"和"10ms 中断读陀螺"就不会抢同一对引脚，
  *   刷屏刷到一半被中断打断也不会把 I2C 时序搅乱（不会花屏/角度乱跳）。
  *
  * ★硬件要求：
  *   这两根线必须接上拉电阻（4.7k 到 3.3V）。
  *   STM32 的 GPIO 在"开漏输出"模式下内部上拉是不接通的，
  *   没有上拉就永远读不到高电平，MPU6050 扫不到。
  *
  * ★速度说明：
  *   下面 Delay_us 是注释掉的 —— 不延时的时候 SCL 跑到几 MHz，
  *   已经超出 I2C 规范的 400kHz。之所以能这么干，是因为
  *   OLED_Update() 是阻塞刷屏的，必须刷得足够快（约 1~2ms），
  *   否则定时器中断被关掉太久，控制环会被拖垮。
  *   如果出现花屏 / 偶发读错，先检查上拉电阻，再把 Delay_us 打开降速。
  */
#define I2C_SCL_PIN		GPIO_Pin_12
#define I2C_SDA_PIN		GPIO_Pin_13

void MyI2C_W_SCL(uint8_t BitValue)
{
	GPIO_WriteBit(GPIOB, I2C_SCL_PIN, (BitAction)BitValue);
//	Delay_us(1);
}

void MyI2C_W_SDA(uint8_t BitValue)
{
	GPIO_WriteBit(GPIOB, I2C_SDA_PIN, (BitAction)BitValue);
//	Delay_us(1);
}

uint8_t MyI2C_R_SDA(void)
{
	uint8_t BitValue;
	BitValue = GPIO_ReadInputDataBit(GPIOB, I2C_SDA_PIN);
//	Delay_us(1);
	return BitValue;
}

void MyI2C_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
	GPIO_InitStructure.GPIO_Pin = I2C_SCL_PIN | I2C_SDA_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	GPIO_SetBits(GPIOB, I2C_SCL_PIN | I2C_SDA_PIN);
}

void MyI2C_Start(void)
{
	MyI2C_W_SDA(1);
	MyI2C_W_SCL(1);
	MyI2C_W_SDA(0);
	MyI2C_W_SCL(0);
}

void MyI2C_Stop(void)
{
	MyI2C_W_SDA(0);
	MyI2C_W_SCL(1);
	MyI2C_W_SDA(1);
}

void MyI2C_SendByte(uint8_t Byte)
{
	uint8_t i;
	for (i = 0; i < 8; i++)
	{
		MyI2C_W_SDA(!!(Byte & (0x80 >> i)));
		MyI2C_W_SCL(1);
		MyI2C_W_SCL(0);
	}
}

uint8_t MyI2C_ReceiveByte(void)
{
	uint8_t i, Byte = 0x00;
	MyI2C_W_SDA(1);
	for (i = 0; i < 8; i++)
	{
		MyI2C_W_SCL(1);
		if (MyI2C_R_SDA()) { Byte |= (0x80 >> i); }
		MyI2C_W_SCL(0);
	}
	return Byte;
}

void MyI2C_SendAck(uint8_t AckBit)
{
	MyI2C_W_SDA(AckBit);
	MyI2C_W_SCL(1);
	MyI2C_W_SCL(0);
}

uint8_t MyI2C_ReceiveAck(void)
{
	uint8_t AckBit;
	MyI2C_W_SDA(1);
	MyI2C_W_SCL(1);
	AckBit = MyI2C_R_SDA();
	MyI2C_W_SCL(0);
	return AckBit;
}
