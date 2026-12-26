#include "stm32f10x.h"                  // Device header
#include "Param.h"
#include "Control.h"

/**
  * 参数掉电保存：把三个环的 Kp/Ki/Kd 和积分限幅写进 Flash 最后一页
  *
  * 【为什么要它】
  *   串口 [AP,3.0] 这种在线调参，断电就没了。考核里"参数掉电后不丢失"
  *   就是这一条。
  *
  * 【存在哪】
  *   STM32F103C8 有 64KB Flash，一页 1KB，最后一页是 0x0800FC00~0x0800FFFF。
  *   程序只用了 25KB 左右，写最后一页不会碰到代码。
  *
  * 【怎么保证读写对】
  *   结构体里带 magic 和 sum 两个校验：
  *   - 新片子的 Flash 全是 0xFF，magic 对不上 → 用 main.c 里的默认参数
  *   - 写到一半掉电，sum 对不上 → 同样退回默认参数，不会用乱数去开车
  *
  * ★注意：擦一页 Flash 要 20~40ms，这期间 CPU 会停住。
  *   所以只允许在"没在跑"的时候存（Telemetry.c 里已经做了判断），
  *   一边开会一边存会把车摔了。
  */
#define PARAM_ADDR		0x0800FC00u
#define PARAM_MAGIC		0x50494431u		/* 随便取的魔数，'PID1' */

typedef struct {
	uint32_t magic;
	float    kp[3];			/* 角度 / 速度 / 转向 */
	float    ki[3];
	float    kd[3];
	float    intmax[3];		/* 积分限幅（对称使用，正负各一半） */
	uint32_t sum;
} ParamBlock;

static uint32_t Param_Sum(const uint32_t *p, uint32_t words)
{
	uint32_t s = 0x12345678u;
	uint32_t i;
	for (i = 0; i < words; i++)
	{
		s += p[i];
		s = (s << 7) | (s >> 25);
	}
	return s;
}

/**
  * @brief  上电时调用：有合法参数就覆盖默认值
  */
void Param_Init(void)
{
	const ParamBlock *b = (const ParamBlock *)PARAM_ADDR;
	uint32_t n = (sizeof(ParamBlock) - sizeof(uint32_t)) / 4;
	
	if (b->magic != PARAM_MAGIC)
	{
		return;								/* 从没存过 */
	}
	if (b->sum != Param_Sum((const uint32_t *)b, n))
	{
		return;								/* 数据坏了 */
	}
	
	AnglePID.Kp = b->kp[0];   AnglePID.Ki = b->ki[0];   AnglePID.Kd = b->kd[0];
	SpeedPID.Kp = b->kp[1];   SpeedPID.Ki = b->ki[1];   SpeedPID.Kd = b->kd[1];
	TurnPID.Kp  = b->kp[2];   TurnPID.Ki  = b->ki[2];   TurnPID.Kd  = b->kd[2];
	
	AnglePID.ErrorIntMax =  b->intmax[0];   AnglePID.ErrorIntMin = -b->intmax[0];
	SpeedPID.ErrorIntMax =  b->intmax[1];   SpeedPID.ErrorIntMin = -b->intmax[1];
	TurnPID.ErrorIntMax  =  b->intmax[2];   TurnPID.ErrorIntMin  = -b->intmax[2];
}

/**
  * @brief  保存当前参数到 Flash
  * @retval 1=成功  0=失败
  */
uint8_t Param_Save(void)
{
	ParamBlock b;
	const uint16_t *h = (const uint16_t *)&b;
	uint16_t i;
	FLASH_Status st;
	
	b.magic = PARAM_MAGIC;
	b.kp[0] = AnglePID.Kp;   b.kp[1] = SpeedPID.Kp;   b.kp[2] = TurnPID.Kp;
	b.ki[0] = AnglePID.Ki;   b.ki[1] = SpeedPID.Ki;   b.ki[2] = TurnPID.Ki;
	b.kd[0] = AnglePID.Kd;   b.kd[1] = SpeedPID.Kd;   b.kd[2] = TurnPID.Kd;
	b.intmax[0] = AnglePID.ErrorIntMax;
	b.intmax[1] = SpeedPID.ErrorIntMax;
	b.intmax[2] = TurnPID.ErrorIntMax;
	
	b.sum = Param_Sum((const uint32_t *)&b,
	                  (sizeof(ParamBlock) - sizeof(uint32_t)) / 4);
	
	FLASH_Unlock();
	FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
	
	FLASH_ErasePage(PARAM_ADDR);
	
	for (i = 0; i < sizeof(ParamBlock) / 2; i++)
	{
		st = FLASH_ProgramHalfWord(PARAM_ADDR + (uint32_t)i * 2, h[i]);
		if (st != FLASH_COMPLETE)
		{
			FLASH_Lock();
			return 0;
		}
	}
	
	FLASH_Lock();
	
	/* 写完再读回来比一次，稳一点 */
	{
		const ParamBlock *v = (const ParamBlock *)PARAM_ADDR;
		if ((v->magic != PARAM_MAGIC) || (v->sum != b.sum))
		{
			return 0;
		}
	}
	
	return 1;
}
