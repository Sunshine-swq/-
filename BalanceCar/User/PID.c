#include "stm32f10x.h"                  // Device header
#include "PID.h"

/**
  * 通用 PID（位置式）
  *
  * Out = Kp*Error0 + Ki*ErrorInt - Kd*(Actual - Actual1) + 死区补偿
  *
  *   Error0   本次误差 = Target - Actual
  *   ErrorInt 误差累加（带上下限，防止积分饱和）
  *   Kd 那一项用"测量值的变化量"而不是"误差的变化量"，
  *   这样改 Target 时不会产生微分冲击（平衡车目标值是会跳变的）。
  *
  * ★ Kd 的单位注意：它是"每个控制周期角度变化多少度"，不是"每秒"。
  *   所以同样的物理阻尼，周期 10ms 时 Kd 要比周期 5ms 时小一倍。
  */
void PID_Init(PID_t *p)
{
	p->Target = 0;
	p->Actual = 0;
	p->Actual1 = 0;
	p->Out = 0;
	p->Error0 = 0;
	p->Error1 = 0;
	p->ErrorInt = 0;
}

/**
  * @brief  只清运行状态，不动 Kp/Ki/Kd 和限幅（启动/停止时用）
  */
void PID_Reset(PID_t *p)
{
	p->Actual = 0;
	p->Actual1 = 0;
	p->Out = 0;
	p->Error0 = 0;
	p->Error1 = 0;
	p->ErrorInt = 0;
}

void PID_Update(PID_t *p)
{
	/* 1. 算误差 */
	p->Error1 = p->Error0;
	p->Error0 = p->Target - p->Actual;
	
	/* 2. 积分（Ki=0 时直接清零，避免残留）
	 *    ErrorIntSep > 0 时启用积分分离：误差大（撞墙/急加速）的那几拍不积分，
	 *    只靠 P 项响应，防止 ErrorInt 一路顶到限幅、之后来回摆。 */
	if (p->Ki != 0)
	{
		uint8_t allow = 1;
		
		if (p->ErrorIntSep > 0.0f)
		{
			float e = p->Error0;
			if (e < 0.0f) { e = -e; }
			if (e > p->ErrorIntSep) { allow = 0; }
		}
		
		if (allow)
		{
			p->ErrorInt += p->Error0;
			
			if (p->ErrorInt > p->ErrorIntMax) { p->ErrorInt = p->ErrorIntMax; }
			if (p->ErrorInt < p->ErrorIntMin) { p->ErrorInt = p->ErrorIntMin; }
		}
	}
	else
	{
		p->ErrorInt = 0;
	}
	
	/* 3. 算输出 */
	p->Out = p->Kp * p->Error0
	       + p->Ki * p->ErrorInt
	       - p->Kd * (p->Actual - p->Actual1);
	
	/* 4. 死区补偿：电机在很小的占空比下转不动，给一点偏移 */
	if (p->Out > 0) { p->Out += p->OutOffset; }
	if (p->Out < 0) { p->Out -= p->OutOffset; }
	
	/* 5. 输出限幅 */
	if (p->Out > p->OutMax) { p->Out = p->OutMax; }
	if (p->Out < p->OutMin) { p->Out = p->OutMin; }
	
	p->Actual1 = p->Actual;
}
