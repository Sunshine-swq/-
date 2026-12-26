#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "Motor.h"
#include "Serial.h"
#include "PID.h"
#include "Attitude.h"
#include "Display.h"
#include "Telemetry.h"
#include "Control.h"

/*==============================================================================
 *  BalanceOnly —— 只做直立平衡的极简版
 *
 *  只保留“站着别倒”这一件事：
 *    - 只有角度环（PD），没有速度环 / 转向环 / 导航 / 摇杆
 *    - 不用编码器（不用测速）
 *    - 没有 Flash 参数
 *
 *  控制全在 1ms 定时中断里：
 *    10ms：读 IMU → 互补滤波 → 角度环 PID → 取反 → 左右轮给同样的 PWM
 *
 *  因为只有角度环、没有速度环，车会在原地自己慢慢溜（这属于正常现象），
 *  它的作用就是把直立环调稳 / 单独验证姿态与角度环。
 *============================================================================*/

/* 角度环参数：原（3 / 0.1 / 3）追不上，先把 Kp、Kd 加到 5 试试 */
PID_t AnglePID = {
	.Kp = 5,
	.Ki = 0.1,
	.Kd = 5,
	
	.OutMax = 100,
	.OutMin = -100,
	
	.ErrorIntMax = 600,
	.ErrorIntMin = -600,
};

/*==============================================================================
 *  全局状态
 *============================================================================*/
uint8_t RunFlag = 0;				/* 1 = 正在平衡 */
volatile uint16_t TickMs = 0;		/* 开机毫秒数，1ms 中断里累加 */

uint8_t KeyNum;

int16_t LeftPWM, RightPWM;			/* 左右轮最终 PWM */
int16_t AvePWM;						/* 平均 PWM */

/*==============================================================================
 *  启停
 *============================================================================*/
void App_Arm(void)
{
	/* 车没立正就不许启动，否则一按就窜出去 */
	if ((Angle > ARM_ANGLE) || (Angle < -ARM_ANGLE))
	{
		BlueSerial_Printf("[err,not upright,%.1f]\r\n", Angle);
		return;
	}
	
	/* ---- 陀螺零偏：本次上电只标一次，之后启动直接开始 ---- */
	if (CalibDone == 0)
	{
		OLED_Clear();
		OLED_Printf(0, 0,  OLED_6X8, "Calibrating...");
		OLED_Printf(0, 16, OLED_6X8, "Keep still!");
		OLED_Update();
		
		if (Attitude_Calibrate() == 0)
		{
			BlueSerial_Printf("[err,keep still]\r\n");
			OLED_Clear();
			OLED_Printf(0, 0, OLED_6X8, "Calib failed");
			OLED_Printf(0, 16, OLED_6X8, "Press K1 retry");
			OLED_Update();
			return;
		}
	}
	
	PID_Reset(&AnglePID);
	
	/* 目标角度 = 按 K1 时的车体姿态（标定后 Angle 已经刷新成当前加速度计角）。
	 * 板子装不到绝对 0° 时，就以启动这一下的姿态当作直立姿态。 */
	AnglePID.Target = Angle;
	RunFlag = 1;
}

void App_Disarm(void)
{
	RunFlag = 0;
	Motor_SetPWM(1, 0);
	Motor_SetPWM(2, 0);
	PID_Reset(&AnglePID);
}

/*==============================================================================
 *  main
 *============================================================================*/
int main(void)
{
	OLED_Init();
	Attitude_Init();			/* MPU6050_Init + 用加速度计给初始角度（不标定） */
	Motor_Init();
	LED_Init();
	Key_Init();
	BlueSerial_Init();
	Telemetry_Init();
	Display_Init();
	
	/* 开机提示（等用户把车扶正） */
	OLED_Clear();
	OLED_Printf(0, 0,  OLED_6X8, "BalanceOnly ready");
	OLED_Printf(0, 16, OLED_6X8, "Angle %6.2f", Angle);
	OLED_Printf(0, 32, OLED_6X8, "Hold upright");
	OLED_Printf(0, 40, OLED_6X8, "K1 calib & run");
	OLED_Update();
	Delay_ms(1500);
	
	Timer_Init();				/* 最后再启动 1ms 节拍 */
	
	while (1)
	{
		KeyNum = Key_GetNum();
		if (KeyNum == 1)					/* K1 短按：启动 / 停止 */
		{
			if (RunFlag) { App_Disarm(); }
			else         { App_Arm();    }
		}
		else if (KeyNum == 4)				/* K4 短按：直接停 */
		{
			App_Disarm();
		}
		else if (KeyNum == 11)				/* K1 长按：下次启动强制重新标定 */
		{
			CalibDone = 0;
			BlueSerial_Printf("[ok,recal on next start]\r\n");
		}
		
		if (RunFlag) { LED_ON(); }
		else         { LED_OFF(); }
		
		/* 上位机：收命令（[AP,..] 等），再每 100ms 发一帧波形 */
		Telemetry_Poll();
		Telemetry_Update();
		
		/* OLED 刷新（5Hz，刷屏要几毫秒，不能太快） */
		{
			static uint16_t DisplayTime;
			if ((uint16_t)(TickMs - DisplayTime) >= 200)
			{
				DisplayTime = TickMs;
				Display_Update();
			}
		}
	}
}

/*==============================================================================
 *  1ms 定时中断：所有控制都在这里跑
 *============================================================================*/
void TIM4_IRQHandler(void)
{
	static uint16_t AngleCount;
	
	if (TIM_GetITStatus(TIM4, TIM_IT_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
		
		TickMs++;
		Key_Tick();
		
		/* ============ 10ms：姿态 + 角度环 ============ */
		AngleCount++;
		if (AngleCount >= PERIOD_ANGLE_MS)
		{
			AngleCount = 0;
			
			Attitude_Update();
			
			/* 倒地保护：偏离“目标角”太多就立刻断电，否则电机堵转烧掉 */
			if ((Angle - AnglePID.Target > FALL_ANGLE) || (Angle - AnglePID.Target < -FALL_ANGLE))
			{
				if (RunFlag)
				{
					RunFlag = 0;
					Motor_SetPWM(1, 0);
					Motor_SetPWM(2, 0);
				}
			}
			
			if (RunFlag)
			{
				AnglePID.Actual = Angle;
				PID_Update(&AnglePID);
				
				/* 平衡车是“负增益”对象：前倾要往前冲，所以取反 */
				AvePWM = (int16_t)(-AnglePID.Out);
				
				/* 只有直立环：左右轮给一样的 PWM（没有差速） */
				LeftPWM  = AvePWM;
				RightPWM = AvePWM;
				
				if (LeftPWM  > 100)  { LeftPWM  = 100;  }
				if (LeftPWM  < -100) { LeftPWM  = -100; }
				if (RightPWM > 100)  { RightPWM = 100;  }
				if (RightPWM < -100) { RightPWM = -100; }
				
				Motor_SetPWM(1, LeftPWM);
				Motor_SetPWM(2, RightPWM);
			}
			else
			{
				Motor_SetPWM(1, 0);
				Motor_SetPWM(2, 0);
			}
		}
	}
}
