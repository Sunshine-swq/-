#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "PID.h"
#include "Attitude.h"
#include "Display.h"
#include "Telemetry.h"
#include "Control.h"

/*==============================================================================
 *  BalanceCar + 速度环
 *
 *  在“只做直立平衡”的版本上把速度环加回来：
 *    - 角度环（10ms）+ 速度环（50ms）
 *    - 编码器测速（TIM2 / TIM3）
 *    - 仍然没有转向环 / 导航 / 摇杆 / Flash 参数
 *
 *  控制流：
 *    10ms：IMU → 互补滤波 → 角度环 → 左右轮同样的 PWM
 *    50ms：编码器测速 → 目标速度斜坡 → 速度环（输出 = 目标倾角）→ 角度环 Target
 *
 *  速度目标 SpeedSet（m/s）：K2/K3 按键或串口 [S,0.3] 改，默认 0（站住不走）。
 *============================================================================*/

/* 角度环：5 / 0.1 / 5（OnlyBalanceCar 里调过的那组） */
PID_t AnglePID = {
	.Kp = 5,
	.Ki = 0.1,
	.Kd = 5,
	
	.OutMax = 100,
	.OutMin = -100,
	
	.ErrorIntMax = 600,
	.ErrorIntMin = -600,
};

/* 速度环：Kp=2.0 Ki=0.05 Kd=0，Out 是“目标倾角（度）”，限幅 ±20 */
PID_t SpeedPID = {
	.Kp = 2.0,
	.Ki = 0.05,
	.Kd = 0,
	
	.OutMax = 20,
	.OutMin = -20,
	
	.ErrorIntMax = 150,
	.ErrorIntMin = -150,
};

/*==============================================================================
 *  全局状态
 *============================================================================*/
uint8_t RunFlag = 0;				/* 1 = 正在平衡 */
volatile uint16_t TickMs = 0;		/* 开机毫秒数，1ms 中断里累加 */

uint8_t KeyNum;

volatile uint8_t FallFlag = 0;	/* 倒地保护触发过（主循环打印一次） */

int16_t LeftPWM, RightPWM;			/* 左右轮最终 PWM */
int16_t AvePWM;						/* 平均 PWM */

float AngleTrim = 0.0f;				/* 平衡目标角：按 K1 时的 Angle */

float LeftSpeed, RightSpeed;		/* 转/秒 */
float AveSpeed;						/* 平均速度（转/秒） */
float SpeedCmdRamp;					/* 斜坡后的速度给定（转/秒） */
float SpeedSet;						/* 手动速度设定（m/s） */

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
	PID_Reset(&SpeedPID);
	
	/* 目标角度零点 = 按 K1 时的车体姿态 */
	AngleTrim = Angle;
	AnglePID.Target = AngleTrim;
	
	SpeedCmdRamp = 0;			/* 启动从 0 速度开始 */
	RunFlag = 1;
	
	BlueSerial_Printf("[arm,ok,trim=%.1f]\r\n", AngleTrim);
}

void App_Disarm(void)
{
	RunFlag = 0;
	Motor_SetPWM(1, 0);
	Motor_SetPWM(2, 0);
	SpeedCmdRamp = 0;
	SpeedSet = 0;
	PID_Reset(&AnglePID);
	PID_Reset(&SpeedPID);
	
	BlueSerial_Printf("[off]\r\n");
}

/*==============================================================================
 *  调速：K2/K3 和串口 [S,...] 都走这里
 *============================================================================*/
void App_SetSpeed(float mps)
{
	if (mps >  SPEED_SET_MAX) { mps =  SPEED_SET_MAX; }
	if (mps < -SPEED_SET_MAX) { mps = -SPEED_SET_MAX; }
	
	SpeedSet = mps;
}

/*==============================================================================
 *  main
 *============================================================================*/
int main(void)
{
	OLED_Init();
	Attitude_Init();			/* MPU6050_Init + 用加速度计给初始角度（不标定） */
	Motor_Init();
	Encoder_Init();				/* 速度环要测速 */
	LED_Init();
	Key_Init();
	BlueSerial_Init();
	Telemetry_Init();
	Display_Init();
	
	/* 开机提示（等用户把车扶正） */
	OLED_Clear();
	OLED_Printf(0, 0,  OLED_6X8, "BalanceCar+Spd");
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
		else if (KeyNum == 2)				/* K2 短按：加速 */
		{
			App_SetSpeed(SpeedSet + SPEED_STEP);
			BlueSerial_Printf("[spd,%.2f]\r\n", SpeedSet);
		}
		else if (KeyNum == 3)				/* K3 短按：减速 */
		{
			App_SetSpeed(SpeedSet - SPEED_STEP);
			BlueSerial_Printf("[spd,%.2f]\r\n", SpeedSet);
		}
		else if (KeyNum == 4)				/* K4 短按：直接停 */
		{
			App_Disarm();
		}
		else if (KeyNum == 12)				/* K2 长按：换显示页 */
		{
			Display_NextPage();
		}
		else if (KeyNum == 11)				/* K1 长按：下次启动强制重新标定 */
		{
			CalibDone = 0;
			BlueSerial_Printf("[ok,recal on next start]\r\n");
		}
		
		if (FallFlag)
		{
			FallFlag = 0;
			BlueSerial_Printf("[err,fall,Ang=%.1f,Trim=%.1f]\r\n", Angle, AngleTrim);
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
	static uint16_t SpeedCount;
	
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
			
			/* 倒地自动停机【已按要求关闭】：只有按按钮（K1/K4）或串口 [D] 才会停。
			 * 原来的逻辑：|Angle - AngleTrim| > FALL_ANGLE 就 RunFlag=0 并断电机。 */
#if 0
			if (((Angle - AngleTrim) > FALL_ANGLE) || ((Angle - AngleTrim) < -FALL_ANGLE))
			{
				if (RunFlag)
				{
					RunFlag = 0;
					FallFlag = 1;
					Motor_SetPWM(1, 0);
					Motor_SetPWM(2, 0);
				}
			}
#endif
			
			if (RunFlag)
			{
				AnglePID.Actual = Angle;
				PID_Update(&AnglePID);
				
				/* 平衡车是“负增益”对象：前倾要往前冲，所以取反 */
				AvePWM = (int16_t)(-AnglePID.Out);
				
				/* 没有转向环：左右轮给一样的 PWM */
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
		
		/* ============ 50ms：测速 + 速度环 ============ */
		SpeedCount++;
		if (SpeedCount >= PERIOD_SPEED_MS)
		{
			int16_t cntL, cntR;
			
			SpeedCount = 0;
			
			cntL = Encoder_Get(1);
			cntR = Encoder_Get(2);
			
			/* 计数 → 转/秒 */
			LeftSpeed  = cntL / (ENC_COUNTS_PER_REV * (PERIOD_SPEED_MS / 1000.0f));
			RightSpeed = cntR / (ENC_COUNTS_PER_REV * (PERIOD_SPEED_MS / 1000.0f));
			AveSpeed   = (LeftSpeed + RightSpeed) / 2.0f;
			
			if (RunFlag)
			{
				/* 目标速度（m/s 换成 转/秒）过一层斜坡，防猛冲 */
				{
					float d = (SpeedSet / WHEEL_CIRC) - SpeedCmdRamp;
					if (d >  SPEED_RAMP_STEP) { d =  SPEED_RAMP_STEP; }
					if (d < -SPEED_RAMP_STEP) { d = -SPEED_RAMP_STEP; }
					SpeedCmdRamp += d;
				}
				
				SpeedPID.Target = SpeedCmdRamp;
				SpeedPID.Actual = AveSpeed;
				PID_Update(&SpeedPID);
				
				/* 速度环的输出 = 目标倾角（相对零点加上 AngleTrim） */
				AnglePID.Target = SpeedPID.Out + AngleTrim;
			}
		}
	}
}
