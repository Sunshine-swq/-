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
 *  BalanceOnly —— 江协三环算法（角度 + 速度 + 转向）
 *
 *  按江协「转向环实现转弯」那套：
 *    10ms：IMU → 互补滤波 → 角度环 → AvePWM
 *          LeftPWM = AvePWM + DifPWM/2 ; RightPWM = AvePWM - DifPWM/2
 *    50ms：编码器测速 → AveSpeed / DifSpeed
 *          SpeedPID → AnglePID.Target = SpeedPID.Out + AngleTrim
 *          TurnPID  → DifPWM（差速 PWM）
 *
 *  江协算法，参数结合我们车：AnglePID 5/0.1/5（江协 3/3 追不上），
 *                         SpeedPID 2.0/0.05/0（±20°），TurnPID 2.0/0.05/0（±50）
 *  保留：AngleTrim（按 K1 时的角度，江协是 Angle 正好 0）、SpeedSet（[S,x] / K2K3）、
 *        串口调参（AngleKp/SpeedKp/TurnKp…）、[T,x] 转向给定。
 *  倒地自动停机 / 串口 [D] 仍按之前要求关闭。
 *============================================================================*/

/* 角度环：算法用江协的；Kp/Kd 用我们之前实测调出来的 5/5（江协默认 3/3 追不上） */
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

/* 转向环：江协参数，Out 是左右轮的差速 PWM，限幅 ±50 */
PID_t TurnPID = {
	.Kp = 2.0,
	.Ki = 0.05,
	.Kd = 0,
	
	.OutMax = 50,
	.OutMin = -50,
	
	.ErrorIntMax = 20,
	.ErrorIntMin = -20,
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
int16_t DifPWM;						/* 差速 PWM（转向环输出） */

float AngleTrim = 0.0f;				/* 平衡目标角：按 K1 时的 Angle */

float LeftSpeed, RightSpeed;		/* 转/秒 */
float AveSpeed;						/* 平均速度（转/秒） */
float DifSpeed;						/* 左右速度差（转/秒） */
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
	PID_Reset(&TurnPID);
	
	/* 目标角度零点 = 按 K1 时的车体姿态 */
	AngleTrim = Angle;
	AnglePID.Target = AngleTrim;
	DifPWM = 0;
	TurnPID.Target = 0;
	
	RunFlag = 1;
	
	BlueSerial_Printf("[arm,ok,trim=%.1f]\r\n", AngleTrim);
}

void App_Disarm(void)
{
	RunFlag = 0;
	Motor_SetPWM(1, 0);
	Motor_SetPWM(2, 0);
	SpeedSet = 0;
	DifPWM = 0;
	TurnPID.Target = 0;
	PID_Reset(&AnglePID);
	PID_Reset(&SpeedPID);
	PID_Reset(&TurnPID);
	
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
	OLED_Printf(0, 0,  OLED_6X8, "BalanceOnly+Spd");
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
				
				/* 江协混控：平均 PWM ± 差速 / 2 */
				LeftPWM  = (int16_t)(AvePWM + DifPWM / 2);
				RightPWM = (int16_t)(AvePWM - DifPWM / 2);
				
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
			
			/* 计数 → 转/秒：11 线 × 4 倍频 × 减速比 30 = 1320 计数/圈
			 * （等价于江协的 /44/0.05/30，用的还是我们车自己的参数） */
			LeftSpeed  = cntL / (ENC_COUNTS_PER_REV * (PERIOD_SPEED_MS / 1000.0f));
			RightSpeed = cntR / (ENC_COUNTS_PER_REV * (PERIOD_SPEED_MS / 1000.0f));
			AveSpeed   = (LeftSpeed + RightSpeed) / 2.0f;
			DifSpeed   = LeftSpeed - RightSpeed;		/* 江协：差，不除 2 */
			
			if (RunFlag)
			{
				/* 速度环：目标速度（m/s → 转/秒）→ 目标倾角 */
				SpeedPID.Target = SpeedSet / WHEEL_CIRC;
				SpeedPID.Actual = AveSpeed;
				PID_Update(&SpeedPID);
				AnglePID.Target = SpeedPID.Out + AngleTrim;	/* 保留零点补偿 */
				
				/* 转向环：左右速度差 → 差速 PWM */
				TurnPID.Actual = DifSpeed;
				PID_Update(&TurnPID);
				DifPWM = (int16_t)TurnPID.Out;
			}
		}
	}
}
