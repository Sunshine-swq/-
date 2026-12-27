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
#include "Navigation.h"

/* 3 点中值：用来剔除编码器速度的野值 */
static float Med3(float a, float b, float c)
{
	if (a > b) { float t = a; a = b; b = t; }
	if (b > c) { float t = b; b = c; c = t; }
	if (a > b) { float t = a; a = b; b = t; }
	return b;
}


/*==============================================================================
 *  BalanceCar —— 三环逻辑（角度 + 速度 + 转向）
 *
 *  参数 / 写法全部照参考那份：
 *    - 姿态：AngleAcc = -atan2(AX,AZ)/π*180 + 0.5，α=0.01 互补滤波；
 *            陀螺零偏仍按 K1 时现场标定（不用写死的 16）
 *    - 角度环：5 / 0.1 / 5，OutOffset = 3，Out ±100
 *    - 速度环：2 / 0.05 / 0，Out = 目标倾角 ±20
 *    - 转向环：4 / 3 / 0，Out = 差速 PWM ±50
 *    - 测速：Encoder_Get / 1320 / 0.05（我们自己的轮子：11 线×4×减速比 30）
 *    - 混控：Left = AvePWM + DifPWM/2，Right = AvePWM - DifPWM/2
 *    - |Angle| > 50° → RunFlag = 0（倒地保护）
 *
 *  只改了这些（我们自己的东西）：
 *    - 速度设定走 SpeedSet（[S,x] / K2K3）→ SpeedPID.Target = SpeedSet / WHEEL_CIRC
 *    - 转向给定 [T,x] → TurnPID.Target
 *    - 串口调参 [slider,AngleKp,5] 等
 *    - 速度环符号宏 SPEED_LOOP_DIR（我们实测这台车要 -1）
 *============================================================================*/

/* 角度环： 5 / 0.1 / 5，OutOffset = 3（死区补偿） */
PID_t AnglePID = {
	.Kp = 5,
	.Ki = 0.1,
	.Kd = 5,
	
	.OutMax = 100,
	.OutMin = -100,
	
	.OutOffset = 3,
	
	.ErrorIntMax = 600,
	.ErrorIntMin = -600,
};

/* 速度环： 2.0 / 0.05 / 0，Out = 目标倾角（度）±20 */
PID_t SpeedPID = {
	.Kp = 2.0,
	.Ki = 0.05,
	.Kd = 0,
	
	.OutMax = 20,
	.OutMin = -20,
	
	.ErrorIntMax = 150,
	.ErrorIntMin = -150,
	
	.ErrorIntSep = SPEED_INT_SEP,
};

/* 转向环：3.0 / 0.6 / 0，限幅 ±25 */
PID_t TurnPID = {
	.Kp = 3.0,
	.Ki = 0.6,
	.Kd = 0,
	
	.OutMax = 25,
	.OutMin = -25,
	
	.ErrorIntMax = 20,
	.ErrorIntMin = -20,
	
	.ErrorIntSep = TURN_INT_SEP,
};

/*==============================================================================
 *  全局状态
 *============================================================================*/
uint8_t RunFlag = 0;				/* 1 = 正在平衡 */
volatile uint16_t TickMs = 0;		/* 开机毫秒数，1ms 中断里累加 */

uint8_t KeyNum;

volatile uint8_t FallFlag = 0;		/* 倒地保护触发过（主循环打印一次） */

int16_t LeftPWM, RightPWM;			/* 左右轮最终 PWM */
int16_t AvePWM;						/* 平均 PWM */
int16_t DifPWM;						/* 差速 PWM（转向环输出） */

float LeftSpeed, RightSpeed;		/* 转/秒 */
float AveSpeed;						/* 平均速度（转/秒） */
float DifSpeed;						/* 左右速度差（转/秒） */
float SpeedSet;						/* 手动速度设定（m/s） */
float SpeedCmdEff = 0.0f;			/* 松手减速斜坡后的目标速度（转/秒） */
float OdoScale = 1.0f;				/* 里程计比例校准（[K,1.05]） */
float AngleTrim = 0.0f;				/* 平衡目标角 = 按 K1 标定时的 Angle */

/*==============================================================================
 *  启停
 *============================================================================*/
void App_Arm(void)
{
	/* 车没立正就不许启动 */
	if ((Angle > ARM_ANGLE) || (Angle < -ARM_ANGLE))
	{
		BlueSerial_Printf("[err,not upright,%.1f]\r\n", Angle);
		return;
	}
	
	/* ---- 陀螺零偏：本次上电只标一次 ---- */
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
		
		/* 目标平衡角只在（重新）标定时记一次，和陀螺零偏一起“固定”下来。
		 * 之后按 K1 只启停，不再改 AngleTrim —— 不用每次都把车扶得笔直。
		 * 想改就长按 K1（清 CalibDone）→ 下次按 K1 重新标定并更新它。 */
		AngleTrim = Angle;
	}
	
	PID_Init(&AnglePID);
	PID_Init(&SpeedPID);
	PID_Init(&TurnPID);
	
	/* 目标角 = 上次标定时定下的 AngleTrim（之后 K1 启停不再改它） */
	AnglePID.Target = AngleTrim;
	
	/* 重要：PID_Init 把 Actual1 清 0；如果 Angle 本身不是 0（板子装歪时有零点偏移），
	 * 第一次 PID_Update 就会算出 -Kd*(Angle-0) 的微分冲击（Kd=5、Angle=15 就是 -75 PWM）。
	 * 所以启动时把 Actual/Actual1 对齐到当前角度，消除这个冲击。 */
	AnglePID.Actual  = Angle;
	AnglePID.Actual1 = Angle;
	AnglePID.Error0  = 0;
	AnglePID.ErrorInt = 0;
	
	/* 启动时把当前位置/朝向当作坐标原点 */
	Navigation_Reset();
	
	SpeedPID.Target = 0;
	TurnPID.Target = 0;
	NavSpeedCmd = 0;
	NavTurnCmd = 0;
	SpeedCmdEff = 0;
	SpeedSet = 0;
	DifPWM = 0;
	
	RunFlag = 1;
	
	BlueSerial_Printf("[arm,ok,trim=%.1f]\r\n", AngleTrim);
}

void App_Disarm(void)
{
	RunFlag = 0;
	Motor_SetPWM(1, 0);
	Motor_SetPWM(2, 0);
	DifPWM = 0;
	SpeedPID.Target = 0;
	TurnPID.Target = 0;
	NavSpeedCmd = 0;
	NavTurnCmd = 0;
	SpeedCmdEff = 0;
	SpeedSet = 0;
	PID_Init(&AnglePID);
	PID_Init(&SpeedPID);
	PID_Init(&TurnPID);
	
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
	JoyActive = 0;						/* 手动给速度后不再受摇杆超时影响 */
	Navigation_Stop();						/* 手动调速 = 退出航点导航 */
	NavSpeedCmd = SpeedSet / WHEEL_CIRC;	/* m/s → 转/秒 */
	NavTurnCmd = 0;
}

/*==============================================================================
 *  main
 *============================================================================*/
int main(void)
{
	OLED_Init();
	Attitude_Init();			/* MPU6050_Init + 用加速度计给初始角度 */
	Motor_Init();
	Encoder_Init();
	Navigation_Init();		/* 导航（里程计/航点）初始化 */
	LED_Init();
	Key_Init();
	BlueSerial_Init();
	Telemetry_Init();
	Display_Init();
	
	/* 开机提示 */
	OLED_Clear();
	OLED_Printf(0, 0,  OLED_6X8, "BalanceCar JX");
	OLED_Printf(0, 16, OLED_6X8, "Angle %6.2f", Angle);
	OLED_Printf(0, 32, OLED_6X8, "Hold upright");
	OLED_Printf(0, 40, OLED_6X8, "K1 run / stop");
	OLED_Update();
	Delay_ms(1500);
	
	Timer_Init();				/* 最后再启动 1ms 节拍 */
	
	while (1)
	{
		KeyNum = Key_GetNum();
		if (KeyNum != 0)
		{
			/* 每次按键事件都向上位机发一条提示 */
			BlueSerial_Printf("[key,%d,%s]\r\n", KeyNum,
			                  (KeyNum == 1)  ? "K1" :
			                  (KeyNum == 2)  ? "K2" :
			                  (KeyNum == 3)  ? "K3" :
			                  (KeyNum == 4)  ? "K4" :
			                  (KeyNum == 11) ? "K1-long" :
			                  (KeyNum == 12) ? "K2-long" :
			                  (KeyNum == 13) ? "K3-long" :
			                  (KeyNum == 14) ? "K4-long" : "?");
		}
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
		else if (KeyNum == 4)				/* K4 短按：忽略（改成只有长按才停，防误触） */
		{
		}
		else if (KeyNum == 14)				/* K4 长按（≥1s）：停 */
		{
			App_Disarm();
		}
		else if (KeyNum == 12)				/* K2 长按：换显示页 */
		{
			Display_NextPage();
		}
		else if (KeyNum == 11)				/* K1 长按：下次启动重新标定 */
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
		
		/* 上位机：收命令 + 发数据 */
		Telemetry_Poll();
		Telemetry_Update();
		Telemetry_Event();		/* 导航事件（到点/超时）提示 */
		
		/* OLED 刷新（5Hz） */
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
			
			/* 倒地保护：|Angle| > 50° → 停（FALL_PROTECT=0 时关闭） */
			if (FALL_PROTECT && (((Angle - AngleTrim) > FALL_ANGLE) || ((Angle - AngleTrim) < -FALL_ANGLE)))
			{
				if (RunFlag)
				{
					RunFlag = 0;
					FallFlag = 1;
					Motor_SetPWM(1, 0);
					Motor_SetPWM(2, 0);
				}
			}
			
			if (RunFlag)
			{
				AnglePID.Actual = Angle;
				PID_Update(&AnglePID);
				
				AvePWM = (int16_t)(-AnglePID.Out);
				
				/* 混控：平均 PWM ± 差速/2。
				 * 差值不能把某一侧顶出 ±100 —— 单边削顶会让平均 PWM 突变（车会“抽一下”），
				 * 所以先按剩余余量把差速缩小，保证左右平均不变。 */
				{
					int16_t half = DifPWM / 2;
					int16_t room = 100 - ((AvePWM >= 0) ? AvePWM : -AvePWM);
					if (half >  room) { half =  room; }
					if (half < -room) { half = -room; }
					LeftPWM  = (int16_t)(AvePWM + half);
					RightPWM = (int16_t)(AvePWM - half);
				}
				
				Motor_SetPWM(1, LeftPWM);
				Motor_SetPWM(2, RightPWM);
			}
			else
			{
				Motor_SetPWM(1, 0);
				Motor_SetPWM(2, 0);
			}
		}
		
		/* ============ 50ms：测速 + 速度环 + 转向环 ============ */
		SpeedCount++;
		if (SpeedCount >= PERIOD_SPEED_MS)
		{
			int16_t cntL, cntR;
			float   dL, dR;
			
			SpeedCount = 0;
			
			cntL = Encoder_Get(1);
			cntR = Encoder_Get(2);
			
			/* 我们自己的编码器：11 线 × 4 倍频 × 减速比 30 = 1320 计数/圈
			 * （参考那份写的是 /44/0.05/9.27666，那是他车的减速比，不能用） */
			LeftSpeed  = cntL / (ENC_COUNTS_PER_REV * (PERIOD_SPEED_MS / 1000.0f));
			RightSpeed = cntR / (ENC_COUNTS_PER_REV * (PERIOD_SPEED_MS / 1000.0f));
			
			
			/* 编码器中值滤波（3 点）+ 变化率限幅：
			 * 单帧野值（实测偶有 ~0 跳到 -10 转/秒）被中值直接剔除；
			 * 变化率再限幅 4 转/秒/50ms（真加速也到不了这么快），兜底连续异常。 */
			{
				static float winL[3], winR[3];
				static uint8_t idx = 0;
				static float lastL = 0.0f, lastR = 0.0f;
				float mL, mR;
				
				winL[idx] = LeftSpeed;
				winR[idx] = RightSpeed;
				idx = (uint8_t)((idx + 1) % 3);
				
				mL = Med3(winL[0], winL[1], winL[2]);
				mR = Med3(winR[0], winR[1], winR[2]);
				
				if ((mL - lastL) >  4.0f) { mL = lastL + 4.0f; }
				if ((mL - lastL) < -4.0f) { mL = lastL - 4.0f; }
				if ((mR - lastR) >  4.0f) { mR = lastR + 4.0f; }
				if ((mR - lastR) < -4.0f) { mR = lastR - 4.0f; }
				
				lastL = mL;
				lastR = mR;
				LeftSpeed = mL;
				RightSpeed = mR;
			}
			
			AveSpeed = (LeftSpeed + RightSpeed) / 2.0f;
			DifSpeed = LeftSpeed - RightSpeed;
			
			/* 里程计：给导航用（米） */
			dL = LeftSpeed  * (PERIOD_SPEED_MS / 1000.0f) * WHEEL_CIRC * OdoScale;
			dR = RightSpeed * (PERIOD_SPEED_MS / 1000.0f) * WHEEL_CIRC * OdoScale;
			Navigation_Update(dL, dR);
			
			/* 速度 / 差速 反馈一阶低通（每 50ms 一次）
			 * 抑制编码器量化抖动，让速度环/转向环的输出更平；系数太小会带来相位滞后 */
			{
				static float AveF = 0.0f, DifF = 0.0f;
				AveF += SPEED_LPF_A * (AveSpeed - AveF);
				DifF += SPEED_LPF_A * (DifSpeed - DifF);
				AveSpeed = AveF;
				DifSpeed = DifF;
			}
			
			if (RunFlag)
			{
				/* 摇杆超时：蓝牙/上位机断开、收不到 joystick 包 → 认为松手，
				 * 速度/转向命令归零；随后走减速斜坡停稳，继续保持平衡。 */
				if (JoyActive && ((uint16_t)(TickMs - LastJoyTick) > JOY_TIMEOUT_MS))
				{
					JoyActive = 0;
					NavSpeedCmd = 0;
					NavTurnCmd = 0;
				}
				
				/* 松手减速斜坡：
				 *   - 摇杆/导航给了速度 → 直接用 NavSpeedCmd（加速不拖延）
				 *   - 命令变成 0（松手/到点/停车）→ 目标速度每 50ms 最多降 SPEED_DECEL_STEP，
				 *     刹车倾角不会一下反得很猛，少“反方向走一段” */
				if ((NavSpeedCmd > 0.01f) || (NavSpeedCmd < -0.01f))
				{
					SpeedCmdEff = NavSpeedCmd;
				}
				else
				{
					if (SpeedCmdEff >  SPEED_DECEL_STEP) { SpeedCmdEff -= SPEED_DECEL_STEP; }
					else if (SpeedCmdEff < -SPEED_DECEL_STEP) { SpeedCmdEff += SPEED_DECEL_STEP; }
					else { SpeedCmdEff = 0.0f; }
				}
				SpeedPID.Target = SpeedCmdEff;
				SpeedPID.Actual = AveSpeed;
				PID_Update(&SpeedPID);
				
				AnglePID.Target = SPEED_LOOP_DIR * SpeedPID.Out + AngleTrim;
				
				/* 已经停稳（没有速度命令、滤波后的速度已经很小）→ 目标角直接回 AngleTrim：
				 * 不再让速度环的刹车输出把目标角压在 -14 那一边，避免冲过头、
				 * 往反方向再走一段。若被推动了（速度超过阈值）→ 恢复速度环控制。 */
				if ((NavSpeedCmd > -0.01f) && (NavSpeedCmd < 0.01f) &&
				    (AveSpeed > -STOP_SPEED_TOL) && (AveSpeed < STOP_SPEED_TOL))
				{
					AnglePID.Target = AngleTrim;
				}
				
				TurnPID.Target = NAV_TURN_FEED * NavTurnCmd;
				TurnPID.Actual = DifSpeed;
				PID_Update(&TurnPID);
				DifPWM = (int16_t)(-TurnPID.Out);	/* 我们的电机/编码器方向和原版相反，这里取反 */
				
				/* 空闲时积分慢衰减：目标=0 且误差很小 → 把残留的积分偏置慢慢放掉。
				 * 不然静止时 SpOut / TuOut 会一直不为 0（车慢慢溜、慢慢转）。 */
				if ((NavSpeedCmd > -0.01f) && (NavSpeedCmd < 0.01f) &&
				    (NavTurnCmd  > -0.01f) && (NavTurnCmd  < 0.01f) &&
				    (SpeedPID.Error0 > -0.30f) && (SpeedPID.Error0 < 0.30f))
				{
					SpeedPID.ErrorInt *= 0.97f;
				}
				if ((NavTurnCmd  > -0.01f) && (NavTurnCmd  < 0.01f) &&
				    (NavSpeedCmd > -0.01f) && (NavSpeedCmd < 0.01f) &&
				    (TurnPID.Error0 > -0.30f) && (TurnPID.Error0 < 0.30f))
				{
					TurnPID.ErrorInt *= 0.97f;
				}
			}
		}
	}
}
