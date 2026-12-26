#include "stm32f10x.h"                  // Device header
#include "OLED.h"
#include "Display.h"
#include "Attitude.h"
#include "Control.h"

/**
  * OLED 显示：2 页（K2 长按翻页）
  *   第1页：姿态 + 速度
  *   第2页：角度/速度的 PID 参数
  *
  * OLED 用 PB8/PB9 独立 I2C，和 MPU6050 的 PB12/PB13 互不相干；
  * 主循环刷屏（阻塞几毫秒）不影响定时器中断里的控制。
  */
static uint8_t Page;

void Display_Init(void)
{
	Page = 1;
	OLED_Clear();
	OLED_Update();
}

void Display_NextPage(void)
{
	Page++;
	if (Page > 2) { Page = 1; }
}

void Display_Update(void)
{
	OLED_Clear();
	
	if (Page == 1)
	{
		OLED_Printf(0, 0,  OLED_6X8, "1 ATT   %s", RunFlag ? "RUN " : "STOP");
		OLED_Printf(0, 8,  OLED_6X8, "Ang %6.2f", Angle);
		OLED_Printf(0, 16, OLED_6X8, "Tgt %6.2f", AnglePID.Target);
		OLED_Printf(0, 24, OLED_6X8, "Acc %6.2f", AngleAcc);
		OLED_Printf(0, 32, OLED_6X8, "Gro %6.2f", AngleGro);
		OLED_Printf(0, 40, OLED_6X8, "Spd%5.2f Set%5.2f", AveSpeed * WHEEL_CIRC, SpeedSet);
		OLED_Printf(0, 48, OLED_6X8, "Out %6.2f", AnglePID.Out);
		OLED_Printf(0, 56, OLED_6X8, "PWM%4d%4d", (int)LeftPWM, (int)RightPWM);
	}
	else
	{
		OLED_Printf(0, 0,  OLED_6X8, "2 PID");
		OLED_Printf(0, 8,  OLED_6X8, "AP%4.2f AI%4.2f", AnglePID.Kp, AnglePID.Ki);
		OLED_Printf(0, 16, OLED_6X8, "AD%4.2f T%5.1f", AnglePID.Kd, AnglePID.Target);
		OLED_Printf(0, 24, OLED_6X8, "SP%4.2f SI%4.2f", SpeedPID.Kp, SpeedPID.Ki);
		OLED_Printf(0, 32, OLED_6X8, "SD%4.2f T%5.2f", SpeedPID.Kd, SpeedPID.Target);
		OLED_Printf(0, 40, OLED_6X8, "TP%4.2f TI%4.2f", TurnPID.Kp, TurnPID.Ki);
		OLED_Printf(0, 48, OLED_6X8, "TD%4.2f T%5.2f", TurnPID.Kd, TurnPID.Target);
		OLED_Printf(0, 56, OLED_6X8, "Dif%5.2f O%5.1f", DifSpeed, TurnPID.Out);
	}
	
	OLED_Update();
}
