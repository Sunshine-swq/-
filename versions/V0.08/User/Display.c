#include "stm32f10x.h"                  // Device header
#include "OLED.h"
#include "Display.h"
#include "Attitude.h"
#include "Control.h"

/**
  * OLED 显示：只有一页（只做直立平衡，没有导航页）
  *
  * ★关于"刷屏会不会影响控制"：
  *   OLED 用的是 PB8/PB9 这一条独立的 I2C，MPU6050 用的是 PB12/PB13 那一条，
  *   两条总线互不相干。主循环里刷屏（阻塞几毫秒）时，定时器中断照常能读陀螺，
  *   控制周期不会被拖慢。
  */
void Display_Init(void)
{
	OLED_Clear();
	OLED_Update();
}

void Display_Update(void)
{
	OLED_Clear();
	OLED_Printf(0, 0,  OLED_6X8, "1 ATT   %s", RunFlag ? "RUN " : "STOP");
	OLED_Printf(0, 8,  OLED_6X8, "Ang %6.2f", Angle);
	OLED_Printf(0, 16, OLED_6X8, "Acc %6.2f", AngleAcc);
	OLED_Printf(0, 24, OLED_6X8, "Gro %6.2f", AngleGro);
	OLED_Printf(0, 32, OLED_6X8, "Out %6.2f", AnglePID.Out);
	OLED_Printf(0, 40, OLED_6X8, "PWM%4d%4d", (int)LeftPWM, (int)RightPWM);
	OLED_Printf(0, 48, OLED_6X8, "Kp%4.2f Ki%4.2f", AnglePID.Kp, AnglePID.Ki);
	OLED_Printf(0, 56, OLED_6X8, "Kd%4.2f T%5.1f", AnglePID.Kd, AnglePID.Target);
	OLED_Update();
}
