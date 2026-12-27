#include "stm32f10x.h"                  // Device header
#include <string.h>
#include <stdlib.h>
#include "Serial.h"
#include "Attitude.h"
#include "Control.h"
#include "Navigation.h"
#include "Telemetry.h"

/**
  * 上位机通信（蓝牙 / USB-TTL，USART3，PB10/PB11，9600）
  *
  * 【发出去】每 100ms 一帧波形，格式可切换：
  *     1 = VOFA+ FireWater ： plot:Angle,AngleAcc,AngleGro,AngleOut\r\n
  *     0 = 方括号： [plot,Angle,AngleAcc,AngleGro,AngleOut]\r\n
  *
  * 【收进来】用串口助手发命令（方括号包起来，不需要换行）：
  *     [AP,5.0]        改角度环 Kp
  *     [AI,0.1]        改角度环 Ki
  *     [AD,5.0]        改角度环 Kd
  *     [P]             打印当前 Kp/Ki/Kd
  *     [F,1] / [F,0]   切换输出格式；[F] 查询
  *     [A]             启动（停止只能用 K1 / K4，[D] 已关闭）
  */
#define TELEM_USE_FIREWATER	0		/* 0=方括号 [plot,...]；1=VOFA+ FireWater */
uint8_t TelemFireWater = TELEM_USE_FIREWATER;

#define TELEM_PERIOD_MS		100

static uint16_t TelemetryTime;
static uint16_t TelemetryTime2;		/* 状态帧 500ms */
uint8_t TelemEnable = 0;			/* 0=默认不发 [st] 状态帧（plot 照发）；[N,1] 可打开 */
volatile uint8_t KeySimEvent = 0;	/* 串口模拟出的按键事件（给主循环） */
static uint8_t  KeySimNum = 0;		/* 当前被按下的键号 */
static uint16_t KeySimTick = 0;		/* down 的时刻 */

void Telemetry_Init(void)
{
	TelemetryTime = 0;
	TelemetryTime2 = 0;
	BlueSerial_Printf("\r\nBalanceCar+Speed ready\r\n");
	BlueSerial_Printf("[boot,por=%d,pin=%d,sw=%d,wdt=%d]\r\n",
	                  RCC_GetFlagStatus(RCC_FLAG_PORRST) != RESET,
	                  RCC_GetFlagStatus(RCC_FLAG_PINRST) != RESET,
	                  RCC_GetFlagStatus(RCC_FLAG_SFTRST) != RESET,
	                  RCC_GetFlagStatus(RCC_FLAG_WWDGRST) != RESET);
	RCC_ClearFlag();
	BlueSerial_Printf("cmd: [slider,AngleKp,5] [slider,SpeedKp,2.0] [S,0.3] [P]\r\n");
	BlueSerial_Printf("key: K1 run/stop  K2/K3 speed  K2long page  K4 stop\r\n");
}

/**
  * @brief  解析一条命令（内容不含方括号）
  */
static void Telemetry_Parse(char *p)
{
	char  *tok;
	char   name[12];
	uint8_t n;
	float  v = 0.0f;
	
	/* ---- 名字：到 ':' 或 ',' 或空格为止，统一转大写 ---- */
	while (*p == ' ') { p++; }
	n = 0;
	while ((*p != '\0') && (*p != ':') && (*p != ',') && (*p != ' ') && (n < sizeof(name) - 1))
	{
		char c = *p++;
		if (c >= 'a' && c <= 'z') { c = (char)(c - 'a' + 'A'); }
		name[n++] = c;
	}
	name[n] = '\0';
	
	if ((*p == ':') || (*p == ',')) { p++; }	/* 跳过分隔符 */
	
	tok = strtok(p, ",");
	if (tok != NULL)
	{
		/* ---- 按键模拟：key,1,down / key,1,up（也支持方括号 [key,1,down]） ----
		 *   串口/蓝牙发 down/up，主循环按“按下时长”生成短按/长按事件
		 *   （1~4 / 11~14），与物理按键走同一套 KeyNum 处理。 */
		if (strcmp(name, "KEY") == 0)
		{
			char *sAct = strtok(NULL, ",");
			while ((sAct != NULL) && (*sAct == ' ')) { sAct++; }
			
			if (sAct != NULL)
			{
				uint8_t k = (uint8_t)atoi(tok);
				BlueSerial_Printf("[ok,key,%d,%s]\r\n", (int)k, sAct);
				if ((k >= 1) && (k <= 4))
				{
					if ((sAct[0] == 'd') || (sAct[0] == 'D'))
					{
						KeySimNum  = k;
						KeySimTick = TickMs;
					}
					else if ((sAct[0] == 'u') || (sAct[0] == 'U'))
					{
						if (KeySimNum == k)
						{
							uint16_t dur = (uint16_t)(TickMs - KeySimTick);
							KeySimEvent = (dur >= 1000u) ? (uint8_t)(10 + k) : k;
							KeySimNum = 0;
						}
					}
				}
			}
			return;
		}
		
		/* ---- 摇杆：[joystick,LH,LV,RH,RV]（也可以发裸文本行） ----
		 *   LV → 速度（转/秒）：SpeedPID.Target = LV / 25.0
		 *   RH → 转向（差速）：TurnPID.Target  = RH / 25.0
		 *   LH / RV 不用 */
		if (strcmp(name, "JOYSTICK") == 0)
		{
			char *sLV = strtok(NULL, ",");
			char *sRH = strtok(NULL, ",");
			char *sRV = strtok(NULL, ",");
			(void)sRV;
			
			if ((sLV != NULL) && (sRH != NULL))
			{
				int lv = atoi(sLV);
				int rh = atoi(sRH);
				
				Navigation_Stop();						/* 摇杆 = 手动，退出航点导航 */
				NavSpeedCmd = lv / 25.0f;
				NavTurnCmd  = rh / 40.0f;	/* 摇杆转向再减半：RH±100 → ±1 转/秒差速 */
				SpeedSet = NavSpeedCmd * WHEEL_CIRC;
				
				/* 收到摇杆就回显（只在值变化时打，避免刷屏） */
				{
					static int lastLv = -999, lastRh = -999;
					if ((lv != lastLv) || (rh != lastRh))
					{
						lastLv = lv;
						lastRh = rh;
						BlueSerial_Printf("[joy,LV=%d,RH=%d]\r\n", lv, rh);
					}
				}
			}
			return;
		}
		
		/* 滑条：[slider,AP,5] → 第二个字段是参数名，第三个是值 */
		if (strcmp(name, "SLIDER") == 0)
		{
			char sub[12];
			uint8_t m = 0;
			while ((*tok != '\0') && (m < sizeof(sub) - 1))
			{
				char c = *tok++;
				if (c >= 'a' && c <= 'z') { c = (char)(c - 'a' + 'A'); }
				if (c != ' ') { sub[m++] = c; }
			}
			sub[m] = '\0';
			n = 0;
			while ((sub[n] != '\0') && (n < sizeof(name) - 1)) { name[n] = sub[n]; n++; }
			name[n] = '\0';
			
			tok = strtok(NULL, ",");
			v = (tok != NULL) ? atof(tok) : 0.0f;
		}
		else
		{
			v = atof(tok);
		}
	}
	
	/* ---- 角度环调参 ----
	 *   原版：[slider,AngleKp,5] / [slider,AngleKi,0.1] / [slider,AngleKd,5]
	 *   也兼容短名：[AP,5] / [slider,AP,5] / [AI,..] / [AD,..] / [AK,..] */
	if ((strcmp(name, "AP") == 0) || (strcmp(name, "ANGLEKP") == 0))
	{ AnglePID.Kp = v; BlueSerial_Printf("[ok,kp,%.2f]\r\n", v); return; }
	if ((strcmp(name, "AI") == 0) || (strcmp(name, "ANGLEKI") == 0))
	{ AnglePID.Ki = v; BlueSerial_Printf("[ok,ki,%.2f]\r\n", v); return; }
	if ((strcmp(name, "AD") == 0) || (strcmp(name, "AK") == 0) || (strcmp(name, "ANGLEKD") == 0))
	{ AnglePID.Kd = v; BlueSerial_Printf("[ok,kd,%.2f]\r\n", v); return; }
	
	/* ---- 速度环调参：SpeedKp / SpeedKi / SpeedKd ---- */
	if ((strcmp(name, "SP") == 0) || (strcmp(name, "SPEEDKP") == 0))
	{ SpeedPID.Kp = v; BlueSerial_Printf("[ok,skp,%.2f]\r\n", v); return; }
	if ((strcmp(name, "SI") == 0) || (strcmp(name, "SPEEDKI") == 0))
	{ SpeedPID.Ki = v; BlueSerial_Printf("[ok,ski,%.2f]\r\n", v); return; }
	if ((strcmp(name, "SD") == 0) || (strcmp(name, "SPEEDKD") == 0))
	{ SpeedPID.Kd = v; BlueSerial_Printf("[ok,skd,%.2f]\r\n", v); return; }
	
	/* ---- 转向环调参：TurnKp / TurnKi / TurnKd ---- */
	if ((strcmp(name, "TP") == 0) || (strcmp(name, "TURNKP") == 0))
	{ TurnPID.Kp = v; BlueSerial_Printf("[ok,tkp,%.2f]\r\n", v); return; }
	if ((strcmp(name, "TI") == 0) || (strcmp(name, "TURNKI") == 0))
	{ TurnPID.Ki = v; BlueSerial_Printf("[ok,tki,%.2f]\r\n", v); return; }
	if ((strcmp(name, "TD") == 0) || (strcmp(name, "TURNKD") == 0))
	{ TurnPID.Kd = v; BlueSerial_Printf("[ok,tkd,%.2f]\r\n", v); return; }
	
	/* ---- 角度环死区补偿：Offset ---- */
	if (strcmp(name, "OFFSET") == 0)
	{ AnglePID.OutOffset = v; BlueSerial_Printf("[ok,offset,%.2f]\r\n", v); return; }
	
	/* ---- 转向给定（左右速度差，转/秒）：[T,0.3] ---- */
	if (strcmp(name, "T") == 0)
	{
		Navigation_Stop();
		NavTurnCmd = v;
		BlueSerial_Printf("[ok,turn,%.2f]\r\n", v);
		return;
	}
	
	/* ---- 航点导航： [G,x,y] 单点，或 [G,x1,y1,x2,y2,...] 多点 ---- */
	if (strcmp(name, "G") == 0)
	{
		float xy[NAV_MAX_WPTS * 2];
		uint8_t n = 0;
		char *tk;
		
		xy[n++] = v;
		while (n < (NAV_MAX_WPTS * 2))
		{
			tk = strtok(NULL, ",");
			if (tk == NULL) { break; }
			xy[n++] = atof(tk);
		}
		if (n >= 2)
		{
			/* 每发一个点，就把"现在这个静止位置"当作原点、车头方向当作 +X */
			Navigation_Reset();
			Navigation_SetPath(xy, (uint8_t)(n / 2));
			BlueSerial_Printf("[ok,goto,%d]\r\n", (int)(n / 2));
		}
		else
		{
			BlueSerial_Printf("[err,goto args]\r\n");
		}
		return;
	}
	
	/* ---- 回原点（到点后转回初始朝向） ---- */
	if ((strcmp(name, "RETURN") == 0) || (strcmp(name, "RET") == 0))
	{
		Navigation_ReturnHome();
		return;
	}
	
	/* ---- 位置/航向清零 ---- */
	if (strcmp(name, "Z") == 0)
	{
		Navigation_Reset();
		return;
	}
	
	/* ---- 里程计比例校准：[K,1.05] ---- */
	if (strcmp(name, "K") == 0)
	{
		if ((v > 0.5f) && (v < 2.0f)) { OdoScale = v; }
		BlueSerial_Printf("[ok,odoscale=%.3f]\r\n", OdoScale);
		return;
	}
	
	/* ---- 速度设定（m/s）：[S,0.3] ---- */
	if (strcmp(name, "S") == 0)
	{
		App_SetSpeed(v);
		BlueSerial_Printf("[ok,spd,%.2f]\r\n", SpeedSet);
		return;
	}
	
	/* ---- 调试快照 [Q]：一次打印角度/目标/PWM/速度/三个环输出 ---- */
	if (strcmp(name, "Q") == 0)
	{
		BlueSerial_Printf("[q1,Ang=%.2f,Acc=%.2f,Gro=%.2f,Trim=%.2f,Tgt=%.2f,AngOut=%.1f,AngInt=%.0f,GyroY=%.2f]\r\n",
		                  Angle, AngleAcc, AngleGro, AngleTrim, AnglePID.Target,
		                  AnglePID.Out, AnglePID.ErrorInt, GyroY);
		BlueSerial_Printf("[q2,PWM=%d/%d,AvePWM=%d,DifPWM=%d,LSp=%.2f,RSp=%.2f,AveSp=%.2f,DifSp=%.2f]\r\n",
		                  LeftPWM, RightPWM, AvePWM, DifPWM,
		                  LeftSpeed, RightSpeed, AveSpeed, DifSpeed);
		BlueSerial_Printf("[q3,SpT=%.2f,SpOut=%.2f,TuT=%.2f,TuOut=%.1f,Run=%d,Pos=%.2f/%.2f,Odo=%.2f]\r\n",
		                  SpeedPID.Target, SpeedPID.Out, TurnPID.Target, TurnPID.Out, RunFlag,
		                  PosX, PosY, OdoDist);
		return;
	}
	
	/* ---- 调试：打印编码器速度/角度/零点： [E] ---- */
	if (strcmp(name, "E") == 0)
	{
		BlueSerial_Printf("[enc,L=%.2f,R=%.2f,Ave=%.2f,Dif=%.2f,Ang=%.1f,Trim=%.1f,SpO=%.2f,SpT=%.2f,ApT=%.1f,TuO=%.1f]\r\n",
		                  LeftSpeed, RightSpeed, AveSpeed, DifSpeed,
		                  Angle, AngleTrim,
		                  SpeedPID.Out, SpeedPID.Target, AnglePID.Target, TurnPID.Out);
		return;
	}
	
	if (strcmp(name, "P") == 0)
	{
		BlueSerial_Printf("[pid,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f]\r\n",
		                  AnglePID.Kp, AnglePID.Ki, AnglePID.Kd,
		                  SpeedPID.Kp, SpeedPID.Ki, SpeedPID.Kd,
		                  TurnPID.Kp, TurnPID.Ki, TurnPID.Kd);
		return;
	}
	
	/* ---- 输出格式 ---- */
	if (strcmp(name, "F") == 0)
	{
		if (tok != NULL)
		{
			TelemFireWater = (v != 0.0f) ? 1 : 0;
			BlueSerial_Printf("[ok,format=%s]\r\n", TelemFireWater ? "firewater" : "jiangxie");
		}
		else
		{
			BlueSerial_Printf("[format,%s]\r\n", TelemFireWater ? "firewater" : "jiangxie");
		}
		return;
	}
	
	/* ---- 自动遥测开关：[N,0] 关 / [N,1] 开 ---- */
	if (strcmp(name, "N") == 0)
	{
		TelemEnable = (v != 0.0f) ? 1 : 0;
		BlueSerial_Printf("[ok,telemetry=%d]\r\n", TelemEnable);
		return;
	}
	
	/* ---- 启停 ---- */
	if (strcmp(name, "A") == 0)
	{
		if (RunFlag) { BlueSerial_Printf("[err,already running]\r\n"); return; }
		App_Arm();
		return;
	}
	/* [D] 停止【已按要求关闭】：停止只能按 K1 / K4 */
	/* if (strcmp(name, "D") == 0) { App_Disarm(); return; } */
}

/** 导航事件提示：到点 [wp,i,n] / [arrived] / 超时 */
void Telemetry_Event(void)
{
	uint8_t ev = NavEvent;
	
	if (ev == 0) { return; }
	NavEvent &= (uint8_t)(~ev);
	
	if (ev & 1) { BlueSerial_Printf("[wp,%d,%d]\r\n", (int)NavEventIdx, (int)NavEventCnt); }
	if (ev & 2)
	{
		BlueSerial_Printf("[arrived]\r\n");
		BlueSerial_Printf("get the point\r\n");
	}
	if (ev & 4) { BlueSerial_Printf("[err,nav timeout]\r\n"); }
}

/**
  * @brief  收到一包就解析一包，主循环里调用
  */
void Telemetry_Poll(void)
{
	BlueSerial_IdlePoll();
	
	if (BlueSerial_RxFlag == 1)
	{
		Telemetry_Parse(BlueSerial_RxPacket);
		BlueSerial_RxFlag = 0;
	}
}

void Telemetry_Update(void)
{
	/* 只在 RunFlag=1 时才向上位机发 plot（TelemEnable 只管 [st] 状态帧） */
	if (RunFlag == 0)
	{
		return;
	}
	
	if ((uint16_t)(TickMs - TelemetryTime) < TELEM_PERIOD_MS)
	{
		return;
	}
	TelemetryTime = TickMs;
	
	/* 每 100ms 给上位机发一帧：Angle, 目标角 AnglePID.Target
	 * （默认方括号格式；[F,1] 切 FireWater） */
	if (TelemFireWater)
	{
		BlueSerial_Printf("plot:%.2f,%.2f\r\n", Angle, AnglePID.Target);
	}
	else
	{
		BlueSerial_Printf("[plot,%.2f,%.2f]\r\n", Angle, AnglePID.Target);
	}
	
	/* 每 500ms 的状态快照：只有 TelemEnable=1 才发（默认关） */
	if ((TelemEnable != 0) && ((uint16_t)(TickMs - TelemetryTime2) >= 500))
	{
		TelemetryTime2 = TickMs;
		BlueSerial_Printf("[st,Ang=%.2f,Trim=%.2f,Tgt=%.2f,AO=%.1f,PWM=%d/%d,LSp=%.2f,RSp=%.2f,SpT=%.2f,SpO=%.2f,TuO=%.1f,Run=%d]\r\n",
		                  Angle, AngleTrim, AnglePID.Target, AnglePID.Out,
		                  LeftPWM, RightPWM, LeftSpeed, RightSpeed,
		                  SpeedPID.Target, SpeedPID.Out, TurnPID.Out, RunFlag);
	}
}
