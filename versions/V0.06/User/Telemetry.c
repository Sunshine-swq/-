#include "stm32f10x.h"                  // Device header
#include "Serial.h"
#include "Attitude.h"
#include "Control.h"
#include "Telemetry.h"

/**
  * 上位机通信（蓝牙 / USB-TTL，USART3，PB10/PB11，9600）
  *
  * 只往上报波形，用的是 VOFA+ 的 FireWater 协议，每 100ms 一帧：
  *     plot:Angle,AngleAcc,AngleGro,AnglePID.Out\r\n
  *   FireWater 要求每帧以换行结尾；在 VOFA+ 里选 FireWater 协议，
  *   加 4 条曲线就是 Angle / AngleAcc / AngleGro / 角度环输出。
  */
#define TELEM_PERIOD_MS		100

static uint16_t TelemetryTime;

void Telemetry_Init(void)
{
	TelemetryTime = 0;
	BlueSerial_Printf("\r\nBalanceOnly ready\r\n");
	BlueSerial_Printf("K1: run/stop   K1 long: recal next start   K4: stop\r\n");
}

void Telemetry_Update(void)
{
	if ((uint16_t)(TickMs - TelemetryTime) < TELEM_PERIOD_MS)
	{
		return;
	}
	TelemetryTime = TickMs;
	
	BlueSerial_Printf("plot:%.2f,%.2f,%.2f,%.2f\r\n",
	                  Angle, AngleAcc, AngleGro, AnglePID.Out);
}
