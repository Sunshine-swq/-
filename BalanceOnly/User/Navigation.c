#include "stm32f10x.h"                  // Device header
#include "Navigation.h"
#include "Attitude.h"
#include "Control.h"
#include <math.h>

/**
  * 定点导航：输入一个坐标，车自己开过去
  *
  * 【坐标系】
  *   原点 = 上电（或按 Z 清零）时的位置
  *   +X   = 那时的车头方向
  *   +Y   = 那时的左侧
  *   所以 "G 1.0 0.5" 表示：往前 1 米、再往左 0.5 米那个点。
  *
  * 【怎么知道自己在哪】
  *   编码器算出走了多远 ds，陀螺算出朝向 yaw（来自 Attitude.c），
  *   然后航位推算：
  *       X += ds * cos(yaw中点)
  *       Y += ds * sin(yaw中点)
  *   用"中点航向"是为了转弯时更准（原地转 180° 时误差最大）。
  *
  * 【怎么开过去】
  *   位置环 -> 速度给定（喂给 SpeedPID） + 航向给定（喂给 TurnPID）
  *   航向误差太大时先原地转，不前进，否则容易侧翻。
  *
  * 【单位】
  *   SpeedPID / TurnPID 用的是"转/秒"（输出轴），
  *   所以这里要把 m/s 除以轮子周长换成 rev/s。
  */

/* ---- 可调参数 ---- */
#define NAV_ARRIVE_TOL		0.035f		/* 到达判定半径（米） */
#define NAV_TIMEOUT_MS		30000u		/* 超时（毫秒） */
#define NAV_VMAX			0.30f		/* 巡航速度上限（m/s） */
#define NAV_VMIN			0.07f		/* 最小爬行速度（m/s），太小会被摩擦卡住 */
#define NAV_KP_POS			1.6f		/* 距离 -> 速度（(m/s)每米） */
#define NAV_DECEL			0.25f		/* 到点前的减速曲线（m/s²）：v ≤ sqrt(2*a*d) */
#define NAV_HOLD_TOL		0.10f		/* 到点后漂出这么远就重新追 */
#define NAV_TURN_ANGLE		50.0f		/* 航向误差大于它就先原地转（度） */
#define NAV_KP_HEAD			0.004f		/* 航向误差 -> 差速（转/秒每度） */
#define NAV_TURN_MAX		0.15f		/* 差速限幅（转/秒） */
/* 转向符号：正的 NavTurnCmd = 左轮快 = 车往右（顺时针）转。
 * 航向误差 herr = 目标方位 - 当前航向，正的 herr 说明目标在车头左边，
 * 要往左转就得给负的差速 → 所以默认 -1。
 * 如果发现车朝目标的反方向拐（左右轮接反/陀螺装反），把它改成 +1。 */
#define NAV_TURN_SIGN		(-1.0f)
#define NAV_ALIGN_TOL		3.0f		/* 转到指定朝向的到位容差（度） */

uint8_t NavState;

volatile uint8_t NavEvent;	/* 位掩码: 1=到点 2=最终到达 4=超时 */
volatile uint8_t NavEventIdx;
volatile uint8_t NavEventCnt;
float YawEnc;							/* 编码器推算的航向（度，逆时针为正） */

float PosX, PosY, OdoDist;
float NavTargetX, NavTargetY;
float NavDist, NavHeadingErr;
float NavSpeedCmd, NavTurnCmd;

static float YawLast;
static uint32_t NavTimeMs;
static uint8_t NavTimeInit;

/* ---- 多点巡航队列 ---- */
static float WayX[NAV_MAX_WPTS], WayY[NAV_MAX_WPTS];
static uint8_t WayCount, WayIdx;
static float  NavEndYaw;			/* 到点后要转到的朝向（度） */
static uint8_t NavEndYawEn;			/* 1 = 需要转朝向 */

static float Nav_Wrap180(float deg)
{
	while (deg > 180.0f)  { deg -= 360.0f; }
	while (deg < -180.0f) { deg += 360.0f; }
	return deg;
}

static float Nav_Clamp(float v, float lim)
{
	if (v >  lim) { return  lim; }
	if (v < -lim) { return -lim; }
	return v;
}

void Navigation_Init(void)
{
	NavState     = NAV_MANUAL;
	PosX = PosY  = 0;
	OdoDist      = 0;
	NavTargetX   = 0;
	NavTargetY   = 0;
	NavDist      = 0;
	NavHeadingErr= 0;
	NavSpeedCmd  = 0;
	NavTurnCmd   = 0;
	YawLast      = 0;
	YawEnc       = 0;
	NavTimeMs    = 0;
	NavTimeInit  = 0;
	WayCount     = 0;
	WayIdx       = 0;
	NavEndYaw    = 0;
	NavEndYawEn  = 0;
	NavEvent    = 0;
	NavEventIdx = 0;
	NavEventCnt = 0;
}

/**
  * @brief  把当前位置和航向清零（"以现在为原点"）
  */
void Navigation_Reset(void)
{
	PosX = 0;
	PosY = 0;
	OdoDist = 0;
	YawLast = 0;
	YawEnc  = 0;
	Attitude_ResetYaw();
	
	/* 无条件回到手动：以前只有非 GOTO/ALIGN 才清，倒地时如果正在导航，
	 * 重新按 K1 后 NavState 还是 GOTO，车会继续往旧目标走（“一直往一个方向走”） */
	NavState    = NAV_MANUAL;
	NavSpeedCmd = 0;
	NavTurnCmd  = 0;
	NavEvent    = 0;
}

/**
  * @brief  设置目标点并开始导航
  */
void Navigation_SetTarget(float x, float y)
{
	WayX[0]     = x;
	WayY[0]     = y;
	WayCount    = 1;
	WayIdx      = 0;
	NavEndYawEn = 0;
	
	NavTargetX  = x;
	NavTargetY  = y;
	NavState    = NAV_GOTO;
	NavTimeMs   = 0;
	NavTimeInit = 1;
	NavSpeedCmd = 0;
}

/**
  * @brief  设置巡航路径（单点也用它：count=1）
  * @param  xy    {x0,y0,x1,y1,...} 展平后的坐标
  * @param  count 点数（最多 NAV_MAX_WPTS）
  */
void Navigation_SetPath(const float *xy, uint8_t count)
{
	uint8_t i;
	
	if (count == 0)              { return; }
	if (count > NAV_MAX_WPTS)    { count = NAV_MAX_WPTS; }
	
	for (i = 0; i < count; i++)
	{
		WayX[i] = xy[i * 2];
		WayY[i] = xy[i * 2 + 1];
	}
	WayCount    = count;
	WayIdx      = 0;
	NavEndYawEn = 0;
	
	NavTargetX  = WayX[0];
	NavTargetY  = WayY[0];
	NavState    = NAV_GOTO;
	NavTimeMs   = 0;
	NavTimeInit = 1;
	NavSpeedCmd = 0;
}

/**
  * @brief  回原点：走到 (0,0)，再转回初始朝向（Yaw=0）
  */
void Navigation_ReturnHome(void)
{
	WayX[0]     = 0;
	WayY[0]     = 0;
	WayCount    = 1;
	WayIdx      = 0;
	NavEndYaw   = 0;
	NavEndYawEn = 1;
	
	NavTargetX  = 0;
	NavTargetY  = 0;
	NavState    = NAV_GOTO;
	NavTimeMs   = 0;
	NavTimeInit = 1;
	NavSpeedCmd = 0;
}

uint8_t Navigation_WpIndex(void) { return WayIdx; }
uint8_t Navigation_WpCount(void) { return WayCount; }

/**
  * @brief  取消导航，回到手动
  */
void Navigation_Stop(void)
{
	NavState    = NAV_MANUAL;
	NavSpeedCmd = 0;
	NavTurnCmd  = 0;
}

char *Navigation_StateName(void)
{
	switch (NavState)
	{
		case NAV_GOTO:    return "GOTO";
		case NAV_ARRIVED: return "ARRIVED";
		case NAV_TIMEOUT: return "TIMEOUT";
		case NAV_ALIGN:   return "ALIGN";
		default:          return "MANUAL";
	}
}

/**
  * @brief  里程计 + 位置环，速度环里每 50ms 调用一次
  * @param  dl_m 左轮这段时间走的距离（米）
  * @param  dr_m 右轮这段时间走的距离（米）
  */
void Navigation_Update(float dl_m, float dr_m)
{
	float ds;
	float dyaw;
	float mid;
	float dx, dy;
	float heading, herr;
	float v;
	
	/* ===== 0. 编码器航向（差速里程计）+ 和陀螺航向融合 =====
	 *   右轮多走 (dr-dl) 米 → 车逆时针转 (dr-dl)/轮距 (弧度)
	 *   陀螺航向短时准但会漂；编码器航向长期不漂、怕打滑。
	 *   用一个小比例把 Yaw 慢慢拉向 YawEnc（时间常数 ≈ 50ms/YAW_ENC_K）。 */
	YawEnc = Nav_Wrap180(YawEnc + (dr_m - dl_m) / WHEEL_BASE * 57.29578f);
	if (YAW_ENC_K > 0.0f)
	{
		Yaw = Nav_Wrap180(Yaw + YAW_ENC_K * Nav_Wrap180(YawEnc - Yaw));
	}
	
	/* ================= 1. 里程计 ================= */
	ds = 0.5f * (dl_m + dr_m);
	
	dyaw = Nav_Wrap180(Yaw - YawLast);
	mid  = YawLast + 0.5f * dyaw;		/* 中点航向，转弯时更准 */
	
	PosX += ds * cosf(mid * 3.1415926f / 180.0f);
	PosY += ds * sinf(mid * 3.1415926f / 180.0f);
	OdoDist += (ds >= 0) ? ds : -ds;
	YawLast = Yaw;
	
	if (NavState == NAV_ARRIVED)
	{
		/* 到点后如果被推走 / 漂走了，就重新追一次 */
		float hx = NavTargetX - PosX;
		float hy = NavTargetY - PosY;
		if ((hx * hx + hy * hy) > (NAV_HOLD_TOL * NAV_HOLD_TOL))
		{
			NavState    = NAV_GOTO;
			NavTimeMs   = 0;
			NavTimeInit = 1;
		}
		else
		{
			NavSpeedCmd = 0;
			NavTurnCmd  = 0;
			return;
		}
	}
	
	if ((NavState != NAV_GOTO) && (NavState != NAV_ALIGN))
	{
		return;							/* 手动模式不动目标 */
	}
	
	/* 超时计时 */
	if (NavTimeInit)
	{
		NavTimeMs += PERIOD_SPEED_MS;
		if (NavTimeMs > NAV_TIMEOUT_MS)
		{
			NavState    = NAV_TIMEOUT;
			NavSpeedCmd = 0;
			NavTurnCmd  = 0;
			NavEventIdx = WayIdx + 1;
			NavEventCnt = WayCount;
			NavEvent   |= 4;			/* 超时 */
			return;
		}
	}
	
	/* ================= 1.5 到点后转到指定朝向 ================= */
	if (NavState == NAV_ALIGN)
	{
		float herrA = Nav_Wrap180(NavEndYaw - Yaw);
		NavHeadingErr = herrA;
		NavDist = 0;
		
		if (fabsf(herrA) < NAV_ALIGN_TOL)
		{
			NavState    = NAV_ARRIVED;
			NavSpeedCmd = 0;
			NavTurnCmd  = 0;
			NavEventIdx = WayCount;
			NavEvent   |= 2;		/* 最终到达 */
			NavEventCnt = WayCount;
			return;
		}
		NavSpeedCmd = 0;
		NavTurnCmd  = NAV_TURN_SIGN * Nav_Clamp(NAV_KP_HEAD * herrA, NAV_TURN_MAX);
		return;
	}
	
	/* ================= 2. 算距离和航向误差 ================= */
	NavTargetX = WayX[WayIdx];
	NavTargetY = WayY[WayIdx];
	dx = NavTargetX - PosX;
	dy = NavTargetY - PosY;
	NavDist = sqrtf(dx * dx + dy * dy);
	
	if (NavDist > 0.001f)
	{
		heading = atan2f(dy, dx) / 3.1415926f * 180.0f;
	}
	else
	{
		heading = Yaw;
	}
	
	herr = Nav_Wrap180(heading - Yaw);
	NavHeadingErr = herr;
	
	/* ================= 3. 到达判定 ================= */
	if (NavDist <= NAV_ARRIVE_TOL)
	{
		if (WayIdx + 1 < WayCount)		/* 还有下一个点：接着走 */
		{
			NavEventIdx = WayIdx + 1;
			NavEventCnt = WayCount;
			NavEvent   |= 1;			/* 到点（中间点） */
			WayIdx++;
			NavTargetX = WayX[WayIdx];
			NavTargetY = WayY[WayIdx];
			NavTimeMs  = 0;
			NavSpeedCmd = 0;
			return;
		}
		if (NavEndYawEn)				/* 最后一个点，转回指定朝向 */
		{
			NavState    = NAV_ALIGN;
			NavTimeMs   = 0;
			NavSpeedCmd = 0;
			NavTurnCmd  = 0;
			return;
		}
		NavState    = NAV_ARRIVED;
		NavSpeedCmd = 0;
		NavTurnCmd  = 0;
		NavEventIdx = WayIdx + 1;
		NavEventCnt = WayCount;
		NavEvent   |= 1;			/* 最后一个点也发 [wp,i,n] */
		NavEvent   |= 2;			/* 同时是最终到达 */
		return;
	}
	
	/* ================= 4. 位置环 -> 速度给定 ================= */
	if (fabsf(herr) > NAV_TURN_ANGLE)
	{
		v = 0;							/* 先原地转，别边冲边拐 */
	}
	else
	{
		v = NAV_KP_POS * NavDist;
		if (v > NAV_VMAX) { v = NAV_VMAX; }
		
		/* 减速曲线：越接近目标越慢，减少冲过头 */
		{
			float vlim = sqrtf(2.0f * NAV_DECEL * NavDist);
			if (vlim < 0.03f) { vlim = 0.03f; }
			if (v > vlim) { v = vlim; }
		}
		
		v *= cosf(herr * 3.1415926f / 180.0f);		/* 斜着走少给点速度 */
		
		if ((v < NAV_VMIN) && (NavDist > 0.15f))
		{
			v = NAV_VMIN;				/* 距离还远，抬到爬行速度，别被摩擦卡住 */
		}
	}
	
	NavSpeedCmd = v / WHEEL_CIRC;		/* m/s -> 转/秒 */
	
	/* ================= 5. 航向 -> 差速给定 ================= */
	NavTurnCmd = NAV_TURN_SIGN * Nav_Clamp(NAV_KP_HEAD * herr, NAV_TURN_MAX);
}
