#ifndef __PID_H
#define __PID_H

typedef struct {
	float Target;
	float Actual;
	float Actual1;
	float Out;
	
	float Kp;
	float Ki;
	float Kd;
	
	float Error0;
	float Error1;
	float ErrorInt;
	
	float ErrorIntMax;
	float ErrorIntMin;
	
	float ErrorIntSep;		/* 积分分离阈值：|Error0|>它时不积分；0=不启用 */
	
	float OutMax;
	float OutMin;
	
	float OutOffset;
} PID_t;

void PID_Init(PID_t *p);
void PID_Reset(PID_t *p);
void PID_Update(PID_t *p);

#endif
