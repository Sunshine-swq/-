#ifndef __KEY_H
#define __KEY_H

void Key_Init(void);
uint8_t Key_GetNum(void);		/* 0=无  1~4=短按  11~14=长按（键号+10） */
void Key_Tick(void);

#endif
