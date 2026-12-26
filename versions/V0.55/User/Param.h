#ifndef __PARAM_H
#define __PARAM_H

#include "stm32f10x.h"

void    Param_Init(void);		/* 上电调用：Flash 里有存好的参数就加载 */
uint8_t Param_Save(void);		/* 把三个环的参数写进 Flash，1=成功 */

#endif
