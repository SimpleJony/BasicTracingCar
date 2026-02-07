#ifndef __TRACESENSOR_H__
#define __TRACESENSOR_H__

#include "stm32f10x.h"
#include "Software/Delay/Delay.h"

void TraceSensor_Init();
uint8_t TraceSensor_Read();

#endif
