#ifndef __DELAY_H
#define __DELAY_H

#include "stm32f10x.h" // 请根据您的具体STM32型号修改此头文件

void Delay_Init();
void Delay_us(uint32_t nus);
void Delay_ms(uint32_t nms);

#endif