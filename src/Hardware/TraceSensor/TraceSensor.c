#include "TraceSensor.h"

void TraceSensor_Init(){
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_8; // CLK on A8
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA,&GPIO_InitStruct);

    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_9; // DAT on A9
    GPIO_Init(GPIOA,&GPIO_InitStruct);

    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_10; // Button on B10
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB,&GPIO_InitStruct);
}

// 串行模式下获取传感器数据的函数
uint8_t TraceSensor_Read()
{
    uint8_t data = 0;
    for (int i=0;i<8;i++){
        GPIO_ResetBits(GPIOA, GPIO_Pin_8);
        Delay_us(5);
        if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_9) == Bit_SET) data |= (1 << i);
        GPIO_SetBits(GPIOA, GPIO_Pin_8); 
        Delay_us(5);
    }

    return data;
}