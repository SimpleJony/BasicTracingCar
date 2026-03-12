#include "stm32f10x.h"

void PWM_Init(){
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE); //Enable TIM2 Clock
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    TIM_InternalClockConfig(TIM2); 

    //Configure GPIO
    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_2;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStruct);

    //Initialize TimeBase
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStruct;
    TIM_TimeBaseStruct.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStruct.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStruct.TIM_Period = 7200-1; //ARR 相当于周期
    TIM_TimeBaseStruct.TIM_Prescaler = 1-1; //PSC
    TIM_TimeBaseStruct.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2,&TIM_TimeBaseStruct);

    // Initialize OC
    TIM_OCInitTypeDef TIM_InitStruct;
    TIM_OCStructInit(&TIM_InitStruct);
    TIM_InitStruct.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_InitStruct.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_InitStruct.TIM_OutputState = TIM_OutputState_Enable;
    TIM_InitStruct.TIM_Pulse = 0; //CRR 占空比=CCR/(ARR+1)
    TIM_OC2Init(TIM2, &TIM_InitStruct);
    TIM_OC3Init(TIM2, &TIM_InitStruct);

    TIM_Cmd(TIM2, ENABLE); //Enable Timer;
}

void PWM_SetCompare2(uint16_t Compare){
    if (Compare > 6500) Compare = 6500;
    TIM_SetCompare2(TIM2, Compare);
}

void PWM_SetCompare3(uint16_t Compare){
    if (Compare > 6500) Compare = 6500;
    TIM_SetCompare3(TIM2, Compare);
}