#include "stm32f10x.h"
#include "Software/PWM/PWM.h"

int myabs(int num){
    return num>0?num:-num;
}

// Motor Left ----> OC2 Motor Right ----> OC3
void Motor_Init(){
    //Configure GPIO
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitTypeDef GPIO_InitStruct;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStruct);

    PWM_Init();
}

void Motor1_SetSpeed(int Speed1){
    if (Speed1 > 7200) Speed1 = 7200;
    if (Speed1 < -7200) Speed1 = -7200;

    // 允许电机反转
    if (Speed1 > 0){
        GPIO_SetBits(GPIOA, GPIO_Pin_4);
        GPIO_ResetBits(GPIOA, GPIO_Pin_5);
    } else if (Speed1 < 0){
        GPIO_ResetBits(GPIOA, GPIO_Pin_4);
        GPIO_SetBits(GPIOA, GPIO_Pin_5);
    } else {
        GPIO_ResetBits(GPIOA, GPIO_Pin_4 | GPIO_Pin_5);
    }

    PWM_SetCompare2(myabs(Speed1));
}

void Motor2_SetSpeed(int Speed2){
    if (Speed2 > 7200) Speed2 = 7200;
    if (Speed2 < -7200) Speed2 = -7200;

    // 允许电机反转
    if (Speed2 > 0){
        GPIO_SetBits(GPIOA, GPIO_Pin_6);
        GPIO_ResetBits(GPIOA, GPIO_Pin_7);
    } else if (Speed2 < 0){
        GPIO_ResetBits(GPIOA, GPIO_Pin_6);
        GPIO_SetBits(GPIOA, GPIO_Pin_7);
    } else {
        GPIO_ResetBits(GPIOA, GPIO_Pin_6 | GPIO_Pin_7);
    }

    PWM_SetCompare3(myabs(Speed2));
}