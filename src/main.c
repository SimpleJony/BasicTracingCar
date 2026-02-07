#include "stm32f10x.h"
#include "Hardware/Motor/Motor.h"
#include "Hardware/TraceSensor/TraceSensor.h"
#include "Software/PID/PID.h"
#include "Software/PWM/PWM.h"
#include "Software/Delay/Delay.h"

#define KEY GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_10)
int isStart = 0;

int main(void)
{
    Delay_Init();
    Motor_Init();
    TraceSensor_Init();
    
    while (1){
        if (!isStart){
            if (KEY == 0){
                Delay_ms(20);
                while (KEY == 0);
                Delay_ms(20);
                isStart = 1;
            }
        } 
        else PID_ControlLoop();

        Delay_ms(10);
    }
}