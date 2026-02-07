#ifndef __PID_H__
#define __PID_H__

#include <stdlib.h>
#include "stm32f10x.h"
#include "Hardware/TraceSensor/TraceSensor.h"
#include "Hardware/Motor/Motor.h"
#include "Software/Delay/Delay.h"

// 道路特征
#define ROAD_NONE      0
#define ROAD_NORMAL    1
#define ROAD_STRAIGHT  2
#define ROAD_TURNLEFT  3
#define ROAD_TURNRIGHT 4
#define ROAD_START     5
#define ROAD_LIU       6

float PID_GetError(uint8_t sensorData);
int PID_GetFeat(uint8_t sensorData);
void PID_ControlLoop(void);

#endif
