#include "PID.h"

int baseSpeed = 6000; // 基础速度

// pid参数
float Kp = 900.0f;
//float Ki = 0.03f;
float Kd = 5250.0f;
//float integral = 0.0f;
float K_Speed = 500.0f;
float lastError = 0.0f;

#define WEIGHT_SWITCH_TICK 1250 // 切换权重的时间

// 权重1
static const int weightPhase1[8] = {-20, -4, -2, -1, 1, 2, 4, 6};
// 权重2
static const int weightPhase2[8] = {-6, -4, -2, -1, 1, 2, 4, 15};

static uint32_t runTick = 0;

static const int* PID_GetWeightByTime(){
    if (runTick >= WEIGHT_SWITCH_TICK) {
        return weightPhase2;
    }
    return weightPhase1;
}

int currentState = ROAD_NORMAL; // 记录当前状态
int stateTimer = 0; // 10ms for a period

// 获取误差信息
float PID_GetError(uint8_t sensorData){
    int sum = 0;
    int activeSensor = 0;
    const int* weight = PID_GetWeightByTime();

    for (int i=0;i<8;i++){
        if (~sensorData & (1 << i)) { // 黑线是0 取反
            sum += weight[i];
            activeSensor++;
        }
    }
    if (activeSensor == 0) {
        return lastError;
    }
    return (float)sum / activeSensor;
}

int forkCount = 0; // 记录岔路数量
int blindTimer = 0; // 盲区计时
int lapCount = 1; // 记录圈数
int isPass = 0; // 对第二圈的岔路转弯的判断

// 获取道路特征
int PID_GetFeat(uint8_t sensorData){
    int activeSensor = 0;
    for (int i=0;i<8;i++){
        if (~sensorData & (1 << i)) activeSensor++; 
    }

    if (activeSensor == 0) return ROAD_NONE;
    else if (activeSensor >= 7) return ROAD_START;
    else if (activeSensor >= 4 && (~sensorData & (1 << 0))) return ROAD_TURNLEFT;
    else if (activeSensor >= 4 && (~sensorData & (1 << 7))) return ROAD_TURNRIGHT;

    return ROAD_NORMAL;
}

// PID控制循环
void PID_ControlLoop(void){      
    runTick++; // 记录运行时间

    if (currentState != ROAD_NORMAL) {
        if (stateTimer > 0) {
            stateTimer--;
            return;
        }
        // 计时结束，回到正常循迹
        currentState = ROAD_NORMAL;
    }

    uint8_t sensorData = TraceSensor_Read();
    int roadFeat = PID_GetFeat(sensorData);

    // 如果处于盲区，倒计时
    if (blindTimer > 0) {
        blindTimer--;
    } 
    else {
        if (roadFeat == ROAD_START){
            lapCount++;
            runTick = 0; // 重置运行时间
            if (lapCount == 3){
                Motor1_SetSpeed(0);
                Motor2_SetSpeed(0);
                while (1);
            }
            forkCount = 0;
            blindTimer = 100;
        }
        if (roadFeat == ROAD_TURNLEFT) {
            forkCount++;
            blindTimer = 40;

            if (forkCount == 1 && lapCount == 1) {
                Motor1_SetSpeed(6000);
                Motor2_SetSpeed(6000);
                currentState = ROAD_STRAIGHT; // 第一圈走直线道路
                stateTimer = 20;  // 20 * 10ms = 200ms
                return;
            }
            else if (forkCount != 0 && lapCount == 2 && isPass == 0) {
                Motor1_SetSpeed(-6000);
                Motor2_SetSpeed(4000);
                currentState = ROAD_TURNLEFT; // 第二圈走左转岔路
                stateTimer = 25;  // 25 * 10ms = 250ms
                isPass = 1;
                return;
            }
        }
    }

    float Error = PID_GetError(sensorData);
    float derivative = Error - lastError;
    float output = Kp*Error + Kd*derivative;

    // 动态速度：误差越大，基础速度越小
    float absError = (Error > 0) ? Error : -Error;
    int currentBaseSpeed = baseSpeed - (int)(absError * K_Speed);
    if (currentBaseSpeed < 3600) currentBaseSpeed = 3600;

    int leftSpeed,rightSpeed;

    leftSpeed = currentBaseSpeed + (int)output;
    rightSpeed = currentBaseSpeed - (int)output;

    // 速度限制
    if (leftSpeed < -6500) leftSpeed = -6500;
    if (leftSpeed > 6500) leftSpeed = 6500;
    if (rightSpeed < -6500) rightSpeed = -6500;
    if (rightSpeed > 6500) rightSpeed = 6500;

    Motor1_SetSpeed(leftSpeed);
    Motor2_SetSpeed(rightSpeed);

    lastError = Error;
}