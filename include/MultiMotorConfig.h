#ifndef MULTI_MOTOR_CONFIG_H
#define MULTI_MOTOR_CONFIG_H

#include <Arduino.h>
#include "MWMotor.h"
#define PI 3.141592653f

#define MOTOR_COUNT 4
#define MOTOR_FOOT 2

#define CAN_TX_PIN     14
#define CAN_RX_PIN     13
#define CAN_BUS_ID     0
#define CAN_BAUDRATE   1000000
#define CONTROL_PERIOD_MS 2

#define DEFAULT_VEL_LIMIT 3.14
const double GEAR_RATIO = 8.0;
const double MIT_MAX_POS = 12.5;

// ================= 只添加 kp、kd 两个成员 =================
struct MotorConfig {
    uint8_t motorId;
    uint8_t busId;
    double kp;  // 独立刚度
    double kd;  // 独立阻尼

    MW_MOTOR_DATA* dataPtr;
    MW_MOTOR_ACCESS_INFO accessInfo;
    bool isActive;
};

extern MotorConfig gMotors[MOTOR_COUNT];
extern MotorConfig gFootMotors[MOTOR_FOOT];

void MultiMotor_Init();
void MultiMotor_ProcessCAN();      
void MultiMotor_ProcessSerial();    
void MultiMotor_ControlLoop();      
void MultiMotor_Monitor();          

void MultiMotor_SetTargetPos(int motorIndex, double targetRad);
void MultiMotor_SetTargetPos_Rev(int motorIndex, double targetRev);
void MultiMotor_SetVelLimit(int motorIndex, double velLimit);     
void MultiMotor_SetTargetVel(int motorIndex, double targetVel);  

void MultiMotor_SetFootTorque(int footIndex, double torque);
void MultiMotor_SetFootKp(int footIndex, double kp);
void MultiMotor_SetFootKd(int footIndex, double kd);

#endif