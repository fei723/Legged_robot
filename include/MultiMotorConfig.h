#ifndef MULTI_MOTOR_CONFIG_H
#define MULTI_MOTOR_CONFIG_H

#include <Arduino.h>
#include "MWMotor.h"
// #define PI 3.141592653f

#define MOTOR_COUNT 4
#define MOTOR_FOOT 2
#define CAN_TX_PIN     14
#define CAN_RX_PIN     13
#define CAN_BUS_ID     0
#define CAN_BAUDRATE   1000000
#define CONTROL_PERIOD_MS 2

#define DEFAULT_VEL_LIMIT 20.0
const double GEAR_RATIO = 8.0;
const double MIT_MAX_POS = 12.5;

// ================= 只添加 kp、kd 两个成员 =================
struct MotorConfig {
    uint8_t motorId;
    uint8_t busId;
    double kp;
    double kd;
    float encoder_zero;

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

// 新增：关节电机KP设置
void MultiMotor_SetKp(int motorIndex, double kp);

// ===================== 脚电机使能/失能 =====================
void MultiMotor_EnableFootMotor(uint8_t footIndex);
void MultiMotor_DisableFootMotor(uint8_t footIndex);
void MultiMotor_EnableAllFootMotors(void);
void MultiMotor_DisableAllFootMotors(void);

// ===================== 新增：电机使能/失能函数 =====================
// 单个电机使能（闭环控制模式）
void MultiMotor_EnableMotor(uint8_t motorIndex);
// 单个电机关闭（IDLE掉电模式）
void MultiMotor_DisableMotor(uint8_t motorIndex);
// 所有关节电机使能
void MultiMotor_EnableAllMotors(void);
// 所有关节电机关闭
void MultiMotor_DisableAllMotors(void);

// ===================== 新增：绝对零点设置函数 =====================
// 单个电机永久置零（掉电保存）0=ID1,1=ID2,2=ID3,3=ID4
void MultiMotor_SetAbsoluteZero(uint8_t motorIndex);
// 所有4个关节电机一键永久置零
void MultiMotor_SetAllAbsoluteZero(void);

#endif