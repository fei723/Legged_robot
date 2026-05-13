#ifndef MULTI_MOTOR_CONFIG_H
#define MULTI_MOTOR_CONFIG_H

// ================= 声明=================
// 支持两种输入方式：
// 1. 圈数输入（推荐）：MultiMotor_SetTargetPos_Rev(0, 1.0f)  单位：圈
// 2. 弧度输入（兼容）：MultiMotor_SetTargetPos(0, 6.283f)   单位：rad
// 内部统一转换为输出轴圈数，斜坡平滑后发送电机

#include <Arduino.h>
#include "MWMotor.h"
#define PI 3.141592653f

// ================= 用户配置区 =================

// 【关键】定义关节电机数量
#define MOTOR_COUNT 2 
// 定义脚电机数量
#define MOTOR_FOOT 1

// 全局硬件与通信参数
#define CAN_TX_PIN     14
#define CAN_RX_PIN     13
#define CAN_BUS_ID     0
#define CAN_BAUDRATE   1000000
#define CONTROL_PERIOD_MS 2       // 控制周期 2ms (500Hz)

// 默认控制参数
#define DEFAULT_KP 1.0
#define DEFAULT_KD 0.01
#define DEFAULT_VEL_LIMIT 0.5     // 默认速度上限 (圈/秒)

// 机械参数
const double GEAR_RATIO = 8.0;
// MIT协议固定参数
const double MIT_MAX_POS = 12.5;  // 输出轴最大弧度(rad)

// ================= 数据结构定义 =================
struct MotorConfig {
    uint8_t motorId;      // CAN Node ID (例如 3, 4)
    uint8_t busId;        // CAN Bus ID (通常为 0)
    
    MW_MOTOR_DATA* dataPtr;
    MW_MOTOR_ACCESS_INFO accessInfo;
    bool isActive;
};

extern MotorConfig gMotors[MOTOR_COUNT];
extern MotorConfig gFootMotors[MOTOR_FOOT];

// ================= 外部接口 =================
void MultiMotor_Init();

void MultiMotor_ProcessCAN();      
void MultiMotor_ProcessSerial();    
void MultiMotor_ControlLoop();      
void MultiMotor_Monitor();          

// 原有接口（保留，弧度输入，兼容旧代码）
void MultiMotor_SetTargetPos(int motorIndex, double targetRad);  
// 新增接口（推荐，圈数输入，你验证的精准控制）
void MultiMotor_SetTargetPos_Rev(int motorIndex, double targetRev);

void MultiMotor_SetVelLimit(int motorIndex, double velLimit);     
void MultiMotor_SetTargetVel(int motorIndex, double targetVel);  

// 脚电机控制接口（不变）
void MultiMotor_SetFootTorque(int footIndex, double torque);
void MultiMotor_SetFootKp(int footIndex, double kp);
void MultiMotor_SetFootKd(int footIndex, double kd);

#endif