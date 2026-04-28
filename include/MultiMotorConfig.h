#ifndef MULTI_MOTOR_CONFIG_H
#define MULTI_MOTOR_CONFIG_H

// ================= 声明=================
// 下发统一为圈数，比如发送一圈  MultiMotor_SetTargetPos （0, 1.0f）  单位：圈


#include <Arduino.h>
#include "MWMotor.h"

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

// 机械参数 (所有电机假设相同，若不同需改为数组)
const double GEAR_RATIO = 8.0;
const double POS_SCALE_ERROR = 0.7853978825673086; 

// ================= 数据结构定义 =================

struct MotorConfig {
    uint8_t motorId;      // CAN Node ID (例如 3, 4)
    uint8_t busId;        // CAN Bus ID (通常为 0)
    
    // 运行时指针 (程序自动初始化)
    MW_MOTOR_DATA* dataPtr;
    MW_MOTOR_ACCESS_INFO accessInfo;
    bool isActive;
};

// 【关键】电机实例配置表
// 格式：{NodeID, BusID}
// 顺序对应电机序号：gMotors[0] -> ID 3, gMotors[1] -> ID 4
extern MotorConfig gMotors[MOTOR_COUNT];

// 脚电机实例
extern MotorConfig gFootMotors[MOTOR_FOOT];

// ================= 外部接口 =================
void MultiMotor_Init();

// 控制函数（供主程序调用）
void MultiMotor_ProcessCAN();      // 处理 CAN 数据
void MultiMotor_ProcessSerial();    // 处理串口命令
void MultiMotor_ControlLoop();      // 控制算法循环
void MultiMotor_Monitor();          // 监控打印

// 电机控制接口
void MultiMotor_SetTargetPos(int motorIndex, double targetRad);  // 设置目标弧度
void MultiMotor_SetVelLimit(int motorIndex, double velLimit);     // 设置速度限制
void MultiMotor_SetTargetVel(int motorIndex, double targetVel);   // 设置目标速度

// 脚电机控制接口（纯力矩控制）
void MultiMotor_SetFootTorque(int footIndex, double torque);  // 设置脚电机目标力矩
void MultiMotor_SetFootKp(int footIndex, double kp);          // 设置脚电机 KP 参数
void MultiMotor_SetFootKd(int footIndex, double kd);          // 设置脚电机 KD 参数

#endif