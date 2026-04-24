#include <Arduino.h>
#include "MultiMotorConfig.h"
#include "IK.h"



void setup() {
    MultiMotor_Init();
}

void loop() {
    // 处理 CAN 数据
    MultiMotor_ProcessCAN();
    
    // 处理串口命令
    // MultiMotor_ProcessSerial();
    
    MultiMotor_SetTargetPos(0, 1.54);


    // 控制算法循环
    MultiMotor_ControlLoop();
    
    // 监控打印
    MultiMotor_Monitor();
}