#include <Arduino.h>
#include "MultiMotorConfig.h"
#include "IK.h"


float angle[2];
float targetY = 0.20; // 默认高度 0.20 米
float step = 0.005;   // 每次升降 0.005m = 5mm
float targetX = 0;
float targetPitch = 0;
void setup() {
    MultiMotor_Init();
    
}

void loop() {
    // 处理 CAN 数据
    MultiMotor_ProcessCAN();
    if (Serial.available() > 0) {
        char c = Serial.read();
        
        if (c == '+') {
            targetY += step;
            // 上限限制
            if (targetY > ConfigurationParameter.MaxHigh) {
                targetY = ConfigurationParameter.MaxHigh;
                Serial.println("⚠️ 已到最高高度！");
            }
        }
        else if (c == '-') {
            targetY -= step;
            // 下限限制
            if (targetY < ConfigurationParameter.MinLow) {
                targetY = ConfigurationParameter.MinLow;
                Serial.println("⚠️ 已到最低高度！");
            }
        }
        else if (c == 'a') {
            targetX += step;
            // 上限限制
            if (targetX > ConfigurationParameter.PostureRestrictions_x) {
                targetX = ConfigurationParameter.PostureRestrictions_x;
                Serial.println("⚠️ 已到最大宽度！");
            }
        }
        else if (c == 'd') {
            targetX -= 1;
            // 下限限制
            if (targetX < -ConfigurationParameter.PostureRestrictions_x) {
                targetX = -ConfigurationParameter.PostureRestrictions_x;
                Serial.println("⚠️ 已到最小宽度！");
                       }
        }
        else if (c == 'w') {
            targetPitch += 1;
            // 上限限制
            if (targetPitch > ConfigurationParameter.LimitPitchAngle) {
                targetPitch = ConfigurationParameter.LimitPitchAngle;
                Serial.println("⚠️ 已到最大俯仰角！");
            }
        }
        else if (c == 's') {
            targetPitch -= step;
            // 下限限制
            if (targetPitch < -ConfigurationParameter.LimitPitchAngle) {
                targetPitch = -ConfigurationParameter.LimitPitchAngle;
                Serial.println("⚠️ 已到最小俯仰角！");
                       }
        }
        // 打印当前高度
        Serial.print("✅ 当前目标高度 Y = ");
        Serial.print(targetY);
        Serial.print(" m, 当前目标宽度 X = ");
        Serial.print(targetX);
        Serial.print(" m, 当前目标俯仰角 Pitch = ");
        Serial.print(targetPitch);
        Serial.println(" 度");
    }

    // 处理串口命令
    // MultiMotor_ProcessSerial();
    
    // MultiMotor_SetTargetPos(0, 1.54);
    int errR = RightInverseKinematics(targetX, targetY, targetPitch, angle);
    MultiMotor_SetTargetPos(0, angle[0]);
    MultiMotor_SetTargetPos(1, angle[1]);

    // 控制算法循环
    MultiMotor_ControlLoop();
    
    // 监控打印
    MultiMotor_Monitor();
}