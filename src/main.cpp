#include <Arduino.h>
#include "MultiMotorConfig.h"
#include "IK.h"
#include "imu_driver.h"
#include "mahony_filter.h"
#include "FUTABA_SBUS.h"

// --- 硬件定义 ---
#define SCK_PIN   SCK
#define MOSI_PIN  MOSI
#define MISO_PIN  MISO
#define CS_PIN    D6

float angle[2];
float targetY = 0.20; // 默认高度 0.20 米
float step = 0.005;   // 每次升降 0.005m = 5mm
float targetX = 0;
float targetPitch = 0;

// --- 全局对象 ---
ICM45686 imu(CS_PIN);
MahonyFilter mahony;


// --- 姿态共享数据结构体 ---
struct SystemData {
    float roll, pitch, yaw;
    float ax, ay, az;
    int16_t rc_channels[16]; 
    uint8_t rc_failsafe;     
} sysData;

void setup() {
    // 初始化串口
    Serial.begin(115200);
    
    // 初始化 SPI，显式指定引脚
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);
    
    // 初始化IMU
    if (!imu.begin()) {
        Serial.println("IMU初始化失败！");
        while (1);
    }
    
    // 初始化Mahony滤波器，设置采样频率为200Hz
    mahony.begin(200.0f);
    
    
    // 初始化电机
    MultiMotor_Init();
    
    Serial.println("系统初始化完成");
}

void loop() {
    // 处理 CAN 数据
    MultiMotor_ProcessCAN();
    
    // --- 1. 更新传感器数据 ---
    imu.update();
    
    // 使用Mahony滤波器处理IMU数据，计算车身姿态
    // 注意：gyro数据需要转换为弧度/秒
    mahony.update(
        imu.gyroX * PI / 180.0f,  // 转换为弧度/秒
        imu.gyroY * PI / 180.0f, 
        imu.gyroZ * PI / 180.0f, 
        imu.accelX, 
        imu.accelY, 
        imu.accelZ
    );
    
    // 获取欧拉角（度）
    mahony.getEulerAnglesDegrees(sysData.roll, sysData.pitch, sysData.yaw);
    sysData.ax = imu.accelX;
    sysData.ay = imu.accelY;
    sysData.az = imu.accelZ;
    
    // --- 3. 处理串口命令 ---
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
        // Serial.print("✅ 当前目标高度 Y = ");
        // Serial.print(targetY);
        // Serial.print(" m, 当前目标宽度 X = ");
        // Serial.print(targetX);
        // Serial.print(" m, 当前目标俯仰角 Pitch = ");
        // Serial.print(targetPitch);
        // Serial.println(" 度");
    }

    // --- 4. 计算反解并控制电机 ---
    int errR = RightInverseKinematics(targetX, targetY, targetPitch, angle);
    MultiMotor_SetTargetPos(0, angle[0]);
    MultiMotor_SetTargetPos(1, angle[1]);

    // --- 5. 控制算法循环 ---
    MultiMotor_ControlLoop();
    
    // --- 6. 定时打印姿态数据 (20Hz) ---
    static uint32_t lastPrint = 0;
    if (millis() - lastPrint > 50) {
        lastPrint = millis();
        
        Serial.printf("Roll:%.2f, Pitch:%.2f, Yaw:%.2f, CH1:%d, FS:%d\n", 
                     sysData.roll, sysData.pitch, sysData.yaw, 
                     sysData.rc_channels[0], sysData.rc_failsafe);
    }
    
    // --- 7. 监控打印 ---
    MultiMotor_Monitor();
    
    // 小延时，避免循环过快
    delay(5);
}