#include <Arduino.h>
#include "MultiMotorConfig.h"
#include "IK.h"
#include "mahony_filter.h"
#include "FUTABA_SBUS.h"
#include "PIDControl.h"
#include "icm45686_driver.h"  // 新的IMU驱动

// --- 硬件定义 ---
#define SCK_PIN   SCK
#define MOSI_PIN  MOSI
#define MISO_PIN  MISO
#define CS_PIN    18  // 你的CS脚 你写的是D6我先给你写数字，你可以改回去

float angle[2];
float targetY = 0.20; // 默认高度 0.20 米
float step = 0.005;   // 每次升降 0.005m = 5mm
float targetX = 0;
float targetPitch = 0;

// --- 全局对象 ---
ICM45686_Driver imu(SPI, CS_PIN);  // 新驱动
// 调整Mahony滤波器参数：增加比例系数，减少积分系数，提高响应速度
MahonyFilter mahony(0.4f, 0.001f);  // kp=0.5, ki=0.0

// --- IMU校准参数 ---
float gyro_offset_x = 0.0f;
float gyro_offset_y = 0.0f;
float gyro_offset_z = 0.0f;

// --- 平衡控制参数 ---
PIDController balancePID(5.0f, 0.0f, 0.1f, 0.0f, 2.0f);  // kp=5.0, ki=0.0, kd=0.1, output_limit=2.0f
float balance_setpoint = 0.0f;  // 目标平衡角度（0度）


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
    
    // 打印IMU原始数据
    Serial.printf("[IMU RAW] Accel: (%.3f, %.3f, %.3f) g | Gyro: (%.3f, %.3f, %.3f) dps\n", 
                 imu.ax, imu.ay, imu.az,
                 imu.gx, imu.gy, imu.gz);
    
    // 应用陀螺仪偏移校准
    float calibrated_gx = imu.gx - gyro_offset_x;
    float calibrated_gy = imu.gy - gyro_offset_y;
    float calibrated_gz = imu.gz - gyro_offset_z;
    
    // 打印校准后的陀螺仪数据
    // Serial.printf("[IMU CAL] Gyro: (%.3f, %.3f, %.3f) dps\n", 
    //              calibrated_gx, calibrated_gy, calibrated_gz);
    
    // 使用Mahony滤波器处理IMU数据，计算车身姿态
    // 注意：gyro数据需要转换为弧度/秒
    mahony.update(
        calibrated_gx * PI / 180.0f,  // 转换为弧度/秒
        calibrated_gy * PI / 180.0f, 
        calibrated_gz * PI / 180.0f, 
        imu.ax, 
        imu.ay, 
        imu.az
    );
    
    // 获取欧拉角（度）
    mahony.getEulerAnglesDegrees(sysData.roll, sysData.pitch, sysData.yaw);
    sysData.ax = imu.ax;
    sysData.ay = imu.ay;
    sysData.az = imu.az;
    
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
    }

    // --- 4. 计算反解并控制电机 ---
    int errR = RightInverseKinematics(targetX, targetY, targetPitch, angle);
    MultiMotor_SetTargetPos(0, angle[0]);
    MultiMotor_SetTargetPos(1, angle[1]);
    
    // --- 5. 基于IMU数据的平衡控制 ---
    // 计算俯仰角误差（目标角度 - 实际角度）
    float pitch_error = balance_setpoint - sysData.pitch;
    
    // 使用PID控制器计算所需的力矩
    float balance_torque = balancePID.compute(pitch_error, 0.005f);  // 5ms采样周期
    
    // 应用力矩到脚电机
    // MultiMotor_SetFootTorque(0, balance_torque);
    
    // 打印平衡控制信息
    // Serial.printf("[BAL] Pitch:%.2f, Error:%.2f, Torque:%.2f\n", 
    //              sysData.pitch, pitch_error, balance_torque);


    // --- 5. 控制算法循环 ---
    MultiMotor_ControlLoop();
    
    // --- 6. 定时打印姿态数据 (20Hz) ---
    // static uint32_t lastPrint = 0;
    // if (millis() - lastPrint > 50) {
    //     lastPrint = millis();
        
    //     Serial.printf("Roll:%.2f, Pitch:%.2f, Yaw:%.2f, CH1:%d, FS:%d\n", 
    //                  sysData.roll, sysData.pitch, sysData.yaw, 
    //                  sysData.rc_channels[0], sysData.rc_failsafe);
    // }
    
    // --- 7. 监控打印 ---
    // MultiMotor_Monitor();
    
    // 小延时，避免循环过快
    // delay(5);
}