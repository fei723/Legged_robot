#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include "imu_driver.h"
#include "mahony_filter.h"
#include "FUTABA_SBUS.h"    
#include "motor_mit.h"
#include "robot_config.h"

// --- 全局对象的外部声明 ---
extern ICM45686 imu;
extern MahonyFilter mahonyFilter; 
extern FUTABA_SBUS sBus;          

// --- 引入 robot_config.cpp 中的必备全局变量 ---
extern int robot_mode;            // 机器模式 (底盘/关节)
extern float time_dt;             // 全局时间差，PID需要用到
extern float CalibrationSelect;   // 校准标志位

// 引入解算好的姿态角用于打印验证
extern float imu_roll;
extern float imu_pitch;
extern float imu_yaw;

// --- 引入 robot_config.cpp 中的核心运动控制函数 ---
extern void Robot_Setup(void);
extern void ImuUpdate(void);
extern int  RXsbus(void);
extern void DistanceFiltering(float dt);
extern void RemoteControlFiltering(void);
extern void Update_Motor_Speed(void);
extern int  SpeedCalculation(float dt);
extern void MobileChassisTask(void);
extern void JointTask(void);
extern void Robot_Tumble(void);
extern void ReadVoltage(void);
extern void voltage_Indicator_Light(void);
extern void TemperatureAlarm(float Temp);
extern void LPF_Parameter_Init(void);
extern void FlashSave(int sw);

// 互斥锁，用于保护遥控器数据和运动数据的并发读写
SemaphoreHandle_t xDataMutex;

// --- 任务句柄 ---
TaskHandle_t MotionControlTaskHandle;
TaskHandle_t PeripheralTaskHandle;

// --- 函数原型 ---
void Task_MotionControl(void *pvParameters);
void Task_PeripheralIO(void *pvParameters);

// 💡 定义你的板载 LED 引脚 (FireBeetle ESP32-S3 通常是 21，根据实际修改)
#define HEARTBEAT_LED 21 

void setup() {
    Serial.begin(115200);
    
    // 初始化 LED
    pinMode(HEARTBEAT_LED, OUTPUT);
    digitalWrite(HEARTBEAT_LED, LOW);

    // 1. 调用封装好的底层初始化
    // ⚠️ 注意：如果你在 Robot_Setup 里注释掉了遥控器死循环，程序就会顺利往下走
    Robot_Setup(); 

    // 2. 补上滤波器的初始化 
    mahonyFilter.begin(100.0f); // 配合下面的 100Hz 任务频率

    Serial.println("System Initialized & Tasks Started.");

    // 3. 创建互斥锁
    xDataMutex = xSemaphoreCreateMutex();

    // 4. 启动双核任务
    xTaskCreatePinnedToCore(Task_MotionControl, "MotionTask", 8192, NULL, 5, &MotionControlTaskHandle, 1);
    xTaskCreatePinnedToCore(Task_PeripheralIO, "PeripheralTask", 4096, NULL, 2, &PeripheralTaskHandle, 0);
}

void loop() {
    // 释放原生 loop，将 CPU 完全交给 FreeRTOS
    vTaskDelete(NULL); 
}

// ================= Core 1: 实时姿态与运动控制任务 (100Hz) =================
void Task_MotionControl(void *pvParameters) {
    const TickType_t xFrequency = pdMS_TO_TICKS(10); 
    TickType_t xLastWakeTime = xTaskGetTickCount();
    unsigned long last_us = micros();

    for (;;) {
        // 1. 计算精确的 time_dt 给 PID 使用
        unsigned long now_us = micros();
        time_dt = (now_us - last_us) / 1000000.0f;
        last_us = now_us;

        // 2. 获取 IMU 数据并更新 Mahony 滤波
        ImuUpdate();   

        // 3. 摔倒检测保护
        Robot_Tumble();

        // 4. 锁定数据，执行运动学与动力学解算
        if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(2)) == pdTRUE) { 
            DistanceFiltering(time_dt);     
            RemoteControlFiltering();       
            Update_Motor_Speed();           
            SpeedCalculation(time_dt);      

            if(robot_mode == 0) {
                MobileChassisTask();        
            } else if(robot_mode == 1) {
                JointTask();                
            }
            xSemaphoreGive(xDataMutex);
        }

        // 绝对延时，保证严格的 100Hz 控制周期
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

// ================= Core 0: 通讯、外设与低速 IO 任务 =================
void Task_PeripheralIO(void *pvParameters) {
    bool ledState = false;

    for (;;) {
        // 1. 接收遥控器 SBUS (加锁保护)
        if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            RXsbus();
            xSemaphoreGive(xDataMutex);
        }

        // 2. 各种慢速的外设读取与检测
        ReadVoltage();                
        voltage_Indicator_Light();    
        TemperatureAlarm(60.5);       
        LPF_Parameter_Init();         
        FlashSave((int)CalibrationSelect); 

        // 3. ⭐ 定时发送上位机数据与心跳灯 (每 50ms 触发一次，即 20Hz) ⭐
        static uint32_t lastPrint = 0;
        if (millis() - lastPrint > 50) {
            lastPrint = millis();
            
            // 翻转 LED 状态，形成心跳闪烁
            ledState = !ledState;
            digitalWrite(HEARTBEAT_LED, ledState ? HIGH : LOW);

            // 打印 IMU 姿态数据到串口
            // 注意：打印是极度耗时的操作，放在 Core 0 这里绝对不会影响 Core 1 的电机控制
            Serial.printf("Roll: %6.2f | Pitch: %6.2f | Yaw: %6.2f | Freq: 100Hz\r\n", 
                          imu_roll, imu_pitch, imu_yaw);
        }

        // Core 0 不需要极高的实时性，5ms 循环一次足够
        vTaskDelay(pdMS_TO_TICKS(5)); 
    }
}