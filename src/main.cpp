#include <Arduino.h>
#include <SPI.h>
#include "imu_driver.h"
#include "mahony_filter.h"
#include "FUTABA_SBUS.h"    

// --- 硬件定义 (恢复了你原来的引脚) ---
#define SCK_PIN   SCK
#define MOSI_PIN  MOSI
#define MISO_PIN  MISO
#define CS_PIN    D6

// --- 全局对象 ---
ICM45686 imu(CS_PIN);
MahonyFilter mahony;
FUTABA_SBUS sbus;           

// --- 共享数据结构体 ---
struct SystemData {
    float roll, pitch, yaw;
    float ax, ay, az;
    int16_t rc_channels[16]; 
    uint8_t rc_failsafe;     
} sysData;

// 信号量
SemaphoreHandle_t xDataMutex;

// --- 任务句柄 ---
TaskHandle_t ImuControlTaskHandle;
TaskHandle_t CommTaskHandle;

// --- 函数原型 ---
void Task_ImuControl(void *pvParameters);
void Task_Communication(void *pvParameters);

void setup() {
    Serial.begin(115200);
    
    // 【修复1】：恢复显式指定引脚的 SPI 初始化，确保通信正常
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);

    // 1. 初始化 IMU
    if (!imu.begin()) {
        Serial.println("IMU Init Failed!");
        while (1) delay(10);
    }
    mahony.begin(200.0f); 

    // 2. 初始化 SBUS
    sbus.begin(); 
    Serial.println("System Initialized.");

    // 3. 创建互斥锁
    xDataMutex = xSemaphoreCreateMutex();

    // 4. 创建任务
    xTaskCreatePinnedToCore(Task_ImuControl, "ImuControl", 4096, NULL, 5, &ImuControlTaskHandle, 1);
    xTaskCreatePinnedToCore(Task_Communication, "CommTask", 4096, NULL, 2, &CommTaskHandle, 0);
}

void loop() {
    vTaskDelete(NULL); 
}

// ================= Core 1: 实时计算与控制任务 =================
void Task_ImuControl(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(5); // 200Hz
    
    int16_t target_throttle = 0;
    int16_t target_roll = 0;

    for (;;) {
        // --- 1. 更新传感器 ---
        imu.update();
        mahony.update(
            imu.gyroX * PI / 180.0f, imu.gyroY * PI / 180.0f, imu.gyroZ * PI / 180.0f,
            imu.accelX, imu.accelY, imu.accelZ
        );

        // --- 2. 与系统共享数据交换 ---
        // 【修复2】：给予 Core 1 最多 1ms 的等待时间，防止完全饥饿
        if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(1)) == pdTRUE) { 
            mahony.getEulerAnglesDegrees(sysData.roll, sysData.pitch, sysData.yaw);
            sysData.ax = imu.accelX;
            sysData.ay = imu.accelY;
            sysData.az = imu.accelZ;
            
            target_throttle = sysData.rc_channels[2]; 
            target_roll     = sysData.rc_channels[0]; 
            
            xSemaphoreGive(xDataMutex);
        }

        // --- 4. 绝对定时延时 ---
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

// ================= Core 0: 通讯与异步接收任务 =================
void Task_Communication(void *pvParameters) {
    for (;;) {
        // --- 1. 处理 SBUS 数据接收 ---
        sbus.FeedLine(); 
        
        if (sbus.toChannels == 1) {
            sbus.UpdateChannels(); 
            if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
                for (int i = 0; i < 16; i++) {
                    sysData.rc_channels[i] = sbus.Channel(i + 1);
                }
                sysData.rc_failsafe = sbus.Failsafe(); 
                xSemaphoreGive(xDataMutex);
            }
            sbus.toChannels = 0; 
        }

        // --- 2. 定时发送上位机数据 (20Hz) ---
        static uint32_t lastPrint = 0;
        if (millis() - lastPrint > 50) {
            lastPrint = millis();
            
            // 【修复3】：使用临时变量，把慢速的 Serial 打印移出互斥锁
            float p_roll = 0, p_pitch = 0, p_yaw = 0;
            int16_t p_ch1 = 0;
            uint8_t p_fs = 0;

            if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
                // 闪电拷贝数据
                p_roll = sysData.roll;
                p_pitch = sysData.pitch;
                p_yaw = sysData.yaw;
                p_ch1 = sysData.rc_channels[0];
                p_fs = sysData.rc_failsafe;
                // 立刻释放锁，把 CPU 时间还给 Core 1！
                xSemaphoreGive(xDataMutex);
                
                // 锁已经释放，现在可以毫无顾忌地打印了
                Serial.printf("Roll:%.2f, Pitch:%.2f, Yaw:%.2f, CH1:%d, FS:%d\n", 
                               p_roll, p_pitch, p_yaw, p_ch1, p_fs);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1)); 
    }
}