#include <Arduino.h>
#include <SPI.h>
#include "imu_driver.h"
#include "mahony_filter.h"
#include "filter.h"

// --- 硬件定义 ---
#define CS_PIN    D6

// --- 全局对象 ---
ICM45686 imu(CS_PIN);
MahonyFilter mahony;

// --- 数据共享结构体 ---
struct SystemData {
    float roll, pitch, yaw;
    float ax, ay, az;
    float gx, gy, gz;
    // 预留其他接口数据
    uint16_t rc_channels[8]; 
} sysData;

// 信号量：保护共享数据 (防止读取时刚好在写入)
SemaphoreHandle_t xDataMutex;

// --- 任务句柄 ---
TaskHandle_t ImuControlTaskHandle;
TaskHandle_t CommTaskHandle;

// --- 函数原型 ---
void Task_ImuControl(void *pvParameters);
void Task_Communication(void *pvParameters);

void setup() {
    Serial.begin(115200);
    SPI.begin();

    // 初始化硬件
    if (!imu.begin()) {
        Serial.println("IMU Init Failed!");
        while (1) delay(10);
    }
    mahony.begin(200.0f); // 设定解算频率为 200Hz

    // 创建互斥锁
    xDataMutex = xSemaphoreCreateMutex();

    // --- 创建任务 ---
    // 任务 1：IMU 与控制 (绑定到 Core 1)
    xTaskCreatePinnedToCore(
        Task_ImuControl,      /* 任务函数 */
        "ImuControl",         /* 任务名称 */
        4096,                 /* 堆栈大小 */
        NULL,                 /* 参数 */
        5,                    /* 优先级 (最高) */
        &ImuControlTaskHandle,
        1                     /* 绑定到核心 1 */
    );

    // 任务 2：通讯与低频事务 (绑定到 Core 0)
    xTaskCreatePinnedToCore(
        Task_Communication,
        "CommTask",
        4096,
        NULL,
        2,                    /* 优先级 (较低) */
        &CommTaskHandle,
        0                     /* 绑定到核心 0 */
    );
}

void loop() {
    // 空循环，所有功能都在 FreeRTOS 任务中
    vTaskDelete(NULL); 
}

// ================= Core 1: 实时计算任务 =================
void Task_ImuControl(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(5); // 5ms (200Hz)

    for (;;) {
        // 1. 高频数据采集
        imu.update();

        // 2. 姿态解算 (Mahony)
        // 转换角速度为 rad/s 并传入更新
        mahony.update(
            imu.gyroX * PI / 180.0f, 
            imu.gyroY * PI / 180.0f, 
            imu.gyroZ * PI / 180.0f,
            imu.accelX, imu.accelY, imu.accelZ
        );

        // 3. 将结果存入全局结构体 (加锁)
        if (xSemaphoreTake(xDataMutex, 0) == pdTRUE) {
            mahony.getEulerAnglesDegrees(sysData.roll, sysData.pitch, sysData.yaw);
            sysData.ax = imu.accelX; // 存入其他需要的数据...
            xSemaphoreGive(xDataMutex);
        }

        // 4. [预留接口] 底盘控制 / PID 计算
        // control_update(sysData.roll, sysData.pitch, targets...);

        // 5. 绝对定时延时
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

// ================= Core 0: 通讯与异步任务 =================
void Task_Communication(void *pvParameters) {
    for (;;) {
        // 1. [预留接口] 遥控器 Sbus/串口接收
        // RXsbus_Update();

        // 2. [预留接口] 指令解析 (Command.run)
        // command_process();

        // 3. 定时发送上位机数据 (例如 20Hz)
        static uint32_t lastPrint = 0;
        if (millis() - lastPrint > 50) {
            lastPrint = millis();
            
            if (xSemaphoreTake(xDataMutex, portMAX_DELAY) == pdTRUE) {
                // 发送数据到上位机
                Serial.printf("roll=%.2f,pitch=%.2f,yaw=%.2f\n", sysData.roll, sysData.pitch, sysData.yaw);
                xSemaphoreGive(xDataMutex);
            }
        }

        // 4. [预留接口] 电池/状态监测
        // battery_monitor();

        // 给系统留一点喘息时间
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}