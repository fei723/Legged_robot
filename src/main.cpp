#include <Arduino.h>
#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h> // 互斥量

#include "MultiMotorConfig.h"
#include "IK.h"
#include "mahony_filter.h"
#include "FUTABA_SBUS.h"
#include "PIDControl.h"
#include "icm45686_driver.h"

// ================= 硬件定义 =================
#define SCK_PIN   SCK
#define MOSI_PIN  MOSI
#define MISO_PIN  MISO
#define CS_PIN    18

// ================= 全局对象 =================
ICM45686_Driver imu(SPI, CS_PIN);
MahonyFilter mahony(0.2f, 0.005f); // kp=0.2, ki=0.005
PIDController balancePID(1.0f, 0.0f, 0.05f, 0.0f, 1.5f);
FUTABA_SBUS sbus;

// ================= 任务句柄与同步对象 =================
TaskHandle_t xImuTaskHandle;
TaskHandle_t xControlTaskHandle;
TaskHandle_t xCommTaskHandle;

// 互斥量：保护共享的姿态数据
SemaphoreHandle_t xImuMutex;

// ================= 共享数据 =================
struct SharedData {
    float roll, pitch, yaw;
    float ax, ay, az;
    // 控制目标
    float targetX, targetY, targetPitch;
} gData;

// ================= 局部变量（任务内使用） =================
// IMU 校准参数
float gyro_offset_x = 0.0f;
float gyro_offset_y = 0.0f;
float gyro_offset_z = 0.0f;

// 控制参数
float balance_setpoint = 0.0f;
float step = 0.005;

// ================= 任务 1: IMU 采集与解算 (200Hz) =================
void vImuTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(5); // 5ms = 200Hz

    // 初始化 Mahony 频率
    mahony.begin(200.0f);

    for (;;) {
        // 1. 读取硬件
        imu.update();

        // 2. 姿态解算 (注意单位转换: dps -> rad/s)
        mahony.update(
            (imu.gx - gyro_offset_x) * (M_PI / 180.0f),
            (imu.gy - gyro_offset_y) * (M_PI / 180.0f),
            (imu.gz - gyro_offset_z) * (M_PI / 180.0f),
            imu.ax, imu.ay, imu.az
        );

        // 3. 获取结果并保护共享数据
        if (xSemaphoreTake(xImuMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            mahony.getEulerAnglesDegrees(gData.roll, gData.pitch, gData.yaw);
            gData.ax = imu.ax;
            gData.ay = imu.ay;
            gData.az = imu.az;
            xSemaphoreGive(xImuMutex);
        }

        // 4. 精准延时
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

// ================= 任务 2: 控制算法 (100Hz) =================
void vControlTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); // 10ms = 100Hz
    
    float angle[2];
    float currentPitch = 0.0f;

    for (;;) {
        // 1. 获取最新姿态 (加锁读取)
        if (xSemaphoreTake(xImuMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            currentPitch = gData.pitch;
            xSemaphoreGive(xImuMutex);
        }

        // 2. 平衡 PID 计算
        // 注意：这里 dt 固定为 0.01 (100Hz)，因为任务是定频运行的
        float pitch_error = balance_setpoint - currentPitch;
        float balance_torque = balancePID.compute(pitch_error, 0.01f);

        // 3. 逆运动学解算
        // 读取当前的目标值（这些值由通信任务修改，基本类型读写是原子的，或者你也可以加锁）
        RightInverseKinematics(gData.targetX, gData.targetY, gData.targetPitch, angle);
        
        // 4. 下发控制指令
        MultiMotor_SetTargetPos(0, angle[0]);
        MultiMotor_SetTargetPos(1, angle[1]);

        // 轮式力矩控制
        MultiMotor_SetFootTorque(0, balance_torque);

        // 5. 电机底层循环 (假设需要频繁调用)
        MultiMotor_ControlLoop();

        // 6. 精准延时
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

// ================= 任务 3: 通信与监控 (低优先级) =================
void vCommTask(void *pvParameters) {
    TickType_t xLastPrintTime = xTaskGetTickCount();
    TickType_t xLastSbusPrintTime = xTaskGetTickCount();
    
    // 初始化默认目标值
    gData.targetY = 0.20;
    gData.targetX = 0;
    gData.targetPitch = 0;

    for (;;) {
        // --- 处理 SBUS 数据 ---
        sbus.FeedLine();
        if (sbus.toChannels == 1) {
            sbus.UpdateChannels();
            sbus.toChannels = 0;
        }

        // --- 处理串口命令 ---
        if (Serial.available() > 0) {
            char c = Serial.read();
            
            // 简单的防抖或逻辑处理可以在这里加
            if (c == '+') {
                gData.targetY += step;
                if (gData.targetY > ConfigurationParameter.MaxHigh) gData.targetY = ConfigurationParameter.MaxHigh;
            }
            else if (c == '-') {
                gData.targetY -= step;
                if (gData.targetY < ConfigurationParameter.MinLow) gData.targetY = ConfigurationParameter.MinLow;
            }
            else if (c == 'a') {
                gData.targetX += step;
                if (gData.targetX > ConfigurationParameter.PostureRestrictions_x) gData.targetX = ConfigurationParameter.PostureRestrictions_x;
            }
            else if (c == 'd') {
                gData.targetX -= step; // 修正了之前的 bug (减 1)
                if (gData.targetX < -ConfigurationParameter.PostureRestrictions_x) gData.targetX = -ConfigurationParameter.PostureRestrictions_x;
            }
            else if (c == 'w') {
                gData.targetPitch += 1;
                if (gData.targetPitch > ConfigurationParameter.LimitPitchAngle) gData.targetPitch = ConfigurationParameter.LimitPitchAngle;
            }
            else if (c == 's') {
                gData.targetPitch -= step;
                if (gData.targetPitch < -ConfigurationParameter.LimitPitchAngle) gData.targetPitch = -ConfigurationParameter.LimitPitchAngle;
            }
        }

        // --- 定时打印姿态数据 (20Hz) ---
        // if (xTaskGetTickCount() - xLastPrintTime > pdMS_TO_TICKS(50)) {
        //     xLastPrintTime = xTaskGetTickCount();
            
        //     // 读取姿态用于打印 (加锁)
        //     float r, p, y;
        //     if (xSemaphoreTake(xImuMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        //         r = gData.roll;
        //         p = gData.pitch;
        //         y = gData.yaw;
        //         xSemaphoreGive(xImuMutex);
        //     } else {
        //         r=p=y=0; // 获取失败给个默认值
        //     }

        //     Serial.printf("[IMU] Roll:%.2f, Pitch:%.2f, Yaw:%.2f\n", r, p, y);
        // }

        // --- 定时打印 SBUS 数据 (10Hz) ---
        if (xTaskGetTickCount() - xLastSbusPrintTime > pdMS_TO_TICKS(100)) {
            xLastSbusPrintTime = xTaskGetTickCount();
            
            Serial.printf("[SBUS] ");
            for (int i = 1; i <= 10; i++) {  // 只显示前10个通道
                Serial.printf("CH%d:%4d ", i, sbus.Channel(i));
                if (i % 5 == 0) Serial.print("\n       ");
            }
            Serial.printf("| FS:%d\n", sbus.Failsafe());
        }

        // 这里的延时比较随意，不影响核心控制
        vTaskDelay(pdMS_TO_TICKS(1)); 
    }
}

// ================= 主程序 =================
void setup() {
    Serial.begin(115200);
    
    // 初始化 SPI
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);
    
    // 初始化 IMU
    if (!imu.begin()) {
        Serial.println("IMU Init Fail!");
        while (1);
    }
    
    // 初始化电机
    MultiMotor_Init();

    // 初始化 SBUS
    sbus.begin();
    
    // 创建互斥量
    xImuMutex = xSemaphoreCreateMutex();

    // 创建任务
    // 参数：任务函数, 名称, 堆栈大小(字节), 参数, 优先级, 句柄
    // 优先级设定：IMU > 控制 > 通信
    xTaskCreate(vImuTask, "ImuTask", 4096, NULL, 4, &xImuTaskHandle);
    xTaskCreate(vControlTask, "CtrlTask", 4096, NULL, 3, &xControlTaskHandle);
    xTaskCreate(vCommTask, "CommTask", 4096, NULL, 1, &xCommTaskHandle);

    Serial.println("FreeRTOS System Started");
    
    // 启动调度器 (通常 vTaskStartScheduler 在 setup 最后自动调用，或者不需要手动调用取决于核心)
}

void loop() {
    // 在 FreeRTOS 中，loop() 实际上会变成一个空闲任务或者不再被执行
    // 所有的逻辑都在上面的任务中运行
    // 为了防止某些核心看门狗报错，可以留个空延时
    delay(1000);
}