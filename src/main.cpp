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

// IMU水平校准参数（用于修正安装角度）
float pitch_offset = 0.0f;  // 俯仰角偏移（度）
float roll_offset = 0.0f;   // 横滚角偏移（度）

// 控制参数
float balance_setpoint = 0.0f;
float step = 0.005;

// Yaw旋转控制参数
PIDController yawPID(1.0f, 0.0f, 0.25f, 0.0f, 0.8f);  // yaw控制器：KP适中，加少量I消除静差，D抑制震荡
float yaw_setpoint = 0.0f;  // yaw目标角度（度）
float yaw_max_angle = 30.0f; // 最大旋转角度（度）

// ================= IMU自动水平校准函数 =================
void IMU_AutoCalibrate() {
    Serial.println("🔧 正在进行IMU自动水平校准...");
    Serial.println("   请保持平衡车水平静止！");
    
    const int CALIBRATION_SAMPLES = 200;  // 采样次数
    const int DELAY_MS = 10;              // 采样间隔(ms)
    
    float ax_sum = 0.0f, ay_sum = 0.0f, az_sum = 0.0f;
    float gx_sum = 0.0f, gy_sum = 0.0f, gz_sum = 0.0f;
    
    // 采集样本
    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
        imu.update();
        
        ax_sum += imu.ax;
        ay_sum += imu.ay;
        az_sum += imu.az;
        gx_sum += imu.gx;
        gy_sum += imu.gy;
        gz_sum += imu.gz;
        
        delay(DELAY_MS);
        
        // 显示进度
        if ((i + 1) % 50 == 0) {
            Serial.printf("   校准进度: %d/%d\n", i + 1, CALIBRATION_SAMPLES);
        }
    }
    
    // 计算平均值
    float ax_avg = ax_sum / CALIBRATION_SAMPLES;
    float ay_avg = ay_sum / CALIBRATION_SAMPLES;
    float az_avg = az_sum / CALIBRATION_SAMPLES;
    float gx_avg = gx_sum / CALIBRATION_SAMPLES;
    float gy_avg = gy_sum / CALIBRATION_SAMPLES;
    float gz_avg = gz_sum / CALIBRATION_SAMPLES;
    
    // 保存陀螺仪零偏
    gyro_offset_x = gx_avg;
    gyro_offset_y = gy_avg;
    gyro_offset_z = gz_avg;
    
    // 根据加速度计计算水平偏移角度（假设静止时Z轴朝上）
    // 加速度计测量的是重力加速度在各轴的分量
    // pitch = atan2(ay, az) * 180/PI
    // roll = atan2(-ax, sqrt(ay^2 + az^2)) * 180/PI
    float pitch_raw = atan2(ay_avg, az_avg) * (180.0f / M_PI);
    float roll_raw = atan2(-ax_avg, sqrt(ay_avg * ay_avg + az_avg * az_avg)) * (180.0f / M_PI);
    
    // 设置水平偏移（将当前姿态视为水平）
    pitch_offset = -pitch_raw;
    roll_offset = -roll_raw;
    
    // 打印校准结果
    Serial.println("📊 校准结果:");
    Serial.printf("   陀螺仪零偏: Gx=%.2f dps, Gy=%.2f dps, Gz=%.2f dps\n", 
                  gyro_offset_x, gyro_offset_y, gyro_offset_z);
    Serial.printf("   水平偏移修正: Pitch=%.2f°, Roll=%.2f°\n", pitch_offset, roll_offset);
    Serial.println("✅ IMU自动水平校准完成！");
}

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
            float roll_raw, pitch_raw, yaw_raw;
            mahony.getEulerAnglesDegrees(roll_raw, pitch_raw, yaw_raw);
            
            // 应用水平偏移修正（消除安装角度误差）
            gData.roll = roll_raw + roll_offset;
            gData.pitch = pitch_raw + pitch_offset;
            gData.yaw = yaw_raw;
            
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
    
    float left_angle[2];
    float right_angle[2];
    float currentPitch = 0.0f;
    float currentYaw = 0.0f;

    for (;;) {
        // 1. 获取最新姿态 (加锁读取)
        if (xSemaphoreTake(xImuMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            currentPitch = gData.pitch;
            currentYaw = gData.yaw;
            xSemaphoreGive(xImuMutex);
        }

        // 2. 平衡 PID 计算
        // 注意：这里 dt 固定为 0.01 (100Hz)，因为任务是定频运行的
        float pitch_error = balance_setpoint - currentPitch;
        float balance_torque = balancePID.compute(pitch_error, 0.01f);

        // 3. Yaw旋转 PID 控制
        // yaw_error: 当前yaw角度与目标角度的偏差
        float yaw_error = yaw_setpoint - currentYaw;
        // 处理角度环绕（-180~180度）
        if (yaw_error > 180.0f) yaw_error -= 360.0f;
        if (yaw_error < -180.0f) yaw_error += 360.0f;
        // 计算yaw控制输出（用于控制左右轮差速）
        float yaw_torque = yawPID.compute(yaw_error, 0.01f);

        // 4. 逆运动学解算
        // 读取当前的目标值（这些值由通信任务修改，基本类型读写是原子的，或者你也可以加锁）
        RightInverseKinematics(gData.targetX, gData.targetY, gData.targetPitch, right_angle);
        LeftInverseKinematics(gData.targetX, gData.targetY, gData.targetPitch, left_angle);
        // 5. 下发控制指令
        MultiMotor_SetTargetPos(0, left_angle[0]);
        MultiMotor_SetTargetPos(1, left_angle[1]);
        MultiMotor_SetTargetPos(2, right_angle[0]);
        MultiMotor_SetTargetPos(3, right_angle[1]);

        // 6. 轮式力矩控制（平衡 + yaw旋转）
        // yaw_torque为正时：左轮减速/右轮加速 → 向右转
        // yaw_torque为负时：左轮加速/右轮减速 → 向左转
        // MultiMotor_SetFootTorque(0, balance_torque + yaw_torque);  // 左轮
        // MultiMotor_SetFootTorque(1, -balance_torque + yaw_torque); // 右轮
        MultiMotor_SetFootTorque(0, balance_torque );  // 左轮
        MultiMotor_SetFootTorque(1, -balance_torque ); // 右轮
        // 7. 电机底层循环 (假设需要频繁调用)
        MultiMotor_ControlLoop();

        // 8. 精准延时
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
            sbus.UpdateMappedData();
            sbus.toChannels = 0;
            
            // 使用右摇杆上下控制高度
            // stick_right_y: -1.0(下) ~ 1.0(上)
            // 注意：反解坐标系中 y 值越大表示脚的位置越低（向下），所以需要反向映射
            float height_range = ConfigurationParameter.MaxHigh - ConfigurationParameter.MinLow;
            float height_center = (ConfigurationParameter.MaxHigh + ConfigurationParameter.MinLow) / 2.0f;
            gData.targetY = height_center - sbus.stick_right_y * height_range / 2.0f;  // 取反修正方向
            gData.targetY = constrain(gData.targetY, ConfigurationParameter.MinLow, ConfigurationParameter.MaxHigh);
            
            // 使用旋钮K9控制关节电机KP参数 (0.0~1.0 -> 0.0~MotorConfig.KP)
            // KP范围：0.0（最小）到 MotorConfig中设置的kp值（最大）
            for (int i = 0; i < MOTOR_COUNT; i++) {
                float kp_max = gMotors[i].kp;  // 使用MotorConfig中设置的KP作为上限
                float target_kp = sbus.knob_ch9 * kp_max;  // 0.0 ~ kp_max
                MultiMotor_SetKp(i, target_kp);
            }
            
            // CH5拨档控制脚电机：位置1时开启，其他位置关闭
            static bool foot_motors_enabled = false;
            if (sbus.switch_ch5 == 1 && !foot_motors_enabled) {
                MultiMotor_EnableAllFootMotors();
                foot_motors_enabled = true;
            } else if (sbus.switch_ch5 != 1 && foot_motors_enabled) {
                MultiMotor_DisableAllFootMotors();
                foot_motors_enabled = false;
            }
            
            // CH1右摇杆左右控制Yaw旋转
            // stick_right_x: -1.0(左) ~ 1.0(右)
            // 映射到目标yaw角度: -yaw_max_angle ~ yaw_max_angle
            yaw_setpoint = sbus.stick_right_x * yaw_max_angle;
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
            
            // ===================== 新增：电机控制命令 =====================
            // 大写命令：全局控制
            else if (c == 'E') {
                MultiMotor_EnableAllMotors();
            }
            else if (c == 'D') {
                MultiMotor_DisableAllMotors();
            }
            else if (c == 'Z') {
                MultiMotor_SetAllAbsoluteZero();
            }
        }

        // --- 定时打印姿态数据 (20Hz) ---
        if (xTaskGetTickCount() - xLastPrintTime > pdMS_TO_TICKS(50)) {
            xLastPrintTime = xTaskGetTickCount();
            
            // 读取姿态用于打印 (加锁)
            float r, p, y;
            if (xSemaphoreTake(xImuMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
                r = gData.roll;
                p = gData.pitch;
                y = gData.yaw;
                xSemaphoreGive(xImuMutex);
            } else {
                r=p=y=0; // 获取失败给个默认值
            }

            Serial.printf("[IMU] Roll:%.2f, Pitch:%.2f, Yaw:%.2f\n", r, p, y);
        }

        // --- 定时打印 SBUS 数据 (10Hz) ---
        // if (xTaskGetTickCount() - xLastSbusPrintTime > pdMS_TO_TICKS(100)) {
        //     xLastSbusPrintTime = xTaskGetTickCount();
            
        //     // Serial.printf("[SBUS RAW] ");
        //     // for (int i = 1; i <= 10; i++) {
        //     //     Serial.printf("CH%d:%4d ", i, sbus.Channel(i));
        //     // }
        //     // Serial.println();
            
        //     Serial.printf("[SBUS MAP] ");
        //     Serial.printf("RX:%.2f RY:%.2f LX:%.2f LY:%.2f | ", 
        //                  sbus.stick_right_x, sbus.stick_right_y,
        //                  sbus.stick_left_x, sbus.stick_left_y);
        //     Serial.printf("K9:%.2f K10:%.2f | ", sbus.knob_ch9, sbus.knob_ch10);
        //     Serial.printf("S5:%d S6:%d S7:%d S8:%d\n", 
        //                  sbus.switch_ch5, sbus.switch_ch6, sbus.switch_ch7, sbus.switch_ch8);
        // }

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
    
    // IMU自动水平校准（开机时执行一次）
    IMU_AutoCalibrate();
    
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














// #include <Arduino.h>
// #include "MWMotor.h"
// #include <ACAN_ESP32.h>
// #define PI 3.141592653f
// // ==================== 硬件配置 ====================
// #define CAN_BAUDRATE      1000000
// #define CAN_TX_PIN        14
// #define CAN_RX_PIN        13
// #define CAN_BUS_ID        0
// #define GEAR_RATIO        8.0f          // 你的减速比
// #define MIT_MAX_POS       12.5f         // 协议最大弧度
// #define CONTROL_PERIOD_MS 10            // 控制周期10ms（和你工程一致）

// // ==================== 斜坡/控制参数 ====================
// float g_target_pos = 0.0f;     // 输出轴目标位置(圈)
// float g_current_ramp_pos = 0.0f;// 输出轴斜坡平滑位置(圈)
// float g_vel_limit = 2.0f;      // 速度限制(圈/秒)
// float g_kp = 0.15f;           // 刚度
// float g_kd = 0.005f;           // 阻尼

// // ==================== 电机全局变量 ====================
// MW_MOTOR_DATA testMotorData;
// MW_MOTOR_ACCESS_INFO testMotor;
// uint32_t last_control_time = 0;
// uint32_t last_print = 0;
// const uint16_t PRINT_INTERVAL = 100;

// // ==================== CAN发送函数 ====================
// void MotorBusSend_test(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
//     CANMessage msg;
//     msg.id = canId;
//     msg.len = dataSize;
//     memcpy(msg.data, data, dataSize);
//     ACAN_ESP32::can.tryToSend(msg);
// }
// void MotorNotice_test(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId) {}

// // ==================== 串口指令解析 ====================
// void parseSerialCommand() {
//     if (Serial.available() > 0) {
//         String cmd = Serial.readStringUntil('\n');
//         cmd.trim();
//         if (cmd.length() == 0) return;

//         char type = cmd.charAt(0);
//         float value = cmd.substring(1).toFloat();

//         switch (type) {
//             case 'P': case 'p':
//                 g_target_pos = value;
//                 Serial.printf("✅ 输出轴目标: %.3f 圈\n", g_target_pos);
//                 break;
//             case 'K': case 'k':
//                 g_kp = value;
//                 Serial.printf("✅ KP: %.4f\n", g_kp);
//                 break;
//             case 'D': case 'd':
//                 g_kd = value;
//                 Serial.printf("✅ KD: %.4f\n", g_kd);
//                 break;
//             case 'V': case 'v':
//                 g_vel_limit = value;
//                 Serial.printf("✅ 速度限制: %.2f 圈/秒\n", g_vel_limit);
//                 break;
//             default:
//                 Serial.println("❌ 指令：P位置 KKP DKD V速度");
//                 break;
//         }
//     }
// }

// // ==================== 电机初始化 ====================
// void MIT_Test_Init_test(uint8_t nodeID) {
//     ACAN_ESP32_Settings settings(CAN_BAUDRATE);
//     settings.mTxPin = (gpio_num_t)CAN_TX_PIN;
//     settings.mRxPin = (gpio_num_t)CAN_RX_PIN;

//     if (!ACAN_ESP32::can.begin(settings)) {
//         Serial.println("CAN 初始化成功 ✅");
//     } else {
//         Serial.println("CAN 失败");
//         while (1) delay(1000);
//     }

//     // 注册电机
//     testMotor.busId       = CAN_BUS_ID;
//     testMotor.nodeId      = nodeID;
//     testMotor.motorData   = &testMotorData;
//     testMotor.sender      = MotorBusSend_test;
//     testMotor.notifier    = MotorNotice_test;
//     MWRegisterMotor(testMotor);

//     // 电机初始化指令
//     MWClearErrors          (CAN_BUS_ID, nodeID);
//     MWSetLinearCount       (CAN_BUS_ID, nodeID, 0);
//     MWSetAxisState         (CAN_BUS_ID, nodeID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
//     MWSetControllerMode    (CAN_BUS_ID, nodeID, MW_POSITION_CONTROL, MW_MIT_INPUT);

//     // 上电同步：斜坡位置=实际位置（零冲击）
//     delay(100);
//     float real_pos = testMotorData.encoderEstimates.encoderPosEstimate;
//     g_current_ramp_pos = real_pos / GEAR_RATIO;
//     g_target_pos = g_current_ramp_pos;

//     Serial.printf("电机%d初始化完成 | 平滑斜坡已启用\n", nodeID);
//     Serial.println("--- 调试指令 ---");
//     Serial.println("P0.5  目标位置(圈)");
//     Serial.println("K0.15 刚度");
//     Serial.println("D0.005阻尼");
//     Serial.println("V2.0  速度限制(圈/秒)");
// }

// // ==================== 核心：位置斜坡平滑算法（复刻你的工程） ====================
// void positionRampControl() {
//     uint32_t now = millis();
//     if (now - last_control_time >= CONTROL_PERIOD_MS) {
//         last_control_time = now;

//         // 计算最大步长（速度限制）
//         double max_step = g_vel_limit * (CONTROL_PERIOD_MS / 1000.0);
//         // 计算位置误差
//         double error = g_target_pos - g_current_ramp_pos;

//         // 斜坡平滑（和你工程完全一致）
//         if (error > max_step) {
//             g_current_ramp_pos += max_step;
//         } else if (error < -max_step) {
//             g_current_ramp_pos -= max_step;
//         } else {
//             g_current_ramp_pos = g_target_pos;
//         }
//     }
// }

// // ==================== MIT控制发送 ====================
// void MIT_Test_Run(uint8_t nodeID) {
//     // 处理CAN反馈
//     CANMessage rxMsg;
//     while (ACAN_ESP32::can.receive(rxMsg)) {
//         MWReceiver(CAN_BUS_ID, rxMsg.id, rxMsg.data);
//     }

//     // 1. 执行斜坡平滑
//     positionRampControl();

//     // 2. 单位转换：输出轴圈 → 协议要求的弧度
//     float target_rad = g_current_ramp_pos * 2 * PI;
//     // 限制在协议量程内
//     target_rad = constrain(target_rad, -MIT_MAX_POS, MIT_MAX_POS);

//     // 3. 发送MIT指令
//     MW_MIT_CTRL mitCmd;
//     memset(&mitCmd, 0, sizeof(MW_MIT_CTRL));
//     mitCmd.pos    = target_rad;
//     mitCmd.vel    = 0.0f;
//     mitCmd.kp     = g_kp;
//     mitCmd.kd     = g_kd;
//     mitCmd.torque = 0.0f;
//     MWMitControl(CAN_BUS_ID, nodeID, &mitCmd);

//     // 4. 打印调试信息
//     uint32_t now = millis();
//     if (now - last_print >= PRINT_INTERVAL) {
//         last_print = now;
//         float real_pos = testMotorData.encoderEstimates.encoderPosEstimate;
//         float real_output = real_pos / GEAR_RATIO;
//         Serial.printf("🎯 目标:%.3f | 📍 实际:%.3f | ⚡ 斜坡:%.3f\n", 
//                       g_target_pos, real_output, g_current_ramp_pos);
//     }
// }

// // ==================== 主函数 ====================
// void setup() {
//     Serial.begin(115200);
//     delay(1000);
//     MIT_Test_Init_test(1);
// }

// void loop() {
//     parseSerialCommand();
//     MIT_Test_Run(1);
//     delay(10);
// }










