#include <Arduino.h>
#include <ACAN_ESP32.h>
#include "MWMotor.h"

// ===================== 硬件引脚定义 =====================
#define CAN_TX_PIN     14   // ESP32 CAN TX
#define CAN_RX_PIN     13   // ESP32 CAN RX
#define MOTOR_ID       3    // 电机节点 ID
#define CAN_BUS_ID     0    // 总线 ID
const uint32_t CAN_BAUDRATE = 1000000; // 1Mbps

// ===================== 机械参数 =====================
const double GEAR_RATIO = 8.0; // 减速比：电机转 8 圈 = 输出轴转 1 圈

// ===================== 控制参数 =====================
double current_ramp_pos = 0.0;    // 当前斜坡指令位置 (输出轴单位：圈)
double VEL_LIMIT = 1.5;           // 速度上限 (输出轴单位：圈/秒)
double out_target_pos = 0.0;      // 最终目标位置 (输出轴单位：圈)

// PID 参数 (MIT 模式)
double test_kp = 0.8;        
double test_kd = 0.02;       
double test_torque_ff = 0.0;    // 【新增】前馈力矩 (Feedforward Torque)

// 正弦波参数
bool sine_enabled = false;
double sine_amplitude = 0.5; 
double sine_frequency = 0.5; 

// 时间配置
const uint32_t CONTROL_PERIOD_MS = 2;   // 控制频率 500Hz
const uint32_t READ_POS_PERIOD_MS = 10; // 位置读取频率 100Hz
const uint32_t READ_TRQ_PERIOD_MS = 20; // 【新增】扭矩读取频率 50Hz (扭矩变化快，但不需要像位置那么高)
const uint32_t PRINT_PERIOD_MS = 100;   // 串口打印频率 10Hz

// ===================== 全局变量 =====================
MW_MOTOR_DATA MWtestData;
MW_MOTOR_ACCESS_INFO MWtest;

// 【新增】用于缓存最新扭矩数据的变量，防止打印时读到旧数据
MW_TORQUES latestTorqueData = {0.0, 0.0};

// ===================== 底层驱动回调 =====================

void MotorBusSend(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
    CANMessage msg;
    msg.id = canId;
    msg.len = dataSize;
    if (dataSize > 8) dataSize = 8;
    memcpy(msg.data, data, dataSize);
    
    if (!ACAN_ESP32::can.tryToSend(msg)) {
        // Serial.println("CAN TX Buffer Full!"); 
    }
}

void MotorNotice(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId) {
    // 【优化】当收到扭矩回复 (0x01C) 时，立即更新缓存
    if (cmdId == MW_GET_TORQUES_CMD) {
        latestTorqueData = MWtestData.torques;
    }
}

// ===================== 串口交互逻辑 =====================
void handleSerial() {
    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        input.trim();

        if (input.length() == 0) return;

        if (input.startsWith("P")) { 
            out_target_pos = input.substring(1).toFloat(); 
            sine_enabled = false; 
            Serial.printf("[CMD] Set Target Pos: %.2f revs\n", out_target_pos);
        }
        else if (input.startsWith("V")) { 
            VEL_LIMIT = input.substring(1).toFloat(); 
            Serial.printf("[CMD] Set Vel Limit: %.2f rev/s\n", VEL_LIMIT);
        }
        else if (input.startsWith("K")) { 
            test_kp = input.substring(1).toFloat(); 
            Serial.printf("[CMD] Set Kp: %.2f\n", test_kp);
        }
        else if (input.startsWith("D")) { 
            test_kd = input.substring(1).toFloat(); 
            Serial.printf("[CMD] Set Kd: %.2f\n", test_kd);
        }
        // 【新增】设置前馈力矩命令 T<val>
        else if (input.startsWith("T")) { 
            test_torque_ff = input.substring(1).toFloat(); 
            Serial.printf("[CMD] Set Feedforward Torque: %.3f Nm\n", test_torque_ff);
        }
        else if (input.startsWith("A")) { 
            sine_amplitude = input.substring(1).toFloat(); 
            Serial.printf("[CMD] Set Sine Amp: %.2f\n", sine_amplitude);
        }
        else if (input.startsWith("F")) { 
            sine_frequency = input.substring(1).toFloat(); 
            Serial.printf("[CMD] Set Sine Freq: %.2f Hz\n", sine_frequency);
        }
        else if (input == "S1") { 
            sine_enabled = true; 
            Serial.println("[CMD] Sine Wave ENABLED");
        }
        else if (input == "S0") { 
            sine_enabled = false; 
            Serial.println("[CMD] Sine Wave DISABLED");
        }
        else if (input == "HELP") {
            Serial.println("\n--- Commands ---");
            Serial.println("P<val> : Set Target Position (revs)");
            Serial.println("V<val> : Set Velocity Limit (revs/s)");
            Serial.println("K<val> : Set Kp");
            Serial.println("D<val> : Set Kd");
            Serial.println("T<val> : Set Feedforward Torque (Nm)");
            Serial.println("S1/S0  : Enable/Disable Sine Wave");
            Serial.println("----------------\n");
        }
    }
}

// ===================== 初始化 =====================
void setup() {
    Serial.begin(115200);
    while (!Serial) delay(10);
    
    delay(1000);
    Serial.println(">>> ESP32 Motor Control System (With Torque Monitor) <<<");

    // 1. 初始化 CAN 总线
    ACAN_ESP32_Settings settings(CAN_BAUDRATE);
    settings.mTxPin = (gpio_num_t)CAN_TX_PIN;
    settings.mRxPin = (gpio_num_t)CAN_RX_PIN;
    uint32_t errorCode = ACAN_ESP32::can.begin(settings);
    if (errorCode) {
        Serial.printf("CAN Init Failed! Error Code: %lu\n", errorCode);
        while (1) delay(1000);
    }
    Serial.printf("CAN Bus Initialized at %lu bps\n", CAN_BAUDRATE);

    // 2. 注册电机信息
    MWtest.busId = CAN_BUS_ID;
    MWtest.nodeId = MOTOR_ID;
    MWtest.motorData = &MWtestData;
    MWtest.sender = MotorBusSend;
    MWtest.notifier = MotorNotice;
    
    if (MWRegisterMotor(MWtest) != MW_ERROR_SUCCESS) {
        Serial.println("Motor Registration Failed!");
    } else {
        Serial.println("Motor Registered Successfully.");
    }

    // 3. 电机初始化配置
    delay(200);
    MWClearErrors(CAN_BUS_ID, MOTOR_ID);
    delay(50);
    MWSetLinearCount(CAN_BUS_ID, MOTOR_ID, 0); 
    delay(50);
    MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
    delay(50);
    MWSetControllerMode(CAN_BUS_ID, MOTOR_ID, MW_POSITION_CONTROL, MW_MIT_INPUT);
    delay(50);

    current_ramp_pos = 0.0;

    Serial.println(">>> System Ready <<<");
    Serial.println("Type 'HELP' for commands. Try 'T0.5' to apply 0.5Nm torque.");
}

// ===================== 主循环 =====================
void loop() {
    // 1. 【最高优先级】处理 CAN 接收
    CANMessage rxMsg;
    while (ACAN_ESP32::can.receive(rxMsg)) {
        MWReceiver(CAN_BUS_ID, rxMsg.id, rxMsg.data);
    }

    handleSerial();
    uint32_t now = millis();

    // ---------------------------------------------------------
    // 任务 A: 运动控制循环 (500Hz)
    // ---------------------------------------------------------
    static uint32_t lastControlTime = 0;
    if (now - lastControlTime >= CONTROL_PERIOD_MS) {
        lastControlTime = now;

        // A1. 计算目标位置
        if (sine_enabled) {
            double t = now / 1000.0;
            out_target_pos = sine_amplitude * sin(2.0 * PI * sine_frequency * t);
        }

        // A2. 斜坡平滑
        double max_step = VEL_LIMIT * (CONTROL_PERIOD_MS / 1000.0); 
        double error = out_target_pos - current_ramp_pos;

        if (error > max_step) current_ramp_pos += max_step;
        else if (error < -max_step) current_ramp_pos -= max_step;
        else current_ramp_pos = out_target_pos;

        // A3. 转换为电机轴目标位置
        double motor_target_pos = current_ramp_pos * GEAR_RATIO;

        // A4. 状态守护
        if (MWtestData.heartBeat.currentState != MW_AXIS_STATE_CLOSED_LOOP_CONTROL) {
            static uint32_t lastRetry = 0;
            if (now - lastRetry >= 500) {
                lastRetry = now;
                MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
            }
        }

        // A5. 发送 MIT 控制指令 (包含前馈力矩)
        MW_MIT_CTRL mitCmd;
        memset(&mitCmd, 0, sizeof(MW_MIT_CTRL));
        mitCmd.pos    = (float)motor_target_pos; 
        mitCmd.vel    = 0.0f; 
        mitCmd.kp     = (float)test_kp;          
        mitCmd.kd     = (float)test_kd;
        mitCmd.torque = (float)test_torque_ff; // 【关键】填入前馈力矩
        
        MWMitControl(CAN_BUS_ID, MOTOR_ID, &mitCmd);
    }

    // ---------------------------------------------------------
    // 任务 B: 位置数据读取 (100Hz)
    // ---------------------------------------------------------
    static uint32_t lastPosReadTime = 0;
    if (now - lastPosReadTime >= READ_POS_PERIOD_MS) {
        lastPosReadTime = now;
        MWGetEncoderEstimates(CAN_BUS_ID, MOTOR_ID);
    }

    // ---------------------------------------------------------
    // 任务 C: 【新增】扭矩数据读取 (50Hz)
    // ---------------------------------------------------------
    static uint32_t lastTrqReadTime = 0;
    if (now - lastTrqReadTime >= READ_TRQ_PERIOD_MS) {
        lastTrqReadTime = now;
        // 主动请求扭矩数据 (CMD 0x01C)
        // 回复会通过 MotorNotice 回调更新到 latestTorqueData
        MWGetTorques(CAN_BUS_ID, MOTOR_ID);
    }

    // ---------------------------------------------------------
    // 任务 D: 监控打印 (10Hz) - 包含扭矩信息
    // ---------------------------------------------------------
    static uint32_t lastPrintTime = 0;
    if (now - lastPrintTime >= PRINT_PERIOD_MS) {
        lastPrintTime = now;

        // 获取位置数据
        float motor_pos_raw = MWtestData.encoderEstimates.encoderPosEstimate;
        float motor_vel_raw = MWtestData.encoderEstimates.encoderVelEstimate;
        double out_actual_pos = (double)motor_pos_raw / GEAR_RATIO;
        double out_actual_vel = (double)motor_vel_raw / GEAR_RATIO;
        double pos_error = out_target_pos - out_actual_pos;

        // 【新增】获取扭矩数据 (使用缓存的最新值)
        float trq_setpoint = latestTorqueData.torqueSetpoint; // 控制器内部的目标力矩 (包含 PD 计算结果 + 前馈)
        float trq_measured = latestTorqueData.torque;         // 电机实际输出的力矩 (基于电流估算)

        // 打印格式升级：
        // [MON] Pos: 目标/实际/误差 | Vel: 速度 | Trq: 设定/实际 (Nm) | St: 状态
        Serial.printf("[MON] P:%.3f/%.3f(%.3f) V:%.2f | Trq:%.3f/%.3f Nm | St:%d\n", 
                      out_target_pos, 
                      out_actual_pos, 
                      pos_error,
                      out_actual_vel,
                      trq_setpoint,
                      trq_measured,
                      MWtestData.heartBeat.currentState);
        
        // 简单的过载提示
        if (abs(trq_measured) > 5.0) { 
             Serial.println("WARNING: High Torque Detected!");
        }
    }
}