#include <Arduino.h>
#include <ACAN_ESP32.h>
#include "MWMotor.h"

// ===================== 硬件引脚定义 =====================
#define CAN_TX_PIN     14   // ESP32 CAN TX
#define CAN_RX_PIN     13   // ESP32 CAN RX
#define MOTOR_ID       3    // 电机节点 ID (请根据实际修改)
#define CAN_BUS_ID     0    // 总线 ID
const uint32_t CAN_BAUDRATE = 1000000; // 1Mbps

// ===================== 机械参数 =====================
const double GEAR_RATIO = 8.0;          // 减速比：电机 8 圈 = 输出轴 1 圈
const double POS_SCALE_ERROR = 1.27324; // 比例修正系数 (仅用于发送端补偿)

// ===================== 控制参数 =====================
double current_ramp_pos = 0.0;    // 当前斜坡指令位置 (输出轴单位：圈)
double VEL_LIMIT = 2.0;           // 速度上限 (输出轴单位：圈/秒)
double out_target_pos = 0.0;      // 最终目标位置 (输出轴单位：圈)

// PID 参数 (MIT 模式)
double test_kp = 0.5;        
double test_kd = 0.01;       
double test_torque_ff = 0.0;    // 前馈力矩

// 正弦波参数
bool sine_enabled = false;
double sine_amplitude = 0.5; 
double sine_frequency = 0.5; 

// 时间配置
const uint32_t CONTROL_PERIOD_MS = 2;   // 控制频率 500Hz
const uint32_t READ_POS_PERIOD_MS = 10; // 位置读取频率 100Hz
const uint32_t READ_TRQ_PERIOD_MS = 20; // 扭矩读取频率 50Hz
const uint32_t PRINT_PERIOD_MS = 100;   // 串口打印频率 10Hz

// ===================== 全局变量 =====================
MW_MOTOR_DATA MWtestData;
MW_MOTOR_ACCESS_INFO MWtest;

// 缓存最新扭矩数据
MW_TORQUES latestTorqueData = {0.0, 0.0};

// 缓存最新编码器原始数据 (用于调试显示)
struct {
    float pos;
    float vel;
    bool updated;
} lastEncRaw = {0.0, 0.0, false};

// ===================== 底层驱动回调 =====================

void MotorBusSend(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
    CANMessage msg;
    msg.id = canId;
    msg.len = dataSize;
    if (dataSize > 8) dataSize = 8;
    memcpy(msg.data, data, dataSize);
    
    if (!ACAN_ESP32::can.tryToSend(msg)) {
        // Serial.println("CAN TX Full"); 
    }
}

void MotorNotice(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId) {
    // 1. 处理扭矩回复 (0x01C)
    if (cmdId == MW_GET_TORQUES_CMD) {
        latestTorqueData = MWtestData.torques;
    }
    
    // 2. 处理编码器估计回复 (0x009)
    if (cmdId == MW_GET_ENCODER_ESTIMATES_CMD) {
        // 保存原始值供打印使用
        lastEncRaw.pos = MWtestData.encoderEstimates.encoderPosEstimate;
        lastEncRaw.vel = MWtestData.encoderEstimates.encoderVelEstimate;
        lastEncRaw.updated = true;
    }
}

// ===================== 串口交互逻辑 =====================
void handleSerial() {
    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        if (input.length() == 0) return;

        if (input.startsWith("P")) { 
            // 【重要】设置目标为输出轴圈数
            // 同时同步当前斜坡起点，防止突变
            float motor_pos_raw = MWtestData.encoderEstimates.encoderPosEstimate;
            // 计算当前的实际输出轴位置 (仅除以减速比)
            double current_physical_out_pos = (double)motor_pos_raw / GEAR_RATIO;
            
            current_ramp_pos = current_physical_out_pos;
            out_target_pos = input.substring(1).toFloat(); 
            
            sine_enabled = false; 
            Serial.printf("[CMD] Target Set: %.4f revs (Output Shaft)\n", out_target_pos);
        }
        else if (input.startsWith("V")) { 
            VEL_LIMIT = input.substring(1).toFloat(); 
            Serial.printf("[CMD] Vel Limit: %.2f rev/s (Output)\n", VEL_LIMIT); 
        }
        else if (input.startsWith("K")) { 
            test_kp = input.substring(1).toFloat(); 
            Serial.printf("[CMD] Kp: %.2f\n", test_kp); 
        }
        else if (input.startsWith("D")) { 
            test_kd = input.substring(1).toFloat(); 
            Serial.printf("[CMD] Kd: %.2f\n", test_kd); 
        }
        else if (input.startsWith("T")) { 
            test_torque_ff = input.substring(1).toFloat(); 
            Serial.printf("[CMD] FF Torque: %.3f Nm\n", test_torque_ff); 
        }
        else if (input.startsWith("A")) { 
            sine_amplitude = input.substring(1).toFloat(); 
            Serial.printf("[CMD] Sine Amp: %.2f\n", sine_amplitude); 
        }
        else if (input.startsWith("F")) { 
            sine_frequency = input.substring(1).toFloat(); 
            Serial.printf("[CMD] Sine Freq: %.2f Hz\n", sine_frequency); 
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
            Serial.println("P<val> : Set Target Pos (Output Shaft Revs)");
            Serial.println("V<val> : Set Velocity Limit (Output Shaft Revs/s)");
            Serial.println("K/D    : Set PID gains");
            Serial.println("T<val> : Set Feedforward Torque (Nm)");
            Serial.println("S1/S0  : Toggle Sine Wave");
            Serial.println("----------------\n");
        }
    }
}

// ===================== 初始化 =====================
void setup() {
    Serial.begin(115200);
    while (!Serial) delay(10);
    delay(1000);
    
    Serial.println(">>> ESP32 Motor Control System (Final Version) <<<");
    Serial.printf("Config: GearRatio=%.1f, ScaleError=%.5f\n", GEAR_RATIO, POS_SCALE_ERROR);

    // 1. CAN Init
    ACAN_ESP32_Settings settings(CAN_BAUDRATE);
    settings.mTxPin = (gpio_num_t)CAN_TX_PIN;
    settings.mRxPin = (gpio_num_t)CAN_RX_PIN;
    
    uint32_t errorCode = ACAN_ESP32::can.begin(settings);
    if (errorCode) {
        Serial.printf("CAN Init Failed! Error: %lu\n", errorCode);
        while (1) delay(1000);
    }
    Serial.println("CAN Bus OK.");

    // 2. Register Motor
    MWtest.busId = CAN_BUS_ID;
    MWtest.nodeId = MOTOR_ID;
    MWtest.motorData = &MWtestData;
    MWtest.sender = MotorBusSend;
    MWtest.notifier = MotorNotice;
    
    if (MWRegisterMotor(MWtest) != MW_ERROR_SUCCESS) {
        Serial.println("Motor Registration Failed!");
        while(1) delay(1000);
    }
    Serial.println("Motor Registered.");

    // 3. Config Motor State
    delay(200);
    MWClearErrors(CAN_BUS_ID, MOTOR_ID);
    MWSetLinearCount(CAN_BUS_ID, MOTOR_ID, 0); 
    MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
    MWSetControllerMode(CAN_BUS_ID, MOTOR_ID, MW_POSITION_CONTROL, MW_MIT_INPUT);
    delay(100);

    // 初始同步：读取一次位置作为起点
    MWGetEncoderEstimates(CAN_BUS_ID, MOTOR_ID);
    delay(50);
    float init_raw = MWtestData.encoderEstimates.encoderPosEstimate;
    current_ramp_pos = init_raw / GEAR_RATIO;
    out_target_pos = current_ramp_pos;

    Serial.println(">>> System Ready. Type 'P1' to move 1 rev (Output). <<<");
}

// ===================== 主循环 =====================
void loop() {
    // 1. CAN Receive (必须高频调用)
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

        // A1. 计算目标位置 (支持正弦波)
        if (sine_enabled) {
            double t = now / 1000.0;
            out_target_pos = sine_amplitude * sin(2.0 * PI * sine_frequency * t);
        }

        // A2. 斜坡平滑 (限制输出轴速度)
        double max_step = VEL_LIMIT * (CONTROL_PERIOD_MS / 1000.0); 
        double error = out_target_pos - current_ramp_pos;

        if (error > max_step) current_ramp_pos += max_step;
        else if (error < -max_step) current_ramp_pos -= max_step;
        else current_ramp_pos = out_target_pos;

        // A3. 转换为电机轴目标位置
        // 公式：目标输出圈 * 减速比 / 比例修正系数
        double motor_target_pos = (current_ramp_pos * GEAR_RATIO) / POS_SCALE_ERROR;

        // A4. 状态守护
        if (MWtestData.heartBeat.currentState != MW_AXIS_STATE_CLOSED_LOOP_CONTROL) {
            static uint32_t lastRetry = 0;
            if (now - lastRetry >= 500) {
                lastRetry = now;
                MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
            }
        }

        // A5. 发送 MIT 控制指令
        MW_MIT_CTRL mitCmd;
        memset(&mitCmd, 0, sizeof(MW_MIT_CTRL));
        mitCmd.pos    = (float)motor_target_pos; 
        mitCmd.vel    = 0.0f; 
        mitCmd.kp     = (float)test_kp;          
        mitCmd.kd     = (float)test_kd;
        mitCmd.torque = (float)test_torque_ff; 
        
        MWMitControl(CAN_BUS_ID, MOTOR_ID, &mitCmd);
    }

    // ---------------------------------------------------------
    // 任务 B: 请求位置数据 (100Hz) -> 触发 0x009
    // ---------------------------------------------------------
    static uint32_t lastPosReadTime = 0;
    if (now - lastPosReadTime >= READ_POS_PERIOD_MS) {
        lastPosReadTime = now;
        MWGetEncoderEstimates(CAN_BUS_ID, MOTOR_ID);
    }

    // ---------------------------------------------------------
    // 任务 C: 请求扭矩数据 (50Hz)
    // ---------------------------------------------------------
    static uint32_t lastTrqReadTime = 0;
    if (now - lastTrqReadTime >= READ_TRQ_PERIOD_MS) {
        lastTrqReadTime = now;
        MWGetTorques(CAN_BUS_ID, MOTOR_ID);
    }

    // ---------------------------------------------------------
    // 任务 D: 监控打印 (10Hz)
    // ---------------------------------------------------------
    static uint32_t lastPrintTime = 0;
    if (now - lastPrintTime >= PRINT_PERIOD_MS) {
        lastPrintTime = now;

        // 1. 获取原始数据 (电机轴单位)
        float motor_pos_raw = MWtestData.encoderEstimates.encoderPosEstimate;
        float motor_vel_raw = MWtestData.encoderEstimates.encoderVelEstimate;
        
        // 2. 计算实际输出轴数据
        // 【关键逻辑】根据实测：接收端 RawPos 已经是准确的电机圈数，只需除以减速比
        double out_actual_pos = (double)motor_pos_raw / GEAR_RATIO;
        double out_actual_vel = (double)motor_vel_raw / GEAR_RATIO;
        
        double pos_error = out_target_pos - out_actual_pos;

        // 3. 获取扭矩数据
        float trq_setpoint = latestTorqueData.torqueSetpoint;
        float trq_measured = latestTorqueData.torque;

        // --- 打印区块 1: 核心监控 (输出轴视角) ---
        Serial.printf("[MON] OutShaft | Target:%.4f Actual:%.4f Err:%.4f Revs\n", 
                      out_target_pos, out_actual_pos, pos_error);
        
        Serial.printf("        Vel:%.3f Rev/s | Trq(Set/Act):%.3f/%.3f Nm | State:%d\n", 
                      out_actual_vel, trq_setpoint, trq_measured, MWtestData.heartBeat.currentState);

        // --- 打印区块 2: 原始数据详情 (0x009 解析) ---
        if (lastEncRaw.updated) {
            // 显示原始值和经过减速比换算后的值
            double calc_out_from_raw = (double)lastEncRaw.pos / GEAR_RATIO;
            
            Serial.printf("    [RAW 0x009] MotorAxis_RawPos: %.5f Revs\n", lastEncRaw.pos);
            Serial.printf("                -> After GearRatio(/%.1f): %.5f Revs (Output)\n", 
                          GEAR_RATIO, calc_out_from_raw);
            
            lastEncRaw.updated = false; // 重置标志
        } else {
            Serial.println("    [RAW 0x009] Waiting for new packet...");
        }
        
        Serial.println("------------------------------------------------------------------");
    }
}