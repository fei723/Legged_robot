#include <Arduino.h>
#include <ACAN_ESP32.h>
#include "MWMotor.h"

// ===================== 全局结构体与变量 =====================
MW_MOTOR_DATA MWtestData;
MW_MOTOR_ACCESS_INFO MWtest;

// 硬件配置
#define CAN_TX_PIN     14
#define CAN_RX_PIN     13
#define MOTOR_ID       3
#define CAN_BUS_ID     0
const uint32_t CAN_BAUDRATE = 1000000;

// ===================== 减速比配置 =====================
const double GEAR_RATIO = 8.0; // 减速比 8:1

// 控制参数 (以下参数均以“输出轴”为单位)
double out_target_pos = 0.0;   // 输出轴目标位置 (圈)
double test_kp = 0.5;          // 针对输出轴的增益 (因减速比存在，可能需要比之前略大)
double test_kd = 0.01;         // 阻尼
double test_torque = 0.0;      // 附加力矩

// 正弦波参数 (以“输出轴”为单位)
bool sine_enabled = false;
double sine_amplitude = 0.5;   // 输出轴摆动 0.5 圈
double sine_frequency = 0.5;   // 频率 (Hz)

// 控制周期 (ms)
const uint32_t CONTROL_PERIOD = 2; 

// ===================== 官方接口函数 =====================
void MotorBusSend(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
    CANMessage msg;
    msg.id = canId;
    msg.len = dataSize;
    memcpy(msg.data, data, dataSize);
    ACAN_ESP32::can.tryToSend(msg);
}

void MotorNotice(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId) {}

// ===================== 串口交互逻辑 =====================
void handleSerial() {
    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        input.trim();

        if (input.startsWith("P")) { out_target_pos = input.substring(1).toFloat(); sine_enabled = false; }
        if (input.startsWith("K")) test_kp = input.substring(1).toFloat();
        if (input.startsWith("D")) test_kd = input.substring(1).toFloat();
        if (input.startsWith("A")) sine_amplitude = input.substring(1).toFloat();
        if (input.startsWith("F")) sine_frequency = input.substring(1).toFloat();
        if (input == "S1") { sine_enabled = true; }
        if (input == "S0") { sine_enabled = false; }

        Serial.printf("\n[SET] Mode:%s | OutP_Set:%.3f | Kp:%.3f\n", 
                      sine_enabled ? "SINE" : "STATIC", out_target_pos, test_kp);
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    ACAN_ESP32_Settings settings(CAN_BAUDRATE);
    settings.mTxPin = (gpio_num_t)CAN_TX_PIN;
    settings.mRxPin = (gpio_num_t)CAN_RX_PIN;
    ACAN_ESP32::can.begin(settings);

    MWtest.busId = CAN_BUS_ID;
    MWtest.nodeId = MOTOR_ID;
    MWtest.motorData = &MWtestData;
    MWtest.sender = MotorBusSend;
    MWtest.notifier = MotorNotice;
    MWRegisterMotor(MWtest);

    MWClearErrors(CAN_BUS_ID, MOTOR_ID);
    MWSetLinearCount(CAN_BUS_ID, MOTOR_ID, 0); 
    MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
    MWSetControllerMode(CAN_BUS_ID, MOTOR_ID, MW_POSITION_CONTROL, MW_MIT_INPUT);

    Serial.println(">>> 8:1 Gear Ratio Mode Active <<<");
}

void loop() {
    CANMessage rxMsg;
    while (ACAN_ESP32::can.receive(rxMsg)) {
        MWReceiver(CAN_BUS_ID, rxMsg.id, rxMsg.data);
    }

    handleSerial();

    static uint32_t lastTask = 0;
    uint32_t now = millis();
    
    if (now - lastTask >= CONTROL_PERIOD) {
        lastTask = now;

        // 1. 计算输出轴目标
        if (sine_enabled) {
            double t = now / 1000.0;
            out_target_pos = sine_amplitude * sin(2.0 * PI * sine_frequency * t);
        }

        // 2. 将输出轴位置转换为电机端位置发送给驱动器
        double motor_target_pos = out_target_pos * GEAR_RATIO;

        // 3. 维护闭环状态
        if (MWtestData.heartBeat.currentState != MW_AXIS_STATE_CLOSED_LOOP_CONTROL) {
            static uint32_t lastRetry = 0;
            if (now - lastRetry >= 1000) {
                lastRetry = now;
                MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
            }
        }

        // 4. 发送控制指令
        MW_MIT_CTRL mitCmd;
        memset(&mitCmd, 0, sizeof(MW_MIT_CTRL));
        mitCmd.pos    = motor_target_pos; // 发送缩放后的位置
        mitCmd.vel    = 0.0;
        mitCmd.kp     = test_kp;          
        mitCmd.kd     = test_kd;
        mitCmd.torque = test_torque;
        MWMitControl(CAN_BUS_ID, MOTOR_ID, &mitCmd);

        // 5. 转换反馈值并打印
        static uint32_t lastPrint = 0;
        if (now - lastPrint >= 100) {
            lastPrint = now;
            // 获取电机端真实位置，除以减速比还原为输出轴位置
            double out_actual_pos = MWtestData.encoderEstimates.encoderPosEstimate / GEAR_RATIO;
            
            Serial.printf("[GEAR 8:1] Target:%.3f r | Actual:%.3f r | Err:%.3f\n",
                          out_target_pos, 
                          out_actual_pos,
                          out_target_pos - out_actual_pos);
        }
    }
}