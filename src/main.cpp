#include <Arduino.h>
#include <ACAN_ESP32.h>
#include "MWMotor.h"

// ===================== 全局结构体与变量 =====================
MW_MOTOR_DATA MWtestData;
MW_MOTOR_ACCESS_INFO MWtest;

#define CAN_TX_PIN     14
#define CAN_RX_PIN     13
#define MOTOR_ID       3
#define CAN_BUS_ID     0
const uint32_t CAN_BAUDRATE = 1000000;

// ===================== 减速比与平滑配置 =====================
const double GEAR_RATIO = 8.0; 
double current_ramp_pos = 0.0;    // 当前斜坡指令位置 (输出轴单位)
double VEL_LIMIT = 0.5;           // 速度上限：0.5圈/秒 (输出轴)

// 控制参数
double out_target_pos = 0.0; 
double test_kp = 0.5;        
double test_kd = 0.01;       
double test_torque = 0.0;    

// 正弦波参数
bool sine_enabled = false;
double sine_amplitude = 0.5; 
double sine_frequency = 0.5; 

const uint32_t CONTROL_PERIOD = 2; // 500Hz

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
        if (input.startsWith("V")) { VEL_LIMIT = input.substring(1).toFloat(); } // 新增：设置速度上限
        if (input.startsWith("K")) test_kp = input.substring(1).toFloat();
        if (input.startsWith("D")) test_kd = input.substring(1).toFloat();
        if (input.startsWith("A")) sine_amplitude = input.substring(1).toFloat();
        if (input.startsWith("F")) sine_frequency = input.substring(1).toFloat();
        if (input == "S1") { sine_enabled = true; }
        if (input == "S0") { sine_enabled = false; }

        Serial.printf("\n[SET] Mode:%s | Target:%.2f | V_Lim:%.2f r/s | Kp:%.2f\n", 
                      sine_enabled ? "SINE" : "STATIC", out_target_pos, VEL_LIMIT, test_kp);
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

    // 初始化斜坡起点为当前位置
    current_ramp_pos = 0.0;

    Serial.println(">>> Ramp Control Mode Active <<<");
    Serial.println("V<速度> : 设置速度上限 (圈/秒)");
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

        // 1. 确定最终目标
        if (sine_enabled) {
            double t = now / 1000.0;
            out_target_pos = sine_amplitude * sin(2.0 * PI * sine_frequency * t);
        }

        // 2. 【核心：斜坡平滑逻辑】
        // 计算当前周期允许的最大位移 delta = 速度 * 时间
        double max_step = VEL_LIMIT * (CONTROL_PERIOD / 1000.0); 
        double error = out_target_pos - current_ramp_pos;

        if (error > max_step) {
            current_ramp_pos += max_step;
        } else if (error < -max_step) {
            current_ramp_pos -= max_step;
        } else {
            current_ramp_pos = out_target_pos; // 足够接近，直接到达
        }

        // 3. 转换为电机端指令
        double motor_target_pos = current_ramp_pos * GEAR_RATIO;

        // 4. 状态维护
        if (MWtestData.heartBeat.currentState != MW_AXIS_STATE_CLOSED_LOOP_CONTROL) {
            static uint32_t lastRetry = 0;
            if (now - lastRetry >= 1000) {
                lastRetry = now;
                MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
            }
        }

        // 5. 发送控制指令
        MW_MIT_CTRL mitCmd;
        memset(&mitCmd, 0, sizeof(MW_MIT_CTRL));
        mitCmd.pos    = motor_target_pos; 
        mitCmd.vel    = 0.0;
        mitCmd.kp     = test_kp;          
        mitCmd.kd     = test_kd;
        mitCmd.torque = test_torque;
        MWMitControl(CAN_BUS_ID, MOTOR_ID, &mitCmd);

        // 6. 打印
        static uint32_t lastPrint = 0;
        if (now - lastPrint >= 100) {
            lastPrint = now;
            double out_actual_pos = MWtestData.encoderEstimates.encoderPosEstimate / GEAR_RATIO;
            Serial.printf("[RAMP] Step:%.3f | Tar:%.2f | Act:%.2f | Err:%.3f\n",
                          current_ramp_pos, out_target_pos, out_actual_pos, out_target_pos - out_actual_pos);
        }
    }
}