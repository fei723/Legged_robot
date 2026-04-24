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
const double POS_SCALE_ERROR = 0.7853978825673086;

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
        // 1. 确定最终目标 (正弦波也是真实值)
        if (sine_enabled) {
            double t = now / 1000.0;
            out_target_pos = sine_amplitude * sin(2.0 * PI * sine_frequency * t);
        }
        // 2. 斜坡平滑 (基于真实值计算)
        double max_step = VEL_LIMIT * (CONTROL_PERIOD / 1000.0); 
        double error = out_target_pos - current_ramp_pos;
        if (error > max_step) current_ramp_pos += max_step;
        else if (error < -max_step) current_ramp_pos -= max_step;
        else current_ramp_pos = out_target_pos;
        // 3. 【核心修正点】转换为电机端指令
        // 步骤 A: 输出轴 -> 真实电机轴 (* GearRatio)
        double real_motor_pos = current_ramp_pos * GEAR_RATIO;
        
        // 步骤 B: 真实电机轴 -> 协议所需数值 (* ProtocolScaleFactor)
        // 这里应用你的 0.785 系数
        double motor_target_pos = real_motor_pos * POS_SCALE_ERROR;
        // 4. 状态维护 ...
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
        mitCmd.pos    = (float)motor_target_pos; // 发送修正后的值
        mitCmd.vel    = 0.0;
        mitCmd.kp     = (float)test_kp;          
        mitCmd.kd     = (float)test_kd;
        mitCmd.torque = (float)test_torque;
        MWMitControl(CAN_BUS_ID, MOTOR_ID, &mitCmd);
        // 6. 打印监控 (显示真实值)
        static uint32_t lastPrint = 0;
        if (now - lastPrint >= 100) {
            lastPrint = now;
            float raw_motor = MWtestData.encoderEstimates.encoderPosEstimate;
            // 读取端通常不需要修正系数，除非反馈本身也有错。
            // 假设反馈是真实的电机圈数：
            double actual_out = raw_motor / GEAR_RATIO; 
            
            Serial.printf("[MON] Tar:%.3f | Act:%.3f | Err:%.4f | RawMot:%.3f\n",
                          out_target_pos, actual_out, out_target_pos - actual_out, raw_motor);
        }
    }
}