#include <Arduino.h>
#include <ACAN_ESP32.h>
#include "MWMotor.h"

// ===================== 全局结构体 =====================
MW_MOTOR_DATA MWtestData;
MW_MOTOR_ACCESS_INFO MWtest;

// ===================== 硬件配置 =====================
#define CAN_TX_PIN     14
#define CAN_RX_PIN     13
#define MOTOR_ID       3
#define CAN_BUS_ID     0
const uint32_t CAN_BAUDRATE = 1000000;

// 测试参数 —— 全部从 0 开始，保守测试
double test_target_pos = 0.0;
double test_kp = 0.0;
double test_kd = 0.0;
double test_torque = 0.0;

// 软斜坡：当前实际发送的目标位置
double current_cmd_pos = 0.0;

// ===================== 官方接口函数 =====================
void MotorBusSend(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
    CANMessage msg;
    msg.id = canId;
    msg.len = dataSize;
    memcpy(msg.data, data, dataSize);
    ACAN_ESP32::can.tryToSend(msg);
}

void MotorNotice(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId) {}

// ===================== 串口指令 =====================
void handleSerial() {
    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        if (input.startsWith("P")) test_target_pos = input.substring(1).toFloat();
        if (input.startsWith("K")) test_kp = input.substring(1).toFloat();
        if (input.startsWith("D")) test_kd = input.substring(1).toFloat();
        if (input.startsWith("T")) test_torque = input.substring(1).toFloat();
        Serial.printf("\n[DEBUG] Target P:%.4f K:%.1f D:%.1f T:%.4f\n", test_target_pos, test_kp, test_kd, test_torque);
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    // CAN 初始化
    ACAN_ESP32_Settings settings(CAN_BAUDRATE);
    settings.mTxPin = (gpio_num_t)CAN_TX_PIN;
    settings.mRxPin = (gpio_num_t)CAN_RX_PIN;
    ACAN_ESP32::can.begin(settings);

    // 登记电机
    MWtest.busId = CAN_BUS_ID;
    MWtest.nodeId = MOTOR_ID;
    MWtest.motorData = &MWtestData;
    MWtest.sender = MotorBusSend;
    MWtest.notifier = MotorNotice;
    MWRegisterMotor(MWtest);

    // 初始化序列
    MWClearErrors(CAN_BUS_ID, MOTOR_ID);
    delay(100);
    
    MWSetLinearCount(CAN_BUS_ID, MOTOR_ID, 0);// 重置位置计数器
    delay(100);
    
    MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
    delay(200);

    MWSetControllerMode(CAN_BUS_ID, MOTOR_ID, MW_POSITION_CONTROL, MW_MIT_INPUT);
    delay(100);

    Serial.println("✅ MIT 模式测试启动");
    Serial.println("指令格式: P<位置> K<刚度> D<阻尼> T<力矩>");
    Serial.println("安全建议: 先 K0 P0，确认无抖动后，再 K10 P0.1 测试");

}

void loop() {
    // 接收 CAN 数据
    CANMessage rxMsg;
    while (ACAN_ESP32::can.receive(rxMsg)) {
        MWReceiver(CAN_BUS_ID, rxMsg.id, rxMsg.data);
    }

    handleSerial();

    // ===== 每 500ms 打印状态与错误码 =====
    // static uint32_t lastPrint = 0;
    // if (millis() - lastPrint >= 500) {
    //     lastPrint = millis();
    //     Serial.printf("[STATUS] STATE:0x%02X | axisErr:%lu | motorErr:%d | encErr:%d | ctrlErr:%d | sysErr:%d\n",
    //                   MWtestData.heartBeat.currentState,
    //                   MWtestData.heartBeat.ErrorStatus.axisError,
    //                   MWtestData.heartBeat.ErrorStatus.motorErrorFlag,
    //                   MWtestData.heartBeat.ErrorStatus.encoderErrorFlag,
    //                   MWtestData.heartBeat.ErrorStatus.controllerErrorFlag,
    //                   MWtestData.heartBeat.ErrorStatus.ErrorFlag);
    // }

    // ===== 50Hz 控制循环 =====
    static uint32_t lastTask = 0;
    if (millis() - lastTask >= 20) {
        lastTask = millis();

        // 掉线自动恢复（调试用，确认稳定后可删除）
        if (MWtestData.heartBeat.currentState != MW_AXIS_STATE_CLOSED_LOOP_CONTROL) {
            static uint32_t lastRetry = 0;
            if (millis() - lastRetry >= 1000) {
                lastRetry = millis();
                Serial.println("⚠️ 掉出闭环，尝试重新使能...");
                MWClearErrors(CAN_BUS_ID, MOTOR_ID);
                delay(50);
                MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
            }
            return; // 不在闭环时不发送 MIT 指令
        }

        // 软斜坡：限制位置变化速率，避免阶跃冲击
        // 每 20ms 最多移动 0.01 圈（相当于 0.5 圈/秒）
        double pos_err = test_target_pos - current_cmd_pos;
        if (pos_err > 0.01) current_cmd_pos += 0.01;
        else if (pos_err < -0.01) current_cmd_pos -= 0.01;
        else current_cmd_pos = test_target_pos;

        MW_MIT_CTRL mitCmd;
        memset(&mitCmd, 0, sizeof(MW_MIT_CTRL));

        mitCmd.pos    = current_cmd_pos;   // 用斜坡后的位置，不是直接跳变
        mitCmd.vel    = 0.0;              // ✅ 修正：速度前馈设为 0
        mitCmd.kp     = test_kp;
        mitCmd.kd     = test_kd;
        mitCmd.torque = test_torque;

        MWMitControl(CAN_BUS_ID, MOTOR_ID, &mitCmd);

        // 每 400ms 打印反馈
        if (lastTask % 400 < 20) {
            Serial.printf("[CTRL] CMD_P:%.3f | ACT_P:%.4f | Kp:%.1f | Kd:%.1f | Trq:%.3f\n",
                          current_cmd_pos,
                          MWtestData.encoderEstimates.encoderPosEstimate,
                          test_kp,
                          test_kd,
                          MWtestData.torques.torque);
        }
    }
}