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

// 测试参数
double test_target_pos = 0.0;
double test_kp = 0.15;   // 修复：合理初始刚度
double test_kd = 0.0005; // 修复：合理初始阻尼
double test_torque = 0.0;

// ===================== 平滑斜坡核心参数 =====================
double current_cmd_pos = 0.0;
const float MAX_SPEED = 5.0;      // 最大速度 5 圈/秒（流畅不冲击）
const uint32_t CONTROL_PERIOD = 2; // 控制周期 2ms → 500Hz（稳定黄金频率）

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
        Serial.printf("\n[DEBUG] Target P:%.4f K:%.3f D:%.3f T:%.4f\n", test_target_pos, test_kp, test_kd, test_torque);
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

    // 初始化序列（移除多余delay，减少卡顿）
    MWClearErrors(CAN_BUS_ID, MOTOR_ID);
    MWSetLinearCount(CAN_BUS_ID, MOTOR_ID, 0);
    MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
    MWSetControllerMode(CAN_BUS_ID, MOTOR_ID, MW_POSITION_CONTROL, MW_MIT_INPUT);

    Serial.println("✅ MIT 模式测试启动 | 运动/力已优化为连贯模式");
    Serial.println("指令格式: P<位置> K<刚度> D<阻尼> T<力矩>");
}

void loop() {
    // 接收 CAN 数据（非阻塞，不卡顿）
    CANMessage rxMsg;
    while (ACAN_ESP32::can.receive(rxMsg)) {
        MWReceiver(CAN_BUS_ID, rxMsg.id, rxMsg.data);
    }

    handleSerial();

    // ===================== 稳定 500Hz 控制循环 =====================
    static uint32_t lastTask = 0;
    uint32_t now = millis();
    if (now - lastTask >= CONTROL_PERIOD) {
        lastTask = now;

        // 非阻塞自动恢复（不中断控制，力不会断）
        if (MWtestData.heartBeat.currentState != MW_AXIS_STATE_CLOSED_LOOP_CONTROL) {
            static uint32_t lastRetry = 0;
            if (now - lastRetry >= 1000) {
                lastRetry = now;
                MWClearErrors(CAN_BUS_ID, MOTOR_ID);
                MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
            }
            // 🔥 关键修复：删除 return！不中断指令发送
        }

        // ===================== 时间型平滑斜坡（核心：运动绝对连贯） =====================
        float dt = CONTROL_PERIOD / 1000.0f;          // 时间步长
        float max_step = MAX_SPEED * dt;              // 每周期最大移动距离
        double pos_err = test_target_pos - current_cmd_pos;

        // 动态斜坡，无阶跃、无卡顿
        if (fabs(pos_err) > max_step) {
            current_cmd_pos += (pos_err > 0) ? max_step : -max_step;
        } else {
            current_cmd_pos = test_target_pos;
        }

        // ===================== MIT 控制指令 =====================
        MW_MIT_CTRL mitCmd;
        memset(&mitCmd, 0, sizeof(MW_MIT_CTRL));
        mitCmd.pos    = current_cmd_pos;
        mitCmd.vel    = 0.0;
        mitCmd.kp     = test_kp;
        mitCmd.kd     = test_kd;
        mitCmd.torque = test_torque;
        MWMitControl(CAN_BUS_ID, MOTOR_ID, &mitCmd);

        // 低频率打印，不占用控制资源
        static uint32_t lastPrint = 0;
        if (now - lastPrint >= 200) {
            lastPrint = now;
            Serial.printf("[SMOOTH] P:%.2f | ActP:%.3f | Kp:%.3f | Kd:%.3f | Torque:%.2f\n",
                          current_cmd_pos,
                          MWtestData.encoderEstimates.encoderPosEstimate,
                          test_kp,
                          test_kd,
                          MWtestData.torques.torque);
        }
    }
}