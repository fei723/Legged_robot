#include <Arduino.h>
#include <ACAN_ESP32.h>
#include "MWMotor.h"
#include <math.h>

// ===================== 硬件配置 =====================
#define CAN_TX_PIN     14
#define CAN_RX_PIN     13
#define MOTOR_ID       3          // 你的电机ID
#define CAN_BUS_ID     1          // 官方标准总线ID
const uint32_t CAN_BAUDRATE = 1000000;

// 官方数据结构体
MW_MOTOR_DATA motor_data;
float start_pos_turn = 0;  // 初始位置（单位：转）
bool is_synced = false;

// ===================== SDK底层对接（官方标准） =====================
void myMotorSender(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
  CANMessage msg;
  msg.id = canId;
  msg.len = dataSize;
  memcpy(msg.data, data, dataSize);
  ACAN_ESP32::can.tryToSend(msg);
}

void myMotorNotifier(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId) {}

// ===================== 初始化（官方标准流程） =====================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("=== 官方SDK 15°精准定位 ===");

  // CAN初始化
  ACAN_ESP32_Settings settings(CAN_BAUDRATE);
  settings.mTxPin = (gpio_num_t)CAN_TX_PIN;
  settings.mRxPin = (gpio_num_t)CAN_RX_PIN;
  ACAN_ESP32::can.begin(settings);

  // 注册电机（官方格式）
  MW_MOTOR_ACCESS_INFO motor_cfg = {
    .busId = CAN_BUS_ID,
    .nodeId = MOTOR_ID,
    .motorData = &motor_data,
    .sender = myMotorSender,
    .notifier = myMotorNotifier
  };
  MWRegisterMotor(motor_cfg);

  // 官方标准初始化
  MWClearErrors(CAN_BUS_ID, MOTOR_ID);
  delay(300);
  MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
  delay(500);
  
  // ✅ 官方标准：位置控制模式（杜绝MIT力矩疯转）
  MWSetControllerMode(CAN_BUS_ID, MOTOR_ID, MW_POSITION_CONTROL, MW_DIRECT_CONTROL_INPUT);
  delay(300);

  // ✅ 限制速度=1转/秒，防止疯转（关键！）
  MWSetLimits(CAN_BUS_ID, MOTOR_ID, 1.0f, 10.0f);
  Serial.println("✅ 初始化完成");
}

// ===================== 主循环 =====================
void loop() {
  // 官方标准：接收CAN数据 → 自动更新motor_data
  CANMessage rxMsg;
  while (ACAN_ESP32::can.receive(rxMsg)) {
    MWReceiver(CAN_BUS_ID, rxMsg.id, rxMsg.data);
  }

  static uint32_t lastSend = 0;
  if (millis() - lastSend >= 20) {
    lastSend = millis();

    // ==============================================
    // ✅ 【官方标准】读取真实位置（单位：转 turns）
    // ==============================================
    float real_pos_turn = motor_data.encoderEstimates.encoderPosEstimate;
    float real_pos_deg  = real_pos_turn * 360.0f;  // 转 → 角度

    // 同步初始位置
    if (!is_synced && motor_data.heartBeat.currentState == MW_AXIS_STATE_CLOSED_LOOP_CONTROL) {
      start_pos_turn = real_pos_turn;
      is_synced = true;
      Serial.printf("🎯 初始位置: %.1f°\n", start_pos_turn*360);
    }

    // 闭环控制
    if (is_synced && motor_data.heartBeat.currentState == 8) {
      // 目标：初始位置 + 15°（0.0416667转）
      float target_turn = start_pos_turn + 0.0416667f;
      float target_deg  = target_turn * 360.0f;

      // ==============================================
      // ✅ 官方标准位置控制（无疯转、纯定位）
      // ==============================================
      MWPosControl(CAN_BUS_ID, MOTOR_ID, target_turn, 0, 0);

      // 串口打印（官方真实位置）
      Serial.printf("目标: %.1f° | 实际: %.1f° | 状态: %d\n",
                    target_deg, real_pos_deg, motor_data.heartBeat.currentState);
    }
  }
}