#include <Arduino.h>
#include <ACAN_ESP32.h>
#include "MWMotor.h"

// ===================== 硬件配置 =====================
#define CAN_TX_PIN     14
#define CAN_RX_PIN     13
#define MOTOR_ID       3
#define CAN_BUS_ID     0
const uint32_t CAN_BAUDRATE = 1000000;

MW_MOTOR_DATA motor_data;

// ===================== SDK 底层对接 =====================
void myMotorSender(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
  CANMessage msg;
  msg.id = canId;
  msg.len = dataSize;
  memcpy(msg.data, data, dataSize);
  ACAN_ESP32::can.tryToSend(msg);
}

void myMotorNotifier(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId) {}

// ===================== 初始化 =====================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("=== MW电机 MIT 正确初始化 ===");

  // CAN初始化
  ACAN_ESP32_Settings settings(CAN_BAUDRATE);
  settings.mTxPin = (gpio_num_t)CAN_TX_PIN;
  settings.mRxPin = (gpio_num_t)CAN_RX_PIN;
  ACAN_ESP32::can.begin(settings);

  // 注册电机
  MW_MOTOR_ACCESS_INFO motor_cfg = {
    .busId = CAN_BUS_ID,
    .nodeId = MOTOR_ID,
    .motorData = &motor_data,
    .sender = myMotorSender,
    .notifier = myMotorNotifier
  };
  MWRegisterMotor(motor_cfg);

  // ==============================================
  // 🔴 【MW电机 官方标准MIT初始化顺序】 绝对不能改！
  // ==============================================
  MWClearErrors(CAN_BUS_ID, MOTOR_ID);  // 1. 清除错误
  delay(300);
  // 2. 先进入闭环控制（必须第一步！）
  MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
  delay(500);
  // 3. 后设置模式：力矩控制 + MIT输入（MIT唯一正确模式）
  MWSetControllerMode(CAN_BUS_ID, MOTOR_ID, MW_TORQUE_CONTROL, MW_MIT_INPUT);
  delay(300);

  Serial.println("✅ 初始化成功！电机已锁死出力");
}

// ===================== 主循环 =====================
void loop() {
  // 接收电机反馈
  CANMessage rxMsg;
  while (ACAN_ESP32::can.receive(rxMsg)) {
    MWReceiver(CAN_BUS_ID, rxMsg.id, rxMsg.data);
  }

  // 10ms 发送MIT指令
  static uint32_t lastSend = 0;
  if (millis() - lastSend >= 10) {
    lastSend = millis();

    // MIT控制参数（有力、稳定、不抖动）
    MW_MIT_CTRL mitCmd;
    mitCmd.pos    = 1.0f;    // 目标位置
    mitCmd.vel    = 0.0f;
    mitCmd.kp     = 0.05f;   // 适中刚度
    mitCmd.kd     = 0.005f;    // 适中阻尼
    mitCmd.torque = 1.5f;    // 输出力矩

    MWMitControl(CAN_BUS_ID, MOTOR_ID, &mitCmd);

    // 串口打印
    Serial.printf("位置: %.2f rad | 状态: %d\n",
      motor_data.motorMIT.pos,
      motor_data.heartBeat.currentState);
  }
}