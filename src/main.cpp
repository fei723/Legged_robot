#include <Arduino.h>
#include <ACAN_ESP32.h>
#include "MWMotor.h"
#include <math.h>

// ===================== 硬件配置 =====================
#define CAN_TX_PIN     14
#define CAN_RX_PIN     13
#define MOTOR_ID       3
#define CAN_BUS_ID     0
const uint32_t CAN_BAUDRATE = 1000000;

MW_MOTOR_DATA motor_data;
float start_pos_rad = 0;
bool is_synced = false;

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
  Serial.println("=== MW电机 MIT 15° 精准闭环控制 ===");

  ACAN_ESP32_Settings settings(CAN_BAUDRATE);
  settings.mTxPin = (gpio_num_t)CAN_TX_PIN;
  settings.mRxPin = (gpio_num_t)CAN_RX_PIN;
  ACAN_ESP32::can.begin(settings);

  MW_MOTOR_ACCESS_INFO motor_cfg = {
    .busId = CAN_BUS_ID,
    .nodeId = MOTOR_ID,
    .motorData = &motor_data,
    .sender = myMotorSender,
    .notifier = myMotorNotifier
  };
  MWRegisterMotor(motor_cfg);

  // 标准初始化流程
  MWClearErrors(CAN_BUS_ID, MOTOR_ID); 
  delay(300);
  MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
  delay(500);
  MWSetControllerMode(CAN_BUS_ID, MOTOR_ID, MW_TORQUE_CONTROL, MW_INPUT_MODE::MW_MIT_INPUT);
  delay(300);

  Serial.println("✅ 初始化完成，等待电机就绪...");
}

// ===================== 主循环 =====================
void loop() {
  CANMessage rxMsg;
  while (ACAN_ESP32::can.receive(rxMsg)) {
    MWReceiver(CAN_BUS_ID, rxMsg.id, rxMsg.data);
  }

  // 优化：MIT模式推荐20ms控制周期（更稳定，不丢帧）
  static uint32_t lastSend = 0;
  if (millis() - lastSend >= 20) {
    lastSend = millis();

    // 同步零点（仅闭环后同步一次，防止错位）
    if (!is_synced && motor_data.heartBeat.currentState == MW_AXIS_STATE_CLOSED_LOOP_CONTROL) {
      delay(100); // 等待位置稳定
      start_pos_rad = motor_data.motorMIT.pos;
      is_synced = true;
      Serial.printf("🎯 零点同步完成: %.2f rad | 目标: +15°\n", start_pos_rad);
    }

    // 正常闭环控制
    if (is_synced && motor_data.heartBeat.currentState == MW_AXIS_STATE_CLOSED_LOOP_CONTROL) {
      // 目标：相对零点 +15° (0.2618 rad)
      float target_rad = start_pos_rad + 0.2618f;

      // 🔥【核心修复】MIT精准控制参数（解决手推、到位、稳停）
      MW_MIT_CTRL mitCmd;
      mitCmd.pos    = target_rad;   // 目标位置
      mitCmd.vel    = 0.0f;        // 目标速度
      mitCmd.kp     = 8.0f;       // 降低刚度：防止超调
      mitCmd.kd     = 1.5f;        // 提高阻尼：强制刹车，稳稳停住
      mitCmd.torque = 0.2f;        // 加大前馈：克服静摩擦，不用手推！

      MWMitControl(CAN_BUS_ID, MOTOR_ID, &mitCmd);

      // 打印（200ms一次）
      if (lastSend % 200 < 20) {
        float real_deg = motor_data.motorMIT.pos * 180.0f / PI;
        float target_deg = target_rad * 180.0f / PI;
        Serial.printf("目标: %.1f° | 实际: %.1f° | 状态: %d\n", 
                      target_deg, real_deg, motor_data.heartBeat.currentState);
      }
    } 
    // 错误自动恢复（修复：重置闭环状态）
    else if (motor_data.heartBeat.ErrorStatus.axisError != 0) {
      Serial.printf("⚠️ 错误码: 0x%X，自动重置...\n", motor_data.heartBeat.ErrorStatus.axisError);
      MWClearErrors(CAN_BUS_ID, MOTOR_ID);
      MWSetAxisState(CAN_BUS_ID, MOTOR_ID, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
      is_synced = false;
      delay(500);
    }
  }
}