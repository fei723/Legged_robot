#include <Arduino.h>
#include <ACAN_ESP32.h>

#define CAN_TX_PIN 14
#define CAN_RX_PIN 13
#define ODRIVE_ID 3

// MIT 协议量程
const float MIT_MAX_POS     = 12.5f;
const float MIT_MAX_VEL     = 65.0f;
const float MIT_MAX_KP      = 500.0f;
const float MIT_MAX_KD      = 5.0f;
const float MIT_MAX_TORQUE  = 50.0f;

ACAN_ESP32_Settings settings(1000000);

struct {
    float pos = 0;    
    uint32_t error = 0;
    uint8_t state = 0;
    bool has_initial_pos = false;
    float start_pos = 0; 
} m3;

float rad2deg(float rad) { return rad * 180.0f / M_PI; }
float deg2rad(float deg) { return deg * M_PI / 180.0f; }

// --- MIT 打包函数 ---
void pack_mit(uint8_t* buf, float p, float v, float kp, float kd, float t) {
    uint16_t p_int = (p + MIT_MAX_POS) * 65535.0f / (MIT_MAX_POS * 2.0f);
    uint16_t v_int = (v + MIT_MAX_VEL) * 4095.0f / (MIT_MAX_VEL * 2.0f);
    uint16_t kp_int = kp * 4095.0f / MIT_MAX_KP;
    uint16_t kd_int = kd * 4095.0f / MIT_MAX_KD;
    uint16_t t_int = (t + MIT_MAX_TORQUE) * 4095.0f / (MIT_MAX_TORQUE * 2.0f);

    buf[0] = p_int >> 8; buf[1] = p_int & 0xFF;
    buf[2] = v_int >> 4;
    buf[3] = ((v_int & 0xF) << 4) | (kp_int >> 8);
    buf[4] = kp_int & 0xFF;
    buf[5] = kd_int >> 4;
    buf[6] = ((kd_int & 0xF) << 4) | (t_int >> 8);
    buf[7] = t_int & 0xFF;
}

void send_can(uint8_t cmd, uint32_t val1, uint32_t val2 = 0) {
    CANMessage msg;
    msg.id = (ODRIVE_ID << 5) | cmd;
    msg.len = 8;
    memcpy(&msg.data[0], &val1, 4);
    memcpy(&msg.data[4], &val2, 4);
    ACAN_ESP32::can.tryToSend(msg);
}

void setup() {
    Serial.begin(115200);
    settings.mTxPin = (gpio_num_t)CAN_TX_PIN;
    settings.mRxPin = (gpio_num_t)CAN_RX_PIN;
    ACAN_ESP32::can.begin(settings);

    Serial.println("🦾 强制唤醒模式：定点 15° 控制...");
    
    send_can(0x18, 0);   // 1. 清错
    delay(200);
    send_can(0x0B, 3, 9); // 2. 设置 MIT 模式
    delay(200);
    send_can(0x07, 8);   // 3. 强行请求使能
    delay(200);
}

void loop() {
    CANMessage rx;
    while (ACAN_ESP32::can.receive(rx)) {
        uint8_t cmd = rx.id & 0x1F;
        if ((rx.id >> 5) == ODRIVE_ID) {
            if (cmd == 0x01) {
                memcpy(&m3.error, rx.data, 4);
                m3.state = rx.data[4];
            }
            if (cmd == 0x08) {
                uint16_t p_int = (rx.data[1] << 8) | rx.data[2];
                m3.pos = (p_int * 25.0f / 65535.0f) - 12.5f;
                if (!m3.has_initial_pos) {
                    m3.start_pos = m3.pos; 
                    m3.has_initial_pos = true;
                    Serial.printf("🎯 已捕获零点: %.2f°\n", rad2deg(m3.start_pos));
                }
            }
        }
    }

    static uint32_t last_ctrl = 0;
    if (millis() - last_ctrl >= 20) {
        last_ctrl = millis();

        // --- 核心修改：无论什么状态，都发送指令来“激活” ODrive 的反馈 ---
        CANMessage msg;
        msg.id = (ODRIVE_ID << 5) | 0x08;
        msg.len = 8;

        if (m3.state == 8 && m3.has_initial_pos) {
            // 已使能且有零点：执行 15 度偏移
            float target_deg = rad2deg(m3.start_pos) + 15.0f;
            pack_mit(msg.data, deg2rad(target_deg), 0.0f, 0.5f, 0.1f, 0.1f);
            
            if (last_ctrl % 200 < 20) {
                Serial.printf("目标: %.2f° | 实际: %.2f° | 状态: %d\n", target_deg, rad2deg(m3.pos), m3.state);
            }
        } 
        else {
            // 未使能或没零点：发送“空指令”(Kp=0, Kd=0) 来唤醒反馈
            pack_mit(msg.data, 0, 0, 0, 0, 0); 
            
            // 每秒尝试重新使能一次
            static uint32_t retry_t = 0;
            if (millis() - retry_t > 1000) {
                retry_t = millis();
                if (m3.error != 0) {
                    Serial.printf("⚠️ 错误 0x%X，清错...\n", m3.error);
                    send_can(0x18, 0);
                } else {
                    send_can(0x07, 8); // 持续请求 State 8
                }
            }
        }
        ACAN_ESP32::can.tryToSend(msg);
    }
}