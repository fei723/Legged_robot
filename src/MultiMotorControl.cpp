#include "MultiMotorConfig.h"
#include <ACAN_ESP32.h>
#include <Preferences.h>
#include "IK.h"

// ===================== 核心修改 =====================
// 格式：{ 电机CANID, BUSID, 自定义KP, 自定义KD }
// 每个电机独立配置，想改哪个改哪个！
// KP增大可以提高响应速度，KD增大可以增加阻尼减少抖动
MotorConfig gMotors[MOTOR_COUNT] = {
    {1, 0, 30.0,  0.5 },  // 1号电机（特殊）
    {2, 0, 30.0,  0.5 },  // 2号电机
    {3, 0, 30.0,  0.5 },  // 3号电机
    {4, 0, 30.0,  0.5 }   // 4号电机
};

MotorConfig gFootMotors[MOTOR_FOOT] = {
    {5, 0, 1.0, 0.01},
    {6, 0, 1.0, 0.01}
};
// ====================================================

// 运行时状态
struct MotorRuntime {
    double current_ramp_pos;
    double out_target_pos;
    double vel_limit;
    double kp, kd;
    bool sine_enabled;
    double sine_amp, sine_freq;
    uint32_t last_heartbeat_check;
};
MotorRuntime gRuntime[MOTOR_COUNT];

struct FootMotorRuntime {
    double target_torque;
    double kp, kd;
    uint32_t last_heartbeat_check;
};
FootMotorRuntime gFootRuntime[MOTOR_FOOT];

// CAN发送
void MotorBusSend(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
    CANMessage msg;
    msg.id = canId;
    msg.len = dataSize;
    memcpy(msg.data, data, dataSize);
    ACAN_ESP32::can.tryToSend(msg);
}
void MotorNotice(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId) {}

// 初始化
void MultiMotor_Init() {
    Serial.begin(115200);
    delay(1000);
    Serial.println(">>> Multi-Motor System Starting...");

    ACAN_ESP32_Settings settings(CAN_BAUDRATE);
    settings.mTxPin = (gpio_num_t)CAN_TX_PIN;
    settings.mRxPin = (gpio_num_t)CAN_RX_PIN;
    
    if (ACAN_ESP32::can.begin(settings)) {
        Serial.println("❌ CAN Init Failed! Check wiring.");
        while(1) delay(1000);
    }
    Serial.printf("✅ CAN Init OK (TX:%d, RX:%d)\n", CAN_TX_PIN, CAN_RX_PIN);

    // 关节电机初始化
    for (int i = 0; i < MOTOR_COUNT; i++) {
        MotorConfig& cfg = gMotors[i];
        MotorRuntime& rt = gRuntime[i];

        cfg.dataPtr = new MW_MOTOR_DATA();
        memset(cfg.dataPtr, 0, sizeof(MW_MOTOR_DATA));

        cfg.accessInfo.busId = cfg.busId;
        cfg.accessInfo.nodeId = cfg.motorId;
        cfg.accessInfo.motorData = cfg.dataPtr;
        cfg.accessInfo.sender = MotorBusSend;
        cfg.accessInfo.notifier = MotorNotice;
        
        MWRegisterMotor(cfg.accessInfo);
        MWClearErrors(cfg.busId, cfg.motorId);
        // MWSetLinearCount(cfg.busId, cfg.motorId, 0);
        MWSetAxisState(cfg.busId, cfg.motorId, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
        MWSetControllerMode(cfg.busId, cfg.motorId, MW_POSITION_CONTROL, MW_MIT_INPUT);

        rt.vel_limit = DEFAULT_VEL_LIMIT;
        // ================= 加载每个电机独立的 KP/KD =================
        rt.kp = 0.0;  // 初始化为0，避免启动时扭矩过大
        rt.kd = cfg.kd;

        rt.sine_enabled = false;
        rt.sine_amp = PI;
        rt.sine_freq = 0.5;
        rt.current_ramp_pos = 0.0;
        rt.out_target_pos = 0.0;
        cfg.isActive = true;

        // 串口打印每个电机的初始参数，方便验证
        Serial.printf("✅ Motor%d | ID:%d | KP=%.3f | KD=%.4f\n", 
                      i, cfg.motorId, rt.kp, rt.kd);
    }

    // 脚电机初始化
    for (int i = 0; i < MOTOR_FOOT; i++) {
        MotorConfig& footCfg = gFootMotors[i];
        FootMotorRuntime& footRt = gFootRuntime[i];
        
        footCfg.dataPtr = new MW_MOTOR_DATA();
        memset(footCfg.dataPtr, 0, sizeof(MW_MOTOR_DATA));
        
        footCfg.accessInfo.busId = footCfg.busId;
        footCfg.accessInfo.nodeId = footCfg.motorId;
        footCfg.accessInfo.motorData = footCfg.dataPtr;
        footCfg.accessInfo.sender = MotorBusSend;
        footCfg.accessInfo.notifier = MotorNotice;
        
        MWRegisterMotor(footCfg.accessInfo);
        MWClearErrors(footCfg.busId, footCfg.motorId);
        // MWSetLinearCount(footCfg.busId, footCfg.motorId, 0);
        // 上电时脚电机设置为IDLE失能状态，等待拨档使能
        MWSetAxisState(footCfg.busId, footCfg.motorId, MW_AXIS_STATE_IDLE);
        MWSetControllerMode(footCfg.busId, footCfg.motorId, MW_TORQUE_CONTROL, MW_DIRECT_CONTROL_INPUT);
        
        footRt.target_torque = 0.0;
        footRt.kp = footCfg.kp;
        footRt.kd = footCfg.kd;
        footCfg.isActive = true;
    }
    
    // 从Flash加载零点并同步初始位置
    delay(100);
    Preferences prefs;
    if (prefs.begin("motor_zero", true)) {
        Serial.println("📦 正在从Flash加载电机零点...");
        for (int i = 0; i < MOTOR_COUNT; i++) {
            char key[16];
            snprintf(key, sizeof(key), "m%d_zero", i);
            gMotors[i].encoder_zero = prefs.getFloat(key, 0.0f);
            Serial.printf("   Motor%d 零点值: %.4f\n", i, gMotors[i].encoder_zero);
        }
        prefs.end();
    } else {
        Serial.println("⚠️ Flash无可用零点数据，使用默认值0");
        for (int i = 0; i < MOTOR_COUNT; i++) {
            gMotors[i].encoder_zero = 0.0f;
        }
    }

    for (int i = 0; i < MOTOR_COUNT; i++) {
        gRuntime[i].current_ramp_pos = 0.0;
        gRuntime[i].out_target_pos = 0.0;
        Serial.printf("   Motor%d 零点值: %.4f, 上电后将移动到零点位置\n",
                      i, gMotors[i].encoder_zero);
    }

    Serial.println(">>> System Ready.");
}

// 以下代码完全不变，保留所有原有功能 =====================
void MultiMotor_ProcessCAN() {
    CANMessage rxMsg;
    while (ACAN_ESP32::can.receive(rxMsg)) {
        MWReceiver(CAN_BUS_ID, rxMsg.id, rxMsg.data);
    }
}
void MultiMotor_ProcessSerial() {
    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        if (input.length() >= 2) {
            char cmd = input.charAt(0);
            int idx = input.charAt(1) - '0';
            if (idx >= 0 && idx < MOTOR_COUNT) {
                MotorRuntime& rt = gRuntime[idx];
                float val = input.substring(2).toFloat();
                if (cmd == 'P') { MultiMotor_SetTargetPos_Rev(idx, val); }
                else if (cmd == 'V') { rt.vel_limit = val; }
                else if (cmd == 'K') { rt.kp = val; }
                else if (cmd == 'D') { rt.kd = val; }
                else if (cmd == 'A') { rt.sine_amp = val; }
                else if (cmd == 'F') { rt.sine_freq = val; }
                else if (cmd == 'S') { rt.sine_enabled = (val > 0.5); }
            }
        }
    }
}
static uint32_t lastTask = 0;
void MultiMotor_ControlLoop() {
    uint32_t now = millis();
    if (now - lastTask >= CONTROL_PERIOD_MS) {
        lastTask = now;
        for (int i = 0; i < MOTOR_COUNT; i++) {
            if (!gMotors[i].isActive) continue;
            MotorConfig& cfg = gMotors[i];
            MotorRuntime& rt = gRuntime[i];
            if (rt.sine_enabled) {
                double t = now / 1000.0;
                rt.out_target_pos = rt.sine_amp * sin(2.0 * PI * rt.sine_freq * t);
            }
            double dt = CONTROL_PERIOD_MS / 1000.0;
            double max_step = rt.vel_limit * dt;
            double error = rt.out_target_pos - rt.current_ramp_pos;
            if (error > max_step)      rt.current_ramp_pos += max_step;
            else if (error < -max_step)rt.current_ramp_pos -= max_step;
            else                       rt.current_ramp_pos = rt.out_target_pos;
            double target_rad = rt.current_ramp_pos;
            target_rad = constrain(target_rad, -MIT_MAX_POS, MIT_MAX_POS);
            MW_MIT_CTRL mitCmd;
            memset(&mitCmd, 0, sizeof(MW_MIT_CTRL));
            mitCmd.pos    = (float)(target_rad + cfg.encoder_zero / GEAR_RATIO *2*PI);
            mitCmd.vel    = 0.0;
            mitCmd.kp     = (float)rt.kp;
            mitCmd.kd     = (float)rt.kd;
            mitCmd.torque = 0.0;
            MWMitControl(cfg.busId, cfg.motorId, &mitCmd);
        }
        for (int i = 0; i < MOTOR_FOOT; i++) {
            if (gFootMotors[i].isActive) {
                MW_MIT_CTRL mitCmd;
                memset(&mitCmd, 0, sizeof(MW_MIT_CTRL));
                mitCmd.torque = (float)gFootRuntime[i].target_torque;
                MWMitControl(gFootMotors[i].busId, gFootMotors[i].motorId, &mitCmd);
            }
        }
    }
}
void MultiMotor_Monitor() {
    static uint32_t lastPrint = 0;
    uint32_t now = millis();
    if (now - lastPrint >= 200) {
        lastPrint = now;
        Serial.print("[MON] ");
        for (int i = 0; i < MOTOR_COUNT; i++) {
            float raw = gMotors[i].dataPtr->encoderEstimates.encoderPosEstimate;
            double actual_rad = raw / GEAR_RATIO;
            Serial.printf("M%d(T:%.2frad A:%.2frad) ", i, gRuntime[i].out_target_pos, actual_rad);
        }
        Serial.println();
    }
}
void MultiMotor_SetTargetPos(int motorIndex, double targetRad) {
    if (motorIndex >= 0 && motorIndex < MOTOR_COUNT) {
        MotorRuntime& rt = gRuntime[motorIndex];
        rt.out_target_pos = targetRad;
        rt.sine_enabled = false;
    }
}
void MultiMotor_SetTargetPos_Rev(int motorIndex, double targetRev) {
    if (motorIndex >= 0 && motorIndex < MOTOR_COUNT) {
        MotorRuntime& rt = gRuntime[motorIndex];
        MotorConfig& cfg = gMotors[motorIndex];
        rt.out_target_pos = targetRev * 2 * PI;
        rt.sine_enabled = false;
        float raw_encoder = cfg.dataPtr->encoderEstimates.encoderPosEstimate;
        rt.current_ramp_pos = (raw_encoder - cfg.encoder_zero) / GEAR_RATIO;
    }
}
void MultiMotor_SetVelLimit(int motorIndex, double velLimit) {
    if (motorIndex >= 0 && motorIndex < MOTOR_COUNT)
        gRuntime[motorIndex].vel_limit = velLimit;
}

void MultiMotor_SetKp(int motorIndex, double kp) {
    if (motorIndex >= 0 && motorIndex < MOTOR_COUNT)
        gRuntime[motorIndex].kp = kp;
}
void MultiMotor_SetTargetVel(int motorIndex, double targetVel) {
    if (motorIndex >= 0 && motorIndex < MOTOR_COUNT) {
        MotorRuntime& rt = gRuntime[motorIndex];
        rt.vel_limit = fabs(targetVel);
        rt.out_target_pos = (targetVel > 0) ? 1000.0 : (targetVel < 0 ? -1000.0 : rt.current_ramp_pos);
    }
}
void MultiMotor_SetFootTorque(int footIndex, double torque) {
    if (footIndex >=0 && footIndex < MOTOR_FOOT)
        gFootRuntime[footIndex].target_torque = torque;
}
void MultiMotor_SetFootKp(int footIndex, double kp) {
    if (footIndex >=0 && footIndex < MOTOR_FOOT)
        gFootRuntime[footIndex].kp = kp;
}
void MultiMotor_SetFootKd(int footIndex, double kd) {
    if (footIndex >=0 && footIndex < MOTOR_FOOT)
        gFootRuntime[footIndex].kd = kd;
}

// ===================== 脚电机使能/失能函数实现 =====================
void MultiMotor_EnableFootMotor(uint8_t footIndex) {
    if (footIndex >= MOTOR_FOOT || !gFootMotors[footIndex].isActive) {
        Serial.printf("❌ 脚电机%d 使能失败（无效索引或未激活）\n", footIndex);
        return;
    }
    
    uint8_t busId = gFootMotors[footIndex].busId;
    uint8_t nodeId = gFootMotors[footIndex].motorId;
    
    MWSetAxisState(busId, nodeId, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
    delay(10);
    
    Serial.printf("✅ 脚电机%d(ID%d) 已使能\n", footIndex, nodeId);
}

void MultiMotor_DisableFootMotor(uint8_t footIndex) {
    if (footIndex >= MOTOR_FOOT || !gFootMotors[footIndex].isActive) {
        Serial.printf("❌ 脚电机%d 失能失败（无效索引或未激活）\n", footIndex);
        return;
    }
    
    uint8_t busId = gFootMotors[footIndex].busId;
    uint8_t nodeId = gFootMotors[footIndex].motorId;
    
    MWSetAxisState(busId, nodeId, MW_AXIS_STATE_IDLE);
    delay(10);
    
    Serial.printf("⚡ 脚电机%d(ID%d) 已失能\n", footIndex, nodeId);
}

void MultiMotor_EnableAllFootMotors(void) {
    Serial.println("🔧 正在使能所有脚电机...");
    for (uint8_t i = 0; i < MOTOR_FOOT; i++) {
        MultiMotor_EnableFootMotor(i);
        delay(50);
    }
    Serial.println("🎉 所有脚电机已使能！");
}

void MultiMotor_DisableAllFootMotors(void) {
    Serial.println("🔧 正在关闭所有脚电机...");
    for (uint8_t i = 0; i < MOTOR_FOOT; i++) {
        MultiMotor_DisableFootMotor(i);
        delay(50);
    }
    Serial.println("🎉 所有脚电机已关闭！");
}

// ===================== 电机使能/失能函数实现 =====================
void MultiMotor_EnableMotor(uint8_t motorIndex) {
    if (motorIndex >= MOTOR_COUNT || !gMotors[motorIndex].isActive) {
        Serial.printf("❌ 电机%d 使能失败（无效索引或未激活）\n", motorIndex);
        return;
    }
    
    uint8_t busId = gMotors[motorIndex].busId;
    uint8_t nodeId = gMotors[motorIndex].motorId;
    
    MWSetAxisState(busId, nodeId, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
    delay(10);
    
    Serial.printf("✅ 电机%d(ID%d) 已使能（闭环控制模式）\n", motorIndex, nodeId);
}

void MultiMotor_DisableMotor(uint8_t motorIndex) {
    if (motorIndex >= MOTOR_COUNT || !gMotors[motorIndex].isActive) {
        Serial.printf("❌ 电机%d 失能失败（无效索引或未激活）\n", motorIndex);
        return;
    }
    
    uint8_t busId = gMotors[motorIndex].busId;
    uint8_t nodeId = gMotors[motorIndex].motorId;
    
    MWSetAxisState(busId, nodeId, MW_AXIS_STATE_IDLE);
    delay(10);
    
    Serial.printf("⚡ 电机%d(ID%d) 已失能（IDLE掉电模式）\n", motorIndex, nodeId);
}

void MultiMotor_EnableAllMotors(void) {
    Serial.println("🔧 正在使能所有关节电机...");
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        MultiMotor_EnableMotor(i);
        delay(50);
    }
    Serial.println("🎉 所有关节电机已使能！");
}

void MultiMotor_DisableAllMotors(void) {
    Serial.println("🔧 正在关闭所有关节电机...");
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        MultiMotor_DisableMotor(i);
        delay(50);
    }
    Serial.println("🎉 所有关节电机已关闭（可自由转动）！");
}

// ===================== 绝对零点设置函数实现 =====================

void MultiMotor_SetAbsoluteZero(uint8_t motorIndex) {
    if (motorIndex >= MOTOR_COUNT || !gMotors[motorIndex].isActive) {
        Serial.printf("❌ 电机%d 零点设置失败（无效索引或未激活）\n", motorIndex);
        return;
    }

    MotorConfig& cfg = gMotors[motorIndex];
    MotorRuntime& rt = gRuntime[motorIndex];
    uint8_t busId = cfg.busId;
    uint8_t nodeId = cfg.motorId;
    MW_MOTOR_ACCESS_INFO* motor = &(cfg.accessInfo);

    CANMessage txMsg;
    txMsg.id = ((uint16_t)nodeId << 5) | MW_GET_ENCODER_ESTIMATES_CMD;
    txMsg.len = 8;
    memset(txMsg.data, 0, 8);
    ACAN_ESP32::can.tryToSend(txMsg);

    delayMicroseconds(500);

    CANMessage rxMsg;
    while (ACAN_ESP32::can.receive(rxMsg)) {
        MWReceiver(busId, rxMsg.id, rxMsg.data);
    }

    float raw_encoder = motor->motorData->encoderEstimates.encoderPosEstimate; 
     cfg.encoder_zero = raw_encoder;  // 存储原始编码器值（非弧度） 
 
     rt.current_ramp_pos = 0.0; 
     rt.out_target_pos = 0.0; 
 
     Preferences prefs; 
     if (!prefs.begin("motor_zero", false)) { 
         Serial.printf("❌ 电机%d Flash打开失败\n", motorIndex); 
         return; 
     } 
 
     char key[16]; 
     snprintf(key, sizeof(key), "m%d_zero", motorIndex); 
     prefs.putFloat(key, cfg.encoder_zero);
    prefs.end();

    Serial.printf("✅ 电机%d 零点设置完成 | 编码器值: %.4f → 零点\n", motorIndex, raw_encoder);
}

void MultiMotor_SetAllAbsoluteZero(void) {
    Serial.println("🔧 正在设置所有电机零点...");
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        MultiMotor_SetAbsoluteZero(i);
        delay(100);
    }
    Serial.println("🎉 所有电机零点设置完成！");
}