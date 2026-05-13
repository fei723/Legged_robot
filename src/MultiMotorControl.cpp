#include "MultiMotorConfig.h"
#include <ACAN_ESP32.h>
#include "IK.h"

// 实例化配置数组
MotorConfig gMotors[MOTOR_COUNT] = {
    {3, 0},
    {4, 0}
};

MotorConfig gFootMotors[MOTOR_FOOT] = {
    {6, 0}
};

// 电机运行时状态（不变）
struct MotorRuntime {
    double current_ramp_pos;  // 输出轴圈数（平滑后）
    double out_target_pos;    // 输出轴目标圈数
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

// ================= 内部回调函数（不变）=================
void MotorBusSend(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
    CANMessage msg;
    msg.id = canId;
    msg.len = dataSize;
    memcpy(msg.data, data, dataSize);
    ACAN_ESP32::can.tryToSend(msg);
}

void MotorNotice(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId) {}

// ================= 初始化（不变）=================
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

    // 初始化关节电机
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
        MWSetLinearCount(cfg.busId, cfg.motorId, 0);
        MWSetAxisState(cfg.busId, cfg.motorId, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
        MWSetControllerMode(cfg.busId, cfg.motorId, MW_POSITION_CONTROL, MW_MIT_INPUT);

        rt.vel_limit = DEFAULT_VEL_LIMIT;
        rt.kp = DEFAULT_KP;
        rt.kd = DEFAULT_KD;
        rt.sine_enabled = false;
        rt.sine_amp = 0.5;
        rt.sine_freq = 0.5;
        rt.current_ramp_pos = 0.0;
        rt.out_target_pos = 0.0;
        rt.last_heartbeat_check = 0;
        cfg.isActive = true;

        Serial.printf("✅ Motor[%d] Registered (NodeID: %d)\n", i, cfg.motorId);
    }

    // 初始化脚电机（不变）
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
        MWSetLinearCount(footCfg.busId, footCfg.motorId, 0);
        MWSetAxisState(footCfg.busId, footCfg.motorId, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
        MWSetControllerMode(footCfg.busId, footCfg.motorId, MW_TORQUE_CONTROL, MW_DIRECT_CONTROL_INPUT);
        
        footRt.target_torque = 0.0;
        footRt.kp = DEFAULT_KP;
        footRt.kd = DEFAULT_KD;
        footRt.last_heartbeat_check = 0;
        footCfg.isActive = true;
        
        Serial.printf("✅ Foot Motor[%d] Registered (NodeID: %d)\n", i, footCfg.motorId);
    }
    
    // 同步初始位置
    delay(100);
    for (int i = 0; i < MOTOR_COUNT; i++) {
        float raw = gMotors[i].dataPtr->encoderEstimates.encoderPosEstimate;
        gRuntime[i].current_ramp_pos = raw / GEAR_RATIO;
        gRuntime[i].out_target_pos = gRuntime[i].current_ramp_pos;
    }

    Serial.println(">>> System Ready.");
    Serial.println("Commands: P<idx><val>, V<idx><val>, S<idx><1/0>");
    Serial.println("Ex: 'P0 1.5' -> Motor 0 (ID 3) to 1.5 revs");
}

// ================= CAN处理（不变）=================
void MultiMotor_ProcessCAN() {
    CANMessage rxMsg;
    while (ACAN_ESP32::can.receive(rxMsg)) {
        MWReceiver(CAN_BUS_ID, rxMsg.id, rxMsg.data);
    }
}

// ================= 串口命令（不变，圈数输入）=================
void MultiMotor_ProcessSerial() {
    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        
        if (input.length() >= 2) {
            char cmd = input.charAt(0);
            int idx = input.charAt(1) - '0';

            if (idx >= 0 && idx < MOTOR_COUNT) {
                MotorRuntime& rt = gRuntime[idx];
                String valStr = input.substring(2);
                valStr.trim();
                float val = valStr.toFloat();

                if (cmd == 'P') {
                    rt.out_target_pos = val;
                    rt.sine_enabled = false;
                    float raw = gMotors[idx].dataPtr->encoderEstimates.encoderPosEstimate;
                    rt.current_ramp_pos = raw / GEAR_RATIO;
                    Serial.printf("[CMD] M%d Target=%.2f 圈\n", idx, val);
                }
                else if (cmd == 'V') { rt.vel_limit = val; }
                else if (cmd == 'K') { rt.kp = val; }
                else if (cmd == 'D') { rt.kd = val; }
                else if (cmd == 'A') { rt.sine_amp = val; }
                else if (cmd == 'F') { rt.sine_freq = val; }
                else if (cmd == 'S') { rt.sine_enabled = (val > 0.5); }
            } else {
                Serial.println("Error: Invalid Motor Index");
            }
        }
    }
}

// ================= 核心控制循环（修改为精准算法）=================
static uint32_t lastTask = 0;
void MultiMotor_ControlLoop() {
    uint32_t now = millis();

    if (now - lastTask >= CONTROL_PERIOD_MS) {
        lastTask = now;

        for (int i = 0; i < MOTOR_COUNT; i++) {
            if (!gMotors[i].isActive) continue;

            MotorConfig& cfg = gMotors[i];
            MotorRuntime& rt = gRuntime[i];

            // 正弦波模式
            if (rt.sine_enabled) {
                double t = now / 1000.0;
                rt.out_target_pos = rt.sine_amp * sin(2.0 * PI * rt.sine_freq * t);
            }

            // 斜坡平滑（你验证的算法）
            double max_step = rt.vel_limit * (CONTROL_PERIOD_MS / 1000.0);
            double error = rt.out_target_pos - rt.current_ramp_pos;

            if (error > max_step) rt.current_ramp_pos += max_step;
            else if (error < -max_step) rt.current_ramp_pos -= max_step;
            else rt.current_ramp_pos = rt.out_target_pos;

            // 🔥 精准单位转换：输出轴圈数 → MIT协议弧度
            double target_rad = rt.current_ramp_pos * 2 * PI;
            // 协议限制 ±12.5rad
            target_rad = constrain(target_rad, -MIT_MAX_POS, MIT_MAX_POS);

            // 状态看门狗
            // if (cfg.dataPtr->heartBeat.currentState != MW_AXIS_STATE_CLOSED_LOOP_CONTROL) {
            //     if (now - rt.last_heartbeat_check >= 1000) {
            //         rt.last_heartbeat_check = now;
            //         MWSetAxisState(cfg.busId, cfg.motorId, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
            //     }
            // }

            // 发送MIT指令
            MW_MIT_CTRL mitCmd;
            memset(&mitCmd, 0, sizeof(MW_MIT_CTRL));
            mitCmd.pos    = (float)target_rad;
            mitCmd.vel    = 0.0;
            mitCmd.kp     = (float)rt.kp;
            mitCmd.kd     = (float)rt.kd;
            mitCmd.torque = 0.0;
            
            MWMitControl(cfg.busId, cfg.motorId, &mitCmd);
        }
        
        // 脚电机力矩控制（不变）
        for (int i = 0; i < MOTOR_FOOT; i++) {
            if (gFootMotors[i].isActive) {
                MotorConfig& footCfg = gFootMotors[i];
                FootMotorRuntime& footRt = gFootRuntime[i];
                
                MW_MIT_CTRL mitCmd;
                memset(&mitCmd, 0, sizeof(MW_MIT_CTRL));
                mitCmd.pos    = 0.0;
                mitCmd.vel    = 0.0;
                mitCmd.kp     = 0.0;
                mitCmd.kd     = 0.0;
                mitCmd.torque = (float)footRt.target_torque;
                
                MWMitControl(footCfg.busId, footCfg.motorId, &mitCmd);
            }
        }
    }
}

// ================= 监控打印（不变）=================
static uint32_t lastPrint = 0;
void MultiMotor_Monitor() {
    uint32_t now = millis();
    if (now - lastPrint >= 200) {
        lastPrint = now;
        Serial.print("[MON] ");
        for (int i = 0; i < MOTOR_COUNT; i++) {
            float raw = gMotors[i].dataPtr->encoderEstimates.encoderPosEstimate;
            double actual_out = raw / GEAR_RATIO;
            double err = gRuntime[i].out_target_pos - actual_out;
            
            Serial.printf("M%d(T:%.2f圈 A:%.2f圈 E:%.4f) ", 
                          i, gRuntime[i].out_target_pos, actual_out, err);
        }
        
        for (int i = 0; i < MOTOR_FOOT; i++) {
            if (gFootMotors[i].isActive) {
                float foot_torque = gFootRuntime[i].target_torque;
                Serial.printf("Foot%d(T:%.2f) ", i, foot_torque);
            }
        }
        Serial.println();
    }
}

// ================= 电机控制接口 =================
// 原有接口：弧度输入（兼容旧代码）
void MultiMotor_SetTargetPos(int motorIndex, double targetRad) {
    if (motorIndex >= 0 && motorIndex < MOTOR_COUNT) {
        MotorRuntime& rt = gRuntime[motorIndex];
        rt.out_target_pos = targetRad / (2 * PI); // 弧度 → 圈数
        rt.sine_enabled = false;
    }
}

// 新增接口：圈数输入（推荐，精准控制）
void MultiMotor_SetTargetPos_Rev(int motorIndex, double targetRev) {
    if (motorIndex >= 0 && motorIndex < MOTOR_COUNT) {
        MotorRuntime& rt = gRuntime[motorIndex];
        rt.out_target_pos = targetRev; // 直接设置圈数
        rt.sine_enabled = false;
        // 重置斜坡，防止跳变
        float raw = gMotors[motorIndex].dataPtr->encoderEstimates.encoderPosEstimate;
        rt.current_ramp_pos = raw / GEAR_RATIO;
    }
}

// 速度限制（不变）
void MultiMotor_SetVelLimit(int motorIndex, double velLimit) {
    if (motorIndex >= 0 && motorIndex < MOTOR_COUNT) {
        gRuntime[motorIndex].vel_limit = velLimit;
    }
}

// 目标速度（不变）
void MultiMotor_SetTargetVel(int motorIndex, double targetVel) {
    if (motorIndex >= 0 && motorIndex < MOTOR_COUNT) {
        MotorRuntime& rt = gRuntime[motorIndex];
        rt.vel_limit = fabs(targetVel);
        if (targetVel > 0) {
            rt.out_target_pos = 1000.0;
        } else if (targetVel < 0) {
            rt.out_target_pos = -1000.0;
        } else {
            float raw = gMotors[motorIndex].dataPtr->encoderEstimates.encoderPosEstimate;
            rt.out_target_pos = raw / GEAR_RATIO;
        }
    }
}

// ================= 脚电机接口（不变）=================
void MultiMotor_SetFootTorque(int footIndex, double torque) {
    if (footIndex >= 0 && footIndex < MOTOR_FOOT) {
        gFootRuntime[footIndex].target_torque = torque;
    }
}

void MultiMotor_SetFootKp(int footIndex, double kp) {
    if (footIndex >= 0 && footIndex < MOTOR_FOOT) {
        gFootRuntime[footIndex].kp = kp;
    }
}

void MultiMotor_SetFootKd(int footIndex, double kd) {
    if (footIndex >= 0 && footIndex < MOTOR_FOOT) {
        gFootRuntime[footIndex].kd = kd;
    }
}