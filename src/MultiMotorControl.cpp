#include "MultiMotorConfig.h"
#include <ACAN_ESP32.h>
#include "IK.h"

// 实例化配置数组
MotorConfig gMotors[MOTOR_COUNT] = {
    {3, 0}, // 电机序号 0: NodeID = 3
    {4, 0}  // 电机序号 1: NodeID = 4
    // 如需增加电机，在此处添加 {5, 0}, 并修改 header 中的 MOTOR_COUNT
};



// 定义脚电机实例
MotorConfig gFootMotors[MOTOR_FOOT] = {
    {6, 0}  // 脚电机 0: NodeID = 6
    // 如需增加脚电机，在此处添加 {7, 0}, 并修改 header 中的 MOTOR_FOOT
};

// 每个电机独立的运行时状态
struct MotorRuntime {
    double current_ramp_pos;  // 当前平滑后的位置 (输出轴)
    double out_target_pos;    // 最终目标位置 (输出轴)
    double vel_limit;         // 速度限制
    double kp, kd;            // PID 参数
    bool sine_enabled;        // 正弦波开关
    double sine_amp, sine_freq;
    uint32_t last_heartbeat_check;
};

MotorRuntime gRuntime[MOTOR_COUNT];

// 脚电机运行时状态（只需要力矩控制）
struct FootMotorRuntime {
    double target_torque;     // 目标力矩
    double kp, kd;            // PID 参数
    uint32_t last_heartbeat_check;
};

FootMotorRuntime gFootRuntime[MOTOR_FOOT];

// ================= 内部回调函数 =================

void MotorBusSend(uint8_t busId, uint8_t canId, uint8_t *data, uint8_t dataSize) {
    CANMessage msg;
    msg.id = canId;
    msg.len = dataSize;
    memcpy(msg.data, data, dataSize);
    // 发送消息到 CAN 总线
    ACAN_ESP32::can.tryToSend(msg);
}

void MotorNotice(uint8_t busId, uint8_t nodeId, MW_CMD_ID cmdId) {
    // 可选：处理特定通知
}

// ================= 初始化 =================

void MultiMotor_Init() {
    Serial.begin(115200);
    delay(1000);
    Serial.println(">>> Multi-Motor System Starting...");

    // 1. 初始化 CAN 硬件
    ACAN_ESP32_Settings settings(CAN_BAUDRATE);
    settings.mTxPin = (gpio_num_t)CAN_TX_PIN;
    settings.mRxPin = (gpio_num_t)CAN_RX_PIN;
    
    if (ACAN_ESP32::can.begin(settings)) {
        Serial.println("❌ CAN Init Failed! Check wiring.");
        while(1) delay(1000);
    }
    Serial.printf("✅ CAN Init OK (TX:%d, RX:%d)\n", CAN_TX_PIN, CAN_RX_PIN);

    // 2. 注册并初始化所有电机
    for (int i = 0; i < MOTOR_COUNT; i++) {
        MotorConfig& cfg = gMotors[i];
        MotorRuntime& rt = gRuntime[i];

        // 分配内存
        cfg.dataPtr = new MW_MOTOR_DATA();
        memset(cfg.dataPtr, 0, sizeof(MW_MOTOR_DATA));

        // 配置访问结构体
        cfg.accessInfo.busId = cfg.busId;
        cfg.accessInfo.nodeId = cfg.motorId;
        cfg.accessInfo.motorData = cfg.dataPtr;
        cfg.accessInfo.sender = MotorBusSend;
        cfg.accessInfo.notifier = MotorNotice;
        
        // 注册到库
        MWRegisterMotor(cfg.accessInfo);

        // 发送初始化命令
        MWClearErrors(cfg.busId, cfg.motorId);
        MWSetLinearCount(cfg.busId, cfg.motorId, 0);
        MWSetAxisState(cfg.busId, cfg.motorId, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
        MWSetControllerMode(cfg.busId, cfg.motorId, MW_POSITION_CONTROL, MW_MIT_INPUT);

        // 初始化运行时变量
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
    // 初始化脚电机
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
        MWSetControllerMode(footCfg.busId, footCfg.motorId, MW_POSITION_CONTROL, MW_MIT_INPUT);
        
        footRt.target_torque = 0.0;
        footRt.kp = DEFAULT_KP;
        footRt.kd = DEFAULT_KD;
        footRt.last_heartbeat_check = 0;
        footCfg.isActive = true;
        
        Serial.printf("✅ Foot Motor[%d] Registered (NodeID: %d)\n", i, footCfg.motorId);
    }
    
    

    // 短暂延迟以获取初始编码器读数，同步斜坡起点
    delay(100);
    for (int i = 0; i < MOTOR_COUNT; i++) {
        float raw = gMotors[i].dataPtr->encoderEstimates.encoderPosEstimate;
        gRuntime[i].current_ramp_pos = raw / GEAR_RATIO;
        gRuntime[i].out_target_pos = gRuntime[i].current_ramp_pos;
    }

    Serial.println(">>> System Ready.");
    Serial.println("Commands: P<idx><val>, V<idx><val>, S<idx><1/0>");
    Serial.println("Ex: 'P0 1.5' -> Motor 0 (ID 3) to 1.5 revs");
    Serial.println("Ex: 'P1 0.5' -> Motor 1 (ID 4) to 0.5 revs");
}

// ================= 控制函数 =================

// 处理 CAN 数据
void MultiMotor_ProcessCAN() {
    CANMessage rxMsg;
    while (ACAN_ESP32::can.receive(rxMsg)) {
        // 将收到的数据分发给对应的电机处理逻辑
        // 注意：MWReceiver 通常根据 ID 内部处理，这里统一传入 Bus 0
        MWReceiver(CAN_BUS_ID, rxMsg.id, rxMsg.data);
    }
}

// 处理串口命令
void MultiMotor_ProcessSerial() {
    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        
        if (input.length() >= 2) {
            char cmd = input.charAt(0);
            int idx = input.charAt(1) - '0'; // 解析电机序号 (0 或 1)

            if (idx >= 0 && idx < MOTOR_COUNT) {
                MotorRuntime& rt = gRuntime[idx];
                String valStr = input.substring(2);
                valStr.trim();
                float val = valStr.toFloat();

                if (cmd == 'P') {
                    rt.out_target_pos = val;
                    rt.sine_enabled = false;
                    // 防止跳变：重置斜坡起点为当前位置
                    float raw = gMotors[idx].dataPtr->encoderEstimates.encoderPosEstimate;
                    rt.current_ramp_pos = raw / GEAR_RATIO;
                    Serial.printf("[CMD] M%d Target=%.2f\n", idx, val);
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

// 控制算法循环
static uint32_t lastTask = 0;
void MultiMotor_ControlLoop() {
    uint32_t now = millis();

    if (now - lastTask >= CONTROL_PERIOD_MS) {
        lastTask = now;

        for (int i = 0; i < MOTOR_COUNT; i++) {
            if (!gMotors[i].isActive) continue;

            MotorConfig& cfg = gMotors[i];
            MotorRuntime& rt = gRuntime[i];

            // A. 更新目标 (正弦波模式)
            if (rt.sine_enabled) {
                double t = now / 1000.0;
                rt.out_target_pos = rt.sine_amp * sin(2.0 * PI * rt.sine_freq * t);
            }

            // B. 斜坡平滑 (S-Curve 简化版)
            double max_step = rt.vel_limit * (CONTROL_PERIOD_MS / 1000.0);
            double error = rt.out_target_pos - rt.current_ramp_pos;

            if (error > max_step) rt.current_ramp_pos += max_step;
            else if (error < -max_step) rt.current_ramp_pos -= max_step;
            else rt.current_ramp_pos = rt.out_target_pos;

            // C. 坐标变换与协议修正
            // 1. 输出轴 -> 电机轴 (* GearRatio)
            // 2. 电机轴 -> 协议值 (* ScaleError)
            double real_motor_pos = rt.current_ramp_pos * GEAR_RATIO;
            double motor_target_pos = real_motor_pos * POS_SCALE_ERROR;

            // D. 状态看门狗
            if (cfg.dataPtr->heartBeat.currentState != MW_AXIS_STATE_CLOSED_LOOP_CONTROL) {
                if (now - rt.last_heartbeat_check >= 1000) {
                    rt.last_heartbeat_check = now;
                    MWSetAxisState(cfg.busId, cfg.motorId, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
                }
            }

            // E. 发送 MIT 控制指令
            MW_MIT_CTRL mitCmd;
            memset(&mitCmd, 0, sizeof(MW_MIT_CTRL));
            mitCmd.pos    = (float)motor_target_pos;
            mitCmd.vel    = 0.0;
            mitCmd.kp     = (float)rt.kp;
            mitCmd.kd     = (float)rt.kd;
            mitCmd.torque = 0.0;
            
            MWMitControl(cfg.busId, cfg.motorId, &mitCmd);
        }
        
        // 脚电机控制（纯力矩控制）
        for (int i = 0; i < MOTOR_FOOT; i++) {
            if (gFootMotors[i].isActive) {
                MotorConfig& footCfg = gFootMotors[i];
                FootMotorRuntime& footRt = gFootRuntime[i];
                
                // 状态看门狗
                if (footCfg.dataPtr->heartBeat.currentState != MW_AXIS_STATE_CLOSED_LOOP_CONTROL) {
                    if (now - footRt.last_heartbeat_check >= 1000) {
                        footRt.last_heartbeat_check = now;
                        MWSetAxisState(footCfg.busId, footCfg.motorId, MW_AXIS_STATE_CLOSED_LOOP_CONTROL);
                    }
                }
                
                // 发送力矩控制指令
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

// 监控打印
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
            
            Serial.printf("M%d(T:%.2f A:%.2f E:%.4f) ", 
                          i, gRuntime[i].out_target_pos, actual_out, err);
        }
        
        // 脚电机监控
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

// 设置目标位置
// void MultiMotor_SetTargetPos(int motorIndex, double targetPos) {
//     if (motorIndex >= 0 && motorIndex < MOTOR_COUNT) {
//         MotorRuntime& rt = gRuntime[motorIndex];
//         rt.out_target_pos = targetPos;
//         rt.sine_enabled = false;
//     }
// }

//输入弧度
void MultiMotor_SetTargetPos(int motorIndex, double targetRad) {
    if (motorIndex >= 0 && motorIndex < MOTOR_COUNT) {
        MotorRuntime& rt = gRuntime[motorIndex];
        rt.out_target_pos = targetRad/(2*PI);//弧度转圈数
        rt.sine_enabled = false;
        // 防止跳变：重置斜坡起点为当前位置
        // float raw = gMotors[motorIndex].dataPtr->encoderEstimates.encoderPosEstimate;
        // rt.current_ramp_pos = raw / GEAR_RATIO;
        // Serial.printf("[CMD] M%d Target=%.2f\n", motorIndex, targetPos);
    }
}

// 设置速度限制
void MultiMotor_SetVelLimit(int motorIndex, double velLimit) {
    if (motorIndex >= 0 && motorIndex < MOTOR_COUNT) {
        gRuntime[motorIndex].vel_limit = velLimit;
    }
}

// 设置目标速度
void MultiMotor_SetTargetVel(int motorIndex, double targetVel) {
    if (motorIndex >= 0 && motorIndex < MOTOR_COUNT) {
        MotorRuntime& rt = gRuntime[motorIndex];
        // 这里通过位置控制实现速度控制
        // 注意：这是一个简化实现，实际应用中可能需要更复杂的速度控制算法
        rt.vel_limit = fabs(targetVel);
        // 根据速度方向设置目标位置
        // 这里使用一个很大的目标位置，让电机持续向一个方向移动
        if (targetVel > 0) {
            rt.out_target_pos = 1000.0; // 正向最大位置
        } else if (targetVel < 0) {
            rt.out_target_pos = -1000.0; // 负向最大位置
        } else {
            // 速度为0时，保持当前位置
            float raw = gMotors[motorIndex].dataPtr->encoderEstimates.encoderPosEstimate;
            rt.out_target_pos = raw / GEAR_RATIO;
        }
    }
}

// ================= 脚电机控制接口 =================

// 设置脚电机目标力矩
void MultiMotor_SetFootTorque(int footIndex, double torque) {
    if (footIndex >= 0 && footIndex < MOTOR_FOOT) {
        gFootRuntime[footIndex].target_torque = torque;
    }
}

// 设置脚电机 KP 参数
// void MultiMotor_SetFootKp(int footIndex, double kp) {
//     if (footIndex >= 0 && footIndex < MOTOR_FOOT) {
//         gFootRuntime[footIndex].kp = kp;
//     }
// }

// 设置脚电机 KD 参数
// void MultiMotor_SetFootKd(int footIndex, double kd) {
//     if (footIndex >= 0 && footIndex < MOTOR_FOOT) {
//         gFootRuntime[footIndex].kd = kd;
//     }
// }