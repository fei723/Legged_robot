#ifndef LeggedRobot_h
#define LeggedRobot_h

#include <Arduino.h>
#include "filter.h"
#include "imu_driver.h"

#define CLAMP(x, lower, upper) (min(upper, max(x, lower)))
#define SCK_PIN            SCK
#define MOSI_PIN           MOSI
#define MISO_PIN           MISO
#define CS_PIN             D6          // IMU SPI CS

#define CAN_TX_PIN         GPIO_NUM_18  
#define CAN_RX_PIN         GPIO_NUM_17  

#define SBUS_RX            A0   
#define SBUS_TX            A1   

#define RXD1               D10
#define TXD1               D11

#define LED_Pin            D13
#define Buzzer_Pin         D13
#define buttonPin          D14
#define analogInPin        D12    // 电池电压检测


typedef struct {
  //限制
  float LimitLinearVelocity = 2.0;         //机器最大移动速度m/s
  float LimitAngleVelocity = 5.0;          //机器航向角速度 弧度每秒限制
  float LimitPitchAngle = 35.0;            //俯仰角度限制 度
  float LimitRollAngle = 15.0;             //横滚角度限制 度
  float MaxHigh = 0.37;                    //腿最高
  float MinLow = 0.13;                     //腿最低  
  float PostureRestrictions_x = 0.08;      //姿态 x ± 限制
  float DefaultHeight = 0.25;              //摇杆中间时的高度
  float ParallelHigh = 0.143331;           //大腿与机体平行高度
  //电机
  float JointAngleDeviation = 96.25619525; //关节角度偏差
  //机体
  float BodyWeight = 3.0;                  //身体重量
  float WheelTrack = 0.4118;               //轮距
  float thigh = 0.15;                      // 大腿长度m L1 L4
  float shank = 0.24;                      // 小腿长度m L2 L3
  float MotorSpacing = 0.085;              // 电机间距 L5

  float PayloadWeight = 0;                 //kg
  float PitchControlCompensation = 85;     //

  float AccOffsetX = 0;
  int JumpingState = 0;

} ConfigurationParameter_t; //配置参数

enum MotorID : uint8_t {
    LEFT_FRONT = 0,    // 左前电机
    LEFT_REAR = 1,     // 左后电机
    RIGHT_FRONT = 2,   // 右前电机
    RIGHT_REAR = 3,    // 右后电机
    LEFT_WHEEL = 4,    // 左轮电机
    RIGHT_WHEEL = 5,   // 右轮电机
    TOTAL_COUNT        // 电机总数
};

struct RobotStatus {
    union {
        uint16_t status_code;
        struct {
            uint16_t switched_on : 1;
            uint16_t model : 1;
            uint16_t PADDING : 14;
        };
    } status;
};

#pragma pack(push, 1)

typedef struct {
    uint8_t header1;
    uint8_t header2;
    uint16_t length;
    float linear_velocity;
    float angle_velocity;
    float leg_length;
    float pitch_angle;
    float roll_angle;
    uint16_t set;
    uint8_t count;
    uint16_t crc;
} ComWheelLegged_t;

typedef struct {
    float LeftWheelSpeed;
    float RightWheelSpeed;
    float Speed;
    float AngularVelocity;
} milemeter_t;

typedef struct {
    float accel[3];
    float gyro[3];
    float q0 = 1.0f;
    float q1 = 0.0f;
    float q2 = 0.0f;
    float q3 = 0.0f;
} ImuData_t;

typedef struct {
    float position;
    float velocity;
    float kp;
    float kd;
    float torque_ff;
} MIT_Command_Data_t;

typedef struct {
    uint8_t header1;
    uint8_t header2;
    uint16_t length;
    MIT_Command_Data_t MIT_Command_Data[6];
    uint16_t count;
    uint16_t crc;
} RX_MIT_Data_t;

typedef struct {
    float position;
    float velocity;
    float torque;
    float Temp;
} MIT_Feedback_Data_t;

typedef struct {
    uint8_t header1;
    uint8_t header2;
    uint16_t length;
    milemeter_t milemeter;
    ImuData_t ImuData;
    MIT_Feedback_Data_t MIT_Feedback_Data[6];
    int16_t SBUS_Channels_Data[10];
    RobotStatus Status;
    uint16_t count;
    uint16_t crc;
} ROS_body_t;

typedef struct {
    uint8_t header1;
    uint8_t header2;
    uint16_t length;
    MIT_Feedback_Data_t MIT_Feedback_Data[6];
    int16_t SBUS_Channels_Data[10];
    uint16_t count;
    uint16_t crc;
} ROS_body_t1;

#pragma pack(pop)

typedef struct {
    float input_velocity;
    float vel_setpoint;
    float velocity_ramp_rate;
} accelerated_speed;

typedef struct {
    float x;
    float y;
} Node;

typedef struct {
    float alphaLeft;
    float betaLeft;
    float alphaRight;
    float betaRight;
} JointAngles;

typedef struct {
  unsigned char rxbuf[30];
  unsigned char txbuf[30];
  unsigned char recstatu;
  unsigned char count;
  unsigned char packerflag;
  unsigned char dat;     
} Serial_t;

typedef struct {
  float MotorVelocityF[4];
  uint8_t MotorMode;
  int Serial1HZ;
  int Serial1count;

  float WheelTargetTorque[2];
  float LeftLegJointTargetAngle[2];
  float RightLegJointTargetAngle[2];
  float TargetPitchingAngle;
  float TargetRollAngle;
  float TargetPosition_x;
  float TargetMovementSpeed_x;
  float TargetMovementSpeed_x_f;
  float TargetRoll;
  float TargetRoll_f;
  float TargetPitching_differential;
  float TargetYaw;  
  float SetRoll;
 
  Node LeftPlace;
  Node RightPlace;
  Node LeftPlace_p;
  Node RightPlace_p;  
  Node barycenter_p;  
  Node barycenter_last;
  Node barycenter_p_v;

  int LegOffGround[3];
  float WheelSpeed[2];
  float WheelSpeed_f[2];
  int JumpingStep;

  accelerated_speed PitchAngleSlope; 
  milemeter_t milemeter;
  ImuData_t ImuData;
} body_t;

typedef union {
  struct {
    float x;
    float y;
    float z;
  };
  float axis[3];
} Axis3f;

typedef struct {
  Axis3f accf;
  Axis3f gyrof;  
  Axis3f acc;
  Axis3f gyro;  
  float roll;
  float pitch;
  float yaw;
  float temp;
} attitude_t;

typedef struct {
  Axis3f acc;
  Axis3f gyro; 
  float roll;
  float pitch;
  float yaw;
  float servo1;
  float servo2;
  float servo3;
  float servo4;
} zeroBias_t;

class MyPIDController {
  public:
    float Kp;
    float Ki;
    float Kd;
    float deriv;
    float integral;
    float previousError;
    float iLimit;
    float outputLimit;
    float outP;
    float outI;
    float outD;    
    float output;
    float error;
    float enableDFilter;
    int EnablePoints;
    biquadFilter_t dFilter;
    float cutoffFreq;
  
    MyPIDController(float p, float i, float d, float iLimit, float outputLimit,float dt, float EnableDFilter, float CutoffFreq) {
      Kp = p; Ki = i; Kd = d;
      EnablePoints = 1;
      enableDFilter = EnableDFilter;
      integral = iLimit;
      previousError = outputLimit;
      cutoffFreq = CutoffFreq;
      if ((int)enableDFilter==1) {
        biquadFilterInitLPF(&dFilter, (1.0f/dt), (unsigned int)cutoffFreq);
      }      
    }

    float compute(float Error, float dt) {
      error = Error;
      if(EnablePoints==1) integral += error * dt;

      if (iLimit != 0) {
        if(integral>iLimit) integral = iLimit;
        if(integral<(-iLimit)) integral = -iLimit;
      }

      deriv = (error - previousError) / dt;
      if (enableDFilter==1) {
        deriv = biquadFilterApply(&dFilter, deriv);
      }
      
      outP = Kp * error;
      outI = Ki * integral;
      outD = Kd * deriv;

      output = outP + outI + outD;
      previousError = error;

      if (outputLimit != 0) {
        output = constrain(output, -outputLimit, outputLimit);
      }
      return output;
    }

    void setPID(float p, float i, float d, float iLimit, float outputLimit,float dt, float EnableDFilter, float CutoffFreq) {
      Kp = p; Ki = i; Kd = d;
      enableDFilter = EnableDFilter;
      integral = iLimit;
      previousError = outputLimit;
      cutoffFreq = CutoffFreq;
      if ((int)enableDFilter) {
        biquadFilterInitLPF(&dFilter, (1.0f/dt), (unsigned int)cutoffFreq);
      }    
    }
};

extern ConfigurationParameter_t ConfigurationParameter;

// 主循环与初始化声明，供 main.cpp 调用
void Robot_Setup();
void Robot_Loop();

#endif