#include <Arduino.h>
#include <SimpleFOC.h>
#include <Preferences.h>
#include "FUTABA_SBUS.h"
#include "motor_mit.h"
#include "robot_config.h"
#include "imu_driver.h"
#include "mahony_filter.h" 



int KEY_state = 1;

Commander command = Commander(DEBUG);
ConfigurationParameter_t ConfigurationParameter;

int robot_mode = 0;
float fused_velocity_x = 0.0;
float Motor_KP = 0;
float Motor_KD = 0;
float TargetLegLength = 0;
float LegLength = ConfigurationParameter.DefaultHeight;
float BarycenterX = 0;
float BodyPitching = 0;
float BodyRoll = 0;
float MovementSpeed = 0;
float BodyTurn = 0;
float SlideStep = 0;
float BodyX = 0;
int RobotTumble = 0;

RX_MIT_Data_t RX_MIT_Data;
body_t body;
ROS_body_t ROS_body;
ROS_body_t1 ROS_body1;

unsigned long RX_error = 0;
unsigned int RX_error_hz = 0;

ComWheelLegged_t RosComWheelLegged;
int RosMessageSign = 0;

float bodyH = ConfigurationParameter.DefaultHeight;
float bodyRoll = 0;

float LegLength_f = ConfigurationParameter.DefaultHeight;
float BarycenterX_f = 0;
float BodyPitching_f = 0;
float BodyRoll_f = 0;
float MovementSpeed_f = 0;
float BodyTurn_f = 0;
float SlideStep_f = 0;
float BodyX_f = 0;
biquadFilter_t FilterLPF[15];

float cutoffFreq = 200;
float enableDFilter = 1;
float LpfOut[6];

void CutoffFreq(char* cmd) { command.scalar(&cutoffFreq, cmd); }
void EnableDFilter(char* cmd) { command.scalar(&enableDFilter, cmd); }

int LED_HL = 1;
int LED_count = 0;
int LED_dt = 100;
int sensorValue = 0;
biquadFilter_t VoltageFilterLPF;
biquadFilter_t WheelSpeedFilterLPF[2];

uint16_t VoltageADC = 0;
float VoltageADCf = 0;
float Voltage = 0;

// IMU 实例
ICM45686 imu(CS_PIN);
MahonyFilter mahonyFilter(0.4f, 0.001f);

float roll_ok;
float pitch_ok;
float yaw_ok;
zeroBias_t zeroBias;
unsigned long timestamp_prev = 0;
float IMUtime_dt = 0;
float imu_roll = 0;
float imu_pitch = 0;
float imu_yaw = 0;
float imu_accel_x = 0;
float imu_accel_y = 0;
float imu_accel_z = 0;
float imu_gyro_x = 0;
float imu_gyro_y = 0;
float imu_gyro_z = 0;

float RATE_HZ_last = 1000.0f;
float LPF_CUTOFF_FREQ_last = 50.0f;
float RATE_HZ = 1000.0f;
float LPF_CUTOFF_FREQ = 50.0f;
biquadFilter_t ImuFilterLPF[6];

void ImuRATE_HZ(char* cmd) { command.scalar(&RATE_HZ, cmd); }
void ImuLPF_CUTOFF_FREQ(char* cmd) { command.scalar(&LPF_CUTOFF_FREQ, cmd); }
void Target_Leg_Length(char* cmd) { command.scalar(&TargetLegLength, cmd); }

float angleGyroX, angleGyroY, angleGyroZ, angleAccX, angleAccY;
float angleX, angleY, angleZ;
float accCoef = 0.02f;
float gyroCoef = 0.98f;

Preferences preferences;
float zeroBiasFlash[10];
const char* zeroBiasKeys[10] = {
  "roll", "pitch", "gyroX", "gyroY", "gyroZ",
  "servoAngle1", "servoAngle2", "servoAngle3", "servoAngle4", "accOffsetX"
};

const int CALL_COUNT = 100;
int callCounter = 0;

void zeroBias_servo1(char* cmd) { command.scalar(&zeroBias.servo1, cmd); }
void zeroBias_servo2(char* cmd) { command.scalar(&zeroBias.servo2, cmd); }
void zeroBias_servo3(char* cmd) { command.scalar(&zeroBias.servo3, cmd); }
void zeroBias_servo4(char* cmd) { command.scalar(&zeroBias.servo4, cmd); }

FUTABA_SBUS sBus;
int sbus_dt_ms = 0;
int sbus_swa = 0;
int sbus_swb = 0;
int sbus_swc = 0;
int sbus_swd = 0;
float sbus_vra = 0;
float sbus_vrb = 0;
float sbus_vraf = 0;
float sbus_vrbf = 0;

#define SBUS_chMax 1792
#define SBUS_chMin 192

float Select = 0;
float CalibrationSelect = 0;
float PidCoefficient = 1;

PIDController AnglePid (2, 0, 7 , 0 , 0);
PIDController SpeedPid (1.1, 1.1, 0 , 0 , 1.3);
PIDController YawPid   (0.6, 2.5, 0 , 0 , 0);
PIDController RollPid  (0.003, 0.03, 0.00008 , 0 , 3.5);

float PidDt = 0.01;
MyPIDController Angle_Pid(0, 0, 0, 0, 11, PidDt, 0, 0);
MyPIDController Speed_Pid(0, 0, 0, 0, 0.1, PidDt, 0, 0);
MyPIDController Yaw_Pid  (0, 0, 0, 0, 0, PidDt, 0, 0);
MyPIDController Roll_Pid (0, 0, 0, 0, 0.1, PidDt, 0, 0);
MyPIDController Pitching_Pid (0, 0, 0, 0, 0, PidDt, 0, 0);

void TwoKp(char* cmd) { command.scalar(&mahonyFilter.twoKp, cmd); }
void TwoKi(char* cmd) { command.scalar(&mahonyFilter.twoKi, cmd); }
void KeyScalar(char* cmd) { command.scalar(&Select, cmd); }
void KeyCalibration(char* cmd) { command.scalar(&CalibrationSelect, cmd); }
void CbAnglePid(char* cmd) { command.pid(&AnglePid, cmd); }
void CbSpeedPid(char* cmd) { command.pid(&SpeedPid, cmd); }
void CbYawPid(char* cmd) { command.pid(&YawPid, cmd); }
void CbRollPid(char* cmd) { command.pid(&RollPid, cmd); }

float Motor1_voltage_compensation = 0;
float Motor2_voltage_compensation = 0;
double Motor1_place_last = 0;
float Motor1_Velocity = 0;
float Motor1_Velocity_f = 0;
double Motor2_place_last = 0;
float Motor2_Velocity = 0;
float Motor2_Velocity_f = 0;
float Motor1_Target = 0;
float Motor2_Target = 0;

float time_dt = 0;
unsigned long now_us = 0;
unsigned long now_us1 = 0;
unsigned long now_us2 = 0;

int RXsbus();
int RightInverseKinematics(float x, float y, float p, float* ax);
int LeftInverseKinematics(float x, float y, float p, float* ax);
void print_data(void);
void ImuUpdate(void);
void FlashSave(int sw);
void FlashInit(void);
void PIDcontroller_angle(float dt);
void PIDcontroller_posture(float dt);
void RemoteControlFiltering(void);
void ReadVoltage(void);
void PidParameter(void);
void Robot_Tumble(void);
float rotationsPerSecondToMetersPerSecond(float rotationsPerSecond);
void command_init(void);

float SpeedController(float TargetAcc);
float BalanceController(float error, float p ,float dt);
float calculateAngularVelocity(float currentAngle, float dt);
void MilemeterCalculate(void);

void command_init(void) {
  // 修复6：强制转换字符串常量消除警告
  command.add('A', zeroBias_servo1, (char*)"my zeroBias_servo1");
  command.add('B', zeroBias_servo2, (char*)"my zeroBias_servo2");
  command.add('C', zeroBias_servo3, (char*)"my zeroBias_servo3");
  command.add('D', zeroBias_servo4, (char*)"my zeroBias_servo4");
  command.add('H', ImuRATE_HZ, (char*)"my ImuRATE_HZ");
  command.add('Z', ImuLPF_CUTOFF_FREQ, (char*)"my ImuLPF_CUTOFF_FREQ");
  command.add('Q', TwoKp, (char*)"my TwoKp");
  command.add('I', TwoKi, (char*)"my TwoKi");
  command.add('K', KeyScalar, (char*)"my Select");
  command.add('E', KeyCalibration, (char*)"my CalibrationSelect");
  command.add('F', CutoffFreq, (char*)"my CutoffFreq");
  command.add('J', EnableDFilter, (char*)"my EnableDFilter");
  command.add('P', CbAnglePid, (char*)"my AnglePid");
  command.add('S', CbSpeedPid, (char*)"my SpeedPid");
  command.add('Y', CbYawPid, (char*)"my YawPid");
  command.add('R', CbRollPid, (char*)"my RollPid");
  command.add('O', Target_Leg_Length, (char*)"my Target_Leg_Length");
}

void ConfigurationParameterInit(void) {
  // 固化长大臂机型参数
  ConfigurationParameter.LimitLinearVelocity = 2.0;
  ConfigurationParameter.LimitAngleVelocity = 5.0;
  ConfigurationParameter.LimitPitchAngle = 35.0;
  ConfigurationParameter.LimitRollAngle = 15.0;
  ConfigurationParameter.MaxHigh = 0.37;
  ConfigurationParameter.MinLow = 0.13;  
  ConfigurationParameter.PostureRestrictions_x = 0.08;
  ConfigurationParameter.DefaultHeight = 0.25;
  ConfigurationParameter.ParallelHigh = 0.143331;
  ConfigurationParameter.JointAngleDeviation = 96.25619525;
  ConfigurationParameter.BodyWeight = 3.0;
  ConfigurationParameter.WheelTrack = 0.4118;
  ConfigurationParameter.thigh = 0.15;
  ConfigurationParameter.shank = 0.24;
  ConfigurationParameter.MotorSpacing = 0.085;
  ConfigurationParameter.PitchControlCompensation = 85;
  ConfigurationParameter.PayloadWeight = 0;
}

float mapf(long x, long in_min, long in_max, float out_min, float out_max) {
  long divisor = (in_max - in_min);
  if (divisor == 0) return -1;
  return (x - in_min) * (out_max - out_min) / divisor + out_min;
}

float mapff(float x, float in_min, float in_max, float out_min, float out_max) {
  float divisor = (in_max - in_min);
  if (divisor == 0) return -1;
  return (x - in_min) * (out_max - out_min) / divisor + out_min;
}

void InitRosData(void) {
  RosComWheelLegged.linear_velocity = 0;
  RosComWheelLegged.angle_velocity = 0;
  RosComWheelLegged.leg_length = ConfigurationParameter.DefaultHeight;
  RosComWheelLegged.pitch_angle = 0;
  RosComWheelLegged.roll_angle = 0;
}

float constrainFloat(float value, float minVal, float maxVal) {
  if (value < minVal) return minVal;
  else if (value > maxVal) return maxVal;
  else return value;
}

int RXsbus() {
  static unsigned long now_ms = millis();
  static int sign = 0;
  sBus.FeedLine();
  if (sBus.toChannels == 1) {
    if(sign<21) sign++;
    sbus_dt_ms = millis()-now_ms;
    now_ms = millis();
    sBus.UpdateChannels();
    sBus.toChannels = 0;
    for (int i = 0; i < 10; i++) ROS_body.SBUS_Channels_Data[i] = sBus.channels[i];

    sbus_swa = map(sBus.channels[4], SBUS_chMin, SBUS_chMax, 0, 2);
    sbus_swb = map(sBus.channels[5], SBUS_chMin, SBUS_chMax, 0, 1);
    sbus_swc = map(sBus.channels[6], SBUS_chMin, SBUS_chMax, 0, 1);
    sbus_swd = map(sBus.channels[7], SBUS_chMin, SBUS_chMax, 0, 2);
    sbus_vra = mapf(sBus.channels[8], SBUS_chMin, SBUS_chMax, -5, 5);
    sbus_vrb = mapf(sBus.channels[9], SBUS_chMin, SBUS_chMax, -5, 5);
    Motor_KP = mapf(sBus.channels[8], SBUS_chMin, SBUS_chMax, 0, 25);
    Motor_KD = mapf(sBus.channels[8], SBUS_chMin, SBUS_chMax, 0, 1);
    
    ConfigurationParameter.PayloadWeight = mapf(sBus.channels[9], SBUS_chMin, SBUS_chMax, 0, 5);
     
    if((sbus_swa==2)&&(RosMessageSign==1)) {
      body.TargetMovementSpeed_x = constrain(RosComWheelLegged.linear_velocity, -ConfigurationParameter.LimitLinearVelocity, ConfigurationParameter.LimitLinearVelocity);
      body.TargetYaw = constrain(RosComWheelLegged.angle_velocity,-ConfigurationParameter.LimitAngleVelocity,ConfigurationParameter.LimitAngleVelocity); 
      LegLength = constrain(RosComWheelLegged.leg_length,ConfigurationParameter.MinLow, ConfigurationParameter.MaxHigh);
      BodyPitching = constrain(RosComWheelLegged.pitch_angle,-ConfigurationParameter.LimitPitchAngle, ConfigurationParameter.LimitPitchAngle);
      body.TargetRoll = constrain(RosComWheelLegged.roll_angle,-ConfigurationParameter.LimitRollAngle, ConfigurationParameter.LimitRollAngle);  
    } else {
      body.TargetMovementSpeed_x = mapf(sBus.channels[2], SBUS_chMin, SBUS_chMax, -ConfigurationParameter.LimitLinearVelocity, ConfigurationParameter.LimitLinearVelocity);
      body.TargetYaw = -mapf(sBus.channels[3], SBUS_chMin, SBUS_chMax, -ConfigurationParameter.LimitAngleVelocity, ConfigurationParameter.LimitAngleVelocity);
      if (sbus_swd == 0) {
        LegLength = mapf(sBus.channels[1], SBUS_chMin, SBUS_chMax, ConfigurationParameter.MinLow, ConfigurationParameter.MaxHigh);
        body.TargetRoll = mapf(sBus.channels[0], SBUS_chMin, SBUS_chMax, -ConfigurationParameter.LimitRollAngle, ConfigurationParameter.LimitRollAngle);
        BodyPitching = 0;
      } else if (sbus_swd == 1) {
        LegLength = mapf(sBus.channels[1], SBUS_chMin, SBUS_chMax, ConfigurationParameter.MinLow, ConfigurationParameter.MaxHigh);
        body.TargetRoll = 0;
        BodyPitching = mapf(sBus.channels[0], SBUS_chMin, SBUS_chMax, -ConfigurationParameter.LimitPitchAngle, ConfigurationParameter.LimitPitchAngle);
      } else if (sbus_swd == 2) {
      }      
    }
    PidCoefficient = 1;
    if(Voltage<=6.2) { DEBUG.print(" Voltage:"); DEBUG.println(Voltage, 5); }
  }
  return sign;
}

float ArcToAngle(float arc) { return arc * (180 / PI); }
float AngleToArc(float angle) { return angle * (PI / 180); }

void forwardKinematics(Node * LeftPlace, Node * RightPlace, JointAngles * jointAngles) {
  float alpha, beta, theta1, theta2, selectedTheta;
  Node A, C;
  float L1 = ConfigurationParameter.thigh;
  float L2 = ConfigurationParameter.shank;
  float L3 = ConfigurationParameter.shank;
  float L4 = ConfigurationParameter.thigh;
  float L5 = ConfigurationParameter.MotorSpacing;
   
  alpha = degreesToRadians(180-jointAngles->alphaRight);
  beta = degreesToRadians(jointAngles->betaRight);
  A.x = L1 * cos(alpha); A.y = L1 * sin(alpha);
  C.x = L5 + L4 * cos(beta); C.y = L4 * sin(beta);
  
  float aRight = 2 * (A.x - C.x) * L2;
  float bRight = 2 * (A.y - C.y) * L2;
  float lRight = sqrt((A.x - C.x) * (A.x - C.x) + (A.y - C.y) * (A.y - C.y));
  float cRight = (L3 * L3 - L2 *L2 - lRight * lRight);
  
  theta1 = 2 * atan((bRight + sqrt((bRight * bRight) + (aRight * aRight) - (cRight * cRight)))/(aRight + cRight));
  theta2 = 2 * atan((bRight - sqrt((bRight * bRight) + (aRight * aRight) - (cRight * cRight)))/(aRight + cRight));
  
  theta1 = (theta1 >= 0) ? theta1 : (theta1 + 2 * PI);
  theta2 = (theta2 >= 0) ? theta2 : (theta2 + 2 * PI);
  selectedTheta = (theta1 >= PI / 2) ? theta2 : theta1;

  RightPlace->x = A.x + L2 * cos(selectedTheta) - 0.0425f;;
  RightPlace->y = A.y + L2 * sin(selectedTheta);

  alpha = degreesToRadians(180-jointAngles->alphaLeft);
  beta = degreesToRadians(jointAngles->betaLeft);
  A.x = L1 * cos(alpha); A.y = L1 * sin(alpha);
  C.x = L5 + L4 * cos(beta); C.y = L4 * sin(beta);
   
  float aLeft = 2 * (A.x - C.x) * L2;
  float bLeft = 2 * (A.y - C.y) * L2;
  float lLeft = sqrt((A.x - C.x) * (A.x - C.x) + (A.y - C.y) * (A.y - C.y));
  float cLeft = (L3 * L3 - L2 *L2 - lLeft * lLeft);

  theta1 = 2 * atan((bLeft + sqrt((aLeft * aLeft) + (bLeft * bLeft) - (cLeft * cLeft)))/(aLeft + cLeft));
  theta2 = 2 * atan((bLeft - sqrt((aLeft * aLeft) + (bLeft * bLeft) - (cLeft * cLeft)))/(aLeft + cLeft));
 
  theta1 = (theta1 >= 0) ? theta1 : (theta1 + 2 * PI);
  theta2 = (theta2 >= 0) ? theta2 : (theta2 + 2 * PI);
  selectedTheta = (theta1 >= PI / 2) ? theta2 : theta1;
   
  LeftPlace->x = A.x + L2 * cos(selectedTheta) - 0.0425f;
  LeftPlace->y = A.y + L2 * sin(selectedTheta);
}

int RightInverseKinematics(float x, float y, float p, float* ax) { 
  x = constrain(x, -ConfigurationParameter.PostureRestrictions_x, ConfigurationParameter.PostureRestrictions_x);
  y = constrain(y, ConfigurationParameter.MinLow, ConfigurationParameter.MaxHigh);
  int error = 0;
  float AB = ConfigurationParameter.thigh;
  float BC = ConfigurationParameter.shank;
  float OA = ConfigurationParameter.MotorSpacing/2.0f;
  float aOCF, aOCF2, aAOC, OC, OF, FC, AC, aOAC, aOCA, aBAC, aBAG, OE = OA, aEOC, EC, aOCE, aOEC, aDEC, aDEH;
  float pitch, x1, y1;

  pitch = AngleToArc(p);
  x1 = x * cosf(pitch) - y * sinf(pitch);
  y1 = x * sinf(pitch) + y * cosf(pitch);
  OF = x1; FC = y1;
  //关节1
  OC = sqrtf(pow(OF, 2) + pow(FC, 2));
  if (AC >= (AB + BC)) return error = 1;
  aOCF = asinf(OF / OC);
  aAOC = AngleToArc(90) + aOCF;

  AC = sqrtf(pow(OA, 2) + pow(OC, 2) - 2 * OA * OC * cos(aAOC));
  aOCA = acosf((pow(OC, 2) + pow(AC, 2) - pow(OA, 2)) / (2 * OC * AC));
  aOAC = PI - aOCA - aAOC;
  aBAC = acos((pow(AB, 2) + pow(AC, 2) - pow(BC, 2)) / (2 * AB * AC));
  aBAG = PI - aBAC - aOAC;
  //关节2
  aOCF2 = -aOCF;
  aEOC = AngleToArc(90) + aOCF2;

  EC = sqrtf(pow(OE, 2) + pow(OC, 2) - 2 * OE * OC * cos(aEOC));
  if (EC >= (AB + BC)) return error = 2;
  aOCE = acosf((pow(OC, 2) + pow(EC, 2) - pow(OE, 2)) / (2 * OC * EC));
  aOEC = PI - aOCE - aEOC;
  aDEC = acos((pow(AB, 2) + pow(EC, 2) - pow(BC, 2)) / (2 * AB * EC));
  aDEH = PI - aDEC - aOEC;
  ax[1] = ArcToAngle(aDEH);
  ax[0] = ArcToAngle(aBAG);

  return error;
}

int LeftInverseKinematics(float x, float y, float p, float* ax) {
  x = constrain(x, -ConfigurationParameter.PostureRestrictions_x, ConfigurationParameter.PostureRestrictions_x);
  y = constrain(y, ConfigurationParameter.MinLow, ConfigurationParameter.MaxHigh);
  x = -x; p = -p;
  int error = 0;
  float AB = ConfigurationParameter.thigh;
  float BC = ConfigurationParameter.shank;
  float OA = ConfigurationParameter.MotorSpacing/2.0f;
  float aOCF, aOCF2, aAOC, OC, OF, FC, AC, aOAC, aOCA, aBAC, aBAG, OE = OA, aEOC, EC, aOCE, aOEC, aDEC, aDEH;
  float pitch, x1, y1;

  pitch = AngleToArc(p);
  x1 = x * cosf(pitch) - y * sinf(pitch);
  y1 = x * sinf(pitch) + y * cosf(pitch);
  OF = -x1; FC = y1;

  OC = sqrtf(pow(OF, 2) + pow(FC, 2));
  aOCF = asinf(OF / OC);
  aAOC = AngleToArc(90) + aOCF;

  AC = sqrtf(pow(OA, 2) + pow(OC, 2) - 2 * OA * OC * cos(aAOC));
  if (AC >= (AB + BC)) return error = 1;
  
  aOCA = acosf((pow(OC, 2) + pow(AC, 2) - pow(OA, 2)) / (2 * OC * AC));
  aOAC = PI - aOCA - aAOC;
  aBAC = acos((pow(AB, 2) + pow(AC, 2) - pow(BC, 2)) / (2 * AB * AC));
  aBAG = PI - aBAC - aOAC;

  aOCF2 = -aOCF;
  aEOC = AngleToArc(90) + aOCF2;

  EC = sqrtf(pow(OE, 2) + pow(OC, 2) - 2 * OE * OC * cos(aEOC));
  if (EC >= (AB + BC)) return error = 2;
    
  aOCE = acosf((pow(OC, 2) + pow(EC, 2) - pow(OE, 2)) / (2 * OC * EC));
  aOEC = PI - aOCE - aEOC;
  aDEC = acos((pow(AB, 2) + pow(EC, 2) - pow(BC, 2)) / (2 * AB * EC));
  aDEH = PI - aDEC - aOEC;
  ax[1] = ArcToAngle(aDEH);
  ax[0] = ArcToAngle(aBAG);
  
  return error;
}

void ImuUpdate(void) {
  if (imu.update()) {
    mahonyFilter.update(
      imu.gyroX * PI / 180.0f,
      imu.gyroY * PI / 180.0f,
      imu.gyroZ * PI / 180.0f,
      imu.accelX,
      imu.accelY,
      imu.accelZ
    );
    
    mahonyFilter.getEulerAnglesDegrees(imu_roll, imu_pitch, imu_yaw);
    
    roll_ok = imu_roll - zeroBias.roll;
    pitch_ok = imu_pitch - zeroBias.pitch;
    yaw_ok = imu_yaw - zeroBias.yaw;

    imu_accel_x = imu.accelX;
    imu_accel_y = imu.accelY;
    imu_accel_z = imu.accelZ;
    imu_gyro_x = imu.gyroX * PI / 180.0f;
    imu_gyro_y = imu.gyroY * PI / 180.0f;
    imu_gyro_z = imu.gyroZ * PI / 180.0f;
    
    ROS_body.ImuData.gyro[0] = imu_gyro_x;
    ROS_body.ImuData.gyro[1] = imu_gyro_y;
    ROS_body.ImuData.gyro[2] = imu_gyro_z;
    ROS_body.ImuData.accel[0] = imu_accel_x;
    ROS_body.ImuData.accel[1] = imu_accel_y;
    ROS_body.ImuData.accel[2] = imu_accel_z;
  }
}

void FlashInit(void) {
  preferences.begin("preferences", false);
  zeroBias.roll = preferences.getFloat(zeroBiasKeys[0], 0.0);
  zeroBias.pitch = preferences.getFloat(zeroBiasKeys[1], 0.0);
  zeroBias.yaw = preferences.getFloat(zeroBiasKeys[2], 0.0);

  ConfigurationParameter.AccOffsetX = preferences.getFloat(zeroBiasKeys[9], 0.0);

  zeroBias.servo1 = ConfigurationParameter.JointAngleDeviation;
  zeroBias.servo2 = ConfigurationParameter.JointAngleDeviation;
  zeroBias.servo3 = ConfigurationParameter.JointAngleDeviation;
  zeroBias.servo4 = ConfigurationParameter.JointAngleDeviation;
  preferences.end();
}

void calculateZeroBias() {
  static float rollSum = 0;
  static float pitchSum = 0;
  static float yawSum = 0;
  rollSum += imu_roll;
  pitchSum += imu_pitch;
  yawSum += imu_yaw;
  callCounter++;

  if (callCounter >= CALL_COUNT) {
    zeroBias.roll = rollSum / CALL_COUNT;
    zeroBias.pitch = pitchSum / CALL_COUNT;
    zeroBias.yaw = yawSum / CALL_COUNT;

    preferences.begin("preferences", false);
    zeroBiasFlash[0] = zeroBias.roll;
    preferences.putFloat(zeroBiasKeys[0], zeroBiasFlash[0]);
    zeroBiasFlash[1] = zeroBias.pitch;
    preferences.putFloat(zeroBiasKeys[1], zeroBiasFlash[1]);
    zeroBiasFlash[2] = zeroBias.yaw;
    preferences.putFloat(zeroBiasKeys[2], zeroBiasFlash[2]);
    zeroBias.roll = preferences.getFloat(zeroBiasKeys[0], 0.0);
    zeroBias.pitch = preferences.getFloat(zeroBiasKeys[1], 0.0);
    zeroBias.yaw = preferences.getFloat(zeroBiasKeys[2], 0.0);
    preferences.end();

    rollSum = 0;
    pitchSum = 0;
    yawSum = 0;
    callCounter = 0;
    CalibrationSelect = 0;
  }
}

void calculateAccBias() {
  static float AccSumX = 0;
  AccSumX += imu_accel_x;
  callCounter++;

  if (callCounter >= CALL_COUNT) {
    ConfigurationParameter.AccOffsetX = (float)AccSumX / CALL_COUNT;
    preferences.begin("preferences", false);
    preferences.putFloat(zeroBiasKeys[9], ConfigurationParameter.AccOffsetX);
    ConfigurationParameter.AccOffsetX = preferences.getFloat(zeroBiasKeys[9], 0.0);
    preferences.end();

    AccSumX = 0;
    callCounter = 0;
    CalibrationSelect = 0;
  }
}

void FlashSave(int sw) {
  static float servo1_last = zeroBias.servo1;
  static float servo2_last = zeroBias.servo2;
  static float servo3_last = zeroBias.servo3;
  static float servo4_last = zeroBias.servo4;

  switch (sw) {
    case 1:
      calculateZeroBias();
      CalibrationSelect = 0;
      break;

    case 2:
      calculateZeroBias();
      break;

    case 3:
      preferences.begin("preferences", false);
      if (zeroBias.servo1 != servo1_last) {
        servo1_last = zeroBias.servo1;
        preferences.putFloat(zeroBiasKeys[5], zeroBias.servo1);
        zeroBias.servo1 = preferences.getFloat(zeroBiasKeys[5], 0.0);
      }
      if (zeroBias.servo2 != servo2_last) {
        servo2_last = zeroBias.servo2;
        preferences.putFloat(zeroBiasKeys[6], zeroBias.servo2);
        zeroBias.servo2 = preferences.getFloat(zeroBiasKeys[6], 0.0);
      }
      if (zeroBias.servo3 != servo3_last) {
        servo3_last = zeroBias.servo3;
        preferences.putFloat(zeroBiasKeys[7], zeroBias.servo3);
        zeroBias.servo3 = preferences.getFloat(zeroBiasKeys[7], 0.0);
      }
      if (zeroBias.servo4 != servo4_last) {
        servo4_last = zeroBias.servo4;
        preferences.putFloat(zeroBiasKeys[8], zeroBias.servo4);
        zeroBias.servo4 = preferences.getFloat(zeroBiasKeys[8], 0.0);
      }
      preferences.end();
      break;

    case 4:
      calculateAccBias();
      break;
    default:
      break;
  }
}

void print_data(void) {
  switch ((int)Select) {
    case 1:
      DEBUG.print(" Roll:"); DEBUG.print(imu_roll);
      DEBUG.print(" Pitch:"); DEBUG.print(imu_pitch);
      DEBUG.print(" Yaw:"); DEBUG.println(imu_yaw);
      break;
    case 2:
      DEBUG.print(" Accel X:"); DEBUG.print(imu_accel_x);
      DEBUG.print(" Y:"); DEBUG.print(imu_accel_y);
      DEBUG.print(" Z:"); DEBUG.println(imu_accel_z);
      break;
    case 3:
      DEBUG.print(" Gyro X:"); DEBUG.print(imu_gyro_x);
      DEBUG.print(" Y:"); DEBUG.print(imu_gyro_y);
      DEBUG.print(" Z:"); DEBUG.println(imu_gyro_z);
      break;
    default:
      break;
  }
}

float BodyPitchingCorrect(float x) {
  return 0.000004*x*x + 0.0004*x - 0.0008;
}

void PIDcontroller_posture(float dt) {
  static int sign = 0;
  if(sign<3) sign++;
  
  Roll_Pid.Kp = RollPid.P;
  Roll_Pid.Ki = RollPid.I;
  Roll_Pid.Kd = RollPid.D;
  Roll_Pid.iLimit = RollPid.limit;

  float TargetBodyRoll = body.TargetRoll_f; 
  if(sbus_swd==2) TargetBodyRoll = 0;
  float RollError = -roll_ok + TargetBodyRoll;
  if(sbus_swc == 1) {
      Roll_Pid.compute(RollError, dt);    
  } else {
      Roll_Pid.output = 0;
      Roll_Pid.integral = 0;
  }

  Speed_Pid.Kp = SpeedPid.P*PidCoefficient;
  Speed_Pid.Ki = SpeedPid.I*PidCoefficient;
  Speed_Pid.Kd = SpeedPid.D;
  Speed_Pid.iLimit = SpeedPid.limit;

  if(Speed_Pid.Kp>SpeedPid.P) Speed_Pid.Kp = SpeedPid.P;
  if(Speed_Pid.Ki>SpeedPid.I) Speed_Pid.Ki = SpeedPid.I;
    
  float speedError = (Motor1_Velocity_f + Motor2_Velocity_f) * 0.5 - body.TargetMovementSpeed_x_f + (body.TargetPitching_differential/ConfigurationParameter.PitchControlCompensation); 
  if(ConfigurationParameter.JumpingState==1) {
    float speedAcc = Speed_Pid.compute(-speedError, dt);
    body.TargetPosition_x = SpeedController(speedAcc);    
  }
    
  float Speed = (Motor1_Velocity_f + Motor2_Velocity_f) * 0.5;
  if((abs(Speed)<0.1)&&(abs(body.TargetMovementSpeed_x_f)<0.001)&&(abs(body.TargetYaw)<0.1)&&(LegLength<(ConfigurationParameter.DefaultHeight+0.01))&&(abs(BodyPitching)<0.1)) {
    AnglePid.P = 4;
  } else {
    AnglePid.P = 2;    
  }

  Angle_Pid.Kp = AnglePid.P*PidCoefficient;
  if(Angle_Pid.Kp>AnglePid.P) Angle_Pid.Kp = AnglePid.P;
  Angle_Pid.iLimit = AnglePid.limit;

  if(sign>2) {
    Angle_Pid.Ki = AnglePid.I*PidCoefficient;
    Angle_Pid.Kd = AnglePid.D*PidCoefficient;
    if(Angle_Pid.Ki>AnglePid.I) Angle_Pid.Ki = AnglePid.I;
    if(Angle_Pid.Kd>AnglePid.D) Angle_Pid.Kd = AnglePid.D;
  } else {
    Angle_Pid.Ki = 0;
    Angle_Pid.Kd = 0; 
  }

  float angleError = pitch_ok - BodyPitching_f; 
  float angleOutput = BalanceController(angleError,BodyPitching_f,dt);

  Yaw_Pid.Kp = YawPid.P;
  Yaw_Pid.Ki = YawPid.I; 
  Yaw_Pid.Kd = YawPid.D;
  Yaw_Pid.iLimit = YawPid.limit;

  float yawError = imu_gyro_z - body.TargetYaw;
  float yawOutput = Yaw_Pid.compute(yawError, dt);

  body.WheelTargetTorque[0] = angleOutput + yawOutput;
  body.WheelTargetTorque[1] = angleOutput - yawOutput;
}

void RemoteControlFiltering(void) {
  static int enableDFilter_last = (int)enableDFilter;
  static int cutoffFreq_last = (int)cutoffFreq;

  sbus_vraf = biquadFilterApply(&FilterLPF[8], sbus_vra);
  sbus_vrbf = biquadFilterApply(&FilterLPF[9], sbus_vrb); 

  if((int)enableDFilter==1) {
    BodyPitching_f = biquadFilterApply(&FilterLPF[0], BodyPitching);
    body.TargetRoll_f = biquadFilterApply(&FilterLPF[1], body.TargetRoll);
    LegLength_f = biquadFilterApply(&FilterLPF[2], LegLength);
    SlideStep_f = biquadFilterApply(&FilterLPF[3], SlideStep);
    body.TargetMovementSpeed_x_f = biquadFilterApply(&FilterLPF[4], body.TargetMovementSpeed_x);
    body.TargetPitching_differential = calculateAngularVelocity(BodyPitching_f,time_dt);
  } else {
    BodyPitching_f = BodyPitching;
    body.TargetRoll_f = body.TargetRoll;
    LegLength_f = LegLength;
    SlideStep_f = SlideStep;    
  }

  if(((int)enableDFilter!=enableDFilter_last)||((int)cutoffFreq!=cutoffFreq_last)) {
    for (int i = 0; i < 6; i++) {
      biquadFilterInitLPF(&FilterLPF[i], 100, (unsigned int)cutoffFreq);
    }
    enableDFilter_last = (int)enableDFilter;
    cutoffFreq_last = (int)cutoffFreq;   
  } 
}

void ReadVoltage(void) {
  VoltageADC = analogRead(analogInPin);
  VoltageADCf = biquadFilterApply(&VoltageFilterLPF, VoltageADC);
  Voltage = (float)7.77/813.43*VoltageADCf;
}

void Robot_Tumble(void) {
    static int x = 0;
    if(abs(pitch_ok)>=35) {
      x++;
      if(x>=20) { x=20; RobotTumble=1; }      
    } else {
      if((RobotTumble==1)&&(abs(pitch_ok)<=5)) {
        x--;
        if(x<=0) { x = 0; RobotTumble = 0; }
      }
    }

    if(RobotTumble == 1) {
      bodyH = ConfigurationParameter.DefaultHeight;
      body.TargetRoll = 0;
      body.TargetPosition_x = 0;
      body.TargetRoll = 0;
      BodyPitching_f = 0;
    } 
}

void voltage_Indicator_Light(void) {
  LED_count++;
  if(LED_count>=LED_dt) {
    LED_count = 0 ;
    if(LED_HL==1) { digitalWrite(LED_Pin, LOW); LED_HL = 0; }
    else { digitalWrite(LED_Pin, HIGH); LED_HL = 1; }    
  }
  if(Voltage<=7.4) LED_dt = 20;
  else LED_dt = 100;
}

void LPF_Parameter_Init(void) {
  if (RATE_HZ != RATE_HZ_last) {
    for (int axis = 0; axis < 6; axis++) {
      biquadFilterInitLPF(&ImuFilterLPF[axis], (unsigned int)LPF_CUTOFF_FREQ, (unsigned int)RATE_HZ);
    }
    RATE_HZ_last = RATE_HZ;
  }
  if (LPF_CUTOFF_FREQ != LPF_CUTOFF_FREQ_last) {
    for (int axis = 0; axis < 6; axis++) {
      biquadFilterInitLPF(&ImuFilterLPF[axis], (unsigned int)LPF_CUTOFF_FREQ, (unsigned int)RATE_HZ);
    }
    LPF_CUTOFF_FREQ_last = LPF_CUTOFF_FREQ;
  }  
}

void Robot_Stop(void) {
  bodyH = ConfigurationParameter.DefaultHeight;
  body.TargetRoll = 0;
  body.TargetPosition_x = 0;
  body.TargetRoll = 0;
  BodyPitching_f = 0;

  Roll_Pid.output = 0;
  Roll_Pid.integral = 0;

  Angle_Pid.integral = 0;
  Speed_Pid.integral = 0;
  Yaw_Pid.integral = 0;
}

void inverse_kinematics_task(void) {
  if(sbus_swc == 1) body.SetRoll = Roll_Pid.output;
  else body.SetRoll = body.TargetRoll_f*0.0034;

  body.TargetPitchingAngle = BodyPitching_f;
  
  if (RightInverseKinematics(body.TargetPosition_x, bodyH - body.SetRoll, body.TargetPitchingAngle, body.RightLegJointTargetAngle))
    DEBUG.println("右腿 运动学逆解出错");

  if (LeftInverseKinematics(body.TargetPosition_x, bodyH + body.SetRoll, body.TargetPitchingAngle, body.LeftLegJointTargetAngle))
    DEBUG.println("左腿 运动学逆解出错");  
}

void Joint_task(void) {
  inverse_kinematics_task();
  if(Motor_KD<0.1) Motor_KD = 0.1;
  SetJointAngles(body.LeftLegJointTargetAngle[0] - ConfigurationParameter.JointAngleDeviation,body.LeftLegJointTargetAngle[1] - ConfigurationParameter.JointAngleDeviation,body.RightLegJointTargetAngle[0] - ConfigurationParameter.JointAngleDeviation,body.RightLegJointTargetAngle[1] - ConfigurationParameter.JointAngleDeviation,Motor_KP,Motor_KD);
}

float rotationsPerSecondToMetersPerSecond(float rotationsPerSecond) {
    const float wheelDiameter = 0.19; 
    const float wheelCircumference = wheelDiameter * PI;
    return rotationsPerSecond * wheelCircumference / 8.0f;
}

void Update_Motor_Speed(void) {
  body.WheelSpeed_f[0] = biquadFilterApply(&WheelSpeedFilterLPF[0], body.WheelSpeed[0]);
  body.WheelSpeed_f[1] = biquadFilterApply(&WheelSpeedFilterLPF[1], body.WheelSpeed[1]); 
  
  Motor1_Velocity = rotationsPerSecondToMetersPerSecond(JointMotor[4].Turn_s);
  Motor2_Velocity = rotationsPerSecondToMetersPerSecond(JointMotor[5].Turn_s);

  if(abs(Motor1_Velocity)<0.001) Motor1_Velocity = 0;
  if(abs(Motor2_Velocity)<0.001) Motor2_Velocity = 0;
  
  Motor1_Velocity_f = rotationsPerSecondToMetersPerSecond(body.WheelSpeed_f[0]);
  Motor2_Velocity_f = rotationsPerSecondToMetersPerSecond(body.WheelSpeed_f[1]);

  if(abs(Motor1_Velocity_f)<0.001) Motor1_Velocity_f = 0;
  if(abs(Motor2_Velocity_f)<0.001) Motor2_Velocity_f = 0;
    
  MilemeterCalculate();
}

float SpeedController(float TargetAcc) {
  float x1,y1,x2,y2,TargetX;
  float g = 9.8;

  if(TargetAcc>7) TargetAcc = 7;
  if(TargetAcc<-7) TargetAcc = -7;    
  
  x1 = body.LeftPlace_p.x; y1 = body.LeftPlace_p.y;
  float Arc = asin(TargetAcc/g);
  if(Arc>0.785) Arc = 0.785;
  if(Arc<-0.785) Arc = -0.785;    
  float a = ArcToAngle(Arc); 
  x1 = y1*tan(Arc);

  x2 = body.RightPlace_p.x; y2 = body.RightPlace_p.y;
  Arc = asin(TargetAcc/g);
  if(Arc>0.785) Arc = 0.785;
  if(Arc<-0.785) Arc = -0.785;    
  a = ArcToAngle(Arc); 
  x2 = y2*tan(Arc);

  TargetX = (x1 + x2)*0.5;
  if(TargetX>ConfigurationParameter.PostureRestrictions_x) TargetX = ConfigurationParameter.PostureRestrictions_x;
  if(TargetX<-ConfigurationParameter.PostureRestrictions_x) TargetX = -ConfigurationParameter.PostureRestrictions_x;   
    
  return TargetX;   
}

float BalanceController(float error,float p ,float dt) {
  float M = ConfigurationParameter.BodyWeight + ConfigurationParameter.PayloadWeight*0.4;
  float g = 9.8;
  float pitch, x, y, x1, y1, x2, y2;

  float pArc = AngleToArc(p);
  x = body.LeftPlace.x * cosf(pArc) - body.LeftPlace.y * sinf(pArc);
  y = body.LeftPlace.x * sinf(pArc) + body.LeftPlace.y * cosf(pArc); 
  body.LeftPlace_p.x = x; body.LeftPlace_p.y = y;
   
  pitch = -AngleToArc(error);
  x1 = x * cosf(pitch) - y * sinf(pitch);
  y1 = x * sinf(pitch) + y * cosf(pitch);
  float xx = x1 * x1 + y1 * y1;
  float lop = sqrt(xx);

  x = body.RightPlace.x * cosf(pArc) - body.RightPlace.y * sinf(pArc);
  y = body.RightPlace.x * sinf(pArc) + body.RightPlace.y * cosf(pArc);
  body.RightPlace_p.x = x; body.RightPlace_p.y = y;
    
  x2 = x * cosf(pitch) - y * sinf(pitch);
  y2 = x * sinf(pitch) + y * cosf(pitch);
  xx = x2 * x2 + y2 * y2;
  float rop = sqrt(xx);

  float r = (lop + rop) * 0.5;
  float l = (x1 + x2) * 0.5;
  float J = M * r * r;

  Angle_Pid.compute(-pitch, dt);

  Angle_Pid.outP = Angle_Pid.Kp * M * g * l;
  Angle_Pid.outD = Angle_Pid.Kd * Angle_Pid.deriv * J;
  Angle_Pid.outI = Angle_Pid.Ki * Angle_Pid.integral;   
    
  Angle_Pid.output = Angle_Pid.outP + Angle_Pid.outD + Angle_Pid.outI;

  if (Angle_Pid.outputLimit != 0) {
    Angle_Pid.output = constrain(Angle_Pid.output, -Angle_Pid.outputLimit, Angle_Pid.outputLimit);
  }
  return Angle_Pid.output;   
}

void LegOffGroundDetection(float TorqueThreshold) {
  float t = (JointMotor[0].Torque + JointMotor[1].Torque)*0.5;
  if(t>TorqueThreshold) body.LegOffGround[0] = 1;
  else body.LegOffGround[0] = 0;

  t = (JointMotor[2].Torque + JointMotor[3].Torque)*0.5;
  if(t>TorqueThreshold) body.LegOffGround[1] = 1;
  else body.LegOffGround[1] = 0;     

  if((body.LegOffGround[0]==1)||(body.LegOffGround[1]==1)) body.LegOffGround[2] = 1;
  else if((body.LegOffGround[0]==0)&&(body.LegOffGround[1]==0)) body.LegOffGround[2] = 0;    
}

float radPerSecToRps(float radPerSec) { return radPerSec / (2 * PI); }

int SpeedCalculation(float dt) {  
  int error = 0;
  float AB = ConfigurationParameter.thigh;
  float BC = ConfigurationParameter.shank;
  static float L_aIBC_last = 0;
  static float R_aIBC_last = 0;

  float OA = ConfigurationParameter.MotorSpacing/2.0f;
  float aOCF, aOCF2, aAOC, OC, OF, FC, AC, aOAC, aOCA, aBAC, aBAG, OE = OA, aEOC, EC, aOCE, aOEC, aDEC, aDEH;

  OF = body.LeftPlace.x; FC = body.LeftPlace.y;
  OC = sqrtf(pow(OF, 2) + pow(FC, 2)); 
  aOCF = asinf(OF / OC);
  aAOC = AngleToArc(90) + aOCF;

  AC = sqrtf(pow(OA, 2) + pow(OC, 2) - 2 * OA * OC * cos(aAOC)); 
  if (AC >= (AB + BC)) return error = 1;  

  aOCA = acosf((pow(OC, 2) + pow(AC, 2) - pow(OA, 2)) / (2 * OC * AC));
  aOAC = PI - aOCA - aAOC;
  aBAC = acos((pow(AB, 2) + pow(AC, 2) - pow(BC, 2)) / (2 * AB * AC));
  aBAG = PI - aBAC - aOAC;

  aOCF2 = -aOCF;
  aEOC = AngleToArc(90) + aOCF2;
  EC = sqrtf(pow(OE, 2) + pow(OC, 2) - 2 * OE * OC * cos(aEOC));
  if (EC >= (AB + BC)) return error = 2;

  float aABC = acos((pow(AB, 2) + pow(BC, 2) - pow(AC, 2)) / (2 * AB * BC));
  float aIBC = PI -( aABC - aBAG);
  float L_aIBC_rad = (aIBC - L_aIBC_last) / dt;
  L_aIBC_last = aIBC;
  L_aIBC_rad = radPerSecToRps(L_aIBC_rad)*8;

  if((error==0)&&(abs(L_aIBC_rad)<5000)) body.WheelSpeed[0] = JointMotor[4].Turn_s - L_aIBC_rad;  
  else return error = 3;

  OF = body.RightPlace.x; FC = body.RightPlace.y;
  OC = sqrtf(pow(OF, 2) + pow(FC, 2)); 
  aOCF = asinf(OF / OC);
  aAOC = AngleToArc(90) + aOCF;

  AC = sqrtf(pow(OA, 2) + pow(OC, 2) - 2 * OA * OC * cos(aAOC)); 
  if (AC >= (AB + BC)) return error = 4;  

  aOCA = acosf((pow(OC, 2) + pow(AC, 2) - pow(OA, 2)) / (2 * OC * AC));
  aOAC = PI - aOCA - aAOC;
  aBAC = acos((pow(AB, 2) + pow(AC, 2) - pow(BC, 2)) / (2 * AB * AC));
  aBAG = PI - aBAC - aOAC;

  aOCF2 = -aOCF;
  aEOC = AngleToArc(90) + aOCF2;
  EC = sqrtf(pow(OE, 2) + pow(OC, 2) - 2 * OE * OC * cos(aEOC));
  if (EC >= (AB + BC)) return error = 5;

  aABC = acos((pow(AB, 2) + pow(BC, 2) - pow(AC, 2)) / (2 * AB * BC));
  aIBC = PI -( aABC - aBAG);
  float R_aIBC_rad = (aIBC - R_aIBC_last) / dt;
  R_aIBC_last = aIBC;
  R_aIBC_rad = radPerSecToRps(R_aIBC_rad)*8;

  if((error==0)&&(abs(R_aIBC_rad)<5000)) body.WheelSpeed[1] = JointMotor[5].Turn_s - R_aIBC_rad;
  else return error = 6;

  return error;
}

int JumpingButton(int Button) {
  static int sign = 0;
  int key = 0;
  if((Button==0)&&(sign==0)) sign = 1;
  else if((Button==1)&&(sign==1)) sign = 2;
  else if((Button==0)&&(sign==2)) { sign = 0; key = 1; }
  return key;    
}

float RobotJumping(float min_h,float max_h,float SquattingSpeed,float AscendingVelocity,float dt) {
  static float set_h = ConfigurationParameter.DefaultHeight;
  static int js = 0;
  Node LeftCoordinates, RightCoordinates; 

  LeftCoordinates.x = body.LeftPlace_p.x; LeftCoordinates.y = body.LeftPlace_p.y;
  RightCoordinates.x = body.RightPlace_p.x; RightCoordinates.y = body.RightPlace_p.y;
  float h = (LeftCoordinates.y + RightCoordinates.y)*0.5;
    
  switch (body.JumpingStep) {
      case 0: set_h = ConfigurationParameter.DefaultHeight; js = 0; break;
      case 1: {
        float max_step_size = abs(dt * SquattingSpeed);
        float full_step = min_h - set_h;
        float step1 = CLAMP(full_step, -max_step_size, max_step_size);
        set_h += step1;    
        if(abs(h-min_h)<0.005) body.JumpingStep = 2;
      } break;
      case 2: {
        float max_step_size = abs(dt * AscendingVelocity);
        float full_step = max_h - set_h;
        float step1 = CLAMP(full_step, -max_step_size, max_step_size);
        set_h += step1;    
        if((abs(h-max_h)<0.005)||(body.LegOffGround[2]==0)) body.JumpingStep = 3;
      } break;
      case 3: {
        /*
        float max_step_size = abs(dt * AscendingVelocity);
        float full_step     = ConfigurationParameter.ParallelHigh - set_h;
        float step1          = CLAMP(full_step, -max_step_size, max_step_size);
        set_h += step1;   
        */
        set_h = ConfigurationParameter.ParallelHigh;
        if((abs(h-ConfigurationParameter.ParallelHigh)<0.005)||(body.LegOffGround[2]==1)) 
          body.JumpingStep = 4;  
      } break;
      case 4: {
        if(body.LegOffGround[2]==1) {
          js++;  
          if(js>5) body.JumpingStep = 5;    
        } else { js = 0; }
      } break;   
      case 5: {
        float max_step_size = abs(dt * SquattingSpeed);
        float full_step = ConfigurationParameter.DefaultHeight - set_h;
        float step1 = CLAMP(full_step, -max_step_size, max_step_size);
        set_h += step1; 
        if(abs(h-ConfigurationParameter.DefaultHeight)<0.01) body.JumpingStep = 0;  
      } break;   
      default: break;
  }
  if(set_h>ConfigurationParameter.MaxHigh) set_h = ConfigurationParameter.MaxHigh;
  if(set_h<ConfigurationParameter.MinLow) set_h = ConfigurationParameter.MinLow;  
    
  return set_h;  
}

void WheelTask(void) {
    if((body.LegOffGround[0]==1)&&(body.LegOffGround[1]==1))
      SetWheelTorque(body.WheelTargetTorque[0],body.WheelTargetTorque[1]);
    else if((body.LegOffGround[0]==1)&&(body.LegOffGround[1]==0))
      SetWheelTorque(body.WheelTargetTorque[0],0);
    else if((body.LegOffGround[0]==0)&&(body.LegOffGround[1]==1))
      SetWheelTorque(0,body.WheelTargetTorque[1]);
    else
      SetWheelTorque(0,0);  
}

unsigned long LandingTimeMs() {
  static unsigned long landing_time_ms = millis();
  unsigned long ms = 0;
  if(body.LegOffGround[2]==0) landing_time_ms = millis();
  else ms = millis()-landing_time_ms;
  return ms;
}

float updateVelocitySetpoint(accelerated_speed* controller,float input, float measure_period) {
    controller->input_velocity = input;
    float max_step_size = abs(measure_period * controller->velocity_ramp_rate);
    float full_step = controller->input_velocity - controller->vel_setpoint;
    float step = CLAMP(full_step, -max_step_size, max_step_size);
    controller->vel_setpoint += step;
    return controller->vel_setpoint; 
}

float calculateAngularVelocity(float currentAngle, float dt) {
  static float previousAngle = currentAngle;
  if (dt <= 0) return 0.0;
  float angleDelta = currentAngle - previousAngle;
  float angularVelocity = angleDelta / dt;
  previousAngle = currentAngle;
  return angularVelocity;
}

void MilemeterCalculate(void) {
  ROS_body.milemeter.LeftWheelSpeed = Motor1_Velocity_f;
  ROS_body.milemeter.RightWheelSpeed = Motor2_Velocity_f;
  ROS_body.milemeter.Speed = (ROS_body.milemeter.LeftWheelSpeed + ROS_body.milemeter.RightWheelSpeed) * 0.5;
  ROS_body.milemeter.AngularVelocity = (ROS_body.milemeter.RightWheelSpeed - ROS_body.milemeter.LeftWheelSpeed)/ConfigurationParameter.WheelTrack; 

  ROS_body.MIT_Feedback_Data[0].position = JointMotor[0].Angle;
  ROS_body.MIT_Feedback_Data[1].position = JointMotor[1].Angle; 
  ROS_body.MIT_Feedback_Data[2].position = JointMotor[2].Angle; 
  ROS_body.MIT_Feedback_Data[3].position = JointMotor[3].Angle;  
  ROS_body.MIT_Feedback_Data[4].position = JointMotor[4].Angle; 
  ROS_body.MIT_Feedback_Data[5].position = JointMotor[5].Angle; 

  ROS_body.MIT_Feedback_Data[0].velocity = JointMotor[0].Speed;
  ROS_body.MIT_Feedback_Data[1].velocity = JointMotor[1].Speed; 
  ROS_body.MIT_Feedback_Data[2].velocity = JointMotor[2].Speed; 
  ROS_body.MIT_Feedback_Data[3].velocity = JointMotor[3].Speed;  
  ROS_body.MIT_Feedback_Data[4].velocity = JointMotor[4].Speed; 
  ROS_body.MIT_Feedback_Data[5].velocity = JointMotor[5].Speed; 

  ROS_body.MIT_Feedback_Data[0].torque = JointMotor[0].Torque;
  ROS_body.MIT_Feedback_Data[1].torque = JointMotor[1].Torque; 
  ROS_body.MIT_Feedback_Data[2].torque = JointMotor[2].Torque; 
  ROS_body.MIT_Feedback_Data[3].torque = JointMotor[3].Torque;  
  ROS_body.MIT_Feedback_Data[4].torque = JointMotor[4].Torque; 
  ROS_body.MIT_Feedback_Data[5].torque = JointMotor[5].Torque; 

  ROS_body.MIT_Feedback_Data[0].Temp = JointMotor[0].Temp;
  ROS_body.MIT_Feedback_Data[1].Temp = JointMotor[1].Temp; 
  ROS_body.MIT_Feedback_Data[2].Temp = JointMotor[2].Temp; 
  ROS_body.MIT_Feedback_Data[3].Temp = JointMotor[3].Temp;  
  ROS_body.MIT_Feedback_Data[4].Temp = JointMotor[4].Temp; 
  ROS_body.MIT_Feedback_Data[5].Temp = JointMotor[5].Temp; 
}

uint16_t crc16(const uint8_t* data, uint32_t length) {
  uint16_t crc = 0xFFFF;
  for (uint32_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 0x0001) { crc >>= 1; crc ^= 0xA001; }
      else { crc >>= 1; }
    }
  }
  return crc;
}

size_t structToArr(const ROS_body_t& structData, uint8_t* array, size_t arraySize) {
  const size_t structSize = sizeof(ROS_body_t);
  if (array == nullptr || arraySize < structSize) return 0;
  const uint8_t* structBytes = (const uint8_t*)&structData;
  for (size_t i = 0; i < structSize; i++) array[i] = structBytes[i];
  return structSize;
}

size_t structToArr1(const ROS_body_t1& structData, uint8_t* array, size_t arraySize) {
  const size_t structSize = sizeof(ROS_body_t1);
  if (array == nullptr || arraySize < structSize) return 0;
  const uint8_t* structBytes = (const uint8_t*)&structData;
  for (size_t i = 0; i < structSize; i++) array[i] = structBytes[i];
  return structSize;
}

size_t arrToStruct(const uint8_t* array, size_t arraySize, ROS_body_t& structData) {
  const size_t structSize = sizeof(ROS_body_t);
  if (array == nullptr || arraySize < structSize) return 0;
  uint8_t* structBytes = (uint8_t*)&structData;
  for (size_t i = 0; i < structSize; i++) structBytes[i] = array[i];
  return structSize;
}

size_t CodArrToStruct(const uint8_t* array, size_t arraySize, ComWheelLegged_t& structData) {
  const size_t structSize = sizeof(ComWheelLegged_t);
  if (array == nullptr || arraySize < structSize) return 0;
  uint8_t* structBytes = (uint8_t*)&structData;
  for (size_t i = 0; i < structSize; i++) structBytes[i] = array[i];
  return structSize;
}

size_t JointCodArrToStruct(const uint8_t* array, size_t arraySize, RX_MIT_Data_t& structData) {
  const size_t structSize = sizeof(RX_MIT_Data_t);
  if (array == nullptr || arraySize < structSize) return 0;
  uint8_t* structBytes = (uint8_t*)&structData;
  for (size_t i = 0; i < structSize; i++) structBytes[i] = array[i];
  return structSize;
}

void RosSerial_TXD(void) { 
  const size_t dataSize = sizeof(ROS_body_t);
  uint8_t dataArray[dataSize];
  
  ROS_body.header1 = 123;
  ROS_body.header2 = 45;
  ROS_body.length = dataSize;
  ROS_body.count++;
  if(ROS_body.count>255) ROS_body.count=0;
    
  size_t copied = structToArr(ROS_body, dataArray, dataSize);
  if (copied > 0) {
    ROS_body.crc = crc16(dataArray, dataSize-2);
    copied = structToArr(ROS_body, dataArray, dataSize);
    if (copied > 0) {
      RosSerial.write(dataArray, dataSize);
    } else {
      DEBUG.println("结构体转数组失败！");
    }
  } else {
    DEBUG.println("结构体转数组失败！");
  }
}

void RosSerial_TXD1(void) { 
  const size_t dataSize = sizeof(ROS_body_t1);
  uint8_t dataArray[dataSize];
  
  ROS_body1.header1 = 123;
  ROS_body1.header2 = 45;
  ROS_body1.length = dataSize;
  ROS_body1.count++;
  if(ROS_body1.count>255) ROS_body1.count=0;
    
  size_t copied = structToArr1(ROS_body1, dataArray, dataSize);
  if (copied > 0) {
    ROS_body1.crc = crc16(dataArray, dataSize-2);
    copied = structToArr1(ROS_body1, dataArray, dataSize);
    if (copied > 0) {
      RosSerial.write(dataArray, dataSize);
    } else {
      DEBUG.println("1结构体转数组失败！");
    }
  } else {
    DEBUG.println("1结构体转数组失败！");
  }
}

void Ros_MobileChassis_RXD(void) {
  static unsigned long ms = millis();
  static unsigned char count = 0;
  static unsigned char recstatu = 0;
  const size_t dataSize = sizeof(ComWheelLegged_t);
  static uint8_t dataArray[dataSize];
    
  while(RosSerial.available()) { 
    unsigned char dat = RosSerial.read();
    if ((count == 0) && (dat == 123)) {
      dataArray[count] = dat; count = 1;
    } else if ((count == 1) && (dat == 45)) {
      dataArray[count] = dat; recstatu = 1; count = 2;
    } else if (recstatu == 1) {
      dataArray[count] = dat; count++;
      if (count >= dataArray[2]) {
        uint16_t crc = crc16(dataArray, dataSize-2);
        ComWheelLegged_t ComWheelLegged;
        size_t copied = CodArrToStruct(dataArray, dataSize, ComWheelLegged);
        if (copied > 0) {
          if (crc == ComWheelLegged.crc) {
            static uint8_t l_count = ComWheelLegged.count;
            static uint8_t x_count = 0;
            unsigned long tt = millis()-ms;
            ms = millis();
            if(ComWheelLegged.count==l_count) {
              x_count++;
              if(x_count>100) x_count = 100;
            } else {
              x_count = 0;
            }
            l_count = ComWheelLegged.count;
            
            if(x_count<100) {
              RosComWheelLegged = ComWheelLegged;
              RosComWheelLegged.linear_velocity = constrainFloat(RosComWheelLegged.linear_velocity, -ConfigurationParameter.LimitLinearVelocity, ConfigurationParameter.LimitLinearVelocity); 
              RosComWheelLegged.angle_velocity = constrainFloat(RosComWheelLegged.angle_velocity, -ConfigurationParameter.LimitAngleVelocity, ConfigurationParameter.LimitAngleVelocity); 
              RosComWheelLegged.leg_length = constrainFloat(RosComWheelLegged.leg_length, ConfigurationParameter.MinLow, ConfigurationParameter.MaxHigh); 
              RosComWheelLegged.pitch_angle = constrainFloat(RosComWheelLegged.pitch_angle, -ConfigurationParameter.LimitPitchAngle, ConfigurationParameter.LimitPitchAngle); 
              RosComWheelLegged.roll_angle = constrainFloat(RosComWheelLegged.roll_angle, -ConfigurationParameter.LimitRollAngle, ConfigurationParameter.LimitRollAngle); 
              RosMessageSign = 1;
            } else {
              InitRosData();
              RosMessageSign = 0;
            }
          } else {
            DEBUG.println("CRC校验失败！");
          }
        } else {
          DEBUG.println("数组转结构体失败！");
        }
        dataArray[0] = 0; dataArray[1] = 0; dataArray[2] = 0;
        recstatu = 0; count = 0;
      }
    } else {
      dataArray[0] = 0; dataArray[1] = 0; dataArray[2] = 0;
      recstatu = 0; count = 0; dat = 0;
    }
  }
}

void RxtErrorHz(void) {
    static unsigned long ms = millis();
    unsigned long tt = millis() - ms;
    if(tt>1000) {
        ms = millis();   
        RX_error_hz = RX_error;
        RX_error = 0;
    }
}

void Ros_JointData_RXD(void) {
  static unsigned long ms = millis();
  static unsigned char count = 0;
  static unsigned char recstatu = 0;
  const size_t dataSize = sizeof(RX_MIT_Data_t);
  static uint8_t dataArray[dataSize];

  RxtErrorHz();  
  while(RosSerial.available()) { 
    unsigned char dat = RosSerial.read();
    if ((count == 0) && (dat == 123)) {
      dataArray[count] = dat; count = 1;
    } else if ((count == 1) && (dat == 45)) {
      dataArray[count] = dat; recstatu = 1; count = 2;
    } else if (recstatu == 1) {
      dataArray[count] = dat; count++;
      if (count >= dataArray[2]) {
        uint16_t crc = crc16(dataArray, dataSize-2);
        RX_MIT_Data_t ComRX_MIT_Data;
        size_t copied = JointCodArrToStruct(dataArray, dataSize, ComRX_MIT_Data);
        if (copied > 0) {
          if (crc == ComRX_MIT_Data.crc) {
            unsigned long tt = millis()-ms;
            ms = millis();
            RX_MIT_Data = ComRX_MIT_Data;
          } else {
            RX_error++;
          }
        } else {
          RX_error++;
          DEBUG.println("数组转结构体失败！");
        }
        dataArray[0] = 0; dataArray[1] = 0; dataArray[2] = 0;
        recstatu = 0; count = 0;
      }
    } else {
      dataArray[0] = 0; dataArray[1] = 0; dataArray[2] = 0;
      recstatu = 0; count = 0; dat = 0;
    }
  }
}

void MobileChassisTask(void) {
  if((sbus_swa == 0)||(RobotTumble == 1)||(body.LegOffGround[2]==0)) {
    ROS_body.Status.status.switched_on = 0;
    Robot_Stop();
    body.WheelTargetTorque[0] = 0;
    body.WheelTargetTorque[1] = 0;
  } else if((sbus_swa >= 1)&&(RobotTumble == 0)&&(Motor_KP>=5)) {
    ROS_body.Status.status.switched_on = 1;
    PIDcontroller_posture(time_dt);
  }      
  
  WheelTask();
  
  if((sbus_swa==1)&&(body.LegOffGround[2]==1)) {
    if(JumpingButton(sbus_swb)==1) {
      body.JumpingStep = 1;
    }      
  }
  
  float th = RobotJumping(ConfigurationParameter.ParallelHigh,ConfigurationParameter.MaxHigh,0.3,25,time_dt);
  
  if(body.JumpingStep==0) {
    if(TargetLegLength==0) bodyH = LegLength_f;
    else bodyH = TargetLegLength;
  } else {   
      if((body.JumpingStep==4)||(body.JumpingStep==5)||(body.JumpingStep==1)) Motor_KP = 25;
      else Motor_KP = 50;
      bodyH = th;
  }
  
  if((body.JumpingStep == 0)||(body.JumpingStep==5)||(body.JumpingStep==1)) {
      Speed_Pid.EnablePoints = 1;
      ConfigurationParameter.JumpingState = 1;
  } else {
      Speed_Pid.EnablePoints = 0;
      ConfigurationParameter.JumpingState = 0;       
  }
 
  Joint_task();
  LegOffGroundDetection(0);
  
  JointAngles jointAngles;
  jointAngles.alphaLeft = JointMotor[1].Angle;
  jointAngles.betaLeft = JointMotor[0].Angle;
  jointAngles.alphaRight = JointMotor[3].Angle;
  jointAngles.betaRight = JointMotor[2].Angle;
  forwardKinematics(&body.LeftPlace,&body.RightPlace,&jointAngles);
}

void JointTask(void) {
  if(sbus_swa==0) {
    for (int i = 0; i < 6; i++) {
      JointMotor[i].kp = 0;
      JointMotor[i].kd = 0.5;
      JointMotor[i].in_p_des = 0;
      JointMotor[i].in_v_des = 0;
      JointMotor[i].in_torque = 0;
    } 
    ROS_body.Status.status.switched_on = 0;   
  } else {
    for (int i = 0; i < 4; i++) {
      JointMotor[i].kp = RX_MIT_Data.MIT_Command_Data[i].kp;
      JointMotor[i].kd = RX_MIT_Data.MIT_Command_Data[i].kd;
      JointMotor[i].in_p_des = RX_MIT_Data.MIT_Command_Data[i].position-ConfigurationParameter.JointAngleDeviation;
      JointMotor[i].in_v_des = RX_MIT_Data.MIT_Command_Data[i].velocity;
      JointMotor[i].in_torque = RX_MIT_Data.MIT_Command_Data[i].torque_ff;
    }
    for (int i = 4; i < 6; i++) {
      JointMotor[i].kp = RX_MIT_Data.MIT_Command_Data[i].kp;
      JointMotor[i].kd = RX_MIT_Data.MIT_Command_Data[i].kd;
      JointMotor[i].in_p_des = RX_MIT_Data.MIT_Command_Data[i].position;
      JointMotor[i].in_v_des = RX_MIT_Data.MIT_Command_Data[i].velocity;
      JointMotor[i].in_torque = RX_MIT_Data.MIT_Command_Data[i].torque_ff;
    }
    ROS_body.Status.status.switched_on = 1;      
  }
  MitSetJointAngles();
}
    
void DistanceFiltering(float dt) {
  static float velocity_x = 0.0;
  static float bias_accel_x = 0.0;
  static float P_00 = 1.0, P_01 = 0.0, P_10 = 0.0, P_11 = 1.0;
  static float Q_velocity = 0.001;
  static float Q_bias = 0.003;
  static float R_velocity = 0.1;
  static float x_v = 0;
  
  float g = 9.81;
  float roll = imu_roll - zeroBias.roll; // 修复4：使用更新后的 IMU 变量
  float pitch = imu_pitch - zeroBias.pitch; // 修复4
  float g_x = g * sinf(AngleToArc(pitch)) * cosf(AngleToArc(roll)) - ConfigurationParameter.AccOffsetX;
  float a_x = (imu_accel_x - ConfigurationParameter.AccOffsetX)*g + g_x; // 修复4

  body.barycenter_p.x = (body.LeftPlace_p.x + body.RightPlace_p.x)*0.5;
  body.barycenter_p.y = (body.LeftPlace_p.y + body.RightPlace_p.y)*0.5;
  body.barycenter_p_v.x = (body.barycenter_p.x - body.barycenter_last.x)/dt;
  body.barycenter_p_v.y = (body.barycenter_p.y - body.barycenter_last.y)/dt;
  body.barycenter_last.x = body.barycenter_p.x;
  body.barycenter_last.y = body.barycenter_p.y;

  x_v = x_v + a_x*dt;
  if(sbus_swd==1) x_v=0;

  velocity_x += dt * (a_x - bias_accel_x);
  
  P_00 += dt * (dt * P_11 - P_01 - P_10 + Q_velocity);
  P_01 -= dt * P_11;
  P_10 -= dt * P_11;
  P_11 += Q_bias * dt;
  
  float innovation = ROS_body.milemeter.Speed - velocity_x;
  float S = P_00 + R_velocity;
  float K_0 = P_00 / S;
  float K_1 = P_10 / S;
  
  velocity_x += K_0 * innovation;
  bias_accel_x += K_1 * innovation;
  
  P_00 -= K_0 * P_00;
  P_01 -= K_0 * P_01;
  P_10 -= K_1 * P_00;
  P_11 -= K_1 * P_01;
  
  fused_velocity_x = velocity_x;
}

void TemperatureAlarm(float Temp) {
  static int t = 100;
  static int i = 0;
  static int x = 0;
  if((JointMotor[0].Temp>Temp)||(JointMotor[1].Temp>Temp)||(JointMotor[2].Temp>Temp)||(JointMotor[3].Temp>Temp)||(JointMotor[4].Temp>Temp)||(JointMotor[5].Temp>Temp)) {
    x++;
    if(x>t) {
      if(i==0) { digitalWrite(Buzzer_Pin, HIGH); i=1; t=10; }
      else { digitalWrite(Buzzer_Pin, LOW); i=0; t=100; } 
      x = 0;   
    }    
  } else {
    digitalWrite(Buzzer_Pin, LOW);  
    i = 0;    
    x = 0;
  }
}

// 封装原有的 setup() 函数
void Robot_Setup() {
  // RosSerial.begin(2000000, SERIAL_8N1, RXD1, TXD1);
  // DEBUG.begin(1000000);
  SPI.begin(SCK, MISO, MOSI, D6);
  imu.begin();
  sBus.begin();
  FlashInit();
  pinMode(LED_Pin, OUTPUT);
  digitalWrite(LED_Pin, LOW);
  pinMode(Buzzer_Pin, OUTPUT);
  digitalWrite(Buzzer_Pin, LOW);
  pinMode(buttonPin, INPUT_PULLUP);

  body.JumpingStep = 0;
  body.PitchAngleSlope.velocity_ramp_rate=30;

  for (int axis = 0; axis < 6; axis++) {
    biquadFilterInitLPF(&ImuFilterLPF[axis], (unsigned int)LPF_CUTOFF_FREQ, (unsigned int)RATE_HZ);
  }
  
  biquadFilterInitLPF(&VoltageFilterLPF,50.0f, 100);
  biquadFilterInitLPF(&WheelSpeedFilterLPF[0],50.0f, 1000);
  biquadFilterInitLPF(&WheelSpeedFilterLPF[1],50.0f, 1000);

  
  ConfigurationParameterInit();

  while (!imu.begin()) {
      DEBUG.println("Sensor Initialization Failed, Retrying...");
      digitalWrite(Buzzer_Pin, HIGH);
      delay(200);
      digitalWrite(Buzzer_Pin, LOW);  
      delay(200);   
  }  

  
  InitRosData();   
  for (int i = 0; i < 6; i++) biquadFilterInitLPF(&FilterLPF[i], 100, (unsigned int)cutoffFreq);

  biquadFilterInitLPF(&FilterLPF[0], 100, (unsigned int)cutoffFreq);
  biquadFilterInitLPF(&FilterLPF[8], 50, (unsigned int)cutoffFreq);
  biquadFilterInitLPF(&FilterLPF[9], 50, (unsigned int)cutoffFreq);
  biquadFilterInitLPF(&FilterLPF[10], 200, (unsigned int)400);
  biquadFilterInitLPF(&FilterLPF[11], 200, (unsigned int)400);
  biquadFilterInitLPF(&FilterLPF[12], 50, (unsigned int)cutoffFreq);

  command_init();// 初始化命令



  // MotorInit(); // 初始化电机
  // for (int i = 0; i < 200; i++) { ReadVoltage(); delay(1); }
   
  // while(1) {
  //   int sign = RXsbus();
  //   delay(10);
  //   DEBUG.println (" 等待遥控器复位 ");
  //   if((sbus_swa==0)&&(sbus_swb==0)&&(sbus_swc==0)&&(sbus_swd==0)&&(Motor_KP==0)&&(Motor_KD==0)&&(sign>20)) {
  //     robot_mode = 0; 
  //     ROS_body.Status.status.model = 0;
  //     DEBUG.println (" 移动底盘模式 ");
  //     break; 
  //   } else if((sbus_swa==2)&&(sbus_swb==0)&&(sbus_swc==0)&&(sbus_swd==0)&&(Motor_KP==0)&&(Motor_KD==0)&&(sign>20)) {
  //     robot_mode = 1; 
  //     ROS_body.Status.status.model = 1;
  //     DEBUG.println (" 电机模式 ");
  //     break; 
  //   } else if(sign>20) {
  //     digitalWrite(Buzzer_Pin, HIGH);
  //     delay(100);
  //     digitalWrite(Buzzer_Pin, LOW);  
  //     delay(900);       
  //   }
  // }

  // digitalWrite(Buzzer_Pin, HIGH);
  // delay(555);
  // digitalWrite(Buzzer_Pin, LOW);  
  DEBUG.println("初始化完成");
  now_us1 = micros();
}

