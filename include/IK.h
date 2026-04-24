#ifndef IK_H
#define IK_H

#include <Arduino.h>
#include <math.h>
typedef struct {
    //限制
    float LimitPitchAngle = 35.0;            //俯仰角度限制 度
    float LimitRollAngle = 15.0;             //横滚角度限制 度
    float MaxHigh = 0.37;                    //腿最高
    float MinLow = 0.13;                     //腿最低  
    float PostureRestrictions_x = 0.08;      //姿态 x ± 限制
    float  DefaultHeight = 0.25;             //摇杆中间时的高度
    float ParallelHigh = 0.143331;           //大腿与机体平行高度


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

} ConfigurationParameter_t;//配置参数


extern ConfigurationParameter_t ConfigurationParameter;



float ArcToAngle(float arc);//弧度转角度
float AngleToArc(float angle);//角度转弧度

int RightInverseKinematics(float x, float y, float p, float* ax);
int LeftInverseKinematics(float x, float y, float p, float* ax);

#endif