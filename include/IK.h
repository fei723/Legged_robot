#ifndef IK_H
#define IK_H

#include <Arduino.h>
#include <math.h>

typedef struct {
    // 限制
    float LimitPitchAngle;
    float LimitRollAngle;
    float MaxHigh;
    float MinLow;
    float PostureRestrictions_x;
    float DefaultHeight;
    float ParallelHigh;

    // 机体
    float BodyWeight;
    float WheelTrack;
    float thigh;
    float shank;
    float MotorSpacing;

    float PayloadWeight;
    float PitchControlCompensation;
    float AccOffsetX;
    int JumpingState;

} ConfigurationParameter_t;

extern ConfigurationParameter_t ConfigurationParameter;

float ArcToAngle(float arc);
float AngleToArc(float angle);
int RightInverseKinematics(float x, float y, float p, float* ax);
int LeftInverseKinematics(float x, float y, float p, float* ax);

#endif