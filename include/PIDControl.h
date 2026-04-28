#ifndef PID_CONTROL_H
#define PID_CONTROL_H

#include <Arduino.h>

class PIDController {
public:
    float Kp;
    float Ki;
    float Kd;
    float integral;
    float previousError;
    float outputLimit;
    float output;

    PIDController(float p = 0, float i = 0, float d = 0, float ramp = 0, float limit = 0);

    float compute(float error, float dt);
    void setParameters(float p, float i, float d, float limit = 0);
    void setKp(float p);
    void setKi(float i);
    void setKd(float d);
    void setOutputLimit(float limit);
    void reset();
};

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
    float dt;

    MyPIDController(float p = 0, float i = 0, float d = 0, float iLimit = 0, float outputLimit = 0, float dt = 0);

    float compute(float error, float dt);
    void setParameters(float p, float i, float d, float iLim = 0, float outLim = 0);
    void setKp(float p);
    void setKi(float i);
    void setKd(float d);
    void setILimit(float limit);
    void setOutputLimit(float limit);
    void reset();
};

float constrainFloat(float value, float minVal, float maxVal);

#endif