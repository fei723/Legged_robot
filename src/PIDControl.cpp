#include "PIDControl.h"

PIDController::PIDController(float p, float i, float d, float ramp, float limit) {
    Kp = p;
    Ki = i;
    Kd = d;
    integral = 0;
    previousError = 0;
    outputLimit = limit;
    output = 0;
}

float PIDController::compute(float error, float dt) {
    integral += error * dt;
    integral = constrainFloat(integral, -outputLimit, outputLimit);

    float deriv = (error - previousError) / dt;

    output = Kp * error + Ki * integral + Kd * deriv;
    output = constrainFloat(output, -outputLimit, outputLimit);

    previousError = error;
    return output;
}

void PIDController::setParameters(float p, float i, float d, float limit) {
    Kp = p;
    Ki = i;
    Kd = d;
    if (limit > 0) {
        outputLimit = limit;
    }
}

void PIDController::setKp(float p) {
    Kp = p;
}

void PIDController::setKi(float i) {
    Ki = i;
}

void PIDController::setKd(float d) {
    Kd = d;
}

void PIDController::setOutputLimit(float limit) {
    outputLimit = limit;
}

void PIDController::reset() {
    integral = 0;
    previousError = 0;
    output = 0;
}

MyPIDController::MyPIDController(float p, float i, float d, float iLim, float outLim, float deltaT) {
    Kp = p;
    Ki = i;
    Kd = d;
    iLimit = iLim;
    outputLimit = outLim;
    dt = deltaT;
    integral = 0;
    previousError = 0;
    output = 0;
    error = 0;
    deriv = 0;
    outP = 0;
    outI = 0;
    outD = 0;
}

float MyPIDController::compute(float error, float dt) {
    this->error = error;

    integral += error * dt;
    if (iLimit != 0) {
        integral = constrainFloat(integral, -iLimit, iLimit);
    }

    float derivative = (error - previousError) / dt;
    deriv = derivative;

    outP = Kp * error;
    outI = Ki * integral;
    outD = Kd * derivative;

    output = outP + outI + outD;
    output = constrainFloat(output, -outputLimit, outputLimit);

    previousError = error;
    return output;
}

void MyPIDController::setParameters(float p, float i, float d, float iLim, float outLim) {
    Kp = p;
    Ki = i;
    Kd = d;
    if (iLim > 0) {
        iLimit = iLim;
    }
    if (outLim > 0) {
        outputLimit = outLim;
    }
}

void MyPIDController::setKp(float p) {
    Kp = p;
}

void MyPIDController::setKi(float i) {
    Ki = i;
}

void MyPIDController::setKd(float d) {
    Kd = d;
}

void MyPIDController::setILimit(float limit) {
    iLimit = limit;
}

void MyPIDController::setOutputLimit(float limit) {
    outputLimit = limit;
}

void MyPIDController::reset() {
    integral = 0;
    previousError = 0;
    output = 0;
    error = 0;
    deriv = 0;
    outP = 0;
    outI = 0;
    outD = 0;
}

float constrainFloat(float value, float minVal, float maxVal) {
    if (value < minVal) return minVal;
    else if (value > maxVal) return maxVal;
    else return value;
}