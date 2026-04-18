#include "Mahony_Filter.h"
#include <math.h>


//构造函数生成 
MahonyFilter::MahonyFilter(float kp, float ki) : twoKp(kp), twoKi(ki), 
    q0(1.0f), q1(0.0f), q2(0.0f), q3(0.0f), 
    integralFBx(0.0f), integralFBy(0.0f), integralFBz(0.0f) {}


void MahonyFilter::update(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
    float recipNorm;
    float halfvx, halfvy, halfvz;
    float halfex, halfey, halfez;

    if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))){
        //归一化加速度计测量值
        recipNorm = 1.0f / sqrt(ax * ax + ay * ay + az * az);
        ax *=recipNorm;
        ay *=recipNorm;
        az *=recipNorm; 

        halfvx = q1*q3-q0*q2;
        halfvy = q0*q1+q2*q3;
        halfvz = q0*q0-0.5f+q3*q3;

        halfex = (ay*halfvz - az*halfvy);
        halfey = (az*halfvx - ax*halfvz);
        halfez = (ax*halfvy - ay*halfvx);

        

    }

}