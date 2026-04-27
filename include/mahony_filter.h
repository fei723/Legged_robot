#ifndef MAHONY_FILTER_H
#define MAHONY_FILTER_H

#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

class MahonyFilter {
public:
    MahonyFilter(float kp = 0.400f, float ki = 0.001f);
    void begin(float sampleFreq = 200.0f); // 默认200Hz采样频率
    void update(float gx, float gy, float gz, float ax, float ay, float az);
    
    // 获取姿态角 (弧度)
    void getEulerAnglesRadians(float& roll, float& pitch, float& yaw);
    // 获取姿态角 (度)
    void getEulerAnglesDegrees(float& roll, float& pitch, float& yaw);
    
    // 获取四元数
    void getQuaternion(float& q0, float& q1, float& q2, float& q3);

    float twoKp;                 // 比例增益 (2 * Kp)
    float twoKi;                 // 积分增益 (2 * Ki)

private:
    float _q0, _q1, _q2, _q3;  // 四元数
    float _integralFBx, _integralFBy, _integralFBz; // 积分误差
    float _sampleFreq;         // 采样频率
    float _halfT;              // 半个采样周期
    bool _firstUpdate;
    
    void normalizeQuaternion();
};

#endif