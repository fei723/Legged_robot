#include "mahony_filter.h"

MahonyFilter::MahonyFilter(float kp, float ki) : twoKp(kp), twoKi(ki), _integralFBx(0.0f), _integralFBy(0.0f), _integralFBz(0.0f), 
                               _sampleFreq(100.0f), _halfT(0.005f), _firstUpdate(true) {
    // 初始化四元数为单位四元数 (代表无旋转)
    _q0 = 1.0f;
    _q1 = 0.0f;
    _q2 = 0.0f;
    _q3 = 0.0f;
}

void MahonyFilter::begin(float sampleFreq) {
    _sampleFreq = sampleFreq;
    _halfT = 1.0f / (_sampleFreq * 2.0f); // 半个采样周期
    _firstUpdate = true;
}

void MahonyFilter::update(float gx, float gy, float gz, float ax, float ay, float az) {
    float recipNorm;
    float halfvx, halfvy, halfvz;
    float halfex, halfey, halfez;
    float qa, qb, qc;

    // 归一化加速度计数据
    recipNorm = sqrtf(ax * ax + ay * ay + az * az);
    if(recipNorm > 0.0f) {
        recipNorm = 1.0f / recipNorm;
        ax *= recipNorm;
        ay *= recipNorm;
        az *= recipNorm;
    }

    // 计算估计的重力方向 (基于当前的四元数 q)
    halfvx = _q1 * _q3 - _q0 * _q2;
    halfvy = _q0 * _q1 + _q2 * _q3;
    halfvz = _q0 * _q0 - 0.5f + _q3 * _q3;

    // 计算误差 (向量叉乘)
    halfex = (ay * halfvz - az * halfvy);
    halfey = (az * halfvx - ax * halfvz);
    halfez = (ax * halfvy - ay * halfvx);

    // 应用 PI 控制器修正陀螺仪数据
    // 【修改点】：使用公开的 twoKi 变量
    if(twoKi > 0.0f) {
        // 积分项
        _integralFBx += twoKi * halfex * _halfT * 2.0f; 
        _integralFBy += twoKi * halfey * _halfT * 2.0f;
        _integralFBz += twoKi * halfez * _halfT * 2.0f;

        gx += _integralFBx;
        gy += _integralFBy;
        gz += _integralFBz;
    } else {
        // 如果Ki为0，则清零积分项
        _integralFBx = 0.0f;
        _integralFBy = 0.0f;
        _integralFBz = 0.0f;
    }

    // 比例项
    // 【修改点】：使用公开的 twoKp 变量
    gx += twoKp * halfex;
    gy += twoKp * halfey;
    gz += twoKp * halfez;

    // 积分四元数 (更新姿态)
    // 这里使用一阶龙格库塔法
    qa = _q0;
    qb = _q1;
    qc = _q2;
    _q0 += (-qb * gx - qc * gy - _q3 * gz) * _halfT;
    _q1 += (qa * gx + qc * gz - _q3 * gy) * _halfT;
    _q2 += (qa * gy - qb * gz + _q3 * gx) * _halfT;
    _q3 += (qa * gz + qb * gy - qc * gx) * _halfT;

    // 归一化四元数
    normalizeQuaternion();
}

void MahonyFilter::normalizeQuaternion() {
    float recipNorm = sqrtf(_q0 * _q0 + _q1 * _q1 + _q2 * _q2 + _q3 * _q3);
    if(recipNorm > 0.0f) {
        recipNorm = 1.0f / recipNorm;
        _q0 *= recipNorm;
        _q1 *= recipNorm;
        _q2 *= recipNorm;
        _q3 *= recipNorm;
    }
}

void MahonyFilter::getEulerAnglesRadians(float& roll, float& pitch, float& yaw) {
    // 从四元数转换为欧拉角 (弧度)
    roll = atan2f(2.0f * (_q0*_q1 + _q2*_q3), 1.0f - 2.0f * (_q1*_q1 + _q2*_q2));
    pitch = asinf(-2.0f * (_q1*_q3 - _q0*_q2));
    yaw = atan2f(2.0f * (_q1*_q2 + _q0*_q3), 1.0f - 2.0f * (_q2*_q2 + _q3*_q3));
}

void MahonyFilter::getEulerAnglesDegrees(float& roll, float& pitch, float& yaw) {
    getEulerAnglesRadians(roll, pitch, yaw);
    roll *= 180.0f / M_PI;
    pitch *= 180.0f / M_PI;
    yaw *= 180.0f / M_PI;
}

void MahonyFilter::getQuaternion(float& q0, float& q1, float& q2, float& q3) {
    q0 = _q0;
    q1 = _q1;
    q2 = _q2;
    q3 = _q3;
}