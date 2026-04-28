#ifndef ICM45686_DRIVER_H
#define ICM45686_DRIVER_H

#include <Arduino.h>
#include <SPI.h>
#include "ICM45686.h"  // 你原来的库头文件

class ICM45686_Driver {
public:
    // 构造函数：传入SPI和CS引脚
    ICM45686_Driver(SPIClass &spi, uint8_t csPin);

    // 初始化IMU
    bool begin();

    // 更新数据（必须主循环里调用）
    void update();

    // 对外接口：处理好的数据
    float ax;   // g
    float ay;
    float az;
    float gx;   // dps
    float gy;
    float gz;
    float temp; // 摄氏度

private:
    ICM456xx _imu;
    const float ACC_SCALE = 2048.0f;   // ±16g
    const float GYRO_SCALE = 16.4f;   // ±2000dps
};

#endif