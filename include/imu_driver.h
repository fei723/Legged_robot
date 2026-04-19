#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H

#include <Arduino.h>
#include <SPI.h>

class ICM45686 {
public:
    // 构造函数，传入片选(CS)引脚号
    ICM45686(uint8_t csPin);

    // 初始化传感器，检查通信并设置模式。返回 true 表示成功
    bool begin();

    // 从传感器读取底层寄存器，并将其转换为标准的物理单位
    bool update();

    // 传感器数据 (调用 update() 后更新)
    float accelX, accelY, accelZ; // 加速度单位: g
    float gyroX, gyroY, gyroZ;    // 角速度单位: dps (度/秒)
    float tempC;                  // 温度单位: °C

private:
    uint8_t _csPin;
    SPISettings _spiSettings;

    // 内部底层读写函数
    void writeRegister(uint8_t reg, uint8_t value);
    uint8_t readRegister(uint8_t reg);
    void readBurst(uint8_t reg, uint8_t* buffer, uint8_t len);
};

#endif