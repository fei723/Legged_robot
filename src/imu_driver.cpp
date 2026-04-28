#include "imu_driver.h"

// --- 内部寄存器地址与常量宏定义 ---
#define REG_ACCEL_DATA_X1  0x00
#define REG_PWR_MGMT0      0x10
#define REG_WHO_AM_I       0x72
#define WHO_AM_I_VAL       0xE9

// 寄存器地址定义
#define REG_ACCEL_CONFIG0    0x11
#define REG_GYRO_CONFIG0     0x12

// 量程比例因子 (±8g, ±2000dps)
const float ACCEL_SCALE_8G = 4096.0f;
const float GYRO_SCALE_2000DPS = 16.4f;

// 构造函数：初始化片选引脚和 SPI 速率 (5MHz, MSB First, SPI Mode 0)
ICM45686::ICM45686(uint8_t csPin) : _csPin(csPin), _spiSettings(5000000, MSBFIRST, SPI_MODE0) {
    accelX = accelY = accelZ = 0.0f;
    gyroX = gyroY = gyroZ = 0.0f;
    tempC = 0.0f;
}

bool ICM45686::begin() {
    // 片选引脚初始化
    pinMode(_csPin, OUTPUT);
    digitalWrite(_csPin, HIGH);

    delay(10); // 等待上电稳定

    // 验证设备连接
    uint8_t whoAmI = readRegister(REG_WHO_AM_I);
    if (whoAmI != WHO_AM_I_VAL) {
        return false; // 通信失败或芯片ID不匹配
    }

    // 复位传感器
    writeRegister(REG_PWR_MGMT0, 0x80); // 软件复位
    delay(100); // 等待复位完成

    // 配置加速度计：±8g量程，1kHz采样率，低噪声模式
    writeRegister(REG_ACCEL_CONFIG0, 0x03); // ACCEL_FSR=±8g, ACCEL_ODR=1kHz

    // 配置陀螺仪：±2000dps量程，1kHz采样率，低噪声模式
    writeRegister(REG_GYRO_CONFIG0, 0x03); // GYRO_FSR=±2000dps, GYRO_ODR=1kHz

    // 唤醒传感器并进入 Low Noise (LN) 模式
    writeRegister(REG_PWR_MGMT0, 0x0F); // ACCEL_MODE=LN, GYRO_MODE=LN
    delay(50); // 等待传感器稳定

    return true;
}

bool ICM45686::update() {
    uint8_t rawData[14];
    
    // 连续读取 14 个字节的数据
    readBurst(REG_ACCEL_DATA_X1, rawData, 14);

    // 小端模式(Little Endian) 拼接数据
    int16_t ax = (rawData[1] << 8) | rawData[0];
    int16_t ay = (rawData[3] << 8) | rawData[2];
    int16_t az = (rawData[5] << 8) | rawData[4];

    int16_t gx = (rawData[7] << 8) | rawData[6];
    int16_t gy = (rawData[9] << 8) | rawData[8];
    int16_t gz = (rawData[11] << 8) | rawData[10];

    int16_t t = (rawData[13] << 8) | rawData[12];

    // 转换为真实的物理单位
    // 使用正确的比例因子：±8g量程对应4096 LSB/g，±2000dps量程对应16.4 LSB/(dps)
    accelX = ax / ACCEL_SCALE_8G;
    accelY = ay / ACCEL_SCALE_8G;
    accelZ = az / ACCEL_SCALE_8G;

    gyroX = gx / GYRO_SCALE_2000DPS;
    gyroY = gy / GYRO_SCALE_2000DPS;
    gyroZ = gz / GYRO_SCALE_2000DPS;

    tempC = (t / 128.0f) + 25.0f;

    return true;
}

// --- 底层 SPI 通信封装 ---

void ICM45686::writeRegister(uint8_t reg, uint8_t value) {
    SPI.beginTransaction(_spiSettings);
    digitalWrite(_csPin, LOW);
    SPI.transfer(reg & 0x7F);  // 最高位为0表示写
    SPI.transfer(value);
    digitalWrite(_csPin, HIGH);
    SPI.endTransaction();
}

uint8_t ICM45686::readRegister(uint8_t reg) {
    SPI.beginTransaction(_spiSettings);
    digitalWrite(_csPin, LOW);
    SPI.transfer(reg | 0x80);  // 最高位为1表示读
    uint8_t val = SPI.transfer(0x00);
    digitalWrite(_csPin, HIGH);
    SPI.endTransaction();
    return val;
}

void ICM45686::readBurst(uint8_t reg, uint8_t* buffer, uint8_t len) {
    SPI.beginTransaction(_spiSettings);
    digitalWrite(_csPin, LOW);
    SPI.transfer(reg | 0x80);
    for (uint8_t i = 0; i < len; i++) {
        buffer[i] = SPI.transfer(0x00);
    }
    digitalWrite(_csPin, HIGH);
    SPI.endTransaction();
}