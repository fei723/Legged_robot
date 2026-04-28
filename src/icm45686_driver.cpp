#include "icm45686_driver.h"

ICM45686_Driver::ICM45686_Driver(SPIClass &spi, uint8_t csPin)
  : _imu(spi, csPin)
{}

bool ICM45686_Driver::begin() {
    if (_imu.begin() != 0) {
        return false;
    }

    _imu.startAccel(100, 16);
    _imu.startGyro(100, 2000);
    delay(100);
    return true;
}

void ICM45686_Driver::update() {
    inv_imu_sensor_data_t data;
    _imu.getDataFromRegisters(data);

    // 转换成标准单位
    ax = (float)data.accel_data[0] / ACC_SCALE;
    ay = (float)data.accel_data[1] / ACC_SCALE;
    az = (float)data.accel_data[2] / ACC_SCALE;

    gx = (float)data.gyro_data[0] / GYRO_SCALE;
    gy = (float)data.gyro_data[1] / GYRO_SCALE;
    gz = (float)data.gyro_data[2] / GYRO_SCALE;

    temp = 25.0f + (float)data.temp_data / 128.0f;
}