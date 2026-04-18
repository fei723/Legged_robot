#ifndef ICM45686_H
#define ICM45686_H

#include <SPI.h>
#include <Arduino.h>

// 根据你的硬件定义修改引脚
#define SCK_PIN   SCK
#define MOSI_PIN  MOSI
#define MISO_PIN  MISO
#define CS_PIN    D6

// 45686 核心参数
#define WHO_AM_I_VAL   0xE9  

// ========== User Bank 0 (根据手册修正地址) ==========
#define UB0_REG_WHO_AM_I          0x72  // WHO_AM_I 寄存器地址
#define UB0_REG_ACCEL_CONFIG0     0x1B  // 加速度计配置0
#define UB0_REG_GYRO_CONFIG0      0x1C  // 陀螺仪配置0
#define UB0_REG_FIFO_CONFIG0      0x1D  // FIFO配置0
#define UB0_REG_FIFO_CONFIG1_0    0x1E  // FIFO水印阈值低字节
#define UB0_REG_FIFO_CONFIG1_1    0x1F  // FIFO水印阈值高字节
#define UB0_REG_TEMP_DATA1        0x1D  // 温度数据高位 (注意：与FIFO_CONFIG0地址相同，但功能不同)
#define UB0_REG_TEMP_DATA0        0x1E  // 温度数据低位
#define UB0_REG_ACCEL_DATA_X1     0x1F  // 加速度计X轴高位
#define UB0_REG_ACCEL_DATA_X0     0x20  // 加速度计X轴低位
#define UB0_REG_ACCEL_DATA_Y1     0x21  // 加速度计Y轴高位
#define UB0_REG_ACCEL_DATA_Y0     0x22  // 加速度计Y轴低位
#define UB0_REG_ACCEL_DATA_Z1     0x23  // 加速度计Z轴高位
#define UB0_REG_ACCEL_DATA_Z0     0x24  // 加速度计Z轴低位
#define UB0_REG_GYRO_DATA_X1      0x25  // 陀螺仪X轴高位
#define UB0_REG_GYRO_DATA_X0      0x26  // 陀螺仪X轴低位
#define UB0_REG_GYRO_DATA_Y1      0x27  // 陀螺仪Y轴高位
#define UB0_REG_GYRO_DATA_Y0      0x28  // 陀螺仪Y轴低位
#define UB0_REG_GYRO_DATA_Z1      0x29  // 陀螺仪Z轴高位
#define UB0_REG_GYRO_DATA_Z0      0x2A  // 陀螺仪Z轴低位

// SPI 设置：ICM 系列在 Mode 3 (CPOL=1, CPHA=1) 下运行最稳定
const SPISettings ICM_SPI_SETTINGS(10000000, MSBFIRST, SPI_MODE3);

enum GyroFS { dps4000 = 0x00, dps2000 = 0x01, dps1000 = 0x02, dps500 = 0x03 };
enum AccelFS { gpm32 = 0x00, gpm16 = 0x01, gpm8 = 0x02, gpm4 = 0x03, gpm2 = 0x04 };
enum ODR { ODR_400HZ = 7, ODR_200HZ = 8, ODR_100HZ = 9, ODR_50HZ = 10 };

bool initICM45686();
void readIMUData(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz, int16_t &temp);

#endif