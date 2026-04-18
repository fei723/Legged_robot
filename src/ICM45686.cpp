#include "ICM45686.h"

SPIClass *hspi = new SPIClass(HSPI);

void writeByte(uint8_t reg, uint8_t val) {
    hspi->beginTransaction(ICM_SPI_SETTINGS);
    digitalWrite(CS_PIN, LOW);
    hspi->transfer(reg);    // 写操作最高位为 0
    hspi->transfer(val);
    digitalWrite(CS_PIN, HIGH);
    hspi->endTransaction();
}

uint8_t readByte(uint8_t reg) {
    uint8_t val;
    hspi->beginTransaction(ICM_SPI_SETTINGS);
    digitalWrite(CS_PIN, LOW);
    hspi->transfer(reg | 0x80); // 读操作最高位为 1
    val = hspi->transfer(0x00);
    digitalWrite(CS_PIN, HIGH);
    hspi->endTransaction();
    return val;
}

bool initICM45686() {
    Serial.printf("SPI Pins -> SCK: %d, MISO: %d, MOSI: %d, CS: %d\n", SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);

    // 1. 绝对优先：在开启 SPI 前，先强行将 CS 拉高
    pinMode(CS_PIN, OUTPUT);
    digitalWrite(CS_PIN, HIGH); 
    delay(100); // 必须留够上电/稳定的时间

    // 2. 初始化 SPI
    hspi->begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);
    delay(10);
    
    // ==========================================================
    // 3. 核心修复：冲刷 SPI 状态机 (SPI Flush)
    // ==========================================================
    hspi->beginTransaction(ICM_SPI_SETTINGS);
    digitalWrite(CS_PIN, LOW);
    for (int i = 0; i < 16; i++) {
        hspi->transfer(0xFF); // 发送空时钟
    }
    digitalWrite(CS_PIN, HIGH);
    hspi->endTransaction();
    delay(20);

    // 4. 检查 ID - 先检查设备是否响应
    uint8_t who = readByte(UB0_REG_WHO_AM_I);
    Serial.printf("读取到的 WHO_AM_I 寄存器值为: 0x%02X\n", who);
    
    if (who != WHO_AM_I_VAL) {
        Serial.println("❌ 设备ID不匹配，重新尝试复位...");
        
        // 尝试软件复位 - 使用正确的复位方法
        // 注意：ICM-45686没有专门的PWR_MGMT0复位寄存器，需要使用其他方法
        // 先尝试读取其他寄存器来唤醒设备
        readByte(UB0_REG_ACCEL_CONFIG0);
        delay(50);
        
        who = readByte(UB0_REG_WHO_AM_I);
        Serial.printf("重新读取 WHO_AM_I: 0x%02X\n", who);
        
        if (who != WHO_AM_I_VAL) {
            Serial.println("❌ 依然读取失败，请检查硬件连接");
            return false;
        }
    }

    // 5. 配置传感器 - 根据手册正确配置
    Serial.println("✅ 配置传感器参数...");
    
    // 配置加速度计：量程±8g，ODR 200Hz
    writeByte(UB0_REG_ACCEL_CONFIG0, (gpm8 << 4) | ODR_200HZ);
    delay(10);
    
    // 配置陀螺仪：量程±2000dps，ODR 200Hz  
    writeByte(UB0_REG_GYRO_CONFIG0, (dps2000 << 4) | ODR_200HZ);
    delay(10);
    
    // 6. 配置FIFO（如果需要使用）
    // 设置FIFO深度为2K字节（推荐设置）
    writeByte(UB0_REG_FIFO_CONFIG0, 0x07); // 000111 = 2K bytes
    delay(10);
    
    // 7. 启用传感器
    Serial.println("✅ 启用传感器...");
    
    // 注意：ICM-45686没有PWR_MGMT0寄存器，传感器在配置后自动启用
    // 等待传感器稳定
    delay(100);

    Serial.println("✅ ICM-45686 初始化成功！");
    return true;
}

void readIMUData(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz, int16_t &temp) {
    uint8_t buffer[14];
    
    // 从温度数据开始连续读取14个字节
    hspi->beginTransaction(ICM_SPI_SETTINGS);
    digitalWrite(CS_PIN, LOW);
    hspi->transfer(UB0_REG_TEMP_DATA1 | 0x80); // 从温度高位开始读取
    
    for (int i = 0; i < 14; i++) {
        buffer[i] = hspi->transfer(0x00);
    }
    
    digitalWrite(CS_PIN, HIGH);
    hspi->endTransaction();

    // 根据手册，数据顺序为：
    // [0-1]: 温度
    // [2-7]: 加速度计 XYZ（X:2-3, Y:4-5, Z:6-7）
    // [8-13]: 陀螺仪 XYZ（X:8-9, Y:10-11, Z:12-13）
    
    // ICM-45686 默认使用大端序 (Big Endian)
    temp = (int16_t)((buffer[0] << 8) | buffer[1]);
    
    ax = (int16_t)((buffer[2] << 8) | buffer[3]);
    ay = (int16_t)((buffer[4] << 8) | buffer[5]);
    az = (int16_t)((buffer[6] << 8) | buffer[7]);
    
    gx = (int16_t)((buffer[8] << 8) | buffer[9]);
    gy = (int16_t)((buffer[10] << 8) | buffer[11]);
    gz = (int16_t)((buffer[12] << 8) | buffer[13]);
}