#include <Arduino.h>
#include <SPI.h>

// --- 引脚定义 ---
#define SCK_PIN   SCK
#define MOSI_PIN  MOSI
#define MISO_PIN  MISO
#define CS_PIN    D6
#define LED_PIN   21

// --- ICM-45686 寄存器地址 ---
#define REG_ACCEL_DATA_X1  0x00  // 数据起始地址 (Accel X MSB)
#define REG_PWR_MGMT0      0x10  // 电源及模式管理寄存器
#define REG_WHO_AM_I       0x72  // 设备 ID 寄存器

// --- 预期 WHO_AM_I 值 ---
#define WHO_AM_I_VAL       0xE9

// SPI 设置：ICM45686 支持最高 24MHz。此处使用 5MHz，MSB First, SPI Mode 0 
SPISettings icmSPISettings(5000000, MSBFIRST, SPI_MODE0);

// 向指定寄存器写入 1 个字节
void writeRegister(uint8_t reg, uint8_t value) {
  SPI.beginTransaction(icmSPISettings);
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(reg & 0x7F);  // 最高位设为 0，表示写操作
  SPI.transfer(value);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
}

// 从指定寄存器读取 1 个字节
uint8_t readRegister(uint8_t reg) {
  SPI.beginTransaction(icmSPISettings);
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(reg | 0x80);  // 最高位设为 1，表示读操作
  uint8_t val = SPI.transfer(0x00);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
  return val;
}

// 连续读取多个字节（Burst Read）
void readBurst(uint8_t reg, uint8_t* buffer, uint8_t len) {
  SPI.beginTransaction(icmSPISettings);
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(reg | 0x80);  // 最高位设为 1，表示读操作
  for (uint8_t i = 0; i < len; i++) {
    buffer[i] = SPI.transfer(0x00);
  }
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
}

void setup() {
  Serial.begin(115200);
  
  // LED 引脚初始化
  pinMode(LED_PIN, OUTPUT);
  
  // 片选引脚初始化
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);

  // 初始化 SPI 总线 (SCK, MISO, MOSI, SS)
  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);
  delay(100);

  // 1. 验证设备连接 (WHO_AM_I)
  uint8_t whoAmI = readRegister(REG_WHO_AM_I);
  Serial.print("读取到的 WHO_AM_I: 0x");
  Serial.println(whoAmI, HEX);
  
  if (whoAmI != WHO_AM_I_VAL) {
    Serial.println("无法连接到 ICM-45686，请检查接线！");
    while (1) {
      // 错误状态：LED 快速闪烁
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      delay(100);
    }
  }
  Serial.println("ICM-45686 连接成功！");

  // 2. 唤醒传感器并进入 Low Noise (LN) 模式
  // PWR_MGMT0 (0x10) 寄存器： 
  // [3:2] GYRO_MODE = 11 (LN模式)
  // [1:0] ACCEL_MODE = 11 (LN模式)
  // 合计写入 0x0F
  writeRegister(REG_PWR_MGMT0, 0x0F);
  delay(50); // 等待传感器稳定
}

void loop() {
  uint8_t rawData[14];
  
  // 连续读取从 0x00 开始的 14 个字节
  readBurst(REG_ACCEL_DATA_X1, rawData, 14);

  // 注意：ICM45686 默认为小端模式 (Little Endian)，低字节 LSB 在前，高字节 MSB 在后！
  // 所以偶数索引(0,2,4...)是低位，奇数索引(1,3,5...)是高位
  int16_t accel_x = (rawData[1] << 8) | rawData[0];
  int16_t accel_y = (rawData[3] << 8) | rawData[2];
  int16_t accel_z = (rawData[5] << 8) | rawData[4];

  int16_t gyro_x  = (rawData[7] << 8) | rawData[6];
  int16_t gyro_y  = (rawData[9] << 8) | rawData[8];
  int16_t gyro_z  = (rawData[11] << 8) | rawData[10];

  int16_t temp    = (rawData[13] << 8) | rawData[12];

  // 计算真实的物理量 (假设量程为默认的 ±8g 和 ±2000dps，具体换算依据你后续配置的量程而定)
  // float real_temp = (temp / 128.0) + 25.0;
  
  // 1. 定义比例因子 (请根据你实际在寄存器里配置的量程修改！)
  // 加速度计: 量程 ±8g -> 4096 LSB/g (如果是 ±16g 则是 2048, ±32g 则是 1024)
  const float ACCEL_SCALE = 4096.0; 
  
  // 陀螺仪: 量程 ±2000 dps -> 16.4 LSB/dps (如果是 ±4000dps 则是 8.2)
  const float GYRO_SCALE = 16.4;    

  // 2. 转换为真实的物理单位
  float accel_x_g = accel_x / ACCEL_SCALE;
  float accel_y_g = accel_y / ACCEL_SCALE;
  float accel_z_g = accel_z / ACCEL_SCALE;

  float gyro_x_dps = gyro_x / GYRO_SCALE;
  float gyro_y_dps = gyro_y / GYRO_SCALE;
  float gyro_z_dps = gyro_z / GYRO_SCALE;

  float temp_c = (temp / 128.0) + 25.0;

  // 3. 串口输出人类可读的标准单位数据
  Serial.print("Accel [g]: X=");
  Serial.print(accel_x_g, 3); // 保留3位小数
  Serial.print("  Y=");
  Serial.print(accel_y_g, 3);
  Serial.print("  Z=");
  Serial.print(accel_z_g, 3);

  Serial.print(" | Gyro [dps]: X=");
  Serial.print(gyro_x_dps, 2); // 保留2位小数
  Serial.print("  Y=");
  Serial.print(gyro_y_dps, 2);
  Serial.print("  Z=");
  Serial.print(gyro_z_dps, 2);

  Serial.print(" | Temp [°C]: ");
  Serial.println(temp_c, 2);

  // 翻转 LED 引脚电平，指示程序正在正常运行
  digitalWrite(LED_PIN, !digitalRead(LED_PIN));

  // 控制输出速率
  delay(100);
}