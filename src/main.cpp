#include <Arduino.h>
#include "ICM45686.h"
#include "IMUSystem.h"

// FireBeetle2 ESP32-S3 板载LED
#define LED_PIN 21

// 使用指针管理 IMU 系统实例
IMUSystem* imu = nullptr;

// 状态变量
bool imuInitialized = false;

void setup() {
  // 初始化 LED 引脚
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  
  // 初始化串口通信
  Serial.begin(115200);
  Serial.println("\n=== FireBeetle2 ESP32-S3 IMU 测试 ===");
  
  // 等待串口稳定
  delay(1000);
  
  // 闪烁 LED 表示系统启动
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(200);
    digitalWrite(LED_PIN, LOW);
    delay(200);
  }
  
  Serial.println("System starting...");
  
  // 创建 IMU 系统实例
  Serial.println("Creating IMU system instance...");
  imu = new IMUSystem();
  
  if (imu == nullptr) {
    Serial.println("❌ Failed to create IMU instance!");
    while (1) {
      // 错误状态：快速闪烁
      digitalWrite(LED_PIN, HIGH);
      delay(100);
      digitalWrite(LED_PIN, LOW);
      delay(100);
    }
  }
  
  // 初始化 IMU
  Serial.println("Initializing ICM45686 sensor...");
  if (!imu->begin()) {
    Serial.println("❌ IMU initialization failed!");
    while (1) {
      // 错误状态：慢速闪烁
      digitalWrite(LED_PIN, HIGH);
      delay(500);
      digitalWrite(LED_PIN, LOW);
      delay(500);
    }
  }
  
  imuInitialized = true;
  Serial.println("✅ IMU initialized successfully!");
  
  // 校准陀螺仪
  Serial.println("\n🔄 Calibrating gyroscope...");
  Serial.println("Please keep the robot stationary during calibration.");
  
  // 校准过程中的 LED 指示
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(100);
    digitalWrite(LED_PIN, LOW);
    delay(100);
  }
  
  imu->calibrateGyro();
  Serial.println("✅ Gyro calibration complete!");
  
  // 校准完成指示
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(300);
    digitalWrite(LED_PIN, LOW);
    delay(300);
  }
  
  Serial.println("\n=== System ready ===");
  Serial.println("Starting IMU data acquisition...");
  Serial.println("====================================");
}

void loop() {
  // LED 闪烁作为正常工作状态的指示灯
  digitalWrite(LED_PIN, HIGH);
  
  // 更新 IMU 数据
  if (imuInitialized && imu != nullptr) {
    imu->update();
    
    // 获取 IMU 状态
    const ImuState& state = imu->state();
    
    // 打印姿态数据
    Serial.print("Roll: ");
    Serial.print(state.roll, 2);
    Serial.print("°, Pitch: ");
    Serial.print(state.pitch, 2);
    Serial.print("°, Yaw: ");
    Serial.print(state.yaw, 2);
    Serial.print("°, Temp: ");
    Serial.print(state.temp, 1);
    Serial.println("°C");
    
    // 打印加速度计数据
    Serial.print("Accel: X=");
    Serial.print(state.filtered_accel.x, 3);
    Serial.print(", Y=");
    Serial.print(state.filtered_accel.y, 3);
    Serial.print(", Z=");
    Serial.println(state.filtered_accel.z, 3);
    
    // 打印陀螺仪数据
    Serial.print("Gyro: X=");
    Serial.print(state.filtered_gyro_deg.x, 2);
    Serial.print(", Y=");
    Serial.print(state.filtered_gyro_deg.y, 2);
    Serial.print(", Z=");
    Serial.println(state.filtered_gyro_deg.z, 2);
    
    Serial.println("------------------------------------");
  }
  
  delay(500);
  digitalWrite(LED_PIN, LOW);
  delay(500);
}