#include <Arduino.h>
#include <ICM45686.h>
#include <SimpleFOC.h>
#include "IMUSystem.h"

// 创建 IMU 系统实例
IMUSystem imu;

void setup() {
  // 初始化串口
  Serial.begin(115200);
  while (!Serial) {
    ; // 等待串口连接
  }
  
  Serial.println("Initializing IMU...");
  
  // 初始化 IMU
  if (!imu.begin()) {
    Serial.println("Failed to initialize IMU!");
    while (1) {
      delay(1000);
    }
  }
  
  Serial.println("IMU initialized successfully!");
  
  // 校准陀螺仪
  Serial.println("Calibrating gyroscope...");
  Serial.println("Please keep the robot stationary during calibration.");
  imu.calibrateGyro();
  Serial.println("Gyro calibration complete!");
  
  // 可以根据需要设置 IMU 安装姿态
  // 例如：imu.setMountingZ90(); // IMU 绕 Z 轴旋转 90 度安装
}

void loop() {
  // 更新 IMU 数据
  imu.update();
  
  // 获取 IMU 状态
  const ImuState& state = imu.state();
  
  // 打印 IMU 数据到串口
  Serial.print("Roll: ");
  Serial.print(state.roll);
  Serial.print("°, Pitch: ");
  Serial.print(state.pitch);
  Serial.print("°, Yaw: ");
  Serial.print(state.yaw);
  Serial.print("°, Temp: ");
  Serial.print(state.temp);
  Serial.println("°C");
  
  // 打印加速度计数据
  Serial.print("Accel: X=");
  Serial.print(state.filtered_accel.x);
  Serial.print(", Y=");
  Serial.print(state.filtered_accel.y);
  Serial.print(", Z=");
  Serial.println(state.filtered_accel.z);
  
  // 打印陀螺仪数据
  Serial.print("Gyro: X=");
  Serial.print(state.filtered_gyro_deg.x);
  Serial.print(", Y=");
  Serial.print(state.filtered_gyro_deg.y);
  Serial.print(", Z=");
  Serial.println(state.filtered_gyro_deg.z);
  
  // 延迟一段时间
  delay(100);
}