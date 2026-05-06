#ifndef ROBOT_CONFIG_h
#define ROBOT_CONFIG_h

#include <Arduino.h>
#include "filter.h"


#define CLAMP(x, lower, upper) (min(upper, max(x, lower)))
#define SCK_PIN            SCK
#define MOSI_PIN           MOSI
#define MISO_PIN           MISO
#define CS_PIN             D6          // IMU SPI CS

// #define CAN_TX_PIN         GPIO_NUM_18  
// #define CAN_RX_PIN         GPIO_NUM_17  

#define SBUS_RX            D12   
#define SBUS_TX            D13   

#define RXD1               D10
#define TXD1               D11

#define LED_Pin            D13
#define Buzzer_Pin         D13
#define buttonPin          D14
#define analogInPin        D12    // 电池电压检测



#endif