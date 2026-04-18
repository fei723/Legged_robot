#ifndef WIFI_TIME_H
#define WIFI_TIME_H

#include <Arduino.h>
#include <WiFi.h>

// 配置信息（你可以自己改）
#define WIFI_SSID     "cu_4217"
#define WIFI_PASS     "47561561"
#define NTP_SERVER    "cn.pool.ntp.org"
#define GMT_OFFSET_SEC  8 * 3600    // 北京时间 UTC+8
#define DAYLIGHT_OFFSET 0

// 函数声明
bool connectWiFi();               // 连接WiFi
void disconnectWiFi();            // 断开WiFi
bool syncNTPTime();               // 同步网络时间
void printLocalTime();            // 打印时间
bool isTimeSynced();              // 时间是否同步成功

#endif