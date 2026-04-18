
// #include <Arduino.h>
// #include "WiFiTime.h"

// void setup() {
//   Serial.begin(115200);
//   delay(1000);
//   Serial.println("System Start...");

//   // 1. 连接WiFi
//   connectWiFi();

//   // 2. 同步时间
//   syncNTPTime();

//   // 3. 不需要WiFi就可以关掉
//   disconnectWiFi();
// }

// void loop() {
//   printLocalTime();
//   delay(1000);
// }





#include "WiFiTime.h"

static bool g_timeSynced = false;

// 连接 WiFi
bool connectWiFi() {
  Serial.print("Connecting to WiFi: ");
  Serial.println(WIFI_SSID);

  WiFi.begin(WIFI_SSID, WIFI_PASS);

  int retry = 0;
  while (WiFi.status() != WL_CONNECTED && retry < 30) {
    delay(500);
    Serial.print(".");
    retry++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi Connected!");
    return true;
  } else {
    Serial.println("\nWiFi Failed!");
    return false;
  }
}

// 断开 WiFi
void disconnectWiFi() {
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  Serial.println("WiFi Disconnected");
}

// 同步 NTP 时间
bool syncNTPTime() {
  configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET, NTP_SERVER);

  Serial.println("Waiting for NTP sync...");
  for (int i = 0; i < 20; i++) {
    struct tm timeinfo;
    if (getLocalTime(&timeinfo)) {
      g_timeSynced = true;
      Serial.println("Time Sync Success!");
      return true;
    }
    delay(500);
  }

  Serial.println("Time Sync Failed!");
  return false;
}

// 打印本地时间
void printLocalTime() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo)) {
    Serial.println("Time Invalid");
    return;
  }
  Serial.println(&timeinfo, "%F %T %A");
}

// 获取同步状态
bool isTimeSynced() {
  return g_timeSynced;
}