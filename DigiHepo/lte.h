#pragma once
#include <Arduino.h>

extern HardwareSerial SerialAT;

bool initLTE();
void lteOff();
void setWiFiCredentials(const String &ssid, const String &password);
bool hasConfiguredWiFi();
bool isWiFiReady();
String getConfiguredWiFiSsid();
bool sendHTTP(const String &payload, const String &serverURL, String *responseBody = nullptr);
int getLastPostHttpCode();
bool getNetworkEpochMs(uint64_t &epochMs);
String getConfig(const String &deviceId, const String &ownerUid = "", const String &espDeviceId = "");
int getLastConfigHttpCode();
String getLastConfigErrorBody();
