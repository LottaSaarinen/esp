#pragma once
#include <Arduino.h>

extern int currentBPM;
void setHrDeviceId(const String &deviceId);
bool initBLE();
void scanBLE();
