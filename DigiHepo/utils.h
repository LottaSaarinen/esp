#pragma once
#include <Arduino.h>

double distanceMeters(double lat1, double lon1, double lat2, double lon2);
String jsonGetString(const String &json, const String &key);
String redactSensitiveJson(String json);
