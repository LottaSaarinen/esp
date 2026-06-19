#include "utils.h"
#include <ctype.h>
#include <math.h>

double distanceMeters(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371000.0;
  const double dLat = (lat2 - lat1) * M_PI / 180.0;
  const double dLon = (lon2 - lon1) * M_PI / 180.0;
  const double a = sin(dLat / 2) * sin(dLat / 2) +
                   cos(lat1 * M_PI / 180.0) * cos(lat2 * M_PI / 180.0) *
                   sin(dLon / 2) * sin(dLon / 2);
  const double c = 2 * atan2(sqrt(a), sqrt(1 - a));
  return R * c;
}

String jsonGetString(const String &json, const String &key) {
  const String token = "\"" + key + "\"";
  const int keyPos = json.indexOf(token);
  if (keyPos < 0) return "";

  int colon = json.indexOf(':', keyPos + token.length());
  if (colon < 0) return "";

  while (colon + 1 < json.length() && isspace(json[colon + 1])) {
    colon++;
  }

  if (colon + 1 >= json.length()) return "";

  if (json[colon + 1] == '"') {
    const int valueStart = colon + 2;
    const int valueEnd = json.indexOf('"', valueStart);
    if (valueEnd < 0) return "";
    return json.substring(valueStart, valueEnd);
  }

  int valueEnd = colon + 1;
  while (valueEnd < json.length() && json[valueEnd] != ',' && json[valueEnd] != '}' && !isspace(json[valueEnd])) {
    valueEnd++;
  }
  return json.substring(colon + 1, valueEnd);
}

static void redactJsonStringField(String &json, const String &key) {
  const String token = "\"" + key + "\"";
  int keyPos = json.indexOf(token);

  while (keyPos >= 0) {
    const int colon = json.indexOf(':', keyPos + token.length());
    if (colon < 0) {
      return;
    }

    int valueStart = colon + 1;
    while (valueStart < json.length() && isspace(json[valueStart])) {
      valueStart++;
    }

    if (valueStart >= json.length() || json[valueStart] != '"') {
      keyPos = json.indexOf(token, valueStart);
      continue;
    }

    const int contentStart = valueStart + 1;
    const int valueEnd = json.indexOf('"', contentStart);
    if (valueEnd < 0) {
      return;
    }

    json = json.substring(0, contentStart) + "***" + json.substring(valueEnd);
    keyPos = json.indexOf(token, contentStart + 3);
  }
}

String redactSensitiveJson(String json) {
  redactJsonStringField(json, "wifiPassword");
  redactJsonStringField(json, "WIFI_PASSWORD");
  redactJsonStringField(json, "wifi_password");
  redactJsonStringField(json, "wifiPass");
  return json;
}
