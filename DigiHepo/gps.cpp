#include "gps.h"
#include "lte.h"
#include "config.h"
#include "log.h"

struct GnssQuality {
  bool parsed = false;
  bool fixOk = false;
  bool hasHdop = false;
  double hdop = 99.9;
  int satsUsed = 0;
};

struct CachedFix {
  bool valid = false;
  double lat = 0.0;
  double lon = 0.0;
  unsigned long timestamp = 0;
};

static double degMinToDec(double v) {
  const int deg = static_cast<int>(v / 100.0);
  const double minutes = v - (deg * 100.0);
  return deg + (minutes / 60.0);
}

static String runGpsCommand(const char *cmd, uint32_t timeoutMs) {
  while (SerialAT.available()) {
    SerialAT.read();
  }

  SerialAT.println(cmd);

  const uint32_t start = millis();
  String response;
  while (millis() - start < timeoutMs) {
    while (SerialAT.available()) {
      response += static_cast<char>(SerialAT.read());
    }

    if (response.indexOf("OK") >= 0 || response.indexOf("ERROR") >= 0) {
      break;
    }
    delay(10);
  }

  return response;
}

static bool parseCGPSINFO(const String &response, double &lat, double &lon) {
  const int pos = response.indexOf("+CGPSINFO:");
  if (pos < 0) return false;

  const int p = response.indexOf(':', pos);
  if (p < 0) return false;

  String line = response.substring(p + 1);
  line.trim();

  // +CGPSINFO: lat,NS,lon,EW,...
  const int c1 = line.indexOf(',');
  const int c2 = (c1 >= 0) ? line.indexOf(',', c1 + 1) : -1;
  const int c3 = (c2 >= 0) ? line.indexOf(',', c2 + 1) : -1;
  const int c4 = (c3 >= 0) ? line.indexOf(',', c3 + 1) : -1;
  if (c1 < 0 || c2 < 0 || c3 < 0 || c4 < 0) return false;

  const String latRaw = line.substring(0, c1);
  const String ns = line.substring(c1 + 1, c2);
  const String lonRaw = line.substring(c2 + 1, c3);
  const String ew = line.substring(c3 + 1, c4);

  if (latRaw.length() == 0 || lonRaw.length() == 0 || ns.length() == 0 || ew.length() == 0) {
    return false;
  }

  double latD = degMinToDec(latRaw.toDouble());
  double lonD = degMinToDec(lonRaw.toDouble());

  if (ns == "S") latD = -latD;
  if (ew == "W") lonD = -lonD;

  if (latD == 0.0 || lonD == 0.0) {
    return false;
  }

  lat = latD;
  lon = lonD;
  return true;
}

static bool splitCsv(const String &input, String *parts, size_t maxParts, size_t &partCount) {
  partCount = 0;
  int start = 0;

  while (start <= input.length() && partCount < maxParts) {
    const int comma = input.indexOf(',', start);
    if (comma < 0) {
      parts[partCount] = input.substring(start);
      parts[partCount].trim();
      partCount++;
      return true;
    }

    parts[partCount] = input.substring(start, comma);
    parts[partCount].trim();
    partCount++;
    start = comma + 1;
  }

  return start > input.length();
}

static bool parseCGNSSINFO(const String &response, GnssQuality &quality) {
  const int pos = response.indexOf("+CGNSSINFO:");
  if (pos < 0) return false;

  const int p = response.indexOf(':', pos);
  if (p < 0) return false;

  String line = response.substring(p + 1);

  const int lineEnd = line.indexOf('\n');
  if (lineEnd >= 0) {
    line = line.substring(0, lineEnd);
  }
  line.trim();
  if (line.length() == 0) return false;

  String fields[24];
  size_t fieldCount = 0;
  if (!splitCsv(line, fields, 24, fieldCount) || fieldCount < 18) {
    return false;
  }

  quality.parsed = true;
  quality.fixOk = fields[1] == "1";

  if (fields[12].length() > 0) {
    quality.hdop = fields[12].toDouble();
    quality.hasHdop = quality.hdop > 0.0;
  }

  if (fields[17].length() > 0) {
    quality.satsUsed = fields[17].toInt();
  }

  return true;
}

static bool parseCGNSINF(const String &response, GnssQuality &quality, double *lat = nullptr, double *lon = nullptr) {
  const int pos = response.indexOf("+CGNSINF:");
  if (pos < 0) return false;

  const int p = response.indexOf(':', pos);
  if (p < 0) return false;

  String line = response.substring(p + 1);
  const int lineEnd = line.indexOf('\n');
  if (lineEnd >= 0) {
    line = line.substring(0, lineEnd);
  }
  line.trim();
  if (line.length() == 0) return false;

  String fields[24];
  size_t fieldCount = 0;
  if (!splitCsv(line, fields, 24, fieldCount) || fieldCount < 16) {
    return false;
  }

  quality.parsed = true;
  quality.fixOk = fields[1] == "1";

  if (lat != nullptr && lon != nullptr && fieldCount > 4 &&
      fields[3].length() > 0 && fields[4].length() > 0) {
    const double parsedLat = fields[3].toDouble();
    const double parsedLon = fields[4].toDouble();
    if (parsedLat != 0.0 && parsedLon != 0.0) {
      *lat = parsedLat;
      *lon = parsedLon;
    }
  }

  if (fieldCount > 10 && fields[10].length() > 0) {
    quality.hdop = fields[10].toDouble();
    quality.hasHdop = quality.hdop > 0.0;
  }

  int satsUsed = 0;
  if (fieldCount > 15 && fields[15].length() > 0) {
    satsUsed += fields[15].toInt();
  }
  if (fieldCount > 16 && fields[16].length() > 0) {
    satsUsed += fields[16].toInt();
  }
  quality.satsUsed = satsUsed;

  return true;
}

static bool isQualityAcceptable(const GnssQuality &quality) {
  if (!quality.parsed || !quality.fixOk) {
    return false;
  }

  if (quality.satsUsed < GPS_MIN_SATS_USED) {
    return false;
  }

  if (!quality.hasHdop || quality.hdop > GPS_MAX_HDOP) {
    return false;
  }

  return true;
}

static bool isWeakQualityAcceptable(const GnssQuality &quality) {
  if (!quality.parsed || !quality.fixOk) {
    return false;
  }

  if (quality.satsUsed < 1) {
    return false;
  }

  if (quality.hasHdop && quality.hdop > 15.0) {
    return false;
  }

  return true;
}

bool readGPS(double &lat, double &lon) {
  static unsigned long lastGpsDiag = 0;
  static unsigned long lastGpsRecovery = 0;
  static CachedFix lastGoodFix;

  const String response = runGpsCommand("AT+CGPSINFO", 2500);
  double gpsInfoLat = 0.0;
  double gpsInfoLon = 0.0;
  const bool cgpsInfoCoordsOk = parseCGPSINFO(response, gpsInfoLat, gpsInfoLon);
  String gnssInfo = runGpsCommand("AT+CGNSSINFO", 2500);

  GnssQuality quality;
  bool qualityParsed = parseCGNSSINFO(gnssInfo, quality);
  bool cgnsinfCoordsOk = false;
  double cgnsinfLat = 0.0;
  double cgnsinfLon = 0.0;
  if (!qualityParsed) {
    gnssInfo = runGpsCommand("AT+CGNSINF", 2500);
    qualityParsed = parseCGNSINF(gnssInfo, quality, &cgnsinfLat, &cgnsinfLon);
    cgnsinfCoordsOk = (cgnsinfLat != 0.0 && cgnsinfLon != 0.0);
  } else {
    const String cgnsinfRaw = runGpsCommand("AT+CGNSINF", 2500);
    cgnsinfCoordsOk = parseCGNSINF(cgnsinfRaw, quality, &cgnsinfLat, &cgnsinfLon);
    if (cgnsinfCoordsOk) {
      gnssInfo = cgnsinfRaw;
    }
  }

  const bool coordsOk = cgnsinfCoordsOk || cgpsInfoCoordsOk;
  if (cgnsinfCoordsOk) {
    lat = cgnsinfLat;
    lon = cgnsinfLon;
  } else if (cgpsInfoCoordsOk) {
    lat = gpsInfoLat;
    lon = gpsInfoLon;
  }

  const bool qualityOk = qualityParsed && isQualityAcceptable(quality);
  const bool weakQualityOk = qualityParsed && isWeakQualityAcceptable(quality);

  if (coordsOk && qualityOk) {
    lastGoodFix.valid = true;
    lastGoodFix.lat = lat;
    lastGoodFix.lon = lon;
    lastGoodFix.timestamp = millis();
    return true;
  }

  if (coordsOk && weakQualityOk) {
    lastGoodFix.valid = true;
    lastGoodFix.lat = lat;
    lastGoodFix.lon = lon;
    lastGoodFix.timestamp = millis();
    if (millis() - lastGpsDiag > 10000UL) {
      lastGpsDiag = millis();
      LOGI("GPS weak fix accepted: satsUsed=" + String(quality.satsUsed) +
           (quality.hasHdop ? " hdop=" + String(quality.hdop, 1) : " hdop=?"));
    }
    return true;
  }

#if GPS_ALLOW_LEGACY_FIX_FALLBACK
  if (coordsOk) {
    lastGoodFix.valid = true;
    lastGoodFix.lat = lat;
    lastGoodFix.lon = lon;
    lastGoodFix.timestamp = millis();
    if (millis() - lastGpsDiag > 10000UL) {
      lastGpsDiag = millis();
      LOGI("GPS fallback: accepted CGPSINFO without GNSS quality confirmation");
    }
    return true;
  }
#endif

  if (lastGoodFix.valid && millis() - lastGoodFix.timestamp <= GPS_STALE_FIX_MS) {
    lat = lastGoodFix.lat;
    lon = lastGoodFix.lon;
    if (millis() - lastGpsDiag > 10000UL) {
      lastGpsDiag = millis();
      LOGI("GPS stale fix reused temporarily");
    }
    return true;
  }

  if (millis() - lastGpsDiag > 10000UL) {
    lastGpsDiag = millis();
    String diag = "GPS rejected: coordsOk=" + String(coordsOk ? "1" : "0") +
                  " fixOk=" + String(quality.fixOk ? "1" : "0") +
                  " satsUsed=" + String(quality.satsUsed);
    if (quality.hasHdop) {
      diag += " hdop=" + String(quality.hdop, 1);
    } else {
      diag += " hdop=?";
    }
    diag += " | AT+CGPSINFO => " + response + " | AT+CGNSSINFO => " + gnssInfo;
    LOGI(diag);
  }

  if (!coordsOk && millis() - lastGpsRecovery > 60000UL) {
    lastGpsRecovery = millis();
    LOGI("GPS recovery: status => " + runGpsCommand("AT+CGPSSTATUS?", 3000));
    LOGI("GPS recovery: enable => " + runGpsCommand("AT+CGPS=1", 5000));
    LOGI("GPS recovery: info => " + runGpsCommand("AT+CGPSINFO", 3000));
  }

  return false;
}
