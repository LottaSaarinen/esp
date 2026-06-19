#include <Arduino.h>
#include <Preferences.h>
#include "config.h"
#include "log.h"
#if USE_SD_MMC
#include <SD_MMC.h>
#endif

#include "ble_hr.h"
#include "gps.h"
#include "lte.h"
#include "utils.h"

String deviceId;
String serverURL = SERVER_URL;
String activeHrId = "";
String ownerUid = "";

double lastLat = 0.0;
double lastLon = 0.0;
int lastBPM = 0;
unsigned long lastSent = 0;
unsigned long lastHrSent = 0;
unsigned long lastDiagPrint = 0;
unsigned long lastSendPendingDiag = 0;
unsigned long lastNoSendDiag = 0;

static unsigned long sendCounter = 0;
static unsigned long sendCounterWindowStart = 0;
unsigned long lastConfigRefresh = 0;
unsigned long lastConfigAttempt = 0;
unsigned long lastSendFailure = 0;
unsigned long lastGpsBatchSent = 0;
unsigned long lastTimeSyncAttempt = 0;
unsigned long lastSendDue = 0;
unsigned long lastSendAttempt = 0;
unsigned long lastSendSuccess = 0;

Preferences prefs;
bool lteReady = false;
unsigned long lastLteRetry = 0;

static uint8_t consecutiveSendFailures = 0;
static constexpr uint8_t MAX_CONSECUTIVE_SEND_FAILURES = 3;
static bool timeSynced = false;
static uint64_t epochBaseMs = 0;
static unsigned long epochBaseMillis = 0;
static constexpr uint64_t MIN_VALID_EPOCH_MS = 1700000000000ULL;  // 2023-11-14T22:13:20Z
static constexpr uint64_t MAX_VALID_EPOCH_MS = 2208988800000ULL;  // 2040-01-01T00:00:00Z

// Kevyt GPS-jitterisuodatin
static bool gpsFilterInitialized = false;
static double filteredLat = 0.0;
static double filteredLon = 0.0;
static unsigned long filteredGpsAt = 0;
static constexpr double GPS_JITTER_FILTER_METERS = 4.0;
static double pendingLat = 0.0;
static double pendingLon = 0.0;
static uint8_t pendingFixCount = 0;
static constexpr double GPS_MOVE_CONFIRM_METERS = 45.0;
static constexpr uint8_t GPS_MOVE_CONFIRM_COUNT = 3;

struct GpsTrackPoint {
  double lat;
  double lon;
  unsigned long recordedAt;
};

static GpsTrackPoint gpsTrackBuffer[GPS_BATCH_MAX_POINTS];
static size_t gpsTrackCount = 0;
static bool gpsTrackOverflow = false;
static bool lastKnownGpsValid = false;
static double lastKnownLat = 0.0;
static double lastKnownLon = 0.0;
static unsigned long lastKnownGpsAt = 0;

struct HrTrackPoint {
  int bpm;
  unsigned long recordedAt;
};

static HrTrackPoint hrTrackBuffer[HR_BATCH_MAX_POINTS];
static size_t hrTrackCount = 0;
static bool hrTrackOverflow = false;
static int lastBufferedBpm = 0;
static unsigned long lastHrBufferedAt = 0;

struct TelemetrySampleBucket {
  bool hasHr;
  bool hasGps;
  int bpm;
  double lat;
  double lon;
  unsigned long recordedAt;
  unsigned long minuteBucket;
};

// Yhdistetyn samples-taulukon työpuskuri pidetään globaalina, ettei iso taulukko kaada loop-taskin stackia.
static TelemetrySampleBucket telemetrySampleBuckets[TELEMETRY_BATCH_MAX_SAMPLES];

static bool hasBufferedGpsTrack() {
  return gpsTrackCount > 0;
}

static bool hasBufferedHrTrack() {
  return hrTrackCount > 0;
}

static void clearGpsTrackBuffer() {
  // Tyhjennetään GPS-batch vasta onnistuneen lähetyksen jälkeen.
  gpsTrackCount = 0;
  gpsTrackOverflow = false;
}

static void clearHrTrackBuffer() {
  // Tyhjennetään HR-batch vasta onnistuneen lähetyksen jälkeen.
  // Samalla muistetaan nykyinen BPM, jotta seuraava sample otetaan vasta aidosta muutoksesta.
  hrTrackCount = 0;
  hrTrackOverflow = false;
  lastBufferedBpm = currentBPM;
}

static bool getLatestBufferedGps(double &lat, double &lon) {
  if (gpsTrackCount == 0) {
    return false;
  }

  lat = gpsTrackBuffer[gpsTrackCount - 1].lat;
  lon = gpsTrackBuffer[gpsTrackCount - 1].lon;
  return true;
}

static void appendGpsTrackPoint(double lat, double lon) {
  // Tallennetaan GPS-piste vain, jos se on hyväksytty suodattimien läpi ja liikkunut riittävästi.
  lastKnownGpsValid = true;
  lastKnownLat = lat;
  lastKnownLon = lon;
  lastKnownGpsAt = millis();
  const unsigned long now = millis();
  if (gpsTrackCount == 0 && lastSent > 0 &&
      distanceMeters(lat, lon, lastLat, lastLon) < GPS_TRACK_POINT_MIN_METERS) {
    // Ei lisätä uutta GPS-samplea, jos edellisen onnistuneen lähetyksen sijaintiin on alle raja.
    return;
  }

  if (gpsTrackCount > 0) {
    GpsTrackPoint &lastPoint = gpsTrackBuffer[gpsTrackCount - 1];
    if (distanceMeters(lat, lon, lastPoint.lat, lastPoint.lon) < GPS_TRACK_POINT_MIN_METERS) {
      // Ei täytetä payloadia paikallaan värisevillä GPS-pisteillä.
      return;
    }
    if (now - lastPoint.recordedAt < TELEMETRY_SAMPLE_INTERVAL_MS) {
      lastPoint.lat = lat;
      lastPoint.lon = lon;
      return;
    }
  }

  if (gpsTrackCount < GPS_BATCH_MAX_POINTS) {
    gpsTrackBuffer[gpsTrackCount].lat = lat;
    gpsTrackBuffer[gpsTrackCount].lon = lon;
    gpsTrackBuffer[gpsTrackCount].recordedAt = now;
    gpsTrackCount++;
    return;
  }

  gpsTrackOverflow = true;
  gpsTrackBuffer[gpsTrackCount - 1].lat = lat;
  gpsTrackBuffer[gpsTrackCount - 1].lon = lon;
  gpsTrackBuffer[gpsTrackCount - 1].recordedAt = now;
}

static void appendHrTrackPoint(int bpm) {
  // Tallennetaan syke vain, kun arvo on kelvollinen ja muuttunut asetetun kynnyksen verran.
  if (bpm <= 0) {
    return;
  }

  const unsigned long now = millis();
  if (lastBufferedBpm > 0 && abs(bpm - lastBufferedBpm) < HR_SAMPLE_CHANGE_THRESHOLD) {
    // Pieni muutos jätetään pois, jotta batch ei täyty lähes samoista sykkeistä.
    return;
  }

  if (hrTrackCount > 0 && now - lastHrBufferedAt < HR_SAMPLE_MIN_INTERVAL_MS) {
    hrTrackBuffer[hrTrackCount - 1].bpm = bpm;
    lastBufferedBpm = bpm;
    return;
  }

  lastBufferedBpm = bpm;
  lastHrBufferedAt = now;

  if (hrTrackCount < HR_BATCH_MAX_POINTS) {
    hrTrackBuffer[hrTrackCount].bpm = bpm;
    hrTrackBuffer[hrTrackCount].recordedAt = now;
    hrTrackCount++;
    return;
  }

  hrTrackOverflow = true;
  hrTrackBuffer[hrTrackCount - 1].bpm = bpm;
  hrTrackBuffer[hrTrackCount - 1].recordedAt = now;
}

static String uint64ToString(uint64_t value) {
  char buffer[24];
  snprintf(buffer, sizeof(buffer), "%llu", static_cast<unsigned long long>(value));
  return String(buffer);
}

static bool isValidEpochMs(uint64_t value) {
  return value >= MIN_VALID_EPOCH_MS && value <= MAX_VALID_EPOCH_MS;
}

static bool syncNetworkTime(const String &reason) {
  uint64_t nowEpochMs = 0;
  if (!getNetworkEpochMs(nowEpochMs)) {
    LOGI("Network time sync failed: " + reason);
    return false;
  }

  if (!isValidEpochMs(nowEpochMs)) {
    LOGI("Network time rejected: " + reason + " epochMs=" + uint64ToString(nowEpochMs));
    timeSynced = false;
    return false;
  }

  epochBaseMs = nowEpochMs;
  epochBaseMillis = millis();
  timeSynced = true;
  LOGI("Network time synced: " + reason + " epochMs=" + uint64ToString(epochBaseMs));
  return true;
}

static uint64_t sampleEpochMs(unsigned long recordedAt) {
  if (!isValidEpochMs(epochBaseMs)) {
    return 0;
  }

  const int32_t deltaMs = static_cast<int32_t>(recordedAt - epochBaseMillis);
  if (deltaMs >= 0) {
    return epochBaseMs + static_cast<uint64_t>(deltaMs);
  }
  return epochBaseMs - static_cast<uint64_t>(-deltaMs);
}

static bool hasValidTelemetryClock() {
  return timeSynced && isValidEpochMs(epochBaseMs);
}

static bool ensureTelemetryClock(const String &reason) {
  if (hasValidTelemetryClock()) {
    return true;
  }

  const unsigned long now = millis();
  if (lastTimeSyncAttempt > 0 && now - lastTimeSyncAttempt < TIME_SYNC_RETRY_INTERVAL_MS) {
    return false;
  }

  lastTimeSyncAttempt = now;
  timeSynced = false;
  return syncNetworkTime(reason);
}

static uint64_t currentEpochMs() {
  return sampleEpochMs(millis());
}

static String ageSeconds(unsigned long timestampMs) {
  if (timestampMs == 0) {
    return "never";
  }
  return String((millis() - timestampMs) / 1000UL) + "s";
}

static unsigned long remainingMsSince(unsigned long sinceMs, unsigned long intervalMs) {
  const unsigned long elapsed = sinceMs == 0 ? millis() : millis() - sinceMs;
  if (elapsed >= intervalMs) {
    return 0;
  }
  return intervalMs - elapsed;
}

static bool appendOptionalTimestamp(String &json, unsigned long recordedAt) {
  const uint64_t timestamp = sampleEpochMs(recordedAt);
  if (!isValidEpochMs(timestamp)) {
    return false;
  }

  json += "\"timestamp\":" + uint64ToString(timestamp);
  return true;
}

static TelemetrySampleBucket *upsertTelemetryBucket(TelemetrySampleBucket *buckets,
                                                    size_t &bucketCount,
                                                    unsigned long recordedAt) {
  // Sama 30 sekunnin aikaviipale voi sisältää sekä GPS:n että sykkeen.
  // Tällä yhdistetään ne yhdeksi samples-alkioksi, jolloin appi saa saman ajan mittaukset yhdessä.
  const unsigned long minuteBucket = recordedAt / TELEMETRY_SAMPLE_INTERVAL_MS;

  for (size_t i = 0; i < bucketCount; i++) {
    if (buckets[i].minuteBucket == minuteBucket) {
      return &buckets[i];
    }
  }

  if (bucketCount >= TELEMETRY_BATCH_MAX_SAMPLES) {
    for (size_t i = 1; i < bucketCount; i++) {
      buckets[i - 1] = buckets[i];
    }
    bucketCount--;
  }

  TelemetrySampleBucket &bucket = buckets[bucketCount++];
  bucket.hasHr = false;
  bucket.hasGps = false;
  bucket.bpm = 0;
  bucket.lat = 0.0;
  bucket.lon = 0.0;
  bucket.recordedAt = recordedAt;
  bucket.minuteBucket = minuteBucket;
  return &bucket;
}

static String buildTelemetrySamplesJson() {
  // Rakentaa yhdistetyn samples-taulukon: [{timestamp, hr, bpm, latitude, longitude}, ...].
  // GPS- ja HR-puskurit käydään aikajärjestyksessä ja samaan sample-hetkeen osuvat tiedot yhdistetään.
  TelemetrySampleBucket *buckets = telemetrySampleBuckets;
  size_t bucketCount = 0;
  size_t gpsIndex = 0;
  size_t hrIndex = 0;

  while (gpsIndex < gpsTrackCount || hrIndex < hrTrackCount) {
    const bool useGps = gpsIndex < gpsTrackCount &&
                        (hrIndex >= hrTrackCount ||
                         gpsTrackBuffer[gpsIndex].recordedAt <= hrTrackBuffer[hrIndex].recordedAt);

    if (useGps) {
      TelemetrySampleBucket *bucket = upsertTelemetryBucket(buckets, bucketCount, gpsTrackBuffer[gpsIndex].recordedAt);
      bucket->hasGps = true;
      bucket->lat = gpsTrackBuffer[gpsIndex].lat;
      bucket->lon = gpsTrackBuffer[gpsIndex].lon;
      if (gpsTrackBuffer[gpsIndex].recordedAt < bucket->recordedAt) {
        bucket->recordedAt = gpsTrackBuffer[gpsIndex].recordedAt;
      }
      gpsIndex++;
    } else {
      TelemetrySampleBucket *bucket = upsertTelemetryBucket(buckets, bucketCount, hrTrackBuffer[hrIndex].recordedAt);
      bucket->hasHr = true;
      bucket->bpm = hrTrackBuffer[hrIndex].bpm;
      if (hrTrackBuffer[hrIndex].recordedAt < bucket->recordedAt) {
        bucket->recordedAt = hrTrackBuffer[hrIndex].recordedAt;
      }
      hrIndex++;
    }
  }

  String json = "[";
  bool first = true;

  for (size_t i = 0; i < bucketCount; i++) {
    if (!first) {
      json += ",";
    }
    first = false;

    json += "{";
    bool hasField = appendOptionalTimestamp(json, buckets[i].recordedAt);
    if (buckets[i].hasHr) {
      if (hasField) {
        json += ",";
      }
      json += "\"hr\":" + String(buckets[i].bpm);
      json += ",\"bpm\":" + String(buckets[i].bpm);
      hasField = true;
    }
    if (buckets[i].hasGps) {
      if (hasField) {
        json += ",";
      }
      json += "\"latitude\":" + String(buckets[i].lat, 6);
      json += ",\"longitude\":" + String(buckets[i].lon, 6);
    }
    json += "}";
  }

  json += "]";
  return json;
}

static String normalizedConfigValue(String value) {
  value.trim();
  if (value.length() == 0) {
    return "";
  }

  String lowered = value;
  lowered.toLowerCase();
  if (lowered == "null" || lowered == "undefined") {
    return "";
  }

  return value;
}

static String firstConfigString(const String &json,
                                const String &key1,
                                const String &key2,
                                const String &key3 = "",
                                const String &key4 = "") {
  String value = normalizedConfigValue(jsonGetString(json, key1));
  if (value.length() > 0) {
    return value;
  }

  value = normalizedConfigValue(jsonGetString(json, key2));
  if (value.length() > 0) {
    return value;
  }

  if (key3.length() > 0) {
    value = normalizedConfigValue(jsonGetString(json, key3));
    if (value.length() > 0) {
      return value;
    }
  }

  if (key4.length() > 0) {
    value = normalizedConfigValue(jsonGetString(json, key4));
  }
  return value;
}

static String normalizeServerURL(String url) {
  (void)url;
  return SERVER_URL;
}

static bool isHrIdChar(char c) {
  return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9');
}

static bool isAdvertisedHrDeviceId(const String &value, const char *compactPrefix) {
  if (value.length() != 13 || !value.startsWith(String(compactPrefix) + "-")) {
    return false;
  }

  for (size_t i = 6; i < value.length(); i++) {
    if (!isHrIdChar(value.charAt(i))) {
      return false;
    }
  }
  return true;
}

static bool isValidHrDeviceId(const String &value) {
  if (value.length() == 8) {
    for (size_t i = 0; i < value.length(); i++) {
      if (!isHrIdChar(value.charAt(i))) {
        return false;
      }
    }
    return true;
  }

  // CL806/HW706/HW806 sensors are identified from BLE advertisements by serial.
  if (isAdvertisedHrDeviceId(value, "CL806") ||
      isAdvertisedHrDeviceId(value, "HW706") ||
      isAdvertisedHrDeviceId(value, "HW806")) {
    return true;
  }

  return false;
}

static String normalizeHrDeviceId(String value) {
  value = normalizedConfigValue(value);
  value.toUpperCase();
  // Accept common user-entered spellings such as CL-8061234567 and HW8061234567.
  if (value.startsWith("CL-806-") && value.length() == 14) {
    value = "CL806-" + value.substring(7);
  }
  if (value.startsWith("CL-806") && value.length() == 13) {
    value = "CL806-" + value.substring(6);
  }
  if (value.startsWith("CL806") && !value.startsWith("CL806-") && value.length() == 12) {
    value = "CL806-" + value.substring(5);
  }
  if (value.startsWith("HW-706-") && value.length() == 14) {
    value = "HW706-" + value.substring(7);
  }
  if (value.startsWith("HW-706") && value.length() == 13) {
    value = "HW706-" + value.substring(6);
  }
  if (value.startsWith("HW706") && !value.startsWith("HW706-") && value.length() == 12) {
    value = "HW706-" + value.substring(5);
  }
  if (value.startsWith("HW-806-") && value.length() == 14) {
    value = "HW806-" + value.substring(7);
  }
  if (value.startsWith("HW-806") && value.length() == 13) {
    value = "HW806-" + value.substring(6);
  }
  if (value.startsWith("HW806") && !value.startsWith("HW806-") && value.length() == 12) {
    value = "HW806-" + value.substring(5);
  }
  return isValidHrDeviceId(value) ? value : "";
}

static bool looksLikeDeviceConfigId(const String &value) {
  return value.startsWith("deviceConfig_");
}

static bool configIdMatchesThisEsp(String configId) {
  configId = normalizedConfigValue(configId);
  return looksLikeDeviceConfigId(configId) &&
         deviceId.length() > 0 &&
         configId.endsWith("_" + deviceId);
}

static bool hasUsableConfigId(String configId) {
  configId = normalizedConfigValue(configId);
  return configIdMatchesThisEsp(configId);
}

static bool hasConfigIdentity(String ownerUidValue, String configIdValue) {
  return normalizedConfigValue(ownerUidValue).length() > 0 && hasUsableConfigId(configIdValue);
}

static bool hasRuntimeConfig() {
  const String configOwnerUid = normalizedConfigValue(ownerUid.length() > 0 ? ownerUid : prefs.getString("ownerUid", ""));
  const String configId = normalizedConfigValue(prefs.getString("configId", ""));
  const String hrId = normalizeHrDeviceId(activeHrId.length() > 0 ? activeHrId : prefs.getString("ESP_HR_DEVICE_ID", ""));
  return hasConfigIdentity(configOwnerUid, configId) &&
         hrId.length() > 0;
}

static void clearRuntimeConfig(const String &reason) {
  LOGI("Clearing runtime config: " + reason);
  activeHrId = "";
  currentBPM = 0;
  clearGpsTrackBuffer();
  clearHrTrackBuffer();
  prefs.remove("ESP_HR_DEVICE_ID");
  prefs.remove("configId");
  prefs.remove("sessionId");
  setHrDeviceId("");
}

static void initializeSD() {
#if USE_SD_MMC
  if (!SD_MMC.begin()) {
    LOGI("SD init failed");
    return;
  }
  LOGI("SD ready");
#else
  LOGI("SD disabled");
#endif
}

static void saveDataToSD(const String &data) {
#if USE_SD_MMC
  File file = SD_MMC.open("/data.txt", FILE_APPEND);
  if (!file) {
    LOGI("SD write open failed");
    return;
  }
  file.println(data);
  file.close();
#else
  (void)data;
#endif
}

static bool applyConfig(const String &json) {
  if (json.length() == 0) {
    LOGI("Empty config");
    return false;
  }

  String hrId = normalizeHrDeviceId(jsonGetString(json, "ESP_HR_DEVICE_ID"));
  if (hrId.length() == 0) {
    hrId = normalizeHrDeviceId(jsonGetString(json, "hrDeviceId"));
  }
  LOGI("Config HR raw ESP_HR_DEVICE_ID=" + jsonGetString(json, "ESP_HR_DEVICE_ID") +
       " hrDeviceId=" + jsonGetString(json, "hrDeviceId") +
       " normalized=" + hrId);

  const String sessionId = normalizedConfigValue(jsonGetString(json, "sessionId"));
  String configId = normalizedConfigValue(jsonGetString(json, "configId"));
  if (configId.length() == 0) {
    const String responseDeviceId = normalizedConfigValue(jsonGetString(json, "deviceId"));
    if (looksLikeDeviceConfigId(responseDeviceId)) {
      configId = responseDeviceId;
    }
  }
  const String responseEspDeviceId = normalizedConfigValue(jsonGetString(json, "espDeviceId"));
  const String configServerURL = normalizedConfigValue(jsonGetString(json, "serverURL"));
  const String configOwnerUid = normalizedConfigValue(jsonGetString(json, "ownerUid"));
  const String configWifiSsid = firstConfigString(json, "wifiSsid", "wifiSSID", "WIFI_SSID");
  const String configWifiPassword = firstConfigString(json, "wifiPassword", "wifi_password", "WIFI_PASSWORD", "wifiPass");

  if (responseEspDeviceId.length() == 0) {
    clearRuntimeConfig("config response missing espDeviceId");
    return false;
  }

  if (responseEspDeviceId != deviceId) {
    LOGI("Ignoring config for different espDeviceId: " + responseEspDeviceId);
    clearRuntimeConfig("config response espDeviceId mismatch");
    prefs.remove("ownerUid");
    return false;
  }

  if (!hasUsableConfigId(configId)) {
    clearRuntimeConfig("config response missing valid configId");
    return false;
  }

  if (configOwnerUid.length() == 0) {
    clearRuntimeConfig("config response missing ownerUid");
    return false;
  }

  if (hrId.length() == 0) {
    clearRuntimeConfig("config response missing valid ESP_HR_DEVICE_ID");
    return false;
  }

  prefs.putString("ESP_HR_DEVICE_ID", hrId);
  setHrDeviceId(hrId);
  activeHrId = hrId;
  LOGI("Active ESP_HR_DEVICE_ID: " + hrId);

  if (sessionId.length() > 0) {
    prefs.putString("sessionId", sessionId);
  } else {
    prefs.remove("sessionId");
  }
  prefs.putString("configId", configId);

  serverURL = normalizeServerURL(configServerURL);
  prefs.putString("serverURL", serverURL);

  ownerUid = configOwnerUid;
  prefs.putString("ownerUid", configOwnerUid);

  // WiFi is optional: LTE can still bootstrap config, then backend-provided WiFi
  // can take over future config refreshes and telemetry posts.
  if (configWifiSsid.length() > 0) {
    prefs.putString("wifiSsid", configWifiSsid);
    prefs.putString("wifiPassword", configWifiPassword);
    setWiFiCredentials(configWifiSsid, configWifiPassword);
    LOGI("Active WiFi SSID from config: " + configWifiSsid +
         " passwordSet=" + String(configWifiPassword.length() > 0 ? "1" : "0"));
  }

  LOGI("Active serverURL: " + serverURL);
  if (responseEspDeviceId.length() > 0) {
    LOGI("Active espDeviceId: " + responseEspDeviceId);
  }
  if (sessionId.length() > 0) {
    LOGI("Active sessionId: " + sessionId);
  }
  if (ownerUid.length() > 0) {
    LOGI("Active ownerUid: " + ownerUid);
  }
  LOGI("[parsed config]");
  LOGI("espDeviceId=" + deviceId);
  LOGI("ESP_HR_DEVICE_ID=" + activeHrId);
  LOGI("sessionId=" + prefs.getString("sessionId", ""));
  LOGI("configId=" + prefs.getString("configId", ""));
  LOGI("ownerUid=" + ownerUid);
  LOGI("serverURL=" + serverURL);
  return true;
}

static bool refreshConfig(const String &reason) {
  if (!lteReady) {
    LOGI("Skip config refresh, LTE not ready");
    return false;
  }

  lastConfigAttempt = millis();
  LOGI("Config refresh reason: " + reason);

  String configOwnerUid = normalizedConfigValue(ownerUid);
  if (configOwnerUid.length() == 0) {
    configOwnerUid = normalizedConfigValue(prefs.getString("ownerUid", ""));
    if (configOwnerUid.length() > 0) {
      ownerUid = configOwnerUid;
    }
  }
  LOGI("[getDeviceConfig request]");
  LOGI("requestSource=espDeviceId");
  LOGI("espDeviceId=" + deviceId);
  LOGI("deviceId=" + deviceId);
  LOGI("ownerUid=" + configOwnerUid);

  String configJson = getConfig(deviceId, configOwnerUid, deviceId);

  if (configJson.length() == 0) {
    const String errorBody = getLastConfigErrorBody();
    if (getLastConfigHttpCode() == 400 &&
        (errorBody == "Missing ESP_HR_DEVICE_ID in config" ||
         errorBody == "Missing espDeviceId in config")) {
      clearRuntimeConfig(errorBody);
    }
    LOGI("Config refresh failed");
    return false;
  }

  LOGI("Config response:");
  LOGI(redactSensitiveJson(configJson));
  if (!applyConfig(configJson)) {
    LOGI("Config response rejected");
    return false;
  }
  lastConfigRefresh = millis();
  return true;
}

static bool isSendBackoffActive() {
  if (lastSendFailure == 0) {
    return false;
  }
  return (millis() - lastSendFailure) < SEND_FAILURE_BACKOFF_MS;
}

static unsigned long sendBackoffRemainingMs() {
  if (lastSendFailure == 0) {
    return 0;
  }

  const unsigned long elapsed = millis() - lastSendFailure;
  if (elapsed >= SEND_FAILURE_BACKOFF_MS) {
    return 0;
  }
  return SEND_FAILURE_BACKOFF_MS - elapsed;
}

static void forceLteReconnect(const String &reason) {
  LOGI("Forcing LTE reconnect: " + reason);
  lteOff();
  lteReady = false;
  lastLteRetry = millis();
}

static bool sendData(double lat, double lon, bool gpsOk) {
  String hrId = normalizeHrDeviceId(activeHrId);
  if (hrId.length() == 0) {
    hrId = normalizeHrDeviceId(prefs.getString("ESP_HR_DEVICE_ID", ""));
    if (hrId.length() > 0) {
      activeHrId = hrId;
    }
  }

  String sessionId = normalizedConfigValue(prefs.getString("sessionId", ""));
  String configId = normalizedConfigValue(prefs.getString("configId", "default"));
  String payloadOwnerUid = normalizedConfigValue(ownerUid);
  if (payloadOwnerUid.length() == 0) {
    payloadOwnerUid = normalizedConfigValue(prefs.getString("ownerUid", ""));
    if (payloadOwnerUid.length() > 0) {
      ownerUid = payloadOwnerUid;
    }
  }

  const bool hasHr = (currentBPM > 0 && hrId.length() > 0);
  const bool hasGpsTrack = hasBufferedGpsTrack();
  const bool hasGps = gpsOk || hasGpsTrack;
  const bool hasHrTrack = hasBufferedHrTrack();
  const bool hasSamples = hasHrTrack || hasGpsTrack;

  if (!gpsOk && hasGpsTrack) {
    getLatestBufferedGps(lat, lon);
  }

  LOGI("sendData flags: hasHr=" + String(hasHr ? "1" : "0") +
       " hasGps=" + String(hasGps ? "1" : "0") +
       " hrSamples=" + String(hrTrackCount) +
       " gpsSamples=" + String(gpsTrackCount) +
       " bpm=" + String(currentBPM) +
       " hrIdLen=" + String(hrId.length()));

  if (!hasHr && !hasGps && !hasSamples) {
    return false;
  }

  if (!hasValidTelemetryClock()) {
    ensureTelemetryClock("pre-send");
  }
  const uint64_t packetTimestamp = currentEpochMs();

  if (!hasConfigIdentity(payloadOwnerUid, configId) || hrId.length() == 0) {
    LOGI("Missing ownerUid/configId, refreshing config before send");
    refreshConfig("pre-send-missing-config");

    configId = normalizedConfigValue(prefs.getString("configId", "default"));
    sessionId = normalizedConfigValue(prefs.getString("sessionId", ""));
    hrId = normalizeHrDeviceId(activeHrId);
    if (hrId.length() == 0) {
      hrId = normalizeHrDeviceId(prefs.getString("ESP_HR_DEVICE_ID", ""));
    }
    if (hrId.length() > 0) {
      activeHrId = hrId;
    }
    payloadOwnerUid = normalizedConfigValue(ownerUid);
    if (payloadOwnerUid.length() == 0) {
      payloadOwnerUid = normalizedConfigValue(prefs.getString("ownerUid", ""));
      if (payloadOwnerUid.length() > 0) {
        ownerUid = payloadOwnerUid;
      }
    }

    if (!hasConfigIdentity(payloadOwnerUid, configId) || hrId.length() == 0) {
      LOGI("Missing ownerUid/configId/ESP_HR_DEVICE_ID, skipping send");
      return false;
    }
  }

  LOGI("[runtime sensor id]");
  LOGI("espDeviceId=" + deviceId);
  LOGI("ingest configId=" + configId);
  LOGI("Using ESP_HR_DEVICE_ID=" + hrId);

  String payload = "{";
  payload += "\"userId\":\"" + payloadOwnerUid + "\"";
  payload += ",\"deviceId\":\"" + configId + "\"";
  payload += ",\"configId\":\"" + configId + "\"";
  if (isValidEpochMs(packetTimestamp)) {
    payload += ",\"timestamp\":" + uint64ToString(packetTimestamp);
  }
  if (sessionId.length() > 0) {
    payload += ",\"sessionId\":\"" + sessionId + "\"";
  }
  payload += ",\"ownerUid\":\"" + payloadOwnerUid + "\"";
  if (hasHr) {
    payload += ",\"hr\":" + String(currentBPM);
    payload += ",\"bpm\":" + String(currentBPM);
  }
  if (gpsOk || hasGpsTrack) {
    // latitude/longitude kertoo viimeisimmän hyväksytyn sijainnin.
    payload += ",\"latitude\":" + String(lat, 6);
    payload += ",\"longitude\":" + String(lon, 6);
  }
  const String samplesJson = buildTelemetrySamplesJson();

  // samples yhdistää GPS:n ja sykkeen aikajärjestykseen samaan listaan.
  payload += ",\"samples\":" + samplesJson;

  payload += "}";

  LOGI("Sending payload: " + payload);

  String response;
  if (sendHTTP(payload, serverURL, &response)) {
    LOGI("POST ok");
    if (response.length() > 0) {
      LOGI(response);
    }

    const String okValue = jsonGetString(response, "ok");
    const String newSessionId = jsonGetString(response, "sessionId");
    if (okValue == "true" && newSessionId.length() > 0) {
      prefs.putString("sessionId", newSessionId);
      LOGI("POST sessionId accepted: " + newSessionId);
    }

    saveDataToSD(payload);
    lastSendFailure = 0;
    consecutiveSendFailures = 0;
    sendCounter++;
    return true;
  }

  LOGI("POST failed");
  const int postHttpCode = getLastPostHttpCode();
  if (response.length() > 0) {
    LOGI("POST error body: " + response);
  }

  if (millis() - lastConfigAttempt >= CONFIG_REFRESH_AFTER_SEND_FAIL) {
    refreshConfig("post-failure");
  } else {
    LOGI("Config refresh skipped after post failure: retry interval active");
  }

  lastSendFailure = millis();

  if (postHttpCode > 0) {
    consecutiveSendFailures = 0;
    LOGI("Backend responded HTTP " + String(postHttpCode) + ", keeping LTE connected");
  } else {
    if (consecutiveSendFailures < 255) {
      consecutiveSendFailures++;
    }

    LOGI("Consecutive transport failures: " + String(consecutiveSendFailures));

    if (consecutiveSendFailures >= MAX_CONSECUTIVE_SEND_FAILURES) {
      consecutiveSendFailures = 0;
      forceLteReconnect("max consecutive transport failures reached");
    }
  }

  return false;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  prefs.begin("polartracker", false);
  initializeSD();

  const uint64_t chip64 = ESP.getEfuseMac();
  const uint32_t chipHi = static_cast<uint32_t>((chip64 >> 24) & 0xFFFFFFULL);
  const uint32_t chipLo = static_cast<uint32_t>(chip64 & 0xFFFFFFULL);
  char chipId[13];
  snprintf(chipId, sizeof(chipId), "%06lX%06lX",
           static_cast<unsigned long>(chipHi),
           static_cast<unsigned long>(chipLo));
  deviceId = String(chipId);
  deviceId.toUpperCase();
  while (deviceId.length() < 12) {
    deviceId = "0" + deviceId;
  }
  prefs.putString("deviceId", deviceId);
  LOGI("DeviceID: " + deviceId);
  LOGI("espDeviceId=" + deviceId);
  LOGI("REGISTER THIS DEVICE ID IN FRONTEND: " + deviceId);

  serverURL = normalizeServerURL(prefs.getString("serverURL", SERVER_URL));
  prefs.putString("serverURL", serverURL);

  ownerUid = normalizedConfigValue(prefs.getString("ownerUid", ""));
  if (ownerUid.length() == 0) {
    prefs.remove("ownerUid");
  }

  const String storedConfigId = normalizedConfigValue(prefs.getString("configId", ""));
  if (storedConfigId.length() == 0) {
    prefs.remove("configId");
  } else if (!configIdMatchesThisEsp(storedConfigId)) {
    LOGI("Ignoring legacy or foreign configId: " + storedConfigId);
    prefs.remove("configId");
    prefs.remove("ownerUid");
    prefs.remove("sessionId");
    prefs.remove("ESP_HR_DEVICE_ID");
  }

  const String storedHrId = normalizeHrDeviceId(prefs.getString("ESP_HR_DEVICE_ID", ""));
  if (storedHrId.length() > 0) {
    activeHrId = storedHrId;
    setHrDeviceId(activeHrId);
    LOGI("HR sensor filter ID: " + activeHrId);
    LOGI("[runtime sensor id]");
    LOGI("Using ESP_HR_DEVICE_ID=" + activeHrId);
  }

  const String storedWifiSsid = normalizedConfigValue(prefs.getString("wifiSsid", ""));
  if (storedWifiSsid.length() > 0) {
    const String storedWifiPassword = prefs.getString("wifiPassword", "");
    setWiFiCredentials(storedWifiSsid, storedWifiPassword);
    LOGI("Using stored WiFi SSID: " + storedWifiSsid +
         " passwordSet=" + String(storedWifiPassword.length() > 0 ? "1" : "0"));
  }

  if (ownerUid.length() > 0) {
    LOGI("Stored ownerUid: " + ownerUid);
  }

  lteReady = initLTE();
  if (!lteReady) {
    LOGI("LTE init failed");
  } else {
    syncNetworkTime("startup");
    refreshConfig("startup");
  }

  if (!initBLE()) {
    LOGI("Continuing without BLE heart rate");
  }
}

void loop() {
  if (!lteReady && millis() - lastLteRetry > LTE_RETRY_INTERVAL_MS) {
    lastLteRetry = millis();
    lteReady = initLTE();
    if (lteReady) {
      consecutiveSendFailures = 0;
      lastSendFailure = 0;
      syncNetworkTime("lte-reconnect");
      refreshConfig("lte-reconnect");
    }
  }

  const bool runtimeConfigReady = hasRuntimeConfig();

  if (lteReady && !runtimeConfigReady &&
      (lastConfigAttempt == 0 || millis() - lastConfigAttempt > CONFIG_BOOTSTRAP_RETRY_INTERVAL_MS)) {
    refreshConfig("bootstrap-retry");
  } else if (lteReady && runtimeConfigReady && millis() - lastConfigRefresh > CONFIG_REFRESH_INTERVAL) {
    refreshConfig("periodic");
  }

  if (!hasRuntimeConfig()) {
    currentBPM = 0;
    clearGpsTrackBuffer();
    clearHrTrackBuffer();
    if (millis() - lastDiagPrint > 10000UL) {
      lastDiagPrint = millis();
      LOGI("Waiting for valid config, measurement paused");
      LOGI("configId=" + prefs.getString("configId", ""));
      LOGI("ownerUid=" + ownerUid);
      LOGI("sessionId=" + prefs.getString("sessionId", ""));
      LOGI("ESP_HR_DEVICE_ID=" + activeHrId);
    }
    delay(1000);
    return;
  }

  scanBLE();

  double lat = 0.0;
  double lon = 0.0;
  bool gpsOk = readGPS(lat, lon);

  // GPS-jitterisuodatin:
  // hyväksytään rauhalliset muutokset, mutta yksittäinen isompi hyppy ei heti muuta
  // suodatettua sijaintia, jolloin turhat GPS-distance-triggerit vähenevät.
  // GPS-sample lisätään puskuriin vasta, kun fixi on hyväksytty tämän suodattimen läpi.
  if (gpsOk) {
    bool acceptGpsFix = true;
    if (!gpsFilterInitialized) {
      filteredLat = lat;
      filteredLon = lon;
      filteredGpsAt = millis();
      gpsFilterInitialized = true;
      pendingFixCount = 0;
    } else {
      const double stepMeters = distanceMeters(lat, lon, filteredLat, filteredLon);
      const unsigned long now = millis();
      double elapsedSeconds = static_cast<double>(now - filteredGpsAt) / 1000.0;
      if (elapsedSeconds < 1.0) {
        elapsedSeconds = 1.0;
      }
      const double speedMps = stepMeters / elapsedSeconds;
      if (stepMeters <= GPS_JITTER_FILTER_METERS) {
        // Pieni liike tulkitaan normaaliksi GPS-kohinaksi.
        filteredLat = lat;
        filteredLon = lon;
        filteredGpsAt = now;
        pendingFixCount = 0;
      } else if (speedMps > GPS_MAX_SPEED_MPS) {
        // Epärealistisen nopea hyppy hylätään kokonaan.
        acceptGpsFix = false;
        pendingFixCount = 0;
        LOGI("GPS filter: rejected speed jump meters=" + String(stepMeters, 1) +
             " speed=" + String(speedMps, 1));
      } else {
        acceptGpsFix = false;
        // Isompi muutos hyväksytään vasta, kun useampi peräkkäinen mittaus
        // tukee samaa uutta sijaintialuetta. Tämä estää sisätilojen jitteriä,
        // mutta ei lukitse sijaintia pysyvästi vanhaan pisteeseen.
        if (pendingFixCount == 0 ||
            distanceMeters(lat, lon, pendingLat, pendingLon) > GPS_MOVE_CONFIRM_METERS) {
          pendingLat = lat;
          pendingLon = lon;
          pendingFixCount = 1;
        } else {
          pendingLat = lat;
          pendingLon = lon;
          if (pendingFixCount < 255) {
            pendingFixCount++;
          }
        }

        if (pendingFixCount >= GPS_MOVE_CONFIRM_COUNT) {
          // Useampi peräkkäinen mittaus vahvisti uuden sijainnin.
          filteredLat = pendingLat;
          filteredLon = pendingLon;
          filteredGpsAt = now;
          pendingFixCount = 0;
          acceptGpsFix = true;
          LOGI("GPS filter: accepted confirmed move");
        }
      }
    }

    lat = filteredLat;
    lon = filteredLon;
    gpsOk = acceptGpsFix;
    if (gpsOk) {
      appendGpsTrackPoint(lat, lon);
    }
  }

  if (currentBPM > 0) {
    appendHrTrackPoint(currentBPM);
  }

  bool shouldSend = false;
  bool eventTriggered = false;
  bool heartbeatTriggered = false;

  bool reasonGpsDistance = false;
  bool reasonGpsBatchInterval = false;
  bool reasonGpsBatchFull = false;
  bool reasonHrChange = false;
  bool reasonHrBatchFull = false;
  bool reasonHrInterval = false;
  bool reasonHeartbeat = false;

  const bool hasMeasurement = gpsOk || currentBPM > 0 || hasBufferedHrTrack();
  const bool activeBatchDue = (lastSent == 0)
                                ? millis() >= GPS_BATCH_SEND_INTERVAL_MS
                                : millis() - lastSent >= GPS_BATCH_SEND_INTERVAL_MS;

  if (millis() - lastDiagPrint > 10000UL) {
    lastDiagPrint = millis();

    if (sendCounterWindowStart == 0) {
      sendCounterWindowStart = millis();
    }

    if (millis() - sendCounterWindowStart > 3600000UL) {
      LOGI("HTTP sends last hour: " + String(sendCounter));
      sendCounter = 0;
      sendCounterWindowStart = millis();
    }

    LOGI("Diag lte=" + String(lteReady ? "1" : "0") +
         " wifiCfg=" + String(hasConfiguredWiFi() ? "1" : "0") +
         " wifiReady=" + String(isWiFiReady() ? "1" : "0") +
         " wifiSsid=" + getConfiguredWiFiSsid() +
         " gpsOk=" + String(gpsOk ? "1" : "0") +
         " lat=" + String(lat, 6) +
         " lon=" + String(lon, 6) +
         " bpm=" + String(currentBPM));
    LOGI("Send timers: lastDueAgo=" + ageSeconds(lastSendDue) +
         " lastAttemptAgo=" + ageSeconds(lastSendAttempt) +
         " lastSuccessAgo=" + ageSeconds(lastSendSuccess) +
         " nextBatchIn=" + String(remainingMsSince(lastSent, GPS_BATCH_SEND_INTERVAL_MS) / 1000UL) + "s" +
         " nextHrIn=" + String(remainingMsSince(lastHrSent, HR_SEND_INTERVAL_MS) / 1000UL) + "s" +
         " nextHeartbeatIn=" + String(remainingMsSince(lastSent, HEARTBEAT_INTERVAL) / 1000UL) + "s" +
         " backoff=" + String(isSendBackoffActive() ? "1" : "0"));
  }

  if (activeBatchDue && gpsOk && distanceMeters(lat, lon, lastLat, lastLon) > GPS_IMMEDIATE_SEND_DISTANCE_METERS) {
    shouldSend = true;
    eventTriggered = true;
    reasonGpsDistance = true;
  }

  if (activeBatchDue && (hasBufferedGpsTrack() || hasBufferedHrTrack())) {
    shouldSend = true;
    reasonGpsBatchInterval = hasBufferedGpsTrack();
    reasonHrInterval = hasBufferedHrTrack();
  }

  if (gpsTrackOverflow) {
    shouldSend = true;
    reasonGpsBatchFull = true;
  }

  if (hrTrackOverflow) {
    shouldSend = true;
    reasonHrBatchFull = true;
  }

  if (lastBPM == 0 && currentBPM > 0) {
    // Ensimmäinen syke ei yksin laukaise lähetystä; normaali aikaväli hoitaa lähetyksen.

    // Estä "first HR value" -syyn toistuminen joka loopilla.
  }

  if (activeBatchDue && lastBPM > 0 && currentBPM > 0 &&
      abs(currentBPM - lastBPM) >= BPM_CHANGE_THRESHOLD) {
    shouldSend = true;
    eventTriggered = true;
    reasonHrChange = true;
  }

  if (currentBPM > 0 &&
      ((lastHrSent == 0 && millis() >= HR_SEND_INTERVAL_MS) ||
       (lastHrSent > 0 && millis() - lastHrSent >= HR_SEND_INTERVAL_MS))) {
    shouldSend = true;
    reasonHrInterval = true;
  }

  if (hasMeasurement) {
    if ((lastSent == 0 && millis() >= HEARTBEAT_INTERVAL) ||
        (lastSent > 0 && millis() - lastSent > HEARTBEAT_INTERVAL)) {
      shouldSend = true;
      heartbeatTriggered = true;
      reasonHeartbeat = true;
    }
  }

  if (!shouldSend && currentBPM > 0 && millis() - lastNoSendDiag > 10000UL) {
    lastNoSendDiag = millis();
    const unsigned long hrWaitBaseMs = lastHrSent == 0 ? millis() : millis() - lastHrSent;
    LOGI("Send not due: bpm=" + String(currentBPM) +
         " lastBPM=" + String(lastBPM) +
         " hrSamples=" + String(hrTrackCount) +
         " gpsSamples=" + String(gpsTrackCount) +
         " hrWaitBase=" + String(lastHrSent == 0 ? "boot" : "lastSend") +
         " hrWaitAgo=" + String(hrWaitBaseMs / 1000UL) + "s" +
         " hrInterval=" + String(HR_SEND_INTERVAL_MS / 1000UL) + "s" +
         " lte=" + String(lteReady ? "1" : "0") +
         " backoff=" + String(isSendBackoffActive() ? "1" : "0"));
  }

  if (shouldSend) {
    lastSendDue = millis();
  }

  if (shouldSend && !lteReady) {
    if (millis() - lastSendPendingDiag > 10000UL) {
      lastSendPendingDiag = millis();
      LOGI("Send pending: LTE not ready");
    }
    shouldSend = false;
  }

  if (shouldSend && isSendBackoffActive()) {
    shouldSend = false;
    LOGI("Send suppressed: failure backoff active, retry in " + String(sendBackoffRemainingMs() / 1000UL) + "s");
  }

  if (shouldSend && lteReady && !hasValidTelemetryClock()) {
    ensureTelemetryClock("pre-send-loop");
  }

  if (shouldSend && lteReady) {
    if (reasonGpsDistance) {
      LOGI("Send reason: GPS distance threshold");
    }
    if (reasonGpsBatchInterval) {
      LOGI("Send reason: GPS batch interval");
    }
    if (reasonGpsBatchFull) {
      LOGI("Send reason: GPS batch buffer full");
    }
    if (reasonHrChange) {
      LOGI("Send reason: HR change >= threshold");
    }
    if (reasonHrBatchFull) {
      LOGI("Send reason: HR batch buffer full");
    }
    if (reasonHrInterval) {
      LOGI("Send reason: HR interval");
    }
    if (reasonHeartbeat) {
      LOGI("Send reason: heartbeat");
    }

    lastSendAttempt = millis();
    LOGI("Send attempt: lastSuccessAgo=" + ageSeconds(lastSendSuccess) +
         " wifiCfg=" + String(hasConfiguredWiFi() ? "1" : "0") +
         " wifiReady=" + String(isWiFiReady() ? "1" : "0") +
         " lte=" + String(lteReady ? "1" : "0"));
    const bool sent = sendData(lat, lon, gpsOk);
    if (!sent) {
      delay(1000);
      return;
    }

    if (gpsOk || hasBufferedGpsTrack()) {
      if (!gpsOk) {
        getLatestBufferedGps(lat, lon);
      }
      lastLat = lat;
      lastLon = lon;
      lastGpsBatchSent = millis();
      clearGpsTrackBuffer();
    }

    lastBPM = currentBPM;
    lastSent = millis();
    lastSendSuccess = lastSent;
    if (currentBPM > 0) {
      lastHrSent = millis();
    }
    clearHrTrackBuffer();
  }

  delay(1000);
}
