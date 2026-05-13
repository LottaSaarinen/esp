#include "ble_hr.h"
#include "config.h"
#include "log.h"
#include <NimBLEDevice.h>
#include <NimBLEScan.h>

#if BLE_LOG_VERBOSE
#define BLE_LOGV(msg) LOGI(msg)
#else
#define BLE_LOGV(msg) do {} while (0)
#endif

int currentBPM = 0;
static String gHrDeviceId;
static NimBLEScan *pBLEScan = nullptr;
static NimBLEClient *gBleClient = nullptr;
static unsigned long gLastBleDiag = 0;
static unsigned long gLastBleNameDiag = 0;
static unsigned long gLastBleAnyDiag = 0;
static unsigned long gLastConnectAttempt = 0;
static unsigned long gLastHrUpdateMs = 0;
static unsigned long gLastTargetDiag = 0;
static unsigned long gLastTargetSeenMs = 0;
static unsigned long gLastAnyAdvMs = 0;
static unsigned long gLastBleRecoverMs = 0;
static unsigned long gLastTargetMatchLogMs = 0;
static unsigned long gLastCl806SeenMs = 0;
static unsigned long gLastCl806MissingDiag = 0;
static volatile bool gHrNotified = false;
static volatile int gHrNotifiedBpm = 0;
static volatile bool gConnectRequested = false;
static NimBLEAddress gTargetAddr;
static NimBLEScanCallbacks *gScanCallbacks = nullptr;
static String gTargetMatchInfo;

static constexpr unsigned long BLE_CONNECT_MIN_INTERVAL_MS = 10000UL;
static constexpr unsigned long BLE_SCAN_RECOVERY_INTERVAL_MS = 30000UL;
static constexpr unsigned long BLE_HR_STALE_MS = 30000UL;
static constexpr unsigned long BLE_DEVICE_RELOG_MS = 60000UL;
static constexpr size_t BLE_SEEN_CACHE_SIZE = 16;

struct SeenBleDevice {
  String address;
  String phase;
  String name;
  String id;
  String serial7;
  int rssi = 0;
  bool hrService = false;
  bool cl806 = false;
  unsigned long lastSeen = 0;
  unsigned long lastLogged = 0;
};

static SeenBleDevice gSeenDevices[BLE_SEEN_CACHE_SIZE];
static size_t gSeenDeviceCount = 0;

static int parseHrFromPayload(const uint8_t *data, size_t length) {
  if (data == nullptr || length < 2) return 0;
  const uint8_t flags = data[0];

  if ((flags & 0x01) == 0) {
    return static_cast<int>(data[1]);
  }
  if (length >= 3) {
    return static_cast<int>(data[1] | (data[2] << 8));
  }
  return 0;
}

static void onHrNotify(NimBLERemoteCharacteristic *pChr, uint8_t *pData, size_t length, bool isNotify) {
  (void)pChr;
  (void)isNotify;
  const int bpm = parseHrFromPayload(pData, length);
  if (bpm > 0) {
    gHrNotifiedBpm = bpm;
    gHrNotified = true;
  }
}

static bool isIdChar(char c) {
  return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9');
}

static std::string printableUpperText(const std::string &raw) {
  std::string text;
  text.reserve(raw.size());

  for (size_t i = 0; i < raw.size(); i++) {
    char c = raw[i];
    if (c >= 'a' && c <= 'z') {
      c = static_cast<char>(c - ('a' - 'A'));
    }

    if ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
        c == '-' || c == '_' || c == ':' || c == ' ') {
      text += c;
    } else {
      text += ' ';
    }
  }

  return text;
}

static bool isValidHrDeviceId(const String &value) {
  if (value.length() == 8) {
    for (size_t i = 0; i < value.length(); i++) {
      if (!isIdChar(value.charAt(i))) {
        return false;
      }
    }
    return true;
  }

  if (value.length() == 13 && value.startsWith("CL806-")) {
    for (size_t i = 6; i < value.length(); i++) {
      if (!isIdChar(value.charAt(i))) {
        return false;
      }
    }
    return true;
  }

  if (value.length() == 13 && value.startsWith("CL-806")) {
    for (size_t i = 6; i < value.length(); i++) {
      if (!isIdChar(value.charAt(i))) {
        return false;
      }
    }
    return true;
  }

  return false;
}

static String normalizeHrDeviceId(String value) {
  value.trim();
  value.toUpperCase();
  if (value.startsWith("CL-806-") && value.length() == 14) {
    value = "CL806-" + value.substring(7);
  }
  if (value.startsWith("CL-806") && value.length() == 13) {
    value = "CL806-" + value.substring(6);
  }
  if (value.startsWith("CL806") && !value.startsWith("CL806-") && value.length() == 12) {
    value = "CL806-" + value.substring(5);
  }
  return isValidHrDeviceId(value) ? value : "";
}

static String findHrIdToken(const std::string &raw, bool allowGeneric8Id) {
  const std::string cleaned = printableUpperText(raw);
  String text = String(cleaned.c_str());

  int clPos = text.indexOf("CL-806");
  if (clPos < 0) {
    clPos = text.indexOf("CL806");
  }
  while (clPos >= 0) {
    const int prefixLen = text.startsWith("CL-806", clPos) ? 6 : 5;
    int digitPos = clPos + prefixLen;
    while (digitPos < text.length() && !(text.charAt(digitPos) >= '0' && text.charAt(digitPos) <= '9')) {
      digitPos++;
    }

    String serial7 = "";
    for (int i = digitPos; i < text.length() && serial7.length() < 7; i++) {
      const char c = text.charAt(i);
      if (c >= '0' && c <= '9') {
        serial7 += c;
      } else {
        break;
      }
    }
    if (serial7.length() == 7) {
      return "CL806-" + serial7;
    }

    String candidate = "";
    for (int i = clPos; i < text.length() && candidate.length() < 14; i++) {
      const char c = text.charAt(i);
      if (isIdChar(c) || c == '-') {
        candidate += c;
      } else if (candidate.length() > 0) {
        break;
      }
    }
    candidate = normalizeHrDeviceId(candidate);
    if (candidate.length() > 0) {
      return candidate;
    }
    const int nextHyphenated = text.indexOf("CL-806", clPos + 1);
    const int nextCompact = text.indexOf("CL806", clPos + 1);
    if (nextHyphenated < 0) {
      clPos = nextCompact;
    } else if (nextCompact < 0) {
      clPos = nextHyphenated;
    } else {
      clPos = min(nextHyphenated, nextCompact);
    }
  }

  if (!allowGeneric8Id) {
    return "";
  }

  String run = "";
  for (int i = 0; i < text.length(); i++) {
    const char c = text.charAt(i);
    if (isIdChar(c)) {
      run += c;
      if (run.length() == 8) {
        return run;
      }
      continue;
    }

    run = "";
  }
  return "";
}

static String findSevenDigitToken(const std::string &raw) {
  const std::string cleaned = printableUpperText(raw);
  String run = "";
  for (size_t i = 0; i < cleaned.size(); i++) {
    const char c = cleaned[i];
    if (c >= '0' && c <= '9') {
      run += c;
      if (run.length() == 7) {
        return run;
      }
      continue;
    }

    run = "";
  }
  return "";
}

static String findCl806SerialToken(const std::string &raw) {
  const String id = findHrIdToken(raw, false);
  if (id.startsWith("CL806-") && id.length() == 13) {
    return id.substring(6);
  }
  return "";
}

static String shortPrintableText(const std::string &raw, size_t maxLen) {
  const std::string cleaned = printableUpperText(raw);
  String text = String(cleaned.c_str());
  text.trim();
  while (text.indexOf("  ") >= 0) {
    text.replace("  ", " ");
  }
  if (text.length() > static_cast<int>(maxLen)) {
    text = text.substring(0, maxLen);
  }
  return text;
}

static std::string buildAdvertisementText(const NimBLEAdvertisedDevice *advertisedDevice) {
  std::string text = advertisedDevice->toString();

  if (advertisedDevice->haveName()) {
    text += " ";
    text += advertisedDevice->getName();
  }

  for (uint8_t i = 0; i < advertisedDevice->getManufacturerDataCount(); i++) {
    text += " ";
    text += advertisedDevice->getManufacturerData(i);
  }

  for (uint8_t i = 0; i < advertisedDevice->getServiceDataCount(); i++) {
    text += " ";
    text += advertisedDevice->getServiceData(i);
  }

  text += " ";
  const std::vector<uint8_t> &payload = advertisedDevice->getPayload();
  for (size_t i = 0; i < payload.size(); i++) {
    text += static_cast<char>(payload[i]);
  }

  return text;
}

static void logSeenBleDevice(const String &address,
                             const String &name,
                             const String &seenId,
                             const String &seenSerial7,
                             int rssi,
                             bool advertisesHrService,
                             bool looksCl806,
                             bool connectable,
                             const char *phase,
                             const std::string &advText) {
  const bool cl806Visible = looksCl806 || seenId.startsWith("CL806-");
  if (cl806Visible) {
    gLastCl806SeenMs = millis();
  }
  if (!cl806Visible) {
    return;
  }

  const unsigned long now = millis();
  size_t slot = 0;
  bool found = false;

  for (size_t i = 0; i < gSeenDeviceCount; i++) {
    if (gSeenDevices[i].address == address && gSeenDevices[i].phase == phase) {
      slot = i;
      found = true;
      break;
    }
  }

  if (!found) {
    if (gSeenDeviceCount < BLE_SEEN_CACHE_SIZE) {
      slot = gSeenDeviceCount++;
    } else {
      unsigned long oldestSeen = gSeenDevices[0].lastSeen;
      for (size_t i = 1; i < BLE_SEEN_CACHE_SIZE; i++) {
        if (gSeenDevices[i].lastSeen < oldestSeen) {
          oldestSeen = gSeenDevices[i].lastSeen;
          slot = i;
        }
      }
    }
  }

  SeenBleDevice &device = gSeenDevices[slot];
  const bool changed = !found ||
                       device.name != name ||
                       device.id != seenId ||
                       device.serial7 != seenSerial7 ||
                       device.hrService != advertisesHrService ||
                       device.cl806 != looksCl806;

  device.address = address;
  device.phase = phase;
  device.name = name;
  device.id = seenId;
  device.serial7 = seenSerial7;
  device.rssi = rssi;
  device.hrService = advertisesHrService;
  device.cl806 = looksCl806;
  device.lastSeen = now;

  if (!changed && now - device.lastLogged < BLE_DEVICE_RELOG_MS) {
    return;
  }

  device.lastLogged = now;
  LOGI("BLE seen device addr=" + address +
       " phase=" + String(phase) +
       " name=" + name +
       " id=" + seenId +
       " serial7=" + seenSerial7 +
       " rssi=" + String(rssi) +
       " hrSvc=" + String(advertisesHrService ? "1" : "0") +
       " conn=" + String(connectable ? "1" : "0") +
       " cl806=" + String(looksCl806 ? "1" : "0") +
       " adv=" + shortPrintableText(advText, 90));
}

void setHrDeviceId(const String &deviceId) {
  const String nextDeviceId = normalizeHrDeviceId(deviceId);
  if (nextDeviceId == gHrDeviceId) {
    return;
  }

  gHrDeviceId = nextDeviceId;
  LOGI("BLE target ID set: " + gHrDeviceId);
  currentBPM = 0;
  gHrNotified = false;
  gHrNotifiedBpm = 0;
  gConnectRequested = false;
  gLastConnectAttempt = 0;
  gLastTargetSeenMs = 0;
  gLastTargetMatchLogMs = 0;
  gLastCl806SeenMs = 0;
  gLastCl806MissingDiag = 0;
  gTargetMatchInfo = "";

  if (gBleClient != nullptr && gBleClient->isConnected()) {
    gBleClient->disconnect();
  }
}

class MyAdvertisedDeviceCallbacks : public NimBLEScanCallbacks {
  void handleAdvertisedDevice(const NimBLEAdvertisedDevice *advertisedDevice, const char *phase) {
    if (advertisedDevice == nullptr) {
      return;
    }

    gLastAnyAdvMs = millis();

    String seenId = "";
    String seenSerial7 = "";
    String seenName = "";
    const std::string advText = buildAdvertisementText(advertisedDevice);

    if (advertisedDevice->haveName()) {
      seenName = String(advertisedDevice->getName().c_str());
      if (millis() - gLastBleNameDiag > 5000UL) {
        gLastBleNameDiag = millis();
        BLE_LOGV("BLE name seen: " + seenName);
      }
      seenId = findHrIdToken(advertisedDevice->getName(), true);
      seenSerial7 = findCl806SerialToken(advertisedDevice->getName());
    }

    if (seenId.length() == 0) {
      seenId = findHrIdToken(advText, false);
    }
    if (seenSerial7.length() == 0) {
      seenSerial7 = findCl806SerialToken(advText);
    }

    String upperName = seenName;
    upperName.toUpperCase();
    String upperAdv = String(printableUpperText(advText).c_str());

    const bool looksPolar = upperName.startsWith("POLAR") || upperAdv.indexOf("POLAR") >= 0;
    const bool looksCl806 = upperName.indexOf("CL806") >= 0 ||
                            upperName.indexOf("CL-806") >= 0 ||
                            upperAdv.indexOf("CL806") >= 0 ||
                            upperAdv.indexOf("CL-806") >= 0;
    const bool advertisesHrService = advertisedDevice->isAdvertisingService(NimBLEUUID((uint16_t)0x180D));
    const bool connectable = advertisedDevice->isConnectable();
    const bool looksTarget = (seenId.length() > 0 && gHrDeviceId.length() > 0 && seenId == gHrDeviceId);
    const String address = String(advertisedDevice->getAddress().toString().c_str());

    const bool targetIsCl806 = gHrDeviceId.startsWith("CL806-");
    const bool targetIsPolarStyle = gHrDeviceId.length() == 8;
    const bool candidateSameFamily = (targetIsCl806 && looksCl806) || (targetIsPolarStyle && looksPolar);

    if ((looksTarget || candidateSameFamily) && millis() - gLastBleAnyDiag > 30000UL) {
      gLastBleAnyDiag = millis();
      LOGI("BLE adv candidate name=" + seenName +
           " id=" + seenId +
           " serial7=" + seenSerial7 +
           " hrSvc=" + String(advertisesHrService ? "1" : "0") +
           " target=" + gHrDeviceId);
    }

    logSeenBleDevice(address,
                     seenName,
                     seenId,
                     seenSerial7,
                     advertisedDevice->getRSSI(),
                     advertisesHrService,
                     looksCl806,
                     connectable,
                     phase,
                     advText);

    const bool seenIsCl806 = seenId.startsWith("CL806-") || looksCl806;
    const bool seenIsPolarStyle = seenId.length() == 8 || looksPolar;

    if (seenId.length() > 0 && gHrDeviceId.length() > 0 && seenId != gHrDeviceId &&
        ((targetIsCl806 && seenIsCl806) || (targetIsPolarStyle && seenIsPolarStyle)) &&
        millis() - gLastBleDiag > 30000UL) {
      gLastBleDiag = millis();
      BLE_LOGV("BLE ID mismatch seen=" + seenId + " target=" + gHrDeviceId);
    }

    const bool hasTargetId = (gHrDeviceId.length() > 0);
    if (!hasTargetId) {
      return;
    }

    const bool idInNameMatch = (hasTargetId && upperName.indexOf(gHrDeviceId) >= 0);
    const bool idInAdvMatch = (hasTargetId && upperAdv.indexOf(gHrDeviceId) >= 0);
    const bool cl806SerialMatch = targetIsCl806 &&
                                  looksCl806 &&
                                  seenSerial7.length() == 7 &&
                                  gHrDeviceId.endsWith(seenSerial7);
    const bool cl806FallbackMatch = targetIsCl806 && looksCl806 && seenId.length() == 0;
    const bool idMatch = (hasTargetId && (seenId == gHrDeviceId ||
                                          idInNameMatch ||
                                          idInAdvMatch ||
                                          cl806SerialMatch ||
                                          cl806FallbackMatch));

    if (!idMatch) {
      if (targetIsCl806 && (looksCl806 || seenSerial7.length() == 7) &&
          millis() - gLastBleDiag > 30000UL) {
        gLastBleDiag = millis();
        BLE_LOGV("BLE CL806 not target name=" + seenName +
                 " id=" + seenId +
                 " serial7=" + seenSerial7 +
                 " target=" + gHrDeviceId);
      }
      return;
    }

    if (!connectable) {
      if (millis() - gLastBleDiag > 30000UL) {
        gLastBleDiag = millis();
        LOGI("BLE target visible but not connectable yet: " + seenName);
      }
      return;
    }

    gLastTargetSeenMs = millis();
    if (millis() - gLastTargetMatchLogMs > 10000UL) {
      gLastTargetMatchLogMs = millis();
      if (cl806SerialMatch) {
        LOGI("BLE target match by CL806 serial: " + seenSerial7);
      } else if (cl806FallbackMatch) {
        LOGI("BLE target fallback match by CL806 name: " + seenName);
      } else if (seenId == gHrDeviceId) {
        LOGI("BLE target match: " + seenId);
      } else if (seenId.length() == 8) {
        BLE_LOGV("BLE target match: " + seenId);
      } else {
        BLE_LOGV("BLE target match by name token: " + seenName);
      }
    }

    gTargetAddr = advertisedDevice->getAddress();
    gTargetMatchInfo = "addr=" + address +
                       " name=" + seenName +
                       " id=" + seenId +
                       " serial7=" + seenSerial7 +
                       " hrSvc=" + String(advertisesHrService ? "1" : "0");
    gConnectRequested = true;
  }

  void onDiscovered(const NimBLEAdvertisedDevice *advertisedDevice) override {
    handleAdvertisedDevice(advertisedDevice, "adv");
  }

  void onResult(const NimBLEAdvertisedDevice *advertisedDevice) override {
    handleAdvertisedDevice(advertisedDevice, "result");
  }

};

static void configureScanner() {
  pBLEScan = NimBLEDevice::getScan();
  if (pBLEScan == nullptr) {
    return;
  }

  if (gScanCallbacks == nullptr) {
    gScanCallbacks = new MyAdvertisedDeviceCallbacks();
  }

  pBLEScan->setScanCallbacks(gScanCallbacks, true);
  pBLEScan->setActiveScan(true);
  pBLEScan->setDuplicateFilter(0);
  pBLEScan->setInterval(100);
  pBLEScan->setWindow(99);
  pBLEScan->setMaxResults(0);
}

static bool ensureClient() {
  if (gBleClient != nullptr) {
    return true;
  }

  gBleClient = NimBLEDevice::createClient();
  if (gBleClient == nullptr) {
    LOGI("BLE client create failed");
    return false;
  }

  gBleClient->setConnectTimeout(10000);
  gBleClient->setConnectionParams(24, 48, 0, 400, 96, 96);
  return true;
}

static void disconnectClientIfNeeded() {
  if (gBleClient != nullptr && gBleClient->isConnected()) {
    gBleClient->disconnect();
    delay(50);
  }
}

static void tryReadHrFromTarget() {
  if (!gConnectRequested) {
    return;
  }

  if (millis() - gLastConnectAttempt < BLE_CONNECT_MIN_INTERVAL_MS) {
    if (millis() - gLastBleDiag > 5000UL) {
      gLastBleDiag = millis();
      LOGI("BLE connect queued, waiting retry interval");
    }
    return;
  }

  gLastConnectAttempt = millis();
  gConnectRequested = false;

  if (!ensureClient()) {
    return;
  }

  if (pBLEScan != nullptr && pBLEScan->isScanning()) {
    pBLEScan->stop();
    delay(50);
  }

  disconnectClientIfNeeded();

  LOGI("BLE connecting to target " + gTargetMatchInfo);
  if (!gBleClient->connect(gTargetAddr, true, false, false)) {
    LOGI("BLE connect failed err=" + String(gBleClient->getLastError()));
    if (pBLEScan != nullptr && !pBLEScan->isScanning()) {
      pBLEScan->start(BLE_SCAN_TIME_MS, false, false);
    }
    return;
  }

  LOGI("BLE connected");

  NimBLERemoteService *pService = gBleClient->getService(NimBLEUUID((uint16_t)0x180D));
  if (pService != nullptr) {
    NimBLERemoteCharacteristic *pHRChar = pService->getCharacteristic(NimBLEUUID((uint16_t)0x2A37));
    if (pHRChar != nullptr) {
      gHrNotified = false;
      gHrNotifiedBpm = 0;
      int newBpm = 0;

      if (pHRChar->canNotify()) {
        if (pHRChar->subscribe(true, onHrNotify)) {
          const uint32_t waitStart = millis();
          while (millis() - waitStart < 5000UL && !gHrNotified) {
            delay(20);
          }

          if (gHrNotifiedBpm > 0) {
            newBpm = gHrNotifiedBpm;
            LOGI("BLE HR notify bpm=" + String(newBpm));
          } else {
            LOGI("BLE notify timeout (no bpm)");
          }
        }
      }

      if (pHRChar->canRead()) {
        for (int i = 0; i < 2 && newBpm <= 0; i++) {
          std::string value = pHRChar->readValue();
          const int bpm = parseHrFromPayload(reinterpret_cast<const uint8_t *>(value.data()), value.length());
          if (bpm > 0) {
            newBpm = bpm;
            LOGI("BLE HR read bpm=" + String(newBpm));
            break;
          }
          delay(250);
        }
      }

      if (newBpm > 0) {
        currentBPM = newBpm;
        gLastHrUpdateMs = millis();
      } else {
        LOGI("BLE HR characteristic found but no bpm yet");
      }
    } else {
      LOGI("BLE HR characteristic 0x2A37 not found");
    }
  } else {
    LOGI("BLE HR service 0x180D not found");
  }

  disconnectClientIfNeeded();

  if (pBLEScan != nullptr && !pBLEScan->isScanning()) {
    pBLEScan->start(BLE_SCAN_TIME_MS, false, false);
  }
}

bool initBLE() {
  NimBLEDevice::init("DigiHepo");
  configureScanner();

  if (pBLEScan == nullptr) {
    return false;
  }

  if (!ensureClient()) {
    return false;
  }

  gLastAnyAdvMs = millis();
  gLastBleRecoverMs = millis();
  return true;
}

void scanBLE() {
  if (pBLEScan == nullptr) {
    return;
  }

  tryReadHrFromTarget();
  if (gConnectRequested) {
    return;
  }

  if (!pBLEScan->isScanning()) {
    if (!pBLEScan->start(BLE_SCAN_TIME_MS, false, false)) {
      LOGI("BLE scan start failed");
    }
  }

  tryReadHrFromTarget();

  if (millis() - gLastAnyAdvMs > BLE_SCAN_RECOVERY_INTERVAL_MS &&
      millis() - gLastBleRecoverMs > BLE_SCAN_RECOVERY_INTERVAL_MS) {
    gLastBleRecoverMs = millis();
    LOGI("BLE recovery: no advertisements seen, restarting scan only");

    if (pBLEScan->isScanning()) {
      pBLEScan->stop();
    }

    delay(50);
    configureScanner();

    if (pBLEScan != nullptr) {
      if (!pBLEScan->start(BLE_SCAN_TIME_MS, false, true)) {
        LOGI("BLE recovery scan start failed");
      }
    }

    gLastAnyAdvMs = millis();
  }

  if (currentBPM > 0 && millis() - gLastHrUpdateMs > BLE_HR_STALE_MS) {
    currentBPM = 0;
    LOGI("BLE HR stale -> reset bpm=0");
  }

  if (millis() - gLastTargetDiag > 15000UL) {
    gLastTargetDiag = millis();
    BLE_LOGV("BLE target ID: " + gHrDeviceId);
  }

  if (currentBPM <= 0 && millis() - gLastBleDiag > 15000UL) {
    gLastBleDiag = millis();
    BLE_LOGV("BLE waiting HR (no bpm yet)");
  }

  if (gHrDeviceId.startsWith("CL806-") &&
      millis() - gLastCl806SeenMs > 60000UL &&
      millis() - gLastCl806MissingDiag > 60000UL) {
    gLastCl806MissingDiag = millis();
    LOGI("BLE CL806 target not visible by advertised ID: " + gHrDeviceId +
         " (waiting for CL806 advertisement)");
  }
}
