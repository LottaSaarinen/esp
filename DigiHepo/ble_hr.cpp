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
static unsigned long gLastAdvertisedHrSeenMs = 0;
static unsigned long gLastAdvertisedHrMissingDiag = 0;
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

struct AdvertisedHrModel {
  const char *compactPrefix;
  const char *hyphenatedPrefix;
};

// These sensors may expose the usable ID only in BLE advertisement data.
// Read the 7-digit serial after the model name and normalize it to MODEL-1234567.
static constexpr AdvertisedHrModel ADVERTISED_HR_MODELS[] = {
  {"CL806", "CL-806"},
  {"HW706", "HW-706"},
  {"HW806", "HW-806"}
};

struct SeenBleDevice {
  String address;
  String phase;
  String name;
  String id;
  String serial7;
  String model;
  int rssi = 0;
  bool hrService = false;
  bool advertisedHrModel = false;
  unsigned long lastSeen = 0;
  unsigned long lastLogged = 0;
};

static SeenBleDevice gSeenDevices[BLE_SEEN_CACHE_SIZE];
static size_t gSeenDeviceCount = 0;

static int parseHrFromPayload(const uint8_t *data, size_t length) {
  if (data == nullptr || length < 2) return 0;
  const uint8_t flags = data[0];

  // Bluetooth HR Measurement flags bits 1-2 report sensor contact when supported.
  // If contact is supported and missing, do not treat the value as a live horse HR.
#if BLE_REQUIRE_SENSOR_CONTACT_WHEN_SUPPORTED
  const bool contactSupported = (flags & 0x04) != 0;
  const bool contactDetected = (flags & 0x06) == 0x06;
  if (contactSupported && !contactDetected) {
    BLE_LOGV("BLE HR rejected: sensor contact not detected");
    return 0;
  }
#endif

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

static bool isSevenDigitSerial(const String &value) {
  if (value.length() != 7) {
    return false;
  }
  for (size_t i = 0; i < value.length(); i++) {
    const char c = value.charAt(i);
    if (c < '0' || c > '9') {
      return false;
    }
  }
  return true;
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

static int advertisedHrModelCount() {
  return sizeof(ADVERTISED_HR_MODELS) / sizeof(ADVERTISED_HR_MODELS[0]);
}

static const AdvertisedHrModel *findAdvertisedHrModelById(const String &value) {
  for (int i = 0; i < advertisedHrModelCount(); i++) {
    const AdvertisedHrModel &model = ADVERTISED_HR_MODELS[i];
    const String compactPrefix = String(model.compactPrefix);
    if (value.startsWith(compactPrefix + "-") && value.length() == 13) {
      return &model;
    }
  }
  return nullptr;
}

static const AdvertisedHrModel *findAdvertisedHrModelInText(const String &text, int &matchPos, bool &hyphenated) {
  matchPos = -1;
  hyphenated = false;
  const AdvertisedHrModel *match = nullptr;

  // Return the earliest known model in either compact or hyphenated form.
  for (int i = 0; i < advertisedHrModelCount(); i++) {
    const AdvertisedHrModel &model = ADVERTISED_HR_MODELS[i];
    const int compactPos = text.indexOf(model.compactPrefix);
    const int hyphenatedPos = text.indexOf(model.hyphenatedPrefix);

    if (compactPos >= 0 && (matchPos < 0 || compactPos < matchPos)) {
      matchPos = compactPos;
      hyphenated = false;
      match = &model;
    }
    if (hyphenatedPos >= 0 && (matchPos < 0 || hyphenatedPos < matchPos)) {
      matchPos = hyphenatedPos;
      hyphenated = true;
      match = &model;
    }
  }

  return match;
}

static bool looksLikeAdvertisedHrModel(const String &text) {
  int matchPos = -1;
  bool hyphenated = false;
  return findAdvertisedHrModelInText(text, matchPos, hyphenated) != nullptr;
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

  if (findAdvertisedHrModelById(value) != nullptr) {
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

  // Accept the same configured ID in a few common spellings.
  for (int i = 0; i < advertisedHrModelCount(); i++) {
    const AdvertisedHrModel &model = ADVERTISED_HR_MODELS[i];
    const String compactPrefix = String(model.compactPrefix);
    const String hyphenatedPrefix = String(model.hyphenatedPrefix);

    if (value.startsWith(hyphenatedPrefix + "-") && value.length() == 14) {
      value = compactPrefix + "-" + value.substring(7);
    }
    if (value.startsWith(hyphenatedPrefix) && value.length() == 13) {
      value = compactPrefix + "-" + value.substring(6);
    }
    if (value.startsWith(compactPrefix) && !value.startsWith(compactPrefix + "-") && value.length() == 12) {
      value = compactPrefix + "-" + value.substring(5);
    }
  }

  return isValidHrDeviceId(value) ? value : "";
}

static String findHrIdToken(const std::string &raw, bool allowGeneric8Id) {
  const std::string cleaned = printableUpperText(raw);
  String text = String(cleaned.c_str());

  int modelPos = -1;
  int searchOffset = 0;
  bool hyphenatedModel = false;
  const AdvertisedHrModel *model = findAdvertisedHrModelInText(text, modelPos, hyphenatedModel);
  while (model != nullptr && modelPos >= 0) {
    const String compactPrefix = String(model->compactPrefix);
    const int prefixLen = hyphenatedModel ? 6 : 5;
    int digitPos = modelPos + prefixLen;

    // Advertisement data can place separators between the model and serial.
    // Skip punctuation and read the first 7-digit run after the model name.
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
      return compactPrefix + "-" + serial7;
    }

    String candidate = "";
    for (int i = modelPos; i < text.length() && candidate.length() < 14; i++) {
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

    searchOffset = modelPos + 1;
    String rest = text.substring(searchOffset);
    model = findAdvertisedHrModelInText(rest, modelPos, hyphenatedModel);
    if (model != nullptr) {
      modelPos += searchOffset;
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

static String findAdvertisedHrSerialToken(const std::string &raw) {
  const String id = findHrIdToken(raw, false);
  if (findAdvertisedHrModelById(id) != nullptr && id.length() == 13) {
    return id.substring(6);
  }
  return "";
}

static String findAdvertisedHrModelToken(const String &id, const String &name, const String &advText) {
  const AdvertisedHrModel *model = findAdvertisedHrModelById(id);
  if (model != nullptr) {
    return String(model->compactPrefix);
  }

  int matchPos = -1;
  bool hyphenated = false;
  model = findAdvertisedHrModelInText(name, matchPos, hyphenated);
  if (model == nullptr) {
    model = findAdvertisedHrModelInText(advText, matchPos, hyphenated);
  }

  return model != nullptr ? String(model->compactPrefix) : "";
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
                             const String &seenModel,
                             int rssi,
                             bool advertisesHrService,
                             bool looksAdvertisedHrModel,
                             bool connectable,
                             const char *phase,
                             const std::string &advText) {
  const bool advertisedHrVisible = looksAdvertisedHrModel || findAdvertisedHrModelById(seenId) != nullptr;
  if (advertisedHrVisible) {
    gLastAdvertisedHrSeenMs = millis();
  }
  if (!advertisedHrVisible) {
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
                       device.model != seenModel ||
                       device.hrService != advertisesHrService ||
                       device.advertisedHrModel != looksAdvertisedHrModel;

  device.address = address;
  device.phase = phase;
  device.name = name;
  device.id = seenId;
  device.serial7 = seenSerial7;
  device.model = seenModel;
  device.rssi = rssi;
  device.hrService = advertisesHrService;
  device.advertisedHrModel = looksAdvertisedHrModel;
  device.lastSeen = now;

  if (!changed && now - device.lastLogged < BLE_DEVICE_RELOG_MS) {
    return;
  }

  device.lastLogged = now;
  LOGI("BLE seen device addr=" + address +
       " phase=" + String(phase) +
       " name=" + name +
       " id=" + seenId +
       " model=" + seenModel +
       " serial7=" + seenSerial7 +
       " rssi=" + String(rssi) +
       " hrSvc=" + String(advertisesHrService ? "1" : "0") +
       " conn=" + String(connectable ? "1" : "0") +
       " advHrModel=" + String(looksAdvertisedHrModel ? "1" : "0") +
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
  gLastAdvertisedHrSeenMs = 0;
  gLastAdvertisedHrMissingDiag = 0;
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
      seenSerial7 = findAdvertisedHrSerialToken(advertisedDevice->getName());
    }

    if (seenId.length() == 0) {
      seenId = findHrIdToken(advText, false);
    }
    if (seenSerial7.length() == 0) {
      seenSerial7 = findAdvertisedHrSerialToken(advText);
    }

    String upperName = seenName;
    upperName.toUpperCase();
    String upperAdv = String(printableUpperText(advText).c_str());
    const String seenModel = findAdvertisedHrModelToken(seenId, upperName, upperAdv);

    const bool looksPolar = upperName.startsWith("POLAR") || upperAdv.indexOf("POLAR") >= 0;
    const bool looksAdvertisedHrModel = looksLikeAdvertisedHrModel(upperName) ||
                                        looksLikeAdvertisedHrModel(upperAdv);
    const bool advertisesHrService = advertisedDevice->isAdvertisingService(NimBLEUUID((uint16_t)0x180D));
    const bool connectable = advertisedDevice->isConnectable();
    const bool looksTarget = (seenId.length() > 0 && gHrDeviceId.length() > 0 && seenId == gHrDeviceId);
    const String address = String(advertisedDevice->getAddress().toString().c_str());

    const bool targetIsAdvertisedHrModel = findAdvertisedHrModelById(gHrDeviceId) != nullptr;
    const bool targetIsPolarStyle = gHrDeviceId.length() == 8;
    const bool candidateSameFamily = (targetIsAdvertisedHrModel && looksAdvertisedHrModel) ||
                                     (targetIsPolarStyle && looksPolar);

    if ((looksTarget || candidateSameFamily) && millis() - gLastBleAnyDiag > 30000UL) {
      gLastBleAnyDiag = millis();
      LOGI("BLE adv candidate name=" + seenName +
           " id=" + seenId +
           " model=" + seenModel +
           " serial7=" + seenSerial7 +
           " hrSvc=" + String(advertisesHrService ? "1" : "0") +
           " target=" + gHrDeviceId);
    }

    logSeenBleDevice(address,
                     seenName,
                     seenId,
                     seenSerial7,
                     seenModel,
                     advertisedDevice->getRSSI(),
                     advertisesHrService,
                     looksAdvertisedHrModel,
                     connectable,
                     phase,
                     advText);

    const bool seenIsAdvertisedHrModel = findAdvertisedHrModelById(seenId) != nullptr || looksAdvertisedHrModel;
    const bool seenIsPolarStyle = seenId.length() == 8 || looksPolar;

    if (seenId.length() > 0 && gHrDeviceId.length() > 0 && seenId != gHrDeviceId &&
        ((targetIsAdvertisedHrModel && seenIsAdvertisedHrModel) || (targetIsPolarStyle && seenIsPolarStyle)) &&
        millis() - gLastBleDiag > 30000UL) {
      gLastBleDiag = millis();
      BLE_LOGV("BLE ID mismatch seen=" + seenId + " target=" + gHrDeviceId);
    }

    const bool hasTargetId = (gHrDeviceId.length() > 0);
    if (!hasTargetId) {
      return;
    }

    // The same serial can appear in the name, manufacturer/service data, or raw payload.
    // For known advertisement-ID sensors, the 7-digit serial is enough for a match.
    const bool idInNameMatch = (hasTargetId && upperName.indexOf(gHrDeviceId) >= 0);
    const bool idInAdvMatch = (hasTargetId && upperAdv.indexOf(gHrDeviceId) >= 0);
    const bool advertisedHrSerialMatch = targetIsAdvertisedHrModel &&
                                         looksAdvertisedHrModel &&
                                         isSevenDigitSerial(seenSerial7) &&
                                         gHrDeviceId.endsWith(seenSerial7);
    const bool idMatch = (hasTargetId && (seenId == gHrDeviceId ||
                                          idInNameMatch ||
                                          idInAdvMatch ||
                                          advertisedHrSerialMatch));

    if (!idMatch) {
      if (targetIsAdvertisedHrModel && (looksAdvertisedHrModel || isSevenDigitSerial(seenSerial7)) &&
          millis() - gLastBleDiag > 30000UL) {
        gLastBleDiag = millis();
        BLE_LOGV("BLE advertised HR sensor not target name=" + seenName +
                 " id=" + seenId +
                 " model=" + seenModel +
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
      if (advertisedHrSerialMatch) {
        LOGI("BLE target match by advertised HR serial: " + seenModel + "-" + seenSerial7);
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
                       " model=" + seenModel +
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

#if BLE_ALLOW_HR_READ_FALLBACK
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
#endif

      if (newBpm > 0) {
        currentBPM = newBpm;
        gLastHrUpdateMs = millis();
      } else {
        currentBPM = 0;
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

  if (findAdvertisedHrModelById(gHrDeviceId) != nullptr &&
      millis() - gLastAdvertisedHrSeenMs > 60000UL &&
      millis() - gLastAdvertisedHrMissingDiag > 60000UL) {
    gLastAdvertisedHrMissingDiag = millis();
    LOGI("BLE advertised HR target not visible by advertised ID: " + gHrDeviceId +
         " (waiting for CL806/HW706/HW806 advertisement)");
  }
}
