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
static volatile bool gHrNotified = false;
static volatile int gHrNotifiedBpm = 0;
static volatile bool gConnectRequested = false;
static NimBLEAddress gTargetAddr;
static NimBLEScanCallbacks *gScanCallbacks = nullptr;

static constexpr unsigned long BLE_CONNECT_MIN_INTERVAL_MS = 10000UL;
static constexpr unsigned long BLE_SCAN_RECOVERY_INTERVAL_MS = 30000UL;
static constexpr unsigned long BLE_HR_STALE_MS = 30000UL;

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
  if (value.startsWith("CL806") && !value.startsWith("CL806-") && value.length() == 12) {
    value = "CL806-" + value.substring(5);
  }
  return isValidHrDeviceId(value) ? value : "";
}

static String findHrIdToken(const std::string &raw) {
  String text = String(raw.c_str());
  text.toUpperCase();

  int clPos = text.indexOf("CL-806");
  if (clPos < 0) {
    clPos = text.indexOf("CL806");
  }
  while (clPos >= 0) {
    String candidate = "";
    for (int i = clPos; i < text.length() && candidate.length() < 13; i++) {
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

  String run = "";
  for (size_t i = 0; i < raw.size(); i++) {
    char c = raw[i];
    if (c >= 'a' && c <= 'z') {
      c = static_cast<char>(c - ('a' - 'A'));
    }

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
  String run = "";
  for (size_t i = 0; i < raw.size(); i++) {
    const char c = raw[i];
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

  if (gBleClient != nullptr && gBleClient->isConnected()) {
    gBleClient->disconnect();
  }
}

class MyAdvertisedDeviceCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice *advertisedDevice) override {
    if (advertisedDevice == nullptr) {
      return;
    }

    gLastAnyAdvMs = millis();

    String seenId = "";
    String seenSerial7 = "";
    String seenName = "";

    if (advertisedDevice->haveName()) {
      seenName = String(advertisedDevice->getName().c_str());
      if (millis() - gLastBleNameDiag > 5000UL) {
        gLastBleNameDiag = millis();
        BLE_LOGV("BLE name seen: " + seenName);
      }
      seenId = findHrIdToken(advertisedDevice->getName());
      seenSerial7 = findSevenDigitToken(advertisedDevice->getName());
    }

    const bool looksPolar = seenName.startsWith("Polar");
    const bool looksCl806 = seenName.indexOf("CL806") >= 0 || seenName.indexOf("CL-806") >= 0;
    const bool advertisesHrService = advertisedDevice->isAdvertisingService(NimBLEUUID((uint16_t)0x180D));
    const bool looksTarget = (seenId.length() > 0 && gHrDeviceId.length() > 0 && seenId == gHrDeviceId);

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

    String upperName = seenName;
    upperName.toUpperCase();
    const bool idInNameMatch = (hasTargetId && upperName.indexOf(gHrDeviceId) >= 0);
    const bool cl806SerialMatch = targetIsCl806 &&
                                  seenSerial7.length() == 7 &&
                                  gHrDeviceId.endsWith(seenSerial7);
    const bool idMatch = (hasTargetId && (seenId == gHrDeviceId ||
                                          idInNameMatch ||
                                          cl806SerialMatch));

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

    gLastTargetSeenMs = millis();
    if (millis() - gLastTargetMatchLogMs > 10000UL) {
      gLastTargetMatchLogMs = millis();
      if (cl806SerialMatch) {
        LOGI("BLE target match by CL806 serial: " + seenSerial7);
      } else if (seenId == gHrDeviceId) {
        LOGI("BLE target match: " + seenId);
      } else if (seenId.length() == 8) {
        BLE_LOGV("BLE target match: " + seenId);
      } else {
        BLE_LOGV("BLE target match by name token: " + seenName);
      }
    }

    gTargetAddr = advertisedDevice->getAddress();
    gConnectRequested = true;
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

  LOGI("BLE connecting to target...");
  if (!gBleClient->connect(gTargetAddr, false)) {
    LOGI("BLE connect failed");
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
}
