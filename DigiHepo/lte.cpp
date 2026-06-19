#include "lte.h"
#include "config.h"
#include "log.h"
#include "utils.h"
#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <time.h>

HardwareSerial SerialAT(1);
static uint32_t gModemBaud = MODEM_BAUD;

static bool gWifiReady = false;
static bool gBearerReady = false;
static bool gHttpInitialized = false;
static bool gHttpSslEnabled = false;
static String gHttpUrl = "";
static bool gHttpAuthHeaderSet = false;
static int gLastPostHttpCode = 0;
static int gLastConfigHttpCode = 0;
static String gLastConfigErrorBody = "";
static String gWifiSsid = WIFI_SSID;
static String gWifiPassword = WIFI_PASSWORD;

static constexpr size_t MAX_HTTP_READ_BYTES = HTTP_MAX_READ_BYTES;
static unsigned long gLastNtpSyncAttempt = 0;

void setWiFiCredentials(const String &ssid, const String &password) {
  String nextSsid = ssid;
  nextSsid.trim();

  const bool changed = nextSsid != gWifiSsid || password != gWifiPassword;
  gWifiSsid = nextSsid;
  gWifiPassword = password;

  if (changed) {
    gWifiReady = false;
    if (WiFi.status() == WL_CONNECTED) {
      WiFi.disconnect(false);
    }
    LOGI("WiFi credentials updated ssid=" + gWifiSsid +
         " passwordSet=" + String(gWifiPassword.length() > 0 ? "1" : "0"));
  }
}

bool hasConfiguredWiFi() {
  return gWifiSsid.length() > 0;
}

bool isWiFiReady() {
  return gWifiReady || WiFi.status() == WL_CONNECTED;
}

String getConfiguredWiFiSsid() {
  return gWifiSsid;
}

static bool hasWifiCredentials() {
  return gWifiSsid.length() > 0;
}

static bool ensureWiFiConnected(uint32_t timeoutMs = WIFI_CONNECT_TIMEOUT_MS) {
  if (!hasWifiCredentials()) {
    gWifiReady = false;
    return false;
  }

  if (WiFi.status() == WL_CONNECTED) {
    gWifiReady = true;
    return true;
  }

  LOGI("WiFi connecting to: " + gWifiSsid);
  WiFi.mode(WIFI_STA);
  WiFi.begin(gWifiSsid.c_str(), gWifiPassword.c_str());

  const unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < timeoutMs) {
    delay(250);
  }

  gWifiReady = (WiFi.status() == WL_CONNECTED);
  if (gWifiReady) {
    LOGI("WiFi connected ip=" + WiFi.localIP().toString());
  } else {
    LOGI("WiFi connect failed");
  }
  return gWifiReady;
}

static bool beginHttpClient(HTTPClient &http, WiFiClientSecure &client, const String &url) {
  client.setInsecure();
  if (!http.begin(client, url)) {
    LOGI("WiFi HTTP begin failed: " + url);
    return false;
  }

  http.setTimeout(HTTP_TIMEOUT_MS);
  if (String(ESP_API_KEY).length() > 0) {
    http.addHeader("x-api-key", ESP_API_KEY);
  }
  return true;
}

static bool sendHTTPWiFi(const String &payload, const String &serverURL, String *responseBody) {
  if (!ensureWiFiConnected()) {
    return false;
  }

  WiFiClientSecure client;
  HTTPClient http;
  if (!beginHttpClient(http, client, serverURL)) {
    return false;
  }

  http.addHeader("Content-Type", "application/json");
  const int httpCode = http.POST(payload);
  gLastPostHttpCode = httpCode;
  const String body = http.getString();
  http.end();

  if (responseBody != nullptr) {
    *responseBody = body;
  }

  LOGI("WiFi POST status=" + String(httpCode));
  if (body.length() > 0) {
    LOGI("WiFi POST body: " + body);
  }
  return httpCode >= 200 && httpCode < 300;
}

static String getConfigWiFi(const String &url) {
  if (!ensureWiFiConnected()) {
    return "";
  }

  WiFiClientSecure client;
  HTTPClient http;
  if (!beginHttpClient(http, client, url)) {
    return "";
  }

  const int httpCode = http.GET();
  const String body = http.getString();
  http.end();

  gLastConfigHttpCode = httpCode;
  LOGI("[getDeviceConfig WiFi response]");
  LOGI("httpCode=" + String(httpCode));
  LOGI(redactSensitiveJson(body));

  if (httpCode < 200 || httpCode >= 300) {
    gLastConfigErrorBody = body;
    return "";
  }

  return body;
}

static bool getWiFiEpochMs(uint64_t &epochMs) {
  if (!ensureWiFiConnected(3000)) {
    return false;
  }

  configTime(0, 0, "pool.ntp.org", "time.google.com");

  const unsigned long start = millis();
  time_t now = 0;
  while (millis() - start < 10000UL) {
    time(&now);
    if (now > 1700000000) {
      epochMs = static_cast<uint64_t>(now) * 1000ULL;
      return true;
    }
    delay(250);
  }

  LOGI("WiFi time sync failed");
  return false;
}

static bool waitForResponse(const String &needle, uint32_t timeoutMs, String *fullOut = nullptr) {
  const uint32_t start = millis();
  String buffer;
  while (millis() - start < timeoutMs) {
    while (SerialAT.available()) {
      buffer += static_cast<char>(SerialAT.read());
      if (buffer.indexOf(needle) >= 0) {
        if (fullOut != nullptr) {
          *fullOut = buffer;
        }
        return true;
      }
    }
    delay(10);
  }
  if (fullOut != nullptr) {
    *fullOut = buffer;
  }
  return false;
}

static bool runAT(const String &cmd, const String &expect, uint32_t timeoutMs, String *response = nullptr) {
  while (SerialAT.available()) {
    SerialAT.read();
  }
  SerialAT.println(cmd);
  const bool ok = waitForResponse(expect, timeoutMs, response);
  if (!ok) {
    String dump;
    if (response != nullptr) {
      dump = *response;
    }
    LOGI("AT failed: " + cmd + " expect=" + expect + " resp=" + dump);
  }
  return ok;
}

static bool runATQuiet(const String &cmd, const String &expect, uint32_t timeoutMs, String *response = nullptr) {
  while (SerialAT.available()) {
    SerialAT.read();
  }
  SerialAT.println(cmd);
  return waitForResponse(expect, timeoutMs, response);
}

static bool runATOkOrError(const String &cmd, uint32_t timeoutMs, String *response = nullptr) {
  while (SerialAT.available()) {
    SerialAT.read();
  }
  SerialAT.println(cmd);

  const uint32_t start = millis();
  String buffer;
  while (millis() - start < timeoutMs) {
    while (SerialAT.available()) {
      buffer += static_cast<char>(SerialAT.read());
      if (buffer.indexOf("OK") >= 0) {
        if (response != nullptr) *response = buffer;
        return true;
      }
      if (buffer.indexOf("ERROR") >= 0 || buffer.indexOf("+CME ERROR") >= 0) {
        if (response != nullptr) *response = buffer;
        return false;
      }
    }
    delay(10);
  }

  if (response != nullptr) *response = buffer;
  return false;
}

static bool runATCollectRaw(const String &cmd, uint32_t timeoutMs, String *response) {
  while (SerialAT.available()) {
    SerialAT.read();
  }
  SerialAT.println(cmd);

  const uint32_t start = millis();
  uint32_t lastData = 0;
  bool gotAny = false;
  String buffer;

  while (millis() - start < timeoutMs) {
    while (SerialAT.available()) {
      buffer += static_cast<char>(SerialAT.read());
      gotAny = true;
      lastData = millis();
    }

    if (gotAny && millis() - lastData > 600) {
      if (response != nullptr) *response = buffer;
      return true;
    }
    delay(10);
  }

  if (response != nullptr) *response = buffer;
  return gotAny;
}

static String runATRaw(const String &cmd, uint32_t timeoutMs) {
  String out;
  runATCollectRaw(cmd, timeoutMs, &out);
  return out;
}

static bool probeModemAtBaud(uint32_t baud) {
  SerialAT.end();
  delay(100);
  SerialAT.begin(baud, SERIAL_8N1, MODEM_RX, MODEM_TX);
  delay(400);

  for (int i = 0; i < 3; i++) {
    if (runATQuiet("AT", "OK", 1200)) {
      gModemBaud = baud;
      LOGI("LTE modem detected at baud " + String(baud));
      return true;
    }
    delay(150);
  }
  return false;
}

static void pulsePwrKey() {
#if MODEM_PWRKEY_PIN >= 0
  pinMode(MODEM_PWRKEY_PIN, OUTPUT);
#if MODEM_PWRKEY_ACTIVE_LOW
  digitalWrite(MODEM_PWRKEY_PIN, HIGH);
  delay(100);
  digitalWrite(MODEM_PWRKEY_PIN, LOW);
  delay(MODEM_PWRKEY_PULSE_MS);
  digitalWrite(MODEM_PWRKEY_PIN, HIGH);
#else
  digitalWrite(MODEM_PWRKEY_PIN, LOW);
  delay(100);
  digitalWrite(MODEM_PWRKEY_PIN, HIGH);
  delay(MODEM_PWRKEY_PULSE_MS);
  digitalWrite(MODEM_PWRKEY_PIN, LOW);
#endif
  delay(3000);
  LOGI("PWRKEY pulse sent");
#endif
}

static String parseHttpReadBody(const String &raw) {
  String cleaned = raw;
  cleaned.replace("\r", "");

  const int jsonStart = cleaned.indexOf('{');
  const int jsonEnd = cleaned.lastIndexOf('}');
  if (jsonStart >= 0 && jsonEnd > jsonStart) {
    return cleaned.substring(jsonStart, jsonEnd + 1);
  }

  const int readPos = cleaned.indexOf("+HTTPREAD:");
  if (readPos < 0) return "";

  const int lineStart = cleaned.indexOf('\n', readPos);
  if (lineStart < 0) return "";

  int endPos = cleaned.indexOf("\nOK", lineStart);
  if (endPos < 0) {
    endPos = cleaned.length();
  }
  return cleaned.substring(lineStart + 1, endPos);
}

static bool trySetHttpCid() {
  if (runATQuiet("AT+HTTPPARA=\"CID\",1", "OK", 5000)) return true;
  if (runATQuiet("AT+HTTPPARA=\"CID\",\"1\"", "OK", 5000)) return true;
  if (runATQuiet("AT+HTTPPARA=\"CID\",0", "OK", 5000)) return true;
  if (runATQuiet("AT+HTTPPARA=\"CID\",\"0\"", "OK", 5000)) return true;
  return false;
}

static bool runHttpAction(uint8_t method, int *httpCode = nullptr, int *bodyLen = nullptr) {
  while (SerialAT.available()) {
    SerialAT.read();
  }
  SerialAT.println("AT+HTTPACTION=" + String(method));

  const uint32_t start = millis();
  String buffer;
  while (millis() - start < HTTP_TIMEOUT_MS) {
    while (SerialAT.available()) {
      buffer += static_cast<char>(SerialAT.read());
    }

    const int p = buffer.indexOf("+HTTPACTION:");
    if (p >= 0) {
      int lineEnd = buffer.indexOf('\n', p);
      if (lineEnd < 0) {
        lineEnd = buffer.indexOf('\r', p);
      }
      const int c1 = buffer.indexOf(',', p);
      const int c2 = (c1 >= 0) ? buffer.indexOf(',', c1 + 1) : -1;
      if (lineEnd > p && c1 > p && c2 > c1) {
        const String codeStr = buffer.substring(c1 + 1, c2);
        const String lenStr = buffer.substring(c2 + 1, lineEnd);
        const int code = codeStr.toInt();
        const int len = lenStr.toInt();
        if (httpCode != nullptr) *httpCode = code;
        if (bodyLen != nullptr) *bodyLen = len;
        LOGI("HTTPACTION raw: " + buffer);
        LOGI("HTTPACTION status=" + String(code) + " len=" + String(len));
        return true;
      }
    }

    if (buffer.indexOf("ERROR") >= 0 || buffer.indexOf("+CME ERROR") >= 0) {
      LOGI("HTTPACTION failed raw: " + buffer);
      return false;
    }

    delay(20);
  }

  LOGI("HTTPACTION timeout raw: " + buffer);
  return false;
}

static bool configureHttpTlsForUrl(const String &url) {
  const bool isHttps = url.startsWith("https://");

  if (gHttpInitialized && gHttpSslEnabled == isHttps) {
    return true;
  }

  const String cmd = isHttps ? "AT+HTTPSSL=1" : "AT+HTTPSSL=0";
  if (!runATQuiet(cmd, "OK", 5000)) {
    LOGI("HTTPSSL command not supported, continuing with URL scheme only");
  }

  gHttpSslEnabled = isHttps;
  return true;
}

static void setHttpAuthHeaderIfSupported() {
  if (gHttpAuthHeaderSet) {
    return;
  }

  const String authHeader = "x-api-key: " + String(ESP_API_KEY);
  if (!runATQuiet("AT+HTTPPARA=\"USERDATA\",\"" + authHeader + "\"", "OK", 5000)) {
    LOGI("HTTP USERDATA auth header not supported, continuing without header");
    return;
  }

  gHttpAuthHeaderSet = true;
}

static void resetHttpStateFlags() {
  gHttpInitialized = false;
  gHttpSslEnabled = false;
  gHttpUrl = "";
  gHttpAuthHeaderSet = false;
}

static void httpCleanup() {
  runATQuiet("AT+HTTPTERM", "OK", 3000);
  resetHttpStateFlags();
}

int getLastConfigHttpCode() {
  return gLastConfigHttpCode;
}

String getLastConfigErrorBody() {
  return gLastConfigErrorBody;
}

static bool ensureHttpSession(const String &url, bool setJsonContentType) {
  if (!gHttpInitialized) {
    if (!runAT("AT+HTTPINIT", "OK", 5000)) {
      return false;
    }
    gHttpInitialized = true;

    if (!trySetHttpCid()) {
      LOGI("HTTPPARA CID not supported, continuing without explicit CID");
    }
  }

  if (!configureHttpTlsForUrl(url)) {
    return false;
  }

  setHttpAuthHeaderIfSupported();

  if (gHttpUrl != url) {
    if (!runAT("AT+HTTPPARA=\"URL\",\"" + url + "\"", "OK", 7000)) {
      return false;
    }
    gHttpUrl = url;
  }

  if (setJsonContentType) {
    if (!runAT("AT+HTTPPARA=\"CONTENT\",\"application/json\"", "OK", 5000)) {
      return false;
    }
  }

  return true;
}

static bool setupBearer() {
  if (gBearerReady) {
    return true;
  }

  String resp;
  if (!runATOkOrError("AT+CGDCONT=1,\"IP\",\"" + String(APN) + "\"", 8000, &resp)) {
    LOGI("CGDCONT failed: " + resp);
    return false;
  }

  runATOkOrError("AT+NETCLOSE", 8000, nullptr);

  if (!runATOkOrError("AT+NETOPEN", 45000, &resp)) {
    if (resp.indexOf("+NETOPEN: 0") >= 0 || resp.indexOf("Network is already opened") >= 0) {
      LOGI("NETOPEN already active");
      gBearerReady = true;
      return true;
    }
    LOGI("NETOPEN failed: " + resp);
    return false;
  }

  LOGI("Data bearer ready via NETOPEN");
  gBearerReady = true;
  return true;
}

static void logSignalState() {
  LOGI("Signal check begin");
  LOGI("AT+CSQ => " + runATRaw("AT+CSQ", 3000));
  LOGI("AT+CPSI? => " + runATRaw("AT+CPSI?", 3000));
  LOGI("AT+CGATT? => " + runATRaw("AT+CGATT?", 3000));
  LOGI("AT+CREG? => " + runATRaw("AT+CREG?", 3000));
  LOGI("AT+CGREG? => " + runATRaw("AT+CGREG?", 3000));
  LOGI("AT+CEREG? => " + runATRaw("AT+CEREG?", 3000));
  LOGI("Signal check end");
}

static void logGnssAtState() {
  LOGI("GNSS AT check begin");
  LOGI("ATI => " + runATRaw("ATI", 3000));
  LOGI("AT+CGMM => " + runATRaw("AT+CGMM", 3000));
  LOGI("AT+CGPS? => " + runATRaw("AT+CGPS?", 3000));
  LOGI("AT+CGPS=1 => " + runATRaw("AT+CGPS=1", 3000));
  LOGI("AT+CGPSSTATUS? => " + runATRaw("AT+CGPSSTATUS?", 3000));
  LOGI("AT+CGPSINFO => " + runATRaw("AT+CGPSINFO", 3000));
  LOGI("AT+CGNSPWR? => " + runATRaw("AT+CGNSPWR?", 3000));
  LOGI("AT+CGNSPWR=1 => " + runATRaw("AT+CGNSPWR=1", 3000));
  LOGI("AT+CGNSSPWR? => " + runATRaw("AT+CGNSSPWR?", 3000));
  LOGI("AT+CGNSSPWR=1 => " + runATRaw("AT+CGNSSPWR=1", 3000));
  LOGI("AT+CGNSMOD? => " + runATRaw("AT+CGNSMOD?", 3000));
  LOGI("AT+CGNSMOD=1 => " + runATRaw("AT+CGNSMOD=1", 3000));
  LOGI("AT+CGNSSEQ=\"RMC\" => " + runATRaw("AT+CGNSSEQ=\"RMC\"", 3000));
  LOGI("AT+CGNSINF => " + runATRaw("AT+CGNSINF", 3000));
  LOGI("GNSS AT check end");
}

bool initLTE() {
  const bool wifiOk = ensureWiFiConnected();
  LOGI("Network init: wifiConfigured=" + String(hasConfiguredWiFi() ? "1" : "0") +
       " wifiReady=" + String(wifiOk ? "1" : "0") +
       " wifiSsid=" + getConfiguredWiFiSsid());

  pulsePwrKey();

  resetHttpStateFlags();
  gBearerReady = false;

  const uint32_t bauds[] = {MODEM_BAUD, 115200, 9600, 57600, 38400};
  bool found = false;
  for (size_t i = 0; i < sizeof(bauds) / sizeof(bauds[0]); i++) {
    if (probeModemAtBaud(bauds[i])) {
      found = true;
      break;
    }
  }

  if (!found) {
    if (wifiOk) {
      LOGI("No AT response from modem, continuing with WiFi internet only");
      return true;
    }
    LOGI("No AT response from modem. Check MODEM_RX/MODEM_TX wiring, modem power, and PWRKEY.");
    return false;
  }

  runATQuiet("ATE0", "OK", 3000);
  runATQuiet("AT+CPIN?", "+CPIN: READY", 5000);
  runATQuiet("AT+CFUN=1", "OK", 10000);

  bool gnssEnabled = false;
  gnssEnabled = runATQuiet("AT+CGNSPWR=1", "OK", 5000) || gnssEnabled;
  gnssEnabled = runATQuiet("AT+CGNSSPWR=1", "OK", 5000) || gnssEnabled;
  gnssEnabled = runATQuiet("AT+CGPS=1", "OK", 5000) || gnssEnabled;
  LOGI(gnssEnabled ? "GNSS enable command accepted" : "GNSS enable command not accepted");
  logGnssAtState();

  if (wifiOk) {
    LOGI("Using WiFi internet; LTE attach skipped");
    logSignalState();
    return true;
  }

  const uint32_t attachStart = millis();
  bool attached = false;
  while (millis() - attachStart < LTE_ATTACH_TIMEOUT_MS) {
    if (runAT("AT+CGATT?", "+CGATT: 1", 3000)) {
      attached = true;
      break;
    }
    delay(1000);
  }

  if (!attached) {
    if (wifiOk) {
      LOGI("LTE attach timeout, continuing with WiFi internet");
      logSignalState();
      return true;
    }
    LOGI("LTE attach timeout");
    logSignalState();
    return false;
  }

  const bool bearerOk = setupBearer();
  logSignalState();
  return wifiOk || bearerOk;
}

void lteOff() {
  httpCleanup();
  runATOkOrError("AT+NETCLOSE", 10000, nullptr);
  gBearerReady = false;
}

int getLastPostHttpCode() {
  return gLastPostHttpCode;
}

static bool isLeapYear(int year) {
  return ((year % 4 == 0) && (year % 100 != 0)) || (year % 400 == 0);
}

static uint32_t daysBeforeYear(int year) {
  uint32_t days = 0;
  for (int y = 1970; y < year; y++) {
    days += isLeapYear(y) ? 366 : 365;
  }
  return days;
}

static uint32_t daysBeforeMonth(int year, int month) {
  static const uint8_t daysByMonth[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  uint32_t days = 0;
  for (int m = 1; m < month; m++) {
    days += daysByMonth[m - 1];
    if (m == 2 && isLeapYear(year)) {
      days += 1;
    }
  }
  return days;
}

static bool trySyncModemClockWithNtp() {
  const unsigned long now = millis();
  if (gLastNtpSyncAttempt > 0 && now - gLastNtpSyncAttempt < TIME_SYNC_RETRY_INTERVAL_MS) {
    return false;
  }
  gLastNtpSyncAttempt = now;

  if (!gBearerReady && !setupBearer()) {
    LOGI("NTP time sync skipped: bearer not ready");
    return false;
  }

  if (!runATQuiet("AT+CNTP=\"pool.ntp.org\",0", "OK", 5000) &&
      !runATQuiet("AT+CNTP=\"time.google.com\",0", "OK", 5000)) {
    LOGI("NTP time sync setup not supported");
    return false;
  }

  String raw;
  if (!runATCollectRaw("AT+CNTP", 20000, &raw)) {
    LOGI("NTP time sync no response");
    return false;
  }

  raw.replace("\r", "");
  raw.replace("\n", " ");
  LOGI("NTP time sync response: " + raw);
  return raw.indexOf("+CNTP: 0") >= 0;
}

bool getNetworkEpochMs(uint64_t &epochMs) {
  if (getWiFiEpochMs(epochMs)) {
    return true;
  }

  for (uint8_t attempt = 0; attempt < 2; attempt++) {
    String raw;
    if (!runATCollectRaw("AT+CCLK?", 3000, &raw)) {
      LOGI("Network time unavailable: no CCLK response");
      return false;
    }

    const int quoteStart = raw.indexOf('"');
    const int quoteEnd = raw.indexOf('"', quoteStart + 1);
    if (quoteStart < 0 || quoteEnd <= quoteStart) {
      LOGI("Network time unavailable: " + raw);
      return false;
    }

    const String stamp = raw.substring(quoteStart + 1, quoteEnd);
    if (stamp.length() < 17) {
      LOGI("Network time invalid: " + stamp);
      return false;
    }

    const int yy = stamp.substring(0, 2).toInt();
    const int month = stamp.substring(3, 5).toInt();
    const int day = stamp.substring(6, 8).toInt();
    const int hour = stamp.substring(9, 11).toInt();
    const int minute = stamp.substring(12, 14).toInt();
    const int second = stamp.substring(15, 17).toInt();

    if (yy < 23 || yy > 40 || month < 1 || month > 12 || day < 1 || day > 31 ||
        hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59) {
      LOGI("Network time not set: " + stamp);
      if (attempt == 0 && trySyncModemClockWithNtp()) {
        delay(1000);
        continue;
      }
      return false;
    }

    int tzQuarterHours = 0;
    if (stamp.length() >= 20) {
      const char sign = stamp.charAt(17);
      const int tz = stamp.substring(18).toInt();
      if (sign == '-') {
        tzQuarterHours = -tz;
      } else if (sign == '+') {
        tzQuarterHours = tz;
      }
    }

    const int year = 2000 + yy;
    const uint64_t days = static_cast<uint64_t>(daysBeforeYear(year) + daysBeforeMonth(year, month) + (day - 1));
    int64_t epochSeconds = static_cast<int64_t>(days * 86400ULL +
                                               static_cast<uint64_t>(hour) * 3600ULL +
                                               static_cast<uint64_t>(minute) * 60ULL +
                                               static_cast<uint64_t>(second));
    epochSeconds -= static_cast<int64_t>(tzQuarterHours) * 15LL * 60LL;
    if (epochSeconds <= 0) {
      LOGI("Network time invalid epoch: " + stamp);
      return false;
    }

    epochMs = static_cast<uint64_t>(epochSeconds) * 1000ULL;
    return true;
  }

  return false;
}

bool sendHTTP(const String &payload, const String &serverURL, String *responseBody) {
  gLastPostHttpCode = 0;

  LOGI("POST URL: " + serverURL);

  if (sendHTTPWiFi(payload, serverURL, responseBody)) {
    return true;
  }

  LOGI("WiFi POST unavailable/failed, trying LTE");

  if (!gBearerReady && !setupBearer()) {
    return false;
  }

  if (!ensureHttpSession(serverURL, true)) {
    httpCleanup();
    return false;
  }

  const String dataCmd = "AT+HTTPDATA=" + String(payload.length()) + ",10000";
  if (!runAT(dataCmd, "DOWNLOAD", 5000)) {
    httpCleanup();
    return false;
  }

  SerialAT.print(payload);
  if (!waitForResponse("OK", 12000)) {
    httpCleanup();
    return false;
  }

  int httpCode = 0;
  int bodyLen = 0;
  if (!runHttpAction(1, &httpCode, &bodyLen)) {
    httpCleanup();
    return false;
  }
  gLastPostHttpCode = httpCode;

  String readRaw;
  if (bodyLen > 0) {
    const int readLen = (bodyLen > static_cast<int>(MAX_HTTP_READ_BYTES))
                          ? static_cast<int>(MAX_HTTP_READ_BYTES)
                          : bodyLen;

    if (!runATCollectRaw("AT+HTTPREAD=0," + String(readLen), 15000, &readRaw)) {
      if (!runATCollectRaw("AT+HTTPREAD", 15000, &readRaw)) {
        httpCleanup();
        return false;
      }
    }

    if (responseBody != nullptr) {
      *responseBody = parseHttpReadBody(readRaw);
    }
  } else {
    LOGI("HTTP response body empty");
    if (responseBody != nullptr) {
      *responseBody = "";
    }
  }

  if (httpCode < 200 || httpCode >= 300) {
    LOGI("POST HTTP status not OK: " + String(httpCode));
    return false;
  }

  return true;
}

String getConfig(const String &deviceId, const String &ownerUid, const String &espDeviceId) {
  gLastConfigHttpCode = 0;
  gLastConfigErrorBody = "";

  String url = String(CONFIG_URL) + "?deviceId=" + deviceId;
  if (espDeviceId.length() > 0) {
    url += "&espDeviceId=" + espDeviceId;
  }
  if (ownerUid.length() > 0) {
    url += "&ownerUid=" + ownerUid;
  }
  LOGI("url=" + url);

  String wifiResponse = getConfigWiFi(url);
  if (wifiResponse.length() > 0) {
    return wifiResponse;
  }

  LOGI("WiFi config unavailable/failed, trying LTE");

  if (!gBearerReady && !setupBearer()) {
    return "";
  }

  if (!ensureHttpSession(url, false)) {
    httpCleanup();
    return "";
  }

  int httpCode = 0;
  int bodyLen = 0;
  if (!runHttpAction(0, &httpCode, &bodyLen)) {
    httpCleanup();
    return "";
  }

  if (bodyLen <= 0) {
    LOGI("Config HTTP body empty");
    return "";
  }

  const int readLen = (bodyLen > static_cast<int>(MAX_HTTP_READ_BYTES))
                        ? static_cast<int>(MAX_HTTP_READ_BYTES)
                        : bodyLen;

  String readRaw;
  if (!runATCollectRaw("AT+HTTPREAD=0," + String(readLen), 15000, &readRaw)) {
    if (!runATCollectRaw("AT+HTTPREAD", 15000, &readRaw)) {
      httpCleanup();
      return "";
    }
  }

  LOGI("Config HTTPREAD raw: " + redactSensitiveJson(readRaw));
  String response = parseHttpReadBody(readRaw);
  LOGI("[getDeviceConfig response]");
  LOGI("httpCode=" + String(httpCode));
  LOGI(redactSensitiveJson(response));
  gLastConfigHttpCode = httpCode;

  if (httpCode < 200 || httpCode >= 300) {
    gLastConfigErrorBody = response;
    LOGI("Config HTTP status not OK: " + String(httpCode));
    LOGI("Config HTTP body: " + redactSensitiveJson(response));
    return "";
  }

  return response;
}
