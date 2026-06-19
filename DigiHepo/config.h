#pragma once
#include <Arduino.h>

#include "secrets.h"

#ifndef ESP_API_KEY
#ifdef API_KEY
#define ESP_API_KEY API_KEY
#else
#define ESP_API_KEY ""
#endif
#endif

#ifndef WIFI_SSID
#define WIFI_SSID ""
#endif

#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD ""
#endif

#define SERVER_URL "https://us-central1-gallopdata-cb4f7.cloudfunctions.net/addEspData"
#define LEGACY_SERVER_URL "https://us-central1-gallopdata-cb4f7.cloudfunctions.net/telemetry"
#define CONFIG_URL "https://us-central1-gallopdata-cb4f7.cloudfunctions.net/getDeviceConfig"
#define DISTANCE_THRESHOLD 20.0

// Yksi paikka normaalille lahetysvalille.
// 300000 ms = 5 min. GPS-, HR- ja heartbeat-lahetys kayttavat tata.
#define TELEMETRY_SEND_INTERVAL_MS 1800000UL

// Maksimimäärä telemetry-sampleja yhdessä batch-lähetyksessä.
// Kun 200 samplea täyttyy, batch voidaan lähettää heti.
#define TELEMETRY_BATCH_MAX_SAMPLES 200

// Kuinka usein telemetry/GPS sample otetaan.
// 30000 ms = 30 sekuntia.
#define TELEMETRY_SAMPLE_INTERVAL_MS 25000UL

// GPS-piste tallennetaan vain jos edellisestä pisteestä
// on liikuttu vähintään 20 metriä.
// Estää turhan "paikallaan värinän".
#define GPS_TRACK_POINT_MIN_METERS 20.0

// GPS-batch lähetetään vähintään 30 minuutin välein,
// vaikka max pisteitä ei olisi täynnä.
// 600000 ms = 10 min.
#define GPS_BATCH_SEND_INTERVAL_MS TELEMETRY_SEND_INTERVAL_MS
// 1800000UL

// Maksimimäärä GPS-pisteitä yhdessä lähetyksessä.
// Jos 100 pistettä täyttyy ennen 30 min aikaa,
// lähetys voidaan tehdä heti.
#define GPS_BATCH_MAX_POINTS 100

// Jos laite liikkuu vähintään 5 kilometriä,
// voidaan tehdä välitön GPS-lähetys ilman batch-odotusta.
// HUOM: tämä voi kasvattaa datankulutusta paljon,
// jos toteutus oikeasti käyttää tätä triggeriä.
#define GPS_IMMEDIATE_SEND_DISTANCE_METERS 5000

// Maksimimäärä syke(HR)-pisteitä yhdessä batchissa.
#define HR_BATCH_MAX_POINTS 100

// Sykettä ei sampleta tätä useammin.
// Käyttää samaa arvoa kuin telemetry sample interval.
// = 30 sekuntia.
#define HR_SAMPLE_MIN_INTERVAL_MS TELEMETRY_SAMPLE_INTERVAL_MS

// Syke-data lähetetään vähintään 30 minuutin välein,
// vaikka muutoksia ei tapahtuisi.
#define HR_SEND_INTERVAL_MS TELEMETRY_SEND_INTERVAL_MS
//1800000UL

// Kuinka paljon sykkeen pitää muuttua,
// jotta uusi HR-sample tallennetaan/lähetetään.
// 0 = kaikki muutokset hyväksytään.
#define HR_SAMPLE_CHANGE_THRESHOLD 10

// Syke nousu joka laukaisee datapaketin.Rice ylös change muutos
//#define BPM_RISE_THRESHOLD 10
#define BPM_CHANGE_THRESHOLD 30

// Event-lähetysten minimiväli millisekunteina.
// 300000 ms = 5 min
//150000 = 2,5min
// 30sek
//#define EVENT_MIN_INTERVAL_MS 30000UL
//15 sek
//#define EVENT_MIN_INTERVAL_MS 15000UL


// Normaali heartbeat-lähetysväli.
// 600000 ms = 10 min
//15min 900000
//30 min 1800000
#define HEARTBEAT_INTERVAL TELEMETRY_SEND_INTERVAL_MS
 //1800000UL

// Syke lähetetään vähintään tällä välillä, vaikka BPM ei muuttuisi paljon.

// GPS minimisatelliittien määrä ennen kuin paikka hyväksytään. 2 on löysä
#define GPS_MIN_SATS_USED 4

// GPS maksimi HDOP. 8 on löysä
#define GPS_MAX_HDOP 3.0

// 0 = hyväksy vain laadullisesti varmennettu GNSS-fix.
// 1 = salli myös CGPSINFO ilman GNSS-laatutietoa.
#define GPS_ALLOW_LEGACY_FIX_FALLBACK 0

// 1 = hyväksy tämänhetkinen CGPSINFO-koordinaatti, jos modeemi ei anna
// erillistä GNSS-laatutietoa. Tämä ei käytä vanhaa/stale-sijaintia. saattaa fallbackata
#define GPS_ACCEPT_CURRENT_CGPSINFO_WITHOUT_QUALITY 1
//0 usein tarkoittaa käytännössä “älä tarkista ikää ollenkaan” tai “stale disabled”, riippuen koodista.
#define GPS_STALE_FIX_MS 0UL

// Sisälle tullessa GPS voi hypätä hetkeksi kauas. Hylätään yksittäiset nopeat
// hypyt, vaikka modeemi väittäisi laatutiedon olevan ok.
//#define GPS_MAX_JUMP_DISTANCE_METERS 250.0
//#define GPS_MAX_JUMP_TIME_MS 120000UL
//#define GPS_JUMP_REJECT_MAX_HDOP 2.0
//#define GPS_JUMP_REJECT_MIN_SATS 6

// Jos mitään dataa ei ole, keepalive tämän ajan välein.
// 30000 ms = 30 s
#define NO_DATA_KEEPALIVE_INTERVAL 180000UL
//600000UL

// Kuinka usein haetaan uusi konfiguraatio palvelimelta.
// 86400000 ms = 24 h
#define CONFIG_REFRESH_INTERVAL 86400000UL
#define CONFIG_BOOTSTRAP_RETRY_INTERVAL_MS 8000UL
#define TIME_SYNC_RETRY_INTERVAL_MS 60000UL

#define BLE_SCAN_TIME_MS 5000UL

// 0 = accept only live HR notifications.
// 1 = also allow direct HR characteristic reads; some sensors may return cached old values.
#define BLE_ALLOW_HR_READ_FALLBACK 0

// Some Polar sensors do not report contact bits consistently in the standard HR packet.
// Keep this off by default; stale/cached HR reads are blocked separately.
#define BLE_REQUIRE_SENSOR_CONTACT_WHEN_SUPPORTED 0

// 0 = vain tärkeimmät BLE-logit, 1 = verbose
#define BLE_LOG_VERBOSE 0

//Vaihda 0 silloin kuin ei ole IDEssä kiinni
// 0 = ei serial-logeja, 1 = serial-logit päälle
#define SERIAL_LOG_ENABLED 1

#define MODEM_RX 17
#define MODEM_TX 18
#define MODEM_BAUD 115200

// Set to your modem PWRKEY GPIO, or -1 to disable PWRKEY control.
#define MODEM_PWRKEY_PIN -1

// Most SIMCom modules need LOW pulse (about 1s) on PWRKEY to boot.
#define MODEM_PWRKEY_ACTIVE_LOW 1
#define MODEM_PWRKEY_PULSE_MS 1200

#define LTE_ATTACH_TIMEOUT_MS 90000
#define HTTP_TIMEOUT_MS 45000
#define WIFI_CONNECT_TIMEOUT_MS 15000UL

// Uudet retry/backoff-määrittelyt
#define SEND_FAILURE_BACKOFF_MS 30000UL
#define LTE_RETRY_INTERVAL_MS 15000UL
#define CONFIG_REFRESH_AFTER_SEND_FAIL 300000UL

// HTTP-vastauksen enimmäislukumäärä tavuina
#define HTTP_MAX_READ_BYTES 2048

// Set to 0 if no SD card is installed.
#define USE_SD_MMC 0



// Maksimi sallittu GPS-nopeus metreinä sekunnissa.
//
// 25 m/s ≈ 90 km/h
//
// Estää GPS-teleportit ja ghost-positionit,
// erityisesti sisätiloissa ja heikossa signaalissa.
//
// Riittää normaalisti:
// - kävelyyn
// - pyöräilyyn
// - autoon kaupungissa
//
// Nosta arvoa jos laitetta käytetään
// moottoritiellä/junassa.
#define GPS_MAX_SPEED_MPS 17.0

// Maksimi sallittu yksittäinen GPS-hyppy metreinä
// lyhyessä ajassa.
//
// Estää tilanteet joissa GPS hyppää
// takaisin lähtöpisteeseen tai useita
// satoja metrejä sekunneissa.


// Aikaraja teleport-tarkistukselle.
//
// Jos GPS siirtyy yli
// GPS_MAX_JUMP_DISTANCE_METERS
// tämän ajan sisällä -> reject fix.
//#define GPS_MAX_JUMP_TIME_MS 10000UL
