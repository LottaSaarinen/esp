#pragma once
#include <Arduino.h>

#include "secrets.h"

#define SERVER_URL "https://us-central1-gallopdata-cb4f7.cloudfunctions.net/telemetry"
#define LEGACY_SERVER_URL "https://us-central1-gallopdata-cb4f7.cloudfunctions.net/addEspData"
#define CONFIG_URL "https://us-central1-gallopdata-cb4f7.cloudfunctions.net/getDeviceConfig"

// GPS liike metriä ennen kuin lähetetään uusi datapaketti.
#define DISTANCE_THRESHOLD 20.0

#define GPS_TRACK_POINT_MIN_METERS 5.0
#define GPS_BATCH_SEND_INTERVAL_MS 30000UL
#define GPS_BATCH_MAX_POINTS 20
#define GPS_IMMEDIATE_SEND_DISTANCE_METERS 20.0
#define HR_BATCH_MAX_POINTS 20
#define HR_SAMPLE_MIN_INTERVAL_MS 5000UL
#define HR_SEND_INTERVAL_MS 900000UL
#define HR_SAMPLE_CHANGE_THRESHOLD 3

// Syke nousu joka laukaisee datapaketin.Rice ylös change muutos
//#define BPM_RISE_THRESHOLD 10
#define BPM_CHANGE_THRESHOLD 10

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
//#define HEARTBEAT_INTERVAL 1800000UL
//1h
#define HEARTBEAT_INTERVAL 3600000UL

// Syke lähetetään vähintään tällä välillä, vaikka BPM ei muuttuisi paljon.

// GPS minimisatelliittien määrä ennen kuin paikka hyväksytään. 2 on löysä
#define GPS_MIN_SATS_USED 4

// GPS maksimi HDOP. 8 on löysä
#define GPS_MAX_HDOP 3.5

// 0 = käytä vain laadullisesti varmennettua GNSS-dataa. 1 ettii vanhaa paikkaa
// 1 = salli myös CGPSINFO fallback
#define GPS_ALLOW_LEGACY_FIX_FALLBACK 1

#define GPS_STALE_FIX_MS 0UL

// Jos mitään dataa ei ole, keepalive tämän ajan välein.
// 30000 ms = 30 s
#define NO_DATA_KEEPALIVE_INTERVAL 3600000UL
//600000UL

// Kuinka usein haetaan uusi konfiguraatio palvelimelta.
// 600000 ms = 10 min
#define CONFIG_REFRESH_INTERVAL 60000UL
#define CONFIG_BOOTSTRAP_RETRY_INTERVAL_MS 8000UL

#define BLE_SCAN_TIME_MS 5000UL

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

// Uudet retry/backoff-määrittelyt
#define SEND_FAILURE_BACKOFF_MS 30000UL
#define LTE_RETRY_INTERVAL_MS 15000UL
#define CONFIG_REFRESH_AFTER_SEND_FAIL 30000UL

// HTTP-vastauksen enimmäislukumäärä tavuina
#define HTTP_MAX_READ_BYTES 2048

// Set to 0 if no SD card is installed.
#define USE_SD_MMC 0
