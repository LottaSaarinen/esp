#pragma once

#include <Arduino.h>
#include "config.h"

#if SERIAL_LOG_ENABLED
#define LOGI(msg) Serial.println(msg)
#else
#define LOGI(msg) do {} while (0)
#endif
