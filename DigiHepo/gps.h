#pragma once
#include <Arduino.h>

// Lukee GPS:stä (LTE-moduulin kautta) koordinaatit
// Palauttaa true jos validit arvot löytyivät
bool readGPS(double &lat, double &lon);