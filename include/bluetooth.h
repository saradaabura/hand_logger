#pragma once
#include <Arduino.h>

void Bluetooth_begin();
void Bluetooth_update(bool gpsValid, const String& gpsFields);