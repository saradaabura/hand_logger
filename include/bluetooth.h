#pragma once
#include <Arduino.h>

void Bluetooth_begin();
void Bluetooth_sendNMEA(const String& sentence);
void Bluetooth_setEnabled(bool enabled);
bool Bluetooth_isEnabled();
