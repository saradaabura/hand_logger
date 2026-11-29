#pragma once
#include <Arduino.h>

class Adafruit_MCP23X17;

bool SDCard_begin(Adafruit_MCP23X17& mcp);
void SDCard_update(bool recordSwitchOn, bool gpsValid, const String& gpsFields);
String SDCard_statusText();
