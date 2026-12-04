#pragma once
#include <Arduino.h>

class Adafruit_MCP23X17;

bool SDCard_begin(Adafruit_MCP23X17& mcp);
void SDCard_update(bool recordSwitchOn, bool gpsValid, const String& gpsFields);
String SDCard_statusText();

// ログ取得間隔とSDへの書き込み間隔を変更する。flushは30秒/60秒のみ。
void SDCard_setIntervals(uint32_t rowIntervalMs, uint32_t flushIntervalMs);
