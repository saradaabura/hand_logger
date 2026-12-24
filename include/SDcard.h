#pragma once
#include <Arduino.h>

class Adafruit_MCP23X17;

bool SDCard_begin(Adafruit_MCP23X17& mcp);
void SDCard_update(bool recordSwitchOn, bool gpsValid, const String& gpsFields, uint16_t stepCount = 0);
String SDCard_statusText();
bool SDCard_getEnv(float& tempC, float& humPct);

// ログ取得間隔とSDへの書き込み間隔を変更する。flushは30秒/60秒のみ。
void SDCard_setIntervals(uint32_t rowIntervalMs, uint32_t flushIntervalMs);

// Traccar送信キューのSD永続化API(スレッドセーフ)
bool SDCard_traccarEnqueue(const String& query);
bool SDCard_traccarPeek(String& outQuery, uint32_t& outNextOffset);
bool SDCard_traccarCommit(uint32_t nextOffset);
uint32_t SDCard_traccarQueueCount();
