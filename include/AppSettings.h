#pragma once
#include <Arduino.h>

// ユーザーがメニューから変更できる設定
struct AppSettings
{
    uint32_t logIntervalMs = 1000;       // SDへ記録する行の取得間隔
    uint32_t sdFlushIntervalMs = 60000;  // SDへまとめて書き込む間隔: 30000 / 60000 のみ
    bool wifiEnabled = true;
    bool bluetoothEnabled = true;
    uint32_t traccarIntervalMs = 10000;
};

extern AppSettings appSettings;

void Settings_begin();
bool Settings_save();
