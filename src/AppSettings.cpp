#include "AppSettings.h"
#include <Preferences.h>

AppSettings appSettings;

namespace
{
constexpr uint32_t DEFAULT_LOG_INTERVAL_MS = 1000;
constexpr uint32_t DEFAULT_SD_FLUSH_MS = 60000;
constexpr uint32_t DEFAULT_TRACCAR_INTERVAL_MS = 10000;

bool allowed(uint32_t value, const uint32_t* values, size_t count)
{
    for (size_t i = 0; i < count; ++i)
        if (value == values[i]) return true;
    return false;
}

void validateSettings()
{
    static const uint32_t logValues[] = {1000, 2000, 5000, 10000, 30000};
    static const uint32_t traccarValues[] = {5000, 10000, 30000, 60000};

    if (!allowed(appSettings.logIntervalMs, logValues,
                 sizeof(logValues) / sizeof(logValues[0])))
        appSettings.logIntervalMs = DEFAULT_LOG_INTERVAL_MS;

    // SD書き込み間隔は30秒か60秒だけに制限する。
    if (appSettings.sdFlushIntervalMs != 30000 &&
        appSettings.sdFlushIntervalMs != 60000)
        appSettings.sdFlushIntervalMs = DEFAULT_SD_FLUSH_MS;

    if (!allowed(appSettings.traccarIntervalMs, traccarValues,
                 sizeof(traccarValues) / sizeof(traccarValues[0])))
        appSettings.traccarIntervalMs = DEFAULT_TRACCAR_INTERVAL_MS;
}
}

void Settings_begin()
{
    Preferences prefs;

    appSettings = AppSettings{};

    if (!prefs.begin("handlogger", true))
    {
        Serial.println("Settings: NVS open failed; use defaults");
        return;
    }

    appSettings.logIntervalMs = prefs.getUInt("log_ms", DEFAULT_LOG_INTERVAL_MS);
    appSettings.sdFlushIntervalMs = prefs.getUInt("flush_ms", DEFAULT_SD_FLUSH_MS);
    appSettings.wifiEnabled = prefs.getBool("wifi", true);
    appSettings.bluetoothEnabled = prefs.getBool("ble", true);
    appSettings.traccarIntervalMs = prefs.getUInt("traccar_ms", DEFAULT_TRACCAR_INTERVAL_MS);

    prefs.end();
    validateSettings();

    Serial.println("Settings: loaded from NVS");
}

bool Settings_save()
{
    Preferences prefs;

    if (!prefs.begin("handlogger", false))
    {
        Serial.println("Settings: NVS open failed; save skipped");
        return false;
    }

    prefs.putUInt("log_ms", appSettings.logIntervalMs);
    prefs.putUInt("flush_ms", appSettings.sdFlushIntervalMs);
    prefs.putBool("wifi", appSettings.wifiEnabled);
    prefs.putBool("ble", appSettings.bluetoothEnabled);
    prefs.putUInt("traccar_ms", appSettings.traccarIntervalMs);

    prefs.end();
    Serial.println("Settings: saved to NVS");
    return true;
}
