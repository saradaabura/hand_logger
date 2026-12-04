#include "ConfigMenu.h"
#include "AppSettings.h"
#include "Display.h"
#include "SDcard.h"
#include "WiFi_traccar.h"
#include "bluetooth.h"

namespace
{
enum MenuItem : uint8_t
{
    MENU_LOG_INTERVAL,
    MENU_SD_FLUSH_INTERVAL,
    MENU_WIFI,
    MENU_BLUETOOTH,
    MENU_TRACCAR_INTERVAL,
    MENU_COUNT
};

static bool menuOpen = false;
static bool editing = false;
static uint8_t selected = 0;
static AppSettings editBackup;

static const char* labels[MENU_COUNT] =
{
    "ログ(s)",
    "SD保存(s)",
    "Wi-Fi",
    "Bluetooth",
    "Traccar(s)"
};

static void applySettings()
{
    SDCard_setIntervals(
        appSettings.logIntervalMs,
        appSettings.sdFlushIntervalMs
    );

    WiFiTraccar_setEnabled(appSettings.wifiEnabled);
    Bluetooth_setEnabled(appSettings.bluetoothEnabled);
}

static void cycleValue(int direction)
{
    static const uint32_t logOptions[] = {1000, 2000, 5000, 10000, 30000};
    static const uint32_t flushOptions[] = {30000, 60000};
    static const uint32_t traccarOptions[] = {5000, 10000, 30000, 60000};

    auto cycle = [direction](uint32_t& value,
                             const uint32_t* options,
                             size_t count)
    {
        size_t index = 0;
        for (size_t i = 0; i < count; ++i)
        {
            if (options[i] == value)
            {
                index = i;
                break;
            }
        }

        if (direction > 0)
            index = (index + 1) % count;
        else
            index = (index + count - 1) % count;

        value = options[index];
    };

    switch (selected)
    {
        case MENU_LOG_INTERVAL:
            cycle(appSettings.logIntervalMs, logOptions,
                  sizeof(logOptions) / sizeof(logOptions[0]));
            break;

        case MENU_SD_FLUSH_INTERVAL:
            cycle(appSettings.sdFlushIntervalMs, flushOptions,
                  sizeof(flushOptions) / sizeof(flushOptions[0]));
            break;

        case MENU_WIFI:
            appSettings.wifiEnabled = !appSettings.wifiEnabled;
            break;

        case MENU_BLUETOOTH:
            appSettings.bluetoothEnabled = !appSettings.bluetoothEnabled;
            break;

        case MENU_TRACCAR_INTERVAL:
            cycle(appSettings.traccarIntervalMs, traccarOptions,
                  sizeof(traccarOptions) / sizeof(traccarOptions[0]));
            break;

        default:
            break;
    }
}

static void makeValueText(char values[MENU_COUNT][16])
{
    snprintf(values[MENU_LOG_INTERVAL], 16, "%lu s",
             (unsigned long)(appSettings.logIntervalMs / 1000));
    snprintf(values[MENU_SD_FLUSH_INTERVAL], 16, "%lu s",
             (unsigned long)(appSettings.sdFlushIntervalMs / 1000));
    snprintf(values[MENU_WIFI], 16, "%s", appSettings.wifiEnabled ? "ON" : "OFF");
    snprintf(values[MENU_BLUETOOTH], 16, "%s", appSettings.bluetoothEnabled ? "ON" : "OFF");
    snprintf(values[MENU_TRACCAR_INTERVAL], 16, "%lu s",
             (unsigned long)(appSettings.traccarIntervalMs / 1000));
}
}

void ConfigMenu_begin()
{
    menuOpen = false;
    editing = false;
    selected = 0;
}

bool ConfigMenu_isOpen()
{
    return menuOpen;
}

void ConfigMenu_open()
{
    menuOpen = true;
    editing = false;
    selected = 0;
}

void ConfigMenu_move(int direction)
{
    if (!menuOpen || direction == 0)
        return;

    if (editing)
    {
        cycleValue(direction);
        return;
    }

    if (direction < 0)
        selected = (selected + MENU_COUNT - 1) % MENU_COUNT;
    else
        selected = (selected + 1) % MENU_COUNT;
}

void ConfigMenu_select()
{
    if (!menuOpen)
        return;

    if (!editing)
    {
        editBackup = appSettings;
        editing = true;
        return;
    }

    // 編集確定。NVSへ保存して各モジュールへ即時反映する。
    Settings_save();
    applySettings();
    editing = false;
}

void ConfigMenu_back()
{
    if (!menuOpen)
        return;

    if (editing)
    {
        // 編集中に長押しした場合は変更を取り消す。
        appSettings = editBackup;
        editing = false;
        return;
    }

    menuOpen = false;
}

void ConfigMenu_draw()
{
    if (!menuOpen)
        return;

    char values[MENU_COUNT][16] = {};
    makeValueText(values);

    const char* valuePtrs[MENU_COUNT];
    for (uint8_t i = 0; i < MENU_COUNT; ++i)
        valuePtrs[i] = values[i];

    Display_drawConfigMenu(
        labels,
        valuePtrs,
        MENU_COUNT,
        selected,
        editing
    );
}
