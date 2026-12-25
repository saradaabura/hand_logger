#pragma once
#include <Arduino.h>

enum UiMode : uint8_t
{
    UI_MODE_INFO,
    UI_MODE_COMPASS,
    UI_MODE_TRACK,
    UI_MODE_SKY,
    UI_MODE_ENV,
    UI_MODE_COUNT
};

enum SatSys : uint8_t
{
    SYS_GPS,
    SYS_GLONASS,
    SYS_GALILEO,
    SYS_BEIDOU,
    SYS_QZSS,
    SYS_COUNT
};

struct TrackPt
{
    int32_t lat;
    int32_t lon;
};

struct SatInfo
{
    bool active;
    uint8_t sys;
    uint8_t prn;
    int16_t elev;
    int16_t azim;
    uint32_t seen;
    uint32_t trackedAt;
};

struct DisplayData
{
    UiMode mode = UI_MODE_INFO;

    bool rmcAvailable = false;
    String latitude;
    String longitude;
    String speedOverGround;
    String courseOverGround;
    String localDateTime;
    bool datetimeValid = false;
    bool gsaAvailable = false;
    String fixStatus;
    String fixSelect;
    int using_satellite = 0;
    int view_satellites = 0;

    bool navFresh = false;
    double navLat = 0;
    double navLon = 0;
    float navSpeedKmh = 0;
    float navCourse = 0;
    bool navCourseValid = false;
    double odoMeters = 0;

    bool envValid = false;
    float tempC = 0.0f;
    float humPct = 0.0f;
    uint16_t stepCount = 0;
    uint32_t traccarQueued = 0;

    const TrackPt* trackPoints = nullptr;
    int trackCount = 0;
    const SatInfo* satellites = nullptr;
    int satelliteCount = 0;

    String statusText;
    String wifistatusText;
};

bool Display_begin();
void Display_showMessage(const char* line1, const char* line2 = nullptr);
void Display_draw(const DisplayData& data);


// コンフィグメニュー用描画
void Display_drawConfigMenu(const char* const* labels,
                            const char* const* values,
                            uint8_t count,
                            uint8_t selected,
                            bool editing);

void Display_powerSave(bool enable);