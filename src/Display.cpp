#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <misakiUTF16.h>
#include <math.h>
#include <stdio.h>
#include "Display.h"

class LGFX : public lgfx::LGFX_Device
{
    lgfx::Panel_SSD1306 _panel_instance;
    lgfx::Bus_I2C _bus_instance;

public:
    LGFX()
    {
        auto cfg_bus = _bus_instance.config();
        cfg_bus.i2c_port = 0;
        cfg_bus.freq_write = 400000;
        cfg_bus.freq_read = 400000;
        cfg_bus.pin_sda = 5;
        cfg_bus.pin_scl = 6;
        cfg_bus.i2c_addr = 0x3C;
        _bus_instance.config(cfg_bus);
        _panel_instance.setBus(&_bus_instance);

        auto cfg_panel = _panel_instance.config();
        cfg_panel.pin_rst = -1;
        cfg_panel.panel_width = 128;
        cfg_panel.panel_height = 64;
        cfg_panel.offset_x = 0;
        cfg_panel.offset_y = 0;
        cfg_panel.offset_rotation = 2;
        _panel_instance.config(cfg_panel);
        setPanel(&_panel_instance);
    }
};

namespace
{
LGFX display;
LGFX_Sprite canvas(&display);
bool displayReady = false;

uint8_t mputc(uint8_t x, uint8_t y, uint16_t code)
{
    int16_t pos = findcode(code);
    if (pos < 0) return 0;

    uint8_t width = isZenkaku(code) ? 8 : 4;
    const uint8_t* font = getFontTableAddress() + pos * 7;

    for (uint8_t row = 0; row < 7; row++)
    {
        uint8_t bits = font[row];
        for (uint8_t col = 0; col < width; col++)
        {
            if (bits & (0x80 >> col))
                canvas.drawPixel(x + col, y + row, TFT_WHITE);
        }
    }
    return width;
}

void mprint(uint8_t x, uint8_t y, const char* str)
{
    uint16_t utf16;
    int8_t len;

    while (true)
    {
        len = charUTF8toUTF16(&utf16, str);
        if (!len) break;

        uint8_t width = mputc(x, y, utf16);
        if (!width) break;

        x += width;
        if (x >= 120)
        {
            x = 0;
            y += 8;
        }
        str += len;
        if (!*str) break;
    }
}

bool Sat_isTracked(const SatInfo& sat, uint32_t now)
{
    return sat.trackedAt != 0 && (now - sat.trackedAt) <= 2000;
}

bool Track_getPoint(const DisplayData& data, int index, double& lat, double& lon)
{
    if (index < data.trackCount && data.trackPoints)
    {
        lat = data.trackPoints[index].lat * 1e-6;
        lon = data.trackPoints[index].lon * 1e-6;
        return true;
    }

    if (index == data.trackCount && data.navFresh)
    {
        lat = data.navLat;
        lon = data.navLon;
        return true;
    }
    return false;
}

void UI_drawPageIndicator(const DisplayData& data)
{
    char buf[8];
    snprintf(buf, sizeof(buf), "%d/%d", (int)data.mode + 1, (int)UI_MODE_COUNT);
    mprint(104, 56, buf);
}

void UI_drawInfo(const DisplayData& data)
{
    if (data.rmcAvailable)
    {
        if (data.gsaAvailable)
        {
            mprint(0, 0, "ステータス:");
            if (data.fixStatus == "3")
                mprint(48, 0, "3D捕捉中");
            else if (data.fixStatus == "2")
                mprint(48, 0, "2D捕捉中");
            else if (data.fixSelect == "1")
                mprint(48, 0, "No Fix");
        }

        mprint(0, 8, "イド:");
        mprint(24, 8, data.latitude.substring(0, 13).c_str());
        mprint(0, 16, "ケイド:");
        mprint(32, 16, data.longitude.substring(0, 12).c_str());
        mprint(0, 24, "ソクド(km/h):");

        float kmh = data.speedOverGround.toFloat() * 1.852f;
        String speed = String(kmh, 1);
        mprint(56, 24, speed.c_str());
        mprint(0, 32, "ホウイ:");
        mprint(32, 32, data.courseOverGround.c_str());
        mprint(0, 40, "エイセイ:");
        String using_satellites = String(data.using_satellite);
        String view_satellites = String(data.view_satellites);
        mprint(40, 40, (using_satellites + String("/") + view_satellites).c_str());

        if (data.datetimeValid)
        {
            mprint(0, 48, "ジコク:");
            mprint(32, 48, data.localDateTime.c_str());
        }
    }
    else
    {
        mprint(0, 0, "受信機が接続されていません");
        mprint(0, 8, "接続してください。");
    }
}

void UI_drawCompass(const DisplayData& data)
{
    static const char dirs[4] = {'N', 'E', 'S', 'W'};
    static const char* const dir8[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};

    const int cx = 26, cy = 30, r = 23;
    float heading = data.navCourseValid ? data.navCourse : 0.0f;

    canvas.drawCircle(cx, cy, r, TFT_WHITE);
    for (int i = 1; i < 8; i += 2)
    {
        float a = (i * 45.0f - heading) * DEG_TO_RAD;
        float s = sinf(a), c = cosf(a);
        canvas.drawLine(
            cx + (int)lroundf(s * (r - 3)), cy - (int)lroundf(c * (r - 3)),
            cx + (int)lroundf(s * r), cy - (int)lroundf(c * r), TFT_WHITE);
    }

    for (int i = 0; i < 4; i++)
    {
        float a = (i * 90.0f - heading) * DEG_TO_RAD;
        int x = cx + (int)lroundf(sinf(a) * (r - 8));
        int y = cy - (int)lroundf(cosf(a) * (r - 8));
        mputc(x - 2, y - 3, dirs[i]);
    }

    canvas.fillTriangle(cx - 3, 0, cx + 3, 0, cx, 5, TFT_WHITE);
    canvas.fillCircle(cx, cy, 1, TFT_WHITE);

    char buf[24];
    mprint(56, 0, "ソクド(km/h)");
    if (data.navFresh)
    {
        if (data.navSpeedKmh < 10.0f)
            snprintf(buf, sizeof(buf), "%.1f", data.navSpeedKmh);
        else
            snprintf(buf, sizeof(buf), "%.0f", data.navSpeedKmh);
    }
    else
        snprintf(buf, sizeof(buf), "--");

    canvas.setTextSize(3);
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(56, 10);
    canvas.print(buf);
    canvas.setTextSize(1);

    mprint(56, 36, "ホウイ:");
    if (data.navCourseValid)
    {
        int deg = (int)lroundf(heading) % 360;
        int idx = ((int)((deg + 22.5f) / 45.0f)) % 8;
        snprintf(buf, sizeof(buf), "%d%s", deg, dir8[idx]);
    }
    else
        snprintf(buf, sizeof(buf), "---");
    mprint(84, 36, buf);

    mprint(56, 45, "オド:");
    double km = data.odoMeters / 1000.0;
    if (km < 100.0)
        snprintf(buf, sizeof(buf), "%.2fkm", km);
    else
        snprintf(buf, sizeof(buf), "%.1fkm", km);
    mprint(76, 45, buf);
}

void UI_drawTrack(const DisplayData& data)
{
    mputc(122, 0, 'N');
    int total = data.trackCount + (data.navFresh ? 1 : 0);
    if (total < 2)
    {
        mprint(0, 24, "キセキ:ナシ");
        return;
    }

    double lat0, lon0;
    if (!Track_getPoint(data, 0, lat0, lon0)) return;

    const double kx = 111320.0 * cos(lat0 * DEG_TO_RAD);
    const double ky = 110574.0;
    double minX = 1e18, maxX = -1e18, minY = 1e18, maxY = -1e18;

    for (int i = 0; i < total; i++)
    {
        double lat, lon;
        if (!Track_getPoint(data, i, lat, lon)) continue;
        double x = (lon - lon0) * kx;
        double y = (lat - lat0) * ky;
        if (x < minX) minX = x;
        if (x > maxX) maxX = x;
        if (y < minY) minY = y;
        if (y > maxY) maxY = y;
    }

    const double areaL = 2, areaT = 2, areaW = 116, areaH = 50;
    double spanX = fmax(maxX - minX, 30.0);
    double spanY = fmax(maxY - minY, 30.0);
    double scale = fmin(areaW / spanX, areaH / spanY);
    double ox = areaL + (areaW - (maxX - minX) * scale) / 2.0;
    double oy = areaT + (areaH - (maxY - minY) * scale) / 2.0;

    int px = 0, py = 0;
    for (int i = 0; i < total; i++)
    {
        double lat, lon;
        if (!Track_getPoint(data, i, lat, lon)) continue;
        double x = (lon - lon0) * kx;
        double y = (lat - lat0) * ky;
        int sx = (int)lround(ox + (x - minX) * scale);
        int sy = (int)lround(oy + (maxY - y) * scale);
        if (i == 0)
            canvas.drawRect(sx - 2, sy - 2, 5, 5, TFT_WHITE);
        else
            canvas.drawLine(px, py, sx, sy, TFT_WHITE);
        px = sx;
        py = sy;
    }
    if (data.navFresh)
        canvas.fillCircle(px, py, 2, TFT_WHITE);
}

void Sky_drawMarker(int sys, int x, int y, bool tracked)
{
    switch (sys)
    {
        case SYS_GPS:
            if (tracked) canvas.fillCircle(x, y, 2, TFT_WHITE);
            else canvas.drawCircle(x, y, 2, TFT_WHITE);
            break;
        case SYS_GLONASS:
            if (tracked) canvas.fillRect(x - 2, y - 2, 5, 5, TFT_WHITE);
            else canvas.drawRect(x - 2, y - 2, 5, 5, TFT_WHITE);
            break;
        case SYS_GALILEO:
            if (tracked) canvas.fillTriangle(x, y - 3, x - 3, y + 2, x + 3, y + 2, TFT_WHITE);
            else canvas.drawTriangle(x, y - 3, x - 3, y + 2, x + 3, y + 2, TFT_WHITE);
            break;
        case SYS_BEIDOU:
            if (tracked)
            {
                canvas.fillTriangle(x, y - 3, x - 3, y, x + 3, y, TFT_WHITE);
                canvas.fillTriangle(x, y + 3, x - 3, y, x + 3, y, TFT_WHITE);
            }
            else
            {
                canvas.drawLine(x, y - 3, x + 3, y, TFT_WHITE);
                canvas.drawLine(x + 3, y, x, y + 3, TFT_WHITE);
                canvas.drawLine(x, y + 3, x - 3, y, TFT_WHITE);
                canvas.drawLine(x - 3, y, x, y - 3, TFT_WHITE);
            }
            break;
        default:
            if (tracked)
            {
                canvas.drawLine(x - 3, y, x + 3, y, TFT_WHITE);
                canvas.drawLine(x, y - 3, x, y + 3, TFT_WHITE);
            }
            else
            {
                canvas.drawLine(x - 2, y - 2, x + 2, y + 2, TFT_WHITE);
                canvas.drawLine(x - 2, y + 2, x + 2, y - 2, TFT_WHITE);
            }
            break;
    }
}

void UI_drawSky(const DisplayData& data)
{
    static const char* const names[SYS_COUNT] = {"GPS", "GLO", "GAL", "BDS", "QZS"};
    const int cx = 28, cy = 30, radius = 23;
    canvas.drawCircle(cx, cy, radius, TFT_WHITE);
    canvas.drawCircle(cx, cy, radius / 2, TFT_WHITE);
    canvas.drawFastHLine(cx - 2, cy, 5, TFT_WHITE);
    canvas.drawFastVLine(cx, cy - 2, 5, TFT_WHITE);
    mputc(cx - 2, 0, 'N');

    uint32_t now = millis();
    int visible[SYS_COUNT] = {0};
    int tracked[SYS_COUNT] = {0};

    for (int i = 0; i < data.satelliteCount; i++)
    {
        const SatInfo& sat = data.satellites[i];
        if (!sat.active || (now - sat.seen) > 4000 || sat.sys >= SYS_COUNT)
            continue;

        bool isTracked = Sat_isTracked(sat, now);
        visible[sat.sys]++;
        if (isTracked) tracked[sat.sys]++;
        if (sat.elev < 0 || sat.elev > 90 || sat.azim < 0)
            continue;

        float r = radius * (90 - sat.elev) / 90.0f;
        float a = sat.azim * DEG_TO_RAD;
        int x = cx + (int)lroundf(r * sinf(a));
        int y = cy - (int)lroundf(r * cosf(a));
        Sky_drawMarker(sat.sys, x, y, isTracked);
    }

    char buf[16];
    int row = 0, totalVisible = 0, totalTracked = 0;
    for (int sys = 0; sys < SYS_COUNT; sys++)
    {
        totalVisible += visible[sys];
        totalTracked += tracked[sys];
        if (visible[sys] == 0) continue;
        int y = row * 9;
        Sky_drawMarker(sys, 66, y + 3, true);
        snprintf(buf, sizeof(buf), "%s:%d/%d", names[sys], tracked[sys], visible[sys]);
        mprint(74, y, buf);
        row++;
    }

    mprint(62, 46, "エイセイ:");
    snprintf(buf, sizeof(buf), "%d/%d", totalTracked, totalVisible);
    mprint(98, 46, buf);
}

void UI_drawEnv(const DisplayData& data)
{
    char buf[32];

    mprint(0, 0, "カンキョウ/ホスウ");
    canvas.drawFastHLine(0, 9, 128, TFT_WHITE);

    mprint(0, 13, "オンド:");
    if (data.envValid)
        snprintf(buf, sizeof(buf), "%.1f C", data.tempC);
    else
        snprintf(buf, sizeof(buf), "--.- C");
    mprint(44, 13, buf);

    mprint(0, 23, "シツド:");
    if (data.envValid)
        snprintf(buf, sizeof(buf), "%.1f %%", data.humPct);
    else
        snprintf(buf, sizeof(buf), "--.- %%");
    mprint(44, 23, buf);

    mprint(0, 33, "フカイ:");
    if (data.envValid)
    {
        float di = 0.81f * data.tempC +
                   0.01f * data.humPct * (0.99f * data.tempC - 14.3f) +
                   46.3f;
        const char* level = "";
        if (di < 65.0f) level = "カイテキ";
        else if (di < 75.0f) level = "フツウ";
        else if (di < 80.0f) level = "アツイ";
        else level = "キケン";
        snprintf(buf, sizeof(buf), "%.0f %s", di, level);
    }
    else
    {
        snprintf(buf, sizeof(buf), "--");
    }
    mprint(44, 33, buf);

    mprint(0, 44, "ホスウ:");
    snprintf(buf, sizeof(buf), "%u", (unsigned)data.stepCount);
    mprint(44, 44, buf);

    mprint(76, 44, "バッファ:");
    snprintf(buf, sizeof(buf), "%lu", (unsigned long)data.traccarQueued);
    mprint(102, 44, buf);
}
}

bool Display_begin()
{
    if (!display.init()) return false;
    canvas.setColorDepth(16);
    if (canvas.createSprite(128, 64) == nullptr) return false;
    displayReady = true;
    return true;
}

void Display_showMessage(const char* line1, const char* line2)
{
    if (!displayReady) return;
    canvas.fillScreen(TFT_BLACK);
    canvas.setTextSize(1);
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(0, 0);
    if (line1) canvas.println(line1);
    if (line2)
    {
        canvas.setCursor(0, 20);
        canvas.println(line2);
    }
    canvas.pushSprite(0, 0);
}

void Display_draw(const DisplayData& data)
{
    if (!displayReady) return;
    canvas.fillScreen(TFT_BLACK);

    switch (data.mode)
    {
        case UI_MODE_COMPASS: UI_drawCompass(data); break;
        case UI_MODE_TRACK: UI_drawTrack(data); break;
        case UI_MODE_SKY: UI_drawSky(data); break;
        case UI_MODE_ENV: UI_drawEnv(data); break;
        default: UI_drawInfo(data); break;
    }

    mprint(0, 56, data.statusText.c_str());
    mprint(72, 56, data.wifistatusText.c_str());
    UI_drawPageIndicator(data);
    canvas.pushSprite(0, 0);
}


void Display_drawConfigMenu(const char* const* labels,
                            const char* const* values,
                            uint8_t count,
                            uint8_t selected,
                            bool editing)
{
    if (!displayReady) return;

    canvas.fillScreen(TFT_BLACK);
    mprint(0, 0, editing ? "設定編集" : "設定メニュー");

    // 4行だけ表示し、選択位置に合わせてスクロールする。
    uint8_t start = (selected >= 4) ? (selected - 3) : 0;

    for (uint8_t row = 0; row < 4; ++row)
    {
        uint8_t index = start + row;
        if (index >= count) break;

        uint8_t y = 12 + row * 11;
        if (index == selected)
            mprint(0, y, editing ? "*" : ">");

        mprint(9, y, labels[index]);
        mprint(88, y, values[index]);
    }

    mprint(0, 57, editing ? "S1:OK S2/3:CHANGE" : "S1:EDIT S2/3:MOVE");
    canvas.pushSprite(0, 0);
}

void Display_setPowerSave(bool enable)
{
    if (enable)
    {
        display.powerSaveOn();
    }
    else
    {
        display.powerSaveOff();
    }
}