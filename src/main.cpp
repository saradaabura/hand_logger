#include <Arduino.h>
#include <Wire.h>
#include <LovyanGFX.hpp>
#include <misakiUTF16.h>
#include <Adafruit_MCP23X17.h>
#include <SparkFun_LSM6DSV16X.h>
#include <pygps2.h>
#include "bluetooth.h"
#include "SDCard.h"
#include <math.h>
#include <string>

HardwareSerial gpsuart(1);

static const int RXPin = D7;
static const int TXPin = D6;
static const uint32_t GPSBaud = 115200;

class LGFX : public lgfx::LGFX_Device
{
    lgfx::Panel_SSD1306 _panel_instance;
    lgfx::Bus_I2C       _bus_instance;

public:

    LGFX(void)
    {
        auto cfg_bus = _bus_instance.config();

        cfg_bus.i2c_port   = 0;
        cfg_bus.freq_write = 400000;
        cfg_bus.freq_read  = 400000;
        cfg_bus.pin_sda    = 5;
        cfg_bus.pin_scl    = 6;
        cfg_bus.i2c_addr   = 0x3C;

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

LGFX display;
static LGFX_Sprite canvas(&display);

Adafruit_MCP23X17 mcp;

SparkFun_LSM6DSV16X lsm6ds;

sfe_lsm_data_t accelData;
sfe_lsm_data_t gyroData;

static String line;

pygps2 gps(
    true,
    true,
    true,
    true,
    true,
    true,
    "GGA"
);

static bool gpsValid = false;
static String gpsFields;

uint8_t mputc(uint8_t x, uint8_t y, uint16_t code)
{
    int16_t pos = findcode(code);

    if (pos < 0)
        return 0;

    uint8_t width = isZenkaku(code) ? 8 : 4;

    const uint8_t* font =
        getFontTableAddress() + pos * 7;

    for (uint8_t row = 0; row < 7; row++)
    {
        uint8_t bits = font[row];

        for (uint8_t col = 0; col < width; col++)
        {
            if (bits & (0x80 >> col))
            {
                canvas.drawPixel(
                    x + col,
                    y + row,
                    TFT_WHITE
                );
            }
        }
    }

    return width;
}

void mprint(uint8_t x, uint8_t y, const char* str)
{
    uint16_t utf16;
    int8_t len;
    uint8_t width;

    while (1)
    {
        len = charUTF8toUTF16(&utf16, str);

        if (!len)
            break;

        width = mputc(x, y, utf16);

        if (!width)
            break;

        x += width;

        if (x >= 120)
        {
            x = 0;
            y += 8;
        }

        str += len;

        if (!*str)
            break;
    }
}

static String buildGpsFields()
{
    String datetime =
        gps.RMC.local_datetime;

    String latitude =
        gps.RMC.latitude;

    String longitude =
        gps.RMC.longitude;

    String altitude = gps.GGA
        ? String(gps.GGA.altitude)
        : "";

    float kmh =
        gps.RMC.speed_over_ground.toFloat() * 1.852;

    String speed = String(kmh, 2);

    String course =
        gps.RMC.course_over_ground;

    String satellites =
        String(gps.GSV.num_satellites);

    return datetime + "," +
           latitude + "," +
           longitude + "," +
           altitude + "," +
           speed + "," +
           course + "," +
           satellites;
}

#define MCP_PIN_MODE_KEY  0   // GPA0
#define MCP_PIN_REC_SW    3   // GPA3

static const uint32_t KEY_LONG_PRESS_MS = 1500;

enum UiMode : uint8_t
{
    UI_MODE_INFO,      // GPS情報(従来の表示)
    UI_MODE_COMPASS,   // コンパス・オドメータ・スピードメータ
    UI_MODE_TRACK,     // 軌跡
    UI_MODE_SKY,       // 衛星スカイビュー
    UI_MODE_COUNT
};

static UiMode uiMode      = UI_MODE_INFO;
static bool   recSwitchOn = false;   // 記録スイッチ(チャタリング除去後)

static void UI_onShortPress();
static void UI_onLongPress();

static void Input_poll()
{
    static uint32_t lastPoll    = 0;
    static uint8_t  prevPort    = (1 << MCP_PIN_MODE_KEY);
    static uint8_t  stableBits  = (1 << MCP_PIN_MODE_KEY);   // キーは離している状態から開始
    static bool     keyDown     = false;
    static bool     keyLongDone = false;
    static uint32_t keyDownAt   = 0;

    if (millis() - lastPoll < 20)
        return;

    lastPoll = millis();

    uint8_t port  = mcp.readGPIOA();
    uint8_t agree = (uint8_t)~(port ^ prevPort);

    prevPort   = port;
    stableBits = (uint8_t)((stableBits & ~agree) | (port & agree));

    recSwitchOn = (stableBits >> MCP_PIN_REC_SW) & 1;

    bool pressed = !((stableBits >> MCP_PIN_MODE_KEY) & 1);

    if (pressed && !keyDown)
    {
        keyDown     = true;
        keyLongDone = false;
        keyDownAt   = millis();
    }
    else if (!pressed && keyDown)
    {
        keyDown = false;

        if (!keyLongDone)
            UI_onShortPress();
    }

    if (keyDown && !keyLongDone &&
        millis() - keyDownAt >= KEY_LONG_PRESS_MS)
    {
        keyLongDone = true;
        UI_onLongPress();
    }
}

static const float MOVING_SPEED_KMH = 2.0f;   // これ未満は停止扱い(GPSのふらつき対策)

static bool     navValid       = false;
static double   navLat         = 0;
static double   navLon         = 0;
static float    navSpeedKmh    = 0;
static float    navCourse      = 0;       // 最後に有効だった進行方位(度)
static bool     navCourseValid = false;
static uint32_t navLastMs      = 0;

static bool Nav_isFresh()
{
    return navValid && (millis() - navLastMs < 3000);
}

static double Nav_distM(double lat1, double lon1, double lat2, double lon2)
{
    double latm = (lat1 + lat2) * 0.5 * DEG_TO_RAD;
    double dy   = (lat2 - lat1) * 110574.0;
    double dx   = (lon2 - lon1) * 111320.0 * cos(latm);

    return sqrt(dx * dx + dy * dy);
}

static double navPrevLat   = 0;
static double navPrevLon   = 0;
static bool   navPrevValid = false;
static double odoMeters    = 0;

#define TRACK_MAX 256

struct TrackPt
{
    int32_t lat;   // 1e-6度
    int32_t lon;
};

static TrackPt trackPts[TRACK_MAX];
static int     trackCount   = 0;
static float   trackMinDist = 5.0f;   // 点を追加する最小間隔[m]

static void Track_clear()
{
    trackCount   = 0;
    trackMinDist = 5.0f;
}

static void Track_add()
{
    if (trackCount > 0)
    {
        if (navSpeedKmh < MOVING_SPEED_KMH)
            return;

        const TrackPt& last = trackPts[trackCount - 1];

        double d = Nav_distM(
            last.lat * 1e-6, last.lon * 1e-6,
            navLat, navLon
        );

        if (d < trackMinDist)
            return;
    }

    if (trackCount >= TRACK_MAX)
    {
        int w = 0;

        for (int i = 0; i < trackCount; i += 2)
            trackPts[w++] = trackPts[i];

        trackCount    = w;
        trackMinDist *= 2.0f;
    }

    TrackPt p;
    p.lat = (int32_t)lround(navLat * 1e6);
    p.lon = (int32_t)lround(navLon * 1e6);

    trackPts[trackCount++] = p;
}

static void Nav_onFix()
{
    if (navPrevValid && navSpeedKmh >= MOVING_SPEED_KMH)
    {
        double d = Nav_distM(navPrevLat, navPrevLon, navLat, navLon);

        if (d < 500.0)
            odoMeters += d;
    }

    navPrevLat   = navLat;
    navPrevLon   = navLon;
    navPrevValid = true;

    Track_add();
}

enum SatSys : uint8_t
{
    SYS_GPS,
    SYS_GLONASS,
    SYS_GALILEO,
    SYS_BEIDOU,
    SYS_QZSS,
    SYS_COUNT
};

struct SatInfo
{
    bool     active;
    uint8_t  sys;
    uint8_t  prn;
    int16_t  elev;        // 仰角(度)。不明は-1
    int16_t  azim;        // 方位角(度)。不明は-1
    uint32_t seen;        // 最後にGSVで見えた時刻
    uint32_t trackedAt;   // 最後にSNR>0を受信した時刻(0=未捕捉)
};

#define MAX_SATS 64

static const uint32_t SAT_TIMEOUT_MS = 4000;   // これだけ更新がなければ見えなくなったとみなす
static const uint32_t SAT_TRACK_MS   = 2000;   // SNR>0を受信してからこの間は「捕捉中」

static SatInfo sats[MAX_SATS];

static bool Sat_isTracked(const SatInfo& s, uint32_t now)
{
    return s.trackedAt != 0 && (now - s.trackedAt) <= SAT_TRACK_MS;
}

static void Sat_update(uint8_t sys, uint8_t prn, int elev, int azim, int snr)
{
    uint32_t now  = millis();
    int      free = -1;

    for (int i = 0; i < MAX_SATS; i++)
    {
        SatInfo& s = sats[i];

        if (s.active && (now - s.seen) > SAT_TIMEOUT_MS)
            s.active = false;

        if (s.active && s.sys == sys && s.prn == prn)
        {
            s.elev = elev;
            s.azim = azim;
            s.seen = now;

            if (snr > 0)
                s.trackedAt = now;

            return;
        }

        if (!s.active && free < 0)
            free = i;
    }

    if (free >= 0)
    {
        SatInfo& s = sats[free];

        s.active    = true;
        s.sys       = sys;
        s.prn       = prn;
        s.elev      = elev;
        s.azim      = azim;
        s.seen      = now;
        s.trackedAt = (snr > 0) ? now : 0;
    }
}

static void Nav_updateFromPygps2()
{
    navLastMs = millis();

    if (!gps.RMC || gps.RMC.status != "A")
    {
        navValid = false;
        navPrevValid = false;
        return;
    }

    double lat = gps.RMC.latitude.toDouble();
    double lon = gps.RMC.longitude.toDouble();
    float speedKmh = gps.RMC.speed_over_ground.toFloat() * 1.852f;

    if (!isfinite(lat) || !isfinite(lon) || !isfinite(speedKmh))
    {
        navValid = false;
        navPrevValid = false;
        return;
    }

    navLat = lat;
    navLon = lon;
    navSpeedKmh = speedKmh;

    if (gps.RMC.course_over_ground.length() > 0 &&
        navSpeedKmh >= MOVING_SPEED_KMH)
    {
        navCourse = gps.RMC.course_over_ground.toFloat();
        navCourseValid = true;
    }

    navValid = true;
    Nav_onFix();
}

static int Sat_typeToSys(const String& type)
{
    if (type == "GP") return SYS_GPS;
    if (type == "GL") return SYS_GLONASS;
    if (type == "GA") return SYS_GALILEO;
    if (type == "GB" || type == "BD") return SYS_BEIDOU;
    if (type == "GQ" || type == "QZS") return SYS_QZSS;
    return -1;
}

static void Sat_updateFromPygps2(const String& sentence)
{
    GSVSentence parsed = gps.parse_gsv(sentence);

    if (!parsed || parsed.message_num != parsed.num_messages || !gps.GSV)
        return;

    for (const SatelliteInfo& sat : gps.GSV.satellites_info)
    {
        int sys = Sat_typeToSys(sat.type);
        long prn = sat.prn.toInt();

        if (sys < 0 || prn <= 0 || prn > 255)
            continue;

        int elev = sat.elevation.length() ? sat.elevation.toInt() : -1;
        int azim = sat.azimuth.length() ? sat.azimuth.toInt() : -1;
        int snr = 0;

        for (double value : sat.snr)
        {
            int current = (int)value;
            if (current > snr)
                snr = current;
        }

        Sat_update((uint8_t)sys, (uint8_t)prn, elev, azim, snr);
    }
}

static void UI_onShortPress()
{
    uiMode = (UiMode)((uiMode + 1) % UI_MODE_COUNT);
}

static void UI_onLongPress()
{
    if (uiMode == UI_MODE_COMPASS)
        odoMeters = 0;
    else if (uiMode == UI_MODE_TRACK)
        Track_clear();
}

static void UI_drawPageIndicator()
{
    char buf[8];

    snprintf(buf, sizeof(buf), "%d/%d", (int)uiMode + 1, (int)UI_MODE_COUNT);

    mprint(104, 56, buf);
}

static void UI_drawInfo()
{
    if (gps.RMC)
    {
        if (gps.GSA)
        {
            mprint(0, 0, "ステータス:");
            if (gps.GSA.fix_status == "3"){
                mprint(48, 0, "3D捕捉中");
            } else if(gps.GSA.fix_status == "2"){
                mprint(48, 0, "2D捕捉中");
            } else if(gps.GSA.fix_select == "1"){
                mprint(48, 0, "No Fix");
            }

        };
        mprint(0, 8, "イド:");

        mprint(
            24,
            8,
            gps.RMC.latitude.substring(0, 13).c_str()
        );

        mprint(0, 16, "ケイド:");

        mprint(
            32,
            16,
            gps.RMC.longitude.substring(0, 12).c_str()
        );

        mprint(0, 24, "ソクド(km/h):");

        float kmh =
            gps.RMC.speed_over_ground.toFloat() * 1.852;

        String str_kmh = String(kmh, 1);

        mprint(56, 24, str_kmh.c_str());

        mprint(0, 32, "ホウイ:");

        mprint(
            32,
            32,
            gps.RMC.course_over_ground.c_str()
        );

        mprint(0, 40, "エイセイ:");

        std::string str =
            std::to_string(gps.GSV.num_satellites);

        mprint(40, 40, str.c_str());

        if (gps.RMC.datetime_valid)
        {
            mprint(0, 48, "ジコク:");

            mprint(
                32,
                48,
                gps.RMC.local_datetime.c_str()
            );
        }
    }
    else{
        mprint(0, 0, "受信機が接続されていません");
        mprint(0, 8, "接続してください。");
    }
}

static void UI_drawCompass()
{
    static const char dirs[4] = { 'N', 'E', 'S', 'W' };
    static const char* const dir8[8] =
        { "N", "NE", "E", "SE", "S", "SW", "W", "NW" };

    const int cx = 26;
    const int cy = 30;
    const int r  = 23;

    bool  fresh   = Nav_isFresh();
    float heading = navCourseValid ? navCourse : 0.0f;

    canvas.drawCircle(cx, cy, r, TFT_WHITE);

    for (int i = 1; i < 8; i += 2)
    {
        float a = (i * 45.0f - heading) * DEG_TO_RAD;
        float s = sinf(a);
        float c = cosf(a);

        canvas.drawLine(
            cx + (int)lroundf(s * (r - 3)), cy - (int)lroundf(c * (r - 3)),
            cx + (int)lroundf(s * r),       cy - (int)lroundf(c * r),
            TFT_WHITE
        );
    }

    for (int i = 0; i < 4; i++)
    {
        float a = (i * 90.0f - heading) * DEG_TO_RAD;
        int   x = cx + (int)lroundf(sinf(a) * (r - 8));
        int   y = cy - (int)lroundf(cosf(a) * (r - 8));

        mputc(x - 2, y - 3, dirs[i]);
    }

    canvas.fillTriangle(cx - 3, 0, cx + 3, 0, cx, 5, TFT_WHITE);
    canvas.fillCircle(cx, cy, 1, TFT_WHITE);

    char buf[24];

    mprint(56, 0, "ソクド(km/h)");

    if (fresh)
    {
        if (navSpeedKmh < 10.0f)
            snprintf(buf, sizeof(buf), "%.1f", navSpeedKmh);
        else
            snprintf(buf, sizeof(buf), "%.0f", navSpeedKmh);
    }
    else
    {
        snprintf(buf, sizeof(buf), "--");
    }

    canvas.setTextSize(3);
    canvas.setTextColor(TFT_WHITE);
    canvas.setCursor(56, 10);
    canvas.print(buf);
    canvas.setTextSize(1);

    mprint(56, 36, "ホウイ:");

    if (navCourseValid)
    {
        int deg = (int)lroundf(heading) % 360;
        int idx = ((int)((deg + 22.5f) / 45.0f)) % 8;

        snprintf(buf, sizeof(buf), "%d%s", deg, dir8[idx]);
    }
    else
    {
        snprintf(buf, sizeof(buf), "---");
    }

    mprint(84, 36, buf);

    mprint(56, 45, "オド:");

    double km = odoMeters / 1000.0;

    if (km < 100.0)
        snprintf(buf, sizeof(buf), "%.2fkm", km);
    else
        snprintf(buf, sizeof(buf), "%.1fkm", km);

    mprint(76, 45, buf);
}

static bool Track_getPoint(int i, double& lat, double& lon)
{
    if (i < trackCount)
    {
        lat = trackPts[i].lat * 1e-6;
        lon = trackPts[i].lon * 1e-6;
        return true;
    }

    if (i == trackCount && Nav_isFresh())
    {
        lat = navLat;
        lon = navLon;
        return true;
    }

    return false;
}

static void UI_drawTrack()
{
    mputc(122, 0, 'N');

    int total = trackCount + (Nav_isFresh() ? 1 : 0);

    if (total < 2)
    {
        mprint(0, 24, "キセキ:ナシ");
        return;
    }

    double lat0, lon0;

    Track_getPoint(0, lat0, lon0);

    const double kx = 111320.0 * cos(lat0 * DEG_TO_RAD);
    const double ky = 110574.0;

    double minX = 1e18, maxX = -1e18, minY = 1e18, maxY = -1e18;

    for (int i = 0; i < total; i++)
    {
        double la, lo;

        Track_getPoint(i, la, lo);

        double x = (lo - lon0) * kx;
        double y = (la - lat0) * ky;

        if (x < minX) minX = x;
        if (x > maxX) maxX = x;
        if (y < minY) minY = y;
        if (y > maxY) maxY = y;
    }

    const double AREA_L = 2, AREA_T = 2, AREA_W = 116, AREA_H = 50;

    double spanX = fmax(maxX - minX, 30.0);
    double spanY = fmax(maxY - minY, 30.0);

    double scale = fmin(AREA_W / spanX, AREA_H / spanY);

    double ox = AREA_L + (AREA_W - (maxX - minX) * scale) / 2.0;
    double oy = AREA_T + (AREA_H - (maxY - minY) * scale) / 2.0;

    int px = 0, py = 0;

    for (int i = 0; i < total; i++)
    {
        double la, lo;

        Track_getPoint(i, la, lo);

        double x = (lo - lon0) * kx;
        double y = (la - lat0) * ky;

        int sx = (int)lround(ox + (x - minX) * scale);
        int sy = (int)lround(oy + (maxY - y) * scale);

        if (i == 0)
            canvas.drawRect(sx - 2, sy - 2, 5, 5, TFT_WHITE);
        else
            canvas.drawLine(px, py, sx, sy, TFT_WHITE);

        px = sx;
        py = sy;
    }

    if (Nav_isFresh())
        canvas.fillCircle(px, py, 2, TFT_WHITE);
}

static void Sky_drawMarker(int sys, int x, int y, bool tracked)
{
    switch (sys)
    {
        case SYS_GPS:
            if (tracked) canvas.fillCircle(x, y, 2, TFT_WHITE);
            else         canvas.drawCircle(x, y, 2, TFT_WHITE);
            break;

        case SYS_GLONASS:
            if (tracked) canvas.fillRect(x - 2, y - 2, 5, 5, TFT_WHITE);
            else         canvas.drawRect(x - 2, y - 2, 5, 5, TFT_WHITE);
            break;

        case SYS_GALILEO:
            if (tracked) canvas.fillTriangle(x, y - 3, x - 3, y + 2, x + 3, y + 2, TFT_WHITE);
            else         canvas.drawTriangle(x, y - 3, x - 3, y + 2, x + 3, y + 2, TFT_WHITE);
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

        default:   // QZSS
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

static void UI_drawSky()
{
    static const char* const names[SYS_COUNT] =
        { "GPS", "GLO", "GAL", "BDS", "QZS" };

    const int cx = 28;
    const int cy = 30;
    const int R  = 23;

    canvas.drawCircle(cx, cy, R, TFT_WHITE);
    canvas.drawCircle(cx, cy, R / 2, TFT_WHITE);
    canvas.drawFastHLine(cx - 2, cy, 5, TFT_WHITE);
    canvas.drawFastVLine(cx, cy - 2, 5, TFT_WHITE);

    mputc(cx - 2, 0, 'N');

    uint32_t now = millis();

    int visible[SYS_COUNT] = { 0 };
    int tracked[SYS_COUNT] = { 0 };

    for (int i = 0; i < MAX_SATS; i++)
    {
        const SatInfo& s = sats[i];

        if (!s.active || (now - s.seen) > SAT_TIMEOUT_MS)
            continue;

        bool trk = Sat_isTracked(s, now);

        visible[s.sys]++;

        if (trk)
            tracked[s.sys]++;

        if (s.elev < 0 || s.elev > 90 || s.azim < 0)
            continue;

        float rr = R * (90 - s.elev) / 90.0f;
        float a  = s.azim * DEG_TO_RAD;

        int x = cx + (int)lroundf(rr * sinf(a));
        int y = cy - (int)lroundf(rr * cosf(a));

        Sky_drawMarker(s.sys, x, y, trk);
    }

    char buf[16];
    int  row = 0;
    int  totalVisible = 0;
    int  totalTracked = 0;

    for (int sys = 0; sys < SYS_COUNT; sys++)
    {
        totalVisible += visible[sys];
        totalTracked += tracked[sys];

        if (visible[sys] == 0)
            continue;

        int y = row * 9;

        Sky_drawMarker(sys, 66, y + 3, true);

        snprintf(buf, sizeof(buf), "%s:%d/%d",
                 names[sys], tracked[sys], visible[sys]);

        mprint(74, y, buf);

        row++;
    }

    mprint(62, 46, "エイセイ:");

    snprintf(buf, sizeof(buf), "%d/%d", totalTracked, totalVisible);

    mprint(98, 46, buf);
}

static void UI_drawScreen()
{
    switch (uiMode)
    {
        case UI_MODE_COMPASS: UI_drawCompass(); break;
        case UI_MODE_TRACK:   UI_drawTrack();   break;
        case UI_MODE_SKY:     UI_drawSky();     break;
        default:              UI_drawInfo();    break;
    }
}

void setup()
{
    Serial.begin(115200);

    delay(1000);

    Wire.begin(5, 6);

    Serial.println("LGFXを初期化中...");

    if (!display.init())
    {
        Serial.println("OLED初期化失敗");

        while (1)
        {
            delay(100);
        }
    }

    canvas.setColorDepth(16);

    if (canvas.createSprite(128, 64) == nullptr)
    {
        Serial.println("Sprite作成失敗");

        while (1)
        {
            delay(100);
        }
    }

    canvas.fillScreen(TFT_BLACK);

    canvas.setTextSize(1);

    canvas.setTextColor(TFT_WHITE);

    canvas.setCursor(0, 0);

    canvas.println("OLED READY");

    canvas.pushSprite(0, 0);

    Serial.println("MCP23017を初期化中...");

    if (!mcp.begin_I2C(0x20, &Wire))
    {
        Serial.println("MCP23017が見つかりませんでした。");

        canvas.setCursor(0, 20);
        canvas.println("初期化失敗");

        while (1)
        {
            delay(100);
        }
    }

    mcp.pinMode(MCP_PIN_MODE_KEY, INPUT_PULLUP);   // GPA0: モード切替キー
    mcp.pinMode(1, INPUT_PULLUP);
    mcp.pinMode(2, INPUT_PULLUP);
    mcp.pinMode(MCP_PIN_REC_SW, INPUT);

    mcp.pinMode(8, OUTPUT);
    mcp.pinMode(9, OUTPUT);
    mcp.pinMode(10, OUTPUT);

    mcp.digitalWrite(8, LOW);
    mcp.digitalWrite(9, LOW);
    mcp.digitalWrite(10, LOW);

    Serial.println("LSM6DSV16Xを初期化中...");

    if (!lsm6ds.begin(Wire, 0x6A))
    {
        Serial.println("初期化失敗");

        while (1)
        {
            delay(100);
        }
    }

    lsm6ds.deviceReset();

    while (!lsm6ds.getDeviceReset())
    {
        delay(1);
    }

    lsm6ds.enableBlockDataUpdate();

    lsm6ds.setAccelDataRate(
        LSM6DSV16X_ODR_AT_7Hz5
    );

    lsm6ds.setAccelFullScale(
        LSM6DSV16X_16g
    );

    lsm6ds.setGyroDataRate(
        LSM6DSV16X_ODR_AT_15Hz
    );

    lsm6ds.setGyroFullScale(
        LSM6DSV16X_2000dps
    );

    lsm6ds.enableFilterSettling();

    lsm6ds.enableAccelLP2Filter();

    lsm6ds.setAccelLP2Bandwidth(
        LSM6DSV16X_XL_STRONG
    );

    lsm6ds.enableGyroLP1Filter();

    lsm6ds.setGyroLP1Bandwidth(
        LSM6DSV16X_GY_ULTRA_LIGHT
    );

    if (!SDCard_begin(mcp))
    {
        while (1)
            delay(100);
    }

    Serial.println("GPS UARTを初期化中...");

    gpsuart.setRxBufferSize(4096);

    gpsuart.begin(
        GPSBaud,
        SERIAL_8N1,
        RXPin,
        TXPin
    );

    Bluetooth_begin();

    canvas.fillScreen(TFT_BLACK);
    canvas.setCursor(0, 0);
    canvas.println("ALL OK");
    canvas.pushSprite(0, 0);
    Serial.println("System Ready");
}

void loop()
{

    bool gpsReceiving = false;

    while (gpsuart.available())
    {
        char c = (char)gpsuart.read();

        gpsReceiving = true;

        if (c == '\n')
        {
            line.trim();

            if (line.length() > 0)
            {
                if (gps.analyze_sentence(line))
                {
                    gpsValid = static_cast<bool>(gps.RMC);
                    if (gpsValid)
                        gpsFields = buildGpsFields();

                    if (line.length() >= 6)
                    {
                        String sentenceType = line.substring(3, 6);

                        if (sentenceType == "RMC")
                            Nav_updateFromPygps2();
                        else if (sentenceType == "GSV")
                            Sat_updateFromPygps2(line);
                    }
                }
            }

            line = "";
        }
        else if (c != '\r' && line.length() < 200)
        {
            line += c;
        }
    }

    mcp.digitalWrite(
        8,
        gpsReceiving ? HIGH : LOW
    );

    Bluetooth_update(gpsValid, gpsFields);

    Input_poll();

    SDCard_update(recSwitchOn, gpsValid, gpsFields);

    static uint32_t lastDisplay = 0;

    if (millis() - lastDisplay < 250)
        return;

    lastDisplay = millis();

    canvas.fillScreen(TFT_BLACK);

    UI_drawScreen();

    mprint(0, 56, SDCard_statusText().c_str());
    UI_drawPageIndicator();

    canvas.pushSprite(0, 0);
}
