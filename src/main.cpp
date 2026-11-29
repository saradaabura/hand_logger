#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <LovyanGFX.hpp>
#include <misakiUTF16.h>
#include <Adafruit_MCP23X17.h>
#include <SparkFun_LSM6DSV16X.h>
#include <PTSolns_AHTx.h>
#include <SD.h>
#include <pygps2.h>
#include <NimBLEDevice.h>
#include <new>
#include <math.h>
#include <string>
#include <utility>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

HardwareSerial gpsuart(1);

static const int RXPin = D7;
static const int TXPin = D6;
static const uint32_t GPSBaud = 115200;

#define SD_CS    4
#define SD_SCK   7
#define SD_MISO  8
#define SD_MOSI  9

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

PTSolns_AHTx aht;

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

#define BLE_SERVICE_UUID \
"6E400001-B5A3-F393-E0A9-E50E24DCCA9E"

#define BLE_RX_UUID \
"6E400002-B5A3-F393-E0A9-E50E24DCCA9E"

#define BLE_TX_UUID \
"6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

NimBLEServer* bleServer = nullptr;

NimBLECharacteristic* bleTX = nullptr;

volatile bool bleSubscribed = false;

bool bleHeaderSent = false;

uint32_t lastBLESend = 0;

class BLECallbacks : public NimBLECharacteristicCallbacks
{
    void onSubscribe(
        NimBLECharacteristic* characteristic,
        NimBLEConnInfo& connInfo,
        uint16_t subValue
    ) override
    {
        bleSubscribed = (subValue & 0x01) != 0;

        Serial.println(
            bleSubscribed
                ? "BLE Notify Enabled"
                : "BLE Notify Disabled"
        );
    }
};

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

bool BLE_notifyText(const String& text)
{
    if (!bleTX || !bleSubscribed)
        return false;

    const uint8_t* data =
        reinterpret_cast<const uint8_t*>(text.c_str());

    size_t length = text.length();

    size_t offset = 0;

    while (offset < length)
    {
        size_t remaining = length - offset;

        size_t chunkSize =
            (remaining > 20) ? 20 : remaining;

        bool result = bleTX->notify(
            data + offset,
            chunkSize
        );

        if (!result)
        {
            Serial.println("BLE Notify Failed");
            return false;
        }

        offset += chunkSize;

        delay(10);
    }

    return true;
}

void BLE_setup()
{
    Serial.println();
    Serial.println("===== BLE INITIALIZATION =====");

    NimBLEDevice::init("GPS-LOGGER");

    NimBLEDevice::setMTU(185);

    bleServer = NimBLEDevice::createServer();

    NimBLEService* service =
        bleServer->createService(BLE_SERVICE_UUID);

    bleTX = service->createCharacteristic(
        BLE_TX_UUID,
        NIMBLE_PROPERTY::NOTIFY
    );

    bleTX->setCallbacks(new BLECallbacks());

    service->createCharacteristic(
        BLE_RX_UUID,
        NIMBLE_PROPERTY::WRITE |
        NIMBLE_PROPERTY::WRITE_NR
    );

    bool serverOK = bleServer->start();

    Serial.printf(
        "Server Start: %s\n",
        serverOK ? "OK" : "FAILED"
    );

    NimBLEAdvertising* advertising =
        NimBLEDevice::getAdvertising();

    advertising->enableScanResponse(true);

    bool uuidOK =
        advertising->addServiceUUID(BLE_SERVICE_UUID);

    bool nameOK =
        advertising->setName("GPS-LOGGER");

    Serial.printf(
        "Service UUID: %s\n",
        uuidOK ? "OK" : "FAILED"
    );

    Serial.printf(
        "Device Name: %s\n",
        nameOK ? "OK" : "FAILED"
    );

    bool advOK = advertising->start();

    Serial.printf(
        "Advertising: %s\n",
        advOK ? "STARTED" : "FAILED"
    );

    Serial.printf(
        "Advertising State: %s\n",
        advertising->isAdvertising() ? "ACTIVE" : "INACTIVE"
    );

    Serial.println("==============================");
}

static const char CSV_HEADER[] =
    "datetime,latitude,longitude,altitude,"
    "speed_kmh,course,satellites\r\n";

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

static String buildCsvRow()
{
    return buildGpsFields() + "\r\n";
}

void BLE_sendGPS()
{
    if (bleServer == nullptr ||
        bleServer->getConnectedCount() == 0 ||
        !bleSubscribed)
    {
        bleHeaderSent = false;
        return;
    }

    if (!gps.RMC)
        return;

    if (millis() - lastBLESend < 1000)
        return;

    lastBLESend = millis();

    if (!bleHeaderSent)
    {
        String header = CSV_HEADER;

        if (BLE_notifyText(header))
        {
            bleHeaderSent = true;
            Serial.println("BLE CSV Header Sent");
        }

        return;
    }

    String csv = buildCsvRow();

    if (BLE_notifyText(csv))
    {
        Serial.print("BLE TX: ");
        Serial.print(csv);
    }
}

void SD_about()
{
    Serial.printf("SDカード情報:");

    uint8_t cardType = SD.cardType();

    switch (cardType)
    {
        case CARD_MMC:
            Serial.println("MMC");
            break;

        case CARD_SD:
            Serial.println("SDSC");
            break;

        case CARD_SDHC:
            Serial.println("SDHC");
            break;

        default:
            Serial.println("UNKNOWN");
            break;
    }

    uint64_t cardSize =
        SD.cardSize() / (1024 * 1024);

    Serial.print("Card Size: ");
    Serial.print(cardSize);
    Serial.println(" MB");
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

#define MCP_PIN_SD_LED  9   // GPB1 : SD記録中LED

static const uint32_t SD_FREQ_HZ            = 400000;
static const uint32_t LOG_ROW_INTERVAL_MS   = 1000;    // RAMバッファへ積む周期
static const uint32_t LOG_FLUSH_INTERVAL_MS = 60000;   // SDへ保存する周期
static const size_t   LOG_BUFFER_MAX        = 16384;   // SD異常時にRAMを使い切らないための上限

static const uint32_t     SD_TASK_STACK    = 8192;
static const UBaseType_t  SD_TASK_PRIORITY = 1;
static const UBaseType_t  LOG_QUEUE_LEN    = 8;

static const char LOG_HEADER[] =
    "datetime,latitude,longitude,altitude,"
    "speed_kmh,course,satellites,"
    "temperature_c,humidity_pct\r\n";

enum LogJobType : uint8_t
{
    LOG_JOB_START,   // 新しいログファイルを作る
    LOG_JOB_WRITE,   // バッファを追記する
    LOG_JOB_STOP     // バッファを追記して記録を終える
};

struct LogJob
{
    LogJobType type;
    String*    data;   // WRITE/STOP時のみ。受け取ったSDタスクがdeleteする
};

static QueueHandle_t logQueue = nullptr;

static volatile bool logSdError = false;

static bool   sdReady = false;   // SDカードが使える状態か
static String logPath;           // 記録中のファイル名
static String pendingData;       // まだ書けていないデータ(失敗時の再試行用)

static bool     logSession  = false;   // 記録セッション中か
static String   logBuffer;             // 1分間分のバッファ
static uint32_t lastLogRow  = 0;
static uint32_t lastFlush   = 0;

static bool SD_mount()
{
    SD.end();

    return SD.begin(SD_CS, SPI, SD_FREQ_HZ);
}

static bool SDLog_prepareFile()
{
    if (!sdReady)
    {
        sdReady = SD_mount();

        if (!sdReady)
            return false;
    }

    if (logPath.length() > 0)
        return true;

    char path[24];
    int  n = 1;

    for (; n <= 9999; n++)
    {
        snprintf(path, sizeof(path), "/log_%04d.csv", n);

        if (!SD.exists(path))
            break;
    }

    if (n > 9999)
        return false;

    File f = SD.open(path, FILE_WRITE);

    if (!f)
    {
        sdReady = false;
        return false;
    }

    f.print(LOG_HEADER);
    f.close();

    logPath = path;

    Serial.printf("ログファイル作成: %s\n", logPath.c_str());

    return true;
}

static bool SDLog_writePending()
{
    if (!SDLog_prepareFile())
    {
        Serial.println("SD保存失敗: ファイルを準備できません");
        return false;
    }

    size_t len = pendingData.length();

    if (len == 0)
        return true;

    File f = SD.open(logPath, FILE_APPEND);

    if (!f)
    {
        sdReady = false;
        Serial.println("SD保存失敗: ファイルを開けません");
        return false;
    }

    size_t written = f.write(
        reinterpret_cast<const uint8_t*>(pendingData.c_str()),
        len
    );

    f.close();

    pendingData.remove(0, written);

    if (written != len)
    {
        sdReady = false;
        Serial.println("SD保存失敗: 書き込みが途中で止まりました");
        return false;
    }

    Serial.printf(
        "SD保存: %u bytes -> %s\n",
        (unsigned)len,
        logPath.c_str()
    );

    return true;
}

static void SDLog_task(void* arg)
{
    LogJob job;

    for (;;)
    {
        if (xQueueReceive(logQueue, &job, portMAX_DELAY) != pdTRUE)
            continue;

        if (job.type == LOG_JOB_START)
        {
            logPath     = "";
            pendingData = "";
            logSdError  = !SDLog_prepareFile();

            if (logSdError)
                Serial.println("ログ記録開始失敗: SDカードを確認してください");

            continue;
        }

        if (job.data)
        {
            if (pendingData.length() + job.data->length() <= LOG_BUFFER_MAX)
                pendingData += *job.data;
            else
                Serial.println("SDバッファ上限: データを破棄しました");

            delete job.data;
        }

        bool ok = SDLog_writePending();

        if (job.type == LOG_JOB_STOP)
        {
            if (!ok)
                Serial.println("停止時の保存に失敗: 残りのデータを破棄します");

            pendingData = "";
            logPath     = "";
            logSdError  = false;
        }
        else
        {
            logSdError = !ok;
        }
    }
}

static void SDLog_begin()
{
    logQueue = xQueueCreate(LOG_QUEUE_LEN, sizeof(LogJob));

    if (!logQueue)
    {
        Serial.println("ログ用キューの作成に失敗");
        return;
    }

    BaseType_t ok = xTaskCreate(
        SDLog_task,
        "SDLog",
        SD_TASK_STACK,
        nullptr,
        SD_TASK_PRIORITY,
        nullptr
    );

    if (ok != pdPASS)
    {
        Serial.println("SDログタスクの起動に失敗");

        vQueueDelete(logQueue);
        logQueue = nullptr;
    }
}

static const uint32_t AHT_INTERVAL_MS = 2000;

static bool     ahtValid    = false;
static uint32_t ahtLastRead = 0;
static float    ahtTemp     = 0;
static float    ahtHum      = 0;

static void AHT_poll()
{
    if (millis() - ahtLastRead < AHT_INTERVAL_MS)
        return;

    ahtLastRead = millis();

    float t, h;

    AHTxStatus st = aht.readTemperatureHumidity(t, h, 120);

    if (st == AHTX_OK)
    {
        ahtTemp  = t;
        ahtHum   = h;
        ahtValid = true;
    }
    else
    {
        ahtValid = false;
        Serial.printf("AHT読み取り失敗: %d\n", (int)st);
    }
}

static bool SDLog_send(const LogJob& job, uint32_t waitMs)
{
    if (!logQueue)
        return false;

    return xQueueSend(logQueue, &job, pdMS_TO_TICKS(waitMs)) == pdTRUE;
}

static void SDLog_start()
{
    logSession = true;
    logSdError = false;

    logBuffer = "";
    logBuffer.reserve(8192);

    lastLogRow = 0;
    lastFlush  = millis();

    ahtValid    = false;
    ahtLastRead = millis() - AHT_INTERVAL_MS;

    LogJob job = { LOG_JOB_START, nullptr };

    if (SDLog_send(job, 1000))
    {
        Serial.println("ログ記録開始");
    }
    else
    {
        logSdError = true;
        Serial.println("ログ記録開始失敗: SDタスクに指示を送れません");
    }
}

static void SDLog_dispatch(LogJobType type)
{
    String* data = nullptr;

    if (logBuffer.length() > 0)
    {
        data = new (std::nothrow) String(std::move(logBuffer));

        if (!data)
        {
            Serial.println("メモリ不足: SDへの受け渡しに失敗");
            lastFlush = millis();
            return;
        }

        logBuffer = "";
        logBuffer.reserve(8192);
    }

    LogJob job = { type, data };

    uint32_t waitMs = (type == LOG_JOB_STOP) ? 2000 : 0;

    if (!SDLog_send(job, waitMs))
    {
        if (data)
        {
            if (type == LOG_JOB_WRITE)
            {
                logBuffer = std::move(*data);
            }
            else
            {
                Serial.println("停止時の保存に失敗: データを破棄します");
            }

            delete data;
        }
    }

    lastFlush = millis();
}

static void SDLog_stop()
{
    Serial.println("ログ記録停止: 残りのデータを保存します");

    SDLog_dispatch(LOG_JOB_STOP);

    logSession = false;
}

static void SDLog_collect()
{
    if (millis() - lastLogRow < LOG_ROW_INTERVAL_MS)
        return;

    if (!gps.RMC)
        return;

    lastLogRow = millis();

    String row = buildGpsFields();

    row += ',';

    if (ahtValid)
        row += String(ahtTemp, 2);

    row += ',';

    if (ahtValid)
        row += String(ahtHum, 2);

    row += "\r\n";

    if (logBuffer.length() + row.length() <= LOG_BUFFER_MAX)
        logBuffer += row;
}

void SDLog_update()
{
    if (recSwitchOn && !logSession)
        SDLog_start();
    else if (!recSwitchOn && logSession)
        SDLog_stop();

    if (logSession)
    {
        AHT_poll();

        SDLog_collect();

        if (millis() - lastFlush >= LOG_FLUSH_INTERVAL_MS)
            SDLog_dispatch(LOG_JOB_WRITE);
    }

    static bool ledOn = false;

    bool wantLed = logSession && !logSdError;

    if (wantLed != ledOn)
    {
        ledOn = wantLed;
        mcp.digitalWrite(MCP_PIN_SD_LED, ledOn ? HIGH : LOW);
    }
}

void SDLog_drawStatus()
{
    const uint8_t y = 56;

    if (!logSession)
    {
        mprint(0, y, "記録:OFF");
    }
    else if (logSdError)
    {
        mprint(0, y, "記録:SDエラー");
    }
    else
    {
        uint32_t elapsed = millis() - lastFlush;

        uint32_t remain =
            (elapsed >= LOG_FLUSH_INTERVAL_MS)
                ? 0
                : (LOG_FLUSH_INTERVAL_MS - elapsed + 999) / 1000;

        char buf[40];

        snprintf(buf, sizeof(buf), "記録中:保存まで%us", (unsigned)remain);

        mprint(0, y, buf);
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

    Serial.println("AHT21Bを初期化中...");

    if (!aht.begin())
    {
        Serial.println("初期化失敗");

        while (1)
        {
            delay(100);
        }
    }

    Serial.println("SDカードを初期化中...");

    pinMode(SD_CS, OUTPUT);

    digitalWrite(SD_CS, HIGH);

    SPI.begin(
        SD_SCK,
        SD_MISO,
        SD_MOSI,
        SD_CS
    );

    sdReady = SD.begin(SD_CS, SPI, SD_FREQ_HZ);

    if (!sdReady)
    {
        Serial.println("SDカード初期化失敗");
        Serial.println("BLEは続行します");
    }
    else
    {
        SD_about();
    }

    SDLog_begin();

    Serial.println("GPS UARTを初期化中...");

    gpsuart.setRxBufferSize(4096);

    gpsuart.begin(
        GPSBaud,
        SERIAL_8N1,
        RXPin,
        TXPin
    );

    BLE_setup();

    canvas.fillScreen(TFT_BLACK);

    canvas.setCursor(0, 0);

    canvas.println("ALL OK");

    canvas.pushSprite(0, 0);

    Serial.println("========================");
    Serial.println("SYSTEM READY");
    Serial.println("========================");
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

    BLE_sendGPS();

    Input_poll();

    SDLog_update();

    static uint32_t lastDisplay = 0;

    if (millis() - lastDisplay < 250)
        return;

    lastDisplay = millis();

    canvas.fillScreen(TFT_BLACK);

    UI_drawScreen();

    SDLog_drawStatus();
    UI_drawPageIndicator();

    canvas.pushSprite(0, 0);
}
