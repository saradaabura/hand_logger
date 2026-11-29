#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <LovyanGFX.hpp>
#include <misakiUTF16.h>
#include <Adafruit_MCP23X17.h>
#include <SparkFun_LSM6DSV16X.h>
#include <PTSolns_AHTx.h>
#include <SD.h>
#include <TinyGPSPlus.h>
#include <pygps2.h>
#include <NimBLEDevice.h>
#include <new>
#include <utility>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

// =====================================================
// UART設定
// =====================================================

HardwareSerial gpsuart(1);

static const int RXPin = D7;
static const int TXPin = D6;
static const uint32_t GPSBaud = 115200;

// =====================================================
// SPI設定
// =====================================================

#define SD_CS    4
#define SD_SCK   7
#define SD_MISO  8
#define SD_MOSI  9

// =====================================================
// SSD1306設定
// =====================================================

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

// =====================================================
// センサー
// =====================================================

Adafruit_MCP23X17 mcp;

SparkFun_LSM6DSV16X lsm6ds;

sfe_lsm_data_t accelData;
sfe_lsm_data_t gyroData;

PTSolns_AHTx aht;

// =====================================================
// GPS
// =====================================================

static String line;

static uint32_t last_print = 0;

static volatile uint32_t epochs = 0;

static void on_update()
{
    ++epochs;
}

pygps2 gps(
    true,
    true,
    true,
    true,
    true,
    true,
    "GGA",
    on_update
);

// =====================================================
// BLE設定
// Nordic UART Service互換
// =====================================================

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

// =====================================================
// BLE Notify購読状態コールバック
// NimBLE-Arduino 2.x対応
// =====================================================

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

// =====================================================
// 日本語フォント描画
// =====================================================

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

// =====================================================
// 日本語文字列表示
// =====================================================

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

// =====================================================
// BLE文字列送信
// 20バイト単位で分割
// =====================================================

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

// =====================================================
// BLE初期化
// =====================================================

void BLE_setup()
{
    Serial.println();
    Serial.println("===== BLE INITIALIZATION =====");

    NimBLEDevice::init("GPS-LOGGER");

    NimBLEDevice::setMTU(185);

    // BLE Server
    bleServer = NimBLEDevice::createServer();

    NimBLEService* service =
        bleServer->createService(BLE_SERVICE_UUID);

    // ESP32 → Android
    bleTX = service->createCharacteristic(
        BLE_TX_UUID,
        NIMBLE_PROPERTY::NOTIFY
    );

    bleTX->setCallbacks(new BLECallbacks());

    // Android → ESP32
    service->createCharacteristic(
        BLE_RX_UUID,
        NIMBLE_PROPERTY::WRITE |
        NIMBLE_PROPERTY::WRITE_NR
    );

    // GATT Server開始
    bool serverOK = bleServer->start();

    Serial.printf(
        "Server Start: %s\n",
        serverOK ? "OK" : "FAILED"
    );

    // Advertising
    NimBLEAdvertising* advertising =
        NimBLEDevice::getAdvertising();

    // 先にScan Responseを有効化
    advertising->enableScanResponse(true);

    // サービスUUID登録
    bool uuidOK =
        advertising->addServiceUUID(BLE_SERVICE_UUID);

    // デバイス名登録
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

    // 広告開始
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

// =====================================================
// CSV生成(BLE送信・SDログ共通)
// =====================================================

static const char CSV_HEADER[] =
    "datetime,latitude,longitude,altitude,"
    "speed_kmh,course,satellites\r\n";

// GPS部分のCSVフィールド(行末の改行なし)
static String buildGpsFields()
{
    String datetime =
        gps.RMC.local_datetime;

    String latitude =
        gps.RMC.latitude;

    String longitude =
        gps.RMC.longitude;

    // GGA高度
    String altitude = gps.GGA
        ? String(gps.GGA.altitude)
        : "";

    // ノット → km/h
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

// BLE用: GPSフィールド + 改行
static String buildCsvRow()
{
    return buildGpsFields() + "\r\n";
}

// =====================================================
// BLE GPS送信
// =====================================================

void BLE_sendGPS()
{
    // 接続・Notify購読確認
    if (bleServer == nullptr ||
        bleServer->getConnectedCount() == 0 ||
        !bleSubscribed)
    {
        bleHeaderSent = false;
        return;
    }

    // GPS情報確認
    if (!gps.RMC)
        return;

    // 1秒周期
    if (millis() - lastBLESend < 1000)
        return;

    lastBLESend = millis();

    // ---------------------------------------------
    // CSVヘッダー送信
    // ---------------------------------------------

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

    // ---------------------------------------------
    // CSV生成(SDログと共通の関数)
    // ---------------------------------------------

    String csv = buildCsvRow();

    // ---------------------------------------------
    // BLE Notify送信
    // ---------------------------------------------

    if (BLE_notifyText(csv))
    {
        Serial.print("BLE TX: ");
        Serial.print(csv);
    }
}

// =====================================================
// SDカード情報
// =====================================================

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

// =====================================================
// 入力(MCP23017 GPA): 記録スイッチ / モード切替キー
// -----------------------------------------------------
//  GPA3 : 記録スイッチ(プルアップなし、HIGH = 記録)
//  GPA0 : モード切替キー(プルアップ、押すとLOW)
//         短押し = 次のモードへ
//         長押し = 表示中モードのデータをリセット
//                  (オドメータを0に / 軌跡を消去)
// =====================================================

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

// 20ms周期でGPAポートをまとめて読み、2回連続で同じ値のビットだけ確定する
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

        // 長押しだった場合はモードを切り替えない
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

// =====================================================
// SDカードログ記録(SD書き込みは別タスク)
// -----------------------------------------------------
//  メインタスク(loop)
//    ・記録スイッチ監視、AHT21読み取り、CSV行生成、RAMバッファへの蓄積
//    ・I2C(MCP23017/AHT21)とOLEDはここだけが触る
//    ・1分ごと、またはスイッチOFF時に、バッファをキューでSDタスクへ渡す
//  SDタスク
//    ・SDカードへの書き込み(ファイル作成・追記・再マウント)だけを担当
//    ・SDが遅くても、loop(GPS受信・BLE・OLED)は止まらない
//
//  ・MCP23017 GPA3 のスライドスイッチが HIGH の間だけ記録
//  ・スイッチがOFFになったら、1分経過を待たず残りを即保存
//  ・記録中は MCP23017 GPB1(9) のLEDを点灯
//  ・記録を開始するたびに /log_0001.csv, /log_0002.csv ... を新規作成
// =====================================================

#define MCP_PIN_SD_LED  9   // GPB1 : SD記録中LED

static const uint32_t SD_FREQ_HZ            = 400000;
static const uint32_t LOG_ROW_INTERVAL_MS   = 1000;    // RAMバッファへ積む周期
static const uint32_t LOG_FLUSH_INTERVAL_MS = 60000;   // SDへ保存する周期
static const size_t   LOG_BUFFER_MAX        = 16384;   // SD異常時にRAMを使い切らないための上限

static const uint32_t     SD_TASK_STACK    = 8192;
static const UBaseType_t  SD_TASK_PRIORITY = 1;
static const UBaseType_t  LOG_QUEUE_LEN    = 8;

// ログCSVのヘッダー(GPS + AHT21の温湿度)
static const char LOG_HEADER[] =
    "datetime,latitude,longitude,altitude,"
    "speed_kmh,course,satellites,"
    "temperature_c,humidity_pct\r\n";

// メインタスク → SDタスクへの指示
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

// SDタスク → メインタスクへ(OLED表示・LED用)
static volatile bool logSdError = false;

// --- SDタスクだけが触る変数(setupで初期化した後) ---
static bool   sdReady = false;   // SDカードが使える状態か
static String logPath;           // 記録中のファイル名
static String pendingData;       // まだ書けていないデータ(失敗時の再試行用)

// --- メインタスクだけが触る変数 ---
static bool     logSession  = false;   // 記録セッション中か
static String   logBuffer;             // 1分間分のバッファ
static uint32_t lastLogRow  = 0;
static uint32_t lastFlush   = 0;

// =====================================================
// ここからSDタスク側
// =====================================================

// SDマウント(再マウント兼用)
static bool SD_mount()
{
    SD.end();

    return SD.begin(SD_CS, SPI, SD_FREQ_HZ);
}

// ログファイル準備(未マウントならマウント、未作成なら新規作成)
static bool SDLog_prepareFile()
{
    if (!sdReady)
    {
        sdReady = SD_mount();

        if (!sdReady)
            return false;
    }

    // 既にこのセッションのファイルがある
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

// pendingData → SD追記
// 失敗した場合はデータを残し、次の保存で再試行する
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

    // 書けた分だけ除く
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

// SDタスク本体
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

        // WRITE / STOP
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

// キュー作成 + SDタスク起動(setupのSD初期化後に呼ぶ)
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

// =====================================================
// ここからメインタスク側
// =====================================================

// -----------------------------------------------------
// AHT21 温湿度
// PTSolns_AHTxのブロッキングAPIで2秒周期に読む(1回あたり約100ms)
// 連続測定による自己発熱を避けるため、1秒より長い間隔にしている
// 初期化はsetupのaht.begin()で済んでいる前提
// -----------------------------------------------------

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

// -----------------------------------------------------
// SDタスクへ指示を送る
// -----------------------------------------------------

static bool SDLog_send(const LogJob& job, uint32_t waitMs)
{
    if (!logQueue)
        return false;

    return xQueueSend(logQueue, &job, pdMS_TO_TICKS(waitMs)) == pdTRUE;
}

// -----------------------------------------------------
// 記録開始(スイッチ OFF → ON)
// -----------------------------------------------------

static void SDLog_start()
{
    logSession = true;
    logSdError = false;

    logBuffer = "";
    logBuffer.reserve(8192);

    lastLogRow = 0;
    lastFlush  = millis();

    // 温湿度は直ちに測る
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

// -----------------------------------------------------
// バッファをSDタスクへ渡す
//   LOG_JOB_WRITE : 1分ごと(キューが詰まっていたら次の周期に回す)
//   LOG_JOB_STOP  : 記録停止時(1分を待たず即保存)
// -----------------------------------------------------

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
                // SDタスクが詰まっている: バッファに戻して次の周期で再送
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

// -----------------------------------------------------
// 記録停止(スイッチ ON → OFF)
// -----------------------------------------------------

static void SDLog_stop()
{
    Serial.println("ログ記録停止: 残りのデータを保存します");

    SDLog_dispatch(LOG_JOB_STOP);

    logSession = false;
}

// -----------------------------------------------------
// 1秒ごとにGPS+温湿度の行をバッファへ追加
// -----------------------------------------------------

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

// -----------------------------------------------------
// ログ記録の更新(loopから毎回呼ぶ)
// -----------------------------------------------------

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

    // SD記録中LED(変化したときだけI2Cへ書き込む)
    static bool ledOn = false;

    bool wantLed = logSession && !logSdError;

    if (wantLed != ledOn)
    {
        ledOn = wantLed;
        mcp.digitalWrite(MCP_PIN_SD_LED, ledOn ? HIGH : LOW);
    }
}

// -----------------------------------------------------
// OLED最下段に記録ステータスを表示
// -----------------------------------------------------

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

// =====================================================
// ナビゲーション(オドメータ・軌跡)と追加NMEA解析
// -----------------------------------------------------
//  pygps2とは別に、生のNMEA行から RMC(位置・速度・方位) と
//  GSV(衛星情報) を数値で取り出し、各モードの画面で使う
// =====================================================

static const float MOVING_SPEED_KMH = 2.0f;   // これ未満は停止扱い(GPSのふらつき対策)

// ---- 現在位置(RMCから) ----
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

// 2点間の距離[m](短距離用の平面近似)
static double Nav_distM(double lat1, double lon1, double lat2, double lon2)
{
    double latm = (lat1 + lat2) * 0.5 * DEG_TO_RAD;
    double dy   = (lat2 - lat1) * 110574.0;
    double dx   = (lon2 - lon1) * 111320.0 * cos(latm);

    return sqrt(dx * dx + dy * dy);
}

// ---- オドメータ ----
static double navPrevLat   = 0;
static double navPrevLon   = 0;
static bool   navPrevValid = false;
static double odoMeters    = 0;

// ---- 軌跡 ----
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

    // 満杯になったら1つおきに間引き、以降の間隔を2倍にする
    // (長距離でも全体の軌跡を保てる)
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

// 有効なRMCを受信するたびに呼ばれる
static void Nav_onFix()
{
    if (navPrevValid && navSpeedKmh >= MOVING_SPEED_KMH)
    {
        double d = Nav_distM(navPrevLat, navPrevLon, navLat, navLon);

        // 測位の飛び対策
        if (d < 500.0)
            odoMeters += d;
    }

    navPrevLat   = navLat;
    navPrevLon   = navLon;
    navPrevValid = true;

    Track_add();
}

// ---- 衛星(GSVから) ----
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

// ---- NMEA解析 ----

static int Nmea_split(char* buf, char** f, int maxf)
{
    int n = 0;

    f[n++] = buf;

    for (char* p = buf; *p && n < maxf; p++)
    {
        if (*p == ',')
        {
            *p     = '\0';
            f[n++] = p + 1;
        }
    }

    return n;
}

// ddmm.mmmm → 十進度
static double Nmea_toDeg(const char* s, char hemi)
{
    double v   = atof(s);
    int    deg = (int)(v / 100.0);
    double d   = deg + (v - deg * 100.0) / 60.0;

    if (hemi == 'S' || hemi == 'W')
        d = -d;

    return d;
}

static int Nmea_talkerToSys(const char* t)
{
    if (!strncmp(t, "GP", 2)) return SYS_GPS;
    if (!strncmp(t, "GL", 2)) return SYS_GLONASS;
    if (!strncmp(t, "GA", 2)) return SYS_GALILEO;
    if (!strncmp(t, "GB", 2)) return SYS_BEIDOU;
    if (!strncmp(t, "BD", 2)) return SYS_BEIDOU;
    if (!strncmp(t, "GQ", 2)) return SYS_QZSS;

    return -1;
}

// f[2]=status f[3]=lat f[4]=N/S f[5]=lon f[6]=E/W f[7]=speed(knots) f[8]=course
static void Nmea_parseRMC(char** f, int n)
{
    if (n < 9)
        return;

    navLastMs = millis();

    bool valid = (f[2][0] == 'A') && f[3][0] && f[5][0];

    if (!valid)
    {
        navValid     = false;
        navPrevValid = false;
        return;
    }

    navLat      = Nmea_toDeg(f[3], f[4][0]);
    navLon      = Nmea_toDeg(f[5], f[6][0]);
    navSpeedKmh = (float)(atof(f[7]) * 1.852);

    // 停止中のCOGは当てにならないので、動いているときだけ更新
    if (f[8][0] && navSpeedKmh >= MOVING_SPEED_KMH)
    {
        navCourse      = (float)atof(f[8]);
        navCourseValid = true;
    }

    navValid = true;

    Nav_onFix();
}

// f[1]=総メッセージ数 f[2]=番号 f[3]=可視衛星数
// f[4..]= PRN,仰角,方位角,SNR ×4  (+ 末尾に信号ID が付く場合あり)
static void Nmea_parseGSV(const char* talker, char** f, int n)
{
    int sys = Nmea_talkerToSys(talker);

    if (sys < 0 || n < 5)
        return;

    int end = n;

    // 4の倍数+1個余っていたら、末尾は信号ID
    if (((n - 4) % 4) == 1)
        end = n - 1;

    for (int i = 4; i < end; i += 4)
    {
        if (!f[i][0])
            continue;

        int prn  = atoi(f[i]);
        int elev = (i + 1 < n && f[i + 1][0]) ? atoi(f[i + 1]) : -1;
        int azim = (i + 2 < n && f[i + 2][0]) ? atoi(f[i + 2]) : -1;
        int snr  = (i + 3 < n && f[i + 3][0]) ? atoi(f[i + 3]) : -1;

        Sat_update((uint8_t)sys, (uint8_t)prn, elev, azim, snr);
    }
}

// loopで受信した1行ごとに呼ぶ
static void Nmea_feed(const String& sentence)
{
    if (sentence.length() < 7 || sentence[0] != '$')
        return;

    char   buf[201];
    size_t len = sentence.length();

    if (len > 200)
        len = 200;

    memcpy(buf, sentence.c_str(), len);
    buf[len] = '\0';

    // チェックサム検証
    char* star = strchr(buf, '*');

    if (star)
    {
        uint8_t cs = 0;

        for (char* p = buf + 1; p < star; p++)
            cs ^= (uint8_t)*p;

        if (cs != (uint8_t)strtoul(star + 1, nullptr, 16))
            return;

        *star = '\0';
    }

    char* f[32];
    int   n = Nmea_split(buf + 1, f, 32);

    // f[0] = "GNRMC" など(トーカー2文字 + 種別3文字)
    if (strlen(f[0]) != 5)
        return;

    if (!strcmp(f[0] + 2, "RMC"))
        Nmea_parseRMC(f, n);
    else if (!strcmp(f[0] + 2, "GSV"))
        Nmea_parseGSV(f[0], f, n);
}

// =====================================================
// 画面描画(モード別)
// 描画領域は y=0〜54。y=56 はSD記録ステータス/ページ表示
// =====================================================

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

// 右下に「1/4」のようなページ表示
static void UI_drawPageIndicator()
{
    char buf[8];

    snprintf(buf, sizeof(buf), "%d/%d", (int)uiMode + 1, (int)UI_MODE_COUNT);

    mprint(104, 56, buf);
}

// ---------------------------------------------
// モード1: GPS情報(従来の表示そのまま)
// ---------------------------------------------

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
        // 緯度
        mprint(0, 8, "イド:");

        mprint(
            24,
            8,
            gps.RMC.latitude.substring(0, 13).c_str()
        );

        // 経度
        mprint(0, 16, "ケイド:");

        mprint(
            32,
            16,
            gps.RMC.longitude.substring(0, 12).c_str()
        );

        // 速度
        mprint(0, 24, "ソクド(km/h):");

        float kmh =
            gps.RMC.speed_over_ground.toFloat() * 1.852;

        String str_kmh = String(kmh, 1);

        mprint(56, 24, str_kmh.c_str());

        // 方位
        mprint(0, 32, "ホウイ:");

        mprint(
            32,
            32,
            gps.RMC.course_over_ground.c_str()
        );

        // 衛星数
        mprint(0, 40, "エイセイ:");

        std::string str =
            std::to_string(gps.GSV.num_satellites);

        mprint(40, 40, str.c_str());

        // 時刻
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

// ---------------------------------------------
// モード2: コンパス・オドメータ・スピードメータ
// コンパスは磁気センサーが無いため、GPSの進行方位(対地コース)を使う。
// 進行方向が常に上になるよう方位盤を回転させる。
// ---------------------------------------------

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

    // 外周
    canvas.drawCircle(cx, cy, r, TFT_WHITE);

    // 斜め方位の目盛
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

    // N/E/S/W
    for (int i = 0; i < 4; i++)
    {
        float a = (i * 90.0f - heading) * DEG_TO_RAD;
        int   x = cx + (int)lroundf(sinf(a) * (r - 8));
        int   y = cy - (int)lroundf(cosf(a) * (r - 8));

        mputc(x - 2, y - 3, dirs[i]);
    }

    // 進行方向マーク(固定)と中心点
    canvas.fillTriangle(cx - 3, 0, cx + 3, 0, cx, 5, TFT_WHITE);
    canvas.fillCircle(cx, cy, 1, TFT_WHITE);

    char buf[24];

    // 速度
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

    // 方位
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

    // オドメータ(走行距離)
    mprint(56, 45, "オド:");

    double km = odoMeters / 1000.0;

    if (km < 100.0)
        snprintf(buf, sizeof(buf), "%.2fkm", km);
    else
        snprintf(buf, sizeof(buf), "%.1fkm", km);

    mprint(76, 45, buf);
}

// ---------------------------------------------
// モード3: 軌跡(北が上、線だけ)
// □ = 出発点、● = 現在位置
// ---------------------------------------------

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
    // 北マーク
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

    // 範囲を求める(出発点を原点とした平面座標[m])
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

    // 描画エリア(右上のNマークを避ける)
    const double AREA_L = 2, AREA_T = 2, AREA_W = 116, AREA_H = 50;

    // 範囲が極端に小さいときに拡大しすぎない(最小30m)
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

// ---------------------------------------------
// モード4: 衛星スカイビュー
// 中心=天頂、外周=仰角0°、上=北
// 形で衛星系を区別: ●GPS ■GLONASS ▲Galileo ◆BeiDou ＋QZSS
// 塗りつぶし=捕捉中、輪郭のみ=見えているが未捕捉
// ---------------------------------------------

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

    // 外周(仰角0°)・仰角45°・十字
    canvas.drawCircle(cx, cy, R, TFT_WHITE);
    canvas.drawCircle(cx, cy, R / 2, TFT_WHITE);
    canvas.drawFastHLine(cx - 2, cy, 5, TFT_WHITE);
    canvas.drawFastVLine(cx, cy - 2, 5, TFT_WHITE);

    // 北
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

        // 仰角・方位が不明な衛星は数だけ数える
        if (s.elev < 0 || s.elev > 90 || s.azim < 0)
            continue;

        float rr = R * (90 - s.elev) / 90.0f;
        float a  = s.azim * DEG_TO_RAD;

        int x = cx + (int)lroundf(rr * sinf(a));
        int y = cy - (int)lroundf(rr * cosf(a));

        Sky_drawMarker(s.sys, x, y, trk);
    }

    // 凡例: 衛星系ごとの 捕捉数/可視数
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

    // 合計
    mprint(62, 46, "エイセイ:");

    snprintf(buf, sizeof(buf), "%d/%d", totalTracked, totalVisible);

    mprint(98, 46, buf);
}

// 現在のモードの画面を描く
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

// =====================================================
// setup
// =====================================================

void setup()
{
    Serial.begin(115200);

    delay(1000);

    Wire.begin(5, 6);

    // ---------------------------------------------
    // OLED初期化
    // ---------------------------------------------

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

    // ---------------------------------------------
    // MCP23017初期化
    // ---------------------------------------------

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

    // ボタン入力
    mcp.pinMode(MCP_PIN_MODE_KEY, INPUT_PULLUP);   // GPA0: モード切替キー
    mcp.pinMode(1, INPUT_PULLUP);
    mcp.pinMode(2, INPUT_PULLUP);
    // 記録スイッチ(GPA3): プルアップなし
    mcp.pinMode(MCP_PIN_REC_SW, INPUT);

    // LED出力
    mcp.pinMode(8, OUTPUT);
    mcp.pinMode(9, OUTPUT);
    mcp.pinMode(10, OUTPUT);

    mcp.digitalWrite(8, LOW);
    mcp.digitalWrite(9, LOW);
    mcp.digitalWrite(10, LOW);

    // ---------------------------------------------
    // LSM6DSV16X初期化
    // ---------------------------------------------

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

    // Accelerometer
    lsm6ds.setAccelDataRate(
        LSM6DSV16X_ODR_AT_7Hz5
    );

    lsm6ds.setAccelFullScale(
        LSM6DSV16X_16g
    );

    // Gyroscope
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

    // ---------------------------------------------
    // AHT21B初期化
    // ---------------------------------------------

    Serial.println("AHT21Bを初期化中...");

    if (!aht.begin())
    {
        Serial.println("初期化失敗");

        while (1)
        {
            delay(100);
        }
    }

    // ---------------------------------------------
    // SDカード初期化
    // ---------------------------------------------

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

    // ---------------------------------------------
    // SDログ用タスク起動
    // ---------------------------------------------

    SDLog_begin();

    // ---------------------------------------------
    // GPS UART初期化
    // ---------------------------------------------

    Serial.println("GPS UARTを初期化中...");

    // SD書き込み中もGPSデータを取りこぼさないよう受信バッファを拡大
    gpsuart.setRxBufferSize(4096);

    gpsuart.begin(
        GPSBaud,
        SERIAL_8N1,
        RXPin,
        TXPin
    );

    // ---------------------------------------------
    // BLE初期化
    // ---------------------------------------------

    BLE_setup();

    // ---------------------------------------------
    // 完了
    // ---------------------------------------------

    canvas.fillScreen(TFT_BLACK);

    canvas.setCursor(0, 0);

    canvas.println("ALL OK");

    canvas.pushSprite(0, 0);

    Serial.println("========================");
    Serial.println("SYSTEM READY");
    Serial.println("========================");
}

// =====================================================
// loop
// =====================================================

void loop()
{
    // ---------------------------------------------
    // GPS UART受信・解析
    // ---------------------------------------------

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
                Nmea_feed(line);
                gps.analyze_sentence(line);
            }

            line = "";
        }
        else if (c != '\r' && line.length() < 200)
        {
            line += c;
        }
    }

    // GPS受信LED
    mcp.digitalWrite(
        8,
        gpsReceiving ? HIGH : LOW
    );

    // ---------------------------------------------
    // BLE GPS送信
    // ---------------------------------------------

    BLE_sendGPS();

    // ---------------------------------------------
    // 入力(記録スイッチ・モード切替キー)
    // ---------------------------------------------

    Input_poll();

    // ---------------------------------------------
    // SDログ記録(バッファ・保存)
    // ---------------------------------------------

    SDLog_update();

    // ---------------------------------------------
    // OLED更新周期
    // ---------------------------------------------

    static uint32_t lastDisplay = 0;

    if (millis() - lastDisplay < 250)
        return;

    lastDisplay = millis();

    canvas.fillScreen(TFT_BLACK);

    // ---------------------------------------------
    // 画面描画(モード別)
    // ---------------------------------------------

    UI_drawScreen();

    // ---------------------------------------------
    // SD記録ステータス(OLED最下段)
    // ---------------------------------------------

    SDLog_drawStatus();
    UI_drawPageIndicator();

    // ---------------------------------------------
    // OLED転送
    // ---------------------------------------------

    canvas.pushSprite(0, 0);
}