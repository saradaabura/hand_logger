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

static String buildCsvRow()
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
           satellites + "\r\n";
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
// SDカードログ記録
// -----------------------------------------------------
//  ・MCP23017 GPA3 のスライドスイッチが HIGH の間だけ記録
//  ・GPSデータを1秒ごとにRAMへ貯め、1分ごとにSDへ保存
//  ・スイッチがOFFになったら、1分経過を待たず残りを即保存
//  ・記録中は MCP23017 GPB1(9) のLEDを点灯
//  ・記録を開始するたびに /log_0001.csv, /log_0002.csv ... を新規作成
// =====================================================

#define MCP_PIN_REC_SW  3   // GPA3 : 記録スイッチ (HIGH = 記録)
#define MCP_PIN_SD_LED  9   // GPB1 : SD記録中LED

static const uint32_t SD_FREQ_HZ            = 400000;
static const uint32_t LOG_ROW_INTERVAL_MS   = 1000;    // RAMバッファへ積む周期
static const uint32_t LOG_FLUSH_INTERVAL_MS = 60000;   // SDへ保存する周期
static const size_t   LOG_BUFFER_MAX        = 16384;   // SD異常時にRAMを使い切らないための上限

static bool     sdReady     = false;   // SDカードが使える状態か
static bool     recSwitchOn = false;   // スイッチ状態(チャタリング除去後)
static bool     logSession  = false;   // 記録セッション中か
static bool     logError    = false;   // 直近の保存に失敗しているか
static String   logPath;               // 記録中のファイル名
static String   logBuffer;             // 1分間分のバッファ
static uint32_t lastLogRow  = 0;
static uint32_t lastFlush   = 0;

// -----------------------------------------------------
// SDマウント(再マウント兼用)
// -----------------------------------------------------

static bool SD_mount()
{
    SD.end();

    return SD.begin(SD_CS, SPI, SD_FREQ_HZ);
}

// -----------------------------------------------------
// 記録スイッチ読み取り
// 20ms周期で読み、2回連続で同じ値なら確定(チャタリング除去)
// -----------------------------------------------------

static void SDLog_readSwitch()
{
    static uint32_t lastPoll = 0;
    static bool     prev     = false;

    if (millis() - lastPoll < 20)
        return;

    lastPoll = millis();

    bool now = (mcp.digitalRead(MCP_PIN_REC_SW) == HIGH);

    if (now == prev)
        recSwitchOn = now;

    prev = now;
}

// -----------------------------------------------------
// ログファイル準備(未マウントならマウント、未作成なら新規作成)
// -----------------------------------------------------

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

    f.print(CSV_HEADER);
    f.close();

    logPath = path;

    return true;
}

// -----------------------------------------------------
// バッファ → SD保存
// 失敗した場合はバッファを残し、次の保存周期で再試行する
// -----------------------------------------------------

static bool SDLog_flush()
{
    lastFlush = millis();

    if (!SDLog_prepareFile())
    {
        logError = true;
        Serial.println("SD保存失敗: ファイルを準備できません");
        return false;
    }

    size_t len = logBuffer.length();

    if (len > 0)
    {
        File f = SD.open(logPath, FILE_APPEND);

        if (!f)
        {
            sdReady  = false;
            logError = true;
            Serial.println("SD保存失敗: ファイルを開けません");
            return false;
        }

        size_t written = f.write(
            reinterpret_cast<const uint8_t*>(logBuffer.c_str()),
            len
        );

        f.close();

        // 書けた分だけバッファから除く
        logBuffer.remove(0, written);

        if (written != len)
        {
            sdReady  = false;
            logError = true;
            Serial.println("SD保存失敗: 書き込みが途中で止まりました");
            return false;
        }

        Serial.printf(
            "SD保存: %u bytes -> %s\n",
            (unsigned)len,
            logPath.c_str()
        );
    }

    logError = false;

    return true;
}

// -----------------------------------------------------
// 記録開始(スイッチ OFF → ON)
// -----------------------------------------------------

static void SDLog_start()
{
    logSession = true;
    logError   = false;
    logPath    = "";
    logBuffer  = "";
    logBuffer.reserve(8192);

    lastLogRow = 0;
    lastFlush  = millis();

    if (SDLog_prepareFile())
    {
        Serial.printf("ログ記録開始: %s\n", logPath.c_str());
    }
    else
    {
        logError = true;
        Serial.println("ログ記録開始失敗: SDカードを確認してください");
    }
}

// -----------------------------------------------------
// 記録停止(スイッチ ON → OFF)
// 1分経過を待たず、残りを即保存
// -----------------------------------------------------

static void SDLog_stop()
{
    Serial.println("ログ記録停止: 残りのデータを保存します");

    SDLog_flush();

    logSession = false;
    logError   = false;
    logBuffer  = "";
    logPath    = "";
}

// -----------------------------------------------------
// 1秒ごとにGPSデータをバッファへ追加
// -----------------------------------------------------

static void SDLog_collect()
{
    if (millis() - lastLogRow < LOG_ROW_INTERVAL_MS)
        return;

    if (!gps.RMC)
        return;

    lastLogRow = millis();

    String row = buildCsvRow();

    if (logBuffer.length() + row.length() <= LOG_BUFFER_MAX)
        logBuffer += row;
}

// -----------------------------------------------------
// ログ記録の更新(loopから毎回呼ぶ)
// -----------------------------------------------------

void SDLog_update()
{
    SDLog_readSwitch();

    if (recSwitchOn && !logSession)
        SDLog_start();
    else if (!recSwitchOn && logSession)
        SDLog_stop();

    if (logSession)
    {
        SDLog_collect();

        if (millis() - lastFlush >= LOG_FLUSH_INTERVAL_MS)
            SDLog_flush();
    }

    // SD記録中LED(変化したときだけI2Cへ書き込む)
    static bool ledOn = false;

    bool wantLed = logSession && !logError;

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
    else if (logError)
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
    mcp.pinMode(0, INPUT_PULLUP);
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
    // SDログ記録(スイッチ監視・バッファ・保存)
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
    // GPS表示
    // ---------------------------------------------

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

    // ---------------------------------------------
    // SD記録ステータス(OLED最下段)
    // ---------------------------------------------

    SDLog_drawStatus();

    // ---------------------------------------------
    // OLED転送
    // ---------------------------------------------

    canvas.pushSprite(0, 0);
}