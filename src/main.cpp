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

// UART設定
HardwareSerial gpsuart(1);

static const int RXPin = D7, TXPin = D6;
static const uint32_t GPSBaud = 115200;

// SPI設定
#define SD_CS    4   // D3
#define SD_SCK   7   // D8
#define SD_MISO  8   // D9
#define SD_MOSI  9   // D10


// SSD1306設定(LovyanGFXのLGFX_Device)
class LGFX : public lgfx::LGFX_Device
{
  lgfx::Panel_SSD1306 _panel_instance;
  lgfx::Bus_I2C       _bus_instance;

public:
  LGFX(void)
  {
    auto cfg_bus = _bus_instance.config();
    cfg_bus.i2c_port    = 0;
    cfg_bus.freq_write  = 400000;
    cfg_bus.freq_read   = 400000;
    cfg_bus.pin_sda     = 5;
    cfg_bus.pin_scl     = 6;
    cfg_bus.i2c_addr    = 0x3C;
    
    _bus_instance.config(cfg_bus);
    _panel_instance.setBus(&_bus_instance);

    auto cfg_panel = _panel_instance.config();
    cfg_panel.pin_rst      = -1;
    cfg_panel.panel_width  = 128;
    cfg_panel.panel_height = 64;
    cfg_panel.offset_x     = 0;
    cfg_panel.offset_y     = 0;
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
static uint32_t last_print = 0;

static volatile uint32_t epochs = 0;
static void on_update() { ++epochs; }

pygps2 gps(true, true, true, true, true, true, "GGA", on_update);

// BLE UUID（Nordic UART Service互換）
#define BLE_SERVICE_UUID \
"6E400001-B5A3-F393-E0A9-E50E24DCCA9E"

#define BLE_RX_UUID \
"6E400002-B5A3-F393-E0A9-E50E24DCCA9E"

#define BLE_TX_UUID \
"6E400003-B5A3-F393-E0A9-E50E"

NimBLEServer* bleServer = nullptr;
NimBLECharacteristic* bleTX = nullptr;

bool bleHeaderSent = false;
uint32_t lastBLESend = 0;


uint8_t mputc(uint8_t x, uint8_t y, uint16_t code)
{
    // フォントテーブルから文字コードを検索
    int16_t pos = findcode(code);
    if (pos < 0)
        return 0;
    // 全角・半角の判定
    uint8_t width = isZenkaku(code) ? 8 : 4;
    // フォントデータのアドレスを取得
    const uint8_t* font = getFontTableAddress() + pos * 7;

    // 7行分のフォントデータを描画
    for (uint8_t row = 0; row < 7; row++)
    {
        uint8_t bits = font[row];
        // 横方向のドットを確認
        for (uint8_t col = 0; col < width; col++)
        {
            if (bits & (0x80 >> col))
            {
                canvas.drawPixel(x + col, y + row, TFT_WHITE);
            }
        }
    }

    return width;
}

// 指定位置に文字列表示
void mprint(uint8_t x, uint8_t y, const char* str) {
  uint16_t utf16;
  int8_t   len;
  uint8_t width;
  
  while(1) {
    len = charUTF8toUTF16(&utf16, str); // 先頭文字のutf16コードの取得
    if (!len) 
      break;  // コードエラー   
    width = mputc(x, y, utf16); // 1文字表示
    if (!width)
      break;
    x+=width;
    if (x >= 120) {
      x = 0; y+=8;
    }
    str+=len;
    if (!*str)
      break; // 文末に達した
  }
}

void BLE_setup()
{
    Serial.println("BLE初期化中...");

    NimBLEDevice::init("GPS-LOGGER");

    // 通知データを送信しやすいようMTUを設定
    NimBLEDevice::setMTU(185);

    bleServer = NimBLEDevice::createServer();

    NimBLEService* service =
        bleServer->createService(BLE_SERVICE_UUID);

    // ESP32 → スマートフォン
    bleTX = service->createCharacteristic(
        BLE_TX_UUID,
        NIMBLE_PROPERTY::NOTIFY
    );

    // スマートフォン → ESP32
    service->createCharacteristic(
        BLE_RX_UUID,
        NIMBLE_PROPERTY::WRITE |
        NIMBLE_PROPERTY::WRITE_NR
    );

    service->start();

    NimBLEAdvertising* advertising =
        NimBLEDevice::getAdvertising();

    advertising->addServiceUUID(BLE_SERVICE_UUID);
    advertising->start();

    Serial.println("BLE Advertising Started!");
    Serial.println("Device Name: GPS-LOGGER");
}

void BLE_sendGPS()
{
    // スマートフォンが接続されていない場合
    if (bleServer->getConnectedCount() == 0) {
        bleHeaderSent = false;
        return;
    }

    // GPS情報がない場合
    if (!gps.RMC) {
        return;
    }

    // 1秒周期
    if (millis() - lastBLESend < 1000) {
        return;
    }

    lastBLESend = millis();

    // CSVヘッダーを最初に1回送信
    if (!bleHeaderSent) {
        bleTX->setValue(
            "datetime,latitude,longitude,altitude,"
            "speed_kmh,course,satellites\r\n"
        );

        bleTX->notify();

        bleHeaderSent = true;
    }

    // GPSデータ取得
    String datetime = gps.RMC.local_datetime;

    String latitude = gps.RMC.latitude;
    String longitude = gps.RMC.longitude;

    // GGAから高度を取得
    String altitude = gps.GGA
        ? String(gps.GGA.altitude)
        : "";

    // ノット → km/h
    float kmh =
        gps.RMC.speed_over_ground.toFloat() * 1.852;

    String speed = String(kmh, 2);

    String course = gps.RMC.course_over_ground;

    String satellites =
        String(gps.GSV.num_satellites);

    // CSV生成
    String csv =
        datetime + "," +
        latitude + "," +
        longitude + "," +
        altitude + "," +
        speed + "," +
        course + "," +
        satellites + "\r\n";

    // BLE Notify送信
    bleTX->setValue(csv.c_str());
    bleTX->notify();

    Serial.print("BLE TX: ");
    Serial.print(csv);
}

void SD_about()
{
    Serial.printf("SDカード情報:");
    uint8_t cardType = SD.cardType();
    switch (cardType) {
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
    uint64_t cardSize = SD.cardSize() / (1024 * 1024);
    Serial.print("Card Size: ");
    Serial.print(cardSize);
    Serial.println(" MB");
}

void setup()
{
  Serial.begin(115200);
  delay(1000);
  Wire.begin(5, 6);

  // OLEDの初期化
  Serial.println("LGFXを初期化中...");

  if (!display.init())
  {
      Serial.println("OLED初期化失敗");
      while (1) { delay(100); }
  }

  // Spriteの描画領域を確保
  canvas.setColorDepth(16);

  if (canvas.createSprite(128, 64) == nullptr)
  {
      Serial.println("Sprite作成失敗");
      while (1) { delay(100); }
  }

  // canvasの初期設定
  canvas.fillScreen(TFT_BLACK);
  canvas.setTextSize(1);
  canvas.setTextColor(TFT_WHITE);
  canvas.setCursor(0, 0);

  canvas.println("OLED READY");

  // 実際のOLEDに転送
  canvas.pushSprite(0, 0);

  // MCP23017の初期化(アドレス 0x20)
  Serial.println("MCP23017を初期化中...");
  if (!mcp.begin_I2C(0x20, &Wire)) {
    Serial.println("MCP23017が見つかりませんでした。");
    canvas.setCursor(0, 20);
    canvas.println("初期化失敗");
    while (1) { delay(100); }
  }
  // ボタン入力　設定
  mcp.pinMode(0, INPUT_PULLUP);
  mcp.pinMode(1, INPUT_PULLUP);
  mcp.pinMode(2, INPUT_PULLUP);
  mcp.pinMode(3, INPUT);
  // LED出力　設定
  mcp.pinMode(8, OUTPUT);
  mcp.pinMode(9, OUTPUT);
  mcp.pinMode(10, OUTPUT);

  // LSM6DSV16Xの初期化
  Serial.println("LSM6DSV16Xを初期化中...");
  if (!lsm6ds.begin(Wire, 0x6A))
    {
        Serial.println("初期化失敗");
        while (1)
            ;
    }
  lsm6ds.deviceReset();
  while (!lsm6ds.getDeviceReset())
    {
        delay(1);
    }
      lsm6ds.enableBlockDataUpdate();
    // Set the output data rate and precision of the accelerometer
    lsm6ds.setAccelDataRate(LSM6DSV16X_ODR_AT_7Hz5);
    lsm6ds.setAccelFullScale(LSM6DSV16X_16g);
    // Set the output data rate and precision of the gyroscope
    lsm6ds.setGyroDataRate(LSM6DSV16X_ODR_AT_15Hz);
    lsm6ds.setGyroFullScale(LSM6DSV16X_2000dps);
    // Enable filter settling.
    lsm6ds.enableFilterSettling();
    // Turn on the accelerometer's filter and apply settings.
    lsm6ds.enableAccelLP2Filter();
    lsm6ds.setAccelLP2Bandwidth(LSM6DSV16X_XL_STRONG);
    // Turn on the gyroscope's filter and apply settings.
    lsm6ds.enableGyroLP1Filter();
    lsm6ds.setGyroLP1Bandwidth(LSM6DSV16X_GY_ULTRA_LIGHT);
    // AHT21Bの初期化
    Serial.println("AHT21Bを初期化中...");
    if (!aht.begin()) 
    { 
      Serial.println("初期化失敗");
       for(;;){}
    }
    Serial.println("SDカードを初期化中...");
    pinMode(SD_CS, OUTPUT);
    digitalWrite(SD_CS, HIGH);
    // SD SPI初期化
    SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
    if (!SD.begin(SD_CS, SPI, 400000)) {
        Serial.println("初期化(マウント)失敗");
        return;
    }
    // シリアルにSDカード情報を表示
    SD_about();

    // GPS UART初期化
    Serial.println("GPS UARTを初期化中...");
    gpsuart.begin(GPSBaud, SERIAL_8N1, RXPin, TXPin);
    BLE_setup();

  canvas.setCursor(0, 0);
  canvas.println("ALL OK");
  canvas.pushSprite(0, 0);
}

void loop()
{
    // GPSデータ受信・解析
    while (gpsuart.available()) {
        char c = (char)gpsuart.read();

        if (c == '\n') {
            line.trim();

            if (line.length() > 0) {
                gps.analyze_sentence(line);
            }

            line = "";
        }
        else if (c != '\r' && line.length() < 200) {
            line += c;
        }
    }

    // BLE GPS送信
    BLE_sendGPS();

    // OLED更新周期
    static uint32_t lastDisplay = 0;

    if (millis() - lastDisplay < 250) {
        return;
    }

    lastDisplay = millis();

    // 画面をクリア
    canvas.fillScreen(TFT_BLACK);

    if (gps.RMC) {

        // 緯度
        mprint(0, 0, "イド:");
        mprint(24, 0,
            gps.RMC.latitude.substring(0, 13).c_str());

        // 経度
        mprint(0, 8, "ケイド:");
        mprint(32, 8,
            gps.RMC.longitude.substring(0, 12).c_str());

        // 速度
        mprint(0, 16, "ソクド(km/h):");

        float kmh = gps.RMC.speed_over_ground.toFloat() * 1.852;

        String str_kmh = String(kmh, 1);
        mprint(56, 16, str_kmh.c_str());

        // 方位
        mprint(0, 24, "ホウイ:");
        mprint(32, 24,
            gps.RMC.course_over_ground.c_str());

        // 衛星捕捉数
        mprint(0, 32, "エイセイ:");

        std::string str =
            std::to_string(gps.GSV.num_satellites);

        mprint(40, 32, str.c_str());

        // 時刻
        if (gps.RMC.datetime_valid) {
            mprint(0, 40, "ジコク:");
            mprint(32, 40,
                gps.RMC.local_datetime.c_str());
        }
    }

    // OLEDへ転送
    canvas.pushSprite(0, 0);
}