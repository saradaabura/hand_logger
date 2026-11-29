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

// UART設定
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


  canvas.setCursor(0, 0);
  canvas.println("ALL OK");
  canvas.pushSprite(0, 0);
}

void loop()
{
    // =====================================
    // 1. GPSデータ受信
    // =====================================

    while (gpsuart.available()) {
        char c = (char)GPS_SERIAL.read();
        if (c == '\n') {
            line.trim();                                   // readline().strip() 相当
            if (line.length() > 0) gps.analyze_sentence(line);
            line = "";
        } else if (c != '\r' && line.length() < 200) {
            line += c;
        }
    }


    static uint32_t lastDisplay = 0;
    if (millis() - lastDisplay < 250)
        return;
    lastDisplay = millis();
    char line[64];
    canvas.fillScreen(TFT_BLACK);
    mprint(0, 24, line);
    canvas.pushSprite(0, 0);
    if (millis() - last_print >= 1000) {
        last_print = millis();
        if (gps.RMC) {                                     // Python の `if gnss.RMC:` 相当
            Serial.print("Lat: ");
            Serial.print(gps.RMC.latitude);                // 度 (String)。例 "35.71872427966666666666666667"
            Serial.print(" Lon: ");
            Serial.print(gps.RMC.longitude);
            Serial.print(" Speed: ");
            Serial.print(gps.RMC.speed_over_ground);      // ノット (String)
            Serial.print(" Course: "); 
            Serial.print(gps.RMC.course_over_ground);
            Serial.print(" Satellites: ");
            Serial.print(gps.GSV.num_satellites);
            
            if (gps.RMC.datetime_valid) {
                Serial.print("  local: ");
                Serial.print(gps.RMC.local_datetime);
            }
            Serial.println();
    }
}
/*
美咲フォントテスト
void loop()
{
    bool button1 = !mcp.digitalRead(0);
    bool button2 = !mcp.digitalRead(1);
    bool button3 = !mcp.digitalRead(2);

    canvas.fillScreen(TFT_BLACK);

    // Misakiフォントで日本語を描画
    mprint(0, 0, "ボタン状態:");
    mprint(0, 8, button1 ? "ボタン1: オン" : "ボタン1: オフ");
    mprint(0, 16, button2 ? "ボタン2: オン" : "ボタン2: オフ");
    mprint(0, 24, button3 ? "ボタン3: オン" : "ボタン3: オフ");

    // OLEDに転送
    canvas.pushSprite(0, 0);

    delay(70);
}

*/
/*
テスト動作
void loop()
{
  // ボタンの状態を読み取る
  bool button1 = !mcp.digitalRead(0); // ボタン1
  bool button2 = !mcp.digitalRead(1); // ボタン2
  bool button3 = !mcp.digitalRead(2); // ボタン3
  float temp;
  float humidity;
  AHTxStatus st = aht.readTemperatureHumidity(temp, humidity, 120);

  canvas.fillScreen(TFT_BLACK);
  canvas.setCursor(0, 0);
  canvas.print("Button1: ");
  canvas.println(button1 ? "Pressed" : "Released");
  canvas.print("Button2: ");
  canvas.println(button2 ? "Pressed" : "Released");
  canvas.print("Button3: ");
  canvas.println(button3 ? "Pressed" : "Released");

  if (st == AHTX_OK) {
    canvas.print("Temp: ");
    canvas.print(temp);
    canvas.println(" C");
    canvas.print("Humidity: ");
    canvas.print(humidity);
    canvas.println(" %");
  } else {
    canvas.println("AHTx Error");
  }

  canvas.pushSprite(0, 0);

  /*
  IMU使うとき用に...
  if (lsm6ds.checkStatus())
    {
        lsm6ds.getAccel(&accelData);
        lsm6ds.getGyro(&gyroData);
        Serial.print("Accelerometer: ");
        Serial.print("X: ");
        Serial.print(accelData.xData);
        Serial.print(" ");
        Serial.print("Y: ");
        Serial.print(accelData.yData);
        Serial.print(" ");
        Serial.print("Z: ");
        Serial.print(accelData.zData);
        Serial.println(" ");
        Serial.print("Gyroscope: ");
        Serial.print("X: ");
        Serial.print(gyroData.xData);
        Serial.print(" ");
        Serial.print("Y: ");
        Serial.print(gyroData.yData);
        Serial.print(" ");
        Serial.print("Z: ");
        Serial.print(gyroData.zData);
        Serial.println(" ");
        // OLEDに表示
        canvas.println("Accelerometer: ");
        canvas.print("X: ");
        canvas.print(accelData.xData);
        canvas.print(" ");
        canvas.print("Y: ");
        canvas.print(accelData.yData);
        canvas.println("Gyroscope: ");
        canvas.print("X: ");
        canvas.print(gyroData.xData);
        canvas.print(" ");
        canvas.print("Y: ");
        canvas.print(gyroData.yData);
        canvas.println(" ");
        canvas.print("Z: ");
        canvas.print(gyroData.zData);
        canvas.println(" ");
    }
    

  delay(70);
}
*/
