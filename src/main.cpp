#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <LovyanGFX.hpp>
#include <Adafruit_MCP23X17.h>
#include <SparkFun_LSM6DSV16X.h>
#include <PTSolns_AHTx.h>
#include <SD.h>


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

Adafruit_MCP23X17 mcp;

SparkFun_LSM6DSV16X lsm6ds;

sfe_lsm_data_t accelData;
sfe_lsm_data_t gyroData;

PTSolns_AHTx aht;

void SD_about()
{
    Serial.println("SDカード情報:");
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
    Serial.println("初期化失敗");
    while (1) { delay(100); }
  }
  display.fillScreen(TFT_BLACK);
  display.setTextSize(1);
  display.setTextColor(TFT_WHITE);
  display.setCursor(0, 0);

  // MCP23017の初期化(アドレス 0x20)
  Serial.println("MCP23017を初期化中...");
  if (!mcp.begin_I2C(0x20, &Wire)) {
    Serial.println("MCP23017が見つかりませんでした。");
    display.setCursor(0, 20);
    display.println("初期化失敗");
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

  display.setCursor(0, 0);
  display.println("ALL OK");
}

void loop()
{
  // ボタンの状態を読み取る
  bool button1 = !mcp.digitalRead(0); // ボタン1
  bool button2 = !mcp.digitalRead(1); // ボタン2
  bool button3 = !mcp.digitalRead(2); // ボタン3
  float temp;
  float humidity;
  AHTxStatus st = aht.readTemperatureHumidity(temp, humidity, 120);

  display.fillRect(0, 10, 128, 54, TFT_BLACK);
  display.setCursor(0, 10);
  display.print("Button1: ");
  display.println(button1 ? "Pressed" : "Released");
  display.print("Button2: ");
  display.println(button2 ? "Pressed" : "Released");
  display.print("Button3: ");
  display.println(button3 ? "Pressed" : "Released");

  if (st == AHTX_OK) {
    display.print("Temp: ");
    display.print(temp);
    display.println(" C");
    display.print("Humidity: ");
    display.print(humidity);
    display.println(" %");
  } else {
    display.println("AHTx Error");
  }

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
        display.println("Accelerometer: ");
        display.print("X: ");
        display.print(accelData.xData);
        display.print(" ");
        display.print("Y: ");
        display.print(accelData.yData);
        display.println("Gyroscope: ");
        display.print("X: ");
        display.print(gyroData.xData);
        display.print(" ");
        display.print("Y: ");
        display.print(gyroData.yData);
        display.println(" ");
        display.print("Z: ");
        display.print(gyroData.zData);
        display.println(" ");
    }
    */

  delay(70);
}