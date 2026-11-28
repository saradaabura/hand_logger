#include <Arduino.h>
#include <Wire.h>
#include <LovyanGFX.hpp>
#include <Adafruit_MCP23X17.h>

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
  display.setRotation(2);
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

  display.setCursor(0, 20);
  display.println("ALL OK");
}

void loop()
{
  // ボタンの状態を読み取る
  bool button1 = !mcp.digitalRead(0); // ボタン1
  bool button2 = !mcp.digitalRead(1); // ボタン2
  bool button3 = !mcp.digitalRead(2); // ボタン3
  display.fillRect(0, 40, 128, 24, TFT_BLACK);
  display.setCursor(0, 40);
  display.print("Button1: ");
  display.println(button1 ? "Pressed" : "Released");
  display.print("Button2: ");
  display.println(button2 ? "Pressed" : "Released");
  display.print("Button3: ");
  display.println(button3 ? "Pressed" : "Released");

  delay(70);
}