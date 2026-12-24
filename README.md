# Hand Logger

High‑performance GPS logger built around the Seeed Studio XIAO ESP32‑S3. The firmware collects GNSS data, IMU information, temperature/humidity, and logs everything to an SD card while optionally streaming raw NMEA sentences over BLE and sending position packets to a Traccar server.

## Hardware Overview

ESP32‑S3 XIAOをメインプロセッサとして使用した、高機能GPSロガーです。

- **GPS**: Air530Z (UART 115200 bps)
- **IMU / Pedometer**: LSM6DSV16X (I²C)
- **Temp/Humidity**: AHT21B (I²C)
- **I/O Expander**: MCP23X17 (I²C) – 3 push‑buttons + status LEDs
- **SD Card**: MicroSD (SPI, FAT32)
- **Display**: SSD1306 OLED 0.96" (I²C)
- **BLE**: NMEA streaming service
- **Wi‑Fi / Traccar**: HTTP/UDP to a Traccar server
- **Power**: USB-C 5V via XIAO

### I2C Wiring
| Device | SDA | SCL |
|--------|-----|-----|
| LSM6DSV16X | GPIO5 | GPIO6 |
| AHT21B | GPIO5 | GPIO6 |
| MCP23X17 | GPIO5 | GPIO6 |
| SSD1306 | GPIO5 | GPIO6 |

### SPI Wiring (SD Card)
| Signal | ESP32‑S3 GPIO |
|--------|---------------|
| CS | GPIO4 |
| SCK | GPIO7 |
| MISO | GPIO8 |
| MOSI | GPIO9 |

## Software Architecture

The firmware is split into a small set of modules, each compiled as a static library by PlatformIO.  The main loop lives in `src/main.cpp` and orchestrates all peripheral drivers.

### Key source files
- **main.cpp** – Entry point: initializes serial/PSRAM, settings, I²C bus, OLED, MCP23X17, LSM6DSV16X, SD card, GPS UART, Wi‑Fi / Traccar, BLE.  The `loop()` reads NMEA sentences, updates the UI, logs to SD, and pushes data to Traccar.
- **bluetooth.h/cpp** – Wraps NimBLE (or Bluefruit) for a single GATT service that streams raw NMEA lines received from the GPS UART.
- **Display.h/cpp** – Controls the SSD1306 OLED.  Renders status screens, menu UI, and debug info.
- **SDcard.h/cpp** – Handles SD card mounting, buffering of log entries, periodic flushes, and error reporting.
- **WiFi_traccar.h/cpp** – Manages Wi‑Fi connectivity (using the ESP32‑S3 Wi‑Fi stack) and posting GPS packets to a Traccar server via HTTP or UDP.  The configuration comes from `config.h`.
- **ConfigMenu.h/cpp** – Provides a tiny on‑screen menu that can change log intervals, enable/disable BLE or Wi‑Fi, and store settings in non‑volatile memory.
- **AppSettings.h/cpp** – Persistent runtime configuration stored in SPIFFS/EEPROM.  Exposes `appSettings` struct used throughout the code.
- **bluetooth.cpp**, **Display.cpp**, **SDcard.cpp**, **WiFi_traccar.cpp**, **ConfigMenu.cpp** – Implementations of the above interfaces.

### External libraries used
- `Adafruit_MCP23X17` – I/O expander driver.
- `LSM6DSV16XSensor` – IMU driver with pedometer support.
- `pygps2` – Lightweight NMEA sentence parser.
- PlatformIO‑managed libraries for NimBLE, SSD1306, and SD.

## Key Features
| Feature | Description |
|---------|-------------|
| GPS logging | Parses GGA/GSV/RMC/NAV data; stores latitude, longitude, altitude, speed, etc. |
| SD card persistence | Buffers log entries in RAM; writes to FAT32 every 60 s (configurable). |
| BLE NMEA streaming | Sends raw NMEA sentences over a single GATT characteristic for external monitoring apps. |
| Traccar integration | Periodically posts `TraccarPosition` packets via HTTP/UDP to a user‑configured server. |
| IMU pedometer | Counts steps using LSM6DSV16X; displays on OLED and logs if desired. |
| SOS button | Long press of the “DOWN” key triggers an SOS packet immediately. |
| OLED UI | Shows GPS status, SD card state, Wi‑Fi connectivity, battery/temperature, etc. |
| Configurable intervals | Log interval, SD flush interval, Traccar send interval all adjustable via the on‑screen menu. |

## Build & Flash
The project is a standard PlatformIO project.
```bash
# build for XIAO ESP32‑S3
echo "pio run -e seeed_xiao_esp32s3"
```
To flash:
```bash
pio run -e seeed_xiao_esp32s3 -t upload
```
Make sure the USB‑CDC driver is installed; no external USB‑to‑serial adapter is required.

## Configuration
Edit `config.h` for Wi‑Fi and Traccar server settings:
```cpp
#define WIFI_SSID "YourSSID"
#define WIFI_PASSWORD "YourPassword"
#define SERVER_URL "http://example.com:5055"
#define DEVICE_ID "hand_logger"
```
Runtime values (log interval, BLE enabled, etc.) are stored in `AppSettings.h` and can be modified via the OLED menu.

## Usage
1. Flash the firmware and power on the XIAO ESP32‑S3.
2. The OLED shows *ALL OK* once booted.
3. Use the three buttons:
   - **SEL** – cycles between display modes or selects a menu item.
   - **UP/DOWN** – navigate the menu; long press triggers SOS.
4. Connect an Android/iOS BLE client to service UUID `XXXXXXXX‑XXXX‑XXXX‑XXXX‑XXXXXXXXXXXX` (see `bluetooth.cpp`).  You will receive raw NMEA lines.
5. When Wi‑Fi is enabled, GPS packets are sent to Traccar every `traccarIntervalMs` milliseconds.
6. Logs appear on the SD card under `/log.txt`.

## Troubleshooting
- **Display not showing** – Verify SDA/SCL pins and I²C address 0x3C.
- **GPS data missing** – Check UART wiring (D7→RX, D6→TX) and power to Air530Z.
- **Traccar errors** – Confirm Wi‑Fi credentials, network connectivity, and server URL.
- **SD card not mounting** – Ensure the SD is FAT32 formatted and CS pin (GPIO4) is wired correctly.

Happy logging! 🚀
