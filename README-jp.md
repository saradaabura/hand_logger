# Hand Logger（ハンドロガー）

Seeed Studio XIAO ESP32‑S3 をベースにした高機能 GPS ロガー。GNSS データ、IMU 情報、温湿度を取得し、SD カードへログを書き込みつつ BLE で NMEA をストリーミングし、Traccar サーバへ位置情報を送信します。

## ハードウェア概要

- ESP32‑S3 XIAO（メインプロセッサ）
- GPS：Air530Z（UART 115200 bps）
- IMU / 歩数計：LSM6DSV16X（I²C）
- 温湿度センサ：AHT21B（I²C）
- I/O エキスパンダ：MCP23X17（I²C）― 3 つの押しボタン＋ステータス LED
- SD カード：MicroSD（SPI、FAT32）
- OLED：SSD1306 0.96"（I²C）
- BLE：NMEA ストリームサービス
- Wi‑Fi / Traccar：HTTP/UDP で Traccar サーバへ送信
- 電源：USB‑C 5V

### I2C 配線
| デバイス | SDA | SCL |
|----------|-----|-----|
| LSM6DSV16X | GPIO5 | GPIO6 |
| AHT21B | GPIO5 | GPIO6 |
| MCP23X17 | GPIO5 | GPIO6 |
| SSD1306 | GPIO5 | GPIO6 |

### SPI 配線（SD カード）
| シグナル | ESP32‑S3 GPIO |
|----------|---------------|
| CS | GPIO4 |
| SCK | GPIO7 |
| MISO | GPIO8 |
| MOSI | GPIO9 |

## ソフトウェア構成
ファームウェアは PlatformIO による静的ライブラリ化を前提としたモジュールで構成されています。メインループは `src/main.cpp` にあり、全ての周辺機器を統括します。

### 主なソースファイル
- **main.cpp** – 初期化（Serial/PSRAM, 設定, I²C, OLED, MCP23X17, LSM6DSV16X, SD カード, GPS UART, Wi‑Fi / Traccar, BLE）を行い、`loop()` で NMEA を読み込み UI 更新・ログ書き込み・Traccar 送信を実施します。
- **bluetooth.h/cpp** – NimBLE（または Bluefruit）をラップし、GPS UART から受信した生の NMEA 行を BLE GATT で配信します。
- **Display.h/cpp** – SSD1306 OLED を制御。ステータス画面・メニュー UI を描画します。
- **SDcard.h/cpp** – SD カードマウント、ログバッファリング、周期的フラッシュを管理し、エラー状態も報告します。
- **WiFi_traccar.h/cpp** – Wi‑Fi 接続と Traccar サーバへの HTTP/UDP 送信を担当。設定は `config.h` に記述。
- **ConfigMenu.h/cpp** – OLED 上の簡易メニューでログ間隔・BLE・Wi‑Fi の有効化などを変更し、永続化します。
- **AppSettings.h/cpp** – SPIFFS/EEPROM へ保存される実行時設定。`appSettings` 構造体として全コードに渡ります。

### 外部ライブラリ
- `Adafruit_MCP23X17`
- `LSM6DSV16XSensor`
- `pygps2`
- PlatformIO ライブラリ（NimBLE, SSD1306, SD）

## 主な機能
| 機能 | 内容 |
|------|------|
| SD ロギング | GGA/GSV/RMC などを解析し緯度・経度・高度・速度等を取得、ロギングします。 |
| BLE NMEA ストリーム | 受信したNMEAをBLEで配信します |
| Traccar 送信 | HTTP/UDP で Traccar サーバへ位置情報パケットを定期送信。 |
| IMU 歩数計 | LSM6DSV16X のペドメータ機能を利用し歩数をカウントし、OLEDに表示します。 |
| SOS ボタン | DOWN キーの長押しで即座に SOS パケット送信。 |
| OLED UI | GPS 状態・SD カード状態・Wi‑Fi 接続状況などを表示。 |
| 設定可能な間隔 | ログ間隔・SD フラッシュ間隔・Traccar 送信間隔をメニューから変更可。 |
| AGNSSによるTTFTの短縮 | AT系GPS受信機(ex Air530Z)においてネット上のエフェメリスを受信機にダウンロードできます。 |
| 温湿度 | OLED UIと被りますが、環境情報を表示できます。 |
## ビルド & フラッシュ
```bash
# XIAO ESP32‑S3 用にビルド
pio run -e seeed_xiao_esp32s3

# フラッシュ
pio run -e seeed_xiao_esp32s3 -t upload
```
USB‑CDC ドライバがインストールされていれば、外部 USB‑to‑Serial アダプタは不要です。

## 設定
`config.h` で Wi‑Fi と Traccar サーバの設定を行います。
```cpp
#define WIFI_SSID      "YourSSID"
#define WIFI_PASSWORD  "YourPassword"
#define SERVER_URL     "http://example.com:5055"
#define DEVICE_ID      "hand_logger"
```
実行時に変更可能な値（ログ間隔・BLE 有効化等）は `AppSettings.h` に保存され、OLED メニューから編集できます。

## 使い方
1. ファームウェアを書き込み、XIAO ESP32‑S3 を電源投入。  
2. OLED が *ALL OK* と表示されたら起動完了。  
3. ボタン操作：
   - **SEL** – 表示モード切替 / メニュー項目選択。
   - **UP/DOWN** – メニュー移動、長押しで SOS。
4. Android/iOS の BLE クライアントを接続すると、生の NMEA 行が受信できます（サービス UUID は `bluetooth.cpp` を参照）。  
5. Wi‑Fi が有効化されていれば、Traccar へ位置情報が定期送信。  
6. SD カードには `/log.txt` にログが保存。

## トラブルシューティング
| 症状 | 原因 | 対策 |
|------|------|------|
| OLED が点灯しない | I²C 配線またはアドレス 0x3C の確認。 | SDA/SCL を再接続、`Display.h` のアドレスを確認。 |
| GPS データが取得できない | UART 配線（D7↔RX, D6↔TX）または電源不足。 | 配線・電圧を確認。 |
| Traccar 接続失敗 | Wi‑Fi 設定ミス、サーバ URL が誤っている。 | `config.h` を再確認し、ネットワークをテスト。 |
| SD カードがマウントされない | FAT32 でフォーマットされていない、CS ピン (GPIO4) の接続不良。 | SD を FAT32 に再フォーマット、ピンを確認。 |

## ToDo
- 設定項目の追加
- バッテリ残量の可視化(ハードウェア&ソフトウェア)
- OsmAndによるカスタムパラメータの追加
- ウォッチドッグタイマーによる安定性向上
