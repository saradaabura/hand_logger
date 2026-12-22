# 高機能GPSロガー (Hand Logger)

## クレジット表記

- [Arduino-misakiUTF16](https://github.com/Tamakichi/Arduino-misakiUTF16) を使用しています。
- デバイスの回路図については [回路図 v1.0.7](./schematic/hand_logger_v1.0.7.pdf) を参照してください。

## 概要

ESP32-S3 XIAOをメインプロセッサとして使用した、高機能GPSロガーです。

ESP32-S3の処理能力と豊富な通信機能を活用し、I2Cによる複数の周辺機器との接続や、Wi-Fi・Bluetooth Low Energy (BLE) を利用した位置情報の記録・送信を実現しています。

位置情報はSDカードへのローカル保存とTraccar Serverへのネットワーク送信に対応しています。また、GPSから受信したNMEAセンテンスをBLE経由で外部機器へ送信する機能も備えています。

## システムコンポーネント

### メインプロセッサ

- Seeed Studio XIAO ESP32-S3 Standard

### IMU

- LSM6DSV16X
- I2C接続

### GPS

- Air530Z
- UART接続 (115200 bps)

### 温湿度センサー

- AHT21B
- I2C接続

### I/Oエキスパンダー

- MCP23017
- I2C接続
- I2Cアドレス：0x20

#### 入力

- UP
- DOWN
- SEL

各入力はアクティブLowで動作します。

#### 出力

- GPS (UART) 受信ステータス
- ロガー動作ステータス
- SDカード書き込みステータス

各ステータスはLEDで表示します。

### SDカード

- Hirose製 MicroSDカードスロット
- 32GB SDHCカードで動作確認
- FAT32
- SPI接続

### ディスプレイ

- SSD1306
- 0.96インチ OLED
- 128×64ピクセル
- Blue Version
- I2C接続

### I2C接続情報

I2Cバスは以下の設定で動作します。

| 項目 | 設定 |
|---|---|
| SDA | GPIO5 |
| SCL | GPIO6 |
| 通信速度 | 400 kHz |

各デバイスのI2Cアドレスは以下のとおりです。

| デバイス | I2Cアドレス |
|---|---|
| LSM6DSV16X | 0x6A |
| AHT21B | 0x38 |
| MCP23017 | 0x20 |
| SSD1306 | 0x3C |

### SDカード SPI接続情報

| 信号 | ESP32-S3 GPIO |
|---|---:|
| CS | GPIO4 |
| SCK | GPIO7 |
| MISO | GPIO8 |
| MOSI | GPIO9 |

## 機能

本GPSロガーには複数の機能があります。それぞれの機能について説明します。

### Bluetooth Low Energy (BLE) 送信

GPSモジュールのUARTから受信したNMEAセンテンスを、BLE経由で外部機器へ送信できます。

この機能はGPSから受信したNMEAデータを外部へ配信するためのものであり、BLEから受信したデータをGPSのUARTへ送信する機能には対応していません。

主な仕様：

- GPS UARTから受信したNMEAセンテンスをBLEで送信
- NMEAセンテンスの内容を変更せずに配信
- BLEによる一方向のデータ送信

BLEクライアント側では、BLE対応のGATTクライアントアプリを使用して接続してください。

### 記録・送信（ロガー）

位置情報の記録には、大きく分けて2つの方法があります。

1. SDカードへのローカル記録
2. Traccar Serverへのネットワーク送信

これらは同時に動作させることができます。

記録・送信の間隔はアプリケーションの設定に従います。

#### SDカードへの記録

**説明**

GPSから取得した位置情報や温湿度などの情報をSDカードへ記録します。

SDカードへの頻繁な書き込みを抑制するため、位置情報を一定間隔でRAM上に蓄積し、設定された間隔でSDカードへ書き込みます。

標準設定では以下の動作を行います。

- 10秒ごとに位置情報をRAMへ蓄積
- 60秒ごとにSDカードへ書き込み

SDカードへの書き込み間隔は設定から30秒または60秒に変更できます。

この方式はSDカードへの書き込み回数を抑えることを目的としています。

ただし、SDカードへ書き込む前に電源が切れた場合、RAM上に残っている未書き込みデータは失われる可能性があります。

**記録情報**

- 温度
- 湿度
- 経度
- 緯度
- 高度
- 速度

#### Traccar Client（Wi-Fi Only）

**説明**

Wi-Fiを利用して、指定したTraccar Serverへ位置情報を送信します。

送信にはOsmAndプロトコルを使用します。

接続先のTraccar ServerやデバイスIDなどは `config.h` で設定します。

**送信情報**

- 経度
- 緯度
- 高度

**その他の機能**

- SOS通知機能
- Traccar Serverへの位置情報送信

Traccar Server側には対象デバイスを事前に登録しておく必要があります。

### AGNSS（補助GNSS）

**説明**

Wi-Fiを利用してインターネット上からエフェメリスデータを取得し、対応するGPSモジュールへ転送する機能です。

エフェメリスデータをあらかじめ受信機へ転送することで、衛星情報の取得を補助し、測位開始までの時間短縮を目的としています。

本機能は対応するGNSS受信機と通信方式に依存します。AT6558RやAT6668など、実装で対応している受信機を対象とします。

**動作条件**

- 有効なWi-Fi接続があること
- 対応するGPSモジュールが接続されていること
- エフェメリスデータの配布元にアクセスできること
- GPSモジュールとのUART通信が正常に行えること

※対応モジュールやデータ形式は、実際のファームウェア実装に従います。

### ディスプレイ表示機能

OLEDディスプレイには、GPSの動作状態や位置情報などを表示します。

#### 正常画面

<img src="images/running_logger.png" alt="正常に動作しているときのOLED描画" width="300" style="image-rendering: pixelated;">

> 画像はイメージ図です。

正常に起動すると、上記のような画面を表示します。

主な表示情報：

- GPSの測位状態
- 経度・緯度
- 高度
- 速度
- 衛星情報
- GPS時刻
- SDカードへの記録ステータス
- Wi-Fiの接続ステータス

画面下部には、SDカードへの記録状態や、Traccar・エフェメリスデータの取得に使用するWi-Fiの状態が表示されます。

#### エラー画面

<img src="images/No_gps_device.png" alt="GPSに関するエラー画面" width="300" style="image-rendering: pixelated;">

> 画像はイメージ図です。

GPSモジュールから一定時間NMEAセンテンスを受信できない場合、GPS通信エラー画面を表示します。

この画面では通常の操作を行えません。GPSモジュールの接続状態を確認してください。

**主な原因**

- GPSのUART配線が間違っている
- GPSモジュールに電源が供給されていない
- GPSモジュールがNMEAセンテンスを出力していない
- UARTのボーレートが一致していない
- GPSモジュールが故障している

なお、NMEAセンテンスを正常に受信できていても、衛星を捕捉できていない場合は測位できません。GPS通信エラーと測位不能は異なる状態です。

## ビルドとフラッシュ

本プロジェクトでは、Visual Studio CodeとPlatformIOを使用してビルド・アップロードを行います。

### 必要な環境

- Visual Studio Code
- PlatformIO IDE
- ESP32向けPlatformIOプラットフォーム
- USBデータ通信対応ケーブル

### ビルド

VS Codeでプロジェクトを開き、ターミナルから以下のコマンドを実行します。

```bash
# ビルド
pio run -e seeed_xiao_esp32s3
```

### ESP32-S3への書き込み

XIAO ESP32-S3をUSB接続した状態で、以下を実行します。

```bash
pio run -e seeed_xiao_esp32s3 -t upload
```

### 注意点

- **USBドライバ**：XIAO ESP32-S3はESP32-S3内蔵のUSB機能を使用します。外付けUSBシリアル変換チップは搭載していません。通常、USB CDC通信にはWindows標準のドライバを利用できます。
- **ボード設定**：`platformio.ini` では `board = seeed_xiao_esp32s3` を使用します。
- **USBケーブル**：充電専用ではなく、データ通信に対応したUSBケーブルを使用してください。

## 設定ファイル（`config.h`, `AppSettings.h`）のカスタマイズ

本プログラムには、ネットワークやアプリケーションの設定を行うヘッダーファイルがあります。

### config.h

Wi-FiやTraccar Serverなど、ネットワーク関連の設定を行います。

| 項目 | 説明 |
|---|---|
| Wi-Fi SSID | 接続するWi-Fiネットワーク名 |
| Wi-Fi Password | Wi-Fiのパスワード |
| SERVER_URL | Traccar Serverの接続先 |
| DEVICE_ID | Traccarに登録したデバイスID |

設定例：

```cpp
#define WIFI_SSID "MyWiFi"
#define WIFI_PASSWORD "MyPassword"
#define SERVER_URL "http://example.com:5055"
#define DEVICE_ID "hand_logger"
```

※実際のマクロ名はプロジェクト内の `config.h` に従ってください。

### AppSettings.h

アプリケーションの動作設定を定義・管理します。

主な設定項目：

- ロギング間隔
- SDカードへの書き込み間隔
- Bluetoothの有効・無効
- Wi-Fiの有効・無効

`extern AppSettings appSettings;` は変数の外部宣言であり、この行自体が設定値ではありません。

設定の初期値を変更する場合は、`appSettings` の実際の定義・初期化を行っているソースコードも確認してください。

## Traccar Serverへの接続テスト

Traccar Serverへの接続を確認する場合は、以下を確認してください。

1. Wi-Fiが有効になっていることを確認します。
2. Wi-Fiネットワークに正常に接続できることを確認します。
3. `config.h` のサーバURLとデバイスIDが正しいことを確認します。
4. `WiFiTraccar_begin()` の戻り値を確認します。
5. `WiFiTraccar_getStatus()` が `TRACCAR_STATUS_CONNECTED` を返すことを確認します。
6. Traccar Server側に対象デバイスが登録されていることを確認します。

Traccar Serverに登録されているデバイスのUnique IDと、プログラム側のデバイスIDが一致している必要があります。

## Bluetooth Low Energy (BLE) の利用

BLE機能を使用すると、GPS UARTから受信したNMEAセンテンスを外部機器へ送信できます。

### 接続方法

BLEに対応したGATTクライアントアプリを使用します。

- **Android**：nRF ConnectなどのBLEクライアントアプリを使用します。
- **iOS**：LightBlueなどのBLEクライアントアプリを使用します。

接続後、対象のBLEサービスにある送信用Characteristicを確認し、データの受信を行ってください。

本機能はBLEによるNMEAデータの一方向送信です。BLEから送信したデータをGPSのUARTへ転送する機能には対応していません。

### BLEの有効・無効

Bluetooth機能は `bluetooth.h` の以下の関数で制御します。

```cpp
Bluetooth_setEnabled(true);  // 有効化
Bluetooth_setEnabled(false); // 無効化
```

※BLEサービスやCharacteristicのUUIDについては、実際のプログラムで定義されている値を参照してください。

## SDカードのフォーマット

SDカードはFAT32形式で使用します。

- ファイルシステム：FAT32
- 動作確認済み容量：32GB

SDカードのファイルシステムが破損している場合、ロギングに失敗する可能性があります。

### Windowsでの検査

管理者権限のターミナルで以下を実行します。

```powershell
chkdsk E: /f
```

`E:` は実際のSDカードのドライブ文字に置き換えてください。

SDカードをフォーマットする場合は、必要なデータをバックアップしてからFAT32でフォーマットしてください。

## GPSモジュール（Air530Z）の接続

GPSモジュールはESP32-S3のUART1に接続します。

### UART接続表

| GPSモジュール | XIAO ESP32-S3 | ESP32-S3 GPIO |
|---|---|---:|
| TX | D7 (RX) | GPIO44 |
| RX | D6 (TX) | GPIO43 |
| GND | GND | - |
| VCC | 3.3V | - |

GPSモジュールのTXとESP32-S3のRX、GPSモジュールのRXとESP32-S3のTXを交差して接続してください。

### 通信設定

| 項目 | 設定 |
|---|---|
| UART | UART1 |
| ボーレート | 115200 bps |

GPSモジュールの動作状況を確認する場合は、プログラム側のデバッグ出力を有効にし、USBシリアルモニタからGPSの受信内容を確認してください。

なお、GPSのUARTポートである `gpsuart` はESP32-S3内部のUARTであり、USBシリアルモニタから直接監視できるものではありません。プログラム側でUSBシリアルへのデバッグ出力が必要です。

## エフェメリス（AGNSS）のダウンロード

Wi-Fiを利用してインターネットからエフェメリスデータを取得し、対応するGPSモジュールへ転送します。

### 動作条件

- Wi-Fiに接続されていること
- エフェメリスデータの配布元にアクセスできること
- GPSモジュールがAGNSSのデータ転送に対応していること
- UART通信が正常に行えること

対応するGPSモジュールやデータ形式は、ファームウェアの実装に依存します。

## トラブルシューティング

| 現象 | 主な原因 | 対処 |
|---|---|---|
| GPSが認識されない | UART配線不良、電源不足、ボーレート不一致 | 配線と電源を確認し、GPSの通信速度を115200bpsに設定 |
| GPSの測位ができない | 衛星を捕捉できていない | 屋外など、衛星信号を受信しやすい場所で確認 |
| Traccar接続失敗 | サーバURLやデバイスIDの不一致、Wi-Fi未接続 | `config.h` とWi-Fi接続状態を確認 |
| SDカード書き込み失敗 | FAT32以外の形式、ファイルシステム破損、カードの接触不良 | FAT32で再フォーマットし、SDカードの接続状態を確認 |
| BLEデータ受信不可 | BLE無効化、接続失敗、Characteristicの購読未設定 | `Bluetooth_setEnabled(true)` とBLEクライアント側の設定を確認 |
| 温湿度が取得できない | I2C配線不良、センサーの接続不良 | SDA・SCL・電源・I2Cアドレスを確認 |
| OLEDに表示されない | I2C配線不良、アドレス不一致 | I2C接続とSSD1306のアドレスを確認 |

## 貢献

バグ報告や機能追加の提案は、GitHub Issuesからお願いします。

プルリクエストを作成する場合は、以下のコマンドで静的解析を実行し、問題がないことを確認してください。

```bash
pio check -e seeed_xiao_esp32s3
```

また、ビルドが正常に完了することも確認してください。

```bash
pio run -e seeed_xiao_esp32s3
```

動作確認を行ったうえで、プルリクエストを送信してください。
