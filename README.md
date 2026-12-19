# クレジット表記

[misakifont](https://github.com/Tamakichi/Arduino-misakiUTF16)を使っています

デバイスの回路図は[回路図v1.0.7](./schematic/hand_logger_v1.0.7.pdf)を確認

# 概要
　高機能GPSロガー  
ESP32 S3 XIAOの高機能性を活かし、I2Cによる多数の機器との接続、Wi-Fi/BLEによるロガーを実現しています。

# システムコンポーネント
**メインプロセッサ**  
- esp32 s3 XIAO
**入出力**  
センサ  
- LSM6DSV16X
- Air530Z
- AHT21B  
IO エキスパンダ  
- MCP23017  
    入力  
    - UP
    - DOWN
    - SEL  
    出力  
    - GPS(UART)受信ステータス
    - 記録(ロガー)ステータス
    - SD書き込みステータス  
SDカード  
- Hirose MicroSD card slot
    - 32GB  
ディスプレイ
- OLED 0.96 128x64 (Blue Ver)
# 機能
このGPSロガーには多数の機能がありますから、いくつかのセクションに分けて説明します。
## Bluetooth送信
　このロガーはGPS UARTから受信したデータ(NMEA)をBLEで送信することができます。標準のBLEからUARTへの送信は対応していません。  
## 記録・送信(ロガー)
　このロガーでは、大きく2つの方法で位置情報をロギングします。信頼性の高いSDカード、データ共有性に優れるTraccar Serverに記録できます。同時に記録ができ、その間隔はユーザが設定できます。  
### SDカード
**説明**  
　SDカードに位置情報などを記録します。先述の通り、ロギング間隔を指定できます。デフォルトでは、10sごとに位置をRAMに保存し、60sごとにSDに書き込みを行います。これはSDの寿命を削らないようにするためです。
**記録情報**  
- 温湿度
- 経度・緯度
- 高度
- 速度  
## Traccar Client(Wi-Fi Only)
**説明**
　ユーザがconfig.hで指定するTraccar ServerにOsmAndプロトコルで、位置情報を送信します。  
**記録情報**  
- 経度・緯度
- 高度
**その他機能**  
- SOS通知機能
# ディスプレイ表示機能
## メイン画面