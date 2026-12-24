#pragma once
#include <Arduino.h>
#include <math.h>

// =====================================================
// WiFi_traccar
//   Wi-Fiに接続し、位置情報をTraccarへOsmAndプロトコルで送信する。
//   https://www.traccar.org/osmand/
//
//   ・送信はFreeRTOSの専用タスクで行う。
//     WiFiTraccar_send() はキューに積むだけで、すぐ戻る(ネットワークを待たない)。
//   ・Wi-Fiが切れている間や送信に失敗した間は、位置情報をキューに溜めて
//     つながり次第、古いものから順に送る(キューが満杯なら最も古いものを捨てる)。
//   ・Wi-Fi接続・再接続・時刻同期(SNTP)もすべて専用タスクが行う。
//
// 使い方:
//   TraccarConfig cfg;
//   cfg.ssid      = "my-ap";
//   cfg.password  = "password";
//   cfg.serverUrl = "http://192.168.1.10:5055";   // TraccarのOsmAndポート
//   cfg.deviceId  = "123456";                     // Traccarに登録した識別子
//   WiFiTraccar_begin(cfg);                       // setup()で1回
//
//   TraccarPosition pos;                          // 送りたい値だけ設定する
//   pos.lat = 35.681236;  pos.lon = 139.767125;
//   pos.altitude = 12.3f; pos.speedKmh = 4.5f;
//   pos.bearing = 90;     pos.accuracy = 5; pos.hdop = 0.9f;
//   pos.addInt("satellites", 12);                 // 任意の項目(カスタム属性)
//   WiFiTraccar_send(pos);                        // 呼ぶたびに1件送信
// =====================================================

#define TRACCAR_NO_SIGNAL         INT16_MIN
#define TRACCAR_MAX_ATTRIBUTES    12

// ---------------------------------------------
// 設定(main側で WiFiTraccar_begin() に渡す)
// ---------------------------------------------
struct TraccarConfig
{
    // --- Wi-Fi アクセスポイント ---
    String   ssid;
    String   password;
    uint32_t wifiRetryMs = 15000;     // 接続できないとき、この間隔でつなぎ直す

    // --- Traccarサーバー ---
    String   serverUrl;               // 例 "http://192.168.1.10:5055" / "https://traccar.example.com"
                                      // (http:// を省略した場合は http:// とみなす)
    String   deviceId;                // 端末の識別子(OsmAndの id パラメータ)
    bool     usePost = false;         // true: POST(本文にパラメータ) / false: GET(URLにパラメータ)
    uint32_t httpTimeoutMs = 5000;    // 接続・応答の待ち時間

    // --- HTTPS用(serverUrlが https:// のときだけ使う) ---
    const char* caCert = nullptr;     // サーバー証明書の検証用CA(PEM文字列。呼び出し後も有効な領域を渡すこと)
    bool     insecureTls = false;     // true: 証明書を検証しない(caCert未指定のときに必要)

    // --- 送信内容 ---
    bool     speedInKnots = true;     // true: 速度をノットに変換して送る(Traccarの既定)
                                      // false: km/h のまま送る(サーバー側を km/h 設定にしている場合)
    bool     attachWifiInfo = false;  // true: 接続中のAPのBSSID/RSSIを wifi パラメータに付ける
                                      // (TraccarPosition::wifiMac を指定した場合はそちらを優先)

    // --- 時刻 ---
    // TraccarPosition に時刻が無い場合、送信を依頼した時点の時刻(SNTP)を付ける。
    // 時刻が無いとTraccarは「受信した時刻」を使うため、再送時にずれてしまう。
    bool     useNtp = true;
    String   ntpServer1 = "pool.ntp.org";
    String   ntpServer2 = "time.google.com";

    // --- FreeRTOS ---
    uint16_t queueLength    = 256;    // 溜めておける位置情報の数(一時RAMキュー)
    uint32_t taskStackBytes = 12288;  // HTTPS(TLS)を使うなら大きめに
    uint8_t  taskPriority   = 1;      // loop() と同じ。0にするとIDLEタスクを圧迫するので避ける
};

// ---------------------------------------------
// 基地局情報(cell パラメータ)
// ---------------------------------------------
struct TraccarCell
{
    bool     valid  = false;
    uint16_t mcc    = 0;
    uint16_t mnc    = 0;
    uint32_t lac    = 0;
    uint32_t cellId = 0;
    int16_t  signal = TRACCAR_NO_SIGNAL;   // 受信強度(省略可)
};

struct TraccarAttribute
{
    String key;
    String value;
};

// ---------------------------------------------
// 1件分の位置情報
// 送りたい項目だけ設定する。未設定(NAN / -1 / 空)の項目は送信しない。
// ---------------------------------------------
struct TraccarPosition
{
    // 位置
    double lat = NAN;                 // 緯度(度)    -90〜90
    double lon = NAN;                 // 経度(度)    -180〜180
    float  altitude = NAN;            // 高度(m)
    float  accuracy = NAN;            // 位置精度(m)
    float  hdop     = NAN;            // 水平精度低下率

    // 動き
    float  speedKmh = NAN;            // 速度(km/h)。送信時にノットへ変換(設定で変更可)
    float  bearing  = NAN;            // 進行方位(度)

    // 状態
    int8_t valid    = -1;             // 測位が有効か。-1:送らない 0:false 1:true
    float  battery  = NAN;            // バッテリー残量(%)
    int8_t charging = -1;             // 充電中か。-1:送らない 0:false 1:true
    String driverUniqueId;            // ドライバーID

    // 時刻
    uint32_t timestamp = 0;           // UTCのエポック秒。0なら下の文字列、それも空なら自動(SNTP)
    String   timestampText;           // ISO 8601("2021-01-01T00:00:00Z")など。指定時はこちらを優先

    // 位置の補助情報(GPSが使えないとき、サーバー側での位置推定用)
    TraccarCell cell;
    String      wifiMac;              // "00:11:22:33:44:55"
    int16_t     wifiRssi = TRACCAR_NO_SIGNAL;

    // 任意の項目(Traccarが属性として保存する。例: 衛星数、温度、湿度)
    TraccarAttribute attributes[TRACCAR_MAX_ATTRIBUTES];
    uint8_t          attributeCount = 0;

    bool addText(const char* key, const char* value)
    {
        if (attributeCount >= TRACCAR_MAX_ATTRIBUTES)
            return false;

        attributes[attributeCount].key   = key;
        attributes[attributeCount].value = value;
        attributeCount++;

        return true;
    }

    bool addNumber(const char* key, double value, uint8_t decimals = 2)
    {
        char buf[40];

        snprintf(buf, sizeof(buf), "%.*f", (int)decimals, value);

        return addText(key, buf);
    }

    bool addInt(const char* key, long value)
    {
        char buf[24];

        snprintf(buf, sizeof(buf), "%ld", value);

        return addText(key, buf);
    }
};

// ---------------------------------------------
// 状態(画面表示などに使える)
// ---------------------------------------------
struct TraccarStatus
{
    bool     wifiConnected;
    uint32_t queued;         // 送信待ちの件数
    uint32_t sent;           // 送信成功の累計
    uint32_t failed;         // 送信失敗の累計(再送の失敗も数える)
    uint32_t dropped;        // キュー満杯などで捨てた件数
    int      lastHttpCode;   // 直近のHTTPステータス(負の値は通信エラー)
};

const char* traccarStateText(const TraccarStatus& s);

// ---------------------------------------------
// API
// ---------------------------------------------

// Wi-Fi接続と送信タスクを開始する(setup()で1回呼ぶ。すぐ戻る)
// 設定が足りない場合やタスクを作れない場合は false
bool WiFiTraccar_begin(const TraccarConfig& config);

// 位置情報を1件送信キューに積む。ネットワークを待たずにすぐ戻る。
// 値が不正(緯度経度が範囲外など)、キューに積めない場合は false
bool WiFiTraccar_send(const TraccarPosition& position);

// 最小限の項目だけで送る簡易版
bool WiFiTraccar_send(double lat, double lon,
                      float altitude = NAN, float speedKmh = NAN,
                      float bearing = NAN, float accuracy = NAN,
                      float hdop = NAN);

bool WiFiTraccar_isConnected();

TraccarStatus WiFiTraccar_getStatus();

// UTCの年月日時分秒 → エポック秒(RMCの日付・時刻から timestamp を作るときに使う)
inline uint32_t Traccar_epochFromUtc(int year, int month, int day,
                                     int hour, int minute, int second)
{
    year -= (month <= 2);

    int      era = (year >= 0 ? year : year - 399) / 400;
    unsigned yoe = (unsigned)(year - era * 400);
    unsigned doy = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
    unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;

    long days = (long)era * 146097L + (long)doe - 719468L;

    return (uint32_t)(days * 86400L + hour * 3600L + minute * 60L + second);
}
// Wi-Fi/Traccar送信タスクを実行中に有効・無効化する。
void WiFiTraccar_setEnabled(bool enabled);
bool WiFiTraccar_isEnabled();

extern uint8_t fileBuffer[];
extern size_t receivedSize;

bool get_ephemeris();
