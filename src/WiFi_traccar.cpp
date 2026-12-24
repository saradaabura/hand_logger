#include "WiFi_traccar.h"
#include "SDcard.h"

#include <WiFi.h>
#include <WiFiClient.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <time.h>
#include <new>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <config.h>

// =====================================================
// 内部状態
// =====================================================

static TraccarConfig cfg;                       // begin()でコピー。以降は読み取りのみ
static QueueHandle_t sendQueue = nullptr;       // 要素は String*(送信するクエリ文字列)
static TaskHandle_t  traccarTaskHandle = nullptr;

static volatile bool     wifiUp       = false;
static volatile bool     wifiEnabled  = true;
static volatile uint32_t statSent     = 0;
static volatile uint32_t statFailed   = 0;
static volatile uint32_t statDropped  = 0;
static volatile int      statLastCode = 0;

// 時刻がSNTPで合っているとみなす下限(2023-11-14)
static const time_t TIME_VALID_AFTER = 1700000000;

// =====================================================
// OsmAndパラメータ(クエリ文字列)の組み立て
// 呼び出し側(main)のタスクで行う。軽い文字列処理だけ。
// =====================================================

static void appendEncoded(String& out, const char* s)
{
    static const char hex[] = "0123456789ABCDEF";

    for (; *s; s++)
    {
        unsigned char c = (unsigned char)*s;

        if ((c >= 'A' && c <= 'Z') ||
            (c >= 'a' && c <= 'z') ||
            (c >= '0' && c <= '9') ||
            c == '-' || c == '_' || c == '.' || c == '~')
        {
            out += (char)c;
        }
        else
        {
            out += '%';
            out += hex[c >> 4];
            out += hex[c & 0x0F];
        }
    }
}

static void addParam(String& q, const char* key, const char* value)
{
    if (q.length() > 0)
        q += '&';

    appendEncoded(q, key);
    q += '=';
    appendEncoded(q, value);
}

static void addNumberParam(String& q, const char* key, double value, int decimals)
{
    char buf[40];

    snprintf(buf, sizeof(buf), "%.*f", decimals, value);

    addParam(q, key, buf);
}

// 送るものが無い・値が不正なら false
static bool buildQuery(const TraccarPosition& p, String& q)
{
    bool hasLat = !isnan(p.lat);
    bool hasLon = !isnan(p.lon);

    if (hasLat != hasLon)
        return false;

    if (hasLat && (p.lat < -90.0 || p.lat > 90.0 ||
                   p.lon < -180.0 || p.lon > 180.0))
        return false;

    bool hasWifi = (p.wifiMac.length() > 0);

    if (!hasLat && !p.cell.valid && !hasWifi && p.attributeCount == 0)
        return false;

    q = "";
    q.reserve(256);

    // id
    addParam(q, "id", cfg.deviceId.c_str());

    // timestamp
    if (p.timestampText.length() > 0)
    {
        addParam(q, "timestamp", p.timestampText.c_str());
    }
    else if (p.timestamp > 0)
    {
        addNumberParam(q, "timestamp", (double)p.timestamp, 0);
    }
    else
    {
        time_t now = time(nullptr);

        if (now > TIME_VALID_AFTER)
            addNumberParam(q, "timestamp", (double)now, 0);
    }

    // valid
    if (p.valid >= 0)
        addParam(q, "valid", p.valid ? "true" : "false");

    // 位置
    if (hasLat)
    {
        addNumberParam(q, "lat", p.lat, 7);
        addNumberParam(q, "lon", p.lon, 7);
    }

    // 速度(OsmAndの既定の単位はノット)
    if (!isnan(p.speedKmh))
    {
        double v = cfg.speedInKnots ? p.speedKmh / 1.852 : p.speedKmh;

        addNumberParam(q, "speed", v, 2);
    }

    if (!isnan(p.bearing))
        addNumberParam(q, "bearing", p.bearing, 1);

    if (!isnan(p.altitude))
        addNumberParam(q, "altitude", p.altitude, 1);

    if (!isnan(p.accuracy))
        addNumberParam(q, "accuracy", p.accuracy, 1);

    if (!isnan(p.hdop))
        addNumberParam(q, "hdop", p.hdop, 2);

    if (!isnan(p.battery))
        addNumberParam(q, "batt", p.battery, 1);

    if (p.charging >= 0)
        addParam(q, "charge", p.charging ? "true" : "false");

    if (p.driverUniqueId.length() > 0)
        addParam(q, "driverUniqueId", p.driverUniqueId.c_str());

    // cell: mcc,mnc,lac,cellId[,signal]
    if (p.cell.valid)
    {
        char buf[64];

        if (p.cell.signal != TRACCAR_NO_SIGNAL)
            snprintf(buf, sizeof(buf), "%u,%u,%lu,%lu,%d",
                     (unsigned)p.cell.mcc, (unsigned)p.cell.mnc,
                     (unsigned long)p.cell.lac, (unsigned long)p.cell.cellId,
                     (int)p.cell.signal);
        else
            snprintf(buf, sizeof(buf), "%u,%u,%lu,%lu",
                     (unsigned)p.cell.mcc, (unsigned)p.cell.mnc,
                     (unsigned long)p.cell.lac, (unsigned long)p.cell.cellId);

        addParam(q, "cell", buf);
    }

    // wifi: macAddress[,signalStrength]
    {
        String mac  = p.wifiMac;
        int    rssi = p.wifiRssi;

        if (mac.length() == 0 && cfg.attachWifiInfo &&
            WiFi.status() == WL_CONNECTED)
        {
            mac  = WiFi.BSSIDstr();
            rssi = WiFi.RSSI();
        }

        if (mac.length() > 0)
        {
            String w = mac;

            if (rssi != TRACCAR_NO_SIGNAL)
            {
                w += ',';
                w += String(rssi);
            }

            addParam(q, "wifi", w.c_str());
        }
    }

    // 任意の項目(カスタム属性)
    for (uint8_t i = 0; i < p.attributeCount && i < TRACCAR_MAX_ATTRIBUTES; i++)
    {
        if (p.attributes[i].key.length() == 0)
            continue;

        addParam(q, p.attributes[i].key.c_str(), p.attributes[i].value.c_str());
    }

    return true;
}

// =====================================================
// HTTP送信(専用タスクの中だけで呼ぶ)
// 戻り値: HTTPステータス。負の値は通信エラー。0は設定エラー(再送しない)
// =====================================================

static int doRequest(WiFiClient& client, const String& base, const String& query)
{
    HTTPClient http;

    http.setConnectTimeout(cfg.httpTimeoutMs);
    http.setTimeout(cfg.httpTimeoutMs);
    http.setReuse(false);

    int code;

    if (cfg.usePost)
    {
        if (!http.begin(client, base + "/"))
            return -1;

        http.addHeader("Content-Type", "application/x-www-form-urlencoded");

        code = http.POST(query);
    }
    else
    {
        if (!http.begin(client, base + "/?" + query))
            return -1;

        code = http.GET();
    }

    http.end();

    return code;
}

static int httpSend(const String& query)
{
    String base = cfg.serverUrl;

    while (base.endsWith("/"))
        base.remove(base.length() - 1);

    if (!base.startsWith("http://") && !base.startsWith("https://"))
        base = "http://" + base;

    if (!base.startsWith("https://"))
    {
        WiFiClient client;

        return doRequest(client, base, query);
    }

    WiFiClientSecure client;

    if (cfg.caCert)
    {
        client.setCACert(cfg.caCert);
    }
    else if (cfg.insecureTls)
    {
        client.setInsecure();
    }
    else
    {
        Serial.println("Traccar: HTTPSにはcaCertを指定するか insecureTls=true にしてください");
        return 0;
    }

    return doRequest(client, base, query);
}

// =====================================================
// 送信タスク
//   1. Wi-Fiの接続を保つ(切れたらつなぎ直す)
//   2. キューから1件取り出して送る
//   3. 成功 → 次へ / 通信エラー・5xx → 待ってから同じものを再送
//      4xxなどサーバーが拒否 → 再送しても無駄なので捨てる
// =====================================================

static void drainQueueToSd()
{
    if (!sendQueue)
        return;

    String* queued = nullptr;
    while (xQueueReceive(sendQueue, &queued, 0) == pdTRUE)
    {
        if (queued)
        {
            if (!SDCard_traccarEnqueue(*queued))
            {
                // SD利用不可時はRAMへ戻せない先頭データとして破棄カウント
                statDropped++;
            }
            delete queued;
            queued = nullptr;
        }
    }
}

static void traccarTask(void* arg)
{
    String*  current       = nullptr;
    bool     currentFromSd = false;
    uint32_t currentNextOffset = 0;
    uint32_t backoffMs     = 2000;
    uint32_t lastBeginMs   = 0;
    bool     wasUp         = false;
    bool     radioStarted  = false;

    for (;;)
    {
        // OFF中は無線を停止し、未送信データはSDへ退避する。
        if (!wifiEnabled)
        {
            if (current)
            {
                if (!currentFromSd && !SDCard_traccarEnqueue(*current))
                    statDropped++;
                delete current;
                current = nullptr;
                currentFromSd = false;
            }

            drainQueueToSd();

            if (radioStarted)
            {
                WiFi.disconnect(true, false);
                WiFi.mode(WIFI_OFF);
                radioStarted = false;
            }

            wasUp = false;
            wifiUp = false;
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        // ONに切り替わったタイミングでWi-Fiを起動する。
        if (!radioStarted)
        {
            WiFi.persistent(false);
            WiFi.mode(WIFI_STA);
            WiFi.setAutoReconnect(true);
            WiFi.begin(cfg.ssid.c_str(), cfg.password.c_str());

            lastBeginMs = millis();
            radioStarted = true;
            Serial.printf("Traccar: Wi-Fi接続開始 (%s)\n", cfg.ssid.c_str());
        }

        // ---- Wi-Fi接続の維持 ----
        if (WiFi.status() != WL_CONNECTED)
        {
            if (wasUp)
            {
                wasUp = false;
                wifiUp = false;
                Serial.println("Traccar: Wi-Fi切断");
            }

            // 未接続中に溜まったデータはSDへ退避し、電源断や上限超過による欠損を防ぐ。
            if (current && !currentFromSd)
            {
                if (SDCard_traccarEnqueue(*current))
                {
                    delete current;
                    current = nullptr;
                    currentFromSd = false;
                }
            }
            if (sendQueue && uxQueueMessagesWaiting(sendQueue) > 0)
            {
                drainQueueToSd();
            }

            if (millis() - lastBeginMs >= cfg.wifiRetryMs)
            {
                Serial.println("Traccar: Wi-Fi再接続");
                WiFi.disconnect(false);
                WiFi.begin(cfg.ssid.c_str(), cfg.password.c_str());
                lastBeginMs = millis();
            }

            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (!wasUp)
        {
            wasUp = true;
            wifiUp = true;
            backoffMs = 2000;

            Serial.printf("Traccar: Wi-Fi接続 IP=%s\n",
                          WiFi.localIP().toString().c_str());

            if (cfg.useNtp)
                configTime(0, 0, cfg.ntpServer1.c_str(), cfg.ntpServer2.c_str());
        }

        // ---- 送信するものを取り出す(FIFO維持のためSDキューを優先) ----
        if (!current)
        {
            String sdLine;
            uint32_t nextOff = 0;
            if (SDCard_traccarPeek(sdLine, nextOff))
            {
                current = new (std::nothrow) String(std::move(sdLine));
                if (!current)
                {
                    vTaskDelay(pdMS_TO_TICKS(200));
                    continue;
                }
                currentFromSd = true;
                currentNextOffset = nextOff;
            }
            else if (xQueueReceive(sendQueue, &current, pdMS_TO_TICKS(1000)) == pdTRUE)
            {
                currentFromSd = false;
            }
            else
            {
                current = nullptr;
                currentFromSd = false;
                continue;
            }
        }

        // ---- 送信 ----
        int code = httpSend(*current);
        statLastCode = code;

        if (code >= 200 && code < 300)
        {
            statSent++;
            if (currentFromSd)
                SDCard_traccarCommit(currentNextOffset);
            delete current;
            current = nullptr;
            currentFromSd = false;
            backoffMs = 2000;
        }
        else if (code < 0 || code >= 500)
        {
            statFailed++;

            if (code < 0)
                Serial.printf("Traccar: 送信失敗 %s (%lu ms後に再送)\n",
                              HTTPClient::errorToString(code).c_str(),
                              (unsigned long)backoffMs);
            else
                Serial.printf("Traccar: サーバーエラー HTTP %d (%lu ms後に再送)\n",
                              code, (unsigned long)backoffMs);

            // 再送待ちの間にRAMキューが溢れないようSDへ退避する。
            if (sendQueue && uxQueueMessagesWaiting(sendQueue) > 0)
                drainQueueToSd();

            uint32_t waitStarted = millis();
            while (wifiEnabled && millis() - waitStarted < backoffMs)
                vTaskDelay(pdMS_TO_TICKS(200));

            if (backoffMs < 60000)
                backoffMs *= 2;
        }
        else
        {
            statFailed++;
            Serial.printf("Traccar: HTTP %d で拒否されたため破棄します\n", code);
            if (currentFromSd)
                SDCard_traccarCommit(currentNextOffset);
            delete current;
            current = nullptr;
            currentFromSd = false;
        }
    }
}

const char* traccarStateText(const TraccarStatus& s)
{
    if (!wifiEnabled)
        return "Wi-Fi OFF";

    if (!s.wifiConnected)
        return "Wi-Fi未接続";

    // 0 は「まだ送っていない」か「設定エラー(HTTPSに証明書指定なし)」
    if (s.lastHttpCode == 0)
        return (s.failed > 0) ? "設定エラー" : "送信待ち";

    if (s.lastHttpCode >= 200 && s.lastHttpCode < 300)
        return "送信OK";

    if (s.lastHttpCode < 0)
        return "通信エラー";        // サーバーに届かない

    if (s.lastHttpCode >= 500)
        return "サーバーエラー";    // 再送中

    return "拒否された";            // 400: パラメータ不正 / 404: 未登録の端末 など
}

// =====================================================
// 公開API
// =====================================================

bool WiFiTraccar_begin(const TraccarConfig& config)
{
    if (traccarTaskHandle)
        return true;   // 開始済み

    if (config.ssid.length() == 0 ||
        config.deviceId.length() == 0 ||
        config.serverUrl.length() == 0)
    {
        Serial.println("Traccar: ssid / deviceId / serverUrl を設定してください");
        return false;
    }

    cfg = config;

    if (cfg.queueLength < 1)
        cfg.queueLength = 1;

    sendQueue = xQueueCreate(cfg.queueLength, sizeof(String*));

    if (!sendQueue)
    {
        Serial.println("Traccar: キューの作成に失敗");
        return false;
    }

    BaseType_t ok = xTaskCreate(
        traccarTask,
        "Traccar",
        cfg.taskStackBytes,
        nullptr,
        cfg.taskPriority,
        &traccarTaskHandle
    );

    if (ok != pdPASS)
    {
        Serial.println("Traccar: タスクの起動に失敗");

        vQueueDelete(sendQueue);
        sendQueue = nullptr;
        traccarTaskHandle = nullptr;

        return false;
    }

    return true;
}

bool WiFiTraccar_send(const TraccarPosition& position)
{
    if (!wifiEnabled || !sendQueue)
        return false;

    String* q = new (std::nothrow) String();

    if (!q)
        return false;

    if (!buildQuery(position, *q))
    {
        delete q;
        return false;
    }

    if (xQueueSend(sendQueue, &q, 0) != pdTRUE)
    {
        // 満杯: 最も古いものを捨てて、新しいほうを入れる
        String* old = nullptr;

        if (xQueueReceive(sendQueue, &old, 0) == pdTRUE)
        {
            delete old;
            statDropped++;
        }

        if (xQueueSend(sendQueue, &q, 0) != pdTRUE)
        {
            delete q;
            statDropped++;
            return false;
        }
    }

    return true;
}

bool WiFiTraccar_send(double lat, double lon,
                      float altitude, float speedKmh,
                      float bearing, float accuracy, float hdop)
{
    TraccarPosition p;

    p.lat      = lat;
    p.lon      = lon;
    p.altitude = altitude;
    p.speedKmh = speedKmh;
    p.bearing  = bearing;
    p.accuracy = accuracy;
    p.hdop     = hdop;

    return WiFiTraccar_send(p);
}

bool WiFiTraccar_isConnected()
{
    return wifiEnabled && wifiUp;
}

void WiFiTraccar_setEnabled(bool enabled)
{
    wifiEnabled = enabled;
}

bool WiFiTraccar_isEnabled()
{
    return wifiEnabled;
}

TraccarStatus WiFiTraccar_getStatus()
{
    TraccarStatus s;

    s.wifiConnected = wifiEnabled && wifiUp;
    s.queued        = (sendQueue ? (uint32_t)uxQueueMessagesWaiting(sendQueue) : 0) +
                      SDCard_traccarQueueCount();
    s.sent          = statSent;
    s.failed        = statFailed;
    s.dropped       = statDropped;
    s.lastHttpCode  = statLastCode;

    return s;
}

// GPSエフェメリス取得
// 6KB + α のバッファを静的または動的に確保（6KBならグローバル配列でも可）
constexpr size_t MAX_FILE_SIZE = 8192; 
uint8_t fileBuffer[MAX_FILE_SIZE];
size_t receivedSize = 0;

bool get_ephemeris() {
  HTTPClient http;
  String url = String(EPHEMERIS_URL).c_str(); // EPHEMERIS_URLを使用する
  http.begin(url);
  
  int httpCode = http.GET();
  if (httpCode != HTTP_CODE_OK) {
    http.end();
    return false;
  }

  int contentLength = http.getSize();
  // サイズが判明していてバッファを超える場合は中断
  if (contentLength > (int)MAX_FILE_SIZE) {
    http.end();
    return false;
  }

  WiFiClient* stream = http.getStreamPtr();
  receivedSize = 0;

  while (http.connected() && (contentLength < 0 || (int)receivedSize < contentLength)) {
    size_t available = stream->available();
    if (available > 0) {
      // バッファ溢れ防止
      size_t toRead = min(available, MAX_FILE_SIZE - receivedSize);
      if (toRead == 0) break;

      size_t bytesRead = stream->readBytes(fileBuffer + receivedSize, toRead);
      receivedSize += bytesRead;
    }
    delay(0.1);
  }

  http.end();
  if (receivedSize < MAX_FILE_SIZE) {
    fileBuffer[receivedSize] = '\0';
  }

  return true;
}