#include "SDcard.h"

#include <SPI.h>
#include <SD.h>
#include <Adafruit_MCP23X17.h>
#include <PTSolns_AHTx.h>
#include <new>
#include <utility>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

#define SD_CS    4
#define SD_SCK   7
#define SD_MISO  8
#define SD_MOSI  9

#define MCP_PIN_SD_LED  9   // GPB1 : SD記録中LED
#define MCP_PIN_SD_WRITE_LED 10 // GPB2 : SD書き込み中LED

static const uint32_t SD_FREQ_HZ = 400000;
static const uint32_t SD_REMOUNT_INTERVAL_MS = 5000;

static const char TRACCAR_QUEUE_PATH[] = "/traccar_q.txt";
static const char TRACCAR_POS_PATH[]   = "/traccar_pos.bin";
static const uint32_t TRACCAR_QUEUE_MAX_BYTES = 512UL * 1024UL;
static const size_t   TRACCAR_QUEUE_LINE_MAX  = 1024;

static Adafruit_MCP23X17* sdMcp = nullptr;
static PTSolns_AHTx aht;
static bool sdReady = false;
static SemaphoreHandle_t sdMutex = nullptr;
static uint32_t lastRemountAttemptMs = 0;

static bool     tqInitialized = false;
static uint32_t tqReadOffset  = 0;
static uint32_t tqFileSize    = 0;
static volatile uint32_t tqCount = 0;

static bool SD_lock(uint32_t waitMs = 3000)
{
    if (!sdMutex)
        return false;
    return xSemaphoreTake(sdMutex, pdMS_TO_TICKS(waitMs)) == pdTRUE;
}

static void SD_unlock()
{
    if (sdMutex)
        xSemaphoreGive(sdMutex);
}

static bool SD_mount();
static bool SD_ensureMountedLocked();
static void SDTraccarQueue_initLocked();

static void SDTraccarQueue_savePosLocked(uint32_t offset)
{
    File pf = SD.open(TRACCAR_POS_PATH, FILE_WRITE);
    if (!pf)
        return;

    pf.write(reinterpret_cast<const uint8_t*>(&offset), sizeof(offset));
    pf.close();
}

static uint32_t SDTraccarQueue_loadPosLocked()
{
    if (!SD.exists(TRACCAR_POS_PATH))
        return 0;

    File pf = SD.open(TRACCAR_POS_PATH, FILE_READ);
    if (!pf)
        return 0;

    uint32_t offset = 0;
    size_t readLen = pf.read(reinterpret_cast<uint8_t*>(&offset), sizeof(offset));
    pf.close();

    return (readLen == sizeof(offset)) ? offset : 0;
}

static void SDTraccarQueue_resetLocked()
{
    if (SD.exists(TRACCAR_QUEUE_PATH))
        SD.remove(TRACCAR_QUEUE_PATH);
    if (SD.exists(TRACCAR_POS_PATH))
        SD.remove(TRACCAR_POS_PATH);

    tqReadOffset = 0;
    tqFileSize   = 0;
    tqCount      = 0;
}

static uint32_t SDTraccarQueue_countRemainingLocked()
{
    File qf = SD.open(TRACCAR_QUEUE_PATH, FILE_READ);
    if (!qf)
        return 0;

    if (tqReadOffset > 0 && !qf.seek(tqReadOffset))
    {
        qf.close();
        return 0;
    }

    uint32_t count = 0;
    bool hasChars = false;
    uint8_t buf[128];

    while (qf.available())
    {
        size_t n = qf.read(buf, sizeof(buf));
        if (n == 0)
            break;

        for (size_t i = 0; i < n; ++i)
        {
            char c = static_cast<char>(buf[i]);
            if (c == '\n')
            {
                if (hasChars)
                    count++;
                hasChars = false;
            }
            else if (c != '\r')
            {
                hasChars = true;
            }
        }
    }

    if (hasChars)
        count++;

    qf.close();
    return count;
}

static void SDTraccarQueue_initLocked()
{
    if (!sdReady)
    {
        tqInitialized = false;
        tqCount = 0;
        return;
    }

    if (!SD.exists(TRACCAR_QUEUE_PATH))
    {
        if (SD.exists(TRACCAR_POS_PATH))
            SD.remove(TRACCAR_POS_PATH);

        tqReadOffset  = 0;
        tqFileSize    = 0;
        tqCount       = 0;
        tqInitialized = true;
        return;
    }

    File qf = SD.open(TRACCAR_QUEUE_PATH, FILE_READ);
    if (!qf)
    {
        sdReady = false;
        tqInitialized = false;
        tqCount = 0;
        return;
    }

    tqFileSize = static_cast<uint32_t>(qf.size());
    qf.close();

    tqReadOffset = SDTraccarQueue_loadPosLocked();
    if (tqReadOffset >= tqFileSize)
    {
        SDTraccarQueue_resetLocked();
        tqInitialized = true;
        return;
    }

    tqCount = SDTraccarQueue_countRemainingLocked();
    tqInitialized = true;
}

bool SDCard_traccarEnqueue(const String& query)
{
    if (query.length() == 0 || query.length() > TRACCAR_QUEUE_LINE_MAX)
        return false;

    if (!SD_lock())
        return false;

    if (!SD_ensureMountedLocked())
    {
        SD_unlock();
        return false;
    }

    if (!tqInitialized)
    {
        SDTraccarQueue_initLocked();
        if (!tqInitialized)
        {
            SD_unlock();
            return false;
        }
    }

    // 既読で空になっている場合は先頭から再利用する
    if (tqFileSize > 0 && tqReadOffset >= tqFileSize)
        SDTraccarQueue_resetLocked();

    const size_t needBytes = query.length() + 1;
    if (tqFileSize + needBytes > TRACCAR_QUEUE_MAX_BYTES)
    {
        SD_unlock();
        return false;
    }

    File qf = SD.open(TRACCAR_QUEUE_PATH, FILE_APPEND);
    if (!qf)
    {
        sdReady = false;
        tqInitialized = false;
        SD_unlock();
        return false;
    }

    size_t written = qf.write(reinterpret_cast<const uint8_t*>(query.c_str()), query.length());
    written += qf.write('\n');
    qf.close();

    if (written != needBytes)
    {
        sdReady = false;
        tqInitialized = false;
        SD_unlock();
        return false;
    }

    tqFileSize += static_cast<uint32_t>(written);
    tqCount++;
    SD_unlock();
    return true;
}

bool SDCard_traccarPeek(String& outQuery, uint32_t& outNextOffset)
{
    outQuery = "";
    outNextOffset = 0;

    if (!tqInitialized && !sdReady)
        return false;

    if (!SD_lock())
        return false;

    if (!SD_ensureMountedLocked())
    {
        SD_unlock();
        return false;
    }

    if (!tqInitialized)
    {
        SDTraccarQueue_initLocked();
        if (!tqInitialized)
        {
            SD_unlock();
            return false;
        }
    }

    if (tqReadOffset >= tqFileSize)
    {
        if (tqFileSize > 0)
            SDTraccarQueue_resetLocked();
        SD_unlock();
        return false;
    }

    File qf = SD.open(TRACCAR_QUEUE_PATH, FILE_READ);
    if (!qf)
    {
        sdReady = false;
        tqInitialized = false;
        SD_unlock();
        return false;
    }

    if (!qf.seek(tqReadOffset))
    {
        qf.close();
        SDTraccarQueue_resetLocked();
        SD_unlock();
        return false;
    }

    String line;
    line.reserve(256);

    uint32_t pos = tqReadOffset;
    bool gotAny = false;

    while (qf.available())
    {
        int ch = qf.read();
        if (ch < 0)
            break;

        pos++;

        if (ch == '\n')
        {
            if (line.length() > 0)
            {
                gotAny = true;
                break;
            }
            // 空行は読み飛ばす
            tqReadOffset = pos;
            continue;
        }

        if (ch == '\r')
            continue;

        if (line.length() < TRACCAR_QUEUE_LINE_MAX)
            line += static_cast<char>(ch);
    }

    qf.close();

    if (!gotAny && line.length() > 0)
        gotAny = true;

    if (!gotAny)
    {
        if (pos >= tqFileSize)
            SDTraccarQueue_resetLocked();
        SD_unlock();
        return false;
    }

    outQuery = std::move(line);
    outNextOffset = pos;
    SD_unlock();
    return true;
}

bool SDCard_traccarCommit(uint32_t nextOffset)
{
    if (!SD_lock())
        return false;

    if (!SD_ensureMountedLocked())
    {
        SD_unlock();
        return false;
    }

    if (!tqInitialized)
    {
        SDTraccarQueue_initLocked();
        if (!tqInitialized)
        {
            SD_unlock();
            return false;
        }
    }

    if (nextOffset > tqFileSize)
        nextOffset = tqFileSize;

    if (nextOffset >= tqFileSize)
    {
        SDTraccarQueue_resetLocked();
    }
    else
    {
        tqReadOffset = nextOffset;
        SDTraccarQueue_savePosLocked(tqReadOffset);
        if (tqCount > 0)
            tqCount--;
    }

    SD_unlock();
    return true;
}

uint32_t SDCard_traccarQueueCount()
{
    return tqCount;
}

static bool SD_ensureMountedLocked()
{
    if (sdReady)
        return true;

    uint32_t now = millis();
    if (lastRemountAttemptMs != 0 && now - lastRemountAttemptMs < SD_REMOUNT_INTERVAL_MS)
        return false;

    lastRemountAttemptMs = now;
    sdReady = SD_mount();
    if (sdReady)
        SDTraccarQueue_initLocked();

    return sdReady;
}

static void SD_about()
{
    Serial.printf("SDカード情報:");

    uint8_t cardType = SD.cardType();

    switch (cardType)
    {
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

    uint64_t cardSize =
        SD.cardSize() / (1024 * 1024);

    Serial.print("Card Size: ");
    Serial.print(cardSize);
    Serial.println(" MB");
}

static void SDLog_begin();

bool SDCard_begin(Adafruit_MCP23X17& mcp)
{
    sdMcp = &mcp;
    sdMcp->pinMode(MCP_PIN_SD_LED, OUTPUT);
    sdMcp->pinMode(MCP_PIN_SD_WRITE_LED, OUTPUT);

    Serial.println("AHT21Bを初期化中...");
    if (!aht.begin())
    {
        Serial.println("初期化失敗");
        return false;
    }

    Serial.println("SDカードを初期化中...");
    pinMode(SD_CS, OUTPUT);
    digitalWrite(SD_CS, HIGH);

    sdMutex = xSemaphoreCreateMutex();
    if (!sdMutex)
        Serial.println("SDミューテックスの作成に失敗");

    SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
    sdReady = SD.begin(SD_CS, SPI, SD_FREQ_HZ);

    if (!sdReady)
    {
        lastRemountAttemptMs = millis();
        Serial.println("SDカード初期化失敗");
        Serial.println("BLEは続行します");
    }
    else
    {
        SD_about();
        if (SD_lock())
        {
            SDTraccarQueue_initLocked();
            SD_unlock();
        }
    }

    SDLog_begin();
    return true;
}

static uint32_t logRowIntervalMs   = 1000;   // RAMバッファへ積む周期
static uint32_t logFlushIntervalMs = 60000;  // SDへ保存する周期(30000 / 60000)
static const size_t   LOG_BUFFER_MAX        = 16384;   // SD異常時にRAMを使い切らないための上限

static const uint32_t     SD_TASK_STACK    = 8192;
static const UBaseType_t  SD_TASK_PRIORITY = 1;
static const UBaseType_t  LOG_QUEUE_LEN    = 8;

static const char LOG_HEADER[] =
    "datetime,latitude,longitude,altitude,"
    "speed_kmh,course,satellites,"
    "temperature_c,humidity_pct,steps\r\n";

enum LogJobType : uint8_t
{
    LOG_JOB_START,   // 新しいログファイルを作る
    LOG_JOB_WRITE,   // バッファを追記する
    LOG_JOB_STOP     // バッファを追記して記録を終える
};

struct LogJob
{
    LogJobType type;
    String*    data;   // WRITE/STOP時のみ。受け取ったSDタスクがdeleteする
};

static QueueHandle_t logQueue = nullptr;

static volatile bool logSdError = false;

static String logPath;           // 記録中のファイル名
static String pendingData;       // まだ書けていないデータ(失敗時の再試行用)

static bool     logSession  = false;   // 記録セッション中か
static String   logBuffer;             // 1分間分のバッファ
static uint32_t lastLogRow  = 0;
static uint32_t lastFlush   = 0;

static bool SD_mount()
{
    SD.end();

    return SD.begin(SD_CS, SPI, SD_FREQ_HZ);
}

static bool SDLog_prepareFile()
{
    if (!SD_ensureMountedLocked())
        return false;

    if (logPath.length() > 0)
        return true;

    char path[24];
    int  n = 1;

    for (; n <= 9999; n++)
    {
        snprintf(path, sizeof(path), "/log_%04d.csv", n);

        if (!SD.exists(path))
            break;
    }

    if (n > 9999)
        return false;

    File f = SD.open(path, FILE_WRITE);

    if (!f)
    {
        sdReady = false;
        return false;
    }

    f.print(LOG_HEADER);
    f.close();

    logPath = path;

    Serial.printf("ログファイル作成: %s\n", logPath.c_str());

    return true;
}

static bool SDLog_writePending()
{
    if (!SDLog_prepareFile())
    {
        Serial.println("SD保存失敗: ファイルを準備できません");
        return false;
    }

    size_t len = pendingData.length();

    if (len == 0)
        return true;

    File f = SD.open(logPath, FILE_APPEND);

    if (!f)
    {
        sdReady = false;
        Serial.println("SD保存失敗: ファイルを開けません");
        return false;
    }

    size_t written = f.write(
        reinterpret_cast<const uint8_t*>(pendingData.c_str()),
        len
    );

    f.close();

    pendingData.remove(0, written);

    if (written != len)
    {
        sdReady = false;
        Serial.println("SD保存失敗: 書き込みが途中で止まりました");
        return false;
    }

    Serial.printf(
        "SD保存: %u bytes -> %s\n",
        (unsigned)len,
        logPath.c_str()
    );

    return true;
}

static void SDLog_task(void* arg)
{
    LogJob job;

    for (;;)
    {
        if (xQueueReceive(logQueue, &job, portMAX_DELAY) != pdTRUE)
            continue;

        if (job.type == LOG_JOB_START)
        {
            logPath     = "";
            pendingData = "";
            if (SD_lock())
            {
                logSdError = !SDLog_prepareFile();
                SD_unlock();
            }
            else
            {
                logSdError = true;
            }

            if (logSdError)
                Serial.println("ログ記録開始失敗: SDカードを確認してください");

            continue;
        }

        if (job.data)
        {
            if (pendingData.length() + job.data->length() <= LOG_BUFFER_MAX)
                pendingData += *job.data;
            else
                Serial.println("SDバッファ上限: データを破棄しました");

            delete job.data;
        }

        if (sdMcp) sdMcp->digitalWrite(MCP_PIN_SD_WRITE_LED, HIGH);
        bool ok = false;
        if (SD_lock())
        {
            ok = SDLog_writePending();
            SD_unlock();
        }
        if (sdMcp) sdMcp->digitalWrite(MCP_PIN_SD_WRITE_LED, LOW);

        if (job.type == LOG_JOB_STOP)
        {
            if (!ok)
                Serial.println("停止時の保存に失敗: 残りのデータを破棄します");

            pendingData = "";
            logPath     = "";
            logSdError  = false;
        }
        else
        {
            logSdError = !ok;
        }
    }
}

static void SDLog_begin()
{
    logQueue = xQueueCreate(LOG_QUEUE_LEN, sizeof(LogJob));

    if (!logQueue)
    {
        Serial.println("ログ用キューの作成に失敗");
        return;
    }

    BaseType_t ok = xTaskCreate(
        SDLog_task,
        "SDLog",
        SD_TASK_STACK,
        nullptr,
        SD_TASK_PRIORITY,
        nullptr
    );

    if (ok != pdPASS)
    {
        Serial.println("SDログタスクの起動に失敗");

        vQueueDelete(logQueue);
        logQueue = nullptr;
    }
}

static const uint32_t AHT_INTERVAL_MS = 2000;

static bool     ahtValid    = false;
static uint32_t ahtLastRead = 0;
static float    ahtTemp     = 0;
static float    ahtHum      = 0;

static void AHT_poll()
{
    if (millis() - ahtLastRead < AHT_INTERVAL_MS)
        return;

    ahtLastRead = millis();

    float t, h;

    AHTxStatus st = aht.readTemperatureHumidity(t, h, 120);

    if (st == AHTX_OK)
    {
        ahtTemp  = t;
        ahtHum   = h;
        ahtValid = true;
    }
    else
    {
        ahtValid = false;
        Serial.printf("AHT読み取り失敗: %d\n", (int)st);
    }
}

static bool SDLog_send(const LogJob& job, uint32_t waitMs)
{
    if (!logQueue)
        return false;

    return xQueueSend(logQueue, &job, pdMS_TO_TICKS(waitMs)) == pdTRUE;
}

static void SDLog_start()
{
    logSession = true;
    logSdError = false;

    logBuffer = "";
    logBuffer.reserve(8192);

    lastLogRow = 0;
    lastFlush  = millis();

    ahtValid    = false;
    ahtLastRead = millis() - AHT_INTERVAL_MS;

    LogJob job = { LOG_JOB_START, nullptr };

    if (SDLog_send(job, 1000))
    {
        Serial.println("ログ記録開始");
    }
    else
    {
        logSdError = true;
        Serial.println("ログ記録開始失敗: SDタスクに指示を送れません");
    }
}

static void SDLog_dispatch(LogJobType type)
{
    String* data = nullptr;

    if (logBuffer.length() > 0)
    {
        data = new (std::nothrow) String(std::move(logBuffer));

        if (!data)
        {
            Serial.println("メモリ不足: SDへの受け渡しに失敗");
            lastFlush = millis();
            return;
        }

        logBuffer = "";
        logBuffer.reserve(8192);
    }

    LogJob job = { type, data };

    uint32_t waitMs = (type == LOG_JOB_STOP) ? 2000 : 0;

    if (!SDLog_send(job, waitMs))
    {
        if (data)
        {
            if (type == LOG_JOB_WRITE)
            {
                logBuffer = std::move(*data);
            }
            else
            {
                Serial.println("停止時の保存に失敗: データを破棄します");
            }

            delete data;
        }
    }

    lastFlush = millis();
}

static void SDLog_stop()
{
    Serial.println("ログ記録停止: 残りのデータを保存します");

    SDLog_dispatch(LOG_JOB_STOP);

    logSession = false;
}

static void SDLog_collect(bool gpsValid, const String& gpsFields, uint16_t stepCount)
{
    if (millis() - lastLogRow < logRowIntervalMs)
        return;

    if (!gpsValid)
        return;

    lastLogRow = millis();

    String row = gpsFields;

    row += ',';

    if (ahtValid)
        row += String(ahtTemp, 2);

    row += ',';

    if (ahtValid)
        row += String(ahtHum, 2);

    row += ',';
    row += String(stepCount);

    row += "\r\n";

    if (logBuffer.length() + row.length() <= LOG_BUFFER_MAX)
        logBuffer += row;
}

void SDCard_update(bool recordSwitchOn, bool gpsValid, const String& gpsFields, uint16_t stepCount)
{
    // 画面表示・Traccar属性用に記録OFF中も温湿度を更新する
    AHT_poll();

    if (recordSwitchOn && !logSession)
        SDLog_start();
    else if (!recordSwitchOn && logSession)
        SDLog_stop();

    if (logSession)
    {
        SDLog_collect(gpsValid, gpsFields, stepCount);

        if (millis() - lastFlush >= logFlushIntervalMs)
            SDLog_dispatch(LOG_JOB_WRITE);
    }

    static bool ledOn = false;

    bool wantLed = logSession && !logSdError;

    if (wantLed != ledOn)
    {
        ledOn = wantLed;
        if (sdMcp)
            sdMcp->digitalWrite(MCP_PIN_SD_LED, ledOn ? HIGH : LOW);
    }
}

bool SDCard_getEnv(float& tempC, float& humPct)
{
    if (!ahtValid)
        return false;

    tempC = ahtTemp;
    humPct = ahtHum;
    return true;
}

String SDCard_statusText()
{
    if (!logSession)
        return "記録:OFF";

    if (logSdError)
        return "記録:SDエラー";

    uint32_t elapsed = millis() - lastFlush;
    uint32_t remain =
        (elapsed >= logFlushIntervalMs)
            ? 0
            : (logFlushIntervalMs - elapsed + 999) / 1000;

    char buf[40];
    snprintf(buf, sizeof(buf), "記録中:保存まで%us", (unsigned)remain);
    return String(buf);
}



void SDCard_setIntervals(uint32_t rowIntervalMs, uint32_t flushIntervalMs)
{
    // UIからの設定値を再チェックし、不正値を受け付けない。
    switch (rowIntervalMs)
    {
        case 1000:
        case 2000:
        case 5000:
        case 10000:
        case 30000:
            logRowIntervalMs = rowIntervalMs;
            break;
        default:
            logRowIntervalMs = 1000;
            break;
    }

    // SD書き込み間隔はユーザー指定どおり30秒/60秒のみ。
    logFlushIntervalMs = (flushIntervalMs == 30000) ? 30000 : 60000;
}
