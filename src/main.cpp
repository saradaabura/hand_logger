#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MCP23X17.h>
#include <LSM6DSV16XSensor.h>
#include <pygps2.h>
#include "bluetooth.h"
#include "SDcard.h"
#include "Display.h"
#include "WiFi_traccar.h"
#include "config.h"
#include "AppSettings.h"
#include "ConfigMenu.h"

HardwareSerial gpsuart(1);

static const int RXPin = D7;
static const int TXPin = D6;
static const uint32_t GPSBaud = 115200;

Adafruit_MCP23X17 mcp;

LSM6DSV16XSensor LSM6DSV16X(
    &Wire,
    LSM6DSV16X_I2C_ADD_L
);
volatile int mems_event = 0;
uint16_t step_count = 0;
uint32_t previous_tick;
char report[256];


static String line;

pygps2 gps(
    true,
    true,
    true,
    true,
    true,
    true,
    "GGA"
);

static bool gpsValid = false;
static String gpsFields;

static String buildGpsFields()
{
    String datetime =
        gps.RMC.local_datetime;
    String latitude =
        gps.RMC.latitude;
    String longitude =
        gps.RMC.longitude;
    String altitude = gps.GGA
        ? String(gps.GGA.altitude)
        : "";
    float kmh =
        gps.RMC.speed_over_ground.toFloat() * 1.852;
    String speed = String(kmh, 2);
    String course =
        gps.RMC.course_over_ground;
    String satellites =
        String(gps.GSV.num_satellites);
    return datetime + "," +
           latitude + "," +
           longitude + "," +
           altitude + "," +
           speed + "," +
           course + "," +
           satellites;
}

#define MCP_PIN_SELECT_KEY 0   // GPA0 / SW1
#define MCP_PIN_UP_KEY     2   // GPA1 / SW2
#define MCP_PIN_DOWN_KEY   1   // GPA2 / SW3
#define MCP_PIN_REC_SW     3   // GPA3 / SW5

static const uint32_t KEY_LONG_PRESS_MS = 1200;
static UiMode uiMode      = UI_MODE_INFO;
static bool   recSwitchOn = false;   // 記録スイッチ(チャタリング除去後)

static void Send_SOS_traccar();

static void write_ephemeris() {
  if (receivedSize == 0) {
    Serial.println("データ(write_ephemeris)がありません");
    return;
  }

  size_t sentBytes = gpsuart.write(fileBuffer, receivedSize);
  
  // 送信完了まで待機（この直後にスリープやピン切り替えをする場合に重要）
  gpsuart.flush();

  Serial.printf("UART送信完了: %u / %u バイト\n", sentBytes, receivedSize);
}

static void get2write_ep(){
    Serial.println("エフェメリス書き込み");
    if (WiFiTraccar_isConnected())
    {
        Serial.println("ネットに繋がるからえふぇめりすだうんろーどします");
        get_ephemeris();
        write_ephemeris();
        Serial.println("エフェメリス書き込み完了");
    }
    else
    {
        Serial.println("ネットに繋がらないからえふぇめりすだうんろーどしません");
    }
    Serial.println("エフェメリス処理終了");
}

// 最後にキー操作があった時刻とOLEDの省電力状態
static uint32_t last_press_ms = 0;
static constexpr uint32_t DISPLAY_SLEEP_TIMEOUT_MS = 10000;
static constexpr uint32_t DISPLAY_REFRESH_MS = 100;
static constexpr uint32_t INPUT_POLL_INTERVAL_MS = 10;

static bool displaySleeping = false;
static uint32_t lastDisplay = 0;

// Display.cpp側でLovyanGFXのインスタンスに対して実装する
void Display_setPowerSave(bool enable);

static void Input_poll()
{
    static uint32_t lastPoll = 0;
    static uint8_t prevPort = 0x07;   // GPA0〜GPA2はINPUT_PULLUP
    static uint8_t stableBits = 0x07;

    static bool selectDown = false;
    static bool selectLongDone = false;
    static uint32_t selectDownAt = 0;

    static bool upWasPressed = false;

    static bool downWasPressed = false;
    static bool downLongDone = false;
    static uint32_t downDownAt = 0;

    const uint32_t now = millis();

    if (now - lastPoll < INPUT_POLL_INTERVAL_MS)
        return;

    lastPoll = now;

    const uint8_t port = mcp.readGPIOA();
    const uint8_t agree = (uint8_t)~(port ^ prevPort);

    prevPort = port;
    stableBits = (uint8_t)((stableBits & ~agree) | (port & agree));

    recSwitchOn = (stableBits >> MCP_PIN_REC_SW) & 1;

    const bool selectPressed = !(stableBits & (1 << MCP_PIN_SELECT_KEY));
    const bool upPressed = !(stableBits & (1 << MCP_PIN_UP_KEY));
    const bool downPressed = !(stableBits & (1 << MCP_PIN_DOWN_KEY));

    // いずれかのキーが押されている間はスリープタイマーを更新
    if (selectPressed || upPressed || downPressed)
        last_press_ms = now;

    // SW2: 上（押した瞬間に1回だけ移動）
    if (upPressed && !upWasPressed && ConfigMenu_isOpen())
        ConfigMenu_move(-1);

    upWasPressed = upPressed;

    // SW3: 下（押した瞬間にメニューを1つ移動）
    if (downPressed && !downWasPressed)
    {
        downDownAt = now;
        downLongDone = false;

        if (ConfigMenu_isOpen())
            ConfigMenu_move(1);
    }

    // SW3: 長押しSOS
    if (downPressed && !downLongDone &&
        now - downDownAt >= KEY_LONG_PRESS_MS)
    {
        downLongDone = true;

        if (!ConfigMenu_isOpen())
            Send_SOS_traccar();
    }

    downWasPressed = downPressed;

    // SW1: 短押しはページ切替または決定
    if (selectPressed && !selectDown)
    {
        selectDown = true;
        selectLongDone = false;
        selectDownAt = now;
    }
    else if (!selectPressed && selectDown)
    {
        selectDown = false;

        if (!selectLongDone)
        {
            if (ConfigMenu_isOpen())
                ConfigMenu_select();
            else
                uiMode = (UiMode)((uiMode + 1) % UI_MODE_COUNT);
        }
    }

    // SW1: 長押しはメニュー開閉または戻る
    if (selectDown && !selectLongDone &&
        now - selectDownAt >= KEY_LONG_PRESS_MS)
    {
        selectLongDone = true;

        if (ConfigMenu_isOpen())
            ConfigMenu_back();
        else
            ConfigMenu_open();
    }
}

static const float MOVING_SPEED_KMH = 2.0f;   // これ未満は停止扱い(GPSのふらつき対策)

static bool     navValid       = false;
static double   navLat         = 0;
static double   navLon         = 0;
static float    navSpeedKmh    = 0;
static float    navCourse      = 0;       // 最後に有効だった進行方位(度)
static bool     navCourseValid = false;
static uint32_t navLastMs      = 0;

static bool Nav_isFresh()
{
    return navValid && (millis() - navLastMs < 3000);
}

static double Nav_distM(double lat1, double lon1, double lat2, double lon2)
{
    double latm = (lat1 + lat2) * 0.5 * DEG_TO_RAD;
    double dy   = (lat2 - lat1) * 110574.0;
    double dx   = (lon2 - lon1) * 111320.0 * cos(latm);

    return sqrt(dx * dx + dy * dy);
}

static double navPrevLat   = 0;
static double navPrevLon   = 0;
static bool   navPrevValid = false;
static double odoMeters    = 0;

#define TRACK_MAX 256


static TrackPt trackPts[TRACK_MAX];
static int     trackCount   = 0;
static float   trackMinDist = 5.0f;   // 点を追加する最小間隔[m]

static void Track_clear()
{
    trackCount   = 0;
    trackMinDist = 5.0f;
}

static void Track_add()
{
    if (trackCount > 0)
    {
        if (navSpeedKmh < MOVING_SPEED_KMH)
            return;

        const TrackPt& last = trackPts[trackCount - 1];

        double d = Nav_distM(
            last.lat * 1e-6, last.lon * 1e-6,
            navLat, navLon
        );

        if (d < trackMinDist)
            return;
    }

    if (trackCount >= TRACK_MAX)
    {
        int w = 0;

        for (int i = 0; i < trackCount; i += 2)
            trackPts[w++] = trackPts[i];

        trackCount    = w;
        trackMinDist *= 2.0f;
    }

    TrackPt p;
    p.lat = (int32_t)lround(navLat * 1e6);
    p.lon = (int32_t)lround(navLon * 1e6);

    trackPts[trackCount++] = p;
}

static void Nav_onFix()
{
    if (navPrevValid && navSpeedKmh >= MOVING_SPEED_KMH)
    {
        double d = Nav_distM(navPrevLat, navPrevLon, navLat, navLon);

        if (d < 500.0)
            odoMeters += d;
    }

    navPrevLat   = navLat;
    navPrevLon   = navLon;
    navPrevValid = true;

    Track_add();
}

static void Send_SOS_traccar()
{
    TraccarPosition p;
        p.lat = navLat;  p.lon = navLon;  p.speedKmh = navSpeedKmh;
        p.altitude = gps.GGA.altitude.toFloat();
        p.hdop = gps.GGA.hdop.toFloat();
        p.accuracy = gps.GST.rms.toFloat();
        if (navCourseValid) p.bearing = navCourse;
        p.addInt("satellites", gps.GSV.num_satellites);
        p.addText("alarm", "sos");
        WiFiTraccar_send(p);
    Serial.println("SOS送信(ユーザ操作)");
}

#define MAX_SATS 64

static const uint32_t SAT_TIMEOUT_MS = 4000;   // これだけ更新がなければ見えなくなったとみなす

static SatInfo sats[MAX_SATS];

static void Sat_update(uint8_t sys, uint8_t prn, int elev, int azim, int snr)
{
    uint32_t now  = millis();
    int      free = -1;

    for (int i = 0; i < MAX_SATS; i++)
    {
        SatInfo& s = sats[i];

        if (s.active && (now - s.seen) > SAT_TIMEOUT_MS)
            s.active = false;

        if (s.active && s.sys == sys && s.prn == prn)
        {
            s.elev = elev;
            s.azim = azim;
            s.seen = now;

            if (snr > 0)
                s.trackedAt = now;

            return;
        }

        if (!s.active && free < 0)
            free = i;
    }

    if (free >= 0)
    {
        SatInfo& s = sats[free];

        s.active    = true;
        s.sys       = sys;
        s.prn       = prn;
        s.elev      = elev;
        s.azim      = azim;
        s.seen      = now;
        s.trackedAt = (snr > 0) ? now : 0;
    }
}

static void Nav_updateFromPygps2()
{
    navLastMs = millis();

    if (!gps.RMC || gps.RMC.status != "A")
    {
        navValid = false;
        navPrevValid = false;
        return;
    }

    double lat = gps.RMC.latitude.toDouble();
    double lon = gps.RMC.longitude.toDouble();
    float speedKmh = gps.RMC.speed_over_ground.toFloat() * 1.852f;

    if (!isfinite(lat) || !isfinite(lon) || !isfinite(speedKmh))
    {
        navValid = false;
        navPrevValid = false;
        return;
    }

    navLat = lat;
    navLon = lon;
    navSpeedKmh = speedKmh;

    if (gps.RMC.course_over_ground.length() > 0 &&
        navSpeedKmh >= MOVING_SPEED_KMH)
    {
        navCourse = gps.RMC.course_over_ground.toFloat();
        navCourseValid = true;
    }

    navValid = true;
    Nav_onFix();
}

static int Sat_typeToSys(const String& type)
{
    if (type == "GP") return SYS_GPS;
    if (type == "GL") return SYS_GLONASS;
    if (type == "GA") return SYS_GALILEO;
    if (type == "GB" || type == "BD") return SYS_BEIDOU;
    if (type == "GQ" || type == "QZS") return SYS_QZSS;
    return -1;
}

static void Sat_updateFromPygps2(const String& sentence)
{
    GSVSentence parsed = gps.parse_gsv(sentence);

    if (!parsed || parsed.message_num != parsed.num_messages || !gps.GSV)
        return;

    for (const SatelliteInfo& sat : gps.GSV.satellites_info)
    {
        int sys = Sat_typeToSys(sat.type);
        long prn = sat.prn.toInt();

        if (sys < 0 || prn <= 0 || prn > 255)
            continue;

        int elev = sat.elevation.length() ? sat.elevation.toInt() : -1;
        int azim = sat.azimuth.length() ? sat.azimuth.toInt() : -1;
        int snr = 0;

        for (double value : sat.snr)
        {
            int current = (int)value;
            if (current > snr)
                snr = current;
        }

        Sat_update((uint8_t)sys, (uint8_t)prn, elev, azim, snr);
    }
}

void setup()
{
    Serial.begin(115200);
    delay(1000);

    if (psramInit()) {
        Serial.printf("すべてのPSRAM: %d bytes\n", ESP.getPsramSize());
        Serial.printf("使用可能なPSRAM: %d bytes\n", ESP.getFreePsram());
    } else {
        Serial.println("PSRAMが使用不可");
    }

    Settings_begin();
    ConfigMenu_begin();

    Wire.begin(5, 6);
    Serial.println("OLEDを初期化中...");
    if (!Display_begin())
    {
        Serial.println("OLED初期化失敗");
        while (1) delay(100);
    }
    Display_showMessage("OLED READY");
    Serial.println("MCP23017を初期化中...");
    if (!mcp.begin_I2C(0x20, &Wire))
    {
        Serial.println("MCP23017が見つかりませんでした。");
        Display_showMessage("MCP23017 init failed");
        while (1)
        {
            delay(100);
        }
    }
    // IOエキスパンダ ピン初期化
    mcp.pinMode(MCP_PIN_SELECT_KEY, INPUT_PULLUP); // GPA0 / SW1
    mcp.pinMode(MCP_PIN_UP_KEY, INPUT_PULLUP);     // GPA1 / SW2
    mcp.pinMode(MCP_PIN_DOWN_KEY, INPUT_PULLUP);   // GPA2 / SW3
    mcp.pinMode(MCP_PIN_REC_SW, INPUT);

    mcp.pinMode(8, OUTPUT);
    mcp.pinMode(9, OUTPUT);
    mcp.pinMode(10, OUTPUT);

    mcp.digitalWrite(8, LOW);
    mcp.digitalWrite(9, LOW);
    mcp.digitalWrite(10, LOW);

    // LSM6DSV16X初期化
    Serial.println("LSM6DSV16Xを初期化中...");
    LSM6DSV16X.begin();
    LSM6DSV16X.Enable_X();
    // Enable Pedometer.
    LSM6DSV16X.Enable_Pedometer(LSM6DSV16X_INT1_PIN);
    previous_tick = millis();

    if (!SDCard_begin(mcp))
    {
        while (1)
            delay(100);
    }
    SDCard_setIntervals(
        appSettings.logIntervalMs,
        appSettings.sdFlushIntervalMs
    );

    // GPS初期化
    Serial.println("GPS UARTを初期化中...");
    gpsuart.setRxBufferSize(4096);
    gpsuart.begin(
        GPSBaud,
        SERIAL_8N1,
        RXPin,
        TXPin
    );

    Serial.println("Wi-Fi機能(Traccar機能)を初期化中...");
    // config.hから定義された値を使用
    TraccarConfig tc;
    tc.ssid        = WIFI_SSID;
    tc.password    = WIFI_PASSWORD;
    tc.serverUrl   = SERVER_URL;   // example "http://example.ex:5055"
    tc.deviceId    = DEVICE_ID;
    tc.queueLength = 256;
    WiFiTraccar_setEnabled(appSettings.wifiEnabled);
    WiFiTraccar_begin(tc);
    // BLE初期化
    Bluetooth_setEnabled(appSettings.bluetoothEnabled);

    Display_showMessage("ALL OK");
    Display_setPowerSave(false);
    displaySleeping = false;
    last_press_ms = millis();
    lastDisplay = 0;

    Serial.println("========================");
    Serial.println("SYSTEM READY");
    Serial.println("========================");
}

void loop()
{
    // GPS受信処理より先にキーを確認し、操作の遅れを抑える
    Input_poll();

    // 最後のキー操作から10秒経過したらOLEDだけを消灯する
    const uint32_t now = millis();
    const bool shouldSleep =
        (uint32_t)(now - last_press_ms) >= DISPLAY_SLEEP_TIMEOUT_MS;

    if (shouldSleep != displaySleeping)
    {
        displaySleeping = shouldSleep;
        Display_setPowerSave(displaySleeping);

        // 復帰後は次の描画で直ちに画面を更新する
        if (!displaySleeping)
            lastDisplay = 0;
    }

    bool gpsReceiving = false;

    while (gpsuart.available())
    {
        // GPS受信データが多い場合も、受信処理中にキーを確認する
        Input_poll();

        char c = (char)gpsuart.read();
        gpsReceiving = true;
        if (c == '\n')
        {
            if (line.length() > 0)
            {
                // BLEにはCR/LFを含む受信原文を送る。解析用コピーだけtrimする。
                String rawNmea = line;
                rawNmea += '\n';
                Bluetooth_sendNMEA(rawNmea);

                String sentence = line;
                sentence.trim();

                if (sentence.length() > 0 && gps.analyze_sentence(sentence))
                {
                    gpsValid = static_cast<bool>(gps.RMC);
                    if (gpsValid)
                        gpsFields = buildGpsFields();

                    if (sentence.length() >= 6)
                    {
                        String sentenceType = sentence.substring(3, 6);
                        if (sentenceType == "RMC")
                            Nav_updateFromPygps2();
                        else if (sentenceType == "GSV")
                            Sat_updateFromPygps2(sentence);
                    }
                }
            }

            line = "";
        }
        else if (line.length() < 200)
        {
            line += c;
        }
    }

    mcp.digitalWrite(8, gpsReceiving ? HIGH : LOW);
    SDCard_update(recSwitchOn, gpsValid, gpsFields, step_count);

    float envTempC = 0.0f;
    float envHumPct = 0.0f;
    bool envValid = SDCard_getEnv(envTempC, envHumPct);

    // Traccar系
    static uint32_t lastTraccar = 0;
    if (appSettings.wifiEnabled && Nav_isFresh() &&
        millis() - lastTraccar >= appSettings.traccarIntervalMs) {
        lastTraccar = millis();
        TraccarPosition p;
        p.lat = navLat;  p.lon = navLon;  p.speedKmh = navSpeedKmh;
        p.altitude = gps.GGA.altitude.toFloat();
        p.hdop = gps.GGA.hdop.toFloat();
        p.accuracy = gps.GST.rms.toFloat();
        if (navCourseValid) p.bearing = navCourse;
        p.addInt("satellites", gps.GSV.num_satellites);   // 任意の項目
        if (envValid) {
            p.addNumber("temp", envTempC, 1);
            p.addNumber("hum", envHumPct, 1);
        }
        p.addInt("steps", step_count);
        WiFiTraccar_send(p);                               // キューに積むだけで即戻る
    }
    // OLED描画（スリープ中は描画しない）
    if (!displaySleeping &&
        (lastDisplay == 0 ||
         millis() - lastDisplay >= DISPLAY_REFRESH_MS))
    {
        lastDisplay = millis();

        DisplayData screen;
        screen.mode = uiMode;
        screen.rmcAvailable = static_cast<bool>(gps.RMC);
        screen.latitude = gps.RMC.latitude;
        screen.longitude = gps.RMC.longitude;
        screen.speedOverGround = gps.RMC.speed_over_ground;
        screen.courseOverGround = gps.RMC.course_over_ground;
        screen.localDateTime = gps.RMC.local_datetime;
        screen.datetimeValid = gps.RMC.datetime_valid;
        screen.gsaAvailable = static_cast<bool>(gps.GSA);
        screen.fixStatus = gps.GSA.fix_status;
        screen.fixSelect = gps.GSA.fix_select;
        screen.view_satellites = gps.GSV.num_satellites;
        screen.using_satellite = gps.GSA.satellites_used.size();
        screen.navFresh = Nav_isFresh();
        screen.navLat = navLat;
        screen.navLon = navLon;
        screen.navSpeedKmh = navSpeedKmh;
        screen.navCourse = navCourse;
        screen.navCourseValid = navCourseValid;
        screen.odoMeters = odoMeters;
        screen.envValid = envValid;
        screen.tempC = envTempC;
        screen.humPct = envHumPct;
        screen.stepCount = step_count;
        screen.trackPoints = trackPts;
        screen.trackCount = trackCount;
        screen.satellites = sats;
        screen.satelliteCount = MAX_SATS;
        screen.statusText = SDCard_statusText();

        TraccarStatus traccarStatus = WiFiTraccar_getStatus();
        screen.traccarQueued = traccarStatus.queued;
        screen.wifistatusText = traccarStateText(traccarStatus);

        if (ConfigMenu_isOpen())
            ConfigMenu_draw();
        else
            Display_draw(screen);
    }

    if (mems_event)
    {
        mems_event = 0;
        LSM6DSV16X_Event_Status_t status;
        LSM6DSV16X.Get_X_Event_Status(&status);

        if (status.StepStatus)
        {
            LSM6DSV16X.Get_Step_Count(&step_count);
            snprintf(report, sizeof(report), "Step counter: %d", step_count);
            Serial.println(report);
        }
    }

    // 歩数カウンターを3秒ごとに更新
    const uint32_t current_tick = millis();
    if (current_tick - previous_tick >= 3000)
    {
        LSM6DSV16X.Get_Step_Count(&step_count);
        snprintf(report, sizeof(report), "Step counter: %d", step_count);
        Serial.println(report);
        previous_tick = current_tick;
    }
}