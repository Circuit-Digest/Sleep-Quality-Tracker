#include <Arduino.h>
#include <ArduinoJson.h>
#include <BH1750.h>
#include <CircuitDigestCloud.h>
#include <DHT.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <Wire.h>
#include <esp_arduino_version.h>
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#include <ESP_I2S.h> // ESP32 Arduino core 3.x
I2SClass I2S;
#else
#include <driver/i2s.h> // ESP32 Arduino core 2.x
#endif
#include <math.h>
#define WIFI_SSID "your_ssid" // 2.4 GHz only
#define WIFI_PASS "your_wifi_password"

#define CD_API_KEY "your_api_key"

// CircuitDigest Cloud IoT dashboard (Devices page)
#define CD_DEVICE_ID "Your_device_id"
#define CD_DEVICE_KEY "Your_Device_key"

// Overnight report notifications
#define NOTIFY_EMAIL "Your_mail_id"
// ====================================================================================

// ---------- CircuitDigest Cloud variable keys (must match Dashboard > Variables) ----------
#define KEY_TEMP "temperature-1"
#define KEY_HUM "humidity-1"
#define KEY_LIGHT "level-5"
#define KEY_AIR "analog-input-1"   // rise above clean-air baseline (relative, not ppm)
#define KEY_NOISE "analog-input-2" // dB
#define PUBLISH_INTERVAL_MS 5000

// ---------- Pins ----------
#define PIN_SDA 21
#define PIN_SCL 22
#define PIN_DHT 4
#define PIN_MQ 35
// INMP441 I2S microphone
#define PIN_I2S_SCK 26 // INMP441 SCK
#define PIN_I2S_WS 25  // INMP441 WS
#define PIN_I2S_SD 32  // INMP441 SD (data out)

DHT dht(PIN_DHT, DHT11);
BH1750 lightMeter;
CircuitDigestCloud cd;

// ---------- Sensor state ----------
struct Reading {
    float temp = NAN;
    float hum = NAN;
    float lux = NAN;
    float noise = 0;  // approx. sound level in dB SPL (INMP441)
    int air = 0;      // raw MQ ADC (0-4095)
    int airDelta = 0; // rise above clean-air baseline
};
Reading r;

bool okBH = false, okDHT = false, okMic = false, okMQ = false;
float airBaseline = -1;
unsigned long bootMs;

struct Score {
    int total = 0;
    int temp = 0, hum = 0, light = 0, noise = 0, air = 0;
    String decision = "Starting...";
};
Score sc;

// ---------- types used by the AI advisor / overnight report ----------
struct MinPt {
    uint32_t ts;    // unix time (UTC), 0 if the clock was not synced
    uint8_t score;  // average local sleep score in the minute
    int16_t temp10; // temperature * 10
    uint8_t hum;
    uint16_t lux;  // brightest in the minute
    uint8_t noise; // loudest dB in the minute
    uint16_t air;  // largest air-quality rise in the minute
    uint8_t f[5];  // average factor scores: temp, hum, light, noise, air
};

struct Facts {
    int n = 0, avg = 0, minScore = 0;
    int bad[5] = {0, 0, 0, 0, 0};      // minutes out of range (factor score < 70)
    int winStart[5] = {0, 0, 0, 0, 0}; // longest continuous out-of-range window
    int winLen[5] = {0, 0, 0, 0, 0};
    String peak[5];
    float tempPeak = 19.5;
    String hourly;
    String drops; // up to 3 biggest sudden drops
    String worstMoment;
    int dropCount = 0;
};

struct Report {
    String title, details, problem, when, peak, ideal, fix, fixShort, rating;
    int avg = 0;
};

// ---------- Helpers ----------
int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Linear score: 100 inside [idealLo, idealHi], falling to 0 at badLo / badHi
int bandScore(float v, float badLo, float idealLo, float idealHi, float badHi) {
    if (v >= idealLo && v <= idealHi)
        return 100;
    if (v < idealLo)
        return clampi((int)(100.0 * (v - badLo) / (idealLo - badLo)), 0, 100);
    return clampi((int)(100.0 * (badHi - v) / (badHi - idealHi)), 0, 100);
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void i2sInit() {
    I2S.setPins(PIN_I2S_SCK, PIN_I2S_WS, -1, PIN_I2S_SD, -1); // bclk, ws, dout, din, mclk
    I2S.setTimeout(200);
    I2S.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO,
              I2S_STD_SLOT_BOTH);
}
// Reads stereo frames and returns the mono channel that carries the sound
// (the mic's data lands on left or right depending on the L/R pin and driver).
static size_t i2sGet(int32_t *buf, size_t bytesWanted) {
    static int32_t st[512];
    size_t want = bytesWanted * 2 < sizeof(st) ? bytesWanted * 2 : sizeof(st);
    size_t got = I2S.readBytes((char *)st, want);
    int frames = got / 8;
    double eL = 0, eR = 0;
    for (int i = 0; i < frames; i++) {
        eL += labs((long)(st[2 * i] >> 8));
        eR += labs((long)(st[2 * i + 1] >> 8));
    }
    int ch = eR > eL ? 1 : 0;
    for (int i = 0; i < frames; i++)
        buf[i] = st[2 * i + ch];
    return (size_t)frames * 4;
}
#else
static size_t i2sGet(int32_t *buf, size_t bytesWanted) {
    size_t got = 0;
    i2s_read(I2S_NUM_0, buf, bytesWanted, &got, 200);
    return got;
}
void i2sInit() {
    i2s_config_t cfg = {};
    cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
    cfg.sample_rate = 16000;
    cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
    cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT; // L/R pin tied to GND
    cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    cfg.dma_buf_count = 4;
    cfg.dma_buf_len = 256;
    i2s_pin_config_t pins = {};
    pins.bck_io_num = PIN_I2S_SCK;
    pins.ws_io_num = PIN_I2S_WS;
    pins.data_out_num = I2S_PIN_NO_CHANGE;
    pins.data_in_num = PIN_I2S_SD;
    i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL);
    i2s_set_pin(I2S_NUM_0, &pins);
}
#endif

// Returns approx. dB SPL (INMP441: -26 dBFS = 94 dB SPL). Sets *alive=false if the line is dead.
float readNoise(bool *alive) {
    static int32_t buf[512];
    i2sGet(buf, sizeof(buf)); // discard stale samples
    size_t bytes = i2sGet(buf, sizeof(buf));
    int n = bytes / 4;
    if (n < 16) {
        if (alive)
            *alive = false;
        return 0;
    }
    double mean = 0;
    for (int i = 0; i < n; i++)
        mean += (buf[i] >> 8);
    mean /= n;
    double sq = 0;
    bool allZero = true;
    for (int i = 0; i < n; i++) {
        if (buf[i] != 0)
            allZero = false;
        double d = (buf[i] >> 8) - mean;
        sq += d * d;
    }
    double rms = sqrt(sq / n);
    if (alive)
        *alive = !allZero;
    if (rms < 1)
        rms = 1;
    double dbfs = 20.0 * log10(rms / 8388608.0);
    return (float)(dbfs + 120.0); // 94 dB SPL = -26 dBFS
}

int readAirRaw() {
    long sum = 0;
    for (int i = 0; i < 16; i++) {
        sum += analogRead(PIN_MQ);
        delay(2);
    }
    return sum / 16;
}

// ---------- Startup self-check ----------
void selfCheck() {
    Serial.println("\n===== HARDWARE CHECK =====");

    // I2C scan
    Serial.print("I2C devices: ");
    int found = 0;
    for (uint8_t a = 1; a < 127; a++) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) {
            Serial.printf("0x%02X ", a);
            found++;
        }
    }
    if (!found)
        Serial.print("none");
    Serial.println();

    okBH = lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE);
    Serial.printf("BH1750  (light)  : %s\n", okBH ? "OK" : "FAIL - check SDA=21 SCL=22 VCC GND");

    delay(1200);
    float t = dht.readTemperature(), h = dht.readHumidity();
    okDHT = !isnan(t) && !isnan(h) && !(t == 0 && h == 0); // 0/0 = bad/loose wiring
    if (okDHT)
        Serial.printf("DHT11   (temp)   : OK  %.1f C, %.0f %%\n", t, h);
    else
        Serial.println("DHT11   (temp)   : FAIL - check DATA=GPIO4, VCC, GND");

    // Mic: INMP441 over I2S. All-zero samples = SD/SCK/WS miswired or no power.
    float db = readNoise(&okMic);
    Serial.printf("INMP441 (noise)  : %s (%.0f dB)\n",
                  okMic ? "OK" : "FAIL - check SCK=26 WS=25 SD=32 VDD=3.3V GND L/R=GND", db);

    int mq = readAirRaw();
    okMQ = mq > 20 && mq < 4090;
    Serial.printf("MQ      (air)    : %s (raw %d)\n",
                  okMQ ? "OK (needs ~5 min warm-up)" : "FAIL - check AO=GPIO35, VCC, GND", mq);

    Serial.println("==========================\n");
}

// ---------- Sleep score (shown in the Serial Monitor) ----------
void computeScore() {
    // Weights: temp 25, light 25, noise 20, humidity 15, air 15
    sc.temp = okDHT ? bandScore(r.temp, 10, 17, 22, 32) : 50;
    sc.hum = okDHT ? bandScore(r.hum, 15, 40, 60, 85) : 50;
    sc.light = okBH ? bandScore(r.lux, -1, 0, 5, 150) : 50;
    sc.noise = okMic ? bandScore(r.noise, -1, 0, 35, 70) : 50; // dB SPL: <=35 ideal, 70+ bad
    sc.air = okMQ ? bandScore(r.airDelta, -1, 0, 100, 900) : 50;

    float total =
        sc.temp * 0.25 + sc.light * 0.25 + sc.noise * 0.20 + sc.hum * 0.15 + sc.air * 0.15;
    sc.total = clampi((int)(total + 0.5), 0, 100);

    // Decision: act on the worst factor
    struct {
        const char *msg;
        int s;
    } f[5] = {
        {"Room too warm/cold - adjust temperature (ideal 17-22 C)", sc.temp},
        {"Humidity out of range - ideal 40-60 %", sc.hum},
        {"Too bright - switch off lights, close curtains", sc.light},
        {"Too noisy - reduce noise sources", sc.noise},
        {"Stuffy air - open a window or ventilate", sc.air},
    };
    int worst = 0;
    for (int i = 1; i < 5; i++)
        if (f[i].s < f[worst].s)
            worst = i;

    if (sc.total >= 85)
        sc.decision = "Excellent sleep conditions. No action needed.";
    else if (f[worst].s >= 80)
        sc.decision = "Good conditions. Minor tweaks only.";
    else
        sc.decision = f[worst].msg;
}

// ======================================================================
//  AI ADVISOR + OVERNIGHT REPORT  (Circuit Digest Cloud AI Decision Engine)
//  - Event-driven advice: asks only when conditions change (or after a long quiet spell),
//    with a minimum gap, so the free tier (15 calls/day) is never wasted.
//  - Overnight report: every minute of the night is logged. At SUMMARY_HOUR the board works out
//    which factor was out of range, WHEN, for how long and how badly, lets the AI Decision
//    Engine judge the night (rating, main problem, best fix), and sends a plain-text report by
//    email (set NOTIFY_EMAIL in the EDIT THESE block).
//  - The AI only answers yes/no, choice and score questions, so the facts in the report (times,
//    peaks, durations) are computed here; the AI supplies the judgement.
//  - Serial Monitor commands: "analyze" (local analysis only), "report" (AI, print only),
//    "send" (AI + send the notifications now).
// ======================================================================
#ifndef TZ_OFFSET_SEC
#define TZ_OFFSET_SEC 19800 // IST (UTC+5:30) - change for your time zone
#endif
#ifndef SUMMARY_HOUR
#define SUMMARY_HOUR 7 // overnight report time (local, needs Wi-Fi time)
#endif
#ifndef NIGHT_START_HOUR
#define NIGHT_START_HOUR 21 // night log runs from 21:00 to SUMMARY_HOUR
#endif

// ---- email notification (set NOTIFY_EMAIL in the EDIT THESE block; leave empty to disable) ----
#ifndef NOTIFY_EMAIL
#define NOTIFY_EMAIL "" // must be linked/verified in your account
#endif
#ifndef EMAIL_TEMPLATE
#define EMAIL_TEMPLATE "Device Notification" // variables: title, description, var1, var2
#endif

#define AI_URL "https://www.circuitdigest.cloud/api/v1/ai-decision/decide"
#define AI_DAILY_CAP 12                         // stay under the 15/day free tier
#define AI_FIRST_DELAY_MS (3UL * 60UL * 1000UL) // first assessment after warm-up
#define AI_MIN_GAP_MS (20UL * 60UL * 1000UL)    // never ask more often than this
#define AI_MAX_QUIET_MS (3UL * 3600UL * 1000UL) // ask anyway after this long
#define AI_CHANGE_POINTS 15                     // score change that counts as an event

const char *FNAME[5] = {"temperature", "humidity", "light", "noise", "air quality"};
const char *PNAME[6] = {"No major problem", "Temperature", "Humidity", "Light", "Noise",
                        "Air quality"};
const char *IDEAL[5] = {"17-22 C", "40-60 %", "under 5 lux", "under 35 dB", "clean air"};
const char *RATING[4] = {"Poor", "Fair", "Good", "Excellent"};
const char *ACTION_TEXT[7] = {
    "No action needed", "Cool the room (fan / AC / open a window)",
    "Warm the room",    "Reduce light (switch off lights, close curtains)",
    "Reduce noise",     "Ventilate (open a window)",
    "Adjust humidity"};
const char *ACTION_SHORT[7] = {"None",         "Cool room", "Warm room",      "Reduce light",
                               "Reduce noise", "Ventilate", "Adjust humidity"};

const char *Q_EVENT =
    R"JSON({"sleep_ready":{"type":"yes_no","instructions":"Are these room conditions good for sleep?"},"best_action":{"type":"choice","instructions":"What is the single most useful thing to do right now to improve the room for sleep?","criteria":{"no_action":"Conditions are fine, do nothing","cool_room":"Room too warm: use a fan or AC or open a window","warm_room":"Room too cold: add warmth","reduce_light":"Too bright: switch off lights or close curtains","reduce_noise":"Too noisy: reduce or block the noise","ventilate":"Stuffy air: open a window or ventilate","adjust_humidity":"Humidity out of range"}},"sleep_score":{"type":"score","instructions":"Rate how suitable the room is for sleep right now","criteria":["Poor","Fair","Good","Excellent"]}})JSON";

const char *Q_NIGHT =
    R"JSON({"night_quality":{"type":"score","instructions":"Rate how suitable the room conditions were for sleep over the whole night","criteria":["Poor","Fair","Good","Excellent"]},"main_problem":{"type":"choice","instructions":"Which factor hurt sleep the most overnight? Weigh how long and how far it was out of range.","criteria":{"none":"No real problem","temperature":"Temperature out of range","humidity":"Humidity out of range","light":"Too much light","noise":"Too much noise","air":"Stuffy air"}},"second_problem":{"type":"choice","instructions":"Which factor was the second biggest problem?","criteria":{"none":"No second problem","temperature":"Temperature out of range","humidity":"Humidity out of range","light":"Too much light","noise":"Too much noise","air":"Stuffy air"}},"best_fix":{"type":"choice","instructions":"What single change would improve the sleep conditions the most tomorrow night?","criteria":{"no_action":"Nothing needs changing","cool_room":"Cool the room","warm_room":"Warm the room","reduce_light":"Block or reduce light","reduce_noise":"Reduce noise","ventilate":"Improve ventilation","adjust_humidity":"Adjust humidity"}},"disturbed":{"type":"yes_no","instructions":"Were the conditions likely to have disturbed sleep at some point during the night?"}})JSON";

// ---- helpers ----
bool localTime(struct tm *t) { return getLocalTime(t, 0) && t->tm_year > 120; }
int dayKey(const struct tm &t) { return (t.tm_year - 100) * 400 + t.tm_yday; }
int factorScore(int k) {
    switch (k) {
    case 0:
        return sc.temp;
    case 1:
        return sc.hum;
    case 2:
        return sc.light;
    case 3:
        return sc.noise;
    default:
        return sc.air;
    }
}
int worstFactor() {
    int w = 0;
    for (int k = 1; k < 5; k++)
        if (factorScore(k) < factorScore(w))
            w = k;
    return w;
}
int codeOf(const char *ans, const char *const *names, int n) {
    for (int i = 0; i < n; i++)
        if (ans && strcmp(ans, names[i]) == 0)
            return i;
    return 0;
}

// ---- daily call budget, kept in flash so resets cannot burn the quota ----
Preferences prefs;
int aiDay = -1, aiUsedToday = 0;
void quotaLoad() {
    prefs.begin("ai", false);
    aiDay = prefs.getInt("day", -1);
    aiUsedToday = prefs.getInt("used", 0);
}
void quotaRoll() {
    struct tm t;
    if (localTime(&t) && dayKey(t) != aiDay) {
        aiDay = dayKey(t);
        aiUsedToday = 0;
        prefs.putInt("day", aiDay);
        prefs.putInt("used", 0);
    }
}
void quotaCount() {
    aiUsedToday++;
    prefs.putInt("day", aiDay);
    prefs.putInt("used", aiUsedToday);
}

// ---- one-minute roll-ups: 30-minute trend + the night log ----
#define RING 30
MinPt ring[RING];
int ringN = 0;
#define NLOG_MAX 720 // 12 hours, one point per minute
MinPt nlog[NLOG_MAX];
int nlogN = 0;

struct Acc {
    int n = 0;
    long score = 0;
    long f[5] = {0, 0, 0, 0, 0};
    int noiseMax = 0, luxMax = 0, airMax = 0;
    float temp = 0, hum = 0;
} acc;
bool prevNight = false;
int lastMinScore = 0;

void accTick() {
    acc.n++;
    acc.score += sc.total;
    for (int k = 0; k < 5; k++)
        acc.f[k] += factorScore(k);
    int nz = clampi((int)r.noise, 0, 255);
    if (nz > acc.noiseMax)
        acc.noiseMax = nz;
    int lx = clampi(isnan(r.lux) ? 0 : (int)r.lux, 0, 65535);
    if (lx > acc.luxMax)
        acc.luxMax = lx;
    if (r.airDelta > acc.airMax)
        acc.airMax = clampi(r.airDelta, 0, 65535);
    acc.temp += isnan(r.temp) ? 0 : r.temp;
    acc.hum += isnan(r.hum) ? 0 : r.hum;
}

void minuteRollup() {
    if (!acc.n)
        return;
    MinPt p;
    time_t now_t = time(nullptr);
    p.ts = now_t > 1700000000 ? (uint32_t)now_t : 0;
    p.score = acc.score / acc.n;
    for (int k = 0; k < 5; k++)
        p.f[k] = acc.f[k] / acc.n;
    p.temp10 = (int16_t)(acc.temp / acc.n * 10);
    p.hum = (uint8_t)(acc.hum / acc.n);
    p.noise = acc.noiseMax;
    p.lux = acc.luxMax;
    p.air = acc.airMax;
    acc = Acc();
    lastMinScore = p.score;

    if (ringN < RING)
        ring[ringN++] = p;
    else {
        memmove(ring, ring + 1, (RING - 1) * sizeof(MinPt));
        ring[RING - 1] = p;
    }

    // night log: only 21:00-07:00 when the clock is known, always otherwise
    struct tm t;
    bool synced = localTime(&t);
    bool isNight = !synced || t.tm_hour >= NIGHT_START_HOUR || t.tm_hour < SUMMARY_HOUR;
    if (isNight && !prevNight)
        nlogN = 0; // a new night starts
    prevNight = isNight;
    if (isNight && nlogN < NLOG_MAX)
        nlog[nlogN++] = p;
}

// ---- AI call ----
struct AIState {
    bool have = false;
    int ready = 0, score = -1, action = 0;
    float conf = 0;
} ai;
unsigned long lastCallMs = 0;
bool haveCalled = false;
int scoreAtCall = 0, worstAtCall = 0, lastSummaryDay = -1;

// Sends one request. Returns true on HTTP 200 + valid JSON (and counts it against the quota).
bool callAI(const String &input, const char *questions, JsonDocument &doc) {
    if (WiFi.status() != WL_CONNECTED || strlen(CD_API_KEY) == 0)
        return false;
    const String B = "----SleepMonitorBoundary";
    String body = "--" + B + "\r\nContent-Disposition: form-data; name=\"input\"\r\n\r\n" + input +
                  "\r\n--" + B + "\r\nContent-Disposition: form-data; name=\"questions\"\r\n\r\n" +
                  questions + "\r\n--" + B + "--\r\n";
    Serial.printf("[AI] Asking (%d chars)\n", (int)input.length());
    WiFiClientSecure client;
    client.setInsecure(); // demo: skips certificate check
    HTTPClient http;
    http.setTimeout(25000);
    if (!http.begin(client, AI_URL))
        return false;
    http.addHeader("X-API-Key", CD_API_KEY);
    http.addHeader("Content-Type", "multipart/form-data; boundary=" + B);
    int code = http.POST(body);
    String payload = code > 0 ? http.getString() : String();
    http.end();
    Serial.printf("[AI] HTTP %d %s\n", code, payload.substring(0, 160).c_str());
    if (code != 200)
        return false;
    quotaCount();
    return !deserializeJson(doc, payload);
}

String contextText() {
    String s;
    struct tm t;
    if (localTime(&t)) {
        char b[8];
        snprintf(b, sizeof b, "%02d:%02d", t.tm_hour, t.tm_min);
        s += String("Local time ") + b + ". ";
    }
    s += "Now: temperature " + String(r.temp, 1) + " C, humidity " + String(r.hum, 0) +
         " %, light " + String(r.lux, 1) + " lux, noise " + String(r.noise, 0) +
         " dB, air-quality rise " + String(r.airDelta) + " (0-4095 scale). ";
    if (ringN >= 5) {
        long sum = 0;
        int mn = 101, nmax = 0, lmax = 0;
        for (int i = 0; i < ringN; i++) {
            sum += ring[i].score;
            if (ring[i].score < mn)
                mn = ring[i].score;
            if (ring[i].noise > nmax)
                nmax = ring[i].noise;
            if (ring[i].lux > lmax)
                lmax = ring[i].lux;
        }
        s += "Last " + String(ringN) + " min: sleep-score average " + String(sum / ringN) +
             " (lowest " + String(mn) + "), temperature " + String(ring[0].temp10 / 10.0, 1) +
             " -> " + String(ring[ringN - 1].temp10 / 10.0, 1) + " C, loudest " + String(nmax) +
             " dB, brightest " + String(lmax) + " lux. ";
    }
    String bad;
    for (int k = 0; k < 5; k++)
        if (factorScore(k) < 70)
            bad += String(FNAME[k]) + " (" + String(factorScore(k)) + "/100) ";
    if (bad.length())
        s += "Factors out of range: " + bad + ". ";
    else
        s += "All factors in range. ";
    if (haveCalled && ai.have)
        s += "Previous advice " + String((millis() - lastCallMs) / 60000) +
             " min ago: " + ACTION_TEXT[ai.action] + ". ";
    return s;
}

void runAdvice() {
    lastCallMs = millis();
    haveCalled = true;
    scoreAtCall = lastMinScore;
    worstAtCall = worstFactor();
    JsonDocument doc;
    if (!callAI("Bedroom sleep conditions. " + contextText(), Q_EVENT, doc)) {
        Serial.println("[AI] advice request failed");
        return;
    }
    JsonObject a = doc["answers"];
    const char *ready = a["sleep_ready"]["answer"] | "";
    const char *act = a["best_action"]["answer"] | "";
    static const char *const names[7] = {"no_action",      "cool_room",    "warm_room",
                                         "reduce_light",   "reduce_noise", "ventilate",
                                         "adjust_humidity"};
    ai.ready = strcmp(ready, "yes") == 0 ? 1 : 0;
    ai.score = a["sleep_score"]["answer"] | -1;
    ai.action = codeOf(act, names, 7);
    ai.conf = (a["best_action"]["confidence"] | 0.0f) * 100.0f;
    ai.have = true;
    Serial.printf("[AI] ADVICE: %s (confidence %.0f%%) | sleep ready: %s | score %d/3\n",
                  ACTION_TEXT[ai.action], ai.conf, ai.ready ? "yes" : "no", ai.score);
}

// ======================================================================
//  OVERNIGHT ANALYSIS
// ======================================================================
String tlabel(int i) { // clock time of night-log point i (or "+3h05" when the clock is unknown)
    char b[12];
    if (nlog[i].ts) {
        time_t t = nlog[i].ts;
        struct tm tm;
        localtime_r(&t, &tm);
        snprintf(b, sizeof b, "%02d:%02d", tm.tm_hour, tm.tm_min);
    } else
        snprintf(b, sizeof b, "+%dh%02d", i / 60, i % 60);
    return String(b);
}
String dur(int m) {
    if (m >= 60) {
        char b[12];
        snprintf(b, sizeof b, "%dh%02d", m / 60, m % 60);
        return String(b);
    }
    return String(m) + " min";
}
// value of factor k at point p, as text
String valText(int k, const MinPt &p) {
    switch (k) {
    case 0:
        return String(p.temp10 / 10.0, 1) + " C";
    case 1:
        return String(p.hum) + " %";
    case 2:
        return String(p.lux) + " lux";
    case 3:
        return String(p.noise) + " dB";
    default:
        return "air +" + String(p.air);
    }
}

String winText(const Facts &F, int k) {
    return tlabel(F.winStart[k]) + "-" + tlabel(F.winStart[k] + F.winLen[k] - 1) + " (" +
           dur(F.winLen[k]) + ")";
}

void analyzeNight(Facts &F) {
    F.n = nlogN;
    long sum = 0;
    int minIdx = 0;
    F.minScore = 101;
    for (int i = 0; i < F.n; i++) {
        sum += nlog[i].score;
        if (nlog[i].score < F.minScore) {
            F.minScore = nlog[i].score;
            minIdx = i;
        }
    }
    F.avg = F.n ? sum / F.n : 0;

    // out-of-range minutes, longest window and peak value per factor
    for (int k = 0; k < 5; k++) {
        int cur = 0, curStart = 0;
        for (int i = 0; i < F.n; i++) {
            if (nlog[i].f[k] < 70) {
                if (!cur)
                    curStart = i;
                cur++;
                F.bad[k]++;
                if (cur > F.winLen[k]) {
                    F.winLen[k] = cur;
                    F.winStart[k] = curStart;
                }
            } else
                cur = 0;
        }
        if (!F.winLen[k])
            continue;
        int a = F.winStart[k], b = a + F.winLen[k] - 1, best = a;
        for (int i = a; i <= b; i++) {
            bool worse = false;
            switch (k) {
            case 0:
                worse = fabs(nlog[i].temp10 / 10.0 - 19.5) > fabs(nlog[best].temp10 / 10.0 - 19.5);
                break;
            case 1:
                worse = abs((int)nlog[i].hum - 50) > abs((int)nlog[best].hum - 50);
                break;
            case 2:
                worse = nlog[i].lux > nlog[best].lux;
                break;
            case 3:
                worse = nlog[i].noise > nlog[best].noise;
                break;
            default:
                worse = nlog[i].air > nlog[best].air;
            }
            if (worse)
                best = i;
        }
        F.peak[k] = valText(k, nlog[best]);
        if (k == 0)
            F.tempPeak = nlog[best].temp10 / 10.0;
    }

    // hourly average score
    int bucket = -1, bsum = 0, bn = 0;
    String curLabel;
    for (int i = 0; i < F.n; i++) {
        int key;
        char lb[8];
        if (nlog[i].ts) {
            time_t t = nlog[i].ts;
            struct tm tm;
            localtime_r(&t, &tm);
            key = tm.tm_hour;
            snprintf(lb, sizeof lb, "%02dh", tm.tm_hour);
        } else {
            key = i / 60;
            snprintf(lb, sizeof lb, "h%d", key + 1);
        }
        if (key != bucket) {
            if (bn)
                F.hourly += curLabel + " " + String(bsum / bn) + ", ";
            bucket = key;
            bsum = 0;
            bn = 0;
            curLabel = lb;
        }
        bsum += nlog[i].score;
        bn++;
    }
    if (bn)
        F.hourly += curLabel + " " + String(bsum / bn);

    // biggest sudden drops (score fell >= 12 points from one minute to the next)
    int di[3] = {-1, -1, -1}, dd[3] = {0, 0, 0};
    for (int i = 1; i < F.n; i++) {
        int d = (int)nlog[i - 1].score - (int)nlog[i].score;
        if (d < 12)
            continue;
        F.dropCount++;
        int w = 0; // replace the smallest of the top 3
        for (int q = 1; q < 3; q++)
            if (dd[q] < dd[w])
                w = q;
        if (d > dd[w]) {
            dd[w] = d;
            di[w] = i;
        }
    }
    for (int q = 0; q < 3; q++) {
        if (di[q] < 0)
            continue;
        int i = di[q], cause = 0, bestd = -1000;
        for (int k = 0; k < 5; k++) {
            int d = (int)nlog[i - 1].f[k] - (int)nlog[i].f[k];
            if (d > bestd) {
                bestd = d;
                cause = k;
            }
        }
        String one = tlabel(i) + " " + FNAME[cause] + " " + valText(cause, nlog[i]);
        if (F.drops.length())
            F.drops += "; ";
        F.drops += one;
        if (q == 0 || dd[q] > dd[0])
            F.worstMoment = one;
    }
    if (!F.worstMoment.length())
        F.worstMoment = tlabel(minIdx) + " lowest score " + String(F.minScore);
}

String factsText(const Facts &F) {
    String s = "Night report for a bedroom, " + String(F.n / 60.0, 1) + " hours measured (" +
               tlabel(0) + " to " + tlabel(F.n - 1) + "). Average sleep-condition score " +
               String(F.avg) + "/100, lowest " + String(F.minScore) +
               ". Ideal ranges: temperature 17-22 C, humidity 40-60 %, light under 5 lux, noise "
               "under 35 dB. Out-of-range minutes: ";
    for (int k = 0; k < 5; k++) {
        s += String(FNAME[k]) + " " + String(F.bad[k]);
        if (F.winLen[k])
            s += " (longest " + winText(F, k) + ", peak " + F.peak[k] + ")";
        s += k < 4 ? "; " : ". ";
    }
    s += "Hourly average score: " + F.hourly + ". ";
    s += F.dropCount ? "Sudden drops: " + F.drops + ". " : String("No sudden drops. ");
    return s;
}

int ratingFromAvg(int avg) { return avg >= 85 ? 3 : avg >= 70 ? 2 : avg >= 50 ? 1 : 0; }
int localMainProblem(const Facts &F) { // 0 none, else factor index + 1
    int w = 0;
    for (int k = 1; k < 5; k++)
        if (F.bad[k] > F.bad[w])
            w = k;
    return F.bad[w] >= max(10, F.n / 10) ? w + 1 : 0;
}
int fixForProblem(int p, const Facts &F) {
    switch (p) {
    case 1:
        return F.tempPeak > 19.5 ? 1 : 2;
    case 2:
        return 6;
    case 3:
        return 3;
    case 4:
        return 4;
    case 5:
        return 5;
    default:
        return 0;
    }
}

// ---- notification senders (templates are managed in your Circuit Digest Cloud account) ----
bool postJson(const String &url, const char *authName, const char *authValue, const String &body) {
    WiFiClientSecure client;
    client.setInsecure(); // demo: skips certificate check
    HTTPClient http;
    http.setTimeout(20000);
    if (!http.begin(client, url))
        return false;
    http.addHeader("Content-Type", "application/json");
    http.addHeader(authName, authValue);
    int code = http.POST(body);
    String resp = code > 0 ? http.getString() : String();
    http.end();
    Serial.printf("[NOTIFY] HTTP %d %s\n", code, resp.substring(0, 120).c_str());
    return code >= 200 && code < 300;
}

bool sendEmail(const Report &R) {
    JsonDocument d;
    d["to_email"] = NOTIFY_EMAIL;
    d["template_id"] = EMAIL_TEMPLATE;
    d["variables"]["title"] = R.title;
    d["variables"]["description"] = R.details;
    d["variables"]["var1"] = R.problem + (R.when.length() ? " " + R.when : String());
    d["variables"]["var2"] = "Fix: " + R.fixShort;
    String body;
    serializeJson(d, body);
    Serial.println("[NOTIFY] email ...");
    return postJson("https://www.circuitdigest.cloud/api/v1/email/send", "Authorization",
                    CD_API_KEY, body);
}

// mode 0 = local analysis only, 1 = + AI judgement (print only), 2 = + send notifications
void runNightReport(int today, int mode) {
    if (nlogN < 5) {
        Serial.printf("[REPORT] not enough night data yet (%d min logged)\n", nlogN);
        return;
    }
    Facts F;
    analyzeNight(F);
    String input = factsText(F);
    Serial.printf("[REPORT] analysis: %s\n", input.c_str());

    // local fallback judgement
    int q = ratingFromAvg(F.avg), p = localMainProblem(F), s = 0, fx = fixForProblem(p, F);
    bool aiOk = false, disturbed = F.dropCount > 0 || p > 0;
    if (mode >= 1 && aiUsedToday < AI_DAILY_CAP) {
        JsonDocument doc;
        if (callAI(input, Q_NIGHT, doc)) {
            JsonObject a = doc["answers"];
            static const char *const pn[6] = {"none",  "temperature", "humidity",
                                              "light", "noise",       "air"};
            static const char *const fn[7] = {"no_action",      "cool_room",    "warm_room",
                                              "reduce_light",   "reduce_noise", "ventilate",
                                              "adjust_humidity"};
            int aq = a["night_quality"]["answer"] | -1;
            if (aq >= 0 && aq <= 3)
                q = aq;
            p = codeOf(a["main_problem"]["answer"] | "", pn, 6);
            s = codeOf(a["second_problem"]["answer"] | "", pn, 6);
            fx = codeOf(a["best_fix"]["answer"] | "", fn, 7);
            disturbed = strcmp(a["disturbed"]["answer"] | "", "yes") == 0;
            aiOk = true;
        } else
            Serial.println("[REPORT] AI unavailable - using the local analysis");
    }

    Report R;
    R.avg = F.avg;
    R.rating = RATING[q];
    R.problem = PNAME[p];
    R.fix = ACTION_TEXT[fx];
    R.fixShort = ACTION_SHORT[fx];
    if (p > 0) {
        int k = p - 1;
        if (F.winLen[k]) {
            R.when = winText(F, k);
            R.peak = F.peak[k];
        }
        R.ideal = IDEAL[k];
    }
    R.title = "Sleep conditions " + String(F.avg) + "/100 (" + R.rating + ")";
    String d = "Night " + tlabel(0) + "-" + tlabel(F.n - 1) + " (" + String(F.n / 60.0, 1) +
               "h). Sleep-conditions score " + String(F.avg) + "/100, rating " + R.rating +
               (aiOk ? " (AI). " : " (local). ");
    if (p > 0) {
        d += "Main problem: " + R.problem;
        if (R.when.length())
            d += " out of range " + R.when + ", peak " + R.peak;
        d += ". ";
    } else
        d += "No major problem. ";
    if (s > 0 && s != p && F.winLen[s - 1])
        d += "Also: " + String(PNAME[s]) + " " + winText(F, s - 1) + ", peak " + F.peak[s - 1] +
             ". ";
    d += disturbed && F.dropCount ? "Worst moment: " + F.worstMoment + ". " : String("");
    d += "Fix: " + R.fix + ".";
    R.details = d;

    Serial.printf("[REPORT] %s\n[REPORT] %s\n", R.title.c_str(), R.details.c_str());
    if (mode < 2)
        return;

    bool any = false, ok = false;
    if (strlen(NOTIFY_EMAIL) && strlen(EMAIL_TEMPLATE)) {
        any = true;
        ok |= sendEmail(R);
    }
    if (!any)
        Serial.println("[NOTIFY] email not configured - set NOTIFY_EMAIL in the EDIT THESE block");
    if (today >= 0 && (ok || !any)) {
        lastSummaryDay = today;
        nlogN = 0; // night done
    }
}

// Called once per minute: decide whether the AI should be asked now.
bool pendingAdvice = false, pendingSummary = false;
void evaluateTriggers(unsigned long now) {
    if (!cd.connected())
        return;
    quotaRoll();
    struct tm t;
    bool synced = localTime(&t);

    // overnight report (may use the last quota slot)
    if (aiUsedToday < AI_DAILY_CAP) {
        bool due = synced ? (t.tm_hour >= SUMMARY_HOUR && t.tm_hour < 12 &&
                             lastSummaryDay != dayKey(t) && nlogN >= 120)
                          : (nlogN >= 480);
        if (due) {
            pendingSummary = true;
            return;
        }
    }

    // event-driven advice (keeps one slot in reserve for the report)
    if (aiUsedToday >= AI_DAILY_CAP - 1)
        return;
    bool gapOk = !haveCalled || now - lastCallMs >= AI_MIN_GAP_MS;
    if (!gapOk)
        return;
    bool first = !haveCalled && now - bootMs > AI_FIRST_DELAY_MS;
    bool changed =
        haveCalled && (abs(lastMinScore - scoreAtCall) >= AI_CHANGE_POINTS ||
                       (worstFactor() != worstAtCall && factorScore(worstFactor()) < 50));
    bool quiet = haveCalled && now - lastCallMs >= AI_MAX_QUIET_MS;
    if (first || changed || quiet)
        pendingAdvice = true;
}

// Serial Monitor commands: analyze | report | send
int pendingCmd = -1;
String cmdBuf;
void serialCommands() {
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            cmdBuf.trim();
            if (cmdBuf == "analyze")
                pendingCmd = 0;
            else if (cmdBuf == "report")
                pendingCmd = 1;
            else if (cmdBuf == "send")
                pendingCmd = 2;
            else if (cmdBuf.length())
                Serial.println("Commands: analyze | report | send");
            cmdBuf = "";
        } else if (cmdBuf.length() < 32)
            cmdBuf += c;
    }
}

// ---------- Main ----------
void setup() {
    Serial.begin(115200);
    delay(500);
    bootMs = millis();
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_MQ, ADC_11db);
    Wire.begin(PIN_SDA, PIN_SCL);
    dht.begin();
    i2sInit();

    selfCheck();

    WiFi.mode(WIFI_STA);
    WiFi.setTxPower(WIFI_POWER_8_5dBm); // lower radio current peaks; avoids brownout on weak USB
    cd.setDebug(&Serial); // prints [CD] status lines; comment out when everything works
    // begin() connects Wi-Fi itself; gives up after 30 s (loop() keeps retrying in the background)
    if (!cd.begin(WIFI_SSID, WIFI_PASS, CD_DEVICE_ID, CD_DEVICE_KEY, nullptr, 30))
        Serial.println("Wi-Fi not connected yet - retrying in the background");
    configTime(TZ_OFFSET_SEC, 0, "pool.ntp.org",
               "time.google.com"); // local clock for the AI context
    quotaLoad();
}

unsigned long lastSense = 0, lastPublish = 0, lastLog = 0, lastMinuteMs = 0;

void loop() {
    unsigned long now = millis();

    cd.loop(); // drives Wi-Fi reconnect, MQTT connection and heartbeat

    if (now - lastSense >= 2000) {
        lastSense = now;

        if (okBH)
            r.lux = lightMeter.readLightLevel();
        {
            float t = dht.readTemperature(), h = dht.readHumidity();
            bool good = !isnan(t) && !isnan(h) && !(t == 0 && h == 0);
            if (good) {
                r.temp = t;
                r.hum = h;
            }
            okDHT = good; // re-evaluated live so a wiring fault shows up
        }
        if (okMic)
            r.noise = readNoise(nullptr);
        r.air = readAirRaw();

        // Clean-air baseline: average over the first 60 s after boot, then only drift down slowly
        if (airBaseline < 0)
            airBaseline = r.air;
        if (now - bootMs < 60000)
            airBaseline = 0.9 * airBaseline + 0.1 * r.air;
        else if (r.air < airBaseline)
            airBaseline = 0.99 * airBaseline + 0.01 * r.air;
        r.airDelta = max(0, (int)(r.air - airBaseline));

        computeScore();
        accTick();
    }

    if (now - lastMinuteMs >= 60000) {
        lastMinuteMs = now;
        minuteRollup();
        evaluateTriggers(now);
    }

    // Publish to the CircuitDigest Cloud dashboard
    if (now - lastPublish >= PUBLISH_INTERVAL_MS && cd.connected()) {
        lastPublish = now;
        if (okDHT) {
            cd.publish(KEY_TEMP, r.temp);
            cd.publish(KEY_HUM, r.hum);
        }
        if (okBH && !isnan(r.lux))
            cd.publish(KEY_LIGHT, r.lux);
        if (okMic)
            cd.publish(KEY_NOISE, r.noise);
        if (okMQ)
            cd.publish(KEY_AIR, (float)r.airDelta);
    }

    // AI Advisor / overnight report (a call blocks for a few seconds)
    serialCommands();
    if (pendingCmd >= 0) {
        int m = pendingCmd;
        pendingCmd = -1;
        runNightReport(-1, m); // manual run: keeps the night log
    } else if (pendingSummary) {
        pendingSummary = false;
        struct tm t;
        runNightReport(localTime(&t) ? dayKey(t) : 1, 2);
    } else if (pendingAdvice) {
        pendingAdvice = false;
        runAdvice();
    }

    if (now - lastLog >= 2000) {
        lastLog = now;
        Serial.printf(
            "T=%.1fC H=%.0f%% Lux=%.1f Noise=%.0fdB Air=%d(+%d) | Score=%d | cloud:%s | %s\n",
            r.temp, r.hum, r.lux, r.noise, r.air, r.airDelta, sc.total,
            cd.connected() ? "up" : "down", sc.decision.c_str());
    }
}
