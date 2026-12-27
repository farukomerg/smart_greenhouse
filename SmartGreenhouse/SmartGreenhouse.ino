// ============================================================================
//  AI-assisted Smart Greenhouse - ESP32 (WROOM-32) + TB6612FNG + Blynk
//
//  sensors -> 8-day history -> TinyCast (pretrained forecaster, on the ESP32)
//          -> decision network (trained by tools/train_controller.py)
//          -> fan speed + fan time + pump time -> safety rules -> TB6612FNG
//
//  Everything runs on the ESP32. Without Wi-Fi the greenhouse keeps working.
//
//  Board: "ESP32 Dev Module"
//  Tools > Partition Scheme: "Huge APP (3MB No OTA/1MB SPIFFS)"
//  Settings: config.h     Pretrained weights: run tools/get_tinycast.py once
// ============================================================================
#include "config.h"
#ifndef PRESENTATION_MODE
#define PRESENTATION_MODE 0
#endif

#if BLYNK_USE_SSL
#include <BlynkSimpleEsp32_SSL.h>
#else
#include <BlynkSimpleEsp32.h>
#endif
#include <Adafruit_BME280.h>
#include <Adafruit_BMP280.h>
#include <DHT.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <Wire.h>
#include <esp_timer.h>
#include <time.h>

#include "controller_model.h"
#if __has_include("tinycast_weights.h")
#include "tinycast_weights.h"
#define HAS_TINYCAST 1
#else
#include "tinycast.h"
#define HAS_TINYCAST 0
#endif

// ---- Blynk datastreams -----------------------------------------------------
#define VP_TEMP        V0
#define VP_HUM         V1
#define VP_PRESS       V2
#define VP_SOIL        V3
#define VP_WATER       V4
#define VP_FAN         V5
#define VP_PUMP_TODAY  V6
#define VP_TEMP_FC     V7
#define VP_SOIL_FC     V8
#define VP_STATUS      V9
#define VP_AUTO        V10
#define VP_MANUAL_FAN  V11
#define VP_WATER_NOW   V12
#define VP_TEMP_TARGET V13
#define VP_SOIL_TARGET V14
#define VP_LIVE        V15

// ---- Shared state (protected by 'mtx') -------------------------------------
struct State {
  float temp = NAN, hum = NAN, press = NAN, soil = NAN, water = NAN;
  int soilRaw = 0, waterRaw = 0;
  float tempTarget = DEFAULT_TEMP_TARGET, soilTarget = DEFAULT_SOIL_TARGET;
  bool automatic = true, waterNow = false, clearLock = false;
  float manualFan = 0;
  float fanPct = 0;                 // speed right now
  float pumpToday = 0;              // seconds
  bool pumpLocked = false, lowWater = false;
  bool aiForecast = false;          // true = TinyCast, false = trend
  float dT = 0, dRH = 0, dS = 0;    // predicted change: 1 h, 1 h, 4 h
} st;
SemaphoreHandle_t mtx;
struct Lock {
  Lock() { xSemaphoreTake(mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(mtx); }
};

// ---- History: 256 samples per day, 8 days ----------------------------------
// One day = 256 steps, so the daily rhythm falls exactly on a TinyCast period.
const uint32_t SAMPLE_MS = 86400000UL / 256;    // 5 min 37.5 s
const float SAMPLE_MIN = 5.625f;
enum { S_TEMP, S_HUM, S_SOIL, S_N };
// Time between two decisions. Faster in presentation mode, so that people can see a reaction.
const uint32_t DECISION_MS = PRESENTATION_MODE ? 30000UL : CTRL_STEP_MIN * 60000UL;
struct History {
  uint32_t magic = 0x53475231;
  int32_t count = 0, head = 0;                  // head = next write position
  int64_t lastTime = 0;                         // Unix time of the last sample
  int16_t v[S_N][TC_L];                         // value x 100
} hist;
uint32_t samplesSinceBoot = 0;

TcForecast fc[S_N];
bool fcValid = false;
uint32_t fcSample = 0;                          // samplesSinceBoot when it was made

DHT dht(PIN_DHT, DHT11);
Adafruit_BME280 bme;
Adafruit_BMP280 bmp;
enum { NO_BARO, IS_BME, IS_BMP } baro = NO_BARO;
Preferences prefs;

// ============================================================================
//  Fan and pump
// ============================================================================
const int PWM_BITS = 10, PWM_MAX = 1023;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmInit(int pin, int hz, int) { ledcAttach(pin, hz, PWM_BITS); ledcWrite(pin, 0); }
void pwmWrite(int pin, float pct) { ledcWrite(pin, (uint32_t)(pct / 100.0f * PWM_MAX + 0.5f)); }
#else
void pwmInit(int pin, int hz, int ch) { ledcSetup(ch, hz, PWM_BITS); ledcAttachPin(pin, ch); ledcWrite(ch, 0); }
void pwmWrite(int pin, float pct) { ledcWrite(pin == PIN_FAN ? 0 : 2, (uint32_t)(pct / 100.0f * PWM_MAX + 0.5f)); }
#endif

volatile bool pumpOn = false;
volatile bool fanOn = false;
esp_timer_handle_t pumpTimer;

void updateStandby() { digitalWrite(PIN_STBY, (pumpOn || fanOn) && !DEMO_MODE ? HIGH : LOW); }

// Runs from a hardware timer: the pump stops even if a sensor or Wi-Fi hangs.
void pumpStop(void*) {
  pwmWrite(PIN_PUMP, 0);
  pumpOn = false;
  updateStandby();
}

void pumpRun(float seconds) {
  if (pumpOn || seconds <= 0) return;
  if (esp_timer_start_once(pumpTimer, (uint64_t)(seconds * 1e6f)) != ESP_OK) return;
  pumpOn = true;
  updateStandby();
  pwmWrite(PIN_PUMP, PUMP_POWER_PCT);
}

void fanSet(float pct) {
  if (pct > 0 && pct < FAN_MIN_PCT) pct = FAN_MIN_PCT;
  if (pct > 100) pct = 100;
  bool starting = pct > 0 && !fanOn;
  fanOn = pct > 0;
  updateStandby();
  if (starting) {                       // short full-power kick so it starts turning
    pwmWrite(PIN_FAN, 100);
    vTaskDelay(pdMS_TO_TICKS(400));
  }
  pwmWrite(PIN_FAN, pct);
  Lock l;
  st.fanPct = pct;
}

void motorsInit() {
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  pwmInit(PIN_FAN, FAN_PWM_HZ, 0);
  pwmInit(PIN_PUMP, PUMP_PWM_HZ, 2);
  esp_timer_create_args_t a = {};
  a.callback = pumpStop;
  a.name = "pump";
  esp_timer_create(&a, &pumpTimer);
}

// ============================================================================
//  Sensors
// ============================================================================
float toPercent(int raw, int raw0, int raw100) {
  return constrain(100.0f * (raw - raw0) / (float)(raw100 - raw0), 0.0f, 100.0f);
}

int readAdc(int pin) {                  // average of 32 readings
  uint32_t s = 0;
  for (int i = 0; i < 32; i++) s += analogRead(pin);
  return s / 32;
}

void baroInit() {
  Wire.begin(PIN_SDA, PIN_SCL);
  for (uint8_t adr : {0x76, 0x77}) {
    Wire.beginTransmission(adr);
    if (Wire.endTransmission() != 0) continue;
    if (bme.begin(adr)) { baro = IS_BME; break; }
    if (bmp.begin(adr)) { baro = IS_BMP; break; }
  }
  Serial.printf("[sensor] pressure sensor: %s\n",
                baro == IS_BME ? "BME280" : baro == IS_BMP ? "BMP280" : "NOT FOUND (check SDA/SCL)");
}

float demoWave(int part, float day) {   // invented greenhouse for DEMO_MODE
  float s = sinf(6.2831853f * (day - 0.375f)), n = 0.3f * sinf(day * 91.0f) + 0.2f * sinf(day * 227.0f);
  if (part == S_TEMP) return 24 + 5 * s + n;
  if (part == S_HUM) return 62 - 14 * s + 2 * n;
  return 62 - 10 * (day - floorf(day)) + n;
}

void readSensors() {
  static float lastDhtT = NAN, lastDhtH = NAN;
  static int dhtFails = 0;
  float T, H, P = NAN;
  int sRaw, wRaw;
  if (DEMO_MODE) {
    float day = millis() / 86400000.0f + 0.55f;
    T = demoWave(S_TEMP, day); H = demoWave(S_HUM, day); P = 1014;
    sRaw = SOIL_RAW_DRY + demoWave(S_SOIL, day) / 100 * (SOIL_RAW_WET - SOIL_RAW_DRY);
    wRaw = (WATER_RAW_LOW + 3 * WATER_RAW_FULL) / 4;
  } else {
    float t = dht.readTemperature(), h = dht.readHumidity();
    if (isnan(t) || isnan(h)) dhtFails++;
    else { dhtFails = 0; lastDhtT = t; lastDhtH = h; }
    if (dhtFails > 5) lastDhtT = lastDhtH = NAN;
    T = lastDhtT; H = lastDhtH;
    if (baro == IS_BME) { P = bme.readPressure() / 100; float b = bme.readTemperature(); if (!isnan(b)) T = b; b = bme.readHumidity(); if (!isnan(b)) H = b; }
    if (baro == IS_BMP) { P = bmp.readPressure() / 100; float b = bmp.readTemperature(); if (!isnan(b)) T = b; }
    if (P < 300 || P > 1100) P = NAN;
    if (T < -20 || T > 80) T = NAN;
    if (!isnan(P)) P /= powf(1.0f - ALTITUDE_M / 44330.0f, 5.255f);
    sRaw = readAdc(PIN_SOIL);
    wRaw = readAdc(PIN_WATER);
  }
  Lock l;
  auto smooth = [](float& old, float v) { old = isnan(old) || isnan(v) ? v : old + 0.3f * (v - old); };
  smooth(st.temp, T); smooth(st.hum, H); smooth(st.press, P);
  smooth(st.soil, toPercent(sRaw, SOIL_RAW_DRY, SOIL_RAW_WET));
  smooth(st.water, toPercent(wRaw, WATER_RAW_LOW, WATER_RAW_FULL));
  st.soilRaw = sRaw; st.waterRaw = wRaw;
  st.lowWater = st.water < (st.lowWater ? WATER_MIN_PCT + 5 : WATER_MIN_PCT);
}

// ============================================================================
//  History (kept in flash so that a power cut does not erase it)
// ============================================================================
bool fsReady = false;
bool clockValid() { return time(nullptr) > 1700000000; }

void historyPush(const int16_t x[S_N]) {
  for (int k = 0; k < S_N; k++) hist.v[k][hist.head] = x[k];
  hist.head = (hist.head + 1) % TC_L;
  if (hist.count < TC_L) hist.count++;
}

void historySave() {
  if (!fsReady || DEMO_MODE || PRESENTATION_MODE) return;    // never store invented data
  File f = LittleFS.open("/hist.tmp", "w");
  if (!f) return;
  bool ok = f.write((uint8_t*)&hist, sizeof(hist)) == sizeof(hist);
  f.close();
  if (ok) LittleFS.rename("/hist.tmp", "/hist.bin");
}

void historyLoad() {
  fsReady = LittleFS.begin(true);
  if (DEMO_MODE) {
    for (int i = 0; i < TC_L; i++) {
      int16_t x[S_N];
      for (int k = 0; k < S_N; k++) x[k] = 100 * demoWave(k, (i - TC_L) / 256.0f + 8.55f);
      historyPush(x);
    }
    return;
  }
  if (PRESENTATION_MODE) return;                              // filled by sampleHistory()
  File f = fsReady ? LittleFS.open("/hist.bin", "r") : File();
  if (f && f.size() == sizeof(hist)) f.read((uint8_t*)&hist, sizeof(hist));
  if (f) f.close();
  if (hist.magic != 0x53475231 || hist.count < 0 || hist.count > TC_L || hist.head < 0 || hist.head >= TC_L) {
    hist.magic = 0x53475231;
    hist.count = hist.head = 0;
    hist.lastTime = 0;
  }
  Serial.printf("[history] %ld of %d samples restored\n", (long)hist.count, TC_L);
}

// Presentation mode: 8 days of INVENTED history that ends at the real sensor values,
// so that TinyCast can forecast without waiting a day. Real samples follow after it.
void sampleHistory() {
  float now = 0.55f;
  if (clockValid()) { time_t t = time(nullptr); struct tm d; localtime_r(&t, &d); now = (d.tm_hour + d.tm_min / 60.0f) / 24; }
  Lock l;
  const float real[S_N] = {st.temp, st.hum, st.soil};
  for (int i = 0; i < TC_L; i++) {
    int16_t x[S_N];
    for (int k = 0; k < S_N; k++) {
      float v = real[k] + demoWave(k, 8 + now + (i + 1 - TC_L) / 256.0f) - demoWave(k, 8 + now);
      x[k] = 100 * (k == S_TEMP ? v : constrain(v, 0.0f, 100.0f));
    }
    historyPush(x);
  }
  Serial.println("[history] presentation mode: 8 days of SAMPLE history loaded");
}

void historySample() {
  int16_t x[S_N];
  {
    Lock l;
    if (isnan(st.temp) || isnan(st.hum) || isnan(st.soil)) return;
    x[S_TEMP] = st.temp * 100; x[S_HUM] = st.hum * 100; x[S_SOIL] = st.soil * 100;
    // After a power cut: repeat the last value for the missing time, so that
    // the time of day still lines up with the older samples.
    if (samplesSinceBoot == 0 && hist.count > 0 && hist.lastTime > 0 && clockValid()) {
      int64_t gap = (time(nullptr) - hist.lastTime) * 1000 / SAMPLE_MS - 1;
      int16_t last[S_N];
      for (int k = 0; k < S_N; k++) last[k] = hist.v[k][(hist.head + TC_L - 1) % TC_L];
      for (int64_t i = 0; i < gap && i < TC_L; i++) historyPush(last);
    }
    historyPush(x);
    hist.lastTime = clockValid() ? time(nullptr) : 0;
    samplesSinceBoot++;
  }
  if (samplesSinceBoot % 8 == 0) historySave();      // every 45 minutes
}

// ============================================================================
//  AI part 1: TinyCast forecasts temperature, humidity and soil moisture
// ============================================================================
struct Series { int part, start, pad; };                      // read straight from the history
float seriesAt(int i, void* p) {                              // oldest -> newest
  const Series& s = *(const Series*)p;
  return hist.v[s.part][(s.start + (i < s.pad ? 0 : i - s.pad)) % TC_L] / 100.0f;
}
void aiYield() { vTaskDelay(1); }

void aiTask(void*) {
  uint32_t doneAt = 0;
  bool first = true;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(2000));
    if (!HAS_TINYCAST || hist.count < 256) continue;          // needs one day of data
    if (!first && samplesSinceBoot - doneAt < 3) continue;    // about every 17 minutes
    first = false;
    doneAt = samplesSinceBoot;
#if HAS_TINYCAST
    bool ok = true;
    static TcForecast fresh[S_N];
    uint32_t t0 = millis();
    for (int k = 0; k < S_N && ok; k++) {
      Series x;
      { Lock l; x = {k, (hist.head + TC_L - hist.count) % TC_L, TC_L - hist.count}; }
      ok = tinycastForecast(TINYCAST, seriesAt, &x, fresh[k], aiYield);
    }
    if (ok) {
      Lock l;
      memcpy(fc, fresh, sizeof(fc));
      fcSample = doneAt;
      fcValid = true;
    }
    Serial.printf("[TinyCast] %s in %.1f s, daily rhythm %s, free heap %u\n", ok ? "forecast ready" : "not enough RAM, using trend",
                  (millis() - t0) / 1000.0f, ok && fresh[S_TEMP].period > 0 ? "found" : "not found", (unsigned)ESP.getFreeHeap());
    if (ok) Serial.printf("[TinyCast] temperature +1 h: %.1f C (%.1f ... %.1f), soil +4 h: %.1f %%\n", fresh[S_TEMP].q50[10],
                          fresh[S_TEMP].q10[10], fresh[S_TEMP].q90[10], fresh[S_SOIL].q50[42]);
#endif
  }
}

// Predicted change until 1 h / 4 h from now, from TinyCast or from the recent trend.
void updateOutlook() {
  static float q[9][S_N];                                     // 5-minute values, newest first
  static int n = 0;
  Lock l;
  memmove(q[1], q[0], sizeof(q) - sizeof(q[0]));
  q[0][0] = st.temp; q[0][1] = st.hum; q[0][2] = st.soil;
  if (n < 9) n++;
  int age = samplesSinceBoot - fcSample;
  st.aiForecast = fcValid && age <= 5;
  if (st.aiForecast) {
    st.dT = fc[S_TEMP].q50[min(10 + age, TC_H - 1)] - st.temp;
    st.dRH = fc[S_HUM].q50[min(10 + age, TC_H - 1)] - st.hum;
    st.dS = fc[S_SOIL].q50[min(42 + age, TC_H - 1)] - st.soil;
  } else if (n == 9 && !PRESENTATION_MODE) {
    float d[S_N];
    for (int k = 0; k < S_N; k++) d[k] = ((q[0][k] + q[1][k] + q[2][k]) - (q[6][k] + q[7][k] + q[8][k])) / 3 / 30;
    st.dT = d[0] * 60; st.dRH = d[1] * 60; st.dS = d[2] * 240;
  }
  auto lim = [](float v, float a, float b) { return isnan(v) ? 0.0f : constrain(v, a, b); };
  st.dT = lim(st.dT, -5, 5); st.dRH = lim(st.dRH, -20, 20);
  st.dS = lim(st.dS, -10, 0);                                 // only drying matters for watering
}

// ============================================================================
//  AI part 2: the decision network, followed by the safety rules
// ============================================================================
uint32_t lastWatering = 0;
float soilBefore = NAN;
int pumpFails = 0;
float todaySeconds = 0;
uint32_t dayStart = 0;

bool tryWatering(float seconds, bool automatic) {
  if (millis() - dayStart > 86400000UL) { dayStart = millis(); todaySeconds = 0; }
  float soil;
  bool blocked;
  {
    Lock l;
    if (st.clearLock) { st.clearLock = st.pumpLocked = false; pumpFails = 0; soilBefore = NAN; }
    soil = st.soil;
    st.pumpToday = todaySeconds;
    blocked = st.lowWater || isnan(st.water) || isnan(soil) || (automatic && st.pumpLocked);
  }
  if (seconds < 1 || blocked || pumpOn) return false;
  uint32_t pause = automatic ? (PRESENTATION_MODE ? 60000UL : PUMP_SOAK_MIN * 60000UL) : 30000UL;
  if (lastWatering && millis() - lastWatering < pause) return false;
  if (automatic && !isnan(soilBefore)) {                      // did the last watering help?
    pumpFails = soil < soilBefore + 1.0f ? pumpFails + 1 : 0;
    if (pumpFails >= PUMP_MAX_FAILS) {
      Lock l;
      st.pumpLocked = true;
      Serial.println("[safety] pump locked: soil does not get wetter. Check probe, hose and pump.");
      return false;
    }
  }
  seconds = min(seconds, PUMP_MAX_S_PER_DAY - todaySeconds);
  if (seconds < 1) return false;
  pumpRun(seconds);
  lastWatering = millis();
  soilBefore = automatic ? soil : NAN;
  todaySeconds += seconds;
  Serial.printf("[pump] watering for %.1f s\n", seconds);
  Lock l;
  st.pumpToday = todaySeconds;
  return true;
}

void controlTask(void*) {
  uint32_t tRead = 0, tDecide = 0, tSample = millis(), fanStart = 0, fanMs = 0;
  bool firstDecision = true;
  float fanTarget = 0, applied = -1;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(100));
    uint32_t now = millis();
    if (now - tRead >= 2500) { tRead = now; readSensors(); }
    if (PRESENTATION_MODE && !DEMO_MODE && hist.count == 0 && now > 9000 && !isnan(st.temp) && !isnan(st.hum) && !isnan(st.soil))
      sampleHistory();
    if (now - tSample >= SAMPLE_MS) { tSample += SAMPLE_MS; historySample(); }

    bool automatic, waterNow;
    float manualFan;
    {
      Lock l;
      automatic = st.automatic; waterNow = st.waterNow; manualFan = st.manualFan;
      st.waterNow = false;
    }
    if (waterNow) tryWatering(5, false);                      // button in Blynk: 5 s, safety rules apply

    if ((firstDecision && now > 10000) || now - tDecide >= DECISION_MS) {
      firstDecision = false;
      tDecide = now;
      updateOutlook();
      State s;
      { Lock l; s = st; }
      float x[8] = {s.temp - s.tempTarget, s.hum, isnan(s.press) ? 1013 : s.press, s.soil - s.soilTarget, s.water, s.dT, s.dRH, s.dS};
      float y[3] = {0, 0, 0};
      bool climateOk = !isnan(s.temp) && !isnan(s.hum);
      if (!climateOk) { x[0] = 0; x[1] = 60; }                // watering can continue without the DHT11
      if (isnan(s.soil)) x[3] = 0;
      ctrlRun(x, y);
      if (!climateOk) { y[0] = 0.5f; y[1] = 0.5f; }           // no thermometer: moderate airflow
      bool cold = climateOk && s.temp < s.tempTarget - 3 && s.hum < 85;   // never cool a cold greenhouse
      if (y[0] * y[1] < 0.08f || cold) y[0] = y[1] = 0;
      fanTarget = y[0] > 0 ? max(100 * y[0], (float)FAN_MIN_PCT) : 0;
      fanMs = y[1] > 0 ? max(y[1], 0.1f) * DECISION_MS : 0;
      fanStart = now;
      float pump = y[2] * CTRL_PUMP_MAX_S;
      if (automatic) tryWatering(pump, true); else tryWatering(0, true);
      Serial.printf("[AI] fan %.0f %% for %lu s, pump request %.1f s | outlook (%s): temp %+.1f C, humidity %+.0f %%, soil %+.1f %%\n",
                    fanTarget, (unsigned long)(fanMs / 1000), pump, s.aiForecast ? "TinyCast" : "trend", s.dT, s.dRH, s.dS);
    }
    float want = automatic ? (now - fanStart < fanMs ? fanTarget : 0) : manualFan;
    if (want != applied) { fanSet(want); applied = want; }
  }
}

// ============================================================================
//  Blynk (only used from loop(), because the library is not thread-safe)
// ============================================================================
uint32_t liveUntil = 0;
bool resend = true;

BLYNK_CONNECTED() { Blynk.syncVirtual(VP_AUTO, VP_TEMP_TARGET, VP_SOIL_TARGET); resend = true; }
BLYNK_WRITE(VP_AUTO) { Lock l; bool a = param.asInt(); if (a && !st.automatic) st.clearLock = true; st.automatic = a; }
BLYNK_WRITE(VP_MANUAL_FAN) { Lock l; st.manualFan = constrain(param.asFloat(), 0.0f, 100.0f); }
BLYNK_WRITE(VP_WATER_NOW) {                                   // 1 = water for up to 5 s, 0 = stop at once
  bool on = param.asInt();
  { Lock l; st.waterNow = on; }
  if (!on && pumpOn) { esp_timer_stop(pumpTimer); pumpStop(nullptr); }
}
BLYNK_WRITE(VP_LIVE) { liveUntil = param.asInt() ? millis() + 600000UL : 0; resend = true; }
void saveTarget(const char* key, float& where, float v, float lo, float hi) {
  if (isnan(v) || v < lo || v > hi) return;
  { Lock l; where = v; }
  if (prefs.getFloat(key, NAN) != v) prefs.putFloat(key, v);
}
BLYNK_WRITE(VP_TEMP_TARGET) { saveTarget("temp", st.tempTarget, param.asFloat(), 5, 40); }
BLYNK_WRITE(VP_SOIL_TARGET) { saveTarget("soil", st.soilTarget, param.asFloat(), 10, 90); }

void sendIfChanged(int pin, float v, float& last, float step, int digits) {
  if (isnan(v) || (!resend && !isnan(last) && fabsf(v - last) < step)) return;
  Blynk.virtualWrite(pin, String(v, digits));
  last = v;
}

const char* statusText(const State& s) {
  if (DEMO_MODE) return "Demo mode";
  if (s.lowWater) return "Water tank low - pump off";
  if (s.pumpLocked) return "Pump locked - check probe and hose";
  if (isnan(s.temp)) return "No temperature - check DHT11";
  if (!s.automatic) return "Manual";
  if (PRESENTATION_MODE) return s.aiForecast ? "Auto - TinyCast (sample history)" : "Auto - TinyCast is starting";
  return s.aiForecast ? "Auto - TinyCast forecast" : "Auto - trend (collecting data)";
}

void blynkSend() {
  static float last[9] = {NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN};
  static const char* lastStatus = nullptr;
  static bool wasLow = false, wasLocked = false;
  State s;
  { Lock l; s = st; }
  sendIfChanged(VP_TEMP, s.temp, last[0], 0.2f, 1);
  sendIfChanged(VP_HUM, s.hum, last[1], 1, 0);
  sendIfChanged(VP_PRESS, s.press, last[2], 0.5f, 1);
  sendIfChanged(VP_SOIL, s.soil, last[3], 1, 0);
  sendIfChanged(VP_WATER, s.water, last[4], 2, 0);
  sendIfChanged(VP_FAN, s.fanPct, last[5], 5, 0);
  sendIfChanged(VP_PUMP_TODAY, s.pumpToday, last[6], 0.5f, 1);
  sendIfChanged(VP_TEMP_FC, s.temp + s.dT, last[7], 0.3f, 1);
  sendIfChanged(VP_SOIL_FC, s.soil + s.dS, last[8], 1, 0);
  const char* t = statusText(s);
  if (resend || t != lastStatus) { Blynk.virtualWrite(VP_STATUS, t); lastStatus = t; }
  if (s.lowWater && !wasLow) Blynk.logEvent("low_water", "The water tank is almost empty. The pump is off.");
  if (s.pumpLocked && !wasLocked) Blynk.logEvent("pump_fault", "Watering has no effect. Check soil probe, hose and pump.");
  wasLow = s.lowWater; wasLocked = s.pumpLocked;
  resend = false;
}

// ============================================================================
void setup() {
  motorsInit();                                               // motors off before anything else
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Smart Greenhouse ===");
  mtx = xSemaphoreCreateMutex();
  Serial.printf("[AI] decision network self-test: %s\n", ctrlSelfTest() ? "OK" : "FAILED");
  Serial.println(HAS_TINYCAST ? "[AI] TinyCast weights included" : "[AI] TinyCast weights missing: run tools/get_tinycast.py. Using trend for now.");
  prefs.begin("greenhouse");
  st.tempTarget = prefs.getFloat("temp", DEFAULT_TEMP_TARGET);
  st.soilTarget = prefs.getFloat("soil", DEFAULT_SOIL_TARGET);
  dht.begin();
  if (!DEMO_MODE) baroInit();
  historyLoad();

  if (strcmp(WIFI_SSID, "YOUR_WIFI_NAME") != 0) {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    configTime(3 * 3600, 0, "pool.ntp.org", "time.google.com");
    Blynk.config(BLYNK_AUTH_TOKEN);
  } else {
    Serial.println("[wifi] no network set in config.h - running offline");
  }
  xTaskCreatePinnedToCore(controlTask, "control", 6144, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(aiTask, "ai", 8192, nullptr, 1, nullptr, 0);
}

void loop() {
  static uint32_t tPrint = 0, tSend = 0;
  if (WiFi.status() == WL_CONNECTED) {
    Blynk.run();
    if (liveUntil && (int32_t)(millis() - liveUntil) > 0) { liveUntil = 0; Blynk.virtualWrite(VP_LIVE, 0); }
    uint32_t period = (liveUntil ? LIVE_PERIOD_S : BLYNK_PERIOD_S) * 1000UL;
    if (Blynk.connected() && millis() > 8000 && (resend || millis() - tSend >= period)) { tSend = millis(); blynkSend(); }
  }
  if (millis() - tPrint >= 10000) {
    tPrint = millis();
    State s;
    { Lock l; s = st; }
    Serial.printf("T %.1f C | RH %.0f %% | P %.1f hPa | soil %.0f %% (raw %d) | water %.0f %% (raw %d) | fan %.0f %% | history %ld/%d | %s\n", s.temp,
                  s.hum, s.press, s.soil, s.soilRaw, s.water, s.waterRaw, s.fanPct, (long)hist.count, TC_L, statusText(s));
  }
  delay(10);
}
