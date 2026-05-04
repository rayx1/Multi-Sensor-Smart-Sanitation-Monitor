/*
  Toilet Odor Sensor Node (ESP32) - v1.2 (Broadcast UDP)
  -------------------------------------------------------
  Sensors:
    - BME688 (I2C 0x76): T/RH/P/GasΩ
    - NH3 analog: calibrated voltage + baseline in NVS

  IAQ:
    - Fused IAQ 0..500 from NH3 index + Gas VOC proxy + RH penalty
    - Fail-safe if one sensor fails

  Flatline handling (2-stage):
    Stage A (minutes): "degraded" -> reduces trust in that sensor for IAQ fusion
    Stage B (hours/days): "maintenance alert" -> maint_required true

  Broadcast UDP JSON:
    - v1 compatible fields kept: odor.level (0..3), odor.score (0..500)
    - adds "maint" object

  ------------------------------------------------------------
  EDIT HERE block: WiFi, NODE_ID, pins, thresholds.
*/

#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>

#include <Adafruit_Sensor.h>
#include <Adafruit_BME680.h>
#include <ArduinoJson.h>
#include <esp_task_wdt.h>

// ======================= EDIT HERE =======================
#define WIFI_SSID     "ASSESSPOINT_NAME"
#define WIFI_PASS     "PASSWORD"

// Bathroom node id 1..7
static const uint8_t NODE_ID = 1;

// UDP port (must match alarm panel)
static const uint16_t UDP_PORT = 4210;

// UDP control port (listens for "CLEAN:<min>" / "NORMAL")
static const uint16_t CTRL_PORT = 4211;

// Send interval
#define UDP_SEND_EVERY_MS  1000

// Watchdog timeout (s) — reboot if loop hangs
#define WDT_TIMEOUT_S      30

// WiFi reconnect attempt cadence (ms)
#define WIFI_RECONNECT_MS  30000UL

// I2C pins
#define I2C_SDA       21
#define I2C_SCL       22
#define I2C_FREQ_HZ   100000
static const uint8_t BME_ADDR = 0x76;

// ---------------- Status LED (2-in-1 bi-color: WHITE + ORANGE) ----------------
// ---------------- WS2812B STATUS + ODOR BAR (8 LEDs) ----------------
// Replaces the 2-in-1 bi-color LED.
// LED[0] = Wi-Fi/Node status
// LED[1..7] = Odor level bar (based on fused IAQ 0..50)
// NOTE: During Wi-Fi connecting and during calibration, animations override the bar.
#ifndef WS2812_PIN
#define WS2812_PIN     16
#endif
#ifndef WS2812_COUNT
#define WS2812_COUNT   8
#endif
#ifndef WS2812_BRIGHTNESS
#define WS2812_BRIGHTNESS  40   // 0..255 (keep low for night use)
#endif

// Animation timing (ms)
#define LED_FAST_MS    120UL
#define LED_MED_MS     250UL
#define LED_SLOW_MS   1000UL


// NH3 analog
#define NH3_PIN       34

// ---------------- Manual baseline calibration ----------------
// Uses ESP32 BOOT button (GPIO0) by default: hold for CAL_HOLD_MS to start calibration.
// During calibration, the node samples a "known clean" environment and stores baselines to NVS.
// This prevents a power-cut during dirty conditions from "normalizing" odor as baseline.
#ifndef CAL_BUTTON_PIN
#define CAL_BUTTON_PIN 0        // ESP32 BOOT button (active-LOW)
#endif
#define CAL_BUTTON_ACTIVE_LOW 1
#define CAL_HOLD_MS           5000UL   // long-press to start calibration
#define CAL_SAMPLE_MS       120000UL   // sample window (2 min)
#define CAL_WARMUP_MIN_MS    60000UL   // require at least 1 min uptime before allowing calibration
#define BASELINE_LOCK_MS   1800000UL   // 30 min after boot: prevent dirty-air from becoming baseline
#define CLEAN_STABLE_MS     300000UL   // require 5 min clean stability to unlock baselines
#define CLEAN_NH3_UNLOCK_INDEX  25.0f  // "clean enough" NH3 index to unlock learning
#define NH3_ATTEN     ADC_11db
#define NH3_SAMPLES   30

// ✅ Your correction factor
#define NH3_CAL_FACTOR 0.566f

// --- Timings ---
#define LOOP_MS              500
#define PRINT_EVERY_N        2

// Warmup (suppress alarms)
#define WARMUP_MS                 (10UL * 60UL * 1000UL)

// IAQ thresholds (0..500) -> odor.level
#define IAQ_INFO_TH   35.0f
#define IAQ_WARN_TH   90.0f
#define IAQ_ALARM_TH  150.0f
#define IAQ_ALARM_DEBOUNCE_COUNT 3

// RH stuck-high alarm
#define ALARM_RH_STUCK_HIGH      96.0f
#define ALARM_RH_STUCK_MS        (20UL * 60UL * 1000UL)

// Cleaning suppression heuristic
#define CLEAN_RH_SPIKE_DELTA     8.0f
#define CLEAN_NH3_LOW_INDEX      40.0f

// -------- FLATLINE SETTINGS (IMPORTANT) --------
// Stage A: degrade influence in IAQ if flatlined for minutes
#define NH3_FLAT_DELTA_V        0.002f                 // 2 mV change threshold
#define NH3_FLAT_STAGEA_MS      (15UL * 60UL * 1000UL) // 15 minutes

#define GAS_FLAT_REL_DELTA      0.01f                  // 1% relative change threshold
#define GAS_FLAT_STAGEA_MS      (30UL * 60UL * 1000UL) // 30 minutes

// Stage B: maintenance alert only if persists for hours/days
#define NH3_FLAT_MAINT_MS       (12UL * 60UL * 60UL * 1000UL) // 12 hours
#define GAS_FLAT_MAINT_MS       (24UL * 60UL * 60UL * 1000UL) // 24 hours

// Optional: after maintenance alert, keep it sticky until reboot?
#define MAINT_STICKY            0   // 0=no (auto clears), 1=yes (sticky)
// =========================================================

// ---------------- NH3 baseline + index ----------------
#define NH3_BASELINE_INIT_V      0.50f
#define NH3_BASELINE_ALPHA_WARMUP 0.02f
#define NH3_BASELINE_ALPHA_IDLE  0.002f
#define NH3_BASELINE_ALPHA_DIRTY 0.0002f

#define NH3_DELTA_FULLSCALE_V    (0.60f * NH3_CAL_FACTOR)
#define NH3_INDEX_MAX            500.0f

// ---------------- Globals ----------------
WiFiUDP udp;
WiFiUDP ctrlUdp;
Preferences prefs;
static const IPAddress UDP_BCAST(255, 255, 255, 255);

Adafruit_BME680 bme;

// ---- Forward declarations (so loop() can call helpers defined later) ----
static void updateBaselineLock(bool nh3_ok_local, float nh3_index_local, bool bme_ok_local, float gas_now_ohm);
static void calibrationUpdate(bool nh3_ok_local, float nh3_v_cal, bool bme_ok_local, float gas_now_ohm);
static bool calButtonPressed();
static void baselinesSetAndPersist(float nh3_base_V, float gas_base_ohm, bool setNh3, bool setGas);
static void calibrationResetAccumulators();
static void wifiMaintain();
static void ctrlCheck();
static void seedGasBaseline(float gas_now);
static void computeNH3IndexOnly(float v_now_cal);
static void learnNH3Baseline(float v_now_cal);

unsigned long lastLoopMs = 0;
unsigned long lastSendMs = 0;

float tC = NAN, rh = NAN, rh_prev = NAN;
float p_hpa = NAN;
float gas_ohms = NAN;

// Pressure delta (Pa per ~5 s window) — useful as an occupancy/flush hint
float p_dpa_5s = 0.0f;
static float p_hpa_prev_window = NAN;
static uint32_t p_window_start_ms = 0;

// Cached raw ADC count for NH3 (consistent with averaged voltage)
static int nh3_raw_count = -1;

// Manual cleaning override (set via UDP CLEAN:<min>)
static uint32_t manualCleanUntilMs = 0;

// Set true once user explicitly calibrates — bypasses the boot-window baseline lock
bool userCalibrated = false;

// Gas baseline seeding (median of first valid readings after warmup begin)
static float gasSeedSamples[64];
static int   gasSeedCount = 0;
static bool  gasSeeded = false;
static uint32_t gasSeedStartMs = 0;

float nh3_mV = NAN;
float nh3_V_raw = NAN;
float nh3_V = NAN;
float nh3_baseline_V = NH3_BASELINE_INIT_V;
float nh3_index = NAN;

float nh3_slope_vpm = 0.0f;
float nh3_prev_V = NAN;
uint32_t nh3_prev_ms = 0;

bool nh3_ok = false;
bool bme_ok = false;

bool suppress_cleaning = false;

float gas_baseline_ohms = NAN;

float iaq_0_500 = NAN;
uint8_t iaq_level = 0;

bool alarm_rh = false;
bool alarm_iaq = false;
uint32_t rhHighSince = 0;
uint8_t hit_iaq = 0;

// Baseline lock after reboot / power cut
bool baselinesLocked = false;
uint32_t cleanStableStartMs = 0;

// Flatline detection state
float nh3_flat_ref = NAN;
uint32_t nh3_flat_since_ms = 0;
bool nh3_flat_stageA = false;
bool nh3_flat_maint = false;

float gas_flat_ref = NAN;
uint32_t gas_flat_since_ms = 0;
bool gas_flat_stageA = false;
bool gas_flat_maint = false;

bool maint_required = false;
uint32_t maint_since_ms = 0;  // when maintenance became true

uint32_t bootCount = 0;

// ---------------- Manual calibration state (BOOT long-press) ----------------
enum CalState : uint8_t { CAL_IDLE = 0, CAL_SAMPLING = 1, CAL_DONE_OK = 2, CAL_DONE_FAIL = 3 };
CalState calState = CAL_IDLE;
uint32_t calPressStartMs = 0;
uint32_t calStartMs = 0;

double calSumNh3 = 0.0;
double calSumGas = 0.0;
uint32_t calCountNh3 = 0;
uint32_t calCountGas = 0;
bool calHadNh3 = false;
bool calHadGas = false;


// ---------------- WS2812 animation engine ----------------
// Priority: CAL_* patterns override WiFi patterns.
enum LedMode : uint8_t {
  LEDM_WIFI_CONNECTING = 0,     // override all LEDs: chase
  LEDM_WIFI_CONNECTED  = 1,     // show status + odor bar
  LEDM_WIFI_DISCONNECTED = 2,   // status blink, bar still shown (dim)
  LEDM_CAL_SAMPLING    = 10,    // override all LEDs: fast alternate
  LEDM_CAL_OK_PULSE    = 11,    // override all LEDs: 3 quick white pulses
  LEDM_CAL_FAIL_PULSE  = 12,    // override all LEDs: 3 quick orange pulses
};

static LedMode ledMode = LEDM_WIFI_CONNECTING;
static uint32_t ledNextStepMs = 0;
static uint8_t ledStep = 0;
static uint8_t ledPulseRemaining = 0; // each pulse = ON then OFF
static uint32_t ledPulseEndMs = 0;

extern float iaq_0_500;

// WS2812 object
Adafruit_NeoPixel strip(WS2812_COUNT, WS2812_PIN, NEO_GRB + NEO_KHZ800);

static uint32_t C(uint8_t r, uint8_t g, uint8_t b) { return strip.Color(r, g, b); }

// Odor bar: use green→yellow→red (intuitive). You can change colors later if needed.
static uint32_t barColor(uint8_t idx, uint8_t litCount) {
  if (idx >= litCount) return C(0,0,0);
  // idx 0..6 (LED1..LED7). Map to gradient.
  // Low -> green, mid -> yellow, high -> red.
  float t = (litCount <= 1) ? 0.0f : (float)idx / 6.0f;
  uint8_t r = (uint8_t)(255.0f * t);
  uint8_t g = (uint8_t)(255.0f * (1.0f - t));
  return C(r, g, 0);
}

static void stripShow() { strip.show(); }

static void stripAll(uint32_t col) {
  for (uint16_t i = 0; i < WS2812_COUNT; i++) strip.setPixelColor(i, col);
  stripShow();
}

static void ledInit() {
  strip.begin();
  strip.setBrightness(WS2812_BRIGHTNESS);
  stripAll(C(0,0,0));
  ledNextStepMs = 0;
  ledStep = 0;
  ledPulseRemaining = 0;
  ledPulseEndMs = 0;
}

static void ledSetMode(LedMode m) {
  ledMode = m;
  ledNextStepMs = 0;
  ledStep = 0;
  ledPulseEndMs = 0;
  // For pulse modes, schedule 3 flashes (ON/OFF = 6 steps)
  if (m == LEDM_CAL_OK_PULSE || m == LEDM_CAL_FAIL_PULSE) {
    ledPulseRemaining = 6;
  } else {
    ledPulseRemaining = 0;
  }
}


static void ledStartPulse(LedMode m, uint8_t pulses) {
  // pulses: number of visible flashes; internal uses ON+OFF steps
  ledSetMode(m);
  ledPulseRemaining = (uint8_t)(pulses * 2);
  ledPulseEndMs = 0;
}

static uint8_t odorSegmentsFromIAQ(float iaq) {
  // Map 0..IAQ_ALARM_TH to 0..7 segments. Above alarm = full bar.
  // Previous version divided by 50 against an iaq value of 0..500 — saturated almost immediately.
  if (!(iaq >= 0.0f)) return 0; // NaN guard
  float scale = IAQ_ALARM_TH;
  if (!(scale > 0.0f)) scale = 150.0f;
  int seg = (int)lroundf((iaq / scale) * 7.0f);
  if (seg < 0) seg = 0;
  if (seg > 7) seg = 7;
  return (uint8_t)seg;
}

static void renderNormal(wl_status_t st) {
  // LED0: status
  // LED1..7: odor bar
  const uint8_t seg = odorSegmentsFromIAQ(iaq_0_500);

  // status color
  uint32_t statusCol;
  if (st == WL_CONNECTED) {
    statusCol = C(180,180,180);         // white-ish
  } else {
    // disconnected: orange-ish
    statusCol = C(255, 80, 0);
  }

  // If disconnected, blink status slowly
  bool statusOn = true;
  if (st != WL_CONNECTED) {
    statusOn = ((millis() / 700UL) % 2UL) == 0UL;
  }

  strip.setPixelColor(0, statusOn ? statusCol : C(0,0,0));

  for (uint8_t i = 1; i < WS2812_COUNT; i++) {
    uint8_t barIdx = i - 1; // 0..6
    uint32_t col = barColor(barIdx, seg);
    if (st != WL_CONNECTED) {
      // dim the bar when offline to emphasize connectivity problem
      uint8_t r = (uint8_t)( (uint32_t)((col >> 16) & 0xFF) * 40 / 100 );
      uint8_t g = (uint8_t)( (uint32_t)((col >>  8) & 0xFF) * 40 / 100 );
      uint8_t b = (uint8_t)( (uint32_t)((col      ) & 0xFF) * 40 / 100 );
      col = C(r,g,b);
    }
    strip.setPixelColor(i, col);
  }
  stripShow();
}

static void ledService() {
  const uint32_t n = millis();

  // Pulse modes: 3 quick flashes then return to WiFi state
  if (ledMode == LEDM_CAL_OK_PULSE || ledMode == LEDM_CAL_FAIL_PULSE) {
    const uint32_t stepMs = 180UL;
    if (ledPulseEndMs == 0 || n >= ledPulseEndMs) {
      if (ledPulseRemaining == 0) {
        // Return to current WiFi status
        wl_status_t st = WiFi.status();
        ledSetMode(st == WL_CONNECTED ? LEDM_WIFI_CONNECTED : LEDM_WIFI_DISCONNECTED);
        return;
      }
      bool on = (ledPulseRemaining % 2) == 0;
      if (on) {
        stripAll(ledMode == LEDM_CAL_OK_PULSE ? C(200,200,200) : C(255,80,0));
      } else {
        stripAll(C(0,0,0));
      }
      ledPulseRemaining--;
      ledPulseEndMs = n + stepMs;
    }
    return;
  }

  // Calibration sampling: fast white/orange alternating across all LEDs
  if (ledMode == LEDM_CAL_SAMPLING) {
    if (ledNextStepMs == 0 || n >= ledNextStepMs) {
      ledStep++;
      bool flip = (ledStep % 2) == 0;
      stripAll(flip ? C(180,180,180) : C(255,80,0));
      ledNextStepMs = n + LED_FAST_MS;
    }
    return;
  }

  // Wi-Fi connecting: chase animation across all LEDs
  if (ledMode == LEDM_WIFI_CONNECTING) {
    if (ledNextStepMs == 0 || n >= ledNextStepMs) {
      // clear
      for (uint16_t i=0;i<WS2812_COUNT;i++) strip.setPixelColor(i, C(0,0,0));
      uint8_t head = ledStep % WS2812_COUNT;
      // two-pixel head (white then orange)
      strip.setPixelColor(head, C(200,200,200));
      strip.setPixelColor((head + WS2812_COUNT - 1) % WS2812_COUNT, C(255,80,0));
      stripShow();
      ledStep++;
      ledNextStepMs = n + LED_MED_MS;
    }
    return;
  }

  // Normal render (connected or disconnected)
  renderNormal(WiFi.status());
}


// ---------------- Utils ----------------
static inline bool inWarmup() { return millis() < WARMUP_MS; }

static inline uint32_t nowMs() { return millis(); }

static float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
static float clamp01(float x) { return (x < 0) ? 0 : (x > 1) ? 1 : x; }

// ---------------- WiFi ----------------
static void wifiConnect() {
  ledSetMode(LEDM_WIFI_CONNECTING);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("[WiFi] Connecting");
  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 40) {
    delay(250);
    ledService();
    Serial.print(".");
    tries++;
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WiFi] Connected: ");
    Serial.println(WiFi.localIP());
    WiFi.setSleep(false);
    ledSetMode(LEDM_WIFI_CONNECTED);
  } else {
    Serial.println("[WiFi] Not connected (will still run sensors).");
    ledSetMode(LEDM_WIFI_DISCONNECTED);
  }
}

// Periodically attempt reconnect if WiFi has dropped.
static void wifiMaintain() {
  static uint32_t lastTry = 0;
  static bool wasConnected = false;
  wl_status_t st = WiFi.status();
  if (st == WL_CONNECTED) {
    if (!wasConnected) {
      Serial.print("[WiFi] Reconnected: ");
      Serial.println(WiFi.localIP());
      wasConnected = true;
    }
    return;
  }
  wasConnected = false;
  uint32_t now = millis();
  if (now - lastTry < WIFI_RECONNECT_MS) return;
  lastTry = now;
  Serial.println("[WiFi] Link down, attempting reconnect...");
  WiFi.disconnect(false, false);
  WiFi.reconnect();
}

// Listen for "CLEAN:<min>" / "NORMAL" UDP commands on CTRL_PORT.
static void ctrlCheck() {
  int sz = ctrlUdp.parsePacket();
  if (sz <= 0) return;
  char buf[64];
  int n = ctrlUdp.read((uint8_t*)buf, (size_t)sizeof(buf) - 1);
  if (n <= 0) return;
  buf[n] = 0;
  String s(buf);
  s.trim();
  if (s.startsWith("CLEAN:")) {
    int mins = s.substring(6).toInt();
    if (mins <= 0) mins = 15;
    if (mins > 240) mins = 240; // cap
    manualCleanUntilMs = millis() + (uint32_t)mins * 60000UL;
    Serial.printf("[CTRL] Manual CLEAN for %d min\n", mins);
  } else if (s == "NORMAL") {
    manualCleanUntilMs = 0;
    Serial.println("[CTRL] NORMAL — manual clean cleared");
  } else {
    Serial.printf("[CTRL] Unknown cmd: %s\n", s.c_str());
  }
}

// Build gas baseline from the median of the first ~60 s of valid readings.
// Skipped if NVS already had a stored baseline.
static void seedGasBaseline(float gas_now) {
  if (gasSeeded) return;
  if (!(gas_now > 0)) return;
  uint32_t now = millis();
  if (gasSeedStartMs == 0) gasSeedStartMs = now;

  int cap = (int)(sizeof(gasSeedSamples) / sizeof(gasSeedSamples[0]));
  if (gasSeedCount < cap) {
    gasSeedSamples[gasSeedCount++] = gas_now;
  }

  if ((now - gasSeedStartMs) >= 60000UL && gasSeedCount >= 30) {
    // sort
    for (int i = 1; i < gasSeedCount; i++) {
      float v = gasSeedSamples[i];
      int j = i - 1;
      while (j >= 0 && gasSeedSamples[j] > v) { gasSeedSamples[j+1] = gasSeedSamples[j]; j--; }
      gasSeedSamples[j+1] = v;
    }
    float median = gasSeedSamples[gasSeedCount / 2];
    if (isnan(gas_baseline_ohms)) {
      gas_baseline_ohms = median;
      Serial.printf("[GAS] Seeded baseline from median: %.0f Ω (n=%d)\n",
                    gas_baseline_ohms, gasSeedCount);
    }
    gasSeeded = true;
  }
}

// ---------------- BME688 ----------------
static bool bmeInit() {
  if (!bme.begin(BME_ADDR)) {
    Serial.println("[BME] Not found at 0x76");
    return false;
  }
  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150); // enable gas
  Serial.println("[BME] OK (0x76)");
  return true;
}

static bool bmeRead(float &outT, float &outRH, float &outP_hpa, float &outGasOhm) {
  if (!bme.performReading()) return false;

  outT = bme.temperature;
  outRH = clampf(bme.humidity, 0.0f, 100.0f);
  outP_hpa = bme.pressure / 100.0f;
  outGasOhm = (float)bme.gas_resistance;

  if (!(outT > -40 && outT < 85)) return false;
  if (!(outRH >= 0 && outRH <= 100)) return false;
  if (!(outP_hpa > 300 && outP_hpa < 1200)) return false;
  if (!(outGasOhm > 0)) return false;

  return true;
}

// ---------------- NH3 ----------------
// Trimmed-mean read: drops top/bottom 3 samples to reject ESP32 ADC outliers.
// Also caches a derived raw-count for the JSON "raw" field so it stays
// consistent with the averaged voltage (no second analogRead in udpSendJSON).
static float readNH3_mV() {
  uint16_t samples[NH3_SAMPLES];
  for (int i = 0; i < NH3_SAMPLES; i++) {
    samples[i] = (uint16_t)analogReadMilliVolts(NH3_PIN);
    delay(2);
  }
  // insertion sort (small array)
  for (int i = 1; i < NH3_SAMPLES; i++) {
    uint16_t v = samples[i];
    int j = i - 1;
    while (j >= 0 && samples[j] > v) { samples[j+1] = samples[j]; j--; }
    samples[j+1] = v;
  }
  const int trim = 3;
  int kept = NH3_SAMPLES - 2 * trim;
  if (kept < 1) kept = 1;
  uint32_t sum = 0;
  for (int i = trim; i < NH3_SAMPLES - trim; i++) sum += samples[i];
  float avg_mV = (float)sum / (float)kept;
  // Derive raw count from median sample (11dB attenuation FS ~3100 mV ≈ 4095 counts)
  uint16_t median_mV = samples[NH3_SAMPLES / 2];
  uint32_t raw = (uint32_t)median_mV * 4095UL / 3100UL;
  if (raw > 4095UL) raw = 4095UL;
  nh3_raw_count = (int)raw;
  return avg_mV;
}

static void updateSlope(float v_now_cal) {
  unsigned long now = millis();
  if (isnan(nh3_prev_V) || nh3_prev_ms == 0 || now <= nh3_prev_ms) {
    nh3_slope_vpm = 0.0f;
    nh3_prev_V = v_now_cal;
    nh3_prev_ms = now;
    return;
  }
  float dv = v_now_cal - nh3_prev_V;
  float dt_s = (now - nh3_prev_ms) / 1000.0f;
  if (dt_s <= 0.0f) dt_s = 0.001f;
  nh3_slope_vpm = (dv / dt_s) * 60.0f;
  nh3_prev_V = v_now_cal;
  nh3_prev_ms = now;
}

// Compute index against the *current* baseline (no learning).
// Run BEFORE updateBaselineLock so the lock decision uses fresh nh3_index.
static void computeNH3IndexOnly(float v_now_cal) {
  float delta = v_now_cal - nh3_baseline_V;
  float norm = delta / NH3_DELTA_FULLSCALE_V;
  norm = clampf(norm, 0.0f, 1.0f);
  nh3_index = norm * NH3_INDEX_MAX;
}

// Adapt baseline. Respects the (now up-to-date) baselinesLocked flag.
static void learnNH3Baseline(float v_now_cal) {
  float delta = v_now_cal - nh3_baseline_V;

  float alpha;
  if (inWarmup()) alpha = NH3_BASELINE_ALPHA_WARMUP;
  else alpha = (delta > 0.05f) ? NH3_BASELINE_ALPHA_DIRTY : NH3_BASELINE_ALPHA_IDLE;

  // Prevent "dirty air becomes normal" after power cut:
  // When baselines are locked, do not allow baseline to move upward (towards dirtier air).
  if (baselinesLocked && (v_now_cal > nh3_baseline_V)) {
    alpha = 0.0f;
  }

  nh3_baseline_V = (1.0f - alpha) * nh3_baseline_V + alpha * v_now_cal;
}

// ---------------- Cleaning suppression ----------------
static void updateCleaningSuppression() {
  float rh_delta = (!isnan(rh_prev) && !isnan(rh)) ? (rh - rh_prev) : 0.0f;
  bool rh_spike = (rh_delta >= CLEAN_RH_SPIKE_DELTA);
  bool nh3_low = (!isnan(nh3_index) && nh3_index <= CLEAN_NH3_LOW_INDEX);
  bool autoClean = rh_spike && nh3_low;
  bool manualClean = (manualCleanUntilMs != 0 && millis() < manualCleanUntilMs);
  if (manualCleanUntilMs != 0 && millis() >= manualCleanUntilMs) {
    manualCleanUntilMs = 0;
    Serial.println("[CTRL] Manual clean window expired");
  }
  suppress_cleaning = autoClean || manualClean;
}

// ---------------- Gas baseline + score ----------------
static void updateGasBaseline(float gas_now, bool allowLearn) {
  if (!allowLearn) return;
  if (!(gas_now > 0)) return;

  if (isnan(gas_baseline_ohms)) {
    gas_baseline_ohms = gas_now;
    return;
  }

  // When baselines are locked, do not allow gas baseline to move downward (towards dirtier air).
  // (BME688 gas resistance typically drops when air quality is worse.)
  if (baselinesLocked && (gas_now < gas_baseline_ohms)) {
    return;
  }

  float alpha = inWarmup() ? 0.02f : 0.002f;
  gas_baseline_ohms = (1.0f - alpha) * gas_baseline_ohms + alpha * gas_now;
}

static float gasScore0_500(float gas_now) {
  if (isnan(gas_baseline_ohms) || !(gas_baseline_ohms > 0) || !(gas_now > 0)) return NAN;

  float ratio = gas_baseline_ohms / gas_now;   // >1 worse
  float x = (ratio - 1.0f) / 3.0f;             // 1..4 -> 0..1
  x = clamp01(x);
  x = x * x;
  return x * 500.0f;
}

static float rhPenalty(float rhv) {
  if (isnan(rhv)) return 0.0f;
  float x = (rhv - 75.0f) / 20.0f;
  x = clamp01(x);
  return x * 60.0f;
}

// ---------------- Flatline detectors (2-stage) ----------------
static void updateNH3Flatline(float v_now_cal, bool v_valid) {
  uint32_t n = millis();
  if (!v_valid || isnan(v_now_cal)) {
    // if invalid reading, don't call it flatline; treat as unhealthy elsewhere
    nh3_flat_ref = NAN;
    nh3_flat_since_ms = 0;
    nh3_flat_stageA = false;
    if (!MAINT_STICKY) nh3_flat_maint = false;
    return;
  }

  if (isnan(nh3_flat_ref)) {
    nh3_flat_ref = v_now_cal;
    nh3_flat_since_ms = n;
    nh3_flat_stageA = false;
    if (!MAINT_STICKY) nh3_flat_maint = false;
    return;
  }

  float dv = fabsf(v_now_cal - nh3_flat_ref);

  if (dv < NH3_FLAT_DELTA_V) {
    // still flat
    uint32_t dt = n - nh3_flat_since_ms;

    nh3_flat_stageA = (dt >= NH3_FLAT_STAGEA_MS);

    if (!nh3_flat_maint && dt >= NH3_FLAT_MAINT_MS) {
      nh3_flat_maint = true;
    }
  } else {
    // moved -> healthy, reset
    nh3_flat_ref = v_now_cal;
    nh3_flat_since_ms = n;
    nh3_flat_stageA = false;
    if (!MAINT_STICKY) nh3_flat_maint = false;
  }
}

static void updateGasFlatline(float gas_now, bool g_valid) {
  uint32_t n = millis();
  if (!g_valid || !(gas_now > 0) || isnan(gas_now)) {
    gas_flat_ref = NAN;
    gas_flat_since_ms = 0;
    gas_flat_stageA = false;
    if (!MAINT_STICKY) gas_flat_maint = false;
    return;
  }

  if (isnan(gas_flat_ref)) {
    gas_flat_ref = gas_now;
    gas_flat_since_ms = n;
    gas_flat_stageA = false;
    if (!MAINT_STICKY) gas_flat_maint = false;
    return;
  }

  float rel = fabsf(gas_now - gas_flat_ref) / gas_flat_ref;

  if (rel < GAS_FLAT_REL_DELTA) {
    uint32_t dt = n - gas_flat_since_ms;

    gas_flat_stageA = (dt >= GAS_FLAT_STAGEA_MS);

    if (!gas_flat_maint && dt >= GAS_FLAT_MAINT_MS) {
      gas_flat_maint = true;
    }
  } else {
    gas_flat_ref = gas_now;
    gas_flat_since_ms = n;
    gas_flat_stageA = false;
    if (!MAINT_STICKY) gas_flat_maint = false;
  }
}

// Maintenance alert aggregator
static void updateMaintenanceFlag() {
  bool req = nh3_flat_maint || gas_flat_maint;
  if (req && !maint_required) {
    maint_required = true;
    maint_since_ms = millis();
  } else if (!req && maint_required && !MAINT_STICKY) {
    maint_required = false;
    maint_since_ms = 0;
  }
}

// ---------------- Fused IAQ compute (fail-safe + degrade weights) ----------------
static void computeIAQ() {
  bool nh3_valid = nh3_ok && !isnan(nh3_index);
  bool gas_valid = bme_ok && !isnan(gas_ohms) && gas_ohms > 0 && !isnan(gas_baseline_ohms);

  float gas_score = gas_valid ? gasScore0_500(gas_ohms) : NAN;
  float pen = rhPenalty(rh);

  // Base weights
  float w_nh3 = 0.70f;
  float w_gas = 0.30f;

  // Stage A flatline: reduce trust in that sensor (do NOT trigger maintenance yet)
  if (nh3_flat_stageA) { w_nh3 *= 0.25f; w_gas = 1.0f - w_nh3; }
  if (gas_flat_stageA) { w_gas *= 0.25f; w_nh3 = 1.0f - w_gas; }

  // If one side is missing, go single-source
  if (nh3_valid && !isnan(gas_score)) {
    iaq_0_500 = w_nh3 * nh3_index + w_gas * gas_score + pen;
  } else if (nh3_valid) {
    iaq_0_500 = nh3_index + pen * 0.5f;
  } else if (!isnan(gas_score)) {
    iaq_0_500 = gas_score + pen;
  } else {
    iaq_0_500 = 0.0f;
  }

  if (suppress_cleaning) iaq_0_500 *= 0.30f;

  iaq_0_500 = clampf(iaq_0_500, 0.0f, 500.0f);

  if (iaq_0_500 >= IAQ_ALARM_TH) iaq_level = 3;
  else if (iaq_0_500 >= IAQ_WARN_TH) iaq_level = 2;
  else if (iaq_0_500 >= IAQ_INFO_TH) iaq_level = 1;
  else iaq_level = 0;
}

static const char* levelToStateStr(uint8_t level) {
  switch (level) {
    case 0: return "OK";
    case 1: return "INFO";
    case 2: return "WARN";
    case 3: return "ALARM";
    default: return "OK";
  }
}

// ---------------- Alarms ----------------
static void updateAlarms() {
  // RH stuck-high
  if (!isnan(rh) && rh >= ALARM_RH_STUCK_HIGH) {
    if (rhHighSince == 0) rhHighSince = millis();
    alarm_rh = (millis() - rhHighSince >= ALARM_RH_STUCK_MS);
  } else {
    rhHighSince = 0;
    alarm_rh = false;
  }

  // IAQ alarm debounce (not during warmup)
  if (!inWarmup() && iaq_0_500 >= IAQ_ALARM_TH) hit_iaq++;
  else hit_iaq = 0;

  alarm_iaq = (!inWarmup()) && (hit_iaq >= IAQ_ALARM_DEBOUNCE_COUNT);

  if (alarm_rh) {
    iaq_level = 3;
    iaq_0_500 = clampf(iaq_0_500 + 120.0f, 0.0f, 500.0f);
  }
}

// ---------------- UDP JSON ----------------
// Built with ArduinoJson to avoid String heap fragmentation over long uptimes.
static void udpSendJSON() {
  if (WiFi.status() != WL_CONNECTED) return;

  bool warm = inWarmup();
  bool cleaning = suppress_cleaning;
  bool manualClean = (manualCleanUntilMs != 0 && millis() < manualCleanUntilMs);
  bool suppressed = warm || cleaning;
  uint8_t level = iaq_level;

  StaticJsonDocument<896> doc;
  doc["node_id"]  = NODE_ID;
  doc["type"]     = "bathroom";
  doc["uptime_s"] = (uint32_t)(millis() / 1000);

  JsonObject env = doc.createNestedObject("env");
  env["t_c"] = isnan(tC) ? 0.0f : tC;
  env["rh"]  = isnan(rh) ? 0.0f : rh;

  JsonObject nh3o = doc.createNestedObject("nh3");
  nh3o["raw"]      = nh3_raw_count;       // derived from averaged voltage (consistent)
  nh3o["mV"]       = isnan(nh3_mV) ? 0.0f : nh3_mV;
  nh3o["ppm"]      = -1;
  nh3o["baseline"] = nh3_baseline_V;
  nh3o["index"]    = isnan(nh3_index) ? -1 : (int)nh3_index;

  JsonObject bmeo = doc.createNestedObject("bme");
  bmeo["p_hpa"]    = isnan(p_hpa) ? 0.0f : p_hpa;
  bmeo["p_dpa_5s"] = (int)lroundf(p_dpa_5s); // pressure delta over ~5s window (Pa)
  bmeo["gas_ohms"] = (uint32_t)(isnan(gas_ohms) ? 0 : gas_ohms);
  bmeo["gas_base"] = isnan(gas_baseline_ohms) ? 0 : (uint32_t)gas_baseline_ohms;

  JsonObject iaqo = doc.createNestedObject("iaq");
  iaqo["index"] = (int)iaq_0_500;
  iaqo["level"] = (int)iaq_level;

  // v1 compatibility for alarm panel
  JsonObject odoro = doc.createNestedObject("odor");
  odoro["level"] = level;
  odoro["state"] = levelToStateStr(level);
  odoro["score"] = (int)iaq_0_500;

  JsonObject flags = doc.createNestedObject("flags");
  flags["warmup"]       = warm;
  flags["cleaning"]     = cleaning;
  flags["manual_clean"] = manualClean;
  flags["suppressed"]   = suppressed;
  flags["base_locked"]  = baselinesLocked;
  flags["user_cal"]     = userCalibrated;

  JsonObject maint = doc.createNestedObject("maint");
  maint["required"]  = maint_required;
  maint["since_ms"]  = maint_since_ms;
  maint["nh3_flatA"] = nh3_flat_stageA;
  maint["gas_flatA"] = gas_flat_stageA;
  maint["nh3_flat"]  = nh3_flat_maint;
  maint["gas_flat"]  = gas_flat_maint;

  JsonObject health = doc.createNestedObject("health");
  health["sensor_ok"]  = (bme_ok || nh3_ok);
  health["bme_ok"]     = bme_ok;
  health["nh3_ok"]     = nh3_ok;
  health["calibrated"] = true;

  doc["ts_ms"] = (uint32_t)millis();

  char buf[1024];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  if (n == 0 || n >= sizeof(buf)) {
    Serial.println("[UDP] JSON serialize overflow");
    return;
  }
  udp.beginPacket(UDP_BCAST, UDP_PORT);
  udp.write((const uint8_t*)buf, n);
  udp.endPacket();
}

// ---------------- NVS ----------------
static void loadState() {
  prefs.begin("odor2", false);

  bootCount = prefs.getUInt("boot", 0) + 1;
  prefs.putUInt("boot", bootCount);

  nh3_baseline_V = prefs.getFloat("nh3_baseV", NH3_BASELINE_INIT_V);
  nh3_baseline_V = clampf(nh3_baseline_V, 0.05f, 2.50f);

  gas_baseline_ohms = prefs.getFloat("gas_baseO", NAN);
  if (!isnan(gas_baseline_ohms)) {
    gas_baseline_ohms = clampf(gas_baseline_ohms, 1000.0f, 5000000.0f);
    gasSeeded = true; // already have a baseline; skip first-60s seeding
  }

  Serial.printf("[NVS] node_id=%u boot=%u nh3_baseV=%.3f | gas_baseO=%s\n",
                NODE_ID, bootCount, nh3_baseline_V,
                isnan(gas_baseline_ohms) ? "NA" : String((uint32_t)gas_baseline_ohms).c_str());
}

// Only write to NVS when values actually move enough to matter — drastically
// reduces flash wear (NH3 baseline barely changes once stable).
static void saveStatePeriodic() {
  static uint32_t lastSave = 0;
  static float    last_nh3_baseV = NAN;
  static float    last_gas_baseO = NAN;
  if (millis() - lastSave < 30000UL) return;
  lastSave = millis();

  if (isnan(last_nh3_baseV) ||
      fabsf(nh3_baseline_V - last_nh3_baseV) > 0.005f) {  // 5 mV
    prefs.putFloat("nh3_baseV", nh3_baseline_V);
    last_nh3_baseV = nh3_baseline_V;
  }
  if (!isnan(gas_baseline_ohms)) {
    float ref = (isnan(last_gas_baseO) || last_gas_baseO < 1.0f) ? 1.0f : last_gas_baseO;
    if (isnan(last_gas_baseO) ||
        fabsf(gas_baseline_ohms - last_gas_baseO) / ref > 0.02f) {  // 2 %
      prefs.putFloat("gas_baseO", gas_baseline_ohms);
      last_gas_baseO = gas_baseline_ohms;
    }
  }
}

// ---------------- Setup/Loop ----------------
void setup() {
  Serial.begin(115200);
  pinMode(CAL_BUTTON_PIN, INPUT_PULLUP);
  delay(300);

  ledInit();
  ledSetMode(LEDM_WIFI_DISCONNECTED);

  Serial.println("\n====================================");
  Serial.println(" Toilet Odor Sensor Node v1.2 + Manual Cal");
  Serial.println(" NH3 + BME688(0x76) + IAQ + Maint Alert");
  Serial.println("====================================");

  if (NODE_ID < 1 || NODE_ID > 7) {
    Serial.println("[FATAL] NODE_ID must be 1..7. Fix and reflash.");
    while (true) delay(1000);
  }

  analogSetPinAttenuation(NH3_PIN, NH3_ATTEN);
  analogReadResolution(12);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(I2C_FREQ_HZ);

  loadState();

  bme_ok = bmeInit();
  wifiConnect();

  udp.begin(0);
  ctrlUdp.begin(CTRL_PORT);
  Serial.printf("[CTRL] Listening on UDP :%u (CLEAN:<min>, NORMAL)\n", CTRL_PORT);

  // Watchdog — if loop hangs longer than WDT_TIMEOUT_S, the chip resets.
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
  esp_task_wdt_add(NULL);

  Serial.println("[READY] Running...");
}

void loop() {
  // Pet the watchdog every iteration (cheap, no I/O).
  esp_task_wdt_reset();

  if (millis() - lastLoopMs < LOOP_MS) return;
  lastLoopMs = millis();

  // ---- WiFi & control I/O ----
  wifiMaintain();
  ctrlCheck();

  // Keep LED responsive (non-blocking)
  // WiFi status patterns only apply when we are not in a calibration pattern.
  if (ledMode <= LEDM_WIFI_DISCONNECTED) {
    wl_status_t st = WiFi.status();
    if (st == WL_CONNECTED) {
      ledSetMode(LEDM_WIFI_CONNECTED);
    } else if (st == WL_IDLE_STATUS || st == WL_NO_SSID_AVAIL) {
      ledSetMode(LEDM_WIFI_CONNECTING);
    } else {
      ledSetMode(LEDM_WIFI_DISCONNECTED);
    }
  }
  ledService();

  // ---- Read BME ----
  float tt, rr, pp, gg;
  if (bme_ok && bmeRead(tt, rr, pp, gg)) {
    tC = tt;
    rh_prev = rh;
    rh = rr;
    p_hpa = pp;
    gas_ohms = gg;
    bme_ok = true;

    // Pressure delta over a ~5s window (Pa)
    uint32_t now_p = millis();
    if (isnan(p_hpa_prev_window)) {
      p_hpa_prev_window = p_hpa;
      p_window_start_ms = now_p;
    } else if ((now_p - p_window_start_ms) >= 5000UL) {
      p_dpa_5s = (p_hpa - p_hpa_prev_window) * 100.0f;
      p_hpa_prev_window = p_hpa;
      p_window_start_ms = now_p;
    }

    // Seed gas baseline from median of first ~60s if not loaded from NVS.
    seedGasBaseline(gas_ohms);
  } else {
    bme_ok = false;
  }

  // ---- Read NH3 ----
  nh3_mV = readNH3_mV();
  // plausible window
  nh3_ok = (nh3_mV > 10 && nh3_mV < 3200);
  nh3_V_raw = nh3_mV / 1000.0f;
  nh3_V = nh3_V_raw * NH3_CAL_FACTOR;

  updateSlope(nh3_V);

  // 1) Compute index against current baseline (no learning yet).
  if (nh3_ok) computeNH3IndexOnly(nh3_V);
  else nh3_index = NAN;

  // ---- Cleaning suppression ----
  updateCleaningSuppression();

  // ---- Flatline update ----
  // Only evaluate flatline after warmup, otherwise everything looks "stable"
  bool allowFlat = !inWarmup();
  updateNH3Flatline(nh3_V, allowFlat && nh3_ok);
  updateGasFlatline(gas_ohms, allowFlat && bme_ok);

  // ---- Manual calibration & baseline lock ----
  // Now that nh3_index is fresh, decide whether to lock baseline learning.
  updateBaselineLock(nh3_ok, nh3_index, bme_ok, gas_ohms);
  calibrationUpdate(nh3_ok, nh3_V, bme_ok, gas_ohms);

  // 2) Adapt baselines using the *up-to-date* lock state.
  if (nh3_ok) learnNH3Baseline(nh3_V);

  // ---- Gas baseline learn ----
  bool allowLearn = inWarmup() || (!suppress_cleaning && (!nh3_ok || (nh3_ok && !isnan(nh3_index) && nh3_index < 80.0f)));
  if (bme_ok) updateGasBaseline(gas_ohms, allowLearn);

  // ---- IAQ + alarms ----
  computeIAQ();
  updateAlarms();

  // ---- Maintenance flag ----
  updateMaintenanceFlag();

  // ---- Debug prints ----
  static int pc = 0;
  pc++;
  if (pc % PRINT_EVERY_N == 0) {
    Serial.printf(
      "ID=%u T=%.2f RH=%.2f P=%.1f GAS=%.0f baseG=%s | NH3(V)=%.3f base=%.3f idx=%s | IAQ=%d lvl=%u clean=%d warm=%d | flatA(nh3/gas)=%d/%d maint(nh3/gas)=%d/%d req=%d\n",
      NODE_ID, tC, rh, p_hpa, gas_ohms,
      isnan(gas_baseline_ohms) ? "NA" : String((uint32_t)gas_baseline_ohms).c_str(),
      nh3_V, nh3_baseline_V,
      isnan(nh3_index) ? "NA" : String((int)nh3_index).c_str(),
      (int)iaq_0_500, iaq_level,
      suppress_cleaning ? 1 : 0,
      inWarmup() ? 1 : 0,
      nh3_flat_stageA ? 1 : 0,
      gas_flat_stageA ? 1 : 0,
      nh3_flat_maint ? 1 : 0,
      gas_flat_maint ? 1 : 0,
      maint_required ? 1 : 0
    );
  }

  // ---- UDP send ----
  if (millis() - lastSendMs >= UDP_SEND_EVERY_MS) {
    lastSendMs = millis();
    udpSendJSON();
  }

  saveStatePeriodic();
}


static bool calButtonPressed() {
  pinMode(CAL_BUTTON_PIN, INPUT_PULLUP);
#if CAL_BUTTON_ACTIVE_LOW
  return digitalRead(CAL_BUTTON_PIN) == LOW;
#else
  return digitalRead(CAL_BUTTON_PIN) == HIGH;
#endif
}

static void baselinesSetAndPersist(float nh3_base_V, float gas_base_ohm, bool setNh3, bool setGas) {
  if (setNh3) nh3_baseline_V = clampf(nh3_base_V, 0.05f, 2.50f);
  if (setGas) gas_baseline_ohms = clampf(gas_base_ohm, 1000.0f, 5000000.0f);
  // Save immediately
  prefs.putFloat("nh3_baseV", nh3_baseline_V);
  if (!isnan(gas_baseline_ohms)) prefs.putFloat("gas_baseO", gas_baseline_ohms);
  // Lock is cleared because user explicitly calibrated in a known-clean environment.
  // userCalibrated also bypasses the boot-window re-lock for the rest of this session.
  baselinesLocked = false;
  cleanStableStartMs = 0;
  userCalibrated = true;
  gasSeeded = true; // we have a trusted gas baseline now
  Serial.printf("[CAL] Saved baselines: nh3_baseV=%.3f | gas_baseO=%s\n",
                nh3_baseline_V,
                isnan(gas_baseline_ohms) ? "NA" : String((uint32_t)gas_baseline_ohms).c_str());
}

static void updateBaselineLock(bool nh3_ok_local, float nh3_index_local, bool bme_ok_local, float gas_now_ohm) {
  uint32_t n = nowMs();

  // Lock during early boot window — UNLESS the user has explicitly calibrated.
  // Without this bypass, a manual cal during the first 30 min would be silently
  // re-locked on the next loop iteration.
  if (n < BASELINE_LOCK_MS && !userCalibrated) {
    baselinesLocked = true;
    cleanStableStartMs = 0;
    return;
  }

  // Define "clean" as NH3 index low (and optionally gas not worse than baseline)
  bool cleanNh3 = nh3_ok_local && !isnan(nh3_index_local) && (nh3_index_local <= CLEAN_NH3_UNLOCK_INDEX);
  bool cleanGas = true;
  if (bme_ok_local && !isnan(gas_baseline_ohms) && gas_baseline_ohms > 0 && gas_now_ohm > 0) {
    // If current gas is significantly lower than baseline, air is worse (dirty) -> not clean
    cleanGas = (gas_now_ohm >= (gas_baseline_ohms * 0.90f));
  }
  bool clean = cleanNh3 && cleanGas;

  if (!clean) {
    baselinesLocked = true;
    cleanStableStartMs = 0;
    return;
  }

  if (cleanStableStartMs == 0) cleanStableStartMs = n;
  if ((n - cleanStableStartMs) >= CLEAN_STABLE_MS) {
    baselinesLocked = false;
  } else {
    baselinesLocked = true;
  }
}

static void calibrationResetAccumulators() {
  calSumNh3 = 0.0;
  calSumGas = 0.0;
  calCountNh3 = 0;
  calCountGas = 0;
  calHadNh3 = false;
  calHadGas = false;
}

static void calibrationUpdate(bool nh3_ok_local, float nh3_v_cal, bool bme_ok_local, float gas_now_ohm) {
  uint32_t n = nowMs();

  // Only allow starting calibration after initial warmup
  if (calState == CAL_IDLE) {
    bool pressed = calButtonPressed();
    if (pressed) {
      if (calPressStartMs == 0) calPressStartMs = n;
      if ((n - calPressStartMs) >= CAL_HOLD_MS && n >= CAL_WARMUP_MIN_MS) {
        calState = CAL_SAMPLING;
        calStartMs = n;
        calibrationResetAccumulators();
        Serial.println("[CAL] Sampling started (known clean environment)...");
        ledSetMode(LEDM_CAL_SAMPLING);
      }
    } else {
      calPressStartMs = 0;
    }
    return;
  }

  if (calState == CAL_SAMPLING) {
    // accumulate samples
    if (nh3_ok_local && !isnan(nh3_v_cal)) {
      calSumNh3 += nh3_v_cal;
      calCountNh3++;
      calHadNh3 = true;
    }
    if (bme_ok_local && !isnan(gas_now_ohm) && gas_now_ohm > 0) {
      calSumGas += gas_now_ohm;
      calCountGas++;
      calHadGas = true;
    }

    if ((n - calStartMs) >= CAL_SAMPLE_MS) {
      // Decide if calibration is valid (require at least NH3, gas optional)
      bool ok = calHadNh3 && (calCountNh3 >= 20);
      float nh3_avg = ok ? (float)(calSumNh3 / (double)calCountNh3) : nh3_baseline_V;

      bool setGas = calHadGas && (calCountGas >= 20);
      float gas_avg = setGas ? (float)(calSumGas / (double)calCountGas) : gas_baseline_ohms;

      if (ok) {
        baselinesSetAndPersist(nh3_avg, gas_avg, true, setGas);
        calState = CAL_DONE_OK;
        Serial.println("[CAL] Completed OK.");
        ledStartPulse(LEDM_CAL_OK_PULSE, 3);
      } else {
        calState = CAL_DONE_FAIL;
        Serial.println("[CAL] Failed (not enough valid samples).");
        ledStartPulse(LEDM_CAL_FAIL_PULSE, 3);
      }
    }
    return;
  }

  // Done states auto-return to idle after a short period
  if (calState == CAL_DONE_OK || calState == CAL_DONE_FAIL) {
    if ((n - calStartMs) > (CAL_SAMPLE_MS + 5000UL)) {
      calState = CAL_IDLE;
      calPressStartMs = 0;
    }
  }
}
