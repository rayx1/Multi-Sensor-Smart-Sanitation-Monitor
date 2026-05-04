/*
  Toilet Odor Alarm / Info Panel (ESP32) - v1.3
  --------------------------------------------
  Adds: Panel self-test mode (Option A - button held on boot)

  Trigger:
    - Hold SILENCE button during boot for ~2 seconds
    - Self-test runs then returns to normal operation

  Notes:
    - Active-LOW buzzer supported (LOW=ON, HIGH=OFF)
    - LED0 = status only
    - LED1..LED7 = bathrooms 1..7
    - Maintenance tick per bathroom
*/

#include <WiFi.h>
#include <WiFiUdp.h>
#include <FastLED.h>
#include <ArduinoJson.h>

// ======================= EDIT HERE =======================
#define WIFI_SSID     "ASSESSPOINT_NAME"
#define WIFI_PASS     "PASSWORD"

static const uint16_t UDP_PORT = 4210;

#define LED_PIN     5
#define LED_COUNT   8
#define LED_TYPE    WS2812B
#define LED_ORDER   GRB

#define BUZZER_PIN  18    // ACTIVE-LOW buzzer: LOW=ON, HIGH=OFF
#define BUTTON_PIN  19    // Silence button to GND (INPUT_PULLUP)

#define OFFLINE_TIMEOUT_MS  6000UL
#define LED_SHOW_FPS         50

#define BRIGHTNESS           20
#define MAX_MILLIAMPS        400

#define STARTUP_ANIM_MS      2500UL
#define WIFI_RECON_ANIM_MS   3000UL

#define WARN_BEEP_ON_MS      120
#define WARN_BEEP_PERIOD_MS  10000UL
#define ALARM_BEEP_ON_MS     110
#define ALARM_BEEP_GAP_MS    120
#define ALARM_BEEP_PERIOD_MS 5000UL

#define SILENCE_MS           120000UL
#define LATCH_CLEAR_OK_MS    30000UL

// --- Self-test ---
#define SELFTEST_HOLD_MS     2000UL   // hold on boot to enter test
#define SELFTEST_TOTAL_MS    12000UL  // safety timeout
// =========================================================

WiFiUDP udp;
CRGB leds[LED_COUNT];

volatile uint8_t curLevel[8] = {0};
volatile uint8_t latchLevel[8] = {0};

volatile bool flagWarmup[8] = {false};
volatile bool flagCleaning[8] = {false};
volatile bool flagSuppressed[8] = {false};
volatile bool maintReq[8] = {false};

volatile uint32_t lastSeenMs[8] = {0};
volatile uint32_t lastOkSinceMs[8] = {0};

volatile uint32_t lastUdpAnyMs = 0;

volatile bool wifiConnecting = false;
volatile uint32_t wifiReconnectStartMs = 0;

uint32_t silencedUntilMs = 0;

portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

static inline uint32_t nowMs() { return (uint32_t)millis(); }

// ---------- Helpers ----------
static bool blink(uint32_t periodMs, uint32_t dutyMs) {
  uint32_t t = nowMs() % periodMs;
  return (t < dutyMs);
}
static uint8_t breath8(uint32_t periodMs) {
  uint32_t t = nowMs() % periodMs;
  uint32_t half = periodMs / 2;
  uint32_t v = (t < half) ? (t * 255 / half) : ((periodMs - t) * 255 / half);
  return (uint8_t)v;
}
static bool maintTick10s() { return (nowMs() % 10000UL) < 80UL; }

// ---- Status LED0 patterns ----
static CRGB statusStartupAnim() { uint8_t b = breath8(900); return CRGB(b, b, 255); }
static CRGB statusWifiConnectingAnim() { uint8_t b = breath8(800); return CRGB(0, 0, b); }
static CRGB statusWifiReconnectAnim(uint32_t startMs) {
  uint32_t t = nowMs() - startMs;
  uint8_t b = (t < WIFI_RECON_ANIM_MS) ? breath8(300) : 0;
  return CRGB(0, b, b);
}
static CRGB statusWifiDown() { return blink(400, 140) ? CRGB(0, 0, 255) : CRGB::Black; }
static CRGB statusNoUdp() { return blink(900, 180) ? CRGB(255, 0, 255) : CRGB::Black; }
static CRGB statusUdpFlowing() { uint8_t b = breath8(1500); return CRGB(0, b, 0); }

// ---- Bathroom colors ----
static CRGB colorOK() { return CRGB(0, 255, 0); }
static CRGB colorINFO() { return CRGB(255, 255, 0); }
static CRGB colorWARN(bool on) { return on ? CRGB(255, 110, 0) : CRGB::Black; }
static CRGB colorALARM(bool on) { return on ? CRGB(255, 0, 0) : CRGB::Black; }
static CRGB colorWarmup(bool on) { return on ? CRGB(160, 0, 255) : CRGB::Black; }
static CRGB colorCleaningPulse() { uint8_t b = breath8(1100); return CRGB(0, b, b); }
static CRGB colorOffline() { return blink(900, 160) ? CRGB(0, 0, 40) : CRGB::Black; }

// ---- WiFi ----
static void wifiBeginConnect(bool isReconnect) {
  wifiConnecting = true;
  if (isReconnect) wifiReconnectStartMs = nowMs();
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}
static void ensureWifi() {
  if (WiFi.status() == WL_CONNECTED) {
    if (wifiConnecting) wifiConnecting = false;
    return;
  }
  static uint32_t lastTry = 0;
  if (nowMs() - lastTry > 5000UL) {
    lastTry = nowMs();
    wifiBeginConnect(true);
  }
}

// ---- Buzzer ACTIVE-LOW ----
static inline void buzzerOn()  { digitalWrite(BUZZER_PIN, LOW);  }
static inline void buzzerOff() { digitalWrite(BUZZER_PIN, HIGH); }

static uint8_t worstLatchedLevelSnap(const bool online[8], const bool suppressed[8], const uint8_t latch[8]) {
  uint8_t worst = 0;
  for (int id = 1; id <= 7; id++) {
    if (!online[id]) continue;
    if (suppressed[id]) continue;
    if (latch[id] > worst) worst = latch[id];
  }
  return worst;
}

static void buzzerUpdate(uint8_t worstLatched) {
  uint32_t n = nowMs();
  if (n < silencedUntilMs) { buzzerOff(); return; }
  if (worstLatched < 2) { buzzerOff(); return; }

  if (worstLatched == 2) {
    uint32_t t = n % WARN_BEEP_PERIOD_MS;
    bool on = (t < WARN_BEEP_ON_MS);
    on ? buzzerOn() : buzzerOff();
    return;
  }

  uint32_t t = n % ALARM_BEEP_PERIOD_MS;
  bool on = false;
  if (t < ALARM_BEEP_ON_MS) on = true;
  uint32_t t2 = ALARM_BEEP_ON_MS + ALARM_BEEP_GAP_MS;
  if (t >= t2 && t < (t2 + ALARM_BEEP_ON_MS)) on = true;

  on ? buzzerOn() : buzzerOff();
}

// ---- Button (silence) ----
static void buttonUpdate() {
  static uint8_t last = HIGH;
  static uint32_t lastChange = 0;
  uint8_t cur = digitalRead(BUTTON_PIN);
  uint32_t n = nowMs();

  if (cur != last) { lastChange = n; last = cur; }
  if (n - lastChange < 40) return;

  static bool armed = true;
  if (cur == LOW && armed) {
    armed = false;
    silencedUntilMs = n + SILENCE_MS;
  }
  if (cur == HIGH) armed = true;
}

// ---- UDP packet ----
static void handlePacket(const uint8_t* buf, size_t len) {
  StaticJsonDocument<768> doc;
  if (deserializeJson(doc, buf, len)) return;

  int id = doc["node_id"] | -1;
  if (id < 1 || id > 7) return;

  uint8_t level = doc["odor"]["level"] | 0;
  if (level > 3) level = 3;

  bool warmup = doc["flags"]["warmup"] | false;
  bool cleaning = doc["flags"]["cleaning"] | false;
  bool suppressed = doc["flags"]["suppressed"] | false;
  bool mreq = doc["maint"]["required"] | false;

  uint32_t n = nowMs();

  portENTER_CRITICAL(&stateMux);

  curLevel[id] = level;
  flagWarmup[id] = warmup;
  flagCleaning[id] = cleaning;
  flagSuppressed[id] = suppressed;
  maintReq[id] = mreq;
  lastSeenMs[id] = n;

  if (!(warmup || cleaning || suppressed)) {
    if (level >= 2) {
      if (level > latchLevel[id]) latchLevel[id] = level; // safe for volatile
      lastOkSinceMs[id] = 0;
    } else {
      if (lastOkSinceMs[id] == 0) lastOkSinceMs[id] = n;
      if (latchLevel[id] >= 2 && (n - lastOkSinceMs[id] >= LATCH_CLEAR_OK_MS)) {
        latchLevel[id] = 0;
      }
    }
  }

  lastUdpAnyMs = n;

  portEXIT_CRITICAL(&stateMux);
}

// ---- Render LEDs ----
static void renderLeds() {
  uint8_t  s_cur[8], s_latch[8];
  bool     s_warm[8], s_clean[8], s_supp[8], s_maint[8];
  uint32_t s_seen[8], s_lastUdp, s_wifiReMs;
  bool     s_wifiConn;

  portENTER_CRITICAL(&stateMux);
  for (int i = 0; i < 8; i++) {
    s_cur[i] = curLevel[i];
    s_latch[i] = latchLevel[i];
    s_warm[i] = flagWarmup[i];
    s_clean[i] = flagCleaning[i];
    s_supp[i] = flagSuppressed[i];
    s_maint[i] = maintReq[i];
    s_seen[i] = lastSeenMs[i];
  }
  s_lastUdp = lastUdpAnyMs;
  s_wifiConn = wifiConnecting;
  s_wifiReMs = wifiReconnectStartMs;
  portEXIT_CRITICAL(&stateMux);

  uint32_t n = nowMs();

  bool online[8] = {false};
  for (int id = 1; id <= 7; id++) {
    online[id] = (s_seen[id] != 0) && (n - s_seen[id] <= OFFLINE_TIMEOUT_MS);
  }

  bool wifi_ok = (WiFi.status() == WL_CONNECTED);

  if (n < STARTUP_ANIM_MS) leds[0] = statusStartupAnim();
  else if (!wifi_ok && s_wifiConn) leds[0] = statusWifiConnectingAnim();
  else if (!wifi_ok) leds[0] = statusWifiDown();
  else if (s_wifiConn && (n - s_wifiReMs < WIFI_RECON_ANIM_MS)) leds[0] = statusWifiReconnectAnim(s_wifiReMs);
  else {
    bool udp_flowing = (n - s_lastUdp <= OFFLINE_TIMEOUT_MS);
    leds[0] = udp_flowing ? statusUdpFlowing() : statusNoUdp();
  }

  for (int id = 1; id <= 7; id++) {
    if (!online[id]) { leds[id] = colorOffline(); continue; }

    if (s_warm[id]) leds[id] = colorWarmup(blink(700, 220));
    else if (s_clean[id] || s_supp[id]) leds[id] = colorCleaningPulse();
    else {
      uint8_t showLevel = (s_latch[id] >= 2) ? s_latch[id] : s_cur[id];
      if (showLevel == 0) leds[id] = colorOK();
      else if (showLevel == 1) leds[id] = colorINFO();
      else if (showLevel == 2) leds[id] = colorWARN(blink(800, 260));
      else leds[id] = colorALARM(blink(250, 120));
    }

    if (s_maint[id] && maintTick10s()) leds[id] = CRGB(255, 255, 255);
  }

  FastLED.show();
}

// =================== SELF-TEST MODE (Option A) ===================
static bool waitButtonReleaseOrTimeout(uint32_t timeoutMs) {
  uint32_t start = nowMs();
  while (digitalRead(BUTTON_PIN) == LOW) {
    if (nowMs() - start > timeoutMs) return false;
    delay(10);
  }
  return true;
}

static bool waitButtonPressOrTimeout(uint32_t timeoutMs) {
  uint32_t start = nowMs();
  while (digitalRead(BUTTON_PIN) == HIGH) {
    if (nowMs() - start > timeoutMs) return false;
    delay(10);
  }
  return true;
}

static void selfTestRun() {
  uint32_t start = nowMs();

  // 1) LED0: Blue -> Magenta -> Green
  leds[0] = CRGB(0, 0, 255); FastLED.show(); delay(300);
  leds[0] = CRGB(255, 0, 255); FastLED.show(); delay(300);
  leds[0] = CRGB(0, 255, 0); FastLED.show(); delay(300);

  // 2) LED1..7 each: R -> G -> B -> W
  for (int id = 1; id <= 7; id++) {
    leds[id] = CRGB(255, 0, 0); FastLED.show(); delay(180);
    leds[id] = CRGB(0, 255, 0); FastLED.show(); delay(180);
    leds[id] = CRGB(0, 0, 255); FastLED.show(); delay(180);
    leds[id] = CRGB(255, 255, 255); FastLED.show(); delay(180);
    leds[id] = CRGB::Black; FastLED.show(); delay(80);
    if (nowMs() - start > SELFTEST_TOTAL_MS) break;
  }

  // 3) Buzzer test: 1 beep then 2 beeps
  buzzerOn(); delay(120); buzzerOff(); delay(250);
  buzzerOn(); delay(110); buzzerOff(); delay(120);
  buzzerOn(); delay(110); buzzerOff(); delay(250);

  // 4) Button test: LED0 yellow, wait for press, then green
  leds[0] = CRGB(255, 255, 0); FastLED.show();
  // Wait for a press within 6 seconds (optional)
  if (waitButtonPressOrTimeout(6000)) {
    // wait release to avoid re-trigger
    waitButtonReleaseOrTimeout(2000);
    leds[0] = CRGB(0, 255, 0); FastLED.show();
    delay(600);
  }
  leds[0] = CRGB::Black; FastLED.show();
}

// Detect hold on boot: button held LOW continuously for SELFTEST_HOLD_MS
static bool shouldEnterSelfTest() {
  if (digitalRead(BUTTON_PIN) != LOW) return false;
  uint32_t start = nowMs();
  while (digitalRead(BUTTON_PIN) == LOW) {
    if (nowMs() - start >= SELFTEST_HOLD_MS) return true;
    delay(10);
  }
  return false;
}
// ===============================================================

void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(BUZZER_PIN, OUTPUT);
  buzzerOff(); // active-low OFF

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  FastLED.addLeds<LED_TYPE, LED_PIN, LED_ORDER>(leds, LED_COUNT);
  FastLED.setBrightness(BRIGHTNESS);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, MAX_MILLIAMPS);
  FastLED.clear(true);

  // ---- Self-test trigger check (Option A) ----
  if (shouldEnterSelfTest()) {
    // Make sure we don't re-enter immediately after self-test
    waitButtonReleaseOrTimeout(3000);
    selfTestRun();
    FastLED.clear(true);
  }

  wifiBeginConnect(false);
  udp.begin(UDP_PORT);
  Serial.printf("[UDP] Listening on %u\n", UDP_PORT);
}

void loop() {
  ensureWifi();

  // UDP packets
  int packetSize = udp.parsePacket();
  while (packetSize > 0) {
    static uint8_t buf[1024];
    int len = udp.read(buf, (int)sizeof(buf));
    if (len > 0) handlePacket(buf, (size_t)len);
    packetSize = udp.parsePacket();
  }

  buttonUpdate();

  // Buzzer decision snapshot
  uint32_t n = nowMs();
  bool online[8] = {false};
  bool suppressed[8] = {false};
  uint8_t latch[8] = {0};
  uint32_t seen[8] = {0};

  portENTER_CRITICAL(&stateMux);
  for (int id = 1; id <= 7; id++) {
    seen[id] = lastSeenMs[id];
    suppressed[id] = flagWarmup[id] || flagCleaning[id] || flagSuppressed[id];
    latch[id] = latchLevel[id];
  }
  portEXIT_CRITICAL(&stateMux);

  for (int id = 1; id <= 7; id++) {
    online[id] = (seen[id] != 0) && (n - seen[id] <= OFFLINE_TIMEOUT_MS);
  }

  uint8_t worst = worstLatchedLevelSnap(online, suppressed, latch);
  buzzerUpdate(worst);

  // LED render at fixed FPS
  static uint32_t lastFrame = 0;
  const uint32_t frameInterval = 1000UL / LED_SHOW_FPS;
  if (n - lastFrame >= frameInterval) {
    lastFrame = n;
    renderLeds();
  }

  delay(1);
}
