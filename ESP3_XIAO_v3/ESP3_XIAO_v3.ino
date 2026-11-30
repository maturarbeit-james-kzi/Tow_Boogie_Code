/*
 * ESP3_XIAO_v3.ino   (v3: sends throttle every 50 ms instead of 250 ms)
 *
 * ESP3 — Seeed XIAO ESP32-C6
 *
 * Hardware:
 *   D0  — SS49E hall effect sensor (analog, throttle position)
 *   D1  — 2S LiPo voltage via resistor divider (13kΩ series + 6.8kΩ to GND)
 *   D3  — Local battery warning LED  (solid ≤3.5V/cell, blink ≤3.4V/cell)
 *   D4  — Green LED  (boat battery good,   >22.8V)
 *   D5  — Yellow LED (boat battery medium, 21.6–22.8V)
 *   D6  — Red LED    (boat battery low,    <21.6V)
 *
 * ESP-NOW TX: {throttle %, local battery V}  → ESP2
 * ESP-NOW RX: {boat battery V}               ← ESP2
 *
 * Battery formula calibrated from two measured points:
 *   7.7V → raw 2590,  7.4V → raw 2490
 *   slope  = (7.7-7.4)/(2590-2490) = 0.003 V/raw
 *   offset = 7.7 - 0.003*2590      = -0.07 V
 *   V_batt = 0.003 * raw - 0.07
 */

#include <esp_now.h>
#include <WiFi.h>
#include <Arduino.h>

//================ PINS ================//
#define PIN_HALL      D0
#define PIN_BATT      D1
#define PIN_LED_WARN  D3   // local 2S battery warning
#define PIN_LED_GREEN D4   // boat battery good
#define PIN_LED_YEL   D5   // boat battery medium
#define PIN_LED_RED   D6   // boat battery low

//================ ADC / VOLTAGE ================//
// Calibrated from measured points: 7.7V=2590 raw, 7.4V=2490 raw
// V = 0.003 * raw - 0.07
float readBattVoltage() {
  int raw = analogRead(PIN_BATT);
  return 0.003f * raw - 0.07f;
}

//================ BOAT BATTERY THRESHOLDS ================//
// 6S LiPo: full=25.2V (4.2V/cell), nominal=22.2V, low=21.6V (3.6V/cell)
#define BOAT_BAT_GREEN  22.8f   // >3.80V/cell → green  (healthy)
#define BOAT_BAT_YELLOW 21.6f   // >3.60V/cell → yellow (ok), else red

//================ LOCAL BATTERY THRESHOLDS ================//
// Per-cell thresholds for 2S LiPo warning LED on D3
#define LOCAL_BAT_WARN_V  3.50f   // solid LED  (≤3.5V/cell)
#define LOCAL_BAT_CRIT_V  3.40f   // blinking   (≤3.4V/cell)

//================ HALL / THROTTLE ================//
// Calibrated hardware values — closer magnet = higher ADC = higher throttle
int hallMin = 1575;   // pedal fully released
int hallMax = 2115;   // pedal fully pressed

float readThrottle() {
  int raw = analogRead(PIN_HALL);
  if (hallMax == hallMin) return 0.0f;
  float pct = (float)(raw - hallMin) / (float)(hallMax - hallMin) * 100.0f;
  if (pct < 0.0f)   pct = 0.0f;
  if (pct > 100.0f) pct = 100.0f;
  return pct;
}

//================ ESP-NOW ================//
uint8_t esp2Mac[] = { 0xAC, 0xA7, 0x04, 0x39, 0xD7, 0x74 };

typedef struct {
  float throttle;   // 0.0–100.0 %
  float esp3Bat;    // local 2S LiPo voltage (V)
} ESP3toESP2_t;

typedef struct {
  float boatBattery;  // 6S boat battery voltage (V)
} ESP2toESP3_t;

ESP3toESP2_t  outData     = {};
float         boatBattery = -1.0f;
bool          esp2Alive   = false;
unsigned long lastEsp2Rx  = 0;
#define ESP2_TIMEOUT_MS 2000

void onESPNowReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == sizeof(ESP2toESP3_t)) {
    ESP2toESP3_t in;
    memcpy(&in, data, sizeof(in));
    boatBattery = in.boatBattery;
    esp2Alive   = true;
    lastEsp2Rx  = millis();
  }
}

//================ TIMING ================//
unsigned long lastSend      = 0;
unsigned long lastLedUpdate = 0;
const unsigned long SEND_INTERVAL = 50;    // 20 Hz throttle updates to ESP2 (was 250 ms)
const unsigned long LED_INTERVAL  = 50;

//================ SETUP ================//
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_LED_WARN,  OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YEL,   OUTPUT);
  pinMode(PIN_LED_RED,   OUTPUT);
  digitalWrite(PIN_LED_WARN,  LOW);
  digitalWrite(PIN_LED_GREEN, LOW);
  digitalWrite(PIN_LED_YEL,   LOW);
  digitalWrite(PIN_LED_RED,   LOW);

  analogReadResolution(12);  // 0–4095

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  Serial.print("ESP3 MAC: "); Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed!"); return;
  }
  esp_now_register_recv_cb(onESPNowReceive);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, esp2Mac, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  Serial.println("ESP3 ready.");
}

//================ LOOP ================//
void loop() {
  unsigned long now = millis();

  // ---- Send to ESP2 ----
  if (now - lastSend >= SEND_INTERVAL) {
    lastSend = now;
    outData.throttle = readThrottle();
    outData.esp3Bat  = readBattVoltage();
    esp_err_t r = esp_now_send(esp2Mac, (uint8_t *)&outData, sizeof(outData));
    Serial.printf("TX thr=%.1f%%  bat=%.2fV  hall=%d  [%s]\n",
                  outData.throttle, outData.esp3Bat,
                  analogRead(PIN_HALL),
                  r == ESP_OK ? "ok" : "fail");
  }

  // ---- LEDs ----
  if (now - lastLedUpdate >= LED_INTERVAL) {
    lastLedUpdate = now;

    if (now - lastEsp2Rx > ESP2_TIMEOUT_MS) esp2Alive = false;

    // D3 — local 2S LiPo warning
    float cellAvg = readBattVoltage() / 2.0f;
    bool  blink   = (now / 300) % 2 == 0;

    if (cellAvg <= LOCAL_BAT_CRIT_V)
      digitalWrite(PIN_LED_WARN, blink ? HIGH : LOW);
    else if (cellAvg <= LOCAL_BAT_WARN_V)
      digitalWrite(PIN_LED_WARN, HIGH);
    else
      digitalWrite(PIN_LED_WARN, LOW);

    // D4/D5/D6 — 6S boat battery from ESP2
    if (!esp2Alive || boatBattery < 0) {
      bool nb = (now / 500) % 2 == 0;
      digitalWrite(PIN_LED_GREEN, nb);
      digitalWrite(PIN_LED_YEL,   nb);
      digitalWrite(PIN_LED_RED,   nb);
    } else if (boatBattery > BOAT_BAT_GREEN) {
      digitalWrite(PIN_LED_GREEN, HIGH);
      digitalWrite(PIN_LED_YEL,   LOW);
      digitalWrite(PIN_LED_RED,   LOW);
    } else if (boatBattery > BOAT_BAT_YELLOW) {
      digitalWrite(PIN_LED_GREEN, LOW);
      digitalWrite(PIN_LED_YEL,   HIGH);
      digitalWrite(PIN_LED_RED,   LOW);
    } else {
      digitalWrite(PIN_LED_GREEN, LOW);
      digitalWrite(PIN_LED_YEL,   LOW);
      digitalWrite(PIN_LED_RED,   HIGH);
    }
  }
}
