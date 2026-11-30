/*
 * ESP1_Remote_v2.ino
 *
 * ESP1 — Handheld remote for the Boogie (Heltec WiFi LoRa 32 V3 + GPS + IST8310 compass)
 *
 * Talks to ESP2 (on the boat) via LoRa, ~10 Hz ping-pong:
 *   ESP1 → ESP2 : own GPS position/speed/heading + remote command
 *   ESP2 → ESP1 : boat telemetry (mode, armed, position, speed, heading, battery, pedal)
 *                 + command acknowledgement + FC warnings
 *
 * ─────────────────────────── BUTTONS ───────────────────────────
 *   Wire each button between the GPIO and GND (internal pull-ups are used).
 *     B1  GPIO 38  HOLD            press                      (fires immediately)
 *     B2  GPIO 39  FOLLOW ME       short press
 *     B3  GPIO 40  GOTO / SAVE     short             → go to Pos1
 *                                  short, short      → go to Pos2
 *                                  short, HOLD 2 s   → save current position as Pos1
 *                                  short, short, HOLD 2 s → save current position as Pos2
 *     B4  GPIO 41  RTH (RTL)       short press
 *     B5  GPIO 42  ARM / DISARM    short, HOLD 2 s   (arms when disarmed, disarms when armed)
 *     PRG GPIO 0   (on-board)      switch display page
 *   "short" = released within 0.6 s; presses in a sequence must follow within 0.45 s.
 *   Pos1/Pos2 are stored in flash and survive a reboot.
 *
 * ─────────────────────────── PC APP (USB cable or Bluetooth LE) ───────────────────────
 *   USB: the board's USB port, 115200 baud.  BLE: device "Boogie-ESP1" (Nordic UART service).
 *   Text lines, both directions (see boogie_control.py):
 *     PC → ESP1   $B,<1-5>,<1|0>          virtual button down / up (same gestures as real buttons)
 *                 $A,<action>             HOLD FOLLOW GOTO1 GOTO2 SAVE1 SAVE2 RTL ARM DISARM
 *                                         HANDOVER_ON / HANDOVER_OFF (ESP2: GX12 throttle while pedal released)
 *                 $S,<lat>,<lon>,<spd m/s>,<course deg>   simulated ESP1 GPS position
 *                 $S,OFF                  back to the real GPS
 *                 $W,<1|2>,<lat>,<lon>    set Pos1 / Pos2 directly
 *                 $K                      keep-alive (virtual buttons are released without it)
 *     ESP1 → PC   $T,...                  telemetry, 10 Hz (field list: see sendPcTelemetry())
 *                 $P,<n>,<valid>,<lat>,<lon>   stored positions
 *                 $E,<text>               events / messages
 *                 $I,<firmware>           hello
 *
 * Libraries: Heltec ESP32 Dev-Boards (LoRaWan_APP, HT_SSD1306Wire, HT_TinyGPS++),
 *            IST8310 (as before), BLE + Preferences (part of the ESP32 core).
 *
 * Main page (128x64):                     GPS page (PRG button):
 * ┌──────────────────────────┐            ┌──────────────────────────┐
 * │ FOLLOW ARMED        |||  │            │ Me 9 sat        Thr 35%  │
 * │ Spd 2.3 m/s    8.3 km/h  │            │ M 47.376888 8.541694     │
 * │ Bat 22.40V     Hdg 245°  │            │ B 47.376900 8.541700     │
 * │ Boat 123m 045°    9 sat  │            │ P1 120m   P2 --          │
 * │ > GOTO P1...             │            │ LQ 100%  -87dBm          │
 * └──────────────────────────┘            └──────────────────────────┘
 */

#include "Arduino.h"
#include <Wire.h>
#include <math.h>
#include "HT_SSD1306Wire.h"
#include <HT_TinyGPS++.h>
#include "IST8310.h"
#include "LoRaWan_APP.h"
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#define FW_VERSION "ESP1-Remote v2.0"

//================ USER CONFIG ================//
#define BTN_COUNT       5
const int BTN_PINS[BTN_COUNT] = { 38, 39, 40, 41, 42 };   // -1 = not fitted
#define PRG_BTN_PIN     0

#define DEBOUNCE_MS     25
#define SHORT_MAX_MS    600     // a press released within this time is "short"
#define LONG_PRESS_MS   2000    // hold this long for "save position" / "arm"
#define MULTI_GAP_MS    450     // max pause between the presses of a sequence

#define PC_KEEPALIVE_MS 1500    // no line from the PC app for this long → release virtual buttons
#define BLE_NAME        "Boogie-ESP1"

//================ HARDWARE ================//
static SSD1306Wire display(0x3c, 500000, SDA_OLED, SCL_OLED,
                            GEOMETRY_128_64, RST_OLED);
HardwareSerial gpsSerial(1);
TinyGPSPlus gps;
IST8310 ist8310;
Preferences prefs;


//================ LORA CONFIG (must match ESP2) ================//
#define RF_FREQUENCY                868300000   // 868.3 MHz (EU 868.0–868.6 MHz sub-band); must match ESP1/ESP2
#define TX_OUTPUT_POWER             5
#define LORA_BANDWIDTH              1      // 0: 125 kHz, 1: 250 kHz, 2: 500 kHz
#define LORA_SPREADING_FACTOR       7
#define LORA_CODINGRATE             1
#define LORA_PREAMBLE_LENGTH        8
#define LORA_SYMBOL_TIMEOUT         0
#define LORA_FIX_LENGTH_PAYLOAD_ON  false
#define LORA_IQ_INVERSION_ON        false

#define LINK_PERIOD_MS      100    // 10 Hz exchange (use 200 with 125 kHz bandwidth)
#define REPLY_WAIT_MS       90     // wait this long after our TX for ESP2's answer
#define LINK_TIMEOUT_MS     1500
#define CMD_ACK_TIMEOUT_MS  3000   // ESP2 did not confirm reception → command dropped (never executed late)
#define CMD_RESULT_TIMEOUT_MS 8000

//================ ESP1 <-> ESP2 RADIO PROTOCOL (identical copy in ESP2!) ================//
#define PKT_UP_MAGIC     0xA7   // ESP1 → ESP2
#define PKT_TELEM_MAGIC  0xB7   // ESP2 → ESP1 telemetry
#define PKT_TEXT_MAGIC   0xC7   // ESP2 → ESP1 text message

enum : uint8_t { CMD_NONE = 0, CMD_HOLD, CMD_FOLLOW, CMD_GOTO, CMD_RTL, CMD_ARM, CMD_DISARM,
                 CMD_HANDOVER_ON, CMD_HANDOVER_OFF };   // ESP2 setting RC throttle hand-over
enum : uint8_t { ACK_NONE = 0, ACK_RUNNING, ACK_OK, ACK_FAILED, ACK_TIMEOUT };

#define UPF_FIX   0x01
#define UPF_SIM   0x02

typedef struct __attribute__((packed)) {
  uint8_t  magic;
  uint8_t  seq;
  uint8_t  flags;
  uint8_t  fixSeq;
  int32_t  lat;        // deg * 1e7
  int32_t  lon;
  uint16_t spd;        // cm/s
  uint16_t hdg;        // centi-deg, 0xFFFF = unknown
  uint8_t  cmdSeq;
  uint8_t  cmd;
} UpPkt_t;             // 18 bytes

typedef struct __attribute__((packed)) {
  UpPkt_t  b;
  int32_t  tLat;
  int32_t  tLon;
} UpGotoPkt_t;         // 26 bytes

#define TMF_FC     0x01
#define TMF_ARMED  0x02
#define TMF_POS    0x04
#define TMF_ESP3   0x08
#define TMF_HANDOVER 0x10  // ESP2: GX12 gets the throttle while the pedal is released

typedef struct __attribute__((packed)) {
  uint8_t  magic;
  uint8_t  seq;
  uint8_t  flags;
  uint8_t  mode;
  int32_t  lat;
  int32_t  lon;
  uint16_t spd;
  uint16_t hdg;
  uint16_t batt;
  uint8_t  fixType;
  uint8_t  sats;
  uint8_t  thr;
  uint8_t  ackSeq;
  uint8_t  ackState;
  int8_t   rssi;
  int8_t   snr;
} TelemPkt_t;          // 25 bytes

typedef struct __attribute__((packed)) {
  uint8_t  magic;
  uint8_t  seq;
  uint8_t  severity;
  char     text[50];
} TextPkt_t;

static_assert(sizeof(UpPkt_t) == 18,     "UpPkt_t size");
static_assert(sizeof(UpGotoPkt_t) == 26, "UpGotoPkt_t size");
static_assert(sizeof(TelemPkt_t) == 25,  "TelemPkt_t size");
//=========================================================================================//

// Button / app actions (declared up here so Arduino's auto-prototypes can see the type)
enum Action { ACT_NONE, ACT_HOLD, ACT_FOLLOW, ACT_GOTO1, ACT_GOTO2, ACT_SAVE1, ACT_SAVE2,
              ACT_RTL, ACT_ARMTOGGLE, ACT_ARM, ACT_DISARM, ACT_HANDOVER_ON, ACT_HANDOVER_OFF };

static RadioEvents_t RadioEvents;

//================ SMALL HELPERS ================//
const char *roverModeName(uint8_t m) {
  switch (m) {
    case 0:  return "MANUAL";
    case 1:  return "ACRO";
    case 3:  return "STEER";
    case 4:  return "HOLD";
    case 5:  return "LOITER";
    case 6:  return "FOLLOW";
    case 7:  return "SIMPLE";
    case 8:  return "DOCK";
    case 9:  return "CIRCLE";
    case 10: return "AUTO";
    case 11: return "RTL";
    case 12: return "SRTL";
    case 15: return "GUIDED";
    case 16: return "INIT";
    default: return "?";
  }
}

void distBearing(double lat1, double lon1, double lat2, double lon2, float &dist, float &brg) {
  double dN = (lat2 - lat1) * DEG_TO_RAD;
  double dE = (lon2 - lon1) * DEG_TO_RAD * cos((lat1 + lat2) * 0.5 * DEG_TO_RAD);
  dist = (float)(sqrt(dN * dN + dE * dE) * 6371000.0);
  brg  = (float)(atan2(dE, dN) * RAD_TO_DEG);
  if (brg < 0) brg += 360.0f;
}

//================ PC LINK (USB serial + BLE) ================//
#define NUS_SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   // PC writes
#define NUS_TX_UUID      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   // ESP1 notifies

BLEServer         *bleServer = nullptr;
BLECharacteristic *bleTx     = nullptr;
volatile bool bleConnected   = false;
volatile bool bleJustDisconnected = false;

// BLE writes arrive in the Bluetooth task → ring buffer, read in loop()
portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;
#define BLE_RING_SIZE 1024
char bleRing[BLE_RING_SIZE];
volatile uint16_t bleHead = 0, bleTail = 0;

class ServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override    { bleConnected = true; }
  void onDisconnect(BLEServer *s) override { bleConnected = false; bleJustDisconnected = true; }
};

class RxCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    String v = String(c->getValue().c_str());
    portENTER_CRITICAL(&bleMux);
    for (size_t i = 0; i < v.length(); i++) {
      uint16_t next = (bleHead + 1) % BLE_RING_SIZE;
      if (next == bleTail) break;              // full → drop
      bleRing[bleHead] = v[i];
      bleHead = next;
    }
    portEXIT_CRITICAL(&bleMux);
  }
};

void bleWrite(const char *data, size_t len) {
  if (!bleConnected || bleTx == nullptr) return;
  uint16_t mtu = bleServer->getPeerMTU(bleServer->getConnId());
  size_t chunk = (mtu > 23) ? (size_t)(mtu - 3) : 20;
  if (chunk > 180) chunk = 180;
  for (size_t off = 0; off < len; off += chunk) {
    size_t n = min(chunk, len - off);
    bleTx->setValue((uint8_t *)(data + off), n);
    bleTx->notify();
  }
}

void pcSend(const char *line) {
  Serial.println(line);
  if (bleConnected) {
    char buf[300];
    int n = snprintf(buf, sizeof(buf), "%s\n", line);
    bleWrite(buf, min((size_t)n, sizeof(buf) - 1));
  }
}

void pcSendf(const char *fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  pcSend(buf);
}

//================ ON-SCREEN MESSAGE ================//
char msgText[48] = "";
unsigned long msgUntil = 0;

void showMsg(unsigned long durMs, const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(msgText, sizeof(msgText), fmt, ap);
  va_end(ap);
  msgUntil = millis() + durMs;
  pcSendf("$E,%s", msgText);
}

//================ OWN POSITION (real GPS or simulated by PC) ================//
struct {
  bool    fix = false, sim = false;
  double  lat = 0, lon = 0;
  float   spd = 0;        // m/s
  float   crs = -1;       // deg, -1 = unknown
  uint8_t sats = 0;
  uint8_t fixSeq = 0;     // increments with every new position
} me;

bool   simActive = false;
double simLat = 0, simLon = 0;
float  simSpd = 0, simCrs = -1;
unsigned long simLastRx = 0, simLastStep = 0;

bool  compassOk = false;
float compassHdg = 0;

void updateMyPosition(unsigned long now) {
  me.sats = gps.satellites.isValid() ? (uint8_t)gps.satellites.value() : 0;

  if (simActive) {
    if (now - simLastRx > 1500) simSpd = 0;           // app stopped updating → standing still
    me.fix = true;  me.sim = true;
    me.lat = simLat; me.lon = simLon;
    me.spd = simSpd;
    me.crs = (simSpd > 0.05f) ? simCrs : -1;
    if (now - simLastStep >= 200) { simLastStep = now; me.fixSeq++; }   // 5 Hz synthetic fixes
    return;
  }

  me.sim = false;
  bool updated = gps.location.isUpdated();   // must be checked before lat()/lng() clear the flag
  if (gps.location.isValid()) {
    me.lat = gps.location.lat();
    me.lon = gps.location.lng();
  }
  if (updated) me.fixSeq++;
  me.fix = gps.location.isValid() && gps.location.age() < 2000;
  me.spd = gps.speed.isValid() ? (float)gps.speed.mps() : 0.0f;
  me.crs = gps.course.isValid() ? (float)gps.course.deg() : -1.0f;
}

// Heading sent to the boat: GPS course while moving, otherwise compass, otherwise unknown
uint16_t myHeadingCdeg() {
  if (me.spd >= 0.5f && me.crs >= 0) return (uint16_t)(me.crs * 100.0f) % 36000;
  if (!me.sim && compassOk)           return (uint16_t)(compassHdg * 100.0f) % 36000;
  return 0xFFFF;
}

//================ STORED POSITIONS ================//
struct StoredPos { bool valid; int32_t lat, lon; };
StoredPos stored[2];

void loadPositions() {
  prefs.begin("boogie", true);
  for (int i = 0; i < 2; i++) {
    char k[16];
    snprintf(k, sizeof(k), "p%dok",  i + 1); stored[i].valid = prefs.getBool(k, false);
    snprintf(k, sizeof(k), "p%dlat", i + 1); stored[i].lat   = prefs.getInt(k, 0);
    snprintf(k, sizeof(k), "p%dlon", i + 1); stored[i].lon   = prefs.getInt(k, 0);
  }
  prefs.end();
}

void sendPcPosition(int i) {
  pcSendf("$P,%d,%d,%.7f,%.7f", i + 1, stored[i].valid ? 1 : 0,
          stored[i].lat / 1e7, stored[i].lon / 1e7);
}

void savePosition(int i, double lat, double lon) {
  stored[i].valid = true;
  stored[i].lat   = (int32_t)lround(lat * 1e7);
  stored[i].lon   = (int32_t)lround(lon * 1e7);
  prefs.begin("boogie", false);
  char k[16];
  snprintf(k, sizeof(k), "p%dok",  i + 1); prefs.putBool(k, true);
  snprintf(k, sizeof(k), "p%dlat", i + 1); prefs.putInt(k, stored[i].lat);
  snprintf(k, sizeof(k), "p%dlon", i + 1); prefs.putInt(k, stored[i].lon);
  prefs.end();
  sendPcPosition(i);
}

//================ BOAT TELEMETRY (from ESP2) ================//
TelemPkt_t boat;
unsigned long boatRxTime = 0;
int lastRssi = 0, lastSnr = 0;

bool boatFresh(unsigned long now) { return boatRxTime != 0 && now - boatRxTime < LINK_TIMEOUT_MS; }
bool boatFcOk(unsigned long now)  { return boatFresh(now) && (boat.flags & TMF_FC); }
bool boatPosOk(unsigned long now) { return boatFresh(now) && (boat.flags & TMF_POS); }

int getLinkStatus(unsigned long now) {
  if (boatRxTime == 0) return 0;               // never
  return boatFresh(now) ? 1 : 2;               // ok / lost
}

//================ PENDING COMMAND ================//
struct {
  bool     active = false;
  bool     delivered = false;     // ESP2 has acknowledged reception
  uint8_t  seq = 0;
  uint8_t  cmd = CMD_NONE;
  uint8_t  state = ACK_NONE;
  int32_t  tLat = 0, tLon = 0;
  char     label[12] = "-";
  char     result[8] = "-";
  unsigned long issuedAt = 0, finishedAt = 0;
} pend;
uint8_t nextCmdSeq = 1;

void finishPending(const char *result) {
  pend.active = false;
  pend.finishedAt = millis();
  strncpy(pend.result, result, sizeof(pend.result) - 1);
  pend.result[sizeof(pend.result) - 1] = '\0';
  showMsg(3000, "%s: %s", pend.label, result);
}

void issueCommand(uint8_t cmd, const char *label, int32_t lat, int32_t lon) {
  unsigned long now = millis();
  if (getLinkStatus(now) != 1) { showMsg(2500, "%s: no boat link!", label); return; }
  pend.active    = true;
  pend.delivered = false;
  pend.seq       = nextCmdSeq;
  nextCmdSeq     = (nextCmdSeq >= 255) ? 1 : nextCmdSeq + 1;   // never 0
  pend.cmd       = cmd;
  pend.state     = ACK_NONE;
  pend.tLat      = lat;
  pend.tLon      = lon;
  pend.issuedAt  = now;
  strncpy(pend.label, label, sizeof(pend.label) - 1);
  pend.label[sizeof(pend.label) - 1] = '\0';
  strcpy(pend.result, "SENT");
  pcSendf("$E,> %s", label);
}

void checkPendingTimeouts(unsigned long now) {
  if (!pend.active) return;
  if (!pend.delivered && now - pend.issuedAt > CMD_ACK_TIMEOUT_MS) finishPending("NO ANSWER");
  else if (pend.delivered && now - pend.issuedAt > CMD_RESULT_TIMEOUT_MS) finishPending("TIMEOUT");
}

//================ ACTIONS ================//

void doAction(Action a) {
  unsigned long now = millis();
  switch (a) {
    case ACT_HOLD:   issueCommand(CMD_HOLD, "HOLD", 0, 0); break;
    case ACT_RTL:    issueCommand(CMD_RTL,  "RTH", 0, 0);  break;
    case ACT_FOLLOW:
      if (!me.fix) { showMsg(2500, "FOLLOW: no GPS fix!"); break; }
      issueCommand(CMD_FOLLOW, "FOLLOW", 0, 0);
      break;
    case ACT_GOTO1:
    case ACT_GOTO2: {
      int i = (a == ACT_GOTO1) ? 0 : 1;
      if (!stored[i].valid) { showMsg(2500, "P%d not set!", i + 1); break; }
      issueCommand(CMD_GOTO, i == 0 ? "GOTO P1" : "GOTO P2", stored[i].lat, stored[i].lon);
      break;
    }
    case ACT_SAVE1:
    case ACT_SAVE2: {
      int i = (a == ACT_SAVE1) ? 0 : 1;
      if (!me.fix) { showMsg(2500, "No GPS: P%d not saved", i + 1); break; }
      savePosition(i, me.lat, me.lon);
      showMsg(3000, "P%d saved%s", i + 1, me.sim ? " (SIM)" : "");
      break;
    }
    case ACT_ARMTOGGLE:
      if (!boatFcOk(now)) { showMsg(2500, "ARM: no boat/FC link"); break; }
      if (boat.flags & TMF_ARMED) issueCommand(CMD_DISARM, "DISARM", 0, 0);
      else                        issueCommand(CMD_ARM,    "ARM", 0, 0);
      break;
    case ACT_ARM:    issueCommand(CMD_ARM,    "ARM", 0, 0);    break;
    case ACT_DISARM: issueCommand(CMD_DISARM, "DISARM", 0, 0); break;
    case ACT_HANDOVER_ON:  issueCommand(CMD_HANDOVER_ON,  "RC-THR ON",  0, 0); break;
    case ACT_HANDOVER_OFF: issueCommand(CMD_HANDOVER_OFF, "RC-THR OFF", 0, 0); break;
    default: break;
  }
}

//================ BUTTONS + GESTURES ================//
struct Btn {
  int  pin;
  bool multi;      // needs multi-press detection (waits MULTI_GAP_MS after the last short press)
  bool instant;    // fires on press-down (no gesture)
  bool physRaw = false, phys = false;
  unsigned long physChange = 0;
  bool virt = false;                 // pressed in the PC app
  bool down = false, longFired = false;
  unsigned long downAt = 0, lastUp = 0;
  uint8_t shorts = 0;
};

Btn btns[BTN_COUNT] = {
  { BTN_PINS[0], false, true  },   // B1 HOLD
  { BTN_PINS[1], false, false },   // B2 FOLLOW
  { BTN_PINS[2], true,  false },   // B3 GOTO / SAVE
  { BTN_PINS[3], false, false },   // B4 RTH
  { BTN_PINS[4], true,  false },   // B5 ARM / DISARM
};
unsigned long lastPcRx = 0;

// One finished gesture: n short presses, optionally followed by a long hold
void onGesture(int b, uint8_t shorts, bool held) {
  char g[24];
  if (held) snprintf(g, sizeof(g), "%dx short + hold", shorts);
  else      snprintf(g, sizeof(g), "%dx short", shorts);
  pcSendf("$E,Button %d: %s", b + 1, g);

  switch (b) {
    case 1:  // FOLLOW
      if (!held && shorts == 1) doAction(ACT_FOLLOW);
      break;
    case 2:  // GOTO / SAVE
      if      (!held && shorts == 1) doAction(ACT_GOTO1);
      else if (!held && shorts == 2) doAction(ACT_GOTO2);
      else if ( held && shorts == 1) doAction(ACT_SAVE1);
      else if ( held && shorts == 2) doAction(ACT_SAVE2);
      else if ( held && shorts == 0) showMsg(2500, "Tap first, then hold");
      else                           showMsg(2000, "B3: unknown pattern");
      break;
    case 3:  // RTH
      if (!held && shorts == 1) doAction(ACT_RTL);
      break;
    case 4:  // ARM / DISARM
      if (held && shorts == 1) doAction(ACT_ARMTOGGLE);
      else                     showMsg(2500, "ARM: tap, then hold 2s");
      break;
  }
}

void updateButtons(unsigned long now) {
  // keep-alive from the PC app: release virtual buttons if it went silent
  if (now - lastPcRx > PC_KEEPALIVE_MS)
    for (int i = 0; i < BTN_COUNT; i++) btns[i].virt = false;

  for (int i = 0; i < BTN_COUNT; i++) {
    Btn &b = btns[i];
    if (b.pin >= 0) {
      bool raw = digitalRead(b.pin) == LOW;
      if (raw != b.physRaw) { b.physRaw = raw; b.physChange = now; }
      if (now - b.physChange >= DEBOUNCE_MS) b.phys = b.physRaw;
    }
    bool pressed = b.phys || b.virt;

    if (pressed && !b.down) {                          // ---- press ----
      b.down = true;  b.downAt = now;  b.longFired = false;
      if (b.instant) { pcSendf("$E,Button %d: press", i + 1); doAction(ACT_HOLD); }
    } else if (!pressed && b.down) {                   // ---- release ----
      b.down = false;
      unsigned long dur = now - b.downAt;
      if (b.instant || b.longFired) {
        b.shorts = 0;
      } else if (dur <= SHORT_MAX_MS) {
        b.shorts++;
        b.lastUp = now;
        if (!b.multi) { onGesture(i, b.shorts, false); b.shorts = 0; }
      } else {
        b.shorts = 0;                                  // between short and long → ignored
        pcSendf("$E,Button %d: press too long for a tap, too short for a hold", i + 1);
      }
    }

    // long hold reached
    if (b.down && !b.instant && !b.longFired && now - b.downAt >= LONG_PRESS_MS) {
      b.longFired = true;
      onGesture(i, b.shorts, true);
      b.shorts = 0;
    }
    // multi-press sequence finished
    if (!b.down && b.multi && b.shorts > 0 && now - b.lastUp > MULTI_GAP_MS) {
      onGesture(i, b.shorts, false);
      b.shorts = 0;
    }
  }
}

// Hint shown while a button is being held
const char *holdHint(unsigned long now) {
  const Btn &b3 = btns[2], &b5 = btns[4];
  if (b3.down && !b3.longFired && now - b3.downAt > SHORT_MAX_MS) {
    if (b3.shorts == 1) return "Keep holding: save P1";
    if (b3.shorts == 2) return "Keep holding: save P2";
    return "Tap first, then hold";
  }
  if (b5.down && !b5.longFired && now - b5.downAt > SHORT_MAX_MS) {
    if (b5.shorts == 1) return (boat.flags & TMF_ARMED) ? "Keep holding: DISARM" : "Keep holding: ARM";
    return "ARM: tap, then hold";
  }
  return nullptr;
}

//================ LORA MASTER ================//
enum { L_IDLE, L_TX, L_WAIT };
volatile int loraState = L_IDLE;
unsigned long lastUplink = 0, txDoneAt = 0;
uint8_t  upSeq = 0, awaitSeq = 0;
bool     lastUpHadCmd = false;
uint32_t lqBits = 0;
uint8_t  lqSent = 0;

int linkQualityPct() {
  if (lqSent == 0) return 0;
  uint8_t n = min((int)lqSent, 20);
  uint32_t mask = (n >= 32) ? 0xFFFFFFFF : ((1UL << n) - 1);
  return (__builtin_popcount(lqBits & mask) * 100) / n;
}

void sendUplink(unsigned long now) {
  UpGotoPkt_t p;
  memset(&p, 0, sizeof(p));
  p.b.magic  = PKT_UP_MAGIC;
  p.b.seq    = ++upSeq;
  p.b.flags  = (me.fix ? UPF_FIX : 0) | (me.sim ? UPF_SIM : 0);
  p.b.fixSeq = me.fixSeq;
  if (me.fix) {
    p.b.lat = (int32_t)lround(me.lat * 1e7);
    p.b.lon = (int32_t)lround(me.lon * 1e7);
  }
  p.b.spd = (uint16_t)constrain(me.spd * 100.0f, 0.0f, 65000.0f);
  p.b.hdg = myHeadingCdeg();

  uint8_t len = sizeof(UpPkt_t);
  lastUpHadCmd = false;
  if (pend.active && !pend.delivered) {
    p.b.cmdSeq = pend.seq;
    p.b.cmd    = pend.cmd;
    lastUpHadCmd = true;
    if (pend.cmd == CMD_GOTO) {
      p.tLat = pend.tLat;
      p.tLon = pend.tLon;
      len = sizeof(UpGotoPkt_t);
    }
  }

  Radio.Send((uint8_t *)&p, len);
  loraState  = L_TX;
  lastUplink = now;
  awaitSeq   = p.b.seq;
  lqBits <<= 1;
  if (lqSent < 255) lqSent++;
}

void OnTxDone() {
  loraState = L_WAIT;
  txDoneAt  = millis();
  Radio.Rx(0);
}

void OnTxTimeout() {
  loraState = L_IDLE;
  Radio.Rx(0);
}

void handleTelemetry(const TelemPkt_t &t, unsigned long now) {
  bool matches = (t.seq == awaitSeq);
  boat = t;
  boatRxTime = now;

  // Command acknowledgement
  if (pend.active && t.ackSeq == pend.seq && t.ackState != ACK_NONE &&
      (pend.delivered || (matches && lastUpHadCmd))) {
    pend.delivered = true;
    if (t.ackState != pend.state) {
      pend.state = t.ackState;
      if      (t.ackState == ACK_RUNNING) strcpy(pend.result, "RUN");
      else if (t.ackState == ACK_OK)      finishPending("OK");
      else if (t.ackState == ACK_FAILED)  finishPending("FAILED");
      else if (t.ackState == ACK_TIMEOUT) finishPending("TIMEOUT");
    }
  }
}

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  unsigned long now = millis();
  bool valid = false;
  uint8_t seq = 0;

  if (size == sizeof(TelemPkt_t) && payload[0] == PKT_TELEM_MAGIC) {
    TelemPkt_t t;
    memcpy(&t, payload, sizeof(t));
    seq = t.seq;
    valid = true;
    handleTelemetry(t, now);
  } else if (size >= 3 && size <= sizeof(TextPkt_t) && payload[0] == PKT_TEXT_MAGIC) {
    TextPkt_t t;
    memcpy(&t, payload, size);
    char txt[51];
    size_t n = size - 3;
    memcpy(txt, t.text, n);
    txt[n] = '\0';
    seq = t.seq;
    valid = true;
    boatRxTime = now;          // the link is alive; keep the last telemetry values
    showMsg(4000, "%s", txt);
  }

  if (valid) {
    lastRssi = rssi;
    lastSnr  = snr;
    if (seq == awaitSeq) {
      lqBits |= 1;
      if (loraState == L_WAIT) loraState = L_IDLE;
    }
  }
  Radio.Rx(0);
}

void serviceLoRa(unsigned long now, bool allowSend) {
  Radio.IrqProcess();
  if (loraState == L_WAIT && now - txDoneAt > REPLY_WAIT_MS) loraState = L_IDLE;   // reply missed
  if (loraState == L_TX   && now - lastUplink > 500) { loraState = L_IDLE; Radio.Rx(0); }  // TX stuck
  if (allowSend && loraState == L_IDLE && now - lastUplink >= LINK_PERIOD_MS) sendUplink(now);
}

// Slow work (display ~20 ms, compass I2C, PC telemetry) may only run while the radio is idle,
// i.e. never between our transmission and ESP2's answer — otherwise we are not listening yet
// when the answer arrives and the link drops out for seconds.
bool radioQuiet() { return loraState == L_IDLE; }

//================ PC COMMANDS ================//
Action actionFromName(const char *s) {
  if (!strcmp(s, "HOLD"))   return ACT_HOLD;
  if (!strcmp(s, "FOLLOW")) return ACT_FOLLOW;
  if (!strcmp(s, "GOTO1"))  return ACT_GOTO1;
  if (!strcmp(s, "GOTO2"))  return ACT_GOTO2;
  if (!strcmp(s, "SAVE1"))  return ACT_SAVE1;
  if (!strcmp(s, "SAVE2"))  return ACT_SAVE2;
  if (!strcmp(s, "RTL"))    return ACT_RTL;
  if (!strcmp(s, "ARM"))    return ACT_ARM;
  if (!strcmp(s, "DISARM")) return ACT_DISARM;
  if (!strcmp(s, "ARMTOGGLE")) return ACT_ARMTOGGLE;
  if (!strcmp(s, "HANDOVER_ON"))  return ACT_HANDOVER_ON;
  if (!strcmp(s, "HANDOVER_OFF")) return ACT_HANDOVER_OFF;
  return ACT_NONE;
}

bool validLatLon(double lat, double lon) {
  return lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180 && !(lat == 0 && lon == 0);
}

void sendHello() {
  pcSendf("$I,%s", FW_VERSION);
  sendPcPosition(0);
  sendPcPosition(1);
}

void handlePcLine(char *line) {
  unsigned long now = millis();
  lastPcRx = now;
  // strip CR / spaces at the end
  size_t L = strlen(line);
  while (L && (line[L - 1] == '\r' || line[L - 1] == ' ')) line[--L] = '\0';
  if (line[0] != '$' || L < 2) return;

  char *save = nullptr;
  char *type = strtok_r(line + 1, ",", &save);
  if (!type) return;
  char *a1 = strtok_r(nullptr, ",", &save);
  char *a2 = strtok_r(nullptr, ",", &save);
  char *a3 = strtok_r(nullptr, ",", &save);
  char *a4 = strtok_r(nullptr, ",", &save);

  switch (type[0]) {
    case 'K':                                     // keep-alive
      break;
    case 'H':                                     // hello request
      sendHello();
      break;
    case 'B':                                     // virtual button
      if (a1 && a2) {
        int n = atoi(a1);
        if (n >= 1 && n <= BTN_COUNT) btns[n - 1].virt = atoi(a2) != 0;
      }
      break;
    case 'A': {                                   // direct action
      if (!a1) break;
      Action act = actionFromName(a1);
      if (act == ACT_NONE) { pcSendf("$E,unknown action %s", a1); break; }
      pcSendf("$E,App: %s", a1);
      doAction(act);
      break;
    }
    case 'S':                                     // simulated GPS
      if (a1 && !strcmp(a1, "OFF")) {
        if (simActive) showMsg(2500, "SIM off - real GPS");
        simActive = false;
      } else if (a1 && a2) {
        double lat = strtod(a1, nullptr), lon = strtod(a2, nullptr);
        if (!validLatLon(lat, lon)) break;
        if (!simActive) showMsg(2500, "SIM position active");
        simActive = true;
        simLat = lat;  simLon = lon;
        simSpd = a3 ? (float)strtod(a3, nullptr) : 0.0f;
        simCrs = a4 ? (float)strtod(a4, nullptr) : -1.0f;
        if (simSpd < 0) simSpd = 0;
        simLastRx = now;
      }
      break;
    case 'W':                                     // set stored position
      if (a1 && a2 && a3) {
        int n = atoi(a1);
        double lat = strtod(a2, nullptr), lon = strtod(a3, nullptr);
        if ((n == 1 || n == 2) && validLatLon(lat, lon)) {
          savePosition(n - 1, lat, lon);
          showMsg(2500, "P%d set from app", n);
        }
      }
      break;
  }
}

void readPcInputs() {
  static char sBuf[160]; static size_t sLen = 0;
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') { sBuf[sLen] = '\0'; handlePcLine(sBuf); sLen = 0; }
    else if (sLen < sizeof(sBuf) - 1) sBuf[sLen++] = c;
    else sLen = 0;                                  // overflow → drop line
  }

  static char bBuf[160]; static size_t bLen = 0;
  while (true) {
    char c;
    bool got = false;
    portENTER_CRITICAL(&bleMux);
    if (bleTail != bleHead) { c = bleRing[bleTail]; bleTail = (bleTail + 1) % BLE_RING_SIZE; got = true; }
    portEXIT_CRITICAL(&bleMux);
    if (!got) break;
    if (c == '\n') { bBuf[bLen] = '\0'; handlePcLine(bBuf); bLen = 0; }
    else if (bLen < sizeof(bBuf) - 1) bBuf[bLen++] = c;
    else bLen = 0;
  }
}

//================ TELEMETRY TO PC (10 Hz) ================//
// Field order (the PC app uses the same list):
//  lq,link,rssi,snr, fix,sim,lat,lon,spd,crs,sats,cmp,
//  b_ok,fc,armed,mode,b_pos,b_lat,b_lon,b_fix,b_sats,b_spd,b_hdg,b_bat,thr,esp3,up_rssi,up_snr,
//  cmd,cmd_state,handover
void sendPcTelemetry(unsigned long now) {
  bool bOk  = boatFresh(now);
  bool bPos = boatPosOk(now);
  const char *cmdLabel = "-", *cmdState = "-";
  if (pend.active)                                { cmdLabel = pend.label; cmdState = pend.result; }
  else if (pend.finishedAt && now - pend.finishedAt < 3000) { cmdLabel = pend.label; cmdState = pend.result; }

  pcSendf("$T,%d,%d,%d,%d,%d,%d,%.7f,%.7f,%.2f,%.1f,%u,%.1f,"
          "%d,%d,%d,%d,%d,%.7f,%.7f,%u,%u,%.2f,%.1f,%.2f,%u,%d,%d,%d,%s,%s,%d",
          linkQualityPct(), getLinkStatus(now), lastRssi, lastSnr,
          me.fix ? 1 : 0, me.sim ? 1 : 0, me.fix ? me.lat : 0.0, me.fix ? me.lon : 0.0,
          me.spd, me.crs, me.sats, compassOk ? compassHdg : -1.0f,
          bOk ? 1 : 0, (bOk && (boat.flags & TMF_FC)) ? 1 : 0, (bOk && (boat.flags & TMF_ARMED)) ? 1 : 0,
          bOk ? boat.mode : 255, bPos ? 1 : 0,
          bPos ? boat.lat / 1e7 : 0.0, bPos ? boat.lon / 1e7 : 0.0,
          bOk ? boat.fixType : 0, bOk ? boat.sats : 0,
          bPos ? boat.spd / 100.0f : 0.0f,
          (bOk && boat.hdg != 0xFFFF) ? boat.hdg / 100.0f : -1.0f,
          (bOk && boat.batt != 0xFFFF) ? boat.batt / 100.0f : -1.0f,
          bOk ? boat.thr : 0, (bOk && (boat.flags & TMF_ESP3)) ? 1 : 0,
          bOk ? boat.rssi : 0, bOk ? boat.snr : 0,
          cmdLabel, cmdState,
          bOk ? ((boat.flags & TMF_HANDOVER) ? 1 : 0) : -1);
}

//================ TIMING ================//
unsigned long lastDisplayUpdate = 0;
unsigned long lastCompassUpdate = 0;
unsigned long lastPcTelemetry   = 0;
unsigned long lastPcSlow        = 0;
int displayPage = 0;

void displaydraw(unsigned long now);

void VextON()  { pinMode(Vext, OUTPUT); digitalWrite(Vext, LOW);  }
void VextOFF() { pinMode(Vext, OUTPUT); digitalWrite(Vext, HIGH); }

//================ SETUP ================//
void setup() {
  Serial.setTxBufferSize(2048);   // telemetry to the PC must never block the loop
  Serial.begin(115200);

  gpsSerial.begin(115200, SERIAL_8N1, 33, 34);
  Wire1.begin(48, 47);
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

  for (int i = 0; i < BTN_COUNT; i++)
    if (BTN_PINS[i] >= 0) pinMode(BTN_PINS[i], INPUT_PULLUP);
  pinMode(PRG_BTN_PIN, INPUT_PULLUP);

  VextON();
  delay(100);
  display.init();
  display.setFont(ArialMT_Plain_10);
  display.clear();
  display.drawString(0, 0,  "Boogie Remote");
  display.drawString(0, 14, FW_VERSION);
  display.drawString(0, 28, "Initialising...");
  display.display();

  // IST8310 library: setup(TwoWire *wire, Print *debugOutput)
  if (!ist8310.setup(&Wire1, &Serial)) Serial.println("IST8310 setup failed");
  ist8310.set_flip_x_y(false);
  ist8310.set_declination_offset_radians(0.0);

  // ---- LoRa ----
  RadioEvents.TxDone    = OnTxDone;
  RadioEvents.TxTimeout = OnTxTimeout;
  RadioEvents.RxDone    = OnRxDone;
  Radio.Init(&RadioEvents);
  Radio.SetChannel(RF_FREQUENCY);
  Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                    LORA_SPREADING_FACTOR, LORA_CODINGRATE,
                    LORA_PREAMBLE_LENGTH, LORA_FIX_LENGTH_PAYLOAD_ON,
                    true, 0, 0, LORA_IQ_INVERSION_ON, 3000);
  Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
                    LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH,
                    LORA_SYMBOL_TIMEOUT, LORA_FIX_LENGTH_PAYLOAD_ON,
                    0, true, 0, 0, LORA_IQ_INVERSION_ON, true);
  Radio.Rx(0);

  // ---- Stored positions ----
  loadPositions();

  // Random start for the command counter: a rebooted ESP1 never repeats ESP2's last number
  nextCmdSeq = (uint8_t)(esp_random() % 254) + 1;

  // ---- Bluetooth LE (Nordic UART service) ----
  BLEDevice::init(BLE_NAME);
  BLEDevice::setMTU(185);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCB());
  BLEService *svc = bleServer->createService(NUS_SERVICE_UUID);
  bleTx = svc->createCharacteristic(NUS_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  bleTx->addDescriptor(new BLE2902());
  BLECharacteristic *rx = svc->createCharacteristic(
      NUS_RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCB());
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(NUS_SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();

  sendHello();
}

//================ LOOP ================//
void loop() {
  unsigned long now = millis();

  serviceLoRa(now, false);                 // handle TX-done / reply as early as possible
  while (gpsSerial.available() > 0) gps.encode(gpsSerial.read());

  updateMyPosition(now);
  readPcInputs();
  updateButtons(now);
  checkPendingTimeouts(now);

  // PRG button → next display page
  static bool prgWas = false;
  static unsigned long prgChange = 0;
  bool prg = digitalRead(PRG_BTN_PIN) == LOW;
  if (prg != prgWas && now - prgChange > 50) {
    prgChange = now;
    prgWas = prg;
    if (prg) displayPage = (displayPage + 1) % 2;
  }

  // ---- slow work: only while the radio is idle (see radioQuiet) ----
  if (radioQuiet()) {
    if (bleJustDisconnected) {
      bleJustDisconnected = false;
      for (int i = 0; i < BTN_COUNT; i++) btns[i].virt = false;   // never leave a button "pressed"
      BLEDevice::startAdvertising();
    }
    if (now - lastCompassUpdate >= 250) {
      lastCompassUpdate = now;
      compassOk = ist8310.update();
      if (compassOk) compassHdg = ist8310.get_heading_degrees();
    }
    if (now - lastPcTelemetry >= 100) {
      lastPcTelemetry = now;
      sendPcTelemetry(now);
    }
    if (now - lastPcSlow >= 3000) {
      lastPcSlow = now;
      sendHello();
    }
    if (now - lastDisplayUpdate >= 100) {
      lastDisplayUpdate = now;
      displaydraw(now);
    }
  }

  serviceLoRa(millis(), true);             // send the next packet when it is due
}

//================ DISPLAY ================//
void drawSignalBars(int x, int y, int rssi) {
  int bars = 0;
  if (rssi > -95) bars = 1;
  if (rssi > -80) bars = 2;
  if (rssi > -65) bars = 3;
  for (int i = 0; i < 3; i++) {
    int h  = (i + 1) * 3;
    int bx = x + i * 5;
    int by = y + 9 - h;
    if (i < bars) display.fillRect(bx, by, 3, h);
    else          display.drawRect(bx, by, 3, h);
  }
}

void drawLR(int y, const String &left, const String &right) {
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.drawString(0, y, left);
  if (right.length()) {
    display.setTextAlignment(TEXT_ALIGN_RIGHT);
    display.drawString(128, y, right);
    display.setTextAlignment(TEXT_ALIGN_LEFT);
  }
}

// Bottom line: pending command > hint > message > link info
void drawBottomLine(unsigned long now) {
  const char *hint = holdHint(now);
  int link = getLinkStatus(now);
  bool blinkOn = (now / 400) % 2 == 0;
  if (pend.active) {
    drawLR(52, String("> ") + pend.label + (pend.delivered ? " ..." : " ?"), "");
  } else if (hint) {
    drawLR(52, hint, "");
  } else if (now < msgUntil) {
    drawLR(52, msgText, "");
  } else if (link == 0) {
    drawLR(52, "\x6f Searching boat...", "");
  } else if (link == 2) {
    if (blinkOn) drawLR(52, "\x6f Link Lost!", "");
  } else {
    drawLR(52, "LQ " + String(linkQualityPct()) + "%", String(lastRssi) + "dBm SNR" + String(lastSnr));
  }
}

void drawTopRight(unsigned long now) {
  if (getLinkStatus(now) == 1) drawSignalBars(113, 1, lastRssi);
  if (me.sim) {
    display.setTextAlignment(TEXT_ALIGN_RIGHT);
    display.drawString(110, 0, "SIM");
    display.setTextAlignment(TEXT_ALIGN_LEFT);
  }
}

void drawMainPage(unsigned long now) {
  bool bOk = boatFresh(now), fc = boatFcOk(now), pos = boatPosOk(now);

  // Row 0: boat mode + arm state
  String top;
  if (!bOk)     top = "NO LINK";
  else if (!fc) top = "NO FC";
  else          top = String(roverModeName(boat.mode)) + ((boat.flags & TMF_ARMED) ? " ARMED" : " disarmed");
  drawLR(0, top, "");
  drawTopRight(now);

  // Row 1: speed
  if (pos) {
    float v = boat.spd / 100.0f;
    drawLR(13, "Spd " + String(v, 1) + " m/s", String(v * 3.6f, 1) + " km/h");
  } else {
    drawLR(13, "Spd --", "");
  }

  // Row 2: battery + heading
  String bat = (bOk && boat.batt != 0xFFFF) ? "Bat " + String(boat.batt / 100.0f, 2) + "V" : String("Bat --.--V");
  String hdg = (bOk && boat.hdg != 0xFFFF) ? "Hdg " + String(boat.hdg / 100) + "\xb0" : String("Hdg --");
  drawLR(26, bat, hdg);

  // Row 3: boat distance/bearing from me + my GPS state
  String where;
  if (pos && me.fix) {
    float d, b;
    distBearing(me.lat, me.lon, boat.lat / 1e7, boat.lon / 1e7, d, b);
    where = "Boat " + (d < 1000 ? String((int)d) + "m " : String(d / 1000.0f, 2) + "km ") + String((int)b) + "\xb0";
  } else if (bOk && !pos) {
    where = "Boat: no GPS";
  } else {
    where = "Boat --";
  }
  String mine = me.sim ? "SIM" : (me.fix ? String(me.sats) + " sat" : "no GPS");
  drawLR(39, where, mine);

  drawBottomLine(now);
}

void drawGpsPage(unsigned long now) {
  bool bOk = boatFresh(now), pos = boatPosOk(now);

  String meState = me.sim ? "Me SIM" : (me.fix ? "Me " + String(me.sats) + " sat" : "Me no fix (" + String(me.sats) + ")");
  String thr = (bOk && (boat.flags & TMF_ESP3)) ? "Thr " + String(boat.thr) + "%" : String("E3 --");
  drawLR(0, meState, thr);

  drawLR(13, me.fix ? "M " + String(me.lat, 6) + " " + String(me.lon, 6) : String("M --"), "");
  drawLR(26, pos ? "B " + String(boat.lat / 1e7, 6) + " " + String(boat.lon / 1e7, 6) : String("B --"), "");

  String p[2];
  for (int i = 0; i < 2; i++) {
    if (!stored[i].valid)  p[i] = "P" + String(i + 1) + " --";
    else if (!me.fix)      p[i] = "P" + String(i + 1) + " set";
    else {
      float d, b;
      distBearing(me.lat, me.lon, stored[i].lat / 1e7, stored[i].lon / 1e7, d, b);
      p[i] = "P" + String(i + 1) + " " + (d < 1000 ? String((int)d) + "m" : String(d / 1000.0f, 1) + "km");
    }
  }
  drawLR(39, p[0], p[1]);

  drawBottomLine(now);
}

void displaydraw(unsigned long now) {
  display.clear();
  display.setFont(ArialMT_Plain_10);
  if (displayPage == 0) drawMainPage(now);
  else                  drawGpsPage(now);
  display.display();
}
