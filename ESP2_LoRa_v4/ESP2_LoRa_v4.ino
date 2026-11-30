/*
 * ESP2_LoRa_v4.ino
 *
 * ESP2 — Bridge node on the boat: LoRa (ESP1) + ESP-NOW (ESP3) + MAVLink (ArduPilot FC)
 *
 * v4 changes (vs v3):
 *   - New binary LoRa protocol with ESP1 v2 (ping-pong, ~10 Hz):
 *       ESP1 → ESP2 : ESP1 GPS position/speed + remote command (HOLD/FOLLOW/GOTO/RTL/ARM/DISARM)
 *       ESP2 → ESP1 : boat telemetry (mode, armed, position, speed, heading, battery, pedal)
 *                     + command acknowledgement + FC warnings (e.g. "PreArm: ...")
 *     ESP2 only ever transmits as an answer to an ESP1 packet → no LoRa collisions.
 *   - Remote commands are executed on the FC:
 *       HOLD / FOLLOW / RTL  → MAV_CMD_DO_SET_MODE (retried until the heartbeat shows the mode)
 *       GOTO lat,lon         → MAV_CMD_DO_REPOSITION (switches to GUIDED and drives there;
 *                              a boat loiters at the destination)
 *       ARM / DISARM         → MAV_CMD_COMPONENT_ARM_DISARM (ARM refused while the pedal is pressed)
 *   - Follow-me: every new ESP1 GPS fix is forwarded to the FC as GLOBAL_POSITION_INT from
 *     system id FOLLOW_TARGET_SYSID → FC FOLLOW mode follows ESP1.
 *   - Boat position/speed/heading/GPS are requested from the FC (SET_MESSAGE_INTERVAL).
 *
 * UNCHANGED (ESP3 keeps working exactly as before — ESP3 sketch is NOT modified):
 *   ESP-NOW RX {throttle, esp3Bat}, ESP-NOW TX {boatBattery}, pedal → RC throttle override,
 *   pedal double-tap ARM/DISARM, pedal press → MANUAL, throttle failsafe.
 *   Channel 14 is always set by ESP2: 1360 while armed, 1000 while disarmed (ARMED_FIXED_*).
 *   A pedal press still switches to MANUAL, so the rider can always take over from
 *   FOLLOW / GOTO / RTL / HOLD by pressing the pedal.
 *
 * MAVLink library: "MAVLink" by Oleg Kalachev (Arduino Library Manager → search "MAVLink")
 *   https://github.com/okalachev/mavlink-arduino
 *
 * ─────────────────────────── WIRING (Heltec WiFi LoRa 32 V3) — unchanged ──────────────
 *   ESP2 GPIO 4 (RX)  ←  FC T3  (UART3 TX, HD VTX connector)
 *   ESP2 GPIO 5 (TX)  →  FC R3  (UART3 RX, HD VTX connector)
 *   ESP2 GND          —  FC GND          (common ground is mandatory)
 *   !! The HD VTX connector also carries 9V/12V VTX power — never connect it to the ESP32 !!
 *
 * ─────────────────────────── ARDUPILOT PARAMETERS ─────────────────────────────────────
 *   Already correct in boogie_params_ESP2.params:
 *     SERIAL3_PROTOCOL = 2   (MAVLink2)
 *     SERIAL3_BAUD     = 115 (= 115200 baud, matches FC_BAUD below)
 *     OSD_TYPE2        = 0
 *     MAV_GCS_SYSID    = 255 (RC override is only accepted from this system id)
 *     RC_OVERRIDE_TIME = 1, RC_OPTIONS bit 1 off
 *   NEW for follow-me (then reboot the FC):
 *     FOLL_ENABLE = 1
 *     FOLL_SYSID  = 254      (= FOLLOW_TARGET_SYSID below)
 *     FOLL_OFS_X/Y/Z = 0     (0 = keep the offset the boat has when FOLLOW is entered)
 *     FOLL_DIST_MAX  = 100   (default; boat gives up following beyond this distance)
 *
 * ─────────────────────────── THROTTLE MAPPING — unchanged ─────────────────────────────
 *   Rover / boat : 0 % → RCx_TRIM (= stop),  100 % → RCx_MAX   (never reverse)
 *   Other types  : 0 % → RCx_MIN,            100 % → RCx_MAX
 *
 * Display layout (128x64, ArialMT_Plain_10):
 * ┌────────────────────────────────┐
 * │ GOTO ok          * FOLLOW ARM  │  y=0   last remote command + FC mode/arm
 * │ 47.376888 / 8.541694      S    │  y=14  ESP1 GPS (S = simulated by the PC app)
 * │ Thr:XX% >1700     E3:X.XXV     │  y=26  throttle (+ PWM sent to FC) + ESP3 battery
 * │ ────────────────────────────── │  y=38
 * │ Bat:XX.XXV         RSSI:-87    │  y=41  boat battery (from FC) + LoRa RSSI
 * │ ● Connected  [|||]             │  y=52  LoRa link status
 * └────────────────────────────────┘
 */

#include "LoRaWan_APP.h"
#include <Wire.h>
#include "HT_SSD1306Wire.h"
#include <esp_now.h>
#include <WiFi.h>
#include <math.h>
#include <Preferences.h>
#include <MAVLink.h>   // Oleg Kalachev's MAVLink v2 library (common dialect)

//================ HARDWARE ================//
static SSD1306Wire display(0x3c, 500000, SDA_OLED, SCL_OLED,
                            GEOMETRY_128_64, RST_OLED);

void VextON()  { pinMode(Vext, OUTPUT); digitalWrite(Vext, LOW);  }
void VextOFF() { pinMode(Vext, OUTPUT); digitalWrite(Vext, HIGH); }

//================ FLIGHT CONTROLLER (MAVLink) CONFIG ================//
#define FC_RX_PIN        4        // ESP2 RX  ← FC T3
#define FC_TX_PIN        5        // ESP2 TX  → FC R3
#define FC_BAUD          115200   // must match SERIAL3_BAUD (115)

#define GCS_SYSID        255      // must equal MAV_GCS_SYSID on the FC
#define GCS_COMPID       MAV_COMP_ID_MISSIONPLANNER   // 190

#define FOLLOW_TARGET_SYSID   254               // must equal FOLL_SYSID on the FC
#define FOLLOW_TARGET_COMPID  MAV_COMP_ID_USER1

// Matched to boogie_params: RCMAP_THROTTLE = 3, RCMAP_ROLL = 4 (steering on ch4),
// ELRS receiver on SERIAL6 steers (ch4), arms (RC5_OPTION 153) and sets mode (ch6).
// ESP2 only takes over the THROTTLE channel.
#define THR_CH           3        // throttle input channel (RCMAP_THROTTLE)
#define STEER_CH         4        // steering input channel (RCMAP_ROLL)
#define CENTER_STEERING  false    // false: ELRS receiver keeps steering control
                                  // true : ESP2 holds steering at RCx_TRIM (boat without RC receiver)

// ESP2 always sets this channel, independent of the GX12:
#define ARMED_FIXED_CH     14     // channel number (9..16)
#define ARMED_FIXED_PWM    1360   // value while the FC is armed
#define DISARMED_FIXED_PWM 1000   // value while the FC is disarmed

#define AUTO_ARM         false    // false: arm with the ch5 switch / pedal gesture / ESP1
                                  // true : ESP2 arms automatically, ONLY while the pedal is released
#define ARM_MAX_THR_PCT  3.0f     // pedal must be below this % to arm (auto-arm and ESP1 ARM)
#define ARM_RETRY_MS     3000

// ---- Pedal double-tap → ARM (when disarmed) / DISARM (when armed) ----
#define PEDAL_ARM_GESTURE true
#define TAP_HIGH_PCT      20.0f   // pedal must go above this ...
#define TAP_LOW_PCT        5.0f   // ... and come back below this
#define TAP_MAX_MS          400   // max. length of one tap
#define TAP_GAP_MAX_MS      600   // max. pause between the two taps
#define GESTURE_COOLDOWN_MS 1500  // ignore taps right after a gesture

#define RC_OVERRIDE_INTERVAL_MS  50    // 20 Hz throttle updates to the FC
#define THR_FAILSAFE_MS          500   // no ESP3 packet for this long → throttle 0 %

// Throttle hand-over between pedal (ESP3) and the RC transmitter (GX12):
//   true : ESP2 only overrides the throttle channel while the pedal is pressed (> PEDAL_OWN_PCT).
//          Pedal released or ESP3 off → override released → the GX12 throttle stick works.
//          !! The GX12 must then be ON: with no RC signal and the pedal released, the FC
//          !! sees an RC failsafe and does FS_ACTION (yours: RTL).
//   false: v3 behaviour — ESP2 always owns the throttle (GX12 throttle stick ignored).
#define RC_THROTTLE_HANDOVER     true   // default; can be changed from the PC app (saved in flash)
#define PEDAL_OWN_PCT            2.0f

#define AUTO_MANUAL      true     // pedal pressed above AUTO_MANUAL_PCT → switch FC to MANUAL
#define AUTO_MANUAL_PCT  2.0f
#define AUTO_MANUAL_RETRY_MS 500
#define FC_TIMEOUT_MS            3000  // no FC heartbeat for this long → FC lost
#define GCS_HEARTBEAT_MS         1000
#define BATT_STALE_MS            3000  // no SYS_STATUS for this long → battery unknown
#define POS_STALE_MS             2000  // no GLOBAL_POSITION_INT / GPS_RAW_INT for this long → unknown

#define REMOTE_CMD_TIMEOUT_MS    5000  // an ESP1 command that hasn't succeeded by then → TIMEOUT
#define ESP1_FIX_STALE_MS        2000  // ESP1 position older than this → not usable for FOLLOW

// ArduRover mode numbers (custom_mode)
#define MODE_MANUAL  0
#define MODE_HOLD    4
#define MODE_FOLLOW  6
#define MODE_RTL     11
#define MODE_GUIDED  15

HardwareSerial FCSerial(1);

//================ LORA CONFIG (must match ESP1) ================//
// 250 kHz bandwidth: one ESP1→ESP2→ESP1 exchange takes ~60 ms of airtime, so 10 Hz fits.
// (125 kHz gives a little more range but needs ~115 ms per exchange → only ~5 Hz;
//  then set LINK_PERIOD_MS = 200 in ESP1 as well.)
#define RF_FREQUENCY                868300000   // 868.3 MHz (EU 868.0–868.6 MHz sub-band); must match ESP1/ESP2
#define TX_OUTPUT_POWER             5
#define LORA_BANDWIDTH              1      // 0: 125 kHz, 1: 250 kHz, 2: 500 kHz
#define LORA_SPREADING_FACTOR       7
#define LORA_CODINGRATE             1
#define LORA_PREAMBLE_LENGTH        8
#define LORA_SYMBOL_TIMEOUT         0
#define LORA_FIX_LENGTH_PAYLOAD_ON  false
#define LORA_IQ_INVERSION_ON        false
#define BUFFER_SIZE                 64

//================ ESP1 <-> ESP2 RADIO PROTOCOL (identical copy in ESP1!) ================//
#define PKT_UP_MAGIC     0xA7   // ESP1 → ESP2
#define PKT_TELEM_MAGIC  0xB7   // ESP2 → ESP1 telemetry
#define PKT_TEXT_MAGIC   0xC7   // ESP2 → ESP1 text message

enum : uint8_t { CMD_NONE = 0, CMD_HOLD, CMD_FOLLOW, CMD_GOTO, CMD_RTL, CMD_ARM, CMD_DISARM,
                 CMD_HANDOVER_ON, CMD_HANDOVER_OFF };   // ESP2 setting RC throttle hand-over
enum : uint8_t { ACK_NONE = 0, ACK_RUNNING, ACK_OK, ACK_FAILED, ACK_TIMEOUT };

#define UPF_FIX   0x01   // ESP1 has a valid position
#define UPF_SIM   0x02   // position is simulated by the PC app

typedef struct __attribute__((packed)) {
  uint8_t  magic;      // PKT_UP_MAGIC
  uint8_t  seq;        // packet counter (echoed in the reply)
  uint8_t  flags;      // UPF_*
  uint8_t  fixSeq;     // increments with every new GPS fix
  int32_t  lat;        // deg * 1e7
  int32_t  lon;        // deg * 1e7
  uint16_t spd;        // ground speed cm/s
  uint16_t hdg;        // course (moving) or compass heading, centi-deg; 0xFFFF = unknown
  uint8_t  cmdSeq;     // command number (1..255), repeated until acknowledged
  uint8_t  cmd;        // CMD_*  (CMD_NONE = no command pending)
} UpPkt_t;             // 18 bytes

typedef struct __attribute__((packed)) {
  UpPkt_t  b;
  int32_t  tLat;       // GOTO target, deg * 1e7
  int32_t  tLon;
} UpGotoPkt_t;         // 26 bytes (only when cmd == CMD_GOTO)

#define TMF_FC     0x01  // FC heartbeat present
#define TMF_ARMED  0x02
#define TMF_POS    0x04  // boat lat/lon valid
#define TMF_ESP3   0x08  // ESP3 (pedal) connected
#define TMF_HANDOVER 0x10  // ESP2: GX12 gets the throttle while the pedal is released

typedef struct __attribute__((packed)) {
  uint8_t  magic;      // PKT_TELEM_MAGIC
  uint8_t  seq;        // = seq of the ESP1 packet we answer
  uint8_t  flags;      // TMF_*
  uint8_t  mode;       // ArduRover custom mode, 255 = unknown
  int32_t  lat;        // deg * 1e7
  int32_t  lon;
  uint16_t spd;        // cm/s
  uint16_t hdg;        // centi-deg, 0xFFFF = unknown
  uint16_t batt;       // 10 mV units, 0xFFFF = unknown
  uint8_t  fixType;    // GPS_FIX_TYPE (0 = no GPS, 3 = 3D ...)
  uint8_t  sats;
  uint8_t  thr;        // pedal %
  uint8_t  ackSeq;     // cmdSeq of the last command received
  uint8_t  ackState;   // ACK_*
  int8_t   rssi;       // RSSI of ESP1's packet at ESP2 (dBm)
  int8_t   snr;
} TelemPkt_t;          // 25 bytes

typedef struct __attribute__((packed)) {
  uint8_t  magic;      // PKT_TEXT_MAGIC
  uint8_t  seq;
  uint8_t  severity;   // MAV_SEVERITY_*
  char     text[50];   // not 0-terminated, length = packet size - 3
} TextPkt_t;

static_assert(sizeof(UpPkt_t) == 18,     "UpPkt_t size");
static_assert(sizeof(UpGotoPkt_t) == 26, "UpGotoPkt_t size");
static_assert(sizeof(TelemPkt_t) == 25,  "TelemPkt_t size");
//=========================================================================================//

char txpacket[BUFFER_SIZE];
bool lora_idle = true;
static RadioEvents_t RadioEvents;

//================ LINK STATUS (LoRa <-> ESP1) ================//
#define LINK_TIMEOUT_MS 1500
#define LINK_NEVER 0
#define LINK_OK    1
#define LINK_LOST  2

unsigned long lastRxTime = 0;
bool everReceived        = false;
int  lastRssi            = 0;
int  lastSnr             = 0;

int getLinkStatus(unsigned long now) {
  if (!everReceived)                      return LINK_NEVER;
  if (now - lastRxTime < LINK_TIMEOUT_MS) return LINK_OK;
  return LINK_LOST;
}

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

//================ ESP-NOW CONFIG (unchanged — must match ESP3) ================//
uint8_t esp3Mac[] = { 0x10, 0xBD, 0xA3, 0x9E, 0xFD, 0x14 };

typedef struct {
  float throttle;   // 0.0–100.0 %
  float esp3Bat;    // ESP3 local 2S LiPo voltage (V)
} ESP3toESP2_t;

typedef struct {
  float boatBattery; // main boat battery voltage (V), -1 = unknown
} ESP2toESP3_t;

ESP3toESP2_t  esp3Data       = { -1.0f, -1.0f };
ESP2toESP3_t  outData        = {  0.0f };
volatile unsigned long lastESP3RxTime = 0;
volatile bool esp3EverRx     = false;
#define ESP3_TIMEOUT_MS 2000

void onESPNowReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == sizeof(ESP3toESP2_t)) {
    memcpy(&esp3Data, data, sizeof(esp3Data));
    esp3EverRx     = true;
    lastESP3RxTime = millis();
  }
}

//================ FC STATE ================//
uint8_t  fcSysid        = 0;
uint8_t  fcCompid       = MAV_COMP_ID_AUTOPILOT1;
bool     fcEverSeen     = false;
unsigned long lastFcHeartbeat = 0;
bool     fcArmed        = false;
uint8_t  fcMavType      = 0;
uint32_t fcCustomMode   = 0;

float    fcBatteryV     = -1.0f;
unsigned long lastBattRx = 0;

// Boat position from the FC
int32_t  boatLat = 0, boatLon = 0;
int16_t  boatVx = 0, boatVy = 0;        // cm/s north / east
uint16_t boatHdg = UINT16_MAX;          // centi-deg
unsigned long lastPosRx = 0;
uint8_t  gpsFixType = 0, gpsSats = 0;
unsigned long lastGpsRx = 0;

enum { P_THR_MIN, P_THR_TRIM, P_THR_MAX, P_STEER_TRIM, P_COUNT };
char     paramNames[P_COUNT][17];
float    paramValues[P_COUNT];
bool     paramGot[P_COUNT] = { false, false, false, false };

float    currentThrottlePct = 0.0f;
uint16_t currentThrottlePwm = 0;
char     lastStatusText[51] = "";

bool rcHandover = RC_THROTTLE_HANDOVER;   // runtime value (PC app → ESP1 → LoRa), stored in NVS
Preferences prefs;

// Pedal state shared with the remote command executor
bool          manualPending   = false;   // pedal → MANUAL request in progress
unsigned long armPendingUntil = 0;       // pedal double-tap → ARM waiting for 0 %

bool fcConnected(unsigned long now) {
  return fcEverSeen && (now - lastFcHeartbeat < FC_TIMEOUT_MS);
}

bool paramsReady() {
  for (int i = 0; i < P_COUNT; i++) {
    if (i == P_STEER_TRIM && !CENTER_STEERING) continue;
    if (!paramGot[i]) return false;
  }
  return true;
}

bool vehicleIsRoverOrBoat() {
  return fcMavType == MAV_TYPE_GROUND_ROVER || fcMavType == MAV_TYPE_SURFACE_BOAT;
}

bool boatPosValid(unsigned long now) {
  return lastPosRx != 0 && now - lastPosRx < POS_STALE_MS && !(boatLat == 0 && boatLon == 0);
}

const char *roverModeName(uint32_t m) {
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

//================ ESP1 STATE (from LoRa) ================//
bool     esp1Fix = false, esp1Sim = false;
int32_t  esp1Lat = 0, esp1Lon = 0;
unsigned long esp1FixTime = 0;      // last uplink with a valid fix
uint8_t  esp1LastFixSeq = 0;
bool     esp1FixSeqValid = false;

bool esp1FixFresh(unsigned long now) {
  return esp1Fix && esp1FixTime != 0 && now - esp1FixTime < ESP1_FIX_STALE_MS;
}

UpGotoPkt_t rxUp;              // last packet received from ESP1
uint8_t     rxUpLen = 0;
bool        uplinkPending = false;
unsigned long uplinkRxAt = 0;
#define REPLY_GUARD_MS 4       // give ESP1 time to switch from TX to RX before we answer

//================ TEXT QUEUE (FC warnings + ESP2 messages → ESP1) ================//
#define TEXTQ_LEN 4
struct { uint8_t sev; char txt[50]; } textQ[TEXTQ_LEN];
uint8_t textQHead = 0, textQCount = 0;

void queueText(uint8_t sev, const char *s) {
  uint8_t idx;
  if (textQCount == TEXTQ_LEN) {               // full → drop the oldest
    textQHead = (textQHead + 1) % TEXTQ_LEN;
    textQCount--;
  }
  idx = (textQHead + textQCount) % TEXTQ_LEN;
  textQ[idx].sev = sev;
  strncpy(textQ[idx].txt, s, sizeof(textQ[idx].txt));
  textQCount++;
}

//================ MAVLINK SEND HELPERS ================//
void mavSend(mavlink_message_t &msg) {
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  FCSerial.write(buf, len);
}

void mavSendGcsHeartbeat() {
  mavlink_message_t msg;
  mavlink_msg_heartbeat_pack(GCS_SYSID, GCS_COMPID, &msg,
                             MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
  mavSend(msg);
}

void mavRequestInterval(uint32_t msgId, float intervalUs) {
  mavlink_message_t msg;
  mavlink_msg_command_long_pack(GCS_SYSID, GCS_COMPID, &msg, fcSysid, fcCompid,
                                MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                (float)msgId, intervalUs, 0, 0, 0, 0, 0);
  mavSend(msg);
}

void mavRequestStreams() {
  mavRequestInterval(MAVLINK_MSG_ID_SYS_STATUS,          500000.0f);  // battery, 2 Hz
  mavRequestInterval(MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 100000.0f);  // position/speed, 10 Hz
  mavRequestInterval(MAVLINK_MSG_ID_GPS_RAW_INT,         500000.0f);  // fix + sats, 2 Hz
}

void mavRequestParam(const char *name) {
  mavlink_message_t msg;
  mavlink_msg_param_request_read_pack(GCS_SYSID, GCS_COMPID, &msg, fcSysid, fcCompid,
                                      name, -1);
  mavSend(msg);
}

void mavSetMode(uint32_t mode) {
  // MAV_CMD_DO_SET_MODE: param1 = custom mode enabled, param2 = custom mode number
  mavlink_message_t msg;
  mavlink_msg_command_long_pack(GCS_SYSID, GCS_COMPID, &msg, fcSysid, fcCompid,
                                MAV_CMD_DO_SET_MODE, 0,
                                (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, (float)mode,
                                0, 0, 0, 0, 0);
  mavSend(msg);
}

void mavSetModeManual() { mavSetMode(MODE_MANUAL); }

void mavArmDisarm(bool arm) {
  mavlink_message_t msg;
  mavlink_msg_command_long_pack(GCS_SYSID, GCS_COMPID, &msg, fcSysid, fcCompid,
                                MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                arm ? 1.0f : 0.0f, 0, 0, 0, 0, 0, 0);   // no force
  mavSend(msg);
}

void mavArm() { mavArmDisarm(true); }

void mavReposition(int32_t lat, int32_t lon) {
  // MAV_CMD_DO_REPOSITION (COMMAND_INT): switch to GUIDED if needed and drive to lat/lon.
  // param1 = speed (-1 = default WP_SPEED), param2 = flags (change mode), param4 = yaw (ignored by Rover)
  mavlink_message_t msg;
  mavlink_msg_command_int_pack(GCS_SYSID, GCS_COMPID, &msg, fcSysid, fcCompid,
                               MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_CMD_DO_REPOSITION, 0, 0,
                               -1.0f, (float)MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0.0f, NAN,
                               lat, lon, 0.0f);
  mavSend(msg);
}

// Forward ESP1's position as a "lead vehicle" for FOLLOW mode
void mavSendFollowTarget(int32_t lat, int32_t lon, uint16_t spdCms, uint16_t hdgCdeg) {
  int16_t vx = 0, vy = 0;
  if (hdgCdeg <= 36000 && spdCms >= 30) {
    float c = hdgCdeg * 0.01f * DEG_TO_RAD;
    vx = (int16_t)(spdCms * cosf(c));
    vy = (int16_t)(spdCms * sinf(c));
  }
  mavlink_message_t msg;
  mavlink_msg_global_position_int_pack(FOLLOW_TARGET_SYSID, FOLLOW_TARGET_COMPID, &msg,
                                       millis(), lat, lon, 0, 0, vx, vy, 0,
                                       hdgCdeg <= 36000 ? hdgCdeg : UINT16_MAX);
  mavSend(msg);
}

// thrPwm:   PWM, 0 = release to RC receiver, UINT16_MAX = leave untouched
// fixedPwm: value for ARMED_FIXED_CH (ch9..16): PWM, UINT16_MAX-1 = release, UINT16_MAX = untouched
void mavSendRcOverride(uint16_t thrPwm, uint16_t steerPwm, uint16_t fixedPwm) {
  uint16_t ch[18];
  for (int i = 0; i < 18; i++) ch[i] = UINT16_MAX;   // UINT16_MAX = "ignore this channel"
  ch[THR_CH - 1] = thrPwm;
  if (CENTER_STEERING && thrPwm != UINT16_MAX) ch[STEER_CH - 1] = steerPwm;
  ch[ARMED_FIXED_CH - 1] = fixedPwm;

  mavlink_message_t msg;
  mavlink_msg_rc_channels_override_pack(GCS_SYSID, GCS_COMPID, &msg, fcSysid, fcCompid,
      ch[0], ch[1], ch[2],  ch[3],  ch[4],  ch[5],  ch[6],  ch[7],  ch[8],
      ch[9], ch[10], ch[11], ch[12], ch[13], ch[14], ch[15], ch[16], ch[17]);
  mavSend(msg);
}

uint16_t throttleToPwm(float pct) {
  if (pct < 0.0f)   pct = 0.0f;
  if (pct > 100.0f) pct = 100.0f;
  float zero = vehicleIsRoverOrBoat() ? paramValues[P_THR_TRIM]
                                      : paramValues[P_THR_MIN];
  float full = paramValues[P_THR_MAX];
  return (uint16_t)(zero + (full - zero) * pct / 100.0f + 0.5f);
}

//================ REMOTE COMMANDS FROM ESP1 ================//
struct {
  uint8_t  seq   = 0;        // cmdSeq of the command being / last executed (0 = none yet)
  uint8_t  cmd   = CMD_NONE;
  uint8_t  state = ACK_NONE;
  int32_t  lat = 0, lon = 0;
  unsigned long start = 0, lastTx = 0;
} rcmd;
int16_t lastRxCmdSeq = -1;   // de-duplicates the repeated command in ESP1's packets

const char *cmdName(uint8_t c) {
  switch (c) {
    case CMD_HOLD:   return "HOLD";
    case CMD_FOLLOW: return "FOLLOW";
    case CMD_GOTO:   return "GOTO";
    case CMD_RTL:    return "RTL";
    case CMD_ARM:    return "ARM";
    case CMD_DISARM: return "DISARM";
    case CMD_HANDOVER_ON:  return "RC-THR ON";
    case CMD_HANDOVER_OFF: return "RC-THR OFF";
    default:         return "-";
  }
}

int32_t cmdTargetMode(uint8_t c) {
  switch (c) {
    case CMD_HOLD:   return MODE_HOLD;
    case CMD_FOLLOW: return MODE_FOLLOW;
    case CMD_RTL:    return MODE_RTL;
    default:         return -1;
  }
}

void remoteCmdFinish(uint8_t state, const char *reason) {
  rcmd.state = state;
  const char *st = state == ACK_OK ? "OK" : state == ACK_TIMEOUT ? "TIMEOUT" : "FAILED";
  Serial.printf("Remote %s #%u → %s%s%s\n", cmdName(rcmd.cmd), rcmd.seq, st,
                reason ? ": " : "", reason ? reason : "");
  if (reason) {
    char t[50];
    snprintf(t, sizeof(t), "%s: %s", cmdName(rcmd.cmd), reason);
    queueText(MAV_SEVERITY_WARNING, t);
  }
}

void remoteCmdStart(uint8_t seq, uint8_t cmd, int32_t lat, int32_t lon, unsigned long now) {
  rcmd.seq = seq;  rcmd.cmd = cmd;  rcmd.lat = lat;  rcmd.lon = lon;
  rcmd.start = now; rcmd.lastTx = 0; rcmd.state = ACK_RUNNING;
  Serial.printf("Remote command #%u: %s\n", seq, cmdName(cmd));

  // Settings: no FC needed, applied immediately and stored in flash
  if (cmd == CMD_HANDOVER_ON || cmd == CMD_HANDOVER_OFF) {
    rcHandover = (cmd == CMD_HANDOVER_ON);
    prefs.begin("esp2", false);
    prefs.putBool("handover", rcHandover);
    prefs.end();
    remoteCmdFinish(ACK_OK, nullptr);
    return;
  }

  // An ESP1 command overrides unfinished pedal requests
  manualPending   = false;
  armPendingUntil = 0;

  if (!fcConnected(now)) { remoteCmdFinish(ACK_FAILED, "no FC"); return; }
  switch (cmd) {
    case CMD_HOLD:
    case CMD_RTL:
      break;
    case CMD_FOLLOW:
      if (!esp1FixFresh(now)) { remoteCmdFinish(ACK_FAILED, "ESP1 has no GPS"); return; }
      break;
    case CMD_GOTO:
      if (lat == 0 && lon == 0) { remoteCmdFinish(ACK_FAILED, "bad target"); return; }
      break;
    case CMD_ARM:
      if (fcArmed) { remoteCmdFinish(ACK_OK, nullptr); return; }
      if (currentThrottlePct > ARM_MAX_THR_PCT) { remoteCmdFinish(ACK_FAILED, "release pedal"); return; }
      break;
    case CMD_DISARM:
      if (!fcArmed) { remoteCmdFinish(ACK_OK, nullptr); return; }
      break;
    default:
      remoteCmdFinish(ACK_FAILED, "unknown"); return;
  }
}

void remoteCmdRun(unsigned long now) {
  if (rcmd.state != ACK_RUNNING) return;
  if (!fcConnected(now)) { remoteCmdFinish(ACK_FAILED, "FC lost"); return; }
  if (now - rcmd.start > REMOTE_CMD_TIMEOUT_MS) { remoteCmdFinish(ACK_TIMEOUT, "no response"); return; }

  int32_t m = cmdTargetMode(rcmd.cmd);
  switch (rcmd.cmd) {
    case CMD_HOLD:
    case CMD_FOLLOW:
    case CMD_RTL:
      if ((int32_t)fcCustomMode == m) { remoteCmdFinish(ACK_OK, nullptr); return; }
      if (rcmd.lastTx == 0 || now - rcmd.lastTx >= 500) {
        rcmd.lastTx = now;
        mavSetMode((uint32_t)m);
      }
      break;
    case CMD_GOTO:   // finished by the COMMAND_ACK of DO_REPOSITION
      if (rcmd.lastTx == 0 || now - rcmd.lastTx >= 1000) {
        rcmd.lastTx = now;
        mavReposition(rcmd.lat, rcmd.lon);
      }
      break;
    case CMD_ARM:
      if (fcArmed) { remoteCmdFinish(ACK_OK, nullptr); return; }
      if (currentThrottlePct > ARM_MAX_THR_PCT) { remoteCmdFinish(ACK_FAILED, "release pedal"); return; }
      // wait until our 0 % throttle override is active (GX12 stick could be up)
      if (paramsReady() && currentThrottlePwm == 0) break;
      if (rcmd.lastTx == 0 || now - rcmd.lastTx >= 1000) {
        rcmd.lastTx = now;
        mavArmDisarm(true);
      }
      break;
    case CMD_DISARM:
      if (!fcArmed) { remoteCmdFinish(ACK_OK, nullptr); return; }
      if (rcmd.lastTx == 0 || now - rcmd.lastTx >= 1000) {
        rcmd.lastTx = now;
        mavArmDisarm(false);
      }
      break;
  }
}

// COMMAND_ACK from the FC that may belong to the running remote command
void remoteCmdOnAck(uint16_t command, uint8_t result) {
  if (rcmd.state != ACK_RUNNING) return;
  if (result == MAV_RESULT_IN_PROGRESS) return;
  bool ok = (result == MAV_RESULT_ACCEPTED);

  if (command == MAV_CMD_DO_REPOSITION && rcmd.cmd == CMD_GOTO) {
    if (ok) remoteCmdFinish(ACK_OK, nullptr);
    else    remoteCmdFinish(ACK_FAILED, "rejected (boat GPS/EKF?)");
  } else if (command == MAV_CMD_DO_SET_MODE && cmdTargetMode(rcmd.cmd) >= 0 && !ok) {
    remoteCmdFinish(ACK_FAILED, rcmd.cmd == CMD_FOLLOW ? "rejected (FOLL_ENABLE?)"
                                                       : "mode rejected");
  } else if (command == MAV_CMD_COMPONENT_ARM_DISARM &&
             (rcmd.cmd == CMD_ARM || rcmd.cmd == CMD_DISARM) && !ok) {
    remoteCmdFinish(ACK_FAILED, "refused by FC");
  }
}

//================ MAVLINK RECEIVE ================//
void mavReceive(unsigned long now) {
  static mavlink_message_t msg;
  static mavlink_status_t  status;

  while (FCSerial.available() > 0) {
    uint8_t c = FCSerial.read();
    if (!mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status)) continue;

    // Learn the FC from its heartbeat (ignore GCS / other components)
    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT &&
        msg.compid == MAV_COMP_ID_AUTOPILOT1 &&
        mavlink_msg_heartbeat_get_autopilot(&msg) != MAV_AUTOPILOT_INVALID) {
      bool firstContact = !fcConnected(now);
      fcSysid      = msg.sysid;
      fcCompid     = msg.compid;
      fcMavType    = mavlink_msg_heartbeat_get_type(&msg);
      fcCustomMode = mavlink_msg_heartbeat_get_custom_mode(&msg);
      fcArmed      = mavlink_msg_heartbeat_get_base_mode(&msg) & MAV_MODE_FLAG_SAFETY_ARMED;
      fcEverSeen   = true;
      lastFcHeartbeat = now;
      if (firstContact) {
        Serial.printf("FC connected: sysid=%u type=%u\n", fcSysid, fcMavType);
        mavRequestStreams();
      }
      continue;
    }

    if (!fcEverSeen || msg.sysid != fcSysid || msg.compid != fcCompid) continue;

    switch (msg.msgid) {
      case MAVLINK_MSG_ID_SYS_STATUS: {
        uint16_t mv = mavlink_msg_sys_status_get_voltage_battery(&msg);
        if (mv != UINT16_MAX && mv > 0) {
          fcBatteryV = mv / 1000.0f;
          lastBattRx = now;
        }
        break;
      }
      case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
        mavlink_global_position_int_t p;
        mavlink_msg_global_position_int_decode(&msg, &p);
        boatLat = p.lat;  boatLon = p.lon;
        boatVx  = p.vx;   boatVy  = p.vy;
        boatHdg = p.hdg;
        lastPosRx = now;
        break;
      }
      case MAVLINK_MSG_ID_GPS_RAW_INT: {
        gpsFixType = mavlink_msg_gps_raw_int_get_fix_type(&msg);
        uint8_t s  = mavlink_msg_gps_raw_int_get_satellites_visible(&msg);
        gpsSats    = (s == UINT8_MAX) ? 0 : s;
        lastGpsRx  = now;
        break;
      }
      case MAVLINK_MSG_ID_PARAM_VALUE: {
        mavlink_param_value_t pv;
        mavlink_msg_param_value_decode(&msg, &pv);
        char id[17];
        memcpy(id, pv.param_id, 16);
        id[16] = '\0';
        for (int i = 0; i < P_COUNT; i++) {
          if (strcmp(id, paramNames[i]) == 0) {
            paramValues[i] = pv.param_value;
            paramGot[i]    = true;
            Serial.printf("FC param %s = %.0f\n", id, pv.param_value);
          }
        }
        break;
      }
      case MAVLINK_MSG_ID_STATUSTEXT: {
        mavlink_statustext_t st;
        mavlink_msg_statustext_decode(&msg, &st);
        memcpy(lastStatusText, st.text, 50);
        lastStatusText[50] = '\0';
        Serial.printf("FC: %s\n", lastStatusText);   // pre-arm failures show up here
        if (st.severity <= MAV_SEVERITY_WARNING) queueText(st.severity, lastStatusText);
        break;
      }
      case MAVLINK_MSG_ID_COMMAND_ACK: {
        uint16_t cmd = mavlink_msg_command_ack_get_command(&msg);
        uint8_t  r   = mavlink_msg_command_ack_get_result(&msg);
        if (cmd == MAV_CMD_DO_SET_MODE)
          Serial.printf("SET_MODE result: %u (%s)\n", r, r == MAV_RESULT_ACCEPTED ? "accepted" : "rejected");
        if (cmd == MAV_CMD_COMPONENT_ARM_DISARM)
          Serial.printf("ARM/DISARM result: %u (%s)\n", r,
                        r == MAV_RESULT_ACCEPTED ? "accepted" : "rejected - see FC: messages");
        if (cmd == MAV_CMD_DO_REPOSITION)
          Serial.printf("REPOSITION result: %u (%s)\n", r, r == MAV_RESULT_ACCEPTED ? "accepted" : "rejected");
        remoteCmdOnAck(cmd, r);
        break;
      }
      default:
        break;
    }
  }
}

void displaydraw(unsigned long now);

//================ STATE ================//
float boatBattery  = -1.0f; // 6S boat battery from FC — sent to ESP1 (LoRa) and ESP3 (ESP-NOW)
unsigned long lastTxTime        = 0;
const unsigned long TX_FLASH_MS = 200;
bool lastReplyWasText = false;

//================ TIMING ================//
unsigned long lastDisplayUpdate  = 0;
unsigned long lastESPNowSend     = 0;
unsigned long lastRcOverride     = 0;
unsigned long lastGcsHeartbeat   = 0;
unsigned long lastParamRequest   = 0;
unsigned long lastStreamRequest  = 0;
unsigned long lastArmAttempt     = 0;
unsigned long lastDebugPrint     = 0;

const unsigned long DISPLAY_INTERVAL   = 200;   // 5 Hz (each redraw blocks ~20 ms)
const unsigned long ESPNOW_INTERVAL    = 250;

//============= LORA CALLBACKS =============//
void OnTxDone() {
  lora_idle = true;
  Radio.Rx(0);
}

void OnTxTimeout() {
  Serial.println("LoRa TX timeout");
  lora_idle = true;
  Radio.Rx(0);
}

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  if ((size == sizeof(UpPkt_t) || size == sizeof(UpGotoPkt_t)) && payload[0] == PKT_UP_MAGIC) {
    memcpy(&rxUp, payload, size);
    rxUpLen      = size;
    lastRssi     = rssi;
    lastSnr      = snr;
    lastRxTime   = millis();
    everReceived = true;
    uplinkRxAt   = millis();
    uplinkPending = true;      // answered from loop()
  }
  lora_idle = true;
  Radio.Rx(0);
}

//================ LORA: handle ESP1 packet + reply ================//
void handleUplink(unsigned long now) {
  const UpPkt_t &u = rxUp.b;

  esp1Fix = u.flags & UPF_FIX;
  esp1Sim = u.flags & UPF_SIM;
  if (esp1Fix) {
    esp1Lat = u.lat;
    esp1Lon = u.lon;
    esp1FixTime = now;
    // New ESP1 fix → lead-vehicle position for FOLLOW mode
    if (!esp1FixSeqValid || u.fixSeq != esp1LastFixSeq) {
      esp1LastFixSeq  = u.fixSeq;
      esp1FixSeqValid = true;
      if (fcConnected(now)) mavSendFollowTarget(u.lat, u.lon, u.spd, u.hdg);
    }
  }

  // Remote command (ESP1 repeats it until it sees our ackSeq)
  if (u.cmd == CMD_NONE) {
    lastRxCmdSeq = -1;
  } else if (u.cmdSeq != lastRxCmdSeq) {
    lastRxCmdSeq = u.cmdSeq;
    int32_t tLat = 0, tLon = 0;
    if (u.cmd == CMD_GOTO) {
      if (rxUpLen == sizeof(UpGotoPkt_t)) { tLat = rxUp.tLat; tLon = rxUp.tLon; }
    }
    remoteCmdStart(u.cmdSeq, u.cmd, tLat, tLon, now);
  }
}

void sendReply(unsigned long now) {
  uint8_t seq = rxUp.b.seq;
  uint8_t len;

  if (textQCount > 0 && !lastReplyWasText) {
    TextPkt_t t;
    t.magic    = PKT_TEXT_MAGIC;
    t.seq      = seq;
    t.severity = textQ[textQHead].sev;
    size_t n = strnlen(textQ[textQHead].txt, sizeof(t.text));
    memcpy(t.text, textQ[textQHead].txt, n);
    textQHead = (textQHead + 1) % TEXTQ_LEN;
    textQCount--;
    len = 3 + n;
    memcpy(txpacket, &t, len);
    lastReplyWasText = true;
  } else {
    bool fcOk  = fcConnected(now);
    bool posOk = fcOk && boatPosValid(now);
    bool gpsOk = fcOk && lastGpsRx != 0 && now - lastGpsRx < POS_STALE_MS;
    bool esp3Ok = esp3EverRx && (now - lastESP3RxTime < THR_FAILSAFE_MS);

    TelemPkt_t t;
    t.magic = PKT_TELEM_MAGIC;
    t.seq   = seq;
    t.flags = (fcOk ? TMF_FC : 0) | (fcOk && fcArmed ? TMF_ARMED : 0) |
              (posOk ? TMF_POS : 0) | (esp3Ok ? TMF_ESP3 : 0) |
              ((rcHandover && !CENTER_STEERING) ? TMF_HANDOVER : 0);
    t.mode  = fcOk ? (uint8_t)fcCustomMode : 255;
    t.lat   = posOk ? boatLat : 0;
    t.lon   = posOk ? boatLon : 0;
    float spd = sqrtf((float)boatVx * boatVx + (float)boatVy * boatVy);
    t.spd   = posOk ? (uint16_t)min(spd, 65000.0f) : 0;
    t.hdg   = (fcOk && boatHdg <= 36000) ? boatHdg : 0xFFFF;
    t.batt  = boatBattery > 0 ? (uint16_t)(boatBattery * 100.0f + 0.5f) : 0xFFFF;
    t.fixType = gpsOk ? gpsFixType : 0;
    t.sats    = gpsOk ? gpsSats : 0;
    t.thr     = esp3Ok ? (uint8_t)constrain(currentThrottlePct, 0.0f, 100.0f) : 0;
    t.ackSeq  = rcmd.seq;
    t.ackState = rcmd.state;
    t.rssi    = (int8_t)constrain(lastRssi, -128, 127);
    t.snr     = (int8_t)constrain(lastSnr, -128, 127);
    len = sizeof(t);
    memcpy(txpacket, &t, len);
    lastReplyWasText = false;
  }

  Radio.Send((uint8_t *)txpacket, len);
  lora_idle  = false;
  lastTxTime = now;
}

void serviceLoRa(unsigned long now) {
  Radio.IrqProcess();
  now = millis();
  if (uplinkPending && lora_idle && now - uplinkRxAt >= REPLY_GUARD_MS) {
    uplinkPending = false;
    handleUplink(now);
    sendReply(now);
  }
  // Safety net: never stay stuck in TX
  if (!lora_idle && now - lastTxTime > 1000) {
    lora_idle = true;
    Radio.Rx(0);
  }
}

//================ SETUP ================//
void setup() {
  Serial.begin(115200);

  snprintf(paramNames[P_THR_MIN],    17, "RC%d_MIN",  THR_CH);
  snprintf(paramNames[P_THR_TRIM],   17, "RC%d_TRIM", THR_CH);
  snprintf(paramNames[P_THR_MAX],    17, "RC%d_MAX",  THR_CH);
  snprintf(paramNames[P_STEER_TRIM], 17, "RC%d_TRIM", STEER_CH);

  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

  prefs.begin("esp2", true);
  rcHandover = prefs.getBool("handover", RC_THROTTLE_HANDOVER);
  prefs.end();
  Serial.printf("RC throttle hand-over: %s\n", rcHandover ? "ON" : "OFF");

  VextON();
  delay(100);
  display.init();
  display.setFont(ArialMT_Plain_10);
  display.clear();
  display.drawString(0, 0,  "ESP2 v4 Init...");
  display.display();
  delay(500);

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
  lora_idle = true;
  Radio.Rx(0);

  // ---- MAVLink UART to FC ----
  FCSerial.setRxBufferSize(2048);
  FCSerial.begin(FC_BAUD, SERIAL_8N1, FC_RX_PIN, FC_TX_PIN);
  Serial.printf("FC UART: RX=GPIO%d  TX=GPIO%d  %d baud\n", FC_RX_PIN, FC_TX_PIN, FC_BAUD);

  // ---- ESP-NOW (unchanged) ----
  delay(100);
  WiFi.mode(WIFI_STA);
  delay(200);
  Serial.print("ESP2 MAC: "); Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_register_recv_cb(onESPNowReceive);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, esp3Mac, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
}

//================ LOOP ================//
void loop() {
  unsigned long now = millis();

  // ---- LoRa first: answer ESP1 as fast as possible ----
  serviceLoRa(now);

  // ---- MAVLink: read everything the FC sent ----
  mavReceive(now);

  bool fcOk = fcConnected(now);

  // ---- Battery voltage from FC (-1 when unknown) ----
  boatBattery = (fcOk && lastBattRx != 0 && now - lastBattRx < BATT_STALE_MS) ? fcBatteryV : -1.0f;

  // ---- MAVLink: our GCS heartbeat (1 Hz) ----
  if (now - lastGcsHeartbeat >= GCS_HEARTBEAT_MS) {
    lastGcsHeartbeat = now;
    mavSendGcsHeartbeat();
  }

  if (fcOk) {
    // Re-request the data streams if one stopped arriving (e.g. FC rebooted)
    bool battStale = lastBattRx == 0 || now - lastBattRx > BATT_STALE_MS;
    bool posStale  = lastPosRx  == 0 || now - lastPosRx  > POS_STALE_MS;
    bool gpsStale  = lastGpsRx  == 0 || now - lastGpsRx  > POS_STALE_MS;
    if ((battStale || posStale || gpsStale) && now - lastStreamRequest > 2000) {
      lastStreamRequest = now;
      mavRequestStreams();
    }

    // Read RC calibration params one by one until we have them all
    if (!paramsReady() && now - lastParamRequest > 300) {
      lastParamRequest = now;
      for (int i = 0; i < P_COUNT; i++) {
        if (i == P_STEER_TRIM && !CENTER_STEERING) continue;
        if (!paramGot[i]) { mavRequestParam(paramNames[i]); break; }
      }
    }
  }

  // ---- Throttle: ESP3 pedal → RC override on the FC (20 Hz) ----
  bool esp3Fresh = esp3EverRx && (now - lastESP3RxTime < THR_FAILSAFE_MS);
  currentThrottlePct = esp3Fresh ? esp3Data.throttle : 0.0f;   // link lost → 0 %

  // Who owns the throttle channel?
  bool pedalOwns = esp3Fresh && currentThrottlePct > PEDAL_OWN_PCT;
  bool holdZero  = armPendingUntil != 0 ||                       // arming: make sure throttle is 0
                   (rcmd.state == ACK_RUNNING && rcmd.cmd == CMD_ARM);
  bool handover  = rcHandover && !CENTER_STEERING;
  bool wantOverride = !handover || pedalOwns || holdZero;
  static bool overrideActive = false;
  static unsigned long releaseStart = 0;

  // Channel ARMED_FIXED_CH (14): 1360 while armed, 1000 while disarmed — always set by ESP2.
  if (fcOk && paramsReady() && now - lastRcOverride >= RC_OVERRIDE_INTERVAL_MS) {
    lastRcOverride = now;
    uint16_t steerPwm = (uint16_t)(paramValues[P_STEER_TRIM] + 0.5f);

    // throttle field
    uint16_t thr;
    if (wantOverride) {
      currentThrottlePwm = throttleToPwm(pedalOwns ? currentThrottlePct : 0.0f);
      thr = currentThrottlePwm;
      overrideActive = true;
      releaseStart   = 0;
    } else if (overrideActive) {
      // value 0 = "release this channel back to the RC receiver"; repeated for 0.5 s
      currentThrottlePwm = 0;
      thr = 0;
      if (releaseStart == 0) releaseStart = now;
      if (now - releaseStart > 500) { overrideActive = false; releaseStart = 0; }
    } else {
      currentThrottlePwm = 0;                                    // RC transmitter has the throttle
      thr = UINT16_MAX;                                          // don't touch it
    }

    // fixed channel field
    uint16_t fixed = fcArmed ? ARMED_FIXED_PWM : DISARMED_FIXED_PWM;

    mavSendRcOverride(thr, steerPwm, fixed);
  }

  // ---- Pedal double-tap → ARM / DISARM — unchanged ----
  static bool tapDown = false;
  static uint8_t tapCount = 0;
  static unsigned long tapStart = 0, lastTapEnd = 0, gestureCooldownUntil = 0;

  if (!PEDAL_ARM_GESTURE || !esp3Fresh || !fcOk || now < gestureCooldownUntil) {
    tapDown = false;
    tapCount = 0;
  } else {
    float p = currentThrottlePct;
    if (!tapDown && p > TAP_HIGH_PCT) {
      tapDown  = true;
      tapStart = now;
    } else if (tapDown && p < TAP_LOW_PCT) {
      tapDown = false;
      if (now - tapStart <= TAP_MAX_MS) {
        tapCount++;
        lastTapEnd = now;
      } else {
        tapCount = 0;
      }
      if (tapCount >= 2) {
        tapCount = 0;
        gestureCooldownUntil = now + GESTURE_COOLDOWN_MS;
        if (fcArmed) {
          Serial.println("Pedal double-tap → DISARM");
          mavArmDisarm(false);
        } else {
          Serial.println("Pedal double-tap → ARM (as soon as pedal is fully released)");
          armPendingUntil = now + 1000;
        }
      }
    }
    if (tapDown && now - tapStart > TAP_MAX_MS) tapCount = 0;
    if (!tapDown && tapCount > 0 && now - lastTapEnd > TAP_GAP_MAX_MS) tapCount = 0;
  }

  if (armPendingUntil != 0) {
    if (fcArmed || now > armPendingUntil) {
      if (!fcArmed) Serial.println("ARM cancelled: pedal not released within 1 s");
      armPendingUntil = 0;
    } else if (currentThrottlePct <= 1.0f && paramsReady() && currentThrottlePwm != 0 &&
               currentThrottlePwm <= throttleToPwm(0.0f) + 2) {
      mavArmDisarm(true);
      armPendingUntil = 0;
    }
  }

  // ---- Auto-MANUAL: each new pedal press above AUTO_MANUAL_PCT switches the FC to MANUAL ----
  // This is also how the rider takes over from FOLLOW / GOTO / RTL / HOLD.
  static bool pedalWasAbove  = false;
  static unsigned long lastModeRequest = 0;
  bool pedalAbove = currentThrottlePct > AUTO_MANUAL_PCT;
  if (pedalAbove && !pedalWasAbove) manualPending = true;
  if (!pedalAbove)                  manualPending = false;
  pedalWasAbove = pedalAbove;

  if (AUTO_MANUAL && manualPending && fcOk) {
    if (fcCustomMode == MODE_MANUAL) {
      manualPending = false;
    } else if (now - lastModeRequest >= AUTO_MANUAL_RETRY_MS) {
      lastModeRequest = now;
      Serial.printf("Pedal %.1f%% → requesting MANUAL (FC mode was %s)\n",
                    currentThrottlePct, roverModeName(fcCustomMode));
      mavSetModeManual();
    }
  }

  // ---- Auto-arm — unchanged ----
  if (AUTO_ARM && fcOk && paramsReady() && !fcArmed && esp3Fresh &&
      currentThrottlePct <= ARM_MAX_THR_PCT && now - lastArmAttempt > ARM_RETRY_MS) {
    lastArmAttempt = now;
    Serial.println("Requesting ARM...");
    mavArm();
  }

  // ---- Remote command from ESP1 ----
  remoteCmdRun(now);

  serviceLoRa(now);

  // ---- ESP-NOW send boat battery to ESP3 — unchanged ----
  if (now - lastESPNowSend >= ESPNOW_INTERVAL) {
    lastESPNowSend = now;
    outData.boatBattery = boatBattery;
    esp_now_send(esp3Mac, (uint8_t *)&outData, sizeof(outData));
  }

  // ---- Debug print (1 Hz) ----
  if (now - lastDebugPrint >= 1000) {
    lastDebugPrint = now;
    Serial.printf("FC:%s %s %s thr=%.1f%% pwm=%u bat=%.2fV params:%s ESP3:%s ESP1:%s%s\n",
                  fcOk ? "ok" : "--", fcArmed ? "ARMED" : "disarmed",
                  fcOk ? roverModeName(fcCustomMode) : "-",
                  currentThrottlePct, currentThrottlePwm, boatBattery,
                  paramsReady() ? "ok" : "waiting", esp3Fresh ? "ok" : "LOST",
                  getLinkStatus(now) == LINK_OK ? "ok" : "--",
                  esp1FixFresh(now) ? (esp1Sim ? " (SIM fix)" : " (fix)") : "");
  }

  // ---- Display (blocks ~20 ms) — only in the quiet gap between two ESP1 packets ----
  unsigned long sinceRx = now - lastRxTime;
  bool loraQuiet = getLinkStatus(now) != LINK_OK ||
                   (lora_idle && !uplinkPending && sinceRx >= 25 && sinceRx <= 70);
  if (loraQuiet && now - lastDisplayUpdate >= DISPLAY_INTERVAL) {
    lastDisplayUpdate = now;
    displaydraw(now);
  }
}

//================ DISPLAY ================//
void displaydraw(unsigned long now) {
  display.clear();
  display.setFont(ArialMT_Plain_10);
  bool fcOk = fcConnected(now);

  // ── Row 0: last remote command  +  TX flash  +  FC state ──
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  if (rcmd.cmd != CMD_NONE && now - rcmd.start < 10000) {
    const char *st = rcmd.state == ACK_RUNNING ? "..." : rcmd.state == ACK_OK ? " ok" : " fail";
    display.drawString(0, 0, String(cmdName(rcmd.cmd)) + st);
  } else {
    display.drawString(0, 0, "ESP2");
  }
  bool txFlash = (now - lastTxTime) < TX_FLASH_MS;
  String fcStr;
  if (!fcOk)               fcStr = "NO FC";
  else if (!paramsReady()) fcStr = "FC INIT";
  else {
    fcStr = vehicleIsRoverOrBoat() ? String(roverModeName(fcCustomMode))
                                   : "M" + String(fcCustomMode);
    fcStr += fcArmed ? " ARM" : " DIS";
  }
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  display.drawString(128, 0, (txFlash ? "* " : "  ") + fcStr);
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // ── Row 14: ESP1 GPS ───────────────────────────────────
  if (!everReceived) {
    display.drawString(0, 14, "Waiting for ESP1...");
  } else if (!esp1FixFresh(now)) {
    display.drawString(0, 14, "ESP1: No GPS Fix");
  } else {
    display.drawString(0, 14, String(esp1Lat / 1e7, 6) + " / " + String(esp1Lon / 1e7, 6));
    if (esp1Sim) {
      display.setTextAlignment(TEXT_ALIGN_RIGHT);
      display.drawString(128, 14, "S");
      display.setTextAlignment(TEXT_ALIGN_LEFT);
    }
  }

  // ── Row 26: Throttle (+PWM to FC) + ESP3 battery ──
  bool esp3Connected = esp3EverRx && (now - lastESP3RxTime < ESP3_TIMEOUT_MS);
  if (!esp3Connected) {
    display.drawString(0, 26, "-- No ESP3 --");
  } else {
    String thrStr = "Thr:" + String((int)currentThrottlePct) + "%";
    if (fcOk && paramsReady()) thrStr += currentThrottlePwm ? " >" + String(currentThrottlePwm) : String(" RC");
    String e3BatStr = "E3:" + String(esp3Data.esp3Bat, 2) + "V";
    display.drawString(0, 26, thrStr);
    display.setTextAlignment(TEXT_ALIGN_RIGHT);
    display.drawString(128, 26, e3BatStr);
    display.setTextAlignment(TEXT_ALIGN_LEFT);
  }

  display.drawHorizontalLine(0, 38, 128);

  // ── Row 41: Boat battery (from FC)  +  RSSI ───────────
  display.drawString(0, 41, boatBattery > 0 ? "Bat:" + String(boatBattery, 2) + "V"
                                            : String("Bat: --.--V"));
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  display.drawString(128, 41, "RSSI:" + String(lastRssi));
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // ── Row 52: LoRa link status ───────────────────────────
  int  status  = getLinkStatus(now);
  bool blinkOn = (now / 400) % 2 == 0;
  if (status == LINK_NEVER) {
    display.drawString(0, 52, "\x6f Searching...");
  } else if (status == LINK_OK) {
    display.drawString(0, 52, "\x07 Connected");
    drawSignalBars(104, 52, lastRssi);
  } else {
    if (blinkOn) display.drawString(0, 52, "\x6f Link Lost!");
  }

  display.display();
}
