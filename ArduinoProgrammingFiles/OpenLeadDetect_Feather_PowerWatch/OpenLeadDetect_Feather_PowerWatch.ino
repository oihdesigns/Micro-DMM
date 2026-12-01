/*
 * OpenLeadDetect_Feather_PowerWatch.ino
 *
 * Supply watchdog for the Feather voltmeter board (FeatherVoltmeterPCBA):
 * Adafruit ESP32-S3 TFT Feather + isolated ADS1015 front end with the
 * open-lead bridge.  Watches TWO things independently:
 *
 *   1. The supply on the leads (a 120 VAC outlet, a 24 VDC supply, something
 *      that cycles): PRESENT / OFF (0 V, leads still connected) / OPEN (a lead
 *      came off), with the reading, AC/DC kind and limits.
 *   2. Its own USB power (needs a VBUS divider on an ADC1 pin -- see VBUSPIN),
 *      plus the LiPo through the MAX17048.
 *
 * Alarms are logged on the device and pushed to ntfy (ntfy.sh or self-hosted).
 * Two topics: NTFYTOPIC gets alerts; NTFYHBTOPIC gets an "I'm alive + status"
 * heartbeat every HBMIN minutes (default 180) plus a copy of every alert.
 * Posting "status?" to either topic (from the ntfy app) gets a status reply on
 * that topic within NTFYCMDS seconds (default 20; the board polls the topics).
 * The battery also notifies once as it drops below each BATTSTEPS level
 * (default 75,50,25).
 * A GUI (powerwatch_gui.py) talks to it over USB serial OR Wi-Fi TCP with the
 * same line protocol.
 *
 * Measurement and lead detection come from OpenLeadDetect_Feather_Voltmeter:
 *   - same ADS1015 gains, autorange thresholds (600 / 1800 counts) and
 *     VSCALE (-69.95)
 *   - same bridge test: bridge ON, 3300 SPS, GAIN_TWO, differential read,
 *     bridge OFF, closed if |reading| < BRTHR (1.50 V; the voltmeter used
 *     1.42), and a 0..10 confidence counter with closed = confidence > 5.
 *     Each test averages BRAVGN short pulses spaced evenly over one LINEHZ
 *     cycle, so mains pickup cancels while every pulse keeps the voltmeter's
 *     ~0.6 ms on-time (a long continuous read charges capacitive loads and
 *     reads them higher). BRAVGN 1 = the voltmeter's single read.
 * What changed: voltage is sampled in fixed windows (WINMS, default 100 ms =
 * a whole number of 50 AND 60 Hz cycles) in ADS continuous mode at 3300 SPS,
 * giving mean / RMS / AC-RMS / peak per window.  "Present" = |mean| above
 * ZEROV (DC) OR AC-RMS above ZEROVAC (AC).  Mains pickup is spiky AC with a
 * near-zero mean, so the DC test ignores it and the AC test can sit well
 * above it.  The range is picked per window rather than
 * per sample.  Each test is preceded by a fixed rest (BRRESTMS) and the first
 * test of a batch is discarded, so every kept test sees the same rest -- the
 * BlinkyHawk "rest matching" lesson.
 *
 * ── Host protocol (115200 on USB, or TCP port TCPPORT, default 8080) ──
 * Commands (one per line, case-insensitive command word):
 *   !HELP                 list commands
 *   !STATUS | !?          one $STAT line now
 *   !STREAM[,0|1]         periodic $STAT every STATMS (default on)
 *   !LOG                  dump the event log ($EV ... $LOGEND)
 *   !LOGCLR               clear the log (RAM and flash)
 *   !CFG                  dump settings ($CFG / $CFGHELP ... $CFGEND)
 *   !SET,<KEY>,<value>    change a setting (live; !SAVE to keep it)
 *   !SAVE                 write settings to flash
 *   !DEFAULTS             restore defaults (not saved until !SAVE)
 *   !WIFI                 reconnect Wi-Fi with the current settings
 *   !NTFYTEST             send a test notification
 *   !ACK                  acknowledge active alarms (stops reminders)
 *   !BRIDGE               run one bridge test now
 *                         ($BRIDGE,<test>,<label>,<single pulse>,<min pulse>,<max pulse>)
 *   !RAW[,gain]           dump one window of raw ADC counts (diagnostic):
 *                         $RAW,gain,mV_per_count,n,us_per_sample then $RAWD,<counts...> lines, $RAWEND
 *   !REBOOT
 * Lines out:
 *   $HELLO,PowerWatch,<fw>,<name>
 *   $STAT,key=value,...   (see sendStatus())
 *   $EV,<seq>,<epoch>,<uptime_s>,<TYPE>,<a>,<value>,<dur_s>,<text>
 *   $LOGEND,<count>
 *   $CFG,<group>,<KEY>,<type F|I|B|S|P>,<min>,<max>,<value>   (value last; may hold commas)
 *   $CFGHELP,<KEY>,<text>
 *   $CFGEND
 *   $OK,<what> / $ERR,<what>
 * Lines that do not start with '$' are human-readable notes.
 *
 * Build: arduino-cli compile -b esp32:esp32:adafruit_feather_esp32s3_tft
 * Libraries: Adafruit ADS1X15, Adafruit ST7735 and ST7789, Adafruit GFX,
 *            Adafruit NeoPixel, Adafruit MAX1704X (all as the voltmeter sketch).
 */

#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <time.h>
#include <stdarg.h>
#include <atomic>
#include <esp_system.h>
#include <esp_mac.h>
#include <Adafruit_ADS1X15.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_NeoPixel.h>
#include <Adafruit_MAX1704X.h>

// Optional build-time Wi-Fi default. arduino_secrets.h is git-ignored (copy arduino_secrets.example.h).
// It is only the DEFAULT: a WIFISSID/WIFIPASS saved over USB or the GUI overrides it, and !DEFAULTS
// returns to it.
#if __has_include("arduino_secrets.h")
#include "arduino_secrets.h"
#endif
#ifndef SECRET_SSID
#define SECRET_SSID ""
#endif
#ifndef SECRET_PASS
#define SECRET_PASS ""
#endif

#define FW_VERSION "0.1"

// ── Bridge MOSFET logic (same choice as the voltmeter sketch) ─────
//#define VBRIDGE_ACTIVE_HIGH
#define VBRIDGE_ACTIVE_LOW
#ifdef VBRIDGE_ACTIVE_HIGH
#define BRIDGE_ON   HIGH
#define BRIDGE_OFF  LOW
#else
#define BRIDGE_ON   LOW
#define BRIDGE_OFF  HIGH
#endif

const int VBRIDGE_PIN = 5;            // Feather D5 -> ADuM1200 -> bridge MOSFET

// ── ADS1015 ranges (mV per count) -- identical to the voltmeter sketch ──
const float GAIN_FACTOR_TWOTHIRDS = 3.0f;      // +/-6.144 V
const float GAIN_FACTOR_1         = 2.0f;      // +/-4.096 V
const float GAIN_FACTOR_2         = 1.0f;      // +/-2.048 V
const float GAIN_FACTOR_4         = 0.5f;      // +/-1.024 V
const float GAIN_FACTOR_8         = 0.25f;     // +/-0.512 V
const float GAIN_FACTOR_16        = 0.125f;    // +/-0.256 V
static const adsGain_t kGainLevels[] = {
  GAIN_TWOTHIRDS, GAIN_ONE, GAIN_TWO, GAIN_FOUR, GAIN_EIGHT, GAIN_SIXTEEN
};
static const float kGainFactors[] = {
  GAIN_FACTOR_TWOTHIRDS, GAIN_FACTOR_1, GAIN_FACTOR_2,
  GAIN_FACTOR_4, GAIN_FACTOR_8, GAIN_FACTOR_16
};
const int   NUM_GAINS          = 6;
const int   ADC_COUNT_LOW      = 600;    // step the gain up below this
const int   ADC_COUNT_HIGH     = 1800;   // step the gain down above this
const int   ADC_COUNT_CLIP     = 2040;   // ADS1015 rail (+/-2047)
const uint32_t SAMPLE_STEP_US  = 305;    // one fresh conversion at 3300 SPS

// ── Types (all declared before the first function: the Arduino builder
//    puts its generated prototypes above the first function) ─────────
enum SupplyState : uint8_t { SUP_UNKNOWN = 0, SUP_PRESENT, SUP_OFF, SUP_OPEN };
enum Kind        : uint8_t { KIND_NONE = 0, KIND_DC_POS, KIND_DC_NEG, KIND_AC };

enum AlarmId : uint8_t { AL_LOST = 0, AL_OPEN, AL_LOW, AL_HIGH, AL_ONMAX,
                         AL_USB, AL_BATT, AL_COUNT };

enum EventType : uint8_t {
  EV_BOOT = 0, EV_SUPPLY, EV_USB, EV_ALARM, EV_CLEAR, EV_WIFI, EV_TIME,
  EV_NTFY, EV_CONFIG, EV_LOGCLR, EV_ACK, EV_BATT, EV_COUNT
};

struct Event {                 // 24 bytes; persisted as a raw blob
  uint32_t seq;
  uint32_t epoch;              // 0 = clock not set yet
  uint32_t upS;                // uptime at the event (that boot)
  uint32_t durS;               // time spent in the previous state / alarm length
  float    value;
  uint8_t  type;
  uint8_t  a;                  // new state / alarm id / up-down flag
  uint8_t  b;                  // previous state (EV_SUPPLY)
  uint8_t  pad;
};

struct Window {
  bool     valid;              // false = the range changed mid-window; discard
  int      n;
  float    mean, rms, acRms, peak;
  bool     overRange;          // input reached the ADS clamp (CLAMPV)
  uint8_t  gainUsed;
};

// Bridge pulses start on a fixed grid, so every pulse sees the same bridge-off rest.
struct PulseClock { uint32_t t0, k, stepUs; };

struct AlarmState {
  bool     active, acked;
  bool     condOn;   uint32_t condSince;
  bool     clearing; uint32_t clearSince;
  uint32_t condStartMs;        // when the condition began, for durations
  uint32_t lastNotifyMs;
};

struct NtfyMsg {
  char    url[164];
  char    token[84];
  char    title[96];
  char    tags[64];
  char    body[360];
  uint8_t prio;
};

enum FieldType : uint8_t { FT_FLOAT, FT_INT, FT_BOOL, FT_STR, FT_SECRET };
struct ConfigField {
  const char* key;
  const char* group;
  FieldType   type;
  void*       ptr;
  float       minV, maxV;      // numeric range; for strings maxV = buffer size
  const char* help;
};

struct Config {
  // Device
  char  name[32];
  int   statMs;
  // Network
  char  wifiSsid[33];
  char  wifiPass[65];
  char  apPass[65];
  int   tcpPort;
  char  tz[48];
  // Notify
  char  ntfyUrl[96];
  char  ntfyTopic[65];
  char  ntfyToken[81];
  bool  ntfyClear;
  int   remindMin;
  bool  bootNtfy;
  int   ntfyCmdS;
  char  ntfyHbTopic[65];
  int   hbMin;
  // Alarms
  bool  lostEn;   int lostMs;
  bool  openEn;   int openMs;
  float vLow, vHigh, limHyst;  int limMs;
  int   onMaxS;
  bool  usbEn;    int usbMs;
  int   battLow;
  char  battSteps[24];
  int   restoreMs;
  // Measure
  int   mode;                  // 0 auto, 1 DC, 2 AC
  float vScale, vOffset, zeroV, zeroVac, clampV, brThresh;
  int   winMs, stateWins, brTests, brRestMs, brAvgN, lineHz;
  // Power
  int   vbusPin;
  float vbusDiv, vbusThr;
};

// Prototypes for functions with default arguments (written by hand so the
// Arduino builder does not generate conflicting ones).
void logEvent(EventType type, uint8_t a, float value, uint32_t durS,
              uint8_t b = 0, bool important = false);
void drawRow(int y, uint8_t size, uint16_t fg, uint16_t bg, const char* text,
             char* prev, size_t prevLen, int x = 4);
void handleLine(char* line);

// ── Hardware objects ──────────────────────────────────────────────
Adafruit_ADS1015   ads;
Adafruit_ST7789    tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);
Adafruit_NeoPixel  pixel(1, PIN_NEOPIXEL, NEO_GRB + NEO_KHZ800);
Adafruit_MAX17048  batt;
Preferences        prefs;          // settings, namespace "pwcfg"
Preferences        logPrefs;       // event log, namespace "pwlog"
WiFiServer         server;

Config cfg;

// ── Measurement state ─────────────────────────────────────────────
uint8_t  gainIdx       = 0;        // start on the widest range
Window   lastWin       = {};
Kind     lastKind      = KIND_NONE;
float    lastValue     = 0.0f;     // V DC (|mean|) or V RMS, per MODE
float    lastSigned    = 0.0f;     // shown on screen: signed mean for DC, RMS for AC
float    lastPresentValue = 0.0f;  // last reading while PRESENT (for "lost" alerts)
Kind     lastPresentKind  = KIND_NONE;
float    bridgeV       = 0.0f;
float    bridgeAvg     = 0.0f;
float    closedConf    = 5.0f;     // 0..10, closed when > 5 (voltmeter rule)

SupplyState supState   = SUP_UNKNOWN;
SupplyState pendState  = SUP_UNKNOWN;
int         pendCount  = 0;
uint32_t    supSinceMs = 0;
uint32_t    cycles     = 0;        // OFF -> PRESENT transitions since boot

// ── Own power ─────────────────────────────────────────────────────
int      usbState      = -1;       // -1 unknown/not fitted, 0 lost, 1 present
int      usbPend       = -1;
int      usbPendCount  = 0;
float    vbusV         = 0.0f;
uint32_t usbSinceMs    = 0;
bool     battFound     = false;
float    battPct       = 0.0f;
float    battVolts     = 0.0f;
uint32_t lastBattMs    = 0;

// ── Alarms ────────────────────────────────────────────────────────
AlarmState alarms[AL_COUNT];
const char* const ALARM_NAMES[AL_COUNT] = {
  "LOST", "OPEN", "LOW", "HIGH", "ONMAX", "USB", "BATT"
};

// ── Event log ─────────────────────────────────────────────────────
const int LOG_N       = 200;       // RAM ring
const int LOG_PERSIST = 64;        // newest N written to flash
Event    evRing[LOG_N];
int      evHead = 0, evCount = 0;
uint32_t evSeq  = 0;
bool     logDirty = false, logSaveSoon = false;
uint32_t lastLogSaveMs = 0;
const char* const EVENT_NAMES[EV_COUNT] = {
  "BOOT", "SUPPLY", "USB", "ALARM", "CLEAR", "WIFI", "TIME", "NTFY",
  "CONFIG", "LOGCLR", "ACK", "BATT"
};

// ── Network / notify ──────────────────────────────────────────────
const int   MAX_CLIENTS = 3;
WiFiClient  clients[MAX_CLIENTS];
char        cliBuf[MAX_CLIENTS][256];
int         cliLen[MAX_CLIENTS];
char        serBuf[256];
int         serLen = 0;
bool        apMode       = false;
bool        wifiUp       = false;
bool        timeStarted  = false;
bool        timeLogged   = false;
bool        mdnsStarted  = false;
char        hostName[32];
char        apName[32];
bool        bootNtfyPending = false;
uint8_t     bootReason   = 0;

QueueHandle_t ntfyQ = nullptr;
// Shared between the loop task and the ntfy task.
std::atomic<uint32_t> ntfySent{0}, ntfyFailed{0}, ntfyDropped{0};
std::atomic<int>      ntfyLastCode{0};
std::atomic<int>      ntfyPollCode{0};     // last "status?" poll: HTTP code, 0 = never
// "status?" seen on: bit 0 = the alerts topic, bit 1 = the heartbeat topic.
// Set by the ntfy task, answered by loop().
std::atomic<uint8_t>  statusRequested{0};
uint32_t          lastHbMs = 0;
uint32_t          ntfyFailedSeen = 0;

bool     streamOn    = true;
uint32_t lastStatMs  = 0;
uint32_t lastDispMs  = 0;
uint32_t bootMs      = 0;

// ── TFT colours ───────────────────────────────────────────────────
#define COL_BG       ST77XX_BLACK
#define COL_HEADER   0x1082
#define COL_LABEL    0xBDF7
#define COL_TEXT     ST77XX_WHITE
#define COL_VALUE    ST77XX_CYAN
#define COL_OK_BG    0x0400
#define COL_OFF_BG   0xA000
#define COL_OPEN_BG  0x8200
#define COL_UNK_BG   0x4208
#define COL_WARN     0xFDA0
#define COL_ALARM    ST77XX_RED

// ── Settings table ────────────────────────────────────────────────
// Every key is also its NVS key (<= 15 chars), so adding a setting later
// needs no migration: a missing key simply loads its default.
const ConfigField FIELDS[] = {
  { "NAME",      "Device",  FT_STR,    cfg.name,      0, sizeof(cfg.name),
    "Device name, used in alerts, the screen and the mDNS host name" },
  { "STATMS",    "Device",  FT_INT,    &cfg.statMs,   200, 60000,
    "Interval of streamed $STAT lines (ms)" },

  { "WIFISSID",  "Network", FT_STR,    cfg.wifiSsid,  0, sizeof(cfg.wifiSsid),
    "Wi-Fi network. Blank = run as an access point (PowerWatch-xxxx at 192.168.4.1). Send !WIFI to apply" },
  { "WIFIPASS",  "Network", FT_SECRET, cfg.wifiPass,  0, sizeof(cfg.wifiPass),
    "Wi-Fi password (write-only). Send !WIFI to apply" },
  { "APPASS",    "Network", FT_SECRET, cfg.apPass,    0, sizeof(cfg.apPass),
    "Password of the fallback access point (8+ characters; blank = open network)" },
  { "TCPPORT",   "Network", FT_INT,    &cfg.tcpPort,  1, 65535,
    "TCP port the GUI connects to. Send !WIFI to apply" },
  { "TZ",        "Network", FT_STR,    cfg.tz,        0, sizeof(cfg.tz),
    "POSIX time zone for alert text, e.g. EST5EDT,M3.2.0,M11.1.0  CST6CDT,M3.2.0,M11.1.0  PST8PDT,M3.2.0,M11.1.0  UTC0" },

  { "NTFYURL",   "Notify",  FT_STR,    cfg.ntfyUrl,   0, sizeof(cfg.ntfyUrl),
    "ntfy server: https://ntfy.sh or your own" },
  { "NTFYTOPIC", "Notify",  FT_STR,    cfg.ntfyTopic, 0, sizeof(cfg.ntfyTopic),
    "Alerts topic. On ntfy.sh anyone who knows a topic can read and post to it: make it long and random. Blank = alerts go to the heartbeat topic only" },
  { "NTFYHBTOPIC", "Notify", FT_STR,   cfg.ntfyHbTopic, 0, sizeof(cfg.ntfyHbTopic),
    "Heartbeat topic: an \"alive + status\" message every HBMIN, plus a copy of every alert. Blank = no heartbeat" },
  { "HBMIN",     "Notify",  FT_INT,    &cfg.hbMin,    0, 10080,
    "Heartbeat interval (minutes, 0 = off). Default 180 = every 3 hours" },
  { "NTFYTOKEN", "Notify",  FT_SECRET, cfg.ntfyToken, 0, sizeof(cfg.ntfyToken),
    "Access token for a protected topic (optional, write-only)" },
  { "NTFYCLEAR", "Notify",  FT_BOOL,   &cfg.ntfyClear, 0, 1,
    "Also notify when an alarm clears (supply restored etc.)" },
  { "REMINDMIN", "Notify",  FT_INT,    &cfg.remindMin, 0, 1440,
    "Repeat an unacknowledged alarm every N minutes (0 = never). !ACK stops it" },
  { "BOOTNTFY",  "Notify",  FT_BOOL,   &cfg.bootNtfy, 0, 1,
    "Notify when the monitor starts (catches unexpected restarts)" },
  { "NTFYCMDS",  "Notify",  FT_INT,    &cfg.ntfyCmdS, 0, 3600,
    "Check both topics every N seconds for a \"status?\" message and reply there with the status (0 = off). Keep it 10+ on ntfy.sh (rate limit)" },

  { "LOSTEN",    "Alarms",  FT_BOOL,   &cfg.lostEn,   0, 1,
    "Alarm when the supply drops to 0 V with the leads still connected" },
  { "LOSTMS",    "Alarms",  FT_INT,    &cfg.lostMs,   0, 86400000,
    "...after it has been off this long (ms). For a cycling supply set this to the longest normal off time" },
  { "OPENEN",    "Alarms",  FT_BOOL,   &cfg.openEn,   0, 1,
    "Alarm when a lead reads open (the monitor can no longer see the supply)" },
  { "OPENMS",    "Alarms",  FT_INT,    &cfg.openMs,   0, 86400000,
    "...after it has read open this long (ms)" },
  { "VLOW",      "Alarms",  FT_FLOAT,  &cfg.vLow,     0, 1000,
    "Undervoltage limit (V DC, or V RMS for AC). 0 = off" },
  { "VHIGH",     "Alarms",  FT_FLOAT,  &cfg.vHigh,    0, 1000,
    "Overvoltage limit (V DC or V RMS). 0 = off. Over-range always counts as high" },
  { "LIMHYST",   "Alarms",  FT_FLOAT,  &cfg.limHyst,  0, 100,
    "Hysteresis before a VLOW / VHIGH alarm clears (V)" },
  { "LIMMS",     "Alarms",  FT_INT,    &cfg.limMs,    0, 86400000,
    "VLOW / VHIGH must be exceeded this long (ms)" },
  { "ONMAXS",    "Alarms",  FT_INT,    &cfg.onMaxS,   0, 2592000,
    "Alarm if the supply stays ON longer than this (s): for supplies that should cycle. 0 = off" },
  { "USBEN",     "Alarms",  FT_BOOL,   &cfg.usbEn,    0, 1,
    "Alarm when the monitor's own USB power is lost (needs VBUSPIN)" },
  { "USBMS",     "Alarms",  FT_INT,    &cfg.usbMs,    0, 86400000,
    "...after it has been gone this long (ms)" },
  { "BATTLOW",   "Alarms",  FT_INT,    &cfg.battLow,  0, 100,
    "Alarm when the monitor's battery falls below this % (0 = off)" },
  { "BATTSTEPS", "Alarms",  FT_STR,    cfg.battSteps, 0, sizeof(cfg.battSteps),
    "Notify once as the battery drops below each of these % levels, e.g. 75,50,25 (blank = off). Re-arms after it recharges 3% above a level" },
  { "RESTOREMS", "Alarms",  FT_INT,    &cfg.restoreMs, 0, 3600000,
    "A condition must be gone this long (ms) before its alarm clears" },

  { "MODE",      "Measure", FT_INT,    &cfg.mode,     0, 2,
    "Reading used for limits: 0 auto (RMS if AC, |mean| if DC), 1 DC |mean|, 2 RMS" },
  { "VSCALE",    "Measure", FT_FLOAT,  &cfg.vScale,   -1000, 1000,
    "Input volts per ADC volt (calibration; voltmeter default -69.95)" },
  { "VOFFSET",   "Measure", FT_FLOAT,  &cfg.vOffset,  -50, 50,
    "Offset added to every reading (V)" },
  { "ZEROV",     "Measure", FT_FLOAT,  &cfg.zeroV,    0, 50,
    "DC present when |mean| is above this (V). Mains pickup averages ~0, so this can be low" },
  { "ZEROVAC",   "Measure", FT_FLOAT,  &cfg.zeroVac,  0, 200,
    "AC present when the AC RMS is above this (V). Must clear pickup: ~0.6-0.9 V RMS on a USB adapter, ~1.4 V with open leads" },
  { "CLAMPV",    "Measure", FT_FLOAT,  &cfg.clampV,   0.5, 3,
    "ADC volts where the front end stops being linear; at or above = over-range. Measured on 120 VAC: linear to ~1.4 (one polarity), clips at +2.5 / -2.96" },
  { "WINMS",     "Measure", FT_INT,    &cfg.winMs,    20, 2000,
    "Measurement window (ms). Keep a multiple of 100 so 50 and 60 Hz RMS are exact" },
  { "STATEWIN",  "Measure", FT_INT,    &cfg.stateWins, 1, 50,
    "Windows a new supply state must persist before it is accepted" },
  { "BRTHR",     "Measure", FT_FLOAT,  &cfg.brThresh, 0, 2.048,
    "Bridge reading below this = closed (V at the ADC). Closed ~1.30-1.35, open ~1.68; voltmeter used 1.42" },
  { "BRTESTS",   "Measure", FT_INT,    &cfg.brTests,  1, 10,
    "Bridge tests per 0 V window (plus one discarded)" },
  { "BRRESTMS",  "Measure", FT_INT,    &cfg.brRestMs, 0, 100,
    "Bridge-off rest before each test (ms)" },
  { "BRAVGN",    "Measure", FT_INT,    &cfg.brAvgN,   1, 8,
    "Short bridge pulses averaged per test, spaced over one line cycle (1 = single read, rest BRRESTMS)" },
  { "LINEHZ",    "Measure", FT_INT,    &cfg.lineHz,   40, 70,
    "Mains frequency for the bridge pulse spacing (60 or 50)" },

  { "VBUSPIN",   "Power",   FT_INT,    &cfg.vbusPin,  -1, 48,
    "GPIO of the USB/VBUS divider. Must be ADC1: A5 = 8. A0-A4 are ADC2 and fail with Wi-Fi on. -1 = not fitted" },
  { "VBUSDIV",   "Power",   FT_FLOAT,  &cfg.vbusDiv,  1, 10,
    "VBUS divider ratio (2.0 for 100K/100K)" },
  { "VBUSTHR",   "Power",   FT_FLOAT,  &cfg.vbusThr,  0, 6,
    "VBUS above this (V) = USB power present" },
};
const int NUM_FIELDS = sizeof(FIELDS) / sizeof(FIELDS[0]);

// ==================================================================
//  OUTPUT (USB serial + every TCP client)
// ==================================================================
void sendLine(const char* s) {
  static char tmp[700];
  size_t n = strlen(s);
  if (n > sizeof(tmp) - 2) n = sizeof(tmp) - 2;
  memcpy(tmp, s, n);
  tmp[n++] = '\n';
  // Not gated on "if (Serial)": the core sets that flag only for one DTR/RTS order, which
  // Windows gives on every other open. write() itself returns at once while DTR is low.
  Serial.write((const uint8_t*)tmp, n);
  for (int i = 0; i < MAX_CLIENTS; i++) {
    if (clients[i] && clients[i].connected()) clients[i].write((const uint8_t*)tmp, n);
  }
}

void sendf(const char* fmt, ...) {
  char buf[640];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  sendLine(buf);
}

// ==================================================================
//  TIME / FORMAT HELPERS
// ==================================================================
uint32_t epochNow() {
  time_t t = time(nullptr);
  return (t > 1700000000) ? (uint32_t)t : 0;
}

void fmtTime(uint32_t epoch, char* b, size_t n) {
  if (epoch) {
    time_t t = epoch;
    struct tm tmv;
    localtime_r(&t, &tmv);
    strftime(b, n, "%Y-%m-%d %H:%M:%S %Z", &tmv);
  } else {
    snprintf(b, n, "uptime %lus", (unsigned long)((millis() - bootMs) / 1000));
  }
}

void fmtDur(uint32_t s, char* b, size_t n) {
  unsigned long v = s;
  if (v < 60)         snprintf(b, n, "%lus", v);
  else if (v < 3600)  snprintf(b, n, "%lum %02lus", v / 60, v % 60);
  else if (v < 86400) snprintf(b, n, "%luh %02lum", v / 3600, (v / 60) % 60);
  else                snprintf(b, n, "%lud %02luh", v / 86400, (v / 3600) % 24);
}

// Protocol token ($STAT sup=...). Kept stable for the GUI.
const char* stateName(uint8_t s) {
  switch (s) {
    case SUP_PRESENT: return "PRESENT";
    case SUP_OFF:     return "OFF";
    case SUP_OPEN:    return "OPEN";
    default:          return "UNKNOWN";
  }
}

// Human wording for the log, alerts and screen.
const char* stateLabel(uint8_t s) {
  switch (s) {
    case SUP_PRESENT: return "ON";
    case SUP_OFF:     return "No V - Connected";
    case SUP_OPEN:    return "Lead open";
    default:          return "starting";
  }
}

const char* kindName(Kind k) {
  switch (k) {
    case KIND_AC:     return "AC";
    case KIND_DC_POS: return "DC+";
    case KIND_DC_NEG: return "DC-";
    default:          return "-";
  }
}

const char* kindUnit(Kind k) { return (k == KIND_AC) ? "V AC" : "V DC"; }

const char* resetName(uint8_t r) {
  static const char* const names[] = {
    "unknown", "power-on", "external", "software", "panic", "int-wdt",
    "task-wdt", "wdt", "deep-sleep", "brownout", "sdio", "usb", "jtag",
    "efuse", "power-glitch", "cpu-lockup"
  };
  return (r < sizeof(names) / sizeof(names[0])) ? names[r] : "other";
}

// Voltmeter bins (calibrated on that unit) for a rough resistance label.
const char* bridgeLabel(float v) {
  v = fabsf(v);
  if (v < 1.34f)  return "<33K";
  if (v > 1.706f) return ">10M";
  static const float kBinV[]    = { 1.35f, 1.37f, 1.425f, 1.521f, 1.679f };
  static const char* kBinName[] = { "~33K", "~100K", "~330K", "~1M", "~10M" };
  int best = 0;
  float bestD = fabsf(v - kBinV[0]);
  for (int i = 1; i < 5; i++) {
    float d = fabsf(v - kBinV[i]);
    if (d < bestD) { bestD = d; best = i; }
  }
  return kBinName[best];
}

// ==================================================================
//  SETTINGS
// ==================================================================
void setDefaults() {
  strlcpy(cfg.name, "PowerWatch", sizeof(cfg.name));
  cfg.statMs    = 1000;
  strlcpy(cfg.wifiSsid, SECRET_SSID, sizeof(cfg.wifiSsid));
  strlcpy(cfg.wifiPass, SECRET_PASS, sizeof(cfg.wifiPass));
  strlcpy(cfg.apPass, "powerwatch", sizeof(cfg.apPass));
  cfg.tcpPort   = 8080;
  strlcpy(cfg.tz, "UTC0", sizeof(cfg.tz));
  strlcpy(cfg.ntfyUrl, "https://ntfy.sh", sizeof(cfg.ntfyUrl));
  cfg.ntfyTopic[0] = '\0';
  cfg.ntfyToken[0] = '\0';
  cfg.ntfyClear = true;
  cfg.remindMin = 0;
  cfg.bootNtfy  = true;
  cfg.ntfyCmdS  = 20;
  cfg.ntfyHbTopic[0] = '\0';
  cfg.hbMin     = 180;
  strlcpy(cfg.battSteps, "75,50,25", sizeof(cfg.battSteps));
  cfg.lostEn    = true;   cfg.lostMs = 2000;
  cfg.openEn    = true;   cfg.openMs = 5000;
  cfg.vLow      = 0.0f;   cfg.vHigh  = 0.0f;  cfg.limHyst = 0.5f;  cfg.limMs = 2000;
  cfg.onMaxS    = 0;
  cfg.usbEn     = true;   cfg.usbMs  = 2000;
  cfg.battLow   = 20;
  cfg.restoreMs = 1000;
  cfg.mode      = 0;
  cfg.vScale    = -69.95f;
  cfg.vOffset   = 0.0f;
  cfg.zeroV     = 1.0f;   // DC |mean|: pickup on a noisy adapter averages < 0.1 V
  cfg.zeroVac   = 5.0f;   // AC RMS: pickup ~0.6-0.9 V, open leads ~1.4 V; 24 VAC still detected
  cfg.clampV    = 1.40f;   // 120 VAC capture: gain rises above ~1.4 V on one polarity (2.40 missed it)
  cfg.brThresh  = 1.50f;  // midpoint of closed ~1.33 / open ~1.68 under adapter noise
  cfg.winMs     = 100;
  cfg.stateWins = 2;
  cfg.brTests   = 3;
  cfg.brRestMs  = 5;
  cfg.brAvgN    = 4;
  cfg.lineHz    = 60;
  cfg.vbusPin   = -1;
  cfg.vbusDiv   = 2.0f;
  cfg.vbusThr   = 4.0f;
}

void loadConfig() {
  setDefaults();
  prefs.begin("pwcfg", true);
  for (int i = 0; i < NUM_FIELDS; i++) {
    const ConfigField& f = FIELDS[i];
    if (!prefs.isKey(f.key)) continue;
    switch (f.type) {
      case FT_FLOAT: *(float*)f.ptr = prefs.getFloat(f.key, *(float*)f.ptr); break;
      case FT_INT:   *(int*)f.ptr   = prefs.getInt(f.key, *(int*)f.ptr);     break;
      case FT_BOOL:  *(bool*)f.ptr  = prefs.getBool(f.key, *(bool*)f.ptr);   break;
      case FT_STR:
      case FT_SECRET: prefs.getString(f.key, (char*)f.ptr, (size_t)f.maxV); break;
    }
  }
  prefs.end();
}

void saveConfig() {
  prefs.begin("pwcfg", false);
  for (int i = 0; i < NUM_FIELDS; i++) {
    const ConfigField& f = FIELDS[i];
    switch (f.type) {
      case FT_FLOAT: prefs.putFloat(f.key, *(float*)f.ptr); break;
      case FT_INT:   prefs.putInt(f.key, *(int*)f.ptr);     break;
      case FT_BOOL:  prefs.putBool(f.key, *(bool*)f.ptr);   break;
      case FT_STR:
      case FT_SECRET: prefs.putString(f.key, (const char*)f.ptr); break;
    }
  }
  prefs.end();
}

const ConfigField* findField(const char* key) {
  for (int i = 0; i < NUM_FIELDS; i++)
    if (strcasecmp(FIELDS[i].key, key) == 0) return &FIELDS[i];
  return nullptr;
}

void sendFieldRow(const ConfigField& f) {
  char val[100];
  switch (f.type) {
    case FT_FLOAT: snprintf(val, sizeof(val), "%.6g", *(float*)f.ptr); break;
    case FT_INT:   snprintf(val, sizeof(val), "%d", *(int*)f.ptr);     break;
    case FT_BOOL:  snprintf(val, sizeof(val), "%d", *(bool*)f.ptr ? 1 : 0); break;
    case FT_STR:   strlcpy(val, (const char*)f.ptr, sizeof(val));        break;
    case FT_SECRET: strlcpy(val, ((const char*)f.ptr)[0] ? "***" : "", sizeof(val)); break;
  }
  static const char typeCh[] = { 'F', 'I', 'B', 'S', 'P' };
  sendf("$CFG,%s,%s,%c,%g,%g,%s", f.group, f.key, typeCh[f.type],
        (double)f.minV, (double)f.maxV, val);
}

void dumpConfig() {
  for (int i = 0; i < NUM_FIELDS; i++) {
    sendFieldRow(FIELDS[i]);
    sendf("$CFGHELP,%s,%s", FIELDS[i].key, FIELDS[i].help);
  }
  sendLine("$CFGEND");
}

// Make a usable host name out of NAME (lower-case letters, digits, '-').
void buildHostName() {
  int j = 0;
  for (const char* p = cfg.name; *p && j < (int)sizeof(hostName) - 1; p++) {
    char c = *p;
    if (isalnum((unsigned char)c)) hostName[j++] = tolower((unsigned char)c);
    else if (j > 0 && hostName[j - 1] != '-') hostName[j++] = '-';
  }
  while (j > 0 && hostName[j - 1] == '-') j--;
  hostName[j] = '\0';
  if (!j) strlcpy(hostName, "powerwatch", sizeof(hostName));
}

void applyTimeZone() {
  setenv("TZ", cfg.tz, 1);
  tzset();
}

bool setField(const char* key, const char* value) {
  const ConfigField* f = findField(key);
  if (!f) { sendf("$ERR,unknown key %s", key); return false; }
  switch (f->type) {
    case FT_FLOAT: {
      float v = atof(value);
      v = constrain(v, f->minV, f->maxV);
      *(float*)f->ptr = v;
      break;
    }
    case FT_INT: {
      long v = atol(value);
      v = constrain(v, (long)f->minV, (long)f->maxV);
      *(int*)f->ptr = (int)v;
      break;
    }
    case FT_BOOL: {
      *(bool*)f->ptr = (atoi(value) != 0) || value[0] == 't' || value[0] == 'T' ||
                       value[0] == 'y' || value[0] == 'Y';
      break;
    }
    case FT_STR:
    case FT_SECRET:
      strlcpy((char*)f->ptr, value, (size_t)f->maxV);
      break;
  }
  // Side effects
  if (f->ptr == cfg.name) {
    for (char* p = cfg.name; *p; p++) if (*p == ',' || *p == '=') *p = ' ';
    buildHostName();
  }
  if (f->ptr == cfg.tz) applyTimeZone();
  if (f->ptr == &cfg.vbusPin) {
    usbState = -1; usbPend = -1; usbPendCount = 0;
    if (cfg.vbusPin >= 11 && cfg.vbusPin <= 20)
      sendLine("WARNING: that pin is on ADC2, which the ESP32-S3 cannot read reliably while Wi-Fi is on. Use A5 (GPIO 8).");
  }
  if (f->ptr == cfg.wifiSsid || f->ptr == cfg.wifiPass || f->ptr == &cfg.tcpPort ||
      f->ptr == cfg.apPass)
    sendLine("Note: send !WIFI to reconnect with the new network settings.");
  sendFieldRow(*f);
  return true;
}

// ==================================================================
//  EVENT LOG
// ==================================================================
void eventText(const Event& e, char* buf, size_t n) {
  char d[24];
  fmtDur(e.durS, d, sizeof(d));
  switch (e.type) {
    case EV_BOOT:
      snprintf(buf, n, "Monitor started (fw %s, reset: %s)", FW_VERSION, resetName(e.a));
      break;
    case EV_SUPPLY:
      if (e.a == SUP_PRESENT)
        snprintf(buf, n, "Supply ON %.2f V (was %s for %s)", e.value, stateLabel(e.b), d);
      else
        snprintf(buf, n, "%s (was %s for %s)", stateLabel(e.a), stateLabel(e.b), d);
      break;
    case EV_USB:
      if (e.a) snprintf(buf, n, "Monitor USB power restored, %.2f V (on battery %s)", e.value, d);
      else     snprintf(buf, n, "Monitor USB power LOST, %.2f V (had power %s)", e.value, d);
      break;
    case EV_ALARM:
      snprintf(buf, n, "Alarm %s raised (%.2f)", e.a < AL_COUNT ? ALARM_NAMES[e.a] : "?", e.value);
      break;
    case EV_CLEAR:
      snprintf(buf, n, "Alarm %s cleared after %s", e.a < AL_COUNT ? ALARM_NAMES[e.a] : "?", d);
      break;
    case EV_WIFI:
      snprintf(buf, n, e.a ? "Wi-Fi connected" : "Wi-Fi disconnected");
      break;
    case EV_TIME:
      snprintf(buf, n, "Clock set from NTP");
      break;
    case EV_NTFY:
      snprintf(buf, n, "ntfy delivery failed (code %d)", (int)e.value);
      break;
    case EV_CONFIG:
      snprintf(buf, n, "Settings saved");
      break;
    case EV_LOGCLR:
      snprintf(buf, n, "Log cleared");
      break;
    case EV_ACK:
      snprintf(buf, n, "Alarms acknowledged");
      break;
    case EV_BATT:
      snprintf(buf, n, "Monitor battery below %u%% (%.0f%%)", e.a, e.value);
      break;
    default:
      snprintf(buf, n, "?");
  }
}

void sendEvent(const Event& e) {
  char text[120];
  eventText(e, text, sizeof(text));
  sendf("$EV,%lu,%lu,%lu,%s,%u,%.3f,%lu,%s",
        (unsigned long)e.seq, (unsigned long)e.epoch, (unsigned long)e.upS,
        e.type < EV_COUNT ? EVENT_NAMES[e.type] : "?", (unsigned)e.a,
        e.value, (unsigned long)e.durS, text);
}

void pushEvent(const Event& e) {
  evRing[evHead] = e;
  evHead = (evHead + 1) % LOG_N;
  if (evCount < LOG_N) evCount++;
}

void logEvent(EventType type, uint8_t a, float value, uint32_t durS,
              uint8_t b, bool important) {
  Event e = {};
  e.seq   = ++evSeq;
  e.epoch = epochNow();
  e.upS   = (millis() - bootMs) / 1000;
  e.durS  = durS;
  e.value = value;
  e.type  = type;
  e.a     = a;
  e.b     = b;
  pushEvent(e);
  sendEvent(e);
  logDirty = true;
  if (important) logSaveSoon = true;
}

const Event& eventAt(int i) {           // 0 = oldest
  int start = (evHead - evCount + LOG_N) % LOG_N;
  return evRing[(start + i) % LOG_N];
}

void dumpLog() {
  for (int i = 0; i < evCount; i++) sendEvent(eventAt(i));
  sendf("$LOGEND,%d", evCount);
}

// Flash wear: the newest LOG_PERSIST events (1.5 KB) are written at most every
// 5 minutes, or 30 s after an important event (an alarm, or USB power lost).
// A supply that cycles all day therefore costs ~300 small writes a day.
void saveLog() {
  static Event tmp[LOG_PERSIST];
  int n = min(evCount, LOG_PERSIST);
  for (int i = 0; i < n; i++) tmp[i] = eventAt(evCount - n + i);
  logPrefs.begin("pwlog", false);
  if (n) logPrefs.putBytes("ev", tmp, n * sizeof(Event));
  else   logPrefs.remove("ev");
  logPrefs.putUInt("seq", evSeq);
  logPrefs.end();
  logDirty = false;
  logSaveSoon = false;
  lastLogSaveMs = millis();
}

void loadLog() {
  static Event tmp[LOG_PERSIST];
  logPrefs.begin("pwlog", true);
  size_t len = logPrefs.getBytesLength("ev");
  int n = 0;
  if (len && len % sizeof(Event) == 0 && len <= sizeof(tmp)) {
    logPrefs.getBytes("ev", tmp, len);
    n = len / sizeof(Event);
  }
  evSeq = logPrefs.getUInt("seq", 0);
  logPrefs.end();
  for (int i = 0; i < n; i++) {
    pushEvent(tmp[i]);
    if (tmp[i].seq > evSeq) evSeq = tmp[i].seq;
  }
}

void logSaveTick() {
  if (!logDirty) return;
  uint32_t since = millis() - lastLogSaveMs;
  if (since >= 300000UL || (logSaveSoon && since >= 30000UL)) saveLog();
}

// ==================================================================
//  NTFY (runs in its own task so a slow server never stalls sampling)
// ==================================================================
int ntfyPost(const NtfyMsg& m) {
  HTTPClient http;
  WiFiClientSecure tls;
  WiFiClient plain;
  bool https = strncasecmp(m.url, "https://", 8) == 0;
  bool ok;
  if (https) {
    tls.setInsecure();   // no CA bundle; the topic name is the secret anyway
    ok = http.begin(tls, m.url);
  } else {
    ok = http.begin(plain, m.url);
  }
  if (!ok) return -100;
  http.setConnectTimeout(6000);
  http.setTimeout(8000);
  http.addHeader("Content-Type", "text/plain; charset=utf-8");
  http.addHeader("Title", m.title);
  http.addHeader("Priority", String((int)m.prio));
  if (m.tags[0])  http.addHeader("Tags", m.tags);
  if (m.token[0]) http.addHeader("Authorization", String("Bearer ") + m.token);
  int code = http.POST((uint8_t*)m.body, strlen(m.body));
  http.end();
  return code;
}

// "<NTFYURL>/<topic>" with any trailing '/' on the server removed. The topic
// may be a comma-separated list (ntfy subscribes to several at once).
void ntfyTopicUrl(const char* topic, char* out, size_t n) {
  char base[sizeof(cfg.ntfyUrl)];
  strlcpy(base, cfg.ntfyUrl, sizeof(base));
  size_t bl = strlen(base);
  while (bl && base[bl - 1] == '/') base[--bl] = '\0';
  snprintf(out, n, "%s/%s", base, topic);
}

// The heartbeat topic, if set and not the same as the alerts topic.
bool hbTopicSeparate() {
  return cfg.ntfyHbTopic[0] && strcmp(cfg.ntfyHbTopic, cfg.ntfyTopic) != 0;
}

// Copies the string value of "key" from one ntfy JSON line. Escapes are
// reduced to the escaped character, which is plenty for matching "status?".
bool jsonStr(const char* line, const char* key, char* out, size_t n) {
  char pat[24];
  snprintf(pat, sizeof(pat), "\"%s\":\"", key);
  const char* p = strstr(line, pat);
  if (!p) return false;
  p += strlen(pat);
  size_t i = 0;
  while (*p && *p != '"') {
    if (*p == '\\' && p[1]) p++;
    if (i + 1 < n) out[i++] = *p;
    p++;
  }
  out[i] = '\0';
  return *p == '"';
}

// "status?", "Status", " status! " ... all count.
bool isStatusRequest(const char* msg) {
  char t[16];
  size_t i = 0;
  while (*msg == ' ' || *msg == '\n') msg++;
  while (*msg && i + 1 < sizeof(t)) t[i++] = tolower((unsigned char)*msg++);
  if (*msg) return false;                        // longer than any match
  while (i && strchr(" \n?!.", t[i - 1])) i--;
  t[i] = '\0';
  return !strcmp(t, "status");
}

// Reads the messages posted to both topics since the last good poll (ntfy's
// poll=1 returns its cache and closes) and flags any "status?" for loop(),
// noting which topic it came from so the reply goes back there.
// The windows overlap a little so nothing falls between polls; answered ids
// are remembered so an overlap never answers twice.
void ntfyPollCommands() {
  static char     seen[8][16];
  static int      seenNext = 0;
  static uint32_t lastOkMs = 0;

  // Since the last good poll plus a margin; at boot one interval back. Capped
  // so a long outage doesn't answer requests that are hours old.
  uint32_t spanS = lastOkMs ? (millis() - lastOkMs) / 1000 : (uint32_t)cfg.ntfyCmdS;
  spanS = min<uint32_t>(spanS + 15, 900);

  char topics[sizeof(cfg.ntfyTopic) + sizeof(cfg.ntfyHbTopic)];
  char hbTopic[sizeof(cfg.ntfyHbTopic)];
  strlcpy(hbTopic, cfg.ntfyHbTopic, sizeof(hbTopic));
  if (!cfg.ntfyTopic[0])        strlcpy(topics, hbTopic, sizeof(topics));
  else if (hbTopicSeparate())   snprintf(topics, sizeof(topics), "%s,%s", cfg.ntfyTopic, hbTopic);
  else                          strlcpy(topics, cfg.ntfyTopic, sizeof(topics));
  if (!topics[0]) return;
  char topicUrl[sizeof(cfg.ntfyUrl) + sizeof(topics) + 2], url[sizeof(topicUrl) + 32];
  char token[sizeof(cfg.ntfyToken)];
  ntfyTopicUrl(topics, topicUrl, sizeof(topicUrl));
  snprintf(url, sizeof(url), "%s/json?poll=1&since=%lus", topicUrl, (unsigned long)spanS);
  strlcpy(token, cfg.ntfyToken, sizeof(token));

  HTTPClient http;
  WiFiClientSecure tls;
  WiFiClient plain;
  bool ok;
  if (strncasecmp(url, "https://", 8) == 0) { tls.setInsecure(); ok = http.begin(tls, url); }
  else ok = http.begin(plain, url);
  if (!ok) { ntfyPollCode = -100; return; }
  http.setConnectTimeout(6000);
  http.setTimeout(8000);
  if (token[0]) http.addHeader("Authorization", String("Bearer ") + token);
  int code = http.GET();
  ntfyPollCode = code;
  if (code != 200) { http.end(); return; }
  String body = http.getString();
  http.end();
  lastOkMs = millis();

  // One JSON object per line.
  int start = 0;
  while (start < (int)body.length()) {
    int end = body.indexOf('\n', start);
    if (end < 0) end = body.length();
    String line = body.substring(start, end);
    start = end + 1;
    char ev[16], id[16], msg[64], topic[sizeof(cfg.ntfyHbTopic)];
    if (!jsonStr(line.c_str(), "event", ev, sizeof(ev)) || strcmp(ev, "message")) continue;
    if (!jsonStr(line.c_str(), "message", msg, sizeof(msg)) || !isStatusRequest(msg)) continue;
    if (!jsonStr(line.c_str(), "id", id, sizeof(id))) continue;
    bool dup = false;
    for (auto& s : seen) if (!strcmp(s, id)) dup = true;
    if (dup) continue;
    strlcpy(seen[seenNext], id, sizeof(seen[0]));
    seenNext = (seenNext + 1) % 8;
    bool onHb = hbTopic[0] && jsonStr(line.c_str(), "topic", topic, sizeof(topic)) &&
                !strcmp(topic, hbTopic);
    statusRequested |= onHb ? 2 : 1;
  }
}

void ntfyTask(void*) {
  NtfyMsg m;
  uint32_t backoff = 0;
  uint32_t nextPollMs = millis() + 10000;
  for (;;) {
    // Poll for "status?" when due. Posts and polls share this task, so only one
    // TLS connection is ever open.
    bool pollOn = cfg.ntfyCmdS > 0 && (cfg.ntfyTopic[0] || cfg.ntfyHbTopic[0]);
    uint32_t periodMs = (uint32_t)max(cfg.ntfyCmdS, 5) * 1000UL;
    int32_t left = (int32_t)(nextPollMs - millis());
    if (left > (int32_t)periodMs) { nextPollMs = millis() + periodMs; left = periodMs; }  // NTFYCMDS lowered
    if (pollOn && left <= 0) {
      if (WiFi.status() == WL_CONNECTED) ntfyPollCommands();
      nextPollMs = millis() + periodMs;
      left = periodMs;
    }
    // Wait for a post, waking for the next poll (and every 5 s to see setting changes).
    uint32_t waitMs = pollOn ? min<uint32_t>((uint32_t)max<int32_t>(left, 0), 5000) : 5000;
    if (xQueuePeek(ntfyQ, &m, pdMS_TO_TICKS(waitMs)) != pdTRUE) continue;
    if (WiFi.status() != WL_CONNECTED) { vTaskDelay(pdMS_TO_TICKS(2000)); continue; }
    int code = ntfyPost(m);
    ntfyLastCode = code;
    if (code >= 200 && code < 300) {
      xQueueReceive(ntfyQ, &m, 0);
      ntfySent++;
      backoff = 0;
    } else {
      ntfyFailed++;
      if (code >= 400 && code < 500 && code != 429) {
        xQueueReceive(ntfyQ, &m, 0);      // the server refused it; retrying won't help
        ntfyDropped++;
        backoff = 0;
      } else {
        backoff = backoff ? min<uint32_t>(backoff * 2, 60000) : 2000;
        vTaskDelay(pdMS_TO_TICKS(backoff));
      }
    }
  }
}

// Queue one message for one topic.
bool notifyTo(const char* topic, uint8_t prio, const char* tags, const char* title, const char* body) {
  if (!topic[0] || !ntfyQ) return false;
  static NtfyMsg m;
  memset(&m, 0, sizeof(m));
  ntfyTopicUrl(topic, m.url, sizeof(m.url));
  strlcpy(m.token, cfg.ntfyToken, sizeof(m.token));
  strlcpy(m.title, title, sizeof(m.title));
  strlcpy(m.tags, tags, sizeof(m.tags));
  strlcpy(m.body, body, sizeof(m.body));
  m.prio = prio;
  if (xQueueSend(ntfyQ, &m, 0) != pdTRUE) {
    NtfyMsg old;
    xQueueReceive(ntfyQ, &old, 0);         // full: drop the oldest
    ntfyDropped++;
    xQueueSend(ntfyQ, &m, 0);
  }
  sendf("ntfy queued (%s): %s", topic == cfg.ntfyHbTopic ? "heartbeat" : "alerts", title);
  return true;
}

// Alerts (and everything else except heartbeats and status replies) go to the
// alerts topic AND are copied to the heartbeat topic.
bool notify(uint8_t prio, const char* tags, const char* title, const char* body) {
  bool sent = notifyTo(cfg.ntfyTopic, prio, tags, title, body);
  if (cfg.ntfyHbTopic[0] && (!sent || hbTopicSeparate()))
    sent |= notifyTo(cfg.ntfyHbTopic, prio, tags, title, body);
  return sent;
}

// ==================================================================
//  ALARMS
// ==================================================================
const char* alarmTitle(uint8_t id) {
  switch (id) {
    case AL_LOST:  return "NO V - CONNECTED";
    case AL_OPEN:  return "LEAD OPEN";
    case AL_LOW:   return "UNDERVOLTAGE";
    case AL_HIGH:  return "OVERVOLTAGE";
    case AL_ONMAX: return "SUPPLY STUCK ON";
    case AL_USB:   return "MONITOR ON BATTERY";
    case AL_BATT:  return "MONITOR BATTERY LOW";
    default:       return "ALARM";
  }
}

void battText(char* b, size_t n) {
  if (battFound) snprintf(b, n, "%d%% (%.2f V)", (int)battPct, battVolts);
  else           strlcpy(b, "unknown", n);
}

void sendRaiseNotification(uint8_t id, bool reminder) {
  char title[96], body[360], ts[40], dur[24], bt[32];
  AlarmState& a = alarms[id];
  fmtTime(epochNow(), ts, sizeof(ts));
  fmtDur((millis() - a.condStartMs) / 1000, dur, sizeof(dur));
  battText(bt, sizeof(bt));
  snprintf(title, sizeof(title), "%s%s: %s", reminder ? "[still] " : "", cfg.name, alarmTitle(id));
  uint8_t prio = 4;
  const char* tags = "warning";
  switch (id) {
    case AL_LOST:
      prio = 5; tags = "rotating_light,electric_plug";
      snprintf(body, sizeof(body),
               "No voltage with the leads still connected (the source is off). "
               "Off for %s as of %s. Last reading: %.1f %s.",
               dur, ts, lastPresentValue, kindUnit(lastPresentKind));
      break;
    case AL_OPEN:
      tags = "warning,electric_plug";
      snprintf(body, sizeof(body),
               "The leads read open (%s, bridge %.3f V) for %s as of %s. "
               "The monitor can no longer see the supply - check the connection.",
               bridgeLabel(bridgeAvg), bridgeAvg, dur, ts);
      break;
    case AL_LOW:
      tags = "warning,chart_with_downwards_trend";
      snprintf(body, sizeof(body), "Supply at %.1f %s, below %.1f V for %s (as of %s).",
               lastValue, kindUnit(lastKind), cfg.vLow, dur, ts);
      break;
    case AL_HIGH:
      tags = "warning,chart_with_upwards_trend";
      snprintf(body, sizeof(body), "Supply at %.1f %s%s, above %.1f V for %s (as of %s).",
               lastValue, kindUnit(lastKind),
               lastWin.overRange ? " (input OVER RANGE - reading unreliable)" : "",
               cfg.vHigh, dur, ts);
      break;
    case AL_ONMAX: {
      char lim[24];
      fmtDur(cfg.onMaxS, lim, sizeof(lim));
      prio = 3; tags = "hourglass";
      snprintf(body, sizeof(body), "Supply has been on for %s without turning off (limit %s), as of %s.",
               dur, lim, ts);
      break;
    }
    case AL_USB:
      tags = "battery,warning";
      snprintf(body, sizeof(body), "The monitor lost its own USB power %s ago (as of %s). "
               "Running on battery: %s.", dur, ts, bt);
      break;
    case AL_BATT:
      tags = "battery";
      snprintf(body, sizeof(body), "Monitor battery at %s (limit %d%%), as of %s.", bt, cfg.battLow, ts);
      break;
    default:
      snprintf(body, sizeof(body), "Alarm at %s.", ts);
  }
  notify(prio, tags, title, body);
  a.lastNotifyMs = millis();
}

void sendClearNotification(uint8_t id, uint32_t durS) {
  if (!cfg.ntfyClear) return;
  char title[96], body[360], ts[40], dur[24], bt[32];
  fmtTime(epochNow(), ts, sizeof(ts));
  fmtDur(durS, dur, sizeof(dur));
  battText(bt, sizeof(bt));
  const char* tags = "white_check_mark";
  switch (id) {
    case AL_LOST:
      snprintf(title, sizeof(title), "%s: supply restored", cfg.name);
      snprintf(body, sizeof(body), "Supply back at %s after %s off. Now %.1f %s.",
               ts, dur, lastValue, kindUnit(lastKind));
      tags = "white_check_mark,electric_plug";
      break;
    case AL_OPEN:
      snprintf(title, sizeof(title), "%s: leads reconnected", cfg.name);
      snprintf(body, sizeof(body), "Leads no longer open at %s (open for %s). Supply now %s.",
               ts, dur, stateLabel(supState));
      break;
    case AL_LOW:
    case AL_HIGH:
      snprintf(title, sizeof(title), "%s: voltage back in range", cfg.name);
      snprintf(body, sizeof(body), "Now %.1f %s at %s (out of range for %s).",
               lastValue, kindUnit(lastKind), ts, dur);
      break;
    case AL_ONMAX:
      // The alarm only started once ONMAXS had passed, so add it back for the on-time.
      fmtDur(durS + (uint32_t)cfg.onMaxS, dur, sizeof(dur));
      snprintf(title, sizeof(title), "%s: supply cycled", cfg.name);
      snprintf(body, sizeof(body), "Supply turned off at %s after %s on.", ts, dur);
      break;
    case AL_USB:
      snprintf(title, sizeof(title), "%s: monitor power restored", cfg.name);
      snprintf(body, sizeof(body), "USB power back at %s after %s on battery. Battery %s.",
               ts, dur, bt);
      tags = "white_check_mark,battery";
      break;
    case AL_BATT:
      snprintf(title, sizeof(title), "%s: monitor battery OK", cfg.name);
      snprintf(body, sizeof(body), "Battery back to %s at %s.", bt, ts);
      break;
    default:
      return;
  }
  notify(3, tags, title, body);
}

void raiseAlarm(uint8_t id, float value) {
  AlarmState& a = alarms[id];
  a.active = true;
  a.acked = false;
  a.condStartMs = a.condSince;
  logEvent(EV_ALARM, id, value, 0, 0, true);
  sendf("ALARM %s raised", ALARM_NAMES[id]);
  sendRaiseNotification(id, false);
}

void clearAlarm(uint8_t id, float value, bool silent) {
  AlarmState& a = alarms[id];
  uint32_t endMs = a.clearing ? a.clearSince : millis();
  uint32_t durS = (endMs - a.condStartMs) / 1000;
  a.active = false;
  a.acked = false;
  a.clearing = false;
  logEvent(EV_CLEAR, id, value, durS, 0, true);
  sendf("ALARM %s cleared", ALARM_NAMES[id]);
  if (!silent) sendClearNotification(id, durS);
}

// cond: the alarm condition holds.  clearOk: the "all good" condition holds.
// They are separate so that, e.g., a lead falling off DURING an outage does
// not report the supply as restored (LOST waits for PRESENT, not just "not OFF").
void evalAlarm(uint8_t id, bool enabled, bool cond, bool clearOk,
               uint32_t delayMs, float value) {
  AlarmState& a = alarms[id];
  uint32_t now = millis();
  if (!enabled) {
    if (a.active) clearAlarm(id, value, true);
    a.condOn = false;
    a.clearing = false;
    return;
  }
  if (cond) {
    a.clearing = false;
    if (!a.condOn) { a.condOn = true; a.condSince = now; }
    if (!a.active && now - a.condSince >= delayMs) raiseAlarm(id, value);
  } else {
    a.condOn = false;
    if (a.active && clearOk) {
      if (!a.clearing) { a.clearing = true; a.clearSince = now; }
      if (now - a.clearSince >= (uint32_t)cfg.restoreMs) clearAlarm(id, value, false);
    } else if (a.active) {
      a.clearing = false;
    }
  }
}

void evaluateAlarms() {
  uint32_t now = millis();
  bool present = (supState == SUP_PRESENT);
  bool ovr = lastWin.overRange;

  evalAlarm(AL_LOST, cfg.lostEn, supState == SUP_OFF, present, cfg.lostMs, lastValue);
  evalAlarm(AL_OPEN, cfg.openEn, supState == SUP_OPEN,
            supState == SUP_PRESENT || supState == SUP_OFF, cfg.openMs, bridgeAvg);

  // Clipped readings read LOW, so an over-range window never counts as under.
  bool low   = present && !ovr && cfg.vLow > 0 && lastValue < cfg.vLow;
  bool lowOk = present && (ovr || lastValue >= cfg.vLow + cfg.limHyst);
  evalAlarm(AL_LOW, cfg.vLow > 0, low, lowOk, cfg.limMs, lastValue);

  bool high   = present && cfg.vHigh > 0 && (ovr || lastValue > cfg.vHigh);
  bool highOk = present && !ovr && lastValue <= cfg.vHigh - cfg.limHyst;
  evalAlarm(AL_HIGH, cfg.vHigh > 0, high, highOk, cfg.limMs, lastValue);

  bool stuck = present && cfg.onMaxS > 0 && (now - supSinceMs) >= (uint32_t)cfg.onMaxS * 1000UL;
  evalAlarm(AL_ONMAX, cfg.onMaxS > 0, stuck, !present && supState != SUP_UNKNOWN, 0, lastValue);

  evalAlarm(AL_USB, cfg.usbEn && cfg.vbusPin >= 0, usbState == 0, usbState == 1,
            cfg.usbMs, vbusV);

  bool bl = battFound && cfg.battLow > 0 && battPct < cfg.battLow;
  evalAlarm(AL_BATT, battFound && cfg.battLow > 0, bl, battPct >= cfg.battLow + 5, 10000, battPct);

  // Reminders for unacknowledged alarms.
  if (cfg.remindMin > 0) {
    for (int i = 0; i < AL_COUNT; i++) {
      AlarmState& a = alarms[i];
      if (a.active && !a.acked &&
          now - a.lastNotifyMs >= (uint32_t)cfg.remindMin * 60000UL)
        sendRaiseNotification(i, true);
    }
  }
}

void alarmList(char* b, size_t n) {
  b[0] = '\0';
  for (int i = 0; i < AL_COUNT; i++) {
    if (!alarms[i].active) continue;
    if (b[0]) strlcat(b, "+", n);
    strlcat(b, ALARM_NAMES[i], n);
  }
  if (!b[0]) strlcpy(b, "-", n);
}

int activeAlarmCount() {
  int c = 0;
  for (int i = 0; i < AL_COUNT; i++) if (alarms[i].active) c++;
  return c;
}

// ==================================================================
//  MEASUREMENT
// ==================================================================
// One window of continuous-mode sampling with the bridge OFF.
void runWindow(Window& w) {
  digitalWrite(VBRIDGE_PIN, BRIDGE_OFF);
  uint8_t g = gainIdx;
  ads.setGain(kGainLevels[g]);
  ads.setDataRate(RATE_ADS1015_3300SPS);
  ads.startADCReading(ADS1X15_REG_CONFIG_MUX_DIFF_0_1, /*continuous=*/true);
  delayMicroseconds(700);                 // first conversions at the new gain

  const float lsbV  = kGainFactors[g] / 1000.0f;
  const uint32_t winUs = (uint32_t)cfg.winMs * 1000UL;
  double sum = 0, sumSq = 0;
  float  peak = 0;
  int    maxC = 0, n = 0;
  bool   railed = false, overRange = false;
  uint32_t t0 = micros(), next = 0;
  for (;;) {
    uint32_t t = micros() - t0;
    if (t >= winUs) break;
    if (t < next) continue;
    next = t + SAMPLE_STEP_US;
    int16_t c = ads.getLastConversionResults();
    int ac = abs(c);
    if (ac > maxC) maxC = ac;
    if (ac >= ADC_COUNT_CLIP) railed = true;
    float adcV = c * lsbV;
    if (fabsf(adcV) >= cfg.clampV) overRange = true;
    float v = adcV * cfg.vScale + cfg.vOffset;
    sum += v;
    sumSq += (double)v * v;
    if (fabsf(v) > peak) peak = fabsf(v);
    n++;
  }

  // Range for the next window.  A railed reading means this window's numbers
  // are wrong: jump straight to the widest range and discard the window.
  if (railed)                                        gainIdx = 0;
  else if (maxC > ADC_COUNT_HIGH && gainIdx > 0)     gainIdx--;
  else if (maxC < ADC_COUNT_LOW && gainIdx < NUM_GAINS - 1) gainIdx++;

  w.valid     = (n > 0) && !(railed && g != 0);
  w.n         = n;
  w.gainUsed  = g;
  w.overRange = overRange || railed;
  if (n > 0) {
    w.mean  = sum / n;
    w.rms   = sqrt(sumSq / n);
    float acSq = w.rms * w.rms - w.mean * w.mean;
    w.acRms = acSq > 0 ? sqrtf(acSq) : 0.0f;
    w.peak  = peak;
  }
}

// One bridge test, exactly as ClosedOrFloat() in the voltmeter sketch.
// One short bridge pulse, as ClosedOrFloat() in the voltmeter sketch:
// bridge ON, one single-shot read (~0.6 ms), bridge OFF.
float bridgePulse() {
  digitalWrite(VBRIDGE_PIN, BRIDGE_ON);
  ads.setDataRate(RATE_ADS1015_3300SPS);
  ads.setGain(GAIN_TWO);
  float bv = ads.readADC_Differential_0_1() * (GAIN_FACTOR_2 / 1000.0f);
  digitalWrite(VBRIDGE_PIN, BRIDGE_OFF);
  return bv;
}

PulseClock pulseClock() {
  PulseClock c;
  c.t0 = micros();
  c.k = 0;
  c.stepUs = (cfg.brAvgN > 1) ? 1000000UL / ((uint32_t)cfg.lineHz * cfg.brAvgN)
                              : (uint32_t)cfg.brRestMs * 1000UL + 700;
  return c;
}

float pulseAt(PulseClock& c) {
  uint32_t due = c.k++ * c.stepUs;
  while ((uint32_t)(micros() - c.t0) < due) { }
  return bridgePulse();
}

// One test = the mean of BRAVGN pulses spread over one line cycle.
float testFrom(PulseClock& c) {
  int n = max(cfg.brAvgN, 1);
  float sum = 0;
  for (int i = 0; i < n; i++) sum += pulseAt(c);
  return sum / n;
}

// One test as configured, with the discarded lead-in pulse (for !BRIDGE).
float bridgeTestOnce() {
  PulseClock c = pulseClock();
  pulseAt(c);
  return testFrom(c);
}

// Lead test for a 0 V window.  Returns true when closed.
bool runBridgeTests() {
  PulseClock c = pulseClock();
  pulseAt(c);                             // discarded: its rest was the whole window
  for (int i = 0; i < cfg.brTests; i++) {
    float bv = testFrom(c);
    bridgeV = bv;
    bridgeAvg += (fabsf(bv) - bridgeAvg) / 10.0f;
    if (fabsf(bv) < cfg.brThresh) closedConf = min(closedConf + 1.0f, 10.0f);
    else                          closedConf = max(closedConf - 1.0f, 0.0f);
  }
  return closedConf > 5.0f;
}

void processWindow(const Window& w) {
  lastWin = w;
  // DC on the mean, AC on the AC RMS: mains pickup is AC with a ~0 mean.
  bool dcOn = fabsf(w.mean) > cfg.zeroV;
  bool acOn = cfg.mode != 1 && w.acRms > cfg.zeroVac;
  bool present = dcOn || acOn || w.overRange;
  Kind k = KIND_NONE;
  if (present) {
    if (w.acRms > 0.5f * fabsf(w.mean)) k = KIND_AC;
    else k = (w.mean >= 0) ? KIND_DC_POS : KIND_DC_NEG;
  }
  float value;
  if (cfg.mode == 1)      value = fabsf(w.mean);
  else if (cfg.mode == 2) value = w.rms;
  else                    value = (k == KIND_AC) ? w.rms : fabsf(w.mean);
  lastKind   = k;
  lastValue  = value;
  lastSigned = (k == KIND_AC) ? w.rms : w.mean;
  if (present) { lastPresentValue = value; lastPresentKind = k; }

  SupplyState raw = present ? SUP_PRESENT : (runBridgeTests() ? SUP_OFF : SUP_OPEN);

  if (raw == supState) { pendCount = 0; return; }
  if (raw != pendState) { pendState = raw; pendCount = 0; }
  if (++pendCount < cfg.stateWins && supState != SUP_UNKNOWN) return;

  uint32_t now = millis();
  SupplyState prev = supState;
  uint32_t durS = (now - supSinceMs) / 1000;
  supState = raw;
  supSinceMs = now;
  pendCount = 0;
  if (raw == SUP_PRESENT && prev == SUP_OFF) cycles++;
  logEvent(EV_SUPPLY, raw, present ? value : bridgeAvg, durS, prev,
           raw != SUP_PRESENT);
}

void readVbus() {
  if (cfg.vbusPin < 0) { usbState = -1; return; }
  uint32_t mv = 0;
  for (int i = 0; i < 4; i++) mv += analogReadMilliVolts(cfg.vbusPin);
  vbusV = (mv / 4.0f) / 1000.0f * cfg.vbusDiv;
  int now = (vbusV > cfg.vbusThr) ? 1 : 0;
  if (usbState < 0) { usbState = now; usbSinceMs = millis(); return; }
  if (now == usbState) { usbPendCount = 0; return; }
  if (now != usbPend) { usbPend = now; usbPendCount = 0; }
  if (++usbPendCount < 3) return;
  uint32_t durS = (millis() - usbSinceMs) / 1000;
  usbState = now;
  usbSinceMs = millis();
  usbPendCount = 0;
  logEvent(EV_USB, now, vbusV, durS, 0, now == 0);
}

void readBattery() {
  if (!battFound || millis() - lastBattMs < 5000) return;
  lastBattMs = millis();
  battPct   = constrain(batt.cellPercent(), 0.0f, 100.0f);
  battVolts = batt.cellVoltage();
}

// ==================================================================
//  STATUS LINE
// ==================================================================
void sendStatus() {
  char al[48], ip[20];
  alarmList(al, sizeof(al));
  const char* wifi;
  if (apMode)      { wifi = "AP";   strlcpy(ip, WiFi.softAPIP().toString().c_str(), sizeof(ip)); }
  else if (wifiUp) { wifi = "STA";  strlcpy(ip, WiFi.localIP().toString().c_str(), sizeof(ip)); }
  else             { wifi = "DOWN"; strlcpy(ip, "-", sizeof(ip)); }
  const char* usb = (usbState < 0) ? "-" : (usbState ? "1" : "0");
  sendf("$STAT,fw=%s,name=%s,up=%lu,time=%lu,sup=%s,since=%lu,kind=%s,v=%.3f,sv=%.3f,"
        "mean=%.3f,rms=%.3f,peak=%.3f,n=%d,gain=%u,ovr=%d,bridge=%.4f,bavg=%.4f,conf=%d,"
        "rlabel=%s,cycles=%lu,usb=%s,vbus=%.2f,batt=%.0f,bv=%.3f,wifi=%s,ip=%s,rssi=%d,"
        "host=%s,port=%d,ntp=%d,alarms=%s,ntfy=%d,ntfyq=%d,ntfyok=%lu,ntfyfail=%lu,ntfycode=%d,ntfypoll=%d",
        FW_VERSION, cfg.name,
        (unsigned long)((millis() - bootMs) / 1000), (unsigned long)epochNow(),
        stateName(supState), (unsigned long)((millis() - supSinceMs) / 1000),
        kindName(lastKind), lastValue, lastSigned,
        lastWin.mean, lastWin.rms, lastWin.peak, lastWin.n, (unsigned)lastWin.gainUsed,
        lastWin.overRange ? 1 : 0, bridgeV, bridgeAvg, (int)closedConf,
        bridgeLabel(bridgeAvg), (unsigned long)cycles,
        usb, vbusV, battFound ? battPct : -1.0f, battVolts,
        wifi, ip, wifiUp ? (int)WiFi.RSSI() : 0, hostName, cfg.tcpPort,
        epochNow() ? 1 : 0, al, (cfg.ntfyTopic[0] || cfg.ntfyHbTopic[0]) ? 1 : 0,
        ntfyQ ? (int)uxQueueMessagesWaiting(ntfyQ) : 0,
        (unsigned long)ntfySent, (unsigned long)ntfyFailed, (int)ntfyLastCode,
        (int)ntfyPollCode);
}

// ==================================================================
//  WI-FI / TCP
// ==================================================================
void wifiStart() {
  for (int i = 0; i < MAX_CLIENTS; i++) if (clients[i]) clients[i].stop();
  server.end();
  WiFi.disconnect(true);
  WiFi.softAPdisconnect(true);
  delay(100);
  WiFi.persistent(false);
  WiFi.setHostname(hostName);
  wifiUp = false;
  if (cfg.wifiSsid[0]) {
    apMode = false;
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);               // mains-powered: favour responsiveness
    WiFi.setAutoReconnect(true);
    WiFi.begin(cfg.wifiSsid, cfg.wifiPass);
    sendf("Wi-Fi: joining \"%s\"", cfg.wifiSsid);
  } else {
    apMode = true;
    WiFi.mode(WIFI_AP);
    bool open = strlen(cfg.apPass) < 8;
    WiFi.softAP(apName, open ? nullptr : cfg.apPass);
    sendf("Wi-Fi: no network set; access point \"%s\" (%s) at %s, port %d",
          apName, open ? "open" : "password APPASS",
          WiFi.softAPIP().toString().c_str(), cfg.tcpPort);
  }
  server.begin(cfg.tcpPort);
  server.setNoDelay(true);
}

void wifiTick() {
  if (apMode) return;
  bool up = (WiFi.status() == WL_CONNECTED);
  if (up != wifiUp) {
    wifiUp = up;
    logEvent(EV_WIFI, up ? 1 : 0, up ? WiFi.RSSI() : 0, 0);
    if (up) {
      sendf("Wi-Fi: connected, %s:%d (%s.local), RSSI %d",
            WiFi.localIP().toString().c_str(), cfg.tcpPort, hostName, WiFi.RSSI());
      if (!timeStarted) {
        configTzTime(cfg.tz, "pool.ntp.org", "time.google.com", "time.nist.gov");
        timeStarted = true;
      }
      if (!mdnsStarted && MDNS.begin(hostName)) {
        MDNS.addService("powerwatch", "tcp", cfg.tcpPort);
        mdnsStarted = true;
      }
    }
  }
  if (!timeLogged && epochNow()) {
    timeLogged = true;
    logEvent(EV_TIME, 0, 0, 0);
  }
}

void serviceTcp() {
  WiFiClient nc = server.accept();
  if (nc) {
    int slot = -1;
    for (int i = 0; i < MAX_CLIENTS; i++)
      if (!clients[i] || !clients[i].connected()) { slot = i; break; }
    if (slot < 0) {
      nc.print("$ERR,too many clients\n");
      nc.stop();
    } else {
      if (clients[slot]) clients[slot].stop();
      clients[slot] = nc;
      clients[slot].setNoDelay(true);
      cliLen[slot] = 0;
      sendf("$HELLO,PowerWatch,%s,%s", FW_VERSION, cfg.name);
    }
  }
  for (int i = 0; i < MAX_CLIENTS; i++) {
    if (!clients[i]) continue;
    if (!clients[i].connected()) { clients[i].stop(); continue; }
    while (clients[i].available()) {
      char c = clients[i].read();
      if (c == '\n' || c == '\r') {
        if (cliLen[i]) { cliBuf[i][cliLen[i]] = '\0'; cliLen[i] = 0; handleLine(cliBuf[i]); }
      } else if (cliLen[i] < (int)sizeof(cliBuf[i]) - 1) {
        cliBuf[i][cliLen[i]++] = c;
      }
    }
  }
}

void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (serLen) { serBuf[serLen] = '\0'; serLen = 0; handleLine(serBuf); }
    } else if (serLen < (int)sizeof(serBuf) - 1) {
      serBuf[serLen++] = c;
    }
  }
}

// ==================================================================
//  COMMANDS
// ==================================================================
void sendHelp() {
  sendLine("PowerWatch commands: !STATUS !STREAM[,0|1] !LOG !LOGCLR !CFG !SET,KEY,value "
           "!SAVE !DEFAULTS !WIFI !NTFYTEST !ACK !BRIDGE !RAW[,gain] !REBOOT !HELP");
}

void sendTestNotification() {
  char title[96], body[360], ts[40], bt[32];
  fmtTime(epochNow(), ts, sizeof(ts));
  battText(bt, sizeof(bt));
  snprintf(title, sizeof(title), "%s: test notification", cfg.name);
  snprintf(body, sizeof(body),
           "Test at %s. Supply %s %.1f %s. Monitor power: %s. Battery %s.",
           ts, stateLabel(supState), lastValue, kindUnit(lastKind),
           usbState < 0 ? "not sensed" : (usbState ? "USB" : "BATTERY"), bt);
  if (!notify(3, "test_tube", title, body)) sendLine("$ERR,no ntfy topic set (NTFYTOPIC or NTFYHBTOPIC)");
  else sendLine("$OK,NTFYTEST");
}

// One-paragraph status for the "status?" reply and the heartbeat.
void statusText(char* body, size_t n) {
  char ts[40], dur[24], up[24], bt[32], al[120] = "", leads[64] = "";
  fmtTime(epochNow(), ts, sizeof(ts));
  fmtDur((millis() - supSinceMs) / 1000, dur, sizeof(dur));
  fmtDur((millis() - bootMs) / 1000, up, sizeof(up));
  battText(bt, sizeof(bt));
  for (int i = 0; i < AL_COUNT; i++) {
    if (!alarms[i].active) continue;
    if (al[0]) strlcat(al, ", ", sizeof(al));
    strlcat(al, alarmTitle(i), sizeof(al));
  }
  // The bridge only runs at 0 V, so its reading means nothing while the supply is on.
  if (supState != SUP_PRESENT)
    snprintf(leads, sizeof(leads), " Leads %s (bridge %.2f V).", bridgeLabel(bridgeAvg), bridgeAvg);
  snprintf(body, n,
           "%s %.1f %s%s for %s.%s Alarms: %s. Monitor power: %s, battery %s. "
           "Up %s, Wi-Fi %d dBm. As of %s.",
           stateLabel(supState), lastValue, kindUnit(lastKind),
           lastWin.overRange ? " (over range)" : "", dur, leads, al[0] ? al : "none",
           usbState < 0 ? "not sensed" : (usbState ? "USB" : "BATTERY"), bt,
           up, wifiUp ? (int)WiFi.RSSI() : 0, ts);
}

// Reply to a "status?" (see ntfyPollCommands()) on the topic(s) it came from:
// bit 0 = alerts topic, bit 1 = heartbeat topic.
void sendStatusReply(uint8_t topics) {
  char title[96], body[360];
  snprintf(title, sizeof(title), "%s: status", cfg.name);
  statusText(body, sizeof(body));
  const char* tags = activeAlarmCount() ? "clipboard,warning" : "clipboard";
  if (((topics & 1) || ((topics & 2) && !hbTopicSeparate())) && cfg.ntfyTopic[0])
    notifyTo(cfg.ntfyTopic, 3, tags, title, body);
  if ((topics & 2) && hbTopicSeparate()) notifyTo(cfg.ntfyHbTopic, 3, tags, title, body);
  sendLine("ntfy: answered a \"status?\" request");
}

// "I'm alive" every HBMIN minutes, to the heartbeat topic only. Low priority
// (no sound) unless an alarm is active.
void heartbeatTick() {
  if (!cfg.ntfyHbTopic[0] || cfg.hbMin <= 0 || !wifiUp) return;
  if (millis() - lastHbMs < (uint32_t)cfg.hbMin * 60000UL) return;
  lastHbMs = millis();
  char title[96], body[360];
  snprintf(title, sizeof(title), "%s: alive", cfg.name);
  strlcpy(body, "I'm alive. ", sizeof(body));
  statusText(body + strlen(body), sizeof(body) - strlen(body));
  bool al = activeAlarmCount() > 0;
  notifyTo(cfg.ntfyHbTopic, al ? 3 : 2, al ? "green_heart,warning" : "green_heart", title, body);
}

// One notification each time the battery drops below a BATTSTEPS level
// (e.g. 75, 50, 25). A level re-arms once the battery is 3% back above it.
// The first reading after boot only sets the starting point.
void battStepsTick() {
  static uint32_t seenMs = 0;
  static char     seenCfg[sizeof(cfg.battSteps)] = "";
  static int      below = -1;               // how many levels we are under
  if (!battFound || lastBattMs == seenMs) return;
  seenMs = lastBattMs;
  if (strcmp(seenCfg, cfg.battSteps)) { strlcpy(seenCfg, cfg.battSteps, sizeof(seenCfg)); below = -1; }

  int steps[8], n = 0;                       // parsed, sorted high to low
  for (const char* p = cfg.battSteps; *p && n < 8; ) {
    int v = atoi(p);
    if (v > 0 && v < 100) {
      int i = n++;
      while (i > 0 && steps[i - 1] < v) { steps[i] = steps[i - 1]; i--; }
      steps[i] = v;
    }
    p = strchr(p, ',');
    if (!p) break;
    p++;
  }
  if (!n) { below = -1; return; }

  int cnt = 0, cntHyst = 0;
  for (int i = 0; i < n; i++) {
    if (battPct < steps[i]) cnt++;
    if (battPct < steps[i] + 3) cntHyst++;
  }
  if (below < 0) { below = cnt; return; }
  if (cnt > below) {
    int lvl = steps[cnt - 1];
    below = cnt;
    char title[96], body[200], ts[40], bt[32];
    fmtTime(epochNow(), ts, sizeof(ts));
    battText(bt, sizeof(bt));
    snprintf(title, sizeof(title), "%s: monitor battery below %d%%", cfg.name, lvl);
    snprintf(body, sizeof(body), "Battery %s as of %s. Monitor power: %s. Supply %s.",
             bt, ts, usbState < 0 ? "not sensed" : (usbState ? "USB" : "BATTERY"),
             stateLabel(supState));
    logEvent(EV_BATT, (uint8_t)lvl, battPct, 0);
    notify(lvl <= 25 ? 5 : (lvl <= 50 ? 4 : 3), "battery", title, body);
  } else if (cntHyst < below) {
    below = cntHyst;                         // recharged past a level: re-arm it
  }
}

void handleLine(char* line) {
  while (*line == ' ') line++;
  if (line[0] != '!') {
    if (line[0]) sendHelp();
    return;
  }
  char* cmd = line + 1;
  char* arg = strchr(cmd, ',');
  if (arg) *arg++ = '\0';
  for (char* p = cmd; *p; p++) *p = toupper((unsigned char)*p);

  if (!strcmp(cmd, "HELP")) {
    sendHelp();
  } else if (!strcmp(cmd, "STATUS") || !strcmp(cmd, "?")) {
    sendStatus();
  } else if (!strcmp(cmd, "STREAM")) {
    streamOn = arg ? atoi(arg) != 0 : !streamOn;
    sendf("$OK,STREAM,%d", streamOn ? 1 : 0);
  } else if (!strcmp(cmd, "LOG")) {
    dumpLog();
  } else if (!strcmp(cmd, "LOGCLR")) {
    evHead = evCount = 0;
    logEvent(EV_LOGCLR, 0, 0, 0);
    saveLog();
    sendLine("$OK,LOGCLR");
  } else if (!strcmp(cmd, "CFG")) {
    dumpConfig();
  } else if (!strcmp(cmd, "SET")) {
    // !SET,KEY,value -- the value is everything after the second comma, so
    // passwords and time zones may contain commas.
    if (!arg) { sendLine("$ERR,usage !SET,KEY,value"); return; }
    char* val = strchr(arg, ',');
    if (val) *val++ = '\0'; else val = (char*)"";
    setField(arg, val);
  } else if (!strcmp(cmd, "SAVE")) {
    saveConfig();
    logEvent(EV_CONFIG, 0, 0, 0);
    sendLine("$OK,SAVE");
  } else if (!strcmp(cmd, "DEFAULTS")) {
    setDefaults();
    buildHostName();
    applyTimeZone();
    sendLine("$OK,DEFAULTS (not saved; !SAVE to keep, !WIFI to apply network settings)");
    dumpConfig();
  } else if (!strcmp(cmd, "WIFI")) {
    sendLine("$OK,WIFI");
    wifiStart();
  } else if (!strcmp(cmd, "NTFYTEST")) {
    sendTestNotification();
  } else if (!strcmp(cmd, "ACK")) {
    bool any = false;
    for (int i = 0; i < AL_COUNT; i++) if (alarms[i].active) { alarms[i].acked = true; any = true; }
    if (any) logEvent(EV_ACK, 0, 0, 0);
    sendLine("$OK,ACK");
  } else if (!strcmp(cmd, "BRIDGE")) {
    if (supState == SUP_PRESENT) sendLine("Note: supply present - the bridge reading is meaningless now");
    // $BRIDGE,<test as configured>,<label>,<single pulse>,<min pulse>,<max pulse>
    float bv = bridgeTestOnce();
    delay(cfg.brRestMs);
    float b1 = bridgePulse();
    PulseClock c = pulseClock();
    pulseAt(c);
    float lo = 99, hi = -99;
    for (int i = 0; i < max(cfg.brAvgN, 1); i++) { float x = pulseAt(c); lo = min(lo, x); hi = max(hi, x); }
    sendf("$BRIDGE,%.4f,%s,%.4f,%.4f,%.4f", bv, bridgeLabel(bv), b1, lo, hi);
  } else if (!strcmp(cmd, "RAW")) {
    // One window at the current (or given) gain, bridge off, raw counts out.
    static int16_t rawBuf[700];
    uint8_t g = arg ? (uint8_t)constrain(atoi(arg), 0, NUM_GAINS - 1) : gainIdx;
    digitalWrite(VBRIDGE_PIN, BRIDGE_OFF);
    ads.setGain(kGainLevels[g]);
    ads.setDataRate(RATE_ADS1015_3300SPS);
    ads.startADCReading(ADS1X15_REG_CONFIG_MUX_DIFF_0_1, /*continuous=*/true);
    delayMicroseconds(700);
    const uint32_t winUs = (uint32_t)cfg.winMs * 1000UL;
    int n = 0;
    uint32_t t0 = micros(), next = 0;
    while (n < 700) {
      uint32_t t = micros() - t0;
      if (t >= winUs) break;
      if (t < next) continue;
      next = t + SAMPLE_STEP_US;
      rawBuf[n++] = ads.getLastConversionResults();
    }
    sendf("$RAW,%u,%.4f,%d,%lu", g, kGainFactors[g], n, (unsigned long)SAMPLE_STEP_US);
    char line[200];
    for (int i = 0; i < n; i += 25) {
      int len = snprintf(line, sizeof(line), "$RAWD");
      for (int j = i; j < n && j < i + 25; j++)
        len += snprintf(line + len, sizeof(line) - len, ",%d", rawBuf[j]);
      sendLine(line);
    }
    sendLine("$RAWEND");
  } else if (!strcmp(cmd, "REBOOT")) {
    sendLine("$OK,REBOOT");
    if (logDirty) saveLog();
    delay(200);
    ESP.restart();
  } else {
    sendf("$ERR,unknown command %s", cmd);
  }
}

// ==================================================================
//  DISPLAY
// ==================================================================
// Redraw a text row only when it changes; padded with background colour so
// there is no flicker.
void drawRow(int y, uint8_t size, uint16_t fg, uint16_t bg, const char* text,
             char* prev, size_t prevLen, int x) {
  if (strncmp(text, prev, prevLen) == 0) return;
  strlcpy(prev, text, prevLen);
  int cols = (240 - x) / (6 * size);
  char buf[48];
  snprintf(buf, sizeof(buf), "%-*.*s", cols, cols, text);
  tft.setTextSize(size);
  tft.setTextColor(fg, bg);
  tft.setCursor(x, y);
  tft.print(buf);
}

void updateDisplay() {
  static char pHead[48], pVal[48], pState[48], pDur[48], pPow[48], pAlarm[48], pNet[48];
  static uint16_t pStateBg = 0xFFFF, pValFg = 0;
  char line[64], d[24];

  // Header: name + network
  if (apMode) snprintf(line, sizeof(line), "%-14.14s AP %s", cfg.name, WiFi.softAPIP().toString().c_str());
  else if (wifiUp) snprintf(line, sizeof(line), "%-14.14s %s", cfg.name, WiFi.localIP().toString().c_str());
  else snprintf(line, sizeof(line), "%-14.14s NO WI-FI", cfg.name);
  drawRow(4, 1, COL_VALUE, COL_HEADER, line, pHead, sizeof(pHead));

  // Big reading
  uint16_t valFg = COL_VALUE;
  if (supState == SUP_PRESENT) {
    // Over range: still show the reading, marked "~": past the linear range it can read
    // high (one polarity expands) or low (the other clips), so it is only approximate.
    if (lastWin.overRange) snprintf(line, sizeof(line), "~%6.1f %s", lastSigned, lastKind == KIND_AC ? "VAC" : "VDC");
    else snprintf(line, sizeof(line), "%7.2f %s", lastSigned, lastKind == KIND_AC ? "VAC" : "VDC");
    if (alarms[AL_LOW].active || alarms[AL_HIGH].active || lastWin.overRange) valFg = COL_WARN;
  } else {
    snprintf(line, sizeof(line), "   0 V");
    valFg = COL_LABEL;
  }
  if (valFg != pValFg) { pVal[0] = '\0'; pValFg = valFg; }
  drawRow(24, 3, valFg, COL_BG, line, pVal, sizeof(pVal));

  // Supply state badge
  uint16_t bg;
  const char* st;
  switch (supState) {
    case SUP_PRESENT: bg = COL_OK_BG;   st = "SUPPLY ON";  break;
    case SUP_OFF:     bg = COL_OFF_BG;  st = "NO V - CONNECTED"; break;
    case SUP_OPEN:    bg = COL_OPEN_BG; st = "LEAD OPEN";  break;
    default:          bg = COL_UNK_BG;  st = "STARTING";   break;
  }
  if (bg != pStateBg) {
    tft.fillRect(0, 54, 240, 22, bg);
    pState[0] = '\0';
    pStateBg = bg;
  }
  drawRow(58, 2, COL_TEXT, bg, st, pState, sizeof(pState), 8);

  // Time in state (+ cycles)
  fmtDur((millis() - supSinceMs) / 1000, d, sizeof(d));
  if (supState == SUP_OPEN || supState == SUP_OFF)
    snprintf(line, sizeof(line), "for %s  bridge %s", d, bridgeLabel(bridgeAvg));
  else
    snprintf(line, sizeof(line), "for %s  cycles %lu", d, (unsigned long)cycles);
  drawRow(80, 1, COL_LABEL, COL_BG, line, pDur, sizeof(pDur));

  // Own power
  uint16_t powFg = COL_LABEL;
  char bt[16];
  if (battFound) snprintf(bt, sizeof(bt), "batt %d%%", (int)battPct); else strlcpy(bt, "batt --", sizeof(bt));
  if (usbState < 0)       snprintf(line, sizeof(line), "Power: not sensed   %s", bt);
  else if (usbState == 1) snprintf(line, sizeof(line), "Power: USB %.2f V   %s", vbusV, bt);
  else { snprintf(line, sizeof(line), "Power: ON BATTERY   %s", bt); powFg = COL_WARN; }
  static uint16_t pPowFg = 0;
  if (powFg != pPowFg) { pPow[0] = '\0'; pPowFg = powFg; }
  drawRow(94, 1, powFg, COL_BG, line, pPow, sizeof(pPow));

  // Alarms
  char al[48];
  alarmList(al, sizeof(al));
  uint16_t alFg = activeAlarmCount() ? COL_ALARM : COL_LABEL;
  if (activeAlarmCount()) snprintf(line, sizeof(line), "ALARM: %s", al);
  else strlcpy(line, "No alarms", sizeof(line));
  static uint16_t pAlFg = 0;
  if (alFg != pAlFg) { pAlarm[0] = '\0'; pAlFg = alFg; }
  drawRow(108, 1, alFg, COL_BG, line, pAlarm, sizeof(pAlarm));

  // Clock + notification status
  char ts[40];
  uint32_t ep = epochNow();
  if (ep) {
    time_t t = ep;
    struct tm tmv;
    localtime_r(&t, &tmv);
    strftime(ts, sizeof(ts), "%H:%M:%S", &tmv);
  } else {
    strlcpy(ts, "--:--:--", sizeof(ts));
  }
  if (!cfg.ntfyTopic[0] && !cfg.ntfyHbTopic[0])
    snprintf(line, sizeof(line), "%s  ntfy off", ts);
  else
    snprintf(line, sizeof(line), "%s  ntfy q%d ok%lu fail%lu", ts,
             ntfyQ ? (int)uxQueueMessagesWaiting(ntfyQ) : 0,
             (unsigned long)ntfySent, (unsigned long)ntfyFailed);
  drawRow(122, 1, COL_LABEL, COL_BG, line, pNet, sizeof(pNet));
}

void updatePixel() {
  static uint32_t prevColor = 0xFFFFFFFF;
  uint32_t c = 0;
  if (activeAlarmCount())  c = pixel.Color(40, 0, 0);
  else if (usbState == 0)  c = pixel.Color(30, 12, 0);
  if (c == prevColor) return;
  prevColor = c;
  pixel.setPixelColor(0, c);
  pixel.show();
}

// ==================================================================
//  SETUP / LOOP
// ==================================================================
void setup() {
  bootMs = millis();
  Serial.begin(115200);
  // Short, not 0: TinyUSB CDC treats 0 as "already timed out" and sends nothing.
  // A closed port returns at once anyway; this only caps a stall when the host stops reading.
  Serial.setTxTimeoutMs(10);
  delay(300);

  bootReason = (uint8_t)esp_reset_reason();

  pinMode(TFT_BACKLITE, OUTPUT);
  digitalWrite(TFT_BACKLITE, HIGH);
  pinMode(TFT_I2C_POWER, OUTPUT);
  digitalWrite(TFT_I2C_POWER, HIGH);
#ifdef NEOPIXEL_POWER
  pinMode(NEOPIXEL_POWER, OUTPUT);
  digitalWrite(NEOPIXEL_POWER, NEOPIXEL_POWER_ON);
#endif
  delay(10);

  pinMode(VBRIDGE_PIN, OUTPUT);
  digitalWrite(VBRIDGE_PIN, BRIDGE_OFF);

  tft.init(135, 240);
  tft.setRotation(3);
  tft.fillScreen(COL_BG);
  tft.fillRect(0, 0, 240, 16, COL_HEADER);
  tft.setTextSize(2);
  tft.setTextColor(COL_VALUE, COL_BG);
  tft.setCursor(8, 40);
  tft.print("PowerWatch " FW_VERSION);

  pixel.begin();
  pixel.clear();
  pixel.show();

  loadConfig();
  buildHostName();
  applyTimeZone();
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  snprintf(apName, sizeof(apName), "PowerWatch-%02X%02X", mac[4], mac[5]);

  Wire.begin();
  Wire.setClock(1000000);                // as the voltmeter sketch (ISO1540 is 1 MHz-capable)
  while (!ads.begin(0x48, &Wire)) {
    sendLine("ADS1015 not found at 0x48 - retrying");
    delay(1000);
  }
  battFound = batt.begin();
  if (battFound) {
    battPct   = constrain(batt.cellPercent(), 0.0f, 100.0f);
    battVolts = batt.cellVoltage();
    lastBattMs = millis();
  }

  loadLog();
  logEvent(EV_BOOT, bootReason, 0, 0, 0, true);
  bootNtfyPending = cfg.bootNtfy;

  ntfyQ = xQueueCreate(24, sizeof(NtfyMsg));   // 12 alerts, each to two topics
  xTaskCreatePinnedToCore(ntfyTask, "ntfy", 12288, nullptr, 1, nullptr, 0);

  wifiStart();
  supSinceMs = millis();
  usbSinceMs = millis();

  tft.fillScreen(COL_BG);
  tft.fillRect(0, 0, 240, 16, COL_HEADER);
  sendf("$HELLO,PowerWatch,%s,%s", FW_VERSION, cfg.name);
  sendf("PowerWatch %s ready. Battery gauge %s. VBUS sense %s.", FW_VERSION,
        battFound ? "found" : "NOT found",
        cfg.vbusPin >= 0 ? "on" : "not configured (set VBUSPIN)");
}

void loop() {
  pollSerial();
  serviceTcp();

  Window w;
  runWindow(w);
  if (w.valid) processWindow(w);

  readVbus();
  readBattery();
  if (supState != SUP_UNKNOWN) evaluateAlarms();

  wifiTick();

  // Boot notification once the clock is set (or after 60 s without it).
  if (bootNtfyPending && wifiUp && (epochNow() || millis() - bootMs > 60000)) {
    bootNtfyPending = false;
    char title[96], body[240], ts[40], bt[32];
    fmtTime(epochNow(), ts, sizeof(ts));
    battText(bt, sizeof(bt));
    snprintf(title, sizeof(title), "%s: monitor started", cfg.name);
    snprintf(body, sizeof(body), "Started (reset reason: %s). Clock %s. Supply now %s. Battery %s.",
             resetName(bootReason), ts, stateLabel(supState), bt);
    notify(2, "arrow_forward", title, body);
  }

  uint8_t req = statusRequested.exchange(0);
  if (req) sendStatusReply(req);
  heartbeatTick();
  battStepsTick();

  // Log the first failure of a run only: during an internet outage the
  // sender retries every minute and would otherwise fill the log.
  static uint32_t sentSeen = 0;
  static bool failLogged = false;
  if (ntfySent != sentSeen) { sentSeen = ntfySent; failLogged = false; }
  if (ntfyFailed != ntfyFailedSeen) {
    ntfyFailedSeen = ntfyFailed;
    if (!failLogged) {
      failLogged = true;
      logEvent(EV_NTFY, 0, (float)ntfyLastCode, 0);
    }
  }

  uint32_t now = millis();
  if (streamOn && now - lastStatMs >= (uint32_t)cfg.statMs) {
    lastStatMs = now;
    sendStatus();
  }
  if (now - lastDispMs >= 500) {
    lastDispMs = now;
    updateDisplay();
    updatePixel();
  }
  logSaveTick();
}
