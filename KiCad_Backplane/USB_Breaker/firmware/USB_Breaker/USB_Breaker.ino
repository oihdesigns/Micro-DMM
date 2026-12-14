// USB_Breaker firmware -- programmable USB disconnect, DUT power monitor, relay controller.
// Target: USB_Breaker rev A (RP2040 + USB2512B + INA228 + 4x TQ2SA-5V).  Core: Arduino-Pico (earlephilhower),
// board "Generic RP2040", 2 MB flash, USB stack "Pico SDK".  Serial = USB CDC through the on-board hub.
//
// Protocol (README "Serial protocol"): one ASCII command per line (\n or \r\n), case-insensitive, an optional
// leading '!' is accepted.  Replies:  $OK,<CMD>[,...]  /  $ERR,<CMD>,<reason>  /  $<DATA>,...
// Asynchronous events: $EVT,<kind>,...   Human-readable notes start with '#'.
//
// Relay polarity: the USB relays use NC contacts.  GPIO LOW = coil off = contacts closed = DUT CONNECTED.
// Every coil is off at reset, during boot and with blank flash (gate pull-downs on the board).

#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <hardware/watchdog.h>
#include <hardware/structs/watchdog.h>
#include <pico/unique_id.h>
#if __has_include("tusb.h")
#include "tusb.h"
#define HAVE_TUSB 1
#endif

#define FW_VERSION "0.1.0"

// ------------------------------------------------------------------------------------------------ pin map
enum : uint8_t {
  PIN_UART_TX = 0, PIN_UART_RX = 1, PIN_EXP_SDA = 2, PIN_EXP_SCL = 3, PIN_INA_SDA = 4, PIN_INA_SCL = 5,
  PIN_HUB_SDA = 6, PIN_HUB_SCL = 7, PIN_HUB_RESET = 8, PIN_INA_ALERT = 9,
  PIN_K1 = 10, PIN_K2 = 11, PIN_K3 = 12, PIN_K4 = 13, PIN_AUX1 = 14, PIN_AUX2 = 15, PIN_AUX3 = 16, PIN_AUX4 = 17,
  PIN_BTN_USB = 18, PIN_BTN_RESET = 19, PIN_BTN_AUX = 20, PIN_LED_CONN = 21, PIN_LED_ISO = 22, PIN_K2_FB = 23,
  PIN_VBUS_INHIBIT = 24, PIN_PORT_FAULT = 25, PIN_EXT_SENSE = 26, PIN_EXP_GP27 = 27, PIN_EXP_GP28 = 28,
  PIN_HUB_SMB_PU = 29
};
static const uint8_t RELAY_PIN[4] = {PIN_K1, PIN_K2, PIN_K3, PIN_K4};
static const uint8_t AUX_PIN[4] = {PIN_AUX1, PIN_AUX2, PIN_AUX3, PIN_AUX4};

// ------------------------------------------------------------------------------------------------ settings (flash)
enum HubMode : uint8_t { HUB_STRAP = 0, HUB_SMBUS_HS = 1, HUB_SMBUS_FS = 2 };
struct Settings {
  uint32_t magic;
  uint16_t version;
  uint16_t settle_ms;          // relay stage interval
  float rshunt;                // ohms (nominal 0.050)
  float offset_a[2];           // zero-current offset per ADC range [0 = +-163.84 mV, 1 = +-40.96 mV], amps
  float gain[2];               // gain correction per range
  uint8_t range;               // default ADC range
  uint8_t hub_mode;            // applied at boot
  uint8_t allow_unconfigured;  // allow coil drive before USB is configured and without EXT 5 V
  uint8_t auto_trigger;        // 0 none, 1 capture on connect, 2 capture on disconnect
  uint32_t crc;
};
static const uint32_t SET_MAGIC = 0x55534242;  // "USBB"
static const uint16_t SET_VERSION = 1;
static Settings S;

static uint32_t crc32(const uint8_t *p, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  while (n--) {
    c ^= *p++;
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}
static void settingsDefaults() {
  memset(&S, 0, sizeof(S));
  S.magic = SET_MAGIC; S.version = SET_VERSION; S.settle_ms = 15; S.rshunt = 0.050f;
  S.gain[0] = S.gain[1] = 1.0f; S.range = 1; S.hub_mode = HUB_STRAP;
}
static bool settingsLoad() {
  EEPROM.begin(256);
  EEPROM.get(0, S);
  if (S.magic != SET_MAGIC || S.version != SET_VERSION ||
      S.crc != crc32((const uint8_t *)&S, offsetof(Settings, crc))) {
    settingsDefaults();
    return false;
  }
  return true;
}
static bool settingsSave() {               // only on explicit SAVE / CAL commands (flash wear)
  S.crc = crc32((const uint8_t *)&S, offsetof(Settings, crc));
  EEPROM.put(0, S);
  return EEPROM.commit();
}

// ------------------------------------------------------------------------------------------------ output helpers
static void out(const String &s) { Serial.println(s); }
static void ok(const char *cmd, const String &extra = "") { out(String("$OK,") + cmd + (extra.length() ? "," + extra : "")); }
static void err(const char *cmd, const char *why) { out(String("$ERR,") + cmd + "," + why); }
static void evt(const String &s) { out("$EVT," + s); }
static String fstr(double v, int d = 6) { return String(v, d); }

// ------------------------------------------------------------------------------------------------ INA228
namespace ina {
const uint8_t ADDR = 0x40;
enum : uint8_t { CONFIG = 0x00, ADC_CONFIG = 0x01, SHUNT_CAL = 0x02, VSHUNT = 0x04, VBUS = 0x05, DIETEMP = 0x06,
                 CURRENT = 0x07, POWER = 0x08, ENERGY = 0x09, CHARGE = 0x0A, DIAG_ALRT = 0x0B, SOVL = 0x0C,
                 MFR_ID = 0x3E, DEV_ID = 0x3F };
static const uint16_t CT_US[8] = {50, 84, 150, 280, 540, 1052, 2074, 4120};
static const uint16_t AVG_N[8] = {1, 4, 16, 64, 128, 256, 512, 1024};
bool present = false;
uint8_t range = 1, vbusct = 5, vshct = 5, vtct = 1, avg = 2;   // default: precision ~1052 us x 16
float current_lsb = 0;

bool wr16(uint8_t reg, uint16_t v) {
  Wire.beginTransmission(ADDR); Wire.write(reg); Wire.write(v >> 8); Wire.write(v & 0xFF);
  return Wire.endTransmission() == 0;
}
bool rd(uint8_t reg, uint8_t n, uint8_t *b) {
  Wire.beginTransmission(ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)ADDR, (int)n) != n) return false;
  for (int i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
bool rd16(uint8_t reg, uint16_t &v) { uint8_t b[2]; if (!rd(reg, 2, b)) return false; v = (b[0] << 8) | b[1]; return true; }
bool rd20s(uint8_t reg, int32_t &v) {          // 20-bit signed in a 24-bit register (bits 23..4)
  uint8_t b[3]; if (!rd(reg, 3, b)) return false;
  int32_t x = ((int32_t)b[0] << 16) | ((int32_t)b[1] << 8) | b[2];
  x >>= 4; if (x & 0x80000) x -= 0x100000; v = x; return true;
}
bool rd24u(uint8_t reg, uint32_t &v) { uint8_t b[3]; if (!rd(reg, 3, b)) return false; v = ((uint32_t)b[0] << 16) | (b[1] << 8) | b[2]; return true; }
bool rd40(uint8_t reg, uint64_t &v) {
  uint8_t b[5]; if (!rd(reg, 5, b)) return false;
  v = 0; for (int i = 0; i < 5; i++) v = (v << 8) | b[i]; return true;
}
double vshuntLsb() { return range ? 78.125e-9 : 312.5e-9; }
bool applyConfig(uint8_t mode = 0xF) {     // mode 0xF = continuous bus + shunt + temperature
  bool okk = wr16(CONFIG, (uint16_t)(range ? 0x0010 : 0x0000));
  okk &= wr16(ADC_CONFIG, (uint16_t)(mode << 12 | vbusct << 9 | vshct << 6 | vtct << 3 | avg));
  // SHUNT_CAL so the chip's own CURRENT / POWER / ENERGY / CHARGE are scaled: CURRENT_LSB = Imax / 2^19
  double imax = (range ? 0.04096 : 0.16384) / S.rshunt;
  current_lsb = imax / 524288.0;
  double cal = 13107.2e6 * current_lsb * S.rshunt * (range ? 4.0 : 1.0);
  okk &= wr16(SHUNT_CAL, (uint16_t)(cal + 0.5));
  okk &= wr16(DIAG_ALRT, 0x4000);         // CNVR: ALERT asserts when a conversion completes (cleared by reading DIAG)
  return okk;
}
bool begin() {
  uint16_t mfr = 0, dev = 0;
  present = rd16(MFR_ID, mfr) && rd16(DEV_ID, dev) && mfr == 0x5449;
  if (!present) return false;
  wr16(CONFIG, 0x8000);                    // reset
  delay(2);
  range = S.range;
  return applyConfig();
}
// engineering units (with zero / gain calibration applied)
bool current(double &a) {
  int32_t raw; if (!rd20s(VSHUNT, raw)) return false;
  a = (raw * vshuntLsb() / S.rshunt - S.offset_a[range]) * S.gain[range]; return true;
}
bool vbus(double &v) { int32_t raw; if (!rd20s(VBUS, raw)) return false; v = raw * 195.3125e-6; return true; }
bool temp(double &t) { uint16_t r; if (!rd16(DIETEMP, r)) return false; t = (int16_t)r * 7.8125e-3; return true; }
bool power(double &w) { uint32_t r; if (!rd24u(POWER, r)) return false; w = 3.2 * current_lsb * r; return true; }
bool energy(double &j) { uint64_t r; if (!rd40(ENERGY, r)) return false; j = 16.0 * 3.2 * current_lsb * (double)r; return true; }
bool charge(double &c) {
  uint64_t r; if (!rd40(CHARGE, r)) return false;
  int64_t s = (r & 0x8000000000ULL) ? (int64_t)(r | 0xFFFFFF0000000000ULL) : (int64_t)r;
  c = current_lsb * (double)s; return true;
}
bool resetAccumulators() { return wr16(CONFIG, (uint16_t)((range ? 0x0010 : 0) | 0x4000)); }
uint32_t cycleUs(uint8_t mode) {           // conversion cycle for a continuous mode
  uint32_t t = 0;
  if (mode & 0x1) t += CT_US[vbusct];
  if (mode & 0x2) t += CT_US[vshct];
  if (mode & 0x4) t += CT_US[vtct];
  return t * AVG_N[avg];
}
}  // namespace ina

// ------------------------------------------------------------------------------------------------ hub SMBus (optional)
// Bit-banged open-drain master on GP6/GP7; pull-ups (R19/R20) are fed from GP29 so a blank MCU leaves the
// CFG_SEL0 / NON_REM1 straps low.  The hub never stretches SCL (DS00001692 5.3.4).
namespace hub {
const uint8_t ADDR = 0x2C;
static void sdaLow() { pinMode(PIN_HUB_SDA, OUTPUT); digitalWrite(PIN_HUB_SDA, LOW); }
static void sdaRel() { pinMode(PIN_HUB_SDA, INPUT); }
static void sclLow() { pinMode(PIN_HUB_SCL, OUTPUT); digitalWrite(PIN_HUB_SCL, LOW); }
static void sclRel() { pinMode(PIN_HUB_SCL, INPUT); }
static void dly() { delayMicroseconds(10); }        // ~40 kHz (SMBus 10-100 kHz)
static void start() { sdaRel(); sclRel(); dly(); sdaLow(); dly(); sclLow(); dly(); }
static void stop() { sdaLow(); dly(); sclRel(); dly(); sdaRel(); dly(); }
static bool wbyte(uint8_t b) {
  for (int i = 7; i >= 0; i--) { if (b & (1 << i)) sdaRel(); else sdaLow(); dly(); sclRel(); dly(); sclLow(); }
  sdaRel(); dly(); sclRel(); dly(); bool ack = digitalRead(PIN_HUB_SDA) == LOW; sclLow(); dly();
  return ack;
}
static bool blockWrite(uint8_t reg, const uint8_t *d, uint8_t n) {
  start();
  bool a = wbyte(ADDR << 1) && wbyte(reg) && wbyte(n);
  for (uint8_t i = 0; a && i < n; i++) a = wbyte(d[i]);
  stop();
  return a;
}
// Reset the hub into SMBus mode, load the register set, attach.  The RP2040's own USB link drops while this runs.
static bool configure(bool hsDisable, bool selfPowered) {
  digitalWrite(PIN_HUB_SMB_PU, HIGH); pinMode(PIN_HUB_SMB_PU, OUTPUT);     // pull-ups on -> CFG_SEL0 = 1
  pinMode(PIN_HUB_RESET, OUTPUT); digitalWrite(PIN_HUB_RESET, LOW);
  delay(2);
  pinMode(PIN_HUB_RESET, INPUT);                                           // R13/C22 release (~10 ms)
  delay(30);
  uint8_t r00[16] = {0x24, 0x04, 0x12, 0x25, 0xB3, 0x0B,                  // VID/PID/DID (Microchip defaults)
                     (uint8_t)(0x1B | (selfPowered ? 0x80 : 0) | (hsDisable ? 0x20 : 0)),  // CFG1
                     0x28,                                                 // CFG2: OC timer default + COMPOUND
                     0x02,                                                 // CFG3 default
                     0x02,                                                 // NRD: port 1 (RP2040) non-removable
                     0x00, 0x00,                                           // port disable self / bus
                     0x01, 0x32, 0x01, 0x32};                              // max power / hub current (defaults)
  bool okk = blockWrite(0x00, r00, 8) && blockWrite(0x08, r00 + 8, 8);
  uint8_t pwrt = 0x32;
  okk &= blockWrite(0x10, &pwrt, 1);
  uint8_t attach = 0x01;
  okk &= blockWrite(0xFF, &attach, 1);                                    // USB_ATTACH
  return okk;
}
}  // namespace hub

// ------------------------------------------------------------------------------------------------ relay sequencer
// The USB relays are switched in stages from a non-blocking queue; timed operations finish on their own.
enum OpType : uint8_t { OP_COIL, OP_INHIBIT, OP_WAIT, OP_WAIT_VBUS_LOW, OP_EVENT, OP_RESTORE };
struct Op { uint8_t type, a, b; uint32_t ms; const char *msg; };
static Op q[48];
static uint8_t qh = 0, qt = 0;
static uint32_t qNext = 0;
static bool coil[4] = {false, false, false, false};       // true = energised (USB relays: OPEN)
static bool auxOn[4] = {false, false, false, false};
static uint32_t auxOffAt[4] = {0, 0, 0, 0};
static bool inhibit = false;
static bool savedCoil[4];
static bool qBusy() { return qh != qt; }
static void qClear() { qh = qt = 0; }
static void qPush(uint8_t t, uint8_t a = 0, uint8_t b = 0, uint32_t ms = 0, const char *msg = nullptr) {
  uint8_t n = (qt + 1) % 48;
  if (n == qh) return;            // full: drop (cannot happen with the fixed sequences below)
  q[qt] = {t, a, b, ms, msg}; qt = n;
}
static bool powerAllowsCoils();
static void setCoil(uint8_t k, bool on) {
  if (on && !powerAllowsCoils()) { evt("REFUSED,K" + String(k + 1) + ",POWER"); return; }
  if (coil[k] != on) {
    coil[k] = on; digitalWrite(RELAY_PIN[k], on ? HIGH : LOW);
    evt("RELAY,K" + String(k + 1) + "," + (on ? "ENERGISED" : "RELEASED"));
  }
}
static void setInhibit(bool on) { inhibit = on; digitalWrite(PIN_VBUS_INHIBIT, on ? HIGH : LOW); }
static void seqConnect() {          // GND/shield -> VBUS (dry, then soft start) -> data
  uint16_t s = S.settle_ms;
  qPush(OP_COIL, 0, 0, s);          // K1 release -> GND + shield closed
  qPush(OP_INHIBIT, 1, 0, 2);       // port switch off (quick discharge) before K2 moves
  qPush(OP_WAIT_VBUS_LOW, 0, 0, 0);
  qPush(OP_COIL, 1, 0, s);          // K2 release -> VBUS contact closed with no voltage across it
  qPush(OP_INHIBIT, 0, 0, s + 5);   // hub-controlled port power back on (TPS25530 soft start)
  qPush(OP_COIL, 2, 0, s);          // K3 release -> D+/D- closed
  qPush(OP_EVENT, 0, 0, 0, "CONNECTED");
}
static void seqDisconnect() {       // data -> VBUS (dry) -> GND/shield
  uint16_t s = S.settle_ms;
  qPush(OP_COIL, 2, 1, s);          // K3 energise -> data open
  qPush(OP_INHIBIT, 1, 0, 2);
  qPush(OP_WAIT_VBUS_LOW, 0, 0, 0);
  qPush(OP_COIL, 1, 1, s);          // K2 energise -> VBUS open
  qPush(OP_INHIBIT, 0, 0, 0);       // measurement side powered again (zero-current reference with K2 open)
  qPush(OP_COIL, 0, 1, s);          // K1 energise -> GND + shield open
  qPush(OP_EVENT, 0, 0, 0, "ISOLATED");
}
static void seqPowerOnly() {
  uint16_t s = S.settle_ms;
  qPush(OP_COIL, 2, 1, s);
  qPush(OP_COIL, 0, 0, s);
  qPush(OP_INHIBIT, 1, 0, 2);
  qPush(OP_WAIT_VBUS_LOW, 0, 0, 0);
  qPush(OP_COIL, 1, 0, s);
  qPush(OP_INHIBIT, 0, 0, s);
  qPush(OP_EVENT, 0, 0, 0, "POWER_ONLY");
}
static void seqVbusCycle(uint32_t ms) {     // RESET: data + VBUS open, GND kept
  uint16_t s = S.settle_ms;
  qPush(OP_COIL, 2, 1, s);
  qPush(OP_INHIBIT, 1, 0, 2);
  qPush(OP_WAIT_VBUS_LOW, 0, 0, 0);
  qPush(OP_COIL, 1, 1, s);
  qPush(OP_WAIT, 0, 0, ms);
  qPush(OP_COIL, 1, 0, s);
  qPush(OP_INHIBIT, 0, 0, s + 5);
  qPush(OP_COIL, 2, 0, s);
  qPush(OP_EVENT, 0, 0, 0, "RESET_DONE");
}
static bool usbAllConnected() { return !coil[0] && !coil[1] && !coil[2]; }
static bool usbAllIsolated() { return coil[0] && coil[1] && coil[2]; }

// ------------------------------------------------------------------------------------------------ power / status
static bool extPresent() { return analogRead(PIN_EXT_SENSE) > 1650; }     // EXT_5V/2 > ~2.0 V  (EXT > 4 V)
static float extVolts() { return analogRead(PIN_EXT_SENSE) * (3.3f / 4095.0f) * 2.0f; }
static bool usbMounted() {
#ifdef HAVE_TUSB
  return tud_mounted();
#else
  return true;
#endif
}
static bool usbSuspended() {
#ifdef HAVE_TUSB
  return tud_suspended();
#else
  return false;
#endif
}
static bool powerAllowsCoils() { return S.allow_unconfigured || extPresent() || (usbMounted() && !usbSuspended()); }

static void runQueue() {
  uint32_t now = millis();
  while (qBusy() && (int32_t)(now - qNext) >= 0) {
    Op &o = q[qh];
    switch (o.type) {
      case OP_COIL: setCoil(o.a, o.b); break;
      case OP_INHIBIT: setInhibit(o.a); break;
      case OP_WAIT: break;
      case OP_WAIT_VBUS_LOW: {          // QOD pulls DUT_VBUS_PROTECTED down in a few ms; give up after 100 ms
        static uint32_t t0 = 0;
        double v = 0;
        if (!t0) t0 = now;
        if (ina::present && ina::vbus(v) && v > 0.6 && now - t0 < 100) { qNext = now + 1; return; }
        if (now - t0 >= 100) evt("WARN,VBUS_NOT_DISCHARGED");
        t0 = 0;
        break;
      }
      case OP_EVENT: evt(o.msg); break;
      case OP_RESTORE:
        for (int k = 0; k < 4; k++) if (k != 1) setCoil(k, savedCoil[k]);
        setCoil(1, savedCoil[1]);
        break;
    }
    qNext = now + o.ms;
    qh = (qh + 1) % 48;
  }
}

static void updateLeds() {
  static uint32_t t = 0;
  bool blink = (millis() / 500) & 1;
  t++;
  bool conn = usbAllConnected(), iso = usbAllIsolated();
  digitalWrite(PIN_LED_CONN, conn || (!iso && blink));      // mixed state (e.g. power only): CONN blinks
  digitalWrite(PIN_LED_ISO, iso);
}

// ------------------------------------------------------------------------------------------------ acquisition
enum AcqMode : uint8_t { ACQ_IDLE, ACQ_STREAM, ACQ_CAPTURE };
static AcqMode acq = ACQ_IDLE;
static uint32_t acqPeriodUs = 0, acqNextUs = 0, acqT0 = 0, acqMissed = 0, acqN = 0, acqTarget = 0;
static bool acqWithV = true;
struct Sample { uint32_t t_us; int32_t ish; int32_t vbus; };   // 12 bytes, raw ADC codes
static const size_t CAP_MAX = 10240;                          // 120 KB
static Sample capBuf[CAP_MAX];
static uint8_t trigArm = 0;                                   // pending auto trigger
static uint32_t trigSps = 5000, trigN = 10000;

static void chooseTiming(uint32_t sps, bool withV) {          // fastest ADC setting that keeps up with sps
  uint32_t per = 1000000UL / sps;
  ina::avg = 0;
  uint8_t best = 0;
  for (uint8_t c = 0; c < 8; c++) if ((uint32_t)ina::CT_US[c] * (withV ? 2 : 1) <= per) best = c;
  ina::vshct = best; ina::vbusct = withV ? best : 0;
  // use averaging when there is room (better noise at low rates)
  for (uint8_t a = 7; a > 0; a--)
    if ((uint32_t)ina::CT_US[best] * (withV ? 2 : 1) * ina::AVG_N[a] <= per) { ina::avg = a; break; }
  ina::applyConfig(withV ? 0xB : 0xA);
}
static void startAcq(uint8_t m, uint32_t sps, uint32_t n, bool withV) {
  acq = (AcqMode)m; acqWithV = withV; acqN = 0; acqMissed = 0; acqTarget = n;
  chooseTiming(sps, withV);
  acqPeriodUs = 1000000UL / sps; acqT0 = micros(); acqNextUs = acqT0 + acqPeriodUs;
}
static void stopAcq() { acq = ACQ_IDLE; ina::applyConfig(); }
static void pollAcq() {
  if (acq == ACQ_IDLE) return;
  uint32_t now = micros();
  if ((int32_t)(now - acqNextUs) < 0) return;
  uint32_t late = (now - acqNextUs) / acqPeriodUs;
  if (late) { acqMissed += late; acqNextUs += late * acqPeriodUs; }
  acqNextUs += acqPeriodUs;
  int32_t ish = 0, vb = 0;
  if (!ina::rd20s(ina::VSHUNT, ish)) { acqMissed++; return; }
  if (acqWithV) ina::rd20s(ina::VBUS, vb);
  if (acq == ACQ_STREAM) {
    double a = (ish * ina::vshuntLsb() / S.rshunt - S.offset_a[ina::range]) * S.gain[ina::range];
    String line = "$S," + String((now - acqT0) / 1000.0, 3) + "," + fstr(a, 7);
    if (acqWithV) line += "," + fstr(vb * 195.3125e-6, 4);
    out(line);
  } else {
    if (acqN < CAP_MAX && acqN < acqTarget) capBuf[acqN++] = {now - acqT0, ish, vb};
    if (acqN >= acqTarget || acqN >= CAP_MAX) {
      acq = ACQ_IDLE;
      ina::applyConfig();
      evt("CAPTURE_DONE," + String(acqN) + ",MISSED=" + String(acqMissed) + ",PERIOD_US=" + String(acqPeriodUs));
    }
  }
}

// ------------------------------------------------------------------------------------------------ buttons
struct Btn { uint8_t pin; bool st; uint32_t tChange, tDown; bool longSent; };
static Btn btn[3] = {{PIN_BTN_USB, false, 0, 0, false}, {PIN_BTN_RESET, false, 0, 0, false}, {PIN_BTN_AUX, false, 0, 0, false}};
static const char *BTN_NAME[3] = {"USB_TOGGLE", "DUT_RESET", "AUX_TOGGLE"};
static void cmdIsolate(uint32_t ms);
static void buttonAction(int i, bool isLong) {
  evt(String("BUTTON,") + BTN_NAME[i] + "," + (isLong ? "LONG" : "SHORT"));
  if (qBusy()) { evt("BUSY"); return; }
  if (i == 0) { if (isLong || usbAllConnected()) seqDisconnect(); else seqConnect(); }
  if (i == 1) cmdIsolate(isLong ? 5000 : 2000);
  if (i == 2) {
    if (!isLong) setCoil(3, !coil[3]);
    else { bool was = coil[3]; qPush(OP_COIL, 3, !was, 2000); qPush(OP_COIL, 3, was, 0); qPush(OP_EVENT, 0, 0, 0, "BAT_RESET_DONE"); }
  }
}
static void pollButtons() {
  uint32_t now = millis();
  for (int i = 0; i < 3; i++) {
    bool down = digitalRead(btn[i].pin) == LOW;
    if (down != btn[i].st && now - btn[i].tChange > 25) {      // 25 ms debounce
      btn[i].st = down; btn[i].tChange = now;
      if (down) { btn[i].tDown = now; btn[i].longSent = false; }
      else if (!btn[i].longSent) buttonAction(i, false);
    }
    if (btn[i].st && !btn[i].longSent && now - btn[i].tDown > 1000) { btn[i].longSent = true; buttonAction(i, true); }
  }
}

// ------------------------------------------------------------------------------------------------ commands
static String uid() { char b[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1]; pico_get_unique_board_id_string(b, sizeof(b)); return String(b); }
static void cmdIsolate(uint32_t ms) { seqDisconnect(); qPush(OP_WAIT, 0, 0, ms); seqConnect(); qPush(OP_EVENT, 0, 0, 0, "ISOLATE_DONE"); }
static void status() {
  bool fb = digitalRead(PIN_K2_FB);                // HIGH = K2 armature moved (energised)
  String s = "$STATUS,USB=" + String(usbAllConnected() ? "CONNECTED" : usbAllIsolated() ? "ISOLATED" : "MIXED");
  s += ",K1=" + String(coil[0]) + ",K2=" + String(coil[1]) + ",K3=" + String(coil[2]) + ",K4=" + String(coil[3]);
  s += ",K2FB=" + String(fb ? 1 : 0) + (fb != coil[1] && !qBusy() ? "(MISMATCH)" : "");
  s += ",AUX=" + String(auxOn[0]) + String(auxOn[1]) + String(auxOn[2]) + String(auxOn[3]);
  s += ",INHIBIT=" + String(inhibit) + ",PORT_FAULT=" + String(digitalRead(PIN_PORT_FAULT) == LOW);
  s += ",EXT_V=" + String(extVolts(), 2) + ",USB_MOUNTED=" + String(usbMounted()) + ",SUSPENDED=" + String(usbSuspended());
  s += ",INA=" + String(ina::present) + ",RANGE=" + String(ina::range ? "40mV" : "164mV");
  s += ",BUSY=" + String(qBusy()) + ",ACQ=" + String(acq);
  out(s);
  out("# commanded states are what the firmware drove; only K2 has a (pole-2) position contact");
}
static bool needIna(const char *c) { if (!ina::present) { err(c, "INA228_NOT_FOUND"); return false; } return true; }

static void handle(String line) {
  line.trim();
  if (line.startsWith("!")) line.remove(0, 1);
  if (!line.length()) return;
  String up = line; up.toUpperCase();
  int sp1 = up.indexOf(' ');
  String c0 = sp1 < 0 ? up : up.substring(0, sp1);
  String rest = sp1 < 0 ? "" : up.substring(sp1 + 1); rest.trim();
  int sp2 = rest.indexOf(' ');
  String a1 = sp2 < 0 ? rest : rest.substring(0, sp2);
  String a2 = sp2 < 0 ? "" : rest.substring(sp2 + 1); a2.trim();
  const char *cmd = c0.c_str();

  if (c0 == "ID?") { out("$ID," + uid()); return; }
  if (c0 == "VERSION?") { out("$VERSION,USB_Breaker," FW_VERSION ",rev A"); return; }
  if (c0 == "STATUS" || c0 == "STATUS?") { status(); return; }
  if (c0 == "HELP") {
    out("# CONNECT DISCONNECT TOGGLE POWERONLY ISOLATE ms RESET ms | BAT CONNECT|DISCONNECT|RESET ms | HARDRESET ms");
    out("# K1..K4 ON|OFF | AUX1..4 ON|OFF|PULSE ms | READ I|V|P|TEMP | ENERGY? CHARGE? ACCUM RESET | ZERO | CAL GAIN amps");
    out("# RANGE 40|164 | AVG n | CT code | STREAM sps [I|IV] | STOP | CAPTURE sps seconds [I|IV] | DUMP CSV|BIN");
    out("# TRIGGER CONNECT|DISCONNECT|NONE | SETTLE ms | HUB STRAP|SMBUS_HS|SMBUS_FS | ALLOW UNCONFIGURED 0|1 | SAVE | DEFAULTS");
    return;
  }
  bool usbCmd = c0 == "CONNECT" || c0 == "DISCONNECT" || c0 == "TOGGLE" || c0 == "POWERONLY" || c0 == "ISOLATE" ||
                c0 == "RESET" || c0 == "HARDRESET" || c0 == "BAT";
  if (usbCmd && qBusy()) { err(cmd, "BUSY"); return; }
  if (usbCmd && !powerAllowsCoils()) { err(cmd, "POWER_NOT_AVAILABLE"); return; }
  if (c0 == "CONNECT") { seqConnect(); ok(cmd); return; }
  if (c0 == "DISCONNECT") { seqDisconnect(); ok(cmd); return; }
  if (c0 == "TOGGLE") { if (usbAllConnected()) seqDisconnect(); else seqConnect(); ok(cmd); return; }
  if (c0 == "POWERONLY") { seqPowerOnly(); ok(cmd); return; }
  if (c0 == "ISOLATE" || c0 == "RESET" || c0 == "HARDRESET") {
    long ms = a1.toInt();
    if (ms <= 0 || ms > 600000) { err(cmd, "BAD_MS"); return; }
    if (c0 == "ISOLATE") cmdIsolate(ms);
    else if (c0 == "RESET") seqVbusCycle(ms);
    else {
      memcpy(savedCoil, coil, sizeof(coil));
      qPush(OP_COIL, 3, 1, 0); seqDisconnect(); qPush(OP_WAIT, 0, 0, ms);
      qPush(OP_RESTORE, 0, 0, 0); qPush(OP_EVENT, 0, 0, 0, "HARDRESET_DONE");
    }
    ok(cmd, String(ms)); return;
  }
  if (c0 == "BAT") {
    if (a1 == "CONNECT") { setCoil(3, false); ok("BAT CONNECT"); return; }
    if (a1 == "DISCONNECT") { setCoil(3, true); ok("BAT DISCONNECT"); return; }
    if (a1.startsWith("RESET")) {
      long ms = a2.toInt(); if (ms <= 0) { err("BAT RESET", "BAD_MS"); return; }
      bool was = coil[3]; qPush(OP_COIL, 3, 1, ms); qPush(OP_COIL, 3, was, 0); qPush(OP_EVENT, 0, 0, 0, "BAT_RESET_DONE");
      ok("BAT RESET", String(ms)); return;
    }
    err(cmd, "BAD_ARG"); return;
  }
  if (c0.length() == 2 && c0[0] == 'K' && c0[1] >= '1' && c0[1] <= '4') {
    int k = c0[1] - '1';
    if (a1 != "ON" && a1 != "OFF") { err(cmd, "BAD_ARG"); return; }
    if (a1 == "ON" && !powerAllowsCoils()) { err(cmd, "POWER_NOT_AVAILABLE"); return; }
    setCoil(k, a1 == "ON"); ok(cmd, a1); return;
  }
  if (c0.length() == 4 && c0.startsWith("AUX") && c0[3] >= '1' && c0[3] <= '4') {
    int k = c0[3] - '1';
    if (a1 == "ON" || a1 == "OFF") { auxOn[k] = a1 == "ON"; auxOffAt[k] = 0; digitalWrite(AUX_PIN[k], auxOn[k]); ok(cmd, a1); return; }
    if (a1 == "PULSE") {
      long ms = a2.toInt(); if (ms <= 0) { err(cmd, "BAD_MS"); return; }
      auxOn[k] = true; digitalWrite(AUX_PIN[k], HIGH); auxOffAt[k] = millis() + ms; if (!auxOffAt[k]) auxOffAt[k] = 1;
      ok(cmd, "PULSE," + String(ms)); return;
    }
    err(cmd, "BAD_ARG"); return;
  }
  if (c0 == "READ") {
    if (!needIna(cmd)) return;
    double v;
    if (a1 == "I" && ina::current(v)) { out("$I," + fstr(v, 7)); return; }
    if (a1 == "V" && ina::vbus(v)) { out("$V," + fstr(v, 4)); return; }
    if (a1 == "P" && ina::power(v)) { out("$P," + fstr(v, 5)); return; }
    if (a1 == "TEMP" && ina::temp(v)) { out("$TEMP," + fstr(v, 2)); return; }
    err(cmd, "READ_FAILED"); return;
  }
  if (c0 == "ENERGY?") { double j; if (needIna(cmd) && ina::energy(j)) out("$ENERGY," + fstr(j, 6) + ",J"); else err(cmd, "READ_FAILED"); return; }
  if (c0 == "CHARGE?") { double q2; if (needIna(cmd) && ina::charge(q2)) out("$CHARGE," + fstr(q2, 6) + ",C"); else err(cmd, "READ_FAILED"); return; }
  if (c0 == "ACCUM") { if (needIna(cmd) && ina::resetAccumulators()) ok(cmd, "RESET"); else err(cmd, "FAILED"); return; }
  if (c0 == "ZERO") {
    if (!needIna(cmd)) return;
    if (!coil[1] && a1 != "FORCE") { err(cmd, "K2_CLOSED_DISCONNECT_FIRST"); return; }
    double sum = 0; int n = 0; int32_t raw;
    for (int i = 0; i < 64; i++) { delay(ina::cycleUs(0xF) / 1000 + 2); if (ina::rd20s(ina::VSHUNT, raw)) { sum += raw * ina::vshuntLsb() / S.rshunt; n++; } rp2040.wdt_reset(); }
    if (!n) { err(cmd, "READ_FAILED"); return; }
    S.offset_a[ina::range] = sum / n;
    ok(cmd, fstr(S.offset_a[ina::range] * 1e6, 3) + "uA (RAM; SAVE to keep)"); return;
  }
  if (c0 == "CAL" && a1 == "GAIN") {
    double ref = a2.toFloat(), meas = 0, sum = 0; int n = 0;
    if (!needIna(cmd) || ref == 0) { err(cmd, "BAD_ARG"); return; }
    for (int i = 0; i < 32; i++) { delay(ina::cycleUs(0xF) / 1000 + 2); if (ina::current(meas)) { sum += meas / S.gain[ina::range]; n++; } rp2040.wdt_reset(); }
    if (!n || sum == 0) { err(cmd, "READ_FAILED"); return; }
    S.gain[ina::range] = ref / (sum / n);
    ok("CAL GAIN", fstr(S.gain[ina::range], 6) + " (RAM; SAVE to keep)"); return;
  }
  if (c0 == "RANGE") {
    if (a1 == "40" || a1 == "164") { ina::range = a1 == "40"; S.range = ina::range; ina::applyConfig(); ok(cmd, a1); return; }
    err(cmd, "BAD_ARG"); return;
  }
  if (c0 == "AVG") { long n = a1.toInt(); for (uint8_t i = 0; i < 8; i++) if (ina::AVG_N[i] == n) { ina::avg = i; ina::applyConfig(); ok(cmd, a1); return; } err(cmd, "BAD_ARG"); return; }
  if (c0 == "CT") { long c = a1.toInt(); if (c >= 0 && c < 8) { ina::vshct = ina::vbusct = c; ina::applyConfig(); ok(cmd, String(ina::CT_US[c]) + "us"); return; } err(cmd, "BAD_ARG"); return; }
  if (c0 == "STREAM") {
    long sps = a1.toInt(); if (sps < 1 || sps > 2000) { err(cmd, "SPS_1_TO_2000"); return; }
    if (!needIna(cmd)) return;
    startAcq(ACQ_STREAM, sps, 0, a2 != "I"); ok(cmd, String(sps)); return;
  }
  if (c0 == "STOP") { stopAcq(); ok(cmd); return; }
  if (c0 == "CAPTURE") {
    long sps = a1.toInt(); int sp = a2.indexOf(' ');
    float secs = (sp < 0 ? a2 : a2.substring(0, sp)).toFloat();
    bool withV = !(sp >= 0 && a2.substring(sp + 1) == "I");
    uint32_t n = (uint32_t)(sps * secs);
    if (sps < 1 || sps > 10000 || n < 1) { err(cmd, "BAD_ARG"); return; }
    if (n > CAP_MAX) { err(cmd, "TOO_LONG_MAX_10240_SAMPLES"); return; }
    if (!needIna(cmd)) return;
    if (withV && sps > 4000) out("# I+V above ~4 kSPS needs I2C > 400 kHz; expect MISSED > 0 (use CAPTURE sps s I)");
    startAcq(ACQ_CAPTURE, sps, n, withV); ok(cmd, String(n)); return;
  }
  if (c0 == "DUMP") {
    if (acq == ACQ_CAPTURE) { err(cmd, "CAPTURE_RUNNING"); return; }
    double lsb = ina::vshuntLsb();
    if (a1 == "BIN") {
      out("$BIN," + String(acqN * sizeof(Sample)) + ",t_us:u32 vshunt:i32(LSB=" + fstr(lsb * 1e9, 3) + "nV) vbus:i32(LSB=195.3125uV)");
      Serial.write((const uint8_t *)capBuf, acqN * sizeof(Sample));
      Serial.println(); ok(cmd, "BIN"); return;
    }
    out("$CSV,t_ms,current_A,vbus_V");
    for (uint32_t i = 0; i < acqN; i++) {
      double a = (capBuf[i].ish * lsb / S.rshunt - S.offset_a[ina::range]) * S.gain[ina::range];
      out(String(capBuf[i].t_us / 1000.0, 3) + "," + fstr(a, 7) + "," + fstr(capBuf[i].vbus * 195.3125e-6, 4));
      if ((i & 255) == 0) rp2040.wdt_reset();
    }
    ok(cmd, String(acqN)); return;
  }
  if (c0 == "TRIGGER") {
    if (a1 == "CONNECT") S.auto_trigger = 1; else if (a1 == "DISCONNECT") S.auto_trigger = 2; else if (a1 == "NONE") S.auto_trigger = 0;
    else { err(cmd, "BAD_ARG"); return; }
    ok(cmd, a1); return;
  }
  if (c0 == "SETTLE") { long ms = a1.toInt(); if (ms < 5 || ms > 1000) { err(cmd, "5_TO_1000"); return; } S.settle_ms = ms; ok(cmd, a1); return; }
  if (c0 == "HUB") {
    if (a1 == "STRAP") S.hub_mode = HUB_STRAP; else if (a1 == "SMBUS_HS") S.hub_mode = HUB_SMBUS_HS;
    else if (a1 == "SMBUS_FS") S.hub_mode = HUB_SMBUS_FS; else { err(cmd, "BAD_ARG"); return; }
    ok(cmd, a1 + " (SAVE, then power-cycle or press RESET)"); return;
  }
  if (c0 == "ALLOW") { S.allow_unconfigured = a2 == "1"; ok(cmd, a2); return; }
  if (c0 == "SAVE") { if (settingsSave()) ok(cmd); else err(cmd, "FLASH_WRITE_FAILED"); return; }
  if (c0 == "DEFAULTS") { settingsDefaults(); ok(cmd, "RAM; SAVE to keep"); return; }
  err(cmd, "UNKNOWN_COMMAND");
}

// ------------------------------------------------------------------------------------------------ setup / loop
static void pinsSafe() {
  for (int k = 0; k < 4; k++) { digitalWrite(RELAY_PIN[k], LOW); pinMode(RELAY_PIN[k], OUTPUT); }
  for (int k = 0; k < 4; k++) { digitalWrite(AUX_PIN[k], LOW); pinMode(AUX_PIN[k], OUTPUT); }
  digitalWrite(PIN_VBUS_INHIBIT, LOW); pinMode(PIN_VBUS_INHIBIT, OUTPUT);
  pinMode(PIN_LED_CONN, OUTPUT); pinMode(PIN_LED_ISO, OUTPUT);
  pinMode(PIN_BTN_USB, INPUT_PULLUP); pinMode(PIN_BTN_RESET, INPUT_PULLUP); pinMode(PIN_BTN_AUX, INPUT_PULLUP);
  pinMode(PIN_K2_FB, INPUT); pinMode(PIN_PORT_FAULT, INPUT); pinMode(PIN_INA_ALERT, INPUT);
  pinMode(PIN_HUB_RESET, INPUT);          // R13 pull-up holds the hub out of reset
  pinMode(PIN_HUB_SDA, INPUT); pinMode(PIN_HUB_SCL, INPUT);
}

void setup() {
  pinsSafe();
  bool wdReboot = watchdog_caused_reboot();
  bool loaded = settingsLoad();
  // Hub SMBus mode: once per power cycle.  watchdog scratch[0] survives a watchdog reboot (hub still configured);
  // a RUN reset also resets the hub (D4), clearing the marker with it.
  if (S.hub_mode != HUB_STRAP && watchdog_hw->scratch[0] != 0xB0B0 + S.hub_mode) {
    bool okk = hub::configure(S.hub_mode == HUB_SMBUS_FS, extPresent());
    watchdog_hw->scratch[0] = okk ? 0xB0B0 + S.hub_mode : 0;
  } else if (S.hub_mode == HUB_STRAP) {
    digitalWrite(PIN_HUB_SMB_PU, LOW); pinMode(PIN_HUB_SMB_PU, OUTPUT);
  }
  analogReadResolution(12);
  Serial.begin(115200);
  Wire.setSDA(PIN_INA_SDA); Wire.setSCL(PIN_INA_SCL); Wire.setClock(400000); Wire.begin();
  Wire1.setSDA(PIN_EXP_SDA); Wire1.setSCL(PIN_EXP_SCL); Wire1.begin();
  Serial1.setTX(PIN_UART_TX); Serial1.setRX(PIN_UART_RX); Serial1.begin(115200);
  ina::begin();
  rp2040.wdt_begin(3000);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) { rp2040.wdt_reset(); delay(10); }
  evt(String("BOOT,") + (wdReboot ? "WATCHDOG" : "POWER_ON_OR_RUN") + ",FW=" FW_VERSION + ",SETTINGS=" + (loaded ? "FLASH" : "DEFAULTS") +
      ",INA228=" + (ina::present ? "OK" : "MISSING") + ",HUB=" + String(S.hub_mode));
  out("# USB_Breaker ready. HELP lists commands. DUT is connected (relays at rest).");
}

void loop() {
  rp2040.wdt_reset();
  static String buf;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (buf.length()) handle(buf); buf = ""; }
    else if (buf.length() < 120) buf += ch;
  }
  bool wasConn = usbAllConnected(), wasIso = usbAllIsolated();
  runQueue();
  if (S.auto_trigger && acq == ACQ_IDLE) {
    if ((S.auto_trigger == 1 && !wasConn && usbAllConnected()) || (S.auto_trigger == 2 && !wasIso && usbAllIsolated())) {
      startAcq(ACQ_CAPTURE, trigSps, trigN, false);
      evt("CAPTURE_TRIGGERED," + String(trigSps) + "," + String(trigN));
    }
  }
  pollAcq();
  pollButtons();
  uint32_t now = millis();
  for (int k = 0; k < 4; k++)
    if (auxOffAt[k] && (int32_t)(now - auxOffAt[k]) >= 0) { auxOffAt[k] = 0; auxOn[k] = false; digitalWrite(AUX_PIN[k], LOW); evt("AUX" + String(k + 1) + ",PULSE_DONE"); }
  static bool faultWas = false;
  bool fault = digitalRead(PIN_PORT_FAULT) == LOW;
  if (fault != faultWas) { faultWas = fault; evt(fault ? "FAULT,PORT_OVERCURRENT_OR_REVERSE" : "FAULT_CLEARED"); }
  static bool suspWas = false;
  bool susp = usbSuspended();
  if (susp && !suspWas && !S.allow_unconfigured && !extPresent()) {   // host suspend: drop coil current (DUT reconnects)
    qClear(); for (int k = 0; k < 4; k++) setCoil(k, false);
  }
  suspWas = susp;
  updateLeds();
}
