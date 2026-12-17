/*
  AMC3330_w_ADS1115Board.ino  --  isolated voltage input board reader
  ---------------------------------------------------------------------
  Board  : PCBDesigns/AMC3330_devBoard  (AMC3330 isolated amp -> ADS1115)
  MCU    : Seeed XIAO RP2040, earlephilhower core
           FQBN rp2040:rp2040:seeed_xiao_rp2040
  Wiring : Qwiic J3 (or J1 pins 1-4) -> XIAO 3V3 / GND / SDA=D4(GPIO6) / SCL=D5(GPIO7)

  Signal chain (from the netlist):
    J6 --499k--+--22k--+--499k-- J6        ratio 22k / 1020k = 0.021569, Zin 1.02 Mohm
               INP     INN (= HGND via FB6), 1 nF across
    AMC3330: +-1 V linear input (clips ~+-1.25 V), gain 2 -> +-2 V differential out
    100R per leg, 10 nF per leg to GND, 100 nF differential  -> ~7.6 kHz pole
    ADS1115 @0x48, AIN0(OUTP) - AIN1(OUTN) differential.  AIN2/AIN3 on J1-8/9.
    ALERT/RDY goes to R7 (0R) whose far pad is NOT CONNECTED: there is no
    data-ready line unless you jumper R7 pad 2 to a XIAO pin and !SET RDYPIN n.

  Input range at J6 by PGA (FSR / 2 / 0.021569, AMC linear limit +-46 V):
    6.144 / 4.096 -> limited by the AMC (+-46 V lin, ~+-58 V clip) -- wasted codes
    2.048 -> +-47.5 V   1.024 -> +-23.7 V   0.512 -> +-11.9 V   0.256 -> +-5.9 V

  Sampling
    SINGLE (default): start a single-shot conversion, stay off the bus until it
      is almost done, then poll the OS bit (or wait for RDY).  Every sample has
      a true micros() timestamp (taken at conversion start).  Throughput is a
      bit below the nominal data rate because of the I2C overhead.
    CONT: continuous conversion.  With RDYPIN the samples are exact; without it
      the reads are paced by a timer at the measured conversion period (!OSC),
      so the ADS1115's +-10 % oscillator can make a sample repeat or be skipped.

  Serial protocol (any baud; USB CDC).  Commands start with '!', end with \n.
    !HELP                  this list
    !INFO                  $INFO line (firmware, settings, scaling)
    !CFG                   $CFG,<key>,<value> for every key
    !SET <key> <value>     change a key (see !CFG); PGA/SPS/MUX/MODE/I2C/...
    !PGA <fsr|code>        shortcut: 6.144 4.096 2.048 1.024 0.512 0.256
    !SPS <rate>            shortcut: 8 16 32 64 128 250 475 860
    !MUX <code|name>       0=A0-A1 1=A0-A3 2=A1-A3 3=A2-A3 4=A0 5=A1 6=A2 7=A3
    !MODE SINGLE|CONT
    !RUN 0|1               sampling on/off (default on)
    !STREAM 0|1            per-sample $S lines on/off
    !REPORT <ms>           $M statistics period (0 = off)
    !ZERO                  set OFFSET so the present input reads 0 V
    !CAP <n>               capture n samples to RAM at full speed, then dump
                           $CAPH, n x $C,<dt_us>,<raw>, $CAPE
    !OSC                   measure the ADS1115 oscillator (conversion time vs nominal);
                           CONT mode without RDY then paces reads with the result
    !REGS                  dump the ADS1115 registers
    !SAVE / !DEFAULTS      store config in flash / restore compiled defaults
  Data lines
    $S,<t_us>,<raw>,<v_adc>,<v_in>
    $M,<n>,<mean_raw>,<std_raw>,<min>,<max>,<v_in_mean>,<v_in_std>,<sps>,<clip>,<i2cerr>,<drop>
      v_in is the voltage at J6 for MUX 0; for any other MUX it is the ADC pin voltage.
*/

#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>

#define FW_VERSION "1.0"
#define ADS_ADDR 0x48

// ---------------------------------------------------------------- ADS1115
enum { REG_CONV = 0, REG_CFG = 1, REG_LO = 2, REG_HI = 3 };

static const float FSR_V[8]     = {6.144f, 4.096f, 2.048f, 1.024f, 0.512f, 0.256f, 0.256f, 0.256f};
static const uint16_t DR_SPS[8] = {8, 16, 32, 64, 128, 250, 475, 860};
static const char *MUX_NAME[8]  = {"A0-A1", "A0-A3", "A1-A3", "A2-A3", "A0", "A1", "A2", "A3"};

// ---------------------------------------------------------------- config
struct Config {
  uint32_t magic;
  uint16_t version;
  uint8_t pga, dr, mux, mode;     // mode 0 = single, 1 = continuous
  int8_t rdyPin;                  // -1 = no RDY line
  uint32_t i2cHz;
  uint16_t reportMs;
  float divTop, divBot;           // ohms; ratio = bot / (top + bot)
  float amcGain;                  // AMC3330 nominal 2.0
  float gainCal, offset;          // v_in = gainCal * v_nominal + offset
};
static const uint32_t CFG_MAGIC = 0x414D4333;  // "AMC3"
static const uint16_t CFG_VERSION = 1;
Config cfg;

void setDefaults() {
  cfg.magic = CFG_MAGIC;
  cfg.version = CFG_VERSION;
  cfg.pga = 2;          // +-2.048 V = whole AMC range
  cfg.dr = 7;           // 860 SPS
  cfg.mux = 0;
  cfg.mode = 0;
  cfg.rdyPin = -1;
  cfg.i2cHz = 400000;
  cfg.reportMs = 250;
  cfg.divTop = 998000.0f;  // Rv1 + Rv2
  cfg.divBot = 22000.0f;   // Rv3
  cfg.amcGain = 2.0f;
  cfg.gainCal = 1.0f;
  cfg.offset = 0.0f;
}

// ---------------------------------------------------------------- state
bool running = true, streaming = false;
enum EngState { ENG_IDLE, ENG_WAIT, ENG_CONT };
EngState eng = ENG_IDLE;
uint32_t convStartUs = 0, waitUs = 0, nextReadUs = 0, contPeriodUs = 0;
uint32_t measuredConvUs[8] = {0};  // from !OSC, 0 = not measured
volatile bool rdyFlag = false;
volatile uint32_t rdyUs = 0;
int attachedRdy = -1;

// statistics window
uint32_t stN = 0, stClip = 0, i2cErr = 0, dropped = 0;
double stSum = 0, stSum2 = 0;
int16_t stMin = 32767, stMax = -32768;
uint32_t stStartUs = 0, lastReportMs = 0;

// ---------------------------------------------------------------- I2C helpers
bool adsWrite(uint8_t reg, uint16_t v) {
  Wire.beginTransmission(ADS_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(v >> 8));
  Wire.write((uint8_t)v);
  if (Wire.endTransmission() != 0) { i2cErr++; return false; }
  return true;
}

uint8_t curPtr = 0xFF;  // register pointer last written

bool adsSetPtr(uint8_t reg) {
  Wire.beginTransmission(ADS_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) { i2cErr++; curPtr = 0xFF; return false; }
  curPtr = reg;
  return true;
}

bool adsRead(uint8_t reg, uint16_t &v) {
  if (curPtr != reg && !adsSetPtr(reg)) return false;
  if (Wire.requestFrom((uint8_t)ADS_ADDR, (uint8_t)2) != 2) { i2cErr++; curPtr = 0xFF; return false; }
  v = ((uint16_t)Wire.read() << 8) | Wire.read();
  return true;
}

uint16_t cfgWord(bool single, bool start) {
  uint16_t w = 0;
  if (start) w |= 0x8000;
  w |= (uint16_t)(cfg.mux & 7) << 12;
  w |= (uint16_t)(cfg.pga & 7) << 9;
  if (single) w |= 0x0100;
  w |= (uint16_t)(cfg.dr & 7) << 5;
  // comparator: with RDY, assert after one conversion (COMP_QUE=00), else disabled (11)
  w |= (cfg.rdyPin >= 0) ? 0x0000 : 0x0003;
  return w;
}

// ---------------------------------------------------------------- scaling
float lsbV() { return FSR_V[cfg.pga & 7] / 32768.0f; }
float ratio() { return cfg.divBot / (cfg.divTop + cfg.divBot); }
float rawToAdc(float raw) { return raw * lsbV(); }
float adcToIn(float vadc) {
  if (cfg.mux != 0) return vadc;
  return cfg.gainCal * (vadc / cfg.amcGain / ratio()) + cfg.offset;
}
float inScale() { return cfg.mux != 0 ? 1.0f : cfg.gainCal / cfg.amcGain / ratio(); }  // dV_in / dV_adc

uint32_t nominalConvUs() { return 1000000UL / DR_SPS[cfg.dr & 7]; }

// ---------------------------------------------------------------- RDY
void rdyIsr() { rdyUs = micros(); rdyFlag = true; }

void setupRdy() {
  if (attachedRdy >= 0) { detachInterrupt(digitalPinToInterrupt(attachedRdy)); attachedRdy = -1; }
  if (cfg.rdyPin >= 0) {
    pinMode(cfg.rdyPin, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(cfg.rdyPin), rdyIsr, FALLING);
    attachedRdy = cfg.rdyPin;
    // RDY mode: Hi_thresh MSB = 1, Lo_thresh MSB = 0
    adsWrite(REG_HI, 0x8000);
    adsWrite(REG_LO, 0x0000);
  } else {
    adsWrite(REG_HI, 0x7FFF);
    adsWrite(REG_LO, 0x8000);
  }
}

// ---------------------------------------------------------------- engine
void doOsc();
void resetStats() {
  stN = 0; stClip = 0; stSum = 0; stSum2 = 0;
  stMin = 32767; stMax = -32768;
  stStartUs = micros();
}

void engineStop() {
  // a single-shot write with OS=0 puts the part back into power-down mode
  adsWrite(REG_CFG, cfgWord(true, false));
  eng = ENG_IDLE;
}

void engineRestart() {
  Wire.setClock(cfg.i2cHz);
  setupRdy();
  rdyFlag = false;
  curPtr = 0xFF;
  resetStats();
  if (!running) { engineStop(); return; }
  if (cfg.mode == 1) {
    if (cfg.rdyPin < 0 && measuredConvUs[cfg.dr] == 0) { doOsc(); return; }  // doOsc restarts us
    adsWrite(REG_CFG, cfgWord(false, false));
    convStartUs = micros();
    contPeriodUs = measuredConvUs[cfg.dr] ? measuredConvUs[cfg.dr] : nominalConvUs();
    nextReadUs = convStartUs + contPeriodUs + 30;  // first conversion + margin
    eng = ENG_CONT;
  } else {
    eng = ENG_IDLE;
  }
}

// start a single-shot conversion
bool startSingle() {
  rdyFlag = false;
  if (!adsWrite(REG_CFG, cfgWord(true, true))) return false;
  convStartUs = micros();
  curPtr = REG_CFG;
  // the oscillator can run 10 % fast; stay off the bus until 88 % of nominal
  waitUs = (nominalConvUs() * 88) / 100;
  eng = ENG_WAIT;
  return true;
}

// returns true and fills raw/t when a new sample is available
bool engineService(int16_t &raw, uint32_t &t) {
  uint32_t now = micros();
  if (eng == ENG_IDLE) {
    if (cfg.mode == 0) startSingle();
    return false;
  }
  if (eng == ENG_WAIT) {
    if (cfg.rdyPin >= 0) {
      if (!rdyFlag) {
        if (now - convStartUs > 3 * nominalConvUs() + 2000) eng = ENG_IDLE;  // lost: restart
        return false;
      }
    } else {
      if (now - convStartUs < waitUs) return false;
      uint16_t c;
      if (!adsRead(REG_CFG, c)) { eng = ENG_IDLE; return false; }
      if (!(c & 0x8000)) {
        if (now - convStartUs > 3 * nominalConvUs() + 2000) eng = ENG_IDLE;
        return false;
      }
    }
    uint16_t v;
    t = convStartUs;
    if (!adsRead(REG_CONV, v)) { eng = ENG_IDLE; return false; }
    raw = (int16_t)v;
    startSingle();  // next conversion starts right away
    return true;
  }
  // continuous
  if (cfg.rdyPin >= 0) {
    if (!rdyFlag) return false;
    noInterrupts(); t = rdyUs; rdyFlag = false; interrupts();
  } else {
    if ((int32_t)(now - nextReadUs) < 0) return false;
    t = nextReadUs;
    nextReadUs += contPeriodUs;
    if ((int32_t)(now - nextReadUs) > (int32_t)contPeriodUs) nextReadUs = now + contPeriodUs;  // fell behind
  }
  uint16_t v;
  if (!adsRead(REG_CONV, v)) return false;
  raw = (int16_t)v;
  return true;
}

// ---------------------------------------------------------------- output
bool canWrite(int n) { return Serial.availableForWrite() >= n; }

void onSample(int16_t raw, uint32_t t) {
  stN++;
  stSum += raw;
  stSum2 += (double)raw * raw;
  if (raw < stMin) stMin = raw;
  if (raw > stMax) stMax = raw;
  if (raw >= 32767 || raw <= -32768) stClip++;
  if (streaming) {
    if (canWrite(64)) {
      float va = rawToAdc(raw);
      Serial.printf("$S,%lu,%d,%.6f,%.6f\n", (unsigned long)t, raw, va, adcToIn(va));
    } else {
      dropped++;
    }
  }
}

void report() {
  if (stN == 0) {
    if (canWrite(80)) Serial.printf("$M,0,0,0,0,0,0,0,0,0,%lu,%lu\n", (unsigned long)i2cErr, (unsigned long)dropped);
    resetStats();
    return;
  }
  double mean = stSum / stN;
  double var = stSum2 / stN - mean * mean;
  if (var < 0) var = 0;
  double sd = sqrt(var);
  float el = (micros() - stStartUs) * 1e-6f;
  float sps = el > 0 ? stN / el : 0;
  float vmean = adcToIn(rawToAdc(mean));
  float vsd = fabsf(inScale()) * rawToAdc(sd);
  if (canWrite(160))
    Serial.printf("$M,%lu,%.3f,%.3f,%d,%d,%.7f,%.7f,%.2f,%lu,%lu,%lu\n", (unsigned long)stN, mean, sd,
                  stMin, stMax, vmean, vsd, sps, (unsigned long)stClip, (unsigned long)i2cErr,
                  (unsigned long)dropped);
  resetStats();
}

void printInfo() {
  Serial.printf("$INFO,AMC3330_w_ADS1115Board,%s,pga=%.3f,sps=%u,mux=%s,mode=%s,i2c=%lu,rdy=%d,"
                "ratio=%.7f,amcgain=%.4f,gaincal=%.6f,offset=%.6f,lsb_in=%.4e\n",
                FW_VERSION, FSR_V[cfg.pga], DR_SPS[cfg.dr], MUX_NAME[cfg.mux], cfg.mode ? "CONT" : "SINGLE",
                (unsigned long)cfg.i2cHz, cfg.rdyPin, ratio(), cfg.amcGain, cfg.gainCal, cfg.offset,
                lsbV() * inScale());
}

void printCfg() {
  Serial.printf("$CFG,PGA,%u,%.3f\n", cfg.pga, FSR_V[cfg.pga]);
  Serial.printf("$CFG,SPS,%u,%u\n", cfg.dr, DR_SPS[cfg.dr]);
  Serial.printf("$CFG,MUX,%u,%s\n", cfg.mux, MUX_NAME[cfg.mux]);
  Serial.printf("$CFG,MODE,%u,%s\n", cfg.mode, cfg.mode ? "CONT" : "SINGLE");
  Serial.printf("$CFG,I2C,%lu\n", (unsigned long)cfg.i2cHz);
  Serial.printf("$CFG,RDYPIN,%d\n", cfg.rdyPin);
  Serial.printf("$CFG,REPORT,%u\n", cfg.reportMs);
  Serial.printf("$CFG,DIVTOP,%.1f\n", cfg.divTop);
  Serial.printf("$CFG,DIVBOT,%.1f\n", cfg.divBot);
  Serial.printf("$CFG,AMCGAIN,%.5f\n", cfg.amcGain);
  Serial.printf("$CFG,GAINCAL,%.6f\n", cfg.gainCal);
  Serial.printf("$CFG,OFFSET,%.6f\n", cfg.offset);
  Serial.println("$CFGEND");
}

void printHelp() {
  Serial.println(F("# AMC3330 + ADS1115 board, fw " FW_VERSION));
  Serial.println(F("# !INFO !CFG !SET <key> <val> !PGA <fsr> !SPS <rate> !MUX <n> !MODE SINGLE|CONT"));
  Serial.println(F("# !RUN 0|1 !STREAM 0|1 !REPORT <ms> !ZERO !CAP <n> !OSC !REGS !SAVE !DEFAULTS"));
  Serial.println(F("# keys: PGA SPS MUX MODE I2C RDYPIN REPORT DIVTOP DIVBOT AMCGAIN GAINCAL OFFSET"));
}

// ---------------------------------------------------------------- capture
#define CAP_MAX 16384
static int16_t capRaw[CAP_MAX];
static uint32_t capT[CAP_MAX];

void doCapture(long n) {
  if (n < 1) n = 1;
  if (n > CAP_MAX) n = CAP_MAX;
  bool wasRunning = running;
  running = true;
  engineRestart();
  long got = 0;
  uint32_t t0 = micros(), lastUs = t0;
  uint32_t errs0 = i2cErr;
  while (got < n) {
    int16_t r; uint32_t t;
    if (engineService(r, t)) {
      capRaw[got] = r; capT[got] = t; got++;
      lastUs = micros();
    }
    if (micros() - lastUs > 2000000UL) break;  // stalled for 2 s
  }
  uint32_t el = micros() - t0;
  Serial.printf("$CAPH,%ld,%.3f,%u,%u,%s,%lu,%d,%.7e,%.7e\n", got, FSR_V[cfg.pga], DR_SPS[cfg.dr], cfg.mux,
                cfg.mode ? "CONT" : "SINGLE", (unsigned long)cfg.i2cHz, cfg.rdyPin, lsbV(), inScale());
  uint32_t tb = got ? capT[0] : 0;
  for (long i = 0; i < got; i++) Serial.printf("$C,%lu,%d\n", (unsigned long)(capT[i] - tb), capRaw[i]);
  Serial.printf("$CAPE,%ld,%lu,%lu\n", got, (unsigned long)el, (unsigned long)(i2cErr - errs0));
  running = wasRunning;
  engineRestart();
}

// measure the real single-shot conversion time (oscillator check).
// Each timed conversion = k * nominal + b, where k is the oscillator ratio and
// b is the fixed overhead (power-up + poll latency).  A straight-line fit over
// all eight data rates separates the two; the continuous mode paces with k.
float oscRatio = 1.0f, oscOverheadUs = 0.0f;

void doOsc() {
  bool wasRunning = running;
  uint8_t savedMode = cfg.mode, savedDr = cfg.dr;
  cfg.mode = 0;
  running = false;
  engineStop();                       // wait out any conversion in flight
  delay(130);
  Wire.setClock(cfg.i2cHz);
  double sx = 0, sy = 0, sxx = 0, sxy = 0; int npts = 0;
  uint32_t meanUs[8];
  for (uint8_t d = 0; d < 8; d++) {
    cfg.dr = d;
    int reps = d < 2 ? 3 : (d < 5 ? 12 : 48);
    double sum = 0; int ok = 0;
    for (int i = 0; i < reps; i++) {
      adsWrite(REG_CFG, cfgWord(true, true));
      uint32_t t0 = micros();
      curPtr = REG_CFG;
      uint16_t c = 0;
      // tight poll: no wait, so the resolution is one config read
      while (micros() - t0 < 3 * nominalConvUs() + 2000) {
        if (adsRead(REG_CFG, c) && (c & 0x8000)) break;
      }
      if (c & 0x8000) { sum += micros() - t0; ok++; }
    }
    meanUs[d] = ok ? (uint32_t)(sum / ok) : 0;
    if (ok) {
      double x = 1e6 / DR_SPS[d], y = meanUs[d];
      sx += x; sy += y; sxx += x * x; sxy += x * y; npts++;
    }
  }
  if (npts >= 3) {
    double den = npts * sxx - sx * sx;
    oscRatio = (npts * sxy - sx * sy) / den;
    oscOverheadUs = (sy - oscRatio * sx) / npts;
  }
  for (uint8_t d = 0; d < 8; d++) {
    double nom = 1e6 / DR_SPS[d];
    measuredConvUs[d] = (uint32_t)(oscRatio * nom + 0.5);
    Serial.printf("$OSC,%u,%u,%lu,%lu\n", d, DR_SPS[d], (unsigned long)meanUs[d], (unsigned long)measuredConvUs[d]);
  }
  Serial.printf("$OSCFIT,%.5f,%.1f\n", oscRatio, oscOverheadUs);
  Serial.printf("# ADS1115 oscillator: conversions take %.3f x nominal (real data rate %+.2f %%), "
                "single-shot overhead %.0f us\n", oscRatio, (1.0 / oscRatio - 1.0) * 100.0, oscOverheadUs);
  cfg.mode = savedMode;
  cfg.dr = savedDr;
  running = wasRunning;
  engineRestart();
}

// ---------------------------------------------------------------- commands
int parsePga(const String &s) {
  float f = s.toFloat();
  if (s.indexOf('.') < 0 && f >= 0 && f <= 5) return (int)f;
  for (int i = 0; i < 6; i++) if (fabsf(f - FSR_V[i]) < 0.01f) return i;
  return -1;
}
int parseSps(const String &s) {
  long r = s.toInt();
  for (int i = 0; i < 8; i++) if (r == DR_SPS[i]) return i;
  return -1;
}
int parseMux(String s) {
  s.toUpperCase();
  for (int i = 0; i < 8; i++) if (s == MUX_NAME[i]) return i;
  if (s.length() == 1 && isdigit(s[0])) { int v = s.toInt(); if (v <= 7) return v; }
  return -1;
}

bool setKey(String key, const String &val) {
  key.toUpperCase();
  if (key == "PGA") { int v = parsePga(val); if (v < 0) return false; cfg.pga = v; }
  else if (key == "SPS") { int v = parseSps(val); if (v < 0) return false; cfg.dr = v; }
  else if (key == "MUX") { int v = parseMux(val); if (v < 0) return false; cfg.mux = v; }
  else if (key == "MODE") {
    String u = val; u.toUpperCase();
    if (u == "SINGLE" || u == "0") cfg.mode = 0;
    else if (u == "CONT" || u == "1") cfg.mode = 1;
    else return false;
  }
  else if (key == "I2C") { long v = val.toInt(); if (v < 10000 || v > 1000000) return false; cfg.i2cHz = v; }
  else if (key == "RDYPIN") { long v = val.toInt(); if (v < -1 || v > 29) return false; cfg.rdyPin = v; }
  else if (key == "REPORT") { long v = val.toInt(); if (v < 0 || v > 60000) return false; cfg.reportMs = v; }
  else if (key == "DIVTOP") { float v = val.toFloat(); if (v <= 0) return false; cfg.divTop = v; }
  else if (key == "DIVBOT") { float v = val.toFloat(); if (v <= 0) return false; cfg.divBot = v; }
  else if (key == "AMCGAIN") { float v = val.toFloat(); if (v <= 0) return false; cfg.amcGain = v; }
  else if (key == "GAINCAL") { float v = val.toFloat(); if (v < 0.5f || v > 2.0f) return false; cfg.gainCal = v; }
  else if (key == "OFFSET") { cfg.offset = val.toFloat(); }
  else return false;
  return true;
}

void saveCfg() {
  EEPROM.put(0, cfg);
  bool ok = EEPROM.commit();
  Serial.printf("# config %s\n", ok ? "saved" : "SAVE FAILED");
  Serial.printf("$OK,SAVE,%d\n", ok ? 1 : 0);
}

void loadCfg() {
  EEPROM.get(0, cfg);
  if (cfg.magic != CFG_MAGIC || cfg.version != CFG_VERSION || cfg.pga > 5 || cfg.dr > 7 || cfg.mux > 7) {
    setDefaults();
    Serial.println("# no saved config, using defaults");
  }
}

void doZero() {
  // average ~0.5 s of samples at the present settings
  bool wasRunning = running;
  running = true;
  engineRestart();
  double sum = 0; long n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 500 || n < 4) {
    int16_t r; uint32_t t;
    if (engineService(r, t)) { sum += r; n++; }
    if (millis() - t0 > 20000) break;
  }
  if (n) {
    float vNoOff = adcToIn(rawToAdc(sum / n)) - cfg.offset;
    cfg.offset = -vNoOff;
    Serial.printf("# zeroed on %ld samples, OFFSET = %.6f V (not saved; !SAVE to keep)\n", n, cfg.offset);
    Serial.printf("$CFG,OFFSET,%.6f\n", cfg.offset);
  }
  running = wasRunning;
  engineRestart();
}

void doRegs() {
  const char *names[4] = {"CONV", "CONFIG", "LO_THRESH", "HI_THRESH"};
  for (uint8_t r = 0; r < 4; r++) {
    uint16_t v = 0;
    bool ok = adsRead(r, v);
    Serial.printf("$REG,%s,0x%04X,%s\n", names[r], v, ok ? "ok" : "I2C ERROR");
  }
}

void handleCommand(String line) {
  line.trim();
  if (!line.length()) return;
  if (line[0] != '!') { Serial.println("# commands start with '!' (try !HELP)"); return; }
  line = line.substring(1);
  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp);
  String arg = sp < 0 ? "" : line.substring(sp + 1);
  arg.trim();
  cmd.toUpperCase();

  if (cmd == "HELP") printHelp();
  else if (cmd == "INFO") printInfo();
  else if (cmd == "CFG") printCfg();
  else if (cmd == "REGS") doRegs();
  else if (cmd == "SAVE") saveCfg();
  else if (cmd == "DEFAULTS") { setDefaults(); engineRestart(); Serial.println("$OK,DEFAULTS"); printInfo(); }
  else if (cmd == "RUN") { running = arg.toInt() != 0; engineRestart(); Serial.printf("$OK,RUN,%d\n", running); }
  else if (cmd == "STREAM") { streaming = arg.toInt() != 0; Serial.printf("$OK,STREAM,%d\n", streaming); }
  else if (cmd == "ZERO") doZero();
  else if (cmd == "CAP") doCapture(arg.toInt());
  else if (cmd == "OSC") doOsc();
  else if (cmd == "SET" || cmd == "PGA" || cmd == "SPS" || cmd == "MUX" || cmd == "MODE" || cmd == "I2C" ||
           cmd == "REPORT") {
    String key = cmd, val = arg;
    if (cmd == "SET") {
      int s2 = arg.indexOf(' ');
      if (s2 < 0) { Serial.println("$ERR,SET needs <key> <value>"); return; }
      key = arg.substring(0, s2);
      val = arg.substring(s2 + 1);
      val.trim();
    }
    if (!setKey(key, val)) { Serial.printf("$ERR,bad %s value '%s'\n", key.c_str(), val.c_str()); return; }
    engineRestart();
    key.toUpperCase();
    Serial.printf("$OK,%s,%s\n", key.c_str(), val.c_str());
    printInfo();
  }
  else Serial.printf("$ERR,unknown command '%s'\n", cmd.c_str());
}

// ---------------------------------------------------------------- main
String rxLine;

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) {}
  EEPROM.begin(256);
  loadCfg();
  Wire.begin();
  Wire.setClock(cfg.i2cHz);
  Wire.setTimeout(25);
  uint16_t c;
  if (adsRead(REG_CFG, c)) Serial.printf("# ADS1115 found at 0x%02X, config 0x%04X\n", ADS_ADDR, c);
  else Serial.println("$ERR,ADS1115 not answering at 0x48 -- check Qwiic cable / power");
  engineRestart();
  printHelp();
  printInfo();
  lastReportMs = millis();
}

void loop() {
  int16_t raw; uint32_t t;
  if (running && engineService(raw, t)) onSample(raw, t);

  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (rxLine.length()) handleCommand(rxLine); rxLine = ""; }
    else if (rxLine.length() < 120) rxLine += ch;
  }

  if (cfg.reportMs && running && millis() - lastReportMs >= cfg.reportMs) {
    lastReportMs += cfg.reportMs;
    if (millis() - lastReportMs > cfg.reportMs) lastReportMs = millis();
    report();
  }
}
