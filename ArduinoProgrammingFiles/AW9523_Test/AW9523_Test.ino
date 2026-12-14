/*
 * AW9523_Test.ino
 *
 * Serial test bench for the Adafruit AW9523 GPIO expander / LED driver
 * breakout (Adafruit #4886). Pair it with aw9523_gui.py, or type commands
 * into any serial monitor at 115200 baud (newline line ending).
 *
 * The AW9523 has 16 pins: P0_0..P0_7 (pins 0-7) and P1_0..P1_7 (pins 8-15).
 * Each pin can be:
 *   IN   GPIO input (can raise the INT line when it changes)
 *   OUT  GPIO output. Port 0 is open-drain by default; this sketch switches it
 *        to push-pull. Port 1 is always push-pull.
 *   LED  constant-current sink, 256 steps (DIM 0-255). Wire the LED anode to
 *        VIN and the cathode to the pin, with no resistor needed. Full scale
 *        is set chip-wide by ISEL: 37 mA, 3/4, 1/2 or 1/4 of that.
 *
 * Uses Wire directly (no library), so every register can be poked.
 * Builds on any Arduino core.
 *
 * Wiring: STEMMA QT / Qwiic cable to the board's I2C port. That is Wire on
 * most boards. On an Uno R4 WiFi Qwiic connector, set AW_WIRE to Wire1 below.
 * Optional: AW9523 INT -> any GPIO (!INTPIN,n), RST -> any GPIO (!RSTPIN,n).
 * Address 0x58 by default; the A0/A1 jumpers give 0x59-0x5B. Boot auto-finds it.
 *
 * Startup: the sketch finds the chip and runs !INIT, a soft reset followed by
 * these safe defaults:
 *   - every pin is an input in GPIO mode, with interrupts off
 *   - Port 0 is push-pull
 *   - ISEL = 1/4 (9.25 mA full scale), so a bare LED cannot get 37 mA
 *
 * Protocol (same style as the other Micro-DMM sketches):
 *   commands  !CMD,arg,...   (case-insensitive; numbers may be 0x.. hex)
 *   data      $TAG,field,... (machine-readable, all hex unless noted)
 *   anything else is human-readable chatter
 *   Send !HELP for the command list.
 */

#include <Wire.h>

// ------------------------------------------------------------------ settings
#ifndef AW_WIRE
#define AW_WIRE Wire            // Wire1 for an Uno R4 WiFi Qwiic connector
#endif
static const int      INT_PIN_DEFAULT = -1;      // MCU pin wired to AW9523 INT
static const int      RST_PIN_DEFAULT = -1;      // MCU pin wired to AW9523 RST
static const uint32_t BAUD            = 115200;
static const uint32_t I2C_HZ_DEFAULT  = 400000;
static const uint16_t POLL_MS_DEFAULT = 20;      // input change polling

// ----------------------------------------------------------------- registers
static const uint8_t REG_IN0    = 0x00;   // input level      (P1 at +1)
static const uint8_t REG_OUT0   = 0x02;   // output latch     (P1 at +1)
static const uint8_t REG_CFG0   = 0x04;   // 1 = input, 0 = output
static const uint8_t REG_INT0   = 0x06;   // 0 = interrupt ENABLED, 1 = masked
static const uint8_t REG_ID     = 0x10;   // reads 0x23
static const uint8_t REG_GCR    = 0x11;   // b4 GPOMD (1 = P0 push-pull), b1:0 ISEL
static const uint8_t REG_LED0   = 0x12;   // 0 = LED (constant current), 1 = GPIO
static const uint8_t REG_RESET  = 0x7F;   // write 0x00 = soft reset
static const uint8_t CHIP_ID    = 0x23;
static const uint8_t GCR_GPOMD  = 0x10;
static const uint8_t GCR_ISEL   = 0x03;   // 0 = Imax(37 mA) 1 = 3/4 2 = 1/2 3 = 1/4

// Enums sit above the first function so the .ino prototype generator sees them.
enum PinMode3 { M_IN, M_OUT, M_LED };
enum FxMode { FX_OFF, FX_BREATHE, FX_CHASE, FX_BLINK, FX_COUNT };

// DIM registers are not in pin order (datasheet table 13).
static uint8_t dimReg(uint8_t pin) {
  if (pin < 8)  return 0x24 + pin;        // P0_0..P0_7 -> 0x24..0x2B
  if (pin < 12) return 0x20 + pin - 8;    // P1_0..P1_3 -> 0x20..0x23
  return 0x2C + pin - 12;                 // P1_4..P1_7 -> 0x2C..0x2F
}

// -------------------------------------------------------------------- state
static uint8_t  awAddr  = 0x58;
static int      intPin  = INT_PIN_DEFAULT;
static int      rstPin  = RST_PIN_DEFAULT;
static uint32_t i2cHz   = I2C_HZ_DEFAULT;
static uint16_t pollMs  = POLL_MS_DEFAULT;
static uint8_t  i2cErr  = 0;              // last Wire error code (0 = ok)
static uint8_t  dimShadow[16];            // last DIM written per pin
static uint16_t lastIn  = 0;
static bool     lastInValid = false;
static uint32_t lastPollMs  = 0;

static const char *const FX_NAMES[] = { "OFF", "BREATHE", "CHASE", "BLINK", "COUNT" };
static FxMode   fxMode   = FX_OFF;
static uint16_t fxPeriod = 1000;          // ms; cycle (BREATHE) or step (others)
static uint16_t fxMask   = 0;             // pins the effect drives
static uint32_t fxStart  = 0, fxLast = 0;
static uint16_t fxStep   = 0;

// --------------------------------------------------------------- formatting
static void printHex2(uint8_t v) {
  if (v < 0x10) Serial.print('0');
  Serial.print(v, HEX);
}
static void printHex4(uint16_t v) { printHex2(v >> 8); printHex2(v & 0xFF); }
static void printPinName(uint8_t pin) {
  Serial.print('P'); Serial.print(pin >> 3); Serial.print('_'); Serial.print(pin & 7);
}

static void replyOk(const char *cmd)  { Serial.print(F("$OK,"));  Serial.println(cmd); }
static void replyErr(const char *msg) { Serial.print(F("$ERR,")); Serial.println(msg); }
static void replyI2cErr() {
  Serial.print(F("$ERR,I2C,")); Serial.print(i2cErr);
  Serial.println(F("   (2 = addr NACK: wiring/address? 3 = data NACK, 5 = short read)"));
}

// ---------------------------------------------------------------- I2C layer
static bool awWrite(uint8_t reg, uint8_t val) {
  AW_WIRE.beginTransmission(awAddr);
  AW_WIRE.write(reg);
  AW_WIRE.write(val);
  i2cErr = AW_WIRE.endTransmission();
  return i2cErr == 0;
}

static bool awRead(uint8_t reg, uint8_t &val) {
  AW_WIRE.beginTransmission(awAddr);
  AW_WIRE.write(reg);
  i2cErr = AW_WIRE.endTransmission(false);           // repeated start
  if (i2cErr) return false;
  if (AW_WIRE.requestFrom((int)awAddr, (int)1) != 1) { i2cErr = 5; return false; }
  val = AW_WIRE.read();
  return true;
}

// Port 0 is at baseReg, Port 1 at baseReg+1. Each is a separate single-byte
// access, so this doesn't depend on register auto-increment.
static bool awRead16(uint8_t baseReg, uint16_t &v) {
  uint8_t lo, hi;
  if (!awRead(baseReg, lo) || !awRead(baseReg + 1, hi)) return false;
  v = (uint16_t)lo | ((uint16_t)hi << 8);
  return true;
}
static bool awWrite16(uint8_t baseReg, uint16_t v) {
  return awWrite(baseReg, v & 0xFF) && awWrite(baseReg + 1, v >> 8);
}

static bool awSetBit(uint8_t baseReg, uint8_t pin, bool one) {
  uint8_t reg = baseReg + (pin >> 3), v;
  if (!awRead(reg, v)) return false;
  uint8_t m = 1 << (pin & 7);
  v = one ? (v | m) : (v & ~m);
  return awWrite(reg, v);
}

static bool awUpdateBits(uint8_t reg, uint8_t mask, uint8_t bits) {
  uint8_t v;
  if (!awRead(reg, v)) return false;
  return awWrite(reg, (v & ~mask) | (bits & mask));
}

static bool chipPresent(uint8_t addr) {
  uint8_t save = awAddr, id = 0;
  awAddr = addr;
  bool ok = awRead(REG_ID, id) && id == CHIP_ID;
  awAddr = save;
  return ok;
}

// --------------------------------------------------------------- operations
static bool setPinMode(uint8_t pin, PinMode3 m) {
  // IN: CFG=1 LED=1 | OUT: CFG=0 LED=1 | LED: CFG=0 LED=0 (as Adafruit's lib)
  return awSetBit(REG_CFG0, pin, m == M_IN) && awSetBit(REG_LED0, pin, m != M_LED);
}

static bool setAllModes(PinMode3 m) {
  return awWrite16(REG_CFG0, m == M_IN ? 0xFFFF : 0x0000) &&
         awWrite16(REG_LED0, m == M_LED ? 0x0000 : 0xFFFF);
}

static bool setDim(uint8_t pin, uint8_t v) {
  dimShadow[pin] = v;
  return awWrite(dimReg(pin), v);
}

static bool readModeMasks(uint16_t &outMask, uint16_t &ledMask) {
  uint16_t cfg, led;
  if (!awRead16(REG_CFG0, cfg) || !awRead16(REG_LED0, led)) return false;
  ledMask = ~led;                  // LED mode bit is 0
  outMask = ~cfg & led;            // CFG=0 and GPIO mode
  return true;
}

static bool softReset() {
  bool ok = awWrite(REG_RESET, 0x00);
  delay(2);
  memset(dimShadow, 0, sizeof dimShadow);
  lastInValid = false;
  return ok;
}

static bool hardReset() {
  if (rstPin < 0) return false;
  pinMode(rstPin, OUTPUT);
  digitalWrite(rstPin, LOW);
  delay(1);                        // datasheet needs >20 us
  digitalWrite(rstPin, HIGH);
  delay(2);
  memset(dimShadow, 0, sizeof dimShadow);
  lastInValid = false;
  return true;
}

// Soft reset followed by known, safe defaults.
static bool awInit() {
  fxMode = FX_OFF;
  if (!softReset()) return false;
  uint8_t id;
  if (!awRead(REG_ID, id)) return false;
  if (id != CHIP_ID) { i2cErr = 0; return false; }
  bool ok = awWrite16(REG_LED0, 0xFFFF)        // all GPIO mode
         && awWrite16(REG_CFG0, 0xFFFF)        // all inputs
         && awWrite16(REG_INT0, 0xFFFF)        // interrupts masked
         && awWrite16(REG_OUT0, 0x0000)
         && awWrite(REG_GCR, GCR_GPOMD | 0x03); // P0 push-pull, ISEL 1/4
  for (uint8_t p = 0; p < 16 && ok; p++) ok = setDim(p, 0);
  uint16_t in;
  if (ok) ok = awRead16(REG_IN0, in);          // clears any pending INT
  return ok;
}

// --------------------------------------------------------------- reporting
// $STATE,addr,id,gcr,cfg,ledmode,out,in,inten,dim0,...,dim15  (all hex)
static void printState() {
  uint8_t id = 0, gcr = 0;
  uint16_t cfg = 0, led = 0, out = 0, in = 0, ien = 0;
  if (!(awRead(REG_ID, id) && awRead(REG_GCR, gcr) && awRead16(REG_CFG0, cfg) &&
        awRead16(REG_LED0, led) && awRead16(REG_OUT0, out) &&
        awRead16(REG_IN0, in) && awRead16(REG_INT0, ien))) {
    replyI2cErr();
    return;
  }
  lastIn = in; lastInValid = true;
  Serial.print(F("$STATE,"));
  printHex2(awAddr); Serial.print(','); printHex2(id);  Serial.print(',');
  printHex2(gcr);    Serial.print(','); printHex4(cfg); Serial.print(',');
  printHex4(led);    Serial.print(','); printHex4(out); Serial.print(',');
  printHex4(in);     Serial.print(','); printHex4(ien);
  for (uint8_t p = 0; p < 16; p++) { Serial.print(','); printHex2(dimShadow[p]); }
  Serial.println();
}

// Human-readable pin table, handy in a plain serial monitor.
static void printShow() {
  uint8_t gcr;
  uint16_t cfg, led, out, in, ien;
  if (!(awRead(REG_GCR, gcr) && awRead16(REG_CFG0, cfg) && awRead16(REG_LED0, led) &&
        awRead16(REG_OUT0, out) && awRead16(REG_IN0, in) && awRead16(REG_INT0, ien))) {
    replyI2cErr();
    return;
  }
  static const char *const iselTxt[] = { "37 mA", "27.75 mA", "18.5 mA", "9.25 mA" };
  Serial.print(F("AW9523 @0x")); printHex2(awAddr);
  Serial.print(F("  P0 ")); Serial.print((gcr & GCR_GPOMD) ? F("push-pull") : F("OPEN-DRAIN"));
  Serial.print(F("  LED full scale ")); Serial.println(iselTxt[gcr & GCR_ISEL]);
  Serial.println(F(" pin  name  mode  out  in  int  dim"));
  for (uint8_t p = 0; p < 16; p++) {
    uint16_t m = 1u << p;
    const char *mode = !(led & m) ? "LED " : (cfg & m) ? "IN  " : "OUT ";
    Serial.print(p < 10 ? F("  ") : F(" ")); Serial.print(p); Serial.print(F("  "));
    printPinName(p); Serial.print(F("  ")); Serial.print(mode);
    Serial.print(F("   ")); Serial.print((out & m) ? 1 : 0);
    Serial.print(F("    ")); Serial.print((in & m) ? 1 : 0);
    Serial.print(F("   ")); Serial.print((ien & m) ? '-' : 'Y');
    Serial.print(F("   ")); Serial.println(dimShadow[p]);
  }
}

static void printRegLine(uint8_t reg) {
  uint8_t v;
  Serial.print(F("$REG,")); printHex2(reg); Serial.print(',');
  if (awRead(reg, v)) printHex2(v); else Serial.print(F("--"));
  Serial.println();
}

static void doScan() {
  Serial.println(F("Scanning I2C 0x08-0x77..."));
  Serial.print(F("$SCAN"));
  uint8_t n = 0;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    AW_WIRE.beginTransmission(a);
    if (AW_WIRE.endTransmission() == 0) {
      Serial.print(','); printHex2(a);
      if (a >= 0x58 && a <= 0x5B && chipPresent(a)) Serial.print('*');
      n++;
    }
  }
  Serial.println();
  Serial.print(n); Serial.println(F(" device(s); * = AW9523 (ID 0x23)"));
}

static void doBench() {
  const uint16_t N = 200;
  uint8_t out0 = 0, tmp;
  if (!awRead(REG_OUT0, out0)) { replyI2cErr(); return; }
  uint32_t t0 = micros();
  for (uint16_t i = 0; i < N; i++) awWrite(REG_OUT0, out0);   // rewrites same value
  uint32_t t1 = micros();
  for (uint16_t i = 0; i < N; i++) awRead(REG_IN0, tmp);
  uint32_t t2 = micros();
  uint32_t wUs = (t1 - t0) / N, rUs = (t2 - t1) / N;
  Serial.print(F("$BENCH,")); Serial.print(wUs); Serial.print(',');
  Serial.print(rUs); Serial.print(','); Serial.println(i2cHz);
  Serial.print(F("Register write ")); Serial.print(wUs); Serial.print(F(" us, read "));
  Serial.print(rUs); Serial.print(F(" us at ")); Serial.print(i2cHz / 1000);
  Serial.print(F(" kHz -> max pin toggle ~"));
  Serial.print(wUs ? 500000UL / wUs : 0); Serial.println(F(" Hz"));
}

// --------------------------------------------------------------- effects
static bool fxBegin(FxMode m) {
  uint16_t outMask = 0, ledMask = 0;
  if (m != FX_OFF && !readModeMasks(outMask, ledMask)) { replyI2cErr(); return false; }
  if (m == FX_BREATHE || m == FX_CHASE) fxMask = ledMask;
  else if (m == FX_BLINK || m == FX_COUNT) fxMask = outMask;
  if (m != FX_OFF && fxMask == 0) {
    replyErr((m == FX_BREATHE || m == FX_CHASE) ? "FX,no pins in LED mode"
                                                : "FX,no pins in OUT mode");
    return false;
  }
  fxMode = m;
  fxStart = fxLast = millis();
  fxStep = 0;
  return true;
}

static void fxService() {
  if (fxMode == FX_OFF) return;
  uint32_t now = millis();
  if (fxMode == FX_BREATHE) {
    if (now - fxLast < 10) return;
    fxLast = now;
    uint32_t ph = (now - fxStart) % fxPeriod;
    uint32_t tri = (ph * 510UL) / fxPeriod;              // 0..509
    if (tri > 255) tri = 510 - tri;
    uint8_t v = (uint8_t)((tri * tri) / 255);            // rough gamma
    for (uint8_t p = 0; p < 16; p++)
      if (fxMask & (1u << p)) setDim(p, v);
    return;
  }
  if (now - fxLast < fxPeriod) return;
  fxLast = now;
  // pins in the mask, in order
  uint8_t pins[16], n = 0;
  for (uint8_t p = 0; p < 16; p++) if (fxMask & (1u << p)) pins[n++] = p;
  if (fxMode == FX_CHASE) {
    uint8_t cur = fxStep % n, prev = (cur + n - 1) % n;
    for (uint8_t i = 0; i < n; i++)
      setDim(pins[i], i == cur ? 255 : (i == prev && n > 2) ? 40 : 0);
  } else {
    uint16_t out;
    if (!awRead16(REG_OUT0, out)) return;
    uint16_t pattern = 0;
    if (fxMode == FX_BLINK) {
      pattern = (fxStep & 1) ? fxMask : 0;
    } else {                                    // COUNT: binary counter on the pins
      for (uint8_t i = 0; i < n; i++)
        if (fxStep & (1u << i)) pattern |= 1u << pins[i];
    }
    awWrite16(REG_OUT0, (out & ~fxMask) | pattern);
  }
  fxStep++;
}

// --------------------------------------------------------------- inputs
static void serviceInputs() {
  // INT is active-low and is cleared by reading the input registers.
  if (intPin >= 0 && digitalRead(intPin) == LOW) {
    uint16_t in;
    if (awRead16(REG_IN0, in)) {
      Serial.print(F("$INT,")); printHex4(in); Serial.println();
      lastIn = in; lastInValid = true;
    }
  }
  if (pollMs == 0) return;
  uint32_t now = millis();
  if (now - lastPollMs < pollMs) return;
  lastPollMs = now;
  uint16_t in;
  if (!awRead16(REG_IN0, in)) return;
  if (!lastInValid || in != lastIn) {
    Serial.print(F("$IN,")); printHex4(in); Serial.println();
    lastIn = in; lastInValid = true;
  }
}

// --------------------------------------------------------------- commands
static void printHelp() {
  Serial.println(F("AW9523 test bench. Pins 0-7 = P0_0..P0_7, 8-15 = P1_0..P1_7"));
  Serial.println(F(" !STATE            $STATE,addr,id,gcr,cfg,led,out,in,inten,dim0..15"));
  Serial.println(F(" !SHOW             human-readable pin table"));
  Serial.println(F(" !MODE,pin,IN|OUT|LED     !MODEALL,IN|OUT|LED"));
  Serial.println(F(" !OUT,pin,0|1      !OUTW,word   (16-bit output latch)"));
  Serial.println(F(" !DIM,pin,0-255    !DIMALL,0-255   (LED-mode current)"));
  Serial.println(F(" !INTEN,pin,0|1    !INTALL,0|1     (interrupt on input change)"));
  Serial.println(F(" !P0,PP|OD         Port 0 push-pull / open-drain"));
  Serial.println(F(" !ISEL,0-3         LED full scale: 0=37mA 1=3/4 2=1/2 3=1/4"));
  Serial.println(F(" !RREG,reg  !WREG,reg,val  !DUMP"));
  Serial.println(F(" !INIT (reset + safe defaults)  !SRST (soft reset)  !HRST (RST pin)"));
  Serial.println(F(" !SCAN  !ADDR,a  !I2C,hz  !POLL,ms (0=off)  !INTPIN,n  !RSTPIN,n (-1=none)"));
  Serial.println(F(" !FX,OFF|BREATHE|CHASE|BLINK|COUNT[,ms]  !BENCH  !HELP"));
}

static long num(const char *s) { return strtol(s, nullptr, 0); }

static bool parseMode(const char *s, PinMode3 &m) {
  if (!strcmp(s, "IN") || !strcmp(s, "INPUT"))  { m = M_IN;  return true; }
  if (!strcmp(s, "OUT") || !strcmp(s, "OUTPUT")) { m = M_OUT; return true; }
  if (!strcmp(s, "LED"))                          { m = M_LED; return true; }
  return false;
}

static void handleCommand(char *line) {
  for (char *c = line; *c; c++) *c = toupper((unsigned char)*c);
  char *argv[20];
  uint8_t argc = 0;
  for (char *tok = strtok(line, ", \t"); tok && argc < 20; tok = strtok(nullptr, ", \t"))
    argv[argc++] = tok;
  if (argc == 0) return;
  const char *cmd = argv[0];
  if (*cmd == '!') cmd++;

  #define NEED(n) if (argc < (n) + 1) { replyErr("ARGS"); return; }
  #define PIN_ARG(i) long pin = num(argv[i]); if (pin < 0 || pin > 15) { replyErr("PIN 0-15"); return; }
  #define I2C_OK(expr) if (!(expr)) { replyI2cErr(); return; }

  if (!strcmp(cmd, "HELP") || !strcmp(cmd, "?")) { printHelp(); return; }
  if (!strcmp(cmd, "STATE")) { printState(); return; }
  if (!strcmp(cmd, "SHOW"))  { printShow();  return; }
  if (!strcmp(cmd, "SCAN"))  { doScan();     return; }
  if (!strcmp(cmd, "BENCH")) { doBench();    return; }

  if (!strcmp(cmd, "MODE")) {
    NEED(2); PIN_ARG(1);
    PinMode3 m; if (!parseMode(argv[2], m)) { replyErr("MODE IN|OUT|LED"); return; }
    I2C_OK(setPinMode(pin, m)); replyOk("MODE"); return;
  }
  if (!strcmp(cmd, "MODEALL")) {
    NEED(1);
    PinMode3 m; if (!parseMode(argv[1], m)) { replyErr("MODE IN|OUT|LED"); return; }
    I2C_OK(setAllModes(m)); replyOk("MODEALL"); return;
  }
  if (!strcmp(cmd, "OUT")) {
    NEED(2); PIN_ARG(1);
    I2C_OK(awSetBit(REG_OUT0, pin, num(argv[2]) != 0)); replyOk("OUT"); return;
  }
  if (!strcmp(cmd, "OUTW")) {
    NEED(1); I2C_OK(awWrite16(REG_OUT0, (uint16_t)num(argv[1]))); replyOk("OUTW"); return;
  }
  if (!strcmp(cmd, "DIM")) {
    NEED(2); PIN_ARG(1);
    long v = constrain(num(argv[2]), 0L, 255L);
    I2C_OK(setDim(pin, v)); replyOk("DIM"); return;
  }
  if (!strcmp(cmd, "DIMALL")) {
    NEED(1);
    long v = constrain(num(argv[1]), 0L, 255L);
    for (uint8_t p = 0; p < 16; p++) I2C_OK(setDim(p, v));
    replyOk("DIMALL"); return;
  }
  if (!strcmp(cmd, "INTEN")) {
    NEED(2); PIN_ARG(1);
    // register bit 0 = enabled
    I2C_OK(awSetBit(REG_INT0, pin, num(argv[2]) == 0)); replyOk("INTEN"); return;
  }
  if (!strcmp(cmd, "INTALL")) {
    NEED(1); I2C_OK(awWrite16(REG_INT0, num(argv[1]) ? 0x0000 : 0xFFFF)); replyOk("INTALL"); return;
  }
  if (!strcmp(cmd, "P0")) {
    NEED(1);
    bool pp;
    if (!strcmp(argv[1], "PP")) pp = true;
    else if (!strcmp(argv[1], "OD")) pp = false;
    else { replyErr("P0 PP|OD"); return; }
    I2C_OK(awUpdateBits(REG_GCR, GCR_GPOMD, pp ? GCR_GPOMD : 0)); replyOk("P0"); return;
  }
  if (!strcmp(cmd, "ISEL")) {
    NEED(1);
    long v = num(argv[1]); if (v < 0 || v > 3) { replyErr("ISEL 0-3"); return; }
    I2C_OK(awUpdateBits(REG_GCR, GCR_ISEL, v)); replyOk("ISEL"); return;
  }
  if (!strcmp(cmd, "RREG")) {
    NEED(1); printRegLine((uint8_t)num(argv[1])); return;
  }
  if (!strcmp(cmd, "WREG")) {
    NEED(2);
    uint8_t reg = num(argv[1]), val = num(argv[2]);
    I2C_OK(awWrite(reg, val));
    for (uint8_t p = 0; p < 16; p++) if (dimReg(p) == reg) dimShadow[p] = val;
    if (reg == REG_RESET) { delay(2); memset(dimShadow, 0, sizeof dimShadow); }
    replyOk("WREG"); return;
  }
  if (!strcmp(cmd, "DUMP")) {
    for (uint8_t r = 0x00; r <= 0x07; r++) printRegLine(r);
    for (uint8_t r = 0x10; r <= 0x13; r++) printRegLine(r);
    for (uint8_t r = 0x20; r <= 0x2F; r++) printRegLine(r);
    Serial.println(F("$DUMPEND"));
    Serial.println(F("(DIM registers 0x20-0x2F may read back as 00: the chip may not support reading them)"));
    return;
  }
  if (!strcmp(cmd, "INIT")) {
    if (!awInit()) { replyErr("INIT failed (no AW9523 at this address?)"); return; }
    Serial.println(F("Init: all inputs, ints off, P0 push-pull, ISEL 1/4 (9.25 mA)"));
    replyOk("INIT"); return;
  }
  if (!strcmp(cmd, "SRST")) {
    fxMode = FX_OFF;
    I2C_OK(softReset());
    Serial.println(F("Soft reset: chip power-on defaults (note P0 open-drain, ISEL 37 mA)"));
    replyOk("SRST"); return;
  }
  if (!strcmp(cmd, "HRST")) {
    if (rstPin < 0) { replyErr("no RST pin; set one with !RSTPIN,n"); return; }
    fxMode = FX_OFF;
    hardReset(); replyOk("HRST"); return;
  }
  if (!strcmp(cmd, "ADDR")) {
    NEED(1);
    long a = num(argv[1]); if (a < 0x08 || a > 0x77) { replyErr("ADDR 0x08-0x77"); return; }
    fxMode = FX_OFF;
    awAddr = a; lastInValid = false;
    uint8_t id = 0; bool ok = awRead(REG_ID, id);
    Serial.print(F("$ADDR,")); printHex2(awAddr); Serial.print(',');
    if (ok) printHex2(id); else Serial.print(F("--"));
    Serial.println();
    if (!ok) replyI2cErr();
    else if (id != CHIP_ID) Serial.println(F("Warning: ID is not 0x23, not an AW9523?"));
    return;
  }
  if (!strcmp(cmd, "I2C")) {
    NEED(1);
    long hz = num(argv[1]); if (hz < 10000) { replyErr("I2C hz >= 10000"); return; }
    i2cHz = hz; AW_WIRE.setClock(i2cHz); replyOk("I2C"); return;
  }
  if (!strcmp(cmd, "POLL")) {
    NEED(1); long v = num(argv[1]); pollMs = v < 0 ? 0 : (v > 60000 ? 60000 : v);
    replyOk("POLL"); return;
  }
  if (!strcmp(cmd, "INTPIN")) {
    NEED(1); intPin = num(argv[1]);
    if (intPin >= 0) pinMode(intPin, INPUT_PULLUP);
    replyOk("INTPIN"); return;
  }
  if (!strcmp(cmd, "RSTPIN")) {
    NEED(1); rstPin = num(argv[1]);
    if (rstPin >= 0) { pinMode(rstPin, OUTPUT); digitalWrite(rstPin, HIGH); }
    replyOk("RSTPIN"); return;
  }
  if (!strcmp(cmd, "FX")) {
    NEED(1);
    if (argc >= 3) {
      long ms = num(argv[2]);
      fxPeriod = ms < 1 ? 1 : (ms > 60000 ? 60000 : ms);
    }
    int found = -1;
    for (uint8_t i = 0; i < 5; i++) if (!strcmp(argv[1], FX_NAMES[i])) found = i;
    if (found < 0) { replyErr("FX OFF|BREATHE|CHASE|BLINK|COUNT"); return; }
    if (found == FX_BREATHE && fxPeriod < 100) fxPeriod = 100;
    bool ok = true;
    if (found == FX_OFF) fxMode = FX_OFF; else ok = fxBegin((FxMode)found);
    if (ok) {
      Serial.print(F("$FX,")); Serial.print(FX_NAMES[fxMode]); Serial.print(',');
      Serial.print(fxPeriod); Serial.print(','); printHex4(fxMask); Serial.println();
    }
    return;
  }
  replyErr("unknown command; !HELP");
  #undef NEED
  #undef PIN_ARG
  #undef I2C_OK
}

// --------------------------------------------------------------- main
static char    rxBuf[96];
static uint8_t rxLen = 0;

void setup() {
  Serial.begin(BAUD);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) {}
  AW_WIRE.begin();
  AW_WIRE.setClock(i2cHz);
  if (intPin >= 0) pinMode(intPin, INPUT_PULLUP);
  if (rstPin >= 0) { pinMode(rstPin, OUTPUT); digitalWrite(rstPin, HIGH); }

  Serial.println(F("\n# AW9523_Test - !HELP for commands"));
  bool found = false;
  for (uint8_t a = 0x58; a <= 0x5B && !found; a++) {
    if (chipPresent(a)) { awAddr = a; found = true; }
  }
  if (found && awInit()) {
    Serial.print(F("AW9523 found at 0x")); printHex2(awAddr);
    Serial.println(F(", initialised (all inputs, ISEL 1/4)."));
    Serial.print(F("$ADDR,")); printHex2(awAddr); Serial.println(F(",23"));
    printState();
  } else {
    Serial.println(F("No AW9523 at 0x58-0x5B. Check wiring, then !SCAN / !ADDR,x / !INIT."));
  }
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxLen) { rxBuf[rxLen] = 0; handleCommand(rxBuf); rxLen = 0; }
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
  fxService();
  serviceInputs();
}
