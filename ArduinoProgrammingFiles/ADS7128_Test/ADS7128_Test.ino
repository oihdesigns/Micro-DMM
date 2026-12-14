/*
 * ADS7128_Test.ino
 *
 * ADS7128 bit-display demo.
 *   - AIN7 is the analog input (12-bit, manual-mode conversions).
 *   - AIN0..AIN6 are push-pull digital outputs that show the 7 most
 *     significant bits of the AIN7 reading (ADC bits 11..5).
 *
 *       ADC bit : 11  10   9   8   7   6   5
 *       Pin     : CH6 CH5 CH4 CH3 CH2 CH1 CH0
 *
 *   So CH6 is the MSB (on above ~AVDD/2) and CH0 changes every
 *   AVDD/128 (~25.8 mV at 3.3 V).
 *
 * Wiring:
 *   ADS7128 SDA/SCL -> board I2C (with pull-ups)
 *   AVDD = 3.3 V (also the ADC full scale), DVDD = logic supply
 *   AIN7 <- voltage to measure, 0..AVDD
 *   AIN0..AIN6 -> LED + resistor (e.g. 1 k) to GND
 *   ADDR pin: the sketch scans 0x10..0x17 and uses whatever answers.
 *
 * Serial (115200) prints the raw code, voltage and the 7-bit pattern.
 */

#include <Wire.h>

// ---------------------------------------------------------------- settings
static const float    AVDD_VOLTS   = 3.3f;   // ADC reference = AVDD
static const uint32_t I2C_HZ       = 400000; // fast mode
static const uint16_t UPDATE_MS    = 20;     // output refresh period
static const uint16_t PRINT_MS     = 250;    // serial print period
static const uint8_t  ANALOG_CH    = 7;      // input channel
static const uint8_t  OUTPUT_MASK  = 0x7F;   // CH0..CH6 are outputs

// ---------------------------------------------------------- ADS7128 opcodes
static const uint8_t OP_READ_REG  = 0x10;
static const uint8_t OP_WRITE_REG = 0x08;
static const uint8_t OP_SET_BITS  = 0x18;
static const uint8_t OP_CLR_BITS  = 0x20;

// -------------------------------------------------------- ADS7128 registers
static const uint8_t REG_SYSTEM_STATUS = 0x00;
static const uint8_t REG_GENERAL_CFG   = 0x01;  // b0 RST, b1 CAL
static const uint8_t REG_DATA_CFG      = 0x02;
static const uint8_t REG_OSR_CFG       = 0x03;
static const uint8_t REG_OPMODE_CFG    = 0x04;
static const uint8_t REG_PIN_CFG       = 0x05;  // 1 = GPIO, 0 = analog
static const uint8_t REG_GPIO_CFG      = 0x07;  // 1 = output, 0 = input
static const uint8_t REG_GPO_DRIVE_CFG = 0x09;  // 1 = push-pull, 0 = open-drain
static const uint8_t REG_GPO_VALUE     = 0x0B;
static const uint8_t REG_SEQUENCE_CFG  = 0x10;  // b1:0 SEQ_MODE (0 = manual)
static const uint8_t REG_CHANNEL_SEL   = 0x11;  // b3:0 MANUAL_CHID

static const uint8_t GENERAL_CFG_RST = 0x01;
static const uint8_t GENERAL_CFG_CAL = 0x02;

static uint8_t adsAddr = 0;

// ------------------------------------------------------------ I2C helpers
static bool adsWrite(uint8_t reg, uint8_t val, uint8_t op = OP_WRITE_REG) {
  Wire.beginTransmission(adsAddr);
  Wire.write(op);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool adsRead(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(adsAddr);
  Wire.write(OP_READ_REG);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(adsAddr, (uint8_t)1) != 1) return false;
  val = Wire.read();
  return true;
}

// In manual mode, a plain 2-byte read frame triggers a conversion on the
// selected channel and returns it left-justified: D11..D4, then D3..D0 0000.
static bool adsReadConversion(uint16_t &code) {
  if (Wire.requestFrom(adsAddr, (uint8_t)2) != 2) return false;
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  code = ((uint16_t)hi << 4) | (lo >> 4);
  return true;
}

static uint8_t findAds7128() {
  for (uint8_t a = 0x10; a <= 0x17; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) return a;
  }
  return 0;
}

static bool adsInit() {
  // Software reset, then wait for RST to self-clear.
  adsWrite(REG_GENERAL_CFG, GENERAL_CFG_RST);
  delay(5);

  // Clear the brown-out flag (BOR, bit 0, write-1-to-clear).
  adsWrite(REG_SYSTEM_STATUS, 0x01);

  // Offset calibration; CAL self-clears when done.
  adsWrite(REG_GENERAL_CFG, GENERAL_CFG_CAL, OP_SET_BITS);
  uint32_t t0 = millis();
  uint8_t g = GENERAL_CFG_CAL;
  while ((g & GENERAL_CFG_CAL) && millis() - t0 < 100) {
    if (!adsRead(REG_GENERAL_CFG, g)) return false;
  }

  bool ok = true;
  ok &= adsWrite(REG_DATA_CFG, 0x00);        // no status append, normal data
  ok &= adsWrite(REG_OSR_CFG, 0x00);         // no averaging -> 12-bit result
  ok &= adsWrite(REG_OPMODE_CFG, 0x00);      // manual conversion mode

  // Set the outputs low before turning the pins into outputs so they
  // don't flash on with a stale value.
  ok &= adsWrite(REG_GPO_VALUE, 0x00);
  ok &= adsWrite(REG_PIN_CFG, OUTPUT_MASK);       // CH0..6 GPIO, CH7 analog
  ok &= adsWrite(REG_GPIO_CFG, OUTPUT_MASK);      // GPIOs are outputs
  ok &= adsWrite(REG_GPO_DRIVE_CFG, OUTPUT_MASK); // push-pull (drive LEDs)

  ok &= adsWrite(REG_SEQUENCE_CFG, 0x00);         // manual sequencing
  ok &= adsWrite(REG_CHANNEL_SEL, ANALOG_CH);     // convert AIN7

  // Read the config back as a sanity check.
  uint8_t pin = 0, gpio = 0, ch = 0;
  ok &= adsRead(REG_PIN_CFG, pin) && pin == OUTPUT_MASK;
  ok &= adsRead(REG_GPIO_CFG, gpio) && gpio == OUTPUT_MASK;
  ok &= adsRead(REG_CHANNEL_SEL, ch) && (ch & 0x0F) == ANALOG_CH;
  return ok;
}

// ------------------------------------------------------------------ main
void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) {}

  Wire.begin();
  Wire.setClock(I2C_HZ);

  adsAddr = findAds7128();
  if (!adsAddr) {
    Serial.println(F("ADS7128 not found at 0x10-0x17. Check wiring/pull-ups."));
    while (true) delay(1000);
  }
  Serial.print(F("ADS7128 found at 0x"));
  Serial.println(adsAddr, HEX);

  if (!adsInit()) {
    Serial.println(F("ADS7128 init/readback FAILED."));
    while (true) delay(1000);
  }
  Serial.println(F("Init OK. CH6 = MSB ... CH0 = bit 5 of the AIN7 code."));

  // Throw away the first conversion after selecting the channel.
  uint16_t dummy;
  adsReadConversion(dummy);
}

void loop() {
  static uint32_t lastUpdate = 0, lastPrint = 0;
  static uint8_t  lastBits = 0xFF;

  uint32_t now = millis();
  if (now - lastUpdate < UPDATE_MS) return;
  lastUpdate = now;

  uint16_t code;
  if (!adsReadConversion(code)) {
    Serial.println(F("Conversion read failed"));
    return;
  }

  uint8_t bits = (code >> 5) & 0x7F;   // top 7 of 12 bits

  if (bits != lastBits) {              // only touch the bus when it changes
    adsWrite(REG_GPO_VALUE, bits);
    lastBits = bits;
  }

  if (now - lastPrint >= PRINT_MS) {
    lastPrint = now;
    float volts = code * AVDD_VOLTS / 4096.0f;
    Serial.print(F("code="));
    Serial.print(code);
    Serial.print(F("  V="));
    Serial.print(volts, 3);
    Serial.print(F("  bits(CH6..CH0)="));
    for (int8_t i = 6; i >= 0; i--) Serial.print((bits >> i) & 1);
    Serial.println();
  }
}
