/*
 * RUNNER-4 v2  —  full system test  (complete build)
 * Every subsystem now fitted: TB6612 + 2 motors, 8-ch IR array via the
 * 74HC4067, 3x VL53L0X, MPU6050, TCS34725, 2 servos, start button,
 * status LED.
 *
 * Requires the "VL53L0X" library by Pololu.
 * Serial Monitor at 115200, line ending "Newline".
 *
 * COMMANDS
 *   ?   help
 *   1   I2C bus + MPU6050        5   status LED
 *   2   ToF x3                   6   start button
 *   3   IR array (4067)          7   motors      <- MOVES
 *   4   colour sensor            8   servos      <- MOVES
 *   n   all non-moving tests, 1 to 6
 *   a   everything in sequence                   <- MOVES
 *   v   live colour stream (hold the ball up to it)
 *   p   reprint the last summary
 *
 * BEFORE 'a', '7' OR '8'
 *   Legs clear of the bench. Motor steps run about a second each at duty
 *   190, but a Klann walker leaves a table faster than you expect.
 *
 * MEASURED VALUES BAKED IN - do not replace with defaults
 *   DIR_A = DIR_B = -1        both motors run backwards with plain sense
 *   motor floor 150           nothing turns below it
 *   XSHUT must be DRIVEN high these ToF boards have no pull-up
 *   MG996R 725-1850 us        midpoint 1287, NOT 1500
 *   MG90S  775-2350 us        midpoint 1562
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <VL53L0X.h>
#include <esp_system.h>
#include <math.h>

// ---------------- pins ----------------
const int PIN_SDA = 21, PIN_SCL = 22;
const int PIN_STBY = 4,  PIN_PWMA = 13, PIN_AIN1 = 15, PIN_AIN2 = 2;
const int PIN_PWMB = 14, PIN_BIN1 = 5,  PIN_BIN2 = 18;
const int CH_A = 0, CH_B = 1;
const int PIN_S0 = 32, PIN_S1 = 33, PIN_S2 = 17, PIN_SIG = 36;
const int PIN_SERVO_996 = 25, CH_996 = 4;
const int PIN_SERVO_90  = 26, CH_90  = 5;
const int PIN_BTN = 39;
const int PIN_LED = 12;

// ---------------- measured hardware facts ----------------
const int  DIR_A = -1, DIR_B = -1;
const int  DUTY_TEST = 190;             // above the 150 floor with margin
const bool XSHUT_DRIVE_HIGH = true;

const int S996_MIN = 725,  S996_MAX = 1850, S996_MID = 1287;
const int S90_MIN  = 775,  S90_MAX  = 2350, S90_MID  = 1562;

enum { FRONT = 0, LEFT = 1, RIGHT = 2 };
const char   *TOF_NAME[3]  = { "front", "left ", "right" };
const int     TOF_XSHUT[3] = { 23, 19, 27 };
const uint8_t TOF_ADDR[3]  = { 0x30, 0x31, 0x32 };

const uint8_t IR_CH[8] = { 0, 1, 2, 3, 4, 5, 6, 7 };
const uint8_t TCS = 0x29;

// ---------------- results ----------------
enum TestResult { R_NOT_RUN, R_PASS, R_WARN, R_FAIL, R_MANUAL };
const char *RESULT_TXT[] = { "not run", "PASS", "warn", "FAIL", "check by eye" };
const char *TEST_NAME[8] = { "I2C + MPU6050", "ToF x3", "IR array", "colour sensor",
                             "status LED", "button", "motors", "servos" };
TestResult results[8] = { R_NOT_RUN, R_NOT_RUN, R_NOT_RUN, R_NOT_RUN,
                          R_NOT_RUN, R_NOT_RUN, R_NOT_RUN, R_NOT_RUN };

VL53L0X tof[3];
bool    tofUp[3] = { false, false, false };
RTC_DATA_ATTR bool motionWasRunning = false;

// ---------------- helpers ----------------
void drainInput() { delay(5); while (Serial.available()) Serial.read(); }

bool present(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

bool waitFor(uint8_t a, unsigned long ms) {
  unsigned long t0 = millis();
  do { if (present(a)) return true; delay(5); } while (millis() - t0 < ms);
  return false;
}

// A slave interrupted mid-byte holds SDA low forever and a reset does not
// clear it, because the slave is not reset. Clock it out, then STOP.
void i2cRecover() {
  Wire.end();
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, OUTPUT);
  for (int i = 0; i < 9; i++) {
    digitalWrite(PIN_SCL, HIGH); delayMicroseconds(5);
    digitalWrite(PIN_SCL, LOW);  delayMicroseconds(5);
  }
  digitalWrite(PIN_SCL, HIGH); delayMicroseconds(5);
  pinMode(PIN_SDA, OUTPUT);
  digitalWrite(PIN_SDA, LOW);  delayMicroseconds(5);
  digitalWrite(PIN_SDA, HIGH); delayMicroseconds(5);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(50);
}

bool regWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool regRead(uint8_t addr, uint8_t reg, uint8_t *buf, int n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if ((int)Wire.requestFrom((int)addr, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// With the TCS34725 fitted, a bare probe of 0x29 is ambiguous - the
// colour sensor lives there too, so "something answered" does not mean
// the ToF woke up. Check the VL53L0X model ID register instead: 0xC0
// returns 0xEE on a VL53L0X and 0x44 on a TCS34725.
bool waitForToF(uint8_t addr, unsigned long ms) {
  unsigned long t0 = millis();
  do {
    uint8_t id;
    if (regRead(addr, 0xC0, &id, 1) && id == 0xEE) return true;
    delay(5);
  } while (millis() - t0 < ms);
  return false;
}

void banner(const char *s) { Serial.printf("\n===== %s =====\n", s); }

// ================= 1. I2C + MPU6050 =================
TestResult testI2C() {
  banner("1. I2C bus + MPU6050");

  int found = 0;
  Serial.print(F("  devices:"));
  for (uint8_t a = 1; a < 127; a++) {
    if (!present(a)) continue;
    Serial.printf(" 0x%02X", a);
    found++;
  }
  if (!found) Serial.print(F(" none"));
  Serial.println();
  Serial.println(F("  0x68 alone is correct here: the ToFs are held in reset"));
  Serial.println(F("  until test 2, so 0x29/0x30/0x31/0x32 appear only after it."));

  if (!present(0x68)) {
    Serial.println(F("  FAIL: no MPU6050 at 0x68."));
    Serial.println(F("  Whole bus empty? Check SDA/SCL and that the 3.3 V rail"));
    Serial.println(F("  is live - main switch ON, slider open."));
    Serial.println(F("  Others answering? Check AD0 is tied to GND."));
    return R_FAIL;
  }

  if (!regWrite(0x68, 0x6B, 0x01)) { i2cRecover(); Serial.println(F("  FAIL: write refused, bus recovered")); return R_FAIL; }
  delay(50);
  if (!regWrite(0x68, 0x1C, 0x00)) { i2cRecover(); Serial.println(F("  FAIL: write refused, bus recovered")); return R_FAIL; }
  delay(20);

  uint8_t id;
  if (!regRead(0x68, 0x75, &id, 1)) { i2cRecover(); Serial.println(F("  FAIL: read timed out")); return R_FAIL; }
  // Clones report all sorts of values here. What matters is whether the
  // accelerometer reads sensibly, which is checked below.
  bool knownId = (id == 0x68 || id == 0x98 || id == 0x70 || id == 0x72 || id == 0x75);
  Serial.printf("  WHO_AM_I 0x%02X %s\n", id,
                id == 0x68 ? "ok" : knownId ? "clone variant - harmless" : "unexpected");

  uint8_t buf[6];
  if (!regRead(0x68, 0x3B, buf, 6)) { i2cRecover(); Serial.println(F("  FAIL: accel read timed out")); return R_FAIL; }
  int16_t a[3];
  for (int i = 0; i < 3; i++) a[i] = (int16_t)((buf[2 * i] << 8) | buf[2 * i + 1]);
  float g[3] = { a[0] / 16384.0f, a[1] / 16384.0f, a[2] / 16384.0f };
  float mag  = sqrtf(g[0]*g[0] + g[1]*g[1] + g[2]*g[2]);
  Serial.printf("  accel % .2f % .2f % .2f  |a| = %.2f g\n", g[0], g[1], g[2], mag);

  if (mag < 0.85f || mag > 1.15f) {
    Serial.println(F("  warn: |a| should be ~1.00 g sitting still"));
    return R_WARN;
  }
  Serial.println(F("  pass"));
  return R_PASS;
}

// ================= 2. ToF =================
void xshutSet(int i, bool high) {
  pinMode(TOF_XSHUT[i], OUTPUT);
  if (high) {
    if (XSHUT_DRIVE_HIGH) digitalWrite(TOF_XSHUT[i], HIGH);
    else                  pinMode(TOF_XSHUT[i], INPUT);
  } else digitalWrite(TOF_XSHUT[i], LOW);
}

TestResult testToF() {
  banner("2. ToF x3");
  for (int i = 0; i < 3; i++) { xshutSet(i, false); tofUp[i] = false; }
  delay(30);

  if (present(0x29))
    Serial.println(F("  0x29 occupied with all ToFs down - that is the colour sensor"));

  for (int i = 0; i < 3; i++) {
    Serial.printf("  %s: ", TOF_NAME[i]);
    // NEVER READ AT 0x29. The colour sensor lives there too, and when two
    // devices answer one address every read is the wired-AND of both -
    // pure garbage. Writes are safe (the TCS ignores them), so: wake the
    // ToF, wait blind for it to boot, WRITE its new address, and only
    // then start reading, at an address it owns alone.
    xshutSet(i, true);
    delay(120);                        // boot time; no bus traffic needed
    tof[i].setBus(&Wire);
    tof[i].setAddress(0x29);           // resync the object's idea of where it is
    tof[i].setAddress(TOF_ADDR[i]);    // blind write to 0x29 -> sensor moves
    if (!waitForToF(TOF_ADDR[i], 300)) {
      Serial.println(F("did not appear at its new address  FAIL"));
      continue;
    }
    tof[i].setTimeout(500);
    if (!tof[i].init())      { Serial.println(F("init failed  FAIL")); continue; }
    tof[i].setMeasurementTimingBudget(50000);
    tof[i].startContinuous();
    tofUp[i] = true;
    Serial.printf("0x%02X ok\n", TOF_ADDR[i]);
  }

  int up = tofUp[0] + tofUp[1] + tofUp[2];
  Serial.printf("  %d of 3 addressed\n", up);
  if (!up) return R_FAIL;

  Serial.print(F("  ranging:"));
  int valid = 0;
  for (int i = 0; i < 3; i++) {
    if (!tofUp[i]) { Serial.printf("  %s --", TOF_NAME[i]); continue; }
    uint16_t d = tof[i].readRangeContinuousMillimeters();
    if (tof[i].timeoutOccurred()) Serial.printf("  %s timeout", TOF_NAME[i]);
    else if (d >= 8000)           Serial.printf("  %s far", TOF_NAME[i]);
    else { Serial.printf("  %s %u mm", TOF_NAME[i], d); valid++; }
  }
  Serial.println();
  if (up == 3 && valid >= 1) { Serial.println(F("  pass")); return R_PASS; }
  return up == 3 ? R_WARN : R_FAIL;
}

// ================= 3. IR array =================
void readIR(int *out) {
  for (int i = 0; i < 8; i++) {
    uint8_t ch = IR_CH[i];
    digitalWrite(PIN_S0,  ch       & 1);
    digitalWrite(PIN_S1, (ch >> 1) & 1);
    digitalWrite(PIN_S2, (ch >> 2) & 1);
    delayMicroseconds(10);
    analogRead(PIN_SIG);
    long s = 0;
    for (int k = 0; k < 4; k++) s += analogRead(PIN_SIG);
    out[i] = s / 4;
  }
}

TestResult testIR() {
  banner("3. IR array through the 4067");
  int base[8];
  readIR(base);
  Serial.print(F("  baseline:"));
  for (int i = 0; i < 8; i++) Serial.printf(" %4d", base[i]);
  Serial.println();

  int lo = 4095, hi = 0;
  for (int i = 0; i < 8; i++) { lo = min(lo, base[i]); hi = max(hi, base[i]); }

  if (hi - lo < 25) {
    Serial.println(F("  FAIL: all eight channels read almost the same."));
    Serial.println(F("  The mux is not switching - check S0/S1/S2 on GPIO 32,"));
    Serial.println(F("  33, 17 and that EN and S3 are both tied to GND."));
    return R_FAIL;
  }
  int railed = 0;
  for (int i = 0; i < 8; i++) if (base[i] >= 4000) railed++;
  if (railed >= 3) {
    Serial.printf("  FAIL: %d of 8 channels are railed at the ADC ceiling.\n", railed);
    Serial.println(F("  A railed channel has NO usable range - it cannot report"));
    Serial.println(F("  line or floor, so line following cannot work until this"));
    Serial.println(F("  is fixed. Raise the array until every channel reads"));
    Serial.println(F("  roughly 1500-3500 over the actual arena surface."));
    Serial.println(F("  A big spread across channels means the array is tilted."));
    return R_FAIL;
  }
  if (railed)
    Serial.printf("  warn: %d channel(s) at the ceiling - raise the array 1-2 mm\n", railed);

  Serial.println(F("\n  Cover part of the array with your hand - 6 s"));
  int moved = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 6000 && moved < 1) {
    int now[8];
    readIR(now);
    for (int i = 0; i < 8; i++) if (abs(now[i] - base[i]) > 250) moved++;
    delay(100);
  }
  if (!moved) {
    Serial.println(F("  warn: nothing changed. If you did cover it, check the"));
    Serial.println(F("  array height and emitter power."));
    return R_WARN;
  }
  Serial.printf("  %d channel(s) responded - pass\n", moved);
  return railed ? R_WARN : R_PASS;
}

// ================= 4. colour sensor =================
bool tcsWrite(uint8_t reg, uint8_t val) { return regWrite(TCS, 0x80 | reg, val); }

bool tcsRGBC(uint16_t *c, uint16_t *r, uint16_t *g, uint16_t *b) {
  uint8_t d[8];
  if (!regRead(TCS, 0xA0 | 0x14, d, 8)) return false;   // 0x20 = auto-increment
  *c = d[0] | (d[1] << 8);
  *r = d[2] | (d[3] << 8);
  *g = d[4] | (d[5] << 8);
  *b = d[6] | (d[7] << 8);
  return true;
}

bool tcsInit() {
  uint8_t id;
  if (!regRead(TCS, 0x80 | 0x12, &id, 1)) return false;
  if (id != 0x44 && id != 0x4D) {
    Serial.printf("  ID 0x%02X - not a TCS34725. A ToF that failed to move?\n", id);
    return false;
  }
  Serial.printf("  ID 0x%02X ok\n", id);
  tcsWrite(0x01, 0xD5);        // ATIME ~103 ms
  tcsWrite(0x0F, 0x01);        // gain 4x
  tcsWrite(0x00, 0x01);        // PON
  delay(5);
  tcsWrite(0x00, 0x03);        // PON | AEN
  delay(150);
  return true;
}

const char *dominant(uint16_t r, uint16_t g, uint16_t b) {
  if (r >= g && r >= b) return "RED";
  if (g >= r && g >= b) return "GREEN";
  return "BLUE";
}

TestResult testColour() {
  banner("4. colour sensor (TCS34725)");

  if (!present(TCS)) {
    Serial.println(F("  FAIL: nothing at 0x29."));
    Serial.println(F("  If the ToFs have been re-addressed, 0x29 should be free"));
    Serial.println(F("  for the colour sensor. Run test 2 first, then this."));
    return R_FAIL;
  }
  if (!tcsInit()) { Serial.println(F("  FAIL: would not initialise")); return R_FAIL; }

  uint16_t c, r, g, b;
  if (!tcsRGBC(&c, &r, &g, &b)) { Serial.println(F("  FAIL: read timed out")); return R_FAIL; }
  Serial.printf("  C %5u  R %5u  G %5u  B %5u   -> %s\n", c, r, g, b, dominant(r, g, b));

  if (c == 0) {
    Serial.println(F("  FAIL: clear channel reads zero. The white LED is the"));
    Serial.println(F("  light source - check the LED pin is left floating, not"));
    Serial.println(F("  tied to GND."));
    return R_FAIL;
  }
  if (c > 60000) {
    Serial.println(F("  warn: saturated. Reduce the gain or shroud it better."));
    return R_WARN;
  }

  Serial.println(F("\n  Hold a coloured object against it - 8 s"));
  uint16_t c0 = c;
  unsigned long t0 = millis();
  bool changed = false;
  while (millis() - t0 < 8000 && !changed) {
    delay(150);
    if (!tcsRGBC(&c, &r, &g, &b)) break;
    Serial.printf("    C %5u  R %5u  G %5u  B %5u   %s\n", c, r, g, b, dominant(r, g, b));
    if (abs((int)c - (int)c0) > (int)(c0 / 4)) changed = true;
  }
  if (!changed) {
    Serial.println(F("  warn: readings barely moved. Shroud it from ambient light."));
    return R_WARN;
  }
  Serial.println(F("  pass - responds to what is in front of it"));
  return R_PASS;
}

void colourStream() {
  drainInput();
  if (!present(TCS) || !tcsInit()) { Serial.println(F("colour sensor not responding")); return; }
  Serial.println(F("\nlive colour - any key stops"));
  while (!Serial.available()) {
    uint16_t c, r, g, b;
    if (tcsRGBC(&c, &r, &g, &b)) {
      long sum = (long)r + g + b;
      if (sum < 1) sum = 1;
      Serial.printf("  C %5u   R %3ld%%  G %3ld%%  B %3ld%%   -> %s\n",
                    c, r * 100 / sum, g * 100 / sum, b * 100 / sum, dominant(r, g, b));
    } else Serial.println(F("  read failed"));
    delay(250);
  }
  drainInput();
  Serial.println(F("stopped\n"));
}

// ================= 5. status LED =================
TestResult testLED() {
  banner("5. status LED");
  Serial.println(F("  The board booted, so GPIO 12 is not pulled high at reset"));
  Serial.println(F("  - the LED polarity is correct. Blinking 5 times now."));
  for (int i = 0; i < 5; i++) {
    digitalWrite(PIN_LED, HIGH); delay(200);
    digitalWrite(PIN_LED, LOW);  delay(200);
  }
  Serial.println(F("  Did it blink? Blue through 100 R is dim but clearly visible."));
  return R_MANUAL;
}

// ================= 6. button =================
TestResult testButton() {
  banner("6. start button");
  if (digitalRead(PIN_BTN) == LOW) {
    Serial.println(F("  FAIL: reads LOW untouched. Either the two switch legs"));
    Serial.println(F("  used are the pair joined inside the tactile switch, or"));
    Serial.println(F("  it is shorted to ground."));
    return R_FAIL;
  }
  Serial.println(F("  idle HIGH - pull-up working"));

  int trans = 0, last = HIGH;
  unsigned long t0 = millis();
  while (millis() - t0 < 1000) {
    int s = digitalRead(PIN_BTN);
    if (s != last) { trans++; last = s; }
  }
  if (trans) { Serial.printf("  warn: %d transitions while idle\n", trans); return R_WARN; }

  Serial.println(F("  Press the button within 8 s"));
  t0 = millis();
  bool got = false;
  while (millis() - t0 < 8000) {
    if (digitalRead(PIN_BTN) == LOW) { delay(30); if (digitalRead(PIN_BTN) == LOW) { got = true; break; } }
    delay(5);
  }
  if (!got) { Serial.println(F("  warn: no press seen")); return R_WARN; }
  Serial.println(F("  press detected - pass"));
  while (digitalRead(PIN_BTN) == LOW) delay(10);
  return R_PASS;
}

// ================= 7. motors =================
void setMotor(int pwmPin, int ch, int in1, int in2, int speed) {
  if (speed > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  }
  else if (speed < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else                { digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  }
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pwmPin, abs(speed));
#else
  (void)pwmPin; ledcWrite(ch, abs(speed));
#endif
}

void motorsOff() {
  setMotor(PIN_PWMA, CH_A, PIN_AIN1, PIN_AIN2, 0);
  setMotor(PIN_PWMB, CH_B, PIN_BIN1, PIN_BIN2, 0);
  digitalWrite(PIN_STBY, LOW);
}

TestResult testMotors() {
  banner("7. motors  -  THE ROBOT WILL MOVE");
  drainInput();
  Serial.println(F("  Legs clear of the bench? Any key aborts."));
  delay(1500);
  drainInput();

  motionWasRunning = true;
  digitalWrite(PIN_STBY, HIGH);

  struct { const char *what; int a; int b; } steps[] = {
    { "right motor forward", DIR_A *  DUTY_TEST, 0 },
    { "right motor reverse", DIR_A * -DUTY_TEST, 0 },
    { "left motor forward",  0, DIR_B *  DUTY_TEST },
    { "left motor reverse",  0, DIR_B * -DUTY_TEST },
    { "both forward",        DIR_A *  DUTY_TEST, DIR_B *  DUTY_TEST },
  };

  for (auto &s : steps) {
    if (Serial.available()) break;
    Serial.printf("  %s\n", s.what);
    setMotor(PIN_PWMA, CH_A, PIN_AIN1, PIN_AIN2, s.a);
    setMotor(PIN_PWMB, CH_B, PIN_BIN1, PIN_BIN2, s.b);
    delay(1000);
    setMotor(PIN_PWMA, CH_A, PIN_AIN1, PIN_AIN2, 0);
    setMotor(PIN_PWMB, CH_B, PIN_BIN1, PIN_BIN2, 0);
    delay(500);
  }

  motorsOff();
  motionWasRunning = false;
  drainInput();
  Serial.println(F("  Did each step move the side it named, the way it said?"));
  Serial.println(F("  There are no encoders, so that is the result."));
  return R_MANUAL;
}

// ================= 8. servos =================
static inline uint32_t usToDuty(int us) { return (uint32_t)(us * 3.2768f + 0.5f); }

void servoWrite(int pin, int ch, int us) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; ledcWrite(pin, usToDuty(us));
#else
  (void)pin; ledcWrite(ch, usToDuty(us));
#endif
}

TestResult testServos() {
  banner("8. servos  -  THEY WILL MOVE");
  drainInput();
  Serial.println(F("  Small moves about each servo's own midpoint, then both"));
  Serial.println(F("  together - that last one is the current spike that matters."));
  delay(1200);

  motionWasRunning = true;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_SERVO_996, 50, 16);
  ledcAttach(PIN_SERVO_90,  50, 16);
#else
  ledcSetup(CH_996, 50, 16); ledcAttachPin(PIN_SERVO_996, CH_996);
  ledcSetup(CH_90,  50, 16); ledcAttachPin(PIN_SERVO_90,  CH_90);
#endif

  const int d996 = (S996_MAX - S996_MIN) / 8;    // ~140 us either side
  const int d90  = (S90_MAX  - S90_MIN)  / 8;    // ~197 us either side

  servoWrite(PIN_SERVO_996, CH_996, S996_MID);
  servoWrite(PIN_SERVO_90,  CH_90,  S90_MID);
  delay(600);

  Serial.printf("  MG996R around %d us\n", S996_MID);
  for (int us : { S996_MID - d996, S996_MID + d996, S996_MID })
    { servoWrite(PIN_SERVO_996, CH_996, us); delay(500); }

  Serial.printf("  MG90S around %d us\n", S90_MID);
  for (int us : { S90_MID - d90, S90_MID + d90, S90_MID })
    { servoWrite(PIN_SERVO_90, CH_90, us); delay(500); }

  Serial.println(F("  both together"));
  for (int k = 0; k < 3; k++) {
    int s1[3] = { S996_MID - d996, S996_MID + d996, S996_MID };
    int s2[3] = { S90_MID  - d90,  S90_MID  + d90,  S90_MID  };
    servoWrite(PIN_SERVO_996, CH_996, s1[k]);
    servoWrite(PIN_SERVO_90,  CH_90,  s2[k]);
    delay(600);
  }

  motionWasRunning = false;
  Serial.println(F("  Done, no reset. Both moved?"));
  return R_MANUAL;
}

// ================= summary =================
void summary() {
  Serial.println(F("\n================ SUMMARY ================"));
  for (int i = 0; i < 8; i++)
    Serial.printf("  %-16s %s\n", TEST_NAME[i], RESULT_TXT[results[i]]);
  Serial.println(F("=========================================\n"));
}

void runAll(bool motion) {
  results[0] = testI2C();
  results[1] = testToF();
  results[2] = testIR();
  results[3] = testColour();
  results[4] = testLED();
  results[5] = testButton();
  if (motion) {
    results[6] = testMotors();
    results[7] = testServos();
  }
  summary();
}

void help() {
  Serial.println(F(
    "\n  1 I2C+IMU   2 ToF x3    3 IR array   4 colour\n"
    "  5 LED       6 button    7 motors*    8 servos*   (* these move)\n"
    "  n  all non-moving (1-6)     a  everything\n"
    "  v  live colour stream       p  reprint summary\n"));
}

// ================= setup =================
void setup() {
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, LOW);
  for (int p : { PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2, PIN_S0, PIN_S1, PIN_S2, PIN_LED }) {
    pinMode(p, OUTPUT); digitalWrite(p, LOW);
  }
  for (int i = 0; i < 3; i++) xshutSet(i, false);
  pinMode(PIN_BTN, INPUT);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_PWMA, 20000, 8);
  ledcAttach(PIN_PWMB, 20000, 8);
#else
  ledcSetup(CH_A, 20000, 8); ledcAttachPin(PIN_PWMA, CH_A);
  ledcSetup(CH_B, 20000, 8); ledcAttachPin(PIN_PWMB, CH_B);
#endif
  motorsOff();

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SIG, ADC_11db);

  WiFi.mode(WIFI_OFF);
  btStop();

  Serial.begin(115200);
  delay(300);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(50);
  i2cRecover();

  Serial.println(F("\nRUNNER-4 v2  -  full system test (complete build)"));
  esp_reset_reason_t rr = esp_reset_reason();
  if (motionWasRunning) {
    motionWasRunning = false;
    Serial.println(F("\n*** THE BOARD RESET DURING A MOTION TEST ***"));
    if (rr == ESP_RST_BROWNOUT)
      Serial.println(F("    Brownout - the supply collapsed. Check the 470 uF is"));
    else
      Serial.println(F("    Not a clean brownout - suspect the ground path."));
  }
  Serial.println(F("Motors disabled. Nothing moves until you ask."));
  help();
}

// ================= loop =================
void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case '1': results[0] = testI2C();    break;
      case '2': results[1] = testToF();    break;
      case '3': results[2] = testIR();     break;
      case '4': results[3] = testColour(); break;
      case '5': results[4] = testLED();    break;
      case '6': results[5] = testButton(); break;
      case '7': results[6] = testMotors(); break;
      case '8': results[7] = testServos(); break;
      case 'n': runAll(false);             break;
      case 'a': runAll(true);              break;
      case 'v': colourStream();            break;
      case 'p': summary();                 break;
      case '?': help();                    break;
    }
  }
}
