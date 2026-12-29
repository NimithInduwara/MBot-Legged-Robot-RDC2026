/*
 * RUNNER-4 v2  —  all three VL53L0X together
 * front XSHUT = GPIO 23, left = GPIO 19, right = GPIO 27
 * Requires the "VL53L0X" library by Pololu.
 *
 * This is the test the three-sensor design actually rests on. One sensor
 * working proves very little; what matters is that all three can be woken
 * one at a time and moved off 0x29 without tripping over each other.
 *
 * COMMANDS
 *   ?   help
 *   b   run the boot sequence (re-address all three) - done once at startup
 *   s   I2C scan, with an identity check on anything left at 0x29
 *   m   stream all three, with the measured loop rate
 *   w   wall-follow preview: left, right, centring error, front
 *   r   reliability run, 60 s, per-sensor error counts
 *
 * FIRST THING TO DO after a successful boot: run 'm' and cover each sensor
 * in turn. Confirm the reading that drops is the one you expect. A swapped
 * left and right is invisible until the robot hugs the wrong wall.
 *
 * ABOUT THE COLOUR SENSOR
 * The TCS34725 also lives at 0x29 and cannot be moved. The boot sequence
 * below works anyway, because each ToF is taken off 0x29 before the next
 * one wakes. If 0x29 is still occupied at the end, 's' reads the device's
 * ID register to tell you whether it is the colour sensor (expected) or a
 * ToF that failed to move (a problem).
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <VL53L0X.h>

// ---------------- pins ----------------
const int PIN_SDA = 21;
const int PIN_SCL = 22;
const int PIN_LED = 12;

enum { FRONT = 0, LEFT = 1, RIGHT = 2 };
const char *NAME[3]      = { "front", "left ", "right" };
const int   XSHUT[3]     = { 23, 19, 27 };
const uint8_t ADDR[3]    = { 0x30, 0x31, 0x32 };

// These boards have no pull-up on XSHUT - it must be driven.
const bool XSHUT_DRIVE_HIGH = true;

// ---------------- calibration ----------------
// Paste the constants from tof_calibrate.ino, per sensor.
// Leave at 1.0 / 0.0 until you have them.
const float CAL_SCALE[3]  = { 1.0f, 1.0f, 1.0f };
const float CAL_OFFSET[3] = { 0.0f, 0.0f, 0.0f };

const uint32_t TIMING_BUDGET = 50000;   // us

VL53L0X tof[3];
bool    alive[3] = { false, false, false };
long    errCount[3] = { 0, 0, 0 };

// ---------------- bus helpers ----------------
bool present(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

bool waitFor(uint8_t a, unsigned long ms) {
  unsigned long t0 = millis();
  do {
    if (present(a)) return true;
    delay(5);
  } while (millis() - t0 < ms);
  return false;
}

void xshutSet(int i, bool high) {
  pinMode(XSHUT[i], OUTPUT);
  if (high) {
    if (XSHUT_DRIVE_HIGH) digitalWrite(XSHUT[i], HIGH);
    else                  pinMode(XSHUT[i], INPUT);
  } else {
    digitalWrite(XSHUT[i], LOW);
  }
}

float corrected(int i, uint16_t raw) {
  return CAL_SCALE[i] * raw + CAL_OFFSET[i];
}

// ---------------- boot sequence ----------------
bool bringUp(int i) {
  Serial.printf("  %s: ", NAME[i]);

  xshutSet(i, true);
  delay(20);
  if (!waitFor(0x29, 500)) {
    Serial.println(F("did not appear at 0x29  FAIL"));
    return false;
  }

  tof[i].setBus(&Wire);
  tof[i].setAddress(0x29);
  tof[i].setTimeout(500);
  if (!tof[i].init()) {
    Serial.println(F("init() failed  FAIL"));
    return false;
  }

  tof[i].setAddress(ADDR[i]);
  if (!waitFor(ADDR[i], 200)) {
    Serial.printf("re-address to 0x%02X failed  FAIL\n", ADDR[i]);
    return false;
  }

  tof[i].setMeasurementTimingBudget(TIMING_BUDGET);
  tof[i].startContinuous();
  Serial.printf("ok at 0x%02X\n", ADDR[i]);
  return true;
}

void bootSequence() {
  Serial.println(F("\n--- boot sequence ---"));

  // Everything down first. This is the step that makes the rest possible.
  for (int i = 0; i < 3; i++) { xshutSet(i, false); alive[i] = false; }
  delay(30);

  if (present(0x29))
    Serial.println(F("  note: 0x29 occupied with all ToFs held down"
                     " - that will be the colour sensor"));

  for (int i = 0; i < 3; i++) alive[i] = bringUp(i);

  int n = alive[0] + alive[1] + alive[2];
  Serial.printf("--- %d of 3 up ---\n", n);
  if (n == 3) Serial.println(F("Now run 'm' and cover each sensor to confirm"
                               " which is which.\n"));
  else        Serial.println(F("Re-seat the failed one and try 'b' again.\n"));
}

// ---------------- scan ----------------
void scan() {
  Serial.println(F("\nI2C scan:"));
  for (uint8_t a = 1; a < 127; a++) {
    if (!present(a)) continue;
    Serial.printf("  0x%02X", a);
    if (a == 0x30) Serial.print(F("  front ToF"));
    if (a == 0x31) Serial.print(F("  left ToF"));
    if (a == 0x32) Serial.print(F("  right ToF"));
    if (a == 0x68) Serial.print(F("  MPU6050"));
    if (a == 0x29) {
      // TCS34725 ID register is 0x12, read with the command bit set.
      Wire.beginTransmission(0x29);
      Wire.write(0x80 | 0x12);
      Wire.endTransmission(false);
      Wire.requestFrom(0x29, 1);
      uint8_t id = Wire.available() ? Wire.read() : 0;
      if (id == 0x44 || id == 0x4D)
        Serial.printf("  TCS34725 (id 0x%02X) - expected", id);
      else
        Serial.printf("  UNKNOWN (id 0x%02X) - a ToF that failed to move?", id);
    }
    Serial.println();
  }
  Serial.println();
}

// ---------------- views ----------------
void readAll(float *mm, bool *ok) {
  for (int i = 0; i < 3; i++) {
    if (!alive[i]) { ok[i] = false; mm[i] = 0; continue; }
    uint16_t d = tof[i].readRangeContinuousMillimeters();
    if (tof[i].timeoutOccurred()) { ok[i] = false; errCount[i]++; mm[i] = 0; }
    else if (d >= 8000)           { ok[i] = false; mm[i] = 9999; }
    else                          { ok[i] = true;  mm[i] = corrected(i, d); }
  }
}

void streamAll() {
  Serial.println(F("\nstreaming - send any character to stop"));
  unsigned long t0 = millis();
  long loops = 0;
  while (!Serial.available()) {
    float mm[3]; bool ok[3];
    readAll(mm, ok);
    loops++;
    Serial.print(F("  "));
    for (int i = 0; i < 3; i++) {
      Serial.printf("%s ", NAME[i]);
      if (!alive[i])   Serial.print(F("  --   "));
      else if (!ok[i]) Serial.print(F(" ....  "));
      else             Serial.printf("%6.1f ", mm[i]);
    }
    Serial.printf("  %.1f Hz\n", loops * 1000.0f / (millis() - t0));
    delay(50);
  }
  while (Serial.available()) Serial.read();
  Serial.println(F("stopped\n"));
}

void wallView() {
  Serial.println(F("\nwall-follow preview - send any character to stop"));
  Serial.println(F("err is left minus right: positive means too close to the right wall"));
  while (!Serial.available()) {
    float mm[3]; bool ok[3];
    readAll(mm, ok);
    Serial.print(F("  "));
    if (ok[LEFT] && ok[RIGHT]) {
      float err = mm[LEFT] - mm[RIGHT];
      Serial.printf("L %6.1f  R %6.1f  err %+7.1f", mm[LEFT], mm[RIGHT], err);
      if (mm[LEFT] > 250 || mm[RIGHT] > 250) Serial.print(F("  <- gap?"));
    } else {
      Serial.print(F("L/R incomplete                       "));
    }
    if (ok[FRONT]) Serial.printf("   F %6.1f", mm[FRONT]);
    else           Serial.print(F("   F   --  "));
    Serial.println();
    delay(120);
  }
  while (Serial.available()) Serial.read();
  Serial.println(F("stopped\n"));
}

void reliability() {
  Serial.println(F("\n--- reliability, 60 s ---"));
  Serial.println(F("Leave it pointed at something steady. Wiggle the sensor"));
  Serial.println(F("cables while it runs - that is what finds bad joints.\n"));

  for (int i = 0; i < 3; i++) errCount[i] = 0;
  long  samples = 0, oor[3] = { 0, 0, 0 };
  float lo[3] = { 9999, 9999, 9999 }, hi[3] = { 0, 0, 0 };

  unsigned long t0 = millis();
  while (millis() - t0 < 60000) {
    float mm[3]; bool ok[3];
    readAll(mm, ok);
    samples++;
    for (int i = 0; i < 3; i++) {
      if (!alive[i]) continue;
      if (!ok[i]) { if (mm[i] > 9000) oor[i]++; continue; }
      if (mm[i] < lo[i]) lo[i] = mm[i];
      if (mm[i] > hi[i]) hi[i] = mm[i];
    }
    digitalWrite(PIN_LED, (millis() / 500) % 2);
    delay(20);
  }
  digitalWrite(PIN_LED, LOW);

  Serial.printf("\n%ld read cycles\n", samples);
  Serial.println(F("        timeouts  out-of-range   min     max"));
  for (int i = 0; i < 3; i++) {
    if (!alive[i]) { Serial.printf("  %s   (not up)\n", NAME[i]); continue; }
    Serial.printf("  %s  %7ld  %10ld  %6.1f  %6.1f\n",
                  NAME[i], errCount[i], oor[i], lo[i], hi[i]);
  }
  long total = errCount[0] + errCount[1] + errCount[2];
  if (total == 0)
    Serial.println(F("\nNo timeouts. Bus is solid - try Wire.setClock(400000)."));
  else
    Serial.printf("\n%ld timeouts. Check the pull-ups, keep SDA/SCL away from\n"
                  "the motor wiring, and stay at 100 kHz.\n", total);
  Serial.println();
}

void help() {
  Serial.println(F(
    "\ncommands:\n"
    "  b  boot sequence (re-address all three)\n"
    "  s  I2C scan with identity check on 0x29\n"
    "  m  stream all three + loop rate\n"
    "  w  wall-follow preview\n"
    "  r  reliability run, 60 s\n"
    "  ?  help\n"));
}

// ---------------- setup ----------------
void setup() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  for (int i = 0; i < 3; i++) xshutSet(i, false);   // all down before anything

  WiFi.mode(WIFI_OFF);
  btStop();

  Serial.begin(115200);
  delay(300);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);

  Serial.println(F("\nRUNNER-4 v2  -  three VL53L0X together"));
  bootSequence();
  scan();
  help();
}

// ---------------- loop ----------------
void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'b': bootSequence(); break;
      case 's': scan();         break;
      case 'm': streamAll();    break;
      case 'w': wallView();     break;
      case 'r': reliability();  break;
      case '?': help();         break;
    }
  }
}
