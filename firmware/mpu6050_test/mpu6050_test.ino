/*
 * RUNNER-4 v2  —  MPU6050 test
 * GY-521 on I2C bus 0 (SDA 21, SCL 22), AD0 to GND -> address 0x68
 *
 * Serial Monitor at 115200. Raw register access, no library needed.
 *
 * This matters more than a normal "does the chip respond" test, because
 * you dropped the battery-sense divider and agreed that turns would be
 * gyro-closed rather than timed. The number that decides whether that
 * works is DRIFT (command 'd'), not whether the chip talks.
 *
 * COMMANDS
 *   ?   help
 *   s   I2C scan — also the AD0 stability check
 *   w   WHO_AM_I + config dump + temperature
 *   r   raw accel/gyro stream (use this to find your yaw axis)
 *   c   calibrate gyro bias — robot must be completely still
 *   y   yaw stream (needs 'c' first)
 *   z   zero the yaw
 *   d   drift test, 60 s still — the headline number
 *   t   turn check — zero, then rotate the robot by hand to a known angle
 *
 * ORDER OF WORK
 *   1. 's' a few times, tapping the board. 0x68 must appear every time and
 *      never move to 0x69. That is the AD0 check.
 *   2. 'r', then rotate the robot about its vertical axis. Whichever gyro
 *      axis moves is your yaw axis — set YAW_AXIS below. Clockwise from
 *      above should read positive; if not, flip YAW_SIGN.
 *   3. 'c' with the robot dead still on the bench.
 *   4. 'd'. Under ~2 deg/min is good, under ~5 is usable. Much more than
 *      that and you cannot trust heading across a long manoeuvre.
 *   5. 't'. Rotate exactly 90 deg against a square edge. If it reads 85 or
 *      95, set YAW_SCALE = 90.0 / reading and repeat.
 *
 * AFTERWARDS, worth doing once the motors are on: run 'y' with the legs
 * walking. Gait vibration and motor noise both land on this sensor, and
 * if the bias shifts under vibration you will want the MPU moved further
 * from the motors and the HW-064 inductor.
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>

// ---------------- pins / device ----------------
const int     PIN_SDA = 21;
const int     PIN_SCL = 22;
const int     PIN_LED = 12;
const uint8_t MPU     = 0x68;

// ---------------- orientation ----------------
// 0 = X, 1 = Y, 2 = Z. Z is correct if the board sits flat, chip upward.
int   YAW_AXIS  = 2;
int   YAW_SIGN  = 1;        // flip to -1 if clockwise reads negative
float YAW_SCALE = 1.0f;     // set from the 't' check: 90.0 / what it read

// ---------------- scaling ----------------
// GYRO_CONFIG = 0x00 -> +/-250 dps -> 131 LSB per dps
// If raw gyro ever pins at +/-32767, move to +/-500 (write 0x08, LSB 65.5)
const float GYRO_LSB  = 131.0f;
const float ACCEL_LSB = 16384.0f;   // +/-2 g

// ---------------- state ----------------
float         gBias[3] = { 0, 0, 0 };
bool          biased   = false;
float         yaw      = 0;
unsigned long lastUs   = 0;
char          mode     = 0;

// ---------------- register helpers ----------------
void wr(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t rd(uint8_t reg) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((int)MPU, 1);
  return Wire.available() ? Wire.read() : 0xFF;
}

bool readAll(int16_t *a, int16_t *g, float *tempC) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU, 14) != 14) return false;

  for (int i = 0; i < 3; i++) a[i] = (Wire.read() << 8) | Wire.read();
  int16_t t = (Wire.read() << 8) | Wire.read();
  for (int i = 0; i < 3; i++) g[i] = (Wire.read() << 8) | Wire.read();
  if (tempC) *tempC = t / 340.0f + 36.53f;
  return true;
}

// ---------------- setup of the device ----------------
bool mpuInit() {
  wr(0x6B, 0x01);   // wake, clock from gyro X (steadier than internal osc)
  delay(50);
  wr(0x1A, 0x03);   // DLPF ~44 Hz - kills a lot of gait vibration
  wr(0x1B, 0x00);   // gyro +/-250 dps
  wr(0x1C, 0x00);   // accel +/-2 g
  wr(0x19, 0x04);   // sample rate 1 kHz / (1+4) = 200 Hz
  delay(50);
  return rd(0x75) == 0x68;
}

// ---------------- commands ----------------
void scan() {
  Serial.println(F("\nI2C scan:"));
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  0x%02X", a);
      if (a == 0x68) Serial.print("  <- MPU6050, AD0 low (correct)");
      if (a == 0x69) Serial.print("  <- MPU6050, AD0 HIGH - check your AD0 wire");
      if (a == 0x29) Serial.print("  <- TCS34725, or a ToF not yet re-addressed");
      Serial.println();
      n++;
    }
  }
  if (!n) Serial.println(F("  nothing found - check wiring and pull-ups"));
  Serial.println(F("Run this several times while tapping the board."));
}

void whoami() {
  uint8_t id = rd(0x75);
  Serial.printf("\nWHO_AM_I  0x%02X  %s\n", id, id == 0x68 ? "ok" : "WRONG");
  Serial.printf("PWR_MGMT_1 0x%02X   CONFIG 0x%02X\n", rd(0x6B), rd(0x1A));
  Serial.printf("GYRO_CONFIG 0x%02X  ACCEL_CONFIG 0x%02X\n", rd(0x1B), rd(0x1C));

  int16_t a[3], g[3]; float t;
  if (readAll(a, g, &t)) Serial.printf("temperature %.1f C\n", t);
  Serial.printf("bias %s\n", biased ? "calibrated" : "NOT calibrated");
}

void viewRaw() {
  int16_t a[3], g[3];
  if (!readAll(a, g, nullptr)) { Serial.println(F("read failed")); return; }
  Serial.printf("accel g % .2f % .2f % .2f   gyro dps % 7.1f % 7.1f % 7.1f\n",
                a[0] / ACCEL_LSB, a[1] / ACCEL_LSB, a[2] / ACCEL_LSB,
                g[0] / GYRO_LSB,  g[1] / GYRO_LSB,  g[2] / GYRO_LSB);
}

void calibrate() {
  Serial.println(F("\n--- gyro bias, 3 s. Do not touch the robot. ---"));
  delay(500);
  const int N = 600;
  double sum[3] = { 0, 0, 0 };
  int16_t a[3], g[3];
  for (int i = 0; i < N; i++) {
    if (readAll(a, g, nullptr)) for (int k = 0; k < 3; k++) sum[k] += g[k];
    digitalWrite(PIN_LED, (i / 25) % 2);
    delay(5);
  }
  digitalWrite(PIN_LED, LOW);
  for (int k = 0; k < 3; k++) gBias[k] = sum[k] / N;
  biased = true;
  yaw = 0;
  lastUs = micros();
  Serial.printf("bias LSB  X %.1f  Y %.1f  Z %.1f\n",
                gBias[0], gBias[1], gBias[2]);
  Serial.printf("i.e. dps  X %.2f  Y %.2f  Z %.2f\n",
                gBias[0] / GYRO_LSB, gBias[1] / GYRO_LSB, gBias[2] / GYRO_LSB);
  Serial.println(F("--- done ---\n"));
}

// integrate one sample into yaw; returns false on a read error
bool stepYaw() {
  int16_t a[3], g[3];
  if (!readAll(a, g, nullptr)) return false;
  unsigned long now = micros();
  float dt = (now - lastUs) / 1000000.0f;
  lastUs = now;
  if (dt <= 0 || dt > 0.5f) return true;        // ignore silly gaps
  float dps = (g[YAW_AXIS] - gBias[YAW_AXIS]) / GYRO_LSB;
  yaw += YAW_SIGN * dps * dt * YAW_SCALE;
  return true;
}

void driftTest() {
  if (!biased) { Serial.println(F("calibrate first ('c')")); return; }
  Serial.println(F("\n--- drift test, 60 s. Leave it completely still. ---"));
  yaw = 0;
  lastUs = micros();
  unsigned long t0 = millis();
  int lastPrint = -1;
  while (millis() - t0 < 60000) {
    stepYaw();
    int sec = (millis() - t0) / 10000;
    if (sec != lastPrint) {
      lastPrint = sec;
      Serial.printf("  %2lus  yaw %+7.2f deg\n", (millis() - t0) / 1000, yaw);
    }
    delay(5);
  }
  Serial.printf("\ntotal drift over 60 s: %+.2f deg\n", yaw);
  if (fabs(yaw) < 2)      Serial.println(F("good - heading is trustworthy"));
  else if (fabs(yaw) < 5) Serial.println(F("usable - re-zero between manoeuvres"));
  else Serial.println(F("too much - recalibrate, and check it is not warming up"));
  Serial.println(F("--- done ---\n"));
}

void turnCheck() {
  if (!biased) { Serial.println(F("calibrate first ('c')")); return; }
  Serial.println(F("\n--- turn check ---"));
  Serial.println(F("Yaw zeroed. Rotate the robot exactly 90 deg against a"));
  Serial.println(F("square edge, then read the value. If it says 85, set"));
  Serial.println(F("YAW_SCALE = 90.0/85.0 and run this again."));
  Serial.println(F("Send any character to stop.\n"));
  yaw = 0;
  lastUs = micros();
  while (!Serial.available()) {
    stepYaw();
    static unsigned long last = 0;
    if (millis() - last > 150) { last = millis(); Serial.printf("yaw %+7.2f\n", yaw); }
    delay(5);
  }
  while (Serial.available()) Serial.read();
  Serial.println(F("--- done ---\n"));
}

void help() {
  Serial.println(F(
    "\ncommands:\n"
    "  ?  help           s  I2C scan\n"
    "  w  who am i       r  raw stream\n"
    "  c  calibrate      y  yaw stream\n"
    "  z  zero yaw       d  drift test (60 s)\n"
    "  t  turn check\n"));
}

// ---------------- setup ----------------
void setup() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  WiFi.mode(WIFI_OFF);
  btStop();

  Serial.begin(115200);
  delay(300);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);        // 100 kHz first; try 400000 once stable

  Serial.println(F("\nRUNNER-4 v2 MPU6050 test"));
  if (mpuInit()) Serial.println(F("MPU6050 found at 0x68 and configured."));
  else           Serial.println(F("NOT RESPONDING - run 's' to scan the bus."));
  help();
}

// ---------------- loop ----------------
void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 's': scan();      mode = 0; break;
      case 'w': whoami();    mode = 0; break;
      case 'c': calibrate(); mode = 0; break;
      case 'd': driftTest(); mode = 0; break;
      case 't': turnCheck(); mode = 0; break;
      case 'z': yaw = 0; lastUs = micros(); Serial.println("yaw zeroed"); break;
      case 'r': mode = 'r';  break;
      case 'y':
        if (!biased) { Serial.println(F("calibrate first ('c')")); }
        else { mode = 'y'; lastUs = micros(); }
        break;
      case '?': help(); mode = 0; break;
    }
  }

  if (mode == 'r') { viewRaw(); delay(100); }
  else if (mode == 'y') {
    stepYaw();
    static unsigned long last = 0;
    if (millis() - last > 150) { last = millis(); Serial.printf("yaw %+7.2f\n", yaw); }
    delay(5);
  }
}
