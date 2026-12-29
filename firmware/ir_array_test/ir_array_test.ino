/*
 * RUNNER-4 v2  —  Stage 4 IR array test
 * 8x TCRT5000 analog array -> 74HC4067 mux -> ESP32 GPIO 36 (ADC1_CH0)
 *
 * Serial Monitor at 115200.
 *
 * >>> CHECK THIS FIRST: LINE_IS_BRIGHT <<<
 * The rulebook describes a "white guideline" on a non-reflective matte
 * surface, i.e. a BRIGHT line on a DARK floor — the opposite of the usual
 * black-line-on-white. If that is right, leave LINE_IS_BRIGHT = true.
 * Confirm against the real arena before you trust any of the output below.
 *
 * COMMANDS
 *   ?    help
 *   v    raw view (default) — all 8 channels, saturation warnings
 *   c    calibrate — sweep the array across the line for 10 s
 *   n    normalised view + line position (needs calibration first)
 *   d    diagnostics — per-channel min/max/span, flags dead or clipped
 *
 * WHAT YOU ARE CHECKING, IN ORDER
 *   1. All 8 channels respond. In 'v', cover one sensor at a time and
 *      watch its number move. A channel that never moves is a bad solder
 *      joint or a wrong mux channel.
 *   2. The mapping. Cover the LEFTMOST sensor; index 0 should react.
 *      If index 7 reacts instead, reverse IR_CH[] below. Do this before
 *      Stage 5 — a mirrored map steers the robot off the line and looks
 *      exactly like a PID sign error.
 *   3. No saturation. On the bright surface no channel should sit at 4095.
 *      If it does, raise the array 1-2 mm. You want roughly 3000-3800.
 *   4. Usable span. After 'c', every channel wants span > 1000.
 */

#include <Arduino.h>
#include <WiFi.h>

// ---------------- pin map ----------------
const int PIN_S0  = 32;
const int PIN_S1  = 33;
const int PIN_S2  = 17;
const int PIN_SIG = 36;   // ADC1_CH0, input only
const int PIN_LED = 12;

// 4067 S3 and EN are hard-wired to GND — channels C0..C7 only.

// ---------------- array mapping ----------------
// index = sensor position, left to right as the robot sees it
// value = the 4067 channel that sensor is wired to
// Reverse this (7,6,5,...) if you wired output 1 to C7.
const uint8_t IR_CH[8] = { 0, 1, 2, 3, 4, 5, 6, 7 };

// true  = white/bright line on a dark floor   <-- expected for this arena
// false = black line on a white floor
const bool LINE_IS_BRIGHT = true;

// ---------------- tuning ----------------
const int  SETTLE_US   = 10;    // 74HC4067 is fast; 10 us is generous
const int  OVERSAMPLE  = 4;
const int  SAT_LIMIT   = 4000;  // flag anything parked near the ADC top
const long LOST_SUM    = 600;   // below this total, assume no line in view

// ---------------- state ----------------
int  raw[8];
int  cmin[8], cmax[8];
bool calibrated = false;
char mode = 'v';
long lastPos = 3500;

// ---------------- mux + ADC ----------------
void readRaw(int *out) {
  for (int i = 0; i < 8; i++) {
    uint8_t ch = IR_CH[i];
    digitalWrite(PIN_S0,  ch       & 1);
    digitalWrite(PIN_S1, (ch >> 1) & 1);
    digitalWrite(PIN_S2, (ch >> 2) & 1);
    delayMicroseconds(SETTLE_US);

    analogRead(PIN_SIG);                 // throw the first one away
    long s = 0;
    for (int k = 0; k < OVERSAMPLE; k++) s += analogRead(PIN_SIG);
    out[i] = (int)(s / OVERSAMPLE);
  }
}

// 0 = fully off the line, 1000 = fully on it, whatever the polarity
int onLine(int i) {
  if (!calibrated) return 0;
  int lo = cmin[i], hi = cmax[i];
  if (hi - lo < 50) return 0;                      // dead channel
  int v = constrain(raw[i], lo, hi);
  int n = (int)((long)(v - lo) * 1000 / (hi - lo));
  return LINE_IS_BRIGHT ? n : 1000 - n;
}

// ---------------- views ----------------
char bar(int v) {
  if (v >= 800) return '#';
  if (v >= 500) return '+';
  if (v >= 200) return '.';
  return ' ';
}

void viewRaw() {
  readRaw(raw);
  int hi = 0, hiIdx = 0, lo = 4095, loIdx = 0;
  for (int i = 0; i < 8; i++) {
    if (raw[i] > hi) { hi = raw[i]; hiIdx = i; }
    if (raw[i] < lo) { lo = raw[i]; loIdx = i; }
  }
  Serial.print("raw ");
  for (int i = 0; i < 8; i++) Serial.printf("%4d ", raw[i]);
  Serial.printf("| max@%d min@%d", hiIdx, loIdx);
  if (hi >= SAT_LIMIT) Serial.print("  << SATURATED, raise the array");
  Serial.println();
}

void viewNorm() {
  readRaw(raw);
  long sum = 0, total = 0;
  int  n[8];
  for (int i = 0; i < 8; i++) {
    n[i]   = onLine(i);
    sum   += (long)n[i] * i * 1000;
    total += n[i];
  }
  Serial.print("[");
  for (int i = 0; i < 8; i++) { Serial.print(bar(n[i])); Serial.print(' '); }
  Serial.print("] ");

  if (total < LOST_SUM) {
    Serial.printf("LINE LOST  (last err %+ld)\n", lastPos - 3500);
  } else {
    lastPos = sum / total;                       // 0..7000
    Serial.printf("pos %4ld  err %+5ld\n", lastPos, lastPos - 3500);
  }
}

// ---------------- calibration ----------------
void calibrate() {
  Serial.println(F("\n--- calibrating, 10 s ---"));
  Serial.println(F("Sweep the array fully across the line and back, a few times."));
  Serial.println(F("Every sensor must see both the line and the bare floor.\n"));

  for (int i = 0; i < 8; i++) { cmin[i] = 4095; cmax[i] = 0; }

  unsigned long t0 = millis();
  while (millis() - t0 < 10000) {
    readRaw(raw);
    for (int i = 0; i < 8; i++) {
      if (raw[i] < cmin[i]) cmin[i] = raw[i];
      if (raw[i] > cmax[i]) cmax[i] = raw[i];
    }
    digitalWrite(PIN_LED, (millis() / 150) % 2);
    delay(5);
  }
  digitalWrite(PIN_LED, LOW);
  calibrated = true;
  Serial.println(F("--- done ---"));
  diagnostics();
}

void diagnostics() {
  if (!calibrated) { Serial.println(F("calibrate first ('c')")); return; }
  Serial.println(F("\n ch  mux   min   max  span  verdict"));
  for (int i = 0; i < 8; i++) {
    int span = cmax[i] - cmin[i];
    const char *verdict = "ok";
    if (span < 300)            verdict = "DEAD or not wired";
    else if (span < 1000)      verdict = "weak - check height";
    else if (cmax[i] >= SAT_LIMIT) verdict = "clipping - raise array";
    Serial.printf("%3d %4d %5d %5d %5d  %s\n",
                  i, IR_CH[i], cmin[i], cmax[i], span, verdict);
  }
  Serial.println(F("Copy these min/max values into your line-following sketch.\n"));
}

void help() {
  Serial.println(F(
    "\ncommands:\n"
    "  ?   help\n"
    "  v   raw view\n"
    "  c   calibrate (10 s sweep)\n"
    "  n   normalised + line position\n"
    "  d   diagnostics\n"));
}

// ---------------- setup ----------------
void setup() {
  pinMode(PIN_S0, OUTPUT);
  pinMode(PIN_S1, OUTPUT);
  pinMode(PIN_S2, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SIG, ADC_11db);   // full 0-3.3 V span

  WiFi.mode(WIFI_OFF);
  btStop();

  Serial.begin(115200);
  delay(300);
  Serial.println(F("\nRUNNER-4 v2 IR array test"));
  Serial.printf("polarity: %s line\n",
                LINE_IS_BRIGHT ? "BRIGHT (white on dark)" : "DARK (black on white)");
  Serial.println(F("Cover the leftmost sensor - index 0 should react."));
  help();
}

// ---------------- loop ----------------
void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'v' || c == 'n') { mode = c; }
    else if (c == 'c')        { calibrate(); }
    else if (c == 'd')        { diagnostics(); }
    else if (c == '?')        { help(); }
  }

  if (mode == 'v') viewRaw();
  else             viewNorm();

  delay(100);
}
