/*
 * RUNNER-4 v2  —  start button test
 * Button on GPIO 39 (VN) with a 10k pull-up to 3V3, switch to GND.
 * Serial Monitor at 115200, line ending "Newline".
 *
 * Idle the pin reads HIGH. Pressed it reads LOW.
 *
 * COMMANDS
 *   ?   help
 *   r   raw state stream, LED mirrors the button
 *   d   diagnose - idle level, and whether the pin is floating
 *   b   measure the bounce on press and on release
 *   c   debounced press counter
 *   p   press-count selector demo (the checkpoint idea)
 *   g   GLITCH TEST - see the note below. Worth 10 seconds of your time.
 *
 * THE GLITCH TEST, AND WHY IT IS HERE
 * GPIO 36 and GPIO 39 are the chip's SENSOR_VP and SENSOR_VN pins, and
 * they are a documented pair: on many ESP32 silicon revisions, sampling
 * the SAR ADC can put a brief spurious LOW on the other one. Your IR array
 * reads ADC1 on GPIO 36 constantly and your button sits on GPIO 39, which
 * is exactly the combination that can produce phantom presses.
 *
 * The pulse is short - tens of microseconds - so a debounce that requires
 * the pin to stay LOW for 30 ms immunises you completely. 'g' tells you
 * whether your board does it at all. If it does and you would rather not
 * rely on debounce, GPIO 35 is free, input-only, and is NOT part of the
 * VP/VN pair - moving the button there sidesteps the issue for the cost
 * of one wire.
 */

#include <Arduino.h>
#include <WiFi.h>

// ---------------- pins ----------------
const int PIN_BTN = 39;    // VN
const int PIN_LED = 12;
const int PIN_ADC = 36;    // VP - the 4067 output, used by the glitch test

const unsigned long DEBOUNCE_MS = 30;

// ---------------- helpers ----------------
void drainInput() {
  delay(5);
  while (Serial.available()) Serial.read();
}

bool pressed() { return digitalRead(PIN_BTN) == LOW; }

// ---------------- diagnose ----------------
void diagnose() {
  Serial.println(F("\n--- diagnose, do not touch the button ---"));
  delay(400);

  int idle = digitalRead(PIN_BTN);
  Serial.printf("  idle level: %s\n", idle ? "HIGH (correct)" : "LOW");

  if (!idle) {
    Serial.println(F("  FAIL. Reading LOW with nothing pressed means either:"));
    Serial.println(F("   - the two switch legs you used are the pair that is"));
    Serial.println(F("     joined inside the tactile switch, so it is always"));
    Serial.println(F("     closed. Use one leg from each side instead; or"));
    Serial.println(F("   - the button is shorted / miswired to ground."));
    return;
  }

  // A missing pull-up shows up as an unstable read, not a stuck one.
  int transitions = 0, last = idle;
  unsigned long t0 = millis();
  while (millis() - t0 < 2000) {
    int s = digitalRead(PIN_BTN);
    if (s != last) { transitions++; last = s; }
  }
  Serial.printf("  transitions while idle over 2 s: %d\n", transitions);
  if (transitions == 0)
    Serial.println(F("  pass - solid HIGH, the pull-up is doing its job"));
  else
    Serial.println(F("  UNSTABLE. GPIO 34-39 have no internal pull-ups, so this\n"
                     "  usually means the external 10k is missing, unsoldered,\n"
                     "  or going to the wrong rail."));
  Serial.println();
}

// ---------------- bounce ----------------
void measureEdge(const char *what, int waitFor) {
  Serial.printf("  %s the button...\n", what);
  while (digitalRead(PIN_BTN) != waitFor) {
    if (Serial.available()) return;
  }
  unsigned long t0 = micros(), lastChange = t0;
  int last = waitFor, transitions = 0;
  while (micros() - t0 < 50000UL) {
    int s = digitalRead(PIN_BTN);
    if (s != last) { last = s; transitions++; lastChange = micros(); }
  }
  Serial.printf("    %d extra transitions, settled after %lu us\n",
                transitions, lastChange - t0);
}

void bounceTest() {
  drainInput();
  Serial.println(F("\n--- bounce measurement ---"));
  measureEdge("press", LOW);
  delay(300);
  measureEdge("release", HIGH);
  Serial.println(F("\n  Release usually bounces worse than press. As long as"));
  Serial.printf("  both settle well inside %lu ms, the debounce below is ample.\n\n",
                DEBOUNCE_MS);
  drainInput();
}

// ---------------- debounced counter ----------------
void counter() {
  drainInput();
  Serial.printf("\n--- debounced counter, %lu ms window - any key stops ---\n",
                DEBOUNCE_MS);
  int count = 0;
  bool state = false;                 // debounced state
  int  lastRaw = digitalRead(PIN_BTN);
  unsigned long lastChange = millis();
  unsigned long pressedAt = 0;

  while (!Serial.available()) {
    int raw = digitalRead(PIN_BTN);
    if (raw != lastRaw) { lastRaw = raw; lastChange = millis(); }

    if (millis() - lastChange >= DEBOUNCE_MS) {
      bool now = (raw == LOW);
      if (now != state) {
        state = now;
        digitalWrite(PIN_LED, state);
        if (state) {
          count++;
          pressedAt = millis();
          Serial.printf("  press %d\n", count);
        } else {
          Serial.printf("    held %lu ms\n", millis() - pressedAt);
        }
      }
    }
  }
  digitalWrite(PIN_LED, LOW);
  drainInput();
  Serial.printf("--- %d presses ---\n\n", count);
}

// ---------------- press-count selector ----------------
void selector() {
  drainInput();
  Serial.println(F("\n--- press-count selector demo ---"));
  Serial.println(F("Press 1-4 times, then wait. The LED blinks the count back."));
  Serial.println(F("This is the checkpoint-selection pattern. Any key stops.\n"));

  while (!Serial.available()) {
    int count = 0;
    unsigned long lastPress = 0;

    // collect presses until 2 s of quiet
    while (!Serial.available()) {
      if (pressed()) {
        unsigned long t = millis();
        while (pressed() && !Serial.available()) { }   // wait for release
        delay(DEBOUNCE_MS);
        if (millis() - t > 10) { count++; lastPress = millis(); Serial.printf("  %d\n", count); }
      }
      if (count && millis() - lastPress > 2000) break;
      delay(5);
    }
    if (!count) continue;

    Serial.printf("  -> checkpoint %d\n", count);
    for (int i = 0; i < count; i++) {
      digitalWrite(PIN_LED, HIGH); delay(200);
      digitalWrite(PIN_LED, LOW);  delay(250);
    }
    delay(600);
  }
  digitalWrite(PIN_LED, LOW);
  drainInput();
  Serial.println(F("--- done ---\n"));
}

// ---------------- glitch test ----------------
void glitchTest() {
  drainInput();
  Serial.println(F("\n--- glitch test, 10 s. DO NOT touch the button. ---"));
  Serial.println(F("Hammering ADC1 on GPIO 36 while watching GPIO 39.\n"));

  long  lowSamples = 0, events = 0, longest = 0, run = 0;
  long  total = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 10000) {
    analogRead(PIN_ADC);                 // the thing that provokes it
    total++;
    if (digitalRead(PIN_BTN) == LOW) {
      lowSamples++; run++;
      if (run == 1) events++;
      if (run > longest) longest = run;
    } else run = 0;
  }

  Serial.printf("  %ld samples, %ld LOW, %ld separate events\n",
                total, lowSamples, events);
  if (events == 0) {
    Serial.println(F("  Clean. This board does not show the VP/VN interaction."));
    Serial.printf("  A %lu ms debounce is still worth keeping.\n\n", DEBOUNCE_MS);
  } else {
    Serial.printf("  longest run: %ld consecutive samples\n", longest);
    Serial.println(F("  Glitches present. They are microseconds long, so the"));
    Serial.printf("  %lu ms debounce will absorb them completely - just never\n", DEBOUNCE_MS);
    Serial.println(F("  read this pin with a bare digitalRead in the main loop."));
    Serial.println(F("  If you would rather not rely on that, move the button to"));
    Serial.println(F("  GPIO 35: free, input-only, outside the VP/VN pair.\n"));
  }
}

// ---------------- raw ----------------
void rawView() {
  drainInput();
  Serial.println(F("\nraw state - LED mirrors the button - any key stops"));
  int last = -1;
  while (!Serial.available()) {
    int s = digitalRead(PIN_BTN);
    digitalWrite(PIN_LED, s == LOW);
    if (s != last) { last = s; Serial.printf("  %s\n", s ? "HIGH  (released)" : "LOW   (pressed)"); }
    delay(10);
  }
  digitalWrite(PIN_LED, LOW);
  drainInput();
  Serial.println(F("stopped\n"));
}

void help() {
  Serial.println(F(
    "\ncommands:\n"
    "  r  raw state stream      d  diagnose\n"
    "  b  measure bounce        c  debounced counter\n"
    "  p  press-count selector  g  glitch test (VP/VN)\n"));
}

// ---------------- setup ----------------
void setup() {
  pinMode(PIN_BTN, INPUT);     // input-only pin - the 10k is external
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_ADC, ADC_11db);

  WiFi.mode(WIFI_OFF);
  btStop();

  Serial.begin(115200);
  delay(300);
  Serial.println(F("\nRUNNER-4 v2  -  start button test"));
  Serial.printf("GPIO %d reads %s right now\n",
                PIN_BTN, digitalRead(PIN_BTN) ? "HIGH - good" : "LOW - see 'd'");
  help();
}

// ---------------- loop ----------------
void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'r': rawView();     break;
      case 'd': diagnose();    break;
      case 'b': bounceTest();  break;
      case 'c': counter();     break;
      case 'p': selector();    break;
      case 'g': glitchTest();  break;
      case '?': help();        break;
    }
  }
}
