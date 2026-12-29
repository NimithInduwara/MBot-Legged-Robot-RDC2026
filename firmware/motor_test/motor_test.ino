/*
 * RUNNER-4 v2  —  Stage 5 motor test
 * ESP32 WROOM-32D + TB6612FNG + 2x JGY370 worm-gear motors
 *
 * Open the Serial Monitor at 115200 and send commands. Nothing moves
 * until you ask it to.
 *
 * SAFETY
 *   - STBY is driven LOW before anything else, so the driver is disabled
 *     through the whole boot window.
 *   - Any motion stops by itself after RUN_TIMEOUT_MS. A legged robot will
 *     walk off a bench very happily, so this matters more than it sounds.
 *
 * COMMANDS
 *   ?               this help
 *   a <-255..255>   drive motor A (RIGHT) at signed duty
 *   b <-255..255>   drive motor B (LEFT)  at signed duty
 *   f               both forward at DUTY_TEST
 *   r               both reverse at DUTY_TEST
 *   s               stop (coast) and disable the driver
 *   x               brake
 *   t               auto sequence: A fwd, A rev, B fwd, B rev, both fwd
 *   m               minimum-duty ramp — note the value where motion starts
 *
 * WHAT YOU ARE CHECKING
 *   1. Nothing moves when the board powers up or resets.
 *   2. 'a 170' turns the RIGHT motor. If the LEFT one turns, swap your

 *      A and B wiring (or just swap the labels in this file).
 *   3. 'f' drives both motors the same way. If B goes backwards, that is
 *      the board's BO2/BO1 ordering, not your mistake — fix it by setting
 *      INVERT_B to true below, or by swapping the two B motor leads.
 *   4. 'm' tells you the real minimum duty with the Klann linkage loaded,
 *      which will be higher than the bare-motor figure.
 */

#include <Arduino.h>
#include <WiFi.h>

// ---------------- pin map ----------------
const int PIN_STBY = 4;    // + 10k pull-down to GND
const int PIN_PWMA = 13;   // motor A = RIGHT
const int PIN_AIN1 = 15;
const int PIN_AIN2 = 2;
const int PIN_PWMB = 14;   // motor B = LEFT
const int PIN_BIN1 = 5;
const int PIN_BIN2 = 18;
const int PIN_LED  = 12;   // 100R -> blue LED anode
const int PIN_BTN  = 39;   // active low, external 10k pull-up

// ---------------- tuning ----------------
const int  PWM_FREQ   = 20000;  // 20 kHz, above audible
const int  PWM_BITS   = 8;      // 0..255
const int  CH_A       = 0;      // only used on core 2.x
const int  CH_B       = 1;

const int  DUTY_MAX   = 200;    // 6.6 V on a full 8.4 V pack
const int  DUTY_TEST  = 170;    // gentle default for bench work

const unsigned long RUN_TIMEOUT_MS = 5000;

// Set true once you confirm motor B runs opposite to motor A.
const bool INVERT_B = false;

// ---------------- state ----------------
bool          driverOn   = false;
unsigned long runStarted = 0;
String        line;

// ---------------- PWM shim (core 2.x and 3.x) ----------------
static void pwmInit(int pin, int ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(ch, PWM_FREQ, PWM_BITS);
  ledcAttachPin(pin, ch);
#endif
}

static void pwmWrite(int pin, int ch, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
}

// ---------------- motor control ----------------
// TB6612 truth table:
//   IN1 H, IN2 L -> one way      IN1 L, IN2 H -> the other way
//   IN1 L, IN2 L -> coast        IN1 H, IN2 H -> short brake
static void setMotor(int pwmPin, int ch, int in1, int in2, int speed) {
  speed = constrain(speed, -DUTY_MAX, DUTY_MAX);
  if (speed > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
  } else if (speed < 0) {
    digitalWrite(in1, LOW);  digitalWrite(in2, HIGH);
  } else {
    digitalWrite(in1, LOW);  digitalWrite(in2, LOW);
  }
  pwmWrite(pwmPin, ch, abs(speed));
}

static void enableDriver() {
  digitalWrite(PIN_STBY, HIGH);
  digitalWrite(PIN_LED, HIGH);
  driverOn   = true;
  runStarted = millis();
}

void driveA(int speed) {
  enableDriver();
  setMotor(PIN_PWMA, CH_A, PIN_AIN1, PIN_AIN2, speed);
}

void driveB(int speed) {
  enableDriver();
  setMotor(PIN_PWMB, CH_B, PIN_BIN1, PIN_BIN2, INVERT_B ? -speed : speed);
}

void stopAll() {
  setMotor(PIN_PWMA, CH_A, PIN_AIN1, PIN_AIN2, 0);
  setMotor(PIN_PWMB, CH_B, PIN_BIN1, PIN_BIN2, 0);
  digitalWrite(PIN_STBY, LOW);
  digitalWrite(PIN_LED, LOW);
  driverOn = false;
}

void brakeAll() {
  digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH);
  digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH);
  pwmWrite(PIN_PWMA, CH_A, 255);
  pwmWrite(PIN_PWMB, CH_B, 255);
  enableDriver();
  Serial.println("brake");
}

// ---------------- test routines ----------------
static void pause(const char *label, int ms) {
  Serial.println(label);
  delay(ms);
  setMotor(PIN_PWMA, CH_A, PIN_AIN1, PIN_AIN2, 0);
  setMotor(PIN_PWMB, CH_B, PIN_BIN1, PIN_BIN2, 0);
  delay(600);
}

void autoSequence() {
  Serial.println(F("\n--- auto sequence, watch which wheel-set moves ---"));
  driveA(DUTY_TEST);   pause("A forward  (expect RIGHT side)", 1500);
  driveA(-DUTY_TEST);  pause("A reverse  (expect RIGHT side)", 1500);
  driveB(DUTY_TEST);   pause("B forward  (expect LEFT side)",  1500);
  driveB(-DUTY_TEST);  pause("B reverse  (expect LEFT side)",  1500);
  driveA(DUTY_TEST); driveB(DUTY_TEST);
  pause("both forward  (both sides same direction?)", 2000);
  stopAll();
  Serial.println(F("--- done ---\n"));
}

void minDutyRamp() {
  Serial.println(F("\n--- ramp: note the duty where it first turns steadily ---"));
  for (int d = 100; d <= DUTY_MAX; d += 5) {
    driveA(d);
    driveB(d);
    Serial.printf("duty %3d\n", d);
    delay(400);
    if (Serial.available()) break;   // any keypress aborts
  }
  stopAll();
  Serial.println(F("--- done. Add ~20 to that value for your floor. ---\n"));
}

void help() {
  Serial.println(F(
    "\ncommands:\n"
    "  ?              this help\n"
    "  a <-255..255>  motor A (RIGHT)\n"
    "  b <-255..255>  motor B (LEFT)\n"
    "  f / r          both forward / reverse\n"
    "  s              stop + disable driver\n"
    "  x              brake\n"
    "  t              auto sequence\n"
    "  m              minimum-duty ramp\n"));
}

// ---------------- setup ----------------
void setup() {
  // Driver off before anything else. Order matters here.
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);

  const int outs[] = { PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2, PIN_LED };
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }

  pwmInit(PIN_PWMA, CH_A);
  pwmInit(PIN_PWMB, CH_B);
  pwmWrite(PIN_PWMA, CH_A, 0);
  pwmWrite(PIN_PWMB, CH_B, 0);

  pinMode(PIN_BTN, INPUT);   // input-only pin, external pull-up

  // Competition rules forbid wireless. Also frees ADC2 and saves current.
  WiFi.mode(WIFI_OFF);
  btStop();

  Serial.begin(115200);
  delay(300);
  Serial.println(F("\nRUNNER-4 v2 motor test. Driver is DISABLED."));
  Serial.println(F("Confirm nothing moved during boot before continuing."));
  help();
}

// ---------------- loop ----------------
void loop() {
  // Idle heartbeat so you can see the board is alive and the LED works.
  if (!driverOn) {
    digitalWrite(PIN_LED, (millis() / 1000) % 2);
  }

  // Dead-man timer.
  if (driverOn && millis() - runStarted > RUN_TIMEOUT_MS) {
    stopAll();
    Serial.println(F("timeout - stopped"));
  }

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.length()) {
        char cmd = line.charAt(0);
        int  arg = line.substring(1).toInt();
        switch (cmd) {
          case 'a': driveA(arg); Serial.printf("A = %d\n", arg); break;
          case 'b': driveB(arg); Serial.printf("B = %d\n", arg); break;
          case 'f': driveA(DUTY_TEST);  driveB(DUTY_TEST);
                    Serial.println("both forward"); break;
          case 'r': driveA(-DUTY_TEST); driveB(-DUTY_TEST);
                    Serial.println("both reverse"); break;
          case 's': stopAll(); Serial.println("stopped"); break;
          case 'x': brakeAll(); break;
          case 't': autoSequence(); break;
          case 'm': minDutyRamp(); break;
          default:  help(); break;
        }
      }
      line = "";
    } else {
      line += c;
    }
  }
}
