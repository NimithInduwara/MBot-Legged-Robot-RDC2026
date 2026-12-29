/*
 * RUNNER-4 v2  —  servo calibration
 * MG996R on GPIO 25, MG90S on GPIO 26. No library needed.
 * Serial Monitor at 115200, line ending "Newline".
 *
 * Two jobs:
 *   1. Find each servo's real MIN and MAX - the travel the mechanism
 *      allows, not the datasheet's.
 *   2. Record the positions you actually use by name - "open", "closed",
 *      "carry", "down" - so the arm sequence reads as intent rather than
 *      as a list of magic microsecond numbers.
 *
 * Calibration is saved to flash with 'v' and reloaded at every boot, so a
 * reset or a reflash does not cost you the session. 'r' prints it all as
 * constants ready to paste into the firmware.
 *
 * SAFETY
 *   Both servos start DETACHED. Nothing moves until you attach one.
 *   Find the limits with the servo OFF the arm first, then refit and
 *   narrow them to what the linkage allows. A buzzing servo is stalled
 *   against a stop - back off a step, it is drawing near stall current.
 *   'z' detaches both instantly.
 *
 * COMMANDS
 *   ?            help
 *   1 / 2        select MG996R / MG90S as the active servo
 *   t / d        attach / detach the active servo
 *   z            DETACH BOTH - panic button
 *   + / -        nudge the active servo        n <us>  set nudge step
 *   p <us>       move to a pulse width         A <deg> move to an angle
 *   c            move to the centre of the recorded range
 *   l / h        record current position as MIN / MAX
 *   s <name>     save current position under a name
 *   g <name>     go to a saved position        x <name> delete it
 *   k            list saved positions          w  sweep min..max
 *   r            report + pasteable constants
 *   v / e        save to flash / erase stored calibration
 *
 * RANGES ARE ALREADY SET from your measurements:
 *     MG996R  725 .. 1850 us   midpoint 1287   (NOT 1500)
 *     MG90S   775 .. 2350 us   midpoint 1562
 *   'c' goes to each servo's own midpoint, and 't' attaches there rather
 *   than snapping to 1500. So the normal job now is recording POSES, not
 *   re-finding limits.
 *
 *   If 'r' ever shows 1000..2000, stale values are being loaded from
 *   flash from an earlier session - send 'e', reset the board, and these
 *   measured defaults come back.
 *
 * RECORDING POSES
 *   1 -> t -> c -> nudge with '+' and '-' to where you want it -> then
 *   's carry', 's down', 's open' and so on. 'g carry' drives back to it,
 *   which is how you check repeatability. 'v' saves.
 *
 * RE-FINDING LIMITS (only if the arm geometry changes)
 *   From the midpoint, '-' until travel stops or it buzzes, back off one
 *   step, 'l'. Then '+' to the other end, 'h'. Narrow to what the LINKAGE
 *   allows, which will be tighter than the servo's own travel.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>

// ---------------- limits ----------------
const int ABS_MIN_US   = 500;
const int ABS_MAX_US   = 2500;
const int SLEW_STEP_US = 15;
const int SLEW_DELAY   = 12;
const int MAX_POSES    = 6;

// ---------------- model ----------------
struct Pose { char name[12]; int us; };

struct CalData {                 // exactly what gets stored in flash
  int  minUs;
  int  maxUs;
  int  nPoses;
  Pose pose[MAX_POSES];
};

struct ServoState {
  int         pin;
  int         ch;                // core 2.x only
  const char *label;
  const char *key;               // flash key
  bool        attached;
  int         pos;
  CalData     cal;
};

// Ranges below are MEASURED, not defaults. Midpoints are each servo's own
// (MG996R is NOT centred on 1500 - its midpoint is 1287).
ServoState sv[2] = {
  { 25, 4, "MG996R", "svA", false, 1287, { 725, 1850, 0, {} } },
  { 26, 5, "MG90S",  "svB", false, 1562, { 775, 2350, 0, {} } }
};

int         active = 0;
int         stepUs = 25;
Preferences prefs;

// ---------------- LEDC shim ----------------
static inline uint32_t usToDuty(int us) { return (uint32_t)(us * 3.2768f + 0.5f); }

void attachServo(int i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(sv[i].pin, 50, 16);
#else
  ledcSetup(sv[i].ch, 50, 16); ledcAttachPin(sv[i].pin, sv[i].ch);
#endif
  sv[i].attached = true;
}

void detachServo(int i) {
  if (!sv[i].attached) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(sv[i].pin, 0); ledcDetach(sv[i].pin);
#else
  ledcWrite(sv[i].ch, 0);  ledcDetachPin(sv[i].pin);
#endif
  pinMode(sv[i].pin, INPUT);
  sv[i].attached = false;
}

void writeRaw(int i, int us) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(sv[i].pin, usToDuty(us));
#else
  ledcWrite(sv[i].ch, usToDuty(us));
#endif
  sv[i].pos = us;
}

// ---------------- motion ----------------
void moveTo(int i, int target, bool ramp = true) {
  if (!sv[i].attached) { Serial.println(F("that servo is detached - 't' first")); return; }
  int t = constrain(target, ABS_MIN_US, ABS_MAX_US);
  if (t != target) Serial.printf("clamped to %d us\n", t);

  if (!ramp || abs(t - sv[i].pos) <= SLEW_STEP_US) { writeRaw(i, t); }
  else {
    int dir = (t > sv[i].pos) ? SLEW_STEP_US : -SLEW_STEP_US;
    while (abs(t - sv[i].pos) > abs(dir)) { writeRaw(i, sv[i].pos + dir); delay(SLEW_DELAY); }
    writeRaw(i, t);
  }
  Serial.printf("  %s  %d us", sv[i].label, sv[i].pos);
  if (sv[i].pos < sv[i].cal.minUs || sv[i].pos > sv[i].cal.maxUs)
    Serial.printf("   (outside %d..%d)", sv[i].cal.minUs, sv[i].cal.maxUs);
  Serial.println();
}

// ---------------- poses ----------------
int findPose(int i, const char *name) {
  for (int p = 0; p < sv[i].cal.nPoses; p++)
    if (strcasecmp(sv[i].cal.pose[p].name, name) == 0) return p;
  return -1;
}

void savePose(int i, const char *name) {
  if (!name || !*name) { Serial.println(F("usage: s open")); return; }
  int p = findPose(i, name);
  if (p < 0) {
    if (sv[i].cal.nPoses >= MAX_POSES) {
      Serial.printf("%s already has %d poses - delete one with 'x'\n",
                    sv[i].label, MAX_POSES);
      return;
    }
    p = sv[i].cal.nPoses++;
    strncpy(sv[i].cal.pose[p].name, name, 11);
    sv[i].cal.pose[p].name[11] = 0;
  }
  sv[i].cal.pose[p].us = sv[i].pos;
  Serial.printf("  %s.%s = %d us\n", sv[i].label, sv[i].cal.pose[p].name, sv[i].pos);
}

void deletePose(int i, const char *name) {
  int p = findPose(i, name);
  if (p < 0) { Serial.println(F("no such pose")); return; }
  for (int k = p; k < sv[i].cal.nPoses - 1; k++) sv[i].cal.pose[k] = sv[i].cal.pose[k + 1];
  sv[i].cal.nPoses--;
  Serial.printf("  deleted %s\n", name);
}

void listPoses() {
  for (int i = 0; i < 2; i++) {
    Serial.printf("\n  %s   range %d..%d us\n", sv[i].label, sv[i].cal.minUs, sv[i].cal.maxUs);
    if (!sv[i].cal.nPoses) { Serial.println(F("    (no poses saved)")); continue; }
    for (int p = 0; p < sv[i].cal.nPoses; p++)
      Serial.printf("    %-11s %4d us\n", sv[i].cal.pose[p].name, sv[i].cal.pose[p].us);
  }
  Serial.println();
}

// ---------------- report ----------------
void upperCopy(char *dst, const char *src) {
  int k = 0;
  for (; src[k] && k < 11; k++) dst[k] = toupper((unsigned char)src[k]);
  dst[k] = 0;
}

void report() {
  listPoses();
  Serial.println(F("paste into your firmware:\n"));
  for (int i = 0; i < 2; i++) {
    char up[12];
    Serial.printf("  // %s on GPIO %d\n", sv[i].label, sv[i].pin);
    Serial.printf("  const int %s_MIN_US = %d;\n", sv[i].label, sv[i].cal.minUs);
    Serial.printf("  const int %s_MAX_US = %d;\n", sv[i].label, sv[i].cal.maxUs);
    for (int p = 0; p < sv[i].cal.nPoses; p++) {
      upperCopy(up, sv[i].cal.pose[p].name);
      Serial.printf("  const int %s_%s_US = %d;\n", sv[i].label, up, sv[i].cal.pose[p].us);
    }
    Serial.println();
  }
}

// ---------------- flash ----------------
void saveFlash() {
  prefs.begin("servocal", false);
  for (int i = 0; i < 2; i++) prefs.putBytes(sv[i].key, &sv[i].cal, sizeof(CalData));
  prefs.end();
  Serial.println(F("saved to flash"));
}

void loadFlash() {
  prefs.begin("servocal", true);
  for (int i = 0; i < 2; i++) {
    CalData tmp;
    if (prefs.getBytes(sv[i].key, &tmp, sizeof(CalData)) == sizeof(CalData)) {
      if (tmp.minUs >= ABS_MIN_US && tmp.maxUs <= ABS_MAX_US &&
          tmp.nPoses >= 0 && tmp.nPoses <= MAX_POSES) {
        sv[i].cal = tmp;
        Serial.printf("  %s restored: %d..%d us, %d pose(s)\n",
                      sv[i].label, tmp.minUs, tmp.maxUs, tmp.nPoses);
      }
    }
  }
  prefs.end();
}

void eraseFlash() {
  prefs.begin("servocal", false);
  prefs.clear();
  prefs.end();
  Serial.println(F("stored calibration erased (values in RAM unchanged)"));
}

// ---------------- sweep ----------------
void sweep(int i) {
  if (!sv[i].attached) { Serial.println(F("detached"))        ; return; }
  if (sv[i].cal.maxUs - sv[i].cal.minUs < 50) { Serial.println(F("limits too close")); return; }
  Serial.printf("sweeping %s, 2 cycles - watch for buzzing at the ends\n", sv[i].label);
  for (int c = 0; c < 2; c++) {
    moveTo(i, sv[i].cal.minUs); delay(400);
    moveTo(i, sv[i].cal.maxUs); delay(400);
  }
  moveTo(i, (sv[i].cal.minUs + sv[i].cal.maxUs) / 2);
}

void help() {
  Serial.println(F(
    "\n  1 / 2   select MG996R / MG90S     t / d  attach / detach active\n"
    "  z       DETACH BOTH                + / -  nudge     n <us> step\n"
    "  p <us>  pulse        A <deg> angle        c      centre of range\n"
    "  l / h   record MIN / MAX           w      sweep\n"
    "  s <name> save pose   g <name> go    x <name> delete   k  list\n"
    "  r       report + constants         v / e  save / erase flash\n"));
}

// ---------------- setup ----------------
void setup() {
  for (int i = 0; i < 2; i++) pinMode(sv[i].pin, INPUT);
  WiFi.mode(WIFI_OFF);
  btStop();
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\nRUNNER-4 v2  -  servo calibration"));
  loadFlash();
  Serial.println(F("Both DETACHED. Set the HW-064 to 5.00 V, then '1' and 't'."));
  help();
}

// ---------------- loop ----------------
void loop() {
  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch != '\n' && ch != '\r') { line += ch; continue; }
    line.trim();
    if (!line.length()) { line = ""; continue; }

    char cmd = line.charAt(0);
    String rest = line.substring(1); rest.trim();
    int    arg  = rest.toInt();
    const char *nm = rest.c_str();
    ServoState &A = sv[active];

    switch (cmd) {
      case '1': case '2':
        active = cmd - '1';
        Serial.printf("active: %s\n", sv[active].label);
        break;

      case 't': attachServo(active); writeRaw(active, A.pos);
                Serial.printf("%s attached at %d us\n", A.label, A.pos); break;
      case 'd': detachServo(active); Serial.printf("%s detached\n", A.label); break;
      case 'z': for (int i = 0; i < 2; i++) detachServo(i);
                Serial.println(F("BOTH DETACHED")); break;

      case '+': moveTo(active, A.pos + stepUs, false); break;
      case '-': moveTo(active, A.pos - stepUs, false); break;
      case 'n': if (arg > 0 && arg <= 200) { stepUs = arg; Serial.printf("step %d us\n", arg); }
                else Serial.println(F("step 1-200")); break;

      case 'p': moveTo(active, arg); break;
      case 'A': moveTo(active, map(constrain(arg, 0, 180), 0, 180,
                                   A.cal.minUs, A.cal.maxUs)); break;
      case 'c': moveTo(active, (A.cal.minUs + A.cal.maxUs) / 2); break;

      case 'l': A.cal.minUs = A.pos; Serial.printf("%s MIN = %d us\n", A.label, A.pos);
                if (A.cal.minUs >= A.cal.maxUs) Serial.println(F("  warning: min >= max")); break;
      case 'h': A.cal.maxUs = A.pos; Serial.printf("%s MAX = %d us\n", A.label, A.pos);
                if (A.cal.maxUs <= A.cal.minUs) Serial.println(F("  warning: max <= min")); break;

      case 's': savePose(active, nm); break;
      case 'x': deletePose(active, nm); break;
      case 'g': {
        int p = findPose(active, nm);
        if (p < 0) Serial.println(F("no such pose - 'k' to list"));
        else moveTo(active, A.cal.pose[p].us);
        break;
      }

      case 'k': listPoses(); break;
      case 'w': sweep(active); break;
      case 'r': report();     break;
      case 'v': saveFlash();  break;
      case 'e': eraseFlash(); break;
      default:  help();       break;
    }
    line = "";
  }
}
