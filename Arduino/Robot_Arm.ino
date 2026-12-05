/*
 * ============================================================
 *  5-DOF ROBOT ARM CONTROLLER  (Arduino Uno + Proteus + Python)
 *  Embedded Systems Project
 * ------------------------------------------------------------
 *  Core (required)  : 4 pots -> 4 servos (Base, Shoulder, Elbow, Wrist)
 *                     + angles streamed over Serial to Python.
 *  Extras           : - Gripper (5th servo + 5th pot)
 *                     - HOME / PICK / PUT push buttons (auto sequences)
 *                     - Smooth motion  (EMA filter + slew-rate limiter
 *                                       + smoothstep easing)
 *                     - Pot take-over  (move a pot -> manual control again)
 *                     - Floor-collision protection (forward kinematics)
 *                     - Cube tracking: PICK goes to wherever the cube is
 *                       (zone A or B), PUT drops it in the other zone
 *                     - Serial command port (optional, see below) with a
 *                       remote watchdog (no command for 1 s -> manual)
 *
 *  HOME / PICK / PUT start ONLY from the physical buttons. The Python digital
 *  twin shows the arm, can move single joints with its sliders ("SET ...",
 *  a temporary override that the watchdog releases) and sends "CUBE n" to keep
 *  the cube position in sync with what is really on its virtual table.
 *
 *  Telemetry  (Arduino -> Python, 20 Hz, 9600 baud):
 *      base,shoulder,elbow,wrist,gripper,mode,alarm,cube\n
 *      mode : 0 MANUAL, 1 HOME, 2 PICK, 3 PUT, 4 REMOTE, 5 HOLD
 *      alarm: 1 when a move was blocked by the floor-protection
 *      cube : 0 in zone A, 1 in zone B, 2 held by gripper, 3 unknown
 *
 *  Serial commands (Python -> Arduino; Python normally sends only SET and CUBE):
 *      HOME | PICK | PUT | MANUAL | SET b,s,e,w,g | CUBE n
 *
 *  Pins:
 *      Servos : D3 Base, D5 Shoulder, D6 Elbow, D9 Wrist, D10 Gripper
 *      Pots   : A0..A4  (same order)
 *      Buttons: D2 HOME, D4 PICK, D7 PUT   (to GND, internal pull-up)
 *      LEDs   : D8 alarm (red), D12 auto-running (green)
 * ============================================================
 */
#include <Servo.h>

// ---------------- pins ----------------
const uint8_t SERVO_PIN[5] = {3, 5, 6, 9, 10};
const uint8_t POT_PIN[5]   = {A0, A1, A2, A3, A4};
const uint8_t BTN_HOME = 2, BTN_PICK = 4, BTN_PUT = 7;
const uint8_t LED_ALARM = 8, LED_AUTO = 12;

// ---------------- arm geometry (cm) - must match the Python model -------
// LT is the finger TIP (floor check only); Python's L3 = 6.0 is the grasp point.
const float H0 = 8.0, L1 = 12.0, L2 = 11.0, LT = 7.2;   // base height, links, finger tip
const float E_OFF = 30.0, W_OFF = 60.0;                  // joint zero offsets

// ---------------- timing / smoothing ----------------
const unsigned long TICK_MS = 20;        // control loop 50 Hz
const unsigned long TELEM_MS = 50;       // telemetry 20 Hz
const float EMA_ALPHA = 0.25;            // pot filter
const float MAX_STEP  = 3.0;             // max deg per tick (=150 deg/s)
const float TAKEOVER_DEG = 6.0;          // pot movement that cancels HOLD
const unsigned long REMOTE_TIMEOUT = 1000;

enum Mode { M_MANUAL = 0, M_HOME, M_PICK, M_PUT, M_REMOTE, M_HOLD };
enum Cube { C_ZONE_A = 0, C_ZONE_B = 1, C_HELD = 2, C_UNKNOWN = 3 };

// ---------------- keyframes: {base, shoulder, elbow, wrist, gripper, ms} ----
struct KF { int16_t a[5]; uint16_t ms; };

// Zone A = "pick zone" (base 55), zone B = "put zone" (base 130)
KF homeSeq[] = {                                     // gripper angle is set at run time
  {{ 90, 79,  98, 162,  90}, 2200}
};
const KF SEQ_PICK_A[] = {
  {{ 55, 69, 111, 138, 125}, 2000},   // above zone A, gripper open
  {{ 55, 45, 129,  96, 125}, 1500},   // descend
  {{ 55, 45, 129,  96,  40},  900},   // close gripper (grab)  -> cube = HELD
  {{ 55, 69, 111, 138,  40}, 1500},   // lift
  {{ 90, 80, 110, 151,  40}, 1800}    // carry pose
};
const KF SEQ_PICK_B[] = {
  {{130, 65, 104, 140, 125}, 2000},
  {{130, 42, 122, 100, 125}, 1500},
  {{130, 42, 122, 100,  40},  900},   // grab -> cube = HELD
  {{130, 65, 104, 140,  40}, 1500},
  {{ 90, 80, 110, 151,  40}, 1800}
};
const KF SEQ_PUT_B[] = {
  {{130, 65, 104, 140,  40}, 2000},   // above zone B, holding the cube
  {{130, 42, 122, 100,  40}, 1500},   // descend
  {{130, 42, 122, 100, 125},  900},   // open gripper (release) -> cube = zone B
  {{130, 65, 104, 140, 125}, 1500},   // lift
  {{ 90, 79,  98, 162,  90}, 2000}    // back to home
};
const KF SEQ_PUT_A[] = {
  {{ 55, 69, 111, 138,  40}, 2000},
  {{ 55, 45, 129,  96,  40}, 1500},
  {{ 55, 45, 129,  96, 125},  900},   // release -> cube = zone A
  {{ 55, 69, 111, 138, 125}, 1500},
  {{ 90, 79,  98, 162,  90}, 2000}
};

// ---------------- state ----------------
Servo servos[5];
float cur[5];        // angles currently sent to the servos
float potF[5];       // filtered pot readings (0..1023)
float target[5];     // wanted angles (manual / remote)
float snap[5];       // pot angles when HOLD started
Mode  mode = M_MANUAL;
bool  alarmOn = false;

const KF* seq = nullptr;  uint8_t seqLen = 0, seqIdx = 0;
float seqStart[5];        unsigned long seqT0 = 0;
uint8_t cube = C_ZONE_A;       // where the cube is (the simulation starts with it in zone A)
uint8_t heldFrom = C_ZONE_A;   // zone the cube was picked from
uint8_t seqCubeNew = 255;      // cube state to apply when the grasp/release step finishes
unsigned long flashUntil = 0;  // red LED flash = command rejected

unsigned long lastTick = 0, lastTelem = 0, lastRemote = 0;
unsigned long lastBtn[3] = {0, 0, 0};
bool btnPrev[3] = {true, true, true};

char rx[48]; uint8_t rxLen = 0;

// ---------------- helpers ----------------
float potAngle(uint8_t i) { return potF[i] * 180.0 / 1023.0; }

// Floor / self-collision margin with forward kinematics (side view):
// > 0 = clear of the table, < 0 = a part of the arm would be under the table surface.
float poseMargin(const float* a) {
  float p1 = radians(a[1]);
  float p2 = p1 - radians(a[2] - E_OFF);
  float p3 = p2 - radians(a[3] - W_OFF);
  float zE = H0 + L1 * sin(p1);
  float zW = zE + L2 * sin(p2);
  float zT = zW + LT * sin(p3);
  float m = zE - 1.0;
  float m2 = zW - 1.0; if (m2 < m) m = m2;
  m2 = zT - 0.2;       if (m2 < m) m = m2;
  return m;
}

void writeServos() {
  for (uint8_t i = 0; i < 5; i++) servos[i].write((int)(cur[i] + 0.5));
}

// Move cur[] toward goal[] with a speed limit; joints that would hit the
// floor are blocked individually (so the other joints still move).
void slewTo(const float* goal, bool check) {
  alarmOn = false;
  float cand[5];
  for (uint8_t i = 0; i < 5; i++) cand[i] = cur[i];
  for (uint8_t j = 0; j < 5; j++) {
    float d = goal[j] - cand[j];
    if (d >  MAX_STEP) d =  MAX_STEP;
    if (d < -MAX_STEP) d = -MAX_STEP;
    float old = cand[j];
    float mBefore = check ? poseMargin(cand) : 0;
    cand[j] += d;
    if (check) {                          // block only moves that push the arm INTO the table
      float mAfter = poseMargin(cand);
      if (mAfter < 0 && mAfter < mBefore) { cand[j] = old; alarmOn = true; }
    }
  }
  for (uint8_t i = 0; i < 5; i++) cur[i] = cand[i];
}

void startSeq(const KF* s, uint8_t n, Mode m, uint8_t cubeNew = 255) {
  seq = s; seqLen = n; seqIdx = 0; mode = m; seqCubeNew = cubeNew;
  for (uint8_t i = 0; i < 5; i++) seqStart[i] = cur[i];
  seqT0 = millis();
}

void startHold() {
  mode = M_HOLD;
  for (uint8_t i = 0; i < 5; i++) snap[i] = potAngle(i);
}

void startHome() {
  homeSeq[0].a[4] = (cube == C_HELD) ? 40 : 90;      // keep holding the cube
  startSeq(homeSeq, 1, M_HOME);
}

void startPick() {
  if (cube == C_ZONE_A)      { heldFrom = C_ZONE_A; startSeq(SEQ_PICK_A, 5, M_PICK, C_HELD); }
  else if (cube == C_ZONE_B) { heldFrom = C_ZONE_B; startSeq(SEQ_PICK_B, 5, M_PICK, C_HELD); }
  else flashUntil = millis() + 600;                  // already holding / cube not in a zone
}

void startPut() {
  if (cube != C_HELD) { flashUntil = millis() + 600; return; }    // nothing to put
  if (heldFrom == C_ZONE_A) startSeq(SEQ_PUT_B, 5, M_PUT, C_ZONE_B);
  else                      startSeq(SEQ_PUT_A, 5, M_PUT, C_ZONE_A);
}

void runSequence() {
  const KF& k = seq[seqIdx];
  unsigned long el = millis() - seqT0;
  float t = (float)el / (float)k.ms;
  if (t >= 1.0) {
    for (uint8_t i = 0; i < 5; i++) { cur[i] = k.a[i]; seqStart[i] = cur[i]; }
    if (seqIdx == 2 && seqCubeNew != 255) cube = seqCubeNew;      // grasp / release done
    seqIdx++; seqT0 = millis();
    if (seqIdx >= seqLen) { startHold(); }
    return;
  }
  float e = t * t * (3.0 - 2.0 * t);               // smoothstep easing
  for (uint8_t i = 0; i < 5; i++) cur[i] = seqStart[i] + (k.a[i] - seqStart[i]) * e;
}

// ---------------- serial commands ----------------
void handleCommand(char* line) {
  if (!strcmp(line, "HOME"))        startHome();
  else if (!strcmp(line, "PICK"))   startPick();
  else if (!strcmp(line, "PUT"))    startPut();
  else if (!strcmp(line, "MANUAL")) { mode = M_MANUAL; }
  else if (!strncmp(line, "CUBE ", 5)) {                 // Python tells us where the cube really is
    int v = atoi(line + 5);
    if (v >= 0 && v <= 3 && mode != M_HOME && mode != M_PICK && mode != M_PUT) {
      if (v == C_HELD && cube <= C_ZONE_B) heldFrom = cube;
      cube = v;
    }
  }
  else if (!strncmp(line, "SET ", 4)) {
    char* p = line + 4;
    for (uint8_t i = 0; i < 5; i++) {
      target[i] = constrain(atoi(p), 0, 180);
      p = strchr(p, ',');
      if (!p && i < 4) return;               // malformed -> ignore
      if (p) p++;
    }
    if (mode != M_HOME && mode != M_PICK && mode != M_PUT) {
      mode = M_REMOTE; lastRemote = millis();
    }
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxLen) { rx[rxLen] = 0; handleCommand(rx); rxLen = 0; }
    } else if (rxLen < sizeof(rx) - 1) rx[rxLen++] = c;
  }
}

void readButtons() {
  const uint8_t pins[3] = {BTN_HOME, BTN_PICK, BTN_PUT};
  for (uint8_t i = 0; i < 3; i++) {
    bool now = digitalRead(pins[i]);
    if (!now && btnPrev[i] && millis() - lastBtn[i] > 250) {
      lastBtn[i] = millis();
      if (i == 0) startHome();
      if (i == 1) startPick();
      if (i == 2) startPut();
    }
    btnPrev[i] = now;
  }
}

void sendTelemetry() {
  for (uint8_t i = 0; i < 5; i++) { Serial.print((int)(cur[i] + 0.5)); Serial.print(','); }
  Serial.print((int)mode); Serial.print(',');
  Serial.print(alarmOn ? 1 : 0); Serial.print(',');
  Serial.println((int)cube);
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(9600);
  pinMode(BTN_HOME, INPUT_PULLUP);
  pinMode(BTN_PICK, INPUT_PULLUP);
  pinMode(BTN_PUT,  INPUT_PULLUP);
  pinMode(LED_ALARM, OUTPUT);
  pinMode(LED_AUTO,  OUTPUT);
  for (uint8_t i = 0; i < 5; i++) {
    potF[i] = analogRead(POT_PIN[i]);
    cur[i] = target[i] = potAngle(i);        // start where the pots are (no jump)
    servos[i].attach(SERVO_PIN[i]);
  }
  writeServos();
}

void loop() {
  readSerial();
  readButtons();

  unsigned long now = millis();
  if (now - lastTick >= TICK_MS) {
    lastTick = now;

    for (uint8_t i = 0; i < 5; i++)                         // EMA smoothing
      potF[i] += EMA_ALPHA * ((float)analogRead(POT_PIN[i]) - potF[i]);

    switch (mode) {
      case M_MANUAL:
        for (uint8_t i = 0; i < 5; i++) target[i] = potAngle(i);
        slewTo(target, true);
        break;
      case M_HOME: case M_PICK: case M_PUT:
        alarmOn = false;
        runSequence();
        break;
      case M_REMOTE:
        slewTo(target, true);
        if (now - lastRemote > REMOTE_TIMEOUT) mode = M_MANUAL;   // watchdog
        break;
      case M_HOLD:
        alarmOn = false;
        for (uint8_t i = 0; i < 5; i++)
          if (fabs(potAngle(i) - snap[i]) > TAKEOVER_DEG) { mode = M_MANUAL; break; }
        break;
    }
    writeServos();
    digitalWrite(LED_ALARM, alarmOn || (long)(flashUntil - now) > 0);
    digitalWrite(LED_AUTO, (mode == M_HOME || mode == M_PICK || mode == M_PUT));
  }

  if (now - lastTelem >= TELEM_MS) { lastTelem = now; sendTelemetry(); }
}