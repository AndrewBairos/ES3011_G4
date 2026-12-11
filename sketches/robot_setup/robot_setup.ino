
#include <Arduino.h>
#include <Wire.h>
#include <simplesmartmotor.h>

// ======================= ROBOT CONFIG - same block in all 3 sketches =======================
#define LEFT_ADDR  0x0A          // I2C address of LEFT motor  (robot_setup: scan, jog)
#define RIGHT_ADDR 0x0B          // I2C address of RIGHT motor
const int8_t LEFT_DIR  = +1;     // +1/-1 so a positive command rolls the robot FORWARD
const int8_t RIGHT_DIR = -1;
const float WHEEL_DIAM_MM = 70.00f;   // calibrate: robot_setup  d 1000  -> cald
const float TRACK_MM      = 92.00f;   // wheel centre-to-centre; calibrate: t 720 -> calt
const float RIGHT_TRIM    = 1.0000f;  // >1 if robot veers RIGHT on straights, <1 if LEFT
const float MAX_RPM       = 68.0f;    // ~75% of measured max (measured 91 / 96 rpm)
const float POS_KP = 10.0000f, POS_KI = 0.0000f, POS_KD = 0.0000f;   // position PID (Kd 0: Kd 0.4 made streamed targets crawl)
const float VEL_KP = 10.0000f, VEL_KI = 8.0000f, VEL_KD = 0.1000f;   // velocity PID (tuned: ~2% overshoot, <1 rpm error)
const float VEL_DIST_TRIM = 1.0000f;  // velocity demo only (robot_setup: vd -> calvd)
const float VEL_TURN_TRIM = 1.0000f;  // velocity demo only (robot_setup: vt -> calvt)
// ===========================================================================================

// Data types (declared before any function so Arduino prototypes compile)
struct Profile { float D, v, a, ta, tc, T; };
struct StepStats { float pk, fin, t10, t90; };

// Live copies of the config (changed by commands, printed by "cfg")
uint8_t addrL = LEFT_ADDR, addrR = RIGHT_ADDR;
int8_t dirL = LEFT_DIR, dirR = RIGHT_DIR;
float wheelD = WHEEL_DIAM_MM, track = TRACK_MM, rTrim = RIGHT_TRIM, maxRpm = MAX_RPM;
float pKp = POS_KP, pKi = POS_KI, pKd = POS_KD;
float vKp = VEL_KP, vKi = VEL_KI, vKd = VEL_KD;
float vDistTrim = VEL_DIST_TRIM, vTurnTrim = VEL_TURN_TRIM;

// Test-motion settings (same defaults as the demos)
float drvSpd = 300, drvAcc = 400, trnSpd = 150, trnAcc = 300;
const float KPOS = 4.0f, CREEP_RPM = 3.0f, SETTLE_TOL_DEG = 3.0f;
const uint16_t DT_MS = 20;

SimpleSmartMotor *mL = nullptr, *mR = nullptr;
bool okL = false, okR = false;

char lastTest = 0;    // 'd','t','D'(vd),'T'(vt)
float lastCmd = 0;    // commanded mm or deg of the last test

float mmPerDeg() { return PI * wheelD / 360.0f; }

// ---------- motion profile ----------
void makeProfile(Profile &p, float D, float v, float a) {
  p.D = D; p.a = a;
  if (D <= 0) { p.v = p.ta = p.tc = p.T = 0; return; }
  float ta = v / a;
  if (a * ta * ta > D) { ta = sqrt(D / a); v = a * ta; }
  p.v = v; p.ta = ta; p.tc = (D - a * ta * ta) / v; p.T = 2 * ta + p.tc;
}
float profPos(const Profile &p, float t) {
  if (t <= 0) return 0;
  if (t >= p.T) return p.D;
  if (t < p.ta) return 0.5f * p.a * t * t;
  if (t < p.ta + p.tc) return 0.5f * p.a * p.ta * p.ta + p.v * (t - p.ta);
  float td = p.T - t;
  return p.D - 0.5f * p.a * td * td;
}
float profVel(const Profile &p, float t) {
  if (t <= 0 || t >= p.T) return 0;
  if (t < p.ta) return p.a * t;
  if (t < p.ta + p.tc) return p.v;
  return p.a * (p.T - t);
}

// ---------- helpers ----------
void printHex(uint8_t a) { Serial.print(F("0x")); if (a < 16) Serial.print('0'); Serial.print(a, HEX); }
void waitTick(uint32_t &next) { next += DT_MS; while ((int32_t)(millis() - next) < 0) {} }
float fbL() { return dirL * mL->read_feedback(); }
float fbR() { return dirR * mR->read_feedback(); }
bool ready() {
  if (okL && okR) return true;
  Serial.println(F("! Both motors must respond first (scan / addr)"));
  return false;
}
void sendRpm(SimpleSmartMotor *m, int8_t dir, float rpm) {
  rpm = constrain(rpm, -maxRpm, maxRpm);
  if (rpm == 0.0f) rpm = 0.01f;  // avoid write_rpm(0) re-home mid-move
  m->write_rpm(dir * rpm);
}
void stopBoth() {           // stop, then hold position (quiet; a 0-rpm velocity hold can hunt)
  mL->write_rpm(0.0f); mR->write_rpm(0.0f);
  mL->write_angle(0); mR->write_angle(0);
}

void attachMotors() {
  delete mL; delete mR;
  mL = new SimpleSmartMotor(Wire, addrL);
  mR = new SimpleSmartMotor(Wire, addrR);
  okL = mL->begin(); okR = mR->begin();
  Serial.print(F("LEFT  ")); printHex(addrL); Serial.println(okL ? F(" OK") : F(" NOT FOUND"));
  Serial.print(F("RIGHT ")); printHex(addrR); Serial.println(okR ? F(" OK") : F(" NOT FOUND"));
}

void scan() {
  uint8_t n = 0;
  Serial.print(F("I2C devices:"));
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.print(' '); printHex(a); n++; }
  }
  Serial.println(n ? F("") : F(" none - check JST cables / power"));
}

void sendPosGains() { mL->tune_pos_pid(pKp, pKi, pKd); mR->tune_pos_pid(pKp, pKi, pKd); }
void sendVelGains() { mL->tune_vel_pid(vKp, vKi, vKd); mR->tune_vel_pid(vKp, vKi, vKd); }

// ---------- tests ----------
void jog(char side, float deg) {
  bool left = (side == 'L' || side == 'l');
  SimpleSmartMotor *m = left ? mL : mR;
  int8_t dir = left ? dirL : dirR;
  if (!(left ? okL : okR)) { Serial.println(F("! motor not found")); return; }
  m->home(); m->write_angle(0); delay(100);
  m->write_angle(dir * deg);
  delay(1500);
  Serial.print(F("Moved ")); Serial.print(dir * m->read_feedback(), 1); Serial.println(F(" deg."));
  Serial.println(left ? F("Did the LEFT wheel roll the robot FORWARD?") : F("Did the RIGHT wheel roll the robot FORWARD?"));
  Serial.println(F(" Wrong wheel -> swap:  addr <R> <L>.   Backward -> flip that wheel with dir."));
}

void maxTest() {
  if (!ready()) return;
  Serial.println(F("Full speed 2.5 s (wheels OFF the ground)..."));
  mL->write_rpm(dirL * 1000.0f); mR->write_rpm(dirR * 1000.0f);
  float sL = 0, sR = 0; int n = 0;
  for (int i = 0; i < 125; i++) {
    if (i >= 75) { sL += fbL(); sR += fbR(); n++; }
    delay(DT_MS);
  }
  stopBoth();
  sL /= n; sR /= n;
  Serial.print(F("Max rpm L/R: ")); Serial.print(sL, 1); Serial.print(F(" / ")); Serial.println(sR, 1);
  Serial.print(F("Suggested MAX_RPM: ")); Serial.println(0.75f * min(fabs(sL), fabs(sR)), 0);
}

void stepTrack(StepStats &s, float y, float target, float t) {
  float u = (target >= 0) ? y : -y, a = fabs(target);
  if (u > s.pk) s.pk = u;
  if (s.t10 < 0 && u >= 0.1f * a) s.t10 = t;
  if (s.t90 < 0 && u >= 0.9f * a) s.t90 = t;
  s.fin = u;
}
void stepReport(const __FlashStringHelper *name, StepStats &s, float target) {
  float a = fabs(target);
  Serial.print(name);
  Serial.print(F(" overshoot ")); Serial.print(100.0f * (s.pk - a) / a, 1);
  Serial.print(F(" %, rise ")); Serial.print((s.t90 >= 0 && s.t10 >= 0) ? s.t90 - s.t10 : -1, 3);
  Serial.print(F(" s, final err ")); Serial.println(a - s.fin, 2);
}

void posStep(float deg) {
  if (!ready() || deg == 0) return;
  mL->home(); mR->home(); mL->write_angle(0); mR->write_angle(0); delay(200);
  StepStats a = {-1e9, 0, -1, -1}, b = {-1e9, 0, -1, -1};
  uint32_t t0 = millis(), next = t0;
  mL->write_angle(dirL * deg); mR->write_angle(dirR * deg);
  for (int i = 0; i < 150; i++) {  // 3 s
    float t = (millis() - t0) * 1e-3f, yL = fbL(), yR = fbR();
    stepTrack(a, yL, deg, t); stepTrack(b, yR, deg, t);
    Serial.print(F("target:")); Serial.print(deg, 1);
    Serial.print(F(",L:")); Serial.print(yL, 1);
    Serial.print(F(",R:")); Serial.println(yR, 1);
    waitTick(next);
  }
  stepReport(F("L:"), a, deg); stepReport(F("R:"), b, deg);
  mL->home(); mR->home(); mL->write_angle(0); mR->write_angle(0);
}

void velStep(float rpm) {
  if (!ready() || rpm == 0) return;
  stopBoth(); delay(200);
  StepStats a = {-1e9, 0, -1, -1}, b = {-1e9, 0, -1, -1};
  float sL = 0, sR = 0; int n = 0;
  uint32_t t0 = millis(), next = t0;
  sendRpm(mL, dirL, rpm); sendRpm(mR, dirR, rpm);
  for (int i = 0; i < 150; i++) {  // 3 s
    float t = (millis() - t0) * 1e-3f, yL = fbL(), yR = fbR();
    stepTrack(a, yL, rpm, t); stepTrack(b, yR, rpm, t);
    if (i >= 100) { sL += yL; sR += yR; n++; }
    Serial.print(F("target:")); Serial.print(rpm, 1);
    Serial.print(F(",L:")); Serial.print(yL, 1);
    Serial.print(F(",R:")); Serial.println(yR, 1);
    waitTick(next);
  }
  stopBoth();
  a.fin = (rpm >= 0 ? 1 : -1) * sL / n; b.fin = (rpm >= 0 ? 1 : -1) * sR / n;  // use 1 s average
  stepReport(F("L:"), a, rpm); stepReport(F("R:"), b, rpm);
}

// Position-control move (same algorithm as demo_position). Returns after settling.
void movePos(float dLmm, float dRmm, float speed, float accel) {
  float k = mmPerDeg();
  float dL = dLmm / k, dR = dRmm * rTrim / k, D = max(fabs(dL), fabs(dR));
  Profile p; makeProfile(p, D, min(speed / k, maxRpm * 6.0f), accel / k);
  mL->home(); mR->home(); mL->write_angle(0); mR->write_angle(0); delay(100);
  uint32_t t0 = millis(), next = t0;
  for (;;) {
    float t = (millis() - t0) * 1e-3f, f = (D > 0) ? profPos(p, t) / D : 1.0f;
    mL->write_angle(dirL * dL * f); mR->write_angle(dirR * dR * f);
    if (t >= p.T) break;
    waitTick(next);
  }
  uint32_t ts = millis();
  while (millis() - ts < 1500 && (fabs(dL - fbL()) > SETTLE_TOL_DEG || fabs(dR - fbR()) > SETTLE_TOL_DEG)) delay(DT_MS);
  Serial.print(F("Done in ")); Serial.print((millis() - t0) * 1e-3f, 2);
  Serial.print(F(" s. Wheel error L/R [deg]: ")); Serial.print(dL - fbL(), 1);
  Serial.print(F(" / ")); Serial.println(dR - fbR(), 1);
}

// Velocity-control move (same algorithm as demo_velocity).
void moveVel(float dLmm, float dRmm, float speed, float accel, float trim) {
  float k = mmPerDeg();
  float dL = dLmm * trim / k, dR = dRmm * trim * rTrim / k, D = max(fabs(dL), fabs(dR));
  Profile p; makeProfile(p, D, min(speed / k, 0.85f * maxRpm * 6.0f), accel / k);
  stopBoth(); delay(100);
  float pL = 0, pR = 0, wL = 0, wR = 0, eL = 0, eR = 0;
  uint32_t t0 = millis(), last = t0, next = t0;
  for (;;) {
    uint32_t now = millis();
    float t = (now - t0) * 1e-3f, dt = (now - last) * 1e-3f; last = now;
    float rL = fbL(), rR = fbR();
    pL += 3.0f * (rL + wL) * dt; pR += 3.0f * (rR + wR) * dt; wL = rL; wR = rR;
    float f = (D > 0) ? profPos(p, t) / D : 1.0f, fv = (D > 0) ? profVel(p, t) / D : 0.0f;
    eL = dL * f - pL; eR = dR * f - pR;
    if (t >= p.T && fabs(eL) < SETTLE_TOL_DEG && fabs(eR) < SETTLE_TOL_DEG) break;
    if (t >= p.T + 1.0f) break;
    float cL = (dL * fv + KPOS * eL) / 6.0f, cR = (dR * fv + KPOS * eR) / 6.0f;
    if (t >= p.T) {
      if (fabs(eL) >= SETTLE_TOL_DEG && fabs(cL) < CREEP_RPM) cL = eL > 0 ? CREEP_RPM : -CREEP_RPM;
      if (fabs(eR) >= SETTLE_TOL_DEG && fabs(cR) < CREEP_RPM) cR = eR > 0 ? CREEP_RPM : -CREEP_RPM;
    }
    sendRpm(mL, dirL, cL); sendRpm(mR, dirR, cR);
    waitTick(next);
  }
  stopBoth();
  Serial.print(F("Done in ")); Serial.print((millis() - t0) * 1e-3f, 2);
  Serial.print(F(" s. Est. wheel error L/R [deg]: ")); Serial.print(eL, 1);
  Serial.print(F(" / ")); Serial.println(eR, 1);
}

void driveTest(float mm, bool vel) {
  if (!ready() || mm == 0) return;
  Serial.println(F("Driving in 2 s..."));
  delay(2000);
  if (vel) moveVel(mm, mm, drvSpd, drvAcc, vDistTrim); else movePos(mm, mm, drvSpd, drvAcc);
  lastTest = vel ? 'D' : 'd'; lastCmd = mm;
  Serial.println(vel ? F("Measure the distance, then: calvd <actual_mm>")
                     : F("Measure the distance, then: cald <actual_mm>"));
}

void turnTest(float deg, bool vel) {
  if (!ready() || deg == 0) return;
  Serial.println(F("Turning in 2 s..."));
  delay(2000);
  float arc = PI * track * deg / 360.0f;  // + = left (CCW)
  if (vel) moveVel(-arc, arc, trnSpd, trnAcc, vTurnTrim); else movePos(-arc, arc, trnSpd, trnAcc);
  lastTest = vel ? 'T' : 't'; lastCmd = deg;
  Serial.println(F("Measure how far the LEFT wheel stopped from its tape mark (mm), then type:"));
  Serial.println(F("  short <mm>   if it stopped BEFORE the mark  (did not turn far enough)"));
  Serial.println(F("  over <mm>    if it went PAST the mark       (turned too far)"));
  Serial.println(F("  short 0      if it stopped right on the mark"));
}

// Turn result measured at the wheel: each wheel travels pi*track/360 mm per robot degree.
void wheelTurnCal(float mm, bool over) {
  if (lastTest != 't' && lastTest != 'T') { Serial.println(F("! run t or vt first")); return; }
  float errDeg = fabs(mm) / (PI * track / 360.0f);
  float actual = fabs(lastCmd) + (over ? errDeg : -errDeg);
  Serial.print(F("Robot actually turned about ")); Serial.print(actual, 1); Serial.println(F(" deg"));
  calibrate(lastTest, actual);
  Serial.println(F("New values are active now - run the turn again to check."));
}

void calibrate(char kind, float actual) {
  if (lastTest != kind || actual <= 0) { Serial.println(F("! run the matching test first (d/t/vd/vt)")); return; }
  switch (kind) {
    case 'd': wheelD *= actual / lastCmd; break;           // went short -> wheel is smaller
    case 't': track *= fabs(lastCmd) / actual; break;      // turned short -> track is wider
    case 'D': vDistTrim *= lastCmd / actual; break;
    case 'T': vTurnTrim *= fabs(lastCmd) / actual; break;
  }
  printCfg();
}

void printCfg() {
  Serial.println(F("\n// ======================= ROBOT CONFIG - same block in all 3 sketches ======================="));
  Serial.print(F("#define LEFT_ADDR  ")); printHex(addrL); Serial.println(F("          // I2C address of LEFT motor  (robot_setup: scan, jog)"));
  Serial.print(F("#define RIGHT_ADDR ")); printHex(addrR); Serial.println(F("          // I2C address of RIGHT motor"));
  Serial.print(F("const int8_t LEFT_DIR  = ")); Serial.print(dirL > 0 ? F("+1") : F("-1")); Serial.println(F(";     // +1/-1 so a positive command rolls the robot FORWARD"));
  Serial.print(F("const int8_t RIGHT_DIR = ")); Serial.print(dirR > 0 ? F("+1") : F("-1")); Serial.println(';');
  Serial.print(F("const float WHEEL_DIAM_MM = ")); Serial.print(wheelD, 2); Serial.println(F("f;   // calibrate: robot_setup  d 1000  -> cald"));
  Serial.print(F("const float TRACK_MM      = ")); Serial.print(track, 2);  Serial.println(F("f;   // wheel centre-to-centre; calibrate: t 720 -> calt"));
  Serial.print(F("const float RIGHT_TRIM    = ")); Serial.print(rTrim, 4);  Serial.println(F("f;  // >1 if robot veers RIGHT on straights, <1 if LEFT"));
  Serial.print(F("const float MAX_RPM       = ")); Serial.print(maxRpm, 1); Serial.println(F("f;  // ~75% of measured max (robot_setup: max)"));
  Serial.print(F("const float POS_KP = ")); Serial.print(pKp, 4); Serial.print(F("f, POS_KI = ")); Serial.print(pKi, 4);
  Serial.print(F("f, POS_KD = ")); Serial.print(pKd, 4); Serial.println(F("f;   // position PID"));
  Serial.print(F("const float VEL_KP = ")); Serial.print(vKp, 4); Serial.print(F("f, VEL_KI = ")); Serial.print(vKi, 4);
  Serial.print(F("f, VEL_KD = ")); Serial.print(vKd, 4); Serial.println(F("f;   // velocity PID"));
  Serial.print(F("const float VEL_DIST_TRIM = ")); Serial.print(vDistTrim, 4); Serial.println(F("f;  // velocity demo only (robot_setup: vd -> calvd)"));
  Serial.print(F("const float VEL_TURN_TRIM = ")); Serial.print(vTurnTrim, 4); Serial.println(F("f;  // velocity demo only (robot_setup: vt -> calvt)"));
  Serial.println(F("// ===========================================================================================\n"));
}

void help() {
  Serial.println(F(
    "\n--- robot_setup commands (Serial Monitor 115200, 'Newline') ---\n"
    "scan                 list I2C addresses on the bus\n"
    "addr <L> <R>         set LEFT/RIGHT addresses, e.g. addr 0x0A 0x0B\n"
    "dir <L> <R>          set direction signs, e.g. dir 1 -1\n"
    "jog <L|R> [deg]      turn one wheel +deg (default 90) = should roll robot forward\n"
    "max                  measure full-speed rpm (WHEELS OFF GROUND)\n"
    "pg <kp> <ki> <kd>    send POSITION PID gains to both motors\n"
    "vg <kp> <ki> <kd>    send VELOCITY PID gains to both motors\n"
    "ps <deg>             position step test, 3 s (wheels off ground; Serial Plotter)\n"
    "vs <rpm>             velocity step test, 3 s (wheels off ground; Serial Plotter)\n"
    "d <mm>  / t <deg>    drive straight / turn in place (+ = left), position control\n"
    "vd <mm> / vt <deg>   same with velocity control\n"
    "short <mm> / over <mm>   after t or vt: how far the LEFT wheel stopped from its tape mark\n"
    "cald <mm> calt <deg> calvd <mm> calvt <deg>   enter what you measured after d/t/vd/vt\n"
    "wd <mm> tw <mm> trim <x> maxrpm <rpm>         set wheel diam / track / right trim / max rpm\n"
    "spd <mm/s> <mm/s2>   drive speed and accel for d/vd tests\n"
    "cfg                  print CONFIG block to paste into all 3 sketches\n"));
}

// ---------- command parser ----------
#define IS(s) (strcmp_P(cmd, PSTR(s)) == 0)

void handle(char *line) {
  char *cmd = strtok(line, " ,\t");
  if (!cmd) return;
  char *s1 = strtok(NULL, " ,\t"), *s2 = strtok(NULL, " ,\t"), *s3 = strtok(NULL, " ,\t");
  float a1 = s1 ? atof(s1) : 0, a2 = s2 ? atof(s2) : 0, a3 = s3 ? atof(s3) : 0;

  if (IS("help") || IS("?")) help();
  else if (IS("scan")) scan();
  else if (IS("addr") && s2) { addrL = strtol(s1, NULL, 0); addrR = strtol(s2, NULL, 0); attachMotors(); }
  else if (IS("dir") && s2) { dirL = a1 < 0 ? -1 : 1; dirR = a2 < 0 ? -1 : 1; Serial.println(F("ok")); }
  else if (IS("jog") && s1) jog(s1[0], s2 ? a2 : 90.0f);
  else if (IS("max")) maxTest();
  else if (IS("pg") && s3) { if (ready()) { pKp = a1; pKi = a2; pKd = a3; sendPosGains(); Serial.println(F("position gains sent")); } }
  else if (IS("vg") && s3) { if (ready()) { vKp = a1; vKi = a2; vKd = a3; stopBoth(); sendVelGains(); Serial.println(F("velocity gains sent")); } }
  else if (IS("ps") && s1) posStep(a1);
  else if (IS("vs") && s1) velStep(a1);
  else if (IS("d") && s1) driveTest(a1, false);
  else if (IS("t")) turnTest(s1 ? a1 : 360.0f, false);
  else if (IS("vd") && s1) driveTest(a1, true);
  else if (IS("vt")) turnTest(s1 ? a1 : 360.0f, true);
  else if (IS("short") && s1) wheelTurnCal(a1, false);
  else if (IS("over") && s1) wheelTurnCal(a1, true);
  else if (IS("cald") && s1) calibrate('d', a1);
  else if (IS("calt") && s1) calibrate('t', a1);
  else if (IS("calvd") && s1) calibrate('D', a1);
  else if (IS("calvt") && s1) calibrate('T', a1);
  else if (IS("wd") && s1) { wheelD = a1; Serial.println(F("ok")); }
  else if (IS("tw") && s1) { track = a1; Serial.println(F("ok")); }
  else if (IS("trim") && s1) { rTrim = a1; Serial.println(F("ok")); }
  else if (IS("maxrpm") && s1) { maxRpm = a1; Serial.println(F("ok")); }
  else if (IS("spd") && s2) { drvSpd = a1; drvAcc = a2; Serial.println(F("ok")); }
  else if (IS("cfg")) printCfg();
  else Serial.println(F("? unknown command or missing numbers - type help"));
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(3000, true);
  Serial.println(F("\n== robot_setup =="));
  scan();
  attachMotors();
  if (okL && okR) {
    Serial.println(F("Sending config gains to motors (4 s)..."));
    stopBoth(); sendPosGains(); sendVelGains();
    mL->home(); mR->home(); mL->write_angle(0); mR->write_angle(0);
  }
  help();
}

char buf[64];
uint8_t len = 0;

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (len) { buf[len] = 0; Serial.print(F("> ")); Serial.println(buf); handle(buf); len = 0; }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}
