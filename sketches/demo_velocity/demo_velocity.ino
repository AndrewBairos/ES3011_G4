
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

// ----------------------------- run settings -----------------------------
const uint8_t RUN_MODE  = 1;        // 0 = FULL DEMO, 1 = drive 1 m and stop, 2 = one full 360 spin (turn test)
const float LEG_MM      = 1000.0f;  // straight leg length
const float TURN_DEG    = 180.0f;   // + = turn left (CCW), - = turn right
const float DRIVE_SPEED = 300.0f;   // cruise speed [mm/s]
const float DRIVE_ACCEL = 400.0f;   // [mm/s^2] lower if blocks wobble
const float TURN_SPEED  = 150.0f;   // wheel speed during the turn [mm/s]
const float TURN_ACCEL  = 300.0f;   // [mm/s^2]
const float KPOS        = 4.0f;     // outer position loop [1/s]; raise if it stops short, lower if it oscillates
const float CREEP_RPM   = 3.0f;     // minimum speed while finishing a move
const uint16_t START_DELAY_MS = 3000;  // countdown after reset
const uint16_t PAUSE_MS       = 500;   // full stop between moves
const float    SETTLE_TOL_DEG = 3.0f;  // wheel angle tolerance to end a move (~1.8 mm)
const uint16_t SETTLE_MAX_MS  = 1000;  // max extra time to finish a move
const bool     WRITE_GAINS    = true;  // send PID gains at startup (~1 s per motor)
const bool     PLOT           = true;  // stream data for Serial Plotter
const uint16_t DT_MS          = 20;    // control period
// -------------------------------------------------------------------------

SimpleSmartMotor L(Wire, LEFT_ADDR), R(Wire, RIGHT_ADDR);
const float MM_PER_DEG = PI * WHEEL_DIAM_MM / 360.0f;
float lastErrL = 0, lastErrR = 0;

// ---------- trapezoidal motion profile ----------
struct Profile { float D, v, a, ta, tc, T; };

void makeProfile(Profile &p, float D, float v, float a) {
  p.D = D; p.a = a;
  if (D <= 0) { p.v = p.ta = p.tc = p.T = 0; return; }
  float ta = v / a;
  if (a * ta * ta > D) { ta = sqrt(D / a); v = a * ta; }  // too short to reach v: triangle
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

// ---------- motor helpers (+ = forward for both wheels) ----------
// write_rpm(0) also re-homes the motor, so mid-move zeros are sent as 0.01 rpm
// (rounds to a 0 target without the re-home). stopBoth() sends the real 0.
void sendRpm(SimpleSmartMotor &m, int8_t dir, float rpm) {
  rpm = constrain(rpm, -MAX_RPM, MAX_RPM);
  if (rpm == 0.0f) rpm = 0.01f;
  m.write_rpm(dir * rpm);
}
void stopBoth() {           // stop, then hold position (quiet; a 0-rpm velocity hold can hunt)
  L.write_rpm(0.0f); R.write_rpm(0.0f);
  L.write_angle(0); R.write_angle(0);
}

void waitTick(uint32_t &next) {
  next += DT_MS;
  while ((int32_t)(millis() - next) < 0) {}
}

float creep(float cmd, float err) {  // keep a small minimum speed until inside tolerance
  if (fabs(err) < SETTLE_TOL_DEG) return cmd;
  if (fabs(cmd) < CREEP_RPM) return (err > 0) ? CREEP_RPM : -CREEP_RPM;
  return cmd;
}

// Move left/right wheels by dLmm/dRmm (+ = forward) using velocity commands.
void move(float dLmm, float dRmm, float speed, float accel, float trim) {
  float dL = dLmm * trim / MM_PER_DEG;
  float dR = dRmm * trim * RIGHT_TRIM / MM_PER_DEG;
  float D = max(fabs(dL), fabs(dR));
  float vmax = min(speed / MM_PER_DEG, 0.85f * MAX_RPM * 6.0f);  // leave room for correction
  Profile p; makeProfile(p, D, vmax, accel / MM_PER_DEG);

  float pL = 0, pR = 0;      // wheel angle travelled [deg], integrated from measured rpm
  float wL = 0, wR = 0;      // previous rpm samples
  float eL = 0, eR = 0;
  uint32_t t0 = millis(), last = t0, next = t0;
  for (;;) {
    uint32_t now = millis();
    float t = (now - t0) * 1e-3f, dt = (now - last) * 1e-3f;
    last = now;

    float rL = LEFT_DIR * L.read_feedback();   // measured rpm
    float rR = RIGHT_DIR * R.read_feedback();
    pL += 3.0f * (rL + wL) * dt;               // trapezoid rule; rpm*6 = deg/s
    pR += 3.0f * (rR + wR) * dt;
    wL = rL; wR = rR;

    float f  = (D > 0) ? profPos(p, t) / D : 1.0f;
    float fv = (D > 0) ? profVel(p, t) / D : 0.0f;
    eL = dL * f - pL;
    eR = dR * f - pR;

    bool done = fabs(eL) < SETTLE_TOL_DEG && fabs(eR) < SETTLE_TOL_DEG;
    if (t >= p.T && done) break;
    if (t >= p.T + SETTLE_MAX_MS * 1e-3f) break;

    float cL = (dL * fv + KPOS * eL) / 6.0f;   // deg/s -> rpm
    float cR = (dR * fv + KPOS * eR) / 6.0f;
    if (t >= p.T) { cL = creep(cL, eL); cR = creep(cR, eR); }
    sendRpm(L, LEFT_DIR, cL);
    sendRpm(R, RIGHT_DIR, cR);

    if (PLOT) {
      Serial.print(F("refL:")); Serial.print(dL * f, 1);
      Serial.print(F(",L:"));   Serial.print(pL, 1);
      Serial.print(F(",refR:")); Serial.print(dR * f, 1);
      Serial.print(F(",R:"));   Serial.println(pR, 1);
    }
    waitTick(next);
  }
  stopBoth();
  lastErrL = eL; lastErrR = eR;
}

void fail(const __FlashStringHelper *msg) {
  Serial.println(msg);
  pinMode(LED_BUILTIN, OUTPUT);
  for (;;) { digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); delay(80); }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(3000, true);  // never hang on a bad I2C bus

  Serial.println(F("\n== demo_velocity =="));
  if (!L.begin()) fail(F("LEFT motor not found - check cable / LEFT_ADDR"));
  if (!R.begin()) fail(F("RIGHT motor not found - check cable / RIGHT_ADDR"));
  Serial.print(F("RUN_MODE = ")); Serial.println(RUN_MODE == 0 ? F("0  (FULL DEMO)") :
                                                  RUN_MODE == 1 ? F("1  (drive 1 m and stop)") : F("2  (one 360 spin)"));

  stopBoth();
  if (WRITE_GAINS) {
    L.tune_vel_pid(VEL_KP, VEL_KI, VEL_KD);
    R.tune_vel_pid(VEL_KP, VEL_KI, VEL_KD);
  }
  stopBoth();

  float turnDeg = (RUN_MODE == 2) ? 360.0f : fabs(TURN_DEG);   // turn test = one full spin
  float turnArc = PI * TRACK_MM * turnDeg / 360.0f;            // each wheel's arc [mm]
  Serial.print(F("Cruise rpm: ")); Serial.println(DRIVE_SPEED / MM_PER_DEG / 6.0f, 1);

  for (uint16_t t = 0; t < START_DELAY_MS; t += 250) {  // countdown
    digitalWrite(LED_BUILTIN, (t / 250) & 1);
    delay(250);
  }
  digitalWrite(LED_BUILTIN, HIGH);
  uint32_t tStart = millis();

  if (RUN_MODE != 2) move(LEG_MM, LEG_MM, DRIVE_SPEED, DRIVE_ACCEL, VEL_DIST_TRIM);  // 1) 1 m out
  uint32_t tMid = millis();
  if (RUN_MODE != 1) {                                                // 2) 180 deg
    if (RUN_MODE == 0) delay(PAUSE_MS);
    float s = (TURN_DEG >= 0) ? 1.0f : -1.0f;
    move(-s * turnArc, s * turnArc, TURN_SPEED, TURN_ACCEL, VEL_TURN_TRIM);
  }
  if (RUN_MODE == 0) {                                                // 3) 1 m back
    delay(PAUSE_MS);
    move(LEG_MM, LEG_MM, DRIVE_SPEED, DRIVE_ACCEL, VEL_DIST_TRIM);
  }

  uint32_t tEnd = millis();
  digitalWrite(LED_BUILTIN, LOW);
  Serial.println(F("== done =="));
  Serial.print(F("Time to midpoint [s]: ")); Serial.println((tMid - tStart) * 1e-3f, 2);
  Serial.print(F("Total time [s]: ")); Serial.println((tEnd - tStart) * 1e-3f, 2);
  Serial.print(F("Last move error L/R [deg]: "));
  Serial.print(lastErrL, 1); Serial.print(F(" / ")); Serial.println(lastErrR, 1);
}

void loop() {}
