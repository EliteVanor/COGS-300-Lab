// Tournament sketch: white tape line follower, left wall follower, then object detection.
//
// ORDER
//   line  ->  wall following  ->  object mode (terminal: it never goes back)
//
// WALL MODE
//   Holds TARGET_CM from the left wall, wheel speed set by encoders.
//   FOLLOW : PD on side distance. Too far from wall -> right wheel faster (steer left).
//   SEARCH : left wall gone -> arc left until it is found again.
//   TURN_L : front blocked and no wall on the left -> pivot left.
//   TURN_R : front blocked and wall on the left    -> pivot right.
//            The direction is decided once, when the turn starts.
//
// LINE MODE
//   Entered as soon as any IR sensor sees tape (and the left wall is not seen). Line following has priority.
//   TRACK  : steer from the 3 sensors. Middle only = straight, middle+side = soft, side only = hard.
//   lost after a side sensor saw it -> pivot toward that side until the line comes back.
//   lost while centered -> creep straight a few ticks, then pivot toward the side the line was last seen on.
//   Left wall seen -> WALL MODE immediately. Nothing found after both sweeps -> back to WALL MODE.
//
// OBJECT MODE (new)
//   Timer: starts the first time the left wall is seen (wall following begins), runs OBJ_TIMER_MS.
//   After the timer, the first time all 3 IR sensors see tape (the arena entrance) -> object mode.
//   Then:  drive OBJ_ENTRY_TICKS straight (tape ignored)  ->  SCAN  ->  PICK  ->  TURN  ->  BUMP  -> stop.
//   SCAN : stop, sweep the servo 90 deg left to 90 deg right, read the front ultrasonic every STEP_DEG.
//   PICK : readings close in distance form one object, width from the angle it covers. The widest wins.
//          No zone filter yet: walls and anything else in range count (set OBJ_MAX_WIDTH_CM to skip walls).
//   TURN : pivot toward the middle of the target.
//   BUMP : drive straight. Contact = front reading under BUMP_CM (or no echo right after a close one).
//          Push PUSH_TICKS more, then stop for good.
//   Nothing in range -> drive straight NO_OBJECT_REVS wheel turns, scan again.
//   Tape while driving -> stop, pivot TAPE_TURN_DEG away, scan again. Tape counts only after the sensors have
//   been off it once during that drive.
//
// Servo: signal on A5, 0 deg = left, 90 = ahead, 180 = right. Software pulse (no Servo library), so Timer1 and
// PWM on pins 9 and 10 stay free. Pulses go out in object mode every control loop.
// Wheels never reverse. Speeds are in encoder ticks per second. Each wheel is feedforward + PI.

// ---------- Motor pins ----------
const int L_IN1 = 3, L_IN2 = 2, ENA = 9;    // left motor (A)
const int R_IN1 = 5, R_IN2 = 4, ENB = 10;   // right motor (B)

// ---------- Ultrasonic pins ----------
const int TRIG_SIDE = 6,  ECHO_SIDE = 7;
const int TRIG_FRONT = 13, ECHO_FRONT = 12;

// ---------- Servo (carries the front ultrasonic) ----------
const int SERVO_PIN = A5;

// ---------- Encoders (D0 output of each module) ----------
const int ENC_L_PIN = A1;
const int ENC_R_PIN = A0;
#define ENC_L_BIT PC1
#define ENC_R_BIT PC0
const unsigned long ENC_MIN_PERIOD_US = 200;     // closer ticks are noise
const unsigned long ENC_STALL_US      = 300000;  // no tick for this long = stopped

// ---------- Line sensors (D0 output of each IR module) ----------
const int IR_L_PIN = A2;
const int IR_M_PIN = A3;
const int IR_R_PIN = A4;
#define IR_L_BIT PC2
#define IR_M_BIT PC3
#define IR_R_BIT PC4
const uint8_t IR_MASK = _BV(IR_L_BIT) | _BV(IR_M_BIT) | _BV(IR_R_BIT);
const bool IR_TAPE_LOW = true;   // most TCRT5000 boards pull D0 LOW over white. Flip if yours are inverted.

// ---------- Wheel speed control ----------
const float MAX_TPS    = 80.0;          // right wheel speed at PWM 255. Measure it, then set it.
const float LEFT_SCALE = 215.0 / 255.0;  // left feedforward scale (motor A is stronger)
const float KP_W       = 1.5;            // PWM per tick/s of error
const float KI_W       = 4.0;            // PWM per second per tick/s of error
const float INTEG_MAX  = 100.0;          // cap on integral, in PWM
const int   PWM_MIN    = 70;             // PWM where a wheel just starts to turn

// ---------- Speeds (ticks per second). Keep CRUISE_TPS well under MAX_TPS. ----------
const float CRUISE_TPS = 50.0;           // front clear
const float MIN_TPS    = 30.0;           // front close
const float TURN_TPS   = 45.0;           // outer wheel while turning
const float TURN_INNER_FRAC  = 0;      // inner wheel during turn, 0 = pivot
const float SEARCH_INNER_FRAC = 0;     // left wheel while searching, fraction of speed

// ===================================================================================================
// ====================================== Tuning space ===============================================
// ===================================================================================================
// ---------- Wall following ----------
const float TARGET_CM   = 10.0;
const float DEADBAND_CM = 0.3;
const float ERR_MAX_CM  = 15.0;           // cap on position error, stops steep dives at the wall
const float KP          = 4.0;           // tick/s of steering per cm of error
const float KD          = 2.0;           // tick/s of steering per cm/s of drift
const float STEER_MAX   = 40.0;          // tick/s
const float WALL_MAX_CM = 50.0;          // side reading beyond this = no wall
const int   LOST_LOOPS  = 1;             // bad side readings in a row before the wall is lost

// ---------- Front ----------
const float FRONT_TURN_CM  = 20.0;       // closer than this -> turn
const float FRONT_CLEAR_CM = 30.0;       // must read above this to leave the turn
const float SLOW_START_CM  = 80.0;       // start slowing here

// ---------- Sensor timeouts ----------
const unsigned long SIDE_TIMEOUT_US  = 3500;   // about 60 cm
const unsigned long FRONT_TIMEOUT_US = 9000;   // about 150 cm

// ---------- Line following ----------
const float LINE_TPS        = 40.0;      // base speed, line under the middle sensor
const float LINE_EDGE_TPS   = 35.0;      // base speed when the line is off center
const float LINE_STEER_HALF = 0.8;       // middle + side: steer as a fraction of base speed
const float LINE_STEER_SIDE = 0.9;       // side only: steer as a fraction of base speed
const float LINE_PIVOT_TPS  = 35.0;      // outer wheel while pivoting to find the line (inner stopped)
const unsigned long LINE_PERIOD_US = 8000;   // control period in line mode
const int   LINE_ENTER_LOOPS = 2;        // wall loops in a row with tape before switching to line mode
const unsigned long LINE_CREEP_TICKS = 3;    // straight distance after losing a centered line
const float TICKS_PER_90    = 30.0;      // outer-wheel ticks for a 90 degree pivot. Measure it.
const float SEARCH1_DEG     = 220.0;     // first sweep, toward the side the line was last seen
const float SEARCH2_DEG     = 400.0;     // second sweep, the other way
const float LINE_SLOW       = 0.6;       // all line-mode speeds are multiplied by this
const int   LINE_TO_WALL_LOOPS = 2;      // side wall seen this many line loops in a row -> wall mode

// ---------- Switch from wall following to object mode ----------
const unsigned long OBJ_TIMER_MS = 17000;  // wall following lasts about 17 to 22 s. Timer starts when the wall is first seen.
const long  OBJ_ENTRY_TICKS = 20;          // straight drive after the 3 IR sensors see tape, then scan

// ---------- Object mode: servo and scan ----------
const int   SERVO_MIN_US    = 500;       // pulse for 0 deg (left). Swap with MAX if the sensor moves the wrong way.
const int   SERVO_MAX_US    = 2400;      // pulse for 180 deg (right)
const float SERVO_RANGE_DEG = 90.0;      // sweep +- this around ahead
const float STEP_DEG        = 5.0;       // angle between readings
const unsigned long SETTLE_MS = 60;      // wait after each servo move
const unsigned long SONAR_TIMEOUT_US = 5500;   // about 90 cm
const float MAX_RANGE_CM    = 80.0;      // farther than this = nothing there
const float MIN_VALID_CM    = 3.0;       // closer than this is not trusted

// ---------- Object mode: picking ----------
const float JUMP_CM         = 8.0;       // distance step between neighbours that still counts as one object
const float CONE_DEG        = 15.0;      // beam width, removed from the angle an object covers. Measure it.
const float OBJ_MIN_WIDTH_CM = 0.0;      // ignore anything narrower
const float OBJ_MAX_WIDTH_CM = 999.0;    // ignore anything wider (set about 40 to skip walls)

// ---------- Object mode: driving ----------
const float TURN_MIN_DEG    = 4.0;       // smaller aim error: skip the pivot
const float PIVOT_TPS       = 35.0;      // outer wheel speed while pivoting (inner stopped)
const float APPROACH_TPS    = 40.0;      // speed towards the object and for the entry drive
const float SEARCH_TPS      = 40.0;      // speed for the straight run when nothing is found
const float TICKS_PER_CM    = 1.4;       // straight travel: 10 ticks = 7 cm on the car
const float WHEEL_REV_TICKS = 20.0;      // ticks per wheel turn (encoder slots). Measure it.
const float NO_OBJECT_REVS  = 1.5;       // straight run when the scan finds nothing
const float APPROACH_MARGIN_CM = 20.0;   // give up (scan again) after the distance + this
const float BUMP_CM         = 6.0;       // front reading under this = touching
const float CLOSE_NOECHO_CM = 12.0;      // no echo right after a reading under this = blind zone = touching
const int   BUMP_CONFIRM    = 2;         // contact readings in a row
const long  PUSH_TICKS      = 15;        // push after contact
const float TAPE_TURN_DEG   = 120.0;     // pivot away from tape
const unsigned long OBJ_LOOP_US = 20000; // control period in object mode
const unsigned long PIVOT_TIMEOUT_MS = 4000;
const unsigned long DRIVE_TIMEOUT_MS = 8000;   // safety: a straight drive never lasts longer
const bool  OBJ_DEBUG       = true;      // print a drive log in object mode
const bool  OBJ_TEST_START  = false;     // true: skip line and wall, go to object mode at power on (bench test)
// ===================================================================================================
// ===================================================================================================

// ---------- State ----------
enum State { FOLLOW, TURN_L, TURN_R };
State state = FOLLOW;

float sideF = 0, prevSide = 0, dFilt = 0;
bool  haveSide = false;
int   missCount = LOST_LOOPS;     // start as "no wall" until one is seen

float lastFront = 999;
int   frontMisses = 0;

unsigned long loopUs = 0;
int printCount = 0;

// ---------- Line state ----------
enum LineState { LT_TRACK, LT_CREEP, LT_SEARCH };
bool lineMode = false;
LineState lineState = LT_TRACK;
float lastPos = 0;                // +1 line far left ... -1 line far right
int   lastSide = 1;               // side the line was last seen on: +1 left, -1 right
int   searchDir = 1;              // +1 pivot left, -1 pivot right
int   searchPhase = 1;
unsigned long markTicks = 0;
int   enterCount = 0;
int   wallCount = 0;              // line mode: side wall readings in a row

// ---------- Object-mode state ----------
bool objMode = false;
bool objEntry = false;            // true until the entry drive is done
bool objDone = false;
bool wallTimerOn = false;
unsigned long wallStartMs = 0;

// ---------- Encoder state (ISR writes, loop reads with interrupts off) ----------
volatile unsigned long lastTickL = 0, lastTickR = 0;
volatile unsigned long periodL = 0, periodR = 0;
volatile unsigned long ticksL = 0, ticksR = 0;
volatile uint8_t prevPinC = 0;
volatile uint8_t irLatch = 0;     // IR bits that saw tape since the last readIR()

float measTps[2] = {0, 0};   // 0 = left, 1 = right
float integ[2]   = {0, 0};

ISR(PCINT1_vect) {
  uint8_t pins = PINC;
  uint8_t changed = pins ^ prevPinC;
  prevPinC = pins;
  unsigned long now = micros();

  if ((changed & _BV(ENC_L_BIT)) && (pins & _BV(ENC_L_BIT))) {
    unsigned long p = now - lastTickL;
    if (p > ENC_MIN_PERIOD_US) { periodL = p; lastTickL = now; ticksL++; }
  }
  if ((changed & _BV(ENC_R_BIT)) && (pins & _BV(ENC_R_BIT))) {
    unsigned long p = now - lastTickR;
    if (p > ENC_MIN_PERIOD_US) { periodR = p; lastTickR = now; ticksR++; }
  }

  // Remember any tape seen, so a short crossing is never missed between loops.
  irLatch |= (uint8_t)((IR_TAPE_LOW ? ~pins : pins) & IR_MASK);
}

// Speed from the time between the last two ticks. Stays accurate at low speed.
float wheelTps(bool left) {
  unsigned long last, per;
  noInterrupts();
  if (left) { last = lastTickL; per = periodL; }
  else      { last = lastTickR; per = periodR; }
  interrupts();

  unsigned long since = micros() - last;
  if (since > ENC_STALL_US || per == 0) return 0;
  return 1000000.0 / max(per, since);    // an overdue tick means the wheel is slowing
}

unsigned long ticksOf(bool left) {
  noInterrupts();
  unsigned long t = left ? ticksL : ticksR;
  interrupts();
  return t;
}

unsigned long avgTicks() { return (ticksOf(true) + ticksOf(false)) / 2; }

// Tape bits seen since the last call, plus what is under the sensors right now.
uint8_t readIR() {
  noInterrupts();
  uint8_t seen = irLatch;
  irLatch = 0;
  interrupts();
  uint8_t pins = PINC;
  seen |= (uint8_t)((IR_TAPE_LOW ? ~pins : pins) & IR_MASK);
  return seen;
}

// ---------- Motors ----------
// pwm > 0 forward, pwm < 0 reverse, 0 = off.
void setMotor(int in1, int in2, int en, int pwm) {
  digitalWrite(in1, pwm > 0 ? HIGH : LOW);
  digitalWrite(in2, pwm < 0 ? HIGH : LOW);
  analogWrite(en, abs(pwm));
}

// PWM for wheel i (0 left, 1 right) to hit targetTps. A negative target reverses the wheel.
// The encoder cannot tell direction, so measTps is always a positive speed.
int lastDir[2] = {0, 0};
int wheelPwm(int i, float targetTps, float dt) {
  int dir = targetTps > 0 ? 1 : targetTps < 0 ? -1 : 0;
  if (dir != lastDir[i]) integ[i] = 0;        // stopped or changed direction: fresh integrator
  lastDir[i] = dir;
  if (dir == 0) return 0;
  targetTps = fabs(targetTps);

  float err = targetTps - measTps[i];
  integ[i] = constrain(integ[i] + KI_W * err * dt, -INTEG_MAX, INTEG_MAX);

  float ff = 255.0 * targetTps / MAX_TPS;
  if (i == 0) ff *= LEFT_SCALE;

  float pwm = ff + KP_W * err + integ[i];
  return dir * constrain((int)pwm, PWM_MIN, 255);
}

void drive(float leftTps, float rightTps, float dt) {
  measTps[0] = 0.5 * measTps[0] + 0.5 * wheelTps(true);
  measTps[1] = 0.5 * measTps[1] + 0.5 * wheelTps(false);
  setMotor(L_IN1, L_IN2, ENA, wheelPwm(0, leftTps, dt));
  setMotor(R_IN1, R_IN2, ENB, wheelPwm(1, rightTps, dt));
}

void stopMotors() {
  setMotor(L_IN1, L_IN2, ENA, 0);
  setMotor(R_IN1, R_IN2, ENB, 0);
  lastDir[0] = lastDir[1] = 0;
  integ[0] = integ[1] = 0;
}

// ---------- Ultrasonic ----------
// Distance in cm, or -1 if no echo.
float readCm(int trig, int echo, unsigned long timeoutUs) {
  digitalWrite(trig, LOW);  delayMicroseconds(5);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  long d = pulseIn(echo, HIGH, timeoutUs);
  if (d == 0) return -1;
  return d * 0.0343 / 2.0;
}

// ---------- Servo ----------
float servoDeg = 90;      // servo angle: 0 left, 90 ahead, 180 right

void servoPulse() {
  long us = SERVO_MIN_US + (long)((SERVO_MAX_US - SERVO_MIN_US) * servoDeg / 180.0);
  digitalWrite(SERVO_PIN, HIGH);
  delayMicroseconds((unsigned int)us);
  digitalWrite(SERVO_PIN, LOW);
}

void holdServo(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) { servoPulse(); delay(18); }
}

// ---------- Line mode ----------
void enterLineMode() {
  lineMode = true;
  lineState = LT_TRACK;
  lastPos = 0;
  enterCount = 0;
  wallCount = 0;
}

// Back to the wall follower with fresh state.
// wallSeen = true when we are leaving because the left wall showed up.
void exitLineMode(bool wallSeen) {
  lineMode = false;
  state = FOLLOW;
  haveSide = false;
  dFilt = 0;
  missCount = wallSeen ? 0 : LOST_LOOPS;
  lastFront = 999;
  frontMisses = 0;
}

// Pivot on the inner wheel. Rotation is measured on the outer wheel.
void startSearch(int dir, int phase) {
  searchDir = dir;
  searchPhase = phase;
  markTicks = ticksOf(dir < 0);          // pivot left -> right wheel is outer
  lineState = LT_SEARCH;
}

void lineStep(uint8_t ir, float dt) {
  bool L = ir & _BV(IR_L_BIT);
  bool M = ir & _BV(IR_M_BIT);
  bool R = ir & _BV(IR_R_BIT);
  float tl = 0, tr = 0;

  // Left wall showed up -> wall following takes over right away.
  float sideRaw = readCm(TRIG_SIDE, ECHO_SIDE, SIDE_TIMEOUT_US);
  wallCount = (sideRaw >= 0 && sideRaw < WALL_MAX_CM) ? wallCount + 1 : 0;
  if (wallCount >= LINE_TO_WALL_LOOPS) { exitLineMode(true); return; }

  if (L || M || R) {
    // Where the line is: + = left of center.
    float pos = 0;
    if (L && !R)      pos = M ? 0.5 : 1.0;
    else if (R && !L) pos = M ? -0.5 : -1.0;
    if (pos > 0) lastSide = 1; else if (pos < 0) lastSide = -1;
    lastPos = pos;
    lineState = LT_TRACK;

    float base = (pos == 0) ? LINE_TPS : LINE_EDGE_TPS;
    float k = (fabs(pos) > 0.75) ? LINE_STEER_SIDE : (fabs(pos) > 0.25) ? LINE_STEER_HALF : 0.0;
    float steer = (pos > 0 ? 1.0 : -1.0) * k * base;     // + = steer left
    tl = (base - steer) * LINE_SLOW;
    tr = (base + steer) * LINE_SLOW;
  } else {
    if (lineState == LT_TRACK) {
      if (lastPos != 0) {
        startSearch(lastPos > 0 ? 1 : -1, 1);  // it slid off one side: corner, turn that way
      } else {
        lineState = LT_CREEP;                   // probably sitting in the gap between sensors
        markTicks = (ticksOf(true) + ticksOf(false)) / 2;
      }
    }

    if (lineState == LT_CREEP) {
      if ((ticksOf(true) + ticksOf(false)) / 2 - markTicks >= LINE_CREEP_TICKS) startSearch(lastSide, 1);
      else { tl = LINE_EDGE_TPS * LINE_SLOW; tr = LINE_EDGE_TPS * LINE_SLOW; }
    }

    if (lineState == LT_SEARCH) {
      float deg = (ticksOf(searchDir < 0) - markTicks) * 90.0 / TICKS_PER_90;
      if (deg >= (searchPhase == 1 ? SEARCH1_DEG : SEARCH2_DEG)) {
        if (searchPhase == 1) startSearch(-searchDir, 2);
        else { exitLineMode(false); return; }   // no line anywhere: wall mode takes over
      }
      if (searchDir > 0) { tl = 0; tr = LINE_PIVOT_TPS * LINE_SLOW; }
      else               { tl = LINE_PIVOT_TPS * LINE_SLOW; tr = 0; }
    }
  }

  drive(tl, tr, dt);

  if (++printCount >= 12) {
    printCount = 0;
    Serial.print(lineState == LT_TRACK ? "L_TRACK" : lineState == LT_CREEP ? "L_CREEP" :
                 searchDir > 0 ? "L_PIVOT_L" : "L_PIVOT_R");
    Serial.print(" IR:"); Serial.print(L); Serial.print(M); Serial.print(R);
    Serial.print(" pos:"); Serial.print(lastPos);
    Serial.print(" tL:"); Serial.print(tl);
    Serial.print(" tR:"); Serial.print(tr);
    Serial.print(" wL:"); Serial.print(measTps[0]);
    Serial.print(" wR:"); Serial.print(measTps[1]);
    Serial.print(" nL:"); Serial.print(ticksOf(true));
    Serial.print(" nR:"); Serial.println(ticksOf(false));
  }
}

// ---------- Object mode ----------
const int OB_R_DONE = 0, OB_R_TAPE = 1, OB_R_BUMP = 2;   // plain ints: the Arduino IDE puts auto prototypes above any enum

const int MAX_N = 91;
float scanAng[MAX_N];   // degrees left of ahead (+ left)
float scanCm[MAX_N];
int   scanN = 0;

float objStep() {
  while (micros() - loopUs < OBJ_LOOP_US) {}
  unsigned long now = micros();
  float dt = constrain((now - loopUs) / 1000000.0, 0.005, 0.2);
  loopUs = now;
  servoPulse();                 // keeps the servo holding its angle
  return dt;
}

float readFront() { return readCm(TRIG_FRONT, ECHO_FRONT, SONAR_TIMEOUT_US); }

bool validCm(float d) { return d >= MIN_VALID_CM && d <= MAX_RANGE_CM; }

void enterObjectMode() {
  stopMotors();
  lineMode = false;
  objMode = true;
  objEntry = true;
  servoDeg = 90;
  Serial.println("OBJECT MODE");
}

void scan() {
  stopMotors();
  scanN = (int)(2 * SERVO_RANGE_DEG / STEP_DEG + 0.5) + 1;
  if (scanN > MAX_N) scanN = MAX_N;
  Serial.println("SCAN");
  for (int k = 0; k < scanN; k++) {
    float left = SERVO_RANGE_DEG - k * STEP_DEG;
    servoDeg = 90 - left;
    holdServo(k == 0 ? 400 : SETTLE_MS);
    float d = readFront();
    if (d < 0) { delay(10); d = readFront(); }
    scanAng[k] = left;
    scanCm[k] = d;
    Serial.print(left); Serial.print(' '); Serial.println(d);
  }
  servoDeg = 90;
  holdServo(400);
}

// Widest object in the last scan. Returns false if there is none.
// aimLeft = angle to its middle (+ left), distCm = its mean distance.
bool pickBiggest(float* aimLeft, float* distCm) {
  bool found = false;
  float bestW = 0;
  int i = 0;
  while (i < scanN) {
    if (!validCm(scanCm[i])) { i++; continue; }
    int j = i;
    float sum = scanCm[i];
    while (j + 1 < scanN && validCm(scanCm[j + 1]) && fabs(scanCm[j + 1] - scanCm[j]) <= JUMP_CM) {
      j++;
      sum += scanCm[j];
    }
    float d = sum / (j - i + 1);
    float span = (scanAng[i] - scanAng[j]) - CONE_DEG;      // angle the object covers, beam removed
    if (span < STEP_DEG * 0.5) span = STEP_DEG * 0.5;
    float w = 2.0 * d * tan(span * 0.5 * 3.14159265 / 180.0);
    float mid = 0.5 * (scanAng[i] + scanAng[j]);

    Serial.print("OBJ "); Serial.print(scanAng[i]); Serial.print(".."); Serial.print(scanAng[j]);
    Serial.print(" d:"); Serial.print(d); Serial.print(" w:"); Serial.println(w);

    if (w >= OBJ_MIN_WIDTH_CM && w <= OBJ_MAX_WIDTH_CM &&
        (!found || w > bestW + 0.5 || (fabs(w - bestW) <= 0.5 && d < *distCm))) {
      found = true; bestW = w; *aimLeft = mid; *distCm = d;
    }
    i = j + 1;
  }
  if (found) {
    Serial.print("TARGET aim:"); Serial.print(*aimLeft);
    Serial.print(" d:"); Serial.print(*distCm);
    Serial.print(" w:"); Serial.println(bestW);
  } else {
    Serial.println("NO OBJECT");
  }
  return found;
}

// Pivot on the inner wheel. + = left. Rotation is measured on the outer wheel.
void pivot(float leftDeg) {
  if (fabs(leftDeg) < TURN_MIN_DEG) return;
  bool left = leftDeg > 0;
  unsigned long target = (unsigned long)(fabs(leftDeg) * TICKS_PER_90 / 90.0 + 0.5);
  unsigned long mark = ticksOf(!left);       // pivot left -> right wheel is outer
  unsigned long t0 = millis();
  Serial.print("PIVOT "); Serial.println(leftDeg);
  loopUs = micros();
  while (ticksOf(!left) - mark < target && millis() - t0 < PIVOT_TIMEOUT_MS) {
    float dt = objStep();
    drive(left ? 0 : PIVOT_TPS, left ? PIVOT_TPS : 0, dt);
  }
  stopMotors();
  holdServo(100);
}

// Drive straight for maxTicks (average of both wheels).
// useTape: stop on tape (OB_R_TAPE, mask = sensors that saw it). Tape counts only after the sensors have been off it once.
// useFront: stop on contact (OB_R_BUMP).
int driveStraight(float tps, unsigned long maxTicks, bool useFront, bool useTape, uint8_t* mask) {
  unsigned long start = avgTicks();
  unsigned long t0 = millis();
  bool armed = false;
  int contact = 0, dbgN = 0;
  float lastF = 999;
  readIR();                          // flush the latch
  loopUs = micros();
  while (avgTicks() - start < maxTicks && millis() - t0 < DRIVE_TIMEOUT_MS) {
    float dt = objStep();
    uint8_t ir = readIR();
    if (OBJ_DEBUG && ++dbgN >= 5) {
      dbgN = 0;
      Serial.print("DRIVE IR(LMR):"); Serial.print((ir >> IR_L_BIT) & 1); Serial.print((ir >> IR_M_BIT) & 1);
      Serial.print((ir >> IR_R_BIT) & 1); Serial.print(" armed:"); Serial.print(armed ? 1 : 0);
      Serial.print(" ticks:"); Serial.print(avgTicks() - start); Serial.print("/"); Serial.println(maxTicks);
    }
    if (useTape) {
      if (!ir) armed = true;
      else if (armed) { stopMotors(); *mask = ir; Serial.println("TAPE"); return OB_R_TAPE; }
    }
    if (useFront) {
      float f = readFront();
      bool touch = (f >= 0 && f <= BUMP_CM) || (f < 0 && lastF <= CLOSE_NOECHO_CM);
      contact = touch ? contact + 1 : 0;
      lastF = f < 0 ? lastF : f;
      if (contact >= BUMP_CONFIRM) { stopMotors(); Serial.println("BUMP"); return OB_R_BUMP; }
    }
    drive(tps, tps, dt);
  }
  stopMotors();
  return OB_R_DONE;
}

void tapeTurn(uint8_t mask) {
  bool L = mask & _BV(IR_L_BIT), R = mask & _BV(IR_R_BIT);
  float dir = (R && !L) ? 1 : (L && !R) ? -1 : 1;     // tape on the right -> turn left, else left by default
  pivot(dir * TAPE_TURN_DEG);
}

// One cycle of object mode: (entry drive), scan, pick, turn, approach.
void objectStep() {
  if (objDone) { stopMotors(); servoPulse(); delay(20); return; }
  uint8_t mask = 0;

  if (objEntry) {                    // just crossed the entrance tape: roll in, ignore tape
    objEntry = false;
    driveStraight(APPROACH_TPS, OBJ_ENTRY_TICKS, false, false, &mask);
  }

  scan();
  float aim = 0, dist = 0;

  if (!pickBiggest(&aim, &dist)) {
    // Nothing in range: move a little and look again.
    int r = driveStraight(SEARCH_TPS, (unsigned long)(NO_OBJECT_REVS * WHEEL_REV_TICKS), false, true, &mask);
    if (r == OB_R_TAPE) tapeTurn(mask);
    return;
  }

  pivot(aim);
  unsigned long maxTicks = (unsigned long)((dist + APPROACH_MARGIN_CM) * TICKS_PER_CM);
  int r = driveStraight(APPROACH_TPS, maxTicks, true, true, &mask);

  if (r == OB_R_BUMP) {
    driveStraight(APPROACH_TPS, PUSH_TICKS, false, false, &mask);   // push through the contact
    stopMotors();
    objDone = true;
    Serial.println("DONE");
  } else if (r == OB_R_TAPE) {
    tapeTurn(mask);
  }
  // OB_R_DONE: travelled the whole distance without contact, the next cycle scans again
}

void setup() {
  pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT); pinMode(ENA, OUTPUT);
  pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(TRIG_SIDE, OUTPUT);  pinMode(ECHO_SIDE, INPUT);
  pinMode(TRIG_FRONT, OUTPUT); pinMode(ECHO_FRONT, INPUT);
  pinMode(SERVO_PIN, OUTPUT);

  pinMode(ENC_L_PIN, INPUT);
  pinMode(ENC_R_PIN, INPUT);
  pinMode(IR_L_PIN, INPUT);
  pinMode(IR_M_PIN, INPUT);
  pinMode(IR_R_PIN, INPUT);
  prevPinC = PINC;
  PCICR  |= _BV(PCIE1);
  PCMSK1 |= _BV(ENC_L_BIT) | _BV(ENC_R_BIT) | IR_MASK;

  Serial.begin(115200);
  setMotor(L_IN1, L_IN2, ENA, 0);
  setMotor(R_IN1, R_IN2, ENB, 0);
  servoDeg = 90;
  holdServo(1000);             // sensor points ahead, and time to put the car down
  loopUs = micros();
  if (OBJ_TEST_START) enterObjectMode();
}

void loop() {
  if (objMode) { objectStep(); return; }

  // Line mode has no ultrasonic delays, so pace it to keep the wheel PI sane.
  if (lineMode) { while (micros() - loopUs < LINE_PERIOD_US) {} }

  // ---------- Time step ----------
  unsigned long nowUs = micros();
  float dt = constrain((nowUs - loopUs) / 1000000.0, 0.005, 0.2);
  loopUs = nowUs;

  // ---------- Entrance: timer done and all 3 IR sensors on tape -> object mode ----------
  uint8_t ir = readIR();
  if (wallTimerOn && millis() - wallStartMs >= OBJ_TIMER_MS && (ir & IR_MASK) == IR_MASK) {
    enterObjectMode();
    return;
  }

  // ---------- Line check: tape and no wall on the left -> line mode ----------
  // Wall wins when both are present, so the two modes don't flip back and forth.
  if (!lineMode) {
    bool noWall = (missCount >= LOST_LOOPS);
    enterCount = (ir && noWall) ? enterCount + 1 : 0;
    if (enterCount >= LINE_ENTER_LOOPS) enterLineMode();
  }
  if (lineMode) { lineStep(ir, dt); return; }

  // ===================== WALL MODE =====================

  // ---------- Sensors ----------
  float sideRaw = readCm(TRIG_SIDE, ECHO_SIDE, SIDE_TIMEOUT_US);
  delay(5);                    // so the two sensors don't hear each other
  float front = readCm(TRIG_FRONT, ECHO_FRONT, FRONT_TIMEOUT_US);

  // Front: no echo right after a close reading is the blind zone, not open space.
  if (front < 0) {
    if (frontMisses < 3 && lastFront < SLOW_START_CM) { frontMisses++; front = lastFront; }
    else { front = 999; lastFront = 999; }
  } else {
    frontMisses = 0;
    lastFront = front;
  }

  // Side: smooth the distance, estimate drift speed (positive = moving away).
  bool wallSeen = (sideRaw >= 0 && sideRaw < WALL_MAX_CM);
  if (wallSeen && !wallTimerOn) {        // wall following has started: start the object-mode timer
    wallTimerOn = true;
    wallStartMs = millis();
  }
  if (wallSeen) {
    if (haveSide) {
      sideF = 0.6 * sideF + 0.4 * sideRaw;
      dFilt = 0.7 * dFilt + 0.3 * (sideF - prevSide) / dt;
    } else {
      sideF = sideRaw;
      dFilt = 0;
    }
    prevSide = sideF;
    haveSide = true;
    missCount = 0;
  } else if (missCount < LOST_LOOPS) {
    missCount++;
  }
  bool wallLost = (missCount >= LOST_LOOPS);
  if (wallLost) { haveSide = false; dFilt = 0; }

  // ---------- State change ----------
  if (state == FOLLOW && front < FRONT_TURN_CM) {
    state = wallLost ? TURN_L : TURN_R;        // no left wall -> left, otherwise right
  } else if (state != FOLLOW && front >= FRONT_CLEAR_CM) {
    state = FOLLOW;
    haveSide = false;                          // car has rotated, restart side history
    dFilt = 0;
    missCount = 0;
  }

  // ---------- Base speed: slows as the front gets close ----------
  float t = constrain((front - FRONT_TURN_CM) / (SLOW_START_CM - FRONT_TURN_CM), 0.0, 1.0);
  float speed = MIN_TPS + t * (CRUISE_TPS - MIN_TPS);

  // ---------- Behaviour ----------
  float tl = speed, tr = speed, steer = 0;

  if (state == TURN_L) {
    tl = TURN_TPS * TURN_INNER_FRAC;
    tr = TURN_TPS;
  } else if (state == TURN_R) {
    tl = TURN_TPS;
    tr = TURN_TPS * TURN_INNER_FRAC;
  } else if (wallLost) {
    tl = speed * SEARCH_INNER_FRAC;            // arc left to find the wall
    tr = speed;
  } else if (haveSide) {
    float err = constrain(sideF - TARGET_CM, -ERR_MAX_CM, ERR_MAX_CM);   // + = too far
    if (fabs(err) < DEADBAND_CM) err = 0;
    steer = constrain(KP * err + KD * dFilt, -STEER_MAX, STEER_MAX);     // + = steer left
    tl = max(speed - steer, 0.0f);
    tr = max(speed + steer, 0.0f);
  }

  drive(tl, tr, dt);

  // ---------- Debug ----------
  if (++printCount >= 5) {
    printCount = 0;
    Serial.print(state == TURN_L ? "TURN_L" : state == TURN_R ? "TURN_R" : wallLost ? "SEARCH" : "FOLLOW");
    Serial.print(" S:");  Serial.print(sideF);
    Serial.print(" dS:"); Serial.print(dFilt);
    Serial.print(" F:");  Serial.print(front);
    Serial.print(" tL:"); Serial.print(tl);
    Serial.print(" tR:"); Serial.print(tr);
    Serial.print(" wL:"); Serial.print(measTps[0]);
    Serial.print(" wR:"); Serial.println(measTps[1]);
  }
}
