// Tournament code: left wall follower + white tape line follower + object detection.
//
// OBJECT MODE (lane sweep, runs last)
//   Starts the first time all 3 IR sensors see tape after OBJ_ARM_MS (60 s). No other trigger.
//   The car does not look for the object first. It drives lane by lane across the whole taped area,
//   like mowing a lawn, with the front ultrasonic pointing straight ahead (servo at 90).
//   O_ENTER : drive straight OBJ_ENTER_TICKS (40 wheel ticks) into the zone.
//   O_SWEEP : drive straight. Tape under any IR sensor = end of the lane: stop, pivot LANE_TURN_DEG.
//   O_SHIFT : drive sideways one lane (LANE_CM), pivot LANE_TURN_DEG the same way, then O_SWEEP again.
//             Turn direction alternates at every lane end, so the car snakes across the area.
//             Tape during the shift = side edge of the area: pivot, and the next lane shifts back the other way.
//   O_BUMP  : front sonar at BUMP_START_CM or closer (BUMP_CONFIRM readings in a row) -> push into it
//             for BUMP_TICKS, or until both wheels stall. Then O_DONE (stopped for good).
//   Lane spacing comes from the object width: 50 cm object, 40 cm lanes, so one lane always crosses it.
//   The tape guard reacts only after the IR sensors have been clear once (since object mode started or
//   since the last turn), so entering from the tape, or turning on the tape, does not trigger it.
//
// The front ultrasonic sits on a servo (A5). In wall and line mode the servo is held at 90 (straight).
// The servo uses hand-made pulses, NOT the Servo library: the library takes Timer1 and kills PWM on pins 9, 10.
//
// WALL MODE (unchanged from the working version)
//   Holds TARGET_CM from the left wall, wheel speed set by encoders.
//   FOLLOW : PD on side distance. Too far from wall -> right wheel faster (steer left).
//   SEARCH : left wall gone -> arc left until it is found again.
//   TURN_L : front blocked and no wall on the left -> pivot left.
//   TURN_R : front blocked and wall on the left    -> pivot right.
//            The direction is decided once, when the turn starts.
//
// LINE MODE (unchanged)
//   Entered as soon as any IR sensor sees tape. Line following has priority over the wall.
//   TRACK  : steer from the 3 sensors. Middle only = straight, middle+side = soft, side only = hard.
//   lost after a side sensor saw it -> pivot toward that side until the line comes back.
//            This is what handles 90 degree and sharp (up to ~150 degree) corners.
//   lost while centered -> creep straight a few ticks (line was in the gap between sensors),
//            then pivot toward the side the line was last seen on, then the other way.
//   Left wall seen (side ultrasonic) -> WALL MODE immediately.
//   Nothing found after both sweeps -> back to WALL MODE.
//   Only the side ultrasonic runs in line mode, so the control loop stays fast.
//   All line speeds are scaled by LINE_SLOW.
//
// Wheels never reverse (a single-channel encoder cannot tell direction).
// Speeds are in encoder ticks per second. Each wheel is feedforward + PI.
// Motor A (left) reaches the same speed as motor B (right) at PWM 215 vs 255,
// so the left feedforward is scaled by 215/255. The PI trims whatever is left over.

// ---------- Motor pins ----------
const int L_IN1 = 3, L_IN2 = 2, ENA = 9;    // left motor (A)
const int R_IN1 = 5, R_IN2 = 4, ENB = 10;   // right motor (B)

// ---------- Ultrasonic pins ----------
const int TRIG_SIDE = 6,  ECHO_SIDE = 7;
const int TRIG_FRONT = 13, ECHO_FRONT = 12;   // this sensor is mounted on the servo

// ---------- Servo ----------
const int SERVO_PIN = A5;
const int SERVO_CENTER = 90;                 // angle when the sensor looks straight ahead. 0 = left, 180 = right.
const int SERVO_TRIM = 0;                    // degrees added to every command, if your 90 is off
const unsigned int SERVO_MIN_US = 544;       // pulse at 0 degrees
const unsigned int SERVO_MAX_US = 2400;      // pulse at 180 degrees

// ---------- Encoders (D0 output of each module) ----------
// If you move a wire, change the pin AND its bit (A0 = PC0, A1 = PC1, ...).
const int ENC_L_PIN = A1;
const int ENC_R_PIN = A0;
#define ENC_L_BIT PC1
#define ENC_R_BIT PC0
const unsigned long ENC_MIN_PERIOD_US = 200;     // closer ticks are noise
const unsigned long ENC_STALL_US      = 300000;  // no tick for this long = stopped

// ---------- Line sensors (D0 output of each IR module) ----------
// On port C like the encoders, so the same interrupt catches tape even while
// pulseIn() is blocking in wall mode. Change the pin AND its bit together.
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
const float TARGET_CM   = 9.5;
const float DEADBAND_CM = 0.3;
const float ERR_MAX_CM  = 15.0;           // cap on position error, stops steep dives at the wall
const float KP          = 4.0;           // tick/s of steering per cm of error
const float KD          = 2.0;           // tick/s of steering per cm/s of drift
const float STEER_MAX   = 40.0;          // tick/s
const float WALL_MAX_CM = 50.0;          // side reading beyond this = no wall
const int   LOST_LOOPS  = 1;             // bad side readings in a row before the wall is lost
const float WALL_SLOW   = 0.85;          // all wall-mode speeds (cruise, slow, turn, search) are multiplied by this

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
const float LINE_STEER_SIDE = 1;       // side only: steer as a fraction of base speed
const float LINE_PIVOT_TPS  = 35.0;      // outer wheel while pivoting to find the line (inner stopped)
const unsigned long LINE_PERIOD_US = 8000;   // control period in line mode
const int   LINE_ENTER_LOOPS = 2;        // wall loops in a row with tape before switching to line mode
const unsigned long LINE_CREEP_TICKS = 3;    // straight distance after losing a centered line
const float TICKS_PER_90    = 30.0;      // outer-wheel ticks for a 90 degree pivot. Measure it. (object mode uses it too)
const float SEARCH1_DEG     = 220.0;     // first sweep, toward the side the line was last seen
const float SEARCH2_DEG     = 400.0;     // second sweep, the other way (undoes the first, then 180 more)
const float LINE_SLOW       = 0.5;       // all line-mode speeds are multiplied by this (0.7 = 30% slower)
const int   LINE_TO_WALL_LOOPS = 2;      // side wall seen this many line loops in a row -> wall mode

// ---------- Switch to object detection ----------
// Time starts at the end of setup (after the 1 s to put the car down).
const unsigned long OBJ_ARM_MS = 55000;    // after this time (from the start of the run), the first time all 3 IR sensors see tape starts object mode
const float OBJ_ENTER_TICKS = 40.0;        // then the car drives straight this many wheel ticks before it starts the sweep
const float OBJ_ENTER_TPS   = 40.0;
const unsigned long OBJ_ENTER_MAX_MS = 3000;   // safety: start the sweep anyway if the wheels never reach the ticks

// ---------- Object detection: lane sweep ----------
const float OBJECT_WIDTH_CM = 50.0;
const float LANE_CM         = OBJECT_WIDTH_CM * 0.8;   // 40 cm. A lane spacing under the object width means one lane always crosses it.
const float TICKS_PER_CM    = 1.0;       // wheel ticks per cm of travel. Measure it: drive 100 cm, divide the ticks by 100.
const float LANE_TICKS      = LANE_CM * TICKS_PER_CM;  // sideways distance between two lanes
const float LANE_TURN_DEG   = 120.0;     // pivot at a lane end (both pivots). Uses TICKS_PER_90.
const int   FIRST_TURN      = 1;         // first lane-end turn: +1 = left, -1 = right
const float SWEEP_TPS       = 40.0;
const float SWEEP_NEAR_TPS  = 28.0;      // slower when something is within NEAR_CM
const float NEAR_CM         = 30.0;
const unsigned long SWEEP_TIMEOUT_US = 2900;   // about 50 cm. A short echo wait keeps the loop fast.
const float PIVOT_TPS       = 35.0;      // outer wheel while pivoting (inner stopped)
const unsigned long PIVOT_MAX_MS = 4000;       // safety: give up on a pivot after this

// ---------- Object detection: bump ----------
const float BUMP_START_CM  = 6.0;        // front sonar at or under this = object ahead (keep above 3: blind zone)
const int   BUMP_CONFIRM   = 2;          // readings in a row at or under BUMP_START_CM before the bump starts (filters noise)
const float BUMP_TPS       = 40.0;
const float BUMP_TICKS     = 12.0;       // wheel ticks to drive after BUMP_START_CM. Measure it: the 6 cm gap in ticks, plus a little.
const unsigned long BUMP_MAX_MS   = 2000;      // safety
const unsigned long BUMP_STALL_MS = 400;       // both wheels stopped this long (after a short start) = touched

const unsigned long OBJ_PERIOD_US = 20000;   // object-mode control loop and servo frame, 20 ms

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

// ---------- Object state ----------
enum ObjState { O_ENTER, O_SWEEP, O_SHIFT, O_BUMP, O_DONE };
bool objMode = false;
ObjState objState = O_ENTER;
bool  tapeArmed = false;          // tape guard reacts only after the IR sensors were clear once
int   turnSign = 1;               // next lane-end turn: +1 left, -1 right
int   hitCount = 0;               // front readings in a row at or under BUMP_START_CM
int   servoAngle = 90;
float objLastFront = 999;
unsigned long objMark = 0;
unsigned long phaseStartMs = 0;
unsigned long startMs = 0;
unsigned long lastServoUs = 0;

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

void stopCar() { drive(0, 0, 0.02); }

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

// ---------- Servo (hand-made pulses, no Timer1) ----------
void servoPulse() {
  int a = constrain(servoAngle + SERVO_TRIM, 0, 180);
  unsigned int us = SERVO_MIN_US + (unsigned long)a * (SERVO_MAX_US - SERVO_MIN_US) / 180;
  digitalWrite(SERVO_PIN, HIGH);
  delayMicroseconds(us);
  digitalWrite(SERVO_PIN, LOW);
}

// Wall and line mode: one pulse per 20 ms at most, whatever the loop speed. Keeps the servo at its angle.
void servoTick() {
  if (micros() - lastServoUs >= OBJ_PERIOD_US) {
    servoPulse();
    lastServoUs = micros();
  }
}

// Move to an angle and hold it for `frames` frames of 20 ms. The servo only holds while pulses keep coming.
void servoGo(int angle, int frames) {
  servoAngle = constrain(angle, 0, 180);
  for (int i = 0; i < frames; i++) {
    servoPulse();
    delay(18);
  }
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

// ---------- Object mode: lane sweep ----------
// Wait for the next control period, return the time step in seconds.
float stepDt() {
  while (micros() - loopUs < OBJ_PERIOD_US) {}
  unsigned long now = micros();
  float dt = constrain((now - loopUs) / 1000000.0, 0.005, 0.2);
  loopUs = now;
  return dt;
}

// deg > 0 pivots left, deg < 0 pivots right. Inner wheel stopped, outer wheel counted.
void pivotDeg(float deg) {
  if (fabs(deg) < 1.0) return;
  bool left = deg > 0;
  float target = fabs(deg) * TICKS_PER_90 / 90.0;
  unsigned long mark = ticksOf(!left);           // pivot left -> right wheel is outer
  unsigned long t0 = millis();
  loopUs = micros();
  while ((float)(ticksOf(!left) - mark) < target && millis() - t0 < PIVOT_MAX_MS) {
    float dt = stepDt();
    servoPulse();
    if (left) drive(0, PIVOT_TPS, dt);
    else      drive(PIVOT_TPS, 0, dt);
  }
  stopCar();
  delay(150);
}

// True when the tape guard must act. Clear sensors arm the guard.
bool tapeHit(uint8_t &ir) {
  ir = readIR();
  if (!ir) { tapeArmed = true; return false; }
  return tapeArmed;
}

// Front distance in cm, 999 = nothing close. No echo right after a close reading is the blind zone: keep the last value.
float frontCm() {
  float d = readCm(TRIG_FRONT, ECHO_FRONT, SWEEP_TIMEOUT_US);
  if (d < 0) d = (objLastFront < 20.0) ? objLastFront : 999;
  objLastFront = d;
  return d;
}

unsigned long avgTicks() { return (ticksOf(true) + ticksOf(false)) / 2; }

void startBump(float front) {
  Serial.print("BUMP front:"); Serial.println(front);
  objMark = avgTicks();
  phaseStartMs = millis();
  objState = O_BUMP;
}

// One straight-driving step for O_SWEEP and O_SHIFT.
// Returns 0 = keep going, 1 = object close (bump), 2 = tape.
int laneStep(float dt, float &front) {
  servoPulse();
  uint8_t ir;
  if (tapeHit(ir)) { stopCar(); return 2; }       // never leave the taped area

  front = frontCm();
  hitCount = (front <= BUMP_START_CM) ? hitCount + 1 : 0;
  if (hitCount >= BUMP_CONFIRM) return 1;

  float v = (front < NEAR_CM) ? SWEEP_NEAR_TPS : SWEEP_TPS;
  drive(v, v, dt);
  return 0;
}

// Pivot at a lane end and start the next leg. The sensors may still be on the tape, so the guard re-arms first.
void turnTo(ObjState next, float deg) {
  Serial.print("TURN:"); Serial.println(deg);
  pivotDeg(deg);
  readIR();                                      // drop tape seen during the turn
  tapeArmed = false;
  hitCount = 0;
  objMark = avgTicks();
  loopUs = micros();
  objState = next;
}

void enterObjectMode() {
  lineMode = false;
  objMode = true;
  objState = O_ENTER;
  turnSign = FIRST_TURN;
  hitCount = 0;
  objLastFront = 999;
  tapeArmed = false;                             // armed once the IR sensors are clear
  readIR();
  objMark = avgTicks();
  phaseStartMs = millis();
  loopUs = micros();
  Serial.println("OBJECT MODE");
}

void objectStep() {
  switch (objState) {

    case O_ENTER: {                              // drive straight into the zone, then start the sweep
      float dt = stepDt();
      servoPulse();
      if ((float)(avgTicks() - objMark) >= OBJ_ENTER_TICKS || millis() - phaseStartMs > OBJ_ENTER_MAX_MS) {
        stopCar();
        hitCount = 0;
        loopUs = micros();
        objState = O_SWEEP;
        break;
      }
      drive(OBJ_ENTER_TPS, OBJ_ENTER_TPS, dt);
      break;
    }

    case O_SWEEP: {                              // along a lane until the tape
      float dt = stepDt();
      float front = 999;
      int r = laneStep(dt, front);
      if (r == 1) { startBump(front); break; }
      if (r == 2) {
        Serial.println("LANE END");
        turnTo(O_SHIFT, turnSign * LANE_TURN_DEG);
        break;
      }
      if (++printCount >= 10) {
        printCount = 0;
        Serial.print("SWEEP F:"); Serial.print(front);
        Serial.print(" wL:"); Serial.print(measTps[0]);
        Serial.print(" wR:"); Serial.println(measTps[1]);
      }
      break;
    }

    case O_SHIFT: {                              // sideways one lane
      float dt = stepDt();
      float front = 999;
      int r = laneStep(dt, front);
      if (r == 1) { startBump(front); break; }
      bool edge = (r == 2);                      // tape while shifting = side edge of the area
      bool done = (float)(avgTicks() - objMark) >= LANE_TICKS;
      if (edge || done) {
        stopCar();
        Serial.println(edge ? "SIDE EDGE" : "LANE SHIFTED");
        float deg = turnSign * LANE_TURN_DEG;    // same direction as the first turn: face back along a lane
        if (!edge) turnSign = -turnSign;         // normal: alternate. At the side edge keep the sign, so the next lane shifts the other way.
        turnTo(O_SWEEP, deg);
      }
      break;
    }

    case O_BUMP: {
      float dt = stepDt();
      servoPulse();

      uint8_t ir;
      if (tapeHit(ir)) {                         // never leave the taped area, even for the bump
        stopCar();
        Serial.println("DONE at tape");
        objState = O_DONE;
        break;
      }

      unsigned long avg = avgTicks();
      unsigned long t = millis() - phaseStartMs;
      bool moved = (float)(avg - objMark) >= BUMP_TICKS;
      bool stall = t > BUMP_STALL_MS && wheelTps(true) == 0 && wheelTps(false) == 0;
      if (moved || stall || t > BUMP_MAX_MS) {
        stopCar();
        Serial.print("DONE bumped. ticks:"); Serial.print(avg - objMark);
        Serial.println(stall ? " (stalled)" : moved ? " (distance)" : " (timeout)");
        objState = O_DONE;
        break;
      }
      drive(BUMP_TPS, BUMP_TPS, dt);
      break;
    }

    case O_DONE: {
      stopCar();
      servoPulse();
      delay(18);
      break;
    }
  }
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
  servoGo(SERVO_CENTER, 25);   // sensor straight ahead for wall following
  delay(1000);                 // time to put the car down
  loopUs = micros();
  startMs = millis();          // the 20-25 s clock starts here
}

void loop() {
  if (objMode) { objectStep(); return; }

  servoTick();                 // hold the sensor straight ahead

  // Line mode has no ultrasonic delays, so pace it to keep the wheel PI sane.
  if (lineMode) { while (micros() - loopUs < LINE_PERIOD_US) {} }

  // ---------- Time step ----------
  unsigned long nowUs = micros();
  float dt = constrain((nowUs - loopUs) / 1000000.0, 0.005, 0.2);
  loopUs = nowUs;

  // ---------- Line check: tape and no wall on the left -> line mode ----------
  // Wall wins when both are present, so the two modes don't flip back and forth.
  uint8_t ir = readIR();

  // ---------- Switch to object detection ----------
  unsigned long elapsed = millis() - startMs;
  bool allTape = (ir & IR_MASK) == IR_MASK;
  if (elapsed >= OBJ_ARM_MS && allTape) {
    enterObjectMode();
    return;
  }

  if (!lineMode) {
    bool noWall = (missCount >= LOST_LOOPS);
    enterCount = (ir && noWall) ? enterCount + 1 : 0;
    if (enterCount >= LINE_ENTER_LOOPS) enterLineMode();
  }
  if (lineMode) { lineStep(ir, dt); return; }

  // ===================== WALL MODE (unchanged) =====================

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
  float speed = (MIN_TPS + t * (CRUISE_TPS - MIN_TPS)) * WALL_SLOW;

  // ---------- Behaviour ----------
  float tl = speed, tr = speed, steer = 0;

  if (state == TURN_L) {
    tl = TURN_TPS * WALL_SLOW * TURN_INNER_FRAC;
    tr = TURN_TPS * WALL_SLOW;
  } else if (state == TURN_R) {
    tl = TURN_TPS * WALL_SLOW;
    tr = TURN_TPS * WALL_SLOW * TURN_INNER_FRAC;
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
