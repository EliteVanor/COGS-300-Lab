// Object detection test: find the biggest object in view and bump into it. Standalone, for bench testing.
//
// Start: put the car just inside the white tape, facing into the area. Power on.
//
//   SCAN     stop, sweep the servo from 90 deg left to 90 deg right, read the front ultrasonic at each step.
//   PICK     readings that are close in distance form one object. Its width comes from the angle it covers.
//            The widest object is the target. No zone filter yet: walls and anything else in range count.
//   TURN     pivot toward the middle of the target (inner wheel stopped, same as the tournament code).
//   BUMP     drive straight at it. Contact = front reading under BUMP_CM (or no echo right after a close one).
//            Then push a few more ticks and stop for good. No second object.
//   NO OBJECT in range: drive straight 1.5 wheel turns and scan again.
//   TAPE     any IR sensor sees tape while driving: stop, pivot TAPE_TURN_DEG away from it, scan again.
//            Tape is ignored until the sensors have been off it once, so the start on the tape is fine.
//
// Servo: signal on A5, 0 deg = left, 90 = ahead, 180 = right. The pulse is made in software (no Servo
// library), so Timer1 and PWM on pins 9 and 10 (motor enables) are not touched. Pulses are sent every
// control loop while the car moves, so the servo holds ahead.
// Wheels never reverse. Speeds are in encoder ticks per second (feedforward + PI), as in the tournament code.

// ---------- Pins (same as the tournament code) ----------
const int L_IN1 = 3, L_IN2 = 2, ENA = 9;
const int R_IN1 = 5, R_IN2 = 4, ENB = 10;
const int TRIG_FRONT = 13, ECHO_FRONT = 12;
const int SERVO_PIN = A5;
const int ENC_L_PIN = A1, ENC_R_PIN = A0;
#define ENC_L_BIT PC1
#define ENC_R_BIT PC0
const int IR_L_PIN = A2, IR_M_PIN = A3, IR_R_PIN = A4;
#define IR_L_BIT PC2
#define IR_M_BIT PC3
#define IR_R_BIT PC4
const uint8_t IR_MASK = _BV(IR_L_BIT) | _BV(IR_M_BIT) | _BV(IR_R_BIT);
const bool IR_TAPE_LOW = true;
const unsigned long ENC_MIN_PERIOD_US = 200;
const unsigned long ENC_STALL_US      = 300000;

// ---------- Wheel control (same as the tournament code) ----------
const float MAX_TPS    = 80.0;
const float LEFT_SCALE = 215.0 / 255.0;
const float KP_W = 1.5, KI_W = 4.0, INTEG_MAX = 100.0;
const int   PWM_MIN = 70;

// ===================================================================================================
// ====================================== Tuning space ===============================================
// ===================================================================================================
// ---------- Servo and scan ----------
const int   SERVO_MIN_US    = 500;       // pulse for 0 deg (left). Swap with MAX if the sensor moves the wrong way.
const int   SERVO_MAX_US    = 2400;      // pulse for 180 deg (right)
const float SERVO_RANGE_DEG = 90.0;      // sweep +- this around ahead
const float STEP_DEG        = 5.0;       // angle between readings
const unsigned long SETTLE_MS = 60;      // wait after each servo move
const unsigned long SONAR_TIMEOUT_US = 5500;   // about 90 cm
const float MAX_RANGE_CM    = 80.0;      // farther than this = nothing there
const float MIN_VALID_CM    = 3.0;       // closer than this is not trusted

// ---------- Object picking ----------
const float JUMP_CM         = 8.0;       // distance step between neighbours that still counts as one object
const float CONE_DEG        = 15.0;      // beam width, removed from the angle an object covers. Measure it.
const float OBJ_MIN_WIDTH_CM = 0.0;      // ignore anything narrower
const float OBJ_MAX_WIDTH_CM = 999.0;    // ignore anything wider (set about 40 to skip walls)

// ---------- Driving ----------
const float TURN_MIN_DEG    = 4.0;       // smaller aim error: skip the pivot
const float TICKS_PER_90    = 30.0;      // outer-wheel ticks for a 90 degree pivot. Measure it.
const float PIVOT_TPS       = 35.0;      // outer wheel speed while pivoting (inner stopped)
const float APPROACH_TPS    = 40.0;      // speed towards the object
const float SEARCH_TPS      = 40.0;      // speed for the straight run when nothing is found
const float TICKS_PER_CM    = 1.4;       // straight travel: 10 ticks = 7 cm on the car, so 1.4 ticks per cm.
const float WHEEL_REV_TICKS = 20.0;      // ticks per wheel turn (encoder slots). Measure it.
const float NO_OBJECT_REVS  = 1.5;       // straight run when the scan finds nothing
const float APPROACH_MARGIN_CM = 20.0;   // give up (scan again) after the distance + this
const float BUMP_CM         = 6.0;       // front reading under this = touching
const float CLOSE_NOECHO_CM = 12.0;      // no echo right after a reading under this = blind zone = touching
const int   BUMP_CONFIRM    = 2;         // contact readings in a row
const long  PUSH_TICKS      = 15;        // push after contact
const float TAPE_TURN_DEG   = 120.0;     // pivot away from tape
const unsigned long LOOP_US = 20000;     // control period
const unsigned long PIVOT_TIMEOUT_MS = 4000;
// ===================================================================================================

// ---------- Encoder + IR interrupt ----------
volatile unsigned long lastTickL = 0, lastTickR = 0, periodL = 0, periodR = 0, ticksL = 0, ticksR = 0;
volatile uint8_t prevPinC = 0, irLatch = 0;
float measTps[2] = {0, 0}, integ[2] = {0, 0};
int lastDir[2] = {0, 0};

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
  irLatch |= (uint8_t)((IR_TAPE_LOW ? ~pins : pins) & IR_MASK);
}

float wheelTps(bool left) {
  unsigned long last, per;
  noInterrupts();
  if (left) { last = lastTickL; per = periodL; } else { last = lastTickR; per = periodR; }
  interrupts();
  unsigned long since = micros() - last;
  if (since > ENC_STALL_US || per == 0) return 0;
  return 1000000.0 / max(per, since);
}

unsigned long ticksOf(bool left) {
  noInterrupts();
  unsigned long t = left ? ticksL : ticksR;
  interrupts();
  return t;
}

unsigned long avgTicks() { return (ticksOf(true) + ticksOf(false)) / 2; }

// Tape bits seen since the last call, plus what is under the sensors now.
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
void setMotor(int in1, int in2, int en, int pwm) {
  digitalWrite(in1, pwm > 0 ? HIGH : LOW);
  digitalWrite(in2, pwm < 0 ? HIGH : LOW);
  analogWrite(en, abs(pwm));
}

int wheelPwm(int i, float targetTps, float dt) {
  int dir = targetTps > 0 ? 1 : targetTps < 0 ? -1 : 0;
  if (dir != lastDir[i]) integ[i] = 0;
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

// ---------- Ultrasonic ----------
float readCm() {
  digitalWrite(TRIG_FRONT, LOW);  delayMicroseconds(5);
  digitalWrite(TRIG_FRONT, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_FRONT, LOW);
  long d = pulseIn(ECHO_FRONT, HIGH, SONAR_TIMEOUT_US);
  if (d == 0) return -1;
  return d * 0.0343 / 2.0;
}

bool validCm(float d) { return d >= MIN_VALID_CM && d <= MAX_RANGE_CM; }

// ---------- Control loop pacing ----------
unsigned long loopUs = 0;
float step() {
  while (micros() - loopUs < LOOP_US) {}
  unsigned long now = micros();
  float dt = constrain((now - loopUs) / 1000000.0, 0.005, 0.2);
  loopUs = now;
  servoPulse();                 // keeps the servo holding ahead
  return dt;
}

// ---------- Scan and pick ----------
const int MAX_N = 91;
float scanAng[MAX_N];   // degrees left of ahead (+ left)
float scanCm[MAX_N];
int   scanN = 0;

void scan() {
  stopMotors();
  scanN = (int)(2 * SERVO_RANGE_DEG / STEP_DEG + 0.5) + 1;
  if (scanN > MAX_N) scanN = MAX_N;
  Serial.println("SCAN");
  for (int k = 0; k < scanN; k++) {
    float left = SERVO_RANGE_DEG - k * STEP_DEG;
    servoDeg = 90 - left;
    holdServo(k == 0 ? 400 : SETTLE_MS);
    float d = readCm();
    if (d < 0) { delay(10); d = readCm(); }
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

// ---------- Moves ----------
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
    float dt = step();
    drive(left ? 0 : PIVOT_TPS, left ? PIVOT_TPS : 0, dt);
  }
  stopMotors();
  holdServo(100);
}

// Plain ints, not an enum: the Arduino IDE puts auto-made function prototypes above any enum.
const int R_DONE = 0, R_TAPE = 1, R_BUMP = 2;

// Drive straight for maxTicks (average of both wheels).
// Stops on tape (R_TAPE, mask = sensors that saw it) or, with lookFront, on contact (R_BUMP).
int driveStraight(float tps, unsigned long maxTicks, bool lookFront, uint8_t* mask) {
  unsigned long start = avgTicks();
  bool armed = false;               // tape counts only after the sensors have been off it once
  int contact = 0, dbgN = 0;
  float lastF = 999;
  readIR();                          // flush the latch
  loopUs = micros();
  while (avgTicks() - start < maxTicks) {
    float dt = step();
    uint8_t ir = readIR();
    if (++dbgN >= 5) {   // [DBG-4a1] drive log, remove when done
      dbgN = 0;
      Serial.print("[DBG-4a1] IR(LMR):"); Serial.print((ir >> IR_L_BIT) & 1); Serial.print((ir >> IR_M_BIT) & 1);
      Serial.print((ir >> IR_R_BIT) & 1); Serial.print(" armed:"); Serial.print(armed ? 1 : 0);
      Serial.print(" ticks:"); Serial.print(avgTicks() - start); Serial.print("/"); Serial.println(maxTicks);
    }
    if (!ir) armed = true;
    else if (armed) { stopMotors(); *mask = ir; Serial.println("TAPE"); return R_TAPE; }

    if (lookFront) {
      float f = readCm();
      bool touch = (f >= 0 && f <= BUMP_CM) || (f < 0 && lastF <= CLOSE_NOECHO_CM);
      contact = touch ? contact + 1 : 0;
      lastF = f < 0 ? lastF : f;
      if (contact >= BUMP_CONFIRM) { stopMotors(); Serial.println("BUMP"); return R_BUMP; }
    }
    drive(tps, tps, dt);
  }
  stopMotors();
  return R_DONE;
}

void tapeTurn(uint8_t mask) {
  bool L = mask & _BV(IR_L_BIT), R = mask & _BV(IR_R_BIT);
  float dir = (R && !L) ? 1 : (L && !R) ? -1 : 1;     // tape on the right -> turn left, else left by default
  pivot(dir * TAPE_TURN_DEG);
}

// ---------- Main ----------
bool finished = false;

void setup() {
  pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT); pinMode(ENA, OUTPUT);
  pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(TRIG_FRONT, OUTPUT); pinMode(ECHO_FRONT, INPUT);
  pinMode(SERVO_PIN, OUTPUT);
  pinMode(ENC_L_PIN, INPUT); pinMode(ENC_R_PIN, INPUT);
  pinMode(IR_L_PIN, INPUT); pinMode(IR_M_PIN, INPUT); pinMode(IR_R_PIN, INPUT);
  prevPinC = PINC;
  PCICR  |= _BV(PCIE1);
  PCMSK1 |= _BV(ENC_L_BIT) | _BV(ENC_R_BIT) | IR_MASK;

  Serial.begin(115200);
  stopMotors();
  servoDeg = 90;
  holdServo(1000);              // time to put the car down
}

void loop() {
  if (finished) { stopMotors(); servoPulse(); delay(20); return; }

  scan();
  float aim = 0, dist = 0;
  uint8_t mask = 0;

  if (!pickBiggest(&aim, &dist)) {
    // Nothing in range: move a little and look again.
    int r = driveStraight(SEARCH_TPS, (unsigned long)(NO_OBJECT_REVS * WHEEL_REV_TICKS), false, &mask);
    if (r == R_TAPE) tapeTurn(mask);
    return;
  }

  pivot(aim);
  unsigned long maxTicks = (unsigned long)((dist + APPROACH_MARGIN_CM) * TICKS_PER_CM);
  int r = driveStraight(APPROACH_TPS, maxTicks, true, &mask);

  if (r == R_BUMP) {
    driveStraight(APPROACH_TPS, PUSH_TICKS, false, &mask);   // push through the contact
    stopMotors();
    finished = true;
    Serial.println("DONE");
  } else if (r == R_TAPE) {
    tapeTurn(mask);
  }
  // R_DONE: travelled the whole distance without contact, loop scans again
}
