// Left wall follower + white tape line follower.
//
// WALL MODE (unchanged from the working version)
//   Holds TARGET_CM from the left wall, wheel speed set by encoders.
//   FOLLOW : PD on side distance. Too far from wall -> right wheel faster (steer left).
//   SEARCH : left wall gone -> arc left AT ONCE (SEARCH_ARC_FIRST), so the robot follows the wall round the
//            corner right away. It turns in steps: SEARCH_ARC_MAX_DEG of arc, SEARCH_STRAIGHT_TICKS straight,
//            repeat, so it can never circle forever. It turns into every gap in the wall. To cross gaps
//            instead, set SEARCH_ARC_FIRST = false (straight first) and raise SEARCH_STRAIGHT_TICKS (about 50).
//   TURN_L : front blocked and no wall on the left -> spin in place to the left.
//   TURN_R : front blocked and wall on the left    -> spin in place to the right.
//            The direction is decided once, when the turn starts. "No wall" means the left
//            wall has been missing for TURN_LOST_LOOPS loops, so one lost echo cannot flip it.
//            A turn ends only after TURN_MIN_DEG of rotation AND the front reads clear twice.
//   BACKUP : wheels commanded but not turning for STALL_US (wedged on a wall) -> reverse
//            BACKUP_US, then spin RECOVER_TURN_DEG (right first, the other way if it wedges again).
//
// LINE MODE (new)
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
// TOURNAMENT ORDER (phase): line -> wall -> object.
//   PH_LINE   : start. Line mode and wall mode alternate as before.
//   PH_WALL   : set the first time line mode hands over to the left wall. Tape no longer starts line mode.
//   PH_OBJECT : set at the arena entrance and never left. The entrance is white tape, seen while the
//               left wall is lost, after ARENA_ARM_TICKS of wall following. (Tape seen up to
//               TAPE_MEMORY_TICKS before the wall ended counts too.)
//
// OBJECT MODE (front ultrasonic on a servo at SERVO_PIN: 0 deg = left, 90 = ahead, 180 = right)
//   OB_ENTER : drive ENTER_TICKS straight into the arena, away from the corridor walls.
//   OB_SWEEP : survey: stop, sweep the servo +-SERVO_RANGE_DEG and group the readings into objects, spin SPIN_DEG,
//              sweep again, three times (all 360 degrees, so any start heading works). The BIGGEST object
//              (width from distance and angular span, cone width removed) of the whole survey is the target.
//   OB_TURN  : spin in place (encoder ticks), the short way, to face the target (or SPIN_DEG between sweeps).
//   OB_CHARGE: drive at the object. Every REAIM_TICKS stop, sweep a narrow window and correct the heading (OB_REAIM).
//   OB_PUSH  : front reads CONTACT_CM or less (or the echo vanishes inside the blind zone): push PUSH_TICKS more.
//   OB_BORDER: white tape (the border of the zone) under an IR sensor while charging or pushing: stop, back off the
//              tape, then survey again (up to BORDER_RETRIES times, then stop). The robot never drives out of the zone.
//   OB_DONE  : stop.
//   Zone filter: the robot dead-reckons its position from the encoders. Echoes whose hit point is outside the taped
//   polygon (ZONE_X/ZONE_Y) plus ZONE_MARGIN_CM are ignored, so walls and objects beyond the tape are never targets.
//
// Wall and line mode can reverse only in wall BACKUP. Line mode never reverses.
// Speeds are in encoder ticks per second. Each wheel is feedforward + PI.
// Motor A (left) reaches the same speed as motor B (right) at PWM 215 vs 255,
// so the left feedforward is scaled by 215/255. The PI trims whatever is left over.

// ---------- Motor pins ----------
const int L_IN1 = 3, L_IN2 = 2, ENA = 9;    // left motor (A)
const int R_IN1 = 5, R_IN2 = 4, ENB = 10;   // right motor (B)

// ---------- Ultrasonic pins ----------
const int TRIG_SIDE = 6,  ECHO_SIDE = 7;
const int TRIG_FRONT = 13, ECHO_FRONT = 12;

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
const float TURN_TPS   = 35.0;           // outer wheel while turning
const float TURN_INNER_FRAC  = -1.0;     // inner wheel during turn: 0 = pivot on a wheel, -1 = spin in place
const float SEARCH_INNER_FRAC = 0.3;     // left wheel while searching, fraction of speed

// ===================================================================================================
// ====================================== Tuning space ===============================================
// ===================================================================================================
// ---------- Wall following ----------
const float TARGET_CM   = 8.0;
const float DEADBAND_CM = 0.3;
const float ERR_MAX_CM  = 12.0;           // cap on position error, stops steep dives at the wall
const float KP          = 4.0;           // tick/s of steering per cm of error
const float KD          = 2.0;           // tick/s of steering per cm/s of drift
const float STEER_MAX   = 40.0;          // tick/s
const float WALL_MAX_CM = 24.0;          // side reading beyond this = no wall (TARGET_CM + ERR_MAX_CM: past this the PD saturates anyway)
const float LINE_WALL_CM = 50.0;         // line mode: side reading below this counts as the wall (unchanged from before)
const int   LOST_LOOPS  = 2;             // bad side readings in a row before the wall is lost (starts SEARCH)
const int   TURN_LOST_LOOPS = 5;         // bad readings in a row before a front stop counts as "no wall" (turn left)
const int   NO_WALL     = 1000;          // missCount value meaning "no wall for a long time"

// ---------- Front ----------
const float FRONT_TURN_CM  = 15.0;       // closer than this -> turn
const float FRONT_CLEAR_CM = 25.0;       // must read above this to leave the turn
const float SLOW_START_CM  = 80.0;       // start slowing here

// ---------- Search, turn and recovery ----------
const float SEARCH_STRAIGHT_TICKS = 0.0;  // straight run between the search arcs, in encoder ticks (about cm). 0 = one continuous arc.
const bool  SEARCH_ARC_FIRST      = true;  // true: the first arc starts at once (follow the wall round the corner). false: straight SEARCH_STRAIGHT_TICKS first, as in V_2.
const float SEARCH_ARC_MAX_DEG    = 30.0;  // arc left this far, then straight SEARCH_STRAIGHT_TICKS, repeat (stair-step arc)
const float TURN_MIN_DEG          = 25.0;  // a turn must rotate at least this much before it can end
const int   TURN_CLEAR_LOOPS      = 2;     // front must read clear this many loops in a row to end a turn
const unsigned long STALL_US      = 500000;   // wheels commanded but not turning this long = wedged
const float STALL_CMD_TPS         = 15.0;     // "commanded" means a wheel target above this
const float STALL_MEAS_TPS        = 3.0;      // "not turning" means both wheels measure below this
const float BACKUP_TPS            = 30.0;     // reverse speed while backing out
const unsigned long BACKUP_US     = 500000;   // reverse time
const float RECOVER_TURN_DEG      = 40.0;     // spin this much after backing out
const unsigned long RECOVER_RETRY_US = 6000000; // wedged again within this time = switch spin direction

// ---------- Sensor timeouts ----------
const unsigned long SIDE_TIMEOUT_US  = 3500;   // about 60 cm
const unsigned long FRONT_TIMEOUT_US = 9000;   // about 150 cm

// ---------- Line following ----------
const float LINE_TPS        = 40.0;      // base speed, line under the middle sensor
const float LINE_EDGE_TPS   = 32.0;      // base speed when the line is off center
const float LINE_STEER_HALF = 0.8;       // middle + side: steer as a fraction of base speed
const float LINE_STEER_SIDE = 0.8;       // side only: steer as a fraction of base speed
const float LINE_PIVOT_TPS  = 35.0;      // outer wheel while pivoting to find the line (inner stopped)
const unsigned long LINE_PERIOD_US = 8000;   // control period in line mode
const int   LINE_ENTER_LOOPS = 2;        // wall loops in a row with tape before switching to line mode
const unsigned long LINE_CREEP_TICKS = 3;    // straight distance after losing a centered line
const float TICKS_PER_90    = 30.0;      // outer-wheel ticks for a 90 degree pivot. Measure it.
const float SEARCH1_DEG     = 220.0;     // first sweep, toward the side the line was last seen
const float SEARCH2_DEG     = 400.0;     // second sweep, the other way (undoes the first, then 180 more)
const float LINE_SLOW       = 0.8;       // all line-mode speeds are multiplied by this (0.7 = 30% slower)
const int   LINE_TO_WALL_LOOPS = 2;      // side wall seen this many line loops in a row -> wall mode

// ---------- Tournament phase ----------
const bool  SKIP_LINE_SECTION = false;   // true: start in the wall phase (test wall -> object without the line section)
const bool  START_IN_OBJECT   = false;   // true: start straight in object mode (for the "any heading" demo, place the robot in the arena)
const float ARENA_ARM_TICKS   = 100.0;   // wall phase travel before white tape can mean "arena entrance"
const float TAPE_MEMORY_TICKS = 30.0;    // tape seen this recently still counts once the wall is lost

// ---------- Servo (front ultrasonic). Software pulse on A5, so Timer1 and PWM pins 9/10 stay free ----------
const int   SERVO_PIN       = A5;
const int   SERVO_MIN_US    = 500;       // pulse for 0 degrees (left)
const int   SERVO_MAX_US    = 2400;      // pulse for 180 degrees (right)
const bool  SERVO_HOLD_ALWAYS = false;   // false: no servo pulses in line and wall mode (their timing stays as it was). Set true if the servo drifts there.
const float SERVO_AHEAD_DEG = 90.0;
const float SERVO_RANGE_DEG = 80.0;      // sweep +-this around ahead
const unsigned long SERVO_PERIOD_US = 20000;
const unsigned long SERVO_FIRST_MS  = 300;   // wait before the first point of a sweep (the servo may travel far)
const unsigned long SERVO_STEP_MS   = 50;    // wait at each point: servo settles, old echoes die
const unsigned long STOP_SETTLE_MS  = 300;   // robot coasts to a stop before a sweep

// ---------- Object detection ----------
const float SWEEP_STEP_DEG  = 5.0;
const float CONE_DEG        = 20.0;      // beam width of the ultrasonic. Removed from the angular span of an object.
const float OBJ_MIN_CM      = 6.0;       // readings closer than this are ignored in a sweep
const float OBJ_MAX_CM      = 100.0;     // readings further than this are ignored (arena walls, room)
const float CLUSTER_GAP_CM  = 8.0;       // neighbouring readings closer than this belong to one object
const float OBJ_MIN_WIDTH_CM = 6.0;      // narrower than this is noise. Decoys are NOT rejected here: the survey picks the widest.
const float OBJ_MAX_WIDTH_CM = 40.0;     // wider than this: a wall, not an object
const float OBJ_SPREAD_CM   = 10.0;      // distance spread inside one object: more means a slanted wall, not an object
const int   SURVEY_SWEEPS   = 4;         // sweeps per survey, SPIN_DEG apart: 4 x 90 degrees covers all 360, every bearing within 45 of a window centre
const unsigned long SWEEP_TIMEOUT_US = 7000;   // about 120 cm
const float ENTER_TICKS     = 25.0;      // straight run into the arena before the first sweep
const float OBJ_TURN_TPS    = 35.0;      // wheel speed while spinning to the object
const float OBJ_TURN_MIN_TPS = 22.0;     // spin speed for the last degrees
const float TURN_COAST_DEG  = 6.0;       // stop the spin this early, the car coasts a little. The real coast is measured and counted.
const float TURN_SKIP_DEG   = 3.0;       // smaller corrections are ignored
const float SPIN_DEG        = 90.0;      // between survey sweeps: spin this far (to the left)
const float CHARGE_TPS      = 45.0;
const float REAIM_TICKS     = 15.0;      // charge this far, then check the heading
const float REAIM_MIN_CM    = 25.0;      // closer than this: no re-aim, just go
const float REAIM_HALF_DEG  = 25.0;      // re-aim sweep covers +-this
const float REAIM_TOL_CM    = 25.0;      // re-aim only accepts an object this close to the expected distance
const float REAIM_DEADBAND_DEG = 5.0;
const float CONTACT_CM      = 3.0;       // front reading at or below this = touching
const float BLIND_CM        = 10.0;      // echo lost right after a reading below this = blind zone = touching
const float PUSH_TICKS      = 20.0;      // push this far after contact
const float CHARGE_EXTRA_TICKS = 40.0;   // charged this much further than the object distance: give up, sweep again
const float ENTRY_MASK_DEG  = 70.0;      // behind the robot's entry heading (+-this), the corridor walls are ignored ...
const float ENTRY_MASK_CM   = 60.0;      // ... when they are closer than this. Set ENTRY_MASK_CM to 0 to switch it off.
const float BORDER_BACK_TPS  = 30.0;     // reverse speed after the tape was seen
const float BORDER_MARGIN_TICKS = 10.0;  // keep reversing this far after the sensors left the tape, so the next spin does not swing a corner over it
const float BORDER_BACK_MAX_TICKS = 25.0; // never reverse further than this
const int   BORDER_RETRIES  = 2;         // after backing off the tape the robot surveys again, this many times. Then it stops.
// Zone = the area inside the white tape, as a polygon in cm. Frame: x along the entry heading, y to the left,
// origin on the middle of the entrance tape. THESE NUMBERS ARE THE SIMULATION'S GUESS (octagon 170 x 200 cm):
// measure the real tape corners and replace them. Set ZONE_FILTER to false to switch the filter off.
const bool  ZONE_FILTER     = true;
const int   ZONE_N          = 8;
const float ZONE_X[ZONE_N]  = {0, 0, 45, 125, 170, 170, 125, 45};
const float ZONE_Y[ZONE_N]  = {-50, 50, 100, 100, 50, -50, -100, -100};
const float ZONE_MARGIN_CM  = 10.0;      // echoes up to this far outside the tape still count (objects touching the tape)
const float ENTRY_Y_CM      = 0.0;       // lateral position of the robot on the entrance line (0 = middle of the mouth)
const float TICK_CM     = 1.0;       // distance per encoder tick. Measure it.
const float IR_AHEAD_CM     = 12.0;      // IR sensors, ahead of the wheel axle. Measure it.
const float SENSOR_AHEAD_CM = 13.0;      // front ultrasonic, ahead of the wheel axle. Measure it.
const unsigned long OBJ_STALL_US = 600000;   // charging or pushing with wheels commanded but not turning this long = done
const unsigned long OBJ_PERIOD_US = 20000;   // control period in object mode (also the servo refresh)

// ===================================================================================================
// ===================================================================================================

// ---------- State ----------
enum State { FOLLOW, TURN_L, TURN_R, BACKUP };
State state = FOLLOW;

float sideF = 0, prevSide = 0, dFilt = 0;
bool  haveSide = false;
int   missCount = NO_WALL;        // start as "no wall" until one is seen

float lastFront = 999;
int   frontMisses = 0;

unsigned long loopUs = 0;
int printCount = 0;

// Rotation and travel measured from the encoders (reset per manoeuvre).
unsigned long prevTL = 0, prevTR = 0;
float turnYaw = 0, turnMinDeg = TURN_MIN_DEG;   // degrees spun in the current turn
int   clearCount = 0;
float searchTicks = 0, searchYaw = 0;           // travel and left-arc since the wall was lost
float lostYaw = 0;                              // all the turning since the wall was lost, degrees left (the heading at the arena entrance, relative to the corridor)
unsigned long stallUs = 0, backupEndUs = 0, lastRecoverUs = 0;
bool recoverRight = true;                       // direction of the spin after backing out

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

// ---------- Phase and object state ----------
struct Found { bool ok; float leftDeg, dist, width; };
enum Phase { PH_LINE, PH_WALL, PH_OBJECT };
Phase phase = START_IN_OBJECT ? PH_OBJECT : SKIP_LINE_SECTION ? PH_WALL : PH_LINE;
float wallTicks = 0, tapeAge = 1e9;       // wall phase: travel so far, travel since tape was last seen

enum ObjState { OB_ENTER, OB_SWEEP, OB_TURN, OB_CHARGE, OB_REAIM, OB_PUSH, OB_BORDER, OB_DONE };
ObjState objState = START_IN_OBJECT ? OB_SWEEP : OB_ENTER, objNext = OB_SWEEP;
bool  maskOn = false;                     // ignore close echoes behind the entry heading (corridor walls)
float objHeading = 0;                     // heading relative to the entry heading, degrees left (dead reckoning)
bool  zoneOn = false;                     // zone filter active (needs the corridor entry for a known start position)
float objX = 0, objY = 0;                 // wheel axle position in the zone frame, cm (dead reckoning)
float borderBack = 0;                     // OB_BORDER: reverse distance so far, ticks
int   borderHits = 0;                     // times the tape stopped a charge
float surveyStartHeading = 0;
unsigned long objStallUs = 0;
float objProgress = 0;                    // travel in the current move (ticks)
float objTurnTarget = 0, objTurnDone = 0; // degrees, + = left
unsigned long turnEndTicks = 0;           // ticks (both wheels) when the last spin was stopped
float turnSign = 0;                       // direction of that spin, 0 = no spin to account for
float objDist = -1;                       // distance to the target, cm
float objSinceAim = 0, objTotal = 0, objLastF = -1;
int   surveyIdx = 0;                      // sweeps done in this survey
float surveyYaw = 0;                      // heading of the current sweep relative to the survey start, degrees left
Found surveyBest = {false, 0, 0, 0};      // widest object so far: leftDeg is its bearing from the survey start heading
int   objPrint = 0;

const int MAX_PTS = 65;                   // 2 * 80 / 2.5 + 1 (room for a finer step)
float sweepD[MAX_PTS];                    // distance per point, -1 = no echo
int   sweepN = 0;
float sweepTop = 0, sweepStep = SWEEP_STEP_DEG;   // point 0 is at sweepTop (degrees left), each next one sweepStep to the right
bool  sweepFwd = true;
float servoDeg = SERVO_AHEAD_DEG;
unsigned long servoUs = 0;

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
// pwm > 0 forward, < 0 reverse, 0 = off.
void setMotor(int in1, int in2, int en, int pwm) {
  digitalWrite(in1, pwm > 0 ? HIGH : LOW);
  digitalWrite(in2, pwm < 0 ? HIGH : LOW);
  analogWrite(en, abs(pwm));
}

// PWM for wheel i (0 left, 1 right) to hit targetTps. A negative target reverses the wheel.
// The encoder cannot tell direction, so it always measures speed as a positive number.
int lastDir[2] = {0, 0};
int wheelPwm(int i, float targetTps, float dt) {
  int dir = targetTps > 0 ? 1 : targetTps < 0 ? -1 : 0;
  if (dir != lastDir[i]) integ[i] = 0;       // stopped or changed direction: fresh integrator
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
  if (wallSeen) { phase = PH_WALL; wallTicks = 0; tapeAge = 1e9; }   // line section is over
  state = FOLLOW;
  haveSide = false;
  dFilt = 0;
  missCount = wallSeen ? 0 : NO_WALL;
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
  wallCount = (sideRaw >= 0 && sideRaw < LINE_WALL_CM) ? wallCount + 1 : 0;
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

// ---------- Servo ----------
// One pulse at servoDeg. Blocks 0.5 to 2.4 ms. The wheel PI is not affected: it only needs a loop every ~20 ms.
void servoPulse() {
  long us = SERVO_MIN_US + (long)((SERVO_MAX_US - SERVO_MIN_US) * servoDeg / 180.0);
  digitalWrite(SERVO_PIN, HIGH);
  delayMicroseconds((unsigned int)us);
  digitalWrite(SERVO_PIN, LOW);
  servoUs = micros();
}

// Called once per loop in object mode: keeps the servo holding its angle.
void servoKeepAlive() {
  if (micros() - servoUs >= SERVO_PERIOD_US - 1000) servoPulse();
}

// Pulse at the current angle for ms milliseconds (the robot is not driven meanwhile).
void holdServo(unsigned long ms) {
  unsigned long t0 = micros();
  while (micros() - t0 < ms * 1000UL) { servoPulse(); delay(SERVO_PERIOD_US / 1000 - 2); }
}

// ---------- Object detection ----------
float sweepAngle(int i) { return sweepTop - i * sweepStep; }   // degrees left of ahead

float pingFront() {
  float d = readCm(TRIG_FRONT, ECHO_FRONT, SWEEP_TIMEOUT_US);
  if (d < 0) { delay(20); d = readCm(TRIG_FRONT, ECHO_FRONT, SWEEP_TIMEOUT_US); }   // one retry, a lost echo is common
  return d;
}

// Inside the taped polygon, or within ZONE_MARGIN_CM of its edge.
bool inZone(float x, float y) {
  bool in = false;
  float dmin = 1e9;
  for (int i = 0, j = ZONE_N - 1; i < ZONE_N; j = i++) {
    float xi = ZONE_X[i], yi = ZONE_Y[i], xj = ZONE_X[j], yj = ZONE_Y[j];
    if (((yi > y) != (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi) + xi)) in = !in;
    float ex = xj - xi, ey = yj - yi;
    float t = constrain(((x - xi) * ex + (y - yi) * ey) / (ex * ex + ey * ey), 0.0f, 1.0f);
    float dx = x - (xi + t * ex), dy = y - (yi + t * ey);
    dmin = min(dmin, sqrt(dx * dx + dy * dy));
  }
  return in || dmin <= ZONE_MARGIN_CM;
}

// Move the dead-reckoned position along the current heading. ticks < 0 = reversing.
void movePose(float ticks) {
  float a = objHeading * 0.0174533;
  objX += ticks * TICK_CM * cos(a);
  objY += ticks * TICK_CM * sin(a);
}

// Servo sweeps centerLeft +- half in steps of step, readings go to sweepD. Direction alternates each sweep.
void doSweep(float centerLeft, float half, float step) {
  sweepN = constrain((int)(2.0 * half / step + 0.5) + 1, 1, MAX_PTS);
  sweepTop = centerLeft + half;
  sweepStep = step;
  bool fwd = sweepFwd;
  sweepFwd = !sweepFwd;
  for (int k = 0; k < sweepN; k++) {
    int i = fwd ? k : sweepN - 1 - k;
    servoDeg = constrain(SERVO_AHEAD_DEG - sweepAngle(i), 0.0f, 180.0f);
    holdServo(k == 0 ? SERVO_FIRST_MS : SERVO_STEP_MS);
    sweepD[i] = pingFront();
    if (maskOn && ENTRY_MASK_CM > 0 && sweepD[i] >= 0 && sweepD[i] < ENTRY_MASK_CM) {
      float b = objHeading + sweepAngle(i) - 180.0;            // bearing from the entry heading, 0 = straight behind
      while (b > 180) b -= 360;
      while (b < -180) b += 360;
      if (fabs(b) <= ENTRY_MASK_DEG) sweepD[i] = -1;
    }
    if (zoneOn && sweepD[i] >= 0) {                              // hit point outside the tape: not ours
      float a = (objHeading + sweepAngle(i)) * 0.0174533;
      float r = SENSOR_AHEAD_CM + sweepD[i];
      if (!inZone(objX + r * cos(a), objY + r * sin(a))) sweepD[i] = -1;
    }
  }
  servoDeg = SERVO_AHEAD_DEG;
}

// Group the last sweep into objects and pick one.
//   expectD < 0 : the widest object, width OBJ_MIN_WIDTH_CM..OBJ_MAX_WIDTH_CM, with a flat front (OBJ_SPREAD_CM).
//   expectD >= 0: (re-aim) the widest object about expectD away, any width.
// Width = 2 * distance * tan(half the angular span). The span is the angle between the first and last
// reading, plus one step (readings only land on the grid), minus the beam width (the beam sees an
// object before and after it is straight ahead).
Found findObject(float expectD) {
  Found best = {false, 0, 0, 0};
  int i = 0;
  while (i < sweepN) {
    if (!(sweepD[i] >= OBJ_MIN_CM && sweepD[i] <= OBJ_MAX_CM)) { i++; continue; }
    int first = i, last = i, cnt = 1;
    float sum = sweepD[i], lo = sweepD[i], hi = sweepD[i];
    int j = i + 1;
    while (j < sweepN) {
      bool ok = sweepD[j] >= OBJ_MIN_CM && sweepD[j] <= OBJ_MAX_CM && fabs(sweepD[j] - sweepD[last]) <= CLUSTER_GAP_CM;
      if (ok) { last = j; sum += sweepD[j]; cnt++; lo = min(lo, sweepD[j]); hi = max(hi, sweepD[j]); j++; continue; }
      // one lost reading inside an object does not split it
      bool next = (j + 1 < sweepN) && sweepD[j + 1] >= OBJ_MIN_CM && sweepD[j + 1] <= OBJ_MAX_CM
                  && fabs(sweepD[j + 1] - sweepD[last]) <= CLUSTER_GAP_CM;
      if (!(next && sweepD[j] < 0)) break;   // only a lost echo (-1) is bridged, a far or near reading ends the object
      j++;
    }
    float d = sum / cnt;
    float span = (last - first) * sweepStep + sweepStep - CONE_DEG;
    float width = (span > 0) ? 2.0 * d * tan(span * 0.5 * 0.0174533) : 0.0;
    Serial.print(F(" [obj ")); Serial.print((int)(0.5 * (sweepAngle(first) + sweepAngle(last)))); Serial.print('@'); Serial.print((int)d);
    Serial.print(F(" w")); Serial.print((int)width); Serial.print(F(" n")); Serial.print(cnt); Serial.print(F(" s")); Serial.print((int)(hi - lo)); Serial.print(']');
    bool take;
    if (expectD < 0) take = (width >= OBJ_MIN_WIDTH_CM && width <= OBJ_MAX_WIDTH_CM && hi - lo <= OBJ_SPREAD_CM);
    else             take = (cnt >= 2 && fabs(d - expectD) <= REAIM_TOL_CM);
    if (take && (!best.ok || width > best.width)) {
      best.ok = true; best.width = width; best.dist = d;
      best.leftDeg = 0.5 * (sweepAngle(first) + sweepAngle(last));
    }
    i = last + 1;
  }
  return best;
}

void printSweep(const Found& f) {
  Serial.print(F("SWEEP "));
  for (int i = 0; i < sweepN; i++) {
    Serial.print((int)sweepAngle(i)); Serial.print(':'); Serial.print((int)sweepD[i]); Serial.print(' ');
  }
  if (f.ok) { Serial.print(F("-> left ")); Serial.print(f.leftDeg); Serial.print(F(" dist ")); Serial.print(f.dist);
              Serial.print(F(" width ")); Serial.println(f.width); }
  else Serial.println(F("-> nothing"));
}

// ---------- Object mode ----------
// Forget everything about the tournament. Used by setup() and by the simulation between runs.
void objectReset() {
  phase = START_IN_OBJECT ? PH_OBJECT : SKIP_LINE_SECTION ? PH_WALL : PH_LINE;
  wallTicks = 0; tapeAge = 1e9;
  objState = START_IN_OBJECT ? OB_SWEEP : OB_ENTER; objNext = OB_SWEEP;
  maskOn = false; zoneOn = false; objX = objY = 0; borderBack = 0; borderHits = 0; lostYaw = 0; objHeading = surveyStartHeading = 0; objStallUs = 0;
  objProgress = objTurnDone = objTurnTarget = 0;
  objDist = -1; objSinceAim = objTotal = 0; objLastF = -1; objPrint = 0;
  surveyIdx = 0; surveyYaw = 0; surveyBest.ok = false;
  turnSign = 0; turnEndTicks = 0;
  servoDeg = SERVO_AHEAD_DEG; servoUs = 0; sweepFwd = true; sweepN = 0;
}

void beginTurn(float deg, ObjState next);

void enterObjectMode() {
  phase = PH_OBJECT;
  lineMode = false;
  objState = OB_ENTER;
  objProgress = 0;
  turnSign = 0;
  maskOn = true; objStallUs = 0;
  // Frame: x along the corridor, the way the robot drove while it followed the left wall. The search arc after the
  // wall ended may have turned the robot already, so it starts with that heading (lostYaw).
  float entryYaw = constrain(lostYaw, -90.0f, 90.0f);
  objHeading = surveyStartHeading = entryYaw;
  // Where are we? The IR sensors crossed the entrance tape tapeAge ticks ago, so the axle is that far past it,
  // minus the distance from the axle to the sensors. Lateral position is assumed (ENTRY_Y_CM).
  zoneOn = ZONE_FILTER; borderBack = 0; borderHits = 0;
  float ahead = tapeAge * TICK_CM - IR_AHEAD_CM;     // along the heading
  objX = ahead * cos(objHeading * 0.0174533); objY = ENTRY_Y_CM + ahead * sin(objHeading * 0.0174533);
  // Face along the corridor again before driving in: the zone frame and the entry run then match the arena.
  objHeading = surveyStartHeading = 0;
  setMotor(L_IN1, L_IN2, ENA, 0); setMotor(R_IN1, R_IN2, ENB, 0);
  holdServo(STOP_SETTLE_MS);                          // stop first: the coast must not count as turning
  beginTurn(-entryYaw, OB_ENTER);
  servoDeg = SERVO_AHEAD_DEG;
}

// Start object mode right here, any heading, no corridor behind (the "any heading" demo and the simulation).
void objectStartDirect() {
  phase = PH_OBJECT; lineMode = false; objState = OB_SWEEP; turnSign = 0; maskOn = false; zoneOn = false;
  objHeading = surveyStartHeading = 0; surveyIdx = 0; surveyYaw = 0; surveyBest.ok = false;
}

bool objectDone() { return phase == PH_OBJECT && objState == OB_DONE; }

void beginTurn(float deg, ObjState next) {
  Serial.print(F("TURN ")); Serial.println(deg);
  objNext = next;
  objTurnTarget = deg;
  objTurnDone = 0;
  prevTL = ticksOf(true); prevTR = ticksOf(false);   // coasting during the sweep is not part of the turn
  turnSign = 0;
  objState = (fabs(deg) < TURN_SKIP_DEG) ? next : OB_TURN;
  if (objState == OB_CHARGE) { objProgress = 0; objLastF = -1; readIR(); }
}

void objectStep(float dt, float dL, float dR, uint8_t ir) {
  const float DEG_PER_TICK = 90.0 / TICKS_PER_90;   // both wheels counted: spin in place
  float travel = 0.5 * (dL + dR);
  float tl = 0, tr = 0;

  // The tape is the border of the zone. Seen while driving forward at the object: stop and back off it.
  if ((objState == OB_CHARGE || objState == OB_PUSH) && ir) {
    Serial.println(F("BORDER tape under a sensor"));
    objState = OB_BORDER; objProgress = 0; borderBack = 0;
  }

  switch (objState) {
    case OB_ENTER:
      objProgress += travel;
      movePose(travel);
      tl = tr = CHARGE_TPS * 0.8;
      if (objProgress >= ENTER_TICKS) { objState = OB_SWEEP; tl = tr = 0; turnSign = 0; }   // the spin back to the corridor heading is not part of the survey
      break;

    case OB_SWEEP: {
      // Survey: sweep, spin SPIN_DEG, sweep, ... Objects are ranked across ALL sweeps, so a decoy that
      // happens to be in front is not mistaken for the biggest one.
      drive(0, 0, dt);
      holdServo(STOP_SETTLE_MS);
      if (turnSign != 0) {                                      // heading = what we spun + what the car coasted after
        surveyYaw += turnSign * (objTurnDone + (long)(ticksOf(true) + ticksOf(false) - turnEndTicks) * DEG_PER_TICK);
        turnSign = 0;
      }
      if (surveyIdx == 0) surveyStartHeading = objHeading;
      objHeading = surveyStartHeading + surveyYaw;
      Serial.print(F("POSE x ")); Serial.print(objX); Serial.print(F(" y ")); Serial.print(objY); Serial.print(F(" heading ")); Serial.println(objHeading);
      doSweep(0, SERVO_RANGE_DEG, SWEEP_STEP_DEG);
      Found f = findObject(-1);
      printSweep(f);
      if (f.ok && (!surveyBest.ok || f.width > surveyBest.width)) {
        surveyBest = f;
        surveyBest.leftDeg = f.leftDeg + surveyYaw;           // bearing from the survey start heading
      }
      if (++surveyIdx < SURVEY_SWEEPS) {
        beginTurn(SPIN_DEG, OB_SWEEP);
      } else if (surveyBest.ok) {
        float delta = surveyBest.leftDeg - surveyYaw;           // turn from where we face now (shortest way)
        Serial.print(F("SURVEY best bearing ")); Serial.print(surveyBest.leftDeg); Serial.print(F(" facing ")); Serial.println(surveyYaw);
        while (delta > 180) delta -= 360;
        while (delta < -180) delta += 360;
        objDist = surveyBest.dist; objSinceAim = 0; objTotal = 0;
        objHeading = surveyStartHeading + surveyBest.leftDeg;   // facing the target after the turn
        surveyIdx = 0; surveyYaw = 0; surveyBest.ok = false;
        beginTurn(delta, OB_CHARGE);
      } else {
        surveyIdx = 0; surveyYaw = 0;                          // nothing anywhere: survey again
        beginTurn(SPIN_DEG, OB_SWEEP);
      }
      return;
    }

    case OB_TURN: {
      objTurnDone += (dL + dR) * DEG_PER_TICK;
      if (objTurnDone >= fabs(objTurnTarget) - TURN_COAST_DEG) {
        drive(0, 0, dt);
        turnEndTicks = ticksOf(true) + ticksOf(false);
        turnSign = objTurnTarget > 0 ? 1 : -1;
        objState = objNext;
        if (objState == OB_CHARGE) { objProgress = 0; objLastF = -1; readIR(); turnSign = 0; }   // tape crossed during the spin does not count. The charge is not part of any survey spin.
        return;
      }
      float s = constrain(fabs(objTurnTarget) - objTurnDone, OBJ_TURN_MIN_TPS, OBJ_TURN_TPS);   // slow down for the last 35 deg
      if (objTurnTarget > 0) { tl = -s; tr = s; }   // left
      else                   { tl = s;  tr = -s; }  // right
      break;
    }

    case OB_CHARGE: {
      objSinceAim += travel; objTotal += travel;
      movePose(travel);
      float f = readCm(TRIG_FRONT, ECHO_FRONT, FRONT_TIMEOUT_US);
      bool contact = (f >= 0 && f <= CONTACT_CM) || (f < 0 && objLastF >= 0 && objLastF <= BLIND_CM);
      objLastF = f;
      if (contact) { objState = OB_PUSH; objProgress = 0; }
      else if (objSinceAim >= REAIM_TICKS && (f < 0 || f > REAIM_MIN_CM)) {
        objDist = (f >= 0) ? f : max(objDist - objSinceAim, 5.0f);
        objState = OB_REAIM;
        drive(0, 0, dt);
        return;
      }
      else if (objDist >= 0 && objTotal > objDist + CHARGE_EXTRA_TICKS) { objState = OB_SWEEP; surveyIdx = 0; surveyYaw = 0; surveyBest.ok = false; drive(0, 0, dt); return; }
      if (objState == OB_CHARGE || objState == OB_PUSH) { tl = tr = CHARGE_TPS; }
      break;
    }

    case OB_REAIM: {
      drive(0, 0, dt);
      holdServo(STOP_SETTLE_MS);
      doSweep(0, REAIM_HALF_DEG, SWEEP_STEP_DEG);
      Found f = findObject(objDist);
      printSweep(f);
      objSinceAim = 0;
      if (f.ok) {
        float corr = fabs(f.leftDeg) >= REAIM_DEADBAND_DEG ? f.leftDeg : 0.0f;
        objDist = f.dist; objHeading += corr; objStallUs = 0;
        beginTurn(corr, OB_CHARGE);
      }
      else      { objState = OB_SWEEP; surveyIdx = 0; surveyYaw = 0; surveyBest.ok = false; }
      return;
    }

    case OB_PUSH:
      objProgress += travel;
      movePose(travel);
      tl = tr = CHARGE_TPS;
      if (objProgress >= PUSH_TICKS) { objState = OB_DONE; tl = tr = 0; }
      break;

    case OB_BORDER:                                  // reverse until the sensors are off the tape, plus a margin
      borderBack += travel;
      objProgress = ir ? 0.0f : objProgress + travel;
      movePose(-travel);
      tl = tr = -BORDER_BACK_TPS;
      if (objProgress >= BORDER_MARGIN_TICKS || borderBack >= BORDER_BACK_MAX_TICKS) {
        tl = tr = 0;
        if (++borderHits > BORDER_RETRIES) objState = OB_DONE;                  // the same target keeps leading to the tape: stop
        else { objState = OB_SWEEP; surveyIdx = 0; surveyYaw = 0; surveyBest.ok = false; turnSign = 0; }   // survey again from here
      }
      break;

    case OB_DONE:
      break;
  }

  // Wheels commanded but not turning: pressed against the object (or a wall). That is as far as we go.
  if ((objState == OB_CHARGE || objState == OB_PUSH) && measTps[0] < STALL_MEAS_TPS && measTps[1] < STALL_MEAS_TPS) {
    objStallUs += (unsigned long)(dt * 1000000.0);
    if (objStallUs >= OBJ_STALL_US) { objState = OB_DONE; tl = tr = 0; }
  } else objStallUs = 0;

  drive(tl, tr, dt);

  if (++objPrint >= 10) {
    objPrint = 0;
    Serial.print(F("OBJ state:")); Serial.print((int)objState);
    Serial.print(F(" F:")); Serial.print(objLastF);
    Serial.print(F(" dist:")); Serial.print(objDist);
    Serial.print(F(" tL:")); Serial.print(tl);
    Serial.print(F(" tR:")); Serial.println(tr);
  }
}

void setup() {
  pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT); pinMode(ENA, OUTPUT);
  pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(TRIG_SIDE, OUTPUT);  pinMode(ECHO_SIDE, INPUT);
  pinMode(TRIG_FRONT, OUTPUT); pinMode(ECHO_FRONT, INPUT);

  pinMode(ENC_L_PIN, INPUT);
  pinMode(ENC_R_PIN, INPUT);
  pinMode(IR_L_PIN, INPUT);
  pinMode(IR_M_PIN, INPUT);
  pinMode(IR_R_PIN, INPUT);
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
  prevPinC = PINC;
  PCICR  |= _BV(PCIE1);
  PCMSK1 |= _BV(ENC_L_BIT) | _BV(ENC_R_BIT) | IR_MASK;

  Serial.begin(115200);
  setMotor(L_IN1, L_IN2, ENA, 0);
  setMotor(R_IN1, R_IN2, ENB, 0);
  holdServo(1000);             // time to put the car down. The servo centres meanwhile.
  loopUs = micros();
}

void loop() {
  // Line mode has no ultrasonic delays, so pace it to keep the wheel PI sane.
  if (lineMode) { while (micros() - loopUs < LINE_PERIOD_US) {} }
  if (phase == PH_OBJECT) { while (micros() - loopUs < OBJ_PERIOD_US) {} }
  if (phase == PH_OBJECT || SERVO_HOLD_ALWAYS) servoKeepAlive();   // object mode drives the servo. Before that it sits ahead.

  // ---------- Time step ----------
  unsigned long nowUs = micros();
  float dt = constrain((nowUs - loopUs) / 1000000.0, 0.005, 0.2);
  loopUs = nowUs;

  // Encoder travel since the last loop. Used for turn angles and the search run.
  // Both wheels count up whatever their direction, so spins and pivots add up.
  unsigned long tL = ticksOf(true), tR = ticksOf(false);
  float dL = (float)(tL - prevTL), dR = (float)(tR - prevTR);
  prevTL = tL; prevTR = tR;
  const float DEG_PER_TICK = 90.0 / TICKS_PER_90;   // pivot on one wheel: outer wheel ticks per degree

  // ---------- Phase check ----------
  // PH_LINE: tape and no wall on the left -> line mode. Wall wins when both are present, so the two modes
  //          don't flip back and forth.
  // PH_WALL: tape (seen now or just before) and no wall on the left -> the arena entrance. Object mode for good.
  uint8_t ir = readIR();
  if (phase == PH_WALL) {
    float travel = 0.5 * (dL + dR);
    wallTicks += travel;
    tapeAge = ir ? 0.0 : tapeAge + travel;
  }
  if (!lineMode && phase != PH_OBJECT) {
    bool noWall = (missCount >= LOST_LOOPS);
    if (phase == PH_LINE) {
      enterCount = (ir && noWall) ? enterCount + 1 : 0;
      if (enterCount >= LINE_ENTER_LOOPS) enterLineMode();
    } else {
      bool tapeNear = wallTicks >= ARENA_ARM_TICKS && tapeAge <= TAPE_MEMORY_TICKS;
      enterCount = (tapeNear && noWall) ? enterCount + 1 : 0;
      if (enterCount >= LINE_ENTER_LOOPS) { enterObjectMode(); drive(0, 0, dt); }
    }
  }
  if (phase == PH_OBJECT) { objectStep(dt, dL, dR, ir); return; }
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
  } else if (missCount < NO_WALL) {
    missCount++;
  }
  bool wallLost = (missCount >= LOST_LOOPS);
  bool wallGone = (missCount >= TURN_LOST_LOOPS);   // missing long enough to trust for a turn decision
  if (wallLost) { haveSide = false; dFilt = 0; }

  // Search bookkeeping: run straight first, then arc. Cleared whenever the wall is back.
  if (!wallLost || state != FOLLOW) { searchTicks = SEARCH_ARC_FIRST ? SEARCH_STRAIGHT_TICKS : 0.0f; searchYaw = 0; }   // armed: the first arc starts at once
  else {
    searchTicks += 0.5 * (dL + dR);
    searchYaw   += (dR - dL) * DEG_PER_TICK;
    if (searchYaw >= SEARCH_ARC_MAX_DEG) { searchTicks = 0; searchYaw = 0; }   // arc done, straight again
  }

  if (!wallLost) lostYaw = 0;
  else if (state == FOLLOW) lostYaw += (dR - dL) * DEG_PER_TICK;

  // ---------- State change ----------
  if (state == FOLLOW && front < FRONT_TURN_CM) {
    state = wallGone ? TURN_L : TURN_R;        // no left wall -> left, otherwise right
    turnYaw = 0; turnMinDeg = TURN_MIN_DEG; clearCount = 0;
  } else if (state == TURN_L || state == TURN_R) {
    turnYaw += (dL + dR) * DEG_PER_TICK;
    clearCount = (front >= FRONT_CLEAR_CM) ? clearCount + 1 : 0;
    if (clearCount >= TURN_CLEAR_LOOPS && turnYaw >= turnMinDeg) {
      state = FOLLOW;
      haveSide = false;                        // car has rotated, restart side history
      dFilt = 0;
      missCount = 0;
    }
  } else if (state == BACKUP && (long)(micros() - backupEndUs) >= 0) {
    state = recoverRight ? TURN_R : TURN_L;    // backed out: spin away from what we hit
    turnYaw = 0; turnMinDeg = RECOVER_TURN_DEG; clearCount = 0;
  }

  // ---------- Base speed: slows as the front gets close ----------
  float t = constrain((front - FRONT_TURN_CM) / (SLOW_START_CM - FRONT_TURN_CM), 0.0, 1.0);
  float speed = MIN_TPS + t * (CRUISE_TPS - MIN_TPS);

  // ---------- Behaviour ----------
  float tl = speed, tr = speed, steer = 0;

  if (state == BACKUP) {
    tl = -BACKUP_TPS;
    tr = -BACKUP_TPS;
  } else if (state == TURN_L) {
    tl = TURN_TPS * TURN_INNER_FRAC;
    tr = TURN_TPS;
  } else if (state == TURN_R) {
    tl = TURN_TPS;
    tr = TURN_TPS * TURN_INNER_FRAC;
  } else if (wallLost) {
    if (searchTicks >= SEARCH_STRAIGHT_TICKS) tl = speed * SEARCH_INNER_FRAC;   // arc left to find the wall
    // else: straight, so a short gap or notch is crossed without turning
  } else if (haveSide) {
    float err = constrain(sideF - TARGET_CM, -ERR_MAX_CM, ERR_MAX_CM);   // + = too far
    if (fabs(err) < DEADBAND_CM) err = 0;
    steer = constrain(KP * err + KD * dFilt, -STEER_MAX, STEER_MAX);     // + = steer left
    tl = max(speed - steer, 0.0f);
    tr = max(speed + steer, 0.0f);
  }

  // ---------- Wedged? Wheels commanded, nothing turning -> back out ----------
  bool commanded = (fabs(tl) > STALL_CMD_TPS || fabs(tr) > STALL_CMD_TPS);
  if (state != BACKUP && commanded && measTps[0] < STALL_MEAS_TPS && measTps[1] < STALL_MEAS_TPS) {
    stallUs += (unsigned long)(dt * 1000000.0);
    if (stallUs >= STALL_US) {
      state = BACKUP;
      // First recovery spins right (away from the left wall). Wedged again within RECOVER_RETRY_US
      // means that side is blocked too, so try the other side.
      recoverRight = (lastRecoverUs != 0 && micros() - lastRecoverUs < RECOVER_RETRY_US) ? !recoverRight : true;
      lastRecoverUs = micros();
      backupEndUs = micros() + BACKUP_US;
      stallUs = 0;
      tl = -BACKUP_TPS; tr = -BACKUP_TPS;
    }
  } else {
    stallUs = 0;
  }

  drive(tl, tr, dt);

  // ---------- Debug ----------
  if (++printCount >= 5) {
    printCount = 0;
    Serial.print(state == BACKUP ? "BACKUP" : state == TURN_L ? "TURN_L" : state == TURN_R ? "TURN_R" : wallLost ? "SEARCH" : "FOLLOW");
    Serial.print(" S:");  Serial.print(sideF);
    Serial.print(" dS:"); Serial.print(dFilt);
    Serial.print(" F:");  Serial.print(front);
    Serial.print(" tL:"); Serial.print(tl);
    Serial.print(" tR:"); Serial.print(tr);
    Serial.print(" wL:"); Serial.print(measTps[0]);
    Serial.print(" wR:"); Serial.println(measTps[1]);
  }
}
