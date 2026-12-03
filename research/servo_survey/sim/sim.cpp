// Host-side simulation of wall_line_follower.ino (wall mode).
//
// It compiles the REAL sketch against a fake Arduino, a fake robot and a fake world, then
// drives the sketch's own setup()/loop(). Nothing in the sketch is copied or edited here.
//
// Build + run:  sim/run_tests.sh
//
// ROBOT SIZE IS ESTIMATED from the photos. Measure yours and edit the constants below:
//   body 22 x 17 cm, axle 9 cm from the rear, 1.02 cm per encoder tick (6.5 cm wheel, 20 ticks),
//   effective track 19.5 cm (matches TICKS_PER_90 = 30 in the sketch).
#include <algorithm>
#include <cstring>
#include <functional>
#include <random>
#include <string>
#include <vector>

#include "arduino_shim.h"

// ------------------------------------------------------------------ robot constants (estimates)
static const double CM_PER_TICK = 1.02;
static const double TRACK_CM    = 19.5;
static const double BODY_FRONT = 13, BODY_REAR = -9, BODY_HALF_W = 8.5;   // relative to the axle centre
static const double SIDE_X = 3.0, SIDE_Y = 8.5;                            // left ultrasonic
static const double FRONT_X = 13.0;                                        // front ultrasonic
static double MAX_TPS_TRUE = 80.0;       // real wheel speed at PWM 255 (right motor). Sketch assumes 80.
static const double LEFT_PWM_FULL = 215.0;   // left motor reaches the same speed at this PWM
static const double PWM_DEAD = 60.0;     // below this PWM the wheel does not turn
static const double MOTOR_TAU = 0.08;    // s

// front sensor servo (software pulse on A5, see SERVO_PIN in the sketch) and the three IR line sensors
static const double SERVO_SPEED_DPS = 450.0;     // about 0.13 s per 60 degrees
static const double IR_X = 12.0, IR_Y = 3.5;     // IR sensors: ahead of the axle, left / middle / right
static const double TAPE_HALF_W_CM = 1.25;       // white tape is 2.5 cm wide

// sensor imperfections
static double DROPOUT = 0.03;            // chance a ultrasonic read returns nothing
static const double NOISE_CM = 0.3;
static const double MAX_INCIDENCE_DEG = 40.0;   // beyond this a flat wall reflects the ping away
static const double MIN_RANGE_CM = 2.0;

// ------------------------------------------------------------------ fake Arduino
volatile uint8_t PINC = 0xFF, PCICR = 0, PCMSK1 = 0;
SerialStub Serial;
static int pinState[32], pwmState[32];

static uint64_t g_us = 0, physUs = 0;
static bool inIsr = false;
static void advance(uint64_t us);
unsigned long micros() {
  if (inIsr) return (unsigned long)physUs;
  advance(4);
  return (unsigned long)g_us;
}
void delay(unsigned long ms) { advance(ms * 1000ULL); }
void delayMicroseconds(unsigned int us) { advance(us); }
void pinMode(int, int) {}
static double servoCmd = 90, servoPos = 90;      // degrees: 0 = left, 90 = ahead, 180 = right
static uint64_t servoRise = 0;
void digitalWrite(int pin, int v) {
  if (pin == A5) {                                // the sketch bit-bangs the servo: measure the pulse width
    if (v) servoRise = g_us;
    else {
      double us = (double)(g_us - servoRise);
      if (us >= 400 && us <= 2600) servoCmd = std::min(180.0, std::max(0.0, (us - 500.0) / 1900.0 * 180.0));
    }
  }
  pinState[pin] = v;
}
void analogWrite(int pin, int v) { pwmState[pin] = v; }

// ------------------------------------------------------------------ world
struct Seg { double x1, y1, x2, y2; };
struct Poly { std::vector<std::pair<double, double>> p; bool big = false; };
struct World {
  std::vector<Seg> walls;
  std::vector<Poly> objs;       // objects the robot may push: they do not block it, only echo
  std::vector<Seg> tape;        // white tape: seen by the IR sensors
  std::vector<Seg> targets;     // walls + object edges, built per run (what the ultrasonics hit)
  int startPhase = 0;           // 0 line, 1 wall, 2 object (starts at the first sweep)
  bool randomPose = false;
  double px0 = 0, px1 = 0, py0 = 0, py1 = 0;   // random pose box
  double x0, y0, th0;
  std::function<bool(double, double)> goal;
  double timeLimit;
  double minPass = 1.0;       // strict mode: required pass fraction
  bool survive = false;       // pass = nothing wedged for the whole run (no goal to reach)
  std::vector<std::pair<double, double>> zone;   // the taped area (polygon). Empty = no zone check.
  double failX = 1e9;         // the run fails as soon as the robot passes this x
  double maxLeft = -1;        // strict mode: the scenario fails if more than this fraction of runs leave the zone (-1 = not checked)
  bool stayOnly = false;      // pass = the run ends (robot stops) and the robot never left the zone, whatever it pushed
};

struct Robot { double x = 0, y = 0, th = 0, vl = 0, vr = 0; double accL = 0, accR = 0; };
static Robot rb;
static World* W = nullptr;
static std::mt19937 rng;
static double blockedFor = 0, blockedMax = 0;
static bool wedged = false;
static double simT = 0;

static void isrCall();
#ifdef LEGACY_SKETCH
#define IS_BACKUP false
#else
#define IS_BACKUP (state == BACKUP)
#endif
#ifndef SKETCH_PATH
#define SKETCH_PATH "../wall_line_follower/wall_line_follower.ino"
#endif
#include SKETCH_PATH
static void isrCall() { inIsr = true; isr_PCINT1_vect(); inIsr = false; }

static bool segInter(double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy) {
  double d1x = bx - ax, d1y = by - ay, d2x = dx - cx, d2y = dy - cy;
  double den = d1x * d2y - d1y * d2x;
  if (fabs(den) < 1e-12) return false;
  double t = ((cx - ax) * d2y - (cy - ay) * d2x) / den;
  double u = ((cx - ax) * d1y - (cy - ay) * d1x) / den;
  return t >= 0 && t <= 1 && u >= 0 && u <= 1;
}

static void corners(double x, double y, double th, double c[4][2]) {
  double xs[4] = {BODY_FRONT, BODY_FRONT, BODY_REAR, BODY_REAR};
  double ys[4] = {BODY_HALF_W, -BODY_HALF_W, -BODY_HALF_W, BODY_HALF_W};
  for (int i = 0; i < 4; i++) {
    c[i][0] = x + xs[i] * cos(th) - ys[i] * sin(th);
    c[i][1] = y + xs[i] * sin(th) + ys[i] * cos(th);
  }
}

static bool collides(double x, double y, double th) {
  double c[4][2];
  corners(x, y, th, c);
  for (auto& s : W->walls)
    for (int i = 0; i < 4; i++) {
      int j = (i + 1) % 4;
      if (segInter(c[i][0], c[i][1], c[j][0], c[j][1], s.x1, s.y1, s.x2, s.y2)) return true;
    }
  return false;
}

// Ultrasonic: a few rays inside a +-12 degree cone. A ray only returns if it meets the wall
// close to head-on, otherwise a flat wall bounces the ping away.
static double echoCm(double lx, double ly, double rel) {
  double ox = rb.x + lx * cos(rb.th) - ly * sin(rb.th);
  double oy = rb.y + lx * sin(rb.th) + ly * cos(rb.th);
  double best = 1e9;
  for (int k = -3; k <= 3; k++) {
    double a = rb.th + rel + k * (4.0 * M_PI / 180.0);
    double dx = cos(a), dy = sin(a);
    for (auto& s : W->targets) {
      double ex = s.x2 - s.x1, ey = s.y2 - s.y1;
      double den = dx * ey - dy * ex;
      if (fabs(den) < 1e-12) continue;
      double t = ((s.x1 - ox) * ey - (s.y1 - oy) * ex) / den;
      double u = ((s.x1 - ox) * dy - (s.y1 - oy) * dx) / den;
      if (t <= 0 || u < 0 || u > 1) continue;
      double len = sqrt(ex * ex + ey * ey);
      double cosInc = fabs(dx * (-ey / len) + dy * (ex / len));
      if (cosInc < cos(MAX_INCIDENCE_DEG * M_PI / 180.0)) continue;
      best = std::min(best, t);
    }
  }
  if (best > 400 || best < MIN_RANGE_CM) return -1;
  return best;
}

long pulseIn(int pin, int, unsigned long timeoutUs) {
  double d;
  if (pin == ECHO_SIDE) d = echoCm(SIDE_X, SIDE_Y, M_PI / 2);
  else                  d = echoCm(FRONT_X, 0, (90.0 - servoPos) * M_PI / 180.0);
  std::uniform_real_distribution<double> U(0, 1);
  std::normal_distribution<double> N(0, NOISE_CM);
  if (d > 0 && U(rng) < DROPOUT) d = -1;
  if (d > 0) d += N(rng);
  if (d <= 0) { advance(timeoutUs); return 0; }
  unsigned long us = (unsigned long)(d * 2.0 / 0.0343);
  if (us > timeoutUs) { advance(timeoutUs); return 0; }
  advance(us);
  return (long)us;
}

// ------------------------------------------------------------------ physics (1 ms steps)
static double motorTarget(int in1, int in2, int en, double full) {
  int dir = (pinState[in1] && !pinState[in2]) ? 1 : (!pinState[in1] && pinState[in2]) ? -1 : 0;
  int pwm = pwmState[en];
  if (dir == 0 || pwm < PWM_DEAD) return 0;
  return dir * MAX_TPS_TRUE * pwm / full;
}

static void tickPin(int bit) {
  PINC |= _BV(bit);  isrCall();
  PINC &= ~_BV(bit); isrCall();
}

static bool inPoly(const Poly& po, double x, double y) {
  bool in = false;
  for (size_t i = 0, j = po.p.size() - 1; i < po.p.size(); j = i++) {
    double xi = po.p[i].first, yi = po.p[i].second, xj = po.p[j].first, yj = po.p[j].second;
    if (((yi > y) != (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi) + xi)) in = !in;
  }
  return in;
}
static bool hitBig = false, hitDecoy = false, leftZone = false;
static double leftMax = 0;   // deepest excursion outside the tape centre line (front corners), cm
static const double ZONE_TOL_CM = 5.0;   // overhang that still counts as inside. The tape is 2.5 cm wide. The IR sensors sit only 7 cm apart but the body is 17 cm wide, so when the robot meets the tape at 35 degrees a front corner is already about 5 cm over it

static double distToSeg(double px, double py, const Seg& s) {
  double ex = s.x2 - s.x1, ey = s.y2 - s.y1;
  double t = ((px - s.x1) * ex + (py - s.y1) * ey) / (ex * ex + ey * ey);
  t = std::max(0.0, std::min(1.0, t));
  return hypot(px - (s.x1 + t * ex), py - (s.y1 + t * ey));
}

// Update the IR pins from the tape and fire the pin-change interrupt like the hardware does.
static void updateIR() {
  if (W->tape.empty()) return;
  const int bits[3] = {IR_L_BIT, IR_M_BIT, IR_R_BIT};
  const double ys[3] = {IR_Y, 0, -IR_Y};
  uint8_t pins = PINC;
  for (int k = 0; k < 3; k++) {
    double x = rb.x + IR_X * cos(rb.th) - ys[k] * sin(rb.th);
    double y = rb.y + IR_X * sin(rb.th) + ys[k] * cos(rb.th);
    bool tape = false;
    for (auto& t : W->tape) if (distToSeg(x, y, t) <= TAPE_HALF_W_CM) { tape = true; break; }
    bool level = IR_TAPE_LOW ? !tape : tape;
    if (level) pins |= _BV(bits[k]); else pins &= ~_BV(bits[k]);
  }
  if (pins != PINC) { PINC = pins; isrCall(); }
}

static void physicsStep(double dt) {
  double dservo = SERVO_SPEED_DPS * dt;
  servoPos += std::max(-dservo, std::min(dservo, servoCmd - servoPos));
  double tl = motorTarget(L_IN1, L_IN2, ENA, LEFT_PWM_FULL);
  double tr = motorTarget(R_IN1, R_IN2, ENB, 255.0);
  double a = 1.0 - exp(-dt / MOTOR_TAU);
  rb.vl += (tl - rb.vl) * a;
  rb.vr += (tr - rb.vr) * a;

  double vL = rb.vl * CM_PER_TICK, vR = rb.vr * CM_PER_TICK;
  double v = 0.5 * (vL + vR), w = (vR - vL) / TRACK_CM;
  double nth = rb.th + w * dt;
  double nx = rb.x + v * cos(0.5 * (rb.th + nth)) * dt;
  double ny = rb.y + v * sin(0.5 * (rb.th + nth)) * dt;

  bool moving = fabs(tl) > 1 || fabs(tr) > 1;
  bool stalled = false;
  // Blocked straight ahead? Scrape along if there is real rotation or travel left to use, else stall.
  if (!collides(nx, ny, nth)) { rb.x = nx; rb.y = ny; rb.th = nth; }
  else if (fabs(w) > 0.3 && !collides(rb.x, rb.y, nth)) { rb.th = nth; }          // rotate only
  else if (fabs(v) > 1.0 && !collides(nx, ny, rb.th)) { rb.x = nx; rb.y = ny; }   // slide only
  else stalled = true;

  if (stalled) { rb.vl = rb.vr = 0; }     // motors stall against the wall, no ticks
  else {
    rb.accL += fabs(rb.vl) * dt;
    rb.accR += fabs(rb.vr) * dt;
    while (rb.accL >= 1) { rb.accL -= 1; tickPin(ENC_L_BIT); }
    while (rb.accR >= 1) { rb.accR -= 1; tickPin(ENC_R_BIT); }
  }

  updateIR();
  {
    double fx = rb.x + BODY_FRONT * cos(rb.th), fy = rb.y + BODY_FRONT * sin(rb.th);
    for (auto& o : W->objs) if (inPoly(o, fx, fy)) { if (getenv("SIM_SERIAL") && !(o.big ? hitBig : hitDecoy)) printf("HIT big=%d at front (%.0f,%.0f) robot (%.0f,%.0f) t=%.2f\n", (int)o.big, fx, fy, rb.x, rb.y, simT); if (o.big) hitBig = true; else hitDecoy = true; }
  }

  if (!W->zone.empty() && phase == PH_OBJECT && objState != OB_ENTER) {   // front corners and front sensor must stay inside the tape
    Poly zp; zp.p = W->zone;
    double c[4][2]; corners(rb.x, rb.y, rb.th, c);
    if (!inPoly(zp, c[0][0], c[0][1]) || !inPoly(zp, c[1][0], c[1][1])) {
      double ex = 1e9;                         // how far outside the tape centre line, cm
      for (int k = 0; k < 2; k++) {
        if (inPoly(zp, c[k][0], c[k][1])) continue;
        for (size_t i = 0; i < W->zone.size(); i++) {
          size_t j = (i + 1) % W->zone.size();
          Seg sg = {W->zone[i].first, W->zone[i].second, W->zone[j].first, W->zone[j].second};
          ex = std::min(ex, distToSeg(c[k][0], c[k][1], sg));
        }
      }
      leftMax = std::max(leftMax, ex);
      if (ex > ZONE_TOL_CM) leftZone = true;
    }
  }
  if (stalled && moving) { blockedFor += dt; blockedMax = std::max(blockedMax, blockedFor); }
  else blockedFor = 0;
  if (blockedFor > 2.0) wedged = true;   // the sketch gets 2 s to free itself
  simT += dt;
}

static void advance(uint64_t us) {
  g_us += us;
  while (physUs + 1000 <= g_us) { physUs += 1000; physicsStep(0.001); }
}

// ------------------------------------------------------------------ scenarios
static void wall(World& w, double x1, double y1, double x2, double y2) { w.walls.push_back({x1, y1, x2, y2}); }
static const double Y_START = 3.5;   // 8 cm from a left wall at y = 20

static World straight() {
  World w; w.x0 = 20; w.y0 = Y_START; w.th0 = 0; w.timeLimit = 18;
  wall(w, 0, 20, 400, 20); wall(w, 0, -20, 400, -20);
  w.goal = [](double x, double) { return x > 330; };
  return w;
}
static World windowStep() {       // 25 x 20 cm notch in the left wall (your image, top left)
  World w; w.x0 = 20; w.y0 = Y_START; w.th0 = 0; w.timeLimit = 18;
  wall(w, 0, 20, 150, 20); wall(w, 150, 20, 150, 40); wall(w, 150, 40, 175, 40);
  wall(w, 175, 40, 175, 20); wall(w, 175, 20, 400, 20); wall(w, 0, -20, 400, -20);
  w.goal = [](double x, double) { return x > 300; };
  w.minPass = 0.5;            // V_3: continuous left arc (SEARCH_STRAIGHT_TICKS = 0) enters the notch on purpose: 70 of 100 (99 with 20). Misses are timeouts inside the notch.
  return w;
}
static World turn120() {          // corridor turns right by 120 degrees (your image, top right)
  World w; w.x0 = 20; w.y0 = Y_START; w.th0 = 0; w.timeLimit = 25;
  double dx = -0.5094, dy = -0.8605;
  wall(w, 0, 20, 155, 20);
  wall(w, 155, 20, 155 + dx * 190, 20 + dy * 190);
  wall(w, 0, -20, 85, -20);
  wall(w, 85, -20, 85 + dx * 140, -20 + dy * 140);
  w.goal = [](double, double y) { return y < -100; };
  return w;
}
static World gap100() {           // left side opens into a big room for 100 cm (your image, bottom)
  World w; w.x0 = 20; w.y0 = Y_START; w.th0 = 0; w.timeLimit = 20; w.survive = true;
  wall(w, 0, 20, 150, 20); wall(w, 250, 20, 400, 20); wall(w, 0, -20, 400, -20);
  wall(w, 0, 20, 0, 140); wall(w, 400, 20, 400, 140); wall(w, 0, 140, 400, 140);
  w.goal = [](double, double) { return false; };
  return w;
}
static World gap40() {            // a 40 cm hole in the left wall leading into a 100 cm deep pocket, like the gaps between your boxes.
  // V_3: the robot turns into the gap at once (left-hand rule). It follows the pocket walls, comes back out and carries on.
  World w; w.x0 = 20; w.y0 = Y_START; w.th0 = 0; w.timeLimit = 40;
  wall(w, 0, 20, 150, 20); wall(w, 190, 20, 400, 20); wall(w, 0, -20, 400, -20);
  wall(w, 150, 20, 150, 120); wall(w, 190, 20, 190, 120); wall(w, 150, 120, 190, 120);
  w.goal = [](double x, double) { return x > 300; };
  w.minPass = 0.8;
  return w;
}
static World corner90R() {        // inside right corner: wall ahead, corridor continues to the right
  World w; w.x0 = 20; w.y0 = Y_START; w.th0 = 0; w.timeLimit = 25;
  wall(w, 0, 20, 200, 20); wall(w, 200, 20, 200, -300);
  wall(w, 0, -20, 160, -20); wall(w, 160, -20, 160, -300);
  w.goal = [](double, double y) { return y < -120; };
  return w;
}
static World corner90L() {        // left wall ends, corridor turns left
  World w; w.x0 = 20; w.y0 = Y_START; w.th0 = 0; w.timeLimit = 25;
  wall(w, 0, 20, 160, 20); wall(w, 160, 20, 160, 300);
  wall(w, 0, -20, 200, -20); wall(w, 200, -20, 200, 300);
  w.goal = [](double, double y) { return y > 120; };
  return w;
}
static World bend30(int sgn) {    // gentle 30 degree bend, +1 = left, -1 = right (angled boxes in the photo)
  World w; w.x0 = 20; w.y0 = Y_START; w.th0 = 0; w.timeLimit = 25;
  double c = cos(30 * M_PI / 180), s = sgn * sin(30 * M_PI / 180), t = tan(15 * M_PI / 180);
  double L = 200;
  // inner wall corner is pulled back, outer wall corner pushed forward (mitre)
  double leftX  = 150 - sgn * 20 * t, rightX = 150 + sgn * 20 * t;
  wall(w, 0, 20, leftX, 20);   wall(w, leftX, 20, leftX + L * c, 20 + L * s);
  wall(w, 0, -20, rightX, -20); wall(w, rightX, -20, rightX + L * c, -20 + L * s);
  w.goal = [c](double x, double) { return x > 150 + 120 * c; };
  return w;
}
static World bendL30() { return bend30(1); }
static World bendR30() { return bend30(-1); }

static World branch(double width) {   // side corridor off the left wall. The robot must turn into it (left-hand rule).
  World w; w.x0 = 20; w.y0 = Y_START; w.th0 = 0; w.timeLimit = 25;
  double x1 = 150, x2 = 150 + width;
  wall(w, 0, 20, x1, 20); wall(w, x1, 20, x1, 300); wall(w, x2, 20, x2, 300);
  wall(w, x2, 20, 450, 20); wall(w, 0, -20, 450, -20);
  w.goal = [](double, double y) { return y > 100; };
  w.minPass = 0.8;            // no look-ahead: a wide side corridor is not always entered cleanly
  return w;
}
static World branch40() { World w = branch(40); w.minPass = 0.8; return w; }   // V_3: continuous arc, 96 of 100 (main V_2 passed 196 of 200)
static World branch60() { World w = branch(60); w.minPass = 0.8; return w; }   // V_3: continuous arc, 94 of 100 (100 with SEARCH_STRAIGHT_TICKS = 20)

// ---------- arena (object detection) ----------
// White tape hexagon (120 degree corners, 70 cm middle-to-corner), with its entrance corner at x = ax.
// One big hexagonal box and two decoys that are closer to the entrance than the big one.
static void addPoly(World& w, std::vector<std::pair<double, double>> p, bool big) {
  Poly po; po.p = p; po.big = big; w.objs.push_back(po);
}
static void addBox(World& w, double cx, double cy, double side, double rot, bool big) {
  std::vector<std::pair<double, double>> p;
  for (int k = 0; k < 4; k++) {
    double a = rot + M_PI / 4 + k * M_PI / 2, r = side / sqrt(2.0);
    p.push_back({cx + r * cos(a), cy + r * sin(a)});
  }
  addPoly(w, p, big);
}
static void addHex(World& w, double cx, double cy, double radius, double rot, bool big) {
  std::vector<std::pair<double, double>> p;
  for (int k = 0; k < 6; k++) p.push_back({cx + radius * cos(rot + k * M_PI / 3), cy + radius * sin(rot + k * M_PI / 3)});
  addPoly(w, p, big);
}
static void arenaTape(World& w, double ax) {
  // Regular hexagon, 120 degree corners, middle-to-corner 70 cm. The corridor ends at one corner (x = 0), the robot
  // arrives pointing at it and the heading runs through the middle.
  const double R = 70, H = 0.866 * R;
  double px[6] = {0, 0.5 * R, 1.5 * R, 2 * R, 1.5 * R, 0.5 * R}, py[6] = {0, -H, -H, 0, H, H};
  for (int i = 0; i < 6; i++) {
    int j = (i + 1) % 6;
    w.tape.push_back({ax + px[i], py[i], ax + px[j], py[j]});
  }
  // Zone for the "did it leave" check: the hexagon plus the open corridor in front of its corner.
  double yc = 20, xc = yc / (H / (0.5 * R));            // where the corridor wall line meets the hexagon arm
  double zx[9] = {-80, -80, xc, 0.5 * R, 1.5 * R, 2 * R, 1.5 * R, 0.5 * R, xc}, zy[9] = {-yc, yc, yc, H, H, 0, -H, -H, -yc};
  w.zone.clear();
  for (int i = 0; i < 9; i++) w.zone.push_back({ax + zx[i], zy[i]});
}
static void arenaObjects(World& w, double ax) {
  // Like the photo: the big one near the middle, two decoys near the far tape edge.
  addHex(w, ax + 105, -15, 16, 0.3, true);       // the big one: about 28 cm flat to flat
  addBox(w, ax + 118, 42, 8, 0.4, false);       // tall thin tower
  addBox(w, ax + 82, 50, 12, 0.2, false);        // small box
}
static World arenaEntry(double wallEnd, double tapeX, bool stripes) {
  World w; w.x0 = 20; w.y0 = Y_START; w.th0 = 0; w.timeLimit = 90; w.startPhase = 1;
  wall(w, 0, 20, wallEnd, 20); wall(w, 0, -20, std::max(wallEnd, tapeX) + 5, -20);
  arenaTape(w, tapeX); arenaObjects(w, tapeX);
  if (stripes) {   // tape across the corridor before the entrance: must be ignored
    w.tape.push_back({60, -20, 60, 20});
    w.tape.push_back({140, -20, 140, 20});
  }
  w.maxLeft = 0.03;
  w.minPass = 0.8;      // 93 to 95 percent at 300 seeds. Failures: the width estimate picks a decoy.
  w.goal = [](double, double) { return false; };
  return w;
}
static World arenaTapeBefore() { World w = arenaEntry(200, 192, false); w.minPass = 0.3; return w; }   // 52 percent at 300 seeds. The big box ends up 30 cm from the survey spot and looks narrow (README known limit)
static World arenaTapeAfter()  { return arenaEntry(200, 205, false); }
static World arenaTapeFar()    { return arenaEntry(200, 215, false); }
static World arenaStripes()    { return arenaEntry(200, 205, true); }

static World arenaAnyAngle(bool roomWall) {   // start anywhere in the arena, any heading, at the first sweep
  World w; w.timeLimit = 90; w.startPhase = 2; w.randomPose = true;
  double ax = 200;
  arenaTape(w, ax); arenaObjects(w, ax);
  if (roomWall) {                                // a flat room wall 105 cm to the side, and one behind the entrance
    wall(w, ax - 20, -125, ax + 200, -125);
    wall(w, ax - 20, 125, ax + 200, 125);
  }
  w.maxLeft = 0.03;
  w.minPass = 0.60;     // 70 percent at 300 seeds. Known limit: sonar cannot always tell a 28 cm box from a 12 cm box (see README)
  w.px0 = ax + 30; w.px1 = ax + 60; w.py0 = -20; w.py1 = 20;     // just inside the entrance corner, any heading
  w.goal = [](double, double) { return false; };
  return w;
}
static World arenaAny()     { return arenaAnyAngle(false); }
static World arenaAnyWall() { World w = arenaAnyAngle(true); w.minPass = 0.5; return w; }   // flat walls 35 cm away look like objects. 75 percent at 300 seeds

static void outsideClutter(World& w, double ax) {   // more than 15 cm outside the hexagon (margin is 10), wider than the big box
  addBox(w, ax - 5, -80, 38, 0.0, false);
  addBox(w, ax - 5, 80, 38, 0.0, false);
  addBox(w, ax + 45, -105, 38, 0.0, false);
  addBox(w, ax + 45, 105, 38, 0.0, false);
}
// Things outside the tape. A big box beside the entrance, beyond the slanted tape edge (the sonar sees it, the robot must not go there).
static World arenaOutside() {
  World w = arenaEntry(200, 205, false);
  w.minPass = 0.85;                               // with the zone filter 94 percent, without it 27 percent
  outsideClutter(w, 205);                        // wide boxes beyond the tape arms and edges, 70 to 110 cm from the entry pose
  return w;
}
// Same, but the robot starts inside (no corridor, no zone filter): only the border hook can keep it inside.
static World arenaBorderHook() {
  World w = arenaAnyAngle(false);
  outsideClutter(w, 200);
  w.stayOnly = true; w.minPass = 0.7; w.maxLeft = 0.25;   // 87 percent, 13 percent overhang more than 5 cm: the sensors are 7 cm apart, the body is 17 cm wide, so an oblique hit is late. The zone filter keeps the robot off such targets.
  return w;
}
// Left wall ends and the room opens: the robot must start turning at once (y > 12 before x > 175).
static World wallEndsTurn() {
  World w; w.x0 = 20; w.y0 = Y_START; w.th0 = 0; w.timeLimit = 12;
  wall(w, 0, 20, 150, 20); wall(w, 0, -20, 400, -20);
  w.failX = 170;          // the side sensor sees the wall end at about x = 157. Straight-first would not have turned 20 degrees by x = 170.
  w.goal = [](double, double) { return rb.th > 0.35; };   // already turned 20 degrees
  return w;
}

struct Scenario { const char* name; World (*make)(); };
static Scenario SCEN[] = {
  {"straight corridor", straight}, {"25x20 notch in left wall", windowStep},
  {"120 deg right turn", turn120}, {"left wall gone 100 cm", gap100},
  {"left wall gone 40 cm", gap40}, {"90 deg right corner", corner90R},
  {"90 deg left corner", corner90L}, {"30 deg left bend", bendL30}, {"30 deg right bend", bendR30},
  {"side corridor 40 (turn in)", branch40}, {"side corridor 60 (turn in)", branch60},
  {"arena: tape before wall end", arenaTapeBefore}, {"arena: tape after wall end", arenaTapeAfter},
  {"arena: tape 15 cm past wall", arenaTapeFar}, {"arena: tape stripes in corridor", arenaStripes},
  {"arena: any heading", arenaAny}, {"arena: any heading + walls", arenaAnyWall},
  {"arena: box outside the tape", arenaOutside}, {"arena: border hook (stay in)", arenaBorderHook},
  {"left wall ends: turn at once", wallEndsTurn},
};

struct Result { bool goal = false, wrong = false, wedged = false, left = false; double t = 0, blockedMax = 0; };

static Result runOne(const World& w, int seed, FILE* trace) {
  World world = w; W = &world;
  rng.seed(seed);
  world.targets = world.walls;
  for (auto& o : world.objs)
    for (size_t i = 0; i < o.p.size(); i++) {
      size_t j = (i + 1) % o.p.size();
      world.targets.push_back({o.p[i].first, o.p[i].second, o.p[j].first, o.p[j].second});
    }
  rb = Robot(); rb.x = w.x0; rb.y = w.y0; rb.th = w.th0;
  if (w.randomPose) {   // anywhere in the box, any heading, not on top of an object
    std::uniform_real_distribution<double> UX(w.px0, w.px1), UY(w.py0, w.py1), UT(-M_PI, M_PI);
    for (int tries = 0; tries < 100; tries++) {
      rb.x = UX(rng); rb.y = UY(rng); rb.th = UT(rng);
      bool clear = true;
      for (auto& o : world.objs) {
        double cx = 0, cy = 0;
        for (auto& pt : o.p) { cx += pt.first / o.p.size(); cy += pt.second / o.p.size(); }
        if (hypot(rb.x - cx, rb.y - cy) < 25) clear = false;
      }
      if (clear) break;
    }
  }
  servoCmd = servoPos = 90; servoRise = 0; hitBig = hitDecoy = leftZone = false; leftMax = 0;
  g_us = physUs = 0; simT = 0; wedged = false; blockedFor = blockedMax = 0;
  memset(pinState, 0, sizeof pinState); memset(pwmState, 0, sizeof pwmState);
  PINC = 0xFF;                                   // all IR sensors high = no tape
  // reset sketch globals that carry state between runs
  state = FOLLOW; lineMode = false; haveSide = false;
#ifdef LEGACY_SKETCH            // the sketch as it was before the V_1 fixes (for before/after runs)
  missCount = LOST_LOOPS;
#else
  missCount = NO_WALL;
  prevTL = prevTR = 0; turnYaw = 0; turnMinDeg = TURN_MIN_DEG; clearCount = 0;
  searchTicks = searchYaw = 0; stallUs = backupEndUs = 0; lastRecoverUs = 0; recoverRight = true; lastDir[0] = lastDir[1] = 0;
#endif
  lastFront = 999; frontMisses = 0; sideF = prevSide = dFilt = 0;
  lastTickL = lastTickR = periodL = periodR = ticksL = ticksR = 0;
  measTps[0] = measTps[1] = integ[0] = integ[1] = 0; enterCount = 0;
  if (getenv("SIM_SERIAL")) printf("START x=%.0f y=%.0f th=%.0f\n", rb.x, rb.y, rb.th * 57.3);
  objectReset();
  phase = (Phase)w.startPhase;
  if (w.startPhase == 2) objectStartDirect();
  setup();
  Result r;
  double nextTrace = 0;
  while (simT < w.timeLimit) {
    loop();
    if (getenv("SIM_SERIAL") && phase == PH_OBJECT) { static int lastSt = -1; if ((int)objState != lastSt) { lastSt = (int)objState; printf("HDG t=%.2f state=%d x=%.0f y=%.0f th=%.0f\n", simT, lastSt, rb.x, rb.y, rb.th * 57.3); } }
    if (trace && simT >= nextTrace) {
      nextTrace += 0.05;
      int st = phase == PH_OBJECT ? 10 + (int)objState : lineMode ? 4 : (IS_BACKUP ? 5 : state != FOLLOW ? (state == TURN_L ? 1 : 2) : (missCount >= LOST_LOOPS ? 3 : 0));
      fprintf(trace, "%.3f,%.2f,%.2f,%.4f,%d\n", simT, rb.x, rb.y, rb.th, st);
    }
    if (wedged) break;
    if (rb.x > w.failX) break;
    if (w.goal(rb.x, rb.y)) { r.goal = true; break; }
    if (w.startPhase && objectDone()) {            // object runs end when the robot stops. Right object, only that one?
      r.goal = w.stayOnly ? !leftZone : (hitBig && !hitDecoy && !leftZone); r.wrong = !r.goal;
      break;
    }
  }
  if (getenv("SIM_SERIAL") && leftMax > 0) printf("LEFT ZONE by %.1f cm at most (tape centre line)%s\n", leftMax, leftZone ? "  <-- OUT" : "");
  r.wedged = wedged; r.left = leftZone; r.t = simT; r.blockedMax = blockedMax;
  if (getenv("SIM_DEBUG") && !r.goal) printf("   end: x=%.0f y=%.0f th=%.0f pwm L%d R%d v %.1f %.1f front=%.0f side=%.1f miss=%d state=%d lastFront=%.0f\n", rb.x, rb.y, rb.th*57.3, pwmState[ENA], pwmState[ENB], rb.vl, rb.vr, lastFront, sideF, missCount, (int)state, lastFront);
  return r;
}

// ------------------------------------------------------------------ sweep tests
// Put the robot somewhere, sweep once, compare with the truth. No driving.
struct SweepProbe { bool found = false; double err = 0, trueLeft = 0, width = 0; bool inWindow = false; };
static SweepProbe probeSweep(World& world, double x, double y, double th, bool print) {
  W = &world;
  world.targets = world.walls;
  const Poly* big = nullptr;
  for (auto& o : world.objs) {
    if (o.big) big = &o;
    for (size_t i = 0; i < o.p.size(); i++) {
      size_t j = (i + 1) % o.p.size();
      world.targets.push_back({o.p[i].first, o.p[i].second, o.p[j].first, o.p[j].second});
    }
  }
  rb = Robot(); rb.x = x; rb.y = y; rb.th = th;
  memset(pinState, 0, sizeof pinState); memset(pwmState, 0, sizeof pwmState);   // wheels off: the last scenario may have left them running
  servoCmd = servoPos = 90; servoRise = 0; servoDeg = 90; sweepFwd = true;
  g_us = physUs = 0; simT = 0;
  doSweep(0, SERVO_RANGE_DEG, SWEEP_STEP_DEG);
  Found f = findObject(-1);
  if (print) printSweep(f);
  SweepProbe r;
  double cx = 0, cy = 0;
  for (auto& pt : big->p) { cx += pt.first / big->p.size(); cy += pt.second / big->p.size(); }
  double a = atan2(cy - y, cx - x) - th;
  while (a > M_PI) a -= 2 * M_PI;
  while (a < -M_PI) a += 2 * M_PI;
  r.trueLeft = a * 180 / M_PI;
  r.inWindow = fabs(r.trueLeft) <= 45.0 && hypot(cx - x, cy - y) <= OBJ_MAX_CM - 10;   // whole object well inside the window
  r.found = f.ok; r.width = f.width;
  if (f.ok) r.err = f.leftDeg - r.trueLeft;
  return r;
}

// Many random poses: how often is the biggest object found, and how far off is its angle?
static bool angleTest(int n, bool roomWall) {
  World w = roomWall ? arenaAnyAngle(true) : arenaAnyAngle(false);
  rng.seed(1);
  std::uniform_real_distribution<double> UX(w.px0, w.px1), UY(w.py0, w.py1), UT(-M_PI, M_PI);
  int tested = 0, found = 0, wrongObj = 0;
  double sumAbs = 0, maxAbs = 0;
  for (int i = 0; i < n; i++) {
    double x = UX(rng), y = UY(rng), th = UT(rng);
    // keep clear of the objects
    bool clear = true;
    for (auto& o : w.objs) {
      double cx = 0, cy = 0;
      for (auto& pt : o.p) { cx += pt.first / o.p.size(); cy += pt.second / o.p.size(); }
      if (hypot(x - cx, y - cy) < 25) clear = false;
    }
    if (!clear) continue;
    SweepProbe r = probeSweep(w, x, y, th, false);
    if (!r.inWindow) continue;
    if (getenv("SIM_ANGLE_DEBUG") && !(r.found && fabs(r.err) < 20)) {
      printf("FAIL pose x=%.0f y=%.0f th=%.0f trueLeft=%.0f found=%d err=%.1f: ", x, y, th * 57.3, r.trueLeft, r.found, r.err);
      probeSweep(w, x, y, th, true);
    }
    tested++;
    if (r.found && fabs(r.err) < 20) { found++; sumAbs += fabs(r.err); maxAbs = std::max(maxAbs, fabs(r.err)); }
    else if (r.found) wrongObj++;
  }
  printf("%-32s tested %3d  found %3d (%.0f%%)  wrong object %d  angle error mean %.1f max %.1f deg\n",
         roomWall ? "sweep angle (room walls)" : "sweep angle", tested, found, tested ? 100.0 * found / tested : 0.0,
         wrongObj, found ? sumAbs / found : 0.0, maxAbs);
  // Regression bar, not a goal: the sim's beam is wide and specular, so near and similar-size objects confuse the width estimate.
  return tested > 0 && found >= 0.70 * tested && (sumAbs / std::max(found, 1)) <= 9.0;
}

int main(int argc, char** argv) {
  int seeds = 20;
  const char* traceDir = nullptr;
  bool strict = false, verbose = false;
  int traceSeed = 0;
  const char* only = nullptr;
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--seeds") && i + 1 < argc) seeds = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--trace") && i + 1 < argc) traceDir = argv[++i];
    else if (!strcmp(argv[i], "--maxtps") && i + 1 < argc) MAX_TPS_TRUE = atof(argv[++i]);
    else if (!strcmp(argv[i], "--dropout") && i + 1 < argc) DROPOUT = atof(argv[++i]);
    else if (!strcmp(argv[i], "--traceseed") && i + 1 < argc) traceSeed = atoi(argv[++i]);
    else if (!strcmp(argv[i], "--only") && i + 1 < argc) only = argv[++i];
    else if (!strcmp(argv[i], "--verbose")) verbose = true;
    else if (!strcmp(argv[i], "--strict")) strict = true;
    else if (!strcmp(argv[i], "--angle")) {      // only the sweep angle tests
      bool a = angleTest(1500, false), b = angleTest(1500, true);
      return (a && b) ? 0 : 1;
    }
    else if (!strcmp(argv[i], "--probe") && i + 3 < argc) {      // --probe x y heading_deg : one printed sweep in the arena
      World w = arenaAnyAngle(false);
      probeSweep(w, atof(argv[i + 1]), atof(argv[i + 2]), atof(argv[i + 3]) * M_PI / 180, true);
      return 0;
    }
  }
  int failedScen = 0;
  printf("%-32s %6s %7s %8s %6s %5s\n", "scenario", "pass", "wedged", "timeout", "wrong", "left");
  for (auto& sc : SCEN) {
    if (only && !strstr(sc.name, only)) continue;
    World w = sc.make();
    int pass = 0, wed = 0, tout = 0, wrong = 0, left = 0;
    for (int s = 0; s < seeds; s++) {
      FILE* tr = nullptr;
      if (traceDir && s == traceSeed) {
        std::string p = std::string(traceDir) + "/" + sc.name + ".csv";
        for (auto& ch : p) if (ch == ' ') ch = '_';
        tr = fopen(p.c_str(), "w");
        if (tr) fprintf(tr, "t,x,y,th,state\n");
        FILE* wf = fopen((p.substr(0, p.size() - 4) + ".walls.csv").c_str(), "w");
        if (wf) { for (auto& sg : w.walls) fprintf(wf, "%.1f,%.1f,%.1f,%.1f\n", sg.x1, sg.y1, sg.x2, sg.y2); fclose(wf); }
      }
      Result r = runOne(w, s, tr);
      if (tr) fclose(tr);
      if (r.left) left++;
      if (r.goal || (w.survive && !r.wedged)) pass++; else if (r.wedged) wed++; else if (r.wrong) wrong++; else tout++;
      if (verbose && !r.goal && !(w.survive && !r.wedged)) printf("   seed %d: %s at t=%.1f (hitBig=%d hitDecoy=%d)\n", s, r.wedged ? "WEDGED" : r.wrong ? "WRONG" : "TIMEOUT", r.t, hitBig, hitDecoy);
    }
    printf("%-32s %3d/%-3d %7d %8d %6d %5d\n", sc.name, pass, seeds, wed, tout, wrong, left);
    if ((double)pass / seeds < w.minPass || (w.maxLeft >= 0 && left > std::max(1.0, w.maxLeft * seeds))) failedScen++;
  }
  if (!only) {
    if (!angleTest(1500, false)) failedScen++;
    if (!angleTest(1500, true)) failedScen++;
  }
  return strict ? (failedScen ? 1 : 0) : 0;
}
