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
void digitalWrite(int pin, int v) { pinState[pin] = v; }
void analogWrite(int pin, int v) { pwmState[pin] = v; }

// ------------------------------------------------------------------ world
struct Seg { double x1, y1, x2, y2; };
struct World {
  std::vector<Seg> walls;
  double x0, y0, th0;
  std::function<bool(double, double)> goal;
  double timeLimit;
  double minPass = 1.0;       // strict mode: required pass fraction
  bool survive = false;       // pass = nothing wedged for the whole run (no goal to reach)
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
#define SKETCH_PATH "../wall_line_follower.ino"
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
    for (auto& s : W->walls) {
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
  else                  d = echoCm(FRONT_X, 0, 0);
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

static void physicsStep(double dt) {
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
static World gap40() {            // a 40 cm hole in the left wall, like the gaps between your boxes
  World w; w.x0 = 20; w.y0 = Y_START; w.th0 = 0; w.timeLimit = 18;
  wall(w, 0, 20, 150, 20); wall(w, 190, 20, 400, 20); wall(w, 0, -20, 400, -20);
  w.goal = [](double x, double) { return x > 300; };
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
static World branch40() { return branch(40); }
static World branch60() { return branch(60); }

struct Scenario { const char* name; World (*make)(); };
static Scenario SCEN[] = {
  {"straight corridor", straight}, {"25x20 notch in left wall", windowStep},
  {"120 deg right turn", turn120}, {"left wall gone 100 cm", gap100},
  {"left wall gone 40 cm", gap40}, {"90 deg right corner", corner90R},
  {"90 deg left corner", corner90L}, {"30 deg left bend", bendL30}, {"30 deg right bend", bendR30},
  {"side corridor 40 (turn in)", branch40}, {"side corridor 60 (turn in)", branch60},
};

struct Result { bool goal = false, wedged = false; double t = 0, blockedMax = 0; };

static Result runOne(const World& w, int seed, FILE* trace) {
  World world = w; W = &world;
  rng.seed(seed);
  rb = Robot(); rb.x = w.x0; rb.y = w.y0; rb.th = w.th0;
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
  setup();
  Result r;
  double nextTrace = 0;
  while (simT < w.timeLimit) {
    loop();
    if (trace && simT >= nextTrace) {
      nextTrace += 0.05;
      int st = lineMode ? 4 : (IS_BACKUP ? 5 : state != FOLLOW ? (state == TURN_L ? 1 : 2) : (missCount >= LOST_LOOPS ? 3 : 0));
      fprintf(trace, "%.3f,%.2f,%.2f,%.4f,%d\n", simT, rb.x, rb.y, rb.th, st);
    }
    if (wedged) break;
    if (w.goal(rb.x, rb.y)) { r.goal = true; break; }
  }
  r.wedged = wedged; r.t = simT; r.blockedMax = blockedMax;
  if (getenv("SIM_DEBUG") && !r.goal) printf("   end: x=%.0f y=%.0f th=%.0f pwm L%d R%d v %.1f %.1f front=%.0f side=%.1f miss=%d state=%d lastFront=%.0f\n", rb.x, rb.y, rb.th*57.3, pwmState[ENA], pwmState[ENB], rb.vl, rb.vr, lastFront, sideF, missCount, (int)state, lastFront);
  return r;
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
  }
  int failedScen = 0;
  printf("%-28s %6s %7s %8s\n", "scenario", "pass", "wedged", "timeout");
  for (auto& sc : SCEN) {
    if (only && !strstr(sc.name, only)) continue;
    World w = sc.make();
    int pass = 0, wed = 0, tout = 0;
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
      if (r.goal || (w.survive && !r.wedged)) pass++; else if (r.wedged) wed++; else tout++;
      if (verbose && !r.goal && !(w.survive && !r.wedged)) printf("   seed %d: %s at t=%.1f\n", s, r.wedged ? "WEDGED" : "TIMEOUT", r.t);
    }
    printf("%-28s %3d/%-3d %7d %8d\n", sc.name, pass, seeds, wed, tout);
    if ((double)pass / seeds < w.minPass) failedScen++;
  }
  return strict ? (failedScen ? 1 : 0) : 0;
}
