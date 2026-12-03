// Servo + front ultrasonic test. Run this first, with the wheels off the ground (or the motors unplugged).
//
// The servo sweeps from 80 degrees left to 80 degrees right and back, 5 degrees at a time.
// For each angle it prints  "<angle left> <distance cm>"  on Serial at 115200 baud (-1 = no echo).
// Angle: + = left of ahead, 0 = ahead, - = right. Servo angle 0 = left, 90 = ahead, 180 = right.
//
// What to check:
//   1. The sensor points straight ahead at angle 0. If not, the servo horn is mounted off centre.
//   2. + really is left. If the sensor moves right, swap SERVO_MIN_US and SERVO_MAX_US.
//   3. Put a box in front. Note the angle range where it shows a distance. The span minus the box's
//      angular size is the beam width: put it in CONE_DEG in wall_line_follower/wall_line_follower.ino.
//   4. Put the 28 cm object, then the small ones, at 40 and 70 cm. Note the width numbers
//      the main sketch would compute. Tune OBJ_MIN_WIDTH_CM / OBJ_MAX_WIDTH_CM from this.
//
// Same pins and the same software servo pulse as wall_line_follower.ino (no Servo library, so
// the motor PWM on pins 9 and 10 is not touched).

const int SERVO_PIN = A5;
const int SERVO_MIN_US = 500;       // 0 degrees = left
const int SERVO_MAX_US = 2400;      // 180 degrees = right
const int TRIG_FRONT = 13, ECHO_FRONT = 12;
const float STEP_DEG = 5.0;
const float RANGE_DEG = 80.0;

float servoDeg = 90;

void servoPulse() {
  long us = SERVO_MIN_US + (long)((SERVO_MAX_US - SERVO_MIN_US) * servoDeg / 180.0);
  digitalWrite(SERVO_PIN, HIGH);
  delayMicroseconds((unsigned int)us);
  digitalWrite(SERVO_PIN, LOW);
}

void holdServo(unsigned long ms) {
  unsigned long t0 = micros();
  while (micros() - t0 < ms * 1000UL) { servoPulse(); delay(18); }
}

float readCm() {
  digitalWrite(TRIG_FRONT, LOW);  delayMicroseconds(5);
  digitalWrite(TRIG_FRONT, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_FRONT, LOW);
  long d = pulseIn(ECHO_FRONT, HIGH, 7000);
  if (d == 0) return -1;
  return d * 0.0343 / 2.0;
}

void setup() {
  pinMode(SERVO_PIN, OUTPUT);
  pinMode(TRIG_FRONT, OUTPUT);
  pinMode(ECHO_FRONT, INPUT);
  Serial.begin(115200);
  servoDeg = 90;
  holdServo(1000);
}

void loop() {
  static bool leftToRight = true;
  int n = (int)(2 * RANGE_DEG / STEP_DEG + 0.5) + 1;
  Serial.println("SWEEP");
  for (int k = 0; k < n; k++) {
    int i = leftToRight ? k : n - 1 - k;
    float left = RANGE_DEG - i * STEP_DEG;
    servoDeg = 90 - left;
    holdServo(k == 0 ? 300 : 50);
    float d = readCm();
    if (d < 0) { delay(20); d = readCm(); }
    Serial.print(left); Serial.print(' '); Serial.println(d);
  }
  leftToRight = !leftToRight;
  servoDeg = 90;
  holdServo(1500);
}
