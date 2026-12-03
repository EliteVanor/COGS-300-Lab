# COGS 300 Lab: autonomous tournament robot

Arduino Uno robot that placed **top 4** in the COGS 300 tournament at UBC (2026W1 term).

It follows a left wall through a corridor, follows a white tape line, then drives lane by lane across a taped
zone until it finds an object and pushes it. All of it runs on one Arduino sketch with no human input.

**Competition code:** [`robot/tournament_final/tournament_final.ino`](robot/tournament_final/tournament_final.ino)

## What the robot does

```
start ──► WALL MODE ◄──────────► LINE MODE
          hold 9.5 cm from        follow white tape with
          the left wall           3 IR sensors
              │                       │
              └──── after 55 s, all 3 IR sensors see tape ────┐
                                                              ▼
                                                      OBJECT MODE
                                       lane sweep across the zone, then bump
```

1. **Wall mode.** A side ultrasonic sensor holds the robot about 9.5 cm from the left wall with a PD controller.
   When the wall disappears, the robot arcs left until it finds the wall again. When the front is blocked, it
   pivots (left if there is no left wall, right if there is one).
2. **Line mode.** Starts when any IR sensor sees white tape. Steering comes from the 3 sensors (middle only is
   straight, side only is a hard turn). If the line is lost, the robot pivots toward the side where it last saw it,
   which handles 90 degree corners and sharper. If the left wall shows up, it goes back to wall mode.
3. **Object mode.** Starts the first time all 3 IR sensors see tape after 55 s. The robot does not search for the
   object. It drives straight lanes across the zone like mowing a lawn, 40 cm apart, because the object is 50 cm
   wide and so one lane always crosses it. Tape under an IR sensor ends a lane, and the robot pivots to the next
   lane. When the front sonar reads 6 cm or less twice in a row, it pushes the object for 12 wheel ticks (or until
   both wheels stall) and stops.

## Why it works

- **Encoder speed control.** Each wheel runs feedforward plus a PI loop on encoder ticks per second, so the robot
  drives straight and turns by a known distance even though the two motors are not matched (the left motor needs
  PWM 215 for the speed the right motor reaches at 255).
- **Fast loop.** Only the side ultrasonic runs in line mode, and the IR sensors and encoders share one pin-change
  interrupt. Tape is caught even while the sonar is waiting for an echo.
- **Hand-made servo pulse.** The front sonar sits on a servo. The Arduino `Servo` library takes Timer1 and
  breaks PWM on pins 9 and 10 (the motor enables), so the sketch makes the pulse itself.
- **No reversing assumptions.** The single-channel encoders cannot tell direction, so the wheels never reverse.

## Hardware

| Part | Use |
|---|---|
| Arduino Uno | Runs the sketch |
| 2 DC motors with a dual H-bridge driver | Differential drive (pins 2 to 5, PWM on 9 and 10) |
| 2 single-channel wheel encoders | Wheel speed and distance (A0, A1) |
| 3 TCRT5000 IR modules | Tape detection (A2, A3, A4) |
| 2 ultrasonic sensors | Side (pins 6, 7) for the wall, front (pins 12, 13) for objects |
| 1 hobby servo (A5) | Points the front sonar |

My teammates built the robot. I wrote the code.

## Setup and tuning

1. Open `robot/tournament_final/tournament_final.ino` in the Arduino IDE and upload it to an Uno.
2. Measure and set these for your own robot (all are constants near the top of the sketch): `MAX_TPS`,
   `TICKS_PER_CM`, `TICKS_PER_90`, `TARGET_CM`, `OBJECT_WIDTH_CM`, `OBJ_ARM_MS`.
3. To check the servo and front sensor before a run, use [`tools/servo_sweep_test`](tools/servo_sweep_test/servo_sweep_test.ino).

## Repo map

| Folder | Contents |
|---|---|
| [`robot/`](robot/tournament_final/tournament_final.ino) | The competition code |
| [`tools/`](tools/servo_sweep_test/servo_sweep_test.ino) | Servo and sonar test sketch |
| [`research/servo_survey/`](research/servo_survey/README.md) | A different object-detection design with a PC simulation (needs only `g++`) |
| [`archive/`](archive/README.md) | Earlier versions and variants, with notes on how each differs |

## Design notes

- I did not use the servo survey design (sweep the sonar, estimate object width) in the competition. A 15 to 25
  degree sonar beam judges width only roughly, so it picks the right object about 80 to 85 percent of the time in
  my simulation (the beam model is a guess). The lane sweep needs no width estimate. The cost is that it
  has to cover the zone lane by lane. The survey design is in `research/servo_survey/` with its simulation and results.
- The simulation covers wall mode and the survey design. It does **not** cover the final lane sweep or line mode.
  Those parts were not simulated.

## Credit

Code: [EliteVanor](https://github.com/EliteVanor). Robot build: three teammates.
