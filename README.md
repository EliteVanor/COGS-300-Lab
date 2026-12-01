# COGS-300-Lab

Cogs 300 Lab. Line following, left wall following and object detection robot (Arduino Uno).

## Files

- `wall_line_follower.ino` is the robot sketch (line, then wall, then object).
- `servo_sweep_test/servo_sweep_test.ino` tests the servo and the front sensor on their own. Run it first.
- `sim/` is a PC simulation that runs the real sketch against a fake robot and fake corridors.

## Run the simulation (no robot needed)

```
sim/run_tests.sh --strict          # 20 random runs per scenario, exit code 1 if any run fails
sim/run_tests.sh --seeds 200 --dropout 0.10 --maxtps 60
```

It needs only `g++`. Scenarios: straight corridor, notch in the left wall, 120 degree right turn, left
wall missing for 40 and 100 cm, 90 degree corners, 30 degree bends. A run fails if the robot is stuck
against a wall for more than 2 s, or (for goal scenarios) does not reach the goal in time.
The turn-in scenarios depend on the real wheel speed: measure `MAX_TPS` before trusting them. Every bug fixed in the sketch has a scenario that failed before the fix.

The robot size in `sim/sim.cpp` is an estimate (22 x 17 cm body, 19.5 cm track, 1.02 cm per tick).
Measure your robot and edit the constants at the top of that file.

## Wall mode behaviour (V_1)

- Left wall lost: drive straight `SEARCH_STRAIGHT_TICKS` (10), then arc left `SEARCH_ARC_MAX_DEG` (30), repeat. It turns into side openings and never circles forever. Set `SEARCH_STRAIGHT_TICKS` to about 50 to cross gaps instead.
- Front blocked: spin in place (not a pivot on one wheel). The turn ends after `TURN_MIN_DEG` and 2 clear front readings.
- Wedged (wheels commanded, not turning for `STALL_US`): back up, spin, carry on.
- A left reading beyond `WALL_MAX_CM` (24) is "no wall".

## Object detection (V_2)

Tournament order: line, then wall, then object. The sketch tracks it in `phase`:

- `PH_LINE` is the start. Line mode and wall mode alternate as before.
- `PH_WALL` starts the first time line mode hands over to the left wall.
- `PH_OBJECT` starts at the arena entrance and never ends. The entrance is white tape seen while the left wall is lost, after `ARENA_ARM_TICKS` (100) of wall following. Tape seen up to `TAPE_MEMORY_TICKS` (30) before the wall ended counts too. Tape before the arming distance is ignored.

Object mode, in order:

1. `OB_ENTER`: drive `ENTER_TICKS` into the arena.
2. `OB_SWEEP`: survey. Sweep the servo +-80 degrees in 5 degree steps, spin 90 degrees, sweep again, 4 times (all 360 degrees, so any heading works). Readings that are close in distance form one object. Its width is `2 * distance * tan(span / 2)`, with the beam width (`CONE_DEG`) removed from the span. The widest object of the whole survey is the target. Echoes close behind the entry heading are ignored (corridor walls, `ENTRY_MASK_*`).
3. `OB_TURN`: spin in place (encoder ticks, the short way) to face the target. The spin slows down near the end, and the coast after it is measured and counted.
4. `OB_CHARGE`: drive at the target. Every `REAIM_TICKS` stop, sweep +-25 degrees and correct the heading (`OB_REAIM`). Target lost: new survey.
5. `OB_PUSH`: front reads 3 cm or less (or the echo vanishes inside the blind zone): push `PUSH_TICKS` more. Wheels stalled for 0.6 s counts as done too.
6. `OB_DONE`: stop. A hook for "stay inside the white lines" is marked in `OB_CHARGE`.

Servo: signal on A5, 0 degrees = left, 90 = ahead, 180 = right. The sketch makes the pulse itself, so Timer1 and PWM on pins 9 and 10 (the motor enables) are not touched. Pulses go out only in object mode (`SERVO_HOLD_ALWAYS = false`), so line and wall timing is unchanged. Set it to true if the servo drifts in wall mode.

To demo "any heading": set `START_IN_OBJECT = true`, put the robot in the arena at any angle, power on.

### Simulation of object mode

`sim/run_tests.sh` also runs the arena scenarios: tape before, after and 30 cm past the end of the left wall, tape stripes in the corridor (must be ignored), and random start poses and headings inside the arena (with and without flat room walls). A run passes when the robot stops after touching the big box and never touched a decoy. The last two lines test only the sweep: how often the big box is found and how far off its angle is.

Known limit: an ultrasonic sensor with a 15 to 25 degree beam can tell a 28 cm box from a 12 cm box only roughly. In the sim the robot picks the right box in about 80 to 85 percent of random poses, and about 95 percent when it comes in through the corridor. Those numbers come from a guessed beam model. Use `servo_sweep_test` on the real robot, then tune `CONE_DEG`, `OBJ_MIN_WIDTH_CM`, `OBJ_MAX_WIDTH_CM` and `SWEEP_STEP_DEG`. Objects closer than about 25 cm look narrower than they are.

Not covered by the sim: line mode (no line scenarios), the real servo and its speed, real beam width, `MAX_TPS` and the other open measurements.
