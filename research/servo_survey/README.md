# Servo survey approach (simulated, not the tournament robot)

This is a second object-detection design I built and tested on a PC before the tournament. The robot that
competed uses the lane sweep in [`robot/tournament_final`](../../robot/tournament_final/tournament_final.ino)
instead. This design is kept because the simulation and its notes are useful on their own.

Layout:

- `wall_line_follower/wall_line_follower.ino` is the sketch (line, then wall, then object).
- `sim/` runs that exact sketch against a fake robot and fake corridors on a PC.
- The servo and sensor test is in [`tools/servo_sweep_test`](../../tools/servo_sweep_test/servo_sweep_test.ino).

## Run the simulation (no robot needed)

```
sim/run_tests.sh --strict          # 20 random runs per scenario, exit code 1 if any run fails
sim/run_tests.sh --seeds 200 --dropout 0.10 --maxtps 60
```

It needs only `g++`. Scenarios: straight corridor, notch in the left wall, 120 degree right turn, left
wall missing for 40 cm (a pocket) and 100 cm (a room), 90 degree corners, 30 degree bends, the left wall ending with an open room (the robot must turn at once). A run fails if the robot is stuck
against a wall for more than 2 s, or (for goal scenarios) does not reach the goal in time.
The turn-in scenarios depend on the real wheel speed: measure `MAX_TPS` before trusting them. Every bug fixed in the sketch has a scenario that failed before the fix.

The robot size in `sim/sim.cpp` is an estimate (22 x 17 cm body, 19.5 cm track, 1.02 cm per tick).
Measure your robot and edit the constants at the top of that file.

## Wall mode behaviour (V_1)

- Left wall lost (V_3): arc left at once (`SEARCH_ARC_FIRST = true`), `SEARCH_STRAIGHT_TICKS` is 0, so the arc is continuous until the wall is seen again (as requested, to be fine tuned later). In the sim this costs reliability: notch 70 of 100, 40 cm pocket and side corridors 94 to 96 of 100. Set `SEARCH_STRAIGHT_TICKS` to 20 for the stair-step version (`SEARCH_ARC_MAX_DEG` (30) of arc, then 20 straight, repeat): it passes about 99 to 100 percent and cannot circle forever. The price: it also turns into every gap or notch in the wall instead of crossing it. To cross gaps again, set `SEARCH_ARC_FIRST = false` (V_2 behaviour: straight first) and `SEARCH_STRAIGHT_TICKS` to about 50.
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
6. `OB_BORDER` (V_3): white tape under any IR sensor while charging or pushing means the border of the zone. The robot stops, reverses until the sensors are off the tape plus `BORDER_MARGIN_TICKS` (10), then surveys again. After `BORDER_RETRIES` (2) repeats it stops. It never drives out of the zone on purpose.
7. `OB_DONE`: stop.

### Zone filter (V_3)

The sonar sees walls and objects beyond the tape. The zone is a regular hexagon (120 degree corners). The robot follows the wall, ends up pointing at one corner of the hexagon (the entrance) and drives in along the line through the middle. The robot dead-reckons its position from the encoders in this frame: origin at the entrance corner, x along the robot's heading when it sees the tape, y to the left. There is no turn at the entrance, because that heading is already the right one. Any echo whose hit point is outside the hexagon plus `ZONE_MARGIN_CM` (10) is ignored, so nothing outside the tape can become the target. Objects touching the tape count as inside.

- The shape is `ZONE_R_CM` (70, the middle-to-corner distance, 60 to 80 cm). **Measure it.** `ZONE_FILTER = false` switches the filter off.
- Start position: the tape was crossed `tapeAge` ticks ago and the IR sensors are `IR_AHEAD_CM` ahead of the axle. The lateral start is assumed on the axis (`ENTRY_Y_CM`). Measure `TICK_CM`, `IR_AHEAD_CM` and `SENSOR_AHEAD_CM`.
- Position error is a few cm. In the sim it is about 5 to 8 cm at the first sweep. That is why objects less than 15 cm outside the tape can still get through. The margin cannot be raised much: objects on the tape must stay valid targets.
- Not active in the "any heading" demo (`START_IN_OBJECT`): there is no corridor, so the start position is unknown. Only the tape hook protects that mode.
- The tape hook alone is not perfect: the IR sensors sit 7 cm apart but the body is 17 cm wide. When the robot meets the tape at about 35 degrees, a front corner is already about 5 cm over it. The sim counts overhang above 5 cm as leaving the zone. When the robot is forced to charge at objects outside the tape without the zone filter, 13 of 100 runs overhang that far (the hook is off: 99 of 100). With the zone filter on, the robot does not pick such targets.

Servo: signal on A5, 0 degrees = left, 90 = ahead, 180 = right. The sketch makes the pulse itself, so Timer1 and PWM on pins 9 and 10 (the motor enables) are not touched. Pulses go out only in object mode (`SERVO_HOLD_ALWAYS = false`), so line and wall timing is unchanged. Set it to true if the servo drifts in wall mode.

To demo "any heading": set `START_IN_OBJECT = true`, put the robot in the arena at any angle, power on.

### Simulation of object mode

`sim/run_tests.sh` also runs the arena scenarios. The arena is the hexagon of the V_3 photo (70 cm middle-to-corner, corridor ending at one corner), with the big box near the middle and two decoys near the far edge. Scenarios: tape 8 cm before, 5 cm after and 15 cm past the end of the left wall, tape stripes in the corridor (must be ignored), random start poses and headings just inside the entrance (with and without flat room walls), and the two V_3 scenarios: wide boxes outside the tape (the zone filter must ignore them: 94 percent with it, 27 percent without) and the same boxes with no zone filter (only the tape hook can keep the robot in). A run passes when the robot stops after touching the big box and never touched a decoy. A run also fails if a front corner passes more than 5 cm beyond the tape centre line. The last two lines test only the sweep: how often the big box is found and how far off its angle is.

V_3 numbers (300 seeds): tape 5 or 15 cm after the wall end 93 to 94 percent, stripes 93, any heading 70 to 75, tape 8 cm before the wall end only 52 percent. In that last case the robot surveys from 30 cm in front of the big box, which then looks narrow, and the survey often picks a decoy: this is the known width-estimate limit below, and it shows up with the photo layout (the big box near, decoys far). Continuous left arc: notch 71, 40 cm pocket and side corridors 95 (with `SEARCH_STRAIGHT_TICKS` = 20: about 99 to 100).

Known limit: an ultrasonic sensor with a 15 to 25 degree beam can tell a 28 cm box from a 12 cm box only roughly. In the sim the robot picks the right box in about 80 to 85 percent of random poses, and about 95 percent when it comes in through the corridor. Those numbers come from a guessed beam model. Use `servo_sweep_test` on the real robot, then tune `CONE_DEG`, `OBJ_MIN_WIDTH_CM`, `OBJ_MAX_WIDTH_CM` and `SWEEP_STEP_DEG`. Objects closer than about 25 cm look narrower than they are.

Not covered by the sim: line mode (no line scenarios), the real servo and its speed, real beam width, `MAX_TPS` and the other open measurements.
