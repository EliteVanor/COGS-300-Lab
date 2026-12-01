# COGS-300-Lab

Cogs 300 Lab. Line following + left wall following robot (Arduino Uno).

## Files

- `wall_line_follower.ino` is the robot sketch.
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
