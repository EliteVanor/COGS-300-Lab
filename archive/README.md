# Archive

Older code, kept to show how the robot changed. Nothing here is the competition code.
The competition code is [`robot/tournament_final`](../robot/tournament_final/tournament_final.ino).

## `tournament_variants/`

| File | How it differs from the final code |
|---|---|
| `besttournament.ino` | Lane turn at the end of a lane is 90 degrees (final: 120). Wall-mode speeds are not scaled (final: `WALL_SLOW = 0.85`). |
| `besttournament_Slowed.ino` | Has `WALL_SLOW = 0.85` like the final code, but the lane turn is still 90 degrees (final: 120). |
| `tournament_scan_and_aim/` | An earlier object mode: stop, sweep the servo 0 to 180 degrees, pick the widest object, turn to it, drive at it and bump it. Replaced by the lane sweep, which does not depend on the sonar judging object width. |

## `earlier_versions/`

| File | What it is |
|---|---|
| `best_yet.ino` | Line following plus left wall following, before any object detection existed. |
