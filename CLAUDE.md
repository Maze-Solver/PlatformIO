# Maze Solver – handoff notes for Claude Code

Course project EE4360 (Univ. of Moratuwa): an autonomous robot solves Section A (4x4), follows a line
across a bridge, then solves Section B (9x9). The firmware targets an Arduino Mega 2560 and is built with PlatformIO.

## Working rules (from the user)
- Work only on the user's branch `harish`. Do NOT use or merge teammates' code on `origin/main`.
- Make small, targeted edits to `src/main.cpp`. It contains hardware-tuned constants, so don't rewrite it wholesale.
- Do not commit. The user commits personally, because the viva checks each student's commit history.
- Explain your opinion first, then change code when asked.

## Build
```
~/.platformio/penv/Scripts/pio.exe run -e megaatmega2560
```
There is no host C++ compiler on this machine, so logic can't be simulated off-robot. Verify by building and reviewing.
The `gyro_calibration` / `ir_calibration` envs in `platformio.ini` are broken: they point to files not in `src/`.

## Competition rules that constrain the code (from Maze_Solver.pdf, not in the repo)
- Tiles are 25 cm. Section A is 4x4 and Section B is 9x9. The floor is black and the walls are white.
- START is a full-white tile at ANY position and orientation in A. FINISH is a full-white tile in B.
- Bridge-out = a corner tile of A. The tile before it has a 9 cm white square with a 3 cm black centre
  (approach marker). The bridge tiles are white with a 3 cm black line. The bridge slope is under 35°.
- No reprogramming during trials. Only switches, speed settings, sensors and batteries may change.
- There are 3 runs and the best time counts, with 8 min per run. Re-entering START aborts that attempt.
- Lighting varies, so fixed IR thresholds are risky.
- Mid evaluation: Section A + bridge exit (18), line following onto bridge (6), stability (6).

## Hardware / pins (see top of main.cpp)
BTS7960 drivers L(2,3,EN 22,23) R(4,5,EN 24,25, reversed); HC-SR04 F(30,31) L(32,33) R(34,35);
encoders on 18/19 (CHANGE, A channel only); MPU6050 gyro Z over I2C; 8-channel analog IR on A0–A7.

## Current firmware: `src/main.cpp` V56 (uncommitted as of 2026-12-07)
- Attempt 1 explores, proves the shortest path, saves the map to EEPROM, then hands off to the line follower.
  Attempts 2 and 3 replay the saved route. Send `R` over serial while stopped to clear EEPROM.
- Relative 7x7 map frame, so any start pose works. The white START cell is ignored for marker detection.
- **V56 changes made in this session:**
  1. Flood-fill exploration: `floodFillDirection()` and helpers, above `selectNextDirection()`.
     - Phase 1 (exit unknown): targets are unvisited cells, with corners first once the extent is known (`EXIT_AT_CORNER`).
     - Phase 2 (exit known): targets are unresolved cells on an optimistic shortest start→exit path.
     - The old `nearestUnvisitedDirection()` BFS is kept as a fallback.
  2. Replay's `MazeMemory4::distances()` was renamed to `floodFill()` (it already was one).
  3. IR `markerSignature()` gained pattern 3 (dark centre / white flanks = spec approach marker).
     Confirmation now accepts any marker pattern, so coasting across the marker doesn't drop the detection.

- **V57 (2026-12-07):** if the wall-referenced corner alignment rejects before moving, `turnWithPositionCompensation()`
  falls back to the standard corner turn instead of failing (a rejection used to permanently block that turn via
  `rejectedTurns`, which stopped run 1). Each rejection now prints `CORNER REJECT REASON: ...`.
- **V57b:** (A) `scanCell()` resets `cellOffsetCm` from a measured front wall (`FRONT WALL POSITION FIX`), using the
  same model as the corner alignment (axle centred when front = `CORNER_AXLE_FRONT_CM` = 5.8 cm), so the pre-turn
  shift backs up correctly. Note: `FRONT_CENTER_WALL_CM` = 2.5 (move stop target 4.7) disagrees with that model.
  (B) `rotateCornerWithRetry()`: if only the turn guard stops a corner, rotate back, reverse 1.5 cm, retry (2x).

## Known issues / next steps (priority order)
1. **IR contrast is near zero.** Thresholds are 370 from white=364 / black=376. The older test showed
   white ~365–856 / black ~948–1005, so this is a hardware issue (sensor height or emitter). Next: auto-calibrate on the white START tile.
2. **Fast replay (attempts 2–3)**: the robot still does a full 15-ping `scanCell()` at every cell (~0.9 s each).
   Trust the saved map, check briefly, stop only at turns, and drive whole straights. This is the biggest gain in race time.
3. Check that the front ultrasonic 4 cm stop doesn't trigger on the bridge ramp.
4. Section B (9x9) needs a redesign: the 17x17 relative grid would overflow the `NAV_STATES<255` uint8 indices,
   and EEPROM storage is 4x4-only. Use the known entry corner for an absolute 9x9 frame and goal-directed flood fill.
5. Code quality (10 marks + viva): the file is 4,950 lines with a long changelog header, and `BridgeLine` duplicates motor code and pins.
   Split it into modules after the mid evaluation.

The full transcript of the session that produced these notes is in
`~/.claude/projects/d--Electrical-Engineering-...-PlatformIO/03320d63-6007-46ad-b60a-46077eaf3b8f.jsonl`.
