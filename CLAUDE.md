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
- **V57c (2026-12-08):** flood-fill tie-break is left-hand first (left, straight, right, back). Side centring
  recalibrated: `LEFT/RIGHT_CENTER_WALL_CM` 6.75 -> 5.0 (logs: L+R ~= 10 cm in two-wall corridors; user chose 5.0/5.0
  without a ruler measurement yet), `SIDE_SOFT/RELEASE/RECOVER_GAP_CM` 6.1/6.4/7.0 -> 4.35/4.65/5.25,
  `SIDE_YAW_KP` 5.5 -> 3.5, `SIDE_MAX_YAW_DEG` 10 -> 6. Still hard-coded 6.5 cm side gates in the marker-window
  cruise (`safeMarkerCruise`) only affect speed.
- **V57d:** no-echo exit inspection. `scanCell()` counts aligned scans where a side returned no echo at all
  (`noEchoCount`); `noEchoSideCandidate()` (>=2 silent scans, front + opposite side echo, unvisited neighbour)
  makes `loop()` call `inspectUnresolvedPassage(d)` early, which faces it and enters slowly with IR active
  (same no-echo allowance as the unique last cell). Case seen: at (-2,0) facing W, R silent = looking through
  corner cell (-3,0) out of the open end (rows 0..-3 confirmed by an earlier run).
- **V57e:** one-wall centring. `FORWARD_CAUTION_CM`/`FORWARD_URGENT_CM` 6.6/6.0 -> 4.85/4.25 (V57c missed them, so a
  centred robot next to one wall was "in danger" and steered away up to 10 deg). With one wall, steering toward it
  is now allowed up to `SINGLE_WALL_TOWARD_DEG` (2.5 deg) when |raw - filtered| <= 1 cm (not a doorway edge), in
  `forwardWallControl()` and the matching clamp in `driveDistanceCm()`.

- **V57f (2026-12-08):** IR calibrated from user readings: white START tile 511-677, black floor 942-1005 (good
  contrast, hardware OK). `IR_THRESHOLDS` = {797,777,782,789,788,754,764,826} (per-sensor midpoints); the line
  follower (`BridgeLine::readLine`) now uses `::IR_THRESHOLDS[i]` instead of its own `LINE_THRESHOLD` (370, now unused).

- **V57g (2026-12-08):** smooth forward speed in `driveDistanceCm()`. `rampBasePWM()` slews base PWM (up 250/s,
  down 600/s, 150 ms hold before re-accelerating); instant drops only for safety (side < soft gap, front < stop+3,
  recovery/yaw/encoder warnings, probes). Arrival and front-wall slowing is a curve `55 + 6*cm` instead of 55-PWM steps
  (the front<10 step was removed from `travelBasePWM`). `SIDE_RECOVER_GAP_CM` 5.25 -> 4.5 and `SPEED_MIN_SIDE_CM`
  6.5 -> 4.0 (both were above the 5.0 centre, so the robot was always slow and never cruised). One-wall doorway cap 50 -> 75
  when the other wall is visible and yaw is within 3 deg. The marker-window slow zone now applies only to boundary cells.

- **V58 (2026-12-08): Section B Stage 1** (run 1 = 4x4 -> line -> 9x9 explore/prove/finish). Built OK, RAM 5253/8192, untested on robot.
  - Grid sizes are runtime (`configureMazeA/B()`); arrays sized for B's 9x17 frame (`N_CELLS`=153). B enters heading N
    through the only opening, so start = row 8 (bottom), column unknown (+-8). `mazeB` flag; `exploring()` = run 1 or B.
  - Hand-off: in `BRIDGE_FOLLOW`, >=7/8 IR black for 4 samples after >=20 cm of line = 9x9 floor edge. Yaw snapped to
    the nearest 90 deg (B north = entry direction), then `BRIDGE_ENTER_B` drives 17.2 cm straight (stops early if
    front < 5.8 cm, offset from the front wall), then `startMazeB()`. Line front stop now needs 3 consecutive close readings.
  - B finish = all-white (signature 1) only, start cell ignored, recorded in `goalRow/goalCol` without stopping.
    Phase 2 flood targets use the B goal. `provenShortestB()`: confirmed (measured-open, both cells visited) distance
    == optimistic distance, or no targets left. Then `bGoalRoute` floods to the goal on confirmed edges; `finishMazeB()`
    stops there and saves `MazeMemory9` (EEPROM 3072, magic written last, CRC). `R` clears both records.
  - 4x4-only logic is gated off in B (corner-first, boundary probe, no-echo side, last-cell, exit export, nav BFS
    fallback -> rescan only). Run 2/3 still re-explore B (replay = Stage 2).

- **V58b:** close-wall fallback. When `recoverCloseForward()` can't plan (no arc / travel or time budget) during a
  forward cell move (`cellMoveActive`), it sets `closeBypass`: the rest of that cell runs slowly, steering away, with
  the side hard floor lowered 2.5 -> 2.0 cm (`sideHardFloorCm()`), instead of stopping. Cause seen: R drifted to 2.2 cm.

- **V58c:** unknown sides are explored, not avoided. `unknownSideToInspect()` (in `loop()` after the V57d no-echo check):
  an unknown side (still no valid echo after the rescans) leading to an unvisited cell that is closer to the flood
  targets is inspected immediately (left, front, right). `inspectUnresolvedPassage()` now allows the slow, IR-active
  no-echo entry for EVERY inspection (was last-cell only), still gated by `finalCellEchoOK()` (yaw <= 6 deg, sides
  clear, >= 1 side echo). `localUnknownInspection()` also covers an unknown front. Each direction is tried once per cell.

- **V58d:** fix for V58c driving out of the 4x4 through the open exit onto the white bridge. In
  `inspectUnresolvedPassage()` a no-echo side is now recorded in `observedOpen`, and if the IR has seen the marker in
  this cell, `rememberExit()` records that side as the exit instead of driving out. Markers (user, 2026-12-08): 4x4 exit
  and 9x9 start = small black box with a white outline (< 4 cm wide); the ONLY full-white cell is the 9x9 finish.

- **V58e:** a sharp line corner was detected as the 9x9 floor (log: `9x9 FLOOR DETECTED ... yaw snapped to 27.94`, then
  `9x9 ENTRY HOLD`). The floor test now also needs the line follower in `NORMAL_MODE`, yaw within 12 deg of a grid axis,
  |gyro rate| <= 40 deg/s, and >= 6 cm of travel on >= 7 black sensors (`BRIDGE_B_BLACK_CM`).

- **V58f:** 9x9 start tile (photo, 2026-12-08): black board margin, then a white square outline (~4 cm border, ~11 cm
  black centre, ~19 cm across) centred in the tile. The floor test now needs only 2 cm of black (`BRIDGE_B_BLACK_CM`).
  `BRIDGE_ENTER_B` follows white border -> black centre -> white border and centres the robot from the midpoint of
  the black centre (`9x9 START MARKER` logs). With no marker it falls back to the 17.2 cm encoder stop; a partial
  pattern holds at 40 cm. The 9x9 finish now needs continuous all-white for >= 10 cm in one move (`B_FINISH_WHITE_CM`),
  so a marker border can never be taken as the finish.

- **V58g:** double-press RESET (second press within 3 s of the first start) clears both maps and the attempt counters,
  like serial `R`. The flag byte is EEPROM 4000 (0xD5), set in `checkDoubleReset()` at start-up and cleared by
  `serviceDoubleReset()` after 3 s. The board LED blinks 5 times to confirm. Risk: a power cut in the first 3 s acts as a double reset.

- **V59 (2026-12-08): time savings.** (1) `driveDistanceCm()` reuses the `scanCell()` L/R (`scanLeftCm/RightCm`) when the
  encoders and heading are unchanged since the scan (<=1.5 s, both valid), instead of two 3-ping medians. (2) `shiftForTurn()`
  starts with `quickSidePing()` (1 ping; missing -> retry once; <= soft gap -> 3-ping median). (3) Replay / return-to-exit
  moves use the exploration speeds (cap 123, was 83), except the move into the exit cell. (4) Turn pauses 50/75 ms ->
  `TURN_PAUSE_MS` 25, turn settle 90 -> `TURN_SETTLE_MS` 60. Untested on the robot.

- **V59b:** faster turns and exploration. `readCornerWallPose()` uses the cell scan (`scanFrontCm` + outside side) as its
  first frame when `scanStillFresh()` (no wheel motion since the scan). `TURN_PWM`/`TURN_SLOW_PWM` 63/40 -> 72/45, 90 deg
  slow zone 35 -> `TURN_SLOW_ZONE_DEG` 25 (U-turn still 22). Explore PWM nav/cruise/centred/max 100/110/70/123 ->
  115/125/80/140, ramp-up 250 -> 350 PWM/s, one-wall doorway 75 -> 85. Arrival/front decel curve unchanged. Untested.

- **V59c:** centring. (1) `SIDE_YAW_KP` 3.5 -> 4.5, `SIDE_MAX_YAW_DEG` 6 -> 8 (stronger drift correction while driving).
  (2) Standard corner turn: `scanLateralCm()` (side offset from the fresh cell scan, + = right) becomes `cellOffsetCm`
  after the pivot (was forced to 0), so the next move absorbs it (`TURN CENTRE FIX` log). (3) `recentreAfterClose()`: a
  cell move that used `recoverCloseForward()` sets `needRecentre`; in the next cell, if both walls visible, |offset| >= 1 cm
  and front >= 14 cm: turn 35 deg toward centre, `shiftForTurn` the diagonal, turn back, reverse the along gain on the
  traversed rear, rescan (`CENTRE RECOVERY` logs). Untested.

- **Note (2026-12-08):** the user restored `main.cpp` to V58g and kept the V59/V59b/V59c version in `src/rough.cpp`
  (not built: `build_src_filter = +<main.cpp>`). The V59* entries above describe `rough.cpp`, not `main.cpp`.
- **V58h (main.cpp):** 4x4 exit needs the IR marker AND a proven open end. Log case: exit saved at 3/16 visited from a
  55 cm side echo (an inner wall two cells away); the line acquire then drove into the maze and held. `observedFar[]`
  (bit = no echo while aligned, or echo >= `EXIT_OPEN_END_CM` 90 cm; a shorter echo clears it) is set by `noteOpenEnd()`
  in `scanCell()`, the post-turn front scan, `inspectUnresolvedPassage()` and `probeLocalBoundary()`. `rememberExit()`
  refuses an exit without that bit unless the maze size along that axis is already 4 (`EXIT REJECTED` log). Untested.

- **Files (2026-12-08 17:44):** the user made `main.cpp` = V59c (identical to `rough.cpp`); V58h (exit = marker + open
  end) is in `src/rough2.cpp` only, NOT in `main.cpp`.
- **V59d (main.cpp):** (1) `startLineBridge()`: a 5-20 deg exit heading error is corrected in place by
  `alignBridgeHeading()` (gyro, `TURN_SLOW_PWM`; `turnBy()` refuses once `destinationReached`) instead of
  `LINE HANDOFF HOLD`. (2) `markerSearchCreep()`: after `inspectUnresolvedPassage()` enters a cell (4x4 run 1, no exit
  yet, no marker in the cell), creep forward in 1.5 cm `shiftForTurn` steps while the IR stays inside the cell
  (`MARKER_CELL_HALF_WINDOW_CM`), `checkStationaryMarker()` after each, then reverse the creep. Untested.

- **V59e (main.cpp):** `BRIDGE_B_BLACK_CM` 2.0 -> 7.0 (user: the ramp down onto the 9x9 gives a ~2 cm IR blackout;
  the real black strip before the start-marker border is ~9.5 cm). Floor still needs >= 7/8 black continuously.

- **V59f (main.cpp, 2026-12-08): fewer waits.** (A) a straight post-turn reuses the cell-scan front (`FrontSnap`,
  fresh = same ticks/heading, <= 1.5 s). (B) the `driveDistanceCm()` wall anchor reuses it when it agrees with the min echo
  (<= 1.5 cm). (C) the rescan loop re-pings only unknown directions (`scanCell(rescanMask)`). (D) `US_PING_GAP_MS` 40 ms
  replaces the 60 ms gaps between pings (settle-after-halt 60 ms kept). (E) serial 500000 baud (`monitor_speed`, logger
  default). (F) the first cell scan reuses `startupWallCheck()` (`startupScan`) if the wheels have not moved. (G) `START_DELAY_MS` 1500.
  Logs: `SCAN: reuse start-up wall check`, `RESCAN only unknown`, `POST TURN: straight, reuse cell-scan front`. Untested.

- **V59g (main.cpp): 4x4 exit commit.** Log case: entering exit cell (-3,0) the IR saw the marker, then the front had no
  echo (open end + ramp) and the no-echo stationary recheck looped ~37 s. Now `stopAtFinalWhite()` on the first marker sample
  while entering a cell (4x4, step 1, exit unknown or heading == exitDir) calls `beginExitMarkerCommit()`: sets
  `destinationReached` (the cell move unwinds; die/hold are no-ops) and `bridgeStage=BRIDGE_EXIT_MARKER`. That stage drives
  straight at `BRIDGE_ENTRY_PWM` with gyro hold, no front no-echo rules (only 3x front < 4 cm / side < 2.5 cm stop), until
  centre IR A3+A4 see white -> black -> white (2-sample debounce, <= 30 cm / 7 s). Then it records the exit, saves the
  attempt if the shortest path is proven (else logs `map NOT saved`), and switches to `BRIDGE_ACQUIRE`. Untested.

- **V59h (2026-12-09):** V59g false exit commit twice in a normal cell (-1,1), robot 2-5 cm from the front wall:
  wall glare made the black floor read 690-792, just under the V57f thresholds, matching pattern 3 (only A0+A7 white).
  Fresh readings (white marker / black floor): A0 417/863 A1 445/855 A2 496/856 A3 526/858 A4 490/754 A5 898/1003
  A6 477/814 A7 466/871. `IR_THRESHOLDS` = {640,650,676,692,622,950,645,668} (midpoints). A5 is weak (898 on white) and
  no longer counts as marker evidence. Pattern 3 now needs A0,A1,A6,A7 white and A3 or A4 black; pattern 2 right flank
  = A6/A7. The exit commit now fires only after the `FINAL_WHITE_SAMPLES` (4) confirmation, not on the first sample.

- **V59i (bench testing):** `WAIT_FOR_SERIAL_GO` = true: after calibration the robot prints `WAITING FOR GO` and waits for
  `g` over serial (`x` cancels). `tools/robot_logger.py` sends `g` when it sees that line (`--no-go` to skip).
  **Set it to false before the competition** (no PC there; no reprogramming during trials).

- **V59j:** root cause of the 9.5 s stall before the exit marker: the ramp echoes 16-18 cm (shorter than the remaining
  cell), which resets the clear credit in `noteCompFront()`, then gives no echo at all; each silent ping halted and the
  stationary recheck looped with no limit (`frontRetries` unused). Now after 2 failed silent rechecks in a confirmed-open
  4x4 passage (`internalForwardOpening()`, yaw <= 8 deg, sides clear) `silentTrusted` lets `openFront` run (PWM <= 55, IR
  active) to the cell target (`FRONT SILENT x2` log). Exit stage: also confirms when the line pattern ACROSS the array
  (A0,A1,A6,A7 white, A3 or A4 black) holds for `EXIT_LINE_CONFIRM_CM` 2 cm; the along-track W-B-W never finished because
  the centre sensors sat on the bridge line.

- **V59k:** after the exit commit the robot turned 90 deg and stopped: W-B-W "confirmed" in 1.1 cm (black only 0.55 cm),
  then `BRIDGE_ACQUIRE` ran with `bridgeMinTravel` 1 cm, so the line follower locked onto the marker/tile and its
  sharp-corner logic turned into a wall. Now the black part must be >= `EXIT_MARKER_MIN_BLACK_CM` (1 cm), and the line search
  starts only past the exit tile edge: `bridgeMinTravel = 12.5 - IR position from the cell centre + 1` (IR position from
  `stopAtFinalWhite()` displacement at the commit, `exitIrAtCommit`). Logs: `EXIT MARKER: black too narrow`, `EXIT: IR from cell centre`.

- **V59l:** 4x4 exit marker along the track (user, 2026-12-09): white ~2.5 cm, black ~7 cm, white ~2.5 cm. The exit stage
  now needs black >= `EXIT_MARKER_MIN_BLACK_CM` 4 cm (shorter = noise, wait for the box) and the second white held >=
  `EXIT_MARKER_MIN_WHITE_CM` 1.5 cm. If the commit starts on the box, any black length is accepted. The across-array line
  pattern is only a fallback once the centre black exceeds `EXIT_MARKER_MAX_BLACK_CM` 11 cm (then it is the bridge line).

- **V59m:** measured exit marker (user): white 3.5 cm, black 11.5 cm, white 3.5 cm (18.5 cm). `EXIT_MARKER_MIN_BLACK_CM` 8,
  `EXIT_MARKER_MAX_BLACK_CM` 16, `EXIT_MARKER_MIN_WHITE_CM` 2, `EXIT_MARKER_MAX_CM` 30 -> 35. (Rule text says 9 cm / 3 cm; the real board differs.)

- **V59n:** first full 4x4 -> bridge (386 cm of line) -> 9x9 run. (1) The 9x9 start tile has the same marker as the 4x4 exit
  (user). `BRIDGE_ENTER_B` now uses centre IR A3+A4 with the same lengths (black >= 8 cm, far white >= 2 cm) and centres on
  the black midpoint; the old test (<= 1 of 8 black) missed it with the robot 6 deg off. (2) `shiftForTurn()`: a forward
  shift <= 12.5 cm into a passage already driven (`wasTraversed`, direction from the target yaw) accepts no front echo
  (log: 9x9, turned back south into the long entry corridor, `COMP FRONT STOP` -> hold). Still to check: entry left the
  robot ~2.5 cm right (R 2.6 cm in the 2nd cell).

- **V59o:** 9x9 entry (photo 2026-12-09: bridge line -> ~9.5 cm black board -> marker 3.5/11.5/3.5, line centred on it).
  (1) The floor test (7/8 black over 7 cm, NORMAL_MODE) likely passes inside the 11.5 cm black box, not on the margin. During
  `BRIDGE_FOLLOW` the last whole-array-white position (`bBorderEndCm`) is kept; if the floor edge is <= 4 cm after it,
  `BRIDGE_ENTER_B` starts in state 2 (box start known) and only waits for the far white. (2) Yaw reset uses the line
  heading: `bLineYawAvg` (EMA 0.02 over straight NORMAL_MODE samples) becomes exactly 0, so gyro drift over the bridge
  (-6.3 deg seen) is no longer steered out during the entry (cause of the ~2.5 cm right offset).

- **V59p (2026-12-09):** `IR_THRESHOLDS` = {600,600,600,600,600,950,600,600}. Powered readings: exit-marker white 42-68 while
  driving, black floor 984-1005 (A5 saturates 1023), wall glare down to ~690; 600 sits between the worst white (morning 417-526) and the
  glare. IR readings of ~650-760 on every surface mean the IR array has no power (USB only): switch the battery on before calibrating.
  Marker misses in v59o runs 1/3 were NOT thresholds: the first white sample halts, the robot coasts onto the black box, and the
  3 confirmation samples read all-black -> dropped silently. Run 3 then saw the marker leaving (-3,0) but no exit was recorded (step 0).

- **V59q (main.cpp):** open end of the 4x4 (user: people/objects outside the maze give random or no echoes). Front
  echoes toward a passage already measured open from this cell are ignored: (1) `shiftForTurn()` accepts no echo for a
  forward shift <= 12.5 cm into such a passage (was traversed passages only; v59p_run1 stopped in the corner forward
  compensation at (-2,0) facing N with no echo / 139 cm). (2) Post-turn front silent on such a passage -> `openEndEntry`:
  the cell move runs with `finalCellProbe/finalCellNoEcho` (slow, IR active, no replay batch) and the IR decides (`OPEN END` log).
  v59q_run1: first full 4x4 in 19.9 s (exit committed, map saved, 5 cells NENWN), 384 cm of line, then `9x9 ENTRY HOLD`:
  the V59o raw-yaw EMA lagged across the bridge's turns (yaw reset to 63.79). Now `bLineYawAvg` averages only the
  error from the nearest grid axis and restarts when the axis (`bLineAxis`) changes.
- **V59r:** line follower `BASE_SPEED` 65 -> 80, `CURVE_SPEED` 55 -> 65 (user). Sharp-corner and search speeds, PD gains
  and `MAX_SPEED` 130 unchanged. If it overshoots corners, raise `KD` or go back down.
- **V59s (user: end point by IR only, never by ultrasonic).** v59r_run1 entered exit cell (-3,0) (99 cm echo from outside)
  without detecting the marker, stopped with the IR on the black box, and `probeLocalBoundary()` gave up
  (`no in-cell marker evidence`). (A) `stopAtFinalWhite()` confirmation: after an all-white first sample (4x4), centre A3+A4
  black (coasted onto the box) also confirms; every rejection prints `MARKER CONFIRM REJECTED` + IR RAW. (B)
  `probeLocalBoundary()` no longer requires an open front echo; it checks the IR, then `markerSearchCreep()` forward inside
  the cell, and if the pattern is found while facing out it calls `beginExitMarkerCommit()` (`END POINT CONFIRMED BY IR`).
  (C) `shiftForTurn()` no-echo allowance now = traversed OR `observedOpen` (also the open boundary edge).
  The same run then stopped on `MOVE STOP: persistent encoder stall` at (-2,0) heading E: physical cause unknown.
- **v59s_run1:** 4x4 + exit in 25.7 s, 411 cm line, then `9x9 START: no marker seen` (also in v59m): the 9x9 position was
  ~half a cell off (front walls 70/45/20 cm from cells 0/-1/-2), so at (-2,0) a 20 cm wall read OPEN and the move hit it.
- **V59t:** Section B start marker measured stationary (IR power on): white 262-408, black box 996-1016. `IR_THRESHOLDS_B`
  = midpoints {682,692,705,698,676,632,663,707}, used in `BRIDGE_ENTER_B` (A3/A4) and `readMarkerSignature()` when
  `mazeB`. The old 600/950 thresholds already classified both correctly when stationary, so the miss is probably
  timing (floor test passing inside the box after the near border). Logs added: `IR RAW` at 9x9 floor detection and
  `B ENTRY cm/A3/A4/state` every 0.5 cm during the entry.
- **v59t_run1/2:** both stopped (`MOVE STOP ... yaw 15`) after a corner where `wallReferencedCorner()` accepted the axle
  2.9-3.5 cm BEHIND the pivot (it can only reverse). run2's `B ENTRY` log: A3 white 182-430, A4 black ~1000 the whole
  way = robot ~5 cm off the marker centre, so "A3 AND A4 white" never happened. Hand-push IR (logs/ir_check_B_handpush2):
  B white 224-673 (depends on height/angle), B black 922-1023, ramp ~700-750 on every sensor.
- **V59u:** (1) `IR_THRESHOLDS_B` = 800 (A5 632). (2) `wallReferencedCorner()`: front readings averaged (was min);
  axle behind the pivot -> `CORNER FORWARD ALIGN` shift forward first; failed re-read / sweep / tolerance after the
  reverse -> standard corner turn instead of a hold (cellOffsetCm kept from wall/encoder). (3) `scanCell()` in the 9x9:
  `9x9 GRID SNAP` sets cellOffsetCm from a clean front echo 1-2 cells away (k = round((f-5.8)/25)). Large snapped
  offsets make turns use the strict planner (reverse > 3.2 cm), not yet tested. (4) `BRIDGE_ENTER_B`: near border on
  A3 OR A4; fallback also from state 1; at 40 cm no hold, centre from the black box start.
- **v59u runs:** run1 reverse stall (`COMP SHIFT FAULT`, wheel/encoder?), run2 + run4 stopped in the 9x9
  (`no confirmed reachable and turn-feasible route`: standard corner turn could only reverse; 2.9 / 0.44 cm forward
  needed -> strict planner refused near the front wall), run3 `EXIT MARKER HOLD` (centre black 35 cm, outer sensors
  grey on the ramp). run4 = best so far: 4x4 30 s, line, 18/81 cells of the 9x9; grid snap corrected a bad entry
  offset (15.99 from a FALSE marker state: A3 grey 648 < 800). The 9x9 start marker was never really seen: A4 black the
  whole entry, A3 white/grey = centre sensors run beside the marker (robot ~5-8 cm to one side; board not checked yet).
- **V59v:** (1) `turnWithPositionCompensation()` standard corner: forward alignment up to `START_MAX_OFFSET_CM` allowed
  when a fresh front echo leaves >= 5 cm after it (`CORNER: forward alignment ... OK`). (2) `BRIDGE_EXIT_MARKER`: centre
  black > 16 cm hands over to the line without the outer-white check. Not yet done: entry border needs real white
  (< ~500) so grey can't fake a marker state.
- **v59v_run1:** 4x4 exit saved at 27 s, line 348 cm, then the 17.2 cm "no marker" fallback started the 9x9 on the black
  board margin BEFORE the marker (A3/A4 black 7-17 cm, cell (0,0) sides open 88/38). A k=2 grid snap from an off-axis
  47 cm echo then moved the offset +8 cm -> wrong reverse -> `MOVE STOP: severe encoder/gyro residual`.
- **V59w (user: 9x9 start by IR only, confirmed by L/R ultrasonic):** `BRIDGE_ENTER_B` tracks white -> black 8-16 cm ->
  white on EVERY IR sensor (A5 skipped; white < `IR_B_WHITE_MAX` 700, black >= `IR_THRESHOLDS_B`, grey ignored;
  `updateBStartTracker()`), centres on that sensor's black midpoint, then `bStartSidesConfirm()` needs a side wall
  <= 20 cm on L or R (`B_START_REQUIRE_SIDE_WALL`). The 17.2 cm and 40 cm fallbacks are gone: no pattern within 40 cm ->
  `9x9 START HOLD`. A front wall during the entry starts the maze only if a sensor is already >= 8 cm on the black box.
- **v59w_run1:** best run so far: 4x4 exit at 27 s, 371 cm line, 9x9 start marker found by IR A7 (black 11.16 cm), sides
  5.6/3.6 cm confirmed, then 31/81 cells explored in 130 s. Stopped at a dead end (-8,0): U-turn guard (left 2.64 cm
  x4) -> `MOTION HOLD: U-turn rotation failed`. U-turn has no retry (corner turns do); proposed, not yet approved.
- **V59x:** `WAIT_FOR_SERIAL_GO` = false (autostart: starts `START_DELAY_MS` 1.5 s after the gyro calibration).
- **V59y:** IR array lifted (it touched the floor when braking). Stationary: Section A exit white 622-707, black 1023
  (all sensors). `IR_THRESHOLDS` = midpoints {826,824,836,845,839,829,843,865} (shared with the exit stage, line
  follower and 9x9 floor test). `IR_THRESHOLDS_B` (800) not re-measured at the new height. Risk: thin white bands
  read grey while moving at the higher height.
- **V59z:** `WAIT_FOR_SERIAL_GO` back to true (user: no autostart while bench testing; waits for `g`).
  **Set it to false before the competition.**
- **v59z_run1:** markers OK at the new IR height (4x4 exit black 11.50 cm, 9x9 start by A0 11.55 cm). Stopped at
  9x9 (0,3): yaw -6.19 deg -> corner pose rejected, forward alignment refused by 0.3 cm (4.70 < 5.0). Proposed
  (not applied): straighten heading before a corner if > 4 deg; forward-alignment margin 5.0 -> 4.5.
- **v59z_run2:** false 4x4 exit commit in a normal cell (-1,1) 4.7 cm from the front wall: wall glare / grey floor read
  785-884 (< the 824-865 thresholds) -> drove into the wall (`LINE STOP: front close 1.99`).
- **V59za (user: end point ONLY white 3.5 / black 11.5 / white 3.5):** `IR_WHITE_MAX` = {707,714,738,744,730,730,760,795}
  (midpoint of real white max and grey/glare min). 4x4 marker signature, `irBlackCount()` and the exit-stage
  W-B-W count a sensor as white only below it; grey (between it and `IR_THRESHOLDS`) is never white. `IR RAW`
  logs now show `(G)`. Margin is ~80 counts each side: measure glare near a wall/corner to confirm.
- **v59za_run2:** best run: 4x4 exit (real white 252-461) 28 s, line 329 cm, 9x9 start by A1, 33/81 cells. Stopped at
  (-7,5): a wall recovery (L 3.0 cm) left the robot 14-15 deg off the grid; moves/shifts stop at the 15 deg limit
  (`COMP SHIFT FAULT`). Corner wall pose rejected 8x for yaw 6.9-15 deg; U-turns ended at 191.7 / 194.3 deg.
- **V59zb (user: Section A and line follower OK, change ONLY the 9x9; B cells are not exactly 25 x 25 cm; side sensors
  14 cm apart):** all gated on `mazeB`. (1) `sideCorrection()`: one wall -> deadband 0.5 (gap kept 4.5-5.5 cm);
  two walls already centre on equal gaps (R-L)/2. (2) `bAlignInCell()` after each 9x9 cell scan (max 2 per cell):
  heading > 3 deg off the grid -> `turnBy(0,true,true)` (`9x9 HEADING FIX`), else `recentreAfterClose()` now also runs in
  the 9x9 for two walls |L-R|/2 >= 1 cm or one wall outside 4.5-5.5 (`9x9 CENTRE` log with corridor = L+R+14).
  The re-centre needs a front echo >= 14 cm (35 deg turn, diagonal, back to grid, reverse along the traversed rear).
  Untested. U-turn grid target not changed.
- **v59zb_run1/2:** never reached the 9x9 (run1: all US silent + motors not turning = power?; run2: 14.6 deg yaw +
  3 cm encoder/gyro residual in one 4x4 cell = wheel slip/drag?). run2 also skipped the exit cell: at (-2,0) the
  no-echo inspection faced N, but one stray 35 cm ping among 15 silent ones made `allMissing` false ->
  `UNKNOWN PASSAGE: no verified entrance`.
- **V59zc:** `inspectUnresolvedPassage()`: "silent" now = no ping below the wall threshold in any scan
  (`!lastScanNearEcho`), so a stray far echo no longer blocks the slow IR-active entry. Other gates unchanged.

- **V59zd (2026-12-09):** `WAIT_FOR_SERIAL_GO` = false (autostart, competition setting). The proposed 9x9 fixes
  (grid snap off, front-wall arrival) were NOT applied (user: no change).
- **9x9 finish tile (photo + IR, 2026-12-09):** white square (~20 cm, thin black edge) in a cell at the outer wall.
  Stationary IR 357-587 on all sensors (logs/ir_B_finish_20261209.txt), well under `IR_THRESHOLDS_B` 800 (A5 632): no change.
- **V59ze:** `WAIT_FOR_SERIAL_GO` = true again (bench mode, waits for `g`). **Set false for the competition.**
- **v59ze_run1 (attempt 2):** 4x4 replay saved at 27.9 s, 353 cm line, 9x9 start by A0, 16/81 cells. Stopped at (-5,2)
  turning W: front 24.99 cm (short B cell), wall recovery (L 3.55) -> yaw 13.7 deg, front wall at progress 21.46
  (remaining 3.54 > `MAX_EARLY_ARRIVAL_CM` 3.5, yaw > the 7/10 deg recovery limits) -> 30 s rechecks -> hold at 15 deg.
- **V59zf (9x9 only):** in `driveDistanceCm()`, a settled front wall (2.0-4.8 cm) after >= 12.5 cm of progress with
  |yaw| <= 15 deg is accepted as arrival (`9x9 FRONT WALL ARRIVAL`); offset = corner model `CORNER_AXLE_FRONT_CM -
  f*cos(yaw) - AXLE_OFFSET_CM`, clamped +-3.5. `bAlignInCell()` then fixes the heading. Untested. Grid snap unchanged.

- **v59zf_run1:** 4x4 attempt 1 saved (25 s, 6/16, 5 cells), 320 cm line, 9x9 start by A0, the V59zf front-wall arrival
  worked once (progress 16.5). Stopped at 12/81: a 9x9 GRID SNAP (front 39.58, k=1) set offset -10.98 -> 33.78 cm move,
  robot ~9 cm past the cell centre, then wall contacts and a 15 deg yaw jump at a move start.
- **src/section_b.cpp (2026-12-09, user request):** standalone Section B test firmware, env `section_b`
  (`pio run -e section_b -t upload --upload-port COM7`). Copy of main.cpp V59zf with the BridgeLine namespace and the
  4x4 -> line -> 9x9 hand-off replaced by stubs; setup starts the 9x9 directly (robot placed centred on the start tile,
  facing in; still waits for `g`). Changes marked `SB:` to merge back later: SB1 `B_FRONT_PRIORITY` (front echo at the
  start of an axle-centred move shows the next cell's far wall -> target = (f - CORNER_AXLE_FRONT_CM)*cos(yaw) if within
  8 cm of the encoder target; on arrival offset = -2.2 + overshoot, log `9x9 FRONT PRIORITY`), SB2 `B_GRID_SNAP` = false.
  main.cpp is unchanged by this. Untested.
- **sectionB_run1:** SB1 worked on 4/4 moves (cells 20-24 cm). Stopped at (0,2)->E: right wall 3.5 -> 1.9 cm while
  steering away (wall likely sticks in), close recovery "no arc", bypass needs >= 2.0 (1.99), 7 s wall wait, then 15 deg -> hold.
- **SB3 (section_b.cpp, user: "remove all unwanted stops"):** `bSalvage()` replaces MOTION HOLD in the 9x9 (max
  `B_SALVAGE_LIMIT` 25): heading = nearest grid axis, failed cell move past half a cell counts as arrived (`bMoveL0/R0`
  from `goCell()`), in-place `turnBy(0)` without guard, wall escape (turn 20 deg away, ~3 cm at 55 PWM, turn back, up to
  3x) if a side < 4.35 cm. `waitWallClear()` gives up after 2 s in B. "No turn-feasible route" clears that cell's
  `rejectedTurns`/`scanAttempts` and retries. Logs `SB SALVAGE`, `SB ESCAPE`, `SB NO ROUTE`. Untested.
- **sectionB_run2:** 33/81 in 152 s, then stuck at (-5,6) heading S (front 22.9 -> 22.35 while encoders counted, yaw 13,
  residual -3 = wheel spinning / robot caught). Logger closed at the first MOTION HOLD: `robot_logger.py` now cancels the
  end on `SB SALVAGE` / `SB NO ROUTE`. Known gap: salvage trusts encoders (offset 8 -> 10 cm while stuck).
- **sectionB_run3: first full 9x9 success.** 70/81 cells, finish (-4,0) found at 443 s (left-first tie-break explored
  west first; finish is 4 cells N of start), proven NNNN, finish reached 444.7 s, map saved. 5 salvages, all recovered.
  ~6.3 s per cell; A + line + this = ~8.2 min (> 8 min limit).
- **SB4 (section_b.cpp):** `bLoadSavedRoute()` after `startMazeB()`: valid `MazeMemory9` with the same start column ->
  load known/wall, mark known cells visited, set goal + `bShortest`, `bGoalRoute=true` if a confirmed route exists
  (log `9x9 ATTEMPT 2: saved route`). Cells are still scanned on arrival. Untested.
- **sectionB_attempt2:** loader bug: cells outside the maze carry one known bit from `setEdge()`, counted as visited ->
  extent 10 columns -> `possibleCell()` false -> "no confirmed route", explored instead. Fixed: visited only if >= 3
  known sides (built, not uploaded). Then stuck at (-2,-1) facing S from 20 s to 359 s (front 54.2 cm constant, moves
  stall, turns time out): 25 salvages repeated the same move. Physical cause unknown (wheel jammed / battery?).

- **src/maze9.cpp (2026-12-09, user request): new short 9x9 solver (~790 lines), env `maze9`.** Written from scratch
  (only pins/geometry/gyro/encoder constants reused). Start = corner, facing the open path (= N, row 8 of a 9x17 frame,
  `sideLock` learns left/right). Flood fill explore -> IR all-white (>=7/8, stationary) = finish -> stop when shortest
  proven (no return to finish). Map saved to EEPROM 0..314 after every cell. Boot: proven map -> replay (runs 2/3, straights
  merged, `REPLAY_PWM` 150); partial map -> continue exploring; double RESET (addr 4000) or serial `R` wipes. Moves end with
  the axle centred (front reading `FRONT_CENTRE_CM` 5.8 or encoder); pivot turns in place, no reverse/turn compensation
  (only a nudge if |along| > 2 cm). Side ultrasonic centring shifts the gyro heading target. Built OK, untested on robot.

- **maze9_explore run (2026-12-09):** 17 cells OK (~2 s/cell), then wall contact after a U-turn, wedged (turn timeouts),
  and a FALSE finish: IR 744-798 (grey, robot tilted) < 800 -> wrong map saved. Fix proposed, not applied: white < 650.
- **maze9 wall correction (user request):** `FRONT_STOP_EXTRA_CM` 0.6 -> 1.5 (stops were at 3.6-4.4 instead of 5.8),
  `ALONG_FIX_CM` 2 -> 1, `LAT_KP` 4 -> 5 deg/cm, `LAT_MAX` 8 -> 12 deg, side gaps yaw-corrected (`sideGapAtAxle`),
  side < 3 cm -> full angle away + 70 PWM, ping slot 20 -> 15 ms, `fixLateral()` (turn 30 deg toward centre, drive
  |lat|/sin30, turn back, no reverse) before a move when |lat| > 1.5 cm (after turns: `measureLateral()`). Built, not uploaded.

## Known issues / next steps (priority order)
1. **IR:** thresholds are now fixed values (V57f). Marker pattern and bridge readings not yet measured.
   Next: auto-calibrate white on the START tile at power-on (lighting varies, no reprogramming allowed).
2. **Fast replay (attempts 2–3)**: the robot still does a full 15-ping `scanCell()` at every cell (~0.9 s each).
   Trust the saved map, check briefly, stop only at turns, and drive whole straights. This is the biggest gain in race time.
3. Check that the front ultrasonic 4 cm stop doesn't trigger on the bridge ramp.
4. Section B Stage 2: runs 2–3 replay the saved 9x9 route (`MazeMemory9`) after the line instead of re-exploring.
   Test Stage 1 first: hand-off on the real bridge end, and the B start-tile `IR RAW`.
5. Code quality (10 marks + viva): the file is 4,950 lines with a long changelog header, and `BridgeLine` duplicates motor code and pins.
   Split it into modules after the mid evaluation.

The full transcript of the session that produced these notes is in
`~/.claude/projects/d--Electrical-Engineering-...-PlatformIO/03320d63-6007-46ad-b60a-46077eaf3b8f.jsonl`.
- **maze9 IR calibration (2026-12-09, live, `tools/ir_sample.py`):** finish white max 360/515/611/637/633/584/637/696,
  black 1021-1023 even beside walls (no glare), tilted grey 744-798 (from the false finish; not re-measured).
  `IR_WHITE_BELOW` 800 -> {440,595,690,715,715,665,715,740} (white max + ~80, below 744). 7/8 still needed. Built, not uploaded.
- **maze9 replay centring + wall contact (2026-12-09):** (1) `moveForward()` dead-reckons the side offset from the gyro
  (`latEst`, reset by each new side reading) and keeps centring up to `LAT_HOLD_CM` 50 cm past the last wall (replay straights
  run past open sides). Replay now runs `fixLateral()` before EVERY straight (was after turns only). (2) Wall contact = side
  < `SIDE_CONTACT_CM` 2.2 twice, |yaw err| > `CONTACT_YAW_DEG` 20 (was a 30 deg gyro fault), or an encoder stall ->
  `recoverFromContact()`: reverse 4 cm along the current yaw, square to the grid, `fixLateral()`; contacts count toward
  `MAX_FAILS`. Logs `MOVE FAULT: wall contact L/R=.. yawErr=..`, `WALL CONTACT RECOVERY`. Uploaded, untested.

- **src/full_run.cpp (2026-12-10, user request): complete run A -> line -> B, env `full_run` (~1320 lines).**
  Motion/solver from maze9.cpp (user approved). From the adjustment file (main.cpp V59n) only: Section A IR
  `IR_A_BLACK` {640,650,676,692,622,950,645,668} (pre-lift values, user: keep, re-measure later), line scaling
  white/black per sensor (V59h), line follower speeds/gains/sharp-corner/search numbers, marker 3.5/11.5/3.5 cm,
  bridge/9x9 entry limits. Section B finish thresholds from maze9.cpp. A: 7x7 frame, start (3,3), same start
  pose every run (user). Exit cell = centre IR A3+A4 crossing a 1.5-6 cm white band while exploring; exit edge
  = open edge of that corner cell leading out of the 4x4 (blocked in the graph while ambiguous). A ends when
  the shortest start->exit path is proven -> drive there -> face out -> line search past the tile edge.
  Line: scaled 8-sensor position, PD (6 ms loop, uploaded gains) + gyro damping, speed drops with error,
  sharp-corner pivot (gyro-limited 150 deg), search consistent with the PD sign (the old search turned the
  wrong way). Board = 7/8 black for 7 cm while straight; 9x9 north = averaged line direction.
  B: start fixed at bottom-left (8,0) of a 9x9 frame (user). Entry centres on the start marker (A3+A4, B
  thresholds, band pair or far band only). EEPROM: A record at 0, B record at 512; double RESET wipes both.
  Built OK, untested on the robot.
