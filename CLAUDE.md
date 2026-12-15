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
- **full_run IR recalibration (2026-12-12):** full_run log: robot reached exit cell (-3,0) (5th cell, front 64 cm) but no
  `IR BAND` at all: the white band read 644-745 stationary (battery on), above the old `IR_A_BLACK` 622-692 -> counted as
  black. Measured (logs/ir_cal_final_cell.txt): black floor 953-1004, marker box 1023. Now three bands: white <
  `IR_A_WHITE_BELOW` {722,717,730,741,738,727,738,765} (midpoint of white max and old glare min 785, glare NOT re-measured),
  black >= `IR_A_BLACK` {820,811,825,837,830,811,834,871}, grey between (never white; `IR RAW` shows G). Line scaling
  `IR_LINE_WHITE/BLACK` = measured averages (bridge white not measured). New helper env `ir_monitor` (motors off, raw IR
  every 100 ms). Uploaded, untested on a run.
- **full_run line follower (2026-12-12, user: L turns sometimes fail, a little faster):** first full success before this
  (logs/full_run_20261212_045644.log: run 1 156 s, run 2 77 s; run 2 had 8 SHARP triggers alternating sides = overshoot).
  Changes: `LINE_BASE_PWM` 65 -> 75, `LINE_CURVE_PWM` 55 -> 60 (MAX 130 unchanged). Reverse brake pulse
  (`SHARP_BRAKE_PWM` 60, `SHARP_BRAKE_MS` 40) before a SHARP pivot and before a SEARCH (axle must not coast past the corner;
  IR is only 4.7 cm ahead of it). Sharp detection allowed up to `SHARP_MAX_DARK` 6 dark (was < 6; board test needs 7).
  Pivot ends only after `SHARP_CENTRED_VOTES` 2 centred samples. SEARCH pivots in place (45/45, was a 42/18 forward arc),
  last-seen side first up to `SEARCH_SWEEP_DEG` 110, then the other side to 220 (log `LINE SEARCH: other side`); no more
  driving straight when the side is unknown; `LINE_LOST_MS` 2000 -> 3500. Built, not uploaded, untested.
- **full_run 9x9 finish recalibration (2026-12-12):** run logs/full_run_20261212_060634.log explored the same first 32 B cells
  as the success run but did NOT see the finish at (-8,1) -> kept exploring, then stuck at (-7,8) (a 16.7 cm front reading
  < FRONT_WALL_CM 18 made a 10 cm "centre" shift -> wall contact -> turn timeouts; 9x9 code NOT changed, open issue).
  Guided 5-position finish readings (logs/ir_cal_B_finish_20261212.txt): robot 3 cm back read A0 589 / A1 604 -> only 6/8
  under the old {440,595,...}. `IR_B_WHITE_BELOW` = {630,645,690,715,715,690,725,740} = max(old, white max + ~40), capped 740
  (below the 744-798 tilted grey). 7/8 still needed. Uploaded (stopped in the wiped state), untested on a run.
- **full_run 4x4 exit miss + IR trace (2026-12-12):** logs/full_run_20261212_062220.log took the same path as the success
  run into exit (-3,0) but no `IR BAND` (near white band crossed at ~16-19 cm, IR stopped ~0.6 cm into the far band; A3/A4
  white margin only ~45 below 741/738). Diagnostic added, behaviour unchanged: every 4x4 move stores A3/A4 every 0.5 cm and
  prints `IR TRACE A3/A4 ...` + `IR MIN A3=.. A4=..` after `MOVE END`. User: the exit is NOT always the 5th cell (that is only
  the current test layout) - never hard-code it. Proposed, not applied: creep ~4 cm with IR in a boundary cell with an open front.
- **full_run per-sensor 4x4 white limits (2026-12-12):** run logs/full_run_20261212_063237.log (exit found, finish found,
  run 1 done 204.8 s) traced the exit band while driving: A3 701-718, A4 717-726 vs limits 741/738 (A4 margin ~12 = cause of
  the misses); floor/glare while driving >= 902/908. `IR_A_WHITE_BELOW` = {820,811,825,810,817,811,834,871}: A3/A4 = midpoint
  of driving white max and driving floor min; others = stationary midpoints (display only; only A3/A4 drive the band
  detector). `IR_A_BLACK` unchanged. Trace now also prints `IR MIN A0..A7 (value@cm, W ...)` per 4x4 move. Built, not uploaded.
  Old glare 785 (v59z_run2) is now inside the white range for A3/A4: watch for false bands near walls.
- **full_run side-wall hit recovery (2026-12-12, user: hits are SIDE walls; after a hit it hits again next cell, tilted):**
  log 063237 end: 9 contacts in a row, all by the 20 deg yaw limit. Cause: recovery squared to the GYRO grid, which can be
  off after a knock. Changes: (1) `squareToSideWall()` in `recoverFromContact()` after the rotate: creep <= 8 cm
  (`SQUARE_CREEP_CM`, limited by the front wall and to stay inside the cell) at `SQUARE_PWM` 55 holding gridYaw, sample
  side gap(s) < 12 cm, least-squares slope = sin(heading error), gridYaw = yawAvg - e (shifts the whole grid frame). Rejected
  if < 5 samples, L/R disagree > 5 deg, or |shift| > 15 deg (log `SIDE SQUARE: ...`). (2) Gyro full scale +-250 -> +-500 deg/s
  (`GYRO_FS_REG` 0x08, `GYRO_LSB` 65.5) so impacts do not clip. (3) First move after a hit: PWM <= 85, lateral steer <= 8 deg
  (`MOVE: gentle (after wall hit)`). Start cell of the 4x4 can be anywhere (relative frame; nothing hard-coded). Built, not uploaded.
  **REVERTED same day** after run logs/full_run_20261212_070307.log: user saw more reversing and large deviation. Side square
  never applied (all "no room ahead"/"not enough wall samples"); run ended stuck in TURN TIMEOUT at A 2,0. All three changes
  removed (recoverFromContact = back 4 cm, rotateTo(gridYaw), fixLateral, as before; gyro back to +-250, LSB 131). Copy of the
  side-square version: scratchpad full_run_sidesquare.cpp (temporary). Per-sensor IR limits and IR MIN trace kept.
- **Left encoder moved pin 18 -> A9 (2026-12-12, user request):** motor_encoder_test showed L ticks 0 in every step while
  the left wheel turned (R ~1450/2 s OK); the run logs had real travel ~2x the encoder distance (average of L=0 and R).
  A9 = PCINT17: `ISR(PCINT2_vect)` counts every edge (= CHANGE), enabled with PCMSK2/PCICR, in full_run.cpp,
  motor_encoder_test.cpp and encoder_test.cpp. Right encoder still on 19 (attachInterrupt). Pin 17 was refused: no interrupt.
  **Back to pin 18 the same day (user):** A9 also read 0 ticks -> fault is the left encoder / its wiring, not the pin.
- **Left encoder dead -> right-only mode (2026-12-12, user chose the workaround):** left encoder 0 ticks on phase A AND B,
  5 V at the encoder, pin 18 always LOW (internal pull-up) -> encoder outputs stuck low. full_run `LEFT_ENCODER_DEAD` = true:
  `takeTicks()` replaces the left count by right*(23.50/23.36), so every distance/stall check uses the right wheel only.
  **Set false after replacing the encoder.** Also `SIDE_PING_US` 8000 (was 3000 us): every in-move side ping in today's
  logs was -1 (L/R=-1.0/-1.0 on all ~70 faults) while stationary 16 ms pings saw the walls -> no centring while driving,
  no side-contact detection. Built, not uploaded.
- **9x9 finish rule 7 -> 6 of 8 (2026-12-12):** guided re-calibration logs/ir_cal_B_finish_20261212_b.txt (+ _guide.log,
  pos4 retest guide): centre / 3 cm fwd / 3 cm back 8/8 white; 2 cm right 6/8 (A4 731-740, A7 778-789 = tile edge, A7 in
  the tilted-grey range, so limits NOT raised); 2 cm left first read moving (565-814, discarded), retest steady 6/8 (A0 676,
  A1 653 just over). `IR_WHITE_NEEDED` 6, `IR_B_WHITE_BELOW` unchanged. User: A exit white, B start white and B finish
  white are THREE different surfaces - never mix their thresholds (the B start marker still uses IR_B_WHITE_BELOW).
  Uploaded with maps wiped.
- **9x9 START marker own white + side-wall confirm (2026-12-12):** run logs/full_run_20261212_123706.log saw both start
  bands (15.2 / 28.0 cm) but stopped "start marker not found": the entry used the B FINISH limits, far band A3/A4 read
  720-728 > 715. White-black-white calibration (logs/ir_cal_B_start_20261212.txt, bstart2_*): near 509-679, box 1022-1023,
  far 690-776. New `IR_BSTART_WHITE_BELOW` {834,804,806,814,814,798,809,838} (`irWhiteBS`, entry only; finish and A
  limits unchanged). Two bands with a box 8-16 cm between are accepted even if the far white is short
  (`two bands, box cm=`). `bStartWalls()`: L and R < `B_START_WALL_CM` 12 logged at every acceptance; if the marker is not
  found by 40 cm and both walls are present the start is taken anyway (centre = far band start - 5.75 or
  `B_MARKER_NOMINAL_CM` 23.5, reverse if past it). Uploaded with maps wiped, untested.
- **Run logs/full_run_20261212_124818.log = full success on USB:** run 1 4x4 12.4 s, line 363 cm, 9x9 start marker by
  the new B-start limits (`black box cm=11.4`, side walls 6.9/3.3 confirmed), finish found, 9x9 proven + saved 161.9 s;
  run 2 finish reached 72.6 s (stopped with only 2/8 white = off the tile centre). User: WITHOUT the USB cable the line
  following struggles. Suspect the 5 V rail (USB vs battery regulator) changing IR brightness / ADC reference; all IR
  calibrations so far were taken on USB. Added a line diagnostics recorder: `readVccMv()` (bandgap), min/max supply and
  raw IR min/max, lost/sharp counts and line cm during `followLineToB()`, saved at EEPROM 3800 (`EE_DIAG`, not touched
  by the wipe) and printed at boot (`SUPPLY NOW mV=`, `LAST LINE DIAG: ...`). Behaviour unchanged. Uploaded (62982 bytes), maps NOT wiped.
  Recorder extended (user: without USB it cannot even find the 4x4 exit): `RunDiag` at EEPROM 3870 (`EE_RUN`): boot supply,
  min/max supply while driving (`runDiagSample()` in the move loop, 100 ms), lowest raw IR per sensor during 4x4 moves,
  IR bands, A/B cells, time, stopped flag; saved at every cell scan and at stopRun, printed at boot (`LAST RUN DIAG`).
  `readVccMv()` needs ~12 conversions to settle (3 gave 3494 mV on USB; settled = 4650 mV on USB).
- **Battery-only calibration (2026-12-12, no spare battery):** `ir_cal_battery` env (src/ir_cal_battery.cpp): one RESET =
  one surface saved to EEPROM 3000+ (count at 3990), printed at the next boot with the supply. Battery-only supply 4062 mV
  (USB ~4600). logs/ir_cal_battery_20261212_132752.log (slots shifted by one: 1+2 = A exit band region, 3 A black 1023,
  4 bridge white, 5 bridge line, 6/7 B whites 501-815, 8 bad, 9 black). On battery the A 3.5 cm white bands read like the
  floor (~830-950). User: identify the A end by the 11.5 cm black box (~1000+, darker than cell black). Added a box
  detector next to the band detector: A3 AND A4 >= `A_BOX_BLACK` 1010 for 8-16 cm (or >= 8 cm when the move ends on it)
  -> `IR BOX (11.5 cm black) len cm=` -> markerHit (cell from box start + 5.75). `IR_LINE_WHITE` = battery bridge white;
  `IR_B_WHITE_BELOW` and `IR_BSTART_WHITE_BELOW` both {911,882,886,897,909,883,900,919} (user: B start and finish read the
  same on battery; still separate constants). A white limits unchanged (band detector kept for USB/charged). Built.
- **EEPROM event log for runs without USB (2026-12-12, user chose "option 3"):** 8-byte events (`Ev`: t10, code, a, b, c)
  in EEPROM 800..2999 (275 max), count at 3996 (`EE_LOGN`). `evLog()` queues in RAM (24), `evFlush()` writes only at
  stops (cell scan, move end, turn end, proven, line stage, 9x9 start, stopRun). The old log is cleared only when the right
  encoder has >= 30 ticks this boot (`evArmed`), so plugging USB in afterwards keeps it. Printed decoded at every boot
  (`EVENT LOG ... EV t=... ... EVENT LOG END`): cells + F/L/R, turns, moves (cm, cells, fault), A3/A4 min/max per 4x4 move,
  supply per move, IR band/box hits, exit, fixes, proven, line events, 9x9 board/start/finish, stop (4 chars + state).
  Costs ~0.1-0.2 s per cell (EEPROM writes). Uploaded, maps wiped; not yet tested with moving wheels.
- **First event log (logs/eventlog_20261212_135057.log, battery only 4.06 V):** robot started by itself at power-on, 6 A
  cells; the cell floor read A3/A4 1023/1023 on EVERY move (same as the box), so the absolute box detector (>=1010 for
  8-16 cm) fired on 13 cm of FLOOR before the near band -> wrong exit (-2,0); the real marker was in -3,0 (band A3 826 /
  A4 852 = above the A white limits 810/817, box 9.5 cm at the move end). Stop: "no route to the goal". Fix: marker found
  RELATIVE to the floor: running floor level `base3/base4` (EMA, follows only non-band samples), band = A3 AND A4 below
  base - `A_BAND_DIP` (120) for 1.5-6 cm; box = black from that band end to the next band (or move end), 8-16 cm. The
  absolute `A_BOX_BLACK` detector is removed. Built.
- **Event log 135552 (battery):** marker in A cell -3,0 crossed twice (A3/A4 min 841/860 and 837/835 from floor 1023) but
  NO band: the EMA floor level followed the soft band edge down, so the dip never exceeded 120. Floor level is now a peak
  hold with slow decay (`A_BASE_DECAY` 0.05/sample, first sample of the move = start). Each 4x4 move logs the deepest
  simultaneous A3+A4 dip (`deepest A3+A4 dip=` in the supply event). Built.
- **Event log 140341 (battery):** 4x4 OK (band dip 205 in cell -3,0, path proven, line stage at 12.6 s), then nothing:
  line events were only flushed at the end of the line stage, which was never reached. Now `lineSave()` writes the queued
  events + LineDiag (result 3 = in progress) while braked before every LINE LOST search / SHARP pivot; LOST/SHARP events
  carry line cm, dark count/side and yaw. 9x9 entry (`enterB`): white = B start limits OR a dip > `A_BAND_DIP` below a
  peak-hold floor level (`bb3/bb4`), black = neither; events for each band (cm + band min A3/A4), accepted marker type,
  side walls, not found. 9x9 FINISH is still the full-white tile check (6/8 at a cell scan) - user asked whether the end
  uses the 3.5/11.5/3.5 marker + 2 side walls: asked to confirm (only the START does that). Built, not uploaded.
- **Event log 140933 (battery):** 4x4 OK again; line 542 cm with 27 SHARP + 9 LOST (USB runs: ~330 cm, few), yaw ran up
  to 500 deg = the robot went round. User: line still struggles, and sudden brakes make the IR array hit the floor.
  Changes: (1) no reverse brake pulse; every line wheel command goes through `lineDrive()` (slew `LINE_SLEW_PWM` 8 per
  6 ms loop), "brake" = ramp to 0 (<= `SHARP_BRAKE_MS` 120); line start slews from `ENTRY_PWM`. (2) Event log writes are
  non-blocking: ring queue (40) + `evPump()` writes one EEPROM byte per call when idle (line loop, move loop, 9x9 entry);
  the blocking `lineSave()` stops are gone. (3) Each SHARP/LOST adds `E_LIR`: all 8 raw IR (value/64) at that moment.
  Built, not uploaded.
- **Event log 141643 (battery):** smoother; line had 7 SHARP, 0 LOST, but "9x9 BOARD DETECTED" at only 136 cm (robot
  off the bridge onto black floor; real line 308-363 cm) -> entry found no marker, no side walls -> stop. User: smoother
  still, and reverse a little when the line is missed. Changes: `B_MIN_LINE_CM` 20 -> 250; `lineDrive()` now slews the
  forward speed (wheel average, `LINE_SLEW_PWM` 6/loop) and the steering (half difference, `LINE_DIFF_SLEW` 30/loop)
  separately (the per-wheel slew of 8 slowed the steering -> extra SHARP pivots); line lost: first reverse slowly
  (`LINE_REVERSE_PWM` 40, heading hold) up to `LINE_REVERSE_CM` 5 cm / 1.5 s looking for the line, then the pivot search
  (log `LINE FOUND again (while reversing|pivot search)`). Built, not uploaded.
- **Event log 20261213_093937 (battery):** best battery run: 4x4 exit + path at 53 s, line 354 cm (18 SHARP, 3 LOST, reverse
  search found the line 3x), 9x9 start marker by the black box (11.3 cm) + side walls 4.7/6.1 confirmed, 15+ B cells; the
  log FILLED (275 events) at 115 s, so the 9x9 finish is unknown. User: smoother deceleration, change ONLY the line
  section. `lineDrive()` forward slow-down now `LINE_DECEL_PWM` 3/loop (75 -> 0 in ~150 ms), speed-up `LINE_SLEW_PWM` 4,
  `SHARP_BRAKE_MS` 220. Proposed (not done): more log space / fewer events so the 9x9 end shows up. Built, not uploaded.
- **Sharp corner = real L only (2026-12-13, user: the bridge line has ONE sharp L corner, the rest are curves):** SHARP now
  needs 4 contiguous dark sensors from one edge (A0-A3 or A4-A7) with the other edge pair white; the old error trigger
  (`SHARP_TRIGGER`, now unused) and the 2-edge-sensor rule pivoted on curves (18x in log 093937). Curves = PD steering;
  if the line is lost: slow reverse, then pivot search. Built, not uploaded.
- **Event log 20261213_100044 (battery, run 2 replay):** 4x4 replay OK (line stage 11.1 s); line 547 cm with 35 LOST +
  19 SHARP: on the slope the array read 384-704 everywhere (white 0-200 when flat), the line was not dark on the fixed
  scale; LOST/FOUND flickered every 0.1 s while reversing. 9x9 board at 548 cm with yaw 134 deg; start marker "two bands"
  accepted but side walls 27.9/none (NOT both) -> heading fix -33, then 3 moves of 0 cm. Changes (line only):
  `readLine()` also scales each sensor between the darkest and lightest sensor of the same reading when their contrast
  >= `LINE_MIN_CONTRAST` 150 (larger value wins); search ends only after 3 found samples in a row (`foundVotes`).
  Backup file NOT updated. Proposed: 9x9 start marker must be confirmed by both side walls. Built, not uploaded.
- **Line-only test env `line_test` (2026-12-13, user: the main issue is line following):** same `full_run.cpp` built with
  `-DLINE_ONLY`. After GO it skips the 4x4 and the exit drive: the robot is placed standing on the bridge line start,
  `followLineToB()` starts from 0 PWM (not ENTRY_PWM), and the run stops at the 9x9 board (`LINE TEST: 9x9 board reached`)
  or when the line is lost for good. No 9x9 entry; maps are not saved. Event log + LineDiag recorded as usual. The
  `full_run` env is unchanged. Includes the readLine contrast + foundVotes changes. Uploaded, memories wiped.
  **Moved to its own file (user request):** `src/line_test.cpp` (env `line_test`), a full copy of full_run.cpp with only the
  line-test path; the `LINE_ONLY` #ifdefs were removed from full_run.cpp (back to the normal run). Copy line changes both ways.
  **Replaced (user request, 2026-12-13):** `src/line_test.cpp` is now the user's simple line follower (test/line_following.cpp
  logic: signal = value - threshold, weighted position, PD KP 0.018 KD 0.035, base 55, max 90, min 25, search 40 toward the
  last side, no wheel reverse) with per-sensor thresholds = midpoints of IR_LINE_WHITE/BLACK {835,807,830,843,848,810,848,920}.
  No start delay beyond 1 s, no stop condition, no event log, no EEPROM use. Serial 500000. Old full copy kept in
  backups/line_test_fullcopy_20261213.cpp. Uploaded to COM7.
  **L corner fix (line_test.cpp, 2026-12-13):** the user's search turned AWAY from the line (lastError < 0 = A0 side =
  robot's RIGHT, but it drove (0, 40) = left turn), so the L corner was always missed. Search now pivots in place toward
  the last side: A0 side -> (40, -40), A7 side -> (-40, 40). Header comment corrected (A0 = right). Uploaded.
  **BASE_SPEED 55 -> 75 (line_test.cpp, user request). MAX 90 unchanged. Uploaded.**
  **Fail-safe recovery (line_test.cpp, 2026-12-13, user: must never spin round onto the old line):** line lost for
  `LOST_CONFIRM` 3 samples -> ramp to 0 (3 PWM/6 ms) -> reverse at 40 until any sensor sees black (max `REVERSE_MAX_CM`
  6 cm, right encoder pin 19) -> turn in place toward the line (side from the reverse sighting, else last error) until
  |error| < 1000 twice -> continue. Turn limited to `PIVOT_MAX_CM` 15 cm of right-wheel travel (~110 deg, wheel track
  not measured): over it = FAIL-SAFE STOP until RESET. Uploaded.
- **full_run line follower = user's line_test logic (2026-12-13, user: change only the line following):** in
  src/full_run.cpp AND backups/full_run_20261212_142256.cpp, `followLineToB()` steering is replaced by line_test.cpp:
  `ltReadLine()` (value - `LT_THRESHOLD` {835,807,830,843,848,810,848,920}, weighted position), PD KP 0.018 KD 0.035,
  base 75 / max 90 / min 25, no slew, no sharp-corner mode, no gyro damping. Lost 3 samples -> `ltRecover()`: ramp stop,
  reverse 40 until black (max 6 cm), pivot 40 toward the line until |error| < 1000 twice, max 15 cm wheel travel, else
  `LINE STOP: line lost` (E_LINESTOP 3). Gyro + evPump keep running during recovery. Kept: front-wall stop, gyro check,
  9x9 board detection (old `readLine()` dark count, now not gated on a mode) + line-axis north, event log, LineDiag.
  Old SHARP/SEARCH constants and `lineDrive()` are now unused. Both build. The BACKUP was uploaded, maps + log wiped.
- **9x9 entry = user's rule only (2026-12-13, both src/full_run.cpp and the backup):** logs 20261213 c/d/105642: L corner
  OK (lost at ~203 cm, found by the pivot), then a FALSE "9x9 board" at ~280 cm on the bridge (centre IR 48 after it,
  side walls 58-196 cm) -> entry drove 40 cm straight off the line -> stop. Changes: (1) the board test no longer uses the
  line length (`B_MIN_LINE_CM` unused, user: never decide the 9x9 by line length): >= 7/8 black for 7 cm. (2) `enterB()`
  accepts ONLY white band (1.5-6 cm) -> black box (8-16 cm) -> white (>= 2 cm or ended), then `bStartWalls()` needs L AND
  R 3-7 cm (`B_WALL_MIN/MAX_CM`). Removed: far-band-only, side-walls-only, wall-ahead acceptances. (3) `EntryResult`:
  white > 6 cm (bridge) / box too short / too long = ENTRY_REJECT -> `lineStage()` goes back to line following (max
  `B_ENTRY_TRIES` 3); marker OK but walls not 3-7, no marker in 40 cm, wall ahead = stop. Event `E_BREJECT`. Backup uploaded, maps + log wiped.
- **Side-wall limits 3-7 -> 2-9 cm (2026-12-13, user):** log 111151 reached the real 9x9 marker (box 11.9 cm) after rejecting the false board at 278 cm, then stopped on walls L/R 3.0/8.1 (robot ~2.5 cm left). `B_WALL_MIN/MAX_CM` 2/9 in both files. Both build; backup uploaded, maps + log wiped.
- **Backup only (2026-12-13, user: "fix the backup code"):** logs 111703 / 112202: after a rejected false board the 9x9
  north came from ~40 cm of wobbly line (18 deg off -> start cell scanned as closed; next run the far marker band was
  missed -> "box too long"). (1) `axisAvg/lineAxis` are global (reset once per line stage), so a reject keeps the line
  direction; the board test only stores `bNorth`; `enterB()` holds yaw `bNorth` and resets `yawDeg -= bNorth` only on
  acceptance. (2) Entry white/black = any two neighbouring sensors of A2-A5 (per-sensor peak-hold floor), not only A3+A4.
  src/full_run.cpp NOT changed. Backup uploaded, maps + log wiped.
- **2026-12-13: src/full_run.cpp uploaded (user request), maps + log wiped.** It does NOT have the backup-only heading / A2-A5 entry fixes.
- **User rule (2026-12-13): maintain ONLY src/full_run.cpp** (not the backup, not line_test.cpp).
- **Line recovery on straights (full_run.cpp, 2026-12-13, user: recovery turned too far, robot tilted at the 9x9 start):**
  `ltRecover()` reverses until the line is near the centre (|error| < 1000, max 6 cm), not until the first black
  sensor. Line under the array after the reverse -> follow again (PD straightens, no pivot). Pivot in place only when the
  line is not under the array after the reverse (toward where it was last seen, else the last side) = the L corner.
  The backup-only fixes (north across a rejected board, A2-A5 entry pairs) are NOT in full_run.cpp; user: do not consider the backup. Uploaded, maps + log wiped.
- **Log 20261213_115028:** new recovery found every loss by reversing (L corner too), but after the rejected false board
  (309 cm) the line was lost 4x in 60 cm, and the 9x9 entry saw NO marker band in 40 cm (north from the wobbly part) -> stop.
  User: the line is lost at the same point every run -> **`ir_trace` env (src/ir_trace.cpp)**: motors off, hand push on
  battery, 8 IR every 0.5 cm of right-encoder travel (max 60 cm) in RAM, saved to EEPROM 990/1000+ after 2 s still
  (>= 5 cm only), printed at the next boot. Overwrites the full_run event-log area: wipe after re-uploading full_run. Uploaded.
- **Ramp IR fix (full_run.cpp, 2026-12-13):** trace logs/ir_trace_20261213_115941.log on the UPWARD RAMP just before
  Section B (user): 0-7 cm and 31-39 cm all 8 sensors ~1023; 7-19 cm white beside the line 650-1020 (A0-A2 above their
  thresholds) -> old error pulled toward A0 by up to ~1000. `ltReadLine()`: a sensor counts only if above its threshold
  AND within `LT_REL_MARGIN` 60 of the darkest sensor of the same reading; >= `LT_ALL_DARK` 6 sensors counted -> error 0
  (drive straight). Replayed on the trace: 7-19 cm error ~+500 (line under A3-A5) instead of -600; all-dark parts 0.
  Uploaded, maps + log wiped.
- **9x9 start by side walls (full_run.cpp, 2026-12-13, user):** log 120658: false board on the ramp crest (302 cm, all
  8 sensors dark ~7 cm), rejected only after 28 cm (A3/A4 sat on the line = "black"), robot off the line, then the real
  board was detected late (probably blocked by the 12 deg axis rule while crooked) -> marker behind it -> no band in 40 cm.
  `enterB()` now pings F/L/R in turn (20 ms); both side walls 2-9 cm on 3 readings = `wallStart` (E_BWALLS a=2). No walls
  by `B_NO_WALL_CM` 20 -> reject (E_BREJECT 6, back to the line). With walls: marker missed at 40 cm / box too long /
  too short / white too long -> `startByWalls()` (axle centre = wallStart + 12.5 + 2.7 cm, reverse if > 2 cm past,
  E_BMARK 4); front wall -> start from the front reading. Marker + `bStartWalls()` still preferred. Uploaded, wiped.
- **Transition test env `line_to_b` (2026-12-13):** same src/full_run.cpp with `-DLINE_TO_B_TEST`: after GO state =
  ST_LINE (no 4x4, no exitDrive, no map save), line following -> 9x9 entry (walls / marker / rejects) -> first 9x9
  `scanCell()` -> stop "TRANSITION TEST done". Env `full_run` unchanged. Uploaded (line_to_b), maps + log wiped.
  Upload env full_run again for real runs.
- **Transition fixes 1 + 2 (full_run.cpp only, 2026-12-13):** (1) marker accepted -> the stationary `bStartWalls()` may fail if
  both walls were already confirmed while driving (`wallStart >= 0`); only "never both walls" stops. (2) `axisAvg/lineAxis`
  are global, reset once per line stage, so a rejected false board keeps the line direction; the board test stores `bNorth`,
  `enterB()` holds yaw `bNorth`, and `bAcceptNorth()` (yawDeg -= bNorth, gridYaw/heading 0) runs only when the start is
  accepted (marker, walls, wall ahead). Uploaded as line_to_b, maps + log wiped: user reports the transition test PASSED.
- **2026-12-13: full_run uploaded (with transition fixes 1 + 2), maps + log wiped.** Ready for run 1.
- **Battery runs 20261213_122903 and 133939 = two full run-1 successes (user: both reached the end point).** 133939: ramp
  crest false board (299 cm) rejected by no walls, real board 7 cm later, marker (box 11.3) + walls 7.0/3.6, offset +3.5,
  35+ B cells, no faults. 122903: marker missed, start by walls left the robot ~10 cm short (first cell sides open), front
  walls re-synced it. Event log still fills at ~142 s (end not logged). 9x9 heading fixes mostly negative (-3..-9.5 deg).
- **Start by walls = measured entrance edge (full_run.cpp, 2026-12-13):** log 135306: board detected late (robot crooked
  23 deg after a line loss, 12 deg axis rule), walls already beside it, marker missed -> started one cell too far ->
  9x9 map shifted -> "whole 9x9 explored" after 3 cells. `startByWalls()` now: walls present (1 or 2) -> reverse
  (`bWallSeek`, SHIFT_PWM, heading 0, L/R pings) to both walls, then until they end = entrance; no wall -> forward until
  both begin = entrance; then forward 15.2 cm (`B_WALL_TO_CENTRE_CM`) -> axle at the centre. Each search max
  `B_EDGE_SEEK_CM` 30; not found -> old estimate (E_BWALLS a=5). Events E_BWALLS a=3/4 = edge found reversing/forward.
  Marker path unchanged. Uploaded, maps + log wiped.
- **2026-12-13: full_run.cpp replaced by the user's pasted version** (old SHARP/SEARCH line follower, old 9x9 entry, B_MIN_LINE_CM 250;
  previous ltReadLine version in scratchpad full_run_ltfollower_20261213.cpp). Uploaded, maps wiped. Then line-only smoothing
  (user: sudden decelerations; only ONE sharp L, the rest are curves): `lineDrive()` speed-up `LINE_SLEW_PWM` 4, slow-down
  `LINE_DECEL_PWM` 3 per loop, `SHARP_BRAKE_MS` 220, PD speed drop on curves gradual (0.5/loop), SHARP only for a real L
  (4 dark in a row from one edge, other edge pair white; `SHARP_TRIGGER` unused). Uploaded, maps wiped.
- **Line smoothing S1-S4 + fail-safes F1-F5 (full_run.cpp, 2026-12-13, user approved all):** S1 filtered line position
  (`LINE_POS_ALPHA` 0.5, step <= 600/loop), S2 `LINE_DIFF_SLEW` 30 -> 10 and steering cap `LINE_STEER_MAX` 45, S3 `lineWheels()`:
  both wheels forward, inner >= `LINE_INNER_MIN` 15, speed drops with error OR gyro rate (`LINE_RATE_SLOW_DPS` 90), S4 loss
  < `LINE_COAST_CM` 4 cm / 400 ms -> coast at 40 with last steering. F1 last good sample (|err| < 600) -> recovery reverses
  to it + 2 cm (2-10 cm) holding its heading; F2 pivot <= `SEARCH_MAX_DEG` 100 either side of that heading (SHARP_MAX_DEG
  150 -> 110); F3 heading > 150 deg from a slow travel direction (`LINE_REF_CM` 20) -> turn back + F1; F4 7+ black 4 cm before
  250 cm -> F1; F5 stop after 8 recoveries / 600 cm / 60 s. New event `E_RECOVER`, `E_LINESTOP` codes 5-7. Uploaded, maps wiped.
  Previous file: scratchpad full_run_before_S1F5.cpp.
- **Recovery reverse = line_test rule (2026-12-13, user's idea):** while reversing (F1) the line is accepted only within
  `LINE_CENTRED_ERR` 1000 of the centre (3 votes); seen but off centre at the end of the reverse -> pivot toward the side it
  is on (else the last-seen side). Gyro limit (F2) kept instead of line_test's 15 cm wheel-travel limit. Uploaded, maps wiped.
  **UNDONE the same day (user: it did not work):** back to accepting any found line while reversing, pivot to the last-seen
  side; `LINE_CENTRED_ERR` removed. S1-S4 / F1-F5 kept. Uploaded (56334 bytes), maps wiped.
- **Line thresholds (full_run.cpp, 2026-12-13, user: robot deviates from the line):** `readLine()` uses fixed
  `LINE_THRESHOLD` {835,807,830,843,848,810,848,920}: dark = above it, position weight = value - threshold (line_test
  style). Same dark limits as before (midpoints of IR_LINE_WHITE/BLACK); the change is that grey sensors beside the line
  no longer pull the position. Built (56050 bytes), not uploaded.
- **Option A (full_run.cpp, 2026-12-13, user): line follower = the 7-step line_test logic.** `followLineToB()`: readLine
  (LINE_THRESHOLD) -> PD KP 0.018 KD 0.035, base 75 / max 90 / min 25, no slew, no smoothing, no L-corner mode. Lost 3
  readings -> `lineRecover()`: ramp to 0 (3 PWM/6 ms), reverse 40 until any sensor sees black (max 6 cm / 2 s), centred
  (|e| < 1000) -> follow, else turn in place 40 toward the line until centred twice, max 15 cm wheel travel -> else
  `LINE STOP: line lost (turn limit reached)` (E_LINESTOP 3). Kept: front stop, gyro check, 9x9 board test (B_MIN_LINE_CM 250)
  + line-axis north, event log (E_LOST / E_FOUND 1 = centred after reversing, 2 = turn), LineDiag. S1-S4 / F1-F5 removed
  (previous file: scratchpad full_run_before_optionA.cpp). Uploaded (49912 bytes), maps NOT wiped.
- **Reverted to the user's pasted version (2026-12-13, "upload this code only"):** src/full_run.cpp = S1-S4 / F1-F5 follower
  with the old scaled `readLine()` (no LINE_THRESHOLD, no option A). Uploaded (56334 bytes), maps NOT wiped. Option A copy:
  scratchpad full_run_optionA.cpp.
- **Option A restored (2026-12-13, user: "only use the line following logic from" line_test):** src/full_run.cpp = the
  user's paste + LINE_THRESHOLD readLine + line_test 7-step follower (same as the earlier option A). Uploaded (49912 bytes), maps NOT wiped.
- **Line ignores A7 (2026-12-13, user: "use 7 of 8"):** user had restored the S1-F5 file on disk (old scaled readLine) and chose
  that as the base. `readLine()` skips `LINE_SKIP_SENSOR` 7 for found/pos/dark/d[] (d[7] always false); `allDark` counts all
  8 for the 9x9 board test and F4 off-bridge (7 of 8). L-corner A7 side = A3-A6 dark + A0/A1 white; A0 side needs A5/A6 white;
  "centred" checks use A6 as the left edge. Built (56488 bytes), not uploaded.
- **Option A again (2026-12-13, user):** src/full_run.cpp = option A (line_test logic, all 8 sensors, LINE_THRESHOLD).
  Uploaded (49912 bytes), maps wiped. The S1-F5 + skip-A7 version: scratchpad full_run_S1F5_skipA7.cpp.
  Note: VS Code saving its open copy of full_run.cpp has overwritten the file before; revert the tab after changes.
- **Ramp fix on option A (2026-12-13, user photo: robot drifts right of the line up the ramp to the 9x9):** event log
  (logs/eventlog_20261213_optionA.log) = 1 loss at the L corner, board at 275 cm, marker missed (robot offset right).
  `readLine()` position: sensor counts only if above LINE_THRESHOLD AND within `LINE_REL_MARGIN` 60 of the darkest
  sensor; >= `LINE_ALL_DARK` 6 counted -> pos 0 (straight). dark/d[] unchanged (board test, acquire). Uploaded (50046 bytes), maps wiped.
- **No line-length limit (2026-12-13, user):** `B_MIN_LINE_CM` (250 cm) removed; the 9x9 board test = 7/8 black for 7 cm,
  straight on a grid axis, from the first cm of line. Built (50014 bytes), not uploaded.
- **9x9 entry far band (2026-12-13, log eventlog_20261213_nolimit):** board at 276 cm (fires inside the marker box), only the
  far band seen (20.5 cm), then the 40 cm limit came before the 16 cm far-band rule -> stop. Now `B_FAR_BAND_BLACK_CM` = box + 1.5
  (13 cm) of black after a single band = far band; the robot reverses to the box centre if > 2 cm past it (E_BMARK 3, len = black cm).
  Uploaded (50322 bytes), maps wiped.
- **Line speed (2026-12-13, user: faster):** `LINE_BASE_PWM` 75 -> 90, `LINE_MAX_PWM` 90 -> 110 (MIN 25, KP/KD, recovery 40 unchanged). Built, not uploaded.
- **Ramp fix v2 (2026-12-13, user's pasted version + one change):** `readLine()` splits dark sensors into contiguous groups and
  uses only the group nearest `lineLastPos` (cut to `LINE_MAX_WIDTH` 3 sensors if wider); `exitDrive()` resets lineLastPos to 0.
  Change vs the paste: >= `LINE_ALL_DARK` 6 dark -> pos 0 (straight) with lineLastPos kept (holding the last position would
  keep turning over the ~7 cm all-black ramp parts). `LINE_REL_MARGIN` removed. Uploaded (50636 bytes), maps wiped.
- **Reverted to the user's pasted S1-S4 / F1-F5 version again (2026-12-13, "upload this"):** old scaled `readLine()`,
  `B_MIN_LINE_CM` 250, old far-band rule (16 cm), line speed 75. Uploaded (56334 bytes), maps NOT wiped. The ramp fix v2
  version (option A + groups, speed 90/110, far-band fix): scratchpad full_run_rampv2_20261213.cpp.
- **Smoother line deceleration (2026-12-13, on the S1-F5 version):** `LINE_DECEL_PWM` 3 -> 2 per 6 ms (75 -> 0 in ~225 ms),
  `SHARP_BRAKE_MS` 220 -> 350. 9x9 board detection no longer hard-stops: the wheels keep turning and `enterB()` eases from
  the line speed down to `ENTRY_PWM` (`entryPwm`, same rate) while it already watches the marker. Uploaded (56746 bytes), maps wiped.
- **2026-12-13: VS Code overwrote full_run.cpp with an old version (16:22:47);** restored from the user's file
  `New folder/olunga oodutham===================.cpp` (S1-F5 version), then the smoother deceleration was re-applied
  (`LINE_DECEL_PWM` 2, `SHARP_BRAKE_MS` 350, no hard stop at the 9x9 board, `enterB()` eases `entryPwm` to ENTRY_PWM).
  Overwritten copy: scratchpad full_run_disk_1622_vscode.cpp.
- **Line follower 1/2/3/5/7 (full_run.cpp, 2026-12-13, user: only ONE sharp L, the rest are curves):** (1) `sharpUsed`:
  the L pivot fires once per line stage. (2) L votes only when |gyroRate| < `LINE_L_CALM_DPS` 30. (3) |posF| 1500 -> 2500
  lowers the speed target 60 -> `LINE_EDGE_PWM` 48 (base drop 1/loop). (5) New mode ARC: line lost with |posF| >= 800
  (curve) -> at once, else after the S4 coast -> forward arc 45/10 toward lastDir, line found 2x -> NORMAL (E_FOUND 3);
  > 45 deg or > 12 cm -> F1 recovery (brake/reverse/pivot). ARC distance counts as line cm. E_LOST a=8 = arc.
  (7) 3 dark from one edge + other edge pair white (calm, L not used) -> speed target 40 for 150 ms. Uploaded (59512 bytes), maps wiped.
- **L pivot gated (full_run.cpp, 2026-12-13, user photo: ONE sharp L, ~200 cm from the 4x4 exit, a RIGHT turn):** logs
  readlog_20261213_*: false SHARP triggers at 44-46 cm (A7 side -> wrong pivot -> line stop; A0 side -> used up `sharpUsed`,
  so the real L at ~200 cm was taken as curve arcs, lost 6x). Now no L pivot before `SHARP_MIN_LINE_CM` 150 and only
  `SHARP_ONLY_SIDE` 1 (A0 = right = clockwise pivot). Uploaded (59284 bytes), maps wiped.
- **9x9 entry: keep moving until the side walls (full_run.cpp, 2026-12-14, user):** log eventlog_20261214_100048: line OK
  (305 cm, 1 SHARP at 201 cm, 0 lost), then a false board (ramp crest) at 305 cm -> no marker in 40 cm, walls 164/39 -> stop.
  `enterB()` returns `EntryResult`; pings F/L/R in turn every 20 ms; L AND R < `B_START_WALL_CM` 12 on `B_WALL_VOTES` 2 rounds
  = walls (from the first round, E_BWALLS a=2). No walls by `B_NO_WALL_CM` 30 cm / timeout -> `ENTRY_BACK` (E_BREJECT, yaw
  north undone, no stop) -> `lineStage()` resumes `followLineToB()` (max `B_ENTRY_TRIES` 4). Walls but no marker -> start by
  walls when cm >= max(40, walls + `B_WALL_TO_CENTRE_CM` 15.2), reverse if > 2 cm past (E_BWALLS a=4, E_BMARK 4). Marker and
  wall-ahead paths unchanged. Line cm, line axis, north and `sharpUsed` are globals reset once per line stage, so a return
  continues the same stage. Uploaded (60278 bytes), maps wiped.
- **2026-12-14: user's src/good.cpp uploaded (env `good`, 53300 bytes), maps + event log wiped.** good.cpp = the
  line_test follower (ltReadLine + ltRecover) with the side-wall 9x9 entry (B_NO_WALL_CM 20 reject, entrance-edge
  startByWalls), no B_MIN_LINE_CM. It does NOT have the 2026-12-13/14 full_run.cpp changes (single L, ARC, keep moving to
  walls). src/full_run.cpp unchanged. Boot banner still says "full_run.cpp". To go back: `pio run -e full_run -t upload`.
- **Log eventlog_good_20261214_102345 (good.cpp, battery 4.03 V):** 4x4 exit (-3,0) at 13.1 s (band 3.3 + box 10.2), proven
  14.3 s; line 325 cm, lost 2x at the L (209/216 cm, both found by reversing); board 327 cm, walls 6.4/4.1 while driving,
  marker box 11.1 + walls 7.4/3.6, offset 3.4; 9x9 31 cells by 141 s, no faults, then the log FILLED (275 events), end unknown.
  9x9 heading fixes again mostly negative (-3..-8.9 deg). Reading the log over COM7 reset the robot into "RUN 3" (runCount++).
- **End-point signal (good.cpp only, 2026-12-14, user):** `foundSignal()`: motors stop `FOUND_STOP_MS` 3 s (gyro + log keep
  running). 4x4 exit (seen while driving, `exitSignalPending`) -> shown at the next cell stop (start of `scanCell()`), LED
  blinks fast 3 s then off. 9x9 finish (found in `scanCell()`) -> LED on 3 s and stays on. Built (53576 bytes), not uploaded.
- **Section B only `src/good_b.cpp` (env `good_b`, 2026-12-14, user: run only the 9x9, do not change good.cpp):** copy of
  good.cpp (with the end-point signal); setup() loads the 9x9 record and calls `startB(0)` after the gyro calibration
  (robot centred on the 9x9 start cell facing in): proven -> saved path, partial -> continue, none -> explore. No 4x4,
  no line. Uploaded (53534 bytes), maps + event log wiped. good.cpp untouched by this.
- **Log eventlog_goodb_20261214_105027 (good_b.cpp):** boot said "saved 9x9 shortest path" -> the explore run proved and
  saved the 9x9 (its log was overwritten). Replay run (mode 3, battery 4.02 V): N, E x2 (49 cm), S, then E: 4 wall contacts
  in a row (12.3 / 12.8 / 23.5 / 18.3 cm), log ends at 22.8 s with no finish. Heading fixes -3.1/-6.5/-6.0. Replay uses
  REPLAY_PWM 150 + multi-cell moves (explore = 120, 1 cell, no faults). Not changed yet.
- **PENDING (user approved, apply only when asked), good_b.cpp only:** (1) `REPLAY_PWM` 150 -> 120; (2) replay one cell per
  move in `routeStep()` with a quick per-cell stop (`fixHeading()` + front-wall sync, no full scan). Reason: replay hit side
  walls 4x (log 105027) while exploring had no faults.
- **2026-12-14: good.cpp uploaded again (53576 bytes, with the end-point signal), maps + event log wiped.**
- **2026-12-14: committed + pushed to origin/harish (user request, 7 commits ce35721..8b56a5c)**, author Harishpavan1029,
  each with Co-authored-by Mathusayini, Sajeevan Sivakumar, Krishanth26 (4 authors, no Claude trailer per user). .gitignore
  now ignores .pio/build/ (project.checksum untracked) and backups/. Logs are committed as before.
- **2026-12-14: harish merged into main (no squash, merge commit 6fdf953, pushed).** Conflicts: src/main.cpp and README.md kept
  main's (teammates' V23 4x4 explorer, user choice); platformio.ini = harish's. Default env still builds main.cpp at
  monitor 500000 (teammates' main.cpp uses Serial 115200). Branch harish is now behind main by that merge commit.
- **Open-cell fixes 1 + 2 (good.cpp only, 2026-12-14, user):** (1) `refreshGyroBias()` in `scanCell()` after the 3 pings:
  64 still gyro samples, blended 50/50 into `gyroBias`; skipped if spread > 150 LSB or > 400 LSB from the old bias
  (log `GYRO BIAS: a -> b`). (2) Cell-edge sync in `moveForward()`: `EdgeTrack` per side (wall < `EDGE_WALL_CM` 12, open
  > `EDGE_OPEN_CM` 20 / no echo, 2 readings confirm); edge = midpoint, -/+ `EDGE_LAG_CM` 1.0, must be within `EDGE_TRUST_CM` 4
  of a cell edge (k*25+12.5, sensor 2.7 cm ahead of the axle), |yaw| <= 8; `EDGE_GAIN` 0.7 of the error is added to the
  distance (`adj`, cap +-6), the target shrinks unless it came from a front wall. Log `CELL EDGE L/R ... err= shift=`,
  event `E_EDGE` (fixes, total shift, last error) once per move with edges. Built (56068 bytes), not uploaded. Tune
  EDGE_LAG_CM from the logged errors (wall->open and open->wall errors should average ~0).
- **Line speed +25 (good.cpp, 2026-12-14, user):** `LT_BASE_SPEED` 75 -> 100, `LT_MAX_SPEED` 90 -> 115 (min 25, search/reverse 40, KP/KD unchanged). Built, not uploaded.
- **Sharp turn without reversing (good.cpp, 2026-12-14, user: 2 reverses at the sharp turn):** `ltRecover()`: line lost with |lastError| >= `LT_SHARP_EDGE_ERR` 2000 (outer sensors) -> pivot toward it at once (ramps from the line speed into 40/-40, no stop, no reverse) until centred 2x, max `LT_SHARP_MAX_DEG` 120 / 3 s; not found -> `rotateTo()` back and the old reverse recovery. Event `LINE FOUND again (sharp turn pivot, no reverse)` (E_FOUND a=2, c = deg*10). Lost near the centre (gaps, straights) unchanged. Uploaded (62982 bytes), maps NOT wiped.
- **Shortest-path speed +25 (good.cpp, 2026-12-14, user):** `REPLAY_PWM` 150 -> 175 (explore 120, start 70, end slow-down unchanged). Built, not uploaded. good_b.cpp still 150 (its pending fix would lower it to 120).
- **Faster turns (good.cpp, 2026-12-14, user approved fixes 1/2/3/5):** (1) `LAT_FIX_CM` 1.5 -> 2.5 (fewer 30 deg side-fix turns; small offsets steered out while driving). (2) `pingMedian()` gap 30 -> `PING_GAP_MS` 15 ms; replay `routeStep()` reuses the side-fix front reading as the move's frontHint (re-measured only if fixLateral moved). (3) Gyro zero no longer a separate 0.2 s stop: `biasBegin()` before the scan pings, `updateGyro()` collects raw z, `refreshGyroBias()` after (needs >= 20 samples). (5) No blocking `evFlush()` in `turnTo()` or at the end of `moveForward()`; events are written by evPump during the next move, at the cell scan, or by stopRun / finish. Not done: faster pivot (4), shorter waits (6), arc turns (7). Built, not uploaded.
- **No log in the speed run (good.cpp, 2026-12-14, user):** `speedRun` = mode 3 (saved 4x4 path, runs 2/3): `evLog()` returns at once (queue stays empty, nothing written, old EEPROM log kept) and `diagEnd()` skips the line record. Serial prints and RunDiag at stops unchanged. If the 9x9 is still unproven in such a run, its exploring is not logged either. Built, not uploaded.
- **Speed run quick turns + line +25 (good.cpp, 2026-12-14, user):** only when `speedRun` (mode 3). Line: base/max = `LT_BASE/MAX_SPEED` + `SR_LINE_BOOST` 25 (125/140; run 1 still 100/115). Route `routeStep()`: one `ping()` per side before a turn (no 3-ping medians), no measureLateral/fixLateral after the turn, one front ping as the move frontHint. `rotateTo()`: pivot `SR_TURN_PWM` 85 (72), settle `SR_TURN_SETTLE_MS` 20 (60). `turnTo()`: centre before a turn only if |along| > `SR_ALONG_FIX_CM` 2 (1). `moveForward()` end: wait `SR_MOVE_END_MS` 30 (100), single front ping. Not done: arc turns while moving. Built, not uploaded. User keeps the proven maps (upload only, no wipe).
- **2026-12-14: good.cpp uploaded (57222 bytes, speed-run quick turns + line +25), maps NOT wiped (user testing speed runs).**
- **Speed-run wall correction while driving + sharp-turn anticipation (good.cpp, 2026-12-14, user):** (1) speed run only: `moveForward()` pings F,L,R (`which`, each side every 45 ms; explore keeps F,L,F,R), heading hold `SR_HEAD_KP` 3.0 / `SR_TRIM_MAX` 45 (2.2 / 30), `routeStep()` skips `fixHeading()` (no stop), `recoverFromContact()` skips `fixLateral()`. (2) line (all runs): `LT_SHARP_EDGE_ERR` 2000 -> 1500; the line at the edge is remembered `LT_EDGE_MEMORY_MS` 100 ms (`edgeErr/edgeMs`) and passed to `ltRecover(..., recentEdge)` so a loss just after counts as the sharp turn (pivot, no reverse); |error| >= `LT_EDGE_SLOW_ERR` 2500 slows the base to `LT_EDGE_PWM` 60 (`curBase`, down 6 / up 3 per 6 ms loop); after a recovery the base restarts from <= 60; line start now ramps from ENTRY_PWM. Built, not uploaded.
- **2026-12-14: good.cpp uploaded (57536 bytes, speed-run wall correction + sharp-turn anticipation), maps NOT wiped.**
- **9x9 start alignment (good.cpp, 2026-12-14, user chose solutions 1 + 2):** (1) all runs: `enterB()` fits gap vs travel per side wall (`wallFitAdd`, readings 2-9 cm) while driving in; `wallNorthApply()` (called by `bAcceptNorth()`) sets bNorth = mean yaw - theta (theta = asin(slope L) / asin(-slope R), >= 5 samples over >= 6 cm per side, |theta| <= 15, L/R within 5 deg), else keeps the line direction. Log `9x9 WALL NORTH` (E_BNORTH: used, deg*10, samples L<<8|R). (2) before the 9x9 saved path (`startB` -> ST_B_ROUTE): `bStartSet()` pingMedian L/R/F, `fixLateral(lat,f,B_SET_LAT_CM 1.0)` (new optional minCm arg), front wall -> alongCm, `fixHeading()`. Built (60126 bytes), not uploaded.
- **2026-12-14: good.cpp uploaded (60126 bytes, 9x9 wall north + start set), maps NOT wiped.**
- **Laptop map backup / restore (good.cpp + tools/map_backup.py, 2026-12-14, user chose "restore from laptop"):** at boot,
  right after the banner, the robot prints `MAINT?` and listens 400 ms (`MAINT_WINDOW_MS`) for `k`. With `k` it enters
  `maintenanceMode()`: it never drives, the double-reset check is skipped and its flag cleared, the LED blinks slowly.
  Line commands: `D` dumps EEPROM 0..799 (A record 0, B record 512) as `EE aaaa hh..`, and `W aaaa hh..` writes up to
  16 bytes inside 0..799. The event log is never touched. Without `k` the boot is unchanged (400 ms later).
  `python -I tools/map_backup.py backup` -> logs/maps_<date>.hex (prints A/B: proven, length, run count, CRC);
  `restore <file>` writes it and verifies it by a second dump; `show <file>` needs no robot. Press RESET afterwards to run.
  Uploaded (62592 bytes); the maps were already wiped (double reset), so run 1 must make them again before the first backup.
- **Speed run: moves +10 and fewer-turn route (good.cpp, 2026-12-14, user: solution 1 only +10, not full speed; and solution 2):**
  speed run only. (1) saved-path moves (`maxPwm == REPLAY_PWM`): start 70 -> 80, slow-down curve `MIN_PWM`+10 (55+10+5*cm left),
  top 175 -> 185 (`SR_MOVE_BOOST` 10); explore moves unchanged. (2) `routeStep()` uses `turnRouteNext()`: backwards Dijkstra over
  (cell, heading) on CONFIRMED edges (`turnRoute()`, `ctg[cell][h]`), cost cell `SR_CELL_COST` 2, 90 deg turn `SR_TURN_COST` 4,
  U-turn 7 (a turn = 2 cells), 4x4 goal includes the turn to face `exitDir`; straight wins ties; straights merged up to 8 cells
  while straight on stays optimal; start cell blocked as before. Run 1 / non-speed route still uses `floodRoute()`. Built (63678 bytes), not uploaded.
- **2026-12-14: good.cpp uploaded (63678 bytes, speed-run moves +10 + fewer-turn route), maps NOT wiped.**
- **Logs off (good.cpp, 2026-12-14, user: "i do not need logs anymore"):** `LOGS_ON` = false: `evLog()` returns at once (no
  event log in any run), `diagEnd()` writes no line record, the run record (`EE_RUN`) is not written. The boot still prints
  whatever old log/records are in EEPROM. Serial prints unchanged. Set `LOGS_ON` true to record again. Built, not uploaded.
- **2026-12-14: good.cpp uploaded (61104 bytes, logs off), maps not touched by the upload.**
- **No double-reset wipe (good.cpp, 2026-12-14, user approved):** setup() no longer calls `checkDoubleReset()`; it only clears
  the flag byte (4000). A RESET, power bounce, USB plug or COM7 open never wipes the maps. Wipe on purpose only:
  `python -I tools/map_backup.py wipe` (maintenance command `X`, reply `MAPS WIPED`) or serial `r` while stopped.
  Uploaded (60856 bytes).
- **Map backup inside the robot (good.cpp, 2026-12-14, user: "save the map once in the memory and retrieve it"):** the first
  time a section's map is saved as proven, `mapBackupOnce()` copies the record once to `EE_BACKUP` 3000 + its address (A 3000..,
  B 3512..; never overwritten after). At boot `restoreMapsFromBackup()` prints `4x4 map:` / `9x9 map:` (OK / RESTORED from the
  robot backup / none) and copies a missing or broken record back. `wipeMaps()` (laptop wipe / serial r) also clears both
  backups, so a new maze starts clean. Uploaded (61664 bytes).
- **Manual wipe jumper (good.cpp, 2026-12-14, user idea "pin to 5V"; done as pin -> GND):** `checkWipeJumper()` at boot (after the
  MAINT? window): `WIPE_PIN` 53 with INPUT_PULLUP reads LOW for the whole 1 s -> `wipeMaps()` (maps + robot backups), LED fast
  blink until the jumper is removed, then LED on and wait for RESET. GND instead of 5 V: a 5 V jumper needs an external pull-down,
  otherwise a floating pin could wipe by itself. Uploaded (62082 bytes), maps not wiped.
- **Double RESET wipe back (good.cpp, 2026-12-14, user: one RESET = next run, two = wipe):** setup() calls `checkDoubleReset()`
  again, after the 0.4 s MAINT? window (armed ~0.5 s after power-on, cleared at 3 s by `serviceDoubleReset()`). A second RESET
  inside that window wipes maps + robot backups + log. Power bounce (ms) and the laptop scripts (maintenance mode clears the flag)
  do not count; a serial monitor opening COM7 twice within 3 s still does. Pin 53 jumper and laptop wipe kept. Uploaded (62362 bytes), maps wiped.
- **Line +25 after the L turn (good.cpp, 2026-12-14, user, run 1 and speed run):** `lPassed` (reset once per line stage): set at
  the first `ltRecover()` that started from a line lost at the edge (`ltLastWasSharp`) and found it again, after >=
  `LT_L_MIN_LINE_CM` 150 cm. Then base/max += `LT_AFTER_L_BOOST` 25: run 1 100/115 -> 125/140, speed run 125/140 -> 150/165.
  Log `L TURN PASSED at line cm=`. L followed without a loss -> no boost. Uploaded (62556 bytes), maps wiped.
- **2026-12-14 16:47: good.cpp replaced by the user's pasted version** (header "section B entry point adj"; code = the
  maintenance-mode version, commit 19df26a). It does NOT have: speed-run moves +10 / fewer-turn route, logs off, robot map
  backup, pin 53 wipe jumper, laptop `X` wipe command, line +25 after the L. Double-RESET wipe = the original one (armed after the
  MAINT? window). Previous file: scratchpad good_before_paste_20261214_1646.cpp. Uploaded (62592 bytes), maps NOT wiped.
- **Speed run +25 and shorter turns (good.cpp = user's paste + these, 2026-12-14, user):** speed run only. Line `SR_LINE_BOOST`
  25 -> 50 (base/max 150/165). Saved-path moves `SR_MOVE_BOOST` 25: start 70 -> 95, slow-down curve 55 -> 80 + 5/cm, top 175 -> 200.
  Turns: `SR_TURN_PWM` 85 -> 100; slow part starts at max(`SR_TURN_SLOW_DEG` 15, |gyro rate| x `SR_TURN_LEAD_S` 0.12 s) to go
  (explore 25); centre before a turn only if |along| > `SR_ALONG_FIX_CM` 3 (was 2). Run 1 unchanged. Uploaded (62766 bytes), maps NOT wiped.
- **Speed-run line -10 (2026-12-14, user):** `SR_LINE_BOOST` 50 -> 40 (speed-run line base/max 140/155; run 1 still 100/115). Uploaded (62766 bytes), maps NOT wiped.
- **Speed-run line -15 (2026-12-14, user):** `SR_LINE_BOOST` 40 -> 25 (speed-run line base/max 125/140, as before today's +25; run 1 100/115). Uploaded, maps NOT wiped.
- **Speed-run maze moves -25 (2026-12-14, user):** `SR_MOVE_BOOST` 25 -> 0 (saved-path moves back to start 70, curve 55 + 5/cm, top 175). Faster turns kept. Uploaded (62672 bytes), maps NOT wiped.
- **2026-12-14: good.cpp = the user's pasted version again (same as commit e6d26c1; speed-run turn changes from 9cc20b2 removed: SR_TURN_PWM 85, SR_ALONG_FIX_CM 2, no SR_TURN_SLOW_DEG / SR_MOVE_BOOST).** Uploaded (62592 bytes), maps NOT wiped.
- **9x9 entry: smooth slow-down + no reject during the marker (good.cpp, 2026-12-14, user chose A + B):** (A) the board test in `followLineToB()` no longer calls `haltMotors()`; `enterB()` slows from the line speed ((lineL+lineR)/2) to ENTRY_PWM at LINE_DECEL_PWM per 6 ms while it already watches the marker; `lineStage()` writes diagEnd(1) + evFlush only after `enterB()` (no blocking EEPROM writes while rolling). (B) the no-side-walls reject (`B_NO_WALL_CM` 20) counts from where `enterB()` starts (`cmStart`), and never fires once the near band + box are seen (st >= 2). Pattern rejects (white too long, box too short/long) unchanged; marker OK but never both walls is still a stop. Uploaded (62982 bytes), maps NOT wiped.
- **Speed-run top move speed 175 -> 150 (good.cpp, 2026-12-14, user):** new `SR_REPLAY_PWM` 150 used by the speed-run branch of `routeStep()` (4x4 and 9x9 saved paths). Run 1's drive to the 4x4 exit keeps `REPLAY_PWM` 175. Start 70, slow-down 55 + 5/cm unchanged. Uploaded (62982 bytes), maps NOT wiped.
- **2026-12-14: good.cpp = the user's pasted version again (= commit e6d26c1).** Removes the 9x9 entry smooth slow-down / no-reject-during-marker fix and the speed-run `SR_REPLAY_PWM` 150 (speed-run moves back to 175). Previous file: scratchpad good_before_paste2_20261214.cpp. Uploaded (62592 bytes), maps NOT wiped.
- **Speed-run top move speed 150 again (good.cpp = paste e6d26c1 + only this, 2026-12-14, user):** `SR_REPLAY_PWM` 150 in the speed-run branch of `routeStep()`; run 1 route keeps `REPLAY_PWM` 175. Uploaded (62592 bytes), maps NOT wiped.
- **Wall re-check before saving a path (good.cpp, 2026-12-14, user chose fix A):** photo + backup maps_20261214_190602: the 9x9 path was 26 cells because a FALSE wall (cell -2,3 edge N, next to unvisited -3,3 / -4,3; probably the post at a wall end) blocked a 22-cell path. Now in `exploreStep()`, when the path is proven, `findSuspectWall()` looks for a recorded wall between a visited and an unvisited cell (both inside the maze; outer walls, the 4x4 exit edge and the 9x9 entrance never) that would shorten the optimistic path if open (largest saving first). The robot drives there (`checkCell`, exploreDirection target), faces it, squares + side fix, `pingMedian` again, `recordEdge()` (open -> wall removed, exploring continues the shorter way). Each edge once (`rechecked[]`), max `RECHECK_MAX` 4 per section; unreachable -> skipped. Log `WALL RE-CHECK ...`, event E_RECHECK. Run 1 only (speed runs do not explore). Simulated on the 190602 map: first pick = that wall (26 -> 22). Uploaded (63858 bytes), maps wiped.
- **2026-12-14: good.cpp = the user's pasted version again (= commit e6d26c1) + event log off.** Removes the wall re-check and the speed-run `SR_REPLAY_PWM` 150 (speed-run moves back to 175). New `LOG_EVENTS` = false: `evLog()` returns at once in every run (user: EEPROM log space not enough), so the boot prints only the old log. Line/run diagnostics records unchanged. Previous file: scratchpad good_before_paste3_recheck_20261214.cpp. Uploaded (60428 bytes), maps wiped.
- **Old event log erased (good.cpp, 2026-12-14, user):** with `LOG_EVENTS` false, setup() sets the log count (`EE_LOGN` 3996) to 0xFFFF before `evPrint()`, so the boot prints `EVENT LOG: none` (old bytes at 800..2999 are left but unreachable). Uploaded (60492 bytes), maps not touched.
- **Keep measured edges + straight-first (good.cpp, 2026-12-14, user, from the algorithm review):** (1) `recordEdge(..., keepKnown)`: when `scanCell()` re-scans a cell that was already visited, the LEFT/RIGHT readings never change an edge that is already known (log `MAP: keep measured edge X ...` when they disagree). Cause: off-centre side readings can see a wall-end post (~7 cm diagonally) and turn a correct open edge into a false wall. The front reading still updates (a real wall ahead is never ignored); the first scan of a new cell still overwrites edges known from a neighbour. (2) `exploreDirection()` tie-break straight, left, right, back (was left first). Built (62834 bytes), not uploaded.
- **Logs removed (good.cpp, 2026-12-14, user):** the earlier `LOG_EVENTS` switch + log erase had been lost from the file on disk (probably a VS Code save); replaced by `LOGS_ON` = false in SETTINGS: no event log (`evLog`), no line record (`diagEnd`), no run record (`EE_RUN` writes) in any run; at boot the old event log count, run record and line record are erased (boot prints "none"). Uploaded (60660 bytes) with keep-measured-edges + straight-first, maps wiped.
- **Explore tie-break back to left first, improved (good.cpp, 2026-12-14, user: straight first took too long):** `exploreDirection()` among directions equally close to a target: an unvisited neighbour first (new information), then left, straight, right, back. Uploaded (60702 bytes), maps wiped.
- **2026-12-14: good.cpp = the user's pasted version ("// 2====" header: speed-run log off via `speedRun`, open-cell fixes, faster turns, line 100/115, sharp turn without reversing, REPLAY_PWM 175, double-RESET wipe; no LOGS_ON, no keep-measured-edges, no tie-break change).** Previous disk copy: scratchpad good_before_upload_paste4_20261214.cpp. Uploaded (56838 bytes), maps NOT wiped (no serial port opened).
- **2026-12-14: maps + event log + run/line records wiped on the robot (user request) by a double reset over COM7 (scratchpad dbl_reset.py: open, wait for 'Press RESET again', reopen). Robot is stopped; press RESET once for run 1.**
- **2026-12-14 20:48: robot maps backed up to logs/maps_20261214_204829.hex (4x4 path 5, 9x9 path 24, both proven, CRC OK; full 4 KB EEPROM in ..._full_eeprom.bin).** good.cpp has no maintenance mode, and avrdude EEPROM reads via the Mega bootloader are WRONG (page at A comes from 2A: only every other 8-byte block), so a dump-only sketch (scratchpad eedump/, own platformio.ini) was flashed, read over serial, then good.cpp re-uploaded. Each reset boots a speed run (runCount++, now 5); aborted by opening COM7 with DTR off and sending x.
- **L-corner fix (good.cpp line follower only, 2026-12-14, user: robot misses the sharp L):** run-1 log (EEPROM dump 204829): lost at the L (179 cm) with |error| < 2000 -> reverse recovery, then 5 more losses every ~12 cm (line found at the edge, full speed again). (1) side memory: |error| >= `LT_EDGE_MEM_ERR` 1500 or a side bar (>= 6 dark, |raw pos| >= `LT_BAR_POS` 700; `ltRawPos/ltDarkN` from ltReadLine) within `LT_EDGE_MEMORY_CM` 6 cm -> `ltRecover(...,recentEdge)` pivots toward it at once. (2) `curBase`: |error| >= 2000 or bar -> `LT_EDGE_PWM` 60 (down 6 / up 1 per loop), line start from ENTRY_PWM, after every recovery <= `LT_RESTART_PWM` 50. (3) reverse finds the line off centre -> centring pivot <= `LT_CENTRE_PIVOT_DEG` 45. Uploaded (57496 bytes), maps NOT wiped (autostart aborted with x, run count now 6).
- **2026-12-14: maps_20261214_204829.hex written back to the robot (user: newest), verified by read-back.** Robot had the same maps; only run count 6 -> 4 (+CRC) changed. Write method (good.cpp has no maintenance mode, bootloader EEPROM access broken): flash scratchpad eedump tool (D dump / W write 0..799), scratchpad ee_write.py, re-upload good, abort autostart with x (DTR off). Pre-write copy: logs/maps_robot_before_restore_20261214.hex. good.cpp (57496 bytes, L-corner fix) back on the robot; run count now 5.
- **Speed run +25 (good.cpp, 2026-12-14, user):** `SR_BOOST` 25, speed run only (`speedRun`): saved-path moves in `routeStep()` 175 -> 200, line base 100 -> 125 (max = curBase + 15 -> 140). Run 1, turns, corner slow-down 60, restart 50, recovery 40, entry 50 unchanged. Uploaded (57526 bytes). The port open right after the upload reset the robot within 3 s = DOUBLE RESET WIPE; maps restored from maps_20261214_204829.hex (eedump tool, verified), good re-uploaded. RULE: after an upload wait >= 3.6 s before opening COM7 (dtr=False does not always prevent the reset).
- **2026-12-14 21:01: maps_20261214_204829.hex written to the robot again (user), verified; robot had the same maps (only run count 5 -> 4 + CRC). Pre-write copy logs/maps_robot_before_restore_20261214_210127.hex. good.cpp (57526 bytes, L-corner fix + speed run +25) re-uploaded, 3.6 s wait, autostart aborted, no wipe.**
- **Line speed -10 (good.cpp, 2026-12-14, user):** `LT_BASE_SPEED` 100 -> 90, `LT_MAX_SPEED` 115 -> 105 (speed run with SR_BOOST 25: 115 / 130). Corner 60, restart 50, recovery 40 unchanged. Uploaded (57526 bytes). That upload WIPED the maps by itself (2nd reset from the upload, before the port was opened); restored from maps_20261214_204829.hex and re-uploaded with scratchpad restore_and_upload.sh (tool -> write maps -> upload good -> 3.6 s -> abort -> check route): MAPS OK.
- **2026-12-14: maps_20261214_204829.hex written again (user), restore_and_upload.sh: verify MATCH, robot had the same maps (2 bytes = run count + CRC), good re-uploaded, MAPS OK.**
- **Speed-run turns (good.cpp, 2026-12-14, user: pivot +25, shorter waits per turn, speed run only):** `rotateTo()` pivot 72 -> 97 (`SR_TURN_BOOST`), slow 45 part starts at max(25 deg, |rate| x `SR_TURN_LEAD_S` 0.12 s), settle 60 -> `SR_TURN_SETTLE_MS` 20; move end wait 100 -> `SR_MOVE_END_MS` 30; `pingQ()` = single ping in the speed run (move-end front, routeStep L/R/front, measureLateral) else pingMedian; centre before a turn only if |along| > `SR_ALONG_FIX_CM` 2. fixLateral / fixHeading kept. Uploaded (57788 bytes); 1st upload wiped the maps (reset when avrdude closes the port after the sketch armed the flag), 2nd try MAPS OK (maps_20261214_204829 restored).
- **2026-12-14: maps_20261214_204829.hex written again (user), MATCH (2 bytes = run count + CRC), good (57788 bytes) re-uploaded, MAPS OK on the 1st try.**
- **Speed-run L pivot +25 (good.cpp, 2026-12-14, user: the sharp-turn pivot is too slow):** `ltRecover()` sharp pivot at `LT_SEARCH_SPEED` + `SR_SHARP_BOOST` 25 = 65 in the speed run until any sensor sees the line, then 40 to centre (run 1: 40 throughout). Corner slow-down 60, restart 50, reverse 40 unchanged. Built, not uploaded.
- **Speed-run 9x9 start delay (good.cpp, 2026-12-14, user):** speed run only: no `haltMotors()` at the board detection; `enterB()` starts at the line speed ((lineL+lineR)/2) and eases to ENTRY_PWM by LINE_DECEL_PWM 3 per loop (`entryPwm`) while watching the marker; stop on the marker waits 30 ms (120); stationary `bStartWalls()` skipped when both walls were confirmed while driving (wallStart >= 0). startByWalls fallback unchanged. Run 1 unchanged. Uploaded (58050 bytes, with the speed-run L pivot 65) + maps_20261214_204829 written; 1st try wiped by the upload, 2nd try MAPS OK.
- **Arc turns (good.cpp, speed run only, 2026-12-14, user chose true arc R 12.5, wheel track 18 cm):** `routeStep()`: a straight ending in a cell where the saved path turns 90 deg (not the goal) runs `moveForward(n,..,flyEnd=true)`: target - `ARC_R_CM` 12.5, decel floor `ARC_PWM` 90, front-wall stop/remaining shifted by 12.5, no halt / no end ping (`flyOk`, moved counted with +3 cm). Then `arcTurn(d2)`: gyro angle steered to s/R, s = right-wheel cm + sg*9*angle(rad) (left encoder dead), feed-forward outer/inner = 90*(1 +/- 0.72), `ARC_KP` 3 PWM/deg, ends at 90 - |rate|*0.03 s; alongCm = sideways travel + start lateral offset; fail (2 s / 1.8x arc length / gyro) -> halt + rotateTo. Next move starts rolling (`startBase` = ARC_PWM, no fixHeading / fixLateral). Skipped (stop + normal centre + pivot) if the move faulted or |lateral| > `ARC_MAX_LAT_CM` 2.5. U-turns, 4x4 exit, 9x9 finish unchanged; run 1 unchanged. Uploaded (60248 bytes) + maps_20261214_204829 written (1st try wiped by the upload, 2nd MAPS OK). Untested on the robot.
- **Arc fix (2026-12-14, user: speed run moved ~10 cm and stopped):** corners one cell apart (4x4 path NENWN) gave a 0 cm straight between two arcs; `moveForward()` returned 0 (failed move) 8x -> "too many failed moves" after the first arc. Now flyEnd with encTarget in (-6, 1) cm = arrived: alongCm -= n*25, flyOk, return n -> next arc at once. Uploaded (60448 bytes) + maps_20261214_204829 written (1st try wiped by the upload, 2nd MAPS OK).
- **Arc tune 1 (2026-12-14, user: arcs work but sometimes hit a wall):** (1) feed-forward with `ARC_DEADBAND_PWM` 40: outer/inner = 40 + 50*(1 +/- 0.72) = 126/54 (was 155/25, inner stalled -> tight pivot at the arc start); (2) `ARC_MAX_LAT_CM` 2.5 -> 1.5; (3) arc follows arc: one L+R ping -> mvLat check, front ping: wall < 18.3+6 -> roll at ARC_PWM (heading hold) to front 18.3 (max f-18.3+1 cm / 0.5 s), front < 18.3-3 -> halt + pivot. Uploaded (61302 bytes) + maps_20261214_204829 written (1st try wiped by the upload, 2nd MAPS OK).
- **Arcs alternate with pivots (good.cpp, 2026-12-14, user idea):** `arcNext` (starts true): routeStep flies into an arc only if arcNext; after an arc arcNext=false (next corner = stop at the centre + pivot, which re-centres); every pivot turn in routeStep sets arcNext=true. Skipped arcs become the pivot. Uploaded (61326 bytes) + maps_20261214_204829 written (1st try wiped by the upload, 2nd MAPS OK).
- **2026-12-14 22:05: before the map write the robot held a WIPED B record + a partial (unproven) 4x4 from a new run 1 (3 cells) = the maps had been wiped (double reset) and the last run was an exploring run 1, not a speed run. Copy: logs/maps_robot_partial_run1_20261214_2205.hex. maps_20261214_204829 written, good (61326 bytes) re-uploaded, MAPS OK (2nd try).**
- **Speed-run stops (good.cpp, 2026-12-14, user: misses some stop points, make perfect stops):** speed run only: braking curve `SR_DECEL_PWM_PER_CM` 4 (run 1 5) = braking starts ~36 cm before at 200; move-end front reading back to `pingMedian` (was pingQ = 1 ping in the speed run; run 1 unchanged); `SR_ALONG_FIX_CM` 2 -> 1 (centre before every pivot, as run 1). Uploaded (61442 bytes) + maps_20261214_204829 written (1st try wiped by the upload, 2nd MAPS OK).
- **2026-12-15: good.cpp = the user's pasted version ("god mode 3" header; no arc turns, no SR_DECEL, SR_ALONG_FIX_CM 2, move-end single ping in the speed run). Uploaded (58050 bytes), then maps + event log + run/line records wiped by a double reset over COM7 (scratchpad dbl_reset.py, run with the PlatformIO python). Robot stopped; press RESET once for run 1.**
