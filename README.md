# 4×4 Maze Explorer

This PlatformIO firmware targets the Arduino Mega 2560. It explores a fixed
4×4 grid using three HC-SR04 ultrasonic sensors, wheel encoders, an MPU6050
gyro, eight analog IR sensors, and two BTS7960 motor drivers.

## What it does

- Scans the front and sides of each cell and records confirmed walls and open
  passages. Missing or conflicting ultrasonic readings are treated as unknown,
  not as open passages.
- Uses breadth-first search to travel through known-open passages to an
  unvisited cell, then rescans cells with unknown edges when possible.
- Tracks unique cells in a relative map and reports success only after all 16
  cells have been visited.
- Detects a floor-marker candidate with the IR array. With the default
  `EXPLORE_ALL_CELLS = true`, it records the candidate and continues exploring;
  it does not stop at the marker.
- Prints cell progress and the map at completion or when no safe confirmed
  route remains.

This is a fixed-grid explorer, not a general maze mapper. The start location,
heading, cell dimensions, sensor offsets, and encoder calibration are
configured near the top of [`src/main.cpp`](src/main.cpp).
The 4×4 completion count means all 16 cells were physically visited; it does
not mean every wall edge was measured if a sensor reading remained unknown.

## Main program flow

On startup, the firmware initializes the motor drivers, encoders, ultrasonic
sensors, IR array, and relative maze map. It calibrates the MPU6050 gyro while
the robot is still, waits three seconds, checks the surrounding walls, then
starts automatically. During exploration it scans the current cell, chooses a
reachable unvisited cell using breadth-first search, turns toward a
live-confirmed passage, and drives one cell using encoder and gyro feedback.
Side-wall centring and front-distance checks run during travel.

When all 16 cells have been visited, the firmware prints the map. If it
detected a marker candidate, it also prints a shortest route through the
confirmed map to that cell; it does not drive that route automatically.

## Start and controls

After power-up, setup calibrates the MPU6050, waits three seconds, then starts
exploring automatically. Place the robot at a cell centre, parallel to the
maze walls, and keep it still during gyro calibration. A power cycle starts a
new run and clears the previous map; do not reset after a fault until the
robot has been repositioned safely.

There are no diagnostic or manual motor-test commands. Send `x` over Serial
to abort motion and latch a fault; a board reset is required to start again.
While moving, `d` toggles diagnostic trace output; other serial input is not a
movement command. At a dead end, a 180-degree U-turn requires a
live-confirmed rear passage. At the initial cell, the rear passage may be
inferred from the connected-maze setting after repeated scans, but is checked
again after the robot turns to face it. Serial is optional for automatic
operation, but is needed for the emergency stop command.

## Hardware pins

| Device | Mega pins |
| --- | --- |
| Front ultrasonic trigger/echo | 30 / 31 |
| Left ultrasonic trigger/echo | 32 / 33 |
| Right ultrasonic trigger/echo | 34 / 35 |
| Left motor RPWM/LPWM/REN/LEN | 2 / 3 / 22 / 23 |
| Right motor RPWM/LPWM/REN/LEN | 4 / 5 / 24 / 25 |
| Left encoder A/B | 18 / 10 |
| Right encoder A/B | 19 / 11 |
| IR sensors | A0–A7 |
| MPU6050 I²C | Mega SDA/SCL |

## Safety checks and calibration

The firmware uses gyro feedback for heading and turns, while encoder counts
estimate translation. During movement it stops or rejects motion when, for
example:

- The front sensor reaches the configured 4 cm safe gap before a valid cell
  arrival can be confirmed.
- A side reading is below the 4.5 cm hard gap. The robot pauses and rechecks;
  persistent unsafe readings stop the move. Missing readings during recovery
  also prevent the firmware from declaring the gap safe.
- An encoder stops changing for too long, the wheels disagree by more than
  3 cm, or a movement/turn exceeds its timeout.
- The gyro fails, a turn does not reach its target angle, or a turn-time
  front/side check confirms a close obstacle.
- A selected passage is not both mapped open and confirmed open by the
  current scan.

The local turn planner models the robot footprint and samples the swept path
against known walls; unknown edges are treated as obstacles. **This is not a
physical clearance guarantee.** In the current configuration,
`USE_TESTED_TURN_FALLBACK = true` allows the 90-degree corner routine and
180-degree U-turn routine to continue with a warning even when the modeled
sweep does not fit. `START_CORNER_REVERSE_CLEAR = true` also allows an
assumption of reverse clearance for a first-cell corner turn. These settings
require supervised testing and verified physical clearance; disable the
fallback for strict modeled-clearance behavior.

The close-wall forward recovery is currently disabled:
`CLOSE_RECOVERY_GEOMETRY_VERIFIED = false`. It must not be enabled until the
sensor offsets, robot footprint, minimum motor PWM, and pulse/coasting
overshoot have been measured and validated.

The firmware cannot compensate for incorrect geometry, sensor readings,
encoder/gyro calibration, or unexpected physical obstacles. Verify the start
cell and heading, cell size, sensor offsets, encoder counts per centimetre,
wall clearances, and IR threshold. Test with supervision in a clear area and
keep a physical motor-power disconnect available.

Build and upload using PlatformIO:

```powershell
pio run
pio run --target upload
```
