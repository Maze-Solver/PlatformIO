# 4×4 Maze Explorer

This PlatformIO firmware targets the Arduino Mega 2560. It explores a fixed
4×4 grid using three HC-SR04 ultrasonic sensors, wheel encoders, an MPU6050
gyro, eight analog IR sensors, and two BTS7960 motor drivers.

## What it does

- Scans the front and sides of each cell and records confirmed walls and open
  passages.
- Uses breadth-first search to travel through known-open passages to an
  unvisited cell, then rescans cells with unknown edges when possible.
- Tracks unique cells in a relative map and reports success only after all 16
  cells have been visited.
- Stops after exploring all reachable cells, on a detected floor-marker
  candidate, or when a sensor, gyro, or movement fault occurs.
- Prints cell progress and the map at completion or when no safe confirmed
  route remains.

This is a fixed-grid explorer, not a general maze mapper. The start location,
heading, cell dimensions, sensor offsets, and encoder calibration are
configured near the top of `src/main.cpp`.
The 4×4 completion count means all 16 cells were physically visited; it does
not mean every wall edge was measured if a sensor reading remained unknown.

## Start and controls

After power-up, setup calibrates the MPU6050, waits three seconds, then starts
exploring automatically. Place the robot at a cell centre, parallel to the
maze walls, and keep it still during gyro calibration. A power cycle starts a
new run and clears the previous map; do not reset after a fault until the
robot has been repositioned safely.

There are no diagnostic or manual motor-test commands. Send `x` over Serial
to stop and latch a fault; a board reset is required to start again. At a
dead end with a mapped-open return passage, the robot automatically requests
a 180-degree U-turn and proceeds back through that passage if the fixed
swept-footprint check passes. If the rear passage is unknown or the check
cannot establish clearance, it stops and waits for repositioning; there is no
`t` override. Serial is optional for normal automatic operation, but is needed
for the emergency stop command.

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

## Physical safety and calibration

The firmware uses gyro feedback for heading and turns, while encoder counts
estimate translation. The general planner checks sampled poses along a
candidate path against maze walls. A configured 90-degree corner routine can
also use reverse/rotate/forward compensation when the rear passage is mapped
open; that routine is not a complete swept-footprint guarantee, so supervise
its first tests in a clear area. The footprint model must include every
protrusion, and configured measurements must match the physical robot.

The planner treats unknown maze edges as walls. Its result is only as reliable
as the entered geometry, wall map, gyro/encoder calibration, and motion
tracking; it is not a physical guarantee. Since the robot has struck a wall,
first test turns in a clear, supervised area and keep a physical motor-power
disconnect available. Confirm the start cell/heading, cell size, sensor
offsets, encoder counts per centimetre, and IR threshold before running.

Build and upload using PlatformIO:

```powershell
pio run
pio run --target upload
```
