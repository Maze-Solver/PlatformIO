# Maze Robot Ultrasonic Test

This PlatformIO project targets the Arduino Mega 2560 and is the current
integration step for the maze robot. It uses three HC-SR04 ultrasonic sensors,
two BTS7960 motor drivers, and two DC motors mounted on opposite sides.

## Current behavior

The firmware in `src/main.cpp`:

- reads the front, left, and right distances;
- moves forward when the front path is clear;
- slows down as a front obstacle gets closer;
- stops before choosing a turn;
- turns toward the more open left or right path; and
- stops when sensor data is invalid or all paths are blocked.

This is a reactive obstacle-avoidance test. It is not yet Flood Fill,
shortest-path navigation, bridge line following, or finish detection.

## Pin configuration

### Ultrasonic sensors

| Sensor | Trigger | Echo |
| --- | ---: | ---: |
| Front | 30 | 31 |
| Left | 32 | 33 |
| Right | 34 | 35 |

### Motor drivers

| Motor | RPWM | LPWM | REN | LEN |
| --- | ---: | ---: | ---: | ---: |
| Left | 2 | 3 | 22 | 23 |
| Right | 4 | 5 | 24 | 25 |

The right motor is physically mounted in the opposite direction, so
`RIGHT_REVERSED` is set to `true` in the code.

## Testing

Keep the wheels off the ground for the first motor test. Upload with:

```powershell
pio run --target upload
```

Open the Serial Monitor at `115200` baud. The output contains the three sensor
readings and the current action, for example:

```text
Front: 25.4 | Left: 14.1 | Right: 30.7
FORWARD
```

The main values to tune on the real robot are `FRONT_LIMIT`, `SIDE_OPEN`,
`SLOW_LIMIT`, motor speeds, and `TURN_90_MS`.
