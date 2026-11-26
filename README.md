# Maze Robot Wall Follower

This PlatformIO project targets the Arduino Mega 2560 and is the current
wall-following firmware. It uses three HC-SR04 ultrasonic sensors, an MPU6050,
wheel encoders, two BTS7960 motor drivers, and two DC motors mounted on opposite
sides.

## Current behavior

The firmware in `src/main.cpp`:

- reads the front, left, and right distances in sequence, with 30 ms gaps;
- stops and retries once if the front sensor reading is invalid;
- wall-centers at about 6.75 cm, using proportional correction (`KP = 5`) capped
  at 12 PWM, with a 0.1 cm deadband and the configured motor trims;
- uses MPU6050 heading hold when neither side wall is visible;
- slows when the front distance is 18 cm or less and ramps motor speed changes;
- stops at 3.5 cm or less, then confirms side openings (at least 12 cm) with two
  readings 60 ms apart;
- turns toward the only open side, or toward the side with more space if both
  are open; and
- stops at a dead end when neither side is open.

At a confirmed front-blocked corner, the robot pivots 90 degrees toward an open
side using encoder feedback. At a confirmed dead end, it reverses along the
measured approach distance and performs an encoder-controlled 180-degree
U-turn. The U-turn synchronizes wheel progress and stops on a stall, excessive
wheel imbalance, timeout, or coast overshoot. Calibrate encoder targets on the
floor; without rear obstacle sensing, reverse and U-turn clearance cannot be
guaranteed. This is a wall follower, not a Flood Fill maze mapper.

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
