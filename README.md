# Maze Robot Ultrasonic Test

This PlatformIO project targets the Arduino Mega 2560 and is an integration
step for the maze robot. The firmware uses three HC-SR04 ultrasonic sensors,
two BTS7960 motor drivers, and two DC motors mounted on opposite sides.

## Current behavior

The firmware in `src/main.cpp`:

- reads the front, left, and right distances;
- moves forward when the front path is clear and slows down as an obstacle
  approaches;
- stops before choosing a turn and turns toward the more open side; and
- stops when the front reading is invalid or all paths are blocked.

This is reactive obstacle avoidance. It does not yet implement Flood Fill,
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

The right motor is mounted in the opposite direction, so `RIGHT_REVERSED` is
set to `true` in the firmware.

## Build and upload

Install PlatformIO Core or the PlatformIO IDE extension, connect an Arduino
Mega 2560, then build the main firmware:

```powershell
pio run -e megaatmega2560
```

Keep the wheels off the ground for the first motor test. Upload the firmware
with:

```powershell
pio run -e megaatmega2560 --target upload
```

Open the serial monitor at 115200 baud:

```powershell
pio device monitor -b 115200
```

The output includes the sensor readings and current action, for example:

```text
Front: 25.4 | Left: 14.1 | Right: 30.7
FORWARD
```

Tune `FRONT_LIMIT`, `SIDE_OPEN`, `SLOW_LIMIT`, the motor speeds, and
`TURN_90_MS` on the real robot.

## Git workflow

Fetch remote updates without changing the working tree:

```powershell
git fetch origin
```

To create a branch from the latest remote `main` without switching to it:

```powershell
git branch <branch-name> origin/main
```

For example:

```powershell
git branch feature/maze-navigation origin/main
```

If you specifically want to branch from the local `main` pointer instead, use
`git branch <branch-name> main`. Check that local `main` is up to date first;
it may not match `origin/main`.

To push a branch intentionally, switch to it and push it explicitly:

```powershell
git switch <branch-name>
git push -u origin <branch-name>
```

Fetching does not push or change the remote. A local commit also remains local
until you explicitly push.

## Merge-conflict and local-branch recovery

If a pull starts a merge and reports a conflict, edit the conflicted files,
remove the conflict markers, then stage and commit the resolution:

```powershell
git add <resolved-file>
git commit
```

If you decide to abandon an unfinished merge instead, use
`git merge --abort` before creating a merge commit.

In the Git recovery for this project, `origin/main` was fetched, the pending
merge was completed locally, and then local `main` was reset to the fetched
`origin/main` at the user's request. This discarded the local commits from
`main`; nothing was pushed, so the remote was not changed.

**Warning:** `git reset --hard origin/main` discards local commits from the
current branch and any uncommitted tracked-file changes. Use it only when you
intend to make the current branch match `origin/main` and have preserved
anything you need.
