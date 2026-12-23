# Architecture

All team code is under `QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

## The loop

`Robot.update()` runs these steps once per loop, in this order (`arch/UpdateOrderTest` checks it):

1. Read the clock once (`dt`).
2. Clear the bulk cache on both hubs.
3. Read hardware, gamepads, match clock, and tuning changes.
4. Log the inputs.
5. Localization: fuse odometry, camera, and range sensors into one pose.
6. Game model: phase, HIVE, FLOWERs, rule guards, health.
7. Intent: gamepad bindings in TeleOp, the task executor in AUTO.
8. Shot solve and fire gate.
9. Background worker requests.
10. Superstructure: goals, interlocks, clearance limits.
11. Mechanism controllers.
12. Drive (acceleration caps last).
13. Write outputs.
14. Log the outputs.
15. Publish telemetry and Driver Station text.
16. `Kinetic.loop` once.
17. Loop timer.

Read everything, then decide, then write. A decision acts in the same loop it was read.

## Data flow

```
hardware -> io/*Inputs -> localization, world, game -> shot, superstructure, drive -> io/*Outputs -> hardware
                |                                                                        |
                +------------------------------ input log -------------------------------+
```

`Robot` runs on any `Parts`: `HardwareParts` (the real robot), `SimParts` (desktop sim, test code), `ReplayParts`
(a logged match), or `FakeParts` (unit tests). Only the `io/` interfaces differ, so a logged match replays exactly.

## Packages

| Package | What it holds |
|---|---|
| (root) | `Robot`, `RobotState`, `RobotHooks`, `RobotFactory` |
| `config` | `QbTuning` (hand-tuned values), `Bindings` (controls), `generated/` (from `data/`, never edit) |
| `core` | Clock, loop guards, alerts, faults, health report, background worker |
| `math` | Angles, points, poses |
| `io` | Hardware interfaces; `io/hardware` uses the SDK, `io/replay` reads logs |
| `subsystems` | Mechanism controllers: turret, shooter, lift, indexer, intake, shovel, LEDs, sensors |
| `superstructure` | Priority table of requests, the mechanism state machines, interlocks |
| `shot` | Flight model, shot surfaces, moving-shot solver, fire gate |
| `localization` | Pose fusion, AprilTag geometry, wall ranging |
| `perception`, `world` | Camera ball tracking and the robot's belief about the field |
| `game` | Alliance, ball types, match clock, field points, rule guards |
| `drive`, `nav` | Pedro bridge, mecanum mixing, docking, path legs |
| `auto`, `autonomy` | AUTO routes and task planner; the AUTONOMOUS TeleOp mode |
| `teleop` | TeleOp program, driver intent, assists, forced park |
| `logging`, `telemetry` | WPILOG input log; Kinetic topics and Driver Station text |
| `kinetic` | The one place Kinetic is set up |
| `check` | Gate, turret, and shovel tuning programs |
| `opmodes` | Thin OpMode shells, including the tuning OpModes |

Most packages are plain Java: no FTC SDK, Android, or Pedro imports. `arch/ArchitectureTest` enforces this.

## Configuration

- `data/queen-bee.json` (from CAD), `data/carried.json`, `data/decisions.json`, `data/field.json`, and
  `data/measured.json` are the sources. `python tools/qbdata/emit.py` writes `config/generated/`,
  `docs/HARDWARE.md`, `docs/config-report.md`, and the robot configuration XML. A measured value wins over CAD.
- `config/QbTuning` holds the values tuned by hand. Never put a CAD number there.
- `com/kinetic` is a pinned copy of the Kinetic library. Never edit it. `tools/kinetic/pin.py --check` verifies it.

## Safety rules

- Nothing moves during INIT.
- Every phase of the loop is guarded. No exception leaves the loop.
- One thread touches hardware and Kinetic. Workers only compute.
- A missing or stale sensor makes the robot refuse the action, not guess. Every refusal is named and logged.
- Hard stops only: no limit switches. Soft limits and end caps keep mechanisms off the stops.
- `dt` is measured each loop and capped, so a long loop cannot make a controller jump.
- Match OpModes turn Kinetic competition mode on; nothing can be tuned live during a match.
- A button held when an OpMode starts does nothing until released.
- A follower never acts on a bad or zeroed odometry read.
