# Kinetic on Queen Bee

Pinned library: Kinetic 1.9.38 (`QueenBee/kinetic.pin`). The folder `com/kinetic` is a copy of the pinned commit: never
edit it. Kinetic is optional (no call can stop the loop), and competition mode publishes nothing (rule R704). The match
shells turn competition mode on first thing in INIT.

## Features used

| Feature | App page | Where |
|---|---|---|
| Tunables and the change listener | Tuning | `config/QbTuning`, `config/TuningShadow`, `kinetic/KineticSetup` |
| Mechanism controllers: turret, flywheel, lift, indexer, intake | Mechanisms | `KineticPort.mechanismControl`, called by each class in `subsystems/` |
| Hood and shovel servo mechanisms, side and top drawings | Mechanisms | `telemetry/Dashboard` |
| Drive output, commanded and measured chassis speed, odometry | Drive, Field | `telemetry/Dashboard` |
| Limelight and webcam (targets, tags, boxes, latency, tag pose) | Vision | `telemetry/Dashboard` |
| Four wall range sensors, with the reject reason | Field | `telemetry/Dashboard` |
| Pose estimator topics | Field, Vision | `KineticPort.estimator`, `localization/` |
| Balls, robots, and the shot line drawn on the field | Field | `telemetry/Dashboard` |
| Pedro adapter: pose, target, and path at 10 Hz | Field | `KineticPort.pedroAdapter` |
| Picked AUTO as a route, running task as command events | Autos, Field | `telemetry/AutoDisplay`, `opmodes/QbAuto` |
| Path finder, trajectory generator, collision check, keep-outs, project file | Autos | `nav/`, `assets/kinetic/kinetic.project.json` |
| Roles: held, launch, and score counts, game piece | Shot, Logs | `telemetry/Dashboard` |
| Shot solution and fire gate values | Shot | `telemetry/Publisher` |
| Log inputs, status, alerts, marks, battery, alliance | Logs, Overview | `telemetry/Publisher`, `telemetry/Dashboard` |
| Laptop gamepad (counts as connected, never in competition mode) | Driver Station | `io/hardware/SdkDev` |
| Button labels | Controllers | `KineticSetup.controls`, from `config/Bindings` |
| Test guard (arm, stop keys, stall, time limit) | Driver Station | `opmodes/tuning/` |
| Field frame, robot size, test power cap, command clock | all | `kinetic/KineticSetup` |

The tuning OpModes `QB Turret Tuning`, `QB Gate Tuning`, and `QB Shovel Tuning` run the robot's own controllers with the
robot on blocks. The Driver Station shows their keys.

## Features not used

| Feature | Why |
|---|---|
| Kinetic autos, named commands, auto chooser, drive mode | Pedro follows the paths, and the match pick stays on the Driver Station. |
| Kinetic's own mechanism test for the turret | It cannot run CR servos with a separate encoder; use `QB Turret Tuning`. |
| Kinetic's mechanism test and Device Tester on the `indexer` motor | They skip the indexer volt limits (10 V forward, 3 V reverse), and a stall can crack QB-IDX-03. Except in the stall test ([ROBOT-TESTS.md](ROBOT-TESTS.md) step 7a), stay at 0.7 or less forward and 0.2 or less in reverse (0.2 both ways before step 7), with power only, never velocity, on `indexer`, or use `QB Gate Tuning`. |
| `KineticRobot` points of interest and `robot3d.json` | Offsets come from the CAD config; a second copy could disagree. |
| `Kinetic.motor` | It adds hub reads; the mechanism topics already show the same data. |
| FTCLib, NextFTC, and Panels adapters | The robot does not use those libraries. |
| `KineticTestGuard` in FieldLab | FieldLab's guard also needs countdowns, place prompts, and a latched stop. |
| Kinetic replacements for the wheel speed filter, the tag statistical gate, and loop-boundary tunables | Kinetic 1.9.38 has none, so ours stay. |

## Re-pin to a newer release

1. Pick the release commit and read its change notes.
2. Export `robot/src/com/kinetic` from that commit with `git archive`. Delete the old `com/kinetic` folder, then copy the
   new one in. Never merge the two.
3. Set `commit`, `tree`, and the version in `QueenBee/kinetic.pin`.
4. Run `python tools/kinetic/pin.py --write`, then `--copy-fieldlab`, then `--check`.
5. Build and run every unit test in `QueenBee` and `FieldLab`. A changed golden replay means changed robot behavior: find
   the cause, and do not regenerate the file.
6. Commit only the re-pin: `TUNE: re-pin Kinetic library to <commit>`. To roll back, revert that commit.
7. Check that `git rev-parse HEAD:QueenBee/TeamCode/src/main/java/com/kinetic` prints the `tree` value.
