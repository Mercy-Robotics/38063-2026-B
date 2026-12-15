# Queen Bee robot code (FTC team 38063, BIOBUZZ 2026-27)

The Android project for Queen Bee: a standard FTC Robot Controller project on SDK 12.0 with Pedro Pathing and the pinned
Kinetic library copy. The design it follows is in [`../docs/design/`](../docs/design/) (start with `README.md` and
`ARCHITECTURE.md`); milestone notes are in `../docs/m<N>/`.

Status (M1, 2026-12): the IO seam and the four worlds are built. `Robot` runs the 17-step loop on any `Parts`:
`HardwareParts` (the real IOs), the desktop sim's `SimParts` (test code), `ReplayParts` (a logged match), and
`FakeParts` (unit tests). The input log writes WPILOG files that replay bit for bit. The match OpModes `QB TeleOp` and
`QB Auto` are still shells that only follow the match rules (Kinetic competition mode under `MatchLock`); they build
`Robot` in M2 and M5. No part of this code has run on a robot. Every value marked `VERIFY` or `TUNE` is a placeholder until it is measured or tuned on Queen Bee.

The application id is the standard Robot Controller id (`com.qualcomm.ftcrobotcontroller`). Queen Bee's app is never
installed on the team's StarterBot hub.

## Package tree

All team code is under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` (ARCHITECTURE.md 4). Unit tests mirror
the main packages under `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/`.

| Package | Mark | What is in it now (M5) |
|---|---|---|
| (root) | - | `Robot` (the 17-step loop, ARCHITECTURE.md 5.1), `RobotState`, `RobotHooks`, `RobotFactory` (the production TeleOp wiring, M5) |
| `config/` | pure | `QbTuning` (the one home for hand-tuned values, `@KineticTunable`), `TuningShadow` (logged tuning changes), `TunedAgainst` (geometry stamps), `MatchLock`, `Topics`, `Bindings` (the one controls table and gamepad reader, M5), `Button`, `RobotGeometry` (frame math over the config); `generated/` (the CAD-fed `QbConfig`, `Ports`, `ClearanceMap`, `FieldConfig`, written by `tools/qbdata/emit.py`; never edit by hand) |
| `core/` | pure | `Clock`, `MonotonicClock`, `LoopContext`, `DtGuard`, `LoopTimer`, `TxCounter`, `PhaseGuard`, `Alerts`, `Faults`, `HealthReport`, `KineticPort`, `PortedFrom` (provenance), `EdgeButton`, `SoftLimits`, `Mailbox` and `ComputeWorker` (the rebuild worker, M4) |
| `math/` | pure | `Angles`, `Point2`, `Pose2`, `Median`, `HysteresisEdge` |
| `io/` | pure | The 16 IO interfaces with their Inputs and Outputs, `Inputs`, `Outputs`, `Parts`, the shared policies `OutputCache`, `I2cSchedule`, `LinkWatch`, `SlowWriteQueue`, `TagObservation`; `io/hardware/` (SDK): `HardwareParts`, `HubIOHardware` (bulk reads, EH link watch), `CachedMotor`, `CachedServo`, `CachedCrServo`, the 16 `XxxIOHardware`, the Pedro shims; `io/replay/` (pure): `ReplayParts`, `ReplayLog`, the 16 `XxxIOReplay` |
| `subsystems/` | pure* | The mechanism controllers (M5): `Turret`, `Shooter`, `Lift`, `Indexer`, `Intake`, `Shovel` (the only shovel writer), `Leds`; `TurretWrap`, `FlywheelSpeed`, `ColorClassifier`, `VisorHeight`, `LedPattern`, `Vision`, `WallSensors` |
| `localization/` | pure | `OdometryOnlyPose` (M1 pose, replaced by fusion in M3), Limelight geometry and tracker, pose history, tag bearing fix, wall ranging, contact anchors, odometry correction, pose drift |
| `shot/` | pure | The physics shot (M4): `ShotStep` (loop step 8), `FlightModel`, `LaunchModel`, the shot surfaces (`ShotSurface`, `ShotSurfaceBuilder`, `ShotSurfaceLoader`, `ShotSurfaceRebuild`), `MovingShotSolver`, `ShotUncertainty`, `FireGate` (adapts the skeleton's `FireControl`), `ShotRules`, `ShotTrim`, `CameraRelativeAim`, `FlowerTarget` |
| `game/` | pure | `Alliance`, `BallType`, `MatchClock`, `FieldPoints`, `TagMap`, `FieldFrames` (field frame conversions), `HiveModel`, `BallQueue`, `RuleGuards` (G402 to G418), `ParkSpots` |
| `superstructure/` | pure | The M5 superstructure: `Requests` (the priority table), `RequestSource`, `SuperStep`, `Superstructure`, `SuperState`, `Goal`, `Refusal`, the machines (`IndexMachine`, `GateCrank`, `FireMachine`, `AimMachine`, `LiftMachine`, `ShovelMachine`, `TurretZero`, `TurretRehome`), `Interlocks`, `ClearanceClamp`, `JamWatch`, `RangeLatch`, `EhLossGuard`, `S2Health`, `DegradedModes`, `Mechanisms` (step 11) |
| `drive/` | pure* | `DriveStep`, `SticksDrive`, `PedroBridge` (the one Pedro follower owner), `LegEnd`, `GoToPose`, `MecanumMath`; M5: `TeleOpDriveMixer`, `SpeedBudget`, `AccelCaps`, `DriveToPose`, `DockController` |
| `logging/` | pure | `InputLog`, `LogRecord`, `LogSchema`, `LogMetadata`, `WpilogWriter`, `WpilogReader`, `ByteRing`, `LogWriterThread` (the only file I/O) |
| `auto/routes/`, `auto/exec/` | pure, - | The skeleton's route data, catalog, picker, and runner (rebuilt in M6) |
| `teleop/` | pure | M5: `TeleOpProgram` (what the shells run), `DriverIntent` (the request source), `TeleOpDrive`, `ModePicker`, `TeleOpMode`, `StartChoice`, `TargetPicker`, `ShotSpots`, `Assists`, `ForcedPark`, `ParkTimer`, `ParkSpotChooser`, `Feedback` |
| `telemetry/` | - | `Publisher` (one Inputs group per loop to Kinetic), `LoopStats`, `DsScreen` (the Driver Station text, M5) |
| `kinetic/` | - | `KineticSetup`: once per app process, registers `QbTuning` (and the tuning listener) with Kinetic and sets the Pedro field frame and the robot extents from `QbConfig`; `KineticPortLive` (the real `KineticPort`) |
| `check/` | pure | The tuning programs behind the pit shells (M5): `GateTuningProgram`, `TurretTuningProgram`, `ShovelTuningProgram` |
| `opmodes/` | SDK | `QbTeleOp` and `QbManualTeleOp` (M5 shells over `TeleOpRunner`), `QbAuto` (M0 shell) |

`pure` = no FTC SDK, Android, or Pedro import; `pure*` = pure except one named seam. `arch/ArchitectureTest` checks
the rules. Every class moved from the skeleton carries `@PortedFrom("skeleton:<old path>")`, and `arch/PortMapTest`
keeps those in step with `docs/design/PORT-MAP.md` section 4. A class whose fate is REPLACE but that a kept class or test
still uses names the milestone that removes it (`retireIn`). The skeleton's deleted classes stay readable at commit
`dbced1d`.

Two plain-Java folders outside `QueenBee/` are compiled in through `TeamCode/build.gradle`'s `srcDirs` (M2), and their
tests run with `testDebugUnitTest`:

| Folder | Package | What is in it |
|---|---|---|
| `../shared/fieldmath/` | `org.firstinspires.ftc.shared.fieldmath` | The `data/fieldlab.json` model (`FieldLabKeys`, `FieldLabJson`, `FieldLabData`, `FieldLabWriter`), `Stats`, `Distribution`, the card file format (`CsvTable`, `CardFormat`); `analyze/` is the laptop analyzer `FieldLabAnalyze` (run by `tools/fieldlab/analyze.py`) |
| `../shared/bench/` | `org.firstinspires.ftc.shared.bench` | The CPU kernels K1 to K7 (`Kernels`, `BenchRunner`) and the FL-02 transaction mixes (`TxMix`, `MixOp`); team main code never imports it (`ArchitectureTest`) |

`arch/SharedPurityTest` keeps both pure (`java.*` only, plus `com.kinetic.auto` in `PathfinderKernel`). The same
folders build into `../FieldLab/`, the separate StarterBot measurement app (`FieldLab/README.md`,
`docs/m2/FIELDLAB-RUNBOOK.md`), whose results land in `data/fieldlab.json` and feed the sim's cost table
(`sim/IoCostTable`), the CPU budget (`budget/CpuBudgetTest`), and the loop-period checks.

`TeamCode/src/main/java/com/kinetic/` is the pinned Kinetic copy (`kinetic.pin`). Never edit it, and never use the
Kinetic app's Install/Update Kinetic on this project; `arch/KineticManifestTest` and `tools/kinetic/pin.py --check`
guard it.

## Build and test

Use JDK 17. From this folder, in PowerShell:

```powershell
$env:JAVA_HOME = "<path of your JDK 17>"
.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.arch.*"
```

In Git Bash: `./gradlew --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest`. Drop `--offline` if Gradle
reports a missing artifact. `local.properties` (not committed) points Gradle at your Android SDK. The APK is
`TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`; test results are in `TeamCode/build/test-results/`.

Test options: `-Pqb.timing=strict|ci|report` sets the timing budgets (TEST-PLAN.md 2.3), `-Pqb.bench=full` runs 20
kernel runs in `BenchKernelsTest` (3 by default), and `-PupdateGolden=<name>` rewrites one golden file (TEST-PLAN.md
4.22; `full-fixture` and `fieldlab` rewrite the M2 FieldLab fixtures).

## Tuning

Hand-tuned values live only in `config/QbTuning`, one nested class per subsystem. Tune them live in Kinetic, then use
Write to code. Each field has a `@KineticTunable` range that the robot enforces and a mark at the end of its line:
`TUNE`, `VERIFY`, `MEASURE`, or `FINAL` (a `static final` that never changes at run time). CAD values come from the
generated `config/generated/QbConfig`; never put a CAD number in `QbTuning`. The few CAD finals the skeleton classes still
read in mm or deg are aliases (`static final` expressions over `QbConfig`), so the CAD stays the one home. A tunable
that is only right for one CAD geometry carries `@TunedAgainst`; `config/TunedAgainstTest` fails when that geometry
changes, and `config/TuningCeilingsTest` keeps every range inside the config's limits and the user's ceilings.
