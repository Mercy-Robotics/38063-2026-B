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

| Package | Mark | What is in it now (M1) |
|---|---|---|
| (root) | - | `Robot` (the 17-step loop, ARCHITECTURE.md 5.1), `RobotState`, `RobotHooks` |
| `config/` | pure | `QbTuning` (the one home for hand-tuned values, `@KineticTunable`), `TuningShadow` (logged tuning changes), `TunedAgainst` (geometry stamps), `MatchLock`, `Topics`, `Controls`, `ControlSheet`, `Button`, `RobotGeometry` (frame math over the config); `generated/` (the CAD-fed `QbConfig`, `Ports`, `ClearanceMap`, `FieldConfig`, written by `tools/qbdata/emit.py`; never edit by hand) |
| `core/` | pure | `Clock`, `MonotonicClock`, `LoopContext`, `DtGuard`, `LoopTimer`, `TxCounter`, `PhaseGuard`, `Alerts`, `Faults`, `HealthReport`, `KineticPort`, `IntentSource`, `PortedFrom` (provenance), `EdgeButton`, `SoftLimits` |
| `math/` | pure | `Angles`, `Point2`, `Pose2`, `Median`, `HysteresisEdge` |
| `io/` | pure | The 16 IO interfaces with their Inputs and Outputs, `Inputs`, `Outputs`, `Parts`, the shared policies `OutputCache`, `I2cSchedule`, `LinkWatch`, `SlowWriteQueue`, `TagObservation`; `io/hardware/` (SDK): `HardwareParts`, `HubIOHardware` (bulk reads, EH link watch), `CachedMotor`, `CachedServo`, `CachedCrServo`, the 16 `XxxIOHardware`, the Pedro shims; `io/replay/` (pure): `ReplayParts`, `ReplayLog`, the 16 `XxxIOReplay` |
| `subsystems/` | pure* | `TurretWrap`, `TurretController`, `FlywheelSpeed`, `ColorClassifier`, `VisorHeight`, `LedPattern` |
| `localization/` | pure | `OdometryOnlyPose` (M1 pose, replaced by fusion in M3), Limelight geometry and tracker, pose history, tag bearing fix, wall ranging, contact anchors, odometry correction, pose drift |
| `shot/` | pure | `FireControl`, and the skeleton's `AimSolver`, `ShotSelector`, `ShotTable` (replaced by the physics solver in M4) |
| `game/` | pure | `Alliance`, `BallType`, `MatchClock`, `FieldPoints`, `TagMap`, `FieldFrames` (field frame conversions) |
| `superstructure/` | pure | Ball counter, indexer, intake, lift, dip detector, turret homing, stall watch, and zero logic |
| `drive/` | pure* | `DriveStep`, `SticksDrive`, `PedroBridge` (the one Pedro follower owner), `LegEnd`, `AccelLimiter`, `GoToPose`, `MecanumMath` |
| `logging/` | pure | `InputLog`, `LogRecord`, `LogSchema`, `LogMetadata`, `WpilogWriter`, `WpilogReader`, `ByteRing`, `LogWriterThread` (the only file I/O) |
| `auto/routes/`, `auto/exec/` | pure, - | The skeleton's route data, catalog, picker, and runner (rebuilt in M6) |
| `teleop/` | pure | The skeleton's `Mode` and `ModeSelector` (replaced in M5) |
| `telemetry/` | - | `Publisher` (one Inputs group per loop to Kinetic), `LoopStats` |
| `kinetic/` | - | `KineticSetup`: once per app process, registers `QbTuning` (and the tuning listener) with Kinetic and sets the Pedro field frame and the robot extents from `QbConfig`; `KineticPortLive` (the real `KineticPort`) |
| `opmodes/` | SDK | `QbTeleOp`, `QbAuto` (M0 shells) |

`pure` = no FTC SDK, Android, or Pedro import; `pure*` = pure except one named seam. `arch/ArchitectureTest` checks
the rules. Every class moved from the skeleton carries `@PortedFrom("skeleton:<old path>")`, and `arch/PortMapTest`
keeps those in step with `docs/design/PORT-MAP.md` section 4. A class whose fate is REPLACE but that a kept class or test
still uses names the milestone that removes it (`retireIn`). The skeleton's deleted classes stay readable at commit
`dbced1d`.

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

Test options: `-Pqb.timing=strict|ci|report` sets the timing budgets (TEST-PLAN.md 2.3), and `-PupdateGolden=<name>`
rewrites one golden file (TEST-PLAN.md 4.22).

## Tuning

Hand-tuned values live only in `config/QbTuning`, one nested class per subsystem. Tune them live in Kinetic, then use
Write to code. Each field has a `@KineticTunable` range that the robot enforces and a mark at the end of its line:
`TUNE`, `VERIFY`, `MEASURE`, or `FINAL` (a `static final` that never changes at run time). CAD values come from the
generated `config/generated/QbConfig`; never put a CAD number in `QbTuning`. The few CAD finals the skeleton classes still
read in mm or deg are aliases (`static final` expressions over `QbConfig`), so the CAD stays the one home. A tunable
that is only right for one CAD geometry carries `@TunedAgainst`; `config/TunedAgainstTest` fails when that geometry
changes, and `config/TuningCeilingsTest` keeps every range inside the config's limits and the user's ceilings.
