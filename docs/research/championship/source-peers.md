# Source deep-dive: championship peers (6328, 971, 3476, 4481, 1114, FTC 8393, FTC 16379)

Research for Queen Bee (FTC 2026-27, BIOBUZZ) and Kinetic. Read on 2026-12-11 straight from each team's public
GitHub code (files read through the GitHub API and raw file URLs; nothing cloned, built, or run).

This file adds to, and does not repeat, these Queen Bee notes:

- `docs/design/notes-practice-shooting.md` (5987, 5962, 1757, 3061, 254 2022, FTC DECODE baseline)
- `docs/design/notes-practice-autos.md` (6328 2024 autos, AdvantageKit IO layers, 11138 Penumbra gates)
- `docs/design/LOCALIZATION.md` (Queen Bee's offset filter, gates, wall sensors, turret camera chain)
- `docs/research/simulators/topic-vision-odom.md` (already covers 6328's 2025 `RobotState`, its single-tag "tx/ty"
  fix, and the close-range blend; this file only adds what changed in 2026)

Sibling files in this folder cover 254, 2910, and 4414. This file covers "everyone else at the top."

**Marks.** [UNVERIFIED] = not confirmed in a primary source. [VERIFY] = an FTC-side fact to check on the robot or in
the SDK Javadoc before relying on it. [calc] = my arithmetic from the source's constants. Quotes from any source are
under 15 words; everything else is my own description.

---

## 0. The short version

[ANALYSIS] The best public FRC code of 2026 read here does not use fancier filters. What it has in common (from the
code alone; no match data shows that these features are why the teams did well, see the results table in
`README.md`) is (1) a small, honest pose estimator that knows the age of every measurement, (2) a hard list of reasons to refuse a camera frame, logged by number,
(3) a shot solver that uses the **commanded** velocity and a short latency push-ahead, (4) a driver speed cap derived
from geometry, and (5) tools that tune and check the robot for you (auto-tuners, battery models, drift meters).

Ten things worth taking, most valuable first:

1. **971's turret velocity feedforward and anti-wrap rule** (section 3.2b): a two-line formula for how fast the turret
   must turn to stay on target, plus "pick the goal nearest the last goal; if that is near a stop, go the long way."
   Queen Bee's turret is two continuous servos on a Through Bore with stops at +/-200 deg; this is exactly its problem.
2. **4481's analytic turret rate with lead** (3.2c): the same idea, but for the lead-corrected aim point, derived in
   closed form. Use it as the turret servo feedforward.
3. **8393's "aim from the flywheel you have, not the one you asked for"** (3.2e): an FTC turret shooter that solves
   the hood angle from the *measured* (filtered) wheel speed every loop, so a ball-load speed dip changes the hood, not
   the miss distance.
4. **6328's geometry speed cap while shooting** (3.2a): limit drive speed so the bearing to the goal turns no faster
   than about 0.4 rad/s over one flight time, computed with the law of sines. A clean, tunable rule for "how fast may
   the driver go while auto-shooting."
5. **6328's tilt-aware odometry** (3.1a): when pitch or roll grows, 6328 trusts its swerve wheels' translation less,
   down to zero at 25 deg. For Pinpoint, take the trigger, not the step scaling: raise the filter's process noise
   while tilted (Pinpoint's unpowered pods under-count when lifted, so scaling the step down makes that worse).
6. **Numbered rejection reasons for every camera frame** (971, 1114; 3.1c, 3.1f): makes "why didn't vision correct?"
   answerable from a log. Queen Bee already has gates; this adds the counters and a Kinetic panel.
7. **3476's drift-rate meter and skid detector** (3.1g): fit the chassis motion to the wheels, drop the worst wheel,
   compare with the gyro; separately, track the slope of (fused pose minus raw odometry). Queen Bee's drive encoders are
   not wired, so take the drift-rate meter now and do slip checks from Pinpoint against the drive command (3.1g).
8. **3476's flywheel auto-tuner with a statistical "has it settled?" test** (3.4a): a Welch t-test replaces fixed
   wait timers. Worth copying as a Queen Bee tuning OpMode for the flywheel and turret.
9. **6328's battery state estimator** (3.4b): a one-state Kalman filter on battery "polarization voltage" that predicts
   how much current the robot can pull before browning out. On FTC this becomes a better `LOW_BATTERY` rule and a
   flywheel ceiling that knows the battery is tired, not just low.
10. **6328's intake-path optimizer and 8393's FTC version** (3.3c, 3.3d): pick a short curved path that sweeps the most
    loose balls. 6328 runs a nonlinear solver on a Mac mini; 8393 brute-forces orderings on the Control Hub. The 8393
    approach is the one that fits FTC.

What did **not** pan out: 971, the team most famous for full state-space estimation, moved its 2025 swerve robot from
a 12-state EKF toward a much simpler Kalman filter and kept a plain weighted-average localizer as a second option
(3.1c). The lesson for Queen Bee: keep the offset filter in `LOCALIZATION.md` simple; spend effort on gates and timing.

---

## 1. Licenses and what may be reused

| Repo | Team, year | License | Reuse rule for Queen Bee |
|---|---|---|---|
| [Mechanical-Advantage/RobotCode2026Public](https://github.com/Mechanical-Advantage/RobotCode2026Public) | 6328, 2026 "Darwin" | MIT | Ideas and code may be reused with the MIT notice kept |
| [Mechanical-Advantage/RobotCode2025Public](https://github.com/Mechanical-Advantage/RobotCode2025Public) | 6328, 2025 "Manta" | MIT | Same |
| [frc971/971-Robot-Code](https://github.com/frc971/971-Robot-Code) | 971, 2022 to 2025 | Apache-2.0 | Reuse allowed with notice; it is C++ on a custom framework, so port ideas, not files |
| [FRC3476/FRC-2026-Public](https://github.com/FRC3476/FRC-2026-Public) | 3476, 2026 | BSD-3-Clause | Reuse allowed with notice |
| [FRC-4481-Team-Rembrandts/2026-robot-public](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public) | 4481, 2026 | Mixed: `robot/` file headers cite the WPILib BSD license; `lib/` file headers cite **GPL-3.0** | Do not copy `lib/` code (for example `ShooterMathUtil`) into Queen Bee; re-derive the math (done below) |
| [Simbotics/2026-Simbot-Tim](https://github.com/Simbotics/2026-Simbot-Tim) | 1114, 2026 | MIT | Reuse allowed with notice |
| [BrainStem-FIRST/8393-2026-Decode-v1](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1) (branch `states`) | FTC 8393, DECODE | The repo's LICENSE is the FIRST FTC SDK template license (BSD-3-Clause-Clear); the team's own files carry no header [UNVERIFIED whether the team meant it to cover their code] | Treat as ideas only |
| [KookyBotz/CenterStage](https://github.com/KookyBotz/CenterStage) (branch `master`) | FTC 16379, 2023-24 | Same SDK template license | Ideas only |

---

## 2. File map

### 2.1 6328 Mechanical Advantage, 2026 (MIT)

Base path: `src/main/java/org/littletonrobotics/frc2026/` in
[RobotCode2026Public](https://github.com/Mechanical-Advantage/RobotCode2026Public). The robot has no turret: the whole
drivetrain aims. It also runs a Mac mini coprocessor (`macmini/`, `idun/`), a custom AprilTag pipeline (`northstar/`),
and part of the robot loop in C++ (`src/main/cpp/`).

| File | What it does |
|---|---|
| [RobotState.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotState.java) | Pose estimator: odometry pose, estimated pose, 2 s pose buffer, tilt-scaled odometry, closed-form vision gain, a time-stamped buffer of the intake pivot ("slam") angle for the moving camera |
| [subsystems/vision/Vision.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/vision/Vision.java) | Per-frame tag handling: single-tag ambiguity pick by heading, field and height gates, distance-squared std devs, a failover camera, disconnect alerts |
| [subsystems/vision/VisionConstants.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/vision/VisionConstants.java) | Std-dev coefficients, gates, and camera poses **as functions of the frame time** (one camera rides a moving pivot) |
| [subsystems/launcher/LaunchCalculator.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/LaunchCalculator.java) | Shoot-on-the-move: 30 ms push-ahead, linear-drag lookahead, 20 iterations, launcher-offset aim, hood-rate feedforward, "boxes of bad," tables |
| [commands/DriveCommands.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java) | Launch drive mode: heading PD plus feedforward, the polar-velocity speed cap, pitch/roll launch gate, wheel lock when still |
| [commands/DriveToPose.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveToPose.java) | Point-to-point driving: a trapezoid profile on distance-to-goal, PD on top, feedforward faded near the goal |
| [salesman/SalesAssociate.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/salesman/SalesAssociate.java), [SalesmanSolver.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/salesman/SalesmanSolver.java) | AUTO ball pickup: a nonlinear optimizer picks a 1 s quadratic intake path that sweeps the most detected balls (runs off the roboRIO) |
| [energy/BatteryEstimator.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/energy/BatteryEstimator.java), [BreakerModel.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/energy/BreakerModel.java), [FinanceDepartment.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/energy/FinanceDepartment.java) | Battery and main-breaker models that set a live current budget for the drive |
| [util/LoggedTracer.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/LoggedTracer.java), [util/LoggedTunableNumber.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/LoggedTunableNumber.java) | Per-section loop timing; dashboard-tunable constants that exist only in tuning mode |

6328 2025 (MIT): [AutoScoreCommands.java](https://github.com/Mechanical-Advantage/RobotCode2025Public/blob/main/src/main/java/org/littletonrobotics/frc2025/commands/AutoScoreCommands.java)
(readiness gates with per-level tolerances) and
[RobotState.java](https://github.com/Mechanical-Advantage/RobotCode2025Public/blob/main/src/main/java/org/littletonrobotics/frc2025/RobotState.java)
(single-tag tx/ty fix and close-range blend; see `topic-vision-odom.md` 3.2).

### 2.2 971 Spartan Robotics (Apache-2.0, C++)

| File | What it does |
|---|---|
| [frc971/control_loops/drivetrain/hybrid_ekf.h](https://github.com/frc971/971-Robot-Code/blob/main/frc971/control_loops/drivetrain/hybrid_ekf.h) | The 12-state drivetrain EKF that rewinds and replays history for late camera frames |
| [y2024/localizer/localizer.cc](https://github.com/frc971/971-Robot-Code/blob/main/y2024/localizer/localizer.cc) | 2024 camera update: heading/distance/skew measurement, noise model, a long list of named rejection reasons |
| [y2025/localizer/weighted_average_localizer.cc](https://github.com/frc971/971-Robot-Code/blob/main/y2025/localizer/weighted_average_localizer.cc), [kalman_filter_localizer.cc](https://github.com/frc971/971-Robot-Code/blob/main/y2025/localizer/kalman_filter_localizer.cc) | 2025 simplifications: a 1% weighted average with a jump limit, and a 6-state Kalman filter (the one `localizer_main.cc` runs) |
| [frc971/control_loops/aiming/aiming.cc](https://github.com/frc971/971-Robot-Code/blob/main/frc971/control_loops/aiming/aiming.cc) | Shared turret aimer: virtual-goal iteration, turret velocity feedforward, anti-wrap |
| [y2024/control_loops/superstructure/aiming.cc](https://github.com/frc971/971-Robot-Code/blob/main/y2024/control_loops/superstructure/aiming.cc) | 2024 use: ball speed over ground from a table, 0.15 rad anti-wrap buffer, a turret offset from where the note sits (sensed by roller current) |

### 2.3 3476 Code Orange, 2026 (BSD-3-Clause)

Four Gradle projects at the top level ([repo root](https://github.com/FRC3476/FRC-2026-Public), one public commit,
`f531ed3`): `Rebuilt-Roborio/` (the 2026 robot on the roboRIO), `Rebuilt-Systemcore/` (the 2026 robot ported to the
new SystemCore controller; it holds the **tests** and the measured flywheel CSVs that `topic-architecture.md` cites),
`Rebuilt-Systemcore-dev/` (a development copy of that port, not read), and `Godzilla-Systemcore/` (a 2025 robot ported
to SystemCore, with research libraries). Which project each claim comes from: flywheel auto-tune, shooting values,
vision tiers, and the ball tracker were read in `Rebuilt-Roborio`; the skid detector and tip monitor in
`Godzilla-Systemcore`; the tests and flywheel data in `Rebuilt-Systemcore` (read for `topic-architecture.md`).

| File | What it does |
|---|---|
| [Rebuilt-Roborio/.../commands/FlywheelAutoTuneCommand.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/commands/FlywheelAutoTuneCommand.java) | Automatic flywheel kS, kV, kP tuning with a statistical settle detector |
| [Rebuilt-Roborio/.../subsystems/shooter/ShootingValues.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/shooter/ShootingValues.java), [ShooterConstants.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/shooter/ShooterConstants.java) | Damped virtual-goal iteration with a convergence test; a commented-out Newton version |
| [Rebuilt-Roborio/.../subsystems/vision/AprilTagAlgorithms.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/vision/AprilTagAlgorithms.java), [VisionConstants.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/vision/VisionConstants.java) | Three-tier vision std devs (1 tag, 2 tags, 3+ tags) with distance exponents |
| [Rebuilt-Roborio/.../subsystems/vision/FuelTracker.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/vision/FuelTracker.java) | Remembers seen balls, forgets them on a timer or when they should be in view but are not, finds the densest patch |
| [Godzilla-Systemcore/.../lib/orangeswerve/SkidDetector.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Godzilla-Systemcore/src/main/java/first/lib/orangeswerve/SkidDetector.java) | Per-wheel slip by rigid-body fit with outlier dropping, gyro cross-check, pose-drift rate |
| [Godzilla-Systemcore/.../drive/stability/TipMonitor.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Godzilla-Systemcore/src/main/java/first/robot/subsystems/drive/stability/TipMonitor.java) | Sim-only tip check from the zero-moment point and a rocking model (noted, not needed for Queen Bee) |

### 2.4 4481 Team Rembrandts, 2026 (turret robot; mixed license, see section 1)

| File | What it does |
|---|---|
| [robot/.../util/ShotManager.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/util/ShotManager.java) | Per-loop turret shot: table lookup, 3D launch vector minus turret velocity, turret rate feedforward |
| [lib/.../util/ShooterMathUtil.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/lib/src/main/java/com/teamrembrandts/util/ShooterMathUtil.java) (GPL-3.0) | The vector math and the analytic turret rate |
| [robot/.../constants/ExitVelocityConstants.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/constants/ExitVelocityConstants.java) | Wheel rpm to ball exit speed map, with one global trim factor (0.905) |
| [robot/.../subsystems/turret/RealTurretIO.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/subsystems/turret/RealTurretIO.java), [TurretConstants.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/constants/TurretConstants.java) | 370 deg turret; absolute angle at boot from two encoders on 10T and 11T gears; smooth static-friction feedforward |
| [lib/.../subsystems/vision/Vision.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/lib/src/main/java/com/teamrembrandts/subsystems/vision/Vision.java) (GPL-3.0) | Tag distance from tag area; preferred tags trusted twice as much |
| [robot/.../util/SpeedManager.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/util/SpeedManager.java) | Changes to the drive's speed limit go through a slew-rate limiter |

### 2.5 1114 Simbotics, 2026 (MIT; uses Limelights, like Queen Bee)

| File | What it does |
|---|---|
| [subsystems/vision/VisionSubsystem.java](https://github.com/Simbotics/2026-Simbot-Tim/blob/main/src/main/java/frc/robot/subsystems/vision/VisionSubsystem.java) | MegaTag2 reject ladder with a logged reason code; scales the Limelight's own std devs |
| [subsystems/vision/VisionIOHardware.java](https://github.com/Simbotics/2026-Simbot-Tim/blob/main/src/main/java/frc/robot/subsystems/vision/VisionIOHardware.java) | Sends robot yaw each loop; reads the Limelight's 12-value `stddevs` array; throttles side cameras |
| [commands/drive/DriveAimDrive.java](https://github.com/Simbotics/2026-Simbot-Tim/blob/main/src/main/java/frc/robot/commands/drive/DriveAimDrive.java) | Aim while driving; locks wheels when aimed and still, with a wider tolerance once locked |

### 2.6 FTC 8393 BrainSTEM, DECODE (turret, Limelight 3A, Pinpoint)

The repo describes the team as first in ranking points after the 2026 World Championship and a Pennsylvania state
champion ([repo description](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1)). Base path:
`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` on branch `states`.

| File | What it does |
|---|---|
| [subsystems/ShootingMath.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShootingMath.java) | Closed-form launch for a chosen impact angle; exit height from hood angle; wheel speed to ball speed through an efficiency coefficient; hood servo mapping |
| [subsystems/ShootingSystem.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShootingSystem.java) | Per-loop solve: 0.15 s pose look-ahead, filtered wheel speed, hood from measured speed, high-arc or low-arc pick |
| [opmode/testing/EfficiencyCoefficientFinder.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmode/testing/EfficiencyCoefficientFinder.java) | Calibrate ball exit speed from measured landing distances |
| [subsystems/limelight/LimelightLocalization.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/limelight/LimelightLocalization.java) | Turret-mounted Limelight: correct only when drive and turret are still, in a zone, averaged over frames |
| [subsystems/limelight/ballDetection/pathGeneration/PathFinder.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/limelight/ballDetection/pathGeneration/PathFinder.java) | Brute-force pickup order over seen balls, with a turning cost |
| [utils/misc/MotorCacher.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utils/misc/MotorCacher.java) | Read once, write once per loop; throws if power is written twice in one loop |

### 2.7 FTC 16379 KookyBotz, CENTERSTAGE 2023-24

| File | What it does |
|---|---|
| [common/drive/localizer/FusedLocalizer.java](https://github.com/KookyBotz/CenterStage/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/common/drive/localizer/FusedLocalizer.java) | Three dead wheels plus analog wall distance sensors with heading correction; IMU and wall resets left commented out |

---

## 3. Techniques, with the math

### 3.1 Pose estimation and sensor filtering

#### 3.1a 6328 (2026): a closed-form Kalman gain, rewind and replay, tilt-scaled odometry

Source: [RobotState.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotState.java).

**Two poses.** `odometryPose` is pure dead reckoning; `estimatedPose` is what the robot uses. Every odometry sample
moves both by the same twist, and the odometry pose goes into a 2.0 s time-indexed buffer.

**Tilt scaling (new in 2026).** Before the twist is applied, its x and y parts are multiplied by

    tilt = acos(cos(pitch) * cos(roll))          (total tilt from level)
    t    = 1 - clamp(tilt / 25 deg, 0, 1)
    twist.dx *= t;  twist.dy *= t                (heading change still comes from the gyro)

so at 12.5 deg of tilt the wheels count for half, and at 25 deg or more the robot assumes it is not translating.
2026 FRC fields had bumps; the wheels lie while climbing them.

**Vision update without a filter state.** For a frame captured at time `ts`:

1. Skip it if it is older than the buffer (2 s).
2. Find the odometry pose at `ts` (interpolated). Shift the estimate back to `ts` by the odometry change since then.
3. Gain per axis (x, y, heading), with `q` = odometry variance and `r` = vision variance:

       k = q / (q + sqrt(q * r))   which equals   1 / (1 + sigma_vision / sigma_odometry)

   This is the steady-state gain of a continuous Kalman filter with no dynamics and direct measurement (the WPILib
   derivation the comment cites). `sigma_odometry` = (0.003 m, 0.003 m, 0.002 rad).
4. Move the past estimate `k` of the way toward the camera pose, then replay the odometry change forward to now.

Worked numbers [calc] with 6328's vision model (3.1b): one tag at 2 m gives `sigma_vision` = 0.01 x 4 = 0.04 m, so
k = 1 / (1 + 0.04 / 0.003) = 0.07; at 4 m it is 0.018. Each frame nudges the pose a few percent. With 50 frames a
second that is fast enough to pull out a 10 cm error in about a second, and slow enough that one bad frame moves the
pose under a centimeter.

**FTC mapping.** This is the same shape as Queen Bee's offset filter (`LOCALIZATION.md` 7), so the main new piece is
the tilt trigger. Do not copy the step scaling as-is: 6328 scales driven swerve wheels, which spin and over-count on a
bump, while Pinpoint's pods are unpowered dead wheels that stop turning (under-count) when one lifts off the tile.
Scaling the Pinpoint step toward zero adds to that error, and the sign and size of the error while tilted are unknown
(a pod can also roll as the chassis pivots). Default: a `TiltGate` that **raises the filter's process noise** in
proportion to the tilt and the step size while tilted, so the next tag frames pull harder. Test any step scaling only
after FieldLab shows how Pinpoint actually errs while riding a ball (`topic-estimation.md` 7.2). Pinpoint fuses its own
heading on board, so the heading still comes through. Threshold [TUNE]: 6328 uses 25 deg, but FTC robots tip less,
so 10 to 15 deg may be the useful range. Note the IMU cost: the hub IMU is read only every 25th loop today
(`LOCALIZATION.md` 6.4), so the gate needs the burst reads in `topic-estimation.md` 7.2.

#### 3.1b 6328 (2026): vision trust, ambiguity, gates, and a camera that moves

Sources: [Vision.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/vision/Vision.java),
[VisionConstants.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/vision/VisionConstants.java).

- **Std devs:** `sigma_xy = 0.01 * d^2 / n^2 * cameraFactor` and `sigma_heading = 0.03 * d^2 / n^2 * cameraFactor`,
  where `d` = average camera-to-tag distance and `n` = number of tags. A single-tag frame gives heading an infinite
  std dev (heading is not used); a multi-tag frame may correct heading.
- **Single-tag ambiguity:** the camera returns two candidate poses with reprojection errors `e0` and `e1`. If one error
  is less than 0.4 times the other, the frame is unambiguous; the code then picks whichever candidate's heading is
  closer to the gyro. Frames that are ambiguous are dropped.
- **Gates:** robot pose more than 0.5 m outside the field, or height outside -0.5 to 1.0 m, is dropped.
- **Failover camera:** the second camera's poses are used only when the first camera is disconnected.
- **Disconnect alert** after 1.5 s with no frames, worded differently for "not on the network" and "on the network but
  not sending."
- **A camera that moves:** each camera has a `poseFunction(timestamp)`. One camera sits on the intake pivot, so its
  robot-to-camera pose is computed from the pivot angle **at the frame's capture time**, read from a 2 s time-indexed
  buffer of that angle.

**FTC mapping.** Queen Bee's Limelight rides the turret, so the moving-camera pattern is exactly what
`LOCALIZATION.md` 8.4 (`CameraChain`) calls for; 6328 is a clean public example of doing it with a timestamped buffer
of the mechanism angle (Queen Bee's `MechanismHistory`). The distance-squared over tag-count-squared trust model is a
good default for the offset filter's `R`. On the Limelight 3A, MegaTag2 gives a single-tag pose without the flip, so
the ambiguity pick matters only if Queen Bee ever falls back to MegaTag1.

#### 3.1c 971: the full EKF, the named rejection reasons, and the 2025 step back

**HybridEkf** ([hybrid_ekf.h](https://github.com/frc971/971-Robot-Code/blob/main/frc971/control_loops/drivetrain/hybrid_ekf.h)):

- 12 states: x, y, heading; left and right encoder distance and velocity; left and right voltage error; an angular
  error; a longitudinal velocity offset; lateral velocity. Inputs: left and right voltage and the IMU's two horizontal
  accelerations (the IMU is treated as an input, not a measurement, because the author found that simpler).
- Velocities decay toward zero (time constants 1.0 s) so accelerometer bias cannot integrate forever.
- History: 200 saved samples; a late measurement rewinds to its time and replays. Steps longer than 20 ms are not
  integrated (a guard against a stalled loop blowing up the discretization).
- Continuous process noise (selected): x and y 0.002, heading 0.0001, encoders 0.15^2, velocities 0.1^2, voltage
  errors 10^2.

**2024 camera update** ([y2024/localizer/localizer.cc](https://github.com/frc971/971-Robot-Code/blob/main/y2024/localizer/localizer.cc)):

- The measurement is not x, y, heading. It is the tag's **heading, distance, and skew** as seen from the camera,
  computed for both the observed and the expected (from the state at capture time) camera pose. This matches what a
  camera actually measures well (bearing) and badly (range).
- Noise (std dev): heading 0.06 rad, distance 0.5 m, skew 0.3 (the base 0.03, 0.25, 0.15 doubled). Distance and skew
  noise scale by `min(1, d^2)`, so a tag closer than 1 m is trusted more and beyond that the noise is flat. All noise
  then grows by `(1 + 4 * distortion)`, by 1.5 to 5 for less-trusted tags, and by `(1 + |robot speed|)`.
- To save CPU, the correction uses the state at capture time to form the expected measurement but applies the update
  at the current time, instead of replaying the whole history.
- **Named rejection reasons**, each counted and published: message link down, image from the future, image too old,
  unknown tag, pose error above 1e-5, pose error ratio above 0.4, distortion above 1000, robot faster than 5 m/s in
  auto, implied yaw error above **5 deg in auto or 30 deg in teleop**, and tag farther than 5 m.

**2025, simpler** ([weighted_average_localizer.cc](https://github.com/frc971/971-Robot-Code/blob/main/y2025/localizer/weighted_average_localizer.cc),
[kalman_filter_localizer.cc](https://github.com/frc971/971-Robot-Code/blob/main/y2025/localizer/kalman_filter_localizer.cc),
[localizer_main.cc](https://github.com/frc971/971-Robot-Code/blob/main/y2025/localizer/localizer_main.cc)):

- The program that runs uses a 6-state Kalman filter (x, y, heading and their rates) with flat process noise.
- A second implementation is a weighted average: per-tag poses weighted by `1 + 1/d^2`, heading averaged as a circular
  mean (average the sines and cosines, then take atan2), then blended into the estimate with weight 0.01; a frame
  older than 100 ms is ignored, and a blend that would move the pose more than 0.5 m is refused (after the first
  5 s).

**FTC mapping.** Queen Bee's offset filter is closer to the 2025 design than to HybridEkf, and that is a good sign.
Three things to take: (1) the **auto-tighter-than-teleop yaw gate** (in AUTO the heading is known well, so a frame
that disagrees by more than a few degrees is wrong); (2) **noise that grows with robot speed** (motion blur and timing
error both grow with speed; Queen Bee already gates on speed, a soft scale is gentler); (3) the **circular mean** for
any heading average (averaging raw angles across +/-180 deg is a classic bug).

#### 3.1d 3476 (2026): three trust tiers by tag count

Source: [AprilTagAlgorithms.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/vision/AprilTagAlgorithms.java),
[VisionConstants.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/vision/VisionConstants.java).

    std = base(n) * d^p(n) / n^2
    n = 1:  base = (2, 2, no heading),   p = 4
    n = 2:  base = (0.5, 0.5, 0.5),       p = 3
    n >= 3: base = (0.1, 0.1, 0.1),       p = 3 in the code (a 1.5 exponent and a 0.15 m cap are defined but not used)

Ambiguity above 0.05 or a pose off the field is dropped. The point: a single tag at 3 m gets an x/y std dev of 2 x 3^4 = 162 m, 81 times its 1 m value
of 2 m [calc], which in practice means single tags only matter up close.

**FTC mapping.** DECODE-style fields have few tags in view at once, so the single-tag tier is what Queen Bee lives in.
The steep `d^4` is a useful upper bound for the far-tag penalty when tuning `R` [TUNE].

#### 3.1e 4481 (2026): tag distance from tag area

Source: [Vision.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/lib/src/main/java/com/teamrembrandts/subsystems/vision/Vision.java) (GPL-3.0, math only).

    d_min = tagWidth / (2 * tan(FOV / 2))       distance at which the tag fills the image width
    d     = d_min / sqrt(area_percent / 100)

Std dev = base x d for multi-tag, base x 2d for single-tag; heading not used for single-tag; halved when a
"preferred" tag (one whose field position the team trusts) is visible. Frames with an ambiguity ratio over 0.5 are
dropped; between 0.25 and 0.5, the candidate nearest the current pose is used.

**FTC mapping.** The Limelight 3A reports target area per fiducial (`ta`) [VERIFY the FTC `FiducialResult` getter
name]. This gives Queen Bee a distance estimate that does not depend on the pose solve, useful as a cross-check gate
("solved range and area range disagree by more than 30%: drop"). Also, the "preferred tag" idea maps to tags on fixed
field walls versus tags on movable elements; Queen Bee's tags ride the HIVE (`LOCALIZATION.md` 8.1), so per-tag trust
is worth a column in the tag table.

#### 3.1f 1114 (2026): a Limelight MegaTag2 reject ladder

Source: [VisionSubsystem.java](https://github.com/Simbotics/2026-Simbot-Tim/blob/main/src/main/java/frc/robot/subsystems/vision/VisionSubsystem.java),
[VisionIOHardware.java](https://github.com/Simbotics/2026-Simbot-Tim/blob/main/src/main/java/frc/robot/subsystems/vision/VisionIOHardware.java).

Each frame walks a ladder and logs the first failing rung as a number: 1 turn rate above 60 deg/s; 2 a game-specific
zone in AUTO; 3 one tag or fewer; 4 height above 0.5 m; 6 off the field; 7 average tag distance above 5.5 m; 8 while
shooting, any camera except the shooter camera; 9 heading more than 25 deg from the drive's heading; -1 accepted.
(Rung 5, an ambiguity check for one tag, can never run because rung 3 already rejected those frames; a small lesson in
ordering else-if chains.) Accepted frames use **the Limelight's own std devs** (the `stddevs` network array, x and y
of MegaTag2), multiplied by 0.35, and by a further 0.3 (shooter camera) or 0.75 (others) with three or more tags.
Side cameras are throttled (frames skipped) to save heat and bandwidth while the shooter camera runs full rate.

**FTC mapping.** Queen Bee has one Limelight, so rung 8 becomes "while shooting, the turret is moving: only accept
frames whose capture time has a turret angle in `MechanismHistory`." Copy the numbered-reason pattern exactly (it is
cheap) and publish the reason as a Kinetic field. Check whether the FTC `LLResult` exposes the MegaTag2 std devs
(1114 uses them as the base trust) [VERIFY: a getter like `getStddevMt2`].

#### 3.1g 3476: skid detector and drift-rate meter

Source: [SkidDetector.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Godzilla-Systemcore/src/main/java/first/lib/orangeswerve/SkidDetector.java).

1. **Rigid-body fit.** Each wheel's measured velocity vector must equal `v + omega x r_wheel` for one chassis
   `(vx, vy, omega)`. Solve that by least squares, find the wheel with the biggest residual, drop it if the residual
   is above 0.35, refit; stop at two wheels.
2. **Gyro check.** If the fitted `omega` differs from the gyro yaw rate by more than 0.5 rad/s, flag a global skid.
3. **Drift rate.** Keep a private dead-reckoned position from the slip-robust fit, which vision never corrects. Then
   (fused pose - private odometry) = a constant offset plus all vision corrections. The slope of that over a 1 s
   window (sampled at 20 Hz, at least 8 samples over 0.4 s) is the drift rate. It turns on above 0.25 and off below
   0.15 (hysteresis); a step bigger than 0.5 is treated as a reset, not drift.

**FTC mapping.** Mecanum has the same structure: each wheel sees only its rolling-direction speed, and four wheels
over-determine three unknowns, so a least-squares fit has one spare degree of freedom that shows slip. **But Queen
Bee's drive encoders are not wired** (`PORT-MAP.md` Robot Check rows 3.1 to 3.4; the Control Hub's `frontLeft` encoder
port carries the turret Through Bore, row 7.2), so the motor-encoder fit cannot run as planned. Use what exists
(`topic-estimation.md` 9.2): compare Pinpoint's measured velocity with the drive command to detect slip and pushes
(for example, a large command with little Pinpoint motion, or motion with no command). Wiring the drive encoders to
run this fit is only an optional item [VERIFY with the user]; if they were wired:

- During a push battle or a hard acceleration, the motor-encoder fit disagrees (wheel slip) while Pinpoint is fine;
  that is the moment to cap acceleration (traction limit) and to hold fire.
- If Pinpoint disagrees with both the motor fit and the IMU, suspect a lifted pod.

The drift-rate idea maps directly onto Queen Bee's `DriftMeter` (`LOCALIZATION.md` 13.2): the slope of the offset
filter's correction is the drift rate; 3476's window, decimation, hysteresis, and "big step = reset" rule are good
starting values.

#### 3.1h FTC 8393: a turret-mounted Limelight that corrects only when still

Source: [LimelightLocalization.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/limelight/LimelightLocalization.java).

States OFF, PASSIVE_READING, UPDATING_POSE. A correction starts only when the drive is nearly still (below 2 in/s and
2 deg/s), the turret is still (below 1 tick/s), the robot is inside a localization zone (within 48 in of (-24, 0), a circle of radius 48 in; the zone constant is `{-24, 0, 48}`), and all of
that has held for 0.2 s. It then averages up to 4 frames and blends with trust 0.5, at most once every 5 s. In
PASSIVE_READING it keeps measuring the camera's jitter and its disagreement with Pinpoint (good telemetry).

**FTC mapping.** This is the conservative FTC baseline Queen Bee must beat; it works because a turret camera is hard
to time-align. Queen Bee's design (continuous correction with capture-time turret angle) is more ambitious; keep
8393's still-and-snap mode as a **degraded mode** for when `MechanismHistory` is unhealthy or the turret encoder is
suspect, and as the INIT and pre-shot "first lock" (`LOCALIZATION.md` 8.10).

#### 3.1i FTC 16379: wall sensors, heading-corrected, one-sided

Source: [FusedLocalizer.java](https://github.com/KookyBotz/CenterStage/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/common/drive/localizer/FusedLocalizer.java).

Analog distance sensors on the left and right; distance in inches = voltage x 73.53 plus the sensor's mount offset;
the wall-normal distance is `cos(heading) * reading - sin(heading) * sensorForwardOffset`. The reset that would set
the lateral position from it is commented out, along with a one-sided gate: an obstruction can only make the sensor
read *short*, so accept readings that agree or that read farther than odometry, and be suspicious of short ones.
An IMU heading reset throttled to every 250 ms is also commented out.

**FTC mapping.** Queen Bee's wall model (`LOCALIZATION.md` 9.1 to 9.4) is more complete. The useful extra is the
**one-sided outlier rule**: a ball or robot between the sensor and the wall always shortens the reading, so innovation
of "reads shorter than expected" deserves a tighter gate than "reads longer" [TUNE]. The commented-out code is also a
reminder that a top team tried and dropped these resets in competition; the reason is not documented [UNVERIFIED].

### 3.2 Shooting on the move and turret control

#### 3.2a 6328 (2026): the launch calculator and the speed cap

Source: [LaunchCalculator.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/LaunchCalculator.java),
[DriveCommands.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java).

Once per loop (cached, cleared next loop):

1. **Push-ahead:** move the pose forward by the robot-relative velocity times a 0.03 s phase delay (a pose exponential,
   so it handles turning).
2. **Launcher point:** transform to the launcher's offset on the robot.
3. **Velocity used for lead:** the field-relative **setpoint** (commanded) velocity, not the measured one. In TeleOp it
   is moved to the launcher point (adds the `omega x r` term); in AUTO the robot-center velocity is used directly.
4. **Lead loop (20 fixed iterations):** look up time of flight `T` at the current look-ahead distance, convert to an
   effective drift time with linear drag

       T_eff = (1 - exp(-k * T)) / k,      k = 0.375 1/s

   (a ball carried at the robot's speed slows down in the air, so it drifts less than `v * T`), and set the look-ahead
   launcher point to `launcher + v * T_eff`. The same form appears in 1757's port (`notes-practice-shooting.md` 2,
   with c = 0.24); 6328's constant is about 1.5 times larger.
5. **Aim:** heading to the target from the look-ahead pose, corrected for a sideways launcher offset by
   `asin(offsetY / distance)`.
6. **Feedforward rates:** hood rate and drive heading rate are the loop-to-loop differences of the targets, smoothed by
   a 0.1 s moving average. These become velocity feedforwards for the hood and the heading controller.
7. **Validity:** valid only between 0.6 m and 6.0 m (passing: 3.0 to 17.16 m) and outside three "boxes of bad"
   (field rectangles where a shot is blocked).
8. **Trim:** a driver-adjustable flywheel offset added to the table value.

Tables (selected): hood 10 deg at 1.12 m rising to 38 deg at 4.90 m; flywheel 145 to 195 rad/s; time of flight 0.97
to 1.25 s from 1.63 to 4.875 m. Hood and time-of-flight tables are measured, not modeled.

**The speed cap while shooting** (DriveCommands). With `d` = distance to the hub, `T` = time of flight at `d`,
`omega_max` = 0.4 rad/s, and `beta` = the angle between the driver's commanded direction and the direction to the hub:

    alpha = omega_max * T                (how far the bearing may swing during one flight)
    gamma = pi - beta - alpha            (third angle of the robot-hub-lookahead triangle)
    if gamma > 0:  L = d * sin(alpha) / sin(gamma)   (law of sines)
                   v_max = L / T
    scale the joystick velocity down to v_max if it is faster

Driving straight at the hub (`beta` near 0) gives a large `L` (little bearing change); driving across it gives the
tightest cap. Plus: launch only with pitch and roll within 5 deg; heading PD with kP 8, kD 0.5, plus the heading-rate
feedforward; when the commanded speed drops under 0.1 m/s and 0.15 rad/s, the wheels lock.

**FTC mapping.**

- Queen Bee's solver (`SHOT-PHYSICS.md`) is already more physical (full drag, spin). Worth taking: **use the commanded
  drive velocity (Pedro's target or the TeleOp command) for the lead, blended with Pinpoint's measured velocity.**
  Commanded velocity is noise-free and leads the real motion by the drive's lag; measured velocity is honest about
  pushes. In TeleOp the "command" is the stick after limits, which leads the Pinpoint-measured motion by the mecanum
  drive's lag and is wrong whenever the robot is pushed. One default across these notes: blend weight `w` on the
  command = 0 in TeleOp (measured only) and 0.5 in AUTO (Pedro's target velocity) [TUNE], as in
  `topic-auto-scoring.md` 2.2; log both and fit `w` from the moving-ladder data.
- **Speed cap:** a turret decouples heading from aim, but the turret has a slew limit (about 300 deg/s for the
  25-4 servos, `ARCHITECTURE.md` 6 [est]) and the solver has an envelope. Adapt the cap: choose `omega_max` from the
  turret's tracking budget, and cap only the component of driver velocity that makes the bearing swing. Put it in the
  TeleOp assist layer, applied only while auto-fire is armed.
- **Tilt gate before firing** (5 deg) maps to the Control Hub IMU, but **not at no cost**. The hub IMU is an I2C
  transaction outside the bulk read (several ms, `source-4414-site.md` 3.2), and `LOCALIZATION.md` reads it only every
  25th loop (about 2 Hz; `ImuInputs`, 6.4). Two workable forms: (a) read it every loop while a ball is staged and
  auto-fire is armed (the burst idea, `topic-estimation.md` 7.2), with the cost measured in FieldLab; or (b) keep the
  2 Hz cadence and tie the gate's "stale" limit to that read period (about 0.5 s or more), accepting that a 0.3 s tilt
  or rocking event can be missed. A `ROCKING` check over a 0.3 s window is only possible with reads every loop.
- **Hood-rate feedforward** from differenced targets maps to the hood Axon: feed the expected hood rate into the
  servo command so the hood leads instead of lags [TUNE].

#### 3.2b 971: virtual goal, turret rate feedforward, and anti-wrap

Source: [aiming.cc](https://github.com/frc971/971-Robot-Code/blob/main/frc971/control_loops/aiming/aiming.cc),
[y2024 aiming.cc](https://github.com/frc971/971-Robot-Code/blob/main/y2024/control_loops/superstructure/aiming.cc).

- **Virtual goal:** assume the ball's average speed over the ground is a constant `s` for a given distance (from a
  table). Then `T = |virtual - robot| / s`, and `virtual = goal - v * T`. Iterate 3 times starting from the real goal.
- **Turret rate feedforward:** with `(dx, dy)` = target minus turret, in the robot frame, and the target treated as
  fixed, the bearing rate is

      dHeading/dt = (dx * dy' - dy * dx') / (dx^2 + dy^2) - omega_robot

  where `(dx', dy')` is minus the robot's velocity expressed in its own frame (971's code has a differential drive, so
  only the forward term is nonzero; for mecanum use both). If `dx^2 + dy^2` is under 1e-3, the term is zeroed to avoid
  dividing by zero.
- **Anti-wrap:** take the goal angle that is within +/-pi of the **last** turret goal (shortest move); if that lands
  within a buffer (0.15 rad in 2024) of either end of travel, wrap it around the middle of the range instead (the
  long way, done once, early).
- **Ball position offset (2024):** the average current of a retention roller tells where the note sits in the
  shooter, and a table turns that into a small turret aim offset.

**FTC mapping.** This is the most directly useful code in this file for Queen Bee's turret.

- The turret's two 25-4 servos are speed-controlled, not position-controlled, so the feedforward **is** the main
  command: `power = kV * dHeading/dt + kP * error` [TUNE kV from the servo speed curve].
- For mecanum and an off-center turret, work in the robot frame with `(dx, dy)` = target minus turret axis and
  `r_turret = (rx, ry)` = turret axis minus robot center. Then `dD/dt = -(v + omega x r_turret) - omega x D`, so

      w = (wx, wy) = (vx - omega * ry,  vy + omega * rx)        (velocity of the turret point, robot frame)
      dHeading/dt = (dy * wx - dx * wy) / (dx^2 + dy^2) - omega

  [calc]. Folding `r_turret` into `(dx, dy)` fixes the position but **not** the velocity: using the chassis-center
  `(vx, vy)` instead of `w` drops the `omega x r_turret` term. Queen Bee's turret axis is about 100 mm off center
  (`LOCALIZATION.md` 3.3), so at 3 rad/s that is a 0.3 m/s velocity error inside the feedforward. Add a JUnit test:
  turn in place with zero translation and check the analytic rate against a numeric derivative of the bearing.
- Anti-wrap with a buffer matches Queen Bee's hard stops at +/-200 deg (400 deg of travel) and the user's
  `ContinuousUnwrap` rule (`notes-user-frc.md` 4.3). 971 adds a concrete buffer size; with a servo turret, choose the
  buffer from how far the turret coasts after a stop command [TUNE; start at 10 deg].
- The roller-current offset maps to Queen Bee's feeder: if the ball's seat position varies, a break-beam or the
  feeder's current could index a tiny aim offset table. Measure first; likely not needed [VERIFY].

#### 3.2c 4481 (2026): vector shot on a turret, analytic turret rate, absolute turret angle

Source: [ShotManager.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/util/ShotManager.java),
[ShooterMathUtil.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/lib/src/main/java/com/teamrembrandts/util/ShooterMathUtil.java) (GPL-3.0; math re-derived here, no code copied),
[TurretConstants.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/constants/TurretConstants.java),
[RealTurretIO.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/subsystems/turret/RealTurretIO.java),
[ExitVelocityConstants.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/constants/ExitVelocityConstants.java).

- **Shot:** from the turret's distance, the table gives hood pitch and wheel rpm; the rpm-to-exit-speed map (measured
  values times a 0.905 trim) gives ball speed. Build the stationary launch velocity vector (speed, pitch, bearing to
  the target), subtract the turret's field velocity (x and y only), and read back the new pitch, new speed, and new
  turret bearing. The speed is then mapped back to rpm through the inverse of the same map. A push-ahead time exists
  but is set to 0.
- **Turret rate with lead (re-derived; no source code backs this exact form):** let `D = target - turret` (field
  frame), `r = |D|`, `v` = turret velocity, `u = v_ball * cos(pitch)` (horizontal ball speed). The lead point is
  `L = D - v * r / u`. With a fixed target and constant `v` and `u`, `D' = -v`, `r' = -(D . v) / r`, and
  `L' = -v - v * r' / u = -v + v * (D . v) / (r * u)`. The turret rate is then

      omega_turret = (Lx * Ly' - Ly * Lx') / (Lx^2 + Ly^2) - omega_robot

- **Turret feedforward:** `kV * omega + kA * alpha + kS * tanh(150 * error)` (kV 1.5, kS 0.1). The `tanh` is a smooth
  sign function: it supplies static-friction push in the direction of the error without chattering at zero error.
- **Absolute angle at boot (vernier):** two absolute encoders on 10-tooth and 11-tooth gears mesh the 80-tooth turret
  ring, over 370 deg of travel. At boot, search every pair of whole-turn counts `(i, j)` for the one where
  `(i + a10) * 10` and `(j + a11) * 11` agree best (both equal the number of ring teeth passed); that gives the turret
  angle without homing. Soft limits sit 2 deg inside the 370 deg range.

**FTC mapping.**

- The analytic turret rate is the right feedforward for Queen Bee's turret during shoot-on-the-move (971's formula is
  the stationary special case). It costs a few multiplies. Add a JUnit check of the analytic rate against a numeric
  derivative of the bearing to `L` (a sign slip in `L'` turns the lead-rate term backward).
- `tanh(k * error) * kS` is a good fix for the continuous servos' dead band and backlash around zero [TUNE k].
- The vernier trick needs two absolute encoders. Queen Bee reads the turret through one Through Bore on an encoder port
  (relative) and homes on a hard stop. The Through Bore also has an absolute PWM output [VERIFY: whether a Control Hub
  digital or analog port can read it usefully]; a second absolute sensor on a different tooth count would remove
  homing. Probably not worth a port; noted as an option for the open turret-zero item.
- 4481's "one global trim on the exit speed map" is the cheap version of Queen Bee's per-piece efficiency fit.

#### 3.2d 3476 (2026): damped virtual goal with a convergence test

Source: [ShootingValues.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/shooter/ShootingValues.java),
[ShooterConstants.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/shooter/ShooterConstants.java).

Each iteration: `new = hub - v * TOF(d)`, then **damp** it, `virtual = 0.2 * virtual + 0.8 * new`, so the iteration
cannot bounce between two points. Stop when the virtual hub moves less than 0.1 m; at most 20 iterations; **shooting is
allowed only if it converged**. A Newton version on `f(d) = d / TOF(d) - |required ground velocity|` (derivative by
central difference, epsilon 1e-4) is present but commented out. Phase delay 0.03 s.

**FTC mapping.** Queen Bee's confidence gate (`notes-practice-shooting.md` 7.4) already includes convergence. Take the
damping factor: if Queen Bee's flight-time iteration ever oscillates (it can, near the edge of the envelope when the
robot drives away from the goal), relaxation with 0.8 fixes it at almost no cost.

#### 3.2e FTC 8393: closed-form impact angle, hood from measured wheel speed, landing-distance calibration

Source: [ShootingMath.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShootingMath.java),
[ShootingSystem.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShootingSystem.java),
[EfficiencyCoefficientFinder.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmode/testing/EfficiencyCoefficientFinder.java).

**Closed form for a chosen entry angle (no drag).** For horizontal distance `d`, height gain `h`, and desired impact
angle `phi` (negative, falling):

    tan(theta) = 2h/d - tan(phi)
    v^2 = g d^2 / (2 cos^2(theta) (d tan(theta) - h))

Derivation [calc]: the path is `y = x tan(theta) - g x^2 / (2 v^2 cos^2 theta)`. Setting `y(d) = h` gives
`g d / (v^2 cos^2 theta) = 2 tan(theta) - 2h/d`; the slope at `d` is `tan(theta) - g d / (v^2 cos^2 theta)`, which
then equals `2h/d - tan(theta)`.

8393 uses impact angles of -24 to -25 deg, a 0.15 s pose look-ahead from Pinpoint velocity, and robot velocity
subtraction in 3D like 4481. Two more ideas:

- **Hood from the wheel you have.** The wheel speed is filtered (exponential, tau 0.1 s). In the far-shot mode, the
  code takes the *measured* exit speed (wheel speed times an efficiency coefficient, a linear fit in exit angle,
  `0.4465 - 0.0766 * theta_rad`, meant to be clamped to 0.333 to 0.400; the clip call's argument order means only the
  lower bound actually applies [calc], harmless over their angle range), solves the projectile equation for the exit angle (both roots, high and low
  arc), keeps the root whose impact angle is closer to the target impact angle, recomputes efficiency for that angle,
  and repeats a few times (a fixed-point iteration). So when a ball load drags the wheel down, the hood moves to make
  the slower ball still land.
- **Landing-distance calibration OpMode.** Fire onto the floor at a fixed hood angle and wheel speed, type the
  measured landing distances into the dashboard, and the OpMode inverts the range equation for the true exit speed:
  `v^2 = g x^2 / (2 cos^2 theta (x tan theta - dy))`, then `efficiency = v / (wheel rim speed)`. No camera needed.

**FTC mapping.**

- The closed form is a good **seed and test oracle** for Queen Bee's drag solver: at short range drag is small, so the
  drag solver must agree with the closed form within a few percent; at long range it gives the Newton solver a warm
  start in the right basin (high arc versus low arc).
- **Hood from measured wheel speed** is the biggest idea here for a hood-plus-flywheel shooter. Queen Bee's flywheel
  is a single 5203 motor; ball-to-ball droop is real. Solve the hood (Axon servo) for the filtered measured exit speed,
  not the setpoint, every loop, and let the confidence gate refuse only if the measured speed is outside what the
  hood range can absorb.
- **Landing-distance calibration** is a quick cross-check for the 240 fps video plan (`SHOT-PHYSICS.md`, calibration
  steps). Caution [calc]: the drag-free inversion reads foam-ball drag as low exit speed; invert with Queen Bee's drag
  model instead (same OpMode, different solver), and keep the shots short (under about 1.5 m) so drag is small.

#### 3.2f 1114 (2026): aim, lock, and widen the tolerance

Source: [DriveAimDrive.java](https://github.com/Simbotics/2026-Simbot-Tim/blob/main/src/main/java/frc/robot/commands/drive/DriveAimDrive.java).

Aim the heading at the hub while the driver translates. When the heading is within tolerance and the driver's
translation is under 0.1 m/s, lock the wheels in an X and **raise the heading tolerance** (so the small motion caused
by locking does not unlock it); unlock when the driver moves or the error passes the wider tolerance. An LED request
shows "waiting on drive" while the heading error is above 7 deg.

**FTC mapping.** Mecanum cannot X-lock, but the same **tolerance hysteresis** applies to Queen Bee's "ready to fire"
gates: enter "aimed" at a tight tolerance, leave it at a looser one, so the gate does not flicker. And the LED "why I
am not firing yet" signal is worth having (Queen Bee's `HOLD_FIRE` reasons onto the LEDs).

### 3.3 Automated scoring, driving, and picking up

#### 3.3a 6328 (2026): DriveToPose

Source: [DriveToPose.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveToPose.java).

A one-dimensional trapezoid profile on **distance to the goal** (max 4 m/s, 4 m/s^2), started from the robot's current
speed projected onto the goal direction (so it does not slam to a stop when called while moving). Output =
P on distance error (kP 1.8) plus the profile's velocity, with the velocity feedforward faded linearly from full at
5 cm to zero at 1 cm (so the robot does not buzz at the goal). Heading uses a profiled PD (kP 5, kD 0.5, 500 deg/s,
8 rad/s^2) with a feedforward from the goal's own rotation rate when the goal moves. Tolerances 1 cm and 1 deg.

**FTC mapping.** Queen Bee's `DriveToPose` (`LOCALIZATION.md` 11.4) can take three details: start the profile from the
current projected speed, fade the feedforward near the goal, and add goal-motion feedforward when the target is the
moving shot pose. Numbers scale down for FTC (Pedro's limits) [TUNE].

#### 3.3b 6328 (2025): readiness gates for auto-score

Source: [AutoScoreCommands.java](https://github.com/Mechanical-Advantage/RobotCode2025Public/blob/main/src/main/java/org/littletonrobotics/frc2025/commands/AutoScoreCommands.java).

The mechanism starts moving when the robot is within 2.0 m of the reef and within 1.5 m of arc length (measured
around the reef) from the goal; a 35 deg heading tolerance is also tunable. Release happens only inside per-level boxes
(x within 3 to 8 cm, y within 3 to 4 cm, plus a "look-ahead" tolerance of 0.3 to 0.5 m on where the robot will be).
While the close-range tag-relative estimate is not yet trusted (its blend weight at or below 0.8, in TeleOp), the goal
is held at least 15 cm back. A driver aiming offset is clamped to 20 deg. Everything is a dashboard-tunable number, active only in tuning mode.

**FTC mapping.** Queen Bee's full auto-score in TeleOp can reuse the two-stage pattern: **"prepare" gate (far, loose)
starts the flywheel and turret; "release" gate (near, tight, with predicted pose) opens the feeder.** Per-target
tolerance tables suit BIOBUZZ's different goals.

#### 3.3c 6328 (2026): the "salesman" intake path optimizer

Source: [SalesAssociate.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/salesman/SalesAssociate.java),
[SalesmanSolver.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/salesman/SalesmanSolver.java).

- **Decision:** the intake's path for the next 1.0 s as a quadratic, `p(t) = p0 + v0 t + c t^2`, with `p0` and `v0`
  fixed to the intake's current position and velocity; only `c` (x and y, each bounded to +/-1.5) is free.
- **Reward:** for each detected ball inside the allowed region, sample the path every 0.1 s and add a sigmoid of
  "how close the path passes" (full credit inside 0.75 of half the intake width); squash the sum per ball through a
  second sigmoid so a ball counts once. Maximize total reward.
- **Constraints:** the end point stays in a field region and at least 1.0 m from each hub.
- **Run:** Sleipnir (a nonlinear optimizer) on a background thread, 0.15 s timeout, warm-started from the last
  solution, every 5 ms. The code refuses to run on the roboRIO. The follower accepts a new path only if it starts
  within 1 m and 1 m/s of where the intake is now, then chases a look-ahead point on it.

**FTC mapping.** Not on the Control Hub as written (no Sleipnir, too slow). The **shape** carries over well: a
continuous reward ("how many balls would this short arc sweep?") over a tiny family of candidate arcs. For Queen Bee's
AUTO planner (`AUTO-PLANNER.md`), evaluate maybe 15 to 30 candidate arcs (a grid of `c`) per loop in plain Java and pick
the best; that is a few thousand distance checks [calc], well within budget.

#### 3.3d FTC 8393: brute-force pickup order on the Control Hub

Source: [PathFinder.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/limelight/ballDetection/pathGeneration/PathFinder.java),
[PathGenerationParams.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/limelight/ballDetection/pathGeneration/PathGenerationParams.java).

Limelight color blobs become ball positions (clustered); every combination of up to N balls in every order is scored
by path length plus a cost per degree of turning plus a cost for the final heading; the shortest wins. Special modes
handle balls in a line ("lane collect," 6 to 9 in lanes) and clustered balls ("cluster strafe," merge within 5.5 in).
Time caps of 3.5 to 5 s per collect.

**FTC mapping.** This is the right scale for the Control Hub: with N at most 3 or 4 there are at most a few dozen
orderings [calc]. Queen Bee's planner can use the same scoring (distance + turn cost + end-heading cost) to rank
pickup targets, then hand the winner to Pedro.

#### 3.3e 3476 (2026): remembering balls

Source: [FuelTracker.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/vision/FuelTracker.java).

Detected balls are stored with a time stamp. A stored ball is forgotten when it gets too old, or when it **should be
visible** (inside the camera's angle and range) but is not in this frame. A grid finds the densest patch of balls.

**FTC mapping.** If Queen Bee uses the Limelight or webcam for loose balls, this "forget when it should be seen" rule
is the key to a ball map that does not fill with ghosts.

#### 3.3f 4481 (2026): slew the speed limit

[SpeedManager.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/util/SpeedManager.java):
any part of the code can ask for a lower drive speed limit, and the limit itself changes through a slew-rate limiter.
**FTC mapping:** when Queen Bee's auto-fire speed cap (3.2a) engages, slew it so the driver feels a smooth slowdown,
not a wall.

### 3.4 Tuning automation, health, and energy

#### 3.4a 3476: flywheel auto-tuner with a statistical settle test

Source: [FlywheelAutoTuneCommand.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/commands/FlywheelAutoTuneCommand.java).

Phases follow CTRE's manual tuning guide: zero gains; find kS by ramping current until it moves, then back off one
step; at high speed, adjust kV; at low speed, adjust kS; repeat until both change by under 2%; raise kP until it
oscillates and back off; validate across the speed range; report.

- **Residual transfer:** after settling with a small kP, the P term's leftover effort belongs in the feedforward:
  `delta_kV = kP * speedError / targetSpeed` (clamped to +/-50% of kV per step), and the same for kS at low speed.
- **Settle detector:** compare the mean of the newest samples to the mean of a long history buffer with **Welch's
  t-test** (degrees of freedom by Welch-Satterthwaite; the t critical value from the normal one by a Cornish-Fisher
  correction; the normal inverse by a standard rational approximation). "Settled" = no significant difference for a
  set time, after a minimum wait, with a hard timeout. The authors note big flywheels took 30 to 60 s to level off,
  which fixed timers got wrong.
- **Oscillation detector:** peak-to-peak over a window, counted only if the window's mean is within 10% of the
  setpoint (so a ramp is not mistaken for oscillation).

**FTC mapping.** Queen Bee runs its own flywheel loop (feedforward from battery voltage plus a PID), so the same
phases apply with volts instead of current. Make it a tuning OpMode (not in competition builds, R704): run the
5203 flywheel through the phases, print kS, kV, kP, and save them to the config generator's JSON
(`CONFIG-GEN.md`). The settle test is general; reuse it for the turret servo's speed curve and the hood Axon's lag.

#### 3.4b 6328 (2026): battery state, breaker model, current budget

Sources: [BatteryEstimator.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/energy/BatteryEstimator.java),
[BreakerModel.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/energy/BreakerModel.java),
[FinanceDepartment.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/energy/FinanceDepartment.java).

**Battery model:** one resistor-capacitor (Thevenin) model, after a published paper the file cites.

    V_terminal = OCV(SOC) - I * R0(SOC) - V_p
    SOC       -= I_eff * dt / capacity,   I_eff = I * (I / I_nominal)^(peukert - 1) above I_nominal
    V_p        = V_p_inf - (V_p_inf - V_p) * exp(-dt / (R_p C_p)),   V_p_inf = I * R_p

`V_p` (the "polarization" voltage that recovers slowly after a hard pull) is the one filtered state: a scalar Kalman
filter predicts its variance (`P = decay^2 * P + Q * dt`, Q = 0.02^2) and corrects it from the measured terminal
voltage with `K = P / (P + R_V + (0.0015 I)^2)` (R_V = 0.1^2). Parameters were fitted from logs for one FRC battery
model (OCV table 12.11 to 13.20 V; R0 about 12 mOhm rising at low charge).

**What it is for:** the most current the battery can give right now without the terminal voltage dropping below 7 V:
`I_max = (OCV - V_p - 7.0) / R0`. A breaker model adds up "damage" by Miner's rule (`damage += dt / tripTime(I)` above
the rated current, exponential cooling below) and gives the current that would trip it within 3 s. The smaller of
the two, times 0.9, capped at 190 A, is the budget; the drive gets whatever the other mechanisms are not using,
rounded down to 0.5 A steps; after a brownout the drive budget only creeps back up.

**FTC mapping.** The FTC kit battery is a 12 V NiMH pack behind a 20 A fuse [VERIFY ratings and the Control Hub's
brownout voltage]. Two useful parts:

- **A better `LOW_BATTERY`.** Today Queen Bee low-passes voltage for 0.5 s (`ARCHITECTURE.md` 7.2). Voltage alone
  mixes "the battery is tired" with "the drive is pulling hard right now." A one-state `V_p` filter separates them, so
  the flywheel ceiling and the shot-refusal rule can use the rested-voltage estimate. The REV hubs report input
  voltage and total current (`LynxModule.getInputVoltage`, `getCurrent`) [VERIFY: each is a separate hub transaction,
  not in the bulk read, so pace it as `ARCHITECTURE.md` 5.5 does].
- **A drive current budget during shots.** When the flywheel is recovering between shots, cap drive acceleration a
  little so the battery sag does not slow the wheel. This is the FTC-sized version of 6328's drive budget [TUNE].

#### 3.4c 6328: tracing and tuning-only numbers

[LoggedTracer.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/LoggedTracer.java)
logs the milliseconds spent in each named section of the loop since the previous mark.
[LoggedTunableNumber.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/LoggedTunableNumber.java)
reads the dashboard only in tuning mode and returns the coded default otherwise, with a `hasChanged(id)` check so
controllers rebuild only when a value changes.

**FTC mapping.** Both match Queen Bee's design (per-step loop timing; nothing tunable under competition mode, R704).
The tracer's "time since the last mark" style is the cheapest way to get the per-step budget table in
`notes-practice-autos.md` 5.2 filled with real numbers.

---

## 4. What is impressive or novel

| Idea | Team | Why it stands out |
|---|---|---|
| Intake path chosen by a nonlinear optimizer with sigmoid rewards, every 5 ms on a coprocessor | 6328 | Turns "drive through the balls" into math; warm-started, with a sanity check before the follower accepts it |
| Battery polarization Kalman filter plus a breaker-damage model setting a live drive current budget | 6328 | Treats the battery and breaker as plants with state; few teams model either |
| Geometry speed cap by the law of sines | 6328 | One tunable number (rad/s of bearing swing) replaces guesswork about "how fast can we shoot while moving" |
| Tilt-scaled odometry | 6328 | Three lines; handles driven-wheel over-count on bumps (for Pinpoint dead wheels, raise noise instead, 3.1a) |
| Heading/distance/skew camera measurement with named rejection reasons | 971 | Measures what cameras measure well; every refusal is counted |
| Choosing a simpler localizer in 2025 | 971 | The most model-heavy team chose simple when the hardware changed |
| Welch t-test settle detector in an auto-tuner | 3476 | Replaces fixed timers with a real statistical test |
| Rigid-body wheel fit with outlier dropping plus a drift-rate meter | 3476 | A slip detector that needs no extra sensors |
| Vernier absolute turret angle from 10T and 11T encoders | 4481 | No homing for a 370 deg turret |
| Analytic turret rate including lead | 4481 | Exact derivative instead of differencing noisy targets |
| Hood solved from the measured flywheel speed, both arcs, impact-angle pick | FTC 8393 | An FTC team closing the loop between flywheel droop and hood angle |
| Landing-distance calibration OpMode | FTC 8393 | Calibrates exit speed with a tape measure |

---

## 5. What Queen Bee could borrow (ranked)

Effort: S = an afternoon, M = a few days, L = a week or more. "Where" names the Queen Bee document the change belongs
in; no robot code is written until the CAD gate is passed (standing rule).

| # | Borrow | From | Effort | Where | Notes |
|---|---|---|---|---|---|
| 1 | Turret velocity feedforward with lead (the 4481 form; 971's when stationary) as the main servo command, plus `tanh` static push | 971, 4481 | S | `SHOT-PHYSICS.md` turret section, `TurretIO` | The 25-4 servos are speed devices, so feedforward does most of the work |
| 2 | Anti-wrap with a stop buffer, chosen relative to the last turret goal | 971 | S | `SHOT-PHYSICS.md` (unwrap), `notes-user-frc.md` 4.3 | Buffer from measured coast distance |
| 3 | Hood angle solved from the filtered **measured** exit speed every loop | FTC 8393 | M | `SHOT-PHYSICS.md` solver | Keep setpoint-based solve for the flywheel target; hood follows reality |
| 4 | Commanded-velocity blend for lead (w = 0 TeleOp, 0.5 AUTO, fit from ladder data), plus a 30 ms push-ahead check against Queen Bee's measured latency | 6328, 3476 | S | `SHOT-PHYSICS.md` latency and lead | Log commanded and measured side by side |
| 5 | Auto-fire speed cap by bearing-swing rate, slewed | 6328, 4481 | M | TeleOp assist layer | `omega_max` from the turret's tracking budget |
| 6 | Numbered vision rejection reasons with counters, published to Kinetic | 971, 1114 | S | `LOCALIZATION.md` 8.6 | Add "turret angle missing at capture time" |
| 7 | Tilt trigger from the hub IMU's pitch and roll that raises the filter's process noise (not 6328's step scaling) | 6328 (trigger only) | S | `LOCALIZATION.md` 6 | Start near 10 to 15 deg for FTC [TUNE]; needs burst IMU reads |
| 8 | Drift-rate hysteresis values; slip and push checks from Pinpoint against the drive command (the motor-encoder fit only if drive encoders get wired [VERIFY with the user]) | 3476 | M | `LOCALIZATION.md` 13.2, 14 | Drive encoders are not wired (`PORT-MAP.md` 3.1 to 3.4) |
| 9 | AUTO yaw gate tighter than TeleOp; noise scaled by `(1 + speed)`; circular means | 971 | S | `LOCALIZATION.md` 7.4, 8.6 | |
| 10 | Area-based tag distance as a cross-check gate; per-tag trust column | 4481 | S | `LOCALIZATION.md` 8.6 | [VERIFY Limelight 3A getter] |
| 11 | Still-and-snap Limelight mode as a degraded mode and first lock | FTC 8393 | S | `LOCALIZATION.md` 8.10, 14 | |
| 12 | One-sided wall-sensor gate (short readings suspect) | FTC 16379 | S | `LOCALIZATION.md` 9.3 | |
| 13 | Closed-form impact-angle launch as the solver's seed and as a short-range test oracle | FTC 8393 | S | `SHOT-PHYSICS.md`, `TEST-PLAN.md` | JUnit: drag solver within a few percent at 0.5 m |
| 14 | Landing-distance calibration OpMode, inverted with the drag model | FTC 8393 | M | `SHOT-PHYSICS.md` calibration | Cross-check for the video method |
| 15 | Flywheel (and turret, hood) auto-tune OpMode with the Welch settle test | 3476 | M | `TEST-PLAN.md`, `CONFIG-GEN.md` | Tuning builds only |
| 16 | Battery `V_p` filter for `LOW_BATTERY` and the flywheel ceiling; drive current budget between shots | 6328 | M | `ARCHITECTURE.md` 7.2, `SHOT-PHYSICS.md` | Fit parameters from Queen Bee logs |
| 17 | Two-stage "prepare far, release near" auto-score gates with per-target tolerance tables | 6328 2025 | S | auto-score design | |
| 18 | Candidate-arc pickup scoring (6328's reward on a small grid) or 8393's ordering search | 6328, FTC 8393 | M | `AUTO-PLANNER.md` | Control Hub sized |
| 19 | Ball memory that forgets balls that should be visible but are not | 3476 | S | ball map, if used | |
| 20 | Damped flight-time iteration (relaxation 0.8) as a fallback if the solver oscillates | 3476 | S | `SHOT-PHYSICS.md` | |
| 21 | Ready-gate hysteresis (enter tight, leave loose) and a "why not firing" LED code | 1114 | S | fire gates, LEDs | |

Not recommended for Queen Bee: 971's 12-state HybridEkf (too much model for a Pinpoint robot that already fuses on
board); 6328's Sleipnir optimizer as is (no coprocessor); 3476's tip monitor (FTC robots are low and light; revisit
only if the HIVE mechanism raises the center of mass a lot).

---

## 6. What Kinetic could borrow

| # | Feature | From | Notes |
|---|---|---|---|
| 1 | A **vision rejection panel**: per-reason counters, last reason, accepted rate | 971, 1114 | Data is a small integer field per frame; practice-only publishing under R704 |
| 2 | **Loop tracer view**: stacked bar of per-section milliseconds | 6328 `LoggedTracer` | Pairs with Queen Bee's loop budget table |
| 3 | **Drift meter plot**: correction slope with the on/off thresholds drawn | 3476 | Feeds `LOCALIZATION.md` 13 |
| 4 | **Shot geometry overlay**: lead point, virtual goal iterations, and the allowed-speed cone from the 6328 speed cap | 6328, 3476 | 3476 logs every iteration's virtual goal; draw them as fading dots |
| 5 | **Battery card**: rested voltage estimate, `V_p`, and "current available before 7 V" | 6328 | An FTC battery-health view that is more than a voltage number |
| 6 | **Auto-tuner wizard**: phase, settle status (t statistic versus critical value), discovered gains, "save to config" | 3476 | Must write to the config generator, not to robot code |
| 7 | **Tunable numbers that vanish in competition mode** | 6328 | Matches Kinetic's competition mode rule |

---

## 7. Not found, or not public

| Team | What I found | Status |
|---|---|---|
| 1690 Orbit | No public robot code repository for 2024 to 2026; only old scouting tools and a path-finder project under [orbit-1690](https://github.com/orbit-1690) | [UNVERIFIED] that none exists elsewhere |
| 2056 OP Robotics | No team code repository found | [UNVERIFIED] |
| 1323 MadTown | [Team1323](https://github.com/Team1323) has code only through 2019 | Not current |
| 118 Robonauts | No robot code repository found | [UNVERIFIED] |
| 195 CyberKnights | [FRC195](https://github.com/FRC195) has only a dashboard test repo | Not robot code |
| FTC 2026 World Championship winning alliance (30030, 21087, 11228) and Inspire winner (17792), as listed on [FIRST's blog](https://www.firstinspires.org/community-blog/congratulations-to-our-decode-first-championship-teams) | No public code found by team number or name | [UNVERIFIED] |
| 6328 Darwin vision details on the Mac mini (`northstar/`, `idun/`) | Read only the robot side | Coprocessor pipeline not reviewed |
| 3476 `Godzilla-Systemcore` drive allocation (`SleipnirWrenchAllocator`, `StabilityAwareRequest`) | Seen in the file list, not read | Swerve-specific; low value for mecanum |

---

## 8. Sources

Every technique above links its file. The repositories and other pages used:

- 6328: https://github.com/Mechanical-Advantage/RobotCode2026Public (MIT),
  https://github.com/Mechanical-Advantage/RobotCode2025Public (MIT)
- 971: https://github.com/frc971/971-Robot-Code (Apache-2.0)
- 3476: https://github.com/FRC3476/FRC-2026-Public (BSD-3-Clause)
- 4481: https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public (mixed WPILib BSD and GPL-3.0 headers)
- 1114: https://github.com/Simbotics/2026-Simbot-Tim (MIT)
- FTC 8393: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1 (branch `states`)
- FTC 16379: https://github.com/KookyBotz/CenterStage (branch `master`)
- FTC 2026 Championship results: https://www.firstinspires.org/community-blog/congratulations-to-our-decode-first-championship-teams
- Team pages checked for 1690, 1323, 195: https://github.com/orbit-1690, https://github.com/Team1323,
  https://github.com/FRC195
