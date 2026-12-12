# Source notes: FRC 1678 Citrus Circuits, 2026 robot code ("Limestone")

Research for Queen Bee (FTC 2026-27) and the Kinetic dashboard. Read on 2026-12-11 from the public source on GitHub,
file by file, through the GitHub API (read only; nothing cloned, downloaded, built, or run). Every claim carries a link.
**[UNVERIFIED]** marks what I could not confirm from the code. **[ANALYSIS]** marks my own math or judgment.

This file adds to `docs/design/notes-practice-shooting.md`, `notes-practice-autos.md`, `notes-user-frc.md`, and
`LOCALIZATION.md`. Those already cover the user's template solver (five-pass virtual target, release latency, low-pass
acceleration), the named-reason vision gates, `OffsetFilter`, `TagSolver`, `DriftMeter`, the fire gate list, and 1678's
2022 flywheel design. Nothing here repeats them; where 1678 does the same thing, this file says so in one line and
points back.

| Item | Answer |
|---|---|
| Repo | https://github.com/frc1678/C2026-Public |
| Snapshot read | `main` at commit `0f403dd` ("import code for release", 2026-06-01). The public repo is **one commit**: a code dump after the season, so there is no history to mine. https://github.com/frc1678/C2026-Public/commit/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677 |
| Robot | "Limestone": swerve (CTRE Phoenix 6, Kraken motors), a fixed (non-turret) shooter with a hood, a four-motor flywheel, a "tunnel" roller, a feeder, an expandable hopper, an intake, a climber, one Limelight 4. README: https://github.com/frc1678/C2026-Public/blob/main/README.md |
| Game | FRC 2026 "REBUILT", inferred from the code: balls called FUEL, an alliance HUB at 72 in, ferry shots to the ground, a TRENCH to drive under, a BUMP to drive over, and timed "shifts" when a HUB is active. [UNVERIFIED against the game manual; I read only the code.] |
| Language and stack | Java 17, WPILib 2026 command framework, CTRE Phoenix 6 swerve, Choreo trajectories (ChoreoLib), PhotonVision only in sim, Elastic dashboard, Spotless formatter. https://github.com/frc1678/C2026-Public/tree/main/vendordeps |
| License | **No project license file.** The only license in the repo is `WPILib-License.md`, the BSD notice that every WPILib project template carries; the GitHub API reports `NOASSERTION`. Treat 1678's own code as "look, do not copy": borrow ideas, write our own code. One file, `LoggedTracer.java`, says in its header it is from FRC 6328 under MIT. https://github.com/frc1678/C2026-Public/blob/main/WPILib-License.md , https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/logging/LoggedTracer.java |
| Size | About 190 Java files; the biggest are `Superstructure.java` (45 KB), `LimelightHelpers.java` (58 KB, Limelight's own helper), `MotorIO.java` (25 KB), `DriveConstants.java` (25 KB). |

---

## 0. The short version

1. **The whole robot aims, not a turret.** Shoot-on-the-move is a **one-pass look-ahead**: predict where the robot
   will be after the ball's air time, aim the chassis from that point, and look up flywheel, hood, and tunnel speeds at
   that point's distance. No iteration, no physics model, no acceleration term in use (section 4.3).
2. **Air time is measured from video and fitted with a straight line** (least squares), not computed. The line in use
   was fitted to long ferry shots (6.4 to 10.2 m) and is extrapolated to hub range, where it gives about **half** the
   air time 1678 itself measured at the hub. So the "lead" is in effect a tuned number, not physics (section 4.2).
3. **The fire gate is short and strict:** heading within 1.3 deg (hub) or 4 deg (ferry), robot pitch and roll within
   5 deg, flywheel within 80 rpm (debounced), hood within 0.5 deg, and **robot speed at most 1.0 m/s for hub shots**.
   Feeding continues through 40 ms dropouts of "aligned" (a falling-edge debounce) so a volley does not stutter
   (section 4.7).
4. **Flywheel "overrun":** at the start of a volley the flywheel is commanded **16.7 % above** its target when the
   tunnel is pre-loaded, and the extra is ramped to zero over 0.25 s, so the first balls do not pull the wheel below
   speed (section 4.8). This is new relative to Queen Bee's design.
5. **The pose estimator is stock** (CTRE's swerve odometry plus WPILib-style vision fusion). The interesting part is
   **changing vision trust by phase**: normal std dev 0.3 m times the average tag distance, **0.1 m while aiming**
   (back to normal once feeding starts),
   and **0.02 m right after driving over the bump**, heading never taken from vision (section 5.2).
6. **Vision gating is thin:** one gate (robot not pitched over 5 deg, debounced 0.1 s). No jump gate, no stale or
   duplicate-frame check, no distance cap. Queen Bee's named-reason gates are already stronger (section 5.3).
7. **Autos detect collisions** by comparing actual speed with the trajectory's planned speed (below 45 % for 150 ms,
   in the midfield, more than 1 m from the end), then back off for 0.4 s and drive straight to the path's end pose
   (section 6.3). This is new relative to Queen Bee's design.
8. **Sensor-driven, not timer-driven, field moves:** drive over the bump until the IMU pitch says "going down", then
   until "flat", then until fresh vision and the hub's tags are seen (section 6.4).
9. **Hard-stop homing two ways:** an operator-triggered "force home" (push at 5 V until the mechanism stops, then set
   the encoder), and a passive rule that, every 1 s while disabled, snaps any encoder that reads past a hard stop back
   to the stop's value (section 8). The passive rule fits Queen Bee's "hard stops only, no homing move in INIT" rule.
10. **Logging is plain NetworkTables plus a WPILib data log** (no AdvantageKit, no replay). Good small tools: per-section
    loop timing, a garbage-collection counter every loop, every command's start and end logged, the robot loop wrapped
    so an exception is logged and the robot keeps running (section 9). Tests are thin (section 10).

---

## 1. File map

Paths are under `src/main/java/` unless noted. Link prefix: `https://github.com/frc1678/C2026-Public/blob/main/`.

| Area | File | What it does |
|---|---|---|
| Entry | [`frc/robot/Robot.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/Robot.java) | `TimedRobot` (20 ms). Builds the Choreo `AutoFactory`, logs every command start and end, raises thread priority around the scheduler, wraps the loop in try/catch, re-zeroes mechanisms against their stops while disabled, coasts the drive after auto (dashboard toggle). |
| Bindings | [`frc/robot/controlboard/ControlBoard.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/controlboard/ControlBoard.java) | One-driver layout; the operator pad is for trims, homing, and debug. Commented-out "bring-up", "jog", and "shot tuning" layouts kept in the same file. |
| Shooting brain | [`frc/robot/shooting/Shooting.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/Shooting.java) | The `ShootingState` enum (HUB plus six ferry targets), each bundling a target point, a heading controller, lookup tables, an air-time line, and a look-ahead offset. Runs the look-ahead every loop. |
| Target choice | [`shooting/targeting/Targeting.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/targeting/Targeting.java) | Picks the target from the robot's field zone, and freezes the choice while the feeder is firing. |
| Look-ahead | [`shooting/shootingplanner/MotionCompensatedShootingPlanner.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/shootingplanner/MotionCompensatedShootingPlanner.java) | Shoot-on-the-move math (section 4.3) and the "reject look-ahead" rules (4.4). |
| Aim drive | [`shooting/driveplanner/DynamicShootingPlanner.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/driveplanner/DynamicShootingPlanner.java), [`DynamicShootingPlannerConstants.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/driveplanner/DynamicShootingPlannerConstants.java) | Turns the look-ahead aim angle into a swerve request: driver keeps translation, the robot owns rotation (4.5). |
| Tables | [`shooting/regressions/ShooterVelocityRegressions.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/regressions/ShooterVelocityRegressions.java), [`DistanceToAirTimeRegressions.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/regressions/DistanceToAirTimeRegressions.java), [`trends/TrendLines.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/trends/TrendLines.java), [`lib/math/LinearLineCalculator.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/math/LinearLineCalculator.java) | Distance to flywheel rpm, hood angle, and tunnel rpm (interpolated tables); distance to air time (measured points and a least-squares line). |
| Fire gate | [`shooting/verification/ShotVerifier.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/verification/ShotVerifier.java), [`ShotVerifierConstants.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/verification/ShotVerifierConstants.java) | Heading and tilt checks; also an unused range check and an unused "is the shot blocked by the hub" line test. |
| Sequencing | [`frc/robot/subsystems/superstructure/Superstructure.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java), [`SuperstructureConstants.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/SuperstructureConstants.java) | A command factory: `shoot()`, `intake()`, `prefillBallTunnel()`, `contractHopper()`, force-home commands, auto-climb, auto-tuck near the trench. Holds the two ball-presence sensors. |
| Drive | [`subsystems/drive/Drive.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/Drive.java), [`DriveConstants.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/DriveConstants.java), [`TunerConstants.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/TunerConstants.java) | Filtered velocity and acceleration, look-ahead poses, tilt checks, the Choreo follower, the PID-to-pose law, the heading-lock law. |
| Vision | [`lib/bases/CameraSubsystem.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/bases/CameraSubsystem.java), [`lib/io/vision/limelight/AprilTagLimelightCameraIO.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/vision/limelight/AprilTagLimelightCameraIO.java), [`robot/subsystems/vision/CamerasConstants.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/vision/CamerasConstants.java), [`lib/util/vision/VisionEstimate.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/vision/VisionEstimate.java) | MegaTag2 pose from the Limelight, std devs scaled by tag distance, "pose stable" counter. |
| Autos | [`frc/robot/autos/AutoModeBase.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoModeBase.java), [`AutoHelpers.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoHelpers.java), [`AutoConstants.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoConstants.java), [`midline/LeftSweep.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/midline/LeftSweep.java), [`AutoModeSelector.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoModeSelector.java); paths in [`src/main/deploy/choreo/`](https://github.com/frc1678/C2026-Public/tree/main/src/main/deploy/choreo) | Collision detection and recovery, bump crossing, trajectory mirroring, event markers, the fire-and-contract step. 12 routines (left and right variants of 6). |
| Align | [`frc/robot/commands/PIDToPoseCommand.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/commands/PIDToPoseCommand.java), [`FollowSyncedPIDToPose.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/commands/FollowSyncedPIDToPose.java), [`lib/util/PidPathUtils.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/PidPathUtils.java) | Drive-to-pose with a "must stay in tolerance for N ms" finish, and a drive/superstructure handshake. |
| Motor layer | [`lib/io/MotorIO.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/MotorIO.java), [`lib/bases/MotorSubsystem.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/bases/MotorSubsystem.java), [`FlywheelMotorSubsystem.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/bases/FlywheelMotorSubsystem.java), [`ServoMotorSubsystem.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/bases/ServoMotorSubsystem.java) | A `Setpoint` object = control mode + target + "how to apply it"; base classes for flywheels and position mechanisms; live gain tuning only while disabled. |
| Sensors | [`lib/io/trigger/CANRangeSensorIO.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/trigger/CANRangeSensorIO.java), [`SensorIO.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/trigger/SensorIO.java) | Time-of-flight ball sensors as debounced booleans with a signal-strength gate. |
| Match clock | [`lib/rebuilt/ShiftUtil.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/rebuilt/ShiftUtil.java) | Which "shift" the match is in, whether our hub is active, and an internal timer kept in step with the field's clock. |
| Math | [`lib/math/KinematicHelpers.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/math/KinematicHelpers.java), [`ChassisAccelerations.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/math/ChassisAccelerations.java), [`lib/util/tracker/DerivativeTracker.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/tracker/DerivativeTracker.java), [`LinearFilterDerivativeTracker.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/tracker/LinearFilterDerivativeTracker.java), [`lib/util/controller/SynchronousPIDF.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/controller/SynchronousPIDF.java), [`lib/util/DelayedBoolean.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/DelayedBoolean.java) | Constant-velocity and constant-acceleration pose prediction, finite-difference acceleration, 1678's long-lived PIDF class, a rising-edge delay. |
| Logging | [`lib/logging/LogUtil.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/logging/LogUtil.java), [`LoggedTracer.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/logging/LoggedTracer.java), [`robot/Telemetry.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/Telemetry.java) | Struct publishers cached by key, error timestamps, GC statistics, section timing. |
| Battery | [`lib/io/battery/BatteryCheckerIO.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/battery/BatteryCheckerIO.java), [`robot/BatteryCheckerConstants.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/BatteryCheckerConstants.java) | Debounced low-battery warnings pushed as Elastic pop-ups and LED flicker. |
| LEDs | [`robot/subsystems/leds/LEDs.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/leds/LEDs.java) | Status from vision freshness, "pose stable", IMU connection, "allowed to shoot", intaking. |
| Sim | [`lib/sim/field/rebuilt/ShotVisualizer.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/sim/field/rebuilt/ShotVisualizer.java), [`Fuel.java`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/sim/field/rebuilt/Fuel.java), [`lib/sim/`](https://github.com/frc1678/C2026-Public/tree/main/src/main/java/frc/lib/sim), [`lib/mechviz/`](https://github.com/frc1678/C2026-Public/tree/main/src/main/java/frc/lib/mechviz) | Drag-free ball arcs, a simple ball sim, mechanism sims, a 3D mechanism visualizer for AdvantageScope-style viewers. |
| Tests and CI | [`src/test/java/`](https://github.com/frc1678/C2026-Public/tree/main/src/test/java), [`.github/workflows/`](https://github.com/frc1678/C2026-Public/tree/main/.github/workflows) | Five drive smoke tests; two test files fully commented out. CI runs `gradlew test`, `spotlessCheck`, and a build. |

---

## 2. Architecture in plain words

- **Singletons and commands.** Every subsystem is a `static final mInstance`; behavior is built from WPILib commands
  (`Commands.sequence`, `parallel`, `waitUntil`, `either`). There is a `Superstructure.State` enum (IDLE, OUTTAKE,
  SHOOT), but nothing drives off it; the real "state machine" is the set of running commands.
  [Superstructure.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java)
  - FTC map: Queen Bee's design already chose one explicit state machine with safe defaults (`notes-user-frc.md` 2.1),
    which is easier to log and test than a web of commands. Keep it. The lesson from 1678 is the *contents* of the
    sequences (below), not the command framework.
- **The `Setpoint` object.** A setpoint carries its control mode (voltage, velocity, Motion Magic, position, coast,
  neutral), its target in base units, and a small function that applies it to the motor layer. Commands pass
  setpoints around; "is the flywheel spun up?" checks that the active setpoint *is* a velocity mode before comparing.
  [MotorIO.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/MotorIO.java),
  [FlywheelMotorSubsystem.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/bases/FlywheelMotorSubsystem.java)
  - FTC map: a tiny `Setpoint` record (mode, value) for each `DcMotorEx` and servo makes "at target" checks honest:
    "at speed" must be false while the motor is in power mode. Cheap to add to Queen Bee's IO layer.
- **One IO layer, real or sim.** Each mechanism picks `MotorIOTalonFX` or `MotorIOTalonFXSim` at construction, and each
  sensor picks real or `SimulatedSensorIO`. It is an IO seam but **not** AdvantageKit-style: there is no inputs record
  and no replay. [ShooterConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/shooter/ShooterConstants.java),
  [SuperstructureConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/SuperstructureConstants.java)
  - Queen Bee's IO-plus-replay design (`notes-user-frc.md` 2.2) is stronger; nothing to change.
- **Robot variants by flag.** `RobotConstants.isEpsilon` and `isGamma` switch gains, gear ratios, and camera heights
  between the practice and competition robots in one code base; the AndyMark versus welded field is a flag too.
  [ShooterConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/shooter/ShooterConstants.java),
  [FieldLayout.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/FieldLayout.java)
  - FTC map: Queen Bee will have one robot, but the **field variant** idea matters: FTC fields vary by tile and wall
    tolerance. A `FieldVariant` value in the config (measured at each event) is worth having.
- **Live tuning only while disabled.** `MotorSubsystem` creates dashboard-tunable PID and feedforward numbers only when
  the robot boots disabled with tuning on, and pushes changed gains to the motor only while disabled.
  [MotorSubsystem.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/bases/MotorSubsystem.java)
  - Same rule as the user's template ("refuses ... changes while running", `notes-user-frc.md` rule 8). Confirms it.

---

## 3. Controls: one driver does everything

[ControlBoard.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/controlboard/ControlBoard.java)

- **Right trigger = "shoot":** it starts both the superstructure's `shoot()` and the drive's shoot-on-the-move heading
  lock at once. The driver keeps full translation; the robot owns rotation. Release = stop feeding and stow the hood.
  Holding the right bumper as a modifier turns the same trigger into a fixed "trench shot".
- **Left trigger = intake**, with a **jam alarm**: if the intake has not reached its deployed angle (within 3 deg)
  0.7 s after the trigger, the controller rumbles until it does.
- **Climb refuses politely:** if the robot is more than 3.5 m from the nearest climb spot, the driver gets a 1 s rumble
  instead of a drive. [Superstructure.java `climb`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java)
- **Operator pad:** flywheel trim up and down in 10 rpm steps, force-home buttons, climber and intake jogs, and two
  buttons that tell the robot whether we won auto (the field message decides hub shifts; the buttons override it).
- Three alternate layouts (bring-up, jog, shot tuning) live in the same file, switched by commenting one line.
- FTC map: Queen Bee already uses holds, not toggles (`notes-user-frc.md` 3.3). New and worth taking: **the jam
  rumble** (a deadline on "mechanism reached its target" while the button is held) and **the refuse-with-rumble** rule
  for any assist that would start far from its goal. Both are a few lines on gamepad1.

---

## 4. Shooting: targeting, look-ahead, aiming, gate, flywheel

### 4.1 Target chosen by field zone, frozen while firing

`Targeting.periodic()` sets `Shooting.state` from the robot's pose: inside the alliance zone, aim at the HUB;
otherwise pick a ferry target on the robot's side (left or right), and pick among three ferry targets ("alliance",
"far alliance", "neutral") by the robot's distance from the alliance wall, with cut lines 13 ft and 6.5 ft short of the
field length. It **skips the update while the feeder is at
firing voltage**, so the target cannot change mid-volley.
[Targeting.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/targeting/Targeting.java)

Each `ShootingState` bundles everything one target needs: the blue-side point (mirrored for red), its heading
controller, its three lookup tables, its air-time line, a look-ahead time offset, and a target height.
[Shooting.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/Shooting.java)
Every state sets that offset to **-0.5 s** (0.5 s negated, about L86 to L146), exposed by `getLookAheadTimeOffset()`
(about L199). Nothing reads it: `periodic()` takes the lead time from
[`ShootingSetpoints.getLookAheadTime`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/setpoints/ShootingSetpoints.java)
(about L21 to L26), which returns only the air time for the current distance, and
`MotionCompensatedShootingPlanner` does not call it either. So it is a dead knob (see 4.2).

- FTC map: Queen Bee's planner picks targets (POLLEN, NECTAR, FLOWER), but the **"freeze target while the feeder
  runs"** rule is a one-line guard worth adding to the shot solver so a target switch never lands mid-burst.

### 4.2 Air time from video, fitted with a line

1678 measured air time by filming shots: the source keeps the two frame times beside each point (for example a shot
logged as leaving at 36.845 s and landing at 38.32 s became the point 6.4 m, 1.475 s).
[TrendLines.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/trends/TrendLines.java),
[DistanceToAirTimeRegressions.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/regressions/DistanceToAirTimeRegressions.java)

`LinearLineCalculator.bestFit` is ordinary least squares:

```
slope     = (n * sum(x*y) - sum(x) * sum(y)) / (n * sum(x^2) - sum(x)^2)
intercept = mean(y) - slope * mean(x)
t_air(d)  = slope * d + intercept
```

[LinearLineCalculator.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/math/LinearLineCalculator.java)

**What is actually in use [ANALYSIS]:** the `HUB_TREND_LINE` has its hub-range points commented out; it is fitted only
to five ferry points from 6.4 to 10.2 m, which gives `t = 0.201 d + 0.106` s. At hub range that predicts 0.51 s at
2 m and 0.71 s at 3 m, while 1678's own hub table (`distanceToTimeHub`, not used by the look-ahead) records 1.05 s at
1.97 m and 1.24 s at 3.0 m. So the look-ahead leads the target by roughly half the true air time at the hub. Either
that was tuned on purpose (a smaller lead worked better on the field, for example because the ball does not keep all
of the robot's velocity) or it is an oversight; the code does not say. [UNVERIFIED which.] One clue leans toward
"on purpose": every `ShootingState` carries an unused look-ahead time offset of -0.5 s (4.1). A negative offset
would shorten the lead, so the team likely experimented with a shorter lead, then got a shorter one another way
(the ferry-only air-time line) and left the offset unwired [ANALYSIS].

- Lesson for Queen Bee: whatever the physics says, **give the lead a tune knob** (`LEAD_SCALE`, default 1.0, TUNE) and
  measure the right value with moving shots on the field. Queen Bee's RK4 solver computes air time from the ball
  model; the knob catches what the model misses (velocity transfer from the robot to the ball, hood contact time).
- The video method is good and cheap: a phone at 240 fps gives about 4 ms per frame. Queen Bee's shot-physics plan
  already uses slow-motion video for exit speed (`notes-practice-shooting.md`); log **air time** from the same clips
  and keep the frame numbers in the data file, as 1678 did in comments.

### 4.3 The look-ahead (shoot on the move)

Every loop, `Shooting.periodic()` feeds `MotionCompensatedShootingPlanner` with the **filtered** robot-relative
chassis velocity, the pose, the filtered acceleration, and the air time `t` (from the line above, using the
**current** distance to the target).
[Shooting.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/Shooting.java),
[MotionCompensatedShootingPlanner.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/shootingplanner/MotionCompensatedShootingPlanner.java)

The math that runs, with the release delay `FUEL_HOPPER_TO_EXIT_TIME` set to 0 (which turns off its extra terms):

```
look-ahead pose  L = P.exp( Twist(vx * t, vy * t, 0) )        // robot-frame velocity, no rotation
aim heading      = angle(target - L) + 180 deg                 // the shooter faces the robot's back
distance used    = |target - L|  -> flywheel rpm, hood deg, tunnel rpm from the tables
```

`exp` of a twist with zero rotation is a straight move of `(vx t, vy t)` in the robot's frame, so `L` is simply
"where the robot will be after the ball's air time if it keeps its velocity". Aiming from `L` is the same as aiming
from the robot at a virtual target `target - v t` (the user's template does this too, `notes-user-frc.md` 4.1). What
1678 does **not** do:

- **No iteration.** `t` comes from the current distance, not from `|target - L|`, so one pass, no convergence. Error
  [ANALYSIS]: driving straight at the hub at 1 m/s with `t` about 0.7 s moves the distance 0.7 m, which changes `t`
  by 0.2 x 0.7 = 0.14 s with their line: a 0.14 m lead error. Their 1.0 m/s cap on hub shots (4.7) keeps it small.
  The user's template iterates five times; keep that.
- **No acceleration in use.** The planner receives filtered acceleration, but with the release delay at 0 it never
  enters the math. A separate "phase-delayed pose" (constant-acceleration prediction 20 ms ahead) is computed and
  logged but not used. [Drive.java `getPhaseDelayedPose`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/Drive.java),
  [KinematicHelpers.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/math/KinematicHelpers.java)
- **No spin term.** The method that would add the shooter's tangential speed from robot rotation multiplies the
  shooter offset by `0.0`, so it is switched off. With a fixed shooter the robot barely turns while aligned, so it does
  not matter for them. Queen Bee's turret is off-center and the robot may turn while firing, so keep the template's
  `omega x r` term.

### 4.4 When to ignore the look-ahead

`updateRejectLookAhead()` falls back to the plain current pose when either holds:
[MotionCompensatedShootingPlanner.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/shootingplanner/MotionCompensatedShootingPlanner.java),
[DriveConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/DriveConstants.java)

| Rule | Numbers | Why |
|---|---|---|
| Static shot | speed under 0.09 m/s | Velocity noise at rest would wobble the aim point. |
| Big turn in progress | yaw rate at least 300 deg/s **and** heading error over 50 deg (tunable) | Mid-spin the prediction is not meaningful; aim at the real target first, then lead once nearly aligned. |

- FTC map: both are good, cheap guards for Queen Bee's solver. The "static" dead zone should be scaled to Pinpoint's
  velocity noise [MEASURE: log Pinpoint velocity at rest; set the dead zone at about 3 sigma].

### 4.5 Heading lock: profiled PID with a fading feedforward

While shooting, the driver's stick sets translation (times a speed coefficient, 1.0 in use) and the robot's
rotation rate is: [DriveConstants.java `getHeadingLockRequestUpdaterWithProfile`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/DriveConstants.java),
[DynamicShootingPlannerConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/driveplanner/DynamicShootingPlannerConstants.java)

```
profile        : trapezoid in heading, max about 11.0 to 11.35 rad/s by robot (11.35 on epsilon, about 11.016
                 otherwise), max 50 rad/s^2 (40 on gamma)
feedback       : kP = 5.0 (5.5 on the other robot) on (profile setpoint - heading), wrapped to +/- pi
progress       = |setpoint - start heading| / |goal - start heading|
scale          = max(0, 1 - progress / (FF_SCALE_PERCENT / 100))          // 100 % in use -> 1 - progress
omega          = feedback + FF * profile_velocity * scale       // FF = 1.0 on epsilon, 0.8 otherwise (tunable)
```

The profile's velocity is fed forward at the start of the turn (fast response), and the feedforward fades to zero as
the profile reaches the goal (no overshoot from a feedforward that is still pushing at the end). The controller is
reset to the current heading **and the current yaw rate** when shooting starts, so the profile begins from the real
motion. Tolerance 0.5 deg.

- FTC map: this is the **turret** controller's job on Queen Bee, not the chassis. The fade idea carries over directly:
  Queen Bee's turret PIDF (on the Through Bore, two Super Speed servos) can feed forward the profile velocity
  (plus the chassis turn-rate feedforward already planned) and fade the profile part near the goal. It is a TUNE knob
  (`TURRET_FF_FADE`), default off until tested.

### 4.6 Lookup tables (no physics)

Three interpolated tables per target (WPILib `InterpolatingDoubleTreeMap`): distance to flywheel rpm, hood degrees,
and tunnel rpm. Each table has sentinel rows at `Double.MIN_VALUE` and `Double.MAX_VALUE` that repeat the end values,
so the lookup **holds** at the ends rather than extrapolating.
[ShooterVelocityRegressions.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/regressions/ShooterVelocityRegressions.java)

| Target | Range in table | Flywheel | Hood |
|---|---|---|---|
| HUB | 1.70 to 4.75 m (10 rows) | 1855 to 2365 rpm | 17.5 to 26.5 deg |
| Neutral and alliance ferry | 4.98 to 10.06 m (8 rows) | 1800 to 2550 rpm | 52.5 down to 43.5 deg |
| Far alliance ferry | 12.46 to 13.13 m (2 rows) | 3150 to 3500 rpm | 45 deg fixed |

The "tunnel" roller (the stage before the flywheel) has its own speed per distance: about 75 to 92 % of the
flywheel's for hub and ferry shots, and about 40 % for the far ferry shot.

- Note: holding the end row silently is exactly the trap the user's template guards with `withinTableRange`
  (`notes-user-frc.md` 4.1). 1678 had an `isInRange` check written, but it is never called
  ([ShotVerifier.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/verification/ShotVerifier.java)).
  Queen Bee's "inside the validated envelope" gate stays.
- The separate **tunnel speed per distance** is worth noting: a pre-accelerator stage whose speed scales with the shot
  sets how hard the ball enters the flywheel. If Queen Bee's indexer feeds into the flywheel with a roller, its speed
  per shot is a solver output too, not a constant [ANALYSIS].

### 4.7 The fire gate and the feed loop

`Superstructure.shoot()` waits until all of these are true, then feeds:
[Superstructure.java `shoot`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java),
[ShotVerifier.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/verification/ShotVerifier.java),
[ShotVerifierConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/verification/ShotVerifierConstants.java),
[SuperstructureConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/SuperstructureConstants.java),
[Shooter.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/shooter/Shooter.java),
[HoodConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/hood/HoodConstants.java)

| Condition | Hub (TeleOp) | Ferry, or any shot in auto |
|---|---|---|
| Heading to the look-ahead aim angle | within 1.3 deg | within 4.0 deg (ferry); 1.3 deg (hub in auto) |
| Robot not tilted (IMU pitch and roll) | within 5 deg; **fails open** (counts as level) if the IMU is disconnected or reads NaN | not checked |
| Flywheel at speed | within 80 rpm of the setpoint, and the setpoint is a velocity mode | within 150 rpm |
| Hood at angle | within 0.5 deg | same |
| Robot speed | at most **1.0 m/s** | no limit |
| Auto only | a helper fires after **0.45 s** even if not aligned, but no auto routine calls it (see below) | same |

Once firing, the hopper and feeder run only while "shot verified" holds through a **40 ms falling-edge debounce**
(true at once, false only after 40 ms of false), so a short wobble in the heading does not stop the stream. The far
ferry shot skips the check and feeds slowly with a 5 V cap on the tunnel. Before firing, the feeder runs **slowly
backward**, so no ball touches the flywheel early.
[FeederRollersConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/feederrollers/FeederRollersConstants.java)

Written but unused: a "shot blocked" test that checks whether the line from robot to target crosses any edge of the
hub's footprint (four segment-segment intersections per hub).

- Compared with Queen Bee's gate list (`notes-user-frc.md` 4.2), what is **new**: the **tilt condition** (Queen Bee
  reads the hub IMU's pitch and roll for the tip check already, `LOCALIZATION.md` 2; add "level within 5 deg" to the
  gate, but fail **closed** with a named reason, not open); the **falling-edge debounce on the feed** (keep feeding
  through 40 ms dropouts; Queen Bee's gate refuses to *start* a shot, but a burst should not stutter); the **"auto
  fires after 0.45 s anyway"** idea (an auto-only timeout so a slightly-off aim does not waste the period; Queen Bee
  should log it as `FIRED_ON_TIMEOUT` and decide by data whether to enable it); and the **reverse-before-feed** habit.
- About that timeout: `shootWithTimeout()` and `AutoHelpers.waitForAutoAlignedOrTimeout()` implement it, but every
  auto routine I read uses `AutoHelpers.fireCommand()`, which calls `shoot()` (no 0.45 s rule) bounded only by an
  overall 3 s (6 s in the single-sweep auto) fire timeout. So it was built and then left out. [ANALYSIS from
  [AutoHelpers.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoHelpers.java),
  [LeftSweep.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/midline/LeftSweep.java),
  [LeftSingleSweep.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/midline/single/LeftSingleSweep.java)]
- The shot-blocked line test is cheap and fits FTC well: Queen Bee could check the shot line against the other
  alliance's robots' last known boxes [UNVERIFIED whether Queen Bee tracks other robots] or against field structures.

### 4.8 Flywheel "overrun" for the first balls

At the start of `shoot()`, the flywheel target is raised by an overrun percent, and each loop the overrun is cut by
`overrun / volleyDuration * 0.02`, a straight ramp to zero over the volley time:
[Superstructure.java `shoot`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java),
[SuperstructureConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/SuperstructureConstants.java)

| Constant | Value |
|---|---|
| Overrun when the tunnel is pre-loaded | 16.7 % |
| Overrun otherwise | 0 % (a comment shows 6.5 % was tried) |
| Ramp time (`FIRST_VOLLEY_FORCED_TIME`) | 0.25 s |
| Operator overrun jog | 2 % per press, but only in the `shotTuningControls()` layout ([ControlBoard.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/controlboard/ControlBoard.java) about L343 to L347), whose call is commented out (about L61); in the live layout the operator trims only the flywheel speed, 10 rpm per press (`trimUp` / `trimDown` in Superstructure.java, about L746 to L752) |
| Between shots | the flywheel idles at 2100 rpm ("SLOW") instead of stopping |

Why: a pre-loaded tunnel sends several balls back to back; each takes energy from the wheel. Storing extra speed
first means the average speed over the burst is closer to the target. [ANALYSIS] The energy per ball is
`dE = I * w * dw`; spinning `p` % faster stores about `2p` % more energy (E grows with the square of speed).

The flywheel itself: four Kraken X60, about 0.0167 kg m^2 (sim value), kV set from the motor's free speed times 0.955,
kS 0.19 V, kP 0.5, velocity filter 0.1 s, **reverse voltage capped at 0** so the controller never brakes the wheel (it
coasts down). [ShooterConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/shooter/ShooterConstants.java)

- FTC map: FTC flywheels have far less stored energy than four Krakens, so the speed drop per ball is larger and the
  overrun matters **more**. On Queen Bee: if the indexer can release balls back to back, command `target * (1 + p)` at
  burst start and ramp `p` to 0 over the burst (`BURST_OVERRUN_PCT`, `BURST_RAMP_S`, both TUNE), logged. Never let
  the flywheel motors brake (no negative power in the flywheel velocity loop), as 1678 does. Idle at a "ready" speed
  between shots when the battery allows.
- Interaction with the fire gate: the overrun raises the setpoint, so "at speed" must compare against the **base**
  target, not the boosted one, or the gate waits for the boost. 1678 compares against the solver's setpoint, not the
  boosted command (the overrun lives only in the motor command).

### 4.9 The hood ducks under the trench, even mid-shot

While shooting, a repeating command puts the hood at STOW whenever the pose is inside the trench, and back to the
solver's angle when out. Separately, `updateIsNearingTrench()` flags when the robot's pose **0.1 s ahead** is within
1.5 m of the nearest trench and the velocity points toward it (dot product above 0), debounced 10 ms.
[Superstructure.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java)

- FTC map: Queen Bee's turret rides a lift; any low field structure the robot drives under is the same case. The rule
  "geometry clamps run every loop, even during a shot, and use a look-ahead pose" matches the user's clearance map
  (`notes-user-frc.md` 5). New: **use the pose 0.1 s ahead** and the velocity's direction, so the duck starts before
  the robot arrives.

---

## 5. State estimation and sensor filtering

### 5.1 The estimator is stock

Pose comes from CTRE's Phoenix 6 swerve drivetrain (odometry on its own high-priority thread, priority set to 31) with
vision added through `addVisionMeasurement(pose, timestamp, stdDevs)`. The drivetrain is built with the default
constructor, so the odometry std devs are CTRE's defaults. [UNVERIFIED: CTRE documents 0.1 m, 0.1 m, 0.1 rad.]
[Drive.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/Drive.java),
[TunerConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/TunerConstants.java),
[GeneratedDrivetrain.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/GeneratedDrivetrain.java)

The fusion math is WPILib's `PoseEstimator` (CTRE's Java drivetrain uses the same method [UNVERIFIED internals]): a
steady-state Kalman-style gain per axis, applied to the difference between the vision pose and the odometry pose **at
the frame's timestamp** (a 1.5 s pose history), then the correction is carried forward.

```
q = odometry std dev^2,  r = vision std dev^2   (per axis: x, y, heading)
K = q / (q + sqrt(q * r))                       (0 when q = 0)
correction = K * (vision pose - odometry pose at the frame time)
```

Source: https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/estimator/PoseEstimator.java
(the gain is set in `setVisionMeasurementStdDevs`; the buffer is `kBufferDuration = 1.5`).

### 5.2 Vision trust changes with the phase of play

Std devs are `base * average tag distance (m)` for x and y; heading gets about 1e11 (never trusted).
[CameraSubsystem.java `applyVisionEstimate`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/bases/CameraSubsystem.java),
[CamerasConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/vision/CamerasConstants.java),
[AutoConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoConstants.java)

| Phase | Base (m per m of tag distance) | Gain K at 1 m | at 2 m | at 3 m |
|---|---|---|---|---|
| Normal (`DEFAULT_STD_DEVIATION`) | 0.3 | 0.25 | 0.14 | 0.10 |
| While `shoot()` waits for the gate, that is, while aiming (`ALIGN_STD_DEVATION`); back to normal once feeding starts | 0.1 | 0.50 | 0.33 | 0.25 |
| After the bump in auto (`BUMP_STD_DEVS`), until the next `shoot()` starts | 0.02 | 0.83 | 0.71 | 0.63 |

Gains are [ANALYSIS], computed with the formula above and q = 0.1^2 (the assumed odometry default). Note the model is
**linear** in distance (`0.3 d`), while the user's template uses `1 + d^2/30` (`notes-user-frc.md` 7); at FTC ranges
(0.5 to 3 m) the two shapes differ little, but linear trusts very close tags much more.

Why tighten while aiming: a hub shot within 1.3 deg needs a pose that tracks the tags closely, so 1678 lets vision pull
harder while the robot turns to aim, and restores the default the moment the gate opens and feeding starts (and again
in `finallyDo`), so the pose does not jump during the burst. Why tighten after the bump: the
wheels slip going over it, so odometry is known to be wrong, and the next good frames should re-anchor the pose fast.

- [ANALYSIS] The principled version of "odometry just went bad" is to **raise the filter's own uncertainty** (add
  process noise to P) instead of lowering the camera's std dev: then the next frames pull hard because P is big, and
  the pull fades on its own as P shrinks. Queen Bee's `OffsetFilter` already grows P with distance driven and angle
  turned (`LOCALIZATION.md` 1, item 2). Add an explicit `inflate(reason, sigmaXY, sigmaH)` call for known disturbances:
  a detected collision (section 6.3), a wheel-slip event, a stall against a field element. That is 1678's bump trick
  done the Kalman way.
- The "trust vision more while aiming" idea needs care on Queen Bee: the turret camera and shooter share the turret, so
  a zero error cancels in the aim (`LOCALIZATION.md` 1, item 4). Do not lower the tag R in shooting mode by default;
  log innovations in shooting mode first and decide from data. [ANALYSIS]

### 5.3 Vision gates (thin) and what they skip

`updateLocalization()` fuses camera estimates only when `Drive.pitchStable()` (pitch under 5 deg, debounced 0.1 s).
`AprilTagLimelightCameraIO` rejects null results, results with x **or** y exactly 0, and tag count under 1; it pushes the
robot yaw to the Limelight every loop for MegaTag2 (yaw rate passed as 0).
[CameraSubsystem.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/bases/CameraSubsystem.java),
[AprilTagLimelightCameraIO.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/vision/limelight/AprilTagLimelightCameraIO.java),
[Drive.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/Drive.java)

Missing, from what I could read [ANALYSIS]: no pose-jump gate, no maximum tag distance, no ambiguity check, no
rotation-rate gate, and **no check that a frame is new**: each loop fetches the latest Limelight result and adds it
again, so when the camera runs slower than the 50 Hz loop the same frame is fused more than once (each repeat shrinks
the residual by another factor `1 - K`). Queen Bee's design (named reasons, fused once by timestamp, oldest first,
`notes-user-frc.md` 7) already covers this; this is a confirmation that even a Championship Division winner's code base can get away
without it on a stable swerve, not a reason to drop it on Queen Bee.

The **"pose stable" counter**: each new estimate within 20 cm of the fused pose adds 1, any other resets to 0; 100 in
a row lights the LEDs "pose stable". [CamerasConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/vision/CamerasConstants.java),
[LEDs.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/leds/LEDs.java)

- FTC map: a cheap **driver-facing confidence light** for Queen Bee. Queen Bee already has innovation statistics in
  `DriftMeter`; expose a single "pose trusted" boolean (N agreeing fixes in a row within X mm, both TUNE) to the LEDs
  (if any) and to Kinetic's header, so the drive team sees it before pressing auto-score.

### 5.4 Velocity and acceleration filtering

`Drive.periodic()` runs, every loop: [Drive.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/Drive.java),
[LinearFilterDerivativeTracker.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/tracker/LinearFilterDerivativeTracker.java),
[DerivativeTracker.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/tracker/DerivativeTracker.java)

```
v_filt = 5-sample moving average of (vx, vy, omega)             // used by the look-ahead and heading lock
a_filt = (MA5(v)_now - MA5(v)_previous) / 0.02                   // finite difference of the averaged velocity
a_raw  = (v_now - v_previous) / 0.02                             // also kept, unfiltered
```

A 5-tap moving average at 20 ms delays the signal by 2 samples (40 ms) [ANALYSIS: group delay of an N-tap moving
average is (N-1)/2 samples]. The derivative uses a **fixed** 0.02 s, not the measured loop time.

There is also an IMU acceleration with the lever arm removed (`a_measured - alpha * r - omega^2 * r`, per axis), but
nothing calls it, and its tangential term is not the true cross product [ANALYSIS: the tangential acceleration at
offset r is `alpha x r`, which swaps and negates the components].

- FTC map: Pinpoint reports velocity directly (no need to differentiate pose). Two lessons: (1) a moving average adds
  delay that grows with the window; at Queen Bee's variable loop (5 to 30 ms), filter **by time**, not by sample
  count, and use the **measured** dt for any derivative, never a fixed 0.02; (2) the delay matters for the
  look-ahead, because a 40 ms-old velocity aims 40 ms behind the robot. Queen Bee's solver already uses a one-pole
  low-pass on acceleration (`notes-user-frc.md` 4.1); keep velocity lightly filtered (time constant TUNE, about 20 to
  40 ms) and log raw beside filtered.

### 5.5 Tilt as a sensor

1678 reads the IMU's pitch and roll for three jobs: the fire gate (level within 5 deg), the vision gate (pitch under
5 deg, debounced 0.1 s), and the bump-crossing state (section 6.4). They rotate the IMU attitude into the field frame
by removing the robot's yaw before reading "field-aligned pitch".
[ShotVerifier.java `isTilted`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/verification/ShotVerifier.java),
[Drive.java `getFieldAlignedPigeonAngle`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/Drive.java)

- FTC map: the Control Hub's IMU gives pitch and roll; Queen Bee reads it every 25th loop (`LOCALIZATION.md`
  `ImuInputs`). A robot riding up on a ball or another robot tilts the turret camera and the shot. Add `TILTED` as a
  named reject reason for tag frames and as a fire-gate condition (threshold TUNE, start at 4 deg), and read the IMU
  more often while it is tilted.

---

## 6. Auto-driving and autos

### 6.1 Trajectory following (Choreo)

The follower adds feedback to the trajectory's own velocities:
[DriveConstants.java `getChoreoPathRequestUpdater`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/DriveConstants.java)

```
e      = current position - sample position                      (vector)
if |e| > 0.5 in:  v_fb = (e / |e|) * PID(|e|)                    (kP 6.0, capped at max speed; PID of +|e| is negative)
v_cmd  = sample (vx, vy) + v_fb
w_cmd  = sample omega + clamp(PID_theta(heading), max turn rate) (kP 4.0, wrapped)
```

Feedback on the **error's length along its own direction** (one PID on distance, not two PIDs on x and y) means the
gain is the same in every direction and the correction always points straight at the path. Inside 0.5 in the
translation feedback is off (no buzz at rest).

- FTC map: Pedro Pathing has its own translational, heading, and drive PIDFs; nothing to replace. The "deadband on the
  error vector" and "one PID on the distance" ideas apply to Queen Bee's own short assists (park, dock, re-anchor
  pushes) that run outside Pedro.

### 6.2 Drive to a pose, with a settle time and a handshake

`PIDToPoseCommand` uses the same vector law (translation PID 3.5, 0.1, 0.2 with I-zone 0.1 m; heading 3.2 in
rotations), and finishes only when the robot has stayed inside the tolerance (default 4 cm and 0.8 deg) for a delay
(40 ms for aligns): `DelayedBoolean` turns true only after its input has been true for longer than the delay.
`FollowSyncedPIDToPose` adds a two-flag handshake: the drive sets `driveReady` each loop, and the command ends only
when the superstructure sets `superstructureDone`, so the drive keeps holding its pose until the mechanism has
finished. [PIDToPoseCommand.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/commands/PIDToPoseCommand.java),
[FollowSyncedPIDToPose.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/commands/FollowSyncedPIDToPose.java),
[DelayedBoolean.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/DelayedBoolean.java)

Auto-climb uses it: choose the nearest of three climb spots, drive to a "safety" pose offset from it, then to the climb
pose with per-axis tolerances, then crab sideways into the tower at a fixed speed while the climber pulls after 0.25 s.
[Superstructure.java `climb`, `goToSafety`, `goToClimb`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java)

- FTC map: Queen Bee's FLOWER dock and park are this case. Take (1) "in tolerance **for** N ms" as the finish rule
  (Queen Bee's "at target = close and slow" is similar; the time window is a cheap extra), (2) the safety-pose-then-
  final-pose approach for any contact move, and (3) the drive-holds-until-mechanism-done handshake for dock plus
  lift moves. Note: the vector law divides by `|e|`, which is NaN at exactly zero error; guard it.

### 6.3 Collision detection and recovery in auto

`cmdWithCollisonAvoidance` races the trajectory against a collision check:
[AutoModeBase.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoModeBase.java),
[AutoConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoConstants.java)

```
expected speed = |(vx, vy)| of the trajectory sample at the time since the path started
collision      = (actual speed / expected speed <= 0.45)
                 and inside the midfield window (x from 5.6 to 11.0 m)
                 and at least 1.0 m from the path's final pose
                 for 0.15 s (rising-edge debounce)
on collision   : drive straight at 3 m/s for 0.4 s (away, by alliance sign),
                 then drive to the path's final pose (0.25 m, 4 deg tolerance)
```

A dashboard flag can fake a crash to test the recovery.

- FTC map: **high value for Queen Bee.** FTC autos collide often (shared field, small robots). With Pedro, compare
  Pinpoint speed with the path's target velocity at the current path progress; flag `PATH_BLOCKED` after 150 ms
  under 45 % (both TUNE), only away from the path's start and end and away from known contact moves. Recovery should
  hand the decision to the AUTO planner (re-plan or skip the task) rather than a fixed back-off. Do not inflate the
  `OffsetFilter` on every hit: Pinpoint's unpowered pods do not slip with the drive wheels, so inflate only when the
  Pinpoint `BUMP` or tilt detector fires (`topic-auto-driving.md` 10.1). Keep the "fake a crash" switch for
  the desktop sim and the practice field.

### 6.4 Crossing the bump by sensor, not by timer

`driveOverBump`: drive forward at 3 m/s with a heading hold until the field-aligned pitch reaches -10 deg (nose down,
past the top), keep going until pitch is within +/-5 deg (flat), then set vision std devs to the bump value, turn
toward the hub for 0.2 s, and wait for a vision update younger than two loops. The whole thing ends as soon as any of
the hub's front tags (IDs 9, 10, 25, 26) is in view, with a 3 s timeout.
[AutoModeBase.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoModeBase.java)

- FTC map: no bump in FTC as a rule, but the **pattern** is "each phase of a contact move ends on a sensor event, with
  an overall timeout". Queen Bee's contact re-anchors (GARDEN corner, LOADING ZONE wall, FLOWER dock, `LOCALIZATION.md`
  1, item 6) already end on a stall; add the 1678 tail: after the contact, **wait for a fresh fix** (tag or wall) before
  the next long move, bounded by a timeout.

### 6.5 Small auto tools

- **Mirror, do not redraw.** Left autos are built once; right ones are mirrored across the field's long axis: y becomes
  width minus y, heading, vy, omega, ay, and alpha flip sign, and the module force arrays swap left and right.
  [AutoModeBase.java `mirrorSwerveSampleAcrossY`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoModeBase.java).
  FTC map: Pedro paths can be mirrored the same way; one source of truth per auto.
- **Event markers** in the path start intake, spin-up (1900 rpm, 19.5 deg), and hopper expansion at the right place.
  [AutoHelpers.java `bindEventMarkers`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoHelpers.java)
- **Fire step:** shoot-on-the-move plus `shoot()`, and once spun up, wait 0.75 s and then squeeze the hopper (the
  intake folds to 80, 25, 80, then 50 deg, then back to deployed) to push the last balls toward the tunnel; a hard
  timeout of 3 s (6 s and a 1.75 s wait in the single-sweep-and-climb auto).
  [AutoHelpers.java `fireCommand`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoHelpers.java),
  [Superstructure.java `contractHopper`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java).
  FTC map: a timed "agitate" pulse late in a burst clears the last ball; Queen Bee's shovel or indexer could do the same.
- **Start pose reset button:** while disabled, a driver button sets the pose to the selected auto's start pose.
  [Robot.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/Robot.java)
- **Coast after auto** (dashboard toggle) so the robot can be pushed if needed.

---

## 7. TeleOp automation beyond aiming

- **Ball-presence sensors decide the indexer.** Two time-of-flight sensors (CTRE CANrange): one in the hopper (ball
  within 0.3 m, debounced 0.75 s) and one in the tunnel (within 0.6 m, debounced 0.06 s). A reading counts only if
  the signal strength is at least 2500 **and** the distance is under the limit. Intake runs; when the hopper sensor
  sees balls and the tunnel is empty, `prefillBallTunnel` runs the tunnel and feeder slowly until the tunnel sensor
  trips (the comment says this fits 8 to 10 more balls).
  [SuperstructureConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/SuperstructureConstants.java),
  [CANRangeSensorIO.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/trigger/CANRangeSensorIO.java),
  [Superstructure.java `intake`, `prefillBallTunnel`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java)
  - FTC map: no CAN. Use a REV 2m distance sensor (I2C, slow reads, about a few ms each [VERIFY on the hub]) or a
    beam break on a digital port for "ball staged". The **two-part validity test** (signal quality and range) maps to
    "range in band and not a max-range or zero reading". **Different debounce per sensor** by job: long for "hopper
    has balls" (0.75 s; a ball bouncing past is not a load), short for "ball at the flywheel" (60 ms).
- **Graceful sensor failure.** The sensor's config is retried up to 5 times; if it still fails, the code logs an error
  and swaps in a fake sensor that always reads false, so the robot still runs (prefill just never triggers).
  - FTC map: the same for every I2C device on Queen Bee: retry init, then fall back to a "missing" IO with a named
    alert, never a crash (the user's rule 9, "failures name themselves and the robot still starts").
- **Match clock with drift repair.** `ShiftUtil` runs its own teleop timer and, when the field clock is attached and the
  two differ by 2 s or more, shifts its offset to match; it publishes which shift it is, time left, and whether our hub
  is active (colors for the dashboard), plus both raw clocks for debugging.
  [ShiftUtil.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/rebuilt/ShiftUtil.java)
  - FTC map: FTC has no field clock in robot code; the OpMode timer is the clock. Kinetic should show the match phase
    (auto, transition, teleop, endgame) and time left, and Queen Bee's planner should read one shared match clock
    (start of AUTO and START of TeleOp) so endgame decisions are timed consistently.
- **LED language.** Vision fresh within 0.5 s, pose stable, IMU disconnected, "allowed to shoot" versus "not allowed"
  while the trigger is held, intaking. [LEDs.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/leds/LEDs.java)
  - FTC map: if Queen Bee carries an LED strip (goBILDA or REV Blinkin on a servo port), the most useful single light is
    the fire gate: green only when every gate condition holds. Otherwise show it on gamepad rumble or in Kinetic.

---

## 8. Mechanism homing against hard stops

Two mechanisms, both relevant to Queen Bee's "hard stops only" rule:
[Superstructure.java `hoodForceHomeCommand`, `intakeForceHomeCommand`, `climbForceHomeCommand`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java),
[Robot.java `disabledPeriodic`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/Robot.java)

1. **Force home (operator button, works while disabled too):** apply a fixed 5 V toward the stop until speed is under
   a floor (hood 2 deg/s, intake 5 deg/s, climber 3 in/s) **and** the motor is in voltage mode, debounced; then go
   neutral and set the encoder to the stop's known angle. (All three share one 5 s debounce constant named for the
   intake; that looks like a copy, since 5 s is long for a hood.)
2. **Passive clamp while disabled:** every 50 loops (1 s), if the intake reads past its stowed stop it is set to the
   stowed angle; past its deployed stop, to the deployed angle; the hood below its minimum, to the minimum; the climber
   below its stow, to the stow. Mechanisms are put in coast when disabled, so gravity or a hand pushes them onto a stop.

- FTC map: Queen Bee's turret has no homing move in INIT (rules G304 and R103, `notes-user-frc.md` 4.3); the drive
  team sets it on the ZERO stop by hand. 1678's **passive clamp** is legal in INIT because nothing moves: if the turret
  encoder ever reads past a hard stop while disabled, snap it to that stop and log `ZERO_CLAMPED` with the size of the
  jump. For the lift and hood (Axon with feedback), a **force home after START** (low power into the stop until speed
  is near zero for a short time, then set zero) is the in-match recovery when `LiftMachine` is ZERO_UNKNOWN
  (`ARCHITECTURE.md` 7.3). Use a short debounce (about 0.2 s, TUNE) and a current or time cap.

---

## 9. Logging, telemetry, and runtime health

- **No AdvantageKit.** Values go to NetworkTables (SmartDashboard and struct topics) and a WPILib data log on a USB
  stick (`/U/logs`). There is no deterministic replay. [Robot.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/Robot.java),
  [LogUtil.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/logging/LogUtil.java)
- **Struct publishers cached by key** so logging a `Pose2d` each loop does not create a new publisher each time.
- **Every command's start and end** is logged through the scheduler's callbacks (a per-instance flag and a per-name
  "running" flag). FTC map: Kinetic could show "active actions" for Queen Bee's state machine the same way (each state
  entry and exit as an event), which answers "what was the robot doing when it missed?"
- **Section timing:** `LoggedTracer` (from 6328) records milliseconds since the last mark; the main loop times the
  scheduler. **GC counter:** every loop logs whether garbage collection ran and for how many ms
  (`GcStatsCollector`, using the JVM's GC beans). JVM flags: fixed heap (min = max), serial GC, pre-touched memory.
  [build.gradle](https://github.com/frc1678/C2026-Public/blob/main/build.gradle)
  - FTC map: GC pauses on the Control Hub's Android runtime are a known loop-time spike source
    (`notes-practice-autos.md`, "Garbage"). Kinetic can log GC count and time per loop with Android's
    `Debug.getRuntimeStat("art.gc.gc-count")` and `"art.gc.gc-time"` [VERIFY these keys on the Control Hub's Android
    version], and mark loops where GC ran on the loop-time graph. That turns Queen Bee's zero-allocation goal into
    something measured.
- **The robot loop never dies:** `robotPeriodic` runs inside try/catch; an exception's message and time are published
  and the next loop runs. FTC map: same for Queen Bee's OpMode loop, with the exception counted and shown in Kinetic,
  and with actuators set to their safe defaults on the loop that threw. [ANALYSIS: catching all exceptions can hide a
  bug; pair it with a loud alert.]
- **Battery checker:** warning under 12.3 V for 5 s, emergency under 12.0 V for 2 s, as Elastic pop-ups (the emergency
  one never auto-closes). Note: the constructor calls `disable()`, which toggles, so it starts disabled
  [ANALYSIS from the code; I could not see whether it is re-enabled elsewhere].
  [BatteryCheckerIO.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/battery/BatteryCheckerIO.java),
  [BatteryCheckerConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/BatteryCheckerConstants.java)
  - FTC map: a pre-match "swap the battery" pop-up in Kinetic from the hub's battery voltage under a light load, with
    the thresholds set for a 12 V FTC pack (TUNE).
- **PowerSlice:** the README describes a separate tool that reads `.wpilog` files and reports power use per mechanism;
  it is distributed as a download, not in this repo, so I did not read it. [UNVERIFIED]
  [README.md](https://github.com/frc1678/C2026-Public/blob/main/README.md)
  - FTC map: Kinetic can compute per-motor energy (V x I over time) from the hub's motor currents in its own logs,
    which helps choose gear ratios and spot a dragging mechanism.

---

## 10. Simulation and tests

- **Inverse ballistics from a measured air time** (drag-free), used to draw the predicted arc in sim:
  given horizontal distance `dx`, height gain `dz`, and air time `t`,
  `vx = dx / t`, `vz = (dz + g t^2 / 2) / t`, launch speed `= hypot(vx, vz)`, angle `= atan2(vz, vx)`; the arc is drawn
  as 50 points `z = vz t - g t^2 / 2`. [ShotVisualizer.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/sim/field/rebuilt/ShotVisualizer.java)
  - FTC map: a quick **sanity check** for Queen Bee's RK4 model: from a filmed shot's distance, height, and air time,
    this gives the drag-free launch speed and angle; the gap between that and the measured exit speed and hood angle
    is the drag and lift the model must explain [ANALYSIS].
- **Ball sim:** Euler steps with sub-steps, gravity in the air, friction and a small-velocity clamp on the ground, hub
  scoring, removal off the field. [Fuel.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/sim/field/rebuilt/Fuel.java)
  Simpler than Queen Bee's planned model; nothing to borrow.
- **Mechanism sims and a 3D mechanism visualizer** (`lib/sim`, `lib/mechviz`): pivot, linear, roller, and coupled sims;
  per-robot 3D models in `assets/`. [lib/sim](https://github.com/frc1678/C2026-Public/tree/main/src/main/java/frc/lib/sim)
- **Tests are thin.** `DriveTest` has five smoke tests (pose reset, periodic does not throw). `AutoModeSelectorTest`
  and `AutoPlannerTest` are fully commented out (the second refers to a planner class no longer in the repo); their
  idea is good: run every auto in sim and assert it reaches at least 20 target poses within a tick budget.
  [src/test/java](https://github.com/frc1678/C2026-Public/tree/main/src/test/java)
- **CI:** on every push and pull request, `gradlew test`, `spotlessCheck`, and a build, in the WPILib container.
  [tests.yml](https://github.com/frc1678/C2026-Public/blob/main/.github/workflows/tests.yml),
  [formatter.yml](https://github.com/frc1678/C2026-Public/blob/main/.github/workflows/formatter.yml)
  - Queen Bee's test plan is already far stronger (`TEST-PLAN.md`). Worth taking: the commented-out **"every auto
    must finish in sim"** test, run against Queen Bee's desktop match sim for every auto in the selector.

---

## 11. What is impressive or novel, and what is weak

**Impressive or novel**

1. **Flywheel overrun with a ramp** (4.8): simple and physical. A 2 % operator jog for it exists only in a disabled
   shot-tuning layout; the live layout trims flywheel speed in 10 rpm steps.
2. **Phase-dependent vision trust** (5.2): tighter while aiming, normal during the burst, much tighter right after a
   known odometry upset.
3. **Collision detection from planned versus actual speed**, with an automatic recovery and a fake-crash switch (6.3).
4. **Sensor-sequenced field moves** (6.4): each phase ends on an IMU or vision event, under one timeout.
5. **Look-ahead clearance** (4.9): duck the hood using the pose 0.1 s ahead and the velocity's direction.
6. **Two ways to home on hard stops**, one of them passive and legal while disabled (8).
7. **Air time from video with the frame times kept as comments** (4.2): traceable data.
8. **Small, driver-centered touches:** jam rumble, refuse-with-rumble, one-controller design.
9. **Runtime health:** GC per loop, section timing, command activity, try/catch loop (9).

**Weak or surprising (so Queen Bee should not copy blindly)** [ANALYSIS]

- The look-ahead air time in use is fitted to long shots only and underestimates hub air time by about half (4.2).
- One pass, no convergence; acceleration and spin terms present but switched off (4.3).
- Vision: no jump, stale, or duplicate-frame gates (5.3).
- The tilt check fails **open** when the IMU is missing (4.7).
- Range check, shot-blocked check, and the 0.45 s auto-fire timeout written but not called (4.6, 4.7).
- Derivatives use a fixed 0.02 s (5.4).
- A copied debounce constant (5 s) for all three force-homes (8).
- Tests are mostly placeholders (10).

[ANALYSIS] 1678 won the 2026 Milstein Division (5-0 in its playoffs) and went 0-2 on Einstein (results table in
`README.md`). Its code is consistent with a simple, well-tuned pipeline driven by **measured data and strict
gates**, not heavy estimation; the code alone cannot show that this is why it won. That supports Queen Bee's plan to measure everything (MEASURE, VERIFY, TUNE marks) and to keep
the gates named and logged.

---

## 12. What Queen Bee and Kinetic could borrow

Priority: **A** = do in the first code pass, **B** = after the first working robot, **C** = nice to have.
"Where" names the Queen Bee doc or class the idea lands in.

| # | Idea | 1678 source | FTC and Queen Bee form | Where | Pri |
|---|---|---|---|---|---|
| 1 | Flywheel overrun at burst start, linear ramp to 0 | [Superstructure `shoot`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java) | Command `target * (1 + p)` for `BURST_RAMP_S`; gate compares to the base target; never brake the flywheel (no negative power) | `SHOT-PHYSICS.md`, shooter IO | A |
| 2 | Lead time has its own tune knob | [TrendLines](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/trends/TrendLines.java) | `LEAD_SCALE` (default 1.0) multiplies the solver's air time in the virtual-target loop; tune with moving shots | shot solver | A |
| 3 | Log air time from the same slow-motion clips; keep frame numbers in the data | [DistanceToAirTimeRegressions](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/regressions/DistanceToAirTimeRegressions.java) | Add `airTimeS`, `frameStart`, `frameEnd` columns to the shot data file | `notes-qb-data.md`, `SHOT-PHYSICS.md` | A |
| 4 | Ignore the lead when nearly still or mid-spin | [MotionCompensatedShootingPlanner](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/shootingplanner/MotionCompensatedShootingPlanner.java) | Dead zone on speed (about 3 sigma of Pinpoint rest noise, MEASURE); skip lead while turret error is large and the turret is slewing fast | shot solver | A |
| 5 | Freeze target choice while feeding | [Targeting](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/targeting/Targeting.java) | Solver keeps its target for the whole burst | shot solver | A |
| 6 | Tilt in the fire gate and as a vision reject | [ShotVerifier `isTilted`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/verification/ShotVerifier.java), [CameraSubsystem](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/bases/CameraSubsystem.java) | Hub IMU pitch and roll; `TILTED` reason; fail **closed** if the IMU is stale | fire gate, `TagUpdate` | A |
| 7 | Feed through short "aligned" dropouts | [Superstructure `shoot`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java) | Falling-edge debounce on the gate **during** a burst (about 40 ms, TUNE); start still needs every condition | fire gate | A |
| 8 | Collision detection in auto (planned versus actual speed) | [AutoModeBase](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoModeBase.java) | Pedro path target velocity versus Pinpoint speed; `PATH_BLOCKED` after 150 ms under 45 %; planner decides; fake-crash switch in sim | `AUTO-PLANNER.md` | A |
| 9 | Inflate filter uncertainty after a known upset | [AutoConstants `BUMP_STD_DEVS`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoConstants.java) | `OffsetFilter.inflate(reason, ...)` on collision, slip, stall; logged | `LOCALIZATION.md` | A |
| 10 | Passive zero clamp while disabled | [Robot `disabledPeriodic`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/Robot.java) | Turret, lift, hood: reading past a stop snaps to the stop; `ZERO_CLAMPED` with jump size | mechanism zeroing | A |
| 11 | Force home after START | [Superstructure force-home](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java) | Low power into the stop, speed near 0 for about 0.2 s, set zero; time and current caps | `LiftMachine` ZERO_UNKNOWN | B |
| 12 | Sequenced contact moves end on sensor events, then wait for a fresh fix | [AutoModeBase `driveOverBump`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoModeBase.java) | After a re-anchor stall, wait for a tag or wall fix (timeout) before the next long move | `AUTO-PLANNER.md`, `LOCALIZATION.md` | B |
| 13 | Look-ahead clearance (pose 0.1 s ahead plus velocity direction) | [Superstructure `updateIsNearingTrench`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java) | Lift and turret clamps use the predicted pose for low structures | clearance map | B |
| 14 | "In tolerance for N ms" finish and the drive/mechanism handshake | [PIDToPoseCommand](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/commands/PIDToPoseCommand.java), [FollowSyncedPIDToPose](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/commands/FollowSyncedPIDToPose.java) | Park and dock assists; drive holds until the lift reports done | assists | B |
| 15 | Profile feedforward that fades near the goal | [DriveConstants heading lock](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/DriveConstants.java) | Turret PIDF: `ff = k * v_profile * (1 - progress)`; TUNE, default off | turret controller | B |
| 16 | Jam rumble and refuse-with-rumble | [ControlBoard](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/controlboard/ControlBoard.java), [Superstructure `climb`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java) | gamepad1 rumble when the intake misses its target in time, or when an assist starts too far away | bindings | B |
| 17 | Sensor init retry, then a "missing" fallback | [SuperstructureConstants CANRanges](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/SuperstructureConstants.java) | Every I2C device: retry, fall back to a missing IO with a named alert | IO layer | B |
| 18 | Per-sensor debounce by job | same | Long for "hopper loaded", short for "ball at flywheel" | indexer | B |
| 19 | "Pose trusted" light from N agreeing fixes | [CameraSubsystem `getPoseStable`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/bases/CameraSubsystem.java), [LEDs](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/leds/LEDs.java) | From `DriftMeter` innovations; shown in Kinetic's header and on LEDs if any | Kinetic, `LOCALIZATION.md` | B |
| 20 | `Setpoint` object = mode + value | [MotorIO](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/MotorIO.java) | "At speed" is false unless the motor is in velocity mode | IO layer | C |
| 21 | Mirror autos instead of drawing both sides | [AutoModeBase mirror](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoModeBase.java) | Pedro path mirror helper with a unit test | autos | C |
| 22 | Late-burst "agitate" pulse | [AutoHelpers `fireCommand`](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoHelpers.java) | Shovel or indexer pulse after N ms of feeding | indexer | C |

**For Kinetic** (the dashboard), in order of value:

1. **GC per loop** on the loop-time graph (count and ms), Android runtime stats [VERIFY keys] (section 9).
2. **Active state and command timeline**: each state-machine entry and exit as an event track (section 9).
3. **Fire gate panel** with each condition's live boolean, plus the burst-time debounce state and `FIRED_ON_TIMEOUT`
   count (sections 4.7, 12 #7).
4. **"Pose trusted"** indicator and the current filter mode (normal, inflated after `reason`) (sections 5.2, 5.3).
5. **Collision events** on the field view: where `PATH_BLOCKED` fired and what the planner did (section 6.3).
6. **Battery pop-up** before a match and per-motor energy after it (section 9).
7. **Match phase and time left** from one shared match clock (section 7).

---

## 13. Sources

All files are in https://github.com/frc1678/C2026-Public at commit `0f403dd` (branch `main`), read 2026-12-11.

- README: https://github.com/frc1678/C2026-Public/blob/main/README.md
- Robot loop: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/Robot.java
- Bindings: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/controlboard/ControlBoard.java
- Shooting: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/Shooting.java
- Targeting: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/targeting/Targeting.java
- Look-ahead: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/shootingplanner/MotionCompensatedShootingPlanner.java
- Aim drive: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/driveplanner/DynamicShootingPlanner.java and `DynamicShootingPlannerConstants.java` in the same folder
- Tables: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/regressions/ShooterVelocityRegressions.java ; `DistanceToAirTimeRegressions.java` in the same folder; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/trends/TrendLines.java ; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/math/LinearLineCalculator.java
- Gate: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/verification/ShotVerifier.java and `ShotVerifierConstants.java`
- Superstructure: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java and `SuperstructureConstants.java`
- Shooter and hood: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/shooter/ShooterConstants.java ; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/hood/HoodConstants.java ; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/feederrollers/FeederRollersConstants.java
- Drive: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/Drive.java ; `DriveConstants.java`, `TunerConstants.java`, `GeneratedDrivetrain.java` in the same folder
- Vision: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/bases/CameraSubsystem.java ; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/vision/limelight/AprilTagLimelightCameraIO.java ; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/vision/CamerasConstants.java ; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/vision/VisionEstimate.java
- Autos: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoModeBase.java ; `AutoHelpers.java`, `AutoConstants.java`, `AutoModeSelector.java`, `midline/LeftSweep.java` in the same folder
- Align: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/commands/PIDToPoseCommand.java ; `FollowSyncedPIDToPose.java`; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/PidPathUtils.java
- Math and filters: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/math/KinematicHelpers.java ; `ChassisAccelerations.java`; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/tracker/LinearFilterDerivativeTracker.java ; `DerivativeTracker.java`; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/DelayedBoolean.java ; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/controller/SynchronousPIDF.java
- Motor and sensor layer: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/MotorIO.java ; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/bases/MotorSubsystem.java ; `FlywheelMotorSubsystem.java`; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/trigger/CANRangeSensorIO.java ; `SensorIO.java`
- Match clock: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/rebuilt/ShiftUtil.java
- Logging and health: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/logging/LogUtil.java ; `LoggedTracer.java`; https://github.com/frc1678/C2026-Public/blob/main/build.gradle ; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/battery/BatteryCheckerIO.java ; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/BatteryCheckerConstants.java ; https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/leds/LEDs.java
- Sim: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/sim/field/rebuilt/ShotVisualizer.java ; `Fuel.java`
- Tests and CI: https://github.com/frc1678/C2026-Public/tree/main/src/test/java ; https://github.com/frc1678/C2026-Public/blob/main/.github/workflows/tests.yml ; `formatter.yml`
- License: https://github.com/frc1678/C2026-Public/blob/main/WPILib-License.md
- WPILib pose estimator (fusion math): https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/estimator/PoseEstimator.java
