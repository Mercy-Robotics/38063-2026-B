# Source deep-dive: FRC 2910 Jack in the Bot, 2026 robot code ("ReBlitz")

Repository: <https://github.com/FRCTeam2910/2026CompetitionRobot-Public> (game: REBUILT, 2026).
Read on 2026-12-11 at commit `921c85b` (the only commit, "Initial commit", pushed 2026-06-07). All links below are
permalinks to that commit, so line numbers stay correct. Nothing was cloned, downloaded, or run; files were read one at
a time through the GitHub API.

**License.** The team's code is MIT ([LICENSE][lic]). The repo also ships license files for code it borrowed: Team 254
(MIT), Team 6328 / Littleton Robotics (MIT, `LoggedTunableNumber`), WPILib (BSD), and AdvantageKit (GPL v3,
[file][akit-lic]). Queen Bee can copy ideas freely and MIT code with the notice; do not paste AdvantageKit source.

**How to read the tags.** [UNVERIFIED] means the code did not let me confirm it. [inference] means my reading of why
the team did something; the code does not say. [VERIFY] means a fact about FTC hardware or Queen Bee to check before
building on it.

---

## 1. The short version

1. **The code is simpler than its reputation.** There is no Kalman filter, no pose estimator fusion, and no physics
   shot model in the team's own code. Odometry comes from CTRE's built-in swerve thread; vision **hard-resets** the
   translation; shots come from two five-point lookup tables (distance to RPM and hood angle). 2910 won the 2025
   Championship and was the 2026 Championship Finalist ([2026cmptx_f1m1](https://www.statbotics.io/match/2026cmptx_f1m1);
   results table in `README.md`). [ANALYSIS] The simple pipeline is consistent with a robot that shoots nearly
   stopped (speed gate 0.15 m/s) with loose flywheel gates; the code alone cannot show that this is why it scored.
2. **The vision is unusual and worth stealing as a fallback.** It does not use MegaTag or the Limelight's botpose. It
   measures the AprilTag's **height in pixels**, turns that into distance with a calibrated 10-point table, takes the
   bearing from `tx` (corrected by a measured lens scale factor, 1.21), adds the gyro heading, and places the robot
   by range and bearing from the known tag. No camera intrinsics, no 3D solve.
3. **Automation is a two-layer state machine** (wanted state from buttons or auto, current state each loop) at the
   robot level and inside every subsystem, 254-style. Scoring is "hold a button": the robot turns to the hub, limits
   the driver's speed, spins up, and feeds only when every gate passes.
4. **The best ideas for Queen Bee are small and practical:** a graceful **fallback ladder** for scoring (tag required,
   then no tag, then "pretend I am at a known spot", then ignore gates), a **shot-burst latch** that freezes vision
   resets while feeding, **skew compensation** for field-centric driving while turning, a **drive-along-the-intake**
   mode for pickup, **chained drive-to-point autos** with large pass-through radii, **hard-stop homing** by stall
   detection, **debounced range sensors** for ball staging, and **loop-time hygiene** (batch sensor refresh with
   per-signal decimation, debug logging behind a switch).
5. **Queen Bee's planned design is already ahead of this code** on estimation (the `OffsetFilter` in
   `LOCALIZATION.md`) and on shooting (the physics shot surface and vector shoot-on-the-move in
   `notes-practice-shooting.md`). Use 2910 as proof that a simple, well-gated system wins, and as a source of
   fallbacks and driver features, not as a model for the solver or filter.

---

## 2. File map

Paths are under `src/main/java/org/frc2910/robot/` unless noted. Sizes are from the repo tree.

| Area | File | What it does |
|---|---|---|
| Entry | [`Robot.java`][robot] (11.5 KB) | `LoggedRobot` (AdvantageKit). Sets up logging with git metadata, raises the loop watchdog to 67 ms, refreshes all CAN signals once per loop, logs CANivore health, caches the auto while disabled, polls the FMS game message. |
| Wiring | [`RobotContainer.java`][rc] (18.8 KB) | Builds subsystems (real or sim IO), the interpolation tables, one Xbox controller (with back paddles) and all bindings. |
| Shared state | [`RobotState.java`][rs] (3.3 KB) | Latest pose (newest timestamp wins), field-relative speeds, the current list of AprilTag observations, and the FMS "who won auto" flag. Not a filter. |
| Robot brain | [`subsystems/SuperStructure.java`][ss] (32.5 KB) | The robot-level state machine: scoring, passing, auto scoring, homing, fallbacks, all shot gates. |
| Drive | [`subsystems/drive/SwerveSubsystem.java`][sw] (43.2 KB) | Drive state machine: teleop, rotation lock with limited translation, "seeking" (drive along the intake), drive-to-point, path following, X-lock, SysId. Joystick shaping and skew compensation. |
| Drive IO | [`SwerveIO.java`][swio], [`SwerveIOCTRE.java`][swctre], `SwerveIOSim.java` | AdvantageKit IO layer over CTRE's `SwerveDrivetrain` (its 250 Hz odometry thread); sim via CTRE sim or maple-sim. |
| Shooter | `subsystems/shooter/ShooterSubsystem.java`, `FlywheelSubsystem.java`, [`HoodSubsystem.java`][hood] | Hood (Motion Magic position, homes to a hard stop) and flywheel (velocity). "At shot conditions" = hood within 3 deg and RPM within tolerance. |
| Ball path | [`subsystems/hopper/HopperSubsystem.java`][hop], `CANRangeIO.java` | Four hopper motors, two CTRE CANrange time-of-flight sensors; auto-preload when the hopper is full and the feeder is empty. |
| Intake | [`subsystems/intake/IntakeSubsystem.java`][intake] | Deploy arm plus rollers; retracts during shooting to push balls toward the feeder. |
| Vision | [`subsystems/vision/VisionIOLimelight.java`][llio], `VisionSubsystem.java`, `VisionIO.java` | Pixel-height range plus `tx` bearing localization (section 4). |
| Tables | [`util/ShooterInterpolation.java`][shi], [`util/PassingInterpolation.java`][pai], [`util/VisionInterpolation.java`][vii] | WPILib `InterpolatingDoubleTreeMap` lookup tables. |
| Base classes | [`subsystems/base/servo/ServoMotorSubsystem.java`][servo], `roller/*`, `MotorIO.java`, `MotorIOTalonFX.java` | Reusable "servo" (position) and "roller" (velocity) mechanism classes with logging and hard-stop homing. |
| Loop hygiene | [`util/StatusSignalRefresher.java`][ssr], [`util/ConditionalCallbackManager.java`][ccm], `util/DelayedBatchSignalLogger.java` | One batched CAN refresh per loop with per-signal decimation; debug logging behind a dashboard switch; deferred startup log writes. |
| Tuning | `util/LoggedTunableNumber.java` (from 6328), `util/TunablePIDController.java`, [`util/OperatorDashboard.java`][opd] | Live-tunable numbers in tuning mode; driver RPM trim sliders. |
| Config | [`config/ReBlitz.java`][reblitz] (31.3 KB), `RobotConfiguration.java`, [`RobotIdentity.java`][rid], [`Constants.java`][const], `CameraConfiguration.java` | One class per physical robot, picked by roboRIO serial number. All CAN IDs, gear ratios, gains, current limits, sensor settings. |
| Field | `constants/FieldConstants.java` (27.9 KB) | Tag layout, hub centers, auto waypoints (blue values, red made by point reflection), "known translations" for the fallback, pass targets. |
| Autos | [`autos/AutoFactory.java`][af] (28.3 KB), [`AutoChooser.java`][ac], `AutoProgram.java`, `Auto.java` | Autos as chains of drive-to-point commands; chooser that pre-builds both alliances while disabled. |
| Deploy | `src/main/deploy/pathplanner/*` (31 `.path` files at commit 921c85b, `settings.json`), `src/main/deploy/autos/*` (BLine JSON) | PathPlanner paths (tuning paths plus a few routes) and BLine example paths. The Java autos use neither; only the PathPlanner config and trajectory types are imported. |
| Build and CI | [`build.gradle`][gradle], [`.github/workflows/main.yml`][ci] | Spotless plus Palantir format, Error Prone, gversion (git SHA into `BuildInfo`), AdvantageKit replay watch task. CI runs `gradlew build` and `spotlessCheck`. There is no `src/test` folder. |

---

## 3. Architecture

### 3.1 Two-layer state machines everywhere

[`SuperStructure`][ss] has a public `WantedState` (what buttons or autos ask for: `SCORE_ON_MOVE`, `PASS`,
`AUTO_SCORE`, `HOME`, and so on) and a private `CurrentState` (what the robot is doing). Each loop
`handleStateTransitions()` maps wanted to current, then `applyStates()` runs one function per state that sets every
subsystem's own wanted state ([SuperStructure.java L142-L216][ss-periodic]). Every subsystem repeats the pattern
(`ShooterSubsystem`, `HoodSubsystem`, `HopperSubsystem`, `IntakeSubsystem`, `SwerveSubsystem`). The pattern lets a
subsystem refuse a request; for example the hood stays in `HOMING` until homed, whatever is asked
([HoodSubsystem.java][hood]).

**Why it works.** One place decides, and every state logs both layers (`SuperStructure/WantedState`,
`SuperStructure/CurrentState`), so a replay shows why the robot did what it did.

**FTC mapping.** Queen Bee already plans this shape (`notes-user-frc.md` section 2.1, "safe defaults first, then the
state"). One difference to note: 2910 does **not** apply safe defaults first; each state function must set every
subsystem itself. That is a known trap (a state forgets the hopper and it keeps running). Keep Queen Bee's
"defaults first" rule.

### 3.2 IO layers and logging

Every sensor and motor sits behind an IO interface with an `@AutoLog` inputs class (`SwerveIO`, `MotorIO`, `VisionIO`,
`RangeIO`), so the same code runs on the robot, in sim, and in AdvantageKit replay. Logs carry the git SHA, branch,
build date, and a dirty flag ([Robot.java L250-L277][robot-meta]).

**FTC mapping.** Queen Bee already plans IO layers and an `InputLog` (`ARCHITECTURE.md`, `notes-user-frc.md` 2.2).
Add one cheap thing if it is not there yet: write the git SHA and a "dirty" flag into every log and show them on the
Driver Station telemetry at INIT, so a log can always be matched to the code that made it [VERIFY Queen Bee
`InputLog` header].

### 3.3 Loop-time hygiene

- **One batched refresh per loop.** [`StatusSignalRefresher`][ssr] collects every CAN status signal and refreshes them
  with a single `refreshAll` call at the top of `robotPeriodic()`. Signals can be registered with a delay N (refresh
  every N+1 loops). `finalizeStatusSignals()` works out a repeating schedule from the least common multiple of the
  delays, so each loop refreshes exactly the set that is due ([L55][ssr-fin], [L109][ssr-ref]).
- **Debug logging behind a switch.** [`ConditionalCallbackManager`][ccm] runs the per-input logging callbacks only
  when a dashboard toggle is on. The toggle's label warns of loop overruns, and turning it on adds a sticky
  "restart to clear" box so nobody forgets it in a match ([Robot.java L64][robot-dbg]).
- **Deferred startup writes.** `DelayedBatchSignalLogger` waits 10 s after the first request, then writes all
  device-name strings at once, keeping boot fast.
- **Watchdog raised to 67 ms** through reflection ([Robot.java L102][robot-wd]). This hides overruns rather than
  fixing them; do not copy.
- **Motor signals at 100 Hz, then `optimizeBusUtilization()`** slows every signal nobody asked for; gyro at 250 Hz
  ([SwerveIOCTRE.java L140][swctre-250]).

**FTC mapping.** The Control Hub has no CAN bus; its cost is Lynx transactions. The same ideas apply directly:
bulk-read mode `MANUAL` with one `clearBulkCache()` per loop is the `refreshAll`; I2C sensors (Pinpoint, the four
wall distance sensors, any color or range sensor) are the expensive "signals", and the decimation schedule is exactly
what Queen Bee wants for the wall sensors (read each one every second or third loop, staggered, so no loop pays for
all four) [VERIFY against `notes-practice-autos.md` section 5.2 budget]. The debug-logging switch maps to a Kinetic
"verbose logging" toggle that is forced off in competition mode (R704).

### 3.4 Robot identity and config

[`RobotIdentity`][rid] picks a config class by roboRIO serial number (map is empty in the public code, so it always
returns `REBLITZ`). [`ReBlitz`][reblitz] holds every CAN ID, ratio, gain, current limit, and sensor setting.

**FTC mapping.** Use the Control Hub's serial or robot name (from the configuration file) to pick a config class for a
practice bot versus the competition bot. Queen Bee's `CONFIG-GEN.md` generates constants from CAD; the identity switch
sits one level above it.

---

## 4. Estimation and vision

### 4.1 Odometry: CTRE's thread, no fusion

[`SwerveIOCTRE`][swctre] extends CTRE's `SwerveDrivetrain`, which runs odometry on its own 250 Hz thread with fused
CANcoders and the Pigeon 2. `updateInputs` copies the pose and speeds into the inputs and calls
`RobotState.addPoseObservation`, which keeps the newest pose by timestamp ([RobotState.java L91][rs-newer]). The
comments mention slip and airborne detection, but no such code exists; the field named "yaw acceleration" is really
the Z linear acceleration times g ([L160][swctre-acc]) [inference: left over from a plan].

**Gyro scale trim.** The Pigeon gets `GyroScalarZ = 1.15` deg of error per rotation
([ReBlitz.java L130][reblitz-gyro]). That is a measured scale correction: spin the robot N full turns against a
reference, see how many degrees the gyro over- or under-counts per turn, and store that number.

**FTC mapping.** The goBILDA Pinpoint has the same knob (a yaw scalar setter in its driver) [VERIFY the method name in
the current Pinpoint driver]. Add a "spin 10 turns on a square-up block" routine to Queen Bee's test suite: compare
the Pinpoint heading change with 3600 deg, store the scalar, and log it. `LOCALIZATION.md` 6.4 cross-checks Pinpoint
against the hub IMU; this calibrates the scale so that cross-check rarely trips.

### 4.2 Vision: range from tag height, bearing from tx

This is the most novel piece of the repo. [`VisionIOLimelight.updateInputs`][llio-upd] reads only `tv`, `tx`, `tid`,
and the four tag corners `tcornxy`. It does not read botpose.

1. **Tag height in pixels.** Sort the four corners by x. The two left corners form the left edge, the two right
   corners the right edge. Height `h = (|y0 - y1| + |y2 - y3|) / 2` ([L128][llio-h]).
2. **Distance from a table.** [`VisionInterpolation`][vii] maps `h` to floor distance with 10 measured points, from
   113 px at 29 in down to 25.8 px at 240 in. Linear interpolation between points.
3. **Bearing.** The Limelight's `tx` did not track the gyro one to one when the robot turned, so the team measured
   the ratio and divides by it: `tx_true = tx / s`, `s = 1.21` ([L174][llio-tx], [ReBlitz L531][reblitz-tx]). The
   class comment (about L25 to L28) explains this: they compared `tx` with robot rotation from the gyro and found
   the two did not scale at the same rate.
   **Why the slope is not 1.0 [calc].** The camera is mounted 13.25 in (0.34 m) from the rotation center. Turning
   the robot by `dtheta` also moves the camera sideways by about `m·dtheta`, so `tx` changes by about
   `dtheta·(1 ± m/d)`, where `d` is the distance to the tag. At `d` near 1.6 m, `m/d` is about 0.21, which gives a
   slope near 1.21 from parallax alone, with a correct field of view. So 2910's single number likely folds in the
   distance they tested at; it is not proof of a lens or field-of-view error, and it is right only near that
   distance [ANALYSIS].
4. **Pose.** With heading `theta` from the gyro, angle to tag `a = theta + tx_true`. Camera position
   `c = tag_xy - d * (cos a, sin a)`. Robot position `r = c + R(theta) * m`, where `m` is the stored mounting offset
   (-13.25 in, 0). Heading is taken from the gyro, never from vision ([L162-L200][llio-pose]).

**Why a table and not a formula.** A pinhole camera gives `h = f * H / d`, so `h * d` should be constant. In 2910's
table it is not: about 3,280 px-in at 29 in and about 6,190 px-in at 240 in [calc from the table]. The camera is
pitched up and sits 15.5 in high, so near tags are foreshortened and the slant range differs from the floor range.
Calibrating straight against measured floor distance folds all of that in, with no intrinsics and no 3D solve.

**Weaknesses the team admits or the code shows.**

- Vision is not fused. [`SuperStructure.periodic` L161][ss-vis] calls `resetTranslation` with the first observation
  every loop a tag is visible. Their own TODO says the reset ignores latency and that a proper pose estimator should
  fuse it later.
- Only the first camera's first observation is used; there is no outlier gate, no distance limit, no ambiguity check.
- Edge height uses only y differences, so a tag seen at an angle (roll or skew) reads shorter and far [inference].
- The mount offset is added, not subtracted. If `m` is the robot-to-camera vector (the camera behind center), the
  robot lands about 0.67 m off; if it is stored as camera-to-robot, it is right. The code alone cannot tell
  [UNVERIFIED]. Also the mounting `Rotation3d(0, 15, 0)` is in radians, not degrees; it is unused, so harmless.

**FTC mapping (Limelight 3A, turret-mounted on Queen Bee).**

- Queen Bee's primary solve is `TagSolver` from tag image angles, built at the frame's capture time
  (`LOCALIZATION.md` section 8). Keep that. 2910's method is a good **independent cross-check** and **fallback**:
  range from apparent tag size needs no calibration of the turret chain, only a table.
- The Limelight 3A Java API returns per-fiducial corner points [VERIFY `FiducialResult` corner getter in the current
  Limelight FTC library]. Compute the edge heights the same way, take range from a table built on the practice field
  at 8 to 10 distances, and compare that range with the range `TagSolver` implies. Log the difference as a health
  number; a growing gap flags a bad turret zero, a bumped camera, or a wrong lift height.
- A `tx` scale test is worth adding to Queen Bee's camera calibration (`LOCALIZATION.md` 8.9), but it must remove
  parallax first, because Queen Bee's lens is also off the rotation center (turret axis about 100 mm behind the
  robot center, lens about 95 mm off the turret axis). Two valid forms: (a) rotate the **turret** about its own axis
  past a tag, so only the small lens-to-turret-axis offset moves the lens, and correct for that offset; or (b) fit
  `tx` against the bearing predicted from the full camera-chain geometry (robot pose, turret angle, lens offset, so
  the `m/d` parallax is included) at two or more tag distances. Only the slope left over after (b) points to an
  intrinsics or field-of-view error. A crosshair offset adds a constant to `tx`, never a scale, so it is not a
  cause here (use the no-crosshair getters anyway, `topic-estimation.md` 6.2).
- Because the HIVE tags tip (per `LOCALIZATION.md` 8.7), use edge **height** only when the tag is upright; a tipped
  tag changes its apparent height. Gate this fallback on the HIVE tilt state.

### 4.3 The shot-burst vision latch

The scoring gate in [`isReadyToScore`][ss-ready] requires at least one tag sighting since entering the scoring state
(`hasSeenAprilTagForShot`, [L591][ss-latch]). The same latch also stops the vision reset at L161: once the robot is
ready and has seen a tag, the pose is no longer reset while it feeds. Leaving the scoring state clears the latch.

**Why it matters.** A pose jump in the middle of a burst moves the aim point between balls. Freezing corrections for
the length of the burst trades a little accuracy for consistency inside one volley [inference].

**FTC mapping.** Queen Bee's design already gives the shot solver a "view" of the pose (`LOCALIZATION.md` 1.8 and
11.2). Add a rule to that view: **during a feed window** (from the first feed command until the last ball clears the
flywheel, or a timeout), the shot solver's view holds its offset `T` fixed; the filter keeps updating underneath, and
the view catches up after the burst. This is cheaper than slewing and matches how 2910 actually scored.

---

## 5. Scoring and shooting automation

### 5.1 The shot

- **Score.** Distance from the robot to the hub center, looked up in [`ShooterInterpolation`][shi]: RPM 2100, 2250,
  2400, 2600, 2900 and hood 0, 8, 17, 23, 28 deg at 1.3, 2, 3, 4, 5 m. Drive heading locks to the hub direction
  `atan2(hub - robot)`. A driver RPM trim multiplies the RPM: `rpm * (1 + p/100)`, with `p` from a dashboard slider
  from -10 to +50 % ([OperatorDashboard L18][opd]).
- **Score "on the move" is mostly not on the move.** `scoringOnTheMove` uses the **current** position, not a
  predicted one ([L285][ss-sotm]), and the feed gate requires robot speed at most **0.15 m/s**
  ([L561-L589][ss-ready]). The driver may drive, but the hopper only feeds when the robot has almost stopped
  [inference: the name outlived an earlier plan].
- **Pass.** [`PassingInterpolation`][pai]: RPM 2000, 3500, 6000 at 2, 6, 10 m; hood fixed at its 37 deg maximum; time
  of flight 0.5, 0.83, 1.1 s at 0.5, 6, 10 m. Passing **does** lead the target: predicted position
  `p' = p + v * t_f(d)` with `d` from the current position, one step, no iteration, no acceleration
  ([L622][ss-extrap]). The code comment says acceleration and path curvature are ignored and points to an
  "EulerRollout" class that is not in the public repo [UNVERIFIED].
- **Pass target.** The nearest of two fixed points per alliance (`Translation2d.nearest`).

### 5.2 The gates (numbers)

| Gate | Value | Where |
|---|---|---|
| Heading error (score) | 4 deg | [SuperStructure L103][ss-tol] |
| Heading error (pass) | 15 deg | same block |
| Robot speed (score) | 0.15 m/s | same block |
| Robot speed (pass) | 10 m/s on `vy` only, so effectively off | same block, [L603][ss-pass] |
| Minimum distance to hub | 1.5 m | [L109][ss-mind] |
| Hood | within 3 deg | [Constants L50][const-hood] |
| Flywheel | within **3000 RPM**, so effectively off | [Constants L43][const-rpm] |
| Fresh tag | at least one sighting since entering the state | [L591][ss-latch] |
| Auto stationary score | hood and RPM at target and heading within 10 deg | `autoScoreStationary` |

Two gates are effectively disabled (flywheel and pass speed) [inference: in REBUILT, volume of fuel mattered more than
each ball's accuracy, so feeding early beat waiting]. Queen Bee's game is different: `notes-practice-shooting.md` 5
shows exit speed is the largest error source, so keep a **tight** wheel-speed gate.

### 5.3 The fallback ladder (driver-selectable)

Bindings in [`RobotContainer`][rc] give the single driver four levels of trust, each on its own back paddle:

1. **`SCORE_ON_MOVE`** (right bumper): needs a tag sighting, all gates.
2. **`SCORE_WITHOUT_OBSERVATION`** ([L262][rc-woo]): same, but no tag needed (trust odometry).
3. **`SCORE_KNOWN_TRANSLATION`** ([L267][rc-known]): the driver parks at one of four known spots (left or right
   trench, left or right upright, chosen on the d-pad), and the code **resets the pose to that spot** and shoots as if
   there ([L307][ss-known]).
4. **Ignore tolerances** ([L272][rc-ign]): a held paddle that bypasses every gate.

A separate `PASS_MANUAL_ROT` leaves heading to the driver and only sets the shooter.

**FTC mapping.** This is the single most useful automation idea for Queen Bee's TeleOp. Full auto-score with a
confidence gate (`notes-practice-shooting.md` 7.4) is the top level; add the lower levels as held buttons:

- Level 2: score without a recent Limelight fix (drop the "fix age" term from the confidence product).
- Level 3: "I am at spot X" on the gamepad d-pad: snap the pose (or just the shot solver's view) to a surveyed
  station, for when the localization is lost. Queen Bee's contact re-anchors (`LOCALIZATION.md` 10) already define
  such stations; reuse them.
- Level 4: fire now, at the current solution.

Log which level fired each shot so the post-match summary shows how often the driver had to fall back.

### 5.4 Ball handling automation

- **Preload.** [`HopperSubsystem`][hop] reads two CANrange time-of-flight sensors (proximity threshold 0.57 m,
  hysteresis 0.01 m, minimum signal strength 3500, [ReBlitz L326][reblitz-range]). The "hopper full" signal passes a
  **0.25 s rising-edge debounce**. In the default state, if the hopper is full and the feeder sensor is clear, the
  hopper runs at 7 % to stage a ball; when shooting it runs at 100 %.
- **Intake as agitator.** While shooting, the intake arm retracts to 10 deg with rollers at 15 %, pushing balls toward
  the feeder ([`setIntakeShootingState`][ss-intake], [Intake L94][intake-retract]). The auto's stationary score waits
  for the arm to be fully retracted plus 0.6 s, with a 4 s cap ([AutoFactory L334][af-score]).

**FTC mapping.** FTC has no CANrange, but the REV 2m distance sensor and color sensors (I2C) fill the same role
[VERIFY Queen Bee's ball-path sensors in `PORT-MAP.md`]. Copy the debounce (rising edge only, so a ball bouncing past
does not count as "full") and the "stage slowly when full and the feeder is empty" rule. Each I2C read costs loop
time, so read them on the decimated schedule from 3.3.

---

## 6. Driving and controllers

### 6.1 Joystick shaping and skew compensation

[`getChassisSpeedsFromJoysticks`][sw-joy] does four things:

1. Deadband 0.1 on each axis.
2. Square each input, keeping the sign: `x' = sign(x) * x^2`.
3. Scale to max speed, flip for alliance.
4. **Skew compensation:** turn the field-relative command into robot frame with heading `theta`, then back to field
   frame with `theta + k * omega`, `k = -0.03 s` ([L65][sw-skew]). Net effect: the commanded field velocity is rotated
   by `k * omega`.

**Why skew compensation.** When the robot translates while spinning, the wheel commands are computed for the heading
at the start of the loop but act over the loop and the motor delay, so the path curves toward the spin direction. A
small rotation of the command by `-omega * tau` (tau about 30 ms here) cancels it. WPILib's `ChassisSpeeds.discretize`
attacks the same problem.

**FTC mapping (mecanum).** Mecanum field-centric drive shows the same curve, often worse because of loop time on the
Control Hub. In Queen Bee's field-centric TeleOp: rotate the field-frame joystick vector by `-omega * tau` before the
mecanum mix, with `omega` from the Pinpoint and `tau` tuned on the field (start at loop period plus about 20 ms,
[est]). Test: drive straight while spinning; tune `tau` until the robot's center goes straight.

### 6.2 Heading lock with limited translation

All scoring and passing states call `setTargetRotationWithLimitedTranslation(target, scalar)`
([SuperStructure][ss], [SwerveSubsystem][sw]). The drive holds the target heading with a PID (5.0, 0, 0.15) and
scales the driver's translation by the scalar: 1.0 for scoring, **0.3 for passing**. A separate X-lock override puts
the wheels in an X to resist defense.

**FTC mapping.** Queen Bee aims with the turret, so the drive does not need a heading lock to score. The scalar is
still useful: while the shot gate is "almost ready", scale the driver's speed down so the robot falls under the
shoot-on-the-move speed limit instead of the driver guessing. That turns the speed gate into a speed governor.

### 6.3 "Seeking": drive along the intake

[`seekingWheelchair`][sw-seek] (right-stick click): the left stick's direction sets the **heading**, and the robot
moves only along its own intake axis (opposite of its front), at a speed from the stick magnitude. The center of
rotation is moved 0.20 m back. The comment says this reduces strafing.

**FTC mapping.** Very good for mecanum. Strafing on mecanum is slower and slips more than driving forward, and an
intake works best straight on. An "intake drive" mode where the stick points where the intake should go and the robot
turns and drives forward along it gives tank-like pickup with field-centric aiming. Cheap to build on top of the
existing heading controller.

### 6.4 Snap to 90 deg

A held paddle snaps the heading to the nearest 90 deg in the right stick's direction (threshold 0.8), flipped so the
intake faces that way ([RobotContainer L403][rc-snap]).

**FTC mapping.** Useful for squaring up to a wall before Queen Bee's wall sensors take a fix (they only accept
readings within 10 deg of square, `LOCALIZATION.md` 9.3).

### 6.5 Target tracking with feedforward (present, unused)

The `TRACK_TARGET` state finds the target heading's rate by finite difference, clamps it to +/-2 rad/s, smooths it
with an exponential moving average `ff = 0.6 * raw + 0.4 * ff`, and feeds it as a rate feedforward to a heading PID
(3.0, 0, 0.15) ([L483-L540][sw-track]). But `targetYaw` is a constant zero ([L174][sw-yaw0]), so this state never
tracks anything in the public code.

**FTC mapping.** The idea is right for Queen Bee's **turret**: as the robot drives past the HIVE, the bearing to the
target changes at a rate you can compute (`d(bearing)/dt = (v x r) / |r|^2` minus the robot yaw rate); feed that rate
to the turret controller as feedforward instead of finite-differencing. 2910's clamp and smoothing are a fine fallback
if you do finite-difference.

---

## 7. Autonomous

### 7.1 Autos are chains of drive-to-point

The four match autos ([AutoFactory.java][af]) are long `Commands.sequence` chains of `driveToPoint` and
`driveToPointWhileIntaking`, a few `scoreStationary()` stops, and `raceWith(waitSeconds(...))` timeouts. No
PathPlanner path is followed in a match auto.

**The controller** ([L432-L480][sw-dtp]):

- `d = |target - pose|`, direction `phi = atan2`.
- Speed `v = min(|PID(d)| + f, v_max)`, with PID kP 3.0, kD 0.1 in auto (3.6, 0.1 in TeleOp).
- Friction floor `f = 0.02 * v_max` when `d >= 0.5 in`, else 0 ([L441][sw-fric]).
- Command `(v cos phi, v sin phi)`, heading held by a PID (5.0, 0, 0.15) capped at 5 rad/s.
- Speeds: fast 15 ft/s, medium 11 ft/s, slow 5 ft/s ([L22][af-vel]).

**The trick: pass-through radii.** Each waypoint has its own "done" tolerance, and the intermediate ones are huge:
3.5 m, 2.5 m, 2.0 m, 1.0 m, 0.5 m. The robot switches to the next point long before reaching the current one, so a
chain of points turns into a smooth sweeping curve without a path planner. The last point of a segment uses the
default 6 in. This is the same idea as BLine's "intermediate handoff radius" (BLine is in the vendordeps; its example
JSON uses 0.2 m), and as Pedro's own end constraints.

**FTC mapping.** Pedro Pathing stays the drive owner for planned paths (`notes-user-frc.md` 2.1). The 2910 controller
is a good model for Queen Bee's `DriveToPose` in TeleOp (short auto-drives to a shot spot or FLOWER dock): a P-on-
distance speed with a static-friction floor and a speed cap, heading on its own PID. For mecanum, use a larger
friction floor (mecanum rollers need more to break away [est]) and clamp the final approach speed so the contact
re-anchors stay gentle. For the adaptive AUTO planner (`AUTO-PLANNER.md`), "list of waypoints with per-point
pass-through radius" is a compact way to describe on-the-fly routes the planner can build at runtime without a path
generator.

### 7.2 Path following (when used)

[`pathFollowing`][sw-path] samples a PathPlanner trajectory by time, adds field-speed PID corrections (all gains are
**0**, [L228][sw-pidzero]), and passes PathPlanner's per-module force feedforwards to the drive. The path ends when
the robot is within 0.2 m of the end pose **or** the trajectory time has run out
([L345][sw-pathend]).

**FTC mapping.** "End on pose or time, whichever first" is a good safety rule for every Pedro follow in Queen Bee:
a path that is blocked by a partner should not hang the auto. Pure feedforward following only works because CTRE's
drive does closed-loop wheel velocity with torque feedforward; Queen Bee's goBILDA motors through the hub need Pedro's
own feedback, so do not copy the zero gains.

### 7.3 Chooser and start pose

[`AutoChooser.update()`][ac-upd] runs every loop while disabled: it builds and caches the selected auto's command and
start pose for **both** alliances (`computeIfAbsent`), so the auto is ready the moment it starts and switching
alliance costs nothing. A dashboard button resets odometry to the selected auto's start pose. On disable, the chooser
resets to `IDLE` so a stale auto never runs by accident.

**FTC mapping.** In Queen Bee's INIT loop, build the Pedro paths for the selected auto for the alliance shown on the
Driver Station, and rebuild only when the selection changes. The "reset to IDLE on disable" rule is worth copying as
"the auto selection clears after each match" [VERIFY with the user; some teams prefer it sticky between matches].

### 7.4 SysId autos

Behind a flag, the chooser offers translation, rotation, and steer SysId routines. Each first sets the modules to a
known angle, turns off vision resets, starts the CTRE signal logger, runs quasistatic and dynamic both ways with 1 s
pauses, then restores everything ([AutoFactory L402-L480][af-sysid]).

**FTC mapping.** The checklist pattern (prepare, disable estimators that would fight, log, run, restore) fits Queen
Bee's on-robot test suites (`notes-user-frc.md` 6.2), for example a flywheel kV/kS sweep or the turret step tests.

---

## 8. Mechanisms and homing

**Hard-stop homing** ([`ServoMotorSubsystem.home`][servo-home]): disable soft limits, drive at a small duty cycle
toward the stop (hood -0.10, intake -0.07), and when the mechanism speed stays under 0.5 units/s for 0.1 s, stop,
set the encoder to the known stop position (hood -0.139 deg, intake -2 deg below its minimum), and restore the soft
limits. The robot will not leave `HOMING` until this succeeds; a dashboard light shows "Is Robot Homed"; the Start
button re-homes; when disabled, a manual home zeroes in place.

**FTC mapping.** This matches the Queen Bee rule "hard stops only, no switches" (project memory). With goBILDA motors
and encoders on the Control Hub: drive the hood (or lift, or turret if it has a hard stop) at a low power, watch the
encoder velocity, and zero after a settle time. Add one guard 2910 lacks: a timeout (for example 1.5 s [est]) that
marks the mechanism faulted instead of pushing forever, and a current check where the hub reports it. Hood servos
(if Queen Bee's hood is a servo) cannot be homed this way; they need a fixed calibration.

**Motor setup worth noting.** All TalonFX controls use FOC; current limits are set per mechanism (flywheel stator 60
A, supply 35 A; drive slip current 100 A); TeleOp raises the drive stator limit to 120 A and the intake rollers to
100 A stator at auto exit ([Robot.java L216][robot-cl]). FTC has no equivalent current control on goBILDA motors
through the hub, so this does not carry over.

---

## 9. Simulation and tooling

- **Sim.** CTRE's swerve sim on a 5 ms `Notifier`, or maple-sim when `useMapleSim` is true (it is false in the public
  code). The maple-sim helper can launch simulated fuel at 8 m/s and 55 deg from the robot. Details belong to the
  parallel simulators run (`docs/research/simulators/`).
- **Format and lint.** Spotless with Palantir Java Format runs before every compile; Error Prone is on; CI checks
  both ([build.gradle][gradle], [main.yml][ci]).
- **No unit tests** in the public repo (no `src/test`). Queen Bee's plan for JUnit tests (`notes-user-frc.md` 6.3)
  is stronger.
- **Field symmetry.** Every red waypoint is built from the blue one by point reflection
  `(L - x, W - y, heading + 180 deg)`, written out by hand per point in `FieldConstants`. A helper function would be
  less error-prone; Queen Bee should generate mirrored poses in code [VERIFY the BIOBUZZ field symmetry in
  `notes-rules.md`].

---

## 10. Code issues found (do not copy)

| Issue | Where | Effect |
|---|---|---|
| Vision hard reset, no latency compensation, no gate | [SuperStructure L161][ss-vis] | Pose jumps; the team's own TODO says so. |
| `feetToMeters` applied to a value already in meters | [AutoFactory L78][af-test], `autoScoring` | Test auto and auto scoring drive-to-point run about 3.3 times slower than meant. |
| Flywheel tolerance 3000 RPM | [Constants L43][const-rpm] | RPM gate never blocks. Possibly on purpose [inference]. |
| Pass speed gate uses `vy` only, 10 m/s | [L603][ss-pass] | Never blocks. |
| `targetYaw` constant zero | [L174][sw-yaw0] | `TRACK_TARGET` is dead code. |
| `Timestamp` set from `OdometryPeriod` | [SwerveIO L36][swio-ts] | Any consumer of that timestamp gets a period, not a time. |
| "Yaw acceleration" is Z linear acceleration | [SwerveIOCTRE L160][swctre-acc] | Misleading log field. |
| Camera mount `Rotation3d(0, 15, 0)` in radians | [ReBlitz L526-L531][reblitz-tx] | Unused, harmless, but wrong if someone uses it. |
| Watchdog raised by reflection | [Robot L102][robot-wd] | Hides overruns. |
| States set subsystems one by one, no safe defaults | [SuperStructure][ss] | Easy to leave an actuator running. |

---

## 11. What is impressive or novel

1. **Range from tag pixel height with a calibrated table, plus a measured `tx` scale.** No intrinsics, no 3D solve,
   robust to a camera that is roughly mounted. Few public FRC repos do this in 2026; most use MegaTag2.
2. **A driver-facing trust ladder** for scoring (tag, no tag, known spot, no gates). It accepts that localization
   fails sometimes and gives the driver a fast, practiced recovery for each failure.
3. **The shot-burst latch**: freeze pose corrections while feeding.
4. **Skew compensation and the "seeking" intake drive**: small driver-feel features that show many hours of driver
   practice.
5. **Chained drive-to-point autos with large pass-through radii**: fast, curvy autos without a path tool.
6. **Loop discipline**: one batched refresh per loop with a computed decimation schedule; debug logging behind a
   sticky switch.
7. **Restraint.** The team kept the shot math to two tables and loose gates, and put its effort into mechanisms,
   driving, and fallbacks. For their game that was enough.

---

## 12. What Queen Bee and Kinetic could borrow (ranked)

| # | Idea | Queen Bee or Kinetic | Effort | Where it lands |
|---|---|---|---|---|
| 1 | Scoring fallback ladder: full auto, no-fix, known spot (d-pad), fire now; log the level per shot | Queen Bee TeleOp | Small | Superstructure states, bindings file |
| 2 | Shot-burst hold on the shot solver's pose view during the feed window | Queen Bee | Small | `LOCALIZATION.md` 11.2 |
| 3 | Skew compensation for field-centric mecanum: rotate the command by `-omega * tau` | Queen Bee drive | Small | TeleOp drive |
| 4 | "Intake drive" mode: stick sets heading, robot drives along the intake axis | Queen Bee drive | Small | TeleOp drive |
| 5 | Tag-height range table as a cross-check and fallback for `TagSolver`; log the range disagreement | Queen Bee | Medium | `LOCALIZATION.md` 8 |
| 6 | `tx` scale test with parallax removed (turret spin, or a geometry fit at 2+ distances) in camera calibration | Queen Bee | Small | `LOCALIZATION.md` 8.9 |
| 7 | Pinpoint yaw scalar from a 10-turn spin test | Queen Bee | Small | test suite |
| 8 | Hard-stop homing by stall detection, with a timeout and a "homed" light | Queen Bee | Small | mechanism base class |
| 9 | Debounced (rising edge) ball sensors and "stage when full and feeder empty" | Queen Bee | Small | ball path |
| 10 | Speed governor: scale driver translation when the shot gate is nearly met | Queen Bee | Small | Superstructure |
| 11 | Decimated I2C reads (staggered wall sensors) with one bulk cache clear per loop | Queen Bee | Small | IO layer |
| 12 | `DriveToPose` as P-on-distance plus friction floor, speed cap, separate heading PID; waypoint lists with pass-through radii for planner-built routes | Queen Bee | Medium | `DriveToPose`, `AUTO-PLANNER.md` |
| 13 | End every path on "pose reached or time up" | Queen Bee | Small | Pedro wrappers |
| 14 | Auto pre-built in INIT for the selected alliance; start-pose reset button; selection clears after a match | Kinetic and Queen Bee | Small | Kinetic auto chooser |
| 15 | Driver RPM trim (percent) and "Is Robot Homed" on the dashboard in practice; the trim moves to the gamepad in competition (R704) | Kinetic | Small | Kinetic panels |
| 16 | Verbose-logging toggle with a sticky "still on" warning, forced off in competition mode | Kinetic | Small | Kinetic logging |
| 17 | Git SHA, branch, and dirty flag in every log header and on INIT telemetry | Kinetic and Queen Bee | Small | `InputLog` |
| 18 | Robot identity switch (Control Hub serial or name) to pick practice-bot vs. competition-bot config | Queen Bee | Small | config |

**Things not to borrow:** the vision hard reset, the disabled RPM gate (Queen Bee's error budget says exit speed
matters most), the lookup-table shot (Queen Bee's physics surface is better and already planned), pure-feedforward
path following, and the watchdog reflection hack.

---

## 13. Open items

- The camera mount sign question in 4.2 [UNVERIFIED]; a 2910 build thread or binder might say how the mount is
  defined.
- The "EulerRollout" class named in a comment is not in the public repo; it may exist in their private code
  [UNVERIFIED].
- How the team actually drove in matches (did the driver use the fallback paddles often?) is not in the code; match
  video would answer it.
- [VERIFY] Pinpoint yaw-scalar method name and Limelight 3A corner getter in the current FTC libraries before writing
  code against them.

---

<!-- Link references (permalinks at commit 921c85b) -->
[lic]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/LICENSE
[akit-lic]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/AdvantageKit-License.md
[gradle]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/build.gradle
[ci]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/.github/workflows/main.yml
[robot]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/Robot.java
[robot-wd]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/Robot.java#L102
[robot-cl]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/Robot.java#L216
[robot-meta]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/Robot.java#L250-L277
[rc]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java
[rc-woo]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java#L262
[rc-known]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java#L267
[rc-ign]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java#L272
[rc-snap]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java#L403
[rs]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotState.java
[rs-newer]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotState.java#L91
[ss]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java
[ss-periodic]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L142-L216
[ss-tol]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L103-L109
[ss-mind]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L109
[ss-vis]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L155-L167
[ss-sotm]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L285
[ss-known]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L307
[ss-ready]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L561-L589
[ss-latch]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L591
[ss-pass]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L603
[ss-extrap]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L622
[ss-intake]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L653
[sw]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java
[sw-skew]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L65
[sw-yaw0]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L174
[sw-pidzero]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L228
[sw-pathend]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L345
[sw-dtp]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L432-L480
[sw-fric]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L441
[sw-track]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L483-L540
[sw-joy]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L617
[sw-seek]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L767
[sw-path]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L817
[swio]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveIO.java
[swio-ts]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveIO.java#L36
[swctre]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveIOCTRE.java
[swctre-250]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveIOCTRE.java#L140
[swctre-acc]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveIOCTRE.java#L160
[hood]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/shooter/HoodSubsystem.java
[hop]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/hopper/HopperSubsystem.java
[intake]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/intake/IntakeSubsystem.java
[intake-retract]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/intake/IntakeSubsystem.java#L94
[llio]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/vision/VisionIOLimelight.java
[llio-upd]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/vision/VisionIOLimelight.java#L85
[llio-h]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/vision/VisionIOLimelight.java#L128
[llio-pose]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/vision/VisionIOLimelight.java#L162-L200
[llio-tx]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/vision/VisionIOLimelight.java#L174
[shi]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/ShooterInterpolation.java#L18
[pai]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/PassingInterpolation.java
[vii]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/VisionInterpolation.java#L17
[servo]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/base/servo/ServoMotorSubsystem.java
[servo-home]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/base/servo/ServoMotorSubsystem.java#L125
[ssr]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/StatusSignalRefresher.java
[ssr-fin]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/StatusSignalRefresher.java#L55
[ssr-ref]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/StatusSignalRefresher.java#L109
[ccm]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/ConditionalCallbackManager.java
[opd]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/OperatorDashboard.java#L18
[reblitz]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/config/ReBlitz.java
[reblitz-gyro]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/config/ReBlitz.java#L130
[reblitz-range]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/config/ReBlitz.java#L326
[reblitz-tx]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/config/ReBlitz.java#L526-L531
[rid]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/config/RobotIdentity.java
[const]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/config/Constants.java
[const-rpm]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/config/Constants.java#L43
[const-hood]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/config/Constants.java#L50
[af]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoFactory.java
[af-vel]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L22
[af-test]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L74-L78
[af-score]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L334
[ac]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoChooser.java
[ac-upd]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoChooser.java#L118
[af-sysid]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L402-L480
[robot-dbg]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/Robot.java#L64
