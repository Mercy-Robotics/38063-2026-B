# Source deep-dive: FRC 254 The Cheesy Poofs, 2025 robot code ("Undertow")

Queen Bee robot code, FTC 38063, BIOBUZZ 2026-27. Research notes, 2026-12-11. No Queen Bee code yet.

**What this file is.** A code-level read of `Team254/FRC-2025-Public`: which classes do what, the real math in the
pose estimator, vision gates, auto-align, superstructure planner, and pathfinder, the constants worth knowing, and
for each idea how it maps to an FTC robot (Control Hub, Java, mecanum, goBILDA Pinpoint, Limelight 3A, no CAN bus,
8 servo ports, I2C sensors) and to Kinetic. It adds code facts to what the design notes already hold from 254's
**Tech Binder** (`notes-practice-autos.md` S2: driver-picked sequence, A*/AD* with cached legs, MegaTag1 checks,
Maple-Sim) and from 254's **2022** shooter (`notes-practice-shooting.md`). It does not repeat those.

**Source.** <https://github.com/Team254/FRC-2025-Public>, branch `main`, single public commit `ae1aa58`
(2025-09-09, "Initial commit"). Read through the GitHub API and web pages only; nothing cloned, built, or run.

**License.** 254's code is MIT ([LICENSE][lic]). The repo carries a fork of PathPlanner (MIT, [PathPlanner-License.md][pplic])
and uses WPILib (BSD, [WPILib-License.md][wpilic]). MIT means Queen Bee may copy ideas and even code with the
copyright notice kept; this file copies no code, only describes it (quotes stay under 15 words).

**Marks.** **[UNVERIFIED]** = not confirmed from the code or a primary source in this pass. **[est]** = estimate.
Line numbers (`L123`) are for commit `ae1aa58`; links point at `main`, which had no later commits when read.

---

## 1. The short version (what to borrow, in order of value to Queen Bee)

1. **A "ready to score" gate made of named, logged conditions**, checked before the robot commits to the final
   approach: vision fresh (under 0.5 s), vision and odometry agree (within 0.2 m), on the approach line (within
   0.10 m), heading within 6 deg, sideways speed and turn rate under 0.3, and the chassis not rocking (roll and
   pitch rates under 0.3 rad/s over the last 0.3 s). Each one is logged by name (section 5.3). This is exactly the
   Queen Bee fire gate, with two conditions Queen Bee does not have yet: **vision-versus-odometry agreement** and
   **"the robot is not rocking"** from the IMU.
2. **Single-tag vision keeps the camera's range and bearing to the tag but takes the heading from the gyro**
   (`fuseWithGyro`, section 4.3). This is the cleanest published version of the rule Queen Bee already has
   ("heading from tags only with a wide tag baseline"), and it is about 10 lines of math.
3. **Lock vision to the target's own tag while aligning** (the "exclusive tag", section 4.5). While driving to a
   scoring spot, only pose estimates that include that spot's tag are accepted, so the pose is most accurate
   relative to the thing being scored on.
4. **Start the mechanism early by time-to-arrival, then hold at a stitch point until it is ready** (section 5.2).
   Staging starts about 1.0 s of travel before the stitch point (distance = 0.7 x max speed x stage time); if the
   mechanism is not ready, the path's last leg gets a speed cap of 0.001 m/s, so the robot waits just outside the
   target and then drives in. For Queen Bee: spin the flywheel and pre-aim the turret by time-to-arrival.
5. **A superstructure state graph with measured edge costs**, searched by A*, with all routes precomputed at boot,
   a self-characterization routine that times every edge and writes the costs file, and a 3 s "future desired
   state" buffer so a button pressed early is not lost (section 6).
6. **An auto that is an interpreter, not a script.** The driver types a scoring sequence and a level sequence as two
   short strings; a repeating "next action" command plays them, retries a dropped piece, skips ahead after 12 s, and
   picks the nearest remaining floor piece greedily (section 7).
7. **Disabled-mode pre-match checks and warm-up**: the auto is rebuilt whenever a chooser changes, the pathfinder is
   run in disabled to fill its cache and warm the JIT, and the dashboard shows "near the auto start pose" (within
   0.25 m and 8 deg) (section 7.3).
8. **Simulation runs the real code paths**: a PhotonVision camera simulator writes fake Limelight NetworkTables
   entries, and a game-piece simulator drives fake beam-break sensors, so the real vision filter and the real
   game-piece tracker run unchanged in sim (section 9).

What is weaker than its reputation: no unit tests in the public repo, a superstructure A* heuristic that is not
admissible, and some unused or half-wired helpers (section 10). The estimator itself is the stock WPILib/CTRE
filter with good gates, not a custom Kalman filter.

---

## 2. File map

All paths are under `src/main/java/com/team254/`. Robot code is `frc2025/`; reusable code is `lib/`.

| Area | File | What it does |
|---|---|---|
| Entry and logging | [Robot.java][robot] | AdvantageKit logger setup (log file, NetworkTables, replay), git metadata, thread priorities, disabled-mode auto rebuild and warm-up |
| Wiring | [RobotContainer.java][rc] | Builds subsystems; picks real or sim IO; routes vision estimates into the drive's pose estimator; start-pose check |
| Shared state | [RobotState.java][rs] | Time-stamped pose history (1.0 s), gyro rate and tilt histories, measured, desired, and fused chassis speeds, mechanism positions, "exclusive tag", last accepted vision pose |
| Numbers | [Constants.java][const] | Every constant: drive limits, controller gains, vision gates, camera poses, sensor thresholds, field poses |
| Drive | [DriveIOHardware.java][drivehw] | CTRE swerve at 250 Hz odometry, Pigeon 2 rates and tilt, fused speeds, vision into the CTRE pose estimator |
| Drive | [DriveSubsystem.java][drive] | Path-following controller on its own 100 Hz thread; state standard deviations switched for disabled and enabled |
| Drive (sim) | [DriveIOSim.java][drivesim], [MapleSimSwerveDrivetrain.java][maple] | Maple-Sim physics behind the same drive interface |
| Vision | [VisionSubsystem.java][vision] | The filter: per-camera gates, single-tag gyro fusion, two-camera inverse-variance fusion |
| Vision | [VisionIOHardwareLimelight.java][visionhw], [MegatagPoseEstimate.java][mt], [FiducialObservation.java][fid], [VisionIO.java][visionio] | Reads two Limelights (MegaTag1 pose, raw fiducials, Limelight's own standard deviations) |
| Vision (sim) | [VisionIOSimPhoton.java][visionsim] | PhotonVision camera sim that writes Limelight-format entries |
| Auto-align | [AutoAlignToPoseCommand.java][align] | Simple profiled "drive straight to a pose" controller |
| Auto-align | [PathfindingAutoAlignCommand.java][pfalign] | Pathfind to a stitch point, then a short "join path" in; ready-to-score gate; staging timing |
| Driving | [DriveMaintainingHeadingCommand.java][heading] | Field-centric teleop with heading hold and heading snap to the nearest reef face |
| Superstructure | [SuperstructureStateMachine.java][ssm], [SuperstructureState.java][ssstate], [StateTransition.java][sstrans], [AStarSolver.java][astar] | Graph of elevator and wrist poses, A* over measured transition times, characterization |
| Superstructure | [transition_costs.txt][costs] | 312 measured transition times (seconds) |
| Automation | [ModalSuperstructureTriggers.java][mst] | All button and sensor triggers per driver mode: auto-stow, auto-score enable, staging, LEDs |
| Game piece | [CoralStateTracker.java][coral] | Sensor-sequenced state machine for where the coral is inside the robot |
| Controls | [ModalControls.java][modal], [ControlBoard.java][cb] | Three driver modes (CORAL, ALGAECLIMB, CORALMANUAL) that change what every button means |
| Auto | [AutoModeSelector.java][ams], [PathfindingAuto.java][pfauto], [PathfindingWarmupCommand.java][warm], [AutoFactory.java][autofac] | String-driven auto, retries, greedy pickup, warm-up |
| Path following | [lib/pathplanner/controllers/PPHolonomicDriveController.java][ppctrl] | Along-track and cross-track feedback (a modified PathPlanner controller) |
| Pathfinding | [lib/pathplanner/pathfinding/LocalADStar.java][adstar], [Pathfinding.java][pathfinding], [lib/pathplanner/commands/PathfindingCommand.java][pfcmd] | Grid AD* on a background thread, three nav grids, path cache, shortcutting, live replanning with path "markups" |
| Mechanisms | [lib/subsystems/ServoMotorSubsystem.java][servo], [MotorIO.java][motorio], [TalonFXIO.java][talonio] | One base class for every position-controlled motor; every setpoint call logged |
| Mechanisms | [ElevatorSubsystem.java][elev], [ClawSubsystem.java][claw] | Distance-sensor "safe to stow" with a speed look-ahead; debounced game-piece detection |
| Utilities | [ConcurrentTimeInterpolatableBuffer.java][buf], [MathHelpers.java][mathh], [ReefscapeUtil.java][reefutil], [CurrentSpikeDetector.java][spike], [ExponentialMovingAverage.java][ema] | Thread-safe time history, line geometry, "away from reef" check, small filters |
| Sim | [SimulatedRobotState.java][simstate] | Game-piece physics and fake sensors for intake, indexer, claw, reef contact |
| Tests | none | No `src/test` folder in the public repo (checked the full file tree). |

---

## 3. Architecture in one page

- **Command-based WPILib with AdvantageKit IO layers.** Each subsystem reads hardware only through an `XxxIO`
  interface with a hardware version and a sim version (`VisionIOHardwareLimelight` / `VisionIOSimPhoton`,
  `ClawSensorIOHardware` / `ClawSensorIOSim`, and so on) ([README][readme]). The robot code logs inputs with
  `Logger.processInputs` and can replay a log when `kIsReplay` is set ([Robot.java][robot] L100-L118).
- **One shared `RobotState`** holds everything other parts need to read: a 1.0 s pose history, 1.0 s histories of
  gyro yaw, pitch, and roll rates, tilt, and accelerations, plus the latest measured, desired, and fused chassis
  speeds, all in thread-safe holders ([RobotState.java][rs]). Mechanism subsystems publish their positions there, so
  the drive code can ask "how high is the elevator" without holding a reference to the elevator.
- **Threads and rates.** CTRE's odometry thread runs at 250 Hz with priority 99 ([DriveIOHardware.java][drivehw]
  L57, L68, L78). Path following runs in its own `Notifier` at 100 Hz (period 0.01 s) and raises itself to real-time
  priority 41 ([DriveSubsystem.java][drive] L76-L131). The main loop runs at real-time priority 2 only while enabled
  ([Robot.java][robot] L131-L179). The AD* planner runs on a daemon thread that sleeps 10 ms when idle
  ([LocalADStar.java][adstar] L432-L482).
- **Modal controls.** The driver switches between CORAL, ALGAECLIMB, and CORALMANUAL; every trigger is ANDed with
  the mode, so one button does different things per mode ([ModalControls.java][modal]).
- **One big trigger file** ([ModalSuperstructureTriggers.java][mst], about 1,200 lines) holds all automation:
  auto-stow, auto-score enable, intake handoffs, staging, LEDs. Useful as a catalog; hard to read as code.

**FTC mapping.** The Control Hub has no real-time thread priorities and every hardware call goes through one hub
lock, so Queen Bee keeps one loop (its design already says so). The parts that carry over are the IO seam, the one
shared state object with short time histories, and logging each subsystem's own loop time (254 logs
`latencyPeriodicSec` per subsystem, [VisionSubsystem.java][vision] L139-L141, [DriveSubsystem.java][drive]
L147-L148). Kinetic could show those per-subsystem times as a stacked bar.

---

## 4. Pose estimation and vision fusion

### 4.1 The estimator is the stock filter, tuned by switching its trust

254 does not write its own Kalman filter. Odometry and vision go into the pose estimator inside CTRE's
`SwerveDrivetrain` ([DriveIOHardware.java][drivehw] L92-L108), which works like WPILib's `PoseEstimator` [the CTRE
internals are UNVERIFIED; the WPILib math below is verified]. WPILib's version is a simplified Kalman filter with a
**fixed diagonal gain per axis** (x, y, heading):

- State noise per axis: `q = sigma_state^2`. Vision noise per axis: `r = sigma_vision^2`.
- Gain per axis: `K = q / (q + sqrt(q * r))`, which simplifies to **`K = sigma_state / (sigma_state + sigma_vision)`**
  (WPILib [PoseEstimator.java][wpipe] L102-L106, tag `v2025.3.2`).
- On each vision frame: look up the odometry pose at the frame's timestamp (1.5 s buffer, L45), take the twist from
  that pose to the vision pose, scale each component by `K`, apply it, and replay odometry from then to now
  (L270-L288).

254's tuning trick is to **change `sigma_state` with the robot mode** ([DriveSubsystem.java][drive] L141-L146,
L245-L257; values in [Constants.java][const] L114-L120):

| Mode | sigma x, y (m) | sigma heading (rad) | Effect |
|---|---|---|---|
| Disabled | 1.0 | 1.0 | Trusts vision strongly: the pose snaps to the camera while the robot sits on the field before the match |
| Enabled | 0.3 | 0.2 | Trusts odometry more: vision nudges, it does not jump |

Worked example: enabled, single good tag with vision sigma 0.5 m gives `K = 0.3 / 0.8 = 0.375`, so 37.5 percent
of the error is corrected per frame.

**Queen Bee mapping.** Queen Bee's `OffsetFilter` (LOCALIZATION.md section 1) is a real 3-state Kalman filter with
growing uncertainty, which is better than a fixed gain. Borrow the **mode switch**: during INIT (robot placed, not
moving) run with a large process noise so the first good Limelight fixes pull `T` onto the field fast; at START
drop to the match value. The fixed-gain formula above is also a good **fallback and a sanity check** in unit tests:
with constant noise, the steady-state Kalman gain should land near it.

### 4.2 What comes in from the Limelight

[VisionIOHardwareLimelight.java][visionhw] reads, per camera: `tv` (sees a target), the **MegaTag1** pose estimate
(`getBotPoseEstimate_wpiBlue`, which is MegaTag1 in LimelightHelpers), the raw fiducials (id, area, ambiguity), the
3D pose (for the height check), and **Limelight's own `stddevs` array** (12 numbers: MT1 x, y, z, roll, pitch, yaw,
then the same for MT2) ([VisionIO.java][visionio], indexes in [Constants.java][const] L191-L201). It also pushes the
camera's mount pose to the Limelight at startup (`camerapose_robotspace_set`). MegaTag2 indexes are defined but the
filter uses MegaTag1 only.

A "quality" number is built in [MegatagPoseEstimate.java][mt]: 1.0 when two or more tags are seen, else
`1 - ambiguity` of the single tag.

**Queen Bee mapping.** Two ideas carry over even though Queen Bee solves its own pose from tag angles (`TagSolver`,
because its tags ride tipping HIVE cells): (1) **use the camera's own noise estimate as a starting point** and scale
it, instead of inventing one; the FTC `LLResult` appears to expose MT1 and MT2 standard deviations [UNVERIFIED:
check the Limelight 3A FTC Javadoc for `getStddevMt1` / `getStddevMt2`]; (2) **send the mount pose from code**, so the
config lives in the one constants file and not only in the camera's web page. For Queen Bee the mount pose changes
with the turret and lift, which the design already handles by rebuilding the camera pose per frame.

### 4.3 The per-camera gates ([VisionSubsystem.java][vision] `processMegatagPoseEstimate`, L281-L362)

In order, with the constants from [Constants.java][const] L232-L238:

| # | Gate | Value | Why |
|---|---|---|---|
| 1 | Frame is newer than the last accepted one | timestamp > last used | Never use a frame twice |
| 2 | Single tag: every fiducial's ambiguity under the limit | 0.19 | Rejects the classic single-tag "flip" |
| 3 | Single tag: average tag area at least | 1.0 (percent of image) | Far tags are too noisy alone |
| 4 | Single tag and small tag (area under 2.0): vision yaw within 5 deg of the odometry yaw at capture time | 5 deg | A small, far tag that disagrees with the gyro is probably flipped |
| 5 | Pose is not near the field origin | distance from (0, 0) at least 1.0 m | Catches all-zero or garbage poses |
| 6 | 3D pose height near the floor | abs(z) at most 0.2 m | A robot is not floating; z error means a bad solve |
| 7 | Exclusive tag (if set) is among the seen tags | see 4.5 | Accuracy relative to the target |
| 8 | Odometry has a pose at the capture time | 1.0 s history | Needed to time-match |

Then the noise: x, y, and yaw standard deviations = Limelight's MT1 values divided by `quality`, and x and y are
both set to the larger of the two (L347-L354). Dividing by `1 - ambiguity` grows the noise smoothly as a single tag
gets more ambiguous, instead of a hard cutoff only.

### 4.4 Single tag: trust the range, not the heading (`fuseWithGyro`, L217-L279)

When MegaTag1 is rejected and only one tag is seen, 254 rebuilds the pose from the tag:

1. Skip if two or more tags (MegaTag handles that), or if the gyro yaw rate went over **5.0 rad/s at any time in the
   0.3 s before the frame** (`getMaxAbsDriveYawAngularVelocityInRange`, which scans the rate history) because the
   time match is unreliable while spinning.
2. `prior` = odometry pose at the frame's capture time (from the history).
3. Express the tag's field position in the camera's robot frame: `d = R(-theta_vision) * (p_tag - p_vision)`. This
   is the tag's offset as the camera saw it.
4. Rotate that offset by the **gyro** heading instead: `p_robot = p_tag - R(theta_gyro) * d`, heading = `theta_gyro`.
5. Noise: x = y = larger of Limelight's MT1 x and y sigmas; heading sigma = 1e6 (ignored).

So the camera supplies only the distance and direction to the tag, and the heading comes from the gyro, which is far
better than a single tag's heading. The heading noise of 1e6 makes the filter ignore the heading row entirely.

**Queen Bee mapping (high value).** This is the same rule as LOCALIZATION.md point 4, written as code. Queen Bee's
`TagSolver` can use it directly as its **single-tag mode**: solve range and bearing to one tag, place the robot with
the Pinpoint heading at capture time, and send an x/y-only update to `OffsetFilter`. The turn-rate gate maps to the
Pinpoint heading-rate history; 5 rad/s (286 deg/s) is loose for a mecanum robot with a camera on a turret, so keep
the tighter FTC values already in the notes (about 90 deg/s [est]) and also gate on **turret** rate, since the camera
rides the turret.

### 4.5 Exclusive tag ([RobotState.java][rs], [PathfindingAutoAlignCommand.java][pfalign] L612-L627, L651)

When an auto-align starts, the code looks up the scoring face's tag id (red or blue, and the opponent's when
scoring algae on their side) and sets it as the **exclusive tag**; the vision filter then rejects any estimate that
does not include that tag (gate 7 above). It is cleared when the command ends.

Why it works: the scoring error that matters is the robot's position **relative to the reef face**, not to the field
origin. A tag on that face gives the best relative fix; a tag across the field can only add field-model error.

**Queen Bee mapping.** When aiming at a goal, prefer fixes from tags near that goal (or weight them up), and log
which tag ids fed the last fix. Kinetic's Vision page could show "locked to tag N" during an align or a shot.
Because Queen Bee's tags ride tipping HIVE cells, an exclusive tag also limits the damage when some other cell has
tipped.

### 4.6 Two cameras: inverse-variance fusion (`fuseEstimates`, L41-L103)

If both cameras pass, the older estimate is first **moved forward to the newer timestamp** using odometry
(`pose_A' = pose_A transformed by (odom(t_B) - odom(t_A))`), then fused per axis:

- `x = (x_A / var_A + x_B / var_B) / (1 / var_A + 1 / var_B)`, same for y.
- Heading: if both heading variances are under 1e6, average the **unit vectors** weighted by `1 / var` and take
  the angle (`atan2` of the weighted sine and cosine sums). This avoids the wrap problem at +/-180 deg.
- New sigma: `sqrt(1 / (1 / var_A + 1 / var_B))`.

Only one fused estimate per loop reaches the pose estimator.

**Queen Bee mapping.** Queen Bee has one Limelight, but the same two tricks apply to any pair of measurements:
**move the older one to the newer time with odometry before combining**, and **average angles as unit vectors**.
The vector-average trick belongs in Queen Bee's `math` package (and its tests), and Kinetic's math helpers.

### 4.7 Fused chassis speed

[DriveIOHardware.java][drivehw] L153-L158 builds a "fused" field speed: x and y from the wheel kinematics, turn rate
from the **gyro**, with the comment that the gyro rate is trusted more than odometry. Path following and pathfinding
read this fused speed.

**Queen Bee mapping.** Pinpoint already fuses its pods with its own IMU, so its heading rate is the "gyro" value.
For shooting on the move, Queen Bee should take turn rate from Pinpoint heading rate (not from wheel encoders),
and log both so the difference is visible in Kinetic.

---

## 5. Auto-align and automated scoring

### 5.1 The simple aligner ([AutoAlignToPoseCommand.java][align])

A profiled controller on **distance to the target**, not on x and y separately:

- `driveController`: trapezoid profile on the scalar distance, max speed 3.6 m/s and accel 10 m/s^2 times a
  `constraintFactor`, P = 5.0 (`kPXYController`) ([Constants.java][const] L93-L97, L257).
- On start, the profile is seeded with the current distance and the current speed **toward** the target (projected,
  clamped to "approaching"), so it does not first slow to zero (L58-L90).
- Each loop: `v = profile_velocity * s + P * distance`, where `s = clamp(distance / 0.1 m, 0, 1)` fades the
  feedforward out in the last 10 cm (L100-L110). The velocity points along the line from robot to target.
- Heading: a separate profiled controller, P = 5.0, limited to 8.2 rad/s and 20 rad/s^2.
- Done when both are at goal: **4 cm** and **2 deg** tolerances (L87-L89, L150-L153).

**FTC mapping.** This is a ready-made "final approach" for a mecanum robot when Pedro is not running: one profile on
distance makes the robot drive a straight line to the target (x and y profiles separately drive an L-shape). The
feedforward fade near the goal removes the overshoot you get from a profile that still commands speed at arrival.

### 5.2 The pathfinding aligner ([PathfindingAutoAlignCommand.java][pfalign])

This is what the driver's "align left" and "align right" buttons run (while held, [ModalSuperstructureTriggers.java][mst]
L782-L823). It works in two pieces:

1. **Pathfind (AD*) to a stitch point** 1.0 m outside the reef face (`kAutoAlignReefBuffer`; 1.5 m in auto),
   then follow a short **join path** straight in to the scoring pose ([Constants.java][const] L881-L889). The join path
   is built from 3 or 4 waypoints along the approach line; for tall elevator poses the middle waypoint sits at 20
   percent of the way in, otherwise 60 percent (L191-L226).
2. **Constraints depend on the mechanism.** Pathfinding runs at 0.8 x max speed and 0.8 x accel, with sideways
   accel cut to 0.4 x; when the elevator is above 1.0 m ("tall") the accel drops further (x 0.45, y 0.35) and the
   join path uses 0.6 x speed and 0.3 x accel (L50-L139). A top-heavy robot gets gentler sideways accel.
3. **Path markups are recomputed live** through a callback (`IPathCallback`, L245-L471). Each loop the callback says
   whether the markup changed; if so the path is re-timed and re-trimmed to the robot's current position (section 8.2).

**Staging by time-to-arrival** (L425-L467). The mechanism's staging command is attached as an event marker on the
path at the point where the remaining distance to the stitch point equals `0.7 * v_max * t_stage`, with
`t_stage` = 1.0 s for coral, 2.0 s for the barge, 0.1 s for the short algae path. If the path is shorter than that,
staging starts at once.

**Hold at the stitch point until ready.** Until the ready-to-score gate passes, the join-path leg gets a max speed
of 0.001 m/s (a code comment admits PathPlanner cannot truly stop there). When everything is ready, the normal
join-path constraints come back and the code comment reads **"Just drive, baby."** (L404).

### 5.3 The ready-to-score gate (`poseReadyToScore`, L266-L350)

All conditions are logged by name. In **auto** the gate is skipped entirely, with a comment that the auto paths are
curated (L324-L325).

| Condition | Value | Applies to |
|---|---|---|
| Vision age (now minus last accepted vision timestamp) | at most 0.5 s | all |
| Vision accuracy (last accepted vision pose vs current pose) | at most 0.2 m | all |
| Cross-track error to the join-path line | at most 0.10 m (0.15 m algae) | all |
| Heading error vs the join path's start heading | at most 6 deg | all except barge |
| Robot-frame sideways speed | at most 0.3 m/s | all |
| Turn rate | at most 0.3 rad/s | all |
| Max abs roll rate and pitch rate over the last 0.3 s | at most 0.3 rad/s | coral only |

Plus: the stage command has finished and the superstructure reports "done staging".

**Queen Bee mapping (high value).** Queen Bee's fire gate (`notes-user-frc.md` rule 5) should add three rows from
this table: (1) **"vision agrees with odometry"** (the last accepted Limelight fix within X of the filtered pose,
[TUNE]); (2) **"vision is fresh"** (last accepted fix younger than Y, [TUNE]); (3) **"robot is not rocking"**: the
max abs pitch and roll rate from the Control Hub IMU over the last 0.3 s under a limit, which catches the moment
after a bump when the turret camera and shooter are still shaking. The hub IMU (BHI260AP on newer hubs) gives
angular velocity through the SDK `IMU` interface. Kinetic's fire-gate panel can show each condition as a lamp.

### 5.4 Auto-score and auto-stow (mechanism-level automation)

- **Auto-score enable** ([ModalSuperstructureTriggers.java][mst] L699-L718): when the superstructure reaches a
  scoreable stage state and the current state equals the desired state, the claw's position is zeroed and auto-score
  is turned on; leaving a scoreable state turns it off. After the claw has turned past -5 rotations (the coral has
  gone), a trigger moves the mechanism to a "don't knock it off" pose and marks the coral as gone (L665-L672).
- **Auto-stow** (L578-L663): after scoring, the robot stows by itself, but only when it is **away from the reef**:
  1. The two front **CANrange** time-of-flight sensors both read more than 0.43 m (0.38 m for the elevator-only
     check) **after subtracting 0.2 s of forward travel**: `range - max(0, v_forward) * 0.2 > threshold`
     ([ElevatorSubsystem.java][elev] `canStow`, thresholds in [Constants.java][const] L140-L141).
  2. The predicted pose 0.2 s ahead (forward speed only, clamped to non-negative), offset 0.6 m forward, is outside
     the reef radius 0.9604 m ([ReefscapeUtil.java][reefutil]).
  3. The robot is level: abs pitch and roll under 10 deg, debounced 0.5 s ([ElevatorSubsystem.java][elev]).
  Each auto-stow has a 3 s timeout.
- **Auto heading snap** ([DriveMaintainingHeadingCommand.java][heading] L111-L135): while holding a coral in coral
  mode, the heading controller (P = 5.0) turns the robot to face the **nearest reef face**; the driver still drives x
  and y.

**Queen Bee mapping.** Queen Bee's four wall distance sensors can drive the same "safe to move" checks: before
deploying or retracting anything that sticks out (lift, intake), require `range - v_toward_wall * t_lookahead >
clearance` on the sensor facing the motion. This uses the sensors for **safety** as well as for 1-axis pose fixes,
and it needs no new hardware. The goBILDA lasers come in the bulk read; the REV 2m sensor is an I2C read per call,
so read it only when the check is needed.

### 5.5 Choosing the target with look-ahead and hysteresis

`getClosestFace` ([SuperstructureStateMachine.java][ssm] L461-L517) picks the reef face nearest to the **predicted**
robot position, looking ahead 0 to 1 s depending on distance (`lookahead = interp(0, 1, (d - reef_radius) / 3)`),
and only switches faces when the new face is closer than **95 percent** of the current face's distance.

Prediction ([RobotState.java][rs] `getPredictedFieldToRobot`): apply the current robot-relative speed for the
look-ahead time as a twist (`pose.exp(v * t)`), which follows a curve when the robot is turning.

**Queen Bee mapping.** Use the same pattern for "which goal or FLOWER am I heading for": predicted pose with a
distance-scaled look-ahead, plus a 5 percent hysteresis so the choice does not flicker. Show the chosen target in
Kinetic.

---

## 6. The superstructure planner

### 6.1 States and graph

[SuperstructureState.java][ssstate] is an enum of 24 named (elevator height, wrist angle) pairs, including
"clearance" states (CLEAR_ELEVATOR_CROSSBEAM, CLEAR_WHEELS, CLEAR_LIMELIGHT, CLEAR_BUMPER) that exist only to pass
safely around the robot's own parts. Each state lists its allowed next states; [SuperstructureStateMachine.java][ssm]
L178-L186 turns those lists into edges.

### 6.2 Edge costs are measured, not guessed

- Costs come from [transition_costs.txt][costs]: 312 lines of `FROM,TO,seconds`, for example about 0.46 s for one
  clearance move to another. A missing edge defaults to 1.0 s (L51-L53).
- `buildCharacterizationCommand` (L392-L459) drives **every** edge in turn, times it, and **appends** the result to
  that file; an edge that does not finish within 5 s is written as 100 s (effectively forbidden).
- A* runs over the graph with edge cost = measured seconds (L222-L266); all from/to routes are **precomputed once at
  boot** into a table (L200-L215).
- When the next edge is **blocked** at run time (for example "going to a coral pose while holding algae"), a dynamic
  A* runs without the blocked edges (L268-L312, L340-L363).
- Moves run one edge at a time; when an edge's command finishes, the state is set and the next edge starts
  (`continueTransition`, L314-L379).

### 6.3 Buffered intent: the "future desired state"

If the driver asks to score before the robot holds a piece, the request is stored as a **future desired state**
that expires after **3 s** (L119-L172). When the piece arrives, the stored state is applied. This removes the "I
pressed it too early and nothing happened" feeling.

### 6.4 Note on the A* heuristic

The heuristic returns 1 for every state that is not the goal (L238, L284). Since most measured edges cost under 1 s,
this **overestimates**, so A* is not guaranteed to find the fastest route. With 24 states, plain Dijkstra
(heuristic 0) is just as fast and always optimal. Queen Bee should use heuristic 0 if it copies this.

**Queen Bee mapping.** Queen Bee's mechanisms (turret, hood, lift, intake) can collide with each other and with the
shields. The 254 pattern fits well: named poses, an allowed-transition list, measured transition times written by a
**characterization OpMode** to a file on the Control Hub, routes precomputed at INIT, and a buffered "future" request
with a short expiry. Keep the user's rule that handovers wait on **measured** positions, not timers: 254's edges end
when the move command reports done (tolerance based), which matches.

---

## 7. Autonomous: an interpreter, not a script

### 7.1 The auto language ([AutoModeSelector.java][ams], [PathfindingAuto.java][pfauto])

The driver picks on the dashboard: a starting position, a feeder strategy (ground or funnel), an "ice cream" count
(floor pieces to grab at the end), and types two strings of equal length: a **scoring sequence** (one letter per
reef branch) and a **level sequence** (one character per level; `*` marks special steps such as algae). The auto is a
`ChezyRepeatCommand` around a deferred "next action" that reads `currentStep` and builds that step's commands at run
time (L124-L243).

Adaptive behavior inside one step:

- **Retry a dropped piece** (L331-L357): racing the drive-and-score, a watcher waits 1.5 s, then if the robot has no
  coral and the superstructure is stowed (the piece was lost), it decrements the step and sets `retrying`, so the
  next feeder trip uses a "retry" path.
- **Intake while driving** (L390-L410): if the robot reaches toward the reef without a coral, the ground intake runs
  during the path until a piece is seen.
- **Time cut** (L514-L520): after 12.0 s of auto, if an L2 or L3 has been scored and a `*` step remains, jump to it.
- **Greedy pickup** (L448-L508): the "ice cream" target is the nearest remaining floor piece to the robot's current
  pose, approached facing it, and removed from the list once chosen.
- **Red is a flip** of blue poses (`FlippingUtil.flipFieldPose`).

### 7.2 Speed limits per leg

Every leg has its own `PathConstraints` as fractions of the drive limits, for example 0.7 x speed and accel for
floor pickups (L64-L79), 0.825 x speed and 1.15 x accel to the feeder ([PathfindingAutoAlignCommand.java][pfalign]
L86-L100). Accel above 1.0 x means the feeder leg was allowed to be more aggressive than the "normal" limit.

### 7.3 Pre-match: rebuild, warm up, and check ([Robot.java][robot] L181-L325)

In disabled, about once a second:

- If any chooser or the alliance changed, **rebuild the auto**, reset odometry to the auto's start pose (flipped for
  red), and schedule a **warm-up**: the same sequence run through the pathfinder only, so every leg's path lands in
  the cache and the Java code is already compiled ([PathfindingWarmupCommand.java][warm],
  [PathfindingAutoAlignCommand.java][pfalign] L662-L725).
- Re-warm the first leg from the **actual** current pose, since the robot is never placed exactly.
- Publish "Near Auto Starting Pose" (within **0.25 m and 8 deg**, [RobotContainer.java][rc] L457-L471),
  "Time Since Auto Command Not Valid", and the processed score order echoed back, so the drive team can check what
  the robot understood.
- Flush NetworkTables, and every 10 s after the robot has been enabled once, `fsync` the log files so a power cut
  does not lose them.

**Queen Bee mapping.** Queen Bee's adaptive AUTO planner already goes further (it scores options by points per
second). Borrow the **operational** pieces: (1) a compact pre-match plan the drive team can type or pick, echoed back
on the Driver Station telemetry and Kinetic; (2) rebuild the plan whenever an INIT choice changes; (3) warm up the
planner and the shot solver in INIT from the **current** pose (already recommended in `notes-practice-autos.md`);
(4) a "near start pose" lamp with 0.25 m and 8 deg as starting values [TUNE for FTC]; (5) the **lost-piece retry**
rule: if the ball count drops to zero without a shot event, redo the step; (6) a time cut that jumps to the
end-of-auto task at a fixed time.

---

## 8. Path following and pathfinding

### 8.1 Path-frame feedback ([PPHolonomicDriveController.java][ppctrl] L100-L157)

254 changed PathPlanner's holonomic controller to correct error in the **path's own frame**:

1. Rotate the target pose and the current pose by minus the path's direction of travel.
2. Along-track error (x in that frame) goes to a P controller with P = **3.0** (`kPLTEController`); cross-track
   error (y) goes to P = **6.0** (`kPCTEController`) ([Constants.java][const] L257-L260).
3. Feedforward is the path's speed along the track only; heading uses P = 5.0 plus the path's turn-rate feedforward.
4. The output is rotated back to the robot frame.

Why: being a little behind on the path costs time, but being off to the side causes collisions and missed scores,
so cross-track gets twice the gain. Separate gains are impossible with plain x/y PIDs.

The path controller also supports a **control point** offset (so the controlled point can be the scoring mechanism
instead of the robot center) and per-axis feedback overrides. In the files read, the control point is only ever set
to zero ([AutoFactory.java][autofac]); the coupling sign in L134-L135 was not checked against a derivation
[UNVERIFIED].

**FTC mapping.** Pedro Pathing already corrects in a path-relative way (translational error toward the closest
point, plus a drive error along the path, plus centripetal correction). The 254 lesson for Queen Bee and Kinetic is
the **logging**: log along-track and cross-track error separately during every path, and show cross-track error
in Kinetic's path view, because that is the number that predicts a missed shot or a wall hit.

### 8.2 Live replanning ([PathfindingCommand.java][pfcmd] L271-L540)

- Start the pathfinder from the pose **predicted 30 ms ahead** (one loop plus one planner loop) with the current
  field speed as the start velocity (L283-L307).
- Take a new path whenever the planner has one, **except within 0.5 m of the goal** (L328-L334).
- When a new path arrives, find where the robot is on it (closest point whose direction is within 90 deg of the
  robot's direction of travel, then interpolate between the two nearest points) and trim the path's start there
  (L375-L430). When only the markup changed (same geometry, new speed limits), fast-forward by the current
  trajectory time instead and start the new trajectory from the old setpoint's speed for continuity (L363-L373,
  L455-L470).
- Finished when the trajectory time is up and the robot is within **0.2 m** of the end; otherwise allow **0.25 s**
  extra (L505-L516).
- Only command zero speed at the end if the path is meant to stop, so an interrupted path can hand off smoothly to
  an align routine (L526-L533).

### 8.3 The AD* planner ([LocalADStar.java][adstar])

- Grid of **0.2 m** cells over the 16.54 m x 8.02 m field (L48-L55). `EPS = 1.0` (the "anytime" part is turned off,
  L40-L41).
- **Three obstacle grids** loaded from deploy files: auto, teleop, and "backoff" (`auto_navgrid.json`,
  `navgrid.json`, `backoff_navgrid.json`), switched by phase (L106-L110, L177-L199).
- **Path cache**: up to **120** paths keyed by (start cell, goal cell), with an optional nearby-start tolerance; a
  cached path is reused as-is only when the start speed is under **0.05 m/s**; otherwise the curve is rebuilt from
  the real start state (L44-L46, L484-L605).
- **Shortcutting by dynamic programming** (L653-L720): over the grid path's points, find the shortest chain of
  straight, collision-free segments (checks every pair, keeps the best predecessor), instead of the usual greedy
  "skip ahead while visible". This gives the true shortest polyline through those points.
- Runs on its own thread; on any exception it requests a reset and keeps going (L432-L482).

**FTC mapping.** `notes-practice-autos.md` already recommends a visibility graph over grid A* for the small FTC
field; the 254 code supports that choice and adds three details worth copying: **different keep-out maps per
phase** (auto, teleop, and backing away from a goal), the **cache keyed by start and goal** that is only reused when
the robot is nearly stopped, and the **DP shortcut** if Queen Bee ever uses a grid. Plan from the pose predicted one
loop ahead, and stop accepting new paths in the last 0.5 m (or the last ~20 in on an FTC field [est]).

---

## 9. Logging, replay, and simulation

- **AdvantageKit** logging to a `.wpilog` on the robot, NetworkTables only when not on the field (FMS attached),
  and a replay mode that reads a log and writes a `_sim` log beside it ([Robot.java][robot] L100-L118).
- **Build metadata in every log**: project, build date, git SHA, git date, branch, and "dirty" state (L82-L98).
- **Every mechanism setpoint is logged** at the call site: [ServoMotorSubsystem.java][servo] records
  `<name>/API/<method>/<arg>` for every open-loop, voltage, position, and Motion Magic call, including the profile's
  cruise velocity, accel, and jerk. So the log shows not just where a mechanism was, but what it was told to do.
- **Named reasons everywhere**: auto-align conditions, vision accept flags per camera, "BlockedTransition" messages,
  timestamps of every auto-score enable and disable.
- **Vision sim that feeds the real reader** ([VisionIOSimPhoton.java][visionsim]): PhotonVision's camera simulator
  (1280 x 800, 97.7 deg diagonal FOV, 45 fps, 20 +/- 5 ms latency, calibration error 0.35 / 0.5 px, minimum target
  1000 px) renders the reef tags from the **true** simulated pose; the results are written into the Limelight's
  NetworkTables entries in Limelight's array format, and then the **real** `VisionIOHardwareLimelight` code reads
  them. The filter under test is the real filter.
- **Game-piece sim that drives fake sensors** ([SimulatedRobotState.java][simstate]): a coral moves along the
  intake and indexer as a distance along a path at roller speed, and the sim sets the banner sensors and hall
  effects from that distance, so the real `CoralStateTracker` and triggers run in sim. Reef contact and scoring
  height are checked from the coral's 3D pose.
- **Maple-Sim** drivetrain physics behind the CTRE swerve API, with sim-only module gains ([MapleSimSwerveDrivetrain.java][maple]).
- A shell script pulls logs from the robot ([pull_latest_logs_from_rio.sh][pull]); layouts for AdvantageScope,
  Elastic, and Shuffleboard are in `layouts/`.

**Queen Bee and Kinetic mapping.**
1. Kinetic should stamp every log with the **git SHA and dirty flag** of the robot code (Gradle can write a
   `BuildConstants` class for the FTC app the same way) [check what Kinetic records today, VERIFY against
   INTEGRATION.md].
2. Log **commands, not just states**, at the IO seam: Queen Bee's IO layer can record every setpoint it sends
   (turret target, hood servo position, flywheel target), which makes "why did it do that" answerable from the log.
3. Build the **sim camera to produce `LLResult`-shaped data** (the FTC Limelight result) from the simulated pose,
   so Queen Bee's real `TagSolver` and gates run in the desktop sim. The parallel simulator research in
   `docs/research/simulators/` (`topic-vision-odom.md`) is the place to pick the renderer.
4. Drive Queen Bee's ball-count logic in sim from **fake beam-break or color-sensor values** computed from a
   simulated ball position, exactly as 254 does for coral.

---

## 10. Weak spots and quirks (honest notes)

- **No automated tests** in the public repo: no `src/test` folder at all (full tree checked). 254 relies on sim,
  logs, and practice. Queen Bee should not copy that; its pure-math pieces (filter, solver, planner) are easy to test.
- **Inadmissible A* heuristic** in the superstructure planner (section 6.4).
- **`ExponentialMovingAveragePose`** averages the heading angle as a plain number, which breaks at +/-180 deg
  ([source][emapose]); it appears unused in the files read [UNVERIFIED that it is unused everywhere].
  [CurrentSpikeDetector.java][spike] (current over a threshold for a set time) and the vendored
  [SwerveSetpointGenerator.java][ssg] also appear unused in the files read [UNVERIFIED].
- **`awayFromReef` computes and logs a "moving away" check but does not use it** in its result; only the position
  and tilt checks decide ([ReefscapeUtil.java][reefutil]).
- **The ready-to-score gate is off in auto** by design; that is a trade (speed for robustness) that works with
  hand-curated paths. Queen Bee's planner builds paths live, so it should keep the gate on in AUTO, perhaps with
  looser values.
- **MegaTag1 only.** 254 uses MT1 plus its own gyro fusion; the FTC advice in the notes (MegaTag2 with yaw fed every
  loop) is a different and also valid route. Queen Bee's own `TagSolver` sidesteps both.
- **A giant trigger file.** All automation sits in one 1,200-line class, which is hard to review. Queen Bee's
  one-state-machine house style (safe defaults, then per-state overrides) is easier to read.

---

## 11. Constants worth knowing (all from [Constants.java][const] unless noted)

| Constant | Value | Meaning |
|---|---|---|
| `kDriveMaxSpeed` | 3.6 m/s | Teleop and pathfinding top speed |
| `kMaxAccelerationMetersPerSecondSquared` (drive) | 10.0 m/s^2 | Drive accel limit used for align profiles |
| `kDriveMaxAngularRate` | 8.2 rad/s | Turn rate limit |
| `kEnabledDrive{X,Y,Rot}StdDev` | 0.3, 0.3, 0.2 | Estimator state noise while enabled |
| `kDisabledDrive{X,Y,Rot}StdDev` | 1.0, 1.0, 1.0 | Estimator state noise while disabled |
| `kPXYController`, `kPThetaController` | 5.0, 5.0 | Align controllers |
| `kPLTEController`, `kPCTEController` | 3.0, 6.0 | Path along-track and cross-track gains |
| `kHeadingControllerP` | 5.0 | Teleop heading hold |
| `kDefaultAmbiguityThreshold` | 0.19 | Single-tag reject |
| `kTagMinAreaForSingleTagMegatag` | 1.0 | Single-tag minimum area |
| `kTagAreaThresholdForYawCheck`, `kDefaultYawDiffThreshold` | 2.0, 5 deg | Small-tag yaw check |
| `kDefaultZThreshold`, `kDefaultNormThreshold` | 0.2 m, 1.0 m | Height and origin sanity checks |
| `kLargeVariance` | 1e6 | "Ignore this row" variance |
| yaw-rate gate ([VisionSubsystem.java][vision] L232-L233) | 5.0 rad/s over 0.3 s | Single-tag gyro fusion gate |
| `LOOKBACK_TIME` ([RobotState.java][rs]) | 1.0 s | Pose and IMU history length |
| `kAutoAlignReefBuffer` / `...Auto` | 1.0 m / 1.5 m | Stitch point distance |
| `kCANRangeStowThresholdMeters` | 0.43 m | Distance-sensor clearance to stow |
| `kReefRadius` | 0.9604 m | Keep-out radius |
| `kSteerJoystickDeadband` | 0.05 | Turn stick deadband |
| Odometry rate ([DriveIOHardware.java][drivehw] L57) | 250 Hz | CTRE odometry thread |
| Path follower period ([DriveSubsystem.java][drive] L88) | 0.01 s | 100 Hz controller thread |
| Banner debounce | 0.03 s | Beam-break debounce (real robot) |
| Algae detect debounce | 0.25 s (0.1 s in auto) | Game-piece-held debounce |

---

## 12. What Queen Bee and Kinetic could borrow (checklist)

Ordered by value for Queen Bee's design (turret shooter, mecanum, Pinpoint, Limelight 3A, four wall sensors,
adaptive AUTO, full auto-score in TeleOp, Pedro, Kinetic). Each item names where it would live.

| # | Borrow | Where in Queen Bee | Effort |
|---|---|---|---|
| 1 | Add **vision-agrees-with-odometry**, **vision-fresh**, and **not-rocking** (IMU pitch and roll rate max over 0.3 s) rows to the fire gate, each logged by name | fire gate / `ShotGate` | small |
| 2 | **Single-tag mode = tag range and bearing + Pinpoint heading**, x/y-only update, heading row ignored | `TagSolver`, `OffsetFilter` | small |
| 3 | **Exclusive or preferred tag** for the current goal during aim and align; log the tag ids used | vision gates, Kinetic Vision page | small |
| 4 | **Mode-switched process noise**: high during INIT so `T` snaps to the field, match value after START | `OffsetFilter` | tiny |
| 5 | **Stage by time-to-arrival**: start flywheel spin-up and turret pre-aim when the remaining path time equals the stage time; **hold at a pre-score point** until ready, then go | auto-score, Pedro callbacks | medium |
| 6 | **Mechanism pose graph** with measured transition times written by a characterization OpMode; Dijkstra (heuristic 0); routes precomputed at INIT; a **3 s buffered request** | superstructure | medium |
| 7 | **Distance-sensor clearance with speed look-ahead** (`range - v * 0.2 s > clearance`) before moving anything near a wall | wall sensor IO, mechanism interlocks | small |
| 8 | **Target choice with predicted pose and 5 percent hysteresis** | target selector | tiny |
| 9 | **Two-measurement fusion helpers**: move the older one forward with odometry; average angles as weighted unit vectors | `math` package + tests | tiny |
| 10 | **Auto operations**: echo the plan back, rebuild on any INIT change, warm up from the current pose, "near start pose" lamp (0.25 m / 8 deg starting values), lost-piece retry, a fixed-time jump to the end task | AUTO planner, Kinetic pre-match panel | medium |
| 11 | **Log setpoints at the IO seam** and stamp logs with **git SHA and dirty flag** | IO layer, Kinetic logger | small |
| 12 | **Log along-track and cross-track path error separately** | Pedro follower wrapper, Kinetic path view | small |
| 13 | **Sim camera that emits the real result type** and **sim ball sensors**, so real filters and trackers run in sim | desktop sim | medium |
| 14 | **Heading hold that waits** 0.25 s after the turn stick is released (or until the turn rate is under 10 deg/s) before latching, so the robot does not snap back ([DriveMaintainingHeadingCommand.java][heading] L85-L107) | TeleOp drive | tiny |

For Kinetic (generic, any team): per-subsystem loop-time bars; a fire-gate or ready-gate lamp panel fed by named
booleans; a "locked tag" and "last fix age / disagreement" readout on the Vision page; cross-track error on the path
view; a pre-match panel showing "plan understood", "near start pose", and "auto valid for N s"; and git SHA plus
dirty flag in every log header.

---

## Sources

All 254 files: repository `Team254/FRC-2025-Public`, branch `main`, commit `ae1aa58` (only commit). MIT license.

[readme]: https://github.com/Team254/FRC-2025-Public/blob/main/README.md
[lic]: https://github.com/Team254/FRC-2025-Public/blob/main/LICENSE
[pplic]: https://github.com/Team254/FRC-2025-Public/blob/main/PathPlanner-License.md
[wpilic]: https://github.com/Team254/FRC-2025-Public/blob/main/WPILib-License.md
[pull]: https://github.com/Team254/FRC-2025-Public/blob/main/pull_latest_logs_from_rio.sh
[costs]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/deploy/transition_costs.txt
[robot]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/Robot.java
[rc]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/RobotContainer.java
[rs]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/RobotState.java
[const]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/Constants.java
[drivehw]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/drive/DriveIOHardware.java
[drive]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/drive/DriveSubsystem.java
[drivesim]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/drive/DriveIOSim.java
[maple]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/utils/simulations/MapleSimSwerveDrivetrain.java
[vision]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/vision/VisionSubsystem.java
[visionhw]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/vision/VisionIOHardwareLimelight.java
[visionio]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/vision/VisionIO.java
[visionsim]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/vision/VisionIOSimPhoton.java
[mt]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/vision/MegatagPoseEstimate.java
[fid]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/vision/FiducialObservation.java
[align]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/commands/AutoAlignToPoseCommand.java
[pfalign]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java
[heading]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/commands/DriveMaintainingHeadingCommand.java
[ssm]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/superstructure/SuperstructureStateMachine.java
[ssstate]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/superstructure/SuperstructureState.java
[sstrans]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/superstructure/StateTransition.java
[astar]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/superstructure/AStarSolver.java
[mst]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/superstructure/ModalSuperstructureTriggers.java
[coral]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/superstructure/CoralStateTracker.java
[modal]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/controlboard/ModalControls.java
[cb]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/controlboard/ControlBoard.java
[ams]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/auto/AutoModeSelector.java
[pfauto]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/auto/PathfindingAuto.java
[warm]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/auto/PathfindingWarmupCommand.java
[autofac]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/factories/AutoFactory.java
[elev]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/elevator/ElevatorSubsystem.java
[claw]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/claw/ClawSubsystem.java
[simstate]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/simulation/SimulatedRobotState.java
[ppctrl]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/pathplanner/controllers/PPHolonomicDriveController.java
[adstar]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/pathplanner/pathfinding/LocalADStar.java
[pathfinding]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/pathplanner/pathfinding/Pathfinding.java
[pfcmd]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/pathplanner/commands/PathfindingCommand.java
[ssg]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/pathplanner/util/swerve/SwerveSetpointGenerator.java
[servo]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/subsystems/ServoMotorSubsystem.java
[motorio]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/subsystems/MotorIO.java
[talonio]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/subsystems/TalonFXIO.java
[buf]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/util/ConcurrentTimeInterpolatableBuffer.java
[mathh]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/util/MathHelpers.java
[reefutil]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/util/ReefscapeUtil.java
[spike]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/util/CurrentSpikeDetector.java
[ema]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/util/ExponentialMovingAverage.java
[emapose]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/util/ExponentialMovingAveragePose.java
[wpipe]: https://github.com/wpilibsuite/allwpilib/blob/v2025.3.2/wpimath/src/main/java/edu/wpi/first/math/estimator/PoseEstimator.java

Related Queen Bee notes (not repeated here): `docs/design/notes-practice-autos.md` (S2, 254 Tech Binder 2025),
`docs/design/notes-practice-shooting.md` (254 in 2022), `docs/design/LOCALIZATION.md` (`OffsetFilter`, `TagSolver`).
