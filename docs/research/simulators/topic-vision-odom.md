# Topic: AprilTag alignment, odometry, and positioning across simulators and literature

Research date: 2026-12-11. Scope: how FRC, FTC, and research tools track where the robot is (odometry), fix that
estimate with AprilTags and distance sensors (pose estimators), line the robot up on a target (alignment controllers),
and how simulators test all of it. It ends with what fits (a) Queen Bee's FTC desktop match sim that runs the real Java
robot code and (b) Kinetic's dashboard and simulator.

**How this file relates to the others.** The per-tool notes in this folder (`tool-*.md`) each have a section on
AprilTags and odometry. This file does not repeat their details; it compares them side by side, fills gaps (odometry
math, current WPILib and 6328 estimator code, MegaTag 1 and 2, PnP solvers, the accuracy literature, distance sensors,
alignment controllers, test metrics), and checks them against Queen Bee's existing design (`docs/design/ARCHITECTURE.md`
section 8, `notes-kinetic.md` sections 10 and 14) and Kinetic's current source.

**Tags used.** Every claim has a source link or points to a per-tool note that has one. **[ANALYSIS]** marks my own math
or judgment. **[UNVERIFIED]** marks something I could not confirm in a primary source. **[est]** marks an estimate. I
read source code on github.com and raw.githubusercontent.com through a fetch tool, read local repos with grep, and
cloned, downloaded, and ran nothing. Quotes are at most 15 words.

---

## 0. The short version

1. **Almost no simulator tests localization honestly.** xRC, MoSim, and frc2026sim have no odometry or vision at all;
   FRS has a Limelight model but a perfect gyro and no latency or Kalman filter; CTRE's swerve sim has no slip, so its
   odometry is always perfect; `virtual_robot`'s Pinpoint returns the true pose. Only PhotonVision's camera sim (corner
   noise, real PnP, latency), maple-sim (wheel slip, gyro noise), and FRS (odometry that drifts when wheels slip, but
   with a perfect gyro and no latency) make sensors wrong in realistic ways (section 7; `tool-frs.md` 2.8).
2. **The estimators teams use are simpler than "Kalman filter" suggests.** WPILib's current `PoseEstimator` and 6328's
   2025 `RobotState` both use a fixed per-axis gain `k = q / (q + sqrt(q·r))`, a 1.5 s or 2 s odometry history, and
   "move the correction back in time, then carry it forward with odometry". Neither keeps a covariance that grows and
   shrinks. Pedro's `FusionLocalizer` is a real EKF with replay (section 3).
3. **Trust models all scale with distance squared.** AdvantageKit (0.02 m × d²/n), PhotonVision's example
   ((1 + d²/30) × base), and Kinetic's `distanceScaleIn2` (46,500 in² = 30 m²) agree, and simple pinhole math explains
   why: depth error from tag size grows as d² (section 3.7).
4. **MegaTag 2 is "know your heading, solve only x and y".** It removes the single-tag flip. On a turret, the heading it
   needs is the camera's, not the robot's, and the Limelight REST API has no documented call to move the camera's
   robot-space pose at run time (section 4.6).
5. **Biggest gaps for Queen Bee's sim:** realistic Pinpoint errors at the tick and IMU level, a Limelight that outputs raw
   per-tag observations with corner noise, rolling-shutter and motion blur effects, occlusion, timing taken from a
   modeled poll thread, wall sensors modeled as cones that can be blocked by balls and robots, HIVE tags that move with
   the tilt state, and scoring the estimator with truth: ATE and RPE for accuracy, NEES for honest covariance, and a
   confusion matrix for every gate (section 9).

---

## 1. Terms in plain words

- **Pose:** where the robot is and which way it faces: (x, y, heading).
- **Odometry:** adding up small measured movements (wheel or pod turns, gyro) to track the pose. It is smooth and fast but
  drifts, because every small error is added forever.
- **Absolute fix:** a measurement of the pose against the field itself (AprilTags, a wall distance, touching a wall). It
  does not drift but is noisy, late, and sometimes wrong.
- **Pose estimator / fusion:** code that blends odometry with absolute fixes.
- **Latency compensation:** a camera frame shows where the robot was when the picture was taken, not now. The estimator
  must compare it with the odometry pose from that moment.
- **Standard deviation (std dev, σ):** how much a value usually wanders. Variance is σ². A Kalman filter weighs two
  numbers by their variances.
- **PnP (Perspective-n-Point):** solving where a camera is from known 3D points (tag corners) and where they appear in
  the image.

---

## 2. Odometry models

### 2.1 The arc update (pose exponential) every model shares

Straight-line ("Euler") steps assume the robot moved straight between reads; on curves that adds error. gm0 gives the
constant-curvature fix: with robot-frame deltas (Δx_c forward, Δx_⊥ sideways) and heading change φ, multiply by

```
[ sin φ/φ      (cos φ − 1)/φ ]
[ (1 − cos φ)/φ    sin φ/φ   ]
```

before rotating by the starting heading θ0; as φ → 0 use the limits (sin φ/φ → 1)
([gm0 odometry](https://gm0.org/en/latest/docs/software/concepts/odometry.html)). WPILib (`Pose2d.exp`), Road Runner,
and 6328 all integrate twists this way (6328: `odometryPose.exp(twist)`,
[RobotState.java](https://raw.githubusercontent.com/Mechanical-Advantage/RobotCode2025Public/main/src/main/java/org/littletonrobotics/frc2025/RobotState.java)).
**[ANALYSIS]** At a 10 ms loop the difference is tiny for normal driving; it matters when reads are slow (a 50 ms
camera-rate loop while turning) or when a sim steps at 20 ms.

### 2.2 Swerve (FRC)

- Each module reports wheel distance and steer angle; WPILib solves the over-determined chassis motion by least squares
  and integrates the twist. FRS does the same in its game and fits turn rate as
  ω = Σ(x·vy − y·vx) / Σ(x² + y²) (`tool-frs.md`).
- **Gyro overrides heading.** WPILib and 6328 take heading from the gyro and use wheels only for x and y. 6328:
  `Rotation2d angle = gyroAngle.plus(gyroOffset)`, with the offset set when the pose is reset
  ([RobotState.java](https://raw.githubusercontent.com/Mechanical-Advantage/RobotCode2025Public/main/src/main/java/org/littletonrobotics/frc2025/RobotState.java)).
- **High-rate odometry.** Phoenix 6 and AdvantageKit read modules at 250 Hz on CAN FD (100 Hz otherwise) on their own
  thread with timestamps; 6328 measured mean error 0.388 m at 50 Hz against 0.297 m at 250 Hz, and spread 0.180 m
  against 0.028 m (`tool-advantagescope.md`, `tool-vendor-sim.md`).
- **Error sources:** wheel slip under hard acceleration or pushing, wheel-radius error (6328 measures it as
  `gyroDelta·R_base / wheelDelta`, `tool-advantagescope.md`), and steer-angle error.

### 2.3 Mecanum

- WPILib builds a 4×3 inverse matrix (wheel speeds from vx, vy, ω); for the front-left wheel the row is
  `[1, −1, −(x + y)]` with the wheel's position (x, y). Forward kinematics is its Moore-Penrose pseudo-inverse, a 3×4
  least-squares map, used both for velocities and for wheel-delta twists
  ([MecanumDriveKinematics.java](https://raw.githubusercontent.com/wpilibsuite/allwpilib/main/wpimath/src/main/java/org/wpilib/math/kinematics/MecanumDriveKinematics.java)).
- **[ANALYSIS] Why FTC teams avoid drive-wheel odometry on mecanum:** rollers slip sideways by design, so strafing and
  pushing break the "wheel turn = ground distance" assumption. The four-wheel least-squares fit averages errors but cannot
  remove a slip that all wheels share. That is why FTC uses unpowered dead wheels. MoSim's mecanum model (drive along the
  45° roller, free sideways slip, wheel speed × 1/√2) shows the same physics (`tool-mosim.md`).

### 2.4 Dead wheels (FTC)

**Three wheels.** Two parallel pods at trackwidth L, one perpendicular pod at forward offset F
([gm0](https://gm0.org/en/latest/docs/software/concepts/odometry.html)):

```
φ    = (Δx_l − Δx_r) / L          heading change
Δx_c = (Δx_l + Δx_r) / 2          forward
Δx_⊥ = Δx_h − F·φ                 sideways, with the turning part removed
```

**Two wheels plus IMU** (Road Runner 1.0 quickstart). Heading comes from the IMU; each pod delta has the turning part
removed using its offset from the turn center: `parPosDelta − parYTicks·headingDelta` and
`perpPosDelta − perpXTicks·headingDelta`. Velocities use the same correction with the IMU's turn rate, and the code
unwraps the IMU rate when it jumps by more than π
([TwoDeadWheelLocalizer.java](https://raw.githubusercontent.com/acmerobotics/road-runner-quickstart/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/TwoDeadWheelLocalizer.java)).
WPILib 2027 adds `TwoDeadWheelOdometry` and `TwoDeadWheelPoseEstimator` with the same math (`tool-wpilib-maple.md`).

**goBILDA Pinpoint** (two pods plus an on-board IMU, read over I2C):
- Runs its own estimate at about 1,500 Hz (every 0.00065 s); 2,000 RPM gyro limit; quadrature decoding up to 256,000
  counts per second; factory-calibrated IMU, with a heading-error claim of 0.1% tuned down to 0.002%; it calls its
  method a "Constant Velocity Pose Estimation algorithm" but publishes no equations
  ([goBILDA product page](https://www.gobilda.com/pinpoint-odometry-computer-imu-sensor-fusion-for-2-wheel-odometry/)).
  The page lists this SKU as discontinued, with a Pinpoint V2 (3110-0002-0002) as the follow-on (same page).
- Road Runner's `PinpointLocalizer` uses the Pinpoint's own pose, not raw ticks. It returns zero velocity when the
  status is not READY, and `setPose` **re-bases a world transform instead of writing to the device**:
  `txWorldPinpoint = pose.times(txPinpointRobot.inverse())`
  ([PinpointLocalizer.java](https://raw.githubusercontent.com/acmerobotics/road-runner-quickstart/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PinpointLocalizer.java)).
  This is the same rule as Queen Bee's "never rewrite the Pinpoint in play" (`ARCHITECTURE.md` section 8).
- I2C read time per `update()` on a Control Hub: **[UNVERIFIED]**; measure it. Bulk reads do not cover I2C devices
  ([loop-time cookbook](https://arushyadlapati.github.io/cookbook/improving_loop_times/improving_loop_times.html)
  explains bulk reads for hub data).

**SparkFun OTOS** (optical mouse-style sensor plus IMU): "Tracking Accuracy: 3-5%", 2.5 m/s, 10 to 27 mm working
height (10 mm for FTC tiles), 20,000 frames per second
([SparkFun product page](https://www.sparkfun.com/sparkfun-optical-tracking-odometry-sensor-paa5160e1-qwiic.html),
[docs](https://docs.sparkfun.com/SparkFun_Optical_Tracking_Odometry_Sensor/hardware_overview/)). It has separate linear
and angular scalars; SparkFun says to calibrate the angular scalar first
([calibration tutorial](https://learn.sparkfun.com/tutorials/calibrating-your-odometry-sensor/all?print=1)). A claimed
scalar limit of 0.872 to 1.127 is from a forum post **[UNVERIFIED]**.

### 2.5 How odometry errors grow [ANALYSIS]

| Error | Effect after driving distance s | Example |
|---|---|---|
| Pod scale error k (wrong wheel diameter, worn tread) | Position error k·s along that pod's axis | 1% over 10 m of driving = 10 cm |
| Heading error δψ (IMU scale, slip in turns) | Sideways error ≈ s·δψ for later travel | 1° then 3 m straight = 5.2 cm |
| IMU scale error e over total turning Θ | δψ = e·Θ | 0.1% over 10 full turns = 3.6°; 0.002% = 0.07° |
| Pod offset error δF | Fake sideways pod motion δF·φ in every turn | 5 mm over 10 turns = 31 cm of false pod travel; it largely cancels over full spins in place but not over partial turns while driving |
| Pod lift or bounce (bump, collision) | A burst of missing counts | Not modeled by any sim found; FRS "beaching" is the nearest (`tool-frs.md`) |
| Read latency τ while moving at v | Pose is v·τ old | 1.5 m/s × 10 ms = 1.5 cm |

The IMU scale row is why the Pinpoint's heading calibration matters more than its position math: heading error turns
into position error on every later meter.

---

## 3. Pose estimators

### 3.1 WPILib `PoseEstimator` (current `main`)

From [PoseEstimator.java](https://raw.githubusercontent.com/wpilibsuite/allwpilib/main/wpimath/src/main/java/org/wpilib/math/estimator/PoseEstimator.java):

1. Keeps 1.5 s of odometry poses (`BUFFER_DURATION = 1.5`) in a time-interpolating buffer.
2. Gain per axis, from state std devs q and vision std devs r (both squared first):
   `m_vision_k[row] = m_q[row] / (m_q[row] + Math.sqrt(m_q[row] * r[row]))`. This is the steady-state gain of a
   continuous filter with A = 0 and C = I. If q = 0 the gain is 0.
3. `addVisionMeasurement(pose, t)`: silently drops t older than the buffer; looks up the estimate at t (odometry at t plus
   the last earlier correction); innovation = vision pose − that estimate; scales x, y, and heading separately by the
   gains (no twist or exponential map in the current code); stores the result keyed by t; then
   `m_visionUpdates.tailMap(timestamp, false).entrySet().clear()`, which **throws away any already-applied correction
   newer than t**.
4. Each `update`, the newest stored correction is carried forward: the odometry change since its time is added to the
   stored vision-corrected pose (`visionPose.plus(delta)`).

**History.** The 2021 WPILib docs described the estimators as using an Unscented Kalman Filter
([2021 docs](https://docs.wpilib.org/en/2021/docs/software/advanced-controls/state-space/state-space-pose_state-estimators.html));
current docs and code use the odometry-plus-gain design. The exact release that switched is **[UNVERIFIED]** (the 2023
docs no longer mention a UKF). The docs' tuning advice: very large vision heading std dev, small gyro std dev, and vision
x and y std devs scaled by distance; example values 0.05 m / 5° (state) and 0.5 m / 30° (vision) in Java
([WPILib pose estimators](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html)).

**What it is not [ANALYSIS]:** it has no covariance that shrinks after a good fix or grows while driving blind. A fix
right after another fix gets the same weight as one after 20 s of odometry. That is why teams change the vision std devs
per frame (section 3.7): it is the only knob.

### 3.2 6328's 2025 `RobotState`

From [RobotState.java](https://raw.githubusercontent.com/Mechanical-Advantage/RobotCode2025Public/main/src/main/java/org/littletonrobotics/frc2025/RobotState.java):

- Two poses: `odometryPose` (dead reckoning) and `estimatedPose` (what the robot uses); 2.0 s history
  (`poseBufferSizeSec = 2.0`); odometry q std devs (0.003, 0.003, 0.002).
- Vision: rewind the estimate to the capture time with the odometry transform, apply the per-axis gain (same formula as
  WPILib), then replay forward: `estimatedPose = estimateAtTime.plus(scaledTransform).plus(sampleToOdometryTransform)`.
  Unlike WPILib, it does not discard newer corrections.
- **Single-tag tx/ty fix for close alignment:** average the four corner angles, build the camera-to-tag vector from the
  tag distance, rotate through the known tag pose, and **replace heading with the gyro's**. Stale after 0.2 s, and
  latency-compensated by adding the odometry change since capture.
- **Close-range blend:** near the scoring target the tag-relative pose takes over from the global estimate, with the blend
  weight falling linearly between 24 in and 36 in.

### 3.3 Pedro `FusionLocalizer` and Kinetic's `KineticPoseEstimator`

- **Pedro 3** (`tool-path-tools.md`, source linked there): a real EKF. Odometry steps drive the prediction, process noise
  grows with distance moved (not time), each vision frame is applied at its capture time and later odometry is replayed,
  Joseph-form covariance update, NaN axes skipped, **no outlier gate**.
- **Kinetic** (local `Kinetic-Dashboard/robot/src/com/kinetic/KineticPoseEstimator.java` at `4049688`): a 100 Hz ring
  buffer for `bufferSeconds` (1.5 s), the same `g = q / (q + sqrt(q·r))` gain, and named rejections: STALE,
  TOO_OLD_FOR_BUFFER (also catches a capture time on the wrong clock), OUT_OF_ORDER, JUMP (with recovery), and more.
  Kinetic **rejects** an out-of-order frame where WPILib would instead discard the newer correction. SHADOW mode
  publishes what it would do.

### 3.4 Queen Bee's design, as written

`ARCHITECTURE.md` section 8: Pinpoint backbone never rewritten in play; a 3-state Kalman filter (`OffsetFilter`) on the
odometry-to-field offset, with process noise growing with distance driven and angle turned; Limelight fixes matched to
odometry **and** turret angle and lift height at capture time; named reject reasons; wall sensors as 1-axis updates;
contact anchors; a SHADOW `KineticPoseEstimator` cross-check; Pedro gets a slewed offset. **[ANALYSIS]** This already
sits closer to Pedro's EKF than to WPILib's fixed gain, which is the better choice: the offset's covariance can grow
during blind driving, so the first fix after a long gap is trusted more than the tenth fix in a row.

### 3.5 Full filters and the literature

| Approach | Math | Who uses it | Cost per update | Limits |
|---|---|---|---|---|
| Hard reset to vision | pose := vision pose | Many simple FTC autos | Trivial | Every vision error becomes a pose jump; paths jerk |
| Fixed complementary blend | pose += α·(vision − pose) | FRS has none; Limelight IMU assist uses alpha 0.001 for its IMU blend ([MT2 docs](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2)) | Trivial | No latency handling unless added; α hand-tuned |
| Steady-state per-axis gain plus history | k = q/(q+√(qr)); rewind, correct, carry forward | WPILib, 6328, Kinetic | O(log n) lookup | No growing or shrinking covariance; per-frame r is the only knob |
| EKF with replay | P grows with motion; K = PHᵀ(HPHᵀ+R)⁻¹; Joseph form; replay odometry after a late fix | Pedro 3, Queen Bee `OffsetFilter` (planned) | O(k) per fix, k = loops since capture (about 3 to 10) | Must keep P honest (section 8); needs a gate |
| Exact out-of-sequence update | Corrects using cross-covariance instead of replay | Tracking literature: Bar-Shalom, IEEE TAES 38(3), 2002, doi 10.1109/TAES.2002.1039398 ([record](https://search.isc.ac/inventory/49/835031.htm)) | O(1) | Exact only when the late fix is within one step back (per [MIT summary](https://dspace.mit.edu/bitstream/1721.1/110955/1/1.g001800.pdf)); replay is simpler at FTC rates |
| UKF | Sigma points through nonlinear model | WPILib before about 2023 | ~2n+1 model runs | More code than a 3-state problem needs |
| Particle filter | Many weighted pose guesses | Abbas et al. used 10,000 particles with a Gaussian-process tag error model ([Sensors 2019](https://pmc.ncbi.nlm.nih.gov/articles/PMC6960891/)) | High | Too heavy for a Control Hub loop; useful offline |

**[ANALYSIS]** For a 3-state offset at 100 Hz with fixes at about 20 to 50 Hz, an EKF with replay costs microseconds.
The extra cost of a growing covariance over the fixed gain is negligible, and the benefit is real.

### 3.6 Outlier gates

Every tool found gates with fixed thresholds: tag count, ambiguity over 0.3 (AdvantageKit) or 0.7 (Limelight example),
height |z| over 0.75 m, outside the field, spin over 360 deg/s (MT2 example), distance over 3 (MT1 example, units not
stated) ([MT1 docs](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization),
`tool-advantagescope.md`). Pedro has none. **None found uses a statistical gate.** The standard one is the squared
Mahalanobis distance d² = νᵀS⁻¹ν (ν = innovation, S = HPHᵀ + R), compared with a chi-square limit (for 2 degrees of
freedom, 9.21 rejects about 1% of good fixes) [ANALYSIS; the χ² test itself is standard, see
[IFAC 2002](https://folk.ntnu.no/skoge/prost/proceedings/ifac2002/data/content/02779/2779.pdf)]. It adapts by itself: a
small jump is rejected when the filter is confident, and a large one is accepted after long blind driving. Queen Bee's
`POSE_JUMP` (about 0.3 m with an escape after N agreeing frames) is a fixed-threshold version of this.

### 3.7 Vision trust (std dev) models

| Source | Formula |
|---|---|
| Limelight MT1 example | (0.5, 0.5, 9999999) fixed ([MT1](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization)) |
| Limelight MT2 example | (0.7, 0.7, 9999999) fixed; spin over 360 deg/s rejected ([MT2](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2)) |
| WPILib docs | 0.5 m, 0.5 m, 30° example; "scale by distance" ([docs](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html)) |
| AdvantageKit template | 0.02 m and 0.06 rad × avgDist² / tagCount × camera factor; MT2 halves linear, ignores angle (`tool-advantagescope.md`) |
| PhotonVision example | (4, 4, 8) one tag, (0.5, 0.5, 1) several, × (1 + d²/30); one tag beyond 4 m rejected (`tool-vendor-sim.md`) |
| FRC 4206 | Vision heading std dev 99999 (gyro owns heading) (`tool-frc4206.md`) |
| Kinetic | `multiTagScale` 0.25, `distanceScaleIn2` 46,500 in² (= 30 m², so the PhotonVision form) (`notes-kinetic.md` section 10) |
| Limelight itself | Publishes a 12-number `stddevs` array (MT1 and MT2), method not documented (`tool-vendor-sim.md`) **[UNVERIFIED how computed]** |

**Why d² [ANALYSIS].** A pinhole camera with focal length f pixels sees a tag of size S at depth Z as w = f·S/Z pixels.
Solving for depth, Z = f·S/w, so a pixel error σ_w gives σ_Z = Z²·σ_w / (f·S). Sideways error is only σ_x = Z·σ_u / f.
Example: a Limelight 3A at 640 px wide and 54.5° horizontal FOV
([3A specs](https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-3a)) has f ≈ 320 / tan(27.25°)
≈ 621 px. With a 0.10 m tag and 0.5 px width noise: σ_Z ≈ 1.8 cm at 1.5 m and 7.2 cm at 3 m, while sideways error at
1.5 m is about 1.2 mm (1.5 × 0.5 / 621). So: depth error dominates and grows as d², the error is long and thin along the line of sight
(a full 2×2 covariance rotated to the bearing is more honest than equal x and y), and multi-tag solves help mostly by
adding a wide baseline. Multi-tag also uses triangulation between tags, which grows only as d (the idea behind Queen
Bee's `TagBearingFix`).

---

## 4. AprilTag pose solving

### 4.1 Detection and cameras

- **Limelight 3A:** OV5647 color **rolling shutter**, 640×480 at 90 fps sensor mode; AprilTag pipelines 1280×960 at 20
  fps or 640×480 at 50 fps (both 2× downscaled); FOV 54.5° × 42°; USB-C; no latency figures published
  ([3A docs](https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-3a)).
- **FTC VisionPortal (webcam on the Control Hub):** decimation and pose-solver choice exist as CPU tools; no published
  frame-rate or latency numbers; one webcam may stop streaming above about 640×360 in YUY2, and high MJPEG resolutions
  may crash the Control Hub
  ([VisionPortal CPU page](https://ftc-docs.firstinspires.org/apriltag/vision_portal/visionportal_cpu_and_bandwidth/visionportal-cpu-and-bandwidth.html)).
  Since SDK 10.0, `setCameraPose` lets the SDK report `detection.robotPose`; the docs warn its frame may differ from the
  field and IMU frames and say to test accuracy
  ([AprilTag localization](https://ftc-docs.firstinspires.org/en/latest/apriltag/vision_portal/apriltag_localization/apriltag-localization.html)).

### 4.2 One tag: IPPE and the flip

IPPE solves a flat square analytically and **always returns two poses with their reprojection errors**; it is about 50
to 80 times faster than OpenCV's default solver for squares and is built into OpenCV
([Collins and Bartoli, IJCV 2014](https://link.springer.com/10.1007/s11263-014-0725-5),
[code](https://github.com/tobycollins/IPPE)). The two answers are mirror tilts of the tag. PhotonVision reports
**ambiguity = best error / alternate error**; near 1 means it cannot tell which is right (`tool-vendor-sim.md`). When the
tag is small or seen nearly head-on the two errors are close, and the wrong pick moves the robot pose by a lot, usually
in heading and sideways. That is the "flip" teams gate on.

### 4.3 Several tags: SQPnP and MegaTag 1

- **SQPnP** casts PnP as a quadratic program and finds the global optimum quickly; it is OpenCV's `SOLVEPNP_SQPNP`
  ([Terzakis and Lourakis, ECCV 2020](https://www.ecva.net/papers/eccv_2020/papers_ECCV/papers/123460460.pdf),
  [code](https://github.com/terzakig/sqpnp)). PhotonVision uses it for multi-tag (no second answer, so no ambiguity)
  (`tool-vendor-sim.md`).
- **MegaTag 1** combines all visible tags; the docs say it is more stable as the combined target grows, but warn that
  if all keypoints are coplanar a flip is still possible. Example filter: reject 0 tags, and for one tag reject ambiguity
  over 0.7 or distance over 3
  ([MT1 docs](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization)). The
  exact solver is not published **[UNVERIFIED]**.

### 4.4 Heading-constrained solves

| Method | What it assumes | What it solves | Source |
|---|---|---|---|
| **MegaTag 2** | Robot yaw given every frame (`SetRobotOrientation`); camera pose in robot space configured | Position only; no flip; "excellent" single-tag results claimed, no numbers given | [MT2 docs](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2) |
| PhotonVision `CONSTRAINED_SOLVEPNP` | Robot flat on the floor; heading prior | Minimizes corner reprojection error | `tool-vendor-sim.md` |
| PhotonVision `PNP_DISTANCE_TRIG_SOLVE` | Gyro heading | Distance and angles to the best tag by trigonometry | `tool-vendor-sim.md` |
| 6328 tx/ty | Gyro heading at capture time; tag pose known | Average of 4 corner angles plus distance, rotated through the tag pose | [RobotState.java](https://raw.githubusercontent.com/Mechanical-Advantage/RobotCode2025Public/main/src/main/java/org/littletonrobotics/frc2025/RobotState.java) |
| Queen Bee `TagBearingFix` | Camera yaw known; 2 or more tags | Least-squares crossing of bearing lines; range from angular spacing, not tag size, so independent of pitch and tag height | Local `logic/vision/TagBearingFix.java` |

**[ANALYSIS] Trade-off.** All heading-constrained methods turn a heading error δψ into a sideways error of about
Z·δψ (1° at 2 m = 3.5 cm). That is small when heading comes from a good IMU (Pinpoint), and it removes the flip and
most of the depth noise. This is why every serious FRC setup gives heading to the gyro and x and y to the tags.

### 4.5 What the accuracy literature says

Abbas et al. (Sensors 2019, Vicon ground truth, 30 to 70 cm range): the camera's viewing angle (yaw) is the main error
source; looking at the tag's center gave about 1.0 cm (x) and 0.4 cm (y) mean error, while a fixed oblique view gave
errors near 18 to 20 cm at 20 cm off-axis; accuracy falls with distance; corrections cut x error at 70 cm from 4.4 cm to
0.8 cm ([PMC full text](https://pmc.ncbi.nlm.nih.gov/articles/PMC6960891/)). **[ANALYSIS]** These short ranges and
large errors come from their camera and setup; the transferable lessons are the shape (error rises with distance and
obliqueness) and their method: fit a pose-dependent error model from data rather than guessing std devs.

### 4.6 A camera on a turret (Queen Bee's case)

- **The problem.** Limelight's botpose uses a fixed robot-to-camera pose from its web UI. When the turret turns, that
  pose is wrong (`notes-kinetic.md` section 9 and gap G5). The REST API lists `/update-robotorientation` (robot yaw and
  rates) but **no endpoint to set the camera's robot-space pose at run time**
  ([REST API](https://docs.limelightvision.io/docs/docs-limelight/apis/rest-http-api)).
- **The MT2 trick [ANALYSIS, needs a bench test].** Configure the Limelight's "robot space" as the turret frame (camera
  pose relative to the turret axis), and send turret world yaw (robot heading + turret angle) as the "robot yaw". MT2
  then returns the turret axis position; subtract the rotated turret offset to get the robot center. The lift changes
  the camera height, so the configured height is wrong whenever the lift is not at its configured position. This is the
  same idea as Queen Bee's plan to send the camera heading.
- **Timing.** The yaw must match the frame's capture time; on the 3A, orientation goes over a blocking HTTP POST
  (`tool-vendor-sim.md`), so it arrives late, and a fast-slewing turret makes the yaw wrong by
  (turret rate × delay). At 360 deg/s and 30 ms that is 10.8°, or 38 cm sideways at 2 m [ANALYSIS]. That is why
  Queen Bee's design solves from raw per-tag observations with its own `MechanismHistory` and gates on
  `TURRET_MOVING_TOO_FAST`.
- **Motion blur and rolling shutter [ANALYSIS].** Image smear ≈ ω·t_exposure·f pixels. With the 3A's f ≈ 621 px, a
  4 ms exposure, and a combined robot-plus-turret rate of 3 rad/s, that is about 7.5 px, far more than a typical 0.5 px
  corner noise. A rolling shutter also reads rows at different times, so a turning camera skews the tag. Both argue for
  short exposure and a turn-rate gate. The sim should model both (section 9).

### 4.7 Latency

Limelight reports `cl` (capture latency) and `tl` (pipeline latency); the FTC `Limelight3A` driver polls HTTP on its own
thread and stamps results when parsed, not when captured (`tool-vendor-sim.md`). Capture time is therefore
**receive time − (cl + tl) − transfer time − half the poll period on average** [ANALYSIS]; the transfer and poll parts
must be measured. 1757's shooter numbers (30 ms vision + 20 ms mechanism) are in `notes-practice-shooting.md` section
7.2.

### 4.8 Visual-inertial alternatives

QuestNav streams a Meta Quest headset's visual-inertial pose to an FRC robot over NetworkTables, with a latency getter
([Chief Delphi thread](https://www.chiefdelphi.com/t/questnav-the-best-robot-pose-tracking-system-in-frc/476083),
[API doc](https://marsprogramming.github.io/MARSLib/javadoc/gg/questnav/QuestNav.html)). I found no measured accuracy or
latency figures for it; commenters raised drift and latency questions. Independent tests of the headsets themselves
against motion capture exist ([arXiv 2412.06116](https://arxiv.org/abs/2412.06116v1)). FTC legality was not checked
[UNVERIFIED]: see the BIOBUZZ game manual's robot control system and electronics rules before considering a headset or
any other coprocessor. Listed for completeness.

---

## 5. Distance sensors

- **REV 2m Distance Sensor:** ST VL53L0X time-of-flight, up to 2 m, millimeter resolution
  ([REV docs](https://docs.revrobotics.com/rev-crossover-products/sensors/2m-distance-sensor)); 25° field of view, and
  sunlight reduces maximum range
  ([REV application examples](https://docs.revrobotics.com/rev-crossover-products/sensors/2m-distance/application-examples)).
  Community reports: a 50 mm target read 31 to 47 mm, and practical range is often quoted as about a quarter of rated
  ([FTC forum](https://ftc-community.firstinspires.org/t/rev-robotics-2m-distance-sensor/1183)), which is anecdotal.
  The VL53L0X timing budget and the SDK driver's default ranging mode are **[UNVERIFIED]** (the ST page did not load);
  measure the read time and the update rate on the hub.
- **No FTC or FRC sim found models distance sensors.** No tested FTC "wall re-localization" recipe turned up either
  (forum advice leans on touch sensors or bumping a wall).

**Measurement model for a wall update [ANALYSIS].** Sensor at robot-frame mount m, axis angle β; wall with unit normal
n and offset c (points p on the wall satisfy n·p = c). With robot pose (x, y, θ), the sensor position is
p_s = p + R(θ)·m and the angle between the sensor axis and the wall normal is α.

```
narrow beam:  r̂ = (c − n·p_s) / cos α
H (x, y)    = −nᵀ / cos α           (one row: a 1-axis update along the wall normal)
H (θ)       = −n·(dR/dθ · m) / cos α  +  (c − n·p_s)·tan α / cos α
```

Two facts follow. (1) Near square (α ≈ 0) the reading depends on heading only through the lever arm m, so it is a clean
1-axis position fix. (2) A 25° cone does not behave like a narrow beam: if |α| is under the 12.5° half-angle, part of
the spot lies along the wall normal, and the returned distance sits somewhere between the perpendicular distance and the
beam-center distance. Which one the VL53L0X reports (nearest, peak, or average of the spot) is **[UNVERIFIED]**. Queen
Bee's 15° "nearly square" gate fits this. The cone also catches balls on the floor and nearby robots, which is why
Queen Bee's `BLOCKED` rule (reading much shorter than predicted) matters.

---

## 6. Alignment controllers

| Controller | Law | Who | Notes |
|---|---|---|---|
| Camera-angle P | steer = Kp·(−tx) ± min command outside a ±1° deadband; drive = Kp·(−ty); Kp −0.1, min 0.05 | [Limelight tutorial](https://docs.limelightvision.io/docs/docs-limelight/tutorials/tutorial-aiming-and-ranging) | Needs no pose. Stops up to about 1° off; no saturation or lost-target handling |
| Drive-to-pose (profiled) | Error = current relative to target; 1-D trapezoid along the line to the target; PID on distance (kP 1.8) + profile velocity × feedforward scaler that fades from 1 at 5 cm to 0 at 1 cm; heading by profiled PID (kP 5, kD 0.5); tolerances 1 cm and 1°; driver input blends in; profile resets if off by 0.3 m or 15° | 6328 [DriveToPose.java](https://raw.githubusercontent.com/Mechanical-Advantage/RobotCode2025Public/main/src/main/java/org/littletonrobotics/frc2025/commands/DriveToPose.java) | Profile constraints shrink as the elevator rises (sqrt of extension): tip-safe alignment |
| Tag-relative pose blended near goal | Global pose far away, tx/ty tag pose under 24 in, linear blend to 36 in | 6328 RobotState (section 3.2) | Removes global map errors at the one place they matter |
| Three separate PIDs | x, y, θ each PID; hand-written angle wrap | FRC 4206 2024 (`tool-frc4206.md`) | Wrap gaps found |
| Line-of-sight feedforward + PD | ω = ψ̇_LOS + Kp·err + Kd·(ψ̇_LOS − ω) | FRS aim brain (`tool-frs.md`) | Best for aiming while driving |
| Turret yaw-rate feedforward | add −(chassis yaw rate) to the turret | MoSim docs (`tool-mosim.md`) | Keeps the camera and shooter on target while turning |
| Hold point | Pedro's follower holds the end pose | `tool-path-tools.md` | Uses whatever pose the localizer gives |

**[ANALYSIS] Pose-based versus image-based.** Pose-based (drive-to-pose) lets the robot plan, avoid obstacles, and
align when the tag is out of view, but inherits all pose error. Image-based (tx, ty) is immune to map error but only
works while the tag is in view and gives no path. The 6328 pattern (global pose to get close, tag-relative pose
blended in for the last 30 cm) gets both. For Queen Bee: the FLOWER dock (`DockController`, last 80 mm at 0.2 to 0.25
m/s) fits this pattern with wall sensors and the frame stop as the close-range reference, and the turret aim fits the
FRS line-of-sight law plus MoSim's yaw-rate feedforward.

---

## 7. How simulators test localization today

| Tool | Odometry in sim | Vision in sim | Latency | Tests offered |
|---|---|---|---|---|
| FRS | Wheel-slip drift, perfect gyro, Euler steps | Pinhole corners, raycast occlusion, ~70° facing cutoff, min pixels, biggest tag only, distance from pixel table | None seen | Seeded "troll" faults: tracking lost, battery death (`tool-frs.md`) |
| xRC | None; scripts read true pose | None | None | None (`tool-xrc.md`) |
| MoSim | None; true pose from physics | None | None | None (`tool-mosim.md`) |
| frc2026sim | None (point robot) | None; align is a 0.5 s delay | None | None (`tool-frc2026sim.md`) |
| CTRE swerve sim | Ideal: no slip or scrub, so odometry is perfect | n/a | CAN timing | None (`tool-vendor-sim.md`) |
| maple-sim | Slip; encoders drift toward motor speed while skidding; gyro 2% velocity error, drift (scales with dt, not √dt), impact kicks | Through PhotonVision sim | Loop rate | Noisy module positions API (`tool-wpilib-maple.md`) |
| PhotonVision sim | n/a | Corner noise avg + N·std in a random direction, real IPPE and SQPnP, FOV and min area, 1.5 s pose and camera-transform history, **no occlusion** | Gaussian latency, frame period, exposure | Field2d with visible tags (`tool-vendor-sim.md`) |
| WPILib sim | Kinematic only | n/a | None | `SimHooks` deterministic stepping (`tool-wpilib-maple.md`) |
| `virtual_robot` (FTC) | Pinpoint returns true pose; dead-wheel ticks rebuilt from pose | `getDetections()` returns null | None | None (`tool-ftc-sims.md`) |
| Webots / vr_physics | n/a | Camera noise, "Recognition" mode | vr_physics: fixed 10 ms IMU latency | (`tool-ftc-sims.md`) |
| AdvantageKit replay | Replays logged inputs | Replays logged frames | Logged | Change estimator code, replay, compare; deterministic (`tool-advantagescope.md`) |
| **Kinetic sim** (local source, `4049688`) | True pose `Field/Truth`; optional `Sim/odometryDrift` as a random walk added to x and y | Pinhole, 65° incidence cutoff, all corners in image, min area, range; **noise added to the tag pose, not corners** (range × (1 + N·1.5%·d/60 in), sideways by pixel noise ÷ f, yaw noise 0.5° + d/100); MT1 pose 2× noisier plus 3° heading; 3A preset 0.4 px, 50 fps, 20 ± 2 ms | Exposure/2 + Gaussian latency | Seeded generators; `SimFusionTest`, `VisionPoseTest` |

**[ANALYSIS] What is missing everywhere:** odometry errors at the sensor level (pod scale, offset, lift, IMU scale and
bias), occlusion plus corner-noise PnP together, motion blur and rolling shutter, poll-thread timing, moving tags, range
sensors, and any score of the estimator against truth beyond eyeballing traces.

---

## 8. Comparison: which approach for which job

| Need | Cheapest that works | Best fidelity | Why |
|---|---|---|---|
| Odometry in sim | Truth + random-walk drift (Kinetic today) | Pod ticks from truth through slip, scale, offset, lift, quantization, then the real Pinpoint math; IMU with scale, bias walk, √dt noise | Fusion only gets tested if odometry is wrong the way real odometry is wrong |
| Vision in sim | Pose-level noise with σ ∝ d² (Kinetic today) | Corner noise + real PnP + occlusion + blur (PhotonVision plus FRS) | Pose-level noise cannot produce flips or oblique-view bias |
| Estimator on robot | Fixed gain + history (WPILib) | EKF with replay + Mahalanobis gate (Pedro + gate) | Covariance that grows during blind driving; adaptive gating |
| Trust model | (1 + d²/30)·base | Fitted from logged residuals versus distance, angle, tag count (Abbas-style) | The d² shape is physical; the constants are camera-specific |
| Heading | Gyro only (everyone) | Gyro, plus tags only with wide-baseline multi-tag (Queen Bee: tags 9 in apart) | Single-tag heading is the noisiest output |
| Alignment | tx P-control | Profiled drive-to-pose + close-range tag blend | Works with and without the tag in view |

---

## 9. Recommendations

### 9a. Queen Bee's FTC desktop match sim (real Java robot code)

1. **Keep truth and sensors apart.** The sim plant owns the true pose; every sensor IO reads truth and adds its own
   errors. Robot code never sees truth (only the test harness and Kinetic's `Field/Truth`).
2. **Pinpoint sim at the tick level.** Make pod counts from the true chassis motion (reverse of the two-wheel math,
   section 2.4, as `virtual_robot` does in `tool-ftc-sims.md`), then add: pod scale error (seeded, about ±0.5% [est]),
   offset error, quantization to counts, sideways scrub on each pod, and bursts of lost counts on bumps and collisions.
   Model the IMU heading as truth × (1 + scale error) + bias random walk + white noise with σ·√dt. Run a Pinpoint-like
   integrator in sim substeps (the device runs at about 1.5 kHz), report READY or not, and deliver values with a modeled
   I2C read time. Seed from one RNG.
3. **Limelight sim that outputs what the 3A outputs.** Serve per-tag results (corner pixels, tx, ty, tag IDs, `cl`,
   `tl`) through a fake REST server on a modeled poll thread, so Queen Bee's own `LimelightGeometry` and `TagBearingFix`
   do the solving. Inside the sim: project the 4 corners of each tag from the camera pose at capture time (turret angle
   and lift height from history), add corner noise (PhotonVision form), drop tags that are occluded (FRS-style raycast
   against the HIVE, FLOWERs, and robots), edge-on (over about 65 to 70°), too small, or partly out of frame; smear
   corners by ω·t_exp·f and skew them by row read time (rolling shutter); optionally compute MT1 and MT2 botposes with a
   separate sim solver for comparison topics. Do not reuse Queen Bee's solver inside the sim, or the sim agrees with
   itself.
4. **Move the HIVE tags with the HIVE.** Tag poses come from the HIVE tilt state each frame; frames taken mid-tilt must
   exercise `TAG_ON_MOVING_CELL`.
5. **Wall sensors as cones.** Cast about 5 to 9 rays across the 25° cone, take the nearest or an average (make it a
   setting until measured, section 5), add distance-scaled noise and dropouts, and let balls, robots, the HIVE, and
   FLOWERs block them. Charge their read time to the loop.
6. **Timing from models, not luck.** Use the sim clock for everything; charge each device's read cost to the loop
   (`tool-ftc-sims.md` idea 1); inject random latency spikes and dropped frames.
7. **Score the estimator with truth in JUnit:**
   - **ATE** (RMS of position error after alignment) and **RPE** (error in motion over a fixed window, a drift measure)
     ([TUM benchmark tools](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/tools)). For Queen Bee, skip alignment:
     the field frame is known, so raw RMS error is the right number.
   - **NEES** = eᵀP⁻¹e over many seeded runs; the average should be near 3 for a 3-state filter. Above means
     over-confident, below means too cautious ([IFAC 2002](https://folk.ntnu.no/skoge/prost/proceedings/ifac2002/data/content/02779/2779.pdf),
     [arXiv 1807.08855](https://arxiv.org/pdf/1807.08855), which also tunes filters automatically from NEES).
   - **Gate confusion matrix:** for each `RejectReason`, count rejected-but-good and accepted-but-bad frames using truth.
   - **Pose error at the moment of each shot**, since that is what costs points.
8. **Scenario list:** shove from the side mid-path; pods lifted on a bump; turret slewing at full speed while frames
   arrive; tags occluded by a robot for 3 s; HIVE tilting; Limelight reboot (no frames for 2 s); latency spike to 150
   ms; Pinpoint not READY at start; IMU scale error at the limit; a wall sensor blocked by a ball. Each should end with
   pose error under a stated bound and the right reject reasons logged.
9. **Calibrate the sim from the robot, once.** Fit the corner-noise std dev and latency from a stationary log; fit the
   trust model σ(d) from logged residuals; measure Pinpoint and wall-sensor read times. Label every unmeasured number
   as an estimate in the sim config.

### 9b. Kinetic's dashboard and simulator

1. **Traces with roles:** truth (sim only), odometry, fused, raw, accepted, and rejected vision poses, each color-coded
   (AdvantageScope's pattern, `tool-advantagescope.md`). Kinetic already publishes `Field/Truth`; add role tagging for a
   team's own fused pose (gap G9).
2. **Draw uncertainty as an ellipse,** from the 2×2 position covariance (eigenvectors and square roots of
   eigenvalues), not a circle. Depth error is long along the line of sight (section 3.7).
3. **Moving camera support (gap G5):** accept a per-frame robot-to-camera transform, draw the frustum in 3D, and use it
   in the Vision page's checks.
4. **Range sensors on the field (gap G10):** draw the cone and the reading, colored accepted or rejected, with the
   reason.
5. **Sim camera fidelity levels:** keep today's fast pose-level noise as level 1; add level 2 with corner noise, a
   pure-Java IPPE (for one tag) and Gauss-Newton refine (for several), so flips and ambiguity appear; add occlusion,
   motion blur, and rolling-shutter options. Per `notes-kinetic.md`, the `--sim-camera` presets are estimates; label
   them so in the app.
6. **Odometry error model in the sim:** replace or extend `Sim/odometryDrift` (a random walk in x and y) with pod scale,
   IMU scale and bias, and slip, so the drift has the right shape (it grows with turning and distance, not time).
7. **Estimator tools:** add a Mahalanobis gate option to `KineticPoseEstimator`; show NEES and innovation plots on the
   Vision page; a "fit trust model" button that regresses squared residuals against d² from a recording (needs truth or
   a stationary robot).
8. **Accuracy test page:** Kinetic's existing `AccuracyTest.tsx` and `visionAccuracy.ts` could report ATE and the per-
   distance error curve in the same units as the sim tests, so robot and sim numbers line up.
9. **Alignment tuning:** a drive-to-pose panel showing the profile, the feedforward scaler radii, and the tolerances
   (6328's parameters as defaults), with a sim profile that runs it against the noisy pose.

---

## 10. Open items

- Pinpoint I2C read time, its exact estimation algorithm, and the V2's changes **[UNVERIFIED]**.
- What distance the VL53L0X reports inside its cone, its timing budget, and the FTC SDK driver's mode **[UNVERIFIED]**.
- Limelight 3A latency, MT1 and MT2 solvers, and how its `stddevs` are computed **[UNVERIFIED]**.
- Whether a Limelight pipeline setting can change the camera's robot-space pose at run time over `/update-pipeline`
  **[UNVERIFIED]**; if so, the MT2 turret trick gets simpler.
- The WPILib release that replaced the UKF estimator **[UNVERIFIED]**.
- OTOS scalar limits **[UNVERIFIED]**.
- No source found for FRC 1690's skid detection or FRC 971's EKF localizer; both are often cited but I could not read
  them here.

---

## 11. Sources

Primary code and docs:
- WPILib `PoseEstimator.java`: https://raw.githubusercontent.com/wpilibsuite/allwpilib/main/wpimath/src/main/java/org/wpilib/math/estimator/PoseEstimator.java
- WPILib `MecanumDriveKinematics.java`: https://raw.githubusercontent.com/wpilibsuite/allwpilib/main/wpimath/src/main/java/org/wpilib/math/kinematics/MecanumDriveKinematics.java
- WPILib pose estimators (current): https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html
- WPILib pose estimators (2021, UKF): https://docs.wpilib.org/en/2021/docs/software/advanced-controls/state-space/state-space-pose_state-estimators.html
- 6328 `RobotState.java` (2025): https://raw.githubusercontent.com/Mechanical-Advantage/RobotCode2025Public/main/src/main/java/org/littletonrobotics/frc2025/RobotState.java
- 6328 `DriveToPose.java` (2025): https://raw.githubusercontent.com/Mechanical-Advantage/RobotCode2025Public/main/src/main/java/org/littletonrobotics/frc2025/commands/DriveToPose.java
- Road Runner `TwoDeadWheelLocalizer.java`: https://raw.githubusercontent.com/acmerobotics/road-runner-quickstart/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/TwoDeadWheelLocalizer.java
- Road Runner `PinpointLocalizer.java`: https://raw.githubusercontent.com/acmerobotics/road-runner-quickstart/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PinpointLocalizer.java
- gm0 odometry: https://gm0.org/en/latest/docs/software/concepts/odometry.html
- goBILDA Pinpoint: https://www.gobilda.com/pinpoint-odometry-computer-imu-sensor-fusion-for-2-wheel-odometry/
- SparkFun OTOS: https://www.sparkfun.com/sparkfun-optical-tracking-odometry-sensor-paa5160e1-qwiic.html ;
  https://docs.sparkfun.com/SparkFun_Optical_Tracking_Odometry_Sensor/hardware_overview/ ;
  https://learn.sparkfun.com/tutorials/calibrating-your-odometry-sensor/all?print=1
- REV 2m Distance Sensor: https://docs.revrobotics.com/rev-crossover-products/sensors/2m-distance-sensor ;
  https://docs.revrobotics.com/rev-crossover-products/sensors/2m-distance/application-examples ;
  forum https://ftc-community.firstinspires.org/t/rev-robotics-2m-distance-sensor/1183
- Limelight MegaTag 1: https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization
- Limelight MegaTag 2: https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2
- Limelight REST API: https://docs.limelightvision.io/docs/docs-limelight/apis/rest-http-api
- Limelight 3A: https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-3a
- Limelight aiming and ranging: https://docs.limelightvision.io/docs/docs-limelight/tutorials/tutorial-aiming-and-ranging
- FTC AprilTag localization: https://ftc-docs.firstinspires.org/en/latest/apriltag/vision_portal/apriltag_localization/apriltag-localization.html
- FTC VisionPortal CPU and bandwidth: https://ftc-docs.firstinspires.org/apriltag/vision_portal/visionportal_cpu_and_bandwidth/visionportal-cpu-and-bandwidth.html
- FTC loop-time cookbook: https://arushyadlapati.github.io/cookbook/improving_loop_times/improving_loop_times.html
- QuestNav: https://www.chiefdelphi.com/t/questnav-the-best-robot-pose-tracking-system-in-frc/476083 ;
  https://marsprogramming.github.io/MARSLib/javadoc/gg/questnav/QuestNav.html

Papers:
- Collins and Bartoli, "Infinitesimal Plane-Based Pose Estimation", IJCV 109(3), 2014: https://link.springer.com/10.1007/s11263-014-0725-5 ; https://github.com/tobycollins/IPPE
- Terzakis and Lourakis, "A Consistently Fast and Globally Optimal Solution to the PnP Problem", ECCV 2020: https://www.ecva.net/papers/eccv_2020/papers_ECCV/papers/123460460.pdf ; https://github.com/terzakig/sqpnp
- Abbas et al., "Analysis and Improvements in AprilTag Based State Estimation", Sensors 2019: https://pmc.ncbi.nlm.nih.gov/articles/PMC6960891/
- Bar-Shalom, "Update with Out-of-Sequence Measurements in Tracking: Exact Solution", IEEE TAES 38(3), 2002: https://search.isc.ac/inventory/49/835031.htm ; discussion https://dspace.mit.edu/bitstream/1721.1/110955/1/1.g001800.pdf
- NEES consistency test: https://folk.ntnu.no/skoge/prost/proceedings/ifac2002/data/content/02779/2779.pdf ; https://arxiv.org/pdf/1807.08855
- ATE and RPE (TUM RGB-D benchmark): https://cvg.cit.tum.de/data/datasets/rgbd-dataset/tools
- VR headset tracking accuracy: https://arxiv.org/abs/2412.06116v1

Local sources (read with grep, not modified):
- Kinetic `robot/sim/src/com/kinetic/sim/SimCamera.java`, `KineticSim.java`, `robot/src/com/kinetic/KineticPoseEstimator.java` at commit `4049688` (2026-12-09).
- Queen Bee `docs/design/ARCHITECTURE.md` section 8; `logic/vision/TagBearingFix.java`; `logic/field/WallRanging.java`.

Per-tool notes in this folder (each has its own source list): `tool-frs.md`, `tool-xrc.md`, `tool-frc2026sim.md`,
`tool-frc4206.md`, `tool-mosim.md`, `tool-advantagescope.md`, `tool-wpilib-maple.md`, `tool-path-tools.md`,
`tool-vendor-sim.md`, `tool-ftc-sims.md`.
