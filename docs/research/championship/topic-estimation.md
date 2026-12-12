# Topic: sensor filtering and state estimation at championship level, and what Queen Bee should do

Status: RESEARCH NOTE, 2026-12-11. Nothing was cloned, built, or run. Code was read on github.com and
raw.githubusercontent.com, and the FTC SDK Javadoc was read on javadoc.io. This note builds on the six source notes
in this folder (`source-1678.md`, `source-254.md`, `source-2910.md`, `source-4414-site.md`, `source-4414-falcon.md`,
`source-peers.md`). It does not repeat Queen Bee's own spec (`../../design/LOCALIZATION.md`) or the simulator run's
estimator survey (`../simulators/topic-vision-odom.md`, sections 3 to 5 and 9b). Where an idea is already in one of
those files, this note points to it in one line and moves on.

**Marks.** [UNVERIFIED] = could not confirm from a primary source. [VERIFY] = Queen Bee should check it on the
hardware or in the current library. [ANALYSIS] = my own math or reasoning, not a team's claim. [est] = an estimate.
[TUNE] = set on the robot. Code quotes are under 15 words; everything else is described in my own words.

---

## 0. The short version

1. **Top teams do not rely on filter math [ANALYSIS].** 1678, 254, 4414, and (in effect) 2910 all ran the stock fixed-gain
   pose estimator or no estimator at all. 6328 wrote its own, but it is the same fixed-gain formula. The full EKF is
   971's, and 971 itself stepped back to a simpler filter in 2025. What separated the good code from the weak code
   was **(a) which frames they refused, (b) how they set trust per frame and per phase of play, and (c) time
   matching**, not the filter type (section 2).
2. **Queen Bee's planned `OffsetFilter` is already stronger than every championship estimator read here** on four
   points: covariance that grows with motion, a statistical (Mahalanobis) gate, capture-time matching that includes
   the turret, and one update rule for every sensor. No team read here has a statistical gate. Keep the design
   (section 3, rank 1).
3. **New facts from the FTC SDK Javadoc (Hardware 10.3.0), which close several open [VERIFY] items:**
   `LLResult` has `getCaptureLatency`, `getTargetingLatency`, `getControlHubTimeStampNanos`, `getTimestamp`,
   `getStddevMt1`, `getStddevMt2`, `getBotposeTagCount`, `getBotposeAvgDist`, and `getBotposeSpan`.
   `FiducialResult` has `getTargetCorners`, `getTargetArea`, and **no-crosshair** angle getters, but **no ambiguity
   getter**. `GoBildaPinpointDriver` has `setYawScalar` (its own doc says tuning it should be unnecessary, with a
   10-turn test), and `resetPosAndIMU` takes about 0.25 s with the robot still. The REV 2m sensor exposes
   `didTimeoutOccur` but **no signal-strength getter** (section 4).
4. **One borrow from the earlier notes does not fit Queen Bee's wiring:** the mecanum skid fit from 3476 needs drive
   encoders, and Queen Bee's drive encoders are not wired (`PORT-MAP.md` Robot Check row 3.x; the Control Hub's
   `frontLeft` encoder port carries the turret Through Bore). Slip and push detection should use Pinpoint against
   the drive command instead (section 9).
5. **Top new recommendations** (section 12 has the full list with effort and doc targets):
   - Build the Limelight capture time from `getControlHubTimeStampNanos` and the two latency getters, log it beside
     today's staleness formula, and let FieldLab test FL-LOC-3 pick one.
   - Feed `TagSolver` the **no-crosshair** angles (or the corners), so a crosshair offset set in the Limelight web UI
     cannot bias the solve.
   - Add `TILTED` and an **IMU burst mode**: on a Pinpoint `BUMP`, read the hub IMU every loop for 0.5 s, and
     raise the filter's process noise in proportion to the tilt and the odometry step while tilted (section 7.2).
     Do not copy 6328's step scaling blindly: 6328 scales driven swerve wheels, which over-count on a bump, while
     Pinpoint's unpowered pods under-count when lifted.
   - Raise `OffsetFilter`'s position floor from 1 mm to about the tag-map bias (about 5 mm), because 30 frames a
     second of the same tags are not independent.
   - Treat the flywheel's speed dip as a game-piece sensor, with a held-for-time rule (254's spike detector shape),
     and size the S2 break-beam debounce from measured pulse widths, with asymmetric rising and falling times
     (1678, 2910).
   - Test every time-out in the ball tracker every loop, not only when a sensor changes (Queen Bee's own rule; 254
     gets the same effect by calling its tracker's setters from every subsystem `periodic()`, section 10.1).

---

## 1. Licenses of what was read

| Source | License | What we may do |
|---|---|---|
| FRC 1678 C2026-Public | none of its own (GitHub: NOASSERTION); stock WPILib BSD notice | ideas only |
| FRC 254 FRC-2025-Public | MIT | ideas; short code with notice (we do not copy code anyway) |
| FRC 2910 2026CompetitionRobot-Public | MIT (also carries 254 and 6328 MIT, WPILib BSD, AdvantageKit GPL-3.0) | ideas; never paste AdvantageKit |
| FRC 4414 | 2026 code not public; binder site has no license; FalconDashboard fork has no license | ideas from posts only |
| FRC 6328 RobotCode2026Public | MIT | ideas |
| FRC 971 971-Robot-Code | Apache-2.0 | ideas |
| FRC 3476 FRC-2026-Public | BSD-3-Clause | ideas |
| FRC 4481 2026-robot-public | robot code cites WPILib BSD; `lib/` cites GPL-3.0 | math re-derived only |
| FRC 1114 2026-Simbot-Tim | MIT | ideas |
| FTC 8393, FTC 16379 | FTC SDK template license only | ideas |
| WPILib `PoseEstimator`, `Debouncer` | BSD | ideas |
| FTC SDK Javadoc (javadoc.io, Hardware 10.3.0) | API documentation | method names only |

Details and links are in each source note, section 1.

---

## 2. What each team actually runs (from the code)

| Team | Estimator | Time matching | Vision trust (std dev) | Gates | Odd or weak |
|---|---|---|---|---|---|
| **1678** (2026, swerve, one Limelight 4) | CTRE drivetrain's built-in fusion; WPILib-style fixed gain per axis ([Drive.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/Drive.java)) [CTRE internals UNVERIFIED] | 1.5 s pose history (WPILib) | x, y = base × average tag distance; base 0.3 normal, 0.1 while aiming, 0.02 after the bump in auto; heading never ([CameraSubsystem.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/bases/CameraSubsystem.java), [CamerasConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/vision/CamerasConstants.java)) | pitch under 5 deg (debounced 0.1 s); null, zero x or y, or no tags | no frame-is-new check, so a slow camera's frame is fused several times; no jump, distance, or rate gate (`source-1678.md` 5.3) |
| **254** (2025, swerve, Limelights) | CTRE built-in, WPILib-style fixed gain ([DriveIOHardware.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/drive/DriveIOHardware.java)) | 1.0 s `RobotState` history (CTRE estimator buffer 1.5 s, separate); two cameras moved to a common time by odometry before averaging | Limelight's own MT1 std devs divided by quality (1 for 2+ tags, else 1 − ambiguity); state std devs 1.0 when disabled, 0.3 / 0.2 enabled ([VisionSubsystem.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/vision/VisionSubsystem.java), [Constants.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/Constants.java)) | 8 gates: new frame, ambiguity 0.19, area 1%, small-tag yaw within 5 deg, not at origin, height 0.2 m, exclusive tag, history exists | the pose EMA filter averages heading without wrap-around ([ExponentialMovingAveragePose.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/util/ExponentialMovingAveragePose.java), read this pass, lines 23 to 28) |
| **2910** (2026, swerve, Limelight) | none: the newest pose wins; vision hard-resets translation every loop a tag is seen ([RobotState.java](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotState.java#L91)) | none (their own TODO says so) | none | none, except a shot-burst latch that stops resets while feeding | range from tag pixel height via a 10-point table; `tx` divided by a measured 1.21 (`source-2910.md` 4.2) |
| **4414** (2026 Championship winner, [2026cmptx_f1m3](https://www.statbotics.io/match/2026cmptx_f1m3); code not public) | WPILib `SwerveDrivePoseEstimator` (Chief Delphi post 107) | WPILib time-interpolating buffers for gyro and turret angle | [UNVERIFIED] | inside the field, flat on the floor, not moving or turning fast [thresholds UNVERIFIED] | localization reportedly failed in an Einstein match (post 47) |
| **6328** (2026) | own code, same fixed-gain formula, two poses (raw odometry and estimate) ([RobotState.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/src/main/java/org/littletonrobotics/frc2026/RobotState.java)) | 2.0 s buffers; rewind, correct, replay (lines 187 to 246, read this pass) | 0.01·d²/n² (x, y), 0.03·d²/n² heading for multi-tag only; odometry 0.003, 0.003, 0.002 | 0.5 m outside the field, height −0.5 to 1.0 m, ambiguity ratio 0.4 decided by gyro | odometry x and y scaled by tilt (section 7) |
| **971** (2024 and 2025) | 2024: 12-state hybrid EKF with replay; 2025: a 6-state Kalman filter, plus a weighted-average option (`source-peers.md` 3.1c) | 2024 applies the correction now, using the state at capture time for the expected measurement | heading 0.06 rad, range 0.5 m, skew 0.3, × min(1, d²), × (1 + |speed|) | named reasons; yaw gate 5 deg in auto, 30 deg in teleop; range 5 m | the most complete filter read, and the team simplified it the next year |
| **3476** (2026) | WPILib-style; plus a skid detector and drift-rate meter | WPILib | base(n)·d^p(n)/n²: one tag (2, 2, none) with p = 4 | ambiguity 0.05, off field | (`source-peers.md` 3.1d, 3.1g) |
| **1114** (2026) | WPILib-style | WPILib | Limelight MT2 std devs × 0.35 (× 0.3 or 0.75 with 3+ tags) | numbered reject ladder: turn rate 60 deg/s, one tag, height, off field, distance 5.5 m, heading 25 deg | one rung can never run (ordering bug) |
| **4481** (2026, turret) | WPILib-style | WPILib | base·d (multi), base·2d (single), halved for a preferred tag; range from tag area | ambiguity ratio 0.5 | (`source-peers.md` 3.1e) |
| **FTC 8393** (DECODE, turret Limelight 3A, Pinpoint) | blend with trust 0.5 at most every 5 s | none needed: corrects only when drive and turret are still for 0.2 s, averaging 4 frames | fixed | still, within 48 in of (-24, 0) (a circle of radius 48 in) | the conservative FTC baseline (`source-peers.md` 3.1h) |
| **Queen Bee (plan)** | 3-state error-state Kalman filter on the odometry-to-field offset (`LOCALIZATION.md` 7) | odometry and turret and lift histories; correction applied now through `H_cap` | from `TagSolver`'s own covariance plus timing and backlash terms, then floors | 16 named tag reasons, a jump gate, a chi-square gate, and an escape | not built yet |

**The pattern [ANALYSIS].** Seven of the nine FRC entries use one formula, the fixed per-axis gain. The differences
are all in the columns to the right of it. That tells Queen Bee where to spend effort: on gates, trust, and timing,
which its spec already does in depth, and on measuring (FieldLab) rather than on a fancier filter.

---

## 3. The math, in plain words

### 3.1 The linear Kalman filter in one dimension

Think of one axis, say the robot's x. The filter keeps two numbers: the best guess `x` and how unsure it is, the
variance `P` (a standard deviation squared).

```
predict (every loop):   x <- x + (odometry step)          P <- P + Q        (Q = how much odometry can be wrong this step)
update (a measurement z with variance R):
                        K = P / (P + R)                                     (the gain: 0 = ignore z, 1 = jump to z)
                        x <- x + K (z - x)                 P <- (1 - K) P
```

Two things fall out. First, the gain is large when the filter is unsure (big `P`) and small when it is sure.
Second, `P` shrinks with each update and grows only through `Q`. In Queen Bee, `Q` grows with distance driven and
angle turned (`LOCALIZATION.md` 7.2), so a robot that drives 10 m without seeing a tag becomes unsure, and the
first tag it sees pulls hard.

**Worked example [ANALYSIS, using Queen Bee's starting values].** After 10 m with no fix, the along-track sigma is
0.015 × √10 = 47 mm, so `P` = 0.00225 m². A tag fix at 2 m has a sigma of about 18 mm (`LOCALIZATION.md` 8.5), so
`R` = 0.000324 m².

| Frame | `P` before (sigma) | `K` | `P` after (sigma) |
|---|---|---|---|
| 1st | 47 mm | 0.87 | 17 mm |
| 2nd | 17 mm | 0.47 | 12 mm |
| 3rd | 12 mm | 0.32 | 10 mm |
| about the 10th | about 6 mm | about 0.1 | about 5.5 mm |

### 3.2 The fixed-gain version (WPILib, CTRE, 6328, and most teams above)

WPILib's estimator does not track `P`. It picks one gain per axis from two standard deviations: the odometry's
(`sigma_q`) and the camera's (`sigma_r`). The code computes `q / (q + sqrt(q·r))` with `q` and `r` as variances,
which simplifies to

```
K = sigma_q / (sigma_q + sigma_r)
```

([WPILib PoseEstimator.java, v2026.2.1](https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/estimator/PoseEstimator.java);
6328's [RobotState.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/src/main/java/org/littletonrobotics/frc2026/RobotState.java)
lines 212 to 227 use the same closed form.)

**Where it comes from [ANALYSIS].** For a value that only drifts (no dynamics) and is measured directly, the
continuous-time Kalman filter settles at `P = sqrt(q·r)`. Plugging that into `K = P / (P + r)` gives the formula
above. So the fixed gain is "the Kalman gain the filter would reach if odometry noise and camera noise never
changed." Its weakness is the table in 3.1: the fixed gain gives frame 1 and frame 10 the same weight.

**How teams patch that weakness.** They change the numbers per frame or per phase:

| Team | Patch | Gain it produces [ANALYSIS] |
|---|---|---|
| 1678 | camera sigma 0.3·d normally, 0.1·d while aiming, 0.02·d after the bump; odometry sigma 0.1 m [CTRE default UNVERIFIED] | at 2 m: 0.14, 0.33, 0.71 (`source-1678.md` 5.2) |
| 254 | odometry sigma 1.0 when disabled, 0.3 when enabled | disabled with camera 0.5 m: 0.67; enabled: 0.375 |
| 6328 | tiny odometry sigma (3 mm), camera 0.01·d² | one tag at 2 m: 0.07 per frame; at 50 frames a second the error halves in about 0.2 s |

1678's "after the bump" setting is a hand-made version of the 3.1 table: odometry just went bad, so the next frames
should pull hard. A real Kalman filter does that by itself if the bump raises `P` (Queen Bee's `BUMP` term in
`LOCALIZATION.md` 6.2 and the `inflate(reason)` borrow in `source-1678.md` 5.2).

### 3.3 Complementary filters (a fixed blend)

A complementary filter is the fixed gain written per time instead of per frame:

```
x <- x + alpha (z - x),     alpha = 1 - exp(-dt / tau)
```

FTC 11138 Penumbra uses tau = 1 s (`notes-practice-autos.md` 3.1); at 15 frames a second, alpha = 0.065. 971's
2025 weighted-average option blends each frame in with weight 0.01 (`source-peers.md` 3.1c). FTC 8393 uses 0.5, but
only once every 5 s while still.

**Link to the Kalman filter [ANALYSIS].** For a drifting value with process noise density `q` and measurement noise
`r`, the continuous Kalman filter's steady gain is `sqrt(q/r)`, so the matching time constant is
`tau = sqrt(r/q)`. A complementary filter is a Kalman filter that was told the noise never changes. It is the right
tool where that is true: the classic case is blending a gyro (good short-term) with an accelerometer's tilt (good
long-term). On Queen Bee the hub IMU already does that on its own chip, so Queen Bee needs no hand-written
complementary filter for tilt.

### 3.4 Extended and unscented Kalman filters

- **EKF.** When the motion or the measurement is not a straight line in the state (rotations are not), the EKF uses
  the slope (Jacobian) at the current guess. Queen Bee's `F` (heading error swings the position) and `H_cap` (a fix
  taken a moment ago) are exactly that (`LOCALIZATION.md` 7.2, 7.3).
- **UKF.** Instead of slopes, it pushes 2n + 1 sample points through the real function (7 points for 3 states) and
  measures the spread. WPILib's estimators used a UKF around 2021, then moved to the fixed gain
  (`../simulators/topic-vision-odom.md` 3.1). **No 2025 or 2026 championship code read here uses a UKF.**
- **Why Queen Bee does not need a UKF [ANALYSIS].** The hard nonlinear part, turning tag image angles into a pose,
  is already done by `TagSolver`'s Gauss-Newton solve (3 iterations, `LOCALIZATION.md` 8.5). That is an iterated
  solve of the measurement, which is what makes an EKF accurate in the first place. What is left for the filter is a
  nearly linear 3-state problem, where an EKF and a UKF give the same answer and the EKF is cheaper.
- **971's 2024 shortcut matches Queen Bee's.** 971 formed the expected measurement from the state at capture time
  and applied the correction at the current time, to save CPU (`source-peers.md` 3.1c). Queen Bee's `H_cap` rule is
  the same idea with the motion since capture carried in the matrix. This is an independent confirmation from a top
  team that "apply now, matched to then" is good enough.

### 3.5 Statistical gates (Mahalanobis distance)

`d2 = nu^T S^-1 nu`, with `S = H P H^T + R`, measures the surprise of a measurement in units of its expected
spread. Queen Bee already rejects at the 99.7% chi-square limit (`LOCALIZATION.md` 7.4). **Of all the teams in
section 2, none uses this test** (also noted in `../simulators/topic-vision-odom.md` 3.6). They use fixed distance
gates or none.

**Why it matters [ANALYSIS, same numbers as 3.1].** Right after a lock (`P` sigma 17 mm, `R` sigma 18 mm), `S` sigma
is 25 mm per axis, so the 1-value limit (3 sigma) refuses a jump over about 75 mm. After 10 m blind, `S` sigma is
50 mm and the limit is about 150 mm. The gate loosens exactly when the robot is lost and tightens when it is sure.
A fixed 0.30 m jump gate (Queen Bee's `POSE_JUMP`) rarely binds after a lock; it is the backstop for a broken `P`.

---

## 4. FTC facts checked this pass (FTC SDK Javadoc, Hardware 10.3.0)

All from javadoc.io pages for the FTC `Hardware` artifact, version 10.3.0. Queen Bee targets a newer SDK
(`ARCHITECTURE.md` mentions SDK 12) [VERIFY the same methods exist there; they are additive in practice].

| Class | Method (verified) | Use for Queen Bee |
|---|---|---|
| [`LLResult`](https://javadoc.io/static/org.firstinspires.ftc/Hardware/10.3.0/com/qualcomm/hardware/limelightvision/LLResult.html) | `getCaptureLatency()`, `getTargetingLatency()` (both ms), `getParseLatency()` | capture time (section 5) |
| | `getControlHubTimeStampNanos()`, `getTimestamp()` (Limelight's own monotonic clock), `getStaleness()` (units and reference not stated on the page) | `frameKey` = `getTimestamp()`; hub time base |
| | `getStddevMt1()`, `getStddevMt2()` (x, y, z, roll, pitch, yaw) | log beside `TagSolver`'s covariance (closes the [VERIFY] in `source-254.md` 4.2 and `source-peers.md` 3.1f) |
| | `getBotposeTagCount()`, `getBotposeAvgDist()`, `getBotposeAvgArea()`, `getBotposeSpan()` | logging and the Kinetic Vision page |
| | `getTxNC()`, `getTyNC()` (from the principal pixel) | see 6.2 |
| [`LLResultTypes.FiducialResult`](https://javadoc.io/static/org.firstinspires.ftc/Hardware/10.3.0/com/qualcomm/hardware/limelightvision/LLResultTypes.FiducialResult.html) | `getTargetCorners()`, `getTargetArea()`, `getTargetXDegreesNoCrosshair()`, `getTargetYDegreesNoCrosshair()`, `getTargetXPixels()`, `getSkew()` (marked not recommended) | corners for a range cross-check (2910's table); no-crosshair angles for `TagSolver` |
| | **no ambiguity getter** | 254's and 6328's ambiguity gates do not port; Queen Bee's residual gate and heading prior cover the flip (6.3) |
| [`GoBildaPinpointDriver`](https://javadoc.io/static/org.firstinspires.ftc/Hardware/10.3.0/com/qualcomm/hardware/gobilda/GoBildaPinpointDriver.html) | `setYawScalar(double)`, `getYawScalar()`; the page says tuning should be unnecessary and describes a 10-turn check | 7.3 |
| | `resetPosAndIMU()`: about 0.25 s, robot must be still; `recalibrateIMU()` the same | confirms `LOCALIZATION.md` 6.1's reset-at-INIT-confirm plan (closes part of 20.2) |
| | `getFrequency()` (900 to 2000 Hz healthy), `getLoopTime()` (500 to 1100 healthy, units not stated on the page) | `PINPOINT_RATE` alert can check both |
| | `update(ReadData)`: only `ONLY_UPDATE_HEADING` listed as supported | the full `update()` is the normal read |
| | `getDeviceStatus()` not shown with its values on that page | [VERIFY the status enum in the SDK source] |
| [`Rev2mDistanceSensor`](https://javadoc.io/static/org.firstinspires.ftc/Hardware/10.3.0/com/qualcomm/hardware/rev/Rev2mDistanceSensor.html) | `didTimeoutOccur()`, `getDistance(unit)`; no signal-rate, timing-budget, or profile setter listed | 8.2 |

The Limelight FTC programming guide ([docs.limelightvision.io FTC programming](https://docs.limelightvision.io/docs/docs-limelight/apis/ftc-programming))
lists only a subset of these; the Javadoc is the better reference.

---

## 5. Latency compensation: buffers, capture time, and duplicates

### 5.1 What the teams do

| Team | History | Capture time from | Duplicate frames |
|---|---|---|---|
| 1678 | 1.5 s (WPILib) | Limelight timestamp [UNVERIFIED exact field] | **not checked**: the latest result is added every loop (`source-1678.md` 5.3) |
| 254 | 1.0 s `RobotState` history (CTRE estimator buffer 1.5 s, separate); a gyro-rate history scanned over the 0.3 s before each frame | Limelight timestamp | rejected if not newer than the last used |
| 6328 | 2.0 s pose and rotation buffers; a camera pose function of time for the camera on the intake pivot | camera timestamp | buffer-based |
| 4414 | WPILib time-interpolating buffers for gyro and turret angle | camera timestamp | [UNVERIFIED] |
| 971 2024 | 200 samples | message time; frames "from the future" and "too old" are named rejects | named reasons |
| 2910 | none | none | none |
| Queen Bee | `OdomHistory` and `MechanismHistory`, 128 slots, 1.5 s | `readNs` minus staleness and both latencies, plus a trim | `DUPLICATE` by `frameKey` |

**What a duplicate costs [ANALYSIS].** With a fixed gain `K`, fusing the same frame `m` times leaves
`(1 − K)^m` of the error instead of `(1 − K)`. 1678 at `K` = 0.33 (aiming) and a camera at half the loop rate fuses
each frame twice, which acts like `K` = 0.55: the camera is trusted almost twice as much as tuned, and the same noise
sample reaches the pose about 1.7 times as strongly in amplitude (0.55 / 0.33; about 2.8 times in variance). Queen Bee's `DUPLICATE` reason prevents this; keep it.

### 5.2 Recommendation: build capture time from the hub stamp

`LOCALIZATION.md` 8.3 uses `readNs − (staleness + capture latency + targeting latency)`. The Javadoc does not say
what `getStaleness()` is measured from, which is the open [VERIFY]. A cleaner candidate:

```
t_cap = getControlHubTimeStampNanos() - (getCaptureLatency() + getTargetingLatency()) * 1e6 + LL_TIME_TRIM_MS * 1e6
```

- The hub stamp is set on the Control Hub side (there is a matching setter), so it is on the same clock as
  `readNs` [VERIFY in the SDK source that it is set when the result arrives, and with which clock].
- Log both forms every frame (two longs). FieldLab test FL-LOC-3 (turn in place with a tag in view and fit the time
  shift) then picks the one with the smaller and steadier trim.
- `frameKey` = `getTimestamp()` (the Limelight's own monotonic stamp), which changes once per new frame.

### 5.3 The moving camera (turret and lift)

6328's camera pose function of time and 4414's turret-angle buffer are the same pattern as Queen Bee's
`CameraChain` with `MechanismHistory` (`source-peers.md` 3.1b; `source-4414-site.md` 4.2). Nothing to add except one
detail from 254: its rate gate looks at the **maximum** turn rate over the 0.3 s before the frame, not the rate at
the frame. Queen Bee's `TURNING_TOO_FAST` and `TURRET_MOVING_TOO_FAST` should also take the maximum over the
exposure-plus-latency window (about 50 ms [est]) from the histories, so a quick flick that ends just before the
frame is still caught. Cost: a scan of about 5 ring slots.

---

## 6. Vision gating and trust scaling

### 6.1 Trust models compared (std dev of x and y)

| Model | Shape | Where it comes from | Fit for Queen Bee |
|---|---|---|---|
| 1678 | 0.3·d | hand-tuned | too flat at long range for a pinhole camera |
| 4481 | base·d (multi), base·2d (single) | hand-tuned | same |
| 6328 | 0.01·d²/n² | d² matches pinhole depth error (`../simulators/topic-vision-odom.md` 3.7) | good default shape |
| 3476 | d⁴ for one tag, d³ for two or more, over n² | hand-tuned, steep | upper bound when tuning |
| 971 2024 | fixed bearing noise; range and skew noise × min(1, d²); all × (1 + |v|) | measures what a camera measures well (bearing) and badly (range) | closest in spirit to Queen Bee |
| 254, 1114 | the Limelight's own std devs, divided by quality or × 0.35 | vendor estimate, scaled | good cross-check only |
| Queen Bee | per-tag angle noise → Gauss-Newton covariance, plus timing and backlash terms, plus floors (`LOCALIZATION.md` 8.5) | derived from the camera model | **keep**: it gives the long-and-thin ellipse along the line of sight and grows with motion for the right reasons |

**Rank [ANALYSIS]:** (1) a covariance from the solve itself (Queen Bee, and 971 in measurement space), (2) d²/n²
(6328), (3) the vendor's numbers scaled (254, 1114), (4) linear in d (1678, 4481), (5) none (2910). Queen Bee's
speed and turn-rate terms (`|v|·SIGMA_T` and the camera yaw-rate term) already do what 971's `(1 + |v|)` does, from
physics instead of a guess.

**Borrow:** log `getStddevMt1()` beside `TagSolver`'s sigma for every accepted frame. If the two disagree by a
steady factor across FieldLab test FL-LOC-4, that is a sign one of them is mis-modeled.

### 6.2 Use no-crosshair angles in `TagSolver`

The Limelight reports `tx` and `ty` from its **crosshair**, which a user can move in the web UI. The no-crosshair
versions measure from the principal pixel (the true optical center from the camera calibration). `TagSolver`'s
camera model assumes angles from the optical axis, so it should read
`getTargetXDegreesNoCrosshair()` and `getTargetYDegreesNoCrosshair()` (verified in the Javadoc, section 4). A
crosshair nudge in the UI would otherwise appear as a mount-yaw error. [VERIFY the sign convention and that portrait
mode rotates these as expected, in the Robot Check tilt step.] A crosshair offset adds a constant
to `tx`; it cannot produce a scale error. 2910's measured `tx` scale of 1.21 (`source-2910.md` 4.2) was found by
comparing `tx` with robot rotation from the gyro, and their camera sits about 0.34 m from the rotation center, so
parallax alone (`tx` changes by about `dtheta·(1 ± m/d)`) can produce a slope near 1.21 at about 1.6 m with a
correct field of view [calc]. The corrected `tx` scale test in `source-2910.md` 4.2 accounts for that geometry;
only the slope left over after it points to an intrinsics or field-of-view error.

### 6.3 Ambiguity without an ambiguity number

254 (0.19), 6328 (ratio 0.4), 3476 (0.05), and 4481 (ratio 0.5) all gate on single-tag ambiguity, the classic
"which way does this square face" flip. The FTC `FiducialResult` has no ambiguity getter. Queen Bee does not need
one [ANALYSIS]:

- `TagSolver` uses tag **centers**, not one tag's corners, so the single-tag flip does not arise in the same way.
- XY mode (one tag or a short baseline) holds heading near the prediction with a prior. That is 6328's "pick the
  candidate nearest the gyro" and 254's `fuseWithGyro`, done inside the solve.
- `RESIDUAL_TOO_BIG` (0.5 deg rms) and the chi-square gate catch a bad solve.

One thing to test: the four tags on a CELL plate lie on one straight line (`LOCALIZATION.md` 3.2). With centers only,
a set of points on a line leaves the camera free to swing around that line; what pins it is the known lens height
(the robot is on the floor) and the pitch prior. Add a `TagSolverTest` case at 3 m with a 1 deg pitch error and the
prior at its loosest, and check that the range error stays inside the 8.5 table [ANALYSIS].

### 6.4 The gates, compared

| Gate type | Teams | Queen Bee (`LOCALIZATION.md` 8.6, 7.4) | Add? |
|---|---|---|---|
| frame is new | 254, 971 | `DUPLICATE` | no |
| stale or from the future | 971 | `STALE` | add "capture time after `readNs`" to `STALE` (a wrong clock shows up this way; Kinetic names it `TOO_OLD_FOR_BUFFER`) |
| turn rate | 1114 (60 deg/s), 254 (5 rad/s over 0.3 s), MT2 example (360 deg/s) | 90 deg/s camera yaw rate, 120 deg/s turret, reversal hold | use the window maximum (5.3) |
| speed | 971 (5 m/s in auto), 4414 | 1.2 m/s | no |
| height and flat on the floor | 254 (0.2 m), 6328 (−0.5 to 1.0 m), 1114, 4414 | not directly: `TagSolver` does not solve z or roll | **yes**: reject if the solved pitch error `dphi` is beyond 3 times its prior sigma (`PITCH_SOLVE_OFF`); it means a tipped robot, a bumped camera, or a wrong tilt state |
| robot tilt from the IMU | 1678 (5 deg) | logged only | **yes**: `TILTED` (section 7) |
| inside the field | 254, 6328, 1114, 4414 | `OUT_OF_BOUNDS` (and inside the HIVE frame) | no |
| distance or tag size | 1114 (5.5 m), 971 (5 m), 254 (area 1%) | `TOO_FAR` (3.0 m or 15 px) | no |
| yaw agrees with odometry | 254 (5 deg, small tags), 1114 (25 deg), 971 (5 deg auto, 30 deg teleop) | 10 deg heading jump, chi-square | **yes**: a tighter `JUMP_HEAD_DEG` in AUTO than TeleOp (971) |
| preferred or exclusive tag | 254, 4481 | `USE_OPPONENT_HIVE_TAGS` | prefer our UP-CELL tags while aiming (in `source-254.md` borrow list) |
| statistical | none | chi-square 99.7% | Queen Bee leads |

### 6.5 Phase-based trust

254 trusts vision strongly while disabled; 1678 changes trust for aiming and after the bump. Queen Bee maps these
to the INIT seed refinement (`LOCALIZATION.md` 8.10, already there) and to `inflate(reason)` events (already
borrowed). **Do not** shrink tag `R` while aiming by default: on Queen Bee a turret zero error cancels in the aim
(`LOCALIZATION.md` 8.9), and a feed-window hold of the solver's pose view (2910's latch, already borrowed) gives the
consistency 1678 was after.

---

## 7. IMU fusion and tilt

### 7.1 What the teams do with the gyro and IMU

- **Heading from the gyro, always** (254, 1678, 2910, 6328): vision heading is ignored or nearly so. 254 even takes
  the chassis turn rate from the gyro, not the wheels.
- **Gyro scale trim:** 2910 stores a measured 1.15 deg of error per turn (`source-2910.md` 4.1).
- **IMU as a model input:** 971's 2024 EKF feeds the accelerometers in as inputs and lets velocities decay toward
  zero so bias cannot build up (`source-peers.md` 3.1c). Not needed on FTC.
- **Tilt scaling of odometry:** 6328 multiplies each odometry step's x and y by `t = 1 − clamp(tilt / 25 deg)`,
  where `tilt = acos(cos(pitch)·cos(roll))`; heading is not scaled, and a missing pitch or roll leaves `t` = 1
  ([RobotState.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/src/main/java/org/littletonrobotics/frc2026/RobotState.java)
  lines 133 to 152, read this pass).
- **Tilt as a gate:** 1678 fires only within 5 deg and fuses vision only under 5 deg of pitch, rotating the IMU's
  attitude by the robot yaw to get field-aligned pitch (`source-1678.md` 5.5). It treats a disconnected IMU as level,
  which is the weak spot.

### 7.2 Queen Bee mapping

Pinpoint fuses its own IMU into heading at about 1.5 kHz, so the heading path is already "gyro first." The hub IMU
is a cross-check (`HeadingCheck`, `LOCALIZATION.md` 6.4), read every 25th loop (2 to 3 Hz). That rate is fine for a
heading cross-check and too slow for tilt events, which last a few tenths of a second.

**Recommendation: `TILTED` with an IMU burst [ANALYSIS, values TUNE].**

1. Trigger: a Pinpoint `BUMP` (already detected every loop from Pinpoint velocity, `LOCALIZATION.md` 6.2), or the
   last IMU tilt over 2 deg.
2. Burst: read the hub IMU every loop for 0.5 s (one extra I2C transaction per loop during the burst; it shares the
   paced slot rules in `ARCHITECTURE.md` 5.5, so the front REV 2m skips those loops).
3. While `tilt` is over `TILT_GATE_DEG` (start 4 deg): tag frames get `TILTED`; the fire gate gets `TILTED`.
4. Odometry: **raise the process noise, do not bias the step (default).** While tilted, add process noise to `P`
   in proportion to the tilt and to this loop's odometry step size, so the next tag frames pull harder. Do not copy
   6328's step scaling as-is: 6328 scales the twists of driven swerve wheels, which spin and over-count on a bump,
   while Pinpoint's pods are unpowered dead wheels that stop turning and under-count when one lifts off the tile.
   Scaling a Pinpoint step further toward zero adds to that error instead of cancelling it, and the sign and size of
   the error while tilted are unknown (a pod can also roll as the chassis pivots). Treat any step scaling (absorbing
   part of the step into the offset `T`, as `absorbOdometryJump` does) as an option to test only after FieldLab
   shows how Pinpoint actually errs while riding a ball [est, TUNE]. A knee near 10 deg instead of 6328's 25 deg is
   a reasonable start for the noise ramp, because a tilted FTC robot is usually riding a ball or another robot.
5. **Fail safe, not fail open:** if the IMU has not answered for 0.5 s, tilt is UNKNOWN. Do not treat UNKNOWN as level
   (1678's weak spot). Do not block every shot either: widen `SIGMA_PITCH` in `TagSolver` and show `TILT_UNKNOWN` on
   the fire-gate panel, so the drive team sees it.

### 7.3 Pinpoint yaw scalar

The Javadoc confirms `setYawScalar` and describes the 10-turn check (section 4). Because goBILDA says it should
rarely be needed, Queen Bee should **measure** it in Robot Check (10 turns against a square block, compare with 3600
deg) and **set** it only if the error is over about 0.3 deg per turn [est]. Store the value in `data/measured.json`
and log it. This also keeps `HeadingCheck` (5 deg plus 3% of the turn) from tripping on a pure scale error.

---

## 8. Distance sensors

### 8.1 What the teams do

| Team | Sensor | Filtering | Use |
|---|---|---|---|
| 254 | two CTRE CANrange | both must read over 0.43 m **after subtracting 0.2 s of forward travel** | safe to stow near the reef (`source-254.md` 5.4) |
| 1678 | CANrange ball sensors | signal strength at least 2500 **and** distance under a limit; debounce by job | ball presence ([CANRangeSensorIO.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/trigger/CANRangeSensorIO.java), lines 41 to 48, read this pass) |
| 2910 | CANrange | threshold 0.57 m, hysteresis 0.01 m, signal strength at least 3500, 0.25 s rising debounce | hopper full |
| FTC 16379 | two analog sensors | wall distance corrected for heading; a one-sided gate (short readings suspect), left commented out | lateral reset (unused) |
| Queen Bee | 3 analog lasers, 1 REV 2m | innovation median of 3 to 5, 10 deg square gate, ±30 mm gate, `BLOCKED` and `READ_THROUGH` at 60 mm, cone geometry, anti-creep (`LOCALIZATION.md` 9) | 1-axis pose fixes and docking |

**Verdict [ANALYSIS]:** Queen Bee's wall-sensor design is ahead of anything read here. The median over
**innovations** (reading minus prediction), not raw ranges, is the key idea no team had: it lets the median work
while the robot drives toward the wall.

### 8.2 What carries over

1. **Signal strength does not port.** FTC's `Rev2mDistanceSensor` exposes no signal rate, and the goBILDA lasers are
   analog. Use what exists: `didTimeoutOccur()` becomes a `SENSOR_TIMEOUT` reason for the front sensor, and the SDK's
   out-of-range value (a very large distance, [VERIFY the exact sentinel in `DistanceSensor`]) maps to
   `OUT_OF_RANGE`.
2. **Held analog values.** The analog lasers have no "new sample" flag (`LOCALIZATION.md` 9.5 [VERIFY]). Add a
   `STUCK` check: if a face reads the exact same raw value for over 0.5 s while the predicted range changed by more
   than 10 mm, the sensor is frozen or unplugged [est, TUNE].
3. **Speed look-ahead for clearance** (254): for docking and "is it safe to move the shovel or lift near the wall,"
   compare `range − v_toward·t_react` with the limit, not the raw range. `t_react` about 0.2 s [est].
4. **Asymmetric gate** (16379's idea): a ball or robot can only make the reading short. Queen Bee already has
   `BLOCKED` (−60 mm) and `READ_THROUGH` (+60 mm) beside the ±30 mm gate. Keep them symmetric until bench test W1;
   if W1 shows read-through is rare, tighten the short side only.
5. **Hysteresis for any threshold boolean** made from a range (2910's 0.01 m): `math/HysteresisEdge` already exists
   in the plan; use it for `cleanNow(face)` so the dock servo does not chatter at the edge of the clean band.

---

## 9. Wheel slip and push detection

### 9.1 What the teams do

- **3476:** least-squares rigid-body fit of the swerve wheel velocities; drop the worst wheel if its residual is over
  0.35 and refit; compare the fitted turn rate with the gyro (0.5 rad/s); and a drift-rate meter with on/off
  hysteresis at 0.25 and 0.15 (`source-peers.md` 3.1g).
- **1678:** collision in auto = actual speed at or below 45% of the path's planned speed for 150 ms
  (`source-1678.md` 6.3).
- **2910:** the comments promise slip detection; no code does it (`source-2910.md` 4.1).
- **254:** a `CurrentSpikeDetector` (current above a threshold continuously for a set time; any dip below resets the
  timer) exists but appears unused
  ([CurrentSpikeDetector.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/util/CurrentSpikeDetector.java),
  lines 20 to 33, read this pass).

### 9.2 Queen Bee mapping (corrects an earlier borrow)

The skid fit needs drive-wheel encoders. **Queen Bee's drive encoders are not wired** (Robot Check rows 3.1 to 3.4 in
`PORT-MAP.md`), and match OpModes do not read motor current (`ARCHITECTURE.md` 5.3). So `source-peers.md` borrow 8
("drive-motor encoders as a slip check against Pinpoint") does not apply as written. It also matters less than on
FRC: Pinpoint's pods are unpowered, so drive-wheel slip does not corrupt odometry (`LOCALIZATION.md` 6.2).

What Queen Bee should detect instead [ANALYSIS, values TUNE]:

| Event | Detector (all from data already read every loop) | Action |
|---|---|---|
| Pushed or blocked | Pinpoint speed along the command below 45% of the commanded (feedforward-predicted) speed for 150 ms, while the command is above a floor (1678's rule) | `PATH_BLOCKED` to the planner (already in `source-1678.md` borrows); no localization change |
| Pushed sideways with no command | Pinpoint speed over 0.15 m/s while the command is near zero for 150 ms | event on the Kinetic timeline; no localization change (Pinpoint is right) |
| Pod skip or lift | Pinpoint `BUMP` (velocity step faster than physics allows), or tilt (section 7) | `inflate` and IMU burst |
| Pinpoint heading fault | `HeadingCheck` | IMU heading mode (already planned) |
| Slow drift | `DriftMeter` slope with 3476's window (1 s, at least 8 samples over 0.4 s) and hysteresis | alert; tunes `k_al`, `k_cr` |

**Optional hardware note [VERIFY with the user].** If three Control Hub encoder ports are free (the turret uses
`frontLeft`'s), wiring three drive encoders gives a wheel-based chassis velocity in the bulk read at no transaction
cost. Three wheels exactly fix three unknowns, so there is no spare equation inside the drive, but Pinpoint is the
reference: wheel velocity minus Pinpoint velocity is the slip. Its value is traction-limit tuning for Pedro, not
localization, so it is low priority.

---

## 10. Game-piece sensors

### 10.1 What the teams do

| Team | Sensor | Filter | Read this pass |
|---|---|---|---|
| 1678 | 2 time-of-flight (hopper, tunnel) | valid only with signal strength and distance both in range; WPILib `Debouncer` with a time only, which in WPILib means rising-edge [WPILib default; VERIFY]; 0.75 s for "hopper full," 0.06 s for "ball in tunnel" | [SensorIO.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/trigger/SensorIO.java) lines 19 to 29: raw and debounced are both published |
| 2910 | 2 time-of-flight | 0.25 s rising debounce for "hopper full"; hysteresis 0.01 m | (`source-2910.md` 5.4) |
| 254 | beam breaks and a banner sensor | 0.03 s banner debounce; a 6-state tracker of where the piece is, with 0.5 s and 1.5 s time-outs | [CoralStateTracker.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/superstructure/CoralStateTracker.java): every setter runs `recalcState()`, where the time-outs are checked; the setters are called every loop from [IndexerSubsystem.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/indexer/IndexerSubsystem.java) `periodic()` (about L53 to L54) and [ClawSubsystem.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/claw/ClawSubsystem.java) `periodic()` (about L138), so the time-outs run every loop. The one caveat: the tracker relies on its callers doing that |
| 254 | motor current | above threshold continuously for a time | `CurrentSpikeDetector` (9.1) |
| 3476 | camera (balls on the floor) | forget a stored ball when it should be in view and is not | (`source-peers.md` 3.3e) |

**Two lessons [ANALYSIS].**

1. **Debounce by job, and by edge.** "Is the hopper full?" can wait 0.75 s; "has a ball reached the shooter?" cannot
   wait more than a few tens of ms. Rising-edge-only debounce makes "present" slow to turn on and fast to turn off,
   which suits "full" (do not stage on a bouncing ball) but is wrong for counting.
2. **Time-outs must run on the clock, not on sensor events.** Evaluate every time-out every loop. This is Queen
   Bee's own guideline, not a flaw found in 254's code: 254 gets the same effect by calling the tracker's setters
   from every `periodic()`.

### 10.2 Queen Bee mapping

Queen Bee's ball path has S1 (REV Color V3, I2C, type only), S2 (break-beam, digital, the count authority), and S3
(an analog laser at the intake) (`ARCHITECTURE.md` 5.3 and 6.x, `IndexMachine`).

- **S2 debounce from measured pulses.** A ball of diameter `D` crossing the beam at speed `v` blocks it for about
  `D / v`, and the gap between balls is `g / v`. Rule: rising debounce at most a third of the shortest measured block
  time; falling debounce at most a third of the shortest measured gap [ANALYSIS]. 254's 0.03 s is a sane start only
  if the shortest pulse is over 90 ms. Log every S2 pulse width and gap on the bench (Robot Check 12.2) and in
  practice, and let `HysteresisEdge` take both times as tunables.
- **S1 is a one-loop sensor for fast balls** (`ARCHITECTURE.md` A7). Do not debounce S1 in time; use a majority vote
  over the samples between two S2 edges (or between S3 "arrived" and S2), and fall back to "unknown type" when there
  are no samples.
- **S3 (analog):** median of 3, then `HysteresisEdge` on the range (2910's 0.01 m style band), plus the `STUCK`
  check from 8.2.
- **The flywheel as a shot sensor.** Queen Bee cannot read current in a match, but flywheel velocity is in the
  Expansion Hub bulk read. A shot leaves a dip. Detect it 254's way, on velocity: speed below
  `target − max(3·sigma_noise, DIP_MIN_RPM)` for at least 2 loops, within a window after the S2 edge
  (start 0.15 s) [est, TUNE]. Pair it with the S2 edge (`ARCHITECTURE.md` already says "the S2 edge plus the wheel
  dip mark the shot"); a dip with no S2 edge is a double feed or a jam, and an S2 edge with no dip is a ball that
  never reached the wheel.
- **Time-outs on the loop clock.** `IndexMachine` and `GateCrank` time-outs (for example the 1.5× turn-time
  time-out) are checked every loop from `LoopContext`, never only inside sensor callbacks. Add a JUnit case: hold
  all sensors constant and advance the clock; the state must time out.

---

## 11. Ranking the approaches

Scores 1 (poor) to 5 (best) [ANALYSIS]. "FTC fit" counts Control Hub CPU, I2C cost, and what the FTC SDK exposes.

| Rank | Approach | Who | Accuracy | Robust to bad data | FTC fit | Effort | Verdict for Queen Bee |
|---|---|---|---|---|---|---|---|
| 1 | Error-state EKF on the odometry offset, growing covariance, capture-time `H`, named gates plus chi-square, escape | Queen Bee plan (Pedro 3's `FusionLocalizer` is similar but has no gate) | 5 | 5 | 5 | 3 | keep |
| 2 | Full EKF with replay and many states | 971 2024 | 5 | 4 | 2 | 1 | not needed; 971 itself simplified |
| 3 | Fixed gain with rewind and replay, per-frame and per-phase std devs, good gates | 6328, 254 | 4 | 4 | 4 | 4 | use as the SHADOW reference (Kinetic's estimator is this shape) |
| 4 | Fixed gain, thin gates | 1678, 4414 (from posts) | 3 | 2 | 4 | 5 | proof that camera placement and trust schedules carry a lot |
| 5 | Complementary blend, often with "only when still" | 971 2025 option, Penumbra, FTC 8393 | 3 | 3 | 5 | 5 | keep 8393's still-and-snap as a degraded mode (already borrowed) |
| 6 | Hard reset to vision | 2910 | 2 | 1 | 5 | 5 | never, except the driver's known-spot reset (2910's fallback ladder, already borrowed) |
| — | UKF | WPILib before about 2023 | 5 | 4 | 3 | 2 | no gain over an EKF for 3 states |
| — | Particle filter | literature | 5 | 5 | 1 | 1 | offline only |

---

## 12. Recommendations for Queen Bee

Items already in the earlier borrow lists are named once in 12.2 and not repeated. Everything in 12.1 is new from
this pass.

### 12.1 New (from this pass)

| # | Recommendation | Why | Effort | Doc to change |
|---|---|---|---|---|
| E1 | Capture time from `getControlHubTimeStampNanos()` minus capture and targeting latency; log beside the staleness form; FL-LOC-3 picks | removes the unknown staleness reference | S | `LOCALIZATION.md` 3.4, 8.3, 13.4 |
| E2 | `frameKey` = `getTimestamp()` | a defined per-frame key | S | `LOCALIZATION.md` 5, 8.3 |
| E3 | `TagSolver` reads the no-crosshair angles (or corners) | a moved crosshair cannot bias the solve | S | `LOCALIZATION.md` 8.4, 8.5 |
| E4 | Log `getStddevMt1()`, `getBotposeAvgDist()`, and `getBotposeTagCount()` per accepted frame | a vendor cross-check for `R` | S | `LOCALIZATION.md` 13.1 |
| E5 | `PITCH_SOLVE_OFF`: reject when the solved `dphi` is beyond 3 times its prior | Queen Bee's form of "flat on the floor" | S | `LOCALIZATION.md` 8.6 |
| E6 | `TILTED` with the IMU burst, process noise raised by tilt and step size (step scaling only if FieldLab supports it), and a fail-safe `TILT_UNKNOWN` | tilt as a gate (6328, 1678) without their fail-open; process noise, not 6328's step scaling, for Pinpoint (7.2) | M | `LOCALIZATION.md` 6.2, 6.4, 8.6; `ARCHITECTURE.md` 5.5 |
| E7 | Rate gates use the window maximum from the histories (254) | catches a flick that ends just before the frame | S | `LOCALIZATION.md` 8.6 |
| E8 | AUTO heading gate tighter than TeleOp (971: 5 vs 30 deg; Queen Bee start 4 vs 10 deg [est]) | heading is known well in AUTO | S | `LOCALIZATION.md` 7.4, 17 |
| E9 | Position floor on `P` at about 5 mm (the tag-map sigma), not 1 mm | 30 frames a second of the same tags are not independent; this stops the filter from becoming over-sure while parked and aiming [ANALYSIS, TUNE by NIS] | S | `LOCALIZATION.md` 7.5, 17 |
| E10 | `STALE` also catches a capture time after `readNs` | wrong clock or bad latency field | S | `LOCALIZATION.md` 8.6 |
| E11 | `SENSOR_TIMEOUT` (REV 2m `didTimeoutOccur`) and `STUCK` (analog held value) wall reasons | FTC has no signal strength | S | `LOCALIZATION.md` 9.3 |
| E12 | Clearance checks use `range − v·t_react` (254) | docking and shovel or lift moves near walls | S | `LOCALIZATION.md` 9.8 |
| E13 | Pinpoint yaw scalar: measure in Robot Check, set only over 0.3 deg per turn | verified method; goBILDA says it is rarely needed | S | `LOCALIZATION.md` 18.4 |
| E14 | Slip and push detectors from Pinpoint against the command (9.2); drop the encoder skid fit | drive encoders are not wired | S | `LOCALIZATION.md` 6.2; `source-peers.md` borrow 8 note |
| E15 | S2 debounce sized from measured pulses, rising and falling separately; S1 majority vote between edges; S3 median plus hysteresis | 1678, 2910, 254 lessons | S | `ARCHITECTURE.md` `IndexMachine`, `HysteresisEdge` |
| E16 | Flywheel dip detector paired with S2 edges | a game-piece sensor with no extra hardware | S | `ARCHITECTURE.md` `FireMachine`; `SHOT-PHYSICS.md` |
| E17 | Every time-out runs on the loop clock, with a JUnit case | Queen Bee guideline (254 does this by calling its tracker setters every `periodic()`) | S | `ARCHITECTURE.md` 18 |
| E18 | `TagSolverTest`: collinear tag row at 3 m with a 1 deg pitch error and a loose prior | the floor height is what pins the pose | S | `LOCALIZATION.md` 18.1 |
| E19 | `math/Angles.circularMean` with a wrap test; never average raw angles | 254's EMA pose bug; 971's circular mean | S | `ARCHITECTURE.md` `math` |

### 12.2 Already borrowed elsewhere (pointers only)

`inflate(reason)` and the bump trick (`source-1678.md` 5.2); "pose trusted" light (`source-1678.md` 5.3); INIT
snap with high process noise (`source-254.md` 4.1); single-tag range-bearing plus Pinpoint heading
(`source-254.md` 4.4, already XY mode); exclusive or preferred tag while aiming (`source-254.md` 4.5); move the older
measurement to the newer time before combining (`source-254.md` 4.6); feed-window pose hold (`source-2910.md` 4.3);
tag-height and tag-area range cross-checks (`source-2910.md` 4.2, `source-peers.md` 3.1e, now possible with the
verified `getTargetCorners` and `getTargetArea`); `tx` scale test (`source-2910.md` 4.2); still-and-snap degraded
mode (`source-peers.md` 3.1h); drift-rate hysteresis (`source-peers.md` 3.1g); battery polarization Kalman filter
for `LOW_BATTERY` (`source-peers.md` 3.4b); vision-free shot fallback (`source-4414-site.md` 4.5).

### 12.3 What not to do

- Do not lower tag `R` while aiming by default (6.5).
- Do not add a UKF or a many-state EKF (section 11).
- Do not trust the Limelight's MegaTag pose for fusion: the HIVE tags move (`LOCALIZATION.md` 8.1). Its numbers are
  for logs only (E4).
- Do not average headings as plain numbers anywhere (E19).
- Do not treat a missing IMU as "level" (E6).

---

## 13. Generic features Kinetic could offer

These are worded for any team. Items already requested elsewhere are not repeated: the uncertainty ellipse (L-R1 in
`LOCALIZATION.md` 20.4), moving cameras (G5), range sensors (G10), and the Mahalanobis gate, NEES plots, and
trust-model fit (`../simulators/topic-vision-odom.md` 9b items 2 and 7). All [VERIFY against Kinetic's
`INTEGRATION.md` and `ROADMAP.md`, both still drafts].

| # | Feature | Generic use case | Source idea |
|---|---|---|---|
| K-E1 | A Limelight 3A adapter that fills capture time from the hub stamp and both latencies, dedupes on the Limelight timestamp, and counts duplicates and stale frames | every FTC team with a Limelight gets correct time matching for free | 1678's duplicate flaw; section 5 |
| K-E2 | `KineticPoseEstimator` options: a per-mode state noise table (INIT, AUTO, TeleOp) and an `inflate(reason, sigmaXY, sigmaH)` call | snap onto the field in INIT; recover fast after a collision | 254, 1678 |
| K-E3 | A single-tag "range and bearing plus gyro heading" mode for Limelight frames | one tag in view, no flip, no heading noise | 254 `fuseWithGyro` |
| K-E4 | A numbered reject ladder view: per-reason counts per match, the first failing rung per frame, and a rejected-frame trace on the field | "why is vision not fixing my pose?" | 1114, 971 |
| K-E5 | A tilt panel: pitch and roll with the gate line, and tilt events on the timeline | see when the robot rode a ball or a robot | 6328, 1678 |
| K-E6 | A sensor scope for boolean and analog game-piece sensors: raw, filtered, and debounced traces, a pulse-width and gap histogram, and a warning when a debounce time is longer than the shortest pulse | tune break-beams and distance sensors in minutes | 1678, 2910, 254 |
| K-E7 | Small zero-allocation Java helpers in the robot library: `Debouncer` (rising, falling, both), `Median`, `circularMean`, a time-based low-pass that uses the measured dt, and a "held beyond threshold for a time" detector | FTC has no WPILib; teams rewrite these each year, often with a fixed dt (1678) or no wrap (254) | 1678, 254, 971 |
| K-E8 | A drift-rate number on the field page (correction per meter driven and per turn) | "how good are my pods today?" | 3476 |
| K-E9 | A push and blocked event marker (commanded speed vs measured speed) on the field and timeline | see collisions in replay | 1678 |

---

## 14. Open items

- [VERIFY] On the SDK Queen Bee uses: the `LLResult` and `FiducialResult` getters in section 4 exist and do not
  allocate on the loop thread; what `getControlHubTimeStampNanos()` stamps and on which clock; what `getStaleness()`
  measures from.
- [VERIFY] Sign conventions of the no-crosshair angles in portrait mode.
- [VERIFY] `GoBildaPinpointDriver.getDeviceStatus()` enum values and `getLoopTime()` units.
- [VERIFY] The `DistanceSensor` out-of-range sentinel and whether the REV 2m driver's timing budget can be changed.
- [VERIFY with the user] Whether three drive encoders could be wired (section 9.2), and the S2 pulse widths on the
  bench.
- [UNVERIFIED] CTRE's internal fusion math and default odometry std devs (used by 1678, 254, and 2910).
- [UNVERIFIED] 4414's 2026 estimator settings and gate thresholds (code not public).
- [UNVERIFIED] WPILib `Debouncer`'s time-only constructor defaulting to rising-edge (from memory of WPILib, not read
  this pass).

---

## 15. Sources

Read this pass (code and docs):

- 254 `CurrentSpikeDetector`: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/util/CurrentSpikeDetector.java
- 254 `CoralStateTracker`: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/superstructure/CoralStateTracker.java
- 254 `ExponentialMovingAveragePose`: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/util/ExponentialMovingAveragePose.java
- 1678 `CANRangeSensorIO`: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/trigger/CANRangeSensorIO.java
- 1678 `SensorIO`: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/trigger/SensorIO.java
- 6328 2026 `RobotState`: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/src/main/java/org/littletonrobotics/frc2026/RobotState.java
- FTC SDK Javadoc, Hardware 10.3.0: `LLResult` https://javadoc.io/static/org.firstinspires.ftc/Hardware/10.3.0/com/qualcomm/hardware/limelightvision/LLResult.html ;
  `FiducialResult` https://javadoc.io/static/org.firstinspires.ftc/Hardware/10.3.0/com/qualcomm/hardware/limelightvision/LLResultTypes.FiducialResult.html ;
  `GoBildaPinpointDriver` https://javadoc.io/static/org.firstinspires.ftc/Hardware/10.3.0/com/qualcomm/hardware/gobilda/GoBildaPinpointDriver.html ;
  `Rev2mDistanceSensor` https://javadoc.io/static/org.firstinspires.ftc/Hardware/10.3.0/com/qualcomm/hardware/rev/Rev2mDistanceSensor.html
- Limelight FTC programming guide: https://docs.limelightvision.io/docs/docs-limelight/apis/ftc-programming
- WPILib `PoseEstimator` (v2026.2.1): https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/estimator/PoseEstimator.java

From the source notes in this folder (each has its own file links and line numbers): `source-1678.md` sections 5
and 7; `source-254.md` section 4 and 5.4; `source-2910.md` sections 4 and 5.4; `source-4414-site.md` section 4
(Chief Delphi thread https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602 , posts 47
and 107); `source-peers.md` section 3.1 (6328, 971, 3476, 4481, 1114, FTC 8393, FTC 16379).

Queen Bee design files: `../../design/LOCALIZATION.md`, `../../design/ARCHITECTURE.md`, `../../design/PORT-MAP.md`,
`../../design/notes-practice-autos.md`, `../../design/notes-user-frc.md`, and the simulator run's
`../simulators/topic-vision-odom.md`.
