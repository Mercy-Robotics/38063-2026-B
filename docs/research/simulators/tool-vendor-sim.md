# Tool research: vendor and vision simulation (Phoenix 6, REVLib SparkSim, PhotonVision sim, Limelight, SysId)

Research for the Queen Bee match simulator and Kinetic. Written 2026-12-11 from primary sources: vendor docs, API
references, changelogs, and source code read on github.com and raw.githubusercontent.com (nothing cloned, downloaded,
or run). Every claim has a link. Anything I could not confirm is marked **[UNVERIFIED]**; my own reasoning is marked
**[Inference]**. Quotes are short. Phoenix 6 and REVLib are closed, proprietary libraries, so their behavior is
described from docs and API references; PhotonLib's simulation files carry an MIT header and SysId is in WPILib
(BSD-style license), so their math is described from source.

Shorthand used below:

- **PV** = `https://github.com/PhotonVision/photonvision/blob/main/`
- **WPI** = `https://github.com/wpilibsuite/allwpilib/blob/main/`
- **CTRE6** = `https://v6.docs.ctr-electronics.com/en/stable/docs/`
- **REVD** = `https://docs.revrobotics.com/revlib/`
- **LLD** = `https://docs.limelightvision.io/docs/docs-limelight/`
- **XRC** = `https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/limelightvision/`
  (the FTC SDK's Limelight driver, extracted by OpenFTC; the commit is labeled SDK v10.3)

What is already covered elsewhere (not repeated here): Kinetic's desktop sim, motor catalog, simulated Limelight
(pinhole model, fake REST server), `KineticPoseEstimator` gates and trust settings, and Kinetic's kS, kV, kA
"Measure" fits (`code/docs/design/notes-kinetic.md` sections 10, 12, and 14); the delay chain, fusing vision at
capture time, and the confidence gate (`code/docs/design/notes-practice-shooting.md` section 7). This file adds how
the vendor and vision tools model devices, sensors, cameras, and system identification, and what Queen Bee's sim can
copy.

---

## 0. The short version

- **None of these tools is a physics engine.** They are the "device layer" of a robot simulator. The pattern is the
  same in all of them: robot code talks to a fake device (motor controller, encoder, gyro, camera), a separate physics
  plant (usually WPILib's `DCMotorSim`, `ElevatorSim`, `SingleJointedArmSim`) turns the device's output voltage into
  motion, and the sim writes the motion back into the fake device's sensors. The fake device runs the vendor's own
  control logic (PID, motion profile, current limit) so the robot code sees realistic behavior.
- **Phoenix 6 (CTRE)** simulates every Phoenix 6 device, including CAN timing, on-device PID, Motion Magic profiles,
  current limits, and computed stator and supply current. The user supplies rotor position and velocity each step. Its
  swerve sim is deliberately ideal (no slip, no scrub). Its odometry thread and Hoot Replay are the most transferable
  parts.
- **REVLib `SparkSim`** runs algorithms "translated from" Spark firmware (closed loop, MAXMotion, voltage compensation,
  smart current limit, soft limits, limit switches) inside `iterate(velocityRPM, busVolts, dt)`, adds the Spark's
  velocity filter lag and noise, and computes motor current.
- **PhotonVision's `VisionSystemSim`** is the most complete open camera simulator in FIRST: pinhole intrinsics from
  resolution and FOV, Gaussian pixel noise on each corner, random latency, frame-rate timing, real OpenCV PnP on the
  noisy corners (so pose ambiguity is real), a 1.5 s robot-pose history so each frame uses the pose at capture time,
  and a per-camera transform history for turrets (`adjustCamera`). That last part solves Queen Bee's turret Limelight
  case directly.
- **Limelight** has no official simulator. Its docs give the exact data formats (botpose arrays, MegaTag1 and
  MegaTag2 standard deviations, latency fields, IMU modes). The FTC `Limelight3A` driver polls an HTTP endpoint on a
  background thread and stamps each result with the Control Hub's receive time; `updateRobotOrientation` is a
  synchronous HTTP POST on the caller's thread. Community sims (YALL, robototes REBUILT2026) fake a Limelight by running
  PhotonVision's sim and publishing Limelight-format data.
- **SysId** fits `V = kS sgn(v) + kV v + kA a (+ kG or kG cos)` by ordinary least squares on the continuous-time
  model `a = α v + β V + γ sgn(v)` (current `FeedforwardAnalysis.cpp`; section 6.3). Older SysId releases are
  reported to have fit a discrete-time model instead [UNVERIFIED: version not checked]. It
  checks that the data excites every term (eigenvalue test), and turns kV and kA into PD gains with LQR, Bryson's-rule
  weights, and latency compensation for each controller's measurement delay.

---

## 1. Identification (STEP 1)

### 1.1 What each one is, and how sure

All five names in the task are exact product names, so there is no ambiguity here (high confidence).

| Tool | What it is | Maker | Open source? / license | Stack | Active? |
|---|---|---|---|---|---|
| Phoenix 6 simulation | Simulation mode of CTRE's Phoenix 6 device library (Talon FX, CANcoder, Pigeon 2, CANivore, CANdi, CANrange) for Java, C++, Python | Cross The Road Electronics | Closed binary, proprietary CTRE license ([CTRE license header in a team's copy of `SimSwerveDrivetrain`](https://github.com/virtualkyle378/254-FRC-2024-Public/blob/main/src/main/java/com/team254/lib/ctre/swerve/SimSwerveDrivetrain.java)); docs public | Native core plus language wrappers; runs on Windows and macOS for "high-fidelity" sim ([CTRE6 requirements via search result](https://phoenix-6-testing.readthedocs.io/en/latest/docs/installation/requirements.html)) | Yes, 2026 changelog adds Kraken X44 sim motor type ([CTRE6 changelog](https://v6.docs.ctr-electronics.com/en/stable/docs/yearly-changes/yearly-changelog.html)) |
| REVLib `SparkSim` | Simulation classes for SPARK MAX and SPARK Flex in REVLib (replaced `REVPhysicsSim` in 2025) | REV Robotics | Closed binary; docs public | Native core plus Java and C++ wrappers | Yes, latest 2026.0.5; 2026.0.0 added sim parity for new MAXMotion and feedforward ([REVD changelog](https://docs.revrobotics.com/revlib/changelog)) |
| PhotonVision simulation | `VisionSystemSim`, `PhotonCameraSim`, `SimCameraProperties`, `VisionTargetSim`, `TargetModel` in PhotonLib | PhotonVision (volunteer open-source project) | Open. Repo is GPL-3.0; the PhotonLib sim files carry an MIT header ([PV `SimCameraProperties.java`](https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/SimCameraProperties.java)) | Java, C++, Python; OpenCV for projection and PnP | Yes, release v2026.3.4 (2026-04-10), commits in December 2026 (GitHub API) |
| Limelight tools | Limelight cameras' firmware, LimelightLib (`LimelightHelpers`), MegaTag1 and MegaTag2 localization, the FTC SDK's `Limelight3A` driver. **No simulator.** | Limelight Vision | Firmware closed; FTC driver ships in the FTC SDK (source visible in [OpenFTC Extracted-RC](https://github.com/OpenFTC/Extracted-RC)) | Camera serves NetworkTables (FRC) or HTTP JSON on port 5807 (FTC, XRC `Limelight3A.java` line 116) | Yes (LL4 IMU modes documented) |
| SysId | WPILib's system identification tool: robot-side `SysIdRoutine` commands that log tests, plus a desktop app that fits feedforward and computes feedback gains | WPILib | Open, in `allwpilib` (WPILib BSD-style license) | C++ desktop app (Dear ImGui), Java and C++ robot-side commands | Yes, main branch already on the 2027 package names (`org.wpilib`) |

Close relatives that showed up and are worth knowing:

- **YALL** ("Yet Another Localization Library"), MIT, Java, WPILib 2027: one camera API for PhotonVision, Limelight,
  and Synapse that simulates every camera using PhotonVision's sim ([YALL repo](https://github.com/Yet-Another-Software-Suite/YALL)).
  How it maps PhotonVision output to Limelight fields is **[UNVERIFIED]** (the README does not say).
- **robototes REBUILT2026** runs PhotonVision's `VisionSystemSim` and converts results into Limelight NetworkTables
  entries, with MegaTag2 entries equal to MegaTag1 in sim ([robototes vision-sim page](https://mintlify.wiki/robototes/REBUILT2026/simulation/vision-sim)).
- **WPILib physics classes** (`DCMotor`, `DCMotorSim`, `BatterySim`) are the plants every vendor sim above plugs into;
  their equations are summarized in section 2 because every vendor example depends on them.

### 1.2 The shared architecture (how a vendor sim loop works)

Every vendor example follows the same five steps per sim tick ([CTRE6 simulation intro](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/simulation/simulation-intro.html),
[REVD getting started](https://docs.revrobotics.com/revlib/spark/sim/simulation-getting-started)):

1. Give the fake device the battery voltage (`setSupplyVoltage(RobotController.getBatteryVoltage())` for CTRE; the
   `vbus` argument of `iterate` for REV).
2. Read the voltage the device's own control logic decided to apply (`getMotorVoltage()` for CTRE;
   `getAppliedOutput() * vbus` for REV).
3. Step a physics plant with that voltage for `dt`.
4. Write the plant's motion back into the device's sensors (CTRE: `setRawRotorPosition` and `setRotorVelocity`,
   **before** the gear ratio; REV: `iterate(velocityRPM, vbus, dt)`).
5. Sum all motor currents, compute battery sag (`BatterySim`), and set the new battery voltage for the next tick.

Both vendors say simulation logic should touch only the sim-state objects and the plant; the rest of the robot code
stays unchanged ([CTRE6 simulation intro](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/simulation/simulation-intro.html)).
This is the same IO-layer idea Queen Bee's plan already uses; the vendors add one more layer: **the device itself
has behavior** (control loop, filter lag, limits, bus timing) that the sim must reproduce, separate from the physics.

---

## 2. Physics models

### 2.1 The plant equations everyone uses (WPILib)

From WPILib's `DCMotor` ([WPI `wpimath/.../DCMotor.java`](https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/system/DCMotor.java)):

- Winding resistance from the stall point: `R = V_nominal / I_stall`.
- Current: `I = (V - ω / Kv) / R` (ω in rad/s, Kv in rad/s per volt). Torque: `τ = Kt · I`.
- Voltage for a torque at a speed: `V = ω / Kv + R · τ / Kt`.

Battery ([WPI `BatterySim.java`](https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/simulation/BatterySim.java)):
`V_loaded = max(0, V_nominal - R_batt · ΣI)` with defaults 12 V and 0.020 Ω.

SysId's own model plant shows the "exact" way to step a linear motor model, including static friction
([WPI `tools/sysid/.../SimpleMotorSim.cpp`](https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/cpp/analysis/SimpleMotorSim.cpp)):

- State `x = [position, velocity]`, continuous model `dx/dt = A x + B u + c sgn(v)` with
  `A = [[0, 1], [0, -kV/kA]]`, `B = [0, 1/kA]`, `c = [0, -kS/kA]`.
- Discretize once per step with the matrix exponential (`DiscretizeAB`), then
  `x[k+1] = Ad x[k] + Bd u + Bd · (B \ c sgn(v))`. Exact for a constant input over the step, so it is stable at any
  `dt` (unlike forward Euler) **[Inference from the method]**.

### 2.2 Phoenix 6: what the fake Talon FX does

- **Inputs you must provide:** supply voltage (values under 4 V are raised to 4 V), raw rotor position, rotor velocity,
  optionally rotor acceleration, limit switch states, and motor type (Kraken X60, Kraken X44, and others)
  ([TalonFXSimState API](https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/sim/TalonFXSimState.html)).
- **Outputs it computes:** motor voltage, torque (stator) current, and supply current. The API says simulation
  "automatically calculates current" (same page). The exact motor equations inside are **[UNVERIFIED]** (closed source).
- **Both** rotor position and velocity must be set every step, or simulated PID and current limits misbehave
  ([CTRE6 simulation intro](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/simulation/simulation-intro.html)).
- **Orientation:** a `ChassisReference` (counterclockwise-positive or clockwise-positive) describes the mechanical
  linkage. The sim state ignores the runtime "invert" setting on purpose, so an invert bug in robot code shows up in sim
  the way it would on the robot (same page).
- **CAN bus timing is simulated:** status signals arrive at their configured rates, so a value set in sim can take a
  frame to appear in the API (same page). In unit tests CTRE suggests raising signal rates to 1000 Hz to avoid flaky
  timing (same page). Limitation: all CAN buses are merged into one, so IDs must be unique across buses (same page).

### 2.3 Phoenix 6 swerve simulation (deliberately simple)

From CTRE's docs ([swerve simulation](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/mechanisms/swerve/swerve-simulation.html))
and a team's copy of CTRE's `SimSwerveDrivetrain` source ([254 copy](https://github.com/virtualkyle378/254-FRC-2024-Public/blob/main/src/main/java/com/team254/lib/ctre/swerve/SimSwerveDrivetrain.java)):

- Each module has two `DCMotorSim`s (steer and drive) with a gear ratio and an inertia. Robot mass and robot rotational
  inertia are **not** modeled; only module inertias are. No scrub, no wheel slip.
- **Friction as a voltage dead band:** if the commanded voltage is below the "friction voltage", the plant gets 0 V;
  otherwise the friction voltage is subtracted (toward zero) before the plant sees it.
- After stepping, rotor position and velocity are written back (times the gear ratio), the CANcoder gets the
  mechanism angle (no gear ratio), and the Pigeon 2's yaw is integrated from the module states:
  `yaw += ω_chassis(from kinematics of measured module states) · dt`.
- Update rate: a WPILib `Notifier` at `kSimLoopPeriod = 0.004` s (4 ms, 250 Hz) instead of the 20 ms robot loop,
  because simulated on-device PID behaves more like hardware when the sim steps faster (docs page above).
- Known artifact: the robot drifts while rotating because steer inertia and control latency are simulated; tuning steer
  gains reduces it (docs page above).

### 2.4 REVLib `SparkSim`: what the fake Spark does

From the API reference ([SparkSim javadoc](https://codedocs.revrobotics.com/java/com/revrobotics/spark/sparksim)) and
the feature overview ([REVD sim feature overview](https://docs.revrobotics.com/revlib/spark/sim/revlib-simulation-feature-overview)):

- Constructed with the Spark and a WPILib `DCMotor` (for example `DCMotor.getNEO(1)`); two followers on one gearbox are
  one `DCMotor.getNeoVortex(2)` and one `SparkSim`.
- `iterate(velocityRPM, vbus, dt)`, once per sim tick: takes the plant's motor velocity, the bus voltage, and the time
  step; updates the Spark's simulated position and velocity; runs closed-loop control (position, velocity, current),
  MAXMotion profiles, arbitrary feedforward, voltage compensation, limit switches, soft limits, and smart current
  limiting with algorithms "translated from" Spark firmware; sets motor current. The internal state **lags the input
  slightly because of the device's internal filtering, and noise is added** (javadoc).
- `setMotorCurrent()` lets you override current if your plant computes it; `getAppliedOutput()` in [-1, 1] times bus
  voltage is the plant input. Encoder, absolute encoder, and limit switch sims are separate objects;
  `SparkSimFaultManager` throws any fault on demand (javadoc; [REVD changelog 2025.0.0](https://docs.revrobotics.com/revlib/changelog)).
- Example loop: plant `update(0.02)`, then `iterate(rad/s → RPM, RoboRioSim.getVInVoltage(), 0.02)`, then
  `BatterySim` sag from the plant's current ([REVD getting started](https://docs.revrobotics.com/revlib/spark/sim/simulation-getting-started)).
- How large the filter lag and noise are is **[UNVERIFIED]** (not documented). A hint: SysId's REV presets assume a
  measurement delay of 112 ms for the NEO's built-in encoder velocity and 81.5 ms for other encoders (section 6.4).

### 2.5 What is missing from all vendor sims

No game pieces, no field contact, no wheel slip, no robot mass. Those come from the user's plant (WPILib), a physics
engine (maple-sim, Unity, and others covered in sibling files), or nothing. **[Inference]** For Queen Bee this means
the vendor approach is a model for the *device* layer only; the drive, turret, and ball physics stay in Queen Bee's own
plants.

---

## 3. 3D CAD, mechanism poses, and motion

None of the five tools renders robot CAD. The 3D-relevant parts are:

- **PhotonVision's camera pose math** (section 5) works in full `Pose3d` and `Transform3d`, and its debug output is a
  `Field2d` with the robot, the latency-corrected camera poses, and each camera's visible tags
  ([PV `VisionSystemSim.java`](https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/VisionSystemSim.java)).
- **Moving cameras:** `adjustCamera(cameraSim, robotToCamera)` appends a timestamped robot-to-camera transform to a
  per-camera interpolating buffer, meant for gimbals and turrets; each frame looks it up at the frame's **capture** time
  (same file; [PV simulation docs](https://docs.photonvision.org/en/latest/docs/simulation/simulation-java.html)).
  This is exactly Kinetic gap G5 and Queen Bee's turret Limelight.
- **Simulated video:** PhotonVision draws a grayscale raw stream (warped 36h11 tag images at the projected corners,
  optional field wireframe) and a processed stream (detected corners, crosshair) as MJPEG on ports 1181 and 1182; both
  can be turned off for slow laptops, and tag detection and pose results still work
  ([PV simulation docs](https://docs.photonvision.org/en/latest/docs/simulation/simulation-java.html);
  [PV `PhotonCameraSim.java`](https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/PhotonCameraSim.java)).

---

## 4. Trajectories, motion profiles, jerk, PID, and loop timing

### 4.1 On-device profiles that run in sim

- **Phoenix 6 Motion Magic:** trapezoid, or S-curve when `MotionMagicJerk` is set; never exceeds cruise velocity,
  acceleration, or jerk; short moves become triangles. Example config: 80 rps, 160 rps/s (0.5 s to full speed), 1600
  rps/s² (0.1 s jerk ramp). **Motion Magic Expo** follows an exponential curve shaped by the mechanism's own kV and kA:
  max velocity `= V_supply / kV`, max acceleration from rest `= V_supply / kA`; CTRE says it reduces overshoot and time to
  target versus a trapezoid. Dynamic versions (limits changed mid-move) need a Pro license and CANivore
  ([CTRE6 Motion Magic](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/motion-magic.html)).
- **REV MAXMotion** position and velocity modes are "fully simulated" ([REVD sim feature overview](https://docs.revrobotics.com/revlib/spark/sim/revlib-simulation-feature-overview)).
- Talon FX and Spark closed loops run at 1 kHz on the device (SysId presets use a 1 ms period for CTRE v6 and REV,
  section 6.4).

**[Inference]** The Expo idea transfers well to FTC: an exponential profile needs only the kV and kA Kinetic already
measures, so the lift and turret profiles automatically slow down with a weak battery (`V_supply` in the formula)
instead of asking for an acceleration the motor cannot give.

### 4.2 Loop time and slowdowns (Phoenix 6 odometry thread)

From a team's copy of CTRE's `SwerveDrivetrain` ([254 copy](https://github.com/virtualkyle378/254-FRC-2024-Public/blob/main/src/main/java/com/team254/lib/ctre/swerve/SwerveDrivetrain.java),
lines 130 to 265 and 342 to 385) and the [swerve overview](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/mechanisms/swerve/swerve-overview.html):

- Odometry and drive control run in their **own thread**, not the 20 ms robot loop: 250 Hz on CAN FD (CANivore), 100 Hz
  otherwise, with an adjustable thread priority.
- Each pass blocks on `waitForAll(2 / f, signals)` (wait up to two periods for fresh data from every module) on CAN FD,
  or sleeps `1 / f` and refreshes otherwise. A good read counts as a "successful DAQ", a timeout as a "failed DAQ"; the
  pose is reported valid only after 3 successful reads.
- **Loop period measurement:** `average = movingAverage50(median3(now - last))`. The code comment says the peaks it
  removes are garbage-collection pauses. Both the averaged period and the DAQ counts are published.
- Gyro yaw is **latency compensated** with its angular velocity before the odometry update
  (`getLatencyCompensatedValue(yaw, yawRate)`; the API describes it as using the slope signal and the signal's latency,
  with an optional cap for stale signals; [BaseStatusSignal API](https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/BaseStatusSignal.html)).
  **[Inference]** The formula is `value + slope · min(age, cap)`; CTRE does not print it.
- The control request (field-centric drive, path following) is applied **inline right after** each odometry update, so
  control runs at the odometry rate.

### 4.3 Status-signal rates and the bus (also simulated)

Signals have per-signal rates; signals in one frame use the highest requested rate; `optimizeBusUtilization()` drops
unrequested signals to 4 Hz (2026 default); CTRE warns of trouble above 90% bus use
([CTRE6 status signals](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/api-usage/status-signals.html);
[CTRE6 changelog](https://v6.docs.ctr-electronics.com/en/stable/docs/yearly-changes/yearly-changelog.html)). Because the
sim reproduces this timing, a robot program that reads stale data on the real bus also reads stale data in sim.

### 4.4 Log replay through the device layer (Phoenix 6 Hoot Replay)

Hoot Replay plays a recorded `.hoot` log back into the simulated devices: every device status signal is replayed
automatically, the robot enables and runs through the logged match, configs and control requests are ignored, playback
can be paused, sped up, or stepped with `stepTiming(dt)`, and a new log is written next to the old one.
`HootAutoReplay` registers custom inputs (getter and setter lambdas) and can also replay the timestamp and joysticks.
Limits: one log at a time, a Pro-licensed device must be in the log
([CTRE6 Hoot Replay](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/api-usage/hoot-replay.html)).

---

## 5. AprilTags, cameras, and odometry

### 5.1 PhotonVision: the camera model (`SimCameraProperties`)

Source: [PV `SimCameraProperties.java`](https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/SimCameraProperties.java).

**Intrinsics from resolution and diagonal FOV** (`setCalibration(w, h, fovDiag)`; FOV clamped to 1 to 179 degrees):

```
fovW = 2·atan( tan(fovDiag/2) · w / hypot(w, h) )
fovH = 2·atan( tan(fovDiag/2) · h / hypot(w, h) )
cx = w/2 - 0.5     cy = h/2 - 0.5
fx = cx / tan(fovW/2)     fy = cy / tan(fovH/2)
```

Distortion is a vector of 8 zeros unless you load a real calibration. The real presets carry measured fx, fy, cx, cy,
and 5 distortion terms (see the table below), but the sim projection path uses whatever coefficients are set
(`OpenCVHelp.projectPoints` with intrinsics and distortion, [PV `PhotonCameraSim.java`](https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/PhotonCameraSim.java)).

**Corner noise** (`setCalibError(avgPx, stdDevPx)`), applied to each projected corner separately:

```
error = avgPx + N(0,1) · stdDevPx        (a length; can come out negative)
θ     = Uniform(-π, π)                    (a random direction)
corner' = corner + error · (cos θ, sin θ)
```

When a real calibration file is loaded, `avgPx` is the mean of the per-view reprojection errors and `stdDevPx` the
calibration's standard deviation, so the sim noise equals the measured calibration quality.

**Latency and frame timing:**

```
latencyMs      = max(0, avgLatencyMs + N(0,1) · latencyStdDevMs)
frameSpeedMs   = max(1000 / fps, exposureTimeMs)
msUntilNextFrame = frameSpeedMs + max(0, latencyMs - frameSpeedMs)
```

So exposure caps the frame rate, and a frame whose latency is longer than one frame period delays the next frame.

**Presets** (same file; measured cameras):

| Preset | Resolution | fx, fy | Pixel error avg, std | FPS | Latency avg, std (ms) |
|---|---|---|---|---|---|
| `PI4_LIFECAM_320_240` | 320 × 240 | 328.3, 318.1 | 0.21, 0.0124 | 30 | 30, 10 |
| `PI4_LIFECAM_640_480` | 640 × 480 | 669.1, 647.0 | 0.26, 0.046 | 15 | 65, 15 |
| `LL2_640_480` | 640 × 480 | 511.2, 514.5 | 0.25, 0.05 | 15 | 35, 8 |
| `LL2_960_720` | 960 × 720 | 769.7, 773.8 | 0.35, 0.10 | 10 | 50, 15 |
| `LL2_1280_720` | 1280 × 720 | 1011.4, 1008.5 | 0.37, 0.06 | 7 | 60, 20 |

There is no Limelight 3A preset (the 3A is the FTC camera). The PhotonVision pose-estimation example uses 960 × 720,
90 degrees, 0.35 ± 0.10 px, 15 FPS, 50 ± 15 ms ([PV example `Vision.java`](https://github.com/PhotonVision/photonvision/blob/main/photonlib-java-examples/poseest/src/main/java/frc/robot/Vision.java)).

**Pixel to angle** (same file): `yaw = atan2(cx - px, fx)` (positive left), `pitch = atan2(py - cy, fy)` (positive
down); a corrected pitch uses `atan2(-dy, fy / cos(atan(dx / fx)))` to remove the yaw coupling.

### 5.2 PhotonVision: one simulated frame (`VisionSystemSim.update` and `PhotonCameraSim.process`)

Sources: [PV `VisionSystemSim.java`](https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/VisionSystemSim.java),
[PV `PhotonCameraSim.java`](https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/PhotonCameraSim.java).

1. Every robot loop, `update(truePose)` stores the **true** sim pose (not odometry) in a 1.5 s interpolating buffer.
2. For each camera, `consumeNextEntryTime()` says whether a frame is due (frame timing from 5.1; it catches up at most
   50 frames, then jumps to now).
3. If due: sample a latency; capture time = now - latency; look up the robot pose **and** the robot-to-camera transform
   at the capture time; camera pose = robot pose + transform. If no pose is stored near that time, the origin is used.
4. Target checks before projecting: target center inside the horizontal and vertical FOV; planar target facing the
   camera (angle under 90 degrees); distance under `maxSightRange` (default unlimited). **No occlusion test** (one tag
   cannot hide behind another or behind field parts).
5. Project the tag's 4 corners with OpenCV (intrinsics plus distortion), add pixel noise (5.1), then keep the target
   only if all noisy corners are inside the image and the area is at least `minTargetArea` (default 100 px). Targets are
   processed farthest first and capped at 50.
6. **Single tag:** `solvePnP` with OpenCV's `SOLVEPNP_IPPE_SQUARE` on the noisy corners gives a best and an alternate
   pose; **ambiguity = reprojection error of best / reprojection error of alternate** (near 1 means the two poses fit
   equally well). If the error is NaN it nudges one corner by 0.001 px and tries once more
   ([PV `OpenCVHelp.java`](https://github.com/PhotonVision/photonvision/blob/main/photon-targeting/src/main/java/org/photonvision/estimation/OpenCVHelp.java)).
7. **Multi-tag:** with 2 or more known tags, `SOLVEPNP_SQPNP` on all corners at once gives one camera pose (no
   alternate, so no ambiguity), using the tag layout given to the camera sim (same files).
8. Publish the result stamped with the receive time (now) and the latency, so the robot code sees a frame that is
   `latency` old, exactly as on a real coprocessor.

Because the robot code runs real PnP on noisy corners, the simulated pose error grows with distance and steep viewing
angles the same way the real one does, without a hand-written "noise vs distance" model **[Inference]**.

### 5.3 PhotonVision: using the estimates (`PhotonPoseEstimator`)

Source: [PV `PhotonPoseEstimator.java`](https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/PhotonPoseEstimator.java).

- Strategies: lowest ambiguity; closest to camera height; closest to a reference pose; average of best targets weighted
  by 1/ambiguity; multi-tag PnP on the coprocessor or on the RIO; **`PNP_DISTANCE_TRIG_SOLVE`** (distance to the best
  tag plus the camera's yaw and pitch to it plus a gyro heading from a timestamped buffer: a 2D pose that cannot flip);
  **`CONSTRAINED_SOLVEPNP`** (assumes the robot is flat on the floor; cost = sum of squared corner reprojection errors
  plus, optionally, heading error times `headingScaleFactor`; about 2 ms on a roboRIO per the source comments).
- Heading samples go into a `TimeInterpolatableBuffer` with `addHeadingData(timestamp, heading)` and are looked up at the
  frame's timestamp; `resetHeadingData` clears it after a pose reset.

**Trust heuristic** in the official example ([PV example `Vision.java`](https://github.com/PhotonVision/photonvision/blob/main/photonlib-java-examples/poseest/src/main/java/frc/robot/Vision.java),
[`Constants.java`](https://github.com/PhotonVision/photonvision/blob/main/photonlib-java-examples/poseest/src/main/java/frc/robot/Constants.java)):

```
base = (2+ tags) ? (0.5 m, 0.5 m, 1 rad) : (4 m, 4 m, 8 rad)
if (1 tag and average tag distance > 4 m) reject
stdDevs = base · (1 + avgDist² / 30)
```

**[Inference]** Kinetic's `KineticPoseEstimator` setting `distanceScaleIn2 = 46,500 in²` is exactly 30 m² (30 × 1550
in² per m²), so Kinetic already uses this PhotonVision heuristic; its `multiTagScale` 0.25 differs from PhotonVision's
0.125 (0.5 / 4) for x and y.

**Odometry noise in the example sim.** PhotonVision's example swerve sim keeps a noiseless "actual" pose for the camera
sim and gives the robot code `getNoisyModulePositions(driveStdDev, steerStdDev)` (Gaussian noise added to each module's
distance and angle), so odometry drifts away from the truth and vision has something to correct
([PV example `SwerveDriveSim.java`](https://github.com/PhotonVision/photonvision/blob/main/photonlib-java-examples/poseest/src/main/java/frc/robot/subsystems/drivetrain/SwerveDriveSim.java)).

### 5.4 The example swerve sim's static friction trick (worth copying)

Same file, `calculateX`. A naive `kS · sgn(v)` term makes a stopped mechanism chatter back and forth across zero. The
example instead:

1. Steps the plant with no input and computes the input that would bring velocity exactly to zero this step.
2. Lets friction supply up to `kS` of that stopping input (so a slow mechanism stops cleanly instead of reversing).
3. If friction stopped the motion, it also resists the new input by up to `kS` (so the motor must beat static friction
   to start again); if the input would reverse the motion, friction resists only the part past the reversal.

It then computes each motor's battery current as `I_batt = (V_in / V_batt) · clamp(V_in - ω/Kv, toward 0) / R`
(regeneration ignored), which is the stator current times the duty cycle (section 6.1).

### 5.5 Limelight: formats and what a sim must reproduce

Limelight has no simulator, but its documented outputs define what a fake Limelight must produce:

- **botpose arrays** (`botpose`, `botpose_wpiblue`, `botpose_orb` for MegaTag2, and others): x, y, z (m), roll, pitch,
  yaw (deg), total latency (`cl + tl`, ms), tag count, tag span, average tag distance, average tag area
  ([LLD NetworkTables API](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api)).
- **Latency:** `cl` = capture latency, from the end of exposure of the sensor's middle row to the start of the pipeline;
  `tl` = pipeline latency (same page).
- **`stddevs`**: 12 numbers, MegaTag1 x, y, z, roll, pitch, yaw then MegaTag2 the same (same page). In FTC these are
  `LLResult.getStddevMt1()` and `getStddevMt2()` (JSON keys `stdev_mt1`, `stdev_mt2`; XRC `LLResult.java` lines 279 to
  290).
- **MegaTag2** needs the robot heading every frame (`SetRobotOrientation(yaw, yawRate, pitch, pitchRate, roll,
  rollRate)`, degrees and deg/s) and gives one unambiguous pose even from a single tag; the doc example rejects updates
  when the gyro rate exceeds 360 deg/s and uses standard deviations (0.7 m, 0.7 m, effectively infinite yaw) because the
  gyro owns heading ([LLD MegaTag2](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2)).
  How MegaTag2 solves internally is **[UNVERIFIED]** (not documented).
- **Limelight 4 IMU modes** 0 to 4 (external only, external seed, internal only, internal with MegaTag1 assist,
  internal with external assist; assist filter alpha default 0.001) (same page).
- **`throttle_set`** skips frames to reduce heat, recommended 100 to 200 while disabled; outputs are held, not zeroed,
  during skipped frames ([LLD NetworkTables API](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api)).

### 5.6 The FTC `Limelight3A` driver: timing details that matter for Queen Bee

From the SDK source as extracted by OpenFTC (XRC `Limelight3A.java`, `LLResult.java`; SDK v10.3):

- Transport: HTTP to `http://<ip>:5807`. A background single-thread scheduler calls `GET /results` at a fixed rate set
  by `setPollRateHz` (clamped 1 to 250 Hz; can only be changed while stopped); connect and read timeouts 100 ms.
- `isConnected()` is true if a result arrived in the last 250 ms.
- Each `LLResult` is stamped with `System.currentTimeMillis()` **when the Control Hub parsed it**, not when the image
  was taken. `getStaleness()` = now - that stamp. **[Inference]** The capture time on the Control Hub clock is about
  `controlHubTimeStamp - (captureLatency + targetingLatency)` minus the HTTP transfer time, which the driver does not
  measure; Queen Bee's fusion should use that, not the receive time.
- `updateRobotOrientation(yaw)` sends `[yaw, 0, 0, 0, 0, 0]` with a **synchronous HTTP POST on the calling thread**
  (read timeout 15 s). So the yaw rate is always sent as 0, and a slow or missing camera can stall the OpMode loop for
  as long as the connect timeout (100 ms) or longer **[Inference from the code; measure it]**. Calling it from a helper
  thread or at a capped rate keeps the main loop safe.
- `getBotpose_MT2()` reads `botpose_orb` in the FTC frame (field center origin); the docs' FTC example treats results
  under 100 ms stale as fresh ([LLD FTC programming](https://docs.limelightvision.io/docs/docs-limelight/apis/ftc-programming)).

---

## 6. PID tuning, system identification, and current

### 6.1 Current and current limits

- **Stator vs supply** (CTRE, [current limits guide](https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/talonfx/improving-performance-with-current-limits.html)):
  stator current is proportional to torque; supply current is what the battery sees; ignoring losses,
  `I_supply = I_stator · duty` (at 50% output, 80 A stator is about 40 A supply). A stator limit caps torque, which
  stops wheel slip and limits acceleration (their example: about 170 rot/s² unlimited vs 75 rot/s² with an 80 A
  limit). Battery sag model: `V_loaded = V_unloaded - I_total · R_battery`, but measure it.
- **Phoenix 6 defaults** ([CurrentLimitsConfigs](https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/configs/CurrentLimitsConfigs.html)):
  stator 120 A on; supply 70 A on; after 1.0 s at the supply limit it drops to a lower limit of 40 A until current falls
  below 40 A. The sim computes these currents and enforces the limits (section 2.2).
- **Finding a stator limit for traction:** push the robot into a wall, ramp voltage slowly, plot velocity and stator
  current, and set the limit below the current where the wheels start to slip (CTRE guide above).
- **REV** ports its smart current limit into `SparkSim.iterate` (section 2.4).

### 6.2 SysId: test design

From [WPI `SysIdRoutine.java`](https://github.com/wpilibsuite/allwpilib/blob/main/commandsv2/src/main/java/org/wpilib/command2/sysid/SysIdRoutine.java)
and the [SysId introduction](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/introduction.html):

- Four tests: quasistatic forward and reverse (voltage ramps at 1 V/s by default, so acceleration is near zero and kS
  and kV dominate) and dynamic forward and reverse (a 7 V step by default, so acceleration is large and kA shows);
  timeout 10 s each. Each loop logs the test state, voltage, position, and velocity to a WPILib data log.
- Models: simple motor `V = kS sgn(v) + kV v + kA a`; elevator adds constant `kG`; arm adds `kG cos θ`.

### 6.3 SysId: the fit

From [WPI `FeedforwardAnalysis.cpp`](https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/cpp/analysis/FeedforwardAnalysis.cpp)
and [`FilteringUtils.cpp`](https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/cpp/analysis/FilteringUtils.cpp):

- **Preprocessing:** acceleration from a 3-sample central finite difference of velocity (using the mean time step,
  ignoring steps over 500 ms); optional median filter on velocity; quasistatic samples below a velocity threshold are
  dropped (the threshold defaults to the measured noise floor); dynamic tests are trimmed to start at the acceleration
  peak (first sample past 0.8 × peak, a tolerance the comment ties to current limiting) and to end when speed first
  passes 0.9 × max speed.
- **Regression:** each sample is one row: `a = α v + β V + γ sgn(v) [+ δ] [+ δ cos θ + ε sin θ]`, solved by ordinary
  least squares over all four tests together. Then:

```
kA = 1/β     kV = -α/β     kS = -γ/β
elevator: kG = -δ/β
arm:      kG = hypot(δ, ε)/β     offset = atan2(ε, -δ)
```

  The arm form fits both `cos` and `sin` terms so it also finds the angle offset of the arm's zero.
- **Data quality check:** eigen-decompose `XᵀX`; any eigenvalue (times its eigenvector's biggest component) at or
  under 10 flags the matching gain as "not enough data" (for example, no slow data means kS cannot be trusted). Results
  also report R² and RMSE.

### 6.4 SysId: feedback gains from LQR

From [WPI `FeedbackAnalysis.cpp`](https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/cpp/analysis/FeedbackAnalysis.cpp),
[`FeedbackControllerPreset.hpp`](https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/include/wpi/sysid/analysis/FeedbackControllerPreset.hpp),
[WPI `LinearQuadraticRegulator.java`](https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/controller/LinearQuadraticRegulator.java),
and [SysId analyzing gains](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/analyzing-gains.html):

- Plant from the fit: velocity `dv/dt = -(kV/kA) v + (1/kA) V`; position adds `dx/dt = v`.
- The user enters the **max acceptable error** (position and velocity) and **max control effort** (volts, never over
  12). These become LQR weights by Bryson's rule (`StateSpaceUtil.costMatrix`, one over tolerance squared).
- LQR is solved for the controller's period, then **latency compensated**: `K ← K · (Ad - Bd K)^(delay / dt)`.
  Position: `kP = K[0]`, `kD = K[1]` (divided by the period if the controller is not time-normalized). Velocity:
  `kP = K[0]`. If `kA` is about 0 (under 1e-7), position uses a velocity-input model and velocity returns 0 gains.
- **Presets** (output scale, velocity time factor, period, normalized, measurement delay):

| Preset | Output scale | Period | Measurement delay |
|---|---|---|---|
| WPILib (default) | 1 | 20 ms | 0 |
| CTRE Phoenix 6 | 1 | 1 ms | 1 ms |
| CTRE Phoenix 5 | 1023/12 (velocity per 100 ms) | 1 ms | 81.5 ms |
| REV, NEO built-in encoder | 1/12 (velocity per minute) | 1 ms | 112 ms |
| REV, other encoders | 1/12 | 1 ms | 81.5 ms |
| Venom | 4096/12 | 1 ms | 5 ms |

  For your own moving-average filter, the docs give `delay = T (n - 1) / 2` (T = sample period, n = window): 20 ms
  and 5 samples is 40 ms.

**[Inference]** The big lesson for FTC is the delay column: velocity filters on smart controllers add 80 to 110 ms of
delay, and LQR with latency compensation is how SysId keeps the suggested kP from oscillating. FTC hub encoder
velocity and Pinpoint velocity have their own filtering whose delay should be measured and put into both the sim
(as sensor lag) and any gain calculation.

---

## 7. Topic matrix

| Topic | Phoenix 6 sim | REVLib SparkSim | PhotonVision sim | Limelight | SysId |
|---|---|---|---|---|---|
| Physics | None inside; user plant (DCMotorSim). Swerve: ideal, module inertia only, friction dead band | None inside; user plant; device adds filter lag and noise | None (needs the sim pose) | None | Fits `kS, kV, kA, kG`; exact-discretized model plant |
| 3D CAD and poses | None | None | Full Pose3d camera and tag math; turret transform buffer; MJPEG video with tag images | None | None |
| Trajectories and jerk | Motion Magic trapezoid, S-curve (jerk), Expo (from kV, kA) run in sim | MAXMotion position and velocity run in sim | None | None | Quasistatic ramp and dynamic step test inputs |
| PID tuning | On-device 1 kHz PID simulated | Closed loop simulated | None | None | LQR gains with latency compensation, per-controller presets |
| Current and limits | Stator and supply current computed; limits enforced; supply lower limit after time | Current computed; smart current limit ported | None | None | Data trimming tolerant of current limiting |
| Loop time | CAN frame timing simulated; odometry thread 250 or 100 Hz; median plus moving-average period | Not documented | Frame rate, exposure, latency model; catch-up cap | `throttle_set`; FTC poll 1 to 250 Hz | Controller period in presets |
| AprilTags and odometry | Pigeon yaw from module kinematics; latency-compensated yaw; vision via estimator | None | Noisy corners, real IPPE and SQPNP, ambiguity, multi-tag, pose buffer, std dev heuristic | MegaTag1 and 2, std devs, IMU modes; FTC staleness | None |

---

## 8. Most transferable ideas for Queen Bee (new, not already in the design notes)

1. **Copy PhotonVision's camera noise model, not a hand-made "error vs distance" curve.** In Queen Bee's sim Limelight:
   build intrinsics from the Limelight 3A's resolution and FOV (or its real calibration), project the 4 corners of each
   tag, add `avg + N(0,1)·std` pixel noise in a random direction, drop tags whose noisy corners leave the image or whose
   area is under a minimum, then run real PnP (OpenCV's IPPE for one tag) and report ambiguity as the error ratio. Pose
   error then grows with range and angle by itself (sections 5.1 and 5.2). Start values: PhotonVision's LL2 presets
   (0.25 to 0.37 px, 35 to 60 ms) until the 3A is measured [the 3A numbers are **UNVERIFIED**].
2. **Turret-mounted camera: keep two time-stamped buffers in the sim**, like `VisionSystemSim`: the true robot pose
   (1.5 s) and the robot-to-camera transform (from the true turret angle and lift height). Each frame uses both at
   capture time. The robot code does the mirror image with its own `PoseHistory` and turret-angle history. A JUnit test
   can then check that the robot's reconstructed pose matches the truth while the turret turns at full speed (Kinetic
   G5).
3. **Sim truth vs robot belief.** Like PhotonVision's example, the camera sim and wall-sensor sims read the noiseless
   true pose; the Pinpoint sim returns the true motion plus drift and noise. That is the only way the fusion code gets
   tested (otherwise every sensor agrees).
4. **Limelight 3A timing in the sim and on the robot.** Stamp sim results the way the SDK does (receive time on the
   hub clock, `staleness`, `cl`, `tl`), and have Queen Bee compute capture time as receive time minus `cl + tl` minus a
   measured transfer delay. Never call `updateRobotOrientation` (a blocking HTTP POST) in the main loop without a time
   cap; the sim's fake REST server should add a configurable delay and dropouts so a stall shows up in the loop-time
   JUnit budget (section 5.6).
5. **Use the Limelight's own `stdev_mt1` and `stdev_mt2`** as a cross-check of Queen Bee's trust model, and reproduce
   them in the sim from the PnP result spread [how Limelight computes them is **UNVERIFIED**].
6. **A device layer between IO and plant, with the device's real behavior.** Phoenix and REV both simulate what the
   controller does (control loop rate, filtering lag, current limit, bus timing), not just the motor. For Queen Bee: a
   sim REV hub motor object that applies power at the hub's update timing, reports encoder velocity through a filter
   with a measured delay, and reports current; a Pinpoint object that reports at its own rate with its own lag. **[The
   hub and Pinpoint timing numbers are UNVERIFIED; measure them.]**
7. **Friction that stops cleanly** (section 5.4): use PhotonVision's `calculateX` method in every Queen Bee plant
   (drive wheels, turret, lift, intake). It avoids the zero-speed chatter that a plain `kS·sgn(v)` term causes at a
   2 to 5 ms sim step.
8. **Step plants with the exact discrete model** (`Ad = e^(A dt)`), as SysId's `SimpleMotorSim` does, so the sim is
   stable at any time step and with `--speed max` (section 2.1).
9. **Current that matches the hub's reading:** compute stator current `(V - ω/Kv)/R` for torque and current limits, and
   supply current `= stator · duty` for battery sag and the hub's current readout (sections 2.1 and 6.1).
10. **Measure loop period like CTRE:** publish `movingAverage50(median3(dt))` and, separately, the worst `dt` and a
    count of loops whose sensor reads failed or were stale (CTRE's successful and failed DAQ counts). The median step
    hides garbage-collection spikes from the average, so the spikes must be logged on their own (section 4.2).
11. **Latency-compensate the heading** before odometry and pose fusion: `yaw + yawRate · age`, capped (section 4.2).
    The same formula pushes a Limelight pose forward from capture time to now.
12. **Motion profiles from kV and kA (Expo style).** For the lift and turret, use an exponential profile with
    `v_max = V_battery / kV` and `a_max = V_battery / kA`, so the profile adapts to battery sag automatically (section
    4.1). Add a jerk limit only where game pieces slip.
13. **SysId-style fit and gain checks in Kinetic's Measure flow:** fit `a = αv + βV + γ sgn(v)` by OLS over slow-ramp
    and step data together, recover `kS, kV, kA` (and the arm's angle offset from the `cos`, `sin` pair), refuse to
    report a gain whose eigenvalue test fails, and suggest PD gains with LQR plus latency compensation using the
    measured sensor delay (section 6).
14. **Replay through the device layer** (Hoot Replay style): feed a recorded match's sensor values back through Queen
    Bee's sim IOs on the sim clock, so a bug seen on the field can be re-run on the laptop with the same inputs
    (section 4.4). Kinetic's JSON Lines recordings could be the source **[Inference: needs the raw sensor values in
    the recording]**.

---

## 9. Gaps and open questions

- Phoenix 6's internal motor and current equations, and whether its sim runs real firmware or a port: **UNVERIFIED**
  (CTRE docs say "high-fidelity" and "automatically calculates current", nothing more).
- REV's filter lag size and noise level in `SparkSim.iterate`: **UNVERIFIED**.
- MegaTag2's internal solver and how Limelight computes its standard deviations: **UNVERIFIED** (not published).
- Limelight 3A camera intrinsics, pixel error, and latency for a sim preset: **UNVERIFIED** (measure with a calibration
  and the `cl`, `tl` fields).
- PhotonVision's sim has no occlusion test; field parts and robots never block a tag. Queen Bee's sim should add a
  simple ray check against the HIVE and other robots if tags can be blocked on the 2026-27 field **[Inference]**.

---

## 10. Sources

- CTRE Phoenix 6 simulation intro: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/simulation/simulation-intro.html
- CTRE Phoenix 6 simulation intro (source text): https://phoenix-6-testing.readthedocs.io/en/latest/_sources/docs/api-reference/simulation/simulation-intro.rst.txt
- CTRE requirements page (platform list, via search): https://phoenix-6-testing.readthedocs.io/en/latest/docs/installation/requirements.html
- CTRE TalonFXSimState API: https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/sim/TalonFXSimState.html
- CTRE swerve simulation: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/mechanisms/swerve/swerve-simulation.html
- CTRE swerve overview: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/mechanisms/swerve/swerve-overview.html
- CTRE status signals: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/api-usage/status-signals.html
- CTRE BaseStatusSignal API: https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/BaseStatusSignal.html
- CTRE Motion Magic: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/motion-magic.html
- CTRE current limits guide: https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/talonfx/improving-performance-with-current-limits.html
- CTRE CurrentLimitsConfigs API: https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/configs/CurrentLimitsConfigs.html
- CTRE Hoot Replay: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/api-usage/hoot-replay.html
- CTRE 2026 changelog: https://v6.docs.ctr-electronics.com/en/stable/docs/yearly-changes/yearly-changelog.html
- Team copy of CTRE `SimSwerveDrivetrain`: https://github.com/virtualkyle378/254-FRC-2024-Public/blob/main/src/main/java/com/team254/lib/ctre/swerve/SimSwerveDrivetrain.java
- Team copy of CTRE `SwerveDrivetrain` (odometry thread): https://github.com/virtualkyle378/254-FRC-2024-Public/blob/main/src/main/java/com/team254/lib/ctre/swerve/SwerveDrivetrain.java
- REVLib simulation getting started: https://docs.revrobotics.com/revlib/spark/sim/simulation-getting-started
- REVLib simulation feature overview: https://docs.revrobotics.com/revlib/spark/sim/revlib-simulation-feature-overview
- REVLib SparkSim javadoc: https://codedocs.revrobotics.com/java/com/revrobotics/spark/sparksim
- REVLib changelog: https://docs.revrobotics.com/revlib/changelog
- PhotonVision Java simulation docs: https://docs.photonvision.org/en/latest/docs/simulation/simulation-java.html
- PV `SimCameraProperties.java`: https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/SimCameraProperties.java
- PV `PhotonCameraSim.java`: https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/PhotonCameraSim.java
- PV `VisionSystemSim.java`: https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/VisionSystemSim.java
- PV `OpenCVHelp.java`: https://github.com/PhotonVision/photonvision/blob/main/photon-targeting/src/main/java/org/photonvision/estimation/OpenCVHelp.java
- PV `PhotonPoseEstimator.java`: https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/PhotonPoseEstimator.java
- PV example `Vision.java`: https://github.com/PhotonVision/photonvision/blob/main/photonlib-java-examples/poseest/src/main/java/frc/robot/Vision.java
- PV example `Constants.java`: https://github.com/PhotonVision/photonvision/blob/main/photonlib-java-examples/poseest/src/main/java/frc/robot/Constants.java
- PV example `SwerveDriveSim.java`: https://github.com/PhotonVision/photonvision/blob/main/photonlib-java-examples/poseest/src/main/java/frc/robot/subsystems/drivetrain/SwerveDriveSim.java
- Limelight NetworkTables API: https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api
- Limelight MegaTag2: https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2
- Limelight FTC programming: https://docs.limelightvision.io/docs/docs-limelight/apis/ftc-programming
- FTC SDK `Limelight3A.java` (OpenFTC extraction): https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/limelightvision/Limelight3A.java
- FTC SDK `LLResult.java` (OpenFTC extraction): https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/limelightvision/LLResult.java
- YALL: https://github.com/Yet-Another-Software-Suite/YALL
- robototes REBUILT2026 vision sim: https://mintlify.wiki/robototes/REBUILT2026/simulation/vision-sim
- SysId introduction: https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/introduction.html
- SysId analyzing gains: https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/analyzing-gains.html
- WPI `SysIdRoutine.java`: https://github.com/wpilibsuite/allwpilib/blob/main/commandsv2/src/main/java/org/wpilib/command2/sysid/SysIdRoutine.java
- WPI `FeedforwardAnalysis.cpp`: https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/cpp/analysis/FeedforwardAnalysis.cpp
- WPI `FilteringUtils.cpp`: https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/cpp/analysis/FilteringUtils.cpp
- WPI `FeedbackAnalysis.cpp`: https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/cpp/analysis/FeedbackAnalysis.cpp
- WPI `FeedbackControllerPreset.hpp`: https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/include/wpi/sysid/analysis/FeedbackControllerPreset.hpp
- WPI `SimpleMotorSim.cpp`: https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/cpp/analysis/SimpleMotorSim.cpp
- WPI `LinearQuadraticRegulator.java`: https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/controller/LinearQuadraticRegulator.java
- WPI `DCMotor.java`: https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/system/DCMotor.java
- WPI `BatterySim.java`: https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/simulation/BatterySim.java
