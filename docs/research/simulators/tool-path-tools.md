# Path and trajectory tools: Choreo, PathPlanner, WPILib, Road Runner, Pedro Pathing, MeepMeep, FTC Dashboard, Panels

Research for the Queen Bee match simulator and Kinetic. Read on 2026-12-11. Every claim has a source link. Items I
could not confirm are marked [UNVERIFIED]. Math I derived myself (not from a source) is marked [calc]. This file adds to
`code/docs/design/notes-kinetic.md` (Kinetic's own A* pathfinder, forward and backward profile, holonomic controller, and
the Pedro converter, gap G3) and `notes-practice-shooting.md`; it does not repeat them.

Rule used for source code: I read files on github.com and raw.githubusercontent.com only. Nothing was cloned, downloaded,
or run.

---

## 0. The short version (what to steal)

1. **Speed-dependent acceleration limits from a motor curve** (PathPlanner, Choreo). Every planner here except Choreo
   and PathPlanner uses one constant max acceleration. PathPlanner computes, at every path sample, the torque the motor
   can still make at that wheel speed (`current = min(motor current at this speed and 12 V, current limit)`), subtracts a
   loss torque, caps it at the traction limit, and turns that into the allowed acceleration. That captures the fact that
   a robot accelerates hard from rest and weakly near top speed. Kinetic's generator should get the same option.
2. **The `torqueLoss` trick** (PathPlanner). Loss torque is chosen so that net torque is exactly zero at the measured
   top speed. One measured number (top speed) calibrates the whole motor model. Use it in the sim's drive plant.
3. **Pedro's braking model is the thing the sim must reproduce.** Pedro 3's Foresight follower does not use a time
   profile. Each loop it predicts where the robot would stop if it braked now (a linear plus a quadratic term in
   velocity, fitted on the robot) and slows only as much as that prediction needs. If the sim's drivetrain does not
   coast and brake like the real one, Pedro in the sim will overshoot or stop short in ways the real robot does not.
4. **Pedro's `FusionLocalizer` is a ready reference for Queen Bee's pose fusion.** Odometry deltas drive the
   prediction, noise grows with distance moved, vision corrections are applied at the camera timestamp and the stored
   odometry steps are replayed forward, Joseph-form covariance, and NaN axes are skipped. It has **no outlier gate**,
   so Queen Bee must add one.
5. **Replan without a jump** (PathPlanner). When a new path arrives mid-move, start sampling it at the time that
   matches where the robot already is, not at t = 0.
6. **Teleop acceleration limiting from physics** (PathPlanner's `SwerveSetpointGenerator`, from FRC 254). Each loop,
   find the largest fraction `s` of the step from the last command toward the driver's command that no wheel's torque,
   traction, or speed limit forbids. This is a principled replacement for fixed accel caps.
7. **Nobody limits jerk in path trajectories.** Choreo, PathPlanner, WPILib, and Road Runner 1.0 all have piecewise
   constant acceleration. Only Road Runner 0.5's one-dimensional `generateSimpleMotionProfile` had an S-curve (jerk)
   option. If Queen Bee wants jerk limits (tipping with the lift up), it is new work.
8. **Telemetry and competition switches** (PathPlanner). Four topics (current pose, target pose, active path, actual
   and commanded velocity), one `enableCompetitionMode()` call that stops all of it, and hot reload of paths only while
   disabled. That matches how Queen Bee must treat R704.

---

## 1. Identity (STEP 1)

| Tool | What it is | Who | License | Stack | Active? |
|---|---|---|---|---|---|
| **Choreo** | Desktop app that computes time-optimal trajectories by numerical optimization; robot library ChoreoLib follows them. Name stands for Constraint-Honoring Omnidirectional Route Editor and Optimizer. | SleipnirGroup (FRC community) | BSD-3-Clause | Tauri desktop app: TypeScript front end, Rust back end and CLI, C++ optimizer `trajoptlib` on the Sleipnir solver; ChoreoLib in Java, C++, Python | Yes. v2026.0.3 on 2026-04-06, v2027.0.0-alpha-3 on 2026-09-13 |
| **Sleipnir** | The solver under Choreo: reverse-mode autodiff, interior-point method, and a small modeling language for nonlinear programs | SleipnirGroup | BSD-3-Clause | C++23 core, Python package `sleipnirgroup-jormungandr` | Yes |
| **PathPlanner** | Desktop path editor (Bezier paths, autos) plus PathPlannerLib, which turns paths into trajectories on the robot, follows them, and pathfinds on the fly with AD* | Team 3015 (mjansen4857) | MIT | Flutter/Dart desktop app; PathPlannerLib in Java, C++, Python | Yes. v2026.1.2 on 2026-01-12 |
| **WPILib trajectory** | Library spline-to-trajectory generator (time parameterization with constraints), plus 1-D profiles (trapezoid, exponential) | WPILib (FIRST) | BSD-3-Clause | Java, C++, Python (`wpimath`) | Yes (2026 release; `main` is being restructured for 2027) |
| **Road Runner** | FTC motion planning library: splines, time-optimal velocity profiles, feedforward plus feedback following, tuning OpModes with web plots | acmerobotics (Ryan Brott) | MIT [UNVERIFIED for 1.0 repo license text] | Kotlin core, Java quickstart | Maintained but quiet: v1.0.1 on 2025-01-05 |
| **Pedro Pathing** | FTC path follower for Bezier paths. v3 adds the **Foresight** follower, a new path API, `PoseFactory`, and **AutoTune**, a robot-hosted tuning web page | Pedro Pathing org (FTC 10158 origin [UNVERIFIED]) | BSD-3-Clause | Java (Gradle, Kotlin DSL), web Visualizer in Svelte (Apache-2.0) | Very active. v3.0.0 on 2026-09-10, v3.0.2 on 2026-10-16 |
| **MeepMeep** | Desktop window that animates Road Runner trajectories on an FTC field before running them | Noah Bresler (0.5.x); acmerobotics fork for 1.0 | Not stated on either page | Kotlin/Java, Java2D window (inferred from the OpenGL flag tip) | 1.0 fork `com.acmerobotics.roadrunner:MeepMeep:0.1.7`; original deprecated |
| **FTC Dashboard** | Web dashboard served by the robot: telemetry, graphs, field overlay, `@Config` live variables, camera stream | acmerobotics | Linked, type not shown on page | Java server (DashboardCore plus FtcDashboard), React and TypeScript client (Vite), WebSocket | Yes (0.6.x line). Slothboard is a fork that supports Sloth hot reload |
| **Panels** (FTControl) | Web dashboard served by the robot, built entirely from plugins: OpMode control, telemetry, field view, graph, configurables (live variables), capture and replay, gamepad, Limelight proxy, camera stream, battery and pinger, lights, themes. Pedro Pathing's docs point users to it. | Lazar, FTC Team 19234 ByteForce | The repo's `library/LICENSE` is the FTC SDK's BSD-3 text (FIRST copyright); no separate project license found [UNVERIFIED] | Kotlin backend on the hub (NanoHTTPD for static files, NanoWSD WebSocket for data), Svelte frontend; installable as a browser PWA; port 8001 (`192.168.43.1:8001` on a Control Hub) | Yes. Panels 1.0 released; site shows v1.0.20 (December 2026). The older `ftcontrol` repo is archived (2025-08-26) |

Sources: Choreo repo https://github.com/SleipnirGroup/Choreo ; Choreo releases
https://api.github.com/repos/SleipnirGroup/Choreo/releases ; Sleipnir https://github.com/SleipnirGroup/Sleipnir ;
PathPlanner https://github.com/mjansen4857/pathplanner and releases
https://api.github.com/repos/mjansen4857/pathplanner/releases ; WPILib https://github.com/wpilibsuite/allwpilib ;
Road Runner releases https://api.github.com/repos/acmerobotics/road-runner/releases ; Pedro
https://github.com/Pedro-Pathing/PedroPathing and https://github.com/Pedro-Pathing/PedroPathing/releases/tag/v3.0.0 ;
Pedro Visualizer https://github.com/Pedro-Pathing/Visualizer ; MeepMeep https://github.com/NoahBres/MeepMeep ,
https://github.com/acmerobotics/MeepMeep , https://rr.brott.dev/docs/meepmeep/ ; FTC Dashboard
https://github.com/acmerobotics/ftc-dashboard ; Sloth https://github.com/Dairy-Foundation/Sloth ; Panels
https://panels.bylazar.com/ , https://github.com/ftcontrol/ftcontrol-panels , old docs https://ftcontrol.pages.dev/docs/panels/overview ,
archived repo https://github.com/lazarcloud/ftcontrol , server classes
https://github.com/ftcontrol/ftcontrol-panels/tree/main/library/Panels/src/main/java/com/bylazar/panels/server ;
Pedro's Panels page https://pedro-pathing.github.io/Docs/docs/panels (now redirects to pedropathing.com, where the
page returned 404 when fetched [UNVERIFIED: current location of Pedro's Panels guide]).

None of these names is ambiguous; confidence in identity is high for all of them.

---

## 2. Physics models (what "the robot" is to each tool)

### 2.1 Choreo: a rigid body with force-limited wheels, solved as one optimization
Source: https://raw.githubusercontent.com/SleipnirGroup/Choreo/main/trajoptlib/src/swerve_trajectory_generator.cpp

- **Decision variables per sample k:** x, y, heading stored as the pair (cos θ, sin θ), vx, vy, ω, ax, ay, α, a force
  vector (Fx, Fy) for every module, and dt.
- **Dynamics between samples** (constant acceleration over each step, explicit):
  `x[k+1] = x[k] + v[k]·dt + ½·a[k]·dt²`, `v[k+1] = v[k] + a[k]·dt`, same for heading with ω and α (heading applied as a
  rotation).
- **Newton's laws at every sample:** `ΣFx = m·ax`, `ΣFy = m·ay`, `Σ (r_m × F_m) = J·α`, with each module position
  `r_m` rotated into the field by the current heading.
- **Wheel speed limit:** each module's speed `(vx − y_m·ω, vy + x_m·ω)` in the robot frame has magnitude at most
  `wheel radius × max wheel angular speed`.
- **Wheel force limit:** `|F_m| ≤ min(max wheel torque / wheel radius, μ·m·9.8/4)`. Gravity is hard-coded 9.8 and the
  wheel count 4.
- **Cost:** minimize `Σ dt` (total time). dt is equal inside a segment, bounded 0 to 3 s.
- **Differential (tank) version** uses a unicycle model with wheel forces and **Hermite-Simpson direct collocation**
  (a cubic between samples and a midpoint dynamics check), not the constant-acceleration step. Source:
  https://raw.githubusercontent.com/SleipnirGroup/Choreo/main/trajoptlib/src/differential_trajectory_generator.cpp
- **Motor inputs** come from the robot config: motor max speed (docs suggest about 80% of free speed) and motor max
  torque (docs suggest the torque at about 1.5 times the breaker current), gearing, wheel radius, mass, MOI, bumper.
  Source: https://raw.githubusercontent.com/SleipnirGroup/Choreo/main/docs/document-settings/robot-configuration.md
  Choreo uses **one** max torque for all speeds, so it does not model torque falling with speed; the 80% speed margin
  is its stand-in.
- **MOI estimation** (docs): from SysId, `J = m·(trackwidth/2)·(kA_angular/kA_linear)`; plate model
  `J = m·(L² + W²)/12` (an underestimate); sum of parts `Σ m_i·r_i²`; CAD; bifilar pendulum.
  Source: https://choreo.autos/usage/estimating-moi/

**Mecanum caveat [calc].** Choreo's force limit treats every wheel as able to push in any direction (a swerve module).
A mecanum wheel only pushes along one direction set by its rollers, and the four torques map to a chassis force through
the transpose of the kinematics matrix: by power balance, `Σ (τ_i/r)·v_wheel_i = F·v_chassis`, and since
`v_wheel = J·v_chassis`, the chassis wrench is `F = Jᵀ·(τ/r)`. Feeding a mecanum robot through Choreo's swerve model
overstates its strafe and diagonal ability. Choreo has no mecanum mode (only swerve and differential).

### 2.2 PathPlanner: a motor-curve model applied along a fixed path
Sources: https://raw.githubusercontent.com/mjansen4857/pathplanner/main/pathplannerlib/src/main/java/com/pathplanner/lib/trajectory/PathPlannerTrajectory.java ,
https://raw.githubusercontent.com/mjansen4857/pathplanner/main/pathplannerlib/src/main/java/com/pathplanner/lib/config/ModuleConfig.java ,
https://raw.githubusercontent.com/mjansen4857/pathplanner/main/pathplannerlib/src/main/java/com/pathplanner/lib/config/RobotConfig.java

- **Motor:** WPILib `DCMotor` with gearing (`withReduction`), number of motors, and a per-motor current limit
  (multiplied by motor count).
- **At each sample and each module:** wheel speed `ω = v/r`; current `I = min(motor current at ω and 12 V, limit)`;
  torque `τ = motorTorque(I) − torqueLoss`, capped at `maxTorqueFriction`; force on the carpet `F = τ/r` along the
  module's direction of travel.
- **`torqueLoss`** = torque the motor makes at the configured max drive speed with 12 V (current limited, floored at 0).
  Subtracting it makes net torque zero at the stated top speed, so the model's top speed matches the measured one.
- **Traction:** `wheelFrictionForce = μ·(m/N)·9.8`; `maxTorqueFriction = wheelFrictionForce · r`.
- **Chassis:** sum module forces to get `F_total` and torque about the center; `a = F_total/m` (capped at the path's
  max acceleration), `α = τ_total/J` (capped).
- **Curvature limit:** the circle through the previous, current, and next module positions has radius R; module speed
  `v ≤ sqrt(wheelFrictionForce·|R| / (m/N))`, which is `sqrt(μ·g·R)` [calc simplification].
- **Force to wheels:** `chassisForcesToWheelForceVectors` divides the chassis wrench by N and maps torque through each
  module's lever arm: `Fx_i = Fx − (y_i/|r_i|²)·τ`, `Fy_i = Fy + (x_i/|r_i|²)·τ` (exact only for symmetric layouts).

### 2.3 WPILib: constraint objects on a kinematic path
Sources: https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.1.1/wpimath/src/main/java/edu/wpi/first/math/trajectory/constraint/DifferentialDriveVoltageConstraint.java ,
https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.1.1/wpimath/src/main/java/edu/wpi/first/math/trajectory/constraint/MecanumDriveKinematicsConstraint.java ,
https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.1.1/wpimath/src/main/java/edu/wpi/first/math/trajectory/ExponentialProfile.java

- Physics enters only through constraints. `DifferentialDriveVoltageConstraint` uses the feedforward model
  `V = kS·sgn(v) + kV·v + kA·a` to find the largest and smallest acceleration the wheels can reach at the current speed
  with the max voltage, then converts to chassis limits with the turn: divide by `(1 ± T·|κ|·sgn(v)/2)` (T = track
  width, κ = curvature), with a sign flip when the inner wheel reverses.
- `MecanumDriveKinematicsConstraint` caps speed so no wheel exceeds its max: build (vx, vy, ω = v·κ), run mecanum
  kinematics, scale all wheels down together if one is over, convert back, return the linear speed.
- **ExponentialProfile** (1-D, for mechanisms or a straight drive): velocity obeys `dv/dt = A·v + B·u` with
  `A = −kV/kA`, `B = 1/kA`. With constant input u and `K = B·u/A`: `v(t) = (v0 + K)·e^(A·t) − K`,
  `x(t) = x0 + [−B·u·t + (v0 + K)(e^(A·t) − 1)]/A`. It is bang-bang (full voltage one way, then the other) with a
  closed-form switch point. Top speed is `u_max/kV`. This is the honest "voltage-limited" profile for a flywheel-free
  mechanism such as the turret or lift.

### 2.4 Road Runner 1.0: kinematic constraints plus a voltage feedforward
Sources: https://raw.githubusercontent.com/acmerobotics/road-runner/master/road-runner/core/src/main/kotlin/com/acmerobotics/roadrunner/Kinematics.kt ,
https://raw.githubusercontent.com/acmerobotics/road-runner/master/road-runner/core/src/main/kotlin/com/acmerobotics/roadrunner/Control.kt

- **Mecanum kinematics** with a lateral multiplier k for strafe slip and track width T: wheel speeds
  `vx ∓ k·vy ∓ T·ω` (signs per wheel). Forward kinematics averages the four wheels.
- **`WheelVelConstraint`:** at each sample, compute each wheel's speed per unit of path speed; the path speed limit is
  `min_i maxWheelVel / |wheel_i per unit|`.
- **No force or motor model.** Acceleration limits are constants (`minProfileAccel`, `maxProfileAccel`, quickstart
  defaults −30 and 50 in/s²). Physics enters only through `MotorFeedforward`: `V = kS·sgn(v) + kV·v + kA·a`, then
  **divided by battery voltage** (voltage compensation).
  Source: https://raw.githubusercontent.com/acmerobotics/road-runner-quickstart/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/MecanumDrive.java

### 2.5 Pedro Pathing 3: a measured coasting and braking model
Sources: https://raw.githubusercontent.com/Pedro-Pathing/PedroPathing/main/core/src/main/java/com/pedropathing/algorithm/Foresight.java ,
https://raw.githubusercontent.com/Pedro-Pathing/PedroPathing/main/core/src/main/java/com/pedropathing/algorithm/ForesightConfig.java ,
https://pedropathing.com/docs/pathing/reference/deceleration

- **Required measured constants:** max achievable forward and strafe velocity; **natural** forward and strafe
  deceleration (how fast the robot slows with power cut); linear and quadratic **brake coefficient matrices** (2 by 2,
  body frame); heading brake coefficients (linear, quadratic).
- **Brake displacement model:** predicted stop offset in the body frame = `L·v + Q·(v ∘ |v|)` (linear plus signed
  square, per axis), and the same for heading. It is rotated to the field and added to the pose to get the
  "projected pose".
- **Why linear plus quadratic fits a real FTC drive [calc].** With motors in BRAKE mode at zero power, the shorted
  motor gives a drag force roughly proportional to speed (deceleration `b·v`), and friction gives a constant
  deceleration c. Then stopping distance is `d(v) = v/b − (c/b²)·ln(1 + b·v/c)`. For mostly friction it tends to
  `v²/(2c)` (quadratic); for mostly motor drag it tends to `v/b` (linear). A linear plus quadratic fit covers both ends.
- Pedro 2.x used a single "zero power acceleration" (measured by driving at full power, cutting power, and timing the
  slowdown) and a multiplier (docs suggest 2 to 8). Source: https://pedro-pathing.github.io/Docs/docs/pedro/tuning/pids/drive
  (now redirects to pedropathing.com) and search summary of the automatic tuner page.

### 2.6 MeepMeep, FTC Dashboard, and Panels
- MeepMeep builds Road Runner trajectories from bot constraints (max velocity, acceleration, angular limits, track
  width) and plays them back. No page mentions a dynamics model, so it is ideal playback, not a physics sim
  [inferred from https://github.com/acmerobotics/MeepMeep and https://github.com/rh-robotics/MeepMeep ].
- FTC Dashboard has no physics. It draws what the robot code sends.
- Panels has no physics either; it is a viewer and tuner for what the robot code sends.

---

## 3. 3D CAD, robot drawing, and mechanism poses

None of these tools (including FTC Dashboard and Panels) renders a 3D robot or animates mechanisms.
- Choreo and PathPlanner draw a 2D field with the robot's bumper rectangle (Choreo uses bumper width and length from
  the config; Keep-In regions test bumper corners). Source: https://choreo.autos/usage/editing-paths/ (Keep In
  constraints) and the robot config doc above.
- FTC Dashboard's field overlay is a list of 2D canvas ops: transforms (`setTranslation`, `setRotation` in radians,
  `setScale`), circles, polylines, polygons, rects, text, images from `assets/images`, grids, fill and stroke color,
  stroke width, alpha. Source: https://raw.githubusercontent.com/acmerobotics/ftc-dashboard/master/DashboardCore/src/main/java/com/acmerobotics/dashboard/canvas/Canvas.java
- Panels' field view is also a 2D canvas: `Line(Point, Point)`, `Circle(center, radius)`, and `Rectangle(Point,
  width, height)`, each styled with `Look(outlineColor, outlineWidth, fillColor, opacity)`, sent with the telemetry
  call or as a `Canvas` through `sendCanvas`. Coordinates are in inches, with a frame set by `setOffsets(x, y,
  CanvasRotation)` or a preset: `PANELS` (default), `ROADRUNNER`, or `PEDRO_PATHING` (offset −72, +72 in, rotated 270
  degrees, so Pedro's 0 to 144 in field coordinates draw without conversion [inferred]). Source:
  https://ftcontrol.pages.dev/docs/panels/fieldview
- Road Runner's quickstart draws with that canvas: the last 100 estimated poses (blue), the target pose (green), the
  actual pose, and the planned path polyline; `preview` draws the path faintly before running. Source: quickstart
  `MecanumDrive.java` above.
- For 3D, the FTC path is AdvantageScope, which has FTC fields and robot models, opens Road Runner `.log` files, and
  connects live to FTC Dashboard. Source: https://docs.advantagescope.org/more-features/ftc-compatibility and
  https://docs.advantagescope.org/ . (See `tool-advantagescope.md`.)

---

## 4. Trajectory calculation and motion (velocity, acceleration, jerk) optimization

### 4.1 Two families
| Family | Tools | Path shape | Timing | Optimal? |
|---|---|---|---|---|
| **Fix the path, then time it** | WPILib, PathPlanner, Road Runner, Kinetic | Spline drawn by the user | Forward pass (accelerate as hard as allowed) and backward pass (brake in time), take the lower speed at each point | Time-optimal **for that path shape** under the constraints |
| **Optimize path and timing together** | Choreo | Solver chooses it, waypoints are constraints | Part of the same solve | Locally optimal for the full problem (nonlinear, so not guaranteed global) |
| **No time plan; react each loop** | Pedro (Foresight) | Bezier drawn by the user | None; speed comes from "can I still stop in time" each loop | Not a planner; aims to run as fast as the braking model allows |

### 4.2 The forward and backward pass (WPILib version, the reference)
Source: https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.1.1/wpimath/src/main/java/edu/wpi/first/math/trajectory/TrajectoryParameterizer.java
(the code cites Sprunk's 2008 Freiburg thesis).

1. **Sample the spline.** `SplineParameterizer` splits the spline until each piece moves at most 0.127 m forward,
   0.00127 m sideways, and 0.0872 rad (about 5 deg) of heading; explicit stack, cap 5000 iterations; it throws if two
   close waypoints point opposite ways. Source: https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.1.1/wpimath/src/main/java/edu/wpi/first/math/spline/SplineParameterizer.java
2. **Forward:** `v_i = min(v_max, constraint limits, sqrt(v_{i−1}² + 2·a_max,{i−1}·ds))`. If constraints at point i
   allow less acceleration than the jump needs (`(v_i² − v_{i−1}²)/(2·ds)`), lower the previous point's max
   acceleration and redo point i.
3. **Backward:** from the end speed, `v_i ≤ sqrt(v_{i+1}² + 2·|a_min|·ds)`, with the same repair loop.
4. **Time:** per segment `a = (v_i² − v_{i−1}²)/(2·ds)`; `dt = (v_i − v_{i−1})/a`, or `ds/v` if a is about 0.
5. Tolerances are literal `1e-6`. No jerk anywhere.

**Road Runner 1.0** does the same with exact piecewise-constant-acceleration segments: the forward pass splits an
interval where it hits the speed cap at `Δx = (v_max² − v_0²)/(2·a_max)`; the backward pass is the forward pass on the
mirrored path; the merge inserts the exact crossing point `Δx = (v2² − v1²)/(2(a2 − a1))`. It also adds extra samples
where heading changes fast (`samplePathByRotation`). `CancelableProfile.cancel(x)` builds a fresh braking profile from
any point, for stopping early. Source: https://raw.githubusercontent.com/acmerobotics/road-runner/master/road-runner/core/src/main/kotlin/com/acmerobotics/roadrunner/Profiles.kt

**PathPlanner** runs the forward and backward passes **per module** with the motor-curve force from section 2.2,
then:
- **Equal-time step:** every module must take the same time to the next sample; it takes the largest per-module
  `dt = Δs_module/v_module` (ignoring modules whose direction changes by 60 deg or more) and sets all module speeds to
  `Δs/dt`.
- **Desaturate** so no module exceeds max wheel speed and translation plus rotation stay in their limits.
- **Time:** `dt = 2·Δs/(v_prev + v)` (trapezoid rule on speed).
- **Feedforwards per module:** acceleration, along-wheel force, x and y force, and **torque current**
  `I = motorCurrent(F·r)`, so a motor controller can run torque control.
- **Rotation targets:** heading blends between targets by distance with a cosine ease, `t' = (1 − cos(π·t))/2`.
- **Events** are put in a priority queue by position and stamped with the time of the nearest sample.

### 4.3 Choreo's solve, step by step
1. User places waypoints (pose, translation only, or empty "guide" points) and constraints (stop point, max velocity,
   max acceleration, max angular velocity, point at, keep in circle, rectangle, or lane, keep out circle). A field-wall
   rectangle is added by default. Source: https://choreo.autos/usage/editing-paths/
2. Each segment gets N samples (overridable per waypoint). How the default N is estimated is not in the docs I read
   [UNVERIFIED].
3. Initial guess: linear (or spline) positions and headings; velocities and accelerations by finite differences; first
   sample at rest. Each segment's starting time = angular time (from ω_max, α_max) + linear time (from v_max, a_max).
4. Sleipnir solves with tolerance `1e-4`, streaming intermediate solutions at up to 60 frames per second so the app
   animates the solve, and can be canceled.
5. Output `.traj` JSON with samples `t, x, y, heading, vx, vy, ω, ax, ay, α` and per-module `fx[], fy[]`
   (FL, FR, BL, BR), plus event markers and split points.
   Source: https://raw.githubusercontent.com/SleipnirGroup/Choreo/main/choreolib/src/main/java/choreo/trajectory/SwerveSample.java
6. **Sampling between points (ChoreoLib):** pose and speed are propagated from the earlier sample with constant
   acceleration (`x + v·τ + ½·a·τ²`), not blended linearly; only module forces are linearly interpolated. The code
   comment says linear blending is wrong when acceleration changes.
- Sleipnir's interior-point internals (line search type, linear solver) are documented only as "reference
  implementations" with Eigen as a dependency; I could not read the solver header [UNVERIFIED].
  Source: https://github.com/SleipnirGroup/Sleipnir , https://pypi.org/project/sleipnirgroup-jormungandr/

### 4.4 Path-shape search
- **PathPlanner GUI optimizer:** a **genetic algorithm** changes the path shape to minimize the generated trajectory's
  total time; not guaranteed optimal, can be rerun. Source: https://pathplanner.dev/gui-editing-paths-and-autos.html
  (and v2025.1.1 notes).
- **PathPlanner on-the-fly pathfinding (`LocalADStar`):** grid from `navgrid.json` (default 0.2 m cells on a
  16.54 by 8.02 m field); straight-line heuristic; AD* keys with ε starting at 2.5 and lowered by 0.5 per improvement
  toward 1.0; incremental repair when start, goal, or dynamic obstacles change (only if an obstacle crosses the current
  path); runs on its own thread, sleeping 10 ms when idle. Path is simplified to corners with clear lines of sight,
  each corner gets two anchors 80% of the way along its sides, and PathPlanner turns those into Bezier waypoints.
  **No obstacle inflation** in code: the navgrid must already include robot size.
  Source: https://raw.githubusercontent.com/mjansen4857/pathplanner/main/pathplannerlib/src/main/java/com/pathplanner/lib/pathfinding/LocalADStar.java
- **Replanning while driving** (`PathfindingCommand`): a new path is taken only if the robot is more than 2.0 m from the
  goal; the new trajectory starts from the robot's current speeds, and sampling starts at the time of the closest
  point on it (at least 0.02 s if the robot is nearly stopped) so the robot does not jump back to the path start.
  Source: https://raw.githubusercontent.com/mjansen4857/pathplanner/main/pathplannerlib/src/main/java/com/pathplanner/lib/commands/PathfindingCommand.java

### 4.5 Jerk
- No jerk variable or limit in Choreo, PathPlanner, WPILib's `TrajectoryParameterizer`, or Road Runner 1.0 profiles
  (all checked in the source files above).
- Road Runner **0.5.x** `generateSimpleMotionProfile(start, goal, maxVel, maxAccel, maxJerk)` builds an S-curve:
  ramp acceleration at max jerk, hold, ramp down; mirror for braking; binary search on peak speed when the cruise speed
  is never reached. Its constraint-based path profiler has no jerk. Source:
  https://raw.githubusercontent.com/acmerobotics/road-runner/v0.5.6/core/src/main/kotlin/com/acmerobotics/roadrunner/profile/MotionProfileGenerator.kt
- Pedro's Foresight has `maxAccelerationConstraint` (speed may rise by at most `a·dt` per loop) and
  `maxDecelerationConstraint`, which act like acceleration limits, not jerk limits.

### 4.6 Teleop: the setpoint generator
Source: https://raw.githubusercontent.com/mjansen4857/pathplanner/main/pathplannerlib/src/main/java/com/pathplanner/lib/util/swerve/SwerveSetpointGenerator.java
(based on FRC 254's version).
- Input: last commanded setpoint (not measured), driver's desired speeds, dt, optional battery voltage (floored at
  brownout).
- For each module, available drive force at its current speed from the motor curve and current limit, loss torque
  subtracted when speeding up and added when slowing down, capped by traction; sum to chassis force and torque.
- Find the largest `s` in [0, 1] (0 = keep last command, 1 = driver's command) such that every module's speed change
  fits its acceleration budget (a circle intersection solved as a quadratic in s) and its heading change fits the
  steering and side-slip limits (`dt·friction/(m_module·|v|)`). Output the interpolated speeds plus per-module force
  and current feedforwards.
- For mecanum there is no steering, so only the drive-force part applies [calc].

---

## 5. Following, PID, and tuning

| Tool | Follower law | Default gains or how gains are found |
|---|---|---|
| Choreo (docs) | `v_cmd = v_sample + PID(pose error)` on x, y, heading (heading continuous over ±π), field relative | Docs example P = 10 for x and y, 7.5 for heading, I = D = 0. Tank: `LTVUnicycleController` with 0.02 s period. Source: https://raw.githubusercontent.com/SleipnirGroup/Choreo/main/docs/choreolib/getting-started.md |
| PathPlanner `PPHolonomicDriveController` | Same shape: sample's field speeds + PID on x, y (shared gains) and rotation, iZone clamp, default period 0.02 s; static overrides to replace any axis's feedback (for example, vision aim) | User sets gains; `setEnabled(false)` gives feedforward-only for tuning |
| Road Runner 1.0 `HolonomicController` | Robot-frame command = target velocity + position gains × pose error (`minusExp`, the proper SE(2) error) + velocity gains × velocity error; then mecanum kinematics, `MotorFeedforward`, divide by battery voltage | **Ramp regression:** `ForwardRampLogger` raises power 0.1 per second to 0.9 and logs speed; a web page on the robot fits kS (intercept) and kV (slope) with point exclusion; `AngularRampLogger` fits track width; kA tuned by eye in `ManualFeedforwardTuner` (start near 1e-7, ×10 until it matters); position and velocity gains by hand in `ManualFeedbackTuner`. Source: https://rr.brott.dev/docs/v1-0/tuning/ |
| Pedro 3 Foresight | Each loop: closest point; heading control split into feedforward and feedback; along-path speed target = min(brake-limited speed, achievable top speed blended by travel angle), with "coast" and "brake" controllers; sideways error corrected through separate forward and strafe controllers in the body frame; terms merged by a **priority power allocator** | **AutoTune** web page on the robot (bundled with Sloth): forward and strafe top speed, forward and strafe natural deceleration, heading braking, heading kP, forward and strafe braking at several powers, forward and strafe translational kP (primary and secondary) plus coast and brake kV; outputs a `ForesightConfig` to paste. Source: https://pedropathing.com/docs/pathing/tuning/foresight |

**Panels as a tuning surface.** Panels has no tuner logic of its own; tuning is graphs plus live variables.
`graph("name", value)` plots Int, Long, Float, or Double series, with a slider for the time window
(https://ftcontrol.pages.dev/docs/panels/graph). `@Configurable` classes expose `public static` non-final fields (Java)
or `@JvmField` fields in an `object` (Kotlin) for live edits: primitives, strings, enums, arrays, lists, nested types,
and read-only maps, with search and a "modified only" filter. Edits apply at once in the running code; code that
copies a primitive into another object will not see later edits
(https://ftcontrol.pages.dev/docs/panels/configurables). How often the graph samples, and how many points it keeps, is
not documented [UNVERIFIED].

**Pedro's power allocator in detail.** Source:
https://raw.githubusercontent.com/Pedro-Pathing/PedroPathing/main/core/src/main/java/com/pedropathing/algorithm/ForesightPowerAllocator.java
- Order of terms depends on error: if translational error is past 2.5 in and heading past 11.25 deg, the order is
  normal feedforward, heading feedforward, translational correction, heading correction, then drive (along path). If
  only heading is bad, heading correction moves ahead of translation. Otherwise heading correction goes last.
- `headingDriveRatio` (default 0.5) moves half the heading power into the feedforward slot.
- Each term is added only up to the power headroom the earlier terms left (`drivetrain.maxScaling`), so a big error
  takes power away from forward motion instead of saturating motors.
- A cosine "drive scalar" cuts drive power when the robot is far off the path or facing the wrong way.

**Pedro's closest point.** Coarse search at t = 0, 0.1, …, 1 plus the last t, then up to 10 Newton steps on squared
distance, `t ← clamp(t − f′/(f″ + 1e-9), 0, 1)`, stopping when the point moves less than 0.1 in. Arc length is by
adaptive subdivision (chord versus two half-chords, tolerance 1e-5, depth 15) stored in a two-way map for
t ↔ distance. Curvature `κ = (x′y″ − y′x″)/|r′|³`. Source:
https://raw.githubusercontent.com/Pedro-Pathing/PedroPathing/main/core/src/main/java/com/pedropathing/paths/curves/bezier/BezierCurve.java
- In Foresight, curvature is computed but **not used for output**; the allocator's centripetal slot gets 0. (Pedro 2.x
  had a centripetal correction term; it is gone from the Foresight path.)

**End conditions differ, and the sim should test them.**
- Road Runner's `FollowTrajectoryAction` ends on time only; no error check. Source: quickstart `MecanumDrive.java`.
- Pedro ends a path when the closest t ≥ `1 − 0.025` (`parametricTConstraint`), then advances or returns zero power;
  hold mode ends on timeout or when heading, translational, and velocity conditions are met.
- PathPlanner ends on a stopping-distance rule (non-Choreo paths) or elapsed time.

---

## 6. Current calculations and current limits

- **PathPlanner** is the only one with real current math: motor current at speed and voltage from `DCMotor`, clamped by
  `driveCurrentLimit` (per motor × motors per module), converted to torque; and the inverse for feedforward
  (`torqueCurrentFF = motorCurrent(F·r)`). The setpoint generator uses live battery voltage. Sources in 2.2 and 4.6.
- **Choreo** folds current into one number: pick max torque at about 1.5 × breaker current.
- **WPILib** uses voltage, not current (`maxAchievableAcceleration` from kS, kV, kA and max volts).
- **Road Runner** uses voltage compensation only (`power = V_ff / V_battery`).
- **Pedro** has no current model; its measured top speeds and decelerations already include whatever the battery and
  motors did during the test, which means they drift with battery charge [calc].
- **For the Queen Bee sim [calc]:** a DC motor per wheel with `I = (V − ω/Kv)/R_m`, `τ = Kt·I − τ_loss`, current clamp
  where the hub or motor limits it, BRAKE-mode zero power as `V = 0` (gives the linear drag in 2.5), battery sag
  `V_bus = V_oc − I_total·R_int`, wheel traction cap `μ·N_i`, and chassis wrench `F = Jᵀ·(τ/r)`. Calibrate with
  PathPlanner's trick: set `τ_loss` so the model's top speed equals the measured top speed, then check that the
  model's coast-down matches Pedro's measured natural deceleration and brake coefficients.

---

## 7. Robot loop time and slowdowns

- **Precompute versus per-loop cost.** Choreo solves offline in the app; the robot only samples (binary search plus
  constant-acceleration propagation). PathPlanner and Road Runner generate a trajectory when the path is built (once
  per path); following is a lookup. Pedro does closest-point work every loop (up to 11 coarse evaluations plus 10
  Newton steps), and Foresight does it twice (current pose and projected pose).
- **Background thread for planning.** PathPlanner's AD* runs on a daemon thread with read and write locks, so a long
  search never stalls the control loop. The follower picks up a path when `isNewPathAvailable()`.
- **Loop period assumptions.** WPILib and PathPlanner controllers default to 0.02 s; Choreo's tank follower uses 0.02 s.
  A variable FTC loop should pass the measured dt instead [calc].
- **Telemetry throttles.** FTC Dashboard batches packets and sends about once per transmission interval, keeping only
  the latest value per key; the camera thread sleeps 250 ms with no clients and caps frames per second. The default
  interval value is in `DashboardCore`, which I did not read [UNVERIFIED; commonly 100 ms]. Road Runner's quickstart
  logs pose and command channels through `DownsampledWriter(…, 50_000_000)`, most likely a 50 ms minimum interval
  [inferred]. It also turns on automatic bulk caching on both hubs. Sources:
  https://raw.githubusercontent.com/acmerobotics/ftc-dashboard/master/FtcDashboard/src/main/java/com/acmerobotics/dashboard/FtcDashboard.java ,
  quickstart `MecanumDrive.java`.
- **Panels' data path.** The hub runs NanoHTTPD for the web page (files from the app's assets) and a NanoWSD
  WebSocket for data; incoming messages are JSON, outgoing strings go to every client at once with no batching or
  rate limit in `Socket.kt`, plus a 2 s keepalive ping. Any throttling would have to be in the telemetry plugin, which
  I did not read [UNVERIFIED]. Sources: `Socket.kt` and `StaticServer.kt` in the server folder linked in section 1.
- **PathPlanner telemetry** (`PPLibTelemetry`): `/PathPlanner/vel` (actual and commanded linear and angular speed),
  `/PathPlanner/currentPose`, `/PathPlanner/activePath`, `/PathPlanner/targetPose`; all off after
  `enableCompetitionMode()`. Hot reload topics accept new path or auto JSON only while the robot is disabled and also
  write the file. Source: https://raw.githubusercontent.com/mjansen4857/pathplanner/main/pathplannerlib/src/main/java/com/pathplanner/lib/util/PPLibTelemetry.java
- **Faster code turnaround (FTC).** Sloth hot-reloads TeamCode classes in about 2 s or less, applies changes when the
  OpMode ends, and Slothboard is the FTC Dashboard fork that reloads `@Config` classes. Only
  `org.firstinspires.ftc.teamcode` is reloaded. Source: https://github.com/Dairy-Foundation/Sloth ,
  https://pedropathing.com/docs/pathing/guide/slothboard

---

## 8. AprilTag alignment, odometry, and positioning

- **Choreo, PathPlanner, WPILib trajectory, MeepMeep:** no localization of their own; they take a pose supplier.
  PathPlanner's static feedback overrides let vision aim replace one axis (for example, rotation) during a path.
- **WPILib `PoseEstimator`** (the FRC reference these tools assume): 1.5 s odometry buffer; per-axis gain
  `K = q/(q + sqrt(q·r))` (q, r = squared state and vision standard deviations); the vision correction is stored at its
  timestamp and later poses are "old correction + odometry change since then"; newer corrections after that time are
  dropped. Source: https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.1.1/wpimath/src/main/java/edu/wpi/first/math/estimator/PoseEstimator.java
- **Pedro 3 `FusionLocalizer`** (the closest match to Queen Bee: Pinpoint plus Limelight). Source:
  https://raw.githubusercontent.com/Pedro-Pathing/PedroPathing/main/core/src/main/java/com/pedropathing/localization/FusionLocalizer.java
  - State: fused pose, 3 by 3 covariance P, diagonal Q and R floored at a small epsilon, a time-ordered history of
    snapshots (pose, velocity, the odometry step that led there, P), capped in size.
  - Predict: odometry step `Δ = prevRaw⁻¹ ∘ currRaw` (body frame) applied to the fused pose. P grows by Q scaled by
    the distance moved on each body axis, rotated to the field (noise grows with motion, not time; the Javadoc's
    `Q·Δt²` does not match the code).
  - Update at a past timestamp: interpolate the snapshot at that time (pose on the SE(2) manifold, odometry step split
    in two), innovation `y = z − x` with heading wrapped, `K = P·(P + R)⁻¹`, Joseph form
    `P⁺ = (I − K)P(I − K)ᵀ + K·R·Kᵀ`, any NaN axis in z ignored (for example, heading-only or x-only measurements),
    optional per-measurement variance, then **replay** every later odometry step.
  - Rejects measurements older than the buffer; **no Mahalanobis or chi-square gate**, so bad tags are accepted.
  - Also a scalar `KalmanFilter` helper (`state += u; P += Q; K = P/(P + R); state += K(z − state); P *= 1 − K`).
    Source: https://raw.githubusercontent.com/Pedro-Pathing/PedroPathing/main/core/src/main/java/com/pedropathing/controllers/filters/KalmanFilter.java
- **Road Runner quickstart `DriveLocalizer`:** wheel encoder deltas through mecanum forward kinematics, heading from
  the IMU, integrated as a twist. Dead-wheel and OTOS localizers exist with their own tuners. Source: quickstart
  `MecanumDrive.java`, https://rr.brott.dev/docs/v1-0/tuning/
- **Pedro Pinpoint:** v3.0.1 added a 500 ms IMU calibration delay to the Pinpoint localizer. Source: Pedro releases.

---

## 9. Logs and viewing (for the sim's outputs)

- Road Runner writes binary `.log` files of typed channels (for example `TARGET_POSE`, `ESTIMATED_POSE`,
  `DRIVE_COMMAND`, `MECANUM_COMMAND`, localizer inputs, parameters) downloadable at `http://192.168.43.1:8080/logs`;
  a Python parser exists. Source: https://rr.brott.dev/docs/v1-0/log-files/
- AdvantageScope opens Road Runner logs, WPILOG, CSV, and others, and streams FTC Dashboard live; FTC fields and robot
  models are built in; R704 still forbids third-party Wi-Fi telemetry at events. Source:
  https://docs.advantagescope.org/more-features/ftc-compatibility
- Panels' **Capture** plugin records telemetry, graph, and field data during a run, then replays it with play and
  pause, a speed control, and "visual sync" that ties the field to the telemetry timeline. The capture docs do not give
  a file format, a storage location, or size limits [UNVERIFIED]; the landing page says it lets you review a problem
  later without staying connected. Sources: https://ftcontrol.pages.dev/docs/panels/capture , https://panels.bylazar.com/ .
  Because Panels streams over the robot's Wi-Fi like FTC Dashboard, R704.D applies the same way: it must be off in
  matches. Whether capture can record with no laptop connected (an on-robot file) was not confirmed; if it can, check
  that against R704.D before using it at events [UNVERIFIED].
- Choreo's `.traj` and PathPlanner's `.path` and `.auto` files are JSON; PathPlanner can load Choreo trajectories
  directly and then skips its own generation. Source: `PathPlannerTrajectory.java` above.

### 9.1 Panels compared with Kinetic (tuning and replay) [ANALYSIS]

Kinetic's features below are from `code/docs/design/notes-kinetic.md` sections 4, 8, 9, and 13; Kinetic already has a
`KineticPanels` adapter that Queen Bee does not use (notes-kinetic section 6).

| Feature | Panels | Kinetic | Note for Kinetic |
|---|---|---|---|
| Live variables | `@Configurable` static fields; edits live; no units, ranges, or "write to code" found | `@KineticTunable` with label, units, min, max, step, role, `whileRunning`; saved on the robot; **Write to code** with backups | Kinetic is ahead. Panels' "modified only" filter and update-all button are worth copying. |
| Graphs | `graph(name, value)`, time-window slider | Tuning graphs with marks, Step response, Model check | Kinetic is ahead on analysis; Panels on simplicity of the API. |
| Field | 2D canvas with Pedro, Road Runner, and Panels presets | 2D Field widget with frames (including `pedro`), 3D field on `item/r3d` | Equal in 2D; a one-call Pedro frame is what Panels users expect. |
| Guided tuning | None of its own; Pedro's tuners print to it | Drive Tuning page with ramps, coast, follow, and validation tests | Kinetic is ahead. |
| Record and replay | Capture plugin: record on the dashboard, replay with speed and visual sync | Laptop recordings (JSON Lines), Replay through the whole app, WPILOG export and import | Kinetic is ahead on formats; Panels' visual-sync idea is the same as Kinetic's replay bar. |
| Competition | Off by rule (R704.D); no competition switch found | Competition mode stops the server; DS OpMode toggle | Kinetic is ahead. |
| Plugins | Whole UI is plugins (Svelte plus Kotlin) | Fixed pages | Panels' main draw for other teams. |

For Queen Bee this means: Panels adds nothing Kinetic lacks, but Pedro users will arrive knowing Panels, so Kinetic's
Pedro frame, graph call, and live-variable call should be as short as Panels' (gap request, generic).

---

## 10. Most transferable ideas for Queen Bee and Kinetic (ranked)

| # | Idea | From | Where it lands | Effort |
|---|---|---|---|---|
| 1 | Sim drivetrain plant that reproduces **coast and brake** behavior (BRAKE-mode linear drag + friction + motor curve + traction + `F = Jᵀτ/r`), calibrated so Pedro's AutoTune run **in the sim** gives the same `ForesightConfig` numbers as on the robot | Pedro 3 model, PathPlanner motor model | Queen Bee sim IO for drive and Pinpoint | Medium. This is the acceptance test for "the sim runs the real Pedro code honestly." |
| 2 | Speed-dependent acceleration limits from a `DCMotor`-style curve with current limit and `torqueLoss` | PathPlanner | Kinetic `KineticTrajectoryGenerator` (generic option) and Queen Bee planner time estimates | Small to medium. Gap request for Kinetic. |
| 3 | Pose fusion: copy the structure of Pedro's `FusionLocalizer` (odometry-step prediction, distance-scaled Q, timestamped replay, Joseph form, NaN masking) and **add** a Mahalanobis gate (reject if `yᵀ(P + R)⁻¹y` exceeds a chi-square threshold for the masked axes) plus wall-sensor updates as NaN-masked single-axis measurements | Pedro, WPILib | Queen Bee pose fusion (Pinpoint, IMU, Limelight, wall sensors) | Medium. Or use Pedro's class directly and wrap it with the gate. |
| 4 | Replan without a jump: start a new path at the time of the robot's closest point and current speed | PathPlanner `PathfindingCommand` | Queen Bee adaptive planner (Mode 1 in notes-kinetic 7.3) | Small |
| 5 | Physics-based teleop limiter: largest fraction `s` toward the driver's command that every wheel can deliver, using live battery voltage | PathPlanner and 254 setpoint generator | Replace or back the fixed 0.328 g and 0.284 g caps with a model plus a tip limit that depends on lift height | Medium |
| 6 | Constant-acceleration interpolation between samples (`x + v·τ + ½·a·τ²`) | ChoreoLib | Kinetic route playback, sim log viewers | Small |
| 7 | Telemetry set: current pose, target pose, active path, actual versus commanded speed; one competition switch that stops all of it; path hot reload only while disabled | PathPlanner | Queen Bee's Kinetic publishing and R704 parity tests | Small |
| 8 | Anytime, incremental replanning (AD*) on a worker thread, with opponents as dynamic obstacles | PathPlanner `LocalADStar` | Possible upgrade to Kinetic's per-call grid A*; keep Kinetic's footprint inflation (PathPlanner has none) | Large; only if the planner needs to dodge robots |
| 9 | Offline path-shape optimizer: a genetic search (PathPlanner) or a full Sleipnir solve (Choreo, via its Python package) that minimizes the generated time | PathPlanner, Choreo | Kinetic Auto Builder, desktop only, never on the hub. A Choreo-style solve needs a mecanum force model (`F = Jᵀτ/r`), not Choreo's swerve one | Large |
| 10 | Jerk-limited S-curve for 1-D mechanisms (turret, lift) and the exponential (voltage-limited) profile where a bang-bang feel is fine | Road Runner 0.5, WPILib `ExponentialProfile` | Queen Bee mechanism control | Small |
| 11 | Ramp regression on a robot-hosted page (kS, kV from a power ramp, with point exclusion) and braking identification at several powers | Road Runner tuning pages, Pedro AutoTune | Kinetic Drive Tuning (already covers Pedro; add a braking-at-several-powers fit if missing) | Small |
| 12 | Heading targets blended with a cosine ease `(1 − cos πt)/2` | PathPlanner | Kinetic rotation targets, if they use a linear blend | Small |
| 13 | Panels-length calls for the things Pedro users do most (draw the follower in the `pedro` frame, plot a value, expose a live variable), plus a "modified only" filter for tunables | Panels (9.1) | Kinetic API and Tunables page (generic gap request) | Small |

**Open checks [UNVERIFIED]:** Choreo's default sample count per segment; Sleipnir's line search and linear solver; FTC
Dashboard's default telemetry interval; the exact Pedro 3 heading interpolation API used by the Pedro converter
(already open in notes-kinetic 7.3); whether MeepMeep 0.1.7 does anything beyond ideal playback.
