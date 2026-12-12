# Tool research: AdvantageScope (and the AdvantageKit pieces it depends on)

Part of the simulator survey for Queen Bee. This file covers AdvantageScope, the log viewer and 3D field app from FRC
Team 6328 (Mechanical Advantage), and how it handles each topic in the request: physics, 3D CAD and mechanism poses,
trajectories and motion limits, PID tuning, current and current limits, loop time, AprilTags, and odometry. Because
AdvantageScope only *shows* data, the topics it does not compute itself (physics, odometry, vision filtering, loop
timing) are traced into AdvantageKit and its template projects, which is where 6328 actually does that work.

It adds to, and does not repeat, `docs/design/notes-kinetic.md` (Kinetic already imports an AdvantageScope robot
folder, exports WPILOG, and opens `.wpilog` files) and `docs/design/notes-practice-shooting.md` (6328's "Aiming on the
Move" vector method and the plan to log every shot for replay).

How I read the code: GitHub pages, the GitHub REST API (tree listings, releases), and raw.githubusercontent.com,
file by file, piped straight into text search. Nothing was cloned, downloaded to disk, built, or run. Docs were read on
docs.advantagescope.org and from the Markdown sources in the repos. Marks: [UNVERIFIED] = could not confirm in a
primary source; [Inference] = my reasoning, not stated by the source. Written 2026-12-11.

---

## 0. Bottom line

- **What it is (confidence: very high, the name is not ambiguous).** AdvantageScope is an open-source (BSD 3-clause)
  Electron + TypeScript + three.js desktop app for reviewing robot logs and live data: line graphs, 2D and 3D fields
  with CAD robots, mechanisms, swerve vectors, statistics, video sync, and AR on an iPhone. Current stable v26.0.2
  (2026-04-25); 2027 beta v27.0.0-beta-1 (2026-11-25); repo pushed 2026-12-06, so it is very active.
- **It is a viewer, not a simulator.** It has no physics engine, no trajectory generator, no motion optimizer, no PID
  controller, and no current model. It reads timestamped values and draws them. Everything "physical" comes from the
  robot code that wrote the log, which for 6328 is AdvantageKit plus WPILib's simulation classes.
- **FTC is a first-class target.** FTC fields and robots are built in, the FTC 2026-2027 field exists (with no
  built-in AprilTags: you log your own tag poses), FTC Dashboard is a live source (WebSocket port 8000, poses parsed
  from `x`, `y`, `heading` telemetry names in inches), Road Runner logs open directly, and there is an unofficial
  AdvantageScope Lite build that runs on the Control Hub.
- **The most transferable ideas** (details in section 11):
  1. The articulated-component transform chain `world = robotPose x componentPose x zeroedConfig`, with each CAD part
     exported "zeroed" at its own pivot. This is the cleanest way to move a turret, hood, and lift in 3D.
  2. The mesh "simplification" trick: bake transforms, turn material colors into vertex colors, drop every part whose
     radius is under a threshold (4 cm FRC, 1 cm FTC in Standard mode), and merge the rest into about three meshes.
  3. Sample-and-hold lookups (no interpolation) everywhere, so what you see is exactly what the code saw.
  4. Deterministic timestamps: read the clock once per loop and log it, so replay and sim match the robot exactly.
  5. Loop-health fields every cycle (`FullCycleMS`, `UserCodeMS`, `GCTimeMS`, `GCCount`) and a bounded log queue that
     never blocks the robot loop.
  6. Vision trust that grows with distance squared and shrinks with tag count, with every raw, accepted, and rejected
     pose logged as `Pose3d[]` so filters can be tuned visually.
  7. Multi-log time alignment by cross-correlating enabled and disabled periods, then refining on mode transitions.

---

## 1. Identification

| Item | Finding | Source |
|---|---|---|
| Name | AdvantageScope | https://github.com/Mechanical-Advantage/AdvantageScope |
| Maker | FRC Team 6328 Mechanical Advantage (copyright "Littleton Robotics") | LICENSE in the repo |
| What | Robot diagnostics, log review, and data visualization app for FIRST teams; works with any WPILib project and is tuned for AdvantageKit replay | https://docs.advantagescope.org/ |
| License | BSD 3-clause wording (GitHub reports `NOASSERTION` because of the custom name clause) | https://github.com/Mechanical-Advantage/AdvantageScope/blob/main/LICENSE |
| Open source | Yes, full source on GitHub | repo |
| Stack | Electron 45, TypeScript 5.6, three.js 0.168, rolldown bundler, a small C file compiled to WebAssembly for fast WPILOG indexing, `ws` WebSocket server, msgpack, protobufjs, heatmap.js, tesseract.js (OCR for match-video sync), Swift and Metal for the iOS XR client | `package.json`, GitHub languages API |
| Releases | v26.0.0 (2026-01-08), v26.0.1 (2026-02-28), v26.0.2 (2026-04-25); v27.0.0-alpha-5, -6; v27.0.0-beta-1 (2026-11-25) | https://github.com/Mechanical-Advantage/AdvantageScope/releases |
| Activity | Last push 2026-12-06; about 1,700 commits; 300 stars | GitHub API |
| Sibling tools | AdvantageKit (Java logging and replay library), AdvantageScope XR (iOS AR client), AdvantageScope Lite (browser build for Driver Station and Systemcore), AdvantageTune (iOS live tuning app, new for 2027) | https://docs.advantagekit.org/ , https://docs.advantagescope.org/whats-new |
| AdvantageKit and OpModes | AdvantageKit's 2027 branch has `LoggedOpModeRobot`, a logged base class for WPILib 2027's new FTC-style OpModes (`@Autonomous`, `@Teleop`, `@Utility`; `start()`, `periodic()`, `end()`). It targets Systemcore, not the FTC SDK | https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/akit/src/main/java/org/littletonrobotics/junction/LoggedOpModeRobot.java |
| FTC fork | "AdvantageScope Lite for REV Control System" by j5155, AGPL-3.0, Gradle dependency `page.j5155.AdvantageScope:lite:v26.0.0`, served at `http://192.168.43.1:8080/as/`; unofficial and unsupported by 6328 | https://github.com/j5155/AdvantageScope-Lite-FTC |

**Data sources (read in `src/hub/dataSources/`).** Files: WPILOG (`.wpilog`, also compressed), RLOG (AdvantageKit's
older format), Hoot (CTRE, decoded through CTRE's `owlet` tool), REVLOG, Road Runner `.log`, CSV, NI Driver Station
`.dslog` and `.dsevents`. Live: NT4, NT4 in AdvantageKit mode, Systemcore Diagnostics, Phoenix Diagnostics (HTTP),
RLOG server (port 5800), and FTC Dashboard. Source: https://docs.advantagescope.org/overview/live-sources/ and the
`dataSources` folder listing via the GitHub tree API.

**Tabs.** Line Graph, 2D Field, 3D Field, Table, Console, Statistics, Video, Joysticks, Swerve, Mechanism, Points,
Metadata. Source: https://docs.advantagescope.org/category/tab-reference

---

## 2. What AdvantageScope does not do (so other files in this survey must cover it)

| Topic | In AdvantageScope? | Where 6328 does it instead |
|---|---|---|
| Rigid-body physics, collisions, friction | No | WPILib sim classes in robot code (section 3); third-party maple-sim for swerve collisions [not read here] |
| Trajectory generation and optimization | No (draws only) | PathPlanner or Choreo in robot code; AdvantageScope can draw Choreo `SwerveSample[]` directly |
| PID control | No (plots and live-edits gains only) | Robot code; WPILib `PIDController`, `ProfiledPIDController` |
| Current model or current limits | No (plots amps only) | Motor controller firmware on the robot; WPILib `DCMotor` math in sim |
| Loop timing | No (plots and histograms the fields) | AdvantageKit's `LoggedRobot` logs timing fields every cycle |
| Odometry and pose fusion | No (draws poses only) | WPILib pose estimators in robot code, fed by AdvantageKit IO layers |

This matters for Queen Bee: copying AdvantageScope gives you a better *viewer*, not a better *sim*. The sim pieces to
copy are in AdvantageKit and its templates, summarized below.

---

## 3. Physics models (in the AdvantageKit templates, not in AdvantageScope)

### 3.1 DC motor model (WPILib `DCMotor`)

All of the template sims build on the standard brushed DC motor model. With `R` = winding resistance, `Kv` = speed
per volt, `Kt` = torque per amp, `w` = motor speed, `V` = applied volts, `I` = current, `T` = torque:

```
R  = V_nominal / I_stall
Kt = T_stall / I_stall
I  = V / R  -  w / (Kv * R)        (current from volts and speed)
T  = Kt * I
V  = w / Kv  +  R * T / Kt          (volts needed for a torque at a speed)
```

Source: `DCMotor.java`, https://github.com/wpilibsuite/allwpilib/blob/v2025.3.2/wpimath/src/main/java/edu/wpi/first/math/system/plant/DCMotor.java

### 3.2 Mechanism plant and integrator (WPILib `DCMotorSim`)

For a motor through gear ratio `G` driving inertia `J`, the state is `[position, velocity]` and the model is linear:

```
d(pos)/dt = vel
d(vel)/dt = -(G^2 * Kt / (Kv * R * J)) * vel  +  (G * Kt / (R * J)) * V
```

`LinearSystemId.createDCMotorSystem` builds these `A` and `B` matrices (there is also a `(kV, kA)` form with
`A = [[0, 1], [0, -kV/kA]]`, `B = [0, 1/kA]`). Each `update(dt)` steps the state with an **exact zero-order-hold
discretization using a matrix exponential** (`Discretization.discretizeAB`, which computes `exp(M * dt)`), not Euler
or RK4. This is exact for a linear system with constant voltage over the step, so a 20 ms step does not blow up.
Sources: `LinearSystemId.java` and `Discretization.java` in the same allwpilib tag
(https://github.com/wpilibsuite/allwpilib/tree/v2025.3.2/wpimath/src/main/java/edu/wpi/first/math/system).

### 3.3 The swerve template's sim (what "physics simulation" means there)

`ModuleIOSim.java` in the TalonFX swerve template (read in full):

- Each module has two `DCMotorSim`s (drive and turn), built from the motor (`DCMotor.getKrakenX60Foc(1)`), the
  module's gear ratio, and the rotor inertia from the generated constants.
- Every cycle: run a software PID (drive `kP = 0.05`, turn `kP = 8.0`, turn input wraps at +/- pi) plus a drive
  feedforward `kS * sign(v) + kV * v`, **clamp the voltage to +/- 12 V**, then `update(0.02)`.
- It reports position, velocity, applied volts, and `|getCurrentDrawAmps()|` as the module's inputs.
- Odometry in sim is one sample per cycle stamped with `Timer.getMonotonicTimestamp()`.
- **There is no chassis model.** The robot pose comes from wheel odometry of the simulated wheels. In sim there is no
  gyro, so `Drive.java` integrates heading from the module deltas: `twist = kinematics.toTwist2d(moduleDeltas)`,
  `heading += twist.dtheta`. No wheel slip, no collisions, no robot mass in the drive sim.
- Mass and inertia appear only in the PathPlanner config (`ROBOT_MASS_KG = 74.088`, `ROBOT_MOI = 6.883`,
  `WHEEL_COF = 1.2`), which PathPlanner uses for its own feasibility limits, not for the sim.

Sources: https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/template_projects/sources/talonfx_swerve/src/main/java/frc/robot/subsystems/drive/ModuleIOSim.java
and `Drive.java` in the same folder.

**For Queen Bee [Inference].** This is a deliberately thin sim: good enough to test logic and replay, not good enough
to predict pushing, wheel slip, or flywheel speed sag under a ball. Queen Bee's planned sim (notes-kinetic section 14)
already goes further (flywheel with ball load, battery). Keep the 6328 habits that matter: clamp volts to the battery,
step at the real loop period, and feed the sim's outputs through the same IO interface as the hardware.

---

## 4. 3D CAD renderings

### 4.1 Asset format (robots and fields)

Read in https://docs.advantagescope.org/more-features/custom-assets/ and `src/shared/AdvantageScopeAssets.ts`.

- One folder per asset, named `Robot_<name>`, `Field3d_<name>`, `Field2d_<name>`, or `Joystick_<name>`, each with a
  `config.json`. A custom assets folder can live in the robot repo under version control.
- **Robot:** `model.glb` (binary glTF only, not `.gltf`) plus `model_0.glb`, `model_1.glb`, ... one per articulated
  component. `config.json` keys: `name`, `isFTC`, `disableSimplification`, `rotations` (ordered list of
  `{axis, degrees}`), `position` (meters, applied after rotation), `cameras` (each with `rotations`, `position`,
  `resolution` [w, h], horizontal `fov` in degrees), and `components` (each with `zeroedRotations` and
  `zeroedPosition`).
- **Robot origin** is the published robot pose, **at floor height**, not at the belly pan.
- **Field:** `model.glb`, game pieces as `model_<i>.glb`, `widthInches`, `heightInches`, `coordinateSystem`,
  `defaultOrigin`, `driverStations` (FTC: 4 entries `[BL, BR, RL, RR]` in meters from field center), `gamePieces`
  (with `stagedObjects` to hide when you log real piece poses), and optional `aprilTags` (`variant` like
  `36h11-3.25in`, `id`, `rotations`, `position`; always in the center/red frame).
- **Rotation order math.** `rotationSequenceToQuaternion` starts at identity and **premultiplies** each listed
  rotation, so each rotation is applied about the fixed world axes, in list order (source: `src/shared/geometry.ts`).
  The docs say to fix rotation first, then position, by trial and error on the "Axes" field.

### 4.2 CAD to GLB pipeline (the officially recommended one)

Onshape assembly, Export as STEP; open the STEP in Open CASCADE's free **CAD Assistant**; save as `glb` with
"Merge faces within the same part" turned on. The docs advise against Onshape's own glTF export because the files get
very large. Source: https://docs.advantagescope.org/more-features/custom-assets/gltf-convert

### 4.3 How the renderer makes CAD fast (read in source)

`src/shared/renderers/field3d/OptimizeGeometries.ts` and `workers/loadRobot.ts`:

1. **Load in a Web Worker.** The GLB files are parsed off the UI thread, optimized, serialized to JSON, and handed
   back as transferable buffers.
2. **Bake transforms.** Each mesh's world matrix is applied to its vertices, so the scene graph collapses.
3. **Strip attributes.** Every vertex attribute except `position` and `normal` is deleted (no UVs, no textures).
4. **Material color becomes vertex color.** The material's RGB is written into a per-vertex color attribute, so many
   parts with different colors can share one material.
5. **Drop small parts.** For each mesh, compute the centroid of its vertices and the largest vertex distance from it
   (a bounding radius). If the radius is under the threshold for the render mode, the mesh is skipped:

   | Mode | FRC threshold | FTC threshold (x 0.25) |
   |---|---|---|
   | Cinematic | 2 cm | 0.5 cm |
   | Standard (default) | 4 cm | 1 cm |
   | Low Power | 8 cm | 2 cm |
   | XR (robots) | 8 cm | 2 cm |

   A mesh whose name contains `NOSIMPLIFY`, or a robot with `disableSimplification: true`, is never dropped.
6. **Merge.** All surviving geometry is merged into at most three meshes: normal, transparent (any material with
   opacity under 0.75, redrawn at 0.2 opacity), and "carpet" (mesh names containing `carpet`, which only receive
   shadows). Fields can also be sliced into spatial tiles in a spiral order.
7. **Materials and lights.** Phong materials, double-sided; Standard mode has no shadows; Cinematic enables soft
   shadow maps (2048 x 2048, PCF soft). GLB metalness is forced to 0 and roughness to 1 for the robot base.
8. **Instancing.** Robots and ghosts use instanced meshes, so a `Pose2d[]` of 30 ghost poses costs about one draw
   call per merged mesh.

Source files: https://github.com/Mechanical-Advantage/AdvantageScope/blob/main/src/shared/renderers/field3d/OptimizeGeometries.ts ,
https://github.com/Mechanical-Advantage/AdvantageScope/blob/main/src/shared/renderers/field3d/objectManagers/RobotManager.ts

**For Kinetic [Inference].** Kinetic's r3d import saves one GLB plus `robot3d.json` and keeps CAD part names to bind
components. If Kinetic ever merges meshes for speed, it must do so **per component** (AdvantageScope gets this for free
because each component is its own file). The radius-cull with a 0.25 FTC multiplier is a cheap, proven level-of-detail
rule worth copying for screws, nuts, and standoffs on a goBILDA robot.

---

## 5. Mechanism poses and motion

### 5.1 Articulated components: the transform chain

Read in `RobotManager.ts`. Three nested three.js objects are used as a math scratchpad:

```
dummyRobotPose  (the robot's field pose)
  └ dummyUserPose   (the component pose your code logged, robot-relative)
      └ dummyConfigPose  (zeroedRotations + zeroedPosition from config.json)
```

The component's world pose is `T_robot * T_user * T_zeroed`. If no component pose is logged, the component is drawn
with the robot's own `rotations` and `position`, so it sits where it was in the CAD export.

**What "zeroed" means in plain words.** You export each moving part in its CAD position. `zeroedRotations` and
`zeroedPosition` move that part so its **pivot sits on the robot origin**, pointing along +X. Then the pose your code
logs is simply "where the pivot is on the robot, and how it is turned". Example for a turret: zero the turret so its
spin axis is the Z axis through the origin; then log `Pose3d(turretX, turretY, turretZ, Rotation3d(0, 0, turretAngle))`.
A hood on that turret is a second component whose logged pose must already include the turret's rotation (the chain
is not hierarchical between components; your code composes it). Source:
https://docs.advantagescope.org/more-features/custom-assets/ (six-step setup procedure).

Accepted types for components: `Pose3d`, `Pose3d[]`, `Transform3d`, `Transform3d[]` (from `Field3dController_Config.ts`).

### 5.2 Mechanism2d: forward kinematics of a stick tree

`src/shared/log/LogMechanismState.ts` rebuilds a WPILib `Mechanism2d` from logged fields. Each root has an `(x, y)`;
each ligament has `angle` (degrees, relative to its parent), `length`, `color`, and `weight`. Recursively:

```
endAngle = parentAngle + radians(angle)
end      = start + length * (cos(endAngle), sin(endAngle))
```

In the 3D view each ligament becomes a box of length `|end - start|` and thickness `weight * 0.01 m`, placed in the
robot's XZ plane (or YZ, selectable). Source:
https://github.com/Mechanical-Advantage/AdvantageScope/blob/main/src/shared/log/LogMechanismState.ts

### 5.3 From Mechanism2d to CAD components automatically

AdvantageKit 2026 added `LoggedMechanism2d.generate3dMechanism()`. It walks the roots in insertion order, depth first.
For each ligament it emits a `Pose3d` at the current point with `Rotation3d(0, -angle, 0)` (a positive 2D angle is a
negative pitch in 3D), then moves forward by the ligament length to start the children. The output array lines up with
`model_0.glb`, `model_1.glb`, ... Sources: https://docs.advantagekit.org/whats-new and
`LoggedMechanismRoot2d.java`, `LoggedMechanismLigament2d.java` in
https://github.com/Mechanical-Advantage/AdvantageKit/tree/main/akit/src/main/java/org/littletonrobotics/junction/mechanism

### 5.4 Other pose-driven objects in the 3D tab

From `Field3dController_Config.ts` and the 3D Field docs: Robot, Ghost (translucent, optional fade-out over 1.5 s since
its last update), Component, Mechanism, Vision Target (lines from robot to targets), Swerve module vectors, Rotation
Override (feed the IMU's 3D rotation onto a 2D pose), Game Piece, Trajectory, Heatmap, AprilTag plus AprilTag IDs,
Axes, Cone, and **Camera Override** (a field pose that replaces the fixed camera's pose while keeping its FOV, meant for
turret- or hood-mounted cameras). Source: https://docs.advantagescope.org/tab-reference/3d-field/

**For Queen Bee.** Queen Bee's Limelight rides the turret, and the lift changes its height. AdvantageScope's answer is a
logged Camera Override pose computed in robot code from turret angle and lift height at capture time; that is the same
math Queen Bee's `LimelightGeometry` already needs, so logging it costs nothing extra.

---

## 6. Trajectories and motion (velocity, acceleration, jerk)

- **Drawing only.** A trajectory object takes `Pose2d[]`, `Pose3d[]`, `Translation2d[]`, WPILib `Trajectory`, or Choreo
  `SwerveSample[]` / `DifferentialSample[]`, and draws an orange polyline (2 px, 6 px when bold); 2D paths are lifted
  just above the carpet. No splines are fit and no timing is computed. Sources: `src/shared/geometry.ts`
  (`grabPosesAuto`, `grabTrajectory`), `TrajectoryManager.ts`.
- **Heatmap.** Samples the pose every **0.25 s** (`HEATMAP_DT`) over a chosen period (enabled, auto, teleop, teleop
  without the last 30 s, full, visible). Source: `geometry.ts`, `grabHeatmapData`.
- **Velocity, acceleration, jerk checks are done in the Line Graph.** Each axis has Differentiate and Integrate
  filters: derivatives are finite differences of adjacent samples, integrals use the trapezoid rule, time is in
  seconds. Differentiating a velocity field once gives acceleration; applying it again (to a logged acceleration)
  gives jerk. Source: https://docs.advantagescope.org/tab-reference/line-graph/
- **No motion optimization.** 6328's profile work lives in robot code. In the swerve template the heading controller is
  a `ProfiledPIDController` (trapezoid profile, `kP = 5.0`, `kD = 0.4`, max 8 rad/s, max 20 rad/s²). Source:
  `DriveCommands.java` in the template. 6328's "Elevator Profile" case study is a talk clip only
  (https://www.youtube.com/watch?v=8FfwFQcvRmU&t=1183); its content was not checked [UNVERIFIED].

**For Queen Bee [Inference].** Finite-difference jerk from noisy odometry is very noisy. Log the *planned* velocity
and acceleration from the follower and differentiate those for jerk, and compare measured against planned with the
Statistics tab's error modes (section 7.4).

---

## 7. PID tuning and optimization

### 7.1 Live tuning ("Tuning Mode")

Click the slider icon next to the search bar; numeric and boolean fields become editable in the sidebar (Enter or
leaving the box publishes; empty reverts to the robot value; "Copy Tuned Values" copies all edits). Supported: NT4
with WPILib 2027 `Tunables`, and AdvantageKit mode for anything under `/Tuning`. Source:
https://docs.advantagescope.org/overview/live-sources/tuning-mode

**FTC Dashboard config variables are also tunable, though the docs do not say so.** Read in
`src/hub/dataSources/ftcdashboard/FTCDashboardSource.ts`: AdvantageScope keeps FTC Dashboard's config tree (it reuses
FTC Dashboard's own config reducer), exposes each variable under `/_Config/...`, and on edit sends
`{"type": "SAVE_CONFIG", "configDiff": {...}}` with a nested diff that holds only the one changed variable. Un-tuning
is not possible for this source (the code says so). So an FTC robot's `@Config` static fields can be tuned from
AdvantageScope over FTC Dashboard's socket.

### 7.2 The tunable-number pattern (6328 robot code)

`LoggedTunableNumber` (6328's 2025 robot code): a number with a default, read from `/Tuning/<key>` only when a
`tuningMode` constant is true (otherwise it returns the default and publishes nothing). `hasChanged(id)` keeps the last
value per caller id, and `ifChanged(id, action, numbers...)` runs the action (for example, rebuild the PID gains) only
when any of those numbers changed. Source:
https://github.com/Mechanical-Advantage/RobotCode2025Public/blob/main/src/main/java/org/littletonrobotics/frc2025/util/LoggedTunableNumber.java

Because the dashboard read goes through `LoggedNetworkNumber`, the tuned value is logged as an input and replays
exactly. Source: https://docs.advantagekit.org/data-flow/recording-inputs/dashboard-inputs

### 7.3 Feedforward and wheel characterization in the template (the "optimization" 6328 ships)

`DriveCommands.java`, `feedforwardCharacterization`:
- Wait 2 s, then ramp voltage at **0.1 V/s** while logging (velocity, voltage) pairs.
- Fit `V = kS + kV * v` by ordinary least squares:
  `kS = (Σy·Σx² - Σx·Σxy) / (n·Σx² - (Σx)²)` and `kV = (n·Σxy - Σx·Σy) / (n·Σx² - (Σx)²)` (x = velocity, y = volts).

`wheelRadiusCharacterization`:
- Spin in place with the speed slew-limited to 0.25 rad/s at 0.05 rad/s², summing the gyro's absolute heading change.
- `wheelRadius = (gyroDelta * driveBaseRadius) / averageWheelDelta`. The docs say do it on carpet, since carpet
  compression changes the effective radius.

PID gains themselves are tuned by hand while plotting `SwerveStates/Measured` against `SwerveStates/SetpointsOptimized`;
`kA` and turn gains go through WPILib SysId using exported logs. Sources:
https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/template_projects/sources/talonfx_swerve/src/main/java/frc/robot/commands/DriveCommands.java ,
https://docs.advantagekit.org/getting-started/template-projects/talonfx-swerve-template

### 7.4 Scoring a tune: the Statistics tab

Mean, median, mode, geometric, harmonic, and quadratic means, standard deviation, median absolute deviation, IQR,
skewness, quartiles, and a histogram. A field can be a **Reference**, and children can be **Relative Error**
(`x - ref`) or **Absolute Error** (`|x - ref|`), read in `StatisticsController.ts`. The quadratic mean of a relative
error is the RMS tracking error, a single number for comparing two tunes. **Sampling:** if AdvantageKit's cycle
timestamps are in the log, values are sampled once per robot loop; otherwise every 20 ms, with sample-and-hold.
Sources: https://docs.advantagescope.org/tab-reference/statistics ,
https://github.com/Mechanical-Advantage/AdvantageScope/blob/main/src/hub/controllers/StatisticsController.ts

---

## 8. Current calculations and current limits

- **AdvantageScope:** plots amps with unit metadata (AdvantageKit 2026 logs units such as `Amps` with each value).
  AdvantageKit automatically logs every Power Distribution channel's current when a CTRE PDP or REV PDH is present.
  Source: https://docs.advantagekit.org/data-flow/built-in-logging
- **Sim current:** `DCMotorSim.getCurrentDrawAmps()` uses `I = V/R - w/(Kv*R)` (section 3.1) at the motor shaft speed.
  The template sim clamps volts to +/- 12 V but does not model the motor controller's current limit [Inference from
  reading `ModuleIOSim.java`: no limit is applied there].
- **Real current limit:** the drive TalonFX uses a **stator current limit equal to the slip current**
  (`StatorCurrentLimit = constants.SlipCurrent`), so the wheels cannot be driven past traction. Source:
  `ModuleIOTalonFX.java` in the template.
- **Measuring slip current (procedure):** push the robot against a wall, plot drive current and drive velocity in
  AdvantageScope, raise the command until the velocity jumps (the wheel slipped), and use the current at that moment.
  Source: https://docs.advantagekit.org/getting-started/template-projects/talonfx-swerve-template

**For Queen Bee [Inference].** The FTC SDK has no stator limit in the hub, so the equivalent is a software limit:
estimate current from `I = (V_applied - w/Kv) / R` per motor each loop (the same formula) and cap the command. That
estimate is also what the sim should report, so the sim and robot share one function.

---

## 9. Robot loop time and slowdowns

### 9.1 How AdvantageKit runs and measures the loop

`LoggedRobot.java` main loop (read in source):

```
loop forever:
  now = monotonic time
  if nextCycle < now:  nextCycle = now        // overrun: start at once, do not try to catch up
  else:                wait on a notifier alarm until nextCycle
  nextCycle += period
  Logger.periodicBeforeUser()                 // read the clock ONCE, read inputs
  t0 = monotonic; loopFunc(); t1 = monotonic
  Logger.periodicAfterUser(t1 - t0, ...)      // log timing, queue the cycle for writing
```

Fields logged every cycle (source: https://docs.advantagekit.org/data-flow/built-in-logging):
`LoggedRobot/FullCycleMS` (all periodic code, should stay under the period), `LoggedRobot/UserCodeMS`,
`LoggedRobot/LogPeriodicMS`, `LoggedRobot/GCTimeMS` and `GCCount` (Java garbage collector work in the last cycle),
`Logger/QueuedCycle`, and per-step `Logger/...MS`.

**Log writing never blocks the loop.** Each cycle's table is cloned into a bounded queue of **2,000 cycles** ("10s at
200Hz") read by a separate writer thread. On the robot, a full queue drops data and raises an alert; in replay the
thread blocks instead so nothing is lost. Source: `Logger.java`,
https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/akit/src/main/java/org/littletonrobotics/junction/Logger.java

### 9.2 Deterministic timestamps

The clock is read once at the start of each cycle and injected so every `Timer.getTimestamp()` call in that cycle
returns the same value; that value is logged and replayed. Code that profiles itself uses the real monotonic clock,
which replay does not touch. Where exact sample times matter (odometry, vision), the IO layer records each sample's own
timestamp. Source: https://docs.advantagekit.org/theory/deterministic-timestamps

The payoff, per 6328's own comparison: their deterministic replay ran about 50 times faster than real time and matched
the robot exactly, while a non-deterministic replay diverged within seconds. Source:
https://docs.advantagekit.org/theory/log-replay-comparison

### 9.3 Real-time priority (caution)

The vision template can raise the main thread to real-time priority, but only "if the loop cycle time is significantly
less than 20ms", because other threads (NetworkTables, vendors) then cannot run during the loop. Source:
https://docs.advantagekit.org/getting-started/template-projects/vision-template

### 9.4 Seeing slowdowns in AdvantageScope

Plot `FullCycleMS` and `GCTimeMS` together; use the Statistics tab histogram on `FullCycleMS` over "Enabled" to see the
tail (95th-percentile-style spikes are visible as the right edge). [Inference: the tab has no percentile beyond Q3, so
the histogram is the way to see the tail.]

**For Queen Bee [Inference].** Queen Bee already plans JUnit loop-time budgets and zero allocation per loop. Adding the
same five fields (full cycle, user code, logging, GC time, GC count) per loop to its WPILOG costs almost nothing and
lets the Statistics tab answer "did the robot slow down in match 12" afterward. In `Logger.java`, `GCTimeMS` is the
sum over all `GarbageCollectorMXBean`s of `getCollectionTime()` differenced from the previous cycle (the count field
is spelled `GCCounts` in the code, `GCCount` in the docs). Whether those beans report anything useful on the Control
Hub's Android runtime was not checked [UNVERIFIED].

---

## 10. AprilTag alignment and robot odometry or positioning

### 10.1 High-frequency odometry

The swerve templates sample drive encoders and gyro on a separate thread at **250 Hz on a CAN FD bus (100 Hz
otherwise)**, store arrays of `(timestamp, position)` samples, and on each 50 Hz main cycle replay every sample through
`poseEstimator.updateWithTime(t_i, gyro_i, modulePositions_i)` under a lock. Source: `Drive.java` in the TalonFX
template (`ODOMETRY_FREQUENCY`).

6328's test (16 runs of a 12 s path, ending error measured from a ceiling camera):

| | Mean error (m) | Std dev (m) |
|---|---|---|
| 50 Hz | 0.388 | 0.180 |
| 250 Hz | 0.297 | 0.028 |

Their conclusion: faster odometry mainly makes autos **more consistent** (84% lower spread), less so more accurate.
Source: https://docs.advantagekit.org/theory/high-frequency-odometry

**For Queen Bee [Inference].** The goBILDA Pinpoint already integrates odometry on its own chip at a high rate, so
Queen Bee gets this benefit in hardware; the lesson that transfers is to log the Pinpoint's own sample time and fuse
vision against the pose history at that time, which Queen Bee's `PoseHistory` plan already does.

### 10.2 Vision filtering and trust (vision template)

From `Vision.java` and `VisionConstants.java` (read in source):

- **Reject** an observation if it has 0 tags; or 1 tag with ambiguity over **0.3**; or `|z|` over **0.75 m**; or it is
  outside the field rectangle.
- **Trust** (standard deviation sent to the pose estimator):
  `factor = averageTagDistance² / tagCount`,
  `linearStdDev = 0.02 m * factor`, `angularStdDev = 0.06 rad * factor`,
  times a per-camera factor; for Limelight MegaTag 2 the linear value is halved and the angle is ignored (infinite).
- **Log** `TagPoses`, `RobotPoses`, `RobotPosesAccepted`, `RobotPosesRejected` as `Pose3d[]` per camera plus a summary;
  view them in AdvantageScope as Vision Target and Ghost objects.
- The template also shows "simple targeting" (aim at a tag's `tx`) as an often simpler alternative to full pose
  estimation.

Sources: https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/template_projects/sources/vision/src/main/java/frc/robot/subsystems/vision/Vision.java ,
https://docs.advantagekit.org/getting-started/template-projects/vision-template

**Compare with Kinetic.** Kinetic's estimator uses `distanceScaleIn2` (46,500 in²) and `multiTagScale` 0.25
(notes-kinetic section 10). 6328's rule is the same shape (distance squared, divided by tag count). [Inference: a
quick sanity check is that 6328's linear baseline of 2 cm at 1 m gives 2 cm x (d/1 m)² at distance d.]

### 10.3 AprilTags on the FTC field in AdvantageScope

- The FTC 2026-2027 field has **no built-in AprilTags**; log tag poses as `Pose3d[]` and their IDs as `number[]`
  (an "AprilTag" object with an "AprilTag IDs" child). Rendered tag size for FTC is **3.25 in** (black square only).
  Source: https://docs.advantagescope.org/tab-reference/3d-field/
- Through FTC Dashboard (no structs), poses are found by name: any telemetry keys ending in ` x`, ` y` (inches), and
  ` heading` (radians) or ` heading (deg)` with the same prefix become one `<prefix> Pose`. Read in
  `FTCDashboardSource.ts` (inches converted to meters internally).

### 10.4 Coordinate systems (needed for any shared tool)

AdvantageScope's internal frame is **center/red**: origin at field center, +X away from the red wall. Conversions in
`convertFromCoordinateSystem` (`src/shared/geometry.ts`), with `L` = field length and `W` = width:

| Source frame | To internal |
|---|---|
| `center-rotated` (FTC default 2024-25 through 2026-27) | `(x, y, θ) -> (y, -x, θ - π/2)` |
| `wall-blue` (FRC 2023-2026) | `(x, y, θ) -> (L/2 - x, W/2 - y, θ + π)` |
| `wall-alliance` (FRC 2022) | blue: as `wall-blue`; red: `(x - L/2, y - W/2, θ)` |
| `center-red` (FRC 2027+, FTC 2027-28+) | unchanged |

Rotations are stored as quaternions `(w, x, y, z)`; yaw from a quaternion is
`atan2(2(wz + xy), 1 - 2(y² + z²))`. Source: https://docs.advantagescope.org/more-features/coordinate-systems and
`geometry.ts`.

---

## 11. Logs, timing alignment, and data formats (the plumbing worth copying)

### 11.1 WPILOG on disk (read in `WPILOGEncoder.ts` and `WPILOGShared.ts`)

- File header: ASCII `WPILOG`, a little-endian `uint16` version `0x0100`, a `uint32` length, then an "extra header"
  string.
- Each record: one bit-field byte, then entry ID (1 to 4 bytes), payload size (1 to 4 bytes), timestamp (1 to 8 bytes,
  **microseconds**), then the payload. Bit-field: bits 0-1 = ID bytes - 1, bits 2-3 = size bytes - 1, bits 4-6 =
  timestamp bytes - 1. Each integer uses the fewest little-endian bytes.
- Entry 0 is control: `0` start (entry ID, name, type string, metadata JSON), `1` finish, `2` set metadata.
- Payloads: boolean 1 byte, int64 8, float 4, double 8, string UTF-8, arrays packed; string arrays are a count then
  length-prefixed strings.
- **Structs:** type strings like `struct:Pose2d`; schemas are logged as entries whose name contains `.schema/`
  (for example `/.schema/struct:Pose2d`) with text like `Translation2d translation;Rotation2d rotation`.
  AdvantageScope's `StructDecoder` compiles these (including enums and bit-fields) and expands each value into child
  number fields (for example `<key>/translation/x`). A small C indexer compiled to WebAssembly scans large files.

Sources: https://github.com/Mechanical-Advantage/AdvantageScope/tree/main/src/hub/dataSources/wpilog and
`src/shared/log/StructDecoder.ts`.

**For Kinetic and Queen Bee [Inference].** For Queen Bee's sim WPILOGs to draw in AdvantageScope's 3D field with no
setup, poses must be logged as `struct:Pose2d` / `struct:Pose3d` (meters, radians) with their schemas, not as loose
numbers. notes-kinetic section 13 says Kinetic's WPILOG export writes poses in meters with metadata; whether it writes
struct types was not checked here [VERIFY against Kinetic's exporter].

### 11.2 Sample-and-hold, never interpolate

`getOrDefault` and `LogFieldIterator` (`src/shared/log/LogUtil.ts`) return the **last value at or before** the
requested time. The 3D view shows the value at the selected time with no blending between samples. This keeps the view
honest: a 20 ms gap looks like a 20 ms gap.

### 11.3 Aligning two logs from different devices

`MergeCalculator.ts` finds the time offset between two logs without a shared clock:
1. **Coarse:** candidate offsets come from pairing enable and disable transitions (and range starts and ends). Each
   candidate is scored over the overlap, per second: +1.0 when both logs are enabled in the same mode, +0.25 when
   enabled in different modes, -0.25 when one is enabled and the other is not, -0.1 for enabled time outside the other
   log. Best score wins.
2. **Fine:** matched transitions within 1.0 s of the coarse offset are inliers; a tight cluster (span up to 0.1 s)
   sets the center, inliers within an adaptive 0.08 to 0.2 s radius are averaged.
If neither log has enabled periods, it falls back to aligning the start times. Source:
https://github.com/Mechanical-Advantage/AdvantageScope/blob/main/src/shared/log/MergeCalculator.ts

**For Queen Bee [Inference].** This is exactly the problem of lining up an SD-card robot log, a Kinetic laptop
recording, and a phone video of the same match. The FTC SDK's match phases (INIT, START, STOP) give the same kind of
transitions.

### 11.4 FTC Dashboard live source details

`ws://<robot>:8000`, JSON messages; sends `GET_ROBOT_STATUS`; telemetry packets carry a millisecond `timestamp`; the
first packet sets a clock-skew estimate between laptop and robot, and later packets use robot time. A `RUNNING` boolean
is derived from status messages. Source: `FTCDashboardSource.ts`. The docs warn that third-party telemetry such as FTC
Dashboard over Wi-Fi is prohibited at competitions (R704). Source:
https://docs.advantagescope.org/more-features/ftc-compatibility

### 11.5 AdvantageScope XR transport

The desktop app runs an HTTP plus WebSocket server on **TCP 56328**; the iPhone client connects by QR code; settings,
assets, and per-frame 3D render commands are sent as **msgpack** packets. Two streaming modes: Smooth (buffered) and
Low-Latency. Source: `src/main/electron/XRServer.ts`,
https://docs.advantagescope.org/tab-reference/3d-field/advantagescope-xr (the docs page is the `advantagescope-xr`
Markdown file in the repo).

---

## 12. Most transferable ideas for Queen Bee and Kinetic (ranked)

All are [Inference] recommendations based on the sources above; none is a decision.

1. **Adopt the zeroed-component convention for Queen Bee's CAD export.** Export turret, hood, lift carriage, and FLOWER
   tool as separate GLBs zeroed at their pivots; log one `Pose3d[]` of component poses per loop. This works in
   AdvantageScope today with no Kinetic changes, and it is a clean spec to hand to Kinetic's r3d component binding.
2. **Log in AdvantageScope-native types.** `struct:Pose2d` for odometry, fused, and vision poses; `Pose3d[]` for tag
   poses and IDs as `number[]`; a Camera Override pose for the turret Limelight; units metadata on every number. One
   WPILOG then works in both Kinetic and AdvantageScope.
3. **Deterministic sim clock.** Read the clock once per loop, log it, and have every Queen Bee subsystem read that
   value. Use the real clock only for profiling. This is what makes "sim at 4 times real time" and "replay a match"
   trustworthy.
4. **Loop-health fields and a non-blocking log writer.** Five timing fields per loop and a bounded queue (drop and
   alert on the robot, block in sim) protect the 20 ms budget.
5. **Vision filter logging.** Log raw, accepted, and rejected poses every loop and the rejection reason; tune the
   ambiguity, height, field-bounds, wall-sensor, and turret-speed gates by watching ghosts in replay.
6. **One current-estimate function shared by robot and sim** (`I = (V - w/Kv)/R`), used for a software current cap and
   for the sim's battery sag.
7. **Characterization routines as plain OpModes**: the 0.1 V/s ramp with least-squares `kS`, `kV`, and the spin-in-place
   wheel or odometry-pod scale check (`r = gyroDelta * R_base / wheelDelta`), adapted to Pinpoint pod offsets.
8. **Tuning loop.** `LoggedTunableNumber`'s `ifChanged` pattern (rebuild gains only on change), RMS error from the
   Statistics tab as the score, and laptop-only tuning that returns defaults in competition mode (matches R704 and
   Kinetic's competition-mode behavior).
9. **Kinetic renderer ideas**: per-mode radius culling with an FTC multiplier, vertex-color merging per component,
   instanced ghosts, and worker-thread GLB loading.
10. **Log alignment by enabled periods** for merging the SD-card log, Kinetic recordings, and match video.

---

## 13. Open questions and unverified items

- What PsiKit is and where it lives: AdvantageScope's FTC page names it as an AdvantageKit-inspired FTC logging and
  replay framework without a link, and two web searches found nothing [UNVERIFIED].
- The content of 6328's 2025 Championship talk clips on elevator profiles, aiming functions, autoscoring, and AprilTag
  tuning (video only, not watched): https://www.youtube.com/watch?v=8FfwFQcvRmU [UNVERIFIED].
- Whether `GarbageCollectorMXBean` timing works on the Control Hub's Android runtime [UNVERIFIED].
- Whether Kinetic's WPILOG export uses struct pose types that AdvantageScope's 3D field picks up automatically
  [VERIFY against Kinetic's exporter].
- maple-sim (swerve physics with collisions, used by some AdvantageKit users) is outside this file; not read.

---

## Sources

- AdvantageScope repo: https://github.com/Mechanical-Advantage/AdvantageScope (files cited inline: `LICENSE`,
  `package.json`, `src/shared/geometry.ts`, `src/shared/log/LogUtil.ts`, `src/shared/log/LogMechanismState.ts`,
  `src/shared/log/StructDecoder.ts`, `src/shared/log/MergeCalculator.ts`,
  `src/shared/renderers/field3d/OptimizeGeometries.ts`, `src/shared/renderers/field3d/objectManagers/RobotManager.ts`,
  `src/shared/renderers/field3d/objectManagers/TrajectoryManager.ts`, `src/shared/renderers/field3d/workers/loadRobot.ts`,
  `src/hub/controllers/Field3dController.ts`, `src/hub/controllers/Field3dController_Config.ts`,
  `src/hub/controllers/StatisticsController.ts`, `src/hub/SelectionImpl.ts`,
  `src/hub/dataSources/ftcdashboard/FTCDashboardSource.ts`, `src/hub/dataSources/LiveDataTuner.ts`,
  `src/hub/dataSources/wpilog/WPILOGEncoder.ts`, `src/hub/dataSources/wpilog/WPILOGShared.ts`,
  `src/hub/dataSources/wpilog/indexer/wpilogIndexer.c`, `src/hub/dataSources/roadrunnerlog/RRLOGDecoder.ts`,
  `src/main/electron/XRServer.ts`, `src/main/electron/ElectronConstants.ts`)
- Releases: https://github.com/Mechanical-Advantage/AdvantageScope/releases
- Docs: https://docs.advantagescope.org/ ; /whats-new ; /more-features/ftc-compatibility ;
  /more-features/custom-assets/ ; /more-features/custom-assets/gltf-convert ; /more-features/coordinate-systems ;
  /more-features/timestamps ; /more-features/universal-logging ; /more-features/advantagescope-lite ;
  /tab-reference/3d-field/ ; /tab-reference/line-graph/ ; /tab-reference/statistics ; /overview/live-sources/ ;
  /overview/live-sources/tuning-mode
- AdvantageKit repo and docs: https://github.com/Mechanical-Advantage/AdvantageKit ; https://docs.advantagekit.org/
  (theory/deterministic-timestamps, theory/high-frequency-odometry, theory/log-replay-comparison,
  data-flow/built-in-logging, data-flow/recording-inputs/dashboard-inputs, getting-started/template-projects/
  vision-template and talonfx-swerve-template, whats-new); source files `LoggedRobot.java`, `Logger.java`,
  `LoggedOpModeRobot.java`, `mechanism/*.java`, template `Drive.java`, `ModuleIOSim.java`, `ModuleIOTalonFX.java`,
  `DriveCommands.java`, `Vision.java`, `VisionConstants.java`
- 6328 robot code: https://github.com/Mechanical-Advantage/RobotCode2025Public (`LoggedTunableNumber.java`)
- WPILib (tag v2025.3.2): `DCMotor.java`, `LinearSystemId.java`, `Discretization.java`, `LinearSystemSim.java` under
  https://github.com/wpilibsuite/allwpilib/tree/v2025.3.2
- FTC fork: https://github.com/j5155/AdvantageScope-Lite-FTC
- 6328 Championship talk (video, not watched): https://www.youtube.com/watch?v=8FfwFQcvRmU
