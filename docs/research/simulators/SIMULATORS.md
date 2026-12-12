# How FIRST robot simulators work, and what Queen Bee and Kinetic should copy

Written 2026-12-11. This is the one report for the user. It sums up 17 detail files in this folder (10 tool files and
7 topic files, listed in [README.md](README.md)). Every claim has a source number; the numbered list is at the end, and
the detail files hold every code link.

**Updated 2026-12-12:** "frc4206" is resolved. The user's link points to frc4206.com, a browser sim; its findings
(checked twice against the live site) are folded into the sections below, with new sources [110] to [114].

**Tags.** [UNVERIFIED] = could not confirm in a primary source. [inferred] = a reasoned guess from what was read.
[calc] = my own arithmetic from stated inputs. [est] = an estimate that must be measured. [ANALYSIS] = a design
judgment drawn from the cited facts, not a fact any source states. Nothing was cloned, downloaded, or run; source code
was read as text on github.com, and frc4206.com's browser scripts were read as the site serves them.

**What the names in the request turned out to be:**

| Name | What it is | How sure |
|---|---|---|
| FRS Simulator | FRSim (frsim.com), a free browser FRC driving game: Next.js, three.js, and a Rust physics engine compiled to WebAssembly, with a TypeScript engine on Rapier as the fallback [1][2] | High, about 90% |
| xRC Simulator | xrcsimulator.org, a closed-source Unity driving game for FRC, FTC, and VEX; it already has BIOBUZZ (v21.0a) [5] | Very high |
| frc2026sim | frc2026sim.com, a closed-source browser match and strategy sim for 2026 REBUILT [7] | High, about 90% |
| frc4206 | frc4206.com ("FRC Sim"), a free, proprietary browser app: paste a public GitHub repo of WPILib robot code, and it parses the project and puts that robot on a three.js field to drive, replay its PathPlanner autos, and dress with your own CAD. An optional "Build & run" mode compiles the real code in a server sandbox and lets it drive the browser model over WPILib's HALSim WebSocket [110][111][112]. Built around FRC Team 4206's code; that the operator is tied to the team is likely but [UNVERIFIED] [8][114] | Very high (the user gave the link) |
| MoSim | MoSimulator (mosimulator.com), a Unity FRC driving game with real teams' robots; its code is source-available, not open source [9][10] | High, about 95% |
| AdvantageScope | FRC Team 6328's open-source log viewer with a 3D field and CAD robots (Electron, three.js) [11] | Very high |
| "and others" | WPILib sim, maple-sim, Phoenix 6 and REV sims, PhotonVision sim, SysId, Choreo, PathPlanner, Road Runner, Pedro Pathing, Panels, virtual_robot, Synthesis, FuelSim, and research engines (MuJoCo, Box2D, Rapier, Jolt) | High |

**Other candidates checked for the unclear names** (full tables in each tool file, section 1):

- **FRS Simulator:** the old SourceForge "FRC Robot Simulator" (alpha, inactive), WPILib's retired FRCSim on Gazebo,
  and the FIRST Robotics UK (FRUK) simulator [101]. Each fits only if "FRS" is a typo or a different program.
- **frc2026sim:** `ormaq/Frc2026Sim` on GitHub (exact name, but a tiny one-file "feed sim" with no community
  references), and four other 2026 REBUILT browser sims with different names (XploreSim, Team 488 Rebuilt-RobotSim,
  frc-3d-sim, rebuilt-sim-2026) [7][102].
- **frc4206:** resolved by the user's link to frc4206.com [110]. Before that, the first pass had settled on FRC Team
  4206's GitHub org (robot code), after also ruling out a 2018 POWER UP score simulator credited to Team 4206 and digit
  swaps (6328, 4026, 4260, 2046, 6204) [8]; a search on 2026-12-11 found no simulator tied to 4206 [103]. Search missed
  the site because it is about a month old and its `robots.txt` blocks AI and dataset crawlers [110]. The guess was half
  right: the site uses Team 4206's `26-c-0002` as its default repo and reads that repo's shot tables by name
  ([tool-frc4206.md](tool-frc4206.md) 2.1, [111]).
- **MoSim:** MoSimulator. Its older MoSimBuilder (github.com/masonmm3/MoSimBuilder, GPL-3.0) is the same group's
  earlier robot builder; DFKI's MOSIM (digital-human motion research) and an itch.io game are name collisions only
  ([tool-mosim.md](tool-mosim.md) 1.1, [9]).

---

## Short answer

**What the best tools do.** No good FIRST simulator relies on one physics engine. The good ones split the work
[1][9][33]:

- A rigid-body engine (PhysX, Rapier, dyn4j) handles bumping into walls, robots, and loose balls.
- Small hand-written models handle what decides how the robot behaves: the motor curve, the wheel's traction limit,
  the roller pinch on a ball, ball flight, and the battery.

The detailed findings:

- **Motors.** Every tool that does this well uses the same straight-line DC motor model:
  I = (V − ω/Kv)/R and τ = Kt·I [19][21].
- **Tuning.** The tuning tools that work (SysId, Pedro AutoTune) measure kS, kV, and kA first. They then compute the
  gains from that model, with the sensor delay included [31][48].
- **3D CAD.** The best viewer (AdvantageScope) loads one CAD file per moving part. It merges the rest into about three
  meshes and drops tiny parts. It draws exactly the last logged value, with no smoothing [12][14].
- **Vision.** The best camera sim (PhotonVision) adds noise to the tag corners and runs a real PnP solve on them. It
  also models latency and frame rate, and it keeps a camera-pose history for cameras on turrets [38][39].
- **Shots.** Every tool that aims while moving shifts the target by robot velocity × flight time, in a single pass.
  Only FRS launches the ball from the moving exit point and flies it with spin-dependent drag and Magnus lift, so its
  physics checks the aim [1][9][106][111] (section 4).
- **Starting from the team's code.** Only frc4206 begins with the team's own project: it parses constants, autos,
  bindings, configs, and tags from a GitHub repo, and can build and run the real program with the browser as the
  plant. Its physics, though, is the simplest in the survey (kinematic, no motors, current, or sensor error), and the
  site says so [110][111].

**What almost nobody does:**

- **Odometry error.** Almost no sim makes odometry wrong the way real odometry is wrong. Only maple-sim (encoders
  drift while wheels skid, gyro noise) and FRS (odometry from slipping wheels) come close [33][1]. PhotonVision does
  the same job for vision, not odometry [38].
- **Loop cost.** None of the tools checked charges the robot loop's own cost to the sim clock (section 8).
- **Brownout.** Only FRS runs a brownout that comes from the load *and* cuts what the motors can draw [1]. maple-sim's
  battery sags with load but only clamps the voltage and prints an error [33].
- **FTC.** Apart from Kinetic's own sim (which models current and sag, but a brownout only as a fault toggle), no FTC
  sim found models current, battery sag, AprilTag detections, or sensor noise. The best public FTC sim, virtual_robot,
  returns a perfect Pinpoint pose and a zero motor current [52].

**What Queen Bee should copy** (details in section 11):

- A fixed-step, seeded, plain-Java sim. dyn4j handles 2D contact. Plants are built from measured kS, kV, and kA.
- A mecanum traction cap, and MoSim's one-step implicit tire solve.
- PhotonVision-style Limelight corner noise feeding Queen Bee's own solver.
- Pinpoint errors added at the tick level.
- A measured cost per hub command, charged to the sim clock.
- A battery with a measured resistance, so brownout follows from the load.
- Tests that score the estimator against truth (ATE, NEES, and a gate confusion matrix).

**What Kinetic should copy** (details in section 12, all generic):

- PathPlanner's motor-curve acceleration limits in the trajectory generator.
- SIMC or delay-compensated LQR gain suggestions after Measure.
- PhotonVision-level camera fidelity in its sim.
- Component parents in its 3D robot, and AdvantageScope's per-component mesh merging.
- A loop card that shows tails and causes, not just averages.
- A measured battery resistance and a brownout that follows from the load.
- A public host so a team's own JVM sim can drive the app.
- frc4206's project reader with a "could not read" list, its auto timeline, and bindings parsed from code.

---

## 1. Physics models

### How the leading tools do it

| Tool | Engine and step | Drivetrain | Mechanisms | Game pieces |
|---|---|---|---|---|
| FRS [1][3][4] | Rapier (TypeScript) or Rust compiled to WebAssembly; 1/60 s ticks × 4 substeps = 240 Hz | Raycast spring tire (1.5e5 N/m), friction circle (static μ 1.6, kinetic μ 1.3), a static-grip "anchor spring", and the motor solved inside the friction loop | Kinematic trapezoid on named joints | Drag Cd(spin, Reynolds number), Magnus lift with an inverse-Magnus dip, per-ball mass and hardness, seeded spread |
| MoSim [9][10] | Unity PhysX, 4.5 ms step | One-step implicit tire, μ 1.3 plus a speed- and slip-dependent "bite"; mecanum force along the roller axis | PID sets a PhysX joint *velocity* (no torque, no gravity) | Roller "squish" spring-damper contact, using an effective mass that includes the ball's spin |
| xRC [5] | Unity PhysX, closed source | Unknown. Players call swerve "slippery" [109]; the drive model behind that is [UNVERIFIED] | PhysX joints | Hand-tuned per game until play feels right |
| maple-sim [33][34] | dyn4j 2D, 5 sub-ticks of 4 ms per 20 ms loop | Force τ/r capped at μN per module, plus a "scrub" force toward the wheel-implied velocity | Uses WPILib plants | Floor balls are dyn4j bodies; flight has no drag and uses g = 11 m/s² on purpose |
| WPILib [19][20] | The user's loop (20 ms) | Differential drive only (no mecanum or swerve sim) | Elevator, arm (with gravity), and flywheel plants, stepped exactly or with adaptive Dormand-Prince | None |
| frc2026sim [7] | No engine; 20 Hz flow model | A point that moves toward its target at a capped speed | None | Counts in "pools"; a fixed 0.5 s straight-line flight |
| frc4206 [111] | No engine; the page's frame loop, dt = frame time capped at 50 ms × a speed multiplier; semi-implicit Euler | Kinematic: commanded field velocity under one vector acceleration cap (default 6 m/s²), with turn-rate (270°/s) and angular-acceleration (720°/s²) caps applied separately; a circle pushed out of axis-aligned boxes, fixing pose but not velocity | Cosmetic, from on/off state (section 3) | 15 cm balls; a table-driven shot: range = distance × (RPM ratio)², flight time = table time × ratio, scored within 0.6 m |
| FuelSim, 2026 [63] | Plain Java, 5 subticks per 20 ms loop | Robot is a box | None | v1: explicit Euler with drag. v2 rewrite: symplectic Euler, drag, Magnus, a 4-iteration impulse solver, CCD above 10 m/s, and sleeping balls |
| virtual_robot (FTC) [52] | dyn4j, fixed 20 ms | Velocity servo, or "MecDynamic" (a torque model with wheel-inertia coupling and no traction cap) | None | None |

### The math in plain words

**Motor.** From a datasheet (stall torque, stall current, free speed, free current), the model needs three numbers:

- R = V/I_stall
- Kt = τ_stall/I_stall
- Kv = ω_free/(V − R·I_free)

Then I = (V − ω/Kv)/R, and the torque is Kt·I times the gear ratio [21]. For a mechanism with inertia J, this becomes
a one-line plant: dω/dt = −(G²Kt/(Kv·R·J))·ω + (G·Kt/(R·J))·V [20].

The most useful fact here: if you measure V = kS·sgn(v) + kV·v + kA·a on the robot (SysId style), the plant is simply
A = −kV/kA and B = 1/kA [23]. Measured numbers already include gearbox loss and rotor inertia. Datasheets do not:
goBILDA's 5203 numbers give Kt·Kv = 0.84 instead of 1.0, and a 19.2:1 gearbox that keeps only about 86% of its torque
at stall [67] [calc].

**Mecanum traction.** A mecanum roller spins freely, so the floor can push only along the roller axis, at 45° to the
wheel [calc, matches MoSim and virtual_robot]. A wheel's forward force τ/r needs √2·τ/r along that axis. So:

- **Grip cap.** The forward force per wheel is capped at μ·N/√2.
- **Acceleration cap.** The robot's top acceleration from traction is μ·g/√2, whatever its mass.
- **Example.** At μ = 0.51 that is 3.5 m/s². A full-power start with four goBILDA 312 rpm motors spins the wheels
  until the robot reaches about 0.8 to 1.1 m/s. That number is for a 17.7 kg robot and μ = 0.51 to 0.80 [calc].
- **Hard braking skids too.** In BRAKE, the shorted motors ask for about 105 N per m/s of speed, which is more than
  the tires can grip at full speed [calc].

A sim without a traction cap shows faster starts and perfect wheel odometry.

**MoSim's implicit tire** [9]. Each step, MoSim picks the ground force that makes the tread speed and the ground speed
match at the *end* of the step:

F = (F_motor + (v_tread − v_ground)·m_w/dt) / (1 + m_w/m_chassis), with m_w = J_wheel/r²

Then it caps F at μ(1 + bite)·N. The wheel's tiny "mass" would make a plain step oscillate; this one-step solve does
not.

**Contact engines.** Most engines use the same method, sequential impulses [57][60]:

1. Move every body with its forces.
2. For each contact, add a push (an impulse) that stops the bodies from moving into each other. Cap the friction at μ
   times that push.
3. Repeat over all contacts a few times.
4. Nudge overlapping bodies apart. Baumgarte's rule uses β = 0.2 of the overlap per step.

Newer engines (Box2D v3, Rapier, PhysX TGS) split each step into substeps. They also treat each contact as a soft
spring. Box2D v3.0.0 caps that spring's stiffness frequency at a quarter of the substep rate; its main branch now
caps it at an eighth [57]. MuJoCo asks for a contact time constant of at least 2 steps [55].

**Ball flight** [1][33][63]. Every tool that models flight sums the same few accelerations, then steps them:

- **Gravity.** maple-sim uses g = 11 m/s² on purpose and no drag, a rough stand-in for drag [33].
- **Drag:** a = −(½·ρ·Cd·A/m)·|v|·v, with ρ ≈ 1.2 kg/m³ and A the ball's cross-section. FuelSim uses a fixed
  Cd = 0.47 (a smooth sphere) [63]. FRS makes Cd depend on spin: Cd = 0.5 + 0.1·min(|S|, S_crit(Re)), where S is the
  spin ratio (surface speed of the spin ÷ ball speed) and Re = |v|·D/ν is the Reynolds number [1].
- **Magnus lift** (spin bends the path): FuelSim v2 uses a = k_m·(ω × v) with k_m = ½·ρ·Cm·A·r/m and Cm = 0.2 [63].
  FRS uses a lift coefficient Cl = min(0.32, 0.9·S − 0.55·S²), with an "inverse Magnus" dip to as low as −0.23 near
  a critical spin [1].
- **Spin decay:** FuelSim v2 uses ω ← ω·e^(−h/3 s) [63]; FRS uses a decay constant of 0.00296 [1].
- **Stepping:** FuelSim v1 uses explicit Euler, v2 symplectic Euler, both at 4 ms [63]. maple-sim precomputes the
  whole flight at launch in 20 ms steps [33]. Queen Bee's own model (RK4 at 2 ms with drag, Magnus, and spin decay)
  is in notes-practice-shooting section 3; FuelSim's 4 ms Euler is coarser per step [calc: first-order error].

**Integrators.** Different parts of a sim need different stepping rules:

- **Linear plants:** step exactly with a matrix exponential, so the step size adds no error. WPILib does this [19].
- **Gravity and hard stops:** step with RK4 or adaptive Dormand-Prince.
- **Springs:** need semi-implicit (symplectic) Euler. That is stable for ω·dt < 2. Plain forward Euler grows without
  limit for an undamped spring at any step size [calc].
- **Ball bounce:** do it as an impulse event with restitution e and a grip-or-slide friction check. A stiff spring
  would need a far smaller step [66].

**Determinism.** Step the sim clock, not the wall clock. FRS's single-player timer ran on wall time while physics
slowed down, so players on slow computers lost match time [2]. Seed every random draw: FRS hashes its state every
60 ticks so the server can re-check leaderboard runs [4]. frc4206 has no random terms at all, yet its runs still are
not repeatable, because its step is the display's frame time [111][inferred].

### Takeaway

For an FTC field, 2D rigid bodies (dyn4j, the same engine maple-sim and virtual_robot use) plus hand-written motor,
traction, mechanism, flight, and bounce models are the right level. A full 3D engine adds native libraries and no real
gain on a flat field. Detail: [topic-physics.md](topic-physics.md).

---

## 2. 3D robot CAD renderings

### How the leading tools do it

| Tool | CAD path | What makes it fast |
|---|---|---|
| AdvantageScope [12][13][14] | STEP → GLB, **one GLB per moving part** ("component"), each exported "zeroed" at its own pivot | Loads in a Web Worker; bakes transforms; turns material colors into vertex colors; drops any part whose bounding radius is under 4 cm (1 cm for FTC robots) in Standard mode; merges the rest into at most 3 meshes; draws robots and ghosts as instances |
| MoSim [10] | Onshape glTF → Blender (merge vertices, limited dissolve at 5°, decimate) → Unity prefab | A published budget of under 1 million triangles; editor tools fit simple colliders to meshes |
| xRC [5] | The xRC team builds robots in Unity from public CAD | Unity rendering |
| FRS [1][3] | Robots built by hand from photos and reveal videos; FRS Mods adds team GLBs and finds pivot axes from the mesh (a plane fit plus a circle fit) | Quality tiers, and a governor that lowers resolution when frames are slow |
| Synthesis [54] | Fusion add-in writes a protobuf robot file with joints | Jolt physics drives the joints |
| onshape-to-robot, Onshape URDF export [93] | Onshape mates become URDF joints (Onshape added native URDF export in 2026) | None; these are exporters |
| frc4206 [111][112] | The user drops STL, OBJ, GLTF/GLB, or **STEP and IGES** in the browser (occt-import-js, OpenCascade as WebAssembly, loaded only when needed); 60 MB cap; native CAD files are refused with an "export as STEP or STL" message; a STEP assembly arrives as one piece | Auto-scales only when a part is off by more than 5× (a units mistake); warns above 900,000 triangles; keeps the original file bytes in IndexedDB and re-parses on load |

### The math in plain words

**Every pipeline has six steps:**

1. Turn exact CAD surfaces into triangles (tessellation).
2. Keep track of which triangles belong to which moving part.
3. Cut triangles.
4. Package and compress the file (GLB, meshopt).
5. Describe the joints.
6. Move the joints each frame from data.

**Tessellation.** The export setting sets most of the triangle count before any cutting. A 96 mm round part gets about
32 edge segments at Onshape's Coarse STL setting, 144 at Fine, and about 487 at CadQuery's default glTF tolerance
[calc]. So the cheapest win for code CAD is to set the export tolerance on purpose.

**Decimation** (cutting triangles) uses the quadric error method [96]. Each vertex keeps a 4×4 matrix that measures its
squared distance to its original planes. The edge whose collapse adds the least error is removed first.

**What costs frame time, in order** [ANALYSIS backed by [14][95]]:

1. Draw calls (one per separate mesh and material).
2. Triangles.
3. Shadows.
4. Loading.

A moving part cannot be merged with the chassis. So the best layout is one merged mesh per moving component, or
three.js `BatchedMesh` (many meshes in one draw call, each with its own matrix) [95].

**Collision shapes are a separate, simpler model** in every physics sim: boxes and cylinders, or convex pieces
[ANALYSIS].

### Takeaway

Copy AdvantageScope's loader rules: per-component merge, vertex colors, and a size cull with a smaller FTC threshold.
For code CAD, set the tessellation tolerance on purpose. If STEP import is ever wanted in a browser or Electron app,
copy frc4206's setup: occt-import-js shipped unmodified as a separate, on-demand module, with the LGPL source offer in a
NOTICE file [111][112]. Detail: [topic-cad-3d.md](topic-cad-3d.md) sections 2, 3, and 6,
[tool-advantagescope.md](tool-advantagescope.md) section 4, and [tool-frc4206.md](tool-frc4206.md) 4.2.

---

## 3. Mechanism poses and motion

### How the leading tools do it

| Tool | How a joint is described | Where the joint value comes from |
|---|---|---|
| AdvantageScope [12] | `world = robotPose × componentPose × zeroedOffset`; robot code works out the whole chain and logs one finished `Pose3d` per component | Logged data, shown **sample-and-hold** (the last value at or before the cursor, never blended) |
| WPILib Mechanism2d [97] | A 2D stick tree; each ligament's angle is relative to its parent | `setAngle` and `setLength` each loop, over NetworkTables |
| URDF (Onshape export, onshape-to-robot, three.js loader) [93][94] | A tree of joints, each with a fixed origin plus a motion about or along one axis, with limits and "mimic" joints | Joint values (one number each) |
| MoSim, xRC, Synthesis, FRS [9][5][54][1] | A game-engine scene | The physics engine's true state |
| Foxglove [98] | URDF plus transforms | A joint-states message that must list every joint |
| frc4206 [111] | Each CAD part sits on one of five mounts (chassis, intake pivot, shooter, climber, turret) with slider offsets; the pivots are at fixed, guessed spots, not read from the code | The page model's on/off mechanism state: the intake eases to about 60° by 12% of the gap per frame, the shooter spins at 2% of flywheel RPM, the climber rises 0.4 m × its command, and nothing turns the turret. In Build & run mode no motor output reaches a mechanism |

### The math in plain words

**A part's world pose** is a chain of 4×4 transforms:

T_world = T_robot × T_joint1(q1) × T_joint2(q2) × … × T_part

A URDF joint is a fixed origin (x, y, z, roll, pitch, yaw) followed by a rotation of q about its axis (Rodrigues'
formula) or a slide of q along it [94].

A "pivot and axis" component, the style Kinetic and FRS Mods use, is T(q) = Translate(p) × Rotate(axis, q) ×
Translate(−p). That handles one joint hanging off the chassis, but not a chain. A turret that rides a lift needs a
parent [ANALYSIS].

**Joint values or finished poses?** [ANALYSIS]

- **Joint values** (one number per joint): small, the CAD offsets live in one place, and the viewer can clamp to limits.
- **Finished poses** (AdvantageScope): any viewer can draw any chain with no joint file, but every offset lives in the
  robot code.

**Blending between samples.** Blend the joint *angle*, then run the chain. Blending two finished poses of a hood tip
moves it along a straight line, which cuts across its arc. AdvantageScope does not blend at all, so a 20 ms gap looks
like a 20 ms gap [11]. That is right for analysis.

**Three sets of values** [ANALYSIS]. A sim that runs real code should publish three sets for every joint:

- **True:** what the simulated mechanism actually did.
- **Measured:** what the code read.
- **Target:** what the code asked for.

Drawing measured as the robot and the other two as faint ghosts shows lag and estimator error at a glance.

**Moving the joints in sim.** MoSim's mechanisms are velocity servos with no torque or gravity [10]. FRS uses canned
trapezoids [1]. WPILib's `ElevatorSim` and `SingleJointedArmSim` are the honest models: motor line, mass, gravity, and
hard stops that clamp position and keep drawing stall current [19].

### Data formats the tools use for robots, poses, and logs

| Format | Used by | What is in it |
|---|---|---|
| GLB plus `config.json` | AdvantageScope [13] | `model.glb` for the chassis and `model_0.glb`, `model_1.glb`, … one per moving part. `config.json` holds `rotations` (an ordered list of axis and degrees), `position` (meters), `cameras`, and `components` with `zeroedRotations` and `zeroedPosition`. The robot origin sits at floor height |
| WPILOG | WPILib, AdvantageKit, AdvantageScope [11] | Binary. Header `WPILOG`, then records of (entry ID, payload size, timestamp in **microseconds**, payload), each integer in as few little-endian bytes as fit. Poses are logged as typed structs (`struct:Pose3d`) with their schema stored in the log |
| NetworkTables 4 structs | maple-sim, WPILib sim [33] | `Pose3d` arrays for game pieces, shot paths, and goals, published live |
| HALSim WebSocket | WPILib [105]; frc4206's Build & run bridge [111] | One JSON object per message, `{"type", "device", "data"}`, sending only the values that changed |
| URDF | Onshape export, onshape-to-robot [93][94] | XML tree of links and joints (origin, axis, limits, mimic) plus mesh files |
| Mirabuf | Synthesis [54] | Protobuf holding meshes, masses, and joints, so the CAD file *is* the physics model |
| `myRobot.txt` | xRC [104] | JSON rewritten in place about 60 times a second: per part, global position, Euler rotation in degrees, and velocity. Known only from community scripts, not official docs [UNVERIFIED]; scripts must retry on half-written files |

[ANALYSIS] For Queen Bee sim logs to open in AdvantageScope with no setup, poses must be `struct:Pose2d` or
`struct:Pose3d` in meters and radians, not loose numbers. Whether Kinetic's WPILOG export writes struct types was not
checked [UNVERIFIED].

### Takeaway

Generate the joint table (name, parent, type, origin, axis, limits, zero, sign) from the CAD code. Use one
forward-kinematics routine, tested against the CAD's own functions. Publish true, measured, and target joint values.
Check every sign once in the viewer: frc4206's "Left" slider moves a part to the robot's right, and its "Pitch" and
"Roll" labels are swapped, because the sliders skip its one coordinate-conversion function [111][inferred]. Detail:
[topic-cad-3d.md](topic-cad-3d.md) sections 4, 5, 8, and 9.

---

## 4. Trajectory calculations

### How the leading tools do it

Every tool splits motion into three jobs: the path's **shape**, the **timing** along it, and **following** it.

| Family | Tools | How |
|---|---|---|
| Fix the path, then time it | WPILib [29], PathPlanner [46], Road Runner 1.0 [47], Kinetic | A spline (Bezier, Hermite, quintic), then a forward and backward pass over distance |
| Solve shape and timing together | Choreo on the Sleipnir solver [44][45] | One nonlinear optimization: minimize total time subject to Newton's laws per sample and per-module force and speed limits |
| No time plan at all | Pedro Pathing 2 and 3 [48][49] | Each loop, chase the closest point on the Bezier and pick a speed from "can I still stop in time" (Pedro 3's Foresight braking model) |
| Strategy only | frc2026sim, XploreSim [7] | Kinematic travel time; effort goes into strategy search |
| Game driving | FRS, MoSim, xRC | Humans drive; FRS stores a per-robot `{maxSpeed, turnRate, accel}` [3] |
| Replay the team's own autos | frc4206 [111] | Runs PathPlanner `.auto` command trees (sequential, parallel, race, deadline, wait, named, path) and moves the pose straight along the path's samples at a trapezoid profile's distance; a scheduler timeline shows each step as a bar |

### The math in plain words

**Path shapes.**

- A cubic Bezier is B(t) = Σ C(3,i)(1−t)^(3−i)tⁱPᵢ.
- Its curvature is κ = (x′y″ − y′x″)/|r′|³.
- Sideways (centripetal) acceleration is v²·κ. So a curvature jump where two Bezier pieces meet is an instant jump in
  sideways force. For example, going from straight to a 20 in radius at 40 in/s is a sudden 80 in/s² (0.21 g) [calc].
- To match curvature at a join of pieces P and Q, set Q1 = 2·P3 − P2 and Q2 = P1 + 4·(P3 − P2) [calc].
- WPILib's quintic splines are curvature-continuous by design. They set the curvature to zero at each waypoint unless
  `optimizeCurvature` is used [29].

**Timing along a fixed path** (the "phase plane").

- Write speed along the path as ṡ. Every limit that is linear in ṡ² and s̈ (wheel speed, wheel force, centripetal,
  voltage) becomes a bound on s̈.
- The forward pass speeds up as hard as allowed. The backward pass brakes as hard as allowed from the end. The answer
  is the lower of the two curves.
- The literature version is TOPP-RA [81]. A backward pass finds the reachable set of ṡ² at each grid point with tiny
  2-variable linear programs. A forward pass then picks the fastest feasible step.
- That suits a mecanum robot, where wheel limits couple x, y, and turning. Each step is a few corner checks, a few
  microseconds in Java [calc].

**Choreo's solver** (Sleipnir) [45]:

- It is a primal-dual interior-point method with a filter line search and a sparse LDLᵀ factorization.
- It corrects the KKT matrix's inertia by adding δ to the Hessian (starting at 1e-4, ×10 until it works).
- Its barrier update is μ ← max(μ_min, min(0.2·μ, μ^1.5)).
- Choreo's default sample spacing is 0.05 s. It is capped so the robot cannot jump past a thin keep-out between
  samples [44].
- About 19 unknowns per sample: a 3 s segment is about 1,100 unknowns. That is easy on a desktop and not for a Control
  Hub. No published solve times were found [UNVERIFIED].

**Followers.**

| Kind | Tools | Behavior |
|---|---|---|
| Time-indexed | WPILib [19], Choreo [44], PathPlanner [46], Road Runner 1.0 [47], Kinetic (local source) | Chase where the robot *should be now*: feedforward plus PID on x, y, and heading. After a bump, the robot lunges to catch up [ANALYSIS] |
| Path-indexed | Pedro [48], pure pursuit | Chase the nearest point on the path. After a bump, the robot arrives late [ANALYSIS] |
| None (replay) | frc4206 [111] | The pose is set from the path, so there is never tracking error. Heading is blended linearly in time to the end rotation; mid-path rotation targets and event markers are ignored |

A sim has to test both failure styles [ANALYSIS]. A replay like frc4206's tests neither, but it does show an auto's
order and length. Two timing details of its replay are worth avoiding: each path's profile starts from rest, so
chained paths stop at every joint, and the unused part of a frame is dropped when a command ends, so an auto with many
steps reads slightly long [111][inferred].

### Shot trajectories and shooting on the move

"Trajectory" also means the ball's path. Here is how the tools aim a shot, from simplest to most physical:

| Tool | Flight model | How it aims while moving |
|---|---|---|
| frc2026sim [7] | Fixed 0.5 s straight line | Not modeled; accuracy is a number per robot |
| maple-sim [33] | Closed form at launch, no drag, g = 11 m/s²; hit if the path enters a goal box | Robot code supplies speed and angle |
| FRC 4206 2026 robot code [106][113] | Hand-timed flight-time table (1.4 m: 0.78 s up to 5.0 m: 1.24 s) | Virtual target = hub − v·t(d), **one pass**, only above 0.1 m/s; uses the joystick command times 0.1 as v, not measured velocity; position from a single AprilTag, and no turn at all with no tag in view |
| frc4206.com sim [111] | Table-driven, not ballistic: with ratio = flywheel RPM ÷ table RPM, range = distance × ratio² and flight time = table time × ratio (drag-free scaling); the ball always leaves along the chassis heading; scored within 0.6 m | Target heading = bearing to (goal − v·t(d)), **one pass**, using the sim's true velocity and pose; turn rate = 4.0 × heading error (capped); translation cut to 10% |
| MoSim [9][10] | PhysX rigid body; no drag or Magnus code found [UNVERIFIED] | Shifts the *shooter's reference point* by v·t_flight with a **fixed** flight time per robot, then reads RPM and hood angle from piecewise-linear tables of distance (binary search, clamped at the ends) |
| FRS [1] | Drag and Magnus that depend on spin and Reynolds number (section 1) | Virtual target = target − v_pivot·tof(d), **one pass**, where v_pivot = v + ω × r is the turret pivot's velocity. The launched ball starts with the exit point's velocity on the moving chassis plus the exit speed, so the physics checks the aim |
| FuelSim v2 [63] | Drag plus Magnus, symplectic Euler at 4 ms | Robot code supplies speed, direction, and spin |

**The math in plain words.**

- **Virtual target.** If the robot moves at v and the ball flies for t, the ball carries the robot's velocity, so aim
  at target − v·t. Because t depends on distance, and distance depends on the virtual target, the exact answer is a
  fixed-point iteration: d₀ = |target − p|, then d_{k+1} = |target − v·t(d_k) − p|. Every tool above stops after one
  pass [1][106][111]. One pass is close enough when v·(dt/dd) is small; at higher speed the leftover error grows [calc:
  each pass shrinks the error by a factor of about |v_radial|·dt/dd, where dt/dd is how fast flight time grows with
  distance; 4206's table gives dt/dd ≈ 0.13 s/m, so at 2 m/s each pass cuts the error to about a quarter].
- **Launch velocity on a moving robot** (FRS) [1]: v_ball = v_chassis + ω × r_exit + v_exit·û, and the ball's spin
  gets the chassis turn rate added.
- **Exit speed and spin from two rollers** (FRS) [1]: v_exit = k·(u_drum + u_hood)/2 and ω_ball = (u_drum − u_hood)/gap,
  with k from how much the ball is squeezed.
- **Flywheel dip per shot** (FRS) [1]: the flywheel loses E = ½·m·v_exit² + ½·(0.4·m·r²)·ω_ball², divided by an
  efficiency. MoSim instead uses a fixed 8% drop per ball, or adds a feedforward of 250 rpm per ball in contact [9].
- **Fire gates.** FRS fires inside a heading tolerance of 2 to 3°, a hood tolerance of 1.5 to 2°, and an RPM band, and
  only below a per-robot top speed (1.27 to 3.3 m/s) [1]. MoSim's example robot fires under 2° of yaw error, 0.5° of
  hood error, and within 2% of target RPM [9].

[ANALYSIS] Queen Bee's planned vector method with an iterated flight time (notes-practice-shooting section 7.1)
already goes past every tool here. What the tools add is the sim side: launch from the moving exit point (FRS), seeded
spread per ball, and a flight-time table measured on the robot kept as an independent check of the drag model (4206).
frc4206.com's table-driven shot (range ∝ ratio², time ∝ ratio) is a cheap "no flight model yet" practice mode and a
second check on the full model [111].

### Takeaway

The sim should not plan or smooth anything itself. It runs the robot's own planner and follower. Its job is an honest
plant and scoring: tracking error, time against a computed lower bound, peak jerk, and slip. Detail:
[topic-motion.md](topic-motion.md) and [tool-path-tools.md](tool-path-tools.md).

---

## 5. Motion optimization: velocity, acceleration, and jerk

### How the leading tools do it

| What | Tool | How |
|---|---|---|
| Speed-dependent acceleration limit | PathPlanner [46] | At every path sample, the torque the motor can still make at that wheel speed (with the current limit and a loss torque), capped by traction, sets the allowed acceleration |
| One-number motor calibration | PathPlanner `torqueLoss` [46] | Pick a loss torque so that net torque is zero at the *measured* top speed |
| Time-optimal shape and timing | Choreo [44] | Full optimization (section 4) |
| Physics-based teleop limit | PathPlanner's setpoint generator (from FRC 254) [46] | Each loop, find the largest fraction of the step toward the driver's command that no wheel's torque, traction, or speed limit forbids |
| Braking model instead of a profile | Pedro 3 Foresight [48][49] | Predicted stop offset = L·v + Q·v·\|v\| per body axis (a linear plus a signed-square term), fitted on the robot |
| Jerk-limited 1-D profiles | CTRE Motion Magic (S-curve and Expo), MoSim's closed-form v(s), Road Runner 0.5 [35][9] | Jerk ramps the acceleration up and down |
| Voltage-limited 1-D profile | WPILib `ExponentialProfile` [19] | Full voltage; speed approaches u/kV like a first-order system |
| 2-D path timing with no jerk limit | WPILib, PathPlanner, Road Runner 1.0, Kinetic (constant or motor-curve acceleration limits); Choreo (force limits, no jerk term) [29][44][46][47] | **No 2-D path tool found limits jerk.** Jerk limits exist only in the 1-D profiles above |
| Kinematic caps only | frc4206 [110][111] | Teleop: a speed cap, one vector acceleration cap, and turn-rate and angular-acceleration caps applied separately (so turning never costs translation). Autos: a trapezoid along arc length from the path's global limits (default 3 m/s and 3 m/s²). No jerk limit, motor curve, or current-aware limit |

### The math in plain words

**Why the braking model is linear plus quadratic** [calc]. In BRAKE, the shorted motors give a drag proportional to
speed, b·v, and friction gives a constant c. The stopping distance is then:

d(v) = v/b − (c/b²)·ln(1 + b·v/c)

That tends to v/b when motor drag dominates, and to v²/(2c) when friction does. A linear-plus-square fit covers both.
So **the sim's drivetrain must coast and brake like the real one**, or Pedro will overshoot or stop short in the sim in
ways the robot does not.

**The cost of a jerk limit** [calc]. A trapezoid move that reaches cruise speed takes D/V + V/A. An S-curve with jerk
limit J takes D/V + V/A + A/J. So a jerk limit costs exactly **A/J seconds**. A turret with A = 20 rad/s² and
J = 400 rad/s³ loses 0.05 s per move. That makes "should the turret be jerk-limited?" a cheap question.

**WPILib's trapezoid with a moving start** [28]:

1. Pretend the move started and ended at rest, by adding the cutoff distances v₀²/(2A) and v_goal²/(2A).
2. Build the full trapezoid.
3. Cut off the parts before v₀ and after v_goal.

### Takeaway

Add motor-curve acceleration limits (PathPlanner's method with a mecanum force map) and a lower-bound time. Use the
closed-form S-curve where jerk matters: a turret with a camera, or a lift raised high. Detail:
[topic-motion.md](topic-motion.md) sections 3 and 5.

---

## 6. PID tuning and optimization

### How the leading tools do it

| Tool | Method |
|---|---|
| WPILib SysId [31][32] | A slow voltage ramp (quasistatic) plus a voltage step (dynamic). It fits a = α·v + β·V + γ·sgn(v) by least squares, checks that the data excites every term, then suggests PD gains from LQR with delay compensation |
| Pedro AutoTune [48] | Step the heading at 0.4 power for 1.2 s, fit gain K and time constant τ, then place the closed-loop poles: kP = τ·α²/K. Pedro lowered its heading α from 18.25 to 12 on 2026-11-29 |
| Road Runner 1.0 [47] | Power-ramp regression for kS and kV on a robot-hosted web page; kA set by hand |
| AdvantageKit templates [11] | A kS and kV ramp at 0.1 V/s, live-tunable numbers that are logged and replay exactly, and **separate gains for sim and robot** (turn kP 8.0 in sim, 2.0 real) |
| Phoenix 6, REV SPARK [35][37] | kS, kV, kA, kG, and PID run on the motor controller at about 1 kHz |
| FTC hub PIDF | REV's rule F = 32767/maxV, P = 0.1F, I = 0.1P [71]; gm0 says the hub's internal loop runs at 20 Hz [73] |
| FRS, MoSim, xRC, frc2026sim | Gains typed in by hand; no tuning tool |
| frc4206 [110][111] | No tuning. Its model is a perfect velocity follower, so gains do not matter. A "Specs" tab shows the drive constants it parsed and every TOML config file (Team 4206's hold per-motor PID values) as display only. In Build & run mode the team's own controllers run, but against the kinematic plant with idealized feedback, so results would not carry to a robot [inferred] |

### The math in plain words

**Feedforward model** (shared by all of the above):

V = kS·sgn(v) + kV·v + kA·a (+ kG, or kG·cos θ for an arm)

The time constant is τ = kA/kV. WPILib's discrete version inverts the exact zero-order-hold step instead of using
kA·a [27]:

A_d = e^(−kV/kA·dt), then u = kS·sgn(v) + (v_next − A_d·v)·kV/(1 − A_d)

**LQR with delay** [23]. LQR picks the gain K that minimizes Σ(xᵀQx + uᵀRu). Bryson's rule sets Q = 1/q² (q = the
largest acceptable error) and R = 1/r² (r = the largest acceptable voltage). Delay compensation then shrinks K by
(A − BK)^(delay/dt).

**SIMC from a step test** (Skogestad) [84]. For a first-order plant with delay θ, written in SysId units:

- kP = kA/(τc + θ)
- τI = min(kA/kV, 4(τc + θ))
- One knob, τc: τc = θ is "tight", 3θ is "smooth".

**The delay sets the gain far more than the inertia does** [calc]. Worked example for Queen Bee's flywheel, with
inputs that are all estimates (goBILDA 5203 1:1 datasheet, a 1.5:1 reduction, J ≈ 3.0e-4 kg·m²; full derivation in
[topic-control.md](topic-control.md) section 6): kV ≈ 0.028 V/(rad/s), kA ≈ 0.016 V/(rad/s²), so τ ≈ 0.6 s [est]. The
delay θ is about 30 ms: half the hub's 50 ms velocity window (a Kinetic sim assumption, [UNVERIFIED] against REV
firmware) plus half the loop period. Gains are in volts per rad/s at the flywheel shaft:

| Method | kP |
|---|---|
| SIMC, tight | 0.27 |
| SIMC, smooth | 0.14 |
| LQR (q = 20 rad/s) with the 30 ms delay | 0.135 |
| LQR (q = 20 rad/s) with no delay | 0.40 |
| LQR (q = 8 rad/s, WPILib's example) with the 30 ms delay | 0.054 |
| LQR (q = 8 rad/s) with no delay | 0.64 |

The no-delay design is 3 times the delay-aware one at q = 20 rad/s and about 12 times at q = 8 rad/s [calc]. So a sim
that reads true velocity with no delay would approve gains several times too high, and the robot would chatter.

**Bias estimator** (new on WPILib main, 2026-11-14) [26]. A 2-state observer that estimates the voltage needed to
cancel unmodeled load (velocity v and bias d, poles placed from one time constant T). It replaces most of kI with no
overshoot. If d̂ rises with speed, kV is wrong; if d̂ flips sign when the direction reverses, kS is wrong. The license
is BSD, and it is about 30 lines.

**Auto-tuning methods in the literature but in no FIRST tool:**

- **Relay feedback** [85]: Ku ≈ 4h/(π·a) from the limit cycle's amplitude a. Good for servos you cannot model in volts.
- **Ziegler–Nichols** [86]: too aggressive with FTC's delays.
- **Bayesian optimization on hardware** [87].
- **Dynamics randomization** [87]: tune across many randomized plants so the gains stay robust.

### Takeaway

Use one set of measured numbers (kS, kV, kA, kG, and the delays) for four things: feedforward, the gain suggestion, the
sim plant, and the model check. If the gains disagree between sim and robot, fix the plant or the delay. Do not keep
two gain sets. Detail: [topic-control.md](topic-control.md).

---

## 7. Current calculations and current limits

### How the leading tools do it

| Tool | Current | Battery | Limits |
|---|---|---|---|
| FRS [1] | Stator and supply per motor | Three presets: fresh 12.9 V / 0.015 Ω, used 12.5 V / 0.023 Ω, tired 12.15 V / 0.029 Ω; a 20 ms current lag; drain 0.06 V per Ah | Exact duty clamps for stator and supply; a brownout state machine |
| MoSim [9] | Stator current computed inside the motor model only to apply limits; never reported or logged | None (fixed 12 V) | Stator 100 A, supply 80 A defaults; the supply limit is solved in closed form as a largest allowed stator current |
| WPILib, maple-sim [19][22][33] | Stator and supply | 12 V − 0.02 Ω × total current, applied next loop; maple-sim averages current over 0.2 s | maple-sim cuts voltage when current passes 1.2 × the limit |
| ReCalc [79] | Stator, supply, efficiency charts (WPILib compiled to WebAssembly) | One resistance plus a voltage filter | Closed form |
| Phoenix 6, REV [36][37] | Simulated on the device | Given by the user | Real firmware logic (CTRE defaults: stator 120 A, supply 70 A dropping to 40 A after 1 s) |
| Kinetic sim | Stator and supply | Exact Newton solve; defaults 13.0 V, 0.03 Ω, plus 0.02 Ω per hub wire | A brownout *fault toggle*, not caused by load |
| xRC, virtual_robot [5][52] | None reported (virtual_robot's `getCurrent()` returns 0; xRC is closed source) | Fixed voltage (xRC [UNVERIFIED]) | None |
| frc4206 [110][111] | None; the site lists motor current and brownouts as not modeled | None; Build & run sends the robot program no battery voltage | None |

### The math in plain words

**Stator and supply current.**

- Stator (winding) current: I_stator = (V_applied − ω/Kv)/R.
- The controller chops the battery at duty d = V_applied/V_bus. Power in equals power out, so
  I_supply = d·I_stator [36].
- Example: a lift held at a hard stop at 0.2 power draws 2.0 A in the windings but only 0.4 A from the battery [calc].

**Current limits as a duty clamp** (FRS, MoSim, ReCalc) [1][79]. With back-EMF e = ω/Kv:

- Stator limit: (e − I_s·R)/V ≤ d ≤ (e + I_s·R)/V.
- Supply limit: d ≤ (e + √(e² + 4·V·R·I_sup))/(2V).

The clamp is exact and costs one square root. It is also the right shape for an FTC *software* limit, because the
robot has all the inputs.

**Battery.**

- V_bus = E − R_batt·Σ I_supply.
- The loop is implicit (current depends on voltage). Kinetic solves it exactly each step. A one-step-late update can
  ring when R is large, and FTC packs have large R [calc].
- The next level up adds one RC pair (extra sag that builds over seconds of pushing) and a slow drain.

**FTC is not FRC:**

- **No settable current limit.** A REV hub port has only a thermal self-protect and a current *alert* flag [71].
- **Weak battery.** The battery is a 10-cell NiMH pack behind a **20 A fuse** [70]. goBILDA's battery analyzer says to
  retire packs above 130 to 200 mΩ [69]. So healthy packs are about 0.05 to 0.13 Ω [est], 5 to 10 times an FRC
  battery.
- **Low-battery cutoff.** The hubs flag low battery at **7 V** [71]. That they stop driving motors there is my reading
  of the SDK and LED documentation [inferred].

**Sag examples** [calc]. With a total resistance of 0.13 Ω, four drive motors at stall pull the bus to 9.3 V, and a
push plus a flywheel start pulls it to 8.4 V. A worn pack (0.20 Ω) with every motor at stall reaches 5.8 V. A sim with
0.03 Ω never shows any of this.

**Fuse stress** [calc]. A simple heat gauge: H += (I² − I_rated²)·dt, never below 0, and the fuse "trips" at
H_trip ≈ 1,200 A²·s for a 20 A fuse. That fits the datasheet band. Use it as a percent gauge, not a promise.

**A free signal.** The REV hub's per-motor **over-current bit is inside the bulk read** [72]. Set `setCurrentAlert`
once in INIT, then read `isOverCurrent` each loop at no extra cost. Whether the bit really follows the alert level
needs a bench check [UNVERIFIED].

### Takeaway

Model stator and supply current, a measured battery resistance, and a brownout that follows from the load. Use the
closed-form clamps for any software limit. Detail: [topic-electrical.md](topic-electrical.md).

---

## 8. Loop time and slowdowns

### How the leading tools do it

| Tool | How time works | What happens when slow |
|---|---|---|
| WPILib `TimedRobot` [30] | Fixed 20 ms grid | Skips missed slots and stays on the grid; a `Watchdog` prints which part was slow |
| AdvantageKit `LoggedRobot` [18][16] | Starts the next cycle at once and shifts the grid; reads the clock once per cycle and logs it | Logs FullCycleMS, UserCodeMS, and GC time; the log queue never blocks the loop |
| FTC SDK [72] | No period: `loop()`, `telemetry.update()`, then a 1 ms sleep | A slow pass is just a long pass |
| FRS [1][3] | Fixed-step accumulator with render interpolation | Counts frames over 17, 33, and 100 ms; had the wall-clock timer bug |
| xRC [5][6] | Unity fixed step on a server; separate snapshot rate and byte budget | Each run's "clean code" stores (real time, game clock) every ~10 s so a slowed run is caught |
| MoSim [10] | Unity fixed step | Slow PC → slow motion |
| frc2026sim [7] | Whole match computed up front | Not applicable |
| frc4206 [111] | Browser frame loop: dt = frame time, capped at 50 ms, times a speed multiplier. In Build & run mode the robot program keeps its own real-time loop on the server; the page sends inputs when a 40 ms timer is due, checked once per frame (about every 50 ms at 60 Hz); **not lockstepped** | A slow browser slows or coarsens the sim, with no overrun shown; the robot code sees its gyro and encoders change in steps every two or three of its 20 ms loops [inferred]; CAN latency is listed as not modeled [110] |
| virtual_robot [52] | Wall clock, physics and OpMode not locked together | Sim time falls behind, uncorrected |
| Team 6448 Webots bridge [53] | **Lockstep**: one `loop()` per physics step | Waits |
| Kinetic sim | Deterministic sim clock in headless mode | "Loop delay" only sleeps the thread; the plant still steps exactly 20 ms |

### The math in plain words

**On a Control Hub, loop time is waiting on the serial link, not running Java.**

- The SDK sends one command at a time per hub and waits for the answer.
- gm0 puts each command at about 2 ms on the Control Hub and 3 ms over USB [73].
- A forum answer measured about 4 ms per transaction, with `setMode` or `setVelocity` taking 4 to 8 ms [74].
- **Bulk reads.** A bulk read returns 34 bytes: digital inputs, 4 encoders, a status byte, 4 velocities, and 4 analog
  inputs. Battery voltage, motor currents, and every I2C device are *separate* commands [72].
- **I2C reads.** An I2C read is one command plus a polling loop with no sleep, so it costs 1 + k commands. The bus is
  reset to 100 kHz every OpMode. The Pinpoint driver sets 400 kHz and reads 40 bytes per `update()`, about 1 ms of wire
  time [calc].

**Loop delay hurts control** [calc]:

- A loop that reads at its start and writes at its end acts like a pure delay τ ≈ C + T/2. C is the read-to-write time
  and T is the period.
- The phase loss is 360°·f·τ.
- At T = 20 ms and C = 15 ms, τ = 25 ms. That costs 18° of phase at 2 Hz, enough to matter for a turret.

**Five clock strategies** [62][99]:

1. **Wall-clock pacing:** not repeatable (frc4206's frame-driven loop is this kind [111]).
2. **Fixed-step accumulator:** good for a viewer; it needs a cap or it falls into a "spiral of death".
3. **Lockstep:** repeatable and can run fast, but the controller's own time is invisible unless charged on purpose.
4. **Precompute:** instant scrubbing, but no live interaction.
5. **Log replay:** exact for the code's logic, but it cannot answer "what if" questions about the plant.

**Tails, not averages** [ANALYSIS]. A mean of 18 ms can hide a 60 ms spike every 2 s. Keep a fixed 1 ms-bin histogram:
p95 and p99 then cost one array increment per loop. Raise an alert with hysteresis: on after 3 s above budget, off
after 30 s below, the same shape as AdvantageKit's queue alert [18].

**Update rates at a glance.** Every sim runs several clocks at once. The ones found in the sources:

| What | Rate | Source |
|---|---|---|
| FRS physics | 60 Hz ticks × 4 substeps = 240 Hz; state hash every 60 ticks | [1][4] |
| MoSim physics | 4.5 ms step (about 222 Hz) | [10] |
| maple-sim physics | 5 sub-ticks of 4 ms per 20 ms robot loop (250 Hz) | [33] |
| FuelSim | 5 subticks per 20 ms loop (250 Hz) | [63] |
| CTRE swerve sim | Its own 4 ms (250 Hz) sim thread, so on-device PID behaves more like hardware | [35] |
| Phoenix 6 device control | About 1 kHz on the motor controller | [35] |
| High-rate odometry (Phoenix 6, AdvantageKit) | 250 Hz on CAN FD, 100 Hz otherwise; 6328 measured mean error 0.388 m at 50 Hz vs 0.297 m at 250 Hz | [15][35] |
| WPILib and AdvantageKit robot loop | 20 ms (50 Hz) | [18][30] |
| frc2026sim | 20 Hz flow model | [7] |
| frc4206 page model | The display's frame rate (dt capped at 50 ms); Build & run sensor sends about 20 Hz on a 60 Hz display; driver-station heartbeat every 100 ms; HAL panel redrawn at 2.5 Hz | [111] |
| virtual_robot | Fixed 20 ms physics on wall clock | [52] |
| xRC pose file for scripts | About 60 Hz | [104] |
| goBILDA Pinpoint internal estimate | About 1,500 Hz | [68] |
| FTC `Limelight3A` driver | Polls `GET /results` at a set rate, 1 to 250 Hz | [72] |
| Limelight 3A AprilTag pipelines | 1280×960 at 20 fps or 640×480 at 50 fps | [42] |
| PhotonVision sim example camera | 15 fps, 50 ± 15 ms latency | [39] |
| FTC hub velocity reading | 50 ms window assumed by Kinetic's sim [UNVERIFIED]; gm0 says the hub's own PID loop runs at 20 Hz | [73] |

**Garbage.** The SDK's own Pinpoint driver allocates a buffer and 10 small copies per `update()` [72]. A laptop
zero-allocation test cannot see that, so GC must be measured on the hub (`Debug.getRuntimeStat("art.gc.*")`) [100].

### Takeaway

**No FIRST sim charges the robot's loop cost to the sim clock.** The best design is lockstep with charged costs:

- Every simulated hardware call advances the sim clock by its measured cost.
- Every read samples the plant at the moment it happens.

That makes delay, stale reads, and skew between readings appear with no special code. Detail:
[topic-timing.md](topic-timing.md).

---

## 9. AprilTag alignment and odometry

### How the leading tools do it

| Tool | Odometry in sim | Vision in sim |
|---|---|---|
| PhotonVision sim [38][39] | n/a | Noise on each projected tag corner, real OpenCV PnP (IPPE for one tag, SQPnP for several), Gaussian latency, frame rate, a 1.5 s pose history, and a **camera-transform history for turrets**; no occlusion |
| FRS [1] | Odometry from slipping wheels, so it drifts when pushed; perfect gyro | Pinhole corners, raycast occlusion, a 70° facing cutoff, the biggest tag only; no latency or noise seen |
| maple-sim [33] | Encoders drift while skidding; gyro noise and impact kicks | Through PhotonVision's sim |
| CTRE swerve sim [35] | No slip, so odometry is perfect | n/a |
| Kinetic sim | Truth plus an optional random walk | Pinhole model, noise added to the *pose* (not corners), a Limelight 3A preset |
| virtual_robot [52] | The Pinpoint returns the true pose | `getDetections()` returns null |
| xRC, MoSim, frc2026sim | None; scripts read the true pose | None |
| frc4206 [111] | Ground truth. In Build & run mode the true heading goes to any gyro (counterclockwise-positive, so likely mirrored on WPILib analog gyros and the navX [inferred]), and total distance traveled (always positive, in meters) goes to every relative encoder, so reversing still counts up and steer encoders get nothing | None; tags from the project's layout are drawn as scenery |

**Estimators:**

- **WPILib `PoseEstimator`** [25] and 6328's 2025 `RobotState` [91] use a fixed per-axis gain k = q/(q + √(q·r)). They
  keep a 1.5 to 2 s odometry history: rewind to the photo's time, correct, then carry the correction forward. Neither
  keeps a covariance that grows and shrinks.
- **Pedro 3's `FusionLocalizer`** [48] is a real EKF: noise grows with distance moved, late frames are replayed, and the
  update uses the Joseph form. It has **no outlier gate**.

**Trust models** all scale with distance squared:

- AdvantageKit's vision template: 0.02 m × d²/tags [17].
- PhotonVision's example: (1 + d²/30) × base [39].

**MegaTag 2** [40] takes the robot's yaw from the gyro and solves only x and y. That removes the single-tag "flip".

### The math in plain words

**Why trust falls with d²** [calc]. A pinhole camera sees a tag of size S at depth Z as w = f·S/Z pixels, so the depth
error is σ_Z = Z²·σ_w/(f·S).

For a Limelight 3A (f ≈ 621 px), a 0.10 m tag, and 0.5 px of noise (sideways error is Z·σ_px/f) [calc]:

| Distance | Depth error | Sideways error |
|---|---|---|
| 1.5 m | 1.8 cm | about 1.2 mm |
| 3 m | 7.2 cm | about 2.4 mm |

So the error is long and thin along the line of sight [42]. An ellipse, not a circle, is the honest picture.

**The one-tag flip** [88]. IPPE always returns two mirror-image poses. PhotonVision's ambiguity is the ratio of their
reprojection errors; near 1 means it cannot tell which one is right [39].

**Dead-wheel odometry** [73][92].

- Three pods: φ = (Δl − Δr)/L, forward = (Δl + Δr)/2, sideways = Δh − F·φ.
- Two pods plus an IMU: take heading from the IMU and subtract each pod's turning part.
- Integrate along an arc (the "pose exponential"), not in straight steps.

**How odometry errors grow** [calc]:

- A 1% pod scale error is 10 cm over 10 m.
- A 1° heading error followed by 3 m of straight driving is 5.2 cm sideways.
- So the Pinpoint's heading calibration matters more than its position math.

**Turret camera** [ANALYSIS].

- The Limelight's REST API has no call to change the camera pose at run time [43].
- A turret slewing 360°/s with 30 ms of delay is 10.8° off. At 2 m that is 38 cm sideways.
- Motion blur is about ω·t_exposure·f pixels: 7.5 px at 3 rad/s and 4 ms, far more than 0.5 px of corner noise.

**Statistical gate** [90]. Compare the squared Mahalanobis distance d² = νᵀS⁻¹ν with a chi-square limit (9.21 for 2
degrees of freedom rejects about 1% of good fixes). It adapts by itself: a small jump is rejected when the filter is
confident, and a big one is accepted after long blind driving. No FIRST tool found uses one.

**Scoring an estimator** [90]:

- **ATE:** the RMS of position error.
- **RPE:** drift over a window.
- **NEES:** eᵀP⁻¹e. It should average 3 for a 3-state filter; above 3 means over-confident.

**Alignment controllers.** The tools use seven kinds:

| Controller | Law | Who |
|---|---|---|
| Camera-angle P (no pose needed) | steer = Kp·(−tx), plus a minimum command outside a ±1° deadband; drive = Kp·(−ty). Stops up to about 1° off | Limelight's aiming tutorial [107] |
| Profiled drive-to-pose | A 1-D trapezoid along the line to the target plus PID on distance; the profile's feedforward fades from full at 5 cm to zero at 1 cm; heading by profiled PID; tolerances 1 cm and 1°; the profile resets if off by 0.3 m or 15° | 6328 `DriveToPose` [91] |
| Tag-relative pose near the goal | Global pose far away; the tag-relative (tx, ty) pose blended in linearly between 36 and 24 in from the goal | 6328 `RobotState` [91] |
| Traction-limited stopping | Each loop, predict the error after a lookahead, then find by 12 rounds of bisection the fastest speed whose stopping distance s = v·dt + v²/(2·a_brake(v)) still fits; a_brake falls with speed and gets a 0.7 safety factor | MoSim `AutoAlign` [9] |
| Aim while driving | ω = ψ̇_LOS + Kp·err + Kd·(ψ̇_LOS − ω), where ψ̇_LOS = (dy·vx − dx·vy)/d² is how fast the bearing to the target turns because the robot moves | FRS [1] |
| Lead-corrected heading P | ω = 4.0 × wrapped error to the bearing of (goal − v·t(d)), capped at the turn-rate limit, with translation cut to 10%; uses the true pose, so it never loses the target. Team 4206's robot code uses gain 1.0 × the max angular rate and a single-tag pose | frc4206.com [111]; 4206 robot code [113] |
| Turret on a turning chassis | Add a term against the chassis yaw rate so the turret counter-rotates | MoSim docs [10] |

MoSim's jerk-limited heading profile has a closed form worth having: v(s) = 4·a·s / (√(a⁴/j² + 8·a·s) + a²/j), with a
linear cap v ≤ s/0.2 s near zero error so √(2as)'s infinite slope does not chatter [9].

[ANALYSIS] Pose-based alignment can plan around obstacles and work with the tag out of view, but carries every pose
error. Image-based (tx, ty) alignment ignores map error but needs the tag in view. 6328's blend gets both.

**Moving cameras.** For FRC, Limelight's NetworkTables API has a `camerapose_robotspace_set` entry, so code can
update the camera's mount pose each loop [108]. The REST API that FTC's `Limelight3A` driver uses lists no such call
(it has `/update-robotorientation` for MegaTag 2 yaw) [43]. Whether `/update-pipeline` accepts a camera-pose field is
not documented [UNVERIFIED]. So on FTC, a turret camera's pose is best handled in the team's own solver.

### Takeaway

Keep truth and sensors apart. Make each sensor wrong the way the real one is (pod ticks, IMU scale and bias, corner
noise, occlusion, latency). Score the estimator against truth with ATE, NEES, and a gate confusion matrix. Detail:
[topic-vision-odom.md](topic-vision-odom.md).

---

## 10. Tool-by-tool table

| Tool | What | Stack | Open source? | Strengths | What to borrow |
|---|---|---|---|---|---|
| **FRS Simulator** [1]–[4] | Browser FRC driving game (unofficial), very active | Next.js, three.js, Rust → WebAssembly physics, Rapier fallback | No (closed; FRS Mods documents the internals) | Best drivetrain contact (raycast tire, friction circle, motor solved in the friction loop); the only brownout state machine; the richest ball model; seeded and state-hashed | Duty-clamp current limits; battery presets; brownout state machine; flywheel energy drain per shot; line-of-sight aim feedforward; seeded per-ball variation; the "wall-clock timer" lesson |
| **xRC Simulator** [5][6] | Unity driving game for FRC, FTC, and VEX; has BIOBUZZ | Unity, PhysX, WebGL | No | Plumbing: separate tick and snapshot rates with a byte budget, a headless server, a file side door, clean codes that prove real-time runs | Real-time vs game-clock check every 10 s; a run summary with version, settings, and seed; a fidelity knob that shows its cost; driver practice on the BIOBUZZ web edition |
| **frc2026sim** [7] | Browser match and strategy sim for REBUILT (dormant beta) | Next.js, React, SVG | No | Whole-match flow model, robot roles, instant scrubbing | Ball-conservation check every tick; strategy-level planning kept separate from physics |
| **frc4206** [110]–[113] | frc4206.com ("FRC Sim"): free browser "paste a repo, drive it" FRC sim built around Team 4206's code; new (about a month old) and active | Server in `.js` files (Node.js [inferred]); plain ES modules; three.js r160; occt-import-js for STEP and IGES; a Docker sandbox with Gradle; the HALSim WebSocket | No (proprietary, all rights reserved; the browser code is readable, not reusable) | Static parsing of a team's real project (constants, autos, bindings, TOML, tags) with a warnings list; STEP in the browser; a command-scheduler timeline for autos; the "real code drives, browser is the plant" bridge; an "Honest about limits" list. Weakest in the survey on physics, sensors, current, and timing | A project reader with a "could not read" list; the auto timeline; bindings parsed from code; CAD mounts that move with mechanism state; the clean LGPL setup for occt-import-js; a table-driven shot as a fallback. Avoid its frame-driven dt, ground-truth odometry, dropped time at command boundaries, and pose-only collision fixes. Team 4206's robot code [8][106]: log the odometry period as a loop-health signal; per-battery IDs |
| **MoSim** [9][10] | Unity FRC driving game with real teams' robots; FTC motors in its catalog | Unity, PhysX at 4.5 ms, C# | Source-available (no copying) | One-step implicit tire; roller "squish" contact with spin-aware effective mass; closed-form supply limit; S-curve v(s) | The tire solve and traction "bite"; commanded-plus-filtered-residual velocity estimate; turret yaw-rate feedforward. Avoid its global torque fudge (×1.276) |
| **AdvantageScope** [11]–[18] | Log viewer and 3D field (FTC built in) | Electron, TypeScript, three.js | Yes (BSD-3) | Component transform chain; per-part merge and size cull; sample-and-hold; Statistics tab; multi-log time alignment; deterministic-timestamp replay (AdvantageKit) | All of those, plus logging raw, accepted, and rejected vision poses for visual tuning |
| **WPILib sim** [19]–[32] | Official FRC plants, device sims, SysId | Java, C++, Python | Yes (BSD) | Exact-step plants, `DCMotor`, `BatterySim`, `PoseEstimator`, the new bias estimator, `SimHooks` lockstep | Plant math; the bias estimator; SysId's fit and LQR gains; the HALSim WebSocket message shape |
| **maple-sim** [33][34] | dyn4j 2D physics under WPILib sim (swerve only) | Java | Yes (BSD-3) | Traction cap plus scrub force; game-piece life cycle; slip shows in odometry | The life cycle (floor, in robot, in flight); 4 ms sub-ticks; truth vs belief poses |
| **Phoenix 6, REV SparkSim** [35][37] | Vendor device sims | Native core plus wrappers | No | Real firmware control and current logic | CTRE's odometry thread pattern; SysId delay presets |
| **PhotonVision sim** [38][39] | Camera sim | Java, OpenCV | Yes (sim files MIT) | Corner noise plus real PnP; latency; camera-transform history | The whole camera model |
| **Choreo / Sleipnir** [44][45] | Time-optimal trajectory optimizer | Tauri, Rust, C++ | Yes (BSD-3) | Shape and timing solved together | The 0.05 s sample rule with an anti-tunneling cap; a desktop-only optimizer idea |
| **PathPlanner** [46] | Path editor and robot library | Flutter, Java | Yes (MIT) | Motor-curve acceleration limits; `torqueLoss`; replanning without a jump; setpoint generator | All four |
| **Pedro Pathing 3** [48][49] | FTC Bezier follower with the Foresight braking model, AutoTune, and FusionLocalizer | Java | Yes (BSD-3) | Robust to bumps; a measured braking model; a real EKF | The braking model as the sim's acceptance test; FusionLocalizer plus a gate |
| **Panels** [50] | FTC robot-hosted plugin dashboard | Kotlin, Svelte | License unclear [UNVERIFIED] | Short APIs; capture and replay | One-call field, graph, and live-variable APIs |
| **virtual_robot** [52] | The only FTC sim that runs real OpModes with readable physics | Java, JavaFX, dyn4j | Public (license unclear) | MecDynamic wheel-inertia coupling; Pinpoint ticks rebuilt from pose | The tick-rebuild idea (then add errors). Avoid its perfect sensors and wall clock |
| **Team 6448 Webots bridge** [53] | FTC OpModes as a Webots controller | Java, Webots | Yes (GPL-3.0) | Lockstep stepping | The lockstep idea |
| **Synthesis** [54] | Autodesk's CAD-to-sim web app, now with FTC | TypeScript, Jolt | Yes (Apache-2.0) | Mecanum by zero side grip on a rotated axis | That trick, for any 3D contact model |
| **FuelSim** [63] | Open Java ball sim for REBUILT | Java | Yes (MIT) | Ball-to-ball impulses, CCD, sleeping, energy and conservation monitors | A Java reference for spin-transfer bounce; the monitors |
| **MuJoCo** [55] | Research physics engine | C | Yes (Apache-2.0) | Clean `dcmotor` with back-EMF damping and thermal limits | Treat back-EMF as damping for stable steps |

---

## 11. TAKEAWAYS FOR QUEEN BEE

These add detail to the plans in `ARCHITECTURE.md` (sections 6.2, 8, and 19), `notes-kinetic.md` section 14, and
`notes-practice-shooting.md`. They do not replace those plans.

### 11.1 The desktop match sim

1. **One world, fixed 2 ms step, plain Java, seeded, no wall clock.** dyn4j holds only 2D contact: chassis polygon,
   walls, field elements, other robots, and floor balls. Set its step and iterations yourself; do not rely on its
   1/60 s default. Hand-write the motor, wheel, mechanism, flight, and bounce models. (maple-sim, virtual_robot,
   section 1.) Why 2 ms [ANALYSIS]: it is half the 4 to 4.5 ms the best FIRST sims use (FRS, MoSim, maple-sim), it
   matches the planned RK4 flight step, and it keeps the stiffest contact here (the roller pinch, 11.2 item 5) stable
   with symplectic Euler.
2. **Mecanum plant with a traction cap.**
   - Per wheel: motor torque → √2·τ/r along the roller axis → cap at μ·N_i.
   - Solve tread vs ground speed with MoSim's one-step implicit formula. Include reflected rotor inertia (J_rotor·G²);
     a measured kA already includes it.
   - Model BRAKE as a short, so Pedro's braking fit comes out the same in the sim as on the robot.
   - **Acceptance test:** Pedro AutoTune run *in the sim* gives the robot's `ForesightConfig` numbers. (MoSim,
     PathPlanner, Pedro)
3. **Plants from measured kS, kV, kA, and kG**, not datasheets.
   - Step linear parts exactly with A_d = e^(−kV/kA·dt). Step gravity and hard stops with RK4.
   - Hard stops clamp position and keep drawing stall current. That matters because the robot uses hard stops only.
   - The sim's "true" constants are the measured ones times a seeded error (for example ±3% kV, ±15% kA [est]), so the
     feedforward is never a perfect inverse. (WPILib)
4. **Truth separate from sensors.** Robot code never sees truth; only the test harness and the viewer's truth trace do.
   (maple-sim, PhotonVision)
5. **Ball life cycle:** on the floor (dyn4j circle), in the robot (indexer slots), in flight (point mass), scored, or
   out of play. Move balls between states with explicit events, and check the ball count every tick.
   (maple-sim, frc2026sim)
6. **Known-answer tests:**
   - free speed and stall force;
   - 1-D drive acceleration against μg/√2;
   - flywheel spin-up against the time constant;
   - energy never rising with no input;
   - ball conservation;
   - the same seed giving the same state hash at 1× and at maximum speed (FRS's hash every 60 ticks).
7. **A run summary line:** code version, sim version, config hash, seed, field model version, score breakdown, and
   (wall s, match s) pairs every 10 s. Refuse to compare runs that do not match. (xRC)
8. **Don't:** velocity-servo drive motors, a global torque fudge, a match clock on wall time, unseeded noise, or FRC
   carpet μ values (FTC tiles and mecanum rollers differ; measure μ with a tilt test and a wall push). Also don't fix
   only the pose on a collision: frc4206 does, so a robot pinned on a wall still shows full speed and keeps adding
   wheel travel [111][inferred].
9. **An auto timeline in the run summary.** Log each auto step's start and end on the sim clock and draw them as bars
   under the field view, so an auto that runs past 30 s is obvious (frc4206's command-scheduler timeline [111]).
   Carry a step's leftover time into the next step; frc4206 drops it, so long autos read slightly long.

### 11.2 Shot physics in the sim (adds to notes-practice-shooting)

1. **Keep the flight model shared but the sim's "true" coefficients independent.** Seed noise per ball (mass,
   diameter, grip), drawn once per ball as FRS does, so the sim tests the solver instead of agreeing with it.
2. **Per-shot flywheel energy drain.**
   - Use FRS's E = ½mv² + ½(0.4mr²)ω_ball², divided by an efficiency, or the 449 momentum model already planned.
   - Use MoSim's "+feedforward per ball in contact" as a comparison.
   - Do not use MoSim's fixed 8% dip.
3. **The launch velocity is the velocity of the exit point on the moving chassis plus the exit speed.** The ball's
   spin includes the chassis turn rate. Shooting on the move then falls out of the physics (FRS).
4. **Bounce as an impulse event** with e and μ measured. The ball grips if μ(1 + e)|v_n| ≥ 0.4|u| (hollow ball), and
   otherwise slides with a capped impulse. Check the spin-transfer code against FuelSim v2's open Java.
5. **The roller pinch, optional.** MoSim's squish spring at 0.9 N/mm on a 25 g POLLEN gives ω·dt ≈ 0.38 at 2 ms. That
   is stable with symplectic Euler, so it can run at the main step as a cross-check of the launch model [calc].
6. **Fast shots near thin nets.** Use a swept test (CCD) above a speed threshold, like FuelSim's 10 m/s, so a ball
   cannot pass through a thin HIVE surface in one step.
7. **Turret aim.** Add the chassis yaw-rate feedforward (MoSim) and the line-of-sight-rate feedforward (FRS) to the
   turret controller, and gate fire on the existing confidence score.
8. **Robot velocity for the solver.** Use commanded velocity plus a filtered residual (τ = 0.1 s, MoSim). It adds no
   lag during acceleration, unlike a plain low-pass filter.

### 11.3 Tuning

1. **One set of numbers, four uses:** feedforward, the gain suggestion, the sim plant, and the model check. Two gain
   sets mean the plant or the delay chain is wrong.
2. **Model the FTC delay chain in the sim:** the hub velocity window and quantum, loop dt from the measured
   distribution, the order of reads, and battery sag. Without them, sim-tuned gains come out 3 to 10 times too high.
3. **Port `DCMotorBiasEstimator`** (BSD, about 30 lines, Java 8) for the flywheel's per-ball dip and the lift's changing
   load. In JUnit, inject a known per-ball load and check that d̂ tracks it.
4. **A robustness gate in JUnit.** Run every mechanism step and disturbance test across 50 seeds of plant error, delay
   (±10 ms [est]), and battery voltage (12.0 to 13.6 V). Fail on overshoot, band exits, or long saturation.
5. **An offline gain optimizer** (laptop only):
   - Nelder–Mead seeded from SIMC.
   - Cost = the worst case over the randomized plants.
   - Output is suggestions with a diff, never automatic edits.
6. **Relay test only for the turret servos.** The servos have no volts model; use ZN "no overshoot" or SIMC on the
   fitted result.
7. **Use measured dt in every PID term.** FTC loop periods vary, roughly 8 to 25 ms with I2C reads [est; from the
   per-command costs in section 8, to be measured on the hub].

### 11.4 Timing budgets

1. **One injected clock.** Replace the direct `System.nanoTime()` calls. As of 2026-12-11 there are eight call sites in
   three files: `QueenBee.java` (loop start, vision check, and the count-handoff timer saved across OpModes),
   `VisionSubsystem.java` (read time), and `IntakeSubsystem.java` (the S1 read timeout) [checked in the local code].
   Add a JUnit source scan that forbids wall-clock calls outside the IO layer.
2. **Lockstep with charged costs.** For each IO call in program order:
   - advance the plant to the call time;
   - sample (for a read) or schedule (for a write);
   - add the measured cost to the sim clock.

   Loop end = the start plus all costs. The next start = max(start + T, end).
3. **Four timing modes:**
   - **IDEAL:** logic tests.
   - **CHARGED:** the default for match regressions.
   - **TRACE:** costs replayed from a robot log.
   - **STRESS:** CHARGED plus seeded spikes (a 30 ms GC pause, a 100 ms Limelight POST stall, an I2C retry burst, an
     8 ms `setMode`).
4. **Count, don't just time.** Count Lynx commands per loop by type (bulk, write, I2C poll, slow write), with JUnit
   budgets per robot state. Model MANUAL bulk-cache rules exactly: a read with no clear that loop returns last loop's
   values.
5. **Measure on the hub once** (topic-timing 12) and store a JSON cost table: bulk read, writes, Pinpoint at 400 kHz,
   the S1 color reads, the hub IMU, voltage and current reads, Limelight calls, telemetry transmit, and `art.gc.*`.
6. **Loop health on the robot:**
   - p50, p95, p99, and max from a 1 ms-bin histogram;
   - soft overruns (dt > T) and hard overruns (dt > 2T), with the worst stage name;
   - GC count and time;
   - a (wall s, match s) pair every 10 s.
7. **Electrical, as part of the budget.**
   - One `PowerModel` class shared by robot and sim: a virtual current sensor on the robot, and the plant's electrical
     side in the sim.
   - A battery of one resistance plus one RC pair plus a drain, solved exactly. The resistance is measured per battery
     ID.
   - Hubs cut outputs below 7 V (the 7 V low-battery flag is documented; that outputs stop there is [inferred],
     section 7).
   - A fuse stress gauge.
   - Propose (do not impose) the free over-current bit for jam detection. It would change the current encoder-only
     rule.

### 11.5 Pose fusion testing

1. **Pinpoint at the tick level.** Rebuild pod counts from the true chassis motion (the reverse of the two-pod math,
   as virtual_robot does). Then add:
   - pod scale error (±0.5% [est]) and offset error;
   - quantization;
   - sideways scrub, and lost-count bursts on bumps;
   - an IMU with scale error, a random-walk bias, and white noise scaled by √dt.

   Run a Pinpoint-like integrator in substeps, report READY or not, and deliver values with a modeled I2C read time.
2. **A Limelight that outputs what a 3A outputs.** Serve per-tag corners, tx, ty, `cl`, and `tl` from a fake REST
   server on a modeled poll thread, so Queen Bee's own solver does the work. Inside the sim:
   - project the corners from the camera pose at capture time (turret angle and lift height from history);
   - add PhotonVision-style corner noise;
   - drop tags that are occluded (FRS-style raycast), edge-on, too small, or partly out of frame;
   - smear corners for motion blur and skew them for rolling shutter.

   Never reuse Queen Bee's solver inside the sim.
3. **HIVE tags move with the tilt state,** so frames taken mid-tilt exercise the moving-cell gate.
4. **Wall sensors as 25° cones** (5 to 9 rays) that balls, robots, the HIVE, and FLOWERs can block.
5. **Score with truth in JUnit:**
   - ATE, plus the pose error at each shot;
   - NEES averaging near 3;
   - a confusion matrix for every reject reason (rejected-but-good and accepted-but-bad).
6. **Add a Mahalanobis gate** to the `OffsetFilter` design (it is a fixed-threshold `POSE_JUMP` today). Pedro's
   FusionLocalizer has none either.
7. **Scenarios, each with a stated error bound and the expected reject reasons:**
   - a side shove mid-path;
   - pods lifted on a bump;
   - the turret slewing at full speed;
   - tags blocked for 3 s;
   - the HIVE tilting;
   - a Limelight reboot (2 s with no frames);
   - a 150 ms latency spike;
   - the Pinpoint not READY at start;
   - a wall sensor blocked by a ball.
8. **Calibrate the sim once from the robot:** corner noise and latency from a stationary log, σ(d) from logged
   residuals, and the read times. Label every unmeasured number as an estimate.

---

## 12. TAKEAWAYS FOR KINETIC

Generic feature ideas for any team, each with the tool that does it best today.

| # | Feature idea | Best at it today | Why |
|---|---|---|---|
| 1 | **Public desktop host** so a team's own JVM sim can drive the Field, graphs, and Replay, with a sim clock and OpMode control. Message shape: deltas only, direction in the key, the current state of every device on connect. Send sensor values on the fixed sim step, not on a frame-checked timer (frc4206's 40 ms timer drifts to about 50 ms) | WPILib HALSim WebSocket protocol [105]; frc4206 uses it to let real robot code drive a browser model [111] | Teams that write their own physics need a viewer that treats their sim like a robot |
| 2 | **Truth vs estimate overlay** in sim sessions (true pose and fused pose; true, measured, and target joint ghosts) | maple-sim (truth pose) [33], AdvantageScope (ghosts) [12] | Makes estimator error and mechanism lag visible at a glance |
| 3 | **Component parents** for 3D mechanisms (a turret on a lift, a hood on a turret), with limits, zero, sign, and POIs that follow a component | URDF loaders (three.js), onshape-to-robot [93][94] | Pivot-and-axis components cannot chain |
| 4 | **Per-component mesh merge, vertex colors, and a size cull** with a smaller FTC threshold; optional joint-value interpolation that is off while scrubbing | AdvantageScope [12][14] | Draw calls cost more than triangles |
| 5 | **URDF import** mapping revolute and prismatic joints to components, and mimic joints to scale and offset | onshape-to-robot, Onshape URDF export [93] | Teams stop typing joints by hand |
| 6 | **Motor-curve acceleration limits** in the trajectory generator (current limit, loss torque, traction, mecanum force map), keeping the constant-limit mode as the default | PathPlanner [46] | Planned times match the robot near top speed |
| 7 | **Curvature and jerk view** in the Auto Builder, plus a "smooth this join" action that matches curvature at Bezier joins | No tool does this (WPILib's quintic splines avoid the problem [29]) | Curvature jumps are sideways-force jumps |
| 8 | **Lower-bound time** for each path and an efficiency number on replay | TOPP-RA (literature) [81] | Flags follower and constant regressions without watching runs |
| 9 | **Mechanism profile preview:** trapezoid, S-curve, and exponential for the same move, with time, peak current, and the A/J jerk cost | WPILib `ExponentialProfile` [19], CTRE Motion Magic [35] | Pick a profile with numbers |
| 10 | **Gain suggestion after Measure:** SIMC with one smooth-to-tight slider, plus LQR with delay compensation, with the delay broken down | WPILib SysId [31][32], SIMC [84] | Feedforward-only output leaves the hardest step to guesswork |
| 11 | **Bias plot** over any recording (estimated input bias vs speed: a slope means kV is off, a step at reversal means kS is off) | WPILib `DCMotorBiasEstimator` [26] | Explains *why* a model check dropped |
| 12 | **Robustness band:** 50 randomized-plant step responses shaded behind the nominal one | Dynamics randomization (literature) [87] | Shows how fragile a gain is before it touches the robot |
| 13 | **Track the follower library's tuning constants by version** (for example the heading α Pedro uses) and show α as "closed-loop speed" with its damping | Pedro AutoTune [48] | A stale α gives gains about 2.3 times too high [calc: (18.25/12)²] |
| 14 | **Sim battery from a measurement:** a measured resistance default, an RC pair, fresh, used, and tired presets, and a brownout that cuts outputs below the hub threshold | FRS (presets and brownout state machine) [1] | A low resistance hides every power problem |
| 15 | **Power widget:** modeled stator and supply current per motor, predicted bus voltage, lines at the hub limits, a fuse stress gauge, and energy used | ReCalc (motor-curve charts) [79], FRS [1] | Power problems are the most common silent failure |
| 16 | **Battery health card:** an online resistance estimate from hub voltage and current, a step test, and a trend per battery ID against retire lines | ArduPilot battery monitor [80], goBILDA analyzer thresholds [69] | Tells a team when to retire a pack |
| 17 | **Document the free over-current bit** (`setCurrentAlert` once, `isOverCurrent` from the bulk cache) and show it per motor | FTC SDK internals [72] | A match-safe current check with no extra reads |
| 18 | **Loop card that explains:** p99, a 1 ms histogram, soft and hard overruns, worst stage, commands per loop by type, and GC count and time, sent at 1 Hz | AdvantageKit (loop fields, queue alerts with hysteresis) [18] | Averages hide spikes |
| 19 | **Sim loop delay acts on the plant,** with a hub cost table as a sim input and a timing-mode selector (Ideal, Charged, Trace, Stress) | No FIRST tool; lockstep from Webots and PX4 [99] | Sim gains then carry over to the robot |
| 20 | **Real-time ratio readout** (sim seconds per wall second) and a drift check every 10 s | xRC clean codes [6] | Proves a "real-time" run was real time |
| 21 | **Sim camera fidelity level 2:** corner noise, a pure-Java IPPE and Gauss-Newton solve, occlusion, motion blur, and rolling shutter, with presets labeled as estimates | PhotonVision sim [38][39] (plus FRS raycast occlusion [1]) | Pose-level noise cannot produce flips or oblique-view bias |
| 22 | **Uncertainty ellipses, a Mahalanobis gate option, NEES and innovation plots,** and a "fit trust model" button that regresses residuals against d² | Literature [90]; AdvantageKit logs raw, accepted, and rejected poses [17] | Honest covariance and adaptive gating |
| 23 | **Odometry error model in the sim** (pod scale, IMU scale and bias, slip) instead of a random walk in x and y | maple-sim [33] | Real drift grows with turning and distance, not time |
| 24 | **Range sensors on the field** drawn as cones with the reading and the accept or reject reason | No FIRST tool | Wall-distance fusion needs a picture |
| 25 | **Moving camera support:** a per-frame robot-to-camera transform for checks and the 3D frustum | PhotonVision camera-transform history [39] | Turret cameras are common |
| 26 | **Multi-log time alignment** by matching enable and disable transitions | AdvantageScope `MergeCalculator` [11] | Lines up a robot log, a laptop recording, and a video |
| 27 | **Statistics view** with reference fields and RMS tracking error | AdvantageScope Statistics tab [11] | One number to compare two tunes |
| 28 | **A published plant kit** (motor, battery with exact solve, duty clamps, fuse gauge, mechanism plants) so team sims and the app's sim share math | WPILib plants [19][20] | Two implementations drift apart |
| 29 | **Short API calls** matching what follower users expect: draw the follower in its frame, plot a value, expose a live variable, plus a "modified only" tunables filter | Panels [50] | Lowers the switching cost |
| 30 | **Fidelity knob** (step size and substeps) that shows its CPU cost | xRC's physics-accuracy option [5] | Users trade speed for accuracy knowingly |
| 31 | **Shot preview in the sim:** the ball launched from the exit point's velocity on the moving robot, a seeded per-ball spread, the virtual-target error after one and after several passes, and a measured flight-time table drawn against the model's | FRS (moving launch, seeded spread) [1]; FRC 4206 (measured flight-time table) [106] | Shows when one-pass aiming stops being good enough |
| 32 | **AdvantageScope-ready logs:** poses written as `struct:Pose2d` and `struct:Pose3d` with schemas, so a Kinetic recording opens in AdvantageScope's 3D field | WPILOG as AdvantageScope reads it [11] | Teams can use both tools on one log |
| 33 | **Project reader with a "could not read" list:** parse a team's own project (follower constants, OpMode names, gamepad bindings, hardware-map names, config files) into one manifest, and list what was skipped instead of guessing | frc4206 [110][111] | Setup without retyping, and no silent guesses |
| 34 | **Auto timeline:** each step of an auto (path, wait, mechanism action) as a bar under the field view, on the sim clock | frc4206 command-scheduler timeline [111] | Order and length at a glance; a 30 s overrun is obvious |
| 35 | **Bindings parsed from code**, shown next to the controller on the Controllers page | frc4206 Bindings tab [110][111] | Drivers check the map against the code |
| 36 | **"Honest about limits" panel:** a short, always-visible list of what the sim does not model | frc4206 [110] | Stops a team from trusting a number the sim never computed |
| 37 | **STEP import** in the desktop app through occt-import-js, shipped unmodified as a separate, on-demand module with a NOTICE file; store the original bytes and re-parse on load; refuse native CAD files with an "export as STEP" message | frc4206 [111][112] | No conversion step for teams, and the LGPL terms stay clean |

---

## 13. Open questions and unverified items

1. Should sim logs also target AdvantageScope (meters, its 3D field), or Kinetic only? (Already open in notes-kinetic
   section 22.)
2. Is QuestNav or any other coprocessor legal under the BIOBUZZ robot rules? This was not checked [UNVERIFIED].
3. On FTC, can a Limelight 3A's camera mount pose be changed at run time (for a turret camera), for example through
   `/update-pipeline`? The REST docs do not say [UNVERIFIED].

"What is frc4206?" is no longer open: the user's link resolved it to frc4206.com (2026-12-12).

**Unverified items that matter most:**

- REV hub behavior: BRAKE as a true short, brownout thresholds and reset voltage, the velocity window, and the PWM decay
  mode.
- Pinpoint I2C read time and its internal estimator.
- Limelight 3A latency and how it computes its std devs.
- The real NiMH pack resistance.
- xRC's fixed step and drive model (closed source).
- FRS's netcode model.
- Who wrote the FuelSim rewrite.
- Panels' capture format.
- Choreo and Sleipnir solve times.
- MoSim's ball drag (a Unity Rigidbody setting not visible in the scripts).
- xRC's `myRobot.txt` pose file (known only from community scripts).
- Whether Kinetic's WPILOG export writes struct-typed poses.
- frc4206.com: whether its operator is tied to Team 4206; its server-side parsing and Choreo handling (server code is
  not public); and whether CTRE Phoenix 6 devices show up over its HALSim WebSocket at all.

Each detail file ends with its full list. [README.md](README.md) section 6 lists the measurements that settle most of
these.

---

## Sources

Detail files in this folder carry every code link; these are the primary sources behind the claims above.

**FRS, xRC, frc2026sim, frc4206, MoSim**

1. FRS Simulator (FRSim), live site and bundle: https://frsim.com
2. Chief Delphi, FRS launch thread (posts 1, 21, 29, 39–40): https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544
3. FRS Mods knowledge base: https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/KNOWLEDGE-BASE.md
4. FRS Mods game internals: https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/GAME-INTERNALS.md
5. xRC Simulator: https://xrcsimulator.org/ ; old downloads and release notes: https://xrcsimulator.org/old-downloads/ ; BIOBUZZ release: https://xrcsimulator.org/biobuzz-out/ ; server readme mirror: https://github.com/devsamuelv/xrc-source/blob/HEAD/readme.txt
6. Second Robotics clean-code checks: https://github.com/SecondRobotics/SecondWebsite/blob/main/highscores/lib.py
7. frc2026sim: https://www.frc2026sim.com ; Chief Delphi thread: https://www.chiefdelphi.com/t/introducing-frc2026sim-com-an-insanely-overkill-match-and-strategy-simulator-visualizer/511260 ; XploreSim: https://github.com/CaryWang1234/XploreSim_dev
8. FRC Team 4206 GitHub org: https://github.com/frc4206 ; 2018 POWER UP score sim: https://github.com/jackderuntz/FRC-PowerUp-Simulator
9. MoSimulator-Public (source-available; `Motor.cs`, `DriveController.cs`, `InteractionRoller.cs`): https://github.com/MoSimulator/MoSimulator-Public
10. MoSim docs: https://docs.mosimulator.com/ (repo https://github.com/MoSimulator/MoSim-Docs)

**AdvantageScope and AdvantageKit**

11. AdvantageScope repo: https://github.com/Mechanical-Advantage/AdvantageScope
12. AdvantageScope 3D field docs: https://docs.advantagescope.org/tab-reference/3d-field
13. AdvantageScope custom assets: https://docs.advantagescope.org/more-features/custom-assets/
14. AdvantageScope `OptimizeGeometries.ts`: https://github.com/Mechanical-Advantage/AdvantageScope/blob/main/src/shared/renderers/field3d/OptimizeGeometries.ts
15. AdvantageKit high-frequency odometry: https://docs.advantagekit.org/theory/high-frequency-odometry
16. AdvantageKit deterministic timestamps: https://docs.advantagekit.org/theory/deterministic-timestamps
17. AdvantageKit vision template `Vision.java`: https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/template_projects/sources/vision/src/main/java/frc/robot/subsystems/vision/Vision.java
18. AdvantageKit `LoggedRobot` and `Logger`: https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/akit/src/main/java/org/littletonrobotics/junction/LoggedRobot.java , https://docs.advantagekit.org/data-flow/built-in-logging

**WPILib, SysId, maple-sim, vendor sims**

19. WPILib allwpilib (sim plants, `SimHooks`, `ExponentialProfile`): https://github.com/wpilibsuite/allwpilib ; sim docs: https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/index.html
20. WPILib `LinearSystemId` (v2026.1.1): https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.1.1/wpimath/src/main/java/edu/wpi/first/math/system/plant/LinearSystemId.java
21. WPILib `DCMotor` (v2026.2.1): https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/system/plant/DCMotor.java
22. WPILib `BatterySim`: https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/simulation/BatterySim.java
23. WPILib state-space intro: https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-intro.html
24. WPILib flywheel walkthrough: https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-flywheel-walkthrough.html
25. WPILib `PoseEstimator` (main): https://raw.githubusercontent.com/wpilibsuite/allwpilib/main/wpimath/src/main/java/org/wpilib/math/estimator/PoseEstimator.java
26. WPILib `DCMotorBiasEstimator`: https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/estimator/DCMotorBiasEstimator.java
27. WPILib `SimpleMotorFeedforward`: https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/controller/SimpleMotorFeedforward.java
28. WPILib `TrapezoidProfile` (v2026.2.1): https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/trajectory/TrapezoidProfile.java
29. WPILib `SplineHelper` (v2026.2.1): https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/spline/SplineHelper.java
30. WPILib `TimedRobot` (v2026.2.1): https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/TimedRobot.java
31. SysId OLS derivations: https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/docs/ols-derivations.md
32. SysId feedback presets: https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/include/wpi/sysid/analysis/FeedbackControllerPreset.hpp
33. maple-sim: https://github.com/Shenzhen-Robotics-Alliance/maple-sim (`SimulatedArena.java`, `SwerveModuleSimulation.java`, `SwerveDriveSimulation.java`, `GamePieceProjectile.java`)
34. maple-sim swerve overview: https://shenzhen-robotics-alliance.github.io/maple-sim/swerve-simulation-overview
35. CTRE Phoenix 6 swerve simulation: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/mechanisms/swerve/swerve-simulation.html ; closed-loop requests: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/closed-loop-requests.html
36. CTRE current limits: https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/talonfx/improving-performance-with-current-limits.html
37. REV SPARK parameters: https://docs.revrobotics.com/brushless/spark-max/parameters ; SparkSim: https://docs.revrobotics.com/revlib/spark/sim/revlib-simulation-feature-overview
38. PhotonVision `SimCameraProperties.java`: https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/SimCameraProperties.java
39. PhotonVision `VisionSystemSim.java` and `PhotonCameraSim.java`: https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/VisionSystemSim.java , https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/PhotonCameraSim.java ; example `Vision.java`: https://github.com/PhotonVision/photonvision/blob/main/photonlib-java-examples/poseest/src/main/java/frc/robot/Vision.java
40. Limelight MegaTag 2: https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2
41. Limelight MegaTag 1: https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization
42. Limelight 3A specs: https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-3a
43. Limelight REST API: https://docs.limelightvision.io/docs/docs-limelight/apis/rest-http-api

**Path tools and FTC dashboards**

44. Choreo: https://github.com/SleipnirGroup/Choreo ; default sample time `PathListStore.ts`: https://github.com/SleipnirGroup/Choreo/blob/main/src/document/PathListStore.ts ; `intervals.rs`: https://github.com/SleipnirGroup/Choreo/blob/main/src-core/src/generation/intervals.rs
45. Sleipnir: https://github.com/SleipnirGroup/Sleipnir/blob/main/docs/algorithms.md ; solver headers: https://github.com/SleipnirGroup/Sleipnir/tree/main/include/sleipnir/optimization/solver
46. PathPlanner: https://github.com/mjansen4857/pathplanner
47. Road Runner: https://github.com/acmerobotics/road-runner ; tuning docs: https://rr.brott.dev/docs/v1-0/tuning/
48. Pedro Pathing: https://github.com/Pedro-Pathing/PedroPathing (`Foresight.java`, `ForesightConfig.java`, v2.1.2 `VectorCalculator.java`) ; AutoTune `ForesightTuner.java`: https://github.com/Pedro-Pathing/Quickstart/blob/HEAD/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/ForesightTuner.java
49. Pedro deceleration reference: https://pedropathing.com/docs/pathing/reference/deceleration
50. Panels: https://panels.bylazar.com/ ; https://github.com/ftcontrol/ftcontrol-panels
51. FTC Dashboard `DashboardCore.java`: https://github.com/acmerobotics/ftc-dashboard/blob/master/DashboardCore/src/main/java/com/acmerobotics/dashboard/DashboardCore.java

**FTC and research sims, engines**

52. virtual_robot: https://github.com/Beta8397/virtual_robot (`DynamicMecanumBase.java`, `DcMotorDynImpl.java`, `GoBildaPinpointDriver.java`, `AprilTagProcessor.java`, `VirtualRobotController.java`)
53. Team 6448 FTCSimulator (Webots): https://github.com/jesuitbluejays/FTCSimulator
54. Autodesk Synthesis: https://github.com/Autodesk/synthesis
55. MuJoCo computation and XML reference: https://mujoco.readthedocs.io/en/stable/computation/index.html , https://mujoco.readthedocs.io/en/stable/modeling.html
56. dyn4j `Settings.java` and repo: https://raw.githubusercontent.com/dyn4j/dyn4j/master/src/main/java/org/dyn4j/dynamics/Settings.java , https://github.com/dyn4j/dyn4j
57. Box2D "Solver2D": https://box2d.org/posts/2024/02/solver2d/ ; v3.0.0 `world.c`: https://github.com/erincatto/box2d/blob/v3.0.0/src/world.c ; main `physics_world.c`: https://github.com/erincatto/box2d/blob/main/src/physics_world.c
58. Rapier integration parameters: https://rapier.rs/docs/user_guides/rust/integration_parameters/
59. Jolt `PhysicsSettings.h`: https://raw.githubusercontent.com/jrouwe/JoltPhysics/master/Jolt/Physics/PhysicsSettings.h
60. PhysX 5.4.1 rigid body dynamics: https://nvidia-omniverse.github.io/PhysX/physx/5.4.1/docs/RigidBodyDynamics.html
61. Unity physics step frequency: https://docs.unity.com/en-us/engine/current/manual/physics-section/physics-overview/physics-optimization/cpu/frequency ; Physics Manager (2021.3): https://docs.unity3d.com/2021.3/Documentation/Manual/class-PhysicsManager.html
62. Glenn Fiedler, "Fix Your Timestep!": https://gafferongames.com/post/fix_your_timestep/
63. FuelSim original (MIT): https://github.com/hammerheads5000/FuelSim ; Chief Delphi thread: https://www.chiefdelphi.com/t/introducing-fuelsim-a-simple-fuel-simulation-mini-library/512549 ; rewrite in FRC 5572's repo: https://github.com/frc5572/FRC2026/blob/main/src/main/java/frc/robot/sim/FuelSim.java

**Physics, motors, batteries, FTC hardware**

64. Williams et al., "Dynamic Model with Slip for Wheeled Omni-Directional Robots" (2002): https://people.ohio.edu/williams/html/PDF/IEEETRA02.pdf
65. Ether, "Full Throttle Drivetrain Acceleration Model": https://www.chiefdelphi.com/uploads/default/original/3X/c/a/caef1740efc644e69b5526d11b69722c59955f99.pdf
66. R. Cross, "The bounce of a ball" (1999): https://ui.adsabs.harvard.edu/abs/1999AmJPh..67..222C/abstract
67. goBILDA 5203 motors: https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-19-2-1-ratio-24mm-length-8mm-rex-shaft-312-rpm-3-3-5v-encoder/ , https://www.gobilda.com/5203-series-yellow-jacket-motor-1-1-ratio-24mm-length-8mm-rex-shaft-6000-rpm-3-3-5v-encoder/
68. goBILDA Pinpoint: https://www.gobilda.com/pinpoint-odometry-computer-imu-sensor-fusion-for-2-wheel-odometry/
69. goBILDA battery health analyzer: https://www.gobilda.com/12v-battery-health-analyzer-nimh-3000mah/
70. FTC battery care tech tip: https://ftc-docs.firstinspires.org/tech_tips/tech-tips/tech-tip-battery-care/tech-tip-battery-care.html
71. REV Control Hub basics and LED codes: https://docs.revrobotics.com/duo-control/control-system-overview/control-hub-basics , https://docs.revrobotics.com/duo-control/troubleshooting-the-control-system/led-blink-codes ; REV PIDF guide: https://docs.revrobotics.com/first-global/fgc-pid
72. FTC SDK source (OpenFTC Extracted-RC): `LynxGetBulkInputDataResponse`, `LynxI2cDeviceSynch`, `GoBildaPinpointDriver`, `OpMode`, `LynxDcMotorController`, `LynxModuleWarningManager`: https://github.com/OpenFTC/Extracted-RC
73. gm0: SDK communication https://gm0.org/en/latest/docs/software/adv-control-system/sdk-communication.html ; odometry https://gm0.org/en/latest/docs/software/concepts/odometry.html ; control loops https://gm0.org/en/latest/docs/software/concepts/control-loops.html
74. FTC community forum, slow software performance when commanding motors (2023): https://ftc-community.firstinspires.org/t/slow-software-performance-when-commanding-motors/536
75. RevExtensions2 issue #9 (2019): https://github.com/openftc/revextensions2/issues/9
76. rbrott, multithreading FTC hardware calls: https://gist.github.com/rbrott/83c8c54dc1776fb91f2c2000af92ec29
77. PhotonFTC (archived): https://github.com/Eeshwar-Krishnan/PhotonFTC
78. Dairy Foundation CachingHardware: https://github.com/Dairy-Foundation/CachingHardware
79. ReCalc: https://github.com/tervay/recalc
80. ArduPilot battery resistance estimate: https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_BattMonitor/AP_BattMonitor_Backend.cpp

**Motion, control, and estimation literature**

81. Pham and Pham, TOPP-RA: https://arxiv.org/abs/1707.07239 ; Lipp and Boyd: https://stanford.edu/~boyd/papers/speed_opt.html ; Bobrow et al. 1985: doi 10.1177/027836498500400301
82. Berscheid and Kröger, Ruckig: https://arxiv.org/abs/2105.04830
83. Bertolazzi and Frego, clothoids: https://arxiv.org/abs/1305.6644
84. Skogestad, SIMC PID: https://skoge.folk.ntnu.no/publications/2012/skogestad-improved-simc-pid/old-submitted/simcpid.pdf
85. Relay autotuning (Lund report TFRT 7370): https://lup.lub.lu.se/search/files/48381526/TFRT_7370.pdf
86. Ziegler–Nichols method: https://en.wikipedia.org/wiki/Ziegler%E2%80%93Nichols_method
87. Marco et al., Bayesian optimization of LQR (ICRA 2016): https://arxiv.org/abs/1605.01950 ; Peng et al., dynamics randomization: https://arxiv.org/abs/1710.06537
88. Collins and Bartoli, IPPE: https://link.springer.com/10.1007/s11263-014-0725-5 ; Terzakis and Lourakis, SQPnP: https://www.ecva.net/papers/eccv_2020/papers_ECCV/papers/123460460.pdf
89. Abbas et al., AprilTag accuracy (Sensors 2019): https://pmc.ncbi.nlm.nih.gov/articles/PMC6960891/
90. Consistency tests (NEES, chi-square gates), IFAC 2002: https://folk.ntnu.no/skoge/prost/proceedings/ifac2002/data/content/02779/2779.pdf ; arXiv 1807.08855: https://arxiv.org/pdf/1807.08855 ; TUM ATE and RPE tools: https://cvg.cit.tum.de/data/datasets/rgbd-dataset/tools
91. 6328 2025 robot code, `RobotState.java` and `DriveToPose.java`: https://raw.githubusercontent.com/Mechanical-Advantage/RobotCode2025Public/main/src/main/java/org/littletonrobotics/frc2025/RobotState.java , https://raw.githubusercontent.com/Mechanical-Advantage/RobotCode2025Public/main/src/main/java/org/littletonrobotics/frc2025/commands/DriveToPose.java
92. Road Runner quickstart localizers: https://raw.githubusercontent.com/acmerobotics/road-runner-quickstart/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/TwoDeadWheelLocalizer.java , https://raw.githubusercontent.com/acmerobotics/road-runner-quickstart/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PinpointLocalizer.java

**3D, CAD, and viewers**

93. onshape-to-robot: https://onshape-to-robot.readthedocs.io/en/latest/design.html ; Onshape URDF export (1.212): https://www.onshape.com/en/resource-center/what-is-new/urdf-export-control-point-edit-curve-g3-support-connection-analysis
94. URDF joint spec: https://mirror.umd.edu/roswiki/urdf(2f)XML(2f)joint.html ; urdf-loaders: https://github.com/gkjohnson/urdf-loaders/blob/master/javascript/README.md
95. three.js `BatchedMesh`: https://threejs.org/docs/pages/BatchedMesh.html
96. Garland and Heckbert, quadric error simplification: https://www.cs.cmu.edu/~garland/Papers/quadrics.pdf ; meshoptimizer: https://github.com/zeux/meshoptimizer
97. WPILib Mechanism2d: https://docs.wpilib.org/en/stable/docs/software/dashboards/glass/mech2d-widget.html
98. Foxglove 3D panel: https://docs.foxglove.dev/docs/visualization/panels/3d
99. Webots Robot synchronization: https://github.com/cyberbotics/webots/blob/master/docs/reference/robot.md ; PX4 lockstep: https://docs.px4.io/main/en/simulation/
100. Android `Debug.getRuntimeStat`: https://developer.android.com/reference/android/os/Debug#getRuntimeStat(java.lang.String)

**Added by the completeness pass (2026-12-11)**

101. Other "FRS" candidates: SourceForge FRC Robot Simulator https://sourceforge.net/projects/frcsimulator/ ; WPILib FRCSim (retired) https://petermitrano.github.io/WPILib_Developers_Guide/tutorials/FRCSim/intro_to_frcsim.html ; FRUK Simulator https://github.com/FRUK-Simulator/Simulator
102. Other "frc2026sim" candidates: https://github.com/ormaq/Frc2026Sim ; https://github.com/Team488/Rebuilt-RobotSim ; https://github.com/ryanabraham1/frc-3d-sim ; https://github.com/TylerHandel/rebuilt-sim-2026
103. FRC Team 4206 event page (the only 4206 hit in a 2026-12-11 search for a 4206 simulator): https://frc-events.firstinspires.org/2026/team/4206
104. xRC pose file as read by community scripts: https://github.com/CallMe-Keys/xRC-Sim-Autonomous/blob/HEAD/Crescendo-auton.py , https://github.com/Celesteisscool/XRC-Sim-Automation/blob/HEAD/HOT67.py
105. WPILib HALSim WebSocket API: https://github.com/wpilibsuite/allwpilib/blob/main/simulation/halsim_ws_core/doc/hardware_ws_api.md
106. FRC 4206 2026 robot code (`26-c-0002`, shoot-on-the-move aim and flight-time table): https://github.com/frc4206/26-c-0002 ; `Robot.java`: https://raw.githubusercontent.com/frc4206/26-c-0002/main/src/main/java/frc/robot/Robot.java
107. Limelight aiming and ranging tutorial: https://docs.limelightvision.io/docs/docs-limelight/tutorials/tutorial-aiming-and-ranging
108. Limelight NetworkTables API (`camerapose_robotspace_set`, `robot_orientation_set`): https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api
109. Chief Delphi, xRC versus MoSim player comments: https://www.chiefdelphi.com/t/521308

**Added when frc4206 was resolved (2026-12-12)**

110. frc4206.com ("FRC Sim") pages: home https://www.frc4206.com/ ; simulator https://www.frc4206.com/sim ; robots.txt https://www.frc4206.com/robots.txt ; sitemap https://www.frc4206.com/sitemap.xml
111. frc4206.com browser code (served to every visitor, read as text): https://www.frc4206.com/landing.js , https://www.frc4206.com/app.js , https://www.frc4206.com/core.js , https://www.frc4206.com/scene.js , https://www.frc4206.com/cad.js , https://www.frc4206.com/halsim.js , https://www.frc4206.com/deploy.js , https://www.frc4206.com/store.js
112. frc4206.com license, notices, and policies: https://www.frc4206.com/LICENSE , https://www.frc4206.com/NOTICE , https://www.frc4206.com/privacy.html , https://www.frc4206.com/terms.html , https://www.frc4206.com/gear.html , https://www.frc4206.com/team-travel.html
113. FRC 4206 robot code read in the frc4206 check: `RobotContainer.java` https://raw.githubusercontent.com/frc4206/26-c-0002/main/src/main/java/frc/robot/RobotContainer.java ; `VisionSub.java` https://raw.githubusercontent.com/frc4206/26-c-0002/main/src/main/java/frc/robot/subsystems/VisionSub.java ; `CommandSwerveDrivetrain.java` https://raw.githubusercontent.com/frc4206/26-c-0000/main/src/main/java/frc/robot/subsystems/CommandSwerveDrivetrain.java
114. FRC Team 4206 team page (Robo Vikes, Fort Worth, Texas): https://frc-events.firstinspires.org/team/4206

Kinetic facts (its sim's battery defaults, loop-delay behavior, camera model, and 3D component schema) come from the
local Kinetic checkout, read only, as cited in the topic files; that source is not public.
