# Tool research: FTC simulators, VEX simulators, and research-grade robot sims

Part of the simulator survey for Queen Bee. This file covers the simulators that FTC (and VEX) students actually use,
plus the research-grade engines (Gazebo, Webots, MuJoCo, and Isaac Sim) as FIRST teams have used them. For each, it
says what the tool is exactly, then how it handles each topic in the request: physics, 3D CAD and poses, trajectories
and motion limits, PID tuning, current and current limits, loop time and slowdowns, and AprilTags and odometry.

It adds to, and does not repeat, `docs/design/notes-kinetic.md` (Kinetic's simulator, section 14, and the 3D view,
section 15) and `docs/design/notes-practice-shooting.md` (the shot solver). xRC Simulator also runs FTC games, but it
has its own file (`tool-xrc.md`), so it is only cross-referenced here.

How I read it: GitHub source read as text (raw files and tree pages; nothing cloned, downloaded, or run), official docs
(Webots, MuJoCo, WPILib, VEX), project READMEs, and community pages. Sources are numbered; the list is at the end.
Anything I could not confirm is marked [UNVERIFIED]. My own arithmetic or reading between the lines is marked
[my analysis].

---

## 1. Bottom line

- **The only FTC simulator that runs real Java OpModes with real physics source you can read is Beta8397
  `virtual_robot`** [1]. It is a 2D JavaFX app on the dyn4j rigid-body engine, stepping at a fixed 20 ms [4]. Its
  "MecDynamic" robot is a torque model with wheel inertia coupling [2], and it ships Road Runner 1.0.1 and Pedro
  Pathing 3 quickstarts, plus simulated goBILDA Pinpoint, SparkFun OTOS, and OctoQuad [1]. It even has BIOBUZZ
  field images in its assets folder [1].
- **But its sensors are perfect and several APIs are hollow.** Pinpoint returns the true pose with no noise [9].
  `AprilTagProcessor.getDetections()` returns `null` [10]. `getCurrent()` always returns 0, and every PIDF setter is a
  no-op [6]. There is no battery [5]. The OpMode runs on its own thread against wall-clock time, not in lockstep with
  physics [4].
- **The other FTC sims are teaching tools, not test rigs.** FTCSim (pixelpad.io with FIRST Robotics Canada) and VRS
  (Virtual-FTC) run Blocks or converted OnBotJava in a browser or Unity [14][15][17]. Team 6448's Webots bridge is the
  only one that runs the OpMode **in lockstep** with the physics step [22], but its motor is a plain velocity servo
  and most motor APIs are stubs [21].
- **No FTC or VEX simulator I found models motor current, battery sag, loop-time cost, AprilTag detections, or sensor
  noise on odometry.** Those are exactly the things Queen Bee's sim must add itself.
- **Research engines teach the right math but are rarely used by FIRST teams.** WPILib's Gazebo plugins are gone from
  `allwpilib` main [38][39], and their motor model was an ideal torque source with no back-EMF [37]. MuJoCo's
  `dcmotor` actuator is the cleanest public reference for a DC motor with back-EMF, a thermal current limit, and
  stable integration [47]. Webots' motor and sensor docs give simple, copyable control and noise formulas [42]–[45].
- **The most useful ideas for Queen Bee** (section 10): the wheel-inertia force formula from `virtual_robot`, a
  per-wheel traction clamp, deriving Pinpoint encoder ticks *back* from the true pose so noise can be added at the
  tick level, lockstep stepping with a charged loop-time cost, Synthesis's mecanum trick (zero side friction along a
  rotated wheel axis), MuJoCo-style back-EMF as damping for stable substeps, random actuator delay injection, and the
  WPILib HALSim WebSocket message shape as a template for a sim-to-Kinetic bridge.

---

## 2. Identification

Confidence column: how sure I am that the name in the request means this tool.

| Tool | What it is | Who makes it | License, source | Stack | Active? | Confidence |
|---|---|---|---|---|---|---|
| **virtual_robot** [1] | 2D FTC sim; you write OpModes in a TeamCode module and run them against simulated robots | Beta8397 (GitHub user); contributions from Alan Smith acknowledged [1] | Open source on GitHub; a LEGAL folder exists but the README names no license [UNVERIFIED which] | Java 17, JavaFX, dyn4j physics, IntelliJ or Android Studio [1][4] | Yes: DECODE field, Pedro 3 and RR 1.0.1 support, 401 commits, 174 stars [1] | High (it is the "Virtual Robot (FTC)") |
| **vr_physics** (Virtual Robot 3D) [13] | 3D version of the above | Same author; FTC Team 14140 fork exists [13] | Apache-2.0 [13] | Java, JavaFX 3D, ODE4J (Java port of ODE) [13] | No: last documented change 10/26/2020 (Ultimate Goal) [13] | High |
| **FTCSim** (ftcsim.org) [15] | Browser sim for learning FTC Blocks and OnBotJava, with courses and multiplayer puzzles | pixelpad.io, with FIRST Robotics Canada as partner [15] | Closed, EULA [15] | Unity in the browser per Michigan FTC [14]; build "3.0.973" shown [15] | Yes (2026 copyright) [15] | High |
| **VRS, Virtual Robot Simulator** (vrobotsim.com) [16][54] | Blocks and Java sim with gamepad TeleOp, full-match modes, scoring [18] | Virtual-FTC GitHub org [16] | Some repos public; no license seen [17] | Unity (WebGL plus Electron), Photon multiplayer, Blockly, OnBotJava converted to JavaScript [17] | Repos updated through Oct 2025 [16] | High (this is the FTC "VRS") |
| **FTC Simulator (Team 6448 Blue Jays)** [20] | Bridge that runs FTC SDK OpModes as a Webots controller | FTC Team 6448, Jesuit High School, New Orleans [24] | GPL-3.0 [20] | Java, Webots R2021b or earlier [20] | Stale; a 2025 Codeberg fork says it will "probably abandon" [23] | High |
| **Emma's "FTC Sim"** [25] | Windows driving game (Powerplay) with inertia, imperfect strafing, friction | itch.io hobby project [25] | Closed, free | Not stated | Done as of July 2024 [25] | Medium (one of several "FTC sim" names) |
| **Stardance "FTC Simulator"** [26] | Web app: plot Pedro Bezier paths and watch a 2D robot follow; 3D mode unfinished | Hack Club student project [26] | GitHub link given [26] | JSX, Netlify [26] | One-off | Low relevance |
| **Telemark simulator** [27] | Browser runner for lesson Java code with telemetry and design calculators | sharpfacerobotics / telemarkfirst [27] | Site repo on GitHub [27] | Not stated [27] | Yes (2025–26 curriculum) | Low relevance |
| **Synthesis** [28][30] | 3D sim for robots exported from Autodesk Fusion; 2026 work added FTC code sim, mecanum, FTC fields [30] | Autodesk (student team) [30] | Apache-2.0 [28] | TypeScript web app "Fission", Jolt Physics, Mirabuf (protobuf) format [28] | Yes, 13,837 commits on `dev` [28] | High |
| **MeepMeep** [32][33] | Road Runner 0.5 path visualizer | NoahBres, moved to rh-robotics [33] | Public; license not shown [32] | Java/Kotlin, Gradle, JitPack [32] | Low activity [32] | High |
| **VEXcode VR** [34][36] | VEX's browser sim for Blocks and Python | VEX Robotics [36] | Closed, free and paid tiers [36] | Browser; engine not documented [UNVERIFIED Unity] | Yes | Medium for "VEX VRS": VEX sells no product named "VRS"; VEXcode VR is the closest match. The FTC "VRS" above is a different product. |
| **VirtualVEX** [53] | Older open-source VRC simulator | SourceForge project [53] | GPL v3 [53] | Not checked | Unknown | Low |
| **Gazebo / FRCSim** [37][41] | WPILib's 2014–2020 era Gazebo plugins that ran FRC code in Gazebo | WPILib [41] | Open source (allwpilib) | C++ Gazebo plugins, Linux only [38] | Removed: not in `allwpilib/simulation` on main [39] | High |
| **Webots** [42][43] | General robot sim used by Team 6448's bridge | Cyberbotics | Apache-2.0 | ODE-based physics [43] | Yes | High |
| **MuJoCo** [46] | Physics engine from DeepMind used in robot learning | Google DeepMind | Apache-2.0 | C, Python bindings | Yes | High (no FIRST team use found) |
| **Isaac Sim** [50] | NVIDIA Omniverse robot sim, GPU physics and rendered sensors | NVIDIA [50] | Apache-2.0 per NVIDIA [50] | OpenUSD, PhysX | Yes | High (no FIRST team use found) |

I searched Chief Delphi and the web for FIRST teams using MuJoCo, Isaac Sim, or modern Gazebo and found no threads
(searches returned only general pages). Treat "FIRST teams use these" as rare. The MathWorks VEX V5 Simulink plus
Gazebo workflow [52] is the only vendor-backed FIRST-adjacent use I found.

No Godot-based FTC simulator turned up in search.

---

## 3. Physics models

### 3.1 virtual_robot: three drive models, one engine

**Engine and step.** A single-thread scheduler calls one physics cycle every 20 ms. Each cycle calls
`world.updatev(0.02)` on dyn4j with gravity (0, 0), continuous collision detection only for "bullets," and a
Baumgarte constant of 0.2 (the fraction of overlap corrected per step). Then it updates game elements, then the
robot's drive forces and sensors [4]. Everything is top-down 2D, so there is no gravity, no tipping, and no ball
flight.

**Model A, "MecanumBot" (velocity target plus a traction limit)** [3]:

1. Motor speeds give wheel surface speeds: v_i = omega_i * r.
2. Mecanum inverse kinematics turns the four wheel speeds into a target robot velocity (vx, vy, omega).
3. The force needed to reach that target in one step: F = m * (v_target - v_now) / dt, and torque
   tau = I * (omega_target - omega_now) / dt.
4. **Traction clamp:** the force is split back onto the four wheels, and each wheel's force is clipped to
   F_max = 9.8 * m * mu / (4 * sqrt(2)). The 4 shares the weight across four wheels; the sqrt(2) accounts for the
   45 deg rollers. mu comes from `Config.FIELD_FRICTION_COEFF` [3].
5. The clipped forces are put back together, rotated to the field frame, and applied to the dyn4j body [3].

This is a "velocity servo with a grip limit": the robot reaches any commanded speed in one step unless the tires
would slip. Chassis mass is about 15 kg from a density of 71.76 kg/m^2 [3].

**Model B, "MecDynamic" (torque model with wheel inertia)** [2]. The README calls this the most physically realistic
and recommends it for Road Runner and Pedro [1].

- *Motor torque* [5]: tau = clip((u - s) * tau_max, -tau_max, +tau_max), where u is the commanded power (-1 to 1) and
  s is the wheel speed as a fraction of free speed. At zero power the code does **not** multiply by tau_max:
  `torque = -actualSpeed * ZERO_POWER_COEFF_PROPORTIONATE`, with the coefficient c = 1.0 for BRAKE and 0.2 for anything
  else (FLOAT) [5]. So the zero-power torque is tau = -s * c in N*m, not -s * c * tau_max.
  - [my analysis] This is the standard DC motor line at a fixed 12 V, written in fractions:
    tau = tau_stall * (u - omega / omega_free). Back-EMF is there implicitly (torque falls as speed rises). A truly
    shorted motor is the u = 0 point of that line, tau = -s * tau_max, so BRAKE should be tau = -s * c * tau_max with
    c = 1.0. As written, BRAKE matches a short only when tau_max happens to be 1 N*m; for the sim's 1.188 N*m motor it
    gives 1/1.188 = 84% of a short [calc]. FLOAT's 0.2 is a made-up drag either way.
- *Force mapping with wheel inertia* [2]. Let K be the 4x4 mecanum kinematics matrix, M = diag(m, m, I, m) the body
  mass matrix, r the wheel radius, and I_w the wheel inertia. The body obeys M a = K^T f (f = the four floor forces),
  and each wheel obeys tau = r f + (I_w / r) K a. Solving both:
  f = (r * Identity + (I_w / r) * K M^-1 K^T)^-1 * tau, then body force F = K^T f.
  The precomputed matrix `motorTorqueToRobotForces` does this in one multiply each step [2].
  - [my analysis] Why this matters: some of each motor's torque is spent spinning up the wheel (and, on a real robot,
    the gearbox and rotor), so the robot accelerates slower than tau / (r m) suggests. On FTC drives the motor rotor
    inertia times gear ratio squared can rival the wheel's own inertia. `virtual_robot` models only a small wheel
    inertia; it does not add reflected rotor inertia.
- *Drag:* dyn4j linear and angular damping are both set to 1 [2], a catch-all for rolling resistance.
- *No traction clamp in Model B* [2]: it assumes no slip, so hard acceleration never breaks the wheels loose.

**Motor catalog** [7]. Torque is in N*m, labeled "weird units but works well" in the source. Max speed comes from
2500 encoder ticks/s for all gear motors (2800 for the bare REV motor):

| Type in sim | Ticks/rev | Sim max RPM | Sim tau_max (N*m) |
|---|---|---|---|
| Gobilda192 (the 312 RPM 19.2:1 motor) | 537.6 | ~279 | 1.188 |
| Gobilda137 | 383.6 | ~391 | 0.848 |
| Neverest40 | 1120 | ~134 | 2.475 |
| RevUltraPlanetaryOneToOne | 28 | 6000 | 0.105 |

[my analysis] goBILDA's own page for the 312 RPM motor lists 24.3 kg*cm stall torque (2.38 N*m), 312 RPM free speed,
and 9.2 A stall current at 12 V [51]. So the sim's 312 RPM motor has about half the real stall torque and about 90% of
the real free speed. Fine for learning; wrong for tuning numbers that must carry over.

**Mechanisms.** The `virtual_robot/dyn4j` package has `Hinge` and `Slide` helpers, and robots with extra jointed
bodies (ArmBot, TurretBot, and others) must zero those bodies when the user drags the robot [12]. The DECODE game
class has only static goals and ramps; no balls, no launching, no scoring [11].

### 3.2 vr_physics (3D)

Uses ODE4J for a full 3D rigid-body world, so intakes really grab stones and the Ultimate Goal robot has a ring
shooter with trigger and angle servos [13]. The README does not describe wheel or contact modeling, and it warns that
the engine can crash when pushing wobble goals against a wall [13].

### 3.3 VRS, FTCSim, and the hobby sims

- **VRS** runs in Unity; motor power arrives from Blockly or converted Java via `Unity.SendMessage`, and an "Encoder
  Action Manager" applies it and reports distance back [17]. The README never names PhysX or wheel colliders
  [UNVERIFIED how wheels are modeled]. Its older Android Studio robot controller has a motor whose speed moves toward
  the command by a fraction (1 - inertia) each step, with optional systematic and Gaussian random error [19].
- **FTCSim** documents no physics [15].
- **Emma's FTC Sim** lists inertia, imperfect strafing, friction, acceleration, and mass distribution [25], with no
  source.

### 3.4 Team 6448 Webots bridge

`setPower(p)` puts the Webots motor in velocity mode (`setPosition(infinity)`) and sets velocity = p * maxPower, with
maxPower = 10 by default (Webots units, rad/s for rotation) [21]. So the motor is a **velocity servo**, not a torque
source. Webots then limits the change by the motor's `acceleration` field if set (default -1, no limit) and by
`maxTorque` [42]. Contacts come from Webots' ODE-based engine (ERP 0.2, CFM 0.00001 by default) [43].

### 3.5 Synthesis (Jolt): tires with slip curves, and a clever mecanum trick

From `WheelDriver.ts` [29]:

- Each wheel is a Jolt vehicle wheel with **slip-versus-grip curves**. Defaults: forward grip rises from 0 at 0 slip
  to 1.2 at 6% slip and settles at 1.0 by 20%; sideways grip rises to 1.2 at 3 deg slip angle and 1.0 by 20 deg.
- **Mecanum:** the sideways curve is removed (side grip 0), and the wheel's "forward" axis is rotated by the roller
  angle. The tire then grips only along the roller-normal direction and slides freely across it. That is the physics
  of a mecanum wheel without modeling the rollers.
- Small suspension (0.02 m travel, near-critical damping, spring frequency f = sqrt(g / d) / (2 pi) with d = half the
  travel) keeps all four wheels loaded on uneven CAD [29].
- **Drive is a velocity target, not a torque:** the wheel's angular velocity is set to command * maxVelocity
  (default 30), rate-limited per update; no motor curve or current [29]. [my analysis] So Synthesis gets tire slip
  right but motor saturation wrong: the robot never runs out of torque at speed.

### 3.6 Research engines (what their models look like)

- **WPILib Gazebo `dc_motor` plugin:** each world step, joint torque = signal * multiplier, signal clipped to
  [-1, 1] [37]. [my analysis] No back-EMF term: a free wheel would accelerate forever. One reason WPILib moved to
  in-code physics models and dropped Gazebo [39].
- **Webots:** default step 32 ms (minimum 1 ms); ODE contacts with ERP and CFM; multiple physics threads can make
  results non-repeatable [43].
- **MuJoCo:** default step 2 ms; integrators: semi-implicit Euler (default), RK4, implicit-in-velocity Euler, and
  "implicitfast" (implicit without Coriolis terms) [46]. The DC motor actuator is
  tau = K * (V - K * omega) / R, and the back-EMF part goes through MuJoCo's "bias" path so the implicit integrators
  treat it as damping, which keeps large steps stable [47]. Options add inductance, I^2 R heating with a thermal
  state, cogging, and LuGre friction [47].
- **Gazebo (modern "Gazebo Sim"):** DART is the default physics engine [48]. A 1 ms default step and real-time
  factor 1 are reported by a university guide, not the official docs [UNVERIFIED].
- **Isaac Sim:** GPU physics and rendered sensors; imports CAD and URDF [50].

---

## 4. 3D CAD renderings and mechanism poses

| Tool | How the robot looks and moves |
|---|---|
| virtual_robot | Each robot is a JavaFX FXML `Group` (a 75x75 chassis rectangle plus parts). `updateDisplay()` sets Translate and Rotate transforms from the dyn4j pose; subclasses animate arms or turrets by transforming child nodes [12]. Hand-drawn, not CAD. |
| vr_physics | JavaFX 3D scene (800x800 by default); robots are hand-built by extending `VirtualBot` with JavaFX 3D shapes and ODE4J bodies [13]. |
| VRS | Unity scenes; the org has a Fusion add-on "for exporting Fusion files into Unity at runtime" [16]. How poses bind to joints is not documented [UNVERIFIED]. |
| Synthesis | Fusion add-in exports **Mirabuf**, a protobuf file holding meshes plus physical data (joints, masses) [28]. The simulator builds Jolt bodies and joints from it, so the CAD *is* the physics model [28][29]. |
| Webots | Robots are scene-tree nodes (Solid, joints, Motor, sensors); Team 6448 shipped a goBILDA Freight Frenzy world [20]. |
| Isaac Sim | OpenUSD scenes from CAD or URDF [50]. |
| MeepMeep, Stardance | 2D sprites on a field image [32][26]. |

[my analysis] The one idea Kinetic's 3D view (notes-kinetic section 15) does not already have is Synthesis's: export
**mass, center of mass, and joint axes and limits from CAD together with the meshes**, then read those numbers into
the sim plants. Queen Bee's turret inertia, hood inertia, and lift carriage mass would then come from Onshape instead
of guesses, and the 3D view and the physics would share one joint list.

---

## 5. Trajectories, motion limits, and optimization

- **No FTC simulator generates or optimizes trajectories itself.** They host the team's own library:
  `virtual_robot` ships Road Runner 1.0.1 and Pedro Pathing 3 (including Ivy) quickstart facsimiles and a PDF on using
  them [1].
- **MeepMeep** plays Road Runner 0.5 trajectories on a field. Default bot constraints: 30 in/s max speed,
  30 in/s^2 max acceleration, 60 deg/s and 60 deg/s^2 for turning, 15 in track width, 18x18 in bot [32]. It replays
  the trajectory's planned pose over time rather than simulating physics [UNVERIFIED from source; the README does not
  say].
- **Stardance sim** lets you click Bezier control points and watch a robot follow, then generates Pedro code [26].
- **Webots motor** has the only built-in "profile": an optional acceleration cap A in its position controller
  (section 6) [42]. No jerk limit anywhere.
- [my analysis] Consequence: a path tuned in a velocity-servo sim (MecanumBot, Webots, Synthesis) will look better
  than reality, because those sims never run out of motor torque at speed. Only a torque model with a falling
  torque-speed line (MecDynamic, MuJoCo `dcmotor`) shows the real slowdown in the second half of a long straight.

---

## 6. PID tuning

| Tool | What PID exists | Notes |
|---|---|---|
| virtual_robot | RUN_USING_ENCODER: u_raw = u_ff + 0.5 * (u_ff - s), with u_ff = 0.85 * power (feedforward plus P). RUN_TO_POSITION: u = 0.001 * (target - position) ticks, capped at the set power [5]. | `setPIDFCoefficients` and friends are **no-ops**; getters return P-only values [6]. A team's motor-PIDF tuning code "works" in the sim but changes nothing. Pedro and Road Runner run their own PIDF in user code, so those do tune. |
| Team 6448 Webots | None from the FTC API: `setTargetPosition`, `setMode`, and `setVelocity` are empty; `isBusy()` is always false [21]. | RUN_TO_POSITION code would hang or skip. |
| Webots (native) | Position control: error = target - position; Vc = P*error + I*integral + D*derivative, clipped to the max velocity, then the change in Vc per step clipped by the acceleration A. Default PID = (10, 0, 0); changing gains resets the integral [42]. | A good, simple model of a smart servo (for example, Queen Bee's turret or hood servos) [my analysis]. |
| MuJoCo / mjlab | Ideal PD in torque space, or a DC motor with an internal PID that compensates back-EMF until the voltage ceiling [47]. **Actuator delay injection:** each step a lag is drawn uniformly between `delay_min_lag` and `delay_max_lag`, rounded to whole physics steps [47]. | Random lag is a cheap robustness test for gains tuned in sim [my analysis]. |
| VRS (old controller) | RUN_TO_POSITION P gain 5.0 on speed, no I or D [19]. | |

No simulator here has a PID **tuner** (step tests, auto-tuning, or a gain search). Kinetic's tuning pages are ahead.

---

## 7. Current, current limits, and battery

- **virtual_robot:** `getCurrent()` and `getCurrentAlert()` return 0, `isOverCurrent()` is always false, and there is
  no voltage or battery model [5][6].
- **Team 6448 Webots:** same: current is 0, over-current false [21].
- **Webots native:** energy only if the robot has a `battery` field; electrical power = output torque *
  `consumptionFactor` (default 10), integrated to joules. The docs call it intentionally simplified; no back-EMF or
  current [42].
- **MuJoCo `dcmotor`:** current from voltage and back-EMF, with optional I^2 R heating and a lumped thermal state;
  mjlab separates `effort_limit` (continuous) from `saturation_effort` (peak at stall) [47].
- **Real numbers to use instead** [51]: goBILDA 312 RPM motor at 12 V, 9.2 A stall, 0.25 A free, 2.38 N*m stall,
  312 RPM free. [my analysis] From those: R = 12 / 9.2 = 1.30 ohm, K_t = 2.38 / 9.2 = 0.26 N*m/A at the output shaft,
  and current at any point I = (u * V_batt - K_e * omega) / R, which is the line `virtual_robot` already uses for
  torque, just never reported.

---

## 8. Loop time, timing, and slowdowns

| Tool | Physics step | How the OpMode runs | Time source | Speed-up |
|---|---|---|---|---|
| virtual_robot | Fixed 20 ms, dyn4j `updatev(0.02)` on a timer [4] | Separate thread; `loop()` then `Thread.sleep(20)`; not synchronized with physics; sensors shared through `synchronized` methods [4] | `getRuntime()` uses wall clock (`System.nanoTime`) [4] | None. If a physics tick runs late, sim time falls behind and nothing corrects it [4]. |
| Team 6448 Webots | World `basicTimeStep` (default 32 ms) [43] | **Lockstep**: `loop()` once per `supervisor.step(timeStep)`, on the controller thread; LinearOpMode signals the simulator each tick so its frequency locks to the sim [22] | Sim steps; how `ElapsedTime` maps is not in the file [UNVERIFIED] | Webots' own run modes |
| FTCSim | Unknown | `while (true)` hangs the simulator; use `while (opModeIsActive())` [14] | Unknown | Unknown |
| MuJoCo | 2 ms default [46] | You call `mj_step` yourself | Sim time | As fast as the CPU |

[my analysis] None of these charge the **cost** of a robot loop. On a Control Hub, a bulk read per hub, each I2C
device read (Pinpoint, distance sensors), and Limelight polling add milliseconds; the loop time sets how stale every
reading is when the outputs go out. A sim that just calls `loop()` and then advances a fixed step hides that.
FTCSim's `while (true)` hang shows the other trap: user code that never yields freezes a cooperative sim.

---

## 9. AprilTags, vision, and odometry

**AprilTags.** No FTC or VEX sim produces AprilTag detections:

- `virtual_robot`'s `AprilTagProcessor` is a stub; `getDetections()` returns `null` (not an empty list), so team
  code that loops over it without a null check crashes in the sim [10].
- VRS has a "Vision" setup toggle [18] and a file named `ObjectDetectionTFJS.gz` in its docs repo [17]
  [UNVERIFIED what it detects].
- **Webots** cameras support Gaussian pixel noise (1.0 means a standard deviation of 255), noise masks, motion blur,
  lens distortion, and a **Recognition** mode that returns, for each tagged object, its ID, position and orientation
  relative to the camera, and its bounding box in pixels, without any image processing [44].
- **Isaac Sim** renders tags as mesh materials and runs the Isaac ROS GPU AprilTag detector on the rendered images
  [49].

[my analysis] For Queen Bee the Limelight does detection on its own board, so the right sim output is the Limelight's
result (pose, tx/ty, tag IDs, latency), not rendered pixels. That is Webots' "Recognition" level, plus noise.
Kinetic's sim already has a pinhole Limelight; the additions from this survey are a null-safe empty result and
latency, which section 10 lists.

**Odometry.**

- `virtual_robot` Pinpoint: copies pose, velocity, and heading straight from the simulator's true state. No noise,
  drift, quantization, or latency; it always reports a 1000 Hz loop and "ready" status [9].
- **Encoder counts are rebuilt from the true pose** [9]: rotate the pose change into the robot frame using the
  midpoint heading, then ticks = resolution * (robot-frame displacement - pod offset * change in heading), with
  resolution 19.894 ticks/mm (goBILDA 4-bar pod) and default offsets of 100 mm. The sign flips for reversed pods.
- `CommonOdometry` handles frames: a base pose (starting at (0, 0, pi/2)) maps raw sim coordinates into the user's
  frame, and `setPosition(pose)` solves for a new base so the current raw pose reads as the requested pose [8].
- IMU: gets the exact heading [2]. Distance sensors: four, one per side, aimed at heading + i * 90 deg [2].
- vr_physics adds a fixed 10 ms latency to the IMU and gyro [13].
- **Webots IMU noise:** Gaussian noise on roll, pitch, and yaw; noise 1.0 means a standard deviation of pi/2 rad; plus a
  resolution (quantization) field [45].
- VEXcode VR offers a "Location" sensor that reads exact (x, y) of the robot's turning center, plus a gyro and
  360-count wheel encoders [34]. A perfect GPS, for teaching.

---

## 10. Transferable ideas for Queen Bee and Kinetic (most useful first)

Each item says where it comes from, and what to do. Items that Kinetic's notes already cover are left out.

1. **Charge loop time to the sim clock (none of the sims do this).** In lockstep, after each `loop()`, advance sim
   time by a *modeled Control Hub loop time*, not a fixed step: a base cost plus per-device costs (bulk read per hub,
   Pinpoint I2C read, each distance sensor, Limelight poll), with values measured once on the real hub and logged.
   Physics substeps fill that interval. Then a slow loop really makes the robot react late in the sim, and loop-time
   budgets in JUnit mean something. Lockstep idea from Team 6448 [22]; the gap is from [4][22].
2. **Use MecDynamic's wheel-inertia force formula, with reflected rotor inertia added** [2].
   f = (r I + (J_eff / r) K M^-1 K^T)^-1 tau, where J_eff = wheel inertia + gearbox inertia + rotor inertia *
   gear ratio^2. Precompute the matrix once per robot. It is a few multiplies per step and makes Pedro's measured
   accelerations and "zero power" decelerations come out right. Rotor inertia: measure with a spin-down test
   [UNVERIFIED value].
3. **Torque from the real DC motor line, with real datasheet numbers and a battery.** Keep `virtual_robot`'s shape
   tau = tau_stall * (u * V_batt / 12 - omega / omega_free) [5], but use goBILDA's 2.38 N*m and 312 RPM (not the sim's
   1.188 and ~279) [7][51], and report current I = (u * V_batt - K_e omega) / R from the same line so
   `getCurrent()` and over-current alerts work in sim (they return 0 in every FTC sim [6][21]). BRAKE = shorted motor,
   written tau = -s * c * tau_max with c = 1.0 so it sits on the same line (virtual_robot drops the tau_max factor [5]).
4. **Per-wheel traction clamp** [3]. Clip each wheel's floor force to mu * N_i, with N_i the wheel's share of the
   weight (and the 1 / sqrt(2) roller factor that `virtual_robot` uses for mecanum). MecDynamic leaves this out, so it
   cannot show wheel spin on a hard start or skid on a hard stop. Add it to item 2's output.
5. **Synthesis's mecanum trick for any 3D or contact model** [29]: give each wheel zero side grip and rotate its
   forward axis by the roller angle (45 deg). Use a slip curve (peak about 1.2 at 6% slip, then 1.0) only if Queen Bee
   ever needs skid behavior beyond item 4.
6. **Rebuild Pinpoint ticks from the true pose, then add errors at the tick level** [9]. Do what `virtual_robot`
   does (true pose change, rotate to robot frame at the midpoint heading, ticks = resolution * (displacement - offset *
   change in heading)), then add per-pod scale error, small slip on hard accelerations, and quantization, and feed the
   ticks through a Pinpoint-like integrator. This tests the pose fusion against realistic drift instead of the
   perfect pose `virtual_robot` hands out.
7. **Stable motor integration: treat back-EMF as damping or substep** [46][47]. MuJoCo routes the -K^2 omega / R term
   through the implicit integrator so big steps stay stable. Queen Bee's plants can do the same in closed form (the
   motor-plus-load speed is a first-order system, so update omega with the exact exponential), or substep at 1–2 ms
   inside each robot loop (MuJoCo's default step is 2 ms [46]).
8. **Random actuator and sensor delay injection** [47]. Draw a lag per step between a min and a max (for example,
   0 to 2 loops for motor commands, a measured range for the Limelight) and run the whole-match JUnit regressions with
   it on. Gains that only work at zero lag fail here first.
9. **Servo model from Webots' position controller** [42]: commanded velocity = P * error, clipped to the servo's max
   speed, then the change per step clipped to a max acceleration. Two numbers from a stopwatch test (max speed, time
   to reach it) fit a hobby servo well enough for the turret and hood [my analysis].
10. **Make "no detections" an empty list, never null, and give every sim sensor a latency field.** `virtual_robot`'s
    `null` from `getDetections()` [10] is a crash that only appears in sim. Webots-style Recognition output (ID,
    pose in camera frame, pixel box) plus Gaussian noise [44] is the right fidelity level for a Limelight that does its
    own detection.
11. **A sim-to-viewer message shape: WPILib HALSim WebSocket** [40]. Each JSON frame is `{type, device, data}`, data
    holds only changed values, keys start with `<` (robot to hardware), `>` (hardware to robot), or `<>`; on connect,
    the robot sends every device's full state; port 3300, path `/wpilibws`. Synthesis drives FRC code over exactly
    this [31]. A Queen Bee sim to Kinetic bridge (Kinetic gap G1 in notes-kinetic) could copy the shape: deltas only,
    direction in the key, full snapshot on connect.
12. **Physical properties from CAD, not just meshes** [28]. Export mass, center of mass, inertia, and joint axes and
    limits from Onshape alongside the GLB, and load the sim plant constants from that file.
13. **Sliders for error on the sim screen.** `virtual_robot` exposes random and systematic motor error and inertia as
    sliders [1] (they apply to the kinematic motor model only; the dynamic motor ignores them [5]). A "noise" panel
    in Kinetic's sim (odometry scale error, Limelight noise, battery level, added lag) would let drivers and
    programmers feel how robust AUTO is, live.
14. **Watchdog the user loop.** FTCSim freezes on `while (true)` [14]. Run each OpMode step with a time limit and
    report "loop did not return in N ms" rather than hanging.
15. **Determinism rules.** One physics thread (Webots warns multiple threads break replay [43]), a fixed step, a
    seeded random source, and no wall clock anywhere in robot code (`virtual_robot`'s `getRuntime()` uses wall clock
    [4]; Queen Bee's clock interface already avoids this).

**What not to copy:** velocity-servo drive motors (Team 6448 [21], Synthesis [29], `virtual_robot` MecanumBot [3])
for anything tuned in sim; ideal torque sources without back-EMF (Gazebo [37]); translating Java to JavaScript to run
it (VRS [17]) instead of running the real JVM code.

---

## 11. What I could not confirm

- `virtual_robot`'s license name (a LEGAL folder exists) [1].
- How VRS's Java library talks to Unity (no socket code found in the files read) [19]; what VRS's TFJS detector
  detects [17]; whether VRS uses PhysX wheel colliders.
- FTCSim's engine beyond the Michigan page's "Unity" [14]; VEXcode VR's engine; a VEX statement that the VR robot
  ignores friction (a search summary said so, but I could not open the source).
- MeepMeep's playback method (kinematic is very likely but not read in source; the GitHub API was rate-limited).
- The Team 6448 docs site (`docs.ftcsimulator.com`) now redirects to an unrelated parked page; I did not follow it.
- Modern Gazebo's default step size (secondary source only).
- Any FIRST team using MuJoCo or Isaac Sim (none found).
- Real goBILDA rotor inertia (needed for item 2).

---

## Sources

1. virtual_robot README: https://github.com/Beta8397/virtual_robot
2. virtual_robot `DynamicMecanumBase.java`: https://raw.githubusercontent.com/Beta8397/virtual_robot/master/Controller/src/virtual_robot/robots/classes/DynamicMecanumBase.java
3. virtual_robot `MecanumPhysicsBase.java`: https://raw.githubusercontent.com/Beta8397/virtual_robot/master/Controller/src/virtual_robot/robots/classes/MecanumPhysicsBase.java
4. virtual_robot `VirtualRobotController.java`: https://raw.githubusercontent.com/Beta8397/virtual_robot/master/Controller/src/virtual_robot/controller/VirtualRobotController.java
5. virtual_robot `DcMotorDynImpl.java`: https://raw.githubusercontent.com/Beta8397/virtual_robot/master/Controller/src/com/qualcomm/robotcore/hardware/DcMotorDynImpl.java
6. virtual_robot `DcMotorExDynImpl.java`: https://raw.githubusercontent.com/Beta8397/virtual_robot/master/Controller/src/com/qualcomm/robotcore/hardware/DcMotorExDynImpl.java
7. virtual_robot `MotorType.java`: https://raw.githubusercontent.com/Beta8397/virtual_robot/master/Controller/src/com/qualcomm/robotcore/hardware/configuration/MotorType.java
8. virtual_robot `CommonOdometry.java`: https://raw.githubusercontent.com/Beta8397/virtual_robot/master/Controller/src/com/qualcomm/hardware/CommonOdometry.java
9. virtual_robot `GoBildaPinpointDriver.java`: https://raw.githubusercontent.com/Beta8397/virtual_robot/master/Controller/src/com/qualcomm/hardware/gobilda/GoBildaPinpointDriver.java
10. virtual_robot `AprilTagProcessor.java`: https://raw.githubusercontent.com/Beta8397/virtual_robot/master/Controller/src/org/firstinspires/ftc/vision/apriltag/AprilTagProcessor.java
11. virtual_robot `Decode.java`: https://raw.githubusercontent.com/Beta8397/virtual_robot/master/Controller/src/virtual_robot/games/Decode.java
12. virtual_robot `VirtualBot.java`: https://raw.githubusercontent.com/Beta8397/virtual_robot/master/Controller/src/virtual_robot/controller/VirtualBot.java
13. vr_physics README: https://github.com/beta8397/vr_physics
14. Michigan FTC Springboard, simulators: https://mi-ftc.github.io/springboard/simulators.html
15. FTCSim: https://ftcsim.org
16. Virtual-FTC org: https://github.com/Virtual-FTC
17. VRS documentation repo: https://github.com/Virtual-FTC/VRS-Documentation
18. VRS guidebook, simulation: https://vrs-book-complete.gitbook.io/virtual-robot-simulator-official-guidebook/programming/simulation
19. VRS legacy `DcMotorImpl.java`: https://raw.githubusercontent.com/Virtual-FTC/Advanced-Robot-Controller-master/master/RobotCore/src/main/java/com/qualcomm/robotcore/hardware/DcMotorImpl.java
20. Team 6448 FTCSimulator: https://github.com/jesuitbluejays/FTCSimulator
21. Team 6448 `WebotsDcMotorImpl.java`: https://raw.githubusercontent.com/jesuitbluejays/FTCSimulator/main/WebotsFTCController/src/org/ftc6448/simulator/webots/WebotsDcMotorImpl.java
22. Team 6448 `OpModeController.java`: https://raw.githubusercontent.com/jesuitbluejays/FTCSimulator/main/WebotsFTCController/src/org/ftc6448/simulator/webots/OpModeController.java
23. Codeberg fork: https://codeberg.org/shoybot/FTC-Simulator
24. Team 6448 simulator page: https://ftcsimulator.pages.dev
25. Emma's FTC Sim: https://hi-its-emma.itch.io/ftc-sim
26. Hack Club Stardance FTC Simulator: https://stardance.hackclub.com/projects/28321
27. Telemark simulator: https://sharpfacerobotics.github.io/telemark/simulator
28. Synthesis repo: https://github.com/Autodesk/synthesis
29. Synthesis `WheelDriver.ts`: https://raw.githubusercontent.com/Autodesk/synthesis/dev/fission/src/systems/simulation/driver/WheelDriver.ts
30. Synthesis about: https://synthesis.autodesk.com/about
31. Synthesis code simulation codelab: https://synthesis.autodesk.com/codelab/CodeSimulationCodelab/
32. MeepMeep (rh-robotics): https://github.com/rh-robotics/MeepMeep
33. MeepMeep (original): https://github.com/NoahBres/MeepMeep
34. VEXcode VR robot features: https://kb.vex.com/hc/en-us/articles/360041778591
35. VEX VR educators page: https://kb.vex.com/hc/en-us/articles/10237033931028
36. VEXcode VR product page: https://www.vexrobotics.com/vexcode-vr
37. WPILib Gazebo `dc_motor.cpp` (v2020.3.2): https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2020.3.2/simulation/frc_gazebo_plugins/src/dc_motor/cpp/dc_motor.cpp
38. WPILib `frc_gazebo_plugins` (v2020.3.2): https://github.com/wpilibsuite/allwpilib/tree/v2020.3.2/simulation/frc_gazebo_plugins
39. WPILib `simulation` folder on main: https://github.com/wpilibsuite/allwpilib/tree/main/simulation
40. WPILib HALSim WebSocket protocol: https://raw.githubusercontent.com/wpilibsuite/allwpilib/main/simulation/halsim_ws_core/doc/hardware_ws_api.md
41. FRCSim intro (unofficial WPILib dev guide): https://petermitrano.github.io/WPILib_Developers_Guide/tutorials/FRCSim/intro_to_frcsim.html
42. Webots Motor reference: https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/motor.md
43. Webots WorldInfo reference: https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/worldinfo.md
44. Webots Camera reference: https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/camera.md
45. Webots InertialUnit reference: https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/inertialunit.md
46. MuJoCo XML reference (option/timestep, integrator): https://mujoco.readthedocs.io/en/stable/XMLreference.html
47. mjlab actuators (MuJoCo dcmotor, PD, delays): https://mujocolab.github.io/mjlab/main/source/actuators.html
48. Gazebo Sim physics: https://gazebosim.org/api/sim/8/physics.html
49. Isaac Sim AprilTag tutorial: https://docs.isaacsim.omniverse.nvidia.com/4.5.0/ros_tutorials/tutorial_ros_apriltag.html
50. NVIDIA Isaac Sim: https://developer.nvidia.com/isaac-sim
51. goBILDA 5203 312 RPM motor: https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-19-2-1-ratio-24mm-length-8mm-rex-shaft-312-rpm-3-3-5v-encoder/
52. MathWorks, VEX with Simulink and Gazebo: https://in.mathworks.com/help/rtw/vexv5/ug/simulate-vex-simulink-gazebo.html
53. VirtualVEX: https://sourceforge.net/projects/virtualvex/
54. VRS site: https://vrobotsim.com
