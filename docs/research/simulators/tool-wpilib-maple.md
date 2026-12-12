# Tool notes: WPILib simulation and maple-sim

Research for Queen Bee's desktop match simulator and its Kinetic integration. Read on 2026-12-11 from the source on
GitHub (read only, nothing cloned or run), the official docs, and one Chief Delphi thread. Every claim has a link.
**[UNVERIFIED]** marks things I could not confirm. **[ANALYSIS]** marks my own math or judgment, not a source's.

This adds to `docs/design/notes-kinetic.md` (sections 10 and 14) and `notes-practice-shooting.md`, which already
cover Kinetic's own sim plants, its pinhole Limelight sim, `KineticPoseEstimator`, the clock hook, and Queen Bee's
RK4 ball-flight model. This file does not repeat those. It explains the exact math WPILib and maple-sim use, so
Queen Bee can copy the ideas (not the code, see "Licenses").

---

## Step 1. What these tools are

### WPILib simulation

| Item | Answer |
|---|---|
| What | The simulation half of WPILib, the official FRC software library. It has physics "plant" classes, a desktop HAL (hardware layer) that fakes every device, a sim GUI, and hooks to step time. |
| Who | WPILib Suite, a volunteer group working for *FIRST*. |
| Repo | https://github.com/wpilibsuite/allwpilib (all Java, C++, and Python code; sim classes in `wpilibj/.../simulation/`, math in `wpimath/`). |
| Docs | https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/index.html |
| License | BSD-style "WPILib License" (redistribution allowed with the copyright notice). https://github.com/wpilibsuite/allwpilib/blob/main/LICENSE.md |
| Tech | Java 17 (2026), C++, Python (RobotPy). Matrix math on EJML in Java and Eigen in C++. The 2027 line moves to Java 25. |
| Status | Very active. Stable `v2026.2.1` (2026-01-16); `v2027.0.0-alpha-8` (2026-10-30). https://github.com/wpilibsuite/allwpilib/releases |
| 2027 changes that matter here | Packages renamed `edu.wpi.first` to `org.wpilib` (alpha 5); `LinearSystemId` is now `Models`; an FTC-style **OpMode framework** (alpha 5); **FTC field images and JSON** (Into The Deep, DECODE); **`TwoDeadWheelOdometry`** and `TwoDeadWheelPoseEstimator` (alpha 7); REV **Expansion Hub** motor and servo classes for Systemcore; `getMotorCurrent()` and `getSupplyCurrent()` on every sim; Java 25. https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html |

Sim parts, by layer:
- **Plants (physics):** `LinearSystemSim` (base), `DCMotorSim`, `FlywheelSim`, `ElevatorSim`, `SingleJointedArmSim`,
  `DifferentialDrivetrainSim`, `BatterySim`. There is **no swerve or mecanum drivetrain sim** in WPILib; the docs say
  swerve sim has no ETA. https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/physics-sim.html
- **Device sims:** `EncoderSim`, `PWMSim`, `DutyCycleEncoderSim`, `DriverStationSim`, `RoboRioSim` (2026) or
  `SystemcoreSim` (2027), `OnboardIMUSim` (2027), `SimDeviceSim` (vendor devices). They write fake values into the
  HAL so the robot code reads them exactly as it reads real hardware.
- **Time:** `SimHooks.pauseTiming()`, `stepTiming(seconds)`, `resumeTiming()`.
  https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/simulation/SimHooks.java
- **Views:** the sim GUI (Glass-based: NetworkTables, DS control, keyboard joysticks, `Field2d`, `Mechanism2d`).
  https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/simulation-gui.html
- **External hookups:** HAL sim extensions `halsim_gui`, `halsim_ds_socket`, `halsim_ws_server` and
  `halsim_ws_client` (a WebSocket protocol for outside simulators), `halsim_xrp`.
  https://github.com/wpilibsuite/allwpilib/tree/main/simulation

### maple-sim

| Item | Answer |
|---|---|
| What | A Java library that adds a 2D rigid-body physics engine (dyn4j) under WPILib sim: swerve drive with tire forces, collisions with field walls, other robots, and game pieces, intake and projectile models, and per-season arenas with scoring. |
| Who | Shenzhen Robotics Alliance, FRC 5516 "Iron Maple"; started by one student (forum name catrix). 2026 release mainly by a contributor (twisterjafla). |
| Repo | https://github.com/Shenzhen-Robotics-Alliance/maple-sim (code in `project/src/main/java/org/ironmaple/`). |
| Docs | https://shenzhen-robotics-alliance.github.io/maple-sim/ |
| License | BSD-3-Clause; dyn4j is bundled under its own license (`LICENSE-Dyn4j.md` in the repo). |
| Tech | Java 17, WPILib 2026.2.1, dyn4j (2D physics). Arenas for 2024 Crescendo, 2025 Reefscape, 2026 Rebuilt, and an "evergreen" empty field. |
| Status | Beta. Newest pre-release `v0.4.0-beta` (2026-01-17, "2026 Rebuilt Game Release (Beta)"); latest stable release, the one GitHub marks "Latest", is `v0.3.14` (August 20; the page shows no year, most likely 2025 [inferred]). Last push 2026-07-08; about 119 stars. Active but small. The analysis in this file reads the `main` branch source (all code links are `blob/main`), which is closer to the v0.4.0 pre-release than to v0.3.14. https://github.com/Shenzhen-Robotics-Alliance/maple-sim/releases |
| Announcement | Chief Delphi, Oct 2024: https://www.chiefdelphi.com/t/maple-sim-alpha-bringing-robot-simulations-to-the-next-level-with-physics-engines/473238 |

**Important for an FTC team:** neither tool runs FTC SDK code, and maple-sim only has swerve. What transfers is
the math and the structure, which a plain-JVM Queen Bee sim can copy. The `wpimath` jar itself can also be used on
the desktop side of the sim (it is a normal Java library). Using it **on the Control Hub** is a different question:
the 2027 line needs Java 25, which the FTC Android toolchain cannot run, and some `wpimath` calls go through native
JNI libraries **[UNVERIFIED for Android]**. Rule of thumb: robot code keeps its own small math; the sim may use
`wpimath` 2026 (Java 17) for checking.

---

## Step 2. How they handle each topic

### 2.1 Physics: the motor model (both tools share it)

Both tools model every motor with WPILib's `DCMotor`, a brushed-DC model with one resistance and two constants.
https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/system/DCMotor.java

From the four datasheet numbers (stall torque, stall current, free current, free speed at a nominal voltage) and the
number of motors `n` (torque and currents are multiplied by `n`):

```
R  = V_nom / I_stall                       (winding resistance, ohms)
Kv = w_free / (V_nom - R * I_free)         (rad/s per volt)
Kt = T_stall / I_stall                     (N·m per amp)

current  I = V/R - w/(Kv*R)                (w = motor shaft speed, rad/s)
torque   T = Kt * I
voltage  V = w/Kv + R*T/Kt
speed    w = V*Kv - R*Kv*T/Kt
```

`withReduction(G)` makes a "geared motor": stall torque times G, free speed divided by G, currents unchanged.

The catalog is FRC only (CIM, NEO, NEO 550, Vortex, Falcon, Kraken X60/X44, Minion, 775pro, and others); for
example, in the released 2026 line (tag v2026.1.1) `getKrakenX60(n)` is `12 V, 7.09 N·m, 366 A, 2 A, 6000 rpm` and
`getKrakenX60Foc(n)` is `9.37 N·m, 483 A, 2 A, 5800 rpm`
(https://github.com/wpilibsuite/allwpilib/blob/v2026.1.1/wpimath/src/main/java/edu/wpi/first/math/system/plant/DCMotor.java).
The 2027 development branch (`main`, package `org.wpilib.math.system`) has updated numbers: `7.157 N·m, 374.4 A,
2 A, 6065 rpm`, and FOC `9.362 N·m, 476.1 A, 2 A, 5785 rpm`
(https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/system/DCMotor.java). **There are no goBILDA Yellow Jacket or REV
HD Hex entries.** Queen Bee builds its own from the goBILDA spec sheet (stall torque, stall current, free current,
free rpm at 12 V) the same way. Kinetic's sim already has a motor catalog (notes-kinetic section 14); the gain from
WPILib is the exact derivation above, which turns four spec numbers into R, Kv, and Kt.

**Stator current vs. supply current (new in 2027, already in maple-sim).** The formula above is the current in the
motor windings (stator). The battery sees less when the controller is not at full duty:

```
I_supply = I_stator * (V_applied / V_battery)
```

This is energy balance: battery power in equals motor electrical power. WPILib 2027 `getSupplyCurrent()` and
maple-sim `MapleMotorSim.getSupplyCurrent()` both use exactly this.
https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/simulation/FlywheelSim.java
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/motorsims/MapleMotorSim.java
In 2026, `getCurrentDrawAmps()` returned stator current times `sign(V)`, which overstates battery draw at low duty.
https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/simulation/FlywheelSim.java

### 2.2 Physics: WPILib plants and integrators

**Linear plants.** Every 1-motor mechanism is a linear state-space model `dx/dt = A x + B u`, `y = C x + D u`
(`u` = volts). The factories (2027 `Models`, 2026 `LinearSystemId`) build A and B from physics or from SysId gains:
https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/system/Models.java

| Plant | State | A | B |
|---|---|---|---|
| Flywheel, physical (`angularVelocityFromPhysicalConstants(motor, J, G)`) | w | `-G² Kt / (Kv R J)` | `G Kt / (R J)` |
| Flywheel, from SysId (`angularVelocityFromSysId(kV, kA)`) | w | `-kV/kA` | `1/kA` |
| Elevator (`linearPositionFromPhysicalConstants(motor, m, r, G)`) | [x, v] | `[[0,1],[0, -G² Kt/(R r² m Kv)]]` | `[0, G Kt/(R r m)]` |
| Arm or turret (`angularPositionFromPhysicalConstants`) | [θ, w] | `[[0,1],[0, -G² Kt/(Kv R J)]]` | `[0, G Kt/(R J)]` |
| Differential drive | [vL, vR] | `(1/m ± rb²/J) * C1`, `C1 = -G² Kt/(Kv R r²)` | same pattern with `C2 = G Kt/(R r)` |

The SysId form is the key link between tuning and sim: **if you measured kV and kA on the real mechanism, the sim
plant is just `A = -kV/kA`, `B = 1/kA`.** No motor datasheet needed.

**How a linear plant steps (`LinearSystemSim.update(dt)`).** It does not use Euler or RK4. It uses the exact
zero-order-hold discretization (it assumes the voltage is constant during the step):

```
[[A, B], [0, 0]] * dt  --matrix exponential-->  [[Ad, Bd], [0, I]]
x[k+1] = Ad x[k] + Bd u[k]
```

https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/system/Discretization.java
https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/system/LinearSystem.java
This is exact for any `dt`, so a 20 ms step is not a source of error. Then it adds Gaussian noise to the output `y`
using the per-output standard deviations passed to the constructor (`measurementStdDevs`).
https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/simulation/LinearSystemSim.java
`setInputVoltage(v)` clamps to the present simulated battery voltage.

**Nonlinear plants use adaptive Dormand-Prince (RKDP).** When gravity or geometry makes the model nonlinear, the sim
overrides `updateX` and integrates with `NumericalIntegration.rkdp` (a 7-stage, order 5(4) Runge-Kutta). It takes a
trial step `h`, estimates the error from the difference of the 5th- and 4th-order answers, accepts the step only if
the error is at most `1e-6`, and picks the next step as `h = min(0.9 h (maxError/error)^0.2, time left)`. A plain
`rk4` is also in the same file.
https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/system/NumericalIntegration.java

| Sim | Extra physics in `updateX` | Hard stops |
|---|---|---|
| `ElevatorSim` | adds `-9.8 m/s²` to the acceleration if gravity is on | if the new height passes min or max: set height to the limit **and velocity to 0** |
| `SingleJointedArmSim` | adds `alpha = (3/2) * (-9.8) * cos(θ) / L` (uniform rod pivoting at one end); `estimateMOI(L, m) = m L²/3` | same: angle to the limit, velocity to 0 |
| `DifferentialDrivetrainSim` | 7 states `[x, y, θ, vL, vR, dL, dR]`; `dx = v cosθ`, `dy = v sinθ`, `dθ = (vR - vL)/(2 rb)`; wheel speeds from the linear model, scaled for a gear shift by `(Gnew/Gold)²` on A and `Gnew/Gold` on B | none (no walls) |

https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/simulation/ElevatorSim.java
https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/simulation/SingleJointedArmSim.java
https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/simulation/DifferentialDrivetrainSim.java

The "clamp position and zero velocity" hard stop is a perfectly inelastic stop with no bounce and no impact force. It
matches Queen Bee's "hard stops only" rule well enough for control testing. It does not model the impact current
spike or a stalled motor pushing on the stop **[ANALYSIS]**: at the stop, the motor still draws
`I = V/R` (stall) every step because velocity is 0, which is actually the right current for a stalled motor.

**Not modeled by WPILib plants:** friction (no `kS`), backlash, belt stretch, wheel slip, voltage sag inside the
step, motor heating, and sensor delay. The online tuning simulators add delay and gearbox loss separately (2.5).

### 2.3 Physics: maple-sim's rigid-body world

**Engine and timing.** One dyn4j `World` with **gravity set to zero** because the world is a top-down 2D plane.
Each robot loop (`SimulatedArena.simulationPeriodic()`) runs **5 sub-ticks**, so `dt = 0.020/5 = 4 ms`. Each
sub-tick runs, in order: battery update; every drivetrain's forces; projectile updates; `world.step(1, dt)`;
intakes remove captured pieces; custom sims; scoring. It times itself and publishes `Dyn4jEngineCPUTimeMS`.
`overrideSimulationTimings(period, subTicks)` changes both.
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/SimulatedArena.java

**Field.** Walls are dyn4j line segments and rectangles with infinite mass (`FieldMap.addBorderLine`,
`addRectangularObstacle`). The chassis is one rectangle body (bumper size) with linear and angular damping `0.1`.
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/drivesims/AbstractDriveTrainSimulation.java

**Per-motor step (`MapleMotorSim.update`, `SimMotorState.step`).** Semi-implicit Euler at 4 ms:
1. Controller turns the request into applied volts, clamped to `±V_battery`.
2. `I_stator = DCMotor current at (mechanism speed × gearing, V_applied)`.
3. `w += (Kt I G) / J_load * dt`.
4. Coulomb friction: `dw = -sign(w) * T_friction / J * dt`; if that would flip the sign of `w`, set `w = 0`
   (so friction can stop the motor but never push it backward).
5. `θ += w * dt`, then clamp to hardware limits (velocity to 0).
`T_friction` is set from a "friction voltage": `T_f = Kt * (V_f / R)`, which is the same idea as SysId's `kS`.
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/motorsims/SimMotorState.java
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/motorsims/SimMotorConfigs.java

**Per-swerve-module tire force (`SwerveModuleSimulation`).** For each module each sub-tick:
```
N_module   = robot weight / number of modules
F_grip     = mu * N_module                          (mu per tread: neoprene 1.426, blue nitrile 1.542, VEX Grip V2 1.916)
F_wheel    = T_wheel / r_wheel                       (T_wheel from the motor model, minus friction)
skidding   = |F_wheel| > F_grip   ->  F_wheel = sign * F_grip
wheel speed (no skid) = (ground velocity of the module point · wheel direction) / r     (the encoder follows the floor)
wheel speed (skid)    = average of that and the motor's own equilibrium speed at the capped torque
```
The module force is applied to the chassis body at the module's position, so dyn4j produces the right yaw torque.
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/drivesims/SwerveModuleSimulation.java
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/drivesims/COTS.java

**Chassis "scrub" friction (`SwerveDriveSimulation.simulateChassisFrictionForce`).** Wheels cannot slide sideways
freely, so maple-sim adds a force that pulls the chassis velocity toward the velocity the wheels "want" (forward
kinematics of the module states):
```
dv        = (module-implied chassis velocity) - (actual chassis velocity), in field frame
F_scrub   = min(3.0 * F_grip_total * |dv|, F_grip_total) in the direction of dv
F_turn    = m * |v| * (rate of change of the velocity heading)     (centripetal, 90° to the motion)
F_total   = clamp(F_scrub + F_turn, magnitude <= F_grip_total)
T_grip    = F_grip_module * (module distance from center) * (number of modules)
torque    = sign(dω) * min(1.0 * T_grip * |dω|, T_grip),  dω = module-implied ω - actual ω
            and if both desired and actual spin are under 1-2 % of max, set ω = 0
```
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/drivesims/SwerveDriveSimulation.java

The gains `3.0` and `1.0` and the tread mu values are hand-tuned. Asked how the grip numbers were found, the author
replied "It's just a guess," then explained they were tuned against two driver-practice logs.
https://www.chiefdelphi.com/t/maple-sim-alpha-bringing-robot-simulations-to-the-next-level-with-physics-engines/473238
**Not modeled:** weight transfer (all modules carry equal normal force), chassis tilt, bumper compliance, and anything
3D. Collisions are 2D rigid contacts.

**Game pieces on the floor.** Each is a dyn4j body (`GamePieceOnFieldSimulation`): friction `0.8`, restitution per
piece, bounce threshold `0.2 m/s`, density from mass/area, linear and angular damping, `setBullet(true)` (continuous
collision detection so fast pieces do not tunnel through walls). The 2026 FUEL ball is a 7.5 cm-radius circle,
0.5 lb, linear damping 1.8, angular damping 5, restitution 0.8.
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/gamepieces/GamePieceOnFieldSimulation.java
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/seasonspecific/rebuilt2026/RebuiltFuelOnField.java

**Intake (`IntakeSimulation`).** A rectangle **fixture attached to the chassis body** on one side (`FRONT`, `BACK`,
`LEFT`, `RIGHT`), width as given and a thin depth (default 2 cm, "over the bumper" style extends it). A dyn4j
`ContactListener` catches any piece of the right type touching it while the intake is running and the count is below
`capacity` (max 100); captured pieces are removed from the world at the end of the sub-tick.
`obtainGamePieceFromIntake()` hands one to the shooter.
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/IntakeSimulation.java

**Projectiles (`GamePieceProjectile`).** Not a physics-engine body. Closed-form flight with **no drag** and
`GRAVITY = 11 m/s²` on purpose; the source comment says the larger value looked more realistic, "possibly due to the
ignoring of air drag."
```
launch ground velocity = chassis velocity + ω × (shooter offset rotated to field) + v_shot cos(pitch) along shooter yaw
z(t) = z0 + v_shot sin(pitch) t - ½ g t²
```
At launch it precomputes the whole path in **20 ms steps**, checks if any point lands inside the target's tolerance
box (default ±0.2 m each axis), stores the hit time, and sends the point list to a display callback (for
AdvantageScope). When the piece falls below a "touch ground" height (3 in for FUEL) it can turn back into a floor
body. Goals check position (sphere or box), and optional velocity and rotation rules; the 2026 HUB re-emits scored
FUEL from one of four exits with random spread, matching the real game.
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/gamepieces/GamePieceProjectile.java
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/seasonspecific/rebuilt2026/RebuiltHub.java
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/Goal.java

Queen Bee's RK4 drag-and-Magnus model is far ahead of this. What is worth copying is the **life cycle**: a piece is
either a floor body, inside a robot (a counter), or in flight (an analytic or RK4 path), and the sim moves it between
those three states. That keeps thousands of balls cheap, because only floor pieces are physics bodies.

**Opponent robots.** Extra drivetrains in the same world, either joystick-driven for defense practice or following
PathPlanner paths using their **true** sim pose. Parked off-field ("queening") when idle to save CPU.
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/docs/simulating-opponent-robots.md

### 2.4 3D CAD, robot poses, and mechanism motion

Neither tool renders 3D. They **publish poses**; a viewer draws them.
- **`Field2d`** publishes robot and object poses for the sim GUI and dashboards.
- **`Mechanism2d`** is a stick figure: `new Mechanism2d(w, h)`, `getRoot(name, x, y)`, then `append(new
  MechanismLigament2d(name, length, angleDeg, lineWidth, color))`; call `setAngle()` and `setLength()` every loop and
  send it with `SmartDashboard.putData`. Angles are relative to the parent, counterclockwise positive. AdvantageScope
  can show it in 2D or 3D. https://docs.wpilib.org/en/stable/docs/software/dashboards/glass/mech2d-widget.html
- **maple-sim** publishes `Pose3d` arrays (game pieces, projectile paths, goal positions) as WPILib structs over
  NetworkTables, for example `/SmartDashboard/MapleSim/Goals/BlueHub`, and the projectile path callback. The 3D robot
  CAD and articulated parts are drawn by AdvantageScope (see `tool-advantagescope.md`).
  https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/seasonspecific/rebuilt2026/RebuiltHub.java

So the pattern is: **physics owns the true pose of each part; the robot code publishes its believed pose; the viewer
draws both.** maple-sim keeps the two apart on purpose: `getSimulatedDriveTrainPose()` (truth) versus the odometry
the robot code computes from noisy simulated sensors.

### 2.5 Trajectories and motion (velocity, acceleration, jerk) optimization

WPILib has three tools. None limits jerk.

**`TrapezoidProfile`**: max velocity and max acceleration, bang-coast-bang. Several fixes in 2027 alphas.
https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/trajectory/TrapezoidProfile.java

**`ExponentialProfile`**: a profile that respects the **motor's** limit instead of a fixed acceleration. The model is
`dv/dt = A v + B u` with `|u| <= U_max` (from `fromCharacteristics(U_max, kV, kA)`: `A = -kV/kA`, `B = 1/kA`). Full
voltage gives the fastest physically possible move: acceleration is high at rest and falls as speed rises. Closed
forms it uses:
```
v(t) = (v0 + B u/A) e^(A t) - B u/A
x(t) = x0 + (-B u t + (v0 + B u/A)(e^(A t) - 1)) / A
t to reach v:  t = ln((A v + B u)/(A v0 + B u)) / A
```
It solves for the switch point where the full-forward and full-reverse arcs meet.
https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/trajectory/ExponentialProfile.java
**[ANALYSIS]** This is the better profile for FTC motors (lift, turret, flywheel spin-up), because a 12 V FTC
motor's acceleration really does fade with speed; a trapezoid either wastes time at low speed or asks for
acceleration the motor cannot give near top speed. Use about 10 to 11 V as `U_max` to keep headroom for feedback.

**Spline trajectories** (`DrivetrainSplineTrajectoryGenerator` and `...Parameterizer`, renamed in 2027 alpha 7):
1. Quintic or cubic Hermite splines through waypoints.
2. Recursive subdivision until each piece is under `0.127 m` along, `0.00127 m` across, and `0.0872 rad` of turn.
   https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/spline/SplineParameterizer.java
3. **Forward pass:** `v_i = min(v_max, sqrt(v_{i-1}² + 2 a_max ds), every constraint's max velocity)`.
4. **Backward pass:** from the end, `v_i = min(v_i, sqrt(v_{i+1}² - 2 a_min ds))`.
5. Integrate time per segment from `v² = v0² + 2 a ds`.
Constraints available: centripetal acceleration, max velocity, mecanum, swerve, and differential kinematics,
differential voltage, and elliptical or rectangular regions.
https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/trajectory/DrivetrainSplineTrajectoryParameterizer.java
Kinetic's `KineticTrajectoryGenerator` already does a forward and backward pass (notes-kinetic section 7), so this is
a check, not new. **The new piece for Kinetic is the `MecanumDriveKinematicsConstraint` idea:** at each sample,
compute the four wheel speeds and scale the chassis speed down until the fastest wheel is under its max.

**Jerk.** No jerk-limited (S-curve) profile in WPILib. Teams use `SlewRateLimiter` (a rate limit on a signal) as a
rough stand-in. **[ANALYSIS]** For Queen Bee, a jerk limit matters mostly for the shooter turret and lift (ball
settling and belt slap), and can be added as a slew limit on the profile's acceleration.

**True optimization (2027 alphas).** `wpimath` now ships Sleipnir, a nonlinear optimizer, with reverse-mode
autodiff (`Variable`, `Gradient`, `Jacobian`, `Hessian`) and an **`OCP` (optimal control problem)** class: you give
the dynamics `dx/dt = f(x, u)`, the number of steps, and constraints; it transcribes the problem by direct
transcription, direct collocation, or single shooting (explicit ODEs integrated with RK4) and solves it. There is
also `SimulatedAnnealing` and `Multistart`. This is the same solver family Choreo uses for time-optimal paths and
that FRC 5987 used for its shot surface (notes-practice-shooting section 1).
https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/optimization/OCP.java
**[ANALYSIS]** Queen Bee's offline shot-surface builder (a laptop job) could use this instead of a hand-written
secant search, if the team is willing to depend on the 2027 jar on the laptop only.

### 2.6 PID tuning and optimization

**SysId fits feedforward by ordinary least squares (OLS).** Two test types per direction: quasistatic (slow voltage
ramp, so acceleration is near zero) and dynamic (a voltage step). The ODE fitted for a simple motor or drivetrain:
```
dv/dt = α v + β u + γ sign(v)        ->   kS = -γ/β,  kV = -α/β,  kA = 1/β
elevator adds a constant δ           ->   kG = -δ/β
arm adds δ cos(θ) + ε sin(θ)         ->   handles an encoder zero that is not level
```
https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/docs/ols-derivations.md
The feedforward forms (simple, elevator, arm) are listed at
https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/introduction.html

**SysId computes PID gains with LQR, then corrects for delay.** `FeedbackAnalysis.cpp` builds the plant from kV and
kA, solves a `LinearQuadraticRegulator` (discrete algebraic Riccati equation, `DARE`), and calls `LatencyCompensate`
with the loop period and the measurement delay. The Java version:
```
K_delayed = K * (Ad - Bd K)^(delay / dt)
```
https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/cpp/analysis/FeedbackAnalysis.cpp
https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/controller/LinearQuadraticRegulator.java
LQR weights follow "Bryson's rule": you give the largest acceptable error per state and the largest acceptable
voltage, and Q and R are one over those values squared **[UNVERIFIED in this pass; standard in WPILib docs]**.

**Tuning teaching sims.** The WPILib docs embed browser simulations for flywheel, turret, and arm tuning. The flywheel
plant is the `SimpleMotorFeedforward` model plus sensor delay and gearbox loss, with a ball "shot" as a short load at
about 5 s. The recommended order: feedforward (`kV`) first, then add `kP`; pure PID cannot hold a flywheel at speed;
bang-bang works but oscillates from loop delay.
https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/tuning-flywheel.html

**maple-sim** has no tuner. It lets you plug in the vendor's own sim controllers (CTRE Phoenix 6 and REV SparkSim
run their closed-loop and current-limit logic in sim) through the `SimulatedMotorController` interface.
https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/simulation/simulation-intro.html
https://docs.revrobotics.com/revlib/spark/sim/revlib-simulation-feature-overview

### 2.7 Current, current limits, battery sag, and brownout

**WPILib `BatterySim`:** one internal resistance.
```
V_loaded = max(0, V_nominal - R_internal * sum(currents))     default V_nominal = 12 V, R_internal = 0.02 ohm
```
You pass every sim's current, then write the result to `RoboRioSim.setVInVoltage` (2026) or
`SystemcoreSim.setVInVoltage` (2027); every sim's `setInputVoltage` then clamps to that voltage on the next loop.
https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/simulation/BatterySim.java
The new voltage only affects the **next** loop (a one-loop lag), which is fine at 20 ms **[ANALYSIS]**.

**maple-sim `SimulatedBattery`:** the same formula, but with `V_nominal = 13.5 V`, a **50-sample moving average** of
total current (50 sub-ticks at 4 ms is 0.2 s), sums **supply** current (not stator), runs every sub-tick, and clamps
at the roboRIO brownout voltage with an error message.
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/motorsims/SimulatedBattery.java
Real roboRIO 2 brownout: stage 2 at 6.75 V by default (configurable); outputs disabled until voltage is back above
7.5 V. https://docs.wpilib.org/en/stable/docs/software/roborio-info/roborio-brownouts.html

**Current limits.** WPILib plants have none (the motor controller does that). maple-sim's `GenericMotorController`
copies how smart controllers act:
```
I_req = DCMotor current at (encoder speed, V_requested)
if |I_req| > 1.2 * I_limit:            (20% tolerance before acting)
    V = DCMotor voltage for torque Kt * I_limit at this speed     ->  V = w/Kv + R * I_limit
V = the smaller magnitude of V and V_requested; then zero V if past a software limit in that direction
```
Default limit 150 A.
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/motorsims/SimulatedMotorController.java
The swerve config also uses the stator limit to compute the real max acceleration. Per module,
`F = min(Kt * I_limit * G / r, 9.8 * m / n * mu)` (current-limited thrust or traction, whichever is lower), and
`a_max = n * F / m`.
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/drivesims/configs/SwerveModuleSimulationConfig.java

**For FTC [ANALYSIS]:** a REV hub motor port has no smart stator current limit like a Talon. If Queen Bee does a
software current limit (for example, an intake that backs off on a jam, or a lift that caps duty near a hard stop),
the sim should run **the same function** the robot runs, fed by the sim's stator current. The NiMH FTC battery's
internal resistance is much higher than an FRC lead-acid's 0.02 ohm; measure it (voltage drop divided by current
step) instead of using WPILib's default **[UNVERIFIED value]**.

### 2.8 Robot loop time and slowdowns

**How `TimedRobot` schedules (2027 code).** A priority queue of callbacks with expiration times, driven by a HAL
notifier alarm. After each run:
```
next_expiration += period + floor((loop_start - next_expiration) / period) * period
```
So a late loop does **not** run several times quickly to "catch up"; it skips the missed slots and stays on the
original 20 ms grid. https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/internal/PeriodicPriorityQueue.java
`addPeriodic(callback, period, offset)` adds faster loops (for example a 5 ms control loop) on the same grid.
https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/framework/TimedRobot.java

**Overrun detection.** `IterativeRobotBase` starts a `Watchdog` with the loop period, calls `addEpoch("name")` after
each stage (`robotPeriodic()`, `simulationPeriodic()`, and so on), and if the loop ran long it prints every epoch's
time and raises the alert `Loop time of 0.02s overrun`. Epoch times are integer nanoseconds in 2027.
https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/framework/IterativeRobotBase.java
https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/system/Watchdog.java

**Sim time.** By default, sim runs in real time. For tests, `SimHooks.pauseTiming()` then `stepTiming(0.02)` moves
the fake clock exactly one loop, so tests are deterministic and can run faster than real time.
https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/simulation/SimHooks.java
Kinetic's `KineticCommands.setClock` is the same idea (notes-kinetic section 14).

**Sim does not model loop slowdown itself.** The physics step uses a fixed `dt` (0.020 or 4 ms) no matter how long
the robot code took on the laptop. maple-sim measures and publishes its own CPU time per loop so you can see if the
physics engine is the slow part. Vendor sims (CTRE) simulate CAN signal update delay
(https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/simulation/simulation-intro.html).

**[ANALYSIS] for Queen Bee.** FTC OpModes are not fixed-period: the loop runs as fast as hub reads allow, so `dt`
varies. A sim that always uses 20 ms hides `dt` bugs. Copy two ideas: (1) Watchdog-style named epochs inside the loop
(publish them; Kinetic already publishes `LoopMs`, P95, and max), and (2) in sim, draw each loop's `dt` from the
measured Control Hub loop-time distribution (with rare long spikes), so controllers, the shot solver's lead time, and
odometry are tested against real jitter.

### 2.9 AprilTag alignment, odometry, and positioning

**WPILib pose estimator (exact algorithm).** `PoseEstimator` keeps a 1.5 s buffer of odometry poses with
timestamps. For each vision pose with its capture timestamp `t`:
1. Drop it if it is older than the buffer.
2. Look up the odometry pose at `t` (interpolated) and the fused estimate at `t`.
3. `error = visionPose - fusedPose(t)` as a `Transform2d`.
4. Per axis gain from the two standard-deviation sets, odometry `q = σ_odo²` and vision `r = σ_vis²`:
   `k = q / (q + sqrt(q r))` (a closed-form steady-state Kalman gain for this simple model).
5. Store a correction: `fusedPose(t) + (k_x e_x, k_y e_y, k_θ e_θ)`, tied to the odometry pose at `t`. Delete any
   newer stored corrections.
6. Every loop, the present estimate is the latest correction "replayed" forward with the odometry change since `t`.
https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/estimator/PoseEstimator.java
Since 2027 alpha 5 the correction scales a `Transform2d` instead of a `Twist2d` (changelog above). The docs advise:
very large vision heading σ (trust the gyro), small gyro heading σ, and vision x and y σ that grow with tag distance.
https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html
`KineticPoseEstimator` already has the same 1.5 s buffer and distance scaling (notes-kinetic section 10); the new
details here are the gain formula and the "delete newer corrections" rule.

**Two dead-wheel odometry (new in WPILib 2027, exactly the Pinpoint layout).**
```
dθ = gyro change
dx = (x-wheel change) + dθ * (x wheel's y offset)
dy = (y-wheel change) - dθ * (y wheel's x offset)
pose = pose ⊕ exp(Twist2d(dx, dy, dθ))         (pose exponential: assumes a constant-curvature arc)
```
https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/kinematics/TwoDeadWheelOdometry.java
`TwoDeadWheelPoseEstimator` wraps it with the same vision fusion (it copies `PoseEstimator`'s logic because the gyro
is not independent of the wheels).
https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/estimator/TwoDeadWheelPoseEstimator.java
**[ANALYSIS]** A Queen Bee sim can **invert** this to make fake Pinpoint pod counts from the true motion
(`x-wheel change = dx - dθ * offset`, and so on), then add pod scale error, pod misalignment, and gyro drift, and
let the real Pinpoint math (or a copy) produce the pose. That tests the same code path as the robot.

**maple-sim sensor error models (what makes odometry wrong in sim).**
- **Wheel slip:** encoders follow the floor while gripping and drift toward the motor's free speed while skidding
  (2.3), so slip errors appear naturally.
- **High-rate odometry:** each module and the gyro keep a queue of the last 5 sub-tick readings, so code that uses a
  fast odometry thread (Phoenix 6 style, 250 Hz here) gets 5 samples per loop with their own times.
  https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/project/src/main/java/org/ironmaple/simulation/drivesims/GyroSimulation.java
- **Gyro:** each sub-tick, `reading += N(ω, (pct * |ω|)) * dt + N(0, drift30/30 * dt)`, plus an "impact" kick of
  `1° × (|α| / 500 rad/s²)` against the angular acceleration when `|α| > 500 rad/s²` (a hit on the robot).
  Presets: Pigeon 2 `(0.5° per 30 s, 2%)`, NavX2 `(2°, 4%)`, generic `(5°, 6%)`.
  **[ANALYSIS] Caution:** the drift noise per step has σ proportional to `dt`, not `sqrt(dt)`. Over 30 s at 4 ms the
  summed σ is `drift30 * sqrt(dt/30)`, about **1.2 %** of the labeled value. A Queen Bee sim should scale random-walk
  noise with `sqrt(dt)` so its drift matches what is measured on the bench.

**AprilTag camera sim (the standard companion, PhotonVision `PhotonCameraSim`).** maple-sim's docs point to it.
Each update: check the tag faces the camera and is within range; **project the four tag corners** into the image
with OpenCV `projectPoints` (camera intrinsics plus 8 distortion coefficients); drop tags under the minimum area
(default 100 px); add **pixel noise** to the corners (`setCalibError(avg, std)`); deliver the result after a random
latency (`setAvgLatencyMs`, `setLatencyStdDevMs`) at the camera FPS (frame time is at least the exposure time); then
the normal pipeline solves PnP on the noisy corners (multi-tag uses all corners).
https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/PhotonCameraSim.java
https://github.com/PhotonVision/photonvision/blob/main/photon-lib/src/main/java/org/photonvision/simulation/SimCameraProperties.java
https://docs.photonvision.org/en/latest/docs/simulation/simulation-java.html
License: the PhotonVision repository as a whole is **GPL-3.0**, but the photon-lib simulation classes
(`PhotonCameraSim`, `SimCameraProperties`, `VisionSystemSim`) each start with an **MIT** header ("Copyright (c)
PhotonVision"), so they can be read and ported with the MIT notice kept. This matches tool-vendor-sim.md. Code
outside photon-lib (the coprocessor server, pipelines) stays GPL-3.0: ideas only.
**[ANALYSIS]** The idea Kinetic's pinhole Limelight sim may not have yet: add noise **to the corners and re-solve**,
not to the final pose. That gives pose error that grows with distance and tag angle the way real error does, and it
makes single-tag "flip" ambiguity show up, so the robot's gating code (max jump, area, ambiguity) is truly tested.

**Field layouts.** WPILib 2027 now ships FTC field images and JSON for DECODE and Into The Deep.
https://github.com/wpilibsuite/allwpilib/blob/main/fields/src/main/native/resources/org/wpilib/fields/ftc/2025-2026-decode.json
(Queen Bee uses its own measured numbers, per notes-kinetic section 14.)

### 2.10 Ways to connect an outside simulator (relevant to Kinetic gap G1)

**WPILib HAL WebSocket protocol.** Every message is one JSON object: `{"type": "...", "device": "...", "data":
{...}}`. Data keys carry direction prefixes: `<` robot output, `>` robot input, `<>` both. Only **changed** values
are sent. Default `ws://localhost:3300/wpilibws`. Examples: `{"type":"PWM","device":"1","data":{"<raw":1500}}`,
`{"type":"Encoder","device":"1","data":{">count":128,">rate":3.5}}`, plus `DriverStation` and `SimDevice`.
https://github.com/wpilibsuite/allwpilib/blob/main/simulation/halsim_ws_core/doc/hardware_ws_api.md
**[ANALYSIS]** This is a small, proven shape for "a physics process talks to robot code": a good model for the
generic team-sim host Kinetic gap G1 asks for (robot outputs one way, sensor inputs the other, deltas only).

**Expansion Hub in WPILib 2027.** `ExpansionHubMotor` reads its current and encoder from NetworkTables topics such as
`/rhsp/<usbId>/motor<ch>/current`, which suggests a sim can feed those topics directly **[UNVERIFIED how sim mode
fills them]**.
https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/hardware/expansionhub/ExpansionHubMotor.java

**The IO-layer pattern (maple-sim's recommended setup).** Each subsystem talks only to an interface
(`SubsystemIO`), with a real implementation and a sim implementation (`SubsystemIOSim` wraps the maple-sim object).
The subsystem code is identical in both. This is the AdvantageKit pattern and the same as Queen Bee's planned sim
IOs (notes-kinetic section 14).
https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/main/docs/swerve-sim-hardware-abstraction.md

---

## Licenses (what Queen Bee may copy)

- WPILib: BSD-style. Copying with the notice is allowed. Using the `wpimath` jar in the desktop sim is fine.
- maple-sim: BSD-3-Clause. Copying with the notice is allowed. dyn4j has its own license file in the repo.
- PhotonVision: the repo is GPL-3.0, but the photon-lib sim classes (`PhotonCameraSim`, `SimCameraProperties`,
  `VisionSystemSim`) carry MIT headers and can be ported with attribution (same as tool-vendor-sim.md). Everything
  else in the repo: ideas only.
- **[ANALYSIS]** Simplest path: re-derive the formulas above in Queen Bee's own code (they are physics, not
  expression), and cite the source in a comment.

---

## Most transferable ideas, ranked for Queen Bee

1. **SysId gains are the sim plant.** Fit `kS, kV, kA` (and `kG`) by OLS from quasistatic and dynamic tests on the
   flywheel, turret, and lift; the sim uses `A = -kV/kA, B = 1/kA` plus `kS` as Coulomb friction. One set of
   numbers drives feedforward, the sim, and LQR-based PID suggestions, so they cannot drift apart.
2. **Step linear parts exactly** (matrix exponential, zero-order hold) and **nonlinear parts with RK4 or RKDP at
   sub-ticks** (maple-sim: 5 per loop). Use `dt`-independent integration so the sim can run at 4x real time and
   still match.
3. **Hard stops = clamp position and zero velocity**, with the motor drawing stall current while pushing; that is
   the current signature Queen Bee's "hard stops only" mechanisms will show, and the sim should reproduce it.
4. **Track stator and supply current separately** (`I_supply = I_stator * V_applied / V_battery`), sum supply
   current into a battery model with a measured internal resistance and a short moving average, and feed the sagged
   voltage back to every motor next step. Log both currents per motor.
5. **Mecanum drive sim from maple-sim's swerve recipe:** per-wheel force from the motor model, capped by `mu N`;
   apply at the wheel position; add a scrub force that pulls chassis velocity toward the wheel-implied velocity
   (mecanum rollers make the "wheel direction" 45°). Keep dead-wheel pods separate: they read true floor motion plus
   their own errors, not the drive-wheel slip.
6. **Make sensors wrong the way real ones are:** Pinpoint pod counts by inverting dead-wheel odometry plus scale and
   alignment error; gyro random walk with `sqrt(dt)` scaling and impact kicks; AprilTag noise on the corners, then
   re-solve PnP, with latency and frame rate.
7. **Latency-compensated fusion details** from `PoseEstimator`: per-axis `k = q/(q + sqrt(q r))`, corrections stored
   at the capture time and replayed, newer corrections dropped when an older measurement arrives.
8. **ExponentialProfile for FTC motors** (voltage-limited, not fixed acceleration); add a slew on acceleration if jerk
   matters. `MecanumDriveKinematicsConstraint` (scale chassis speed so no wheel exceeds its max) belongs in the path
   parameterizer.
9. **Loop time:** Watchdog-style named epochs; a fixed-grid scheduler that skips missed slots; and in sim, draw `dt`
   from the measured Control Hub distribution instead of a constant.
10. **Game-piece life cycle:** floor body, in robot (counter), in flight (RK4 path computed once at launch, checked
    against the goal volume, drawn as a polyline), then back to floor. Scored pieces can be re-emitted with spread if
    the game recycles them.
11. **Truth vs. belief:** the sim publishes the true pose next to the robot's estimated pose (maple-sim's
    `getSimulatedDriveTrainPose()`), so Kinetic can draw both and the tests can measure estimator error.
12. **A WebSocket JSON device protocol** like `halsim_ws` is a ready template for Kinetic gap G1.

## Open questions

- Does Kinetic's pinhole camera sim add noise to corners or to the pose? [VERIFY against INTEGRATION.md]
- Measure the FTC battery's internal resistance and the Control Hub loop-time distribution before trusting the sim's
  current and timing results.
- Whether to use the 2027 `wpimath` (Java 25) on the laptop for `OCP`, or stay on 2026 (Java 17) to match the JDK 17
  build setup.
