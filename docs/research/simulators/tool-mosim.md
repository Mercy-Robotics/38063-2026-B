# Tool research: MoSim (MoSimulator)

Research for the Queen Bee match simulator and Kinetic. Written 2026-12-11 from primary sources: the MoSim website,
Steam page, Chief Delphi devlog, the two public GitHub repos (source read on github.com and raw.githubusercontent.com,
nothing cloned or run), and the MoSim modding docs. Every claim has a link. Anything I could not confirm is marked
**[UNVERIFIED]**. Quotes are short on purpose. MoSim's public source is under a proprietary license (section 1.3), so
this file explains the math in my own words and does not copy their code.

Shorthand used below:

- **MSP** = the `MoSimulator/MoSimulator-Public` repo, path prefix
  `https://github.com/MoSimulator/MoSimulator-Public/blob/main/`.
- **MSB** = the older `masonmm3/MoSimBuilder` repo, path prefix `https://github.com/masonmm3/MoSimBuilder/blob/Stable/`.
- **DOCS** = the docs repo, path prefix `https://github.com/MoSimulator/MoSim-Docs/blob/HEAD/Site/modding/`
  (rendered at https://docs.mosimulator.com/).

What is already covered elsewhere (not repeated here): Kinetic's own desktop sim, motor catalog, Limelight pinhole
model, and WPILOG replay (`code/docs/design/notes-kinetic.md` sections 14 and 15), and the RK4 ball flight, 449
dual-wheel launch model, and vector shoot-on-the-move method (`code/docs/design/notes-practice-shooting.md`). This
file only adds what MoSim does differently.

---

## 0. The short version

- **What it is.** MoSim is a free, Unity-based, arcade-style FRC driving game with real teams' robots, by a volunteer
  group now organized as Cascade Studios LLP. It is a **driver-practice game**, not a robot-code simulator: robots are
  scripted in C# inside Unity, and no WPILib or FTC code runs in it.
- **Physics.** Unity's built-in PhysX rigid-body engine at a fixed **4.5 ms step (about 222 Hz)**, plus three pieces
  of hand-written physics on top: (1) a current-limited DC motor torque model, (2) a custom tire model that turns motor
  torque into ground force with a Coulomb friction cap, and (3) a "squish" contact solver for rollers and flywheels
  that grip game pieces.
- **Best ideas to borrow for Queen Bee:** the motor model's closed-form **supply-current limit**; the tire model's
  **"force that matches wheel and ground speed next step"** solve; the roller solver's **effective mass with the
  spin term** and **friction tied to squish** (reduces shot spread); the **jerk-limited S-curve speed-from-distance
  formula** and **traction-limited stopping distance**; and the **"commanded velocity plus filtered residual"**
  velocity estimate for shooting on the move.
- **What it does not have:** no odometry, no sensors, no AprilTags or vision, no battery sag, no loop-time or latency
  model, no autonomous path planning, and no automatic PID tuning. Auto-align and auto-aim read the true pose straight
  from the physics engine.

---

## 1. Identification (STEP 1)

### 1.1 Which "MoSim" this is, and how sure

**High confidence (about 95%)** that "MoSim" in an FRC context means **MoSimulator**. The official site says it is
"A robotics simulator built around modern FRC games with real teams' robots"
(https://mosimulator.com/). Other things named MoSim that are **not** it:

| Candidate | What it is | Why ruled out |
|---|---|---|
| MoSimulator (mosimulator.com) | FRC driving game, Unity | Matches the request. |
| MoSimBuilder (github.com/masonmm3/MoSimBuilder) | Earlier open-source Unity robot builder from the same group | Same project family; covered in section 1.4. |
| DFKI MOSIM (github.com/dfki-asr/MOSIM-Unity) | Digital-human motion simulation framework | Unrelated research project (https://github.com/dfki-asr/MOSIM-Unity). |
| "Momulator" on itch.io | Unrelated game | Name collision only (https://captainelderly.itch.io/momulator-alpha/devlog). |

### 1.2 Who, when, where

| Item | Fact | Source |
|---|---|---|
| Original creator | "Marco from Team 4089" | https://mosimulator.com/about/ |
| Organization | Cascade Studios LLP (copyright holder) | https://github.com/MoSimulator/MoSimulator-Public (LICENSE) |
| Simulation lead | Mason Morgan, "Director of Simulation" | https://mosimulator.com/about/ |
| Builder repo owner | GitHub user `masonmm3` | https://github.com/masonmm3/MoSimBuilder. That this is the same Mason is my inference **[UNVERIFIED]**. |
| Sponsor | WCP (WestCoast Products) | https://mosimulator.com/ |
| Engine | Unity, editor 2023.2.22f1 | MSP `ProjectSettings/ProjectVersion.txt` |
| Language | C# (Burst compiler for hot loops) | MSP `Assets/Scripts/RobotFramework/Components/InteractionRoller.cs` |
| Platforms | Windows, macOS, SteamOS/Linux | https://store.steampowered.com/app/4398690/MoSimulator |
| Price | Free to play | https://store.steampowered.com/app/4398690/MoSimulator |
| Steam early access | May 27, 2026; full release Nov 18, 2026 | https://store.steampowered.com/app/4398690/MoSimulator |
| Reviews | 98% positive of 246 (as of this check) | https://store.steampowered.com/app/4398690/MoSimulator |
| Earlier versions | v3 and v4 (Crescendo) and v25 (Reefscape) on itch.io; itch distribution stopped May 2026 | https://mostudios.itch.io/mosimulator |
| Games in source | Reefscape (2025) and Rebuilt (2026) | MSP `Assets/Scripts/Games/` |
| Modes | Teleop-focused; local split-screen 1v1 and 2v0 co-op | https://store.steampowered.com/app/4398690/MoSimulator |
| Activity | MSP last push 2026-11-28; docs repo 2026-11-23 | GitHub API for both repos (https://api.github.com/orgs/MoSimulator/repos) |
| Devlog | Reefscape rebuild "from the ground up"; scoring overlay; auto-align to reef poles | https://www.chiefdelphi.com/t/mosimulator-reefscape-devlog/501157 |

### 1.3 Open source or not

- **MoSimulator-Public is source-available, not open source.** The license grants use "solely for the purpose of
  creating custom robots" and forbids extracting CAD or assets and distributing mods anywhere but the official
  channel (Steam Workshop) (MSP `LICENSE`, https://mosimulator.com/modding/). Reading it for ideas is fine; copying
  its code into Queen Bee or Kinetic is not.
- **MoSimBuilder is GPL-3.0** (https://github.com/masonmm3/MoSimBuilder, GitHub API license field). GPL code also
  should not be pasted into Queen Bee or Kinetic unless the user accepts GPL terms; ideas and math are fine.
- The docs say modding is limited to robots only, not fields, game pieces, or physics
  (DOCS `intro.md`).

### 1.4 Tech stack and code layout (MSP)

- `RobotFramework/Motors/` : DC motor model (`Motor.cs`, `MotorConstants.cs`, `MotorConfig.cs`).
- `RobotFramework/Controllers/Drivetrain/` : `DriveController.cs` (swerve, tank, mecanum, tire model),
  `AutoAim.cs`, `AutoAlign.cs`.
- `RobotFramework/Components/` : `GenericJoint.cs` (arms, pivots), `GenericElevator.cs`, `GenericTurret.cs`,
  `InteractionRoller.cs` (roller and flywheel contact solver), `FlywheelBehaviour.cs`, `PvffController.cs`.
- `RobotFramework/Controllers/PidSystems/PIDController.cs` : PID in fixed-point math.
- `RobotFramework/ScheduledRobotBase.cs` : the per-robot "scheduler" (subsystem functions run each physics step).
- `RobotFramework/DebugPlotter.cs` : editor-only live line plotter.
- `Editor/` : CAD-to-collider tools (`ShapeFit.cs`, `CompoundColliderFit.cs`, `GuessComplexCollider.cs`,
  `PerTriangleMeshCollider.cs`), roller measuring tools, validation tools.
- `MoSimLib/` : `Fixed32.cs` (fixed-point numbers), `SecureFloat.cs` (anti-tamper float), `MoSimResult.cs`
  (versioned API wrapper), `NetSolver.cs` (cloth-like nets).

The older MSB has a smaller, simpler version of the same ideas (`Assets/Scripts/BuilderLib/`, `Builders/`,
`ExtensionModules/`), useful to see how the design evolved (section 9).

---

## 2. Physics engine and time step

### 2.1 Engine settings (MSP `ProjectSettings/`)

| Setting | MoSim value | What it means |
|---|---|---|
| Fixed timestep | 635039 / 141120000 s = **0.0045 s (222.2 Hz)** | Every physics step and every robot "loop" runs at this rate (`TimeManager.asset`). |
| Maximum allowed timestep | 1 s | How much physics time Unity will catch up per rendered frame when frames are slow (`TimeManager.asset`; meaning from https://docs.unity3d.com/2023.2/Documentation/Manual/class-TimeManager.html). |
| Gravity | 9.81 m/s² down | `DynamicsManager.asset` (MSB used 10 m/s², `ProjectSettings/DynamicsManager.asset`). |
| Solver | Type 0 = Projected Gauss-Seidel (PGS), 4 position iterations, 1 velocity iteration | `DynamicsManager.asset`; PGS is "The default PhysX solver" (https://docs.unity3d.com/2023.2/Documentation/Manual/class-PhysicsManager.html). |
| Game pieces | Each Rebuilt fuel ball set to 1 position and 1 velocity iteration | MSP `Games/Rebuilt/GamePieceSystem/RebuiltGamePieceController.cs` (to afford hundreds of balls). |
| Friction | Patch friction, improved patch friction on | `DynamicsManager.asset`. |
| Contact offset | 0.0001 m | `DynamicsManager.asset`. |
| Enhanced determinism | **Off** | `DynamicsManager.asset`. Runs can differ when the set of objects differs. |

The rigid-body integrator itself is PhysX's (velocity-level solver with semi-implicit Euler position update)
**[UNVERIFIED for this Unity version; general PhysX behavior]**. MoSim adds its own forces and impulses each step
and lets PhysX integrate them.

### 2.2 How the code is scheduled each step

`ScheduledRobotBase.FixedUpdate` runs, in order: read the gyro, run one-time late init, run the robot's
"subsystems" only when enabled, then always run "protected" systems; `Update` and `LateUpdate` run other lists at
render rate (MSP `RobotFramework/ScheduledRobotBase.cs`). Button presses are latched between physics steps so a tap
shorter than one step is not lost (`MoSimActionScheduler` in the same file).

### 2.3 Loop time and slowdowns

- The robot "loop" is the physics step, 4.5 ms. There is **no model of a real controller's loop period** (20 ms on a
  roboRIO, roughly 5 to 20 ms on an FTC Control Hub), no sensor latency, and no loop jitter (no such code in MSP
  `RobotFramework/`).
- When the computer is slow, Unity runs extra physics steps per frame up to 1 s of game time, then lets game time fall
  behind the wall clock (Unity Time Manager docs above). So a slow PC makes the game run in slow motion rather than
  making the robot code "miss loops."
- Performance work they did instead, all from source comments: the roller contact solver is a Burst-compiled direct
  call, about 2 microseconds of math for up to 64 contacts (MSP `InteractionRoller.cs`); fuel balls are stored as a
  struct of arrays with one manager update (MSP `Games/Rebuilt/GamePieceSystem/RebuiltPieceManager.cs`); CAD is
  decimated to under 1 million triangles and swerve modules are simplified because they are a big drag on speed
  (DOCS `getting-started/model-prep.md`).

**Transferable for Queen Bee:** MoSim shows the cost of skipping a loop model: their shoot-on-the-move needs
filtering because the true robot velocity is noisy each step (section 5.4). Queen Bee's sim should keep its plan to
run the real code at the real loop period on a sim clock, and add latency, rather than run at the physics rate.

---

## 3. Motors, current, and current limits

### 3.1 The DC motor model (MSP `RobotFramework/Motors/Motor.cs`)

The motor class is **stateless**: give it a command and the motor's present speed, and it returns rotor torque
(N·m). Constants per motor (MSP `MotorConstants.cs`): nominal voltage `V_u`, torque constant `k_t` (N·m/A), stall
current `I_s`, free current `I_m`, free speed `w_max` (rotations/s).

Steps for a duty-cycle command `D` (from -1 to 1) at rotor speed `w`:

1. Normalized speed: `wt = clamp(w / w_max, -1, 1)`.
2. Stator (winding) current from the straight-line motor curve:
   `I = I_s * (D - wt) + I_m * wt`.
   At stall (`wt = 0`) this is `I_s * D`. At free speed with full power it is `I_m`.
3. **Supply-current limit, solved in closed form.** Battery-side current is roughly `D * I` (power in equals power
   out, ignoring losses). Write `ΔI = I_s - I_m`, so `I = I_s * D - ΔI * wt` and `D = (I + ΔI * wt) / I_s`. Requiring
   `D * I <= I_supply` gives the quadratic `I^2 + ΔI * wt * I - I_s * I_supply <= 0`, whose positive root is

   `I_tm = ( -ΔI * |wt| + sqrt( (ΔI * |wt|)^2 + 4 * I_s * I_supply ) ) / 2`.

   This is exactly the expression in the code. It is the largest stator current that keeps battery current under the
   supply limit at this speed.
4. Final limit: `I_limit = min(I_stator_limit, I_tm)`, then `torque = k_t * clamp(I, -I_limit, I_limit)`.
   Defaults are 100 A stator and 80 A supply (MSP `MotorConfig.cs`).

Voltage commands become duty cycle by dividing by `V_u` (12 V for DC motors, 4.8 to 8.4 V for servos). **There is no
battery model**: `V_u` is a constant, so there is no voltage sag and current is never reported or logged (no such code
found in MSP `RobotFramework/`).

Closed-loop modes, all returning torque through the same path (units: rotations and rotations/s at the rotor):

- Velocity: `u = Kp * (v_ref - w) + Ks * sign(v_ref) + Kv * v_ref + Ka * a_ref` volts.
- Position: `u = Kp * (x_ref - x) + Ks * sign(error) + Kv * v_ref + Ka * a_ref` volts.
- There is no I or D term yet; a code comment calls that a future stateful refactor.

### 3.2 Motor catalog, including FTC motors

`MotorConstants.cs` says it represents an "FRC and/or FTC legal DC motor" and includes goBILDA Yellow Jacket
(12 V, 9.2 A stall, 0.25 A free, 6000 rpm free), REV HD Hex (8.5 A stall, 6000 rpm), REV Super Servo Plus, and Axon
Mini and Max MK2 servos at 4.8, 6.0, 7.4, and 8.4 V, plus Kraken, Falcon, NEO, Minion, CIM, and others. Check these
against goBILDA and REV spec sheets before reuse **[UNVERIFIED against manufacturer data]**.

**Warning sign worth learning from:** every `k_t` is multiplied by a fudge factor `TORQUE_SCALAR = 1.276`,
described in a comment as making up for sim rigid-body masses not matching real robots. When a mod gives the real
robot weight, the drivetrain cancels this with the ratio of simulated mass to real mass (MSP `MotorConstants.cs`,
`DriveController.cs` `CalculateMotorForceScale`). In other words, they tuned feel first and then retrofitted real
mass. Queen Bee's sim should calibrate from measured robot mass and logged accelerations instead of a global scalar.

### 3.3 Trapezoid profile that re-plans every step

`Motor.ProfiledPosition` builds a fresh trapezoid from the **measured** position and speed every step, advances it by
one `dt`, and feeds the result as position, velocity, and acceleration references into the position mode above. Two
details:

- **Overspeed recovery.** If the mechanism is already faster than `MaxVelocity`, it slides the goal forward by the
  distance needed to brake back to the limit: `t_rec = (|w| - v_max) / a_max`, goal moved by
  `w * t_rec - sign(w) * a_max * t_rec^2 / 2`, then plans from the speed limit.
- **Direction choice.** It compares remaining distance `dx` to the stopping distance `d = |w| * w / (2 * a_max)`
  and picks accelerate or brake, with a 1e-4 deadband against chatter.

I did not find which components call `ProfiledPosition`; joints use a different path (section 4.2) **[UNVERIFIED
usage]**.

### 3.4 Rollers use a simpler motor table

Intake rollers and flywheels do not use the motor class. They pick from six presets of stall torque and max rpm:
FullSize 7.0 N·m and 6000 rpm, Medium 4.5 and 5500, Small 1.5 and 11000, Tiny 0.1 and 15000, Shooter 7.5 and 11000,
and Unstable 25 and no limit (MSP `InteractionRoller.cs`; same table in DOCS
`physics/physics-tuning/GeneralInteractionRollerTuning.md`). Torque falls linearly with slip (section 6.1).

**Transferable for Queen Bee and Kinetic:**

1. Add the closed-form supply-current limit to the sim motor plant. FTC hubs do not offer a settable stator limit,
   but the same quadratic gives **battery current per motor**, which is what Queen Bee needs to predict brownouts and
   hub current budgets when the drive, flywheel, and lift run together. Pair it with a battery model
   (`V = V_oc - R_int * I_total`) that MoSim lacks.
2. Log stator and supply current per motor from the sim to WPILOG so Kinetic can plot them; MoSim never surfaces them.

---

## 4. Drivetrain physics

### 4.1 Kinematics (MSP `DriveController.cs`)

- **Swerve.** For each module at position `(x, z)` on the robot: `vx_m = vx - ω * x`, `vy_m = vy + ω * z`; speed is
  the length and angle is `atan2(vy_m, vx_m)`. If the new angle is more than 90 degrees from the current module angle,
  flip the speed sign and add 180 degrees (the usual "optimize" step). **Steering is instant**: the module is set to the
  target angle in the same step; there is no azimuth motor model.
- **Desaturation.** If any wheel exceeds `v_max`, all wheels are scaled by
  `k = min( max(|v_trans| / v_max, |ω| / ω_max) * v_max / v_peak, 1 )`, which keeps the requested ratio of translation
  to rotation.
- **Mecanum** (FTC-relevant). Each wheel is modeled as driving only along its 45 degree roller direction and free to
  slide at 90 degrees to it. Wheel speed command:
  `v = (1/sqrt(2)) * (vx ± vy ± ω * (z ∓ x))`, with the sign pattern set by which corner the wheel is on, and the
  wheel's "forward" axis is turned to 45 or 315 degrees. In the tire model below the sideways force is set to zero
  for mecanum (`freeSideways`).
- **Driver slew limit ("brake time").** The commanded velocity change per step is capped at
  `a = v_max / t_brake * dt`, applied to the 2D vector so direction is kept.

### 4.2 The tire model, per wheel, per 4.5 ms step

Normal load `N` comes from Unity's WheelCollider suspension force when it reports contact, otherwise from the robot's
weight shared over grounded wheels; obstacle contacts get their own load from a depth and approach-speed estimate
(MSP `DriveController.cs`, `UpdateWheelContacts`). Then:

1. **Motor to ground force.** `τ_motor` from section 3.1 (velocity mode), times gear ratio, times
   `(1 - loss%)` (1.5 to 3.5% suggested), gives wheel torque; divide by wheel radius `r` for `F_motor`.
2. **Wheel inertia as a mass.** `m_w = I_wheel / r^2` (default `I_wheel = 0.002 kg·m²`).
3. **Implicit rolling solve.** The force that makes the tread speed `v_s` and the ground-contact speed `v_g` equal at
   the end of the step, given chassis share `m_c` per contact:

   `F_roll = ( F_motor + (v_s - v_g) * m_w / dt ) / (1 + m_w / m_c)`.

   This is the key trick: it is a one-step implicit solve, so it does not oscillate even though `m_w` is tiny and the
   step is 4.5 ms. If the contact is another movable body, `m_c` becomes the reduced mass `1 / (1/m_c + 1/m_other)`.
4. **Lateral grip.** `F_side = -v_side * m_c / τ_resp` with `τ_resp = max(dt, 0.1 s)`; zero for mecanum.
5. **Friction cap.** `|F| <= μ * (1 + bite) * N`, with `μ = 1.3` for all wheels and a speed-dependent extra
   "bite": `bite = b0 * e^(-3 * |v| / v_max) * (1 - clamp(slip / v_ref, 0, 1))`, where `slip` is the tread-to-ground
   slip vector length and `v_ref = max(0.5 m/s, |v_s|, |v_g|)`. Suggested `b0`: 0.35 for spiked tread, 0.32 nitrile,
   0 Colson (DOCS `mechanisms/DriveSetup.md`). So grip is highest at low speed and with little slip.
6. **Apply** the force at each contact point with `AddForceAtPosition`, and the opposite force to any non-kinematic
   body touched (pushing matches work).
7. **Advance tread speed.** `v_s(next) = v_s + (F_motor - F_ground) * dt / m_w`, clamped so motor torque cannot
   overshoot the target speed in one step (this stands in for the velocity controller).

Other details: when disabled, a rolling drag of `-ln(0.6)` per second removes about 40% of speed per second; an
anti-cheat flags speed above 105% of `v_max` held for 0.125 s (MSP `DriveController.cs`).

**Transferable for Queen Bee:** the step 3 implicit solve and the step 5 friction cap are a compact, stable tire
model for a mecanum or tank sim plant at any step size. Queen Bee's sim could use it under Pedro so that wheel slip
during hard accelerations and pushing shows up, which matters for Pinpoint (dead wheels do not slip, drive wheels do).
Fit `μ`, `b0`, and the loss percent from logged accelerations on the real robot, not from defaults.

---

## 5. Motion control: alignment, aiming, and profiles

### 5.1 PID (MSP `Controllers/PidSystems/PIDController.cs`)

- `P = Kp * e`; `I = Ki * clamp(∑ e * dt, ±Isat)`; `D = Kd * de/dt` or `-Kd * d(measurement)/dt` (selectable,
  so derivative kick on setpoint changes can be avoided); the first sample skips D.
- Output: `clamp(P + D, min, max) + I`, then clamp to `[min - Isat, max + Isat]`. The integral is added **after**
  the PD clamp, so it can push past `max` by up to `Isat`.
- The newer version does this in **fixed-point decimal math** with 6 decimal places (`MoSimLib/Fixed32.cs`), with
  `dt` floored at 1e-6. Fixed-point arithmetic gives the same rounding on every computer, which matters for a
  leaderboard; this is my reading of why **[UNVERIFIED intent]**.
- Angular mode wraps error with `(a - b + 540) mod 360 - 180`.

### 5.2 Heading control (MSP `Controllers/Drivetrain/AutoAim.cs`)

Three modes, all producing an angular-velocity command for the drivetrain:

- **PID** with an integral zone and an integrator range cap.
- **Profiled (jerk-limited S-curve).** Speed as a function of remaining error `s`, given max speed `v`, max
  deceleration `a`, and max jerk `j`. With jerk limiting, stopping distance from speed `v` is
  `s_stop = v^2 / (2a) + v * a / (2j)`. Solving for `v` and rationalizing to avoid round-off near zero gives

  `v(s) = 4 * a * s / ( sqrt( a^4 / j^2 + 8 * a * s ) + a^2 / j )`,

  used when `s` is inside the braking zone; otherwise cruise at `v_max`. Without jerk limiting it reduces to
  `v = sqrt(2 * a * s)`. Then a **linear terminal approach** caps speed at `s / t_approach` (default 0.2 s), because
  `sqrt(2as)` has infinite slope at zero error and would chatter.
- **Predictive.** Subtract the distance the robot will cover during a lookahead time (default 0.06 s) from the
  error, then use a discrete stopping-distance speed that reserves one sample of travel before braking:
  solve `s = v * dt + v^2 / (2a)` for `v`, written in rationalized form
  `v = 2 * a * s / ( sqrt( (a*dt)^2 + 2 * a * s ) + a*dt )`.

### 5.3 Position alignment (MSP `Controllers/Drivetrain/AutoAlign.cs`)

Point-to-point "drive to this field spot and face this angle," with four modes:

- **Profiled**: S-curve speed from distance (5.2) pointed straight at the target, plus **overspeed recovery**: when
  the robot's travel direction differs from the target direction by more than a threshold (default 4 degrees) and it
  is going faster than the profile allows, blend toward braking in proportion to both.
- **PID**, **Hybrid** (profile plus PID correction, capped at `v_max`).
- **Predictive, traction-limited.** Predict the error after a lookahead, then find the highest speed whose stopping
  distance `s = v * dt + v^2 / (2 * a_brake(v))` fits, by **12 rounds of bisection**, where `a_brake(v)` falls with
  speed using the same bite curve as the tire model (section 4.2) and is multiplied by a 0.7 safety factor. Speed
  increases are slewed at the available acceleration; speed decreases apply at once so braking is never delayed.

None of this is trajectory optimization over a path. There is **no autonomous path planner or follower** in MSP (no
such classes in `RobotFramework/`), and Steam lists the game as teleop-focused.

**Transferable for Queen Bee:**

1. The jerk-limited `v(s)` closed form plus a linear terminal cap is a good drop-in for turret slews, heading holds,
   and the "square up to the wall" move, and is cheap enough for every loop.
2. The traction-limited stopping-distance bisection is a clean way to decide when to start braking at the end of a
   Pedro path or before a shot, using the grip curve measured on the real robot.
3. "Slew up, never slew down" for velocity commands is a simple rule worth copying.

### 5.4 Shooting on the move (DOCS `api-and-scripting/scripting/SWM.md`, MSP `RebuiltTurretRobot.cs`)

- MoSim aims from a **shifted reference point**, not at a shifted target: it moves the shooter reference by
  `v_robot * t_flight` with a **fixed** time of flight per robot, then reuses the normal aim and distance-to-RPM
  tables. This is the same relative-velocity idea as Queen Bee's vector method, but cruder: no iteration on time of
  flight, no spin, no drag.
- The docs warn that Unity's velocity readings are noisy, so they filter. Their better filter is worth copying:
  `v_est = v_cmd + LPF(v_measured - v_cmd_prev)`, a first-order low-pass with time constant 0.1 s and gain
  `1 - e^(-dt / τ)`. The drive's **commanded** velocity supplies a lag-free prediction, and the filter only smooths the
  residual. This avoids the lag a plain low-pass would add during accelerations.
- **Turret feedforward** (DOCS `api-and-scripting/scripting/snippets/TurretFeedForward.md`): add a term proportional
  to the driver's turn command, plus a correction of up to 0.8 times the difference between measured chassis yaw rate
  and last step's predicted feedforward, so the turret counter-rotates as the chassis turns instead of lagging.
- Shot tables are **piecewise-linear interpolation** of RPM and hood angle versus distance, sorted and binary-searched,
  clamped at the ends (MSP `RobotFramework/Components/Interpolation.cs` via `RebuiltInterpolation.cs`; MSB
  `ExtensionModules/PointAtTarget.cs`).
- Feeding is gated: shoot only when yaw error is under 2 degrees, hood error under 0.5 degrees, and the flywheel is
  "at speed" within 2% (MSP `Prefabs/Games/Rebuilt/Robots/CitrusCircuits/CitrusCircuits.cs`,
  `FlywheelBehaviour.cs`).

**Transferable for Queen Bee:** use the commanded-velocity-plus-filtered-residual estimator for robot velocity in the
shot solver (Pedro's commanded velocity is available every loop), and add the yaw-rate feedforward to the turret. The
2-degree and 2% gates are a reasonable first guess to compare with Queen Bee's confidence score.

---

## 6. Rollers, flywheels, and game-piece physics

### 6.1 The InteractionRoller contact solver (MSP `RobotFramework/Components/InteractionRoller.cs`)

Rollers are not spinning PhysX bodies. Each roller is a capsule (or a box in "belt mode") trigger with a solid inner
core of radius `r - maxSquish`. Every physics step, for each game piece overlapping it (deepest contact per piece,
sorted so the choice is stable from step to step):

1. **Geometry.** Normal `n` points from the roller axis to the closest point on the piece; penetration
   `p = r - distance`.
2. **Relative velocity at the contact.** `v_rel = v_piece_point - (v_robot_point + ω_roller × (n * r))`, where
   `ω_roller` is the commanded rpm about the roller axis.
3. **Normal "squish" force.** A spring-damper: `F_n = max(0, k * p - c * v_n)`, with damping only while the piece is
   moving inward. Defaults `k = 500 N/m`, `c = 50 N·s/m`. Impulse `J_n = F_n * dt` along `n`.
4. **Driven friction impulse.** Split tangential slip into the driven direction and the axial direction. For the
   driven direction:
   - **Effective mass including spin:** `1/m_eff = 1/m + (r_c × d) · I^-1 (r_c × d)`, where `r_c` is from the
     piece's center of mass to the contact, `d` is the slip direction, and `I^-1` is the world-frame inverse inertia
     tensor `R · diag(1/I) · R^T`. The impulse that exactly stops slip in one step is `J_match = slip * m_eff`.
   - **Motor limit:** `J_motor = (τ_stall / r) * clamp(slip / (tip_speed * s_resp), 0, 1) * dt`, a linear
     torque-speed curve compressed into the last fraction `s_resp` of surface speed (default 1). Backdriven slip brakes
     the piece the same way.
   - Take `min(J_match, J_motor)` so the roller never overshoots its surface speed.
   - **Optional Coulomb cap tied to squish:** also limit to `μ * F_n * dt`. The code comment explains why: without it,
     full grip can land on the very step the piece leaves contact, causing a random "release kick" and **exit spread**;
     with it, grip fades to zero as the squish relaxes.
5. **Axial "scrub"** (unmotored): cancel a percentage (0 to 100) of sideways velocity using the same effective mass.
   Computing it with the spin term stopped it from overshooting and adding energy.
6. **Reaction.** The opposite impulse goes to the robot body (optional). Effective mass deliberately ignores the
   mount, so a roller behaves the same whether it hangs off the chassis or a light pivot.

The roller has **no inertia of its own** in this solver; the comment says the compressed motor curve stands in for
flywheel inertia. Speed droop is handled by the wrapper controllers below.

### 6.2 Flywheel speed models

- `FlywheelBehaviour` (MSP): RPM follows the target with Unity's `SmoothDamp` (critically damped spring) using a
  spin-up time of 1.2 s and spin-down of 0.6 s; each ball that enters drops RPM by 8% of current speed, recovering
  over 0.25 s.
- `PvffController` (MSP): RPM slews toward target at up to 65,000 rpm/s; each ball contact drains 25% of RPM per second
  while touching, plus a 2% instant dip on entry; the commanded rpm is
  `target * kV + Kp * (target - current) + 250 rpm * (balls in contact)`, so it adds feedforward per ball. "At speed"
  means within 2% on both measured and commanded rpm.

### 6.3 Game pieces in flight and scoring

- Pieces are ordinary PhysX rigid bodies after release. I found **no air drag or Magnus code** in the C# scripts; any
  drag would be a Rigidbody setting in prefabs I could not read **[UNVERIFIED]**. Queen Bee's RK4 drag and Magnus model
  (notes-practice-shooting.md section 3) is already far beyond this.
- In the older Builder, an outtake simply set the piece's velocity to `speed` along the robot's forward, up, or side
  axis plus a fixed spin, **without adding the robot's own velocity** (MSB `BuilderLib/GamePieceManager.cs`,
  `ReleaseToWorld`). The newer roller solver fixes this naturally, since release comes from contact with rollers that
  move with the robot.
- Scoring uses trigger volumes with a **1.5 s per-piece debounce** so a ball bouncing out and back in does not score
  twice (MSP `RebuiltGamePieceController.cs`, `TryClaimScore`). Balls that leave the field are returned after 3 s.
- Fuel under a robot gets special contact softening so it can be pushed into without jamming
  (MSP `Games/Rebuilt/GamePieceSystem/RebuiltFuelContactModifier.cs`).

### 6.4 Tuning tips from the docs that map to real shooters

From DOCS `physics/physics-tuning/TurretTuning.md` and `GeneralInteractionRollerTuning.md`: long shots get worse as
RPM rises; fixes they found include changing hood roller ratio, raising compression, lowering scrub to about 15,
lowering slip response to about 0.35, enabling friction-coupled-to-normal with a high coefficient, a collider that
extends past the hood so balls settle before release, and gentle centering rails. These are sim-tuning tricks, but
two match real practice: **hood geometry that makes the ball settle before exit**, and **centering the ball
sideways** reduce spread.

**Transferable for Queen Bee:**

1. For the sim's shooter plant, a time-domain contact model like 6.1 (squish spring, motor-limited friction with the
   spin term, friction tied to squish) is a good independent check on the 449 momentum model in the shooting notes.
   Fit `k`, `c`, and `μ` from slow-motion video (notes-practice-shooting.md section 8). Running both and comparing exit
   speed and spin is the "sim tests the solver instead of agreeing with itself" idea from notes-kinetic.md section 14.
2. The per-ball RPM dip and per-ball feedforward in 6.2 are simple to add to Kinetic's "flywheel with game-piece
   load" plant and to Queen Bee's flywheel controller.
3. Use a per-piece scoring debounce in the HIVE cell scoring model.

---

## 7. Mechanisms, 3D CAD, and poses

### 7.1 How arms, elevators, and turrets move

- Each moving part is its own PhysX rigid body linked by a ConfigurableJoint with one free axis (MSP
  `GenericJoint.cs`; DOCS `physics/generic-joints/AngularGenericJoint.md`).
- The PID output is a **target joint velocity** (degrees/s per degree of error, or inches/s per inch), and PhysX's
  joint "velocity drive" (damper set very high, up to 9e30, with unlimited max force when enabled) tracks it. So
  **mechanisms ignore motor torque, gravity load, and current**: they move like velocity servos limited only by the
  PID `Max` (DOCS `physics/physics-tuning/PIDTuning.md`, AngularGenericJoint.md). Only the drivetrain uses the motor
  model.
- Sample gains from the docs: elevator final stage P 15, D 0.1, Max 3; first stage P 100, D 0.1, Max 20; arms P 0.5,
  D 0.1, Max 4 (PIDTuning.md). Tuning is manual: raise P, add D if it overshoots, use I only for steady error.
- Elevator stages in the Builder were placed kinematically from the carriage height by a rigging formula
  (continuous versus cascade) (MSB `Builders/BuildElevator.cs`).
- Turrets resolve a requested azimuth to the nearest winding inside a no-wrap window (min and max) and block
  feedforward that would push past it (MSP `GenericTurret.cs`, comments near "noWrapMin"). There is also a wire-wrap
  visual (`TurretWireWrap.cs`) and cable-chain mesh (`EnergyChainMesh.cs`).
- Setpoint sequencing (Builder): each mechanism has named setpoints bound to buttons with Toggle, Hold, LastPressed,
  and Sequence modes, including timed delays between steps (MSB `Documentation/Setpoints.md`,
  `BuilderLib/JointController.cs`).

### 7.2 CAD pipeline and data formats

1. Export the CAD assembly from Onshape as **glTF** (Medium resolution if you will optimize, Coarse if not); swap in
   simplified swerve modules, motors, and electronics first (DOCS `getting-started/model-prep.md`).
2. In **Blender**: rotate 90 degrees about X (CAD exports lie on their side), merge vertices by distance 0.0001 m,
   "limited dissolve" at 5 degrees, a Decimate modifier lowered until the whole robot is **under 1 million
   triangles**, and weighted normals to keep it looking smooth (model-prep.md). Hidden parts are deleted and common
   parts swapped for simplified library versions.
3. In **Unity**: parts are parented under joint transforms so they move with the mechanism; editor tools fit primitive
   or compound colliders to meshes (MSP `Editor/Core/ShapeFit.cs`, `CompoundColliderFit.cs`,
   `GuessComplexCollider.cs`); per-triangle colliders exist for special cases (`PerTriangleMeshCollider.cs`).
4. Robots ship as Unity prefabs plus ScriptableObject metadata, packed into asset bundles and published through the
   Steam Workshop (MSP `GameSystems/Modding/ModBundles.cs`, `Editor/SteamWorkshopUploader.cs`,
   https://mosimulator.com/modding/). The Builder accepted .dae, .fbx, or .prefab parts and shared robots as
   `.unitypackage` (MSB `Documentation/CustomModels.md`, `SharingRobots.md`).

Poses in MoSim come **from the physics engine** (the joint bodies' true transforms), not from encoder telemetry.

**Transferable for Kinetic's robot 3D (notes-kinetic.md section 15):** Kinetic binds CAD parts to telemetry topics,
which is better for a real robot. Two MoSim habits are still worth copying: (1) a published **triangle budget** and a
documented decimation recipe so imported team CAD does not tank the 3D view, and (2) the **no-wrap window** logic for
drawing and commanding the turret, which Queen Bee needs because its turret cannot spin forever.

---

## 8. AprilTags, odometry, and positioning

MoSim has **none of these**:

- The "gyro" is the rigid body's true rotation, either world-relative or as a quaternion delta from the start pose
  (MSP `RobotFramework/RobotBase.cs`, `HandleGyro`). No drift or noise.
- Auto-align and auto-aim read the true position and velocity from the rigid body (MSP `AutoAlign.cs`, `AutoAim.cs`).
  Targets are hand-placed field objects on special layers ("AutoAlignNodes," "AutoAngleNodes") (MSB
  `ExtensionModules/AutoAlign.cs`, MSP `RebuiltAutoAimController.cs`).
- No camera model, no AprilTag detection, no wheel odometry, no pose estimator. Cameras are only player views
  (first person, third person, driver station) (MSP `GameSystems/Cameras/`).

The one lesson: their docs say raw Unity velocity is too noisy for shooting on the move even with perfect state, so
filtering is needed (section 5.4). Real Pinpoint and IMU data will be noisier still, so Queen Bee's sim should feed the
real fusion code noisy, delayed sensor values (as already planned in notes-kinetic.md section 14) rather than truth.

---

## 9. The older MoSimBuilder, briefly (MSB, GPL-3.0)

Useful mostly as a "what not to do" contrast:

- Drive motor update (MSB `BuilderLib/DriveMotor.cs`): speed step
  `Δω = ((V * Kv - ω) / (12 * Kv)) * (τ_stall / ((J / G^2) * 12 * Kv))` with **no `dt` factor**, so behavior changes
  if the physics rate changes; the NaN guard's test is inverted, so it resets motor speed every render frame (the
  physics step then overwrites it with the measured speed). Both read as bugs in that file as of this check.
- Wheel force (MSB `BuilderLib/ModuleBehaviour.cs`): `F_fwd = 125 * slip_speed`, `F_side = -4 * m * v_side`, capped
  at `m * g * 1.1`, applied at a capsule-cast contact point. Hand-tuned constants with no units.
- Drive PID: feedforward `18 * v_target` volts plus P on motor rpm, scaled down when the module is far from its target
  angle (`alignFactor`), a nice idea for swerve (do not push hard while the wheel is still turning).
- `CustomInterpolation.cs` is labeled a Kalman filter, but its innovation is always zero, so it reduces to a PD
  spring-damper with semi-implicit Euler; the "filter" part does nothing.
- Fixed step was also 4.5 ms; gravity was 10 m/s²; 12 and 6 solver iterations (MSB `ProjectSettings/`).
- Its roadmap listed "Motor Approximation" as a future item (MSB `README.md`); the public MoSimulator code now has it
  (section 3).

---

## 10. Topic checklist (the user's list, answered for MoSim)

| Topic | MoSim's approach | Depth |
|---|---|---|
| Real physics models | PhysX rigid bodies at 222 Hz, plus custom motor, tire, and roller-contact models | Strong for drive and rollers |
| 3D robot CAD renderings | Onshape glTF to Blender decimation to Unity prefabs; under 1M triangles | Strong, game-oriented |
| Mechanism poses and motion | PhysX joints with PID velocity drives; poses from physics | Simple (no motor physics) |
| Trajectory calculations | None for paths; point-to-point align only | Weak |
| Velocity, acceleration, jerk optimization | Jerk-limited S-curve speed from distance; trapezoid with overspeed recovery; traction-limited braking | Good closed forms, no optimizer |
| PID tuning and optimization | Manual, inspector values, Debug Plotter window; fixed-point PID | Manual only |
| Current and current limits | Stator and supply limits in the drive motor model; no battery, no logging | Good formula, not surfaced |
| Loop time and slowdowns | Robot code runs every 4.5 ms physics step; slow PCs slow game time | Not modeled |
| AprilTag alignment and odometry | None; ground truth only | Absent |

---

## 11. Most transferable ideas, ranked for Queen Bee and Kinetic

1. **Supply-current limit in closed form** (3.1) plus a battery model MoSim lacks, to predict hub and battery current
   for Queen Bee's drive, flywheel, and lift running together; log it for Kinetic.
2. **Implicit one-step tire force and a speed- and slip-dependent friction cap** (4.2) for a stable mecanum sim plant
   that shows wheel slip, which tests the Pinpoint plus IMU plus Limelight fusion honestly.
3. **Roller contact solver ideas** (6.1): effective mass with the spin term, motor-curve-limited friction, and grip
   tied to squish to reduce exit spread; use it as an independent check on the shot model, fitted from video.
4. **Jerk-limited `v(s)` closed form with a linear terminal cap** (5.2) for turret and heading moves, and
   **traction-limited stopping distance by bisection** (5.3) for end-of-path braking.
5. **Velocity estimate = commanded + filtered residual** (5.4) for shoot-on-the-move, plus **yaw-rate turret
   feedforward**.
6. **Per-ball flywheel dip and per-ball feedforward** (6.2) and a **per-piece scoring debounce** (6.3) in the sim.
7. **Re-plan the profile from measured state every loop, with overspeed recovery** (3.3), simple and robust.
8. **Stable contact ordering** (sort contacts by depth before solving) to avoid jitter, and **no-wrap turret
   windows** (7.1).
9. Cautionary lessons: do not hide model error behind a global torque fudge factor (3.2); multiply every rate by `dt`
   (9); a sim without sensors, latency, or loop period cannot test localization or timing, which is exactly what
   Queen Bee's sim must test (2.3, 8).

---

## Sources

- MoSim site, home: https://mosimulator.com/
- MoSim About page (team, creator): https://mosimulator.com/about/
- MoSim Modding page (Workshop, docs, repo, EULA): https://mosimulator.com/modding/
- Steam store page: https://store.steampowered.com/app/4398690/MoSimulator
- itch.io page (legacy versions, distribution change): https://mostudios.itch.io/mosimulator
- itch.io developer comment on the open-source Builder project: https://itch.io/post/11856930
- Chief Delphi Reefscape devlog: https://www.chiefdelphi.com/t/mosimulator-reefscape-devlog/501157
- MoSimulator-Public repo (source-available): https://github.com/MoSimulator/MoSimulator-Public
  - `LICENSE`, `README.md`, `ProjectSettings/ProjectVersion.txt`, `ProjectSettings/TimeManager.asset`,
    `ProjectSettings/DynamicsManager.asset`
  - `Assets/Scripts/RobotFramework/Motors/Motor.cs`, `MotorConstants.cs`, `MotorConfig.cs`
  - `Assets/Scripts/RobotFramework/Controllers/Drivetrain/DriveController.cs`, `AutoAim.cs`, `AutoAlign.cs`
  - `Assets/Scripts/RobotFramework/Controllers/PidSystems/PIDController.cs`, `PidConstants.cs`
  - `Assets/Scripts/RobotFramework/Components/InteractionRoller.cs`, `FlywheelBehaviour.cs`, `PvffController.cs`,
    `GenericJoint.cs`, `GenericTurret.cs`, `GenericElevator.cs`, `GenericRoller.cs`
  - `Assets/Scripts/RobotFramework/ScheduledRobotBase.cs`, `RobotBase.cs`, `DebugPlotter.cs`, `MatchInputTracker.cs`
  - `Assets/Scripts/MoSimLib/Fixed32.cs`, `SecureFloat.cs`
  - `Assets/Scripts/Games/Rebuilt/GamePieceSystem/RebuiltGamePieceController.cs`, `RebuiltPieceManager.cs`,
    `RebuiltFuelContactModifier.cs`
  - `Assets/Scripts/Games/Rebuilt/Components/RebuiltInterpolation.cs`, `RebuiltAutoAimController.cs`
  - `Assets/Scripts/Games/Rebuilt/Robots/RebuiltTurretRobot.cs`
  - `Assets/Prefabs/Games/Rebuilt/Robots/CitrusCircuits/CitrusCircuits.cs`
- MoSim-Docs repo (rendered at https://docs.mosimulator.com/): https://github.com/MoSimulator/MoSim-Docs
  - `Site/modding/intro.md`, `getting-started/model-prep.md`, `mechanisms/DriveSetup.md`
  - `physics/TuningPrinciples.md`, `physics/physics-tuning/PIDTuning.md`, `TurretTuning.md`,
    `GeneralInteractionRollerTuning.md`, `Mecanum.md`, `physics/generic-joints/AngularGenericJoint.md`
  - `api-and-scripting/scripting/SWM.md`, `api-and-scripting/scripting/snippets/TurretFeedForward.md`
- MoSimBuilder repo (GPL-3.0): https://github.com/masonmm3/MoSimBuilder
  - `README.md`, `Documentation/*.md`, `ProjectSettings/TimeManager.asset`, `DynamicsManager.asset`
  - `Assets/Scripts/BuilderLib/DriveMotor.cs`, `ModuleBehaviour.cs`, `SwerveController.cs`, `WheelBehaviour.cs`,
    `JointController.cs`, `GamePieceManager.cs`, `CustomInterpolation.cs`
  - `Assets/Scripts/Util/PIDController.cs`, `Assets/Scripts/Builders/BuildArm.cs`, `BuildElevator.cs`, `BuildFrame.cs`
  - `Assets/Scripts/ExtensionModules/AutoAlign.cs`, `AutoAim.cs`, `PointAtTarget.cs`, `InterpolateNode.cs`
- GitHub API repo metadata: https://api.github.com/repos/masonmm3/MoSimBuilder,
  https://api.github.com/orgs/MoSimulator/repos
- Unity manual, Physics Manager settings: https://docs.unity3d.com/2023.2/Documentation/Manual/class-PhysicsManager.html
- Unity manual, Time Manager settings: https://docs.unity3d.com/2023.2/Documentation/Manual/class-TimeManager.html
- Unrelated name collisions: https://github.com/dfki-asr/MOSIM-Unity, https://captainelderly.itch.io/momulator-alpha/devlog
