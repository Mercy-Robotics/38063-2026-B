# Topic: real physics models in robot simulators

Research topic file for the Queen Bee desktop match sim and for Kinetic. Written 2026-12-11. It pulls together the ten
per-tool files in this folder (`tool-*.md`) and adds a sweep of engines and papers that those files did not cover.
It does not repeat ball flight aerodynamics or the flywheel launch model; those are in
`code/docs/design/notes-practice-shooting.md` sections 3 and 4. Kinetic's existing sim is described in
`code/docs/design/notes-kinetic.md` section 14, and Queen Bee's planned `SimWorld` is in `ARCHITECTURE.md` sections
6.2 and 19.

**Marks.** [Sn] = source number in the list at the end. [calc] = computed here from stated inputs. [ANALYSIS] = my own
derivation or judgment. [UNVERIFIED] = could not confirm from a primary source. [VERIFY] = the team must measure it.
Nothing was cloned, downloaded, or run; code was read on GitHub as text.

---

## 1. Bottom line

1. **No FIRST simulator uses one physics engine for everything.** The good ones split the job. A general engine (PhysX,
   Rapier, dyn4j) handles bumping into walls, robots, and loose balls. Small custom models on top handle the parts that
   decide how a robot actually behaves: the DC motor curve, the wheel-to-floor force with a traction limit, the roller
   pinch on a ball, and ball flight. FRS, MoSim, and maple-sim all do this [S1][S2][S3]. xRC is closed source, so its
   drive model is unknown; players describe its swerve drives as slippery, and its ball behavior is tuned per game [S4].
   Whether that comes from leaning on the engine alone is only a guess [inferred].
2. **The motor model is the same everywhere it is done well**: a straight torque-speed line from the datasheet,
   I = (V − ω/Kv)/R and τ = Kt·I, usually with a gear ratio and an efficiency. WPILib, maple-sim, MoSim, FRS, MuJoCo's
   `dcmotor`, and virtual_robot's MecDynamic all use this line [S5][S3][S2][S1][S6][S7]. The differences are in what
   is added: current limits, battery sag, friction, and reflected inertia.
3. **The drivetrain is where tools differ most**, from a point that slides toward a target (frc2026sim) to raycast
   spring tires with a friction circle (FRS). For FTC mecanum, the useful middle ground is: motor line → wheel force
   along the roller axis → per-wheel traction cap μN/√2 → chassis rigid body. MoSim's one-step implicit tire solve is
   the best published way to do that stably at a few milliseconds per step [S2].
4. **Mechanisms are best done as small state-space plants with gravity** (WPILib's elevator and arm), stepped exactly
   when linear and with RK4 or Dormand-Prince when gravity makes them nonlinear [S5]. Game sims (MoSim, FRS) skip
   torque and gravity for mechanisms, which hides real problems [S2][S1].
5. **Balls need three regimes**: rolling on the floor (2D rigid bodies), held in the robot (a state machine), and in
   flight (a point-mass RK4 model). maple-sim does exactly this split [S3]. Bounces are best done as impulse events with
   a coefficient of restitution and a grip-or-slide check, not as a stiff spring at the main step size [ANALYSIS].
6. **Step size**: FIRST tools step physics anywhere from about 4 ms (maple-sim sub-ticks, CTRE swerve sim, 4206's use
   of it), 4.2 ms (FRS, 240 Hz substeps), and 4.5 ms (MoSim) up to 20 ms (virtual_robot, xRC's Unity default), 32 ms
   (the Webots bridge default), and 50 ms (frc2026sim) [S3][S8][S1][S2][S7][S4][S11][S9]. Queen Bee's planned 2 ms is
   safe for every non-contact model here; only contact springs and bounce need special care (section 9).
7. **For (a), the Queen Bee match sim**: keep the planned 2 ms `SimWorld` in plain Java. Use dyn4j (BSD-3, pure Java,
   runs on Java 6+) only for 2D contact between chassis, walls, field elements, other robots, and floor balls; write
   the motor, wheel, mechanism, flight, and bounce models by hand. Build the plants from measured kS, kV, kA (SysId
   style), not from hand-set constants. Details in section 11.
8. **For (b), Kinetic**: keep heavy physics in the robot-side Java sim (its desktop sim already has plants), publish a
   small generic plant kit (gap G15), and let the Electron app do drawing plus cheap closed-form estimates (traction-
   and motor-limited acceleration for the trajectory generator and Auto Builder time estimates). Details in section 12.

---

## 2. Who models what (one table)

Each cell says the method; "none" means the tool does not model it. Sources are the tool files, which hold the code
links.

| Tool | Engine and step | Motor | Drivetrain | Mechanisms | Game pieces | Contact |
|---|---|---|---|---|---|---|
| FRS Simulator [S1] | Rapier (TS) or Rust "frs-phys" (WASM); 1/60 s ticks × 4 substeps = 240 Hz; 4 solver iterations | DC line, stator and supply limits as duty clamps, battery with sag and brownout | Raycast spring tire (1.5e5 N/m), friction circle μs 1.6 / μk 1.3, anchor spring for static grip, motor solved inside friction loop | Kinematic trapezoid on named joints | Drag Cd(S, Re), lift Cl(S) with inverse-Magnus dip, per-ball mass, size, hardness, squeeze grip, per-pair friction and restitution | Rapier soft contacts, 120 Hz contact frequency |
| xRC Simulator [S4] | Unity PhysX, default 0.02 s step [UNVERIFIED for xRC], 6 iterations | "VEX motor specs" setting, math unpublished | PhysX bodies, some robots hard-coded speed and accel; players call swerve slippery | PhysX joints | PhysX spheres hand-tuned per game | PhysX |
| MoSim [S2] | Unity PhysX, 0.0045 s step, PGS 4 position / 1 velocity | DC line with supply-limit closed form; global Kt fudge 1.276; FTC motors in catalog | One-step implicit tire, μ 1.3 plus a speed and slip "bite"; mecanum along roller axis, free sideways | PID → PhysX joint velocity target (no torque, no gravity) | Roller "squish" spring-damper contact with effective mass including spin; flywheel dip per ball | PhysX plus custom roller solver |
| frc2026sim [S9] | None; 20 Hz flow model | None | Point robot, speed cap, heading snaps | None | Counts in pools; 0.5 s straight-line flight | AABB sweep, push apart, restitution 0.08 |
| CTRE Phoenix 6 swerve sim [S8] | Own 4 ms notifier | DC line per drive and steer motor; friction as voltage dead band | Ideal: no slip, no scrub, constant inertia | On-device control simulated | None | None |
| WPILib sim [S5] | User loop, 20 ms default | `DCMotor` line; stator and supply current | Differential drive only; no mecanum or swerve sim | Elevator, arm (gravity), flywheel, DC motor plants; exact matrix exponential or RKDP | None | None |
| maple-sim [S3] | dyn4j 2D, 5 sub-ticks of 4 ms per 20 ms loop | DC line, semi-implicit Euler, Coulomb friction that cannot reverse, current limit by voltage cut | Swerve: force τ/r capped at μN; scrub force toward wheel-implied velocity; encoders follow floor unless skidding | Uses WPILib plants | Floor balls as dyn4j bodies; flight with no drag and g = 11 on purpose | dyn4j |
| virtual_robot (FTC) [S7] | dyn4j 2D, fixed 20 ms, Baumgarte 0.2 | MecDynamic: normalized DC line, BRAKE as a speed-proportional drag (−s·1.0 N·m, missing the τ_max factor of a true short; tool-ftc-sims.md 3.1) | MecanumBot: velocity target with per-wheel cap 9.8·m·μ/(4√2); MecDynamic: wheel-inertia coupling, no traction cap | None | None | dyn4j |
| Synthesis (Autodesk) [S10] | Jolt | Velocity target, no motor curve | Slip-curve tires (forward peak 1.2 at 6%); mecanum by zero side grip plus rotated forward axis | Joints | Rigid bodies | Jolt |
| Webots / Gazebo bridges [S11] | ODE-based; 32 ms default in the 6448 bridge | Gazebo `dc_motor` plugin: ideal torque source, no back-EMF | Wheel joints | P → velocity cap → acceleration cap | Rigid bodies | ODE |
| MuJoCo (research) [S6] | 2 ms default; Euler (implicit damping), implicitfast, implicit, RK4 | `dcmotor` actuator τ = K(V − Kω)/R, back-EMF passed as damping, thermal and current limits | Generalized contact | Exact multibody | Rigid bodies | Soft convex contact, solref and solimp |

What stands out: only FRS models brownout as a state machine that arises from the load; maple-sim only clamps the bus
voltage at the brownout level and prints an error, and Kinetic has a brownout fault toggle (topic-electrical.md
section 4). Only MoSim and FRS put ball grip in a time-stepped contact model. Only maple-sim and FRS make odometry read
slipping wheels (FRS with a perfect gyro and no latency). FuelSim (section 7.5) is the only open Java tool with full
3D ball-to-ball physics. No FTC sim models any of this.

---

## 3. Rigid-body engines

### 3.1 The engines and their defaults

| Engine | Language, license | Solver | Default step and iterations | Notes that matter here |
|---|---|---|---|---|
| PhysX 5 (Unity, xRC, MoSim, Isaac) | C++, BSD-3 | PGS (iterate, then integrate once) or TGS (split the step into one substep per position iteration) | Unity fixed step 0.02 s (50 Hz) [S12]; PhysX minimum 4 position, 1 velocity iterations [S13] | Coulomb friction per contact patch with up to 2 anchor points; PGS solves the two friction axes separately, which can make friction lopsided; TGS uses the combined impulse [S13]. Featherstone "reduced coordinate" articulations up to 64 links [S13]. |
| Bullet | C++, zlib | Sequential impulse; Featherstone multibody | `stepSimulation(dt, maxSubSteps = 1, fixedTimeStep = 1/60)`; with substeps it interpolates motion between fixed steps [S14] | If dt > maxSubSteps × fixedTimeStep, sim time is lost (slow motion) [S15]. |
| dyn4j | Java (Java 6+), BSD-3 | Velocity and position constraint iterations with Baumgarte and warm starting (Box2D-style sequential impulse) [inferred from settings] | 1/60 s, 6 velocity, 2 position iterations, Baumgarte 0.2, max 2 m and π/2 rad per step [S16] | Used by maple-sim and virtual_robot. Version 6.0.0 is the newest tag; last push 2026-07-18 [S17]. 2D only. |
| Box2D v3 | C, MIT | "Soft step": substeps + soft constraints + warm starting + relax iterations [S18] | 60 Hz, 4 substeps [S18] | The reference for soft contacts (section 3.3). |
| Rapier (FRS) | Rust, Apache-2.0 | Substepped PGS with soft contacts | dt 1/60, 4 solver iterations (substeps), 1 internal PGS iteration, allowed error 0.005, max corrective speed 3.0 [S19] | Has CCD (continuous collision) for fast bodies [S19]. |
| Jolt (Synthesis) | C++, MIT | Sequential impulse | 10 velocity, 2 position steps, Baumgarte 0.2, 0.02 m slop, **1.0 m/s minimum speed for any bounce**, 0.02 m speculative contacts [S20] | A ball hitting at under 1 m/s will not bounce at all unless this is lowered. Friction needs at least 2 velocity steps [S20]. |
| MuJoCo | C, Apache-2.0 | Convex soft-contact optimization; PGS, CG, or Newton | 2 ms; solref (timeconst 0.02 s, damping ratio 1); timeconst must be at least 2 × step [S6][S21] | Elliptic or pyramidal friction cones; negative solref gives elastic bounces [S21]. Implicit damping keeps back-EMF stable [S6]. |
| ODE / ODE4J (Webots, vr_physics) | C / Java, BSD or LGPL | LCP (Dantzig) or "quickstep" PGS | Set by host | The old FIRST Gazebo plugins used it; stale for FIRST [S11]. |
| Drake (research) | C++, BSD-3 | Compliant point contact with Hunt-Crossley damping, or "hydroelastic" contact patches with a pressure field [S22] | Set by user | Dissipation above about 500 s/m is called unphysical [S22]. Too heavy for this use; listed as the accuracy ceiling. |

Licenses: PhysX (BSD-3), MuJoCo (Apache-2.0), Box2D (MIT), Rapier (Apache-2.0), Jolt (MIT), and dyn4j (BSD-3) are
from GitHub's license field for each repository (github.com/NVIDIA-Omniverse/PhysX, google-deepmind/mujoco,
erincatto/box2d, dimforge/rapier, jrouwe/JoltPhysics, dyn4j/dyn4j). GitHub shows "NOASSERTION" for Bullet and Drake, so
zlib and BSD-3 for those two, and the ODE license, are [UNVERIFIED]. MuJoCo's 2 ms default step is from
`tool-ftc-sims.md`, not re-read here.

### 3.2 How a sequential-impulse solver works (plain version)

Every engine above except MuJoCo and Drake does this each step [S18][S13]:

1. Move every body with gravity and applied forces only (v ← v + dt·M⁻¹F).
2. For each contact, find the velocity along the contact normal. If the bodies are moving into each other, add an
   impulse λ along the normal so they stop: Δv = M⁻¹Jᵀλ, with λ ≥ 0 (contacts push, never pull). Friction impulses are
   capped at μ times the normal impulse (Coulomb).
3. Repeat step 2 over all contacts several times ("iterations"). Each pass fixes one contact and slightly breaks
   others, so more passes means closer to the true answer. Start from last step's impulses ("warm starting").
4. Fix leftover overlap: Baumgarte adds a bias velocity β·(penetration)/dt to push bodies apart; β = 0.2 is the
   common default [S16][S20]. Too large a β adds energy and makes stacks jitter.
5. Move positions with the new velocities.

Accuracy grows with iteration count; cost is roughly (contacts × iterations) per step. Substepping (TGS, Box2D soft
step, Rapier) runs fewer iterations per substep but more substeps, which converges better for the same cost on stiff
chains and mass ratios [S18][S13].

### 3.3 Soft constraints (the modern fix)

Instead of Baumgarte's single β, Box2D v3 treats each contact as a spring-damper with a chosen stiffness frequency f
(Hz) and damping ratio ζ [S18]. With ω = 2πf and step h:

- a1 = 2ζ + h·ω, a2 = h·ω·a1, a3 = 1/(1 + a2)
- bias rate = ω/a1, mass scale = a2·a3, impulse scale = a3

Keep f well below the step rate (about 30 Hz at a 60 Hz step) [S18]. MuJoCo's version is the same idea with a time
constant: solref = (0.02 s, 1.0) by default, and the time constant must be at least twice the step or the contact
becomes too stiff for the integrator [S21]. With a damping ratio of 1, timeconst = 2·dt gives ω_n ≈ 1/(2·dt), or
f ≈ step rate / 12.6 [calc]. Box2D v3 enforces its own cap in code: v3.0.0 clamps the contact frequency to a quarter of
the substep rate (`b2MinFloat(world->contactHertz, 0.25f * context.inv_h)`, [S44]), and the current main branch clamps
it to one eighth (`0.125f * context->inv_h`, [S45]). FRS's 120 Hz contact at a 240 Hz substep is half the substep
rate: twice Box2D v3.0's cap, four times the current one, and far above MuJoCo's guideline. It does **not** follow
these rules; it relies on Rapier's damping and its 4 solver iterations to stay stable [S1][ANALYSIS].

### 3.4 Engine pitfalls seen in FIRST sims

- **Catch-up and slow motion.** Unity runs extra fixed steps to catch up after a slow frame, which can spiral; its
  Maximum Allowed Timestep cap then makes physics look slow [S12]. MoSim lets game time run in slow motion on slow PCs
  [S2]; FRS's singleplayer match timer ran on wall-clock time while physics slowed [S1]. Lesson: drive the match clock
  from sim steps, never the wall clock.
- **Bounce thresholds and spin caps.** Jolt ignores restitution under 1 m/s [S20]. Unity caps each body's spin with
  `Rigidbody.maxAngularVelocity`. In Unity 2021.3 and later the project-wide Physics Manager setting "Default Max
  Angular Speed" is 50 rad/s [S46], and the current scripting reference also gives 50 [S47]; the 2021.3 scripting-API
  page still shows the older default of 7 rad/s [S4]. A ball spinning at 12 rad/s (Queen Bee POLLEN,
  notes-practice-shooting 3.3) is under 50 and is not clipped. A flywheel at 5,000 rpm (about 524 rad/s) is clipped
  under either default unless the cap is raised on that body [calc].
- **Small light bodies.** MoSim drops fuel-ball solver iterations to 1 and 1 for speed [S2]; small, light pieces near
  heavy robots are where PGS converges worst (mass ratio problem) [S18].
- **Engine upgrades change behavior.** xRC reverted a PhysX version upgrade [S4]. Pin the engine version.

---

## 4. DC motor models

### 4.1 The equations every good tool uses

From a datasheet (stall torque T_s, stall current I_s, free speed ω_f, free current I_f, voltage V_n) [S5]:

- R = V_n / I_s
- Kt = T_s / I_s
- Kv = ω_f / (V_n − R·I_f)
- Running: I = (V − ω/Kv)/R, τ = Kt·I (motor side; multiply τ by gear ratio G and divide ω by G for the output)

State-space form for a mechanism of inertia J behind gear ratio G (WPILib `LinearSystemId`) [S23]:

- Flywheel: dω/dt = −(G²·Kt / (Kv·R·J))·ω + (G·Kt / (R·J))·V
- Elevator (mass m, drum radius r): dv/dt = −(G²·Kt / (R·r²·m·Kv))·v + (G·Kt / (R·r·m))·V, minus g
- Arm: same as flywheel form for ω, plus gravity (section 6)

The same plant from measured feedforward gains is simply A = −kV/kA, B = 1/kA (V = kS·sign(v) + kV·v + kA·a)
[S24]. **This is the most useful fact in this file for Queen Bee**: SysId-style fits of kS, kV, kA already include
gearbox losses, reflected rotor inertia, and friction, which datasheets do not [ANALYSIS].

### 4.2 The goBILDA 5203 numbers, and why datasheets are not enough [calc]

From goBILDA's pages [S25][S26]: bare motor 6000 rpm, 0.25 A free, 9.2 A stall, 1.47 kg·cm stall torque; the
19.2:1 (312 rpm) version has 24.3 kg·cm stall torque.

| Quantity | Bare 5203 (1:1) | 312 rpm output (19.2:1) |
|---|---|---|
| R | 1.304 Ω | same |
| Kt | 0.0157 N·m/A | 0.259 N·m/A |
| Kv | 53.8 rad/s per V | 2.80 rad/s per V |
| Kt·Kv (ideal motor = 1.0) | 0.84 | 0.73 |
| Implied gearbox efficiency at stall | n/a | 24.3 / (1.47 × 19.2) = 0.86 |

Two lessons. First, Kt·Kv should be 1 in SI units for an ideal motor; 0.84 means the datasheet's torque and speed come
from different conditions (goBILDA's 5000-series page lists a tested 5800 rpm against a nominal 6000 [S26]). Second,
the gearbox loses about 14% at stall. A sim built from the datasheet alone will be optimistic; fit kV and kA instead.

### 4.3 What gets added on top of the line

| Addition | Who does it | Math |
|---|---|---|
| Gearbox efficiency | FRS, PathPlanner (`torqueLoss`) [S1][S27] | τ_out = η·G·τ_motor, or subtract a constant loss torque so net torque is 0 at the real top speed |
| Static friction | CTRE (voltage dead band V_f = 0.2 V), maple-sim (Coulomb that can stop but not reverse) [S8][S3] | V_eff = V − sign(V)·kS when |V| > kS, else 0; at rest, hold still unless |τ| > friction |
| BRAKE and FLOAT zero power | virtual_robot (BRAKE meant as a shorted motor, coefficient 1.0, but the code leaves out τ_max; tool-ftc-sims.md 3.1) [S7] | BRAKE: V = 0, so τ = −Kt·ω/(Kv·R) (a drag proportional to speed). FLOAT: I = 0, only friction |
| Current limits | FRS (stator and supply as duty clamps), MoSim (supply limit closed form), maple-sim (cut voltage to V = ω/Kv + R·I_lim) [S1][S2][S3] | Stator I_s,lim: (e − I·R)/V ≤ d ≤ (e + I·R)/V with e the back-EMF; supply: a quadratic in d. Covered in the current topic file |
| Battery sag | FRS (12.9 V, 0.015 Ω fresh), WPILib (12 V − 0.02 Ω × ΣI), maple-sim (moving average) [S1][S5][S3] | V_bus = V_oc − R_int·ΣI_supply, applied on the next step |
| Reflected rotor inertia | MecDynamic (wheel inertia only, no rotor) [S7] | J_eff = J_load + J_rotor·G² (section 5.4) |
| Thermal | MuJoCo `dcmotor` [S6] | Winding heat from I²R with separate continuous and peak limits |
| Inductance | Nobody | L/R is well under a millisecond for small DC motors [ANALYSIS]; ignore it |

### 4.4 Servos

No FIRST sim models a servo from physics. Webots' rule (P control → velocity cap → acceleration cap) is the practical
model for hobby servos [S11]. Queen Bee's turret runs on two continuous-rotation servos, which behave like a geared DC
motor driven by a pulse width; model them as the DC line with a fitted speed curve (the plan's "about 300 deg/s"
[est]) plus backlash, and fit the curve on the bench [ANALYSIS].

---

## 5. Drivetrain models

### 5.1 The ladder of fidelity

| Level | Model | Tools | Gets right | Gets wrong |
|---|---|---|---|---|
| L0 | Point robot moves toward a target at a capped speed | frc2026sim [S9] | Travel time for strategy | Everything physical |
| L1 | Velocity servo: set wheel speeds, chassis follows (F = m·(v_target − v)/dt, capped) | virtual_robot MecanumBot, Synthesis, Webots [S7][S10][S11] | Kinematics, simple traction cap | Motor curve, coasting, battery effect |
| L2 | Motor line, no slip; chassis = sum of wheel forces | CTRE swerve sim, MecDynamic [S8][S7] | Speed-dependent acceleration, battery effect | Wheels never slip, so odometry is always perfect |
| L3 | L2 plus per-wheel traction cap and a scrub force | maple-sim (swerve) [S3] | Slip at launch and in hard turns, encoder drift | Contact details |
| L4 | Implicit one-step tire with a speed- and slip-dependent friction cap | MoSim [S2] | Stable slip at a few ms per step, mecanum by roller axis | Tuned constants (μ 1.3 plus "bite") |
| L5 | Raycast spring tire, friction circle, static-friction anchor spring, motor solved in the friction loop | FRS [S1] | Beaching, bumps, push matches | Cost and many constants |
| L6 | Slip-curve tire (Pacejka "Magic Formula" y = D·sin(C·atan(Bx − E(Bx − atan Bx)))) | Unity WheelCollider, Synthesis's slip curves [S28][S10][S4] | Car tires | Built for inflated tires at speed; the formula breaks down at low speed [S29]; wrong tool for FTC [ANALYSIS] |

### 5.2 Mecanum force: the roller-axis rule [ANALYSIS, consistent with S2 and S7]

A mecanum roller spins freely about its own axle, so the floor can push the wheel only along the roller axis (45° to the
wheel's rolling direction), not across it. Let â be the roller-axis unit vector and ŵ the wheel's rolling direction,
with â·ŵ = cos 45°.

- **Kinematics.** No slip along â: v_contact·â = r·ω·cos 45°. Driving straight forward, v = r·ω (the usual mecanum
  inverse kinematics).
- **Force.** The floor force is f·â. Power balance per wheel (τ·ω = f·(â·v)) gives f = √2·τ/r, with a forward part
  τ/r. So each wheel delivers τ/r forward, but the floor must supply √2·τ/r along the roller axis.
- **Traction cap.** f ≤ μ·N_i, so the drive-direction force per wheel is capped at μ·N_i/√2. That is exactly
  virtual_robot's 9.8·m·μ/(4√2) for four equal wheels [S7].
- **Chassis.** Sum the four f·â vectors for force and r_i × f·â for torque, then integrate the chassis as a 2D rigid
  body. MecDynamic adds wheel inertia through the coupling f = (r·I + (I_w/r)·K·M⁻¹·Kᵀ)⁻¹·τ [S7].

Other models disagree. Matsinos drops the cross-roller component and gets a forward force of sin²α·ΣF_i (half the
wheel force at 45°) [S30]. Williams and coauthors found that the gaps between rollers, where hard hub material touches
the floor, change friction as the wheel turns, which matters even at low speed [S31]. MoSim drives each wheel along
its roller axis with speed × 1/√2 and zero side grip [S2]; Synthesis zeroes side grip and rotates the wheel's forward
axis [S10]. The power-balance form above is the one that conserves energy; the gap effect is a reason to add
per-revolution friction ripple only if logs show it [ANALYSIS].

### 5.3 Friction on the floor

- **Coulomb with a smooth start.** A pure Coulomb law jumps at zero sliding speed and makes integrators chatter.
  Williams uses μ(v) = μ_max·(2/π)·atan(k·v) with k = 1000 [S31]; FRS adds a small spring anchor (rate 96/s) that
  holds static grip [S1]; PhysX uses anchor points per patch [S13]. The anchor-spring approach is the most stable
  at small steps [ANALYSIS].
- **Measured values.**
  - Omni rollers on carpet: 0.25 along the wheel and 0.15 across it; on paper 0.26 and 0.09 (Williams, tilt-board
    test) [S31].
  - Matsinos' mecanum prototype: sliding 0.51, rolling 0.084 [S30].
  - AndyMark 4 in mecanum on FTC soft tile: 0.51 forward, 0.67 sideways (vendor numbers, seen in search results;
    the product page was rate-limited) [S32][UNVERIFIED].
  - FRC treads on carpet: maple-sim 1.426 to 1.916, MoSim 1.3, FRS 1.6 static / 1.3 kinetic [S3][S2][S1].
- **FTC is not FRC.** FRC drives on carpet; FTC drives on EVA foam tiles, and FTC mecanum wheels have rollers. Do not
  reuse FRC μ values. Measure μ for goBILDA GripForce rollers on tiles with a tilt test (tan of slip angle, Williams'
  method) and a push test (drive into a wall and watch current and wheel speed, the 6328 slip-current method) [S31][S33].
- **Rolling resistance.** Ether's drivetrain model splits losses into torque-proportional friction (efficiency),
  speed-proportional rolling resistance ("carpet compression"), and a constant; he integrated with Heun's method and
  said the constants were guesses to be measured [S34]. FRS spins wheels down at 0.02·N·r/J [S1]. For FTC, fit a
  coast-down in FLOAT [ANALYSIS].

### 5.4 Queen Bee drive numbers [calc]

Inputs: 17.7 kg robot (proposal mass plan), four 312 rpm 5203 motors, 104 mm GripForce mecanum wheels (notes-qb-data),
12 V, μ unknown, so a range.

- Free speed 1.70 m/s; stall force at the floor 183 N (four wheels); drive time constant m·v_f/F_s = 0.16 s.
- Traction-limited forward force μ·m·g/√2:

| μ | Force | Max acceleration | Wheels slip below |
|---|---|---|---|
| 0.51 | 62.6 N | 3.54 m/s² (0.36 g) | 1.12 m/s |
| 0.67 | 82.3 N | 4.65 m/s² (0.47 g) | 0.94 m/s |
| 0.80 | 98.2 N | 5.55 m/s² (0.57 g) | 0.79 m/s |

- So at full power from rest, **Queen Bee's wheels will slip** until it is going 0.8 to 1.1 m/s. A sim without a
  traction cap (L1 without a cap, or L2) shows faster launches and perfect odometry. Pinpoint dead wheels do not care
  about drive slip, but the encoder-based velocity Pedro or Kinetic might use does.
- **BRAKE skids too.** Shorted-motor drag is 4·Kt/(Kv·R·r²) = 105 N per m/s. At 1.7 m/s that asks for 178 N, more than
  any traction value above, so a hard stop in BRAKE starts with the wheels sliding. That is a nonlinear stopping
  curve, and Pedro's Foresight braking fit (L·v + Q·v|v|, `tool-path-tools.md`) will only come out the same in the sim
  if the sim models it [ANALYSIS]. Whether the REV hub's BRAKE is a true short is [UNVERIFIED].
- **Reflected rotor inertia matters.** J_eff/r² per wheel = J_rotor·19.2²/r². For J_rotor of 5e-6 to 2e-5 kg·m²
  [UNVERIFIED: not published for the RS-555 motor], that adds 0.7 to 2.7 kg of "mass" per wheel, or 2.7 to 11 kg in
  all, against a 17.7 kg robot. Nobody's FTC sim includes it. A measured kA includes it automatically.

---

## 6. Mechanism models

| Mechanism | Best model found | Who | Notes for Queen Bee |
|---|---|---|---|
| Elevator / lift | State-space [position, velocity] with the motor line, carriage mass, drum radius, gravity as a constant; RKDP integration; hard stops clamp position and set velocity 0 [S23][S35] | WPILib `ElevatorSim` | Queen Bee lift: 5203 13.7:1, carriage about 3.4 kg [est], stops at 0 and 150 mm. Add belt stretch only if logs show bounce. |
| Arm | Same plus gravity α = (3/2)·(−9.8)·cos θ / L (uniform rod) and J = m·L²/3 [S35] | WPILib `SingleJointedArmSim` | For the FLOWER tool and visor: compute J and the CG from CAD instead of the rod formula. |
| Flywheel | dω/dt = −(G²Kt/(Kv·R·J))·ω + (G·Kt/(R·J))·V [S23]; per-shot energy drain ½mv² + ½Iω² (FRS) or 449's momentum model (notes-practice-shooting 4.1) [S1] | WPILib, FRS, MoSim (fixed 8% dip) | Queen Bee flywheel with J = 3.05e-4 kg·m² [est] behind the 16T:24T belt, G = 1.5 (the same gearing as topic-control.md section 6): exact first-order time constant τ = J·R·Kv/(Kt·G²) ≈ 0.61 s, and 0 → 2454 rpm at 12 V takes about 0.55 s [calc]. topic-control gets 0.59 s from slightly different J and Kt. For comparison, the bare motor (G = 1) gives τ ≈ 1.36 s; the shortcut τ ≈ J·ω_f/T_s (1.33 s) is the no-loss approximation that ignores the free-current term. The J value assumes 1:1 and must be recomputed (topic-control.md section 6). Use the momentum model for the dip, not a fixed percentage. |
| Turret | Motor or servo line plus inertia, backlash, cable-wrap stops | none in FIRST sims | Model servo speed curve plus backlash (section 4.4). |
| Hard stop | Clamp position, zero velocity; the motor keeps drawing stall current while it pushes [S35][ANALYSIS] | WPILib | Queen Bee's rules use hard stops only (no switches), so stall current at a stop must show up in the sim's battery and current logs. |
| Joint-velocity drive | PID → target joint speed in PhysX | MoSim [S2] | Avoid: it ignores torque, gravity, and current. |
| Kinematic profile | Trapezoid on a joint, no dynamics | FRS [S1] | Fine for animation only. |

Stepping: linear plants step exactly with a matrix exponential (zero-order hold), so step size does not change
accuracy; gravity and hard stops make them nonlinear, so WPILib switches to adaptive Dormand-Prince (error 1e-6) [S5].

---

## 7. Game-piece physics

Ball flight (drag, Magnus, spin decay, RK4 at 2 ms) and the dual-wheel launch model are in notes-practice-shooting
sections 3 and 4. This section adds what simulators do for the rest of a ball's life.

### 7.1 How the tools model balls

| Tool | Flight | Launch | Floor and bounce |
|---|---|---|---|
| FRS [S1] | Drag Cd = 0.5 + 0.1·min(S, S_crit(Re)); lift Cl = 0.9S − 0.55S² capped at 0.32, with an inverse-Magnus dip to −0.23 near the critical spin | Exit speed k·(u_drum + u_hood)/2 with k from squeeze and hardness; spin from the speed difference; Gaussian spread clipped at ±2.5σ, seeded | Per-pair friction and restitution table; carpet restitution 0.61 to 0.67; rolling slow-down 0.128 m/s² from video |
| MoSim [S2] | PhysX rigid body [drag UNVERIFIED] | Time-stepped "squish" contact: F_n = max(0, k·p − c·v_n); friction limited by slip × effective mass, with 1/m_eff = 1/m + (r×d)·I⁻¹(r×d), and by the motor's stall curve; optional μ·F_n cap so grip fades as the ball leaves | PhysX |
| maple-sim [S3] | Precomputed at launch in 20 ms steps, no drag, g = 11 m/s² on purpose; checked against a goal box | Speed and angle given by code | Floor balls are dyn4j bodies; intake is a sensor rectangle |
| frc2026sim [S9] | Fixed 0.5 s straight line | n/a | Counts only |
| xRC [S4] | PhysX, tuned per game | PhysX | PhysX |
| FuelSim, Team 5000 original [S48] | Gravity plus optional quadratic drag (Cd 0.47); explicit Euler; no spin | Position and velocity given by code | Field, net, trench, robot, and ball-to-ball collisions with fixed restitution; spatial grid; see 7.5 |
| FuelSim, expanded copy in 5572's repo [S50] | Drag (Cd 0.47) plus Magnus from 3D spin (ω × v, Cm 0.2), spin decay τ = 3 s; symplectic Euler | Speed, direction, and spin given by code | Sequential impulse with warm starting and Baumgarte, Coulomb friction with spin transfer, CCD, sleeping; see 7.5 |

### 7.2 Bounce: impulse with grip-or-slide [ANALYSIS, physics from S36 and S37]

For a ball hitting the floor, a wall, or a HIVE surface:

- Normal: v_n' = −e·v_n, with e the coefficient of restitution. e falls as impact speed rises, and depends on
  temperature and, for hollow balls, internal pressure [S37]. Measure e at two or three drop heights.
- Tangential (u = sliding speed of the contact point = v_t − r·ω, with I = α·m·r²; α = 2/3 for a thin hollow shell,
  2/5 for a solid ball):
  - Impulse needed to stop sliding: J_needed = m·u·α/(1 + α). For a hollow ball that is 0.4·m·u.
  - Friction can supply at most μ·(1 + e)·m·|v_n|.
  - **Grips** if μ·(1 + e)·|v_n| ≥ 0.4·|u| (hollow): then v_t' = (3·v_t + 2·r·ω)/5 and ω' = v_t'/r.
  - **Slides** otherwise: apply the capped impulse μ·(1 + e)·m·|v_n| against u, and update ω by the same impulse
    times r/I.
- Cross measured that real balls can reverse their contact speed because the ball and surface store energy sideways:
  a tennis ball's horizontal COR ran from −0.51 to +0.24 and a superball's was 0.76 [S38]. The grip model above
  assumes a horizontal COR of 0 (rolling at release), which is right for soft, lossy balls and wrong for bouncy ones.
  He also showed that a ball can grip after a short slide, or from the start [S39].
- **Spring-damper alternative.** Hertz contact F = k·δ^(3/2) with Hunt-Crossley damping λ·δ^n·δ̇ links damping to e
  [S40], and Drake uses it [S22]. It needs a step much shorter than the contact time (a few ms for a hollow plastic
  ball [UNVERIFIED]), so at a 2 ms main step either substep only the balls in contact (0.1 ms) or use the impulse
  rule. The impulse rule is cheaper and has only two constants to fit (e, μ).

### 7.3 The pinch contact (shooter and intake rollers) [ANALYSIS]

The roller squish spring is soft enough for a 2 ms step. Queen Bee's top roller spring (0.9 N/mm) on a 25 g POLLEN
gives ω·dt = 0.38, on a 41.3 g NECTAR 0.30 [calc]. Semi-implicit (symplectic) Euler or leapfrog integration of an
undamped spring is stable for ω·dt < 2 and accurate well below 1; plain forward Euler is unstable at any step size
without damping (its growth factor per step is √(1 + ω²dt²) > 1) [calc]. So use the symplectic form here. So MoSim's squish model can run at the main step as an independent check on the 449 momentum
model. The ball's own shell stiffness is much higher and belongs in the fitted efficiency, not in the step.

### 7.4 Ball bookkeeping

- **States** (maple-sim pattern) [S3]: on the floor (2D body), in the robot (indexer slots), in flight (3D point mass),
  scored or in a HIVE cell, out of play. Move each ball between states with explicit events.
- **Conservation check** (frc2026sim pattern) [S9]: the total count must stay constant every tick; fail loudly with the
  state that went negative.
- **Per-ball variation** (FRS) [S1]: draw mass, diameter, hardness, and grip once per ball from a seeded generator, so
  replays match.

### 7.5 FuelSim: an open Java ball sim for 2026 REBUILT

FuelSim is a single Java file that simulates every FUEL ball (the 2026 FRC game piece) on the field. It needs only
WPILib, so teams copy it into their robot code and run it from `simulationPeriodic()`. Of all the open tools in this
survey it is the closest match, in language and in job, to Queen Bee's planned floor-ball and flight sim. It comes in
two versions that are worth telling apart.

**Version 1: the original, by FRC Team 5000 (Hammerheads).** Repo `hammerheads5000/FuelSim`, MIT license [S48].
Announced on Chief Delphi on January 23, 2026 by the handle LordOfFrogs as a simpler alternative to maple-sim; the
post says the physics "aren't perfect" [S49 post 1]. From the source [S48 FuelSim.java]:

- **Step.** One call per 20 ms robot loop, split into `subticks` (default 5, so 4 ms each).
- **Integrator.** Explicit Euler: the position moves with the old velocity, then the velocity updates
  (`pos += vel·h`, then `vel += a·h`).
- **Forces.** Gravity only while the ball is above the floor; optional quadratic drag
  F_d = −½·ρ·Cd·A·|v|·v with ρ = 1.2041 kg/m³ and Cd = 0.47 (a smooth sphere). No spin and no Magnus.
- **Ball.** Radius 0.075 m, mass about 0.203 kg.
- **Floor.** Restitution √(22/51.5) ≈ 0.654 (a drop-height ratio). When the vertical speed is under 0.05 m/s the
  ball stops bouncing, and the horizontal speed loses a fixed fraction per second (`FRICTION = 0.1`).
- **Ball to ball.** One pass per subtick, no solver iterations. Each overlapping pair is pushed apart by half the
  overlap each, and gets an equal and opposite impulse 0.5·(1 + e)·((v_b − v_a)·n) along the normal, with e = 0.5.
- **Broadphase.** A uniform grid of 0.25 m cells (67 × 33 over the field); each ball checks its own and the 8
  neighboring cells. Post 19 of the thread credits this spatial partitioning with a 4x speed-up of ball-to-ball
  collisions [S49 post 19].
- **Robot.** The bumper is a box. A ball below bumper height inside the box is pushed out the nearest side; its
  velocity into the robot is reflected with e = 0.1, and the robot's own speed along that normal is added. Intakes are
  boxes in the robot frame that delete balls below bumper height.
- **Cost.** The author says almost all slowdown came from AdvantageScope logging every ball position, not from the
  physics, and recommends AdvantageScope's low-bandwidth mode [S49 post 1].

**Version 2: an expanded rewrite, in FRC Team 5572's 2026 repo.** The file `frc/robot/sim/FuelSim.java` in
`frc5572/FRC2026` was replaced on April 10, 2026 ("New Shooting Sim (#176)") [S51]. The new file's MIT header names
"FRC Team 5962 perSEVERE" as the copyright holder and calls itself `FuelPhysicsSim.java`; it has no link back to Team
5000 [S50]. An older version of the same Javadoc page, seen only in a search snippet, described the class as a fuel
simulator by FRC Team 5000 [UNVERIFIED: no longer on the live page]. Who wrote the rewrite is therefore not settled;
5962's own repo was not found [UNVERIFIED]. From its Javadoc [S52] and source [S50]:

- **Integrator.** Symplectic (semi-implicit) Euler: `vel += a·h`, then `pos += vel·h`. Spin decays as
  ω ← ω·exp(−h/τ_spin) with τ_spin = 3 s.
- **Forces.** Drag a = −k_d·|v|·v with k_d = ½·ρ·Cd·A/m (Cd 0.47). Magnus a = k_m·(ω × v) with
  k_m = ½·ρ·Cm·A·r/m and Cm = 0.2, applied only in the air. Gravity 9.81 m/s².
- **Ball.** Diameter 0.1501 m, mass 0.215 kg, solid-sphere inertia 0.4·m·r².
- **Contacts.** A sequential-impulse solver (4 iterations) with warm starting (each contact starts from last step's
  impulse) and Baumgarte position correction (β = 0.2, slop 0.005 m), the same family as Box2D and dyn4j (section
  3.2). Coulomb friction with spin transfer: floor kinetic 0.3, rolling 0.05, wall 0.4, ball-to-ball 0.3. Restitution:
  carpet 0.65, ball-to-ball 0.45, bumper 0.08; a velocity-dependent restitution switch exists.
- **Broadphase and speed.** The same 0.25 m spatial hash. Continuous collision detection (a swept test) for balls
  faster than 10 m/s, so a fast shot cannot tunnel through a thin net. Sleeping: a ball under 0.01 m/s and 0.1 rad/s
  on the floor for 10 frames stops being simulated until something comes near. The Javadoc claims 350+ resting balls in
  under 2 ms per tick [S52].
- **Order inside one subtick** (5 per 20 ms): integrate, CCD sweep, rebuild the hash, find contacts, solve impulses,
  correct positions, then walls, floor friction, hub scoring, nets, robot push and intakes, sleep checks, and cleanup.
- **Testing aids.** A fixed-seed deterministic mode, a conservation monitor, and getters for total kinetic energy,
  potential energy, and momentum. These are the same checks section 11 item 8 asks for.

**How this compares with the Queen Bee plan (dyn4j for floor balls, RK4 for flight)** [ANALYSIS]:

| Question | FuelSim v2 | Queen Bee plan (section 11) | Take-away |
|---|---|---|---|
| Ball count | About 400 FUEL balls in REBUILT | A few dozen POLLEN and NECTAR | Queen Bee does not need sleeping or a hash for speed; plain dyn4j is enough. |
| Floor balls | Own 3D sequential impulse | dyn4j 2D circles | Both are sequential impulse. dyn4j adds polygon robots and field elements for free; FuelSim treats the robot as a box only. |
| Flight | Symplectic Euler at 4 ms, drag plus Magnus | RK4 at 2 ms with drag, Magnus, and spin decay | Same force terms. RK4 is more accurate per step for a smooth flight; FuelSim's 4 ms Euler is fine for a strategy-level arc but drifts on long shots [calc: first-order error]. |
| Bounce | Restitution plus Coulomb friction with spin transfer | Impulse with grip-or-slide (7.2) | The same physics idea; FuelSim's code is a ready Java reference for the spin-transfer part. |
| Robot contact | Box push-out with near-zero restitution | dyn4j polygon body | dyn4j is better when robots push balls along walls. |
| License | MIT (both versions) | dyn4j BSD-3 | Either can be read and ported with attribution. |

The useful things to copy are FuelSim v2's sleeping rule (if ball counts grow), its CCD threshold idea for fast shots
near HIVE nets, and its conservation and energy monitors. Its constants are for 2026 FUEL (a 15 cm foam ball) and must
not be reused for POLLEN or NECTAR.

---

## 8. Collisions between robots and the field

| Approach | Who | Math | Cost | Good for |
|---|---|---|---|---|
| Axis-aligned boxes, binary search, push apart, low-restitution impulse | frc2026sim [S9] | 8-step search for the last free position; push ≤ 0.05 field per tick; impulse −(1 + 0.08)·d/2; velocities × 0.7 | Tiny | Strategy only |
| 2D rigid bodies with polygons | maple-sim, virtual_robot (dyn4j) [S3][S7] | Sequential impulse (section 3.2) | Small | Top-down FTC sims: robots, walls, field elements, floor balls |
| 3D rigid bodies | FRS (Rapier), xRC and MoSim (PhysX), Synthesis (Jolt) [S1][S4][S2][S10] | Sequential impulse with substeps | Medium | Tipping, ramps, climbing, 3D balls |
| Penalty springs (Hunt-Crossley) | Drake, research [S22][S40] | F = kδ^n + λδ^n·δ̇ | Needs small steps | Accurate contact forces |
| Hydroelastic patches | Drake [S22] | Pressure field over the overlap volume | Large | Research only |

For an FTC field where robots stay flat, the 2D approach is enough except for tipping; Queen Bee already has tip limits
from contacts in its plan, so treat tipping as a check (CG height vs. acceleration) rather than simulating 3D bodies
[ANALYSIS].

---

## 9. Integrators and step sizes

### 9.1 The integrators in use

| Integrator | Order | Who | Strength | Weakness |
|---|---|---|---|---|
| Explicit Euler (x += v·dt, v += a·dt) | 1 | frc2026sim, simple sims | Trivial | Gains energy; unstable for stiff parts |
| Semi-implicit (symplectic) Euler (v first, then x with the new v) | 1 | maple-sim motors, most game engines, MuJoCo's base Euler [S3][S6] | Stable for springs and orbits; cheap | First-order error |
| Heun (RK2) | 2 | Ether's drivetrain model [S34] | Same accuracy at 0.01 s as Euler at 0.001 s, by his account | Twice the cost of Euler |
| RK4 | 4 | Ball flight (notes), MuJoCo option [S6] | Accurate for smooth forces | Four force calls; no help with contact jumps |
| Constant-acceleration transcription; Hermite-Simpson collocation | 2; 4 | Choreo: constant-acceleration steps for swerve, Hermite-Simpson for differential (tool-path-tools.md 2.1); not RK4 | Built into the optimizer's constraints | Only for planning, not for stepping a sim |
| Adaptive Dormand-Prince (RKDP) | 5(4) | WPILib arm and elevator [S5][S35] | Error-controlled (h ← 0.9·h·(tol/err)^0.2) | Variable cost per step |
| Exact matrix exponential (zero-order hold) | exact for linear | WPILib `LinearSystemSim`, `DCMotorSim` [S5] | No step-size error at all for linear plants | Linear only |
| Implicit-in-velocity (M + h·D) | 1 | MuJoCo Euler, implicitfast [S6] | Back-EMF and damping stay stable at large steps | Needs a solve |
| One-step implicit tire | 1 | MoSim [S2] | Tiny wheel mass does not oscillate | Model-specific |
| Substepping with soft constraints | 1 per substep | Box2D v3, Rapier, PhysX TGS, FRS [S18][S19][S13][S1] | Best stability per cost for contact | Engine-level |

### 9.2 Stability rules of thumb [ANALYSIS]

- A first-order lag with time constant τ (a motor driving its load) is stable under explicit Euler when dt < 2τ, and
  accurate when dt is under about τ/10.
- A spring of natural frequency ω (contact, tire, squish) needs ω·dt well under 1 for accuracy with a symplectic
  integrator (stable up to ω·dt < 2). Soft-constraint engines go further: Box2D v3 caps contact stiffness at 0.25 ×
  the substep rate (v3.0.0; 0.125 × on the current main branch), and MuJoCo asks for timeconst ≥ 2·dt, about
  rate/12 [S44][S45][S21].
- Queen Bee time scales [calc]: drive 0.16 s, flywheel 0.61 s (at G = 1.5, section 6), roller squish period 33 to 43 ms. All are comfortable at
  2 ms. The stiff parts are wheel slip (tiny wheel mass against the floor) and ball bounce; handle the first with
  MoSim's implicit tire step and the second with impulse events.

### 9.3 Fixed steps, catch-up, and determinism

- Run physics in fixed steps from an accumulator and draw between states (Fiedler's "Fix Your Timestep") [S41]; cap
  catch-up steps so a slow frame cannot spiral [S12]. Bullet does this internally with `maxSubSteps` [S14].
- A headless match sim does not need wall-clock time at all: step the sim clock, run the robot loop when its (sampled)
  period is due, and let the program run as fast as the CPU allows. That is what Queen Bee's plan already says.
- Determinism on a desktop JVM: Java 17 made all floating-point arithmetic strict (JEP 306) [S42]; `StrictMath`
  gives bit-identical sin, cos, exp, and pow on every platform, while `Math` may use faster platform-specific code
  [S43]. Use one seeded random generator and no wall clock. FRS checks determinism by hashing state every 60 ticks
  [S1]; frc2026sim's unseeded emergent mode is the example to avoid [S9].

---

## 10. Accuracy versus cost, summarized

| Choice | Accuracy | Cost per robot per step | Fits an FTC Java sim? |
|---|---|---|---|
| Full 3D engine (PhysX, Jolt, Rapier) | High for contact, only as good as the hand-tuned tire and motor on top | High; native code from Java needs JNI | No: native libraries, no real gain on a flat field |
| dyn4j 2D + custom motor, wheel, mechanism, flight | Good where it matters | Low (four wheels, a few mechanisms, a few dozen balls) | Yes: pure Java, BSD-3 |
| Custom 2D with no engine | Good if collisions are simple | Lowest | Possible, but robot-robot and ball piles take real work |
| MuJoCo | Highest for multibody | Medium; C library | No for the match sim; useful offline to check a single mechanism |
| Velocity-servo drive (L1) | Poor (no motor curve, no slip) | Lowest | Only for a quick start |

---

## 11. Recommendation (a): the Queen Bee desktop match sim

This fits the plan in ARCHITECTURE.md sections 6.2 and 19 and only adds detail [ANALYSIS throughout].

1. **World.** `SimWorld` at a fixed 2 ms step. dyn4j holds the chassis (as a polygon with the real footprint), field
   walls and elements, partner and opponent robots, and floor balls. Gravity off (top-down). Set dyn4j's step and
   iterations explicitly; do not rely on its 1/60 s default.
2. **Motors.** One `DcMotorModel` class: the line from section 4.1, with gear ratio, a fitted efficiency or loss torque,
   kS dead band, BRAKE as a short and FLOAT as open, and stator and supply current. Prefer constants from measured
   kS, kV, kA (fit with a quasistatic ramp and a step, SysId style) over datasheet values; keep the datasheet values
   only as a first guess.
3. **Battery.** V_bus = V_oc − R_int·ΣI_supply with a short filter, applied on the next step; brownout behavior of the
   REV hubs is [VERIFY].
4. **Drive.** Per wheel: motor torque → roller-axis force f = √2·τ/r → traction cap μ·N_i → apply at the wheel position
   on the dyn4j body. Use MoSim's one-step implicit solve for tread speed versus ground speed, with wheel plus reflected
   rotor inertia, so slip is stable at 2 ms. Normal loads N_i from the CG (static at first; add load transfer from
   acceleration later, since Queen Bee's lift moves the CG).
5. **Odometry truth.** Pinpoint pods read the true floor motion at their mount points (rebuilt from the chassis body),
   plus scale error, misalignment, and quantization. Drive encoders read tread motion, so they drift when wheels slip.
   This is what makes fusion testing honest.
6. **Mechanisms.** Lift and FLOWER tool as WPILib-style plants with gravity, stepped with RK4 at 2 ms (or exactly when
   linear); hard stops clamp and draw stall current. Turret and hood as fitted servo models with backlash. Flywheel as
   the one-state plant plus 449's per-ball momentum exchange.
7. **Balls.** The state machine from 7.4. Floor: dyn4j circles with rolling resistance fitted from a coast-down video
   (FuelSim, section 7.5, is the open Java reference to check this against).
   Flight: the shared `FlightModel` with the sim's own "true" coefficients and seeded noise. Bounce: the impulse rule
   from 7.2 against floor, walls, and HIVE surfaces, with e and μ measured. Pinch: optional MoSim-style squish contact
   as a cross-check of the launch model.
8. **Tests.** Known-answer tests: free speed and stall force against the motor line; 1D drive acceleration against the
   closed form in 5.4; flywheel spin-up time against τ·ln; energy never increases with no input; ball conservation each
   tick; same seed, same state hash at 1× and at maximum speed.

What not to do: velocity-servo drive motors, a global torque fudge factor, a match clock on wall time, unseeded noise,
or one constant traction value copied from FRC carpet numbers.

---

## 12. Recommendation (b): Kinetic's dashboard and simulator

Kinetic's desktop sim already has plants for drive, flywheel with ball load, lift, arm, turret, battery, encoders, and a
motor catalog (notes-kinetic section 14). The Electron app draws and estimates. Suggestions, all generic (any team):

1. **Plant kit (gap G15).** Publish the motor line, battery, and mechanism plants from the Kinetic sim as a small public
   Java package, built from the same kS, kV, kA the Mechanisms page's Measure step already fits. Then a team's own sim
   (like Queen Bee's) and Kinetic's sim agree by construction.
2. **Mecanum plant with traction.** Make the simulated mecanum drive use the roller-axis force and the μ·N/√2 cap,
   with μ as a project setting and a Drive Tuning step that measures it (push into a wall, watch wheel speed jump).
   Without it, Drive Tuning on the sim tunes against a drive that never slips.
3. **Trajectory generator limits from physics.** Kinetic's generator uses fixed constraints today. Add a per-sample
   acceleration limit a_max(v) = min(traction cap, motor force at speed v at the battery setting)/m_eff, the PathPlanner
   approach (`tool-path-tools.md`), so Auto Builder times match the robot.
4. **Fidelity knob.** A sim setting for step size and substeps that reports its CPU cost (an xRC and Unity lesson).
5. **Keep physics out of the renderer.** The app should draw states sent by a Java sim (its own or a team's) and only
   run closed-form estimates itself (travel time, shot arc preview). Two physics implementations in two languages will
   drift apart; the shot arc in the app already differs from Queen Bee's model (notes-kinetic section 11).
6. **Show the truth and the estimate.** In sim sessions, draw the true pose next to the fused pose, and the true ball
   path next to the robot's predicted path (gap G2), so errors are visible at a glance.

---

## 13. What the team must measure

| Quantity | Method | Feeds |
|---|---|---|
| kS, kV, kA for each drive motor, lift, flywheel, turret | Quasistatic ramp and step tests, least-squares fit | All plants |
| μ of GripForce rollers on FTC tiles, both directions | Tilt test (tan of slip angle) and wall push test | Traction cap |
| Coast-down in FLOAT and BRAKE from full speed | Log Pinpoint speed at 100+ Hz | Rolling resistance, BRAKE model, Pedro Foresight check |
| Battery open-circuit voltage and internal resistance | Log voltage and summed current under a step load | Battery model |
| Ball e (floor, wall, HIVE) at two drop heights | 240 fps video with a scale | Bounce |
| Ball rolling deceleration on tiles | Video of a rolled ball | Floor model |
| Flywheel inertia | Spin-down test | Flywheel plant, dip model |
| Turret servo speed curve and backlash | Bench sweep at 11 to 12 V | Turret model |
| Rotor inertia (indirect) | Falls out of kA; compare with CAD wheel inertia | Drive plant |

---

## 14. Open items and unverified points

- [UNVERIFIED] Rotor inertia of the 5203 motor; whether the REV hub BRAKE mode is a full short; REV hub brownout
  thresholds.
- [UNVERIFIED] AndyMark tile friction numbers (search snippet only; product page rate-limited).
- [UNVERIFIED] Contact time of the hollow game balls; whether MoSim's balls have air drag.
- [UNVERIFIED] xRC's actual fixed step and drive model (closed source).
- dyn4j's solver is described from its settings and README, not from a design document.
- The Matsinos and power-balance mecanum force models disagree; a straight-line push test on the real robot settles
  which matches.
- JEP 306 page returned 403 when fetched; the Java 17 strict floating-point change is from memory of the JEP and is
  consistent with the `StrictMath` docs [S43].

---

## Sources

Per-tool files in this folder hold every code link for the tools; the main repository or page is given here.

- [S1] FRS Simulator: https://frsim.com, FRS Mods knowledge base https://github.com/vrobot-2/nix-10989-rebuilt-sim (see `tool-frs.md`)
- [S2] MoSim: https://github.com/MoSimulator/MoSimulator-Public and https://docs.mosimulator.com/ (see `tool-mosim.md`)
- [S3] maple-sim: https://github.com/Shenzhen-Robotics-Alliance/maple-sim and https://shenzhen-robotics-alliance.github.io/maple-sim/swerve-simulation-overview (see `tool-wpilib-maple.md`)
- [S4] xRC Simulator: https://xrcsimulator.org/ (see `tool-xrc.md`)
- [S5] WPILib allwpilib: https://github.com/wpilibsuite/allwpilib (see `tool-wpilib-maple.md`)
- [S6] MuJoCo computation chapter: https://mujoco.readthedocs.io/en/stable/computation/index.html (see `tool-ftc-sims.md` for `dcmotor`)
- [S7] virtual_robot: https://github.com/Beta8397/virtual_robot (see `tool-ftc-sims.md`)
- [S8] CTRE swerve simulation docs: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/mechanisms/swerve/swerve-simulation.html (see `tool-frc4206.md`, `tool-vendor-sim.md`)
- [S9] frc2026sim: https://www.frc2026sim.com and https://www.chiefdelphi.com/t/introducing-frc2026sim-com-an-insanely-overkill-match-and-strategy-simulator-visualizer/511260 (see `tool-frc2026sim.md`)
- [S10] Autodesk Synthesis: https://github.com/Autodesk/synthesis (see `tool-ftc-sims.md`)
- [S11] Webots and the 6448 FTC bridge, Gazebo `dc_motor` (see `tool-ftc-sims.md` for links)
- [S12] Unity physics step frequency: https://docs.unity.com/en-us/engine/current/manual/physics-section/physics-overview/physics-optimization/cpu/frequency
- [S13] PhysX 5.4.1 rigid body dynamics: https://nvidia-omniverse.github.io/PhysX/physx/5.4.1/docs/RigidBodyDynamics.html
- [S14] Bullet `btDiscreteDynamicsWorld.h`: https://raw.githubusercontent.com/bulletphysics/bullet3/master/src/BulletDynamics/Dynamics/btDiscreteDynamicsWorld.h
- [S15] Bullet forum on stepSimulation: https://pybullet.org/Bullet/phpBB3/viewtopic.php?p=34364
- [S16] dyn4j `Settings.java`: https://raw.githubusercontent.com/dyn4j/dyn4j/master/src/main/java/org/dyn4j/dynamics/Settings.java
- [S17] dyn4j repository (BSD-3-Clause, tag 6.0.0, Java 1.6+): https://github.com/dyn4j/dyn4j
- [S18] Erin Catto, "Solver2D" (Box2D, 2024): https://box2d.org/posts/2024/02/solver2d/
- [S19] Rapier integration parameters: https://rapier.rs/docs/user_guides/rust/integration_parameters/
- [S20] Jolt `PhysicsSettings.h`: https://raw.githubusercontent.com/jrouwe/JoltPhysics/master/Jolt/Physics/PhysicsSettings.h
- [S21] MuJoCo modeling (solref, solimp): https://mujoco.readthedocs.io/en/stable/modeling.html
- [S22] Drake hydroelastic contact guide: https://drake.mit.edu/doxygen_cxx/group__hydroelastic__user__guide.html
- [S23] WPILib `LinearSystemId.java` (v2026.1.1): https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.1.1/wpimath/src/main/java/edu/wpi/first/math/system/plant/LinearSystemId.java
- [S24] WPILib flywheel state-space walkthrough: https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-flywheel-walkthrough.html ; derivations in Tyler Veness, Controls Engineering in FRC: https://github.com/calcmogul/controls-engineering-in-frc
- [S25] goBILDA 5203 312 rpm: https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-19-2-1-ratio-24mm-length-8mm-rex-shaft-312-rpm-3-3-5v-encoder/
- [S26] goBILDA 5203 6000 rpm: https://www.gobilda.com/5203-series-yellow-jacket-motor-1-1-ratio-24mm-length-8mm-rex-shaft-6000-rpm-3-3-5v-encoder/ and 5000-series motor (tested 5800 rpm): https://www.gobilda.com/5000-series-12vdc-motor/
- [S27] PathPlanner: https://github.com/mjansen4857/pathplanner (see `tool-path-tools.md`)
- [S28] Hans B. Pacejka (Magic Formula): https://en.wikipedia.org/wiki/Hans_B._Pacejka
- [S29] Magic Formula low-speed limitation (search summary of tire-model theses): https://lup.lub.lu.se/search/files/4729887/8627779.pdf [UNVERIFIED: read from a search snippet]
- [S30] E. Matsinos, "Modelling of the motion of a Mecanum-wheeled vehicle": https://ar5iv.labs.arxiv.org/html/1211.2323
- [S31] R. Williams et al., "Dynamic Model with Slip for Wheeled Omni-Directional Robots," IEEE Trans. Robotics and Automation (2002): https://people.ohio.edu/williams/html/PDF/IEEETRA02.pdf
- [S32] AndyMark 4 in SD mecanum wheel: https://www.andymark.com/am-2538
- [S33] AdvantageScope and AdvantageKit slip-current procedure (see `tool-advantagescope.md`)
- [S34] Ether, "Full Throttle Drivetrain Acceleration Model" Rev C (2013): https://www.chiefdelphi.com/uploads/default/original/3X/c/a/caef1740efc644e69b5526d11b69722c59955f99.pdf
- [S35] WPILib `SingleJointedArmSim.java` (v2026.1.1): https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.1.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/simulation/SingleJointedArmSim.java
- [S36] R. Cross, "The bounce of a ball," Am. J. Phys. 67, 222 (1999): https://ui.adsabs.harvard.edu/abs/1999AmJPh..67..222C/abstract
- [S37] Bouncing ball (COR dependence, drag and Magnus forms): https://en.wikipedia.org/wiki/Bouncing_ball
- [S38] R. Cross, "Measurements of the horizontal coefficient of restitution for a superball and a tennis ball," Am. J. Phys. 70, 482 (2002): https://scilit.com/publications/208b3b94c7b1d1deed53638710dc9e38
- [S39] R. Cross, "Behaviour of a bouncing ball," Phys. Educ. 50, 335 (2015): https://ui.adsabs.harvard.edu/abs/2015PhyEd..50..335C/abstract ; "Grip-slip behavior of a bouncing ball," Am. J. Phys. 70, 1093 (2002), cited in https://physicstoday.aip.org/quick-study/tennis-physics-anyone
- [S40] Hunt-Crossley damping and restitution: https://link.springer.com/article/10.1007/s11044-020-09745-x and https://multibody2023.tecnico.ulisboa.pt/prog_MULTIBODY_WEB/MULTBODY2023_ABSTRACTS/ID_56_648_ECCOMAS_MBD_2023_ExtendedAbstract_Ramaswamy_Humbert.pdf
- [S41] Glenn Fiedler, "Fix Your Timestep!": https://gafferongames.com/post/fix_your_timestep/
- [S42] JEP 306, Restore Always-Strict Floating-Point Semantics: https://openjdk.org/jeps/306 (403 when fetched)
- [S43] Java 17 `StrictMath`: https://docs.oracle.com/en/java/javase/17/docs/api/java.base/java/lang/StrictMath.html
- [S44] Box2D v3.0.0 `src/world.c` (contactHertz clamp, 0.25 × substep rate): https://github.com/erincatto/box2d/blob/v3.0.0/src/world.c
- [S45] Box2D main `src/physics_world.c`, `b2PrepareStepContext` (contactHertz clamp, 0.125 × substep rate): https://github.com/erincatto/box2d/blob/main/src/physics_world.c
- [S46] Unity 2021.3 Physics Manager ("Default Max Angular Speed", default 50): https://docs.unity3d.com/2021.3/Documentation/Manual/class-PhysicsManager.html
- [S47] Unity current scripting reference, `Rigidbody.maxAngularVelocity` (default 50): https://docs.unity.com/en-us/engine/current/script-reference/unityengine/rigidbody/maxangularvelocity
- [S48] hammerheads5000/FuelSim (MIT): https://github.com/hammerheads5000/FuelSim ; source: https://github.com/hammerheads5000/FuelSim/blob/main/FuelSim.java
- [S49] Chief Delphi, "Introducing FuelSim: A simple fuel simulation mini-library!" (posts 1 and 19): https://www.chiefdelphi.com/t/introducing-fuelsim-a-simple-fuel-simulation-mini-library/512549
- [S50] frc5572/FRC2026 `FuelSim.java` (MIT header naming FRC Team 5962 perSEVERE): https://github.com/frc5572/FRC2026/blob/main/src/main/java/frc/robot/sim/FuelSim.java
- [S51] File history for the same file: https://github.com/frc5572/FRC2026/commits/main/src/main/java/frc/robot/sim/FuelSim.java
- [S52] FuelSim Javadoc and `PhysicsConfig`: https://frc5572.github.io/FRC2026/frc/robot/sim/FuelSim.html , https://frc5572.github.io/FRC2026/frc/robot/sim/FuelSim.PhysicsConfig.html ; team 2412's docs describe wrapping FuelSim in their sim: https://mintlify.wiki/robototes/REBUILT2026/simulation/overview (404 when fetched)
