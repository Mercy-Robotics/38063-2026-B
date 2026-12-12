# Topic: trajectory calculation and motion optimization

Research for the Queen Bee match simulator (runs the real Java robot code on a laptop) and for Kinetic (dashboard, Auto
Builder, simulator). Written 2026-12-11. This is a cross-tool synthesis. It builds on the per-tool files in this folder
and does not repeat them; where a detail is already written down, this file points to it:

- `tool-path-tools.md`: Choreo's swerve NLP, PathPlanner's motor-curve passes and AD*, WPILib's forward and backward
  pass, Road Runner 1.0 profiles and controller, Pedro 3 Foresight and FusionLocalizer, the setpoint generator.
- `tool-mosim.md`: MoSim's closed-form jerk-limited `v(s)` and traction-limited braking bisection.
- `tool-vendor-sim.md`: CTRE Motion Magic (trapezoid, S-curve, Expo) and REV MAXMotion.
- `tool-wpilib-maple.md`: `ExponentialProfile`, WPILib 2027 `OCP`, SysId.
- `code/docs/design/notes-kinetic.md`: Kinetic's grid A* pathfinder, generator, holonomic controller, Pedro converter
  (gap G3).

Tags: [UNVERIFIED] = could not confirm in a primary source. [calc] = math I derived, not taken from a source.
[analysis] = my judgment. Source code was read on github.com through `gh api` file reads (text only). Nothing was cloned,
built, or run. Kinetic's own generator was read in the local Kinetic checkout.

---

## 0. The short version

1. **Every tool splits motion into three jobs: shape, timing, following.** Choreo is the only one that solves shape and
   timing together. Pedro (2 and 3) is the only family that skips time parameterization: it decides speed each loop
   from a braking model (zero-power deceleration in Pedro 2, Foresight in Pedro 3).
2. **Path shape choice changes jerk, not just looks.** Sideways (centripetal) acceleration is `v²·κ`. A curvature jump
   at a cubic Bezier join (Pedro, PathPlanner, Kinetic) is an instant jump in sideways acceleration. At 40 in/s, going
   from straight to a 20 in radius is an 80 in/s² (0.21 g) step [calc]. WPILib's quintic splines avoid this by design.
   No FIRST tool I found uses clothoids.
3. **Fixed-path timing is a solved problem in the literature** (Bobrow 1985, convex form by Verscheure 2009 and Lipp and
   Boyd 2014, TOPP-RA 2018). The FRC and FTC "forward and backward pass" is the simple special case. TOPP-RA is the
   natural upgrade when constraints couple (mecanum wheel limits, motor curve, traction): each step is a tiny 2-variable
   linear program.
4. **Choreo's solver (Sleipnir) is now confirmed in source** as an IPOPT-style interior-point method with a filter line
   search, inertia-correcting regularization, and a sparse LDLᵀ solve (barrier update in
   `solver/util/barrier_parameter.hpp`, inertia correction in `solver/util/kkt_solver.hpp`; `docs/algorithms.md`
   gives the method but not these rules). Choreo's default sample spacing is 0.05 s, set as the new-path default
   `targetDt` in `src/document/PathListStore.ts` (`addDefaultPath()` and `addPath()`); `intervals.rs` only applies it,
   with an "anti-tunneling" cap. This closes two [UNVERIFIED] items in `tool-path-tools.md`.
5. **No path tool limits jerk.** The jerk cost of a 1-D S-curve has a clean closed form: it adds exactly `A/J` seconds to
   a trapezoid move that reaches cruise speed [calc]. That makes "should the turret or lift be jerk-limited?" a cheap
   question to answer.
6. **Followers split into time-indexed** (WPILib, Choreo, PathPlanner, Road Runner 1.0, Kinetic: chase where the robot
   should be now) **and path-indexed** (Pedro 2 and 3, pure pursuit, guiding vector fields: chase the nearest point on
   the path). A sim must test both failure styles: time-indexed followers lunge after a bump; path-indexed ones arrive
   late.
7. **For the Queen Bee sim:** the sim must not plan or smooth anything itself. It runs Queen Bee's planner and Pedro,
   and its job is an honest plant plus scoring: tracking error, time against a computed lower bound, peak acceleration
   and jerk, and slip. **For Kinetic:** add a curvature and jerk view and a "smooth this join" tool to the Auto Builder,
   a motor-curve and mecanum-wheel constraint in the generator, and a TOPP-RA-style lower-bound time.

---

## 1. The pipeline and the families

| Family | Shape | Timing | Following | Tools |
|---|---|---|---|---|
| Fix the path, then time it | User spline (Bezier, Hermite) | Forward and backward pass over arc length | Time-indexed feedforward plus PID | WPILib, PathPlanner, Road Runner 1.0, Kinetic |
| Optimize shape and timing together | Solver output (samples) | Same solve | Time-indexed feedforward plus PID | Choreo (Sleipnir), WPILib 2027 `OCP` |
| No time plan | User Bezier | None; speed chosen each loop from "can I still stop" | Path-indexed vector sum | Pedro 2 (zero-power deceleration), Pedro 3 (Foresight) |
| Geometric chase | Polyline or spline | Simple ramp | Lookahead point or vector field | Pure pursuit (1712), Road Runner 0.5 GVF |
| 1-D profiles | Not a path: one joint | Closed-form trapezoid, S-curve, exponential | PID plus feedforward on the joint | WPILib, CTRE, REV, Kinetic `KineticProfile`, MoSim |
| Search, then fit | Grid or graph search, then smoothing | Any of the above | Any of the above | Kinetic A*, PathPlanner AD* |

---

## 2. Path representations

### 2.1 What each tool uses

| Representation | Math | Continuity at joins | Who uses it | Source |
|---|---|---|---|---|
| Cubic Bezier | `B(t) = Σ C(3,i)(1−t)^(3−i)tⁱPᵢ`, t in [0, 1] | Position always; tangent direction only if the handles line up; curvature usually jumps | PathPlanner, Kinetic `.kpath`, Pedro (cubic is the common case) | `tool-path-tools.md`, notes-kinetic |
| Any-degree Bezier | Same with n+1 points | Same | Pedro `BezierCurve` (any number of control points) | https://raw.githubusercontent.com/Pedro-Pathing/PedroPathing/main/core/src/main/java/com/pedropathing/paths/curves/bezier/BezierCurve.java |
| Clamped cubic (interior points only) | Hermite cubics; interior tangents from a tridiagonal solve (Thomas algorithm) | C2 (curvature continuous) through interior points | WPILib when interior waypoints are `Translation2d` | https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/spline/SplineHelper.java |
| Quintic Hermite | Each axis `a t⁵ + … + f`; endpoint value, first, and second derivative fixed | C2 if second derivatives match | WPILib when all waypoints are `Pose2d`; Road Runner 1.0 `QuinticSpline1d` | SplineHelper above; https://raw.githubusercontent.com/acmerobotics/road-runner/master/road-runner/core/src/main/kotlin/com/acmerobotics/roadrunner/Curves.kt |
| Arc-length reparameterized curve | `t(s)` table so the path is indexed by distance | Inherits | Road Runner 1.0 `ArclengthReparamCurve2d`; Pedro's t to distance map; Kinetic sampler (0.5 in) | Curves.kt above |
| Clothoid (Euler spiral) | `κ(s) = κ₀ + c·s`; position from Fresnel integrals | Curvature continuous, linear in distance | None found in FIRST tools | Bertolazzi and Frego, https://arxiv.org/abs/1305.6644 |
| Polyline with lookahead | Points every few inches, smoothed | Depends on smoothing | Team 1712 adaptive pure pursuit | https://www.chiefdelphi.com/uploads/default/original/3X/b/e/be0e06de00e07db66f97686505c3f4dde2e332dc.pdf |
| Optimizer samples | (x, y, θ, v, a, …) every dt; constant acceleration between samples | Velocity continuous; acceleration steps | Choreo `.traj` | `tool-path-tools.md` 4.3 |

### 2.2 Details that matter, read in source

- **WPILib's quintic default sets curvature to zero at every waypoint.** The control vector for each `Pose2d` is
  `(x, 1.2·chord·cos θ, 0)` and `(y, 1.2·chord·sin θ, 0)`: tangent length 1.2 times the straight-line distance to the
  next point, second derivative 0. So the path is curvature-continuous, but it straightens out at each waypoint.
  `optimizeCurvature` (from Sprunk's 2008 thesis, section 4.1.2) replaces the zero with a distance-weighted average of
  the second derivatives a cubic spline would have there: `ddx = α·ddxA + β·ddxB`, `α = d_BC/(d_AB + d_BC)`.
  Source: SplineHelper above.
- **Road Runner 1.0's arc length** uses adaptive Simpson integration with a Richardson step
  (`i1 = (16·i2 − i1)/15`), seeded by an 8-point estimate. Its derivatives with respect to distance are carried with
  dual numbers (`DualNum`), so heading, curvature, and their rates come out exactly, not by finite differences.
  Source: https://raw.githubusercontent.com/acmerobotics/road-runner/master/road-runner/core/src/main/kotlin/com/acmerobotics/roadrunner/Math.kt
- **Pedro's curvature** is `κ = (x′y″ − y′x″)/|r′|³` on the Bezier (see `tool-path-tools.md` 5).

### 2.3 Why curvature continuity matters on a holonomic robot [calc]

A mecanum robot does not need a smooth path to steer, but its wheels still feel `a_n = v²·κ` sideways. A curvature
step Δκ at speed v is a step `v²·Δκ` in sideways force, so sideways jerk is unbounded there. In practice that shows up
as a wheel slip blip, a heading wobble, and a spike in the follower's correction terms at every join.

**Join rules for cubic Bezier segments** A = (P0, P1, P2, P3) and B = (Q0, Q1, Q2, Q3), Q0 = P3:
- Smooth direction (G1): P2, P3, Q1 on one line.
- Matching velocity (C1): `Q1 = 2·P3 − P2`.
- Matching curvature too (C2): also `Q2 = P1 + 4·(P3 − P2)`. This follows from `B″(1) = 6(P3 − 2P2 + P1)` and
  `B″(0) = 6(Q2 − 2Q1 + Q0)`.
- **Curvature at a segment end:** `κ(0) = (2/3)·|(P1 − P0) × (P2 − P1)| / |P1 − P0|³`, and the mirror formula at t = 1.
  This is a cheap lint: compute both sides of every join and warn when `v_planned²·|Δκ|` is over a threshold.

**Clothoids** make curvature change linearly with distance, which is exactly "bounded sideways jerk at constant speed."
G1 fitting between two poses comes down to finding the root of one nonlinear equation (Bertolazzi and Frego,
https://arxiv.org/abs/1305.6644; C++ and MATLAB code at https://github.com/ebertolazzi/Clothoids). They cost Fresnel
integrals per sample and are hard to hand-edit. [analysis] For FTC, C2 Bezier joins plus a curvature lint get most of
the benefit without a new curve type; clothoids are not worth adding to Kinetic or Pedro.

---

## 3. Timing along a fixed path (time parameterization)

### 3.1 The phase-plane view (the math under every "forward and backward pass")
Write the path as q(s) with s = distance. Then `q̇ = q′(s)·ṡ` and `q̈ = q′(s)·s̈ + q″(s)·ṡ²`. Any limit that is linear
in velocity squared and acceleration (wheel speed, wheel force, centripetal, voltage with kS, kV, kA) turns into a bound
on s̈ that depends on s and ṡ². The job is to find the fastest `ṡ(s)` that never breaks a bound.

| Method | Idea | Cost | Optimal? | Source |
|---|---|---|---|---|
| Numerical integration (Bobrow, Dubowsky, Gibson 1985; Shin and McKay 1985) | Integrate max acceleration forward and max braking backward in the (s, ṡ) plane; switch where the curves meet | O(m²N) per the TOPP-RA paper | Yes, for the given path, if switch points are found correctly | Bobrow, IJRR 4(3), 1985, doi 10.1177/027836498500400301 |
| FRC and FTC forward and backward pass (Sprunk 2008, WPILib, Road Runner, PathPlanner, Kinetic) | Same as above, but each sample's limits are evaluated once and assumed fixed for that small step | O(N) | Yes when limits do not couple acceleration and speed in a tricky way; WPILib adds a repair loop when they do | `tool-path-tools.md` 4.2 |
| Convex reformulation (Verscheure et al. 2009; Lipp and Boyd 2014) | Change variables: `b(s) = ṡ²`, `a(s) = s̈`, so `b′ = 2a`; time `= ∫ ds/√b` is convex; constraints stay linear | Second-order cone program, banded KKT | Globally optimal | Verscheure, IEEE TAC 54(10), 2009, doi 10.1109/TAC.2009.2028959; Lipp and Boyd, https://stanford.edu/~boyd/papers/speed_opt.html |
| TOPP-RA (Pham and Pham 2018) | Backward pass computes the "controllable set" of `b` at each grid point by small LPs; forward pass picks the largest feasible `a` greedily | O(mN), linear in constraints and grid size | Yes on the grid (asymptotically) | https://arxiv.org/abs/1707.07239 |

**Why TOPP-RA fits FTC well [analysis].** At each grid point the unknowns are just (a, b). Mecanum wheel-speed limits,
wheel-force limits, a friction cap, and a centripetal cap are all linear inequalities in (a, b) once the path and its
heading profile are fixed. A 2-variable LP is solved by checking a handful of corner points, so the whole thing is a
few microseconds per sample in plain Java or TypeScript, with no solver library.

**What the simple pass gets wrong.** The motor curve (torque falls as speed rises) is linear in ṡ, not in `b = ṡ²`.
PathPlanner handles it by evaluating the limit at the speed already reached in the pass (`tool-path-tools.md` 2.2).
That is fine for a forward pass; in TOPP-RA the same trick works if the limit is linearized at the previous step's
speed [calc]. Either way, the result can be slightly optimistic in the backward pass; the error shrinks with sample
spacing.

### 3.2 Where each tool sits

| Tool | Constraints in the timing | Sample spacing | Jerk |
|---|---|---|---|
| WPILib | Max speed and acceleration, centripetal, mecanum and swerve wheel speed, differential voltage, regions | 0.127 m along, 0.00127 m across, 0.0872 rad | None |
| Road Runner 1.0 | Wheel speed (with lateral multiplier), angular, constant accel limits | Exact constant-acceleration pieces, extra samples where heading turns fast | None |
| PathPlanner | Per-module motor curve with current limit and loss torque, traction, curvature | Per path point | None |
| Kinetic | Max speed (shared with rotation: `v ≤ v_wheel/(1 + dθ/ds·r_eff)`), centripetal `√(a_c/κ)`, angular speed and acceleration, zero speed at corners, constraint zones; constant accel and decel | 0.5 in | None |
| Choreo | Full rigid-body dynamics, per-module force and speed (see 4) | Time grid (0.05 s default) | None |

Kinetic source read: `robot-lib/src/com/kinetic/auto/KineticTrajectoryGenerator.java` in the local Kinetic checkout
(release build of the robot library). [analysis] Kinetic's time step uses `dt = 2·ds/(v_prev + v)`, the same trapezoid
rule as PathPlanner, and has no motor curve, so it overestimates acceleration near top speed.

---

## 4. Time-optimal control: Choreo and Sleipnir (new details)

The NLP itself (variables, constant-acceleration steps, Newton's laws per sample, per-module force and speed limits,
`min Σdt`) is in `tool-path-tools.md` 2.1 and 4.3. New here:

### 4.1 How many samples Choreo uses (closes an [UNVERIFIED] item)
Sources: the interval logic is in https://github.com/SleipnirGroup/Choreo/blob/main/src-core/src/generation/intervals.rs ,
which has no default of its own. The 0.05 s default is in
https://github.com/SleipnirGroup/Choreo/blob/main/src/document/PathListStore.ts : both `addDefaultPath()` and
`addPath()` set `targetDt: env.vars().createExpression("0.05 s", "Time")` in the path parameters and `targetDt: 0.05`
in the snapshot (around lines 83, 93, 122, and 132 at the time of reading; line numbers shift with edits).
- For each segment: estimate the time with a trapezoid for translation (max wheel speed × radius, and acceleration
  `4·(τ_max/r)/m`) plus a trapezoid for rotation (speed and acceleration divided by the module radius), after applying
  any max-velocity, max-acceleration, or max-angular-velocity constraints on that segment.
- Trapezoid time: `d/v + v/a` if `d > v²/a`, else `2·√(d/a)`.
- `dt = min(targetDt, dt_ceiling)`, where the **anti-tunneling ceiling** is the smallest module-to-module spacing divided
  by the top wheel speed, so the robot cannot jump past a thin keep-out between two samples.
- Samples in the segment `= ceil(total_time/dt)`. The user can override per waypoint.

### 4.2 What Sleipnir does inside (closes an [UNVERIFIED] item)
Sources: https://github.com/SleipnirGroup/Sleipnir/blob/main/docs/algorithms.md gives the method and cites Wächter and
Biegler, with SQP and Newton sections, but does **not** state the barrier or inertia rules. Those come from the headers
under https://github.com/SleipnirGroup/Sleipnir/tree/main/include/sleipnir/optimization/solver :
`ipm.hpp` (main loop, τ update), `util/barrier_parameter.hpp` (μ update and subproblem tolerance),
`util/kkt_solver.hpp` (inertia correction), plus `util/fraction_to_the_boundary_rule.hpp`, `util/sparse_ldlt.hpp`,
and `util/filter.hpp`.

- **Problem form:** `min f(x)` subject to `cₑ(x) = 0`, `cᵢ(x) ≥ 0`. Derivatives come from Sleipnir's own
  reverse-mode automatic differentiation (exact gradients and Hessians, no finite differences).
- **Method:** primal-dual interior point with slacks s and duals y, z, following Wächter and Biegler's IPOPT paper and
  Nocedal and Wright chapter 19 (both cited in the docs). Sleipnir also ships an SQP solver (equality-only problems) and
  a plain Newton solver (unconstrained).
- **Each step** solves the reduced system
  `[H + AᵢᵀΣAᵢ, Aₑᵀ; Aₑ, 0]·[pˣ; −pʸ] = −[∇f − Aₑᵀy − Aᵢᵀ(μS⁻¹e − Σ(cᵢ − s)); cₑ]` with `Σ = S⁻¹Z`, then
  `pˢ = cᵢ − s + Aᵢpˣ`, `pᶻ = μS⁻¹e − z − Σpˢ`.
- **Barrier update** (`util/barrier_parameter.hpp`): `μ ← max(μ_min, min(κ_μ·μ, μ^θ_μ))` with κ_μ = 0.2 and
  θ_μ = 1.5. `ipm.hpp` repeats this while `μ > μ_min` and the barrier-subproblem error is at most `κ_ε·μ` (κ_ε = 10).
- **Fraction to the boundary** (`ipm.hpp`): step length α is the largest value in (0, 1] that keeps
  `s + α·p ≥ (1 − τ)·s`, with `τ = max(τ_min, 1 − μ)` and τ_min = 0.99.
- **Globalization:** a filter line search (cost versus constraint violation, chapter 15 of Nocedal and Wright), with
  second-order corrections when the first trial step is rejected, and a feasibility-restoration phase with a cycle
  detector when the step gets too small.
- **Linear algebra:** sparse LDLᵀ (Eigen sparse Cholesky module) with Ruiz equilibration and iterative refinement. The
  symbolic factorization is reused every iteration. **Inertia correction** (`util/kkt_solver.hpp`): if the matrix
  does not have exactly n positive and m_e negative eigenvalues (or has a near-singular pivot), add δ to the Hessian
  block (start 1e-4, or half the last δ with a floor of √ε/100; multiply by 10 until it works) and −γ to the constraint
  block when the factorization is singular (γ from √ε/3000 up to √ε, ×10 each try). Above 1e20 it gives up.
- **Defaults:** tolerance √ε (about 1.5e-8 for double), 5000 iterations max, optional wall-clock limit. Choreo passes
  its own tolerance (1e-4, per `tool-path-tools.md`).
- **Optimal-control helper (`OCP`):** transcription by direct transcription, direct collocation (cubic pieces with a
  midpoint slope check), or single shooting; time steps fixed, all variable, or equal but variable. Dynamics can be
  `dx/dt = f(t, x, u)` or a discrete map. This is what WPILib 2027 builds on (`tool-wpilib-maple.md`).
  Source: `include/sleipnir/optimization/ocp/*.hpp`.

### 4.3 Accuracy, cost, limits [analysis]
- **Size:** about 19 unknowns per sample for a 4-module robot (pose 4, velocity 3, acceleration 3, 8 forces, plus dt).
  A 3 s segment at 0.05 s is 60 samples, so about 1,100 unknowns with banded sparsity: desktop-easy, Control-Hub-hard.
  I found no published solve-time numbers [UNVERIFIED].
- **Accuracy is set by the model, not the solver:** one constant max torque at all speeds, `μ·m·g/4` per wheel, no
  slip, no mecanum mode. The solution is locally optimal only (the problem is nonconvex).
- **Python route:** Sleipnir is on PyPI as `sleipnirgroup-jormungandr`, so a desktop tool could build a mecanum version
  of Choreo's problem without C++ (wheel force `F = Jᵀ·f`, see `tool-path-tools.md` 2.1 caveat).
- **Other solvers used the same way in robotics:** IPOPT through CasADi, and acados for real-time MPC. I found no FTC
  team using them [UNVERIFIED; not searched exhaustively].

---

## 5. One-dimensional motion profiles (turret, hood, lift, heading)

### 5.1 Comparison

| Profile | Shape | Inputs | Closed form? | Jerk | Who |
|---|---|---|---|---|---|
| Trapezoid | Accel at A, cruise at V, brake at A | V, A | Yes | Unbounded at 4 corners | WPILib `TrapezoidProfile`, Kinetic `KineticProfile`, REV MAXMotion, CTRE Motion Magic (no jerk) |
| S-curve (7 segments) | Jerk ±J ramps the acceleration up and down | V, A, J | Yes (with a case split) | ≤ J | CTRE Motion Magic with jerk, Road Runner 0.5 1-D, MoSim `v(s)` |
| Exponential | Full voltage; velocity approaches `u/kV` like a first-order system | kV, kA, max volts | Yes | Bounded by the motor itself | WPILib `ExponentialProfile`, CTRE Motion Magic Expo |
| Time-optimal with arbitrary target state (Ruckig) | Up to 7 jerk-limited phases, any start and end position, speed, and acceleration; multi-axis time sync | V, A, J per axis | Yes, by enumerating profile types and solving polynomials | ≤ J | Ruckig (C++, LGPL community version), https://arxiv.org/abs/2105.04830 |

### 5.2 Math worth having

- **WPILib trapezoid with a moving start** (source:
  https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/trajectory/TrapezoidProfile.java):
  pretend the move started and ended at rest. Add the "cutoff" distances `v₀²/(2A)` and `v_goal²/(2A)` to the real
  distance, build a full trapezoid, then cut off the parts before v₀ and after v_goal. If the full-speed distance is
  negative, the peak time becomes `√(D_full/A)`. The function is stateless: every call rebuilds the whole profile from
  the state you pass in.
- **S-curve time [calc].** With V ≥ A²/J (A is reached), speeding up from 0 to V takes `T = V/A + A/J` and covers
  `V·T/2`. If the move is long enough to cruise, the total time is
  `t = D/V + V/A + A/J`.
  The trapezoid is `D/V + V/A`. **So a jerk limit costs exactly A/J seconds** on any move that reaches cruise. Example:
  A = 50 in/s², J = 500 in/s³ costs 0.1 s. For a turret (say A = 20 rad/s², J = 400 rad/s³) it costs 0.05 s.
- **Exponential profile:** see `tool-path-tools.md` 2.3 and `tool-wpilib-maple.md`; top speed is `u_max/kV` and the
  speed-up slows naturally, which makes it the honest profile for a motor with no current limit.
- **Feed the profile the last setpoint or the measurement?** Feeding back the last setpoint gives a smooth reference
  that ignores disturbances. Re-planning from the measured state (MoSim does this, `tool-mosim.md`) recovers from bumps
  but can chatter with a noisy encoder. [analysis] For the turret, use the setpoint, and re-plan from measurement only
  when the error passes a threshold (after a hit or a stall).

---

## 6. Pathfinding on the fly

| Method | How | Path quality | Cost on a 141 in FTC field | Who |
|---|---|---|---|---|
| Grid A* then string-pull and Bezier fit | 2 in cells, inflated by the robot footprint | Near shortest; grid artifacts removed by string pulling | One search per call, allocates a grid | Kinetic `KineticPathfinder` (notes-kinetic) |
| AD* (anytime, dynamic) | Inflated heuristic ε 2.5 lowered toward 1.0; repairs when obstacles move | Improves while it runs | Background thread | PathPlanner `LocalADStar` (`tool-path-tools.md` 4.4) |
| Visibility graph | Grow each keep-out polygon by the robot radius; nodes are the corners; edges are clear straight lines; run Dijkstra or A* | Exactly shortest for a round robot among polygons | With about 40 corners, about 800 edge checks, well under a millisecond [calc] | None found in FIRST tools |
| Theta* or other any-angle grid searches | A* that allows straight lines across many cells | Near shortest without string pulling | Similar to A* | None found in FIRST tools |
| RRT*, hybrid A*, lattice planners | Sampling or motion primitives | Handle steering limits | High; aimed at cars | Not needed for a holonomic FTC robot [analysis] |

Replanning rules worth copying: PathPlanner only replans when more than 2.0 m from the goal and starts the new path at
the robot's current position and speed (`tool-path-tools.md` 4.4). Pedro has no pathfinder: a new path is just a
Bezier from the current pose.

[analysis] FTC keep-outs are a few rectangles and polygons, so a visibility graph is both exact and cheaper than a grid.
Kinetic's A* is fine at decision points. The visibility graph matters only if Queen Bee wants to replan often (for
example, around a moving opponent).

---

## 7. Followers

### 7.1 Control laws (read in source)

| Follower | Indexed by | Law | Source |
|---|---|---|---|
| WPILib `HolonomicDriveController` | Time | `vx = v_ref·cos θ_path + PID_x(x_ref − x)`, same for y; heading from a `ProfiledPIDController` (continuous input) toward a separate heading target | https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/controller/HolonomicDriveController.java |
| Choreo, PathPlanner, Kinetic | Time | Sample's field speeds plus PID on x, y, heading | `tool-path-tools.md` 5; notes-kinetic |
| Road Runner 1.0 `HolonomicController` | Time | Target velocity plus gains on SE(2) pose error and velocity error, then kS, kV, kA feedforward divided by battery voltage | `tool-path-tools.md` 5 |
| RAMSETE (tank) | Time | `k = 2ζ·√(ω_ref² + b·v_ref²)`; `v = v_ref·cos e_θ + k·e_x`; `ω = ω_ref + k·e_θ + b·v_ref·sinc(e_θ)·e_y`; defaults b = 2, ζ = 0.7; **deprecated in WPILib since 2025** | https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/controller/RamseteController.java |
| LTV unicycle (tank) | Time | Linearize `ẋ = v cos θ, ẏ = v sin θ, θ̇ = ω` in the robot frame at θ = 0: A has the single entry v (y row, heading column), B maps (v, ω). Solve the discrete Riccati equation for every 0.01 m/s from −9 to 9 m/s and store the LQR gain `K = (BᵀSB + R)⁻¹BᵀSA` in a lookup table; near zero speed use 1e-4 to keep it solvable. Default tolerances x 0.0625 m, y 0.125 m, heading 2 rad | https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/controller/LTVUnicycleController.java ; Veness, *Controls Engineering in FRC*, section 8.9 |
| Pure pursuit (adaptive, Team 1712) | Path (lookahead point) | Find the point a lookahead distance L ahead on the path; curvature to reach it `κ = 2·x_local/L²`; wheel speeds from κ; target speed from a precomputed, rate-limited profile | 1712 paper above |
| Guiding vector field (Road Runner 0.5 `GVFFollower`) | Path (projection) | Direction `τ − k_N·e·n` (tangent minus normal times signed cross-track error), normalized; heading P control toward that direction; speed `min(v_last + a·dt, √(2·a·d_remaining), v_max)` | https://github.com/acmerobotics/road-runner/blob/v0.5.6/core/src/main/kotlin/com/acmerobotics/roadrunner/util/GuidingVectorField.kt ; Kapitanyuk et al., https://arxiv.org/abs/1610.04391 |
| Pedro 2.x vector follower | Path (closest point) | Sum of vectors, each capped: **drive** = PIDF on a velocity error (target `√(2·a_zp·4·braking·d)` per body axis, minus the speed the robot would lose coasting there, then a scalar Kalman filter); **translational** PIDF on cross-track error; **heading** PIDF; **centripetal** `c·m·(v·t̂)²·κ` pointed along the path normal. Corrective = centripetal plus translational scaled to fit under max power | https://github.com/Pedro-Pathing/PedroPathing/blob/v2.1.2/core/src/main/java/com/pedropathing/VectorCalculator.java ; `ErrorCalculator.java` same tag |
| Pedro 3 Foresight | Path (closest point and projected stopping pose) | Braking-model speed limit plus a priority power allocator | `tool-path-tools.md` 2.5 and 5 |

### 7.2 Comparison [analysis]

| Property | Time-indexed (WPILib, Choreo, PathPlanner, RR 1.0, Kinetic) | Path-indexed (Pedro, pure pursuit, GVF) |
|---|---|---|
| Needs a timed trajectory | Yes | No (Pedro 3 needs a measured braking model instead) |
| After a bump or a stall | Reference keeps moving; the robot lunges to catch up, can saturate and slip | Picks up from the closest point; arrives later |
| Arrival time | Predictable, good for timed event markers | Varies with battery and contact; markers should key on path progress |
| Feedforward quality matters | A lot (kV, kA) | Less for the path, but braking constants matter a lot |
| Cost per loop | Lookup plus a few PIDs | Closest-point search (Pedro: up to 11 evaluations and 10 Newton steps, twice in Foresight) |
| Typical failure to test in a sim | Overshoot after a stall, end-of-time stop before reaching the goal (RR ends on time only) | Stops short or overshoots when the braking model is off; parametric end at t ≥ 0.975 |

### 7.3 Teleop limits
Physics-based teleop limiting (the setpoint generator) is in `tool-path-tools.md` 4.6. Slew-rate limiters (a fixed
change per second on each joystick axis) are the cheap alternative and are what most FTC code uses [analysis].

---

## 8. Master comparison

| Approach | Math | Accuracy | Cost | Main limit |
|---|---|---|---|---|
| Constant-limit forward and backward pass (WPILib, RR 1.0, Kinetic) | Phase-plane bounds, O(N) | Good shape timing; too optimistic near top speed | Microseconds per sample | No motor curve, no jerk, no coupling across wheels |
| Motor-curve passes (PathPlanner) | Same plus DC motor, current limit, loss torque, traction | Better near top speed and under a current limit | Same | Swerve only; no jerk |
| TOPP-RA or convex TOPP | Controllable sets or SOCP in (a, b = ṡ²) | Optimal for the path and model | O(mN) tiny LPs or a cone program | Path shape fixed; velocity-dependent limits need linearizing |
| Full NLP (Choreo on Sleipnir) | Interior point, filter line search, sparse LDLᵀ | Locally optimal for shape and timing | Desktop seconds-scale [UNVERIFIED]; not on the robot | Model is simple; nonconvex; swerve or tank only |
| Trapezoid 1-D | Closed form | Exact for the model | Trivial | Infinite jerk at corners |
| S-curve 1-D | Closed form with cases | Exact | Trivial | Costs A/J seconds per move |
| Exponential 1-D | Closed form from kV, kA | Matches a motor with no current limit | Trivial | Wrong if a current limit is active |
| Ruckig | Polynomial root finding over profile types | Time-optimal with jerk, any target state | Microseconds | C++, LGPL; would need a port |
| Time-indexed PID plus feedforward | Linear feedback | Good with good feedforward | Trivial | Lunges after disturbances |
| LTV / LQR | Riccati per speed, lookup | Best-tuned linear feedback | Table built once | Tank only in WPILib; needs a model |
| Pedro vector or Foresight | Closest point plus braking model | Good and robust to bumps | Moderate per loop | Arrival time varies; constants drift with battery |
| Pure pursuit, GVF | Geometry | Cuts corners (pure pursuit); smooth convergence (GVF) | Cheap | Heading and holonomic use are bolted on |

---

## 9. What best fits (a): the FTC desktop match sim running real Java robot code

The sim must exercise Queen Bee's planner, the Pedro converter, and Pedro's follower exactly as the robot runs them. So
the sim should **not** plan, smooth, or follow anything itself. Its motion jobs are:

1. **Honest plant.** Coast and brake behavior, motor curve, current limit, traction, mecanum force map (already the top
   idea in `tool-path-tools.md`). Pedro's acceptance test (AutoTune in the sim gives the robot's `ForesightConfig`)
   stays the gate.
2. **Run the follower at the real loop rate.** Step Pedro with the modeled Control Hub loop time, not the sim tick, so
   the closest-point search and braking model see realistic dt (see `tool-ftc-sims.md` idea 1).
3. **Score every path run** from the true state (not the estimate), logged per leg:
   cross-track error (RMS and max), along-track lag, heading error, time to finish, end pose error, peak and RMS
   acceleration, **peak jerk** (finite difference of acceleration with a light low-pass, since raw differencing is
   noisy), wheel slip time, and peak current.
4. **A lower-bound time for each leg.** Compute a TOPP-RA-style time for the same Bezier chain with the sim's own wheel,
   motor, and traction limits. Report `efficiency = lower bound / achieved`. A drop between commits flags a follower or
   constant regression without anyone watching the run.
5. **Curvature lint as a JUnit check.** For every committed `.kpath` and every pathfinder result in the regression
   matches, compute `v²·|Δκ|` at each Bezier join (section 2.3) and fail above a limit (start around 0.15 g and tune).
6. **Mechanism profiles.** Use the S-curve closed form (section 5.2) for the turret and hood moves if the sim shows
   camera blur or ball jostling from snaps; the time cost is A/J and easy to log. Use the exponential profile for the
   lift. Ruckig is C++ and LGPL, so write the 7-segment case logic in Java (or use MoSim's closed form as a reference,
   ideas only).
7. **Pathfinding budget.** Call Kinetic's A* at the same decision points as on the robot, time it in the sim, and keep a
   JUnit cap. Replan with PathPlanner's rules (start at the robot's pose and speed, skip when near the goal).
8. **Known-answer tests.** Trapezoid and S-curve times against the closed forms, and the Bezier-to-Pedro conversion
   shape error (already planned in notes-kinetic). Tank followers (RAMSETE, LTV unicycle) do not apply to a mecanum
   robot and need no tests.

## 10. What best fits (b): Kinetic's dashboard and simulator

These are generic features (no team names or numbers in Kinetic), proposed as gap requests:

1. **Auto Builder curvature and jerk view.** Plot κ(s), sideways acceleration `v²κ`, and jerk along the timed path;
   mark joins where curvature jumps. Add a "smooth join" action that sets the next handle by the C1 and C2 rules
   (section 2.3), and a warning threshold in g.
2. **Generator upgrade, in order of value:** (a) motor-curve acceleration limit with a current limit and loss torque
   (PathPlanner's method, with a mecanum force map); (b) per-wheel speed and force limits with mecanum kinematics
   instead of the shared `v_wheel/(1 + dθ/ds·r_eff)` cap; (c) TOPP-RA's two-pass structure with tiny LPs when (a) and
   (b) couple. Keep the current constant-limit mode as the default for teams that have not measured anything.
3. **Lower-bound time** shown next to each path's planned time, plus the efficiency number when a run is replayed.
4. **Optional desktop optimizer.** A Choreo-style full solve is the only way to change the path shape for time, but it
   needs a mecanum force model and a solver. The cheapest route is a separate Python tool on Sleipnir's PyPI package.
   [analysis] Worth it only after (1) to (3); PathPlanner's genetic shape search is a simpler alternative.
5. **Mechanism profile preview.** On the Mechanisms page, overlay trapezoid, S-curve, and exponential profiles for the
   same move with their times, peak current, and the A/J cost, so a team can pick one with numbers.
6. **Follower view in Kinetic's sim.** Show the follower's reference point (time-indexed target or Pedro's closest and
   projected pose) next to the true pose, and log the scores from section 9, item 3, so Drive Tuning can compare
   constants across runs.
7. **Pathfinder:** keep A* for now; add a visibility-graph mode later if live replanning around opponents is wanted.
   Replan with the start-at-current-state rule.

---

## 11. Open items
- No published Choreo or Sleipnir solve times found [UNVERIFIED].
- No FTC team found using clothoids, TOPP-RA, IPOPT, acados, or MPC for drive paths (searches were not exhaustive)
  [UNVERIFIED].
- Pedro 3's Foresight path-end and heading interpolation details are in `tool-path-tools.md`; the Pedro 3 heading API
  used by the converter is still open in notes-kinetic.
- Team Frozen Code's "Black Ice" FTC follower (centripetal, translational, heading, drive vectors in that order, per a
  search summary) could not be read; its page returned 404 [UNVERIFIED].
- The motor-curve linearization in TOPP-RA (section 3.1) and the jerk thresholds in sections 9 and 10 are my proposals
  and need checking against sim and robot data.

## 12. Sources
- Sleipnir docs and solver source: https://github.com/SleipnirGroup/Sleipnir/blob/main/docs/algorithms.md ;
  https://github.com/SleipnirGroup/Sleipnir/tree/main/include/sleipnir/optimization ;
  https://github.com/SleipnirGroup/Sleipnir/blob/main/include/sleipnir/optimization/solver/util/barrier_parameter.hpp ;
  https://github.com/SleipnirGroup/Sleipnir/blob/main/include/sleipnir/optimization/solver/util/kkt_solver.hpp ;
  https://github.com/SleipnirGroup/Sleipnir/blob/main/include/sleipnir/optimization/solver/ipm.hpp
- Wächter and Biegler, IPOPT filter line search (cited by Sleipnir): http://cepac.cheme.cmu.edu/pasilectures/biegler/ipopt.pdf
- Choreo interval guess: https://github.com/SleipnirGroup/Choreo/blob/main/src-core/src/generation/intervals.rs ;
  default `targetDt`: https://github.com/SleipnirGroup/Choreo/blob/main/src/document/PathListStore.ts
- WPILib v2026.2.1: SplineHelper, TrapezoidProfile, HolonomicDriveController, RamseteController, LTVUnicycleController
  (URLs in the tables above)
- Road Runner 1.0 `Curves.kt`, `Math.kt`: https://github.com/acmerobotics/road-runner/tree/master/road-runner/core/src/main/kotlin/com/acmerobotics/roadrunner
- Road Runner 0.5.6 GVF: https://github.com/acmerobotics/road-runner/tree/v0.5.6/core/src/main/kotlin/com/acmerobotics/roadrunner
- Pedro Pathing v2.1.2 `VectorCalculator.java`, `ErrorCalculator.java`: https://github.com/Pedro-Pathing/PedroPathing/tree/v2.1.2/core/src/main/java/com/pedropathing
- Pedro docs (drive vector): https://pedro-pathing.github.io/Docs/docs/pathing/drive-vector-algorithm
- Team 1712 adaptive pure pursuit: https://www.chiefdelphi.com/uploads/default/original/3X/b/e/be0e06de00e07db66f97686505c3f4dde2e332dc.pdf
- Kapitanyuk et al., guiding vector fields: https://arxiv.org/abs/1610.04391
- Bobrow, Dubowsky, Gibson 1985: doi 10.1177/027836498500400301 (record: https://www.citedrive.com/en/discovery/time-optimal-control-of-robotic-manipulators-along-specified-paths)
- Shin and McKay 1985: https://rtcl.eecs.umich.edu/rtclweb/assets/publications/1985/shin1985minimumtimecontrol.pdf
- Verscheure et al. 2009: doi 10.1109/TAC.2009.2028959 (summary: https://bengravell.github.io/knowledge-base/papers/2009_verscheure_time_optimal_path_tracking/)
- Lipp and Boyd 2014: https://stanford.edu/~boyd/papers/speed_opt.html
- Pham and Pham, TOPP-RA: https://arxiv.org/abs/1707.07239
- Berscheid and Kröger, Ruckig: https://arxiv.org/abs/2105.04830 ; https://github.com/pantor/ruckig
- Bertolazzi and Frego, clothoid fitting: https://arxiv.org/abs/1305.6644 ; https://github.com/ebertolazzi/Clothoids
- Sprunk 2008 thesis (cited by WPILib): http://www2.informatik.uni-freiburg.de/~lau/students/Sprunk2008.pdf
- Veness, Controls Engineering in FRC (cited by name in WPILib's LTV controller; link not checked [UNVERIFIED]): https://file.tavsys.net/control/controls-engineering-in-frc.pdf
- Kinetic generator: local Kinetic checkout, `app/release/win-unpacked/resources/robot-lib/src/com/kinetic/auto/KineticTrajectoryGenerator.java`
