# Practice notes: physics-based shooting and shoot-on-the-move

Research notes for the Queen Bee shot model (team 38063, BIOBUZZ 2026-27). Written 2026-12-11. These are design notes:
no code yet. Every number is either sourced, computed here from the stated inputs (marked [calc]), an estimate [est],
or something the team must measure [VERIFY]. Kinetic assumptions are marked [VERIFY against INTEGRATION.md] because
the Kinetic integration answer file was not final when this was written.

Inputs used for the Queen Bee numbers (all from the Queen Bee proposal, none measured yet):

- POLLEN: 71 mm, about 25 g [VERIFY: weigh 10+ balls]. NECTAR: 91.4 mm, about 41.3 g [VERIFY]. Both are Gopher
  ResisDent hollow polyethylene balls; the manual says sizes vary.
- Shooter (concept H, `proposal/h/spec-shooter.md`): one 5203 6000 rpm motor at 1:1, two 72 mm Gecko main wheels plus an
  82 mm steel flywheel, a 48 mm Gecko top roller on a floating arm, roller/main angular ratio G = 1.35 (surface ratio
  0.90), hood 45 to 80 deg, reflected inertia Iw = 3.05e-4 kg m^2 [est from CAD], kicker feed about 3.9 m/s at the
  pinch [est].
- HIVE up CELL: opening bottom 53.5 in, aim point about 58.3 in, opening 20 x 14 in tilted 30 deg. Ranges 40 to 140 in.
  Flight time 0.5 to 0.9 s [calc in the spec].

---

## 1. Bottom line (recommended approach)

1. **One physics model, used three ways.** A point-mass flight model with quadratic drag, Magnus lift, and (optional)
   spin decay, integrated with RK4 at 2 ms, plus a flywheel launch model (FRC 449's dual-wheel momentum model, section
   4). The same Java code: (a) builds the shot surface, (b) runs inside the desktop match sim, and (c) checks each
   chosen shot once per loop. One code path means the sim, the tests, and the robot can never disagree.
2. **Do not solve the full trajectory problem from scratch every loop.** Precompute a "shot surface" from the model:
   for each horizontal range, height step, and ground-frame launch elevation, the ground speed needed, the flight
   time, and the entry angle. Build it on the desktop at build time from the CAD-generated config (deterministic,
   versioned, unit-tested), and allow an on-robot rebuild in a background thread when a tuner changes a physics
   constant (swap the new surface in atomically). This is what the best 2026 FRC model-based teams did (5987 fit a
   surface from an offline optimizer; 5962 built a table from a sim in about 200 ms at robot start).
3. **Shoot on the move by vector subtraction in the field frame, not by iterating a shooter-frame table.** The air is
   still in the field frame, so the ball's ground velocity alone sets its path, drag included. Solve the static shot
   from the predicted release point to the fixed target in the field frame, then subtract the launch point's velocity
   (robot velocity plus yaw rate times the turret offset) to get the shooter-frame speed, hood angle, and turret angle
   (FRC 3061's method). No flight-time recursion is needed. Search the one free choice (launch elevation) for the
   best feasible shot inside the hood range (45 to 80 deg), the wheel speed range, and a minimum entry angle. Keep the
   flight-time iteration (Newton with a warm start, the 5962 and 1757 style) as a cross-check in tests.
4. **Predict the release point, not the present pose.** Push the fused pose forward by the measured
   command-to-release delay (feed time plus loop and sensor delay, about 60 to 120 ms [est, VERIFY]) using velocity and
   acceleration; the ball is ballistic after release, so acceleration is used only over that short window (the
   user's own `AimingCalculator` already does this).
5. **Fit, do not hand-tune.** Calibrate four physics numbers from slow-motion video and logged shots: launch
   efficiency per piece (exit speed versus wheel speed), drag coefficient, lift coefficient (spin), and spin ratio.
   Then keep a small, logged trim layer (per-range bias) on top, as 5962 does. Never let trims grow silently: log
   them and refit the physics when they drift.
6. **Gate every shot on a confidence score** (solver feasible, wheel speed within band at feed, turret on target, pose
   fresh, Limelight fix recent, speed and turn rate under the tuned limits). One failed gate means no shot (the 1757
   and 5962 scoring style). In TeleOp full auto-score this gate is the trigger.
7. **Start shoot-on-the-move slow** (about 0.5 m/s and 60 deg/s [est]) and raise the limits only as logged hit rates
   allow. Teach the drive team (and the AUTO planner) to move across the shot line, not straight at or away from the
   HIVE (Oblarg's geodesic result).

The biggest single error source for Queen Bee is exit speed: at 140 in, +1% exit speed raises the ball about 6 cm at
the CELL, while +1 deg of launch angle moves it only about 1.3 cm [calc]. So most effort belongs in launch-speed
modeling, wheel-speed control, and the speed calibration.

---

## 2. What top teams do

| Team / source | Year | What they did | What Queen Bee takes |
|---|---|---|---|
| 254 Cheesy Poofs | 2022 | Always-tracking turret; shooter RPM and hood from a trigonometric "sin map" of range; moving shots by a feedforward on velocity toward and across the goal (`ShootingUtil.java`); turret with a large range was judged necessary for moving shots; goal of over 90% upper-hub accuracy. 254 also used a constant time of flight, which removes the recursion. | Always-tracking turret, turret feedforward from robot motion, a constant-TOF option as a fallback mode. |
| 6328 Mechanical Advantage | 2022, 2026 | Public "Aiming on the Move" talk on the vector math; listed among 2026 teams using flight-time iteration. AdvantageKit logging and replay. | Log every shot input and output for replay; flight-time iteration as the test cross-check. |
| 1690 Orbit | 2024 | Their code release is widely cited for accurate shooter interpolation. | Smooth interpolation (no kinks) in the surface. |
| 971 Spartan | 2022 | Catapult on a 450 deg turret, full travel about 0.25 s; model-based controls culture. | Turret speed matters as much as shooter accuracy for moving shots. |
| 1678 Citrus Circuits | 2022 | Heavy flywheels so speed holds through multi-ball volleys; long contact time for consistency; printed rack hood. Hooded shooters that year used back rollers mainly to control backspin. | Flywheel inertia and contact time; spin control by the roller ratio. |
| 2910, 3476 | 2022-2026 | No public shot-model write-up found in this pass [VERIFY: their binders]. | none yet |
| 5987 Galaxia | 2026 | Full RK4 drag model; a constrained optimizer (Sleipnir) solved hood, turret, and exit speed for every (range, vx, vy); the result was fitted with polynomials and exported as one Java class. Drop test from 5 m gave Cd about 0.63 for their foam ball. Objective changed from "shortest flight" (gave flat shots) to "lowest launch speed" with a minimum entry angle. Calibrated wheel speed to ball speed with a 2nd-order fit. Capped drive speed at 2 m/s while shooting. | The offline-surface idea, the entry-angle constraint, minimum-speed objective, a fitted speed map. |
| 5962 perSEVERE (open source, MIT) | 2026 | Three Java files: a sim (2D and full 3D with Magnus, spin decay) builds the table at robot start in about 200 ms; Newton solver on flight time with a warm start (usually 1 iteration); latency prediction; confidence 0 to 100; per-distance RPM corrections plus a live offset. | Warm start, confidence gate, correction layers. |
| 1757 Westwood | 2026 | Ported 5962's solver: drift modeled as (1 - e^(-ct))/c with c = 0.24 1/s; Newton with at most 10 iterations, 1 ms tolerance; pose pushed ahead by 30 ms vision + 20 ms mechanism latency (they cite 15 cm error at 3 m/s without it); confidence as a weighted geometric mean of convergence, velocity steadiness, heading, and range (1 to 6 m); fire only above 30. | Latency numbers as a starting point, the geometric-mean gate. |
| 3061 Huskie (physicist's post) | 2026 | Closed-form shoot-on-the-move: subtract robot velocity from the static launch velocity vector (Galilean relativity), add the yaw-rate term for an off-center shooter. Equations always have an answer but can ask for a hood angle the hardware cannot reach. Rule of thumb: from 6 m moving away at 2 m/s with 1.5 s flight, you need about 3 m more reach. Calibrate speed with video shot side-on from far away with rulers at more than one depth (one far ruler overstated speed). | The vector method (section 7), the feasibility check, the video setup. |
| Oblarg (WPILib) on Chief Delphi | 2026 | Flight-time recursion converges quickly if shot speed is at least twice robot speed. The best driving path keeps the virtual shot perpendicular to the motion; driving straight at or away from the goal is the hardest case at low shot speed. | Speed limits and AUTO path shaping. |
| FTC DECODE teams (14450, 21813, 28831, others) | 2025-26 | Distance-to-RPM tables, hood tables, lead angle = sideways velocity x estimated flight time, flywheel speed corrected for closing speed, Pedro velocity, Pinpoint plus AprilTag relocalization, voltage-compensated flywheel feedforward, live tuning in Panels or Dashboard. | The FTC baseline Queen Bee must beat. None found used a drag or spin model. |
| Skeleton Army 23644 (BIOBUZZ) | 2026 | Public BIOBUZZ repo: flywheel, hood, turret, HIVE position tables, filtered RPM, voltage compensation, stall protection, pose supplier into the shooter. | Shows a top FTC team's BIOBUZZ structure; nothing physics-based seen. |
| User's own FRC template | 2026 | `AimingCalculator`: launch point from the robot pose and offset, yaw-rate velocity at the launcher, acceleration only over the solve-to-release delay, 5-pass virtual target, refuses shots outside measured table range. | House style: refuse out-of-range shots, game-agnostic solver, a matching JUnit test. |

Takeaway: FRC moved in 2026 from hand-tuned tables to model-built surfaces with a thin empirical correction layer.
FTC practice is still table plus lead angle. Queen Bee's plan (physics surface, field-frame vector solve, fitted
constants, confidence gate) is at the FRC frontier and ahead of current FTC practice.

---

## 3. Ball aerodynamics

### 3.1 Forces

Per unit mass, with v the ball velocity relative to still air (the field frame) and w the spin vector:

- Drag: a_D = -k Cd |v| v, with k = rho A / (2 m).
- Magnus lift: a_L = k CL |v| (w_hat x v). Positive CL means backspin lifts the ball.
- Gravity: -g z_hat. Buoyancy is negligible (under 1%).
- Spin decay: dw/dt = -w / tau_spin.

### 3.2 Drag coefficient versus Reynolds number

- Re = v d / nu, nu about 1.5e-5 m^2/s. Queen Bee shots: POLLEN Re about 24,000 (5 m/s) to 35,000 (7.4 m/s); NECTAR
  30,000 to 45,000 [calc].
- A smooth sphere's Cd is nearly flat from about Re 1e3 to 2e5 (the subcritical plateau, Cd about 0.4 to 0.5). The drag
  crisis (Cd drops by a factor of about 4) is near Re 3e5, far above Queen Bee. So **use a constant Cd**; no Re
  table is needed.
- Measured FRC analogs: 2017 FUEL (5 in light hollow plastic) Cd about 0.45 from a terminal-velocity drop (team 4926);
  2026 FUEL (foam) Cd about 0.63 from a 5 m drop (5987). Start Queen Bee at **Cd = 0.50 [est]**, the same value the
  spec used, and fit it from video.
- Useful fact [calc]: POLLEN and NECTAR have almost the same mass per drag area (m / (Cd A) about 13.4 kg/m^2 for
  both at Cd 0.47), so both have a terminal speed of about 14.8 m/s and the same drag slowing (about 2.4 m/s^2 at 7.4
  m/s, a quarter of g). **One Cd and one drag model serve both pieces** if the weighed masses confirm this.
- Drag is not small: at 140 in, Cd 0.40 versus 0.60 moves the ball about 18 cm up or down at the CELL [calc]. That is
  why it must be fitted, not guessed.

### 3.3 Magnus lift versus spin ratio

- Spin ratio S = r w / v. The common baseball fit (Sawicki, Hubbard, and Stronge, quoted by Nathan): CL = 1.5 S for
  S < 0.1, and CL = 0.09 + 0.6 S above that. Nathan reports CL depends weakly on Re in the baseball range.
- **Inverse Magnus warning.** On smooth spheres, CL can be negative (backspin pushes the ball down) for some Re and
  low S. Kim, Choi, Park, and Yoo (JFM 2014) measured this over about Re 0.6e5 to 1.8e5, S 0 to 2. Queen Bee's Re
  (0.24e5 to 0.45e5) is just below that window, so normal Magnus is likely, but the ball surface (molding line, wear)
  could shift this. **Treat the sign and size of CL as unknown until the video fit.**
- Queen Bee's spin is small. With the 0.90 surface ratio the no-slip model gives S = 0.053 for both pieces (POLLEN
  about 12 rad/s, NECTAR about 9 rad/s at 140 in) [calc; the spec's 14 rad/s agrees]. The baseball fit would give CL
  about 0.08. At 140 in, CL = +0.05 moves the ball up about 2 cm [calc]. So spin is a second-order term for Queen Bee,
  but it must be in the model because its sign is unknown.
- Design note: a low S near zero is where CL is least predictable for smooth balls. Bench-compare the 16T roller pulley
  (S about 0.05) with 18T (surface ratio 0.80, S about 0.11): pick whichever gives the smaller shot-to-shot spread,
  not the longer shot. This matches the 2022 FRC habit of using a back roller to set spin on purpose.

### 3.4 Spin decay

- Nathan estimates baseball spin decays with a time constant of about 20 to 25 s (older estimates were about 5 s).
  Scaling by r^3 v / (I-factor x m), a hollow POLLEN at 7 m/s should decay at about half the baseball rate [calc, est].
  Over a 0.9 s flight that is a change of a few percent at most.
- **Model it as constant spin** (tau_spin = infinity) and keep the parameter so a video fit can turn it on.

### 3.5 Other effects to ignore at first (and how to tell if you are wrong)

- Wind: indoor, none. Air density: altitude and temperature change rho a few percent; add a per-event rho constant
  (sea-level default) [VERIFY at high-altitude events].
- Ball variation: size and mass vary (manual). Weigh and measure a sample; if the spread is wide, the launch model
  (section 4) matters more than the flight model.
- Bounce off the CELL rim: handled by the entry-angle constraint, not by the flight model.

---

## 4. Flywheel launch physics

### 4.1 The model to use

FRC 449's 2026 whitepaper corrects the old 846 (2012) calculator and builds on 199's 2023 analysis. For two
counter-rotating wheels geared together (Queen Bee's main wheel plus top roller), with no slip at the end of contact:

- exit speed V = w_f (r1 + G r2) / 2
- ball spin r_b w_b = w_f (r1 - G r2) / 2
- wheel speed after the shot:
  w_f = [4 Iw w_i + 2 (r1 - G r2)(I_b / r_b) w_bi + 2 (r1 + G r2) m V_i] / [4 Iw + (r1 - G r2)^2 I_b / r_b^2 + (r1 + G r2)^2 m]

where Iw is the inertia of everything geared to the main shaft (reflected), V_i is the ball's speed into the pinch,
and I_b = (2/3) m r_b^2 for a thin hollow ball. The 846 single-wheel model is wrong for hooded shooters (it ignores the
hood's push). Key results from the paper: no single or plain dual-wheel shooter can turn more than 50% of the
flywheel energy it loses into ball energy; a dual wheel puts more of it into forward speed; and feeding the ball in
with speed raises efficiency a lot but exit speed only a little.

### 4.2 Queen Bee numbers [calc, model only]

| Case (2,454 rpm, the 140 in shot) | Wheel speed drop | Exit speed | Exit / main surface speed | Spin S |
|---|---|---|---|---|
| POLLEN from rest | 8.8% | 8.02 m/s | 0.867 | 0.053 |
| POLLEN fed at 3.9 m/s | 4.9% | 8.36 m/s | 0.904 | 0.053 |
| NECTAR from rest | 13.7% | 7.59 m/s | 0.820 | 0.053 |
| NECTAR fed at 3.9 m/s | 7.6% | 8.12 m/s | 0.878 | 0.053 |

What this means:

- The no-slip ceiling is about 0.87 to 0.90 of the main surface speed. Real shooters lose more to slip, ball
  squish, and wheel squish. The spec's flat "0.80 x surface speed" is a reasonable start, but **the ratio differs by
  piece (about 3 to 5%) and by feed speed**, and 1% of exit speed is about 6 cm at the CELL. So the code must use a
  per-piece launch efficiency, eta_piece(rpm), fitted from video (section 8), not one shared constant.
- The wheel slows during the shot itself (5 to 14%), and that dip is already inside the exit speed above. The
  **next** ball's speed depends on the wheel speed at the moment it is fed. So the predicted exit speed must use the
  measured wheel speed at feed time (encoder, filtered), and the fire gate must check it (the spec plans 0.15 to 0.3 s
  after a NECTAR).
- Feeding the ball in fast (the kicker) helps consistency and energy: keep the kicker speed constant and logged.

### 4.3 Compression, grip, and wheel material (practice)

- Contact time and normal force set consistency. 1678 (2022) chose heavy flywheels and long contact. Queen Bee's
  floating roller with a spring (about 20 N preload, 0.9 N/mm) sets the normal force; bench-set it from a measured
  force-versus-squeeze curve of real balls, as the spec says.
- Softer wheels (Gecko about 30A) grip better and forgive size variation but absorb energy and heat; exit speed then
  drifts with wheel temperature and wear [community practice]. Log wheel speed, battery voltage, and shot count per
  match so drift can be seen.
- Compression changes the effective contact radii (r1, r2) a little. The fit of eta_piece absorbs it; do not model
  squish explicitly.
- Single wheel with a fixed hood (not Queen Bee): exit speed about half the surface speed and very high spin (S near
  1). Queen Bee's dual pinch is the better choice for low, controllable spin.
- Hood contact: on Queen Bee the hood carries the roller, so the hood sets direction, not friction. The pinch line
  tilts under 0.71 deg over the full roller float (spec), so the launch angle is the hood angle plus a fitted offset.

---

## 5. Error budget and sensitivities (140 in POLLEN shot, low lift) [calc]

| Change | Height change at the CELL |
|---|---|
| Exit speed +1% (0.074 m/s) | +5.9 cm |
| Launch angle +1 deg | +1.3 cm (the shot is near the minimum-speed angle, so angle errors are forgiving) |
| Cd 0.50 to 0.40 / to 0.60 | +8.8 cm / -9.6 cm |
| CL 0 to +0.05 / +0.10 / -0.05 | +2.1 / +4.1 / -2.1 cm |
| Robot velocity error 0.1 m/s across the shot, 0.8 s flight | about 8 cm sideways |
| Release timing error 20 ms at 1 m/s | about 2 cm |

The CELL opening is 20 in (508 mm) wide, so sideways margin is about +/-210 mm for NECTAR and +/-220 mm for POLLEN.
The vertical window (14 in opening tilted 30 deg) is smaller [VERIFY with the official field numbers]. Budget the
misses (root-sum-square) to stay under half the margin, and set the moving-shot speed limit from the velocity line:
it is the term that grows with speed.

---

## 6. Solving the shot in real time

| Option | Cost per loop | Accuracy | Notes |
|---|---|---|---|
| Closed form, no drag | microseconds | poor (drag is a quarter of g here) | Only for the sanity test. |
| Closed form with linear drag | microseconds | fair | Linear drag has a closed form, quadratic does not. |
| Full RK4 "shooting method" every loop (secant or Newton on speed and angle) | about 5 to 10 trajectories x 450 steps; roughly 1 to 5 ms on a Control Hub [est, VERIFY by benchmark] | best | Variable time, hard to bound for the loop budget. |
| Newton on a reduced model (flight time only, drag as (1 - e^(-ct))/c) | microseconds, 1 to 3 iterations with warm start | good with a table behind it | 5962 and 1757. Needs a table for speed and angle. |
| **Precomputed surface from the full sim + fast lookup** | microseconds | as good as the sim | 5987 and 5962. Recommended. |

Recommendation for Queen Bee:

- **Surface:** grid over horizontal range (0.8 to 4.2 m, 0.05 m), height step (lift low, lift raised, and the FLOWER lob
  aim height), and ground-frame elevation (20 to 85 deg, 0.5 deg). Store ground speed needed, flight time, entry angle,
  and the partial derivative of height with respect to speed (for the confidence score). Fill it with RK4 plus a
  secant solve on speed. Build it on the desktop at build time from the generated config; it also feeds the match
  sim. Rough cost: tens of thousands of short RK4 runs, seconds on a laptop [est].
- **Per loop:** for the predicted release point, do a 1-D search over ground elevation (golden section, about 15 to 20
  bilinear lookups), convert each candidate to the shooter frame by vector subtraction, reject infeasible ones (hood
  45 to 80, wheel speed limits, entry angle), and pick the best by an objective (lowest launch speed with a minimum
  entry angle, the 5987 lesson; flat fast shots bounce out). Warm start from last loop's answer.
- **Verify:** once per loop (or every other loop), integrate the chosen shot forward with RK4 and the measured wheel
  speed, and compute the predicted miss at the CELL plane. That number goes into the confidence score and into the
  Kinetic 3D shot view [VERIFY against INTEGRATION.md].
- **Threads:** keep the per-loop solve on the main loop thread (deterministic for replay and JUnit loop-time budgets).
  Use a background thread only for rebuilding the surface after a constant changes, and swap it in with one
  reference assignment.
- **Loop budget target:** solve plus verify under 1 ms on the Control Hub [est]; assert it in a JUnit test with a
  desktop-to-hub slowdown factor measured once on real hardware [VERIFY].

---

## 7. Shoot-on-the-move

### 7.1 The vector method (recommended)

1. Predict the release point P_r and its field velocity v_launch: fused pose (Pinpoint plus IMU plus wall sensors plus
   Limelight) pushed ahead by the delay from command to ball exit, using velocity and acceleration from Pedro or the
   odometry. v_launch = robot velocity + yaw rate x (turret axis offset from the robot center) (the turret axis is at
   x = -100 mm on Queen Bee, so yaw adds about 0.1 m/s per rad/s).
2. In the field frame, choose the ground launch vector u_g that hits the fixed target from P_r (surface lookup over
   elevation).
3. Shooter-frame launch vector u_s = u_g - v_launch. Its size gives the exit speed (then wheel rpm via eta_piece), its
   elevation gives the hood angle (minus the fitted pinch offset), and its heading minus robot heading gives the
   turret angle.
4. Feasibility: if the hood angle, speed, or turret soft limit is out of range for every elevation, there is no shot:
   do not fire, and tell the driver or planner which limit failed.

This is exact with quadratic drag because the air does not move with the robot. The flight-time iteration (shift the
target by -v x TOF, look up again) gives the same answer when it converges, and is kept as a JUnit cross-check.

### 7.2 Latency and lead

- Delay chain to measure [VERIFY each]: Limelight capture to result (use its reported latency), Pinpoint read, loop
  period, servo or motor response, feed gate open to ball exit (film it: section 8). 1757 used 30 ms vision plus 20 ms
  mechanism; FTC servo feeds are slower, so expect 60 to 120 ms total [est].
- Vision fixes are old when they arrive: fuse them at their capture time (rewind and replay odometry), the MegaTag-style
  practice in the user's 9143 code.
- Turret feedforward: turret rate = -(robot yaw rate) + rate of change of the bearing to the virtual target (254 used
  a feedforward from robot motion; 5987 scaled the setpoint rate by a fitted constant). The two continuous servos have
  limited speed, so the yaw-rate limit comes from the turret, not the shooter.
- Rapid volleys: 3061 found extra lag correction unnecessary when balls fire in quick succession and the solve is
  updated every loop; Queen Bee still re-solves for every ball because each one sees a different wheel speed.

### 7.3 Limits and driving

- Shot horizontal speed is about 4 to 5 m/s here, so the recursion bound (shot at least 2x robot speed) allows up to 2
  m/s; the error budget (section 5) is the real limit. Start at 0.5 m/s and 60 deg/s [est], raise in 0.25 m/s steps
  when logged hit rate stays above the target. 5987 capped at 2 m/s in FRC.
- Also respect the TeleOp acceleration caps (0.328 g lift down, 0.284 g lift up): acceleration during the release
  window adds velocity error.
- Prefer motion across the shot line (constant range). Driving straight toward or away from the HIVE is the worst
  case. The AUTO planner should shape shooting legs this way; TeleOp can show a hint.

### 7.4 Confidence gate (0 to 100, geometric mean so one zero blocks the shot)

Solver feasible and converged; predicted miss at the CELL plane (from the verify sim) within margin; wheel speed within
+/-2% of target at feed (the spec's gate); turret error within its window; hood at angle; pose fresh and recent Limelight
fix (the user's rule); robot speed, yaw rate, and acceleration under the limits; range inside the surface. Log every
term so a refused shot says why (a 1757 review request).

---

## 8. Calibration from slow-motion video (procedure outline)

Goal: fit eta_piece(rpm) (exit speed per wheel speed), launch angle offset, Cd, CL (and spin ratio), and the release
delay. Use the StarterBot only for robot-agnostic field tests (geometry, ball drops, timing); Queen Bee shots wait
for Queen Bee.

1. **Camera:** phone slow motion at 240 fps (4.2 ms per frame) or faster, on a tripod, square to the shot plane, as
   far back as possible and zoomed in (less perspective error). Put scale bars (tape measures or a printed checker
   board) **in the shot plane and at more than one depth** (3061's lesson: one far ruler overstated speed). Light the
   area well to cut motion blur.
2. **Sync:** flash a robot LED at the feed command and log the encoder wheel speed, battery voltage, hood angle, and
   time. The LED frame ties video time to log time, which also measures the feed-to-exit delay.
3. **Ball marks:** a thin dark stripe around each test ball (a great circle). Spin = frames per stripe revolution
   (POLLEN at 12 rad/s is about 2 rev/s, about 125 frames per turn at 240 fps: easy to count).
4. **Track:** mark the ball center frame by frame (a free video-analysis tool such as Tracker or Kinovea, or a small
   script). Fit:
   - exit speed and angle from the first 5 to 10 frames (line fit with gravity);
   - Cd from the speed loss along the path (about 2.4 m/s^2 at 7.4 m/s, about 1 m/s lost over 0.4 s: clearly visible);
   - CL from what is left of the vertical curve after gravity and drag.
   Fit all three at once with the same RK4 model by least squares on the tracked points.
5. **Shots to take:** for each piece, 5 wheel speeds across the range x 2 hood angles x 5 shots each (50 per piece),
   plus repeat runs with new balls and worn balls. Record ball IDs and masses.
6. **Drop test (support only):** a drop from 5 m differs from no-drag by only about 38 ms, and Cd 0.40 versus 0.55
   changes it by about 12 ms (3 frames) [calc]. That is too weak to fit Cd alone; use it only as a check, or drop from
   8 m or more (Cd 0.40 vs 0.55: about 25 ms).
7. **Validate:** shoot at the real HIVE CELL (or a measured mock-up) from 5 positions, compare hits with the model's
   predicted miss, and put any steady offset into the trim layer, logged.
8. **Refit triggers:** new wheels, new spring setting, new ball lot, trims over a set size, or a hit-rate drop.

Bench tests that support the fit (procedures to write separately, per the user's request): weigh and measure balls,
force versus squeeze, bounce height, and flywheel inertia from a spin-down test (coast-down curve gives Iw and
friction).

---

## 9. How this maps onto the Queen Bee code (proposal)

- `shot/physics`: `BallFlight` (RK4, drag, Magnus, spin decay), `LaunchModel` (449 dual-wheel model plus eta_piece),
  constants from the generated config with MEASURE, VERIFY, and TUNE marks (the 9143 style).
- `shot/surface`: `ShotSurface` build (desktop build step and optional background rebuild), lookup, and range checks.
- `shot/aim`: `MovingShotSolver` (vector method, feasibility, objective, warm start), `FlightTimeSolver` (cross-check
  only), `ShotConfidence`.
- IO layers for the turret encoder, flywheel encoder, hood feedback, Limelight, and Pinpoint, so the desktop match sim
  and log replay run the same solver (the user's AdvantageKit-style pattern).
- Tests: closed-form no-drag agreement, drag-limit cases, vector method versus flight-time iteration within 1 cm,
  infeasible-shot refusal, warm-start convergence, and a loop-time budget.
- Kinetic: publish the predicted trajectory, release point, predicted miss, and confidence for the 3D shot view and
  tuning of Cd, CL, and eta from the dashboard. Whether the public com.kinetic API has a trajectory or polyline
  overlay and live tunables is [VERIFY against INTEGRATION.md]; if not, send a generic gap request (for example "draw a
  3D polyline of up to 200 points per frame for a projectile path, with a color per series").

---

## 10. Open items

- [VERIFY] ball masses, diameters, spread; real Iw (spin-down); kicker feed speed; feed-to-exit delay.
- [VERIFY] Cd, CL sign and size, spin ratio; 16T versus 18T roller pulley spread test.
- [VERIFY] CELL vertical window from the official field numbers (measured dimensions only in the public repo).
- [VERIFY] Control Hub timing for the per-loop solve and the verify sim.
- [VERIFY] whether TU13 allows shots into the FLOWER in endgame; if yes, the same surface covers it with a third
  height step and a steep-entry constraint (NECTAR has 5.1 mm radial margin in the 4 in opening).
- [VERIFY against INTEGRATION.md] every Kinetic item in section 9.
- Look for 2910, 3476, and 1690 shot write-ups (binders, Chief Delphi) for a second pass.

---

## Sources

FRC and FTC practice

- Team 254, FRC-2022-Public README (shooting on the move, sin map, `ShootingUtil`): https://github.com/Team254/FRC-2022-Public/blob/main/README.md
- Team 254, 2022 Technical Binder: https://media.team254.com/2022/10/8f2407a5-Team_254_Tech_Binder_2022.pdf
- Team 254, 2024 Tech Binder (turret for moving shots): https://media.team254.com/2024/10/8f2607a0-2024-Tech-Binder.pdf
- 5987 Galaxia, "A Model-Based Approach to Shooting on the Move": https://www.chiefdelphi.com/t/a-model-based-approach-to-shooting-on-the-move-team-5987-galaxia/518256
- 5962 perSEVERE, open-source SOTM solver and ball physics sim (MIT): https://www.chiefdelphi.com/t/open-source-shoot-on-the-move-sotm-solver-ball-physics-sim-3-java-files-drop-in/516109
- 1757 Westwood, 2026-Rebuilt PR #92 (Newton solver, drag drift, latency, confidence): https://github.com/1757WestwoodRobotics/2026-Rebuilt/pull/92
- 3061 Huskie, "Shoot-on-the-move with Equations": https://www.chiefdelphi.com/t/huskie-physics-shoot-on-the-move-with-equations/522805
- Oblarg, "A note on optimal driving for shoot-on-the-move": https://www.chiefdelphi.com/t/a-note-on-optimal-driving-for-shoot-on-the-move/512979
- "Time of Flight Determination" thread (#21, convergence when shot speed is at least 2x robot speed): https://www.chiefdelphi.com/t/time-of-flight-determination/512542/21
- MARSLib shooting-on-the-move page (links 6328's "Aiming on the Move" video and the 1690 2024 code release): https://marslib.pages.dev/subsystems/sotm/
- 6328 "Aiming on the Move" video: https://www.youtube.com/watch?v=yYn9NqJ6kXU
- Team 190 code standards, SOTM (seen in search results; the page returned 404 on 2026-12-11): https://team-190.github.io/190-Robot-Code-Standards/SOTM
- 971, 2022 turret and catapult documents: https://www.frc971.org/_files/ugd/00c1f8_d1dfd21a0c9141c38ac28480476eece2.pdf
- 1678 2022 shooter summary (FRCDesign): https://frcdesign-org.pages.dev/mechanism-examples/shooter/1678_2022_shooter
- 4926 FUEL terminal velocity and Cd 0.45: https://www.chiefdelphi.com/t/terminal-velocity-of-the-fuel-balls/154587
- FTC 14450 RoboRebels DECODE code (lead angle, Pedro velocity): https://github.com/inevident/ROBOREBELSDECODE
- FTC 21813 DECODE code: https://github.com/hollow720/ftc-robot-code-21813-decode
- Skeleton Army BIOBUZZ shooter PR #12: https://github.com/Skeleton-Army/FtcRobotController-BIOBUZZ/pull/12
- The user's FRC template (local, read-only): `src/main/java/frc/robot/util/AimingCalculator.java`

Launch physics

- FRC 449, "Flywheel Shot Analysis: Correction and Extension" (May 2026): https://robot.mbhs.edu/media/whitepapers/2026/flywheel-calculations-latest.pdf

Aerodynamics

- Nathan, "The effect of spin on the flight of a baseball" (CL fits): https://arxiv.org/abs/physics/0605041
- Nathan, spin decay note: https://baseball.physics.illinois.edu/spindown-rev1.pdf
- Kim, Choi, Park, and Yoo, "Inverse Magnus effect on a rotating sphere: when and why," JFM 754 R2 (2014): https://ui.adsabs.harvard.edu/abs/2014JFM...754R...2K/abstract
- Sphere drag plateau and drag crisis: https://www.me.psu.edu/cimbala/me325web_Spring_2012/Labs/Drag/intro.pdf and https://en.wikipedia.org/wiki/Drag_crisis

Queen Bee inputs

- `proposal/h/spec-shooter.md` (shooter geometry, inertia, spec tables), `research/01-biobuzz-rules.md` (ball and
  HIVE facts). The [calc] numbers came from a scratch script using those inputs (drag, Reynolds number, the 449 model,
  and an RK4 sensitivity run at 140 in, 49 deg, 7.40 m/s).
