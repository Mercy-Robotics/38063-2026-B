# Topic: automated scoring at championship level, and what Queen Bee should do

Research for Queen Bee (BIOBUZZ 2026-27, FTC). Written 2026-12-11. This file compares how championship FRC teams
(and two FTC teams) aim, shoot on the move, decide when to fire, feed several balls, pick targets, and correct misses.
It ranks the approaches, works the math for Queen Bee's numbers, and lists what to add to the Queen Bee design and to
Kinetic.

**What it builds on (read these first; this file does not repeat them):**

- Queen Bee design: `docs/design/SHOT-PHYSICS.md` (solver, check, P(make) gate, trims), `notes-practice-shooting.md`,
  `ARCHITECTURE.md` 9 and 10 (fire gate, `FireMachine`, `GateCrank`), `AUTO-PLANNER.md` 6 and 7 (SHOOT task,
  `VolleyModel`), `notes-user-frc.md` 4 (the user's `AimingCalculator` and turret rules), `LOCALIZATION.md`.
- Source notes in this folder: `source-1678.md`, `source-254.md`, `source-2910.md`, `source-4414-site.md`,
  `source-4414-falcon.md`, `source-peers.md` (6328, 971, 3476, 4481, 1114, FTC 8393, FTC 16379).
- New code read for this file (section 3): 6328's 2026 `RobotContainer`, `Flywheel`, `DriveCommands`, `Hopper`,
  `Kicker`, `CompactingCommands`, `LaunchCalculator`, and `HubCounter`, read as plain text from raw GitHub URLs on
  2026-12-11 from branch `main`, whose head was commit `5f53c92` (published 2026-11-06, the latest commit on the
  read date). Links below are pinned to that commit, so the line numbers (counted from the top of each file,
  license header included) stay valid. Spot-checked again at the pinned commit: `RobotContainer` L641-L650 and
  L683-L692, `DriveCommands` L183-L196. Nothing was cloned, built, or run.

**Marks:** [calc] computed here from stated inputs; [est] estimate; [ANALYSIS] my reading of code that the code does
not state; [UNVERIFIED] could not confirm; [VERIFY] the team must check; [TUNE] a starting value to tune.

**Licenses (ideas may be used from all; code only as the license allows):**

| Source | License | What that means for Queen Bee |
|---|---|---|
| 1678 `C2026-Public` | none of its own (GitHub: NOASSERTION; stock WPILib BSD notice) | Ideas only, no code |
| 254 `FRC-2025-Public` | MIT | Ideas, or code with the notice |
| 2910 `2026CompetitionRobot-Public` | MIT (carries AdvantageKit GPL v3 files) | Ideas; never paste AdvantageKit source |
| 6328 `RobotCode2026Public` | MIT (file headers) | Ideas, or code with the notice |
| 971 | Apache-2.0 | Ideas, or code with the notice |
| 3476 | BSD-3-Clause | Ideas, or code with the notice |
| 4481 | `robot/` WPILib BSD, `lib/` GPL-3.0 | Ideas; math re-derived, no `lib/` code |
| 4414 | 2026 code not public; binder site has no license; FalconDashboard fork has none | Ideas only |
| FTC 8393, FTC 16379 | FTC SDK template license only | Ideas only |

All quotes below are under 15 words. Formulas are written in my own notation.

---

## 0. The short version

1. **Queen Bee's shot design is already ahead of every public championship code base read.** No team read here runs a
   physics model on the robot: 1678, 2910, and 6328 use measured lookup tables; 4414 used an offline robust shot map
   (code not public); only 4481 and FTC 8393 do a 3D vector subtraction. Queen Bee's field-frame vector method with a
   per-loop RK4 check and a P(make) gate (`SHOT-PHYSICS.md` 9 to 12) is the most complete design in this survey. The
   gaps are not in the solver; they are in **the edges around it**: driver feedback, sequencing details, flywheel
   recovery, and getting ground truth on makes.
2. **Top teams' fire gates are simple and binary, but their strictness varies by team** (2.3): 1678 is strict on aim,
   hood, and speed (1.3 deg heading, 80 rpm, 0.5 deg hood, 1.0 m/s cap); 6328 is looser on aim (10 deg chassis yaw)
   and its hub-shot flywheel check reads the ramped setpoint; 2910's flywheel gate is effectively off (3000 rpm).
   REBUILT rewarded volume (many balls per second), so for some teams feeding early beat waiting. BIOBUZZ holds at most 4 balls and scores by tipping a CELL, so each ball matters more; Queen Bee's tighter,
   probabilistic gate is the right call. Take the top teams' **plumbing**: falling-edge debounce, enter/exit
   hysteresis, and an override ladder. Add two things none of them does right: a tilt gate that fails **closed**
   (1678 and 6328 both fail open when tilt data is missing), and rule-aware refusals with rumble (Queen Bee's own
   idea; 6328's code comment hints at one, but its trigger does not test the rule, 2.3 item 5).
3. **Shoot on the move, ranked** (section 2.2): (1) field-frame vector subtraction with release prediction and a check
   (Queen Bee, 4481, 8393); (2) iterated virtual target with drag-corrected drift time (6328, 3476, 971, the user's
   template); (3) one-pass lead (1678; 2910 passing); (4) stop to shoot (2910 scoring). New [calc]: with Queen Bee's
   ball, a sideways robot velocity moves the ball only **0.90 of v times T** at 140 in (drag eats the rest), which
   matches 1757's linear-drag constant (0.24 1/s) almost exactly. Queen Bee's vector method gets this for free; a
   table-plus-lead fallback must use the drift time, not T.
4. **New from 6328's 2026 code** (section 3): a practice hub that **counts made balls** and logs them beside the shot
   data (`HubCounter`); a flywheel whose spin-up is limited by a **battery power budget** and that adds a doubled
   feedforward "boost" below the setpoint on long shots; a gate that keeps feeding through **100 ms** dropouts; an
   operator-pad **rumble** whose comment says "inactive hub" but whose trigger fires on every hub shot that reaches
   tolerance (a comment-versus-code mismatch); and two traps: its hub-shot "flywheel at goal"
   checks the ramped setpoint, not the measured wheel, and one override switch bypasses the whole gate, not only tilt.
5. **Do not copy 1678's flywheel overrun as-is** [calc, section 4.2]: Queen Bee's wheel recovers from a ball in about
   0.05 to 0.13 s at 12 V, while the gate crank needs about 0.35 s per ball. The overrun only helps if the feed
   cadence ever beats the recovery time. A related idea is worth a sim test instead: run the wheel a little **above**
   the minimum-speed shot so the hood can absorb a dip (8393's "hood from measured wheel speed").
6. **Miss feedback:** no team closes the loop automatically during a match. The best practice is (a) one or two
   physical knobs (4414: hood offset, then one speed ratio), (b) a driver trim button (1678: operator flywheel trim, 10 rpm per press; 6328:
   additive; 2910: a slider), and (c) a sensorized practice target (6328). Queen Bee has (a) and a stronger offline
   trim (`ShotTrim`). Add (c) as the main new item, and decide (b) with the user.
7. **Top Kinetic features** (section 6): a generic `ReadinessGate` (named conditions, enter/exit thresholds,
   rising/falling debounce, first-failing reason, refusal histogram); shot-result auto-labeling from an external
   practice sensor; a slewed drive speed governor fed by many requesters; flywheel control options (recovery boost,
   battery-budget ramp, never brake, measured-speed "at goal"); and a shot timeline (commit, release, predicted
   arrival, wheel dip).

---

## 1. The problem, split into six parts

Automated scoring is six jobs. Each has its own section in part 2.

| Job | Question it answers | Queen Bee owner today |
|---|---|---|
| 2.1 Auto-aim | Where does the turret (or chassis) point, and how does it get there fast without overshoot? | `MovingShotSolver` step 5 (turret feedforward), turret PIDF (`notes-user-frc.md` 4.3) |
| 2.2 Shoot on the move | How do robot motion and air time change the aim, speed, and hood? | `MovingShotSolver` (`SHOT-PHYSICS.md` 9, 10) |
| 2.3 Readiness gates | When is a shot good enough to release? | `FireGate`, `FireReason`, P(make) (`SHOT-PHYSICS.md` 12) |
| 2.4 Firing and sequencing | How are several balls fed, and what happens to the wheel between them? | `FireMachine`, `GateCrank`, `BallQueue` (`ARCHITECTURE.md` 10) |
| 2.5 Target selection | Which goal, and when may it change? | Planner and `HiveModel` (only our up CELL, G417) |
| 2.6 Miss feedback | How do misses turn into better shots? | `ShotTrim`, `ShotRecord`, refit triggers (`SHOT-PHYSICS.md` 15, 17) |

---

## 2. Each job: what the teams do, the math, a ranking, and the Queen Bee delta

### 2.1 Auto-aim (pointing)

**What the teams do.**

| Team | Pointing device | Controller | Source |
|---|---|---|---|
| 1678 | Whole chassis (fixed shooter) | Trapezoid profile on heading (about 11 rad/s: 11.35 on epsilon, about 11.016 otherwise; 50 rad/s^2), kP 5.0, plus FF x profile velocity (FF 1.0 on epsilon, 0.8 otherwise) faded linearly to 0 as the turn completes; reset to current heading and yaw rate at start; tolerance 0.5 deg | [DriveConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/DriveConstants.java), `source-1678.md` 4.5 |
| 6328 | Whole chassis | PD (kP 8, kD 0.5) plus a heading-rate feedforward from the differenced target, smoothed 0.1 s; robot turns about the **launcher**, not its center, when the heading error is under 15 deg (blend to center by 30 deg); wheels lock under 0.1 m/s and 0.15 rad/s | [DriveCommands.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java) L52-L81, L270-L310 |
| 254 (2025) | Chassis heading snap to nearest reef face | P 5.0 heading controller | `source-254.md` 5.4 |
| 971 | Turret | Bearing-rate feedforward `(dx dy' - dy dx') / (dx^2 + dy^2) - omega`; anti-wrap with a 0.15 rad buffer | [aiming.cc](https://github.com/frc971/971-Robot-Code/blob/main/frc971/control_loops/aiming/aiming.cc), `source-peers.md` 3.2b |
| 4481 | Turret | Analytic turret rate including lead; `kV w + kA a + kS tanh(150 err)` | [ShotManager.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/util/ShotManager.java), `source-peers.md` 3.2c |
| 1114 | Chassis | Aim, then X-lock and **widen** the tolerance so the lock does not unlock itself | [DriveAimDrive.java](https://github.com/Simbotics/2026-Simbot-Tim/blob/main/src/main/java/frc/robot/commands/drive/DriveAimDrive.java) |
| 6328 | Hood | Hood-rate feedforward from the differenced hood target, smoothed 0.1 s | [LaunchCalculator.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/LaunchCalculator.java) L320-L334 |

**The math worth knowing.**

- *Fading feedforward (1678).* `omega = kP e + c v_profile (1 - progress)`. The feedforward makes the start fast; the
  fade keeps it from still pushing at the goal (the usual cause of overshoot). 254 and 6328 fade theirs by distance
  instead (out in the last 10 cm, or between 5 and 1 cm).
- *Bearing-rate feedforward (971, 4481).* If D = target minus launcher (robot frame) and the launcher moves with
  velocity v, the bearing phi = atan2(D_y, D_x) changes at `phi_dot = (D_y v_x - D_x v_y) / |D|^2` (field frame). The
  turret must turn at `phi_dot - omega_robot`. Queen Bee already has this as `psiDotFF` (`SHOT-PHYSICS.md` 9.3 step 5).
- *tanh static push (4481).* `kS tanh(k e)` acts like `kS sign(e)` for large errors but is smooth near zero, so a
  continuous servo with a dead band does not chatter.

**Ranking for a turret robot:** (1) bearing-rate feedforward plus PIDF with a tanh static term (971 + 4481);
(2) profiled PID with a fading feedforward (1678) for large moves such as a target flip; (3) plain PID.

**Queen Bee delta.**

- Has: turret rate feedforward, unwrap with soft limits, speed taper near the stops, "close **and** slow" at target.
- Add (small): `kS tanh(k e)` in the turret PIDF for the two Super Speed servos [TUNE k; start where the tanh
  reaches 0.9 at 1 deg of error, k about 85 per rad]; a **hood lead**: command the Axon at
  `hood_target + hood_rate x tau_servo` (6328's hood-rate feedforward, adapted to a position servo that lags)
  [TUNE tau_servo from the hood step test]; for target flips over 90 deg, the 1678 profile with the fading
  feedforward (`TURRET_FF_FADE`, already suggested in `source-1678.md`).
- Skip: 6328's turn-about-the-launcher trick. It solves a fixed-shooter problem (fine heading corrections move the
  launcher); Queen Bee's turret makes the chassis heading irrelevant to aim.

### 2.2 Shoot on the move (lead, air time, iteration)

**What the teams do.**

| Team | Method | Iteration | Velocity used | Push-ahead | Limits |
|---|---|---|---|---|---|
| 1678 | Aim from L = P + v T(d0), tables at \|target - L\| | **None** (T from current distance) | Robot-relative, 5-sample average | 0 (release delay set to 0); spin term x 0.0 | Off below 0.09 m/s, or turning over 300 deg/s with over 50 deg error; hub shots at most 1.0 m/s |
| 2910 | Scoring: no lead. Passing: P + v T(d), one step | None | Measured | None | Scoring feeds only under 0.15 m/s |
| 6328 | Virtual target with drift time `T_eff = (1 - e^(-kT)) / k`, k = 0.375 1/s | 20 fixed passes, no convergence test | **Commanded** (setpoint) velocity; in TeleOp moved to the launcher point | 0.03 s pose exponential (includes turning) | Valid 0.6 to 6.0 m, outside three "boxes of bad"; driver speed cap (law of sines, below) |
| 3476 | Virtual target, damped `x = 0.2 x + 0.8 x_new` | Up to 20, stop under 0.1 m; **fire only if converged** | Measured | 0.03 s | |
| 971 | Virtual goal with constant ground speed per distance | 3 passes | Measured | | Anti-wrap |
| 4481 | 3D launch vector minus turret velocity | None needed | Measured | Exists, set to 0 | |
| 4414 | Offline robust map over (distance, radial speed); turret cancels tangential speed | None at run time | Measured [UNVERIFIED] | [UNVERIFIED] | Tilt lockout |
| FTC 8393 | 3D vector subtraction, closed-form shot for a chosen entry angle | None | Pinpoint | 0.15 s | |
| User's template | Virtual target | 5 fixed passes | Release velocity incl. acceleration over 0.05 s | Yes | Table range |
| **Queen Bee** | Field-frame vector subtraction from the predicted release point; RK4 check | Only the release-point fixed point (at most 3, 1 mm) | Fused pose and Pinpoint, acceleration over tau | tau = read-to-write + command-to-release (about 0.12 s) | Ladder (0.5 m/s, 60 deg/s start) |

Sources: `source-1678.md` 4.3-4.4; `source-2910.md` 5.1; [LaunchCalculator.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/LaunchCalculator.java)
L254-L366; [ShootingValues.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/shooter/ShootingValues.java);
`source-peers.md` 3.2; `source-4414-site.md` 3.1; [ShootingMath.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShootingMath.java).

**The math, in order of accuracy.**

1. *One-pass lead (1678).* `aim = target - v T(d0)`. The error comes from using the air time at the present distance.
   If the robot closes at radial speed v_r, the distance changes by about `v_r T` during the flight, so the air time is
   off by `dT = T'(d) v_r T` and the lead is off by `v dT`. 1678's own example: 1 m/s straight at the hub with their
   line gives about 0.14 m of lead error (`source-1678.md` 4.3).
2. *Iterated virtual target (6328, 3476, 971, template).* Repeat `d_{k+1} = |target - (P + v T_eff(d_k))|`. This is a
   fixed-point iteration. It settles when each pass shrinks the error. The shrink factor per pass is about
   `|v_r T'(d)|`, and with `T'(d)` about `1/u` (u = the ball's horizontal ground speed) that is about `v_r / u`
   [calc]. So it converges when the radial robot speed is below the ball's horizontal speed. Oblarg's "shot speed at
   least twice robot speed" rule ([Chief Delphi](https://www.chiefdelphi.com/t/a-note-on-optimal-driving-for-shoot-on-the-move/512979),
   cited in `notes-practice-shooting.md`) is a stricter margin: a factor of 0.5 or less, so the error at least
   halves every pass (fast convergence). Near the edge it can bounce; 3476 damps it (keep 20% of the
   old point) and refuses the shot unless it converged. 6328 runs 20 passes and never checks [ANALYSIS: from the loop
   in `getParameters`, L297-L311].
3. *Drift time instead of air time (6328, 1757).* A ball launched from a moving robot keeps the robot's velocity, but
   drag slows that part during the flight. With linear drag of rate k, a sideways velocity u moves the ball
   `u (1 - e^(-kT)) / k`, less than `u T`.
4. *Vector subtraction (Queen Bee, 4481, 8393, 3061).* Air does not move with the robot, so the ball's **ground**
   velocity alone sets its path. Solve the still-robot shot from the predicted release point, then subtract the
   launcher's velocity. Exact for drag; no air-time loop needed (`SHOT-PHYSICS.md` 10.1).

**New calculation: how much does drag shrink the lead for Queen Bee?** [calc] RK4 with quadratic drag, POLLEN
(71 mm, 25 g, Cd 0.50, air 1.2 kg/m^3), the 140 in minimum-speed shot (7.37 m/s at 52.1 deg), plus a sideways launcher
velocity of 0.5 m/s:

| Quantity | Value |
|---|---|
| Air time to the CELL plane | 0.876 s (same as `SHOT-PHYSICS.md` 9.4) |
| Sideways drift of the ball | 0.393 m |
| Plain lead `v T` | 0.438 m |
| Ratio | **0.897** |
| Equivalent linear drag rate | about 0.25 1/s (solves `(1 - e^(-kT)) / k = 0.897 T`) |

So a table-plus-lead method that uses `v T` would lead 11% too far: 4.5 cm at 0.5 m/s and 9 cm at 1 m/s, at 140 in.
1757's constant (0.24 1/s) is right for this ball; 6328's 0.375 1/s would lead 5% too short. Why the rate is lower
than the drag at launch (about 2.6 m/s^2 / 7.4 m/s, or 0.35 1/s): the ball slows during the flight, and the drag on a
small sideways velocity scales with the ball's current speed.

What this means for Queen Bee:

- The vector method already includes this exactly; nothing to add to the main solver.
- Any **fallback** that does table plus lead (the MANUAL preset on the move, a simple AUTO lane mode, or the JUnit
  cross-check) must use the drift time with k fitted from the same ball model, not T. Add a `FlightModelTest` case:
  the vector method and "table plus drift-time lead" agree within 1 cm at 0.5 m/s sideways.
- 1678's lead of about half the measured hub air time (`source-1678.md` 4.2) is too small to be explained by drag
  alone [calc]. For an FRC ball, 6328's fitted k = 0.375 1/s at an air time of about 1.1 s gives a drift ratio of
  `(1 - e^(-0.41)) / 0.41`, about 0.82, so drag explains about 18% of the lead, well under the 50% shortfall. (The
  0.897 ratio above is for Queen Bee's POLLEN ball, not 1678's.) Either it was tuned on the field for another reason, or it is a bug
  [UNVERIFIED which].

**Which velocity to lead with.** 6328 uses the commanded velocity (noise-free, ahead of the real motion by the drive's
lag); everyone else uses measured. Queen Bee predicts from Pinpoint velocity plus acceleration over tau. In AUTO,
Pedro's target velocity is a cleaner signal; in TeleOp, the stick command after the drive's limits is. A blend
`v = w v_cmd + (1 - w) v_meas` (start w = 0 in TeleOp, 0.5 in AUTO [TUNE]) is a cheap option; log both, and let the
ladder data choose w.

**Look-ahead dead zone (1678).** Below 0.09 m/s, 1678 ignores velocity so noise at rest does not wobble the aim.
Queen Bee should zero `v_L`'s translation part when `|v| < 3 sigma_rest` (measure Pinpoint velocity noise at rest in
FieldLab) [TUNE]. This also keeps the turret feedforward quiet when parked.

**A calibration knob, not a lead hack.** Add `V_TRANSFER` (default 1.0, bounds 0.8 to 1.1): the fraction of the
launcher's velocity the ball keeps at release. Physics says 1.0; contact time in the pinch and ball squish may make it
a little less. Fit it from ladder data (C4) as the slope of measured sideways miss against `v_perp T`. This is the
physical version of the `LEAD_SCALE` knob suggested in `source-1678.md`, and it keeps trims from absorbing a velocity
effect.

**Ranking.**

| Rank | Approach | Accuracy | Control Hub cost | Verdict for Queen Bee |
|---|---|---|---|---|
| 1 | Vector subtraction + release prediction + RK4 check (Queen Bee; 4481 and 8393 without the check) | Exact for drag; check catches spin effects | Under 1 ms planned (`SHOT-PHYSICS.md` 14) | Keep |
| 2 | Iterated virtual target, drift time, damped, converged-or-refuse (6328 + 3476) | Good; needs a measured air-time table | Microseconds | Test oracle and fallback |
| 3 | Robust offline map with radial speed as an input; turret cancels tangential speed (4414) | Good inside the map | Two polynomials | Independent check (already planned, B6) |
| 4 | One-pass lead (1678; 2910 passing) | Fair at low speed | Trivial | Do not use |
| 5 | Stop to shoot (2910 scoring) | Best per shot, slowest | None | The ladder's level L0 |

### 2.3 Readiness gates (when to release)

**Side by side.** All thresholds are the teams' own constants.

| Condition | 1678 | 6328 (2026) | 2910 | 254 (2025, placing, not shooting) | Queen Bee |
|---|---|---|---|---|---|
| Aim error | 1.3 deg hub, 4 deg ferry | 10 deg launch, 15 deg pass (chassis yaw) | 4 deg score, 15 deg pass | 6 deg heading, 0.10 m cross-track | turret 1.0 deg; P(make) |
| Flywheel | within 80 rpm (150 ferry) | hub: **ramped setpoint** within 2 rad/s of goal; pass: measured within 40 rad/s | within 3000 rpm (off) | n/a | observer within 2%; P(make) |
| Hood | 0.5 deg | `hood.atGoal()` | 3 deg | n/a | 0.8 deg |
| Robot speed | at most 1.0 m/s (hub) | capped by the driver governor instead | 0.15 m/s | sideways 0.3 m/s, turn 0.3 rad/s | ladder limits |
| Tilt | pitch, roll within 5 deg; **fails open** if IMU missing | pitch, roll within 5 deg; **fails open**: `atPitchAndRollTolerance` passes when no 3D rotation is available | none | roll and pitch **rates** under 0.3 rad/s over 0.3 s | tip check only (no shot gate yet) |
| Pose quality | none | none in the gate | tag seen since entering the state | vision age 0.5 s; vision vs odometry 0.2 m | fix age, ShadowCompare, aim cross-check |
| Range and blocked | `isInRange` written, never called | 0.6 to 6.0 m and outside "boxes of bad" | at least 1.5 m | n/a | `NO_SOLUTION` bits incl. `BLOCKED` |
| Game rule | none | hub active (timed shifts) or passing | none | n/a | `RULE_LOCK`, `HIVE_TIPPING` |
| Debounce | falling edge 40 ms on feed | falling edge **100 ms** | none | none | 2 loops rising |
| Override | 0.45 s fire-anyway helper (unused) | force-launch button; operator switches | 4-level ladder | gate skipped in AUTO | MANUAL mode |

Sources: `source-1678.md` 4.7; [RobotContainer.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotContainer.java)
L641-L711; [DriveCommands.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java)
L58-L69, L183-L210; [Flywheel.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/flywheel/Flywheel.java)
L217, L256-L258; `source-2910.md` 5.2; `source-254.md` 5.3; `SHOT-PHYSICS.md` 12.4.

**Three styles, ranked.**

1. **Probabilistic: P(make) from an error budget, plus named hard gates** (Queen Bee; 1757 and 5962's geometric-mean
   confidence). Best when calibrated, because one number trades all errors against the target's real margins, and it
   tightens by itself at long range or high speed. Weak point: before calibration (C3) the sigmas are guesses.
2. **Named binary gates per target, with debounce and hysteresis** (1678, 6328, 254). Simple, easy to debug, honest
   about why it refused. Weak point: thresholds do not scale with range or speed.
3. **Loose gates for volume** (2910). Right for REBUILT's ball count; wrong for BIOBUZZ.

Queen Bee already combines 1 and 2. The deltas below are the parts of style 2 it lacks.

**Queen Bee deltas (each a named `FireReason` or a gate behavior, logged).**

1. **`TILTED`, failing closed.** Pitch or roll beyond 5 deg [TUNE], or the hub IMU read missing or stale, refuses. The
   5 deg threshold matches both 1678 and 6328, but both **fail open**: 1678 counts a missing IMU as level
   (`source-1678.md` 11), and 6328's `atPitchAndRollTolerance` returns true when no 3D rotation is available
   ([DriveCommands.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java)
   L183-L196). Do the opposite. **Cost:** the hub IMU is an I2C read outside the bulk read, and `LOCALIZATION.md`
   6.4 reads it only every 25th loop (about 2 Hz). "Stale" must be tied to the actual read period (for example 1.5
   times it), or `TILTED` will refuse almost all the time; better, read the IMU every loop while a ball is staged
   and auto-fire is armed (the burst idea in `topic-estimation.md` 7.2) and measure that cost in FieldLab.
2. **`ROCKING`.** The largest pitch or roll **rate** over the last 0.3 s above 0.3 rad/s refuses (254). It catches the
   moment after a bump or a hit, when the turret camera and the shooter still shake. Reads come from the Control Hub
   IMU's angular velocity; it is an I2C transaction, so read it every loop only while a ball is staged and AUTO_SCORE
   or AIM_ASSIST is armed [VERIFY the cost in FieldLab]. A 0.3 s window needs reads every loop; at the default 2 Hz
   cadence a 0.3 s rocking event can be missed entirely, so `ROCKING` exists only while the burst is on.
3. **Vision agrees.** Queen Bee's aim cross-check (11.3) inflates the sigmas when the camera and the fused pose
   disagree; 254 adds a plain hard row: last accepted fix within 0.2 m of the filtered pose. Keep Queen Bee's version
   (it is stronger); just show it as its own lamp.
4. **Enter/exit hysteresis** (1114). Arm at the mode's threshold (P_make 0.80 in AUTO_SCORE); once a volley has
   started, keep firing the next balls while P_make stays above 0.75 [TUNE]. This stops a 4-ball volley from stalling
   on a threshold flicker. The turret's "at target" gets the same pair (enter 1.0 deg, stay 1.5 deg).
5. **Rule refusals that the driver feels (Queen Bee's own idea).** What 6328's code does: when the driver holds the
   launch bumper on a hub shot (not passing) and the tolerance check becomes true, the operator's controller rumbles
   for 0.5 s ([RobotContainer.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotContainer.java)
   L683-L692). The comment above it says the intent is to warn about launching in an inactive hub period, but the
   trigger never tests hub state (`inLaunchingTolerance`, L641-L650, covers only hood, flywheel, yaw, and tilt). As
   written it buzzes on every hub shot that reaches tolerance, so it works as an "in tolerance" cue, not a rule
   refusal (a likely bug or leftover) [ANALYSIS]. Lesson: the comment and the code disagree, so test the condition,
   not the comment. Queen Bee: when the driver holds the fire control and the gate refuses for over 0.5 s, rumble once
   with a pattern per reason class (rule, aim, robot motion, mechanism), plus the existing Driver Station line; put
   the rule check (`RULE_LOCK`) into the trigger condition explicitly, with a JUnit case.
6. **Do not gate on the setpoint.** 6328's hub-shot flywheel check compares the ramped setpoint with the goal, so it
   says "at speed" when the profile is done, not when the wheel is [ANALYSIS: L217 compares `setpointVel` to the goal
   within 2 rad/s]. With a Falcon-class velocity loop that may be fine; with one 5203 and a 42-count encoder it is not.
   Queen Bee's gate already reads the observer; keep a test that fails if anyone wires it to the setpoint.
7. **Overrides do only what their name says.** 6328's "no tilt check" switch sits after an `||` that applies to the
   whole condition, so it bypasses hood, flywheel, aim, and tilt together [ANALYSIS: L641-L650; whether that was meant
   is UNVERIFIED]. Queen Bee rule: each override clears exactly one `FireReason`, and `FireGateTest` builds every
   override alone and checks which reasons it clears.

### 2.4 Firing and sequencing several balls

**What the teams do.**

| Team | Feed hardware and rule | Flywheel between balls | Source |
|---|---|---|---|
| 1678 | Hopper, feeder, and "tunnel" pre-stage roller at a speed per distance (75 to 92% of the flywheel, 40% for the far ferry); feeder runs slowly **backward** before firing; feed continues through 40 ms gate dropouts | Overrun: target +16.7% when the tunnel is pre-loaded, ramped to 0 over 0.25 s; never brakes (reverse volts capped at 0); idles at 2100 rpm | `source-1678.md` 4.6-4.8 |
| 6328 | Hopper at 12 V and a two-roller kicker at a **surface speed per distance**; after the trigger is released the kicker reverses for 0.5 s; intake "compacts" the hopper 0.35 s after launch starts; a "sport mode" switch drops the hopper to 3 V and the flywheel current limit to 50 A | Spin-up limited by a battery power budget; beyond 3.25 m, voltage mode with the feedforward **doubled** while below the setpoint; idle 80 rad/s | [Flywheel.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/flywheel/Flywheel.java) L60-L90, L173-L236, L318-L330; [Hopper.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/hopper/Hopper.java) L24-L31, L59; [Kicker.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/kicker/Kicker.java) L97-L99; [CompactingCommands.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/CompactingCommands.java) |
| 2910 | Hopper stages at 7% when "full" (0.25 s rising debounce) and the feeder is empty; intake arm retracts to push balls toward the feeder | No speed gate | `source-2910.md` 5.4 |
| 3476 | Ball tracker forgets balls that should be visible but are not | | `source-peers.md` 3.3e |
| **Queen Bee** | Single-file indexer, gate crank one full turn per ball (about 0.35 s POLLEN, 0.5 s NECTAR), typed queue, re-solve per ball, `RECOVER` waits for the wheel band, tip pause in AUTO | Observer speed; gate needs it within 2% | `ARCHITECTURE.md` 10.2-10.3; `AUTO-PLANNER.md` 6.2 |

**The key difference.** FRC robots in 2026 fed a stream (6328's sim assumes 16 balls per second), so they gate the
**stream** with a falling-edge debounce. Queen Bee feeds **one ball per crank turn**, and a Scotch-yoke turn cannot
stop halfway, so each ball is a separate decision. That makes Queen Bee's "decide per ball with the predicted release
state" the right model; the FRC debounce maps to the enter/exit hysteresis in 2.3 item 4.

**Per-distance pre-stage speed (1678 tunnel, 6328 kicker).** Both champions set the stage before the flywheel to a
speed per distance, not a constant. `notes-practice-shooting.md` 4.2 shows why it matters: feeding at 3.9 m/s instead
of from rest cuts the wheel dip from 8.8% to 4.9% (POLLEN) and raises exit speed. Queen Bee's indexer into the gate
is a fixed design; if the indexer roller speed changes the speed the ball reaches the pinch with, make it a solver
output logged per shot (`V_feed` is already an input of the launch model, 5.3). [VERIFY on the bench whether indexer
speed changes the pinch entry speed at all with the crank gate in the path.]

**Battery-budget spin-up (6328).** 6328 limits how fast the flywheel setpoint may rise so the motor never draws more
than a supply limit at the present battery voltage. The math (from L174-L195): with bus voltage V, supply limit I_s,
efficiency eta, the power budget is `P = I_s V eta`; the motor's stator current I satisfies `R I^2 + E I - P = 0`
(E = back-EMF at the present setpoint), so `I = (-E + sqrt(E^2 + 4 R P)) / (2R)`, also capped by `(V - E) / R`; the
allowed acceleration is the torque at I, minus friction, over the inertia. FTC mapping: Queen Bee's flywheel, four
drive motors, intake, and indexer share one 12 V battery with no PDH; a hard spin-up while driving at full power sags
the battery and the Pinpoint and I2C sensors with it. Use the same formula with the 5203's R (1.304 ohm) and Kt
(`topic-physics.md` 4.2) and a per-motor budget [TUNE; VERIFY the Control Hub's brownout voltage]. Medium priority;
it matters most in AUTO when the robot spins up while driving to the first shot spot.

**Recovery boost (6328).** On long shots, 6328 switches the flywheel to voltage mode and doubles the feedforward while
the wheel is below the setpoint (`BangBangConstant` 2.0, `BangBangMinDistance` 3.25 m). It is a bang-bang-like boost
that recovers droop faster than a PID tuned not to overshoot. Queen Bee version: after an S2 edge (a ball has left),
apply full power until the observer reads within 1% of the target, then hand back to feedforward plus P; log the
recovery time per ball. This shortens `RECOVER` on NECTAR shots [TUNE; check overshoot in the sim].

**Never brake (1678), idle between shots (1678, 6328).** Already in `source-1678.md` 4.8; restated here because both
champions do it. Queen Bee: no negative power in the flywheel loop; idle at a "ready" speed while a ball is held and
the battery is above `LOW_BATTERY` [TUNE the idle speed against battery drain in a match sim].

### 2.5 Target selection

| Team | Rule | Freeze | Source |
|---|---|---|---|
| 1678 | By field zone: hub inside the alliance zone; otherwise one of three ferry targets by distance from the alliance wall, side by robot's y | Not updated while the feeder is at firing voltage | `source-1678.md` 4.1 |
| 6328 | Passing when the robot is past the hub's x line; passing target mirrored by the robot's half of the field | None seen [ANALYSIS] | [LaunchCalculator.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/LaunchCalculator.java) L254-L275, L402-L414 |
| 2910 | Nearest of two pass points | None | `source-2910.md` 5.1 |
| 254 | Nearest reef face to the **predicted** pose, look-ahead 0 to 1 s scaled by distance, switch only if the new face is under 95% of the current face's distance | Hysteresis | `source-254.md` 5.5 |
| 6328 (presets) | Fixed hood and flywheel presets at surveyed spots (2.5, 3.03, 4.84, 5.5 m) on back paddles | n/a | [LaunchCalculator.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/LaunchCalculator.java) L98-L117 |
| **Queen Bee** | Only our own up CELL (G417); the planner picks spots and lanes; `VolleyModel` pauses when a tip is likely | Planner commit bonus | `AUTO-PLANNER.md` 6.2, 7 |

BIOBUZZ makes the shot target mostly a rule, not a choice, so Queen Bee needs less here than the FRC teams. Deltas:

1. **Freeze the target from commit to release** (1678). A CELL flip seen between the crank command and the release
   must not change the solve for a ball already committed. One guard in `MovingShotSolver`: the target is latched at
   `FEED_ONE` entry.
2. **Hysteresis on shot-spot choice** (254). The TeleOp "drive to the best spot" assist and the planner's spot
   choice should switch only when the new spot scores at least 5% better, using the pose predicted ahead by a
   distance-scaled look-ahead (0 to 1 s) [TUNE].
3. **Presets from the model, not by hand.** 6328 and 2910 keep hand-tuned presets for known spots. Queen Bee's MANUAL
   preset should be **generated** at build time from the shot surface for each surveyed station (the contact anchor
   stations in `LOCALIZATION.md` 10), so presets and the solver never disagree; the station list doubles as 2910's
   "known spot" level (2.6).

### 2.6 Feedback that corrects misses

**What the teams do.**

| Team | Mechanism | Scope |
|---|---|---|
| 1678 | Operator flywheel trim, 10 rpm per press, added to the shot speed (`trimUp`/`trimDown`); a 2% overrun jog exists only in a disabled shot-tuning layout (`source-1678.md` 4.8) | In match |
| 6328 | `incrementFlywheelSpeedOffset`: an additive flywheel offset ([LaunchCalculator.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/LaunchCalculator.java) L437-L439) | In match |
| 6328 | `HubCounter`: a sensorized practice hub publishes its made count over NetworkTables; the robot logs "scored" and "scored while paused" counts and drives the hub's lights by the shift clock ([HubCounter.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/hubcounter/HubCounter.java)) | Practice |
| 2910 | Dashboard slider multiplies rpm by (1 + p/100), p from -10 to +50 | In match |
| 4414 | Fit the hood offset from slow-motion video, then tune one rps-to-m/s ratio; nudge that ratio for ball wear | Practice and between matches |
| 1678 | Air time measured from video frames, kept beside each table point | Practice |
| 8393 | Calibration OpMode: shoot onto the floor, type the landing distances, invert for exit speed | Practice |
| **Queen Bee** | `ShotTrim` per piece and range bin from operator-marked practice shots (Huber mean, rate-limited, bounded); refit triggers; frozen in matches | Practice |

**Findings.**

- **No team read here corrects itself automatically during a match.** The robot has no ground truth on whether a
  ball went in. Learning from guesses would chase noise, so Queen Bee's "frozen in matches" rule is right.
- **The champions' practical lesson (4414):** put the unknowns into one or two numbers that fix the whole range at
  once. Queen Bee's `eta` per piece and `dAlpha` are exactly those, and `ShotTrim` sits on top. Keep the bring-up order:
  angle offset first, then `eta`, then trims only for what is left.
- **The best new idea is ground truth in practice** (6328's hub counter). Operator marking is slow and error-prone
  over hundreds of shots; a counter at the target labels every shot.

**Queen Bee deltas.**

1. **A sensorized practice CELL.** A break-beam or ToF sensor across the practice CELL's opening, read by a small
   board (any microcontroller) that sends time-stamped "ball in" events to the practice laptop. Kinetic (practice
   only, R704) matches each event to a `ShotRecord` by time: a shot is a make if an event lands inside
   `[t_release + T_pred - 0.15 s, t_release + T_pred + 0.25 s]` [TUNE window], and a miss if none does. The miss
   **direction** still comes from the operator (or a side camera later). This turns the P7 make maps and the ladder
   (C3, C4) from hours of marking into automatic data, and gives the P(make) calibration check (V2) real numbers.
   Clock sync: one LED flash seen by both the board and the robot log, the P6 method [VERIFY latency].
2. **Driver bias button (user decision).** 1678 and 6328 both let a human nudge the shot in a match. Queen Bee's rule
   freezes trims under `MATCH_LOCK`. A middle path: a gamepad bump of 1% exit speed per press, capped at 3%, reset at
   each INIT, logged on every shot, applied as a separate `driverBiasV` (not written into `ShotTrim`). It helps when a
   new ball lot or a hot wheel shifts all shots. It needs the user's OK because it lets a human override the model
   [VERIFY with the user].
3. **`V_TRANSFER` fit** from the moving ladder (2.2), so moving misses are not soaked up by range trims.
4. **Air time from the same video.** Log the release and arrival frame numbers in the P3 data sheet (1678's habit), so
   the flight model's air time is checked directly, not only its path.
5. **Weak in-match signal, low priority.** `VolleyModel` already conditions on a seen tip. A Bayesian update of
   per-match hit rate from tip timing is possible but the signal is weak (one tip per 8 POLLEN-equivalents); log it,
   do not act on it.

---

## 3. New code read for this file: 6328's 2026 launch path

The source notes covered 6328's `LaunchCalculator` math and speed cap (`source-peers.md` 3.2a). This pass read how the
launch is triggered, how the flywheel is controlled, and how practice targets feed back. All files are in
[Mechanical-Advantage/RobotCode2026Public](https://github.com/Mechanical-Advantage/RobotCode2026Public), MIT.

**The launch binding** ([RobotContainer.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotContainer.java) L636-L745):

- Holding the left bumper starts flywheel and hood tracking (the bumper's release is debounced 0.15 s, so a quick
  re-grab does not spin down), takes over the drive with the launching drive command, and feeds when all hold:
  the launch parameters are valid, the hub is active or the shot is a pass (or an operator switch ignores the hub
  state), and the tolerance check is true with a 0.1 s falling-edge debounce.
- Feeding runs hopper and kicker together, plus the intake "compact" step. Releasing the bumper reverses the kicker
  for 0.5 s.
- A separate right bumper force-launches with no tolerance check (hub state still applies unless overridden).
- Paddles select fixed presets (outpost, passing, and others) for hood and flywheel.
- Operator switches: ignore hub state, no tilt check, and "sport mode" (lower hopper volts and flywheel current).

**The tolerance check** (L641-L650): hood at goal, flywheel at goal (hub) or measured speed within 40 rad/s (pass),
chassis yaw within tolerance, pitch and roll within 5 deg; the "no tilt check" switch is joined with `||` to the whole
expression (see 2.3 item 7).

**The flywheel** ([Flywheel.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/flywheel/Flywheel.java)):

- Constants: inertia 0.02 kg m^2, efficiency 0.8, kS 0.28 V, kV 0.0192 V per rad/s, kA 0.007, kP 0.6, max acceleration
  350 rad/s^2, supply limits 160 A (TeleOp), 50 A (sport mode), 60 A (AUTO) (L60-L90).
- The setpoint ramps at the power-budget acceleration (2.4); the feedforward uses the filtered (50 ms) ramp
  acceleration.
- Beyond 3.25 m: voltage mode, feedforward times 2 while measured speed is below the setpoint. Otherwise velocity mode
  with the setpoint raised by 4 rad/s (L223-L229).
- `atGoal` is true when the ramped setpoint reaches the goal (L217).

**The drive while launching** ([DriveCommands.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java) L225-L340):
the law-of-sines speed cap (pass shots excluded), turning about the launcher for small heading errors, an "O-lock"
when the stick is near zero, and the commanded field velocity written back as the setpoint velocity the lead uses
(so the lead sees what the drive will do, including the launcher offset).

**The practice hub** ([HubCounter.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/hubcounter/HubCounter.java)):
the robot publishes the hub's light color and pattern from the shift clock, a pause flag 3 s after a shift ends, and a
reset; it subscribes to the hub's total and "while paused" counts and logs them. So practice logs hold the made count
next to every launch input.

**What Queen Bee takes:** the hub counter idea (2.6), the battery-budget ramp and recovery boost (2.4), the falling-edge
idea as hysteresis (2.3), and three traps (setpoint "at goal", overbroad override, and a rumble whose trigger does
not match its comment). The refusal rumble (2.3 item 5) is Queen Bee's own idea, not a 6328 borrow.

---

## 4. Calculations for Queen Bee's shooter

### 4.1 Drift ratio for the lead

See 2.2: ratio 0.897 at 140 in and 0.5 m/s sideways [calc, RK4 at 0.5 ms, Cd 0.50, no lift]. Re-run with the fitted
Cd and lift after C1; put the ratio per range in the `FlightModelTest` known answers.

### 4.2 Flywheel recovery against feed cadence (why 1678's overrun does not transfer)

Inputs: main-wheel speed 256 rad/s for the 140 in shot, inertia 3.05e-4 kg m^2 [est, CAD], 5203 stall torque
0.144 N m, free speed about 6000 rpm at 12 V, 1.5 motor turns per main turn, motor at about 61% of free speed
(`SHOT-PHYSICS.md` 9.4, `topic-physics.md` 4.2).

- Spare torque at the wheel at 12 V: `0.144 x (1 - 0.61) x 1.5` = about 0.084 N m, so about 275 rad/s^2 [calc; it
  grows as the wheel slows, so this is a little pessimistic].
- Dip per ball (`notes-practice-shooting.md` 4.2): POLLEN fed 4.9% (12.5 rad/s), NECTAR fed 7.6% (19.5 rad/s),
  NECTAR from rest 13.7% (35 rad/s).
- Ideal recovery at full power: **about 0.05 s, 0.07 s, and 0.13 s** [calc]. At 11 V the spare torque falls about 21%,
  so about 0.06 to 0.16 s. The spec's 0.15 to 0.3 s allows for a gentler controller and sag.
- Gate crank: about 0.35 s per POLLEN and 0.5 s per NECTAR [est].

So the wheel is back in its band before the next ball reaches the pinch, as long as the flywheel loop recovers at
near full power (the boost in 2.4). 1678 needed overrun because its tunnel fires balls back to back, faster than its
wheel can recover. **Queen Bee: do not add overrun now**; revisit only if the gate turn is shortened below about
0.2 s or the measured recovery is slower than the crank. This lowers `source-1678.md`'s priority A for overrun to
"conditional".

### 4.3 Speed headroom so the hood can absorb a dip (8393's idea, tested on Queen Bee's shot)

8393 solves the hood from the **measured** wheel speed so a slow ball still lands. Whether that can work depends on
where the shot sits on the speed-versus-elevation curve. Drag-free numbers for the 140 in shot (height gain 1.044 m)
[calc; drag shifts them, the shape stays]:

| Elevation away from the minimum-speed angle | Extra speed needed |
|---|---|
| 3 deg | 0.4% |
| 5 deg | 1.1% |
| 8 deg | 2.8% |
| 10 deg | 4.5% |
| 15 deg | 10.9% |

At the minimum-speed elevation (where Queen Bee's robust choice usually lands, `SHOT-PHYSICS.md` 9.4) the curve is
flat, so a **slow** wheel cannot be absorbed by the hood at all: there is no lower speed that scores. A **fast** wheel
can be absorbed on either side. So "hood follows the measured wheel" only helps if the robot shoots with some speed
headroom: for example, 2.8% above the minimum at 8 deg off the minimum angle, so a 2.8% dip moves the hood back to the
minimum angle. The cost: at 8 deg off, hood error costs about 0.7% of speed per degree [calc, slope of the table], so
a 0.5 deg hood error adds about 0.35% speed error (about 2 cm at the CELL, `SHOT-PHYSICS.md` 4.3).

Recommendation: **do not build this in the first robot code.** Queen Bee's check already uses the measured wheel
speed, so a dip lowers P(make) and the gate waits; with the recovery in 4.2 the wait is short. Add a sim experiment
(V4) that compares "wait for the band" with "headroom plus hood follows wheel" on volley time and make rate; adopt it
only if the sim shows a gain. If adopted, it is one more term in the 9.4 score (headroom bought against hood
sensitivity), not a new solver.

---

## 5. Recommendations for Queen Bee, ranked

Priority A = do in the first shot code; B = after first calibration; C = only if data asks. "Lands in" names the
design doc to edit.

| # | What | From | FTC form | Lands in | Pri |
|---|---|---|---|---|---|
| 1 | `TILTED` fire reason that fails closed (IMU missing or stale refuses) | 5 deg threshold from 1678 and 6328 (both fail open; do not copy that) | Control Hub IMU pitch and roll; 5 deg [TUNE]; stale limit tied to the IMU read period, or burst reads while armed | `SHOT-PHYSICS.md` 12.4 | A |
| 2 | `ROCKING` fire reason: pitch or roll rate over 0.3 rad/s in the last 0.3 s | 254 | Control Hub IMU angular velocity, read only while armed | `SHOT-PHYSICS.md` 12.4 | A |
| 3 | Enter/exit hysteresis for P(make) within a volley and for turret "at target" | 1114, 1678, 6328 | 0.80 to arm, 0.75 to keep; 1.0 and 1.5 deg | `SHOT-PHYSICS.md` 12.3 | A |
| 4 | Target latched at `FEED_ONE` entry until release | 1678 | One guard in the solver | `SHOT-PHYSICS.md` 9.3 | A |
| 5 | Velocity dead zone for the lead (speed under 3 sigma_rest) | 1678 | Pinpoint noise from FieldLab | `SHOT-PHYSICS.md` 9.3 step 2 | A |
| 6 | Each override clears exactly one reason; test each alone | 6328 trap | `FireGateTest` | `SHOT-PHYSICS.md` 20 | A |
| 7 | A test that the wheel gate reads the observer, never the setpoint | 6328 trap | JUnit | `SHOT-PHYSICS.md` 20 | A |
| 8 | Refusal rumble and LED by reason class after 0.5 s of held fire, rule check in the trigger | Queen Bee idea (6328's rumble comment hints at it; its code does not check the rule), 1114 | Gamepad rumble patterns | `ARCHITECTURE.md` 10, bindings | A |
| 9 | Flywheel recovery boost after each S2 edge (full power until within 1%) | 6328 | Kinetic FLYWHEEL option or Queen Bee wrapper | `SHOT-PHYSICS.md` 5.4 | A |
| 10 | Drift-time lead in every fallback path and a JUnit cross-check against the vector method | 6328, 1757, calc 2.2 | `FlightModelTest` | `SHOT-PHYSICS.md` 9.5, 20 | A |
| 11 | Sensorized practice CELL plus Kinetic auto-labeling of `ShotRecord`s | 6328 | Break-beam board, laptop ingest | `SHOT-PHYSICS.md` 15, 17 | B |
| 12 | `V_TRANSFER` knob fitted from the ladder | 1678 (LEAD_SCALE), calc | Tunable, bounds 0.8 to 1.1 | `SHOT-PHYSICS.md` 10.2, 17.1 C4 | B |
| 13 | Commanded/measured velocity blend for the lead (AUTO first): w = 0 in TeleOp, 0.5 in AUTO; fit w from ladder data | 6328 | Pedro target velocity | `SHOT-PHYSICS.md` 9.2 | B |
| 14 | Battery-budget flywheel spin-up | 6328 | 5203 R and Kt, battery read | `SHOT-PHYSICS.md` 5.4 | B |
| 15 | Turret `kS tanh(k e)`; hood lead by servo lag | 4481, 6328 | Super Speed servos; Axon | `notes-user-frc.md` 4.3, `SHOT-PHYSICS.md` 9.3 | B |
| 16 | MANUAL presets generated from the surface at surveyed stations | 6328, 2910 | Build-time generator | `CONFIG-GEN.md`, `SHOT-PHYSICS.md` 8 | B |
| 17 | Spot-choice hysteresis (5%) with distance-scaled look-ahead | 254 | Planner and TeleOp assist | `AUTO-PLANNER.md` | B |
| 18 | Driver bias button (1% per press, 3% cap, reset per INIT) | 1678, 6328, 2910 | Gamepad | Needs the user's decision | B |
| 19 | Driver speed governor while auto-fire is armed, slewed (scale the stick to the ladder limit instead of refusing) | 6328, 4481 | TeleOp assist layer | `SHOT-PHYSICS.md` 10.3 | B |
| 20 | Air-time frame numbers in the P3 data sheet | 1678 | Video sheet column | `SHOT-PHYSICS.md` App. C | B |
| 21 | Overrun | 1678 | Only if feed cadence beats recovery (4.2) | none now | C |
| 22 | Headroom plus hood-follows-wheel | 8393 | Sim experiment first (4.3) | `SHOT-PHYSICS.md` 16 | C |
| 23 | Per-shot indexer speed as a solver output | 1678, 6328 | Only if bench shows it changes pinch entry speed | `SHOT-PHYSICS.md` 5.3 | C |
| 24 | Tilt compensation of turret and hood | 4414 | Only if logged tilt at release is often over 1 deg | `source-4414-falcon.md` B5 | C |

Item 19 in more detail: today a moving shot over the ladder limit is refused (`TOO_FAST`). With the governor, while
AUTO_SCORE is armed and a ball is staged, the TeleOp layer scales the driver's translation so speed stays under
`SOTM_MAX_SPEED_MPS` and the radial part under `SOTM_MAX_RADIAL_MPS`, with the limit itself slewed (4481's
`SpeedManager`) so it feels like a soft hand, not a wall. The gate still refuses on its own; the governor just keeps
the robot inside the envelope more often. Off by default; the user decides whether drivers want it [VERIFY with the
user].

---

## 6. Generic features Kinetic could offer (practice and tuning only; nothing shown in competition, R704)

Wording is generic, for `kinetic-requests.md`.

1. **`ReadinessGate` library class.** Named conditions (boolean or value-with-threshold), each with enter and exit
   thresholds, rising and falling debounce times, and a "fails closed if the input is stale" flag; outputs `ready`,
   the first failing condition, and all condition states each loop. Dashboard: a lamp per condition, the first
   failing reason, and a per-match histogram of time spent refused by reason. Fits any mechanism, not only shooters.
2. **External event ingest and auto-labeling.** A practice-only input for time-stamped events from another device
   (a target counter over USB serial or the network), plus a rule that matches events to logged records by a time
   window. Shot sessions become automatic make/miss data.
3. **Drive speed governor.** Any code can request a maximum drive speed (with a reason); the drive applies the lowest
   request through a slew limiter and logs who is limiting.
4. **Flywheel control options.** Recovery boost below a band; spin-up limited by a battery power budget; no braking
   (no negative output); an idle speed; and an "at speed" that always uses the measured (or observer) speed, never the
   ramped setpoint.
5. **Shot timeline view.** For each shot: commit time, predicted release, predicted arrival, actual result (if
   labeled), flywheel speed trace around the release, and the gate state at commit.
6. **Override audit.** Every manual override shows which gate conditions it cleared and is counted per match.
7. **Rumble patterns by reason class.** A small API that maps refusal classes to gamepad rumble patterns, so every
   team's robot "talks" to the driver the same way.

---

## 7. Do not copy

| Item | Team | Why |
|---|---|---|
| One-pass lead from current distance | 1678 | Lead error grows with radial speed; Queen Bee's method is exact |
| Lead using `v T` instead of the drift time | anyone with tables | 11% too far for this ball (2.2) |
| Tilt gate that counts a missing IMU (or missing 3D rotation) as level | 1678, 6328 | Fails open |
| Flywheel "at goal" from the ramped setpoint | 6328 | Says ready before the wheel is |
| Override joined to the whole gate by `||` | 6328 | Bypasses more than its name says |
| 20 iterations with no convergence check | 6328 | Fire only if converged (3476) |
| Effectively disabled flywheel gate (3000 rpm) | 2910 | Exit speed is Queen Bee's largest error |
| Interpolation tables that hold the end row silently | 1678 (`isInRange` never called) | Queen Bee refuses outside the envelope |
| Ready-to-score gate skipped in AUTO | 254 | Queen Bee's AUTO uses `minPMake` instead |
| Overrun as a default | 1678 | Not needed at Queen Bee's crank cadence (4.2) |

---

## 8. Open items and checks

- [VERIFY] Control Hub IMU angular-velocity read cost and rate (for `ROCKING`), and whether the read can be skipped
  when not armed without stale-data trouble.
- [VERIFY] Pinpoint velocity noise at rest (sets the lead dead zone).
- [VERIFY] Measured flywheel recovery per ball with the boost, at 12.5 V and 11.5 V, against the crank turn time.
- [VERIFY] Whether the indexer speed changes the pinch entry speed through the crank gate.
- [VERIFY] Control Hub brownout voltage (for the battery-budget ramp).
- [VERIFY with the user] Driver bias button (2.6 item 2) and the speed governor (5, item 19).
- [UNVERIFIED] Whether 1678's short lead was tuned on purpose; whether 6328's override `||` was meant; whether 6328's
  rumble trigger was meant to check hub state.
- Re-run the drift ratio (4.1) and the headroom table (4.3) with the fitted Cd and lift after C1.

---

## Sources

FRC 6328 Mechanical Advantage, 2026 (MIT), read 2026-12-11, commit `5f53c92` (the head of `main` on that date):

- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotContainer.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/CompactingCommands.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/LaunchCalculator.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/flywheel/Flywheel.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/hopper/Hopper.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/kicker/Kicker.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/hubcounter/HubCounter.java

FRC 1678 Citrus Circuits, 2026 (no license; ideas only), via `source-1678.md`:

- https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/targeting/Targeting.java
- https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/shootingplanner/MotionCompensatedShootingPlanner.java
- https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/trends/TrendLines.java
- https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/verification/ShotVerifier.java
- https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java
- https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/SuperstructureConstants.java
- https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/shooter/ShooterConstants.java
- https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/DriveConstants.java

FRC 254 The Cheesy Poofs, 2025 (MIT), via `source-254.md`:

- https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java
- https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/commands/AutoAlignToPoseCommand.java
- https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/superstructure/ModalSuperstructureTriggers.java
- https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/superstructure/SuperstructureStateMachine.java

FRC 2910 Jack in the Bot, 2026 (MIT), commit 921c85b, via `source-2910.md`:

- https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java
- https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/ShooterInterpolation.java
- https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/PassingInterpolation.java
- https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java

FRC 4414 HighTide (no public 2026 code), via `source-4414-site.md` and `source-4414-falcon.md`:

- https://2026.team4414.com/
- https://2026.team4414.com/binder_assets/CadPhotos/software.webp
- https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602 (posts 62, 116)
- https://github.com/Team4414/FalconDashboard

Peers, via `source-peers.md`:

- 971: https://github.com/frc971/971-Robot-Code/blob/main/frc971/control_loops/aiming/aiming.cc
- 4481: https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/util/ShotManager.java ,
  https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/util/SpeedManager.java
- 3476: https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/shooter/ShootingValues.java
- 1114: https://github.com/Simbotics/2026-Simbot-Tim/blob/main/src/main/java/frc/robot/commands/drive/DriveAimDrive.java
- FTC 8393: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShootingMath.java

Queen Bee inputs: `docs/design/SHOT-PHYSICS.md` 4.3, 5.3-5.6, 9.3-9.4, 10, 12, 15, 17; `notes-practice-shooting.md`
2, 4.2, 7; `ARCHITECTURE.md` 10.2-10.4; `AUTO-PLANNER.md` 6.2, 7.2; `docs/research/simulators/topic-physics.md` 4.2.
