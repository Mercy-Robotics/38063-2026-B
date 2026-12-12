# Topic: PID tuning and optimization, feedforward identification, state-space control, and sim-to-real carry-over

Research for the Queen Bee match simulator and Kinetic. Written 2026-12-11 from primary sources: WPILib, CTRE, REV, FTC,
goBILDA, and gm0 docs; source code read on github.com through the GitHub API (WPILib `allwpilib` main, Pedro Pathing
Quickstart, AdvantageKit templates); published papers; and the per-tool notes in this folder. Nothing was cloned,
downloaded, or run (one public PDF was read as text). Marks: **[UNVERIFIED]** = could not confirm; **[ANALYSIS]** = my
own math or reasoning; **[est]** = an estimate from rough inputs.

Shorthand: **WPI** = `https://github.com/wpilibsuite/allwpilib/blob/main/`, **WPID** =
`https://docs.wpilib.org/en/stable/docs/software/advanced-controls/`.

**Already covered elsewhere, not repeated here.** The SysId test design, OLS fit, eigenvalue check, LQR-with-delay
gains, and controller presets (`tool-vendor-sim.md` sections 6.2 to 6.4, `tool-wpilib-maple.md`); Phoenix 6 and REV
device-layer sims and Motion Magic (`tool-vendor-sim.md`); the pose estimator gain and replay (`tool-wpilib-maple.md`,
`tool-path-tools.md`); Pedro Foresight and Road Runner followers (`tool-path-tools.md`); Kinetic's
`KineticMechanismControl`, Measure automatically, and Model check (`notes-kinetic.md` section 8); the shot model
(`notes-practice-shooting.md`). This file adds the control math across all tools, compares tuning methods, checks what
Kinetic already does, and recommends what fits Queen Bee's sim and Kinetic.

---

## 0. The short version

1. **Every serious tool does the same three steps: identify the plant, compute feedforward from it, then add a small
   feedback loop.** The plant model is `V = kS·sgn(v) + kV·v + kA·a (+ kG or kG·cos θ)`. WPILib SysId, Phoenix 6, REVLib
   2026, Road Runner, Pedro AutoTune, Kinetic, and WPILib's 2027 Expansion Hub API all use these same four numbers.
   No game-style simulator (FRS, xRC, MoSim, frc2026sim) has a tuning tool. Their gains are typed in by hand.
2. **Auto-tuning in FIRST is model-based, not search-based.** SysId turns kV and kA into PD gains with LQR plus delay
   compensation. Pedro's AutoTune fits a first-order step response and places the closed-loop poles (kP = τα²/K).
   Relay (Åström–Hägglund), Ziegler–Nichols, Bayesian optimization, and other optimizers appear in the literature but in
   no FIRST tool I found.
3. **Tuning carries over from sim to robot only when the sim plant is the identified plant plus the real delays.**
   AdvantageKit's own templates keep separate sim and real gains (turn kP 8.0 in sim, 2.0 on the robot), because their
   sim plant is not identified. For Queen Bee's flywheel, a 30 ms delay (the hub's 50 ms velocity window plus the loop
   period) cuts the safe kP by about 3 to 10 times compared with a no-delay design (section 6). A sim without that
   delay would suggest gains that oscillate on the robot.
4. **New and directly portable:** WPILib's `DCMotorBiasEstimator` (added 2026-11-14) is a 2-state observer that
   estimates the voltage needed to cancel unmodeled load. It replaces most kI with no overshoot. Its gain math is 6
   lines of plain arithmetic, fine for Java 8 (section 4.3). It suits the flywheel's per-ball dip.
5. **Two concrete Kinetic findings.**
   - Pedro lowered its heading AutoTune α from 18.25 to 12 on 2026-11-29, and Kinetic still uses 18.25.
   - Kinetic's unverified "wpilib" SysId export names match WPILib's `SysIdRoutineLog` source pattern. The remaining
     unknown is the metadata format (section 8).

---

## 1. Tools swept, and what each does for tuning

| Tool | Tuning method | Math | Runs where | Source |
|---|---|---|---|---|
| WPILib SysId | Quasistatic ramp plus dynamic step, OLS fit, LQR gain suggestion | See `tool-vendor-sim.md` 6.3 and 6.4 | Desktop app on a WPILOG | [WPI tools/sysid](https://github.com/wpilibsuite/allwpilib/tree/main/tools/sysid) |
| WPILib browser tuning sims | Manual, guided: flywheel, turret, vertical arm, elevator | Same plant as the feedforward classes, plus sensor delay and gearbox loss | Web page | [WPID tutorial intro](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/tutorial-intro.html) |
| WPILib state-space (`LinearSystemLoop`) | LQR plus Kalman filter, tuned by tolerances | Section 3 | Robot code | [WPID state-space intro](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-intro.html) |
| Phoenix 6 (Talon FX) | Hand-tuned Slot gains kS, kV, kA, kG, kP, kI, kD; SysId through SignalLogger | 1 kHz on-device loop | Motor controller | [CTRE closed-loop requests](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/closed-loop-requests.html) |
| REVLib 2026 (SPARK) | Hand-tuned kS, kV (formerly kF), kA, kG, kCos, kCosRatio plus PID | Device loop | Motor controller | [REV feedforward](https://docs.revrobotics.com/revlib/spark/closed-loop/feed-forward-control), [changelog](https://docs.revrobotics.com/revlib/install/changelog) |
| ReCalc (reca.lc) | Predicts kG, kV, kA and feedback kP, kD from the motor and the mechanism before it is built | Not published | Web | [reca.lc/arm](https://www.reca.lc/arm) |
| FTC SDK hub PIDF | `setVelocityPIDFCoefficients(P, I, D, F)`; REV's rule F = 32767/maxV, P = 0.1F, I = 0.1P, D = 0; position P = 5 | Hub loop at 20 Hz (gm0) | Hub firmware | [REV PIDF guide](https://docs.revrobotics.com/first-global/fgc-pid), [FTC docs](https://ftc-docs.firstinspires.org/programming_resources/shared/pidf_coefficients/pidf-coefficients.html), [gm0](https://gm0.org/en/latest/docs/software/concepts/control-loops.html) |
| WPILib 2027 Expansion Hub API | `setPID(p, i, d)` and `setFF(s, v, a)` in volts; "motor control period is 10ms" | Hub firmware loop | FRC Systemcore plus hub over USB | [WPI ExpansionHubVelocityConstants.java](https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/hardware/expansionhub/ExpansionHubVelocityConstants.java) |
| Road Runner 1.0 | Power ramp 0.1/s to 0.9 → kS and kV regression on a robot-hosted web page; kA by hand (start near 1e-7, ×10 steps) | Linear regression | Robot web page | [RR tuning](https://rr.brott.dev/docs/v1-0/tuning/) |
| Pedro AutoTune (v3) | Step at 0.4 power for 1.2 s → K and τ → pole placement | Section 5.4 | Robot web page, port 10158 | [Pedro Foresight tuning](https://pedropathing.com/docs/pathing/tuning/foresight), [ForesightTuner.java](https://github.com/Pedro-Pathing/Quickstart/blob/HEAD/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/ForesightTuner.java) |
| AdvantageKit templates | kS and kV ramp at 0.1 V/s; `LoggedTunableNumber` (`ifChanged`); separate sim gains | OLS | Robot | `tool-advantagescope.md`; [DriveConstants.java](https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/template_projects/sources/spark_swerve/src/main/java/frc/robot/subsystems/drive/DriveConstants.java) |
| Kinetic | Measure automatically (OLS with eigen check), first-order ID with Pedro α, Model check (replay R²), SysId WPILOG export, live gains | Section 8 | Electron app plus robot | Local repo `Kinetic-Dashboard/app/src/tuning/characterize/` |
| FRS, MoSim, xRC, frc2026sim, frc4206 | Hand gains only. FRS: Phoenix-like kS + kV·v + kP·e per robot, aim PD 6 / 0.3. MoSim: fixed-point PID and Debug Plotter. frc4206: Tuner X gains in TOML, hot reload. | — | — | per-tool files in this folder |
| FTC sims (virtual_robot, Webots bridge) | `virtual_robot` PIDF setters do nothing; Webots position PID default (10, 0, 0) | — | — | `tool-ftc-sims.md` |
| FTC PID Tuner (OpenFTC) | Live manual tuning over UDP; archived, replaced by FTC-OpMode-Tuner | — | — | [OpenFTC/FTC-PID-Tuner](https://github.com/OpenFTC/FTC-PID-Tuner) |
| MATLAB PID Tuner and closed-loop autotuner | From a model, or by injecting a test signal and estimating the frequency response on hardware | Frequency response | Desktop or embedded | [MathWorks video](https://www.mathworks.com/videos/how-to-automatically-tune-pid-controllers-1600850427273.html) |

No FTC project with a relay-feedback autotuner turned up in my search; this is a gap, not proof that none exists.

---

## 2. Feedforward: what the tools actually compute

### 2.1 The shared model

A brushed DC motor with friction and gravity:

```
V = kS·sgn(v) + kV·v + kA·a + kG              (elevator, or constant load)
V = kS·sgn(v) + kV·v + kA·a + kG·cos(θ)       (arm, θ from horizontal)
```

kV comes from back-EMF, kA from inertia (kA = R·J/(Kt·G) for gearing G), kS from friction, and kG from gravity. As a
plant, dv/dt = −(kV/kA)·v + (1/kA)·(V − kS·sgn v − kG). So **A = −kV/kA, B = 1/kA**, and the time constant is
**τ = kA/kV** ([WPID state-space intro](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-intro.html),
[WPI ols-derivations.md](https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/docs/ols-derivations.md)).

The current SysId fit is **continuous-time**: OLS on `dx/dt = αx + βu + γ·sgn(x) (+δ, or +δ·cos + ε·sin)`. The arm
offset is absorbed by fitting both cos and sin, so the encoder's zero does not have to be exactly horizontal
([WPI ols-derivations.md](https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/docs/ols-derivations.md)).

### 2.2 WPILib's discrete feedforward (more exact than kA·a)

`SimpleMotorFeedforward.calculate(current, next)` does not use kA·a. It inverts the exact zero-order-hold step
([WPI SimpleMotorFeedforward.java](https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/controller/SimpleMotorFeedforward.java)):

```
A_d = exp(−kV/kA · dt)
B_d = (A_d − 1)/A · B = (1 − A_d)/kV
u   = kS·sgn(v_k) + (v_{k+1} − A_d·v_k) / B_d
```

When kA < 1e-9 it falls back to kS·sgn(v) + kV·v. The default dt is 20 ms.

`ArmFeedforward.calculate(angle, v, vNext)` goes further. It starts from the kS + kV + kA + kG·cos guess. Then it uses
autodiff and Newton's method, with step shrinking, to find the voltage whose RK4-integrated next speed matches vNext
([WPI ArmFeedforward.java](https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/controller/ArmFeedforward.java)).

**[ANALYSIS]** The difference from kA·a grows as dt/τ grows. For Queen Bee's flywheel (τ ≈ 0.59 s, section 6) at a
10 to 20 ms loop, it is under 2%, so it does not matter. For a fast, light mechanism (a small τ, such as the turret
servos), it can matter. The formula costs one `exp` per mechanism, computed once.

### 2.3 How each controller applies feedforward on the device

| Device | Terms | Units | Notes |
|---|---|---|---|
| Talon FX (Phoenix 6) | kS, kV, kA, kG, kP, kI, kD | Units of the chosen output: duty cycle, volts, or amps for TorqueCurrentFOC | 1 kHz loop. GravityType is Elevator_Static or Arm_Cosine; Arm_Cosine needs the sensor to read 0 at horizontal, plus `GravityArmPositionOffset` (±0.25 rot). `StaticFeedforwardSign` uses the velocity-reference sign by default; the closed-loop-error sign is for unprofiled position, where it can dither. `ContinuousWrap` takes the shortest path within one rotation. ([closed-loop requests](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/closed-loop-requests.html), [Slot0Configs](https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/configs/Slot0Configs.html)) |
| SPARK (REVLib 2026.0.0+) | kS, kV, kA, kG, kCos, kCosRatio, plus PID; an arbitrary feedforward voltage per setpoint | kS, kG, kCos in V; kV in V per motor RPM; kA in V per RPM/s | kA only in MAXMotion modes. kG and kCos "shouldn't be used together". kCos needs the sensor at zero when horizontal. ([REV feedforward](https://docs.revrobotics.com/revlib/spark/closed-loop/feed-forward-control)) |
| REV hub under the FTC SDK | P, I, D, F per port and per RunMode | F = 32767/maxV (ticks/s), which implies an output scale of 32767 | Lost on hub power cycle; set every OpMode. The internal loop is "locked at a 20hz refresh rate" per gm0. The default values are **[UNVERIFIED]**; read them with `getPIDFCoefficients(RUN_USING_ENCODER)`. ([FTC docs](https://ftc-docs.firstinspires.org/programming_resources/shared/pidf_coefficients/pidf-coefficients.html), [REV guide](https://docs.revrobotics.com/first-global/fgc-pid), [gm0](https://gm0.org/en/latest/docs/software/concepts/control-loops.html)) |
| Expansion Hub under WPILib 2027 | `setPID`, `setFF(s, v, a)` in volts per SI unit; position `setS` and continuous input | Volts, radians or meters | 10 ms motor control period. Whether FTC SDK firmware exposes this volts-based loop is **[UNVERIFIED]**; treat it as FRC-only for 2026-27. ([WPI ExpansionHubPositionConstants.java](https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/hardware/expansionhub/ExpansionHubPositionConstants.java), [ExpansionHubMotor.java](https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/hardware/expansionhub/ExpansionHubMotor.java)) |

**Why this matters for Queen Bee:**
- FRC teams get a 1 kHz loop on the motor controller. FTC teams get either a 20 Hz hub loop or their own loop at the
  OpMode rate, which is 50 to 100 Hz with a velocity measurement that is about 25 ms old (section 6).
- So FTC gains must be lower than FRC habits suggest.
- Kinetic's choice of `RUN_WITHOUT_ENCODER` plus a laptop-tunable loop (`notes-kinetic.md` section 8) is right.

---

## 3. State-space control and Kalman filters in WPILib

### 3.1 LQR

The cost is J = Σ (xᵀQx + uᵀRu). Q and R come from Bryson's rule, Q = diag(1/q²) and R = diag(1/r²), where q is the
largest acceptable error and r the largest acceptable voltage. The resulting law is u = K(r − x). Latency
compensation is K ← K·(A − BK)^(delay/dt). The docs warn this can shrink K "toward zero"
([WPID state-space intro](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-intro.html)).

Worked values from the docs:
- **Flywheel:** q = 8 rad/s, r = 12 V, dt = 20 ms ([flywheel walkthrough](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-flywheel-walkthrough.html)).
  Raising q from 0.1 to 1.0 rad/s drops K from about 81 to about 11.
- **Elevator:** q = (0.02, 0.4) and r = 12.
- **SPARK MAX velocity:** SysId's presets put the measurement delay at **112 ms** for the NEO's built-in encoder (an
  8-sample moving average with 32 ms between samples: (8 − 1)/2 × 32 ms) and **81.5 ms** for other encoders (a 50 ms
  backward difference over 100 ms plus a 64-tap, 1 ms moving average: (64 − 1)/2 × 1 ms = 31.5 ms)
  ([`FeedbackControllerPreset.hpp`](https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/include/wpi/sysid/analysis/FeedbackControllerPreset.hpp);
  same numbers in `tool-vendor-sim.md` 6.4). These are for default settings. The delay drops if the team shortens the
  filter window or measurement period, and any CAN status-frame period adds on top.

### 3.2 Kalman filter

Predict and correct ([WPID observers](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-observers.html)):

```
x⁻ = A·x + B·u                 P⁻ = A·P·Aᵀ + Γ·Q·Γᵀ
K  = P⁻Cᵀ(C·P⁻Cᵀ + R)⁻¹
x  = x⁻ + K(y − C·x⁻ − D·u)    P  = (I − K·C)·P⁻
```

Q and R are the squares of the model and measurement standard deviations. The flywheel example uses a model std dev of
3.0 rad/s and a measurement std dev of 0.01 rad/s at 20 ms. `LinearSystemLoop(plant, lqr, kf, 12 V, 0.020)` runs
predict, correct, and LQR together and clamps the output to 12 V. The walkthrough's model check: replay recorded
volts through predict only, then adjust kV and kA until the replay matches the log
([flywheel walkthrough](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-flywheel-walkthrough.html)).

The estimator family on WPILib main (listing of [WPI wpimath estimator](https://github.com/wpilibsuite/allwpilib/tree/main/wpimath/src/main/java/org/wpilib/math/estimator)):
- `KalmanFilter`
- `SteadyStateKalmanFilter`: the gain is fixed, which assumes predict and correct are always called in pairs.
- `ExtendedKalmanFilter`
- `UnscentedKalmanFilter` and `MerweUKF`: the UKF docs prefer "S3UKF" sigma points over Merwe's.
- `KalmanFilterLatencyCompensator`: replays delayed vision.
- `ParticleFilter`: new; bootstrap/SIR, resampling only when the effective sample size is low.
- `DCMotorBiasEstimator`: new (section 4.3).
- Pose estimators, including `TwoDeadWheelPoseEstimator`.

Background math is in Tyler Veness, *Controls Engineering in FRC*:
https://file.tavsys.net/control/controls-engineering-in-frc.pdf (linked from the
[SteadyStateKalmanFilter source](https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/estimator/SteadyStateKalmanFilter.java)).

**[ANALYSIS] Fit for FTC.** WPILib's matrix classes need Java 25 on the 2027 line (`tool-wpilib-maple.md`), so they
cannot run on the Control Hub. For 1-state and 2-state mechanisms, the scalar formulas are a few lines each. Hand-code
them in Java 8. Use the full classes only on the laptop side (sim, Kinetic analysis) if wanted.

---

## 4. PID details that change results

### 4.1 WPILib `PIDController`

From [WPI PIDController.java](https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/controller/PIDController.java):
- **Error:** with continuous input, the error is wrapped by `inputModulus` to ±half the range.
- **Derivative:** on error, computed as (e − e_prev)/**period**, where the period is fixed at construction (default
  20 ms).
- **I-zone:** the integral resets to 0 when |e| exceeds `iZone`.
- **Integral clamp:** the integral is clamped to [minIntegral/kI, maxIntegral/kI], so the cap is in output units.

**[ANALYSIS]** On FTC the loop period varies, typically 8 to 25 ms with I2C reads. A fixed period biases D and I by
the period ratio. Kinetic's `KineticMechanismControl` takes dt from the command clock (`notes-kinetic.md` section 8),
which is right; any Queen Bee helper must do the same.

### 4.2 Common failure modes (WPILib's list)

The WPILib docs name three ([common issues](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/common-control-issues.html)):
- integral windup: use an I-zone or an integrator range, and note "Most mechanisms in FRC do not require any integral control";
- voltage sag: command volts every loop;
- actuator saturation.

They also show that P-only control cannot hold a flywheel at speed ("PID-only control is not a very good control scheme
for flywheel velocity!") and that feedforward-only control cannot hold an arm
([flywheel tutorial](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/tuning-flywheel.html),
[arm tutorial](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/tuning-vertical-arm.html)).

The flywheel tutorial's plant adds sensor delay and gearbox loss. It injects a ball at about 5 s as a
speed-dependent friction torque over a quarter turn. Its tuned values are kV 0.0075 and kP 0.1.

### 4.3 `DCMotorBiasEstimator` (new on WPILib main, 2026-11-14): integral action without overshoot

From [WPI DCMotorBiasEstimator.java](https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/estimator/DCMotorBiasEstimator.java)
(commit "[wpimath] Add DC motor bias estimator (#9676)").

The model is `a = −kV/kA·v + 1/kA·(u + d) − kS/kA·sgn(v) − kG/kA`, where d is an unknown input bias in volts. The
discrete form is:

```
A_d = exp(−kV/kA·dt)        B_d = −expm1(−kV/kA·dt)/kV     (kA = 0: A_d = 0, B_d = 1/kV;  kV = 0: A_d = 1, B_d = dt/kA)
augmented state [v, d]:  Φ = [[A_d, B_d],[0, 1]],  Γ = [B_d, 0],  C = [1, 0]
```

The gains come from pole placement. The bias pole is p_d = exp(−dt/T); the velocity pole is p_v = exp(−dt/(T/5)),
five times faster:

```
l1 = 1 + A_d − p_v − p_d
l2 = (1 − p_v)(1 − p_d) / B_d
```

The update each loop:

```
u  = V_applied − kS·sgn(v_meas) − kG
r  = v_meas − v̂
v̂  = A_d·v̂ + B_d·(u + d̂) + l1·r
d̂ += l2·r
```

You subtract d̂ from the next command.

- **Why it beats kI:** per the class comment, it integrates only *unmodeled* disturbance, not the expected transient,
  so it does not overshoot.
- **Diagnostics:** a d̂ that rises with speed means kV is wrong. A d̂ that flips sign when the direction reverses means
  kS is wrong.
- **Licensing:** the code is BSD (WPILib license), so it can be copied with the notice.

**[ANALYSIS] Queen Bee use:**
- **Flywheel:** each ball takes a short load. With T ≈ 0.1 to 0.2 s, d̂ recovers the speed dip faster than a
  conservative kP and without kI windup.
- **Lift:** it absorbs a kG that changes with the carried load.
- **Sim:** the same code runs unchanged in the sim, where the ball-load torque is known, so a JUnit test can check
  that d̂ tracks it.

### 4.4 Gain search by hand (WPILib's recommended method)

Double the gain until the effect appears. Then bisect: take the midpoint between the last value that was too high and
the last that was too low, and repeat until it converges
([WPID tutorial intro](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/tutorial-intro.html)).
gm0's FTC procedure is the classic one: set I and D to 0, raise P until it oscillates, raise D until there is no
overshoot, and add I only for a steady-state error
([gm0](https://gm0.org/en/latest/docs/software/concepts/control-loops.html)). gm0 also recommends trapezoid profiles
for most FTC mechanisms.

---

## 5. Auto-tuning methods, with their math

### 5.1 Ziegler–Nichols (1942)

Raise P until the loop oscillates steadily at the ultimate gain Ku with period Tu. Then set
([Wikipedia, citing Ziegler and Nichols, Trans. ASME 64:759–768](https://en.wikipedia.org/wiki/Ziegler%E2%80%93Nichols_method)):

| Type | Kp | Ki | Kd |
|---|---|---|---|
| Classic PID | 0.6 Ku | 1.2 Ku/Tu | 0.075 Ku·Tu |
| PI | 0.45 Ku | 0.54 Ku/Tu | — |
| PD | 0.8 Ku | — | 0.10 Ku·Tu |
| "No overshoot" PID | 0.20 Ku | 0.40 Ku/Tu | 0.066 Ku·Tu |

The classic rule aims for quarter-wave decay, which gives aggressive gains with significant overshoot.

### 5.2 Relay feedback (Åström and Hägglund, 1984)

Replace the controller with a relay of amplitude h, so the output is ±h. The loop settles into a limit cycle of
amplitude a and period Pu. From the describing function, **Ku ≈ 4h/(π·a)** and ωu = 2π/Pu. Then apply 5.1.

Sources: the Cambridge excerpt ([9781107058712 excerpt](https://assets.cambridge.org/97811070/58712/excerpt/9781107058712_excerpt.pdf))
and a Lund report ([TFRT 7370](https://lup.lub.lu.se/search/files/48381526/TFRT_7370.pdf)). Known errors: the
describing-function approximation, and a static load disturbance during the test, both bias Ku and Pu.

**[ANALYSIS] When it fits FTC:**
- **Good:** mechanisms you cannot model in volts, such as Queen Bee's turret on two continuous servos. Relay feedback
  measures the real loop, including the servo electronics, gear backlash, and the hub delay, and needs only ±h power.
- **Bad:** a flywheel. A first-order plant with little delay barely oscillates, so the test is slow and noisy.
- **Safety:** add a hysteresis band of about the encoder noise to avoid chatter, and keep the amplitude inside the
  soft limits.

### 5.3 SIMC: model-based PI and PID from a step test (Skogestad, 2003)

For a first-order-plus-delay plant k·e^(−θs)/(τ1·s + 1), the PI settings are **Kc = (1/k)·τ1/(τc + θ)** and
**τI = min(τ1, 4(τc + θ))**. For a second-order plant, add **τD = τ2**, in series form. There is one knob, τc.
- τc = θ gives "tight" control with a gain margin of about 3.
- A larger τc gives smoother control.
- The rules give a robustness peak Ms of about 1.7 at τc = θ.

Sources: [Skogestad and Grimholt, SIMC PID chapter, eqs. 23–29](https://skoge.folk.ntnu.no/publications/2012/skogestad-improved-simc-pid/old-submitted/simcpid.pdf)
and [Skogestad's README for the 2003 J. Process Control paper](https://skoge.folk.ntnu.no/publications/2003/tuningPID/README.html.folkmigration).

**[ANALYSIS] SIMC written in SysId units.** It needs no step test beyond Measure:

- **Velocity loop** (flywheel, roller): k = 1/kV and τ1 = kA/kV. This gives
  **kP = kA/(τc + θ)** (V per unit/s) and **kI = kP/min(kA/kV, 4(τc + θ))**.
- **Position loop** (lift, turret), plant (1/kV)/(s·(τs + 1)): the integrating case (τ1 → ∞, k′ = 1/kV) gives
  **kP = kV/(τc + θ)**, **τD = kA/kV**, so **kD ≈ kA/(τc + θ)** (series form), and τI = 4(τc + θ) if I is used.
- **θ for FTC:** half the velocity window, plus half the loop period, plus any servo or filter lag. Section 6 has
  numbers.

This is a closed-form, explainable alternative to SysId's LQR suggestion. The two agree well for the flywheel
(section 6).

### 5.4 Pedro AutoTune heading kP: first-order ID plus pole placement

From [ForesightTuner.java `HeadingTuner`](https://github.com/Pedro-Pathing/Quickstart/blob/HEAD/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/ForesightTuner.java):
1. Spin the robot at power 0.4 for 1.2 s.
2. K = the mean of the last 15 turn rates, divided by 0.4.
3. τ = −1/slope of a line fit of ln(K − ω/0.4) against t, using only samples between 10% and 80% of K.
4. kV = 1/K, kA = τ/K, and **kP = τ·α²/K**.

The heading α is **12**. It was lowered from 18.25 in commit `b8706d7`, "lower heading alpha to 12", on 2026-11-29.
The translational α values are 10.2 and 6.2.

**[ANALYSIS] Meaning:** for the plant K/(s(τs + 1)) under P control, the characteristic equation is
τs² + s + K·kP = 0. So ωn = √(K·kP/τ) = α and ζ = 1/(2ατ). α is the chosen closed-loop natural frequency in rad/s. A
lower α means a softer and better-damped loop. The tuner multiplies kP by error/2 inside its own heading law, so the
effective ωn there is about α/√2.

### 5.5 Optimization in sim, and on hardware

**Bayesian optimization on hardware.** Marco, Hennig, Bohg, Schaal, and Trimpe (ICRA 2016) tune LQR weights with
Entropy Search over a Gaussian-process model of the cost. They use few experiments on a 7-DOF arm balancing a pole,
in 2- and 4-parameter problems ([arXiv 1605.01950](https://arxiv.org/abs/1605.01950)).

**Bayesian optimization versus differential evolution.** A 2025 study tunes PID on omnidirectional and
differential-drive robots and measures convergence, settling, rise, and overshoot. Its abstract does not give a
winner ([arXiv 2505.03159](https://arxiv.org/abs/2505.03159)).

**Dynamics randomization** (Peng, Andrychowicz, Zaremba, and Abbeel, 2017/ICRA 2018). Train or tune across
randomized simulator dynamics. Policies trained only in sim transferred to a real arm and were robust to calibration
error ([arXiv 1710.06537](https://arxiv.org/abs/1710.06537)).

**[ANALYSIS] Cost and fit.**

| Method | Experiments needed | Needs a model | Accuracy | Main limit |
|---|---|---|---|---|
| Hand search (double, then bisect) | 5 to 15 per gain | No | Good if the feedforward is good | Slow; it depends on who is tuning |
| Ziegler–Nichols ultimate gain | 1 slow ramp to oscillation | No | Aggressive; overshoot | Driving to sustained oscillation stresses parts |
| Relay (Åström–Hägglund) | 1 test, a few cycles | No | ±10 to 20% on Ku [est] | Biased by load and the describing function; poor on first-order loops |
| SIMC from SysId (5.3) | 0 extra (reuses Measure) | Yes (kV, kA, θ) | As good as kA and θ | Needs θ measured or estimated |
| LQR plus delay (SysId) | 0 extra | Yes | Optimal for the model | The delay term can collapse K (section 6); weights feel abstract |
| Pole placement (Pedro) | 1 step | First-order fit | Good for drive heading | One fixed α; no delay term |
| Sim optimizer (Nelder–Mead, CMA-ES, grid) over randomized plants | 50 to 500 sim runs, seconds each at max speed | Yes (identified sim) | As good as the sim | Garbage in, garbage out; needs the delays modeled |
| Bayesian optimization on the robot | 10 to 30 real runs | No | Good | Battery and time cost; noisy cost function |
| Disturbance observer (4.3) | 0 | Yes | Removes offset without kI | One more time constant to choose |

---

## 6. Worked example: Queen Bee flywheel (numbers are [est])

**Inputs:**
- goBILDA 5203 1:1 motor, 12 V: 6000 rpm free, 0.25 A free, 9.2 A stall
  ([listing](https://core-electronics.com.au/5203-series-yellow-jacket-motor-11-ratio-24mm-length-8mm-rex-shaft-6000-rpm-33-5v-encoder.html)).
- Stall torque is not listed. I took 0.147 N·m from the 5.2:1 version's 7.9 kg·cm divided by 5.2.
- Motor-to-main reduction G = 1.5 (16T:24T), and J_main ≈ 3.0e-4 kg·m² (`notes-qb-data.md`; that value assumes 1:1
  and needs recomputing).
- Kinetic's hub velocity model: a 50 ms window and a 20 counts/s quantum, both **[UNVERIFIED]** against REV firmware
  (`Kinetic-Dashboard/robot/sim/src/com/kinetic/sim/physics/EncoderModel.java`).

**Derived values** [ANALYSIS]:
- R = 12/9.2 = 1.30 Ω; Kt = 0.147/9.2 = 0.0160 N·m/A.
- kV_main = G·(12 − R·0.25)/ω_free = **0.0279 V/(rad/s)**, which gives a free speed of 4,110 rpm at the main shaft.
- kA_main = R·J/(Kt·G) = **0.0163 V/(rad/s²)**, so **τ = 0.59 s**.
- The 42 counts per main turn and the 20 counts/s quantum mean velocity moves in steps of about 29 rpm.
- θ ≈ 25 ms (half the window) + 5 to 10 ms (half the loop) ≈ **30 ms**.

**Gains** (V per rad/s at the main shaft; × 0.105 gives V per rpm):

| Method | kP | kI | Note |
|---|---|---|---|
| SIMC, τc = θ = 30 ms (tight) | 0.27 | 1.13 (τI 0.24 s) | 100 rpm of error → 2.8 V |
| SIMC, τc = 3θ (smooth) | 0.14 | 0.28 (τI 0.48 s) | |
| LQR, q 20 rad/s, r 12 V, dt 20 ms, no delay | 0.40 | — | |
| LQR, same, delay 30 ms | 0.135 | — | Matches smooth SIMC |
| LQR, q 8 rad/s (the WPILib example's), no delay → 30 ms delay | 0.64 → 0.054 | — | The delay compensation collapses an aggressive design |
| LQR, q 8 rad/s, delay 50 ms | 0.011 | — | Practically no feedback |

**Lessons:**
1. The delay sets the gain far more than the inertia does.
2. A sim that reads true velocity, with no window and no loop lag, will happily run kP 0.6. The robot will then
   chatter around the at-speed band.
3. SIMC and delay-compensated LQR agree when q is chosen sensibly, so either can be the Kinetic suggestion.
4. With kP this low, recovery after a ball comes mostly from feedforward plus a bias estimator (4.3) or a feedforward
   kick per ball (MoSim's "+250 rpm per ball" idea, `tool-mosim.md`), not from feedback.

---

## 7. How simulators make tuning carry over (or fail to)

| Approach | Who does it | What carries over | Failure mode |
|---|---|---|---|
| Plant built from identified kV and kA | WPILib `identifyVelocitySystem(kV, kA)` and `angularVelocityFromSysId`; SysId's `SimpleMotorSim` (`tool-wpilib-maple.md`, `tool-vendor-sim.md`) | Feedforward and LQR gains, exactly for the linear part | Friction shape (Stribeck), backlash, and the sensor pipeline are not in kV and kA |
| Plant from physics constants (motor, J, G) | WPILib `createFlywheelSystem`, maple-sim, MoSim (with a global fudge factor 1.276) | Rough feedforward | Gearbox loss and true J are guesses; MoSim's fudge hides the error |
| Vendor device layer runs the real firmware loop | Phoenix 6 sim (1 kHz loop, current limits), REV `SparkSim` (translated firmware, filter lag and noise) | Device gains and units | Only as good as the user's physics plant (`tool-vendor-sim.md`) |
| Separate sim gains | AdvantageKit templates: drive kV 0.1 real vs 0.0789 sim; turn kP 2.0 real vs 8.0 sim; drive kP 0.0 real vs 0.05 sim ([DriveConstants.java](https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/template_projects/sources/spark_swerve/src/main/java/frc/robot/subsystems/drive/DriveConstants.java)) | Nothing; the sim just has to behave | Tuning in sim is meaningless for the robot |
| Replay check of the model against logs | WPILib flywheel walkthrough (predict-only replay); Kinetic Model check (replay R², R² drop across sessions); AdvantageKit replay | Confidence that the plant is right | Needs good logs with volts, position, and time |
| Delay and filter modeling | WPILib tutorial plants (sensor delay, gearbox loss), PhotonVision latency, Kinetic `EncoderModel` (window, quantum, 16-bit wrap), SysId's per-controller delay presets | Feedback gain limits | Unmeasured FTC numbers; Kinetic's are UNVERIFIED |
| Dynamics randomization | Peng et al. 2018 | Robust gains | Wider bands lower performance |
| Game sims (FRS, MoSim, xRC) | Hand-tuned per robot against their own physics | Driver skill, not gains | Their plants are not your robot |

**[ANALYSIS] The rule that follows:** one set of numbers (kS, kV, kA, kG, and the delays), measured on the robot, feeds
four things: the feedforward, the gain suggestion, the sim plant, and the Model check. If the robot's gains do not
work in the sim, or the sim's gains do not work on the robot, the plant or the delay chain is wrong. Fix that instead
of keeping two gain sets.

---

## 8. What Kinetic already has (checked in the local repo, 2026-12-09 head `4049688`)

Read-only check of `Kinetic-Dashboard/app/src/tuning/` and `robot/sim/`:

**Already there:**
- `characterize/fit.ts`: OLS on centered and scaled columns with Neumaier-compensated sums, R² and adjusted R², 3σ
  residual flags, standard errors, an eigenvalue data-sufficiency check (minimum ratio 1e-6), and box-select exclusion.
- `characterize/diagnostics.ts`:
  - replay of volts through the fitted model, with a simulated-velocity R² (≥ 0.8 is OK);
  - a "hold probe" fallback for kS and kG;
  - an acceleration R² floor of 0.5;
  - `chooseGains` writes **feedforward only** (kS, kV, kA, kG). There is **no PID suggestion** (no LQR, SIMC, or
    pole placement for mechanisms).
- `characterize/firstOrder.ts` and `drive/estimators.ts`: Pedro-style first-order ID, kP = τ·α²/K, with
  `PEDRO_HEADING_ALPHA = 18.25`.
- `characterize/sysidExport.ts`: a WPILOG for SysId with an AdvantageKit name set (ships) and a WPILib name set
  (behind a flag, UNVERIFIED). Velocity uses a 50 ms window.
- `stepResponse.ts`, `burst.ts`, `noise.ts`, `GainEditor.tsx`, and `plant.ts` (Model check).
- `robot/sim/.../EncoderModel.java`: hub velocity window, quantum, and wrap.

**Findings:**
1. **Pedro α is out of date.** Pedro's HeadingTuner now uses α = 12 (commit `b8706d7`, 2026-11-29), and Kinetic uses
   18.25. Kinetic's heading kP suggestion is therefore (18.25/12)² ≈ 2.3 times Pedro's current value. Either follow
   Pedro's value per Pedro version, or expose α as the "aggressiveness" knob with 12 as the Pedro 3.0.2+ default.
2. **SysId WPILib names, verified from source.** `SysIdRoutineLog` writes
   - `sysid-test-state-<logName>` (string: `quasistatic-forward`, `quasistatic-reverse`, `dynamic-forward`,
     `dynamic-reverse`, `none`);
   - `<value>-<motorName>-<logName>` doubles for `voltage`, `position`, `velocity`, `acceleration`, and `current`.

   Each entry's metadata is the **unit name string** (for example `Volts`, `Meters`, `Rotations`, `MetersPerSecond`,
   `RotationsPerSecond`) ([WPI SysIdRoutineLog.java](https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/sysid/SysIdRoutineLog.java)).
   Kinetic's entry names match this pattern. Kinetic writes JSON metadata (`{"source":"kinetic","units":...}`), so
   whether the SysId app reads its units from that metadata is still **[UNVERIFIED]**. Writing WPILib's plain unit
   names would remove the doubt. Note that WPILib uses rotations for angles, while Kinetic writes radians.

---

## 9. Recommendations

### (a) Queen Bee's FTC desktop match sim running the real Java robot code

1. **The sim plant is the identified plant.**
   - Each mechanism's sim uses the kS, kV, kA, and kG from Kinetic Measure (stored with the robot constants).
   - Step the linear part exactly, A_d = exp(−kV/kA·dt), at 1 ms substeps.
   - Apply sgn, cos θ, hard stops, and current limits per substep (`tool-wpilib-maple.md`).
   - **The sim's "true" values are the measured values times a seeded error** (default ±3% kV, ±15% kA, ±30% kS
     [est]), so the controller's feedforward is never a perfect inverse. This is the same independence rule as the
     shot model.
2. **Model the FTC delay chain in the sim, or tuning will not carry over** (section 6):
   - the hub velocity window and quantum (Kinetic's `EncoderModel`; measure the real window once, since it is
     UNVERIFIED);
   - loop dt drawn from the measured Control Hub loop-time distribution;
   - the order of I2C and bulk reads;
   - battery sag on the commanded volts.

   Without these, gains tuned in the sim are 3 to 10 times too high.
3. **Port `DCMotorBiasEstimator`** (BSD, about 30 lines, Java 8) for the flywheel and the lift. Log d̂ as a tunable
   diagnostic. In JUnit, inject a known per-ball load torque in the sim and assert that d̂ converges within 3T and
   that the speed dip recovers within the at-speed band before the next feed.
4. **Robustness gate in JUnit:**
   - Run each mechanism's step and disturbance test across N = 50 seeds of randomized plant error, delay
     (±10 ms [est]), and battery voltage (12.0 to 13.6 V).
   - Fail if the worst case overshoots, leaves the at-speed band for longer than a set time, or saturates for longer
     than a set time.
   - This is dynamics randomization used as a test rather than for training.
5. **Offline gain optimizer** (a laptop-only tool, never on the robot):
   - Nelder–Mead or coordinate search over (kP, kD, T_bias) per mechanism.
   - Cost = worst case across the randomized set of ITAE, plus λ·∫u², plus a penalty for overshoot and band
     violations.
   - Each evaluation is one headless sim step test at maximum speed (milliseconds), so a few hundred evaluations are
     cheap.
   - Seed it from the SIMC values (5.3).
   - Bayesian optimization is not worth it when the sim is this cheap. Keep it as an idea only for on-robot tuning,
     where each run costs battery and time.
   - Output is suggestions with a diff. Never write gains into code automatically.
6. **Carry-over regression from real logs:**
   - Store a few real Measure recordings (volts, position, time) as JUnit fixtures.
   - Replay their volts through the sim plant and require simulated-velocity R² ≥ 0.8 (Kinetic's threshold).
   - If a mechanism changes (a belt, a motor), the test fails, and that prompts a re-measure.
7. **Relay test only for the turret** (5.2), because two CR servos have no volts model. Use it as a cross-check of the
   servo loop's Ku and Pu including backlash, with ±h power inside the soft limits and a hysteresis band. Use
   ZN "no overshoot" or SIMC on a fitted model, not classic ZN.
8. **Discrete feedforward** (2.2) for any mechanism where dt/τ > 0.05 [est], using WPILib's formula.
9. **Use measured dt in every PID term** (4.1), and keep the integral cap in output units (WPILib's
   min/max ÷ kI form).

### (b) Kinetic's dashboard and simulator (generic, any team)

1. **Gain suggestion after Measure** (the biggest gap):
   - Show SIMC (5.3) with one "smooth ↔ tight" slider (τc from 3θ to θ), plus SysId-style LQR with delay compensation
     as a second opinion.
   - Show θ broken down: velocity window/2, loop period/2, and any extra lag.
   - Plot the predicted step and disturbance response from the fitted plant, including the window and quantum.
   - Cost: pure math, a few lines.
2. **Fix the Pedro heading α** (finding 8.1), and label α as "closed-loop speed (rad/s)" with its damping ζ = 1/(2ατ)
   shown.
3. **Bias plot** over any recording (4.3 run offline in TypeScript): d̂ against velocity. A slope reads as "kV off by
   x%" and a step at reversal as "kS off". This complements Model check's R² drop with a reason.
4. **Robustness band:** draw 50 randomized-plant step responses as a shaded band behind the nominal one, so a team sees
   how fragile a gain is before trying it on the robot.
5. **Gain editor helpers:** "×2" and "midpoint" buttons that follow WPILib's search (4.4) and remember the last
   too-high and too-low values.
6. **SysId export:** write WPILib's unit-name metadata (`Volts`, `Rotations`, `RotationsPerSecond`) for the WPILib name
   set, and test it once in the real SysId app (finding 8.2).
7. **Gap request, generic: sim-in-the-loop tuning.**
   - Kinetic sends a parameter vector and a test name to a team's headless sim (over G1, `notes-kinetic.md` gap list).
   - The sim returns the response and the cost.
   - Kinetic runs the optimizer and shows the robustness band.
   - Example: "A team's flywheel sim runs a 3 s step and a 5-ball burst in 40 ms of wall time. Kinetic tries 200 gain
     sets and suggests kP 0.14, T_bias 0.15 s."
8. **Warn on hub PIDF:** if a mechanism uses `RUN_USING_ENCODER`, note gm0's 20 Hz internal loop and that its
   defaults are unknown until read. Kinetic already recommends `RUN_WITHOUT_ENCODER`.

### What not to copy

- Classic ZN gains on FTC mechanisms (too aggressive with 30 ms of delay).
- Separate sim and real gain sets (they hide a wrong plant).
- Global torque fudge factors (MoSim).
- A fixed-period PID on a variable FTC loop.
- LQR weights copied from FRC examples without the delay term, or with it but an aggressive q, where K collapses to
  about 0.

---

## 10. Open items

- The REV hub's real velocity window and quantum, its internal PIDF defaults, and whether `getVelocity()` uses
  timestamps: measure on the robot (a ramp at known speed, then compare position differences with `getVelocity()`).
- The 5203 1:1 stall torque (not listed) and the flywheel J at the 16:24 belt: a spin-down test gives J/kV directly
  (τ = kA/kV).
- Whether WPILib 2027 Expansion Hub firmware features (the volts loop, 10 ms) reach the FTC SDK.
- Whether the SysId app reads unit metadata from WPILOG entries.
- Pedro's translational α (10.2 and 6.2) could change the same way the heading α did; recheck at each Pedro release.

---

## Sources

- WPILib SysId OLS derivations: https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/docs/ols-derivations.md
- WPILib `SimpleMotorFeedforward.java`: https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/controller/SimpleMotorFeedforward.java
- WPILib `ArmFeedforward.java`: https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/controller/ArmFeedforward.java
- WPILib `PIDController.java`: https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/controller/PIDController.java
- WPILib `DCMotorBiasEstimator.java`: https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/estimator/DCMotorBiasEstimator.java
- WPILib `SteadyStateKalmanFilter.java`: https://github.com/wpilibsuite/allwpilib/blob/main/wpimath/src/main/java/org/wpilib/math/estimator/SteadyStateKalmanFilter.java
- WPILib estimator folder: https://github.com/wpilibsuite/allwpilib/tree/main/wpimath/src/main/java/org/wpilib/math/estimator
- WPILib `SysIdRoutineLog.java`: https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/sysid/SysIdRoutineLog.java
- WPILib Expansion Hub API: https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/hardware/expansionhub/ExpansionHubVelocityConstants.java, https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/hardware/expansionhub/ExpansionHubPositionConstants.java, https://github.com/wpilibsuite/allwpilib/blob/main/wpilibj/src/main/java/org/wpilib/hardware/expansionhub/ExpansionHubMotor.java
- WPILib docs, state-space intro: https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-intro.html
- WPILib docs, observers: https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-observers.html
- WPILib docs, flywheel walkthrough: https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-flywheel-walkthrough.html
- WPILib docs, tuning tutorials: https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/tutorial-intro.html, https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/tuning-flywheel.html, https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/tuning-vertical-arm.html
- WPILib docs, common control issues: https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/common-control-issues.html
- Tyler Veness, Controls Engineering in FRC: https://file.tavsys.net/control/controls-engineering-in-frc.pdf
- CTRE Phoenix 6 closed-loop requests: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/closed-loop-requests.html
- CTRE Slot0Configs: https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/configs/Slot0Configs.html
- CTRE SysId integration: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/wpilib-integration/sysid-integration/index.html
- REV feedforward: https://docs.revrobotics.com/revlib/spark/closed-loop/feed-forward-control
- REV changelog: https://docs.revrobotics.com/revlib/install/changelog
- REV FIRST Global PIDF guide: https://docs.revrobotics.com/first-global/fgc-pid
- FTC docs, PIDF coefficients: https://ftc-docs.firstinspires.org/programming_resources/shared/pidf_coefficients/pidf-coefficients.html
- gm0 control loops: https://gm0.org/en/latest/docs/software/concepts/control-loops.html
- Road Runner 1.0 tuning: https://rr.brott.dev/docs/v1-0/tuning/
- Pedro Foresight tuning: https://pedropathing.com/docs/pathing/tuning/foresight
- Pedro Quickstart `ForesightTuner.java`: https://github.com/Pedro-Pathing/Quickstart/blob/HEAD/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/ForesightTuner.java
- Pedro AutoTune repo (BSD-3-Clause): https://github.com/Pedro-Pathing/AutoTune
- AdvantageKit template `DriveConstants.java`: https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/template_projects/sources/spark_swerve/src/main/java/frc/robot/subsystems/drive/DriveConstants.java
- ReCalc arm: https://www.reca.lc/arm
- OpenFTC FTC PID Tuner: https://github.com/OpenFTC/FTC-PID-Tuner
- MathWorks PID autotuning: https://www.mathworks.com/videos/how-to-automatically-tune-pid-controllers-1600850427273.html
- Ziegler–Nichols: https://en.wikipedia.org/wiki/Ziegler%E2%80%93Nichols_method
- Relay feedback: https://assets.cambridge.org/97811070/58712/excerpt/9781107058712_excerpt.pdf, https://lup.lub.lu.se/search/files/48381526/TFRT_7370.pdf
- Skogestad SIMC: https://skoge.folk.ntnu.no/publications/2012/skogestad-improved-simc-pid/old-submitted/simcpid.pdf, https://skoge.folk.ntnu.no/publications/2003/tuningPID/README.html.folkmigration
- Marco et al. 2016 (BO for LQR): https://arxiv.org/abs/1605.01950
- Ghazal et al. 2025 (BO vs DE for PID): https://arxiv.org/abs/2505.03159
- Peng et al. 2018 (dynamics randomization): https://arxiv.org/abs/1710.06537
- goBILDA 5203 1:1 listing: https://core-electronics.com.au/5203-series-yellow-jacket-motor-11-ratio-24mm-length-8mm-rex-shaft-6000-rpm-33-5v-encoder.html
- Per-tool notes in this folder: tool-frs.md, tool-xrc.md, tool-frc2026sim.md, tool-frc4206.md, tool-mosim.md, tool-advantagescope.md, tool-wpilib-maple.md, tool-path-tools.md, tool-vendor-sim.md, tool-ftc-sims.md
