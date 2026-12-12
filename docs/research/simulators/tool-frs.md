# Tool: "FRS Simulator" (FRSim, First Robotics Simulator)

Research for Queen Bee's desktop match simulator and Kinetic. Read on 2026-12-11. Everything below has a source link.
**[UNVERIFIED]** marks things I could not confirm. **[inferred]** marks my own reading of code that I did not run.

How the facts were gathered:

- **Forum posts:** Chief Delphi threads by the authors and players.
- **FRS Mods:** the open-source mod project's notes. The mod authors got these by reading the game's code and testing it, so they are second-hand.
- **The game's own JavaScript:** I read it directly. It is the minified bundle that rebuilt.frsim.com sends to every browser (site version v60.11, build `f5adab6`). I only searched it for keywords in the browser. Nothing was downloaded, run, or patched.

The game is closed source. The formulas below are my own descriptions of its code, not copies.

---

## 1. Identification (STEP 1)

### 1.1 What "FRS Simulator" is (confidence: high, about 90%)

**FRS Simulator** is the game's own name for itself. It is also called **FRSim**, and it was first launched as **First Robotics
Simulator (Unofficial)**. It is a free FRC driving game that runs in the browser. Its pages carry the title "FRS
Simulator", and the menu says it is presented by WCP Canada.

| Item | Finding | Source |
|---|---|---|
| URLs | https://frsim.com (the old https://firstroboticsim.com now redirects there with HTTP 308). Each game has its own subdomain: https://rebuilt.frsim.com, https://frsim.com/reefscape, https://frsim.com/crescendo. | `curl -I` on firstroboticsim.com; [WCP post #133](https://www.chiefdelphi.com/t/wcp-2026-27-product-release-updates/523601/133) |
| Makers | Two high school students; the poster is the Chief Delphi handle `tomiokay`. No cited source gives a real name, so none is given here. They say they built two games, 20 robots, and online multiplayer in about a month, with AI help. | [CD 524544 #1](https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544/1), [#16](https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544/16) |
| Sponsors | WCP, WCP Canada, and Vivid Technologies (announced 2026-11-03). | [WCP post #133](https://www.chiefdelphi.com/t/wcp-2026-27-product-release-updates/523601/133) |
| License | **Closed source. No license is published.** Someone asked whether it would be open-sourced, and no answer appears in the thread. It is free to play. The menu also shows a Shop, a "Winter Pass", and a Locker (cosmetics). | [CD 524544 #21](https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544/21); I saw the live menu on 2026-12-11 |
| Tech stack | Next.js (Turbopack chunks) with three.js through React Three Fiber. Physics runs in a web worker. There are two physics engines. The default is a Rust engine compiled to WebAssembly (`frs_match.wasm`, which calls itself "frs-phys"). The fallback is a TypeScript engine built on the Rapier physics library. Multiplayer started as a Node WebSocket server. The live bundle references WebTransport and has `predict` and `rollback` message types [inferred]; the transport actually used and the netcode model are not confirmed. | [CD #1](https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544/1), [KNOWLEDGE-BASE 1.1](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/KNOWLEDGE-BASE.md), [GAME-INTERNALS](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/GAME-INTERNALS.md); the live bundle has a module that requires a vendored `rapier3d-rebuilt` |
| Games | CRESCENDO (2024), REEFSCAPE (2025), and REBUILT (2026, released 2026-10-12). REBUILT has 23 robots in its roster. | [CD #36](https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544/36); the live robot picker shows "Roster 23" |
| Activity | **Very active.** The site was at v60.11 (build `f5adab6`) on 2026-12-11. The game build changed on 2026-11-27. Events run about once a week, plus ranked play, leaderboards, replays, and accounts. | live site; [KNOWLEDGE-BASE 1.1](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/KNOWLEDGE-BASE.md); [CD #30](https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544/30), [#34](https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544/34) |
| Where robots come from | The authors build each robot from the team's reveal videos, binders, code, and public CAD. Robots are not imported from CAD files. Teams have called the models "vibe-CADed" (drawn from photos). | [WCP #133](https://www.chiefdelphi.com/t/wcp-2026-27-product-release-updates/523601/133), [CD #24](https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544/24) |
| How it compares | Players call it the best *game* (it has ranked play, an active community, and runs well on weak computers). MoSim is called more realistic. Players also say intake physics "vacuums" pieces in. | [CD 526300 #3, #11, #14, #18](https://www.chiefdelphi.com/t/for-you-which-is-the-best-simulator/526300/11) |

**Related open project (the best window into the game):** **FRS Mods** by Virat Ponugoti (FRC 10989),
https://github.com/vrobot-2/nix-10989-rebuilt-sim (no license file; created 2026-11-26; last pushed 2026-12-10).

- It is a browser extension and desktop app. It adds custom robots built from CAD, AI bots, and a graphics overhaul.
- To do this, the authors studied the game in depth. Their docs (`docs/KNOWLEDGE-BASE.md` and `docs/GAME-INTERNALS.md`) describe its internals in their own words.
- They say they read the code only (no changes to it) and that their annotated copy of the game's code is never published.

### 1.2 Other candidates for "FRS Simulator" (lower confidence)

| Candidate | What it is | Why it is less likely | Link |
|---|---|---|---|
| FRC Robot Simulator (SourceForge, "frcsimulator") | An old desktop tool that ran cRIO-era Java robot code by replacing the WPILib libraries. Listed as alpha. | The name only matches if "FRS" is a typo for "FRC". It is inactive. | https://sourceforge.net/projects/frcsimulator/ |
| FRCSim (WPILib + Gazebo) | A WPILib subproject from about 2014-2016 that ran robot code against Gazebo models. | It is retired; WPILib's own simulation replaced it. | https://petermitrano.github.io/WPILib_Developers_Guide/tutorials/FRCSim/intro_to_frcsim.html |
| FRUK Simulator | The FIRST Robotics UK simulator. | It is a different program. | https://github.com/FRUK-Simulator/Simulator |

---

## 2. How FRS handles each topic (STEP 2)

### 2.0 Overall architecture

| Piece | How FRS does it | Source |
|---|---|---|
| Tick and substeps | In the TS engine, one game tick is **1/60 s**. Each tick is split into **4 substeps**, so physics runs at **1/240 s** (240 Hz). The mod authors say the same about the Rust engine. A separate module (the hub chute) also uses `1/240`. | live bundle: a game-constants module exports `f = 1/60` and gravity `E = 9.81`, and the shared physics constants set `T = 4` substeps; [GAME-INTERNALS](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/GAME-INTERNALS.md) |
| Rapier solver settings | 4 solver iterations; contact natural frequency 120 Hz; damping ratio 5; max corrective velocity 3 m/s; 1 CCD (continuous collision) substep; prediction distance 2 mm; allowed overlap 5 mm; 4 extra iterations for rollers. | live bundle (shared physics constants) |
| Engine input per robot | Each step, every robot gets 11 numbers: `x, y, turn, intake, score, outtake, climb, block, stow, fieldRelative, hood`. These are driver *intents*. A "brain" (the robot's software) turns them into actuator commands. | [KNOWLEDGE-BASE 1.4](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/KNOWLEDGE-BASE.md); live bundle (the wasm `fs_step` input writer) |
| Data out | After each batch of steps, the worker posts a frame to the page: `{meta, buf, events}`. `buf` is a Float32 buffer that holds the position of every one of the 504 FUEL balls (about 40 kB). The page interpolates between the previous and current frame with an `alpha` value. | [NOTES.md](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/NOTES.md), [KNOWLEDGE-BASE 1.1](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/KNOWLEDGE-BASE.md) |
| Robots are data | Each robot is one JSON "spec" with these parts: `mass` (mass, center of mass, inertia), `drive`, `hull` (collision boxes), `intake`, `hopper`, `feed`, `shooter`, `joints`, `parts`, `look`, and `brain`. One engine runs every robot. | [KNOWLEDGE-BASE 1.5](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/KNOWLEDGE-BASE.md); [robot-overrides.json](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/mods/robot-overrides.json) |
| Determinism | Random draws come from a seeded hash keyed by match seed, robot id, and shot count. A solo run records an input log and a state-hash checkpoint every 60 ticks. The server re-simulates the log to verify leaderboard runs. | live bundle (shooter noise keyed by robot and shot number); [GAME-INTERNALS](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/GAME-INTERNALS.md); [CD #30](https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544/30) |

**Caveat:** the formulas in 2.1 to 2.8 come from the **TypeScript engine and the shared spec constants**, both of which ship in
the page bundle. The default Rust/WASM engine is compiled and cannot be read the same way. It receives the same JSON specs
and constants, so it most likely uses the same models **[inferred]**.

### 2.1 Physics models

**Motor model (DC motor, with stator and supply current limits).** The motor catalog in the live bundle has entries for
Kraken X60, X60 FOC, X44, and X44 FOC. Each entry has free speed, stall torque, stall current, free current, and rotor
inertia. For example, the X60 FOC entry is 5800 rpm, 9.37 N·m, 483 A, and 2 A. With bus voltage V = 12, the code derives:

- Winding resistance: `R = V / I_stall`
- Speed constant: `kV = ω_free / (V − R·I_free)`
- Torque constant: `kT = τ_stall / I_stall`

For a duty cycle `d` (from −1 to 1) and motor speed `ω`, the back-EMF is `e = ω / kV` and the stator current is
`I = (d·V − e) / R`. The current limits work by **narrowing the allowed range of duty**:

- **Stator limit** `I_s`: `|I| ≤ I_s` becomes `(e − I_s·R)/V ≤ d ≤ (e + I_s·R)/V`.
- **Supply limit** `I_sup`: supply current is `d·I`, so the condition `d·(d·V − e)/R ≤ I_sup` is a quadratic in `d`. Solving it
  gives `d ∈ [(e − √(e² + 4·V·I_sup·R)) / (2V), (e + √(e² + 4·V·I_sup·R)) / (2V)]`.

The commanded duty is clamped to the overlap of these ranges.

- Output torque is `count · kT · (I − I_free) · gearRatio · η`, with a default efficiency η = 0.9.
- The mechanism's inertia is the load inertia plus `count · J_rotor · ratio²` (the motor's rotor inertia seen through the gearbox).

Worked example (my numbers): an X60 FOC at stall with a 60 A stator limit and a 40 A supply limit. R = 12/483 ≈ 0.0248 Ω.

- The stator limit caps duty at 60 × 0.0248 / 12 ≈ 0.124.
- The supply limit would allow duty up to about 0.288.
- So the stator limit is the one that binds. The motor draws 60 A stator current but only 0.124 × 60 ≈ 7.4 A from the battery.

This is how current limits behave on a real CTRE controller, solved with algebra instead of a lookup table.

**Velocity-loop emulation.** A drive or flywheel motor told to hold a speed computes its volts like a Phoenix-6 velocity
request: `volts = kS·sign(v) + kV·v_motor_rps + kP·(v_cmd − v_meas)`. Then `duty = volts / busVoltage`, and the
current-limit clamp above is applied. Each robot spec carries its own `velocityGains {kP, kV, kS}`.

**Battery and brownout.** The battery class in the live bundle has three presets:

| Preset | Resting voltage | Internal resistance |
|---|---|---|
| Fresh | 12.9 V | 0.015 Ω |
| Used | 12.5 V | 0.023 Ω |
| Tired | 12.15 V | 0.029 Ω |

Each step it does the following:

1. Filters the load current with a 20 ms lag: `load += (I − load)·(1 − e^(−dt/0.02))`.
2. Adds up amp-hours used, and lowers the open-circuit voltage by 0.06 V per amp-hour.
3. Computes `V = V_oc − load·R_int`.
4. Calls a **brownout** when V drops below 6.75 V. It then holds V at 6.25 V or higher and caps the current the load can draw.
5. Ends the brownout after at least 60 ms *and* once V is back to 7.5 V or more. A new brownout is counted only if more than 1 s has passed since the last one.
6. Scales mechanism speed by `speedShare = min(1, V/12)`.

The drive model also scales motor stall torque by `busVoltage/12`. Brownout, the battery preset, "beaching" (getting stuck on a field element), and
"intake hits" are options of the **Driver practice** rule. The Driver practice rule is visible on the live Rules screen.
Players reported these were "just added" on 2026-11-19 ([CD 526300 #8](https://www.chiefdelphi.com/t/for-you-which-is-the-best-simulator/526300/8)).

**Swerve wheel-ground contact (TS engine, per module, each substep).** This is the most detailed part of the code. The steps are:

1. **Raycast suspension.** Each module sweeps a cylinder downward, starting 3 cm above the wheel and reaching 2 cm below it.
   The hit gives the contact point and the ground normal.
2. **Tire as a soft constraint.** The tire is a spring and damper (stiffness 1.5e5 N/m, damping ratio 0.4). It is solved as a
   Box2D-style "soft" contact: a normal impulse that is never negative.
3. **Friction impulses.** Each contact gets a rolling-direction impulse and a sideways impulse. These are solved by sequential
   impulses, 4 iterations, alternating the module order. The combined friction is clamped to a **friction circle**:
   `√(p_long² + p_lat²) ≤ μ·p_normal`. Static μ = 1.6, kinetic μ = 1.3 (used once the wheel is sliding), and μ = 0.8 on HDPE.
4. **Static friction as an anchor spring.** While a wheel is not sliding, the code adds up a small slip distance and feeds it
   back with a bias rate of 96 per second. That keeps a parked robot from creeping.
5. **The motor as an implicit constraint.** A DC motor's torque falls off in a straight line with speed. That makes it act like
   a damper with gain `B = τ_stall_total / ω_free` that pulls wheel speed toward `duty·ω_free`. The code solves the motor
   inside the same iteration loop as the friction, so wheel slip, traction, and motor torque all affect each other. The
   duty used comes from the clamp with current limits above. Wheel inertia is the wheel plus the reflected rotor inertia.
6. **Rolling resistance.** The wheel spins down at `0.02 · N · r / J`.
7. **Steering.** The steering angle moves at a fixed maximum rate (Kraken X44 free speed through 287/11 gearing, times 0.8).
   A module flips its wheel direction instead of turning more than 90°.
8. **Ice mode.** The Ice rule scales μ down.

**Pushing stat.** The "Push" number on the robot picker is computed as:

`min(pushShare · 4 · count · kT · 60 A · ratio · η / r_wheel, m·g·μ)`

That is, the smaller of what the motors can push (with 60 A per motor) and what traction allows. My check with an X60 FOC,
an assumed 6.75:1 ratio, a 2 in wheel, and the normalized 61.2 kg mass gives about 557 N ≈ 125 lbf from the motors and
961 N from traction. So the motors limit it, and 125 lbf is close to the picker's "130 lb" for robot 2910. Sources: live
bundle; formula restated in [robot-overrides.json](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/mods/robot-overrides.json).

**Ball (FUEL) flight and contact.** All of these values are in the live bundle's shared constants.

- **Air:** density 1.2 kg/m³ and kinematic viscosity 1.516e-5 m²/s, used to compute the Reynolds number (Re).
- **Drag:** `Cd = 0.5 + 0.1 · min(|S|, S_crit(Re))`, where S is the spin ratio (surface speed of the spin ÷ ball speed) and
  `S_crit = clamp(0.775 − 0.375·Re/1e5, 0.1, 0.55)`.
- **Lift (Magnus):** At low spin, `Cl = min(0.32, 0.9·S − 0.55·S²)`. There is an **inverse Magnus** dip: near `S_crit` the
  lift turns negative, down to −0.23 depending on Re (reference Re = 99,000). Then it rises again to 0.35 at S = 0.95, with a
  slope of 0.17 above that.
- **Spin decay:** constant 0.00296.
- **Ball-to-ball variation:**
  - Diameter tolerance from the game manual.
  - Mass: median 0.2155 kg, standard deviation 1.2 g.
  - Hardness: 39 to 70, standard deviation 3.
  - Carpet bounce: restitution 0.67 for soft balls and 0.61 for hard balls.
  - Rolling slow-down measured from video: 0.128 ± 0.019 m/s², split into an air part and a carpet part.
- **Friction and restitution:** there is a table for every pair of surfaces (fuel, carpet, polycarbonate, HDPE, aluminum, net,
  grip tape, compliant wheel, bumper fabric, and more). A trick makes Rapier's "multiply" combine rule give the right pair
  value: the ball's value is stored as √(fuel value), and every other material as its own value ÷ √(fuel value). Ball-on-ball
  then gives the fuel value, and ball-on-anything-else gives that material's value.
- **Simple preview:** a separate function predicts a ball's path with only quadratic drag (k = 0.0245) and gravity, in 4
  substeps per tick.

### 2.2 3D robot models, mechanism poses, and motion

- **Stock robots are built from simple shapes in code.** They have `look` blocks, numbered bumper panels, LEDs, and named
  `joints` (revolute or prismatic): `swerve_XX_steer`, `swerve_XX_wheel`, `turret`, `hood`, `flywheel`, `drawer`, `net`,
  `bowl`, `rotor`, and `blocker`. The renderer reads joint values from the physics frame and poses the parts each frame
  ([KNOWLEDGE-BASE 1.5](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/KNOWLEDGE-BASE.md)).
  - Collision uses separate simple boxes (`hull`), not the drawn mesh.
  - Rendering is three.js with PCF ("percentage") shadows, quality tiers, and a frame-time governor that lowers resolution
    when frames are slow ([KNOWLEDGE-BASE 1.1b](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/KNOWLEDGE-BASE.md)).
- **CAD robots (FRS Mods only, not the game itself).** The pipeline goes: team GLB (in mm) → strip hardware (screws, bearings,
  wires) → put each part in a named group → reduce the triangle count → bake vertex colors → fit axes automatically → write
  game-frame geometry into `robot.json` plus a `.bin` mesh file. The axes are fit with PCA and circle fits: spinner axles,
  the turret ring (a circle fit of the inner bearing race), swerve steering axes, and the shooter axle. The mod's renderer
  hides the stock meshes and animates the CAD groups from the game's joints
  ([KNOWLEDGE-BASE 5.2](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/KNOWLEDGE-BASE.md),
  [mechanisms.json](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/mods/mechanisms.json)).
- **Lesson the mod authors learned:** the ball-flight tuning depends on where the shooter axle sits. When they moved the
  physics axle to a robot's real flywheel position, shots went weak. They had to keep the physics axle at the base robot's
  position and draw the CAD flywheel about 17 cm away
  ([KNOWLEDGE-BASE 5.5](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/KNOWLEDGE-BASE.md)).
  - In other words, when the drawn model and the physics model disagree, the tuning breaks. Queen Bee's plan to generate both
    from one config avoids this.
- **Mechanism motion profile.** Every mechanism (arm, hood, turret, and so on) follows the same one-line profile. Each step:
  1. Compute the desired speed: `v_des = sign(err) · min(cruise·s, √(2·accel·s²·|err|))`.
  2. Move the velocity toward `v_des` by no more than `accel·s²·dt`.
  3. Snap to the target once it is reached.

  This is a time-optimal trapezoid (accelerate as hard as allowed, then cruise). `s` is a scale factor; tying it to battery
  `speedShare` would make mechanisms slow down when voltage sags **[inferred]**. Turret specs give `cruise` and `accel` in
  rad/s and rad/s² (live bundle; [robot-overrides-293.json](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/mods/robot-overrides-293.json)).

### 2.3 Trajectories and motion (velocity, acceleration, jerk)

- **No path planner for drivers.** Drivers drive by hand. Each robot spec has a `feel {maxSpeed, turnRate, accel}`; for
  example, the base robot uses 5.1 m/s, 11.2 rad/s turn rate, and 10 m/s² acceleration. These come from the team's real
  numbers. The robot picker shows them in ft/s and ft/s² (for 2910: 16.7 ft/s and 29 ft/s²).
- **Shooting slows the robot.** Players can set a per-robot "speed while shooting" and "turn while shooting" in Settings.
  While aiming, the brain multiplies the robot's speed by `aimTranslationScale` (0.3 to 0.5). Sources: live bundle; live
  Settings screen.
- **No jerk limit and no trajectory optimizer** for the drivetrain were found. Jerk only shows up in the mod's notes on a
  team's CTRE Motion Magic settings
  ([phoenix-facts.md](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/mods/phoenix-facts.md)). Autos are
  fixed routines shared by the whole match (for example `PRELOAD`, `NEUTR...`), and any stick input above a small threshold
  cancels them ([GAME-INTERNALS](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/GAME-INTERNALS.md)).
  How the auto paths themselves are built is **[UNVERIFIED]**.
- **Shot trajectory and time of flight.** Each robot brain stores `hubShot` and `passShot` lookup tables with columns
  `distance, rpm, hoodDeg, tof`. Values in between are found by straight-line interpolation. If a pass table has no `tof`,
  the brain estimates it as a drop under gravity only: `tof = √(2h/g)`, where h is the launch height above the landing point
  along the aim line (live bundle).

### 2.4 Aiming, shoot-on-the-move, and robot "brains" (the closest thing to PID tuning)

This is the robot code that `brain.kind = generic` runs, from the live bundle:

1. **Virtual target.** `target' = target − v_robot · tof(d)`, a **single pass** that is not iterated. For a turret robot, the
   velocity used is the velocity of the turret pivot point, `v + ω × r`.
2. **Heading controller.** It has a line-of-sight-rate feedforward plus PD:
   - The feedforward is `ψ̇_LOS = (dy·vx − dx·vy) / d²`, the rate at which the bearing to the target turns because the
     robot is moving.
   - The command is `ω_cmd = clamp(ψ̇_LOS + Kp·err + Kd·(ψ̇_LOS − ω), ±maxAimRate)`.
   - Typical gains are Kp = 6, Kd = 0.3, and maxAimRate = 5 rad/s.
   - Each robot sets a heading tolerance (2 to 3°) and a hood tolerance (1.5 to 2°).
   - Its RPM tolerance (100 to 360 rpm) works as a "ready to fire" gate.
   - `maxShotSpeed` (1.27 to 3.3 m/s) is the fastest the robot can drive and still fire.
3. **Flywheel controller.** It is feedforward plus P in volts (`kV·target + kP·error`) on a simulated inertia with drag.
   Spin-up time and recovery after each ball come out of the physics on their own (2.1 and 2.5).
4. **No automatic PID tuning or optimization was found.** The gains are fixed numbers in each spec, copied or hand-fitted from
   the team's code. The mod authors found that one team's heading PID was 6/0/0.2 in their real code. The base game's 6/0.3
   matches that well **[inferred]**
   ([KNOWLEDGE-BASE 5.6](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/KNOWLEDGE-BASE.md)).

### 2.5 Shooter launch model (exit speed, spin, and flywheel energy)

From the live bundle (shooter class):

- **Surface speeds:** drum surface speed `u = ω·r_drum`; hood roller surface speed `f = ω·ratio_hood·r_hood`.
- **Grip factor (`slip`):** it depends on how much the ball is squeezed. Compression is `c = 2r_ball − gap`. A
  hardness-blended stiffness gives `k = k_hard − (k_hard − k_mix)·exp(−(c − c_nom)/c_scale)`.
- **Exit speed:** `v_exit = k·(u + f)/2 · (1 + N·speedPct/100)`.
- **Spin:** `ω_ball = (u − f) / gap`.
- **Exit direction:** the angle is the upper roller angle minus the hood angle. Pitch and yaw get Gaussian noise. The noise
  comes from a Box-Muller draw (which turns uniform random numbers into normal ones), clipped at ±2.5σ.
- **Moving robots:** the ball's starting velocity is the **velocity of the exit point on the moving chassis** plus `v_exit`
  along the exit direction. The ball's spin also includes the chassis's own rotation rate. So shooting on the move comes
  straight from the physics.
- **Energy drain:** each shot takes energy out of the flywheel:
  `E = ½·m·v_exit² + ½·(0.4·m·r²)·ω_ball²`, divided by an efficiency. The flywheel's new speed comes from its kinetic energy
  minus E. That drop is the **speed dip between shots**.
- **Default spread:** pitch 1°, yaw 1°, speed 2%. The settings have tighter tiers, and individual robots override it (for
  example, team 293 uses 1°, 0.8°, and 4%).

### 2.6 Current calculations and limits

- Every drive and steer motor has a `statorLimit` and a `supplyLimit` in its spec. For example, one stock robot uses drive
  50 A stator / 40 A supply and steer 60 A / 20 A. The duty-clamp formulas in 2.1 enforce these exactly.
- A motor's supply current is `|I_stator · duty| · count`. Adding these up gives the battery load in 2.1, which sets the
  voltage sag and brownouts. That the code sums them this way is **[inferred]**: the fields `supplyAmps`, `amps`, and the
  battery `step(load)` exist, but I did not read where they are added together.
- The brain changes drive limits while climbing (`setLimits`). The robot picker's "Push" stat uses a fixed 60 A per drive
  motor (2.1).

### 2.7 Loop time, slowdowns, and netcode

- **Fixed timestep.** The sim takes fixed steps, and rendering interpolates between them (`alpha`). Per-instance speed is
  limited by rendering, not physics. The mod authors ran about 6.5× real time in a small window by scaling the browser's
  clocks ([NOTES.md](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/NOTES.md)).
- **Known bug.** In singleplayer, the match timer ran on wall-clock time while the sim slowed down at low frame rates. Players
  on slow computers got less match time. The author said he would fix it
  ([CD #39-40](https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544/39)).
  The lesson: **drive the match clock from sim ticks, never from wall time.**
- **Performance telemetry.** The page reports these counts once 600 frames have passed (live bundle):
  - frames slower than 17, 33, and 100 ms;
  - `simMs`, `catchMs` (time spent catching up), and `restMs`;
  - steps per frame, late wakes, catch-up ticks, and owed ticks;
  - `stepMs`, the step cap, and the worst frames.

  The "." key shows connection stats (network and ping) ([CD #29](https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544/29)). The only frame-time feature found is the
  governor that lowers resolution when frames are slow ([KNOWLEDGE-BASE 1.1b](https://github.com/vrobot-2/nix-10989-rebuilt-sim/blob/master/docs/KNOWLEDGE-BASE.md));
  no on-screen frame-cost overlay was confirmed [UNVERIFIED].
- **Online play.**
  - The server owns the true match state. The client predicts your own robot ahead of the server.
  - The bundle has a rollback setting with an 8 ms per-frame budget by default [inferred from the bundle; how full the rollback model is was not confirmed]. A URL setting `lag=rtt,jitter,loss` fakes a bad network for testing.
  - An "Input delay" setting trades delay for less work per frame on slow computers.
  - Sources: live bundle and Display settings; [CD #1](https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544/1), [#4](https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544/4).

### 2.8 AprilTags, odometry, and positioning

**Odometry (TS engine, live bundle).** This is ordinary forward kinematics:

1. Robot velocity is the **average** of the module velocity vectors (each one is wheel speed times the wheel's direction).
2. Turn rate is a **least-squares** fit over the modules: `ω = Σ(x_i·vy_i − y_i·vx_i) / Σ(x_i² + y_i²)`.
3. The result is rotated into the field frame using the true heading (a perfect gyro).
4. Position is updated with a simple Euler step: `p += v·dt`.

The module speeds come from the simulated wheel speeds, which include slip. So **odometry drifts when wheels slip or get
pushed**, as it would on a real robot.

**Limelight model (TS engine, live bundle; used when a spec has `limelight`).** Each tag is a square of side `tagSide`. On every read:

1. It throws out tags facing too far away from the camera. A tag counts only if the angle between its normal and the line to
   the camera is under about 70° (the constant is cos 70° ≈ 0.342).
2. It projects all 4 tag corners through a **pinhole camera**:
   `u = f·(p·right)/(p·fwd) + W/2` and `v = −f·(p·up)/(p·fwd) + H/2`. The camera has a pitch angle. A tag is used only if all
   four corners land inside the image.
3. It measures the tag's size in pixels as the average height of its two vertical edges, and drops tags smaller than `minPixels`.
4. It **casts a ray to each corner** and drops the tag if anything (field or robot) is in the way.
5. It keeps the **biggest tag in the image**. It turns pixel size into distance with a pixels-to-inches table, interpolated
   piece by piece. This copies how many teams estimate distance from tag size.
6. It computes the bearing from the camera to the tag and the heading the robot already knows. Then
   `pose = tag − d·(cos θ, sin θ)`, with the camera offset removed.
7. It returns `{seen, id, pixels, pose, count}`.

What it leaves out: I saw no latency, pixel noise, or blending of this pose with odometry (no Kalman filter) **[inferred]**.
The mod authors say Limelight and odometry auto-aim are not simulated in their bots
([README](https://github.com/vrobot-2/nix-10989-rebuilt-sim)).

**Built-in error modes (live bundle, a "troll" class).** It draws, from a seed:

- a chance of a **battery death during auto**, and
- several **"tracking lost" spells**. Each spell has a random start, a length in seconds, and a position offset in meters.
  During a spell the robot's believed position is shifted by that offset.

Which robots and modes use this is **[UNVERIFIED]**.

**Rendered tags.** The tag images are drawn in code as 8×8 grids from a table of tag IDs (live bundle module "apriltags").
Each field tag also has a polycarbonate backing plate as a collider.

---

## 3. Most transferable ideas for Queen Bee (FTC, Java, Pedro, Kinetic sim)

These are additions to `notes-kinetic.md` §14 (the sim plan) and to the shooting notes (`notes-practice-shooting.md`). They do not repeat what those notes already cover.

1. **Current limits by clamping duty, solved with algebra.** Use the stator band and the supply-current quadratic from 2.1
   in the sim's motor IO, so supply current is right at every duty and speed. FTC motors (REV hub with goBILDA motors) have
   no CTRE-style limits. Even so, the same `R`, `kV`, `kT` model gives battery current and voltage sag. Queen Bee motor
   constants need to be measured or taken from the datasheet **[UNVERIFIED for goBILDA]**.
2. **A battery model with internal resistance, presets, a filter, and brownout rules.** Copy the structure: open-circuit
   voltage that drops with amp-hours used, a 20 ms filter on current, and brownout start and stop thresholds with a hold
   time. Use FTC values instead, such as a 12 V NiMH pack and the REV hub's brownout behavior **[UNVERIFIED: measure]**. Feed
   the sim voltage into Kinetic's mechanism battery compensation so the sim exercises it.
3. **Energy-based flywheel dip per ball.** In the sim, remove `½mv² + ½Iω²` divided by an efficiency from the flywheel at
   each shot. The robot code's at-speed gate and recovery logic then get tested against a real-looking dip. The shooting
   notes measure the dip; this makes the sim produce one from physics.
4. **A grip factor that depends on how hard the ball is squeezed, plus per-ball mass, diameter, and hardness.** Draw them from
   a seed. This is the "independent noise" that §14 item 3 asks for, built in a way that can be checked: fit `k_soft`,
   `k_hard`, `c_nom`, and `c_scale` from slow-motion video.
5. **Inverse Magnus for foam balls.** FRS's `Cl(S, Re)` curve, with its negative dip near the critical spin, is a working
   example of the effect the shooting notes warn about. Use it as a starting shape and fit it to Queen Bee's ball.
6. **An aim controller with line-of-sight-rate feedforward.** The command is
   `ω = clamp(ψ̇_LOS + Kp·err + Kd·(ψ̇_LOS − ω))`, with `ψ̇_LOS = (dy·vx − dx·vy)/d²`. For a turret, subtract the robot's
   own turn rate as well. It is small, testable, and matches the turret feedforward in the shooting notes.
7. **Wheel contact with a friction circle and the motor solved inside the friction loop.** This is overkill for a first
   version. But the idea that matters is: **sim odometry must come from slipping wheels, not from the true pose.** For
   Pinpoint, simulate the two dead wheels following the chassis, with scrub and lift noise, so that pose fusion is actually
   tested.
   - Mecanum note: roller friction differs by direction. A friction circle per roller contact is not enough
     **[inferred]**. Start with a traction limit plus a slip-noise model.
8. **A Limelight sim with occlusion, a facing-angle cutoff, and a minimum pixel size.** Kinetic's sim already has a pinhole
   model. Add per-corner raycasts against robots and field elements, the about-70° facing cutoff, and a `minPixels` gate.
   Also add what FRS lacks: latency, pixel noise, and multi-tag solving.
9. **Fault injection from a seed.** Copy FRS's "troll" spells (tracking-lost offsets, battery death) and the
   brownout / beaching / intake-hit options. Fault scenarios are where pose fusion and the shot confidence gate are most at risk.
10. **Determinism as a test feature.** Use fixed 60 Hz ticks with 4 substeps (240 Hz), a seeded hash RNG keyed by
    (seed, robot, event count), an input log, and a **state hash every 60 ticks**. Then JUnit can prove a match replays
    exactly, at 1× and at maximum speed. This fits §14 item 4.
11. **Loop-time telemetry like FRS's.** Count loops slower than set budgets (for example 17/33/100 ms), catch-up ticks, and
    the worst loops per subsystem. The sim's match clock must come from ticks; FRS shipped the wall-clock bug in 2.7.
12. **One robot spec for the sim, the stats, and the 3D model.** FRS works out its picker stats (speed, acceleration,
    push = the smaller of the motor limit and traction, fire rate, capacity) from the same spec the physics uses. Kinetic
    could show Queen Bee's computed push and acceleration numbers from the CAD-generated config. The FRS Mods axle-placement
    bug shows what goes wrong when the drawn model and the physics model drift apart.
13. **A material table for friction and restitution, with the square-root trick.** Rapier's "multiply" rule can give exact
    per-pair values. This matters if Queen Bee's sim uses Rapier, or any engine that combines materials by multiplying.

## 4. Gaps and open questions

- The Rust/WASM engine's internals cannot be read directly. That it matches the TypeScript engine is **[inferred]**.
- Where battery current is added up, and whether `speedShare` scales mechanism profiles, is **[inferred]**.
- How auto paths are made, and whether any velocity, acceleration, or jerk optimization exists, is **[UNVERIFIED]**. None was found.
- Real-world accuracy: the authors call some parameters "measured" (intake rates, ball rolling from video). The community says
  pieces are sucked into intakes too easily. There is no published comparison against real data.

## Sources

- FRS Simulator (live): https://frsim.com, https://rebuilt.frsim.com (v60.11, build `f5adab6`, read 2026-12-11; bundle modules under `/_next/static/chunks/`, whose names change every build)
- Launch thread: https://www.chiefdelphi.com/t/a-new-age-of-frc-sims-introducing-first-robotics-sim-unofficial/524544
- WCP sponsorship post: https://www.chiefdelphi.com/t/wcp-2026-27-product-release-updates/523601/133
- Simulator comparison thread: https://www.chiefdelphi.com/t/for-you-which-is-the-best-simulator/526300
- How to get a robot into FRSim: https://www.chiefdelphi.com/t/how-to-get-your-robot-into-frsim/526625
- FRS Mods repo: https://github.com/vrobot-2/nix-10989-rebuilt-sim (`docs/KNOWLEDGE-BASE.md`, `docs/GAME-INTERNALS.md`, `NOTES.md`, `mods/robot-overrides*.json`, `mods/mechanisms.json`, `mods/phoenix-facts.md`)
- FRS Mods site: https://frsmods.team10989.org/
- Other candidates: https://sourceforge.net/projects/frcsimulator/, https://petermitrano.github.io/WPILib_Developers_Guide/tutorials/FRCSim/intro_to_frcsim.html, https://github.com/FRUK-Simulator/Simulator
