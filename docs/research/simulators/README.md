# Simulator research: start here

This folder answers one question: how do FIRST simulator apps (FRS Simulator, xRC Simulator, frc2026sim, frc4206,
MoSim, AdvantageScope, and others) do real physics, 3D robot CAD, mechanism poses and motion, trajectories, motion
optimization (velocity, acceleration, jerk), PID tuning, current and current limits, loop time and slowdowns, and
AprilTag alignment and odometry? It was written for Queen Bee's desktop match sim (real Java robot code, Pedro
Pathing, the shot solver, pose fusion) and for Kinetic (the dashboard and its simulator).

**Read [SIMULATORS.md](SIMULATORS.md) first.** It is the one report: a short answer, one section per topic, a
tool-by-tool table, takeaways for Queen Bee and for Kinetic, and sources. The other files hold the detail and every
code link.

## Files in this folder

| File | What it covers |
|---|---|
| [SIMULATORS.md](SIMULATORS.md) | **The report.** Short answer, nine topic sections, tool table, Queen Bee takeaways, Kinetic takeaways, sources |
| [README.md](README.md) | This file: the file list, where each topic lives per tool, top findings, open questions, measurements |
| [topic-physics.md](topic-physics.md) | Physics models: engines, solvers, DC motors, drivetrains, mechanisms, game pieces (including FuelSim), integrators, step sizes |
| [topic-cad-3d.md](topic-cad-3d.md) | 3D robot CAD rendering and mechanism poses: tessellation, decimation, joint math, pose data, rendering cost |
| [topic-motion.md](topic-motion.md) | Trajectory calculation and motion optimization: path shapes, time parameterization, Choreo and Sleipnir, 1-D profiles, jerk, followers |
| [topic-control.md](topic-control.md) | PID tuning and optimization: feedforward, SysId, LQR, SIMC, the bias estimator, auto-tuning, sim-to-robot carry-over |
| [topic-electrical.md](topic-electrical.md) | Current, current limits, batteries, brownout, fuses, FTC sag numbers |
| [topic-timing.md](topic-timing.md) | Loop time and slowdowns: overrun rules, Control Hub link costs, I2C, GC, replay determinism, sim clocks |
| [topic-vision-odom.md](topic-vision-odom.md) | AprilTag alignment, odometry, and positioning: odometry models, estimators, PnP, trust models, distance sensors, scoring an estimator |
| [tool-frs.md](tool-frs.md) | FRS Simulator (FRSim) |
| [tool-xrc.md](tool-xrc.md) | xRC Simulator |
| [tool-frc2026sim.md](tool-frc2026sim.md) | frc2026sim, plus a short table of other 2026 REBUILT sims |
| [tool-frc4206.md](tool-frc4206.md) | frc4206.com ("FRC Sim"), a browser "paste a repo, drive it" FRC sim built around Team 4206's code; Appendix A keeps the notes on 4206's robot code |
| [tool-mosim.md](tool-mosim.md) | MoSim (MoSimulator) |
| [tool-advantagescope.md](tool-advantagescope.md) | AdvantageScope and AdvantageKit |
| [tool-wpilib-maple.md](tool-wpilib-maple.md) | WPILib simulation and maple-sim |
| [tool-vendor-sim.md](tool-vendor-sim.md) | Phoenix 6 sim, REV SparkSim, PhotonVision sim, Limelight formats, SysId |
| [tool-path-tools.md](tool-path-tools.md) | Choreo and Sleipnir, PathPlanner, WPILib trajectory, Road Runner, Pedro Pathing, MeepMeep, FTC Dashboard, Panels |
| [tool-ftc-sims.md](tool-ftc-sims.md) | virtual_robot, vr_physics, FTCSim, VRS, the Webots bridge, Synthesis, VEX sims, MuJoCo, Isaac Sim |

How to read the detail files:

- **Tool files** (`tool-*.md`) each cover one tool or family, topic by topic, with source links.
- **Topic files** (`topic-*.md`) each cover one topic across all tools, with the math, a comparison, and
  recommendations for (a) the Queen Bee sim and (b) Kinetic.
- Tags used everywhere: [UNVERIFIED] means not confirmed in a source; [inferred] means a reasoned guess from what was
  read; [calc] and [ANALYSIS] mean my own math or judgment, not a source.
- Nothing was cloned, downloaded, or run. Source code was read on github.com and raw.githubusercontent.com, and
  frc4206.com's browser scripts were read as the site serves them.
- These files add to `code/docs/design/notes-kinetic.md` and `notes-practice-shooting.md` and do not repeat them.

---

## 1. What each named tool is, and how sure

| Name in the request | What it most likely is | Confidence | File |
|---|---|---|---|
| FRS Simulator | FRSim, "First Robotics Simulator (Unofficial)": a free browser FRC driving game (Next.js, three.js, a Rust-to-WebAssembly physics engine with a Rapier fallback), presented by WCP Canada | High, about 90% | [tool-frs.md](tool-frs.md) section 1 |
| xRC Simulator | xrcsimulator.org: a closed-source Unity driving game for FRC, FTC, and VEX; already has BIOBUZZ (v21.0a) | Very high | [tool-xrc.md](tool-xrc.md) section 2 |
| frc2026sim | frc2026sim.com: a closed-source browser match and strategy sim for 2026 REBUILT ("rates and roles", 20 Hz flow model) | High, about 90% | [tool-frc2026sim.md](tool-frc2026sim.md) 1.1 |
| frc4206 | frc4206.com ("FRC Sim"): a free, proprietary browser app that parses a public WPILib GitHub repo and puts the robot on a three.js field to drive, replay PathPlanner autos, and dress with CAD (STEP included); an optional "Build & run" mode runs the real code in a server sandbox over the HALSim WebSocket. Kinematic physics only. Built around Team 4206's code; the team link is [UNVERIFIED] | Very high (resolved by the user's link, 2026-12-12) | [tool-frc4206.md](tool-frc4206.md) sections 1 and 2 |
| MoSim | MoSimulator (mosimulator.com): a Unity FRC driving game with real teams' robots; FTC motors in its catalog | High, about 95% | [tool-mosim.md](tool-mosim.md) 1.1 |
| AdvantageScope | Team 6328's log viewer and 3D field and robot view (Electron, three.js), plus AdvantageKit | Very high | [tool-advantagescope.md](tool-advantagescope.md) section 1 |
| "and others": WPILib sim, maple-sim | WPILib plants and integrators; maple-sim's dyn4j rigid-body world | High | [tool-wpilib-maple.md](tool-wpilib-maple.md) |
| "and others": vendor and vision sims | Phoenix 6 sim, REV `SparkSim`, PhotonVision sim, Limelight formats, SysId | High | [tool-vendor-sim.md](tool-vendor-sim.md) |
| "and others": path tools and FTC dashboards | Choreo and Sleipnir, PathPlanner, WPILib trajectory, Road Runner, Pedro Pathing, MeepMeep, FTC Dashboard, Panels | High | [tool-path-tools.md](tool-path-tools.md) |
| "and others": FTC and research sims | virtual_robot, vr_physics, FTCSim, VRS, the Webots bridge, Synthesis, VEX sims, MuJoCo, Isaac Sim | Varies by row | [tool-ftc-sims.md](tool-ftc-sims.md) section 2 |
| "and others": FuelSim | Open Java ball physics for 2026 REBUILT (Team 5000 original; an expanded rewrite in Team 5572's repo) | High | [topic-physics.md](topic-physics.md) 7.5 |
| "and others": other REBUILT sims | XploreSim, Team 488 RobotSim, frc-3d-sim, rebuilt-sim-2026, frc-digital-twin (README-level only) | High that they exist; details [UNVERIFIED] | [tool-frc2026sim.md](tool-frc2026sim.md) 1.2b |

---

## 2. Topic by tool: where to look

Each cell names the section to read. "—" means the tool does not do it (the tool file says so).

| Topic | Cross-tool file | FRS | xRC | frc2026sim | frc4206 | MoSim | AdvantageScope | WPILib, maple-sim | Vendor sims | Path tools | FTC sims |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Physics models | [topic-physics.md](topic-physics.md) | 2.1 | 3 | 2.1 | 4.1 | 2, 4, 6 | 3 | 2.1 to 2.3 | 2 | 2 | 3 |
| 3D CAD renderings | [topic-cad-3d.md](topic-cad-3d.md) | 2.2 | 4 | 2.2 | 4.2 | 7.2 | 4 | 2.4 | 3 | 3 | 4 |
| Mechanism poses and motion | [topic-cad-3d.md](topic-cad-3d.md) 4 and 5 | 2.2 | 4 | — | 4.3 | 7.1 | 5 | 2.4 | 3, 4.1 | 3 | 4 |
| Trajectory calculation | [topic-motion.md](topic-motion.md) | 2.3 | 5 | 2.3 | 4.4 | 5 | 6 | 2.5 | 4.1 | 2, 4 | 5 |
| Motion optimization (v, a, jerk) | [topic-motion.md](topic-motion.md) 3 to 5 | 2.3 | 5 | 2.3 | 4.5 | 3.3 | 6 | 2.5 | 4.1 | 4 | 5 |
| PID tuning and optimization | [topic-control.md](topic-control.md) | 2.4 | 5 | 2.4 | 4.6 | 5.1 | 7 | 2.6 | 6.2 to 6.4 | 5 | 6 |
| Current and current limits | [topic-electrical.md](topic-electrical.md) | 2.6 | 6 | 2.5 | 4.7 | 3 | 8 | 2.7 | 6.1 | 6 | 7 |
| Loop time and slowdowns | [topic-timing.md](topic-timing.md) | 2.7 | 7 | 2.6 | 4.8 | 2.3 | 9 | 2.8 | 4.2, 4.3 | 7 | 8 |
| AprilTags, odometry, positioning | [topic-vision-odom.md](topic-vision-odom.md) | 2.8 | 8 | 2.7 | 4.9 | 8 | 10 | 2.9 | 5 | 8 | 9 |
| Logs, replay, dashboards | [topic-timing.md](topic-timing.md) 6 | — | — | — | — | — | 11 | 2.10 | 4.4 | 9, 9.1 | — |

---

## 3. Top cross-tool findings

1. **No good FIRST sim uses one physics engine for everything.** A rigid-body engine (PhysX, Rapier, dyn4j) handles
   contact; small hand-written models handle the motor curve, the wheel traction cap, the roller pinch, and ball
   flight (topic-physics 1).
2. **The motor model is the same straight line everywhere it is done well:** I = (V − ω/Kv)/R, τ = Kt·I. Measured kS,
   kV, kA beat datasheet constants because they include gearbox loss and reflected inertia (topic-physics 4).
3. **Almost no simulator tests localization honestly.** Only PhotonVision's camera sim (noise on the tag corners, then
   a real PnP solve), maple-sim (wheel slip, gyro noise), and FRS (slip-driven odometry drift) make sensors wrong in
   realistic ways (topic-vision-odom 0 and 7).
4. **Delay, not inertia, sets the feedback gain.** Velocity filters on smart controllers add 80 to 110 ms; FTC hub
   velocity adds its own window. LQR with latency compensation or SIMC from a step test gives sane gains
   (topic-control 3.1 and 6).
5. **On an FTC Control Hub, loop time is serial-link waiting, not Java.** Count Lynx commands per loop and model each
   one's cost from measurements (topic-timing 0 and 3.6).
6. **Drive the match clock from sim steps, never the wall clock** (FRS's and Unity's slow-motion and catch-up bugs,
   topic-physics 3.4 and topic-timing 7).
7. **FTC battery sag is much worse than FRC's.** A NiMH pack plus wiring is roughly 0.05 to 0.2 ohm, so a hard push
   plus a flywheel spin-up lands near the hubs' 8 V minimum (topic-electrical 6).

## 4. Top recommendations

**(a) Queen Bee's desktop match sim** (details in each topic file's recommendation section):

1. A fixed 2 ms `SimWorld` in plain Java: dyn4j for 2D contact (chassis, walls, robots, floor balls); hand-written
   motor, wheel, mechanism, flight, and bounce models (topic-physics 11).
2. Per-wheel traction cap μ·N_i along the mecanum roller axis, with MoSim's one-step implicit tire solve so slip is
   stable (topic-physics 5).
3. A "true pose" separate from what the Pinpoint, IMU, Limelight, and wall sensors report; Limelight error made by
   noising tag corners and re-solving (topic-vision-odom 9a).
4. A Rint battery with a measured resistance, and brownout that arises from load at 7 V (topic-electrical 9).
5. A measured hub cost table (per command, per I2C byte) that charges loop time to the sim clock (topic-timing 11.1).
6. Ball flight as RK4 with drag and Magnus (notes-practice-shooting); floor balls and bounce checked against FuelSim's
   open Java code (topic-physics 7.5).
7. Known-answer tests: free speed, stall force, spin-up time, energy never rising with no input, ball conservation,
   same seed gives the same state hash (topic-physics 11 item 8).

**(b) Kinetic** (all generic, any team):

1. Gap G1, a public desktop host, so a team's own JVM sim can drive Kinetic's Field, graphs, and Replay; until then,
   one WPILOG per sim run (notes-kinetic 20, topic-timing 11.2).
2. Make "Sim/Loop delay ms" act on the plant, and accept a hub cost table as a sim input (topic-timing 11.2).
3. Re-default the sim battery resistance from 0.03 ohm to a measured value, and make brownout emergent
   (topic-electrical 10).
4. Sim camera fidelity level 2 (corner noise plus a real solve), uncertainty ellipses, a Mahalanobis gate option
   (topic-vision-odom 9b).
5. Component parents for 3D mechanisms, so a turret can ride a lift (topic-cad-3d 9).
6. Panels-length API calls for Pedro users (draw the follower, plot a value, expose a live variable)
   (tool-path-tools 9.1).
7. A small published plant kit (motor, battery, flywheel, lift) for team sims, gap G15 (topic-physics 12,
   topic-electrical 10).

---

## 5. Open questions for the user

1. Should the sim's WPILOG files also target AdvantageScope (meters, its 3D field), or Kinetic only? (Already open in
   notes-kinetic 22.)
2. Is a Meta Quest (QuestNav) or any other coprocessor even worth checking against the BIOBUZZ robot rules? FTC
   legality was not checked (topic-vision-odom 4.8).

"What is frc4206?" is settled: the user's link (2026-12-12) points to frc4206.com, now covered in tool-frc4206.md and
folded into SIMULATORS.md.

## 6. Measurements to take (they feed the sim)

| What | How | Where it is described |
|---|---|---|
| kS, kV, kA for drive, lift, flywheel, turret | Quasistatic ramp and step tests | topic-physics 13, topic-control 6 |
| Tile friction μ of the drive rollers, both directions | Tilt test and wall push | topic-physics 13 |
| Coast-down in FLOAT and BRAKE | Log Pinpoint speed at 100+ Hz | topic-physics 13 |
| Battery open-circuit voltage and internal resistance, per pack | Step load, log voltage and current | topic-electrical 9 and 11 |
| Ball restitution (floor, wall, HIVE) and rolling deceleration | 240 fps video | topic-physics 13 |
| Flywheel inertia at the 16:24 belt | Spin-down test | topic-control 10 |
| Turret servo speed curve and backlash | Bench sweep | topic-physics 13 |
| REV hub velocity window and quantum | Ramp at known speed | topic-control 10 |
| Hub command, I2C, telemetry, and GC costs | 1,000-loop timing harness | topic-timing 12 |
| Hub brownout threshold, hysteresis, and reset voltage | Bench supply sweep | topic-electrical 11 |
| Limelight 3A latency and pose noise vs distance | Fixed tags at known distances | topic-vision-odom 10 |

## 7. Unverified items, collected

Each file ends with its own list; these are the ones that matter most for the sim:

- REV hub BRAKE-mode behavior, brownout thresholds, and velocity filter (topic-physics 14, topic-electrical 11,
  topic-control 10).
- xRC's fixed step and drive model (closed source) (tool-xrc 10).
- FRS's netcode model (the bundle names WebTransport and rollback, but neither is confirmed) (tool-frs 1 and 2.7).
- Panels' graph sampling rate, capture file format, and whether capture works with no laptop (tool-path-tools 7 and 9).
- Who wrote the expanded FuelSim rewrite (Team 5962 per its header, Team 5000 per an older Javadoc snippet)
  (topic-physics 7.5).
- Pinpoint I2C read time and estimator details; Limelight 3A latency and stddev method (topic-vision-odom 10).
- No published Choreo or Sleipnir solve times (topic-motion 11).
- Older SysId versions' fit form (tool-vendor-sim 0).
- Details of the other REBUILT sims beyond their READMEs (tool-frc2026sim 1.2b).
- frc4206.com: its tie to Team 4206, its server-side parsing and Choreo handling, and whether CTRE Phoenix 6 devices
  show up over its HALSim WebSocket (tool-frc4206 1, 4.4, and 4.9).
