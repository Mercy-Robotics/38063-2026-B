# Queen Bee code architecture: the Kinetic-native proposal

Design proposal for the Queen Bee robot code (FTC team 38063, BIOBUZZ 2026-27, concept H). Written 2026-12-11. No code
yet. This is one of several competing architecture proposals; its angle is **Kinetic-native**: build on the
Kinetic-FTC-Template's shape and the public `com.kinetic` API as far as it goes (roles, mechanisms, tunables,
KineticAuto pieces, topics, Test Day, sim hooks), add only what Kinetic lacks, and keep the code clean enough to double
as the flagship Kinetic example for any team.

## 0. How to read this

- **Inputs.** The seven research notes beside this file (`notes-starterbot.md`, `notes-kinetic.md`, `notes-qb-data.md`,
  `notes-rules.md`, `notes-practice-shooting.md`, `notes-practice-autos.md`, `notes-user-frc.md`), the project's code
  decisions (home in `code/`, one CAD-generated config, Pedro follows while Kinetic plans, physics shot model, Mode 1
  and Mode 2 autos, TeleOp full auto-score with an auto-aim fallback, sim and test plan, public MIT repo), and a fresh
  read of the template, the Kinetic library on its trains, and the existing skeleton in `code/QueenBee`.
- **Kinetic answer files.** Kinetic's `INTEGRATION.md` and `ROADMAP.md` now exist in the Kinetic session's handoff
  folder, but neither has STATUS: FINAL in its first 10 lines, so neither was opened. Every Kinetic fact here comes
  from Kinetic's own source, docs, and Git history as read on 2026-12-11, and every Kinetic assumption carries
  **[VERIFY against INTEGRATION.md]**. Every choice of which Kinetic release a feature lands in carries
  **[VERIFY against ROADMAP.md]**. A later reconciliation step checks both.
- **Capability tags.** Every capability is tagged:
  - **INTEGRATE**: Kinetic has it (published v1.8.3, or in the pinned `item/tpl` copy). Queen Bee calls it directly.
  - **WAIT (release)**: Kinetic plans it for the named release. Queen Bee writes only a thin adapter, marked
    `// KINETIC-GAP Gn: remove when <release>`, and never a full copy.
  - **BUILD**: Kinetic does not plan it, or it is game-specific (BIOBUZZ shot physics, planner task values, the HIVE
    model). Queen Bee owns it, and says why.
- **Other marks.** [VERIFY] not measured or not checked yet. [est] an estimate. [TUNE] set on the robot or in the sim.
  [MEASURE] to be measured. "Hub" means the REV Control Hub.
- **Public repo.** This file will be public. It names repos, not local paths, and holds no field CAD, nothing derived
  from the official field CAD, and no email address.

---

## 1. The short version (main choices)

1. **Shape: the Kinetic-FTC-Template's `Robot`, one level deeper.** `Robot.create(hardwareMap)`, `Robot.Parts`
   (hardware, sim, or test fakes), `RobotState` filled in place, one `Superstructure` with named commands,
   `RobotConstants` with `@KineticTunable`, IO interfaces per mechanism published with `Kinetic.inputs`, and
   `Kinetic.loop()` last. Queen Bee changes one thing in the template's order: every read happens first, then every
   decision, then every write (section 4), so the shot solver and the superstructure act on this loop's sensors, not
   last loop's. That change goes back to Kinetic as a generic template request (G16).
2. **One thread touches hardware.** The OpMode thread does every read, decision, and write. Queen Bee adds only two
   helper threads: a Compute worker (planner, pathfinder, shot surface rebuild; math only) and a Log writer (SD-card
   file only). Targets on the hub: loop p50 16 ms, p95 24 ms, never over 40 ms in a match [est, MEASURE]. Hardware
   transactions, not math, are the budget: Queen Bee counts them and caches every write.
3. **The CAD-fed config feeds Kinetic too.** One generator writes `RobotGeometry.java` (CAD facts, `static final`), the
   ports table and robot configuration XML, and the robot block of `kinetic.project.json` (size, track width,
   wheelbase, footprint, provenance `estimated` until CAD approval). Hand-tuned values live in `RobotConstants` as
   Kinetic tunables. A test checks that Kinetic's robot model and POIs agree with the generated config once Robot 3D
   lands.
4. **Mechanisms are `KineticMechanismControl` everywhere it fits:** turret (TURRET, CR-servo output, encoder through a
   drive motor's port), shooter (FLYWHEEL, group `Shooter`), lift (LIFT), intake and indexer rollers (ROLLER), and the
   servo positions types for hood, visor, gate, and shovel. Queen Bee wraps them with its own safety: hand zero,
   clearance map, hard-stop tapers, G407 limits.
5. **Shot physics is Queen Bee's (BUILD), and its outputs are Kinetic topics.** A precomputed shot surface plus a
   per-loop vector solve for shooting on the move and one RK4 check per loop, about 0.6 ms on the hub [est]. Results go
   to `Shot/*` topics, a 2D track now, and the 3D view through a requested shot-prediction role (G2) when Robot 3D
   ships.
6. **Fusion is Queen Bee's (BUILD), with Kinetic's estimator as a cross-check (INTEGRATE).** Pinpoint odometry is the
   backbone and is written once at PLAY; a 3-state Kalman correction takes turret-aware Limelight fixes against a
   tipping-HIVE tag model, four gated wall sensors, and wall contacts. `KineticPoseEstimator` runs in SHADOW on the same
   Limelight poses. Pedro reads the fused pose through a Queen Bee localizer.
7. **Autos run on Kinetic's command library; Pedro drives.** Mode 1 (adaptive planner, BUILD) and Mode 2 (ported
   StarterBot routes as `.kauto` and `.kpath` files from the Auto Builder, INTEGRATE) both become `KineticCommand`
   trees made of Queen Bee named commands plus one Queen Bee `PedroFollowCommand` that turns a `KineticPath` into a
   Pedro path chain (WAIT on G3). Plans come from `KineticPathfinder`, checked with `KineticTrajectoryGenerator` and
   `KineticCollision`. The plan shows with `Kinetic.route(...).nominal()`. Auto and alliance are picked from the
   gamepad in INIT, because Kinetic choosers return defaults in competition mode (bug B1).
8. **TeleOp keeps the StarterBot layout from one bindings table.** Three modes: AUTO_SCORE (preferred; the robot fires
   by itself when the confidence gate passes), AIM_ASSIST (auto-aim, the driver fires), and MANUAL. The same table
   makes the TeleOp mapping, the `Kinetic.controls` labels, the booklet page, and a test.
9. **The desktop match sim runs the real `Robot` (BUILD; live view WAITS on G1).** Sim IOs behind every IO interface,
   a measured-field BIOBUZZ game model, a shared flight model with its own noise, a seed, and `KineticCommands.setClock`.
   It writes WPILOG files that Kinetic's Open file and Replay read today; live viewing waits for a public desktop host.
10. **The field-test app is a second small FTC project** that shares Queen Bee's pure logic and the Kinetic copy, runs
    robot-agnostic tests on the StarterBot (tag map per HIVE state, transaction timing, wall-sensor behavior, ball and
    HIVE timing), and is never Queen Bee match code.

The biggest risks (section 23): Pedro on the desktop JVM, loop time with 13 or more transactions in a busy loop, a
fused pose that depends on HIVE tags that move when a HIVE tips, the unreleased Kinetic copy in a public repo, and
features that wait on Kinetic releases.

---

## 2. Capability map: INTEGRATE, WAIT, or BUILD

Release names follow the Kinetic session's order (v1.8.3 shipped; 1.9.0 next: vision fusion merged, pre-match
self-check and Test Day diagnostics, Robot 3D; 1.10.0: template and drive tuning, practice match and Auto Builder
additions; 2.0.0 SystemCore). Every release assignment below is **[VERIFY against ROADMAP.md]**; every API statement is
**[VERIFY against INTEGRATION.md]**.

| Capability | Tag | What Queen Bee does |
|---|---|---|
| Topics, roles, groups, units, `Kinetic.loop()` timing | INTEGRATE | All telemetry through `Kinetic.topic(...)` handles made once; names from one `Topics` table. |
| `@KineticTunable` constants, Write to code, `liveTuning` lock | INTEGRATE | `RobotConstants` holds every TUNE value; geometry and gearing `whileRunning = false`; generated CAD values `static final`. |
| `Kinetic.inputs` and `@KineticInput` | INTEGRATE (pinned `item/tpl`; ships in 1.10.0) | Every IO inputs class is published with it. Replay of inputs is Queen Bee's (below). |
| `KineticMechanismControl`, `KineticMechanismView`, Mechanisms page tests | INTEGRATE | Turret, shooter, lift, rollers; drawings of lift, turret, hood, shovel. |
| CR-servo turret with an encoder on another device's port on the Mechanisms page | WAIT (G7, release [VERIFY against ROADMAP.md]) | Thin adapter: a Queen Bee turret tuning OpMode that drives the same `KineticMechanismControl` and records with Kinetic's graphs. |
| Indexer mechanism type | WAIT (G8, low priority) | Roller plus servo positions until then. |
| `Kinetic.vision` by hand | INTEGRATE | Filled from Queen Bee's turret-aware Limelight solve. |
| Limelight and AprilTag fusion (`KineticPoseEstimator`) | INTEGRATE (pinned; merged for 1.9.0) | SHADOW cross-check only; Queen Bee's fusion is the authority. |
| Moving (turret-mounted) camera pose | WAIT (G5) | Queen Bee computes the camera pose per frame itself. |
| Fused pose with a role | WAIT (G9) | A plain pose topic `Field/Fused` meanwhile. |
| Range sensors on the Field widget | WAIT (G10) | Number topics plus a 5 Hz `Kinetic.field` ray drawing. |
| Wall-sensor fusion, contact anchors, HIVE tag model | BUILD | Game- and robot-specific; Kinetic's estimator handles vision only. |
| `KineticPathfinder`, `KineticTrajectoryGenerator`, `KineticCollision`, keep-outs, `KineticProject` | INTEGRATE | All path planning and checking. Keep-outs from measured field numbers in `kinetic.project.json`. |
| `KineticCommands`, `KineticNamedCommands`, `KineticAuto.start(command)` | INTEGRATE | The command language for Mode 1 tasks and Mode 2 routes. |
| `.kauto` and `.kpath` files from the Auto Builder | INTEGRATE | Mode 2 routes are authored and viewed in the Auto Builder. |
| KineticAuto following with a team's own follower (Pedro) | WAIT (G3, plus G17 and G18) | Thin adapter `PedroFollowCommand` and a `.kauto` tree walker. |
| Competition-safe auto and alliance choice | WAIT (G13, fixes B1) | Queen Bee's gamepad picker in INIT (it stays useful even after G13). |
| Planner candidates view | WAIT (G12) | `Auto/Candidates` text and `Auto/CandidateScores` numbers. |
| Adaptive planner and its task values | BUILD | Game-specific (tip model, BIOBUZZ scoring). |
| `Kinetic.route(...).nominal()`, `routeStep`, `targetPose` | INTEGRATE | Plan preview in INIT and live step display. |
| Game-count roles, BIOBUZZ pack, Practice Match clock | INTEGRATE | `heldCount` per element, `launchCount`, `scoreCount`. |
| Practice match scoring, expansion-envelope check, match tools | WAIT (1.10.0) | Queen Bee keeps its own R105 expansion interlock in code (a safety rule, BUILD); the display waits. |
| Pre-match self-check | WAIT (1.9.0) | Thin adapter: Robot Check publishes pass and fail flags for an Indicator grid. |
| Test Day checklists | INTEGRATE | Robot Check and the pre-match checklist written once in Test Day Markdown. |
| Device tester and wiring hints (Test Day diagnostics) | WAIT (1.9.0) | Keep the skeleton's port check OpMode small; retire it after 1.9.0. |
| Drive Tuning with a Pedro 3 follower | INTEGRATE (main; more in 1.10.0) | Pedro constants tuned there; CAD seeds, the tuner wins. |
| Shot session, Flywheel tuner | INTEGRATE | Make-rate tests and flywheel tuning; piece type in the note until G6. |
| Two game pieces in shooter tools | WAIT (G6) | Piece type in notes; two check tables. |
| Physics shot model and moving-shot solver | BUILD | Game-specific (ball sizes, HIVE cell geometry); Kinetic's app estimate is deliberately simple. |
| Robot 3D: robot model, components, POIs, 3D Field | WAIT (1.9.0) | Read offsets from `RobotGeometry` through a `RobotPoints` facade; switch to `KineticRobot.poi` later with a match test. |
| Robot-published 3D shot prediction | WAIT (G2, release [VERIFY against ROADMAP.md]) | 2D `Shot/Track`, landing circle, `Shot/*` numbers, and a 3D point array in the logs. |
| Recordings, Replay, WPILOG export and import | INTEGRATE | Post-practice review; sim runs open with Open file. |
| On-robot input log in competition mode | BUILD now; WAIT if Kinetic adopts G11 | Small WPILOG writer to the SD card. |
| Deterministic input replay | BUILD (request filed as a generic idea) | JUnit harness replays logged inputs through the same code. |
| Desktop host so a team's sim shows live in the app | WAIT (G1) | WPILOG files from the sim until then. |
| Simulator physics plants as a public kit | WAIT (G15, new) | Queen Bee writes small plants of its own meanwhile. |
| Desktop match sim with the BIOBUZZ game model | BUILD | Game-specific; nothing in Kinetic plans to run team code against a game model. |
| Competition mode (R704) | INTEGRATE | Parity test and a `MATCH_LOCK` constant. |
| `kinetic.gradle` build info and source zip | INTEGRATE | Copied from the template. |
| Controls labels and printed sheet | INTEGRATE | Built from the one bindings table. |
| Lights | BUILD (template pattern) | Template's `Leds` priority idea, Queen Bee signals. |

---

## 3. Repository and package layout

### 3.1 The repository (`code/`, public `38063-2026-B-Queen-Bee`, MIT)

```
code/
  README.md                 start-here table, status line, how to build, how to run the sim
  LICENSE                   MIT (Queen Bee code); Kinetic's own license kept beside its copy
  .github/workflows/ci.yml  build, tests, generator check, public-repo guards
  data/
    queen-bee.json          generated from the CAD (value, unit, source, hash, status) - committed
    measured.json           what the team measured on the robot (wins over CAD)
  tools/
    qbdata/extract.py       LOCAL ONLY: reads the CAD and proposal files, writes data/queen-bee.json
    qbdata/emit.py          reads only the JSON, writes the generated Java, ports.md, config XML, Kinetic robot block
    guards/                 public-repo checks (no field CAD, no derived field models, no email)
  docs/
    design/                 these notes and proposals
    TUNING.md               symptom table, order of tuning
    ROBOT-CHECK.md          guided Robot Check in Kinetic Test Day format (also run on the Driver Station)
    PRE-MATCH.md            numbered checklist, Test Day format
    procedures/             ball measurements, slow-motion shot video, bounce and squish, field tests
    booklet/                generated drive team booklet
  QueenBee/                 the FTC SDK project (the existing skeleton folder, rebuilt)
    TeamCode/
      kinetic.gradle        from the template: build.json and source.zip into the APK
      src/main/java/com/kinetic/**          pinned Kinetic copy, never edited, KINETIC_VERSION.md beside it
      src/main/java/org/firstinspires/ftc/teamcode/**   Queen Bee (3.2)
      src/main/assets/kinetic/              kinetic.project.json, paths/*.kpath, autos/*.kauto, robot/ (after 1.9.0)
      src/main/assets/queenbee/             shot-surface.bin, leg-times.bin (built on the desktop, hash-stamped)
      src/test/java/**                      unit tests, budgets, replay, the match sim (section 17)
  FieldTest/                the test-only FTC project for the StarterBot (section 18)
```

### 3.2 Packages (root `org.firstinspires.ftc.teamcode`, the same root as the template)

Queen Bee uses the template's root package and top-level class names, so a team reading Kinetic's docs and the
template finds the same names here. The skeleton's `teamcode.queenbee` level is dropped; its pure-logic classes move
into the packages below (section 24).

| Package | Holds | May import |
|---|---|---|
| (root) | `Robot`, `RobotState`, `RobotConstants` (tunables), `Superstructure` | everything below |
| `config` | `Bindings` (the one controls table), `Topics` (the one topic-name table), `generated/RobotGeometry`, `generated/Ports` | plain Java only |
| `io` | One interface plus one `Inputs` class per device group: `DriveIO`, `OdometryIO`, `ImuIO`, `TurretIO`, `ShooterIO`, `HoodIO`, `LiftIO`, `IntakeIO`, `IndexerIO`, `ShovelIO`, `WallRangeIO`, `LimelightIO`, `WebcamIO`, `LedIO`, `HubIO` | plain Java, `com.kinetic` annotations |
| `hardware` | `HardwareParts` (builds real IOs), `CachedMotor`, `CachedServo`, `CachedCrServo` (write deadbands), `HubBulk`, `PacedI2c`, the Pedro localizer and drivetrain bridges | FTC SDK, Pedro |
| `subsystems` | `drive/MecanumDrive`, `localization/Fusion`, `vision/Limelight` and `vision/Webcam`, `mechanisms/Turret`, `Shooter`, `Hood`, `Lift`, `Intake`, `Indexer`, `Shovel`, `Leds` | `io`, `logic`, `com.kinetic` |
| `logic` | Pure math and rules, no SDK, no Pedro: `geometry`, `field` (measured field model, HIVE model, tag model), `game` (match clock, rule gates, tip and score models), `shot` (physics, surface, solver, confidence), `fusion` (Kalman correction, gates, wall ray model), `auto` (planner, tasks, leg-time table, route validator), `clearance` (CAD clearance map), `drive` (acceleration caps, dock controller), `indexer`, `sensing` (median, hysteresis, color classifier) | plain Java, `com.kinetic` math only |
| `auto` | Command layer: `QbCommands` (named commands), `PedroFollowCommand`, `KautoWalker`, `AutoRunner`, `AutoPicker` (INIT gamepad picker) | `logic`, `subsystems`, `com.kinetic.auto`, Pedro (through `hardware` interfaces) |
| `kinetic` | `KineticSetup` (once at app start), `gaps/` (every thin adapter, each tagged `KINETIC-GAP Gn`) | `com.kinetic` |
| `log` | `InputLog` (fixed-size records), `WpilogWriter`, `LogWriterThread` | plain Java (file I/O only in the writer) |
| `opmodes` | `QbTeleOp`, `QbAuto`, `RobotCheck`, `tuning/*` (turret, shovel, gate, shot calibration) | everything |

Rules enforced by a JUnit architecture test that scans the source: `logic`, `io`, and `config` never import
`com.qualcomm`, `org.firstinspires.ftc.robotcore`, or `com.pedropathing`; only `hardware` and `opmodes` touch the SDK;
nothing outside `kinetic/gaps` uses `com.kinetic.core` (internal); no file inside `com/kinetic` differs from the pinned
manifest.

---

## 4. The main loop and threads

### 4.1 The update order (one method, `Robot.update()`, tested)

| Phase | Step | Notes |
|---|---|---|
| Read | 1. `now = clock.nowS()` once | Every later step uses this one time. |
| | 2. `clearBulkCache()` on both hubs | MANUAL caching; the only place it happens. |
| | 3. Every IO's `updateInputs(inputs)` | Bulk reads (encoders, analog wall lasers, hood and shovel feedback, S2 beam, S3 laser), Pinpoint (every loop), paced I2C (front REV 2m every 3rd loop, hub IMU every 10th, S1 color every loop only while intaking), latest Limelight result (SDK poller, no wait), latest webcam blobs (only while collecting). |
| Decide | 4. Fusion: odometry plus corrections, then `RobotState.pose`, velocity, filtered acceleration | Pedro reads this pose in step 8. |
| | 5. Match and game state: phase, rule gates, HIVE model (which cell is up, mid-tip flag), FLOWER and ball models | |
| | 6. Requests: TeleOp bindings or the auto runner (`KineticAuto.update()` runs Queen Bee's command tree) | Commands only set requests and drive goals; they never write hardware. |
| | 7. Superstructure: state transitions, the shot solve (one per loop), fire gate, clearance clamps, mechanism goals | Section 8 and 9. |
| Write | 8. Drive: one owner per loop (driver, Pedro follower, dock controller, hold) with the acceleration cap | `follower.update()` here. |
| | 9. Mechanisms: each `KineticMechanismControl.update(...)` then cached writes | A write happens only when the value moved past its deadband. |
| | 10. Lights (only on a pattern change) | |
| Record | 11. `InputLog.record(loop)` into a preallocated ring | The writer thread saves it. |
| | 12. Publish: topics by schedule (pose and mechanisms every loop, shot 25 Hz, fusion detail and walls 10 Hz) and Driver Station text at 5 Hz | Competition mode makes Kinetic publishing nearly free. |
| | 13. `Kinetic.loop()` exactly once, last | Loop time on Kinetic's Robot health card. |

**Why this differs from the template.** The template updates each mechanism (read, control, write together) and then
runs the superstructure's automatic steps, so a decision acts one loop later. For a turret leading a moving shot, one
loop (about 20 ms) is up to 2 cm of release error at 1 m/s [est]. Queen Bee splits read, decide, and write. Each Queen
Bee mechanism class therefore has `read()` (copies inputs, nothing else), goal setters, and `write(now)`. Request G16
asks Kinetic's template for the same split, so other teams get it too.

### 4.2 Threads

| Thread | Owner | Touches hardware | Job |
|---|---|---|---|
| OpMode loop | SDK | Yes (the only one) | Everything in 4.1. |
| SDK internals (event loop, Limelight poller, VisionPortal camera, Kinetic server in practice) | SDK, vendors, Kinetic | Their own | Queen Bee only reads their latest results as inputs. |
| `Compute` worker | Queen Bee | No | Planner searches, `KineticPathfinder.find` calls, shot surface rebuilds (practice only). One job at a time, a one-slot mailbox in and out, a time limit per job. |
| `LogWriter` | Queen Bee | No | Writes the input log ring to the SD card; drops and counts records if it falls behind. |

**Determinism.** The loop reads the clock once; no `HashMap` iteration order feeds a decision; random numbers come
only from a seeded generator in the sim. A worker result carries the loop index of its request and is applied at a loop
boundary; the input log records the loop index where it was applied. In the sim and in replay the worker runs inline
and its result is applied at the recorded index (sim: request index plus a fixed 2 loops, to mimic the robot), so a
replay gives bit-identical outputs.

**Errors.** Each phase step is wrapped; an exception logs once, raises an alert, and drops that subsystem to its safe
output (drive keeps sticks-only, as the StarterBot's loop guard does). No exception leaves the loop.

---

## 5. Loop-time budget on the Control Hub

All numbers are [est] until measured. The first measurement comes early from the field-test app on the StarterBot's
hub (section 18), then on Queen Bee.

### 5.1 Hardware transactions (the real cost)

Cost per transaction [est, MEASURE]: Control Hub bulk read 1.0 to 1.5 ms; Expansion Hub bulk read over RS-485 1.5 to
2.5 ms; any I2C read 1.5 to 2.5 ms; a motor or servo write 0.8 to 1.5 ms on the Control Hub and 1.2 to 2.5 ms on the
Expansion Hub.

| Item | Quiet loop (driving, holding, turret tracking) | Busy loop (shooting on the move while intaking) |
|---|---|---|
| CH bulk read | 1 | 1 |
| EH bulk read | 1 | 1 |
| Pinpoint | 1 | 1 |
| Front REV 2m (every 3rd loop; every loop while docking) | 0.33 | 0.33 |
| Hub IMU (every 10th loop, cross-check only) | 0.1 | 0.1 |
| S1 Color V3 (every loop while intaking) | 0 | 1 |
| Drive motors (4, CH) | 4 | 4 |
| Turret servos (2, CH) | 2 | 2 |
| Flywheel (EH) | about 0.3 | 1 |
| Hood (CH) | about 0.2 | 1 |
| Intake, indexer, gate, lift, visor, shovel (only on change) | about 0.3 | about 1.5 |
| Light | rare | rare |
| **Transactions** | **about 10.2** | **about 13.9** |
| **Time [est]** | **10 to 17 ms** | **15 to 26 ms** |

### 5.2 Compute on the hub (p95, [est]; JUnit budgets are these divided by a laptop factor of 5 [est, MEASURE])

| Step | Match | Practice (laptop connected) |
|---|---|---|
| Inputs bookkeeping and filters | 0.2 ms | 0.2 ms |
| Fusion (Kalman step, gates, wall ray model) | 0.3 | 0.3 |
| Match, HIVE, and ball models | 0.1 | 0.1 |
| Bindings or auto runner | 0.2 | 0.2 |
| Superstructure and clearance | 0.3 | 0.3 |
| Shot solve (surface lookups, vector solve, one RK4 check) | 0.6 | 0.6 |
| Pedro follower | 0.8 | 0.8 |
| Mechanism controllers (7) | 0.4 | 0.4 |
| Log record | 0.2 | 0.2 |
| Driver Station text (5 Hz, spread) | 0.2 | 0.2 |
| Kinetic publishing | 0.1 | 1.5 |
| **Total** | **about 3.4 ms** | **about 4.8 ms** |

### 5.3 Targets

| Measure | Match target | Practice target | Worst case [est] |
|---|---|---|---|
| Loop p50 | 16 ms | 18 ms | 21 ms (quiet) |
| Loop p95 | 24 ms | 28 ms | 31 ms (busy, upper costs) |
| Loop max | 40 ms | 50 ms | about 45 ms (busy loop plus an I2C retry or a garbage-collection pause) |

A worst-case loop must not break anything: every controller uses the measured `dt`, the shot solver predicts the
release from the measured loop age, and the fire gate refuses when the last loop was over 40 ms.

### 5.4 Levers, in order, if the hub misses the targets

1. Write deadbands in `CachedMotor` and `CachedServo` (motor power about 0.005, servo about 0.001 [est]); always send an
   exact 0; never change modes in the loop.
2. One signal for both turret servos through a Y lead, if the wiring rules and the servo power module allow it (saves
   1 write every loop) [VERIFY with the wiring plan].
3. Pace I2C harder: the front REV 2m only near walls, the IMU every 20th loop.
4. Put actuators that change every loop on the Control Hub (cheaper writes) when the wiring plan is revised [est].
5. Run the webcam pipeline only while collecting (VisionPortal also costs CPU).

**Data rate risk.** A POLLEN passes S1 in about 25 ms at the intake's 2.89 m/s surface speed [est], about one loop. A
missed S1 sample loses a ball type. The design does not trust S1 for the count: the count comes from S2 at the gate,
where balls stop; S1 only reads the type, and the intake slows for the last ball before the G407 limit [TUNE].

---

## 6. Hardware layer and how the sim swaps in

### 6.1 `Robot.Parts` (the template's idea, Queen Bee's parts)

```java
public interface Parts {
    HubIO[] hubs();             // MANUAL bulk caching already set
    OdometryIO odometry();      // Pinpoint
    ImuIO imu();
    DriveIO drive();            // 4 motors behind write caches
    PedroBridge pedro(PoseSource fused, DriveIO drive); // follower built on Queen Bee's IO
    TurretIO turret(); ShooterIO shooter(); HoodIO hood(); LiftIO lift();
    IntakeIO intake(); IndexerIO indexer(); ShovelIO shovel();
    WallRangeIO walls(); LimelightIO limelight(); WebcamIO webcam(); LedIO led();
    Clock clock();
}
```

- `HardwareParts` builds the real IOs from the hardware map with names from the generated `Ports`.
- `SimParts` (in `src/test`) builds sim IOs over the sim's physics world (section 17).
- `ReplayParts` builds IOs that return logged inputs and ignore writes.
- `FakeParts` (unit tests) builds scripted IOs.

A device that is missing logs one plain line, raises an alert, and its mechanism stays off (the template's rule); a
missing drive or Pinpoint makes the robot drive-only on sticks. INIT never crashes.

### 6.2 IO interfaces

Each IO has `updateInputs(Inputs in)` and plain setters. Inputs classes are public-field objects annotated with
`@KineticInput(role, units)` and published with `Kinetic.inputs(group, inputs)` (INTEGRATE, pinned `item/tpl`). The
same objects are what the input log records and what replay feeds back. Inputs carry timestamps where they matter
(Limelight capture time, wall-sensor sample time, Pinpoint read time).

### 6.3 Pedro inside the IO seam

Pedro must follow paths on the robot and in the sim, with one Pinpoint read per loop and Queen Bee's fused pose. Plan:

- `FusedLocalizer` implements Pedro's localizer interface and returns the fused pose and velocity from `RobotState`
  (no hardware reads of its own) [VERIFY Pedro 3 custom localizer interface].
- `QbDrivetrain` implements Pedro's drivetrain interface and writes through Queen Bee's `DriveIO` (so the write cache,
  the acceleration cap, and the sim all see Pedro's output) [VERIFY Pedro 3 custom drivetrain interface].
- In the sim the same Pedro follower runs on the desktop JVM over the sim `DriveIO`. **Risk:** if Pedro's follower
  will not run on the desktop JVM (SDK classes), the first milestone spike finds out; the fallback is a small Queen Bee
  follower used only in the sim, which weakens the "real code" claim for path following only (section 23).

### 6.4 Turret encoder through a drive motor's port

The Through Bore is read through the `frontLeft` drive motor's encoder port (bulk read). Pedro or the SDK may reset
that motor's encoder (a mode change to STOP_AND_RESET) [VERIFY]. The turret IO therefore stores the zero as an offset,
never as raw 0, and watches for a raw jump to 0 while the turret is still; that marks the zero invalid (no turret shots,
amber light) until the turret is zeroed again.

---

## 7. Subsystems

| Subsystem | IO and devices (from the CAD config) | Controller | Kinetic | Safety and rules |
|---|---|---|---|---|
| Drive | 4 x 5203 312 rpm on CH 0 to 3; wheels at x +65 and -160 mm, y +/-188 mm, so the spin center sits 47.5 mm behind the footprint center | Pedro (paths), `MecanumDrive` with the real wheel positions (sticks, docking) | `Kinetic.drive("Drive")`, Pedro adapter, Drive Tuning page | Acceleration cap 0.328 g lift down, 0.284 g lift up (TeleOp; AUTO paths use the same as path constraints [VERIFY with the user]); hard stick push takes over any assist |
| Odometry and IMU | Pinpoint on CH I2C 3, offsets from the CAD (CHANGING: pod remount R19 b); hub IMU | Fusion (section 10) | `Kinetic.odometry("Robot")`, Pinpoint adapter as a second trace | Written once at PLAY |
| Turret | 2 continuous 25-4 servos (CH servo 0 and 1), Through Bore via `frontLeft` encoder, 22,528 counts per turn [VERIFY V2 counts]; hard stops -200 and +200 deg, soft +/-190 | `KineticMechanismControl` TURRET in degrees with soft limits (not `continuous`), field-locked goal with a counter-rotation feedforward, unwrap to the nearest legal equivalent angle, speed taper within 30 deg of a limit | Mechanisms page drawing; tuning via a Queen Bee OpMode until G7 | Hand zero on the -200 stop before AUTO; no homing in INIT; a slow stall re-home only after START if the zero is unknown; zero kept across AUTO and TeleOp in a static |
| Shooter | One 5203 motor (EH 0), belts to the main wheels and the top roller (0.900 surface ratio); motor-to-shaft ratio 16:24 in CAD vs 1:1 in the spec [VERIFY] | `KineticMechanismControl` FLYWHEEL with `velocityRamp` and `atSpeedBand`; speed goal from the solver; idle about 1,500 rpm [TUNE] | Group `Shooter`, so the Flywheel tuner and Shot session find it | Off at 0:00 (G404) |
| Hood | Axon on CH servo 2, feedback on CH analog 2; 45 to 80 deg stops, soft 46 to 79; 4:1 sector | Servo positions with a feedback check; hood-to-launch-angle map from the CAD release table [VERIFY] | Servo positions type, `KineticMechanismView` ligament | Clamp to soft limits; "at angle" from feedback, not time |
| Lift | 5203 13.7:1 (EH 1), 150 mm between hard stops, soft limits 0 to 146 or 2 to 148 mm [VERIFY, open conflict] | `KineticMechanismControl` LIFT in inches, gravity STATIC | Mechanisms page | Zero on the bottom stop in INIT with no move; hold where it stands on every enable; lift height sets the acceleration cap |
| Intake | 5203 5.2:1 (EH 2); visor Axon (CH servo 4, feedback CH analog 1); S3 laser (CH analog 0) | ROLLER power; visor positions (open, FLOWER, closed) | ROLLER, servo positions | Stop at the G407 count; reverse for opponent NECTAR (G408) |
| Indexer | 5203 3.7:1 (EH 3); gate 25-4 crank (CH servo 3, one turn per ball, phase not sensed [VERIFY]); S1 Color V3 (CH I2C 1); S2 break-beam (CH digital 3) | ROLLER for the belts; gate by timed half-turn steps checked by S2 edges; a `BallQueue` of up to 4 typed balls | ROLLER, servo positions; `heldCount` per element | Count from S2, type from S1; jam detection from the indexer current or stall [TUNE] |
| Shovel (FLOWER tool) | Axon on EH servo 0, feedback EH analog 0; poses STOW, INSERT (level, on a hard stop), DRAIN (about 10 deg, tunable 4 to 16) | Servo positions with feedback | Servo positions, `KineticMechanismView` | Empty-only picks; nose-in docking; stowed inside the shields when not used |
| Wall sensors | Front REV 2m (CH I2C 2), left (CH analog 3), right (EH analog 1), rear (EH analog 3), on side midlines; 25 deg cones; clean range about 253 mm (rear 280) | Fusion gates (section 10) | Number topics until G10 | Gate about +/-30 mm; median of 3 to 5 |
| Limelight 3A | On shooter plate L; lens (+0.1, +95.0) mm from the turret axis at turret 0 (CAD lens; the decision text says a 100 mm camera body offset [VERIFY which the code uses]); 36 deg up, portrait | Tag solve and fix gates (section 10) | `Kinetic.vision("Limelight")` by hand | Fire only with a recent fix |
| Webcam | Front, CH USB 2.0, pitched 50 deg down | Ball blobs for collect targets and the G408 guard | `Kinetic.vision("Webcam")` detections | Pipeline on only while collecting |
| Lights | goBILDA RGB indicator on CH servo 5 | Priority signals, 5 Hz or slower | | |

Each mechanism class follows one shape: `read()` (copy inputs), goal setters called only by the superstructure,
`write(now)` (controller update, clamps, cached writes), `publish()`. Subsystems never read another subsystem's
hardware; the superstructure passes measured state between them.

---

## 8. The superstructure and its state machine

### 8.1 Shape (house style)

One polled state machine (the template's `Superstructure`, the user's FRC rule): each loop first sets a safe default
goal for every mechanism, then the current state overrides only what it names. An entry latch runs one-time actions.
Handovers happen on measured state (heights, angles, sensor edges), never on timers alone; every wait has a timeout.

Requests come from three places through one `Requests` object: TeleOp bindings, the auto command tree, and the
planner's tasks. The same named commands are registered with `KineticNamedCommands`, so Auto Builder files, Mode 1, and
TeleOp all ask for the same jobs: `intake`, `stow`, `score`, `eject` (the template's names) plus `aim`, `fireVolley`,
`preSpin`, `flowerPick`, `park`, `liftUp`, `liftDown`, `waitForTip`, `rejectNectar`.

### 8.2 States

| State | Mechanism goals (beyond the defaults) | Leaves when |
|---|---|---|
| `IDLE` (default) | Turret tracks the up cell if the zero is valid; flywheel idle; lift down | A request |
| `INTAKE` | Intake on, visor open, indexer stages to the gate; turret and flywheel pre-aim | Held count reaches 4 (G407), the request ends, or a jam |
| `HOLD` | Indexer still, balls staged; pre-aim and pre-spin | Fire, intake, or another request |
| `REJECT` | Intake reverse until S1 and the webcam clear | Clear, or 1.0 s timeout [TUNE] |
| `AIM` | Turret, hood, and flywheel on the solver's goals; lift raised only if the solver prefers it and the clearance map allows | Fire gate passes (to `SHOOT`) or the request ends |
| `SHOOT` | Gate releases one ball per passing gate check; re-solve between balls with the next ball's type | Queue empty, gate refuses for more than 1.5 s [TUNE], or the request ends |
| `FLOWER_DOCK` | Shovel STOW, visor FLOWER height; drive owner is the dock controller (last 80 mm at 0.2 to 0.25 m/s, +/-10 mm, +/-2 deg) | Docked (front sensor plus contact) or a timeout |
| `FLOWER_PICK` | Shovel INSERT, then DRAIN; intake on; count to 4 | 4 counted, S3 empty, or a timeout; then shovel STOW and undock |
| `PARK` | Lift down first, turret to stow angle, flywheel off near the end; drive owner is Pedro to a park spot | Arrived (2 in, 10 deg) |
| `EJECT` | Everything reverses gently | Request ends |
| `MANUAL` | Driver sets turret, hood, and flywheel by hand; hard limits still apply | Mode change in INIT |
| `ROBOT_CHECK` | Owned by the Robot Check OpMode, one step at a time | OpMode ends |
| `TEST` | Hands off: a tuning OpMode owns the mechanism | OpMode ends |
| `SAFE` | Drive on sticks only, everything else stopped | A required device returns and the driver re-enables in INIT |

### 8.3 Interlocks (each refusal has a named reason, logged and shown)

- No turret motion or turret shot without a valid zero.
- G407: no intake, FLOWER pick, or push that could make more than 4 balls (the shovel counts through-ball contact, so
  FLOWER picks need an empty robot).
- G408: never keep opponent NECTAR (`REJECT`).
- G410: no NECTAR into a FLOWER before the 1:00 chime plus a margin of about 1.0 s [TUNE]; no FLOWER shots unless
  `FLOWER_LOB_ENABLED` (false until the official Q&A answers).
- G402: AUTO keep-outs keep the footprint on our half with a 0.5 in margin.
- G403 and G404: no powered motion in the transition; everything stopped at 0:00.
- Clearance map (BUILD): a table generated from the CAD checker over lift height x turret angle x hood angle x shovel
  pose x visor pose. Two clamps each read the other mechanism's measured state (the 9143 rule). Example: no lift move
  while the shovel is out of STOW [VERIFY pairs from CAD]. Tests: every pair of moves, and interrupts mid-move on a
  stepped clock.
- R105 expansion: shovel and lift limits in code; the expansion-envelope display in Kinetic waits for 1.10.0.

### 8.4 Indexer and ball queue

`BallQueue` keeps up to 4 entries in physical order with a type (POLLEN, NECTAR, UNKNOWN), entry time, and source.
S2 at the gate is the count authority; S1 adds the type; the webcam adds the color guard. Shots remove the head after
an S2 edge plus a flywheel dip within a window. `heldCount` (meta element `pollen` and `nectar`) and `launchCount` are
Kinetic roles (INTEGRATE).

---

## 9. The shot solver: where it sits and how data flows

### 9.1 Data flow (one solve per loop, step 7 of the loop)

```
Fusion (pose, velocity, filtered acceleration, fix age)    Turret, hood, lift, shooter (measured)
HIVE model (our up cell aim point, cell facing, mid-tip)    BallQueue head (POLLEN or NECTAR)
RobotConstants (Cd, CL, launch efficiency per piece, trims, limits)      Shot surface (asset or rebuilt)
                                   |
                         ShotInputs (built once per loop; the ONLY inches-to-SI conversion)
                                   |
         1. Release prediction: pose at now + feed-to-exit delay [TUNE, about 60 to 120 ms]
            plus the turret-axis and exit offsets for this lift height and hood angle
         2. Launcher velocity: robot velocity plus yaw rate times the exit offset
         3. For 15 to 20 launch angles from the surface: needed ground-frame velocity,
            minus launcher velocity, gives turret yaw, hood angle, exit speed; keep the feasible
            one with the lowest exit speed above the minimum entry angle
         4. One RK4 check of that shot with spin: predicted miss at the cell opening
         5. Confidence 0 to 100 (geometric mean; any zero blocks) and the refusal reason
                                   |
                         ShotSolution (preallocated, reused)
                                   |
   Superstructure: turret field-locked goal plus counter-rotation feedforward; hood goal;
   flywheel speed from exit speed and the piece's launch efficiency; lift choice
                                   |
   Fire gate (measured): wheel within band, hood at angle, turret on target and not clamped,
   zero valid, recent Limelight fix, speed and turn rate under the moving-shot caps,
   lift settled, confidence over the mode's threshold, last loop under 40 ms, rule gates
                                   |
   Indexer releases one ball; S2 edge plus wheel dip confirm; Kinetic.mark("Shot n")
```

### 9.2 Pieces and where they live

| Piece | Package | Tag |
|---|---|---|
| `BallFlight` (RK4 at 2 ms, drag, Magnus, constant spin) | `logic/shot/physics` | BUILD |
| `LaunchModel` (dual-wheel launch, efficiency per piece and wheel speed, wheel slowdown per ball) | `logic/shot/physics` | BUILD |
| `ShotSurface` (range 0.8 to 4.2 m, height steps per lift position, launch angle 20 to 85 deg; stores speed, flight time, entry angle) | `logic/shot/surface` | BUILD |
| `MovingShotSolver` (vector method in the field frame), `FlightTimeSolver` (JUnit cross-check only), `ShotConfidence` | `logic/shot/aim` | BUILD |
| `HiveModel` (up cell, aim point, which tags are where in each tilt state) | `logic/field` | BUILD |
| Shot topics, marks, 2D track | `subsystems/mechanisms/Shooter` publish | INTEGRATE |
| 3D predicted arc in Kinetic | requested role | WAIT (G2) |

**The surface.** Built on the desktop at build time from `RobotGeometry` and `RobotConstants` into
`assets/queenbee/shot-surface.bin`, stamped with a hash of every input value. At INIT the robot compares the hash with
its live values (saved tunables stay active in matches, risk R3 in the Kinetic notes); a mismatch starts a rebuild on
the Compute worker and auto-fire stays off until it is done. In practice, changing a shot tunable in Kinetic starts the
same rebuild and swaps the new surface in at a loop boundary.

**Tuning from Kinetic.** Cd, CL, launch efficiency per piece, the spin factor, delays, and trims are `@KineticTunable`
fields with `whileRunning = true` (practice), so the team tunes them live during Shot session runs and writes them to
code. The Shot session records the solver's predicted miss next to the measured result (in the note until G2 and G6).

**Fallback aim.** If the fused pose is untrusted but the Limelight sees our HIVE's tags, the solver aims from the
camera-relative cell position (tag to cell offset from the HIVE model) instead of the field pose. The fire gate uses a
stricter confidence threshold in this case [TUNE].

---

## 10. Localization fusion

**Backbone (BUILD).** Pinpoint odometry, set once at PLAY from the auto's start pose (or a recent Limelight fix if it
agrees), never written again in play. The field pose is `T` applied to the odometry pose, where `T` = (dx, dy, dtheta)
is estimated by a small 3-state Kalman filter. Process noise grows with distance driven and angle turned, not with
time. Changes in `T` are slew-limited while moving (about 0.25 in and 0.5 deg per loop [est]), so Pedro never sees a
jump.

| Source | Update | Gates (each rejection has a named reason) |
|---|---|---|
| Limelight (turret-mounted) | x and y at the capture time, matched through a pose history; heading only with tiny weight | Fix age under about 100 ms [est]; turn rate under about 90 deg/s, speed under about 40 in/s; tag distance; jump vs odometry (about 12 in single tag, more for multi-tag, with an N-agreeing-frames escape); HIVE mid-tip |
| Wall sensors | One axis along the wall normal | Ray within about 15 deg of square to the wall [est]; predicted range inside the clean window; predicted ray does not hit the HIVE, a FLOWER, or a robot; residual within +/-30 mm; much-shorter readings rejected; median of 3 to 5 new samples |
| Wall contact | Strong one-axis anchor | Drive pushing, wheels stalled, sensor near its minimum |
| Hub IMU | Heading cross-check only (alert on disagreement) | |

**The camera pose moves.** Camera to robot = turret angle at capture time (from a turret history buffer) times the lift
height at capture time times the CAD mount pose. Kinetic's Limelight adapter assumes a fixed camera, so Queen Bee fills
`Kinetic.vision("Limelight")` itself (INTEGRATE) and asks for moving-camera support (WAIT, G5). If MegaTag2 is used, it
gets the camera's heading (robot heading plus turret angle plus 180 deg) [VERIFY the 3A API].

**The tags move too.** All tags (IDs 30 to 45) ride HIVE cells that tip, so a fixed field tag map is wrong after the
first tip. `HiveModel` keeps each HIVE's tilt state (from tag heights and the tip model) and gives the current tag
poses. A frame whose tags disagree with every known tilt state is rejected as "HIVE moving". The field-test app measures
the real tag poses in each tilt state on the StarterBot (section 18). Queen Bee therefore solves the robot pose from
the tag observations itself rather than from the Limelight's field-map botpose.

**Kinetic's estimator as a cross-check (INTEGRATE).** The same turret-corrected Limelight poses go into a
`KineticPoseEstimator("KFused")` in SHADOW mode. Its decisions light up the Vision page's Fusion card and give an
independent opinion; Queen Bee never applies its correction. If the two disagree by more than about 3 in [est] for 1 s,
an alert fires.

**Outputs.** `RobotState.pose`, velocity, filtered acceleration (0.1 s), fix age, per-source accept and reject counts;
`Kinetic.odometry("Robot").pose().velocity().tagsInView(n)` with the fused pose; `Field/Fused` (until G9); wall
readings, residuals, and decisions (until G10).

---

## 11. The match state machine and rule gates

| Phase | Code behavior | Gates |
|---|---|---|
| INIT | Build, Robot Check quick pass, confirm the turret sits on its zero stop (driver holds a button 1 s), alliance and start pick, Mode 1 or 2, route or partner answers, path and leg-time cache, solver warm-up, plan preview | Nothing moves (G304) |
| AUTO 0 to 30 s | Auto runner; hard deadline to reach a legal end (LEAVE, PARK, flywheel off) | G402, G407, G410 always closed |
| Transition 8 s | TeleOp INIT only; pose, turret zero, lift zero, and held balls carried over in statics | G403 |
| TeleOp | Superstructure by mode | Moving-shot caps while a shot is armed |
| Last 60 s | G410 lock opens at the chime plus a margin | |
| Last 20 s | Park reminder on the light | |
| 0:00 | Everything stops | G404 |

The match clock is an input (OpMode start time), so the sim and replay drive it. `@Autonomous(preselectTeleOp = ...)`
loads TeleOp after AUTO.

---

## 12. AUTO: Mode 1 planner, Mode 2 routes, and the command layer

### 12.1 The command layer (INTEGRATE, with a thin adapter)

- Every auto job is a `KineticCommand` built from `KineticCommands` (`sequential`, `parallel`, `race`, `deadline`,
  `waitUntil`, `safe`) and Queen Bee's named commands. Commands set superstructure requests and drive goals; they never
  write hardware.
- Queen Bee starts its tree with `KineticAuto.start(command)` (so Kinetic's Auto status topics work) through a
  `KineticDrivetrain` adapter whose `pose()` returns the fused pose, whose `setPose` goes through `Robot.setPose`, and
  whose `driveFieldRelative` does nothing while a Pedro path is active [VERIFY that `stopDrive` at the end is
  harmless]. If that adapter fights Pedro in testing, a 30-line Queen Bee runner calls the same tree instead.
- `PedroFollowCommand(KineticPath)` (thin adapter, `KINETIC-GAP G3`): each cubic segment (anchor, next control,
  previous control of the next waypoint, next anchor) becomes a Pedro Bezier curve with 4 control points; rotation
  targets become per-segment heading interpolation; event markers fire from the follower's progress along the chain;
  constraint zones become Pedro speed limits [VERIFY the Pedro 3 heading, callback, and constraint APIs]. A JUnit test
  checks the converted shape within 0.25 in [est].
- Paths are never followed by Kinetic's own holonomic controller (Pedro follows, by the user's decision).

### 12.2 Mode 1: the adaptive planner (BUILD)

- **World model:** fused pose, held balls by type, time left, HIVE state (our up cell, estimated fill, tip count),
  FLOWER and GARDEN contents, LOADING ZONE NECTAR, partner answers from INIT.
- **Tasks:** `SCORE(cell, lane)`, `COLLECT(GARDEN g)` (with the corner routine), `COLLECT_FLOOR(cluster from the
  webcam)`, `FLOWER_PULL(f)`, `WAIT_FOR_TIP` (camera-decided, with a timeout), `PARK`; LEAVE is part of every plan.
- **Value:** points per second from the tip model (first AUTO cell about 6.7 per POLLEN; later tips 2.5 per POLLEN and
  about 4.2 per NECTAR), times success chances learned from the sim and practice logs (shot hit chance from the
  solver's confidence history, pickups such as 3 of 4 in a GARDEN) [TUNE].
- **Search:** receding horizon, 2 to 3 tasks deep, about 500 sequences [est], fixed order, runs on the Compute worker
  at task ends and on events (missed pickup, blocked path, shot refused for too long, HIVE tipped). Only the first task
  runs; the next is planned while it runs.
- **Times:** a leg-time table between about 20 field nodes (start spots, collect spots, shooting lanes, FLOWER docks,
  park spots), built on the desktop with `KineticPathfinder` and `KineticTrajectoryGenerator` into
  `assets/queenbee/leg-times.bin` and hash-checked against `kinetic.project.json` and the drive constraints, plus
  mechanism times (spin-up, about 0.35 s per ball at the gate, about 3.1 s per FLOWER).
- **Hard rules, not score terms:** a legal end of AUTO is always reachable (deadline check on every candidate); G402
  keep-outs, G407 count, G410 lock.
- **The move:** the chosen task's goal goes to `KineticPathfinder.find` on the worker (it allocates a grid per call, so
  never in the loop), is checked with `KineticCollision`, and runs through `PedroFollowCommand`. Shooting legs are
  shaped to cross the shot line, not run straight at the HIVE.
- **Show it:** `Kinetic.route(...)` with `.nominal()` steps for the not-yet-decided tasks, `routeStep` as it runs,
  `Kinetic.targetPose`, and `Auto/Candidates` with scores (until G12).
- **Fallback:** if the planner has no answer within about 150 ms [est] or throws, the runner takes a safe task
  ("score what is held, then park").

### 12.3 Mode 2: the ported StarterBot routes (INTEGRATE the files, adapter for the follower)

- Port order from the StarterBot notes: route 10 and 11, then the 32 pattern, 5, 3, the 18 and 12 patterns, 28 and 26.
  Routes 30 and 31 become partner-model inputs to Mode 1 instead of fixed routes.
- Each route is a `.kauto` command tree plus `.kpath` legs authored in Kinetic's Auto Builder for RED. The project's
  alliance flip is `rotate180`, which matches the StarterBot's half turn `(141.348 - x, 141.348 - y, h + 180)`.
- `KautoWalker` (thin adapter, `KINETIC-GAP G3` and G18) parses the files with `KineticAutoFile.parse` and
  `KineticPath.parse` (the robot uses the newer of the APK copy and the SD-card copy, as Kinetic does) and turns each
  node into a command: path nodes to `PedroFollowCommand`, named nodes to Queen Bee named commands, groups to the
  matching `KineticCommands` group. The route plan is published with `KineticAutoPlan.routePlan`.
- A JUnit test checks every committed route on both alliances: parses clean, `KineticCollision.checkPath` clean,
  Queen Bee's route validator (G304 start, G402 margin, G407 count, park by 30 s with margin, camera-decided waits have
  timeouts), and a whole-route sim run.

### 12.4 Choosing in INIT (BUILD; competition-safe)

`AutoPicker` runs on the gamepad in INIT (StarterBot style: D-pad left and right for RED and BLUE, presses to step
through start spot, Mode 1 or 2, route, and partner answers). It shows the choice on the Driver Station and calls
`KineticAuto.load(name)` and `KineticAuto.setAlliance(...)` so the app shows the same thing. It never reads a Kinetic
chooser (they return defaults in competition mode, bug B1). It refuses to arm with a route error, no camera for a
camera-decided route, an unready Pinpoint, or an invalid turret zero.

**Mode 1 or Mode 2 at an event:** the sim runs both over 200 seeds per start spot; Mode 1 is the default only if it
wins on both the mean score and the worst 10 percent.

---

## 13. TeleOp modes and controls

| Mode | What the robot does | Who fires |
|---|---|---|
| `AUTO_SCORE` (preferred) | Always aims while it holds balls; RT hold also drives to the best shot lane (the StarterBot's auto-score) | The robot, whenever the confidence gate passes and nothing vetoes |
| `AIM_ASSIST` (fallback) | Always aims; the driver drives | The driver holds RT; the hard gates still apply, the confidence threshold is lower [TUNE] |
| `MANUAL` | Turret and hood by hand, D-pad up hand shot (StarterBot) | The driver |

- The mode is picked in INIT with a 1 s hold (the user's FRC rule for rare actions) [VERIFY with the user].
- Firing by itself while the driver is busy needs a veto. Proposal: hold D-pad left (free after PLAY on the
  StarterBot layout) to hold fire; any FLOWER, park, or eject request also holds fire [VERIFY with the user].
- Assists use the same tasks as Mode 1: LT hold FLOWER (`FLOWER_DOCK` then `FLOWER_PICK`), D-pad down hold park, RT
  hold score. A hard stick push (over 60 percent for 0.15 s) takes the drive back from any assist.
- `Bindings` is the one table: button, hold or press, job, mode, INIT-only flag, booklet text. It generates the
  TeleOp mapping, `Kinetic.controls("Queen Bee TeleOp")` labels (INTEGRATE), the booklet's controls page, and
  `BindingsTest` (no duplicate buttons per mode, every job has a button, holds not toggles for actions).
- The two fixes from the StarterBot notes apply: no "turret homing" in MANUAL, and mode presses become holds unless
  the user says otherwise.

---

## 14. The CAD-fed config and the tuning constants

| File | Made by | Holds | Marks |
|---|---|---|---|
| `data/queen-bee.json` | `extract.py` (local only; reads the CAD and proposal files, never the vendor field CAD) | Every CAD and concept number with unit, source, file hash, status (FINAL, LAYOUT, CHANGING, STALE) | as status |
| `data/measured.json` | The team, by hand | Measured overrides (wins over CAD) | MEASURED |
| `config/generated/RobotGeometry.java` | `emit.py` | Frames, wheel positions, pod offsets, turret, hood, lift, sensors, camera mount, release table, mass and inertia, clearance table; `public static final`, units in names, one nested class per subsystem | CAD, VERIFY until CAD approval |
| `config/generated/Ports.java`, `docs/ports.md`, robot config XML | `emit.py` | Names, ports, labels | |
| `assets/kinetic/kinetic.project.json` robot block | `emit.py` (only that block; the Auto Builder owns the rest) | Size, footprint, track width, wheelbase, wheel diameter, mass, tracking offset, provenance `estimated` | |
| `RobotConstants.java` | People and Kinetic's Write to code | Gains, shot model inputs, timings, gates, caps, servo maps, directions; `@KineticTunable` with ranges | MEASURE, VERIFY, TUNE |

- CI runs `emit.py --check` (the public repo has no CAD, so CI checks that the generated files match the committed
  JSON) plus a generated invariants test (soft limits inside hard stops, positive ratios, unique ports, start box,
  turret sweep radius).
- Every generated value read by Kinetic (robot extents, `Kinetic.setRobotExtents`, footprint) comes from the same
  JSON, so Kinetic's planner, collision check, and drawing use Queen Bee's numbers.
- Robot 3D (WAIT, 1.9.0): the team imports Queen Bee's own CAD (team-owned) into the 3D Field page, binds `Turret`,
  `Hood`, `Lift`, and `Shovel` components to their measured topics, and places POIs (shooter exit, Limelight, wall
  sensors, intake mouth). A JUnit test compares `KineticRobot.poi(...)` with `RobotGeometry` within 0.1 in [est]. Until
  then `RobotPoints` reads `RobotGeometry` only.
- Kinetic's Mechanisms page Save generates mechanism code; Queen Bee uses "values only" and keeps the generated values
  in `RobotConstants`.

---

## 15. Pedro and Kinetic integration details

- **Frames.** One field frame: Pedro's (origin at the red audience corner), field size 141.348 in from Kinetic's
  measured preset until `field_official.json` gives a measured value [VERIFY]. `Kinetic.setFieldFrame("pedro")` once.
  Conversions to and from the FTC frame use `KineticFrames` only (never Pedro's 72 in converter, risk R2), with
  known-answer tests.
- **Units.** Poses, paths, and the planner in inches and radians (Pedro and Kinetic native). Physics in SI. The only
  conversion is in `ShotInputs` and the sim physics boundary [VERIFY with the user; open item from the FRC notes].
- **Pedro adapter.** `KineticAdapters.pedro(follower)` once per loop after `follower.update()` (INTEGRATE). It allocates
  a few boxed numbers per call (risk R4): measure it, and exclude it from the zero-allocation test or skip it in
  competition mode.
- **App start.** `KineticSetup` (an `@OnCreateEventLoop` hook, as in the skeleton): field frame, robot extents from
  `RobotGeometry`, `Kinetic.tunables(RobotConstants.class)`, controls labels, and the competition `MATCH_LOCK`
  constant.
- **Competition mode (R704.D).** No behavior depends on a laptop value; a JUnit sim match with competition mode on and
  off must make the same decisions; the pre-match checklist runs Kinetic's Competition Mode OpMode and confirms the
  tuning snapshot is empty or written to code.
- **Kinetic library pin.** `item/tpl` `448b08c` (byte-identical to the template's copy), recorded in
  `KINETIC_VERSION.md` with a file-hash manifest; the Kinetic session supplies the sync command; re-pin when 1.9.0 and
  1.10.0 are tagged. Nothing in `com/kinetic` is ever edited; a needed change is a gap request.

---

## 16. Logging, replay, and the Kinetic views

- **On-robot input log (BUILD; WAIT if Kinetic adopts G11).** Every loop's inputs, the loop time, the requests, the
  superstructure state, the shot solution, worker results with their loop index, and fusion decisions go into
  fixed-size records in a preallocated ring. `LogWriter` saves them as WPILOG on the SD card (local files, not
  streaming [VERIFY TU13 R704.D]). Kinetic's Open file and AdvantageScope both read WPILOG.
- **Replay (BUILD).** `ReplayParts` feeds a log back through the same `Robot`; a JUnit test replays a set of saved logs
  and requires bit-identical outputs. Kinetic's `Kinetic.inputs` publishes but does not replay, so this stays Queen
  Bee's; the idea goes to Kinetic as a generic request (input-level replay).
- **Practice recordings (INTEGRATE).** With a laptop connected, Kinetic records, marks shots (`Kinetic.mark`), runs
  Model check and Step response on mechanisms, and exports WPILOG.
- **2D views now (INTEGRATE).** Fused pose with tag state, Pedro path and target, `Kinetic.route` plan, keep-outs,
  wall-sensor rays (until G10), `Shot/Track` ground track and landing circle, mechanism drawings, game-count chips on
  the Practice Match page.
- **3D shot view later (WAIT: Robot 3D in 1.9.0, plus G2 and G5).** Queen Bee's CAD model with moving turret, hood, and
  lift; POIs that move with them; and the robot-published shot prediction (launch point, velocity vector, spin, piece,
  a 60-point predicted arc, predicted miss). Interim: the input log and the sim's WPILOG carry the same 60-point arc
  as a number array (`Shot/Arc3d`), so the data exists the day the role ships, and AdvantageScope can show it now if
  the user wants (open question in the Kinetic notes).

---

## 17. The desktop match sim (BUILD; live view WAITS on G1)

- **Where.** `QueenBee/TeamCode/src/test/java/.../sim`, so it compiles against the real code. Short matches run as
  JUnit tests; long batches run from a Gradle task over the unit-test classpath [VERIFY that the Android Gradle plugin
  allows that task; else a small plain-Java Gradle module shares the source folders].
- **Parts.** `SimParts implements Robot.Parts`: sim IOs over a physics world. Plants: mecanum drive with the real wheel
  positions (spin center 47.5 mm behind the footprint center) and the acceleration limits; Pinpoint with drift noise;
  flywheel with ball load and slowdown per ball; turret on 2 CR servos with the encoder and both hard stops; lift with
  gravity; intake capture, indexer queue, gate crank; shovel and FLOWER drain; sensors with their real cones, ranges,
  noise, and latency (wall lasers with 25 deg cones, REV 2m pacing, Limelight on the turret with capture delay and the
  moving-tag HIVE, color sensor, break-beam). Kinetic's simulator plants live outside the library copy, so Queen Bee
  writes small plants of its own and asks Kinetic for a public sim kit (G15).
- **Game model (BUILD).** From measured field numbers only (never the official field CAD): balls and staging, HIVE
  cells with the tip model (tip at 8, NECTAR 5/3 [VERIFY on a real HIVE]), FLOWERs, GARDENs, LOADING ZONEs, a scripted
  partner from the partner answers, simple opponents and defenders, scoring by Table 10-2, a referee for G402, G403,
  G404, G407, G408, G410, and timing: 30 s AUTO, 8 s transition, 120 s TeleOp.
- **Flight.** The sim flies balls with the same `BallFlight` code but its own "true" coefficients and noise (exit speed
  spread, spin spread, efficiency drift), so the sim tests the solver instead of agreeing with it.
- **Drivers.** A scripted driver presses the real `Bindings` through `SimGamepad`, so TeleOp runs the real mapping.
- **Clock.** Queen Bee's `Clock` plus `KineticCommands.setClock`; runs faster than real time; deterministic per seed.
- **Outputs.** A WPILOG per run (Kinetic Open file and Replay [VERIFY that a non-Kinetic WPILOG with Kinetic entry
  metadata draws poses], AdvantageScope) and a score sheet. Live in Kinetic, including Practice Match with source
  Simulator, waits for G1.
- **Uses.** Mode 1 vs Mode 2 decisions, planner value tuning, moving-shot caps, the leg-time table check, regression
  scores in CI (a few seeds), and Monte Carlo batches locally (200 seeds).

---

## 18. The test-only field app (StarterBot, robot-agnostic)

- **What.** `code/FieldTest/`, a second small FTC SDK project with the Kinetic copy and Queen Bee's `logic` and `io`
  sources added as shared source folders. Its own OpModes only; no Queen Bee match code, no StarterBot mechanism
  control beyond driving.
- **Tests (each a Test Day checklist plus an OpMode that records to Kinetic):**
  1. Hub transaction timing: cost of each read and write type on a real Control Hub and Expansion Hub (feeds section 5).
  2. HIVE tag map: tag poses in each tilt state, measured with the StarterBot's Limelight and Pinpoint (feeds
     `HiveModel`).
  3. Limelight latency, frame rate, and pose noise against range and turn rate.
  4. Wall sensors on a test bracket (one REV 2m and one goBILDA 3124): range, cone, update rate, field-wall and
     robot-bumper behavior (feeds the fusion gates).
  5. HIVE tip timing and spill window (G409), ball bounce off cell lips, and drop tests for drag (with the procedures in
     `docs/procedures`).
  6. Tile and field-wall checks used by the docking and park controllers.
- **Install caution.** An FTC robot controller app replaces the one on the hub, so installing FieldTest removes the
  StarterBot's code until it is reinstalled. Each FieldTest session starts by noting the StarterBot build installed and
  ends by reinstalling it (a step in its Test Day checklist); the app shows "FIELD TEST, NOT MATCH CODE" on the Driver
  Station [VERIFY a safer install path with the team].

---

## 19. Tests

| Test | Checks |
|---|---|
| `RobotUpdateOrderTest` | The 13-step order, `Kinetic.loop()` once and last, zero allocation per loop (ThreadMXBean, the template's method; Pedro adapter measured separately) |
| `ArchitectureTest` | Import rules (section 3.2), the Kinetic copy manifest |
| `RobotBuildTest` | Missing devices leave INIT working, mechanisms off |
| `BindingsTest`, `TopicsTest`, `RobotConstantsTest` | One table each; tunables follow Kinetic's rules (no `final`, plain literals, valid ranges); every range equals its INIT check |
| `GeometryInvariantsTest` (generated) | Soft limits, ratios, ports, start box, turret sweep |
| `ClearanceMapTest` | Every move pair and mid-move interrupts on a stepped clock |
| Shot tests | No-drag closed form, drag limits, vector method vs flight-time iteration within 1 cm, refusals, surface hash, solve budget |
| Fusion tests | Each gate and reason, moving camera geometry, HIVE tilt states, slew limit |
| Auto tests | Pathfinder-to-Pedro shape, `.kauto` walker, every route on both alliances, planner determinism, deadline rule |
| `LoopBudgetTest` | Per-step compute budgets (p95 over 10,000 loops) and transaction counts per loop from counting fake IOs |
| `CompetitionParityTest` | A sim match with competition mode on and off makes the same decisions |
| `ReplayTest` | Saved logs replay bit-identically |
| Sim regressions | Whole matches on fixed seeds, scores within a band |

Timing on shared CI machines is noisy, so CI fails on allocation, transaction counts, and operation counts (exact),
and runs timing budgets with a wide margin; strict timing budgets run locally and on the hub's own benchmark OpMode.

---

## 20. Build, CI, releases, and public-repo guards

- **Build.** FTC SDK 12.0 as in the template, JDK 17, Gradle as the SDK ships; Pedro artifacts as the StarterBot uses
  them [VERIFY versions]; JUnit 4.13.2; `kinetic.gradle` from the template (build info and source zip in the APK).
- **CI (GitHub Actions, the 9143 workflow pattern).** On pull requests and pushes to main: `assembleDebug` for
  QueenBee and FieldTest, `testDebugUnitTest`, `emit.py --check`, the Kinetic copy manifest check, and the guards: no
  official field CAD or files derived from it (file types, names, and a size check on mesh files), no email address,
  no local user paths. Read-only permissions, superseded runs cancelled, 30 min timeout, Gradle cache.
- **Releases.** A tag per milestone; commits as "KEYWORD: short description" with no trailer (the user's commit style).
- **Licenses.** Queen Bee code MIT. Kinetic's copy keeps its own license file. Ported StarterBot logic needs the
  team's OK to publish under MIT [VERIFY with the user].

---

## 21. Robot Check, booklet, and docs

- **Robot Check (INTEGRATE Test Day; WAIT 1.9.0 for the pre-match self-check).** `docs/ROBOT-CHECK.md` in Test Day
  format is the single script: Kinetic shows it as a live checklist, and the `RobotCheck` OpMode walks the same steps on
  the Driver Station with the gamepad. Steps: hubs and battery, Pinpoint ready, IMU, each wall sensor against a known
  distance, Limelight fix, webcam, turret zero on the stop, hood sweep, lift, intake, indexer and gate, S1, S2, S3,
  shovel poses, lights, the Competition Mode OpMode's tuning snapshot. Power is clamped to 0.6 (StarterBot rule). Until
  1.9.0 the OpMode publishes each step's pass or fail for an Indicator grid (thin adapter).
- **Drive team booklet (BUILD, generated).** Controls page from `Bindings`, auto pages from the route files and the
  plan preview renderer (Kinetic draws routes in the app; the booklet's images come from a small Queen Bee renderer, or
  from Kinetic screenshots if the Kinetic session offers an export [VERIFY against INTEGRATION.md]), Robot Check and
  pre-match pages from the Test Day files. Golden-file tests keep it in step with the code.
- **Docs.** Start-here table with times, "how to know it worked" lines, honest status line, beginner words.

---

## 22. Requests and bug reports for the Kinetic session

All generic, any team, round example numbers. G1 to G14 and B1 to B4 are in `notes-kinetic.md` section 19 and 20 and
still stand. The FRC-pattern ideas in `notes-user-frc.md` section 11 (named reject reasons, readiness panel, input
replay, loop-section budgets, self-test framework, clearance corridors, turret helper for more than one turn) are
offered as ideas, not demands. New from this architecture:

| Id | Request | Use case (generic) | Interim in Queen Bee |
|---|---|---|---|
| G15 | Publish the simulator's physics plants (motor model, drive plant, flywheel load, elevator, encoders, battery) as a public sim kit a team can copy beside the library. | A team builds its own match sim and wants the same motor model Kinetic's sim uses, so tuning in both agrees. | Small Queen Bee plants. |
| G16 | Template update order with separate read, decide, and write phases (each mechanism gets `read()` and `write()`), so the superstructure decides on this loop's sensors. | A turret leading a moving shot at 1 m/s loses about 2 cm per loop of lag. | Queen Bee's own order; template unchanged. |
| G17 | `KineticAuto.start(command)` with an "external drive" option: no `stopDrive` or `driveFieldRelative` calls when a team's follower owns the drive. | A team runs its own command tree whose drive steps call its own follower. | A drivetrain adapter that ignores drive calls while the team's follower runs. |
| G18 | A public way to get the loaded auto's `KineticAutoFile` and its `KineticPath`s (APK or SD-card copy, newer wins), for an external follower. | Same as G3, before a full follower hook lands. | Queen Bee reads both copies itself. |
| G19 | Per-loop hardware transaction count and per-section timing topics (for example `Robot/LoopSections/Read`, p95). | A team with 14 writes per loop wants to see which section costs the time. | Queen Bee's own counters as topics. |
| G20 | A shot-session field for the robot's predicted miss and piece type (smaller step toward G2 and G6). | A team compares 50 measured shots with its model's predictions. | The note field. |

---

## 23. Risks

| Id | Risk | Effect | What to do |
|---|---|---|---|
| A1 | Pedro's follower may not run on the desktop JVM | The sim would not run the real path follower | First-week spike; fallback a sim-only follower, flagged in sim results |
| A2 | Loop time: a busy loop has about 14 transactions | p95 near 26 ms or more; worse shots on the move | Measure early on the StarterBot's hub (FieldTest), write deadbands, Y-lead turret servos, I2C pacing, gate the fire on loop age |
| A3 | All AprilTags ride tipping HIVE cells | Wrong poses right after a tip; fusion trusts a moving landmark | `HiveModel` tilt states, "HIVE moving" rejection, tag map measured per state, wall sensors and contacts as independent anchors |
| A4 | The pinned Kinetic copy (`item/tpl`) is unreleased, and the template is local only; a public Queen Bee repo would publish it first | Publishing Kinetic work before Kinetic does | Ask the Kinetic session and the user before the first push; else pin a published tag and keep `item/tpl`-only calls behind adapters |
| A5 | Features wait on Kinetic releases (Robot 3D, self-check, G2, G3, G1) | Thin adapters live longer | Every adapter tagged `KINETIC-GAP Gn` with its removal release; review each Kinetic release |
| A6 | `KineticAuto.start(command)` drive calls may fight Pedro | Jerks at task ends | Adapter ignores drive calls during Pedro paths; fallback runner |
| A7 | Turret encoder shares the `frontLeft` motor's port | A motor encoder reset silently moves the turret zero | Offset-based zero, jump detection, zero invalid means no turret shots |
| A8 | S1 sees a fast ball for about one loop | Wrong or missing ball type | Count at S2, type at S1, slow the intake for the last ball, bench test |
| A9 | Shot model inputs are unmeasured (ball mass, Cd, CL, efficiency, flywheel ratio 16:24 vs 1:1) | Misses until fitted | Video calibration procedure, measured check table, confidence gate refuses until the model is validated |
| A10 | Saved Kinetic tunables stay active in matches | A stale practice value in a match | Robot Check snapshot step; surface hash check at INIT |
| A11 | Full auto-fire in TeleOp needs a veto the driver can reach | A shot at a bad time | Hold-fire button proposal, FLOWER, park, and eject requests block fire [VERIFY with the user] |
| A12 | Pathfinder and planner allocate and take time | Loop spikes | Compute worker only, at decision points; leg-time table built on the desktop |
| A13 | Mode 1 is complex and untested on a field | Worse than a fixed route | Sim gate (mean and worst 10 percent), Mode 2 always ready |
| A14 | Installing FieldTest replaces the StarterBot app on its hub | A match with the wrong code | Checklist step to reinstall; on-screen banner |
| A15 | Values still open in CAD (pod offsets, lift soft limits, flywheel ratio, gate phase, Limelight 95 vs 100 mm, IMU orientation) | Wrong generated config | Status words in the JSON; CHANGING and VERIFY values block "CAD approved" builds |

---

## 24. Build order and the existing skeleton

**The skeleton (`code/QueenBee`, 12-09 and 12-10).** Keep and move into the new packages: the pure-logic classes
(`TurretWrap`, `TurretZero`, `TurretStallWatch`, `SoftLimits`, `Median`, `HysteresisEdge`, `ColorClassifier`,
`LimelightGeometry`, `TagBearingFix`, `PoseHistory`, `ContactAnchors`, `WallRanging`, `BallCounter`, `IndexerLogic`,
`AccelLimiter`, `MatchClock`, `GoToPose`, `MecanumMath`, `OdometryCorrection`, geometry types). Replace:
`KineticBridge` (reflection) with direct `com.kinetic` calls; `ShotTable` with the physics solver (keep a measured
check table); hand-written `HardwareNames` and `QueenBeeConstants` with the generated config plus `RobotConstants`; the
swing-rake FLOWER pieces (`flowerSwing`, `flowerBolt`) with the shovel.

**Milestones (all on the desktop until Queen Bee is built):**

1. M0: repo, CI, guards, Kinetic pin, generator (`extract`, `emit`), `RobotGeometry`, ports.
2. M1: `Robot`, `Parts`, IOs, fakes, update order test, drive and fusion in the sim; the Pedro-on-JVM spike (A1).
3. M2: shot physics, surface, solver, confidence, tests and budgets.
4. M3: superstructure, mechanisms, clearance map, bindings, TeleOp in the sim.
5. M4: command layer, `PedroFollowCommand`, `KautoWalker`, Mode 2 routes, whole-match sim and WPILOG output.
6. M5: Mode 1 planner, leg-time table, Monte Carlo, the Mode 1 vs Mode 2 gate.
7. M6 (can start after M1): FieldTest on the StarterBot; its measurements feed the sim and the budgets.
8. M7: Queen Bee bring-up: Robot Check, mechanism tuning in Kinetic, shot calibration, Pedro tuning.

---

## 25. Open decisions

For the user:
1. TeleOp auto-fire veto: hold D-pad left to hold fire, or another button? And is a TeleOp mode picked by a 1 s hold
   in INIT acceptable?
2. Do AUTO paths use the same acceleration caps as TeleOp (0.328 g and 0.284 g)?
3. Units: inches for poses and paths, SI only in the physics, one conversion in `ShotInputs`. Acceptable?
4. Is the `PedroFollowCommand` converter acceptable until Kinetic's external follower hook (G3) lands?
5. MIT publication of ported StarterBot logic: does the team agree?
6. FieldTest install procedure on the StarterBot hub (A14): acceptable, or keep field tests to OpModes the team adds
   to its own repo?

For the Kinetic session:
1. May Queen Bee's public repo carry the `item/tpl` `448b08c` copy before Kinetic publishes it (A4)? What is the sync
   command?
2. Which of G1 to G20 fit the roadmap, and in which release (replaces every [VERIFY against ROADMAP.md] here)?
3. Is `KineticAuto.start(command)` with a do-nothing drive adapter a supported use (A6, G17)?
4. Confirm B1 (choosers in competition mode) with a JVM test.
