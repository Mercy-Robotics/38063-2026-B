# Queen Bee code architecture: the FRC-grade IO-layer proposal

Status: PROPOSAL, 2026-12-11. One of several architecture proposals; a later step picks and merges. No code yet.

Angle of this proposal: FRC-grade structure on an FTC Control Hub. Every subsystem sits on an IO layer with real,
sim, and replay versions; a state-based superstructure with a thin command layer for AUTO; a pose estimator with
latency-compensated vision; and a deterministic per-loop input log, so any match can be replayed in the desktop sim
and give the same outputs.

## 0. How to read this file

**Sources.** The seven research notes in this folder (`notes-starterbot.md`, `notes-kinetic.md`, `notes-qb-data.md`,
`notes-rules.md`, `notes-practice-shooting.md`, `notes-user-frc.md`, `notes-practice-autos.md`), the user's decisions in
memory (`queen-bee-code.md`, `queen-bee-project.md`), the Kinetic FTC template (`Robot.java`, `Superstructure.java`,
`subsystems/`), and the current skeleton in `code/QueenBee`.

**Kinetic gates.** On 2026-12-11 neither `Kinetic-Dashboard/.claude/handoff/queen-bee/INTEGRATION.md` nor `ROADMAP.md`
has `STATUS: FINAL` in its first 10 lines, so this file did not read past those lines. Every Kinetic fact here comes
from `notes-kinetic.md` (read from Kinetic source) and the brief, and is marked **[VERIFY against INTEGRATION.md]**.
Every choice that depends on Kinetic's release plan is marked **[VERIFY against ROADMAP.md]**.

**Tags on every capability.**

| Tag | Meaning |
|---|---|
| INTEGRATE | Kinetic has it now (v1.8.3, or the pinned `item/tpl` copy). Queen Bee calls the public `com.kinetic` API. |
| WAIT | Kinetic plans it (1.9.0, 1.10.0, or a gap request). Queen Bee writes only a thin adapter, in package `telemetry.kineticgap`, each class headed `KINETIC-GAP Gn: remove when <release> lands`. |
| BUILD | Queen Bee owns it: game-specific (BIOBUZZ physics, task values) or robot-specific (Queen Bee's mechanisms), or Kinetic has no plan for it. Each BUILD says why. |

**Other marks.** [VERIFY] = not measured or not checked; [est] = an estimate; [VERIFY with the user] = a decision the
user has not made. Field numbers are measured dimensions from `notes-rules.md`; nothing here comes from the official
field CAD.

## 1. The short version

1. **One robot class, one loop, one hardware thread.** `QueenBeeRobot` follows the Kinetic template's shape
   (`create`, `update` in INIT, `start`, `update`, `stop`) and its fixed update order, extended with a separate
   read phase and write phase so the IO layer sees every input and every output.
2. **IO layers everywhere.** Each subsystem has `XxxIO` (interface), `XxxInputs` (plain fields, no allocation),
   and three versions: `XxxIOHardware` (FTC SDK), `XxxIOSim` (pure Java plant), `XxxIOReplay` (inputs come from a
   log). Logic never imports the FTC SDK; a JUnit test enforces it.
3. **Determinism is a rule, not a hope.** Time is an input, read once per loop. Every background result enters the
   loop only through an input field. The AUTO planner runs in fixed-size slices on the main thread. Same inputs,
   same outputs, checked bit for bit in CI.
4. **Superstructure: goals plus sub-machines.** Drivers and AUTO tasks ask for a goal (COLLECT, SCORE, FLOWER, PARK,
   ...). The superstructure runs five small sub-machines (intake and index, aim, fire, FLOWER shovel, lift) with one
   interlock table and a CAD-generated clearance map. AUTO uses a thin command layer (Kinetic commands) that sets
   goals and waits on measured conditions with timeouts.
5. **The shot solver is a pure function in the middle of the loop.** Fused pose and velocity, mechanism states, the
   next ball type, and the HIVE model go in; a `ShotSolution` (turret, hood, wheel speed, lift height, predicted
   miss, confidence, refusal reasons) comes out. A precomputed shot surface plus the field-frame vector method keeps
   it under about 1 ms on the hub [est].
6. **Pose: odometry is the backbone.** Pinpoint odometry is never rewritten in play. A small 3-state filter on the
   odometry-to-field offset takes Limelight fixes at their capture time (camera pose from the turret and lift
   history), wall-sensor 1-axis updates, and contact anchors. Pedro sees a slewed copy of the fused pose, so it never
   sees a jump.
7. **Pedro follows, Kinetic plans.** Kinetic's pathfinder, trajectory check, and collision check build the paths; a
   thin converter (KINETIC-GAP G3) hands them to Pedro, the single drive owner. Pedro runs inside the IO layer
   through a custom localizer and drivetrain, so it also runs in the sim and in replay [VERIFY Pedro 3 API].
8. **AUTO Mode 1** is a receding-horizon planner (2 to 3 tasks ahead, expected points per second, hard park deadline,
   rule preconditions). **Mode 2** is the ported StarterBot route library as data. The sim picks which one to run.
9. **Logging and replay are Queen Bee's (BUILD), viewing is Kinetic's (INTEGRATE).** An on-robot WPILOG input log
   (works in competition mode) feeds the replay harness, Kinetic's Open file and Replay, and AdvantageScope.
10. **The desktop match sim runs the real `QueenBeeRobot`** on sim IOs, with a measured-field game model, the same
    flight model the solver uses, seeded noise, and a referee. Headless Monte Carlo now; live Kinetic view when G1
    lands.

## 2. House rules this design follows

From `notes-user-frc.md` section 1, applied to FTC:

| House rule | Where it shows up here |
|---|---|
| One polled state machine; safe defaults first, then the state overrides only what it names | Superstructure (section 7) |
| Every mechanism behind an IO seam; logic reads only an inputs snapshot | Sections 4 and 5 |
| One place for every number, with marks and units | Section 14: generated `QbConfig` (CAD), hand `QbTuning` (TUNE), `measured.json` |
| Holds, not toggles; one bindings file, tested | Section 12, `Bindings.java` |
| Refuse shots you cannot make; each gate logged | Section 8, `FireGate` |
| Every rejected sensor reading has a named reason; no single frame teleports the robot | Section 9 |
| Clearance from CAD with a margin; two clamps; handovers on measured state | Section 7.4 |
| Tuning safe by construction; ranges enforced; list of values that differ from the code | Sections 14 and 15 |
| Errors are values; the robot still boots; a disabled mechanism does not stop the rest | Section 5.4 |
| Beginner docs, CI on every pull request, tagged releases | Section 20 |

Units: SI (meters, radians, seconds) inside all logic and physics, a unit suffix on every name (`rangeM`,
`turretRad`), mm only in generated config names (`_MM`, converted once at load), inches only at the Pedro, Kinetic,
and ported-StarterBot-route boundaries. Each gear ratio is applied in exactly one class.

## 3. Repository and package layout

One git repo in `code/` (public, MIT; see the open question on porting StarterBot code under MIT in section 23).

```
code/
  QueenBee/                         FTC project (Android Studio, FTC SDK 12.0.0)
    TeamCode/src/main/java/
      com/kinetic/...               Kinetic library copy, synced from a pinned commit, never edited
      org/firstinspires/ftc/teamcode/queenbee/
        config/                     generated/QbConfig.java (CAD), generated/Ports.java, generated/ClearanceMap.java,
                                    QbTuning.java (@KineticTunable), Bindings.java, MatchLock.java
        core/                       Clock, LoopContext, LoopTimer, Alerts, Faults, RobotMode, Determinism checks
        math/                       Pose2, Vec2, Vec3, angles, interpolation, RK4, median, slew, small matrices
        io/                         every XxxIO interface and XxxInputs class (pure Java)
        io/hardware/                FTC SDK implementations (the ONLY package importing com.qualcomm or
                                    org.firstinspires.ftc.robotcore hardware classes), write cache, I2C scheduler
        io/sim/                     sim implementations: thin wrappers over plants in sim/ (pure Java)
        io/replay/                  replay implementations: fill inputs from a log record
        subsystems/                 Drive, Turret, Shooter (flywheel + hood), Lift, Indexer, Intake (incl. visor),
                                    Shovel, WallSensors, Vision (Limelight, webcam), Leds
        localization/               FieldPoseEstimator, OffsetFilter, OdomHistory, MechanismHistory, TagUpdate,
                                    WallUpdate, ContactAnchors, gates and reject reasons
        shot/                       FlightModel, LaunchModel, ShotSurface (+ loader, builder), ShotSolver,
                                    FireGate, ShotTrim, ShotRecord
        game/                       FieldGeometry (measured), HiveModel, FlowerModel, MatchClock and phases,
                                    RuleGuards (G402, G403, G404, G407, G408, G409, G410, G417), ScoreModel
        superstructure/             Superstructure, Goal, sub-machines (IndexMachine, AimMachine, FireMachine,
                                    ShovelMachine, LiftMachine), Interlocks
        drive/                      PedroBridge (follower owner), FusedPedroLocalizer, IoDrivetrain (Pedro
                                    drivetrain over DriveIO), AccelCaps, TeleOpDriveMixer, DriveToPose
        auto/plan/                  Task, TaskMenu, TaskScorer, HorizonSearch (sliced), PartnerModel, TimingModel
        auto/routes/                Mode 2: Step, Route, RouteLibrary, RouteValidator, RouteAnalysis
        auto/exec/                  TaskExecutor (Kinetic commands), named commands, AutoSelector (gamepad in INIT)
        auto/paths/                 PathService (Kinetic pathfinder, trajectory and collision checks), leg cache
        teleop/                     DriverIntent, TeleOpMode (AUTO_SCORE, AIM_ASSIST, MANUAL), assists
        telemetry/                  Publisher (Kinetic topics, rotating slices), DsScreen (Driver Station lines)
        telemetry/kineticgap/       thin adapters, one per open gap, each marked KINETIC-GAP Gn
        logging/                    InputLog (WPILOG writer, ring buffer, writer thread), LogSchema
        check/                      Robot Check steps as data; interim runner (KINETIC-GAP, see section 15)
        robot/                      QueenBeeRobot, RobotState, Parts (HardwareParts; SimParts and ReplayParts in test)
        opmodes/                    QB Auto, QB TeleOp, QB Robot Check, QB Turret Zero Confirm, QB Port Check,
                                    tuning OpModes (Pedro tuners, mechanism tuners)
    TeamCode/src/main/assets/       shot surfaces (generated binary), kinetic.project.json, .kpath files
    TeamCode/src/test/java/         unit, invariant, budget, allocation, replay-parity, and sim-regression tests
    TeamCode/src/sim/java/          desktop match sim (world, plants, referee, partner bots, CLI); on the unit-test
                                    classpath, run with the Gradle task simMatch
  FieldLab/                         separate small FTC project: robot-agnostic field tests on the StarterBot (section 19)
  shared/fieldmath/                 small pure-Java code both projects compile (timing stats, filters, WPILOG writer)
  tools/qbdata/                     extract.py (local only, reads CAD) and emit.py (CI-safe, reads JSON)
  data/                             queen-bee.json (generated from CAD, committed), measured.json (team measurements)
  docs/                             design/, TUNING.md, booklet sources, pre-competition checklist
  .github/workflows/ci.yml
```

**Why the sim lives on the unit-test classpath, not in a separate pure-Java Gradle module.** A clean `:qbcore`
java-library module would be nicer, but it only works if `com.kinetic` compiles without the FTC SDK, which is not
confirmed [VERIFY against INTEGRATION.md]. The template and the StarterBot both run their robot logic, Kinetic calls
included, in `testDebugUnitTest` today, so the sim starts there and moves to its own module later if Kinetic allows.
An import-rule test (`ArchitectureTest`) keeps the move cheap: only `io/hardware` and `opmodes` may import SDK
hardware classes.

**What happens to the current skeleton** (`code/QueenBee`, judged by file names and the notes; contents not
re-reviewed here):

| Skeleton piece | Fate |
|---|---|
| `config/HardwareNames`, `PortDocs`, `ports.md`, `QueenBee.xml` | REPLACE by `emit.py` output; keep the `PortDocsTest` idea (fails on drift). `ports.md` still lists the retired swing-rake servos. |
| `config/QueenBeeConstants` | SPLIT into generated `QbConfig` and hand `QbTuning`; fix the stale mass cap and pod offset (`notes-qb-data.md`). |
| `kinetic/KineticBridge` (reflection, 1.8.1 contract) | REPLACE with direct `com.kinetic` calls plus `telemetry/kineticgap`. |
| `logic/*` pure classes with tests (BallCounter, TurretWrap, TurretZero, Median, HysteresisEdge, PoseHistory, LimelightGeometry, OdometryCorrection, AccelLimiter, RouteCatalog, ...) | KEEP and move into the new packages; add `Inputs` where they read hardware. |
| `logic/shooter/ShotTable`, `AimSolver` | REPLACE by `shot/` (physics). Keep a measured check table only as a validation fixture. |
| `logic/flower/FlowerTool`, `FlowerToolSubsystem` | REPLACE by `Shovel` (gravity-ramp shovel, one Axon). |
| `logic/turret/TurretHoming` | KEEP only as the post-START stall re-home when the zero is unknown; INIT never moves (user decision). |
| `subsystems/*`, `robot/QueenBee` | REBUILD on the IO pattern below. |

## 4. The main loop, threads, and loop-time budget

### 4.1 One loop, fixed order

`QueenBeeRobot.update()` runs once per OpMode loop:

| Step | What | Notes |
|---|---|---|
| 1 | `t = clock.nowNs()` once | The only clock read. Everything gets `LoopContext` (t, dt, loop index). |
| 2 | `clearBulkCache()` on both hubs | MANUAL bulk caching. |
| 3 | **Read phase**: every `io.updateInputs(inputs)` | CH and EH bulk values; Pinpoint; scheduled I2C (section 4.3); copy the latest Limelight result (no I/O); gamepads; match clock; tunables version. |
| 4 | `log.recordInputs()` | Copies inputs into the ring buffer. |
| 5 | Estimator | `FieldPoseEstimator.update` makes `PoseState`. |
| 6 | Game model | Match phase, `HiveModel`, rule guards. |
| 7 | Intent | TeleOp: `Bindings` to `DriverIntent`. AUTO: `TaskExecutor.tick` (plus one planner slice when planning). |
| 8 | Shot solver | `ShotSolver.solve` makes `ShotSolution`; `FireGate` scores it. |
| 9 | Superstructure | Goal plus sub-machines make mechanism setpoints and drive requests (assist target, speed caps). |
| 10 | Drive | Pedro `follower.update()` through `IoDrivetrain`, or the TeleOp mixer; acceleration caps last. |
| 11 | Mechanisms | Each subsystem runs its controller (Kinetic mechanism control) on the new setpoint. |
| 12 | **Write phase**: every `io.applyOutputs(outputs)` | Write cache drops writes below a threshold (section 4.3). |
| 13 | `log.recordOutputs()` | Setpoints, powers, solution, estimator state, events. |
| 14 | Publish and lights | Kinetic topics in rotating slices; Driver Station lines at 5 Hz; LED on change only. |
| 15 | `Kinetic.loop()` | Exactly once, last (template rule). |
| 16 | `LoopTimer` | Records section times and the loop total; overrun alert. |

Differences from the template: the template updates mechanisms before the superstructure's automatic steps; here
the superstructure runs first so a new setpoint is applied in the same loop. Reads and writes are separate phases
because replay and the sim must see every input and output in one place.

Nothing moves in INIT: steps 9 to 12 run only after `start()`, except the drive's zero output and the LED.

### 4.2 Threads

| Thread | Touches hardware? | Feeds the logic? | Notes |
|---|---|---|---|
| OpMode loop (main) | Yes, the only one | Yes | Everything in 4.1. |
| SDK Limelight poller (inside the SDK) | Limelight only (USB) | Only through the copy in step 3 | The copy is an input, so replay sees it. [VERIFY Limelight3A threading in SDK 12.0] |
| Log writer | SD card only | No | Drains the ring buffer to the WPILOG file; output only, so it cannot change behavior. |
| Shot-surface builder | No | Only through a logged swap | Runs only when a shot-model tunable changes outside competition mode, or the asset's hash does not match at INIT. The new surface is swapped in at a loop boundary, and the swap (surface hash, loop index) is logged as an input so replay rebuilds it at the same loop. |
| Kinetic server | No | Only through Kinetic inputs and tunables, which are logged | Kinetic's own thread; stopped in competition mode [VERIFY against INTEGRATION.md]. |

No planner thread and no pathfinding thread in matches: a background result arriving at a different loop on the
robot than in replay would break determinism. The planner is sliced instead (section 11.2).

### 4.3 Loop-time budget on a Control Hub

Most loop time is hardware transactions, not math (`notes-practice-autos.md` section 5). Per-transaction cost is
not measured on our hub; the notes cite about 2 to 4 ms, with `setPower` usually under 1 ms [est, VERIFY with
FieldLab, section 19].

**Transactions per loop** (8 motors, 9 servo outputs, 2 hubs):

| Item | Quiet loop (driving, tracking, holding) | Busy loop (intake, index, shooting, near a wall) | Rule |
|---|---|---|---|
| CH bulk read | 1 | 1 | Turret encoder (through frontLeft), hood and visor feedback, S3, left wall, S2 |
| EH bulk read | 1 | 1 | Flywheel, lift, intake, indexer encoders; shovel feedback; right and rear walls |
| Pinpoint | 1 | 1 | Position and velocity in one read [VERIFY Pinpoint V2 bulk window] |
| S1 Color V3 (I2C) | 0 | 1 | Only in COLLECT or while a ball is between S1 and S2 |
| Front wall REV 2m (I2C) | 0 | 1 every 3rd loop | Only when the predicted front range is under about 1.2 m and square to a wall |
| Hub IMU (I2C) | 1 every 5th loop | 1 every 5th loop | Heading cross-check only |
| Battery voltage | 1 every 10th loop | 1 every 10th loop | [VERIFY whether it is in the bulk data] |
| Drive motor writes | 4 | 4 | Threshold 0.01 power [est]; exact 0 always sent |
| Turret servos | 2 | 2 | See the Y-signal suggestion below |
| Flywheel, lift | 1 | 2 | Threshold 0.005 |
| Intake, indexer | 0 | 2 | |
| Hood, gate, visor, shovel servos | 0 | 1 to 2 | Threshold 0.001 position |
| LED | 0 | 0 to 1 | Pattern change only, at most 5 Hz |
| **Total** | **about 10** | **about 16** | |

**Targets** (measured on the hub, p = percentile over a whole sim-like practice match):

| Measure | Target | Alert |
|---|---|---|
| Loop p50 | 15 ms or less | |
| Loop p95 | 22 ms or less | |
| Loop p99 | 25 ms or less | |
| Single loop | 40 ms or less | `LOOP_OVERRUN` alert, counted in the log |
| Compute (steps 5 to 11 and 14, no I/O) p95 | 4 ms or less | per-section budgets below |

At about 1.5 ms per transaction the quiet loop is about 15 ms and the busy loop about 24 ms [est]. At 3 ms per
transaction they would be 30 and 48 ms, which misses the targets; then the fixes below become required, not optional.

**Compute budget per section on the hub** [est; JUnit checks laptop time times a hub factor, section 18]:

| Section | p95 on hub |
|---|---|
| Estimator (filter, gates, history lookups) | 0.3 ms |
| Game model and rule guards | 0.1 ms |
| Shot solver (surface lookup, vector solve, one RK4 re-check) | 1.0 ms |
| Superstructure and sub-machines | 0.3 ms |
| Pedro follower | 0.5 ms [VERIFY] |
| Mechanism controllers | 0.3 ms |
| Planner slice (AUTO only, only while planning) | 1.5 ms |
| Publish (rotating slices) and log copy | 0.8 ms |
| **Total worst case** | **4.8 ms** (3.3 ms outside AUTO planning) |

**Fixes, in the order to try them if the hub misses the targets:**
1. Write caching with thresholds (always on).
2. I2C pacing (always on): S1, the front wall sensor, the IMU, and the battery only when needed.
3. **Suggested hardware change:** drive both turret servos from one hub servo port through a signal Y into two SPM
   channels. One write instead of two, identical pulses to both servos, and one free servo port [VERIFY with the
   user and the wiring plan; SPM signal fan-out VERIFY].
4. Raise the drive write threshold during path following, where powers change smoothly.
5. Evaluate an asynchronous hardware library (for example Photon) only if 1 to 4 are not enough; it changes the
   threading model and must pass the replay-parity test [VERIFY compatibility with SDK 12.0].

## 5. The hardware layer and how the sim swaps in

### 5.1 The IO pattern

```java
// io/TurretIO.java (pure Java)
public interface TurretIO {
    void updateInputs(TurretInputs in);   // fill from hardware, a plant, or a log record
    void applyOutputs(TurretOutputs out); // send (hardware), integrate (sim), or record only (replay)
}
public final class TurretInputs {         // plain fields, reused every loop, no allocation
    public long encoderCounts; public double encoderCountsPerS; public boolean connected;
    public void write(LogRecord r) { ... } public void read(LogRecord r) { ... } // fixed layout
}
```

Rules:
- Inputs hold raw readings plus a `connected` flag, never derived values. Unit conversion happens in the subsystem
  (so replay re-runs the conversion).
- Outputs are what the logic asked for; the hardware IO decides whether the write cache sends it.
- One `XxxInputs.write/read` pair per class defines the log layout; a test round-trips every inputs class.
- Hardware IOs catch every SDK exception, set `connected = false`, and count the fault; they never throw.

### 5.2 IO list

| IO | Hardware devices (from `notes-qb-data.md`) | Sim version models |
|---|---|---|
| `DriveIO` | 4 drive motors (CH 0 to 3), power only | Mecanum plant with the real wheel positions (pattern center 47.5 mm behind the footprint center), motor curves, traction limit |
| `OdometryIO` | Pinpoint (CH I2C 3), 2 pods | Pod kinematics at the real pod offsets, slip and scale noise, Pinpoint status |
| `ImuIO` | Hub IMU | Heading with drift and noise; tilt from acceleration |
| `TurretIO` | 2 continuous 25-4 servos (CH servo 0, 1); Through Bore through frontLeft's encoder port | Servo speed curve (about 300 deg/s [est]), backlash, hard stops at plus or minus 200 deg |
| `ShooterIO` | Flywheel 5203 (EH 0) with encoder; hood Axon (CH servo 2) with feedback (CH analog 2) | Flywheel inertia and the 16T:24T belt [VERIFY ratio], ball-loading dip; hood servo lag |
| `LiftIO` | 5203 13.7:1 (EH 1) with encoder | Carriage mass about 3.4 kg [est], belt, stops at 0 and 150 mm |
| `IndexerIO` | 5203 3.7:1 (EH 3); gate 25-4 (CH servo 3); S1 Color V3 (CH I2C 1); S2 break-beam (CH digital 3) | Ball positions along the path, gate crank, S1 colors, S2 edges |
| `IntakeIO` | 5203 5.2:1 (EH 2); visor Axon (CH servo 4) with feedback (CH analog 1); S3 laser (CH analog 0) | Capture zone, roller float, visor height |
| `ShovelIO` | Shovel Axon (EH servo 0) with feedback (EH analog 0) | Tilt angle, ball drain into the intake |
| `WallSensorIO` | Front REV 2m (CH I2C 2); left (CH analog 3), right (EH analog 1), rear (EH analog 3) goBILDA 3124 | Ray cast within a 25 deg cone against walls, robots, and balls; nearest hit; dropouts |
| `LimelightIO` | Limelight 3A (CH USB 3.0) | Tag visibility from the camera pose on the turret and lift, latency, noise, frame rate |
| `WebcamIO` | Front UVC webcam (CH USB 2.0) | Ball detections in the intake view (later milestone) |
| `LedIO` | goBILDA RGB indicator (CH servo 5) | Records the color |
| `GamepadIO`, `MatchIO` | Driver Station gamepads; OpMode timer; alliance | Scripted drivers; sim clock |
| `BatteryIO` | Hub voltage | Battery model with sag under load |

### 5.3 Parts: one robot, three worlds

The template's `Robot.Parts` idea, one level down:

```java
public interface Parts {                       // robot/Parts.java
    Hub[] hubs();  DriveIO drive();  OdometryIO odometry();  TurretIO turret();  ...
}
HardwareParts(hardwareMap)   // opmodes use this
SimParts(world)              // src/sim: every IO is a view of one SimWorld
ReplayParts(logReader)       // src/test: every IO fills from the log, outputs recorded for comparison
```

`QueenBeeRobot` takes a `Parts`, a `Clock`, and a `KineticHooks` (the real Kinetic calls, or a counting fake in
tests). It never knows which world it runs in.

### 5.4 Missing devices and safe mode

Following the template and Rootstock: at INIT each enabled subsystem tries to build its IO. A missing device logs one
plain line ("Lift is off: ...") and that subsystem becomes a no-op; INIT never crashes. Validation runs as values
(FATAL, WARNING, PLACEHOLDER): a FATAL item (for example no drive motors, or no Pinpoint in AUTO) puts the robot in
drive-only safe mode with a red LED and a Driver Station line naming the fix. A `DISABLED` list in `QbTuning` lets the
pit crew switch off one broken mechanism without touching the rest.

## 6. Subsystems

| Subsystem | Control | Kinetic piece | Tag |
|---|---|---|---|
| Drive | Pedro follower (AUTO, assists) or TeleOp mixer; acceleration caps by measured lift height | Pedro adapter `pedro(follower)` at 10 Hz [VERIFY against INTEGRATION.md] | INTEGRATE (display); BUILD (caps) |
| Turret | Position PIDF on the Through Bore, chassis-turn-rate feedforward, field-locked tracking, cable-wrap soft limits plus or minus 190 deg, speed taper within 30 deg of a limit, hand zero on the -200 deg stop | `KineticMechanismControl` type TURRET, not continuous, output split to 2 CR servos | INTEGRATE the controller; WAIT G7 for the Mechanisms page support [VERIFY against ROADMAP.md] |
| Shooter flywheel | Velocity feedforward plus PID, battery compensated, at-speed band, idle about 1,500 rpm [est] when holding balls | `KineticMechanismControl` type FLYWHEEL, group "Shooter" | INTEGRATE |
| Hood | Axon position with feedback check, 46 to 79 deg soft | Servo position plus a `KineticMechanismView` drawing | INTEGRATE (view); BUILD (feedback map) |
| Lift | Position with trapezoid profile, gravity feedforward, zero on the bottom stop in INIT with no move | `KineticMechanismControl` type LIFT | INTEGRATE |
| Indexer | Roller power plus gate escapement (one crank turn per ball), S1 counts and colors, S2 staging and shot edges, jam by current or stall | ROLLER type for the motor | INTEGRATE (roller); WAIT G8 (indexer view, low priority); BUILD (sequencing) |
| Intake | Roller power, visor heights (open, FLOWER, closed) | ROLLER type | INTEGRATE |
| Shovel | STOW, INSERT, DRAIN (tilt tunable about 4 to 16 deg) | Servo position | BUILD (robot-specific) |
| WallSensors | Median of 3 to 5, gate plus or minus 30 mm against odometry, short-reading reject | Plain topics until G10 | BUILD (filter); WAIT G10 (drawing) |
| Vision | Limelight results to tag observations with capture time; webcam detections later | `Kinetic.vision` filled by hand (the adapter's botpose is wrong on a turret) | INTEGRATE (publish); WAIT G5 |
| Leds | Priority signals (template `LedSignals` pattern) | none | BUILD (copied pattern, MIT) |

All Kinetic mechanism facts above: [VERIFY against INTEGRATION.md]. Motors under Kinetic control run in
RUN_WITHOUT_ENCODER (Kinetic rule from `notes-kinetic.md`).

## 7. The superstructure

### 7.1 Goals, not buttons

Drivers and AUTO tasks set one **goal** per loop. Holds, not toggles: in TeleOp the goal falls back to the mode's
default the moment the button is released.

| Goal | Who asks | What it means |
|---|---|---|
| IDLE | default in INIT, after errors | Everything safe; turret holds where it stands if zeroed |
| COLLECT | RB hold; AUTO COLLECT task | Intake and index until 4 held (G407), then HOLD |
| HOLD | default with balls in TeleOp | Stop intake, keep balls staged, aim tracks |
| SCORE | automatic in AUTO_SCORE; RT hold; AUTO SHOOT task | Aim, then fire the volley while the gate passes |
| FLOWER | LT hold; AUTO FLOWER_PULL task | Shovel pick with nose-in docking (empty-only) |
| PARK | D-pad down hold; AUTO PARK task | Lift down, shovel stowed, drive to a park spot |
| EJECT | Y / B / A / X holds (StarterBot reverse buttons) | Reverse the named mechanism |
| MANUAL | TeleOp MANUAL mode | Direct presets only, interlocks still on |
| CHECK | Robot Check OpMode | One step at a time, power clamped |

Priority when two are asked at once (StarterBot rule, kept): jam handling beats SCORE beats PARK beats FLOWER beats
COLLECT.

### 7.2 Five sub-machines

The superstructure owns five small state machines and runs them in one fixed order each loop. Each starts from safe
defaults and overrides only what its state names (house rule 1).

| Sub-machine | States | Moves on (measured state only, never timers alone) |
|---|---|---|
| `IndexMachine` | EMPTY, COLLECTING, STAGING, HOLDING(n), REJECT, JAM_CLEAR | S1 entry edge and color, S2 staged edge, count; REJECT on opponent NECTAR at the mouth (G408); JAM_CLEAR on current or stall, with a reverse burst and a timeout |
| `AimMachine` | STOWED, TRACKING, READY, BLOCKED | TRACKING whenever the turret zero is valid and the robot holds a ball (or SCORE is asked); READY when turret, hood, wheel, and lift are inside their bands for the current solution |
| `FireMachine` | IDLE, FEED_ONE, RECOVER, DONE, ABORT | FEED_ONE opens the gate for one crank turn; S2 edge or the wheel dip marks the shot; RECOVER waits for the wheel to return to its band; ABORT the moment the fire gate fails |
| `ShovelMachine` | STOW, DEPLOY, DOCK, INSERT, DRAIN, RETRACT, FAULT | DOCK hands the drive a nose-in target; INSERT pushes the last 80 mm at 0.2 to 0.25 m/s; DRAIN tilts and waits for S1 counts; refuses unless the robot is empty |
| `LiftMachine` | DOWN, MOVING, UP, ZERO_UNKNOWN | The aim solver asks for a height; the lift moves only when the shovel is stowed and no ball is between S2 and the wheels |

### 7.3 Interlocks (one table, one class)

| Interlock | Rule |
|---|---|
| Turret zero | No turret power and no shot without a valid zero; amber LED. The zero is set by hand on the -200 deg stop before AUTO, confirmed in INIT with a 1 s hold; no motion in INIT. |
| Fire gate | Every condition logged on its own (section 8.4). |
| Lift moving | No feeding; acceleration caps use the higher (more careful) of measured and target height. |
| Shovel out | Lift DOWN; turret kept out of the clearance-map cells that cross the shovel [VERIFY pairs from CAD]. |
| Possession | At 4 held, intake stops and the mouth closes (G407). The shovel counts as possession: empty-only picks. |
| Match phase | No powered motion in the transition (OpMode boundary, G403); flywheel and everything off at 0:00 (G404), with a margin for robot-clock lag [VERIFY]. |
| HIVE mid-tip | No shots while `HiveModel` says our HIVE is tipping; intake off near the HIVE in the fall window (G409). |
| Required sensor missing | Only IDLE, MANUAL, or CHECK allowed for the affected goals. |

### 7.4 Clearance map (from the CAD)

The 9143-A method from `notes-user-frc.md`: the CAD checker generates a table of allowed (lift height, turret angle,
hood angle, shovel angle) cells with a margin, emitted as `generated/ClearanceMap.java`. Two clamps run every loop,
each from the other mechanism's measured position; table walks fail closed. Tests: every legal move, mid-move
interrupts on a stepped clock, and a fuzz test that no output ever enters a forbidden cell. BUILD (robot-specific).

### 7.5 Commands for AUTO (thin)

AUTO tasks are short Kinetic command trees (sequence, race, deadline) whose leaves set a superstructure goal and wait
on a measured condition with a timeout: for example "SCORE until held == 0, timeout 3.0 s". Named commands are
registered so Auto Builder files can call them (`qb.collect`, `qb.score`, `qb.flower`, `qb.park`). INTEGRATE
`KineticCommand` and named commands [VERIFY against INTEGRATION.md: composition API, setClock, allocation per tick].
If the command classes allocate per tick, a 100-line Queen Bee command core replaces them (BUILD, small).

## 8. The shot solver

### 8.1 Where it sits

```
Pinpoint, IMU, Limelight, walls --> FieldPoseEstimator --> PoseState (pose, velocity, accel, fix age, covariance)
Turret, hood, wheel, lift inputs --> MechanismState (angles, speeds, heights, histories)
IndexMachine --> next ball type at the feed point (POLLEN or NECTAR)
HiveModel --> target: our up CELL aim point (field frame), tip in progress
QbTuning --> limits, trims, efficiencies, Cd, CL
ShotSurface (asset, hash checked) --+
                                    v
                         ShotSolver.solve(...)  (pure function, no allocation)
                                    v
             ShotSolution { turretRad, turretRateRadPerS, hoodRad, wheelRadPerS, liftM,
                            releasePoint, flightS, predictedMissM, confidence, refusalBits }
                     |                                   |
                     v                                   v
        AimMachine setpoints                      FireGate (confidence and reasons) --> FireMachine
                     |
                     v
        Turret, Shooter, Lift controllers --> write phase
```

The solver is BUILD: BIOBUZZ physics and Queen Bee geometry are game- and robot-specific.

### 8.2 What it computes each loop (from `notes-practice-shooting.md`)

1. **Predict the release point.** Push the fused pose ahead by the command-to-release delay (about 60 to 120 ms
   [est, VERIFY]); the launch point moves with turret angle and lift height (generated geometry).
2. **Still-robot shot from the predicted release point** to the target, read from the precomputed surface (range,
   height step, launch angle) for the next ball type.
3. **Subtract the launch point's velocity** (robot velocity plus yaw rate times the turret offset) in the field
   frame, giving exit speed, hood angle, and turret angle. Search about 15 to 20 launch angles for the lowest
   feasible launch speed inside hood limits, wheel limits, and a minimum entry angle.
4. **One RK4 re-check** of the chosen shot with the full flight model (drag, Magnus), giving the predicted miss at
   the CELL.
5. **Wheel speed for the ball being fed**, using a separate launch efficiency per piece and the measured wheel speed
   at feed.

The flight-time Newton solver stays only as a JUnit cross-check.

### 8.3 The shot surface

- Built on the desktop at build time by the Gradle task `buildShotSurface` from `QbConfig` plus `QbTuning`, written
  to `assets/shot/pollen.bin` and `nectar.bin` with a header hash of every input.
- At INIT the robot compares the hash with its live config and tunables. On a mismatch (a tunable changed in the pit)
  it rebuilds on the builder thread in INIT [est 10 to 20 s on the hub, VERIFY] and swaps it in at a logged loop.
  With `MATCH_LOCK` on, a mismatch is a FATAL check item instead.
- Size about 0.5 MB per piece [est]; loaded once into primitive arrays.

### 8.4 The fire gate

A 0 to 100 confidence score (geometric mean, so any zero blocks), with one logged reason per failed term:
`NO_SOLUTION`, `MISS_TOO_BIG`, `WHEEL_NOT_AT_SPEED`, `TURRET_OFF_TARGET`, `TURRET_CLAMPED`, `HOOD_OFF_TARGET`,
`ZERO_INVALID`, `NO_RECENT_FIX`, `TOO_FAST`, `TURNING_TOO_FAST`, `ACCEL_TOO_HIGH`, `LIFT_MOVING`, `NO_BALL_STAGED`,
`HIVE_TIPPING`, `OUTSIDE_ENVELOPE`. Shoot-on-the-move starts at about 0.5 m/s and 60 deg/s [est] and rises in
0.25 m/s steps from logged hit rates. In AUTO_SCORE TeleOp, this gate is the trigger.

### 8.5 FLOWER target

The solver supports a FLOWER target type only for the seated lob, behind `FLOWER_LOB_ENABLED = false` until the
official Q&A answers (`notes-rules.md`), and NECTAR into a FLOWER is hard-locked until 60 s remain plus a margin
(G410).

## 9. Localization fusion

### 9.1 Design

BUILD, as an interim owner with a named swap target: Kinetic's `KineticPoseEstimator` (1.9.0 vision fusion) does not
cover a turret-mounted camera (G5), range sensors (G10), or contact anchors, so Queen Bee owns the fusion and runs
Kinetic's estimator beside it in SHADOW from day one [VERIFY against ROADMAP.md]. If Kinetic later covers G5 and G10,
the estimator sits behind the `FieldPoseEstimator` interface and can be swapped after a sim and replay comparison.

- **Backbone:** Pinpoint pose and velocity, never rewritten in play (StarterBot rule). Heading from Pinpoint; hub IMU
  as a cross-check (switch rule from the StarterBot: 5 deg plus 3% of the turn).
- **Correction:** a 3-state Kalman filter on the odometry-to-field offset (x, y, heading). Process noise grows with
  distance driven and angle turned, not with time.
- **Limelight update:** each fix is matched to the odometry pose at its capture time (`OdomHistory`, 1.5 s ring) and
  to the turret angle and lift height at capture time (`MechanismHistory`), so the camera pose is right while the
  turret turns. Gates with named reasons: `NO_TAGS`, `DUPLICATE`, `STALE` (over about 100 ms [est]),
  `TOO_FAR`, `OUT_OF_BOUNDS`, `TURNING_TOO_FAST` (about 90 deg/s [est]), `MOVING_TOO_FAST`, `POSE_JUMP` (about 0.3 m
  single tag [est], with an N-agreeing-frames bypass), `TURRET_MOVING_TOO_FAST`. Heading from tags only with tags
  9 in or more apart. MegaTag2, if used, is fed the camera heading (robot heading plus turret angle plus 180 deg)
  [VERIFY Limelight 3A API].
- **HIVE tags move.** Tags 30 to 45 ride tipping HIVE cells, so a fixed tag map is wrong. `HiveModel` supplies each
  tag's pose for the current up side; tags on a HIVE that is mid-tip are rejected (`TAG_ON_MOVING_CELL`).
- **Wall sensors:** a 1-axis update along the wall normal; median of 3 to 5; ray within about 15 deg of square to the
  wall [est]; gate plus or minus 30 mm (user decision); a reading much shorter than predicted is a robot or ball
  (`BLOCKED`) and is ignored. goBILDA lasers read to 1000 mm and the REV 2m about 1.2 m under the SDK [VERIFY], so
  these help near walls only: the GARDEN, the LOADING ZONE, FLOWERs, and parking.
- **Contact anchors:** strong 1-axis updates when the robot is known to touch something (start pose against the wall,
  nose-in FLOWER dock on the frame stop), confirmed by the drive stalling against it.
- **Start pose:** from the chosen start spot; nudged by a recent Limelight fix in INIT if it agrees.

### 9.2 What each consumer sees

| Consumer | Pose it gets | Why |
|---|---|---|
| Shot solver | Best estimate, unslewed, plus velocity and fix age | Accuracy matters more than smoothness |
| Pedro follower | Odometry composed with a **slewed** offset (about 2 in/s and 5 deg/s [est]) | Pedro never sees a jump, so paths never jerk |
| Planner and assists | Best estimate at decision points only | Re-plan on a jump over about 3 in [est], never every loop |
| Kinetic display | Odometry, fused (G9 role when it exists), and Kinetic SHADOW | Three traces show disagreement at a glance |

## 10. Drive, Pedro, and frames

- **Pedro is the single drive owner** (StarterBot rule), with the StarterBot's LEGACY sticks-only fallback if the
  follower throws, and the loop guard that drops to sticks-only on any exception.
- **Pedro inside the IO layer:** `FusedPedroLocalizer` gives Pedro the slewed fused pose from inputs (no second
  Pinpoint read), and `IoDrivetrain` turns Pedro's wheel powers into `DriveIO` outputs. Then Pedro runs the same on
  the robot, in the sim, and in replay. [VERIFY Pedro 3 custom Localizer and Drivetrain interfaces, revhub 3.0.1]
- **TeleOp drive:** sticks go through `TeleOpDriveMixer` (field- or robot-centric, slow mode) and then `AccelCaps`:
  0.328 g lift down and 0.284 g lift up (user decision, about 127 and 110 in/s^2 [est]), keyed to measured lift
  height. Assists (park, FLOWER dock, score spot) hand Pedro a target; a hard stick push (over 60% for 0.15 s) takes
  over from any assist.
- **Drive-to-pose** finishes FLOWER, LOADING ZONE, and park approaches (approach angle plus a straight-in radius), not
  a path.
- **Frames:** Queen Bee's field frame is the measured 141.348 in field with known-answer tests for the conversion to
  Pedro's frame and to Kinetic's frame. Risk R2 in `notes-kinetic.md` (Kinetic uses half the project field size,
  Pedro uses 72 in, about 1.3 in apart) is settled by one conversion class with tests [VERIFY against
  INTEGRATION.md].
- **Tuning:** Pedro's own tuning OpModes now (pedro tuning 1.0.0); Kinetic's Drive Tuning page when it ships in 1.10.0
  (WAIT, no adapter needed) [VERIFY against ROADMAP.md]. CAD values seed the pod offsets; the tuner wins (StarterBot
  lesson from commits 897b126 to 1ac76ea).

## 11. AUTO

### 11.1 Shared pieces

- **AutoSelector (BUILD until G13):** the gamepad in INIT picks alliance, start spot, mode (1 or 2), route (Mode 2),
  partner answers (Mode 1), and per-task off switches; shown on the Driver Station. It never depends on a Kinetic
  chooser, so it works in competition mode (Kinetic bug B1 in `notes-kinetic.md`).
- **PathService (INTEGRATE, with a WAIT adapter):** `KineticPathfinder.find` with keep-outs from
  `kinetic.project.json` plus dynamic keep-outs (partner lanes, G402 center line with a 0.5 in margin), checked with
  `KineticTrajectoryGenerator` and `KineticCollision`, then `KineticToPedro` (KINETIC-GAP G3) converts each cubic
  segment to a Pedro Bezier chain. The pathfinder allocates a grid per call (Kinetic risk R6), so: a leg cache of
  all pairs among about 20 key poses per alliance is built in INIT, and in-match calls happen only for re-plans
  inside the planner's slice budget [VERIFY against INTEGRATION.md].
- **Display:** the plan is published with `Kinetic.route(...).nominal()` and `routeStep` (INTEGRATE); candidate
  tasks as text and number lists until G12 (WAIT).
- **Hand-off to TeleOp:** final pose, turret angle and zero, lift zero, held count, and alliance carry over (static
  storage, 30 s expiry as in the StarterBot).

### 11.2 Mode 1: adaptive planner (BUILD, game-specific)

- **Task menu:** SHOOT (spot or lane, volley size), COLLECT (GARDEN, a seen ball group, LOADING ZONE), FLOWER_PULL
  (shovel), PARK, LEAVE.
- **Value:** expected points from the tip model (first AUTO cell about 6.7 points per POLLEN; later tips 2.5 per
  POLLEN and about 4.2 per NECTAR, so NECTAR first; 2 per ball left in the final up CELL) times a success chance
  from logged rates, divided by time from `TimingModel` (measured drive and mechanism times).
- **Search:** receding horizon, 2 to 3 tasks deep, about 500 sequences [est]. Runs in **slices** of about 50
  sequences per loop on the main thread, started at the beginning of each task so the next decision is ready when
  the task ends; at the end, only the top 5 are re-scored with fresh state (one slice).
- **Hard rules, not score terms:** a legal end of AUTO (LEAVE done, parked, flywheel stopping, G404), G402, G407,
  G408, G410. A candidate that cannot reach PARK with the park margin is dropped.
- **Partner model:** INIT answers (partner start, tip time, lanes, park spot). The StarterBot's routes 30 and 31
  become partner-model presets, not hard-coded routes.
- **Re-plan triggers:** task end, missed pickup, blocked path (stall about 0.3 s [est]), pose jump over about 3 in.
- **Deterministic:** same inputs, same plan; ties broken by a fixed task order, never by hash order.

### 11.3 Mode 2: StarterBot route library (BUILD the runner, INTEGRATE the file formats where they fit)

- Routes are data (`Step` lists, RED-written, BLUE by half turn `(141.348 - x, 141.348 - y, h + 180)`), ported in
  the order from `notes-starterbot.md`: 10/11, the 32 pattern, 5, 3, the 18 and 12 patterns, 28 and 26.
- The runner is a Queen Bee `TaskExecutor` that runs each step as the same tasks Mode 1 uses. That keeps the
  RouteExecutor rules: the camera decides tip waits, not the clock; a failed step is skipped and the route still
  leaves and parks; hard stop at 30 s; pre-spin on the way.
- `RouteValidator` (9 check sections) and `RouteAnalysis` run in JUnit on every route, both alliances.
- Legs can also be saved as `.kpath` files so the Auto Builder draws and edits them (INTEGRATE `KineticPath.parse`).
  Moving whole routes to `.kauto` waits for G3 and G13 (WAIT) [VERIFY against ROADMAP.md].
- `KineticAutoOpMode` is not used for match autos until G3 (Pedro as its follower) and G13 land.

### 11.4 Choosing the mode

The sim runs Mode 1 and Mode 2 for every start spot and partner preset, 500 seeds each [est]. Mode 1 is the event
default only if it beats Mode 2 on both the mean score and the worst 10%. The result table goes into the drive team
booklet.

## 12. TeleOp modes and controls

Same layout as the StarterBot (user decision). Mode picked in INIT with a 1 s hold (holds, not toggles), shown on the
Driver Station and the LED.

| Mode | Aim | Fire | Driver |
|---|---|---|---|
| AUTO_SCORE (preferred) | Turret, hood, wheel, and lift track whenever a ball is held | **The robot fires on its own** whenever the fire gate passes; RT hold also drives to the best spot or lane | Drives, collects (RB), FLOWER (LT), park (D-pad down) |
| AIM_ASSIST (fallback) | Same tracking | Only while RT is held and the gate passes | Same |
| MANUAL (mandatory backup) | Presets; turret held at a fixed angle | D-pad up hold hand shot (StarterBot: fixed speed, feeds above a threshold) | Everything by hand, interlocks still on |

- A "hold fire" button for AUTO_SCORE is needed (for example while a partner crosses the shot line). Proposal:
  LS press hold [VERIFY with the user].
- `proposal/controls.json` uses press toggles for modes and mentions turret homing; both conflict with the house rule
  and the hand-zero decision (see `notes-starterbot.md`).
- `Bindings.java` is the only class that reads gamepads; `BindingsTest` checks every binding, and
  `Kinetic.controls` labels are generated from it (INTEGRATE).

## 13. Game model and rule guards (BUILD, game-specific)

- `MatchClock`: AUTO 30 s, transition 8 s, TeleOp 120 s; the 1:00 FLOWER chime; 0:20 cue; end. Robot clock lag vs
  field clock [VERIFY], so time-locked actions use a margin (about 1.0 s [est]).
- `HiveModel`: which CELL of our HIVE is up, the aim point (field frame, measured), the estimated count in the up
  CELL (our own shot records), tip detection (count reached plus the tag rows switching heights), and the fall
  window.
- `FlowerModel`: which FLOWERs are emptied or owned (from our picks and the S3 and webcam views).
- `RuleGuards`: G402, G403, G404, G407, G408, G409, G410, G417 (target only our own up CELL), G418 (shovel takes
  POLLEN only from the bottom).
- `ScoreModel`: Table 10-2 values and ranking-point thresholds as config values (Championship values are TBA).
- Field numbers come from `notes-rules.md` measured geometry: HIVE axes at x 57.924 and 83.424, up-cell aim point
  z 58.254, tag rows at z 49.791 and 35.522, FLOWER positions.

## 14. The CAD-fed config

As proposed in `notes-qb-data.md`, adopted here:

1. `tools/qbdata/extract.py` (local only; reads the CAD, concept, and proposal files read-only; never opens
   `cad/vendor/andymark`) writes `data/queen-bee.json`: value, unit, source file and key, file hash, and status
   (FINAL, LAYOUT, CHANGING, STALE) for every number.
2. `tools/qbdata/emit.py` reads only that JSON (plus `data/measured.json`, which wins) and writes:
   `generated/QbConfig.java` (all `public static final`, units in names, one nested class per subsystem, a status
   mark per value), `generated/Ports.java`, `generated/ClearanceMap.java`, `docs/ports.md`, the robot-config XML,
   the robot block of `kinetic.project.json`, and (when 1.9.0 lands) the robot 3D model's component and POI file.
3. CI runs `emit.py --check`, which fails when the generated files do not match the JSON.
4. A generated invariants test checks soft limits inside hard stops, positive ratios, unique ports, port counts, the
   start box, and the turret sweep radius.
5. Hand-tuned values (gains, shot-model inputs, gates, servo maps, thresholds, directions, acceleration caps at or
   below the user's ceilings) live in `QbTuning.java` as `@KineticTunable` fields (non-final, plain literals,
   `whileRunning = false` for limits) [VERIFY against INTEGRATION.md]. A config hash on saved tuning makes saved
   values from an older geometry ignored (Rootstock idea).

Known conflicts the generator must surface, not hide: flywheel belt 16T:24T in CAD vs 1:1 in the shooter spec; lift
soft limits 2 to 148 vs 0 to 146 mm; Limelight lens offset 95.0 mm from the turret axis in CAD vs the "fixed 100 mm
offset" in the user's decision (the camera body is at 100 mm) [VERIFY with the user]; Through Bore V2 counts per turn
[VERIFY].

## 15. Kinetic integration map

All rows: [VERIFY against INTEGRATION.md]; release columns: [VERIFY against ROADMAP.md].

| Capability | Tag | Kinetic piece or plan | Queen Bee side |
|---|---|---|---|
| Topics, groups, units, status, log, notify, marks | INTEGRATE | v1.8.3 | `Publisher` with rotating slices; marks only on events (release, tip, task start) |
| Controls labels | INTEGRATE | `Kinetic.controls` | Generated from `Bindings` |
| Game-count roles and BIOBUZZ achievements | INTEGRATE | heldCount, launchCount, scoreCount; leave, park, hiveTip, flower, garden | Fed from `IndexMachine`, `FireMachine`, `HiveModel` |
| Tunables, gains, live-tuning lock | INTEGRATE | `Kinetic.tunables`, `Kinetic.gains` | `QbTuning`; every change logged as an input |
| Mechanism control and Mechanisms page | INTEGRATE | `KineticMechanismControl` LIFT, TURRET, FLYWHEEL, ROLLER | Turret page support: WAIT G7; indexer view: WAIT G8 |
| Pedro adapter | INTEGRATE | `pedro(follower)` | Called at 10 Hz (adapters allocate, risk R4) |
| Field frame, robot extents, target pose, route display | INTEGRATE | `setFieldFrame`, `setRobotExtents`, `targetPose`, `route().nominal()`, `routeStep` | Frame class with known-answer tests |
| Vision page | INTEGRATE (publish) / WAIT G5 | `Kinetic.vision` | Filled by hand with turret-aware poses |
| Pose estimator | INTEGRATE in SHADOW (1.9.0) | `KineticPoseEstimator` | Queen Bee estimator stays the authority (section 9); G9 role for the fused trace |
| Pathfinder, trajectory, collision | INTEGRATE | `KineticPathfinder`, `KineticTrajectoryGenerator`, `KineticCollision` | Leg cache in INIT; allocation risk R6 |
| Auto Builder files | INTEGRATE (files) / WAIT G3, G13 (runner) | `.kpath`, `.kauto`, `kinetic.project.json` | `KineticToPedro` adapter (KINETIC-GAP G3) |
| Auto Builder scoring and expansion envelope | WAIT 1.10.0 (`item/practice2`) | Planned | None until then |
| Practice match tools | WAIT 1.10.0 | Planned | The sim's own referee meanwhile (game-specific BUILD stays) |
| Pre-match self-check and Test Day diagnostics | WAIT 1.9.0 (`item/dg`) | Planned | Robot Check **steps** as data (BUILD, robot-specific); interim Driver Station runner marked KINETIC-GAP, removed when 1.9.0 lands |
| Robot 3D, POIs, 3D field | WAIT 1.9.0 (`item/r3d`) | Planned | Queen Bee supplies the model and bindings (section 16.3) |
| Robot-published 3D shot prediction | WAIT G2 (request) | Not planned yet | `Shot/*` topics, 2D ground track, landing circle |
| Drive tuning page | WAIT 1.10.0 (`item/tpl`) | Planned | Pedro's tuners meanwhile |
| Competition mode (R704) | INTEGRATE | DS OpMode or flag file | `MATCH_LOCK` constant; parity test (section 18) |
| Recordings, Replay, WPILOG import | INTEGRATE (viewing) | Laptop-side | Opens Queen Bee's WPILOG files |
| On-robot input log in competition mode | BUILD now, WAIT G11 | Requested | `InputLog` (section 16) |
| Live view of a team's own desktop sim | WAIT G1 | Requested | WPILOG per sim run meanwhile |
| Per-section loop budgets, input-level replay, self-test framework, jump gate with escape, config hash on tuning | BUILD now, offered as generic requests | From `notes-user-frc.md` section 11 | Small Queen Bee classes, marked so they can move to Kinetic |
| Shot physics, planner values, HIVE and FLOWER models, superstructure, clearance map | BUILD | Never Kinetic (game- or robot-specific) | |

Library copy: pin Kinetic `item/tpl` `448b08c` with the Kinetic session's sync command; `KINETIC_PIN.txt` holds the
commit, and a test hashes the `com/kinetic` tree so an accidental edit fails CI. Bugs to report and gaps G1 to G14 are
listed in `notes-kinetic.md`; new generic requests from this proposal:
- **No-allocation pathfinder call** (reuse a grid): any team re-planning during AUTO on an FTC hub.
- **Tunable-change events** as a stream the robot can log (time, name, old, new): any team doing input-level replay.
- **Section timers** with p50, p95, and p99 on the Robot health card: any team chasing loop time.

## 16. Logging, replay, and the Kinetic 3D view

### 16.1 On-robot input log (BUILD now; WAIT G11)

- One WPILOG file per OpMode run on the SD card (for example `/sdcard/FIRST/queenbee/logs/2026-12-11_Q12_auto.wpilog`).
  Local files are not wireless streaming, so this should be fine under R704.D [VERIFY TU13 wording before each
  event].
- Each loop: every `XxxInputs`, the `LoopContext`, every output, the `ShotSolution`, the estimator state and each
  accept or reject reason, the superstructure states, task and planner events, alerts, and tunable changes.
- About 600 bytes per loop at 50 to 65 Hz [est], about 15 MB per match: fine for the SD card.
- The main thread copies bytes into a preallocated ring buffer; the writer thread flushes. If the ring fills, the
  record is dropped and counted (logging never stalls the loop).
- Metadata (build hash, Kinetic pin, config hash, surface hash, alliance, mode, seed) in the file header.

### 16.2 Replay (BUILD)

- `ReplayHarness` (JUnit and a CLI) builds `QueenBeeRobot` on `ReplayParts`, feeds the logged inputs loop by loop,
  and compares every output with the logged one, bit for bit.
- Uses: reproduce a match bug on a laptop; check that a code change does not change decisions (golden logs); try a new
  tuning on a recorded match ("what would it have done").
- **Determinism rules** (checked by tests and code review): one clock read per loop; no `System.nanoTime`,
  `ElapsedTime`, `Math.random`, or unseeded `Random` in logic; no iteration over hash maps for decisions; background
  results only through logged inputs; the planner sliced on the main thread; float math in the same order (plain
  Java `double`, `strictfp` semantics are default since Java 17 [VERIFY the Android runtime's behavior]).

### 16.3 Kinetic views

- **Now (v1.8.3, INTEGRATE):** Field page with the odometry, fused, and Kinetic-SHADOW traces, the route and current
  step, `Shot/*` numbers, a 2D shot ground track and landing circle, and wall-sensor rays as field shapes at 5 Hz or
  less until G10.
- **1.9.0 (WAIT):** import Queen Bee's own robot CAD (the team's model, not field CAD) with named components bound to
  topics: `Turret/AngleDeg`, `Lift/HeightMm`, `Hood/AngleDeg`, `Shovel/TiltDeg`; a POI at the shooter exit. The 3D
  field is Kinetic's local import, never in our repo.
- **G2 (WAIT):** the robot-published 3D shot prediction (launch point, velocity, spin, predicted polyline, miss), so
  the 3D view shows the solver's shot, not Kinetic's simpler arc (fixed launch angle, no spin, no robot velocity).
- **Sim runs:** each sim match writes the same WPILOG; open it with Open file and Replay in Kinetic, or in
  AdvantageScope [VERIFY that Kinetic round-trips the metadata].

## 17. The desktop match sim (BUILD)

Kinetic's own simulator plays a built-in demo robot and does not run team code (`notes-kinetic.md` section 14), so
Queen Bee builds its own harness and runs the real robot code in it.

- **What runs:** the real `QueenBeeRobot`, superstructure, solver, estimator, planner, Pedro, and Kinetic calls, on
  `SimParts`. OpMode lifecycle is simulated: INIT (with scripted gamepad answers), AUTO 30 s, transition 8 s,
  TeleOp 120 s (with a scripted driver policy), end.
- **SimWorld:** fixed time step 2 ms for physics; the robot loop runs at a sampled loop period (from FieldLab's
  measured distribution) so loop-time effects show up.
- **Plants:** the models listed in section 5.2.
- **Game model:** balls on the floor (rolling, intake capture zone), the indexer path, shot flight with the **same**
  `FlightModel` as the solver plus independent noise (exit speed, angle, Cd, CL spread), the HIVE tip model at 8
  POLLEN-equivalents (NECTAR 5/3) [VERIFY on a real HIVE], FLOWERs, GARDEN, LOADING ZONE, human-player NECTAR.
- **Other robots:** a scripted partner from the partner presets; an optional defender.
- **Referee:** scores by Table 10-2 and flags fouls (G402, G407, G408, G409, G410, G404); a match report per run.
- **Clock:** one sim clock drives the robot's `Clock` and `KineticCommands.setClock` [VERIFY against INTEGRATION.md].
- **Modes:** headless fast (Monte Carlo, CI smoke with fixed seeds, the Mode 1 vs Mode 2 table) and real time with a
  WPILOG for viewing; live Kinetic view when G1 lands (WAIT).
- **Faults to inject:** Limelight dropouts and latency spikes, a wall sensor blocked by a robot, Pinpoint slip,
  missed pickups, a jam, a stuck gate, low battery, loop overruns.
- **Public repo rule:** field geometry in the sim is measured numbers only; no field CAD meshes or models derived from
  them.

## 18. Tests and loop-time budgets

| Test family | Examples | Runs |
|---|---|---|
| Unit (pure logic) | `ShotSolverTest`, `FlightModelTest` (against the Newton cross-check), `FireGateTest`, `OffsetFilterTest`, `WallUpdateTest`, `IndexMachineTest`, `ShovelMachineTest`, `RuleGuardsTest`, `HiveModelTest`, `BindingsTest`, `FrameConversionTest` (known answers) | Every build |
| Invariants (generated) | Soft limits inside stops, ports unique, start box, turret sweep, clearance map closed | Every build |
| Architecture | Only `io/hardware` and `opmodes` import SDK hardware; no `System.nanoTime` or `Math.random` in logic; every IO has sim and replay versions; every inputs class round-trips | Every build |
| Update order | Read phase before logic, write phase after, `Kinetic.loop()` once and last (template test, extended) | Every build |
| Zero allocation | Whole `update()` in TeleOp and AUTO steady states allocates 0 bytes (ThreadMXBean, as the template) | Every build |
| Loop-time budgets | Each section's p95 on the laptop times the hub factor stays under section 4.3's budget; factor starts at 8 [est] and is replaced by FieldLab's measured value | Every build |
| Route library | Every Mode 2 route, both alliances: validator, analysis, and a sim run that LEAVEs and PARKs | Every build |
| Replay parity | Golden logs replay bit for bit | Every build |
| Competition-mode parity | A whole sim match with Kinetic competition mode on vs off gives the same decisions (R704 rule) | Every build |
| Sim regression | 20 fixed seeds per mode; mean score and foul count must not drop past a band | Every pull request |
| Monte Carlo | 500 seeds per start and partner preset | Nightly or by hand |

## 19. FieldLab: the test-only field app (BUILD)

The user allows robot-agnostic field tests on the StarterBot, but no Queen Bee app on the team hub.

- **What it is:** a separate small FTC project in `code/FieldLab/` with its own OpModes (all named "FL ..."), its own
  hardware configuration name on the hub (never the team's active configuration) [VERIFY with the user], and an
  app banner and Driver Station line saying "FIELDLAB, NOT FOR MATCHES".
- **What it measures:**
  1. **Hub transaction cost and loop timing** for each kind of read and write (bulk, I2C, motor, servo), and the
     laptop-to-hub CPU factor. These numbers set section 4.3 and the JUnit budget factor.
  2. Pinpoint accuracy and drift against taped field marks; health (loop rate).
  3. Drive velocity and acceleration profiles (for the timing model's shape, not Queen Bee's values).
  4. Wall sensor behavior against real field walls, balls, and robots (if a sensor is temporarily attached).
  5. Limelight latency, frame rate, and tag-pose accuracy against measured positions, including HIVE tags after a
     tip.
  6. Impact and contact signatures from the IMU (wall touches, collisions) for the contact-anchor thresholds.
  7. A sync LED pattern for the slow-motion shot-video procedure.
- **Code sharing:** only `shared/fieldmath` (timing statistics, filters, WPILOG writer). No Queen Bee robot code.
- **Risk:** an FTC app replaces the team's Robot Controller app on the hub (same application id) [VERIFY]. FieldLab's
  README has a checklist: note the team app's version, install FieldLab, test, reinstall the team app from the team
  repo build, run the team's Robot Check. Never on competition days.

## 20. Build, CI, and releases

- **Build:** FTC SDK 12.0.0 Gradle project, JDK 17 (build-environment memory), Pedro `revhub 3.0.1`, `tuning 1.0.0`,
  `ivy pedro 1.1.1` (same as the StarterBot), JUnit 4.13.2. Kinetic's `kinetic.gradle` packs build info and source
  into the APK (INTEGRATE) [VERIFY against INTEGRATION.md].
- **Gradle tasks:** `assembleDebug`, `testDebugUnitTest`, `buildShotSurface`, `simMatch` (args: mode, seeds, start,
  partner), `replay` (args: log file).
- **CI (GitHub Actions, copied from the 9143 workflow shape):** on pull requests and pushes to main; read-only
  permissions; cancel superseded runs; 30 min timeout; Gradle cache; Java 17; Android SDK [VERIFY runner setup].
  Jobs: build, unit tests (all families in section 18 except Monte Carlo), `emit.py --check`, sim smoke, and a guard
  job that fails on field-CAD-like files (`cad/vendor/andymark`, `field_model.json`, `flower_model.json`, STEP or
  mesh files from the field) or any email address.
- **Releases:** tagged per milestone (section 21). Commit style per the user: "KEYWORD: short description", grouped,
  no co-author trailer (no commits in this workflow).

## 21. Milestones (order, not dates)

| # | Milestone | Done when |
|---|---|---|
| M0 | Re-layout, Kinetic pin, config generator, CI with guards | CI green; `emit --check` passes; skeleton tests moved |
| M1 | IO layers for every device, `HardwareParts`, `SimParts`, `ReplayParts`, InputLog | Sim drives a robot around; a replay of it matches bit for bit |
| M2 | Estimator and FieldLab | Sim fusion tests pass; FieldLab timing numbers in hand |
| M3 | Flight and launch models, shot surface, solver, fire gate | Solver budget met; shot tests pass; video procedure ready for the team |
| M4 | Superstructure, interlocks, clearance map, TeleOp modes | Sim TeleOp scores; interlock fuzz test passes |
| M5 | Mode 2 routes | Ported routes pass the validator and sim on both alliances |
| M6 | Mode 1 planner | Beats Mode 2 in Monte Carlo (mean and worst 10%) |
| M7 | Robot Check, booklet, Kinetic 1.9.0 hookups (self-check, Robot 3D) | Drive team booklet generated; adapters removed as Kinetic lands |
| M8 | On the real Queen Bee | Measured values replace [est]; budgets confirmed on the hub |

## 22. Risks and how this design handles them

| # | Risk | Effect | Handling |
|---|---|---|---|
| A1 | Hub transactions cost more than 2 ms each | Loops over 30 ms; aim and fusion lag | FieldLab measures first; write caching, I2C pacing, turret Y-signal suggestion, optional async library (section 4.3) |
| A2 | Pedro 3 does not allow a custom localizer or drivetrain | Pedro cannot run in sim or replay | [VERIFY]; fallback: wrap Pedro's motor writes at the `DcMotorEx` level with a fake hardware map in the sim; replay then checks Pedro's outputs only |
| A3 | `com.kinetic` cannot run on a plain JVM outside the unit-test classpath | No separate sim module | Sim stays on the unit-test classpath (already proven by the template) |
| A4 | Kinetic command or adapter classes allocate per loop | GC pauses | Call adapters at 10 Hz; zero-allocation test catches it; small Queen Bee command core as a fallback |
| A5 | Determinism breaks quietly (a hidden clock read, hash order) | Replay no longer matches | Architecture tests, golden-log replay in CI |
| A6 | Background shot-surface rebuild in the pit leaves a stale surface at a match | Bad shots | Hash check at INIT; FATAL with `MATCH_LOCK` on |
| A7 | Planner slices too slow on the hub | Late decisions | Pre-plan during the current task; fall back to the Mode 2 next step if the plan is not ready |
| A8 | Pathfinder allocation (R6) | GC pauses during AUTO | INIT leg cache; in-match calls only inside the planner budget; generic no-allocation request |
| A9 | Kinetic features slip past 1.9.0 or 1.10.0 | Adapters live longer | Adapters are small and isolated in `kineticgap`; nothing else depends on them |
| A10 | Turret-camera geometry error (offset 95 vs 100 mm, latency) | Pose and aim errors | Generated config, capture-time histories, sim tests with known errors, FieldLab latency numbers |
| A11 | Wall sensors only help within about 1 m | Little help mid-field | Used where it matters (near walls); Limelight carries mid-field |
| A12 | The shot model's inputs are unmeasured (Cd, CL, efficiency, masses) | Misses | Fire gate refuses doubtful shots; trims from logged shots; the team's video procedure |
| A13 | FieldLab replaces the team app on the hub | StarterBot goes to an event with the wrong app | Checklist, banner, never on competition days |
| A14 | Size of the codebase for a student team (the StarterBot was already about 46k lines) | Hard to maintain | Small classes, generated config, beginner docs, the pattern repeated the same way in every subsystem |
| A15 | MIT license for ported StarterBot code without the team's OK | Licensing problem | Ask the user first (section 23) |

## 23. Open questions

For the user:
1. May ported StarterBot code be published under MIT in the public repo (the team repo has no license on TeamCode)?
2. Turret servos on one signal Y to save a transaction per loop (needs the wiring plan to change)?
3. AUTO_SCORE fires on its own; which button is "hold fire" (proposal: LS press hold)?
4. TeleOp mode choice in INIT with a 1 s hold, replacing the press toggles in `controls.json`?
5. Limelight offset: 95.0 mm (lens, from CAD) or 100 mm (camera body, the user's wording) as the code constant?
6. FieldLab: OK to install it on the StarterBot hub between events with its own hardware configuration?
7. Should sim WPILOG files also target AdvantageScope's 3D view?

For the Kinetic session (generic wording when filed in `kinetic-requests.md`):
1. Confirm the pin (`item/tpl` `448b08c`) and the sync command.
2. Can `com.kinetic` compile and run on a plain JVM (for a team's own desktop sim module)?
3. Do `KineticCommand` trees and adapters allocate per call?
4. Is there a way to log tunable changes from the robot (for input-level replay)?
5. Which release, if any, is planned for G1, G2, G3, G5, G9, G10, G11, G12, and G13?
