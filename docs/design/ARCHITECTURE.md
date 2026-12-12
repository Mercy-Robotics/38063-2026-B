# Queen Bee code architecture

Status: CHOSEN DESIGN, 2026-12-11. No code yet. This file replaces the three proposals (`arch-frc-io.md`,
`arch-kinetic-native.md`, `arch-perf-first.md`) as the plan to build from. `PORT-MAP.md`, `TEST-PLAN.md`, and
`KINETIC-PLAN.md` follow it.

Robot: Queen Bee, FTC team 38063's 2026-27 BIOBUZZ robot (concept H with the gravity-ramp shovel, Limelight on
shooter plate L, four wall sensors on the side midlines). Rules: Competition Manual TU13. TU13 changed no rule from
TU12 (`proposal/h/field/MANUAL-TU13.md`).

## 0. How to read this file

**Marks.** [VERIFY] = not measured or not checked yet. [est] = an estimate. [TUNE] = set on the robot or in the sim.
[MEASURE] = the team measures it. [VERIFY with the user] = a decision the user has not made yet.

**Kinetic gates.** On 2026-12-11 the Kinetic session's Queen Bee handoff files `INTEGRATION.md`, `ROADMAP.md`, and
`BETA-TESTS.md` all say STATUS: FINAL, for the pin `lib/qb-prerelease` at commit 7128e3c (library tree 7eaa9c5). The
reconciliation pass of the same day applied them to this file. `KINETIC-PLAN.md` section 0.1 holds the reconciliation:
the pin, the copy and check steps (`INTEGRATION.md` 2.4 and 2.5), the gap-to-tag table that overrides any older tag,
and the map from the old QB-BT test ids to Kinetic's KB ids. A [VERIFY against INTEGRATION.md] mark left in this file
now means "check this one call shape in the pinned source when the code is written"; a [VERIFY against ROADMAP.md]
mark means "re-check at the next re-pin"; a [VERIFY against BETA-TESTS.md] mark means "use the KB id named in
`KINETIC-PLAN.md` 0.1".

**Capability tags.** Every capability in this design has one tag:

| Tag | Meaning | What Queen Bee writes |
|---|---|---|
| INTEGRATE | Kinetic has it: published v1.8.3, or in the pinned `lib/qb-prerelease` copy. | Direct calls to the public `com.kinetic` API. |
| WAIT (release) | Kinetic plans it for a named release (1.9.0 or 1.10.0). | Only a thin adapter in `kinetic/gaps/`, headed `KINETIC-GAP <id>: remove when <release> lands`. |
| BUILD | Queen Bee owns it: game-specific (BIOBUZZ physics, planner task values, HIVE model), robot-specific (Queen Bee's mechanisms), or Kinetic has no plan for it in the final ROADMAP.md. | Full Queen Bee code. Each BUILD row says why. A BUILD row whose gap request is still filed names it (for example "BUILD; request G10"). |

There is no "release not named" tag any more. The final ROADMAP.md named a release for some gaps and none for the
others; every gap without a named release became BUILD, and its request stays open in `kinetic-requests.md` in case
Kinetic picks it up later.

**Public repo.** This file will be public in `38063-2026-B-Queen-Bee` (MIT). It holds no official field CAD and
nothing derived from it (measured dimensions only), no email address, and no local user paths.

## 1. How this design was chosen

Three proposals were judged through three lenses (match reliability and loop time, testability and replay, and fit
with Kinetic, the template, and the user's answers):

| Proposal | Loop and faults | Test and replay | Kinetic and user fit | Total |
|---|---|---|---|---|
| frc-io (FRC IO layers, deterministic replay) | 7 | **8** | 7 | **22** |
| kinetic-native (template shape, most Kinetic functions) | 6 | 7.5 | **8** | 21.5 |
| perf-first (transaction budget, worker thread) | **8** | 6.5 | 5 | 19.5 |

**The chosen architecture is frc-io's core** (per-device IO layers with hardware, sim, and replay versions; the read,
decide, write loop; determinism enforced by tests; the superstructure of goals and sub-machines; Mode 2 as ported
StarterBot data) **with kinetic-native's Kinetic surface** (`Kinetic.inputs` on every IO, the template's `Robot`,
`Parts`, and `RobotState` names, Kinetic mechanism control and tuning pages, Test Day for Robot Check, the Drive
Tuning page for Pedro, offset-based turret zero, S2 as the count authority) **and perf-first's transaction
discipline** (exact transaction counts in CI, paced I2C, encoder-velocity jam detection, a slow-write queue, worker
results logged as inputs). Every judge error is fixed; appendix A lists each one and where it is fixed.

What was rejected, and why:
- perf-first's fixed 20 ms tick with a sleep (it can never beat its own period) and its write scheduler that defers
  writes past a cap (deferral would be routine in exactly the loops where shot timing matters).
- frc-io's rule of no background thread (it forces in-match pathfinder calls onto the main thread, where one call
  cannot be split and allocates a grid).
- kinetic-native's `KineticAuto.start` with a do-nothing drive adapter (it may fight Pedro), re-authoring Mode 2 as
  `.kauto` files now, and re-running the worker in replay.

## 2. The short version

1. **One Android project, `code/QueenBee`,** grown from the existing skeleton folder, its build files refreshed from
   the Kinetic-FTC-Template, the Kinetic library copied in from the pinned `lib/qb-prerelease` branch, and the
   skeleton's tested pure logic moved into the new packages (section 20). A second, small, separate test-only app,
   `code/FieldLab`, runs robot-agnostic field tests on the StarterBot if the user allows it (section 17, decision 10).
2. **One loop, free-running, three phases.** Read everything, decide everything, write everything, then
   `Kinetic.loop()` last. No fixed-rate sleep: every controller uses the measured `dt`. Only the OpMode thread touches
   hardware or calls Kinetic.
3. **Hardware transactions are the budget.** Counted exactly per loop (on the robot and in the sim), cached writes,
   paced I2C, no motor-current reads in matches. Targets are honest at two per-transaction costs (section 5).
4. **IO layers everywhere.** Each device group has an `XxxIO` interface, an `XxxInputs` class (published with
   `Kinetic.inputs`, recorded by the input log), and hardware, sim, and replay versions. Every hardware IO catches
   every SDK exception, marks itself disconnected, counts the fault, and never throws.
5. **Determinism is a rule.** One clock read per loop; every background result and every tunable change enters the
   loop only as a logged input; replay feeds logged inputs back and never re-runs the worker. Golden logs replay bit
   for bit in CI.
6. **Superstructure: goals plus five sub-machines,** one interlock table, a CAD-generated clearance map, holds not
   toggles, and a degraded mode for every missing or failed device (Expansion Hub loss included).
7. **The shot solver is Queen Bee's (BUILD):** a desktop-built shot surface plus a per-loop moving-shot vector solve
   and an RK4 check (run A on the command, run B on the measured state), with a fire gate that names every refusal. TeleOp AUTO_SCORE fires on its own when the gate
   passes (the user's answer).
8. **Fusion is Kinetic's (INTEGRATE, `ROADMAP.md` item 11):** `KineticPoseEstimator` fuses odometry with the
   turret-corrected tag poses that Queen Bee solves from its per-tilt HIVE tag map (BUILD), first in SHADOW, then in
   APPLY after a sim and replay gate. Queen Bee builds only the wall-sensor and contact correction layer.
9. **Pedro follows, Kinetic plans, live.** Kinetic's pathfinder plans paths on the robot on the fly (the user's
   answer): `KineticPathfinder.find` and `KineticAuto.pathfindTo` for re-plans and goals that are not stored nodes
   (spills, seen balls, a blocked partner), with the partner as a moving keep-out circle. A desktop-built leg library
   is the cache and the fallback. Pedro is the single drive owner; Queen Bee's `KineticToPedro` (BUILD) turns Kinetic
   paths into Pedro chains. Mode 1 (adaptive planner) runs on one compute worker; Mode 2 is the ported StarterBot
   route data.
10. **The desktop match sim runs the real `Robot`** on sim IOs with 2 ms physics, a loop period sampled from measured
    hub data, fault injection, and a referee. It writes WPILOG files that Kinetic and AdvantageScope open today.

## 3. Repository layout

```
code/                                  public repo 38063-2026-B-Queen-Bee, MIT
  README.md                            start here: what it is, how to build, run the sim, status line
  LICENSE                              MIT for Queen Bee code
  kinetic.pin                          the Kinetic pin: commit, tree, VERSION line, optional sha256 (INTEGRATION 2.4)
  KINETIC-LICENSE.md                   Kinetic's license note, kept outside the mirrored com/kinetic folder
  .github/workflows/ci.yml             build, tests, generator check, Kinetic manifest check, public-repo guards
  data/
    queen-bee.json                     generated from the CAD (value, unit, source, file hash, status), committed
    measured.json                      the team's robot measurements (win over CAD)
    fieldlab.json                      FieldLab results: transaction costs, CPU factor, loop-period histogram,
                                       Limelight latency, HIVE tag poses per tilt state (measured numbers only)
  tools/
    qbdata/extract.py                  LOCAL ONLY: reads CAD and proposal files read-only, writes data/queen-bee.json;
                                       never opens cad/vendor/andymark or any field-CAD-derived file
    qbdata/emit.py                     reads only the JSON files, writes every generated file (section 13)
    guards/check_public.py             fails on field CAD or derived models, email addresses, local user paths
    guards/check_authors.py            fails if `git log --format='%ae %ce'` shows any address that is not a GitHub
                                       noreply address (run by the pre-push hook and by CI, section 18)
    guards/pre-push                    the hook installed by `tools/setup-repo` (section 3.1)
    booklet/                           drive team booklet generator (section 16)
  docs/
    design/                            this file, PORT-MAP.md, TEST-PLAN.md, KINETIC-PLAN.md, README.md (overview)
    DECISIONS.md                       every user decision with its date and the default used until it is answered
    HARDWARE.md                        generated by emit.py from data/queen-bee.json: ports, devices, wiring (the
                                       house name for the port table; the old ports.md name is not used)
    ROBOT-CHECK.md                     guided Robot Check in Kinetic Test Day Markdown (one script, two runners)
    PRE-MATCH.md                       pre-match checklist, Test Day Markdown, plus a pre-competition section that
                                       lists every value still unmeasured or untuned (generated from the [VERIFY],
                                       [est], and [TUNE] marks in data/ and QbTuning)
    TUNING.md                          symptom table and tuning order
    procedures/                        ball mass and size, bounce and squish, slow-motion shot video, field tests
    booklet/                           generated drive team booklet
    kinetic-beta-results.md            KB-xx beta-test results (raw robot numbers allowed here only)
  QueenBee/                            the FTC SDK 12.0 project (section 4)
  FieldLab/                            separate small FTC project for StarterBot field tests (section 17)
  shared/
    fieldmath/                         pure Java both projects compile: stats, filters, WPILOG writer
    bench/                             pure-math benchmark kernels (RK4 flight, 3-state filter step, surface lookup
                                       on a synthetic surface) that JUnit and both hubs time the same way
```

### 3.1 Public-repo setup (before the first push)

The repo is public, so nothing in it, commit metadata included, may carry the user's email, the official field CAD,
or models derived from it (measured dimensions are fine). `check_public.py` covers file contents. Commit metadata
needs its own guard, because every pushed commit carries its author and committer addresses, and a push cannot be
taken back.

1. **Ask the user first** (README question G1): the saved commit style keeps the user's Gmail as the author, which
   conflicts with the public-repo rule. The recommended default is the GitHub noreply address.
2. `tools/setup-repo` (run once per clone) sets `git config user.email` for this repo only to that noreply address
   and installs `guards/pre-push`.
3. The pre-push hook and a CI job both run `guards/check_authors.py`, which fails if
   `git log --format='%ae %ce'` over the commits being pushed shows any address that is not a noreply address.
4. `TEST-PLAN.md` 10.2 lists the CI job; the README's first-push checklist names all three steps.

## 4. Package tree

Root package `org.firstinspires.ftc.teamcode` (the template's root, so a team that knows the template finds the same
top-level names). The skeleton's extra `queenbee` level is dropped.

```
QueenBee/TeamCode/
  kinetic.gradle                        from the template: build info and source zip into the APK
  src/main/java/com/kinetic/**          pinned Kinetic copy, byte-identical to the pin's tree (nothing added inside)
  src/main/java/org/firstinspires/ftc/teamcode/
    Robot.java  RobotState.java         the template's names, Queen Bee's contents
    config/            pure     generated/ (QbConfig, Ports, ClearanceMap), QbTuning, TuningShadow, Bindings,
                                Topics, MatchLock
    core/              pure     Clock, LoopContext, LoopTimer, TxCounter, Alerts, Faults, HealthReport,
                                PhaseGuard, Mailbox, ComputeWorker
    math/              pure     Pose2, Vec2, Vec3, Angles, Interp, Rk4, Median, SlewLimiter, HysteresisEdge, Kalman3
    io/                pure     every XxxIO interface, XxxInputs, XxxOutputs; Parts
    io/hardware/       SDK      HardwareParts, HubBulk, CachedMotor, CachedServo, CachedCrServo, SlowWriteQueue,
                                I2cSchedule, every XxxIOHardware, PedroLocalizerShim, PedroDrivetrainShim
    io/replay/         pure     ReplayParts, LogBackedIO
    subsystems/        pure*    Drive, Turret, Shooter, Lift, Indexer, Intake, Shovel, WallSensors, Vision, Leds
    localization/      pure     FieldPoseEstimator, QbLocalizer (uses KineticPoseEstimator), RangeLayer,
                                PoseUncertainty, OdomHistory, MechanismHistory, CameraChain, TagSolver, TagUpdate,
                                WallUpdate, ContactAnchors, RejectReason, PoseViews
    shot/              pure     BallSpec, FlightModel, LaunchModel, ShotSurface, ShotSurfaceBuilder,
                                ShotSurfaceLoader, MovingShotSolver, ShotSolution, FireGate, FireReason,
                                CameraRelativeAim, ShotTrim, ShotRecord, ShotArc
    game/              pure     FieldGeometry, FieldFrames, Alliance, BallType, MatchClock, HiveModel, TagMap,
                                FlowerModel, BallQueue, RuleGuards, ScoreModel
    superstructure/    pure     Superstructure, Goal, Requests, IndexMachine, GateCrank, AimMachine, FireMachine,
                                ShovelMachine, LiftMachine, Interlocks, ClearanceClamp, TurretZero, TurretRehome,
                                DegradedModes
    drive/             pure*    PedroBridge, TeleOpDriveMixer, AccelCaps, DriveToPose, DockController, MecanumMath
    auto/plan/         pure     Task, TaskMenu, TaskScorer, HorizonSearch, PartnerModel, TimingModel, LegTable,
                                PlanJob, PlannerFallback
    auto/routes/       pure     Step, StepKind, Route, RouteLibrary, RouteFlip, RouteValidator, RouteAnalysis
    auto/exec/                  TaskExecutor, QbCommands, AutoSelector, Handoff
    auto/paths/                 LegLibrary, PathService, KineticToPedro, RoutePublisher
    teleop/            pure     TeleOpMode, DriverIntent, ModePicker, Assists
    telemetry/                  Publisher, DsScreen, ShotView, FieldDraw
    kinetic/                    KineticSetup; gaps/ (one thin adapter per open gap); beta/ (BetaGuard, BetaLog)
    logging/           pure     InputLog, LogSchema, LogMetadata, LogWriterThread (file I/O only)
    check/             pure     RobotCheckScript, RobotCheckRunner, PortCheck
    opmodes/           SDK      QbTeleOp, QbAuto, QbRobotCheck, QbPortCheck, tuning/*, beta/*
  src/main/assets/
    kinetic/                    kinetic.project.json, paths/*.kpath, robot3d.json (Queen Bee's own model POIs)
    queenbee/                   shot-pollen.bin, shot-nectar.bin, legs.bin, ROBOT-CHECK.md copy (all hash-stamped)
  src/test/java/org/firstinspires/ftc/teamcode/
    (unit tests mirror the main packages)
    arch/                       ArchitectureTest, UpdateOrderTest, KineticManifestTest, InputsRoundTripTest
    budget/                     TxBudgetTest, ZeroAllocTest, CpuBudgetTest, PracticeAllocBudgetTest
    replay/                     ReplayHarness, ReplayParityTest, golden logs
    sim/                        SimParts, SimWorld, plants/, GameModel, Referee, PartnerBot, SimDriver,
                                FaultInjector, LoopPeriodSampler, MatchRunner, MonteCarlo
```

`pure` means no FTC SDK, Android, or Pedro import (checked by `ArchitectureTest`); `com.kinetic` annotations and pure
`com.kinetic` math are allowed. `pure*` means pure except one named seam: `subsystems` call Kinetic mechanism control
and publish; `drive/PedroBridge` holds the Pedro follower. Only `io/hardware` and `opmodes` import SDK hardware
classes. **Only `sim/KineticSimHost` touches `com.kinetic.core`** (Kinetic marks it internal): it is desktop-only, in
the test source set (section 19), allowed by name in `ArchitectureTest`, and never in the APK. Every other class,
the `kinetic/gaps` adapters included, uses only the public `com.kinetic` API. (The same rule is in `KINETIC-PLAN.md`
28.1 and `PORT-MAP.md` P6.)

Units: SI (meters, radians, seconds) inside all Queen Bee logic and physics, with a unit suffix on every name
(`rangeM`, `turretRad`). Inches appear only at the Pedro, Kinetic, and ported-StarterBot-route boundaries, all
through `FieldFrames`. Each gear ratio is applied in exactly one class.

## 5. The main loop, threads, and loop-time budget

### 5.1 One loop, fixed order

`Robot.update()` runs once per OpMode loop. A test (`UpdateOrderTest`) checks the order.

```mermaid
flowchart TD
  A["1 Clock read once: t, dt, loop index, last loop time"] --> B["2 clearBulkCache on both hubs (MANUAL)"]
  B --> C["3 Read phase: CH and EH bulk, Pinpoint, paced I2C, Limelight copy, gamepads, match clock, worker mailbox, tuning diff"]
  C --> D["4 InputLog.recordInputs into the ring"]
  D --> E["5 Fusion: PoseState and PoseViews"]
  E --> F["6 Game model: phase, HIVE, FLOWERs, rule guards, health"]
  F --> G["7 Intent: Bindings (TeleOp) or TaskExecutor (AUTO)"]
  G --> H["8 Shot solve and fire gate"]
  H --> I["9 Superstructure: safe defaults, goal overrides, interlocks, clearance clamps"]
  I --> J["10 Drive: Pedro follower or TeleOp mixer, accel caps last"]
  J --> K["11 Mechanism controllers"]
  K --> L["12 Post worker requests (events only)"]
  L --> M["13 Write phase: cached writes, one slow write at most"]
  M --> N["14 InputLog.recordOutputs"]
  N --> O["15 Publish slices, Driver Station text at 5 Hz, LED on change"]
  O --> P["16 Kinetic.loop once, last"]
  P --> Q["17 LoopTimer: section times, overrun record"]
```

- **Why read, decide, write.** The template updates each mechanism (read, control, write) before the superstructure
  decides, so a decision acts one loop late. For a turret leading a moving shot that is up to about 2 cm of release
  error at 1 m/s [est]. Queen Bee splits the phases; the split goes to Kinetic as generic request G16.
- **Nothing moves in INIT.** Steps 9 to 13 send only zero drive power, the LED, and slow writes in INIT.
- **Every phase is wrapped** by `PhaseGuard` (section 7.4). No exception leaves the loop.
- **Release prediction uses the measured loop age:** the solver predicts the release at
  `t + (expected read-to-write time) + (command-to-release delay)`. The read-to-write time is a **logged input**
  (`Inputs.timing.readToWriteS`): step 3 copies the median of earlier loops' measured read-to-write times into it,
  step 4 logs it, and replay feeds the logged value back. `LoopTimer` itself stays diagnostics only (section 15).

### 5.2 Threads

| Thread | Touches hardware | Calls Kinetic | How its results reach the loop |
|---|---|---|---|
| OpMode loop (main) | Yes, the only one | Yes, the only one | Section 5.1. |
| SDK internals (Limelight poller, VisionPortal for the webcam, event loop) | Their own devices | No | Step 3 copies the latest result; the copy is a logged input. [VERIFY Limelight3A threading in SDK 12.0] |
| Kinetic server | No | (Kinetic's own) | Tunable changes are seen by the tuning diff in step 3 and logged. Stops in competition mode (`INTEGRATION.md` 3(g)). |
| `ComputeWorker` (Queen Bee, explicit priority, see below) | No | Only `KineticPathfinder` and `KineticTrajectoryGenerator`, one instance owned by the worker, after the G22 thread check | A `Mailbox` (lock-free triple buffer with sequence numbers). Step 3 copies a fresh result into `Inputs.worker`, which is logged. |
| `LogWriterThread` (Queen Bee) | SD card only | No | None (output only). Drops and counts records if it falls behind; never stalls the loop. |

**The compute worker.** One job at a time, by priority: (1) a Mode 1 plan (section 11.2) or a TeleOp spot, park, or
advisor job; each job carries its own immutable copy of every input it reads (the snapshot, and the planner
tunables and `RatesTable` values copied into the `PlanJob` at post time; the shot rebuild's input block; the
advisor's inputs), so the worker never reads `TuningShadow` or any main-thread object while it runs; (2) a live path re-plan (`PathService`, section 11.1); (3) **lowest:** a practice shot-surface rebuild,
in chunks of one elevation row with a cancel flag checked between rows, never started or continued while AUTO or
TeleOp is RUNNING (the one rebuild rule, 9.3). The RK4 shot check is never a worker job: it stays on the main thread,
or moves to its own verify lane (9.1). Every request carries a sequence number and the **predicted end pose** it was
planned from (for a plan posted at task start, the task's predicted end state, `AUTO-PLANNER.md` 8.5). The main
thread drops a result that is older than the newest request of its kind, or whose planned-from pose is more than
`STALE_POSE_IN` 4 in [TUNE] from the live pose when the result is used.

**Worker thread priority.** The worker is created with an explicit priority: Android's normal priority, or one step
below the OpMode thread, never `THREAD_PRIORITY_BACKGROUND` (on Android 7 that can move the thread into the
background CPU group, where it may be starved) [VERIFY on SDK 12.0: the OpMode thread's own priority, and the worker's
CPU group read from `/proc/self/task/<tid>/cgroup`]. FieldLab FL-02 checks the group and measures GC pauses with the
real SDK and the Limelight running; `QbHubBenchmark` times plans with the full loop running, not alone.

**Kinetic on the worker (live planning): the one pathfinder rule.** The final `INTEGRATION.md` 3(c) supports live
on-robot planning with `KineticAuto.pathfindTo(x, y, rotationDeg)` and `KineticPathfinder`. Each call builds and
allocates a grid of about 71 x 71 cells, runs A*, and fits curves, so one call can take tens of ms on the hub
(request G21 asks for grid reuse), and thread safety rests on one instance per thread (request G22). The rule, the
same in `KINETIC-PLAN.md` 16.6, `AUTO-PLANNER.md` 10.2, and `PORT-MAP.md` 3.5 and 14.4:

1. **While AUTO or TeleOp is RUNNING, the pathfinder never runs on the OpMode thread.** TeleOp assists and AUTO
   re-plans use the worker, or the stored leg library (`LegGraph`, `RoadPlanner` cache) when the worker is not
   allowed or is late.
2. **INIT only on the main thread** (one call per request, never per loop; its allocation is an INIT allocation).
3. **The worker is allowed after two gates:** the G22 thread check (a JUnit test that runs two instances on two
   threads against a single-thread golden), and FieldLab FL-03's per-use deadline: a use is allowed live only if the
   hub p99 call time with the full loop running is under that use's deadline (AUTO re-plan 150 ms, the planner
   fallback time; TeleOp assist 250 ms [est, TUNE]). Otherwise that use takes the cache.
4. **Allocation:** a worker pathfinder call allocates (the grid). It has an explicit allowance, ratcheted like
   Kinetic's mechanism control (`TEST-PLAN.md` 3.6, `pathfinder-alloc.json`), and FL-02 measures the GC pauses it
   causes on the main thread. Every other worker job allocates 0 bytes.

Section 11.1 says what is planned live and what comes from the stored leg library.

**Determinism with a worker.** Replay never runs the worker: it feeds the logged `Inputs.worker` back at the logged
loop. The sim runs worker jobs inline and holds each result back by a delay sampled from FieldLab's measured hub
compute times for that job kind (seeded), so worker lateness shows up in the sim. Any timeout decision (for example
the planner fallback, section 11.2) is computed from logged inputs (the loop clock and the absence of a result), so
replay reproduces it.

### 5.3 What one bulk read covers

| Hub | In the bulk read (no extra cost) | Not in the bulk read (each costs its own transaction) |
|---|---|---|
| Control Hub | Turret Through Bore (via `frontLeft`'s encoder port), hood feedback (analog 2), visor feedback (analog 1), S3 laser (analog 0), left wall laser (analog 3), S2 break-beam (digital 3) | Pinpoint (I2C 3), S1 Color V3 (I2C 1), front REV 2m (I2C 2), hub IMU, battery voltage [VERIFY], motor currents |
| Expansion Hub | Flywheel, lift, intake, and indexer encoders and velocities; shovel feedback (analog 0); right (analog 1) and rear (analog 3) wall lasers | Motor currents |

Rules that follow: **jam and stall detection use encoder velocity against the command, never motor current** in
match OpModes (current reads are allowed only in Robot Check). The three goBILDA wall lasers are analog, so they are
free; only the front REV 2m costs I2C time.

### 5.4 Transactions per loop

| Item | Quiet loop (driving, turret tracking, flywheel idle) | Busy loop (shooting on the move while intaking, near a wall) | Rule |
|---|---|---|---|
| CH and EH bulk reads | 2 | 2 | MANUAL caching, cleared once |
| Pinpoint | 1 | 1 | Position and velocity in one read [VERIFY Pinpoint V2 transaction count] |
| S1 Color V3 | 0 | 1 | Every loop only while the intake runs forward |
| Paced I2C (front REV 2m status poll and range read, IMU, battery) | about 0.15 | about 0.5 (docking adds about 0.3) | Section 5.5; each REV 2m status poll and range read counted as its own transaction |
| Drive motor writes | 4 | 4 | Threshold 0.005 [est]; exact 0 always sent |
| Turret servo writes | 2 | 2 | 1 with the Y-signal lever |
| Flywheel and hood writes | about 0.5 | 2 | Targets snapped to small steps (hood 0.2 deg, wheel 0.2% [est]) |
| Intake, indexer, gate, lift, visor, shovel writes | about 0 | about 1.8 | Only on change |
| Keep-alive resend | 0.2 | 0.2 | One output every 5th loop, round robin (each output about every 1.5 s) |
| LED | rare | rare | Pattern change only, 5 Hz at most |
| **Total** | **about 10** | **about 14.5** | |

`TxCounter` counts these exactly on the robot. The sim IOs count with the same rules, so `TxBudgetTest` asserts the
exact count for every superstructure state on a laptop (a hard CI gate, section 18).

### 5.5 Paced I2C schedule

| Device | When | Slot |
|---|---|---|
| Pinpoint | Every loop | (not paced) |
| S1 Color V3 | Every loop while intaking; else off | (not paced) |
| Front REV 2m | Armed only when the pose says the front is within about 1 m of a wall or FLOWER and within about 15 deg of square [est]. **Non-blocking:** in the slot, read the result-ready (interrupt) status; read the range only when a new measurement is ready, then clear it. At most one range read per measurement period (about 33 ms [VERIFY]), so about every 2nd loop while docking and every 3rd otherwise; **never every loop** | loop mod 3 = 0 (docking: loop mod 2 = 0, with the battery and IMU slots moved to odd loops) |
| Battery voltage | Every 10th loop, low-pass 0.5 s for feedforward [VERIFY whether it is in the bulk data on SDK 12] | loop mod 10 = 1 |
| Hub IMU | INIT, then every 25th loop (heading cross-check, tilt check) | loop mod 25 = 2, shifted on a clash |

Rule: no two paced reads share a loop. Each I2C device sits alone on its bus; fast mode (400 kHz) where the device
allows [VERIFY the SDK call and each device's limit].

**The REV 2m (VL53L0X) can block.** The SDK's `getDistance` may wait inside the call until a measurement finishes
[VERIFY]. FieldLab FL-01 measures the real cost of one call, how long it blocks, and the register-level status poll
and range read. `TxCounter`, `TxBudgetTest`, and `tx-golden.json` count the true transactions (status poll plus range
read). If FL-01 shows the non-blocking path is not possible through the SDK's I2C API, the fallback is an analog front
sensor (a fourth goBILDA analog laser, free in the bulk read) [VERIFY with the user: a hardware change].

### 5.6 Writes

- `CachedMotor`, `CachedServo`, `CachedCrServo`: skip a write within the threshold of the last sent value; **always
  send an exact 0 in the same loop** (fault stops, G403 and G404 stops, the G407 intake stop, lift stops, gate
  closes); a round-robin keep-alive resends one output every 5th loop (counted in section 5.4).
- **No write cap and no deferral.** Every write the logic asks for (past the threshold) goes out in the same loop. A
  stop is never late.
- `SlowWriteQueue`: mode, PIDF, and direction changes (each costs about 4 to 8 ms, `notes-practice-autos.md` 5.1).
  At most one per loop, logged, never a stop (stops are plain power-0 writes). Mode setup happens once in INIT, and
  again after an Expansion Hub recovery (7.2), when every EH mode, PIDF, and servo PWM-enable is re-queued here.

### 5.7 Loop-time estimate and targets

Per-transaction costs are not measured on a hub yet. The sources give about 2 to 4 ms per transaction, with
`setPower` usually under 1 ms (`notes-practice-autos.md` 5.1). This design shows three cases [est, MEASURE in
FieldLab]:

| Case | Bulk read | I2C read | Write |
|---|---|---|---|
| Fast | 1.5 ms | 1.5 ms | 0.8 ms |
| Middle | 2.5 ms | 3.0 ms | 1.0 ms |
| Slow | 4.0 ms | 4.0 ms | 2.0 ms |

Compute on the main thread (hub p95 [est]; JUnit times laptop runs and multiplies by the measured hub factor):

| Section | Match (competition mode) | Practice (laptop connected) |
|---|---|---|
| Inputs bookkeeping, tuning diff, log record | 0.3 ms | 0.3 ms |
| Fusion | 0.3 ms | 0.3 ms |
| Game model, rule guards, health | 0.1 ms | 0.1 ms |
| Intent (bindings or command tick) | 0.2 ms | 0.2 ms |
| Shot solve (surface lookups, vector solve, RK4 runs A and B) | 1.0 ms | 1.0 ms |
| Superstructure and clearance | 0.3 ms | 0.3 ms |
| Pedro follower | 0.8 ms [VERIFY] | 0.8 ms |
| Mechanism controllers | 0.4 ms | 0.4 ms |
| Driver Station text (5 Hz, one reused `StringBuilder`) | 0.1 ms | 0.1 ms |
| Kinetic publishing (`Kinetic.inputs` slices, topics, 10 Hz adapters) | 0.1 ms | 1.5 ms [VERIFY against INTEGRATION.md] |
| **Total** | **about 3.6 ms** | **about 5.0 ms** |

Loop period = transaction time + compute (no sleep):

| Loop | Fast | Middle | Slow |
|---|---|---|---|
| Quiet (about 10 transactions) | about 14 ms | about 19 ms | about 30 ms |
| Busy (about 14.5 transactions) | about 18 ms | about 26 ms | about 42 ms |

**Targets for a match, measured on the hub over a whole practice match:**

| Measure | Gate target (must meet) | Stretch target | Alert |
|---|---|---|---|
| Loop period p50 | 20 ms or less | 15 ms or less | |
| Loop period p95 | 28 ms or less | 22 ms or less | |
| Any single loop | 40 ms or less | | `LOOP_OVERRUN`; the loop's transaction list is logged; the fire gate refuses the next shot (section 9.4) |
| Compute p95 (steps 5 to 12 and 15) | 4 ms or less | | Per-section budgets above |

The middle case meets the gate targets (19 ms quiet, 26 ms busy). The slow case does not (30 ms quiet, 42 ms busy):
**if FieldLab measures the slow case, the levers below become required, not optional.** The stretch targets (from
`notes-practice-autos.md`) need levers 1 to 3 even in the middle case.

Levers, in order:
1. **One signal for both turret servos** through a Y lead into two Servo Power Module channels: one write instead of
   two every loop, and a free servo port [VERIFY with the user and the wiring plan].
2. Raise the drive write threshold while Pedro follows a path (powers change smoothly there).
3. Pace I2C harder: the front REV 2m only while docking, the IMU every 50th loop.
4. Move actuators that change every loop onto the Control Hub when the wiring plan is revised [est].
5. Webcam pipeline only while collecting (VisionPortal costs hub CPU; the Limelight does not).
6. Last: an asynchronous hardware library, only if it passes the replay-parity test [VERIFY with SDK 12.0].

## 6. The hardware layer and how the sim and replay swap in

### 6.1 The IO pattern

```java
// io/TurretIO.java (pure Java)
public interface TurretIO {
    void updateInputs(TurretInputs in);   // fill from hardware, a sim plant, or a log record
    void applyOutputs(TurretOutputs out); // send (hardware), integrate (sim), or record only (replay)
}
public final class TurretInputs {         // plain fields, reused every loop, no allocation
    @KineticInput(units = "counts") public long rawCounts;   // annotation shape [VERIFY against INTEGRATION.md]
    @KineticInput(units = "counts/s") public double rawCountsPerS;
    public boolean connected; public long sampleNs;
    public void write(LogRecord r) { ... } public void read(LogRecord r) { ... } // fixed layout, no reflection
}
```

Rules:
- Inputs hold raw readings, a `connected` flag, and a sample time where it matters (Limelight capture time, wall
  sample time, Pinpoint read time). Unit conversion happens in the subsystem, so replay re-runs it.
- `Kinetic.inputs(group, inputs)` publishes them (INTEGRATE, pinned; ships in 1.10.0 [VERIFY against ROADMAP.md]).
  It reads fields by reflection, so its per-call cost and allocation are not known [VERIFY against INTEGRATION.md]:
  Queen Bee publishes one IO group per loop in rotating slices, measures it on the hub, and counts it in the
  practice allocation budget (section 18). The input log never uses reflection: each class has explicit
  `write` and `read` methods, and `InputsRoundTripTest` checks every field.
- Outputs are what the logic asked for; the hardware IO's cache decides whether to send.
- **Hardware IOs catch every SDK exception,** set `connected = false`, count the fault in `Faults`, and never throw.

### 6.2 IO list

| IO | Devices (from the CAD config; ports [VERIFY] until CAD approval) | Sim version models |
|---|---|---|
| `HubIO` | Both hubs: bulk cache control, battery voltage, link health | Battery sag under load; link loss on demand |
| `DriveIO` | 4 x 5203 312 rpm, CH motors 0 to 3, power only | Mecanum plant with the real wheel positions (spin center 47.5 mm behind the footprint center), motor curves, traction limit |
| `OdometryIO` | Pinpoint (CH I2C 3), 2 four-bar pods (offsets CHANGING with R19 b) | Pod kinematics, slip and scale noise, Pinpoint status |
| `ImuIO` | Hub IMU | Heading drift and noise; tilt from acceleration |
| `TurretIO` | 2 continuous 25-4 servos (CH servo 0 and 1); Through Bore through `frontLeft`'s encoder port | Servo speed curve (about 300 deg/s [est]), backlash, hard stops at -200 and +200 deg, encoder reset on demand |
| `ShooterIO` | Flywheel 5203 1:1 (EH motor 0, encoder 0), HTD5 16T:24T to the main shaft per CAD [VERIFY: spec says 1:1]; hood Axon (CH servo 2) with feedback (CH analog 2) | Flywheel inertia, ball-load dip; hood servo lag |
| `LiftIO` | 5203 13.7:1 (EH motor 1, encoder 1), 4.81 counts per mm [VERIFY] | Carriage mass about 3.4 kg [est], belt, stops at 0 and 150 mm |
| `IndexerIO` | 5203 3.7:1 (EH motor 3); gate 25-4 continuous crank (CH servo 3, plain 5 V port, no phase sensor); S1 Color V3 (CH I2C 1); S2 break-beam (CH digital 3) | Ball positions on the path, crank phase, S1 colors, S2 edges, jams |
| `IntakeIO` | 5203 5.2:1 (EH motor 2); visor Axon (CH servo 4) with feedback (CH analog 1); S3 laser (CH analog 0) | Capture zone, roller float, visor height |
| `ShovelIO` | Shovel Axon (EH servo 0) with feedback (EH analog 0) | Tilt angle, ball drain into the intake |
| `WallSensorIO` | Front REV 2m (CH I2C 2); left (CH analog 3), right (EH analog 1), rear (EH analog 3) goBILDA 3124, all on side midlines, 25 deg cones | Ray cast in the cone against walls, robots, balls; nearest hit; dropouts |
| `LimelightIO` | Limelight 3A (CH USB 3.0) on shooter plate L, 36 deg up, portrait | Tag visibility from the camera pose on the turret and lift, latency, frame rate, noise |
| `WebcamIO` | Front UVC webcam (CH USB 2.0) | Ball detections in the intake view (later milestone) |
| `LedIO` | goBILDA RGB indicator (CH servo 5) | Records the color |
| `GamepadIO`, `MatchIO` | Driver Station gamepads; OpMode timer; alliance | Scripted driver (`SimDriver`); sim clock |

### 6.3 Parts: one robot, four worlds

```mermaid
flowchart LR
  R["Robot (one class)"] --> P{"Parts"}
  P --> H["HardwareParts: real IOs from the generated Ports"]
  P --> S["SimParts: sim IOs over one SimWorld"]
  P --> RP["ReplayParts: IOs fill from a WPILOG, outputs recorded for comparison"]
  P --> F["FakeParts: scripted IOs for unit tests"]
  H --> HW["Control Hub and Expansion Hub"]
  S --> W["SimWorld: 2 ms physics, game model, referee, faults"]
  RP --> L["Logged inputs, including worker results and tuning changes"]
```

`Robot` takes a `Parts`, a `Clock`, and a `KineticPort` (the real Kinetic calls, or a counting fake; it was named
`KineticHooks` in earlier drafts). It never knows which world it runs in.

### 6.4 Pedro inside the IO seam

- `PedroLocalizerShim` implements Pedro's localizer interface and returns the Pedro pose view (section 8.2) from
  `RobotState`. It reads no hardware.
- `PedroDrivetrainShim` implements Pedro's drivetrain interface and writes the four wheel powers into
  `DriveOutputs`, so the write cache, the acceleration caps, the sim, and the transaction counter all see them.
- Then the same Pedro follower runs on the robot, in the sim, and in replay. [VERIFY the Pedro 3 localizer and
  drivetrain interfaces and that a follower can be built without a hardware map.]
- **First-week spike (M1):** run Pedro's follower on the desktop JVM. If it cannot run there, the sim uses a small
  sim-only follower and every sim result that depended on it is flagged; if Pedro cannot be separated from the
  hardware map on the robot, Pedro owns the four drive motors and its writes are counted by the transaction counter.
- **Pedro's time sources (part of the M1 spike).** List every `Timer`, `ElapsedTime`, `System.nanoTime`, and
  `System.currentTimeMillis` call in the pinned Pedro version. If Pedro lets a `Clock` be injected, inject Queen
  Bee's logged loop clock. If not, **Queen Bee never uses Pedro's `isBusy()` or Pedro's timeouts for a decision**:
  every leg ends on a Queen Bee condition computed from logged inputs (distance to the leg end, logged velocity, and
  the loop clock t), and Pedro's own timers only shape its output. `DeterminismTest` replays golden log g01 at 10x
  and 0.1x wall-clock speed and must give the same decisions (`TEST-PLAN.md` 5.2).

### 6.5 Turret encoder on a drive motor's port

The Through Bore reads through `frontLeft`'s encoder port, and an SDK or Pedro mode change, a Control Hub brownout,
or a hub reset can reset that counter [VERIFY]. So `TurretZero`:
- stores the zero as an **offset** from the raw count, never by writing the encoder to 0;
- watches for a raw jump to about 0 while the turret is still (by command and by the last velocity); a jump marks
  the zero INVALID (no turret power for aim, no turret shots, amber LED) and allows the re-home in section 7.3;
- carries the offset from AUTO to TeleOp in the `Handoff` static, written every loop (11.1), with no time expiry for
  the turret offset while the raw count stays continuous.

Counts: 8192 per encoder turn [VERIFY for the V2] times the 2.75 turret ratio gives **22,528 counts per turret turn,
62.58 counts per degree**. The ratio is applied only in `Turret`.

## 7. Health, faults, and degraded modes

### 7.1 INIT report

At INIT each enabled subsystem builds its IO. A missing device logs one plain line, its subsystem becomes a no-op, and
INIT never crashes. `HealthReport` sorts every finding:

| Level | Examples | Effect | Driver Station line |
|---|---|---|---|
| FATAL | No drive motors; no Pinpoint **at INIT** (a Pinpoint lost later is a runtime fault, 7.2, never FATAL) | Drive-only safe mode: sticks, robot-centric, everything else stopped; red LED. With no Pinpoint, AUTO runs only a timed LEAVE if the start spot allows [VERIFY with the user] | Names the device and the fix ("Pinpoint not found: check I2C 3 cable and config name") |
| WARNING | One mechanism missing or disabled; a wall sensor missing; saved shot tuning differs from the shot surface (section 9.3); webcam missing | That mechanism's goals are refused; everything else runs | Names it and the fix |
| PLACEHOLDER | Config values still LAYOUT, CHANGING, or [VERIFY] | None in practice; a "CAD approved" build refuses them | Count only, full list in Robot Check |

**Pit switch-offs (the one listed exception to the empty-snapshot rule).** `QbTuning` has one boolean per mechanism
(`DISABLE_LIFT`, `DISABLE_SHOVEL`, `DISABLE_WEBCAM`, ...). The pit crew sets one in Kinetic and saves it (saved
tunables stay active in matches, Kinetic risk R3), with no code edit. The pre-event rule says the saved tuning
snapshot must be empty or written to code; `DISABLE_` flags are the **only** saved values allowed to stay, by name.
The INIT report, the Driver Station, and Robot Check show every true `DISABLE_` flag in red, and the pre-match
checklist asks the drive coach to read them aloud. Any other saved value fails the pre-match check.

### 7.2 Runtime faults

| Fault | How it is detected | What the robot does |
|---|---|---|
| Any exception in a loop phase | `PhaseGuard` around each step of 5.1 | Logs once, raises an alert, drops **only that subsystem** to its safe output; if Pedro or the drive phase throws, the drive drops to sticks-only (the StarterBot's LEGACY loop guard) for the rest of the OpMode |
| **Expansion Hub lost** (RS-485 cable) or stale bulk data | EH bulk read throws or times out; or every EH encoder and analog value is bit-identical for 5 loops [TUNE] while an EH motor is commanded above a threshold; or the SDK reports the module not responding [VERIFY the SDK call] | `EH_LOST` and the EH quarantine below: lift, flywheel, intake, indexer, and shovel go to safe holds (goals refused; the hub's own comms watchdog stops its motors [VERIFY]; until it trips, the lift runs at its last power, which the lift's end-of-travel power limit below keeps safe); the lift zero becomes UNKNOWN; no shots (`EH_LOST` fire reason); drive and turret (both on the CH) keep working; red-amber LED; Driver Station "Expansion Hub lost: check the RS-485 cable". The robot never acts on zeroed encoders. **The probe-loop rule** (below) is the one rule for loop time while EH_LOST, the same in section 18 and in `TEST-PLAN.md` 6.7 and D4. When fresh data returns, the flywheel resumes and the lift re-zeros (7.3). |
| Turret zero lost (encoder jump, or the static lost after a Robot Controller app restart) | `TurretZero` jump watch; missing static at TeleOp INIT | Zero INVALID: amber LED, no turret shots; re-home after START (7.3) |
| Lift zero lost | EH reset; encoder jump | `LiftMachine` ZERO_UNKNOWN; re-zero after START (7.3) |
| **Pinpoint lost at runtime** (one rule; `LOCALIZATION.md` 6.2) | Status not READY over 0.5 s, frozen values (the same x, y, heading, and device counter for 5 loops while the drive is commanded), or a pod fault | Trust LOST; Pedro paths and field-relative assists stop; shots by camera-relative aim or driver presets; intake, feed, turret, hood, and wheel keep running; robot-centric drive with the IMU heading. When READY returns: re-seed (offset absorbs the reset, `est.reset`, first lock). Never FATAL |
| **Control Hub module reset or brownout** | The SDK module status if it exposes one [VERIFY], or the turret raw count and the Pinpoint pose both jumping to about 0 in the same loop, or the CH bulk read failing then recovering | `CH_RESET`: every CH cached output marked dirty (the next loop re-sends each one, zeros included); every CH motor mode, PIDF, and servo PWM-enable re-queued through `SlowWriteQueue` (5.6); I2C devices re-initialized one per loop (Pinpoint first, then S1, then the wall laser); the turret takes the arithmetic repair of 7.3; the Pinpoint takes the re-seed above; alert and LED. Most likely at START, so START staggers enables (below) |
| **S2 break-beam fault** | Stuck clear: an S1 pass followed by no S2 edge within 1.5 s while the indexer runs, twice in a row; or a shot's wheel dip with no S2 edge. Stuck blocked: blocked for over 3 s while the gate turned at least once [est, TUNE] | `S2_FAULT`: the count falls back to S1 passes and wheel dips with a conservative cap (intake stops at 3 held, not 4, G407); FLOWER picks are refused (they need a known-empty robot); alert and Driver Station line "S2 fault: count capped at 3" |
| **I2C device failing quietly** (Pinpoint, S1, wall laser) | Value-based, not just exceptions: Pinpoint status and frozen values (above); S1 all-zero or identical readings for 10 reads while the intake runs; a read slower than `I2C_SLOW_MS` 5 ms [est] | Per-device back-off: after 3 slow or failed reads in a row that device is read every 10th loop and alerts (`I2C_BACKOFF`); its consumers see stale inputs and degrade as listed in their rows. FieldLab FL-01 measures the cost of a failed I2C read with the device unplugged, robot on blocks |
| Gate crank out of phase or stuck | `GateCrank` timeouts (section 10.3) | Recovery step, then `GATE_FAULT` with no feeding until re-phased |
| Jam or stall (intake, indexer, lift, flywheel) | Encoder velocity under about 30% of the commanded speed for 0.25 s [est, TUNE] | Short reverse burst, retry, fault after 3 tries [TUNE] |
| Wall sensor blocked or failed | Readings much shorter than predicted, or no change for 1 s while moving | Rejected with a named reason; the sensor is skipped until it agrees again |
| Limelight dropout or latency spike | No new frame, or capture age over the limit | `NO_RECENT_FIX`: no shots that need a fix (the hand shot too, user decision; README A12); fusion coasts on odometry, walls, and contacts |
| Loop overrun | Loop over 40 ms | Alert, transaction list logged, next shot refused (`LOOP_OVERRUN`) |
| Low battery | Filtered voltage under about 11.5 V [est] | Alert; feedforward compensates; under about 10.5 V [est] shots refused (`LOW_BATTERY`) |

**EH quarantine (`HubBulk`).** A lost Expansion Hub must not cost a timeout on every read and write. On the first
throw or timeout of any EH transaction, `HubBulk` enters QUARANTINE: every per-loop EH read and write stops at once
(the EH `CachedMotor`, `CachedServo`, and `CachedCrServo` objects skip the call and count it), and the EH inputs are
marked stale. Once every 0.5 s (2 Hz [TUNE]), one probe (a single bulk read) goes out in the paced I2C slot of 5.5.
When a probe succeeds, `HubBulk` marks every EH cached output dirty (so the next loop re-sends each one, exact zeros
included), re-queues every EH motor mode, PIDF, and servo PWM-enable through `SlowWriteQueue` (5.6), and only then
leaves QUARANTINE.

**The probe-loop rule (one rule, everywhere).** The probe runs on the OpMode thread, so its cost is a blocking delay
during which the CH outputs (four drive motors, two CR turret servos) hold their last command. So the probe has a
hard cap, `EH_PROBE_MAX_MS`, set from FieldLab FL-01 (which measures one probe's cost with the RS-485 cable pulled,
robot on blocks) [VERIFY; start 25 ms est]:
- A probe loop (cause `EH_PROBE`, at most 2 per second) may run long, up to 40 ms plus `EH_PROBE_MAX_MS`.
- **If any probe takes longer than `EH_PROBE_MAX_MS`, probing stops** and the EH is treated as lost for the rest of
  the OpMode (`EH_LOST_FINAL`, Driver Station line). Every other loop while EH_LOST stays under 40 ms.
- The worst loop time used by the safety limits below is `T_WORST` = 40 ms + `EH_PROBE_MAX_MS` while EH_LOST, and
  40 ms otherwise.
- A side thread for the probe (the one exception to "only the OpMode thread touches hardware") is allowed only if
  FL-01 shows that a probe on another thread does not stall CH transactions; until then it is not used.

**Limits sized for the worst loop.** The CH outputs hold their last command for up to `T_WORST`, so:
- **Turret taper** (`KINETIC-PLAN.md` 11.2): the speed limit near either end is the smaller of the braking limit
  `sqrt(2 x brake x distance to the soft limit)` and `(distance to the hard stop - 2 deg) / T_WORST`. With the soft
  limit at 190 deg and the hard stop at 200 deg, that is at most 200 deg/s at the soft limit in normal loops and
  about 120 deg/s while EH_LOST [est, with `EH_PROBE_MAX_MS` 25].
- **Lift end-of-travel power limit:** within 20 mm [TUNE] of either end, the lift power is capped so that
  `speed x (T_WORST + the EH watchdog time [VERIFY])` is under the remaining travel minus 2 mm; the lift is on the EH,
  so while EH_LOST it holds its last power only until the hub's own watchdog trips, and the cap keeps that last power
  small near the ends.

**Staggered enables at START.** START is the likeliest brownout moment (drive, flywheel spin-up, and servos all draw
at once). So at START the outputs come on in order over 3 loops [TUNE]: loop 1 drive and turret; loop 2 the servos
(hood, gate, visor); loop 3 the flywheel ramp (spin-up current limited by its acceleration cap) and the intake.
Nothing is lost: AUTO's first leg needs only the drive and the flywheel pre-spin on the way.

### 7.3 Re-homing after START (never in INIT)

INIT never moves anything (user decision 16). After START only:
- **Turret, first without motion (arithmetic repair, always on).** When the raw count jumps to about 0 while the
  turret is still (by command and by the last velocity), the turret has not moved: the last raw count before the jump
  maps to the same angle. `TurretZero` sets `offset = offset - lastRawBeforeJump`, keeps the zero VALID, and logs
  `ZERO_REPAIRED`. No motion is needed.
- **Turret, with motion (only when the pre-jump angle is unknown,** for example the static was lost after a Robot
  Controller app restart, or the jump came while the turret was moving). `TurretRehome` turns the turret toward the
  -200 deg stop: fast (about 120 deg/s [TUNE]) to within 20 deg of the stop when the last known angle is trusted,
  then slow (about 20 deg/s, power capped [TUNE]); slow all the way when no angle is known. It detects the stall by
  encoder velocity and sets the offset there. Worst case [calc]: about 4 s from +190 deg (the soft limit) with a known angle (370 deg
  at 120 deg/s plus 20 deg at 20 deg/s), and up to about 20 s with no known angle (390 deg at 20 deg/s). It runs only
  while the shot path is clear of partners by the clearance map's turret bands and never during G403.
  **Default OFF** until the user answers decision 5: with the zero INVALID and the re-home off, there are no turret
  shots, the LED is amber, and the Driver Station shows "Turret zero lost: no turret shots; set the turret on its stop
  and run INIT confirm, or turn on the re-home (decision 5)".
- **Lift:** if the zero is UNKNOWN, a slow powered move down onto the bottom hard stop, stall by encoder velocity,
  zero there. The lift's acceleration-cap band uses the "lift up" cap until it is zeroed.

```mermaid
stateDiagram-v2
  [*] --> HandSet: robot placed, turret on the -200 deg stop
  HandSet --> Valid: INIT confirm (1 s hold), offset stored
  Valid --> Valid: raw jump to about 0 while still, arithmetic repair (last raw count known)
  Valid --> Invalid: raw jump while moving, or static lost
  Invalid --> Rehoming: after START, path clear, not in G403
  Rehoming --> Valid: stall on the stop, offset stored
  Rehoming --> Invalid: timeout or fault
  Valid --> Valid: AUTO to TeleOp Handoff (written every loop; no time expiry while the raw count is continuous)
  Valid --> Invalid: Handoff mismatch with reset evidence (raw near 0, or a jump the +/-200 deg range cannot explain)
```

## 8. Localization fusion (INTEGRATE `KineticPoseEstimator`; BUILD the camera chain and the range layer)

### 8.1 Design

The final `ROADMAP.md` (item 11) says INTEGRATE odometry plus vision with `KineticPoseEstimator` and BUILD only the
distance-sensor part, and Kinetic asked its beta robot to run the estimator in SHADOW and then APPLY. So the
estimator is Queen Bee's fusion. Queen Bee builds what Kinetic does not plan: the camera pose on a moving turret and
lift, the tag solve against the per-tilt HIVE tag map (G5), and the wall and contact corrections (G10). The full
spec is `LOCALIZATION.md`.

```mermaid
flowchart LR
  PP["Pinpoint pose and velocity"] --> OH["OdomHistory (1.5 s ring)"]
  IMU["Hub IMU"] -->|cross-check only| RL
  TU["Turret angle, lift height"] --> MH["MechanismHistory (turret and lift rings)"]
  LL["Limelight frame + capture time"] --> TUP["TagUpdate: camera pose at capture time, HIVE tag model, TagSolver, source gates"]
  OH --> TUP
  MH --> TUP
  HM["HiveModel: up cell, tilt state, tag poses"] --> TUP
  WS["4 wall sensors, median of 3 to 5"] --> RL["RangeLayer (BUILD): WallUpdate +/-30 mm, ContactAnchors; moves offset T"]
  CA["Contacts: start wall, FLOWER dock stop"] --> RL
  OH --> RL
  RL -->|"T applied to odometry"| EST["KineticPoseEstimator (INTEGRATE): addOdometry, addVision with std devs; SHADOW, then APPLY"]
  TUP -->|"solved robot pose, capture time, std devs"| EST
  EST -->|"APPLY: correction folded into T"| RL
  EST --> PU["PoseUncertainty: covariance for trust and the shot solver"]
  EST --> PV["PoseViews"]
  PU --> PV
  PV --> SV["Shot solver: best estimate, unslewed"]
  PV --> PE["Pedro: odometry plus slewed offset"]
  PV --> PL["Planner and assists: decision points only"]
  EST -->|"send(), practice only"| KD["Kinetic: Fused group, raw odometry trace"]
```

- **Backbone:** Pinpoint odometry, reset once at the INIT confirm and never written again (StarterBot rule); the
  start pose (nudged by a recent agreeing Limelight fix in INIT) lives in the offset `T`. Heading from Pinpoint; the
  IMU is a cross-check with the StarterBot's switch rule (5 deg plus 3% of the turn).
- **Fusion (INTEGRATE):** each loop `est.addOdometry(T o odometry)`, then at most one `est.addVision(x, y, h,
  capture, tags, range, area, sx, sy, sh)` with Queen Bee's solved pose and per-axis std devs (heading std 10 rad in
  XY mode, so heading is left alone). The best pose is `est.x(), y(), heading()`. The estimator's gates (age, buffer,
  order, spin, speed, area, tags 30 to 45, std devs, field bounds, rate, and JUMP with 3 recovery frames) run after
  Queen Bee's source gates.
- **SHADOW, then APPLY:** the best pose is the same in both modes; APPLY folds the estimator's correction into `T`
  so the range layer and the estimator share one offset. APPLY is turned on only after `ModeCompare` on the sim
  seeds and golden logs, `LocSimTest`, `ReplayParityTest`, and beta test LOC-B1 pass (`LOCALIZATION.md` 12.3).
- **`PoseUncertainty` (BUILD):** a 3 x 3 covariance at the robot's current position (process noise grows with
  distance and angle, not time), used for trust states, the wall and contact gates, and the shot solver, because the
  estimator has no covariance readback (request L-R1).
- **Limelight:** each fix is matched to the odometry pose at its capture time (`OdomHistory`) and to the turret angle
  and lift height at capture time (`MechanismHistory`), so the camera pose is right while the turret turns. Queen Bee
  solves the robot pose from the tag observations and `HiveModel`'s tag poses for the current tilt state, not from
  the Limelight's fixed field-map botpose (its botpose and MegaTag outputs are logged for comparison only). Heading
  from tags only with tags about 9 in or more apart.
- **Tag gates** (each rejection has a named `RejectReason`): `NO_TAGS`, `DUPLICATE`, `STALE` (capture age over about
  100 ms [est]), `TOO_FAR`, `OUT_OF_BOUNDS`, `TURNING_TOO_FAST` (about 90 deg/s [est]), `MOVING_TOO_FAST`,
  `TURRET_MOVING_TOO_FAST`, `TAG_ON_MOVING_CELL` (the HIVE is mid-tip or the tags fit no known tilt state), and the
  rest in `LOCALIZATION.md` 8.6; then the estimator's own reasons (`EST_<reason>`), JUMP at 0.30 m with 3 recovery
  frames.
- **Wall sensors** (user decision): a 1-axis update along the wall normal; median of 3 to 5 new samples; the ray
  within 10 deg of square; the predicted ray must not hit the HIVE, a FLOWER, or a robot; residual within +/-30 mm
  (no escape by default; README L1); a reading much shorter than predicted is `BLOCKED`. Clean range is about 179 mm
  (front and sides) with the official wall top [VERIFY W1]; they help near walls: the GARDEN, the LOADING ZONE,
  FLOWERs, and parking. Walls are not fed to `addVision` (`LOCALIZATION.md` 12.4).
- **Contact anchors:** strong 1-axis updates when the robot is known to touch something (start pose against the wall,
  nose-in FLOWER dock on the frame stop), confirmed by the drive stalling against it.
- **The HIVE tag map per tilt state** comes from FieldLab measurements on the StarterBot (section 17), stored in
  `data/fieldlab.json` as measured numbers.

### 8.2 What each consumer sees

| Consumer | Pose it gets | Why |
|---|---|---|
| Shot solver | Best estimate, unslewed, plus velocity, acceleration (0.1 s filter), fix age, and `PoseUncertainty` covariance | Accuracy matters more than smoothness |
| Pedro follower | Odometry composed with a **slewed** offset: at most about 2 in/s and 5 deg/s of correction [est, TUNE], scaled by the measured `dt` | Pedro never sees a jump, so paths never jerk |
| Planner and assists | Best estimate at decision points only | Re-plan on a jump over about 3 in [est], never every loop |
| Kinetic display | Raw odometry (`Field/OdomRaw`) and the estimator's own `Fused` group (practice only) | The gap between the two traces shows the drift |

## 9. The shot solver (BUILD, game- and robot-specific)

### 9.1 Data flow

```mermaid
flowchart TD
  PS["PoseState: pose, velocity, accel, fix age"] --> SI["ShotInputs (built once per loop)"]
  MS["Measured turret, hood, wheel, lift"] --> SI
  BQ["BallQueue head: POLLEN or NECTAR"] --> SI
  HV["HiveModel: our up-cell aim point, mid-tip flag"] --> SI
  SF["ShotSurface for the ball type (asset or swapped rebuild)"] --> SO
  TN["QbTuning: trims, delays, moving-shot caps"] --> SI
  SI --> SO["MovingShotSolver"]
  SO --> R1["1 Predict release: pose at t + loop age + command-to-release delay; launch point from turret angle and lift height"]
  R1 --> R2["2 Launcher velocity: robot velocity, plus robot yaw rate times the exit offset from the robot center, plus turret rate psiDot times (P minus the turret axis)"]
  R2 --> R3["3 For 7 (warm) or 16 (cold) launch angles plus 2 golden-section steps: needed ground velocity minus launcher velocity gives turret yaw, hood angle, exit speed; keep the most robust feasible angle"]
  R3 --> R4["4 RK4 checks (5 ms steps) with drag and spin: run A flies the command and sets a stored, rate-limited nudge; run B flies the measured states pushed to release and feeds the gate (SHOT-PHYSICS 9.6)"]
  R4 --> SOL["ShotSolution: turret, turret rate, hood, wheel speed, lift, release point, flight time, miss, confidence, refusal bits"]
  SOL --> AM["AimMachine setpoints"]
  SOL --> FG["FireGate: confidence and named reasons"]
  FG --> FM["FireMachine: one gate turn per ball"]
  SOL --> SV["ShotView: Shot topics, 2D track, landing circle, Shot/Arc3d (60 points)"]
  CR["CameraRelativeAim (fused pose untrusted, our HIVE tags in view)"] -.-> SO
```

- `BallSpec` holds each piece's mass, diameter, drag and lift coefficients (measured by the team's procedures);
  `FlightModel` is RK4 with drag and Magnus: the per-loop check at 5 ms (at most 250 steps a run, at most two runs a
  loop, so at most 500 steps), the desktop surface build at 2 ms, a hub practice rebuild at 4 ms, and the truth sim
  and `ShotFit` at 0.5 ms (`SHOT-PHYSICS.md` 6.2). `LaunchModel` is the dual-wheel launch with an efficiency per
  piece that depends on wheel speed and on the feed speed (so on the lift state), and the wheel slowdown per ball.
- **RK4 check placement:** on the main thread. If the hub benchmark shows the check over about 0.3 ms p95 even after
  its own levers, it moves to a dedicated verify lane (its own thread, never queued behind a plan or a rebuild), and
  the fire gate accepts a result only if it matches the current solution after being pushed forward by the logged
  turret rate (`SHOT-PHYSICS.md` 9.6). Worst loop: an UNKNOWN head on a cold start (63 lookups, cap 72; 500 RK4
  steps; about 0.92 ms; run A skipped on the UNKNOWN path, one run B per piece; lift advice skipped on cold or
  UNKNOWN loops), scenario `busy-shot-unknown-cold` (`SHOT-PHYSICS.md` 14).
- **Camera-relative fallback:** when the fused pose is untrusted but our HIVE's tags are visible, `CameraRelativeAim`
  aims from the camera-relative cell position (tag-to-cell offset from `HiveModel`). The fire gate then needs a
  higher confidence [TUNE].
- The flight-time Newton solver stays only as a JUnit cross-check.

### 9.2 Budget

Typical loop about 0.75 ms on the hub [est]: surface lookups and the vector solve, RK4 runs A and B (at most 500
steps together), the P(make) integral, and the fire gate. The true worst loop is an UNKNOWN head ball on a cold start
(63 lookups, 500 steps, about 0.92 ms [est]) and fits the 1.0 ms budget because run A and lift advice are skipped on
that path (`SHOT-PHYSICS.md` 14). `CpuBudgetTest` checks both, with scenarios `busy-shot-intake-wall` and
`busy-shot-unknown-cold`.

### 9.3 The shot surface and saved tuning

- Built on the desktop at build time by the Gradle task `buildShotSurface` from `QbConfig` plus the shot-model values
  in `QbTuning`, written to `assets/queenbee/shot-pollen.bin` and `shot-nectar.bin` with a header holding a hash of
  every input value **and the input values themselves**. The solver always uses the values stored in the surface it
  is using, so the surface and the solver can never disagree.
- Live shot tunables (Cd, CL, efficiencies, spin factor) are `whileRunning = true` in practice. A change, or a hash
  mismatch at INIT, posts a rebuild to the worker. **Auto-fire stays off until the new surface is swapped in** at a
  loop boundary; the swap (surface hash, loop index) is a logged input, so replay swaps at the same loop.
- **With `MATCH_LOCK` on, a mismatch is a WARNING, never FATAL.** The robot uses the committed asset (complete and
  JUnit-checked) and shows "Saved shot tuning not applied: write it to code or clear it". Scoring stays on. (One stale
  saved tunable must not turn the robot into a drive-only robot in a match.)
- **If INIT ends before a practice rebuild finishes,** the robot keeps the committed asset, keeps auto-fire off for
  the rebuilt values, and swaps when the rebuild finishes; AIM_ASSIST and MANUAL shots stay available.
- **The one rebuild rule** (also `SHOT-PHYSICS.md` 8.2 and `TEST-PLAN.md` 3.7): the robot never needs a rebuild to
  run; the committed surface always loads. A practice rebuild (never under `MATCH_LOCK`) runs on the worker at the
  lowest priority, one elevation row per chunk with a cancel flag between rows, and **only while no AUTO or TeleOp
  OpMode is RUNNING** (during an OpMode's INIT wait, or inside `QbShotCalibration`). START cancels it; the old surface
  stays in use and the next INIT resumes at the first unfinished row. The estimate is 15 to 30 s on the hub [est];
  FieldLab measures it (`shared/bench`) [MEASURE], but the number no longer decides the rule.
- **Rebuild triggers:** only Cd, clScale, spin decay, spinEta, mass, diameter, the event air, and a spin-ratio change
  over 0.003 rebuild the surface; launch efficiencies, hood and turret offsets, and trims act after the lookup.

### 9.4 The fire gate

A 0 to 100 confidence (geometric mean, so any zero blocks) with one logged `FireReason` per failed term:
`NO_SOLUTION`, `MISS_TOO_BIG`, `WHEEL_NOT_AT_SPEED`, `TURRET_OFF_TARGET`, `TURRET_CLAMPED`, `HOOD_OFF_TARGET`,
`ZERO_INVALID`, `NO_RECENT_FIX`, `TOO_FAST`, `TURNING_TOO_FAST`, `ACCEL_TOO_HIGH`, `LIFT_MOVING`, `NO_BALL_STAGED`,
`HIVE_TIPPING`, `OUTSIDE_ENVELOPE`, plus `LOOP_OVERRUN` (last loop over 40 ms), `SURFACE_REBUILDING`, `EH_LOST`,
`GATE_FAULT`, `LOW_BATTERY`, `HOLD_FIRE` (driver veto), `RULE_LOCK` (G410, G417), `UNCALIBRATED` (auto-fire before
calibration stage C2), and `VERIFY_STALE` (only if the check moves to its own lane). `NO_SOLUTION` carries a
`NoShotReason` sub-reason; `RULE_LOCK` carries `FLOWER_PATH_CONFLICT`; `NO_BALL_STAGED` carries `TYPE_UNKNOWN` (an
untyped ball whose two piece checks do not both pass, `SHOT-PHYSICS.md` 9.9).

Shoot on the move starts at about 0.5 m/s and 60 deg/s [est] and rises in 0.25 m/s steps from logged hit rates. In
TeleOp AUTO_SCORE, this gate is the trigger.

### 9.5 FLOWER target

Only the seated NECTAR lob, behind `FLOWER_LOB_ENABLED = false` until the official Q&A answers (`notes-rules.md`),
and hard-locked until the 1:00 chime plus about 1.0 s (G410).

## 10. Superstructure

### 10.1 Goals, not buttons

Drivers and AUTO tasks ask for one goal per loop through `Requests`. The button for each goal comes from one table
only: the `Bindings` table in `PORT-MAP.md` 6.2 (generated into `Bindings`, the booklet, and `Kinetic.controls`). This
file names buttons only as examples. Holds, not toggles: in TeleOp the goal falls
back to the mode's default the moment the button is released. Priority when two are asked at once (StarterBot rule,
kept): jam handling beats SCORE beats PARK beats FLOWER beats COLLECT.

| Goal | Who asks | What it means |
|---|---|---|
| IDLE | Default in INIT and after faults | Everything safe; turret holds where it stands if zeroed |
| COLLECT | RB hold; AUTO COLLECT task | Intake and index until 4 held (G407), then HOLD; the intake slows for the last ball |
| HOLD | Default with balls in TeleOp | Intake stopped, balls staged, aim tracks, flywheel pre-spins |
| SCORE | Automatic in AUTO_SCORE; RT hold; AUTO SHOOT task | Aim, then fire one ball per passing gate check, re-solving per ball type |
| FLOWER | LT hold (the element assist: FLOWER only until the user answers decision P1, then the nearest of FLOWER, GARDEN corner, and LOADING ZONE, `PORT-MAP.md` 6.2.1); AUTO FLOWER_PULL task | Nose-in dock, shovel INSERT, DRAIN, STOW (empty robot only) |
| PARK | D-pad down hold; AUTO PARK task | Lift down first, shovel stowed, drive to the park spot |
| EJECT | Y, B, A, X holds (the StarterBot's reverse buttons) | Reverse the named mechanism |
| MANUAL | TeleOp MANUAL mode | Direct presets; interlocks still on |
| CHECK | Robot Check OpMode | One step at a time, power clamped to 0.6 |

### 10.2 Five sub-machines

Each starts from safe defaults every loop and overrides only what its state names (the user's house rule). Handovers
happen on measured state, never on timers alone; every wait has a timeout.

| Sub-machine | States | Moves on |
|---|---|---|
| `IndexMachine` | EMPTY, COLLECTING, TYPING, STAGING, HOLDING(n), REJECT, JAM_CLEAR | **S2 is the count authority** (balls stop at the gate); S1 gives only the type. S1 sees a fast POLLEN for only about 10 ms at 2.89 m/s surface speed [est], so about half the balls could stay UNKNOWN. **Typing recovery:** the indexer slows to `TYPE_SPEED` [TUNE] while a ball crosses S1 (TYPING), and a second S1 sample is taken when the ball stops at the gate position P1; a ball still UNKNOWN is fired only when both piece checks pass (`SHOT-PHYSICS.md` 9.9). REJECT on opponent NECTAR at the mouth (G408); JAM_CLEAR on encoder velocity against command |
| `AimMachine` | STOWED, TRACKING, READY, BLOCKED | TRACKING while the turret zero is valid and a ball is held (or SCORE is asked); READY when turret, hood, wheel, and lift are inside their bands |
| `FireMachine` | IDLE, FEED_ONE, RECOVER, DONE, ABORT | FEED_ONE runs one gate crank turn (10.3); the S2 edge plus the wheel dip mark the shot; RECOVER waits for the wheel band; ABORT the moment the gate fails |
| `ShovelMachine` | STOW, DEPLOY, DOCK, INSERT, DRAIN, RETRACT, FAULT | DOCK hands `DockController` a nose-in target (last 80 mm at 0.2 to 0.25 m/s); INSERT level on its hard stop; DRAIN tilts (about 10 deg, tunable 4 to 16) and waits for S2 counts; refuses unless the robot holds 0 balls (TU13 CONTROL is transitive, so all 4 FLOWER POLLEN count toward G407) |
| `LiftMachine` | DOWN, MOVING, UP, ZERO_UNKNOWN, REZERO | Moves only with the shovel stowed and no ball between S2 and the wheels |

`BallQueue` keeps up to 4 typed balls in physical order (POLLEN, NECTAR, UNKNOWN) with entry time and source; the
webcam adds the opponent-NECTAR guard. `heldCount` (per element) and `launchCount` go to Kinetic's game-count roles.

### 10.3 The gate crank (no phase sensor)

The gate is a continuous 25-4 servo on CH servo 3 (a plain port), turning a 34 mm Scotch-yoke crank **one full
360 deg turn per ball**. Nothing senses the crank phase, and the indexer motor's encoder says nothing about it.
`GateCrank`:
- **Estimates the phase** open-loop from the commanded speed and a calibrated servo rate (degrees per second at the
  command, measured in the gate tuning OpMode and logged) [TUNE].
- **Re-phases on every S2 edge:** the ball leaving the gate happens at a known crank angle [MEASURE on the bench], so
  each shot resets the estimate.
- **Timeout:** if no S2 edge arrives within about 1.5 times the nominal turn time (nominal about 0.35 s per POLLEN,
  0.5 s per NECTAR [est]), the shot is marked suspect.
- **Recovery (clears a half-open gate):** (1) finish the remaining estimated turn at a slow rate, because a full
  Scotch-yoke turn always returns the finger to closed; (2) if S2 still shows no edge and a ball is still staged,
  reverse the indexer briefly and retry one feed; (3) then `GATE_FAULT`: no feeding, alert "Gate stuck: run Gate
  Re-phase in Robot Check". The Robot Check step lets the pit crew turn the crank by hand to its marked closed
  position and confirm.
- **Unknown phase after an app restart:** the first feed runs with a longer timeout and its S2 edge sets the phase.
- A sensed crank (an Axon with analog feedback in place of the 25-4, like the hood and visor) would remove all of
  this; that is a hardware choice for the user [VERIFY with the user].

### 10.4 Interlocks (one class, each refusal named and logged)

| Interlock | Rule |
|---|---|
| Turret zero | No turret aim power and no shot without a valid zero; amber LED. Hand-set on the -200 deg stop before AUTO, confirmed in INIT with a 1 s hold; no motion in INIT. |
| Turret travel | **Not `continuous()`**: `softLimits(-190, 190)`, setpoints unwrapped by `TurretWrap` into the -190 to +190 range so the turret never takes the "short way" across +/-180 deg into a stop or through the cable wrap; speed tapered for `T_WORST` (7.2). `TurretWrapTest` checks it. |
| Ball count | S2 is the count authority; with `S2_FAULT` (7.2) the cap is 3 and FLOWER picks are refused. |
| FLOWER pull | `FLOWER_PULL_ENABLED` (rule flag, **off** until the G418 Q&A answer and the shovel bench test both pass): FLOWER_PULL tasks, the LT element assist's FLOWER target, and Mode 2 FLOWER tails are dropped; AutoSelector and the booklet show which routes lose their FLOWER tail. |
| Fire gate | Every term logged on its own (9.4). |
| Lift moving | No feeding; acceleration caps use the more careful of measured and target height. |
| Shovel out | Lift DOWN; turret kept out of clearance-map cells that cross the shovel [VERIFY pairs from CAD]. |
| Possession | At 4 held the intake stops and the mouth closes (G407); FLOWER picks need an empty robot. |
| Match phase | No powered motion in the transition (G403); everything stopped at 0:00 (G404), with a margin for robot-clock lag [VERIFY]. |
| HIVE mid-tip | No shots while our HIVE is tipping; intake off near the HIVE in the fall window (G409). |
| Targets | Only our own up CELL (G417); NECTAR into a FLOWER only after the 1:00 chime plus a margin (G410). |
| AUTO half | AUTO keep-outs keep the footprint on our half with a 0.5 in margin (G402). |
| Expansion | Shovel and lift limits in code beside the hard stops (R105 needs physical limits; code limits are extra). |
| Missing or faulted device | `DegradedModes` allows only the goals that do not need it (7.2). |

### 10.5 Clearance map (from the CAD)

The 9143-A method: the CAD checker generates a table of allowed (lift height, turret angle, hood angle, shovel pose,
visor pose) cells with a margin, emitted as `generated/ClearanceMap`. Two clamps run every loop, each reading the
other mechanism's measured position; table walks fail closed. Tests: every legal move pair, mid-move interrupts on a
stepped clock, and a fuzz test that no output ever enters a forbidden cell. BUILD (robot-specific).

## 11. AUTO

### 11.1 Shared pieces

- **AutoSelector (BUILD; stays useful after G13):** the gamepad in INIT picks alliance, start spot, mode (1 or 2),
  route (Mode 2), partner answers (Mode 1), and per-task off switches, shown on the Driver Station; it calls
  `KineticAuto.load` and `setAlliance` only so the app shows the same choice. It never reads a Kinetic chooser
  (they return defaults in competition mode, bug B1). It refuses to arm only for a route error or a missing
  Pinpoint (a missing camera for a camera-decided route counts as a route error). **With an invalid turret zero it
  arms in a degraded mode:** SHOOT tasks are dropped from the menu, LEAVE, COLLECT, and PARK still run, and the
  Driver Station shows "Turret zero invalid: AUTO without shots".
- **Live path planning (INTEGRATE Kinetic's planner, on the robot):** the user's answer is that Kinetic plans paths
  on the fly. `PathService` calls `KineticPathfinder.find` (or `KineticAuto.pathfindTo`) for every re-plan and for
  goals that are not stored nodes: a spill cluster, a seen ball group, a detour around a blocked partner. Partner
  avoidance (BUILD, `ROADMAP.md` item 2): each re-plan builds a `KineticProject` with the static keep-outs plus a
  `KineticKeepOut.circle` at the partner's live or declared pose. Where it runs: the one pathfinder rule of 5.2
  (never on the OpMode thread while RUNNING; INIT only on the main thread; the worker after G22 and FL-03's per-use
  deadline; otherwise the library below).
- **Leg library (cache and fallback, built on the desktop):** a Gradle task runs the same `KineticPathfinder`,
  `KineticTrajectoryGenerator`, and `KineticCollision` **on the desktop** over about 24 key nodes per alliance (start
  spots, collect spots, shooting lanes, FLOWER docks, park spots) with keep-outs from `kinetic.project.json` (G402
  center line with a 0.5 in margin), and writes `assets/queenbee/legs.bin`: each leg's path and its time from the
  drive constraints (lift down and lift up). A hash of the project file and the drive constraints is checked at INIT.
  The planner's `TimingModel` reads leg times from it, and any live call that fails, times out, or is not yet allowed
  on the worker uses the stored leg instead.
- **Moves on the robot:** a live path or a stored leg goes through `KineticToPedro` (BUILD; request G3) to a Pedro
  Bezier chain (segment i to i+1 becomes `BezierCurve(anchor_i, next_i, prev_{i+1}, anchor_{i+1})` through
  `KineticFrames.toPedro`); short finishing moves (FLOWER dock, LOADING ZONE, park) use `DriveToPose` (approach angle
  plus a straight-in radius). Every leg ends on a Queen Bee condition from logged inputs, never Pedro's `isBusy()`
  alone (6.4).
- **Command layer (INTEGRATE):** AUTO tasks are `KineticCommands` trees (sequence, race, deadline, waitUntil) whose
  leaves set a superstructure goal and wait on a measured condition with a timeout (for example "SCORE until held is
  0, timeout 3.0 s"). Queen Bee's `TaskExecutor` ticks the tree in step 7 with `KineticCommands.setClock` driven by
  Queen Bee's clock. `KineticAuto.start` is not used, so no Kinetic drive call can fight Pedro. Named commands
  (`qb.collect`, `qb.score`, `qb.flower`, `qb.park`, ...) are registered with `KineticNamedCommands` so Auto Builder
  files can call them. If command trees allocate per tick, a small Queen Bee command core replaces them (BUILD,
  about 100 lines) [VERIFY against INTEGRATION.md].
- **Display (INTEGRATE):** `Kinetic.route(...).nominal()`, `routeStep`, and `Kinetic.targetPose`; candidates as
  `Auto/Candidates` and `Auto/CandidateScores` until G12.
- **Hand-off to TeleOp (`Handoff`):** final pose, turret offset and zero state, lift zero, **the last raw turret and
  lift encoder counts**, held balls, gate phase, and alliance in statics. **Written every loop** in step 16 (a few
  field copies, no allocation), so `stop()` is never needed to save it. `@Autonomous(preselectTeleOp = ...)` loads
  TeleOp. At TeleOp INIT the turret zero is kept unless there is **evidence of a counter reset**: a raw count near 0
  (within 50 counts) when the stored count was not, or a jump from the stored count larger than the +/-200 deg range
  can explain (over 25,000 counts). Small physical motion between OpModes (backlash or cable-wrap relaxation, a few
  degrees) is not a reset: the powered encoder tracked it, so the zero stays VALID. There is **no time expiry** for
  the turret offset while the raw count is continuous; the pose keeps the StarterBot's 30 s expiry (after that the
  pose is re-seeded at TeleOp INIT). The lift zero follows the same reset-evidence rule. Fault-matrix cases:
  "transition delay over 30 s" (turret zero kept, pose re-seeded) and "turret relaxed 2 deg" (zero kept).
- **`stop()` is non-blocking** (every OpMode): it sets outputs to zero, signals the log writer and the worker to
  finish, clears nothing Kinetic-related in AUTO (11.1 competition-mode rule, section 14), and returns. It never
  joins a thread, flushes, or calls fsync on the OpMode thread, so an SD-card stall cannot trip the SDK's
  stuck-in-stop restart (which would clear the statics).

### 11.2 Mode 1: the adaptive planner (BUILD, game-specific)

```mermaid
sequenceDiagram
  participant L as Main loop
  participant M as Mailbox
  participant W as ComputeWorker
  participant G as InputLog
  L->>M: PlanJob(seq n, pose, held balls, HIVE state, time left) at task start
  M->>W: wake
  W->>W: HorizonSearch over LegTable (at most 432 leaf sequences, 600-node pool)
  W->>M: PlanResult(seq n, plan, compute ms)
  L->>M: read once per loop (step 3)
  M-->>L: fresh result, or none
  L->>G: Inputs.worker logged (result or none)
  alt result fresh and pose close
    L->>L: next task from the plan when the current task ends
  else no fresh plan 150 ms after the task end, or the worker threw
    L->>L: PlannerFallback: score what is held, then park; or the Mode 2 next step
  end
```

- **Tasks:** SHOOT (spot or lane, volley size), COLLECT (GARDEN with the corner routine, a seen ball group, LOADING
  ZONE), FLOWER_PULL (shovel), WAIT_FOR_TIP (camera-decided, with a timeout), PARK; LEAVE is part of every plan.
- **Value:** expected points from the tip model (first AUTO cell about 6.7 points per POLLEN; later tips 2.5 per
  POLLEN and about 4.2 per NECTAR, so NECTAR first; 2 per ball left in the final up CELL) times a success chance from
  logged rates, divided by time from `TimingModel` (leg times plus mechanism times: spin-up, about 0.35 s per ball at
  the gate, about 3.1 s per FLOWER).
- **Search:** receding horizon, 3 tasks deep, `MAX_CANDIDATES` 6 and 1 chance split by default, so at most
  6 x 6 x 6 x 2 = 432 leaf sequences in a 600-node pool (`AUTO-PLANNER.md` 8.3), posted at the start of each task so
  the next decision is ready when the task ends; ties broken by a fixed task order, never by hash order.
- **Hard rules, not score terms:** a legal end of AUTO is always reachable (LEAVE done, parked, flywheel stopping,
  G404); G402, G407, G408, G410. A candidate that cannot reach PARK with the park margin is dropped.
- **Partner model:** INIT answers (partner start, tip time, lanes, park spot, and the time before which our 8th
  ball may not be fired). The patterns of StarterBot routes 30 and 31 (ranks 1 and 4 there) become partner presets
  for Mode 1 **and** generic Mode 2 routes M2-30 and M2-31 with the partner timing as INIT data and no team named
  (`AUTO-PLANNER.md` 15.1).
- **Re-plan triggers:** task end, missed pickup, blocked path (stall about 0.3 s [est]), pose jump over about 3 in,
  HIVE tipped, shot refused too long.
- **Never idle:** the fallback above runs if no fresh plan exists 150 ms [est] after a task ends, or the worker threw.
- **The one plan budget** (the same in `AUTO-PLANNER.md` 8.3 and `TEST-PLAN.md` 3.5 and 3.7): at most 600 nodes and
  432 leaf sequences per plan (exact count, `PlannerBudgetTest` and `OpCountTest`, hard); hub p95 100 ms per plan at
  F = 10, timed by `QbHubBenchmark` with the full loop running; laptop limit 100 ms / F = 10 ms p95 until FieldLab
  measures F; any plan over 150 ms (`PLAN_TIMEOUT_MS`) counts as late and the fallback runs. The wider search
  (`MAX_CANDIDATES` 8, 2 chance splits, 2,048 leaves) is allowed only after the hub shows p95 under 100 ms with it.
  The decision is a function of logged inputs, so replay reproduces it.

### 11.3 Mode 2: the ported StarterBot routes (BUILD the runner, INTEGRATE `.kpath`)

- Routes stay **Step-list data** (the skeleton's `RouteCatalog` becomes `RouteLibrary`), RED-written, BLUE by a half
  turn `(141.348 - x, 141.348 - y, h + 180)` in `RouteFlip`. Port order (`notes-starterbot.md`): 10 and 11, the 32
  pattern, 30 and 31 as generic partner-timed routes (partner tip time, lanes, park spot, and "no 8th ball before"
  as INIT data), 5, 3, the 18 and 12 patterns, 28 and 26.
- The same `TaskExecutor` runs each step as the same tasks Mode 1 uses, keeping the StarterBot RouteExecutor rules:
  the camera decides tip waits, not the clock; a failed step is skipped and the route still leaves and parks; hard
  stop at 30 s; pre-spin on the way.
- Legs can also be saved as `.kpath` files (INTEGRATE `KineticPath.parse`) so the Auto Builder draws and edits them.
  Whole routes as `.kauto` are not planned (G3 and G13 are BUILD, `KINETIC-PLAN.md` 0.1).
- **Under `MATCH_LOCK` only the APK copy of a route or `.kpath` is used.** In practice an SD-card copy may override
  it; INIT shows each route's hash, and the picker refuses to arm a route whose hash does not match the committed one
  while `MATCH_LOCK` is on.
- `RouteValidator` (start box G304, G402 margin, G407 count, park by 30 s with margin, timeouts on every
  camera-decided wait) and `RouteAnalysis` run in JUnit on every route, both alliances, plus a whole-route sim run.

### 11.4 Choosing the mode

The sim runs Mode 1 and Mode 2 for every start spot and partner preset (500 seeds each [est]). Mode 1 is the event
default only if it beats Mode 2 on both the mean score and the worst 10%. The table goes into the drive team booklet.

## 12. TeleOp and drive

| Mode | Aim | Fire | Driver |
|---|---|---|---|
| AUTO_SCORE (preferred) | Turret, hood, wheel, and lift track whenever a ball is held | **The robot fires on its own** when the fire gate passes; RT hold also drives to the best spot or lane | Drives, collects (RB), element assist (LT: FLOWER only until decision P1), park (D-pad down) |
| AIM_ASSIST (fallback) | Same tracking | Only while RT is held and the hard gates pass (lower confidence threshold [TUNE]) | Same |
| MANUAL (backup) | Presets; turret held at a fixed angle | RT fires the preset; D-pad steps presets (StarterBot Manual layout, `PORT-MAP.md` 6.2 and P4) | Everything by hand, interlocks on |

- Same layout as the StarterBot (user decision). Mode picked in INIT with a 1 s hold, shown on the Driver Station and
  the LED [VERIFY with the user: `controls.json` uses press toggles].
- **Hold fire:** AUTO_SCORE needs a veto the driver can reach (for example while a partner crosses the shot line).
  Proposal: LS press hold or D-pad left hold [VERIFY with the user]. FLOWER, park, and eject requests also hold fire.
- `Bindings` is the only class that reads gamepads; it is generated from the one Bindings table in `PORT-MAP.md`
  6.2 (the single source for every button), and generates the TeleOp mapping, `Kinetic.controls` labels
  (INTEGRATE), the booklet's controls page, and `BindingsTest` (no duplicate buttons per mode, holds not toggles).
- **Drive:** `PedroBridge` is the single drive owner (assists, AUTO) with the TeleOp mixer otherwise; then
  `AccelCaps` last: 0.328 g lift down and 0.284 g lift up (user decision; about 127 and 110 in/s^2 [est]), keyed to
  the measured lift height. A hard stick push (over 60% for 0.15 s) takes over from any assist. **AUTO uses the same
  caps by default**: `AccelCaps` limits Pedro's output in AUTO, and the leg times in `legs.bin` and the live
  trajectories are generated with the same limits, so the planner's times match what the robot does. The only open
  question for the user is whether to relax them in AUTO (decision 8).
- **Pedro tuning (INTEGRATE now):** Kinetic's Drive Tuning page tunes and validates a Pedro 3 follower through "your
  own follower" (more arrives in 1.10.0). CAD values seed the pod offsets; the tuner wins (StarterBot lesson).
- **Pedro adapter:** `KineticAdapters.pedro(follower)` is called at about 10 Hz, not every loop (it allocates boxed
  numbers, Kinetic risk R4), and skipped in competition mode, so it stays out of the match zero-allocation path.
- **Frames:** one field size, 141.348 in (3590.24 mm between the perimeter glass inner faces, a measured dimension),
  set in `kinetic.project.json`; `Kinetic.setFieldFrame("pedro")` once; every conversion (team, Pedro, Kinetic, FTC
  frames) goes through `FieldFrames` with known-answer tests, never Pedro's 72 in converter (Kinetic risk R2).

## 13. The CAD-fed config and tuning

```mermaid
flowchart LR
  CAD["CAD, concept, proposal files (local, read-only)"] --> EX["tools/qbdata/extract.py (local only)"]
  EX --> J["data/queen-bee.json: value, unit, source, hash, status"]
  MJ["data/measured.json (team measurements, win)"] --> EM
  FJ["data/fieldlab.json (measured)"] --> EM
  J --> EM["tools/qbdata/emit.py (CI-safe)"]
  EM --> QC["generated/QbConfig.java"]
  EM --> PO["generated/Ports.java, docs ports.md, robot config XML"]
  EM --> CM["generated/ClearanceMap.java"]
  EM --> KP["robot block of kinetic.project.json"]
  EM --> R3["robot3d.json POIs (Queen Bee's own model)"]
  QC --> SB["Gradle buildShotSurface and buildLegs"]
  KP --> SB
  QT["QbTuning (hand, @KineticTunable)"] --> SB
  SB --> AS["assets: shot surfaces, legs.bin (hash-stamped)"]
```

- `QbConfig`: `public static final`, units in names, one nested class per subsystem, a status mark per value (FINAL,
  LAYOUT, CHANGING, STALE, MEASURED). CI runs `emit.py --check` (the public repo has no CAD, so CI checks that the
  generated files match the committed JSON) and a generated invariants test (soft limits inside hard stops, positive
  ratios, unique ports, port counts, the start box, the turret sweep radius).
- `QbTuning`: every hand value (gains, shot-model inputs, gates, servo maps, thresholds, directions, caps at or below
  the user's ceilings, `DISABLE_` flags) as `@KineticTunable` fields with ranges and MEASURE, VERIFY, or TUNE marks;
  limits and geometry `whileRunning = false` [VERIFY against INTEGRATION.md]. Registered once with
  `Kinetic.tunables(QbTuning.class)` in `KineticSetup`.
- **Tuning changes are logged inputs:** `TuningShadow` keeps a primitive copy of every `QbTuning` field and compares
  them each loop (about 100 numbers, trivial cost); any change is logged with its loop index, and replay applies it
  at the same loop. A test fails if `TuningShadow` and `QbTuning` drift apart. This stays until Kinetic offers a
  tunable-change stream (generic request).
- **Open conflicts the generator must show, not hide:** flywheel belt 16T:24T in CAD vs 1:1 in the shooter spec; lift
  soft limits 2 to 148 vs 0 to 146 mm; the Limelight offset: the code constant is the user's 100 mm, and the CAD's 95.0 mm
  to the lens is shown as a conflict to measure (decision 7); Through Bore V2 counts; pod offsets (CHANGING with R19 b).
- **Robot 3D POIs:** `RobotPoints` reads offsets from `QbConfig`; once the pinned `KineticRobot.poi` (from
  `robot3d.json`) is wired, a JUnit test checks every POI against `QbConfig` within 0.1 in [est].

## 14. Kinetic integration map

Rows follow the final `INTEGRATION.md` and `ROADMAP.md` (2026-12-11) and the gap-to-tag table in `KINETIC-PLAN.md`
0.1.

**Pin.** Queen Bee copies the Kinetic library into `TeamCode/src/main/java/com/kinetic` from the local branch
`lib/qb-prerelease` at **commit 7128e3c (library tree 7eaa9c5)**: item/tpl 448b08c plus item/r3d's `KineticRobot`
(POIs from `robot3d.json`) plus item/dg's `TesterWatch`, `KineticDeviceTester`, and `KineticCore` files. The pinned
`VERSION` still says 1.8.3, so the copy is identified by its tree hash, not its version string. The copy uses only
`INTEGRATION.md` 2.4's command (`git archive` of the pin, a mirror with nothing added inside `com/kinetic`, never the
app's "Install/Update Kinetic"), and the pin is recorded **outside the mirror** in `kinetic.pin` at the project root
(`commit=`, `tree=`, the `VERSION` line, and an optional `sha256=`). `KineticManifestTest` follows the 2.5 pattern:
`versionAcknowledged()` and `copyMatchesPin()` (SHA-256 over sorted relative paths and CR-stripped file contents,
compared with `kinetic.pin`), so CRLF checkouts do not break it. Kinetic's license note lives in
`KINETIC-LICENSE.md` at the project root, not inside `com/kinetic`. Queen Bee re-copies whenever the Kinetic session
names a new commit; each re-pin runs the full test suite, replay parity on the golden logs, the `KineticSimHost`
check (19), and the beta re-test list. `INTEGRATION.md` 2.3 allows the copy to be public with the Queen Bee repo. It
replaces the skeleton's reflection bridge with direct API calls.

| Capability | Tag | Kinetic piece | Queen Bee side |
|---|---|---|---|
| Topics, groups, units, status, log, notify, marks, `Kinetic.loop()` timing | INTEGRATE (v1.8.3) | `Kinetic.topic` handles made once | `Publisher` with rotating slices; `Topics` is the one name table; marks on events only |
| `Kinetic.inputs`, `@KineticInput` | INTEGRATE (pinned; ships 1.10.0) | item/tpl | Every `XxxInputs` published in rotating slices; cost measured (6.1) |
| `@KineticTunable`, Write to code, live-tuning lock | INTEGRATE | `Kinetic.tunables`, `Kinetic.gains` | `QbTuning`; changes logged by `TuningShadow` |
| Controls labels and printed sheet | INTEGRATE | `Kinetic.controls` | Generated from `Bindings` |
| Game-count roles, BIOBUZZ pack, Practice Match clock | INTEGRATE | `heldCount`, `launchCount`, `scoreCount` | Fed from `IndexMachine`, `FireMachine`, `HiveModel` |
| Mechanism control and Mechanisms page | INTEGRATE | `KineticMechanismControl` LIFT, TURRET, FLYWHEEL, ROLLER; `KineticMechanismView` | Turret, shooter (group `Shooter`), lift, rollers; drawings of lift, turret, hood, shovel; motors in RUN_WITHOUT_ENCODER |
| Gravity offset in gains | INTEGRATE (pinned) | `KineticGains.gravityAngleOffset` | Not needed by the current mechanisms (the lift uses STATIC gravity); available if the hood or shovel ever needs it |
| Turret control | INTEGRATE | `KineticMechanismControl` TURRET, **not `continuous()`**, `softLimits(-190, 190)`, setpoints unwrapped by `TurretWrap` (10.4) | Queen Bee splits the one output into the two CR servos and feeds the Through Bore position from `frontLeft`'s port |
| Page tuning for a CR-servo turret whose encoder is on another device's port | BUILD (request G7) | Not planned; analog-servo wrist type is WAIT 1.10.0 (m3-wrist) | `opmodes/tuning/QbTurretTuning` drives the same `KineticMechanismControl` and records with Kinetic's graphs |
| Indexer mechanism type | BUILD (request G8, low priority) | ROLLER is INTEGRATE | ROLLER plus servo positions |
| Flywheel tuner, Shot session | INTEGRATE | Mechanisms tools | Make-rate tests; predicted miss and piece type in the note until G20, G2, and G6 |
| Two game pieces in shooter tools | BUILD (request G6) | Shot analytics WAIT 1.10.0 | Piece type in `ShotRecord` and the session note |
| Flywheel loop choice | INTEGRATE by default | FLYWHEEL volts loop | Decision D2: bench A/B against the hub's velocity loop; keep Kinetic's loop unless the A/B shows a clear win, because the Flywheel tuner and Shot session depend on it |
| Drive Tuning with a Pedro 3 follower | INTEGRATE now (more in 1.10.0) | Drive Tuning page, OpMode Kinetic Drive Tuning | Pedro constants tuned there |
| Pedro adapter | INTEGRATE | `KineticAdapters.pedro(follower)` | Called at about 10 Hz, off in competition mode |
| Field frame, robot extents, target pose, route display | INTEGRATE | `setFieldFrame`, `setRobotExtents`, `targetPose`, `route().nominal()`, `routeStep` | `FieldFrames` with known-answer tests |
| Vision page | INTEGRATE (publish) | `Kinetic.vision` filled by hand | Turret-aware poses (the adapter's botpose is wrong on a turret) |
| Moving camera | BUILD (request G5; Kinetic's camera-pose helper is held) | Not planned | Queen Bee computes the camera pose per frame |
| Pose estimator | INTEGRATE (pinned; merged for 1.9.0; `ROADMAP.md` item 11) | `KineticPoseEstimator` | The fusion: SHADOW first, APPLY after the gate of 8.1; Queen Bee builds only the camera chain, tag solve, and range layer (`RangeLayer`) |
| Fused pose with a role | INTEGRATE (the fix pass: `KineticPoseEstimator` is the fusion, and its own `send()` publishes the `Fused` group with its role) | `KineticPoseEstimator.send()` | The G9 adapter `FusedPoseTopic` is dropped; request G9 stays open only for other teams' own fusion |
| Range sensors on the Field widget | BUILD (request G10) | Not planned | Number topics plus a 5 Hz ray drawing with `Kinetic.field` (`kinetic/gaps/WallRayDrawing`) |
| Pathfinder, trajectory, collision | INTEGRATE: live on the robot (`INTEGRATION.md` 3(c)) and on the desktop for the leg library | `KineticPathfinder`, `KineticAuto.pathfindTo`, `KineticTrajectoryGenerator`, `KineticCollision`, `KineticKeepOut.circle` | `PathService` (live re-plans, main thread first, worker after the G22 check); `LegLibrary` cache; grid reuse is request G21 |
| Partner and dynamic obstacles in the pathfinder | BUILD (request G31; not planned by Kinetic) | Not planned | A `KineticKeepOut.circle` at the partner pose in a `KineticProject` per re-plan; `BlockMap` and `LegGraph` costs for time windows |
| `.kpath` files | INTEGRATE | `KineticPath.parse` | Mode 2 legs viewable and editable in the Auto Builder |
| Commands and named commands | INTEGRATE | `KineticCommands`, `KineticNamedCommands`, `setClock` | Ticked by `TaskExecutor`; not `KineticAuto.start` |
| Kinetic path to a Pedro follower | BUILD (requests G3, G17, G18) | Not planned: `KineticAdapters.pedro` publishes only | `KineticToPedro` |
| Competition-safe auto choice | BUILD (request G13, bug B1) | Not planned | `AutoSelector` |
| Planner candidates view | BUILD (request G12, with AP-2 merged) | Not planned | `Auto/Candidates` topics |
| Practice match scoring, expansion envelope, match tools | WAIT 1.10.0 (item/practice2) | Planned | None until then; the R105 interlock in code is BUILD (safety) |
| Test Day checklists | INTEGRATE | Test Day Markdown | `docs/ROBOT-CHECK.md` and `PRE-MATCH.md`, one script, two runners (section 16) |
| Pre-match self-check | WAIT 1.9.0 (item/dg) | Planned | Thin adapter: Robot Check publishes pass and fail flags for an Indicator grid |
| Device Tester sensor watch | INTEGRATE (pinned, item/dg `TesterWatch`) | Pinned | `PortCheck` OpMode kept small and retired once the watch covers Queen Bee's devices |
| Robot 3D: robot model, components, POIs | INTEGRATE (pinned `KineticRobot.poi`); app 3D pages WAIT 1.9.0 (item/r3d) | `robot3d.json` | Queen Bee's own model (team-owned, never field CAD) bound to `Turret/AngleDeg`, `Lift/HeightMm`, `Hood/AngleDeg`, `Shovel/TiltDeg`; POI at the shooter exit; the 3D field stays Kinetic's local import, never in our repo |
| Robot-published 3D shot prediction | WAIT 1.9.0 (item/r3d, r3-types draws a game-piece `[x, y, z, ...]` array in inches); a robot-side 3D curve topic stays request G2 | Planned | `Shot/*` topics, 2D track, landing circle, and `Shot/Arc3d` (60 points) published now |
| Recordings, Replay, WPILOG import | INTEGRATE (viewing) | Laptop side | Opens Queen Bee's WPILOG files |
| On-robot input log | BUILD (an on-robot WPILOG logger is not planned, `INTEGRATION.md` 3(h); request G11) | Not planned | `InputLog` (section 15) |
| Live view of a team's own desktop sim | INTEGRATE through Kinetic's internal `KineticCore` SPI in one desktop-only class, `sim/KineticSimHost` (marked Moving, re-checked at each re-pin); a public host is planned for 1.10.0 (W21 example host) and stays request G1 | Internal now | `KineticSimHost` plus a WPILOG per sim run |
| Public sim plant kit | WAIT 1.10.0 for the mechanism plants (m3-testkit `KineticSimHardware`); BUILD the drive and ball plants (request G15) | Planned for mechanisms | Small Queen Bee plants |
| Per-loop transaction counts and section timers | BUILD (request G19, merged with the section-timer request) | Not planned | `LoopTimer` and `TxCounter` as topics |
| Read, decide, write split in the template | Request G16 | Requested | Queen Bee's own order |
| Competition mode (R704) | INTEGRATE | `Kinetic.competitionMode(boolean)`, the Competition Mode OpMode, or the flag file `/sdcard/FIRST/kinetic.competition` | In a `MATCH_LOCK` build, `QbAuto.init()` and `QbTeleOp.init()` call `Kinetic.competitionMode(true)`; **`QbAuto.stop()` never clears it** (the AUTO-to-TeleOp transition is part of the match); only `QbTeleOp.stop()` or the pit OpMode `QbPitUnlock` calls `competitionMode(false)`, which clears only the code's own request. The event checklist also requires the Driver Station flag file. `MatchOpModeCompetitionTest` and `CompetitionGapSimTest` (server never started between AUTO stop and TeleOp init); parity test (section 18) |
| `kinetic.gradle` build info and source zip | INTEGRATE | Template | Copied |
| Shot physics, planner values, HIVE and FLOWER models, superstructure, clearance map, wall and contact fusion, sim game model, booklet | BUILD | Never Kinetic (game- or robot-specific) | |
| Lights | BUILD | (template pattern, MIT) | `Leds` priority signals |

Rules for every request to Kinetic: generic use case, round example numbers, no 38063 or Queen Bee names
(`kinetic-requests.md`). Every open gap is filed there as G1 to G32 (G31 is the old AP-1, partner and dynamic
obstacles; G32 is the old NEW-1, a flywheel speed observer; AP-2 is merged into G12 and NEW-2 into G20). A gap that
is BUILD here keeps its request open, so Kinetic can adopt it later; the `kinetic/gaps/` workaround for it is
headed `KINETIC-GAP Gn`.

### 14.1 Beta-test hooks (Queen Bee is Kinetic's beta robot)

The KB-xx tests come from Kinetic's final `BETA-TESTS.md` (2026-12-11; tiers A hub only, B on blocks, C floor, D
field). The architecture gives them a fixed home; `TEST-PLAN.md` 9 and `KINETIC-PLAN.md` 27 hold the procedure and
the map from the old QB-BT ids. Kinetic's test and tuning pages are being redesigned for one person, so Queen Bee's
procedures name the KB id and the goal, not today's page steps. No KB test runs on the StarterBot; tier A tests may
run on Queen Bee's own hub before the robot is built if the user allows it.
- `opmodes/beta/`: one OpMode per KB test that needs robot code, in a separate Driver Station group ("QB Beta"),
  never a match OpMode, never started in a match (R704, R904).
- `kinetic/beta/BetaGuard`: every beta OpMode that can move anything requires (1) a Driver Station confirm step
  "Robot on blocks? (A to confirm)" unless the test is marked floor-needed, and then "Floor test, user present?",
  (2) a power clamp of 0.6, (3) `MATCH_LOCK` off, (4) a stop on any gamepad press. The Kinetic session drives only
  the Kinetic app; any Kinetic-driven motion runs inside an OpMode a person started on the Driver Station, and the
  Kinetic session is messaged before it.
- `kinetic/beta/BetaLog`: writes each run's numbers to the input log and a short summary the team copies into
  `docs/kinetic-beta-results.md` (raw robot numbers allowed there; generic round numbers in anything sent to Kinetic).

## 15. Logging and replay (BUILD)

- **Input log:** one WPILOG file per OpMode run on the SD card (for example
  `/sdcard/FIRST/queenbee/logs/<date>_<match>_auto.wpilog`). Local files, not wireless streaming, so this should be
  fine under R704.D [VERIFY TU13 wording before each event].
- **Each loop:** every `XxxInputs` (worker results and tuning changes included), the `LoopContext`, every output, the
  `ShotSolution` and `Shot/Arc3d`, the estimator state with each accept or reject reason, sub-machine states, fire
  reasons, task and planner events, alerts, section times, and the transaction count.
- **Size:** sized by a test, not a guess. `LogSizeTest` builds the worst-case record from `LogSchema` (16 tags in
  view, a shot loop with the `Shot/Arc3d` arc, every alert raised, a plan result) and the typical record; the old
  "about 600 bytes [est]" is only a starting figure. The arc (1,440 bytes) is logged only at shots, since replay
  recomputes it (`SHOT-PHYSICS.md` 14). At 600 bytes and about 38 to 54 Hz a 158 s match (30 + 8 + 120 s) is about
  3.6 to 5.1 MB; INIT is logged at 10 Hz. Fine for the SD card.
- The main thread copies bytes into a preallocated ring sized for 1 to 2 s of worst-case records; `LogWriterThread`
  flushes. If the ring fills (an SD-card stall), the record is dropped, counted, and its loop index is missing from
  the file. FieldLab has an SD-stall card (a slow card and a long fsync) that measures how long a stall lasts.
- **Gaps in a log are visible.** Every record carries its loop index. `ReplayHarness` checks the index sequence and,
  at the first gap, stops comparing and reports "replay not valid after loop N" instead of a false mismatch.
- Metadata in the header: build hash, Kinetic pin, config hash, surface hashes, route hashes, alliance, mode, seed.
- **Replay:** `ReplayHarness` (JUnit and a CLI) builds `Robot` on `ReplayParts`, feeds logged inputs loop by loop
  (worker results and tuning changes at their logged loops), and compares every output bit for bit. Uses: reproduce a
  match bug; check that a change does not change decisions (golden logs); try new tuning on a recorded match.
- **Determinism rules** (tests and review): one clock read per loop; no `System.nanoTime`, `ElapsedTime`,
  `Math.random`, or unseeded `Random` in logic; no hash-order iteration for decisions; background results and tuning
  changes only through logged inputs; plain `double` math in a fixed order [VERIFY the Android runtime's float
  behavior matches the JVM's]. **Timing values are diagnostics, except through a logged input:** `LoopTimer` and
  `TxCounter` times are never read by a decision; a timing value a decision needs (the solver's read-to-write median,
  `Inputs.timing.readToWriteS`; the loop period) is computed from earlier loops, copied into the Inputs in step 3,
  logged in step 4, and replayed from the log. Worker jobs read only the immutable copies they were posted with
  (5.2).

## 16. Robot Check, the booklet, and docs

- **Robot Check (INTEGRATE Test Day; WAIT 1.9.0 for the pre-match self-check).** `docs/ROBOT-CHECK.md` in Test Day
  Markdown is the single script: Kinetic shows it as a live checklist, and `QbRobotCheck` walks the same steps on the
  Driver Station (its `RobotCheckScript` is parsed from the asset copy; a test checks the step ids match). Steps: hubs
  and battery, Pinpoint, IMU, each wall sensor against a known distance, Limelight fix, webcam, turret on its zero
  stop, hood sweep, lift, intake, indexer, gate re-phase, S1, S2, S3, shovel poses, lights, every `DISABLE_` flag, and
  the Competition Mode OpMode's tuning snapshot (Kinetic risk R3). Power clamped to 0.6 (StarterBot rule).
- **Drive team booklet (BUILD, generated)** in `docs/booklet/`: controls page from `Bindings`, auto pages from the
  route data and the Mode 1 vs Mode 2 table, Robot Check and pre-match pages from the Test Day files. Golden-file
  tests keep it in step with the code. Route images come from a small Queen Bee renderer, or from Kinetic if it
  offers an export [VERIFY against INTEGRATION.md].
- **Docs:** beginner README (start-here table with times, "how to know it worked" lines, honest status), `TUNING.md`
  (drafted from 16.1 below), and the measurement procedures the user asked for (ball mass and size, bounce and squish,
  slow-motion shot video).

### 16.1 Tuning order (the draft of `docs/TUNING.md`)

One ordered path through the [TUNE] values spread across the design files. Do the steps in order; each step names its
test card and the knobs. Nothing moves without the user present; B is on blocks, C on the floor.

| Step | What | Card | Knobs (file) |
|---|---|---|---|
| 1 | Drive and Pedro: directions, localizer, follower | KB-30, KB-31 (C); FL-05, FL-06 | Pedro constants, `AccelCaps` (`PORT-MAP.md` 5) |
| 2 | Turret: zero, directions, gains, taper | KB-50 (B), QB-BT-12 | turret kS, kV, kP, profile; `T_WORST` taper (7.2) |
| 3 | Lift: zero, gravity, end-of-travel limit | KB-50, KB-24 (B) | kS, kG, kV, kA; end power cap (7.2) |
| 4 | Flywheel: model, at-speed band, observer | KB-26, KB-53 (B); `SHOT-PHYSICS.md` P4b | kS, kV, kA; `sigmaWheelRel` from P4b |
| 5 | Gate crank: phase, timeout, S2 re-phase | bench (B) | crank timing, S2 timeout (10.3) |
| 6 | Wall sensors | FL-LOC-6 (W1), FL-LOC-7, FL-08 | `WALL_GAIN`, `WALL_OFFSET_MM`, `R_CLEAN_MM` (`LOCALIZATION.md` 17) |
| 7 | Limelight and the camera chain | FL-09, FL-LOC-3, FL-LOC-4, mount calibration (`LOCALIZATION.md` 8.9) | lens offset (100 mm until measured), `LL_TIME_TRIM_MS`, tag std devs |
| 8 | Estimator SHADOW, then APPLY | LOC-B1 (D), `LOCALIZATION.md` 12.3 | `EST_*` (`LOCALIZATION.md` 17) |
| 9 | Shot fit stages C1 to C4 | `SHOT-PHYSICS.md` 17.1, P4b, P4c | eta terms, Cd, `clScale`, release delay |
| 10 | Shoot-on-the-move ladder | `SHOT-PHYSICS.md` 10.3 | `SOTM_*` ladder level |

| Symptom | First knob to check |
|---|---|
| Shots short or long at every range | Step 9: eta0, then Cd |
| Shots short only right after another ball | Step 4: observer and `predictAtRelease` load term |
| Shots left or right only while moving | Step 10 ladder level; turret feedforward (step 2) |
| Turret overshoots at the end of travel | Step 2 taper and `T_WORST` |
| Pose jumps near the HIVE | Step 7 tag std devs; `EST_MAX_JUMP_IN` |
| Pose drifts along a wall | Step 6 wall gain and offset |
| Gate double-feeds or stalls | Step 5 crank timing and S2 |
| Loops over 40 ms | `TEST-PLAN.md` 3.8 levers; FL-01 probe cap |

## 17. FieldLab: the test-only field app (BUILD)

The user allows robot-agnostic field tests on the StarterBot, but no Queen Bee app on the team hub.
- **What it is:** a separate small FTC project, `code/FieldLab`, with its own OpModes (all named "FL ..."), its own
  hardware configuration name on the hub (never the team's active configuration) [VERIFY with the user], and a Driver
  Station line "FIELDLAB, NOT FOR MATCHES". It compiles only `shared/fieldmath`, `shared/bench`, and the Kinetic
  copy. No Queen Bee robot code, no StarterBot mechanism control beyond driving. It never saves Kinetic tunables (its
  tunable classes use their own class ids), and its checklist backs up and restores `/sdcard/FIRST/kinetic/` and the
  flag file `/sdcard/FIRST/kinetic.competition` (`TEST-PLAN.md` 8.2). What Queen Bee wants from Kinetic for it is
  only Test Day cards plus recordings (request K8); Kinetic does not need to build a field-test app.
- **What it measures:** (1) hub transaction costs per kind (bulk, I2C, motor and servo writes, mode changes) and the
  loop-period histogram, which feed section 5.7 and the sim's `LoopPeriodSampler`; (2) the laptop-to-hub CPU factor by
  timing the same `shared/bench` kernels JUnit times, plus the shot-surface rebuild time; (3) Pinpoint accuracy and
  drift against taped marks; (4) drive velocity and acceleration shapes for the timing model; (5) wall sensors on a
  test bracket against walls, balls, and robots; (6) Limelight latency, frame rate, and tag-pose accuracy; (7) **the
  HIVE tag poses in each tilt state**; (8) impact signatures from the IMU for contact anchors; (9) a sync LED pattern
  for the slow-motion shot video; (10) **the blocking time of the front REV 2m read and the cost of an Expansion Hub
  timeout** (FL-01); (11) **GC pauses with the real SDK and the Limelight running, and the worker's CPU group**
  (FL-02); (12) **the Kinetic pathfinder's grid build and call time** (FL-03); (13) an SD-card stall. Each test is a
  Test Day checklist plus an OpMode that records to Kinetic.
- **Install risk:** an FTC app replaces the team's Robot Controller app on the hub (same application id) [VERIFY a
  safer path]. The FieldLab checklist starts by noting the installed StarterBot build and ends by reinstalling it from
  the team repo and running the team's Robot Check. Never on competition days.

## 18. Tests and CI

| Family | Examples | Gate |
|---|---|---|
| Unit | Solver, flight model (against the Newton cross-check within 1 cm), fire gate, fusion gates, `GateCrank`, `TurretZero` jump watch, sub-machines, rule guards, `HiveModel`, `BindingsTest`, `FieldFrames` known answers | Hard |
| Generated invariants | Soft limits inside stops, ports unique, start box, turret sweep, clearance map closed | Hard |
| Architecture | Import rules; no clock or random calls in logic; every IO has sim and replay versions; every Inputs class round-trips; the Kinetic copy matches `kinetic.pin` (`KineticManifestTest`); `KineticSimHost` is the only `com.kinetic.core` user; every match OpMode calls `Kinetic.competitionMode(true)` in `init()` and `QbAuto.stop()` never clears it (`MatchOpModeCompetitionTest`, `CompetitionGapSimTest`); `TurretWrapTest` (not `continuous()`) under `MATCH_LOCK` (`MatchOpModeCompetitionTest`) | Hard |
| Update order | Read phase before logic, write phase after, `Kinetic.loop()` once and last | Hard |
| **Transactions** | `TxBudgetTest`: exact count per superstructure state from the sim IO counters | Hard (exact, deterministic) |
| **Allocation** | `ZeroAllocTest` (scenarios `busy-shot-intake-wall` and `auto-path-follow`): **0 bytes from Queen Bee code; library allowances ratcheted** (Kinetic in `kinetic-alloc.json`, Pedro in `pedro-alloc.json`, the worker pathfinder in `pathfinder-alloc.json`; ThreadMXBean, the template's method); FL-02 measures GC with Pedro following; `PracticeAllocBudgetTest`: practice mode under a small budget with adapters at 10 Hz [est] | Hard |
| Operation counts | Solver iterations, RK4 steps (500, true worst case `busy-shot-unknown-cold`), surface lookups (72), localization updates per loop; planner nodes (600) and leaves (432) per plan | Hard |
| Timing | `CpuBudgetTest`: per-section p95 times the hub factor, plus a separate "first 2 s after START" figure after the INIT warm-up (`TEST-PLAN.md` 3.2) | CI: 3x margin [est]; strict locally and in the on-hub benchmark OpMode (`QbHubBenchmark`) |
| Route library | Every Mode 2 route, both alliances: validator, analysis, sim LEAVE and PARK | Hard |
| Replay parity | Golden logs replay bit for bit (worker results and tuning changes included) | Hard |
| Competition parity | A whole sim match with competition mode on vs off makes the same decisions (R704) | Hard |
| Faults | Sim runs with each injected fault (8.1 and 7.2 list, `TEST-PLAN.md` 6.7: Pinpoint runtime loss 0.3, 1, and 5 s with return; CH reset and brownout; S2 stuck clear and stuck blocked; I2C quiet failure; hand-off delay over 30 s; turret relaxed 2 deg) end in the named degraded mode, never a crash; during `EH_LOST` the probe-loop rule of 7.2 holds (probe loops at most 40 ms + `EH_PROBE_MAX_MS`, at most 2 per second; every other loop under 40 ms; probing stops after one over-cap probe) | Hard |
| Sim regression | 20 fixed seeds per mode; mean score and foul count within a band | Every pull request |
| Monte Carlo | 500 seeds per start and partner preset | Nightly or by hand |
| Booklet | Golden files | Hard |

Timing on shared CI machines is noisy, so CI fails hard only on exact measures; timing budgets run with a wide
margin there and strictly on a laptop and on the hub.

**CI (GitHub Actions, the 9143 workflow shape):** on pull requests and pushes to main; read-only permissions;
cancel superseded runs; 30 min timeout; Gradle cache; Java 17. Jobs: build QueenBee and FieldLab, unit tests (all
hard families), `emit.py --check`, the Kinetic manifest check, sim smoke, the public-repo guard (no
`cad/vendor/andymark`, no `field_official.json`, `field_model.json`, `flower_model.json`, no STEP or mesh files from
the field, no email address, no local user paths), and the **commit-author guard** (`check_authors.py`: every
`git log --format='%ae %ce'` address is a GitHub noreply address; the same script runs in the pre-push hook, 3.1).

**Build:** FTC SDK 12.0, JDK 17, Pedro artifacts as the StarterBot uses them [VERIFY versions], JUnit 4.13.2. Gradle
tasks: `assembleDebug`, `testDebugUnitTest`, `buildShotSurface`, `buildLegs`, `simMatch` (mode, seeds, start,
partner), `replay` (log file). The sim stays on the unit-test classpath for now; `notes-kinetic.md` section 14 says
`com.kinetic` runs on a plain desktop JVM, so a separate pure-Java sim module is possible later if the Android Gradle
plugin makes the test classpath awkward [VERIFY against INTEGRATION.md].

## 19. The desktop match sim (BUILD; live view through `KineticSimHost`)

- **What runs:** the real `Robot`, superstructure, solver, estimator, planner (worker inline, results delayed as in
  5.2), Pedro (or the flagged sim follower), and Kinetic calls, on `SimParts`. The OpMode lifecycle runs: INIT with
  scripted gamepad answers, AUTO 30 s, transition 8 s, TeleOp 120 s, end.
- **Time:** physics sub-steps at 2 ms; the robot loop period is sampled per loop from FieldLab's measured
  distribution (overruns included, seeded), so loop-time effects, worker lateness, and moving-shot errors show up.
  One sim clock drives Queen Bee's `Clock` and `KineticCommands.setClock`.
- **Plants:** the models in section 6.2.
- **Game model (measured field numbers only):** balls on the floor, the indexer path, HIVE cells with the tip model
  (tip at 8 POLLEN-equivalents, NECTAR 5/3 [VERIFY on a real HIVE]), HIVE tag poses per tilt state, FLOWERs, GARDENs,
  LOADING ZONEs, human-player NECTAR.
- **Flight:** the same `FlightModel` code with its own "true" coefficients and noise (exit speed, spin, efficiency
  drift), separate from the solver's fitted values, so the sim tests the solver instead of agreeing with it.
- **Drivers and other robots:** `SimDriver` presses the real `Bindings` through a sim gamepad; a scripted partner from
  the partner presets; an optional defender.
- **Faults (`FaultInjector`):** Limelight dropouts and latency spikes, a wall sensor blocked by a robot, Pinpoint
  slip, missed pickups, a jam, a stuck gate, a gate out of phase, low battery, loop overruns, Expansion Hub loss, a
  turret encoder reset.
- **Referee:** scores by Table 10-2 and flags G402, G403, G404, G407, G408, G409, G410; a match report per run.
- **Outputs:** a WPILOG per run (Kinetic Open file and Replay [VERIFY that a non-Kinetic WPILOG with Kinetic entry
  metadata draws poses], AdvantageScope) and a score sheet.
- **Live view (`sim/KineticSimHost`, test source set, never in the APK):** starts `KineticCore` on the desktop with
  its SPI setters (`KineticCore.get()`, `start(port, storageDir)`, `setRobotInfo`, `setOpModeControl`,
  `setDeviceProvider`, `setGamepadSource`) so the Kinetic app connects to a running sim as it would to a robot. These
  are internal, so the class is marked Moving, `ArchitectureTest` allows `com.kinetic.core` in this one class only,
  and every re-pin runs a smoke test that starts and stops it. WPILOG files stay the record of every run. When
  Kinetic ships a public host (planned 1.10.0 W21; request G1), the class switches to it.

## 20. The existing skeleton: one Android project, package by package

**Decision.** The new code grows **inside the existing `code/QueenBee` project folder**, not a fresh copy of the
template. Its Gradle and SDK files are refreshed from the Kinetic-FTC-Template (SDK 12.0 build files,
`kinetic.gradle`), the Kinetic library is added by the Kinetic session's copy command, and every package below is
moved or rebuilt. The result is one Android project for Queen Bee. Why not a fresh template copy: the skeleton's pure
logic and its 195 JVM tests are worth keeping, and refreshing the build files gives the same starting point as a
fresh copy. The application id stays the standard Robot Controller id; Queen Bee's app is never installed on the team
hub (user decision), so sharing the id with the team app is not a conflict. FieldLab is the one separate project, by
the user's request.

| Skeleton package | Fate | Detail (full class map in `PORT-MAP.md`) |
|---|---|---|
| `config` (`Button`, `Controls`, `HardwareNames`, `ModuleWiring`, `Port`, `PortDocs`, `QueenBeeConstants`) | REPLACE and ADAPT | Generated `QbConfig` and `Ports` replace `HardwareNames`, `ModuleWiring`, `Port`, `PortDocs` (keep the `PortDocsTest` idea: fail on drift). `QueenBeeConstants` splits into `QbConfig` and `QbTuning` (fix the stale mass cap and pod offset). `Button` and `Controls` become `Bindings`. |
| `hardware` (`AxonServo`, `Devices`, `Pads`) | ADAPT | Into `io/hardware` (Axon feedback map, cached writes) and `GamepadIO`. |
| `kinetic` (`KineticBridge`, `DashboardSetup`) | REPLACE | Direct `com.kinetic` calls; `DashboardSetup`'s `@OnCreateEventLoop` idea becomes `KineticSetup`. |
| `logic/auto` (`AutoActions`, `AutoRoute`, `IntakeSource`, `RouteCatalog`, `RoutePicker`, `RouteRunner`, `Step`, `StepKind`) | KEEP and ADAPT | `Step`, `StepKind`, `RouteCatalog` (as `RouteLibrary`) keep; `RoutePicker` into `AutoSelector`; `RouteRunner` into `TaskExecutor`; re-check every route for the shovel and the new start geometry. |
| `logic/control` (`EdgeButton`, `LedPattern`, `Mode`, `ModeSelector`, `SoftLimits`) | KEEP | `ModeSelector` becomes `ModePicker` (1 s hold); the rest move to `core` or `math`. |
| `logic/drive` (`AccelLimiter`, `GoToPose`, `MecanumMath`, `OdometryCorrection`) | KEEP | `AccelLimiter` into `AccelCaps` (0.328 g and 0.284 g); `GoToPose` into `DriveToPose`; `OdometryCorrection` ideas into `RangeLayer` and `PoseUncertainty`. |
| `logic/field` (`Alliance`, `ContactAnchors`, `FieldPoints`, `PoseDrift`, `WallRanging`) | KEEP and ADAPT | Into `game` and `localization`; `WallRanging` into `WallUpdate` with the 25 deg cone and +/-30 mm gate. |
| `logic/flower` (`FlowerTool`) | REPLACE | The swing-rake is retired; `ShovelMachine` replaces it. |
| `logic/game` (`BallType`, `MatchClock`) | KEEP | Into `game`. |
| `logic/geometry` (`Angles`, `Point2`, `Pose2`) | KEEP | Into `math`. |
| `logic/indexer` (`BallCounter`, `IndexerLogic`, `PassMeter`, `PurgeCheck`) | ADAPT | Into `BallQueue` and `IndexMachine` with S2 as the count authority; `GateCrank` is new. |
| `logic/intake`, `logic/lift` | KEEP and ADAPT | Into `IndexMachine`, visor positions, and `LiftMachine`. |
| `logic/sensing` (`ColorClassifier`, `HysteresisEdge`, `Median`) | KEEP | Into `math` and `subsystems/Indexer`. |
| `logic/shooter` (`AimSolver`, `DipDetector`, `FireControl`, `FlywheelController`, `FlywheelSpeed`, `ShotSelector`, `ShotTable`) | REPLACE, keep pieces | Physics solver replaces `ShotTable` and `AimSolver` (a measured check table stays as a test fixture); `DipDetector` and `FireControl` ideas move into `FireMachine`; `FlywheelController` gives way to Kinetic FLYWHEEL control. |
| `logic/telemetry` (`ControlSheet`, `RobotSnapshot`, `SnapshotPublisher`, `TelemetrySink`, `Topics`) | ADAPT | `Topics` keeps its role; `ControlSheet` feeds the booklet; publishing moves to `Publisher` and `DsScreen`. |
| `logic/turret` (`TurretController`, `TurretHoming`, `TurretStallWatch`, `TurretWrap`, `TurretZero`) | KEEP and ADAPT | `TurretZero` becomes offset-based with jump detection; `TurretHoming` and `TurretStallWatch` become the post-START `TurretRehome` only; `TurretWrap` keeps the +/-190 deg unwrap; `TurretController` gives way to Kinetic TURRET control. |
| `logic/vision` (`LimelightGeometry`, `LimelightTracker`, `PoseHistory`, `TagBearingFix`, `TagMap`, `TagObservation`) | KEEP and ADAPT | Into `TagUpdate`, `OdomHistory`, and `TagMap` (tag poses per HIVE tilt state); camera offset from `QbConfig` (95.0 vs 100 mm open). |
| `subsystems/*`, `robot/QueenBee` | REBUILD | On the IO pattern; `FlowerToolSubsystem` becomes `Shovel`. |
| `opmodes/*` | REBUILD | `QbTeleOp`, `QbAuto`, `QbRobotCheck`, `QbPortCheck` (retired once the Device Tester watch covers it). |
| Tests (195 in 25 classes) | KEEP the logic tests | Move with their classes; `FlowerToolTest`, `ShotTableTest`, and `LiftHomingTest` (homing in INIT) retire; `TurretHomingTest` becomes the post-START re-home test. |

## 21. Class list (one line each)

Top level
- `Robot`: builds subsystems from `Parts` and a `KineticPort`, runs `update()` in the section 5.1 order, owns `start()` (staggered enables, 7.2) and a non-blocking `stop()` (11.1).
- `RobotState`: the per-loop shared state (pose views, mechanism states, ball queue, match phase), filled in place.

config
- `generated/QbConfig`: CAD geometry, ratios, offsets, limits, and status marks (generated, `static final`).
- `generated/Ports`: device names and ports (generated).
- `generated/ClearanceMap`: allowed lift, turret, hood, shovel, and visor cells (generated).
- `QbTuning`: every hand value as a Kinetic tunable with ranges, marks, and `DISABLE_` flags.
- `TuningShadow`: primitive copy of `QbTuning`, diffed each loop to log tuning changes.
- `Bindings`: the one controls table (button, hold or press, job, mode, booklet text).
- `Topics`: the one topic-name table with groups and publish rates.
- `MatchLock`: the `MATCH_LOCK` constant and what it locks.

core
- `Clock`: the one time source (system on the robot, sim clock in the sim, log in replay).
- `LoopContext`: t, dt, loop index, and last loop time for this loop.
- `LoopTimer`: per-section times, p50, p95, p99, max, and the overrun record.
- `TxCounter`: hub transactions per loop by kind.
- `Alerts`: named, leveled, edge-triggered alerts for the Driver Station, Kinetic, and the log.
- `Faults`: per-device fault counters and connected flags.
- `HealthReport`: FATAL, WARNING, and PLACEHOLDER findings with fix text.
- `PhaseGuard`: wraps each loop phase; an exception drops only that subsystem to safe output.
- `Mailbox`: lock-free triple buffer with sequence numbers between the loop and the worker.
- `ComputeWorker`: the one background compute thread, explicit thread priority, job priorities (plans first, the
  practice surface rebuild last and never while RUNNING) and time limits.

math
- `Pose2`, `Vec2`, `Vec3`: mutable, reusable geometry types.
- `Angles`: wrap, unwrap, and difference helpers.
- `Interp`: table and grid interpolation without allocation.
- `Rk4`: fixed-step integrator over preallocated state arrays.
- `Median`: running median of 3 to 5 samples.
- `SlewLimiter`: per-second rate limits scaled by `dt`.
- `HysteresisEdge`: debounced edges for digital and analog sensors.
- `Kalman3`: small fixed-size 3-state filter math.

io
- `Parts`: returns every IO for one world.
- `HubIO`, `DriveIO`, `OdometryIO`, `ImuIO`, `TurretIO`, `ShooterIO`, `LiftIO`, `IndexerIO`, `IntakeIO`, `ShovelIO`,
  `WallSensorIO`, `LimelightIO`, `WebcamIO`, `LedIO`, `GamepadIO`, `MatchIO`: one interface per device group (6.2).
- `XxxInputs`, `XxxOutputs` (one pair per IO): raw readings and requested outputs, with log `write` and `read`.

io/hardware
- `HardwareParts`: builds the real IOs from `Ports`; missing devices become no-op IOs and health findings.
- `HubBulk`: MANUAL bulk caching, one clear per loop, the Expansion Hub link watch, the EH quarantine (2 Hz probe
  under `EH_PROBE_MAX_MS`, dirty-mark and re-queue on recovery, 7.2), and the CH reset recovery (`CH_RESET`).
- `I2cHealth`: value-based health and per-device back-off for the Pinpoint, S1, and the I2C wall laser (7.2).
- `S2Health`: S2 stuck-clear and stuck-blocked watch, `S2_FAULT`, and the capped fallback count (7.2).
- `CachedMotor`, `CachedServo`, `CachedCrServo`: thresholded writes, exact zeros, round-robin keep-alive.
- `SlowWriteQueue`: mode, PIDF, and direction changes, at most one per loop, logged.
- `I2cSchedule`: paced I2C slots so no two paced reads share a loop.
- `XxxIOHardware` (one per IO): SDK calls that never throw.
- `PedroLocalizerShim`: Pedro localizer returning the Pedro pose view, no hardware reads.
- `PedroDrivetrainShim`: Pedro drivetrain writing wheel powers into `DriveOutputs`.

io/replay
- `ReplayParts`: builds IOs that fill from a log and record outputs.
- `LogBackedIO`: the shared replay IO that reads one Inputs section per loop.

subsystems
- `Drive`: TeleOp mixing, drive owner switch, and drive publishing.
- `Turret`: Kinetic TURRET control (not `continuous()`) on two CR servos, field lock, limit tapers sized for `T_WORST`, ratio conversion.
- `TurretWrap`: unwraps every setpoint into -190 to +190 deg so the turret never crosses the hard-stop side.
- `Shooter`: Kinetic FLYWHEEL control (group `Shooter`) and the hood map from feedback.
- `Lift`: Kinetic LIFT control with a trapezoid profile and gravity feedforward.
- `Indexer`: indexer roller and gate crank outputs, S1 type, S2 edges.
- `Intake`: roller power and visor positions; S3 reading.
- `Shovel`: STOW, INSERT, and DRAIN servo poses with feedback checks.
- `WallSensors`: per-sensor medians, sample times, and blocked flags.
- `Vision`: Limelight frames with capture times; webcam ball detections.
- `Leds`: priority light signals (template pattern).

localization
- `FieldPoseEstimator`: the fusion interface (Queen Bee now, Kinetic's estimator later).
- `QbLocalizer`: odometry backbone, drives `KineticPoseEstimator` (INTEGRATE), owns the offset `T` (`LOCALIZATION.md` 16).
- `RangeLayer`: wall, contact, and IMU-heading corrections that move `T` (BUILD).
- `PoseUncertainty`: 3 x 3 covariance at the robot's current position, for trust, the gates, and the shot solver.
- `OdomHistory`: 1.5 s ring of odometry poses for capture-time lookups.
- `MechanismHistory`: rings of turret angle and lift height for capture-time camera poses.
- `TagUpdate`: turret-aware tag solve with the HIVE tag model and named gates.
- `WallUpdate`: 1-axis wall corrections with cone, square, and +/-30 mm gates.
- `ContactAnchors`: strong 1-axis updates on confirmed contacts.
- `RejectReason`: the named reasons for every rejected reading.
- `PoseViews`: the solver, Pedro (slewed), planner, and display poses.

shot
- `BallSpec`: measured mass, diameter, and coefficients per piece.
- `FlightModel`: RK4 flight with drag, Magnus, and buoyancy (5 ms per-loop check, at most 250 steps a run).
- `LaunchModel`: exit speed and spin from wheel speed, per-piece efficiency, and wheel slowdown.
- `ShotSurface`: the precomputed still-robot shot table in primitive arrays, with its input values.
- `ShotSurfaceBuilder`: builds a surface (desktop task or practice worker job).
- `ShotSurfaceLoader`: loads assets and checks hashes against live values.
- `MovingShotSolver`: release prediction and the field-frame vector solve.
- `ShotSolution`: the preallocated result.
- `FireGate`: confidence score and named refusals.
- `FireReason`: the refusal names.
- `CameraRelativeAim`: aim from visible HIVE tags when the fused pose is untrusted.
- `ShotTrim`: small learned trims from logged shots.
- `ShotRecord`: one record per shot (prediction, conditions, outcome) for tuning.
- `ShotArc`: the 60-point predicted arc for `Shot/Arc3d`.

game
- `FieldGeometry`: measured field numbers (HIVE axes, aim points, tag rows, FLOWERs, keep-outs).
- `FieldFrames`: team, Pedro, Kinetic, and FTC frame conversions with one field size.
- `Alliance`, `BallType`: small enums.
- `MatchClock`: phases, chimes, and margins from the OpMode clock.
- `HiveModel`: up cell, aim point, fill estimate, tip detection, and fall window.
- `TagMap`: tag poses per HIVE tilt state (from FieldLab measurements).
- `FlowerModel`: which FLOWERs are emptied or owned.
- `BallQueue`: up to 4 typed balls in physical order.
- `RuleGuards`: G402, G403, G404, G407, G408, G409, G410, G417, G418 checks.
- `ScoreModel`: Table 10-2 values and ranking thresholds as config.

superstructure
- `Superstructure`: runs the goal, the five sub-machines, interlocks, and clamps each loop.
- `Goal`, `Requests`: the asked-for goal and its sources with priority.
- `IndexMachine`: collect, type (slow crossing and a second S1 sample at P1), stage, hold, reject, and jam states.
- `GateCrank`: crank phase estimate, S2 re-phase, timeout, and recovery.
- `AimMachine`: tracking and readiness.
- `FireMachine`: one ball per gate turn with shot confirmation.
- `ShovelMachine`: dock, insert, drain, and retract.
- `LiftMachine`: height moves, zero state, and re-zero.
- `Interlocks`: the one interlock table.
- `ClearanceClamp`: the two-way clamps over `ClearanceMap`.
- `TurretZero`: offset zero, jump watch, arithmetic repair of a jump while still, and the hand-off check (reset
  evidence only, no time expiry).
- `TurretRehome`: fast-then-slow stall re-home after START when the pre-jump angle is unknown (default OFF).
- `DegradedModes`: which goals each missing or faulted device blocks.

drive
- `PedroBridge`: the single Pedro follower owner, LEGACY sticks-only fallback, 10 Hz Kinetic adapter call.
- `TeleOpDriveMixer`: field- or robot-centric sticks with slow mode.
- `AccelCaps`: acceleration caps keyed to measured lift height.
- `DriveToPose`: approach-angle finishing moves.
- `DockController`: the nose-in FLOWER dock (last 80 mm at 0.2 to 0.25 m/s, +/-10 mm, +/-2 deg).
- `MecanumMath`: wheel mixing with the real wheel positions.

auto/plan
- `Task`, `TaskMenu`: task kinds and the candidates for the current world state.
- `TaskScorer`: expected points per second with success chances.
- `HorizonSearch`: 2 to 3 deep receding-horizon search with fixed tie order.
- `PartnerModel`: partner answers and presets from INIT.
- `TimingModel`: leg times plus mechanism times.
- `LegTable`: loads `legs.bin` and checks its hash.
- `PlanJob`: the worker job and its result.
- `PlannerFallback`: the safe task or Mode 2 next step when no fresh plan arrives.

auto/routes
- `Step`, `StepKind`: ported StarterBot route steps.
- `Route`, `RouteLibrary`: the ported routes as data.
- `RouteFlip`: RED to BLUE half turn.
- `RouteValidator`: start, margins, counts, park deadline, and wait timeouts.
- `RouteAnalysis`: timing and score estimates per route.

auto/exec
- `TaskExecutor`: ticks Kinetic command trees for Mode 1 tasks and Mode 2 steps.
- `QbCommands`: Queen Bee named commands registered with Kinetic.
- `AutoSelector`: the gamepad picker in INIT; degraded arming with an invalid turret zero; FLOWER-tail marks.
- `Handoff`: AUTO to TeleOp statics, written every loop, including the last raw turret and lift counts (pose expiry 30 s; no turret expiry).

auto/paths
- `LegLibrary`: desktop-built Kinetic legs, the cache and fallback for live planning.
- `PathService`: live Kinetic re-plans with the partner as a keep-out circle, under the one pathfinder rule (5.2:
  never on the OpMode thread while RUNNING; worker after G22 and FL-03), and the build-time `buildLegs` task.
- `InitWarmup`: runs the AUTO-only code paths once in INIT with outputs discarded (`TEST-PLAN.md` 3.2).
- `PlannerConfig`: immutable copy of the planner tunables and `RatesTable` carried by each `PlanJob`.
- `KineticToPedro`: BUILD converter from Kinetic cubic paths to Pedro chains (request G3).
- `RoutePublisher`: `Kinetic.route` nominal steps and `routeStep`.

teleop
- `TeleOpMode`: AUTO_SCORE, AIM_ASSIST, MANUAL.
- `DriverIntent`: this loop's driver requests from `Bindings`.
- `ModePicker`: the 1 s hold mode choice in INIT.
- `Assists`: RT score lane, LT FLOWER, D-pad park, with stick takeover.

telemetry
- `Publisher`: rotating-slice Kinetic publishing, including `Kinetic.inputs`.
- `DsScreen`: Driver Station lines at 5 Hz with one reused `StringBuilder`.
- `ShotView`: shot topics, 2D track, landing circle, and the 3D arc array.
- `FieldDraw`: keep-outs, wall rays (until G10), and targets.

kinetic
- `KineticSetup`: app-start frame, extents, tunables, and controls registration.
- `gaps/*`: one thin adapter per open gap, each headed `KINETIC-GAP <id>: remove when <release>`.
- `beta/BetaGuard`: the motion safety checks for beta OpModes.
- `beta/BetaLog`: beta run records for `kinetic-beta-results.md`.

logging
- `InputLog`: the preallocated record ring.
- `LogSchema`: field order and WPILOG entry metadata.
- `LogMetadata`: build, pin, config, surface, and route hashes.
- `LogWriterThread`: writes WPILOG to the SD card.

check
- `RobotCheckScript`: the steps parsed from `ROBOT-CHECK.md`.
- `RobotCheckRunner`: walks the steps on the Driver Station with clamped power.
- `PortCheck`: small device port check, retired when the Device Tester watch covers it.

opmodes
- `QbTeleOp`, `QbAuto`: the match OpModes.
- `QbRobotCheck`, `QbPortCheck`: pit OpModes.
- `tuning/QbTurretTuning` (G7 adapter), `tuning/QbGateTuning`, `tuning/QbShovelTuning`, `tuning/QbShotCalibration`,
  `tuning/QbHubBenchmark`: tuning and measurement OpModes.
- `beta/*`: one OpMode per KB test that needs robot code.

test (sim and harnesses)
- `SimParts`, `SimWorld`: sim IOs over one physics world at 2 ms, including the hub-link plant (EH timeouts) and the
  S1 integration period.
- `KineticSimHost`: desktop-only live view of the sim in the Kinetic app through `KineticCore` (Moving).
- `plants/*`: drive, Pinpoint, turret, flywheel, lift, indexer and gate, intake, shovel, wall rays, Limelight,
  webcam, battery, hub link.
- `GameModel`, `Referee`: balls, HIVE, FLOWERs, scoring, and fouls.
- `PartnerBot`, `SimDriver`: scripted partner and driver (real `Bindings`).
- `FaultInjector`, `LoopPeriodSampler`: faults and measured loop periods.
- `MatchRunner`, `MonteCarlo`: one match with a WPILOG, or many seeds.
- `ReplayHarness`: replays a log through `Robot`, compares outputs, and stops at the first loop-index gap.

## 22. Build order (each milestone ends in passing tests)

All milestones before M9 run on the desktop (no Queen Bee app on the team hub). FieldLab work (M2) needs the user
present for any motion, and runs only if the user allows FieldLab on the StarterBot (decision 10).

**Release tags.** Each milestone that passes ends with an annotated git tag and short release notes (what works, what
is still [est] or [VERIFY], the Kinetic pin): `v0.0-m0` through `v0.9-m9`, then `v1.0.0` for the first event build.
Tags are made by the team, not by this design workflow.

| # | Milestone | Done when these pass |
|---|---|---|
| M0 | Re-layout and pin: refresh the build from the template, sync `lib/qb-prerelease`, move the skeleton's kept logic and tests, `extract.py` and `emit.py`, generated `QbConfig` and `Ports`, CI with guards | Kept skeleton tests green in their new packages; `ArchitectureTest`; `KineticManifestTest`; `emit.py --check`; generated invariants; the guard job |
| M1 | IO seam and worlds: every IO with hardware, sim, and replay versions; `HardwareParts` compiles; `SimParts` with simple plants at 2 ms; `InputLog`, `TuningShadow`, `LoopTimer`, `TxCounter`, `PhaseGuard`; Pedro-on-JVM spike | Sim drives a square under Pedro (or the flagged sim follower); `ReplayParityTest` bit for bit; `InputsRoundTripTest`; `TxBudgetTest` for IDLE and driving; `ZeroAllocTest` in match mode; `UpdateOrderTest`; spike verdict recorded |
| M2 | FieldLab (can start during M1): app, benchmarks, field tests on the StarterBot | FieldLab unit tests; `data/fieldlab.json` filled (transaction costs, CPU factor, loop histogram, Limelight latency, HIVE tag poses per tilt state); `CpuBudgetTest` uses the measured factor; `LoopPeriodSampler` uses the measured histogram |
| M3 | Localization: `QbLocalizer` driving `KineticPoseEstimator` (SHADOW), `CameraChain`, `TagSolver`, `RangeLayer`, `PoseUncertainty`, `TagMap`, `PoseViews` | Unit tests for every gate and reason (Queen Bee's and the estimator's); `EstimatorWiringTest`; moving-camera geometry; HIVE tilt states; slew test; sim runs with Limelight dropouts, a blocked wall sensor, Pinpoint slip, and Pinpoint runtime loss with return stay within error bands; `ModeCompare` SHADOW vs APPLY |
| M4 | Shot: `BallSpec`, flight and launch models, `buildShotSurface`, solver, fire gate, camera-relative aim, `ShotArc` | Closed-form and drag tests; vector solve vs Newton cross-check within 1 cm; every fire reason; surface hash and MATCH_LOCK WARNING behavior; solver budget and operation counts; the team's measurement procedures written |
| M5 | Superstructure and TeleOp: sub-machines, `GateCrank`, interlocks, clearance map, `TurretZero` and re-home, `DegradedModes`, EH-loss handling, `Bindings`, TeleOp modes, `HealthReport` | Interlock and clearance fuzz tests; gate crank recovery tests; turret jump and re-home tests; EH-loss sim test (no action on zeroed encoders); `BindingsTest`; a sim TeleOp match scores with `SimDriver`; `TxBudgetTest` for every superstructure state |
| M6 | Mode 2 and the command layer: `RouteLibrary` ported, `TaskExecutor`, `QbCommands`, `KineticToPedro`, `AutoSelector`, `Handoff`, `buildLegs` | `RouteValidator` and `RouteAnalysis` on every route, both alliances; every route LEAVEs and PARKs in the sim; converted path shape within 0.25 in [est]; APK-only route loading under MATCH_LOCK; command tick allocation measured |
| M7 | Mode 1: planner on the worker, `LegTable`, `PlannerFallback`, Monte Carlo | Planner determinism; replay with logged worker results; fallback test (late and thrown plans); stale-result test; Monte Carlo table: Mode 1 vs Mode 2 on mean and worst 10% |
| M8 | Kinetic views, Robot Check, booklet, beta hooks: Test Day `ROBOT-CHECK.md` and `PRE-MATCH.md`, `QbRobotCheck`, booklet generator, `robot3d.json` POIs, self-check adapter, `BetaGuard` | Script-step match test; booklet golden files; POI vs `QbConfig` test; `BetaGuard` tests; `CompetitionParityTest`; whole-match sim regression on 20 seeds |
| M9 | Queen Bee bring-up on its own hub: Robot Check, mechanism tuning in Kinetic, Drive Tuning for Pedro, gate and shot calibration, hub benchmark, KB beta tests | Robot Check passes on the robot; `QbHubBenchmark` meets the section 5.7 gate targets (or the levers are in); `measured.json` replaces [est] values; first golden logs from the real robot replay bit for bit; KB results recorded |

## 23. Risks

| # | Risk | Handling |
|---|---|---|
| A1 | Hub transactions cost more than the middle case | FieldLab measures first; levers in 5.7 become required; the fire gate refuses after overruns |
| A2 | Pedro 3 will not run on the desktop JVM, or not without a hardware map | M1 spike; flagged sim follower; Pedro owns the motors with counted writes as a robot fallback |
| A3 | The AprilTags ride tipping HIVE cells | `TagMap` per tilt state measured in FieldLab; `TAG_ON_MOVING_CELL`; walls and contacts as independent anchors |
| A4 | Live Kinetic planning is slow on the hub, allocates a grid per call, or is not safe off the OpMode thread | Never on the OpMode thread while RUNNING; worker only after the G22 test and FL-03's per-use deadline, with a ratcheted allocation allowance; the desktop leg library is the cache and fallback; G21 asks for grid reuse |
| A5 | Kinetic command trees or `Kinetic.inputs` allocate per loop | 10 Hz adapters, rotating slices, practice-only budgets; a small Queen Bee command core as a fallback |
| A6 | Turret encoder shares `frontLeft`'s port | Offset zero, jump watch, arithmetic repair, raw counts in `Handoff`, post-START re-home (default OFF) |
| A7 | S1 sees a fast POLLEN for about 10 ms, so about half the balls could stay UNKNOWN and auto-fire would refuse them | `IndexMachine` typing recovery (slow crossing, second sample at P1); fire an UNKNOWN ball when both piece checks pass; S1 integration period in the sim; UNKNOWN-rate gate on the bench and in the sim regression |
| A8 | The gate crank has no phase sensor | `GateCrank` re-phase, timeout, recovery; a sensed servo as a hardware option |
| A9 | Expansion Hub loss in a match | `EH_LOST` safe holds, EH quarantine with a 2 Hz probe so timeouts do not stretch the loop, dirty-mark and re-queue on return, re-zero, alert |
| A10 | Shot model inputs unmeasured (mass, Cd, CL, efficiency, flywheel ratio) | Team procedures; fire gate refuses doubtful shots; trims from logged shots; the sim's own "true" values |
| A11 | Saved Kinetic tunables stay active in matches (R3) | Robot Check snapshot step; surface mismatch is a WARNING with the committed asset; `DISABLE_` flags shown in red |
| A12 | Kinetic features slip past 1.9.0 or 1.10.0 | Adapters small and isolated in `kinetic/gaps`; nothing else depends on them |
| A18 | Pedro reads wall-clock time, which breaks replay | M1 spike lists every Pedro time source; inject the clock or never decide on `isBusy()` or Pedro timeouts; `DeterminismTest` at 10x and 0.1x speed |
| A19 | The front REV 2m read blocks the loop | Non-blocking status poll and range read at the measurement rate; FL-01 measures it; analog front sensor as the fallback |
| A20 | Competition mode not on during a match (R704), including the AUTO-to-TeleOp transition | `MATCH_LOCK` builds call `Kinetic.competitionMode(true)` in every match OpMode's `init()`; `QbAuto.stop()` never clears it; the event checklist requires the Driver Station flag file; `MatchOpModeCompetitionTest` and `CompetitionGapSimTest` |
| A13 | Determinism breaks quietly | Architecture tests and golden-log replay in CI |
| A14 | FieldLab replaces the team app on the StarterBot hub | Checklist with reinstall and the team's Robot Check; never on competition days |
| A15 | Size of the codebase for a student team | One pattern repeated in every subsystem; generated config; beginner docs; small classes |
| A16 | Values still open in CAD (pod offsets, lift limits, flywheel ratio, Limelight 100 mm code constant vs 95.0 mm CAD, IMU orientation) | Status marks in the JSON; PLACEHOLDER report; "CAD approved" builds refuse them |
| A17 | MIT license for ported StarterBot code without the team's OK | Ask the user first (section 24) |
| A21 | The user's email published in commit metadata of the public repo (cannot be undone after a push) | Noreply `user.email` per repo after the user answers G1; pre-push hook and CI `check_authors.py` (3.1, 18) |
| A22 | A blocking call on the OpMode thread (EH probe, I2C timeout) leaves the CH outputs at their last command | `EH_PROBE_MAX_MS` cap and stop rule; per-device I2C back-off; turret taper and lift end power sized for `T_WORST` (7.2) |
| A23 | S2 fails quietly and the count is wrong (G407) | `S2Health`, `S2_FAULT` cap 3, FLOWER picks refused (7.2) |
| A24 | The shovel's FLOWER pull is ruled illegal (open G418 Q&A) or fails the bench test | `FLOWER_PULL_ENABLED` off by default; routes lose only their FLOWER tail (10.4) |

## 24. Open decisions

For the user:
1. May ported StarterBot code be published under MIT in the public repo?
2. Hold-fire button for AUTO_SCORE: LS press hold or D-pad left hold?
3. TeleOp mode chosen in INIT with a 1 s hold, replacing the press toggles in `controls.json`?
4. Turret servos on one signal Y to save a write per loop (wiring plan change)?
5. Post-START turret re-home when the zero is lost and cannot be repaired without motion (the INIT rule stays:
   nothing moves in INIT)? Default until answered: **OFF** (no turret shots, amber LED, a Driver Station line). The
   arithmetic repair, which moves nothing, is always on.
6. Gate crank: keep the 25-4 with timing and S2 re-phase, or a sensed servo (Axon with feedback) for the gate?
7. Limelight offset constant. Default (the user's decision 8b): **100 mm** in the code; the CAD's 95.0 mm to the lens is
   shown as a conflict, and the mount calibration (`LOCALIZATION.md` 8.9) measures the real value. Question: switch
   to the measured value once it exists?
8. AUTO uses the TeleOp acceleration caps (0.328 g and 0.284 g) by default, on Pedro's output and in the leg times.
   Should they be relaxed in AUTO? Default: no.
9. With no Pinpoint, should AUTO run a timed LEAVE?
10. FieldLab on the StarterBot hub between events, with its own hardware configuration, and the `shared/bench` math
    kernels counted as robot-agnostic?
11. (P1, from `PORT-MAP.md` 16) LT as the nearest-element assist (FLOWER pull, GARDEN corner, LOADING ZONE catch)
    instead of FLOWER only? Default until answered: FLOWER only. `PORT-MAP.md` 16 lists P2 to P9 as well.
12. The preset hand shot (D-pad up hold in AUTO_SCORE and AIM_ASSIST; RT in MANUAL, `PORT-MAP.md` 6.2) follows the
    user's rule: **no fix, no shot** (`NO_RECENT_FIX` applies to it too, `SHOT-PHYSICS.md` 12.3). Question: should the
    hand shot ever be exempt (with a "no fix" Driver Station warning)? Default: no.
13. In `MATCH_LOCK` builds, match OpModes turn on Kinetic competition mode themselves in `init()`, `QbAuto.stop()` never
    clears it, and the event checklist requires the Driver Station flag file (section 14). Default: yes.
14. If FL-01 shows the front REV 2m cannot be read without blocking, swap it for an analog laser (a hardware change)?
15. (G1) Commit author email for the public repo: the saved commit style keeps the user's Gmail as the author, which
    the public-repo rule forbids. Use the GitHub noreply address in this repo (3.1)? Default: yes, and nothing is
    pushed until answered.
16. (L1) Wall gate: keep +/-30 mm with no escape (the user's rule; the escape is built but off)? Default: keep it.
17. (L3) Keep Queen Bee's own fusion (`QbFusion`) instead of `KineticPoseEstimator`? Default: no (the final
    `ROADMAP.md` says INTEGRATE; keeping it would override that verdict).
18. (S4) Allow hood 80 deg against the hard stop for the FLOWER lob only (a deliberate exception to the 79 deg soft
    limit)? Default: yes, but the lob stays off (`SHOT-PHYSICS.md` 7.5).
19. (F1) `FLOWER_PULL_ENABLED` stays off until the G418 Q&A answer and the shovel bench test both pass? Default: yes.
20. (U1) A proposed exception to "holds, not toggles": the TeleOp FLOWER pull finishes its drain after LT is released
    (`AUTO-PLANNER.md` 17.2). Default until answered: strict hold.

For the Kinetic session, answered by the final files (2026-12-11): the copy command and public copy
(`INTEGRATION.md` 2.3 and 2.4), live planning on the robot (3(c)), competition mode (3(g)), and which gaps get a
release (`ROADMAP.md` 4; `KINETIC-PLAN.md` 0.1). Still open, filed in `kinetic-requests.md`:

1. Is one `KineticPathfinder` instance per thread safe (G22), and can a grid be reused (G21)?
2. Do `KineticCommand` trees and `Kinetic.inputs` allocate per call, and what does `Kinetic.inputs` cost per group on
   a hub? (`KineticMechanismControl.update` allocates about 200 bytes per call, `INTEGRATION.md` 3(e).)
3. A tunable-change stream and a config hash on saved tuning, for input-level replay (G25: settings snapshot is
   WAIT 1.10.0).

## 25. Changes merged from the detail specs (the merge ledger, 2026-12-11)

This file is the single plan to build from. Every "changes needed in ARCHITECTURE.md" item in the detail specs is
listed here with its verdict, and each of those spec sections is now marked resolved. Verdicts:
- **APPLIED:** the text is in this file now (the section is named).
- **BY REFERENCE:** this file adopts the spec's text as its own and points to it, so the detail lives in one place.
  The rule: a spec's class list, package additions, test list, and tunable list are part of sections 4, 18, and 21 of
  this file; the spec section named is the authority.
- **REPLACED:** superseded by a later decision in this fix pass (the replacement is named).
- **REJECTED:** not adopted (the reason is given).

### 25.1 `PORT-MAP.md` 17

| Item | Verdict |
|---|---|
| C1 Kinetic files FINAL | APPLIED (0, 14.1) |
| C2 class list additions | BY REFERENCE (`PORT-MAP.md` 3, 4, and 17 C2 are part of 21) |
| C3 `booklet/` package | BY REFERENCE (test source set, never in the APK) |
| C4 `UP_CELL_UNKNOWN` | BY REFERENCE (`FireReason`, 9.4; `SHOT-PHYSICS.md` 12) |
| C5 bindings and MANUAL switch | APPLIED in part earlier (10.1 names `PORT-MAP.md` 6.2 as the one Bindings table); P2 to P9 stay user questions (README) |
| C6 TeleOp worker jobs SPOT and PARK | APPLIED (5.2: each job carries its own inputs; never on the OpMode thread while RUNNING) |
| C7 light colors | BY REFERENCE (`PORT-MAP.md` 6.7) |
| C8 UNKNOWN TeleOp start count | BY REFERENCE (`IndexMachine`, 10.2) |
| C9 Mode 2 menu | REPLACED: the M2- menu of `AUTO-PLANNER.md` 15.1 with fire-all-4 (11.3; `PORT-MAP.md` 7.5 to 7.9 rewritten to match) |
| C10 Robot Check classes | BY REFERENCE (16, 21) |
| C11 port tests | BY REFERENCE (18) |
| C12 skeleton fates | BY REFERENCE (20) |
| C13 decisions P1 to P9 | APPLIED (24 item 11; P2 to P9 in README; P5 resolved as fire-all-4) |

### 25.2 `KINETIC-PLAN.md` 30

| Item | Verdict |
|---|---|
| 1 `KineticHooks` to `KineticPort` | APPLIED (6.3; renamed in every design file) |
| 2 tunable listener | BY REFERENCE (13; `KINETIC-PLAN.md` 30 item 2) |
| 3 logic reads `TuningShadow` only | APPLIED (15 determinism rules; worker jobs carry copies, 5.2) |
| 4 Pedro adapter topics | APPLIED without `Field/KineticShadow` and `Field/Fused` (8.2: the estimator is the fusion and publishes its own group) |
| 5 command clock on the robot | BY REFERENCE (5.1, 19) |
| 6 pin rows | REPLACED earlier (pin 7128e3c) |
| 7 library OpModes outside `BetaGuard` | BY REFERENCE (14.1; `KINETIC-PLAN.md` 27.3) |
| 8 `Kinetic.inputs` cost | BY REFERENCE (QB-BT-01) |
| 9 command timeouts | BY REFERENCE (11.1) |
| 10 G402 footprint | BY REFERENCE (10.4) |
| 11 Kinetic tests | BY REFERENCE (18) |
| 12 POI test | BY REFERENCE (22 M8) |
| 13 request ids | REPLACED earlier (G1 to G32, K1 to K8) |
| 14 open items | APPLIED (24, README K1 to K3) |
| 15 layout additions | BY REFERENCE (3) |

### 25.3 `AUTO-PLANNER.md` 24

| Item | Verdict |
|---|---|
| 1 Kinetic files FINAL | APPLIED |
| 2, 3 package and class list | BY REFERENCE (4, 21; plus `PlannerConfig`, APPLIED in 21) |
| 4 TeleOp `EndgameAdvisor` job | APPLIED (5.2 job list; carries its own inputs) |
| 5 `TIP_PENDING` | BY REFERENCE (9.4) |
| 6 FLOWER 60 s interlock | APPLIED with `FLOWER_PULL_ENABLED` (10.4) |
| 7 leg library | APPLIED earlier (11.1, live planning with the library as the cache) |
| 8 hand-off beliefs | APPLIED (11.1 `Handoff`, written every loop) |
| 9 task list and sequence count | APPLIED; the count is REPLACED by the one plan budget (432 leaves, 600 nodes, 11.2) |
| 10 Mode 2 port order | APPLIED (11.3, M2- ids) |
| 11 G31 row | APPLIED earlier (14) |
| 12 planner tests | BY REFERENCE (18; `PlannerBudgetTest` and `OpCountTest` share the cap) |
| 13 U-1 to U-5 | APPLIED (24 item 20 for U-1 as a proposed exception; README U1 to U5) |

### 25.4 `SHOT-PHYSICS.md` 23

| Item | Verdict |
|---|---|
| 1 RK4 step sizes and runs | APPLIED (9.1: run A and run B, at most 500 steps) |
| 2 rebuild triggers | BY REFERENCE (9.3) |
| 3 `VERIFY_STALE`, `UNCALIBRATED` | BY REFERENCE (9.4) |
| 4 shot classes | BY REFERENCE (21) |
| 5 observer and miss rows | BY REFERENCE (14) |
| 6 `StrictMath`; same step size for bit identity | APPLIED (15) |
| 7 event air settings | BY REFERENCE (13, 16) |
| 8 `data/shotfit/`, `tools/shotfit/` | BY REFERENCE (3) |
| 9 7 or 16 launch angles | APPLIED (9.1 diagram) |
| 10 auto-fire thresholds | BY REFERENCE (12) |
| 11 M4a to M4d | BY REFERENCE (22) |
| 12 toward-HIVE motion limit | BY REFERENCE (9.4) |
| 13 launch model with feed speed | APPLIED (9.1) |
| 14 notes fix | Not an ARCHITECTURE item (notes are history) |
| 15 PWM frame, observer error, UNKNOWN worst loop | APPLIED (5.1 logged read-to-write input; 9.1 worst loop; 18 operation counts) |

### 25.5 `LOCALIZATION.md` 20.3

| Item | Verdict |
|---|---|
| 1 localization classes | APPLIED in part (21: `QbLocalizer`, `RangeLayer`, `PoseUncertainty`); the rest BY REFERENCE (`LOCALIZATION.md` 16) |
| 2 `OffsetFilter` covariance at the robot | REPLACED by `PoseUncertainty` (8.1) |
| 3 Pinpoint reset at the INIT confirm | APPLIED (8.1 backbone; README L2 still asks the user) |
| 4 process-noise terms | BY REFERENCE (`LOCALIZATION.md` 7.2) |
| 5 wall sensor numbers and reasons | APPLIED (8.1: 10 deg, about 179 mm, +/-30 mm with no escape by default) |
| 6 tag gates | APPLIED (8.1 names the list and the estimator's reasons) |
| 7 Queen Bee's own tag solve | APPLIED (8.1) |
| 8 consumer table | APPLIED in part (8.2); `DriveToPose` rows BY REFERENCE (`LOCALIZATION.md` 11.4) |
| 9 `POSE_UNCERTAIN`, `NO_RECENT_FIX` | BY REFERENCE (9.4) |
| 10 IMU slot in heading mode | BY REFERENCE (5.5) |
| 11 `WallSensors` split | BY REFERENCE (21) |
| 12 `ShadowCompare` practice only | REPLACED: there is no `ShadowCompare`; the estimator is the fusion (8.1) |
| 13 `PINPOINT_RESET`, `CAMERA_POSE_UNKNOWN` | APPLIED (7.2 Pinpoint and CH reset rows; `LOCALIZATION.md` 14) |
| 14 frames | BY REFERENCE (12) |
| 15 localization tests | BY REFERENCE (18; `LOCALIZATION.md` 18) |
| 16 risks A18, A19 | BY REFERENCE (23; `LOCALIZATION.md` 20.3) |
| 17 open decisions | APPLIED (24 items 16 and 17; README L1 to L3) |
| 18 Kinetic files FINAL | APPLIED |

### 25.6 `TEST-PLAN.md` 14

| Item | Verdict |
|---|---|
| 1 pure match programs | BY REFERENCE (4, 19, 21) |
| 2 `StrictMath` | APPLIED (15, with `SHOT-PHYSICS.md` item 6) |
| 3 `QbHubBenchmark` replays a bench log | BY REFERENCE (18, 22 M9) |
| 4 allocation wording | APPLIED (18: 0 bytes from Queen Bee code; Kinetic, Pedro, and pathfinder allowances ratcheted) |
| 5 `LoopTimer` diagnostics only | APPLIED (5.1, 15) |
| 6 one match per JVM | BY REFERENCE (18, 19) |
| 7 wall top and rail | APPLIED (8.1 uses the official wall top) |
| 8 `fieldlab.json` contents | BY REFERENCE (3, 17) |
| 9 FieldLab cards | APPLIED earlier (17) |
| 10 CI order and nightly | APPLIED (18, plus the commit-author guard) |
| 11 `ShotFitCli` | BY REFERENCE (16, 21) |
| 12 `TxBudgetTest` window | BY REFERENCE (5.4, 18) |
| 13 test tree additions | BY REFERENCE (4) |
| 14 logged `RobotState` snapshots | BY REFERENCE (15) |
| 15 OpMode groups | BY REFERENCE (21; adds `QbPitUnlock` to "QB Pit") |

### 25.7 `CONFIG-GEN.md` 17

| Item | Verdict |
|---|---|
| 1 data and tool files | BY REFERENCE (3) |
| 2 config classes | BY REFERENCE (4, 21) |
| 3 SI units with `_DEG` twins | BY REFERENCE (13) |
| 4 hand-written invariants test | BY REFERENCE (13) |
| 5 directions in `measured.json` | BY REFERENCE (13) |
| 6 Limelight offset | APPLIED with the user's 100 mm as the code constant and the CAD's 95.0 mm shown as a conflict (13, 24 item 7) |
| 7 flywheel ratio | BY REFERENCE (13) |
| 8 clearance-map grid | BY REFERENCE (10.5) |
| 9 frames and tracking point | BY REFERENCE (12) |
| 10 config CI job | APPLIED (18) |
| 11 port names | BY REFERENCE (6.2) |
| 12 Kinetic map rows | BY REFERENCE (14) |

## Appendix A. Judge errors and where they are fixed

| Error (proposal) | Fix in this design |
|---|---|
| Fixed 20 ms tick contradicts its own targets (perf-first) | Free-running loop; targets are loop-period percentiles that the middle-case estimate meets (5.7) |
| Gate phase "from the indexer encoder and S2 edges" (perf-first) | The gate is a separate continuous servo with no encoder; `GateCrank` estimates phase open-loop and re-phases on S2 edges (10.3) |
| Rule-driven stops could be deferred; keep-alive writes uncounted (perf-first) | No write cap or deferral; every stop sent the same loop; keep-alive is one output per 5 loops and counted (5.4, 5.6) |
| Sim steps at T and cannot overrun (perf-first) | 2 ms physics, loop period sampled from measured data with overruns (19) |
| WriteScheduler cap below the moving-shot write count (perf-first) | WriteScheduler removed (5.6) |
| 62.58 counts per deg without the 2.75 ratio (perf-first) | 8192 x 2.75 = 22,528 per turret turn = 62.58 per deg, ratio applied in `Turret` only (6.5) |
| Tags BUILD for open gaps and WAIT for things that exist now (perf-first) | After the final ROADMAP.md, gap rows are WAIT with a named release or BUILD with the request kept open; Drive Tuning, `KineticPath.parse`, and `KineticPoseEstimator` are INTEGRATE (0, 14) |
| AUTO_SCORE fires only while RT is held (perf-first) | The robot fires on its own when the gate passes (12) |
| Field-test app as a product flavor (perf-first) | Separate small FieldLab project (17) |
| No drive team booklet; custom binary log plus converter (perf-first) | Generated booklet (16); WPILOG written directly (15) |
| Loop budget misses its own targets at 1.5 ms (frc-io) | Three cost cases; gate targets met by the middle case; levers required in the slow case (5.7) |
| Planner slice 1.5 ms is below the cited 2 to 4 ms (frc-io) | The planner runs on the worker, not the main thread (5.2, 11.2) |
| Log size "about 15 MB" (frc-io) | About 3.6 to 5.1 MB per 158 s match, INIT counted separately (15) |
| Shot-surface hash mismatch FATAL under MATCH_LOCK (frc-io) | WARNING; the committed asset is used and scoring stays on (9.3) |
| In-match pathfinder calls on the main thread cannot be sliced (frc-io) | The one pathfinder rule: never on the OpMode thread while RUNNING; INIT only on the main thread; the worker after G22 and FL-03's per-use deadline; otherwise the leg library or `RoadPlanner` cache (5.2, 11.1) |
| INIT leg cache of about 380 calls and INIT surface rebuild with no defined end (frc-io) | Legs built on the desktop; rebuild behavior defined when INIT ends early; rebuild time measured once (9.3, 11.1) |
| Jam detection by current, uncounted (frc-io, kinetic-native) | Encoder velocity against command; current only in Robot Check (5.3, 7.2) |
| Tunable changes "logged" without a stream (frc-io) | `TuningShadow` diff each loop, logged and replayed (13) |
| "com.kinetic may not compile without the SDK" overstated (frc-io) | Notes say it runs on a desktop JVM; a separate sim module stays possible [VERIFY] (18) |
| Drive Tuning tagged WAIT 1.10.0 (frc-io) | INTEGRATE now (12, 14) |
| `Kinetic.inputs` not used (frc-io) | Every Inputs class published (6.1) |
| Pinning unreleased Kinetic in a public repo not noted (frc-io, perf-first) | Pin `lib/qb-prerelease` 7128e3c in `kinetic.pin`; `INTEGRATION.md` 2.3 allows a public copy (14) |
| Mode 2 loads the newer of APK and SD-card copies (kinetic-native) | APK copy only under MATCH_LOCK; route hash shown in INIT (11.3) |
| Gate "timed half-turn steps" vs one full turn per ball (kinetic-native) | One full turn per ball (10.3) |
| Pedro adapter every loop, excluded from the allocation test (kinetic-native) | Called at 10 Hz, off in competition mode; match path allocation is 0 bytes from Queen Bee code, with Kinetic, Pedro, and worker-pathfinder allowances ratcheted and the `auto-path-follow` scenario measured (12, 18) |
| Worker calls Kinetic planning off-thread without a check (kinetic-native) | Worker calls pure Queen Bee code only until the check passes (5.2) |
| `Kinetic.inputs` cost unmarked (kinetic-native) | Rotating slices, measured, [VERIFY], practice budget (6.1, 18) |
| Fusion slew 0.25 in per loop (kinetic-native) | About 2 in/s and 5 deg/s scaled by `dt` (8.2) |
| Several gaps tagged WAIT with no release (frc-io, kinetic-native) | Resolved by the final ROADMAP.md: WAIT with a named release or BUILD with the request open (0, 14) |
| Per-transaction costs below the source (kinetic-native) | Middle case uses 2.5 to 3 ms reads; slow case 4 ms (5.7) |
| Replay re-runs the worker (kinetic-native) | Replay feeds logged results back (5.2, 15) |
| 150 ms planner timeout not reproducible in replay (kinetic-native) | The fallback decision is a function of logged inputs (11.2) |
| Sim worker delay fixed at 2 loops (kinetic-native) | Delay sampled from measured hub compute times (5.2) |
| `Kinetic.inputs` INTEGRATE without noting it is unreleased (kinetic-native) | Tagged INTEGRATE (pinned; ships 1.10.0) [VERIFY against ROADMAP.md] (14) |
| Mode 2 as `.kauto` called "INTEGRATE the files" but needs two adapters (kinetic-native) | Mode 2 stays Step-list data; `.kauto` waits for G3 and G13 (11.3) |
| Shot-surface rebuild time 1 to 2 s vs 10 to 20 s (frc-io, perf-first) | One rebuild rule that does not depend on the time: never required at INIT, never while RUNNING; FieldLab still measures it (9.3) |
