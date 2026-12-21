# Queen Bee code architecture

Status: CHOSEN DESIGN, 2026-12-11; reconciled 2026-12-12 with the final Kinetic files, Kinetic's one-person testing
spec, the simulator and championship research, and the field values (section 25.8; game-manual values since 2026-12-14), and with Kinetic's FINAL
answers to the requests (`REQUESTS.md`, 2026-12-12; section 25.10); the user decisions of 2026-12-12 (U2, A5, J1, S3,
R1, the FLOWER pull and the lob on) and of 2026-12-13 (DEC-12 risk-aware endgame, shovel v2, the 4-week timeline)
are applied (25.11, 25.12). M0 started on 2026-12-12. This file replaces
the three earlier proposals as the plan to build from.
`PORT-MAP.md`, `TEST-PLAN.md`, and `KINETIC-PLAN.md` follow it.

Robot: Queen Bee, FTC team 38063's 2026-27 BIOBUZZ robot (concept H; the FLOWER shovel is being redesigned as shovel
v2, full robot width on front-corner pivots, FLOWER only, 10.2; Limelight on shooter plate L, four wall sensors on the
side midlines). Rules: Competition Manual TU13. TU13 changed no rule from
TU12 (`proposal/h/field/MANUAL-TU13.md`).

## 0. How to read this file

**Marks.** [VERIFY] = not measured or not checked yet. [est] = an estimate. [TUNE] = set on the robot or in the sim.
[MEASURE] = the team measures it. [VERIFY with the user] = a decision the user has not made yet.

**Kinetic gates.** On 2026-12-11 the Kinetic session's Queen Bee handoff files `INTEGRATION.md`, `ROADMAP.md`, and
`BETA-TESTS.md` all say STATUS: FINAL, for the pin `lib/qb-prerelease` at commit 7128e3c (library tree 7eaa9c5). The
reconciliation pass of the same day applied them to this file. `KINETIC-PLAN.md` section 0.1 holds the reconciliation:
the pin, the copy and check steps (`INTEGRATION.md` 2.4 and 2.5), the gap-to-tag table that overrides any older tag,
and the map from the old QB-BT test ids to Kinetic's KB ids. The second reconciliation pass (2026-12-12) resolved every
[VERIFY against INTEGRATION.md], [VERIFY against ROADMAP.md], and [VERIFY against BETA-TESTS.md] mark from the final
files and, where they were silent, from the pinned source itself (`lib/qb-prerelease` 7128e3c, read only); **none is
left**. A fact only a hub can settle now carries [MEASURE] with the KB or FieldLab card that measures it. APIs that
`ROADMAP.md` 3 calls Moving (for example `Kinetic.inputs`) are re-checked at every re-pin by the pin test (section 14).
The guard and power-cap lines below are superseded by the de5542d re-pin; see the note at the top of 14.1.

**One-person testing.** Kinetic is redesigning every test and tuning page for one person (`SOLO-TESTING-SPEC.md`):
Phase A is app-side (planned, not built yet; the spec says "Nothing is built yet"); Phase C would later add
robot-side guards inside Kinetic's own test OpModes (stall and frozen-localizer stops, gamepad B or BACK stop, A to
confirm, Driver Hub prompts) through a re-cut of the pin, at a time that is the user's decision D6 in that spec.
Queen Bee does not depend on today's Drive Tuning or Mechanisms page steps (procedures name the KB id and the goal),
and it does not duplicate the Phase C guards in Kinetic's OpModes; its own OpModes use `BetaPrompts` (BUILD as a thin
adapter for request G42, 14.1), because Phase C gives nothing to a team's own OpMode. Kinetic's answer (`REQUESTS.md`
G26 and G42, 2026-12-12): Phase C is PLANNED on train-solo (its release is decision D7), and a public
`KineticTestGuard` for team OpModes is PROPOSE.

**Capability tags.** Every capability in this design has one tag:

| Tag | Meaning | What Queen Bee writes |
|---|---|---|
| INTEGRATE | Kinetic has it: published v1.8.3, or in the pinned `lib/qb-prerelease` copy. | Direct calls to the public `com.kinetic` API. |
| WAIT (release) | Kinetic plans it for a named release (1.9.0 or 1.10.0). | Only a thin adapter in `kinetic/gaps/`, headed `KINETIC-GAP <id>: remove when <release> lands`. |
| BUILD | Queen Bee owns it: game-specific (BIOBUZZ physics, planner task values, HIVE model), robot-specific (Queen Bee's mechanisms), or Kinetic has no plan for it in the final ROADMAP.md. | Full Queen Bee code. Each BUILD row says why. A BUILD row whose gap request is still filed names it (for example "BUILD; request G10"). |

There is no "release not named" tag any more. The final ROADMAP.md named a release for some gaps and none for the
others; every gap without a named release became BUILD, and its request stays open in `kinetic-requests.md` in case
Kinetic picks it up later. Each tag in this file matches the verdict in `ROADMAP.md` 4 for its item; where Queen Bee
deviates from a ROADMAP suggestion (the Pedro adapter rate, `Kinetic.chooser` in matches, `KineticAuto.pathfindTo`),
the row says why.

**One WAIT without a release number.** The Phase C robot-side test guards of `SOLO-TESTING-SPEC.md` 5 are planned
library work, not built yet, that would reach Queen Bee through a re-cut of `lib/qb-prerelease`, not through a numbered
release (the spec leaves the release open, its decisions D6 and D7; D6, Phase C's timing, is the user's call). The
spec holds Phase C until "the user resumes library pushes" (`SOLO-TESTING-SPEC.md` 1 G5 and 5); that suspension covers
only the StarterBot team repo (`INTEGRATION.md` 7), so for Queen Bee the trigger is the re-cut Kinetic names. Phase C
puts its guards inside **Kinetic's own** test OpModes (its file list is `KineticTestRunner`, the drive and mechanism
test classes, and the internal `core/KineticCore` and `core/GamepadFeedback`), so the tag **WAIT (SOLO Phase C
re-cut)** covers only those library OpModes, and their thin adapter is the written checklist
`docs/beta/LIBRARY-OPMODE-SAFETY.md`, headed `KINETIC-GAP SOLO-C: remove when the Phase C re-cut lands` (14.1).
Phase C gives nothing to a team's own OpModes (`Kinetic.tuning.requireHold(true)` only makes Kinetic's own tests
require a hold), so Queen Bee's own prompt-and-stop class `kinetic/gaps/BetaPrompts` is **BUILD as a thin adapter**
(request G42; Kinetic: TEAM-BUILDS until a public `KineticTestGuard` ships), with exactly that class's proposed
signature and kept in step with Phase C's buttons and numbers (14.1).

**Repo.** The code lives in the **public** GitHub repo `Mercy-Robotics/38063-2026-B` (public since 2026-12-14),
MIT-licensed. It holds no official field CAD and nothing derived from it (game-manual field values only, decision
2026-12-14; `INTEGRATION.md` 7 bars field CAD from every repo), no email address, and no local user paths, and the
guards of 3.1 stay on.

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
   `Kinetic.loop()` last. No fixed-rate sleep: every controller uses the measured `dt`, capped and gap-checked by one
   `DtGuard` (5.1). Only the OpMode thread touches hardware or calls Kinetic.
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
8. **Fusion is Kinetic's (INTEGRATE, `ROADMAP.md` 4 item 11):** `KineticPoseEstimator` fuses odometry with the
   turret-corrected tag poses that Queen Bee solves from its per-tilt HIVE tag map (BUILD), first in SHADOW, then in
   APPLY after a sim and replay gate. Queen Bee builds only the wall-sensor and contact correction layer.
9. **Pedro follows, Kinetic plans, live.** Kinetic's pathfinder plans paths on the robot on the fly (the user's
   answer): `KineticPathfinder.find` for re-plans and goals that are not stored nodes (spills, seen balls, a blocked
   partner), with the partner as a moving keep-out circle. (`KineticAuto.pathfindTo` is not used in match code: it
   returns a command that drives with Kinetic's own holonomic controller, not Pedro, `ROADMAP.md` 4 item 3.) A desktop-built leg library
   is the cache and the fallback. Pedro is the single drive owner; Queen Bee's `KineticToPedro` (BUILD) turns Kinetic
   paths into Pedro chains. Mode 1 (adaptive planner) runs on one compute worker; Mode 2 is the ported StarterBot
   route data.
10. **The desktop match sim runs the real `Robot`** on sim IOs with 2 ms physics, loop timing charged call by call
    from the measured hub cost table (`SimTiming`, four timing modes, 19.1), fault injection, and a referee. It writes WPILOG files that Kinetic and AdvantageScope open today.

## 3. Repository layout

```
code/                                  public repo Mercy-Robotics/38063-2026-B, MIT
  README.md                            start here: what it is, how to build, run the sim, status line
  LICENSE                              MIT for Queen Bee code
  kinetic.pin                          the Kinetic pin: commit, tree, VERSION line, optional sha256 (INTEGRATION 2.4)
  KINETIC-LICENSE.md                   Kinetic's license note, kept outside the mirrored com/kinetic folder
  .github/workflows/ci.yml             build, tests, generator check, Kinetic manifest check, public-repo guards
  data/
    queen-bee.json                     generated from the CAD (value, unit, source, file hash, status), committed
    measured.json                      the team's robot measurements (win over CAD)
    fieldlab.json                      FieldLab results: the hub cost table (19.1), CPU factor, loop-period histogram,
                                       Limelight latency, HIVE tag poses per tilt state (measured numbers only)
  tools/
    qbdata/extract.py                  LOCAL ONLY: reads CAD and proposal files read-only, writes data/queen-bee.json;
                                       never opens cad/vendor/andymark or any field-CAD-derived file
    qbdata/emit.py                     reads only the JSON files, writes every generated file (section 13)
    guards/check_public.py             fails on field CAD or derived models, email addresses, local user paths
    guards/check_authors.py            fails if `git log --format='%ae %ce'` shows any address that is not a GitHub
                                       noreply address (CI, section 18; a report only, by the user's decision of 2026-12-14)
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

### 3.1 Repo setup (public)

The repo is public (2026-12-14; `BETA-TESTS.md` 1.3 writes results on that assumption), and `INTEGRATION.md` 7 bars
the official field CAD and models derived from it from every repo. So the files never carry the user's email, the
field CAD, derived models, or numbers measured in the CAD (game-manual values and our own field measurements are
fine), and `check_public.py` checks file contents on every push.
Commit metadata is public too, because every commit carries its author and committer addresses.

1. **Commit author (README G1, decision 15, answered by the user 2026-12-02, confirmed 2026-12-14):** keep the
   user's Gmail as the author; do not switch to a noreply address, and do not rewrite the history.
   `check_authors.py` only reports the addresses.
2. `tools/setup-repo` (run once per clone) sets `git config user.email` for this repo only to the chosen address and
   installs `guards/pre-push`.
3. The pre-push hook and a CI job both run `guards/check_public.py`; `guards/check_authors.py` runs in CI as a report
   only (the CI step "Commit authors (report only)").
4. `TEST-PLAN.md` 10.2 lists the CI jobs; the README's public-repo checklist names all three steps.

## 4. Package tree

Root package `org.firstinspires.ftc.teamcode` (the template's root, so a team that knows the template finds the same
top-level names). The skeleton's extra `queenbee` level is dropped.

```
QueenBee/TeamCode/
  kinetic.gradle                        from the pin's robot/kinetic.gradle (INTEGRATION 2.4 step 2): build info and
                                        source zip into the APK
  src/main/java/com/kinetic/**          pinned Kinetic copy, byte-identical to the pin's tree (nothing added inside)
  src/main/java/org/firstinspires/ftc/teamcode/
    Robot.java  RobotState.java         the template's names, Queen Bee's contents
    config/            pure     generated/ (QbConfig, Ports, ClearanceMap), QbTuning, TuningShadow, Bindings,
                                Topics, MatchLock
    core/              pure     Clock, DtGuard, LoopContext, LoopTimer, TxCounter, Alerts, Faults, HealthReport,
                                PhaseGuard, Mailbox, ComputeWorker, PowerModel
    math/              pure     Pose2, Vec2, Vec3, Angles (with circularMean), Interp, Rk4, Median, SlewLimiter,
                                HysteresisEdge, Kalman3
    io/                pure     every XxxIO interface, XxxInputs, XxxOutputs; Parts
    io/hardware/       SDK      HardwareParts, HubBulk, CachedMotor, CachedServo, CachedCrServo, SlowWriteQueue,
                                I2cSchedule, every XxxIOHardware, PedroLocalizerShim, PedroDrivetrainShim
    io/replay/         pure     ReplayParts, LogBackedIO
    subsystems/        pure*    Drive, Turret, Shooter, Lift, Indexer, Intake, Shovel, WallSensors, Vision, Leds
    localization/      pure     FieldPoseEstimator, QbLocalizer (uses KineticPoseEstimator), RangeLayer,
                                PoseUncertainty, OdomHistory, MechanismHistory, CameraChain, TagSolver, TagUpdate,
                                WallUpdate, ContactAnchors, RejectReason, PoseViews, TiltWatch, RangeCheck,
                                GyroGuard, PinpointSetup, OdometryGuard, StartAssert, HeadingGate, SpinWatchdog
    shot/              pure     BallSpec, FlightModel, LaunchModel, ShotSurface, ShotSurfaceBuilder,
                                ShotSurfaceLoader, MovingShotSolver, ShotSolution, FireGate, FireReason,
                                CameraRelativeAim, ShotTrim, ShotRecord, ShotArc, ShotPolynomial (planned, B)
    game/              pure     FieldGeometry, FieldFrames, Alliance, BallType, MatchClock, HiveModel, TagMap,
                                FlowerModel, BallQueue, RuleGuards, ScoreModel
    superstructure/    pure     Superstructure, Goal, Requests, IndexMachine, GateCrank, AimMachine, FireMachine,
                                ShovelMachine, LiftMachine, Interlocks, ClearanceClamp, TurretZero, TurretRehome,
                                JamWatch, DegradedModes
    drive/             pure*    PedroBridge, TeleOpDriveMixer, SpeedBudget, AccelCaps, DriveToPose, DockController,
                                MecanumMath
    auto/plan/         pure     Task, TaskMenu, TaskScorer, HorizonSearch, PartnerModel, TimingModel, LegTable,
                                PlanJob, PlannerFallback
    auto/routes/       pure     Step, StepKind, Route, RouteLibrary, RouteFlip, RouteValidator, RouteAnalysis
    auto/exec/                  TaskExecutor, QbCommands, AutoSelector, Handoff
    auto/paths/                 (reserved; the live-path classes live in nav/, AUTONOMY.md 7)
    world/             pure     WorldView, WorldTable, WorldStep, WorldModel, BallKind, TrackKind, FlowerState,
                                PartnerPreset, HiveBelief, FlowerBelief (AUTONOMY.md 4)
    perception/        pure     CameraModel, BallTracker, FreeSpace, SignTracker (AUTONOMY.md 5)
    nav/                        DriveGoal, PathRequest, PathResult, PathPlanner, PathService, LegLibrary, LegGraph,
                                BlockMap, JoinCheck, KineticToPedro, RoutePublisher (AUTONOMY.md 7)
    nav/avoid/         pure     LocalAvoider, AvoidResult (AUTONOMY.md 8)
    autonomy/                   AutonomyWiring, AutonomousTeleOp, DriverOverride (AUTONOMY.md 9)
    teleop/            pure     TeleOpMode, DriverIntent, ModePicker, Assists, ForcedPark
    telemetry/                  Publisher, DsScreen, ShotView, FieldDraw, Signals
    kinetic/                    KineticSetup; gaps/ (one thin adapter per open gap); beta/ (BetaGuard, BetaLog)
    logging/           pure     InputLog, LogSchema, LogMetadata, LogWriterThread (file I/O only)
    check/             pure     RobotCheckScript, RobotCheckRunner, PortCheck
    opmodes/           SDK      QbTeleOp, QbAuto, QbRobotCheck, QbPortCheck, tuning/*, beta/*
  src/main/assets/
    kinetic/                    kinetic.project.json, paths/*.kpath, robot3d.json (Queen Bee's own model POIs)
    queenbee/                   shot-pollen.bin, shot-nectar.bin, legs.bin, ROBOT-CHECK.md copy (all hash-stamped)
  src/test/java/org/firstinspires/ftc/teamcode/
    (unit tests mirror the main packages)
    arch/                       ArchitectureTest, UpdateOrderTest, KineticManifestTest, InputsRoundTripTest,
                                WallClockScanTest
    budget/                     TxBudgetTest, ZeroAllocTest, CpuBudgetTest, PracticeAllocBudgetTest
    replay/                     ReplayHarness, ReplayParityTest, golden logs
    sim/                        SimParts, SimWorld, plants/, GameModel, Referee, PartnerBot, SimDriver,
                                FaultInjector, SimTiming, IoCostTable, LoopPeriodSampler, MatchRunner, MonteCarlo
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
- **`DtGuard` (championship A1).** Step 1 computes `dt` once from the one clock read. Every limiter, integrator, and
  derivative divides by that measured `dt`, never a fixed period (1678 hard-codes 0.02 s). `DtGuard` caps the `dt` that
  limiters and integrators see at 0.05 s [TUNE], re-seeds every derivative and filter after a gap over 0.15 s [TUNE],
  and raises `LONG_GAP` (alert, log, and a mark on the loop graph). Kinetic mechanism control gets the **measured**
  `dt` (not the capped one) through its explicit-step overload `update(pos, vel, batteryV, dtSeconds)` (`ROADMAP.md` 4
  item 15), so it never reads its own clock for a step: the pinned `KineticMechanismControl` caps its own profile and
  integrator step at 0.1 s (`KineticProfile.MAX_DT`) but divides its velocity estimate and its battery filter by the
  true `dt`, so a capped value would distort both after a gap (`KINETIC-PLAN.md` 0.1 G33; request G33 asks for a
  configurable cap and a long-gap event). Every time-out in `BallQueue`, `GateCrank`, and `IndexMachine` runs on the
  loop clock.
  An EH probe loop (7.2, up to 65 ms) is therefore capped, not a gap; a stall over 0.15 s re-seeds.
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
| Kinetic server (the connection's reader thread and the broadcaster thread) | No | (Kinetic's own) | Tunable listeners run here, never on the OpMode thread (Kinetic's answer to B6: the reader thread for laptop edits, saves, and reverts; the broadcaster about once a second for values code assigned; no call at registration). `TuningShadow`'s listener only bumps a counter; the tuning diff in step 3 sees the change and logs it. Stops in competition mode (`INTEGRATION.md` 3(g)). |
| `ComputeWorker` (Queen Bee, explicit priority, see below) | No | Only the planning classes `KineticPathfinder.find`, `KineticTrajectoryGenerator`, and `KineticCollision`: static, pure, and never publishing, by Kinetic's G22 statement (`REQUESTS.md`, usable now). Each job reads its own immutable `KineticProject` copy and never writes a Kinetic public array. Never `KineticAuto`, a controller, or `KineticAutoPlan` | A `Mailbox` (lock-free triple buffer with sequence numbers). Step 3 copies a fresh result into `Inputs.worker`, which is logged. |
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
on-robot planning with `KineticAuto.pathfindTo(x, y, rotationDeg)` and `KineticPathfinder`. Queen Bee calls only
`KineticPathfinder.find(...)`, which returns a `KineticPath` that `KineticToPedro` hands to Pedro; `pathfindTo` returns
a command that drives through Kinetic's own holonomic controller (`ROADMAP.md` 4 item 3), so it appears only in beta
test KB-55. Each `find` call builds and allocates a grid of about 71 x 71 cells, runs A*, and fits curves, so one call
can take tens of ms on the hub (request G21 asks for grid reuse). Thread safety rests on Kinetic's G22 statement
(`REQUESTS.md`, 2026-12-12, usable now): `find`, `buildGrid`, `KineticTrajectoryGenerator.generate`, and the
`KineticCollision` checks are static, pure functions that allocate their own working data, share no mutable static,
never throw (`find`), and never publish; `KineticProject` and `KineticPath` are immutable and safe to share
read-only; public arrays (`KineticKeepOut.points`, `Grid.blocked`, and the like) are never written. `KineticAuto`,
`KineticHolonomicController`, `KineticMecanum`, and `KineticAutoPlan` stay on the OpMode thread. The rule, the same in `KINETIC-PLAN.md` 16.6, `AUTO-PLANNER.md` 10.2, and
`PORT-MAP.md` 3.5 and 14.4:

1. **While AUTO or TeleOp is RUNNING, the pathfinder never runs on the OpMode thread.** TeleOp assists and AUTO
   re-plans use the worker, or the stored leg library (`LegGraph`, `RoadPlanner` cache) when the worker is not
   allowed or is late.
2. **INIT only on the main thread** (one call per request, never per loop; its allocation is an INIT allocation).
3. **The worker is allowed after one gate,** FieldLab FL-03's per-use deadline (thread safety is Kinetic's G22
   statement; the two-thread JUnit test, two threads against a single-thread golden, stays as a check at every
   re-pin, so a library change that breaks the statement fails CI): a use is allowed live only if the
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
| Control Hub | Turret Through Bore (via `frontLeft`'s encoder port), hood feedback (analog 2), S3 laser (analog 0), left wall laser (analog 3), S2 break-beam (digital 3) | Pinpoint (I2C 3), S1 Color V3 (I2C 1), front REV 2m (I2C 2), hub IMU, battery voltage [VERIFY], motor currents |
| Expansion Hub | Flywheel, lift, intake, and indexer encoders and velocities; each motor's over-current status bit (`isOverCurrent` from the bulk data [VERIFY at SDK 12.0; FL-01 confirms it with `TxCounter`]); shovel feedback (analog 0); right (analog 1) and rear (analog 3) wall lasers | Motor currents |

Rules that follow: **jam and stall detection use encoder velocity against the command, checked against each EH
motor's over-current bit from the bulk data** (decision J1, user, 2026-12-12: "use jams and encoders for redundancy
checks"; `JamWatch`, 7.2). **Match OpModes never read motor current**: a current read is its own transaction, and
current reads are allowed only in Robot Check. The alert level is written once per EH motor in INIT
(`setCurrentAlert`, 4 slow writes through `SlowWriteQueue`, 5.6) and re-queued when the EH leaves QUARANTINE (7.2).
If FL-01 shows that the over-current bit is not in the bulk data at SDK 12.0, it is read only for a motor whose
encoder rule is already SUSPECT, at most one transaction per loop while that lasts (`TxBudgetTest` case "jam
suspect": the busy ceiling plus 1, `TEST-PLAN.md` 3.4). The three goBILDA wall lasers are analog, so they are free;
only the front REV 2m costs I2C time.

### 5.4 Transactions per loop

| Item | Quiet loop (driving, turret tracking, flywheel idle) | Busy loop (shooting on the move while intaking, near a wall) | Rule |
|---|---|---|---|
| CH and EH bulk reads | 2 | 2 | MANUAL caching, cleared once |
| Pinpoint | 1 | 1 | Position and velocity in one read [VERIFY Pinpoint V2 transaction count] |
| S1 Color V3 | 0 | 1 | Every loop only while the intake runs forward |
| Paced I2C (front REV 2m status poll and range read, IMU, battery) | about 0.15 | about 0.5 (docking adds about 0.3) | Section 5.5; each REV 2m status poll and range read counted as its own transaction |
| IMU burst (5.5) | 0 | 1 while a burst is on (after a bump, a tilt sample over the threshold, a collect leg, or an armed shot) | 1 transaction every loop during a burst, outside the one-paced-read rule; counted per state in `TxBudgetTest` |
| Drive motor writes | 4 | 4 | Threshold 0.005 [est]; exact 0 always sent |
| Turret servo writes | 2 | 2 | 1 with the Y-signal lever |
| Flywheel and hood writes | about 0.5 | 2 | Targets snapped to small steps (hood 0.2 deg, wheel 0.2% [est]) |
| Intake, indexer, gate, escapement, lift, shovel writes | about 0 | about 1.8 | Only on change |
| Keep-alive resend | 0.2 | 0.2 | One output every 5th loop, round robin (each output about every 1.5 s) |
| LED | rare | rare | Pattern change only, 5 Hz at most |
| **Total** | **about 10** | **about 14.5** (about 15.5 with an IMU burst on) | |

`TxCounter` counts these exactly on the robot, by kind (bulk, write, I2C poll, slow write). The sim IOs count with the
same rules, so `TxBudgetTest` asserts the exact count for every superstructure state on a laptop (a hard CI gate,
section 18). The sim models the MANUAL bulk cache exactly: a read with no clear that loop returns last loop's values
(`SIMULATORS.md` 11.4 item 4), so a missed clear shows up as stale data in the sim too.

### 5.5 Paced I2C schedule

| Device | When | Slot |
|---|---|---|
| Pinpoint | Every loop | (not paced) |
| S1 Color V3 | Every loop while intaking; else off | (not paced) |
| Front REV 2m | Armed only when the pose says the front is within about 1 m of a wall or FLOWER and within about 15 deg of square [est]. **Non-blocking:** in the slot, read the result-ready (interrupt) status; read the range only when a new measurement is ready, then clear it. At most one range read per measurement period (about 33 ms [VERIFY]), so about every 2nd loop while docking and every 3rd otherwise; **never every loop** | loop mod 3 = 0 (docking: loop mod 2 = 0, with the battery and IMU slots moved to odd loops) |
| Battery voltage | Every 10th loop, low-pass 0.5 s for feedforward [VERIFY whether it is in the bulk data on SDK 12] | loop mod 10 = 1 |
| Hub IMU | INIT, then every 25th loop (heading cross-check, tilt check) | loop mod 25 = 2, shifted on a clash |
| Hub IMU burst (`TiltWatch`, `LOCALIZATION.md` 6.5) | Every loop for 0.5 s [TUNE] after a `BUMP`, after a routine sample over `TILT_ON_DEG`, and on request for the whole of a planner collect leg (`AUTO-PLANNER.md` 9, BEACHED) or while a shot is armed (`SHOT-PHYSICS.md` 12.4, the armed burst, on only after FieldLab measures its cost) | Every loop (not paced) |

Rule: no two paced reads share a loop. **The IMU burst is the one exception**: it is read every loop, outside the
paced rule, at 1 transaction per loop. During a burst the routine IMU slot is skipped (the burst already reads it),
and the front REV 2m and battery slots keep their own loops, so a burst loop may hold the burst read plus at most one
paced read. `I2cScheduleTest` checks the paced rule with the burst excluded and checks that a burst loop never holds
two paced reads; `TxBudgetTest` counts the burst loops with a per-state ceiling (busy loop plus 1; a collect-leg case
with the burst on for the whole leg). Each I2C device sits alone on its bus; fast mode (400 kHz) where the device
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
- `SlowWriteQueue`: mode, PIDF, and direction changes (each costs about 4 to 8 ms).
  At most one per loop, logged, never a stop (stops are plain power-0 writes). Mode setup happens once in INIT, and
  again after an Expansion Hub recovery (7.2), when every EH mode, PIDF, and servo PWM-enable is re-queued here.

### 5.7 Loop-time estimate and targets

Per-transaction costs are not measured on a hub yet. The sources give about 2 to 4 ms per transaction, with
`setPower` usually under 1 ms. This design shows three cases [est, MEASURE in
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
| Kinetic publishing (`Kinetic.inputs` slices, topics, 10 Hz adapters) | 0.1 ms (every call returns after one check in competition mode, `INTEGRATION.md` 3(g)) | 1.5 ms [est; MEASURE in KB-45 and KB-02] |
| **Total** | **about 3.6 ms** | **about 5.0 ms** |

Loop period = transaction time + compute (no sleep):

| Loop | Fast | Middle | Slow |
|---|---|---|---|
| Quiet (about 10 transactions) | about 14 ms | about 19 ms | about 30 ms |
| Busy (about 14.5 transactions) | about 18 ms | about 26 ms | about 42 ms |
| Busy with the IMU burst on (about 15.5) | about 19.5 ms | about 29 ms | about 46 ms |

The burst row is why the armed-shot burst stays off until FieldLab measures it (`SHOT-PHYSICS.md` 12.4): in the
middle case it pushes a busy loop past the 28 ms p95 gate, so the burst on collect legs and after bumps is short or
taken while the shooter is idle, and the armed burst is turned on only if the measured I2C cost allows it.

**Targets for a match, measured on the hub over a whole practice match:**

| Measure | Gate target (must meet) | Stretch target | Alert |
|---|---|---|---|
| Loop period p50 | 20 ms or less | 15 ms or less | |
| Loop period p95 | 28 ms or less | 22 ms or less | |
| Any single loop | 40 ms or less | | `LOOP_OVERRUN`; the loop's transaction list is logged; the fire gate refuses the next shot (section 9.4) |
| Compute p95 (steps 5 to 12 and 15) | 4 ms or less | | Per-section budgets above |

**Loop health on the robot (`SIMULATORS.md` 11.4 item 6).** `LoopTimer` keeps a 1 ms-bin histogram of the loop period
(p50, p95, p99, max), counts **soft overruns** (dt over T = 20 ms, the p50 gate) and **hard overruns** (dt over 2T =
40 ms, the same line as `LOOP_OVERRUN`), each with the name of the slowest section, plus the GC count and GC time
(`art.gc.*`) and a (wall s, match s) pair every 10 s. These are diagnostics only (15). Queen Bee's loop topics live
under `Loop/*`; the library's own `Robot/LoopMs`, `LoopMsP95`, and `LoopMsMax` stay Kinetic's (`INTEGRATION.md` 4.1
says not to put other values on those names), and KB-02 compares the two.

**Electrical model (`SIMULATORS.md` 11.4 item 7).** One pure `core/PowerModel`, shared by the robot and the sim: on the
robot it is a virtual current sensor (from commanded power, encoder speed, and the paced battery voltage, so it needs
no current read in matches); in the sim it is the plant's electrical side. The battery is one resistance plus one RC
pair plus a drain, solved exactly, with the resistance measured per battery ID (Robot Check battery step,
`CHAMPIONSHIP-CODE.md` 9.7 O3). It feeds the low-battery alerts of 7.2, a fuse stress gauge (practice display), and the
sim's brownout: the hubs cut outputs below about 7 V [inferred, `SIMULATORS.md` 7]. The free over-current bit
(`setCurrentAlert` once per EH motor in INIT, `isOverCurrent` from the bulk data) is the second jam source beside
encoder speed (decision J1, 2026-12-12; 5.3 and the jam row of 7.2). `PowerModel` gives `JamWatch` its arming test
(the stall current the present command would draw at the present battery voltage) and is logged beside each
one-source episode as a hint, never as a third vote, because it is computed from the same encoder speed.

The middle case meets the gate targets (19 ms quiet, 26 ms busy). The slow case does not (30 ms quiet, 42 ms busy):
**if FieldLab measures the slow case, the levers below become required, not optional.** The stretch targets
need levers 1 to 3 even in the middle case.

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
    @KineticInput(role = KineticRoles.POSITION, units = "counts") public long rawCounts;  // role and units both optional
    @KineticInput(role = KineticRoles.VELOCITY, units = "counts/s") public double rawCountsPerS;
    public boolean connected; public long sampleNs;
    public void write(LogRecord r) { ... } public void read(LogRecord r) { ... } // fixed layout, no reflection
}
```

Rules:
- Inputs hold raw readings, a `connected` flag, and a sample time where it matters (Limelight capture time, wall
  sample time, Pinpoint read time). Unit conversion happens in the subsystem, so replay re-runs it.
- The annotation is `@KineticInput(role = ..., units = ...)`, both optional (`INTEGRATION.md` 1.2; pinned
  `KineticInput.java`). Every **public instance field** of the object is published as `<group>/<field>`, annotated or
  not, so fields that should stay off the wire are not public (or live in a separate object).
- `Kinetic.inputs(group, inputs)` publishes them: INTEGRATE, in the pin; `ROADMAP.md` 3 lists it as DONE, unreleased
  (`item/tpl` e604bf5), **ships in 1.10.0**, stability **Moving** (re-checked at every re-pin). Its cost, from the pinned
  `core/InputsPublisher.java`: reflection builds the field list once per class and the topic handles once per class
  and group; a call with nothing changed reads each field and **allocates nothing**; each changed number boxes one
  `Double` (one copy for an array); it is a no-op in competition mode. So the match path allocates nothing from it,
  and practice allocates one box per changed field. Queen Bee still publishes one IO group per loop in rotating
  slices and counts it in the practice allocation budget (section 18); the per-loop time on the hub is measured in
  KB-45 [MEASURE]. The input log never uses reflection: each class has explicit `write` and `read` methods, and
  `InputsRoundTripTest` checks every field.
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
| `IndexerIO` | 5203 3.7:1 (EH motor 3); gate 25-4 continuous crank (CH servo 3, plain 5 V port, no phase sensor); escapement pads on an Axon MINI MK2 (CH servo 4 through SPM 4, no feedback wire); S1 Color V3 (CH I2C 1); S2 break-beam (CH digital 3) | Ball positions on the path, crank phase, pad clamp, S1 colors, S2 edges, jams |
| `IntakeIO` | 5203 5.2:1 (EH motor 2); S3 laser (CH analog 0) | Capture zone, roller float |
| `ShovelIO` | Shovel v2 actuator with position feedback [WAIT SHOVEL-SPEC-v2]; the v1 ports (EH servo 0, feedback EH analog 0) stay reserved for it until the spec names them | Shovel pose about the corner pivots, ball drain down to the roller [WAIT SHOVEL-SPEC-v2] (10.2) |
| `WallSensorIO` | Front REV 2m (CH I2C 2); left (CH analog 3), right (EH analog 1), rear (EH analog 3) goBILDA 3124, all on side midlines, 25 deg cones | Ray cast in the cone against walls, robots, balls; nearest hit; dropouts |
| `LimelightIO` | Limelight 3A (CH USB 3.0) on shooter plate L, 36 deg up, portrait | Tag visibility from the camera pose on the turret and lift, latency, frame rate, noise |
| `WebcamIO` | Front UVC webcam (CH USB 2.0); ball detections grouped by `Vision`, each group with a shape (lane, cluster, or single; `AUTO-PLANNER.md` 4.1 and 4.3, championship P5) | Ball detections in the intake view, with the group shape (later milestone) |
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
  the zero INVALID (no turret power for aim, no turret shots, amber LED) and starts the re-home of section 7.3 once
  nothing is firing (decision A5);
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
| FATAL | No drive motors; no Pinpoint **at INIT** (a Pinpoint lost later is a runtime fault, 7.2, never FATAL) | Drive-only safe mode: sticks, robot-centric, everything else stopped; red LED. With no Pinpoint, AUTO makes **no motion** until the user answers README A9 (a timed LEAVE is the proposed answer, not the default) | Names the device and the fix ("Pinpoint not found: check I2C 3 cable and config name") |
| WARNING | One mechanism missing or disabled; a wall sensor missing; saved shot tuning differs from the shot surface (section 9.3); webcam missing | That mechanism's goals are refused; everything else runs | Names it and the fix |
| PLACEHOLDER | Config values still LAYOUT, CHANGING, or [VERIFY] | None in practice; a "CAD approved" build refuses them | Count only, full list in Robot Check |

**Pit switch-offs (the one listed exception to the empty-snapshot rule).** `QbTuning` has one boolean per mechanism
(`DISABLE_LIFT`, `DISABLE_SHOVEL`, `DISABLE_WEBCAM`, ...), plus `DISABLE_FORCED_PARK` (section 12: the TeleOp forced
park becomes the cue only). The pit crew sets one in Kinetic and saves it (saved
tunables stay active in matches, Kinetic risk R3), with no code edit. The pre-event rule says the saved tuning
snapshot must be empty or written to code; `DISABLE_` flags are the **only** saved values allowed to stay, by name.
The INIT report, the Driver Station, and Robot Check show every true `DISABLE_` flag in red, and the pre-match
checklist asks the drive coach to read them aloud. Any other saved value fails the pre-match check.

**Four INIT readiness checks for AUTO (championship O3, priority A; `AUTO-PLANNER.md` 13.4; `GYRO` added 2026-12-14
from the auto-spin research, `LOCALIZATION.md` 6.6).** They run in INIT after the mode and start spot are picked,
never move anything, and each shows one Driver Station line:

| Check | Passes when [TUNE] | Line | Effect on arming |
|---|---|---|---|
| `PLACED` | A Limelight fix (accepted by the source gates) agrees with the chosen start spot within 2 in and 3 deg; with no tag in view, the Pinpoint pose agrees with the start spot it was seeded from | `PLACED ok` or `PLACED: 3.1 in off the start spot, re-place` | `AutoSelector` shows the refusal and does not arm until it passes or the driver holds the override (left stick press 1 s, a free INIT control in `PORT-MAP.md` 6.4; logged); Mode 2 routes need it too |
| `PLAN_STABLE` | The worker's Mode 1 plan (the first two tasks and the start leg) has been the same for 3 planner cycles | `PLAN_STABLE` or `Plan still changing` | Mode 1 only; arming waits for it, and after 5 s without it Mode 1 arms on the last plan with a WARNING |
| `GYRO` | `GyroGuard` (`LOCALIZATION.md` 6.6.1): the Pinpoint gyro zero was taken after the INIT confirm while the pods and the hub IMU were still for 1 s, and the drift over the last still second is under 0.3 deg/s; the Pinpoint settings read back right (6.6.2) | `Gyro: OK, drift 0.02 deg/s`, `Gyro: waiting for still`, `Gyro: zeroing`, or `Gyro: DRIFTING ... REFUSED` | `AutoSelector` does not arm until it passes; **no override** (a bad zero is the most likely cause of the StarterBot's turn-in-place AUTO, `AUTO-SPIN.md` C1). A robot that is never still never arms |
| `BATTERY_REST` | The resting voltage while nothing moves is at least 12.8 V [est] and the battery's logged resistance (Robot Check step 1.3, `PowerModel`) is under its limit | `Battery 13.1 V rest, 0.018 ohm` or `Battery low at rest: swap` | WARNING only (it never blocks arming); logged with the battery ID |

The INIT checks are logged with the match record, so the post-match review sees why a start was late or off.

### 7.2 Runtime faults

| Fault | How it is detected | What the robot does |
|---|---|---|
| Any exception in a loop phase | `PhaseGuard` around each step of 5.1 | Logs once, raises an alert, drops **only that subsystem** to its safe output; if Pedro or the drive phase throws, the drive drops to sticks-only (the StarterBot's LEGACY loop guard) for the rest of the OpMode |
| **Expansion Hub lost** (RS-485 cable) or stale bulk data | EH bulk read throws or times out; or every EH encoder and analog value is bit-identical for 5 loops [TUNE] while an EH motor is commanded above a threshold; or the SDK reports the module not responding [VERIFY the SDK call] | `EH_LOST` and the EH quarantine below: lift, flywheel, intake, indexer, and shovel go to safe holds (goals refused; the hub's own comms watchdog stops its motors [VERIFY]; until it trips, the lift runs at its last power, which the lift's end-of-travel power limit below keeps safe); the lift zero becomes UNKNOWN; no shots (`EH_LOST` fire reason); drive and turret (both on the CH) keep working; red-amber LED; Driver Station "Expansion Hub lost: check the RS-485 cable". The robot never acts on zeroed encoders. **The probe-loop rule** (below) is the one rule for loop time while EH_LOST, the same in section 18 and in `TEST-PLAN.md` 6.7 and D4. When fresh data returns, the flywheel resumes and the lift re-zeros (7.3). |
| Turret zero lost (encoder jump, or the static lost after a Robot Controller app restart) | `TurretZero` jump watch; missing static at TeleOp INIT | Zero INVALID: amber LED, no turret shots; after START `TurretRehome` re-zeros on the -200 deg hard stop once no volley runs and no shot is pending (7.3, decision A5) |
| Lift zero lost | EH reset; encoder jump | `LiftMachine` ZERO_UNKNOWN; re-zero after START (7.3) |
| **Pinpoint lost at runtime** (one rule; `LOCALIZATION.md` 6.2) | Status not READY over 0.5 s, frozen values (the same x, y, heading, and device counter for 5 loops while the drive is commanded), or a pod fault | Trust LOST; Pedro paths and field-relative assists stop; shots by camera-relative aim or driver presets; intake, feed, turret, hood, and wheel keep running; robot-centric drive with the IMU heading. When READY returns: re-seed (offset absorbs the reset, `est.reset`, first lock). Never FATAL |
| **Odometry reading refused** (auto-spin C3, C5; `LOCALIZATION.md` 6.6.3) | `OdometryGuard` before anything uses the reading: not READY, `FAULT_BAD_READ` (CRC on for firmware 3 or newer), NaN or infinite, exactly (0, 0, 0), or a jump or turn the robot cannot make | The reading never reaches the estimator or Pedro; the last good pose is held. 5 refusals in a row or 6 of the last 20 loops: `ODOM_UNRELIABLE`, the path stops with zero drive power; over 0.5 s it is the Pinpoint-lost row above. A reset jump counts only after 3 agreeing READY readings |
| **Pinpoint restart** (static, power blip, loose cable; auto-spin C2) | `PinpointSetup` restart watch: an unasked READY to NOT_READY change schedules a settings read-back; two wrong read-backs = `PINPOINT_RESTARTED` (`LOCALIZATION.md` 6.6.2) | Settings written again through `SlowWriteQueue`. INIT: a new gyro zero once still. Runtime: re-seed as above, and the heading is SUSPECT (its power-up zero may have been taken while moving) until a still re-zero; paths need a healthy-IMU or tag confirmation meanwhile (6.6.7) |
| **Heading disagreement or turning in place in AUTO** (auto-spin C1) | `HeadingCheck` window or seed check against a healthy hub IMU; `SpinWatchdog` (`LOCALIZATION.md` 6.4, 6.6.6) | `HEADING_DISAGREE` or `SPIN_WATCHDOG`: the path stops, drive power 0, hold for the rest of AUTO; pre-loads only by camera-relative aim (decision 38, default hold). TeleOp keeps the IMU heading mode |
| **Hub IMU frozen or reset after a shock** | Bit-identical yaw while the Pinpoint turns, the identity quaternion, exactly 0, or a jump (`LOCALIZATION.md` 6.4) | Cross-check off, the IMU is never followed, re-initialized once every 2 s in the paced slot; tilt reads `TILT_UNKNOWN` (fails closed) meanwhile |
| **Drive power NaN** (auto-spin C5) | `DriveOutputs` sees a NaN or infinite power | Written as 0, `DRIVE_NAN` logged once with its source (Pedro's `CachedMotor` would keep the last power) |
| **Control Hub module reset or brownout** | The SDK module status if it exposes one [VERIFY], or the turret raw count and the Pinpoint pose both jumping to about 0 in the same loop, or the CH bulk read failing then recovering | `CH_RESET`: every CH cached output marked dirty (the next loop re-sends each one, zeros included); every CH motor mode, PIDF, and servo PWM-enable re-queued through `SlowWriteQueue` (5.6); I2C devices re-initialized one per loop (Pinpoint first, through `PinpointSetup` with its read-back, and its heading SUSPECT, `LOCALIZATION.md` 6.6.7; then S1, then the wall laser); the turret takes the arithmetic repair of 7.3; the Pinpoint takes the re-seed above; alert and LED. Most likely at START, so START staggers enables (below) |
| **S2 break-beam fault** | Stuck clear: an S1 pass followed by no S2 edge within 1.5 s while the indexer runs, twice in a row; or a shot's wheel dip with no S2 edge. Stuck blocked: blocked for over 3 s while the gate turned at least once [est, TUNE] | `S2_FAULT`: the count falls back to S1 passes and wheel dips with a conservative cap (intake stops at 3 held, not 4, G407); FLOWER picks are refused (they need a known-empty robot); alert and Driver Station line "S2 fault: count capped at 3" |
| **I2C device failing quietly** (Pinpoint, S1, wall laser) | Value-based, not just exceptions: Pinpoint status and frozen values (above); S1 all-zero or identical readings for 10 reads while the intake runs; a read slower than `I2C_SLOW_MS` 5 ms [est] | Per-device back-off: after 3 slow or failed reads in a row that device is read every 10th loop and alerts (`I2C_BACKOFF`); its consumers see stale inputs and degrade as listed in their rows. FieldLab FL-01 measures the cost of a failed I2C read with the device unplugged, robot on blocks |
| Gate crank out of phase or stuck | `GateCrank` timeouts (section 10.3) | Recovery step, then `GATE_FAULT` with no feeding until re-phased |
| Jam or stall (intake, indexer, lift, flywheel) | `JamWatch`, two sources that check each other (decision J1, 2026-12-12; the rules below the table): encoder velocity under about 30% of the commanded speed for 0.25 s [est, TUNE], and the motor's over-current bit from the bulk data for 0.25 s | Both = JAM: short reverse burst (at most `UNJAM_MAX_POWER` 0.5), retry, fault after 3 tries [TUNE]. One alone = SUSPECT, logged, and handled as below |
| **Reading past a hard stop** (championship A2, 971's range latch) | A mechanism's measured position beyond its hard stop plus a margin: lift under -5 mm or over 155 mm, turret past +/-203 deg, hood or shovel feedback outside its stop band [TUNE, from `QbConfig`] | `FAULT_RANGE` latched for that mechanism: output 0 the same loop, its goals refused, alert and Driver Station line; the latch clears only by a re-home after START (7.3) or at the next INIT confirm, never by the reading coming back |
| **Long loop gap** | `dt` over 0.15 s (`DtGuard`, 5.1) | `LONG_GAP`: derivatives and filters re-seeded, alert logged; the next shot is refused as for `LOOP_OVERRUN` |
| Wall sensor blocked or failed | Readings much shorter than predicted, or no change for 1 s while moving | Rejected with a named reason; the sensor is skipped until it agrees again |
| Limelight dropout or latency spike | No new frame, or capture age over `FIX_MAX_AGE_S` (one constant in `QbTuning`, 1.5 s [TUNE], `SHOT-PHYSICS.md` 12.4) | `NO_RECENT_FIX`: no shots that need a fix (every level of the scoring ladder and the hand shot too, user decision 13; README A12 and A27); fusion coasts on odometry, walls, and contacts |
| **Robot tilted or tilt unknown** (`TiltWatch`, `LOCALIZATION.md` 6.5; championship L3) | IMU tilt over `TILT_ON_DEG` 2 deg from the INIT level reference (`TILTED`, back under 1.2 deg for 0.2 s); no fresh IMU sample for 0.5 s during a burst, or a burst asked for with no IMU (`TILT_UNKNOWN`) | `TILTED`: odometry noise raised, tag frames over 3 deg dropped (`ROBOT_TILTED`), and the `TILTED` and `ROCKING` fire reasons refuse; `TILT_UNKNOWN` **fails closed**: treated as tilted at 4 deg, never as level |
| **Beached on a ball** (`AUTO-PLANNER.md` 9 and 11, championship P2) | IMU tilt over `BEACHED_TILT_DEG` 3 deg for 0.1 s during a collect leg or spill sweep (the IMU burst is on for those legs) | The leg drives downhill until level for 0.2 s, then holds; `BEACHED` logged and a re-plan from the live pose; the ball belief near that spot is lowered |
| Loop overrun | Loop over 40 ms | Alert, transaction list logged, next shot refused (`LOOP_OVERRUN`) |
| Low battery | Filtered voltage under about 11.5 V [est] | Alert; feedforward compensates; under about 10.5 V [est] shots refused (`LOW_BATTERY`) |

**Jam redundancy (`JamWatch`, decision J1, user, 2026-12-12: "use jams and encoders for redundancy checks").** One
`JamWatch` per EH motor (intake, indexer, lift, flywheel) reads two signals each loop from the EH bulk data:
- **E (encoder):** velocity under about 30% of the commanded speed for 0.25 s [est, TUNE] (the old rule).
- **C (current):** the hub's over-current bit set for 0.25 s [TUNE]. C is **armed** only when the present command
  could trip it: `PowerModel`'s stall current at the present command and battery voltage is at least 1.25 x the
  motor's alert level `JAM_CURRENT_ALERT_A` (start about 65% of the motor's 12 V stall current, about 6.0 A for a
  goBILDA 5203 [est, MEASURE at the bench]). C is ignored for 0.3 s after a command step or reversal and while the
  flywheel spins up (under 90% of its target), where inrush is normal.

| E | C | Result |
|---|---|---|
| slow | set (armed) | **JAM** at once: the action in the table row above |
| slow | clear, armed | **SUSPECT_ENC**, logged; if it lasts 0.75 s [TUNE] it is handled as a JAM (the old encoder rule's protection, kept but later), logged `JAM_ONE_SOURCE enc`. If E still reads no motion during the reverse burst while C stays clear, `ENCODER_SUSPECT` is raised for that motor |
| slow | not armed (low power) | **JAM** by E alone after 0.25 s (a stalled motor at low power cannot trip the bit), logged `JAM_ENC_LOW_POWER`, not a disagreement |
| at speed | set | **SUSPECT_CUR**, logged; no reverse (the motor turns, so it is not stalled); if it lasts 1.0 s [TUNE], `OVERLOAD`: the motor's power is capped at 70% for 1 s [TUNE] |
| at speed | clear | normal |

Each SUSPECT episode that ends without the other source agreeing adds 1 to that motor's disagreement count; 3 in one
OpMode [TUNE] raise `JAM_SENSOR_DISAGREE` (an alert and a Driver Station line naming the motor and the source that
stood alone more often; Robot Check lists it after the match). A bit that stays set for 1 s while the motor is
commanded 0 is `OVERCURRENT_STUCK`: that motor's C is ignored until the next INIT, and E alone decides (logged).
While the EH is quarantined both sources are stale, so `JamWatch` decides nothing (`EH_LOST` rules). The drive motors
on the CH have no `JamWatch`; drive stalls belong to `BlockDetector` (`AUTO-PLANNER.md` 9). `JamRedundancyTest`
(`TEST-PLAN.md` 4.10) covers every row. Nothing here ejects a ball out of the field: the reverse burst is short and
low-power, as before (G405).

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
(hood, gate, escapement, shovel); loop 3 the flywheel ramp (spin-up current limited by its acceleration cap) and the intake.
Nothing is lost: AUTO's first leg needs only the drive and the flywheel pre-spin on the way.

### 7.3 Re-homing after START (never in INIT)

INIT never moves anything (user decision 16). After START only:
- **Turret, first without motion (arithmetic repair, always on).** When the raw count jumps to about 0 while the
  turret is still (by command and by the last velocity), the turret has not moved: the last raw count before the jump
  maps to the same angle. `TurretZero` sets `offset = offset - lastRawBeforeJump`, keeps the zero VALID, and logs
  `ZERO_REPAIRED`. No motion is needed.
- **Turret, with motion (decision A5, the user, 2026-12-12: when the zero is lost, wait until not shooting, turn the
  turret all the way one direction until a hard stop is recognized, and re-zero from it).** Used when the pre-jump
  angle is unknown, for example the static was lost after a Robot Controller app restart, or the jump came while the
  turret was moving. `TurretRehome` is always on (the old default OFF is retired):
  1. **WAIT_SAFE.** Only after START, with the zero INVALID, and only when **no volley is running and no shot is
     pending**: `FireMachine` IDLE, the gate crank closed (its last S2 re-phase, or the slow finish of 10.3), no ball
     between S2 and the wheels, and no feed granted. It also needs the shovel at STOW and the lift in a band the
     clearance map marks clear for a full -200 to +200 deg sweep (with the zero unknown no turret cell can be
     checked), and the clearance map's turret bands clear of partners (the old guard). Never in the transition
     (G403) or after 0:00 (G404). While it waits, nothing turns the turret.
  2. **SEEK.** It turns the turret toward the **-200 deg hard stop** (the negative direction) with the power clamped
     (`REHOME_POWER_MAX` 0.2 [TUNE]) and the speed limited from the Through Bore, whose relative counts stay right
     after a jump (only the offset is lost): fast (about 120 deg/s [TUNE]) to within 20 deg of the stop when the
     last known angle is trusted to +/-10 deg, then slow (about 20 deg/s [TUNE]); slow all the way when no angle is
     known.
  3. **DETECT.** The stop is recognized when the Through Bore moves under 30 counts in 0.15 s (about 3 deg/s) while
     the clamped power is applied, after the first 0.2 s of motion, held for a 0.15 s debounce [TUNE]. With a
     trusted last angle the stop must come within 15 deg of where it was predicted; otherwise `REHOME_SUSPECT`, a
     15 deg back-off, and one more try.
  4. **SET.** `offset = raw - TURRET_STOP_NEG_DEG x 62.58 counts/deg`, with `TURRET_STOP_NEG_DEG` = -200.0 deg (CAD,
     plus the stop shoe's measured press-in [MEASURE: TEST-14 hard-stop hits]). It is the same stop face the robot is
     hand-set on before AUTO, so the INIT confirm and the re-home share one reference. The turret's `FAULT_RANGE`
     latch clears here (7.2); while the zero is INVALID the turret's range check is not evaluated, because its angle
     is unknown.
  5. **BACK_OFF.** Power off the stop at once (it never presses longer than the debounce plus one loop), then turn
     slowly to -185 deg, 5 deg inside the -190 deg soft limit.
  6. **VERIFY and RESUME.** The zero is VALID (`ZERO_REHOMED` logged); aim and shots resume. If our HIVE's tags come
     into view within 5 s, the camera yaw residual (`LOCALIZATION.md` 8.9) must agree within +/-3 deg [TUNE]; a
     larger residual marks the zero INVALID again for one more try (`REHOME_MISMATCH`). After 2 failed tries,
     `REHOME_FAULT`: INVALID for the rest of the OpMode, and the Driver Station shows "Turret re-home failed: no
     turret shots; set the turret on its stop and run INIT confirm".
  - **While it waits or runs:** shots are refused (`ZERO_INVALID`), the LED is amber (`PORT-MAP.md` 6.7, orange slow), and
    the Driver Station shows "Turret zero lost: re-home when not shooting", then "Turret re-homing: no shots (about
    N s)". It owns only the turret, so the drive, the intake, and a forced park (12) carry on. In AUTO, SHOOT leaves
    the planner's menu until it ends (`AUTO-PLANNER.md` 8.6). An end stop (G403, G404) or a CH reset mid-seek sends
    it back to WAIT_SAFE. Timeout per try: the `TimingModel` time plus 1 s. Worst case [calc]: about 5 s from +190 deg
    with a known angle (370 deg at 120 deg/s, 20 deg at 20 deg/s, 0.35 s to detect, 0.75 s to back off), and about
    21 s with no known angle (up to 403 deg at 20 deg/s plus the same 1.1 s). The 20 deg/s slow speed is a start
    value: raise it to the fastest speed whose stop impact TEST-14 accepts (at 40 deg/s the no-angle case drops to
    about 11 s).
  - **Why the -200 deg stop** (`cad/LAYOUT-PLAN.md` turret poses; `cad/CABLE-WRAP.md` section 4): it is the CAD's
    ZERO stop and the start pose, so only one stop face is calibrated and inspected. The cable chain is safe at
    either stop, because the hard stop always comes first: 1.6 links (26 deg) of inner run remain at -200 deg and
    1.8 links (30 deg) of outer run at +200 deg, and the forward bend (40.1 deg) stays under the 42 deg link stop
    everywhere. At -200 deg the reverse bend is the smallest in the range (6.4 deg against the 12 deg link stop;
    9.56 deg elsewhere). Turning toward -200 deg pushes the inner run (compression, the risk `CABLE-WRAP.md` names),
    but at 20 deg/s and 0.2 power the chain drag is about 0.1 N, and normal play turns the same way at up to
    200 deg/s. The chain bench test (WRAP-TEST, `OPEN-ITEMS.md` TEST-07) adds a slow powered sweep into the -200 deg
    stop to confirm it.
- **Lift:** if the zero is UNKNOWN (or `FAULT_RANGE` is latched), a slow powered move down onto the bottom hard stop,
  stall by encoder velocity, zero there. The lift's acceleration-cap band uses the "lift up" cap until it is zeroed.
  Both re-homes press a hard stop at low, capped power for well under a second; no beta test stalls a motor on purpose
  (`BETA-TESTS.md` 1.2 rule 6).

```mermaid
stateDiagram-v2
  [*] --> HandSet: robot placed, turret on the -200 deg stop
  HandSet --> Valid: INIT confirm (1 s hold), offset stored
  Valid --> Valid: raw jump to about 0 while still, arithmetic repair (last raw count known)
  Valid --> Invalid: raw jump while moving, or static lost
  Invalid --> WaitSafe: after START
  WaitSafe --> Rehoming: no volley, no shot pending, shovel stowed, sweep clear, not G403 or G404
  Rehoming --> WaitSafe: G403 or G404 stop, or a CH reset mid-seek
  Rehoming --> Valid: stop recognized on -200 deg, offset stored, backed off to -185 deg
  Rehoming --> WaitSafe: timeout or REHOME_SUSPECT (first try)
  Rehoming --> RehomeFault: 2 failed tries
  Valid --> WaitSafe: tag residual over 3 deg after a re-home (REHOME_MISMATCH)
  Valid --> Valid: AUTO to TeleOp Handoff (written every loop; no time expiry while the raw count is continuous)
  Valid --> Invalid: Handoff mismatch with reset evidence (raw near 0, or a jump the +/-200 deg range cannot explain)
```

## 8. Localization fusion (INTEGRATE `KineticPoseEstimator`; BUILD the camera chain and the range layer)

### 8.1 Design

The final `ROADMAP.md` (4 item 11) says INTEGRATE odometry plus vision with `KineticPoseEstimator` and BUILD only the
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
  EST -->|"send(), practice only"| KD["Kinetic: Field/Robot (fused), Field/Odometry (raw), Field/Fused, Field/Pedro"]
```

- **Backbone:** Pinpoint odometry, reset once at the INIT confirm and never written again (StarterBot rule); the
  start pose (nudged by a recent agreeing Limelight fix in INIT) lives in the offset `T`. Heading from Pinpoint; the
  IMU is a cross-check with the StarterBot's switch rule (5 deg plus 3% of the turn).
- **Fusion (INTEGRATE):** each loop `est.addOdometry(T o odometry)`, then at most one `est.addVision(x, y, h,
  capture, tags, range, area, sx, sy, sh)` with Queen Bee's solved pose and per-axis std devs (heading std 10 rad in
  XY mode, so heading is left alone). The best pose is `est.x(), y(), heading()`. The estimator's gates (age, buffer,
  order, spin, speed, area, tags 30 to 45, std devs, field bounds, rate, and JUMP with 3 recovery frames) run after
  Queen Bee's source gates. The signature matches the pinned `KineticPoseEstimator` (`addVision(xIn, yIn, headingRad,
  captureNanoTime, tagCount, avgRangeIn, area, sxIn, syIn, sHeadingRad)`; `ROADMAP.md` 3: Stable, documented).
- **One time base for the estimator.** The estimator never reads a clock itself: it only compares the times it is
  given (pinned source; `INTEGRATION.md` 4.1 says its examples use `System.nanoTime()`). Queen Bee passes the loop
  clock's nanoseconds to `addOdometry` and the Limelight capture time converted to the same base to `addVision`. On the
  robot that base is the hub's `System.nanoTime()` (the `Clock` reads it once per loop; the Limelight's
  `getControlHubTimeStampNanos()` is expected to share it, championship L1 [VERIFY in FL-LOC-3]); in replay and the sim it is the logged or sim clock, so replay stays
  bit for bit. A capture time on another clock is refused by the estimator's age and order gates.
- **Estimator settings stay in `QbTuning`.** `est.tunable(true)` would let the app change the gates outside
  `TuningShadow` and break replay, so Queen Bee leaves it false and pushes its `EST_*` tunables to the setters
  (`maxAgeMs`, `maxJumpIn`, ...) when `TuningShadow` logs a change. The estimator is named `Fused`, which differs from
  every camera name (`INTEGRATION.md` 4.1).
- **SHADOW, then APPLY:** the best pose is the same in both modes; APPLY folds the estimator's correction into `T`
  so the range layer and the estimator share one offset. APPLY is turned on only after `ModeCompare` on the sim
  seeds and golden logs, `LocSimTest`, `ReplayParityTest`, and beta test LOC-B1 (Kinetic's KB-41) pass
  (`LOCALIZATION.md` 12.3).
- **`PoseUncertainty` (BUILD):** a 3 x 3 covariance at the robot's current position (process noise grows with
  distance and angle, not time), used for trust states, the wall and contact gates, and the shot solver, because the
  estimator has no covariance readback (request G38, a pose that carries its uncertainty).
- **Limelight:** each fix is matched to the odometry pose at its capture time (`OdomHistory`) and to the turret angle
  and lift height at capture time (`MechanismHistory`), so the camera pose is right while the turret turns. Queen Bee
  solves the robot pose from the tag observations and `HiveModel`'s tag poses for the current tilt state, not from
  the Limelight's fixed field-map botpose (its botpose and MegaTag outputs are logged for comparison only). Heading
  from tags only with tags about 9 in or more apart.
- **Tag gates** (each rejection has a named `RejectReason`): `NO_TAGS`, `DUPLICATE`, `STALE` (capture age over about
  100 ms [est]), `TOO_FAR`, `OUT_OF_BOUNDS`, `TURNING_TOO_FAST` (about 90 deg/s [est]), `MOVING_TOO_FAST`,
  `TURRET_MOVING_TOO_FAST`, `TAG_ON_MOVING_CELL` (the HIVE is mid-tip or the tags fit no known tilt state),
  `ROBOT_TILTED` (tilt over 3 deg or `TILT_UNKNOWN`, championship L3), `PITCH_SOLVE_OFF` (the solved camera pitch
  disagrees with the mount by more than its band), `HEADING_JUMP` (a demotion to XY-only, 4 deg in AUTO and 10 deg
  in TeleOp, [B]), `NOT_GOAL_TAG` (only the target CELL's tags while a shot is armed, [B]), the rate gates with a
  window maximum, and the rest in `LOCALIZATION.md` 8.6 (which owns the resolved tag-id table, 8.1 there); then the
  estimator's own reasons (`EST_<reason>`). The estimator's JUMP gate is position only, at 0.30 m, and the 4th
  agreeing frame after a jump is accepted (pinned source); its bounds are `fieldBounds(S/2, S/2, 2)` with S = `field.size`
  (Competition Manual TU13 9.2, nominal 144 in, [MEASURE]), which also makes its own frame-conversion size S.
- **Wall sensors** (user decision): a 1-axis update along the wall normal; median of 3 to 5 new samples; the ray
  within 10 deg of square; the predicted ray must not hit the HIVE, a FLOWER, or a robot; residual within +/-30 mm
  (no escape by default; README L1); a reading much shorter than predicted is `BLOCKED`. Clean range (front and sides) is
  (wall top - 256 mm) / tan 12.5 deg: about 220 mm at the 12 in planning value of `field.wallTop` (no manual value;
  [MEASURE], `docs/FIELD-MEASURE.md`; unverified until FL-04) [VERIFY W1: the sensor's real clean range]. The wall model uses the surface at each sensor's height: the bottom rail face stands
  `field.railInset` in from the wall's inside face ([MEASURE]; 0 until measured, since manual 9.2 gives one wall plane).
  They help near walls: the GARDEN, the LOADING ZONE, FLOWERs, and parking. Walls are not fed to `addVision`
  (`LOCALIZATION.md` 12.4; `ROADMAP.md` 4 item 11 calls that route uncertain).
- **Contact anchors:** strong 1-axis updates when the robot is known to touch something (start pose against the wall,
  nose-in FLOWER dock on the frame stop), confirmed by the drive stalling against it.
- **The HIVE tag map per tilt state** comes from FieldLab measurements on the StarterBot (section 17), stored in
  `data/fieldlab.json` as measured numbers. The ids by CELL come from TU13: red rear 30 to 33, red audience 34 to 37,
  blue audience 38 to 41, blue rear 42 to 45 (Competition Manual TU13 9.9; the order inside each 4-tag plate [VERIFY]).
  The plate poses (height and tilt per tilt state) are [MEASURE] with FieldLab (M2); the manual gives none.
- **Testing the fusion** follows `SIMULATORS.md` 11.5 (Pinpoint at the tick level, a Limelight sim that serves corners
  so Queen Bee's own solver runs, tags that move with the tilt state, cone-shaped wall rays, truth scoring with ATE,
  NEES, and a reject-reason confusion matrix, and the nine named scenarios); `LOCALIZATION.md` 18 and `TEST-PLAN.md` 6
  own the detail.

### 8.2 What each consumer sees

| Consumer | Pose it gets | Why |
|---|---|---|
| Shot solver | Best estimate, unslewed, plus velocity, acceleration (0.1 s filter), fix age, and `PoseUncertainty` covariance | Accuracy matters more than smoothness |
| Pedro follower | Odometry composed with a **slewed** offset: at most about 2 in/s and 5 deg/s of correction [est, TUNE], scaled by the measured `dt` | Pedro never sees a jump, so paths never jerk |
| Planner and assists | Best estimate at decision points only | Re-plan on a jump over about 3 in [est], never every loop |
| Kinetic display (practice only; `KINETIC-PLAN.md` 6.2 owns the topic plan) | `Field/Robot`: the fused best pose, pedro frame, through `Kinetic.odometry("Robot")` every loop; `Field/Odometry`: raw Pinpoint through `Kinetic.odometry("Odometry")` in slices (never `Kinetic.pose`, which allocates per call, bug B5); `Field/Pedro` and `Field/Path` from `KineticAdapters.pedro(follower, "Pedro", "Path")` at 10 Hz; `Field/Fused` from the estimator's own `send()` at 10 Hz (ftc frame, drawn by the app with S/2 from the project's `fieldSizeIn`, 12) | The gap between the traces shows the drift |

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
- **Planned fallback for a surface that fails to load (priority B, championship S13; `SHOT-PHYSICS.md` 8.3).** If a
  committed surface fails its CRC or header check, `shot/ShotPolynomial` (a 6-term polynomial in range and radial
  speed per piece, fitted on the desktop from the same model and committed beside the surface) gives the wheel speed
  and hood angle; AIM_ASSIST and MANUAL only (no auto-fire), with a WARNING at INIT. Until it is built, a failed load
  leaves only MANUAL's preset shot.

### 9.4 The fire gate

A 0 to 100 confidence (geometric mean, so any zero blocks) with one logged `FireReason` per failed term:
`NO_SOLUTION`, `MISS_TOO_BIG`, `WHEEL_NOT_AT_SPEED`, `TURRET_OFF_TARGET`, `TURRET_CLAMPED`, `HOOD_OFF_TARGET`,
`ZERO_INVALID`, `NO_RECENT_FIX`, `TOO_FAST`, `TURNING_TOO_FAST`, `ACCEL_TOO_HIGH`, `LIFT_MOVING`, `NO_BALL_STAGED`,
`HIVE_TIPPING`, `OUTSIDE_ENVELOPE`, `TILTED` (pitch or roll over 5 deg, or the tilt unknown: fails closed),
`ROCKING` (pitch or roll rate over 0.3 rad/s in the last 0.3 s, only while the IMU burst is on),
plus `LOOP_OVERRUN` (last loop over 40 ms), `SURFACE_REBUILDING`, `EH_LOST`,
`GATE_FAULT`, `LOW_BATTERY`, `HOLD_FIRE` (driver veto), `RULE_LOCK` (G410, G417), `UNCALIBRATED` (auto-fire before
calibration stage C2), and `VERIFY_STALE` (only if the check moves to its own lane). `NO_SOLUTION` carries a
`NoShotReason` sub-reason; `RULE_LOCK` carries `FLOWER_PATH_CONFLICT`; `NO_BALL_STAGED` carries `TYPE_UNKNOWN` (an
untyped ball whose two piece checks do not both pass, `SHOT-PHYSICS.md` 9.9).

Shoot on the move starts at about 0.5 m/s and 60 deg/s [est] and rises in 0.25 m/s steps from logged hit rates. In
TeleOp AUTO_SCORE, this gate is the trigger. Every sensor-fed term refuses when its source is stale (fail closed;
`SHOT-PHYSICS.md` 12.4 owns the term list and the thresholds). `NO_RECENT_FIX` means no accepted tag update within
`FIX_MAX_AGE_S` (one constant in `QbTuning`, 1.5 s [TUNE]; the confidence term `qFix` starts falling at 0.5 s).

**Refusal signals (championship A3).** When fire is wanted (RT held, or AUTO_SCORE armed with a ball staged) and the
gate has refused for 0.5 s [TUNE], the driver gets one rumble pattern and one light pattern per **reason class**: rule
(`RULE_LOCK`, `HIVE_TIPPING`), aim (`NO_SOLUTION`, `TURRET_*`, `HOOD_OFF_TARGET`, `NO_RECENT_FIX`), robot motion
(`TOO_FAST`, `TURNING_TOO_FAST`, `ACCEL_TOO_HIGH`, `TILTED`, `ROCKING`), and mechanism (`WHEEL_NOT_AT_SPEED`, `GATE_FAULT`, `EH_LOST`, ...).
The rule check sits inside the trigger path, so no button can fire through `RULE_LOCK`. All lights and rumble go
through one `Signals` arbiter per channel (priority, a minimum gap, change-only output, and blinking at 5 Hz or less,
because R202 invites scrutiny of brighter or faster light, `MANUAL-TU13.md` 3). `PORT-MAP.md` 6.7 owns the patterns.

### 9.5 FLOWER target

Only the seated NECTAR lob, behind `FLOWER_LOB_ENABLED`, which defaults **true** (the user, 2026-12-12: "Yes, turn on
lob"; QA-02 is settled by the user: G418 A, entry through the top is what matters). The engineering gates stay: it is
hard-locked until the 1:00 chime plus about 1.0 s (G410), never near a HIVE (apex 993 to 1,216 mm), only from the
docked pose with its interlocks, and only after the lob bench gate (80% or better over 20, `SHOT-PHYSICS.md` 7.5) is
recorded in `measured.json`; until then FLOWER_NECTAR stays off the menu and the Driver Station says why. What to lob,
when, and into which FLOWER follows the risk-aware endgame logic (decision DEC-12, 2026-12-13;
`AUTO-PLANNER.md` 17.4).

## 10. Superstructure

### 10.1 Goals, not buttons

Drivers and AUTO tasks ask for one goal per loop through `Requests`. The button for each goal comes from one table
only: the `Bindings` table in `PORT-MAP.md` 6.2 (generated into `Bindings`, the booklet, and `Kinetic.controls`). This
file names buttons only as examples. Holds, not toggles: in TeleOp the goal falls
back to the mode's default the moment the button is released. Priority when two are asked at once (StarterBot rule,
kept): jam handling beats SCORE beats PARK beats FLOWER beats COLLECT. Above all of them sit the fault and rule
stops, then the TeleOp **forced park** (decision U2, 2026-12-12; section 12): from its takeover time to 0:00 it owns
the drive, the lift, and the shovel and beats the sticks and every assist. The turret re-home (7.3, decision A5) owns
only the turret and starts only when nothing is firing. `PORT-MAP.md` 6.6 is the one priority table.

| Goal | Who asks | What it means |
|---|---|---|
| IDLE | Default in INIT and after faults | Everything safe; turret holds where it stands if zeroed |
| COLLECT | RB hold; AUTO COLLECT task | Intake and index until 4 held (G407), then HOLD; the intake slows for the last ball |
| HOLD | Default with balls in TeleOp | Intake stopped, balls staged, aim tracks, flywheel pre-spins |
| SCORE | Automatic in AUTO_SCORE; RT hold; AUTO SHOOT task | Aim, then fire one ball per passing gate check, re-solving per ball type |
| FLOWER | LT hold (the element assist: the nearest of FLOWER, GARDEN corner, and LOADING ZONE; decision P1 accepted 2026-12-12, `PORT-MAP.md` 6.2.1); AUTO FLOWER_PULL task | Dock at the FLOWER, shovel INSERT and DRAIN into the intake, STOW (empty robot only; shovel v2 poses [WAIT SHOVEL-SPEC-v2], 10.2) |
| PARK | D-pad down hold; AUTO PARK task; the TeleOp forced park at the latest safe park start (section 12, decision U2) | Lift down first, shovel stowed, drive to the park spot; the forced park cannot be released or taken over by the sticks, and holds the robot at rest until 0:00 |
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
| `FireMachine` | IDLE, FEED_ONE, RECOVER, DONE, ABORT | FEED_ONE runs one gate crank turn (10.3), after `Escapement` has clamped the pads (they release once the gate is shut again); the S2 edge plus the wheel dip mark the shot; RECOVER waits for the wheel band; ABORT the moment the gate fails |
| `ShovelMachine` | STOW, DEPLOY, DOCK, INSERT, DRAIN, RETRACT, FAULT (the v1 names, kept as the code contract until SHOVEL-SPEC-v2 confirms or renames them) | **Shovel v2, FLOWER only** (below the table). DOCK hands `DockController` a dock target at the FLOWER; INSERT and DRAIN move the shovel through poses read from `QbConfig` [WAIT SHOVEL-SPEC-v2] and wait for S2 counts; refuses unless the robot holds 0 balls (TU13 CONTROL is transitive, so all 4 FLOWER POLLEN count toward G407, `MANUAL-TU13.md` 2 item 3) and unless the target is a FLOWER (no task, assist, or mode uses the shovel as a floor intake). The v1 blade values (the 80 mm dock creep at 0.2 to 0.25 m/s, INSERT level on a hard stop, the 4 to 16 deg drain tilt, and `DRAIN_TILT_MAX_DEG` from the wall-bracket contact) are retired with the v1 blade |
| `LiftMachine` | DOWN, MOVING, UP, ZERO_UNKNOWN, REZERO | Moves only with the shovel stowed and no ball between S2 and the wheels |

**Shovel v2 and `ShovelIO` (the user, 2026-12-13).** The FLOWER shovel is being redesigned as a full-robot-width shovel
on front-corner pivots that stows over the intake, used **only on FLOWERs, never as a floor scoop** (the user corrected
an earlier "also floor scoop" answer). Its spec, `proposal/h/shovel-v2/SHOVEL-SPEC-v2.md`, does not exist yet, so
every shovel value in this design is [WAIT SHOVEL-SPEC-v2] and no v1 blade number carries over. The code is written
against an interface, not the mechanism:
- `ShovelIO` (hardware, sim, and replay versions, 6.2): its inputs are the measured shovel pose (from its position
  feedback through a map in `QbConfig`) and the feedback health; its output is one position command per loop, sent on
  change. The actuator, ports, feedback map, and pose range are [WAIT SHOVEL-SPEC-v2].
- `ShovelMachine` (the table above) keeps its states and its rule checks (empty robot, FLOWER only, the last-60 s pull
  ban, G418, the webcam NECTAR abort) and reads every pose, speed, and time from `QbConfig` and `QbTuning`: STOW, the
  FLOWER-side poses, the drain timing, the dock stop and its tolerances, the time per FLOWER, and the clearance cells
  (10.5), all [WAIT SHOVEL-SPEC-v2].
- Until the spec lands, `ShovelMachineTest` and the sim plant run on placeholder poses marked as such, the shovel keeps
  the interim clearance rules (`CONFIG-GEN.md` 9.6), and `DISABLE_SHOVEL` is the pit switch. Interlocks tied to the v1
  front end (the visor CLOSED before a deploy, the 92 mm mouse hole) went with the visor, retired with shovel v2.

**Ball sensing details (championship A5, A4).** The wheel dip is a second ball sensor: a shot counts when an S2 edge
and a dip arrive within a window [TUNE], and a dip with no S2 edge feeds `S2Health` (7.2). S2 is debounced with
separate rising and falling times sized from measured pulses [MEASURE on the bench]. S1's type is a majority vote over
the samples taken while a ball crosses (plus the second sample at P1). Priority B (after the first calibration):
indexer agitation, a slow counter-rotation while HOLDING that stops the moment `FireMachine` leaves IDLE [TUNE; off until
the bench shows it frees stuck balls without miscounting].

**Release confirmed (championship A10, priority B, after the first calibration).** A "release confirmed" event (an S2
edge plus a wheel dip inside one window [TUNE], the same pair that counts a shot) is the only trigger for post-volley
moves: when the count reaches 0 after a confirmed release, the lift goes back down and `AimMachine` goes to STOWED,
each move first passing the clearance map's "safe to move" check near a wall (10.5). An S2 edge with no dip is not a
release. JUnit (`ReleaseConfirmTest`): an S2 edge alone moves nothing, and the lift is down within its time cap after
the last confirmed release.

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
- A sensed crank (an Axon with analog feedback in place of the 25-4, like the hood) would remove all of
  this; that is a hardware choice for the user [VERIFY with the user].

**The escapement (approved CAD, 2026-12-20, option B).** The crank no longer moves the escapement pads: they have
their own Axon MINI MK2 on CH servo 4 through SPM out 4 (no feedback wire). Seen from in front of the robot (looking
-x) the pads rest open on the 0 deg stop and clamp on the 12.81 deg stop, clockwise; every command stays 0.5 deg inside
a stop (open 0.5 deg, clamped 12.3 deg), converted to a servo position through the Axon's programmed range. Program the
Axon's power limit under 3 A. `Escapement` (driven by `FireMachine`) clamps the pads before the gate opens: a feed
starts only after the clamp command has held its settle time [TUNE]. The pads stay clamped while the gate is not shut
(a turn, the slow finish, the reverse and retry, a gate fault) and release a short delay [TUNE] after the gate shuts.
INIT and a stop send nothing; the first command after START is the open one.

### 10.4 Interlocks (one class, each refusal named and logged)

| Interlock | Rule |
|---|---|
| Turret zero | No turret aim power and no shot without a valid zero; amber LED. Hand-set on the -200 deg stop before AUTO, confirmed in INIT with a 1 s hold; no motion in INIT. After START, `TurretRehome` re-zeros on the same stop once nothing is firing (7.3, decision A5). |
| Turret travel | **Not `continuous()`**: `softLimits(-190, 190)`, setpoints unwrapped by `TurretWrap` into the -190 to +190 range so the turret never takes the "short way" across +/-180 deg into a stop or through the cable wrap; speed tapered for `T_WORST` (7.2). `TurretWrapTest` checks it. |
| Ball count | S2 is the count authority; with `S2_FAULT` (7.2) the cap is 3 and FLOWER picks are refused. |
| FLOWER pull | `FLOWER_PULL_ENABLED` (rule flag) defaults **true** (the user, 2026-12-12: "FLOWER pull is legal and teams are already running similar shovel designs this season"; QA-01 settled). Each pull keeps its gates: the robot holds 0 balls; POLLEN only from the bottom; never forcing NECTAR out (G418 F); no pull from a column with opponent NECTAR (QA-04); none in the last 60 s plus the margin (QA-05 open); and the shovel bench test (OPEN-ITEMS TEST-02, redone for shovel v2) recorded in `measured.json` before the first match use. When it is off (pit switch or a rule change), FLOWER_PULL tasks, the LT element assist's FLOWER target, and Mode 2 FLOWER tails are dropped; AutoSelector and the booklet show which routes lose their FLOWER tail. |
| FLOWER lob | `FLOWER_LOB_ENABLED` defaults **true** (the user, 2026-12-12): last 60 s plus the margin only (G410), never near a HIVE, docked pose only, and the lob bench gate recorded before the first match use (9.5). |
| Fire gate | Every term logged on its own (9.4). |
| Lift moving | No feeding; acceleration caps use the more careful of measured and target height. |
| Shovel out | Lift DOWN; turret kept out of clearance-map cells that cross the shovel [VERIFY pairs from CAD]. |
| Possession | At 4 held the intake stops and the mouth closes (G407); FLOWER picks need an empty robot. |
| Match phase | No powered motion in the transition (G403); everything stopped at 0:00 (G404), with a margin for robot-clock lag [VERIFY]; the TeleOp forced park has the robot at rest by 0:00 (section 12). |
| HIVE mid-tip | No shots while our HIVE is tipping; intake off near the HIVE in the fall window (G409). |
| Targets | Only our own up CELL (G417); NECTAR into a FLOWER only after the 1:00 chime plus a margin (G410). |
| AUTO half | AUTO keep-outs keep the footprint on our half with a 0.5 in margin (G402). |
| Expansion | Shovel and lift limits in code beside the hard stops (R105.A and .B need physical limits and say software limits do not count, `MANUAL-TU13.md` 3; code limits are extra). |
| Range latch | `FAULT_RANGE` (7.2): a mechanism that reads past its hard stop gets no power until re-homed after START. |
| Missing or faulted device | `DegradedModes` allows only the goals that do not need it (7.2). |

### 10.5 Clearance map (from the CAD)

The 9143-A method: the CAD checker generates a table of allowed (lift height, turret angle, hood angle, shovel pose)
cells with a margin, emitted as `generated/ClearanceMap`. Two clamps run every loop, each reading the
other mechanism's measured position; table walks fail closed. Tests: every legal move pair, mid-move interrupts on a
stepped clock, and a fuzz test that no output ever enters a forbidden cell. BUILD (robot-specific). **Look-ahead
(championship O5, priority B, after the first drive):** the clamps also check the pose about 0.1 s ahead along the
direction of travel and keep running during a shot, so a lift or hood move starts before the robot reaches a wall or
the HIVE edge.

## 11. AUTO

### 11.1 Shared pieces

- **AutoSelector (BUILD; stays useful after G13):** the gamepad in INIT picks alliance, start spot, mode (1 or 2),
  route (Mode 2), partner answers (Mode 1), and per-task off switches, shown on the Driver Station; the app shows the
  same choice through `Kinetic.route("Auto")` (with its alliance) and `routeStep`, and makes **no `KineticAuto` call**:
  not `KineticAuto.load`, which reads an Auto Builder `.kauto` file by name and Queen Bee has none (it would return
  false with warnings, and it reads the storage copy, against `MATCH_LOCK`'s APK-only rule), and, since Kinetic's
  answer to B1 (2026-12-12), not `KineticAuto.setAlliance` either: with no auto loaded it only stores a static
  alliance that shows nothing and outlives the OpMode, and an explicit alliance beats the app's chooser, so it would
  have masked the chooser in a later KB-55 run. Every `KineticAuto` call lives in the KB-55 beta OpModes (14.1). It never reads a Kinetic chooser in a
  match: `ROADMAP.md` 4 item 3 suggests `Kinetic.chooser` for the alliance and fallback choice, but in competition mode
  every Kinetic call returns its default (bug B1, `INTEGRATION.md` 3(g); BUG-CONFIRMED by Kinetic, fix in 1.10.0),
  so the match picker is BUILD; choosers stay for practice only. B1 cannot reach a match, because Queen Bee's match
  AUTO never asks Kinetic which auto to run. It refuses to arm only for a route error, a missing
  Pinpoint (a missing camera for a camera-decided route counts as a route error), a failed `PLACED` check (7.1,
  driver override logged), or a `GYRO` check that has not passed (7.1, no override; added 2026-12-14); it waits for `PLAN_STABLE` in Mode 1 (7.1). **With an invalid turret zero it
  arms in a degraded mode:** SHOOT tasks are dropped from the menu, LEAVE, COLLECT, and PARK still run, and the
  Driver Station shows "Turret zero invalid: AUTO without shots".
- **START order and the heading gate (added 2026-12-14, auto-spin research; `LOCALIZATION.md` 6.6.4 and 6.6.5):**
  START reads every input before any decision, keeps drive power at 0, waits (at most 0.5 s) for a READY reading
  that `OdometryGuard` accepts and for any gyro zero in flight, checks it is within 3 in and 5 deg of the seed,
  rebuilds `T` from it so the fused pose is exactly the chosen start pose, sets Pedro's start pose from the same value
  and reads it back, and builds no path on that loop. Before the first path (and every path in the first 3 s),
  `HeadingGate` checks: odometry clean for 10 loops, `GYRO` OK, no measured turn at rest, heading within 5 deg of the
  start heading, the healthy IMU within 3 deg, and a tag fix (if any) within 4 deg. A failure is `AUTO_HOLD`: no path,
  zero drive power, re-checked for 2 s, then held for the rest of AUTO with pre-loads only by camera-relative aim.
  The robot never turns in place to find a heading.
- **Live path planning (INTEGRATE Kinetic's planner, on the robot; `ROADMAP.md` 4 item 2):** the user's answer is
  that Kinetic plans paths on the fly. `PathService` calls `KineticPathfinder.find` for every re-plan and for goals
  that are not stored nodes: a spill cluster, a seen ball group, a detour around a blocked partner. It never calls
  `KineticAuto.pathfindTo`, whose command drives through Kinetic's own controller (5.2). Partner avoidance (BUILD,
  `ROADMAP.md` 4 item 2): each re-plan builds a `KineticProject` with the static keep-outs plus a
  `KineticKeepOut.circle` at the partner's live or declared pose. **Alliance:** keep-outs and `Field/` topics are never
  flipped, while Kinetic's auto runner flips paths and `pathfindTo` goals for the other alliance (`INTEGRATION.md`
  3(c), 4.1). Because Queen Bee calls `find` directly, `PathService` builds each project and goal in real field
  coordinates for the alliance it is on, and a known-answer test runs the same plan on both alliances. Where it runs:
  the one pathfinder rule of 5.2 (never on the OpMode thread while RUNNING; INIT only on the main thread; the worker
  after G22 and FL-03's per-use deadline; otherwise the library below). Championship P10: no new re-plan in the last
  stretch before a goal (about 20 in [est]); along-track and cross-track error are logged every loop
  (`AUTO-PLANNER.md` 13.2).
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
  leaves set a superstructure goal and wait on a measured condition, each inside a time box written as
  `deadline(race(waitUntil(done), waitSeconds(t)), goalLeaf)` (for example "SCORE until held is 0, time box 3.0 s";
  the API has no `withTimeout`, and a `timeout` step placed after the body in a `sequential` would run later, not box
  it). Queen Bee's `TaskExecutor` ticks the tree in step 7 with `KineticCommands.setClock` driven by Queen Bee's
  clock. `KineticAuto.start` is not used in any match or TeleOp code, so no Kinetic drive call can fight Pedro (the
  one exception is the beta OpModes for KB-55, 14.1, which never run with Pedro). Named commands are registered as
  shared INIT-built instances with `KineticNamedCommands` under `AUTO-PLANNER.md` 13.2's seven names (`qb.shoot`,
  `qb.collectGarden`, `qb.collectSpill`, `qb.flowerPull`, `qb.waitTip`, `qb.park`, `qb.hide`), so Auto Builder files
  can call them. **Allocation** (the final files are silent; the pinned `auto/KineticCommands.java` says): trees
  allocate when they are built, and each `parallel`, `race`, or `deadline` allocates one small `boolean[]` when it
  starts; the tick path allocates nothing (foreign commands use shared argument arrays). So `TaskExecutor` builds every
  tree in INIT (`InitWarmup`), and a task start costs at most a few bytes; `CommandTickAllocTest` holds the tick at 0
  bytes, so a re-pin that changes this fails in CI (the earlier fallback, a Queen Bee command core, is dropped). `KineticCommands.nowS()` falls
  back to `System.nanoTime()` if the installed clock throws, so Queen Bee's `KineticClock` never throws.
- **Display (INTEGRATE):** `Kinetic.route(...).nominal()`, `routeStep`, and `Kinetic.targetPose`; candidates as
  `Auto/Candidates` and `Auto/CandidateScores` until G12.
- **Hand-off to TeleOp (`Handoff`):** final pose, turret offset and zero state, lift zero, **the last raw turret and
  lift encoder counts**, held balls, gate phase, and alliance in statics. **Written every loop** in step 16 (a few
  field copies, no allocation), so `stop()` is never needed to save it and TeleOp has a pose even after an abrupt AUTO
  stop (championship A8, already the design). `@Autonomous(preselectTeleOp = ...)` loads
  TeleOp. At TeleOp INIT the turret zero is kept unless there is **evidence of a counter reset**: a raw count near 0
  (within 50 counts) when the stored count was not, or a jump from the stored count larger than the +/-200 deg range
  can explain (over 25,000 counts). Small physical motion between OpModes (backlash or cable-wrap relaxation, a few
  degrees) is not a reset: the powered encoder tracked it, so the zero stays VALID. There is **no time expiry** for
  the turret offset while the raw count is continuous; the pose keeps the StarterBot's 30 s expiry (after that the
  pose is re-seeded at TeleOp INIT). The lift zero follows the same reset-evidence rule. Fault-matrix cases:
  "transition delay over 30 s" (turret zero kept, pose re-seeded) and "turret relaxed 2 deg" (zero kept).
- **`stop()` is non-blocking** (every OpMode): it sets outputs to zero, signals the log writer (which then does its own
  final `fsync`, 15) and the worker to finish, clears nothing Kinetic-related in AUTO (11.1 competition-mode rule,
  section 14), and returns. It never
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
  turn `(S - x, S - y, h + 180)` in `RouteFlip` (S = `FieldFrames.SIZE_IN`). Port order: 10 and 11, the 32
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
- **Endgame cue and forced park (decision U2, the user, 2026-12-12: "park time is cue at start of endgame with LEDs
  and then forced park (can override driver controls to ensure park points)").** At 1:00 left (by the earlier of the
  two clock anchors) the LED gives the endgame cue and the Driver Station shows the live auto-park time. `ParkGuard`
  (`AUTO-PLANNER.md` 12.3) computes the latest safe park start every loop; 3 s [TUNE] before it the PARK NOW cue warns
  the driver; at it, `teleop/ForcedPark` takes the drive, puts the lift down and the shovel at STOW, drives to the
  spot `ParkSpotChooser` picks (`ParkSpotSearch` as the fallback), and holds the robot there until it is at rest
  before 0:00. Until 0:00 the sticks, RT, LT, D-pad down, and the target picker's drives are ignored; the rule stops,
  the jam holds, and the reverse buttons still work. It never pushes another robot for more than 1 s (G421 allows a
  pin for 3 s): it backs off and re-targets another free spot. Without `Position: KNOWN`, or with the pit switch
  `DISABLE_FORCED_PARK`, it is the cue only. Fire is held while it drives; once parked, AUTO_SCORE may fire from the
  spot (the chassis holds) until the fire cut at 0:00.6. Design: `AUTO-PLANNER.md` 12.3 and 17.3; controls, priority,
  and cues: `PORT-MAP.md` 6.2.7, 6.6, and 6.7.
- `Bindings` is the only class that reads gamepads; it is generated from the one Bindings table in `PORT-MAP.md`
  6.2 (the single source for every button), and generates the TeleOp mapping, `Kinetic.controls` labels
  (INTEGRATE), the booklet's controls page, and `BindingsTest` (no duplicate buttons per mode, holds not toggles).
- **Stick shaping (championship D4, priority A):** in `TeleOpDriveMixer`, a radial deadband, rescale, and square on
  translation; turn squared times 0.9, and halved while intaking [TUNE]; skew compensation with `tau` starting at
  0.03 s [TUNE], fitted from a spin-and-translate run. `PORT-MAP.md` 6.1 owns the numbers.
- **`SpeedBudget` (championship D1, priority A):** the speed limit is the lowest of named requests (shot armed, lift
  band, slow hold, wall near, assist), slewed up and down, applied to the shaped stick before the mixer; the winning
  name is published as `Drive/LimitReason`. The shot-armed request is off by default until the drivers try it.
- **Priority B (after the first floor drive):** rotate about the turret axis while auto-fire is armed, with a
  turn-rate cap (D6); and championship D10's "remember an early request" only for press actions (an INIT pick, a mode
  step): with holds, the held button already keeps the request alive, and a released hold falls back at once (the
  house rule), so no hold is remembered after release.
- **Drive:** `PedroBridge` is the single drive owner (assists, AUTO) with the TeleOp mixer otherwise; then
  `AccelCaps` last: a **robot-frame box** (championship D2, priority A; `PORT-MAP.md` 8.1 owns the numbers): front,
  rear, left, and right limits per lift band from the CAD center of mass and the wheel contacts, then a traction cap,
  with the user's 0.328 g lift down and 0.284 g lift up (about 127 and 110 in/s^2 [est]) as the ceiling of every
  side, keyed to the measured lift height. `DriveToPose` follows the five-team recipe of `PORT-MAP.md` 8.2 and 8.5
  (championship D3), the drivers' scoring fallback ladder is `PORT-MAP.md` 6.2.2 (D7, with `NO_RECENT_FIX` kept on
  every level, user decision 13), and the rumble table is `PORT-MAP.md` 6.7 (D8). A hard stick push (over 60% for 0.15 s) takes over from any assist. **AUTO uses the same
  caps by default**: `AccelCaps` limits Pedro's output in AUTO, and the leg times in `legs.bin` and the live
  trajectories are generated with the same limits, so the planner's times match what the robot does. The only open
  question for the user is whether to relax them in AUTO (decision 8).
- **Pedro tuning (INTEGRATE, `ROADMAP.md` 4 item 1; Drive Tuning with Pedro 3 and the AutoTune bridge is SHIPPED
  v1.8.x):** the "Kinetic Drive Tuning" OpMode and Kinetic's tuning tools tune and validate the Pedro 3 follower (KB-28,
  KB-30, KB-31, KB-32). Those pages are being redesigned for one person (`SOLO-TESTING-SPEC.md`), so Queen Bee's
  procedures name the goal and the KB id, never today's page steps. CAD values seed the pod offsets; the tuner wins
  (StarterBot lesson). **Heading gain caution (request G36, P1):** the installed v1.8.3 app's Pedro heading constant
  is stale (18.25 against Pedro's current 12), so its suggested heading kP is about 2.31 times too high. Kinetic
  FIXED it on `main` 71740f7 (alpha 12, app only; ships with 1.9.0), but no train build and not the installed app has
  it yet (`REQUESTS.md` G36, K2). Until the app in use is built from 71740f7 or later, Queen Bee compares that one value with Pedro's own quickstart tuner before writing it, and records both
  (`KINETIC-PLAN.md` 12, QB-BT-14).
- **Pedro adapter:** `KineticAdapters.pedro(follower, "Pedro", "Path")` is called at about 10 Hz, not every loop as
  `ROADMAP.md` 4 item 1 suggests, because it allocates boxed numbers (Kinetic risk R4); it is skipped in competition
  mode, so it stays out of the match zero-allocation path. The three-argument form publishes Pedro's pose as
  `Field/Pedro`, because the one-argument form is the same as `pedro(follower, "Robot", "Path")` (pinned
  `adapt/KineticAdapters.java`) and would overwrite `Field/Robot`, the fused pose (8.2). The KB-56 beta OpMode calls
  it every loop, as that test asks.
- **Frames:** one field size, S = `field.size` (Competition Manual TU13 9.2: about 144 in between the walls' inside
  faces; [MEASURE] on our field, `docs/FIELD-MEASURE.md`; the bottom rails stand `field.railInset` in from it), set in
  `kinetic.project.json`; `Kinetic.setFieldFrame("pedro")` once. `FieldFrames` holds every frame and every conversion:
  a field-center frame (origin at the field center, +x to the BLUE wall, +y to the rear wall, millimeters), the team red-corner
  frame, the Pedro frame (Kinetic's `pedro`: origin at the red-wall and audience corner), and Kinetic's `ftc` frame
  (`INTEGRATION.md` 4.1: origin at the center, +x toward the audience, +y from red toward blue). Known-answer tests use synthetic numbers and the generated `FieldConfig` FLOWER axes. Never Pedro's 72 in
  converter (Kinetic risk R2). **The `ftc` conversion uses S/2, not 72.** `INTEGRATION.md` 4 writes it as
  `x_p = y_f + 72, y_p = 72 - x_f` (the nominal 144 in field), but the pinned `KineticFrames.toPedro("ftc", S, x, y)`
  is `(y + S/2, S/2 - x)`, the app converts with the project's `fieldSizeIn` (the pinned default is not ours; set it), and the estimator uses
  S = 2 x halfWidth when `fieldBounds` is set. So with `fieldSizeIn` = S in the project and `fieldBounds(S/2,
  ...)`, the estimator's `ftc`-frame `Field/Fused` and every `pedro` pose line up; a project left at another size would
  draw `Field/Fused` off by half the difference, which `ProjectSyncTest` prevents by checking `fieldSizeIn`. **Alliance flip:** the
  point reflection `(x, y, psi) -> (S - x, S - y, psi + pi)`, Kinetic's `allianceFlip` `rotate180` (pinned
  `KineticFrames`; `CONFIG-GEN.md` 4.7), used by `RouteFlip`; keep-outs and `Field/` topics are never flipped. The
  rail faces are `field.railInset` inside the wall face (one value, in `FieldConfig`; [MEASURE]). Kinetic's wire units are inches and radians, with degrees only for the heading role,
  `tx`, `ty`, mechanism-view angles, and Auto Builder files (`INTEGRATION.md` 4.1).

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
  LAYOUT, CHANGING, STALE, MEASURED). CI runs `emit.py --check` (the repo holds no CAD, so CI checks that the
  generated files match the committed JSON) and a generated invariants test (soft limits inside hard stops, positive
  ratios, unique ports, port counts, the start box, the turret sweep radius).
- `QbTuning`: every hand value (gains, shot-model inputs, gates, servo maps, thresholds, directions, caps at or below
  the user's ceilings, `DISABLE_` flags) as `@KineticTunable` fields with ranges and MEASURE, VERIFY, or TUNE marks;
  limits and geometry `whileRunning = false`, which makes Kinetic refuse any change, save, or revert of that field
  while an OpMode is RUNNING (pinned `KineticTunable.java`; `@KineticTunable` and `Kinetic.tunables` are SHIPPED v1.8.x,
  `INTEGRATION.md` 1.1). Registered once with `Kinetic.tunables(QbTuning.class)` in `KineticSetup`.
- **Tuning changes are logged inputs:** `TuningShadow` keeps a primitive copy of every `QbTuning` field and compares
  them each loop (about 100 numbers, trivial cost); any change is logged with its loop index, and replay applies it
  at the same loop. A test fails if `TuningShadow` and `QbTuning` drift apart. `Kinetic.addTunableListener` (pinned)
  only bumps a change counter; `TuningShadow` stays the logged authority, and applying changes at a loop boundary with
  a sequence number is request G23. Pinned `@KineticTunable` facts (`CONFIG-GEN.md` 10.2): the robot enforces each
  field's range; `whileRunning = false` for limits, servo maps, and `DISABLE_` flags; a `static final` field is never
  tunable.
- **Open conflicts the generator must show, not hide:** flywheel belt 16T:24T in CAD vs 1:1 in the shooter spec; lift
  soft limits 2 to 148 vs 0 to 146 mm; the Limelight offset is not one: the code constant is the user's fixed 100 mm
  (decision 8b, 24 item 7), and the CAD's 95.0 mm to the lens is shown only as a note; Through Bore V2 counts; pod offsets (CHANGING with R19 b).
- **Robot 3D POIs:** `emit.py` writes a POIs-only `robot3d.json` (`model: null`) when none exists, with the pinned
  POI types (`camera`, `sensor`, `shooterExit`, `intake`, `centerOfMass`); a later model import keeps them
  (`CONFIG-GEN.md` 9.7). `RobotPoints` reads offsets from `QbConfig`; POIs cannot follow a component yet (request G2),
  so `RobotGeometry` moves the turret-riding POIs in code and publishes the live exit point as `Shot/ExitPoint`.
  `RobotPointsTest` checks every POI from the pinned `KineticRobot.poi` against `QbConfig` within 0.1 in [est].
- **Flywheel tuning (championship O2):** Kinetic's Mechanisms and Shooter tools (INTEGRATE, `ROADMAP.md` 4 item 6),
  with the gains in `QbTuning`; Queen Bee builds no flywheel tuning OpMode of its own, and O2's settle test is folded
  into request G32 (`CONFIG-GEN.md` 10.5).

## 14. Kinetic integration map

Rows follow the final `INTEGRATION.md` and `ROADMAP.md` (2026-12-11) and the gap-to-tag table in `KINETIC-PLAN.md`
0.1.

**Pin.** Queen Bee copies the Kinetic library into `TeamCode/src/main/java/com/kinetic` from the local branch
`lib/qb-prerelease` at **commit de5542d (library tree f6947a8)** since 2026-12-14 (`KINETIC-PLAN.md` 0.6; before
that 7128e3c, tree 7eaa9c5): item/tpl 448b08c and its B1 competition defaults, plus item/r3d's `KineticRobot` (POIs
from `robot3d.json`), item/dg's `TesterWatch`, `KineticDeviceTester`, and `KineticCore` files, and the solo library
pieces (`Kinetic.tuning`, `KineticTestGuard`). The pinned
`VERSION` still says 1.8.3, so the copy is identified by its tree hash, not its version string. The copy uses only
`INTEGRATION.md` 2.4's command (`git archive` of the pin, a mirror with nothing added inside `com/kinetic`, never the
app's "Install/Update Kinetic"), and the pin is recorded **outside the mirror** in `kinetic.pin` at the project root
(`commit=`, `tree=`, the `VERSION` line, and an optional `sha256=`). `KineticManifestTest` follows the 2.5 pattern:
`versionAcknowledged()` and `copyMatchesPin()` (SHA-256 over sorted relative paths and CR-stripped file contents,
compared with `kinetic.pin`), so CRLF checkouts do not break it. Kinetic's license note lives in
`KINETIC-LICENSE.md` at the project root, not inside `com/kinetic`. Queen Bee re-copies whenever the Kinetic session
names a new commit; each re-pin runs the full test suite, replay parity on the golden logs, the `KineticSimHost`
check (19), and the beta re-test list. `INTEGRATION.md` 2.3 allows the copy to be published with the Queen Bee repo
(public since 2026-12-14). It replaces the skeleton's reflection bridge with direct API calls. CI also runs the 2.4 step 5
tree check when the stored files are LF (the JUnit SHA-256 check is the one that survives CRLF). The pin is checked by
tree hash, never by `VERSION` (every pre-release says 1.8.3, `INTEGRATION.md` 2.2), and the app's Code & Deploy
"Install Kinetic" or "Update Kinetic in this project" is never used on this repo (it overlays without deleting, 2.2).

| Capability | Tag | Kinetic piece | Queen Bee side |
|---|---|---|---|
| Topics, groups, units, status, log, notify, marks, `Kinetic.loop()` timing | INTEGRATE (v1.8.3) | `Kinetic.topic` handles made once | `Publisher` with rotating slices; `Topics` is the one name table; marks on events only |
| `Kinetic.inputs`, `@KineticInput` | INTEGRATE (pinned; ships 1.10.0; Moving) | item/tpl | Every `XxxInputs` published in rotating slices; no allocation when unchanged (pinned source); hub cost in KB-45 (6.1) |
| `@KineticTunable`, Write to code, live-tuning lock | INTEGRATE | `Kinetic.tunables`, `Kinetic.gains` | `QbTuning`; changes logged by `TuningShadow` |
| Controls labels and printed sheet | INTEGRATE | `Kinetic.controls` | Generated from `Bindings` |
| Game-count roles, BIOBUZZ pack, Practice Match clock | INTEGRATE | `heldCount`, `launchCount`, `scoreCount` | Fed from `IndexMachine`, `FireMachine`, `HiveModel` |
| Mechanism control and Mechanisms page | INTEGRATE | `KineticMechanismControl` LIFT, TURRET, FLYWHEEL, ROLLER; `KineticMechanismView` | Turret, shooter (group `Shooter`), lift, rollers; drawings of lift, turret, hood, shovel; motors in RUN_WITHOUT_ENCODER |
| Hood readouts (`ROADMAP.md` 4 item 5) and one-servo tools (item 9: shovel, escapement, gate) | INTEGRATE | `Kinetic.mechanism(name)` for setpoint, measured, and at-target; `Kinetic.motor(name, servo)` | The hood and shovel are position servos with analog feedback (no `ARM` control loop); the gate is the continuous crank of 10.3 |
| Gravity offset in gains | INTEGRATE (pinned) | `KineticGains.gravityAngleOffset` | Not needed by the current mechanisms (the lift uses STATIC gravity); available if the hood or shovel ever needs it |
| Turret control | INTEGRATE | `KineticMechanismControl` TURRET, **not `continuous()`**, `softLimits(-190, 190)`, setpoints unwrapped by `TurretWrap` (10.4) | Queen Bee splits the one output into the two CR servos and feeds the Through Bore position from `frontLeft`'s port |
| Page tuning for a CR-servo turret whose encoder is on another device's port | BUILD (request G7) | Not planned; analog-servo wrist type is WAIT 1.10.0 (m3-wrist) | `opmodes/tuning/QbTurretTuning` drives the same `KineticMechanismControl` and records with Kinetic's graphs |
| Indexer mechanism type | BUILD (request G8, low priority) | ROLLER is INTEGRATE | ROLLER plus servo positions |
| Flywheel tuner, Shot session, live `SHOT_TABLE` | INTEGRATE (`ROADMAP.md` 4 items 6 and 10) | Mechanisms tools, Shooter page, a `double[][]` tunable named `SHOT_TABLE` | Make-rate tests (KB-26, KB-53, KB-58); predicted miss and piece type in the note until G20, G2, and G6; `SHOT_TABLE` holds measured `{distance, speed}` check rows for the solver in practice only, written to code or cleared before an event (7.1 snapshot rule) |
| Two game pieces in shooter tools | BUILD (request G6) | Shot analytics WAIT 1.10.0 | Piece type in `ShotRecord` and the session note |
| Flywheel loop choice | INTEGRATE by default | FLYWHEEL volts loop | Decision D2: bench A/B against the hub's velocity loop; keep Kinetic's loop unless the A/B shows a clear win, because the Flywheel tuner and Shot session depend on it |
| Drive Tuning with a Pedro 3 follower | INTEGRATE (SHIPPED v1.8.x; `ROADMAP.md` 4 item 1) | Drive Tuning page, OpMode Kinetic Drive Tuning | Pedro constants tuned there; procedures name KB-28 and KB-30 to KB-32, not page steps (the pages are being redesigned for one person) |
| Pedro adapter | INTEGRATE (`ROADMAP.md` 4 item 1) | `KineticAdapters.pedro(follower, "Pedro", "Path")` (the pose on `Field/Pedro`, so `Field/Robot` stays the fused pose, 12) | Called at about 10 Hz (ROADMAP suggests every loop; it allocates, risk R4), off in competition mode; every loop inside the KB-56 beta OpMode |
| Drive readouts | INTEGRATE (`ROADMAP.md` 4 item 1) | `Kinetic.drive(name)` wheel powers | Practice only, 10 Hz; KB-52 checks the Wheel vectors widget |
| Field frame, robot extents, target pose, route display | INTEGRATE | `setFieldFrame`, `setRobotExtents`, `targetPose`, `route().nominal()`, `routeStep` | `FieldFrames` with known-answer tests |
| Vision page | INTEGRATE (publish) | `Kinetic.vision` filled by hand | Turret-aware poses (the adapter's botpose is wrong on a turret) |
| Moving camera | BUILD (request G5; Kinetic's camera-pose helper is held) | Not planned | Queen Bee computes the camera pose per frame |
| Pose estimator | INTEGRATE (pinned; DONE on `origin/main`, ships 1.9.0, Stable; `ROADMAP.md` 3 and 4 item 11) | `KineticPoseEstimator` | The fusion: SHADOW first, APPLY after the gate of 8.1; Queen Bee builds only the camera chain, tag solve, and range layer (`RangeLayer`) |
| Fused pose with a role | INTEGRATE (the fix pass: `KineticPoseEstimator` is the fusion, and its own `send()` publishes the `Fused` group with its role) | `KineticPoseEstimator.send()` | The G9 adapter `FusedPoseTopic` is dropped; request G9 stays open only for other teams' own fusion |
| Range sensors on the Field widget | BUILD (request G10) | Not planned | Number topics plus a 5 Hz ray drawing with `Kinetic.field` (`kinetic/gaps/WallRayDrawing`) |
| Pathfinder, trajectory, collision | INTEGRATE (`ROADMAP.md` 4 item 2): live on the robot (`INTEGRATION.md` 3(c)) and on the desktop for the leg library | `KineticPathfinder.find`, `KineticTrajectoryGenerator`, `KineticCollision`, `KineticKeepOut.circle` (not `KineticAuto.pathfindTo`, which drives with Kinetic's controller; KB-55 only) | `PathService` (live re-plans, INIT on the main thread, the worker on Kinetic's G22 statement after FL-03's deadline, real field coordinates per alliance); `LegLibrary` cache; grid reuse is request G21 |
| Partner and dynamic obstacles in the pathfinder | BUILD (request G31; not planned by Kinetic) | Not planned | A `KineticKeepOut.circle` at the partner pose in a `KineticProject` per re-plan; `BlockMap` and `LegGraph` costs for time windows |
| `.kpath` files | INTEGRATE | `KineticPath.parse` | Mode 2 legs viewable and editable in the Auto Builder |
| Commands and named commands | INTEGRATE | `KineticCommands`, `KineticNamedCommands`, `setClock` | Ticked by `TaskExecutor`; seven shared INIT-built names (11.1); not `KineticAuto.start`, except inside the KB-55 beta OpMode (14.1) |
| Kinetic's own auto runner (`KineticAuto.reset`, `configure`, `start`, `pathfindTo` with `KineticDrivetrains.mecanum`; `load` and `setAlliance` in the B1 picker) | INTEGRATE for the KB-55 beta test only (`ROADMAP.md` 4 item 3); the B1 picker is a thin adapter until WAIT 1.10.0 (`KineticAuto.Options` `defaultAuto` and `defaultAlliance`) | `KineticAuto`, `KineticHolonomicController` | Only in `opmodes/beta/QbBeta_55_*` (the runner, and the INIT-only B1 step `QbBeta_55_B1Check`), with Pedro not built there; `ArchitectureTest` bans every `KineticAuto` call in every other package |
| Kinetic path to a Pedro follower | BUILD (requests G3, G17, G18) | Not planned: `KineticAdapters.pedro` publishes only | `KineticToPedro` |
| Competition-safe auto choice | BUILD (request G13; `ROADMAP.md` 4 item 3 makes the decision logic BUILD, and its `Kinetic.chooser` suggestion returns defaults in competition mode, bug B1, BUG-CONFIRMED with a 1.10.0 fix for Kinetic's own runner) | The G13 picker in `KineticAutoOpMode` is PROPOSE | `AutoSelector`, with no `KineticAuto` call; choosers for practice only |
| Planner candidates view | BUILD (request G12, with AP-2 merged) | Not planned | `Auto/Candidates` topics |
| Expansion envelope data (`robot.envelope` in the project's robot block) | INTEGRATE (the pinned `protocol.ts` has it) | Project file | `emit.py` always writes it in the robot block (`CONFIG-GEN.md` 9.7); no flag and no `kinetic_caps.json` |
| The app's R105 envelope check (expansion-limit reach line) | WAIT 1.10.0 (item/practice2; KB-54) | Planned | None until then; the R105 interlock in code is BUILD (safety) |
| Practice match scoring, match tools | WAIT 1.10.0 (item/practice2) | Planned | None until then |
| Test Day checklists | INTEGRATE | Test Day Markdown | `docs/ROBOT-CHECK.md` and `PRE-MATCH.md`, one script, two runners (section 16) |
| Pre-match self-check | WAIT 1.9.0 (item/dg; IN PROGRESS, `ROADMAP.md` 3) | Planned; it needs no team-code call, only the "Kinetic Device Tester" OpMode in the build | Keep that OpMode in the build; thin adapter `kinetic/gaps/SelfCheckFlags`: Robot Check publishes its pass and fail flags for an Indicator grid until the self-check lands (KB-04 to KB-06) |
| Device Tester sensor watch | INTEGRATE (pinned, item/dg) with **no Queen Bee call**: the "Kinetic Device Tester" OpMode publishes `Tester/Sensor/<name>/<field>` through `core.TesterWatch`, which is Internal (`ROADMAP.md` 3). The pinned watch reads only four kinds: IMU, I2C distance, switch (digital), and color | Pinned | The watch covers the hub IMU, the front REV 2m, S2, and S1. `PortCheck` (BUILD) stays for what it cannot read: the Pinpoint, the analog lasers, the Axon feedback, and the Through Bore on a motor port; KB-05 records which kinds report. `ArchitectureTest` still forbids `com.kinetic.core` in Queen Bee's own classes |
| Robot 3D: robot model, components, POIs | INTEGRATE (pinned `KineticRobot.poi`); app 3D pages WAIT 1.9.0 (item/r3d) | `robot3d.json` | Queen Bee's own model (team-owned, never field CAD; the model file is committed, and so published in the public repo, only once the CAD is approved and the design is frozen, decision R1, 2026-12-12; until then it stays on the laptop and the app imports it locally) bound to `Turret/Measured` (deg), `Lift/Measured` (in), `Hood/Measured`, and `Shovel/Measured` (deg), the topics `KINETIC-PLAN.md` 6.2 and 21 publish; POIs-only `robot3d.json` from `emit.py` (13); POI at the shooter exit; the 3D field stays Kinetic's local import, never in our repo |
| Robot-published 3D shot prediction | INTEGRATE the data now, WAIT 1.9.0 to see it in 3D (`ROADMAP.md` 4 item 16: item/r3d, W23 r3-types draws a game-piece `[x, y, z, ...]` array in inches); a robot-side 3D curve topic stays request G2 | `Kinetic.put(name, double[])` (v1.8.3) now; 3D Field page in 1.9.0 | `Shot/*` topics, 2D track and landing circle with `Kinetic.field`, and `Shot/Arc3d` (60 points, converted to inches by `FieldFrames`) published now; KB-59 compares Kinetic's own estimated arc with real shots |
| Recordings, Replay, WPILOG import | INTEGRATE (viewing) | Laptop side | Opens Queen Bee's WPILOG files |
| On-robot input log | BUILD (an on-robot WPILOG logger is not planned, `INTEGRATION.md` 3(h); request G11) | Not planned | `InputLog` (section 15) |
| Live view of a team's own desktop sim | BUILD the host and the physics; INTEGRATE the connection (`ROADMAP.md` 4 item 14) through Kinetic's internal `KineticCore` SPI in one desktop-only class, `sim/KineticSimHost` (marked Moving, re-checked at each re-pin). The "other-simulator host" is PLANNED 1.10.0 (W21 m3-spike) as an example class and a README recipe, not a product feature (`ROADMAP.md` 3; `INTEGRATION.md` 1.5), so request G1 stays open | Internal now | `KineticSimHost` plus a WPILOG per sim run |
| Public sim plant kit | WAIT 1.10.0 for the mechanism plants (m3-testkit `KineticSimHardware`, `ROADMAP.md` 4 item 15); BUILD the drive and ball plants (request G15) | Planned for mechanisms | Small Queen Bee plants |
| Simulated time and explicit step in tests | INTEGRATE (v1.8.3, `ROADMAP.md` 4 item 15) | `KineticCommands.setClock(KineticClock)`, `KineticMechanismControl.update(pos, vel, batt, dtSeconds)` | One sim clock; the measured loop `dt` passed to every mechanism update (5.1) |
| `dt` cap and long-gap handling in mechanism controllers | INTEGRATE what exists (the pinned control caps its own profile and integrator step at 0.1 s); BUILD `DtGuard` for Queen Bee's own limiters and integrators (request G33 for a configurable cap and a long-gap event) | `KineticProfile.MAX_DT` inside `update` | `DtGuard` (5.1); Kinetic gets the measured `dt` |
| Statistical vision gate, duplicate-frame guard, innovation output | BUILD the d² and heading gates in Queen Bee's source gates before `addVision` (request G34); INTEGRATE the duplicate refusal (Kinetic's answer: given the real capture time, a repeated capture is OUT_OF_ORDER) | Gate and innovation PROPOSE (app W24 to W25, library 2.x) | `LOCALIZATION.md` owns the gates; Queen Bee's own `DUPLICATE` gate stays ahead of the tag solve |
| Actual-versus-reference path trail (along-track and cross-track error) | INTEGRATE the display (Kinetic's answer to G35); BUILD the along-track and cross-track numbers (request G35) | `targetPose`, the Field widget's compare topic, the `poseError` role; a reference trace is PROPOSE (W21 to W22) | `FieldDraw` publishes `Field/PathRef` (the compare topic in the practice layout) and `Path/Error` with the `poseError` role, practice only; the errors are logged every loop on every Pedro path (11.1, `AUTO-PLANNER.md` P10) |
| Motor-curve acceleration limits in the trajectory generator | BUILD (request G37) | Not planned; constant limits only | `TimingModel` corrects leg times from logged legs |
| Per-loop transaction counts, section timers, and loop-time budget assertions | BUILD (`ROADMAP.md` 4 item 15; request G19, merged with the section-timer request) | Not planned; Kinetic's own `Robot/LoopMs`, P95, and max are SHIPPED | `LoopTimer` and `TxCounter` as `Loop/*` topics (5.7); KB-02 compares them with Kinetic's numbers |
| Read, decide, write split in the template | BUILD (Queen Bee's own loop order; request G16 is a template request only) | Not planned | Queen Bee's own order (5.1) |
| Competition mode (R704) | INTEGRATE (`ROADMAP.md` 4 item 19; no automatic match detection, `INTEGRATION.md` 3(g)) | `Kinetic.competitionMode(boolean)`, `Kinetic.isCompetitionMode()`, the Competition Mode OpMode, or the flag file `/sdcard/FIRST/kinetic.competition` | KB-11 checks it on the robot. In a `MATCH_LOCK` build, `QbAuto.init()` and `QbTeleOp.init()` call `Kinetic.competitionMode(true)`; **`QbAuto.stop()` never clears it** (the AUTO-to-TeleOp transition is part of the match); only `QbTeleOp.stop()` or the pit OpMode `QbPitUnlock` calls `competitionMode(false)`, which clears only the code's own request. The event checklist also requires the Driver Station flag file. `MatchOpModeCompetitionTest` and `CompetitionGapSimTest` (server never started between AUTO stop and TeleOp init); parity test (section 18) |
| `kinetic.gradle` build info and source zip | INTEGRATE | The pin's `robot/kinetic.gradle` (`INTEGRATION.md` 2.2, 2.4) | Copied with the library by the 2.4 script |
| Shot physics, planner values, HIVE and FLOWER models, superstructure, clearance map, wall and contact fusion, sim game model, booklet | BUILD (`ROADMAP.md` 4 items 3, 10, 11, 13) | Never Kinetic (game- or robot-specific) | |
| Lights | BUILD (`ROADMAP.md` 4 item 12) | Nothing in the library; the template's `Leds` and `LedSignals` (local, ships 1.10.0) are a reference | `Leds` through the `Signals` arbiter (9.4); KB-14 checks the goBILDA positions |
| Test-only field app | BUILD FieldLab's measuring OpModes; INTEGRATE the viewing (`ROADMAP.md` 4 item 17: Field widget, recordings, Test Day) | The app covers viewing; it does not measure hub costs on another robot | `code/FieldLab` (section 17) |
| One-person test guards inside Kinetic's own library OpModes (stall and frozen-localizer stops, B and BACK stops, A to confirm, Driver Hub prompts) | WAIT (SOLO Phase C re-cut; `SOLO-TESTING-SPEC.md` 5; PLANNED on train-solo, not built; its timing is decision D6 and its release decision D7, `REQUESTS.md` G26; the team-set power cap is PROPOSE) | Planned for Kinetic's test runner; the app side (Phase A) is planned, not built yet | The written checklist `docs/beta/LIBRARY-OPMODE-SAFETY.md` (headed `KINETIC-GAP SOLO-C`) before each library OpMode (14.1) |
| The same guards for a team's own OpModes that move hardware outside a match | BUILD as a thin adapter (request G42: Kinetic PROPOSES a public `KineticTestGuard`, M, in Phase C or a 1.10.0 tp library lane, and says TEAM-BUILDS until then) | Not planned yet | `kinetic/gaps/BetaPrompts` (headed `KINETIC-GAP G42: remove when a pin carries a public KineticTestGuard`), the one stop-and-confirm class of 14.1, with exactly the proposed signature and Phase C's buttons and numbers |

Rules for every request to Kinetic: generic use case, round example numbers, no 38063 or Queen Bee names
(`kinetic-requests.md`). Every open gap is filed there as G1 to G42 (G31 is the old AP-1, partner and dynamic
obstacles; G32 is the old NEW-1, a flywheel speed observer; AP-2 is merged into G12 and NEW-2 into G20; G33 to G37
came from the research in the 2026-12-12 pass, `KINETIC-PLAN.md` 0.1 and 26; G38 to G42 came from the second
reconciliation pass: G38 a pose with its uncertainty, G39 tag layouts that change at run time, G40 a read of the
correction the estimator absorbed, G41 several named control maps for one OpMode, and G42 a test guard for a team's
own OpModes). Bugs are B1 to B7, ideas F1 to F16, questions K1 to K8 (K7 withdrawn), and field tests for Kinetic T1
to T12. G36 is P1. Kinetic's triage of the simulator
report (`SIM-TAKEAWAYS-TRIAGE.md`, summarized in `kinetic-requests.md`) recommends folding G1, G2, G5, G10, G15, G19,
G34, G36, and G37 into planned waves or later releases; those are recommendations, not plan items, so every tag here
stays until a `ROADMAP.md` refresh names one, and then only the matching adapter is re-tagged. Kinetic's FINAL
answers to every request (`REQUESTS.md`, 2026-12-12) are in `kinetic-requests.md`, "Kinetic's answers"; the tags
they changed are in this table and in 25.10. A gap that
is BUILD here keeps its request open, so Kinetic can adopt it later; the `kinetic/gaps/` workaround for it is
headed `KINETIC-GAP Gn`.

### 14.1 Beta-test hooks (Queen Bee is Kinetic's beta robot)

**Superseded by the re-pin to de5542d (2026-12-14; `KINETIC-PLAN.md` 0.6 wins).** `BetaPrompts` is not built: Queen
Bee's moving OpModes use the pinned public `com.kinetic.KineticTestGuard` directly, and the team-set power cap for
Kinetic's own tests is `Kinetic.tuning.maxPower` (in the pin, not PROPOSE). Older lines in this file that call
`BetaPrompts` BUILD or the power cap PROPOSE are kept as history.

The KB-xx tests come from Kinetic's final `BETA-TESTS.md` (2026-12-11; tiers A hub only, B on blocks, C floor, D
field). The architecture gives them a fixed home; `TEST-PLAN.md` 9 and `KINETIC-PLAN.md` 27 hold the procedure and
the map from the old QB-BT ids. Kinetic's test and tuning pages are being redesigned for one person, so Queen Bee's
procedures name the KB id and the goal, not today's page steps. No KB test runs on the StarterBot; tier A tests may
run on Queen Bee's own hub before the robot is built if the user allows it (tier A is hub-connected and nothing drives, but KB-11 and KB-48
command motors and servos in some steps, so those steps run on blocks with the user present and are skipped on a
bare hub, `TEST-PLAN.md` 9.4; Kinetic fixed its tier A header to say so, B7).
- `opmodes/beta/`: one OpMode per KB test that needs robot code, in a separate Driver Station group ("QB Beta"),
  never a match OpMode, never started in a match (R704, R904).
- **Three homes for a KB test** (the one list; `KINETIC-PLAN.md` 27.5 and `TEST-PLAN.md` 9.1 copy it):
  1. **Kinetic's own OpModes, Kinetic-driven** (Drive Tuning, Mechanism Tuning, Device Tester, the Shooter page's
     Flywheel tuner): KB-23 to KB-32, KB-50, KB-51, KB-52, KB-54, and KB-53's Flywheel tuner part. They run under
     Kinetic's guards only: the robot-side guards of today's library, Kinetic's app-side Phase A model when it ships
     (attended start, countdown, stop on any key or click, frozen-pose watchdog; planned, not built yet,
     `SOLO-TESTING-SPEC.md` 2), and Phase C if it ever ships. Queen Bee never wraps them, so **no 0.6 clamp applies**
     there (KB-26's MAX SPEED, KB-30's VMAX, and the SOLO-11 full-power check run at full power by design); the team
     reads the `LIBRARY-OPMODE-SAFETY` checklist before each one. Queen Bee's drive motors have no encoders, so
     Phase A's encoder rule for the frozen-pose watchdog cannot guard a Pedro follower run (KB-30 to KB-32); those runs
     are bounded by Kinetic's caps and stop inputs, and the user keeps the Driver Hub STOP in hand
     (`SOLO-TESTING-SPEC.md` 2.7 and 11 D1).
  2. **`QbShotCalibration`, under `BetaGuard`:** the tests that need Queen Bee's shooter firing: KB-53's shot
     detection and live `SHOT_TABLE` part, KB-58 (real shots on the field, with the table-shot mode), and KB-59 (the
     3D arc against real shots, with the solver) (`SHOT-PHYSICS.md` 18). The 0.6 clamp caps these shots at about
     120 in [calc], so KB-58 and KB-59 stay inside 120 in until the user answers open item 6 (`SHOT-PHYSICS.md` 22,
     README K9): may the flywheel alone run above the clamp in a KB test, firing only into a net or a CELL with the path
     clear?
  3. **`opmodes/beta/QbBeta_*`, under `BetaGuard`:** every other test that needs Queen Bee's code running, for example
     KB-35 (Ivy command ends; the project depends on `com.pedropathing.ivy:pedro` 1.1.1), KB-36, KB-41, KB-45, KB-55
     (Kinetic's own auto runner, `QbBeta_55_AutoRunner`, run with competition mode off and `KineticAuto.reset()` first,
     plus its INIT-only B1 step `QbBeta_55_B1Check`, which moves nothing, turns competition mode on by its own code
     request, and runs Kinetic's B1 workaround picker, `KineticAuto.load` and `setAlliance`; these two are the only
     places any `KineticAuto` call may run, with Pedro not built there; `KINETIC-PLAN.md` 0.5), and KB-56.
- **The spec's real-robot checks** (`SOLO-TESTING-SPEC.md` 13: one-click start and every stop input, push tests alone,
  the frozen-pose watchdog, budgets, the gamepad remote, and the rest) run on Queen Bee as the beta robot once Kinetic
  says Phase A has integrated; results use the `BETA-TESTS.md` 1.3 format.
- **One stop-and-confirm class, `kinetic/gaps/BetaPrompts` (BUILD as a thin adapter for request G42, headed
  `KINETIC-GAP G42: remove when a pin carries a public KineticTestGuard`).** Its public methods keep exactly the
  signature Kinetic proposes for `com.kinetic.KineticTestGuard` (`begin(name, tier)`, `exemptKeys`, `maxPower`,
  `timeLimitS`, `confirmed(g1, g2)`, `mustStop(g1, g2, power, speed)`; `KINETIC-PLAN.md` 27.2), so it can be swapped
  for the import. It
  serves every Queen Bee OpMode that moves hardware outside a match: the `QbBeta_*` OpModes, `QbShotCalibration`,
  every `opmodes/tuning/` OpMode, and Robot Check's moving steps; FieldLab compiles the same source file through its
  shared source set, so its guard follows the same rule (`TEST-PLAN.md` 8.2). It gives the Driver Station prompt
  "Robot on blocks? A to confirm" (or "Floor test, user present? A to confirm" for a floor-needed test), the stop
  buttons below, and, on floor runs, a stall and frozen-localizer stop with Phase C's numbers (power at least 0.3 for
  0.75 s with pose speed under 1 in/s; mechanism encoder speed under 2% of max; `SOLO-TESTING-SPEC.md` 5).
- **The one button rule** (every OpMode that uses `BetaPrompts`; `PORT-MAP.md` 6.5 lists each OpMode's own keys):
  in INIT, **A confirms** each prompt. During a run, **X, B, and BACK on either gamepad always stop** every output the
  same loop. **Any other button stops too**, unless it is one of the OpMode's declared keys (its exempt set); A is in
  every exempt set and never stops. A `QbBeta_*` OpMode declares no keys besides A, so there every other button
  stops, LB or RB alone included; `QbShotCalibration` declares the D-pad (with A, it labels results, `SHOT-PHYSICS.md`
  15) and its adjust keys; each tuning OpMode declares its few adjust keys. No exempt set holds X, B, or BACK. LB+RB
  together has no meaning and never starts anything (it is Kinetic's app-side gamepad-remote start chord on Kinetic's
  pages, 2.7). X matches Phase A's remote stop, and B and BACK match Phase C's planned robot-side stops, so a person
  learns one set.
- **Why BUILD, and the one removal rule.** Phase C (PLANNED on train-solo, not built; its timing is decision D6,
  `SOLO-TESTING-SPEC.md` 11) puts its guards inside Kinetic's own test runner and its gamepad feedback in the internal
  `core` package, which `ArchitectureTest` bans; its `Kinetic.tuning.requireHold(true)` only makes Kinetic's own tests
  require a hold. So nothing in Phase C serves a team's own OpMode. At the re-pin that carries Phase C, Queen Bee
  re-checks that `BetaPrompts`' buttons and numbers still match Phase C's and removes nothing. The class goes when a
  pin carries a public `KineticTestGuard` (Kinetic's answer to G42: PROPOSE, M, in Phase C or a 1.10.0 tp library
  lane): `BetaPromptsTest` runs against the import first, then the import replaces it. `BetaGuard` stays.
- `kinetic/beta/BetaGuard` wraps only the `QbBeta_*` OpModes and the KB runs inside `QbShotCalibration`: (1)
  `MATCH_LOCK` off, (2) a power clamp of 0.6, (3) a time limit per run, (4) the Driver Station STOP, which always
  wins, and (5) `BetaPrompts`. The 0.6 clamp stays Queen Bee's own even after Phase C: Kinetic's team-set power cap
  (G26) is PROPOSE, and it would cover only Kinetic's OpModes. Tuning OpModes and Robot Check use `BetaPrompts` without `BetaGuard`; their own limits
  apply (Robot Check keeps the StarterBot's 0.6 clamp, `QbTurretTuning` its own 0.6 clamp, `PORT-MAP.md` 6.5).
- **Rules from `BETA-TESTS.md` 1.2:** the user's OK before every hub session; robot on blocks for anything that moves
  unless the tier needs the floor (KB-26 and KB-53 fire real pieces into a net with the path clear); the user present
  for any motion; never during a match; **a Kinetic session never starts motion**: motion clicks on Kinetic pages are
  made only by the user, or by the Queen Bee session with the user present (rule 5); no beta OpMode stalls a motor or
  causes a brownout on purpose (rule 6); third-party jars need the user's OK each time. The Kinetic session is
  messaged before any Kinetic-driven motion. Battery volts are recorded at the start of every tier B, C, or D run.
- `kinetic/beta/BetaLog`: writes each run's numbers to the input log and a short summary the team copies into
  `docs/kinetic-beta-results.md` in the `BETA-TESTS.md` 1.3 entry format (library commit and tree, app version and
  commit, date, tier, result, observations, files). Raw robot numbers are allowed there, but no event names, match
  numbers, team numbers, or people's names; anything sent to Kinetic uses generic round numbers.

## 15. Logging and replay (BUILD)

- **Input log:** one WPILOG file per OpMode run on the SD card (for example
  `/sdcard/FIRST/queenbee/logs/qb-20261215-143205-auto.wpilog`; the name and the AUTO and TELEOP pairing rule are in
  `docs/SIM-VIEW.md` 6). Local files, not wireless streaming: R704.D bars
  third-party dashboard streaming and continuous video during matches, and TU13 left it unchanged (`MANUAL-TU13.md` 3).
  Re-read R704 at each new Team Update.
- **Each loop:** every `XxxInputs` (worker results and tuning changes included), the `LoopContext`, every output, the
  `ShotSolution` and `Shot/Arc3d`, the estimator state with each accept or reject reason, sub-machine states, fire
  reasons, task and planner events, alerts, section times, and the transaction count.
- **Auto-spin proof (added 2026-12-14; `LOCALIZATION.md` 6.6.8):** named events for every gyro zero and drift
  check, Pinpoint restart, firmware and CRC state, odometry refusal (with the raw reading), START assert, heading
  gate hold, heading disagreement, spin watchdog trip, IMU health refusal, and NaN drive power. INIT is logged at the
  full loop rate from the INIT confirm on (the zero window), at 10 Hz before it. A short `QB-AUTO` text copy (about 15
  lines per match: zeros, firmware, arming, START, every hold or trip with its reason, and an AUTO-end summary with
  the heading change by Pinpoint and by IMU) goes to the Robot Controller log from `LogWriterThread`, so one search
  lines it up with the SDK's own power and communication lines, and it survives a lost or gapped WPILOG.
- **Size:** sized by a test, not a guess. `LogSizeTest` builds the worst-case record from `LogSchema` (16 tags in
  view, a shot loop with the `Shot/Arc3d` arc, every alert raised, a plan result) and the typical record; the old
  "about 600 bytes [est]" is only a starting figure. The arc (1,440 bytes) is logged only at shots, since replay
  recomputes it (`SHOT-PHYSICS.md` 14). At 600 bytes and about 38 to 54 Hz a 158 s match (30 s AUTO, 8 s
  transition, 2:00 TeleOp, manual 10.4, unchanged in TU13) is about 3.6 to 5.1 MB; INIT is logged at 10 Hz. Fine for
  the SD card.
- The main thread copies bytes into a preallocated ring sized for 1 to 2 s of worst-case records; `LogWriterThread`
  flushes and calls `fsync` every 0.25 to 0.5 s [TUNE] and once more when `stop()` signals it (championship A7), so a
  power cut loses at most half a second; the OpMode thread never calls `fsync` (11.1). If the ring fills (an SD-card
  stall), the record is dropped, counted, and its loop index is missing from the file. FieldLab has an SD-stall card (a
  slow card and a long fsync) that measures how long a stall lasts.
- **Gaps in a log are visible.** Every record carries its loop index. `ReplayHarness` checks the index sequence and,
  at the first gap, stops comparing and reports "replay not valid after loop N" instead of a false mismatch.
- Metadata in the header: build hash, Kinetic pin, config hash, surface hashes, route hashes, alliance, mode, seed.
- **Replay:** `ReplayHarness` (JUnit and a CLI) builds `Robot` on `ReplayParts`, feeds logged inputs loop by loop
  (worker results and tuning changes at their logged loops), and compares every output bit for bit. Uses: reproduce a
  match bug; check that a change does not change decisions (golden logs); try new tuning on a recorded match. Priority
  B (championship A7, 971): `ReplayHarness` writes an A/B log with `Original/`, `Replay/`, and `Diff/` entries, so a
  changed decision can be opened in Kinetic or AdvantageScope beside the original.
- **Determinism rules** (tests and review): one clock read per loop; no `System.nanoTime`, `ElapsedTime`,
  `Math.random`, or unseeded `Random` in logic; no hash-order iteration for decisions; background results and tuning
  changes only through logged inputs; plain `double` math in a fixed order [VERIFY the Android runtime's float
  behavior matches the JVM's]. **Timing values are diagnostics, except through a logged input:** `LoopTimer` and
  `TxCounter` times are never read by a decision; a timing value a decision needs (the solver's read-to-write median,
  `Inputs.timing.readToWriteS`; the loop period) is computed from earlier loops, copied into the Inputs in step 3,
  logged in step 4, and replayed from the log. Worker jobs read only the immutable copies they were posted with
  (5.2). **`WallClockScanTest`** (`SIMULATORS.md` 11.4 item 1) scans the source and fails on any `System.nanoTime`,
  `System.currentTimeMillis`, `ElapsedTime`, or `SystemClock` call outside `core/Clock`, `io/hardware`, `LoopTimer`,
  and `logging`; the skeleton's eight call sites go away in the port (section 20). Angles are never averaged as plain
  numbers: `Angles.circularMean`, with a wrap test at +/-180 deg (championship A6).

## 16. Robot Check, the booklet, and docs

- **Robot Check (INTEGRATE Test Day; WAIT 1.9.0 for the pre-match self-check).** `docs/ROBOT-CHECK.md` in Test Day
  Markdown is the single script: Kinetic shows it as a live checklist, and `QbRobotCheck` walks the same steps on the
  Driver Station (its `RobotCheckScript` is parsed from the asset copy; a test checks the step ids match). Steps: hubs
  and battery, Pinpoint, IMU, each wall sensor against a known distance, Limelight fix, webcam, turret on its zero
  stop, hood sweep, lift, intake, indexer, gate re-phase, S1, S2, S3, shovel poses, lights, every `DISABLE_` flag, and
  the Competition Mode OpMode's tuning snapshot (Kinetic risk R3: select **Kinetic Competition Mode**, read the
  snapshot during its INIT, and press STOP **without START**, because START switches the flag file and restarts the
  Kinetic server, an R704 risk at an event; START only in the event checklist step whose job is to set the flag).
  Step 1.3 measures the battery's resistance (a short known load, championship O3, priority B) and saves it to the
  battery book by battery ID; `PowerModel` and the INIT `BATTERY_REST` check (7.1) read it. Hand steps use Kinetic's
  one-person timing (at least 30 s per hand step, the window starting at the first change, `SOLO-TESTING-SPEC.md` 4.6),
  and the keys and prompts go through `BetaPrompts` (14.1; keys in `PORT-MAP.md` 6.5). `BetaPrompts` refuses in
  competition mode, like Kinetic's proposed `KineticTestGuard`, so at an event, where the flag file keeps it on, the
  moving steps would be refused [VERIFY with the user, README 6.3 BP1; default: moving steps in the pit before the
  pre-event flag step, static steps only at the event]. Power clamped to 0.6
  (StarterBot rule). A turret backlash step (championship O6, priority C: reverse slowly and time the servos before
  the Through Bore moves) is deferred until data asks (`PORT-MAP.md` 17).
- **Drive team booklet (BUILD, generated)** in `docs/booklet/`: controls page from `Bindings`, auto pages from the
  route data and the Mode 1 vs Mode 2 table, Robot Check and pre-match pages from the Test Day files. Golden-file
  tests keep it in step with the code. A post-match review page (championship O4, priority C) is planned for later.
  Kinetic makes PNG route sheets only for Auto Builder files (`INTEGRATION.md`
  3(c)); Mode 2 routes are Step-list data, not Auto Builder autos, so route images come from a small Queen Bee renderer,
  and the booklet never depends on the app (legs saved as `.kpath`, 11.3, can still be viewed in the Auto Builder).
- **Docs:** beginner README (start-here table with times, "how to know it worked" lines, honest status), `TUNING.md`
  (drafted from 16.1 below), and the measurement procedures the user asked for (ball mass and size, bounce and squish,
  slow-motion shot video).

### 16.1 Tuning order (the draft of `docs/TUNING.md`)

One ordered path through the [TUNE] values spread across the design files. Do the steps in order; each step names its
test card and the knobs, never the steps of a Kinetic page (those pages are being redesigned for one person,
`SOLO-TESTING-SPEC.md`). Nothing moves without the user present; B is on blocks, C on the floor.

Rules for every step (`SIMULATORS.md` 11.3): one set of measured numbers (kS, kV, kA, kG) feeds the feedforward, the
gain suggestion, the sim plant, and the model check, so needing two gain sets means the plant or the delay chain is
wrong; every Queen Bee PID term uses the measured, `DtGuard`-capped `dt`, and Kinetic's controllers get the measured
`dt` and cap their own step (5.1); the flywheel's per-ball dip and the lift's changing load
use a ported `DCMotorBiasEstimator` (BSD, about 30 lines), checked in JUnit against an injected load; a JUnit
robustness gate runs each mechanism step and disturbance test over 50 seeds of plant error, delay (+/-10 ms [est]), and
battery (12.0 to 13.6 V); an offline optimizer (laptop only, Nelder-Mead from SIMC, worst-case cost) only suggests
gains with a diff; the CR-servo turret uses a relay test, since it has no volts model.

| Step | What | Card | Knobs (file) |
|---|---|---|---|
| 1 | Drive and Pedro: directions, localizer, follower | KB-28 (B), KB-30, KB-31, KB-32 (C); FL-05, FL-06 | Pedro constants, `AccelCaps` (`PORT-MAP.md` 5) |
| 2 | Turret: zero, directions, gains, taper | KB-50 (B; turret with soft limits, old QB-BT-12), `QbTurretTuning` (G7) | turret kS, kV, kP, profile; `T_WORST` taper (7.2) |
| 3 | Lift: zero, gravity, end-of-travel limit | KB-50, KB-24 (B) | kS, kG, kV, kA; end power cap (7.2) |
| 4 | Flywheel: model, at-speed band, observer | KB-26, KB-53 (B); `SHOT-PHYSICS.md` P4b | kS, kV, kA; `sigmaWheelRel` from P4b |
| 5 | Gate crank: phase, timeout, S2 re-phase | bench (B) | crank timing, S2 timeout (10.3) |
| 6 | Wall sensors | FL-LOC-6 (W1), FL-LOC-7, FL-08 | `WALL_GAIN`, `WALL_OFFSET_MM`, `R_CLEAN_MM` (`LOCALIZATION.md` 17) |
| 7 | Limelight and the camera chain | FL-09, FL-LOC-3, FL-LOC-4, mount calibration (`LOCALIZATION.md` 8.9) | lens offset (fixed 100 mm, decision 8b; the calibration only checks it), `LL_TIME_TRIM_MS`, tag std devs |
| 8 | Estimator SHADOW, then APPLY | LOC-B1 (KB-41, tier D; KB-08, tier A, the Limelight orientation POST cost), `LOCALIZATION.md` 12.3 | `EST_*` (`LOCALIZATION.md` 17) |
| 9 | Shot fit stages C1 to C4, in the bring-up order of `SHOT-PHYSICS.md` 17.1 (championship S9): `dAlpha` from video first, then one `eta0` per piece and nothing else, then the other eta terms and `spinEta` only as the data covers them; every shot logs its ball lot and ball-age note | `SHOT-PHYSICS.md` 17.1, P4b, P4c | eta terms, Cd, `clScale`, release delay |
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

## 17. FieldLab: the test-only field app (BUILD the measuring OpModes; INTEGRATE the viewing)

The user allows robot-agnostic field tests on the StarterBot, but no Queen Bee app on the team hub.
- **What it is:** a separate small FTC project, `code/FieldLab`, with its own OpModes (all named "FL ..."), its own
  hardware configuration name on the hub (never the team's active configuration) [VERIFY with the user], and a Driver
  Station line "FIELDLAB, NOT FOR MATCHES". It compiles only `shared/fieldmath`, `shared/bench`, and the Kinetic
  copy. No Queen Bee robot code, no StarterBot mechanism control beyond driving. It never saves Kinetic tunables (its
  tunable classes use their own class ids), and its checklist backs up and restores `/sdcard/FIRST/kinetic/` and the
  flag file `/sdcard/FIRST/kinetic.competition` (`TEST-PLAN.md` 8.2) by Kinetic's answer to K8: never hand-write
  `tunables.json` or `server.json`; restore every file with its original modification time (an old `autos/` or
  `robot/robot3d.json` file restored with a new time can beat the APK copy); restore the flag file exactly (deleting
  it turns competition mode off). What Queen Bee wants from Kinetic for it is
  only Test Day cards plus recordings (request K8); Kinetic does not need to build a field-test app, which matches
  `ROADMAP.md` 4 item 17 (INTEGRATE the viewing; BUILD only what the app does not do, here the measuring OpModes).
- **What it measures:** (1) the **hub cost table**, measured once and stored in `data/fieldlab.json`
  (`SIMULATORS.md` 11.4 item 5): bulk read per hub, motor and servo writes, mode and PIDF changes, Pinpoint at 400 kHz,
  the S1 color read, the REV 2m status poll and range read, the hub IMU, voltage and current reads, Limelight calls,
  telemetry transmit, and GC (`art.gc.*`), plus the loop-period histogram; they feed section 5.7 and the sim's
  `SimTiming` (19.1); (2) the laptop-to-hub CPU factor by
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
| Architecture | Import rules; no clock or random calls in logic (`WallClockScanTest`, 15); every IO has sim and replay versions; every Inputs class round-trips; the Kinetic copy matches `kinetic.pin` (`KineticManifestTest`); `KineticSimHost` is the only `com.kinetic.core` user; every match OpMode calls `Kinetic.competitionMode(true)` in `init()` and `QbAuto.stop()` never clears it (`MatchOpModeCompetitionTest`, `CompetitionGapSimTest`); `TurretWrapTest` (not `continuous()`) under `MATCH_LOCK` (`MatchOpModeCompetitionTest`) | Hard |
| Update order | Read phase before logic, write phase after, `Kinetic.loop()` once and last | Hard |
| **Transactions** | `TxBudgetTest`: exact count per superstructure state from the sim IO counters | Hard (exact, deterministic) |
| **Allocation** | `ZeroAllocTest` (scenarios `busy-shot-intake-wall` and `auto-path-follow`): **0 bytes from Queen Bee code; library allowances ratcheted** (Kinetic in `kinetic-alloc.json`, Pedro in `pedro-alloc.json`, the worker pathfinder in `pathfinder-alloc.json`; ThreadMXBean, the template's method); FL-02 measures GC with Pedro following; `PracticeAllocBudgetTest`: practice mode under a small budget with adapters at 10 Hz [est] | Hard |
| Operation counts | Solver iterations, RK4 steps (500, true worst case `busy-shot-unknown-cold`), surface lookups (72), localization updates per loop; planner nodes (600) and leaves (432) per plan | Hard |
| Timing | `CpuBudgetTest`: per-section p95 times the hub factor, plus a separate "first 2 s after START" figure after the INIT warm-up (`TEST-PLAN.md` 3.2) | CI: 3x margin [est]; strict locally and in the on-hub benchmark OpMode (`QbHubBenchmark`) |
| Route library | Every Mode 2 route, both alliances: validator, analysis, sim LEAVE and PARK | Hard |
| Replay parity | Golden logs replay bit for bit (worker results and tuning changes included) | Hard |
| Competition parity | A whole sim match with competition mode on vs off makes the same decisions (R704) | Hard |
| Faults | Sim runs (timing mode STRESS, 19.1) with each injected fault (8.1 and 7.2 list, `TEST-PLAN.md` 6.7: Pinpoint runtime loss 0.3, 1, and 5 s with return; CH reset and brownout; S2 stuck clear and stuck blocked; I2C quiet failure; hand-off delay over 30 s; turret relaxed 2 deg; beached on a ball, `BEACHED`; IMU silent in a burst, `TILT_UNKNOWN`) end in the named degraded mode, never a crash; during `EH_LOST` the probe-loop rule of 7.2 holds (probe loops at most 40 ms + `EH_PROBE_MAX_MS`, at most 2 per second; every other loop under 40 ms; probing stops after one over-cap probe) | Hard |
| Sim regression | 20 fixed seeds per mode; mean score and foul count within a band | Every pull request |
| Monte Carlo | 500 seeds per start and partner preset | Nightly or by hand |
| Booklet | Golden files | Hard |
| Endgame and recovery (decisions U2, A5, J1) | `ForcedParkTest` (cue times, takeover at the latest safe park start, sticks ignored, re-target on a blocked spot, never a push over 1 s, at rest by 0:00, rule stops win), `TurretRehomeTest` (waits for no volley and no pending shot, the -200 deg stop, debounce, back-off, tag check), `JamRedundancyTest` (both sources = jam, one = suspect and its escalation, low-power arming, disagreement count, stuck bit) | Hard |
| Time guards | `DtGuardTest` (cap at 0.05 s, re-seed after 0.15 s, `LONG_GAP`); `Angles.circularMean` wrap test; `FaultRangeTest` (the `FAULT_RANGE` latch: set past a stop, cleared only by a re-home); `FireGateSourceLossTest` (every sensor-fed term refuses on a stale source) | Hard |
| Fusion and sim fidelity | `ConsistencyGateTest` (the statistical gate and frame key before `addVision`), `CollisionPlantTest` (swept contacts), `TimingModesTest` (IDEAL, CHARGED, TRACE, STRESS; every seeded mode repeats bit for bit), `LoopPeriodSamplerTest` (CHARGED p50 and p95 within 20% of `fieldlab.json`), `AutoTimelineTest` (19) | Hard |
| Beta hooks | `BetaGuardTest`, `BetaPromptsTest` (the one button rule of 14.1), `BetaResultsFormatTest` (the `BETA-TESTS.md` 1.3 entry), `IvyWrapperEndTest` (desktop pre-check for KB-35), `BetaOpModeListTest` | Hard |
| Mechanism robustness | Each mechanism step and disturbance test over 50 seeds of plant error, delay, and battery (16.1) | Nightly |
| Fast path equals slow path (championship A9, priority B) | Every hot-loop shortcut (surface lookup, cached transform, sliced publishing) checked against its plain version on recorded inputs. The rest of A9, also priority B: three agent skill files in the repo (build an auto from the planner config, summarize a log's shots and misses, find the slow part of a loop) | Hard, once added |

Timing on shared CI machines is noisy, so CI fails hard only on exact measures; timing budgets run with a wide
margin there and strictly on a laptop and on the hub.

**CI (GitHub Actions, the 9143 workflow shape):** on pull requests and pushes to main; read-only permissions;
cancel superseded runs; 30 min timeout; Gradle cache; Java 17. Jobs: build QueenBee and FieldLab, unit tests (all
hard families), `emit.py --check`, the Kinetic manifest check, sim smoke, the content guard (`check_public.py`: no
`cad/vendor/andymark`, no `field_official.json`, `flower_official.json`, `field_model.json`, `flower_model.json`, no
STEP or mesh files from the field, no email address, no local user paths; hard), and
the **commit-author guard** (`check_authors.py`: lists every `git log --format='%ae %ce'` address that is not a GitHub
noreply address; a report only, by the user's decision of 2026-12-14, 3.1).

**Build:** FTC SDK 12.0, JDK 17, JUnit 4.13.2, and Pedro as the skeleton's `build.dependencies.gradle` has it:
`com.pedropathing:revhub:3.0.1`, `com.pedropathing:tuning:1.0.0`, and `com.pedropathing.ivy:pedro:1.1.1` (Kinetic's
Pedro support is verified against SDK 12.0 and Pedro 3.0.1, `INTEGRATION.md` 3(d); KB-35 checks the Ivy commands).
Gradle tasks: `assembleDebug`, `testDebugUnitTest`, `buildShotSurface`, `buildLegs`, `simMatch` (mode, seeds, start,
partner, timing mode), `replay` (log file). The sim stays on the unit-test classpath for now. `com.kinetic` runs on a
plain desktop JVM: Kinetic's own simulator runs the real core there (`ROADMAP.md` 3 Simulator row and 4 item 14), so
a separate pure-Java sim module stays possible if the Android Gradle plugin makes the test classpath awkward.

## 19. The desktop match sim (BUILD the host and the physics; INTEGRATE the connection through `KineticSimHost`)

- **What runs:** the real `Robot`, superstructure, solver, estimator, planner (worker inline, results delayed as in
  5.2), Pedro (or the flagged sim follower), and Kinetic calls, on `SimParts`. The OpMode lifecycle runs: INIT with
  scripted gamepad answers, AUTO 30 s, transition 8 s, TeleOp 120 s, end.
- **Time:** physics sub-steps at 2 ms; the robot loop's own timing comes from `SimTiming` (19.1), so loop-time
  effects, read-to-write delay, worker lateness, and moving-shot errors show up. One sim clock drives Queen Bee's
  `Clock` and `KineticCommands.setClock`; nothing in the sim reads wall time.
- **Plants:** the models in section 6.2, built by `SIMULATORS.md` 11.1: one world in plain Java with a fixed 2 ms
  step, seeded, no wall clock; dyn4j (or a small hand-written 2D contact layer) only for chassis, walls, field
  elements, robots, and floor balls, with its step and iterations set by hand; a mecanum plant with a per-wheel
  traction cap (mu times the wheel load) and BRAKE modeled as a short, accepted only when Pedro's AutoTune run in the
  sim gives the robot's own follower numbers; plants from measured kS, kV, kA, and kG (linear parts stepped exactly,
  gravity and hard stops with RK4; a hard stop keeps drawing stall current), with the sim's "true" constants equal to
  the measured ones times a seeded error (about +/-3% kV, +/-15% kA [est]); truth kept apart from the sensors (robot
  code never sees truth); an explicit ball life cycle (floor, in the robot, in flight, scored, out of play) with the
  ball count checked every step; and the known-answer tests of `SIMULATORS.md` 11.1 item 6 (free speed and stall
  force, drive acceleration against mu g / sqrt 2, flywheel spin-up, energy never rising with no input, ball
  conservation, and the same seed giving the same state hash at 1x and at maximum speed). No velocity-servo drive
  motors, global torque fudge, or FRC carpet friction: mu is measured on FTC tiles.
- **Game model (`FieldConfig` field numbers only: manual values and [MEASURE] defaults):** balls on the floor, the indexer path, HIVE cells with the tip model
  (tip at 8 POLLEN-equivalents, NECTAR 5/3 [VERIFY on a real HIVE]), HIVE tag poses per tilt state, FLOWERs, GARDENs,
  LOADING ZONEs, human-player NECTAR.
- **Flight (`SIMULATORS.md` 11.2):** the same `FlightModel` code with its own "true" coefficients and noise (exit
  speed, spin, efficiency drift), separate from the solver's fitted values, so the sim tests the solver instead of
  agreeing with it; per-ball noise (mass, diameter, grip) is drawn once per ball from the seed. The launch velocity is
  the exit point's velocity on the moving chassis plus the exit speed, and the ball's spin includes the chassis turn
  rate, so shooting on the move falls out of the physics. Each shot drains flywheel energy (the momentum model, never a
  fixed percent dip; the three drain forms are compared, `SHOT-PHYSICS.md` 16.1); bounces are impulse events with a
  measured restitution and friction and a grip-or-slide rule; above about 10 m/s [est] a swept test keeps a fast ball
  from passing through a thin HIVE or CELL part in one step; an optional roller-pinch model cross-checks the launch.
  Validation gates V9 (contact and drain), V10 (the velocity source), and V11 (miss per degree of tilt) join V1 to V8
  (`SHOT-PHYSICS.md` 16.2).
- **Drivers and other robots:** `SimDriver` presses the real `Bindings` through a sim gamepad; a scripted partner from
  the partner presets; an optional defender.
- **Faults (`FaultInjector`):** Limelight dropouts and latency spikes, a wall sensor blocked by a robot, Pinpoint
  slip, missed pickups, a jam, a stuck gate, a gate out of phase, low battery, loop overruns, Expansion Hub loss, a
  turret encoder reset.
- **Referee:** scores by Table 10-2 and flags G402, G403, G404, G407, G408, G409, G410; a match report per run.
- **Outputs:** a WPILOG per run (Kinetic Open file and Replay, AdvantageScope) and a score sheet. `INTEGRATION.md`
  3(h) lists WPILOG import but does not say whether a WPILOG written outside Kinetic draws its poses, and that
  AdvantageScope opening is not checked yet [MEASURE: `WpilogKineticOpenCheck`, the desktop Test Day card of
  `TEST-PLAN.md` 6.9, run at every re-pin; KB-29 checks the real-robot side]. The sim's true pose is published (live)
  and logged as `Field/Truth`, a plain pose-kind entry with frame `pedro` and no role (the name Kinetic's own sim uses
  and the fallback name in request G1), desktop only, never read by robot code. Marks are written in Kinetic's
  `Kinetic/Marks` entry with the kinds `robot` (task marks), `shot` (each release), and `diag` (`LONG_GAP` and faults);
  an unknown kind is skipped on import (`KINETIC-PLAN.md` 22).
- **Run summary line (`SIMULATORS.md` 11.1 item 7):** code version, sim version, config hash, seed, field model
  version, timing mode (19.1), the score breakdown, and a (wall s, match s) pair every 10 s. Tools refuse to compare
  two runs whose summary lines do not match.
- **Auto timeline (`SIMULATORS.md` 11.1 item 9):** each AUTO task's or step's start and end on the sim clock, logged
  and drawn as bars in the run's match report, so an AUTO that runs past 30 s is obvious (a timeline under Kinetic's
  field view is a generic idea for Kinetic, `SIMULATORS.md` 12 item 34). A step's leftover time carries into the next
  step.
- **Live view (`sim/KineticSimHost`, test source set, never in the APK):** starts `KineticCore` on the desktop with
  its SPI setters (`KineticCore.get()`, `start(port, storageDir)`, `setRobotInfo`, `setOpModeControl`,
  `setDeviceProvider`, `setGamepadSource`) so the Kinetic app connects to a running sim as it would to a robot. These
  are internal, so the class is marked Moving, `ArchitectureTest` allows `com.kinetic.core` in this one class only,
  and every re-pin runs a smoke test that starts and stops it. WPILOG files stay the record of every run. Kinetic's
  "other-simulator host" is PLANNED 1.10.0 (W21 m3-spike) as an example class `KineticLaptopHost` and a README recipe,
  not a supported API (`ROADMAP.md` 3 Simulator rows; `INTEGRATION.md` 1.5 calls it a spike), so request G1 stays open;
  the class switches to a public host only once Kinetic names one as supported.

### 19.1 Sim timing (`SimTiming`, `SIMULATORS.md` 11.4)

The robot loop's time in the sim comes from the calls the real code makes, not from a fixed period, so loop-time
effects (read-to-write delay, stale bulk data, worker lateness, moving-shot error) show up where they would on the hub.

- **One injected clock.** The sim clock drives Queen Bee's `Clock` and `KineticCommands.setClock`; no class reads
  wall time (`WallClockScanTest`, 15).
- **Lockstep with charged costs (item 2).** For each IO call in program order, `SimTiming` (1) advances the plants to
  the call's time, (2) samples the plant for a read or schedules the value for a write, and (3) adds the call's cost to
  the sim clock. Loop end = loop start plus every cost plus the compute time; the next loop starts at
  max(start + T, end), with T the SDK's own per-loop floor measured by FieldLab (Queen Bee's loop has no sleep, 5.1).
  The physics keeps its 2 ms step between calls.
- **The cost table (item 5).** `IoCostTable` reads the hub cost table that FieldLab measures once and stores in
  `data/fieldlab.json` (17): bulk read per hub, motor and servo writes, mode and PIDF changes, Pinpoint at 400 kHz, the
  S1 color read, the REV 2m status poll and range read, the hub IMU, voltage and current reads, Limelight calls,
  telemetry transmit, and GC. Until FieldLab fills it, the middle case of 5.7 is used and every run summary says
  "estimated costs".
- **Counting (item 4).** The sim IOs count Lynx commands by kind (bulk, write, I2C poll, slow write) with the robot's
  rules, and the MANUAL bulk cache is exact (a read with no clear that loop returns last loop's values), so
  `TxBudgetTest` (5.4, 18) holds the same counts in the sim and on the hub.
- **Four timing modes (item 3),** chosen per run and written into the run summary line:

| Mode | What it charges | Used for |
|---|---|---|
| IDEAL | Nothing: every call is free, the loop period is fixed | Logic unit tests |
| CHARGED | The cost table, call by call, plus a seeded GC-spike process at the rate and size FieldLab measured (so its loop periods can match the hub's) | **Default** for match regressions and Monte Carlo |
| TRACE | Costs replayed from a robot log's section times and transaction list | Reproducing a slow loop seen on the hub |
| STRESS | CHARGED with the GC spikes raised plus seeded spikes: a 30 ms GC pause, a 100 ms Limelight call stall, an I2C retry burst, an 8 ms `setMode` [est] | Fault runs (18 Faults row) and the `LOOP_OVERRUN` and `LONG_GAP` paths |

Every mode is seeded or fixed, so every mode repeats bit for bit for the same seed (`TimingModesTest`,
`SimStateHashTest`). `SimTiming` and `IoCostTable` produce the loop period; `LoopPeriodSampler` only checks it.

- **Measured loop periods.** `LoopPeriodSampler` checks CHARGED against FieldLab's loop-period histogram; a CHARGED
  run whose p50 or p95 is more than 20% [est] from the hub's measured numbers flags the cost table as stale
  (`LoopPeriodSamplerTest`, a hard test once `fieldlab.json` holds a histogram).
- **Electrical side (item 7).** The plants draw current through the shared `PowerModel` (5.7), so battery sag and the
  7 V brownout line act in the sim as they would on the robot.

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
| `config` (`Button`, `Controls`, `HardwareNames`, `ModuleWiring`, `Port`, `PortDocs`, `QueenBeeConstants`) | REPLACE and ADAPT | Generated `QbConfig` and `Ports` replace `HardwareNames`, `ModuleWiring`, `Port`, `PortDocs` (keep the `PortDocsTest` idea: fail on drift). `QueenBeeConstants` splits into `QbConfig` and `QbTuning` (fix the stale mass cap and pod offset). Only `Controls` becomes `Bindings` (`Button` stays); `ModuleWiring` becomes an `emit.py` rule check. |
| `hardware` (`AxonServo`, `Devices`, `Pads`) | ADAPT | Into `io/hardware` (Axon feedback map, cached writes) and `GamepadIO`. |
| `kinetic` (`KineticBridge`, `DashboardSetup`) | REPLACE | Direct `com.kinetic` calls; `DashboardSetup`'s `@OnCreateEventLoop` idea becomes `KineticSetup`. |
| `logic/auto` (`AutoActions`, `AutoRoute`, `IntakeSource`, `RouteCatalog`, `RoutePicker`, `RouteRunner`, `Step`, `StepKind`) | KEEP and ADAPT | `Step`, `StepKind`, `RouteCatalog` (as `RouteLibrary`) keep; `RoutePicker` into `AutoSelector`; `RouteRunner` into `TaskExecutor`; re-check every route for the shovel and the new start geometry. |
| `logic/control` (`EdgeButton`, `LedPattern`, `Mode`, `ModeSelector`, `SoftLimits`) | KEEP and REPLACE | `Mode` and `ModeSelector` are REPLACE (the modes change; `ModePicker` with a 1 s hold); `LedPattern` moves to `subsystems`; `EdgeButton` and `SoftLimits` move to `core` or `math`. |
| `logic/drive` (`AccelLimiter`, `GoToPose`, `MecanumMath`, `OdometryCorrection`) | KEEP | `AccelLimiter` into `AccelCaps` (0.328 g and 0.284 g); `GoToPose` into `DriveToPose`; `OdometryCorrection` ideas into `RangeLayer` and `PoseUncertainty`. |
| `logic/field` (`Alliance`, `ContactAnchors`, `FieldPoints`, `PoseDrift`, `WallRanging`) | KEEP and ADAPT | Into `game` and `localization`; `WallRanging` into `WallUpdate` with the 25 deg cone and +/-30 mm gate. |
| `logic/flower` (`FlowerTool`) | REPLACE | The swing-rake is retired; `ShovelMachine` replaces it. |
| `logic/game` (`BallType`, `MatchClock`) | KEEP | Into `game`. |
| `logic/geometry` (`Angles`, `Point2`, `Pose2`) | KEEP | Into `math`. |
| `logic/indexer` (`BallCounter`, `IndexerLogic`, `PassMeter`, `PurgeCheck`) | ADAPT | Into `BallQueue` and `IndexMachine` with S2 as the count authority; `GateCrank` is new. |
| `logic/intake`, `logic/lift` | KEEP and ADAPT | Into `IndexMachine` and `LiftMachine` (`VisorHeight` dropped: the visor retired with shovel v2). |
| `logic/sensing` (`ColorClassifier`, `HysteresisEdge`, `Median`) | KEEP | `HysteresisEdge` and `Median` into `math`; `ColorClassifier` into `subsystems/ColorClassifier`. |
| `logic/shooter` (`AimSolver`, `DipDetector`, `FireControl`, `FlywheelController`, `FlywheelSpeed`, `ShotSelector`, `ShotTable`) | REPLACE, keep pieces | Physics solver replaces `ShotTable` and `AimSolver` (a measured check table stays as a test fixture); `DipDetector` ideas move into `FireMachine` and `FireControl` into `shot/FireGate`; `FlywheelController` gives way to Kinetic FLYWHEEL control. |
| `logic/telemetry` (`ControlSheet`, `RobotSnapshot`, `SnapshotPublisher`, `TelemetrySink`, `Topics`) | ADAPT and REPLACE | `Topics` keeps its role; `ControlSheet` feeds the booklet; `RobotSnapshot` and `TelemetrySink` are REPLACE; publishing moves to `Publisher` and `DsScreen`. |
| `logic/turret` (`TurretController`, `TurretHoming`, `TurretStallWatch`, `TurretWrap`, `TurretZero`) | KEEP and ADAPT | `TurretZero` becomes offset-based with jump detection; `TurretHoming` becomes the post-START `TurretRehome` only, and `TurretStallWatch` folds into `TurretZero`; `TurretWrap` keeps the +/-190 deg unwrap; `TurretController` gives way to Kinetic TURRET control. |
| `logic/vision` (`LimelightGeometry`, `LimelightTracker`, `PoseHistory`, `TagBearingFix`, `TagMap`, `TagObservation`) | KEEP and ADAPT | Into `TagUpdate`, `OdomHistory`, and `TagMap` (tag poses per HIVE tilt state); camera offset a fixed 100 mm in code (decision 8b), the CAD's 95.0 mm shown only as a note. |
| `subsystems/*`, `robot/QueenBee` | REBUILD | On the IO pattern; `FlowerToolSubsystem` becomes `Shovel`. |
| `opmodes/*` | REBUILD | `QbTeleOp`, `QbAuto`, `QbRobotCheck`, `QbPortCheck` (kept, BUILD: the Device Tester watch reads only IMU, I2C distance, switch, and color sensors, 14). |
| Tests (195 in 25 classes) | KEEP the logic tests | Move with their classes; `FlowerToolTest`, `ShotTableTest`, and `LiftHomingTest` (homing in INIT) retire; `TurretHomingTest` becomes the post-START re-home test. |

## 21. Class list (one line each)

Top level
- `Robot`: builds subsystems from `Parts` and a `KineticPort`, runs `update()` in the section 5.1 order, owns `start()` (staggered enables, 7.2) and a non-blocking `stop()` (11.1).
- `RobotState`: the per-loop shared state (pose views, mechanism states, ball queue, match phase), filled in place.

config
- `generated/QbConfig`: CAD geometry, ratios, offsets, limits, and status marks (generated, `static final`).
- `generated/Ports`: device names and ports (generated).
- `generated/ClearanceMap`: allowed lift, turret, hood, and shovel cells (generated).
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
- `Angles`: wrap, unwrap, and difference helpers, and `circularMean` (never a plain average of angles).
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
- `I2cSchedule`: paced I2C slots so no two paced reads share a loop, plus the IMU burst read every loop while
  `TiltWatch` asks for it (5.5).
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
- `Indexer`: indexer roller, gate crank, and escapement outputs, S1 type, S2 edges.
- `Intake`: roller power; S3 reading.
- `Shovel`: the shovel v2 poses through `ShovelIO`, with feedback checks (poses [WAIT SHOVEL-SPEC-v2], 10.2).
- `WallSensors`: per-sensor medians, sample times, and blocked flags.
- `Vision`: Limelight frames with capture times; webcam ball detections.
- `Leds`: priority light signals (template pattern).

localization
- `FieldPoseEstimator`: the fusion interface (Queen Bee now, Kinetic's estimator later).
- `QbLocalizer`: odometry backbone, drives `KineticPoseEstimator` (INTEGRATE), owns the offset `T` (`LOCALIZATION.md` 16).
  Every estimator call passes the caller's time from the injected `Clock` (capture time for vision), never the
  estimator's own clock, so replay matches.
- `RangeLayer`: wall, contact, and IMU-heading corrections that move `T` (BUILD).
- `PoseUncertainty`: 3 x 3 covariance at the robot's current position, for trust, the gates, and the shot solver.
- `OdomHistory`: 1.5 s ring of odometry poses for capture-time lookups.
- `MechanismHistory`: rings of turret angle and lift height for capture-time camera poses.
- `TagUpdate`: turret-aware tag solve with the HIVE tag model and named gates.
- `WallUpdate`: 1-axis wall corrections with cone, square, and +/-30 mm gates.
- `ContactAnchors`: strong 1-axis updates on confirmed contacts.
- `RejectReason`: the named reasons for every rejected reading.
- `PoseViews`: the solver, Pedro (slewed), planner, and display poses.
- `TiltWatch`: the IMU tilt state (LEVEL, TILTED, `TILT_UNKNOWN`, failing closed) and the IMU burst requests
  (`LOCALIZATION.md` 6.5, championship L3).
- `RangeCheck`: the range cross-check between the tag solve and the Limelight's own range (`LOCALIZATION.md` 8.9,
  championship L13).
- `GyroGuard`: takes the Pinpoint gyro zero only when the pods and the hub IMU are still, checks the drift, re-zeros,
  and refuses after 3 drifting zeros (`LOCALIZATION.md` 6.6.1, added 2026-12-14).
- `PinpointSetup`: writes and reads back the Pinpoint settings, turns on CRC for firmware 3 or newer, and watches for
  a restart (6.6.2).
- `OdometryGuard`: refuses not-READY, CRC-failed, NaN, (0, 0, 0), and impossible readings before any consumer; the
  5-in-a-row and 6-of-20 fault rules (6.6.3).
- `StartAssert`, `HeadingGate`, `SpinWatchdog`: the START order, the heading check before the first path, and the
  turn-in-place watchdog (6.6.4 to 6.6.6).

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
- `ShotPolynomial` (planned, priority B, championship S13): the 6-term fallback when a surface fails to load (9.3).
- A practice-only input for the sensorized practice CELL (planned, priority B, championship S12;
  `SHOT-PHYSICS.md` 15), never in a match build.
- `ShotRecord`: one record per shot (prediction, conditions, outcome) for tuning.
- `ShotArc`: the 60-point predicted arc for `Shot/Arc3d`.

game
- `FieldGeometry`: field numbers from `FieldConfig` (HIVE axes, aim points, tag rows, FLOWERs, keep-outs): game-manual
  values, and [MEASURE] defaults until the team measures its field (`docs/FIELD-MEASURE.md`). FLOWER heights use
  `flower.basePlateTop` and `flower.ringUnderside` (manual 9.7 defaults, measured on a real FLOWER).
- `FieldFrames`: team, Pedro, Kinetic, and FTC frame conversions with one field size.
- `Alliance`, `BallType`: small enums.
- `MatchClock`: phases, chimes, and margins from the OpMode clock.
- `HiveModel`: up cell, aim point, fill estimate, tip detection, and fall window.
- `TagMap`: tag poses per HIVE tilt state (from FieldLab measurements).
- `FlowerModel`: one `FlowerColumn` per FLOWER (k POLLEN, the entered balls bottom to top with colors, freshness),
  which replaces the old full, emptied, or owned states (decision DEC-12).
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
- `TurretRehome`: after START, with the zero INVALID and nothing firing, turns the turret to the -200 deg hard stop
  (fast then slow with a trusted angle, slow without), recognizes the stop by Through Bore speed under clamped power,
  re-zeros there, backs off, and checks the tag residual (decision A5; 7.3).
- `JamWatch`: one per EH motor; encoder speed and the hub's over-current bit checked against each other (decision J1;
  7.2).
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
- `QbCommands`: the seven named commands (`AUTO-PLANNER.md` 13.2) registered with Kinetic as shared INIT-built
  instances.
- `AutoSelector`: the gamepad picker in INIT; the `PLACED`, `PLAN_STABLE`, and `BATTERY_REST` checks (7.1); degraded
  arming with an invalid turret zero; FLOWER-tail marks; the choice shown through `Kinetic.route`.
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
- `ForcedPark`: the endgame cue at 1:00 and the TeleOp forced park at the latest safe park start, overriding the
  driver (decision U2; 12; `AUTO-PLANNER.md` 12.3).

telemetry
- `Publisher`: rotating-slice Kinetic publishing, including `Kinetic.inputs`.
- `DsScreen`: Driver Station lines at 5 Hz with one reused `StringBuilder`.
- `ShotView`: shot topics, 2D track, landing circle, and the 3D arc array.
- `FieldDraw`: keep-outs, wall rays (until G10), and targets.

kinetic
- `KineticSetup`: app-start frame, extents, tunables, and controls registration.
- `gaps/*`: one thin adapter per open gap, each headed `KINETIC-GAP <id>: remove when <release>`.
- `gaps/BetaPrompts` (BUILD, request G42): the one stop-and-confirm class for every Queen Bee OpMode that moves
  hardware outside a match (14.1).
- `beta/BetaGuard`: the 0.6 clamp, `MATCH_LOCK` refusal, and time limit for the `QbBeta_*` OpModes and the KB runs in
  `QbShotCalibration`, on top of `BetaPrompts`.
- `beta/BetaLog`: beta run records for `kinetic-beta-results.md`.

logging
- `InputLog`: the preallocated record ring.
- `LogSchema`: field order and WPILOG entry metadata.
- `LogMetadata`: build, pin, config, surface, and route hashes.
- `LogWriterThread`: writes WPILOG to the SD card.

check
- `RobotCheckScript`: the steps parsed from `ROBOT-CHECK.md`.
- `RobotCheckRunner`: walks the steps on the Driver Station with clamped power.
- `PortCheck`: small device port check for what the Device Tester watch cannot read (the Pinpoint, analog lasers,
  Axon feedback, the Through Bore on a motor port).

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
- `FaultInjector`: faults, scripted or seeded.
- `SimTiming`, `IoCostTable`: lockstep charging of each IO call's measured cost and the four timing modes (19.1);
  they produce the loop period.
- `LoopPeriodSampler`: checks CHARGED's loop periods against FieldLab's histogram and flags a stale cost table (19.1).
- `MatchRunner`, `MonteCarlo`: one match with a WPILOG, or many seeds.
- `ReplayHarness`: replays a log through `Robot`, compares outputs, and stops at the first loop-index gap.

## 22. Build order (each milestone ends in passing tests)

All milestones before M9 run on the desktop (no Queen Bee app on the team hub). FieldLab work (M2) needs the user
present for any motion, and runs only if the user allows FieldLab on the StarterBot (decision 10).

**Release tags.** Each milestone that passes ends with an annotated git tag and short release notes (what works, what
is still [est] or [VERIFY], the Kinetic pin): `v0.0-m0` through `v0.9-m9`, then `v1.0.0` for the first event build.
Tags are made by the team, not by this design workflow.

**Order for the 4-week build (the user, 2026-12-13).** Queen Bee is to be built and driving within 4 weeks (about
2027-01-10), "but still go as far as possible with the advanced features and complex simulation/automated
functions". Bring-up-critical code comes first and is made solid before the rest: M0; M1's IO seam, `HardwareParts`,
and the input log; from M3, the Pinpoint and Pedro chain that a path needs; M5's superstructure, interlocks,
`JamWatch`, `TurretZero`, and TeleOp MANUAL; from M6, one Mode 2 route per start that LEAVEs and PARKs; and from M8,
Robot Check's static and on-blocks steps. That set is what M9's gates D0 to D6 need. Then, as far as time allows, in
this order: the desktop simulator (M1's sim parts, M2, and the match sim of 19), the Mode 1 planner (M7), the shot
physics (M4) with AIM_ASSIST, and auto-score (AUTO_SCORE). No milestone or test gate is dropped; only the order
inside them changes. The shovel's code waits for SHOVEL-SPEC-v2 (10.2), and hardware values stay [VERIFY] until the
CAD approval.

| # | Milestone | Done when these pass |
|---|---|---|
| M0 | Re-layout and pin: refresh the build from the template, sync `lib/qb-prerelease`, move the skeleton's kept logic and tests, `extract.py` and `emit.py`, generated `QbConfig` and `Ports`, CI with guards | Kept skeleton tests green in their new packages; `ArchitectureTest`; `KineticManifestTest`; `emit.py --check`; generated invariants; the guard job |
| M1 | IO seam and worlds: every IO with hardware, sim, and replay versions; `HardwareParts` compiles; `SimParts` with simple plants at 2 ms; `InputLog`, `TuningShadow`, `LoopTimer`, `TxCounter`, `PhaseGuard`; Pedro-on-JVM spike; the sim's true pose on `Field/Truth` (19) | Sim drives a square under Pedro (or the flagged sim follower); `ReplayParityTest` bit for bit; `InputsRoundTripTest`; `TxBudgetTest` for IDLE and driving; `ZeroAllocTest` in match mode; `UpdateOrderTest`; spike verdict recorded |
| M2 | FieldLab (can start during M1): app, benchmarks, field tests on the StarterBot | FieldLab unit tests; `data/fieldlab.json` filled (transaction costs, CPU factor, loop histogram, Limelight latency, HIVE tag poses per tilt state); `CpuBudgetTest` uses the measured factor; `SimTiming`'s CHARGED mode uses the measured cost table and `LoopPeriodSampler` the measured histogram (19.1) |
| M3 | Localization: `QbLocalizer` driving `KineticPoseEstimator` (SHADOW), `CameraChain`, `TagSolver`, `RangeLayer`, `PoseUncertainty`, `TagMap`, `PoseViews` | Unit tests for every gate and reason (Queen Bee's and the estimator's); `EstimatorWiringTest`; moving-camera geometry; HIVE tilt states; slew test; sim runs with Limelight dropouts, a blocked wall sensor, Pinpoint slip, and Pinpoint runtime loss with return stay within error bands; `ModeCompare` SHADOW vs APPLY |
| M4 | Shot: `BallSpec`, flight and launch models, `buildShotSurface`, solver, fire gate, camera-relative aim, `ShotArc` | Closed-form and drag tests; vector solve vs Newton cross-check within 1 cm; every fire reason; surface hash and MATCH_LOCK WARNING behavior; solver budget and operation counts; the team's measurement procedures written |
| M5 | Superstructure and TeleOp: sub-machines, `GateCrank`, interlocks, clearance map, `TurretZero` and re-home (`TurretRehome`), `JamWatch`, `DegradedModes`, EH-loss handling, `Bindings`, TeleOp modes, `ForcedPark`, `HealthReport` | Interlock and clearance fuzz tests; gate crank recovery tests; turret jump and re-home tests (`TurretRehomeTest`); `JamRedundancyTest`; `ForcedParkTest`; EH-loss sim test (no action on zeroed encoders); `BindingsTest`; a sim TeleOp match scores with `SimDriver`; `TxBudgetTest` for every superstructure state |
| M6 | Mode 2 and the command layer: `RouteLibrary` ported, `TaskExecutor`, `QbCommands`, `KineticToPedro`, `AutoSelector`, `Handoff`, `buildLegs` | `RouteValidator` and `RouteAnalysis` on every route, both alliances; every route LEAVEs and PARKs in the sim; converted path shape within 0.25 in [est]; APK-only route loading under MATCH_LOCK; `CommandTickAllocTest` (command tick allocation) |
| M7 | Mode 1: planner on the worker, `LegTable`, `PlannerFallback`, Monte Carlo | Planner determinism; replay with logged worker results; fallback test (late and thrown plans); stale-result test; Monte Carlo table: Mode 1 vs Mode 2 on mean and worst 10% |
| M8 | Kinetic views, Robot Check, booklet, beta hooks: Test Day `ROBOT-CHECK.md` and `PRE-MATCH.md`, `QbRobotCheck`, booklet generator, `robot3d.json` POIs, self-check adapter, `BetaPrompts` and `BetaGuard` (14.1) | Script-step match test; booklet golden files; `RobotPointsTest` (POI vs `QbConfig`); `BetaPromptsTest` and `BetaGuardTest`; `CompetitionParityTest`; whole-match sim regression on 20 seeds |
| M9 | Queen Bee bring-up on its own hub: Robot Check, mechanism tuning in Kinetic, Drive Tuning for Pedro, gate and shot calibration, hub benchmark, KB beta tests | Robot Check passes on the robot; `QbHubBenchmark` meets the section 5.7 gate targets (or the levers are in); `measured.json` replaces [est] values; first golden logs from the real robot replay bit for bit; KB results recorded |

## 23. Risks

| # | Risk | Handling |
|---|---|---|
| A1 | Hub transactions cost more than the middle case | FieldLab measures first; levers in 5.7 become required; the fire gate refuses after overruns |
| A2 | Pedro 3 will not run on the desktop JVM, or not without a hardware map | M1 spike; flagged sim follower; Pedro owns the motors with counted writes as a robot fallback |
| A3 | The AprilTags ride tipping HIVE cells | `TagMap` per tilt state measured in FieldLab; `TAG_ON_MOVING_CELL`; walls and contacts as independent anchors |
| A4 | Live Kinetic planning is slow on the hub, allocates a grid per call, or is not safe off the OpMode thread | Never on the OpMode thread while RUNNING; the worker (safe by Kinetic's G22 statement, re-checked by the two-thread test at each re-pin) only after FL-03's per-use deadline, with a ratcheted allocation allowance; the desktop leg library is the cache and fallback; G21 asks for grid reuse |
| A5 | Kinetic command trees or `Kinetic.inputs` allocate per loop | The pinned tick path allocates nothing (11.1, `CommandTickAllocTest`); 10 Hz adapters, rotating slices, practice-only budgets; no Queen Bee command core is kept as a fallback |
| A6 | Turret encoder shares `frontLeft`'s port | Offset zero, jump watch, arithmetic repair, raw counts in `Handoff`, post-START re-home on the -200 deg stop when nothing is firing (decision A5) |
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
| A16 | Values still open in CAD (pod offsets, lift limits, flywheel ratio, IMU orientation; not the Limelight offset, a fixed 100 mm constant by decision 8b, with the CAD's 95.0 mm lens value only a note) | Status marks in the JSON; PLACEHOLDER report; "CAD approved" builds refuse them |
| A17 | MIT license for ported StarterBot code without the team's OK | Ask the user first (section 24) |
| A21 | The user's email in commit metadata of the public repo (public since 2026-12-14) | The user's rule (G1, 2026-12-02, confirmed 2026-12-14): keep the Gmail author, no noreply switch, no history rewrite; CI `check_authors.py` only reports (3.1, 18; README 7) |
| A22 | A blocking call on the OpMode thread (EH probe, I2C timeout) leaves the CH outputs at their last command | `EH_PROBE_MAX_MS` cap and stop rule; per-device I2C back-off; turret taper and lift end power sized for `T_WORST` (7.2) |
| A23 | S2 fails quietly and the count is wrong (G407) | `S2Health`, `S2_FAULT` cap 3, FLOWER picks refused (7.2) |
| A24 | The FLOWER pull fails the shovel v2 bench test, the spec comes late, or a later ruling goes against it (the user settled G418 as legal, 2026-12-12) | `FLOWER_PULL_ENABLED` is on by default, but each pull waits for the bench gate; turning it off costs only the routes' FLOWER tails (10.4); the shovel code sits behind `ShovelIO` (10.2) |

## 24. Open decisions

For the user:
1. May ported StarterBot code be used under MIT in this repo, and published? **Resolved 2026-12-14 (the user's
   decision): yes; the ported route and control code stays, credited to the 38063 StarterBot repo in README and
   NOTICE.**
2. Hold-fire button for AUTO_SCORE: LS press hold or D-pad left hold?
3. TeleOp mode chosen in INIT with a 1 s hold, replacing the press toggles in `controls.json`?
4. Turret servos on one signal Y to save a write per loop (wiring plan change)?
5. (A5) **Resolved 2026-12-12 (the user's decision): re-home after START.** When the zero is lost and the arithmetic
   repair cannot fix it, `TurretRehome` (7.3) waits until no volley runs and no shot is pending, turns the turret
   slowly to the -200 deg hard stop (the CAD's zero stop; the cable chain is safe at either stop), recognizes the
   stop by Through Bore speed under clamped power, re-zeros from the stop's angle, backs off, and resumes; shots are
   refused and the LED is amber meanwhile. The arithmetic repair still comes first, and nothing moves in INIT.
   Replaces "off: no turret shots".
6. Gate crank: keep the 25-4 with timing and S2 re-phase, or a sensed servo (Axon with feedback) for the gate?
7. (A7) Limelight offset constant. **Resolved 2026-12-11 (the user's decision 8b): a fixed 100 mm code constant.** The
   CAD's 95.0 mm to the lens is shown only as a note. The mount calibration (`LOCALIZATION.md` 8.9) fits the other
   mount values and checks the 100 mm; if it disagrees, it warns, and the constant changes only if the user says so.
8. AUTO uses the TeleOp acceleration caps (0.328 g and 0.284 g) by default, on Pedro's output and in the leg times.
   Should they be relaxed in AUTO? Default: no.
9. With no Pinpoint, should AUTO run a timed LEAVE?
10. FieldLab on the StarterBot hub between events, with its own hardware configuration, and the `shared/bench` math
    kernels counted as robot-agnostic?
11. (P1, from `PORT-MAP.md` 16) LT as the nearest-element assist (FLOWER pull, GARDEN corner, LOADING ZONE catch)
    instead of FLOWER only? Default until answered: FLOWER only. `PORT-MAP.md` 16 lists P2 to P9 as well.
12. The preset hand shot (D-pad up hold in AUTO_SCORE and AIM_ASSIST; RT in MANUAL, `PORT-MAP.md` 6.2) follows the
    user's rule: **no fix, no shot** (`NO_RECENT_FIX` applies to it too, `SHOT-PHYSICS.md` 12.3). Question: should the
    hand shot ever be exempt (with a "no fix" Driver Station warning)? Default: no. The related question for the
    scoring fallback ladder (README A27): may any level of `PORT-MAP.md` 6.2.2 (championship D7) shoot without a
    recent fix? Default: no; every level keeps `NO_RECENT_FIX`.
13. In `MATCH_LOCK` builds, match OpModes turn on Kinetic competition mode themselves in `init()`, `QbAuto.stop()` never
    clears it, and the event checklist requires the Driver Station flag file (section 14). Default: yes.
14. If FL-01 shows the front REV 2m cannot be read without blocking, swap it for an analog laser (a hardware change)?
15. (G1) Commit author email. **Resolved 2026-12-02 (the user's decision): keep the Gmail author; do not switch to a
    noreply address.** Confirmed 2026-12-14 for the public repo, with no history rewrite; `check_authors.py` only
    reports (3.1, README 7).
16. (L1) Wall gate: keep +/-30 mm with no escape (the user's rule; the escape is built but off)? Default: keep it.
17. (L3) Keep Queen Bee's own fusion (`QbFusion`) instead of `KineticPoseEstimator`? Default: no (the final
    `ROADMAP.md` says INTEGRATE; keeping it would override that verdict).
18. (S4) Allow hood 80 deg against the hard stop for the FLOWER lob only (a deliberate exception to the 79 deg soft
    limit)? Default: yes; the lob is on since 2026-12-12 (`SHOT-PHYSICS.md` 7.5), so the exception is live once the
    lob bench gate passes.
19. (F1) **Resolved 2026-12-12 (the user's decision): the FLOWER pull is legal, and `FLOWER_PULL_ENABLED` defaults
    true**, with the engineering gates of 10.4 (the shovel bench test before the first match use). Replaces "off until
    the G418 Q&A answer and the shovel bench test both pass".
20. (U1) A proposed exception to "holds, not toggles": the TeleOp FLOWER pull finishes its drain after LT is released
    (`AUTO-PLANNER.md` 17.2). Default until answered: strict hold.
21. (D11) **Resolved 2026-12-12: on.** The user approved the gamepad 2 target picker with both exceptions (new jobs
    on free gamepad 2 controls beyond `PORT-MAP.md` 6.1, and the select press as a second exception to "holds, not
    toggles"); `PORT-MAP.md` 6.2.6. Step controls (user, 2026-12-12): LB = previous, RB = next on gamepad 2; intake and indexer
    controls (RB, Y, A, X) moved to gamepad 1 only.
22. (`SHOT-PHYSICS.md` 22 open item 6; README K4) May the flywheel alone run above `BetaGuard`'s 0.6 clamp in a KB test
    (KB-58, KB-59), firing only into a net or a CELL with the path clear? Default: no, so those shots stay inside
    about 120 in (14.1).
23. (J1) **Resolved 2026-12-12 (the user's decision): "use jams and encoders for redundancy checks".** `JamWatch`
    (7.2) uses both the hub's over-current bit (free in the bulk data [VERIFY at SDK 12.0, FL-01]; otherwise read only
    for a motor already suspect) and encoder speed: both = jam; one alone = suspect, logged, with a disagreement count
    and an alert after 3. Matches still never read motor current (5.3). Replaces "encoder speed only".
24. (CG2) Lift soft limits: 2 to 148 mm or 0 to 146 mm? Default: 2 to 148 mm (both ends stay off the hard stops).
25. (CG3) `measured.json` names who measured by initials or team role only? Default: yes (the team has minors, and
    the repo is public).
26. (CG4) May the CAD workflow write `cad/out/code_export.json`? Default: yes (it removes most hand-copied values and
    gives the real clearance map).
27. (CG5) Only the user sets `cad_approved`; should it also name the CAD stage? Default: yes, name the stage (a later
    CAD change then visibly needs a new OK).
28. (DOCK) Should the shovel's docking stop center on the FLOWER (a CAD choice)? Default: yes, if it fits (then the
    dock fixes both axes of the position, not one; `LOCALIZATION.md` 20.1 item 2). [WAIT SHOVEL-SPEC-v2: the v2
    shovel sets the dock stop.]
29. (CH) A safe way to test a Control Hub reset on blocks (`TEST-PLAN.md` 11.1 gate D4)? Default: the bench log's
    scripted reset; cycling servo power only with the user there; no live power cut without the user.
30. (TGT) Shot and AUTO pass marks (80% still, 70% moving, and so on) are estimates. Set the user's own once real hit
    rates exist? Default: use the estimates until then.
31. (U2) **Resolved 2026-12-12 (the user's decision): an endgame cue with the LEDs at 1:00, then a forced park that
    overrides the driver's controls** to make sure of the PARK points (12; `AUTO-PLANNER.md` 12.3 and 17.3;
    `PORT-MAP.md` 6.6). Replaces "cue the driver only".
32. (R1) **Resolved 2026-12-12 (the user's decision):** Queen Bee's robot model file is committed, and so published in
    the public repo, only once the CAD is approved and the design is frozen (`TEST-PLAN.md` 7.3 and 10.2;
    `KINETIC-PLAN.md` 21; `CONFIG-GEN.md` 6.3). Until then it stays on the laptop. Replaces "yes, if it holds no
    field CAD".
33. (U2a, new, from decision U2) The forced park has one deliberate way out: gamepad 2 View held 1 s cancels it for
    the rest of the match (logged; the PARK NOW cue stays), for a wrong pose or a field fault the code cannot see.
    Keep it? Default: yes (`PORT-MAP.md` 6.2).
34. (Lob, QA-02) **Resolved 2026-12-12 (the user's decision): "Yes, turn on lob".** `FLOWER_LOB_ENABLED` defaults
    true, with the gates of 9.5 and 10.4. Replaces "false until the Q&A answers".
35. (DEC-12) **Resolved 2026-12-13 (the user's decision): the risk-aware endgame FLOWER policy.**
    The risk-aware endgame FLOWER planner is the logic behind `EndgameAdvisor` and FLOWER_NECTAR (`AUTO-PLANNER.md`
    17.4); the max-points and time-first policies are not chosen. The endgame FLOWER planner is kept off the public
    repo. Still open from it: QA-05 (until it is answered, the full last-60 s pull ban stays) and the planner's Q4 and
    Q7.
36. (Shovel v2) **Decided 2026-12-13:** a full-robot-width shovel on front-corner pivots, FLOWER only, never a floor
    scoop (10.2). Open until `SHOVEL-SPEC-v2.md` exists: every shovel value, the dock stop (item 28), and the visor (since retired with shovel v2).
37. (Timeline) **Decided 2026-12-13:** built and driving within 4 weeks, as far as possible on the advanced features;
    bring-up-critical code first (22).
38. (R-SPIN-1, new 2026-12-14) In AUTO, when the Pinpoint heading and a healthy hub IMU disagree (or the spin
    watchdog trips), should the robot hold with zero drive power for the rest of AUTO, or continue on the IMU heading?
    Default: **hold** (`LOCALIZATION.md` 6.6.6): a spin turned into a stop costs one AUTO, while following an IMU
    that may itself be the faulty source can cost a foul. TeleOp keeps the IMU heading mode either way.
39. (L2, amended 2026-12-14) The Pinpoint reset now waits for the first still second after the INIT confirm, and
    the gyro re-zeros before START whenever the robot was moved or drifts; a robot that is never still does not arm
    (`LOCALIZATION.md` 6.6.1). Default: yes.

For the Kinetic session, answered by the final files (2026-12-11): the copy command and public copy
(`INTEGRATION.md` 2.3 and 2.4), live planning on the robot (3(c)), competition mode (3(g)), and which gaps get a
release (`ROADMAP.md` 4; `KINETIC-PLAN.md` 0.1). Still open, filed in `kinetic-requests.md`:

1. Thread safety of the planning classes (G22): answered by Kinetic's G22 statement (`REQUESTS.md`,
   2026-12-12; 5.2). Can a grid be reused (G21)? PROPOSE (1.10.0 or 2.x).
2. What does `Kinetic.inputs` cost per group on a hub (KB-45), and what does `KineticMechanismControl.update`'s
   allocation (about 200 bytes per call, `INTEGRATION.md` 1.3) cost in GC on a hub (`INTEGRATION.md` 4.2 item 4)?
   The allocation questions for command trees and `Kinetic.inputs` are answered from the pinned source: the tick path
   and an unchanged inputs object allocate nothing (6.1, 11.1).
3. Tunable changes applied at a loop boundary with a sequence number (G23; the pinned `addTunableListener` only
   bumps a counter, 13) and a config hash on saved tuning, for input-level replay (G23 and G24: PROPOSE, 2.x). G25 is
   BUILD: Kinetic says the 1.10.0 settings snapshot does not cover it.
4. The second-pass requests G38 to G42 (14): a pose with its uncertainty, run-time tag layouts, the absorbed
   correction, several named control maps for one OpMode, and a test guard for a team's own OpModes.

## 25. Changes merged from the detail specs (the merge ledger, 2026-12-11)

This file is the single plan to build from. The "changes needed in ARCHITECTURE.md" items the detail specs listed up
to each pass are recorded here with their verdicts (25.1 to 25.8 for the first passes, 25.9 for the second
reconciliation pass); a spec may add new items after a pass, so a spec's own list, not this ledger, says what is
still open. Verdicts (25.9 also uses DEFERRED: kept for later, with the priority and reason):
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
| 8 `Kinetic.inputs` cost | BY REFERENCE (KB-45, the old QB-BT-01; 6.1) |
| 9 command timeouts | BY REFERENCE (11.1) |
| 10 G402 footprint | BY REFERENCE (10.4) |
| 11 Kinetic tests | BY REFERENCE (18) |
| 12 POI test | BY REFERENCE (22 M8) |
| 13 request ids | REPLACED earlier (G1 to G32, K1 to K8; G33 to G37 added in 25.8) |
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
| 5 wall sensor numbers and reasons | APPLIED (8.1: 10 deg, the clean range from the wall top, +/-30 mm with no escape by default) |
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
| 7 wall top and rail | APPLIED (8.1 uses `field.wallTop` [MEASURE], a 12 in planning value) |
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
| 6 Limelight offset | APPLIED with the user's 100 mm as the code constant and the CAD's 95.0 mm shown as a conflict (13, 24 item 7); since superseded by decision 8b: the 100 mm is fixed and the 95.0 mm is only a note |
| 7 flywheel ratio | BY REFERENCE (13) |
| 8 clearance-map grid | BY REFERENCE (10.5) |
| 9 frames and tracking point | BY REFERENCE (12) |
| 10 config CI job | APPLIED (18) |
| 11 port names | BY REFERENCE (6.2) |
| 12 Kinetic map rows | BY REFERENCE (14) |

### 25.8 Reconciliation with the final Kinetic files, the one-person testing spec, the research, and the field values (2026-12-12)

Inputs: `INTEGRATION.md`, `ROADMAP.md`, and `BETA-TESTS.md` (all STATUS: FINAL, pin `lib/qb-prerelease` 7128e3c, tree
7eaa9c5), `SOLO-TESTING-SPEC.md`, `SIMULATORS.md` 11 and 12, `CHAMPIONSHIP-CODE.md` 9 and 10, the field
measurements of that date (since replaced by game-manual values, decision 2026-12-14), and `MANUAL-TU13.md` (TU13
changes no rule).

| Item | Verdict |
|---|---|
| [VERIFY against INTEGRATION.md, ROADMAP.md, BETA-TESTS.md] marks | APPLIED: none is left. The last ones resolved here: the `Kinetic.inputs` tag (Appendix A; `ROADMAP.md` 3 and the 4 key), the desktop JVM for `com.kinetic` (Appendix A; `ROADMAP.md` 3 Simulator row), and the `Kinetic.inputs` cost (Appendix A; [MEASURE in KB-45]) |
| Field [VERIFY] marks | APPLIED, then superseded 2026-12-14: field size, wall top, rails, frames, FLOWER axes, and tag ids by CELL now come from `data/field.json` (game-manual values, Competition Manual TU13 9.2 to 9.9; [MEASURE] items in `docs/FIELD-MEASURE.md`) (8.1, 12). Kept on purpose: the tag order inside each 4-tag plate [VERIFY] and the shovel's DRAIN tilt (bench) |
| Tags against `ROADMAP.md` 4 | APPLIED (0, 14): every row checked; "Read, decide, write" is now BUILD (request G16 is a template request), the FieldLab and sim headings (17, 19) now carry the item 17 and item 14 verdicts word for word, and the pose estimator row cites `ROADMAP.md` 3 and 4 item 11 |
| Contradiction: the capped `dt` passed to Kinetic's controllers | FIXED (5.1, 14, 16.1): Kinetic gets the measured `dt`; the pinned control caps its own step at 0.1 s and needs the true `dt` for its velocity estimate and battery filter (`KINETIC-PLAN.md` 0.1 G33) |
| Contradiction: KB tests grouped by number in 14.1 | FIXED: Kinetic-page tests and Queen Bee-code tests are named by example; KB-55 and KB-56 need Queen Bee's code; rule 5 covers the motion clicks of both |
| Contradiction: `.kauto` "waits" for G3 and G13 | FIXED (Appendix A): both are BUILD, so `.kauto` routes are not planned |
| Contradiction: the public sim host "ships" in 1.10.0 | FIXED (19): it is a planned example class and recipe, not a supported API; G1 stays open |
| Missing 19.1 and a broken 10.2 table | FIXED: 19.1 written; the `LiftMachine` row moved back into the table |
| One-person testing (`SOLO-TESTING-SPEC.md`) | APPLIED (0, 12, 14, 14.1, 16.1), wording REPLACED by 25.9 (`BetaPrompts` is BUILD, request G42): Phase C is WAIT (SOLO Phase C re-cut); procedures name KB ids, not page steps; the no-encoder drive limit of Phase A's watchdog is written down; the spec's real-robot checks are in 14.1 |
| `CHAMPIONSHIP-CODE.md` 9.3 A1 to A8 | APPLIED: A1 (5.1, 7.2, 18), A2 (7.2, 7.3, 10.4, 18), A3 (9.4), A4 (10.2, priority B), A5 (7.2, 10.2), A6 (4, 15, 18, 21), A7 (11.1, 15), A8 (11.1) |
| `CHAMPIONSHIP-CODE.md` 9.3 A9 and 9.4 D1, D4, D6, D10 | APPLIED: A9 (18, priority B), D1 and D4 (12), D6 and D10 (12, priority B; D10 only for press actions, because holds already keep a request alive) |
| `SIMULATORS.md` 11.4 timing items 1 to 7 | APPLIED: item 1 (15 `WallClockScanTest`), items 2 and 3 (19.1), item 4 (5.4, 19.1), item 5 (17, 19.1), item 6 (5.7), item 7 (5.7, 19.1) |
| `SIMULATORS.md` 11.1, 11.2, 11.3, 11.5 | APPLIED: 11.1 (19 plants, run summary line, auto timeline), 11.2 (19 Flight), 11.3 (16.1 rules), 11.5 (8.1 testing; `LOCALIZATION.md` 18 owns the detail) |
| New gaps G33 to G37 | APPLIED (14 rows and the gap count) |

### 25.9 Second reconciliation pass (2026-12-12): the open lists of every spec

Inputs: the "open" and "changes needed" lists each detail spec added in its 2026-12-12 pass, the championship
takeaways the main session placed, and this pass's decisions. Each spec's list is marked done in that spec, with a
pointer here.

| Item | Verdict |
|---|---|
| Stop and confirm buttons (all specs) | APPLIED (14.1, `PORT-MAP.md` 6.5): one button rule. A confirms in INIT; X, B, and BACK always stop; any other button stops unless it is in the OpMode's declared exempt set (A always in it, never X, B, or BACK); LB+RB together means nothing. Robot Check's X repeat moves to D-pad left, Gate Tuning's X reverse to LB, and `QbShotCalibration` follows `SHOT-PHYSICS.md` 15's labels |
| Who uses `BetaPrompts`, and its tag | APPLIED (0, 14, 14.1, 21): BUILD, request G42, headed `KINETIC-GAP G42`; every Queen Bee OpMode that moves hardware outside a match; FieldLab compiles the same source. Phase C's guards stay WAIT (SOLO Phase C re-cut) for Kinetic's own OpModes only, covered by the `LIBRARY-OPMODE-SAFETY` checklist. REPLACES the 25.8 "Phase C is WAIT with `BetaPrompts`" wording |
| Which KB tests `BetaGuard` wraps | APPLIED (14.1): three homes (Kinetic's OpModes with no clamp; `QbShotCalibration` for KB-53's shot part, KB-58, KB-59; `QbBeta_*` for the rest); the 120 in clamp limit is open item 6 (24 item 22) |
| `SHOT-PHYSICS.md` 23 items 16 to 22 | APPLIED: 16 (14.1, with this pass's button rule in place of "only X, B, BACK stop"), 17 (9.4), 18 (9.3), 19 (19 Flight), 20 (16.1 step 9), 21 (21); 22 is filed in `kinetic-requests.md` as use cases on G2 and G20 |
| `LOCALIZATION.md` 20.5 items 1 to 7 | APPLIED: 1 (5.4, 5.5, 5.7 with the burst counted), 2 (8.1), 3 (21; the 4 tree), 4 (7.2), 5 (`KINETIC-PLAN.md` 27.5 and 27.6), 6 (requests G38 to G40; L-R6 folded into G34), 7 (`TEST-PLAN.md` 6.13) |
| `AUTO-PLANNER.md` 24 items 14 and 15 | APPLIED: 14 (10.2 DRAIN row, `DRAIN_TILT_MAX_DEG`), 15 (6.2 `WebcamIO` row) |
| `KINETIC-PLAN.md` 30 items 16 to 23 | APPLIED: 16 (14, requests G1 to G42 and the triage line), 17 (12 heading-gain caution), 18 (11.1 and 21, the seven names), 19 (`AUTO-PLANNER.md` 13.2 pseudocode), 20 (19, `Field/Truth` and mark kinds), 21 (`KINETIC-PLAN.md` 27.6: the color tuner is WAIT 1.9.0, an extra), 22 (`LOCALIZATION.md` 7.4, done there), 23 (13, no Queen Bee flywheel tuning OpMode) |
| `CONFIG-GEN.md` 17 items 13 to 18 | APPLIED: 13 (14, envelope data INTEGRATE and the app check WAIT 1.10.0), 14 (13 POIs), 15 (13 tunable facts), 16 (13 flywheel tuning), 17 (12 `ftc` S/2 and `rotate180`; `LOCALIZATION.md` now reads the rail inset from `FieldConfig`), 18 (already in 13 and 24 item 7) |
| `PORT-MAP.md` C14 to C18 | APPLIED: C14 (20), C15 (16 step 1.3; 7.1 `BATTERY_REST`), C16 (16, priority C), C17 (16, 14.1); C18 is outside the design folder and stays with the main session |
| `TEST-PLAN.md` reconciler items (test names, timing, truth topic, beta lists) | APPLIED: `CommandTickAllocTest`, `RobotPointsTest`, `FaultRangeTest`, `ConsistencyGateTest`, `CollisionPlantTest`, `AutoTimelineTest`, `TimingModesTest`, `LoopPeriodSamplerTest`, `BetaPromptsTest`, `BetaResultsFormatTest`, `IvyWrapperEndTest` (18); `ArchitectureTest.bannedCalls` is `WallClockScanTest`; CHARGED carries GC spikes and every seeded mode repeats bit for bit (19.1); `Field/Truth` (19); the WPILOG open check is `WpilogKineticOpenCheck` with `WpilogRoundTripTest` (19, `KINETIC-PLAN.md` 22) |
| Topic names | APPLIED (8.2, 12): `Field/Robot` fused, `Field/Odometry` raw through `Kinetic.odometry`, `Field/Pedro` and `Field/Path` from the three-argument Pedro adapter, `Field/Fused` from the estimator (`ftc` frame drawn with S/2), `Field/Truth` in the sim only |
| Fix age | APPLIED (7.2, 9.4): one constant `FIX_MAX_AGE_S` (1.5 s [TUNE], in `QbTuning`, owned by `SHOT-PHYSICS.md` 12.4); `qFix` falls from 0.5 s; `FIX_RECENT_S` is dropped |
| Scoring fallback ladder (championship D7) | APPLIED (12; `PORT-MAP.md` 6.2.2 owns it; `AUTO-PLANNER.md` 17.1 points there): `NO_RECENT_FIX` on every level, user decision 13; the question whether any level may override it is README A27 (24 item 12) |
| Moving shots (championship S5) | APPLIED (`SHOT-PHYSICS.md` 10.1): S5 covers Mode 2 lane and table shots only; the hand shot and MANUAL stay still-only |
| KB-55 and Kinetic's own auto runner | APPLIED (11.1, 14, 14.1): `KineticAuto.configure`, `start`, and `pathfindTo` only in `opmodes/beta/QbBeta_55_*`; `AutoSelector` never calls `KineticAuto.load` |
| Championship A10 | APPLIED, priority B (10.2, release confirmed) |
| Championship O1 | DEFERRED, priority B: Kinetic's TURRET `kS` is a sign term, so a Queen Bee friction model waits for KB-50's data (`PORT-MAP.md` 17) |
| Championship O2 | APPLIED (13): Kinetic's flywheel tools, gains in `QbTuning`, settle test in G32 |
| Championship O3 | APPLIED (7.1 `PLACED`, `PLAN_STABLE`, `BATTERY_REST`; 16 step 1.3); mirrored in `AUTO-PLANNER.md` 13.4 |
| Championship O4 | DEFERRED, priority C (16, post-match review page) |
| Championship O5 | APPLIED, priority B (10.5) |
| Championship O6 | DEFERRED, priority C (16; `PORT-MAP.md` 11.2 and `LOCALIZATION.md` 8.6 notes) |
| Championship D2 | APPLIED, priority A (12): `AccelCaps` is the robot-frame box of `PORT-MAP.md` 8.1 with the user's caps as the ceiling |
| Championship D3 | APPLIED (12, by reference to `PORT-MAP.md` 8.2 and 8.5) |
| Championship D7 | APPLIED (12, by reference to `PORT-MAP.md` 6.2.2), with `NO_RECENT_FIX` kept |
| Championship D8 | APPLIED (12, by reference to `PORT-MAP.md` 6.7) |
| Championship D11 | APPLIED, on by user decision 2026-12-12 (`PORT-MAP.md` 6.2.6, `AUTO-PLANNER.md` 17.1; 24 item 21) |
| Championship D12 | APPLIED, priority B (`PORT-MAP.md` 8.3 and 8.5; `AUTO-PLANNER.md` 10.2) |
| Championship P11 | APPLIED, priority B (`AUTO-PLANNER.md` 9 and 10.2) |
| Championship L14 | DEFERRED, priority C (`LOCALIZATION.md` 8.4 note) |
| New requests | APPLIED (14, 24): G38 pose uncertainty (was L-R1), G39 run-time tag layouts (L-R4), G40 absorbed-correction read (L-R5), G41 several named control maps for one OpMode, G42 a test guard for a team's own OpModes; L-R6 folded into G34 |
| Repo visibility (private 2026-12-12, public since 2026-12-14) | APPLIED (23 A21, 24 items 1 and 15): `check_authors.py` stays a report; the user kept the author email (2026-12-14) |

### 25.10 Kinetic's answers to the requests (`REQUESTS.md`, FINAL, 2026-12-12)

Input: Kinetic's reply file `REQUESTS.md` (STATUS: FINAL, 2026-12-12), read in full, "Act now" first. The verdict for
every request id, its target release, and what Queen Bee does meanwhile are in `kinetic-requests.md`, "Kinetic's
answers"; `KINETIC-PLAN.md` 0.5 has the detail and the updated tag rows of 0.1.

| Item (Kinetic's verdict) | Verdict here |
|---|---|
| B1 and G13 (B1 BUG-CONFIRMED, fix 1.10.0 on item/tpl; G13 picker PROPOSE) | APPLIED (11.1, 14, 14.1): match AUTO is untouched (`AutoSelector`, BUILD). **Conflict resolved:** Kinetic's workaround (a picker in the team's own OpMode calling `KineticAuto.load` and `setAlliance`) and this design's rule that `KineticAuto` is used only in beta OpModes agree once the picker lives in KB-55's INIT-only B1 step `QbBeta_55_B1Check` and `AutoSelector` drops its one `KineticAuto.setAlliance` call (it showed nothing with no auto loaded, and its static alliance would have masked the app's chooser in a later KB-55 run). Every `KineticAuto` call now lives in `opmodes/beta/QbBeta_55_*`. At the 1.10.0 pin, `Options.defaultAuto` and `defaultAlliance` come from `QbTuning` and the picker goes |
| G22 and K3 (statement usable now; docs PROPOSE 1.10.0) | APPLIED (5.2): the planning classes run on the worker on Kinetic's statement; `KineticCollision` joins them; the two-thread test is a re-pin check, not a gate; `KineticAuto`, the controllers, and `KineticAutoPlan` stay on the OpMode thread |
| B6 (BUG-CONFIRMED, docs) | APPLIED (5.2): listeners run on a Kinetic server thread, never the OpMode thread; `TuningShadow` is unchanged |
| G25 (correction: the 1.10.0 settings snapshot does not cover it) | APPLIED: WAIT 1.10.0 becomes BUILD (`TuningShadow` count; Robot Check reads the Competition Mode OpMode's list) |
| G26 (Phase C PLANNED on train-solo, D6 and D7; power cap PROPOSE) | APPLIED (0, 14, 14.1): still WAIT (SOLO Phase C re-cut) for Kinetic's OpModes; `BetaGuard`'s 0.6 clamp stays; the checklist names a small power for the Device Tester's uncapped raw `power` command |
| G42 (PROPOSE a public `KineticTestGuard`; TEAM-BUILDS until then) | APPLIED (0, 14, 14.1): `BetaPrompts` is a thin adapter with exactly the proposed signature, removed when a pin carries the class |
| G36 and K2 (FIXED on `main` 71740f7, ships 1.9.0) | APPLIED (12, `KINETIC-PLAN.md` 12): the hand check against Pedro's own tuner stays until the app in use is built from 71740f7 or later |
| B4 (BUG-CONFIRMED) | APPLIED (`KINETIC-PLAN.md` 19): Kinetic's TU11 citations are stale; R704 and R904 are checked against TU13 |
| B5 and G28 (BUG-CONFIRMED, next library lane) | No change: Queen Bee never calls `Kinetic.pose` |
| B7 (FIXED in `BETA-TESTS.md`) | APPLIED (14.1): KB-11 and KB-48 motion steps on blocks with the user present, skipped on a bare hub |
| G17, G31 (TEAM-BUILDS) | No change: Queen Bee ticks its own trees; `PartnerKeepOut` is Kinetic's recipe |
| G34 (duplicates ANSWERED) | APPLIED (14): the estimator's OUT_OF_ORDER refusal is INTEGRATE (Queen Bee passes the real capture time); Queen Bee's earlier `DUPLICATE` gate, d² gate, and heading gate stay |
| G35 (PROPOSE; display possible now) | APPLIED (14): `Field/PathRef` as the Field widget's compare topic and `Path/Error` with the `poseError` role, practice only; along-track and cross-track numbers stay BUILD |
| G39 (drawing PLANNED 1.9.0) | APPLIED (14): the drawing is WAIT 1.9.0; `TagMap` stays BUILD |
| K6, K8 (ANSWERED) | APPLIED (17; `KINETIC-PLAN.md` 12): FieldLab's restore keeps file times and never hand-writes `tunables.json` or `server.json` |
| K1, B2, G29 (keep the pin) | No change: 7128e3c, tree 7eaa9c5 |

### 25.11 User decisions of 2026-12-12 (U2, A5, J1, S3, R1)

| Decision (README id) | Applied |
|---|---|
| U2: endgame cue with the LEDs, then a forced park that overrides the driver | 10.1, 12, 21 (`ForcedPark`), 22 M5, 24 items 31 and 33; `AUTO-PLANNER.md` 1, 3.2, 12.3, 17, 21, 23; `PORT-MAP.md` 3.5, 5 (F3), 6.2, 6.2.7, 6.6, 6.7, 6.8, 8.3, 16; `TEST-PLAN.md` |
| A5: re-home the turret on a hard stop once not shooting | 6.5, 7.2, 7.3, 10.4, 21, 22 M5, 23 A6, 24 item 5; `AUTO-PLANNER.md` 8.6, 11, 21; `PORT-MAP.md` 4, 6.6, 6.7; `LOCALIZATION.md` 8.9; `CONFIG-GEN.md` 10.3; `TEST-PLAN.md` |
| J1: jams by over-current bit and encoder speed, each checking the other | 5.3, 5.7, 7.2 (`JamWatch`), 21, 22 M5, 24 item 23, appendix A; `KINETIC-PLAN.md` 11.1 intake row; `TEST-PLAN.md` 3.4, 4.10, 6.7 |
| R1: robot model file committed and published only once the CAD is approved and the design frozen | 14 robot 3D row, 24 item 32; `KINETIC-PLAN.md` 21; `CONFIG-GEN.md` 6.3; `TEST-PLAN.md` 7.3, 10.2, 13 |
| S3: the 18T roller pulley with a 47T belt 2 (both calculated, one decided) | `SHOT-PHYSICS.md` 2 (G), 3 (top roller), 5.8, 17.5, 22 (S4, open item 3); `CONFIG-GEN.md` 5.5.4 (`shooter.rollerPerMain`) and invariant I4 (11.1); `TEST-PLAN.md` 4.8 (`LaunchModelTest`); `tools/s3_pulley.py` |

### 25.12 User decisions of 2026-12-12 and 2026-12-13 (FLOWER pull, lob, DEC-12, shovel v2, timeline)

| Decision (README id) | Applied |
|---|---|
| F1 / QA-01: the FLOWER pull is legal and on by default (2026-12-12) | 10.4, 23 A24, 24 item 19; `AUTO-PLANNER.md` 6.4, 8.1, 13.4, 15.1, 17.2, 19; `PORT-MAP.md` 7, 16; `TEST-PLAN.md` |
| QA-02: the lob is on by default (2026-12-12) | 9.5, 10.4, 24 items 18 and 34; `AUTO-PLANNER.md` 1, 6.1, 12.3, 17.4, 19; `SHOT-PHYSICS.md` 7.5, 22 |
| DEC-12: the risk-aware endgame FLOWER policy (2026-12-13) | 9.5, 24 item 35; `AUTO-PLANNER.md` 17.4 (the endgame FLOWER planner is kept off the public repo) |
| Shovel v2: full width, corner pivots, FLOWER only (2026-12-13) | header, 6.2 (`ShovelIO`), 10.1, 10.2, 21, 23 A24, 24 items 28 and 36; `AUTO-PLANNER.md` 6.4; `PORT-MAP.md` 3.6, 4, 6.2, 6.5, 7, 8.2, 11, 16; `CONFIG-GEN.md` 5.5.9, 5.6, 9.6, 9.7, 10.2, 10.3, 12; `TEST-PLAN.md` |
| Timeline: built and driving within 4 weeks (2026-12-13) | 22; README 4 |

`CHANGES-2026-12-13.md` lists every edit of that pass.

### 25.13 Auto-spin reliability pass (2026-12-14)

Source: `research/auto-spin/AUTO-SPIN.md` (Queen Bee project folder, verified 2026-12-14): the 38063 StarterBot's
AUTO sometimes turns in place; ranked causes C1 (gyro zero while moving), C2 (Pinpoint restart), C3 (failed reads used
as a pose), C5 (NaN drive power). Queen Bee shares the hardware, so the protocol is designed in now and built from M0
to M3. Verdict for every item: APPLIED.

| Item | Applied |
|---|---|
| Gyro zero only when still; drift check; refuse; `GYRO` arming check | 7.1, 11.1, 21, 24 item 39; `LOCALIZATION.md` 6.1, 6.6.1; `AUTO-PLANNER.md` 13.4; `PORT-MAP.md` 5 (F2, F20), 6.4 |
| Settings read-back, CRC, restart watch | 7.2, 21; `LOCALIZATION.md` 6.6.2, 6.6.7 |
| Odometry status, NaN, zero, and jump guards; fault window; drive NaN guard | 7.2, 21; `LOCALIZATION.md` 6.2, 6.6.3; `PORT-MAP.md` 5 (F21) |
| START order: read first, re-assert, no move on the assert loop | 11.1; `LOCALIZATION.md` 6.6.4; `AUTO-PLANNER.md` 13.4 |
| Heading gate before the first path (hold, never spin) | 11.1; `LOCALIZATION.md` 6.6.5 |
| Seed check, IMU health, hold on disagreement; spin watchdog | 7.2, 24 item 38; `LOCALIZATION.md` 6.4, 6.6.6 |
| ESD and brownout recovery | 7.2 (`CH_RESET` row and the new rows); `LOCALIZATION.md` 6.6.7 |
| Logging that proves the cause | 15; `LOCALIZATION.md` 6.6.8 |
| Tests (JUnit, sim race runs, fault matrix, robot checks, FieldLab FL-16) | `LOCALIZATION.md` 18; `TEST-PLAN.md` 4.7, 4.11, 6.7, 6.14, 8.4, 11.1; `AUTO-PLANNER.md` 21 |

Wiring and parts for the same research are outside the code: `cad/stage2/requests-reliability.md` and
`bom/RELIABILITY-ADDS.md` (Queen Bee project folder). `CHANGES-2026-12-14.md` lists every edit of this pass.

## Appendix A. Judge errors and where they are fixed

| Error (proposal) | Fix in this design |
|---|---|
| Fixed 20 ms tick contradicts its own targets (perf-first) | Free-running loop; targets are loop-period percentiles that the middle-case estimate meets (5.7) |
| Gate phase "from the indexer encoder and S2 edges" (perf-first) | The gate is a separate continuous servo with no encoder; `GateCrank` estimates phase open-loop and re-phases on S2 edges (10.3) |
| Rule-driven stops could be deferred; keep-alive writes uncounted (perf-first) | No write cap or deferral; every stop sent the same loop; keep-alive is one output per 5 loops and counted (5.4, 5.6) |
| Sim steps at T and cannot overrun (perf-first) | 2 ms physics; the loop's time is charged call by call from the measured hub cost table, with a STRESS mode for spikes (19.1) |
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
| Jam detection by current, uncounted (frc-io, kinetic-native) | Encoder velocity against command, checked against the over-current bit from the bulk data, counted (decision J1); no current reads in matches, only in Robot Check (5.3, 7.2) |
| Tunable changes "logged" without a stream (frc-io) | `TuningShadow` diff each loop, logged and replayed (13) |
| "com.kinetic may not compile without the SDK" overstated (frc-io) | Kinetic's own simulator runs the real `com.kinetic` core in a plain JVM (`ROADMAP.md` 3 Simulator row, 4 item 14), so a separate sim module stays possible (18) |
| Drive Tuning tagged WAIT 1.10.0 (frc-io) | INTEGRATE now (12, 14) |
| `Kinetic.inputs` not used (frc-io) | Every Inputs class published (6.1) |
| Pinning unreleased Kinetic in a public repo not noted (frc-io, perf-first) | Pin `lib/qb-prerelease` 7128e3c in `kinetic.pin`; `INTEGRATION.md` 2.3 allows a public copy (14); the branch `lib/qb-prerelease` is public on Kinetic-Dashboard, so 7128e3c resolves |
| Mode 2 loads the newer of APK and SD-card copies (kinetic-native) | APK copy only under MATCH_LOCK; route hash shown in INIT (11.3) |
| Gate "timed half-turn steps" vs one full turn per ball (kinetic-native) | One full turn per ball (10.3) |
| Pedro adapter every loop, excluded from the allocation test (kinetic-native) | Called at 10 Hz, off in competition mode; match path allocation is 0 bytes from Queen Bee code, with Kinetic, Pedro, and worker-pathfinder allowances ratcheted and the `auto-path-follow` scenario measured (12, 18) |
| Worker calls Kinetic planning off-thread without a check (kinetic-native) | The worker calls Kinetic's planning classes on Kinetic's G22 statement (`REQUESTS.md`), re-checked by the two-thread test at every pin, and each use only after FL-03's deadline (5.2) |
| `Kinetic.inputs` cost unmarked (kinetic-native) | Rotating slices; no allocation when unchanged (pinned `core/InputsPublisher.java`); hub time [MEASURE in KB-45]; practice budget (6.1, 18) |
| Fusion slew 0.25 in per loop (kinetic-native) | About 2 in/s and 5 deg/s scaled by `dt` (8.2) |
| Several gaps tagged WAIT with no release (frc-io, kinetic-native) | Resolved by the final ROADMAP.md: WAIT with a named release or BUILD with the request open (0, 14) |
| Per-transaction costs below the source (kinetic-native) | Middle case uses 2.5 to 3 ms reads; slow case 4 ms (5.7) |
| Replay re-runs the worker (kinetic-native) | Replay feeds logged results back (5.2, 15) |
| 150 ms planner timeout not reproducible in replay (kinetic-native) | The fallback decision is a function of logged inputs (11.2) |
| Sim worker delay fixed at 2 loops (kinetic-native) | Delay sampled from measured hub compute times (5.2) |
| `Kinetic.inputs` INTEGRATE without noting it is unreleased (kinetic-native) | Tagged INTEGRATE (pinned; ships 1.10.0; Moving): `ROADMAP.md` 3 lists it DONE, unreleased on `item/tpl` e604bf5, and the `ROADMAP.md` 4 key counts anything in the pin as INTEGRATE (6.1, 14) |
| Mode 2 as `.kauto` called "INTEGRATE the files" but needs two adapters (kinetic-native) | Mode 2 stays Step-list data; whole routes as `.kauto` are not planned, because G3 and G13 are BUILD with their requests open (11.3) |
| Shot-surface rebuild time 1 to 2 s vs 10 to 20 s (frc-io, perf-first) | One rebuild rule that does not depend on the time: never required at INIT, never while RUNNING; FieldLab still measures it (9.3) |
