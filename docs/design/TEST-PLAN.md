# Queen Bee test plan

Status: DETAILED SPEC, 2026-12-11; reconciled 2026-12-12 with the FINAL Kinetic files, Kinetic's one-person testing
spec, the simulator and championship research, and the field values (game-manual values since 2026-12-14; section 0); second pass 2026-12-12
(section 9 rewritten for `BETA-TESTS.md` and the one-person start kinds; no [VERIFY against ...] mark left); second
reconciliation 2026-12-12 (the one button rule and `BetaPrompts` as BUILD under request G42 in 9.8, the three KB
homes in 9.1, `SimTiming` producing the loop period and `LoopPeriodSampler` checking it in 6.2, `Field/Truth` in 6.9,
the IMU burst in 3.4, test names `CommandTickAllocTest` and `RobotPointsTest`; `ARCHITECTURE.md` 25.9); Kinetic's FINAL answers to the requests 2026-12-12 (`REQUESTS.md`; `KINETIC-PLAN.md` 0.5,
`ARCHITECTURE.md` 25.10: the KB-55 B1 step, the G22 thread statement, `BetaPrompts` as the thin G42 adapter, and
FieldLab's K8 restore rules). M0 started on 2026-12-12 (decisions to 2026-12-13: `CHANGES-2026-12-13.md`). This file
follows `ARCHITECTURE.md` (the chosen design) and uses its names, numbers, and section numbers ("ARCH 5.7" means
`ARCHITECTURE.md` section 5.7). Where this plan needs something ARCHITECTURE.md does not have, or says something
differently, it is listed in section 14, not changed silently.

Robot: Queen Bee, FTC team 38063's 2026-27 BIOBUZZ robot (concept H). Rules: Competition Manual TU13 (TU13 changed no
rule from TU12, `proposal/h/field/MANUAL-TU13.md`).

## 0. How to read this file

**Marks.** [VERIFY] = not measured or not checked yet. [est] = an estimate. [TUNE] = set on the robot or in the sim.
[MEASURE] = the team measures it. [calc] = computed here from the stated inputs. [VERIFY with the user] = a decision
the user has not made yet.

**Kinetic gates.** The Kinetic session's `INTEGRATION.md`, `ROADMAP.md`, and `BETA-TESTS.md` all say STATUS: FINAL
(2026-12-11), for the pin `lib/qb-prerelease` at 7128e3c (library tree 7eaa9c5). The copy is made with
`INTEGRATION.md` 2.4 and checked by tree hash (2.4 step 5, 2.5), never by VERSION (every pre-release says 1.8.3), and
the app's Code & Deploy "Install/Update Kinetic" is never used on this repo (2.2). `KINETIC-PLAN.md` 0.1 holds the
reconciliation (the pin, the gap-to-tag table, and the old QB-BT to KB id map). Every [VERIFY against INTEGRATION.md],
[VERIFY against ROADMAP.md], and [VERIFY against BETA-TESTS.md] mark of the first draft is now resolved with its
source section, or turned into a measurement that names the test that makes it; **none is left** (second pass
2026-12-12, the same rule as ARCH 0). Where the final files are silent, the fact was read in the pinned source itself
(`lib/qb-prerelease` 7128e3c, read only) and cited as "pinned source 7128e3c, `File.java`". A Kinetic fact that only
a hub or a run can settle carries [MEASURE] with the KB test, FieldLab card, or desktop check that settles it; plain
[VERIFY] stays only for facts outside Kinetic (hardware, Pedro, the field, the user).

**One-person testing.** Kinetic's `SOLO-TESTING-SPEC.md` (design spec, 2026-12-11) redesigns every test and tuning
page for one person. Phase A (app only, no library change) brings one-click starts with a countdown, five start
kinds (Read, Hand, Stand-back, Walk-up, Hold), any key or click as a stop, the gamepad remote (LB+RB starts, X
stops), and an app-side frozen-pose watchdog. Phase C (a later library change, timing not decided) adds robot-side
stall and frozen-localizer stops, B and BACK as robot-read stops, A to confirm, and Driver Hub prompts (spec 5; its
release is open, the spec's decisions D6 and D7, so the tag is **WAIT (SOLO Phase C re-cut)**, ARCH 0). Queen Bee does not
depend on today's Drive Tuning or Mechanisms page steps (procedures name the KB id and the goal), and does not
duplicate Phase C: Kinetic's own library OpModes keep Kinetic's guards and are never wrapped; Queen Bee's own beta
OpModes, and every other Queen Bee OpMode that moves hardware outside a match, get the same buttons and thresholds
through one class, `kinetic/gaps/BetaPrompts` (BUILD, request G42, headed `KINETIC-GAP G42`), which stays at the
Phase C re-pin because Phase C gives nothing to a team's own OpMode (section 9.8). Kinetic's own library OpModes get
only the `LIBRARY-OPMODE-SAFETY` checklist, headed `KINETIC-GAP SOLO-C`. Every Queen Bee procedure that moves the robot names its
start kind in the spec's words (Read, Hand, Stand-back, Walk-up, Hold; spec 2.2), so one person runs every test the
same way (8.4, 9.4, 11). **Queen Bee's one-person gap:** Kinetic's Phase A frozen-pose watchdog reads the drive wheel
encoders (spec 2.5), and Queen Bee's drive motors have none wired, so a Pedro follower run on a Kinetic page has no
frozen-position check until Phase C; it is bounded only by its cap and the stop inputs (spec 11 D1), and the person
keeps the Driver Hub STOP in hand on every such run (`KINETIC-PLAN.md` 12 and 27.7, SOLO-3).

**Research and field inputs.** `research/simulators/SIMULATORS.md` 11 (takeaways 11.1, 11.3, and 11.5 are applied in
6.3, 6.9, and 6.13; section 12's Kinetic ideas that matter here are the public host, request G1, and the plant kit,
request G15) and `research/championship/CHAMPIONSHIP-CODE.md` 9 (tests tagged A, B, or C, applied in 4.23; 9.8's "do
not copy" list is kept as test rules); the field values in `data/field.json` (game-manual values, with [MEASURE] items in
`docs/FIELD-MEASURE.md`) and `MANUAL-TU13.md` (TU13 changes no rule).

**Capability tags** (the same as ARCH 0): INTEGRATE (Kinetic has it now, published or in the pinned
`lib/qb-prerelease` copy), WAIT 1.9.0 or WAIT 1.10.0 (a thin adapter until that named Kinetic release), BUILD (Queen
Bee owns it, with the reason; a gap with no planned release is BUILD and its request stays open), and the one tag
without a release number, WAIT (SOLO Phase C re-cut), for the one-person robot-side guards (section 0 above, 9.8).

**Repo.** This file lives in the **public** GitHub repo `Mercy-Robotics/38063-2026-B` (public since 2026-12-14).
The repo guards apply (`BETA-TESTS.md` 1.3), and the official field CAD and models derived from it may not be in either repo in any case (`INTEGRATION.md` 7). So
this file still holds no official field CAD and nothing derived from it (game-manual field values only), no email
address, and no local user paths.

**Words.** A *test* is a JUnit method or a FieldLab or robot procedure. A *gate* is a test that must pass before a
step (a merge, an install, a first drive, an event). *Hub* means a REV Control Hub or Expansion Hub. *Laptop* means
any desktop JVM, including the CI machine.

## 1. The short version

1. **Four worlds, one `Robot`.** `FakeParts` (scripted unit tests), `SimParts` (the desktop match sim), `ReplayParts`
   (logs), and `HardwareParts` (the robot). Every test family below runs in one of them. FieldLab is a fifth, separate
   app on the StarterBot that measures the hub, the field, and the sensors, and feeds the sim (section 8).
2. **Three kinds of budget, tested three ways.** Exact counts (hub transactions per loop, operations per loop, bytes
   allocated) fail CI hard because they are deterministic. Timing budgets are checked with a measured hub speed factor:
   strictly on a laptop and on the hub, with a 3x margin on shared CI machines (section 3).
3. **Every package has its own unit tests,** with known answers, property tests, and seeded fuzz tests (section 4).
   The skeleton's 195 tests move with their classes; 31 retire (section 4.21).
4. **Replay is a test.** Golden logs replay bit for bit in CI. Every fixed bug adds a log-slice test (section 5).
5. **The desktop match sim runs the real code** (the real `Robot`, superstructure, solver, estimator, planner, Pedro,
   and Kinetic calls) on 2 ms physics plants with seeded noise, a loop period drawn from measured hub data, a fault
   injector, and a referee. It tests the solver against a "true" world with its own coefficients (section 6).
6. **The sim is viewed in Kinetic through WPILOG files** (Open file and Replay), and live through the desktop-only
   `sim/KineticSimHost` (Kinetic's internal `KineticCore` SPI, marked Moving). The shot view publishes a 60-point
   predicted arc, a ground track, and a landing circle; the app's 3D pages and the game-piece array display arrive
   with Kinetic 1.9.0 (section 7).
7. **FieldLab runs 15 robot-agnostic field tests** (hub transaction costs with the REV 2m blocking time and the
   Expansion Hub timeout, CPU speed with the Kinetic pathfinder, field geometry, Pinpoint drift, drive and traction
   shapes, impacts, wall sensors on real walls, Limelight latency and tag poses, HIVE tag poses per tilt state, HIVE
   tip timing, ball behavior, video sync, Kinetic's publishing cost, and an SD-card stall). Each feeds named numbers in
   `data/fieldlab.json` that the sim and the gates read (section 8).
8. **CI on GitHub Actions:** the repo guards and the generator check first, then build and unit tests, then a sim
   smoke run; a nightly Monte Carlo sized to the repo's Actions minutes. Because commits go straight to
   `main`, a local `tools/precheck` runs the same checks before every push (section 10).
9. **Acceptance gates D0 to D6 must pass before Queen Bee first drives,** then shot, AUTO, and event gates
   (section 11).
10. **Kinetic beta tests** (60 KB tests: tier A 29, B 13, C 9, D 9) run on Queen Bee only, in `BETA-TESTS.md` 3's
    order within the tiers Queen Bee's gates have opened, starting with KB-01, KB-07, KB-10, and KB-11. The user is
    present for any motion; clicks on Kinetic pages that move the robot are made by the user, or by this session with
    the user present, never by a Kinetic session (`BETA-TESTS.md` 1.2 rule 5); each run card names its one-person
    start kind; KB-35 (Pedro Ivy end conditions) gets a desktop pre-check first; Kinetic's eleven one-person checks
    run after its Phase A lands; results go to `docs/kinetic-beta-results.md` in `BETA-TESTS.md` 1.3's template
    (section 9).
11. **Research test practices are applied:** sim known-answer physics, truth-scored fusion tests, and tuning
    robustness gates from the simulator research (6.13), and the championship test practices by priority (4.23).

## 2. Test map

### 2.1 Worlds

```mermaid
flowchart LR
  subgraph Laptop["Laptop JVM (JUnit, sim, replay)"]
    F["FakeParts: scripted IOs"] --> R1["Robot"]
    S["SimParts over SimWorld (2 ms physics, referee, faults)"] --> R2["Robot"]
    RP["ReplayParts (golden and robot logs)"] --> R3["Robot"]
  end
  subgraph QBHub["Queen Bee hub (from M9)"]
    H["HardwareParts"] --> R4["Robot"]
    RPH["ReplayParts + bench log (QbHubBenchmark)"] --> R5["Robot"]
  end
  subgraph SBHub["StarterBot hub (FieldLab, between events)"]
    FL["FieldLab OpModes: shared/fieldmath, shared/bench, Kinetic copy only"]
  end
  FL -->|data/fieldlab.json| S
  FL -->|hub factor F| B["Budget tests"]
  R4 -->|robot WPILOG| RP
```

| World | Where it runs | What it proves | When |
|---|---|---|---|
| `FakeParts` | Laptop | One class or one loop does the right thing for scripted inputs | Every build |
| `SimParts` | Laptop | Whole matches: physics, timing, noise, faults, rules, scores | Every build (smoke), nightly (Monte Carlo) |
| `ReplayParts` | Laptop and Queen Bee hub | The code makes the same decisions from the same inputs (determinism); hub compute time | Every build; on the hub at M9 |
| `HardwareParts` | Queen Bee hub | The real robot: Robot Check, tuning, gates in section 11 | From M9 only (no Queen Bee app on the team hub) |
| FieldLab | StarterBot hub | Hub costs, field, sensors, balls (robot-agnostic) | M2 onward, between events, user present for motion |

### 2.2 Families

| Family | Main classes | World | CI | Section |
|---|---|---|---|---|
| Unit and known-answer | one `XxxTest` per class | Fake | Hard | 4 |
| Property and seeded fuzz | `*PropertyTest`, `*FuzzTest` | Fake | Hard (fixed seeds) | 4 |
| Architecture | `ArchitectureTest`, `UpdateOrderTest`, `KineticManifestTest`, `InputsRoundTripTest` | Fake | Hard | 4.1 |
| Generated invariants | `QbConfigInvariantsTest`, `PortMapTest`, `ClearanceMapClosedTest` | Fake | Hard | 4.2 |
| Transactions | `TxBudgetTest` | Sim | Hard (exact) | 3.4 |
| Operation counts | `OpCountTest` | Fake and Sim | Hard (exact) | 3.5 |
| Allocation | `ZeroAllocTest`, `PracticeAllocBudgetTest` | Sim | Hard | 3.6 |
| Timing | `CpuBudgetTest`, `WorkerBudgetTest` | Sim | Soft in CI (3x), strict locally and on the hub | 3.3, 3.7 |
| Replay parity | `ReplayParityTest`, log-slice tests | Replay | Hard | 5 |
| Competition parity | `CompetitionParityTest` | Sim (two JVM forks) | Hard | 4.17 |
| Fault matrix | `FaultMatrixTest` | Sim | Hard | 6.7 |
| Route library | `RouteLibraryTest`, `RouteSimTest` | Fake and Sim | Hard | 4.13 |
| Sim regression | `SimRegressionTest` (PR set) | Sim | Hard on fouls and crashes, band on scores | 6.10 |
| Monte Carlo | `MonteCarlo` CLI | Sim | Nightly, report | 6.12 |
| Golden files | booklet, `ports.md`, controls sheet, robot config XML | Fake | Hard | 4.22 |
| FieldLab analysis | `FieldLabAnalyzeTest` | Laptop | Hard (in FieldLab's build) | 8.5 |
| Hub gates | `QbHubBenchmark`, Robot Check, section 11 | Queen Bee hub | By hand, recorded | 3.9, 11 |

### 2.3 Gradle tasks and categories

JUnit 4.13.2 (ARCH 18) with `@Category` markers, so one Gradle task can pick a slice:

| Category | Meaning | Runs in |
|---|---|---|
| (none) | Fast unit test, under 0.5 s each | `testDebugUnitTest` |
| `SimTest` | Runs one or more sim matches | `testDebugUnitTest` (PR set only) |
| `BudgetTest` | Timing; reads the `qb.timing` property: `strict` (laptop), `ci` (3x margin), `report` (never fails) | `testDebugUnitTest` |
| `SlowTest` | Over 30 s (Monte Carlo slices, long fuzz) | `slowTest`, nightly |

| Task | What it does | Laptop time target |
|---|---|---|
| `:TeamCode:testDebugUnitTest` | Every test except `SlowTest` | 4 min or less [est] |
| `:TeamCode:slowTest` | `SlowTest` only | 30 min or less [est] |
| `simMatch -Pmode=1 -Pseeds=1..20 -Pstart=R1 -Ppartner=P2 [-Pscenario=...]` | Sim matches to `build/sim/<run>/` (WPILOG and score sheet) | 5 s per match [est] |
| `simSet -Pset=pr` | The PR sim set (section 6.8) | 3 min with 4 forks [est] |
| `monteCarlo -Pseeds=500` | Mode 1 vs Mode 2 table | 1 h or less [est] |
| `replay -Plog=<file>` | Replays a log and prints the first differing output | Seconds |
| `logSlice -Plog=<file> -Pat=<loop> -Pwindow=200` | Cuts a fixture for a bug test (section 5.4) | Seconds |
| `buildShotSurface`, `buildLegs` | Build-time assets (ARCH 9.3, 11.1) | Under 1 min [est] |
| `budgetReport` | Writes `build/reports/budget.md` (all budgets with measured values and margins) | Part of the test run |

Matches run **one per JVM fork, never in parallel threads** inside one JVM: `QbTuning`, `Handoff`, and Kinetic's
competition-mode flag are static (section 14, item 6). Gradle's `maxParallelForks` gives the parallelism.

### 2.4 Capability tags for the test tooling

Tags follow `KINETIC-PLAN.md` 0.1.

| Capability | Tag | Why, and what Queen Bee writes |
|---|---|---|
| JUnit harness, budget tests, replay harness, golden logs | BUILD | Queen Bee's own code and log format; Kinetic has no input replay |
| Desktop match sim running Queen Bee's code | BUILD | Kinetic's `robot/sim` runs only its own demo robot, and its laptop host is internal |
| Live view of Queen Bee's sim in the Kinetic app, Practice Match source "Simulator" | INTEGRATE through the internal `KineticCore` SPI in one desktop-only class, `sim/KineticSimHost` (Internal, may change, `ROADMAP.md` 3 "Simulator"; the SPI calls `KineticCore.get()`, `start(port, storageDir)`, `setRobotInfo`, `setOpModeControl`, `setDeviceProvider`, and `setGamepadSource` are in pinned source 7128e3c `core/KineticCore.java`). Request G1 stays open for a public host; the "other-simulator host" spike is PLANNED 1.10.0 (W21) as an example class and a README recipe (`ROADMAP.md` 3 "Simulator" and 4 item 14) | `KineticSimHostSmokeTest` at every re-pin; one WPILOG per sim run stays the record |
| Public sim plant kit | WAIT 1.10.0 for the mechanism plants (m3-testkit); BUILD the drive, camera, and ball plants (request G15) | Small Queen Bee plants in `test/sim/plants`; swap only after a plant-fit comparison (6.11) |
| Opening WPILOG files, Replay, recordings, marks | INTEGRATE (WPILOG export and import, Replay, and marks are shipped, `INTEGRATION.md` 3(h), `ROADMAP.md` 3 "Logs and replay") | Kinetic's Open file and Replay read Queen Bee's logs. Neither file says whether a WPILOG Kinetic did not write draws its poses, so `WpilogKineticOpenCheck` (a desktop check at every re-pin, 6.9) settles it [MEASURE: `WpilogKineticOpenCheck`] |
| Robot 3D pages, 3D field, shot arc layer | WAIT 1.9.0 (item/r3d) for the app pages; INTEGRATE pinned `KineticRobot.poi` | Queen Bee publishes the data now (section 7) |
| Robot-published 3D shot prediction | WAIT 1.9.0 for the game-piece array display; the curve topic stays request G2 | `Shot/*` topics, `Shot/Arc3d`, ground track, landing circle |
| Test Day checklists (Robot Check, pre-match, FieldLab cards) | INTEGRATE | Markdown checklists in Test Day format |
| Pre-match self-check, Test Day diagnostics | WAIT 1.9.0 (item/dg) | Thin adapter: Robot Check pass and fail flags |
| Device Tester sensor watch | INTEGRATE (pinned item/dg `TesterWatch`) | Used in Robot Check and gate D3 |
| Mechanism tools: Measure automatically, Model check, step analysis | INTEGRATE (goals of KB-50 and KB-29; the page steps are being redesigned, `SOLO-TESTING-SPEC.md` 4.4) | Plant fits for the sim (6.11) and mechanism gates (11) |
| Flywheel tuner, Shot session | INTEGRATE (KB-53, KB-58) | Shot gates S1 and S2; piece type in the note until G6 |
| Drive tuning with a Pedro 3 follower | INTEGRATE now (the Pedro 3 profile with the AutoTune bridge is SHIPPED v1.8.x, `ROADMAP.md` 3 "Drive" and 4 item 1; goals of KB-28, KB-30, and KB-31). The 1.10.0 drive additions (Road Runner 0.5, OctoQuad, NextFTC, template profiles) do not apply to a Pedro 3 robot on a Pinpoint (`ROADMAP.md` 3; `BETA-TESTS.md` 4) | Gate D6, by goal, never by today's page steps |
| One-person test start and stop: countdown, start kinds, any key or click stops, gamepad remote, app-side frozen-pose watchdog | INTEGRATE when Kinetic ships Phase A in an app build (app only, no robot code, `SOLO-TESTING-SPEC.md` 5). The watchdog cannot guard Queen Bee's Pedro runs (no drive encoders, section 0) | Run cards name the start kind (9.4); Kinetic's own real-robot solo checks SOLO-1 to SOLO-11 run on Queen Bee (9.4) |
| Robot-side test guards in Kinetic's own library OpModes: stall and frozen-localizer stops, B and BACK stops, A to confirm, Driver Hub prompts | WAIT (SOLO Phase C re-cut) (`SOLO-TESTING-SPEC.md` 5; not built; no release named, the spec's decisions D6 and D7; request G26) | None in code: Kinetic's library OpModes are never wrapped; the person reads the `LIBRARY-OPMODE-SAFETY` checklist (headed `KINETIC-GAP SOLO-C`) before each one (9.1) |
| The same stop and confirm in Queen Bee's own OpModes that move hardware outside a match (`QbBeta_*`, `QbShotCalibration`, the tuning OpModes, Robot Check's moving steps, FieldLab) | BUILD (request G42; Phase C gives nothing to a team's own OpMode) | `kinetic/gaps/BetaPrompts`, headed `KINETIC-GAP G42`, with Phase C's buttons and numbers and the one button rule (9.8); kept at the Phase C re-pin, swapped for a public `KineticTestGuard` when a pin carries one |
| Pedro Ivy command wrappers (`KineticCommands.fromIvy`, `toIvy`) | INTEGRATE (shipped, `ROADMAP.md` 3 "Commands and foreign commands") | KB-35 desktop pre-check and floor run (9.7) |
| Practice Match clock and game counts | INTEGRATE | Practice matches on the real robot (gate E1) |
| Practice-match scoring additions, match tools | WAIT 1.10.0 (item/practice2) | Nothing until then |
| Competition mode (R704) | INTEGRATE | `CompetitionParityTest`, gate E1 |
| Per-loop transaction counts and section timers in the app | BUILD (request G19) | `LoopTimer` and `TxCounter` topics |
| On-robot input log | BUILD (on-robot logger not planned; request G11) | `InputLog` |
| FieldLab | BUILD | Robot-agnostic field tests on the StarterBot; no Kinetic equivalent |
| KB beta tests (final `BETA-TESTS.md`, tiers A to D) | INTEGRATE (Kinetic writes them; Queen Bee runs them on Queen Bee only) | `opmodes/beta`, `BetaGuard`, results file |

## 3. Budgets: how loop time is tested

### 3.1 Three kinds of budget

| Kind | Unit | Deterministic? | CI | Why |
|---|---|---|---|---|
| Hub transactions per loop | count by kind | Yes (sim IOs count by the same rules as hardware IOs) | Hard, exact | Transactions are most of the loop time (ARCH 5.7) |
| Operations per loop | RK4 steps, lookups, filter updates, search nodes | Yes | Hard, exact or ceiling | Compute is bounded by construction, not by luck |
| Bytes allocated per loop | bytes (ThreadMXBean) | Yes on one JVM | Hard | Garbage collection pauses the loop |
| Compute time per section | ms, p95 | No | Soft in CI, strict elsewhere | Catches slow code that counts miss |
| Loop period | ms, p50, p95, max | Sim: from measured costs; hub: real | Sim prediction hard once FieldLab data exist; hub by hand | The gate targets in ARCH 5.7 |

### 3.2 The hub factor and the timing harness

- **`BudgetHarness`** (test code, `budget/`) runs `Robot.update()` on `SimParts` with a fixed scenario, 2,000 warm-up
  loops, then 10,000 timed loops. It reads `LoopTimer`'s per-section times. `LoopTimer` takes an injected nanosecond
  source (real on the robot and in budget tests, fake in replay), so its times are diagnostic outputs, never inputs to a
  decision (section 14, item 5). It reports p50, p95, p99, and max per section and writes them to
  `build/reports/budget.md`.
- **Hub factor F.** F = hub time / laptop time for the same `shared/bench` kernel, measured by FieldLab test FL-03
  on the StarterBot's Control Hub and by `BenchKernelsTest` on the laptop that runs the budget tests. Each section uses
  the factor of its closest kernel (shot: K1 and K3; fusion: K2; planner: K5; everything else: the median F).
  Until FL-03 runs, **F = 8 [est]** (the sources give 5 to 10).
- **Laptop limit** = hub budget / F. **CI limit** = 3 x laptop limit (shared CI machines are noisy, ARCH 18). With
  `-Pqb.timing=strict` (local runs) the laptop limit applies with no margin.
- Sections whose laptop limit is under 50 microseconds are timed together as one "small sections" group, because one
  `System.nanoTime` pair costs about 20 to 30 ns and the laptop clock jitters by a few microseconds [est].
- The harness runs three pinned scenarios: `busy-shot-intake-wall` (shooting on the move at 0.5 m/s while intaking,
  300 mm from a wall, Limelight fixes every frame); **`busy-shot-unknown-cold`** (the shot solver's true worst loop:
  an UNKNOWN head ball on a cold start, both pieces solved, one run B each, `SHOT-PHYSICS.md` 14); and
  **`auto-path-follow`** (Pedro following a stored leg with the planner posting jobs, for allocation and GC, 3.6).
- **The first 2 s after START** are measured on their own, because the Android 7 runtime may still be compiling
  AUTO-only code at START. An **INIT warm-up** (`InitWarmup`, run once in INIT with every output discarded) runs the
  Pedro follower on a dummy path through the shims, ticks a dummy command tree through `TaskExecutor`, calls
  `PathService` on a stored leg and `KineticToPedro` once, and runs one shot solve and one planner pass. The harness
  reports a separate "first 2 s after START" loop-period figure (no warm-up loops thrown away), and so do
  `QbHubBenchmark` and FieldLab FL-02. Gate: p95 32 ms or less and no loop over 60 ms in the first 2 s [est, TUNE].

### 3.3 Per-section compute budgets (`CpuBudgetTest`)

Hub budgets are ARCH 5.7's p95 numbers. Laptop and CI limits below use F = 8 [est]; they are recomputed from
`data/fieldlab.json` once FL-03 runs.

| Section (ARCH 5.1 steps) | Hub p95, match | Hub p95, practice | Laptop limit (F = 8) | CI limit |
|---|---|---|---|---|
| Inputs bookkeeping, tuning diff, log record (3, 4) | 0.3 ms | 0.3 ms | 37 us | 112 us |
| Fusion (5) | 0.3 ms | 0.3 ms | 37 us | 112 us |
| Small sections: game model (6), intent (7), Driver Station text (15) | 0.4 ms | 0.4 ms | 50 us | 150 us |
| Shot solve, the RK4 check at 5 ms (at most 500 steps), and fire gate (8) | 1.0 ms (`SHOT-PHYSICS.md` 14 estimates about 0.7, worst 0.95) | 1.0 ms | 125 us | 375 us |
| Superstructure and clearance (9) | 0.3 ms | 0.3 ms | 37 us | 112 us |
| Pedro follower (10) | 0.8 ms [est; MEASURE: FL-02's Pedro run and `QbHubBenchmark`] | 0.8 ms | 100 us | 300 us |
| Mechanism controllers (11) | 0.4 ms | 0.4 ms | 50 us | 150 us |
| Kinetic publishing (15, 16) | 0.1 ms (competition mode: every call returns after one check, `INTEGRATION.md` 3(g)) | 1.5 ms [est; `INTEGRATION.md` 4.1 gives the rules (changed topics only, at most 50 Hz, a box only on change) but no cost; FL-14 and KB-45 measure it] | 12 us / 187 us | 37 us / 562 us |
| **Whole compute (5 to 12 and 15)** | **4.0 ms** (gate, ARCH 5.7) | 5.0 ms | 500 us / 625 us | 1.5 ms / 1.9 ms |

`CpuBudgetTest` fails when a section's measured laptop p95 passes its limit, and names the section, the measured
value, the limit, and F. In `report` mode it only writes the table. The RK4 check counts in the shot row while it runs
on the main thread; if the hub benchmark moves it to its own verify lane (ARCH 9.1), its share (about 0.3 ms) moves to
a "verify lane" row and the shot row drops by the same amount.

### 3.4 Transaction budgets per state (`TxBudgetTest`)

- **Window.** The paced I2C reads repeat every 3, 10, and 25 loops (ARCH 5.5), so their pattern repeats every
  **150 loops** (the least common multiple). Each case runs 150 warm-up loops, then counts one 150-loop window.
- **Exact golden counts.** `test/resources/budget/tx-golden.json` holds the exact count per transaction kind for each
  case. Any difference fails, and the message lists the kinds that changed. Updating the golden file needs
  `-PupdateTxGolden` and a one-line reason in the file (reviewed in the commit).
- **Ceilings** (average per loop over the window), so the golden file can never drift past the design:

| Case (scripted in the sim) | ARCH 5.4 estimate | Ceiling |
|---|---|---|
| INIT, robot still, nothing moves | about 3.3 (2 bulk, Pinpoint, battery 0.1, IMU 0.04, keep-alive 0.2) | 3.5 |
| TeleOp IDLE, still, no balls, far from walls | about 3.4 to 5.4 | 5.5 |
| Quiet: driving, turret tracking, flywheel idle | about 10 | 10.5 |
| Busy: shooting on the move while intaking, near a wall | about 14.5 | 15.0 |
| COLLECT only (intake forward, S1 every loop) | about 11 [est] | 12.0 |
| FLOWER dock (front REV 2m status poll in its slot about every 2nd loop, a range read only when a new measurement is ready, at most once per measurement period of about 33 ms; shovel moves) | about 10.0 [est] | 11.0 |
| PARK (lift down, drive to the spot; the TeleOp forced park is the same case) | about 9 [est] | 10.0 |
| EH_LOST (EH quarantined: no EH read or write, one probe bulk read every 0.5 s) | about 6 [est] (CH bulk, Pinpoint, paced I2C, CH writes, probe 0.04) | 8.0 |
| Turret re-home after START (decision A5) | about 9 [est] | 10.0 |
| Jam suspect, only if FL-01 shows the over-current bit is not in the bulk data (decision J1 fallback: one read for the suspect motor per loop) | busy + 1 | 16.0 (the busy ceiling + 1) |
| Busy with the IMU burst on (`TiltWatch`: a BUMP, a tilt over `TILT_ON_DEG`, or a whole collect leg, ARCH 5.5) | about 15.5 | 16.0 (the busy ceiling + 1) |
| COLLECT with the collect-leg burst on | about 12 [est] | 13.0 |

- **Rules checked in the same test:** no motor-current read in any match case (current reads are Robot Check only,
  ARCH 5.3; the over-current bit of decision J1 comes in the EH bulk data and costs nothing, and if FL-01 shows it
  does not, its read happens only in the "jam suspect" case above); the 4 `setCurrentAlert` writes go through
  `SlowWriteQueue`, in INIT and once after an EH return; no two paced I2C reads in one loop (the IMU burst excluded: a burst loop holds the burst read plus at most
  one paced read, and the routine IMU slot is skipped while a burst is on); at most one `SlowWriteQueue` write per loop; every exact-zero stop is
  sent in the loop it is asked for; the keep-alive sends exactly one output every 5th loop; at most one front REV 2m
  range read per measurement period, never one every loop; during EH quarantine zero EH transactions except the 2 Hz
  probe, and on the loop after the probe succeeds every EH output is sent once (dirty-marked) with its modes re-queued.
  The REV 2m status poll and range read are counted as separate kinds in `tx-golden.json`.
- **Robot side.** `TxCounter` counts with the same rules on the robot, so the hub numbers in gate D4 can be compared
  with this table directly.

### 3.5 Operation-count budgets (`OpCountTest`)

Counted by small counters inside the pure classes (incremented in tests only through a `Counters` hook that is a
no-op final field in match builds [VERIFY that ART removes the no-op call]).

| Operation | Budget per loop | Source of the number |
|---|---|---|
| Shot surface lookups (cubic in elevation, 16 corner reads each) | 72 or fewer per loop (true worst: 63, an UNKNOWN head on a cold start, `busy-shot-unknown-cold`), about 18 typical | `SHOT-PHYSICS.md` 14 |
| RK4 steps in the per-loop check | 500 or fewer at 5 ms (two runs of at most 250: run A on the command and run B on the measured state; on the UNKNOWN path run A is skipped and one run B per piece; lift advice uses no RK4); derivative calls 2,000 or fewer | ARCH 9.1, `SHOT-PHYSICS.md` 6.2, 9.6, 9.9, and 14 |
| Transcendental calls in the shot solve | 120 or fewer in the solves, plus 96 or fewer per P(make) integral, at most 2 integrals | `SHOT-PHYSICS.md` 12.1 and 14 |
| Localization updates | 1 `PoseUncertainty` predict; 1 or fewer `addVision`; 4 or fewer wall; 1 or fewer contact | ARCH 8.1, `LOCALIZATION.md` 15 |
| `OdomHistory` and `MechanismHistory` lookups | 2 per Limelight frame, binary search of 7 or fewer compares (ring of 128) | ARCH 8.1 |
| Clearance map cell checks | 64 or fewer [est] | ARCH 10.5 |
| Command-tree ticks | one tick per active node | ARCH 11.1 |
| Planner search nodes (worker, per job) | 600 nodes or fewer and 432 leaf sequences or fewer, 3 deep or less (the same cap as `PlannerBudgetTest`) | ARCH 11.2, `AUTO-PLANNER.md` 8.3 |
| Driver Station text builds | 1 every 10 loops or fewer (5 Hz at 50 Hz loops) | ARCH 5.1 |
| `Kinetic.inputs` groups published | 1 per loop (rotating slices) | ARCH 6.1 |

### 3.6 Allocation budgets

- **`ZeroAllocTest`** (the template's ThreadMXBean method, read by reflection because the Android compile classpath
  lacks `java.lang.management`): match mode (`MATCH_LOCK` on, Kinetic in competition mode), scenarios
  `busy-shot-intake-wall` and `auto-path-follow`, 2,000 warm-up loops, then 10,000 loops. **0 bytes from Queen Bee
  code; library allowances ratcheted** (Kinetic, Pedro, and the worker pathfinder, below).
- **Pedro allowance.** The Pedro follower runs inside `update()` every loop in AUTO and in assists. `ZeroAllocTest`
  measures its calls separately in `auto-path-follow` (bytes per `follower.update()` and per path start) and fails only
  if they grow past the last pinned measurement (a ratchet in `pedro-alloc.json`). FieldLab FL-02 measures the GC
  pauses with Pedro following on the hub; if Pedro allocates heavily, the measured GC pause p99 is added to the loop
  gates of 3.8.
- **Kinetic library allowance.** `KineticMechanismControl.update()` allocates about 200 bytes per call; its Javadoc's
  "no allocation" covers only the control math (`INTEGRATION.md` 1.3 "Allocation"; an open follow-up with no owner,
  `ROADMAP.md` 3 "Mechanisms and tuning"). Queen Bee calls it for the turret, lift, flywheel, and rollers (ARCH 14),
  so with 4 calls at 50 Hz that is about 40 KB per second [calc] in match and practice builds alike. So
  `ZeroAllocTest` measures the
  Kinetic calls separately (through the counting `KineticPort`), lists bytes per call, seeds `kinetic-alloc.json`
  with the first measurement on the pin, and fails only if a Kinetic call allocates more than the last pinned
  measurement (a ratchet). Kinetic asked for this number from a hub (`INTEGRATION.md` 4.2 item 4), so
  `QbHubBenchmark` also records it on Queen Bee's hub with the GC pauses it causes, and a generic report goes to
  Kinetic (section 14, item 4).
- **`PracticeAllocBudgetTest`**: practice mode (Kinetic publishing on, adapters at 10 Hz): 1,024 bytes per loop or
  less on average and 64 KB per second or less [est, TUNE once the hub GC cost is known].
- **Worker and log writer threads** are measured too, by their own thread ids: the worker may allocate inside a job
  only from its preallocated pools (0 bytes per job after warm-up), **except a Kinetic pathfinder call**, which builds
  its grid per call and has an explicit allowance ratcheted in `pathfinder-alloc.json` (ARCH 5.2); the log writer 0
  bytes per record.

### 3.7 Worker-job budgets (`WorkerBudgetTest`)

| Job | Hub budget | Laptop limit (100 ms / F; F = 10 until measured) | Why |
|---|---|---|---|
| Mode 1 plan (600 nodes, 432 leaf sequences) | p95 100 ms at F = 10; any plan over 150 ms counts as late (`PLAN_TIMEOUT_MS`, the fallback runs) [est] | 10 ms p95 | The one plan budget, the same in ARCH 11.2 and `AUTO-PLANNER.md` 8.3; timed with the full loop running |
| Live Kinetic re-plan (`PathService`, worker only while RUNNING) | Gated per use by FL-03: allowed live only if the hub p99 with the full loop running is under the use's deadline (AUTO re-plan 150 ms, TeleOp assist 250 ms [est]); otherwise the leg library or `RoadPlanner` cache. Never on the OpMode thread while RUNNING | Reported | ARCH 5.2, 11.1 |
| RK4 verify lane (only if moved off the main thread, ARCH 9.1; never a worker job) | p95 0.3 ms [est] | 37 us | Fresh within 2 loops, extrapolated by the turret rate (`VERIFY_STALE` otherwise) |
| Shot-surface rebuild, both pieces | Measured, not gated (15 to 30 s [est]). The one rebuild rule (ARCH 9.3): the committed surface always loads, a rebuild is never needed at INIT, runs at the lowest worker priority one elevation row per chunk, never while AUTO or TeleOp is RUNNING, and START cancels it | Reported | ARCH 9.3, `SHOT-PHYSICS.md` 8.2 |

The sim uses the same numbers to delay worker results (section 6.2).

### 3.8 Loop-period gates

- **Sim prediction (`LoopPeriodPredictionTest`, hard once `fieldlab.json` has transaction costs).** For each case in
  3.4, the predicted loop period = the golden transaction counts times FieldLab's measured per-kind p50 costs plus the
  hub compute p50 from 3.3, and the same with p95 costs. It must meet ARCH 5.7's gate targets: **p50 20 ms or less,
  p95 28 ms or less**. If it fails, the test names the levers in ARCH 5.7 that would close the gap (each lever's saving
  in transactions is a fixed number in the test).
- **On the hub (gate D4 and E1).** Over a whole practice match: p50 20 ms or less, p95 28 ms or less, no loop over
  40 ms except ones logged with a named cause; compute p95 4 ms or less.

### 3.9 `QbHubBenchmark` on Queen Bee's hub

Two phases, run from the Driver Station at M9 (Queen Bee's own hub only):
1. **Compute phase (nothing moves, no hardware written):** replays a bundled 30 s sim AUTO log
   (`assets/queenbee/bench-auto.wpilog`, about 1 MB [est]) through `ReplayParts` on the hub, times every section, and
   compares every output bit for bit with the log. This measures true hub compute (no factor needed) **and** checks
   that the Android runtime makes the same numbers as the laptop JVM (section 5.3).
2. **Hardware phase (on blocks):** the same `busy` and `quiet` scripted cases on `HardwareParts` with power clamped to
   0.6, wheels off the floor, mechanisms inside their soft limits; logs transaction times by kind and the loop period.
   Results go to `data/measured.json` and replace F-based limits.

Section 14, item 3 lists this as an addition to ARCH 22 M9.

## 4. JUnit and regression tests, package by package

Rules for every test class: one `XxxTest` per class in the mirrored test package; no wall-clock time, no sleeps, no
unseeded random (a test clock and `new SplittableRandom(seed)` only); known answers carry the hand calculation in a
comment; tolerances are written as named constants with units. Fuzz tests use fixed seeds in CI and a `-Pfuzz.seed`
override for local hunting. Numbers below come from ARCH unless marked.

### 4.1 `arch` (whole-project rules)

| Test | Checks | Pass |
|---|---|---|
| `ArchitectureTest.pureImports` | Every `pure` package (ARCH 4) imports no `com.qualcomm`, `org.firstinspires.ftc.robotcore`, `android`, or `com.pedropathing`; `pure*` packages import only their named seam | Zero violations; the message names file and line |
| `ArchitectureTest.coreInternal` | Nothing imports `com.kinetic.core` except the one desktop-only class `sim/KineticSimHost` (allowed by name); the `kinetic/gaps` adapters, `BetaPrompts` included, use the public API only (ARCH 4, `KINETIC-PLAN.md` 3.3) | Zero |
| `ArchitectureTest.kineticAuto` | No `KineticAuto` call of any kind anywhere except `opmodes/beta/QbBeta_55_*` (KB-55: the runner `QbBeta_55_AutoRunner`, Kinetic's own auto runner, which builds no Pedro follower, and the INIT-only B1 step `QbBeta_55_B1Check`); `KineticAuto.load` and `setAlliance` only in `QbBeta_55_B1Check`; `AutoSelector` makes no `KineticAuto` call (ARCH 11.1 and 14.1, `KINETIC-PLAN.md` 0.5 and 3.3) | Zero |
| `ArchitectureTest.bannedCalls` (ARCH 15 calls the clock part `WallClockScanTest`) | In pure packages: no `System.nanoTime`, `System.currentTimeMillis`, `ElapsedTime`, `Math.random`, `new Random(` without a seed, `Thread.sleep`, `HashMap` or `HashSet` iteration (`LinkedHashMap`, arrays, or `EnumMap` only), and no `Math.sin`, `cos`, `tan`, `asin`, `acos`, `atan`, `atan2`, `exp`, `log`, `pow`, `hypot`, `cbrt` (use `StrictMath`, section 5.3) | Zero; a source scan, no extra library |
| `ArchitectureTest.ioTriplets` | Every `XxxIO` has `XxxIOHardware`, a sim IO, and replay support; every `XxxInputs` has `write` and `read` | All 16 IOs (ARCH 6.2) |
| `InputsRoundTripTest` | Every `XxxInputs` field, set to a distinct random value, survives `write` then `read` bit for bit; a new field without a log slot fails | All fields |
| `UpdateOrderTest` | With a recording `FakeParts` and counting `KineticPort`: all reads before any logic; all writes after logic; `recordInputs` before fusion; `Kinetic.loop()` called exactly once and last; one clock read per loop | Exact order of ARCH 5.1 |
| `KineticManifestTest` | The `INTEGRATION.md` 2.5 pattern: `versionAcknowledged()` (VERSION "1.8.3", which every pre-release reports, so it is never the identity check) and `copyMatchesPin()` (SHA-256 over sorted relative paths and CR-stripped contents of `com/kinetic` equals `sha256=` in `kinetic.pin`); `kinetic.pin` also holds `commit=de5542d...` and `tree=f6947a8...` (the pin since 2026-12-14) from `INTEGRATION.md` 2.4 step 3, and `tools/precheck` runs the step 5 tree-hash drift check; FieldLab's `kinetic.pin` equals Queen Bee's | Zero differences |
| `GapAdapterHeaderTest` | Every class in `kinetic/gaps` (including `BetaPrompts`, the one-person class that `BetaGuard` uses, 9.8, headed `KINETIC-GAP G42: remove when a pin carries a public KineticTestGuard (request G42)`, `KINETIC-PLAN.md` 25), and the one gap class outside it, KB-55's B1 step `opmodes/beta/QbBeta_55_B1Check` (headed `KINETIC-GAP B1: remove when the pin carries KineticAuto.Options defaultAuto and defaultAlliance (1.10.0)`), starts with `KINETIC-GAP <id>:` and says when it goes: a release (`remove when 1.9.0 lands`, `remove when 1.10.0 lands`), the request it waits on, or `BUILD workaround`; and it names its request in `kinetic-requests.md`. The `SOLO-C` header (`remove when the Phase C re-cut lands`, ARCH 0, request G26) is used only by the `LIBRARY-OPMODE-SAFETY` checklist, which is not a class | All |
| `MatchDefaultsTest` (championship T2, priority A) | FTC keeps static fields alive across OpModes. At every match OpMode `init()` each static that a match reads equals its match default (`MATCH_LOCK` on, competition mode on, tuning from the committed values, no leftover beta or tuning state from an earlier OpMode); every mutable static is named in a reviewed `mutableStatics` allowlist (a source scan fails on any other). Also run by `tools/precheck` | Zero differences; zero unlisted statics |
| `FastPathEqualsSlowPathTest` (championship A9, priority B) | Every hot-loop shortcut (shot-surface lookup vs a direct solve, cached transforms, skipped writes, rotating publish slices) gives the same decision as the slow path on 1,000 seeded cases | Same decisions |
| `DeterminismTest` | The same sim seed run twice in one JVM and once in a new fork gives the same output-log hash; golden log g01 replayed at 10x and at 0.1x wall-clock speed gives the same decisions (Pedro's time sources, ARCH 6.4) | Equal hashes; identical decisions |
| `MatchOpModeCompetitionTest` | In a `MATCH_LOCK` build, `QbAuto` and `QbTeleOp` call `Kinetic.competitionMode(true)` in `init()`; `QbAuto.stop()` never calls `competitionMode(false)`; only `QbTeleOp.stop()`, the pit OpMode `QbPitUnlock`, and KB-55's B1 step `QbBeta_55_B1Check` do (the B1 step clears only the request its own `init()` made, and `MATCH_LOCK` builds refuse it) (counting `KineticPort`) | Exact calls |
| `CompetitionGapSimTest` | Sim: AUTO, its `stop()`, a transition of 0 to 40 s, then TeleOp `init()`; the Kinetic server is never started in that window (`KINETIC-PLAN.md` 19) | Hard |
| `TurretWrapTest` | Setpoints across +/-180 deg (for example from +170 to -170) are unwrapped into -190 to +190 and never command motion through the hard-stop side or the cable wrap; the TURRET control is not `continuous()` | Hard |

### 4.2 `config`

| Test | Checks | Pass |
|---|---|---|
| `QbConfigInvariantsTest` (generated) | Soft limits inside hard stops (turret +/-190 inside +/-200 deg; hood 46 to 79 inside 45 to 80 deg; lift soft limits inside 0 to 150 mm); ratios positive; turret 2.75; start box 452 x 452 x 455.2 mm inside 457.2; turret sweep radius 130.93 of 131.3 mm | All true |
| `PortMapTest` (from `PortDocsTest`) | Every config name and hub port unique; counts per hub within the hub's ports; `docs/ports.md` and the robot config XML equal what `emit.py` writes | No duplicates; golden files equal |
| `ClearanceMapClosedTest` | Every allowed cell's neighbors are allowed or walled; no path from an allowed cell to a forbidden one skips a wall | Closed |
| `QbTuningSpecTest` | Every `@KineticTunable` range contains its default; each has a description with a direction word; limits and geometry set `whileRunning = false` (the annotation is in the pin, `INTEGRATION.md` 1.1; `whileRunning` defaults to true, and false refuses a change, save, or revert while an OpMode is RUNNING, pinned source 7128e3c `KineticTunable.java`); caps at or below the user's ceilings (0.328 g, 0.284 g) | All |
| `TuningShadowTest` | `TuningShadow` has exactly one slot per `QbTuning` field (reflection allowed in tests); a change is detected in the same loop and logged with its loop index | Same field set; change seen in 1 loop |
| `MatchLockTest` | With `MATCH_LOCK` on: SD-card route overrides refused; Kinetic choosers ignored; shot-surface mismatch is WARNING; beta OpModes refuse to start | All four |
| `StatusMarksTest` | Every `QbConfig` value has a status; a "CAD approved" build refuses LAYOUT, CHANGING, and STALE values in safety-critical groups (stops, limits, ports, directions, ratios) | Refused list matches |
| `BindingsTest` | One button per job per mode; every TeleOp action is a hold (or listed as INIT-only); `Kinetic.controls` labels and the booklet table come from the same table | No duplicates; golden sheet equal |

### 4.3 `core`

| Test | Checks | Pass |
|---|---|---|
| `LoopTimerTest` | p50, p95, p99, max on known series; overrun record at more than 40 ms keeps the transaction list | Exact |
| `TxCounterTest` | Counts by kind; reset per loop | Exact |
| `PhaseGuardTest` | An exception in each of the 17 steps drops only that subsystem to safe output, logs once, raises one alert; a drive or Pedro exception switches to sticks-only for the rest of the OpMode | All 17 steps |
| `MailboxStressTest` (`SlowTest` for the long version) | Two threads, 1,000,000 handoffs (10,000 in the fast version); each payload carries its sequence number and a checksum | No torn read, no lost newest result, sequence never goes backward |
| `ComputeWorkerTest` | Priority order (surface rebuild, plan, RK4 verify); a job over its time limit is abandoned and reported; a thrown job reports the throw | As specified in ARCH 5.2 |
| `AlertsTest` | Edge-triggered: one log line on raise, one on clear; levels sorted | Exact |
| `HealthReportTest` | Each ARCH 7.1 example lands in its level with its fix text | All examples |
| `DtGuardTest` (championship A1, priority A; simulator 11.3 item 7) | Every limiter, integrator, and PID term uses the measured `dt` (loop periods 8 to 60 ms in one run give the same settled answer); `dt` is capped at 0.05 s; derivatives re-seed after a 0.15 s gap and log `LONG_GAP`; every time-out runs on the loop clock; every `KineticMechanismControl.update` call uses the explicit-step form `update(pos, vel, batteryV, dtSeconds)` with the **measured, uncapped** `dt` (ARCH 5.1; `ROADMAP.md` 4 item 15), checked through the counting `KineticPort` | Known answers; no fixed-period divide (source scan); no 3-argument `update` call |

### 4.4 `math`

| Test | Checks | Pass |
|---|---|---|
| `AnglesTest` | Wrap to (-pi, pi]; unwrap across +/-pi; difference; the turret's +/-190 deg unwrap (from `TurretWrapTest`); `circularMean` of 179 and -179 deg is 180 deg, never 0 (championship A6, priority A) | Known answers, 1e-12 |
| `Rk4Test` | Harmonic oscillator and exponential decay against closed form; halving dt cuts the error by about 16 (fourth order: ratio 14 to 18) | Within 1e-9 at dt 2 ms over 1 s |
| `InterpTest` | Bilinear on a plane is exact; edges clamp and report "outside" | Exact |
| `MedianTest`, `SlewLimiterTest`, `HysteresisEdgeTest` | Odd and even counts, 3 to 5 samples; slew scaled by `dt`; debounce on both edges | Exact |
| `Kalman3Test` | Against a plain reference implementation (nested loops) for 10,000 seeded random updates | Within 1e-12 |
| `NoAllocMathTest` | `Pose2`, `Vec2`, `Vec3` operations in place allocate 0 bytes | 0 bytes |

### 4.5 `io`, `io/hardware`, `io/replay`

SDK hardware classes such as `DcMotorEx` and `Servo` are interfaces, so the tests use small fakes that record every
call and can throw on demand (no mocking library).

| Test | Checks | Pass |
|---|---|---|
| `CachedMotorTest` | Skip within 0.005 [est] of the last sent value; an exact 0 is always sent the same loop; keep-alive resends one output every 5th loop, round robin; an SDK exception sets `connected = false`, counts the fault, and never throws; during EH quarantine an EH motor skips the call and counts it; after the probe succeeds the output is dirty-marked and sent the next loop (an exact 0 included), and its mode and PIDF are re-queued | All |
| `CachedServoTest`, `CachedCrServoTest` | Same rules (servo threshold 0.001 [est]) | All |
| `SlowWriteQueueTest` | At most one mode, PIDF, or direction change per loop; logged; a stop never waits in the queue | All |
| `I2cScheduleTest` | 10,000 loops: the pacing of ARCH 5.5; no two paced reads share a loop, with the IMU burst excluded (a burst loop holds the burst read and at most one paced read; the routine IMU slot is skipped during a burst; the burst ends 0.5 s [TUNE] after its trigger or with its collect leg); the front REV 2m status poll runs in its slot (loop mod 2 while docking, mod 3 otherwise) and a range read follows only when the status says a new measurement is ready, at most once per measurement period (about 33 ms [VERIFY]); never a read every loop | All |
| `HubBulkTest` | `clearBulkCache` exactly once per loop per hub, before any read; MANUAL mode | Exact |
| `EhLinkWatchTest` | `EH_LOST` when the EH bulk read throws or times out, or every EH encoder and analog value is bit-identical for 5 loops while an EH motor is commanded above the threshold; no false alarm with the robot still and nothing commanded; then QUARANTINE: no EH transaction except one probe bulk read every 0.5 s; a good probe ends it only after every EH output is dirty-marked and every mode, PIDF, and PWM-enable is re-queued | All |
| `HardwarePartsTest` | Any missing device builds a no-op IO and a health finding; INIT never throws | All 16 IOs missing one at a time |
| `WallSensorScalingTest` | goBILDA analog: mm = V / 3.3 x 1000 [VERIFY full scale]; REV 2m through the driver's mm | Known answers |
| `TurretCountsTest` | 8,192 x 2.75 = 22,528 counts per turret turn = 62.578 per deg [VERIFY for the V2]; the ratio is applied only in `Turret` | Exact |
| `LiftCountsTest` | 4.81 counts per mm [VERIFY] | Exact to the config value |
| `ReplayPartsTest` | A logged loop fills every Inputs class; outputs are recorded, not sent | Bit for bit |

### 4.6 `subsystems`

| Test | Checks | Pass |
|---|---|---|
| `TurretTest` | Field lock: with the robot turning at 90 deg/s, the turret setpoint turns at -90 deg/s plus the bearing rate; taper to 90 deg/s or less within 30 deg of a soft limit; never past +/-190 | Within 0.1 deg |
| `ShooterTest` | Hood map from feedback; flywheel speed from the solver, not a table; `atSpeedBand` behavior | Known answers |
| `LiftTest` | Trapezoid profile; STATIC gravity feedforward; stops at soft limits | Known answers |
| `IndexerTest` | S1 type, S2 edges, gate outputs | Scripted cases |
| `IntakeTest`, `ShovelTest` | The visor and shovel interlocks: the v1 rules (the visor moves only with the shovel STOWED; the shovel only with the visor CLOSED) until SHOVEL-SPEC-v2 settles the visor [WAIT SHOVEL-SPEC-v2]; the shovel is never commanded as a floor intake | Both interlocks |
| `WallSensorsTest` (from `WallRangingTest`) | Median of 3 to 5; sample times kept; `BLOCKED` flag | Known answers |
| `VisionTest` (from `LimelightTrackerTest`) | Frames carry capture times; a duplicate frame is not used twice | Exact |
| `LedsTest` | Priority order; pattern change at most 5 Hz (R202) | Exact |

### 4.7 `localization`

| Test | Checks | Pass |
|---|---|---|
| `TagUpdateGeometryTest` (from `LimelightGeometryTest`) | The camera pose from robot pose, turret angle, lift height, lens offset (95.0 or 100 mm, a config value), 36 deg pitch, portrait roll, for turret -190 to +190 deg in 10 deg steps and lift 0, 75, 150 mm | Recovers a known robot pose within 1 mm and 0.05 deg with exact inputs |
| `TagUpdateGatesTest` | Each `RejectReason` alone rejects, in the order and with the names of `LOCALIZATION.md` 8.6 (for example `NO_TAGS`, `DUPLICATE`, `STALE` over 100 ms [est], `CAMERA_POSE_UNKNOWN`, `TURNING_TOO_FAST` over 90 deg/s [est], `TURRET_MOVING_TOO_FAST`, `TAG_ON_MOVING_CELL`), then the estimator's gates of `LOCALIZATION.md` 7.4 (JUMP 0.30 m with recovery after 3 agreeing frames); the rate gates use the **maximum** rate over the exposure-plus-latency window (championship L4, priority A) | Each reason alone, named in the log |
| `TagSolverCollinearTest` (championship L12, priority A) | The collinear CELL tag row seen from 3 m with a 1 deg pitch error and the loosest prior: the solve stays inside `LOCALIZATION.md` 8.5's error table or refuses with a named reason | In band or refused |
| `FusionTruthScoreTest` (`SimTest`; simulator 11.5 item 5) | Over the 6.13 fusion scenarios: absolute trajectory error (ATE) and the pose error at each shot's release; NEES averages near 3 (the band of `PoseUncertaintyTest`); a confusion matrix for every reject reason (rejected-but-good and accepted-but-bad, scored against `SimWorld` truth) is written to the report | ATE and shot-pose bands per scenario (6.13); accepted-but-bad 1% or fewer per reason [est] |
| `CaptureTimeTest` (from `PoseHistoryTest`) | A fix taken 60 ms ago while the robot turned at 180 deg/s and the turret at 300 deg/s uses the poses at capture time | Error under 2 mm and 0.1 deg vs truth |
| `WallUpdateTest` | 1-axis update along the wall normal; ray within 15 deg of square [est]; predicted ray must not hit the HIVE, a FLOWER, or a robot; residual gate +/-30 mm; much shorter reading is `BLOCKED`; inside the clean range (253 mm front, left, right; 280 mm rear) | Each gate alone |
| `ContactAnchorsTest` (kept) | Strong 1-axis update only when the drive stalls against a known contact (start wall, FLOWER dock stop) | Kept cases plus the dock stop |
| `PoseUncertaintyTest` and `RangeLayerTest` (from `OdometryCorrectionTest`; `LOCALIZATION.md` 18.1) | Process noise grows with distance and angle, not time (a still robot's covariance does not grow); consistency: over 500 seeded sim runs the average normalized estimation error squared (NEES, 3 states) lies in 3 +/- 1.96 x sqrt(6 / 500), that is **2.79 to 3.21** [calc] | In band |
| `PoseViewsTest` | Pedro's view changes at most about 2 in/s and 5 deg/s [est] times `dt`, at any loop period from 10 to 60 ms; the solver's view is unslewed | Exact bound |
| `EstimatorWiringTest`, `ModeCompareTest` | The real pinned `KineticPoseEstimator` fed `T o odo` and Queen Bee's tag poses: JUMP recovery after 3 frames, XY-mode heading left alone, no double count when a range update and a fold meet; SHADOW and APPLY best poses within 1 mm and 0.05 deg on sim seeds and golden logs (`LOCALIZATION.md` 12.3). **Time stamps:** every `addOdometry` and `addVision` call passes a time from Queen Bee's one clock (a logged input), never `System.nanoTime()`. `INTEGRATION.md` 4.1 says "the estimator uses `System.nanoTime()`"; in the pinned source that is the caller's argument (`addOdometry(x, y, h, long nanoTime)`, pinned source 7128e3c `KineticPoseEstimator.java`; the Javadoc examples pass `System.nanoTime()`), so replay stays bit for bit | Both; the same corrections when the replay runs at 10x and 0.1x wall speed |
| `ConsistencyGateTest` (simulator 11.5 item 6) | The Mahalanobis form: wall and contact updates are rejected as `INCONSISTENT` above chi-square 9.0 (1 value) or 11.8 (2 values) (`LOCALIZATION.md` 7.4); a tag fix's `d2` is logged for `DriftMeter` and never rejects, so the estimator's 3-frame JUMP recovery still runs | Both behaviors |
| `ImuCrossCheckTest` | The StarterBot switch rule: 5 deg plus 3% of the turn | Known cases |
| Auto-spin guards (2026-12-14; `LOCALIZATION.md` 6.6 and 18.1): `GyroGuardTest`, `NoStrayGyroZeroTest`, `PinpointSetupTest`, `OdometryGuardTest`, `StartAssertTest`, `HeadingGateTest`, `SpinWatchdogTest`, and the seed-check and IMU-health cases of `HeadingCheckTest` | No gyro zero while the pods or the IMU move; drift re-zero and refuse; no stray zero call anywhere; settings read back twice; CRC only on firmware 3+; every odometry refusal alone and the 5-in-a-row and 6-of-20 rules; START reads first and never moves on the assert loop; the heading gate holds with exactly 0 drive power; a slow 2 deg/s drift trips the seed check; an unhealthy IMU is never followed; the watchdog never trips on a planned turn | All hard |

### 4.8 `shot`

Equations used by the known-answer tests (SI units, field frame, z up):

- No air: `z(x) = x tan(a) - g x^2 / (2 v^2 cos^2(a))`, with g = 9.80665 m/s^2.
- Drag and Magnus (ARCH 9.1, `SHOT-PHYSICS.md` 6.1): `dv/dt = -g z_hat - k Cd |v| v + k CL |v| (w_hat x v)`,
  `k = rho A / (2 m)`, `A = pi d^2 / 4`, rho = 1.204 kg/m^3 at sea level and 20 C [est per event].
- Terminal speed: `v_t = sqrt(2 m g / (rho Cd A))`. For the planning POLLEN (m 0.025 kg, d 0.071 m, Cd 0.50):
  A = 3.959e-3 m^2, v_t = sqrt(0.4903 / 2.383e-3) = **14.3 m/s** [calc].
- Dual-wheel launch (FRC 449, `SHOT-PHYSICS.md` 5.2): `V = w_f (r1 + G r2) / 2`,
  `r_b w_b = w_f (r1 - G r2) / 2`, and the wheel speed after the shot from the momentum equation there.
- Moving shot (ARCH 9.1): `u_s = u_g - v_launch`, `v_launch = v_robot + yaw_rate x r_exit + psiDot x (P - turretAxis)`
  (the turret axis is at x = -100 mm, so yaw adds about 0.1 m/s per rad/s; the turret-rate lever term is about
  0.11 m/s at 5 rad/s, `SHOT-PHYSICS.md` 10.1, as large as a slow drive).
- Fire gate: `C = 100 x (c_1 c_2 ... c_n)^(1/n)`, each `c_i` in [0, 1], so any zero term blocks.

| Test | Checks | Pass |
|---|---|---|
| `FlightModelNoAirTest` | Cd = CL = 0 matches the no-air equation (RK4 is exact for a quadratic path) | Within 0.01 mm over 4 m |
| `FlightModelTerminalTest` | A drop with drag approaches v_t | Within 0.5% after 10 s |
| `FlightModelEnergyTest` | With drag, total mechanical energy falls every step; CL = 0 with spin equals drag only | Monotone; equal to 1e-12 |
| `FlightModelStepTest` | 5 ms (the per-loop check's step) vs 0.5 ms steps at the CELL plane for 50 shots across the surface | Within 0.5 mm |
| `FlightModelSensitivityTest` (`SHOT-PHYSICS.md` 4.3, two columns) | 140 in POLLEN shot at 49 deg (7.40 m/s): +1% exit speed moves the ball +5.90 cm at the CELL; +1 deg +1.37 cm; Cd 0.50 to 0.40 +9.14 cm. The design shot at 52.1 deg (`SHOT-PHYSICS.md` 9.4 row: 7.37 m/s): +1% +6.75 cm; Cd 0.40 +10.9 cm; +1 deg -0.35 cm; -1 deg -0.29 cm | Within 10% of each number |
| `LaunchModelTest` | Fixture inputs of `SHOT-PHYSICS.md` 5.2 (2,454 rpm, Iw 3.05e-4 kg m^2, G 1.35): POLLEN from rest 8.8% wheel drop and 8.02 m/s; NECTAR from rest 14.2% and 7.54 m/s; POLLEN fed at 3.9 m/s 4.9% and 8.36 m/s (`SHOT-PHYSICS.md` 20); plus an 18T row (G 1.20, decision S3) from `docs/design/tools/s3_pulley.json` (`SHOT-PHYSICS.md` 5.8) | Within 1% (fixture values, not the live config) |
| `LaunchEnergyPropertyTest` | 1,000 seeded cases. **From rest** (V_i = 0): the ball's gained energy is at most 50% of the energy the wheels lose (the 449 result; about 0.48 POLLEN and 0.46 NECTAR at the fixture). **Fed** (V_i = the feed speed, about 3.9 m/s): the 50% bound does not apply (the fixture gives 0.69 to 0.71); the ball's gain never exceeds the wheels' loss | Rest: never above 50%. Fed: never above 100%, fixture within 0.69 to 0.71 |
| `ShotSurfaceAccuracyTest` | 1,000 seeded points inside the grid and the descent window: surface lookup (cubic in elevation) vs a direct 5 ms RK4 run at the looked-up speed (the one gate of `SHOT-PHYSICS.md` 8.4) | Height error at the aim point p99 2 mm or less, max 5 mm or less; if it fails above 65 deg, the fallback 0.5 deg grid with the same gate |
| `ShotSurfaceShapeTest` | Needed speed rises with range at fixed elevation; feasible cells cover 1.0 to 3.5 m for lift low and raised, both pieces; the one grid (`SHOT-PHYSICS.md` 8.1: range 0.60 to 4.40 m by 0.05, dz 0.70 to 1.20 m by 0.05, elevation 15 to 85 deg by 1, cubic in elevation); a chunked build cancelled between rows gives the same CRC | All |
| `ShotSurfaceHashTest` | The header stores every input value and their hash; the solver uses the stored values; a mismatch at INIT posts a rebuild in practice and is a WARNING under `MATCH_LOCK` (ARCH 9.3) | All three |
| `MovingShotGalileanTest` | 200 cases (range 1.0 to 3.5 m; robot speed 0 to 1.5 m/s in 8 directions; yaw rate -90 to +90 deg/s): fly `u_s + v_launch` from the predicted release point in the field frame | Crosses the CELL plane within 10 mm of the aim point (no noise) |
| `MovingShotNewtonCrossCheckTest` | Vector solve vs the flight-time Newton iteration (kept only here, ARCH 9.1) | Within 1 cm (ARCH 18) |
| `MovingShotFeasibilityTest` | Hood outside 45 to 80 deg, wheel outside its range, turret past a soft limit, entry angle below the minimum: each alone gives `NO_SOLUTION` with the failing limit named | Each case |
| `ReleasePredictionTest` | Release at t + read-to-write time (the logged input `Inputs.timing.readToWriteS`, the median of earlier loops, never a live `LoopTimer` read) + command-to-release delay, using velocity and acceleration | Within 1 mm of the scripted truth |
| `FireGateTest` | Each `FireReason` (every one in ARCH 9.4, with its sub-reason) alone blocks and is logged; the geometric mean; `HOLD_FIRE` always wins; `RULE_LOCK` before 1:00 + 1.0 s for the FLOWER lob; an UNKNOWN ball fires only when both piece checks pass; the preset hand shot (D-pad up in AUTO_SCORE and AIM_ASSIST, RT in MANUAL, `PORT-MAP.md` 6.2) skips only `NO_RECENT_FIX`, with a Driver Station warning, while decision 12 keeps that default [VERIFY with the user] | Each reason alone |
| `CameraRelativeAimTest` | With the fused pose untrusted and our HIVE's tags in view, aim from the turret-aware tag-to-aim vector; **both aim paths reach the same aim point**: the tag-to-aim offset is derived from `HiveModel` (`SHOT-PHYSICS.md` 7.4), not the tag-to-centroid offset, for default and changed `hive.aimZ` and `AIM_BIAS_LONG_M`; the gate needs the higher confidence | Same aim point within 1 mm; aim within 0.5 deg of truth; threshold used |
| `ShotTrimTest` | Trims are bounded, rate-limited, logged, keyed by piece, lift state, and range bin, frozen under `MATCH_LOCK`; **applied exactly once**: the command divides the speed by (1 + trimV) and subtracts trimPsi from the launch heading, the check multiplies and adds; on a truth robot 2% fast and 0.5 deg left, the trimmed check's predicted crossing equals the truth crossing | Bound and log; 1 mm |
| `ShotSimValidationTest` V8 | The launch reduction alone: the reduced model (eta0, eta1, eta2 with the feed-speed term, fitted on truth shots over the P3 matrix, both lift states) vs FRC 449's truth launch with the feed speed (`SHOT-PHYSICS.md` 16.2) | Height at the CELL within 3 mm mean, 10 mm worst [TUNE] |
| `ShotArcTest` | 60 points, equally spaced in time from release to the CELL plane (or the floor on a miss); each point matches `FlightModel` | Within 1 mm |
| `ShotRefusalTest` (house style) | Out-of-range shots are refused, not clamped | All cases |
| `FireGateSourceLossTest` (championship S6, priority A) | Every sensor-fed fire-gate term refuses when its source is stale (fix age, wheel speed, turret angle, hood feedback, IMU tilt and rate, S2); the wheel term reads the velocity observer, never the setpoint; `TILTED` and `ROCKING` fail closed when the IMU is silent or the rate window is empty (S1, S2) | Each source alone refuses |
| `FireOverrideScopeTest` (championship S6, priority A) | Each override (preset hand shot, hold-fire, test overrides) clears exactly one named `FireReason` and nothing else | Exactly one reason each |
| `DriftLeadAgreementTest` (championship S5, priority A) | The vector moving-shot method and the "table plus drift-time lead" fallback (MANUAL on the move, lane mode) agree at 0.5 m/s sideways | Within 1 cm at the CELL |
| `TurretRateFeedforwardTest` (championship S7, priority A) | The turret rate feedforward from the **turret point's** velocity against a numeric derivative of the bearing, spinning in place and while driving | Within 1% of the numeric derivative |
| `ShotPolynomialCrossCheckTest` (championship S13, priority B) | The shot surface against a 6-term polynomial in (range, radial speed) fitted to it; the polynomial stays as the load-failure fallback | Fallback within the `ShotSurfaceAccuracyTest` band, or refused |

### 4.9 `game`

| Test | Checks | Pass |
|---|---|---|
| `FieldFramesTest` | Known answers, synthetic (not field dimensions): field-center frame to team frame, -1700.0 mm with half size 1800.0 mm gives 100.0 mm, and 254.0 mm = 10.0 in; the `FieldConfig` red-wall FLOWER flips onto the blue-wall one; the red audience CELL aim point from `FieldConfig` (the aim point is `hive.aimZ` and `hive.aimOut`, `SHOT-PHYSICS.md` 7.1, and pinned in `FlowerTargetTest` and `ShotTargetTest`); center line x = S/2; Kinetic's frames as `INTEGRATION.md` 4.1 states them (`pedro` 0 to 144 in, origin at the red-wall and audience corner; `ftc` -72 to 72 in, origin at the center, +x toward the audience, +y from red toward blue; `x_p = y_f + 72`, `y_p = 72 - x_f`, `h_p = h_f - 90 deg`) pinned as written, beside Queen Bee's own team-to-`ftc` conversion with the half width S/2; the test records the difference per axis between the two (zero only while S is the nominal 144 in), so Queen Bee never publishes an `ftc`-tagged pose or asks Kinetic to convert one (`KineticSetupTest` checks the frame is set to `pedro` once, before any pose, and that no pose topic names another frame). Pedro's own field origin against the real wall face [VERIFY from Pedro's docs]; never Pedro's 72 in converter (Kinetic risk R2) | Within 0.001 in |
| `RouteFlipTest` | `(S - x, S - y, h + 180)`, S = `FieldFrames.SIZE_IN`: synthetic (10, 20) maps to (S - 10, S - 20); the red-wall FLOWER maps to the blue-wall FLOWER (`FieldConfig`) | Exact |
| `MatchClockTest` | AUTO 30 s, transition 8 s, TeleOp 120 s; the 1:00 lock at TeleOp 60 s + 1.0 s [est margin]; the 0:20 cue | Exact |
| `HiveModelTest` | Tip at 8 POLLEN-equivalents, NECTAR = 5/3 [VERIFY]; the starting up CELL (3 NECTAR) tips on the 3rd POLLEN; the up side flips after a tip; fall window 1.0 s [est] | Each case of the tip model in `AUTO-PLANNER.md` 4.2 |
| `TagMapTest` (kept) | Tag poses per tilt state load from `data/fieldlab.json`; up and down row tag centers from `hive.tagRowUp` and `hive.tagRowDown` (manual-derived defaults, `LOCALIZATION.md` 3.2 and 8.1) [MEASURE; replaced by FieldLab numbers] | Loaded; rows told apart |
| `RuleGuardsTest` | G402 margin 0.5 in from x = S/2 in AUTO; G403 no powered motion in the transition; G404 all stopped at 0:00; G407 4 balls including a lifted FLOWER stack; G408 opponent NECTAR; G409 fall window; G410; G417 own up CELL only; G418 POLLEN only, bottom only | Each rule's scripted violation is refused |
| `ScoreModelTest` | Table 10-2 values (LEAVE 3, PARK 5, TIP 20, 2 per element left in an up CELL, Bottom NECTAR Bonus 5, owned FLOWER 2 each, GARDEN 1 each, MINOR 5, MAJOR 20); RP thresholds 16, 4, 7 as config | Exact |
| `BallQueueTest` | Up to 4 typed balls in physical order; UNKNOWN kept when S1 missed | Exact |

### 4.10 `superstructure`

| Test | Checks | Pass |
|---|---|---|
| `GoalPriorityTest` | Rule stops beat the TeleOp forced park (decision U2), which beats every driver goal and assist; then jam handling beats SCORE beats PARK beats FLOWER beats COLLECT; the turret re-home (decision A5) takes only the turret; a released hold falls back to the mode default the same loop | Exact |
| `IndexMachineTest` (from `IndexerLogicTest`, `BallCounterTest`, `CountSafetyTest`) | S2 is the count authority; S1 types only; a POLLEN at 2.89 m/s seen for 0 or 1 loops still counts by S2; **typing recovery:** TYPING slows the indexer to `TYPE_SPEED` while a ball crosses S1, and a second S1 sample is taken when the ball stops at P1; a ball still UNKNOWN is fired only when both piece checks pass; 4 held stops the intake and closes the mouth (G407); REJECT on opponent NECTAR; JAM_CLEAR on a `JamWatch` JAM (both sources, or one source escalated; `JamRedundancyTest`) | All cases |
| `GateCrankTest` | Open-loop phase from the calibrated rate; re-phase on each S2 edge to the measured release angle; timeout at 1.5 x nominal (0.525 s POLLEN, 0.75 s NECTAR [est]) marks the shot suspect; recovery: finish the turn slowly, then reverse the indexer briefly and retry once, then `GATE_FAULT`; unknown phase after a restart uses a longer first timeout (2 x [est]) | Each step in order |
| `AimMachineTest` | TRACKING only with a valid turret zero and a ball held (or SCORE asked); READY only when turret, hood, wheel, and lift are inside their bands | All |
| `FireMachineTest` (from `FireControlTest`) | One gate turn per ball; shot marked by the S2 edge plus the wheel dip; RECOVER waits for the wheel band; ABORT the moment the gate fails | All |
| `ShovelMachineTest` | Refuses unless 0 balls held; refuses any target that is not a FLOWER (shovel v2 is FLOWER only, never a floor scoop, ARCH 10.2); DOCK hands `DockController` the dock target; INSERT and DRAIN move through the poses from `QbConfig`, and DRAIN waits for S2 counts; no pose is commanded outside its `QbConfig` limits, the tuning D-pad included; RETRACT; FAULT on a feedback mismatch. Poses, limits, and the no-start recovery are [WAIT SHOVEL-SPEC-v2]: until the spec exists the test runs on placeholder poses, and the v1 cases (INSERT on its stop, the 10 deg drain tilt tunable 4 to 16, `DRAIN_TILT_MAX_DEG`) are retired | All |
| `LiftMachineTest` (from `LiftLogicTest`) | Moves only with the shovel stowed and no ball between S2 and the wheels; ZERO_UNKNOWN and REZERO after START only | All |
| `InterlocksTest` | Each row of ARCH 10.4 alone refuses and names itself | Each row |
| `FaultRangeTest` (championship A2, priority A) | A mechanism reading past its hard stop plus the margin (ARCH 7.2: lift under -5 mm or over 155 mm, turret past +/-203 deg, hood or shovel feedback outside its stop band [TUNE]) latches `FAULT_RANGE`: output 0 the same loop, its goals refused, one alert; the latch clears only by a re-home after START or the next INIT confirm, never by the reading coming back | Each mechanism; latch holds after the reading returns |
| `ClearanceFuzzTest` | 10,000 seeded random request sequences, 500 loops each, mid-move interrupts, a stepped clock: no output ever enters a forbidden `ClearanceMap` cell; every legal move pair completes | Zero violations |
| `TurretZeroTest` | Offset stored, never an encoder write; a raw jump to about 0 while still (by command and last velocity), with the last raw count known, is **repaired** (offset minus the last raw count, zero stays VALID, `ZERO_REPAIRED` logged); a jump while moving, or with no last raw count, marks INVALID; no false alarm when the turret moves through raw 0 fast; the hand-off is accepted only if the first TeleOp raw count is within `HANDOFF_RAW_TOL` of the stored last raw count, else INVALID (and repaired if the new raw count is about 0); the static hand-off expires after 30 s | All |
| `TurretRehomeTest` (from `TurretHomingTest`; decision A5, 2026-12-12) | Always on after START, never in INIT. **Waits** while a volley runs or a shot is pending (`FireMachine` not IDLE, the gate crank not closed, a ball between S2 and the wheels, a feed granted), while the shovel is out or the lift is outside the full-sweep band, and in G403 or after 0:00; nothing turns the turret while it waits. **Seeks** the -200 deg stop (never +200) with the power at most `REHOME_POWER_MAX` 0.2: fast (about 120 deg/s) to within 20 deg of the stop when the last angle is trusted to +/-10 deg, then about 20 deg/s; slow all the way with no known angle. **Detects** the stop: under 30 counts in 0.15 s with power applied, after 0.2 s of motion, held 0.15 s; a stall more than 15 deg from the predicted stop gives `REHOME_SUSPECT` and one retry. **Sets** the offset from -200.0 deg (plus the measured press-in), clears the turret's `FAULT_RANGE`, presses no longer than the debounce plus one loop, and **backs off** to -185 deg. **Verifies**: a tag yaw residual over 3 deg within 5 s gives `REHOME_MISMATCH` and one more try; 2 failed tries give `REHOME_FAULT` (INVALID for the OpMode, Driver Station line). Shots refused (`ZERO_INVALID`) and the LED orange slow from INVALID until RESUME; a G403 or G404 stop or a CH reset mid-seek returns it to WAIT_SAFE; timeout per try from `TimingModel` (about 5 s worst with a known angle, about 21 s with none) plus 1 s | All |
| `JamRedundancyTest` (decision J1, 2026-12-12; `ARCHITECTURE.md` 7.2) | For each EH motor, on scripted inputs: encoder slow and the over-current bit set for 0.25 s = JAM that loop (reverse burst at most `UNJAM_MAX_POWER` 0.5, fault after 3); encoder slow with the bit armed and clear = SUSPECT_ENC, logged, handled as a JAM at 0.75 s; encoder slow with the bit not armed (command too low to trip it) = JAM by the encoder at 0.25 s, logged `JAM_ENC_LOW_POWER`, no disagreement; the bit set with the motor at speed = SUSPECT_CUR, no reverse, `OVERLOAD` power cap at 1.0 s; the bit ignored for 0.3 s after a command step and during flywheel spin-up; 3 one-source episodes in an OpMode raise `JAM_SENSOR_DISAGREE` naming the motor and source; a bit set for 1 s at command 0 gives `OVERCURRENT_STUCK` and the encoder alone after it; no decision while the EH is quarantined; zero allocation per loop | All cases; hard |
| `DegradedModesTest` | For each of the 16 IOs missing or faulted: the allowed goals match ARCH 7.2; 1,000 loops with no exception | All 16 |
| `WaitsHaveTimeoutsTest` | Every state that waits names a timeout constant (a table scan) | All states |
| `InitNoMotionTest` | Over a whole INIT in the sim, steps 9 to 13 send only zero drive power, the LED, and slow writes | Zero other writes |

### 4.11 `drive`

| Test | Checks | Pass |
|---|---|---|
| `AccelCapsTest` (from `AccelLimiterTest`) | 0.328 g = 3.217 m/s^2 (126.6 in/s^2) lift down and 0.284 g = 2.785 m/s^2 (109.7 in/s^2) lift up [calc]; keyed to the measured lift height, using the more careful of measured and target; applied last; **on in AUTO and TeleOp by default** (only a decision-8 relax changes AUTO); as a robot-frame box (championship D2, priority A): front, rear, left, and right limits per lift band from the CAD center of mass and wheel contacts, then the traction cap, with the known answer that a hard left acceleration tips over the right wheels | Sim step-response peak within cap + 5%; box known answers exact |
| `MecanumMathTest` | Wheel mixing with the real wheel positions (front x +65, rear x -160, y +/-188 mm); a pure turn spins about (-47.5, 0) mm | Known answers |
| `TeleOpDriveMixerTest` | Field- and robot-centric; slow mode | Known answers |
| `StickTakeoverTest` | A stick over 60% for 0.15 s takes over from any assist | Exact |
| `DriveToPoseTest` (from `GoToPose`) | Approach angle plus straight-in radius | Ends within 0.5 in and 1 deg in the sim |
| `DockControllerTest` | Last 80 mm at 0.2 to 0.25 m/s; lateral +/-10 mm; yaw +/-2 deg; depth from the frame stop and `wallFront` | 100 seeded sim docks all inside the window [est] |
| `PedroBridgeTest` | Single drive owner; sticks-only fallback after a Pedro exception; the Kinetic Pedro adapter at about 10 Hz and never in competition mode | All |
| `FollowerSyncTest` (house style) | Pedro constants and `kinetic.project.json` agree with `QbConfig` geometry | Equal |
| `DriveNanGuardTest` (2026-12-14, `LOCALIZATION.md` 6.6.3) | A NaN or infinite power from the Pedro shim or any assist is written as 0 with one `DRIVE_NAN` line; Pedro's `CachedMotor` would otherwise keep the last power | Exact |

### 4.12 `auto/plan`

| Test | Checks | Pass |
|---|---|---|
| `TaskScorerTest` | Points per second from the value model (first AUTO cell about 6.7 points per POLLEN; later tips 2.5 per POLLEN and about 4.2 per NECTAR; 2 per ball left in the final up CELL) times the success chance | Known answers |
| `HorizonSearchDeterminismTest` | The same input 1,000 times, and with the candidate list shuffled, gives the same plan; ties go by the fixed task order | Identical |
| `HorizonSearchLegalEndTest` | Every returned plan can reach LEAVE and PARK by 30 s with the park margin; G402, G407, G408, G410 hard | 10,000 seeded world states |
| `PlannerFallbackTest` | No fresh plan 150 ms after a task ends, or a thrown job: score what is held then park, or the Mode 2 next step; the decision is a function of logged inputs | Same decision in replay |
| `StaleResultTest` | A result older than the newest request of its kind, or whose **predicted end pose** (the pose it was planned from) is more than `STALE_POSE_IN` 4 in from the live pose when used, is dropped | Both |
| `TimingModelTest` | Leg times plus spin-up, about 0.35 s per ball at the gate, about 3.1 s per FLOWER; turret repair 0 s, re-home from a known angle (fast then slow, detect, back off: about 5 s from +190 deg) and with none (about 21 s) | Known answers |
| `FlowerFlagsTest` (the user's decisions of 2026-12-12) | `FLOWER_PULL_ENABLED` and `FLOWER_LOB_ENABLED` default true; with the shovel bench gate or the lob bench gate not recorded in `measured.json`, FLOWER_PULL or FLOWER_NECTAR stays off the menu with a named reason, and the Mode 2 FLOWER tails are marked off; the last-60 s pull ban holds (`ENDGAME_PULL_OK` false) | All cases |
| `EndgameFlowerGoldenTest` (decision DEC-12, risk-aware; the endgame FLOWER planner, kept off the public repo) | A fixed sample of the planner's scenario rows (load, FLOWER states, near class, start, time left, threat, switch level) gives the expected plan from `EndgameAdvisor` | Exact plan per row |
| `EndgameFlowerInvariantTest` (the endgame FLOWER planner) | The reference model's invariants as property tests over seeded scenarios: never more than 4 controlled; no FLOWER entry before the unlock by the later anchor; the last lob by its deadline; no lob near a HIVE; PARK inside the budget whenever reachable; strict room for every entry; no lob into an UNKNOWN or FULL FLOWER; switch compliance; an opponent NECTAR never launched | Zero violations |
| `PartnerModelTest` | INIT answers; presets P0 to P5; the timing data of generic routes M2-30 and M2-31 (`partnerTipS`, lanes, `partnerParkSpot`, `partnerParkByS`, `noEighthBallBeforeS`): the ball that would make the 8th is never fired before `noEighthBallBeforeS`, our PARK waits for `partnerParkByS`; no team name in any preset | Loaded; both rules |
| `LegTableTest` | `legs.bin` hash checked at INIT; a mismatch is a WARNING and Mode 2 still runs | Both |
| `StuckRatioTest` (championship P1, priority A) | Beside the absolute stall rule, a ratio block test: `v_meas / v_plan <= 0.45` for 0.15 s while `v_plan >= 8 in/s`, mid-leg only, ends the leg as stuck; no trip at a leg's start or end | Scripted cases |
| `TaskTimeBoxTest` (championship P4, priority A) | Each task's time box is `min(cap, latestStart - now - T_after)`; when a park can no longer finish, the robot stops where LEAVE is legal | 10,000 seeded world states |

### 4.13 `auto/routes`

| Test | Checks | Pass |
|---|---|---|
| `RouteLibraryTest` (from `RouteCatalogTest`) | Every ported route (10, 11, the 32 pattern, 5, 3, the 18 and 12 patterns, 28, 26, and the generic partner-timed M2-30 and M2-31 run against their timing data), both alliances: `RouteValidator` (start box G304, G402 margin, G407 count, park by 30 s with margin, a timeout on every camera-decided wait) and `RouteAnalysis` (time and score) | All valid |
| `RouteSimTest` (`SimTest`) | Each route, both alliances, 5 seeds: LEAVE always; PARK in every seed; no G402 crossing | All seeds |
| `RouteHashTest` | Under `MATCH_LOCK` only the APK copy is used; a route whose hash differs from the committed one refuses to arm | Both |

### 4.14 `auto/exec`, `auto/paths`

| Test | Checks | Pass |
|---|---|---|
| `TaskExecutorTest` | Ticks `KineticCommands` trees in step 7 with `setClock` driven by Queen Bee's clock; a failed step is skipped and the route still LEAVEs and PARKs; hard stop at 30 s | Scripted routes |
| `CommandTickAllocTest` | Bytes per tick of a `KineticCommands` tree. The final files give no figure for command trees (`INTEGRATION.md` 1.3 names only `KineticMechanismControl.update`, about 200 bytes per call, and `KineticAutoOpMode`'s per-loop `String.format`, which Queen Bee does not use because it runs `KineticAuto` from its own OpMode, `ROADMAP.md` 4 item 3), so this test measures it; if over 0, the small Queen Bee command core replaces it (ARCH 11.1) | Measured and recorded |
| `TaskEndingTest` (championship T1, priority A) | Every way an AUTO task can end (done, time box, stuck, cancelled by the planner, cancelled by a new plan, the 30 s hard stop, and OpMode STOP) runs the task's end step exactly once, releases its latches, and leaves outputs at their safe values; STOP in the middle of each task included (the latch bug of the research) | Every ending, every task |
| `MotionExitsTest` (championship P3, priority A) | Every motion has three exits (arrived for N ms, time box, stuck) and logs which one ended it; every leaf command names a timeout (extends `WaitsHaveTimeoutsTest` to command leaves) | All leaves |
| `QbCommandsTest` | Each of the seven named commands of `AUTO-PLANNER.md` 13.2 (`qb.shoot`, `qb.collectGarden`, `qb.collectSpill`, `qb.flowerPull`, `qb.waitTip`, `qb.park`, `qb.hide`) registers once as a shared INIT-built instance and maps to one goal | All |
| `AutoSelectorTest` | Refuses to arm with a route error, a missing camera for a camera-decided route, an unready Pinpoint, or an invalid turret zero; never reads a Kinetic chooser | Each refusal |
| `HandoffTest` | Pose, turret offset and zero state, lift zero, **the last raw turret and lift counts**, held balls, gate phase, alliance; written every loop (no `stop()` needed); pose expiry 30 s, **no time expiry for the turret offset** while the raw count is continuous; at TeleOp INIT the zero is dropped only on reset evidence (a raw count near 0 when the stored one was not, or a jump over 25,000 counts); a 2 deg relaxation keeps it VALID; the lift zero follows the same rule | All fields; every rule |
| `KineticToPedroTest` (BUILD, request G3) | Kinetic cubic paths to Pedro chains: endpoints exact; shape error (largest distance between 200 samples of each) 0.25 in or less [est]; heading targets kept | All legs in `legs.bin` and 100 seeded live paths |
| `LegLibraryTest` | Every leg passes `KineticCollision` checks with the G402 keep-out; the cache covers every node pair the routes and the planner use | All |
| `PathServiceTest` | A live re-plan with the partner as a `KineticKeepOut.circle` never enters the circle or crosses the center line; the same request gives the same path; a failed or slow call falls back to the cached leg; two instances on two threads match a single-thread golden (a re-pin check of Kinetic's G22 thread statement, `REQUESTS.md`; the worker relies on the statement, so a failure here blocks the re-pin) | All |
| `KpathParseTest` | Every committed `.kpath` parses with `KineticPath.parse` and checks clean | All files |

### 4.15 `teleop`

| Test | Checks | Pass |
|---|---|---|
| `ModePickerTest` (from `ModeSelectorTest`) | A 1 s hold in INIT picks the mode [VERIFY with the user]; shown on the Driver Station and the LED | Exact |
| `AutoScoreTest` | In AUTO_SCORE the robot fires only when `FireGate` passes; the hold-fire button (LS press or D-pad left [VERIFY with the user]) vetoes; FLOWER, park, and eject holds also veto | All |
| `AimAssistTest` | Fires only while RT is held and the hard gates pass | All |
| `AssistsTest` | RT lane, LT FLOWER, D-pad park, with stick takeover (except the forced park) | All |
| `ForcedParkTest` (decision U2, 2026-12-12; `AUTO-PLANNER.md` 12.3 and 21) | Endgame cue at 1:00 by the earlier clock anchor; `forcedStart` and `cueStart` against hand values (lift up or down, shovel out, a FLOWER pull mid-drain); the PARK NOW cue 3 s before; the takeover on the right loop; the sticks, RT, LT, D-pad down, and picker presses ignored after it, while the rule stops, jam holds, reverse buttons, and HOLD FIRE still act; lift down and shovel stowed before the drive; the spot pick (picker target, partner spot skipped, occupied and ball-covered spots skipped, `ParkSpotSearch` last); RETARGET on a blocked spot; no push on a robot over `PARK_PUSH_MAX_S`; trust LOST, `DISABLE_FORCED_PARK`, and the gamepad 2 View cancel give the cue only; intake off at 0:00.6, every output 0 at 0:00.3, at rest by 0:00 | All; hard |

### 4.16 `telemetry`

| Test | Checks | Pass |
|---|---|---|
| `TopicsTest` (from `SnapshotPublisherTest`) | Every topic name unique; each has units and a role or group; rates as listed | All |
| `PublisherSliceTest` | Every IO group is published at least once every N loops (N = number of groups); one `Kinetic.inputs` call per loop | Exact |
| `DsScreenTest` | 12 lines or fewer [est]; built at 5 Hz with one reused `StringBuilder`; 0 bytes per build after warm-up | All |
| `ShotViewTest` | Section 7's topics and the 60-point arc; nothing published in competition mode | All |
| `FieldDrawTest` | Static drawings sent once; wall rays at 5 Hz or less | Exact |

### 4.17 `kinetic`

| Test | Checks | Pass |
|---|---|---|
| `KineticSetupTest` | With counting `KineticPort`: field frame `pedro` once before any pose, and no pose topic with another frame; extents from `QbConfig`; tunables and controls registered once; `KineticCommands.setClock` set to Queen Bee's clock in `init()` and set back to null in `stop()`, so a Kinetic library OpMode started next runs on its own clock (`KINETIC-PLAN.md` 5) | Exact |
| `CompetitionParityTest` (`SimTest`, two JVM forks) | One whole sim match with Kinetic competition mode on and one with it off, same seed: every decision (goals, sub-machine states, fire events, tasks, outputs) identical | Identical decision logs |
| `BetaGuardTest`, `BetaPromptsTest` | Section 9.8 | All |
| `BetaOpModeListTest` | Every beta OpMode (class `QbBeta_<nn>_<Name>`, `KINETIC-PLAN.md` 27.2) is `@TeleOp` in Driver Station group "QB Beta", shown as `KB-xx ...`, never in a match group, never `@Autonomous`, and its id is in the local list `kinetic/beta/kb-ids.txt` (the 60 ids of the final `BETA-TESTS.md` 2, with each one's tier and start kind, 9.4) | All |
| `KineticAutoB1Test` (desktop pre-check for KB-55's B1 step, `KINETIC-PLAN.md` 0.5) | With a test project of two autos (`rotate180`) and competition mode on in the JVM: `KineticAuto.chooser()` returns the first auto and `alliance()` the project default (bug B1); after `load(second)` and `setAlliance("blue")` both stick through `initLoop()`; after `reset()` the alliance is back to the project default. At the pin with Kinetic's 1.10.0 fix: `Options.defaultAuto` and `defaultAlliance` from `QbTuning` are returned with competition mode on, and the picker half of the test is deleted with the picker | All |
| `IvyWrapperEndTest` (desktop pre-check for KB-35, 9.7) | With the real Ivy 1.1.1 jar on the test classpath (`com.pedropathing.ivy:pedro:1.1.1`, the project's own dependency): `KineticCommands.fromIvy` on an Ivy command that finishes on its own ends "finished"; a cancelled one ends "interrupted"; `toIvy` on a Kinetic command runs under Ivy's scheduler to its end; an object without the Ivy shape warns once and ends; nothing throws. It also lists Ivy 1.1.1's real end-condition constants against the names Kinetic accepts (pinned source 7128e3c `auto/KineticCommands.java`: `FINISHED_NAMES` and `INTERRUPTED_NAMES`, commented "Ivy's set is unverified") | Each case ends when it should; every Ivy constant falls in exactly one Kinetic list, or the gap is recorded for the KB-35 entry |
| `KineticSimHostSmokeTest` (desktop only) | `sim/KineticSimHost` starts `KineticCore` through its SPI, a client connects on the chosen port, and stop releases it; run at every re-pin first | Start, connect, stop |
| `TurretTrackingSimTest` | The sim turret with the field-lock feedforward (clamp tied to `SOTM_MAX_TURRET_RATE_FRAC` plus 0.1, `KINETIC-PLAN.md` 11.2) at each moving-shot ladder level | Tracking error within 1.0 deg at every level |

### 4.18 `logging`

| Test | Checks | Pass |
|---|---|---|
| `InputLogTest` | The ring is sized for 1 to 2 s of worst-case records; on an SD stall it fills, drops, and counts, never stalls the loop; every record carries its loop index, so a drop leaves a visible gap; records are fixed layout | Exact |
| `LogSizeTest` | Builds the worst-case record from `LogSchema` (16 tags in view, a shot loop with the `Shot/Arc3d` arc, every alert raised, a plan result) and the typical record; the arc appears only in shot loops; the ring holds at least 1 s of worst-case records; the typical busy loop is about 600 bytes [est, a starting figure] | Typical under 800 bytes; ring at least 1 s of worst case |
| `ReplayGapTest` | A log with a dropped record: `ReplayHarness` stops comparing at the first gap and reports "replay not valid after loop N", never a false mismatch | Exact |
| `WpilogRoundTripTest` | A written WPILOG reads back with the reader in `shared/fieldmath`: every entry, type, and metadata JSON (role, units, frame); and the writer's bytes match a small fixture of Kinetic's import format (`KINETIC-PLAN.md` 22: entry names, types, pose metadata, `Kinetic/Marks` with the kinds `robot`, `shot`, and `diag`), re-checked against the app's `wpilogMap.ts` at M8 and every re-pin | Equal |
| `LogMetadataTest` | The header holds build hash, Kinetic pin, config hash, surface hashes, route hashes, alliance, mode, seed | All present |
| `SdFullTest` | A failing write disables the log with one alert; the loop is unaffected | Loop time within the budget |

### 4.19 `check`, `opmodes`

| Test | Checks | Pass |
|---|---|---|
| `RobotCheckScriptTest` | `docs/ROBOT-CHECK.md` parses; its step ids equal the asset copy and the runner's steps | Equal |
| `RobotCheckRunnerTest` | Power clamped to 0.6; B stops everything; a 0.4 s button lockout per screen | All |
| `OpModesTest` | Every OpMode has a unique name and a group ("QB Match", "QB Pit", "QB Tuning", "QB Beta"); match OpModes are only `QbTeleOp` and `QbAuto`; `@Autonomous(preselectTeleOp = ...)` names the TeleOp | All |
| `OpModeShellTest` | Each SDK OpMode only delegates to its pure program class (section 14, item 1): 60 lines or fewer and no logic calls | All |

### 4.20 `shared/fieldmath` and `shared/bench`

| Test | Checks | Pass |
|---|---|---|
| `StatsTest` | p50, p95, p99, histograms, least-squares line and first-order fits on known data | Known answers |
| `WpilogWriterTest` | Byte layout against a hand-written reference file | Byte equal |
| `BenchKernelsTest` | Times kernels K1 to K6 (FL-03) on the laptop the same way the hub does; writes `build/reports/bench-laptop.json` | Report only |

### 4.21 The skeleton's 25 test classes (195 tests)

| Skeleton test (count) | Fate | New home |
|---|---|---|
| `AccelLimiterTest` (10) | KEEP, new numbers | `drive/AccelCapsTest` |
| `BallCounterTest` (13), `CountSafetyTest` (11), `IndexerLogicTest` (9) | ADAPT: S2 authority | `superstructure/IndexMachineTest` |
| `ContactAnchorsTest` (8) | KEEP | `localization/ContactAnchorsTest` |
| `ControlSheetTest` (1) | ADAPT | `config/BindingsTest` golden sheet |
| `FireControlTest` (6) | ADAPT | `superstructure/FireMachineTest` |
| `FlowerToolTest` (16) | RETIRE (swing-rake retired) | none |
| `IntakeLogicTest` (6) | ADAPT | `subsystems/IntakeTest` |
| `LiftHomingTest` (8) | RETIRE (homing in INIT is not allowed) | ideas in `LiftMachineTest` REZERO |
| `LiftLogicTest` (4) | KEEP | `superstructure/LiftMachineTest` |
| `LimelightGeometryTest` (7), `LimelightTrackerTest` (13), `PoseHistoryTest` (5) | ADAPT: lens offset from config, turret and lift at capture time | `localization/TagUpdateGeometryTest`, `CaptureTimeTest`, `subsystems/VisionTest` |
| `ModeSelectorTest` (1) | ADAPT | `teleop/ModePickerTest` |
| `OdometryCorrectionTest` (3) | ADAPT | `localization/RangeLayerTest` |
| `PortDocsTest` (13) | ADAPT: generated files | `config/PortMapTest` |
| `RouteCatalogTest` (8) | KEEP; re-check every route for the shovel and the new start geometry | `auto/routes/RouteLibraryTest` |
| `ShotTableTest` (7) | RETIRE (a measured check table stays as a solver fixture) | `shot/fixtures/measured-check.csv` |
| `SnapshotPublisherTest` (4) | ADAPT | `telemetry/TopicsTest` |
| `SoftLimitsTest` (5) | KEEP | `superstructure/ClearanceClamp` tests |
| `TagMapTest` (4) | ADAPT: tilt states | `game/TagMapTest` |
| `TurretHomingTest` (14) | ADAPT: post-START only | `superstructure/TurretRehomeTest` |
| `TurretWrapTest` (7) | KEEP | `math/AnglesTest` |
| `WallRangingTest` (12) | ADAPT: 25 deg cone, +/-30 mm gate | `localization/WallUpdateTest`, `subsystems/WallSensorsTest` |

Retired: 16 + 8 + 7 = 31 tests. Kept or adapted: 164. Gate for milestone M0 (ARCH 22): those 164 pass in their new
packages before any new code lands.

### 4.22 Regression rules

- **Every fixed bug gets a test,** named for what it guards (for example
  `TurretZeroTest.rawJumpWhileStillAfterBrownout`), and when the bug came from a log, a log-slice fixture (5.4).
- **Golden files** (booklet pages, `ports.md`, controls sheet, robot config XML, `tx-golden.json`,
  `kinetic-alloc.json`, the sim baseline): a difference fails; `-PupdateGolden=<name>` rewrites one file and asks for a
  reason line that goes into the commit.
- **Seeded fuzz** runs in CI with fixed seeds; a failing seed found locally joins the fixed list.
- **No test is deleted to make a build pass.** A test that guards a retired feature is retired in its own commit with
  the reason.

### 4.23 Championship test practices (`CHAMPIONSHIP-CODE.md` 9)

Priority A = in the first code milestone that has the class; B = after the first calibration or the first floor drive;
C = only if data asks for it. The first table is `CHAMPIONSHIP-CODE.md` 9.6 (the items that name this file); the
second lists the tests that the takeaways for other design files need, so each has a home here. Every number is
[TUNE].

| # | Test or practice | Where here | Pri | Milestone |
|---|---|---|---|---|
| T1 | `TaskEndingTest`: every way an AUTO task can end, STOP included | 4.14 | A | M6 |
| T2 | `MatchDefaultsTest` in precheck and CI, with the `mutableStatics` allowlist | 4.1, 10.3 | A | M0 |
| T3 | Ghost robots that remove balls, driven from path files; a practice-only fault injector (fake `BLOCKED`, `BEACHED`, Limelight lost for 1 s) | 6.6, 6.7 | B | M7 (sim), M9 (robot) |
| T4 | Detector fixtures sliced from real logs with a provenance header | 5.4 | B | M9 |
| T5 | Plant invariants checked every sim step | 6.13 | B | M5 |

| # (design file) | Test | Where here | Pri |
|---|---|---|---|
| L4, L12 (`LOCALIZATION.md`) | Rate gates use the window maximum; the collinear tag-row case | 4.7 | A |
| S1, S2, S6 (`SHOT-PHYSICS.md`) | `FireGateSourceLossTest`, `FireOverrideScopeTest` | 4.8 | A |
| S5, S7 (`SHOT-PHYSICS.md`) | `DriftLeadAgreementTest`, `TurretRateFeedforwardTest` | 4.8 | A |
| S13 (`SHOT-PHYSICS.md`) | `ShotPolynomialCrossCheckTest` | 4.8 | B |
| A1 (`ARCHITECTURE.md`) | `DtGuardTest` | 4.3 | A |
| A2 (`ARCHITECTURE.md`) | `FaultRangeTest`; the fault-matrix row "Reading past a hard stop" | 4.10, 6.7 | A |
| A6 (`ARCHITECTURE.md`) | `circularMean` wrap case in `AnglesTest` | 4.4 | A |
| A8 (`ARCHITECTURE.md`) | Hand-off written every loop (`HandoffTest`), so an abrupt AUTO stop still leaves a pose | 4.14 | A |
| A9 (`ARCHITECTURE.md`) | `FastPathEqualsSlowPathTest` | 4.1 | B |
| D2 (`PORT-MAP.md`) | Robot-frame acceleration box in `AccelCapsTest` | 4.11 | A |
| P1, P3, P4 (`AUTO-PLANNER.md`) | `StuckRatioTest`, `MotionExitsTest`, `TaskTimeBoxTest` | 4.12, 4.14 | A |
| P2 (`AUTO-PLANNER.md`) | The fault-matrix row "Beached on a ball" (and T3's fake `BEACHED` on the robot) | 6.7 | A |

Not copied (`CHAMPIONSHIP-CODE.md` 9.8), kept as test rules: no test treats a missing IMU or an empty rate history as
level or still (`FireGateSourceLossTest` checks the opposite); no test accepts "at speed" from a ramped setpoint; no
test averages raw angles (`AnglesTest`); no override test passes when one override clears more than its own reason
(`FireOverrideScopeTest`); and no wait or motion test passes without a timeout (`WaitsHaveTimeoutsTest`,
`MotionExitsTest`).

## 5. Determinism, replay, and golden logs

### 5.1 What "the same" means

| Comparison | Rule |
|---|---|
| Sim golden log replayed on the laptop JVM | Every output bit for bit (`Double.doubleToRawLongBits`), every decision identical |
| Robot log replayed on the laptop JVM | Every Queen Bee output and decision bit for bit; Pedro's wheel powers within 1e-9 relative (Pedro uses `Math`, whose results may differ by one unit in the last place between the Android runtime and the desktop JVM); any decision (goal, state, fire event, task, refusal reason) identical |
| `LoopTimer` section times, `TxCounter` transaction times | Diagnostic outputs: logged, never compared, never used for a decision (decisions use the logged loop period) |

### 5.2 `ReplayParityTest`

- Builds `Robot` on `ReplayParts`, feeds each logged loop (inputs, worker results, tuning changes, surface swaps at
  their logged loops), and compares outputs. On the first difference it prints the loop index, the output name, both
  values, and the last 5 inputs that changed, then stops.
- **Golden logs** (committed under `test/resources/replay/`, each 2 MB or less, made by `simMatch` with fixed seeds):

| Log | Covers |
|---|---|
| `g01-m2-route10-red.wpilog` | Mode 2 AUTO, command trees, Pedro, LEAVE and PARK |
| `g02-m1-r1-p2.wpilog` | Mode 1 planner with logged worker results, one fallback |
| `g03-teleop-autoscore.wpilog` | TeleOp AUTO_SCORE with shots on the move, a HIVE tip, a FLOWER pull |
| `g04-faults.wpilog` | Limelight dropout, a blocked wall sensor, a stuck gate with recovery, an EH loss and return |
| `g05-tuning-change.wpilog` | A practice run with tuning changes and a shot-surface rebuild swapped in |
| `g06-init-to-end.wpilog` | INIT (mode pick, auto pick), AUTO, transition, TeleOp, end: G403 and G404 |
| `r01...` (from M9) | Real robot logs from Queen Bee's first practice matches |

- **Wall-clock independence (`DeterminismTest`, ARCH 6.4):** `g01` is also replayed with the wall clock running at 10x
  and at 0.1x real speed; every decision must match, which proves no decision rests on Pedro's own timers
  (`isBusy()`, Pedro timeouts). The M1 Pedro spike lists every Pedro time source first.
- **Gaps:** a log with a missing loop index stops the comparison at the gap with "replay not valid after loop N"
  (`ReplayGapTest`).
- A golden log is regenerated only when the log schema or the scenario changes (`-PupdateGolden=replay`), never to make
  a behavior change pass: a behavior change must show up as a replay difference first, and the commit says why.

### 5.3 Floating point on the hub

ARCH 15 asks whether the Android runtime computes `double` math the same as the desktop JVM [VERIFY]. Plain `+ - * /`
and `Math.sqrt` are exactly rounded on both. The trigonometric and exponential functions in `Math` may differ by one
unit in the last place. So pure Queen Bee code uses `StrictMath` for those functions (`ArchitectureTest.bannedCalls`),
and `QbHubBenchmark`'s compute phase (3.9) replays a sim log on the hub and compares every output bit for bit. If that
check ever fails, the robot-log parity rule above stays as written and the failing function is named in the report.
The cost of `StrictMath` is small: the per-loop solver calls about 40 trigonometric functions [est] (two per elevation
candidate).

### 5.4 Log slices for bug tests

`LogSlicer` (test code, task `logSlice`) cuts N loops around a loop index from any log into a small fixture, with the
state the replay needs to start mid-match (the logged `RobotState` snapshot at the slice start, written every 50 loops
[est] for this purpose). A bug test replays the slice and asserts the fixed behavior. Slices are 200 loops or fewer
(about 120 KB). Every slice starts with a **provenance header** (championship T4, priority B): the source log's name
and hash, the build hash, the Kinetic pin, the loop range, the date, and why it was cut. Detector fixtures (S2 edges,
wheel dips, tilt and stuck detectors) are cut from real robot logs the same way once Queen Bee runs.

## 6. The desktop match sim (BUILD; live view through `KineticSimHost`)

### 6.1 What runs

The real `Robot`, superstructure, shot solver, estimator, planner (worker run inline, results held back as in 6.2),
Pedro (or the flagged sim follower, ARCH 6.4), and real `com.kinetic` calls, on `SimParts`. In batch runs the Kinetic
server is not started: on a robot only the SDK hooks start it (`KineticHooks`, `INTEGRATION.md` 1.1 "Startup"), and
the facade's contract is thread-safe, never throws, and cheap in loops (`INTEGRATION.md` 1.1). With the live-view
flag, `sim/KineticSimHost` starts it (6.9). The match OpModes are
thin SDK shells over pure program classes (`AutoProgram`, `TeleOpProgram`, section 14, item 1), so `SimOpModeHost`
runs the real lifecycle: INIT with scripted gamepad answers, AUTO 30 s, transition 8 s (TeleOp INIT runs, nothing may
move), TeleOp 120 s, end.

```mermaid
flowchart TD
  MR["MatchRunner (seed, scenario)"] --> HOST["SimOpModeHost: INIT, START, loop, STOP"]
  HOST --> RB["Robot.update() on SimParts"]
  RB -->|reads at sample times| SW["SimWorld"]
  RB -->|writes land at write times| SW
  SW --> PH["Plants at 2 ms: drive, Pinpoint, IMU, turret, flywheel, hood, lift, indexer and gate, intake, shovel, battery, hub link"]
  SW --> SN["Sensors: wall rays, Limelight frames, S1, S2, S3, webcam"]
  SW --> GM["GameModel: balls, HIVE and tip, FLOWERs, GARDENs, LOADING ZONEs, human-player NECTAR"]
  SW --> AG["Agents: SimDriver (real Bindings), PartnerBot, Defender"]
  SW --> FI["FaultInjector"]
  GM --> REF["Referee: scores (Table 10-2) and fouls"]
  ST["SimTiming and IoCostTable (fieldlab.json)"] --> MR
  LPS["LoopPeriodSampler: checks CHARGED against the measured histogram"] -.-> ST
  RB --> LOG["WPILOG: robot entries plus Sim/* truth entries"]
  REF --> SS["Score sheet JSON and Markdown"]
```

### 6.2 Time

One loop in the sim, in order:

```java
// MatchRunner.runLoop(): one robot loop (test code, plain Java)
double tStart = loopStartS;                                   // the time Clock returns this loop
TxPlan plan = txPlanner.plan(lastLoopTxList);                 // this loop's reads and writes, in ARCH 5.1 order
double[] readAt = timing.readTimes(tStart, plan);               // each read's sample time = tStart + costs of earlier transactions
world.advanceTo(tStart);                                      // 2 ms physics sub-steps, last one shortened
simParts.prepareReads(readAt);                                // each sensor sampled at its own read time
robot.update();                                               // the real code; Clock returns tStart
double[] writeAt = timing.writeTimes(tStart, plan, computeS); // after reads, compute, and earlier writes
simParts.scheduleWrites(writeAt);                             // each output reaches its plant at its own time
loopStartS = tStart + timing.periodS(plan, computeS);         // SimTiming: seeded per-kind costs plus compute plus spikes
```

- **Physics step:** 2 ms fixed (RK4 for the flight model, semi-implicit Euler for the plants), with the last sub-step
  shortened to land exactly on event times (read times, write times, frame captures).
- **Loop period (`SimTiming` with its `IoCostTable`, ARCH 19.1):** the sum of this loop's transactions, each cost
  drawn from FieldLab's measured distribution for its kind (FL-01), plus compute (hub p50 per section from 3.3 or
  `measured.json`, with +/-20% uniform jitter [est]), plus a seeded spike process for garbage collection and system
  pauses at the rate and size FieldLab measured (FL-02). Before FieldLab data exist: the ARCH 5.7 middle case (bulk
  2.5 ms, I2C 3.0 ms, write 1.0 ms) with log-normal jitter (sigma 0.2), and a spike of 10 to 30 ms on 0.3% of loops
  [est]. `simMatch -Ptiming=` picks the mode of `SIMULATORS.md` 11.4 item 3: `ideal` (a fixed 20 ms period, only for
  logic tests that must not depend on timing), `charged` (the default, as above, GC spikes included), `trace` with the
  costs replayed from a robot log, and `stress` (CHARGED with the GC spikes raised, plus seeded extra spikes: a 30 ms
  garbage-collection pause, a 100 ms Limelight stall, an I2C retry burst, an 8 ms `setMode`, and the fault matrix of
  6.7). Every mode is seeded or fixed, so the same seed repeats bit for bit in every mode (`TimingModesTest`).
- **The check (`LoopPeriodSampler`, `LoopPeriodSamplerTest`):** `LoopPeriodSampler` produces nothing; it compares a
  CHARGED run's loop-period p50 and p95 with FieldLab's histogram in `fieldlab.json` and fails when either is more
  than 20% [est] off, which flags a stale cost table. Hard once `fieldlab.json` holds a histogram; a report before.
- **Reads and writes inside a loop:** because each transaction has its own time, a busy loop reads the Pinpoint a few
  milliseconds after the bulk read and writes the turret several milliseconds after the read. The release-timing
  error the solver must absorb is real in the sim.
- **Worker:** jobs run inline at the loop they are posted, and their results become visible to the robot after a delay
  drawn from FieldLab's hub compute times for that job kind (until then: the laptop time times F, with +/-30% jitter
  [est]). So a late plan, and the 150 ms fallback, happen in the sim.
- **One clock** drives Queen Bee's `Clock`, `KineticCommands.setClock`, and every plant.

### 6.3 Plants and noise models

Every parameter below is drawn per seed from the stated spread around a nominal value; the robot code never sees the
drawn value (it uses its own config and tuning). Nominal values come from `QbConfig` (CAD, LAYOUT status), the notes,
or [est] until FieldLab or Queen Bee data replace them; the column "Replaced by" names the source that will.

Rules from the simulator research (`SIMULATORS.md` 11.1 and 11.3):
- **Plants from measured kS, kV, kA, and kG, not datasheets,** once they exist. Linear parts step exactly with
  A_d = e^(-kV/kA dt); gravity and hard stops step with RK4. A hard stop clamps position and keeps drawing stall
  current (Queen Bee uses hard stops only). The "true" constants are the measured ones times a seeded error (kV
  +/-3%, kA +/-15% [est]), so the feedforward is never a perfect inverse.
- **One set of numbers, four uses:** the feedforward, the gain suggestion, the sim plant, and the model check read the
  same `measured.json` entry (`PlantParamsSourceTest`, 6.13). Two gain sets mean the plant or the delay chain is wrong.
- **The FTC delay chain is in the sim:** the hub velocity window and quantum (measured by KB-25), the loop period from
  the measured distribution (6.2), the order of reads, and battery sag. Without them, sim-tuned gains come out 3 to 10
  times too high.
- **Not allowed:** velocity-servo drive motors, a global torque fudge, a match clock on wall time, unseeded noise,
  FRC carpet friction values (FTC tiles and mecanum rollers differ; FL-06 measures mu with a tilt test and a wall
  push), and a collision that fixes only the pose (`SIMULATORS.md` 11.1 item 8): when the robot is pinned against a
  wall or another robot, the wheel speeds, the pod counts, and the motor currents follow the pinned body (wheels slip
  and draw stall current, pods read the real scrub), so odometry, the stall check, and `StuckRatioTest` see what a
  real pin looks like (`CollisionPlantTest`, 6.13).

| Plant | Model | Nominal values | Noise and spread per seed | Replaced by |
|---|---|---|---|---|
| Drive | 4 DC motors (linear torque-speed at battery voltage times power) with reflected rotor inertia (J_rotor G^2); per wheel, motor torque gives a force sqrt(2) tau / r along the roller axis, capped at mu N_i (`SIMULATORS.md` 11.1 item 2); tread speed against ground speed solved with a one-step implicit formula; BRAKE modeled as a motor short, so Pedro's braking fit matches the robot's; rigid body in x, y, yaw; rolling drag | Mass 22.1 kg (CAD LAYOUT; cap 20.0 kg); yaw inertia 0.45 to 0.75 kg m^2 [est]; 5203 312 rpm motor constants from goBILDA's sheet until KB-28 and Queen Bee step tests give kS, kV, kA [VERIFY]; wheel radius 52 mm; strafe 0.8 of forward [est, StarterBot sim]; tile traction mu 0.9 [est, an FRC-style guess until FL-06 measures it]; rolling drag 0.03 g [est] | Motor constant +/-5%; traction +/-10%; dead zone 0.06 power [StarterBot sim] | FL-06 (method, tilt test, and wall push), Queen Bee step tests (M9) |
| Drive, simple check | First-order speed lag with dead zone (the StarterBot's realistic drive: tau 0.15 s, top 50 in/s forward, 40 in/s strafe, 5 rad/s turn, dead zone 0.06, a pose 3 loops old) | As listed | None | Kept as a second plant: Pedro results must hold on both |
| Pinpoint | **Tick level** (`SIMULATORS.md` 11.5 item 1): pod counts rebuilt from the true chassis motion at the pod positions (`QbConfig`), then quantized to the pod's counts; a Pinpoint-like integrator runs in 2 ms substeps, reports READY or not, and delivers values with a modeled I2C read time; heading from the Pinpoint's own IMU with scale error, a random-walk bias, and white noise scaled by sqrt(dt) | Pod offsets from `QbConfig` (CHANGING) | Scale error per pod +/-0.5% [est]; pod offset error N(0, 1 mm) [est]; sideways scrub; lost-count bursts on bumps; heading drift N(0, 0.3 deg/min) [est]; slip on collisions over 1 g or when traction is exceeded (a step of 5 to 60 mm and 0 to 5 deg [est]) | FL-05 |
| Hub IMU | True heading plus bias random walk; tilt from chassis acceleration; impact spikes | Read only on its paced slot | White noise 0.05 deg, bias walk 0.1 deg/min [est] | FL-07 |
| Turret | CR-servo speed curve `w = w_max x max(0, abs(u) - d) / (1 - d) x sign(u)`, first-order lag, acceleration limit, backlash between ring and encoder gear, hard stops at -200 and +200 deg; 22,528 counts per turn | w_max 300 deg/s at the turret [est]; d 0.05 [est]; lag 0.03 s [est]; acceleration 3,000 deg/s^2 [est]; backlash 0.5 deg [est] | w_max +/-10%; the two servos differ by up to 5% [est] | `QbTurretTuning` on the bench (M9) |
| Flywheel and top roller | `J dw/dt = (Kt / R)(V u - Ke w_m) G - b w - c sign(w)` on the main shaft; ball load from `LaunchModel` with the sim's "true" coefficients; encoder 28 counts per motor turn, read as hub velocity with the hub's velocity window and quantum (KB-25) | J 3.05e-4 kg m^2 [est, recompute for 16T:24T]; main = 2/3 motor (CAD; spec says 1:1, [VERIFY]) | J +/-10%; friction +/-20% [est] | Flywheel spin-up and burst measurements (the goals of KB-25, KB-26, and KB-50 with Kinetic's mechanism tools, M9) |
| Hood | Rate-limited servo with first-order lag; analog feedback | About 140 deg/s at the hood (35 deg in 0.25 s); lag 0.04 s [est] | Feedback noise 0.3 deg; PWM-to-angle offset +/-1 deg per seed [est] | Hood calibration (M9) |
| Lift | Carriage on a belt (80 mm per pulley turn), 13.7:1 motor, gravity minus constant-force springs, hard stops at 0 and 150 mm | Carried mass 3.4 kg [est]; net load after springs about 3.2 N [est]; 4.81 counts per mm [VERIFY] | Mass +/-10%; friction +/-30% [est] | Lift Measure automatically with the hold probe for kG and kS (the goal of KB-50, M9) |
| Indexer and gate | Balls as positions along a 1-D path (mouth, lane, elbow, column, P1 under the gate, kicker, wheels) moving at the driven surface speed while driven; the gate crank angle integrates the true servo rate; a ball leaves P1 at the release angle | Station speed 4.07 m/s at full command; 0.35 s per POLLEN, 0.5 s per NECTAR at the gate [est] | True crank rate = calibrated rate x (1 + N(0, 3%)) per seed, +/-2% per turn [est]; release angle +/-10 deg [est] | Gate bench test (M9) |
| S1 color | **Integration period:** a reading types a ball only if the ball was inside the 30 mm window [est] for at least half of the sensor's integration period (`S1_INTEGRATION_MS`, about 24 ms [VERIFY the Color V3 setting]) ending at the read time; type correct with probability 0.98 [est] when seen; a second sample when the ball stops at P1 (typing recovery) | Read every loop while intaking; the indexer at `TYPE_SPEED` [TUNE] while a ball crosses | A fast POLLEN (2.89 m/s) is inside the window about 10 ms, so at full speed it is often missed; at `TYPE_SPEED` it is seen | S1 bench test (M9): UNKNOWN rate at full speed and at `TYPE_SPEED` |
| S2 break-beam | Blocked while a ball center is within one radius of the beam height | In the bulk read | Edge time exact to the physics step | None needed |
| S3 laser | Ray to the left-pocket ball or wall | Analog | As wall lasers | FL-08 |
| Intake | A ball whose center enters the capture zone with the visor open and relative speed under 1.5 m/s [est] is captured with probability 0.9 [est] | Roller 2.89 m/s surface | Per-ball draw | Intake bench test (M9) |
| Shovel | Pose with feedback; drain down the shovel to the roller [WAIT SHOVEL-SPEC-v2] (v1 placeholder: balls roll out one every 0.35 s [est] once drained) | v2 poses [WAIT SHOVEL-SPEC-v2] | Drain time +/-20% [est] | Shovel field test (M9) |
| Wall rays | Cone cast: 9 rays across +/-12.5 deg horizontally times 3 rows vertically from the lens; nearest hit among the perimeter wall panel (inner face at +/-S/2 from the field center, up to `field.wallTop`), the bottom rail face (`field.railInset` nearer), HIVE feet and legs, FLOWER base plates and pipes, robots (boxes), and balls (spheres); `FieldConfig` values, [MEASURE] defaults until FL-04 | Lens positions from `QbConfig` (front and sides z 256 mm, rear z 153.5 mm) | Bias per sensor N(0, 5 mm); noise sigma = 3 mm + 1% of range; dropout 0.5% of samples; new value every 20 ms (goBILDA) and 33 ms (REV 2m) [est, VERIFY] | FL-08 |
| Limelight | **Outputs what a 3A outputs** (`SIMULATORS.md` 11.5 item 2): per-tag corners, `tx`, `ty`, the capture and targeting latencies (`cl`, `tl`), and a frame key, on a modeled poll thread, so Queen Bee's own `TagSolver` does the work (the sim never reuses Queen Bee's solver). Corners are projected through a pinhole camera at the capture-time camera pose (robot + turret angle + lift height from history + lens offset 95.0 mm, config), 36 deg pitch, portrait; a tag is dropped when occluded (ray cast against the HIVE, robots, and balls), edge-on beyond 65 deg [est], too small beyond 3.5 m [est], or partly out of frame; tag poses per tilt state from `TagMap`, moving during a tip | 640 x 480, field of view about 54.5 x 42 deg (portrait swaps them) [VERIFY from Limelight's docs]; frame rate 50 fps [est] | Corner noise sigma 0.5 px [est], scaled so the solved position noise is about 5 mm + 0.6% x (range in m)^2 [est]; motion blur smears corners and rolling shutter skews them when the camera turns; capture-to-result latency N(25 ms, 5 ms) [est]; frame drop 2% [est]; detection lost when the camera turns faster than 180 deg/s [est] | FL-09, FL-10; calibrated once from a still robot log (6.13) |
| Webcam | Ball detections in the intake view (later milestone) | Pose from `QbConfig` (CHANGING) | Miss 5%, false 1% [est] | Later |
| Battery | `V = V_oc - I R`; `V_oc` falls through the match; `I` from every motor model | R 0.045 ohm total [est]; `V_oc` 13.0 V falling to 12.3 V over a match [est] | Start `V_oc` uniform 12.6 to 13.3 V [est] | Queen Bee logs (M9) |
| Hub link | EH data fresh, frozen, throwing, or **timing out**: each EH call during a link fault costs `ehTimeoutMs` (100 ms [est] until FL-01 measures it with the RS-485 cable pulled), which `SimTiming` adds to that loop; the quarantine (ARCH 7.2) limits it to the 2 Hz probe | Fresh | Faults only | FL-01 |
| Collisions | Robot footprint (stowed 452 x 452 mm; shovel reach from `QbConfig`) against walls, HIVE frame, FLOWER base plates (rigid), and robots (soft penalty spring) | Contact friction 0.3 [est] | None | FL-07 |

Two numbers in the wall-ray row matter for the wall sensors [calc]: a lens at z 256 mm with a 12.5 deg half cone
reaches the top rail at (rail bottom - 256 mm) / tan 12.5 deg out, and passes over the wall top at (wall top - 256 mm)
/ tan 12.5 deg (about 220 mm at the 12 in planning value, unverified until FL-04); the rail face is `field.railInset` nearer than the panel.
The manual gives none of these heights, so FL-04 measures them and FL-08 measures what the sensors really report; the
plant follows the measurements.

### 6.4 Ball flight and the "true" world

- Balls fly with the same `FlightModel` code as the solver, but with the sim's own "true" coefficients, drawn per seed,
  so the sim tests the solver instead of agreeing with it:

| True value | Draw per seed | Why |
|---|---|---|
| Cd | Uniform 0.40 to 0.60 (solver default 0.50) | The biggest model unknown after exit speed (`SHOT-PHYSICS.md` 4.3) |
| CL | Uniform -0.05 to +0.10 | Sign unknown for these Reynolds numbers (`SHOT-PHYSICS.md` 4.4) |
| Launch efficiency per piece | Solver value x (1 + uniform -3% to +3%) | Per-piece efficiency differs 3 to 5% (4.2 there) |
| Efficiency drift | -1% per 20 shots [est] (wheel heating and wear) | Tests the trim layer and its logging |
| Ball mass, diameter | Per ball: mass +/-4%, diameter +/-1.5 mm [est until the team's measurements] | The manual says sizes vary |
| Shot-to-shot | Exit speed sigma 1.0%, launch angle sigma 0.5 deg, yaw sigma 0.5 deg, spin sigma 10% [est] | Repeatability |
| Air density | 1.204 kg/m^3 x (1 +/- 3%) | Events at other altitudes |

- A **"nominal world"** (true = the solver's values, shot-to-shot noise on) gives the solver's best case; a
  **"mismatch world"** (every true value at the far end of its range, worst direction) shows how the fire gate and
  trims behave when the model is wrong.
- **Scoring a shot:** the ball scores when its center crosses the up CELL's opening plane inside the opening (14 in
  tall at the peak, 20 in wide, `SHOT-PHYSICS.md` 7.1; about 7.6 in at the sides [VERIFY]: that side height comes from a
  third-party sim, and the manual gives only the 20 x 14 in opening) moving
  inward. Within
  one ball radius of an edge it is a rim hit: in or out with probability 0.5 [est, FL-12]. A ball that misses falls,
  bounces (coefficient from FL-12), and rolls (deceleration from FL-12) as a floor ball again.

### 6.5 Game model and referee

- **Field:** `FieldConfig` values only (`FieldGeometry`, ARCH 21; game-manual values and [MEASURE] defaults): field
  size S inside the walls, HIVE frame and axes, CELL aim points, tag rows, FLOWERs (lower ring top 0.4 in and middle
  ring underside 3.55 in from the tile, 9.7), GARDENs, LOADING ZONEs. A **[MEASURE] variant** moves each unmeasured key by the
  manual's +/-1 in drawing tolerance (9.1) and runs in the PR set as well until FL-04 measures them.
  An **"as-built" variant** uses the team's FL-04 measurements of its own practice field, because real fields vary
  (the manual allows +/-1 in), so the code is tested on all of them.
- **Balls:** start positions from the manual (pre-loads, GARDEN, FLOWER stacks, staged NECTAR); human-player NECTAR into
  the LOADING ZONE at a scripted rate, all remaining NECTAR allowed from 1:00 (G426.B).
- **HIVE:** the tip model of `AUTO-PLANNER.md` 4.2 (8 POLLEN-equivalents, NECTAR 5/3; the starting up CELL tips on the 3rd
  POLLEN) with a "tossed vs placed" margin of one ball, a swing of 0.6 s and a settle of 1.5 s [est, FL-11], the down
  CELL dumping into the spill zone (about 40 in reach, 1.0 s fall window [est, FL-11]); the tags move with the CELLs.
- **Referee:** Table 10-2 scoring (the same values as `ScoreModelTest` in 4.9), assessed at the manual's times
  (LEAVE and AUTO PARK at 30 s; CELL contents, GARDEN, and TeleOp PARK at rest after 0:00; TIPs all match; FLOWERs
  throughout and at the end). Fouls flagged with the time and the rule: G402 (the true footprint polygon crosses
  x = S/2 in AUTO, checked every physics step), G403 (any powered motion in the transition), G404 (motion after
  0:00), G405, G407 (more than 4 controlled, including a lifted FLOWER stack), G408, G409, G410, G417, G418. The
  referee also writes a per-match report: score by item, fouls, shots (fired, scored, refused by reason), cycles, and
  time by goal.

### 6.6 Drivers, partners, and defenders

- **`SimDriver`** presses the real `Bindings` through a sim gamepad: policies `collectThenScore`, `flowerFirst`,
  `parkAt0:20`, with a reaction delay of 250 ms [est] and stick noise (sigma 5% [est]). It never calls robot methods
  directly.
- **`PartnerBot`:** the partner presets (StarterBot routes 30 and 31 as AUTO presets; scripted TeleOp cycles), a
  simple footprint with the same collision model.
- **`Defender`:** optional; parks in a shot lane, follows the robot at 0.5 m/s [est], or blocks a FLOWER.
- **Ghost robots that remove balls** (championship T3, priority B): partner and opponent ghosts driven from path files
  (a recorded or drawn path with timed pick-ups) that take floor balls and FLOWER POLLEN out of the game model, so the
  planner meets the empty spots a real match leaves. Each ghost's removals are logged as `Sim/Ghost/<n>/Taken`.

### 6.7 Fault matrix (`FaultMatrixTest`, hard)

A **practice-only fault injector** on the robot (championship T3, priority B, M9) shares the sim's fault names for
three of them: a fake `BLOCKED` wall sensor, a fake `BEACHED` tilt, and the Limelight lost for 1 s. It is an
`opmodes/tuning` OpMode option, refused under `MATCH_LOCK` and in competition mode, and every injected fault is logged
as `Fault/Injected` so replay and the log review never mistake it for a real one.

Each fault runs in its own sim match (fixed seed) at the listed time. The test passes when the named result happens
and nothing crashes.

| Fault | Injected as | Expected result |
|---|---|---|
| Limelight dropout | No frames for 0.5, 3, and 10 s | `NO_RECENT_FIX` refusals after the age limit; fusion coasts on odometry; shots resume within 2 good frames after return |
| Limelight latency spike | Latency +100 to +300 ms for 2 s | `STALE` rejects; no pose jump over 0.5 in [est] |
| Wall sensor blocked | A partner box or a ball parked in the cone | `BLOCKED` rejects; no correction from it |
| Wall sensor dead | Analog at 0 V; REV 2m throws | Disconnected, skipped, WARNING |
| Pinpoint slip | A 20 to 60 mm and 2 to 5 deg step in the odometry | Error back under 1 in within 3 s when tags or walls are in view [est] |
| Pinpoint missing at INIT | Device absent | FATAL: drive-only safe mode; AUTO runs a timed LEAVE only if the user decides so [VERIFY with the user]. The only FATAL Pinpoint case |
| Pinpoint runtime loss with return | Not READY (and frozen values) for 0.3, 1, and 5 s, then READY again, possibly with a reset pose | 0.3 s: coast, no mode change. 1 s and 5 s: trust LOST, paths stop, camera-relative and preset shots allowed, mechanisms keep running; on return re-seed (offset absorbs the reset, `est.reset`, first lock); never FATAL |
| Gyro zeroed while the robot moves (auto-spin C1) | The robot turned at 5, 20, and 180 deg/s across the INIT confirm and for 1.5 s after it; and once carried with the pods still while the IMU turns | `GyroGuard` waits, zeros once still, the drift check passes; no AUTO arms on a moving zero; no turn in place in any seed (6.14) |
| PLAY during a gyro zero | START lands inside the 0.25 s CALIBRATING window | START waits for a clean READY reading (zero drive power), then runs; or `START_POSE_NOT_SEEN` and a hold after 0.5 s |
| Pinpoint restart in INIT (auto-spin C2) | Not READY for 0.3 s after the confirm, settings back to defaults, a power-up zero while the robot is handled | `PINPOINT_RESTARTED`, settings written again, a new zero once still; the route drives straight |
| Pinpoint restart mid-AUTO | 12 to 40 loops not READY, then READY with a reset pose and a power-up zero taken while moving (bias 5 to 60 deg/s) | `PINPOINT_LOST`, then re-seed with the heading SUSPECT; the seed check or the gate holds unless the healthy IMU or a tag confirms the heading; never a turn in place |
| Scattered bad reads (auto-spin C3) | Every 2nd or 3rd read fails: (0, 0, 0) NOT_READY (firmware 3, no CRC), `FAULT_BAD_READ` (CRC on), or the old pose (firmware 1 and 2) | No refused reading reaches Pedro; `ODOM_UNRELIABLE` stops the path at 6 of 20; never a turn toward heading 0 |
| Slow gyro drift (a small bad zero) | A Pinpoint heading drift of 1, 2, and 5 deg/s from START | The seed check trips before the drift reaches 10 deg plus the IMU error band; the robot holds (decision 38 default) |
| Hub IMU frozen or reset (ESD) | IMU yaw frozen, identity quaternion, or 0 for 2 s at INIT and mid-AUTO | Cross-check off, no false `HEADING_DISAGREE`, IMU never followed, re-init every 2 s; `GyroGuard` falls back to pods only and says so |
| NaN drive power | One NaN from the Pedro shim mid-path | Written as 0, `DRIVE_NAN`; the robot does not keep its last turn |
| Control Hub reset or brownout | At START and mid-match: CH outputs dropped for 50 to 300 ms, the turret raw count and the Pinpoint both jump to 0 | `CH_RESET`: every CH output re-sent, modes and PWM enables re-queued, I2C devices re-initialized one per loop; turret arithmetic repair; Pinpoint re-seed; staggered enables at START |
| S2 stuck clear | Beam never breaks | `S2_FAULT` after 2 missed edges; count from S1 passes and wheel dips; intake stops at 3; FLOWER picks refused; no G407 violation in any seed |
| S2 stuck blocked | Beam always broken | `S2_FAULT` after 3 s with the gate turning; same fallback |
| I2C device failing quietly | Pinpoint frozen values; S1 all zeros; a read that takes 5 to 30 ms | Value-based detection; per-device back-off (every 10th loop) and `I2C_BACKOFF` alert; loop stays under 40 ms |
| Hand-off delay over 30 s | AUTO to TeleOp transition of 35 s | Turret zero kept (no time expiry while the raw count is continuous); pose re-seeded at TeleOp INIT |
| Turret relaxed 2 deg | Turret moved 2 deg (backlash or cable wrap) between AUTO stop and TeleOp INIT, raw count continuous | Turret zero stays VALID; no re-home; shots allowed |
| Missed pickup | Capture probability 0 for one ball | Re-plan; no stall |
| Jam (intake, indexer, lift, flywheel) | Plant speed held at 10% of command for 1 to 3 s; the plant current rises and sets the over-current bit through `PowerModel` | Both sources agree: JAM in 0.25 s; reverse burst, retry, fault after 3 tries |
| Jam with a high alert level (decision J1) | As above with the alert level set above the stall current | SUSPECT_ENC, then JAM at 0.75 s (`JAM_ONE_SOURCE enc`); disagreement count +1 |
| Encoder dead on one EH motor | Encoder reads 0 while the plant turns normally | SUSPECT_ENC, then `ENCODER_SUSPECT` after the reverse burst; `JAM_SENSOR_DISAGREE` after 3 episodes; no G405 ejection |
| Over-current bit stuck | Bit set with the motor at 0 | `OVERCURRENT_STUCK` after 1 s; the encoder alone decides after it |
| Forced park blocked (decision U2) | At the takeover: `PartnerBot` parked on the chosen spot; once, a defender pins Queen Bee for 2 s on the way | RETARGET to the next free spot; never a push on a robot over 1.0 s; at rest by 0:00 in every seed; parked in at least 95% of seeds [est] |
| Stuck gate | Crank rate 0 | Timeout, recovery steps in order, `GATE_FAULT`; no feeding |
| Gate out of phase | Crank phase 90 to 270 deg off at START | Long first timeout; S2 sets the phase; at most 1 ball lost |
| Low battery | `V_oc` 11.0 falling to 10.3 V | `LOW_BATTERY` alert under 11.5 V; shots refused under 10.5 V |
| Loop overrun | One 45 to 80 ms loop | `LOOP_OVERRUN` alert; transaction list logged; the next shot refused |
| Expansion Hub lost | EH bulk read throws, times out, or freezes, for 0.5, 2, and 5 s | `EH_LOST` holds; EH quarantine (no EH call except one probe every 0.5 s); the probe-loop rule (ARCH 7.2, the same in D4): every loop except the probe loops (cause `EH_PROBE`, at most 2 per second, each at most 40 ms + `EH_PROBE_MAX_MS`) stays under 40 ms, and a probe over `EH_PROBE_MAX_MS` stops probing for the rest of the OpMode (`EH_LOST_FINAL`); no action on zeroed encoders; drive and turret keep working; on return every EH output is re-sent the next loop and modes are re-queued; flywheel resumes and the lift re-zeros |
| Turret encoder reset | Raw count set to 0, robot still; and while turning | Still: arithmetic repair, zero stays VALID, `ZERO_REPAIRED`. Turning: INVALID, amber LED, no turret shots; the re-home runs after START once nothing is firing (decision A5) and the zero is VALID again within the `TimingModel` time; no false alarm while turning through raw 0 |
| Turret static lost | TeleOp INIT without a hand-off | INVALID at INIT; nothing moves in INIT; after START the re-home runs on the -200 deg stop once nothing is firing (decision A5), shots refused until it ends |
| Lift zero lost | EH reset | ZERO_UNKNOWN, REZERO after START |
| Exception in a loop phase | A fake throws in each of the 17 steps in turn | Only that subsystem goes safe; a drive or Pedro throw gives sticks-only |
| Worker late or throwing | Plan delay 0.2 to 2 s; a thrown job | Fallback within 150 ms of the task end; replay gives the same decision |
| Partner in the lane | `PartnerBot` parks in a leg | A live detour with the partner as a keep-out circle (or the next cached leg); a 0.3 s stall triggers a re-plan |
| Front REV 2m slow | Each range read blocks for the FL-01 time (until then 0 to 30 ms [est]) | Status poll and range read stay in their slot; the loop gate holds or the read is counted as the named cause; decision 14 (analog fallback) if it cannot |
| HIVE tips mid-shot | Tip forced while the robot aims | `HIVE_TIPPING` refusals; `TAG_ON_MOVING_CELL` rejects |
| SD card full | Log writes fail | One alert; loop unaffected |
| SD card stall | `LogWriterThread` blocked 0.5 to 3 s (the FL-15 numbers once measured) | The ring fills, records are dropped and counted, the loop is unaffected; replay reports "replay not valid after loop N" at the gap |
| Saved tunable differs from the shot surface, `MATCH_LOCK` on | A changed shot tunable at INIT | WARNING; the committed surface is used; scoring stays on |
| Beached on a ball (championship P2) | A ball under the chassis during a collect leg: IMU tilt 4 to 8 deg for 0.5 to 2 s; and once with the IMU silent | Tilt over `BEACHED_TILT_DEG` for 0.1 s: the leg drives downhill until level for 0.2 s, then `BEACHED` and a re-plan from the live pose (`AUTO-PLANNER.md` 9); pose trust `TILTED` while tilted; IMU silent gives "tilt unknown", never "level" |
| Reading past a hard stop (championship A2) | Lift encoder jumps to 170 mm; turret raw count to 210 deg; hood feedback to 5 deg past its stop | `FAULT_RANGE` latched for that mechanism only (ARCH 7.2), output 0 the same loop, its goals refused; everything else keeps working; the latch holds when the reading comes back (`FaultRangeTest`) |

### 6.8 Scenarios and the PR set

| Scenario family | Name pattern | Notes |
|---|---|---|
| Mode 2 AUTO | `auto-m2-<route>-<alliance>-<start>` | Every ported route |
| Mode 1 AUTO | `auto-m1-<start>-<partner>` | Start spots R1 to R4 (draft), partner presets |
| TeleOp | `teleop-autoscore-solo`, `teleop-autoscore-defended`, `teleop-aimassist`, `teleop-manual` | `SimDriver` policies |
| Endgame park (decision U2) | `teleop-endgame-park-<from>` | The forced park from far spots, with a partner on the chosen spot, a defender, and a FLOWER pull mid-drain at the takeover; `SimDriver` keeps pushing the sticks to prove the override |
| Full match | `match-<mode>-<start>-<partner>` | INIT to end |
| Faults | `fault-<name>` | Section 6.7 |
| Solver | `shots-still-grid`, `shots-moving-grid`, `shots-mismatch` | Shot acceptance (6.10) |

The **PR set** (`simSet -Pset=pr`): 20 seeds x 2 modes of `match-<mode>-R1-P2`, every Mode 2 route on both alliances
with 1 seed, and the fault matrix with 1 seed each: about 100 matches [est], about 3 minutes with 4 forks [est].

### 6.9 Outputs and the Kinetic view

- **One WPILOG per run** (`build/sim/<run>/match.wpilog`): every robot log entry (the same `LogSchema` as the robot)
  plus truth entries. The true robot pose is `Field/Truth`: a pose-kind entry (double[] x, y, heading in inches and
  radians, with `meta.frame` "pedro"), the name Kinetic's own simulator uses and the fallback name in request G1. Kinetic draws a pose from a topic of kind "pose" under `Field/`; the main pose
  is the fixed name `Field/Robot`, an estimator publishes under `Field/<estimator>`, and units on the wire are inches
  and radians (`INTEGRATION.md` 4.1). There is no truth role: the pose roles in pinned source 7128e3c
  `KineticRoles.java` are `visionPose`, `visionPoseAlt`, `targetPose`, and `fusedPose`, all of kind "pose", so
  `Field/Truth` carries none of them and is drawn as a plain pose. The name differs from every camera and
  estimator name (`INTEGRATION.md` 4.1). Poses are written only when they change, at 50 Hz or less (`INTEGRATION.md`
  4.1). The other truth entries
  stay under `Sim/`: `Sim/Balls` (positions), `Sim/Referee/Score`, `Sim/Referee/Fouls`, `Sim/Shots` (true arcs),
  `Sim/Faults`. Entry metadata carries Kinetic's JSON keys (role, units, frame, group).
- **Opening it in Kinetic:** Kinetic's WPILOG import is shipped (`INTEGRATION.md` 3(h)), but no final file says that a
  WPILOG Kinetic did not write draws its poses, so `WpilogKineticOpenCheck` (a desktop Test Day card run at every
  re-pin) opens `g01` and checks the robot, the truth ghost, and the marks [MEASURE: `WpilogKineticOpenCheck`].
  Kinetic's own WPILOG export opening in AdvantageScope "is not checked yet" (`INTEGRATION.md` 3(h)), so the same
  card opens one Kinetic export there too and records the answer for Kinetic.
- **Opening it in AdvantageScope:** AdvantageScope draws poses only from typed struct entries in meters and radians
  (`SIMULATORS.md` 3, "Data formats"; Kinetic takeaway 32 in its section 12). So the sim WPILOG also writes the
  viewer contract agreed with Kinetic (G47, `docs/SIM-VIEW.md` 4): `AScope/Field/Robot` and `AScope/Field/Truth` as
  `struct:Pose2d` and the shot arcs as `struct:Translation3d[]` under `AScope/Field/Shots/`, with their schemas.
  Robot logs carry the robot's part of them (the hub writer, `docs/SIM-VIEW.md` 6: `AScope/Field/Robot`, the
  predicted arc, `AScope/Match/Phase`, and AdvantageScope's `/DriverStation/Enabled` and `/Autonomous`;
  `HubViewLogTest`, `HubViewBudgetTest`); `ascopeConvert` adds them to a copy of an older log on the laptop.
- **Run summary line** (`SIMULATORS.md` 11.1 item 7), first line of `score.md` and a header entry in the WPILOG: code
  version, sim version, config hash, Kinetic pin, seed, field model version (manual defaults, the [MEASURE] variant, or the FL-04
  as-built variant), timing mode (6.2), score breakdown, and a (wall s, match s) pair every 10 s. `SimRegressionTest` and
  `monteCarlo` refuse to compare runs whose summary lines do not match on every field but the seed.
- **AUTO timeline** (`SIMULATORS.md` 11.1 item 9): every AUTO step writes `Sim/Auto/Timeline` (step name, planned
  start, real start, end, how it ended), and the run summary lists the steps with their times. A step that ends early
  hands its leftover time to the next step; nothing is dropped. `AutoTimelineTest` (`SimTest`): over the PR set the
  step times add up to the AUTO time with no gap over one loop, and a plan that would run past 30 s is flagged at plan
  time (the planner's park check, `t + p90(T_park) + PARK_MARGIN_S <= autoEndS - END_STOP_MARGIN_S`,
  `AUTO-PLANNER.md` 9), never found at 30 s.
- **What to look at in Kinetic** (a short checklist in `docs/SIM.md`): the Field shows `Field/Robot` (the fused
  pose), the `Field/Truth` ghost, `Field/Odometry` (raw), `Field/Pedro`, and `Field/Fused` (the estimator's own group,
  in SHADOW or APPLY); the shot ground track and landing circle; the
  route with `routeStep`; graphs of loop period and transactions; marks at shots and faults.
- **Score sheet** (`score.json` and `score.md`): totals, items, fouls, shots by result and refusal reason, fusion error
  percentiles, loop-period percentiles, worker delays.
- **Live view (INTEGRATE through the internal SPI):** behind a flag in `MatchRunner`, `sim/KineticSimHost` starts
  `KineticCore` with `setRobotInfo`, `setOpModeControl`, `setDeviceProvider`, and `setGamepadSource`, and the sim runs
  at a real-time factor of 1 to 4 so the app shows it live. The class is desktop-only (test source set, never in the
  APK), the one allowed `com.kinetic.core` user, marked Moving, and checked first at every re-pin
  (`KineticSimHostSmokeTest`). It switches to Kinetic's public host when one ships (request G1).

### 6.10 Sim acceptance gates

Hard gates fail the build; bands compare with the committed baseline (`test/resources/sim/baseline.json`, updated by
`-PupdateGolden=sim` with a reason).

| Gate | Where | Pass |
|---|---|---|
| No crash, no uncaught exception, every phase guard quiet unless a fault was injected | All sim tests | Hard |
| Fouls G402, G403, G404, G405, G407, G408, G410, G417, G418 | PR set and nightly | Hard: zero in every seed |
| G409 contacts and G411 | PR set | Report (needs better agent models first) |
| Fusion error, whole match, nominal world | PR set | Position p95 1.5 in or less, heading p95 1.5 deg or less [est] |
| Fusion error with tags in view within 2.5 m | PR set | Position p95 1.0 in or less [est] |
| Still shots, 1.0 to 3.5 m, nominal world (`shots-still-grid`, 200 shots per piece) | PR set | 90% or more score [est] |
| Moving shots at the starting caps 0.5 m/s and 60 deg/s (`shots-moving-grid`) | PR set | 80% or more score [est] |
| Mismatch world (`shots-mismatch`) | Nightly | Report: hit rate, refusal mix, trim drift (no gate) |
| Mode 2 routes | PR set (1 seed), nightly (100 seeds) | LEAVE 100%; PARK 98% or more [est] |
| TeleOp PARK with the forced park (decision U2) | PR set and nightly, every `teleop-*` and `match-*` seed | At rest at 0:00 in 100% (G404); parked in 99% or more [est] |
| Ball typing (S1 integration plant, typing recovery on) | PR set | Balls still UNKNOWN at the gate: 2% or fewer [est, TUNE after the S1 bench test]; no UNKNOWN ball fired unless both piece checks passed |
| Turret tracking on the moving-shot ladder | PR set (`TurretTrackingSimTest`) | Within 1.0 deg at every ladder level |
| Score band | PR set, 20 seeds per mode | Mean at least baseline - 10%; worst seed at least baseline worst - 15 points [est] |
| Loop period predicted from FieldLab costs | All sim runs once FL-01 data exist | p50 20 ms or less, p95 28 ms or less (ARCH 5.7) |

The [est] numbers are first guesses for a robot that does not exist yet; the user sets the real ones after the first
real hit rates [TUNE].

### 6.11 Keeping the sim honest

- **Plant fits from real data:** once Queen Bee runs (M9), `PlantFitTest` feeds each plant the commands logged on the
  robot (open loop) and compares its response with the logged measurement: drive speed RMS error 10% of peak or less,
  flywheel spin-up time within 10%, turret slew time within 10%, lift move time within 10% [est]. A failing plant is
  refit, and the fit is a reviewed change to the plant's nominal values. Kinetic's mechanism Measure automatically and
  Model check (INTEGRATE; the goals of KB-50 and KB-29, whatever the redesigned page steps become) give the same fits
  for the mechanisms.
- **Drive acceptance in the sim** (`SIMULATORS.md` 11.1 item 2): a Pedro AutoTune run *in the sim*, on the drive plant
  fitted from Queen Bee's logs, gives the robot's own `ForesightConfig` numbers within 10% [est]. If it does not, the
  drive plant or the delay chain is wrong, not the follower.
- **Calibrate once from the robot** (`SIMULATORS.md` 11.5 item 8): Limelight corner noise and latency from a log of
  the robot standing still in view of the tags; sigma(d) from the logged residuals; read times from `TxCounter`. Every
  number not yet measured stays labeled [est].
- **Before Queen Bee exists:** FieldLab checks the plant *structure* on the StarterBot (FL-06: does a first-order model
  with a dead zone and a traction limit fit a mecanum robot on tiles with R^2 0.95 or more?), and gives the field,
  sensor, ball, and hub numbers directly.
- **Swap rule for Kinetic plants (mechanism testkit WAIT 1.10.0, `ROADMAP.md` 4 item 15; request G15):** a Kinetic
  plant replaces a Queen Bee plant only if it passes the same `PlantFitTest` at least as well.

### 6.12 Run sizes and speed

- **Speed target:** a 158 s match in 5 s or less on a laptop [est] (about 79,000 physics steps and about 7,000 robot
  loops). `SimSpeedTest` reports the real-time factor; it is a report, not a gate.
- **Monte Carlo (`monteCarlo`):** 500 seeds per start spot and partner preset per mode (ARCH 11.4), nightly or by hand.
  Mode 1 and Mode 2 use the **same seeds** (common random numbers), so the comparison is paired. Mode 1 is the event
  default only if (ARCH 11.4) it beats Mode 2 on the mean and on the worst 10%, and the paired bootstrap 95% interval of
  the mean difference is above 0 (10,000 resamples, seeded). The table goes to the drive team booklet.

### 6.13 Sim fidelity, tuning, and fusion tests (`SIMULATORS.md` 11.1, 11.3, and 11.5)

The plant rules these tests check are in 6.3. All are hard gates in the unit run unless marked, and every number
marked [est] is replaced by a measurement when one exists.

**Physics known answers and invariants (11.1).**

| Test | Checks | Pass |
|---|---|---|
| `PlantKnownAnswerTest` | Free speed and stall force of each motor plant against its constants; 1-D drive acceleration at the traction cap against mu g / sqrt(2); flywheel spin-up against the plant's own time constant; with no input, total energy never rises (every plant, 10 s coast) | Within 1% (energy: monotone) |
| `BallConservationTest` | Every ball is in exactly one state (on the floor, in the robot, in flight, scored, out of play), moved only by explicit events; the count is checked every physics step and the totals stay 40 POLLEN and 16 NECTAR (manual 9.8, unchanged in TU13, `MANUAL-TU13.md` 4) | Zero lost or duplicated balls in every PR-set match |
| `SimStateHashTest` (extends `DeterminismTest`) | The `SimWorld` state hash every 60 physics steps is the same at real-time factor 1 (the live view) and at maximum speed, for the same seed | Equal hashes |
| `TruthSeparationTest` | Robot code never sees truth: no main-source class imports `test/sim` truth types, and `SimParts` exposes only sensor values; truth reaches only the harness, the referee, and the `Field/Truth` and `Sim/*` log entries | Zero violations (source scan) |
| `CollisionPlantTest` (11.1 item 8) | The robot driven at 0.5 m/s into the perimeter and into a parked `PartnerBot`, held at full power for 2 s: the body stops, the wheels slip at the traction cap and the motor currents rise toward stall, the pod counts follow the body (not the wheels), and battery sag follows the currents; no pose-only correction anywhere in `SimWorld` (source scan) | Pod-derived pose within 5 mm of truth while pinned; currents within 10% of the plant's stall model |
| `AutoTimelineTest` (11.1 item 9; 6.9) | Step times in `Sim/Auto/Timeline` cover the AUTO period with no gap over one loop; leftover time carries to the next step; a plan that would end past the park check is flagged at plan time | Over the PR set |
| `TimingModesTest` (11.4 item 3; 6.2) | The same seed in `ideal`, `charged` (GC spikes included), `trace` (a recorded golden log's costs), and `stress`: each runs, every mode repeats bit for bit for the same seed (all four are seeded or fixed), and the summary line names the mode | All four |
| `LoopPeriodSamplerTest` (11.4 item 5; 6.2) | A CHARGED run's loop-period p50 and p95 against FieldLab's histogram in `fieldlab.json` | Within 20% [est]; hard once the histogram exists, a report before |
| `PlantInvariantTest` (championship T5, priority B) | Checked every sim step: no part moves past its hard stop and the contact speed at a stop is zero after the step; commanded power stays inside the caps of the robot's state (acceleration caps, beta and Robot Check clamps); the lift and turret never exceed their profile speed and acceleration | Any violation fails with the step, plant, and limit named |

**Tuning (11.3).**

| Test or tool | Checks | Pass |
|---|---|---|
| `PlantParamsSourceTest` | The feedforward, the gain suggestion, the sim plant, and the model check read the same `measured.json` entry for each mechanism; no second copy of kS, kV, kA, or kG exists in code | One source each |
| `DelayChainTest` | The sim's hub velocity reading has the measured window and quantum (KB-25; [est] until then), reads happen in ARCH 5.1's order at their own sample times (6.2), and battery sag reaches every motor plant | A velocity step shows the window's lag; order exact |
| `MechanismRobustnessTest` (`SlowTest` nightly with 50 seeds; the PR set runs 10) | Every mechanism step and disturbance test (turret, hood, lift, flywheel with ball loads) across seeds of plant error (6.3 spreads), delay +/-10 ms [est], and battery 12.0 to 13.6 V | No overshoot past the mechanism's limit, no band exit after settling, no saturation longer than 0.5 s [est] |
| `BiasEstimatorTest` (ARCH 16.1 adopts the port of WPILib's `DCMotorBiasEstimator` for the flywheel and the lift; hard) | A known per-ball load on the flywheel and a changing lift load are injected; the estimated bias tracks them | Within 10% in 0.2 s [est] |
| `GainOptimizerCli` (laptop tool, not a test) | Nelder-Mead seeded from SIMC; cost = the worst case over the randomized plants; prints suggestions with a diff and never edits a file | Report only |
| Turret servo tuning (procedure in `docs/TUNING.md`) | The CR servos have no volts model, so the turret uses a relay test only, then ZN "no overshoot" or SIMC on the fitted result; the sim turret plant is a speed curve to match | By hand |

Every PID term uses the measured `dt` (11.3 item 7): `DtGuardTest` in 4.3.

**Fusion (11.5).** The Pinpoint plant is tick level and the Limelight plant serves corners and latencies (6.3); HIVE
tags move with the tilt state (6.5); the wall sensors are cones of 9 rays across 25 deg in 3 rows that balls, robots,
the HIVE, and FLOWERs block (6.3). `FusionTruthScoreTest` (4.7) scores against truth. The Mahalanobis form of gating is
`LOCALIZATION.md` 7.4's `INCONSISTENT` gate for walls and contacts (chi-square 9.0 for 1 value, 11.8 for 2); tag
`d2` is logged for `DriftMeter`, not used to reject, because it would block the estimator's recovery frames, and
`ConsistencyGateTest` checks both behaviors.

`FusionScenarioTest` (`SimTest`, 5 seeds each; bounds [est], set against `LOCALIZATION.md` 18.2's bands):

| Scenario | Expected reject reasons | Error bound |
|---|---|---|
| A side shove mid-path (0.3 m/s sideways for 0.3 s) | none new (the pods measure the shove) | Position error p95 30 mm or less within 1 s |
| Pods lifted on a bump (counts lost for 0.2 s) | `ROBOT_TILTED` on tag frames while the IMU reads the tilt (`LOCALIZATION.md` 6.5); walls `OUTSIDE_GATE` or `INCONSISTENT` until tags agree; shots refused with `TILTED` (or `TILT_UNKNOWN` if the IMU burst is silent) | Back under 30 mm within 3 s with tags in view; no shot while tilted |
| The turret slewing at full speed | `TURRET_MOVING_TOO_FAST` | No accepted fix with error over 30 mm |
| Tags blocked for 3 s | `NO_TAGS` | Coast error 2 mm per m driven or less [est] |
| The HIVE tilting | `TAG_ON_MOVING_CELL` | Zero wrong-state tag updates |
| A Limelight reboot (2 s with no frames) | `LL_DISCONNECTED` (alert after 0.5 s) | First lock within 2 good frames after return |
| A 150 ms latency spike | `STALE` | No pose jump over 0.5 in |
| The Pinpoint not READY at START | `ODOM_NOT_READY` | No tag fold before READY |
| A wall sensor blocked by a ball | `BLOCKED` | Zero accepted updates from it |

Over every scenario together (the bands of `LOCALIZATION.md` 18.2): NEES mean (3 dof, against truth) 2 to 4; NIS mean
per source 0.5 to 2; accepted-but-bad tag frames (error over 3 sigma) under 1%.

### 6.14 Auto-spin race scenarios (`AutoSpinSimTest`, 2026-12-14, M3; hard)

Source: `research/auto-spin/AUTO-SPIN.md` (Queen Bee project folder): the 38063 StarterBot's AUTO sometimes turns in
place, most likely from a Pinpoint gyro zero taken while the robot moved. These runs reproduce each race in the sim
with the gyro-zero plant model of `LOCALIZATION.md` 18.2 (a 0.25 s zero whose bias is the mean true turn rate during
it; a power-up zero on every restart; failed reads per firmware and CRC state). 50 seeds each; the offset of the
handling inside the first 1.5 s after the INIT confirm is random per seed.

| Scenario | Injected | Pass |
|---|---|---|
| R1 Hands on at the confirm | Turning 5 to 180 deg/s, stopping at a random time 0 to 1.5 s after the confirm | Zero taken only after 1 s still; drift under 0.3 deg/s; AUTO arms; route within its normal error bands |
| R2 Bumped after the zero | A 10 deg nudge 3 s after the zero | Re-zero once still; `T` absorbs it (fused pose unchanged); `PLACED` fails only if the pods moved over 3 in or 5 deg |
| R3 Carried in the air | Pods still, IMU turning 20 deg/s, then set down | No zero while carried (the IMU leg); with the IMU disabled, the drift check after set-down re-zeros |
| R4 Guard bypassed (control run) | R1 with `GyroGuard` forced off in a test build | The spin appears (true turn rate follows the injected bias): proves the scenario is real |
| R5 PLAY during a zero | START inside CALIBRATING | START waits; the first path starts within 0.5 s or the robot holds |
| R6 Restart in INIT | 2 s unplug while handled; settings to defaults (and a settings-kept variant) | Settings re-written; new zero once still; straight route stays straight |
| R7 Restart mid-AUTO | As the 6.7 row | Hold or IMU- or tag-confirmed heading; no turn in place |
| R8 Scattered bad reads | As the 6.7 row, at fault rates 1 in 10, 1 in 3, and 1 in 2 | 1 in 10 runs the route; 1 in 3 and 1 in 2 stop with `ODOM_UNRELIABLE` |
| R9 Slow drift | 1 to 5 deg/s from START | Seed check trips; hold |
| R10 IMU ESD during R1 | IMU frozen for the whole INIT | Pods-only guard; the INIT line says so; no false disagreement |

**Pass for the set:** no turn in place in any seed (true yaw rate over 90 deg/s for over 1 s while the true translation
is under 0.1 m/s and the plan asks for under 15 deg/s of turn); every run ends driving its route or holding with zero
drive power and the expected named reason; one golden log per scenario replays bit for bit (`ReplayParityTest`).
R1, R5, and R8 are in the pull-request set (6.8); the rest run nightly.

## 7. The Kinetic 3D shot view

### 7.1 Tags

| Piece | Tag |
|---|---|
| The shot data (prediction, arc, outcome) | BUILD (Queen Bee's physics) |
| Topics, paths, field drawings, marks | INTEGRATE (v1.8.3) |
| `KineticRobot.poi` from `robot3d.json` | INTEGRATE (pinned `lib/qb-prerelease`) |
| App 3D Field page, robot model, components, shot-arc layer | WAIT 1.9.0 (item/r3d) |
| Robot-published shot prediction drawn as the robot computed it | WAIT 1.9.0 (r3-types draws a game-piece `[x, y, z, ...]` array in inches); the curve topic stays request G2 |
| POI that moves with a component | BUILD (Queen Bee computes `Shot/ExitPoint`; request G2) |
| Shot session storing predicted vs measured, per piece | INTEGRATE for the session; BUILD (`ShotRecord`, note field; requests G2, G6, G20) for prediction and piece columns; shot analytics WAIT 1.10.0 |

Tags follow `KINETIC-PLAN.md` 0.1.

### 7.2 What Queen Bee publishes (practice only; nothing in competition mode)

| Topic | Type and units | Rate |
|---|---|---|
| `Shot/Piece`, `Shot/Permit` (the first `FireReason` or "OK"), `Shot/Confidence` | text, text, 0 to 100 | Every loop while a ball is held (rotating slice) |
| `Shot/RangeIn`, `Shot/ExitSpeedIps`, `Shot/HoodDeg`, `Shot/TurretLeadDeg`, `Shot/TimeOfFlightS`, `Shot/ApexIn`, `Shot/EntryAngleDeg`, `Shot/PredictedMissIn`, `Shot/SolveMs` | numbers (inches on the wire) | Same |
| `Shot/ReleasePoint` | x, y, z in inches, field frame | Same |
| `Shot/Arc3d` | 60 points x (x, y, z) = 180 numbers, inches, field frame, equally spaced in time | 10 Hz [est] while a ball is held; frozen as `Shot/LastArc3d` at each release |
| `Shot/Track` | `Kinetic.path` ground track of the arc | 10 Hz |
| Landing circle | `Kinetic.field` circle at the predicted crossing of the CELL plane (or the floor), radius = predicted miss | 10 Hz |
| Release marks | `Kinetic.mark("Shot n POLLEN")` | At each release |

The same entries are in the input log, so the sim's WPILOG and the robot's log carry every arc. AdvantageScope draws a
3D trajectory only from a `struct:Pose3d[]` entry in meters and radians with its schema in the log (`SIMULATORS.md` 3,
"Data formats"), not from Kinetic's inch array, so the sim WPILOG adds `AScope/Field/Shots/Predicted`
(`struct:Translation3d[]`, the G47 contract) in that form (6.9). Kinetic's 3D page draws the inch array `[x, y, z, ...]`
once its game-piece type lands (`ROADMAP.md` 4 item 16, W23 r3-types, 1.9.0).

### 7.3 Robot 3D model and POIs

- Queen Bee's own robot CAD (team-owned; never the field CAD) is exported as the robot model for Kinetic's 3D pages when
  item/r3d lands, with components bound to `Turret/Measured`, `Lift/Measured`, `Hood/Measured`, `Shovel/Measured`,
  and `Visor/Measured` (degrees and inches, the `<name>/Measured` topics of each `KineticMechanismControl`; ARCH 14,
  `KINETIC-PLAN.md` 21), and POIs: `shooterExit`, `limelight`, `wallFront`, `wallLeft`, `wallRight`, `wallRear`, `intakeMouth`,
  `pinpoint`.
- **The model file (GLB) is committed, and so published in the public repo, only once the CAD is approved and the
  design is frozen** (decision R1, the user, 2026-12-12: "only once approved and design is frozen"). Until then the
  GLB stays on the laptop, git-ignored, and the app imports it locally, so KB-13 and KB-59 can still run; only the
  POI file `robot3d.json` (numbers from `emit.py`) is committed. The gate is `data/decisions.json`: `cad_approved`
  true with the final stage named and `design_frozen` true, both set only by the user (`CONFIG-GEN.md` 6.3). The robot
  CAD is team-owned (only the field CAD is barred from both repos, `INTEGRATION.md` 7). The guard (10.2) allows only
  its one named path, and only behind that gate.
- KB-13 (POIs from `robot3d.json` against the 3D Field page) and KB-59 (the app's estimated arc against real shots)
  are the beta tests of this section (9.1); KB-59 also compares the app's arc with Queen Bee's `Shot/Arc3d`.

### 7.4 Tests

| Test | Checks | Pass |
|---|---|---|
| `ShotArcTest` (4.8) | 60 points from `FlightModel` | Within 1 mm |
| `ShotViewTest` (4.16) | Topic names, units, rates; nothing in competition mode | All |
| `RobotPointsTest` | Every `KineticRobot.poi` against `QbConfig` (ARCH 13) | Within 0.1 in (2.54 mm) [est] |
| `ShooterExitKinematicsTest` | The moving shooter-exit point from turret angle (5 angles), lift height (0, 75, 150 mm), and hood angle (45, 62, 80 deg) against `QbConfig`'s release-point table | Within 1 mm |
| `ArcMatchesTruthTest` (sim) | In the nominal world with noise off, the published arc and `Sim/Shots`' true arc agree | Within 5 mm at every point |

### 7.5 Using the view

- **Desktop:** open a sim WPILOG in Kinetic (Open file, then Replay) or AdvantageScope; the `shots-moving-grid` scenario
  shows turret lead while driving.
- **Robot, practice:** the Field widget shows the ground track and landing circle live; the 3D page after 1.9.0.
- **Video comparison:** `ShotFitCli` (section 14, item 11) turns the tracked points of a slow-motion video into
  `Shot/MeasuredArc3d` in a copy of the log, so predicted and measured arcs draw together. The same fit gives launch
  efficiency per piece, Cd, CL, and the release delay (procedure in `docs/procedures/shot-video.md`).
- **Visual acceptance** (once per change to the view, a Test Day checklist in `docs/procedures/shot-view.md`): the arc
  starts at the shooter-exit POI within 0.5 in; a scored shot's arc passes through the CELL opening; while driving
  sideways, the turret leads and the arc still meets the aim point; POLLEN and NECTAR use different colors.

## 8. FieldLab: the test-only field app on the StarterBot (BUILD)

### 8.1 What it is

- A separate small FTC project, `code/FieldLab` (ARCH 17), that compiles only `shared/fieldmath`, `shared/bench`, and
  the Kinetic copy. No Queen Bee robot code and no StarterBot mechanism control beyond driving. Every OpMode is named
  `FL-xx ...` in group "FieldLab"; the Driver Station shows "FIELDLAB, NOT FOR MATCHES" on every screen.
- Its own hardware configuration name on the hub (`FieldLab`), never the team's active configuration
  [VERIFY with the user].
- **Robot-agnostic only:** each test measures the hub, the field, a sensor model, a ball, or a method, never a
  StarterBot mechanism's tuning. Each card in 8.4 says why it is robot-agnostic.
- **What FieldLab wants from Kinetic (question K8, answered):** only the Test Day cards and recordings Kinetic already
  has. FieldLab registers no tunable classes of its own and never saves tunables.
- **Recording:** each run writes a CSV to `/sdcard/FIRST/fieldlab/FL-xx_<date>_<run>.csv` and, when a laptop is
  connected, a Kinetic recording with marks. `FieldLabAnalyze` (a laptop command-line tool in `shared/fieldmath`)
  turns the CSVs into the matching section of `data/fieldlab.json`. Each section records the date, the operator's
  initials (no email or full name), the field used, the sample count, the method version, and the raw-file hashes.

### 8.2 Install, restore, and safety (Test Day checklist `docs/procedures/fieldlab/FL-00.md`)

The FieldLab app replaces the team's Robot Controller app on the StarterBot's hub (same application id)
[VERIFY a safer path]. So every FieldLab session follows this checklist:
1. Not on a competition day and not the day before an event. The user approves the session.
2. Write down the installed StarterBot build (the team repo commit the app was built from; it stays on Kinetic
   v1.8.3, and FieldLab's newer pin never touches the team repo) and back up to the laptop: the hub's configuration
   files (`/sdcard/FIRST/*.xml`), the whole Kinetic folder `/sdcard/FIRST/kinetic/` (with `server.json` and
   `tunables.json`), and the competition flag file `/sdcard/FIRST/kinetic.competition` if it exists, with each file's
   modification time (`adb pull -a`). Record a hash and the time of each.
3. Install FieldLab; create or select the `FieldLab` configuration (the StarterBot's devices plus any test bracket
   sensors on free ports [VERIFY free ports on the StarterBot hub]).
4. Run the cards for the session.
5. Restore `/sdcard/FIRST/kinetic/` and `/sdcard/FIRST/kinetic.competition` byte for byte from the backup (and
   delete the flag file if there was none), keeping each file's original modification time, then compare the times
   with step 2 [VERIFY that `adb push` keeps them on the hub; if not, `touch -d` each file back]. Kinetic's rules
   (`REQUESTS.md` K8): never write `tunables.json` or `server.json` by hand (only the backup copy goes back); a
   restored `autos/` or `robot/robot3d.json` file with a new time can beat the APK copy, because the newer copy
   wins; and deleting the flag file turns competition mode off, so it is restored exactly as it was. reinstall the StarterBot app from the team repo at the recorded commit,
   select the team's configuration, and run the team's "00 Robot Check". Robot Check also confirms the snapshot is
   unchanged: the hashes and modification times of the Kinetic folder and the flag file equal the step 2 values. The session ends only when
   both pass.

**Safety (firm):** anything that moves runs on blocks unless the card needs the floor; the user is present for any
motion; `FieldLabGuard` compiles Queen Bee's `kinetic/gaps/BetaPrompts` through FieldLab's shared source set (the
one robot-agnostic class it takes; 9.8), so it asks "Robot on blocks? (A to confirm)" or "Floor test, user present?
(A to confirm)" and follows the one button rule (A confirms; X, B, and BACK always stop; any other button stops unless
the card declares it as a key), and it adds a 0.6 power clamp unless the card names a higher clamp; nothing runs
during a match. The Kinetic session drives only the Kinetic app, never the Driver
Station, and never starts motion. FieldLab cards are Queen Bee's own OpModes, not Kinetic tests, so Kinetic's
one-person guards (`SOLO-TESTING-SPEC.md`) do not cover them; `FieldLabGuard` uses `BetaPrompts`' rule, and each card
names its start kind in Kinetic's words so one person runs every test the same way (8.4).

### 8.3 Data flow

```mermaid
flowchart LR
  FLR["FieldLab runs (CSV + Kinetic recordings)"] --> AN["FieldLabAnalyze (laptop)"]
  AN --> FJ["data/fieldlab.json (measured numbers only)"]
  FJ --> EM["emit.py: TagMap, FieldGeometry checks, wall gate defaults"]
  FJ --> SIM["Sim: SimTiming, IoCostTable, LoopPeriodSampler, plants, game model"]
  FJ --> BUD["Budget tests: hub factor F, loop-period prediction"]
  FJ --> GATE["Gates D1, D4 (section 11)"]
```

Shape of `data/fieldlab.json` (keys only; numbers come from the runs):

```json
{
  "schema": "queenbee.fieldlab/1",
  "txCostsMs":   { "bulkCH": {}, "bulkEH": {}, "i2cPinpoint": {}, "i2cRev2m": {}, "i2cImu": {}, "i2cColorV3": {},
                   "writeMotorCH": {}, "writeMotorEH": {}, "writeServo": {}, "writeCrServo": {}, "modeChange": {},
                   "batteryRead": {} },
  "loopPeriodMs": { "quiet": {}, "busy": {}, "spikes": {} },
  "cpuFactor":   { "K1_rk4": 0, "K2_filter": 0, "K3_lookup": 0, "K4_median": 0, "K5_search": 0, "K6_build": 0 },
  "fieldCheck":  { "insideWallMm": {}, "wallTopMm": {}, "hive": {}, "flowers": {}, "tapes": {} },
  "pinpoint":    { "scaleErrPct": {}, "headingDriftDegPerMin": {}, "noiseMmPerM": {} },
  "drive":       { "tileTractionMu": {}, "modelFitR2": {} },
  "impact":      { "wall": {}, "flowerBase": {} },
  "wallSensors": { "gobilda3124": {}, "rev2m": {} },
  "limelight":   { "latencyMs": {}, "fps": {}, "poseSigma": {}, "blurLimitDegPerS": {} },
  "hiveTags":    { "upState": {}, "downState": {} },
  "hiveTip":     { "swingS": {}, "settleS": {}, "spillReachIn": {}, "thresholds": {} },
  "balls":       { "rollDecelMps2": {}, "bounceTile": {}, "rimInRate": {} },
  "videoSync":   { "ledDelayMs": {} },
  "kineticCost": { "publishUsPerTopic": {}, "inputsUsPerGroup": {}, "competitionModeUs": {} }
}
```

Every distribution entry holds `n`, `p50`, `p95`, `p99`, `max`, and a histogram in fixed bins.

### 8.4 Test cards

Each card is a Test Day checklist (`docs/procedures/fieldlab/FL-xx.md`) plus one OpMode. "Blocks" means wheels off the
floor; "floor" means the user is present and the area is clear.

**Start kinds** (`SOLO-TESTING-SPEC.md` 2.2 words, so one person can run each card alone): **Read** = nothing moves,
one press starts it; **Hand** = robot unpowered, the person moves it; **Stand-back** = powered, a 3 s countdown on the
Driver Station after A, the person stands clear; **Walk-up** = powered with hands on the robot, a 10 s countdown, and
the Driver Hub in hand as the reachable stop.

| Card | Start kind |
|---|---|
| FL-01, FL-03, FL-14, FL-15, FL-16 | Read (FL-01's and FL-16's cable and I2C pulls are steps the person does with outputs at zero; FL-16's hand turn is a Hand step on blocks) |
| FL-02 | Stand-back (on blocks) |
| FL-04, FL-11, FL-12 | No robot code (tape, video, or hand steps) |
| FL-05 | Hand (pushes and hand drives), then Stand-back for the still drift run |
| FL-06, FL-07, FL-09 (turning part) | Stand-back (floor, user present) |
| FL-08, FL-09 (still parts), FL-10, FL-13 | Read at each placed pose; FL-08's moving part is Stand-back |

**FL-01 Hub transaction costs** (blocks). *Robot-agnostic because:* it times the hub, not the robot.
- Steps: for each kind, 2,000 timed calls after 200 warm-up calls, in MANUAL bulk mode: a CH bulk read and an EH bulk
  read (first read after `clearBulkCache`), a Pinpoint `update`, a REV 2m read (test bracket), a hub IMU read, a Color
  V3 read (if one is on the StarterBot), a CH and an EH motor `setPower` alternating 0.05 and 0.06 (so no layer skips
  it), a servo `setPosition` alternating, a CR servo power alternating, a `setMode` change, a battery voltage read.
- **REV 2m blocking (ARCH 5.5, decision 14):** the time of one SDK `getDistance` call back to back and spaced 20, 33,
  and 50 ms apart (does it wait for a measurement?), and the register-level path: the result-ready status poll alone,
  and the range read plus interrupt clear. If the non-blocking path is not possible through the SDK's I2C API, the
  card says so and decision 14 (an analog front sensor) is raised.
- **Expansion Hub timeout (ARCH 7.2):** on blocks with EH outputs at zero, the user pulls the RS-485 cable; the card
  times the first failing EH bulk read and one EH `setPower`, then the reconnect. Feeds `ehTimeoutMs` for the sim's
  hub-link plant, the quarantine probe rate, and **`EH_PROBE_MAX_MS`** (the probe-loop cap of ARCH 7.2). Also checks
  whether a probe on a side thread stalls CH transactions (the only way a side-thread probe is ever allowed).
- **Failed I2C read (ARCH 7.2):** on blocks, the user unplugs the Pinpoint, then S1, then the I2C wall laser; the card
  times one failed read of each and how the SDK reports it (exception, zeros, or stale values). Feeds `I2C_SLOW_MS`
  and the per-device back-off.
- Accept: 2,000 samples per kind; the run repeated on two days differs by under 20% in p50 [est].
- Feeds: `txCostsMs`, the sim's `IoCostTable` (checked by `LoopPeriodSampler`), `LoopPeriodPredictionTest`, and the lever choice in ARCH 5.7
  (lever 4 depends on CH vs EH write cost).

**FL-02 Loop-period histogram** (blocks). *Robot-agnostic:* a synthetic loop with Queen Bee's transaction mix.
- Steps: run a loop that does exactly the quiet mix (2 bulk, Pinpoint, paced I2C, 6 writes) and the busy mix (2 bulk,
  Pinpoint, Color V3, paced I2C, 10 writes) for 10 minutes each, with Driver Station telemetry at 5 Hz; once with a
  Kinetic laptop connected and once in competition mode. In the busy run, the Limelight poller runs at its pipeline
  frame rate (not a fixed 100 Hz) and a worker thread runs a synthetic worst-case plan (432 sequences, 600 nodes) every 0.5 s.
- **GC and the worker:** record each GC pause the runtime reports and each loop over 40 ms with the nearest GC time;
  read the OpMode thread's and the worker's priority and CPU group (`/proc/self/task/<tid>/cgroup`) and the plan
  time with the loop running (ARCH 5.2 worker priority). Repeat with a Pedro follower on a synthetic path inside the
  loop (GC with Pedro following, 3.6) and with a worker pathfinder call every 2 s (its GC cost on the main loop).
- **First 2 s after START:** 20 runs of INIT (with the `InitWarmup` of 3.2) then START; the loop periods of the first
  2 s are reported on their own, with and without the warm-up.
- Accept: 30,000 loops per mix; spikes over 40 ms counted with their times.
- Feeds: `loopPeriodMs` (the spike process for the sim), the gate D4 forecast.

**FL-03 CPU factor and surface rebuild time** (hub only, nothing moves). *Robot-agnostic:* pure math kernels.
- Kernels in `shared/bench` (the same code `BenchKernelsTest` times on the laptop): K1 RK4 flight (500 steps with drag
  and Magnus), K2 a 3-state filter update, K3 a golden-section search of 20 bilinear lookups on a synthetic surface of
  69 x 3 x 131 cells, K4 a median of 5 plus a slew limit, K5 a worst-case planner search (432 sequences, 600 nodes) on a synthetic task table, K6 a
  small synthetic surface build (1,000 cells with RK4 and secant solves), K7 the Kinetic pathfinder on a field-size
  grid with the static keep-outs plus one partner circle (`KineticPathfinder.find`: grid build time and call time,
  and the bytes allocated per call).
- Steps: each kernel 20 runs of 10,000 calls after 5,000 warm-up calls; report ns per call.
- Accept: run-to-run spread under 10% [est].
- Feeds: `cpuFactor` (F per kernel, section 3.2), the shot-surface rebuild estimate (laptop rebuild time x F of K6),
  (reported only; the one rebuild rule of ARCH 9.3 no longer depends on it), and from K7 the live-planning hub time
  that decides which uses may call the pathfinder live (ARCH 11.1).

**FL-04 Field geometry check** (no robot motion; tape measure, a laser distance meter, a level). *Robot-agnostic:*
it measures the field.
- Measure every [MEASURE] key of `data/field.json` on the team's practice field, by the methods of
  `docs/FIELD-MEASURE.md`, and compare with the manual nominals (drawing numbers carry +/-1 in, manual 9.1, unchanged in
  TU13): inside size wall face to wall face (about 144 in, 9.2), the bottom rail's inset from the wall face (the manual
  gives one wall plane), wall top height (no manual value; 12 in is only a planning value) and the clear panel's height
  band against the wall-sensor lenses (z 256 and 153.5 mm), tile seams (about 24 in, 9.2), HIVE frame position (the
  49.46 x 38.95 in frame centered, 9.6) and pivot height (43.95 in, 9.6), up CELL lip height (53.5 +/- 0.5 in, FAC
  1.13), the aim point and the tag row heights and distances out (`hive.aimZ`, `hive.aimOut`, `hive.tagRowUp`,
  `hive.tagRowDown`), the tag order inside each sticker (IDs by CELL: red rear 30 to 33, red audience 34 to 37, blue
  audience 38 to 41, blue rear 42 to 45, 9.9; the order within a sticker is not in the manual), FLOWER axis positions,
  the FLOWER's lower ring top (about 0.4 in, 9.7) and whether its feet rest on the tile, the base plate's size and
  center bore, and any screw in it, the middle ring underside (the 3.55 in Retrieval Opening, 9.7, planned from the tile: the lower of its two readings, the other starting at the lower ring top; which surface
  G418's Retrieval Opening is measured to is a rules question for the user [VERIFY with the user]), the top opening
  (4 in at 21.5 in, 9.7; FAC 1.7) and the top ring's depth, which CELL is up at the start [VERIFY against the TU13 setup
  figure], LOADING ZONE tape (11 in deep, FAC 3.4; 23 in wide, 9.3), and GARDEN tape (23 x 2 in, 9.3).
- Accept: each item measured twice by two people; differences beyond the manual's +/-1 in are flagged.
- Feeds: `fieldCheck`; the sim's "as-built" field variant (6.5); each measurement replaces its [MEASURE] default in
  `data/field.json` (`docs/FIELD-MEASURE.md`); a manual value that the field disagrees with beyond the manual's tolerance
  is reported to the user before it is used.

**FL-05 Pinpoint accuracy and drift** (floor, 0.4 power clamp). *Robot-agnostic:* the Pinpoint and its pods on field
tiles (the StarterBot's pods must be the same goBILDA 4-bar model to count [VERIFY]).
- Steps: push test (12 in by hand along a straight edge, 10 times each axis); drive a 3 m square and a figure-8 by hand
  at low speed, 10 runs each, ending on the taped start; measure the end pose with a tape (+/-2 mm) and heading
  against a tile seam (+/-0.5 deg); 5 minutes still for drift.
- Feeds: `pinpoint` (the sim plant's scale, noise, and drift), the `PoseUncertainty` process noise (and the estimator's odometry std devs) per meter and per
  radian.

**FL-06 Drive shapes and tile traction** (floor, up to 1.0 power with the user present). *Robot-agnostic:* it checks the
plant structure and the tiles' grip, not the StarterBot's tuning.
- Steps: power steps 0.2, 0.4, 0.6, 0.8, 1.0 forward, strafe, and turn (3 each); a slow power ramp until wheel speed
  and Pinpoint speed disagree by more than 5% (traction limit); stopping distance from full speed. **Tile friction mu**
  two ways (`SIMULATORS.md` 11.1 item 8; never an FRC carpet value): a tilt test (a tile on a ramp raised until a
  wheel module or a weighted mecanum wheel slides, mu = tan of the angle) and a wall push (drive square into the wall
  at rising power and read the wheel slip point against a force gauge).
- Accept: the first-order model with a dead zone and a traction limit fits with R^2 of 0.95 or more, or the plant
  structure changes.
- Feeds: `drive` (structure check for the sim plant, 6.11; tile traction for GripForce mecanum wheels only if the
  StarterBot uses them [VERIFY]).

**FL-07 Impact signatures** (floor, 0.3 m/s or less, user present). *Robot-agnostic:* contact with the field's own walls
and FLOWER base plates.
- Steps: drive square into the perimeter wall at 0.1, 0.2, and 0.3 m/s (5 each), and nose-in into a FLOWER base plate at
  0.2 m/s (the dock speed); the hub IMU is read every loop in this test only; log Pinpoint speed and wheel speed; drive
  over tile seams at the same speeds as a false-alarm check.
- Feeds: `impact` (the `ContactAnchors` stall and spike thresholds; the sim collision model).

**FL-08 Wall sensors on the real field walls** (blocks on a cart or the StarterBot, then floor at 0.3 m/s).
*Robot-agnostic:* Queen Bee's sensor models on a test bracket at Queen Bee's lens heights (256 mm and 153.5 mm) with the same
window recess (15 to 20 mm) [VERIFY the sensors are on hand].
- Steps: at 60, 100, 150, 200, 253, 280, 400, and 600 mm from the wall panel, at yaw 0, +/-5, +/-10, +/-15, +/-20 deg, 200
  samples each: mid-panel, at a panel joint, near a corner (two walls in the cone), facing a FLOWER base plate and
  pipes, with a POLLEN and a NECTAR at 100 and 200 mm in the cone, and with a robot-sized box in the cone; then while
  moving along the wall at 0.3 m/s; time between new values.
- Accept: the +/-30 mm gate, the 15 deg square limit, and the clean ranges (253 and 280 mm) are confirmed or new values
  are proposed to the user (these are user decisions [VERIFY on the bench]).
- Feeds: `wallSensors` (bias and sigma vs range and angle, panel vs rail, blocked signatures, dropout rate, update
  interval) for the sim plant and the `WallUpdate` defaults.

**FL-09 Limelight latency, frame rate, and blur** (blocks, then turning in place on the floor). *Robot-agnostic:* the
Limelight 3A model the robot uses (the StarterBot has one).
- Steps: (a) the Limelight's own reported capture and pipeline latency [VERIFY the API fields]; (b) a light command to
  detection time with a color pipeline (total delay including USB); (c) frames per second over 60 s with 1, 2, and 4
  tags in view; (d) turning in place at 30, 60, 90, and 180 deg/s: detection rate and pose noise vs turn rate.
- Feeds: `limelight` (latency and frame-rate distributions for the sim; the `STALE` limit (100 ms [est]) and
  `TURNING_TOO_FAST` limit (90 deg/s [est]) in `TagUpdate`).

**FL-10 HIVE tag poses per tilt state, and pose accuracy** (floor, robot parked at taped poses). *Robot-agnostic:* the
tags' positions on the team's HIVE and the camera model's accuracy.
- Steps: place the robot at 12 or more taped, tape-measured poses (1.0 to 3.0 m from the HIVE, bearings -30 to +30 deg),
  record 200 frames at each; tip the HIVE by hand to its other state and repeat; tape-measure the tag plate corners as a
  check. Solve each tag's field pose by least squares over all views. If possible, use a bracket at Queen Bee's 36 deg
  pitch in portrait [VERIFY the bracket].
- Also record which tag id is at which position in each 4-tag cluster (ids by CELL from TU13: red rear 30 to 33, red
  audience 34 to 37, blue audience 38 to 41, blue rear 42 to 45; the order within a cluster is not in the manual, 9.9).
- Accept: each tag's solved position agrees with the tape check within 10 mm [est].
- Feeds: `hiveTags` (the `TagMap` per tilt state, through `emit.py`) and `limelight.poseSigma` (noise vs range and view
  angle). Only measured tag poses are committed; no tag pose read from the official field CAD is ever committed.

**FL-11 HIVE tip timing** (no robot; balls by hand; 240 fps video). *Robot-agnostic:* field behavior.
- Steps: tip the HIVE 10 times from each state following the tip model (`AUTO-PLANNER.md` 4.2), placed and tossed; film
  from the side with a scale bar.
- Feeds: `hiveTip` (swing time, settle time, spill reach, fall window, real thresholds) for `HiveModel`'s mid-tip and
  fall-window timers and the sim's tip model.

**FL-12 Balls on the field** (no robot). *Robot-agnostic:* ball and field behavior. (Ball mass, size, bounce, and squish
on the bench are separate procedures in `docs/procedures/`.)
- Steps: roll POLLEN and NECTAR across tiles at known speeds (video) for rolling deceleration; drop on tiles from 0.5,
  1.0, and 1.5 m for the bounce coefficient; toss balls by hand at the CELL lip from the shooting side, 50 times, to
  estimate how often a rim hit falls in.
- Feeds: `balls` for the sim's floor and rim models (6.4).

**FL-13 Video sync light** (blocks). *Robot-agnostic:* the hub, the light, and the camera.
- Steps: command the goBILDA RGB indicator (or the StarterBot's light) to flash a pattern, log the command times, film at
  240 fps; measure the delay from command to visible light.
- Feeds: `videoSync.ledDelayMs`, used by `ShotFitCli` to tie video time to log time for Queen Bee's shot video later.

**FL-14 Kinetic publishing cost on a hub** (hub only, nothing moves). *Robot-agnostic:* Kinetic's cost on a hub.
- Steps: time `Kinetic.topic(name)` looked up once and its `put` (changed and unchanged values) for 10, 50, and 100
  topics, `Kinetic.group(prefix)` puts, and `Kinetic.inputs(group, inputs)` for a 10-field and a 30-field
  `@KineticInput` object, then the same calls in competition mode, 10,000 calls each. Call shapes: `topic` and
  `group` are shipped (`INTEGRATION.md` 1.1, `ROADMAP.md` 3); `Kinetic.inputs` and `@KineticInput` are in the pin from
  `item/tpl`, undocumented and Moving until 1.10.0 (`INTEGRATION.md` 1.2), so the card re-checks the signature at
  each re-pin; in competition mode every call returns after one check (`INTEGRATION.md` 3(g)). Also record the bytes
  allocated per call (a put boxes a number only on change, `INTEGRATION.md` 4.1).
- Feeds: `kineticCost` (the practice budget of 1.5 ms in 3.3, the slice size in `Publisher`). The numbers also go to the
  Kinetic session as a generic report with round numbers (section 9). FL-14 runs on the StarterBot hub and is not a KB
  test; Kinetic's KB-45 (inputs cost, tier A) runs on Queen Bee's hub with Queen Bee's own subsystems (9.1).

**FL-15 SD-card stall** (hub only, nothing moves). *Robot-agnostic:* the hub's storage.
- Steps: write log-sized records (600 and 2,000 bytes) at 50 Hz for 10 minutes through a copy of `LogWriterThread`,
  once on a good card and once on a slow card, with an `fsync` every 1 s; record every write and `fsync` over 20 ms.
- Accept: the longest stall, the stall count per minute, and the 99th percentile.
- Feeds: the ring size of ARCH 15 (1 to 2 s of worst-case records), the SD-stall fault row in 6.7.

**FL-16 Pinpoint reliability facts** (added 2026-12-14; hub, Pinpoint, and pods, robot on blocks, nothing driven;
only if the user allows it under decision A10). *Robot-agnostic:* the goBILDA Pinpoint's own behavior, the same on any
robot (`AUTO-SPIN.md` 8.3 lists these as unproven).
- Steps: (1) read `getDeviceVersion()` and turn on CRC if 3 or newer; (2) time a `resetPosAndIMU` and a
  `recalibrateIMU` (CALIBRATING to READY), 20 times each; (3) after a `recalibrateIMU`, is the heading kept or set to 0;
  (4) write a position during CALIBRATING: kept or dropped; (5) power-cycle the Pinpoint (unplug its I2C cable 2 s) and
  read back the offsets, directions, and resolution; (6) turn the pods by hand at a steady rate during a zero, then
  hold still: the measured drift against the hand rate (the C1 mechanism, on the bench); (7) with CRC on, unplug the
  I2C cable for 0.5 s: `FAULT_BAD_READ`, never (0, 0, 0); (8) the hub IMU drift over 30 s and 150 s still.
- Accept: each answer recorded with its count; no driving at any step.
- Feeds: `LOCALIZATION.md` 6.6 [VERIFY] items, the sim's gyro-zero model (18.2), `HEADING_SEED_TRIP_DEG`, and the
  StarterBot patch notes in `research/auto-spin/` (the team decides; FieldLab never changes the team code).

### 8.5 FieldLab's own tests

`FieldLabAnalyzeTest` (laptop): each card's analysis on a recorded sample CSV gives known numbers (fits, percentiles,
the tag least-squares solve on synthetic views with known tags within 0.1 mm). `FieldLabOpModesTest`: every OpMode is
named `FL-xx`, uses `FieldLabGuard`, and imports nothing from Queen Bee's `TeamCode`. FieldLab builds in CI (10.1).

## 9. Kinetic beta tests on Queen Bee (hooks and procedure)

`BETA-TESTS.md` is FINAL (2026-12-11): 60 KB tests, tier A 29, B 13, C 9, D 9. `KINETIC-PLAN.md` 27 holds the Kinetic
side of the same procedure (the goals of each case in 27.5, the old QB-BT to KB map in 0.1). Kinetic is redesigning
its test and tuning pages for one person, so every Queen Bee run card names the KB id, the goal, the preconditions,
the safety, and the numbers to record, never today's page steps; the steps are Kinetic's, in its `BETA-TESTS.md`, and
the KB row's own pass line wins (`KINETIC-PLAN.md` 27.5). **No KB test runs on the StarterBot.** Queen Bee never
uses the app's Install or Update Kinetic on the pinned repo (`BETA-TESTS.md` 1.1; `INTEGRATION.md` 2.4).

### 9.1 Tiers and where they run

| Tier (`BETA-TESTS.md` 2) | Count | Where on Queen Bee | Earliest milestone |
|---|---|---|---|
| A, hub only (nothing moves, except KB-11's and KB-48's motion steps, which run on blocks with the user present and are skipped on a bare hub, 9.4; Kinetic fixed its tier A header, B7) | 29 | Queen Bee's hub | M9 bring-up day 1, or earlier on Queen Bee's own hub if the user allows it (`KINETIC-PLAN.md` 29, item 1) |
| B, on blocks | 13 | Wheels off the floor, mechanisms inside soft limits | After gate D4 |
| C, on the floor | 9 | Open floor, clear space up to 96 by 96 in (`BETA-TESTS.md` tier C), user present | After gate D5 |
| D, on a field | 9 | The team's field with tags and walls, user present | After gate D6 |

Three homes for a moving KB test (ARCH 14.1 is the one list; `KINETIC-PLAN.md` 0.1 and 27.5 give each test's goal):
- **Kinetic's own OpModes, Kinetic-driven** (Drive Tuning, Mechanism Tuning, Device Tester, the Shooter page's
  Flywheel tuner): KB-23 to KB-32, KB-50, KB-51, KB-52, KB-54, and KB-53's Flywheel tuner part. They run under
  Kinetic's guards only. Queen Bee never wraps them, so no 0.6 clamp applies. Before each one the person reads
  `docs/beta/LIBRARY-OPMODE-SAFETY.md` (the G26 checklist, headed `KINETIC-GAP SOLO-C`, `KINETIC-PLAN.md` 27.3
  item 6).
- **`QbShotCalibration` under `BetaGuard`:** KB-53's shot-detection and live `SHOT_TABLE` part, KB-58, and KB-59.
  The 0.6 clamp caps these shots at about 120 in until the user answers `SHOT-PHYSICS.md` 22 open item 6.
- **`opmodes/beta/QbBeta_<nn>_<Name>` under `BetaGuard` (9.8):** the tests that need Queen Bee's own code, for
  example KB-35 (9.7), KB-36, KB-41, KB-45, KB-55 (Kinetic's own auto runner in `QbBeta_55_AutoRunner`, run with
  competition mode off, T9; no Pedro follower in that OpMode), and KB-56. KB-55's B1 step, `QbBeta_55_B1Check`, is
  INIT only and moves nothing, so it needs no `BetaGuard`: it turns competition mode on by its own code request,
  records what the choosers return (the bug), runs Kinetic's workaround picker (`KineticAuto.load` and
  `setAlliance`; D-pad keys in INIT), records the values again, and on STOP clears its request and calls
  `KineticAuto.reset()` (`KINETIC-PLAN.md` 0.5 and 27.5 QB-BT-18).

Tests that move nothing (most of tier A, and the app-only KB-38 and KB-40) need no wrapper; the person still follows
9.3.

### 9.2 Order of testing

Inside the tiers that Queen Bee's gates have opened (9.1), the order is `BETA-TESTS.md` 3, unchanged:

| Step | KB tests | Needs |
|---|---|---|
| Start | KB-01, KB-07, KB-10, KB-11 (the link and the safety stop every other test relies on) | The pin |
| 1.9.0, 1 | KB-02, then KB-03 | The pin |
| 1.9.0, 2 | KB-05, KB-04, KB-06 | `lib/qb-prerelease`; KB-06's self-check page needs a dev build from `train-dg` |
| 1.9.0, 3 | KB-13, KB-38, KB-39, KB-59 | `lib/qb-prerelease`; KB-13, KB-38, and KB-59 need a dev build from `train-r3d` |
| 1.9.0, 4 | KB-41, KB-40, KB-44 | Dev build from `train-tpl`; KB-40's Kinetic-built `.fmap` comes from the Kinetic session |
| 1.10.0, 5 to 9 | KB-33, KB-14, KB-08; KB-20 (KB-34 and KB-37 BLOCKED until the import dialog is in a train); KB-09; KB-45; KB-54, KB-60 | KB-54 and KB-60: dev build from `train-practice2` |
| Then the rest | KB-22, 42, 23, 24, 27; KB-28, 52, 30, 31, 32, 56; KB-25, 26, 50, 51, 53, 29; KB-55, 35, 36, 58; KB-43, 46, 47, 48, 12, 15, 16, 21 | Shipped features |
| Scratch builds | KB-17, KB-18, KB-19 | Third-party libraries, each with the user's OK (`BETA-TESTS.md` 1.2 rule 7); the Queen Bee app is restored on the hub afterward (rule 1) |
| Optional, held | KB-57 (optional); KB-49 once the camera-pose helper lane is in a train | |

A dev build reports VERSION 1.8.3 like every pre-release, so the result entry always names its commit and branch
(`BETA-TESTS.md` 1.1). A test whose tier is not open yet waits; the order is not bent to reach it.

### 9.3 Procedure for one KB test

1. **The user's OK** for this hub session (`BETA-TESTS.md` 1.2 rule 1).
2. **Pin check.** The robot build carries the pinned copy named in `kinetic.pin` (commit de5542d, tree f6947a8, or the
   newer pin); `KineticManifestTest` passed on that build and `tools/precheck`'s tree-hash check is clean
   (`INTEGRATION.md` 2.4 step 5). VERSION is never the check.
3. **Run card.** `docs/procedures/beta/KB-xx.md` (a Test Day checklist): the KB id, the goal, the tier and
   preconditions, the safety, the start kind of each powered step (9.4), the numbers to record, and the stop
   condition. It names no page steps; it points at the KB row.
4. **Tell the Kinetic session first** before any Kinetic-driven step that moves a motor or servo, and wait for its
   answer (`KINETIC-PLAN.md` 27.3 item 5).
5. **Who clicks (`BETA-TESTS.md` 1.2 rule 5).** A Kinetic session never drives the Driver Station and never starts
   motion. A click on a Kinetic page that moves the robot (Mechanisms, Drive Tuning, Shooter, Auto Builder; the
   Kinetic-driven runs of 9.1: KB-23 to KB-32, KB-50, KB-51, KB-52, KB-54, and KB-53's Flywheel tuner part) is
   made by the user, or by the Queen Bee session with the user present, never by a
   Kinetic session.
6. **Start on the Driver Station.** A person starts the OpMode (a `KB-xx` OpMode in group "QB Beta", or Kinetic's own
   library OpMode). Every motion is inside an OpMode a person started (`KINETIC-PLAN.md` 27.3 item 4).
7. **Safety, all tiers above A:** the user present (rule 3); on blocks unless the tier needs the floor (rule 2; the
   one exception is KB-26 and KB-53, which fire real pieces into a net with the launch path and the net area clear of
   people); never in a match or at an event's competition time (rule 4, R704 and R904; `MATCH_LOCK` builds refuse
   every beta OpMode); never stall a motor or cause a brownout on purpose (rule 6). A failed safety step ends the
   test as BLOCKED with the reason.
8. **Record.** Battery volts at the start of every tier B, C, or D run. `BetaLog` writes the run to the input log and
   `/sdcard/FIRST/queenbee/beta/<id>_<date>.json`, marks the start and end with `Kinetic.mark`, and shows a one-line
   summary.
9. **Results** into `docs/kinetic-beta-results.md` (9.5).
10. **Report.** Anything sent to Kinetic uses generic wording and round example numbers, no team number, robot name,
    event, or person (`kinetic-requests.md` rules; `BETA-TESTS.md` 1.3); a bug report has numbered repro steps and
    gets the next B number in `kinetic-requests.md`.

### 9.4 One-person start kinds, and Kinetic's one-person checks

**Start kinds.** Each run card names, for each powered step, the start kind in the words of `SOLO-TESTING-SPEC.md`
2.2, so one person runs every test the same way. Kinetic's pages pick the kind themselves once Phase A is in an app
build; the run card says which one to expect, and a different one is a finding.

| Kind | When | Rule on Queen Bee |
|---|---|---|
| Read | Nothing moves: the tier A tests (KB-01 to KB-21, KB-42 to KB-49) except the motion steps named below, and CHECKS that only read | One click, no countdown |
| Hand | The robot is unpowered and the person moves it: Pinpoint pushes and spins (KB-30, SOLO-2), servo sweeps with marks (KB-24) | The person waits for the still prompt (`stillS` 4 s) before each push |
| Stand-back | Powered, the robot moves itself: most tier B and C steps (KB-23, KB-25, KB-27, KB-28, KB-30's VMAX and braking, KB-32, KB-50's Measure automatically, KB-52), and the motion steps inside two tier A tests: KB-11's "start a mechanism or device test, then turn competition mode on" and KB-48's Basic Device Tester on each device. Those two run **on blocks with the user present**, even though the tier is A, and are skipped on a bare hub (Kinetic's fix to its tier A header, B7) | 3 s countdown, never under 3; nobody within reach |
| Walk-up | Powered with the person's hands on or near the robot: KB-26 and KB-53 Burst fed by hand (only with the user's OK, `KINETIC-PLAN.md` 29 item 4), Pedro hold and LOCALIZATION from the gamepad (KB-30, SOLO-7), Mark in 5 s on the lift (SOLO-8) | 10 s countdown from a click, 3 s from the gamepad chord; only with the gamepad remote ready or "The Driver Hub is in my hand" confirmed |
| Hold | Mechanism JOG only | Press and hold; release stops |

Queen Bee's own `QbBeta_*` OpModes start on the Driver Station, so they use the same words through `BetaGuard`
(9.8): Read for tier A (no prompt), and for a moving test, A to confirm in INIT, then Driver Station START, then a 3 s
countdown on the Driver Station (Stand-back) or 10 s with the line "Driver Hub in hand" (Walk-up) before any output.
`kinetic/beta/kb-ids.txt` stores each id's tier and start kind; `BetaOpModeListTest` checks them.

**Queen Bee's watchdog gap.** Phase A's frozen-pose watchdog uses the drive wheel encoders, and Queen Bee has none,
so on a Pedro follower run (KB-30, KB-31, KB-32, KB-56) only the run's cap and the stop inputs bound it. The run card
for each says so, and the person holds the Driver Hub with a thumb on STOP (`KINETIC-PLAN.md` 12 and 27.5 QB-BT-14).

**Kinetic's one-person checks** (`SOLO-TESTING-SPEC.md` 13 items 1 to 11, mapped in `KINETIC-PLAN.md` 27.7 as
SOLO-1 to SOLO-11) run on Queen Bee once Kinetic says Phase A has integrated, with the installed app and the pinned
library, the same safety as KB tests, and results headed `### SOLO-n, run n` in the same file. Tiers: SOLO-1 B
(every stop input, record whether display sleep stops the run or it ends at its cap); SOLO-2 C (push tests alone);
SOLO-3 B then C (**Queen Bee is the "no drive encoders" case**: record that the watchdog does not run and that the
run still ends at its cap, as evidence for Phase C's robot-side frozen-localizer stop); SOLO-4 C (Pedro 3 profile
budgets only); SOLO-5 not run (Pedro 2.x, listed as not run); SOLO-6 B; SOLO-7 C; SOLO-8 B; SOLO-9 B and D; SOLO-10
A; SOLO-11 B (flywheel MAX SPEED asks once per session). The spec's own rule holds: the robot's name stays out of
anything sent to Kinetic.

### 9.5 Results file (`docs/kinetic-beta-results.md`)

One entry per run, in `BETA-TESTS.md` 1.3's template exactly; measured numbers are allowed here (requests use round
numbers):

```
### KB-07, run 1
- Kinetic library commit: de5542d (tree f6947a8) or the newer pin Kinetic named      - App: installed 1.8.3, or dev <commit> from <branch>
- Date: YYYY-MM-DD                                    - Tier: A / B / C / D
- Result: PASS / FAIL / BLOCKED (blocked by: ...)
- Observations: what happened, numbers measured (units), anything surprising
- Logs or recordings: file names (RC log, Kinetic recording, WPILOG, screenshots, short video)
```

Queen Bee fills Observations with the numbers and units, the battery volts at the start for B, C, and D, `BetaLog`'s
summary line, the Queen Bee build hash, and whether a report was sent to Kinetic.

Rules from 1.3: a FAIL states the exact message or value; a BLOCKED names the missing piece; runs are named "run 1",
"run 2", or "practice round 3", never with an event name, match number, team number, or person's name. Queen Bee's
extras (the `BetaLog` line, the build hash, the report flag) go under Observations, so the entry still parses as
Kinetic's template. `BetaResultsFormatTest` (desktop, in `tools/precheck`) checks every entry has the seven fields in
Kinetic's five-line layout (library commit and app on one line, date and tier on one line, then result,
observations, and logs), a known KB or SOLO id, a battery reading for tiers B to D, and none of the banned names (the team number and
the robot's name from `QbConfig`).

### 9.6 Re-pin re-tests

Each new Kinetic pin (ARCH 14) runs: the whole unit suite, replay parity on the golden logs, `CompetitionParityTest`,
the allocation ratchet, the budget report, `KineticSimHostSmokeTest` first, `WpilogKineticOpenCheck`, and the tier A
start set (KB-01, KB-07, KB-10, KB-11). Then the KB tests for the Kinetic areas the new commit changed (from
`git diff --stat` between the two pinned trees), by `KINETIC-PLAN.md` 27.6:

| Area changed | Re-run |
|---|---|
| Topics, inputs, competition mode | KB-45, KB-11, KB-02 |
| Tunables | Queen Bee's own tunables round trip on the hub (old QB-BT-03: the loop index of the logged change, the listener thread, the saved value after a restart), with `KineticSetupTest` (4.17) and `QbTuningSpecTest` (4.1) |
| r3d | KB-13, KB-59 |
| dg (Device Tester, watch) | KB-05, KB-23 |
| Mechanism control, Mechanisms page | KB-50, KB-24, KB-26, KB-53's Flywheel tuner part, and the `KineticMechanismControl.update` bytes and time per call (the `ZeroAllocTest` Kinetic ratchet and `QbHubBenchmark`, 3.6; old QB-BT-22) |
| Drive tuning, adapters | KB-30, KB-31, KB-56 |
| Shooter page, Shot session | KB-53's shot part, KB-58 (`QbShotCalibration`) |
| Vision, estimator | KB-41, KB-08, KB-43, KB-39, KB-40 |
| Field drawing, 3D Field page | KB-36, KB-38, KB-59 |
| Auto Builder, project files, practice | KB-55, KB-57, KB-60 |
| Logs, WPILOG | KB-29, KB-12 |
| `KineticCore` SPI | `KineticSimHostSmokeTest` |
| `auto/KineticCommands` | `IvyWrapperEndTest`, then KB-35 (9.7) |
| A re-cut carrying Phase C | SOLO-1 to SOLO-11 again, and `BetaPromptsTest` re-checked against Phase C's buttons and numbers; nothing is removed (9.8) |
| A pin carrying a public `com.kinetic.KineticTestGuard` (request G42) | `BetaPromptsTest` and `BetaGuardTest` run against the import; then `BetaPrompts` is swapped for it and deleted (9.8) |
| A pin carrying Kinetic's B1 fix (`KineticAuto.Options` `defaultAuto` and `defaultAlliance`, 1.10.0) | `KineticAutoB1Test` with the defaults from `QbTuning`, then KB-55's B1 step on the hub; the picker is deleted |
| Every pin (`auto/KineticPathfinder`, `KineticTrajectoryGenerator`, `KineticCollision` changed or not) | The two-thread check in `PathServiceTest` (Kinetic's G22 statement, which the worker relies on) |
| The app in use moves to a build from Kinetic `main` 71740f7 or later (1.9.0, the heading-gain fix, G36) | KB-30 and KB-31's suggested heading kP against Pedro's own tuner again (T7: they should now agree) |

When Kinetic messages that it has revised the KB rows that named today's pages (`BETA-TESTS.md` status line), each
revised row is re-read before its next run; the run cards need no change, because they name only goals.

### 9.7 KB-35: Pedro Ivy command end conditions

KB-35 is tier C and Queen Bee's to run, because Queen Bee depends on `com.pedropathing.ivy:pedro:1.1.1` (ARCH 14.1).
The pinned wrappers (pinned source 7128e3c `auto/KineticCommands.java`, `fromIvy` and `toIvy`) load Ivy's
`com.pedropathing.ivy.Command` by name and read its end condition by name against `FINISHED_NAMES` (FINISHED, FINISH,
COMPLETED, COMPLETE, DONE, NORMAL, ENDED, SUCCESS) and `INTERRUPTED_NAMES` (INTERRUPTED, INTERRUPT, CANCELED, CANCEL,
STOPPED); the source comments that Ivy's set is unverified.
1. **Desktop first:** `IvyWrapperEndTest` (4.17) with the real Ivy 1.1.1 jar: each wrapper runs to its end, and every
   Ivy end-condition constant falls in exactly one of Kinetic's lists. A constant in neither list is a finding for
   Kinetic before any floor run.
2. **Floor run** (`QbBeta_35_IvyEnds`, tier C, Stand-back, user present): a short Pedro path through `fromIvy` that
   ends on its own; the same path cancelled by the person mid-run (X, B, or BACK, 9.8); a Kinetic command run through `toIvy`
   under Ivy's scheduler. Pass: each ends when it should, the drive goes to zero within one loop of the end, and the
   `Cmd/` log shows the end condition Kinetic recorded. Record the Ivy constant names seen.

### 9.8 `BetaGuard` and the one-person adapter (`BetaGuardTest`, `BetaPromptsTest`)

**Scope.** `kinetic/gaps/BetaPrompts` is **BUILD as a thin adapter** (request G42, headed `KINETIC-GAP G42: remove
when a pin carries a public KineticTestGuard`; Kinetic's answer: PROPOSE that class, TEAM-BUILDS until then) with
exactly the proposed `KineticTestGuard` signature (`KINETIC-PLAN.md` 27.2), and serves every Queen
Bee OpMode that moves hardware outside a match: the `QbBeta_*` OpModes, `QbShotCalibration`, every `opmodes/tuning/`
OpMode, and Robot Check's moving steps. FieldLab compiles the same source file, so `FieldLabGuard` follows the same
rule (8.2). `kinetic/beta/BetaGuard` (API in `KINETIC-PLAN.md` 27.2: 0.6 clamp, `MATCH_LOCK` refusal, time limit,
plus `BetaPrompts`) wraps only the `QbBeta_*` OpModes and the KB runs in `QbShotCalibration`. Kinetic's library
OpModes are never wrapped; the G26 checklist (WAIT, SOLO Phase C re-cut; Phase C is PLANNED on train-solo) covers
them. The 0.6 clamp stays Queen Bee's own: Kinetic's team-set power cap (G26) is PROPOSE. Because `BetaPrompts`
refuses in competition mode, Robot Check's moving steps are refused at an event while the flag file is on
([VERIFY with the user], README 6.3 BP1; default: moving steps in the pit before the pre-event flag step).

**The one button rule** (ARCH 14.1; each OpMode's declared keys in `PORT-MAP.md` 6.5): in INIT, **A** confirms each
prompt. During a run, **X**, **B**, and **BACK** on either gamepad always stop every output the same loop. Any other
button also stops unless it is one of the OpMode's declared keys (its exempt set); A is in every exempt set and never
stops. A `QbBeta_*` OpMode declares no keys besides A, so every other button stops there, LB or RB alone included.
LB+RB together has no meaning and never starts anything (Kinetic's gamepad-remote start chord on its own pages, spec
2.7). No exempt set holds X, B, or BACK.

**Removal rule.** `BetaPrompts` uses Phase C's buttons and numbers (`SOLO-TESTING-SPEC.md` 5). Phase C puts its guards
in Kinetic's own test runner, so nothing in it serves a team's own OpMode: at the re-pin that carries Phase C, Queen
Bee re-checks that the buttons and numbers still match and removes nothing. `BetaPrompts` goes when a pin carries a
public `KineticTestGuard` (9.6): its tests run against the import first, then the import replaces it.

| Rule | Test |
|---|---|
| A moving beta OpMode asks "Robot on blocks, wheels off the floor? (A)" for tier B, or "Floor test: is the user present and the area clear? (A)" for tiers C and D, plus "Kinetic session told before this Kinetic-driven motion? (A)" when `kineticDriven`; nothing moves before every A | Zero output before the last confirm |
| Start kind: tier A has no prompt and no output; a moving test waits for START and then the 3 s (Stand-back) or 10 s (Walk-up) countdown on the Driver Station | Zero output during the countdown; any button during it cancels |
| Power clamp 0.6 on every motor and CR servo through the global clamp | No output above 0.6 in 10,000 fuzzed commands |
| Refuses with a named reason: `MATCH_LOCK` on; Kinetic competition mode on; a HUB_ONLY test that asks for any power | Each refusal alone |
| During a run, X, B, or BACK on either gamepad stops everything the same loop; any other button not in the OpMode's exempt set stops too; A and the declared keys do not; LB+RB together starts nothing; the Driver Station STOP always wins | Exact zero sent in the loop of the press, for every button and each exempt set in `PORT-MAP.md` 6.5; a declared key never stops; an exempt set holding X, B, or BACK fails to build |
| Every motion test has a time limit, 30 s by default [est] | Zero output at the limit |
| Floor tests (C and D): drive stall and frozen-localizer stop with Phase C's numbers: drive power 0.3 or more for 0.75 s with pose speed under 1 in/s; a mechanism stop when its encoder speed stays under 2% of its max while powered | Scripted stall and frozen-pose cases stop within one loop of the window |
| Never in a match OpMode group; never `@Autonomous`; never `preselectTeleOp` | `BetaOpModeListTest` |
| `BetaPrompts` is the only class with the Phase C numbers, and it carries the `KINETIC-GAP G42` header; the library-OpMode checklist carries `KINETIC-GAP SOLO-C` | `GapAdapterHeaderTest`; source scan |
| `BetaPrompts`' public methods are exactly the proposed `KineticTestGuard` signature (`begin(name, tier)`, `exemptKeys`, `maxPower`, `timeLimitS`, `confirmed(g1, g2)`, `mustStop(g1, g2, power, speed)`), it refuses in competition mode, and `mustStop` allocates nothing | `BetaPromptsTest` (reflection against a checked-in signature list; allocation counted) |
| Tuning OpModes, Robot Check's moving steps, and FieldLab's guard use `BetaPrompts` (same rule, no `BetaGuard` clamp; their own limits apply) | `BetaPromptsTest` per OpMode; `FieldLabGuardTest` |

## 10. CI on GitHub Actions

### 10.1 Workflows

`ci.yml` follows the 9143 workflow shape (ARCH 18): pushes to `main` and pull requests; read-only permissions; a newer
run cancels the one it replaces; Java 17; Gradle cache; comments that tell a student how to read a red X.

```yaml
# .github/workflows/ci.yml (sketch; action versions as pinned when written)
name: CI
on:
  push: { branches: [main] }
  pull_request:
permissions: { contents: read }
concurrency: { group: ci-${{ github.ref }}, cancel-in-progress: true }
jobs:
  guard:                       # fast checks first: a red X here means a file must not be public
    runs-on: ubuntu-latest
    timeout-minutes: 5
    steps:
      - uses: actions/checkout@v4
        with: { fetch-depth: 0 }                          # whole history, for the author check
      - uses: actions/setup-python@v5
        with: { python-version: '3.12' }
      - run: python tools/guards/check_public.py
      - run: python tools/guards/check_authors.py --report   # report only (user decision 2026-12-14): lists non-noreply addresses, passes
      - run: python tools/qbdata/emit.py --check        # generated files match the committed JSON
  build-test:
    needs: guard
    runs-on: ubuntu-latest
    timeout-minutes: 30
    steps:
      - uses: actions/checkout@v4
      - uses: actions/setup-java@v4
        with: { distribution: temurin, java-version: 17 }
      - uses: gradle/actions/setup-gradle@v4
      - name: Build Queen Bee and run every unit test (timing budgets use the 3x CI margin)
        working-directory: QueenBee
        run: ./gradlew assembleDebug testDebugUnitTest -Pqb.timing=ci
      - name: Build FieldLab and run its tests
        working-directory: FieldLab
        run: ./gradlew assembleDebug testDebugUnitTest
      - uses: actions/upload-artifact@v4
        if: always()
        with: { name: reports, path: "**/build/reports/**" }
  sim-smoke:
    needs: build-test
    runs-on: ubuntu-latest
    timeout-minutes: 20
    steps:
      - uses: actions/checkout@v4
      - uses: actions/setup-java@v4
        with: { distribution: temurin, java-version: 17 }
      - uses: gradle/actions/setup-gradle@v4
      - working-directory: QueenBee
        run: ./gradlew simSet -Pset=pr
      - uses: actions/upload-artifact@v4
        if: failure()
        with: { name: sim-failures, path: QueenBee/build/sim/failed/** }   # WPILOG and score sheet of failing seeds only
```

- **Android SDK on the runner:** the hosted Ubuntu image ships an Android SDK [VERIFY for the image in use]; if it does
  not match the FTC SDK 12.0 compile SDK, add the setup-android action. `local.properties` stays out of git (it holds a
  local path).
- **`nightly.yml`:** a scheduled run (once a day, `main` only): `slowTest`, `monteCarlo -Pseeds=500`, the fault matrix
  with 20 seeds, the mismatch world, and `budgetReport` in `report` mode. Uploads the Mode 1 vs Mode 2 table and the
  budget report. A failure opens nothing automatically; it shows as a red X on the nightly run.
- **Time budget:** `guard` 1 min, `build-test` 12 min or less, `sim-smoke` 5 min or less [est].
- **No secrets** are used; nothing is deployed; the Kinetic copy is checked by `KineticManifestTest` inside the unit
  tests.

### 10.2 The public-repo guard (`tools/guards/check_public.py`)

Fails, naming the file and line, when any tracked file:

| Check | Pattern |
|---|---|
| Field CAD, models made from it, or numbers measured in it | Numbers: any that matches the local field inventory (where it exists, `CONFIG-GEN.md` 5.7), in the tree and the index, and in the pre-push hook in every commit the push sends (`check_public.py --commits`). Paths `cad/vendor/andymark/**`; names `field_official*`, `field_model.json`, `flower_model.json`, `*_rays.json`; extensions `.step`, `.stp`, `.stl`, `.obj`, `.3mf`, `.glb`, `.gltf`, except the one robot model path in 7.3, allowed only when `data/decisions.json` shows the CAD approved and the design frozen (decision R1) |
| An email address | `[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}`, no allow-list except `noreply` GitHub addresses in workflow files |
| **Commit metadata** (`tools/guards/check_authors.py`, its own CI job with `continue-on-error`; report only, so it stays out of the pre-push hook) | `git log --format='%ae %ce'` over the pushed commits (CI: the whole history) shows any address that is not a GitHub noreply address. **Report only** (the user's decisions of 2026-12-12 and 2026-12-14): it prints the addresses and passes. Set up by `tools/setup-repo` (ARCH 3.1) with the address the user chose (README G1: keep the Gmail, no noreply switch, no history rewrite; confirmed 2026-12-14 for the public repo) |
| A local user path | `C:\Users\`, `C:/Users/`, `/Users/<name>`, `/home/<name>` |
| A large file | Over 5 MB (logs and assets have their own limits) |
| A request to Kinetic with team names | In `docs/design/kinetic-requests.md` request bodies: the team number or the robot's name |

### 10.3 Before every push, and reading a red X

- **`tools/precheck`** (a short script): runs the guard, `emit.py --check`, and `./gradlew testDebugUnitTest
  -Pqb.timing=ci` locally. Commits in this project go straight to `main` (pre-approved by the user), so CI runs after
  the push; `precheck` makes the same checks before it.
- **Reading a red X** (also in the README): open the run, find the first red step; `guard` means a file must not be
  public; `build-test` means a compile error or a failing test (the report artifact lists it); `sim-smoke` means a foul,
  a crash, or a score drop (the artifact has the failing seed's WPILOG to open in Kinetic). Fix it with a new commit;
  never by deleting a test.

## 11. Acceptance gates before Queen Bee drives, and after

Every gate is a Test Day checklist in `docs/procedures/gates/` with a sign-off line (initials and date). The user is
present for every gate that moves anything. Nothing runs during a match. No gate runs on the team's StarterBot app.

### 11.1 Before the first drive

| Gate | What must pass | Numbers |
|---|---|---|
| **D0 Desktop green** | On the exact commit to be installed: CI green (all three jobs); nightly from the same day green; replay parity; competition parity; fault matrix; route library on both alliances; no PLACEHOLDER in the safety-critical groups of `StatusMarksTest` | All hard gates |
| **D1 Hub data in** | `fieldlab.json` has FL-01, FL-02, FL-03 (and FL-09 for vision); `CpuBudgetTest` strict with the measured F passes; `LoopPeriodPredictionTest` meets p50 20 ms and p95 28 ms in the busy case, or the levers in ARCH 5.7 are in the build | ARCH 5.7 targets |
| **D2 Config matches the robot** | `measured.json` holds motor and servo directions, encoder signs, turret and lift counts, pod offsets; the robot configuration on the hub equals the generated XML; `Ports` equals the wiring | Every port checked by `QbPortCheck` or the Device Tester watch |
| **D3 Robot Check, static** | Nothing moves: hubs found, battery 12.4 V or more, every device answers, Pinpoint reads, IMU reads, each wall sensor reads a known target within +/-10 mm [est], Limelight sees a tag, S1, S2, S3 respond to a ball by hand, turret on its zero stop reads within +/-1 deg, INIT shows no FATAL and lists every `DISABLE_` flag; the INIT line shows the Pinpoint firmware and CRC state, and the settings read back right; `Gyro: OK` after the INIT confirm with nobody touching the robot (added 2026-12-14) | All steps PASS |
| **D4 On blocks** | Wheels off the floor. Each mechanism at 0.3 then 0.6 power: directions right; soft limits stop it before the hard stops; the turret sweeps -190 to +190 deg with the cable wrap free; the lift goes 0 to 150 mm and back; the hood reaches both feedback marks; the gate turns one ball's worth and S2 re-phases it; interlocks refuse named cases; pulling the RS-485 cable gives `EH_LOST` within 5 loops, the EH quarantine (only the 2 Hz probe), the probe-loop rule of ARCH 7.2 (probe loops at most 40 ms + `EH_PROBE_MAX_MS`, every other loop under 40 ms, probing stops if a probe exceeds the cap), nothing acting on zeroed encoders, and on reconnect every EH output re-sent; a CH reset (the user cycles the CH's servo power while the robot is on blocks [VERIFY a safe way with the user], or the bench log's scripted reset) gives `CH_RESET` with every CH output re-sent and modes re-queued; START shows the staggered enables in the transaction log; the front REV 2m read never blocks the loop (or decision 14's analog sensor is fitted); the one button rule stops all (X, B, and BACK always; any other button unless it is in the OpMode's declared exempt set, which always holds A; the `BetaGuard` rule of 9.8); `QbHubBenchmark` both phases; on-hub replay parity of the bench log | `QbHubBenchmark`: compute p95 4 ms or less; loop p50 20 ms or less, p95 28 ms or less in the scripted busy case; transaction counts equal `tx-golden.json` |
| **D5 First floor drive** | Open floor, user present, MANUAL mode, mechanisms disabled except drive, power clamp 0.3 then 0.6: stick directions; push test 12 in (Pinpoint within +/-0.5 in); stick takeover; acceleration caps measured | Peak acceleration within cap + 10% (0.328 g lift down) |
| **D6 Drive tuning** | The goals of KB-28 (directions right on blocks, drive zero within 250 ms of a stop, Pinpoint configuration restored), KB-30 (pod signs, top speed and braking, IMU orientation, values applied, written, and revertible), and KB-31 (Pedro's own tuning through the AutoTune bridge, stopped once mid-run) reached with Kinetic's drive tools for the Pedro 3 follower (INTEGRATE), written by goal and not by today's page steps; user present, Stand-back or Walk-up start, Driver Hub STOP in hand because no frozen-pose watchdog covers Queen Bee's drive (section 0); localization: a 3 m square returns within 1 in and 2 deg [est]; a Pedro test path ends within 1 in [est]; fusion: with tags in view the fused pose agrees with a tape-measured pose within 1 in [est]; the auto-spin robot checks of `LOCALIZATION.md` 18.4 (race reproduction, restart in INIT, PLAY during a zero, cross-check sanity, firmware and CRC) pass before the first AUTO on the floor (added 2026-12-14) | As listed |

### 11.2 After the first drive

| Gate | What must pass | Numbers |
|---|---|---|
| **S1 First still shots** | Nobody in the shot line; a HIVE or a measured mock-up; Shot session recording (INTEGRATE) with piece type in the note; shot video for the fit | 50 shots per piece recorded; `ShotFitCli` fit done; `measured.json` updated |
| **S2 Still-shot accuracy** | 3 ranges (about 1.5, 2.5, 3.5 m [est]) x 2 pieces x 20 shots | 80% or more scored at each range [est] |
| **S3 Moving shots enabled** | Only after S2; caps 0.5 m/s and 60 deg/s | 70% or more scored [est]; raise the caps in 0.25 m/s steps only while the logged hit rate holds (ARCH 9.4) |
| **A1 AUTO Mode 2** | Route 10 at reduced speed, then full speed, both alliances on the team's field | LEAVE and PARK in 10 of 10 runs; no G402 crossing |
| **A2 AUTO Mode 1** | After the Monte Carlo table (6.12) says Mode 1 wins | 10 runs with the partner preset; legal end every time |
| **F1 FLOWER pull** (the pull is on by default, the user, 2026-12-12) | The shovel v2 bench test on a real FLOWER on field tiles (OPEN-ITEMS TEST-02, redone for v2), robot empty, with the user present | Numbers [WAIT SHOVEL-SPEC-v2]; the result recorded in `measured.json` before FLOWER_PULL runs in a match (`FlowerFlagsTest`) |
| **F2 FLOWER lob** (the lob is on by default, the user, 2026-12-12) | The NECTAR lob bench gate at the dock pose, with the backstop catch (`SHOT-PHYSICS.md` 7.5; the endgame FLOWER planner's bench items) | 80% or more over 20 lobs [est]; the result recorded in `measured.json` before FLOWER_NECTAR runs in a match |
| **E1 Event ready** | `MATCH_LOCK` on (so the match OpModes turn Kinetic competition mode on in `init()`, R704); Robot Check; the Competition Mode OpMode's tuning snapshot is empty or written to code; 5 full practice matches (Kinetic Practice Match clock, INTEGRATE) | No crash, no FATAL, no foul flagged by the log review; loop p50 20 ms and p95 28 ms over each whole match; replay parity of every practice log on the laptop |

## 12. Milestone traceability

Each ARCH 22 milestone is done when these named tests pass.

| Milestone | Tests that close it |
|---|---|
| M0 Re-layout and pin | The 164 kept skeleton tests; `ArchitectureTest`; `KineticManifestTest` (`copyMatchesPin`); `MatchOpModeCompetitionTest`; `emit.py --check`; `QbConfigInvariantsTest`; `PortMapTest`; the guard job |
| M1 IO seam and worlds | `UpdateOrderTest`; `InputsRoundTripTest`; `ReplayParityTest` on `g01`; `TxBudgetTest` (INIT, IDLE, quiet); `ZeroAllocTest`; `CachedMotorTest` family; `I2cScheduleTest`; `HubBulkTest`; `EhLinkWatchTest`; `DeterminismTest` (with the 10x and 0.1x replays); the Pedro-on-JVM spike verdict and its list of Pedro time sources recorded |
| M2 FieldLab | FL-00 to FL-03 at least (with the REV 2m, EH timeout, GC, and pathfinder parts), and FL-15; `FieldLabAnalyzeTest`; `fieldlab.json` filled; `CpuBudgetTest` with the measured F; `LoopPeriodSampler` from the measured histogram |
| M3 Localization | Every 4.7 test; fault rows for the Limelight, walls, and Pinpoint; fusion error gates (6.10) |
| M4 Shot | Every 4.8 test; `shots-still-grid` and `shots-moving-grid` gates; `ShotArcTest`; procedures written |
| M5 Superstructure and TeleOp | Every 4.10 and 4.15 test (`FaultRangeTest` included); `ClearanceFuzzTest`; `TxBudgetTest` for every state; EH-loss and gate fault rows; a sim TeleOp match scores |
| M6 Mode 2 | `RouteLibraryTest`; `RouteSimTest`; `KineticToPedroTest`; `RouteHashTest`; `CommandTickAllocTest` recorded; `g01` golden log |
| M7 Mode 1 | Every 4.12 test; `g02` golden log; `WorkerBudgetTest`; the Monte Carlo table |
| M8 Views, Robot Check, booklet, beta hooks | `RobotCheckScriptTest`; booklet golden files; `RobotPointsTest`; `ShooterExitKinematicsTest`; `BetaGuardTest`; `BetaPromptsTest`; `BetaOpModeListTest`; `IvyWrapperEndTest`; `BetaResultsFormatTest`; `CompetitionParityTest`; `SimRegressionTest` on the PR set |
| M9 Bring-up | Gates D3 to D6, then S1 to A2; `QbHubBenchmark`; `PlantFitTest`; the first robot golden logs replay; KB results recorded in `BETA-TESTS.md` 3's order (9.2), and SOLO-1 to SOLO-11 once Phase A has integrated (9.4) |

## 13. Open items

1. The hub factor F, transaction costs, and the loop-period histogram are estimates until FL-01 to FL-03 run.
2. The wall top, the clear panel and rail bands, and the rail inset are not in the manual: `field.wallTop` holds a
   12 in planning value and `field.railInset` 0 until FL-04 measures them (`docs/FIELD-MEASURE.md`). The wall sensors'
   clean ranges (253 and 280 mm) are rechecked against the measured wall top and the rail face once FL-08 measures
   what the sensors report near it [MEASURE: FL-04, FL-08].
3. Every noise value in 6.3 and 6.4 is [est] until FieldLab and the team's ball measurements replace it.
4. The [est] acceptance numbers in 6.10 and 11.2 need the user's targets once real hit rates exist [VERIFY with the
   user].
5. Whether the StarterBot's pods, wheels, and free ports match what FL-05, FL-06, and FL-08 need [VERIFY on the
   StarterBot].
6. The Limelight 3A field of view and API fields used in FL-09 and the sim camera [VERIFY from Limelight's docs].
7. (Answered 2026-12-12, decision R1.) Queen Bee's robot model file is committed and published only once the CAD is
   approved and the design is frozen (7.3, 10.2).
8. (Answered.) No KB test runs on the StarterBot or in FieldLab; tier A tests may run on Queen Bee's own hub before the
   robot is built if the user allows it (`KINETIC-PLAN.md` 29, item 1).
9. (Resolved 2026-12-12 from the final files and the pinned source.) Allocation of `KineticMechanismControl.update`:
   about 200 bytes per call, Javadoc covers only the control math (`INTEGRATION.md` 1.3); the hub figure is measured
   by `QbHubBenchmark` (3.6) for Kinetic's ask (`INTEGRATION.md` 4.2 item 4). Role names: `visionPose`,
   `visionPoseAlt`, `targetPose`, and `fusedPose` (pinned source 7128e3c `KineticRoles.java`; 6.9). Publish rules: 50 Hz
   or less, changed topics only, boxes only on change (`INTEGRATION.md` 4.1); the cost on a hub is measured by FL-14 on
   the StarterBot and KB-45 on Queen Bee [MEASURE: FL-14, KB-45]. WPILOG: import and export are shipped
   (`INTEGRATION.md` 3(h)); whether a WPILOG Kinetic did not write draws its poses is measured by
   `WpilogKineticOpenCheck` (6.9) [MEASURE]. Releases and KB tiers are settled by the final files
   (`KINETIC-PLAN.md` 0.1; `BETA-TESTS.md` 2).
11. The FLOWER heights (`flower.basePlateTop`, `flower.ringUnderside`), whether a real FLOWER's feet rest on the
    tile, the base plate's size and center bore, and whether a screw sits in it and how high [MEASURE: FL-04]. The sim
    runs the [MEASURE] variant until then (6.5).
12. The order of the four tags inside each CELL's sticker and Kinetic's BIOBUZZ preset order (not in the manual,
    9.9; KB-38 compares the 3D page with the field) [MEASURE: FL-LOC-5 in `LOCALIZATION.md`, KB-38].
13. Whether Kinetic's field preset draws our field size S or always the nominal 144 in one. `INTEGRATION.md` 4.1
    writes the `ftc` to `pedro` conversion with 72 in (the nominal field), but the pinned `KineticFrames.toPedro`
    uses S/2 from the project's `fieldSizeIn` (S in Queen Bee's project), and the estimator uses S = 2 x its
    `fieldBounds` half width (S/2). Queen Bee publishes `pedro` poses everywhere except the estimator's own
    `Field/Fused` (`ftc` frame, which the app converts with S/2), so `ProjectSyncTest` checks `fieldSizeIn` and Robot
    Check confirms it in the app (ARCH 12; `FieldFramesTest`, 4.9) [MEASURE: `WpilogKineticOpenCheck` and KB-38, by
    eye against tape marks].
10. The SDK 12.0 Expansion Hub timeout and the REV 2m blocking time (FL-01), and the Color V3 integration time for the
    S1 plant [VERIFY].
14. (2026-12-14, auto-spin) The sim's gyro-zero model (0.25 s, bias = mean turn rate during the zero), the settings a
    Pinpoint falls back to after a restart, whether a position written during CALIBRATING is kept, whether
    `recalibrateIMU` keeps the heading, and the owned unit's firmware and CRC behavior are not measured; FL-16 (if
    allowed under A10) or Queen Bee's bench at M9 settles them. Until then 6.14 runs both variants where they differ
    [MEASURE: FL-16].

## 14. Changes this plan needs in ARCHITECTURE.md

**Resolved 2026-12-11.** Every item below is applied or rejected in `ARCHITECTURE.md` 25 (the merge ledger).

1. **Pure match programs.** Add `AutoProgram` and `TeleOpProgram` (pure, with `init`, `initLoop`, `start`, `loop`,
   `stop`) that hold all OpMode logic; `QbAuto` and `QbTeleOp` become thin SDK shells (checked by `OpModeShellTest`).
   Add `test/sim/SimOpModeHost`. Reason: ARCH 19 says the sim runs the OpMode lifecycle, but the SDK OpMode classes
   cannot run on a plain JVM. (ARCH 4, 19, 21)
2. **`StrictMath` rule.** Add to ARCH 15's determinism rules: pure packages use `StrictMath` for trigonometric and
   exponential functions; robot-log parity is bit for bit for Queen Bee code and decisions, and within 1e-9 relative for
   Pedro's outputs. This answers ARCH 15's float [VERIFY] with a test (5.3). (ARCH 15, 18)
3. **`QbHubBenchmark` replays a bench log.** Phase 1 replays a bundled 30 s sim log (`assets/queenbee/bench-auto.wpilog`,
   about 1 MB) through `ReplayParts` on the hub for true hub compute times and on-hub parity; phase 2 runs on blocks
   for transaction times. (ARCH 4 assets, 18, 22 M9)
4. **`ZeroAllocTest` and the Kinetic library.** The template's own allocation test leaves out the mechanisms because
   `KineticMechanismControl.update` allocates about 200 bytes per call (`INTEGRATION.md` 1.3 "Allocation"; Kinetic
   asks for the hub figure in 4.2 item 4). So "whole `update()` allocates 0 bytes"
   (ARCH 18) becomes "Queen Bee code allocates 0 bytes; Kinetic calls are measured per call and held by a ratchet",
   with a generic bug report to Kinetic. (ARCH 18, 23 A5)
5. **`LoopTimer` time source.** `LoopTimer` takes an injected nanosecond source; its section times are diagnostic
   outputs excluded from replay parity; decisions such as `LOOP_OVERRUN` use only the logged loop period. (ARCH 5.1,
   15, 21)
6. **One match per JVM.** Because `QbTuning`, `Handoff`, and Kinetic's competition-mode flag are static, the sim runs
   matches in separate JVM forks, never parallel threads; `CompetitionParityTest` uses two forks. (ARCH 18, 19)
7. **Wall top and rail.** `FieldGeometry` takes the wall top and the rail inset from `FieldConfig` (`field.wallTop`,
   `field.railInset`, [MEASURE] until FL-04 measures them), replacing its old literal; the wall sensor model treats the
   panel and the rail separately. (ARCH 8.1, 19)
8. **`data/fieldlab.json` contents.** ARCH 3 lists transaction costs, CPU factor, loop histogram, Limelight latency,
   and HIVE tag poses; this plan adds field check, Pinpoint, drive, impact, wall sensor, HIVE tip, ball, video sync,
   and Kinetic cost sections. (ARCH 3, 17)
9. **FieldLab list.** ARCH 17's thirteen items (applied 2026-12-11) become the 15 cards of 8.4 (adds FL-04 field geometry, FL-11 HIVE tip,
   FL-12 balls, FL-14 Kinetic publishing cost, FL-15 SD-card stall, and splits latency from tag poses). (ARCH 17)
10. **CI order and nightly.** The guard and `emit.py --check` run before the build; add `nightly.yml`; add
    `tools/precheck` because commits go straight to `main`. (ARCH 3, 18)
11. **`ShotFitCli`.** A laptop tool (test classpath) that fits launch efficiency per piece, Cd, CL, and the release
    delay from tracked video points and writes `Shot/MeasuredArc3d` into a copy of a log. (ARCH 16, 21)
12. **`TxBudgetTest` window.** Counts over 150-loop windows (the least common multiple of the 3, 10, and 25 loop
    pacing) with an exact golden file plus per-state ceilings, including the IMU burst cases (a burst loop counts 1
    more transaction; busy and collect-leg cases with the burst on, 3.4). (ARCH 5.4, 5.5, 18)
13. **Test tree additions** in ARCH 4: `budget/BudgetHarness`, `budget/OpCountTest`, `budget/WorkerBudgetTest`,
    `budget/LoopPeriodPredictionTest`, `replay/LogSlicer`, `sim/SimOpModeHost`, `sim/Scenarios`, `sim/PlantFitTest`,
    and the `Counters` hook in `core`.
14. **Logged `RobotState` snapshots** every 50 loops [est] so replay can start from a log slice (5.4). (ARCH 15)
15. **OpMode groups** "QB Match", "QB Pit", "QB Tuning", and "QB Beta" (ARCH 14.1 names only "QB Beta"). (ARCH 21)
