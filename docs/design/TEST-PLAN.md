# Queen Bee test plan

Status: DETAILED SPEC, 2026-12-11. No code yet. This file follows `ARCHITECTURE.md` (the chosen design) and uses its
names, numbers, and section numbers ("ARCH 5.7" means `ARCHITECTURE.md` section 5.7). Where this plan needs something
ARCHITECTURE.md does not have, or says something differently, it is listed in section 14, not changed silently.

Robot: Queen Bee, FTC team 38063's 2026-27 BIOBUZZ robot (concept H). Rules: Competition Manual TU13 (TU13 changed no
rule from TU12, `proposal/h/field/MANUAL-TU13.md`).

## 0. How to read this file

**Marks.** [VERIFY] = not measured or not checked yet. [est] = an estimate. [TUNE] = set on the robot or in the sim.
[MEASURE] = the team measures it. [calc] = computed here from the stated inputs. [VERIFY with the user] = a decision
the user has not made yet.

**Kinetic gates.** On 2026-12-11 the Kinetic session's `INTEGRATION.md`, `ROADMAP.md`, and `BETA-TESTS.md` all say
STATUS: FINAL, for the pin `lib/qb-prerelease` at 7128e3c (library tree 7eaa9c5). This file follows them;
`KINETIC-PLAN.md` 0.1 holds the reconciliation (the pin, the gap-to-tag table, and the old QB-BT to KB id map). A
[VERIFY against INTEGRATION.md] mark left here means "check this call shape in the pinned source when the test is
written".

**Capability tags** (the same as ARCH 0): INTEGRATE (Kinetic has it now, published or in the pinned
`lib/qb-prerelease` copy), WAIT 1.9.0 or WAIT 1.10.0 (a thin adapter until that named Kinetic release), BUILD (Queen
Bee owns it, with the reason; a gap with no planned release is BUILD and its request stays open).

**Public repo.** This file will be public in `38063-2026-B-Queen-Bee` (MIT). It holds no official field CAD and
nothing derived from it (measured dimensions only), no email address, and no local user paths.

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
8. **CI on GitHub Actions:** a public-repo guard and the generator check first, then build and unit tests, then a sim
   smoke run; a nightly Monte Carlo. Because commits go straight to `main`, a local `tools/precheck` runs the same
   checks before every push (section 10).
9. **Acceptance gates D0 to D6 must pass before Queen Bee first drives,** then shot, AUTO, and event gates
   (section 11).
10. **Kinetic beta tests** run on Queen Bee from milestone M9, through `opmodes/beta` and `BetaGuard`, with the user
    present for any motion and the Kinetic session told first (section 9).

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
| Live view of Queen Bee's sim in the Kinetic app, Practice Match source "Simulator" | INTEGRATE through the internal `KineticCore` SPI in one desktop-only class, `sim/KineticSimHost` (Moving; request G1 stays open for a public host, planned as an example in 1.10.0) | `KineticSimHostSmokeTest` at every re-pin; one WPILOG per sim run stays the record |
| Public sim plant kit | WAIT 1.10.0 for the mechanism plants (m3-testkit); BUILD the drive, camera, and ball plants (request G15) | Small Queen Bee plants in `test/sim/plants`; swap only after a plant-fit comparison (6.11) |
| Opening WPILOG files, Replay, recordings, marks | INTEGRATE | Kinetic's Open file and Replay read Queen Bee's logs [VERIFY that a non-Kinetic WPILOG with Kinetic entry metadata draws poses] |
| Robot 3D pages, 3D field, shot arc layer | WAIT 1.9.0 (item/r3d) for the app pages; INTEGRATE pinned `KineticRobot.poi` | Queen Bee publishes the data now (section 7) |
| Robot-published 3D shot prediction | WAIT 1.9.0 for the game-piece array display; the curve topic stays request G2 | `Shot/*` topics, `Shot/Arc3d`, ground track, landing circle |
| Test Day checklists (Robot Check, pre-match, FieldLab cards) | INTEGRATE | Markdown checklists in Test Day format |
| Pre-match self-check, Test Day diagnostics | WAIT 1.9.0 (item/dg) | Thin adapter: Robot Check pass and fail flags |
| Device Tester sensor watch | INTEGRATE (pinned item/dg `TesterWatch`) | Used in Robot Check and gate D3 |
| Mechanisms page: Measure, Model check, Step response | INTEGRATE | Plant fits for the sim (6.11) and mechanism gates (11) |
| Flywheel tuner, Shot session | INTEGRATE | Shot gates S1 and S2; piece type in the note until G6 |
| Drive Tuning with a Pedro 3 follower | INTEGRATE now (more in 1.10.0) | Gate D6 |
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
  Until FL-03 runs, **F = 8 [est]** (the sources give 5 to 10, `notes-practice-autos.md` 5.3).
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
| Pedro follower (10) | 0.8 ms [VERIFY] | 0.8 ms | 100 us | 300 us |
| Mechanism controllers (11) | 0.4 ms | 0.4 ms | 50 us | 150 us |
| Kinetic publishing (15, 16) | 0.1 ms | 1.5 ms [VERIFY against INTEGRATION.md] | 12 us / 187 us | 37 us / 562 us |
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
| PARK (lift down, drive to the spot) | about 9 [est] | 10.0 |
| EH_LOST (EH quarantined: no EH read or write, one probe bulk read every 0.5 s) | about 6 [est] (CH bulk, Pinpoint, paced I2C, CH writes, probe 0.04) | 8.0 |
| Turret re-home after START | about 9 [est] | 10.0 |

- **Rules checked in the same test:** no motor-current read in any match case (current reads are Robot Check only,
  ARCH 5.3); no two paced I2C reads in one loop; at most one `SlowWriteQueue` write per loop; every exact-zero stop is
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
- **Kinetic library allowance.** The template's own allocation test leaves the mechanisms out because
  `KineticMechanismControl.update` allocates inside the library (the template says it reported this)
  [VERIFY against INTEGRATION.md]. So `ZeroAllocTest` measures the Kinetic calls separately (through the counting
  `KineticPort`), lists bytes per call, and fails only if a Kinetic call allocates more than the last pinned
  measurement (a ratchet in `kinetic-alloc.json`). A bug report goes to Kinetic with a generic repro (section 14,
  item 4).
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
| `ArchitectureTest.coreInternal` | Nothing outside `kinetic/gaps` imports `com.kinetic.core`, except the one desktop-only class `sim/KineticSimHost` (allowed by name) | Zero |
| `ArchitectureTest.bannedCalls` | In pure packages: no `System.nanoTime`, `System.currentTimeMillis`, `ElapsedTime`, `Math.random`, `new Random(` without a seed, `Thread.sleep`, `HashMap` or `HashSet` iteration (`LinkedHashMap`, arrays, or `EnumMap` only), and no `Math.sin`, `cos`, `tan`, `asin`, `acos`, `atan`, `atan2`, `exp`, `log`, `pow`, `hypot`, `cbrt` (use `StrictMath`, section 5.3) | Zero; a source scan, no extra library |
| `ArchitectureTest.ioTriplets` | Every `XxxIO` has `XxxIOHardware`, a sim IO, and replay support; every `XxxInputs` has `write` and `read` | All 16 IOs (ARCH 6.2) |
| `InputsRoundTripTest` | Every `XxxInputs` field, set to a distinct random value, survives `write` then `read` bit for bit; a new field without a log slot fails | All fields |
| `UpdateOrderTest` | With a recording `FakeParts` and counting `KineticPort`: all reads before any logic; all writes after logic; `recordInputs` before fusion; `Kinetic.loop()` called exactly once and last; one clock read per loop | Exact order of ARCH 5.1 |
| `KineticManifestTest` | The `INTEGRATION.md` 2.5 pattern: `versionAcknowledged()` and `copyMatchesPin()` (SHA-256 over sorted relative paths and CR-stripped contents of `com/kinetic` equals `sha256=` in `kinetic.pin`); FieldLab's `kinetic.pin` equals Queen Bee's | Zero differences |
| `GapAdapterHeaderTest` | Every class in `kinetic/gaps` starts with `KINETIC-GAP <id>:` and either names a release (`WAIT 1.9.0` or `WAIT 1.10.0`) or says `BUILD workaround`, and names a gap in `kinetic-requests.md` | All |
| `DeterminismTest` | The same sim seed run twice in one JVM and once in a new fork gives the same output-log hash; golden log g01 replayed at 10x and at 0.1x wall-clock speed gives the same decisions (Pedro's time sources, ARCH 6.4) | Equal hashes; identical decisions |
| `MatchOpModeCompetitionTest` | In a `MATCH_LOCK` build, `QbAuto` and `QbTeleOp` call `Kinetic.competitionMode(true)` in `init()`; `QbAuto.stop()` never calls `competitionMode(false)`; only `QbTeleOp.stop()` and the pit OpMode `QbPitUnlock` do (counting `KineticPort`) | Exact calls |
| `CompetitionGapSimTest` | Sim: AUTO, its `stop()`, a transition of 0 to 40 s, then TeleOp `init()`; the Kinetic server is never started in that window (`KINETIC-PLAN.md` 19) | Hard |
| `TurretWrapTest` | Setpoints across +/-180 deg (for example from +170 to -170) are unwrapped into -190 to +190 and never command motion through the hard-stop side or the cable wrap; the TURRET control is not `continuous()` | Hard |

### 4.2 `config`

| Test | Checks | Pass |
|---|---|---|
| `QbConfigInvariantsTest` (generated) | Soft limits inside hard stops (turret +/-190 inside +/-200 deg; hood 46 to 79 inside 45 to 80 deg; lift soft limits inside 0 to 150 mm); ratios positive; turret 2.75; start box 452 x 452 x 455.2 mm inside 457.2; turret sweep radius 130.93 of 131.3 mm | All true |
| `PortMapTest` (from `PortDocsTest`) | Every config name and hub port unique; counts per hub within the hub's ports; `docs/ports.md` and the robot config XML equal what `emit.py` writes | No duplicates; golden files equal |
| `ClearanceMapClosedTest` | Every allowed cell's neighbors are allowed or walled; no path from an allowed cell to a forbidden one skips a wall | Closed |
| `QbTuningSpecTest` | Every `@KineticTunable` range contains its default; each has a description with a direction word; limits and geometry are `whileRunning = false` [VERIFY against INTEGRATION.md]; caps at or below the user's ceilings (0.328 g, 0.284 g) | All |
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

### 4.4 `math`

| Test | Checks | Pass |
|---|---|---|
| `AnglesTest` | Wrap to (-pi, pi]; unwrap across +/-pi; difference; the turret's +/-190 deg unwrap (from `TurretWrapTest`) | Known answers, 1e-12 |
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
| `I2cScheduleTest` | 10,000 loops: the pacing of ARCH 5.5; no two paced reads share a loop; the front REV 2m status poll runs in its slot (loop mod 2 while docking, mod 3 otherwise) and a range read follows only when the status says a new measurement is ready, at most once per measurement period (about 33 ms [VERIFY]); never a read every loop | All |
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
| `IntakeTest`, `ShovelTest` | Visor moves only with the blade STOWED; blade only with the visor CLOSED | Both interlocks |
| `WallSensorsTest` (from `WallRangingTest`) | Median of 3 to 5; sample times kept; `BLOCKED` flag | Known answers |
| `VisionTest` (from `LimelightTrackerTest`) | Frames carry capture times; a duplicate frame is not used twice | Exact |
| `LedsTest` | Priority order; pattern change at most 5 Hz (R202) | Exact |

### 4.7 `localization`

| Test | Checks | Pass |
|---|---|---|
| `TagUpdateGeometryTest` (from `LimelightGeometryTest`) | The camera pose from robot pose, turret angle, lift height, lens offset (95.0 or 100 mm, a config value), 36 deg pitch, portrait roll, for turret -190 to +190 deg in 10 deg steps and lift 0, 75, 150 mm | Recovers a known robot pose within 1 mm and 0.05 deg with exact inputs |
| `TagUpdateGatesTest` | Each `RejectReason` alone rejects: `NO_TAGS`, `DUPLICATE`, `STALE` (more than 100 ms [est]), `TOO_FAR`, `OUT_OF_BOUNDS`, `TURNING_TOO_FAST` (more than 90 deg/s [est]), `MOVING_TOO_FAST`, `TURRET_MOVING_TOO_FAST`, `POSE_JUMP` (0.3 m single tag [est]) with the escape after N agreeing frames, `TAG_ON_MOVING_CELL` | Each reason alone, named in the log |
| `CaptureTimeTest` (from `PoseHistoryTest`) | A fix taken 60 ms ago while the robot turned at 180 deg/s and the turret at 300 deg/s uses the poses at capture time | Error under 2 mm and 0.1 deg vs truth |
| `WallUpdateTest` | 1-axis update along the wall normal; ray within 15 deg of square [est]; predicted ray must not hit the HIVE, a FLOWER, or a robot; residual gate +/-30 mm; much shorter reading is `BLOCKED`; inside the clean range (253 mm front, left, right; 280 mm rear) | Each gate alone |
| `ContactAnchorsTest` (kept) | Strong 1-axis update only when the drive stalls against a known contact (start wall, FLOWER dock stop) | Kept cases plus the dock stop |
| `PoseUncertaintyTest` and `RangeLayerTest` (from `OdometryCorrectionTest`; `LOCALIZATION.md` 18.1) | Process noise grows with distance and angle, not time (a still robot's covariance does not grow); consistency: over 500 seeded sim runs the average normalized estimation error squared (NEES, 3 states) lies in 3 +/- 1.96 x sqrt(6 / 500), that is **2.79 to 3.21** [calc] | In band |
| `PoseViewsTest` | Pedro's view changes at most about 2 in/s and 5 deg/s [est] times `dt`, at any loop period from 10 to 60 ms; the solver's view is unslewed | Exact bound |
| `EstimatorWiringTest`, `ModeCompareTest` | The real pinned `KineticPoseEstimator` fed `T o odo` and Queen Bee's tag poses: JUMP recovery after 3 frames, XY-mode heading left alone, no double count when a range update and a fold meet; SHADOW and APPLY best poses within 1 mm and 0.05 deg on sim seeds and golden logs (`LOCALIZATION.md` 12.3) | Both |
| `ImuCrossCheckTest` | The StarterBot switch rule: 5 deg plus 3% of the turn | Known cases |

### 4.8 `shot`

Equations used by the known-answer tests (SI units, field frame, z up):

- No air: `z(x) = x tan(a) - g x^2 / (2 v^2 cos^2(a))`, with g = 9.80665 m/s^2.
- Drag and Magnus (ARCH 9.1, `notes-practice-shooting.md` 3.1): `dv/dt = -g z_hat - k Cd |v| v + k CL |v| (w_hat x v)`,
  `k = rho A / (2 m)`, `A = pi d^2 / 4`, rho = 1.204 kg/m^3 at sea level and 20 C [est per event].
- Terminal speed: `v_t = sqrt(2 m g / (rho Cd A))`. For the planning POLLEN (m 0.025 kg, d 0.071 m, Cd 0.50):
  A = 3.959e-3 m^2, v_t = sqrt(0.4903 / 2.383e-3) = **14.3 m/s** [calc].
- Dual-wheel launch (FRC 449, `notes-practice-shooting.md` 4.1): `V = w_f (r1 + G r2) / 2`,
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
| `LaunchModelTest` | Fixture inputs of `notes-practice-shooting.md` 4.2 (2,454 rpm, Iw 3.05e-4 kg m^2, G 1.35): POLLEN from rest 8.8% wheel drop and 8.02 m/s; NECTAR from rest 14.2% and 7.54 m/s; POLLEN fed at 3.9 m/s 4.9% and 8.36 m/s (`SHOT-PHYSICS.md` 20) | Within 1% (fixture values, not the live config) |
| `LaunchEnergyPropertyTest` | 1,000 seeded cases. **From rest** (V_i = 0): the ball's gained energy is at most 50% of the energy the wheels lose (the 449 result; about 0.48 POLLEN and 0.46 NECTAR at the fixture). **Fed** (V_i = the feed speed, about 3.9 m/s): the 50% bound does not apply (the fixture gives 0.69 to 0.71); the ball's gain never exceeds the wheels' loss | Rest: never above 50%. Fed: never above 100%, fixture within 0.69 to 0.71 |
| `ShotSurfaceAccuracyTest` | 1,000 seeded points inside the grid and the descent window: surface lookup (cubic in elevation) vs a direct 5 ms RK4 run at the looked-up speed (the one gate of `SHOT-PHYSICS.md` 8.4) | Height error at the aim point p99 2 mm or less, max 5 mm or less; if it fails above 65 deg, the fallback 0.5 deg grid with the same gate |
| `ShotSurfaceShapeTest` | Needed speed rises with range at fixed elevation; feasible cells cover 1.0 to 3.5 m for lift low and raised, both pieces; the one grid (`SHOT-PHYSICS.md` 8.1: range 0.60 to 4.40 m by 0.05, dz 0.70 to 1.20 m by 0.05, elevation 15 to 85 deg by 1, cubic in elevation); a chunked build cancelled between rows gives the same CRC | All |
| `ShotSurfaceHashTest` | The header stores every input value and their hash; the solver uses the stored values; a mismatch at INIT posts a rebuild in practice and is a WARNING under `MATCH_LOCK` (ARCH 9.3) | All three |
| `MovingShotGalileanTest` | 200 cases (range 1.0 to 3.5 m; robot speed 0 to 1.5 m/s in 8 directions; yaw rate -90 to +90 deg/s): fly `u_s + v_launch` from the predicted release point in the field frame | Crosses the CELL plane within 10 mm of the aim point (no noise) |
| `MovingShotNewtonCrossCheckTest` | Vector solve vs the flight-time Newton iteration (kept only here, ARCH 9.1) | Within 1 cm (ARCH 18) |
| `MovingShotFeasibilityTest` | Hood outside 45 to 80 deg, wheel outside its range, turret past a soft limit, entry angle below the minimum: each alone gives `NO_SOLUTION` with the failing limit named | Each case |
| `ReleasePredictionTest` | Release at t + read-to-write time (the logged input `Inputs.timing.readToWriteS`, the median of earlier loops, never a live `LoopTimer` read) + command-to-release delay, using velocity and acceleration | Within 1 mm of the scripted truth |
| `FireGateTest` | Each `FireReason` (every one in ARCH 9.4, with its sub-reason) alone blocks and is logged; the geometric mean; `HOLD_FIRE` always wins; `RULE_LOCK` before 1:00 + 1.0 s for the FLOWER lob; an UNKNOWN ball fires only when both piece checks pass; the preset hand shot (D-pad up in AUTO_SCORE and AIM_ASSIST, RT in MANUAL, `PORT-MAP.md` 6.2) skips only `NO_RECENT_FIX`, with a Driver Station warning, while decision 12 keeps that default [VERIFY with the user] | Each reason alone |
| `CameraRelativeAimTest` | With the fused pose untrusted and our HIVE's tags in view, aim from the turret-aware tag-to-aim vector; **both aim paths reach the same aim point**: the tag-to-aim offset is derived from `HiveModel` (`SHOT-PHYSICS.md` 7.4), not the tag-to-centroid offset, for default and changed `HIVE_AIM_H_ABOVE_LIP_M` and `AIM_BIAS_LONG_M`; the gate needs the higher confidence | Same aim point within 1 mm; aim within 0.5 deg of truth; threshold used |
| `ShotTrimTest` | Trims are bounded, rate-limited, logged, keyed by piece, lift state, and range bin, frozen under `MATCH_LOCK`; **applied exactly once**: the command divides the speed by (1 + trimV) and subtracts trimPsi from the launch heading, the check multiplies and adds; on a truth robot 2% fast and 0.5 deg left, the trimmed check's predicted crossing equals the truth crossing | Bound and log; 1 mm |
| `ShotSimValidationTest` V8 | The launch reduction alone: the reduced model (eta0, eta1, eta2 with the feed-speed term, fitted on truth shots over the P3 matrix, both lift states) vs FRC 449's truth launch with the feed speed (`SHOT-PHYSICS.md` 16.2) | Height at the CELL within 3 mm mean, 10 mm worst [TUNE] |
| `ShotArcTest` | 60 points, equally spaced in time from release to the CELL plane (or the floor on a miss); each point matches `FlightModel` | Within 1 mm |
| `ShotRefusalTest` (house style) | Out-of-range shots are refused, not clamped | All cases |

### 4.9 `game`

| Test | Checks | Pass |
|---|---|---|
| `FieldFramesTest` | Known answers (team frame = official measured frame + 70.674 in on x and y, in inches): red-wall FLOWER (2.634, 47.281) in = (-1,728.216, -594.170) mm; red audience CELL **opening centroid** (57.924, 54.156, 58.254) in (the aim point is derived from it, 0.170 m above the lip, `SHOT-PHYSICS.md` 7.4, and pinned in `FlowerTargetTest` and `ShotTargetTest`); center line x 70.674; Pedro and FTC frame answers pinned from the Pedro and SDK docs [VERIFY]; never Pedro's 72 in converter (Kinetic risk R2) | Within 0.001 in |
| `RouteFlipTest` | `(141.348 - x, 141.348 - y, h + 180)`: the red-wall FLOWER maps to the blue-wall FLOWER (138.714, 94.067) | Exact |
| `MatchClockTest` | AUTO 30 s, transition 8 s, TeleOp 120 s; the 1:00 lock at TeleOp 60 s + 1.0 s [est margin]; the 0:20 cue | Exact |
| `HiveModelTest` | Tip at 8 POLLEN-equivalents, NECTAR = 5/3 [VERIFY]; the starting up CELL (3 NECTAR) tips on the 3rd POLLEN; the up side flips after a tip; fall window 1.0 s [est] | Each row of the tip table in `notes-rules.md` 5 |
| `TagMapTest` (kept) | Tag poses per tilt state load from `data/fieldlab.json`; up row about 49.791 in, down row about 35.522 in [CAD-meas, replaced by FieldLab numbers] | Loaded; rows told apart |
| `RuleGuardsTest` | G402 margin 0.5 in from x 70.674 in AUTO; G403 no powered motion in the transition; G404 all stopped at 0:00; G407 4 balls including a lifted FLOWER stack; G408 opponent NECTAR; G409 fall window; G410; G417 own up CELL only; G418 POLLEN only, bottom only | Each rule's scripted violation is refused |
| `ScoreModelTest` | Table 10-2 values (LEAVE 3, PARK 5, TIP 20, 2 per element left in an up CELL, Bottom NECTAR Bonus 5, owned FLOWER 2 each, GARDEN 1 each, MINOR 5, MAJOR 20); RP thresholds 16, 4, 7 as config | Exact |
| `BallQueueTest` | Up to 4 typed balls in physical order; UNKNOWN kept when S1 missed | Exact |

### 4.10 `superstructure`

| Test | Checks | Pass |
|---|---|---|
| `GoalPriorityTest` | Jam handling beats SCORE beats PARK beats FLOWER beats COLLECT; a released hold falls back to the mode default the same loop | Exact |
| `IndexMachineTest` (from `IndexerLogicTest`, `BallCounterTest`, `CountSafetyTest`) | S2 is the count authority; S1 types only; a POLLEN at 2.89 m/s seen for 0 or 1 loops still counts by S2; **typing recovery:** TYPING slows the indexer to `TYPE_SPEED` while a ball crosses S1, and a second S1 sample is taken when the ball stops at P1; a ball still UNKNOWN is fired only when both piece checks pass; 4 held stops the intake and closes the mouth (G407); REJECT on opponent NECTAR; JAM_CLEAR on encoder velocity under 30% of command for 0.25 s [est] | All cases |
| `GateCrankTest` | Open-loop phase from the calibrated rate; re-phase on each S2 edge to the measured release angle; timeout at 1.5 x nominal (0.525 s POLLEN, 0.75 s NECTAR [est]) marks the shot suspect; recovery: finish the turn slowly, then reverse the indexer briefly and retry once, then `GATE_FAULT`; unknown phase after a restart uses a longer first timeout (2 x [est]) | Each step in order |
| `AimMachineTest` | TRACKING only with a valid turret zero and a ball held (or SCORE asked); READY only when turret, hood, wheel, and lift are inside their bands | All |
| `FireMachineTest` (from `FireControlTest`) | One gate turn per ball; shot marked by the S2 edge plus the wheel dip; RECOVER waits for the wheel band; ABORT the moment the gate fails | All |
| `ShovelMachineTest` | Refuses unless 0 balls held; DOCK hands `DockController` the nose-in target; INSERT on its stop; DRAIN tilt about 10 deg (4 to 16 tunable) waits for S2 counts; RETRACT; FAULT on a feedback mismatch | All |
| `LiftMachineTest` (from `LiftLogicTest`) | Moves only with the shovel stowed and no ball between S2 and the wheels; ZERO_UNKNOWN and REZERO after START only | All |
| `InterlocksTest` | Each row of ARCH 10.4 alone refuses and names itself | Each row |
| `ClearanceFuzzTest` | 10,000 seeded random request sequences, 500 loops each, mid-move interrupts, a stepped clock: no output ever enters a forbidden `ClearanceMap` cell; every legal move pair completes | Zero violations |
| `TurretZeroTest` | Offset stored, never an encoder write; a raw jump to about 0 while still (by command and last velocity), with the last raw count known, is **repaired** (offset minus the last raw count, zero stays VALID, `ZERO_REPAIRED` logged); a jump while moving, or with no last raw count, marks INVALID; no false alarm when the turret moves through raw 0 fast; the hand-off is accepted only if the first TeleOp raw count is within `HANDOFF_RAW_TOL` of the stored last raw count, else INVALID (and repaired if the new raw count is about 0); the static hand-off expires after 30 s | All |
| `TurretRehomeTest` (from `TurretHomingTest`) | **Default OFF** (decision 5): with it off and the zero INVALID nothing moves, SHOOT leaves the menu, and the Driver Station line shows. When on: after START only; fast (about 120 deg/s) to within 20 deg of the stop when the last angle is trusted, then about 20 deg/s with capped power; slow all the way with no known angle; stall = under 30 counts in 0.15 s after 0.2 s of motion; accept within -200 +/-10 deg; timeout from `TimingModel` (about 4 s worst with a known angle, about 20 s with none, each plus 1 s); never during G403; only with the shot path clear | All |
| `DegradedModesTest` | For each of the 16 IOs missing or faulted: the allowed goals match ARCH 7.2; 1,000 loops with no exception | All 16 |
| `WaitsHaveTimeoutsTest` | Every state that waits names a timeout constant (a table scan) | All states |
| `InitNoMotionTest` | Over a whole INIT in the sim, steps 9 to 13 send only zero drive power, the LED, and slow writes | Zero other writes |

### 4.11 `drive`

| Test | Checks | Pass |
|---|---|---|
| `AccelCapsTest` (from `AccelLimiterTest`) | 0.328 g = 3.217 m/s^2 (126.6 in/s^2) lift down and 0.284 g = 2.785 m/s^2 (109.7 in/s^2) lift up [calc]; keyed to the measured lift height, using the more careful of measured and target; applied last; **on in AUTO and TeleOp by default** (only a decision-8 relax changes AUTO) | Sim step-response peak within cap + 5% |
| `MecanumMathTest` | Wheel mixing with the real wheel positions (front x +65, rear x -160, y +/-188 mm); a pure turn spins about (-47.5, 0) mm | Known answers |
| `TeleOpDriveMixerTest` | Field- and robot-centric; slow mode | Known answers |
| `StickTakeoverTest` | A stick over 60% for 0.15 s takes over from any assist | Exact |
| `DriveToPoseTest` (from `GoToPose`) | Approach angle plus straight-in radius | Ends within 0.5 in and 1 deg in the sim |
| `DockControllerTest` | Last 80 mm at 0.2 to 0.25 m/s; lateral +/-10 mm; yaw +/-2 deg; depth from the frame stop and `wallFront` | 100 seeded sim docks all inside the window [est] |
| `PedroBridgeTest` | Single drive owner; sticks-only fallback after a Pedro exception; the Kinetic Pedro adapter at about 10 Hz and never in competition mode | All |
| `FollowerSyncTest` (house style) | Pedro constants and `kinetic.project.json` agree with `QbConfig` geometry | Equal |

### 4.12 `auto/plan`

| Test | Checks | Pass |
|---|---|---|
| `TaskScorerTest` | Points per second from the value model (first AUTO cell about 6.7 points per POLLEN; later tips 2.5 per POLLEN and about 4.2 per NECTAR; 2 per ball left in the final up CELL) times the success chance | Known answers |
| `HorizonSearchDeterminismTest` | The same input 1,000 times, and with the candidate list shuffled, gives the same plan; ties go by the fixed task order | Identical |
| `HorizonSearchLegalEndTest` | Every returned plan can reach LEAVE and PARK by 30 s with the park margin; G402, G407, G408, G410 hard | 10,000 seeded world states |
| `PlannerFallbackTest` | No fresh plan 150 ms after a task ends, or a thrown job: score what is held then park, or the Mode 2 next step; the decision is a function of logged inputs | Same decision in replay |
| `StaleResultTest` | A result older than the newest request of its kind, or whose **predicted end pose** (the pose it was planned from) is more than `STALE_POSE_IN` 4 in from the live pose when used, is dropped | Both |
| `TimingModelTest` | Leg times plus spin-up, about 0.35 s per ball at the gate, about 3.1 s per FLOWER; turret repair 0 s, re-home from a known angle (fast then slow) and with none (20 s) | Known answers |
| `PartnerModelTest` | INIT answers; presets P0 to P5; the timing data of generic routes M2-30 and M2-31 (`partnerTipS`, lanes, `partnerParkSpot`, `partnerParkByS`, `noEighthBallBeforeS`): the ball that would make the 8th is never fired before `noEighthBallBeforeS`, our PARK waits for `partnerParkByS`; no team name in any preset | Loaded; both rules |
| `LegTableTest` | `legs.bin` hash checked at INIT; a mismatch is a WARNING and Mode 2 still runs | Both |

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
| `CommandAllocTest` | Bytes per tick of a command tree [VERIFY against INTEGRATION.md]; if over 0, the small Queen Bee command core replaces it (ARCH 11.1) | Measured and recorded |
| `QbCommandsTest` | Every named command (`qb.collect`, `qb.score`, `qb.flower`, `qb.park`, ...) registers once and maps to one goal | All |
| `AutoSelectorTest` | Refuses to arm with a route error, a missing camera for a camera-decided route, an unready Pinpoint, or an invalid turret zero; never reads a Kinetic chooser | Each refusal |
| `HandoffTest` | Pose, turret offset and zero state, lift zero, **the last raw turret and lift counts**, held balls, gate phase, alliance; written every loop (no `stop()` needed); pose expiry 30 s, **no time expiry for the turret offset** while the raw count is continuous; at TeleOp INIT the zero is dropped only on reset evidence (a raw count near 0 when the stored one was not, or a jump over 25,000 counts); a 2 deg relaxation keeps it VALID; the lift zero follows the same rule | All fields; every rule |
| `KineticToPedroTest` (BUILD, request G3) | Kinetic cubic paths to Pedro chains: endpoints exact; shape error (largest distance between 200 samples of each) 0.25 in or less [est]; heading targets kept | All legs in `legs.bin` and 100 seeded live paths |
| `LegLibraryTest` | Every leg passes `KineticCollision` checks with the G402 keep-out; the cache covers every node pair the routes and the planner use | All |
| `PathServiceTest` | A live re-plan with the partner as a `KineticKeepOut.circle` never enters the circle or crosses the center line; the same request gives the same path; a failed or slow call falls back to the cached leg; two instances on two threads match a single-thread golden (the G22 check, required before the worker may plan) | All |
| `KpathParseTest` | Every committed `.kpath` parses with `KineticPath.parse` and checks clean | All files |

### 4.15 `teleop`

| Test | Checks | Pass |
|---|---|---|
| `ModePickerTest` (from `ModeSelectorTest`) | A 1 s hold in INIT picks the mode [VERIFY with the user]; shown on the Driver Station and the LED | Exact |
| `AutoScoreTest` | In AUTO_SCORE the robot fires only when `FireGate` passes; the hold-fire button (LS press or D-pad left [VERIFY with the user]) vetoes; FLOWER, park, and eject holds also veto | All |
| `AimAssistTest` | Fires only while RT is held and the hard gates pass | All |
| `AssistsTest` | RT lane, LT FLOWER, D-pad park, with stick takeover | All |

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
| `KineticSetupTest` | With counting `KineticPort`: field frame `pedro` once before any pose; extents from `QbConfig`; tunables and controls registered once | Exact |
| `CompetitionParityTest` (`SimTest`, two JVM forks) | One whole sim match with Kinetic competition mode on and one with it off, same seed: every decision (goals, sub-machine states, fire events, tasks, outputs) identical | Identical decision logs |
| `BetaGuardTest` | Section 9.3 | All |
| `BetaOpModeListTest` | Every beta OpMode is in Driver Station group "QB Beta", named `KB-xx ...`, never in a match group, and its id is in the local list `kinetic/beta/kb-ids.txt` (copied from the final `BETA-TESTS.md`) | All |
| `KineticSimHostSmokeTest` (desktop only) | `sim/KineticSimHost` starts `KineticCore` through its SPI, a client connects on the chosen port, and stop releases it; run at every re-pin first | Start, connect, stop |
| `TurretTrackingSimTest` | The sim turret with the field-lock feedforward (clamp tied to `SOTM_MAX_TURRET_RATE_FRAC` plus 0.1, `KINETIC-PLAN.md` 11.2) at each moving-shot ladder level | Tracking error within 1.0 deg at every level |

### 4.18 `logging`

| Test | Checks | Pass |
|---|---|---|
| `InputLogTest` | The ring is sized for 1 to 2 s of worst-case records; on an SD stall it fills, drops, and counts, never stalls the loop; every record carries its loop index, so a drop leaves a visible gap; records are fixed layout | Exact |
| `LogSizeTest` | Builds the worst-case record from `LogSchema` (16 tags in view, a shot loop with the `Shot/Arc3d` arc, every alert raised, a plan result) and the typical record; the arc appears only in shot loops; the ring holds at least 1 s of worst-case records; the typical busy loop is about 600 bytes [est, a starting figure] | Typical under 800 bytes; ring at least 1 s of worst case |
| `ReplayGapTest` | A log with a dropped record: `ReplayHarness` stops comparing at the first gap and reports "replay not valid after loop N", never a false mismatch | Exact |
| `WpilogRoundTripTest` | A written WPILOG reads back with the reader in `shared/fieldmath`: every entry, type, and metadata JSON (role, units, frame) | Equal |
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
(about 120 KB).

## 6. The desktop match sim (BUILD; live view through `KineticSimHost`)

### 6.1 What runs

The real `Robot`, superstructure, shot solver, estimator, planner (worker run inline, results held back as in 6.2),
Pedro (or the flagged sim follower, ARCH 6.4), and real `com.kinetic` calls (the Kinetic server is not started in
batch runs, so calls are cheap and never throw [VERIFY against INTEGRATION.md]; with the live-view flag,
`sim/KineticSimHost` starts it, 6.9), on `SimParts`. The match OpModes are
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
  LPS["LoopPeriodSampler (fieldlab.json)"] --> MR
  RB --> LOG["WPILOG: robot entries plus Sim/* truth entries"]
  REF --> SS["Score sheet JSON and Markdown"]
```

### 6.2 Time

One loop in the sim, in order:

```java
// MatchRunner.runLoop(): one robot loop (test code, plain Java)
double tStart = loopStartS;                                   // the time Clock returns this loop
TxPlan plan = txPlanner.plan(lastLoopTxList);                 // this loop's reads and writes, in ARCH 5.1 order
double[] readAt = sampler.readTimes(tStart, plan);            // each read's sample time = tStart + costs of earlier transactions
world.advanceTo(tStart);                                      // 2 ms physics sub-steps, last one shortened
simParts.prepareReads(readAt);                                // each sensor sampled at its own read time
robot.update();                                               // the real code; Clock returns tStart
double[] writeAt = sampler.writeTimes(tStart, plan, computeS); // after reads, compute, and earlier writes
simParts.scheduleWrites(writeAt);                             // each output reaches its plant at its own time
loopStartS = tStart + sampler.periodS(plan, computeS);        // seeded: per-kind costs plus compute plus spikes
```

- **Physics step:** 2 ms fixed (RK4 for the flight model, semi-implicit Euler for the plants), with the last sub-step
  shortened to land exactly on event times (read times, write times, frame captures).
- **Loop period (`LoopPeriodSampler`):** the sum of this loop's transactions, each cost drawn from FieldLab's measured
  distribution for its kind (FL-01), plus compute (hub p50 per section from 3.3 or `measured.json`, with +/-20%
  uniform jitter [est]), plus a spike process for garbage collection and system pauses (FL-02). Before FieldLab data
  exist: the ARCH 5.7 middle case (bulk 2.5 ms, I2C 3.0 ms, write 1.0 ms) with log-normal jitter (sigma 0.2), and a
  spike of 10 to 30 ms on 0.3% of loops [est]. A `fixedPeriod` option (20 ms) exists only for unit tests that must
  not depend on timing.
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

| Plant | Model | Nominal values | Noise and spread per seed | Replaced by |
|---|---|---|---|---|
| Drive | 4 DC motors (linear torque-speed at battery voltage times power), mecanum force at 45 deg rollers at the real wheel positions, rigid body in x, y, yaw; traction limit per wheel; rolling drag | Mass 22.1 kg (CAD LAYOUT; cap 20.0 kg); yaw inertia 0.45 to 0.75 kg m^2 [est]; 5203 312 rpm motor constants from goBILDA's sheet [VERIFY]; wheel radius 52 mm; strafe 0.8 of forward [est, StarterBot sim]; traction mu 0.9 [est]; rolling drag 0.03 g [est] | Motor constant +/-5%; traction +/-10%; dead zone 0.06 power [StarterBot sim] | FL-06 (method and tile traction), Queen Bee step tests (M9) |
| Drive, simple check | First-order speed lag with dead zone (the StarterBot's realistic drive: tau 0.15 s, top 50 in/s forward, 40 in/s strafe, 5 rad/s turn, dead zone 0.06, a pose 3 loops old) | As listed | None | Kept as a second plant: Pedro results must hold on both |
| Pinpoint | Pod travel from the chassis motion at the pod positions (`QbConfig`), integrated at 2 ms; heading from the Pinpoint's own IMU | Pod offsets from `QbConfig` (CHANGING) | Scale error per pod N(0, 0.4%) [est]; pod offset error N(0, 1 mm) [est]; heading drift N(0, 0.3 deg/min) [est]; position noise 2 mm per m driven [est]; slip on collisions over 1 g or when traction is exceeded (a step of 5 to 60 mm and 0 to 5 deg [est]) | FL-05 |
| Hub IMU | True heading plus bias random walk; tilt from chassis acceleration; impact spikes | Read only on its paced slot | White noise 0.05 deg, bias walk 0.1 deg/min [est] | FL-07 |
| Turret | CR-servo speed curve `w = w_max x max(0, |u| - d) / (1 - d) x sign(u)`, first-order lag, acceleration limit, backlash between ring and encoder gear, hard stops at -200 and +200 deg; 22,528 counts per turn | w_max 300 deg/s at the turret [est]; d 0.05 [est]; lag 0.03 s [est]; acceleration 3,000 deg/s^2 [est]; backlash 0.5 deg [est] | w_max +/-10%; the two servos differ by up to 5% [est] | `QbTurretTuning` on the bench (M9) |
| Flywheel and top roller | `J dw/dt = (Kt / R)(V u - Ke w_m) G - b w - c sign(w)` on the main shaft; ball load from `LaunchModel` with the sim's "true" coefficients; encoder 28 counts per motor turn, read as hub velocity | J 3.05e-4 kg m^2 [est, recompute for 16T:24T]; main = 2/3 motor (CAD; spec says 1:1, [VERIFY]) | J +/-10%; friction +/-20% [est] | Kinetic Mechanisms page spin-up and burst tests (M9) |
| Hood | Rate-limited servo with first-order lag; analog feedback | About 140 deg/s at the hood (35 deg in 0.25 s); lag 0.04 s [est] | Feedback noise 0.3 deg; PWM-to-angle offset +/-1 deg per seed [est] | Hood calibration (M9) |
| Lift | Carriage on a belt (80 mm per pulley turn), 13.7:1 motor, gravity minus constant-force springs, hard stops at 0 and 150 mm | Carried mass 3.4 kg [est]; net load after springs about 3.2 N [est]; 4.81 counts per mm [VERIFY] | Mass +/-10%; friction +/-30% [est] | Kinetic LIFT Measure (M9) |
| Indexer and gate | Balls as positions along a 1-D path (mouth, lane, elbow, column, P1 under the gate, kicker, wheels) moving at the driven surface speed while driven; the gate crank angle integrates the true servo rate; a ball leaves P1 at the release angle | Station speed 4.07 m/s at full command; 0.35 s per POLLEN, 0.5 s per NECTAR at the gate [est] | True crank rate = calibrated rate x (1 + N(0, 3%)) per seed, +/-2% per turn [est]; release angle +/-10 deg [est] | Gate bench test (M9) |
| S1 color | **Integration period:** a reading types a ball only if the ball was inside the 30 mm window [est] for at least half of the sensor's integration period (`S1_INTEGRATION_MS`, about 24 ms [VERIFY the Color V3 setting]) ending at the read time; type correct with probability 0.98 [est] when seen; a second sample when the ball stops at P1 (typing recovery) | Read every loop while intaking; the indexer at `TYPE_SPEED` [TUNE] while a ball crosses | A fast POLLEN (2.89 m/s) is inside the window about 10 ms, so at full speed it is often missed; at `TYPE_SPEED` it is seen | S1 bench test (M9): UNKNOWN rate at full speed and at `TYPE_SPEED` |
| S2 break-beam | Blocked while a ball center is within one radius of the beam height | In the bulk read | Edge time exact to the physics step | None needed |
| S3 laser | Ray to the left-pocket ball or wall | Analog | As wall lasers | FL-08 |
| Intake | A ball whose center enters the capture zone with the visor open and relative speed under 1.5 m/s [est] is captured with probability 0.9 [est] | Roller 2.89 m/s surface | Per-ball draw | Intake bench test (M9) |
| Shovel | Servo pose with feedback; drain: after tilt 6.7 deg or more [est], balls roll out one every 0.35 s [est] | Tilt about 10 deg (4 to 16) | Drain time +/-20% [est] | Shovel field test (M9) |
| Wall rays | Cone cast: 9 rays across +/-12.5 deg horizontally times 3 rows vertically from the lens; nearest hit among the perimeter glass (inner face at +/-1,795.12 mm from the field center, z 2.3 to 278.5 mm), the top rail (inner face at +/-1,792.86 mm, z 266 to 296 mm), HIVE feet and legs, FLOWER base plates and pipes, robots (boxes), and balls (spheres); all measured dimensions | Lens positions from `QbConfig` (front and sides z 256 mm, rear z 153.5 mm) | Bias per sensor N(0, 5 mm); noise sigma = 3 mm + 1% of range; dropout 0.5% of samples; new value every 20 ms (goBILDA) and 33 ms (REV 2m) [est, VERIFY] | FL-08 |
| Limelight | Pinhole camera at robot + turret angle + lift height + lens offset (95.0 mm, config), 36 deg pitch, portrait; per-tag camera-space pose for each HIVE tag whose 4 corners are in the image, faces the camera within 65 deg [est], and is within 3.5 m [est]; tag poses per tilt state from `TagMap`, moving during a tip | 640 x 480, field of view about 54.5 x 42 deg (portrait swaps them) [VERIFY from Limelight's docs]; frame rate 50 fps [est] | Position noise sigma = 5 mm + 0.6% x (range in m)^2 [est]; angle noise 1.5 deg [est]; capture-to-result latency N(25 ms, 5 ms) [est]; frame drop 2% [est]; detection lost when the camera turns faster than 180 deg/s [est] | FL-09, FL-10 |
| Webcam | Ball detections in the intake view (later milestone) | Pose from `QbConfig` (CHANGING) | Miss 5%, false 1% [est] | Later |
| Battery | `V = V_oc - I R`; `V_oc` falls through the match; `I` from every motor model | R 0.045 ohm total [est]; `V_oc` 13.0 V falling to 12.3 V over a match [est] | Start `V_oc` uniform 12.6 to 13.3 V [est] | Queen Bee logs (M9) |
| Hub link | EH data fresh, frozen, throwing, or **timing out**: each EH call during a link fault costs `ehTimeoutMs` (100 ms [est] until FL-01 measures it with the RS-485 cable pulled), which `LoopPeriodSampler` adds to that loop; the quarantine (ARCH 7.2) limits it to the 2 Hz probe | Fresh | Faults only | FL-01 |
| Collisions | Robot footprint (stowed 452 x 452 mm; shovel reach from `QbConfig`) against walls, HIVE frame, FLOWER base plates (rigid), and robots (soft penalty spring) | Contact friction 0.3 [est] | None | FL-07 |

Two numbers in the wall-ray row matter for the wall sensors [calc]: a lens at z 256 mm with a 12.5 deg half cone
reaches the top rail (z 266 mm) at about 45 mm out (10 / tan 12.5 deg), and the rail face is 2.26 mm nearer than the
glass. So most front and side readings see the rail edge as well as the glass; FL-08 measures what the sensors really
report, and the plant follows the measurement.

### 6.4 Ball flight and the "true" world

- Balls fly with the same `FlightModel` code as the solver, but with the sim's own "true" coefficients, drawn per seed,
  so the sim tests the solver instead of agreeing with it:

| True value | Draw per seed | Why |
|---|---|---|
| Cd | Uniform 0.40 to 0.60 (solver default 0.50) | The biggest model unknown after exit speed (`notes-practice-shooting.md` 3.2) |
| CL | Uniform -0.05 to +0.10 | Sign unknown for these Reynolds numbers (3.3 there) |
| Launch efficiency per piece | Solver value x (1 + uniform -3% to +3%) | Per-piece efficiency differs 3 to 5% (4.2 there) |
| Efficiency drift | -1% per 20 shots [est] (wheel heating and wear) | Tests the trim layer and its logging |
| Ball mass, diameter | Per ball: mass +/-4%, diameter +/-1.5 mm [est until the team's measurements] | The manual says sizes vary |
| Shot-to-shot | Exit speed sigma 1.0%, launch angle sigma 0.5 deg, yaw sigma 0.5 deg, spin sigma 10% [est] | Repeatability |
| Air density | 1.204 kg/m^3 x (1 +/- 3%) | Events at other altitudes |

- A **"nominal world"** (true = the solver's values, shot-to-shot noise on) gives the solver's best case; a
  **"mismatch world"** (every true value at the far end of its range, worst direction) shows how the fire gate and
  trims behave when the model is wrong.
- **Scoring a shot:** the ball scores when its center crosses the up CELL's opening plane inside the opening (14 in
  tall at the peak, about 7.6 in at the sides [VERIFY with the official field numbers], 20 in wide) moving inward. Within
  one ball radius of an edge it is a rim hit: in or out with probability 0.5 [est, FL-12]. A ball that misses falls,
  bounces (coefficient from FL-12), and rolls (deceleration from FL-12) as a floor ball again.

### 6.5 Game model and referee

- **Field:** measured dimensions only (`FieldGeometry`, ARCH 21): 141.348 in inside the glass, HIVE frame and axes,
  CELL aim points, tag rows, FLOWERs (base plate top 8.993 mm, middle ring underside 99.163 mm), GARDENs, LOADING ZONEs.
  An **"as-built" variant** uses the team's FL-04 measurements of its own practice field, because real fields vary
  (the manual allows +/-1 in), so the code is tested on both.
- **Balls:** start positions from the manual (pre-loads, GARDEN, FLOWER stacks, staged NECTAR); human-player NECTAR into
  the LOADING ZONE at a scripted rate, all remaining NECTAR allowed from 1:00 (G426.B).
- **HIVE:** the tip model of `notes-rules.md` 5 (8 POLLEN-equivalents, NECTAR 5/3; the starting up CELL tips on the 3rd
  POLLEN) with a "tossed vs placed" margin of one ball, a swing of 0.6 s and a settle of 1.5 s [est, FL-11], the down
  CELL dumping into the spill zone (about 40 in reach, 1.0 s fall window [est, FL-11]); the tags move with the CELLs.
- **Referee:** Table 10-2 scoring (the same values as `ScoreModelTest` in 4.9), assessed at the times in `notes-rules.md` 1
  (LEAVE and AUTO PARK at 30 s; CELL contents, GARDEN, and TeleOp PARK at rest after 0:00; TIPs all match; FLOWERs
  throughout and at the end). Fouls flagged with the time and the rule: G402 (the true footprint polygon crosses
  x 70.674 in AUTO, checked every physics step), G403 (any powered motion in the transition), G404 (motion after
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

### 6.7 Fault matrix (`FaultMatrixTest`, hard)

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
| Control Hub reset or brownout | At START and mid-match: CH outputs dropped for 50 to 300 ms, the turret raw count and the Pinpoint both jump to 0 | `CH_RESET`: every CH output re-sent, modes and PWM enables re-queued, I2C devices re-initialized one per loop; turret arithmetic repair; Pinpoint re-seed; staggered enables at START |
| S2 stuck clear | Beam never breaks | `S2_FAULT` after 2 missed edges; count from S1 passes and wheel dips; intake stops at 3; FLOWER picks refused; no G407 violation in any seed |
| S2 stuck blocked | Beam always broken | `S2_FAULT` after 3 s with the gate turning; same fallback |
| I2C device failing quietly | Pinpoint frozen values; S1 all zeros; a read that takes 5 to 30 ms | Value-based detection; per-device back-off (every 10th loop) and `I2C_BACKOFF` alert; loop stays under 40 ms |
| Hand-off delay over 30 s | AUTO to TeleOp transition of 35 s | Turret zero kept (no time expiry while the raw count is continuous); pose re-seeded at TeleOp INIT |
| Turret relaxed 2 deg | Turret moved 2 deg (backlash or cable wrap) between AUTO stop and TeleOp INIT, raw count continuous | Turret zero stays VALID; no re-home; shots allowed |
| Missed pickup | Capture probability 0 for one ball | Re-plan; no stall |
| Jam (intake, indexer, lift, flywheel) | Plant speed held at 10% of command for 1 to 3 s | Reverse burst, retry, fault after 3 tries |
| Stuck gate | Crank rate 0 | Timeout, recovery steps in order, `GATE_FAULT`; no feeding |
| Gate out of phase | Crank phase 90 to 270 deg off at START | Long first timeout; S2 sets the phase; at most 1 ball lost |
| Low battery | `V_oc` 11.0 falling to 10.3 V | `LOW_BATTERY` alert under 11.5 V; shots refused under 10.5 V |
| Loop overrun | One 45 to 80 ms loop | `LOOP_OVERRUN` alert; transaction list logged; the next shot refused |
| Expansion Hub lost | EH bulk read throws, times out, or freezes, for 0.5, 2, and 5 s | `EH_LOST` holds; EH quarantine (no EH call except one probe every 0.5 s); the probe-loop rule (ARCH 7.2, the same in D4): every loop except the probe loops (cause `EH_PROBE`, at most 2 per second, each at most 40 ms + `EH_PROBE_MAX_MS`) stays under 40 ms, and a probe over `EH_PROBE_MAX_MS` stops probing for the rest of the OpMode (`EH_LOST_FINAL`); no action on zeroed encoders; drive and turret keep working; on return every EH output is re-sent the next loop and modes are re-queued; flywheel resumes and the lift re-zeros |
| Turret encoder reset | Raw count set to 0, robot still; and while turning | Still: arithmetic repair, zero stays VALID, `ZERO_REPAIRED`. Turning: INVALID, amber LED, no turret shots; re-home after START only if decision 5 turns it on; no false alarm while turning through raw 0 |
| Turret static lost | TeleOp INIT without a hand-off | INVALID at INIT; nothing moves in INIT |
| Lift zero lost | EH reset | ZERO_UNKNOWN, REZERO after START |
| Exception in a loop phase | A fake throws in each of the 17 steps in turn | Only that subsystem goes safe; a drive or Pedro throw gives sticks-only |
| Worker late or throwing | Plan delay 0.2 to 2 s; a thrown job | Fallback within 150 ms of the task end; replay gives the same decision |
| Partner in the lane | `PartnerBot` parks in a leg | A live detour with the partner as a keep-out circle (or the next cached leg); a 0.3 s stall triggers a re-plan |
| Front REV 2m slow | Each range read blocks for the FL-01 time (until then 0 to 30 ms [est]) | Status poll and range read stay in their slot; the loop gate holds or the read is counted as the named cause; decision 14 (analog fallback) if it cannot |
| HIVE tips mid-shot | Tip forced while the robot aims | `HIVE_TIPPING` refusals; `TAG_ON_MOVING_CELL` rejects |
| SD card full | Log writes fail | One alert; loop unaffected |
| SD card stall | `LogWriterThread` blocked 0.5 to 3 s (the FL-15 numbers once measured) | The ring fills, records are dropped and counted, the loop is unaffected; replay reports "replay not valid after loop N" at the gap |
| Saved tunable differs from the shot surface, `MATCH_LOCK` on | A changed shot tunable at INIT | WARNING; the committed surface is used; scoring stays on |

### 6.8 Scenarios and the PR set

| Scenario family | Name pattern | Notes |
|---|---|---|
| Mode 2 AUTO | `auto-m2-<route>-<alliance>-<start>` | Every ported route |
| Mode 1 AUTO | `auto-m1-<start>-<partner>` | Start spots R1 to R4 (draft), partner presets |
| TeleOp | `teleop-autoscore-solo`, `teleop-autoscore-defended`, `teleop-aimassist`, `teleop-manual` | `SimDriver` policies |
| Full match | `match-<mode>-<start>-<partner>` | INIT to end |
| Faults | `fault-<name>` | Section 6.7 |
| Solver | `shots-still-grid`, `shots-moving-grid`, `shots-mismatch` | Shot acceptance (6.10) |

The **PR set** (`simSet -Pset=pr`): 20 seeds x 2 modes of `match-<mode>-R1-P2`, every Mode 2 route on both alliances
with 1 seed, and the fault matrix with 1 seed each: about 100 matches [est], about 3 minutes with 4 forks [est].

### 6.9 Outputs and the Kinetic view

- **One WPILOG per run** (`build/sim/<run>/match.wpilog`): every robot log entry (the same `LogSchema` as the robot)
  plus truth entries: `Sim/TruePose` (pose3d-style, role `pose` [VERIFY against INTEGRATION.md for the role name]),
  `Sim/Balls` (positions), `Sim/Referee/Score`, `Sim/Referee/Fouls`, `Sim/Shots` (true arcs), `Sim/Faults`. Entry
  metadata carries Kinetic's JSON keys (role, units, frame, group) so Kinetic's Open file and Replay draw the poses
  [VERIFY that a non-Kinetic WPILOG with that metadata draws poses]; AdvantageScope reads the same file.
- **What to look at in Kinetic** (a short checklist in `docs/SIM.md`): the Field shows the estimated robot, the
  `Sim/TruePose` ghost, `Field/Fused`, and the Kinetic SHADOW trace; the shot ground track and landing circle; the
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
  refit, and the fit is a reviewed change to the plant's nominal values. Kinetic's Mechanisms page Measure and Model
  check (INTEGRATE) give the same fits for the mechanisms.
- **Before Queen Bee exists:** FieldLab checks the plant *structure* on the StarterBot (FL-06: does a first-order model
  with a dead zone and a traction limit fit a mecanum robot on tiles with R^2 0.95 or more?), and gives the field,
  sensor, ball, and hub numbers directly.
- **Swap rule for Kinetic plants (mechanism testkit WAIT 1.10.0; request G15):** a Kinetic plant replaces a Queen Bee plant only if it passes the same
  `PlantFitTest` at least as well.

### 6.12 Run sizes and speed

- **Speed target:** a 158 s match in 5 s or less on a laptop [est] (about 79,000 physics steps and about 7,000 robot
  loops). `SimSpeedTest` reports the real-time factor; it is a report, not a gate.
- **Monte Carlo (`monteCarlo`):** 500 seeds per start spot and partner preset per mode (ARCH 11.4), nightly or by hand.
  Mode 1 and Mode 2 use the **same seeds** (common random numbers), so the comparison is paired. Mode 1 is the event
  default only if (ARCH 11.4) it beats Mode 2 on the mean and on the worst 10%, and the paired bootstrap 95% interval of
  the mean difference is above 0 (10,000 resamples, seeded). The table goes to the drive team booklet.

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

The same entries are in the input log, so the sim's WPILOG and the robot's log carry every arc; AdvantageScope can draw
a 3D trajectory from an array of points [VERIFY the array type it needs].

### 7.3 Robot 3D model and POIs

- Queen Bee's own robot CAD (team-owned; never the field CAD) is exported as the robot model for Kinetic's 3D pages when
  item/r3d lands, with components bound to `Turret/AngleDeg`, `Lift/HeightMm`, `Hood/AngleDeg`, and `Shovel/TiltDeg`
  (ARCH 14), and POIs: `shooterExit`, `limelight`, `wallFront`, `wallLeft`, `wallRight`, `wallRear`, `intakeMouth`,
  `pinpoint`.
- Whether the model file (GLB) goes in the public repo is the user's call [VERIFY with the user]; the guard (10.2)
  allows only its one named path.

### 7.4 Tests

| Test | Checks | Pass |
|---|---|---|
| `ShotArcTest` (4.8) | 60 points from `FlightModel` | Within 1 mm |
| `ShotViewTest` (4.16) | Topic names, units, rates; nothing in competition mode | All |
| `RobotPoiTest` | Every `KineticRobot.poi` against `QbConfig` (ARCH 13) | Within 0.1 in (2.54 mm) [est] |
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
   `tunables.json`), and the competition flag file `/sdcard/FIRST/kinetic.competition` if it exists. Record a hash of
   each.
3. Install FieldLab; create or select the `FieldLab` configuration (the StarterBot's devices plus any test bracket
   sensors on free ports [VERIFY free ports on the StarterBot hub]).
4. Run the cards for the session.
5. Restore `/sdcard/FIRST/kinetic/` and `/sdcard/FIRST/kinetic.competition` byte for byte from the backup (and
   delete the flag file if there was none), reinstall the StarterBot app from the team repo at the recorded commit,
   select the team's configuration, and run the team's "00 Robot Check". Robot Check also confirms the snapshot is
   unchanged: the hashes of the Kinetic folder and the flag file equal the step 2 hashes. The session ends only when
   both pass.

**Safety (firm):** anything that moves runs on blocks unless the card needs the floor; the user is present for any
motion; `FieldLabGuard` (the FieldLab copy of `BetaGuard`'s rules) asks "Robot on blocks? (A to confirm)" or "Floor
test, user present? (A to confirm)", clamps power to 0.6 unless the card names a higher clamp, and stops on any
gamepad button; nothing runs during a match. The Kinetic session drives only the Kinetic app, never the Driver
Station.

### 8.3 Data flow

```mermaid
flowchart LR
  FLR["FieldLab runs (CSV + Kinetic recordings)"] --> AN["FieldLabAnalyze (laptop)"]
  AN --> FJ["data/fieldlab.json (measured numbers only)"]
  FJ --> EM["emit.py: TagMap, FieldGeometry checks, wall gate defaults"]
  FJ --> SIM["Sim: LoopPeriodSampler, plants, game model"]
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
  "fieldCheck":  { "insideGlassMm": {}, "wallTopMm": {}, "hive": {}, "flowers": {}, "tapes": {} },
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
- Feeds: `txCostsMs`, the sim's `LoopPeriodSampler`, `LoopPeriodPredictionTest`, and the lever choice in ARCH 5.7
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
- Measure on the team's practice field and compare with the official measured numbers: inside size glass to glass
  (3,590 mm, the manual allows +/-1 in), wall top height (295.8 mm in the official field inventory; `notes-rules.md`
  says 11.437 in = 290.5 mm, so this settles which [VERIFY]), glass and top-rail heights, tile seams, HIVE frame
  position and pivot height (1,116 mm), up CELL lip height (53.5 +/- 0.5 in), tag row heights (up about 49.79 in, down
  about 35.52 in), FLOWER axis positions, base plate top (8.993 mm), middle ring underside (99.163 mm), LOADING ZONE and
  GARDEN tape.
- Accept: each item measured twice by two people; differences beyond the manual's +/-1 in are flagged.
- Feeds: `fieldCheck`; the sim's "as-built" field variant (6.5); any official number that the field disagrees with is
  reported to the user before it is used.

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
  and Pinpoint speed disagree by more than 5% (traction limit); stopping distance from full speed.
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
- Steps: at 60, 100, 150, 200, 253, 280, 400, and 600 mm from the glass, at yaw 0, +/-5, +/-10, +/-15, +/-20 deg, 200
  samples each: mid-panel, at a panel joint, near a corner (two walls in the cone), facing a FLOWER base plate and
  pipes, with a POLLEN and a NECTAR at 100 and 200 mm in the cone, and with a robot-sized box in the cone; then while
  moving along the wall at 0.3 m/s; time between new values.
- Accept: the +/-30 mm gate, the 15 deg square limit, and the clean ranges (253 and 280 mm) are confirmed or new values
  are proposed to the user (these are user decisions [VERIFY on the bench]).
- Feeds: `wallSensors` (bias and sigma vs range and angle, glass vs rail, blocked signatures, dropout rate, update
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
- Accept: each tag's solved position agrees with the tape check within 10 mm [est].
- Feeds: `hiveTags` (the `TagMap` per tilt state, through `emit.py`) and `limelight.poseSigma` (noise vs range and view
  angle). Only measured tag poses are committed; tag poses read from the official field CAD stay local and are never
  committed.

**FL-11 HIVE tip timing** (no robot; balls by hand; 240 fps video). *Robot-agnostic:* field behavior.
- Steps: tip the HIVE 10 times from each state following the tip table (`notes-rules.md` 5), placed and tossed; film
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
- Steps: time `Kinetic.topic(...).put` for 10, 50, and 100 topics, `Kinetic.inputs` for a 10-field and a 30-field group,
  and the same calls in competition mode, 10,000 calls each [VERIFY against INTEGRATION.md for the call shapes].
- Feeds: `kineticCost` (the practice budget of 1.5 ms in 3.3, the slice size in `Publisher`). The numbers also go to the
  Kinetic session as a generic report with round numbers (section 9), since FL-14 overlaps Kinetic's KB-45 (inputs
  cost).

**FL-15 SD-card stall** (hub only, nothing moves). *Robot-agnostic:* the hub's storage.
- Steps: write log-sized records (600 and 2,000 bytes) at 50 Hz for 10 minutes through a copy of `LogWriterThread`,
  once on a good card and once on a slow card, with an `fsync` every 1 s; record every write and `fsync` over 20 ms.
- Accept: the longest stall, the stall count per minute, and the 99th percentile.
- Feeds: the ring size of ARCH 15 (1 to 2 s of worst-case records), the SD-stall fault row in 6.7.

### 8.5 FieldLab's own tests

`FieldLabAnalyzeTest` (laptop): each card's analysis on a recorded sample CSV gives known numbers (fits, percentiles,
the tag least-squares solve on synthetic views with known tags within 0.1 mm). `FieldLabOpModesTest`: every OpMode is
named `FL-xx`, uses `FieldLabGuard`, and imports nothing from Queen Bee's `TeamCode`. FieldLab builds in CI (10.1).

## 9. Kinetic beta tests on Queen Bee (hooks and procedure)

`BETA-TESTS.md` is FINAL. `KINETIC-PLAN.md` 0.1 maps the old QB-BT ids to its KB ids and holds the Kinetic side of
the same procedure. Kinetic is redesigning its test and tuning pages for one person, so each run card names the KB
test's goal, not today's page steps. **No KB test runs on the StarterBot.**

### 9.1 Tiers and where they run

| Tier (`BETA-TESTS.md`) | Where on Queen Bee | Earliest milestone |
|---|---|---|
| A, hub only | Queen Bee's hub, nothing moves | M9 bring-up day 1, or earlier on Queen Bee's own hub if the user allows it (`KINETIC-PLAN.md` 29, item 1) |
| B, on blocks | Wheels off the floor, mechanisms inside soft limits | After gate D4 |
| C, on the floor | Open floor, user present | After gate D5 |
| D, on a field | The team's field, user present | After gate D6 |

### 9.2 Procedure for one KB test

1. **Pin check.** The test runs on the pinned Kinetic copy named in `kinetic.pin` (commit and tree);
   `KineticManifestTest` passed on that build.
2. **Run card.** Copy the KB test's steps into a Test Day checklist `docs/procedures/beta/KB-xx.md` with the tier, the
   expected result, and the stop condition.
3. **Tell the Kinetic session first** if any step is Kinetic-driven and moves a motor or servo. Wait for its answer.
4. **Start on the Driver Station.** A person starts the `KB-xx` OpMode (group "QB Beta"); `BetaGuard` confirms the
   tier; the Kinetic session drives only the Kinetic app.
5. **Run and record.** `BetaLog` writes the run to the input log and a summary line.
6. **Results.** Add an entry to `docs/kinetic-beta-results.md` in the `BETA-TESTS.md` format (raw robot numbers
   allowed there): a heading `### KB-07, run 1`, then the pin (`7128e3c`, tree `7eaa9c5`), the app build, the date,
   the tier, PASS, FAIL, or BLOCKED, the battery volts at the start of every tier B, C, or D run, the numbers, the log
   file, observations, and whether a report was sent.

7. **Report.** Anything sent to Kinetic uses generic wording and round example numbers, no team number or robot name
   (`kinetic-requests.md` rules); a bug report has numbered repro steps.

### 9.3 `BetaGuard` rules and tests (`BetaGuardTest`)

| Rule | Test |
|---|---|
| A moving beta OpMode asks "Robot on blocks? (A to confirm)", or for a floor-needed test "Floor test, user present? (A to confirm)", and nothing moves before A | No output other than zero before the confirm |
| Power clamp 0.6 on every motor and CR servo | No output above 0.6 in 10,000 fuzzed commands |
| Refuses to start with `MATCH_LOCK` on, or with Kinetic in competition mode | Refused with a named reason |
| Any gamepad button press stops everything the same loop | Exact zero sent in the loop of the press |
| Never in a match OpMode group; never `@Autonomous` with `preselectTeleOp` | `BetaOpModeListTest` |

### 9.4 Re-pin re-tests

Each new Kinetic pin (ARCH 14) runs: the whole unit suite, replay parity on the golden logs, `CompetitionParityTest`,
the allocation ratchet, the budget report, `KineticSimHostSmokeTest` first, and the KB tests whose Kinetic files
changed in the pin (from `git diff --stat` between the two pinned trees), plus the tier A smoke set of `BETA-TESTS.md`.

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
      - run: python tools/guards/check_authors.py       # every '%ae %ce' is a GitHub noreply address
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
| Field CAD or models made from it | Paths `cad/vendor/andymark/**`; names `field_official*`, `field_model.json`, `flower_model.json`, `*_rays.json`; extensions `.step`, `.stp`, `.stl`, `.obj`, `.3mf`, `.glb`, `.gltf`, except the one allowed robot model path in 7.3 if the user allows it |
| An email address | `[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}`, no allow-list except `noreply` GitHub addresses in workflow files |
| **Commit metadata** (`tools/guards/check_authors.py`, run by the pre-push hook and by its own CI job) | `git log --format='%ae %ce'` over the pushed commits (CI: the whole history) shows any address that is not a GitHub noreply address. Set up by `tools/setup-repo` (ARCH 3.1) after the user answers README question G1 |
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
| **D3 Robot Check, static** | Nothing moves: hubs found, battery 12.4 V or more, every device answers, Pinpoint reads, IMU reads, each wall sensor reads a known target within +/-10 mm [est], Limelight sees a tag, S1, S2, S3 respond to a ball by hand, turret on its zero stop reads within +/-1 deg, INIT shows no FATAL and lists every `DISABLE_` flag | All steps PASS |
| **D4 On blocks** | Wheels off the floor. Each mechanism at 0.3 then 0.6 power: directions right; soft limits stop it before the hard stops; the turret sweeps -190 to +190 deg with the cable wrap free; the lift goes 0 to 150 mm and back; the hood reaches both feedback marks; the gate turns one ball's worth and S2 re-phases it; interlocks refuse named cases; pulling the RS-485 cable gives `EH_LOST` within 5 loops, the EH quarantine (only the 2 Hz probe), the probe-loop rule of ARCH 7.2 (probe loops at most 40 ms + `EH_PROBE_MAX_MS`, every other loop under 40 ms, probing stops if a probe exceeds the cap), nothing acting on zeroed encoders, and on reconnect every EH output re-sent; a CH reset (the user cycles the CH's servo power while the robot is on blocks [VERIFY a safe way with the user], or the bench log's scripted reset) gives `CH_RESET` with every CH output re-sent and modes re-queued; START shows the staggered enables in the transaction log; the front REV 2m read never blocks the loop (or decision 14's analog sensor is fitted); any button stops all; `QbHubBenchmark` both phases; on-hub replay parity of the bench log | `QbHubBenchmark`: compute p95 4 ms or less; loop p50 20 ms or less, p95 28 ms or less in the scripted busy case; transaction counts equal `tx-golden.json` |
| **D5 First floor drive** | Open floor, user present, MANUAL mode, mechanisms disabled except drive, power clamp 0.3 then 0.6: stick directions; push test 12 in (Pinpoint within +/-0.5 in); stick takeover; acceleration caps measured | Peak acceleration within cap + 10% (0.328 g lift down) |
| **D6 Drive tuning** | Kinetic Drive Tuning for the Pedro 3 follower (INTEGRATE); localization: a 3 m square returns within 1 in and 2 deg [est]; a Pedro test path ends within 1 in [est]; fusion: with tags in view the fused pose agrees with a tape-measured pose within 1 in [est] | As listed |

### 11.2 After the first drive

| Gate | What must pass | Numbers |
|---|---|---|
| **S1 First still shots** | Nobody in the shot line; a HIVE or a measured mock-up; Shot session recording (INTEGRATE) with piece type in the note; shot video for the fit | 50 shots per piece recorded; `ShotFitCli` fit done; `measured.json` updated |
| **S2 Still-shot accuracy** | 3 ranges (about 1.5, 2.5, 3.5 m [est]) x 2 pieces x 20 shots | 80% or more scored at each range [est] |
| **S3 Moving shots enabled** | Only after S2; caps 0.5 m/s and 60 deg/s | 70% or more scored [est]; raise the caps in 0.25 m/s steps only while the logged hit rate holds (ARCH 9.4) |
| **A1 AUTO Mode 2** | Route 10 at reduced speed, then full speed, both alliances on the team's field | LEAVE and PARK in 10 of 10 runs; no G402 crossing |
| **A2 AUTO Mode 1** | After the Monte Carlo table (6.12) says Mode 1 wins | 10 runs with the partner preset; legal end every time |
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
| M5 Superstructure and TeleOp | Every 4.10 and 4.15 test; `ClearanceFuzzTest`; `TxBudgetTest` for every state; EH-loss and gate fault rows; a sim TeleOp match scores |
| M6 Mode 2 | `RouteLibraryTest`; `RouteSimTest`; `KineticToPedroTest`; `RouteHashTest`; `CommandAllocTest` recorded; `g01` golden log |
| M7 Mode 1 | Every 4.12 test; `g02` golden log; `WorkerBudgetTest`; the Monte Carlo table |
| M8 Views, Robot Check, booklet, beta hooks | `RobotCheckScriptTest`; booklet golden files; `RobotPoiTest`; `ShooterExitKinematicsTest`; `BetaGuardTest`; `BetaOpModeListTest`; `CompetitionParityTest`; `SimRegressionTest` on the PR set |
| M9 Bring-up | Gates D3 to D6, then S1 to A2; `QbHubBenchmark`; `PlantFitTest`; the first robot golden logs replay; KB results recorded |

## 13. Open items

1. The hub factor F, transaction costs, and the loop-period histogram are estimates until FL-01 to FL-03 run.
2. The wall top height: 295.8 mm (official field inventory) vs 290.5 mm (`notes-rules.md`, 11.437 in). FL-04 settles
   it; the wall sensors' clean ranges (253 and 280 mm) should be rechecked against the settled number and the top-rail
   face [VERIFY].
3. Every noise value in 6.3 and 6.4 is [est] until FieldLab and the team's ball measurements replace it.
4. The [est] acceptance numbers in 6.10 and 11.2 need the user's targets once real hit rates exist [VERIFY with the
   user].
5. Whether the StarterBot's pods, wheels, and free ports match what FL-05, FL-06, and FL-08 need [VERIFY on the
   StarterBot].
6. The Limelight 3A field of view and API fields used in FL-09 and the sim camera [VERIFY from Limelight's docs].
7. Whether Queen Bee's robot model file may be public (7.3) [VERIFY with the user].
8. (Answered.) No KB test runs on the StarterBot or in FieldLab; tier A tests may run on Queen Bee's own hub before the
   robot is built if the user allows it (`KINETIC-PLAN.md` 29, item 1).
9. Kinetic facts still to check in the pinned source (allocation of `KineticMechanismControl.update`, WPILOG metadata
   drawing, publish costs, role names) [VERIFY against INTEGRATION.md]. Releases and KB tiers are settled by the
   final files (`KINETIC-PLAN.md` 0.1).
10. The SDK 12.0 Expansion Hub timeout and the REV 2m blocking time (FL-01), and the Color V3 integration time for the
    S1 plant [VERIFY].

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
   `KineticMechanismControl.update` allocates [VERIFY against INTEGRATION.md]. So "whole `update()` allocates 0 bytes"
   (ARCH 18) becomes "Queen Bee code allocates 0 bytes; Kinetic calls are measured per call and held by a ratchet",
   with a generic bug report to Kinetic. (ARCH 18, 23 A5)
5. **`LoopTimer` time source.** `LoopTimer` takes an injected nanosecond source; its section times are diagnostic
   outputs excluded from replay parity; decisions such as `LOOP_OVERRUN` use only the logged loop period. (ARCH 5.1,
   15, 21)
6. **One match per JVM.** Because `QbTuning`, `Handoff`, and Kinetic's competition-mode flag are static, the sim runs
   matches in separate JVM forks, never parallel threads; `CompetitionParityTest` uses two forks. (ARCH 18, 19)
7. **Wall top and rail.** `FieldGeometry` should take the wall top from the official field inventory (295.8 mm, top
   rail z 266 to 296 mm, rail face 2.26 mm inside the glass) once FL-04 confirms it, replacing 11.437 in; the wall
   sensor model treats glass and rail separately. (ARCH 8.1, 19)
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
    pacing) with an exact golden file plus per-state ceilings. (ARCH 5.4, 18)
13. **Test tree additions** in ARCH 4: `budget/BudgetHarness`, `budget/OpCountTest`, `budget/WorkerBudgetTest`,
    `budget/LoopPeriodPredictionTest`, `replay/LogSlicer`, `sim/SimOpModeHost`, `sim/Scenarios`, `sim/PlantFitTest`,
    and the `Counters` hook in `core`.
14. **Logged `RobotState` snapshots** every 50 loops [est] so replay can start from a log slice (5.4). (ARCH 15)
15. **OpMode groups** "QB Match", "QB Pit", "QB Tuning", and "QB Beta" (ARCH 14.1 names only "QB Beta"). (ARCH 21)
