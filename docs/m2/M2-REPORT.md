# M2 report: FieldLab (integrated)

Status: **M2-desktop integrated and green, staged, not committed.** The four package diffs (SHARED phase A, FIELDLAB,
ANALYZE, SIM) are applied to the main working tree in that order with `git apply --3way --index`, with no conflicts.
The cross-package wiring, every handoff item, and SHARED phase B (runbook, READMEs, this report) are done. The main
session reviews and commits (section 8). M2-field (the shop sessions of [M2-PLAN.md](M2-PLAN.md) 1.2) is the team's
next step; `data/fieldlab.json` is still the empty file, byte-identical to before.

## 1. Results

| Check | Result |
|---|---|
| QueenBee `:TeamCode:assembleDebug :TeamCode:testDebugUnitTest` | passes: **680 tests, 0 failures, 1 skipped** (`QbConfigInvariantsTest.i14MassIsUnderTheCapAfterApproval`). The other M1 skip, `KineticManifestTest.fieldLabPinMatches`, now runs and passes. Also green with `-Pqb.timing=ci` (precheck). |
| FieldLab `:TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (separate Gradle root) | passes: **49 tests, 0 failures**; the APK builds |
| `tools/fieldlab` unit tests | **15 OK** (with `JAVA_HOME` at JDK 17; without it the 3 CLI tests skip) |
| `tools/qbdata` unit tests | **82 run, 81 OK, 1 failure that is not M2's**: `test_extract.SnapshotTest.test_the_snapshot_read_equals_the_committed_data` reads the live CAD layout, which other runs are editing (it fails the same way on main at 343be98). It goes green when the CAD settles and `data/` is re-extracted. |
| `tools/guards` unit tests | **41 OK** (4 new for FieldLab's Kinetic copy) |
| `check_public.py` | clean (exit 0) after the review fixes; the only warning is the existing pinned-Kinetic `KineticProject.java` line. Before them it failed on this row, which quoted that line's number (review B1) |
| `emit.py --check`, `pin.py --check` | match (9 generated files; QueenBee and FieldLab Kinetic copies and pins) |
| `sh tools/precheck` | every M2 step green (public guard, guard tests, FieldLab tool tests, emit, pin, QueenBee build and tests in `ci` timing, FieldLab build and tests); it exits 1 only on the `test_extract` CAD-snapshot failure above |
| Untouched | nothing under `QueenBee/**/com/kinetic`, `docs/design/`, `config/generated/`, or `data/` changed; the CAD was never imported or run |

The staged change against HEAD is 300 files, +77,808 / -101: `FieldLab/` 197 (127 of them the byte-equal Kinetic
copy), `shared/` 60, `QueenBee/` 22, `tools/` 12, `docs/m2/` 7, `.github/` 1, `.gitignore` 1.

QueenBee test count: 561 (M1 after its review fixes) + 87 in `shared/` + 3 `SharedPurityTest` + 3 `TxMixSyncTest` +
2 `ArchitectureTest` + 24 new SIM tests = 680.

## 2. Done-when gates ([M2-PLAN.md](M2-PLAN.md) 1.1)

| Gate | Tests | Result |
|---|---|---|
| FieldLab builds | FieldLab gradle | passes |
| `FieldLabOpModesTest` | 8/8 (7 + the new row-word test) | names `FL-xx ...` in group "FieldLab", every OpMode through `FieldLabGuard`, no team-code import, no `@KineticTunable`, the "FIELDLAB, NOT FOR MATCHES" screen; and no card retypes a row word that `CardFormat` owns |
| `FieldLabGuardTest` | 16/16 | the one-button rule, blocks and floor prompts, 3 s and 10 s countdowns, 0.6 clamp (0.4 for FL-09's turning) |
| AUTO-SPIN checks | `StillCheckTest` 6, `HeadingCheckTest` 6, `PinpointReadGuardTest` 3 | re-zero only after 1 s still; heading disagreement stops at zero power; NaN, infinite, and (0, 0, 0) reads rejected and counted; INIT shows Pinpoint status, firmware, and IMU |
| `fieldLabPinMatches` runs | `KineticManifestTest` 4/4, `FieldLabManifestTest` 2/2, `pin.py --check` | skips drop from 2 to 1 |
| `check_public.py` clean with the second Kinetic copy | guard + 4 tests | FieldLab's copy is number-checked only if it stops being byte-equal (then a warning) |
| Shared math | `StatsTest` 8, `DistributionTest` 6, `FieldLabJsonTest` 9, `FieldLabDataTest` 6, `CsvTableTest` 7, `FieldLabWriterTest` 7, `CardFormatTest` 5, `FullFixtureTest` 1 | pass |
| `BenchKernelsTest` (report only) | 7/7 | fixed checksums, index-only calls, 0 bytes per call K1 to K6; K7 about 109 KB and K7grid about 5.6 KB per call; writes `build/reports/bench-laptop.json` (laptop K7 call about 0.35 ms, grid build about 0.15 ms) |
| `TxMixSyncTest` | 3/3 | slots equal `QbTuning.Io`; paced reads equal `I2cSchedule` over 15,000 loops; IMU transactions match `ImuIOHardware` |
| `SharedPurityTest` + `ArchitectureTest.noSharedBenchInTeamMain` | 3/3, 21/21 | pass |
| `FieldLabAnalyzeTest`, `TagSolveTest` | 11/11, 7/7 | each card's numbers on fixtures; tags within 0.1 mm, mount yaw within 0.01 deg noise-free |
| Card-row contract (added at integration) | `FieldLabRowsTest` 7/7 | rows written the way the FieldLab cards write them (FL-01, 01 rev2m rule, 02, 03, 09, 15, 16) analyze to the right sections, with no "unknown row" warnings |
| `test_schema.py` (fieldlab) | `FieldLabSchemaTest` 13/13 | empty and full fixture pass; bad `by`, `@`, unknown section, p95 below p50, missing meta fail |
| `test_emit_fieldlab.py` | 5/5 | empty file leaves every generated file byte-identical; a rowFit fixture moves 3 keys and drops `UNMEASURED_COUNT` by 3; a key in both files fails |
| `test_hub_snapshot.py` | 10/10 | backup, pull-cards (now card files only), restore, check against a fake `adb` |
| `test_analyze_cli.py` | 5/5 | compiles `shared/fieldmath`, dry-run prints without writing |
| `IoCostTableTest` | 6/6 | empty file gives the middle case and "estimated costs"; filled, partial ("k of 8 kinds"), and the real file's flag |
| `TimingModesTest` (extended) | 9/9 | M1 CHARGED idle hash `0x27970149426874bf` repeats bit for bit; histogram draws within 2% at p50 and p95 |
| `LoopPeriodSamplerTest` | 5/5 | consistent fixture passes, doubled costs flagged "stale cost table", empty file "no histogram [est]" |
| `CpuBudgetTest` | 5/5 | F = 8 [est]; all rows ok in `strict` (closest: Pedro step p95 about 11 us in driveQuiet against 100 us); `build/reports/budget.md` |
| `LoopPeriodPredictionTest` | 4/4 | report only now (DRIVING_QUIET p50 15.0 ms, p95 19.8 ms from the middle case); hard and proven on fixtures |
| Goldens unchanged | `ReplayParityTest` 4, `DeterminismTest` 3, `GoldenPosesTest` 2 | `GoldenRuns` and now `SimSquareTest` pin the middle case, so nothing changes when `fieldlab.json` fills |
| Every M1 test green; precheck; untouched paths | section 1 | yes (precheck's one red step is the CAD snapshot test) |
| Runbook matches the built code; this report | docs | done (section 4) |

## 3. What works

- **`shared/fieldmath`** (plain Java, compiled into both QueenBee and FieldLab): stats, distributions, the
  `fieldlab.json` model with a deterministic writer that changes only one section's bytes, the card-file format
  (`CsvTable`, `CardFormat`), and the laptop analyzer (`analyze/`, one analyzer per card, `TagSolve` for the HIVE tags).
- **`shared/bench`**: CPU kernels K1 to K7 plus K7grid with pinned checksums, `BenchRunner`, and the FL-02 transaction
  mixes `TxMix` (allocation-free, kept equal to `QbTuning.Io` and `I2cSchedule` by `TxMixSyncTest`).
- **FieldLab app** (`FieldLab/`, separate Gradle root, same app id, its own `FieldLab` configuration): FL-00, 01, 02
  (Loop Histogram and First Two Seconds), 03, 09, 10, 15, 16; every OpMode behind `FieldLabGuard` with zero power on
  any stop, the Pinpoint and IMU status in INIT, `StillCheck`, `HeadingCheck`, and `PinpointReadGuard`.
- **Analysis path**: `tools/fieldlab/hub_snapshot.py` (backup, pull-cards, restore, check), `tools/fieldlab/analyze.py`
  (compiles and runs `FieldLabAnalyze`, validates with `schema.validate_fieldlab`, `--dry-run` first), and
  `emit.py` taking HIVE tag rows from `fieldlab.json` into `FieldConfig`.
- **Sim consumers**: `IoCostTable` reads measured costs when present (middle case otherwise), `SimTiming` CHARGED draws
  from measured histograms, the measured spike process and loop floor, `LoopPeriodSampler`, `CpuBudgetTest` with a
  per-kernel hub factor, and `LoopPeriodPredictionTest`. All of them fall back to M1's estimates on the empty file, and
  every golden stays pinned to the middle case.

## 4. Integration work (cross-package wiring and handoffs)

- **One row vocabulary.** The card-row words both sides depend on are now constants in `CardFormat` ("row vocabulary"):
  FL-01 sections, the not-a-sample marker, `absent`, the EH `ok` and `fail` notes, the context kinds (`chBaseline`,
  `chSideProbe`, `sideProbeCalls`, `bulkCHRef`, `isOverCurrentAfterBulk`); FL-02 `FIRST2S`; FL-03 `K7grid`; FL-09 parts
  and the no-tag id; FL-10 `poses`; FL-16's extra keys; and the optional header keys (`missing`, `skippedOps`, `end`,
  `pipeline`, `probeDpsPerPower`, `droppedRows`, `recordBytes`, `dropped`, `checksums`). FieldLab writes them,
  the analyzers read them, `FieldLabOpModesTest` fails on a retyped literal, and `FieldLabRowsTest` checks the round
  trip.
- **Writer and reader mismatches fixed** (each would have mis-stored or crashed on the first real card):
  - FL-01: the absent and stopped rows (`i = -1`) and failed calls (a note on a timed row) were counted as 0 ms
    samples; `sideThreadStallsCH` was written under `flag` (now `ehTimeout`); the EH `bulk` rows noted `ok` were taken
    as timeouts (now context; only `fail` rows time the timeout); the i2cFail note `exception <Type>` and the value
    `changed` were rejected (`Tx.REPORTED_CHANGED` added as a fourth reported value); an absent over-current row
    stored `false`; `rev2mNote` is now stored only when neither REV 2m register read was timed.
  - FL-02: `FIRST2S` vs `FIRST_TWO_S`; each run's first row (period 0) entered the histogram; the priority headers
    (`nice <n> java <p>`, `none`) did not parse.
  - FL-03: the K7grid row's ns covers `calls` builds (now divided); `bytes = -1` (no meter) gave negative bytes; the
    checksum verdict was not recorded (now the `checksums` header, and the analyzer warns on a mismatch).
  - FL-09: parts `c1`, `c2`, `c4` were rejected and `id = -1` rows counted as detections.
  - FL-16: `timeout` and `noCalibratingSeen` values crashed the number parse; step 7's answer counts and the
    `imuDriftDeg.<s>` key form were not read; context keys are now reported, not warned.
  - All cards: a `droppedRows` header (full hub buffer), an early `end`, and FL-15's `dropped` records now warn.
- **SIM handoff**: `SimSquareTest`'s square run pins `.costTable(IoCostTable.middleCase())`, so its "estimated costs"
  check holds after `fieldlab.json` fills.
- **FIELDLAB handoff**: `hub_snapshot.py pull-cards` copies only `FL-xx_<yyyymmdd>_<run>.csv` and lists anything else
  (such as FL-15's scratch file after a crash) as left on the hub.
- **FL-10 lowered-CELL poses**: `Fl10HiveTags.MAX_POSE` is 15: poses 13 to 15 face the lowered CELL from the other side,
  so `tagRowDown` can be solved (without them it keeps its `[MEASURE]` default; the schema and `emit.py` accept a
  partial rowFit).
- **Runbook** ([FIELDLAB-RUNBOOK.md](FIELDLAB-RUNBOOK.md)): FL-01's next step from the D-pad, FL-02 one run per mix,
  FL-03's checksum line, FL-09's part and pipeline pickers and the part d probe, FL-10's pipeline in INIT, the
  self-advancing pose, the 15 poses and the definition of "up" (lens height above the tile), FL-16 step 6, pull-cards'
  card-only copy and the Kinetic session copy, `JAVA_HOME` before `analyze.py`, and the new warnings. The OpMode names,
  prompts, and commands were checked against the built code.
- **READMEs**: `FieldLab/README.md` conventions brought up to date; `QueenBee/README.md` lists `shared/` and FieldLab
  and the `qb.bench` and M2 golden options.
- **CI and precheck**: the FieldLab build step and the guarded `tools/fieldlab` discover step are in both (FIELDLAB).

## 5. [est] and [VERIFY] left

[est] limits (all tunable once data exists):
- FL-01: second-day repeat 20%; over-current bit in bulk data when the read costs under a quarter of a bulk read;
  side-thread stall at twice the baseline.
- FL-02: spike threshold 8 ms; overrun 40 ms within 50 ms of a GC; the FL-15 ring of 4 s; FL-15 stall 20 ms.
- FL-03: spread 10%. FL-10: tape check 10 mm, the `TagSolve` outlier cutoff.
- SIM: the G4 mixture weights, a kind's p95 as the mean of its fine p95s, the 20% stale threshold, F = 8, and the lever
  savings. TxMix's QUIET and BUSY write splits (SHARED A4).

[VERIFY] at the first shop session:
- Hub and laptop kernel checksums equal (FL-03 says so on screen and in the file); the shared code runs on the hub's
  Android level; the FL-02 buffer (about 12.8 MB per mix: 200,000 rows of 7 longs and 2 references, allocated at START) fits the hub's heap.
- Spare ports free (EH motor 2, CH servos 2 and 3); bracket sensors on CH I2C buses 1 and 2; the `limelight` Ethernet
  entry connects; hub IMU orientation (logo UP, USB FORWARD); all four drive motors FORWARD turn in place; the team's
  AprilTag pipeline index (default 0); installing with the debug keystore over the team app works.
- Limelight camera axes (x right, y down, z forward), the tag-normal convention and angle order, FL-10's camera-space
  axes; the REV 2m register addresses; toybox `touch -d @<seconds>` on the hub; where Kinetic keeps on-hub recordings.
- `CpuBudgetTest` `strict` uses real nanoseconds: a heavily loaded laptop can push a row over (use `ci`).

## 6. Gaps and choices

- **Package choices** are recorded in the handoff files: SHARED A1 to A15 (K7 split into `K7` and `K7grid`, K5
  branching, call counts, write splits, REV 2m poll without the range read, two IMU ops per paced slot, distribution
  bins, the slow and mm bin rules, caller-supplied `AllocMeter`, the spread definition, checksums, card types, the
  writer's insertion rule, the extra tests, the architecture rule); FIELDLAB (FL-02 First Two Seconds writes to spare
  ports only, the FL-01 timing rules, FL-09 part d's probe and feed-forward, FL-16 synthetic values in steps 3 to 5 and
  CRC back on in step 7); ANALYZE (`StrictMath` and ordered collections, `TagSolve` keeps unobservable directions at
  their taped values, the partial rowFit); SIM ("k of 8 kinds", step 15 as one 0.2 ms row, step 12 only in whole
  compute, the step 3 row as an upper bound, shot and mechanism rows "not built").
- **Integration choices**: the row vocabulary lives in `CardFormat` (not `FieldLabKeys`, which stays the
  `fieldlab.json` names); `changed` is a fourth I2C-fail reported value (`schema.py` does not restrict it);
  `sideThreadStallsCH` moved to the `ehTimeout` section; context rows are printed, never stored; FL-10 has 15 poses.
- **Gap: `pinpointFacts.turnDuringZeroDegPerDeg`.** FL-16 step 6 records `handRateTicksPerS`, `zeroMs`,
  `headingAtStillDeg`, and `driftDegPerS`, but turning a pod rate in ticks into degrees of robot turn needs a pod
  geometry definition the plan does not give. The analyzer prints the step 6 facts and leaves the key empty; M3
  (LOCALIZATION.md 6.6) defines it or reads the printed facts.
- **Gap: the `test_extract` CAD snapshot test** stays red until the CAD runs finish (not M2's).
- **Not built in M2** (as planned, [M2-PLAN.md](M2-PLAN.md) 7): the hub-side `QbHubBenchmark` (M9), a shot or mechanism
  budget (M4 and M5), and anything that reads `limelight`, `sdStall`, or `pinpointFacts` in robot code (M3).

## 7. Open user decisions

M2 runs on the README.md 6 and ARCHITECTURE.md 24 defaults ([M2-PLAN.md](M2-PLAN.md) 10); any of them can change:
- **A10**: FieldLab only between events on the StarterBot hub, never on or the day before an event; the team app is
  reinstalled and Robot Check run after every session.
- **FieldLab configuration and install path** [VERIFY with the user]: its own `FieldLab` configuration (the team's is
  never edited); the same application id, installed over the team app with the debug keystore, with backup and restore
  around it. A separate application id would be safer but needs a second app on the hub.
- **FL-16** runs (yes, under A10); **A14** non-blocking REV 2m poll unless FL-01 shows blocking; **A4** no turret Y
  signal until FieldLab shows the slow case; **K2** no Kinetic tests on the StarterBot; **R-SPIN-1** hold on a
  heading disagreement; **L2** zero only after a still second.
- **New at integration**: the 3 lowered-CELL poses for FL-10 (or accept `tagRowDown` staying at its `[MEASURE]`
  default), and how `turnDuringZeroDegPerDeg` is defined from FL-16 step 6 (section 6).
- DEC-12, the partner presets, FLOWER pull and lob, and shovel v2 are not touched by M2.

## 8. Commits (for the main session)

Everything is staged in the main tree. The worktrees under `.worktrees/m2-*` are left in place. Suggested grouping
([M2-PLAN.md](M2-PLAN.md) 12), with the integration edits folded into the package they touch:

1. `ADD: Shared field math, bench kernels, and the FieldLab data model` (`shared/` except `analyze/`, `build.gradle`,
   `SharedPurityTest`, `TxMixSyncTest`, `ArchitectureTest`)
2. `ADD: FieldLab app for StarterBot hub and field tests` (`FieldLab/`, `pin.py`, `check_public.py` and its tests,
   CI, precheck, `.gitignore`)
3. `ADD: FieldLab analysis, schema, and tag row import` (`shared/fieldmath/.../analyze/` and its tests and fixtures,
   `tools/fieldlab/`, `schema.py`, `emit.py` and their tests)
4. `ADD: Measured cost table, loop-period check, and CPU budget test` (the SIM and budget test code and fixtures,
   `SimSquareTest`)
5. `DOCS: M2 plan, FieldLab runbook, and report` (`docs/m2/`, `QueenBee/README.md`)

## 9. Review fixes

Two adversarial reviews ([review-spec.md](review-spec.md), [review-rules.md](review-rules.md)) found 1 blocker, 10
distinct majors (two overlap: FL-09 part d on a failed IMU read), and 20 minors. Every blocker and major is fixed; the
cheap minors are fixed; the rest are listed under "Left open". Sections 1 and 2 give the counts before these fixes.

### Results after the fixes

| Check | Result |
|---|---|
| QueenBee `:TeamCode:assembleDebug :TeamCode:testDebugUnitTest` | passes: **686 tests, 0 failures, 1 skipped** (`i14MassIsUnderTheCapAfterApproval`); also green with `-Pqb.timing=ci` |
| FieldLab `:TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (`--rerun-tasks`) | passes: **60 tests, 0 failures**; the APK builds without Kinetic's four hardware OpModes and without `analyze/` |
| `tools/fieldlab` (JDK 17), `tools/guards` | **16 OK**, **41 OK** |
| `tools/qbdata` | 82 run, 1 failure: the known `test_extract` live-CAD snapshot test, not M2's |
| `emit.py --check`, `pin.py --check` | match (9 generated files; both Kinetic copies, FieldLab 127 files) |
| `check_public.py` | exit 0 on the staged tree; the only warning is the existing pinned-Kinetic `KineticProject.java` line |
| Untouched | `data/`, `docs/design/`, `config/generated/`, both `com/kinetic` copies |

### What was fixed

| Finding | Fix |
|---|---|
| B1 (both) public guard red on this report | section 1's guard row no longer quotes the pinned-Kinetic number |
| Spec M1 loop-period check compared unlike loops | `SimTiming.overheadMs` adds a fixed per-loop overhead (no random draw, so every other run repeats bit for bit); `LoopPeriodSampler` charges FL-02's own loop body as `IoCostTable.loopOverheadMs()` = the EMPTY p50 of the same variant as the QUIET histogram (floor T as the fallback), and the report names it. `Fl02Analyzer` now takes `floorMs` and the spikes from one variant, competition first (the variant `IoCostTable` compares in). New independent test: a hand-built hub table (QUIET written from the mix's own ops plus a 5 ms loop body) passes within 5%, and the same table without the loop body is flagged stale. SIM fixtures regenerated (`-PupdateGolden=fieldlab`) |
| Spec M2 prediction gate never hard without a bracket sensor | `LoopPeriodPredictionTest` is hard once every kind the golden cases use has at least one measured fine cost; unmeasured members stay at the middle case and are named; FL-01 data with a used kind that has no measured cost fails loudly. New tests: the measured fixture without `i2cColorV3` is hard; the partial fixture fails with "cannot turn hard" |
| Spec M3 FL-09 part d measured the field of view | new pure `TurnSweep`: the sweep is 15 deg each side [est] (inside the design's camera model, about 27 deg each side). FL-09 rows gain `measuredDps` and `offDeg` (CardFormat, analyzer, fixture); the header gains `inViewDeg` (20 deg [est]) and `ratesNotReached`. `Fl09Analyzer` files each read under the nominal rate its measured rate is within 10% [est] of, leaves out reads between rates and outside the view, and warns when a nominal rate was never reached. `TurnSweepTest`, `FieldLabRowsTest.fl09PartDIsFiledByTheRateReachedAndOnlyInView` |
| Spec M4 / rules M2 FL-09 kept turning on a failed IMU read | once moving, `sense()` halts on a non-finite IMU heading or rate; `HeadingCheck.updateWhileMoving` trips when either heading is unreadable; `TurnSweep` returns NaN (zero power through the clamp) on any non-finite input; the probe rejects a non-finite gain. Tests in `HeadingCheckTest` and `TurnSweepTest` |
| Spec M5 / rules M5 card files written past the SDK's stop limit | `FieldLabOpMode.init()` sets `msStuckDetectStop` to 15 s (`STOP_LIMIT_MS`; deviation below). FL-03: `BenchRunner.run(..., Cancel)` checks between runs and during the warm-up, the bench thread writes the partial file itself, and `stop()` joins for at most 500 ms (`BenchKernelsTest.aCancelledRunEndsBetweenRunsWithTheRunsSoFar`) |
| Rules M1 stop keys on gamepad 1 only | `FieldLabGuard.buttons(gamepad1, gamepad2)` merges both pads (X, B, BACK, and any undeclared button stop from either); runbook says so; `theStopKeysWorkOnGamepadTwo` |
| Rules M3 no floor stall stop | `FieldLabGuard.mustStop(now, power, speed, minSpeed)`: power at least 0.3 for 0.75 s with the measured speed under the floor, or unreadable, stops at zero power (Phase C's numbers); FL-09 part d feeds it the clamped power and the IMU rate (floor 5 deg/s [est]). Two guard tests |
| Rules M4 FL-01 side probe outlived the card | `Step.close()`; `EhTimeoutStep.close()` clears `probing` and joins for 200 ms (header `sideProbeStillAlive` if it did not end), called from `onGuardStop`, a new `onStop` (which also keeps a partly measured step's file), and the normal end of phase 3 |
| Rules M6 Kinetic OpModes in the FieldLab APK | `FieldLab/TeamCode/build.gradle` excludes `KineticCompetitionMode`, `KineticDeviceTester`, `KineticDriveTuning`, `KineticMechanismTuning` from every Java compile (the copy is untouched; `pin.py --check` matches). `FieldLabOpModesTest.onlyFieldLabCardsAreOpModes` scans every `@TeleOp`/`@Autonomous` in FieldLab's sources and checks the compiled classes leave the four out |
| Spec m1 clean run brought back M1's spikes | `ratePerLoop` 0 counts as measured (tested in the hand-built table) |
| Spec m2 / rules m3 read guard and still check | `PinpointReadGuard` rejects a not-READY read (`accept(x, y, h, ready)`, counted); FL-09 reads the status; `countsUsable` lets a read rejected only for (0, 0, 0) feed `StillCheck` (FL-09, FL-16, which also needs READY), so a just-zeroed card never waits forever; FL-09 treats (0, 0, 0) as a fault only after a non-zero read; the INIT line has its own read guard, so card counts start at START |
| Spec m4 FL-16 drift on the bad zero, unwrapped | after step 6's three trials the card recalibrates once still (phases 7 and 8) before step 7; step 6 and step 8 heading differences are wrapped |
| Spec m5 FL-01 moved the wheels as a Read card | FL-01 is Stand-back (3 s countdown); runbook updated |
| Spec m6 self-made sampler fixture | the hand-built table above is the independent expectation |
| Rules m1 guard header | `KINETIC-GAP G42: remove when a pin carries a public KineticTestGuard` plus the signature deviation |
| Rules m2 press toggles | FL-02 variant: left laptop, right competition; FL-10 HIVE: left red, right blue |
| Rules m4 FL-16 offsets | the Pinpoint's own offsets are read before step 5 and written back in `finish()` (header `offsetsRestored`) |
| Rules m5 no fsync | `CardFile` flushes and fsyncs every write and save |
| Rules m6 blocking FL-01 loops | the EH-timeout baseline and the Flags step run in `SLICE_NS` slices |
| Rules m7 NPE as a timing | an absent `flMotorEhSpare` writes the absent row |
| Rules m9 buffer size | section 5 now says about 12.8 MB |
| Rules m10 thread hygiene | FL-02 stops the Limelight after the poller joins; FL-03 publishes its lines through an `AtomicReferenceArray` and stops within one run |
| Rules m11 (part) | the runbook test needs every exact OpMode name; the moving-cards test checks `Kind.STAND_BACK` and `guard.mustStop(` |
| Rules m12 (part) | `ArchitectureTest` bans `shared.fieldmath.analyze` and `FieldLabWriter` in team main code, like `shared.bench`; FieldLab's compile leaves `analyze/` out |
| Rules m13 restore without pull | `hub_snapshot.py restore` refuses while a hub card file is missing (by name and size) from `--cards` (default `<from>/../cards`), unless `--discard-cards`; tests updated |
| Rules m14 git timeout | the build-stamp task reads git's output on its own thread, so the 15 s timeout can fire |

### Deviations from the design (recorded here, as the reviews asked)

- **`stop()` may block in FieldLab** (ARCHITECTURE.md 11.1 says `stop()` never joins or fsyncs): FieldLab is a
  measuring app, not match code, so `FieldLabOpMode` raises `msStuckDetectStop` to 15 s and keeps every join short.
  Queen Bee's own OpModes keep the non-blocking rule. [VERIFY at the first session] how long FL-02's 200,000-row write
  takes on the hub.
- **`HeadingCheck` is not AUTO-SPIN patch 04's rule**: it trips on one loop over 10 deg and has no IMU-fault rule that
  turns the check off; both fail toward a stop. M3 must take patch 04's rule (3 loops, IMU-fault handling), not this
  class.
- **`FieldLabGuard` does not have the proposed `KineticTestGuard` signature** (`confirmed(g1, g2)`,
  `mustStop(g1, g2, power, speed)`): the pads are merged before `update`, and `mustStop` takes the time, the power,
  the speed, and the card's speed floor. The M8 swap to `BetaPrompts` maps them one to one.
- **`floorMs` is the competition EMPTY p50 when FL-02 ran it** (M2-PLAN.md 3.3 said the laptop one): the floor, the
  spikes, and the QUIET histogram must come from one variant, and the match loop runs in competition mode.
- **FL-09 rows have two more columns** (`measuredDps`, `offDeg`) than M2-PLAN.md 3.4 lists; no card file exists yet,
  so nothing old is lost.

### Left open

- Rules m8: FL-02's recorder still reads the GC counters every loop (two Strings per loop); the instrument's own
  garbage is not measured. Same in every mix, so the comparisons hold; fix when the recorder is next touched.
- Rules m11 (rest): no fake-hardware lifecycle test of `FieldLabOpMode` (guard stop, `stop()`, file writes, thread
  shutdown), no source scan that every power write goes through `guard.clamp`, no threaded `SdWriterCopy` test, no INIT
  screen test, and `returnDefaultValues = true` stays. The stop paths that failed review are now pure logic with tests
  (`TurnSweep`, `HeadingCheck.updateWhileMoving`, `FieldLabGuard.mustStop`, `BenchRunner` cancel), but the card wiring
  is checked only by reading.
- Rules m12 (rest): the QueenBee APK still compiles `analyze/` (its tests use it from the main source set); the
  architecture rule fences it instead.
- New [est] values: the 15 deg sweep, the 20 deg in-view limit, the 10% rate band, the 5 deg/s stall floor, the 15 s
  stop limit, and the 200 ms probe join.
- Spec m7: not a code item. Commit messages and any tag say **M2-desktop**; the `v0.2-m2` tag waits for the field
  sessions and a filled `data/fieldlab.json`.
