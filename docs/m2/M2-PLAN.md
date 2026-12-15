# M2 plan: FieldLab (the hub, field, and sensor measurements)

Status: PLAN, 2026-12-14. Written from `docs/design/` (ARCHITECTURE.md 3, 5.5, 5.7, 7.2, 17, 18, 19.1, 22, 24;
TEST-PLAN.md 3.2, 3.3, 3.8, 4.20, 6.2, 8, 12, 13; CONFIG-GEN.md 5.7, 6.5; LOCALIZATION.md 8.1 to 8.3 and 18; README.md
4 to 6), `docs/m0/` and `docs/m1/` (M0 and M1 are committed and pushed, `1a8d823..343be98`), the code in the main
working tree at `343be98` (556 tests, 0 failures, 2 skipped), the Kinetic pin `7128e3c`, Kinetic's final answers
(`REQUESTS.md` K8), and the StarterBot repo (read only, for its device names and ports). Nothing in this plan is built
yet. Design gaps and the choices made are in section 9 (cited as G1, G2, and so on); open decisions run on the README
defaults listed in section 10. The team's procedure is [FIELDLAB-RUNBOOK.md](FIELDLAB-RUNBOOK.md).

**M2 (ARCHITECTURE.md 22):** the FieldLab app (benchmarks and field tests that run on the StarterBot's hub), its unit
tests, the `data/fieldlab.json` writer and schema, `CpuBudgetTest` with the measured hub factor, `SimTiming`'s CHARGED
mode on the measured cost table, and `LoopPeriodSampler` on the measured loop-period histogram.

**The field runs come later, at the shop.** So M2 closes in two steps:
- **M2-desktop (this plan's gates, section 1.1):** everything is built and every consumer works with the current
  **empty** `data/fieldlab.json`: each one falls back to its [est] default and says so in its output ("estimated
  costs", "F = 8 [est]", "no histogram [est]"). Each consumer is also proven on a synthetic, filled fixture file, so
  the measured path is tested before any real number exists.
- **M2-field (section 1.2):** the team runs the runbook on its full field with the StarterBot; `FieldLabAnalyze` writes
  the sections into `data/fieldlab.json`; the hard checks that wait for data turn on by themselves.

**Why it matters for the 4-week build.** M2 is in the "as far as time allows" tier (ARCHITECTURE.md 22), but its
numbers decide whether the ARCHITECTURE.md 5.7 levers are required (risk A1), whether the front REV 2m blocks (A14),
and what the sim charges. None of its files is bring-up-critical robot code: it adds a separate app, shared pure-Java
folders, test code, and Python tools. It touches no file under `QueenBee/TeamCode/src/main/java/org/**` except
`TeamCode/build.gradle` (source folders). It can run beside M3 and M5 work (section 2 lists the shared files to
watch).

**No shovel work.** FieldLab is robot-agnostic and the StarterBot has no shovel; no `[VERIFY SHOVEL-v2]` number
appears in M2.

## 1. Done when

### 1.1 M2-desktop (all of these pass)

ARCHITECTURE.md 22 M2 row, TEST-PLAN.md 12 M2 row and 8.5, README.md 4. Package names are in section 8.

| Gate | Where it runs | Package |
|---|---|---|
| **FieldLab builds**: `FieldLab\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (a separate Gradle root, section 4) | FieldLab build | FIELDLAB |
| **`FieldLabOpModesTest`**: every OpMode is named `FL-xx ...` in group "FieldLab"; every one goes through `FieldLabGuard`; none imports `org.firstinspires.ftc.teamcode`; no `@KineticTunable` and no tunables save anywhere; every screen shows "FIELDLAB, NOT FOR MATCHES" (TEST-PLAN.md 8.5) | FieldLab tests | FIELDLAB |
| **`FieldLabGuardTest`**: the one button rule (A confirms; X, B, and BACK always stop; any other button stops unless the card declares it), the blocks and floor prompts, the 3 s Stand-back and 10 s Walk-up countdowns, the 0.6 power clamp (0.4 for FL-09's turning part unless the card names another) | FieldLab tests | FIELDLAB |
| **AUTO-SPIN checks in FieldLab** (`StillCheckTest`, `HeadingCheckTest`, `PinpointReadGuardTest`): a Pinpoint re-zero only after 1 s still; a heading disagreement between the Pinpoint and the hub IMU over the limit stops all motors at zero power; a NaN, infinite, or exactly (0, 0, 0) Pinpoint read is rejected and counted; the INIT screen shows Pinpoint status, firmware, and IMU status | FieldLab tests | FIELDLAB |
| **`KineticManifestTest.fieldLabPinMatches` runs** (no longer skipped: the skip count drops from 2 to 1); `python tools/kinetic/pin.py --check` also checks FieldLab's copy digest; `FieldLabManifestTest` in FieldLab checks its own copy against `FieldLab/kinetic.pin` | both builds, precheck | FIELDLAB |
| **`check_public.py` stays clean** with the second Kinetic copy: the only warning is still the one existing pinned-Kinetic line (`KineticProject.java`, a Kinetic upstream item) (FieldLab's copy is skipped for numbers while it is byte-equal to QueenBee's, G13) | precheck | FIELDLAB |
| **`StatsTest`, `DistributionTest`, `FieldLabJsonTest`, `FieldLabDataTest`, `CsvTableTest`**: percentiles and histograms on known data; JSON round trip byte for byte; deterministic output; the precision rules of G17; the empty file gives `isEmpty()` and no section | `testDebugUnitTest` | SHARED |
| **`BenchKernelsTest`** (report only): K1 to K7 run, each kernel's checksum is fixed (so hub and laptop run the same work), each call allocates 0 bytes after setup (K7 reports its bytes); writes `build/reports/bench-laptop.json` | `testDebugUnitTest` | SHARED |
| **`TxMixSyncTest`**: the FL-02 mixes' paced slots equal `QbTuning.Io` (front, battery, IMU periods and slots) | `testDebugUnitTest` | SHARED |
| **`SharedPurityTest`** and the new `ArchitectureTest` rule: `shared/**/main` imports only `java.*`, `org.firstinspires.ftc.shared.*`, and (in `bench/PathfinderKernel` only) `com.kinetic.auto.*`; no team main-code class imports `org.firstinspires.ftc.shared.bench` | `testDebugUnitTest` | SHARED |
| **`FieldLabAnalyzeTest`**: each card's analysis on a synthetic CSV fixture gives known numbers (percentiles, spikes, the floor, kernel ns, latency splits, SD stalls, Pinpoint facts); **`TagSolveTest`**: the tag least-squares solve on synthetic views with known tags and a known mount recovers every tag within 0.1 mm and the mount yaw within 0.01 deg; the row fit returns the known rows | `testDebugUnitTest` | ANALYZE |
| **`test_schema.py` (fieldlab)**: the empty file passes; a full fixture passes; a bad `by` (not 2 or 3 capital initials), an `@`, an unknown section, a distribution with p95 below p50, or a missing `meta` fails | Python tests | ANALYZE |
| **`test_emit_fieldlab.py`**: with the empty `fieldlab.json` every generated file is byte-identical (so `emit.py --check` needs no regeneration); with a fixture `hiveTags.rowFit`, `FieldConfig` takes the measured `hive.tagRowUp`, `hive.tagRowDown`, and `tag.offsetAlong`, `UNMEASURED_COUNT` drops by 3, and a key measured in both files is an error | Python tests | ANALYZE |
| **`test_hub_snapshot.py`**: backup, restore, and check command lists and the snapshot comparison against a fake `adb` (no hub needed) | Python tests | ANALYZE |
| **`test_analyze_cli.py`** (skipped when no JDK 17 is found): `tools/fieldlab/analyze.py` compiles `shared/fieldmath` with `javac`, runs one card on a fixture folder in `--dry-run`, and prints the section without writing | Python tests | ANALYZE |
| **`IoCostTableTest`**: the empty file gives the ARCHITECTURE.md 5.7 middle case and "estimated costs"; a filled fixture gives the measured cost per kind; a partial fixture gives "partly measured (k of 8 kinds)"; the real file's state and the table's flag agree | `testDebugUnitTest` | SIM |
| **`TimingModesTest`** (extended): the estimate path repeats the M1 loop starts bit for bit (a stored hash of the M1 CHARGED idle run); the measured path repeats per seed; draws follow the fixture histogram within 2% at p50 and p95 over 20,000 draws | `testDebugUnitTest` | SIM |
| **`LoopPeriodSamplerTest`**: the sampler charges FL-02's QUIET mix through `SimTiming` and compares p50 and p95 with the histogram; a self-consistent fixture passes; a fixture whose costs are doubled is flagged "stale cost table"; with the real empty file it reports "no histogram [est]" and passes; with a real histogram it is hard | `testDebugUnitTest` | SIM |
| **`CpuBudgetTest`**: `BudgetHarness` (2,000 warm-up and 10,000 timed loops per scenario, real nanoseconds) on the M1 scenarios; limits = TEST-PLAN.md 3.3 hub budgets / F; F = 8 [est] with the empty file; with a fixture's `cpuFactor.hubNsPerCall`, F per kernel = hub ns / laptop ns timed in the same run; `qb.timing` = `strict`, `ci` (3x), or `report`; writes `build/reports/budget.md` naming F's source | `testDebugUnitTest` | SIM |
| **`LoopPeriodPredictionTest`** (TEST-PLAN.md 3.8): predicted p50 and p95 per `tx-golden.json` case from the cost table; report only while costs are estimated, hard (p50 20 ms or less, p95 28 ms or less) on a measured table; proven hard on a fixture | `testDebugUnitTest` | SIM |
| **Goldens unchanged**: `GoldenRuns` pins the middle case (G12), so `ReplayParityTest`, `DeterminismTest`, and `g00-m1-square.wpilog` do not change, now or when `fieldlab.json` fills | `testDebugUnitTest` | SIM |
| Every M1 test still green; skips drop to 1 (`QbConfigInvariantsTest`'s I14 mass); `sh tools/precheck` green (it now also builds and tests FieldLab); `emit.py --check`; `pin.py --check`; nothing under `QueenBee/**/com/kinetic`, `docs/design/`, or `config/generated/` changed; `data/fieldlab.json` byte-identical | precheck | SHARED phase B |
| `docs/m2/FIELDLAB-RUNBOOK.md` matches the built OpMode names, CSV files, and commands; `docs/m2/M2-REPORT.md` written | doc | SHARED phase B |

### 1.2 M2-field (at the shop, by the runbook)

| Gate | Fills | Turns on |
|---|---|---|
| FL-01 run on two days, p50 within 20% [est] | `txCostsMs` | `IoCostTable` measured; `LoopPeriodPredictionTest` hard; the A14 answer (REV 2m blocking); the lever choice of ARCHITECTURE.md 5.7 |
| FL-02 (QUIET, BUSY, EMPTY; laptop and competition mode) | `loopPeriodMs` | `LoopPeriodSamplerTest` hard; the measured spike process and loop floor in CHARGED |
| FL-03, spread under 10% [est] | `cpuFactor` | `CpuBudgetTest` with the measured F per kernel |
| FL-09 | `limelight` | the sim camera latency; `STALE` and `TURNING_TOO_FAST` defaults for M3 |
| FL-10, each tag within 10 mm [est] of the tape check | `hiveTags` | `TagMap` rows through `emit.py` (`FieldConfig`), the per-tag table for M3 |
| FL-15 | `sdStall` | the log ring size (ARCHITECTURE.md 15) |
| FL-16 | `pinpointFacts` | LOCALIZATION.md 6.6 [VERIFY] items for M3 |
| FL-04 (no app; `docs/FIELD-MEASURE.md`) | `data/field.json` | fewer `[MEASURE]` keys |

The M2 release tag waits for the field step; tags are made by the team (ARCHITECTURE.md 22).

## 2. Start state, order of work, and ownership

**Start state.** `main` at `343be98`, clean. M1 is committed and pushed.

```
SHARED phase A (serial)  ->  FIELDLAB  \
                             ANALYZE    >  (parallel, disjoint files)  ->  SHARED phase B (serial, final gates)
                             SIM       /
```

1. **SHARED phase A** (section 3): the contracts the other three need: `shared/fieldmath` (stats, distributions, the
   `fieldlab.json` model, reader and writer, the CSV format of every card, the key names), `shared/bench` (kernels K1
   to K7, the FL-02 mixes, the bench runner), and the source-folder wiring in `QueenBee/TeamCode/build.gradle`. Ends
   green. The main session commits it.
2. **FIELDLAB**, **ANALYZE**, and **SIM** start from that commit, each in its own git worktree inside `code/`
   (`code/.worktrees/m2-fieldlab`, `m2-analyze`, `m2-sim`; copy `QueenBee/local.properties` into each, and into
   `FieldLab/` for FIELDLAB). Workers never commit; the main session merges each diff. The file sets are disjoint
   (section 8).
3. **SHARED phase B** runs after the three merges: the full suite, precheck (now with FieldLab), the runbook check
   against the built names, and `docs/m2/M2-REPORT.md`.

**Shared files to watch with other milestones.** `sim/MatchRunner.java`, `sim/SimWorld.java`, `sim/SimTiming.java`,
and `sim/GoldenRuns.java` (SIM) are also likely M3 and M5 files; `arch/ArchitectureTest.java` (SHARED) is edited by
every milestone. Merge M2 before or after another milestone's sim work, not across it.

## 3. SHARED: the contracts (phase A serial, first)

Folders (ARCHITECTURE.md 3): `code/shared/fieldmath/src/{main,test}/java/org/firstinspires/ftc/shared/fieldmath/` and
`code/shared/bench/src/{main,test}/java/org/firstinspires/ftc/shared/bench/`, plus
`code/shared/fieldmath/src/test/resources/fieldlab/` for the shared fixtures. Plain Java 8 language level, no Android,
no FTC SDK. `QueenBee/TeamCode/build.gradle` adds both `main` folders to `main.java.srcDirs`, both `test` folders to
`test.java.srcDirs`, and the test resources to `test.resources.srcDirs`, so `:TeamCode:testDebugUnitTest` runs the
shared tests. (The bench kernels are in the Queen Bee APK on purpose: `QbHubBenchmark`, M9, times them on Queen Bee's
hub.)

### 3.1 `shared/fieldmath` (owned by SHARED; `analyze/` is ANALYZE's)

| Class | What it is |
|---|---|
| `Stats` | Exact nearest-rank percentiles on a sorted copy, mean, standard deviation, median, a least-squares line, and a first-order (exponential) fit; allocation only in setup |
| `Distribution` | The record every timing value uses: `n`, `p50`, `p95`, `p99`, `max`, `mean`, `binWidth`, `bins` (counts in fixed bins from 0, the last bin also holds every longer sample). `fromSamples(double[], binWidth, binCount)`, `sample(u)` (inverse CDF over the bins, uniform inside a bin, for the sim), `isValid()` |
| `FieldLabKeys` | Every section and key name of section 3.3 as `String` constants, and the bin rules (cost kinds: 0.1 ms bins, 200 bins; loop periods: 1 ms bins, 200 bins, as `LoopTimer`) |
| `FieldLabJson` | A minimal JSON value model (ordered map, list, number as `BigDecimal`, string, boolean, null), a parser, and a deterministic writer (2-space indent, keys in insertion order, `\n` endings). `ms(double)` rounds to 3 significant digits, `mm(double)` to a whole mm, `ratio(double)` to 3 significant digits (G17) |
| `FieldLabData` | The typed read view: `find()` (walks up from the working folder to `data/fieldlab.json`), `load(File)`, `parse(String)`, `isEmpty()`, `section(name)` (null if absent), `Section.meta()`, `Section.dist(key)`, `Section.number(key)` (NaN if absent), `Section.text(key)`, `Section.child(key)`, and `source()` (for example "FieldLab FL-01 2027-01-03") |
| `FieldLabWriter` | Replaces one section of a `fieldlab.json` text and keeps every other byte; `values` stays an object; prints the per-key change against the old section (the two-day repeat check of FL-01) |
| `CsvTable` | The card file format: `# key=value` header lines, one column header line, comma rows. A preallocated writer for the hub (cards buffer samples in primitive arrays and write after the timed part, so writing never lands inside a measurement) and a reader for the laptop |
| `CardFormat` | Per card: the file name pattern `FL-xx_<yyyymmdd>_<run>.csv`, the required header keys (`card`, `method`, `fieldlab`, `sdk`, `hub`, `run`, `start`, `mode`), and the column list of section 3.4 |

### 3.2 `shared/bench`

| Class | What it is |
|---|---|
| `Kernel` | `id()`, `setup()` (allocates everything once), `long call(int i)` (returns a checksum so the JIT cannot drop the work), `callsPerRun()`, `warmupCalls()`, `expectedChecksum()` |
| `K1Rk4Flight` | 500 RK4 steps of a ball with drag and Magnus (synthetic ball constants, not team measurements) |
| `K2Filter3` | One 3-state filter predict and update |
| `K3SurfaceLookup` | A golden-section search of 20 bilinear lookups on a synthetic 69 x 3 x 131 surface (TEST-PLAN.md 8.4 FL-03) |
| `K4MedianSlew` | A median of 5 plus a slew limit |
| `K5PlannerSearch` | A worst-case search (432 sequences, 600 nodes) on a synthetic task table |
| `K6SurfaceBuild` | A 1,000-cell synthetic surface build with RK4 and secant solves |
| `PathfinderKernel` (K7) | `com.kinetic.auto.KineticPathfinder` on a field-size grid with synthetic rectangle keep-outs and one partner circle (no field dimensions: the grid is a round 3.6 m square and the keep-outs are synthetic); reports grid build time, call time, and bytes per call separately |
| `BenchRunner` | Times a kernel: warm-up calls, then `runs` runs of `callsPerRun` calls, ns per call per run. The one `System.nanoTime` user in `shared/` |
| `TxMix`, `MixOp` | FL-02's synthetic loops (TEST-PLAN.md 8.4): **EMPTY** (no hardware call), **QUIET** (CH and EH bulk, Pinpoint, the paced I2C slots of ARCHITECTURE.md 5.5: front poll mod 3, battery mod 10 slot 1, IMU mod 25 slot 2, and 6 writes), **BUSY** (QUIET plus the Color V3 every loop and 10 writes; the Limelight poller and the worker run beside it). `int ops(long loop, MixOp[] out)` is allocation-free. The same mix drives the hub (FIELDLAB) and the sim check (SIM) |

Call counts (G3): each kernel's `callsPerRun` is sized so one run takes about 100 ms on the laptop [est]; the hub
uses the same counts (20 runs after the warm-up). `BenchKernelsTest` runs 3 runs by default and 20 with
`-Pqb.bench=full`.

### 3.3 `data/fieldlab.json` schema (G1)

The file keeps its current top level, `{"schema": 1, "note": ..., "values": {...}}` (CONFIG-GEN.md 6.5, `schema.py`'s
`_schema1`), and **stays byte-identical in M2** (so no generated file changes). Sections go under `values`, named as
TEST-PLAN.md 8.3. Each section has a `meta` object: `date` (ISO), `by` (2 or 3 capital initials, never a name or an
address), `field` (a short label such as `shop`), `method` (`FL-xx/N`), `sdk`, `hub` (firmware), `fieldlab` (the
FieldLab build's commit), `samples`, and `raw` (a list of `{file, sha256}`; the CSV files themselves stay outside the
repo, G14). Every timing value is a `Distribution` (3.1).

| Section | Keys (M2 cards) |
|---|---|
| `txCostsMs` | `bulkCH`, `bulkEH`, `i2cPinpoint`, `i2cImu`, `i2cColorV3`, `i2cRev2mStatus`, `i2cRev2mRange`, `writeMotorCH`, `writeMotorEH`, `writeServo`, `writeCrServo`, `modeChange`, `batteryRead`, `currentRead`; `rev2mGetDistance` {`back2back`, `gap20`, `gap33`, `gap50`}; `ehTimeout` {`bulk`, `setPower`, `reconnect`, `sideThreadStallsCH` (boolean)}; `i2cFail` {`pinpoint`, `colorV3`, `rev2m`, each with `reported`: `exception`, `zeros`, or `stale`}; `overCurrentBitInBulk` (boolean, J1) |
| `loopPeriodMs` | `empty`, `quiet`, `busy` (each per variant `laptop` and `competition`), `floorMs` (EMPTY p50), `spikes` {`thresholdMs`, `ratePerLoop`, `sizeMs`}, `gc` {`pauseMs`, `overrunsNearGc`}, `worker` {`planMs`, `pathfinderMs`}, `threads` {`mainCgroup`, `workerCgroup`, `mainPriority`, `workerPriority`}, `firstTwoS` {`warm`, `cold`} |
| `cpuFactor` | `hubNsPerCall` {`K1` to `K7`}, `spreadPct` {`K1` to `K7`}, `k7` {`gridBuildMs`, `callMs`, `bytesPerCall`}, `surfaceRebuildEstimateS` (reported only) |
| `limelight` | `latencyMs` {`capture`, `targeting`, `staleness`, `total`}, `captureFormGapMs` (the two capture-time forms of LOCALIZATION.md 8.3, FL-LOC-3's input), `fps` {`tags1`, `tags2`, `tags4`}, `turn` {per rate `30`, `60`, `90`, `180`: `detectRate`, `bearingSigmaDeg`} |
| `hiveTags` | per HIVE `red`, `blue` and state `audUp`, `rearUp`: per tag id {`alongMm`, `outMm`, `zMm`, `normalPitchDeg`, `views`, `residualMm`}; `rowFit` {`tagRowUp`: [out, z], `tagRowDown`: [out, z], `offsetAlong`: [inner, outer]} (mm); `idOrder` (per CELL, the ids from -along to +along); `tapeCheckMm` (Distribution of solved minus tape); `mount` (the solved camera yaw and offsets) |
| `sdStall` | `good`, `slow`: {`writeMs`, `fsyncMs`, `longestMs`, `stallsPerMin`} |
| `pinpointFacts` | `firmware`, `crcOn`, `resetMs`, `recalibrateMs`, `headingAfterRecalibrate` {`kept`, `zeroed`}, `writeDuringCalibrating` {`kept`, `dropped`}, `afterPowerCycle` {`settingsKept`, `settingsLost`}, `turnDuringZeroDegPerDeg`, `unplugWithCrc` {`badReadFault`, `zeroPose`}, `imuDriftDeg` {`s30`, `s150`} |

Reserved section names for later cards, never written in M2: `fieldCheck`, `pinpoint`, `drive`, `impact`,
`wallSensors`, `hiveTip`, `balls`, `videoSync`, `kineticCost` (TEST-PLAN.md 8.3).

### 3.4 Card files (`CardFormat`; FIELDLAB writes them, ANALYZE reads them)

All on the hub at `/sdcard/FIRST/fieldlab/`. Times in ns unless the column says otherwise.

| Card | Columns |
|---|---|
| FL-00 | `device,type,present,detail` |
| FL-01 | `section,kind,i,ns,note` (`section` is `cost`, `rev2mGap`, `ehTimeout`, `i2cFail`, or `flag`) |
| FL-02 | `mix,variant,loop,tNs,periodNs,gcCountDelta,gcBlockMsDelta,workerNs,pathNs` (header keys add `mainCgroup`, `workerCgroup`, `mainPriority`, `workerPriority`) |
| FL-03 | `kernel,run,calls,ns,bytes` |
| FL-09 | `part,turnDps,i,readNs,hubStampNs,captureMs,targetingMs,stalenessMs,frameKey,nTags,id,txDeg,tyDeg,valid` |
| FL-10 | `pose,hive,hiveState,frame,readNs,frameKey,id,camX,camY,camZ,camRoll,camPitch,camYaw` (the Limelight's target pose in camera space, m and deg; the axis convention is a [VERIFY] constant that the tape check catches); three laptop files typed from the tape sheet: `FL-10_poses.csv` `pose,hive,hiveState,dxMm,dyMm,headingDeg` (the robot reference point from the HIVE origin O along the frame F axes, heading counterclockwise from +x), `FL-10_camera.csv` `forwardMm,leftMm,upMm,pitchDeg,rollDeg,yawDeg` (the lens from the robot reference point), `FL-10_tape.csv` `hive,hiveState,id,dxMm,dyMm,zMm` (tag centers by tape) |
| FL-15 | `card,i,tNs,bytes,writeNs,fsyncNs` |
| FL-16 | `step,trial,key,value` |

### 3.5 SHARED tests

`StatsTest`, `DistributionTest`, `FieldLabJsonTest`, `FieldLabDataTest`, `FieldLabWriterTest`, `CsvTableTest`,
`BenchKernelsTest`, `TxMixTest` (in `shared/`), and in `QueenBee/TeamCode/src/test`: `budget/TxMixSyncTest`,
`arch/SharedPurityTest`, and the `ArchitectureTest` rule of 1.1. One fixture, `shared/fieldmath/src/test/resources/
fieldlab/full-fixture.json`: every M2 section filled with synthetic numbers that are clearly not field dimensions
(round costs such as 2.00 ms; tag rows such as 400 mm), used by SHARED, ANALYZE, and SIM tests.

## 4. FIELDLAB: the app on the StarterBot hub (parallel)

### 4.1 The project (G13)

A separate Gradle root `code/FieldLab/` (ARCHITECTURE.md 3 and 17): `settings.gradle` (`:FtcRobotController`,
`:TeamCode`), `build.gradle`, `build.common.gradle`, `build.dependencies.gradle`, `gradle.properties`, `gradlew`,
`gradlew.bat`, and `gradle/wrapper/*` copied from `QueenBee/`; `FtcRobotController/` copied from
`QueenBee/FtcRobotController` (stock SDK 12.0, no `build/`); `libs/ftc.debug.keystore` (the stock public FTC debug
key, so an install over the team app keeps working if that app used the same key [VERIFY], G13); `kinetic.pin` equal
to `QueenBee/kinetic.pin`; `TeamCode/src/main/java/com/kinetic/**`, a byte copy made by `pin.py --copy-fieldlab`
(never edited by hand); `TeamCode/build.gradle` (namespace `org.firstinspires.ftc.teamcode`, Java package
`org.firstinspires.ftc.fieldlab`, the two `shared/*/src/main/java` folders in `main.java.srcDirs`; no
`kinetic.gradle`); `robot-config/FieldLab.xml`; `README.md`. Same application id as the team app (it replaces it;
ARCHITECTURE.md 17 install risk, FL-00 handles it).

`robot-config/FieldLab.xml`: the StarterBot's devices and ports as its public README lists them, plus spare-port
entries that let FL-01 time writes without moving a mechanism (G15): `flMotorEhSpare` (EH motor port 2), `flServoSpare`
(CH servo port 2), `flCrServoSpare` (CH servo port 3); and optional test-bracket sensors `flRev2m` (REV 2m on a free CH
I2C bus) and `flColor` (Color V3) [VERIFY the free ports and which bracket sensors are on hand]. A missing optional
device skips its rows and is recorded `present=false` in FL-00.

### 4.2 Classes (`org.firstinspires.ftc.fieldlab`)

| Class | What it does |
|---|---|
| `FieldLabGuard` | The prompt and stop rule of TEST-PLAN.md 8.2 (the `BetaPrompts` rule; G7): start kinds Read, Hand, Stand-back, Walk-up; "Robot on blocks? (A to confirm)" or "Floor test, user present? (A to confirm)"; A confirms; X, B, and BACK always stop; any other button stops unless the card declares it; power clamp 0.6 (or the card's); zero power on every stop. Pure logic with a thin OpMode adapter |
| `FieldLabScreen` | The Driver Station screen: first line always "FIELDLAB, NOT FOR MATCHES", then card, step, progress, and the file being written |
| `Devices` | Optional lookups of every name in `FieldLab.xml` (no throw on a missing device), MANUAL bulk caching on both hubs, the hub firmware strings |
| `StillCheck`, `HeadingCheck`, `PinpointReadGuard` | AUTO-SPIN lessons (G18): re-zero only after 1 s with pod counts unchanged; Pinpoint heading against the hub IMU, stop at zero power over 10 deg [est] (R-SPIN-1: hold); reject NaN, infinite, and exactly (0, 0, 0) reads, count them; Pinpoint status, firmware, and IMU status on the INIT screen of every card that reads the Pinpoint |
| `CardFile` | Opens `/sdcard/FIRST/fieldlab/`, picks the next run number, writes the header keys and the buffered rows through `CsvTable` after the timed part |
| `SdWriterCopy` | FL-15's writer: the same write and `fsync` pattern as Queen Bee's `LogWriterThread` (a FieldLab copy, G8) |

### 4.3 OpModes (all `@TeleOp`, group "FieldLab"; iterative `OpMode` like `QbTeleOp`, G19)

| OpMode | Start kind | Measures |
|---|---|---|
| `FL-00 Session Info` | Read | SDK and firmware, device presence, Pinpoint firmware and status, IMU status, the hub clock; writes the FL-00 file |
| `FL-01 Hub Costs` | Read, blocks | Steps picked with the D-pad: (1) per kind, 200 warm-up and 2,000 timed calls in MANUAL bulk mode (TEST-PLAN.md 8.4 list; CH writes on the drive motors alternating 0.05 and 0.06 on blocks; EH, servo, and CR servo writes on the spare ports); (2) REV 2m: SDK `getDistance` back to back and 20, 33, 50 ms apart, then the register path (status poll alone; range read plus interrupt clear) through `I2cDeviceSynch`, or a note that the SDK path cannot do it; (3) EH timeout: outputs at zero, the person pulls the RS-485 cable at the prompt; the first failing bulk read, one `setPower`, the reconnect; whether a probe on a side thread stalls CH calls; (4) failed I2C reads: the person unplugs the Pinpoint, then the Color V3, then the REV 2m at the prompts; (5) whether the over-current bit is in the bulk data |
| `FL-02 Loop Histogram` | Stand-back, blocks | EMPTY, QUIET, and BUSY mixes (`TxMix`), 10 minutes each for QUIET and BUSY, 2 minutes for EMPTY; variant `laptop` (Kinetic connected) and `competition` (competition mode on); telemetry at 5 Hz; in BUSY the Limelight poller at its frame rate, a worker thread running K5 every 0.5 s, and K7 every 2 s; GC count and blocking time per loop (`art.gc.*`); thread priorities and CPU groups. `FL-02 First Two Seconds`: the first 2 s after START over 20 runs, alternating by itself between a kernel warm-up in INIT (warm) and none (cold) |
| `FL-03 CPU Factor` | Read | K1 to K7 by `BenchRunner`, same counts as the laptop |
| `FL-09 Limelight Latency` | Read on blocks; turning part Stand-back on the floor, clamp 0.4 | (a) capture, targeting, and staleness latencies and the hub stamp against the read time; (c) frames per second with 1, 2, and 4 tags in view for 60 s; (d) turning in place at 30, 60, 90, and 180 deg/s with a heading-rate loop on the hub IMU: detection rate and bearing noise. Part (b), light to detection, waits for a light setup (G10) |
| `FL-10 HIVE Tags` | Read at each taped pose | Declared keys: D-pad up and down pick the pose number, D-pad left and right the HIVE (red or blue), LB and RB the HIVE state (`audUp` or `rearUp`); A records 200 frames of every tag in view; the screen shows the frames left and the tag ids seen |
| `FL-15 SD Stall` | Read | 600 and 2,000 byte records at 50 Hz for 10 minutes each, `fsync` every 1 s, to `/sdcard` (the Control Hub's internal storage, where Queen Bee logs; it has no card slot, so the `slow` case is run only if the team ever logs to other storage) |
| `FL-16 Pinpoint Facts` | Read, with Hand steps on blocks | TEST-PLAN.md 8.4 steps 1 to 8; step 6 (turn the pods by hand during a zero) is the one deliberate zero while moving, and the screen says so |

FL-09 and FL-10 pick the Limelight pipeline index in INIT with the D-pad (default 0 [VERIFY which of the team's
pipelines is AprilTag 36h11]); FieldLab never changes a Limelight setting, and the session ends with a power cycle so
the camera is back on its default pipeline.

Each card publishes its step and progress to Kinetic topics (`FieldLab/*`), so a Kinetic recording has marks when a
laptop is connected; no tunable classes. FL-04 has no OpMode (the runbook sends the team to `docs/FIELD-MEASURE.md`).

### 4.4 Tools and CI owned by FIELDLAB

- `tools/kinetic/pin.py`: `--copy-fieldlab` mirrors `QueenBee/TeamCode/src/main/java/com/kinetic` into
  `FieldLab/TeamCode/src/main/java/com/kinetic` (removing only files under that FieldLab folder that the source does
  not have) and writes `FieldLab/kinetic.pin` equal to `QueenBee/kinetic.pin`; `--check` also compares FieldLab's
  copy digest with `sha256=`. The re-pin procedure (KINETIC-PLAN.md 3) gains this one step.
- `tools/guards/check_public.py`: FieldLab's Kinetic copy is a pinned copy too: its files are skipped for the number
  check while each is byte-equal to the QueenBee file of the same relative path, and warned (not failed) otherwise;
  `test_check_public.py` covers both.
- `.github/workflows/ci.yml`: build-test also runs `chmod +x FieldLab/gradlew` and
  `./gradlew --no-daemon :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` in `FieldLab/`.
- `tools/precheck`: the same FieldLab step (after the QueenBee step, with `-Pqb.timing=ci` not needed there).
- Both: the guarded `tools/fieldlab` Python test step of 5.3, in the guard job and beside the other `discover` steps.
- `.gitignore`: `!FieldLab/libs/ftc.debug.keystore`, and `fieldlab-runs/` (the raw CSVs, G14).

### 4.5 FIELDLAB tests (FieldLab's own `TeamCode/src/test`)

`FieldLabOpModesTest` (source scan: names, group, guard use, imports, no tunables, banner), `FieldLabGuardTest`,
`StillCheckTest`, `HeadingCheckTest`, `PinpointReadGuardTest`, `CardFileTest` (header keys and columns equal
`CardFormat`), `FieldLabManifestTest` (copy digest equals `FieldLab/kinetic.pin`).

## 5. ANALYZE: from card files to `data/fieldlab.json` (parallel)

### 5.1 `FieldLabAnalyze` (`shared/fieldmath/.../fieldmath/analyze/`, pure Java)

`FieldLabAnalyze` (the command line: `--card FL-xx --runs <folder> [--runs <folder> ...] --date <ISO> --by <initials>
--field <label> [--data <fieldlab.json>] [--dry-run]`) reads every matching card file in the folders (FL-01's two days), runs the card's analyzer,
builds the section with its `meta` (raw file names and SHA-256), and writes it through `FieldLabWriter`.

| Analyzer | Output |
|---|---|
| `Fl01Analyzer` | `txCostsMs`: a `Distribution` per kind, the REV 2m gap rows, EH timeout, failed reads with how they were reported, the over-current flag; warns when a kind's p50 differs from the existing section by over 20% [est] (the two-day repeat) |
| `Fl02Analyzer` | `loopPeriodMs`: per mix and variant (1 ms bins); `floorMs` = EMPTY p50; spikes = QUIET loops over p50 + 8 ms [est], with their rate and size; GC pauses and overruns within 50 ms of a GC; worker and pathfinder times; thread facts; first 2 s |
| `Fl03Analyzer` | `cpuFactor`: hub ns per call per kernel (median over runs), the run spread (warns over 10% [est]), K7's grid build, call time, and bytes |
| `Fl09Analyzer` | `limelight`: latency splits, `captureFormGapMs`, fps by tag count, detection rate and bearing noise per turn rate |
| `Fl10Analyzer` and `TagSolve` | `hiveTags`: each observation gives the tag's HIVE-local pose (taped robot pose, measured mount, Limelight camera-space pose); per tag, a robust mean over all views; then a joint Gauss-Newton refinement of the mount yaw and x, y (observable from the views; height and pitch stay taped, G9) that minimizes the spread; residuals; `rowFit` (out and z per state, the inner and outer along offsets, averaged over the 4 tags and both CELLs, asymmetry reported); `idOrder`; the tape check |
| `Fl15Analyzer` | `sdStall` |
| `Fl16Analyzer` | `pinpointFacts` (counts per answer, times as distributions) |

The HIVE origin O is the point on the floor in the HIVE's pivot plane (the field's center line, where the pivot axis
runs along x) midway between the HIVE frame's two side faces. `dx`, `dy` are along the frame F axes from O; a tag's
`alongMm` is its `dx`, its `outMm` is its distance from the pivot plane toward its own CELL's side, and `zMm` is its
height above the tile. Because everything is HIVE-local, FL-10 needs no field-frame measurement; `TagMap` places the
rows with `hive.redCenterX` and `hive.blueCenterX`.

### 5.2 Tools

- `tools/fieldlab/analyze.py` (standard library): finds JDK 17 (`JAVA_HOME`), compiles `shared/fieldmath/src/main/java`
  into `build/fieldlab-analyze/` with `javac`, runs `FieldLabAnalyze` with the same arguments, then runs
  `tools/qbdata/schema.py` on the result. `--dry-run` prints the section only (G22).
- `tools/fieldlab/hub_snapshot.py` (standard library, drives `adb`; FL-00 of TEST-PLAN.md 8.2 and Kinetic's K8 rules):
  `backup --out <folder>` pulls `/sdcard/FIRST/*.xml`, `/sdcard/FIRST/kinetic/`, and `/sdcard/FIRST/kinetic.competition`
  (if present) with `adb pull -a`, and records each file's SHA-256 and modification time from the hub
  (`sha256sum`, `stat -c`) in `snapshot.json`; `pull-cards --out <folder>` pulls `/sdcard/FIRST/fieldlab/` and the
  Kinetic recordings made during the session; `restore --from <folder>` (asks the person to type RESTORE) removes
  `/sdcard/FIRST/kinetic/`, pushes the backup back, restores or deletes the flag file exactly as it was, sets every
  file's modification time back with `touch -d` where `adb push` did not keep it, and removes the session's
  `/sdcard/FIRST/fieldlab/` and `FieldLab.xml`; `check --against <folder>` compares hashes and times and lists any
  extra or missing file. It never writes `tunables.json` or `server.json` except as the byte copy from the backup.
  `test_hub_snapshot.py` tests the parsing, comparison, and command lists with a fake `adb`.
- `tools/qbdata/schema.py` `validate_fieldlab`: the section 3.3 schema (known sections, `meta` fields, `by` as 2 or 3
  capital letters, no `@`, distributions ordered and non-negative, `rowFit` shapes); reserved names allowed but empty.
- `tools/qbdata/emit.py`: when `hiveTags.rowFit` is present, its three values replace the `field.json` defaults of
  `hive.tagRowUp`, `hive.tagRowDown`, and `tag.offsetAlong` while those keys still carry the `measure` flag; the
  `FieldConfig` Javadoc cites "FieldLab FL-10 <date>"; `UNMEASURED_COUNT` drops; a key measured in both files fails
  with a message naming both (G9). Nothing else in `fieldlab.json` is emitted in M2.

### 5.3 ANALYZE tests

`FieldLabAnalyzeTest` (Java, one case per card on synthetic CSV fixtures under
`shared/fieldmath/src/test/resources/fieldlab/cards/`), `TagSolveTest` (synthetic tags and mount, noise-free within
0.1 mm and 0.01 deg; with 2 mm noise within 2 mm), `tools/qbdata/test_schema.py` (fieldlab cases),
`tools/qbdata/test_emit_fieldlab.py`, `tools/fieldlab/test_analyze_cli.py` (skips without a JDK). `tools/precheck`
and `ci.yml` belong to FIELDLAB, so FIELDLAB adds the step `python -m unittest discover -s tools/fieldlab -p
"test_*.py"` to both in the same edit as its own FieldLab build step, guarded by `[ -d tools/fieldlab ]` (Python 3.12
fails a discover that finds no tests, and the folder arrives with ANALYZE).

## 6. SIM: the consumers (parallel)

All in `QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/` (test code, never in the APK).

| Class | Change |
|---|---|
| `sim/IoCostTable` | Reads `FieldLabData`. Fine kinds = the `txCostsMs` keys; `TxKind` maps to a fixed mixture (G4): BULK = `bulkCH` and `bulkEH` half and half; WRITE = `writeMotorCH`, `writeMotorEH`, `writeServo`, `writeCrServo` equal weights [est]; I2C_READ = `i2cPinpoint`, `i2cImu`, `i2cColorV3`, `batteryRead` equal weights [est]; I2C_STATUS_POLL = `i2cRev2mStatus`; I2C_RANGE_READ = `i2cRev2mRange`; SLOW_WRITE = `modeChange`; EH_PROBE = `bulkEH`; CURRENT_READ = `currentRead`. A missing key keeps that kind's middle-case value. `measured`, `partly`, `source` ("estimated costs (...)", "partly measured costs (k of 8 kinds)", "measured costs (FieldLab FL-01 <date>)"); `ehTimeoutMs()`; `spikeRate()`, `spikeSizeMs`, `floorMs()` from `loopPeriodMs` when present; `middleCase()` unchanged |
| `sim/SimTiming` | CHARGED: on a measured kind, the cost is drawn from its `Distribution` (`sample(u)`, seeded); on an estimated kind, the M1 log-normal draw, **with the same random-number use as M1** (so the estimate path repeats M1 bit for bit); the measured spike process and floor T when present (else 0.3% of loops, 10 to 30 ms, floor 0); `chargeCost(int fineKind)` for the mix check; IDEAL unchanged |
| `sim/SimWorld` (`Options`) and `sim/MatchRunner` | `Options.costTable(IoCostTable)` (default: `IoCostTable.load()`), `Options.loopTimerNanos(NanoSource)` (default: the sim cursor; `BudgetHarness` passes the real clock); the EH timeout of `HubLinkPlant` from the table when measured |
| `sim/GoldenRuns` | Pins `IoCostTable.middleCase()` (G12) |
| `sim/LoopPeriodSampler` | Charges a `TxMix` through `SimTiming` (fine kinds, compute 0, floor = the measured `floorMs`) for 30,000 loops and compares p50 and p95 with `loopPeriodMs.quiet` (hard) and `busy` (reported only: the Limelight poller and worker contention are not in the mix); flags "stale cost table" over 20% [est] (G5) |
| `budget/HubFactor` | F per section (TEST-PLAN.md 3.2): shot = K1 and K3, fusion = K2, planner = K5, others = the median F; from `cpuFactor.hubNsPerCall` / laptop ns (timed in the same run by `BenchRunner`); F = 8 [est] when the section is absent (G2) |
| `budget/BudgetHarness` | Runs a scenario with real nanoseconds in `LoopTimer`, 2,000 warm-up and 10,000 timed loops, per-section p50, p95, p99, max; writes `build/reports/budget.md` |
| `budget/CpuBudgetTest` | The TEST-PLAN.md 3.3 table on the scenarios that exist (`idle`, `driveQuiet`, `driveSquare`; G16); sections not built yet are listed "not built"; small sections timed as one group; modes from `qb.timing` |
| `budget/LoopPeriodPredictionTest` | TEST-PLAN.md 3.8 on the `tx-golden.json` cases |
| `sim/TimingModesTest` | Pins the middle case where it asserts estimate numbers; adds the M1-hash check and the histogram-draw check |
| `sim/IoCostTableTest`, `sim/LoopPeriodSamplerTest` | New (section 1.1) |

SIM's fixtures go in `QueenBee/TeamCode/src/test/resources/fieldlab/` (for example a consistent fixture and a
doubled-cost one), generated by a small helper in the test from `full-fixture.json`, so no hand-typed duplicate drifts.

## 7. What M2 does not build (and where it goes)

| Item | Goes to |
|---|---|
| FL-05, FL-06, FL-07, FL-08 and the FL-LOC-1 to FL-LOC-8 cards (Pinpoint scale, drive shapes, impacts, wall sensors, camera latency by rotation, tag accuracy grid) | M3 (localization needs them; the schema names are reserved) |
| FL-11, FL-12, FL-13 (HIVE tip, balls, video sync light) | M4 |
| FL-14 (Kinetic publishing cost) | M8 (with KB-45 and the practice publishing budget) |
| FL-09 part (b) (light to detection) | when a light the camera can see is set up [VERIFY] |
| FL-02's Pedro-following variant (GC with Pedro, TEST-PLAN.md 3.6) | M6 (needs a Pedro configuration; or `QbHubBenchmark` at M9) |
| The first-2 s budget figure in `BudgetHarness` | M6 (`InitWarmup`) |
| Per-tag `TagMap` overrides from `hiveTags` (LOCALIZATION.md 8.1) | M3 (`TagMap`, `TagUpdate`) |
| Test Day Markdown checklists `docs/procedures/fieldlab/FL-xx.md` | M8 (KINETIC-PLAN.md 18.6); the runbook is the M2 procedure (G11) |
| Moving `WpilogWriter` and `WpilogReader` to `shared/fieldmath` (M1 G5) | Not needed: FieldLab writes CSV and Kinetic records (G6) |
| TRACE and STRESS timing modes | M1 G16 stands (robot logs; M5 fault matrix) |
| The worker result delay from hub compute times (TEST-PLAN.md 6.2) | M7 |
| Per-device transaction kinds in the sim (CH vs EH, Pinpoint vs IMU) | M5, when `tx-golden.json` is re-recorded (G4) |

## 8. Packages and file ownership

Paths are relative to `code/`. A file belongs to exactly one package. "New" folders are owned whole.

| Package | Files |
|---|---|
| **SHARED** (phase A, then phase B) | `shared/fieldmath/src/main/java/org/firstinspires/ftc/shared/fieldmath/*.java` (not `analyze/`); `shared/fieldmath/src/test/java/org/firstinspires/ftc/shared/fieldmath/*.java` (not `analyze/`); `shared/fieldmath/src/test/resources/fieldlab/full-fixture.json`; `shared/bench/**`; `shared/README.md`; `QueenBee/TeamCode/build.gradle`; `QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/arch/ArchitectureTest.java`; `.../arch/SharedPurityTest.java`; `.../budget/TxMixSyncTest.java`; phase B: `docs/m2/M2-REPORT.md`, `docs/m2/FIELDLAB-RUNBOOK.md`, `QueenBee/README.md` |
| **FIELDLAB** | `FieldLab/**`; `tools/kinetic/pin.py`; `tools/guards/check_public.py`; `tools/guards/test_check_public.py`; `.github/workflows/ci.yml`; `tools/precheck`; `.gitignore` |
| **ANALYZE** | `shared/fieldmath/src/main/java/org/firstinspires/ftc/shared/fieldmath/analyze/**`; `shared/fieldmath/src/test/java/org/firstinspires/ftc/shared/fieldmath/analyze/**`; `shared/fieldmath/src/test/resources/fieldlab/cards/**`; `tools/fieldlab/**`; `tools/qbdata/schema.py`; `tools/qbdata/emit.py`; `tools/qbdata/test_schema.py`; `tools/qbdata/test_emit_fieldlab.py`; `data/fieldlab.json` (must stay byte-identical) |
| **SIM** | `QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/sim/{IoCostTable,SimTiming,SimWorld,MatchRunner,GoldenRuns,TimingModesTest,IoCostTableTest,LoopPeriodSampler,LoopPeriodSamplerTest}.java`; `.../budget/{HubFactor,BudgetHarness,CpuBudgetTest,LoopPeriodPredictionTest}.java`; `QueenBee/TeamCode/src/test/resources/fieldlab/**` |

Handoffs (a package that needs a change in another's file writes it to `docs/m2/handoffs-<package>.md`; SHARED
phase B applies them): for example SIM needing a new `FieldLabData` accessor, or ANALYZE's `tools/fieldlab` test
discover line (already assigned to FIELDLAB in 4.4).

## 9. Design gaps and the choices made

| # | Where | What the design says | Choice for M2 | Why |
|---|---|---|---|---|
| G1 | TEST-PLAN.md 8.3 vs CONFIG-GEN.md 6.5 and the file | `"schema": "queenbee.fieldlab/1"` with top-level sections vs `{"schema": 1, "values": {}}` | Keep `schema: 1`; sections under `values` with TEST-PLAN.md's names; the file stays byte-identical in M2 | `schema.py`, `IoCostTable`, and `emit.py` already read that shape; no generated file churn |
| G2 | TEST-PLAN.md 8.3 `cpuFactor` holds F | F per kernel stored | Store **hub ns per call**; F = hub ns / laptop ns computed on the laptop that runs the test | F depends on the laptop; TEST-PLAN.md 3.2 defines F that way |
| G3 | TEST-PLAN.md 8.4 FL-03 | 20 runs of 10,000 calls after 5,000 warm-up | Per-kernel call counts sized to about 100 ms per laptop run; the same counts on the hub | K5 to K7 at 10,000 calls would run for many minutes on a hub |
| G4 | ARCHITECTURE.md 19.1 cost table vs `TxKind` | Costs per device kind | A fixed mixture per `TxKind` [est] (section 6) | The sim IOs charge by `TxKind`; a per-device split waits for the M5 re-record |
| G5 | ARCHITECTURE.md 19.1, TEST-PLAN.md 6.2 | `LoopPeriodSampler` checks CHARGED match runs against the hub histogram | It checks `SimTiming` on FL-02's own synthetic mix against that mix's histogram | No Queen Bee code runs on the StarterBot hub; only a matching loop can test the cost table |
| G6 | M1 G5, ARCHITECTURE.md 3 | The WPILOG writer moves to `shared/fieldmath` when FieldLab starts | It stays in `logging/` | FieldLab writes CSV and Kinetic records; a move would touch replay code for no M2 gain |
| G7 | TEST-PLAN.md 8.2 | `FieldLabGuard` compiles Queen Bee's `kinetic/gaps/BetaPrompts` | A FieldLab-local guard with the same rule; it switches to `BetaPrompts` when M8 builds it | `BetaPrompts` does not exist yet |
| G8 | TEST-PLAN.md 8.4 FL-15 | "a copy of `LogWriterThread`" | `SdWriterCopy` in FieldLab with the same write and `fsync` pattern | FieldLab cannot compile `TeamCode` |
| G9 | LOCALIZATION.md 8.1, CONFIG-GEN.md 5.7 | Per-tag overrides from `fieldlab.json`; the rows are `field.json` [MEASURE] keys | M2 stores per-tag poses plus a row fit; `emit.py` puts the row fit into the three row keys; per-tag overrides in M3. Camera height and pitch are taped; yaw and x, y are solved | `TagMap` uses rows today; with only yaw turns, height trades against the tag z (hand-eye ambiguity), so a taped height is needed |
| G10 | TEST-PLAN.md 12 M2 row, 8.4 | M2 runs "FL-00 to FL-03 at least, and FL-15" | M2 builds FL-00, 01, 02, 03, 09, 10, 15, 16; FL-04 by `docs/FIELD-MEASURE.md`; the rest per section 7 | The task's list (costs, CPU, loop, Limelight, tags) plus FL-15 and FL-16 (README defaults A10 and FL-16, AUTO-SPIN) |
| G11 | TEST-PLAN.md 8.2, 8.4 | Test Day checklists `docs/procedures/fieldlab/FL-xx.md` | `docs/m2/FIELDLAB-RUNBOOK.md` is the procedure; Test Day versions at M8 | One document for the team now; the Test Day format belongs with M8's checklists |
| G12 | M1 `GoldenRuns` uses `IoCostTable.load()` | | Goldens and hash tests pin `middleCase()`; the estimate path keeps M1's random-number use | Filling `fieldlab.json` must never change `g00` |
| G13 | ARCHITECTURE.md 3, 17; KINETIC-PLAN.md 3 | A separate project with the same Kinetic copy | A separate Gradle root with copied build files and SDK module; `pin.py --copy-fieldlab`; `check_public.py` skips FieldLab's copy while byte-equal | One warning, not two; a byte copy is checked by digest |
| G14 | TEST-PLAN.md 8.1 | Raw-file hashes in each section | Raw CSVs stay out of the repo (`fieldlab-runs/` is gitignored); hashes in `meta.raw` | Size; the numbers that matter are in the section |
| G15 | TEST-PLAN.md 8.4 FL-01 | Motor, servo, CR servo writes | Writes on spare ports (nothing attached) except CH motor writes on the drive motors on blocks | "No StarterBot mechanism control beyond driving" (ARCHITECTURE.md 17); a write to an empty port costs the same transaction |
| G16 | TEST-PLAN.md 3.2 | Scenarios `busy-shot-intake-wall`, `busy-shot-unknown-cold`, `auto-path-follow` | M1 scenarios `idle`, `driveQuiet`, `driveSquare`; missing sections "not built" | The busy scenarios need M4 to M6 |
| G17 | `check_public.py` number rules | | Milliseconds and ratios at 3 significant digits, tag poses in whole mm; a team measurement that still matches the inventory is allowed by hash in `ALLOWED_IN_CONTEXT` with a "team measurement FL-xx <date>" reason, reviewed by the main session | 3 digits is past the measurement's own accuracy; tags are tape-checked to 2 mm |
| G18 | AUTO-SPIN.md 6.1, task rules | Still-only re-zero, gyro status in INIT, heading cross-check, NaN rejection | FieldLab-local `StillCheck`, `HeadingCheck`, `PinpointReadGuard` | Queen Bee's M3 classes do not exist and FieldLab cannot compile them |
| G19 | ARCHITECTURE.md 19.1 floor T | | FieldLab loop cards extend the iterative `OpMode`, as `QbTeleOp` does | The SDK's per-loop floor differs by OpMode kind |
| G20 | TEST-PLAN.md 3.8 | `LoopPeriodPredictionTest` hard once costs exist | Built in M2: report until measured, hard on a fixture | Same inputs as `IoCostTable` |
| G21 | TEST-PLAN.md 4.20 | `BenchKernelsTest` times K1 to K6 | Short by default, full with `-Pqb.bench=full`; `CpuBudgetTest` times kernels only when hub ns exist | Keeps the unit-test run short |
| G22 | TEST-PLAN.md 8.1 | `FieldLabAnalyze` is a laptop tool in `shared/fieldmath` | Java analysis, run by `tools/fieldlab/analyze.py` with `javac` and `java` | No Android Gradle task needed; the same Java the tests run |
| G23 | ARCHITECTURE.md 7.2 | The sim's EH timeout from FL-01 | `HubLinkPlant` takes `ehTimeout.bulk` p50 when measured | Same table |
| G24 | TEST-PLAN.md 8.2 step 3 | Create or select the `FieldLab` configuration | Ship `FieldLab/robot-config/FieldLab.xml` (StarterBot devices from its public README plus spares) | Same configuration every session; the team's active configuration is never edited |
| G25 | ARCHITECTURE.md 22 "fieldlab.json filled" | | M2-desktop and M2-field (section 1) | The field runs are later |

## 10. Open decisions: the defaults M2 runs on

Every one is the README.md 6 (or ARCHITECTURE.md 24) default, accepted at the M0 start; the user may still change any.

| # | Default used | Where M2 uses it |
|---|---|---|
| A10 (decision 10) | FieldLab runs on the StarterBot hub between events, never on or the day before an event; the team app is reinstalled and checked after | The runbook's FL-00 and session end |
| FieldLab configuration name (ARCHITECTURE.md 17 [VERIFY with the user]) | Its own configuration, `FieldLab`; the team's configuration is never edited | `FieldLab.xml`, runbook |
| Install path (ARCHITECTURE.md 17 [VERIFY a safer path]) | Same application id; back up, install, run, restore, reinstall, Robot Check | Runbook FL-00 |
| FL-16 | Yes, under A10's rules | `FL-16 Pinpoint Facts` |
| A14 | Non-blocking REV 2m poll; an analog laser only if FL-01 shows blocking | FL-01 step 2 answers it |
| A4 | No turret Y signal until FieldLab shows the slow case | Read from FL-01's write costs (lever 4) |
| K2 | No KB test runs on the StarterBot or in FieldLab | FieldLab registers nothing with Kinetic's tests |
| R-SPIN-1 | Hold (zero power) on a heading disagreement | `HeadingCheck` in FL-09's turning part |
| L2 (amended) | A Pinpoint zero only after a still second | `StillCheck` (FL-09, FL-16 except step 6) |
| DEC-12, partner presets, FLOWER pull and lob, shovel v2 | Not touched by M2 | none |

## 11. Commands

PowerShell, in the foreground:

```powershell
$env:JAVA_HOME = "C:\Program Files\Eclipse Adoptium\jdk-17.0.19.10-hotspot"
# from code\QueenBee (or a worktree's QueenBee)
.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.shared.*"
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.sim.*" --tests "org.firstinspires.ftc.teamcode.budget.*"
# from code\FieldLab (FIELDLAB and phase B)
.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
```

From `code/`: `python tools/kinetic/pin.py --copy-fieldlab` (FIELDLAB, once), `python tools/kinetic/pin.py --check`,
`python tools/qbdata/emit.py --check`, `python -m unittest discover -s tools/qbdata -p "test_*.py"`,
`python -m unittest discover -s tools/fieldlab -p "test_*.py"`, `python tools/guards/check_public.py`, and
`sh tools/precheck` (phase B). Worktrees (allowed; never `--force`, never removed by a worker):
`git worktree add .worktrees/m2-<package> <SHARED commit>` from `code/`, then copy `QueenBee/local.properties` into the
worktree's `QueenBee/` (and `FieldLab/` for FIELDLAB).

## 12. Suggested commits (the main session makes them; "KEYWORD: short description", grouped)

1. `ADD: Shared field math, bench kernels, and the FieldLab data model` (SHARED phase A)
2. `ADD: FieldLab app for StarterBot hub and field tests` (FIELDLAB)
3. `ADD: FieldLab analysis, schema, and tag row import` (ANALYZE)
4. `ADD: Measured cost table, loop-period check, and CPU budget test` (SIM)
5. `DOCS: M2 plan, FieldLab runbook, and report` (SHARED phase B)
