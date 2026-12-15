# M2 SHARED phase A: handoff

BASE `bb9ff906ba0b04ec8a6ecc04de64ff9adf0a607a` (a `git stash create` of `main` at `343be98` with
`docs/m2/M2-PLAN.md` and `docs/m2/FIELDLAB-RUNBOOK.md` staged). Worktree
`code/.worktrees/m2-shared-phase-a-serial-first-phase-b-serial-last-`; everything is staged (`git add -A`), nothing is
committed. Take the diff with `git diff --cached --binary bb9ff906ba0b04ec8a6ecc04de64ff9adf0a607a`.

Gate (worktree `QueenBee/`, JDK 17): `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest`
passes with **631 tests, 0 failures, 2 skipped** (the M1 tree runs 561 today: the M1 report's 556 plus its review
fixes; this phase adds 70: 62 in `shared/`, 3 `SharedPurityTest`, 3 `TxMixSyncTest`, 2 `ArchitectureTest`).
`python tools/guards/check_public.py`: clean (only the one pinned-Kinetic `KineticProject.java` warning). `data/fieldlab.json`,
`docs/design/`, `config/generated/`, and `QueenBee/**/com/kinetic` are unchanged.

## API for FIELDLAB, ANALYZE, and SIM

Package `org.firstinspires.ftc.shared.fieldmath` (`shared/fieldmath/src/main/java`):

```java
// Stats: nearest-rank percentiles (q is a fraction: 0.95), allocation-free forms on caller arrays
static double nearestRankSorted(double[] sorted, int n, double q)    // NaN when n == 0
static double[] sortInPlace(double[] values, int n)
static double percentile(double[] values, double q)                  // sorts a copy
static double median(double[] values)                                // nearest-rank p50
static double mean(double[] v[, int n]); static double std(double[] v[, int n]) /* n - 1 */; static double max(double[] v, int n)
static int binOf(double x, double binWidth, int binCount)            // floor(x / w), clamped to [0, count - 1]
static void histogram(double[] values, int n, double binWidth, long[] bins)
static Stats.Line fitLine(double[] x, double[] y[, int n])           // .slope .intercept .r2 .n .at(x)
static Stats.FirstOrder fitFirstOrder(double[] t, double[] y[, int n]) // .finalValue .initialValue .tau .rms .at(t)

// Distribution: n, p50, p95, p99, max, mean, binWidth, bins (from 0; below 0 -> bin 0; last bin = overflow)
Distribution(long n, double p50, double p95, double p99, double max, double mean, double binWidth, long[] bins)
static Distribution fromSamples(double[] samples[, int count], double binWidth, int binCount)
int binCount(); long bin(int i); long[] bins(); boolean isValid()
double sample(double u)                     // inverse CDF, uniform in a bin; last bin runs to max; NaN if empty
Map<String, Object> toJson()                // values via FieldLabJson.ms (3 significant digits)
static boolean isDistributionJson(Object v); static Distribution fromJson(Object v)

// FieldLabJson: Map = LinkedHashMap<String, Object>, List<Object>, BigDecimal, String, Boolean, null
static Object parse(String text)            // IllegalArgumentException "JSON: ... at line L, column C"
static String write(Object v[, int baseIndent]) // 2-space indent, insertion order, \n, scalar lists inline; no trailing \n
static BigDecimal ms(double), ratio(double) /* 3 sig. digits */, mm(double) /* whole mm */, exact(double), count(long)

// FieldLabData: the read view of data/fieldlab.json ({"schema": 1, "note", "values": {...}})
static File find()                          // walks up from user.dir to data/fieldlab.json; null if none
static File find(File start); static FieldLabData load(File f); static FieldLabData parse(String text)
static String readAll(InputStream in)
boolean isEmpty(); List<String> sectionNames(); boolean has(String section); String note(); String text()
FieldLabData.Section section(String name)   // null when absent
String source(String section)               // "FieldLab FL-01 2027-01-03", null when absent
Section: String path(); Meta meta(); List<String> keys(); boolean has(String key); Object raw(String key)
         Distribution dist(String key) /* null */; double number(String key) /* NaN */; String text(String key)
         Boolean bool(String key); double[] numbers(String key); Section child(String key); String source()
Meta:    date(), by(), field(), method(), sdk(), hub(), fieldlab(), long samples() /* -1 */,
         List<String[]> raw() /* {file, sha256} */, Map<String, Object> map()

// FieldLabWriter: replaces one section of the file TEXT (returns text; never writes the file)
static FieldLabWriter.Result replace(String fileText, String section, Map<String, Object> value)
Result: String text; boolean added; List<Change> changes; String report()
Change: String path; Object oldValue, newValue; double pct /* NaN unless two numbers */; toString()
static List<Change> changes(String path, Object oldValue, Object newValue)

// CsvTable: "# key=value" lines, one column line, comma rows, \n; no quoting (',' -> ';', line break -> ' ')
static CsvTable parse(String text); static CsvTable read(Reader in)
Map<String, String> header(); String header(String key); String[] columns(); int column(String); boolean hasColumn(String)
int rowCount(); String cell(int row, int|String col); long longAt(...); double doubleAt(...) /* "" -> NaN */
static Map<String, String> header(String... keyValues)
CsvTable.Writer(String[] columns, char[] types /* LONG 'l', DOUBLE 'd', TEXT 's' */, int capacity)
  int row() /* -1 and dropped++ when full */; Writer set(int col, long|double|String); int size(); int capacity()
  long dropped(); void clear(); int columnCount()
  void write(java.io.Writer out, Map<String, String> header); String toText(Map<String, String> header)

// CardFormat
HUB_DIR = "/sdcard/FIRST/fieldlab/"; CARDS = FL-00, 01, 02, 03, 09, 10, 15, 16
REQUIRED_HEADER = card, method, fieldlab, sdk, hub, run, start, mode; FL02_EXTRA_HEADER = mainCgroup, workerCgroup, mainPriority, workerPriority
FL00_COLUMNS ... FL16_COLUMNS, FL01_SECTIONS; FL10_POSES_FILE/_COLUMNS, FL10_CAMERA_FILE/_COLUMNS, FL10_TAPE_FILE/_COLUMNS
static String[] columns(String card); static char[] types(String card); static CsvTable.Writer writer(String card, int capacity)
static String[] requiredHeader(String card); static List<String> missingHeader(String card, Map<String, String> header)
static boolean columnsMatch(String cardOrLaptopFile, CsvTable t)
static String fileName(String card, String yyyymmdd, int run)   // FL-01_20270103_2.csv (run from 1, unpadded)
static boolean matches(String card, String fileName); static String cardOf(String); static String dateOf(String)
static int runOf(String); static int nextRun(String card, String yyyymmdd, String[] existingNames)

// FieldLabKeys: every name of M2-PLAN.md 3.3 (nested classes Meta, Tx, Loop, Cpu, Limelight, Hive, Sd, Pinpoint),
// M2_SECTIONS, M2_SECTION_CARDS, RESERVED_SECTIONS, SCHEMA_VERSION = 1, FILE = "data/fieldlab.json", and the bins:
// COST 0.1 ms x 200; LOOP 1 ms x 200; SLOW 10 ms x 200; MM 1 mm x 50
```

Package `org.firstinspires.ftc.shared.bench` (`shared/bench/src/main/java`):

```java
interface Kernel { String id(); void setup(); long call(int i); int callsPerRun(); int warmupCalls(); long expectedChecksum(); }
K1Rk4Flight, K2Filter3, K3SurfaceLookup, K4MedianSlew, K5PlannerSearch, K6SurfaceBuild   // ids K1..K6
PathfinderKernel.find() /* "K7" */, PathfinderKernel.gridBuild() /* "K7grid" */
Kernels.IDS = {K1..K7, K7grid}; static Kernel[] all(); static Kernel byId(String); static boolean allocationFree(String id)
BenchRunner.AllocMeter { long threadAllocatedBytes(); /* < 0 = unknown */ }
static BenchRunner.Result run(Kernel k, int runs, AllocMeter meterOrNull)   // setup, warm-up, runs x callsPerRun
Result: id, callsPerRun, long[] runNs, long[] runBytes /* -1 without a meter */, long[] checksums, expectedChecksum
        int runs(); double nsPerCall(int r); double medianNsPerCall(); double spreadPct() /* (max - min) / median, % */
        boolean checksumsOk(); double minBytesPerCall()
static long checksum(Kernel k)
enum MixOp { BULK_CH, BULK_EH, I2C_PINPOINT, I2C_IMU, I2C_COLOR_V3, I2C_REV2M_STATUS, BATTERY_READ,
             WRITE_MOTOR_CH, WRITE_MOTOR_EH, WRITE_SERVO, WRITE_CR_SERVO; final String costKey /* txCostsMs key */ }
TxMix.EMPTY, QUIET, BUSY; static TxMix[] all(); static TxMix byName(String)
int ops(long loop, MixOp[] out /* length >= TxMix.MAX_OPS */)   // count; allocation-free; loops from 0
String name(); boolean sideThreads() /* BUSY */; int writesPerLoop()
static boolean frontPoll(long loop), imuRead(long loop), batteryRead(long loop)
FRONT_MOD 3, BATTERY_MOD 10, BATTERY_SLOT 1, IMU_MOD 25, IMU_SLOT 2, IMU_READS 2, MAX_OPS 24
```

Laptop kernel times (this machine, 3 runs; `QueenBee/TeamCode/build/reports/bench-laptop.json`): K1 21.9 us, K2 93 ns,
K3 63 ns, K4 5 ns, K5 3.0 us, K6 21.9 ms, K7 343 us (109 KB per call), K7grid 146 us (5.6 KB per call) per call; each
run about 90 to 105 ms.

The shared fixture: `shared/fieldmath/src/test/resources/fieldlab/full-fixture.json`, on the test class path as
`fieldlab/full-fixture.json` (`getClassLoader().getResourceAsStream`). Every M2 section and key, synthetic round values
(costs such as 2 ms, tag rows such as 400 mm, tag ids 30 to 45 of the manual), every distribution valid.

## Items for other packages

- `FieldLab/TeamCode/build.gradle` needs `../../shared/fieldmath/src/main/java` and `../../shared/bench/src/main/java`
  in `main.java.srcDirs` because FL-02 and FL-03 run `TxMix` and the kernels, and every card writes through
  `CardFormat`/`CsvTable` (M2-PLAN.md 4.1; FIELDLAB).
- `FieldLab` FL-03 needs to run all eight `Kernels.all()` (K7grid included) and write one FL-03 row per run
  (`kernel,run,calls,ns,bytes`) because `cpuFactor.k7.gridBuildMs` comes from K7grid's ns per call and
  `hubNsPerCall` holds K1 to K7 only (`FieldLabKeys.Cpu.KERNELS`) (FIELDLAB, ANALYZE).
- `FieldLab` FL-03 needs an `AllocMeter` built on the hub's own per-thread counter, or null (bytes written as -1),
  because `java.lang.management` does not exist on Android [VERIFY which ART counter FIELDLAB uses] (FIELDLAB).
- `FieldLab` FL-03 needs to show and record `Result.checksumsOk()` because a hub checksum unequal to the laptop's means
  the two did not run the same work [VERIFY on the first hub run; K7's checksum rounds anchors to whole inches to
  survive last-bit differences in Kinetic's `Math` calls] (FIELDLAB, ANALYZE).
- `FieldLab` FL-02 needs to execute `I2C_IMU` twice per paced IMU read (the angles, then the rate) because Queen Bee's
  `ImuIOHardware` counts two transactions (`TxMixSyncTest` checks it), and to write each `MixOp` with alternating
  values (0.05 / 0.06) so no layer skips a write (FIELDLAB).
- `FieldLab` cards need to allocate their `CsvTable.Writer` before the timed part with enough rows (FL-02: about
  60,000 loops per 10-minute mix, about 4 MB for 9 columns) because a full buffer drops rows (counted by `dropped()`)
  instead of growing (FIELDLAB).
- `Fl10Analyzer` needs to store `tapeCheckMm` and `Limelight.captureFormGapMs` as absolute values because a
  `Distribution` bins from 0 and a negative value counts in bin 0 (ANALYZE).
- `Fl01Analyzer`/`Fl16Analyzer` need the slow bins (`SLOW_BIN_MS` x `SLOW_BINS`) for `ehTimeout.*`, `i2cFail.*.ms`,
  `resetMs`, and `recalibrateMs`, and `MM_BIN` x `MM_BINS` for `tapeCheckMm`, because those are the bin rules
  `FieldLabKeys` defines beyond the plan's two (ANALYZE).
- `tools/qbdata/schema.py` `validate_fieldlab` needs the exact key set of `FieldLabKeys` (including the optional
  `txCostsMs.rev2mNote`, `i2cFail.<device>.{ms, reported}`, `idOrder` cells `redAud`/`redRear`/`blueAud`/`blueRear`, the
  `mount` keys, and turn-rate keys `"30"`, `"60"`, `"90"`, `"180"`) because the Java writer and the Python check must
  agree; `full-fixture.json` is the reference that must pass (ANALYZE).
- `FieldLabAnalyze` needs to round every number with `FieldLabJson.ms`/`ratio`/`mm` (the writer refuses a raw
  `double`) and to write the file only after `FieldLabWriter.replace` returns, printing `Result.report()`, because
  that is the G17 precision rule and the FL-01 two-day check (ANALYZE).
- SIM's fixtures (`QueenBee/TeamCode/src/test/resources/fieldlab/**`) need to be built from `full-fixture.json` with
  `FieldLabJson` and `FieldLabWriter` (not by calling `FullFixture`, which is package-private test code) because the
  full fixture's `loopPeriodMs.quiet` (p50 14 ms) is only roughly consistent with its own costs charged through
  `TxMix.QUIET` (about 14 ms at p50 on non-paced loops with floor 2 ms) (SIM).
- `sim/IoCostTable` and `sim/LoopPeriodSampler` can map a `MixOp` to its cost with `op.costKey` (a `txCostsMs` key)
  because `MixOp` carries it (SIM).
- `QueenBee/README.md` (phase B, SHARED) needs a package-table line for `shared/` (fieldmath, bench) and FieldLab.
- Any package's Java tests: a decimal written inside a string literal is read by `check_public.py` as inches (the
  closing double quote counts as the inch mark) and may match the local inventory; build such values from integers,
  for example `BigDecimal.valueOf(235, 2)` (all).

## Design gaps and choices (phase A)

| # | Plan | Choice | Why |
|---|---|---|---|
| A1 | K7 "reports grid build time, call time, and bytes per call separately" | Two kernel ids: `K7` (one whole `KineticPathfinder.find`, which builds its own grid) and `K7grid` (`buildGrid` alone) | A `Kernel` returns one timing per call; FL-03 and `BenchKernelsTest` time both the same way |
| A2 | K5 "432 sequences, 600 nodes" | Depth-first search with branching 6, 3, 8, 3: exactly 600 nodes and 432 leaves (asserted) | Matches both numbers |
| A3 | G3 call counts "about 100 ms per laptop run" | K1 4,000; K2 1,200,000; K3 1,500,000; K4 20,000,000; K5 33,000; K6 4; K7 300; K7grid 650; warm-up half a run | Measured here: 88 to 105 ms per run |
| A4 | QUIET "6 writes", BUSY "10 writes" | QUIET 4 CH motors, 1 EH motor, 1 servo; BUSY 4 CH, 2 EH, 2 servos, 2 CR servos [est] | Queen Bee's drive plus one or two mechanism outputs; the spare ports of G15 |
| A5 | QUIET's paced slots | The front status poll only; the range read is left out | A range read follows a ready status, which a synthetic loop cannot know; FL-01 times it |
| A6 | Paced IMU read | Two `I2C_IMU` ops | M1's `ImuIOHardware` counts two transactions (quaternion and rate) |
| A7 | `Distribution` bins | Values below 0 count in bin 0; `sample()` spreads the last bin from its edge to `max` | Bins start at 0 (plan 3.1); the overflow bin needs an upper end |
| A8 | Bin rules "cost 0.1 ms x 200, loop 1 ms x 200" | Added SLOW (10 ms x 200) and MM (1 mm x 50) | EH timeout, failed reads, and Pinpoint resets run past 20 ms; the tape check is in mm |
| A9 | `BenchRunner` bytes per call | An `AllocMeter` the caller supplies (laptop: ThreadMXBean by reflection; hub: FIELDLAB's) | `java.lang.management` is absent on Android |
| A10 | Spread | (max - min) / median of the runs' ns per call, percent; the median is nearest rank | One definition for FL-03's 10% [est] check |
| A11 | Kernel checksums | Pinned in `bench/Checksums`; every kernel uses IEEE arithmetic, `Math.sqrt`, and `StrictMath` only | The same bits on the hub and the laptop; `SharedPurityTest` bans `Math.sin` and the like in `shared/` |
| A12 | Card files | Run numbers start at 1, unpadded; FL-00 `present` and FL-15 `card` (the storage case) are text; FL-16 `value` is text; FL-10's laptop files have no `#` lines | The plan names the columns, not the types |
| A13 | `FieldLabWriter` into the one-line empty file | The new section goes inside `values` on its own lines at the key line's indent; every other byte kept | "keeps every other byte" (plan 3.1); the result is shown in `FieldLabWriterTest` |
| A14 | Extra tests | `CardFormatTest` (columns, names, header keys) and `FullFixtureTest` (the fixture equals its generator, `-PupdateGolden=full-fixture`) | The column lists are a contract for two packages; a generated fixture cannot drift |
| A15 | The `ArchitectureTest` rule | `noSharedBenchInTeamMain` (imports and full names) | Plan 1.1; M9's `QbHubBenchmark` revisits it |

## [VERIFY]

- The hub computes the same kernel checksums as the laptop (FL-03's first run).
- Every API `shared/*/src/main` uses exists on the Control Hub's Android level (`java.io`, `java.math`,
  `java.util.regex`; no `java.nio.file`, no `String.join`): the FieldLab build checks it.
- The QUIET and BUSY write splits [est] against Queen Bee's port map once M4 to M6 wire the mechanisms.
- The FL-02 buffer size on the hub heap (about 4 MB per mix).

## Phase B (after FIELDLAB, ANALYZE, SIM merge)

Apply the `docs/m2/handoffs-*.md` items addressed to SHARED files; full QueenBee and FieldLab builds and tests;
`sh tools/precheck`; `pin.py --check`; `emit.py --check`; `check_public.py`; skips down to 1; the protected folders and
`data/fieldlab.json` unchanged; the runbook checked against the built names; the `QueenBee/README.md` package table;
`docs/m2/M2-REPORT.md`.
