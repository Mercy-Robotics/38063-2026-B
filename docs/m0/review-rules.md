# M0 review: rules and robustness

Adversarial review of milestone M0 (re-layout and pin) as it stands uncommitted on top of BASE `4c411a8` (the staged and
unstaged diff, the new files, and [`M0-REPORT.md`](M0-REPORT.md)). Lens: house style, holds not toggles, loop budget and
zero allocation in match code, thread safety, the Kinetic roadmap rule, the IO seam, the public-ready rules, and test
quality. Review only: no code was edited. Date: 2026-12-14.

## Re-run results

| Check | Result |
|---|---|
| `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17) | BUILD SUCCESSFUL; 252 tests in 35 classes, 0 failures, 2 skipped (matches the report) |
| `python -m unittest discover -s tools/qbdata` / `-s tools/guards` | 59 OK / 15 OK |
| `python tools/qbdata/emit.py --check` | 8 generated files match `data/` |
| `python tools/kinetic/pin.py --check` | sha256 (127 files) and committed tree match; no file under `com/kinetic` in the diff |
| `python tools/guards/check_public.py` | 2 findings (the two files of B1) |

What holds up: no edit to the Kinetic copy; no SDK hardware import outside `io/hardware` and `opmodes`; no Kinetic input
read outside tuning and beta; nothing left under `teamcode/queenbee/`; the M0 shells move nothing in INIT, zero no gyro,
and set no start pose (AUTO-SPIN.md 8 items that touch INIT); `QbAuto.stop()` never clears competition mode; the shovel is
FLOWER only everywhere (`QbConfig.Shovel.FLOWER_ONLY`, no floor pose in `ClearanceMap`, no "scoop" anywhere in team code,
data, or tools); no email address, local user path, or person name in an M0 file. `RobotGeometry` and `FieldFrames` write
into caller-owned arrays and use `StrictMath`.

## Problems

Severity: **blocker** = fix before the M0 commit; **major** = fix in M0 or before the first consumer lands, a rule or
safety claim is wrong; **minor** = fix when convenient, tracked.

### B1 (blocker): 33 MB of generated files are staged as NEW files, not pre-existing ones

- Evidence: `git ls-files -s` lists the endgame FLOWER planner's scenario table (24,000,463 bytes) and capacity
  results (8,895,023 bytes) in the index; `git cat-file -e` on the table in HEAD fails ("exists on disk, but not in
  'HEAD'"). (2026-12-14: the whole planner is kept off the public repo.) `M0-REPORT.md:41` calls
  them "both pre-existing design files over 5 MB" and `M0-REPORT.md:111-114` leaves them as an open decision after the
  commit.
- Failure: the suggested M0 commits (M0-PLAN.md 9) sweep them into history. Untracking them later (option a) does not
  remove 33 MB from history; only a history rewrite would, and the rules forbid that. Meanwhile `check_public.py`, the
  `pre-push` hook (every push blocked), and the CI `guard` job stay red, and because `build-test` has `needs: guard`
  (`.github/workflows/ci.yml:56`) CI gives no unit-test result at all.
- Fix: decide before any commit. Recommended (the report's option a): `git restore --staged` (or `git rm --cached`) both
  files, add them to `.gitignore` next to their generator scripts, keep the scripts and the summaries tracked, re-run
  `check_public.py` until clean. Correct the report's "pre-existing" wording.

### M1 (major): `ClearanceMap.allowed` fails OPEN on NaN

- Evidence: `config/generated/ClearanceMap.java:326-362`. `lo`/`hi` use `Math.round(NaN)` = 0 and `(int) Math.floor(NaN)`
  = 0, so a NaN lift, turret, or hood maps to grid index 0 (lift on its lower stop, turret -200 deg, hood 45 deg). The
  class doc says it "fails closed" (line 15). Probe against the built class:
  `allowed(0.10, 0, 60 deg, INSERT, CLOSED)` = false, but `allowed(NaN, 0, 60 deg, INSERT, CLOSED)` = **true**.
  A null `Shovel` or `Visor` throws a NullPointerException.
- Failure: a lift encoder fault that produces NaN (the AUTO-SPIN NaN class of bug, C5) lets the clearance check approve
  a shovel deploy with the lift raised, the exact case rule CI-1 exists to stop. No consumer in M0, but M5's
  `ClearanceClamp` will trust this function as the safety interlock.
- Fix (in the `emit.py` template, then regenerate): return false at the top unless all three doubles are finite and both
  enums are non-null; add `ClearanceMapTest` cases for NaN, +/-Infinity, and null on each axis.

### M2 (major): `ClearanceMap` allocates on every check despite "No allocation"

- Evidence: `config/generated/ClearanceMap.java:305-306`: `cellIndex` calls `Shovel.values().length` and
  `Visor.values().length`; each `values()` returns a fresh clone of the enum array. `allowed` checks up to 8 cells, so up
  to 16 array allocations per call. The class doc (line 16) and the method doc (line 324) say "No allocation"; ZeroAllocTest
  (TEST-PLAN.md 3.6) will fail on it once the clamp runs in the loop.
- Fix (template): use the existing `SHOVEL_COUNT` and `VISOR_COUNT` constants (lines 319-320) in `cellIndex`, declared
  above it.

### M3 (major): `TuningCeilingsTest` claims a guarantee that live tuning can still break

- Evidence: `config/TuningCeilingsTest.java:19-22` says "no live tune can ask for more than the CAD or the user allows",
  and the report repeats it (`M0-REPORT.md:21-23`). But:
  - `QbTuning.DriveAccel.FULL_POWER_SPEED_MPS` (`config/QbTuning.java:114-115`) has range 0.5 to 3 m/s; the allowed power
    step is `cap x g x dt / FULL_POWER_SPEED_MPS` (`drive/AccelLimiter.java:45`). A tune to 0.5 against a real 1.6 m/s
    lets the robot accelerate about 3.2 times the cap: about 1.05 g lift down against the user's 0.328 g ceiling.
  - `QbTuning.DriveAccel.ENABLED` (`config/QbTuning.java:99`; read at `drive/AccelLimiter.java:61`) turns the cap off. Saved
    tunables apply in competition mode too (pinned `com/kinetic/Kinetic.java:1587-1590`: "Works in competition mode
    too"), and the design allows only `DISABLE_` flags to stay saved (ARCHITECTURE.md 9: the pit switch-off rule), so a
    bench-saved `ENABLED = false` is not in the red list the drive coach reads aloud.
  - The shot-table range 0 to 6000 (`config/QbTuning.java:546-580`) applies to every element, so the hood column can be
    live-tuned far outside 45 to 80 deg.
- Fix: give `FULL_POWER_SPEED_MPS` a floor at the computed loaded free speed (from `QbConfig` motor rpm and wheel
  diameter) or make it a `static final` VERIFY value; add a test that the largest cap divided by the smallest allowed
  `FULL_POWER_SPEED_MPS` stays at or under each ceiling. Rename `ENABLED` to `DISABLE_ACCEL_CAP` (default false) so the
  INIT report and the pre-match check show it in red, or make it `static final`. Narrow the claim in the test's Javadoc
  to what it checks until the array ranges are per-column.

### M4 (major): 38 files under `docs/design/` are staged, against the report and N27

- Evidence: `git status --short -- docs/design` shows 38 staged entries (810,952 inserted lines, B1 included);
  `git diff --cached --stat` shows `ARCHITECTURE.md` (301 lines) and `LOCALIZATION.md` (12 lines) staged against HEAD,
  with another layer of unstaged edits on top (`MM`). `M0-REPORT.md:104-106` says "No file under `docs/design/` is changed
  by M0" and `M0-NOTES.md` N27 says those two index entries "were put back to the BASE blobs". M0-PLAN.md 9 has no commit
  for design files.
- Failure: the main session's M0 commits would carry the Docs-phase design changes (and B1) under M0 keywords, and the
  N27 statement misleads about what the index holds.
- Fix: the main session confirms these are the Docs-phase output and commits them as their own `DOCS:` commit (without
  the B1 files), leaves the other run's unstaged layer out, and the report and N27 are corrected to say what is staged.

### m1 (minor): `MatchDefaultsTest` misses mutable `static final` containers

- Evidence: `arch/MatchDefaultsTest.java:79` flags only non-final statics. `game/FieldPoints.java:63`
  `public static final double[][] FLOWER_CENTERS_IN` can be written by any class and carries into the next OpMode, the
  exact leak the test exists for. `allClasses()` (lines 104-105) loads only the class named after each file, so a second
  top-level class in a file is never scanned.
- Fix: also flag non-private `static final` arrays and collections (allowlist entry or an accessor over a private
  array); make `FLOWER_CENTERS_IN` private with an accessor when `FieldPoints` adapts.

### m2 (minor): `ArchitectureTest` scanners have holes

- Evidence: `arch/ArchitectureTest.java:78-79`: the `(?<![\w.])` lookbehind lets `new java.util.HashMap<>()` and
  `java.lang.Math.sin(x)` through; `IdentityHashMap`, `Hashtable`, and `ConcurrentHashMap` iteration are not banned;
  `Math.sinh cosh tanh log10 log1p expm1` are not banned (same determinism reason as `sin`); `ThreadLocalRandom`,
  `SplittableRandom`, `Instant.now()`, and `SystemClock` are not banned; line 76 catches only `new Random()` with empty
  parentheses. `kineticInputsOnlyInTuning` (line 86-87) misses `import static com.kinetic.Kinetic.number;` then
  `number(...)`.
- Fix: widen the patterns, and add each case to `bannedCallsScannerCatchesEachBannedCall`.

### m3 (minor): no `GapAdapterHeaderTest` yet (Kinetic roadmap rule)

- Evidence: TEST-PLAN.md 4.1 lists it; M0 has `ioTriplets` as a vacuous rule "so M1 cannot skip it" but not this one.
  The first `kinetic/gaps` thin adapter lands in M1.
- Fix: add it now (vacuous: every class in `kinetic/gaps` starts with `KINETIC-GAP <id>:` and a removal condition, and
  names its request in `kinetic-requests.md`).

### m4 (minor): retired swing-rake tunables are still live

- Evidence: `config/QbTuning.java:608, 615, 617` (`Flower.FAR_STOP_CMD_DEG`, `BOLT_IN_POS`, `BOLT_OUT_POS`) and `611`
  (`PULL_END_DEG`) have no reader in team code (`grep -w`); M0-PLAN.md 3.3 says fields used only by deleted classes are
  removed. `KineticSetup` registers them, so the tuning page shows a mechanism that no longer exists, and a value saved
  there breaks the empty-snapshot rule.
- Fix: delete the four; the rest of `Flower` goes when `SoftLimits` and `ContactAnchors` adapt to shovel v2.

### m5 (minor): carried controls contradict "holds, not toggles" and the 2026-12-12 controls decision

- Evidence: `config/Controls.java:50-58` (FLOWER press "again: POLLEN", MANUAL "again: back to the last mode",
  `VISION_OVERRIDE_BUTTON` "toggle") and `teleop/ModeSelector.java:6-8` are toggles outside the two approved exceptions
  (Menu and the picker select press; PORT-MAP.md 6.1 says mode changes are 1 s holds). `Controls.java:20-35` still says
  "Either gamepad" for intake and indexer jobs (gamepad 1 only since 2026-12-12). `config/ControlSheet.java` (no
  `retireIn`) publishes the same table. Nothing runs them in M0.
- Fix: one header line on `Controls`, `ModeSelector`, and `ControlSheet`: "SUPERSEDED by PORT-MAP.md 6; do not wire; M5
  `Bindings` replaces it", so no student wires them before M5; `BindingsTest` in M5 lists the exceptions.

### m6 (minor): kept production code lost its tests

- Evidence: `shot/ShotTable` stays (retireIn M4, used by `shot/ShotSelector`) but its 7 `ShotTableTest` cases were
  deleted; `superstructure/LiftLogic.java:34, 85-160` still has the HOMING state and the timeout-to-FAULT path, and
  `LiftLogicTest` has no HOMING or FAULT case since `LiftHomingTest` retired. M0-PLAN.md 3.1 rule 3: tests travel with
  their class.
- Fix: restore the `ShotTableTest` interpolation and clamp cases (behavior, not the estimated rows) and the homing
  timeout-to-FAULT cases until each class adapts or retires (report open decision 3).

### m7 (minor): CI logs will hold the commit email address

- Evidence: `tools/guards/check_authors.py:50` prints every address in `--report` mode, and CI runs it on each push
  (`.github/workflows/ci.yml:44`); the report says one non-noreply address is listed. Actions logs are readable now that
  the repo is public.
- Fix: in `--report` mode print the count and a masked form (for example the domain only).

### m8 (minor): the extract allowlist can be walked out of with `..`

- Evidence: `tools/qbdata/extract.py:31-75`: `fnmatch`'s `*` matches `/` and `..`, so
  `cad/test/layout/../../proposal/h/field/field_official.json` passes the allowlist and misses the blocklist (verified:
  `check_path` returns without error), defeating check C3 for a manifest typo or a bad edit.
- Fix: refuse absolute paths and any `..` segment (compare against `posixpath.normpath`), and match the blocklist on the
  normalized path and on the basename.

### m9 (minor): guard gaps

- Evidence: `tools/guards/check_public.py:135` never text-scans a file over 5 MB, so the 24 MB CSV was never checked for
  addresses or paths. `tools/guards/pre-push:5` calls `python` only; on a machine with only `python3` every push fails
  with the "found files that must not be pushed" message.
- Fix: stream-scan large text files line by line; use the `python`/`python3` fallback from `tools/precheck`.

### m10 (minor): live tunables have no thread seam yet

- Evidence: `kinetic/KineticSetup.java:128` registers `QbTuning`; Kinetic writes its plain static fields from its server
  thread. The `double[][]` shot tables are `whileRunning` true by default (`config/QbTuning.java:546-580`), so a row can
  change while a reader interpolates. `TuningShadow` (G23, BUILD) is not in M0. No loop reads them in M0.
- Fix: `TuningShadow` (copy at a loop boundary) before any M1 loop reads `QbTuning`; until then mark the array tunables
  `whileRunning = false`.

### m11 (minor): a second home for the field size

- Evidence: `game/FieldPoints.java:18` `SIZE_IN` is a numeric literal next to `FieldFrames.SIZE_IN` (from
  `FieldConfig.FIELD_SIZE_M`); `config/QbTuning.java:35` still says "Pedro, 0 to 144", and `Wall.TRANSPARENT_ZONES_IN`
  allows up to 144 in (line 834).
- Fix: `FieldPoints.SIZE_IN = FieldFrames.SIZE_IN`; correct the comment; range max to the field size.

### m12 (minor): `precheck` skips the APK build that CI runs

- Evidence: `tools/precheck:37` runs only `:TeamCode:testDebugUnitTest`; CI runs `:TeamCode:assembleDebug` too
  (`.github/workflows/ci.yml:72`). A dex or resource failure passes precheck and fails after the push.
- Fix: add `:TeamCode:assembleDebug` to the precheck step.

### Nits

- `QbTeleOp.java:29-31` and `QbAuto.java:71-73` add a telemetry line every loop (the SDK allocates a line object per
  call); add it once in `init()` with `telemetry.setAutoClear(false)`.
- `TeamCode/build.gradle:32` passes `qb.timing`, but no test reads it yet (no loop-budget test exists before the sim);
  fine for M0, note it so M1 wires it.
- `KineticSetup.java:126` sets the latch before the calls, so a failed registration is never retried; acceptable while
  every Kinetic call is no-throw.
