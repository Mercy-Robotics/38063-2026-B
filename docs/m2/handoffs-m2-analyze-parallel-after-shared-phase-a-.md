# M2 handoffs: ANALYZE

BASE: `411362355e8ff79f585ef47fa0325130acdaea99` (a `git stash create` of `main` at `343be98` with `docs/m2/` staged).
SHARED phase A was still running when this package started (its worktree had no `shared/` yet), so BASE does not hold
SHARED's files. ANALYZE was built and tested against SHARED phase A's work-in-progress files (`Stats`, `Distribution`,
`FieldLabJson`, `FieldLabData`, `FieldLabWriter`, `CsvTable`, `CardFormat`, `FieldLabKeys`) by copying them into this
worktree for the build only; the copies are removed again, so `git diff --cached BASE` holds ANALYZE's files only.
Merge SHARED phase A first, then this diff. Checked against SHARED phase A as staged (38 files, its worktree's
`git diff --cached`): the full Gradle gate ran 649 tests, 0 failures, 2 skipped, including `SharedPurityTest` (the analyze
code uses `StrictMath` and insertion- or sorted-order collections only), and `schema.py` passes SHARED's
`full-fixture.json`.

## Files (ANALYZE only)

- `shared/fieldmath/src/main/java/org/firstinspires/ftc/shared/fieldmath/analyze/`: `FieldLabAnalyze` (the command),
  `CardAnalyzer` (base and context), `CardRun` (one raw file with its SHA-256), `Fl01Analyzer`, `Fl02Analyzer`,
  `Fl03Analyzer`, `Fl09Analyzer`, `Fl10Analyzer`, `Fl15Analyzer`, `Fl16Analyzer`, `TagSolve`.
- `shared/fieldmath/src/test/java/.../analyze/`: `FieldLabAnalyzeTest` (11), `TagSolveTest` (7).
- `shared/fieldmath/src/test/resources/fieldlab/cards/FL-xx/`: synthetic card files (round numbers). FL-10's card file
  is made by the test from `TagSolve.cameraSpace` (its camera-space decimals trip `check_public.py`'s inventory match);
  its three tape-sheet files are committed.
- `tools/fieldlab/analyze.py`, `hub_snapshot.py`, `test_analyze_cli.py` (5; 3 skip without JDK 17 in `JAVA_HOME` or
  without SHARED's sources), `test_hub_snapshot.py` (10, fake adb).
- `tools/qbdata/schema.py` (`validate_fieldlab`), `emit.py` (`fieldlab_rows`), `test_schema.py` (+12 fieldlab cases),
  `test_emit_fieldlab.py` (5). `data/fieldlab.json` unchanged.

## Handoffs (other packages' files)

- `shared/fieldmath/.../CardFormat.java` (SHARED) needs the card-row vocabulary ANALYZE reads as constants, because
  FIELDLAB writes these strings and ANALYZE parses them, and today only the Javadoc of each analyzer states them:
  FL-01 `kind` values are the `FieldLabKeys.Tx` keys (`cost` rows: `Tx.KINDS`; `rev2mGap`: `Tx.REV2M_GAPS`; `ehTimeout`:
  `bulk`, `setPower`, `reconnect`, and `sideThreadStallsCH` with `note` true or false; `i2cFail`: `Tx.FAIL_DEVICES` with
  `note` one of `Tx.REPORTED`; `flag`: `overCurrentBitInBulk` with `note` true or false, or `rev2mNote` with the reason
  in `note`). FL-02 `mix` is `EMPTY`, `QUIET`, `BUSY` (any case) with `variant` `laptop` or `competition`, and the
  first-two-seconds card writes `mix` `FIRST_TWO_S` with `variant` `warm` or `cold` (`Fl02Analyzer.FIRST_TWO_S_MIX`).
  FL-03 writes K7's grid build as a row with `kernel` `K7grid`, `calls` 1 (`Fl03Analyzer.K7_GRID`); `ns` is the whole
  run's time and `bytes` the run's allocation. FL-09 writes one row per tag per read, and a read with no tag as one row
  with `valid` 0 and empty `id`, `txDeg`, `tyDeg`; parts `a`, `c`, `d`. FL-15's `card` column is the storage case
  (`good` or `slow`), `fsyncNs` 0 unless the 1 s fsync followed that write. FL-16 `key` is the `FieldLabKeys.Pinpoint`
  key it feeds (`firmware`, `crcOn`, `resetMs` and `recalibrateMs` in ms, the answer keys with their answer words,
  `turnDuringZeroDegPerDeg`, and `s30`, `s150` for the IMU drift in deg).
- `FieldLab/**` card OpModes (FIELDLAB) need to write exactly the vocabulary above, because `FieldLabAnalyzeTest`'s
  fixtures pin it; a `CardFileTest` row check against the constants would catch drift.
- `docs/m2/FIELDLAB-RUNBOOK.md` 5.2 (SHARED phase B) needs poses facing the **lowered** CELL in each state (for example
  3 poses on the other side of the HIVE), because the 12 raised-CELL poses never see a lowered CELL's tags, so
  `rowFit.tagRowDown` cannot be measured; until then FL-10 writes `tagRowUp` and `offsetAlong` only and
  `hive.tagRowDown` keeps its [MEASURE] default (warned by the analyzer).
- `docs/m2/FIELDLAB-RUNBOOK.md` 5.2 (SHARED phase B) needs "up" defined as the lens height **above the tile** (the
  robot reference point is on the tile under the middle of the four wheel centers), because `TagSolve` puts tag `zMm`
  above the tile with that reference.
- `docs/m2/FIELDLAB-RUNBOOK.md` 7 (SHARED phase B) needs the line `$env:JAVA_HOME = "C:\Program Files\Eclipse
  Adoptium\jdk-17.0.19.10-hotspot"` (or the bash equivalent) before `analyze.py`, because `analyze.py` finds JDK 17 only
  through `JAVA_HOME` or a JDK 17 `javac` on the PATH (this laptop's default `JAVA_HOME` and PATH point at other JDKs).
- `docs/m2/FIELDLAB-RUNBOOK.md` 4 (SHARED phase B) may add that `pull-cards` also copies every Kinetic file that is new
  or changed since the `before` backup into `cards/kinetic-session/` (it finds `../before/snapshot.json` by itself, or
  `--before <folder>`).
- `tools/precheck` and `.github/workflows/ci.yml` (FIELDLAB) need `python -m unittest discover -s tools/fieldlab -p
  "test_*.py"` guarded by `[ -d tools/fieldlab ]` (M2-PLAN.md 5.3; already assigned to FIELDLAB).
- `.gitignore` (FIELDLAB) already ignores `build/` (`analyze.py` compiles into `build/fieldlab-analyze/`); no change.

## Design gaps and the choices made

- **Partial `rowFit` (M2-PLAN.md 3.3 and 5.2 say three values).** `schema.py` accepts any non-empty subset of
  `tagRowUp`, `tagRowDown`, `offsetAlong`; `emit.py` replaces only the keys present. Reason: the runbook's poses cannot
  see a lowered CELL (above). A full `rowFit` behaves exactly as the plan says (`test_emit_fieldlab.py`).
- **Row fit by CELL side.** A tag's CELL is the sign of its solved `y` (audience side below 0); it is "up" when its
  CELL is the raised one of the state (`audUp`: audience). `outMm` is `|y|`. `offsetAlong` averages every row of
  exactly 4 tags; the left-right asymmetry is printed, not stored (`FieldLabKeys.Hive` has no key for it).
- **`TagSolve` observability.** The runbook's poses all face the HIVE squarely, so the mount's forward and left offsets
  shift every view of a tag equally and cannot be solved from the spread; the solve inverts the normal matrix on its
  well-conditioned eigenvectors only, keeps the taped value for an unseen direction, and prints "taped, not
  observable". The tape check then catches a wrong offset. Varying the heading by about 20 deg between poses makes
  them observable (`TagSolveTest`).
- **FL-01 two-day repeat.** Every file is pooled into the stored distributions; each later day's p50 is compared with
  the first day's, and every p50 with the section already in `fieldlab.json` (both over 20% [est]).
- **FL-02 spikes** pool both variants, each against its own QUIET p50; `firstTwoS` takes every `FIRST_TWO_S` row.
- **FL-09 bearing noise** is the standard deviation of the second difference of `txDeg` over consecutive new frames
  divided by the square root of 1.5 (a steady turn cancels; white noise remains). `captureFormGapMs` uses 0.1 ms bins
  (the cost bins), the latencies 1 ms bins.
- **FL-15 stalls** count writes and fsyncs over 20 ms per minute of the run's own time span.
- **`analyze.py --dry-run`** passes a hidden `--preview <temp file>` to `FieldLabAnalyze` so `schema.py` checks the
  would-be file without writing `data/fieldlab.json`.
- **`hub_snapshot.py`** keeps times in whole seconds (`stat -c %Y`) and restores them with `touch -d @<seconds>`; it
  removes `FieldLab.xml` only when the backup did not hold one; `check` lists extra, missing, changed-contents, and
  changed-time files and the flag file's presence.
- **Pre-existing, not ANALYZE:** `tools/qbdata/test_extract.py` `test_the_snapshot_read_equals_the_committed_data`
  fails in `main` too (it reads the live CAD, which other runs are editing).

## [VERIFY]

- `TagSolve.LL_CAMERA_TO_LENS`: Limelight camera space taken as x right, y down, z out of the lens. The FL-10 tape check
  (10 mm [est]) catches a wrong convention.
- `TagSolve.TAG_NORMAL_AT_ZERO` and the `Rz(yaw) Ry(pitch) Rx(roll)` order of the target's camera-space angles (only
  `normalPitchDeg` uses them).
- `hub_snapshot.py`: toybox `touch -d @<seconds>` on the Control Hub; where Kinetic keeps any on-hub recording (the
  `pull-cards` session copy takes every new or changed file under `/sdcard/FIRST/kinetic/`).
- The [est] limits: FL-01 repeat 20%, FL-03 spread 10%, FL-02 spike threshold 8 ms, overrun 40 ms and GC nearness 50
  ms, FL-10 tape limit 10 mm, the `TagSolve` outlier cutoff (10 mm or 3 median distances), FL-15 stall 20 ms.
