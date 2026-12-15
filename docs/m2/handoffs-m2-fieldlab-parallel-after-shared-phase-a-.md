# M2 FIELDLAB handoff (parallel, after SHARED phase A)

BASE: `4bc5aee547eb76f97966ce61c1bce6b2a7f229ee`. This is `git stash create` on main 343be98 with `docs/m2` staged.
The diff to integrate is `git diff --cached --binary 4bc5aee547eb76f97966ce61c1bce6b2a7f229ee`.

## Depends on SHARED phase A (not in this diff)

SHARED phase A was not committed when this package started. It was written in the sibling worktree
`.worktrees/m2-shared-phase-a-serial-first-phase-b-serial-last-`. FieldLab compiles against its `shared/fieldmath`
and `shared/bench` through `main.java.srcDirs`. The APIs used:
- `CsvTable` and `CsvTable.Writer`
- `CardFormat`: cards, columns, types, header keys, `writer`, `nextRun`, `fileName`
- `FieldLabKeys`: `Tx`, `Loop`, `Hive`, `Sd`, `Pinpoint`
- `Kernel`, `Kernels`, `BenchRunner`, `TxMix`, `MixOp`, `K5PlannerSearch`, `PathfinderKernel.find()`

For the gates, the sibling's `shared/` was copied into this worktree, then deleted before `git add -A`. So this diff
holds no `shared/` files, and the FieldLab build needs SHARED phase A applied first. If SHARED renames any of these,
FieldLab's compile errors will name the call sites.

## Items for other packages

Each line follows the pattern "file needs change because reason". They are copied in `docs/m2/handoffs-fieldlab.md`.

- `shared/fieldmath/.../FieldLabKeys.java` needs constants for FieldLab's extra row names. The full list is in
  `handoffs-fieldlab.md`: FL-01 `chBaseline`, `chSideProbe`, `sideProbeCalls`, `bulkCHRef`, `isOverCurrentAfterBulk`,
  `changed`; FL-02 `FIRST2S`; the FL-16 extra keys. The reason: FieldLab writes them as literals today, and ANALYZE
  should not copy strings.
- `tools/fieldlab/` (ANALYZE) needs to follow the row conventions in `FieldLab/README.md`, because the card files carry
  them:
  - FL-01: one file per step, and `i=-1` with note `absent` for a missing device.
  - FL-02 First Two Seconds: `FIRST2S` rows.
  - FL-09: part labels `c1`, `c2`, `c4`.
  - FL-10: a single `poses` file, rewritten after every pose.
  - FL-15: one file per size, with the header `recordBytes`.
  - FL-16: the extra keys.
- `tools/fieldlab/hub_snapshot.py` needs `pull-cards` to copy only `FL-*.csv`, because a crash during FL-15 can leave
  `fl15-scratch-*.bin` in the card folder.
- `docs/m2/FIELDLAB-RUNBOOK.md` (SHARED phase B) needs the D-pad details for FL-01's next step, FL-09's part and
  pipeline, FL-10's pipeline in INIT, and the FL-16 step 6 flow, because the runbook leaves them out. The details are in
  `handoffs-fieldlab.md`.
- The QueenBee package needs no change. `KineticManifestTest.fieldLabPinMatches` now runs and passes.

## What was built

- `FieldLab/`, a Gradle root copied from `QueenBee/`: build files, the wrapper, `FtcRobotController/`,
  `libs/ftc.debug.keystore`, and the manifest and res.
  - `TeamCode/build.gradle` has the namespace `org.firstinspires.ftc.teamcode` and the shared srcDirs, with
    JUnit 4.13.2 and no `kinetic.gradle`.
  - A `fieldLabBuildInfo` task generates `FieldLabBuild.COMMIT` (the short hash, plus `-dirty` for uncommitted
    changes), which goes into the `fieldlab` header.
  - The Kinetic copy was made by `pin.py --copy-fieldlab` (127 files), and `kinetic.pin` equals QueenBee's.
  - Also `README.md` and `robot-config/FieldLab.xml`.
- `tools/kinetic/pin.py`: `--copy-fieldlab` mirrors the copy, removes only extra files inside FieldLab's copy, and
  writes the pin. `--check` now also checks FieldLab's pin and copy digest.
- `tools/guards/check_public.py`: FieldLab's Kinetic copy skips the number check for each file that is byte-equal to
  its QueenBee twin, in working, staged, and commit scans. A file that differs gives a warning, never a failure. Four
  new tests are in `test_check_public.py`.
- `.github/workflows/ci.yml` and `tools/precheck`: the FieldLab build and unit tests, plus `tools/fieldlab` unittest,
  guarded by `[ -d tools/fieldlab ]`.
- `.gitignore`: `!FieldLab/libs/ftc.debug.keystore` and `fieldlab-runs/`.
- Classes:
  - `FieldLabGuard`, `FieldLabScreen`, `Devices`
  - `StillCheck`, `HeadingCheck`, `PinpointReadGuard`
  - `CardFile`, with `save` for FL-10, and `SdWriterCopy`
  - `FieldLabOpMode`, the iterative base: the guard on gamepad1, zero power on every stop, the screen at 5 Hz, and the
    Pinpoint and IMU lines in INIT
  - helpers `MixRunner`, `LoopRecorder`, `ThreadFacts`, `LimelightFrames`
- OpModes: FL-00 Session Info, FL-01 Hub Costs, FL-02 Loop Histogram, FL-02 First Two Seconds, FL-03 CPU Factor,
  FL-09 Limelight Latency, FL-10 HIVE Tags, FL-15 SD Stall, FL-16 Pinpoint Facts.
- Tests (48):
  - FieldLabGuardTest 16
  - StillCheckTest 6
  - HeadingCheckTest 6
  - PinpointReadGuardTest 3
  - CardFileTest 5
  - FieldLabOpModesTest 7
  - FieldLabManifestTest 2
  - SdWriterCopyTest 3

## Design gaps and choices (not in M2-PLAN)

- **FL-02 First Two Seconds is a Read card.** Its QUIET mix writes go to the spare ports only. The CH motor writes go
  to the CH spare CR servo, so nothing moves and no countdown delays the first loop. The write count per loop is
  QUIET's.
- **FL-01 over-current bit.** No API says whether `isOverCurrent()` is served from the bulk data, so it is inferred
  from timing: it counts as in the bulk data when it costs under a quarter of a bulk read [est]. The EH side-thread
  stall verdict is CH bulk p50 above 2 times the baseline [est].
- **FL-01 timing** runs in 15 ms slices per loop() [est], so the OpMode never blocks for long.
- **FL-02 GC counters.** They are read with `Debug.getRuntimeStat` each loop. That allocates a little, the same in
  every mix.
- **FL-02 BUSY worker.** It runs K5 and K7 as one kernel call each per period. The worker priority is
  NORM_PRIORITY - 1.
- **FL-03 allocation meter.** It uses `Debug.getThreadAllocSize`, which is deprecated. When the runtime does not count,
  the meter is null and bytes are -1.
- **FL-09 part d.**
  - The turn direction and gain come from a 0.15-power, 0.5 s probe on the hub IMU. The card stops if the robot turns
    under 5 deg/s [est].
  - Rate control is feed-forward plus 0.5 times the rate error [est], within the 0.4 clamp.
  - The Pinpoint is referenced to the IMU only after 1 s still. Then every loop checks HeadingCheck and
    PinpointReadGuard.
- **FL-16.**
  - Steps 3 and 4 use synthetic test values: 90 deg heading and 100 mm X. Tolerances are 5 deg and 5 mm [est].
  - Step 5 uses synthetic offsets, which the Pinpoint keeps until its next power cycle.
  - Step 7 turns CRC on again, because step 5's power cycle may have reset it.
  - Step 6 has a 3 s hand window [est].
- **FL-10.** The pose number advances by itself after each pose, from 12 back to 1. The file is rewritten after every
  pose.
- **Kinetic.** FieldLab has no `kinetic.gradle`, so it has no source snapshot asset. The server starts through
  `KineticHooks` (the `OnCreateEventLoop` annotation) and does not need it.

## [VERIFY]

- The spare ports are free: EH motor 2, CH servo 2, CH servo 3.
- The bracket sensors are on hand: `flColor` on CH I2C bus 1, `flRev2m` on CH I2C bus 2.
- The `limelight` Ethernet entry in `FieldLab.xml`; rescan it if it does not connect.
- The hub IMU orientation in `Devices`: logo UP, USB FORWARD.
- All four drive motors FORWARD makes the same power a turn in place. FL-09 probes this before it turns.
- The team's AprilTag (36h11) pipeline index; the default is 0.
- The debug-keystore install over the team app (G13).
- FL-10's camera-space axis convention (the tape check catches it).
- The FL-01 REV 2m register numbers. The status is 0x13 and the range is at 0x14+10 (the VL53L0X map). They are
  checked by the step's own `rev2mNote` row.
- The `[est]` thresholds above.
