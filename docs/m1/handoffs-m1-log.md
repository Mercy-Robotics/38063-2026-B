# M1 handoffs: LOG (phase A)

- BASE: `af4d5bd66834f0cf4a42d028dec1c49d2b52c297` (the `git stash create` snapshot of main with the M0 work staged; same
  tree as SEAM's base).
- Worktree: `.worktrees/m1-log` (the path M1-PLAN.md names). The longer workflow name failed with "Filename too long"
  on Windows and git removed the failed registration itself.
- Status: phase A done and green; phase B (ReplayHarness, golden `g00-m1-square.wpilog`, ReplayParityTest,
  DeterminismTest, FieldTruthEntryTest, ZeroAllocTest, `pedro-alloc.json`, `kinetic-alloc.json`, `M1-NOTES.md`) waits for
  HARDWARE and SIM to merge into main.

## SEAM files in this worktree (compile only, not LOG's)

SEAM was still writing its contracts when LOG started, so these SEAM drafts were copied in from the SEAM worktree only so
that LOG compiles. They are unstaged and are not part of LOG's diff; INTEGRATE must apply SEAM first:
`core/{Alerts, Clock, DtGuard, Faults, HealthReport, IntentSource, KineticPort, LoopContext, LoopSection, LoopTimer,
MonotonicClock, NanoSource, PhaseGuard, TxCounter, TxKind}.java`, every SEAM `io/*.java` (IOs, Inputs and Outputs
classes, `Inputs`, `Outputs`, `Parts`, `OutputCache`, `SlowWriteQueue`, `I2cSchedule`, `LinkWatch`, `TimingInputs`,
`TuningInputs`, `WorkerInputs`), `logging/{LogRecord, InputRecorder}.java`. LOG depends on `Parts.replaysExtras()` and
`Parts.readExtras(...)` from SEAM's `Parts`.

## Handoff lines (files LOG does not own)

- `Robot.java` (SEAM) needs nothing for the readable pose: the wiring calls `InputLog.setPoseSource(...)` with a
  `PoseSource` that reads `RobotState.{poseValid, xM, yM, headingRad}`, because `logging` is pure and cannot import the
  root package's `RobotState`.
- The match-program wiring (M5, M6; `Robot.create` per `RobotHooks`) needs `log.attachAlerts(robot.alerts())` after the
  `Robot` is built, because `Robot` makes its own `Alerts` after its hooks, and `LOG_OFF` and `LOG_DROP` must reach the
  driver station.
- `io/hardware` or `kinetic` (HARDWARE) needs a `LogWriterThread.TextChannel` that writes `RobotLog.ii(tag, text)` for the
  `QB-AUTO` lines, because `logging` is pure and may not import the SDK.
- The match-program wiring needs a `LogWriterThread.FileSink` under `LogWriterThread.ROBOT_LOG_DIR`
  (`/sdcard/FIRST/queenbee/logs`) with a file name of start time plus mode, and `LogMetadata.buildHash` read from the
  generated `kinetic/build.json` (or the BuildConfig), because LOG only owns the pure parts.
- `sim/**` (SIM) needs `InputLog.setTruthSource(...)` fed from the sim's true pose, because `/Field/Truth` is written only
  in SIM worlds (`LogSchema.standard(World.SIM)`); robot code never reads it.
- `tools/kinetic/pin.py` (or the re-pin procedure) needs to update `LogMetadata.KINETIC_PIN` at every re-pin, because
  `LogMetadataTest` checks the constant against `QueenBee/kinetic.pin` and fails when they differ.
- `arch/ArchitectureTest` (SEAM) still fails in this worktree only for SEAM reasons: `MonotonicClock` calls
  `System.nanoTime` in pure `core` (bannedCalls) and `ioTriplets` waits for HARDWARE and SIM. Run with SEAM's current
  `ArchitectureTest` and `mutable-statics.txt`, `logging/**` and `io/replay/**` pass `pureImports` and `bannedCalls`.

## Design gaps (decided here, for the M1 notes and the next design pass)

- LOG-G1 (size): SEAM's records are all 8-byte doubles (Limelight alone is 158 bytes plus 108 bytes per tag), so a raw
  busy loop is far over the 800-byte budget. LOG adds lossless compression: per-group hold-last dedup (an unchanged group
  is not written), `RecordDelta` (XOR with the previous record plus zero-run skipping, kept only when smaller), and a key
  frame every 50 loops and after any drop. Result: a typical busy loop averages 720 bytes (key frames 1,614 bytes); about
  5.7 MB per 158 s match at 50 Hz.
- Raw `Inputs/<group>` and `Outputs/<group>` entries have WPILOG type `raw` with metadata
  `{"source":"queenbee","format":"logrecord","version":1,"group":...}`; each payload starts with a kind byte
  (`RecordDelta.FULL` or `XOR`). Kinetic skips the `raw` type on import; readable values come from `/Loop/*`,
  `/Field/Robot`, `/Field/Truth`, and `Kinetic/Marks`.
- `/Inputs/Loop` holds the `LoopContext` every loop; `/Loop/Index`, `/Loop/DtS`, `/Loop/Dropped` (after drops), and a
  final `/Loop/End` boolean mark the file as complete. Replay without `/Loop/End` drops the last loop as cut off.
- Kinetic metadata key order follows Kinetic's `wpilogMap.ts` (source, kind, role, group, units, frame), not the order in
  the KINETIC-PLAN 22 example string; the marks entry metadata is `{"source":"kinetic","format":"mark"}` as the app writes
  it.
- Alert raise and clear edges are logged as `diag` marks with data `{"edge":"raise"}` or `{"edge":"clear"}`.
- The ring is sized from the computed worst-case bound (1.5 s at 60 Hz of 15,515 bytes = 1.40 MB); that is 2.16 s of the
  measured worst case (10,760 bytes).
- `ReplayParts` reports timing, tuning, and worker inputs through SEAM's `Parts.readExtras` (`replaysExtras()` true), so
  `Robot` applies logged tuning changes instead of diffing.
- Allocation measurement on the desktop JVM: after a 2,000-loop warm-up the first one or two 10,000-loop windows can show
  tens to a few hundred bytes from the tiered JIT; `AllocMeter.steadyState` reports the first window at 0 (seen: 160, 64,
  0). Phase B's ZeroAllocTest should use the same method.

## [VERIFY]

- [VERIFY] `FileSink` fsync timing on the Control Hub SD card (`maxSyncNs`); the SD stall path (drop, count, `LOG_DROP`)
  is tested only with an injected sink.
- [VERIFY] Typical-loop size with real HARDWARE inputs (the fixture uses 2 tags and noise on every analog value).
- [VERIFY] Kinetic import of a Queen Bee log in the app (the fixture is checked against Kinetic's own `wpilog.ts` and
  `wpilogMap.ts`, regenerated with `make-kinetic-fixture.mjs <Kinetic app folder>`).
