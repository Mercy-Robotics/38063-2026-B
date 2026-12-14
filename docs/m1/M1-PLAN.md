# M1 plan: the IO seam and the four worlds

Status: PLAN, 2026-12-14. Written from `docs/design/` (working copy of 2026-12-14), `docs/m0/` (plan, notes, report),
the code in the main working tree (M0 staged on top of `4c411a8`), the Kinetic pin, Pedro 3.0.1 read with `javap`
from the Gradle cache, `research/auto-spin/AUTO-SPIN.md` (its section 8, Verification, exists), and
`proposal/h/shovel-v2/` (`SHOVEL-SPEC-v2.md` does **not** exist yet, so every shovel value here is
[WAIT SHOVEL-SPEC-v2]). Nothing in this plan is built yet. Design gaps and the choices made are in section 9 (cited
as G1, G2, and so on); open decisions run on the README defaults listed in section 10.

**M1 (ARCHITECTURE.md 22):** every IO with hardware, sim, and replay versions; `HardwareParts` compiles; `SimParts`
with simple plants at 2 ms; `InputLog`, `TuningShadow`, `LoopTimer`, `TxCounter`, `PhaseGuard`; the Pedro-on-JVM
spike; the sim's true pose on `Field/Truth` (19). Plus the `ShovelIO` interface for the v2 shovel (FLOWER only).

**Why it matters for the 4-week build (ARCHITECTURE.md 22, the user's 2026-12-13 order):** the IO seam,
`HardwareParts`, and the input log are bring-up-critical (M9 gates D0 to D6 run on them); the sim parts are the first
"as far as possible" item. So the hardware and log packages get the strictest review, and the sim is still built
in full here.

## 1. Done when (all of these pass)

ARCHITECTURE.md 22 M1 row, TEST-PLAN.md 12 M1 row, README.md 4.

| Gate | Where it runs | Package |
|---|---|---|
| **Sim drives a square under Pedro** (or the flagged sim follower, G6): `SimSquareTest`, 1.2 m square, four legs, IDEAL and CHARGED timing, both drive plants (full and "simple check", TEST-PLAN.md 6.3); ends within 25 mm and 2 deg of the start [est] | `testDebugUnitTest` | SIM |
| **`ReplayParityTest` bit for bit** on the M1 golden log `g00-m1-square.wpilog` (G1): every output `doubleToRawLongBits`-equal, every decision equal | `testDebugUnitTest` | LOG (phase B) |
| **`InputsRoundTripTest`**: every field of every Inputs class (16 IOs plus timing, tuning, worker) survives `write` then `read` | `testDebugUnitTest` | SEAM |
| **`TxBudgetTest`** for INIT, IDLE, and DRIVING_QUIET (G2), exact counts in `tx-golden.json`, 150-loop windows, ceilings 3.5, 5.5, 10.5 (TEST-PLAN.md 3.4) | `testDebugUnitTest` | SIM |
| **`ZeroAllocTest` in match mode** (`MATCH_LOCK` semantics on, competition mode on): scenarios `idle` and `drive-square` (the M1 form of `auto-path-follow`); 0 bytes from Queen Bee code; Pedro and Kinetic allowances seeded and ratcheted in `pedro-alloc.json` and `kinetic-alloc.json` (TEST-PLAN.md 3.6) | `testDebugUnitTest` | LOG (phase B) |
| **`UpdateOrderTest`**: the 17 steps of ARCHITECTURE.md 5.1 in order; all reads before logic, all writes after; `recordInputs` before fusion; `Kinetic.loop()` once and last; one clock read per loop | `testDebugUnitTest` | SEAM |
| **Spike verdict recorded**: `docs/m1/PEDRO-SPIKE.md` (verdict V1 or V2 of G6, every Pedro time source with its class and whether it reaches the output) and `PedroTimeSourcesTest` holding the list | doc plus `testDebugUnitTest` | SIM |
| TEST-PLAN.md 12 extras: `CachedMotorTest`, `CachedServoTest`, `CachedCrServoTest`; `I2cScheduleTest`; `HubBulkTest`; `EhLinkWatchTest`; `DeterminismTest` (same seed twice and in a new fork; `g00` replayed at 10x and 0.1x wall speed) | `testDebugUnitTest` | HARDWARE, SEAM, LOG |
| `ArchitectureTest` with `ioTriplets` now non-vacuous (16 IOs), the wider `WallClockScanTest` scope (ARCHITECTURE.md 15), the Pedro import seam, and the new pure Kinetic names (section 7) | `testDebugUnitTest` | SEAM writes, green at LOG phase B |
| Every kept M0 test still green (252 tests, 2 skipped, minus the 4 retired `SnapshotPublisherTest` cases, section 3.6) | `testDebugUnitTest` | all |
| `sh tools/precheck` green except the known M0 item N25 if still open; `python tools/kinetic/pin.py --check`; no file under `com/kinetic` or `docs/design/` changed | precheck | LOG (phase B, final run) |

The other M1 tests named in sections 3 to 6 are hard gates too; they are listed with their package.

## 2. Start state, order of work, and ownership

**Start state.** M0 is staged in the main working tree on top of `4c411a8` and is not committed yet (M0-REPORT.md
"What remains"). The main session commits the Docs pass and M0 first (M0-NOTES.md N27). M1 starts from that commit.

```
SEAM (one worker, serial)  ->  HARDWARE   \
                               SIM         >  (parallel, disjoint files)  ->  LOG phase B (serial, final gates)
                               LOG phase A /
```

1. **SEAM** (section 3): every contract the other three need, so they can run in parallel: the IO interfaces, the
   Inputs and Outputs classes, the pure IO policies shared by hardware and sim (G3), `core`, `Robot`, `TuningShadow`,
   `Publisher`, the log record format, `FakeParts`, and the architecture rules. Ends green except
   `ArchitectureTest.ioTriplets` (G11). The main session commits it.
2. **HARDWARE**, **SIM**, and **LOG phase A** start from the SEAM commit, each in its own git worktree inside `code/`
   (`code/.worktrees/m1-hardware`, `m1-sim`, `m1-log`; copy `QueenBee/local.properties` into each). Workers never
   commit; the main session merges each worktree's diff into `main`. The file sets are disjoint (section 8).
3. **LOG phase B** runs after HARDWARE and SIM are merged: the golden log, `ReplayParityTest`, `DeterminismTest`,
   `ZeroAllocTest`, the full suite with `ioTriplets` green, `precheck`, and `docs/m1/M1-NOTES.md` (results and every
   handoff line folded in).

A file one package owns is never edited by another. A worker that needs a change in a file it does not own writes one
line in its own handoff file (`docs/m1/handoffs-m1-<package>.md`: `<file> needs <change> because <reason>`) and works
around it; LOG phase B or the main session applies it. No package adds a mutable static (MatchDefaultsTest); if one is
unavoidable it goes in the handoff file with its reason.

Rules for every package: never edit `TeamCode/src/main/java/com/kinetic/**` (`pin.py --check` must stay green);
never edit `docs/design/**`; never import or run CAD modules (all geometry comes from the generated `QbConfig`, still
unverified until the CAD approval); no email address, person's name, or local user path in any file; JDK 17,
foreground commands only (section 11). Units are SI with a unit suffix inside Queen Bee code; inches only at the
Pedro and Kinetic boundary, through `game/FieldFrames`.

## 3. SEAM: the contracts (serial, first)

Paths under `QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` unless noted.

### 3.1 `core` (pure)

| Class | What (ARCHITECTURE.md 5, 7, 21) |
|---|---|
| `Clock`, `MonotonicClock` | `Clock.nowNs()`, the one time source. `MonotonicClock` wraps `System.nanoTime` (the one clock call allowed in `core`). The sim and replay pass their own `Clock` |
| `NanoSource` | A separate injected source for `LoopTimer` only (TEST-PLAN.md 14 item 5); diagnostics, never a decision input |
| `LoopContext` | `tS`, `dtS` (measured), `dtCappedS`, `loopIndex`, `lastLoopS`, `longGap`; filled in place at step 1 |
| `DtGuard` | Caps the limiter `dt` at 0.05 s, re-seeds after a gap over 0.15 s, raises `LONG_GAP` (5.1). The Kinetic explicit-step checks of `DtGuardTest` wait for the mechanisms (M5) |
| `LoopSection` | The 17 steps of 5.1 as an enum, in order |
| `LoopTimer` | Per-section times from `NanoSource`, a 1 ms-bin histogram (p50, p95, p99, max), soft overruns over 20 ms and hard over 40 ms with the slowest section, the overrun record with that loop's transaction list (5.7). Read only by `telemetry` and `logging` (G24) |
| `TxCounter`, `TxKind` | Exact transactions per loop by kind: `BULK`, `WRITE`, `I2C_READ`, `I2C_STATUS_POLL`, `I2C_RANGE_READ`, `SLOW_WRITE`, `EH_PROBE`, `CURRENT_READ`; per-loop list for the overrun record and the sim's timing plan (5.4) |
| `PhaseGuard` | Wraps each step; an exception drops only that step's subsystem to its safe output, logs once, raises one alert; a drive-step exception switches to sticks-only (`drive/SticksDrive`) for the rest of the OpMode (7.2) |
| `Alerts`, `Faults` | Named, leveled, edge-triggered alerts; per-device fault counters and connected flags (hardware IOs count here) |
| `HealthReport` | FATAL, WARNING, PLACEHOLDER findings with fix text (7.1). M1 builds the data structure that `HardwareParts` fills; the INIT report and Driver Station lines are M5 (G22) |
| `KineticPort` | The only door to `com.kinetic` from `Robot` (6.3): `setupOnce()`, `forOpMode(...)` (sets `KineticCommands.setClock` to the loop clock), `afterOpMode()`, `loop()`, `inputs(group, obj)`, `pose(topic, xM, yM, headingRad, frame)` (for `Field/Truth`), `competitionMode(on)`, `pedroAdapter(follower)`. Pure interface; the real one is HARDWARE's `kinetic/KineticPortLive` |
| `EdgeButton` | Adapted to read `GamepadInputs` bits on the loop clock (PORT-MAP.md 15 M1 row) |

### 3.2 `io` (pure): the 16 IOs

Every IO follows ARCHITECTURE.md 6.1: `updateInputs(XxxInputs)` and `applyOutputs(XxxOutputs)`; Inputs hold raw
readings, `connected`, a fault count, and `sampleNs` where it matters; plain public fields reused every loop; explicit
`write(LogRecord)` and `read(LogRecord)` with a fixed layout (no reflection); fields that must not be published are not
public. Inputs carry `@KineticInput(role, units)` where a role fits. Fixed-size arrays only (Limelight 16 tags,
webcam 16 detections, walls 4 faces, gamepads 2, shovel 2 channels). Outputs are what the logic asked for; the IO's
cache decides what is sent.

| IO | Inputs (raw) | Outputs | Source |
|---|---|---|---|
| `HubIO` | `chBulkOk`, `ehBulkOk`, `ehLink` (LINK_OK, QUARANTINE, LOST_FINAL), `ehProbeThisLoop`, `ehProbeNs` (G13), `chResetSuspect`, `batteryV`, `batteryFresh`, `sampleNs` | none | 5.3, 5.5, 7.2 |
| `DriveIO` | `connected`, `faultCount` (power only; drive encoders are not wired) | `power[4]` (FL, FR, RL, RR, `Ports` order), `brake`, `source` (NONE, STICKS, PEDRO, ASSIST); the setter turns NaN or infinite into 0 and latches `DRIVE_NAN` once per OpMode with the source (7.2, AUTO-SPIN C5) | 6.2 |
| `OdometryIO` | LOCALIZATION.md 5 fields (`status`, `deviceHz`, `xMm`, `yMm`, `headingRad`, `vxMmPerS`, `vyMmPerS`, `omegaRadPerS`, `sampleNs`) **plus** (G8) `xPodTicks`, `yPodTicks`, `deviceVersion`, `crcOn`, `readbackValid`, `readbackXOffsetMm`, `readbackYOffsetMm`, `readNs` | one-shot requests, each sent through `SlowWriteQueue`: `requestWriteSettings` (offsets, resolution, directions, yaw scalar from `QbConfig` and `QbTuning`), `requestReadback`, `requestCrc`, `requestResetPosAndImu`, `requestRecalibrateImu`. **No position write exists** ("reset once, never write", LOCALIZATION.md 6.1); M1 code issues no zero or reset (G8) | 6.2; LOCALIZATION.md 5, 6.6.1, 6.6.2 |
| `ImuIO` | `connected`, `fresh`, `burst`, `yawRad`, `pitchRad`, `rollRad`, **plus** `yawRateRadPerS`, `quatW`, `quatX`, `quatY`, `quatZ` (frozen and identity-quaternion checks, AUTO-SPIN 6.1), `sampleNs` | `burstRequested`, `requestReinit` | LOCALIZATION.md 5, 6.4, 6.5 |
| `TurretIO` | `rawCounts` (long), `rawCountsPerS`, `connected`, `sampleNs` | `power` (one value; the hardware writes both CR servos, 2 writes, decision A4 default) | 6.2, 6.5 |
| `ShooterIO` | `wheelCounts`, `wheelCountsPerS`, `wheelOverCurrent`, `hoodFeedbackV`, `connected`, `sampleNs` | `wheelPower`, `hoodPos` | 6.2, 5.3 |
| `LiftIO` | `rawCounts`, `rawCountsPerS`, `overCurrent`, `connected`, `sampleNs` | `power` | 6.2 |
| `IndexerIO` | `rollerCounts`, `rollerCountsPerS`, `overCurrent`, `s1Fresh`, `s1Red`, `s1Green`, `s1Blue`, `s1Alpha`, `s1DistMm`, `s2Blocked`, `connected`, `sampleNs` | `rollerPower`, `gatePower` (CR crank, no phase sensor), `s1Enabled` | 6.2, 10.3 |
| `IntakeIO` | `rollerCounts`, `rollerCountsPerS`, `overCurrent`, `visorFeedbackV`, `s3V`, `connected`, `sampleNs` | `rollerPower`, `visorPos` | 6.2 |
| **`ShovelIO`** | `channels` (1 or 2, from `QbConfig` [WAIT SHOVEL-SPEC-v2]), `feedbackV[2]`, `connected`, `sampleNs` | `commanded` (false = nothing sent), `positionCmd` (servo units, one value per loop, sent on change; the hardware maps it to a second corner-pivot servo if the spec has one) | 6.2, 10.2; section 3.3 |
| `WallSensorIO` | per face (front, left, right, rear): `connected`, `fresh`, `raw` (V for the analog lasers, mm for the REV 2m), `timedOut`, `sampleNs` | `frontArmed` (pace the REV 2m, 5.5) | LOCALIZATION.md 5 |
| `LimelightIO` | LOCALIZATION.md 5 field list exactly (frame key, latencies, up to 16 tags with id, tx, ty, no-crosshair tx and ty, area, 4 corners; `stddevMt1`, `botposeTagCount`, logging-only botpose) | `pipeline` | LOCALIZATION.md 5 |
| `WebcamIO` | `connected`, `frameKey`, `captureNs`, `count`, up to 16 detections (x, y, w, h, class, score, group shape) | `enabled` | 6.2 (later milestone; the hardware IO is a no-op in M1, G23) |
| `LedIO` | `connected` | `pos` (goBILDA RGB indicator PWM), `pattern` id; on change, 5 Hz at most | 6.2 |
| `GamepadIO` | per pad (2): 4 sticks, 2 triggers, `buttons` bit mask, `connected` | `rumbleMs`, `ledRgb` | PORT-MAP.md 15 |
| `MatchIO` | `phase` (INIT, RUNNING, STOPPED), `started`, `stopRequested`, `opModeKind` (AUTO, TELEOP, PIT, TUNING) | none (the Driver Station screen is M5) | 6.2 |

Logged inputs that are not an IO (all in the aggregate `io/Inputs`, logged at step 4):
- `TimingInputs`: `readToWriteS` (median of earlier loops, 5.1) and `loopPeriodS` (the logged period decisions may
  use, never `LoopTimer`).
- `TuningInputs`: the `TuningShadow` changes this loop (count, field index, new value).
- `WorkerInputs`: sequence number, job kind, and an empty payload until M7.

`io/Outputs` aggregates every `XxxOutputs`; `io/Parts` returns every IO for one world plus the build findings.

### 3.3 `ShovelIO` (v2 shovel, FLOWER only)

The user's decision (2026-12-13), relayed again for this run: the shovel is only for FLOWERs, never a floor scoop.
The IO is written against that rule:
- **No floor pose exists anywhere.** `ShovelIO`, its Inputs and Outputs, the sim plant, and later `ShovelMachine` name
  only STOW and FLOWER-side poses. The Javadoc of `ShovelIO` states the rule and points at ARCHITECTURE.md 10.2.
- **One writer.** Only the shovel owner may set `ShovelOutputs` (in M1 nobody does: `Robot`'s safe default is
  `commanded = false`, so nothing is sent and nothing moves; in M5 only `subsystems/Shovel`, driven by
  `ShovelMachine`, whose FLOWER-target and empty-robot checks then cannot be bypassed). `ShovelOwnerTest` (arch,
  SEAM) holds the rule by a source scan, and also fails on any identifier containing `Floor` or `Scoop` in a
  shovel class.
- **Spec-free shape.** One or two channels (front-corner pivots; the v1 ports EH servo 0 and EH analog 0 stay reserved,
  and `CONTEXT.md` notes EH servo 1 and EH analog 2 freed by the retired bolt), the feedback-to-pose map, the pose
  range, the stop band for `FAULT_RANGE`, and the drain behavior are all [WAIT SHOVEL-SPEC-v2] in `QbConfig` and
  `QbTuning`; placeholders are marked as such and counted in the PLACEHOLDER findings.
- `ShovelContractTest` (SEAM): `commanded = false` sends nothing; the Inputs round-trip; a second channel is ignored
  when `channels` is 1.

### 3.4 Pure policies shared by hardware and sim IOs (G3)

So the sim counts transactions by exactly the robot's rules (5.4, `TxBudgetTest`), the decision logic lives in pure
`io/` classes that both `io/hardware` and the sim IOs call:

| Class | Rules | Test (SEAM) |
|---|---|---|
| `OutputCache` | Skip within the threshold (motor 0.005, servo 0.001 [est]); an exact 0 always sent the same loop; keep-alive resends one output every 5th loop, round robin; dirty marks; skip and count while the owning hub is quarantined; counts into `TxCounter` | `OutputCacheTest` |
| `I2cSchedule` | The paced slots of 5.5 (front REV 2m mod 3, mod 2 while docking, status poll then a range read only when ready, at most once per measurement period; battery mod 10; IMU mod 25; no two paced reads in one loop; the IMU burst outside the rule); the EH probe slot | `I2cScheduleTest` (10,000 loops) |
| `LinkWatch` | `EH_LOST` from a throw or timeout, or every EH value bit-identical for 5 loops while an EH motor is commanded; QUARANTINE with one probe every 0.5 s; recovery only after every EH output is dirty-marked and modes are re-queued; `LOST_FINAL` after one probe over `EH_PROBE_MAX_MS` (7.2) | `LinkWatchTest` |
| `SlowWriteQueue` | Mode, PIDF, direction, current-alert, and Pinpoint setting writes; at most one per loop; logged; a stop never waits in it (5.6) | `SlowWriteQueueTest` |

### 3.5 `Robot`, `RobotState`, and the hooks

- `Robot(Parts, Clock, KineticPort, RobotHooks)` runs `update()` in the 17-step order of ARCHITECTURE.md 5.1 with
  every step inside `PhaseGuard` and timed by `LoopTimer`. M1 contents of each step: 1 clock and `DtGuard`; 2
  `HubIO.beginLoop` (bulk clears, G12); 3 the read phase in a fixed order, then timing, tuning diff, and worker copy
  into `Inputs`; 4 `InputRecorder.recordInputs`; 5 `localization/OdometryOnlyPose` (G14); 6 nothing yet; 7
  `IntentSource`; 8 nothing yet; 9 safe defaults for every mechanism output; 10 `DriveStep`; 11 nothing yet; 12
  nothing yet; 13 the write phase in a fixed order, at most one slow write; 14 `recordOutputs`; 15 `Publisher`; 16
  `KineticPort.loop()`; 17 `LoopTimer` end.
- **Nothing moves in INIT** (5.1): while `MatchInputs.phase` is INIT, step 13 sends only zero drive power, the LED, and
  slow writes. **Staggered enables at START** (7.2): loop 1 drive and turret, loop 2 servos, loop 3 flywheel and
  intake. Tests: `NothingMovesInInitTest`, `StaggeredEnableTest`.
- `RobotHooks` holds `IntentSource`, `DriveStep` (default `drive/SticksDrive`: robot-centric sticks through
  `MecanumMath`, also the LEGACY fallback), and `InputRecorder` (default no-op) (G7). SIM supplies `PedroBridge` as
  the `DriveStep`; LOG supplies `InputLog` as the `InputRecorder`. The production wiring (`Robot.create`) comes with
  the match programs (M5, M6).
- `RobotState`: the per-loop shared state, filled in place (pose views as primitives, match phase, the trust flag
  stub).

### 3.6 Config, telemetry, and the log record

- `config/TuningShadow`: one primitive slot per `QbTuning` field (arrays copied element by element), built once by
  reflection at construction; diffed only on loops where the change counter moved (G15); writes changes into
  `TuningInputs`; `apply(TuningInputs)` writes logged changes back into `QbTuning` for replay. `bump()` is the static
  entry HARDWARE's `KineticSetup` registers with `Kinetic.addTunableListener` (its counter is a `volatile` static,
  listed in `mutable-statics.txt` with its reason). `TuningShadowTest` (TEST-PLAN.md 4.2).
- `config/Topics`: adds the `Inputs/*` group names, `Loop/*`, and `Field/Truth`.
- `telemetry/Publisher`: rotating slices, one IO group per loop through `KineticPort.inputs`, plus `Loop/*`; no-op in
  competition mode (Kinetic's own check). Replaces `SnapshotPublisher`; `SnapshotPublisher`, `RobotSnapshot`,
  `TelemetrySink` (all `retireIn = "M1"`) and the 4 `SnapshotPublisherTest` cases retire in their own commit, with the
  reason (TEST-PLAN.md 4.22). `PublisherTest`.
- `logging/LogRecord`: the fixed-layout record buffer every Inputs and Outputs class writes to and reads from
  (preallocated, primitives and fixed arrays, no allocation per loop). `logging/InputRecorder`: the interface `Robot`
  calls at steps 4 and 14. LOG owns everything else in `logging/`.
- `drive/DriveStep` (interface), `drive/SticksDrive`; `localization/OdometryOnlyPose`.

### 3.7 SEAM tests and architecture rules

New tests: `core/LoopTimerTest`, `TxCounterTest`, `PhaseGuardTest` (all 17 steps), `AlertsTest`, `DtGuardTest` (M1
part), `HealthReportTest` (structure); `io/OutputCacheTest`, `I2cScheduleTest`, `LinkWatchTest`, `SlowWriteQueueTest`,
`DriveNanGuardTest`, `ShovelContractTest`; `config/TuningShadowTest`; `telemetry/PublisherTest`;
`RobotLoopTest` (`NothingMovesInInitTest`, `StaggeredEnableTest` cases); `arch/UpdateOrderTest`,
`arch/InputsRoundTripTest`, `arch/ShovelOwnerTest`. Test helpers other packages use: `io/FakeParts` (scripted IOs that
record every call), `core/CountingKineticPort`, `core/TestClock`.

`ArchitectureTest` edits (SEAM owns the file, so every M1 rule lands here first):
- `ioTriplets` stays as written (G11 explains the window in which it fails).
- `PURE_KINETIC` adds `com.kinetic.KineticInput` and `com.kinetic.KineticRoles` (annotations and constants only).
- Pedro seam: `com.pedropathing` allowed only in `drive/PedroBridge`, `io/hardware/PedroLocalizerShim`,
  `io/hardware/PedroDrivetrainShim`, and the test `sim` and `drive` packages.
- `WallClockScanTest` scope (ARCHITECTURE.md 15): `System.nanoTime`, `currentTimeMillis`, `ElapsedTime`,
  `SystemClock` anywhere in team main code except `core/MonotonicClock`, `io/hardware/**`, and
  `logging/LogWriterThread`.
- `LoopTimer` and `TxCounter` read only by `Robot`, `telemetry`, `logging`, and tests (G24).

**SEAM done when:** `assembleDebug` and `testDebugUnitTest` pass with exactly one expected failure,
`ArchitectureTest.ioTriplets` (16 IOs without hardware, sim, or replay versions, G11); every kept test green.

## 4. HARDWARE: `HardwareParts` and the real IOs (parallel)

- `io/hardware/HardwareParts`: builds every IO from the generated `Ports`; a missing device builds a no-op IO and a
  `HealthReport` finding; INIT never throws (7.1). Each `XxxIOHardware` catches every SDK exception, sets
  `connected = false`, counts the fault, and never throws (6.1).
- `HubBulk` (inside `HubIOHardware`): MANUAL bulk caching, one clear per hub per loop before any read, the EH link
  watch through `LinkWatch`, the 2 Hz probe in its slot, dirty-mark and re-queue on recovery, `CH_RESET` evidence
  (7.2). `CachedMotor`, `CachedServo`, `CachedCrServo` hold an `OutputCache` and make the SDK call.
- Thin device adapters (package-private interfaces in `io/hardware`) wrap the SDK classes that are not interfaces
  (`LynxModule`, `GoBildaPinpointDriver`, `Limelight3A`, the hub IMU, the REV 2m, the Color V3), so tests use plain
  fakes and no mocking library.
- **Pinpoint (`OdometryIOHardware`), from AUTO-SPIN.md 6.1 and 8:** one read per loop with status, pod ticks, and
  `readNs`; `getDeviceVersion()` once; CRC turned on only when asked and the version is 3 or more
  (`setErrorDetectionType`); settings write and read-back only on request, through `SlowWriteQueue`; a read-back
  mismatch is reported as read, never retried here (`PinpointSetup`, M3, owns the retry). `resetPosAndIMU` and
  `recalibrateIMU` exist only here, only as request handlers; no position-write call exists anywhere. Pedro's
  `PinpointLocalizer` is never constructed (its INIT zero and 500 ms sleep, AUTO-SPIN C1).
- **Turret (`TurretIOHardware`), M0-NOTES.md N30:** the Through Bore is read through `frontLeft`'s port, so it undoes
  `Directions.FRONT_LEFT` before applying `Directions.TURRET_ENCODER` (or reads through a separately configured motor
  object); the raw count is passed as read (the offset zero is M5's `TurretZero`).
- **Front REV 2m:** the non-blocking status poll and range read of 5.5, counted as two kinds (decision A14 default:
  swap for an analog laser only if FL-01 shows the poll cannot be done without blocking).
- `ImuIOHardware`, `LedIOHardware`, `LimelightIOHardware`, `GamepadIOHardware` (PORT-MAP.md 15 M1 row); Limelight
  primitives are copied into the preallocated arrays at step 3 [MEASURE in FL-01 that the getters do not allocate].
  `WebcamIOHardware` is a connected-only no-op (G23). `AxonServo`, `Devices`, `Pads` are folded into `AxonFeedback`,
  `HardwareParts`, and `GamepadIOHardware` and deleted.
- `kinetic/KineticPortLive` (the real `KineticPort`); `kinetic/KineticSetup` M1 additions: `addTunableListener`
  calling `TuningShadow.bump()`, `forOpMode` and `afterOpMode` (the `KineticCommands.setClock` pair, KINETIC-PLAN.md
  5), called from `KineticPortLive.setupOnce()`. Controller labels wait for `Bindings` (M5). The match OpMode shells
  are not changed in M1 (G9).

Tests (all under `src/test/java/.../`): `io/hardware/CachedMotorTest`, `CachedServoTest`, `CachedCrServoTest`,
`HubBulkTest`, `EhLinkWatchTest`, `HardwarePartsTest` (all 16 IOs missing one at a time), `OdometryIOHardwareTest`
(requests go through the slow queue one per loop; CRC only at version 3 or more; a thrown read sets `connected`
false), `TurretIOHardwareTest` (flipping `FRONT_LEFT` keeps the turret sign); `arch/NoStrayGyroZeroTest` and
`arch/OdometryWrittenOnceTest` (LOCALIZATION.md 6.6.1; PORT-MAP.md 15; G8); `kinetic/KineticSetupTest` (M1 part:
listener, clock set and cleared), `kinetic/KineticApiSurfaceTest` and `kinetic/GapRegistryTest` (KINETIC-PLAN.md 3.3,
M0-NOTES.md N12; G17).

**HARDWARE done when:** in its worktree, `assembleDebug` and `testDebugUnitTest` pass except `ioTriplets` (now
missing only the sim and replay versions); every SEAM test still green.

## 5. SIM: the desktop world and the Pedro spike (parallel)

### 5.1 The Pedro-on-JVM spike (first week, ARCHITECTURE.md 6.4)

Pre-read with `javap` (2026-12-14), to be confirmed by the spike: `com.pedropathing:core:3.0.1` is a plain Java jar on
the unit-test classpath; `Follower(Localizer, Drivetrain, Algorithm)` needs no hardware map; `Localizer` and
`Drivetrain` are small interfaces; `Follower.update(double dt)` exists beside `update()`. Wall time is read in
`Follower.update()` (avoided by always calling `update(dt)` with the logged `dt`), `utils/Timer` (used by
`Foresight`), `PIDController.calculate(double, double)` (reached through `PiecewiseController`),
`Controller$TimedController`, and `FusionLocalizer` (not used).

The spike answers, in `docs/m1/PEDRO-SPIKE.md`:
1. Can the follower run on the JVM through `PedroLocalizerShim` and `PedroDrivetrainShim` with no hardware map? (Yes
   expected.)
2. Every wall-time call in Pedro 3.0.1 that Queen Bee's configuration reaches, and whether it changes the wheel
   powers: run the same scenario twice with different real loop pacing (a test-only sleep between loops) and compare
   `DriveOutputs` bit for bit. `PedroTimeSourcesTest` holds the list.
3. **Verdict V1** (no reached wall time changes the output): real Pedro everywhere. **Verdict V2** (it does): see G6.
4. The Pedro allocation per `update(dt)` and per path start (seed for LOG's `pedro-alloc.json`).
5. `PedroHeadingInterpTest` (AUTO-SPIN.md 6.1, the M1/M3 item): on 3.0.1 now, `linear(0, 90 deg)` gives 0 deg at the
   start and 90 deg at the end; it must pass again before any move past 3.0.1.

### 5.2 Pedro inside the seam

- `io/hardware/PedroLocalizerShim`: returns the Pedro pose view from `RobotState` in inches through `FieldFrames`;
  reads no hardware; `setPose` and `reset` never touch a device (they record the request; G8).
- `io/hardware/PedroDrivetrainShim`: writes the four wheel powers into `DriveOutputs` (NaN guard included), so the
  write cache, the sim, and the transaction counter all see them.
- `drive/PedroBridge` (the `DriveStep`): the single follower owner; calls `follower.update(dt)` with the logged `dt`;
  a Pedro exception switches to `SticksDrive` for the rest of the OpMode; the Kinetic Pedro adapter through
  `KineticPort.pedroAdapter` at 10 Hz, never in competition mode (PedroBridgeTest, TEST-PLAN.md 4.11).
- `drive/LegEnd`: **every leg ends on a Queen Bee condition** from logged inputs (distance to the leg end, logged
  velocity, the loop clock), never on `isBusy()` or a Pedro timeout (ARCHITECTURE.md 6.4).
- **AUTO-SPIN start rule (applied where M1 touches the start pose):** the start pose lives in the `OdometryOnlyPose`
  offset, never in a device write; `PedroBridge` refuses to start a path on the loop the offset was seeded and while
  `OdometryInputs.status` is not READY (`NoMoveOnSeedLoopTest`). The full START assert and heading gate are M3
  (LOCALIZATION.md 6.6.4, 6.6.5).

### 5.3 `SimWorld`, `SimParts`, and the simple plants

All in the test source set, package `sim` (`ArchitectureTest.ioTriplets` looks for `sim/XxxIOSim`).

- `SimWorld`: plain Java, fixed 2 ms step (last sub-step shortened to land on read, write, and capture times),
  seeded `SplittableRandom` only, truth kept apart from the sensors, no wall clock (ARCHITECTURE.md 19).
- `SimParts` and 16 `XxxIOSim`: each sim IO uses the shared policies of 3.4, so it counts transactions by the robot's
  rules, and models the MANUAL bulk cache exactly (a read with no clear that loop returns last loop's values).
- Simple plants (TEST-PLAN.md 6.3; full fidelity grows in M2 to M5, G19): drive (mecanum with the real wheel positions
  from `QbConfig`, motor curve, traction cap) plus the "simple check" first-order plant; Pinpoint at tick level (pods
  from the true motion at the pod positions, quantized; READY and CALIBRATING; a reset or recalibrate takes 0.25 s and
  bakes the mean turn rate during it into the gyro bias, TEST-PLAN.md 13 item 14 [est until FL-16]; settings lost on
  an injected restart); hub IMU (bias walk, noise, quaternion; frozen and identity faults injectable); turret (CR
  speed curve, lag, hard stops at -200 and +200 deg, 22,528 counts per turn); flywheel (first-order inertia); hood
  (rate limit plus feedback volts); lift (first order, gravity, stops at 0 and 150 mm); indexer, gate, intake (roller
  speeds only; balls come in M5); **shovel** (rate-limited pose about the corner pivots with feedback volts, placeholder
  range [WAIT SHOVEL-SPEC-v2]; it models FLOWER use only, no floor pickup); wall rays against the perimeter only (rail
  and walls from `FieldConfig`); Limelight (connected, no tags until M3); webcam (empty); LED (records); battery
  (`V = Voc - I R`, G21); hub link (fresh, frozen, throwing, timing out at `ehTimeoutMs`).
- `SimTiming` and `IoCostTable` (19.1): modes **IDEAL** (fixed 20 ms) and **CHARGED** (per-call costs from
  `data/fieldlab.json`, which is empty, so the 5.7 middle case with log-normal jitter sigma 0.2 and 10 to 30 ms spikes
  on 0.3% of loops; the run summary says "estimated costs"); TRACE and STRESS later (G16). The physics advances to
  each call's time; reads sample there; writes land at their own times (TEST-PLAN.md 6.2 loop).
- `MatchRunner` (one robot loop as in TEST-PLAN.md 6.2), `Scenarios` (`init-still`, `idle`, `drive-quiet`,
  `drive-square`), the run summary line (code version, config hash, seed, timing mode).
- **`Field/Truth`** (19): the true pose published every loop through `KineticPort.pose("Field/Truth", ..., "pedro")`
  with no role (counted by `CountingKineticPort` in batch runs), and handed to an optional truth sink that LOG phase B
  writes into the WPILOG. Robot code never reads truth (`SimTruthIsolationTest`: no main class references `sim`).
- `SimFollower` (only under verdict V2, G6): a small deterministic follower in test code over the same Pedro `Path`
  objects; every result that used it is flagged in the run summary.

### 5.4 SIM tests

`sim/SimSquareTest` (the gate), `SimKnownAnswerTest` (free speed and stall force; drive acceleration against the
traction cap; flywheel spin-up; energy never rises with no input), `SimStateHashTest` (same seed, same state hash at
1x and at maximum speed), `TimingModesTest` (IDEAL and CHARGED repeat bit for bit per seed), `ManualBulkCacheTest`,
`SimTruthIsolationTest`, `NoMoveOnSeedLoopTest`; `drive/PedroBridgeTest`, `LegEndTest`, `PedroSpikeTest`,
`PedroTimeSourcesTest`, `PedroHeadingInterpTest`; `budget/TxBudgetTest` with `src/test/resources/budget/tx-golden.json`
(updates need `-PupdateTxGolden` and a one-line reason in the file).

**SIM done when:** in its worktree, `assembleDebug` and `testDebugUnitTest` pass except `ioTriplets` (missing the
hardware and replay versions, unless HARDWARE is already merged); `PEDRO-SPIKE.md` has a verdict.

## 6. LOG: the input log, WPILOG, replay, and the final gates

### 6.1 Phase A (parallel with HARDWARE and SIM)

- `logging/InputLog` (implements `InputRecorder`): the preallocated ring sized for 1 to 2 s of worst-case records;
  every record carries its loop index; on an SD stall it drops and counts, never stalls the loop (15).
- `logging/LogSchema` (field order and entry metadata), `LogMetadata` (build hash, Kinetic pin, config hash, seed,
  mode; surface and route hashes are empty until M4 and M6), `LogWriterThread` (the only file I/O; flush and `fsync`
  every 0.25 to 0.5 s and once at `stop()`; the `QB-AUTO` Robot Controller text channel exists, its events come in
  M3).
- `logging/WpilogWriter` and `WpilogReader`, pure (G5): the KINETIC-PLAN.md 22 format (entry names with a leading
  `/`, doubles, booleans, strings, arrays; poses as `double[] [x, y, headingRad]` in meters with
  `{"source":"kinetic","kind":"pose","units":"m","frame":"pedro"}`; `Kinetic/Marks` records; microsecond
  timestamps). Each Inputs and Outputs class is one raw `Inputs/<group>` or `Outputs/<group>` entry holding its
  fixed-layout record (what replay reads), plus readable number entries for the pose and `Loop/*`.
- `io/replay/ReplayParts` (one log-backed IO per interface, each named for its IO, so `ioTriplets` sees them),
  `LogBackedIO`, and the replay `Clock` (returns the logged `tS`).
- Tests: `logging/InputLogTest`, `LogSizeTest` (worst and typical records from `LogSchema` for the M1 fields; the
  typical busy loop under 800 bytes), `WpilogRoundTripTest` (with a Kinetic import fixture of the 22 format),
  `LogMetadataTest`, `SdFullTest`; `replay/ReplayPartsTest`, `ReplayGapTest` (stops at the first missing loop index
  with "replay not valid after loop N").

### 6.2 Phase B (after HARDWARE and SIM are merged; serial, last)

- `replay/ReplayHarness` (JUnit and a CLI entry): builds `Robot` on `ReplayParts`, feeds logged inputs (tuning changes
  at their logged loops), compares every output bit for bit; on the first difference prints the loop, the output, both
  values, and the last 5 inputs that changed.
- The golden log `src/test/resources/replay/g00-m1-square.wpilog` (G1), made by `MatchRunner` with a fixed seed in
  CHARGED timing: 2 s of INIT, START, the square, one tuning change mid-run, STOP; 2 MB or less; the sim's
  `Field/Truth` entry included. Regenerated only with `-PupdateGolden=replay` and a reason.
- `replay/ReplayParityTest` (the gate), `replay/DeterminismTest` (same seed twice in one JVM and once in a new fork
  give the same output-log hash; `g00` replayed with the real pacing at 10x and 0.1x gives the same decisions),
  `replay/FieldTruthEntryTest` (the entry is a pose kind with frame `pedro` and no role),
  `budget/ZeroAllocTest` (ThreadMXBean by reflection, the template's method; 2,000 warm-up loops then 10,000; the
  Pedro and Kinetic calls measured on their own and held by the ratchet files
  `src/test/resources/budget/pedro-alloc.json` and `kinetic-alloc.json`).
- The final run of everything (section 11), with `ioTriplets` green; fold the four handoff files into
  `docs/m1/M1-NOTES.md` with the results, the spike verdict, and the open items for the user.

**LOG done when:** every gate of section 1 passes on the merged tree.

## 7. What M1 does not build (and where it goes)

`Mailbox`, `ComputeWorker` (M7); `PowerModel` (M5, G21); `I2cHealth`, `S2Health`, `JamWatch`, `DegradedModes`, the
INIT report and Driver Station screen (M5); `GyroGuard`, `PinpointSetup`, `OdometryGuard`, `StartAssert`,
`HeadingGate`, `SpinWatchdog`, `TiltWatch`, `QbLocalizer` (M3; M1 gives them the Inputs fields and the request
surface, G8); `KineticSimHost` live view (needs only the M1 sim; added when the smoke test runs at the next re-pin, not
an M1 gate); FieldLab, `CpuBudgetTest`, the measured cost table (M2, G25); match programs and the counting form of
`MatchOpModeCompetitionTest` (M5, M6, G9); the StarterBot ports deferred by M0-NOTES.md N7 (each at its first use,
G4).

## 8. Packages and file ownership

`TC` = `QueenBee/TeamCode/src`; `T` = `org/firstinspires/ftc/teamcode`. Paths are relative to `code/`.

| Package | Owns (creates, edits, or deletes) |
|---|---|
| SEAM | `TC/main/java/T/{Robot, RobotState, RobotHooks}.java`; `TC/main/java/T/core/{Clock, MonotonicClock, NanoSource, LoopContext, DtGuard, LoopSection, LoopTimer, TxCounter, TxKind, PhaseGuard, Alerts, Faults, HealthReport, KineticPort, IntentSource, EdgeButton}.java`; `TC/main/java/T/io/*.java` (every `XxxIO`, `XxxInputs`, `XxxOutputs`, `Inputs`, `Outputs`, `TimingInputs`, `TuningInputs`, `WorkerInputs`, `Parts`, `OutputCache`, `I2cSchedule`, `LinkWatch`, `SlowWriteQueue`; `TagObservation` untouched); `TC/main/java/T/config/{TuningShadow, Topics}.java`; `TC/main/java/T/logging/{LogRecord, InputRecorder}.java`; `TC/main/java/T/drive/{DriveStep, SticksDrive}.java`; `TC/main/java/T/localization/OdometryOnlyPose.java`; `TC/main/java/T/telemetry/**` (adds `Publisher`, deletes `SnapshotPublisher`, `RobotSnapshot`, `TelemetrySink`); tests `TC/test/java/T/core/**` (new files), `TC/test/java/T/io/*.java` (not `io/hardware`), `TC/test/java/T/config/TuningShadowTest.java`, `TC/test/java/T/telemetry/**`, `TC/test/java/T/RobotLoopTest.java`, `TC/test/java/T/arch/{ArchitectureTest, SourceScan, UpdateOrderTest, InputsRoundTripTest, ShovelOwnerTest}.java`, `TC/test/resources/arch/mutable-statics.txt`; `docs/m1/handoffs-m1-seam.md` |
| HARDWARE | `TC/main/java/T/io/hardware/**` except the two Pedro shims (deletes `AxonServo`, `Devices`, `Pads`); `TC/main/java/T/kinetic/**`; tests `TC/test/java/T/io/hardware/**`, `TC/test/java/T/kinetic/**`, `TC/test/java/T/arch/{NoStrayGyroZeroTest, OdometryWrittenOnceTest}.java`; `docs/m1/handoffs-m1-hardware.md` |
| SIM | `TC/main/java/T/drive/{PedroBridge, LegEnd}.java`; `TC/main/java/T/io/hardware/{PedroLocalizerShim, PedroDrivetrainShim}.java`; tests `TC/test/java/T/sim/**`, `TC/test/java/T/drive/{PedroBridgeTest, LegEndTest, PedroSpikeTest, PedroTimeSourcesTest, PedroHeadingInterpTest}.java`, `TC/test/java/T/budget/TxBudgetTest.java`, `TC/test/resources/budget/tx-golden.json`; `docs/m1/PEDRO-SPIKE.md`, `docs/m1/handoffs-m1-sim.md` |
| LOG | `TC/main/java/T/logging/**` except `LogRecord` and `InputRecorder`; `TC/main/java/T/io/replay/**`; tests `TC/test/java/T/logging/**`, `TC/test/java/T/replay/**`, `TC/test/java/T/budget/ZeroAllocTest.java`, `TC/test/resources/budget/{pedro-alloc, kinetic-alloc}.json`, `TC/test/resources/replay/**`, `TC/test/resources/logging/**`; `docs/m1/handoffs-m1-log.md`, `docs/m1/M1-NOTES.md` |

Read-only for every package: `docs/design/**`, `docs/m0/**`, this plan, `TC/main/java/com/kinetic/**`,
`config/generated/**` and the CAD-fed data (a needed `QbConfig` record is a handoff line to the generator, never a hand
edit), every file another package owns, and everything outside `code/`. The folders `drive/`, `io/hardware/`,
`budget/`, and the test `arch/` folder are shared at the folder level only, by the file lists above.

## 9. Design gaps and the choices made

| # | Where | What the design says | Choice for M1 | Why |
|---|---|---|---|---|
| G1 | TEST-PLAN.md 12 and 5.2 | `ReplayParityTest` on `g01` (a Mode 2 route, which needs M6) | M1's golden log is `g00-m1-square.wpilog`; `g01` joins at M6 | The parity rule can be proven now on what M1 builds |
| G2 | ARCHITECTURE.md 22 vs TEST-PLAN.md 12 | `TxBudgetTest` for "IDLE and driving" vs "INIT, IDLE, quiet" | Three cases: INIT, IDLE, DRIVING_QUIET (driving plus a scripted turret power that changes every loop, flywheel idle), with the TEST-PLAN.md 3.4 ceilings | Covers both texts; the superstructure states come in M5 |
| G3 | ARCHITECTURE.md 4 (`I2cSchedule`, `SlowWriteQueue` in `io/hardware`) and 5.4 ("the sim IOs count with the same rules") | Rules live in hardware classes | `OutputCache`, `I2cSchedule`, `LinkWatch`, `SlowWriteQueue` are pure `io/` classes that hardware and sim IOs share | One copy of each rule makes the sim's exact counts true by construction |
| G4 | ARCHITECTURE.md 4 (`Pose2` mutable, SI) and M0-NOTES.md N7 (StarterBot ports at the start of M1) | Merge `Pose2` and port `Vec2`, `FieldGeometry`, and the rest now | IO and sim code use primitive fields only; the skeleton `Pose2` (immutable, inches, 25 users) adapts with its consumers; each N7 port lands at its first use (M3 to M6) | M1 needs no pose object; the merge would rewrite kept tests without a reason yet |
| G5 | ARCHITECTURE.md 3 (WPILOG writer in `shared/fieldmath`) | A shared folder FieldLab also compiles | `logging/WpilogWriter` and `WpilogReader` in TeamCode, pure; moved to `shared/fieldmath` when FieldLab starts (M2) | `shared/` has no build yet; a later move is mechanical |
| G6 | ARCHITECTURE.md 6.4, TEST-PLAN.md 5.1 | Inject the clock into Pedro, or never decide on Pedro's timers; robot-log Pedro powers within 1e-9 | Always `update(dt)` with the logged `dt`; legs end on `LegEnd`. If the spike gives **V2** (a reached wall-time call changes the powers; the pre-read makes it likely through `PIDController.calculate(double, double)` and `Foresight`'s `Timer`): the golden logs, hash tests, and sim regressions use the flagged `SimFollower`; real Pedro runs in `SimSquareTest` and a Pedro smoke case judged by a band, not a hash; robot-log replay compares Pedro's wheel powers within a band [TUNE] and every decision exactly | A seeded sim must repeat bit for bit; that cannot hold while Pedro's output depends on real time, and the design's own fallback is the flagged sim follower |
| G7 | ARCHITECTURE.md 6.3 (`Robot` takes `Parts`, `Clock`, `KineticPort`) | `Robot` builds its drive and logging itself | `RobotHooks` injects `IntentSource`, `DriveStep`, `InputRecorder` with safe defaults | Lets SIM and LOG plug in without editing `Robot` (disjoint files); production wiring comes with the match programs |
| G8 | LOCALIZATION.md 5 (Inputs fields), 6.6, 18.1 (tests at M3) | `OdometryInputs` and `ImuInputs` without pod ticks, firmware, CRC, read-back, quaternion; the guard tests in M3 | The fields and the request surface are added now (AUTO-SPIN.md 6.1 and 8); M1 code issues no zero, reset, or position write; `NoStrayGyroZeroTest` and `OdometryWrittenOnceTest` land in M1 | M1 creates the only call sites, so the rules are cheapest to lock now; M3's classes then need no Inputs change |
| G9 | M0-NOTES.md N6 | The counting form of `MatchOpModeCompetitionTest` replaces the source scan "in M1" | Kept as the source scan until `TeleOpProgram` and `AutoProgram` exist (M5, M6); the shells are unchanged | The counting form tests the programs, which do not exist yet |
| G10 | ARCHITECTURE.md 10.2 | `ShovelIO`: one position command per loop, pose from feedback, ports [WAIT] | One or two channels (corner pivots), `commanded` flag, single writer, no floor pose (section 3.3) | Fits any v2 concept in `proposal/h/shovel-v2/` without a later interface change, and keeps the FLOWER-only rule enforceable |
| G11 | `ArchitectureTest.ioTriplets` | Every IO has hardware, sim, and replay versions | Fails from the SEAM commit until HARDWARE, SIM, and LOG are all merged; LOG phase B must end with it green | Parallel packages cannot each own a shared allowlist file |
| G12 | ARCHITECTURE.md 6.1 (two IO methods) vs 5.1 step 2 | Bulk clears are a separate step | `HubIO.beginLoop(loopIndex)` at step 2 | The step order needs it |
| G13 | ARCHITECTURE.md 7.2 (`EH_PROBE_MAX_MS`, `I2C_SLOW_MS`) and 15 (timing is diagnostics) | Decisions on measured durations | The measured durations are Inputs fields (`HubInputs.ehProbeNs`, each I2C device's `readNs`), logged and replayed | Keeps replay exact while the robot uses real timing |
| G14 | ARCHITECTURE.md 22 (fusion is M3) | Step 5 fusion | `localization/OdometryOnlyPose` (seed offset plus odometry), replaced by `QbLocalizer` in M3 | Pedro and the sim need a field pose now |
| G15 | ARCHITECTURE.md 13, KINETIC-PLAN.md 5 | `TuningShadow.LISTENER` registered with Kinetic | `config` stays pure: `TuningShadow.bump()` is static; `KineticSetup` registers a listener that calls it; the diff runs only when the counter moved | A pure package cannot name Kinetic's listener type, and a full diff every loop costs time for nothing |
| G16 | ARCHITECTURE.md 19.1 (four timing modes) | All four | IDEAL and CHARGED in M1; TRACE when robot logs exist; STRESS with the fault matrix (M5) | Only IDEAL and CHARGED have inputs today |
| G17 | KINETIC-PLAN.md 3.3, M0-NOTES.md N12 | `KineticApiSurfaceTest`, `GapRegistryTest` in CI | Both added in M1 (full section 23 list; the registry test is near-vacuous until the first gap adapter) | N12 deferred them to M1 |
| G18 | ARCHITECTURE.md 5.1, 7.2 | No motion in INIT; staggered START | Enforced in `Robot`'s write step from M1 | Cheap, and every later milestone inherits it |
| G19 | TEST-PLAN.md 6.3 | Full plant models | Simple plants listed in 5.3 (the Pinpoint at tick level, because the auto-spin sim tests of M3 need it) | ARCHITECTURE.md 22 asks for simple plants in M1 |
| G20 | TEST-PLAN.md 4.1 `DeterminismTest` | `g01` at 10x and 0.1x wall speed | `g00`, with real pacing changed by test-only sleeps | Same proof on the M1 log |
| G21 | ARCHITECTURE.md 5.7 (`PowerModel` shared with the sim) | The sim battery uses `PowerModel` | Sim battery `V = Voc - I R` in M1; `PowerModel` with `JamWatch` (M5) | No consumer in M1 |
| G22 | ARCHITECTURE.md 22 (M5 lists `HealthReport`) vs TEST-PLAN.md 4.5 (`HardwarePartsTest` needs findings) | | The `HealthReport` structure in M1; the INIT report in M5 | `HardwareParts` must report missing devices now |
| G23 | ARCHITECTURE.md 6.2 (webcam "later milestone"); README decision 4 (webcam on USB 2.0) | | `WebcamIO` Inputs and a connected-only hardware IO | The interface is needed for `ioTriplets`; the pipeline and the USB question stay open |
| G24 | TEST-PLAN.md 5.1, 14 item 5 | `LoopTimer` and `TxCounter` are diagnostics | An arch rule limits their readers to `Robot`, `telemetry`, `logging`, and tests | Makes "never read by a decision" checkable |
| G25 | M0-REPORT.md ("`qb.timing` is not read yet, M1") | | `CpuBudgetTest` and the `qb.timing` reader wait for M2 with the measured factor | It is an M2 gate; M1 has no hub factor |

## 10. Open decisions: the defaults M1 runs on

Every one is the README.md 6 (or ARCHITECTURE.md 24) default, accepted by the user at the M0 start; the user may still
change any of them.

| # | Default used | Where M1 uses it |
|---|---|---|
| A4 (ARCH 24 #4) | No turret Y-signal: two servo writes per loop | `TurretIOHardware`, `TxBudgetTest` |
| A6 (ARCH 24 #6) | Keep the timed gate crank (no phase sensor) | `IndexerIO` gate output is a CR power, no feedback field |
| A9 (ARCH 24 #9) | No Pinpoint at INIT: no AUTO motion | Nothing moves on hardware in M1; recorded for M5 |
| A13 (ARCH 24 #13) | Match builds turn on competition mode in INIT; AUTO's stop never clears it | Shells unchanged; `ZeroAllocTest` runs with competition mode on |
| A14 (ARCH 24 #14) | Non-blocking REV 2m poll; swap for an analog laser only if FL-01 shows blocking | `WallSensorIOHardware`, `I2cSchedule` |
| L2 (amended 2026-12-14) | The Pinpoint reset waits for the first still second after the INIT confirm | M1 provides the request only; `GyroGuard` (M3) issues it |
| R-SPIN-1 (ARCH 24 #38) | Hold on a heading disagreement | M3; nothing in M1 drives on a doubtful heading (5.2 start rule) |
| CG2 (ARCH 24 #24) | Lift soft limits 2 to 148 mm | Sim lift hard stops at 0 and 150 mm; `QbConfig` values unchanged |
| FL-16 | Yes, under A10; until then the sim's gyro-zero model is the TEST-PLAN.md 13 item 14 estimate | Sim Pinpoint plant |
| DOCK (ARCH 24 #28), Shovel v2 (#36) | [WAIT SHOVEL-SPEC-v2] | `ShovelIO` placeholders |
| Decision 4 (webcam on USB 2.0, M0-REPORT) | Open; no code depends on it | `WebcamIO` no-op |

## 11. Commands

PowerShell, from `code\QueenBee` (or a worktree's `QueenBee`), in the foreground:

```powershell
$env:JAVA_HOME = "C:\Program Files\Eclipse Adoptium\jdk-17.0.19.10-hotspot"
.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.arch.*"
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.sim.*"
```

From `code/`: `python tools/kinetic/pin.py --check`; `python tools/guards/check_public.py`; `sh tools/precheck` (LOG
phase B). Results: `QueenBee/TeamCode/build/test-results/testDebugUnitTest/*.xml`. Worktrees (allowed; never
`--force`, never removed by a worker): `git worktree add .worktrees/m1-<package> <SEAM commit>` from `code/`, then copy
`QueenBee/local.properties` into the worktree.

## 12. Suggested commits (the main session makes them; "KEYWORD: short description", grouped, no trailer)

1. `REMOVE: Retire the skeleton snapshot publisher and its tests` (reason: `Publisher` with `Kinetic.inputs` replaces it)
2. `ADD: IO seam, loop core, tuning shadow, and publisher` (SEAM)
3. `ADD: Hardware IOs and HardwareParts` (HARDWARE)
4. `ADD: Desktop sim world, Pedro bridge, and the Pedro spike verdict` (SIM)
5. `ADD: Input log, WPILOG, replay, and the M1 golden log` (LOG)
