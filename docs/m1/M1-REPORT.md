# M1 report: IO seam and worlds (integrated)

Status: **integrated and green, staged, not committed.** The four package diffs (SEAM, HARDWARE, SIM, LOG) are applied
to the main working tree in that order with `git apply --3way --index`, with no conflicts. The cross-package wiring,
the handoffs, and LOG phase B are done. The main session reviews and commits (section 8).

## 1. Results

| Check | Result |
|---|---|
| `:TeamCode:assembleDebug` | passes |
| `:TeamCode:testDebugUnitTest` | **530 tests, 0 failures, 2 skipped** (95 classes). The 2 skips are the M0 ones (`KineticManifestTest`, `QbConfigInvariantsTest`). |
| `sh tools/precheck` | **passed**: public-repo guard clean (678 files), config generator tests 61 OK, guard tests 16 OK, `emit.py --check` matches, `pin.py --check` matches (127 files, tree, and the new log-header pin), APK build and unit tests green |
| Untouched | nothing under `com/kinetic/**`, `docs/design/**`, or `config/generated/**` changed (checked against the index before integration); the CAD was never read or run |

Tests by package: arch 51, budget 4, config 18, config.generated 63, core 28, drive 31, io 29, io.hardware 67, kinetic 10,
localization 48, logging 34, replay 14, sim 21, superstructure 65, root (`RobotLoopTest`) 11, others (auto.routes, game,
shot, subsystems, telemetry, teleop) 33.

## 2. Done-when gates (M1-PLAN.md 1)

| Gate | Tests | Result |
|---|---|---|
| Sim drives a square under Pedro | `SimSquareTest` 4/4 | IDEAL and CHARGED, full and simple plant: ends within 1.0 to 2.8 mm and 0.05 deg (limit 25 mm, 2 deg [est]) |
| `ReplayParityTest` bit for bit on `g00-m1-square.wpilog` | 3/3 | every output and the loop context equal on all 636 loops; a seeded change is found and named (`Outputs/Drive`, both values, last 5 input changes) |
| `InputsRoundTripTest` | 3/3 | every field of every Inputs and Outputs class, with a self-test that catches a dropped field |
| `TxBudgetTest` | 1/1 | INIT 3.21, IDLE 3.30, DRIVING_QUIET 5.96 transactions per loop (ceilings 3.5, 5.5, 10.5), exact counts in `tx-golden.json` |
| `ZeroAllocTest` in match mode | 3/3 | `idle` with competition mode on and the input log recording: **0 bytes** per 10,000 loops. `drive-square` (laps, 76 path starts per window): best window 3,069 B per loop, inside the Pedro allowance (4,000 B per loop + 1,500 B per start). Kinetic in competition mode: 0 bytes |
| `UpdateOrderTest` | 1/1 | the 17 steps in order, reads before logic, writes after, `recordInputs` before fusion, `Kinetic.loop()` once and last, one clock read |
| Spike verdict | `PedroTimeSourcesTest` 4/4, `PedroHeadingInterpTest` 2/2, `docs/m1/PEDRO-SPIKE.md` | **V1: real Pedro everywhere**; the 5 Pedro classes that read the clock are listed and held; `SimFollower` not built |
| TEST-PLAN 12 extras | `CachedMotorTest` 11, `CachedServoTest` 7, `CachedCrServoTest` 4, `I2cScheduleTest`, `HubBulkTest` 9, `EhLinkWatchTest` 8, `DeterminismTest` 3/3 | all pass; determinism: same seed twice, a forked JVM, and replay at 10x and 0.1x pacing give the same output hash |
| `ArchitectureTest` | 19/19 | `ioTriplets` green (16 IOs each with hardware, sim, and replay versions), Pedro import seam, wall-clock scan, G24 diagnostics readers, new pure Kinetic names |
| Kept M0 tests | all green | the 4 retired `SnapshotPublisherTest` cases are gone with the class |
| Precheck and pin | see section 1 | green |

Other hard gates named by the packages all pass, including `RobotLoopTest` 11 (nothing moves in INIT, staggered
enables, drive exception to sticks-only, NaN guard, STOP), `ShovelOwnerTest` 3, `ShovelContractTest` 5,
`NoStrayGyroZeroTest` 2, `OdometryWrittenOnceTest` 5, `FieldTruthEntryTest` 3, `ReplayGapTest` 2,
`SimTruthIsolationTest` 2, `ManualBulkCacheTest` 3, `TuningCeilingsTest` 9, and the new `LogDiagnosticsTest` 1.

## 3. What works

- **One robot loop for every world.** `Robot` runs the 17-step update on any `Parts`: `HardwareParts` (robot),
  `SimParts` (desktop, test code), `ReplayParts` (a log), `FakeParts` (unit tests). Each step runs inside
  `PhaseGuard` and is timed by `LoopTimer`; the clock is read once per loop.
- **Hardware IOs** for all 16 IOs with cached outputs, MANUAL bulk caching (one counted bulk read per hub per loop),
  paced I2C, the Expansion Hub link watch with quarantine and recovery, and a slow-write queue that never queues a
  stop. INIT never throws: a missing device becomes a HealthReport finding naming the port.
- **Pinpoint safety (AUTO-SPIN):** Queen Bee never zeroes the gyro on its own (`NoStrayGyroZeroTest`), never writes a
  position, never builds Pedro's `PinpointLocalizer`, sends CRC only at firmware 3 or newer, and reads the
  quaternion. `seedPose` marks its loop so AUTO can avoid starting a move on it (AUTO-SPIN 6.1 START rule). The
  twice-before-lost read-back, the (0, 0, 0) and NOT_READY rejection, `GyroStillCheck`, `HeadingCrossCheck`, and
  `SpinWatchdog` are M3 (section 5).
- **Desktop sim** with real Pedro 3.0.1 (`PedroBridge` owns the follower, `update(dt)` on the logged dt, legs end on
  `LegEnd`, never `isBusy()`), seeded, no wall clock, truth kept out of main code.
- **Input log and replay:** every loop's inputs and outputs go to a WPILOG through a preallocated ring and a writer
  thread; whole loops drop on an SD stall and replay stops there. The M1 golden replays bit for bit.
- **Shovel:** `ShovelIO` is FLOWER only, never a floor scoop. One writer (`subsystems/Shovel`, M5), no identifier
  contains Floor or Scoop (`ShovelOwnerTest`), and every value waits on SHOVEL-SPEC-v2 (section 4).

## 4. Integration work (beyond applying the four diffs)

| Item | What was done |
|---|---|
| Truth isolation vs the log | `SimTruthIsolationTest` exempts `logging/` and `io/replay/`: the log is the truth entry's only sink (`/Field/Truth` only in SIM logs) and replay parses it |
| `HubIO.beginLoop(loopIndex, tS)` | takes the loop's logged time (SIM handoff); hardware, sim, replay, and fake hubs use it, so the link-watch probe and the front-sensor range read follow the logged clock |
| `QbTuning` homes | new `Loop`, `Io` (static finals, [VERIFY]/[MEASURE]), and `DrivePath` (Foresight tunables, not while running; `LegEnd` tolerances live); `Led.MAX_CHANGE_HZ`. `OutputCache`, `LinkWatch`, `I2cSchedule`, `DtGuard`, `LoopTimer`, `HardwareParts`, `LedIOHardware`, `HubIOHardware`, `LedIOSim`, `LegEnd`, and `PedroBridge` read them |
| `MecanumMath.wheels(..., double[] out)` | non-allocating overload; `SticksDrive` uses it |
| `build.gradle` | forwards `-PupdateTxGolden`, `-PupdateGolden`, and `-PgoldenReason` to the tests |
| `pin.py` | `--write` also sets `LogMetadata.KINETIC_PIN`; `--check` fails if it differs from `kinetic.pin` |
| QB-AUTO text lines | `io/hardware/RobotLogText` sends `LogWriterThread` text lines to `RobotLog` |
| Diagnostics in the log | `InputRecorder.recordDiagnostics` (step 14, before `recordOutputs`): `/Loop/SlowWrite` `[kind, device, writes]` on a loop that ran one, `/Loop/Overrun` `[loop, periodMs, slowest, transactions, hard, (kind, device)...]` once per new overrun record. `ReplayGapTest`'s small ring went from 6,000 to 6,500 B for the two new header entries |
| LOG phase B | `ReplayHarness` (JUnit and CLI), `GoldenRuns`, `SquareRoute`, `TuningSnapshot`, the golden `g00-m1-square.wpilog` (302,522 B, 636 loops, seed 38063, CHARGED: INIT, the square, `LEG_SETTLE_S` changed at loop 300, STOP; sidecar `.json` with reason and SHA-256), `ReplayParityTest`, `FieldTruthEntryTest`, `DeterminismTest`, `ZeroAllocTest`, `pedro-alloc.json`, `kinetic-alloc.json` |
| `QueenBee/README.md` | package table updated to M1; the deleted `AxonServo`, `Devices`, and `Pads` removed |

Regenerate the golden only with a reason:
`.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "*ReplayParityTest" "-PupdateGolden=replay" "-PgoldenReason=..."`.

## 5. Handoffs left for later milestones

| Handoff | Goes to |
|---|---|
| OpMode shells build `HardwareParts.create(...)`, `new KineticPortLive()`, `Robot`, implement `MatchSource`, fill `MatchInputs.phase`, show `health()` at INIT, refuse START on a FATAL finding | M2/M5 |
| AUTO calls `seedPose` in INIT, never starts a move while `poseSeededThisLoop`, re-sends the start pose until a READY read confirms it (AUTO-SPIN 6.1), drives legs with `PedroBridge.follow` and `legState()` | M2/M6 |
| `PinpointSetup` (settings, read-back twice, CRC), `GyroGuard` (holds the reset; tighten `OdometryWrittenOnceTest` to exactly one), `PoseGuard` (reject (0, 0, 0) and NOT_READY), `GyroStillCheck`, `HeadingCrossCheck`, `SpinWatchdog` | M3 |
| `subsystems/Shovel` as the only shovel writer | M5, after SHOVEL-SPEC-v2 |
| Generated `QbConfig`: `Shovel.CHANNELS`, the second shovel port, `Directions.LED` (through the generator only) | CAD approval / SHOVEL-SPEC-v2 |
| Re-record `tx-golden.json` once turret and flywheel controllers exist | M5 |
| Wall laser volts-to-meters map (sim uses 1 V per m [est]) | FL-08 |
| Merge the two test fakes `core/CountingKineticPort` and `sim/SimKineticPort` | any time (test code only) |
| Log the HealthReport findings in the log header | M5 (INIT report) |

## 6. Left unverified

**[WAIT SHOVEL-SPEC-v2]** (`proposal/h/shovel-v2/SHOVEL-SPEC-v2.md` still does not exist): channel count
(`CHANNELS = 1` placeholder), ports, range, sim plant range. The shovel stays FLOWER only, never a floor scoop.

**[VERIFY] on the robot (FL-01 and later):** the over-current bit in the bulk data at SDK 12.0; `isParent()` picks the
Control Hub; `getBulkData` returns placeholder data on failure rather than throwing; REV 2m registers and the 8190 code;
S2 break-beam polarity; Color V3 transaction count; Limelight getters do not allocate; IMU orientation; EH frozen-value
thresholds; every port and direction until CAD approval; the START stagger on a real battery (brownout margin); zero
allocation on the Control Hub; Pedro allocation and GC pauses on the Control Hub; Foresight tuning (M9).

**[TUNE]/[MEASURE]/[est]:** the `QbTuning.Loop` and `Io` thresholds, slots, probe and gap limits;
`JAM_CURRENT_ALERT_A` 6.0 A; the Foresight gains (StarterBot values plus a 0.055 static push and a 0.5 braking cap,
found in the sim); the `LegEnd` tolerances; every sim plant constant; the 25 mm / 2 deg square tolerance; the
CHARGED timing costs; the sim Pinpoint starts with its settings applied and keeps its position on recalibrate
[MEASURE FL-16].

## 7. Gaps and choices

- **Wheel order FL, BL, FR, BR** (generated `Ports` and `MecanumMath`); M1-PLAN 3.2's "(FL, FR, RL, RR, Ports order)"
  contradicts itself.
- `hoodCommanded` and `visorCommanded` were added so a servo sends nothing in INIT and during the START stagger.
- `IntentSource` takes `(Inputs, LoopContext)`: pure core cannot import the root `RobotState`.
- `poseValid` is true only after a seed; there is no implicit origin seed.
- A WRITE failure skips the rest of that loop's writes. Whether it should also try to zero the drive is open (section 9).
- `HubInputs` has an extra `ehSampleNs`; `HubIO.beginLoop` takes the logged time (section 4).
- `KineticPort.forOpMode(Clock)` kept: on the robot it is the same monotonic clock, and replay passes the logged clock.
- `PedroBridge` copies Pedro's powers into `DriveOutputs` (M1-PLAN 5.2 had the shim write them), so the NaN guard and
  `Source.PEDRO` apply in one place.
- The Limelight SDK `pipelineSwitch` is a blocking HTTP call: sent only on a change, so choose the pipeline in INIT or
  move the switch to a worker (M7).
- The REV 2m range read plus interrupt clear is counted as one transaction but is two.
- Analog read failures set the IO disconnected but have no fault id of their own.
- `GapRegistryTest` checks little yet (13 of 16 adapters pending).
- `drive-quiet` is a serpentine that never crosses itself (a self-crossing path made Pedro jump to the end).
- **Golden choices:** INIT is 100 loops; the 0.1x replay check paces 30 loops around
  START (200 ms each) instead of the whole log, to keep the test short; the golden is cached once per JVM and every
  run restores `QbTuning` afterward (a replay applies logged tuning values).
- **Allocation:** Queen Bee code is held at exactly 0 bytes in the idle case. Pedro allocates about 3 to 4.5 KB per
  driving loop on the desktop JVM (windows fall as the JIT settles), so the Queen Bee lines inside the Pedro drive
  step (`PedroBridge`, `LegEnd`, the shims) sit inside the Pedro allowance rather than being isolated. The test uses
  the best of four 10,000-loop windows. The allowance files are ratchets: lower them when the test says so; raise
  only with a reason in the file.

## 8. Suggested commits (M1-PLAN 12)

1. `REMOVE: Retire the skeleton snapshot publisher and its tests`
2. `ADD: IO seam, loop core, tuning shadow, and publisher`
3. `ADD: Hardware IOs and HardwareParts`
4. `ADD: Desktop sim world, Pedro bridge, and the Pedro spike verdict`
5. `ADD: Input log, WPILOG, replay, and the M1 golden log` (includes the integration wiring of section 4)

Everything is staged together; splitting into these needs path-based staging. The package handoff files
(`docs/m1/handoffs-*.md`) are kept as the detailed record.

## 9. Open user decisions

- Whether a WRITE fault should also try to zero the drive (today it skips the rest of that loop's writes).
- SHOVEL-SPEC-v2: channel count and ports (one or two corner pivots).
- The README/ARCHITECTURE 24 defaults M1 runs on, still changeable: A4 (no turret Y-signal), A6 (timed gate crank), A9
  (no Pinpoint at INIT means no AUTO motion), A13 (competition mode on in INIT for match builds), A14 (non-blocking REV
  2m poll), L2 (Pinpoint reset waits for the first still second after the INIT confirm), R-SPIN-1 (hold on a heading
  disagreement), CG2 (lift soft limits 2 to 148 mm), FL-16, DOCK and Shovel v2 (#28, #36), and decision 4 (webcam on
  USB 2.0; AUTO-SPIN 6.2 suggests moving it to USB 3.0 behind a hub or dropping it).
- Limelight pipeline: fixed in INIT, or switched from a worker.

## 10. Review fixes (2026-12-14)

Both M1 reviews ([review-spec.md](review-spec.md), [review-rules.md](review-rules.md)) are worked through. They found no
blockers. Every major item is fixed, along with most minors. Spec findings are numbered 1 to 15; rules findings are
R1 to R18. Still **staged, not committed**.

**Results after the fixes:** `:TeamCode:assembleDebug` passes. `:TeamCode:testDebugUnitTest` runs **556 tests, 0
failures, 2 skipped** (98 classes; the same 2 M0 skips). `pin.py --check`, `check_public.py`, and `emit.py --check`
all pass, and nothing under `com/kinetic/**` or `docs/design/**` changed. Two goldens were regenerated, each with its
reason recorded in the file:
- `replay/g00-m1-square`: 633 loops. The seed and alliance are now logged inputs, the drive is always BRAKE, the
  Limelight pipeline defaults to -1, and an IMU read counts as 2 transactions. The square still ends ARRIVED x4.
- `budget/tx-golden.json`: I2C_READ goes from 171 to 177 per 150 loops in every case, because each IMU read is now 2
  transactions.

### Fixed

| Finding | Fix |
|---|---|
| 1 (seed and alliance not logged) | `MatchInputs` gains `alliance` and `seedSeq`/`seedXM`/`seedYM`/`seedHeadingRad`. `Robot.seedPose` only records a request. Step 3 copies the request into the inputs, step 4 logs it, and step 5 applies it when the sequence changes. A replay takes the seed from the log and ignores `seedPose`. `ReplayHarness.replayG00` has no setup hook any more, and `GoldenRuns.setup` is gone. New tests: `ReplayParityTest.aSeedCallDuringReplayIsIgnored` and `RobotLoopTest.theSeedIsALoggedInputAppliedOnTheNextRead`. `aChangedOutputIsFoundAndNamed` now changes a drive decision, not the seed. `MatchSource.alliance()` (default RED) feeds the hardware reading. |
| 2 / R3 (tunables read live) | New `config/TuningView`. `TuningShadow` implements it with the step-3 values and is exposed as `RobotState.tuning`. `LegEnd` reads its windows through the view. The counter is now an `AtomicInteger` (its `mutable-statics.txt` entry is removed). New arch test `TunableReadsTest.loopLogicReadsTunablesOnlyThroughTheView` checks every non-final `QbTuning` read outside `config/`. Its allowlist holds PedroBridge setup, the AxonFeedback conversion, and the M0 skeleton classes Robot does not run yet; listed entries can only be removed. New tests: one with two threads, and one where an edit lands mid-loop (in `TuningShadowTest` and `RobotLoopTest`). |
| 3 (FLOAT after a path) | `PedroBridge` never mirrors Pedro's brake flag, so the drive is always BRAKE. `DriveOutputs.safe()` sets BRAKE. Robot's STICKS_ONLY action, its non-RUNNING path, and STOP use `safe()`. This removes 4 MOTOR_MODE writes at each path start and end. New tests: `PedroBridgeTest.brakeStaysOnThroughAPathAndItsStop` and `RobotLoopTest.everySafeDriveIsBrake`. |
| 4 / R2 (servo PWM enable in INIT) | `CachedServo` and `CachedCrServo` queue no PWM enable, at INIT or after a hub recovery (`queueRecovery`). The SDK enables a channel on its first set, so only a commanded servo is driven [VERIFY FL-01]. `HardwarePartsTest` now asserts 13 INIT slow writes and no PWM enable on any servo. |
| R1 (Limelight switch blocks) | `LimelightOutputs.pipeline` defaults to -1, meaning no switch. A switch runs only in INIT, at most once per 1 s and 3 times per requested pipeline. A false return or a throw counts as a fault. `HardwareLoop.phase` is set by `MatchIOHardware`. New tests in `ReviewFixesIoTest` cover the default, a false return, a blocking call, and RUNNING. |
| 5 / R4 (Pedro exception swallowed) | `PedroBridge` rethrows the first failure, so `PhaseGuard` raises PHASE_DRIVE, logs it, and sets sticks-only. After that it stays on sticks. `PedroBridgeTest` is updated to match. |
| 6 / R5 (path on a held pose) | `poseTrusted = valid() && usedThisLoop()`. A refused Pinpoint reading also zeroes the held velocity. On an untrusted loop an active path outputs zero power with BRAKE (source `POSE_HOLD`). After 5 untrusted loops in a row it stops the follower, and `LegEnd` goes to the new `ABORTED` state. A path also refuses to start on an untrusted pose. New test: `PedroBridgeTest.anUntrustedPoseHoldsZeroThenStopsThePath`. |
| 8 / R7 (IMU cost) | `SdkDev` reads the quaternion and the angular velocity: 2 transactions, counted as 2 in hardware and in the sim. Yaw, pitch, and roll are computed from the quaternion by the new `math/Quaternions`, tested by `QuaternionsTest` [VERIFY FL-01 convention]. While RUNNING, `requestReinit` is refused and counted. |
| 9 (NaN keeps the last power) | `CachedMotor` and `CachedCrServo` send an exact 0 for a NaN or infinite power and count a fault. |
| 10 (no turning-path test) | `SimSquareTest` adds squares starting at heading 2.5 and -2.0 rad, plus one that turns 90 deg per leg and crosses +/-pi. They end within 2.0, 2.2, and 5.6 mm, and 0.05 to 0.11 deg. |
| 13 (EH slow writes while quarantined) | Motor, servo, and CR-servo slow writes are skipped while their hub is quarantined. |
| 14 / R11 (shovel scan) | `ShovelOwnerTest` also bans `ground` and `pick`, and it scans the sim shovel IO and plant (exactly 2 files). The shovel stays FLOWER only. `ShovelIO` now cites SHOVEL-SPEC-v2: one servo on EH servo 0, feedback on EH analog 0, one shaft through both pivots. So `CHANNELS = 1` and two-channel trim is moot; the values stay unverified until the CAD is approved. |
| R8 (CRC never on) | A Pinpoint version of 0 counts as no answer. The read is retried once every 25 loops, at most 10 times. The class comment now matches the code. New tests: `OdometryIOHardwareTest.aZeroVersionIsNoAnswerSoCrcIsNotLockedOut` and `...RetriedPacedAndCapped`. |
| R10 (sticks in AUTO) | `SticksDrive` outputs zero power in AUTO, both as the default and as the fallback. |
| R12 (G23 unmarked) | `TuningShadow` and `KineticSetup` carry `KINETIC-GAP G23: remove when ...` headers. |
| R14 (seam gap) | `ArchitectureTest.pureStarSeams` checks team-internal imports. Only the root `RobotState` and the two Pedro shims are allowed. |
| R15 (PhaseGuard too broad) | `VirtualMachineError`, `ThreadDeath`, and the SDK's `ForceStopException` (matched by simple name) are rethrown. Tests are added. |
| R16 (second clock read) | Kinetic's command clock is the loop's `ctx.nowNs`. |
| R17 (phase read failure) | `MatchIOHardware` keeps the last good phase when a read throws, and counts the failure. Test in `ReviewFixesIoTest`. |
| R18, part | The `ci.yml` comment now says the M1 sim runs inside build-test. |

### Remains

- **7 (step faults not logged):** a robot-log replay still diverges after a READ or BULK_CLEAR exception. Fixing this
  needs a logged per-loop fault mask, and replay has to re-apply the same safe action. That is planned with the M2 log
  wiring.
- **R9 (stale seed offset):** the offset is not re-taken after a Pinpoint reset, recalibration, or restart. This needs
  an `OdometryInputs` reset counter and lands in M3, with the "re-send until confirmed" handoff.
- **11 / R6 (allocation gate):** `ZeroAllocTest` still measures only the sim parts, and it counts the bridge and shims
  inside Pedro's allowance. The SDK IMU getters still allocate [MEASURE FL-01].
- **12 (DRIVING_QUIET turret power):** M1 has no mechanism hook that could script turret power. It will be added when
  the M5 turret controller exists, and the tx golden will be re-recorded then.
- **R13 (false EH link loss at a hard stop):** the frozen-value rule needs a motor-load exemption. This waits for FL-01
  data.
- **R12, part:** `GapRegistryTest` still skips adapter rows that have no path, so G23 and G25 are not checked by the
  registry test (the header test does check G23).
- **R18, rest:** deleting the workflow-named handoff files and stubs in `docs/m1` needs the user's approval.
- **15 (process):** HEAD is still `4c411a8`. The main session should commit M0 first, then M1 by path. `git add -A`
  also staged the non-M1 edits to LICENSE, `QueenBee/KINETIC-LICENSE.md`, and README.md, and the untracked NOTICE.
- **Hub checks [VERIFY FL-01]:** that the first `setPosition` enables PWM, the quaternion yaw/pitch/roll convention,
  how long `IMU.initialize` blocks, and the shovel range clamp at the IO. The clamp waits for the Axon range and the
  CAD approval.
- The M0 skeleton classes on the `TunableReadsTest` allowlist must switch to `RobotState.tuning` when they are wired
  (M3 to M6).
