# M1-SEAM handoffs (serial base, first)

BASE: `fbb7f1e7a6e4c615286cb54655a834c29700dcb5` (the `git stash create` of main with the Docs pass and M0 staged; "WIP on
main: 4c411a8"). INTEGRATE takes `git diff --cached --binary fbb7f1e7a6e4c615286cb54655a834c29700dcb5` from this worktree.

State: `:TeamCode:assembleDebug` passes. `:TeamCode:testDebugUnitTest` ran 352 tests: 1 failed, 2 skipped (both skips were
already there: KineticManifestTest and QbConfigInvariantsTest). The one failure is the expected
`ArchitectureTest.ioTriplets` (48 violations = 16 IOs x hardware, sim, replay; G11). `tools/kinetic/pin.py --check` and
`tools/guards/check_public.py` are clean. SEAM added 78 tests, plus 4 rules and 1 scanner self-test in ArchitectureTest.

## Handoffs (one line per item: file needs change because reason)

- `kinetic/KineticSetup.java` needs to register a Kinetic tunable listener once (`Kinetic.addTunableListener`) whose only body is `TuningShadow.bump()`, because G15 runs the tuning diff only when that counter moved, so without it a dashboard change never reaches `TuningInputs` or the log.
- `kinetic/` (KINETIC or HARDWARE owner) needs the production `core.KineticPort` implementation: `setupOnce` = the existing `KineticSetup` latch; `forOpMode(clock)` = `KineticCommands.setClock(() -> clock.nowNs() * 1e-9)`; `afterOpMode` = clear that clock; `loop`, `inputs`, `pose`, `competitionMode`, `isCompetitionMode`, and `pedroAdapter` pass straight through to `Kinetic`. This is needed because `core` is pure and cannot import `com.kinetic.Kinetic`, and `Robot` only talks to Kinetic through the port.
- `opmodes/*` (the match programs, M2) need to build `new Robot(parts, MonotonicClock.INSTANCE, kineticPort, hooks)`, call `robot.update()` once per loop and `robot.stop()` when the OpMode ends, and fill `MatchInputs.phase` (INIT, then RUNNING after START, then STOPPED), because `Robot` gates every write on that phase (G18).
- `opmodes/*` AUTO (M2/M6) needs to call `robot.seedPose(x, y, h)` during INIT and must not start a move while `state.poseSeededThisLoop` is true, because of AUTO-SPIN.md 8 ("never start a move on the loop the pose is seeded"). The seed only applies an offset and never writes to the device.
- `io/hardware/*IOHardware` (HARDWARE) needs one class for each of the 16 IOs, because of `ioTriplets` (G11). The rules for those classes are:
  - Each sends outputs through `OutputCache.shouldSend`, paces I2C reads with `I2cSchedule`, watches the EH link with `LinkWatch`, and sends mode, PIDF, and Pinpoint requests through `SlowWriteQueue`.
  - Each counts every transaction with `TxCounter.add(kind, device)`.
  - `HubIO.beginLoop` does the bulk clears.
  - `DriveIOHardware` sends `DriveOutputs.power(i)` in FL, BL, FR, BR order.
  - `ShovelIOHardware` sends exactly `ShovelIO.channelsToSend(out, channels)` channels.
  - `OdometryIOHardware` turns the `OdometryOutputs.request*` flags into `SlowWriteQueue.Kind.PINPOINT_*` and has no position write.
- `io/hardware` tests (HARDWARE) need `NoStrayGyroZeroTest` and `OdometryWrittenOnceTest` (G8), because SEAM's surface (request flags only) makes them possible but the call sites are in the hardware IOs.
- test `sim/**` (SIM) needs `XxxIOSim` for all 16 IOs plus `SimParts`, counting transactions with the same shared `io` policies, because of G3 and G11.
- `io/replay/**` (LOG) needs `ReplayParts`, with `replaysExtras()` returning true and `readExtras(timing, tuning, worker)` filling the logged values, because `Robot` then applies the logged tuning through `TuningShadow.apply` instead of diffing, so replay stays exact.
- `logging/*` (LOG) needs to implement `InputRecorder` through `Inputs.write` and `Outputs.write` into `LogRecord`, and to log the `LoopTimer` overrun record and `SlowWriteQueue.lastKind/lastDevice`. The reasons are the G11 replay leg and the M1-PLAN 3.6 log content.
- `config/generated/QbConfig.java` (through the config generator; never by hand) needs `Shovel.CHANNELS` (1 or 2), because `ShovelIO.CHANNELS = 1` is a placeholder [WAIT SHOVEL-SPEC-v2] (`proposal/h/shovel-v2/SHOVEL-SPEC-v2.md` does not exist).
- `config/QbTuning.java` needs homes for the [TUNE] constants that SEAM keeps in its own files, because QbTuning is not a SEAM file. Once QbTuning has them, the classes read QbTuning. The constants are:
  - OutputCache: `MOTOR_THRESHOLD` 0.005, `SERVO_THRESHOLD` 0.001, `KEEP_ALIVE_PERIOD` 5.
  - LinkWatch: `FROZEN_LOOPS` 5, `PROBE_PERIOD_S` 0.5, `PROBE_MAX_NS` 25 ms.
  - I2cSchedule: the slot moduli and `FRONT_PERIOD_S` 0.033.
  - DtGuard: `DT_CAP_S` 0.05, `LONG_GAP_S` 0.15.
  - LoopTimer: the 20 ms and 40 ms overrun lines.
- `math/MecanumMath.java` needs a non-allocating overload, `wheels(forward, left, turn, double[] out)`, because `drive/SticksDrive` currently inlines the mix to keep the loop allocation-free.
- `subsystems/Shovel.java` (M5) is the only file `arch/ShovelOwnerTest` lets write `ShovelOutputs.commanded` and `positionCmd`, and it must not name Floor or Scoop. This follows the user's rule (2026-12-13) that the shovel is for FLOWERs only, never a floor scoop.
- `drive/PedroBridge.java` (M2/M6) needs to implement `drive.DriveStep` and write through `DriveOutputs.setAll(..., Source.PEDRO)`, so the NaN guard latches DRIVE_NAN with the right source.

## Design gaps and deviations (from M1-PLAN.md 3)

- DriveOutputs wheel order: M1-PLAN 3.2 says "(FL, FR, RL, RR, `Ports` order)", which contradicts the generated `Ports` (FL, BL, FR, BR = CH motor 0 to 3) and `MecanumMath.wheels`. I used FL, BL, FR, BR (`DriveOutputs.FL/BL/FR/BR`).
- Servo enable flags: I added `ShooterOutputs.hoodCommanded` and `IntakeOutputs.visorCommanded`, false by default (the shovel already has `commanded`), so that "send nothing" can be expressed for a servo in INIT and during the stagger.
- `core.IntentSource.update(Inputs, LoopContext)` does not take `RobotState`, because pure `core` may not import the impure root package. `drive.DriveStep` (`drive` is pure*) does take it.
- `OdometryOnlyPose` reports `poseValid` only after a seed. There is no implicit seed at the origin. A seed is applied at the next connected, READY, finite reading. A non-READY or NaN reading holds the last pose.
- `PhaseGuard` safe actions:
  - CLOCK zeroes dt and re-seeds.
  - BULK_CLEAR, READ, and INTENT give safe outputs for everything that loop.
  - The record steps turn logging off for the OpMode.
  - FUSION holds the pose (untrusted).
  - DRIVE switches to SticksDrive for the OpMode.
  - WRITE skips the rest of that write step.
  - PUBLISH, KINETIC_LOOP, and LOOP_TIMER turn off for the OpMode.
  - Every other step gives safe mechanisms.
- Stagger at START (k = loops since START):
  - k=1: drive and turret.
  - k=2: adds shooter, indexer, intake, and shovel, with the flywheel and roller powers held at 0 (servos only).
  - k>=3: adds the lift and full powers.
  - INIT writes zero drive plus led, odometry and IMU requests, walls, limelight, webcam, and gamepads. No mechanism IO is written.
  - STOPPED writes safe outputs to everything.
- G24 rule scope: `LoopTimer` and the `tx*` reader methods are allowed in `Robot`, `telemetry/**`, `logging/**`, and the two classes themselves. `TxCounter.add` (the writers) is allowed everywhere.
- `bannedCalls` now exempts `System.nanoTime` in `core/MonotonicClock`, the one clock source in core (M1-PLAN 3.1). The new `wallClockScan` rule allows wall-clock reads in `core/MonotonicClock`, `io/hardware/**`, and `logging/LogWriterThread` only.
- Pedro seam rule: main code may import Pedro only in `drive/PedroBridge`, `io/hardware/PedroLocalizerShim`, and `io/hardware/PedroDrivetrainShim`. Test code may import it only under `sim/**` and `drive/**`.
- The `LoopTimer` source is a `NanoSource` (default `MonotonicClock`), not the loop `Clock`. Timing reaches decisions only through `TimingInputs`, which hold the medians of earlier loops and are logged and replayed.
- `HubInputs` has an extra `ehSampleNs`. `Inputs.GROUPS = 19` (16 IO groups plus timing, tuning, and worker). `Topics.inputsGroup(i)` follows `Inputs.group(i)`. `Topics.LOOP`, `FIELD_TRUTH`, and `FRAME_PEDRO` were added.
- `TuningShadow` handles double, int, long, boolean, double[], int[], and double[][] fields. There is one slot per scalar and one per array element. QbTuning has 0 unsupported fields (tested). `config.TuningShadow#changes` was added to `mutable-statics.txt`.
- `SlowWriteQueue.Kind` has no power, position, or stop kind (tested), so a stop is never queued.
- The retired classes `telemetry/SnapshotPublisher`, `RobotSnapshot`, and `TelemetrySink`, and the test `SnapshotPublisherTest`, were deleted (`git rm`). They are replaced by `telemetry/Publisher` (`@PortedFrom` the skeleton SnapshotPublisher) and `telemetry/LoopStats`.

## [VERIFY]

- [WAIT SHOVEL-SPEC-v2] The shovel channel count (1 placeholder), its feedback, and its ports. Every shovel value waits for the v2 spec and the CAD approval.
- [VERIFY] The [TUNE] constants listed above need checking on the robot: the I2C slots, thresholds, keep-alive, EH probe 25 ms, dt cap 0.05 s, long gap 0.15 s, and the 20 ms and 40 ms overrun lines.
- [VERIFY] The stagger timing at START on the real battery (brownout margin with the drive and turret on the same loop).
- [VERIFY] The loop allocates nothing on the robot. Unit tests cannot prove this; check with an allocation tracker in a TeleOp run.
- [VERIFY] If WRITE throws partway, the IOs already written keep their new values and the rest keep last loop's until the next loop. Confirm this is acceptable, or add a drive-zero attempt on a WRITE fault.
