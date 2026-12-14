# M1-HARDWARE handoffs (parallel)

BASE: `62b5b9373627fbd2a0b6d6b1269a1c5d756e7bca`. This is the `git stash create` of the finished SEAM worktree
(`.worktrees/m1-m1-seam-serial-base-first-`), which holds every SEAM file staged on top of SEAM's own BASE
`fbb7f1e7a6e4c615286cb54655a834c29700dcb5`. INTEGRATE takes `git diff --cached --binary 62b5b9373627fbd2a0b6d6b1269a1c5d756e7bca`
from this worktree **after** SEAM's diff has been applied. The diff contains only HARDWARE files.

**State.** `:TeamCode:assembleDebug` passes. `:TeamCode:testDebugUnitTest` ran 436 tests: 1 failed and 2 skipped. The
skips are the same two SEAM had. The one failure is the expected `ArchitectureTest.ioTriplets`: 32 violations, which are
the 16 IOs missing their sim and replay versions. Every hardware leg is now present. HARDWARE added 84 tests and broke no
SEAM test. `tools/kinetic/pin.py --check` and `tools/guards/check_public.py` are both clean.

**Built.** In `io/hardware`:
- **Builder and shared state:** `HardwareParts` (implements `Parts`; `@PortedFrom` Devices), `DeviceSource` with
  `HardwareMapSource`, `HardwareLoop` (the shared per-loop state), and `MatchSource` (public, for the OpMode shells).
- **Hub and outputs:** `HubIOHardware` with `HubBulk`, `CachedOutput` with `CachedMotor`, `CachedServo`, and
  `CachedCrServo`, and `SlowTarget`.
- **Devices:** the package-private `Dev` adapter interfaces with their live `SdkDev` versions; the Pinpoint adapter lives
  inside `OdometryIOHardware`.
- **IOs:** `AxonFeedback`, plus all 16 `XxxIOHardware` classes.
- **Removed:** `AxonServo`, `Devices`, and `Pads`.

In `kinetic`: `KineticPortLive`, plus the M1 additions to `KineticSetup` (`LISTENER`, `forOpMode`, `afterOpMode`).

## Handoffs (one line per item: file needs change because reason)

- `opmodes/*` (M2/M5) needs to build `HardwareParts.create(hardwareMap, gamepad1, gamepad2, matchSource)` and
  `new KineticPortLive()`, and to implement `io.hardware.MatchSource` over `isStarted`/`opModeIsActive`/`isStopRequested`
  (INIT, then RUNNING, then STOPPED), because with no source `MatchIOHardware` reads INIT forever and nothing moves.
- `opmodes/*` (M2) needs to print `parts.health()` on the INIT screen and to refuse START on `hasFatal()`. The FATAL
  findings are the drive motors, the Pinpoint, and the Control Hub. The reason: `HardwareParts` never throws, so this
  report is the only place a missing device shows up.
- `localization/PinpointSetup.java` (M3) needs to set `OdometryOutputs.requestWriteSettings` (and the `settings*` values
  from QbConfig) once in INIT, then `requestReadback`, compare the result, and ask again **twice** before calling the
  settings lost. Also `requestCrc` when `OdometryInputs.deviceVersion >= 3`. The reason: the hardware IO acts only on the
  rising edge of each request and reports a single read, and a failed REV I2C read returns 0 with no throw (AUTO-SPIN.md
  8.2).
- `localization/GyroGuard.java` (M3) needs to hold `requestResetPosAndImu` until `OdometryInputs.status` shows the zero
  happened, and to tighten `arch/OdometryWrittenOnceTest.aWholeOpModeWithSeedsWritesNoPosition` from "at most one" to
  "exactly one" reset per OpMode. The reason: in M1 nothing asks, so the device gets no write at all.
- `localization/PoseGuard` (M3) needs to reject an exact (0, 0, 0) pose and NOT_READY reads, because
  `OdometryIOHardware.connected` stays true when an I2C read fails silently with zeros (AUTO-SPIN.md C3). Only CRC (with
  status FAULT_BAD_READ) or the guard can catch it.
- `config/QbTuning.java` needs `JAM_CURRENT_ALERT_A` (about 6.0 A [est, MEASURE]), because `HardwareParts` keeps it as a
  package constant until JamWatch (M5) owns it (ARCHITECTURE.md 7.2). It also needs `LedIOHardware.MAX_HZ` 5 and
  `HubIOHardware.EH_COMMANDED_MIN` 0.1 [TUNE].
- `config/generated/QbConfig.java` (through the generator) needs `Directions.LED` and the shovel v2 channel-1 servo and
  feedback ports, plus `Shovel.CHANNELS`. The reasons: the LED is built FORWARD by hand, and shovel channel 1 is built
  missing ([WAIT SHOVEL-SPEC-v2]; `proposal/h/shovel-v2/SHOVEL-SPEC-v2.md` did not exist when this package started).
  `HardwareParts` adds one PLACEHOLDER finding for the shovel.
- `subsystems/Shovel.java` (M5) is the only writer of `ShovelOutputs` (`ShovelOwnerTest`). The FLOWER shovel is for
  FLOWERs only, never a floor scoop. `ShovelIOHardware` sends nothing while `commanded` is false and knows no pose.
- `QueenBee/README.md` needs the `io/hardware` row to list `HardwareParts`, `HubIOHardware`, the Cached outputs, and the
  16 `XxxIOHardware` instead of `AxonServo`, `Devices`, and `Pads`, because those three were deleted (M1-PLAN.md 4).
- test `sim/**` (SIM) and `io/replay/**` (LOG) need their 16 legs each, because `ioTriplets` now lacks only those (G11).
- `logging/*` (LOG) may want `HardwareParts.health()` lines and the per-device `Faults` counts (names come from
  `Ports`) in the log header, because the hardware IOs count every caught SDK exception there.
- `core/KineticPort.forOpMode(Clock)` (SEAM) may want the loop's single time reading (the logged `loopTimeS`) instead of
  a `Clock`, because KINETIC-PLAN.md 5 says Kinetic timers see "the loop's one clock read". `KineticPortLive` passes
  `clock.nowNs() * 1e-9`, which is a fresh read each time Kinetic asks. On the robot this is the same clock; in replay the
  two only match if the replay clock is the logged one.

## Design gaps and deviations

- **Robot does not plan the paced I2C or pick the keep-alive.** `HubIOHardware.beginLoop` (step 2) does both: the
  hardware clock read for `tS`, `OutputCache.beginLoop`, and `I2cSchedule.plan(...)`. It uses the pacing flags the last
  write phase left (`frontArmed`, `docking`, `burstRequested`, kept in `HardwareLoop`).
- **The hardware clock is read in io/hardware** (once at step 2 and around each timed read: `readNs`, `ehProbeNs`,
  `frontReadNs`, `s1ReadNs`). This follows ARCHITECTURE.md (io/hardware is impure), but these stamps are not the
  loop's logged time.
- **CH_RESET evidence in the hub only.** A failed CH bulk read followed by a good one sets `chResetSuspect`, marks every
  CH output dirty, and re-queues every CH setup. The second piece of evidence (a turret or Pinpoint count jump) belongs to
  the logic layer (M3/M5), which reads `chResetSuspect`.
- **Brake and run mode.** `MOTOR_MODE` carries both, in one slow write. RUN_WITHOUT_ENCODER is sent once per setup
  (INIT and recovery), never as an encoder reset (STOP_AND_RESET_ENCODER is never used: zero offsets live in
  TurretZero/LiftMachine).
- **The motor direction is set on the motor object at build time**, not as a slow write. The SDK stores it locally and
  negates both power and position. `TurretIOHardware` and `LiftIOHardware` undo the motor object's *current* direction
  before applying their own encoder sign (N30), so a later direction change cannot flip them.
- **Limelight `pipelineSwitch` is a blocking HTTP POST** in the SDK (`Limelight3A.java:308`). `LimelightIOHardware` sends
  it only on a change and never sends a negative index, but a change during RUNNING blocks the loop thread for one HTTP
  round trip. The pipeline should be chosen in INIT (M4), or the switch moved to a worker.
- **Analog read failures** (feedback, lasers) set the IO's `connected` false but have no `Faults` id of their own. They
  are bulk-cache reads that should not throw.
- **The REV 2m** is read at register level through `Rev2mDistanceSensor.getDeviceClient()` (status poll 0x13, range
  0x1E, interrupt clear 0x0B). The SDK's `getDistance` (a blocking loop) is never called. The range read plus clear
  counts as one `I2C_RANGE_READ`, but it is two I2C transactions [VERIFY].
- **GapRegistryTest is mostly pending.** 16 registry rows, 13 adapters not built yet (they print rather than fail). The
  test fails only on a `KINETIC-GAP` header that is in no registry, or on a built adapter that is missing its header.
- **No new mutable statics.** `KineticSetup.LISTENER` is a `static final` listener, and the existing `done` latch stays
  on the allowlist.

## [VERIFY] (FieldLab FL-01 on the robot)

- [VERIFY] `isMotorOverCurrent` is in the bulk data at SDK 12.0 (ARCHITECTURE.md 6.2). If it is not, JamWatch's current
  leg needs the fallback.
- [VERIFY] The Control Hub is the `LynxModule` with `isParent() == true`, and the Expansion Hub the one without.
- [VERIFY] `getBulkData()` returns placeholder data (`isFake()`) on failure instead of throwing, which is how the hub sees a
  failed read.
- [VERIFY] The REV 2m register map and the out-of-range code (`RANGE_INVALID_MM` 8190); the transaction counts of the poll
  and of the range read plus clear.
- [VERIFY] S2 break-beam polarity: blocked = receiver low (`s2Blocked = !state`).
- [VERIFY] The Color V3's red, green, blue, alpha, and distance cost one I2C read, or several (counted as one
  `I2C_READ`).
- [VERIFY] [MEASURE] The Limelight `LLResult` getters do not allocate on the loop thread (`getFiducialResults` returns
  the parsed list).
- [VERIFY] The IMU orientation from `QbConfig.Imu` (`LOGO_FACING` RIGHT, `USB_FACING` UP) matches the mounted hub.
- [VERIFY] `HubIOHardware.EH_COMMANDED_MIN` 0.1 and `LinkWatch.FROZEN_LOOPS` 5 do not trip on a slow, steady EH motor.
- Hardware values (ports, directions, the current alert) stay unverified until the CAD approval.
