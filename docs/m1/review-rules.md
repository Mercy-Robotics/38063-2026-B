# M1 review: rules and robustness

Adversarial review of milestone M1 (IO seam and worlds) as it stands uncommitted in the main working tree (the staged and
unstaged diff against HEAD `4c411a8`, the new files, and [`M1-REPORT.md`](M1-REPORT.md)). Lens: house style, holds not
toggles, loop budget and zero allocation in match code, thread safety, the Kinetic roadmap rule, the IO seam, the
public-ready rules, and test quality. Review only: no code was edited. Date: 2026-12-14.

## Re-run results

| Check | Result |
|---|---|
| `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17) | BUILD SUCCESSFUL; 530 tests in 95 classes, 0 failures, 2 skipped (`KineticManifestTest.fieldLabPinMatches`, `QbConfigInvariantsTest.i14MassIsUnderTheCapAfterApproval`), as the report says |
| `python tools/kinetic/pin.py --check` | sha256 (127 files), committed tree, and log-header pin match; no file under `com/kinetic` in the diff |
| `python tools/guards/check_public.py` | clean (693 files) |
| `python tools/qbdata/emit.py --check` | 8 generated files match `data/` |
| Manual scans | no email address, local user path, person name, or host path in any changed file, the golden WPILOG, or its sidecar |

What holds up: the Kinetic copy is untouched; SDK hardware imports stay in `io/hardware` and `opmodes`; no wall-clock call
outside the allowed places; `ByteRing` is a correct single-producer, single-consumer ring; `LogWriterThread` never lets
the OpMode thread touch a file; `SlowWriteQueue` has no power or position kind; a thrown SDK write leaves its cache
channel dirty; no M1 code adds a toggle (the superseded `Controls`, `ControlSheet`, and `ModeSelector` are unwired and
marked `retireIn = "M5"`); the shovel is FLOWER only in every M1 class, with no floor pose; no gyro zero or position write
is issued by M1 code.

Severity: **blocker** = fix before the M1 commit; **major** = a rule or safety claim of M1 is wrong in code that ships;
fix before M2 wires `HardwareParts` into the OpMode shells; **minor** = fix when convenient, tracked.

No blockers: the OpMode shells still run no robot code, so none of the problems below can move the robot today.

## Problems

### R1 (major): Limelight pipeline switch is a blocking HTTP call on the OpMode thread, from loop 1, with no back-off

- `io/LimelightOutputs.java:10`: `pipeline` defaults to 0; `io/hardware/LimelightIOHardware.java:20`: `sentPipeline = -1`.
  So the first `applyOutputs` (INIT loop 0, `Robot.java:397`, run in every phase) calls `dev.pipelineSwitch(0)`
  (`LimelightIOHardware.java:86-97`).
- SDK `Limelight3A.java:101-103, 308-309`: `pipelineSwitch` is `sendPostRequest` with a 100 ms connect timeout and a
  **15,000 ms read timeout**.
- A `false` return or a throw leaves `sentPipeline` unchanged, so the call is repeated **every loop**, in INIT and while
  RUNNING (`LimelightIOHardware.java:91-95`).

Failure: an unplugged or still-booting Limelight costs at least 100 ms every loop; a Limelight that accepts the
connection but answers slowly stalls one loop for up to 15 s. Either one ends the match for the drive. The report
(section 7) notes the call blocks but treats it as an open decision. This breaks the loop-budget rule in match code.

Fix: send no pipeline unless one was asked for (default `pipeline = -1`, "no change"). Allow the switch only in INIT, at
most once a second and at most N times, with the result logged. Refuse it while RUNNING until the M7 worker owns it. Add a
`LimelightIOHardwareTest` case with a fake that returns false and one that blocks.

### R2 (major): servo PWM enables are queued at INIT and can move servos in INIT (breaks G18 "nothing moves in INIT")

- `io/hardware/HardwareParts.java:207-213` queues `queueSetup()` for every CH and EH output at build time.
  `CachedServo.java:46-50` and `CachedCrServo.java:46` offer `SERVO_PWM_ENABLE`. `Robot.java:401` runs one slow write
  per loop in every phase, INIT included. `HardwarePartsTest.java:181` locks in "7 servo PWM enables" at INIT.
- SDK `LynxServoController.java:214-233` sends `LynxSetServoEnableCommand` with no position. At OpMode stop the SDK puts
  every hub in failsafe, which disables the servos (`OpModeManagerImpl.java:506-508`). A new enable then drives whatever
  pulse the hub still holds [VERIFY on the bench].
- Worst case: AUTO ends with the turret CR servos moving, and TeleOp INIT re-enables them at that old pulse. `Robot`
  never writes the turret in INIT (`Robot.java:381-393`), so the turret drives into its hard stop for the whole
  transition. Positional servos (hood, visor, shovel) jump to the hub's held pulse in INIT. This also makes the new
  `hoodCommanded` and `visorCommanded` guards (report section 7) moot.
- The explicit enable is not needed: `internalSetPulseWidth` enables PWM itself on the first position write
  (`LynxServoController.java:351-352`). The design asks for a PWM re-queue only after a hub recovery (ARCHITECTURE.md
  5.6 and 7.2), not at INIT.

Fix: drop `SERVO_PWM_ENABLE` from the INIT setup. After a recovery, queue it only for channels with a last sent value
(`cache.lastSent(ch)` not NaN), and only while RUNNING. Better: mark them dirty and let the first position write enable
them. Change `HardwarePartsTest` to assert zero servo enables in INIT. Add a `RobotLoopTest` case: no slow write of a
servo kind runs before START.

### R3 (major): tunables are read live, so a Kinetic edit mid-loop is used before it is logged (replay is not exact)

- `config/TuningShadow.java:14-17` claims "the loop never reads a tunable that changed mid-loop unseen". The ledger says
  "3 logic reads `TuningShadow` only: APPLIED" (ARCHITECTURE.md ledger row 3, and section 15: "tuning changes only
  through logged inputs").
- Logic reads `QbTuning` statics directly: `drive/LegEnd.java:69-77` reads `QbTuning.DrivePath.LEG_*`. Those are tunable
  while running (`QbTuning.java:1033-1046`, no `whileRunning = false`). Kinetic writes the field on its reader thread,
  then calls the listener (`com/kinetic/core/Tunables.java:1261-1262`).
- If a write lands after step 3 (`Robot.java:291`, the diff) and before step 10 (the drive step), loop N uses the new
  value. The log records it at loop N+1, and replay applies it at N+1, so the outputs differ. The same split happens when
  more than `TuningInputs.CAPACITY` fields change: the robot uses all of them at once, but replay applies the overflow one
  loop later (`TuningShadow.java:130-133`). `ReplayParityTest` cannot see this, because nothing writes a tunable from
  another thread.

Fix: logic must read a per-loop copy that step 3 fills: shadow accessors, or a generated read-only view refreshed in
`diff` and `apply`. Kinetic's thread then never writes anything the loop reads. Add an arch rule: no `QbTuning.<non-final>`
read outside `config/` and `TuningShadow`. Add a test where a second thread flips `LEG_SETTLE_S` during step 10 while
replay parity still holds.

### R4 (major): a Pedro exception is swallowed: no alert, no log event, no PhaseGuard fault

- `drive/PedroBridge.java:194-197` catches the exception, calls `fail(e)` (`:216-222`), and switches to sticks.
  The class comment says "one alert by the caller's `PhaseGuard` rules; `failed()` tells it" (`:36-37`).
- Nothing reads `failed()` or `failure()` (grep: no caller in main code). `Robot.stepDrive` (`Robot.java:342-348`) never
  sees a throw, so `PHASE_DRIVE` is never raised, `guard.sticksOnly()` stays false, and the failure text is never logged.

Failure: during AUTO, Pedro throws and the robot silently stops following its path. The log holds no event, which is
exactly the kind of fault AUTO-SPIN.md 6.1 asks to make provable ("Proof for the next fault").

Fix: after `fail(e)`, rethrow once, so `PhaseGuard` raises `PHASE_DRIVE` and sets sticks-only. Or give `DriveStep` a
`faultOnce()` that `Robot` turns into an alert and a log event. Test: a follower that throws raises `PHASE_DRIVE` once
and the log carries the failure.

### R5 (major): an active path keeps following a held pose (stale position and velocity)

- `localization/OdometryOnlyPose.java:68-70`: a reading that is not READY, not connected, or not finite returns early
  and holds the last pose **and the last velocity** (`:87-93` are skipped).
- `Robot.java:316` sets `state.poseTrusted = pose.valid()` (seeded ever), not "used this loop". The `POSE_HOLD` safe
  action (`Robot.java:227-230`) is overwritten on the next loop and read by nobody.
- `PedroBridge.java:163-176` checks READY and the seed only when a path **starts**. Once a path is active, it calls
  `follower.update` and `LegEnd.update` every loop on whatever pose `RobotState` holds.

Failure: the Pinpoint returns NOT_READY or FAULT_BAD_READ (CRC), or drops off I2C mid-path. Pedro then drives on a frozen
pose: it sees no progress and keeps pushing, or it sees the held velocity and brakes against nothing, until the leg
budget runs out. AUTO-SPIN.md 6.1 says "Pedro must never act on a bad read".

Fix: set `poseTrusted = valid && usedThisLoop` (or allow a short counted hold), and zero the held velocity. While a path
is active and the pose is not trusted, `PedroBridge` sends zero power with BRAKE, keeps the path, and resumes after N good
readings. Tests: an odometry dropout mid-square holds still and then finishes, and the log names the hold.

### R6 (minor): the zero-allocation gate measures only the sim parts and only quiet loops

- `budget/ZeroAllocTest.java:22-47, 113-128` runs `MatchRunner` on `SimParts`. No `HardwareParts` IO
  (`CachedMotor`, `HubBulk`, `LinkWatch`, `OdometryIOHardware`, `ImuIOHardware`, ...) is ever measured, although it is
  the match code. Yet M1-REPORT section 2 says "Queen Bee code: 0 bytes".
- `meter.steadyState` (`:117`) passes if **any** of the 4 windows is 0. An allocation every 20,000 loops, or one only on
  events (an alert raised, a tuning change, a slow write, an overrun record, an EH quarantine), is never seen: the idle
  scenario has none of those.
- Known match-path allocations the test cannot see: `SdkDev.java:243-249` (three SDK objects per IMU read) and
  `PedroLocalizerShim.java` `update()` (documented and inside the Pedro allowance).

Fix: add a `HardwareParts`-on-`Fakes` idle case and an "events" case (raise and clear alerts, change a tunable, run slow
writes, force an overrun and an EH loss and recovery). Require every window after warm-up to be 0, not the best one.

### R7 (minor): the IMU read is three I2C transactions counted as one; a runtime IMU re-init blocks the loop

- `io/hardware/ImuIOHardware.java:64` counts one `I2C_READ`, but `SdkDev.java:243-249` makes three calls (yaw, pitch,
  and roll; angular velocity; quaternion), each its own read. In an IMU burst (every loop) `TxBudgetTest` under-reports
  by 2 per loop.
- `ImuIOHardware.java:90-93` queues `IMU_REINIT` on any rising `requestReinit`, in any phase. `:102` calls
  `IMU.initialize`, which blocks far longer than the 4 to 8 ms a slow write is budgeted for.

Fix: read the quaternion only and derive yaw, pitch, and roll in pure code (one transaction, no
`YawPitchRollAngles` allocation), or count 3. Refuse `requestReinit` while RUNNING (log the refusal), or move it to the
worker.

### R8 (minor): the Pinpoint firmware version can lock in at 0, so CRC is never enabled

`io/hardware/OdometryIOHardware.java:104-112` uses up its 3 tries in the first 3 INIT loops and counts a returned 0 as a
try. AUTO-SPIN.md 8.1 confirms that a failed REV I2C read **returns zeros and does not throw**. A Pinpoint still booting at
INIT therefore reads version 0 three times, and `requestCrc` is then refused for the whole OpMode (`deviceVersion >=
CRC_MIN_FIRMWARE`). The class comment (`:22`, "retried ... only if it threw") also disagrees with the code.

Fix: treat 0 as "no answer". Retry at a paced slot (for example once every 25 loops) through INIT, and log the firmware
once it is known.

### R9 (minor): the seed offset survives a Pinpoint zero or restart (AUTO-SPIN C1, C2, and the 6.1 START rule)

`OdometryOnlyPose.java:44-50, 72-83` computes the offset once from the READY reading it seeds on. A later
`resetPosAndIMU` or `recalibrateIMU` (`OdometryIOHardware.java` request handlers, M3's `GyroStillCheck`) or a Pinpoint
restart resets the raw pose and heading, and the old offset is then wrong: the heading jumps by the old offset, which is
the auto-spin mechanism. The M2/M6 handoff "re-send the start pose until a READY read confirms it" cannot catch this,
because an offset seed always "confirms" against the reading it came from.

Fix now, while M1 owns the request surface: keep the requested seed target, and re-seed on the first READY reading
after a reset or recalibrate request executes, or when the raw pose drops to exactly (0, 0, 0) at speed. Mark
`poseSeededThisLoop` again so no path starts on that loop. Tests for both.

### R10 (minor): sticks drive is the default and the fallback in every OpMode kind, AUTO included

`RobotHooks.java:27` defaults the drive step to `SticksDrive`, and `PedroBridge.java:156-158, 196` falls back to it.
`SticksDrive.java` drives from gamepad 1 whatever `opModeKind` is. In AUTO a worn, drifting stick (or a driver's touch)
moves the robot.

Fix: `SticksDrive` outputs zero unless `in.match.opModeKind == TELEOP`, and the AUTO fallback is a zero-power hold. Test.

### R11 (minor): the FLOWER-only shovel has no range clamp at the IO, and the two-pivot case has no disagreement stop

- `io/hardware/ShovelIOHardware.java:56-61` sends any `positionCmd` (clamped only to 0 to 1 by `CachedServo`). The
  FLOWER-only rule rests on the single-writer source scan alone.
- The v2 shovel is full width on two corner pivots that the shovel links rigidly. With one `positionCmd` for both channels
  and no per-channel trim, any calibration mismatch makes the two servos fight. Nothing compares the two feedback
  channels.
- `arch/ShovelOwnerTest.java:33` bans only `floor|scoop`, while `QbConfigInvariantsTest.java:239` also bans
  `GROUND` and `PICK`; `sim/ShovelIOSim.java:8` uses the word "pickup".

Fix [WAIT SHOVEL-SPEC-v2 for the numbers]: clamp `positionCmd` to the FLOWER-side range from the generated
`QbConfig.Shovel` in `ShovelIO.channelsToSend`, so that no writer can drive the shovel to a floor pose. Add a per-channel
trim, and a FAULT stop when the two feedbacks disagree by more than a band. Make `ShovelOwnerTest` ban
`floor|scoop|ground|pick`.

### R12 (minor): the G23 gap adapter is not headed, and the registry test cannot check it

KINETIC-PLAN.md 25 registers "G23: the listener half of `TuningShadow`" (and G25) as gap adapters, each to start with
`// KINETIC-GAP <id>: ... remove when ...`. `kinetic/KineticSetup.java:40-45` (`LISTENER`) and `TuningShadow.bump()`
carry no header. `kinetic/GapRegistryTest.java:41, 85` matches only backticked paths that contain a slash, so the
`TuningShadow` and G25 rows are always skipped: the test cannot fail for them.

Fix: add the KINETIC-GAP G23 header (replaced by Kinetic's loop-boundary apply, removal test named) to `KineticSetup`'s
listener. Teach the test to resolve a bare class name in the Adapter cell.

### R13 (minor): the EH frozen-value rule false-trips on a motor held against a hard stop

`io/LinkWatch.java:59-77` with `HubIOHardware.java:151-185`: a commanded EH motor plus an identical fingerprint for
`FROZEN_LOOPS` loops means `EH_LOST` and quarantine. The hardware rules use hard stops only, so a lift or another EH motor
held at power against its stop reads the same encoder value on every loop. The fingerprint's analog channels are the
shovel feedback (missing until SHOVEL-SPEC-v2) and two wall sensors that can sit at a steady rail value. The quarantine then
skips every EH write, stops included, for at least one probe period.

Fix: count a loop as frozen only when a commanded motor is expected to move (no hold state). Or add a bulk field that
always changes, or require a failed probe before quarantine. Test with a stalled lift held at power.

### R14 (minor): the pure* seam check does not look at team-internal imports

`arch/ArchitectureTest.java:150-166` runs `impureTeamImportsIn` for pure packages, but `pureStarSeams` (`:170-190`) does
not. `drive` (pure*) may therefore import `io.hardware`, `kinetic`, or `telemetry` classes unchecked. Today only the two
shims the plan allows are imported (`PedroBridge.java:19-20`).

Fix: run `impureTeamImportsIn` in `pureStarSeams`, with an allowlist of exactly `io/hardware/PedroLocalizerShim` and
`io/hardware/PedroDrivetrainShim`.

### R15 (minor): PhaseGuard catches every Throwable

`core/PhaseGuard.java:104`: it swallows `VirtualMachineError` (OutOfMemoryError, StackOverflowError), and also the SDK's
`OpModeManagerImpl.ForceStopException`, which `OpMode.terminateOpModeNow()` throws (SDK `OpMode.java:129-130`). The loop
then keeps running in a broken JVM state, or ignores a terminate request made from a hook.

Fix: rethrow `VirtualMachineError` and `ThreadDeath`. Document that `terminateOpModeNow` belongs in the shell, outside
`Robot.update()` (the pure core cannot name the SDK type).

### R16 (minor): Kinetic's command clock reads the live clock, not the loop's one reading

`kinetic/KineticSetup.java:77-80, 96-108` hands Kinetic a `KineticClock` that calls `c.nowNs()` live. Kinetic timers
(`waitSeconds`, commands, the 3-argument mechanism update) therefore read a second, unlogged time inside the loop, against
the "one clock read per loop" rule (ARCHITECTURE.md 15). Report section 7 keeps the choice.

Fix: pass a clock that returns the current `LoopContext.nowNs` (filled at step 1), so robot and replay see the same time.

### R17 (minor): a failed match-phase read drops a running robot back to INIT for that loop

`io/hardware/MatchIOHardware.java:34-36`: on a throw the phase becomes INIT. `Robot.java:327-329` then resets
`startLoop`, and `:381-393` stops writing every mechanism while the flywheel, intake, and indexer keep their last power,
then restaggers on the next loop.

Fix: on a failed read keep the last phase (and log the fault). INIT is the right default only before the first good read.

### R18 (minor): M1 file hygiene

`docs/m1/` holds four 4-line stub handoff files and four long files named after workflow labels (for example
`handoffs-m1-m1-hardware-parallel-worktree-code-worktrees-m1-hardware-.md`). They cite BASE commit ids of detached
worktrees that never reach `main`. `.github/workflows/ci.yml:13` still says "a sim-smoke job (M1)", which M1 did not add.

Fix: keep one `handoffs-m1-<package>.md` per package, drop the stubs and the dangling BASE ids, and update the CI
comment.

## Checked and clean

- Holds not toggles: M1 adds no binding; the only toggles are in the superseded, unwired M0 classes.
- Public-ready: guard clean; no names, addresses, user paths, or field CAD in the M1 files, the golden log, or the
  Kinetic fixture.
- Kinetic roadmap: no edit to `com/kinetic`; `KineticPortLive` is the one door; competition mode is respected by
  `PedroBridge` (`:189`) and costs 0 bytes.
- Thread safety of the log path: `ByteRing`, `LogWriterThread` (text queue, stop, failure), and `SlowWriteQueue`
  (single thread) are sound.
- Shovel: FLOWER only, one writer, no floor or scoop identifier, values marked [WAIT SHOVEL-SPEC-v2]
  (`proposal/h/shovel-v2/SHOVEL-SPEC-v2.md` still does not exist).
