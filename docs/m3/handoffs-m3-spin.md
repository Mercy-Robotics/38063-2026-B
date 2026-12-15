# M3 SPIN handoffs

BASE: `a56cba4a3d7b041e44eee7aa41e293b759e75966` (from `git stash create` on main after `git add -A`: the staged M2 diff
on top of 343be98). Worktree: `.worktrees/m3-spin` (detached). Nothing is committed. The SPIN diff is staged
(`git diff --cached --binary a56cba4a3d7b041e44eee7aa41e293b759e75966`).

**CORE phase A is not in BASE.** CORE phase A had not been committed when SPIN started, so the CORE contract files were
copied from `.worktrees/m3-core` into this worktree to compile against. These copies are **not staged** and are not part
of the SPIN diff. INTEGRATE must apply CORE phase A first, then this diff:
`localization/{GyroState,PoseSeed,RejectReason,TiltState,Trust,LocSignals,PoseState}.java`, `io/OdometryInputs.java`
(`resetCount`), and `io/hardware/OdometryIOHardware.java` (counts `resetCount`). `io/ImuOutputs.java` stays at BASE here,
because CORE's `fastHeading` field changes the logged bytes and CORE re-recorded the golden replay for it. SPIN does
not read `ImuOutputs`.

Gate (this worktree, JDK 17): `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` is green
with 803 tests, 0 failures, and 2 skipped. One skip is BASE's (`QbConfigInvariantsTest`). The other is SPIN's
`OdometryGuardTest.theFixtureTunablesMatchQbTuningLoc`, which runs once CORE's `QbTuning.Loc` is present. All 51 SPIN
tunable names, types, and defaults were checked by script against CORE's `QbTuning.Loc` and match.
`python tools/guards/check_public.py` is clean except the known pinned-Kinetic warning, and `tools/kinetic/pin.py
--check` passes.

## What SPIN built

All new classes are in `localization/`. They are pure Java, use SI units, and do not allocate after construction
(`OdometryGuardTest.everySpinGuardAllocatesNothingPerLoop` runs all eight together). Each class has a nested `Out` and
writes `LocSignals`; none calls `RangeLayer` or `PoseUncertainty` (G1). Every tunable is read through a `TuningView` slot
looked up at construction, and a missing name throws at construction.

| Class | Spec | Notes |
|---|---|---|
| `OdometryGuard` | 6.6.3 | `accept(odo, ctx, sig)`. Holds the last good pose. Two fault rules: `ODOM_FAULT_RUN` in a row, and `ODOM_FAULT_WINDOW` of `ODOM_FAULT_WINDOW_LOOPS`. A reset is confirmed by `ODOM_RESET_CONFIRM` agreeing READY readings. A landed write seen through `resetCount` is also confirmed after that many clean readings, so `T` is always re-taken (M1 R9). Exposes the shared `slot()` and `count()` helpers. |
| `PinpointSetup` | 6.6.2 | Sends one-loop request pulses: write, read back twice, `PINPOINT_CONFIG_TRIES` tries, CRC at firmware 3 or newer, and the restart watch. `statusLine(odo, sb)` gives "Pinpoint fw N, CRC on/off". |
| `GyroGuard` | 6.6.1, 6.6.7 | Armed by `initConfirm()`. Still means pods AND IMU. The first zero is a reset, every later one a recalibrate. Covers the drift check, REFUSED, pods-only mode, moved after the seed, nothing after `start()` except the SUSPECT recovery, and `DISABLE_GYRO_GUARD` (honored only while `MATCH_LOCK` is off). `statusLine(sb)` and `movedLine(sb)` give the INIT lines. |
| `TiltWatch` | 6.5 | `bump(odo, accepted)`, `process(imu, bump, burstRequests, ctx, sig)`, and `burstWanted()`. States are LEVEL, TILTED, and TILT_UNKNOWN (fails closed). Also `factor()` and `positionVarianceM2(step)`. |
| `HeadingCheck` | 6.4 | Patch 04's rule (G22) with the four IMU health rules. A TeleOp trip switches to IMU mode (`imuHeadingFresh`, `imuYawRad`, `imuOffsetRad`). An AUTO trip gives `HEADING_DISAGREE` plus `latchHold`. Sets `fastHeadingWanted` and `wantReinit`. Exposes the changes since the seed for `HeadingGate`. |
| `StartAssert` | 6.6.4 | Decides on this loop's inputs. Re-sends the START `PoseSeed` (`out.request`, `out.resend`) until the reading is within 3 in and 5 deg or `resetCount` moved. Gives `START_POSE_NOT_SEEN` plus the hold after `START_ASSERT_MAX_S`. `pathAllowed` is set from the loop after the assert. |
| `HeadingGate` | 6.6.5 | Six reasons. A fail held for `GATE_RETRY_S` latches the hold, and `mustCheck(autoS, firstPathStarted)` applies `GATE_EARLY_S`. The output is only the hold flag and the reason. |
| `SpinWatchdog` | 6.6.6 | Rule 1 is a saturated turn with no 5 deg progress for `SPIN_NO_PROGRESS_S`. Rule 2 is a healthy IMU turning over `SPIN_IMU_DPS` for `SPIN_IMU_S` in place. Runs in AUTO only, and a trip gives `SPIN_WATCHDOG` plus the hold. `turnOf(DriveOutputs)` gives the commanded turn. |

Tests: `GyroGuardTest` 20, `PinpointSetupTest` 11, `OdometryGuardTest` 23 (1 skipped until CORE), `HeadingCheckTest`
12, `ImuCrossCheckTest` 9, `TiltWatchTest` 9, `StartAssertTest` 9, `HeadingGateTest` 12, and `SpinWatchdogTest` 9, plus
the shared `SpinFixtures` (its own `Loc` tunables root and a trace with a Pinpoint device model). `NoStrayGyroZeroTest`
has 4 tests. It now checks per-flag owners: only `GyroGuard` sets the zero flags, and only `PinpointSetup` sets the
write, read-back, and CRC flags. It also checks that the driver file has exactly one call each of `resetPosAndIMU` and
`recalibrateIMU`, and that no pose-shaped `setPosition` or `PinpointLocalizer` appears anywhere. `OdometryWrittenOnceTest`
has 6 tests, including a new whole-OpMode run of the guards on the real `OdometryIOHardware`: confirm, re-confirm,
restart, START, and 30 s of AUTO give exactly one `resetPosAndIMU`. In total, 124 SPIN-owned tests.

## Items for other packages (one per line)

- `Robot.java` (CORE B) needs to construct the eight guards over its `TuningShadow` and run them in step 5, before `QbLocalizer`, in this order: `OdometryGuard.accept`, `PinpointSetup.process(odo, gyro, ...)`, `GyroGuard.process(odo, imu, headingCheck.imuHealthy(), drive.isZero(), ...)`, `TiltWatch.bump` then `process`, `HeadingCheck.process`, `StartAssert.process`, `HeadingGate.observe` then `check`, and `SpinWatchdog.process`. The order matters because `GyroGuard` reads `sig.resetSeen` written by `OdometryGuard` on the same loop, and `PinpointSetup` must know that the gyro's zero is in flight.
- `Robot.java` (CORE B) needs to copy `HeadingCheck.out().wantReinit` to `ImuOutputs.requestReinit`, `sig.fastHeadingWanted` to `ImuOutputs.fastHeading`, and `TiltWatch.burstWanted()` (OR the other owners' requests) to `ImuOutputs.burstRequested`, because the guards write only `LocSignals` (G1). This answers CORE's item asking SPIN to set `ImuOutputs.fastHeading`.
- `Robot.java` (CORE B) needs to call `gyro.initConfirm()`, `tilt.setLevelReference(imu.pitchRad, imu.rollRad)`, and `headingCheck.setSeed()` on the INIT confirm. On START it needs `gyro.start()` and `startAssert.start(seed, ctx)` before `startAssert.process`, then `headingCheck.setSeed()` on `startAssert.out().assertedEvent`. Every guard's `reset()` (and `PinpointSetup.restart()`) runs at a new OpMode or INIT, because the classes keep their own state across loops.
- `Robot.java` and `PedroBridge` (CORE B, G11) need exact zero drive power and refused path starts while `sig.hold`, while `HeadingGate.out().hold` (when `mustCheck`), and while `StartAssert` is WAITING. A path may start only when `startAssert.out().pathAllowed` is set, because the guards output flags and never powers.
- `Robot.java` (CORE B) needs to fill `HeadingGate.in()` each AUTO loop: `gyro = sig.gyroState`, `drivePowerZero = drive.isZero()`, `turnRateRadPerS = odometryGuard.out().omegaRadPerS`, `headingRad` = the fused heading, `startHeadingRad` = the seed heading, the IMU fields from `HeadingCheck.out()` (`seedValid`, `pinpointSinceSeedRad`, `imuSinceSeedRad`) plus `headingCheck.imuHealthy()`, and the tag fields from FUSION's last accepted tag fix (since START or the last 2 s of INIT), because the gate reads only its input block.
- `Robot.java` (CORE B) needs to pass `SpinWatchdog.process` last loop's `DriveOutputs`, the heading controller's error, the path's commanded turn rate (from `PedroBridge`), and the measured speed, because those come from the drive and Pedro, not from localization.
- `Robot.initLines(StringBuilder)` (CORE B, G12) needs `gyro.statusLine(sb)`, `gyro.movedLine(sb)`, and `pinpointSetup.statusLine(odo, sb)`, because those are the INIT lines the AUTO-SPIN lessons ask for. `InitStatusTest` can pin the texts that `GyroGuardTest` already pins.
- `QbLocalizer` (FUSION) needs to absorb `OdometryGuard.out().resetConfirmed` into `T` (using `beforeXM/YM/HeadingRad` and the new reading), rebuild `T` on `StartAssert.out().assertedEvent` from `odoXM/YM/HeadingRad` and the seed, apply `sig.imuHeadingFresh` as a heading update `z = imuYawRad + imuOffsetRad` (sigma `IMU_HEADING_SIGMA_DEG`), and use `TiltWatch.positionVarianceM2(step)` in `PoseUncertainty.predict`, because SPIN only reports these.
- `HeadingCheck.process` callers (CORE B and FUSION) need to pass `fieldOffsetRad` = the rotation of `T` as of last loop (field heading minus Pinpoint heading), because `c_imu` maps IMU yaw to the field heading.
- `Robot.java` (CORE B) needs to latch the AUTO hold on `sig.odomUnreliable` (`ODOM_UNRELIABLE`, G11), because `OdometryGuard` has no AUTO flag. It sets `odomUnreliable`, `tripReason`, and the event, but does not call `latchHold`.
- `arch/OdometryWrittenOnceTest.aWholeOpModeWithSeedsWritesNoPosition` (SPIN-owned; CORE B may edit) needs an INIT confirm and `assertEquals(1, hw.pinpointResets())` once `Robot` runs `GyroGuard`. Without a confirm it asserts 0 today. Its old `pinpointWrites() == 0` assertion was dropped, because `PinpointSetup` writes settings once it is wired.
- `config/TuningView.java` (CORE) needs `getInt(slot)` and `getBoolean(slot)`, as CORE's own handoff says. Until then SPIN decodes int and boolean slots in `OdometryGuard.count()`, which reads the raw bits when they fit an int and otherwise rounds a double. Swap it for the new getters.
- `sim/OdometryIOSim.java` (SIM) needs to increment `resetCount` on a landed reset or recalibrate and drop the status to CALIBRATING for about 0.25 s, because `GyroGuard` lands a zero on READY at least 0.3 s after the request plus `resetCount` or a non-READY status (or a 2 s timeout).

## Deviations and design gaps

- **`GYRO_ONLY_TURN` is logged, not refused.** The task text and the M3-PLAN row say "refuse", but the LOCALIZATION.md 6.6.3 table says "logged only [B]; it is evidence for C1, not a refusal". SPIN follows the design: the reading is accepted, `sig.odomReason = ODOM_GYRO_ONLY_TURN`, and `Out.gyroOnlyTurn` is set.
- **HeadingCheck never judges a yaw that repeats the last one to the bit.** A sample whose yaw is bit-identical to the previous sample is not checked, and in IMU mode it is not followed. This is an addition to 6.4: without it, a frozen IMU on a turning robot would trip the window check before `IMU_FROZEN` is named at the tenth identical sample, which 6.4 forbids. A still robot loses nothing.
- **`AUTO_HEADING_DISAGREE_ACTION` = IMU is not built.** An AUTO trip always holds (R-SPIN-1 default). The IMU branch needs a tag lock, which only `QbLocalizer` knows.
- **TILT_UNKNOWN with no IMU.** After a bump with no IMU connected, the state stays TILT_UNKNOWN (factor 1) and the burst stays wanted, because only fresh level samples clear it (it fails closed, 6.5). On a pods-only robot this inflates odometry noise for the rest of the OpMode [VERIFY on the robot whether a no-IMU robot should time out of it].
- **StartAssert's Pedro read-back** (`PEDRO_START_TOL_IN` and `PEDRO_START_TOL_DEG`, 0.5 in and 1 deg) is not in `StartAssert`. It belongs where the Pedro pose is set (`PedroBridge`, CORE B).
- **Gyro zero after a Pinpoint restart.** In INIT, `PinpointSetup`'s restart makes `GyroGuard` re-zero once still. After START it makes the heading SUSPECT, and the 6.6.7 recovery (1.5 s commanded still, then one recalibrate) clears it. A `resetSeen` that the guard's own zero does not explain (within 1 s of its landing) counts as such a restart.
- **The start re-assert's seeded odometry pose** is the accepted odometry pose at the INIT seed, re-taken after each confirmed reset in INIT (a still re-zero moves the device frame, not the robot).

## Fixed constants that are not tunables ([est], TUNE when FieldLab runs)

`GyroGuard`: `ZERO_MIN_S` 0.3, `ZERO_TIMEOUT_S` 2.0, `ZERO_GRACE_S` 1.0. `PinpointSetup`: `WRITE_SETTLE_LOOPS` 6,
`READBACK_TIMEOUT_LOOPS` 25, `OFFSET_MATCH_MM` 0.5, `CRC_TRIES` 3, `CRC_RETRY_LOOPS` 25. `OdometryGuard`:
`GYRO_ONLY_WINDOW_S` 1.0, `NEAR_ZERO_M` 0.05, `NEAR_ZERO_RAD` 5 deg, `MIN_DT_S` 0.002, `MAX_WINDOW_LOOPS` 100.
`HeadingCheck`: `WINDOW_CHECKS` 2 (6.4), `JUMP_SLACK_RAD` 2 deg, history ring 256. `TiltWatch`: `SILENT_S` 0.5 (6.5),
`RATE_WINDOW_S` 0.3. `SpinWatchdog`: `PROGRESS_RAD` 5 deg.

## [VERIFY]

- [VERIFY] `PinpointSetup.Settings.fromConfig()`: the pod offsets come from `QbConfig.Odometry` (CAD-fed, unverified until the CAD approval and the spin test). The settings use the 4-bar pod preset (ticks per mm 0), both pod directions forward (verify on the robot), and yaw scalar 1.0 (`PINPOINT_YAW_SCALAR` is [B], Robot Check).
- [VERIFY] The Pinpoint landing: the guard assumes a zero calibrates about 0.25 s (AUTO-SPIN.md 8.1) and that `OdometryIOHardware` counts `resetCount` when the call returns. Measure the real READY gap on the robot.
- [VERIFY] The hub IMU repeat signature: check on the robot that a live BHI260AP never repeats a yaw to the bit while turning (the HeadingCheck skip and the `IMU_FROZEN` rule rely on it).
- [VERIFY] `OdometryGuard`'s jump limit uses `QbConfig.Drive.FREE_SPEED_MPS` (CAD-fed, 1.699 m/s), which is unverified until the drive is built.
