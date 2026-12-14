# M1-SIM handoffs (parallel worktree)

## Base commits

- **BASE (diff against this):** `6985eaacae51f8ffa8f716c91a4324ccaef71c8b`. It is the SEAM worktree's staged state as
  one commit object (`git write-tree` of SEAM's index, parent `fbb7f1e`). So
  `git diff --cached fbb7f1e 6985eaa` is exactly SEAM's diff.
- **INTEGRATE:** apply SEAM first, then take `git diff --cached --binary 6985eaacae51f8ffa8f716c91a4324ccaef71c8b` from
  this worktree. It touches only M1-SIM files.
- **History:**
  - The worktree was created at `f0920586f247665ec3db121a68665d4e48f13509` (the `git stash create` of main). Its tree
    is the same as SEAM's base `fbb7f1e`.
  - It was moved to an interim SEAM snapshot `9943aa8`, then to `6985eaa` once SEAM finished.
  - Every move was `git checkout --detach` with only untracked M1-SIM files present. No commit, reset, or force was
    used.

## State

- `:TeamCode:assembleDebug` passes.
- `:TeamCode:testDebugUnitTest` ran 395 tests: 1 failed, 2 skipped.
  - The one failure is the expected `ArchitectureTest.ioTriplets`. It now lists 32 violations: hardware and replay
    only, because the 16 `XxxIOSim` exist.
  - The 2 skips were already there.
- M1-SIM adds 43 tests:
  - `drive`: 21
  - `sim`: 21
  - `budget`: 1
- `tools/kinetic/pin.py --check` and `tools/guards/check_public.py` are clean.
- `docs/m1/PEDRO-SPIKE.md` gives the verdict: **V1, real Pedro everywhere**.

## Handoffs (one line per item: file needs change because reason)

- `QueenBee/TeamCode/build.gradle` needs `systemProperty 'qb.updateTxGolden', project.findProperty('updateTxGolden') ?: ''` inside `unitTests.all`, because TEST-PLAN.md 3.4 updates `tx-golden.json` only with `-PupdateTxGolden`. `TxBudgetTest` reads `qb.updateTxGolden`, but today that property is not forwarded. The first golden was written by hand from the test's printed counts.
- `config/QbTuning.java` needs homes for these [TUNE] values, because QbTuning is not an M1-SIM file. Once they move, `PedroBridge` and `LegEnd` read QbTuning.
  - `PedroBridge.applyTuning`: the StarterBot Foresight values, plus the static push 0.055 and `maxBrakingPower` 0.5, both sim-derived.
  - `LegEnd`: 12.7 mm, 1 deg, 0.03 m/s, 0.05 rad/s, settle 0.10 s.
- `io/HubIO.java` (SEAM contract) should take the loop time as well, `beginLoop(long loopIndex, double tS)`, because `LinkWatch.probeWanted(tS)` and `I2cSchedule.allowRangeRead(ready, tS)` need a clock. `HubIOSim` reads the sim clock for them. A hardware HubIO without the logged loop time would have to read a wall clock, and replay could then diverge.
- `io/hardware/HubIOHardware` (HARDWARE) needs to call `I2cSchedule.plan(loopIndex, frontArmed, docking, burst, linkWatch.probeWanted(t))` in `beginLoop`, using the previous loop's `WallSensorOutputs` and `ImuOutputs`, exactly as `HubIOSim` does, because `tx-golden.json` was recorded with that order. Both bulk reads also belong in `HubIO.updateInputs`, which is the first read of the loop.
- `io/hardware/DriveIOHardware` (HARDWARE) needs to send a `DriveOutputs.brake` change as 4 `SlowWriteQueue.Kind.MOTOR_MODE` writes (one per motor), as `DriveIOSim` does, because a zero-power-behavior change is a mode write and the sim counts it that way.
- `io/hardware/OdometryIOHardware` (HARDWARE) should report `deviceVersion` from `getDeviceVersion()`, because `OdometryIOSim` reports 3 [est] and CRC turns on only at version 3 or more.
- `io/hardware/WallSensorIOHardware` and `localization/WallRanging` (HARDWARE, M3) need the goBILDA analog laser's volts-to-meters map, because `SimBus.WallVolts` uses a placeholder of 1 V per m, clipped to 0 to 3.3 V [est until FL-08].
- `config/generated/Ports.java` (generator) needs a second shovel servo port and feedback port if SHOVEL-SPEC-v2 has two corner pivots, because `ShovelIOSim` registers the second channel as `Ports.SHOVEL + "2"` [WAIT SHOVEL-SPEC-v2].
- `logging/**` (LOG phase B) needs to write `Field/Truth` into the WPILOG through `MatchRunner.truthSink(TruthSink)`. That sink is the only path for the truth: robot code never reads it (`SimTruthIsolationTest`).
- `logging/pedro-alloc.json` and `budget/ZeroAllocTest` (LOG) need Pedro's allowance, because Pedro allocates about 6,000 B per `update(dt)` and about 1,200 B per path start (desktop JVM 17; `PedroSpikeTest`). Match mode cannot be zero-alloc with Pedro inside.
- `opmodes/*` AUTO (M2 and M6) should drive legs through `PedroBridge.follow(path, endX, endY, endH, budgetS)` and read `legState()` (`LegEnd`), never `isBusy()`, because of ARCHITECTURE.md 6.4. The bridge already waits out the seed loop and any Pinpoint status that is not READY.
- `test core/CountingKineticPort` (SEAM) and `test sim/SimKineticPort` (SIM) both implement `KineticPort` for tests. `SimKineticPort` allocates nothing per loop, for long sim runs. Merge them later if wanted.
- `budget/tx-golden.json` must be re-recorded in M5, because M1's DRIVING_QUIET has no turret tracking and no flywheel idle (no controllers yet). It averages 5.96 transactions per loop against ARCHITECTURE.md 5.4's quiet estimate of about 10.

## Design gaps and the choices made

- **Wheel order.** M1-PLAN 3.2 says FL, FR, RL, RR. The code (SEAM's `DriveOutputs`, `Ports`, `MecanumMath`) uses FL, BL, FR, BR, and `PedroDrivetrainShim`, `DrivePlant`, and `DriveIOSim` follow the code.
- **Where Pedro's powers go.** M1-PLAN 5.2 says `PedroDrivetrainShim` writes into `DriveOutputs`. Here the shim holds the four powers and `PedroBridge` copies them with `DriveOutputs.setAll(..., Source.PEDRO)` after `update(dt)`. A NaN from Pedro makes the shim zero all four, and the bridge then passes NaN through the setter so `DRIVE_NAN` latches with source PEDRO. The result is the same, with one writer.
- **Logged dt.** `PedroBridge` uses `ctx.dtS`, the logged dt, not `dtCappedS`. On loop 0, where dt is 0, it does not call `update`.
- **Pedro exceptions.** `PedroBridge` catches its own Pedro exceptions and switches to `SticksDrive` for the OpMode (`failed()`). `Robot`'s `PhaseGuard` DRIVE rule still catches anything else.
- **Pinpoint settings.** The sim Pinpoint starts with QbConfig's offsets already applied (`Options.pinpointPreconfigured`), because no M1 code issues a settings write. `PinpointSetup` (M3) turns this off.
- **Recalibration.** A recalibrate keeps the position and zeroes the heading [MEASURE FL-16]. Bias is the mean true turn rate during the 0.25 s calibration (TEST-PLAN.md 13 item 14).
- **Simple plants left out (M2 to M5, G19):**
  - rotor inertia, wheel slip dynamics, and load transfer in the full drive plant;
  - the simple check plant's pose latency;
  - no balls, so S1 reads an empty chute and S2 and S3 read clear;
  - Limelight frames every 20 ms with no tags;
  - webcam empty;
  - the CH never drops (only the EH link has faults).
- **IMU at INIT.** It is read only in its paced slot or during a burst. ARCHITECTURE.md 5.5's "INIT, then every 25th loop" INIT read is not modeled.
- **Battery.** It is an I2C read in its slot (ARCHITECTURE.md 5.3 [VERIFY whether it is in the bulk data on SDK 12]).
- **`SimTiming`.**
  - `FLOOR_NS` = 0: there is no SDK floor until FieldLab measures one.
  - CHARGED writes land at their charged times.
  - IDEAL makes every call free, so writes land at the loop start.
- **`IoCostTable`.** It always uses the ARCHITECTURE.md 5.7 middle case ("estimated costs"). Reading measured values out of `data/fieldlab.json` is M2.
- **LED gate.** The 5 Hz LED gate runs on the sim clock inside `LedIOSim`. The hardware LED IO needs the same rule.
- **`drive-quiet` route.** It is a non-crossing serpentine. A closed path that crosses itself let Pedro's closest-point search jump to the end, so the route never crosses itself.

## [VERIFY]

- [WAIT SHOVEL-SPEC-v2] The shovel range (90 deg placeholder), rate, lag, channel count, and feedback map in `ShovelPlant` and `ShovelIOSim`. The shovel is for FLOWER use only and is never a floor pickup.
- [TUNE] `PedroBridge` Foresight values on the real robot with Pedro's tuners (M9). The sim-derived static push and braking cap must be re-checked.
- [VERIFY] Pedro allocation and GC pauses on the Control Hub's ART (FL-01).
- [VERIFY] Every plant constant marked [est] in `sim/*Plant.java`, against FieldLab (FL-01, FL-06, FL-08, FL-16) and the CAD approval: mass, inertia, traction 0.9, rolling drag, motor curves, Pinpoint device rate and smoothing, wall-sensor noise, and battery R 0.045 ohm.
- [VERIFY] Square gate tolerance 25 mm and 2 deg [est]. The sim ends within 3 mm and 0.1 deg on both plants and in both timing modes.
