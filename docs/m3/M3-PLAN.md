# M3 plan: Localization (odometry backbone, Kinetic's estimator, tags, walls, and the auto-spin guards)

Status: PLAN, 2026-12-14. Written from `docs/design/` (ARCHITECTURE.md 4, 5.1, 8.1, 21, 22 M3 row, 24; LOCALIZATION.md
3 to 18 and 20; TEST-PLAN.md 4.7, 6.10, 6.13, 6.14, 12; KINETIC-PLAN.md; README.md 6), `docs/m1/M1-REPORT.md` and
`docs/m2/M2-REPORT.md` (their M3 handoffs), the code in the main working tree (`343be98` plus the staged M2 diff), the
Kinetic pin `7128e3c` (`com/kinetic/KineticPoseEstimator.java`, read only), and `research/auto-spin/AUTO-SPIN.md`
(Queen Bee project folder) section 6. Nothing in this plan is built yet. Design gaps and the choices made are in
section 9 (cited as G1, G2, and so on); open decisions run on the README defaults listed in section 10.

**M3 (ARCHITECTURE.md 22):** `QbLocalizer` driving `KineticPoseEstimator` (SHADOW), `CameraChain`, `TagSolver`,
`RangeLayer`, `PoseUncertainty`, `TagMap`, and `PoseViews`; unit tests for every gate and reason (Queen Bee's and the
estimator's); `EstimatorWiringTest`; moving-camera geometry; HIVE tilt states; the slew test; sim runs with Limelight
dropouts, a blocked wall sensor, Pinpoint slip, and Pinpoint runtime loss with return, all within the error bands;
`ModeCompare` SHADOW against APPLY. Added by the 2026-12-14 auto-spin pass (LOCALIZATION.md 6.6): the gyro zero only
when the robot is still, the gyro status in INIT, the Pinpoint-against-hub-IMU heading cross-check with a zero-power
stop, and the rejection of invalid Pinpoint reads, each with tests (`AutoSpinSimTest` R1 to R10).

**Why it matters for the 4-week build.** Queen Bee must be built and driving within 4 weeks, with the bring-up-critical
code solid first. From M3 that is the chain a Pedro path needs on day one: `OdometryGuard`, `PinpointSetup`,
`GyroGuard`, `StartAssert`, `HeadingCheck`, `HeadingGate`, `SpinWatchdog`, and an odometry-only `QbLocalizer` that
already owns `T`. So the SPIN package (section 4) is the first one to review and merge, and `QbLocalizer` must run
correctly with the Limelight and the wall sensors unplugged (tag and wall code fails closed with a named reason). The
tag solve, walls, anchors, the estimator wiring, and the sim scenarios follow in the same milestone ("as far as
possible with the advanced features"), but nothing in them can block driving: every fusion source has a
`QbTuning.Loc` switch, and with all of them off the robot is the odometry backbone plus the guards.

**Shovel and endgame.** M3 has no shovel number. The FLOWER dock anchor stays off until SHOVEL-SPEC-v2 is approved
(G8); DEC-12, the FLOWER pull and lob, and the partner presets are not touched by M3.

## 1. Done when

All of these pass. Package names are in section 8. "Hard" is the default; [est] bands are first guesses (TEST-PLAN.md
6.10) that the team replaces with measurements.

### 1.1 Unit gates (`:TeamCode:testDebugUnitTest`)

| Gate | Package |
|---|---|
| **`TagMapTest`** (rewritten): all 16 tags (IDs 30 to 45) in meters for each HIVE in each tilt state (AUD UP, REAR UP) from `FieldConfig` only; a TIP swaps the UP and DOWN rows of both CELLs of that HIVE and flips both face normals' y sign; the BLUE HIVE is the half-turn image of the RED one; unknown IDs refused; 0 bytes allocated per lookup | CORE |
| **`HiveModelTest`**: per-HIVE tilt state with confidence; a state change only after its confirmation; the mid-tip window (`TAG_ON_MOVING_CELL` source) opens on a fit disagreement or a TIP report and closes after the settle time [est] | CORE |
| **`PoseStateTest`**: `sigmaAlongCross` known answers; trust thresholds of LOCALIZATION.md 7.5 (LOCKED, COASTING, UNCERTAIN, LOST) | CORE |
| **`I2cScheduleTest`** (extended) and **`TxMixSyncTest`**: the fast-heading IMU slot runs every 5th loop when `ImuOutputs.fastHeading` is set (AUTO and TeleOp IMU mode) and never shares a loop with another paced read; the old 5-argument `plan` keeps every M1 and M2 answer | CORE |
| **`OdometryIOHardwareTest`** (extended) and **`InputsRoundTripTest`**: `OdometryInputs.resetCount` counts each landed reset or recalibrate write and round-trips through the log | CORE |
| **`ArchitectureTest`**: `com.kinetic.KineticPoseEstimator` is allowed in pure packages (LOCALIZATION.md 16); nothing else new in `PURE_KINETIC`; `localization` stays pure and SI | CORE |
| **`MatchDefaultsTest`** (extended): under `MATCH_LOCK`, `EST_MODE` = SHADOW, `WALL_ESCAPE_ENABLED` = false, `DISABLE_GYRO_GUARD` = false, `AUTO_HEADING_DISAGREE_ACTION` = HOLD | CORE |
| **`GyroGuardTest`**: no zero before the INIT confirm; the first zero only after 1 s still (pods at most 8 ticks over 1 s AND the hub IMU under 0.5 deg/s); a robot turned at 5 to 180 deg/s across the confirm is never zeroed while turning; drift over 0.3 deg/s re-zeros; 3 drifting zeros give REFUSED; movement then stillness re-zeros with `recalibrateIMU` and the fused pose does not move; pods still but the IMU turning (carried) is not still; no IMU gives pods-only and says so; nothing after START except the 6.6.7 recovery; the INIT status line text for every `GyroState` | SPIN |
| **`PinpointSetupTest`**: offsets read back twice before a mismatch counts; 3 write tries then `PINPOINT_CONFIG_FAILED`; CRC requested only at firmware 3 or newer; one READY to NOT_READY change only schedules a read-back; two wrong read-backs give `PINPOINT_RESTARTED` and a re-write | SPIN |
| **`OdometryGuardTest`**: each refusal alone (`ODOM_NOT_READY`, `BAD_READ`, NaN in every field, infinity, exactly (0, 0, 0), a jump over the CAD-fed top speed, a turn over `ODOM_MAX_TURN_DPS`, `GYRO_ONLY_TURN`); the held pose is what the Pedro view gets; 5 in a row and 6 of 20 trip `ODOM_UNRELIABLE`, 5 of 20 scattered does not; a reset counts only after 3 agreeing READY readings | SPIN |
| **`HeadingCheckTest`** and **`ImuCrossCheckTest`**: the window rule (`5 deg + 3% x IMU turn` over 2 s, two checks in a row, AUTO-SPIN patch 04, not FieldLab's one-loop rule); no switch on noise; a pod-heading fault switches within 2 checks; no switch back; the seed check trips on a steady 2 deg/s drift within 6 s and never on 0.5 deg/min over 150 s; a frozen, identity, exactly-0, or jumping IMU (`IMU_FROZEN`, `IMU_IDENTITY`, `IMU_ZERO`, `IMU_JUMP`) turns the check off and is never followed; in AUTO a trip gives `HEADING_DISAGREE` and the hold flag on the same loop; in TeleOp it gives IMU mode | SPIN |
| **`TiltWatchTest`**: a bump starts a 0.5 s burst; TILTED with hysteresis; a silent IMU in a burst is `TILT_UNKNOWN`, never LEVEL; the tilt factor grows with tilt and step and is 0 when still; burst requests from other owners extend it | SPIN |
| **`StartAssertTest`**: inputs read before any decision on the START loop; no path on the assert loop; START during CALIBRATING waits; a reading over 3 in or 5 deg from the seed is re-sent; no clean reading in 0.5 s gives `START_POSE_NOT_SEEN` and the hold; a Pinpoint reset seen through `resetCount` re-takes the offset (M1 R9) | SPIN |
| **`HeadingGateTest`**: every fail reason of 6.6.5 alone (`GATE_ODOM`, `GATE_GYRO`, `GATE_TURNING_AT_REST`, `GATE_HEADING_OFF`, `GATE_IMU_DISAGREE`, `GATE_TAG_DISAGREE`); a fail keeps the hold flag set; a NOT_READY that clears within 2 s releases; a fail held 2 s holds for the rest of AUTO; never a turn request during a hold | SPIN |
| **`SpinWatchdogTest`**: both trip rules on synthetic traces; no trip on a planned 180 deg pre-turn, a hard turn that makes progress, or a TeleOp spin | SPIN |
| **`NoStrayGyroZeroTest`** (extended) and **`OdometryWrittenOnceTest`** (tightened to exactly one write per OpMode, M1 handoff): only `GyroGuard` and `PinpointSetup` set the request flags; no `setPosition`, `recalibrateIMU`, `resetPosAndIMU`, or `new PinpointLocalizer` outside `io/hardware/OdometryIOHardware` | SPIN |
| **`PoseUncertaintyTest`**, **`PoseUncertaintyConsistencyTest`**, **`RangeLayerTest`**, **`Kalman3Test`**: LOCALIZATION.md 18.1 rows (no growth when still; growth with distance and turn only; `F` against a numeric Jacobian; floors; Joseph form symmetric and positive; corrections rotate about the robot; an APPLY fold moves `T` by exactly the estimator's correction; mean NIS 0.8 to 1.2 times the dof over 2000 updates) | FUSION |
| **`OdomHistoryTest`**, **`MechanismHistoryTest`**, **`CaptureTimeTest`**: interpolation, heading wrap, ring overwrite, out-of-window false, reversal stamp, window maxima; a fix 60 ms old at 180 deg/s robot turn and 300 deg/s turret turn within 2 mm and 0.1 deg of truth | FUSION |
| **Moving-camera geometry**: **`CameraChainTest`** (known answers at turret 0, +90, 180, -200 deg and lift 0 and 150 mm; portrait roll) and **`TagUpdateGeometryTest`** (turret -190 to +190 deg in 10 deg steps, lift 0, 75, 150 mm: recovers a known pose within 1 mm and 0.05 deg with exact inputs; lens offset the fixed 100 mm, decision 8b) | FUSION |
| **`TagSolverTest`** and **`TagSolverCollinearTest`**: FULL and XY within the LOCALIZATION.md 8.5 table at 1, 2, and 3 m; mode by baseline; the pitch unknown absorbs a 1 deg pitch error; exactly 3 iterations; cross-check with `TagBearingFix`; the collinear row at 3 m stays in band or falls back to XY; no-crosshair angles only | FUSION |
| **`TagUpdateGatesTest`**: every tag reason of LOCALIZATION.md 8.6 alone and in order (`LL_DISCONNECTED` through `TAG_INCONSISTENT`), `STALE` from a capture time later than `readNs`, `TURNING_TOO_FAST` from a spike inside the window but not at `t_cap`, `HEADING_JUMP` demoting to XY with the AUTO and TeleOp limits, first lock; then each estimator reason (`EST_<reason>`, LOCALIZATION.md 7.4) named next to Queen Bee's | FUSION |
| **HIVE tilt states**: **`HiveFitTest`** (frames classify to the right tilt state with a 0.3 m pose error; mid-tip frames refused as `TAG_ON_MOVING_CELL`) | FUSION |
| **`WallGeometryTest`**, **`WallUpdateTest`**, **`ConsistencyGateTest`**, **`WallSensorsTest`**: every wall reason of 9.3 alone (`SENSOR_TIMEOUT` and `STUCK` included); the innovation median ignores constant-speed motion; anti-creep; the +/-30 mm gate with the escape off (and on, in a test); chi-square 9.0 and 11.8; a tag `d2` is logged and never rejects | FUSION |
| **`ContactAnchorsTest`** (ported): the skeleton cases; the contact plane the rail inset inside the wall face (`FieldConfig`); each anchor reason; FLOWER_DOCK refused with `ANCHORS_DISABLED` while SHOVEL-SPEC-v2 is unapproved | FUSION |
| **`EstimatorWiringTest`** (the real pinned estimator): the XY heading std dev of 10 rad is accepted and leaves heading within 0.01 deg; a 0.4 m error refused as JUMP for 3 agreeing frames and accepted on the 4th; a 4 deg heading error alone is not refused by the estimator; `fieldBounds(S/2, S/2, 2)` (S from `FieldConfig`) refuses a pose 3 in past the wall; fed `T o odo`, a Pinpoint reset jump moves nothing; a range update and a folded correction never land in the same loop; every time argument comes from the loop clock | FUSION |
| **`EstimatorPublishTest`**: the estimator's `send()` runs only in step 15 with competition mode off (`CountingKineticPort`) | FUSION |
| **Slew test**: **`PoseViewsTest`** (the Pedro view never moves faster than 0.0508 m/s and 5 deg/s times `dt` at any loop period from 10 to 60 ms; it converges; snaps only between paths; the solver view is unslewed; the driver heading never changes on tag, wall, or anchor updates) | FUSION |
| **`PinpointLossTest`**: runtime loss of 0.3 s (coast, no LOST), 1 s and 5 s (LOST; heading SUSPECT on return), then return: re-seed, `est.reset`, UNCERTAIN until a fix | FUSION |
| **`DriftMeterTest`**, **`QbLocalizerTest`** (steps 5a to 5k in order; odometry-only mode with every fusion source off equals the M1 odometry pose bit for bit), **`VisionTest`** | FUSION |
| **`LocZeroAllocTest`**, **`LocOpCountTest`**, **`LocCpuBudgetTest`**: 0 bytes per loop; LOCALIZATION.md 15 operation counts; per-part times under the 0.3 ms budget with the hub factor (`qb.timing`, as M2) | FUSION |
| **`RobotLocWiringTest`** and **`InitStatusTest`**: `Robot` runs the guards, then `QbLocalizer`, then the gates in the LOCALIZATION.md 4 order; a hold writes exactly 0 to all four drive powers and PedroBridge refuses with `HOLD`; the INIT lines show the gyro state, Pinpoint status, firmware and CRC, IMU health, tilt, and the start-assert state | CORE phase B |

### 1.2 Sim gates (`SimWorld`; the scenario tests run once `LocSimGate.WIRED` is true, phase B)

| Gate | Package |
|---|---|
| **Plants**: `TagCameraTest` (projected corners and no-crosshair angles match a hand-built camera; the sim never calls `TagSolver`), `HivePlantTest` (tags follow the tilt state and move through a TIP), `WallRaysBlockTest` (balls, a partner robot, the HIVE, and FLOWERs block the 9-ray cone), `PinpointFaultPlantTest` (slip, lifted pods, runtime loss and return, restart with settings lost or kept, failed reads per firmware and CRC) | SIM |
| **`LocSimTest`**: 20 fixed seeds, a 160 s path with Pinpoint scale error 1% and slip events, Limelight dropouts, a TIP at 40 s, a partner robot blocking a wall sensor, a clear-panel read-through, a bump that lifts a pod, and a pod-heading fault in one seed; the LOCALIZATION.md 18.2 bands (position p95 30 mm while `fixAgeS <= 0.5 s`, 80 mm over the match; heading p95 1.0 deg; 0 wrong-state tag updates; 0 accepted blocked or read-through wall readings; Pedro steps inside the slew limit; NIS 0.5 to 2; NEES 2 to 4; accepted-but-bad under 1%) | SIM |
| **`FusionScenarioTest`** (5 seeds each, TEST-PLAN.md 6.13): side shove, pods lifted on a bump, turret slewing, tags blocked 3 s, HIVE tilting, Limelight reboot (2 s without frames), a 150 ms latency spike, Pinpoint not READY at START, a wall sensor blocked by a ball; each with its expected reasons and bound | SIM |
| **`FusionTruthScoreTest`**: ATE, NEES, and the per-reason confusion matrix written to `build/reports/loc-truth.md` | SIM |
| **`LocFaultMatrixTest`**: Pinpoint runtime loss of 0.3, 1, and 5 s with return, reset jump, Limelight loss, and turret zero loss; each ends in its named mode, no crash, and the error back inside the bands after return | SIM |
| **`AutoSpinSimTest`** (TEST-PLAN.md 6.14): R1 to R10; no turn in place in any seed; each run drives its test route within the bands or holds with exactly 0 drive power and the expected reason; R4 (guard forced off) shows the spin; PR set R1, R5, R8 | SIM |
| **`ModeCompareTest`**: on the 20 `LocSimTest` seeds and every golden log, SHADOW and APPLY best poses within 1 mm and 0.05 deg at every loop, and no loop with both a range update and a fold | SIM |
| **Goldens**: one new golden log with a TIP, a JUMP recovery, a wall-gated stretch, and an anchor; `ReplayParityTest` bit for bit in SHADOW and APPLY; the M1 and M2 goldens re-recorded once (new Inputs field and tunables) with a reason | SIM (case), CORE phase B (record) |

### 1.3 Closing gates (CORE phase B)

Every M1 and M2 test still green; `python tools/qbdata/emit.py --check`; `python tools/kinetic/pin.py --check`; nothing
under `QueenBee/**/com/kinetic` or `docs/design/` changed; `python tools/guards/check_public.py` clean except the one
existing pinned-Kinetic warning (`KineticProject.java`); `sh tools/precheck` green; `docs/m3/M3-REPORT.md` written.

## 2. Start state, order of work, and ownership

**Start state.** `main` at `343be98` with M2 staged, not committed. **Commit M2 first** (the main session); M3 starts
from that commit. M2's shared-file warning applies: `sim/MatchRunner`, `SimWorld`, `SimTiming`, `GoldenRuns`, and
`arch/ArchitectureTest` are edited by several milestones, so merge M3's SIM package before or after another
milestone's sim work, never across it.

```
CORE phase A (serial)  ->  SPIN    \
                           FUSION   >  (parallel, disjoint files)  ->  CORE phase B (serial: wiring, goldens, report)
                           SIM     /
```

1. **CORE phase A** (section 3): the contracts the other three need: the shared localization types (`PoseState`,
   `RejectReason`, `LocFrame`, `LocSignals`, `PoseSeed`, `GyroState`, `TiltState`, `Trust`), every `QbTuning.Loc`
   tunable, `TagMap` and a minimal `HiveModel`, the IO changes (fast-heading IMU slot, `resetCount`), the
   `KineticPort` estimator call, `LocSimGate`, the new `hive.tagFaceTilt` key, and the Gradle sim-set property.
   Ends green. The main session commits it.
2. **SPIN**, **FUSION**, and **SIM** start from that commit, each in its own git worktree inside `code/`
   (`code/.worktrees/m3-spin`, `m3-fusion`, `m3-sim`; copy `QueenBee/local.properties` into each). Workers never
   commit; the main session merges each diff. **Review and merge SPIN first** (bring-up critical). The file sets are
   disjoint (section 8). The three packages talk only through CORE's types, so none compiles against another.
3. **CORE phase B** (section 7) runs after the three merges: `Robot` wiring, the drive hold, retiring the skeleton
   classes, `LocSimGate.WIRED = true`, the full suite with the sim scenarios, golden re-records, and the report.

Handoffs: a package that needs a change in another package's file writes it to `docs/m3/handoffs-<package>.md`;
CORE phase B applies them.

## 3. CORE phase A: the contracts (serial, first)

### 3.1 Shared localization types (`localization/`, pure, SI)

- `PoseState`: the LOCALIZATION.md 11.1 fields, filled in place; `sigmaAlongCross(bearingRad, double[] out)`;
  `trust` (`Trust`), `headingSource` (PINPOINT or IMU), `headingSuspect`, `tiltState` (`TiltState`), `fixTagMask`,
  `correctionTotal`, `relocalizedThisLoop`, `lastReject` (`RejectReason`), and the hold pair `driveHold` and
  `holdReason` (G11).
- `RejectReason`: every name of 6.6.3 (`ODOM_NOT_READY`, `BAD_READ`, `NAN`, `ZERO`, `JUMP`, `GYRO_ONLY_TURN`), 6.4
  (`IMU_FROZEN`, `IMU_IDENTITY`, `IMU_ZERO`, `IMU_JUMP`), 8.6, 9.3, and 10.2, plus `EST_<reason>` for the 13 estimator
  codes (mapped from `KineticPoseEstimator.reasonName`, a test checks the mapping against the pin), with
  `HEADING_JUMP` marked as a demotion. One `int` code per name for the log.
- `LocSignals`: the guard outputs `QbLocalizer` reads (G1): odometry accepted or held (and the held pose), the reset
  seen this loop, `GyroState`, tilt state, tilt factor and burst flag, heading-check mode (PINPOINT or IMU), the IMU
  heading measurement and its offset for IMU mode, trip and hold reasons, start-assert state, and the 6.6.8 event
  codes raised this loop. Plain fields, reset each loop, no allocation.
- `LocFrame`: references to this loop's `OdometryInputs`, `ImuInputs`, `TurretInputs`, `LiftInputs`,
  `WallSensorInputs`, `LimelightInputs`, the turret and lift zero flags, `HiveModel`'s last-loop view, `DriveOutputs`
  (for anchors), `LocSignals`, `LoopContext`, and the `TuningView`.
- `PoseSeed` (INIT confirm, hand-off, first lock, re-seed), `GyroState` (WAITING_STILL, ZEROING, OK, DRIFTING,
  REFUSED, NO_IMU_PODS_ONLY), `TiltState` (LEVEL, TILTED, TILT_UNKNOWN), `Trust` (LOCKED, COASTING, UNCERTAIN, LOST).

### 3.2 `game/TagMap` (rewrite) and `game/HiveModel` (new, minimal)

- `TagMap`: meters, team frame, from `FieldConfig` only (`HIVE_RED_CENTER_X_M`, `HIVE_BLUE_CENTER_X_M`, the
  `HIVE_TAG_ROW_UP_*` and `HIVE_TAG_ROW_DOWN_*` rows, `TAG_OFFSET_ALONG_*`, `TAG_ID_FIRST_*`, `FIELD_SIZE_M`, and the
  new `HIVE_TAG_FACE_TILT_*`, G6). `center(id, audUp, double[] out3)`, `normal(id, audUp, double[] out3)`,
  `hiveOf(id)`, `cellOf(id)`, `isUpCell(id, audUp)`, `ownTag(id, alliance)`, `sigmaMap()`. Zero allocation; no inch
  API (the only inch users, the skeleton `LimelightTracker` and its test, are retired in phase B). Per-tag FieldLab
  overrides wait for data (G7).
- `HiveModel` (M3 part only, G9): per HIVE, the believed tilt state, a confidence, and the mid-tip window; inputs are
  `TagUpdate`'s per-frame state fit (8.7) and a `reportTip(hive, ns)` hook for M5's tip detection. Up-cell aim, fill,
  and the fall window stay for M4 and M5.

### 3.3 Tunables (`config/QbTuning.Loc`)

Every row of LOCALIZATION.md 17 with its start value, range, and mark (`whileRunning = false` for geometry and
limits; enums and switches without ranges), plus the M3 switches `TAGS_ENABLED`, `ANCHORS_ENABLED`,
`FLOWER_DOCK_ENABLED` (false, [WAIT SHOVEL-SPEC-v2]), `DISABLE_GYRO_GUARD` (false; test builds only, for R4), and the
Limelight timing defaults in place of M2's `limelight` section (G14). The "was ... now ..." comment convention stays.
The skeleton `Vision` and `Wall` entries stay until phase B (their users are retired there).

### 3.4 IO, hardware, and Kinetic seam

- `io/ImuOutputs.fastHeading` and `io/I2cSchedule.plan(loop, frontArmed, docking, burst, fastHeading, ehProbe)`
  (the old 5-argument form delegates with `false`): the IMU slot every 5th loop while set (G2).
  `io/hardware/{HardwareLoop, HubIOHardware, ImuIOHardware}` and `sim/{SimBus, HubIOSim}` pass the flag through
  (`sim/ImuIOSim` sets it from the outputs: SIM's file).
- `io/OdometryInputs.resetCount` (G4): `OdometryIOHardware` increments it when a reset or recalibrate write lands
  (`sim/OdometryIOSim` does the same: SIM's file). Logged; `InputsRoundTripTest`.
- `core/KineticPort.estimator(KineticPoseEstimator est)` (G3): called only from step 15; `KineticPortLive` calls
  `est.send()` when competition mode is off; `NONE`, `core/CountingKineticPort`, and `sim/SimKineticPort` count.
- `arch/ArchitectureTest`: `PURE_KINETIC` gains `com.kinetic.KineticPoseEstimator`.

### 3.5 Field data and build

- `data/field.json` gains `hive.tagFaceTilt` [MEASURE] (G6); `python tools/qbdata/emit.py` regenerates
  `FieldConfig` (`UNMEASURED_COUNT` 19 to 20) and `docs/config-report.md`; `docs/FIELD-MEASURE.md` gains its row
  (how to measure: the tag plate's angle from horizontal in each tilt state, with a digital angle gauge, FL-LOC-5).
- `QueenBee/TeamCode/build.gradle`: `systemProperty 'qb.simSet'` (`pr` default, `nightly`) for the seed counts (G17).
- `sim/LocSimGate` (test tree): `WIRED = false` until phase B (G15).

### 3.6 CORE phase A tests

`TagMapTest`, `HiveModelTest`, `PoseStateTest`, `I2cScheduleTest`, `TxMixSyncTest`, `OdometryIOHardwareTest`,
`InputsRoundTripTest`, `ArchitectureTest`, `MatchDefaultsTest`, and `TxBudgetTest` (the fast slot is off in every M1
scenario, so the tx golden does not change in phase A).

## 4. SPIN: the auto-spin guards (parallel; bring-up critical, review first)

All in `localization/`, pure Java, each with a small preallocated `Out` (nested class) and its `LocSignals` writes.
Every class reads tunables through `TuningView` slots looked up at construction (`TunableReadsTest`).

| Class | Spec | Key behavior |
|---|---|---|
| `OdometryGuard` | 6.6.3 | `accept(OdometryInputs, LoopContext, LocSignals)`: refuse not-READY, `FAULT_BAD_READ`, NaN or infinite in any field, exactly (0, 0, 0), a jump over the top speed (`QbConfig` drive top speed) or `ODOM_MAX_TURN_DPS`, a gyro-only turn; hold the last good pose; 5 in a row or 6 of 20 trip `ODOM_UNRELIABLE`; a reset (via `resetCount` or a jump to near zero) counts after 3 agreeing READY reads |
| `PinpointSetup` | 6.6.2 | drives `OdometryOutputs` (write settings, read back twice, 3 tries, CRC only at firmware 3 or newer, which `OdometryIOHardware` already enforces); the restart watch (one READY to NOT_READY only schedules a read-back; two wrong read-backs are a restart); re-write on restart; INIT line "Pinpoint fw N, CRC on/off" |
| `GyroGuard` | 6.6.1 | the INIT confirm arms it; the zero (`requestResetPosAndImu` the first time, `requestRecalibrateImu` after) only after `GYRO_STILL_S` still (pods AND hub IMU); the drift check after each zero; re-zero on drift or on movement then stillness; REFUSED after `GYRO_MAX_ZEROS`; pods-only mode with no IMU; never after START except the 6.6.7 SUSPECT recovery; `statusLine(StringBuilder)` for INIT |
| `TiltWatch` | 6.5 | the IMU burst (0.5 s on a bump), LEVEL, TILTED, `TILT_UNKNOWN` (fails closed), the tilt factor for `PoseUncertainty.predict`, `burstWanted()` |
| `HeadingCheck` | 6.4 | patch 04's rule (window check, two in a row; seed check, 3 in a row) on each fresh IMU sample; the IMU health rules; TeleOp trip to IMU mode (no switch back) with the IMU heading measurement in `LocSignals` (G1); AUTO trip `HEADING_DISAGREE` plus hold; sets `fastHeading` while AUTO runs or in IMU mode |
| `StartAssert` | 6.6.4 | reads first; writes the start seed request (as `PoseSeed`) and re-sends it each loop until a READY reading is within 3 in and 5 deg (or `resetCount` shows the reset landed), for at most 0.5 s; `START_POSE_NOT_SEEN` then hold; never on the same loop as a path start |
| `HeadingGate` | 6.6.5 | the six conditions, re-checked every loop for 2 s, then held for the rest of AUTO; output is the hold flag and reason, never a turn |
| `SpinWatchdog` | 6.6.6 | both trip rules; `SPIN_WATCHDOG` plus hold |

`DriveNanGuard` already exists (M1, `io/DriveNanGuardTest`); SPIN does not change it. The hold itself (exact zero
power, PedroBridge refusal) is wired in CORE phase B (G11).

**SPIN tests:** `GyroGuardTest`, `PinpointSetupTest`, `OdometryGuardTest`, `HeadingCheckTest`, `ImuCrossCheckTest`,
`TiltWatchTest`, `StartAssertTest`, `HeadingGateTest`, `SpinWatchdogTest` (with a shared `SpinFixtures` trace
builder), `NoStrayGyroZeroTest`, and `OdometryWrittenOnceTest`.

## 5. FUSION: the correction layer, tags, walls, anchors, the estimator, and the views (parallel)

All pure, SI, zero allocation after construction, `StrictMath` where replay needs it (as `FieldFrames`).

| Class | Spec | Notes |
|---|---|---|
| `FieldPoseEstimator`, `QbLocalizer` | 4, 16 | runs 5a to 5k in order from `LocFrame` and `LocSignals`; owns `T`; builds `KineticPoseEstimator("Fused")` with the 16 settings (`fieldBounds(S/2, S/2, 2)` with S from `FieldConfig`, never a literal; `tunable(false)`; `minArea` and `minIntervalMs` off); pushes `EST_*` changes from the shadow to the setters; feeds `addOdometry(T o odo, sample ns)` and at most one `addVision` (10-argument form, capture ns, caller std devs; XY heading std 10 rad); APPLY folds into `T` and skips the range layer the next loop; infers `EST_FOLD_MISSED` (G20); `PINPOINT_LOST` and `PINPOINT_BACK` re-seed (0.3 m and 5 deg uncertainty, heading SUSPECT); every source behind its `QbTuning.Loc` switch |
| `RangeLayer`, `PoseUncertainty`, `math/Kalman3`, `UpdateRecord` | 7 | the process noise of 17; Joseph form; floors 5 mm and 0.05 deg; trust states; the IMU heading update in IMU mode (from `LocSignals`) |
| `OdomHistory`, `MechanismHistory` | 8.3, 16 | 128-slot rings; window maxima for the rate gates (L4) |
| `CameraChain` | 8.4 | lens on the turret and lift; `QbConfig.Limelight` lens values with the fixed 100 mm offset (decision 8b); `predictAngles` |
| `TagSolver` | 8.5 | Gauss-Newton, exactly 3 steps, unknowns (x, y, theta, dphi) with a pitch prior; FULL or XY by the 0.2286 m baseline; at most 8 tags; no-crosshair angles |
| `TagUpdate` | 8.6 to 8.10 | the gate order of 8.6; the tilt-state fit into `HiveModel`; INIT refinement and first lock; `HEADING_JUMP` off until the first floor drive |
| `subsystems/Vision` | 21 | Limelight frame bookkeeping (frame key, duplicates, staleness, capture time) |
| `subsystems/WallSensors`, `WallUpdate` | 9 | conversion, stamps, rings, and the 9.3 gates; the +/-30 mm gate with no escape (L1); `R_CLEAN_MM` from 17 (G13) |
| `ContactAnchors` (adapted in place) | 10 | START, GARDEN_CORNER, LOADING_ZONE; FLOWER_DOCK refused while `FLOWER_DOCK_ENABLED` is false (G8) |
| `PoseViews` | 11 | Pedro slew 0.0508 m/s and 5 deg/s, snap between paths (0.15 m, 5 deg); driver heading never moved by vision |
| `DriftMeter` | 13.2 | mm/m, deg/turn, NIS windows, `DRIFTING` with hysteresis, `DRIFT_STEP_M` |
| `TagBearingFix` | 16 | kept as the test cross-check (no change expected) |

**FUSION tests:** `QbLocalizerTest`, `PoseUncertaintyTest`, `PoseUncertaintyConsistencyTest`, `RangeLayerTest`,
`Kalman3Test`, `OdomHistoryTest`, `MechanismHistoryTest`, `CaptureTimeTest`, `CameraChainTest`,
`TagUpdateGeometryTest`, `TagSolverTest`, `TagSolverCollinearTest`, `TagUpdateGatesTest`, `HiveFitTest`,
`WallGeometryTest`, `WallUpdateTest`, `ConsistencyGateTest`, `WallSensorsTest`, `VisionTest`, `ContactAnchorsTest`,
`EstimatorWiringTest`, `EstimatorPublishTest`, `PoseViewsTest`, `PinpointLossTest`, `DriftMeterTest`, the budget trio
(`LocZeroAllocTest`, `LocOpCountTest`, `LocCpuBudgetTest`), and a shared `LocFixtures` (synthetic frames rendered by
a test-only projector, never by `TagSolver`).

## 6. SIM: plants, scenarios, truth scoring, and ModeCompare (parallel)

- **Pinpoint** (`PinpointPlant`, `OdometryIOSim`): scale error, slip events, lifted pods on bumps, runtime loss with
  return (`injectLoss(seconds)`), restart with settings lost or kept, failed reads mapped per firmware and CRC state
  ((0, 0, 0) NOT_READY, `FAULT_BAD_READ`, or the old pose), `resetCount`, and a pod-heading fault. The gyro-zero model
  from M1 stays.
- **IMU** (`ImuPlant`, `ImuIOSim`): the fast-heading flag; scale error, random-walk bias, and the frozen, identity,
  zero, and jump faults (two exist from M1).
- **Limelight** (`LimelightIOSim` with a new `TagCamera`): corners projected from the camera pose at capture time
  (turret and lift from the sim's own history), corner noise, occlusion, edge-on and small-tag drops, the no-crosshair
  angles, latency fields, hub stamp, frame key, dropouts and reboots. It never calls `TagSolver` or `CameraChain`.
- **HIVE** (`HivePlant`): the tilt state per HIVE from `TagMap`'s rows, a TIP moving the tags through the transition
  ([est] duration), the start state per scenario.
- **Walls** (`WallRays`, `WallSensorIOSim`, new `FieldBlockers`): 25 deg cones of 9 rays in 3 rows, blocked by balls,
  a partner robot box, the HIVE, and FLOWERs; a clear-panel read-through option.
- **Harness**: `SimWorld`, `Scenarios` (the 6.13 and 6.14 scenarios plus a straight and an L-shaped test route that
  PedroBridge follows, since the AUTO program is M6), `MatchRunner` (EST_MODE and seed-set options), `GoldenRuns`
  (the new localization golden case), `LocTruth` (ATE, NEES, NIS, confusion matrix, the "turned in place" detector of
  6.14), `ModeCompare` (runs SHADOW and APPLY side by side, loop by loop).
- **Tests**: `TagCameraTest`, `HivePlantTest`, `WallRaysBlockTest`, `PinpointFaultPlantTest` (plants only; green in
  the parallel phase), then `LocSimTest`, `FusionScenarioTest`, `FusionTruthScoreTest`, `LocFaultMatrixTest`,
  `AutoSpinSimTest`, and `ModeCompareTest`, which call `Assume.assumeTrue(LocSimGate.WIRED)` until phase B (G15).
- Truth stays in the sim: `SimTruthIsolationTest` keeps passing with the new truth types.

## 7. CORE phase B: wiring and closing (serial, last)

1. `Robot`: step 5 becomes `OdometryGuard`, `TiltWatch`, `GyroGuard`, `PinpointSetup`, `HeadingCheck` (into
   `LocSignals`), then `QbLocalizer.update`, then `StartAssert`, `HeadingGate`, `SpinWatchdog`; step 15 calls
   `port.estimator(est)`; the INIT write step sends `GyroGuard` and `PinpointSetup` requests and the fast-heading
   flag; the 6.6.8 events go to `Alerts` and the `QB-AUTO` text channel (at most about 15 lines a match);
   `initLines(StringBuilder)` for the INIT screen (G12).
2. `RobotState` gains `loc` (`PoseState`); the M1 fields (`xM`, `yM`, `headingRad`, velocities, `poseValid`,
   `poseTrusted`, the seed fields) stay as mirrors of the best pose so their readers do not change (G10).
3. The hold: `Robot`'s drive step writes exactly 0 to the four drive powers (brake) while `loc.driveHold` is set in
   AUTO; `drive/PedroBridge` refuses with a new `Refusal.HOLD` and reads the Pedro view from `loc` (slewed).
4. Retire the superseded skeleton classes and tests (`OdometryOnlyPose`, `LimelightGeometry`, `LimelightTracker`,
   `OdometryCorrection`, `PoseHistory`, `PoseDrift`, `WallRanging`, and the five matching tests), the `TunableReadsTest`
   allowlist rows for them and for `ContactAnchors` (now on `RobotState.tuning`), and the unused skeleton
   `QbTuning.Vision` and `QbTuning.Wall` entries. The deletions are listed for the main session's review.
5. `LocSimGate.WIRED = true`; run the whole suite, the PR sim set, and once the nightly set; fix or hand back band
   failures; re-record the goldens and the tx golden with `-PupdateGolden` and `-PupdateTxGolden` and a reason.
6. `docs/m3/M3-REPORT.md`: results, measured bands, the confusion matrix summary, deviations, and the open items.

## 8. Packages and file ownership

Paths are relative to `code/`. `M/` = `QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`,
`T/` = `QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/`. A file belongs to exactly one package.

| Package | Files |
|---|---|
| **CORE** (phase A, then phase B) | A: `M/localization/{PoseState,RejectReason,LocFrame,LocSignals,PoseSeed,GyroState,TiltState,Trust}.java`; `M/game/{TagMap,HiveModel}.java`; `M/config/QbTuning.java`; `M/config/generated/FieldConfig.java` (regenerated); `M/core/KineticPort.java`; `M/kinetic/KineticPortLive.java`; `M/io/{ImuOutputs,I2cSchedule,OdometryInputs}.java`; `M/io/hardware/{HardwareLoop,HubIOHardware,ImuIOHardware,OdometryIOHardware}.java`; `T/core/CountingKineticPort.java`; `T/sim/{SimBus,HubIOSim,SimKineticPort,LocSimGate}.java`; `T/game/{TagMapTest,HiveModelTest}.java`; `T/localization/PoseStateTest.java`; `T/io/I2cScheduleTest.java`; `T/io/hardware/OdometryIOHardwareTest.java`; `T/budget/{TxMixSyncTest,TxBudgetTest}.java`; `T/arch/{ArchitectureTest,InputsRoundTripTest,MatchDefaultsTest,TunableReadsTest}.java`; `T/config/TuningCeilingsTest.java`; `data/field.json`; `docs/FIELD-MEASURE.md`; `docs/config-report.md`; `QueenBee/TeamCode/build.gradle`. B: `M/Robot.java`; `M/RobotState.java`; `M/drive/PedroBridge.java`; `M/io/hardware/PedroLocalizerShim.java`; `M/localization/{OdometryOnlyPose,LimelightGeometry,LimelightTracker,OdometryCorrection,PoseHistory,PoseDrift,WallRanging}.java` (removed); `T/localization/{LimelightGeometryTest,LimelightTrackerTest,OdometryCorrectionTest,PoseHistoryTest,WallRangingTest}.java` (removed); `T/{RobotLoopTest,RobotLocWiringTest,InitStatusTest}.java`; `T/drive/PedroBridgeTest.java`; `T/sim/{NoMoveOnSeedLoopTest,PedroRig}.java`; `QueenBee/TeamCode/src/test/resources/replay/**`; `QueenBee/TeamCode/src/test/resources/budget/**`; `docs/m3/M3-REPORT.md`; `docs/m3/handoffs-*.md` |
| **SPIN** | `M/localization/{GyroGuard,PinpointSetup,OdometryGuard,HeadingCheck,TiltWatch,StartAssert,HeadingGate,SpinWatchdog}.java`; `T/localization/{GyroGuardTest,PinpointSetupTest,OdometryGuardTest,HeadingCheckTest,ImuCrossCheckTest,TiltWatchTest,StartAssertTest,HeadingGateTest,SpinWatchdogTest,SpinFixtures}.java`; `T/arch/{NoStrayGyroZeroTest,OdometryWrittenOnceTest}.java` |
| **FUSION** | `M/localization/{FieldPoseEstimator,QbLocalizer,RangeLayer,PoseUncertainty,UpdateRecord,OdomHistory,MechanismHistory,CameraChain,TagSolver,TagUpdate,WallUpdate,ContactAnchors,PoseViews,DriftMeter,TagBearingFix}.java`; `M/math/Kalman3.java`; `M/subsystems/{WallSensors,Vision}.java`; `T/localization/{QbLocalizerTest,PoseUncertaintyTest,PoseUncertaintyConsistencyTest,RangeLayerTest,OdomHistoryTest,MechanismHistoryTest,CaptureTimeTest,CameraChainTest,TagUpdateGeometryTest,TagSolverTest,TagSolverCollinearTest,TagUpdateGatesTest,HiveFitTest,WallGeometryTest,WallUpdateTest,ConsistencyGateTest,ContactAnchorsTest,EstimatorWiringTest,EstimatorPublishTest,PoseViewsTest,PinpointLossTest,DriftMeterTest,LocFixtures}.java`; `T/math/Kalman3Test.java`; `T/subsystems/{WallSensorsTest,VisionTest}.java`; `T/budget/{LocZeroAllocTest,LocOpCountTest,LocCpuBudgetTest}.java` |
| **SIM** | `T/sim/{PinpointPlant,ImuPlant,OdometryIOSim,ImuIOSim,LimelightIOSim,WallRays,WallSensorIOSim,SimChassis,SimWorld,Scenarios,MatchRunner,GoldenRuns,TagCamera,HivePlant,FieldBlockers,LocTruth,ModeCompare}.java`; `T/sim/{TagCameraTest,HivePlantTest,WallRaysBlockTest,PinpointFaultPlantTest,LocSimTest,FusionScenarioTest,FusionTruthScoreTest,LocFaultMatrixTest,AutoSpinSimTest,ModeCompareTest}.java` |

`generated/FieldConfig.java` and `docs/config-report.md` change only through `emit.py` (never by hand). No package
edits `QueenBee/**/com/kinetic/**`, `docs/design/**`, `data/fieldlab.json`, or any CAD file.

## 9. Design gaps and the choices made

| # | Where | What the design says | Choice for M3 | Why |
|---|---|---|---|---|
| G1 | LOCALIZATION.md 4, 16 | `QbLocalizer` runs 5b (odometry health, `TiltWatch`) and 5d (`HeadingCheck`, with `RangeLayer` and `PoseUncertainty` arguments) itself | `Robot` runs the guards just before `QbLocalizer` and passes their results in `LocSignals`; `QbLocalizer` applies the IMU heading update at 5d through its own `RangeLayer` | Same order and math (the guards read only inputs and their own state); SPIN and FUSION build in parallel without compiling against each other |
| G2 | LOCALIZATION.md 6.4, 6.6.6 | The IMU slot runs every 5th loop in AUTO and in IMU mode | `ImuOutputs.fastHeading` and a 6-argument `I2cSchedule.plan` (the 5-argument form kept) | M1's schedule has only the 25-loop slot and the burst; the old signature keeps the M1 and M2 tests unchanged |
| G3 | LOCALIZATION.md 12.2, 16 | `send()` only from step 15 through `KineticPort` | `KineticPort.estimator(KineticPoseEstimator)`; `PURE_KINETIC` gains the estimator class | The port had no estimator call; the spec allows the pure estimator in pure packages |
| G4 | M1-REPORT R9 | A reset counter and "re-send until confirmed" | `OdometryInputs.resetCount` (counted by the IO when a reset or recalibrate lands); `StartAssert` re-sends; `QbLocalizer` re-takes `T` on a count change | A reset is otherwise seen only as a jump, which a moving robot can hide |
| G5 | LOCALIZATION.md 8.1 | `TagMap` per tilt state, in the team frame, meters | Rewritten: 16 tags, both states, normals, meters, zero allocation; the inch API goes with its only user | The M0 copy covered own tags only, in inches, and allocated |
| G6 | LOCALIZATION.md 3.2, 8.1 | The tag face direction is [MEASURE with FieldLab, FL-LOC-5]; the manual gives none | New `data/field.json` key `hive.tagFaceTilt` [MEASURE], default 0 deg (facing straight down), a stated planning placeholder with no manual basis, listed in `FIELD-MEASURE.md` | Field values live in `field.json`; the solver uses tag centers only, so the placeholder affects only the sim's edge-on visibility until measured |
| G7 | LOCALIZATION.md 8.1, M2 G9 | Per-tag FieldLab overrides | Not in M3: `TagMap` reads the row keys (which `emit.py` already fills from a FieldLab row fit) | `data/fieldlab.json` is empty; per-tag data waits for FL-LOC-5 |
| G8 | LOCALIZATION.md 10, 20.1 item 2; ARCH 24 item 28 | A FLOWER dock anchor, one or two axes | Built behind `FLOWER_DOCK_ENABLED` = false and refused as `ANCHORS_DISABLED`; no shovel number and no FLOWER contact offset in M3 | SHOVEL-SPEC-v2 is provisional and the dock contact offset has no manual value; a field-CAD value may not be used |
| G9 | ARCHITECTURE.md 21 `HiveModel` | Up cell, aim point, fill, tip detection, fall window | M3 builds the tilt state, confidence, and mid-tip window, with a `reportTip` hook | That is what localization needs; the rest belongs to M4 and M5 |
| G10 | LOCALIZATION.md 11.1 | `PoseState` in `RobotState` | `RobotState.loc` plus the M1 fields kept as mirrors of the best pose | Minimal diff for PedroBridge, the drive, and replay readers |
| G11 | LOCALIZATION.md 6.6.5, 6.6.6 | AUTO holds with exactly 0 drive power; camera-relative pre-load shots still allowed | M3 sets `loc.driveHold` and the reason; `Robot`'s drive step writes exact zeros in AUTO; PedroBridge refuses with `HOLD`; the shot allowance lands with M4 and M6 | The AUTO program is M6; the hold must already be safe for any path started in M3's test routes |
| G12 | AUTO-SPIN lesson: gyro status in INIT | An INIT line | `GyroGuard.statusLine` and `Robot.initLines(StringBuilder)`, tested in `InitStatusTest`; the OpModes print them when M5 and M6 run `Robot` (today `QbAuto` and `QbTeleOp` are M0 shells) | The text and states are fixed and tested now; only the print call waits for the OpModes |
| G13 | LOCALIZATION.md 17 vs TEST-PLAN.md 4.7 | Clean wall range 180/180/180/280 mm vs 253/253/253/280 mm | `R_CLEAN_MM` from LOCALIZATION.md 17 [VERIFY W1]; tests read the tunable | LOCALIZATION.md 17 owns the tunables; W1 settles the value |
| G14 | M2-REPORT | Robot code reading `limelight`, `sdStall`, or `pinpointFacts` is M3's; `turnDuringZeroDegPerDeg` undefined | M3 reads nothing from `data/fieldlab.json`: the Limelight timing values are `QbTuning.Loc` [est] tunables. Definition for FieldLab: heading error after a zero (deg) per degree the robot turned during the zero window, the turn being the forward-pod rate / ticks per mm / the forward pod's lateral offset (`QbConfig.Odometry`), times the zero time; the analyzer change is a FieldLab follow-up, not M3 | No data yet; one source of values in the loop (`TuningShadow`) |
| G15 | TEST-PLAN.md 6.13, 6.14 | Sim scenario tests in M3 | SIM writes them in parallel, gated by `Assume.assumeTrue(LocSimGate.WIRED)`; CORE phase B sets it | They need the wired localizer; the gate keeps each parallel diff green |
| G16 | LOCALIZATION.md 16 "what the skeleton gives" | Skeleton classes become the new ones | The new classes are written beside them; phase B removes the old ones and their allowlist rows | Parallel packages never break each other's build |
| G17 | TEST-PLAN.md 6.14, 18.2 | 50 seeds per auto-spin scenario; 20 seeds of a 160 s match | PR set: R1, R5, R8 at 10 seeds and `LocSimTest` at 20 seeds; nightly (`-Pqb.simSet=nightly`): all R at 50 seeds | Keeps the unit run short, as TEST-PLAN.md 6.14 says (R1, R5, R8 in the PR set) |
| G18 | LOCALIZATION.md 18.1 vs TEST-PLAN.md 4.7 | `TagGateTest` and `TagUpdateGatesTest` | One class, `TagUpdateGatesTest`, covering both lists | Same content |
| G19 | LOCALIZATION.md 12.3 | APPLY after the gate | Ships SHADOW (`MatchDefaultsTest`); APPLY runs only in tests (`ModeCompareTest`, golden parity); LOC-B1 on the field is later | Items 1 to 3 of the gate are desktop; item 4 needs the robot |
| G20 | LOCALIZATION.md 4, request G40 | `EST_FOLD_MISSED` inferred | Logged when the fused pose moved by more than half the fold on the loop after a fold; counted per minute | The pin has no public read of the absorbed correction |
| G21 | LOCALIZATION.md 8.9, 12.1, ARCH 21 | `MountCalibrator`, `RangeCheck` [B], `WallRayDrawing`, the Kinetic vision page, `replay/LocReport` | Not built in M3 (section 11) | They need the robot, logs, or the Kinetic views of M8 |
| G22 | M2-REPORT | FieldLab's `HeadingCheck` | Not reused; SPIN implements patch 04's rule | FieldLab's trips on one loop and has no IMU health rule |
| G23 | Pinned estimator | Calls `Kinetic.logOnce` and `Kinetic.failOnce` internally | `EstimatorWiringTest` runs it on the JVM first; any setup it needs goes in `LocFixtures` | The pin is never edited |
| G24 | AUTO-SPIN.md 6.1 | Pedro `resetMode` NONE | Already true: Pedro reads `PedroLocalizerShim`, never the Pinpoint; `NoStrayGyroZeroTest` also forbids `new PinpointLocalizer` | No Pedro-owned zero exists |
| G25 | LOCALIZATION.md 6.6.7 | ESD and brownout recovery | `PINPOINT_LOST`/`PINPOINT_BACK`, SUSPECT heading, settings re-write, and the one allowed post-START re-zero (commanded still 1.5 s) are built; the hub-level re-init calls stay [VERIFY the SDK call] | The rest is hardware-layer work with unknown SDK calls |

## 10. Open decisions: the defaults M3 runs on

Every one is the README.md 6 (or ARCHITECTURE.md 24) default; the user may still change any.

| # | Default used | Where M3 uses it |
|---|---|---|
| L1 (ARCH 24 item 16; LOCALIZATION 20.1 item 1) | Wall gate +/-30 mm, escape built but off | `WALL_GATE_MM`, `WALL_ESCAPE_ENABLED` = false |
| L2 amended (ARCH 24 item 39; 20.1 item 3) | The Pinpoint reset waits for the first still second after the INIT confirm; re-zero before START if moved or drifting | `GyroGuard` |
| L3 (20.1 item 5) | Integrate Kinetic's estimator; no `QbFusion` | `QbLocalizer` |
| A7 (ARCH 24 item 7; 20.1 item 4) | Limelight offset a fixed 100 mm code constant | `CameraChain` |
| A9 (ARCH 24 item 9) | No Pinpoint at INIT: no motion in AUTO | `HeadingGate` (`GATE_ODOM`), `StartAssert` |
| R-SPIN-1 (ARCH 24 item 38) | Hold with zero drive power for the rest of AUTO | `AUTO_HEADING_DISAGREE_ACTION` = HOLD |
| DOCK (ARCH 24 item 28; 20.1 item 2) | Centers on the FLOWER if it fits [WAIT SHOVEL-SPEC-v2] | FLOWER_DOCK anchor off (G8) |
| A14 | Non-blocking REV 2m poll; an analog laser only if FL-01 shows blocking | `WallSensors` reads whatever `WallSensorInputs` holds |
| `EST_MODE` (12.3) | SHADOW until the 12.3 gate passes | `MatchDefaultsTest` |
| DEC-12, partner presets, FLOWER pull and lob, shovel v2 | Not touched by M3 | none |

## 11. What M3 does not build (and where it goes)

`MountCalibrator` and the turret zero check (8.9, needs the robot: M9); `RangeCheck` (8.9 [B]); the Kinetic vision
page, wall-ray drawing, and POIs (12.1: M8); `replay/LocReport` (first real logs: M9); the camera-relative pre-load
shots during a hold (M4 and M6); the AUTO program and routes (M6); `HiveModel`'s aim, fill, and fall window (M4, M5);
per-tag FieldLab overrides (after FL-LOC-5); LOC-B1 and APPLY on the field (M9); the field and robot checks of
LOCALIZATION.md 18.4 (M9).

## 12. Commands

PowerShell, in the foreground:

```powershell
$env:JAVA_HOME = "C:\Program Files\Eclipse Adoptium\jdk-17.0.19.10-hotspot"
# from code\QueenBee (or a worktree's QueenBee)
.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.localization.*"
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.sim.*" -Pqb.simSet=nightly
```

From `code/`: `python tools/qbdata/emit.py` (CORE phase A, once, after the `field.json` edit), `python
tools/qbdata/emit.py --check`, `python tools/kinetic/pin.py --check`, `python -m unittest discover -s tools/qbdata -p
"test_*.py"`, `python tools/guards/check_public.py`, and `sh tools/precheck` (phase B). Worktrees (allowed; never
`--force`, never removed by a worker): `git worktree add .worktrees/m3-<package> <CORE commit>` from `code/`, then copy
`QueenBee/local.properties` into the worktree's `QueenBee/`.

## 13. Suggested commits (the main session makes them; "KEYWORD: short description", grouped)

1. `ADD: Localization contracts, tag map, and IMU heading slot` (CORE phase A)
2. `ADD: Auto-spin guards for gyro zero, Pinpoint setup, and heading checks` (SPIN)
3. `ADD: Fusion with the Kinetic pose estimator, tags, walls, and anchors` (FUSION)
4. `ADD: Localization sim plants, fusion scenarios, and mode compare` (SIM)
5. `ADD: Wire the localizer into the robot loop; REMOVE skeleton localization` (CORE phase B)
