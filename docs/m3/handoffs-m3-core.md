# M3 CORE handoffs (phase A)

BASE: `0e9060e91cd1a8a571251f4a34e179e49834d0a7` (from `git stash create` on main after `git add -A`: the staged M2
diff on top of 343be98). Worktree: `.worktrees/m3-core` (detached). Nothing is committed; the diff is staged
(`git diff --cached --binary 0e9060e91cd1a8a571251f4a34e179e49834d0a7`).

Phase A is done and green: 716 unit tests, 1 skipped (the same skip as at BASE), 0 failures. Phase B has not started.
It needs the SPIN, FUSION, and SIM merges (`QbLocalizer`, the guards, and the sim IOs do not exist yet).

## Items for other packages (one per line)

- `config/TuningView.java` and `config/TuningShadow.java` need `getInt(slot)` and `getBoolean(slot)` because int and boolean slots are stored as raw long bits. Today a reader must write `(int) Double.doubleToRawLongBits(view.getDouble(slot))`. SPIN and FUSION read many int and boolean `QbTuning.Loc` values, such as `EST_MODE`, `AUTO_HEADING_DISAGREE_ACTION`, `ODOM_FAULT_*`, and the `*_ENABLED` switches. This blocks clean SPIN and FUSION code: add it before they read tunables.
- `sim/ImuIOSim.java` (SIM) needs `bus.imuFast = out.fastHeading;` in `applyOutputs` because `HubIOSim` now passes `bus.imuFast` to the 6-argument `I2cSchedule.plan`. The hardware side does the same in `ImuIOHardware` (G2).
- `sim/OdometryIOSim.java` (SIM) needs to increment `in.resetCount` when a reset or recalibrate request lands, as `OdometryIOHardware` does now (G4), because guards in SPIN read `resetCount`.
- SPIN's `HeadingCheck` (or whoever owns the step-5 IMU request) needs to set `ImuOutputs.fastHeading` every loop while AUTO runs or the heading is in IMU mode. `ImuOutputs.safe()` clears it each loop: it is a per-loop request.
- FUSION's `TagUpdate` needs to call `HiveModel.setLimits(HIVE_CONFIRM_FRAMES, HIVE_CONFIRM_S, HIVE_TIP_WINDOW_S)` from the tuning view, `reportFit` once per HIVE per frame, and `midTip`/`confident` before it uses a HIVE's tags (8.6, 8.7).
- FUSION needs to derive the estimator's `maxRangeIn` as `MAX_TAG_RANGE_M / 0.0254` where it pushes the setters, because `EST_MAX_RANGE_IN` is derived in LOCALIZATION.md 17 and has no tunable of its own.
- `shared/bench/TxMix` (the FL-02 bench owner) needs a fast-heading mix (the IMU every 5th loop) because the FL-02 mixes model only the routine 25-loop IMU slot. `TxMixSyncTest.fastHeadingOnlyAddsImuReads` pins what the fast slot changes.
- The main session should commit these emit-generated header-hash-only changes along with `data/field.json`, because `emit.py` rewrote every generated file's input hash: `config/generated/{ClearanceMap,Ports,QbConfig}.java`, `test/.../config/generated/GoldenPoses.java`, `QueenBee/robot-config/QueenBee.xml`, and `docs/HARDWARE.md`. Only `FieldConfig.java` and `docs/config-report.md` have content changes.
- The main session should review the re-recorded `replay/g00-m1-square.{wpilog,json}`, which were re-recorded because `OdometryInputs.resetCount` and `ImuOutputs.fastHeading` changed the logged bytes. Same loops, same truth, same leg ends. Reason line: "M3 phase A: OdometryInputs.resetCount and ImuOutputs.fastHeading added to the logged records (M3 G2, G4)". The tx golden is unchanged and `TxBudgetTest` is untouched.

## Deviations and design gaps

- **Enum choices are int codes.** `TuningShadow` holds primitives only, and `TuningShadowTest` asserts that there are no unsupported fields. So `EST_MODE` (`EST_SHADOW` 0, `EST_APPLY` 1, equal to `KineticPoseEstimator.SHADOW`/`APPLY`), `AUTO_HEADING_DISAGREE_ACTION` (`ACTION_HOLD` 0, `ACTION_IMU` 1), and `LL_TIME_SOURCE` (`LL_SOURCE_HUB_STAMP` 0, `LL_SOURCE_STALENESS` 1) are ints with named constants.
- **`QbTuning.Loc` holds 179 tunables.** It covers every LOCALIZATION.md 17 name except `EST_MAX_RANGE_IN` (derived, see above) and `FIX_MAX_AGE_S` (which lives with the shot constants, SHOT-PHYSICS.md 12.4). It adds the M3 switches, the Limelight timing values (G14), and named limits for every guard in 6.6.x, 8.x, 9.x, 10.x, and 7.5. Section 17 groups many of those limits without giving each a name. The values come from the design text and are [est] until FieldLab.
- **`WALL_GAIN` defaults are {1.0, 303.0303, 303.0303, 303.0303}.** Section 17 says "1000/3.3 per V" for all four, but slot 0 (front) is the REV 2m, which reports mm, so its gain is 1. The faces use the `WallSensorInputs` slot order (front, left, right, rear), and `PoseState.FACE_*` aliases those slots. The arrays are [MEASURE].
- **`R_CLEAN_MM` = {180, 180, 180, 280}** follows LOCALIZATION.md 17 [VERIFY W1] (G13; TEST-PLAN.md 4.7 says 253/253/253/280).
- **`RejectReason`:** the 9.3 wall reason `MOVING_TOO_FAST` is named `WALL_MOVING_TOO_FAST`, because the name clashes with the tag reason. `HEADING_JUMP` is the one demotion (`isDemotion()`). The `EST_*` codes are 500 + the pinned estimator code, and `PoseStateTest` checks every `reasonName` against the pin.
- **`KineticPort.estimator` is a default no-op method.** An abstract method would break `UpdateOrderTest` (not a CORE file), which implements the interface. `NONE` inherits the no-op (it is a shared constant and cannot hold a counter), while `CountingKineticPort` and `SimKineticPort` count calls.
- **`TagMap.sigmaMapM(id, tunedSigmaMapM)`** replaces the plan's `sigmaMap()`: the per-tag value stays on the caller's tuning-view read (TunableReadsTest), and the signature is ready for per-tag FieldLab values (G7).
- **The skeleton `LimelightTracker` and its test still compile.** They use a private inch view over the new meters `TagMap` (`tagPositionIn`, `ownUpCellTag`, keyed in the RED frame as before). Phase B deletes both (G16).
- **`hive.tagFaceTilt` defaults to 0 deg** (facing straight down). It is a planning placeholder with no manual basis, flagged [MEASURE] (FL-LOC-5) and listed in docs/FIELD-MEASURE.md. No field-CAD value was used. `FieldConfig.UNMEASURED_COUNT` is now 20.
- **There is no `MATCH_LOCK` constant yet** (it comes with the match OpModes). `MatchDefaultsTest.committedLocalizationDefaultsAreMatchSafe` scans the committed QbTuning source for `EST_MODE = 0`, `WALL_ESCAPE_ENABLED = false`, `DISABLE_GYRO_GUARD = false`, `AUTO_HEADING_DISAGREE_ACTION = 0` (HOLD), and `FLOWER_DOCK_ENABLED = false`.
- **One check fails at BASE too.** `tools/qbdata` `test_extract.SnapshotTest.test_the_snapshot_read_equals_the_committed_data` fails on main as well: the live CAD layout snapshot (mass.cgDeployed and others) has moved since data/ was committed. CORE did not touch it. It clears when the CAD snapshot is re-extracted after approval.
- **The FieldLab build step of `sh tools/precheck` was not run in phase A**, because no FieldLab file changed. Every other precheck step was run (see below).

## Phase B (blocked; nothing started)

Phase B waits for the SPIN, FUSION, and SIM merges. Its steps:

- Robot step 5/15 wiring, `RobotState.loc`, and the AUTO drive hold with `PedroBridge` `Refusal.HOLD`.
- Delete `localization/{OdometryOnlyPose,LimelightGeometry,LimelightTracker,OdometryCorrection,PoseHistory,PoseDrift,WallRanging}` and their five tests.
- Remove the TunableReadsTest allowlist rows (including ContactAnchors), and the skeleton `QbTuning.Vision`/`Wall` entries.
- Set `LocSimGate.WIRED = true`, then run the PR and nightly sim sets.
- Re-record the goldens.
- Write `RobotLocWiringTest`, `InitStatusTest`, and `M3-REPORT.md`.

## [VERIFY]

- [VERIFY] `QbTuning.Io.IMU_FAST_MOD` = 5 (about 10 Hz at a 20 ms loop); FL-01 checks the hub budget with it on.
- [VERIFY] `HIVE_TIP_WINDOW_S` 2.1 s (swing about 0.6 s plus settle about 1.5 s, 8.6).
- [VERIFY] The ID order inside each CELL's sticker (-outer, -inner, +inner, +outer in ID order; FL-LOC-5, KB-38).
- [VERIFY SHOVEL-v2] `FLOWER_DOCK_ENABLED` stays false until SHOVEL-SPEC-v2 is approved and sets the dock stop (G8).
- [MEASURE] `hive.tagFaceTilt`, `WALL_GAIN`, `WALL_OFFSET_MM`, `WALL_BIAS_MM`, `WALL_LATENCY_MS`, `SIGMA_*`, `EXPOSURE_MS`, the `LL_*` timing values, `PINPOINT_YAW_SCALAR`, `ODOM_MAX_TURN_DPS`, `TURRET_BACKLASH_DEG`, and `K_HEAD_TIME`.

## Gates run in the worktree

- `gradlew --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest`: green (716 tests, 1 skipped).
- `python tools/qbdata/emit.py --check`: 9 generated files match.
- `python tools/kinetic/pin.py --check`: matches (127 files).
- `python tools/guards/check_public.py`: clean, with only the one pinned-Kinetic warning.
- `python -m unittest discover -s tools/guards`: OK.
- `python -m unittest discover -s tools/qbdata`: 81 of 82 pass. The failure is the snapshot test above, which also fails at BASE.
