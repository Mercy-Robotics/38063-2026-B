# M3 FUSION handoffs

BASE: `b6269a099095138c955f3e1422393b90645f811b`. It came from `git stash create` on main after `git add -A`, so it is
the staged M2 diff on top of 343be98. Its tree is the same as the CORE, SPIN, and SIM bases.

- Worktree: `.worktrees/m3-fusion` (detached). Nothing is committed.
- The FUSION diff is staged: `git diff --cached --binary b6269a099095138c955f3e1422393b90645f811b`.

**CORE phase A is not in BASE.** CORE phase A was not in main when FUSION started.

- The worktree holds CORE's phase A files so that it compiles. They were copied from `.worktrees/m3-core` and match
  CORE's working state at 09:25 (`git diff --name-only <CORE base>` in that worktree, 50 files). They are **not staged**
  and are not part of the FUSION diff.
- INTEGRATE must apply CORE phase A first, then this diff.
- Only the FUSION-owned files and this note are staged, the same way SPIN did it. A plain `git add -A` would have put
  CORE's 50 files into this diff as well.

## Gate

The gate ran in this worktree with JDK 17, CORE phase A present, and SPIN and SIM absent:
`.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest`.

- Assemble is green.
- 821 tests ran: 1 failed and 1 skipped. The skip is BASE's `QbConfigInvariantsTest`.
- The one failure is expected and belongs to CORE: `TunableReadsTest.loopLogicReadsTunablesOnlyThroughTheView` reports
  "localization/ContactAnchors.java is listed but reads no live tunable". `ContactAnchors` now reads only its `Params`,
  which `QbLocalizer` fills through the tuning view. CORE phase B removes the row (see the first handoff line).
- The 114 FUSION tests (28 classes) all pass.
- `python tools/guards/check_public.py` is clean except the known pinned-Kinetic warning.
- `tools/kinetic/pin.py --check` passes.
- Budget (laptop, strict, F = 8 [est]): step 5 p50 about 18 us and p95 25 to 27 us, against the 37.5 us limit. The
  scenario is the worst case: a frame every loop with 11 tags, APPLY, walls, and IMU heading mode.
- Zero allocation: 0 bytes in every 2,000-loop window.

## What FUSION built

All main classes are pure Java and SI. They allocate nothing after construction and use StrictMath where replay depends
on it. Every tunable is read through `TuningView` slots, looked up once in `QbLocalizer.Tuning`. Every source sits
behind its `Loc` switch. With every switch off, the pose equals M1 `OdometryOnlyPose` bit for bit (`QbLocalizerTest`,
3,000 loops with uneven dt).

| Class | Spec | Notes |
|---|---|---|
| `localization/QbLocalizer` (implements `FieldPoseEstimator`) | LOCALIZATION.md 4, 5a to 5k, 12, 16 | Owns T, `PoseUncertainty`, the histories, the estimator (built once through `Vision.newEstimator` and `Vision.configure`; EST_* shadow changes are pushed to the setters), the views, and the drift meter. **Odometry:** `addOdometry` (T∘odo, FTC inches, `odo.sampleNs`) runs before at most one `visionTags` plus the 10-argument `addVision`. **APPLY fold:** folds `correction*` into T, and the range layer skips the next loop. **EST_FOLD_MISSED:** inferred when the next loop's estimator offset did not drop by at least half the fold. **EST_STARVED:** raised after 5 s of refused sends. **Pinpoint loss:** PINPOINT_LOST/PINPOINT_BACK re-seed at the last best pose plus the IMU turn (0.3 m, 5 deg), call `est.reset`, set heading SUSPECT, and clear the walls. **Reset jump:** a `resetSeen` or `resetCount` change is absorbed into T, with P inflated by 50 mm and 3 deg. **IMU heading mode:** applies the IMU heading update (5d). |
| `localization/RangeLayer`, `PoseUncertainty`, `UpdateRecord`, `math/Kalman3` | 7, 17 | Joseph form. Floors of 5 mm and 0.05 deg. Start covariance in wall axes. Chi-square gates 9.0 and 11.8. Blocked for the loop after a fold. |
| `localization/OdomHistory`, `MechanismHistory` | 8.3, 15, L4 | 128-slot rings, interpolation, maximum rates over a window, turret reversal time. |
| `localization/CameraChain` | 8.4 | `QbConfig.Limelight` lens values with the fixed 100 mm offset (decision 8b), turret, and lift. Numeric-Jacobian checked. |
| `localization/TagSolver` | 8.5 | Exactly 3 Gauss-Newton steps over (x, y, theta, dphi) with a pitch prior. FULL or XY by the 0.2286 m baseline and 15 px. At most 8 tags. No-crosshair angles. An ill-conditioned FULL solve is conditioned on the heading prior and reported as XY (see design gaps). |
| `localization/TagUpdate` | 8.6 to 8.10 | **Gates:** the full gate order through `EST_<reason>`. **HIVE fit:** a tilt-state fit per HIVE, reported to `HiveModel` every frame. **INIT refinement:** 5 frames, the mean sent once. **First lock:** 3 FULL frames within 0.5 s. **HEADING_JUMP:** off by switch (AUTO 4 deg, TeleOp 10 deg). **d2:** logged, and refuses only with `TAG_D2_GATE_ENABLED`. |
| `localization/WallUpdate`, `subsystems/WallSensors` | 9 | **Gates:** every 9.3 gate, SENSOR_TIMEOUT and STUCK included, plus the innovation median at each sample's own time and anti-creep STILL_REPEAT. **Limits:** ±30 mm with no escape by default (L1), `R_CLEAN_MM` per face (G13), chi-square 9.0. |
| `localization/ContactAnchors` (adapted in place, `@PortedFrom` kept) | 10 | START, GARDEN_CORNER, and LOADING_ZONE. FLOWER_DOCK is refused as ANCHORS_DISABLED while `FLOWER_DOCK_ENABLED` is false (G8). No shovel or FLOWER contact numbers. |
| `localization/PoseViews` | 11 | Pedro slew of 0.0508 m/s and 5 deg/s; snap between paths at 0.15 m and 5 deg. The driver heading follows only its source (odometry, or IMU in IMU mode). |
| `localization/DriftMeter` | 13.2 | Distance and turn, correction totals, the drift flag with hysteresis, steps counted as relocalizations, NIS per source, reason counts, estimator decision counts. |
| `subsystems/Vision` | 8.3, 21 | **Frame bookkeeping:** keys, duplicates, missed frames, both capture-time forms with the trim, tag size from the corners, and the degree-to-radian readers `txRad`/`tyRad`. **Estimator seam:** `newEstimator` and `configure`, here because the SI rule refuses the pin's inch and degree names inside `localization`. |
| `localization/FieldPoseEstimator` | 16 | The interface: `seed(PoseSeed)` and `update(LocFrame, PoseState)`. |

`TagBearingFix` is unchanged and stays as the cross-check (`TagSolverTest` compares with it). No skeleton class was
deleted, and `Robot.java` was not touched.

## Handoffs (one line per item)

- `T/arch/TunableReadsTest.java` needs the `localization/ContactAnchors.java` ALLOWED row removed, because ContactAnchors now reads tunables only through `QbLocalizer`'s view (this is the one red test in this worktree).
- `M/Robot.java` needs `port.estimator(loc.estimator())` in step 15 only (`EstimatorPublishTest` shows the contract with `CountingKineticPort`) and `loc.setPedroFollowing(follower.isBusy())` each loop, because no FUSION class holds a port or calls `send()`.
- `M/Robot.java` needs to call `loc.setMechanismZeros(turretZeroRad, liftZeroCounts)` when M5's TurretZero and LiftZero land, because `QbLocalizer` turns raw counts into angles itself and has the zeros at 0 until then [VERIFY M5].
- `M/Robot.java` (intent, M4) needs `loc.setGoalCell(hive, cell)` from the armed target, because NOT_GOAL_TAG (`PREFER_GOAL_TAGS`) has no goal until then.
- `M/Robot.java` needs `loc.setFlowerDockWanted(...)` only after SHOVEL-SPEC-v2 is approved, because FLOWER_DOCK stays ANCHORS_DISABLED until then (G8) [VERIFY SHOVEL-v2].
- `M/localization/LocFrame.java` could carry `turretRad` and `liftM` from the mechanism layer, because `QbLocalizer.pushMechanisms` converts raw counts with `QbConfig.Turret.COUNTS_PER_RAD` and `QbConfig.Lift.COUNTS_PER_M` itself.
- `M/config/QbTuning.java` (`Loc`) needs slots for these `TagUpdate.Params` constants, because they are [est] values with no tunable: `LL_APRILTAG_PIPELINE` (0, [VERIFY the Limelight setup]), `TAG_FULL_MAX_HEAD_SIGMA_DEG` (1.0), `HIVE_SINGLE_CELL_SIGMA_MM` (100), `HIVE_FIT_SHARE` (0.3), `INIT_REFINE_FRAMES` (5), `INIT_AGREE_MM` and `INIT_AGREE_DEG` (20, 1.0), `INIT_SEED_MM` (100), `FIRSTLOCK_WINDOW_S` (0.5), `BOUNDS_MARGIN_MM` (50), and `CAM_RESID_TAU_S` (5).
- `data/field.json` (CORE) needs a HIVE frame footprint key (manual-derived, [MEASURE]), because 8.6 OUT_OF_BOUNDS also refuses a center inside the HIVE frame footprint. Today only the field footprint (50 mm margin) is checked.
- `T/arch/ArchitectureTest.java` could exempt the pinned estimator's own names (`maxJumpIn`, `maxRangeIn`, and others), because the builder and setters live in `subsystems/Vision` (`newEstimator`, `configure`) only to stay out of the SI rule.
- `M/localization/HandoffPose` and `FieldPoseEstimator.saveHandoff` are needed in M6, because the AUTO-to-TeleOp hand-off (LOCALIZATION.md 16) is not in M3.
- `T/sim/*` (SIM) can use `LocFixtures` (now `public`): its `Rig`, `Camera` projector (independent of `TagSolver`), `WallBench`, and `Bench`. The budget trio uses `LocFixtures.Bench`.
- `M/localization/QbLocalizer.java` calls `HiveModel.setLimits(HIVE_CONFIRM_FRAMES, HIVE_CONFIRM_S, HIVE_TIP_WINDOW_S)` every loop, and `TagUpdate` calls `reportFit` per HIVE per frame, so `Robot` must not do either (from CORE's handoff).
- These `QbTuning.Loc` names are not read by FUSION: `WALL_REACT_S`, `HANDOFF_*`, and `SHADOW_ALERT_*`. `HANDOFF_*` waits for M6. `SHADOW_ALERT_*` is a Robot or telemetry item for CORE phase B.

## Design gaps and deviations

- **The 8.5 accuracy table cannot be met face-on.** The table gives "four UP-CELL tags" at 1, 2, and 3 m. Four tags in
  one row seen face-on cannot separate a sideways shift from a turn: with 0.1 deg noise, FULL gave 12, 68, and 212 mm
  at 1, 2, and 3 m. Two changes follow:
  - When the FULL heading sigma exceeds 1 deg [est], `TagSolver` conditions the solve on the heading prior and reports
    XY.
  - `TagSolverTest` checks the table at oblique views of the HIVEs: 60 deg at 1 m and 2 m, 150 deg at 3 m.
- **TOO_FAR is per tag.** Tags beyond 3.0 m or under 15 px are dropped. The frame is refused only when none remain,
  which follows the 8.6 wording "every tag".
- **USE_OPPONENT_HIVE_TAGS = false drops the opponent HIVE's tags with HIVE_STATE_UNKNOWN.** 8.6 has no reason of its
  own for this.
- **The 8.7 "0.3 m cannot confuse them" holds only with both CELLs of a HIVE in view.** Each tilt state is tried with its
  own lens placement, which is 2 damped Gauss-Newton steps on the lens x and y from the tags' horizontal angles. The
  score is the difference between the two CELLs' mean vertical residuals, so a common pitch or range error cancels.
  - **Both CELLs in view:** every direction to 0.3 m was right (`HiveFitTest`).
  - **One CELL in view (a single row):** height trades against range. At 0.3 m that fit could pick the wrong state. It
    is therefore reported only while the position sigma is under 0.10 m [est] and the pose is not LOST. Within that, it
    was never wrong to 0.1 m and always right to 50 mm. Beyond, it may answer "neither", which drops the tags; it never
    names the wrong state.
- **A CONFIRMED state is tried first in the fit (CPU budget).** When it fits, the other state is not computed. When it
  does not fit, both are tried, so a tip is still caught.
- **Corrections smaller than twice the pin's floor are not folded.** The floor is the 0.002 "applied correction" floor,
  in inches plus 10 per radian. Below it the pin never looks for an applied correction, so a fold would count twice.
  Such a correction stays in the estimator's offset, which the best pose includes.
- **The best pose includes the estimator offset in SHADOW too.** This follows "The best pose is the same in both modes
  by design". The offset is exactly 0 without vision, which keeps the odometry-only result bit for bit.
- **The anchor chi-square limit is 100 [est].** It is not in section 17.
- **The tag accept is a diagonal update.** It uses the sent R (`PoseUncertainty.tagAccepted`) and the heading only in
  FULL. The XY lever term `R_xy += g gᵀ σθ²` is carried by the solver's heading-prior covariance, which is the same term.
- **NOT_GOAL_TAG is a drop counter** (`TagUpdate.notGoalDrops()`), not a frame reason.

## [VERIFY]

- Image roll ρ: the image is assumed upright, the Limelight default. Check it in the Limelight UI and in the Robot Check
  tilt step (`CameraChain`).
- The Limelight `botpose` frame and units used as the first-lock guess (FTC field, m and deg) (`TagUpdate`).
- The AprilTag pipeline index 0 (`TagUpdate.Params.aprilTagPipeline`).
- Turret and lift zeros come from M5 (`QbLocalizer.setMechanismZeros`).
- The FLOWER dock anchor is not built (`ContactAnchors`, [VERIFY SHOVEL-v2]).
- Tag size: 54 px at 1 m when no corners are reported [est] (`TagUpdate`).
- These are [est] until FieldLab measures them, as listed above: the single-CELL sigma limit of 0.10 m, the FULL
  heading-sigma limit of 1 deg, and the fit share of 0.3.
