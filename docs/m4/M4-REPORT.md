# M4 report: Shot (integration of CORE phase A, SURFACE, SOLVE, and SIM, then CORE phase B)

Status: integrated in the main working tree and staged, not committed. The four package diffs (CORE phase A, SURFACE,
SOLVE, SIM) applied cleanly with `git apply --3way --index`, in that order, with no conflicts. CORE phase B (the wiring,
the skeleton removal, and the handoffs) was done on top of them. The package worktrees under `.worktrees/m4-*` are left
in place and unchanged. Package notes: `handoffs-m4-core.md`, `handoffs-m4-surface.md`, `handoffs-m4-solve.md`,
`handoffs-m4-sim.md`.

## 1. Gate results

| Gate | Result |
|---|---|
| `:TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17) | At integration 1,226 tests; **after the review fixes 1,237 tests, 0 failures, 9 skipped** (section 9). The skips: `QbConfigInvariantsTest` i14 and 6 auto-spin races (skipped before M4), `ShotSurfaceWriter` (runs only with `qb.writeShotSurface=true`), and `ShotFitCli` (runs only with `qb.shotFitDir`) |
| M4 test classes (shot, sim.shot, shotfit, Vec3, NormalCdf, Mailbox, ComputeWorker, AssetHash, ReplaySurfaceSwap) | 57 classes, 255 tests, 0 failures, 2 skipped (the two above) |
| `python tools/qbdata/emit.py --check` | 9 generated files match `data/` |
| `python tools/kinetic/pin.py --check` | Matches; nothing under `com/kinetic` changed |
| `python tools/guards/check_public.py` | At first integration it **failed** on this report (the lob accuracy maximum in section 3 matched a field-CAD figure; both reviews, B1). Fixed in the review fixes (section 9); clean now, except the one known pinned-Kinetic warning (`KineticProject.java`) |
| `tools/guards` unit tests | 41 OK |
| `tools/fieldlab` unit tests | 16 OK (3 skipped) |
| `tools/qbdata` unit tests | 81 of 82. The failure, `test_extract.SnapshotTest`, compares the live CAD layout snapshot with `data/`; other runs are editing that CAD (the drift is in mass and size keys). M4 changed only `data/field.json` under `data/`. Same as at M3 |
| `docs/design/` | Unchanged |
| Nightly shot set (`-Pqb.simSet=nightly`, sim.shot only, run once) | Measured, not passed: after the review fixes **V2 and the moving grid fail** nightly (section 9.3). The nightly set is not part of the PR gate |

## 2. What works

- **Robot step 8 is `ShotStep`** (`shot/ShotStep.java`, new, pure). Compute-only (G4): it never writes a gate command.
  Each loop:
  1. `ShotParams` from the step-3 tuning view.
  2. The surface rebuild rule: the logged swap applied at the loop boundary, the live trigger values compared, and a
     practice rebuild posted, resumed, or cancelled. A swapped surface goes to the solver here, on the loop thread.
  3. `ShotInputs` built once from the logged inputs and the localization output, then validated. An untrusted pose
     (heading SUSPECT, the HEADING_DISAGREE hold, Pinpoint lost, or a trust state paths may not run on) reaches the
     solver as untrusted, so the gate allows only camera-relative aim (G23; the auto-spin lessons). The M5 sources
     (ball staged and typed, gate crank, lift state, turret zero, hood map) stay unknown and fail closed.
  4. `WheelSpeedObserver` on the flywheel encoder, with the volts the write phase applied last loop.
  5. The target (`HiveModel.target`: our up CELL), and `QbLocalizer.setGoalCell` every loop (G22; -1, -1 with no
     target, so a localizer reset never keeps a stale goal).
  6. `solveAndGate`: `MovingShotSolver.step`, the gate context (`ShotRules.check` on the solver's arc, camera aim, the
     live cross-check, `FlowerTarget.ringDepthMeasured`), and `FireGate.evaluate` in AUTO (AUTO OpModes) or AUTO_SCORE
     (otherwise). It fills `RobotState.shot` and `RobotState.fire`.
- **Surfaces at construction.** `RobotHooks` gained the shot setup: the surface source (`ShotSurfaceSource`, default
  none: no surface, MANUAL preset only), the rebuild worker (default an inline worker), and the rebuild carry. The sim
  and replay load the committed `assets/queenbee/shot-*.bin` (`sim/SimShotSurfaces`, loaded once per test JVM).
  `ShotSurfaceSource.fromStreams` is the form the robot's OpMode uses with the Android asset manager (a failed open
  goes through the loader, which raises `SHOT_SURFACE_LOAD_FAILED`).
- **The worker.** Step 3 calls `collect` (live and sim only); step 12 runs one rebuild chunk on an inline worker while
  no match OpMode runs; `Robot.stop()` stops a threaded worker. `ShotStep.PRACTICE_STEP_S` = 2 ms (the SURFACE
  recommendation: only 2 ms surfaces have passed the accuracy gate).
- **Replay.** A logged swap is rebuilt from the logged tuning on the swap loop and offered through
  `provideReplaySurface`; `ReplayHarness` reports "surface not bit-identical" when `swapMisses() > 0`.
  `ReplaySurfaceSwapTest` records a practice rebuild (a POLLEN Cd change through the tuning channel in INIT), replays
  it, and gets the same surface, bit for bit, on the same loop.
- **Logging and Kinetic.** `/Shot/Solution` and `/Shot/Fire` are raw log entries every loop (written when changed,
  always in a key frame; `InputRecorder.recordShot`, sized into the frame budget). Step 15 publishes the same two
  objects as `Shot/Solution` and `Shot/Fire` Kinetic inputs groups (no-ops in competition mode). The 3D arc topic is an
  M8 handoff (G24).
- **INIT line.** "Shot surface: OK / stale (WARNING: ...) / rebuilding (auto-fire waits) / failed (MANUAL preset only)
  / not loaded (MANUAL preset only)".
- **The skeleton is retired (G16).** `shot/AimSolver`, `ShotSelector`, `ShotTable`, `FireControl` and the tests
  `ShotTableTest`, `FireControlTest` are deleted (`git rm`, recoverable from HEAD). `FireGate` carries
  `@PortedFrom("skeleton:logic/shooter/FireControl.java")`. `QbTuning.Shooter.SHOT_TABLE*` is removed;
  `@TunedAgainst(RELEASE_OFFSETS)` moved to `QbTuning.Shot.DALPHA_POLLEN_DEG` and `DALPHA_NECTAR_DEG`.
  `SoftLimitsTest` checks the hood limits through the solver's limits; `TuningCeilingsTest` lost the table test;
  `TunableReadsTest` lost the two skeleton rows; `README.md` lists the new `shot/` and `core/` classes.
- **The sim policy.** `sim/shot/SolverPolicy` is the same `ShotStep` on the rig's inputs, with its own `HiveModel`
  target, the committed surfaces, and the calibration stage set to C2 (the drawn world's model values are the
  world's nominal values, which C2 certifies on the robot). It learns from every fired shot like the practice trims
  (`ShotTrim.addRecord` with the seen offset from run B's predicted crossing and run B's sensitivity) and stands in for
  the team's refit when a trim passes half its bound (section 4). `ShotSimGate.WIRED = true`.
- **Budgets.** `BudgetHarness` gained `shotStill` (TeleOp, still, 1.1 m in front of our up CELL, the HIVE state known:
  a full solve and gate every loop) and `shotMoving` (the square laps with the target armed). `CpuBudgetTest` times the
  shot row (it is no longer "not built"); `ZeroAllocTest.shotSolveInMatchModeAllocatesNothing` holds the shot loop to 0
  bytes.
- **Other handoffs done.** `NanoSource` doc (the worker's time limit); `QueenBee/.gitattributes` `*.bin binary`;
  `TagMapTest` expects 24 [MEASURE] keys; `MovingShotSolver.vertPerVRel` and `verifyRangeM` (run B's sensitivity,
  the SOLVE handoff, kept off `ShotSolution` so the logged layout stays); `UpdateOrderTest` expects the two shot
  publishes.

## 3. Done-when tests (M4-PLAN 1), pass counts from the final run

| Gate | Tests | Result |
|---|---|---|
| FlightModelNoAir / Terminal / Energy / Step / Sensitivity, Magnus | 2 / 1 / 2 / 4 / 2, 5 | pass |
| LaunchModel, LaunchEnergyProperty, ReleaseGeometry, WheelSpeedObserver | 4, 2, 3, 4 | pass |
| ShotSurfaceAccuracy (p99 0.74 / 0.76 / 1.47 mm, max 1.43 mm HIVE, under 2 mm lob), ShotSurfaceShape | 2, 5 | pass |
| NormalCdf, Vec3, ShotSolutionLog, InputsRoundTrip, MatchDefaults, ShotParams | 3, 5, 7, 5, 5, 4 | pass |
| ShotSurfaceLoader, ShotSurfaceHash, AssetHash, ShotSurfaceRebuild | 12, 5, 2, 14 | pass |
| Mailbox, ComputeWorker, WorkerBudget (reported) | 5, 7, 1 | pass |
| ApertureCheck, HiveModel (extended), FlowerTarget | 8, 15, 4 | pass |
| MovingShotGalilean (200 cases), NewtonCrossCheck, Feasibility, Refusal, MovingShotSolver | 1, 1, 6, 8, 13 | pass |
| ReleasePrediction, TurretRateFeedforward, DriftLeadAgreement, ShotCheckSplit | 2, 1, 2, 3 | pass |
| ShotUncertainty, FireGate, FireGateSourceLoss, FireOverrideScope, CameraRelativeAim | 5, 12, 11, 4, 5 | pass |
| ShotTrim, ShotArc, ShotRules, ShotDeterminism | 7, 2, 5, 1 | pass |
| ShotOpCount (worst 63 of 72 lookups), ShotZeroAlloc (0 bytes per 500 loops), ShotSolveTiming (p95 about 29 us of 125) | 3, 1, 1 | pass |
| TruthLaunch, TruthFlight, CellContact | 8, 5, 11 | pass |
| ShotSimValidation (V1, V2, V3, V8, V9 and the reports) | 7 | pass (PR set). At integration V2 asserted nothing in the PR set and V3 passed with nothing fired; both fixed in section 9 |
| ShotFit (synthetic recovery: Cd within 0.001, clScale within 0.004, eta0 within 0.5%) | 4 | pass |
| **RobotShotWiringTest** (new) | 5 | at integration it did not test its row (a conditional assertion, no `POSE_UNTRUSTED` check, no trusted control, the goal checked only through `ShotStep`); rewritten in section 9 (7 tests). The camera-aim half stays open (5.3) |
| CpuBudget (shot row; `shotStill` p95 16 us, `shotMoving` p95 16.5 us, laptop limit 125 us), ZeroAlloc (shot loop 0 bytes) | 5, 4 | pass |
| ShotRigOracle (PR: 72 of 72 made; nightly: 400 of 400) | 3 | pass |
| `shots-still-grid` (PR: 71 of 72 fired, 71 made; nightly: 396 of 400 fired, 392 made, 99.0%) | 1 | at integration the gate was weaker than the plan (80% fired and 90% of fired made, not 90% of attempts made) and ran 1.0 to 2.0 m, not 1.0 to 3.5 m (section 4); see section 9 |
| `shots-moving-grid` (PR: 17 of 48 fired, all made; nightly: 135 fired, 130 made, 96.3%) | 1 | **not a pass** at integration: the gate checked only the made share of fired shots, and 31 of 48 PR attempts (all 12 turning ones) never fired. Fixed in section 9 |
| `shots-mismatch` (nightly report): solver 394 of 397 fired made; oracle 400 of 400 | 1 | reported |
| V3 (nightly: 393 of 398 made after 30 calibration shots) | in V | pass |
| ReplayParity (golden re-recorded once, reason in the sidecar), Determinism, ReplaySurfaceSwap (new) | 4, 3, 1 | pass |
| Closing: emit, pin, public guard, no `com/kinetic` or `docs/design/` change | | pass |

## 4. Choices made during integration (deviations)

- **The still and moving grids use the field-reachable spots.** Our up CELL faces a wall about 1.4 m away (the HIVE
  pivot at mid-field and `hive.aimOut`, both game-manual-derived `FieldConfig` values), so the designed grid
  (TEST-PLAN 6.10: 1.0 to 3.5 m at bearings -30, 0, +30 deg) is mostly off the field: past about 1.2 m straight out
  the release point is outside the field and the gate refuses it (`OUTSIDE_ENVELOPE`, correctly). `ShotScenarios` now
  cycles ranges 1.0 to 2.0 m (0.25 m steps) and bearings -45 to +45 deg (15 deg steps), kept where the turret axis is
  on the field with half the robot's width to spare (15 spots). Bearings of 60 deg were dropped: the solver finds no
  clear aperture there (`NO_SOLUTION`), though the truth CELL still catches some of those balls.
- **The truth CELL's anchor now matches the robot's** (`ShotRig.fieldCell`): the opening plane passes through the aim
  point, with the lip where that plane meets `hive.cellLipZ`, the same anchor as `HiveModel.target`. Before, the truth
  put the lip at `hive.aimOut` under the aim point, about 90 mm off the robot's plane along the normal; the SIM handoff
  flagged it. With it every grid shot carried a fixed vertical bias and the nightly grids failed. Both anchors are
  [MEASURE] defaults until a real CELL is measured (`hive.aimOut`, `hive.aimZ`, `hive.cellOpeningTilt`).
- **The sim policy stands in for the refit.** The drawn world's efficiency drift is -1% per 20 shots (TEST-PLAN 6.4)
  [est], and the trim layer's rate limit (`TRIM_RATE_V_REL` 0.005 per 10 shots, per range bin) is no faster than that
  drift in one bin and slower across two, so trims alone fall behind and pass the 3% bound by design. When
  `refitNeeded` trips, the policy scales the piece's eta terms and spinEta (so the spin ratio and the surface stay) by
  the tripped trim times the mean speed residual of the shots since the last refit, and re-seeds the trims. Without it
  the 200-shot nightly grid made 30% of fired shots.
- **`MovingShotSolver.vertPerVRel` and `verifyRangeM`** (public fields) instead of a new `ShotSolution` field, so the
  156-byte logged layout stays.
- **The goal cell is set every loop**, not only on a change (a localizer reset clears it).
- **The replay golden `g00-m1-square` was re-recorded once** with a reason (the new log entries and `WorkerInputs`
  fields). The logged outputs did not change; the old golden also replayed bit for bit. The transaction golden did
  not change.
- **The rebuild carry stays per robot** (a fresh carry when the hooks give none). No OpMode builds `Robot` yet, so the
  process-wide static carry and its `mutable-statics.txt` line wait for the OpMode wiring (M5), with the threaded
  worker started at INIT.
- **`ShotStep` also handles the replay rebuild** (`setReplay`, from `Parts.replaysExtras()`), so `Robot` stays small.
- **Found by review, not listed at integration:** run B flew the wheel speed now, not
  `WheelSpeedObserver.predictAtRelease` (SHOT-PHYSICS 9.6); and the solver took the NECTAR launch angle as hood +
  dAlpha while the truth sim and `ShotFit` take the CAD table elevation + dAlpha (about 0.7 deg apart). Both fixed in
  section 9.

## 5. Gaps and open items

### 5.1 Findings for the design owner

- **The real-field shot envelope is short.** From our up CELL the reachable still shots are about 1.0 to 1.5 m, and
  up to about 2.0 m only from 45 to 60 deg off the CELL's axis, where the aperture is narrow. The surface spans 0.6 to
  4.4 m, and TEST-PLAN 6.10 and the M4 grid assumed 1.0 to 3.5 m. Worth a look in SHOT-PHYSICS 7 and the auto planner's
  shot spots (M6, M7), and on a real field.
- **Trim rate against drift** (section 4): either the drift [est] is high, or `TRIM_RATE_V_REL` needs to be faster for
  sessions with real wear. The team will see it as frequent "Refit the shot model" alerts.
- **DriftLead uses R / (V cos thetaG), not the flight time** (SOLVE deviation): SHOT-PHYSICS 10.1 needs a note.

### 5.2 Nightly V2: P(make) is conservative

In the drawn world the robot's P(make) under-predicts. Nightly V2: the 0.8 to 0.9 bin predicts 0.852 and sees 0.981
(517 shots); the 0.9 to 1.0 bin predicts 0.927 and sees 0.982. The gate is within 5 points, so V2 fails nightly (the
PR set passes: no bin reaches 200 shots). The still and moving grids show the same direction. Conservative is the safe
side (fewer shots fired), but the sigma budget of SHOT-PHYSICS 11.2 [est] and the sim's noise [est] disagree. Left for
the P2b and P3 measurements rather than tuned to the sim. Also: the 2,000-shot V2 run drives the drawn world's drift
far past any real session (it fired 791 of 2,000, the rest refused as the wheel ran out of range).

### 5.3 Handoffs still open

- **OpMode wiring (M5):** a static `ShotSurfaceRebuild.Carry` plus its `mutable-statics.txt` line; a threaded
  `ComputeWorker` started at INIT and stopped by `Robot.stop()` (already wired); `ShotSurfaceSource.fromStreams` on the
  asset manager.
- **Localization:** fill `camAim*`, `camAgeS`, `camCaptureS`, `cellTagsVisible` in `ShotInputs` (with
  `camAimFromTag(lensToTagPlate, hive.tagToAimField)`, G27); until then the camera-relative path is never used on the
  robot.
- **M5 `FireMachine`:** `setFeedWindow`, `noteFired`, `DriftLead.stillEnough` and `lead`; the G403/G404 margins (now
  local constants in `ShotRules`); the hood map (`hoodFeedbackValid`), `TurretZero`, `LiftMachine`, the ball and gate
  sources, the IMU rate window, and the hold-fire binding, which `ShotStep` fills as unknown today.
- **`MECH_MAX_AGE_S`** (0.040 s, a `FireGate` constant) as a `ShotParams`/`QbTuning` tunable.
- **`WorkerInputs.surfaceSlot`** (optional): `apply` matches by hash and CRC already.
- **Kinetic `Shot/Arc3d`** (M8, G24).
- **Missing obstacles:** the FLOWER backstop and pipes, and the shovel arc, are not shot obstacles yet.

## 6. [est] and [VERIFY] still open

- [VERIFY CAD] G10: QbConfig's roller ratio is still 1.35 (16T) while the starting etas are from the 18T study, so
  Sspin0 is about half the planned value until the CAD changes and `emit.py` and `buildShotSurface` run again
  (`AssetHashTest` fails until they do).
- [MEASURE] `hive.cellOpeningSide`, `hive.cellOpeningTilt`, `flower.topRingDepth` (the lob stays refused until
  measured), and the CELL anchor (`hive.aimOut`, `hive.aimZ`), now shared by the robot and the sim.
- [VERIFY] the HIVE leg top taken as `HIVE_PIVOT_Z_M`.
- [VERIFY SHOVEL-v2] `LOB_AIM_LONG_M`, `LOB_SEAT_SD_M`, `LOB_BENCH_PASSED`, the lob grid's range span; no shovel spec
  number is written.
- [MEASURE FieldLab] the hub rebuild time (estimated about 9 s at 2 ms with F = 8) and the hub factor for the shot row.
- [VERIFY SDK 12.0, FL-02] the worker thread's priority and CPU group on the hub.
- [est] CELL restitution `COR_CELL` 0.30 (capture falls fast above 0.40, SIM handoff), the sim's noise and plant
  values, the drift -1% per 20 shots, the grid pass marks (90% and 80%), `BudgetHarness.SHOT_RANGE_M`.
- [est] the energy band widened to 0.69 to 0.72 and the release cross-check to 2.5 mm (CORE deviations).

## 7. Open user decisions

M4 ran on the defaults of M4-PLAN 10; none changed. Two new ones:

1. **The shot envelope on the real field** (5.1): accept short shots from our up CELL (about 1.0 to 1.5 m), or plan
   the auto and TeleOp shot spots around steep side shots, once a real HIVE is measured.
2. **Trim rate** (5.1): keep `TRIM_RATE_V_REL` at 0.005 per 10 shots and refit when the alert shows, or raise it.

## 8. For the main session

- **Deleted (staged with `git rm`):** `QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/shot/`
  `AimSolver.java`, `FireControl.java`, `ShotSelector.java`, `ShotTable.java`, and
  `QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/shot/` `FireControlTest.java`, `ShotTableTest.java`.
- **New in phase B:** `shot/ShotStep.java`, `shot/ShotSurfaceSource.java`; tests `shot/RobotShotWiringTest.java`,
  `replay/ReplaySurfaceSwapTest.java`, `sim/SimShotSurfaces.java`, `sim/shot/SolverPolicy.java`.
- **Re-recorded:** `src/test/resources/replay/g00-m1-square.wpilog` and `.json`.
- **Commit groups** as M4-PLAN 13; the emit hash-only generated files go with `data/field.json` in group 1.

## 9. Review fixes

Two reviews of M4 (`review-spec.md`, `review-rules.md`) found 1 blocker (the same in both), 13 major and 19 minor
problems. All of them are fixed except the items in 9.4. Paths: `M/` = `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`,
`T/` = the matching test folder.

### 9.1 Gate results after the fixes

| Gate | Result |
|---|---|
| `:TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17) | **1,237 tests, 0 failures, 9 skipped** (the same 9 as at integration). The replay golden did not need re-recording |
| `emit.py --check`, `pin.py --check` | 9 generated files match; the Kinetic copy matches its pin |
| `check_public.py` | Clean, except the one known pinned-Kinetic warning |
| `tools/guards`, `tools/fieldlab`, `tools/qbdata` tests | 41 OK; 16 OK (3 skipped); 81 of 82 (the known live-CAD `SnapshotTest`) |
| `docs/design/`, `com/kinetic` | Unchanged |
| PR shot set | Still grid: 72 attempts, 70 fired, 70 made (97%; the gate is now 90% of attempts and 90% of fired). Moving grid: 48 attempts, 45 fired, 45 made (94%; gate 80% of attempts and of fired), turning cases included. V2: 118 of 120 fired, pooled predicted 0.887, observed 1.000. V3: 72 of 72 |
| Nightly shot set (run once; measured, not passed) | Still grid 359 of 400 made (89.8%, just under 90%). **Moving grid 251 of 400 made (62.8%), fails.** V2 fails as in 5.2 (0.8 to 0.9 bin predicts 0.859, sees 0.934). V3 399 of 400. Mismatch: solver 386 of 397 fired made, oracle 400 of 400. See 9.3 |

### 9.2 What was fixed

**Blocker**
- **B1, the public guard.** Section 3's lob accuracy maximum matched a field-CAD figure; it now reads "under 2 mm".
  Sections 1, 3, and 4 are corrected as the reviews asked.

**Major (spec review M1 to M8, rules review M1 to M5)**
- **The HIVE target follows the tuning view** (spec M1, rules M1). `ShotStep` calls `hives.setShotParams(params)`
  before `hives.target` every loop, and `Robot` binds them at construction. `HiveModel`'s defaults fallback is for
  tests only. Test: `RobotShotWiringTest.theTargetFollowsTheTuningView` (a Kinetic edit of `AIM_BIAS_LONG_M` in INIT
  moves the aim along -n on the next loop).
- **A still robot no longer nudges on tracking error** (spec M2). Run B stands in for run A only when the robot is in
  the lead dead zone and settled: turret and hood rates small, turret within 0.1 deg, hood within 0.2 deg, and the
  wheel within 0.5% of their commands, with valid turret, hood, and wheel readings. Tests:
  `ShotCheckSplitTest.stillRobotLowWheelLeavesTheNudgeAlone` (a 6% wheel dip each loop, which before the fix drove the
  nudge to its clamp) and `stillRobotTurretOffItsCommandIsNotNudged`. Both fail on the old code.
- **Run B flies the observer's predicted wheel speed** (spec M3; rules m1). `ShotStep` sets
  `wheelAtReleaseRadPerS = observer.predictAtRelease(volts, tau + age)`, tau from the solver for the head piece (the
  larger of the two when the head is UNKNOWN). The observer is now timed by `io.shooter.sampleNs` and updates only on a
  new sample, so a stale read ages and `WHEEL_NOT_AT_SPEED/STALE` can trip. Test:
  `RobotShotWiringTest.runBFliesTheObserversPredictedWheelSpeedAndAStaleReadAges`.
- **One NECTAR launch angle** (spec M4). The solver (the hood bounds, `fill`, run A, and run B) uses
  `ReleaseGeometry.elevationRad(piece, hood) + dAlpha` and `hoodForElevation`, as the truth sim and `ShotFit` do. The
  `QbTuning` DALPHA comment says dAlpha is against the CAD-table elevation. Test:
  `MovingShotSolverTest.theLaunchAngleIsTheTableElevationPlusDAlpha`.
- **The sim gates can fail** (spec M5, rules M4). The still grid asserts 90% of attempts made and 90% of fired made;
  the moving grid 80% of each. V3 asserts at least 80% of attempts fired and 80% of fired made. V2 keeps the per-bin
  check (bins with 200 shots or more, nightly) and adds a pooled check for the PR set: at least 80% fired, and the pooled
  observed make at least the pooled prediction less 0.05. The moving scenarios run at 90% of the SOTM caps (speed,
  radial speed for the along-line cases, and yaw rate), so they can fire; before, every along-line and turning case sat
  on or past a cap.
- **Turning shots can pass both turret checks** (spec M6). `FireGate` compares the turret pushed to release by the
  solver's feedforward rate, `turret + psiDotFF tau`, with the release-time command. **M5's `AimMachine` must command
  `psiC - psiDotFF tau`** (the led track); the sim policy does. The measured rate was tried first and refused more
  turning shots nightly. Test: `FireGateTest.aTurningTurretOnItsLedTrackIsOnTarget` (on the led track: on target; on
  the release-time command now: refused; a NaN release time: refused).
- **The lob takes only our own NECTAR** (spec M7). `ShotRules` returns `RULE_LOCK/SUB_LOB_PIECE` (new sub-reason 22)
  for a FLOWER target unless the head is `OWN_NECTAR`, and `FireGate` refuses the same in every mode, so an override
  cannot clear it. Tests: `ShotRulesTest.theLobTakesOnlyOurOwnNectar`,
  `FireGateTest.theLobRefusesEveryHeadButOurOwnNectar`.
- **`RobotShotWiringTest` tests its row** (spec M8, rules m5). No conditional assertions. Each untrusted cause (the
  localizer's trust, heading SUSPECT, the HEADING_DISAGREE hold, Pinpoint lost, trust LOST) is checked with a fresh fix
  and the committed surfaces, asserting `NO_RECENT_FIX/POSE_UNTRUSTED`, against a trusted control. The goal CELL is
  checked on the localizer (`TagUpdate.goalHive()`, `goalCell()`, new getters). The camera-aim half is still open (9.4).
- **No surface rebuild on the robot's loop thread** (rules M2). `Robot` makes an inline worker only when the hooks ask
  (`RobotHooks.withInlineRebuild`, the sim's `MatchRunner`) or for replay. Otherwise there is no worker until M5 starts
  the threaded one: a stale surface raises the "not applied" WARNING and scoring stays on the committed surface. Test:
  `ShotSurfaceRebuildTest.noWorkerWarnsAndNeverRebuildsOnTheLoopThread`.
- **The worker never runs two threads on one job** (rules M3). `ComputeWorker` has a run generation: `stop` ends the
  current run even when its join times out, and the next `start`'s thread first joins the old one. `stop(waitMs)`
  returns false on a timeout and counts it; `Robot.stop()` raises the `SHOT_WORKER_STOP_SLOW` alert. `runOne` catches
  `Throwable`. Tests: `ComputeWorkerTest.aStopThatTimesOutThenAStartNeverRunsTwoThreadsOnOneJob` and
  `aChunkThatThrowsAnErrorEndsItsJobAndTheThreadLives`.
- **`hive.cellOpeningSide` has a manual derivation** (rules M5). The default is now 209.0 mm: the 9.6 peak (14 in) less
  the roof's rise over half the 9.6 width (10 in x tan 30 deg), assuming a 30 deg roof. It is still [MEASURE], and
  `docs/FIELD-MEASURE.md` says to measure it first. The third-party source is gone. `CellContactTest` builds its CELL
  and FLOWER from `FieldConfig` (rules m8).

**Minor**
- Spec m1: the HIVE tilt code is logged from ASSUMED, the same level at which the target arms.
- Spec m2: the velocity is not valid when the Pinpoint is lost.
- Spec m3: the turret bearing (best effort, and the solved one) is unwrapped near the current turret angle.
- Spec m4: `ReleaseGeometry` adds `Turret.AXIS_Y_M`, like the solver.
- Spec m5: three alerts are raised: "Rebuild the shot surface" (a nudge at its clamp), "Camera and pose disagree on the
  aim", and "Refit the shot model".
- Spec m7: `ShotRules` notes that the G403 and G404 margins count from the robot's START [VERIFY] (M5 takes the field
  clock if it can).
- Spec m8: `ShotRules.ownCell` checks only the HIVE (the second clause was always true).
- Rules m2: a rebuild job that throws raises `SHOT_SURFACE_REBUILD_FAILED` with the error, is dropped, and is not
  posted again until the live values change.
- Rules m3: `Vision.REQUIRE_FIX_TO_FIRE` and `FIX_WINDOW_SEC` are removed (no reader since `FireControl` went;
  `Shot.FIX_MAX_AGE_S` is the one fix window).
- Rules m4: `WheelSpeedObserver` has its `KINETIC-GAP G32` removal line.
- Rules m7: `SurfaceGrid.lob()` has its [VERIFY SHOVEL-v2] mark.
- Rules m10: the stale comments are fixed (`ShotSimGridTest`, `ShotStep`, `ShotSurfaceRebuild`).
- The sim policy: NO_SOLUTION refusals name the solver's reason in the reports, and the stand-in refit waits for 10
  shots of a piece between refits. Without the wait, a second bin over half its bound refit on every shot, and the
  compounded etas pushed every NECTAR shot out of the surface.

### 9.3 Nightly results and what they show

The PR set passes every gate. The nightly set does not, and it is reported as measured:
- **Moving grid, 251 of 400 made.** Most misses are NECTAR (93 of 112), LOW or HIGH by about 0.2 m. They cluster in
  shots 200 to 300 of the run (17 of 87 fired made there; 93 of 95 in the first 100). Not yet traced. The likely
  suspects are the drawn world's drift against the stand-in refit, or the aperture check on moving shots. M5 should
  trace it before the moving grid joins a nightly job.
- **The result depends on `hive.cellOpeningSide`.** The same nightly moving grid made 314 of 400 with the old
  third-party default and 251 with the new one, though the new opening is larger. So the numbers move a lot with the
  CELL geometry and the refit, and they are not a prediction for the real field. Measure the CELL first.
- **Still grid, 359 of 400 (89.8%).** Its misses are also NECTAR in the same window.
- **V2** is conservative, as in 5.2.

### 9.4 What remains

- **Camera-relative aim on the robot:** localization still has to fill `camAim*`, `camAgeS`, `camCaptureS`, and
  `cellTagsVisible` (5.3). Until it does, the camera half of the G23 row is not tested on the robot path.
- **The nightly moving-grid collapse** (9.3), and **no `nightly.yml`** yet. A nightly job would be red on V2 and the
  moving grid today, and adding CI needs the user's OK.
- **Rules m6, zero-alloc coverage:** `ZeroAllocTest` still passes on its best window and covers TeleOp only. AUTO and
  a practice edit while RUNNING are not covered.
- **Spec m6, CPU budget:** no `busy-shot-unknown-cold` scenario yet (the UNKNOWN cold start runs both pieces).
- **Spec m9 and rules m9, the sim's refit:** the stand-in refit learns from exact truth crossings. The no-refit grid
  numbers are not reported yet.
- **The observer as a Kinetic topic** (rules m4): publish it when the Kinetic flywheel observer (G32) ships.
- **The lob piece is a gate rule only.** The solver still flies a lob for any head as NECTAR; the gate and the rules
  refuse to fire it.
- **[VERIFY] the settled bands** (0.1 deg turret, 0.2 deg hood, 0.5% wheel) and the 30 deg roof behind
  `hive.cellOpeningSide`.
