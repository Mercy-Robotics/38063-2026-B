# M3 SIM package: handoffs

BASE: `5e609d1ab4b8bf63262f8ecdda6c6ba389e08a8a` (a `git stash create` of main at 343be98 with the staged M2 work and
`docs/m3/M3-PLAN.md`). CORE phase A was still running in its own worktree and not staged when SIM started, so SIM
builds on this base and reaches CORE's phase-A additions by name (`SimWorld.LateField`, `LocTruth.Probe`,
`LocTruth.wired()`, `MatchRunner.EST_MODE`): each does nothing on a tree without them and works unchanged after the
merge. INTEGRATE: `git diff --cached --binary 5e609d1ab4b8bf63262f8ecdda6c6ba389e08a8a` in `.worktrees/m3-sim`. CORE
owns `docs/m3/handoffs-sim.md`; the lines below are for it to apply in phase B.

Gate on this base: `assembleDebug` and `testDebugUnitTest` green with JDK 17, 750 tests, 31 skipped (the 30 gated
scenario tests plus the existing one), 0 failures; the M1 and M2 goldens unchanged (every new plant behavior is off by
default and draws no new random numbers from the M1 streams); `SimTruthIsolationTest` and `ZeroAllocTest` pass;
`tools/guards/check_public.py` clean except the pinned-Kinetic warning.

## Changes needed in other packages' files

- `RobotState` needs a public `loc` field (the `PoseState`) because `LocTruth.Probe` reads the fused pose, covariance, fix ages, trust, `lastReject`, `driveHold`, and `holdReason` from `RobotState.loc` by name (it falls back to the M1 mirror fields `xM`, `yM`, `headingRad` when absent); if phase B names it differently, change `Probe.read`.
- `localization/PoseState` needs `public double lastUpdateD2` (NaN when no update this loop), `public int lastUpdateDof`, and `public String lastUpdateKind` (or an enum; the probe uses `String.valueOf`) because NIS per source (LOCALIZATION.md 18.2 bands, `LocSimTest`, `FusionScenarioTest`) needs each accepted update's innovation; the names are `LocTruth.Probe.NIS_*`.
- `localization/PoseState` needs `public boolean rangeUpdatedThisLoop` and `public boolean foldedThisLoop` because `ModeCompareTest` checks that no APPLY loop lands a range update and a fold together (LOCALIZATION.md 12.3 item 1); the names are `LocTruth.Probe.RANGE_UPDATE` and `FOLD`.
- `sim/TurretPlant` needs `double zeroLossRad` added to the encoder angle before `rawCounts` is computed because the turret-zero-loss fault run (`LocFaultMatrixTest`, LOCALIZATION.md 18.2 fault runs) shifts the encoder zero through `SimWorld.turretZeroLoss`, which throws until the field exists.
- `data/field.json` (and `FieldConfig`, `docs/FIELD-MEASURE.md`) needs `hive.frameDepth` (Competition Manual TU13 9.6, 38.95 in) and `hive.legSize` [MEASURE] (default 2 in) because `FieldBlockers.addFieldElements` uses them as named literals today.
- `data/field.json` needs the HIVE tag-face tilt (a [MEASURE] key, default 0) because `HivePlant.TAG_FACE_TILT_RAD` is a 0 placeholder; swap it for the generated constant (and match `game/HiveModel` if it holds the same value).
- `QueenBee/TeamCode/build.gradle` needs `systemProperty 'qb.simSet', project.findProperty('qb.simSet') ?: 'pr'` on the unit-test task because `LocTruth.nightly()` and `MatchRunner.seeds()` read it (G17); CORE's phase-A plan already lists this.
- `sim/LocSimGate`: the six gated tests call `Assume.assumeTrue(LocTruth.wired())`, which reads `LocSimGate.WIRED` by name, because the class was not on SIM's base; after the merge CORE may write `LocSimGate.WIRED` directly. Flipping `WIRED` is all phase B needs to run them.
- `sim/OdometryIOSim`, `sim/ImuIOSim`, `sim/MatchRunner` (SIM files, optional cleanup in phase B): replace the `SimWorld.LateField` lookups with plain access (`in.resetCount = resetCount;`, `bus.imuFast = out.fastHeading;`, `QbTuning.Loc.EST_MODE = mode;`) because the fields exist after the merge.
- Golden logs: `GoldenRuns.loc()` builds `g01-m3-loc` (L route in AUTO, a red HIVE TIP 1 s after START, a 0.4 m Pinpoint slip at 3 s for the JUMP recovery, the wall-gated second leg, and a stop at the red wall for the contact anchor) but nothing records or checks it; CORE records it after wiring, adds it to the golden and replay-parity tests, and re-records g00 once `OdometryInputs.resetCount` and `ImuOutputs.fastHeading` change the log bytes.
- `ModeCompareTest` covers the sim seeds only; the golden-log half of LOCALIZATION.md 12.3 item 1 (replay each golden in SHADOW and APPLY and compare) needs the replay runner and is CORE's.
- `SimWorld.Options.tags` and `fieldBlockers` default to false so M1 and M2 bytes stay the same; after the phase-B re-record CORE may turn them on by default.

## Design gaps

- The INIT confirm: the races start the handling at `Scenarios.CONFIRM_LOOP`, but nothing robot-side confirms (AutoSelector is M6). If `PoseSeed` needs a confirm input in the sim, wire it in `Scenarios.race` (a scripted gamepad press through `SimParts.gamepads`).
- The 18.2 band "Pedro view step size never over the slew limit" is not scored: it needs the Pedro view pose (the localizer's output to PedroBridge) on `RobotState` or the probe.
- Decision attribution for the confusion matrix is inferred per loop: a tag frame is "accepted" when `fixAgeS` restarted (under one loop plus 60 ms) after a new frame key, else the loop's TAG-kind `lastReject`; a wall face is "accepted" when its `wallFixAgeS` restarted; wall rejects are not attributed to a face. A per-update record in `PoseState` (source, face, decision, d2) would make the matrix exact.
- Race outcomes [est]: R1, R2, R3, R6, R10, and R8 at 1 in 10 must drive; R8 at 1 in 3 and 1 in 2 and R9 must hold; R5 and R7 may drive or hold. The hold-reason lists on `Scenarios.Race` are CORE's `RejectReason` names as of phase A; adjust if phase B holds with others.
- The contact anchor in `g01` relies on the drive plant stopping at the perimeter; check that the anchor rule fires in the sim (10.x) when CORE records the golden.
- Tag truth uses the CAD lens position (`QbConfig.Limelight.LENS_CAD_*`, TEST-PLAN.md 6.3) while robot code uses its own mount value (README decision 8b), so every tag run carries that mount difference on purpose.

## [VERIFY]

- HIVE TIP: swing 0.6 s, settle 1.5 s, wobble 2 deg at 0.5 s period, 0.4 s decay [est].
- TagCamera: 50 fps, latency N(25, 5) ms with 25% as capture, corner noise 0.5 px plus 0.5 px per rad/s of camera turn, edge-on limit 65 deg, range 3.5 m, smallest tag 10 px, frames lost over 180 deg/s of camera turn, 2% frame drops [est until FL-LOC-3 and FL-LOC-4].
- FieldBlockers: HIVE legs 2 in square [MEASURE], partner robot an 18 in box (R102 limit).
- Route geometry: rows 0.75 m short of the red audience tag row, 1.8 m along x centered on the red HIVE, the L's second leg 0.35 m toward the red wall.
- Fusion disturbance sizes from TEST-PLAN.md 6.13; bump pitch 8 deg and 6 deg in the match [est]; slips up to 10 mm each axis [est]; the pod-heading fault 0.5 deg/s for 10 s in seed 7 [est].
- Race settings from TEST-PLAN.md 6.14; R2's nudge 10 deg over 0.2 s; R3's carry 20 deg/s for 0.5 to 2 s; R9's drift 1 to 5 deg/s.
