# M4 review: correctness against the design

Status: REVIEW, 2026-12-14. Scope: the uncommitted M4 (Shot) work in the main working tree (everything is staged; no
unstaged changes), read against `docs/design/` (SHOT-PHYSICS.md 5 to 13, TEST-PLAN.md 6.10, ARCHITECTURE.md 9),
`docs/m4/M4-PLAN.md` (the done-when list), `docs/m4/M4-REPORT.md`, and the user's decisions. Lens: every done-when
test exists, means something, and passes; behavior matches the spec; logic, unit, frame, and sign errors; races;
missing failure handling. No code was changed.

Paths below are relative to `QueenBee/TeamCode/src/`: `M/` = `main/java/org/firstinspires/ftc/teamcode/`,
`T/` = `test/java/org/firstinspires/ftc/teamcode/`.

## Gates re-run

| Gate | Result |
|---|---|
| `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17) | BUILD SUCCESSFUL; 1,226 tests, 0 failures, 0 errors, 9 skipped (matches the report) |
| `python tools/qbdata/emit.py --check` | 9 generated files match |
| `python tools/kinetic/pin.py --check` | matches (tree, log header, FieldLab copy) |
| `docs/design/`, `com/kinetic` | unchanged |
| `python tools/guards/check_public.py` | **exit 1: one finding besides the pinned-Kinetic warning** (B1) |

## Summary

| # | Severity | Problem |
|---|---|---|
| B1 | blocker | The public guard is red: a number in `M4-REPORT.md` matches the local field-CAD inventory |
| M1 | major | `HiveModel` never gets the live `ShotParams` on the robot: the target's aim bias and limits are frozen at the defaults |
| M2 | major | On a still robot, run B (tracking error) drives the persistent nudge whenever the turret and hood are not moving, on target or not |
| M3 | major | The robot's run B uses the wheel speed now, not `predictAtRelease`; only the sim rig fills the predicted value |
| M4 | major | NECTAR launch angle: the robot uses hood + dAlpha, the CAD table (and the truth sim and `ShotFit`) use the table elevation + dAlpha, which is about 0.7 deg lower |
| M5 | major | The moving-grid, V2, and V3 sim gates were weakened until they cannot fail; the moving grid fired 17 of 48 and none of the 12 turning cases |
| M6 | major | The gate's turret term (now vs the release-time command) and run B (pushed forward by rate x tau) cannot both pass on a turning shot |
| M7 | major | The lob has no piece rule: POLLEN, opponent NECTAR, or an untyped head can be permitted into a FLOWER |
| M8 | major | `RobotShotWiringTest` does not test what its done-when row says (a vacuous conditional, a refusal that passes for the wrong reason, no camera-aim case) |
| m1 to m9 | minor | See the minor section |

---

## Blocker

### B1. The public guard fails on the M4 report

**Evidence.** `python tools/guards/check_public.py` exits 1 with one finding besides the known pinned-Kinetic warning:
`docs/m4/M4-REPORT.md:85`, the lob surface-accuracy maximum in the done-when table, matches the local field-CAD
inventory (the guard's 3-digit rounding rule). `M4-REPORT.md` section 1 says the guard is clean. The value is the
staged one (`git show :docs/m4/M4-REPORT.md`, line 85), so the commit as staged fails the closing gate of M4-PLAN.md
1.3 and the task's own rule ("must stay clean, only the pinned-Kinetic warning").

**Fix.** Reword the number (for example "under 2 mm lob"), re-run the guard until only the Kinetic warning is left,
and correct section 1 of the report.

---

## Major

### M1. `HiveModel` reads `ShotParams.defaults()` on the robot (the target ignores live tuning)

**Evidence.** `M/game/HiveModel.java:334-338` falls back to `ShotParams.defaults()` when `setShotParams` was never
called, and `target()` takes the aim bias and every target limit from it (`:262` aim bias along -n, `:281-285`
approach limit, descent window, entry angle, arrival speed; `tagToAim` `:307`). Nothing in the main tree calls
`setShotParams`: the only callers are tests (`T/shot/RobotShotWiringTest.java:133`, `T/shot/CameraRelativeAimTest.java:59`,
`T/shot/MovingShotSolverTest.java:48`, `T/sim/shot/SolverPolicy.java:80`, `T/game/HiveModelTest.java:213`).
`ShotStep.update` passes the localizer's `HiveModel` straight to `hives.target(...)` (`M/shot/ShotStep.java:284`)
without binding its own `params`. `HiveModel`'s class comment says the values are "filled by `ShotStep` each loop".

**Failure.** On the robot (and in the match sim and replay through `Robot`), changing `AIM_BIAS_LONG_M`,
`APPROACH_LIMIT_DEG`, `DESCENT_MIN_DEG`, `DESCENT_MAX_DEG`, `BETA_MIN_DEG`, or `ARRIVE_MAX_MPS` from Kinetic has no
effect on the target the solver aims at, while the solver, gate, and uncertainty (which read the filled `params`) do
see the change. SHOT-PHYSICS.md 7.1 and 7.3 make `AIM_BIAS_LONG_M` and the descent window the HIVE-side tuning knobs
("TUNE on a real HIVE"); the team would tune them and see nothing. It also bypasses G14 (tunables through
`TuningView`): the target reads `QbTuning` statics through `defaults()`, which `TunableReadsTest` does not catch. Every
test that covers the target binds the params by hand, so the gap is invisible.

**Fix.** In `ShotStep.update` (before `hives.target`, `ShotStep.java:284`) call `hives.setShotParams(params)` (one
reference write per loop; or once per `HiveModel` identity). Add a `RobotShotWiringTest` case that changes
`Shot.AIM_BIAS_LONG_M` through the tuning channel in INIT and checks that `shotStep().inputs().target.aim` moves along
-n by the change.

### M2. The still-robot path feeds tracking error into the persistent nudge

**Evidence.** `M/shot/MovingShotSolver.java:916-933`: `still` is `leadDeadZone` plus turret and hood **rates** under
0.01 rad/s. When `still`, run A is skipped and `updateNudge(in, s, checkB, true)` moves the nudge from **run B**, which
flies the measured turret, hood, and wheel (`:1018-1022`). Nothing checks that those mechanisms are at their commands.
SHOT-PHYSICS.md 9.6: run A may be skipped only when "the two runs fly the same state (apart from the nudge)", and
"Feeding tracking error back into the command ... is never done." `ShotCheckSplitTest` only covers the moving rig
(`T/shot/ShotCheckSplitTest.java:18-19`), so the still branch is untested for tracking error.

**Failure.** A still robot firing a typed volley: after each ball the wheel dips (the spec's own test case: 6% low and
recovering). Run B sees a short ball, `targetV` jumps by several percent, and `nudgeV` climbs at the rate limit
(0.1% per loop) toward its +1.5% clamp, so the **command** wheel speed changes in response to tracking error; when the
wheel catches up the nudge unwinds again. The same happens with a turret that is stopped but not yet on target, or a
hood whose feedback is missing or stale (run B clamps a missing hood to the low stop, `:1019-1020`). In M4 the robot's
head is always UNKNOWN (no M5 sources), which skips this branch, so the bug arrives with M5's typed balls; the sim's
`SolverPolicy` (typed balls) already runs it.

**Fix.** Treat the robot as settled only when, besides the rates, `|turretRad - psiCmd| <= turretOnEnterRad`,
`hoodFeedbackValid` and `|hoodRad - hoodCmd| <= hoodOnRad`, and `wheelValid` with the observer within
`wheelAtSpeedRel` of the command; otherwise fly run A. Add a still variant of
`ShotCheckSplitTest.lowWheelLeavesTheCommandUnchanged` and a still turret-offset case.

### M3. The robot's run B does not use `WheelSpeedObserver.predictAtRelease`

**Evidence.** `M/shot/ShotStep.java:401` sets `in.wheelAtReleaseRadPerS = observer.radPerS()` (the speed now).
`WheelSpeedObserver.predictAtRelease` (`M/shot/WheelSpeedObserver.java:201`) has no caller in the main tree. Run B uses
`wheelAtReleaseRadPerS` as the release speed (`M/shot/MovingShotSolver.java:1021`). SHOT-PHYSICS.md 9.6:
`V_m_rel = WheelSpeedObserver.predictAtRelease(tau) * r1`; M4-PLAN.md 1.1 lists `predictAtRelease` under
`WheelSpeedObserverTest` and ShotCheckSplitTest (2) requires "run B's predicted wheel speed at release within 0.5% of
the sim's true speed at release". The sim rig fills a projected value itself (`T/sim/shot/ShotRig.java:445`) and the
split test sets the field by hand, so neither sees the robot's path. Not listed in the report's deviations.

**Failure.** Wheel recovering after a ball (rising): run B predicts a short ball, P(make) is too low, the volley stalls
(`MISS_TOO_BIG`). Wheel coasting down (power cut, battery sag): run B is optimistic.

**Fix.** In `ShotStep` compute the same tau the solver uses (expose `MovingShotSolver.tau(in, piece)` or compute
`readToWriteS + cmdToRelease + half a PWM frame` for the head piece, the longer one when UNKNOWN) and set
`in.wheelAtReleaseRadPerS = observer.predictAtRelease(wheelVolts, tau)`. Add a `RobotShotWiringTest` case with a
wheel spinning up under constant volts.

### M4. NECTAR launch elevation: hood angle vs the CAD table's geometric elevation

**Evidence.** The robot treats the launch elevation as `hood + dAlpha`: `M/shot/MovingShotSolver.java:882`
(`hood = alpha_s - dAlpha`), `:1009` (run A `alpha = hood + dAlpha`), `:1033` (run B), and the hood feasibility
`:575-576`. The CAD table `QbConfig.ShotGeometry` carries a separate geometric elevation per piece and hood row
(`ReleaseGeometry.elevationRad`): for NECTAR it is about 0.7 deg **below** the hood angle on every row (POLLEN about
0.01 deg). `ReleaseGeometry.elevationRad` and `hoodForElevation` have no caller in the main tree. The truth sim launches
at `elevationRad(hood) + dAlpha` (`T/sim/shot/TruthLaunch.java:207`, with the comment "NECTAR leaves about 0.7 deg
under the hood angle"), and `ShotFit` fits dAlpha against the table elevation (`T/shotfit/ShotFit.java:494`).

**Failure.** Two definitions of `DALPHA_NECTAR_DEG`: a dAlpha that `ShotFit` writes (relative to the table) is applied
by the robot relative to the hood, so every NECTAR shot carries a constant elevation error of about 0.7 deg
(`dzdthM` x 0.7 deg at the CELL plane; small near the minimum-speed elevation, several cm on steep or flat shots). In
the sim the truth already launches NECTAR lower than the robot predicts; the trims and the stand-in refit hide part of
it (NECTAR 1.25 to 1.75 m is the weakest row of the still grid).

**Fix.** Use the table in the solver and both runs: launch elevation `= ReleaseGeometry.elevationRad(piece, hood) +
dAlpha`, hood command `= hoodForElevation(piece, alpha_s - dAlpha)`, hood feasibility on the table elevations of the
soft limits. Keep `DALPHA_*` defined as "launch angle minus the table elevation" (update the `@KineticTunable`
text). Add a test: with no noise and the same coefficients, run B's crossing equals `TruthLaunch` plus `TruthFlight`
for NECTAR within 1 mm.

### M5. The moving-grid, V2, and V3 gates cannot fail

**Evidence.**
- TEST-PLAN.md 6.10 and M4-PLAN.md 1.2: "Moving shots at the starting caps 0.5 m/s and 60 deg/s: **80% or more
  score**". `T/sim/shot/ShotSimGridTest.java:49-50` asserts only `fired() > 0` and make rate **of fired** >= 0.80.
  The PR run (`build/reports/shot-sim/shots-moving-grid.md`) fired 17 of 48 (35%): every one of the 12 turning cases
  was refused (6 `TURNING_TOO_FAST`, 3 `TURRET_OFF_TARGET`, 3 `MISS_TOO_BIG`), and 9 translating cases were refused
  `TOO_FAST`. The scenario runs exactly at the caps (`T/sim/shot/ShotScenarios.java:43-44`): 60 deg/s equals
  `SOTM_MAX_YAW_DEG_PER_S`, so sensor noise refuses about half; the along-the-line cases (`:104-106`) move 0.5 m/s
  radially against `SOTM_MAX_RADIAL_MPS` 0.30, so they can never fire.
- V2 (`T/sim/shot/ShotSimValidationTest.java:174-178`) asserts only bins with 200 or more shots; the PR set has 60
  shots, so it asserts nothing, and the nightly set fails (report 5.2).
- V3 (`:200`) passes when nothing fires (`mc.fired() == 0 || ...`).
- `M4-REPORT.md` section 3 lists all three as "pass".

**Failure.** The milestone's shoot-on-the-move acceptance is not met (35% fired, 0% of turning shots), but CI is
green; a solver that refuses every moving shot, or every V3 shot, passes.

**Fix.** Moving grid: run the cases inside the caps (for example 0.9 x each cap, radial motion at or under the radial
cap) and assert the plan's "80% or more score" over attempts, or a fired-share floor plus make-of-fired. V2: in the PR
set, pool bins or assert the mean calibration error with a looser band; mark V2 as failing in the report until the
nightly passes. V3: require a minimum fired share. Report: move these rows from "pass" to section 5.

### M6. Turret on-target: the gate and run B use different release-time conventions

**Evidence.** The solver's turret command is the angle needed **at release** (pose predicted over tau,
`M/shot/MovingShotSolver.java:452, 883`). Run B pushes the measured turret forward to release
(`turretRad + turretRateRadPerS * tau`, `:1018`), as SHOT-PHYSICS.md 9.6 says. The gate compares the measured turret
**now** with that release-time command (`M/shot/FireGate.java:318-322`, 1.0 deg to enter). SHOT-PHYSICS.md 9.6 itself
pushes a verified turret forward by the logged rate before comparing ("A fixed 0.3 deg window would refuse every shot
on the move").

**Failure.** On a turning shot the turret moves at roughly the chassis yaw rate. A turret that sits on the command now
keeps turning and is rate x tau past it at release (run B: lateral miss, `MISS_TOO_BIG`); a turret that leads so it
arrives on the command at release is rate x tau off now (`TURRET_OFF_TARGET`). With tau about 0.13 to 0.15 s, any turn
faster than about 7 deg/s fails one or the other. The sim shows it: none of the 12 turning cases fired (M5).

**Fix.** In `FireGate` compare the turret pushed to release, `|turretRad + turretRateRadPerS * tau - s.turretRad|`,
with the enter and stay band (the solver's tau is in `MovingShotSolver.tauS`; pass it through the gate context).
Write down in `docs/m4/` that `AimMachine` (M5) must command `psiC - psiDotFF * tau` with `psiDotFF` as the
feedforward. Add a `FireGateTest` case with a turning turret on its led track, and re-run the moving grid.

### M7. The lob has no piece rule

**Evidence.** `M/shot/MovingShotSolver.java:405-406, 414`: with a FLOWER target the slot is always `SLOT_LOB` and the
piece index NECTAR, whatever the head is, and an UNKNOWN head is not treated as unknown (`unknown = ... && !lob`). The
gate has no piece check for the lob (`M/shot/FireGate.java:140`, and the UNKNOWN branch `:226-233` permits when
P(make) passes). `ShotRules.check` checks only G410 for the lob. SHOT-PHYSICS.md 7.5 needs "the FIFO head own-alliance
NECTAR"; ARCHITECTURE.md 9.5: "only the seated NECTAR lob"; the user's FLOWER decisions keep the opponent-NECTAR gate.

**Failure.** Once M5 or M7 arm a FLOWER target, a POLLEN, an opponent NECTAR, or an untyped ball can get a permit
for a lob (flown as NECTAR). The gate is the fail-closed layer; it should refuse this on its own.

**Fix.** In `ShotRules.check` (or `FireGate.hardGates`) refuse a `KIND_FLOWER_TOP` target unless
`in.piece == OWN_NECTAR` (`RULE_LOCK` with a new sub-reason, or `NO_BALL_STAGED` / `TYPE_UNKNOWN` for UNKNOWN); in the
solver return `NO_SOLUTION` for a lob with a non-NECTAR head. Add `ShotRulesTest` and `FireGateTest` cases for POLLEN,
opponent NECTAR, and UNKNOWN.

### M8. `RobotShotWiringTest` does not test its done-when row

M4-PLAN.md 1.1: "`poseTrusted` false (heading SUSPECT, `HEADING_DISAGREE` hold, Pinpoint lost) refuses the field-frame
aim and allows only camera-relative aim; `loc.setGoalCell` follows the armed target".

**Evidence.**
- `noTargetWithoutTheHiveStateAndNoGoalCell` (`T/shot/RobotShotWiringTest.java:113`) wraps every assertion in
  `if (!confident(...))`: when the HIVE is confirmed the test asserts nothing. `confident()` means CONFIRMED, while
  `HiveModel.target` is valid at ASSUMED (`M/game/HiveModel.java:239`), so the guard does not even match the code
  path.
- `anUntrustedPoseRefusesFieldAim` (`:138-154`) asserts `NO_RECENT_FIX`, but the pose there has no fix at all
  (`fixAgeS` infinite), so the gate refuses `NO_RECENT_FIX` / `MISSING` trusted or not. It never checks the
  `POSE_UNTRUSTED` sub-reason, has no control case (trusted, fresh fix, not refused for `NO_RECENT_FIX`), and the
  heading-suspect, hold, and Pinpoint-lost cases check only the input flag, not the gate.
- "Allows only camera-relative aim" has no test; `ShotStep` never fills `camAim*` / `cellTagsVisible` (report 5.3),
  so on the robot an untrusted pose always refuses (fail-closed, acceptable for M4, but the row is not "pass").
- The goal-cell test checks `ShotStep`'s getters, not the localizer (`QbLocalizer.tagUpdate()`'s goal).

**Fix.** Remove the conditional (assume the state explicitly); assert `fire.subOf(FireReason.NO_RECENT_FIX) ==
FireReasons.SUB_POSE_UNTRUSTED` with a fresh fix and each untrusted cause, plus the trusted control; assert the localizer's goal;
mark the camera-relative half of the row as open in the report until localization fills the fields.

---

## Minor

**m1. Logged HIVE tilt code vs the armed target.** `M/shot/ShotStep.java:409` logs `hiveTiltCode` only when the state
is CONFIRMED, while the target is armed at ASSUMED (`HiveModel.java:239`), so a loop can carry a target with tilt code
-1. Fix: log the state whenever its confidence is above UNKNOWN (and log the confidence).

**m2. Velocity valid with a lost Pinpoint.** `M/shot/ShotStep.java:359` sets `velocityValid = poseValid`; a lost
Pinpoint or a refused odometry read leaves a frozen velocity marked valid (read by `TOO_FAST`, the release prediction,
and later camera-relative aim, which relies on "Pinpoint velocity stays good"). Fix: `poseValid && !pinpointLost &&`
this loop's odometry accepted.

**m3. Best-effort turret not unwrapped.** `M/shot/MovingShotSolver.java:522` and `:1286` wrap the bearing to
[-pi, pi] and clamp it, with no `unwrapNear` to the current turret: a turret near +185 deg is told to go to about
-175 deg (a full unwind) on an infeasible loop (9.7 says "aim keeps tracking"). Fix: `unwrapNear(bearing,
turretRad)`, then clamp.

**m4. Turret axis y ignored in the release point.** `M/shot/ReleaseGeometry.java:126` adds only `AXIS_X_M`; the solver
(`MovingShotSolver.java:642-643, 1027-1028`) and `CameraRelativeAim` use `AXIS_Y_M` too. Zero today, wrong if the CAD
moves the turret off the centerline. Fix: add `AXIS_Y_M` to `pointInRobot`.

**m5. Alerts the spec names are missing.** The nudge at its clamp ("Rebuild the shot surface", 9.6), the cross-check
disagreement ("logged and alerted", 11.3), and the trim refit ("Refit the shot model", 15; `ShotTrim.refitNeeded` is a
field only) raise no `Alerts` condition. Fix: register them in `ShotStep` and set them each loop.

**m6. The UNKNOWN-cold worst case is not timed.** M4-PLAN.md 1.1 names `busy-shot-unknown-cold`; `BudgetHarness`
has `shotStill` and `shotMoving` only (`T/budget/BudgetHarness.java:49`). `ShotOpCountTest` checks its counts but no
CPU row times it. Fix: add the scenario (UNKNOWN head, forced cold start every loop) to `CpuBudgetTest`.

**m7. The rule margins trust the robot's own start.** `M/shot/ShotStep.java:449-463` counts time left from the first
RUNNING loop. If START lags the field clock, time left reads high by the lag: G410 errs safe, but the G404 end margin
and the G403 AUTO margin (`M/shot/ShotRules.java:33-35`) fire late, the unsafe side. Fix: mark the margins [VERIFY]
against measured START lag, or size them to cover it.

**m8. `ShotRules.ownCell` second clause is a tautology.** `M/shot/ShotRules.java:86` compares the id with itself
rebuilt from the same parts; G417 is enforced only because `HiveModel` hands out our up CELL. Fix: drop the clause and
check the up CELL against `HiveModel`, or document that the check is the HIVE only.

**m9. The sim's stand-in refit uses exact crossings.** `T/sim/shot/SolverPolicy.java` (`onResult`, `refit`) learns from
the rig's exact crossing and rescales every eta term when a trim trips, so the grid and V3 measure the policy's refit
as much as the solver (disclosed in report section 4). The grid results overstate what the robot does before the C2
and C3 data. Fix: add measurement noise to the seen offset (video or board error) and report the grids with and
without the refit.

## Report corrections (`M4-REPORT.md`)

- Section 1: the public guard is not clean (B1).
- Section 3: the moving grid, V2, and V3 rows are not passes of the planned gates (M5); `RobotShotWiringTest` covers
  only part of its row (M8).
- Section 4: add the deviations of M3 (run B without `predictAtRelease`) and M4 (the elevation definition).
