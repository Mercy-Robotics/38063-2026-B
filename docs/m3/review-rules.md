# M3 review: rules and robustness

Status: REVIEW, 2026-12-14. Adversarial review of M3 (Localization) as staged in the main working tree against `343be98`
(`git diff HEAD`; M2 is staged in the same tree, and only the M3 files are reviewed here), with
[M3-REPORT.md](M3-REPORT.md) as the claim under test. Lens: house style, holds not toggles, loop budget and zero
allocation, thread safety, the Kinetic roadmap rule, the IO seam, the public-ready rules, and test quality. No code was
edited.

## Re-run results

| Check | Result |
|---|---|
| QueenBee `--offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17, default `qb.timing=strict`) | BUILD SUCCESSFUL; **967 tests, 0 failures, 8 skipped** (`QbConfigInvariantsTest.i14`, and the 7 nightly-only auto-spin races), as reported. `LocCpuBudgetTest` p95 27.3 us against the strict 37.5 us limit; `LocZeroAllocTest` 0 bytes in every window. (The first attempt failed on a locked `classes.jar` because another build was running in the same tree; the retry was clean.) |
| `python tools/guards/check_public.py` | clean (1043 files); only the known pinned-Kinetic `KineticProject.java` warning |
| `python tools/kinetic/pin.py --check` | matches (QueenBee and FieldLab copies); nothing under `com/kinetic` changed |
| `python tools/qbdata/emit.py --check` | 9 generated files match `data/` |
| `tools/guards` tests | 41 OK |
| `tools/qbdata` tests | 82 run, 1 failure: `test_extract...test_the_snapshot_read_equals_the_committed_data` (the known live-CAD snapshot failure, not M3's) |
| `tools/fieldlab` tests | 16 OK (3 skipped) |
| `docs/design/` | unchanged |

Severity: **blocker** (must fix before commit), **major** (fix before the first AUTO on the real robot, or before the
next milestone builds on it), **minor** (fix when the file is next touched, or record as a deviation). No blocker was
found: nothing in M3 runs on the robot yet (`opmodes/QbAuto` and `QbTeleOp` are still the M0 shells), so every finding
below is latent until the first OpMode runs `Robot`.

## Major

### M1. SpinWatchdog rule 2 always sees a path turn rate of 0, so any planned turn in place latches the AUTO hold
- Evidence: `drive/DriveStep.java:31` defaults `pathTurnRadPerS()` to 0, and no `DriveStep` overrides it
  (`PedroBridge` overrides only `following()` and `headingErrorRad()`, `drive/PedroBridge.java:326-334`).
  `Robot.java:365-366` passes `d.pathTurnRadPerS()` to `LocalizationStep.update`, which hands it to
  `SpinWatchdog.process` (`localization/LocalizationStep.java:231`). Rule 2 (`localization/SpinWatchdog.java:141-152`)
  then trips whenever the healthy IMU reads over `Loc.SPIN_IMU_DPS` (90) for `Loc.SPIN_IMU_S` (1 s) while the robot
  translates under 0.1 m/s, and a trip is `SPIN_WATCHDOG` plus `latchHold` for the rest of AUTO (`:154-162`). A planned
  turn in place of about 100 deg or more at a normal turn rate (or a Pedro path that turns before it translates) is
  exactly that condition. The plan's own done-when says "no trip on a planned 180 deg pre-turn" (M3-PLAN.md 1.1,
  `SpinWatchdogTest`); the unit test passes only because it feeds the path rate by hand
  (`SpinWatchdogTest.java:96`). Every sim route keeps heading 0 (`sim/SquareRoute.java:74-75`), so nothing in the
  suite drives a real turning path through `PedroBridge` with the watchdog live.
- Fix: implement `PedroBridge.pathTurnRadPerS()` from the follower's current target heading rate (the closest-point
  heading goal's change per second along the path, or the commanded turn from the heading controller), and add a
  `RobotLocWiringTest` (or `AutoSpinSimTest` control) case: an AUTO route with a 180 deg turn-in-place leg at full turn
  must drive to the end with no `SPIN_WATCHDOG`. Until then, set rule 2's path-rate input to "unknown" and skip rule 2
  when it is unknown, rather than treating unknown as 0.

### M2. The sim accuracy bands are printed, not asserted, and there is no regression ratchet at all
- Evidence: `sim/LocSimGate.java` `CALIBRATED = false` and `APPLY_GATE_PASSES = false`; `band(...)` and
  `applyGate(...)` only print when the value is outside. `LocSimTest.java:43-46` (fresh-fix p95, match p95, heading
  p95, NEES, NIS, accepted-but-bad) and `ModeCompareTest` go through them. The report measures the shipped SHADOW pose
  outside 6 of 7 bands (M3-REPORT.md 5.2: match p95 81 mm, heading p95 2.5 deg, NEES 21, 13% accepted-but-bad, 0.2 to
  0.3 m errors in 3 of 6 match seeds), yet counts `LocSim 1/1`, `FusionTruthScore 2/2`, and `ModeCompare 1/1` as
  passes (M3-REPORT.md 3). Because nothing is asserted, a change that doubles the match error, or makes SHADOW and
  APPLY diverge by 5 m, stays green in CI. The pose that Pedro follows is this SHADOW best pose
  (`localization/QbLocalizer.java:696-714`, `RobotState.pedro*`), so this is the bring-up drive path, not only the
  APPLY switch.
- Fix: keep the 18.2 bands behind `CALIBRATED`, but add a committed ratchet now, the `budget/pedro-alloc.json` way
  (for example `test/resources/loc/sim-ratchet.json` with the measured p95s, NEES, NIS, accepted-but-bad, and the
  ModeCompare maximum plus a stated margin): a run above it fails, a run well below prints the lower numbers to write
  in. Report the bands as "measured, not passed" in M3-REPORT.md section 3 rather than as passes.

### M3. Six failing auto-spin races are hidden behind a property that no CI job sets, one of them a missed safety hold
- Evidence: `sim/AutoSpinSimTest.java:34` and `:102` `Assume` the races away unless `-Pqb.simSet=nightly`; the PR set
  is R1, R5, R8 only. `.github/workflows/` contains only `ci.yml` (no nightly job), and `tools/precheck` does not set the
  property. M3-REPORT.md 5.1: R2, R3, R4, R6, R7, R9 fail at 50 seeds; R9 ("seed 6 does not hold, but must") is a slow
  drift the robot drives on, which is the AUTO-SPIN failure the guards exist to stop, and R4 (guard bypassed) no longer
  shows the spin, so the control proves nothing about the guards. As committed, these are reported once and then never
  run again.
- Fix: either add `nightly.yml` (scheduled, `-Pqb.simSet=nightly`) now, or mark each failing race with
  `@Ignore("M3-REPORT 5.1: <reason>, owner, milestone")` so the test report lists it as ignored with its reason instead of
  silently skipped; run R9 in the PR set at a few seeds, since it is a missed hold. Track R2/R3 ("is the hold right?")
  as an open user decision in the report.

## Minor

### m1. A START-wait hold is reported as `GATE_ODOM`
- Evidence: `localization/LocalizationStep.java:235-238`: `hold = sig.hold || waiting || gateHold`, but
  `why = sig.hold ? sig.holdReason : gateHold ? gateReason : RejectReason.GATE_ODOM`. While StartAssert waits (START
  pressed during a zero, up to `START_ASSERT_MAX_S`) with the gate passing, `PoseState.holdReason`, the INIT/driver line
  (`LocalizationStep.java:369-371`, "HOLD GATE_ODOM"), and the log all name odometry, so the pit crew chases the
  Pinpoint. `InitStatusTest.java:41` accepts any "HOLD " text, so it cannot catch this.
- Fix: add a `START_WAITING` (Kind.HOLD) reason, or use `START_POSE_NOT_SEEN`'s family, for the `waiting` branch; make
  `InitStatusTest` assert the exact reason for a START wait and for a gate fail.

### m2. A hold during a path freezes the leg instead of ending it, contrary to the report
- Evidence: M3-REPORT.md 2: "PedroBridge stops an active path". The code (`drive/PedroBridge.java:204-210`) keeps
  `active` true, does not call `follower.stop()` or `leg.abort()`, and only zeroes the drivetrain. Every mid-path hold is
  latched for the rest of AUTO (`ODOM_UNRELIABLE`, `SPIN_WATCHDOG`, `HEADING_DISAGREE`, a latched gate), so the leg
  never ends (no `LegEnd`), `following()` stays true for the rest of AUTO (the Pedro view never snaps,
  `LocalizationStep.java:198-200`), and an M6 routine waiting on the leg waits forever. `RobotLocWiringTest` only
  checks the hold at START (`RobotLocWiringTest.java:61`), never a hold that lands mid-path.
- Fix: on a latched hold, stop the follower and end the leg (`leg.abort()`, a new `LegEnd` reason `HELD`); keep the
  freeze only for a non-latched hold if one is ever added. Add a wiring test that forces `SPIN_WATCHDOG` mid-leg and
  checks exactly 0 power, the leg ending, and no new path start. Correct the report sentence.

### m3. SpinWatchdog rule 1 measures the error to the path's end heading, not the heading controller's error
- Evidence: `drive/PedroBridge.java:232` `headingErrorRad = Angles.error(state.headingRad, activeEndHeadingRad)`;
  `SpinWatchdog` documents it as "the heading controller's error (target minus heading)" (`SpinWatchdog.java:94`). On a
  tangent or interpolated-heading path the end-heading error is large and need not shrink while the robot follows
  correctly, so "no progress" is judged against the wrong target.
- Fix: take the follower's current heading goal (the same source as M1's fix) and compute the error to it.

### m4. The zero-allocation and CPU budget tests leave out the guards and the AUTO path
- Evidence: `LocZeroAllocTest` and `LocCpuBudgetTest` run `LocFixtures.Bench.run()`, which is `loc.update(f, pose)`
  only (`localization/LocFixtures.java:244-246`): OdometryGuard, PinpointSetup, GyroGuard, TiltWatch, HeadingCheck,
  StartAssert, HeadingGate, SpinWatchdog, and `Robot.localizationEvents` are not in them, although LOCALIZATION.md 15
  puts "tilt watch, heading check" inside the 0.3 ms. The whole-loop `ZeroAllocTest.idleInMatchModeAllocatesNothing`
  runs TeleOp (`budget/ZeroAllocTest.java:92`) with no seed, so the AUTO-only code (StartAssert, HeadingGate,
  SpinWatchdog, the hold, the QB-AUTO event lines) and the seeded localizer inside `Robot` are never measured. Both
  allocation tests also pass if any one window is zero ("the first window that allocates nothing counts"), so an
  allocation every few thousand loops (for example on an event) passes.
- Fix: time and alloc-measure `LocalizationStep.update` (guards + localizer + gates) in the bench, and add an AUTO
  match-mode case to `ZeroAllocTest` (seeded, RUNNING, a path and one forced hold); for the localization bench require
  the last two windows to be zero, not just one.

### m5. `KineticPortLive.estimator` is not tested, in either mode
- Evidence: `kinetic/KineticPortLive.java:82-93` is new; `ZeroAllocTest.kineticInCompetitionModeStaysInsideItsAllowance`
  (`budget/ZeroAllocTest.java:170-185`) calls `inputs`, `pose`, and `loop` only. `EstimatorPublishTest` and
  `RobotLocWiringTest` use `CountingKineticPort`/`SimKineticPort`, so the R704 branch (no `send()` in competition mode)
  and its allocation are unchecked; the plan's gate was "send() runs only in step 15 with competition mode off".
- Fix: add `k.estimator(est)` to the competition-mode allowance loop, and a small test that the live port does not
  change the estimator's topics in competition mode.

### m6. `QbLocalizer` keeps a second copy of every `Loc` default and silently uses it when a slot is missing
- Evidence: `localization/QbLocalizer.java:980-993` (`d`, `b`, `n`: `s < 0 ? dflt : ...`) and `:995-1130` (about 120
  literal defaults, for example `d(EST_MAX_SPEED_IPS_SLOT, 47)`, `R_CLEAN_MM` 180/280). They match `QbTuning.Loc`
  today (checked), but a renamed or deleted tunable falls back to a literal with no error, while the SPIN guards throw
  on a missing slot (`OdometryGuard.java:426-431`). Two sources of truth for the same match values.
- Fix: resolve every slot at construction and throw on a missing one (as the guards do), keep the literals only for the
  `v == null` bare-test path or drop them, and add a test that every `NAMES` entry resolves in the real `TuningShadow`.

### m7. Kinetic-gap workarounds carry no `KINETIC-GAP` removal header
- Evidence: the `EST_FOLD_MISSED` inference (`localization/QbLocalizer.java:598-612`, request G40, KINETIC-PLAN.md gap
  table "BUILD ... the absorbed-correction read ... stays a request"), Queen Bee's d2 and heading gates ahead of
  `addVision` in `TagUpdate` (request G34, "use the estimator's gate if one ships"), and the covariance in
  `PoseUncertainty` (request G38, `PoseUncertainty.java:8` names it but gives no trigger). The repo's convention is a
  `KINETIC-GAP Gnn: remove when ...` line (`config/TuningShadow.java:23`, `kinetic/KineticSetup.java:41`); none of these
  has one, so the re-pin that answers G34, G38, or G40 has nothing to grep for.
- Fix: add `KINETIC-GAP G40: remove when a pin exposes the absorbed correction` at the fold check, and the G34 and G38
  equivalents at the gate block and the class header.

### m8. The AUTO-SPIN "gyro status in INIT" lesson is not on any screen yet
- Evidence: `Robot.initLines` (`Robot.java`, after `localizationEvents`) and `LocalizationStep.initLines` have no caller
  in main code; `opmodes/QbAuto.java` and `QbTeleOp.java` are the M0 shells that print "no robot code yet". The report
  lists the INIT lines under "What works" (M3-REPORT.md 2, G12) with only `InitStatusTest` behind it.
- Fix: say in the report that G12 is tested but not displayed until the first OpMode runs `Robot` (M5/M6), and add it
  to that milestone's done-when; if bring-up needs it sooner, a minimal INIT telemetry hook in a bring-up OpMode.

### m9. Loop-budget evidence for the fast-heading IMU slot is stale
- Evidence: `imuReq.fastHeading = sig.fastHeadingWanted || (auto && running)` (`LocalizationStep.java:243`) makes the
  IMU (two I2C transactions) due every 5th loop for all of AUTO; `budget/tx-golden.json` was re-recorded, but the FL-02
  mix in `shared/bench/TxMix` still models only the 25-loop slot (M3-REPORT.md 5.3), so the FieldLab loop-period
  measurement that predicts the hub loop does not include M3's AUTO traffic.
- Fix: add the fast-heading mix to `TxMix` (and `TxMixSyncTest`) before the FL-02 session, or record the gap as a
  [VERIFY FL-02] item in the report's section 6.

### m10. Dead gate API and an unused tunable
- Evidence: `HeadingGate.mustCheck(...)` (`localization/HeadingGate.java:122`) and `Loc.GATE_EARLY_S` are unused since
  `LocalizationStep.java:209` replaced them with its own rule (deviation 1). A later caller of `mustCheck` would bring
  back the leg-end false trips the deviation removed.
- Fix: delete `mustCheck` (or make `LocalizationStep` call it with the deviation folded in) and mark `GATE_EARLY_S`
  unused or remove it, with a line in the report.

### m11. House style
- Evidence: inline fully qualified names in main code: `Robot.java:398`
  (`org.firstinspires.ftc.teamcode.localization.GyroState.REFUSED`) and `localization/QbLocalizer.java:632`
  (`org.firstinspires.ftc.teamcode.io.MatchInputs.Phase.RUNNING`); a per-loop string test on an enum,
  `odo.status.name().startsWith("FAULT")` (`QbLocalizer.java:445`, allocation-free but breaks silently on a rename);
  unnamed per-loop constants `unc.inflate(0.050, 0.050, 3.0 * DEG)` (`QbLocalizer.java:501`) and the rate-scale 4.0
  (`:522-523`) with no [est] tag or tunable; the inch constant defined twice (`QbLocalizer.INCH_M`,
  `GyroGuard.M_PER_INCH`) and `G` twice (`QbLocalizer`, `TagUpdate`); a bare `0` burst-request argument
  (`LocalizationStep.java:159`).
- Fix: import the types; add an `isFault()` to `OdometryInputs.Status`; name the reset-inflation and rate-scale values
  as [est] constants (or `Loc` tunables); one shared unit constant.

### m12. `hive.legSize` has no manual-derived default
- Evidence: `data/field.json` `hive.legSize` note: "a planning placeholder with no manual basis". The field rule for new
  keys is a manual citation, or a `[MEASURE]` flag with a manual-derived default. It is used only by the sim blockers
  (`FieldBlockers`, `HivePlant`) and listed in `docs/FIELD-MEASURE.md` with the other placeholders, so the impact is
  small.
- Fix: keep it, but record it in the report as an accepted exception to the new-key rule (or derive a default from the
  9.6 frame size) and put it first on the FieldLab measure list.

## What held up

- Holds not toggles: M3 adds no gamepad input; the heading-check IMU switch and every hold are latches, as designed.
- IO seam: the guards and the localizer read only `Inputs`, last loop's `DriveOutputs`, the loop clock, and the step-3
  `TuningView`; the Pinpoint and IMU requests leave through `LocalizationStep`'s own outputs copied after step 9;
  `NoStrayGyroZeroTest` and `OdometryWrittenOnceTest` keep the zero calls in one file and the flags with their owners.
- Kinetic: the copy is untouched (`pin.py`), the estimator is used through its public API with `tunable(false)`, and
  `send()` happens only in step 15 behind the competition-mode check.
- Thread safety: no new threads; the QB-AUTO text goes through the existing single-producer queue with volatile
  indices; tunables reach the loop only through the step-3 shadow (`TunableReadsTest`).
- Public-ready: `check_public.py` clean; no local paths, names, or addresses in the M3 files; the new field keys cite
  the manual or carry `[MEASURE]`.
