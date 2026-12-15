# M5 report: Superstructure and TeleOp (INTEGRATE)

Status: the four packages are merged into the main tree and staged; CORE phase B is wired. Nothing is committed (the
main session commits after review). The build is green and every test passes: 1,683 tests, 0 failed, 22 skipped.
The six seeded match-sim tests stay behind `SuperSimGate.WIRED = false`. They run on the real wiring, but fail on sim
calibration, not on wiring (section 5).

## 1. What was merged

| Package | Base | Diff applied (`git apply --3way --index`) | Conflicts |
|---|---|---|---|
| CORE phase A | `8f17a42` | 47 files | none |
| SUPER | `0dba0fd` (CORE A snapshot) | 85 files | none |
| TELEOP | `b180246` | its own 64 files. The 47-file CORE overlay was left out: each copy was checked against CORE's, and they match except for CRLF line endings | none |
| SIM | `654bfec` | 47 files | none |

The package worktrees under `.worktrees/m5-*` are left in place for the main session to remove.

## 2. What works

- **Loop wiring (CORE phase B, `Robot`, `RobotHooks`, `RobotFactory`).**
  - Step 7 clears `state.requests`, then runs `hooks.requests` (a `RequestSource`; in TeleOp, `DriverIntent` with `ForcedPark`).
  - Step 9 sets safe defaults and the localization requests, then runs:
    - `TeleOpProgram.fillDock` (the `Superstructure.DockFacts`);
    - the superstructure;
    - `TeleOpProgram.outputs` (rumble and LED);
    - `LocalizationStep.setMechanismZeros`, fed from `TurretZero` and `LiftMachine` (this closes M3 S13).
  - Step 10 runs `TeleOpDrive`, and step 11 runs `Mechanisms`. Staggered enables and `PhaseGuard` are kept.
  - `RobotFactory.teleop`/`teleopHooks` builds the production wiring:
    - a `TuningShadow`, the `TeleOpProgram`, and the `Superstructure` (made through `KineticPort.mechanismControl`);
    - the INIT health lines: the `DISABLE_` pit switches, the shovel v2 placeholder line, and the pull-bench warning;
    - `DegradedModes.setFatal`.
  - `core/IntentSource` is retired. `RequestSource` replaces it everywhere, `UpdateOrderTest` included.
- **INIT confirm (AUTO-SPIN lessons).** The RS 1 s hands-off confirm reaches `Robot`.
  - With a START PLACE choice, it seeds the start pose through the logged seed path.
  - Otherwise it calls `LocalizationStep.initConfirm()`, which arms the gyro guard's still-only re-zero and the tilt
    level reference on the next update. It never re-zeros on its own.
  - `DsScreen` gets `setGyro(gyroGuard)`, so INIT shows the gyro status.
- **Shot sources (M4 "unknown" inputs, G8/G9).** A new pure `shot/MechSources` is filled by `Robot` from `SuperState`
  and `Requests` before step 8. `ShotStep` now reads from it:
  - ball staged and piece;
  - gate phase, rate, and fault;
  - lift known, height, speed, and moving;
  - turret zero and offset;
  - hood feedback and its age;
  - hold-fire;
  - the `FireMode` (from `Requests`);
  - last loop's feed window and `noteFired` event.

  `FireGate` reads `Shot.MECH_MAX_AGE_S` through `ShotParams`. When the superstructure is `NONE` (tests, M1 to M4
  goldens), `wired = false` keeps the M4 behavior bit for bit.
- **OpModes.**
  - `QbTeleOp` and the new `QbManualTeleOp` (decision P7) are 54-line shells over `opmodes/TeleOpRunner`. The runner:
    - builds `HardwareParts`, `KineticPortLive(false)`, and the `Robot`;
    - implements `MatchSource`;
    - shows `health()` and the `DsScreen` text (5 Hz);
    - refuses START on a FATAL finding (the phase stays INIT);
    - declares `Bindings.labels` through the new `KineticSetup.controls`, at INIT and on a mode change.
  - `KineticPortLive(boolean robotLoops)`: the shells call `Kinetic.loop()` last themselves, as
    `MatchOpModeCompetitionTest` requires, so step 16 skips it.
  - `MatchOpModeCompetitionTest` now covers both TeleOps. The new `OpModeShellTest` checks: 60 lines or fewer, delegate
    only, no device or gamepad reads.
- **SIM direct reads.**
  - `ShovelIOSim` reads `out.pwmEnabled` and `out.channelsToSend` directly.
  - `SimBindings` calls `Bindings.rowFor` directly. The design-table fallback is deleted.
  - `SuperProbe` reads `RobotState.sup` and `SuperSimGate.WIRED` directly.
  - `Scenarios.teleopHooks` returns `RobotFactory.teleopHooks`, so every TeleOp scenario runs the production wiring.
    `TeleOpScenarioSmokeTest` runs every scenario, a whole match, and the same-seed hash on that wiring. Its new
    `theProductionWiringRunsInTheLoop` checks:
    - step 9 is the superstructure;
    - the INIT mode pick reaches `SuperState`;
    - the INIT confirm sets the turret zero VALID;
    - the lift zeros DOWN;
    - no wheel power in INIT;
    - requests reach the superstructure after START.
- **Handoffs applied.**
  - **QbTuning, the 19 pending names, with value, range, and mark.**
    - Index: `S1_PRESENT_MM`, `PACK_S`, `STAGE_TIMEOUT_S`.
    - Intake: `S3_BALL_LOW_V`, `S3_BALL_HIGH_V`.
    - Lift: `KS_V`, plus `KV_V_PER_MPS` and `KA_V_PER_MPS2`. These two are SI renames of SUPER's `_IN` names; `Lift`
      converts.
    - Turret: `KV_V_PER_DEG_S`.
    - Hood: `SERVO_AT_LOW_STOP`, `SERVO_AT_HIGH_STOP`.
    - Shooter: `KP`, `KI`, `KS`, `KV`, `KA`, `BANG_BANG`, `BANG_FF_SCALE`.
    - Shovel: `FLOWER_PULL_ENABLED`.
  - **QbTuning, other values.**
    - `Shot.PRESET_STEP_FRAC` is added, wired through `ShotParams` and `AimMachine`.
    - `Jam.STALL_12V_A` is added; `Superstructure` reads it.
    - `Assist.SCORE_SPOT_RANGE_M` changes from 1.5 to 0.99 (PORT-MAP 8.5 R_pref).
    - Retired class names in comments are renamed.
    - `TunableNamesTest` PENDING is now empty.
  - **Arch and test lists.**
    - `TunableReadsTest` ALLOWED: the 12 stale entries are removed.
    - `mutable-statics.txt`: the `config.Controls#` and `IntakeLogic` lines are removed.
    - `PortMapTest`: the merged rows are accepted (PurgeCheck into IndexMachine, TurretStallWatch into TurretZero; each
      is checked).
    - `ShovelOwnerTest`: the sim shovel file count is now 3.
    - `TurretWrapTest`: its `TurretController` case moves to `Turret.taper`, and `TurretController` is deleted.
  - **Comments and docs.** Javadoc renames in `Button` and `TuningCeilingsTest`. The `QueenBee/README.md` package
    table is updated to M5.
- **Two merge fixes.**
  - `ShotParams.LENGTHS` lacked the slot for CORE's `mechMaxAgeS`. Every `ShotParams.bind` threw, which failed 300+
    tests right after the merge.
  - `CpuBudgetTest` now expects step 11 built.
- **Public guard.** `check_public` flagged a section number and a test time that collide with the CAD inventory. Both
  were reworded: the `RuleGuards` javadoc and a `LiftMachineTest` test time.

## 3. Done-when tests and pass counts

Final run (JDK 17, `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest`): **290 classes,
1,683 tests, 0 failed, 22 skipped.**

The 22 skips:
- 13 are the gated M5 match sims: TeleOpMatchSimTest 2, ForcedParkSimTest 4, EhLossSimTest 1, GateFaultSimTest 1,
  JamSimTest 2, FlowerPullSimTest 3.
- 9 were already skipped before M5: AutoSpinSimTest 6, QbConfigInvariantsTest 1, and two tool-only classes.

| Gate group (M5-PLAN 1) | Result |
|---|---|
| **CORE A.** GoalPriority 11, RequestsLog 6, SuperStateLog 10, BallQueue 8, ClearanceMapClosed 5, ShovelIOHardware 5, KineticPortMechanism 5, plus the updated InputsRoundTrip, ShovelContract, MatchDefaults, ClearanceMap, and ArchitectureTest (24) | pass |
| **SUPER.** 36 classes, 248 tests: the machines, interlocks, ClearanceFuzz (10,000 sequences), DegradedModes, WaitsHaveTimeouts, SuperZeroAlloc, TurretTrackingSim, the tuning programs, TunableNames (PENDING now empty) | pass |
| **TELEOP.** 27 classes, 157 tests: Bindings, pickers, assists, ForcedPark, ParkTimer, ParkSpots, drive, LED, Feedback, DsScreen, TeleOpZeroAlloc | pass |
| **SIM.** 56 ungated tests: BallWorld 12, GateCrankTruth 6, ShovelPlantV2 11, FlowerDrain 7, Referee 9, SimDriver 8, TeleOpScenarioSmoke 4 (one new) | pass |
| **CORE B.** UpdateOrderTest, TunableReadsTest, MatchOpModeCompetitionTest (both TeleOps), OpModeShellTest (new), NoStrayGyroZeroTest, RobotShotWiringTest, and the production-wiring smoke check | pass |
| M1 to M4 suites, goldens, ReplayParity, Determinism, TxBudget, ZeroAlloc, CpuBudget, LocCpuBudget | pass (the two CPU timing tests are load-sensitive; they failed once while 4 builds ran together and passed on this run) |
| Sim match gates (1.2) | **not passed**: gated off, see section 5 |

Other checks:
- `python tools/qbdata/emit.py --check`: 9 files match.
- `python tools/kinetic/pin.py --check`: the tree, header pin, and FieldLab sha match.
- `python tools/guards/check_public.py`: clean (1,346 files), except the one known warning in the pinned Kinetic copy
  (`KineticProject.java`).
- Python tool tests: tools/guards 41 pass. tools/qbdata has 82 tests with 1 failure, `test_extract.SnapshotTest`; it
  also fails on main, because other runs are editing the CAD snapshot.
- Nothing under `com/kinetic` or `docs/design` changed.

## 4. [VERIFY], [MEASURE], and [est] values left

- **[VERIFY SHOVEL-v2]** (SHOVEL-SPEC-v2 is PROVISIONAL):
  - every `QbTuning.Shovel` value;
  - the v2 clearance poses and CI-1;
  - the servo-map placeholders `SERVO_DEG_PER_UNIT` 355, `STOW_SERVO_POS` 0.95, `SERVO_SIGN` -1;
  - `FLOWER_PULL_ENABLED`;
  - every DockController number and the GATE/DOCK poses;
  - the 14 ShovelPlant marks and `FlowerPullSimTest.SWEPT_DEG`.
- **[VERIFY], other:**
  - turret clearance against the CAD grid (CG4);
  - the two turret servos have the same sign (A4);
  - FL-01: a PWM disable skipped while the EH is quarantined;
  - `Jam.STALL_12V_A` 9.2 A;
  - LED colors.
- **[MEASURE]:**
  - hood feedback volts (`FB_V_AT_MIN/MAX`) and the new `Hood.SERVO_AT_LOW/HIGH_STOP` (a derived default);
  - shovel feedback volts;
  - `S3_BALL_LOW/HIGH_V`;
  - `DOCK_AXIS_OFFSET_M`;
  - `DEPLOY_STANDOFF_M` 0.20 m (a placeholder; the official-FLOWER standoff is not used);
  - the riding-bracket DRAIN set, equal to the default set;
  - front sensor tolerance;
  - `PULL_BENCH_PASSED` (F1);
  - gate rate and phase;
  - S1 and S2 debounce;
  - `TeleOp.MU`;
  - the 19 field `[MEASURE]` keys (docs/FIELD-MEASURE.md).
- **[TUNE], new controller gains:**
  - `Shooter.KP/KI/KS/KA`, with `KV` from the motor free speed;
  - `Lift.KS_V/KV_V_PER_MPS/KA_V_PER_MPS2`, all 0;
  - `Turret.KV_V_PER_DEG_S` 0;
  - `Index.S1_PRESENT_MM` 40, `PACK_S` 0.3, `STAGE_TIMEOUT_S` 1.5;
  - the hood range-latch margin, 3 deg.

  `docs/m5/BRINGUP-TUNING.md` gives the one-person order.
- **[est]:**
  - `TeleOpProgram.DRAIN_FIT_S` 2.0 s (a FLOWER drain must fit before the forced park);
  - preset step 0.03;
  - flywheel reverse -0.5;
  - the ParkTimer estimates and ForcedPark tolerances;
  - the AccelCaps box limits;
  - the START PLACE pose and score-spot bearings;
  - 32 values in `sim/ball`;
  - the sim driver gains and pass marks (4 and 1).

## 5. Gaps, choices, and deviations

- **The match-sim gate stays off.** With `WIRED = true`, the six gated tests ran end to end on the production wiring;
  13 cases failed. A trace of `teleop-manual` showed three causes, none in the wiring:
  1. The sim TeleOp has no AprilTag fix (`fixAgeS` is infinite), so every shot is refused `NO_RECENT_FIX` (README
     A12: no fix, no shot), and nothing scores. A sim camera fix in the TeleOp scenarios is needed, or the scenario
     must opt in to `handShotIgnoresFix`.
  2. The intake `JamWatch` reaches FAULT about 1.5 s into COLLECT against the sim `RollerPlant`, after three tries.
     The indexer then sits in `JAM_CLEAR` for the rest of the match. The sim roller's load and current model and the J1
     thresholds need to be reconciled.
  3. The flywheel `JamWatch` reports `encoderSuspect` against the sim `FlywheelPlant` during spin-up.

  These are SIM and SUPER calibration items for M5 follow-up. Turning the gate on is a one-line change in
  `sim/teleop/SuperSimGate.java`.
- **Dock facts go through `Superstructure.DockFacts`** (filled by `TeleOpProgram.fillDock`), not through new
  `Requests` fields, so the Requests log stays a fixed 56 bytes. PORT-MAP 6.6 has no dock-contact field.
- **`MechSources` is in `shot/`,** so `shot` does not import `superstructure`, which would be a cycle. `Robot` copies
  the values each loop.
- **`SWEEP_IN` is kept** (CORE's reviewed SI exception), not renamed.
- **Lift gain names are SI** (`KV_V_PER_MPS`, `KA_V_PER_MPS2`), not SUPER's `_IN` names. `Lift` converts.
- **Turret zero carry** (`TurretZero.writeCarry`/`acceptHandoff`, the AUTO-to-TeleOp static) is not wired. A static
  carry is not replay-safe yet, and TeleOp zeros through the INIT confirm on the stop. This goes to M6 with `Handoff`.
- **`DegradedModes.setInitMissing` is not wired.** The runtime `connected` flags already cover a missing device. Only
  `setFatal` is wired.
- **Not built in phase B** (open for the main session or M5 follow-up):
  - the three tuning OpMode shells (`opmodes/tuning/`; the pure programs and their tests exist);
  - `Publisher` `Super/*` topics, and `InputRecorder`/`LogSchema` `/Super/State` and `/Super/Requests`;
  - the health findings in the log header;
  - `RobotSuperWiringTest`, `InitNoMotionTest`, and `ShotInputsFromSuperTest` as separate classes (the smoke check
    covers part of them);
  - the new `TxBudgetTest` superstructure states and `SuperStateTxSweepTest`;
  - `BudgetHarness` TeleOp scenarios and `CpuBudgetTest` rows 9 and 11 under load;
  - `ZeroAllocTest` `busy-shot-intake-wall`;
  - the `g03-m5-teleop` golden;
  - the threaded `ComputeWorker`, `ShotSurfaceRebuild.Carry`, and `ShotSurfaceSource.fromStreams` in the shells;
  - SimBus EH over-current bit;
  - M4 nightly fixes (the drift reset per piece in `ShotScenarios`, the `SolverPolicy` refit fold; see
    `SIM-NIGHTLY-TRACE.md`);
  - `END_STOP_MARGIN_S` moving from `ShotRules` to `RuleGuards`.

  Until the Super log records exist, the replay goldens do not record the superstructure.
- **Package design gaps** (details in `handoffs-m5-*.md`):
  - fixed park spots plus a fallback stand in for `ParkSpotSearch`/`RoadPlanner`;
  - the right corner pocket is known only from the INIT count;
  - a shovel without feedback refuses every pull;
  - `SEAT_POWER_FRAC` is unused;
  - `DsScreen` lives in impure `telemetry`.

## 6. Open user decisions

1. Approve SHOVEL-SPEC-v2. Every shovel number, pose, and clearance rule waits on it, and on the CAD approval.
2. CAD approval: the clearance grid (CG4), the servo maps, and the hardware values.
3. How the TeleOp sim gets a fix: a sim AprilTag camera, or the hand shot ignores the fix in MANUAL
   (`handShotIgnoresFix`; README A12 says no).
4. The SIM design gaps:
   - where the partner parks;
   - the stuck-gate "slow finish" number;
   - the loop where the EH-loss zero power starts;
   - the 4-ball pass mark alongside the 0:20 park;
   - stick noise at rest.
5. The nightly moving-shot grid stays measured but not passed (251/400; see `SIM-NIGHTLY-TRACE.md`) until the M4 fixes
   land.

## 7. Review fixes

The two M5 reviews (`review-spec.md`: 3 blockers, 7 major, 6 minor; `review-rules.md`: 8 major, 8 minor) were worked
through on this tree. Nothing under `com/kinetic` or `docs/design` changed.

### Final run

JDK 17, `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest`: **1,701 tests, 0 failed, 20
skipped** (BUILD SUCCESSFUL).

- The 20 skips: 11 M5 match sims with an explicit `@Ignore("M5 known failure ...")` naming the cause (list below), and
  the 9 skips that predate M5 (AutoSpinSimTest 6, QbConfigInvariantsTest 1, two tool-only classes).
- `SuperSimGate.WIRED` is now true: the gated match sims run (with `SimCalibration`), and a failing one is never a
  silent skip.
- The wall-clock budget tests (`CpuBudgetTest`, `LocCpuBudgetTest`, `ShotSolveTimingTest`) now run in `report` mode
  in the default test task (they print, never fail), and strict in their own serial task,
  `.\gradlew.bat --offline :TeamCode:timingBudgets`. On this machine, with other builds running, that task still fails
  `LocCpuBudgetTest` (p95 over 37.5 us): run it on a quiet machine. CI keeps `-Pqb.timing=ci`.
- `check_public.py` clean (1,346 files; the known pinned-Kinetic warning only); `emit.py --check` 9 files match;
  `pin.py --check` matches.

### Fixed (review item, then the fix)

Blockers and major problems:
- **Spec B1, the count entry re-applied every loop.** `DriverIntent` sends the entry in INIT only, and the
  superstructure passes it to `IndexMachine` only in INIT (defense in depth).
- **Spec B2, AUTO_SCORE never fired by itself.** `Superstructure.autoShot`: in AUTO_SCORE, the standing fire ask is a
  shot goal under HOLD (and at a reached park spot), for both the aim and the fire machine.
  `AutoScoreHoldFiresSimTest` (Robot level, sim) checks that a ball launches while the goal is HOLD.
- **Spec M4 and rules M3, a slow spin-up called a jam.**
  - `JamWatch` keeps "low power" as its own test and masks the encoder during a flywheel spin-up for
    `Jam.SPIN_UP_MASK_S` (1.5 s [TUNE]) and during the step mask.
  - A lone encoder episode counts as a disagreement only when the current source was armed.
  - Tests cover a slow spin-up (no jam), a stuck wheel (still jams after the mask), and a roller started from rest.
- **Rules M4, a jam FAULT killed the ball path.** Each motor's fault stops only that motor. The driver's reverse holds
  clear the matching fault (`EJECT_ROLLER` or `GENTLE_REVERSE`: intake; `EJECT_INDEXER` or `GENTLE_REVERSE`: indexer;
  `EJECT_FLYWHEEL`: flywheel). `jamClearing`
  follows the reverse burst only.
- **Spec M5, a dip-only shot never left the queue.** `IndexMachine` takes the head off on `In.dipShot`. With S2 faulted,
  staging follows the known count and the gate turns without an S2 ball.
- **Spec M6 and rules M5, the right pocket failing open.** The pocket is EMPTY only for an INIT entry of 0, and it turns
  UNKNOWN once the intake runs forward or S1 sees a pass.
- **Spec M7, the clamps failing open.** A NaN turret angle goes to the hood and shovel checks as NaN (fail closed).
- **Spec M8, field-centric frame.**
  - `TeleOpDrive` starts in the alliance's driver frame (BLUE offset pi).
  - It turns the sticks by `RobotState.driverHeadingRad`, the M3 driver view that vision never moves (filled in
    `Robot.stepFusion`).
  - `FieldCentricHeadingTest` (F19) added.
- **Spec M9, the 0:00.3 cut reached only the drive.** The TeleOp's RULE stop now disables every mechanism the same
  loop. A gate turn in progress is halted, and the fire machine aborts.
- **Spec M10, the lift and flywheel jam results unused.**
  - The flywheel takes its watch's burst, overload cap, and fault stop.
  - The lift pauses at 0 power on a burst or fault, is capped on overload, and refuses its goals after a fault.
- **Rules M1, no match log and no shot surfaces on the robot.**
  - `TeleOpRunner` builds its base through `RobotFactory.robotBase`: an `InputLog` on a `LogWriterThread`, the
    committed shot surfaces from the app assets, the threaded `ComputeWorker`, and the process-wide rebuild carry.
  - The log is named `qb-<kind>-NNNN.wpilog`, using the next free number and no wall clock.
  - `RobotBaseTest` added.
- **Rules M2, INIT screen lines dropped.** `Robot.initLines` is printed in INIT. `DsScreen` gets the newest alert
  (line 6) and the shot surface state.
- **Spec B3 and rules M7, the gated sims.** The gate is open. Each test that still fails carries an `@Ignore` with its
  cause.
- **Rules M8, BRINGUP-TUNING.md.**
  - Rewritten with the current names: no PENDING, and `Lift.KV_V_PER_MPS` and `KA_V_PER_MPS2`.
  - Kinetic pages are named only as "the pinned Kinetic page, whatever its current steps are". Each acceptance is
    stated against a `QbTuning` value.
  - It says plainly that the three tuning shells are not built yet.

Defects found while making the sims run. These were not in the reviews, and each one alone stopped every shot:
- **`FireGate` refused every shot while the gate crank phase was unknown.** That is every first feed after an app
  restart, which contradicts ARCHITECTURE.md 10.3: the first feed runs with the longer timeout and its S2 edge sets the
  phase. Fixed. Non-finite gate data still fails closed (`GATE_FAULT` / `UNKNOWN_STATE`).
- **`Robot.stepShot` read `LoopContext.lastLoopS` as a loop period.** It is the last loop's time stamp, so
  `LOOP_OVERRUN` blocked every shot after 40 ms of OpMode time. It now uses the measured `dtS`.
- **`ShotStep` marked the wheel observer missing (age below 0) for a bulk read stamped after the loop start.** This
  made `WHEEL_NOT_AT_SPEED` permanent under CHARGED timing. The age is now clamped at 0, like every other input age.
- **With the EH stale, a gate turn in progress kept turning** (the crank servo is on the CH) and launched a ball into a
  coasting wheel. The gate is now halted while the EH is stale.

Minor:
- Spec m12: `GateCrank.closed()` is false after a halt mid-turn, and a halted feed aborts the fire machine.
- Spec m13: the dock, standoff, and sweep facts are filled before the interlock facts on the same loop.
- Spec m15 and rules m4: the timing gate is split (above).
- Spec m16: the four shovel values are marked `MEASURE VERIFY SHOVEL-v2`.
- Rules m1: Turret, Lift, and Shooter call `ctl.stop()` in their constructors and on a zero or offset change.
- Rules m6: `StartChoice` keeps one options array, and `HealthReport.Finding` builds its line once.
- Rules m8: the tilt level reference waits for the IMU and for stillness (or the start loop), like the gyro zero.

Sim support (test code only):
- `SimCalibration` sets the bench values a robot has before its first match: calibration stage C2, the sim hood's
  servo and feedback map, and flywheel kS 0.17 V and kP 0.05 V per rad/s.
- The TeleOp scenarios place the turret on its ZERO stop before the INIT confirm. Before, it was confirmed at 0, so
  the robot aimed 200 deg off, and the camera never saw a tag.
- The TeleOp scenarios assume the HIVE states (the AUTO hand-off stand-in), so a target exists and the turret turns
  the camera to the tags.
- The sim driver goes to the preset spot before scoring. With the tag faces' planning default (straight down,
  [MEASURE FL-LOC-5]), the turret camera cannot see the tags from close under the HIVE.

New tests: `ReviewFixesTest` (12), `FieldCentricHeadingTest` (3), `RobotBaseTest` (2), and
`AutoScoreHoldFiresSimTest` (1). `FireGateTest` was updated: an unknown phase is permitted, and `gateFault` blocks.

### The 11 known sim failures (each `@Ignore` names its cause)

- `TeleOpMatchSimTest.autoScoreSoloScoresEverySeedWithoutAFoul`: AUTO_SCORE now fires and makes both preloads.
  But the sim driver captures no ball (0 captures), so it makes 2 against the required 4, with G417 episodes on the
  drive to the spot.
- `TeleOpMatchSimTest.manualPresetsScoreEverySeed`: no shot fired, with G417 episodes. Not yet diagnosed.
- `EhLossSimTest`: an EH motor power of 0.9 is seen while the cable is out. Not yet diagnosed whether the sim hub
  keeps the last command (there is no hub watchdog model) or the code writes it.
- `JamSimTest` (2): the ball never reaches the lane in the sim (the sim driver captures no ball).
- `GateFaultSimTest`: no GATE_FAULT with the crank stuck. Not yet diagnosed.
- `ForcedParkSimTest` (4): not parked, moving or powered after 0:00, drove into the partner, and the pull never
  reached the FLOWER. Not yet diagnosed.
- `FlowerPullSimTest.anEmptyRobotPullsAStackInOrder`: never swept out. Not yet diagnosed.

The common thread to chase first is that the sim driver collects nothing: 0 captures in every run.

### What remains

- **The three tuning OpMode shells** (QB Gate, Turret, and Shovel Tuning) over the `check/` programs. They are
  bring-up critical: BRINGUP-TUNING.md steps 3, 6, and 9 wait for them.
- **Budget gates with the M5 wiring** (rules M6): `BudgetHarness` TeleOp scenarios, and `TxBudgetTest` superstructure
  states plus `SuperStateTxSweepTest`. Until then, `CpuBudgetTest` rows 9 and 11 and the `ZeroAllocTest`, `TxBudgetTest`,
  and `TxMixSyncTest` M5 rows are **not measured** with the superstructure and TeleOp built. Section 3's "pass" for them
  covers the M1 to M4 rows only.
- **Planned test classes still missing:** `RobotSuperWiringTest`, `InitNoMotionTest`, `ShotInputsFromSuperTest`,
  `SuperStateTxSweepTest`, and `ReleaseConfirmTest`. There is also no lift burst or cap test at the superstructure
  level.
- **The 11 sim failures above.**
- Minors not done:
  - spec m11: `TurretRehome` still gets NaN for its estimate and tag residual, so every seek is the slow one;
  - rules m2: gamepad reads outside `Bindings.Reader` (`DriverIntent.handsOff`, the `check/` programs);
  - rules m3: tunable-like literals outside QbTuning (the 3 deg hood latch, the -0.5 flywheel reverse,
    `DRAIN_FIT_S` and the GO_PARK constants, the DISABLE_ list);
  - rules m5: the duplicate handoff files (`handoffs-teleop.md` and `handoffs-m5-teleop.md`, the `handoffs-sim.md`
    stub, `handoffs-super.md` and `handoffs-m5-super.md`), left in place until the user says which to delete;
  - rules m6: `TeleOpRunner` still makes telemetry Strings when the screen changes;
  - rules m7: `Superstructure.reset` and `TeleOpProgram.reset` have no caller.
- **A new open question:** after COLLECT there is no positive way to re-assert the right pocket EMPTY, so a FLOWER
  pull after collecting is refused until a new INIT entry of 0. A sensor, a driver confirm, or a purge rule would
  close it.
- Open decision 3 of section 6 is answered for the sim: the sim TeleOp gets AprilTag fixes once the turret is zeroed on
  its stop. The hand-shot exemption (A12) is not needed for the sim.
