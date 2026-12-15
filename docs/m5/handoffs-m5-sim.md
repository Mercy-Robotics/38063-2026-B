# M5 SIM package: handoffs

BASE: `654bfec` (a `git stash create` commit of main at 343be98 plus the staged M2 to M4 work). The worktree is
`code/.worktrees/m5-sim`; INTEGRATE takes `git diff --cached --binary 654bfec`.

BASE does **not** hold CORE phase A (`Goal`, `Requests`, `SuperState`, `ShovelOutputs.pwmEnabled`, `RobotState.sup`,
`sim/teleop/SuperSimGate`) or TELEOP's `config/Bindings`: both were in progress in their own worktrees when this
package started. SIM reaches them by name (reflection, with a fallback) and every gated test waits on
`SuperSimGate.WIRED`. The first three items below replace the names with direct calls after the merge.

## 1. Changes needed outside SIM's files

- `T/sim/ShovelIOSim.java` (SIM file, CORE B edit after the merge) needs `out.pwmEnabled` read directly in place of the
  reflective field read because `ShovelOutputs.pwmEnabled` is CORE phase A's and was absent at BASE (absent: PWM always
  on, the M1 behavior).
- `T/sim/teleop/SimBindings.java` (SIM file, CORE B edit) needs `config.Bindings.rowFor(OpMode, Phase, TeleOpMode, Job)`
  called directly, and its `DesignTable` fallback deleted, because TELEOP's `Bindings` was absent at BASE. After the
  merge `SimDriverTest.everyJobThePoliciesUseHasAControl` checks the real table (`SimBindings.real()`); the job names the
  sim presses are listed in its `USED` array and must match TELEOP's `Job` names (`COLLECT`, `SCORE_ASSIST`, `FIRE`,
  `FIRE_PRESET`, `ELEMENT_ASSIST`, `PARK`, `DRIVE_FRAME`, `LIFT_UP`, `CANCEL_FORCED_PARK`, `ALLIANCE_RED`,
  `MODE_MANUAL`, `MODE_AIM_ASSIST`, `COUNT_UP`, `COUNT_DOWN`, `INIT_CONFIRM`).
- `T/sim/teleop/SuperProbe.java` (SIM file, CORE B edit) needs direct reads of `RobotState.sup` and `SuperSimGate.WIRED`
  because both were absent at BASE. The gated tests read these `SuperState` fields by name, so CORE A must publish them
  with these names or CORE B must rename the reads: `gateFault` (boolean), `lift` (enum with `ZERO_UNKNOWN`),
  `liftZeroValid` (boolean), `heldCount` (int), `jam[i].state` (enum with `FAULT`), `jam[i].tries` (int), with the
  `JamMotor` order INTAKE 0, INDEXER 1, LIFT 2, FLYWHEEL 3 (`SuperProbe.jamIndex`).
- `T/sim/Scenarios.java` `teleopHooks(kinetic, manualOpMode)` (SIM file, CORE B edit) needs to return the TeleOp wiring
  (`DriverIntent` with `ForcedPark` as the request source, the superstructure, and `TeleOpDrive`) because `Robot`'s
  TeleOp wiring is CORE phase B's; it returns `new RobotHooks()` (the M1 robot-centric sticks) until then, which is why
  `TeleOpScenarioSmokeTest` runs today and the match tests wait on the gate.
- `T/sim/SimBus.java` (CORE) needs an over-current bit per EH motor in the EH bulk snapshot because `IndexerIOSim` and
  `IntakeIOSim` read the alert from the plant at the read for now (`RollerPlant.overCurrent`, a wedged ball); the bit
  should come with the bulk read like the real `isOverCurrent` and drop out with the link (`eh.ok`).
- `T/arch/ShovelOwnerTest.java` (SUPER) needs the sim shovel file count raised from 2 to 3 (`noFloorOrScoopInTheShovelCode`)
  because the plan's `sim/ball/ShovelPlantV2Test.java` is a third `sim/` file with "shovel" in its name; it is scanned
  and has no floor, scoop, ground, or pick name. This is the **only failing test in this tree** until then.
- `T/sim/teleop/SuperSimGate.java` (CORE) needs `WIRED = true` only after the items above, then the six gated tests run
  (M5-PLAN.md 1.2, step 6 of the integration).
- TeleOp (TELEOP/CORE B) needs to confirm the drive-frame default because every policy taps `DRIVE_FRAME` once after
  START so the sim driver steers robot-centric (it reads the truth pose, not a field frame); if the TeleOp default is
  already robot-centric, drop the tap in `DriverPolicy.CollectThenScore.decide` and `LatePull.decide`.
- INIT confirm (CORE B) needs to accept the sim turret on its ZERO stop because the sim's INIT routine holds
  `INIT_CONFIRM` hands-off at 4 s with the turret where `TurretPlant` starts; if the confirm also needs a Pinpoint
  still re-zero or a gyro cross-check pass (AUTO-SPIN lessons), the 2 s from 4.0 s to START (`TELEOP_INIT_S` 6 s) must
  cover it.
- `T/sim/shot/ShotScenarios.java` (M4) needs the drift reset between the two piece blocks of `runStill` and
  `runMoving` (`world.shots = 0` before each block) because the shared count makes the second block start at about -9%
  efficiency and end at -18%, twice the 200-shot range the drift was meant to test (`docs/m5/SIM-NIGHTLY-TRACE.md`).
- `T/sim/shot/SolverPolicy.java` (M4) needs the stand-in refit to fold the window mean of (1 + trim at the shot) times
  (1 + residual) minus 1 instead of the current trim times the mean residual, because the current fold counts the
  absorbed trim twice and over-corrects NECTAR (traced: 251 to 330 of 400 with both fixes; see the trace, section 3).
- `docs/m4` or the M5 report (CORE) needs the nightly moving grid kept "measured, not passed" until both shot fixes
  land and one nightly run is recorded, because no single change gets it comfortably over 80% with the drift on.

## 2. Design gaps found

- TEST-PLAN.md 6.6 names a TeleOp pass mark of at least 4 balls in our CELL per seed; it does not say whether the
  forced park (0:20 policy) runs in the same match. `teleop-autoscore-solo` uses `collectThenScore` with the park at
  0:20 [est]; the 4-ball mark may need a second look once the superstructure runs.
- ARCHITECTURE.md 10.3 (stuck gate): the "slow finish of the turn" has no number. `GateFaultSimTest` reads it as any
  gate power below 0.9 of the largest commanded before the fault; CORE should confirm or give the value.
- ARCHITECTURE.md 7.2 J1: the jam retry count (3) and the "reverse burst" are read from the indexer power going
  negative; CORE's jam watch must command a negative power during the burst (not just stop), or the test reads 0 bursts.
- The partner on the park spot: no rule says where a partner parks. `Scenarios.partnerSpot()` puts it in our LOADING
  ZONE's middle against the wall (generated `FieldConfig` zone bounds); the forced park must pick another spot in the
  zone or report it cannot.
- `EhLossSimTest` checks EH power held at zero from the **second** loop of the loss (the first loop's writes are
  already on the wire); ARCHITECTURE.md 7.2 does not say which loop. CORE should confirm.
- The 250 ms reaction (M5-PLAN.md 8) and 5% stick noise are applied to every press and every pushed stick; a let-go
  stick reads exactly 0 (a real stick's dead band). TEST-PLAN.md does not say whether the noise applies at rest.

## 3. [VERIFY] and [est] items

- `T/sim/ShovelPlant.java`: every v2 number is [VERIFY SHOVEL-v2] (14 marks): the GATE, INSERT, and STOW poses, the
  servo-to-shaft ratio 1.1, the servo rate and lag, the slip hub (1.25 to 1.45 N m, 1.40 nominal), the hub stiffness,
  the bail gravity and its over-center angle, the limp hold, the damping, and the feedback volts. SHOVEL-SPEC-v2 is
  provisional and unapproved.
- `FlowerPullSimTest.SWEPT_DEG` (100 deg, "swept out") is [VERIFY SHOVEL-v2].
- `T/sim/ball/*`: 32 [est] values, the main ones: capture probability 0.9 (`IntakeCapture`), the mouth open from 150
  deg, the S1 24 ms integration and half-period typing rule (`S1Model`), the gate crank 0.30 s a turn with a 120 deg
  release window (`GateCrankTruth`), the FLOWER drain slope band and its 0.40 s and 0.35 s ball spacing
  (`FlowerDrain`), the human player's 3 s reaction and 1.5 s batch gap (`HumanPlayer`), and the over-current level 8 A
  (`RollerPlant`).
- `T/sim/teleop/*`: the driver's gains, the turn cap 0.4, the HIVE keep-out pad, the FLOWER standoff, the 39 in preset
  spot (from the StarterBot preset text), the INIT timings, and the 10 loose POLLEN AUTO leaves (`Scenarios`) are [est].
- The match pass marks (at least 4 in our CELL for AUTO_SCORE, at least 1 for MANUAL) are [est] per M5-PLAN.md 1.2.

## 4. Notes for INTEGRATE

- Ball world defaults off (`SimWorld.Options.balls`); its seed is split after the M1 to M4 splits and its state enters
  `stateHash` only when on, so the M1 to M4 goldens are unchanged (checked: the golden tests pass in this tree).
- New public `SimWorld` hooks for the scenarios: `ehPulled`, `ehRestored`, `ehFresh`, `ehDownCalls`, `partnerRobot`,
  the power reads (`liftPower`, `flywheelPower`, `indexerPower`, `intakePower`, `gatePower`, `turretPower`), the truth
  reads (`liftM`, `flywheelMainRadPerS`, `turretRad`, `shovelAlphaDeg`), `balls()`, and `hivesForTest`.
- Referee reports go to `build/reports/teleop-sim/<run>-referee.md` (`TeleOpRun.REPORT_DIR`).
- `LocCpuBudgetTest` (not a SIM file) is timing-sensitive under machine load: it failed once (p95 44.6 us against
  37.5 us) on a loaded machine at the start of this package and passed on the final full run.
