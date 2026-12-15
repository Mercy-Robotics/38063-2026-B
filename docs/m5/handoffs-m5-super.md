# M5 SUPER handoffs

BASE: 0dba0fd57571b2420f30523aaf8870a8165205fb (a dangling snapshot commit: main's stash 1f47a90 plus the m5-core working
tree, CORE phase A, which was not yet committed when SUPER resumed). Take `git diff --cached --binary 0dba0fd` in
`code/.worktrees/m5-super`.

Worktree: `code/.worktrees/m5-super`. Everything is staged (`git add -A`); nothing is committed.

## Removed files (the main session deletes them when it takes the diff)

Main (`QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/superstructure/`): `BallCounter.java`,
`DipDetector.java`, `IndexerLogic.java`, `IntakeLogic.java`, `LiftLogic.java`, `PurgeCheck.java`, `TurretHoming.java`,
`TurretStallWatch.java`.

Tests (`QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/superstructure/`): `BallCounterTest.java`,
`CountSafetyTest.java`, `IndexerLogicTest.java`, `IntakeLogicTest.java`, `LiftHomingTest.java`, `LiftLogicTest.java`,
`TurretHomingTest.java`. Their cases moved to `IndexMachineTest`, `PassMeterTest`, `IndexerTest`, `IntakeTest`,
`LiftMachineTest`, `LiftTest`, `TurretZeroTest`, `TurretRehomeTest`, and `TurretTest`.

Kept: `subsystems/TurretController.java`, because `TurretWrapTest` (not SUPER's) still uses it. See the handoff below.

## Handoffs to other packages

See `docs/m5/handoffs-super.md` (one line per item: file, change, reason). In short: 19 PENDING tunables (plus
`Shot.PRESET_STEP_FRAC`) for `QbTuning`; `ArchitectureTest` (the `KineticPort` seam, `RobotState` imports, `SWEEP_IN`); `mutable-statics.txt`;
`TunableReadsTest` ALLOWED; `PortMapTest` merged rows; `TurretWrapTest` before deleting `TurretController`; the INIT,
carry, dock, localization, OpMode-shell, and turret-IO wiring for CORE phase B.

## Test state

Full run (`:TeamCode:assembleDebug :TeamCode:testDebugUnitTest`): 1,416 tests, 9 skipped, 12 failed. None of the 12
is in a SUPER test:

- `ArchitectureTest.pureImports`, `ArchitectureTest.unitNames`, `MatchDefaultsTest`, `PortMapTest`
  (`everyKeptSkeletonRowHasAnAnnotatedClass`), `TunableReadsTest`: the CORE handoffs above.
- `ShotParamsTest` (2), `ReplayParityTest` (3), `DeterminismTest` (1): BASE state; they pass in m5-core and m5-sim.
- `LocCpuBudgetTest`: a CPU timing test (p95 39.4 us against 37.5 us); no localization file changed here. Other runs
  were building on this machine at the time.

## Bugs found and fixed while writing the tests

- `Superstructure` never passed the time to `ShovelMachine.In.tS`, so no shovel timeout could fire (found by
  `WaitsHaveTimeoutsTest`).
- `LiftMachine` retried a timed-out REZERO forever; it now gives up until the next REZERO ask or OpMode.
- `subsystems/Turret` double-counted the velocity feedforward (Kinetic's kV and the field-lock kV) and ran a
  trapezoid profile on a goal that moves each loop. Now the field lock is the only velocity feedforward, kS follows
  the goal's rate while tracking, and there is no profile. `Superstructure` passes the solver's robot-relative
  `psiDotFF` plus the yaw rate as the bearing rate. `TurretTrackingSimTest` holds 1.0 deg at L0 to L5.
- `GateTuningProgram`: the timed run left the gate powered for the loop that finished it.
- `Superstructure`: the fire refusal now names the rule (G403, G404, G409) before the generic FIRE_GATE, and the
  asked goal's refusal is cleared each loop. `ShovelMachine` refuses the last-60 s pull with `FLOWER_LAST_60S`.

## Design gaps and choices

- The hood has no feedback until `Hood.FB_V_AT_MIN/MAX` are set (G10): the clamps use the last hood command, or the
  stow angle.
- The shovel without feedback (no map set) moves STOW and GATE by time and refuses every FLOWER pull.
- The right corner pocket is known only from the INIT count entry (G18); unknown refuses SEAT and DRAIN.
- `Shovel.SEAT_POWER_FRAC` is unused: an Axon servo has no power limit in position mode; seating relies on the
  still check and then limp.
- The hood range-latch margin (3 deg past each stop) is a constant in `Superstructure` [TUNE].
- `JAM_CLEAR` stays the index state after `JAM_FAULT` (power 0 until the next INIT), as the `JamWatch` docs say.

## [VERIFY] and estimates

- Every shovel number is [VERIFY SHOVEL-v2] (`QbTuning.Shovel`, the spec is PROVISIONAL).
- `Shot.PRESET_STEP_FRAC` 0.03 [est]; the flywheel reverse power -0.5 [est]; `STALL_12V_A` 9.2 [est];
  the `TurretRehome` model values in its test; the preset acceptance in BRINGUP-TUNING.md step 8 [est].
- `[VERIFY]` the two turret CR servos run the same sign (A4).

