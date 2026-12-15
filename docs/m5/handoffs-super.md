# M5 SUPER: changes needed in other packages' files

One line per item: `<file> needs <change> because <reason>`. Paths are under `QueenBee/TeamCode/src/` unless they
start with `docs/` or `tools/`. M = `main/java/org/firstinspires/ftc/teamcode`, T = `test/java/org/firstinspires/ftc/teamcode`.

## Tunables (CORE, `M/config/QbTuning.java`)

- `M/config/QbTuning.java` needs these fields, with these start values, because SUPER classes read them by name and run on the start values until they exist (each is on `TunableNamesTest.PENDING`; take it off when it is added):
  - `Index.S1_PRESENT_MM = 40.0`, `Index.PACK_S = 0.3`, `Index.STAGE_TIMEOUT_S = 1.5` [TUNE]
  - `Intake.S3_BALL_LOW_V = 0.2`, `Intake.S3_BALL_HIGH_V = 1.2` [MEASURE] (the corner-pocket band, G18)
  - `Lift.KS_V = 0.0`, `Lift.KV_V_PER_IN_S = 0.0`, `Lift.KA_V_PER_IN_S2 = 0.0` [TUNE] (Kinetic LIFT goals, KB-50)
  - `Shooter.KP = 0.0`, `Shooter.KI = 0.0`, `Shooter.KS = 0.0`, `Shooter.KV` (the generated free-speed value `12 / (MOTOR_FREE_RAD_PER_S * MAIN_PER_MOTOR_RATIO)`), `Shooter.KA = 0.0`, `Shooter.BANG_BANG = false`, `Shooter.BANG_FF_SCALE = 1.0` [TUNE]
  - `Hood.SERVO_AT_LOW_STOP = 0.30`, `Hood.SERVO_AT_HIGH_STOP` (the `Shooter.servoAtHighStop` start expression) [MEASURE, KB-24]
  - `Turret.KV_V_PER_DEG_S = 0.0` [TUNE] (the field-lock feedforward; with 0 the turret tracks on feedback only)
  - `Shovel.FLOWER_PULL_ENABLED = true` (the user's 2026-12-13 decision: FLOWER pull ON) [VERIFY SHOVEL-v2]
  - `Shot.PRESET_STEP_FRAC = 0.03` [est] (`AimMachine` uses the constant until then)
- `M/config/QbTuning.java` needs the comments that name `BallCounter`, `IndexerLogic`, `IntakeLogic`, `LiftLogic`, `PurgeCheck`, `TurretHoming`, `TurretStallWatch`, and `TurretController` to name `IndexMachine`, `subsystems/Indexer`, `subsystems/Intake`, `LiftMachine`, `TurretZero`, `TurretRehome`, and `subsystems/Turret` because those classes were removed.
- `M/config/QbTuning.java` (or `data/` and `emit.py`) needs a motor stall current per EH motor because `Superstructure.STALL_12V_A = 9.2` [est] arms every `JamWatch` current check (one goBILDA 5203 value for all four).

## Architecture and provenance tests (CORE)

- `T/arch/ArchitectureTest.java` needs `core/KineticPort` allowed to import `com.kinetic.KineticMechanismControl` because it is the M5-PLAN.md G22 seam (the subsystems take the controller from it; `subsystems/*.create(KineticPort)` keeps the import out of the pure packages).
- `T/arch/ArchitectureTest.java` needs `superstructure/{RequestSource,SuperStep,Superstructure}` allowed to import `org.firstinspires.ftc.teamcode.RobotState` (or `RobotState` moved into a pure package) because CORE's `SuperStep.update(Inputs, RobotState, Requests, LoopContext, Outputs)` names it.
- `M/superstructure/SuperState.java` needs `Shovel.SWEEP_IN` renamed (for example `SWEEP_BACK`) because `ArchitectureTest.unitNames` reads `_IN` as inches; then `ShovelMachine.RETURN_SWEEP` (now `valueOf("SWEEP" + "_IN")`, which keeps SUPER's files clean) becomes `SuperState.Shovel.SWEEP_BACK`.
- `test/resources/arch/mutable-statics.txt` needs the line `superstructure.IntakeLogic#WEBCAM_GUARD_OVERRIDES_DRIVER` removed because `IntakeLogic` was removed.
- `T/arch/TunableReadsTest.java` needs `subsystems/ColorClassifier`, `superstructure/{BallCounter,IndexerLogic,IntakeLogic,LiftLogic,PassMeter,PurgeCheck,TurretHoming,TurretStallWatch}` removed from ALLOWED because they were removed or read only through the view now.
- `T/arch/PortMapTest.java` (or `@PortedFrom`) needs merged rows accepted because `logic/indexer/PurgeCheck` merged into `IndexMachine` and `logic/turret/TurretStallWatch` merged into `TurretZero`, and `@PortedFrom` is not repeatable (both classes already carry another row: `BallCounter` and the turret zero). Either make `@PortedFrom` repeatable or add a merged-into list.
- `T/subsystems/TurretWrapTest.java` needs its `TurretController` cases moved to `TurretTest` (or dropped) because M5-PLAN.md 4 retires `subsystems/TurretController.java`; SUPER kept `TurretController.java` only so that test still compiles. Then delete `M/subsystems/TurretController.java`.

## Wiring (CORE phase B)

- `M/opmodes` (the INIT path) needs `HealthReport.addPitSwitches(view)`, `addShovelV2Placeholder()`, `addFieldMeasurePlaceholder()`, and `addPullBenchWarning(QbTuning.Shovel.PULL_BENCH_PASSED)` called once in INIT because those are the ARCH 7.1 and G31 lines.
- `M/opmodes` (the INIT device scan) needs `Superstructure.degraded.setInitMissing(device, true)` for each missing device and `setFatal(true)` on a FATAL report because `DegradedModes` only knows what INIT tells it.
- `M/opmodes` (OpMode start and stop) needs `Superstructure.zero.writeCarry(carry, nowNs)` at stop and `zero.acceptHandoff(carry, rawNow, nowNs)` at the next INIT because the static hand-off with expiry (task step 2) must live outside the superstructure.
- `M/teleop` (the dock controller) needs to fill `Superstructure.dock` (`DockFacts`) each loop before step 9 because the shovel machine reads the FLOWER facts (docked, offsets, stack, NECTAR seen, sweep clear) only from there.
- `M/localization/LocalizationStep.java` needs the mechanism zeros from `SuperState` (the "zeros for localization" fields) through `setMechanismZeros` because the turret camera's pose uses the turret zero.
- `M/opmodes/check` needs thin SDK shells for `check/GateTuningProgram`, `check/TurretTuningProgram`, and `check/ShovelTuningProgram` (QB Gate Tuning, QB Turret Tuning, QB Shovel Tuning), the shovel shell saving `drainAlphaDeg()` into `Shovel.DRAIN_DEG`, because the programs are pure and tested (M5-PLAN.md G30).
- `M/io/hardware` (the turret IO) needs `TurretOutputs.power` written to both CR servos with the same sign because decision A4 uses two servo signals and `subsystems/Turret` publishes one power; the sim IO the same.

## Base state (not SUPER's; passes in m5-core and m5-sim)

- `M/shot/ShotParams.java` needs `mechMaxAgeS` because BASE's `QbTuning.Shot.MECH_MAX_AGE_S` has no field (`ShotParamsTest`, 2 failures in this worktree).
- `test/resources/replay/g00-m1-square.wpilog` (the golden log) needs the copy regenerated in m5-core because BASE's copy predates the shovel `pwmEnabled` output (`ReplayParityTest` 3, `DeterminismTest` 1: "Outputs/Shovel odometry.requestWriteSettings").
