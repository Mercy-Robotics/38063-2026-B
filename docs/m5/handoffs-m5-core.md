# M5 CORE handoffs

BASE: `8f17a42e175d5ce3c57bff3ffa186fb365b9adee` (main's `git stash create` at 343be98 plus the staged M2, M3, and M4
work). Take `git diff --cached --binary 8f17a42` in `code/.worktrees/m5-core`.

Status: **CORE phase A is done and green** (section 3 of M5-PLAN.md). Phase B (section 7) has not started: its
precondition (SUPER, TELEOP, and SIM merged) is not met.

## Package bases (for INTEGRATE)

- SUPER's base is `0dba0fd`, a snapshot of this worktree taken at 14:58 (its parent is BASE). Since then CORE changed only:
  `shot/ShotParams.java` (the `mechMaxAgeS` field), the tests listed below, and the replay golden. The phase A contracts
  (`Goal`, `Requests`, `RequestSource`, `SuperState`, `SuperStep`, `Refusal`, `ShovelPose`, `TeleOpMode`, `BallQueue`),
  `QbTuning`, `RobotState`, `RobotHooks`, and the IO files are byte-identical to that snapshot.
- TELEOP's base `b180246` does not hold phase A. Its worktree holds untracked copies of the CORE files (the contracts,
  `RobotState`, `RobotHooks`, `QbTuning`, `build.gradle`). They match CORE's content; `SuperState.java` and `RobotState.java`
  differ only in CRLF line endings. Take CORE's versions and drop TELEOP's copies.
- SIM's base `654bfec` does not hold phase A. Its sim IO must follow the new `ShovelOutputs.pwmEnabled` (below).

## Items

- `tools/qbdata/emit.py` (not in any package's list) has a change: the `ClearanceMap` hex is split into string parts of at
  most 49,152 chars, decoded in order. The reason: with the 5 v2 shovel poses the map has 301,320 cells, which is 75,330
  hex chars, and javac caps one string constant at 65,535 bytes. The emitted comment text now names the v2 poses
  [VERIFY SHOVEL-v2] instead of "v1 names [WAIT SHOVEL-SPEC-v2]". `emit.py --check` passes; the tools/qbdata tests pass
  except `test_extract.SnapshotTest`, which also fails on main: the CAD snapshot drifted because other runs edit `cad/`.
- `data/queen-bee.json` has one change: `inputs.carried_sha256` was rewritten by the tooling for the new `carried.json`.
  It is a hash only.
- `shot/ShotParams.java` (a CORE phase B file) has a change in phase A: the `mechMaxAgeS` field is filled from
  `Shot.MECH_MAX_AGE_S`. The reason: `ShotParamsTest` requires a field for every `Shot` tunable. `FireGate` still
  reads its own constant `MECH_MAX_AGE_S`, and phase B step 2 switches it to the field.
- `T/io/hardware/ShovelIOHardwareTest.java` is new and not in any package's list. It is the hardware half of "limp sends
  no PWM": one PWM disable through `SlowWriteQueue`, no position while limp, the safe default keeps it limp, the next
  command re-enables at once, and an enable replaces a waiting disable.
- `T/config/generated/ClearanceMapClosedTest.java` is new (CORE A, inside `T/config/generated/**`). It checks that the
  `ShovelPose` axis equals the generated axis, that off-grid cells are refused, that every lift boundary fails closed at
  every pose, and that CI-1 is the only rule left.
- `T/arch/ArchitectureTest.java` has three reviewed seams. They are pinned by `m5PuritySeamsAreReviewed`, and
  `robotStateIsPure` is new:
  - `PURE_FILE_KINETIC`: only `core/KineticPort.java` may import `com.kinetic.KineticMechanismControl` (the G22 factory).
    That class reads Kinetic's auto clock in its dt-less `update`, so it is not added to `PURE_KINETIC`.
  - `PURE_ROOT_IMPORTS`: pure packages may import the root `RobotState` (G7: `RequestSource` and `SuperStep` take it).
  - `SI_NAME_EXCEPTIONS`: `SWEEP_IN` is a shovel state, not inches. The plan's state name is kept so SUPER's base stays
    valid.
- `R/replay/g00-m1-square.*` was re-recorded in phase A. The reason is in the sidecar: the `ShovelOutputs` record is one
  byte longer, and no decision changed. Phase B re-records it again once the superstructure is wired (plan 1.3).
- `config/QbTuning.java` Shovel: the riding-bracket set (`RIDING_DRAIN_DEG`, `_HIGH_DEG`, `_CAP_DEG`) starts equal to
  the default set (9.0, 9.3, 10.0) and is marked MEASURE. The spec's riding values come from the official FLOWER
  geometry (case B), so they are not written. Turning `RIDING_BRACKET_SET` on changes nothing until the team measures
  its own FLOWER.
- `config/QbTuning.java` Shovel: `DEPLOY_STANDOFF_M` is 0.20 m, a conservative placeholder marked [MEASURE]. The spec's
  standoff is measured from the official FLOWER ring, so it is not used. Farther is always safe.
- SUPER's slot names that `QbTuning` lacks (scan at 15:05): `Hood.SERVO_AT_HIGH_STOP`, `Hood.SERVO_AT_LOW_STOP`,
  `Index.PACK_S`, `Index.S1_PRESENT_MM`, `Index.STAGE_TIMEOUT_S`, `Intake.S3_BALL_HIGH_V`, `Intake.S3_BALL_LOW_V`,
  `Lift.KA_V_PER_IN_S2`, `Lift.KS_V`, `Lift.KV_V_PER_IN_S`, `Shooter.BANG_BANG`, `Shooter.BANG_FF_SCALE`,
  `Shooter.KA`, `Shooter.KI`, `Shooter.KP`, `Shooter.KS`, `Shooter.KV`, `Turret.KV_V_PER_DEG_S`. A missing slot reads
  -1 at run time with no compile error. Phase B must add each one SUPER's handoff names, with value, range, and mark,
  or SUPER must rename it to an existing tunable. Also check the `Lift.*_IN*` names: inch units in `superstructure` and
  `subsystems` break the SI rule.
- SIM's `ShovelIOSim` and `ShovelPlant` need limp support because of G19: apply no position while
  `ShovelOutputs.limp()`, and use `out.channelsToSend(channels)`, which returns 0 while limp, never
  `ShovelIO.channelsToSend` directly.
- `superstructure/Superstructure` (SUPER) needs `state.sup.clearEvents()` at the start of step 9. The reason: `SuperState`
  keeps the one-loop events (fire, LED, rumble) until they are cleared. `ShotStep` (phase B) reads last loop's events
  before step 9 clears them (G8).
- `Requests` arrives cleared at step 7: phase B's `Robot` calls `state.requests.clear()` before `hooks.requests.update`.
  Each source sets the mode's default with `setDefault` every loop.

## Design gaps

- G4 and javac: the plan did not foresee the 64 KB constant cap; the emitter fix above keeps the map in one generated
  class with the same API.
- The task asked for "a new check that the `check` package is pure". `check` was already in `PURE`; phase A pins it
  (with `superstructure`, `teleop`, and `core`) in `m5PuritySeamsAreReviewed` and adds `robotStateIsPure`.
- Plan 2 order: SUPER, TELEOP, and SIM started before phase A was committed (see "Package bases").

## [VERIFY]

- [VERIFY SHOVEL-v2]: every `QbTuning.Shovel` value; the v2 clearance poses and CI-1 on SWEEP, INSERT, and DRAIN; the
  turret clear at every shovel pose (CG4); `SERVO_DEG_PER_UNIT` 355, `STOW_SERVO_POS` 0.95, and `SERVO_SIGN` -1
  (placeholders); `SEAT_POWER_FRAC`; and the move timeouts.
- [VERIFY FL-01]: a PWM disable skipped while the EH is quarantined leaves the servo holding its last pulse.
- [MEASURE]: `Hood.FB_V_AT_MIN/MAX`; the `Shovel.FB_V_AT_STOW/INSERT`, `DOCK_AXIS_OFFSET_M`, `DEPLOY_STANDOFF_M`,
  `FRONT_SENSOR_TOL_M`, and `PULL_BENCH_PASSED` items (F1); `Gate.SERVO_RATE_RAD_PER_S` and `RELEASE_PHASE_RAD`; the
  S1 and S2 debounce times; `TeleOp.MU`.
- Timing: `LocCpuBudgetTest` failed once under load (4 worktrees building at once) and passed on the rerun.
