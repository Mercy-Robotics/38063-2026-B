# M0 handoffs: PKG-RELAYOUT

BASE: `504f5a96ec4704fa9ecd109683e6921b403f8240` (a `git stash create` commit of `main` at `4c411a8` plus the staged,
uncommitted design-docs work of 2026-12-13). Worktree: `code/.worktrees/m0-relayout` (detached at BASE). Take the
package with `git diff --cached --binary 504f5a96ec4704fa9ecd109683e6921b403f8240`. Nothing is committed.

Result in the worktree: `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` passes, 181 tests
in 26 classes, 0 failures, 1 skipped (`KineticManifestTest.fieldLabPinMatches`, no FieldLab until M2): the 151 moved
skeleton tests in 21 classes, 26 new `arch` tests (`ArchitectureTest` 14, `PortMapTest` 4, `MatchOpModeCompetitionTest`
5, `MatchDefaultsTest` 3), and BASE's `KineticManifestTest` 4. No file remains under `teamcode/queenbee/`. The Kinetic
copy is untouched. A mutation check (a `Math.sin` in `math/`, `competitionMode(false)` in `QbAuto`, a REPLACE class
without `retireIn`) fails the matching `arch` tests.

## What was done

- 65 main classes moved to their PORT-MAP.md section 4 homes under their skeleton names (M0-PLAN.md 3.2), each with
  `@PortedFrom("skeleton:<old path>")`; the REPLACE classes kept for a kept class or test carry `retireIn`. Edits in
  moved code are mechanical only: package and import lines, `QueenBeeConstants` to `QbTuning`, `Math` transcendental
  calls to `StrictMath` (about 100 calls in 13 classes), the turret axis read (below), and stale comment pointers to
  deleted classes. No exact-equality assert moved with the `StrictMath` swap, so no test was changed.
- `config/QbTuning` written from `QueenBeeConstants`: same nested class and field names and values; 189 tunables, each
  with `@KineticTunable` (label, units, a range containing the default, a description with a direction word,
  `whileRunning = false` for limits, servo maps, signs, and on/off flags) and a TUNE, VERIFY, or MEASURE mark; 35
  `static final` fields as literals with FINAL or VERIFY marks; 111 fields that only deleted classes read removed
  (readable at `dbced1d`). `Lift.UP_MM = SOFT_MAX_MM` became the literal `146.0` (plain-literal rule; same value).
- `AimSolver.TURRET_X_IN`, `TURRET_Y_IN` became `QbTuning.Turret.AXIS_X_IN`, `AXIS_Y_IN` (`static final`, VERIFY);
  `AimSolver` and `LimelightGeometry` read them there.
- New: `core/PortedFrom`, `config/MatchLock` (`MATCH_LOCK = false`), `kinetic/KineticSetup` (from `DashboardSetup`:
  `@OnCreateEventLoop` hook plus an idempotent `once()` that calls `Kinetic.tunables(QbTuning.class)`, never throws),
  `opmodes/QbTeleOp` and `opmodes/QbAuto` (M0 shells), `QueenBee/README.md` (rewritten, no local paths).
- New tests: `arch/ArchitectureTest` (the 11 rules of M0-PLAN.md 5.3, plus three self-tests that the scanners catch bad
  code), `arch/PortMapTest` (provenance against PORT-MAP.md section 4), `arch/MatchOpModeCompetitionTest` (source-scan
  form, N6), `arch/MatchDefaultsTest` (T2 source-scan half, reflection over every main class), the allowlist
  `src/test/resources/arch/mutable-statics.txt`, and the shared helper `arch/SourceScan`.
- Deleted: every file under `teamcode/queenbee/` (main and test), including `config/PortDocsTest` (its 13 checks are
  PKG-CONFIG's `PortsTest`) and the three retired tests below.

## Retired tests (the main session's own commit, M0-PLAN.md 3.1 rule 6)

- `logic/flower/FlowerToolTest` (16): the swing-rake FLOWER tool is retired; FLOWER shovel v2 (FLOWER only, never a floor
  scoop) replaces it, and `ShovelMachineTest` is new in M5.
- `logic/shooter/ShotTableTest` (7): the physics shot solver replaces the table (M4); the skeleton's rows are design
  estimates, not measurements, so no check fixture is made from them (N15).
- `logic/lift/LiftHomingTest` (8): homing in INIT is not allowed; `LiftRezeroTest` (after START only) comes with
  `LiftMachine` in M5.

## Handoffs (one line per item)

- `config/QbTuning.java` needs the CAD-geometry finals aliased to `QbConfig` (M0-PLAN.md 7): `Robot.WIDTH_MM`,
  `LENGTH_MM`, `FRONT_EXTENT_MM`; `Turret.AXIS_X_IN`, `AXIS_Y_IN`, `COUNTS_PER_REV`, `HARD_LIMIT_DEG`,
  `HOME_STOP_OFFSET_DEG`; `Hood.MIN_DEG`, `MAX_DEG`, `SOFT_MIN_DEG`, `SOFT_MAX_DEG` (45.5 and 79.5 to 46 and 79),
  `STOW_DEG`; `Lift.TRAVEL_MM`, `SOFT_MIN_MM`, `SOFT_MAX_MM` (0 and 146 to the interim 2 and 148, CONFLICT); the servo
  soft limits if the manifest has them — because INTEGRATE owns the aliasing.
- `config/QbTuning.java` needs `Lift.DOWN_MM` and `UP_MM` ranges (now 0 to 146, the old `SOFT_MAX_MM`) and the
  `UP_MM` default to follow the aliased lift soft limits — because `TuningCeilingsTest` requires lift tunables inside the
  config's limits.
- `config/QbTuning.java` and `drive/AccelLimiterTest.java` need the `DriveAccel` caps lowered: the skeleton defaults
  (0.45 g lift down, 0.36 g lift up, braking the same) are above the user's ceilings 0.328 g and 0.284 g (CONFIG-GEN.md
  10.2), and `AccelLimiterTest` hard-codes 0.45 and 0.36 — because M0 moves without value changes and
  `TuningCeilingsTest` (INTEGRATE) will fail on them.
- `kinetic/KineticSetup.java` needs `Kinetic.setFieldFrame("pedro")` and `Kinetic.setRobotExtents(...)` from
  `QbConfig.Size.EXTENT_*_M` in inches inside `once()` — because the extents need the generated config (M0-PLAN.md 6,
  INTEGRATE step 3).
- `config/RobotGeometry.java`, `game/FieldFrames.java`, `config/generated/*` (PKG-CONFIG) need `StrictMath` instead of
  `Math.sin`, `cos`, `atan2`, `hypot`, `pow` and the like, no `HashMap`/`HashSet`, no clock or unseeded random, no
  non-final statics, and (generated) `java.*` imports only — because `ArchitectureTest.bannedCalls`, `pureImports`,
  `generatedIsPlain`, and `MatchDefaultsTest` scan the merged tree (`config` and `game` are pure packages).
- `docs/m0/M0-NOTES.md` needs this file folded in — because the packages never edit it.

## Design gaps and choices

- Rule 2 cases found by the compile before deletion (M0-PLAN.md 3.2 said delete): `logic/auto/RouteRunner` and
  `AutoActions` are used by `RouteCatalogTest`, so they moved to `auto/exec/` with `retireIn = "M6"`;
  `logic/turret/TurretController` is used by `TurretHoming`, `TurretHomingTest`, and `TurretWrapTest`, so it moved to
  `subsystems/TurretController` with `retireIn = "M5"`; `logic/shooter/ShotTable` is used by `ShotSelector`, so it moved
  to `shot/ShotTable` with `retireIn = "M4"`. `ShotTableTest` is still retired as rule 6 says, so `ShotTable` has no test
  of its own until M4 removes it [VERIFY with the user: restoring the 7 cases would keep it covered].
- `logic/auto/RouteCatalog` (PORT-MAP fate "REPLACE content, keep role") carries `retireIn = "M6"`, because
  `PortMapTest` treats every REPLACE fate alike.
- M0-PLAN.md 3.3 removes fields only deleted classes read, yet section 7 expects INTEGRATE to alias the mass cap
  (`Robot.MASS_LIMIT_KG` 17.1 to 20.0) and the Y pod offset (`Drive.PINPOINT_Y_POD_OFFSET_MM` -168 to -195): both were
  removed as unused, so there is nothing to alias; their M1 consumers read `QbConfig` directly.
- KINETIC-PLAN.md 5 says Queen Bee adds no SDK hook of its own and calls `KineticSetup.once()` from `Robot.create()`;
  M0-PLAN.md 3.2 asks for `@OnCreateEventLoop`. Both are done: the hook and the two shells call the idempotent
  `once()`. M1 can drop the hook once `Robot.create()` exists [VERIFY that registering tunables from an
  `@OnCreateEventLoop` hook is safe whatever order Kinetic's own `KineticHooks` run in; the call is no-throw and wrapped].
- Geometry kept tunable: `Wall.*_X_MM`/`*_Y_MM`, `Vision.CAMERA_*`, `Lift.TICKS_PER_MM`,
  `Turret.SHOT_FORWARD_AT_ZERO_DEG`, and `Sensors.AXON_VOLTS_FULL` are geometry or one-time measurements (CONFIG-GEN.md
  10.1 puts them in `QbConfig` or `measured.json`) but were tunable in the skeleton. M0 keeps them tunable with
  `whileRunning = false` and VERIFY (move, not adapt; M0-PLAN.md 7.4 forbids aliasing a tunable); they move when
  `WallUpdate` and `CameraChain` adapt (M3).
- `ArchitectureTest.bannedCalls` also covers the `pure*` packages (`subsystems`, `drive`): ARCHITECTURE.md 4 defines
  `pure*` as pure except one named seam, and the moved code already passes.
- `ArchitectureTest.pureImports` allows only `com.kinetic.KineticTunable` from Kinetic in pure packages (the list is in
  `PURE_KINETIC`). M3's `QbLocalizer`, which ARCHITECTURE.md 4 puts in pure `localization` and which uses
  `KineticPoseEstimator`, needs a reviewed entry or a seam.
- `ArchitectureTest.kineticAuto` is strict in M0 (no reference anywhere); the KB-55 `opmodes/beta/QbBeta_55_*`
  exception of TEST-PLAN.md 4.1 is added with those classes.
- `ArchitectureTest.ioTriplets` (vacuous in M0) reads "sim version" as a class named `<X>IOSim` under the test `sim/`
  package and "replay support" as an `io/replay` class that names `<X>IO`; M1 may sharpen both.
- `MatchDefaultsTest` allowlist: `kinetic.KineticSetup#done` (process latch), the 30 mutable statics of the skeleton's
  `config/Controls` (written by no code; replaced by `Bindings` in M5), and `superstructure.IntakeLogic#WEBCAM_GUARD_OVERRIDES_DRIVER`
  (moves into `QbTuning` when `IntakeLogic` adapts).
- `arch/SourceScan.java` (a shared test helper) is not in M0-PLAN.md 6's file list; it sits in the `arch` test package
  next to the four planned tests.
- The handoff file is named `handoffs-m0-relayout.md` (the task's name); M0-PLAN.md 0 calls it `handoffs-relayout.md`.
- `QbTuning.Flower` keeps only the retired swing-rake values that `core/SoftLimits` and `localization/ContactAnchors`
  still read, marked [WAIT SHOVEL-SPEC-v2]; `proposal/h/shovel-v2/SHOVEL-SPEC-v2.md` did not exist during this run, so no
  shovel value or `ShovelIO` code was written (the shovel is FLOWER only, never a floor scoop).
- `research/auto-spin/AUTO-SPIN.md` exists but has no "Verification" section, so no item was applied. Its section 6
  Queen Bee items (`GyroStillCheck`, `PinpointSetup`) are M1 and M3 scope and touch no M0 file; the M0 shells set no
  start pose and move nothing in INIT.

## [VERIFY]

- Kinetic's Write to code on the multi-line `double[][]` initializers (`Shooter.SHOT_TABLE*`, `Wall.TRANSPARENT_ZONES_IN`)
  and how a `@KineticTunable` range applies to array elements; check with the Kinetic session or on the robot.
- `@Autonomous(preselectTeleOp = "QB TeleOp")` names the TeleOp by its Driver Station name; keep both names in step.
- Every VERIFY-marked `QbTuning` value (46) stays unverified until the CAD approval and the bench.
