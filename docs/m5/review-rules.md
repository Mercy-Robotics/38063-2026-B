# M5 review: rules and robustness

Status: REVIEW, 2026-12-14. Adversarial review of M5 (Superstructure and TeleOp) as staged in the main working tree
(`git diff HEAD`; M2 to M4 are staged in the same tree, and only the M5 files are reviewed here), with
[M5-REPORT.md](M5-REPORT.md) as the claim under test. Lens: house style, holds not toggles, loop budget and zero
allocation, thread safety, the Kinetic roadmap rule, the IO seam, the public-ready rules, and test quality. No code was
edited.

Paths: `M/` = `QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`, `T/` =
`QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/`.

## Re-run results

| Check | Result |
|---|---|
| QueenBee `--offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17) | assemble OK; **1,683 tests, 1 failed, 22 skipped**. The failure is `LocCpuBudgetTest` (p95 44.9 us against the strict 37.5 us limit); re-run alone twice it failed again (43.7 us) with the machine at about 60% load from other runs (minor m4). The first two attempts failed on a locked `FtcRobotController` `classes.jar` (another build in the same tree); the third ran. The skip count matches the report |
| `python tools/guards/check_public.py` | clean (1,346 files), only the known pinned-Kinetic `KineticProject.java` warning |
| `python tools/kinetic/pin.py --check` | matches (tree, log header pin, FieldLab copy); nothing under `QueenBee/.../com/kinetic` is staged |
| `python tools/qbdata/emit.py --check` | 9 generated files match `data/` |
| `docs/design/` | unchanged |
| Private data scan of the staged tree (user paths, user name, the merged library's name) | none |
| Thread safety | M5 adds no thread and no mutable static (`mutable-statics.txt` unchanged in substance); the threaded `ComputeWorker` is not wired yet (M1 below). Nothing to report |
| Holds not toggles | `BindingsTest.PRESS_EXCEPTIONS` is exactly Menu (P9), the two picker presses (6.2.6, user-approved), and the three MANUAL preset steps (P4); `DriverIntent` uses `pressed()` only on those rows and on INIT rows. Clean |

Severity: **blocker** (must fix before commit), **major** (fix before the robot drives or fires with this code, or
before the next milestone builds on it), **minor** (fix when the file is next touched, or record as a deviation). No
blocker was found.

## Major

### M1. The production TeleOps run with no match log and no shot surfaces: AUTO_SCORE and AIM_ASSIST can never fire on the robot
- Evidence: `M/opmodes/TeleOpRunner.java:51` builds the robot with `RobotFactory.teleop(parts, ..., kind, null)`; a null
  base gives `new RobotHooks()` (`M/RobotFactory.java:226`), whose defaults are `InputRecorder.NONE` and
  `ShotSurfaceSource.NONE` (`M/RobotHooks.java:85-86`; the javadoc at `:22-23` says NONE means "no surface, MANUAL preset
  only"). `logging/InputLog` exists but nothing in main code creates it; `ShotSurfaceSource.fromStreams` has no caller.
  So on the robot the default mode (AUTO_SCORE, decision A3) and AIM_ASSIST refuse every shot, the committed
  `assets/queenbee/shot-*.bin` are never read, and no match is recorded, so nothing can be replayed (the IO-and-replay
  pillar of the house style). M5-REPORT.md 2 presents the OpModes as done; 5 lists "the threaded `ComputeWorker`,
  `ShotSurfaceRebuild.Carry`, and `ShotSurfaceSource.fromStreams` in the shells" as not built but never says the
  consequence. The sim and tests pass a full base (`Scenarios.teleopHooks`), so no test sees the gap.
- Fix: in `TeleOpRunner.init` build the base hooks: an `InputLog` recorder, `ShotSurfaceSource.fromStreams` over the
  OpMode's asset manager, the threaded `ComputeWorker` started at INIT, and the static `ShotSurfaceRebuild.Carry` with
  its `mutable-statics.txt` line (M5-PLAN.md 7 step 3). Move the base construction into a pure factory method
  (`RobotFactory.robotBase(opener, logDir)`) and test that its recorder and surface source are not NONE. Until then,
  state the consequence in M5-REPORT.md 2 and 5.

### M2. The INIT screen drops the localization and shot INIT lines and never shows a robot alert
- Evidence: `Robot.initLines` (`M/Robot.java:497-500`: the Pinpoint firmware and CRC, IMU health, tilt, the
  start-assert state, the moved-after-seed warning, and the shot-surface line) has no caller in main code (only
  `T/shot/RobotShotWiringTest.java:271` and `T/sim/InitStatusTest.java:17`); its javadoc says "The OpModes print them
  when they run Robot (M5, M6)". `TeleOpRunner.show` (`M/opmodes/TeleOpRunner.java:84-100`) prints only the
  `DsScreen` text and the health findings. `DsScreen.setSurface` and `setAlert` (`M/telemetry/DsScreen.java:138`,
  `:143`) are never called, so the INIT shot-surface line (M5-PLAN.md 6, the `DsScreen` row) is always empty and line 6
  never shows a robot alert (`Robot.alerts()`), only an assist refusal (`:167`). The gyro line itself is shown
  (`setGyro`), so the AUTO-SPIN "gyro status in INIT" rule is met, but the Pinpoint health and tilt lines that the same
  lessons rely on are not.
- Fix: in `TeleOpRunner.show`, during INIT, append `robot.initLines(sb)` (one reused `StringBuilder`); feed
  `screen.setSurface(...)` from `ShotStep`'s surface line and `screen.setAlert(...)` from the newest raised alert. Add a
  check to `TeleOpScenarioSmokeTest` (or a pure runner test, M1) that the INIT text contains the gyro, Pinpoint, and
  surface lines.

### M3. `JamWatch` turns a slow flywheel spin-up into a JAM, and three of them fault the shooter until the next INIT
- Evidence: `M/superstructure/JamWatch.java:216` sets `armed = ... && !spinningUp && ...`, and `:230` treats
  `slow && !armed` as `JAM_ENC_LOW_POWER` ("a stalled motor at low power cannot trip the bit"). For the flywheel,
  `Superstructure.updateJams` passes command 1.0, the target as the expected speed, and
  `spinningUp = target > 0 && wheel < 0.9 * target` (`M/superstructure/Superstructure.java:490-495`). So whenever the
  wheel stays under `Jam.ENC_FRAC` (0.3) of its target for `Jam.ENC_SEC` (0.25 s) while spinning up, the spin-up mask
  itself makes it an immediate JAM (not even a SUSPECT): a burst starts, and after `maxTries` (3) inside the retry
  window the watch is FAULT, which stops the flywheel for the rest of the match (`Superstructure.java:789`:
  `clear() != FAULT` gates every spin). ARCHITECTURE.md 7.2 masks only C during spin-up; "not armed (low power)" means a
  low command, not a spin-up. The M5-REPORT.md 5 trace ("the flywheel `JamWatch` reports `encoderSuspect` ... during
  spin-up") is this rule firing; it is filed as sim calibration but it is a logic defect that the real robot shares
  (a heavy wheel or a sagging battery is enough). The test hides it: `T/superstructure/JamRedundancyTest.java:145-153`
  (`spinUpIgnoresTheCurrentBit`) feeds the measured speed equal to the expected speed, so a slow spin-up is never tried.
- Fix: keep "low power" as its own predicate (from the command and battery, not `spinningUp`); while `spinningUp`,
  judge E against the expected spin-up speed (the `PowerModel` or `FlywheelSpeed` model at the elapsed time) or mask E
  too for a bounded spin-up time [TUNE] after which E applies again. Add tests: a wheel that reaches 20% at 0.25 s and
  90% at 1.2 s raises no JAM; a wheel held at 0 with full command still JAMs.

### M4. A jam FAULT on the intake or the indexer stops the whole ball path for the match, and the driver's jam holds stop working
- Evidence: `JamWatch.clearing()` is true after FAULT (`M/superstructure/JamWatch.java:385-387`) and `apply` returns 0
  (`:326-334`, `:343-350`); `Superstructure` ORs the intake and indexer watches into one `jamClearing`
  (`Superstructure.java:314`); `IndexMachine` checks `in.jamClearing` before everything else (`IndexMachine.java:269`),
  so it sits in `JAM_CLEAR` with both powers 0, ahead of the driver's `reversing` branch. FAULT clears only in
  `resetForInit`. Result: three jams of the intake roller (for example the same ball wedged at the mouth) end intake,
  staging, and feeding for the rest of the match, the held balls cannot be shot, and the Y, A, and X holds that
  `Bindings` documents as the jam tools ("Indexer backward (jam)", `M/config/Bindings.java` Y row) do nothing exactly
  when there is a jam. The sim trace in M5-REPORT.md 5 cause 2 shows this end state ("the indexer then sits in
  `JAM_CLEAR` for the rest of the match"). No test covers a driver hold after FAULT.
- Fix: let the driver's eject and reverse holds (a hold with the driver present) override a FAULT on that motor and
  clear it after a successful reverse; keep an intake FAULT from blocking indexer staging and feeding (one
  `jamClearing` per motor); add a `JamRedundancyTest`/`IndexMachineTest` case for "FAULT, then Y held: the indexer
  reverses; then released: staging resumes".

### M5. The right pocket is declared EMPTY by any INIT count entry, every loop, for the whole match: the G18 shovel interlock fails open
- Evidence: `M/superstructure/Superstructure.java:258-262` sets `s.pocketRight = EMPTY` whenever
  `req.countEntry >= 0`; `DriverIntent.update` copies `countEntry` into the requests on every loop, PLAY included
  (`M/teleop/DriverIntent.java:125`). Nothing ever sets the right pocket back to UNKNOWN or HELD (the only other writer is
  `SuperState.clear`). So a count entry of 1 to 4 also "proves" the right pocket empty, and after any COLLECT the pocket
  stays EMPTY although the intake may have left a ball there; `pocketsEmpty` and `pocketsKnownEmpty`
  (`Superstructure.java:559`, `:701-702`) then allow SEAT and DRAIN. M5-PLAN.md G18 chose option (a) because it "fails
  closed". The shovel is [VERIFY SHOVEL-v2] and gated by `PULL_BENCH_PASSED` under `MATCH_LOCK`, which limits the risk
  to practice for now.
- Fix: assert EMPTY only from an INIT entry of 0 (or the AUTO hand-off), latch it at START, and set the right pocket
  UNKNOWN the first loop the intake runs forward; add a `ShovelMachineTest` case: count entry 0, COLLECT once, then a
  pull is refused with the pocket line.

### M6. The loop budget and zero-allocation gates never run the M5 wiring
- Evidence: `T/budget/BudgetHarness.java` builds no superstructure or TeleOp program (no `RobotFactory`,
  `teleopHooks`, or `withSuperstructure`), so `CpuBudgetTest`'s rows "Superstructure and clearance (9)" (0.3 ms) and
  "Mechanism controllers (11)" (0.4 ms) (`T/budget/CpuBudgetTest.java:64-66`) time `SuperStep.NONE`; the only M5 change
  there is the assertion that step 11 is "built" (`:165`). `ZeroAllocTest`, `TxBudgetTest`, and `TxMixSyncTest` also run
  without it. `SuperZeroAllocTest` and `TeleOpZeroAllocTest` each run one package on its own rig with plain controllers
  and `KineticPort.NONE`, never `Robot.update` with both wired, and they pass on the best of up to 6 windows, which
  hides periodic allocation. M5-REPORT.md 3 marks CpuBudget, ZeroAlloc, and TxBudget "pass" in the M1-to-M4 row and
  lists the missing pieces only in 5. The production loop (requests, shot sources, superstructure, TeleOp drive,
  mechanism writes and their bulk and slow-write transactions) has no measured CPU, allocation, or transaction figure.
- Fix: add the TeleOp scenarios to `BudgetHarness` on `RobotFactory.teleopHooks` (a busy loop: COLLECT, SCORE with the
  gate turning, the lift moving, an assist driving), run `CpuBudgetTest`, `ZeroAllocTest`
  (`busy-shot-intake-wall`), and `TxBudgetTest` on it, and until then mark rows 9 and 11 "not measured" in the report.

### M7. Thirteen failing match-sim tests are reported as skipped behind a stale gate
- Evidence: `T/sim/teleop/SuperSimGate.java:20` `WIRED = false`; its javadoc (`:5-6`) still says the tests are
  "skipped until CORE phase B wires" the loop. Phase B is wired; with `WIRED = true` 13 cases fail (M5-REPORT.md 5). The
  done-when sim gates of M5-PLAN.md 1.2 (score at least 4 balls, the forced park parks, the EH loss, the gate fault, the
  jam, the FLOWER pull) are therefore unproven, and a JUnit "skipped" reads as "not applicable", not "failing". Two of
  the three named causes are real logic (M3, M4), not sim calibration.
- Fix: replace the assume with an explicit known-failure marker per test (`@Ignore("M5 known failure: <cause>,
  docs/m5/M5-REPORT.md 5")`) or a `KnownFailures` list that CI prints, update the `SuperSimGate` javadoc, and re-run the
  gate after M3 and M4 are fixed; give the fix-before-drive status in the report.

### M8. BRINGUP-TUNING.md is stale, names OpModes that do not exist, and leans on Kinetic pages the user said not to depend on
- Evidence: `docs/m5/BRINGUP-TUNING.md:26`, `:29`, `:32` send the user to "QB Gate Tuning", "QB Turret Tuning", and "QB
  Shovel Tuning", but no tuning shell exists (`M/opmodes/` holds only `QbAuto`, `QbManualTeleOp`, `QbTeleOp`,
  `TeleOpRunner`; M5-REPORT.md 5). `:27`, `:28`, `:30`, `:40-41` still call names "PENDING" that CORE added
  (`TunableNamesTest` PENDING is empty), and `:30` names `Lift.KV_V_PER_IN_S` and `Lift.KA_V_PER_IN_S2`, which were
  renamed to `KV_V_PER_MPS` and `KA_V_PER_MPS2` (`M/config/QbTuning.java:430-432`). Steps 1, 2, 4, 6, and 7 are written
  as steps on Kinetic's current Drive Tuning and Mechanisms pages ("FLYWHEEL goals", "LIFT goals"); the user's Kinetic
  rule is that Queen Bee must not depend on the current Drive Tuning or Mechanisms page steps (Kinetic is redesigning
  every test and tuning page for one person). This is the one-person bring-up order for the 4-week build, so the
  person following it hits missing OpModes at step 3.
- Fix: build the three thin shells under `opmodes/tuning/` (they are bring-up critical; with the G42 `BetaPrompts`
  rule noted as the later home of their stop rule), then rewrite the table: current names, no PENDING, and each
  acceptance stated against the QB program or a QbTuning value, with the Kinetic page named only as "the pinned Kinetic
  mechanism page, whatever its current steps are".

## Minor

### m1. Registry controllers keep their state across OpModes and zero changes (a one-loop velocity kick, and replay divergence)
- Evidence: the live port returns Kinetic's cached `MECHANISM_CONTROLS` instance (`M/kinetic/KineticPortLive.java`
  `mechanismControl`; pinned `com/kinetic/Kinetic.java:1147-1156`), so a second OpMode in the same app process gets the
  previous OpModes' battery filter, `havePos`/`lastPosTicks`, integral, and profile seed. `Turret`, `Lift`, and `Shooter`
  configure the controller in their constructors (`M/subsystems/Turret.java:87-91`, `Lift.java:84-88`,
  `Shooter.java:80-83`) but never call `ctl.stop()`, and `Turret.update` and `Lift.update` feed a position that jumps when
  the zero or offset changes (`Turret.java:190`, re-home `setFromRehome`; `Lift.java:161`, POWER re-zero to POSITION)
  without the `stop()` that Kinetic's javadoc asks for before a re-zero. Kinetic's 16-bit velocity unwrap then adds a
  multiple of 65,536 ticks/s for one loop; with `Turret.KD` 0.0006 that saturates the turret for one loop at the first
  RUNNING loop (turret powers are sent at k = 1) after the INIT confirm moved the turret by hand, and after a re-home.
  Replay and the sim get fresh controllers (`KineticPort` default), so a robot log of a second OpMode does not replay bit
  for bit.
- Fix: call `ctl.stop()` in each subsystem constructor and on every zero or offset change; add a test with a reused
  controller whose last position is far from the new one.

### m2. Gamepad reads outside `Bindings.Reader`, the declared only reader
- Evidence: `M/teleop/DriverIntent.java:189-197` (`handsOff`) reads `in.gamepad.leftX/leftY/rightX/rightY[0]` raw:
  no `connected` check, no NaN clamp, gamepad 2 ignored. `M/check/GateTuningProgram.java:54-69`,
  `TurretTuningProgram.java:38-39`, and `ShovelTuningProgram.java:73-75` read `g.buttons[]` directly, so a disconnected
  pad's stale bits are not cleared the way the Reader clears them. No architecture test enforces the rule
  (`T/arch/OpModeShellTest.java:29` checks only the shells).
- Fix: add `Reader.sticksCentered(pad, tol)` and a buttons accessor that zeroes a disconnected pad; use them in both
  places; add an `ArchitectureTest` rule that only `config/Bindings`, `io/`, `logging/`, and `drive/SticksDrive` touch
  `GamepadInputs` fields.

### m3. Tunable-like literals outside the one constants class
- Evidence: the hood range-latch band `Math.toRadians(3.0)` marked [TUNE] in a comment
  (`M/superstructure/Superstructure.java`, `updateRanges`), the flywheel reverse `-0.5` [est]
  (`Superstructure.java:787`), `TeleOpProgram.DRAIN_FIT_S`, `GO_PARK_S`, `GO_PARK_LEFT_S` (`M/teleop/TeleOpProgram.java:45-49`),
  and the hard-coded `DISABLE_` list in `M/telemetry/DsScreen.java:110-111`, which drifts from `QbTuning.Pit` when a
  switch is added. The house style is one constants class with MEASURE/VERIFY/TUNE marks; M5-REPORT.md 4 lists some of
  these as [TUNE] or [est], but they cannot be tuned.
- Fix: move them into `QbTuning` (or `FINAL` with a reason), and build the `DISABLE_` list from the `Pit` class's fields
  at construction.

### m4. `LocCpuBudgetTest` fails the default strict run on a loaded machine
- Evidence: this review's full run and two solo runs: p95 44.9 and 43.7 us against 37.5 us (`T/budget/LocCpuBudgetTest.java:52`),
  with other runs loading the CPU. M5-REPORT.md 1 says every test passes. Known since the M3 review (finding 10); not an
  M5 regression.
- Fix: default local runs to `qb.timing=ci` and keep `strict` for the CI job, or report the timing gates separately.

### m5. Duplicate and stale handoff files
- Evidence: `docs/m5/handoffs-teleop.md` is byte-identical to `handoffs-m5-teleop.md`; `handoffs-sim.md` is a 4-line
  pointer; `handoffs-super.md` and `handoffs-m5-super.md` differ. They name dangling snapshot commits.
- Fix: keep one handoff file per package (the `handoffs-m5-*` names, as M5-PLAN.md 8 lists `handoffs-<pkg>.md`) and
  mark the applied items.

### m6. Small allocations in paths documented as allocation-free
- Evidence: `M/teleop/StartChoice.java:39` `Option.values()` per RT press (javadoc: "Pure, allocation-free");
  `M/opmodes/TeleOpRunner.java:92` `screen.text().toString()` and `M/core/HealthReport.java:33` string concatenation per
  finding, 5 times a second in INIT.
- Fix: a static `OPTIONS` array; pass the `CharSequence` or cache each finding's line once.

### m7. Dead reset APIs that would not reset everything
- Evidence: `Superstructure.reset` and `TeleOpProgram.reset` have no caller (each OpMode builds new objects).
  `Superstructure.reset` does not reset `zero`, `degraded`, `fire`, `gate`, `clamp`, `ranges`, or `wheelOverride`, so a
  future reuse would carry a stale turret zero and range latches into a new OpMode.
- Fix: delete both, or complete them and test "reset equals new".

### m8. The INIT confirm takes the tilt level reference without a stillness check
- Evidence: `M/localization/LocalizationStep.java:177-180` and `:188-191` call `tilt.setLevelReference(imu.pitch,
  imu.roll)` on the confirm loop, while the gyro zero waits for a still second (`GyroGuard`). The confirm requires hands
  off the sticks, not a still robot (a robot being set down or pushed). The AUTO-SPIN lesson "only when still" is
  applied to the gyro, not to the tilt reference that `TiltWatch` judges against all match.
- Fix: take the level reference on the same still second the gyro guard uses.

## Checked and clean

- Holds not toggles: the press exceptions are exactly the approved ones and `BindingsTest` locks the list; mode changes
  are 1 s holds whose edge test (`Bindings.Reader.fired`, `M/config/Bindings.java:682-702`) does not bounce between MANUAL and back on one
  long hold.
- INIT moves nothing: `Robot.stepWrite` writes no mechanism IO outside RUNNING and STOPPED (`M/Robot.java:643-676`);
  `Mechanisms.enabled` is false in INIT; staggered enables kept.
- Kinetic: the pinned copy is untouched; `KineticSetup.controls` declares labels only on a mode change
  (`TeleOpProgram.labels` returns null otherwise); `KineticPortLive.estimator` sends only outside competition mode; the
  shells call `competitionMode(true)` before building the robot and `Kinetic.loop()` last.
- IO seam: no SDK or Android import outside `io/hardware`, `opmodes`, and `kinetic`; subsystems take their controllers
  through `KineticPort.mechanismControl` (G22).
- Public-ready: the guard is clean, no private data, no field-CAD number, no link into the local endgame-flower folder.
