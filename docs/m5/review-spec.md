# M5 review: correctness against the design

Scope: the uncommitted M5 tree (staged and unstaged, new files) and `docs/m5/M5-REPORT.md`, read against
`docs/design/` (ARCHITECTURE.md 7.2, 10, 12, 22; PORT-MAP.md 6; LOCALIZATION.md 8), `docs/m5/M5-PLAN.md` 1, and the
user's decisions. Lens: every done-when test exists, means something, and passes; behavior matches the spec; logic,
unit, frame, and sign errors; races; missing failure handling. No code was edited.

Paths below are relative to `QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` unless they start with
`docs/` or `QueenBee/`.

## Re-run

- `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17), run twice: **1,683 tests,
  1 failed, 22 skipped.** The failure both times was `budget/LocCpuBudgetTest.stepFiveStaysInsideTheFusionBudget`
  (p95 39.6 us and then 39.5 us, against a 37.5 us limit), with other Gradle builds running on the machine. The first
  run also hit a `FileSystemException` in `:FtcRobotController:bundleLibRuntimeToJarDebug`, from a concurrent build in
  the same project directory. The second run's assemble was clean.
- `python tools/guards/check_public.py`: clean (1,346 files), plus the one known pinned-Kinetic warning.
  `emit.py --check`: 9 files match. `pin.py --check`: matches.
- The 13 gated sim tests are skipped (`SuperSimGate.WIRED = false`).

## Findings

| # | Severity | Problem |
|---|---|---|
| 1 | blocker | The INIT ball-count entry is re-applied on every PLAY loop, so the count is reset every loop |
| 2 | blocker | AUTO_SCORE never fires by itself (it fires only while RT is held) |
| 3 | blocker | Done-when gates not met: the sim TeleOp match, the EH-loss sim test, and `TxBudgetTest` for every superstructure state |
| 4 | major | `JamWatch` calls a normal spin-up or start-up a JAM: the inrush and spin-up masks make it E-only at once |
| 5 | major | A dip-only shot (S2 missed the edge) is counted as fired but never leaves the queue |
| 6 | major | The right pocket is set EMPTY from the INIT entry and never invalidated |
| 7 | major | The clearance clamps fail open on an unknown turret angle (NaN is replaced by 0) |
| 8 | major | The TeleOp field-centric frame ignores the alliance and the driver-heading view |
| 9 | major | The G404 0:00.3 "every output 0" cut reaches the drive only, not the mechanisms |
| 10 | major | The lift and flywheel `JamWatch` results are never applied (no burst; the lift has no fault stop) |
| 11 | minor | `TurretRehome` VERIFY and the trusted seek are never fed (the tag residual and the estimated angle are always NaN) |
| 12 | minor | `GateCrank.halt()` reports a half-turned crank as `closed()`, and `FireMachine` can stay in FEED_ONE |
| 13 | minor | The interlock facts read last loop's dock and standoff values |
| 14 | minor | Planned M5 test classes are missing |
| 15 | minor | The wall-clock CPU budget tests fail under machine load, so the gate is flaky |
| 16 | minor | Four shovel values lack the `[VERIFY SHOVEL-v2]` mark |

### 1. The INIT count entry is re-applied on every PLAY loop (blocker)

**Evidence.**
- `teleop/DriverIntent.java:125` writes `out.countEntry = countEntry;` on every loop and in every phase. `countEntry`
  is reset only in `reset()` (line 101), so after START it keeps the INIT value. `Robot.stepIntent` clears `Requests`
  first (`Robot.java:525`), but DriverIntent sets the value again.
- `superstructure/IndexMachine.java:161-166`: when `countEntry >= 0`, `s.queue.fillUnknown(countEntry)` clears the
  queue, refills it, and sets `heldCount`.

**Impact.** Once a count is entered in INIT, every PLAY loop resets the queue to that number. S1 passes and S2 shot
edges are undone on the next loop:
- G407: the 4-held stop never latches.
- The FLOWER "empty robot" check and the AIM `held` flag follow the INIT number, not the real count.
- With an entry of 0, the aim never tracks in HOLD.
- `Superstructure.java:259-262` also forces `pocketRight = EMPTY` on every loop (see 6).

**Fix.** Send the entry once: only while `phase == INIT`, or as a one-shot on the START loop. After START, send
`Requests.NO_COUNT_ENTRY`. Add a test: enter a count in INIT, START, collect one ball through S1, and check that
`heldCount` is the entry plus 1 on the following loops.

### 2. AUTO_SCORE never fires by itself (blocker)

**Evidence.**
- `teleop/DriverIntent.java:325-330`: in AUTO_SCORE, `fireAsked = true` and `fireMode = AUTO_SCORE` on every loop.
  The SCORE goal is asked only while RT is held. Otherwise the goal is the default HOLD or IDLE (line 271).
- `superstructure/Superstructure.java:627-628`: `shotGoal = g == SCORE || g == MANUAL`, and
  `f.fireAsked = req.fireAsked && shotGoal && aim.ready()`.

So with HOLD, nothing is ever fed. ARCHITECTURE.md 10.1 says SCORE is "Automatic in AUTO_SCORE", and PORT-MAP.md 6.2
says AUTO_SCORE is the default mode, where "the robot fires on its own when the fire gate passes".
`teleop/AutoScoreTest` checks only `Requests.fireAsked`, and no test joins the two packages. The gated sim match
would have caught this.

**Fix.** Either:
- in `Superstructure.fillFire` and `fillAim`, treat `req.fireAsked && req.fireMode == FireMode.AUTO_SCORE` as a shot
  goal while the goal is HOLD (and not in IDLE, EJECT, PARK, or FLOWER); or
- have DriverIntent ask `Goal.SCORE` from `Source.ASSIST` while the robot holds balls in AUTO_SCORE.

Add a Robot-level test: AUTO_SCORE, a ball staged, the aim READY, and the gate permitting, with no buttons pressed,
gives one feed.

### 3. Done-when gates not met (blocker for closing M5)

ARCHITECTURE.md 22 (M5 row) and M5-PLAN.md 1.2 and 1.3 require these. The current state:
- **A sim TeleOp match that scores with SimDriver:** `TeleOpMatchSimTest` is skipped (`sim/teleop/SuperSimGate.java:20`,
  `WIRED = false`). M5-REPORT 5 says it fails when on.
- **The EH-loss sim test:** `EhLossSimTest` is skipped.
- **`TxBudgetTest` for every superstructure state:** `budget/TxBudgetTest` has one test (line 50) and none of the
  BUSY, COLLECT, FLOWER_DOCK, PARK, EH_LOST, or TURRET_REHOME cases. `SuperStateTxSweepTest` does not exist.
- `ForcedParkSimTest`, `GateFaultSimTest`, `JamSimTest`, and `FlowerPullSimTest` (1.2) are also skipped.

M5-REPORT 5 blames the sim failures on sim calibration. Findings 2, 4, and 1 are code bugs that alone would stop a sim
match from scoring: no auto fire, the intake JamWatch faulting at about 1.5 s into COLLECT, and a count reset every
loop. So the "calibration only" diagnosis is not supported.

**Fix.** Fix 1, 2, and 4. Then turn the gate on, give the TeleOp scenarios a sim tag fix (open decision 3 in the
report), and add the TxBudget superstructure cases. M5 should not be called done until these pass.

### 4. `JamWatch` calls a normal spin-up or start-up a JAM (major)

**Evidence.** `superstructure/JamWatch.java:216-217` folds the inrush mask (`tS >= ignoreUntilS`), the spin-up mask
(`!spinningUp`), and `curIgnored` into `armed`. Line 230 then makes `slow && !armed` an immediate `JAM`
(`JAM_ENC_LOW_POWER`).

ARCHITECTURE.md 7.2 gives the "slow, not armed = JAM by E" row only for low power, where the command "cannot trip
the bit". The masks are meant to *ignore C*, not to promote E. So:
- **Flywheel** (`Superstructure.java:493-495`): the expected speed is the full target from the first loop, and
  `spinningUp` is true below 90%. A wheel still under 30% of the target after `encS` (0.25 s) is a JAM at once. Three
  of these in the retry window give `Clear.FAULT`. `Superstructure.java:788-789` then stops the shooter
  (`spin(0)`) until the next INIT.
- **Intake and indexer from rest:** `ignoreAfterStepS` (0.3 s) is longer than `encS` (0.25 s). Any roller not at 30%
  of free speed by 0.25 s, which is likely with a ball in it, is a JAM at once. A reverse burst follows. The retry
  after the burst is another step, and so another unmasked E-only JAM. This matches the M5-REPORT 5 symptom: the
  intake faults about 1.5 s into COLLECT after three tries.
- After `OVERCURRENT_STUCK`, every slow episode is also an immediate JAM, not SUSPECT, then a JAM at 0.75 s.

`JamRedundancyTest.inrushAfterAPowerStepIsMasked` and `spinUpIgnoresTheCurrentBit` feed the encoder at full speed, so
they never test a slow encoder inside a mask.

**Fix.**
- Compute `lowPower = |cmd| * V/12 * stall < armRatio * alertA` apart from the masks. The JAM_ENC_LOW_POWER row is
  `slow && lowPower`; a masked C gives `SUSPECT_ENC` (escalating at `encOnlyEscalateS`).
- Mask E too while the flywheel spins up (or compare against a ramped expected speed), and for `ignoreAfterStepS`
  after a step from rest.
- Add tests: a slow encoder inside each mask is not a JAM, and a flywheel spin-up over 1 s at 30% per 0.5 s raises
  nothing.

### 5. A dip-only shot never leaves the queue (major)

**Evidence.**
- `superstructure/FireMachine.java:161-167` counts a shot by the wheel dip alone (`firedByDipOnly`, `launchCount++`).
  Its javadoc (lines 308-311) says "the index machine removes the head".
- `firedByDipOnly()` has no caller (grep). `IndexMachine.update` removes a ball only on `s2Falling && feeding`
  (`IndexMachine.java:217-225`).
- The same happens when `GateCrank` finishes a timed-out turn with `!ballStaged` and no edge (`GateCrank.java`
  FINISH_SLOW).

**Impact.**
- `heldCount` keeps a phantom ball. STAGING runs the indexer for `stageTimeoutS`, then HOLDING forever.
- The intake stops early at a false 4 (or 3) held.
- FLOWER pulls are refused (not empty).
- Under `S2_FAULT`, the ARCHITECTURE.md 7.2 fallback ("the count falls back to S1 passes and wheel dips") is not
  implemented: no shot ever lowers the count.

**Fix.** Pass `fire.firedByDipOnly()` (and the S2-fault mode) into `IndexMachine.In`, and remove the head when it is
set. Order the calls so the event is consumed on the same or the next loop. Add a test: a dip with no S2 edge lowers
`heldCount` by 1, and under S2_FAULT a volley of 3 ends at 0.

### 6. The right pocket is set EMPTY from the INIT entry and never invalidated (major)

**Evidence.** `superstructure/Superstructure.java:259-262` sets `s.pocketRight = EMPTY` whenever `req.countEntry >= 0`.
Nothing ever sets it back to UNKNOWN or HELD. Until finding 1 is fixed, this runs every loop. After the fix, it stays
EMPTY from INIT for the whole match.

`ShovelMachine` uses `pocketsKnownEmpty` (`Superstructure.java:702`), and `Interlocks.Facts.pocketsEmpty` (line 559),
for the empty-robot rule. G407 (transitive CONTROL) is a rule foul.

**Fix.** Set `pocketRight` to UNKNOWN on the first intake-forward loop after START, and on any S1 pass. Make it EMPTY
again only by a positive check: the purge rule, or a driver confirm. Test: after COLLECT runs, a FLOWER pull is
refused until the pocket is known empty.

### 7. The clearance clamps fail open on an unknown turret angle (major; latent until the CAD grid, CG4)

**Evidence.**
- `superstructure/Superstructure.java:797`: `clampHood(..., Double.isNaN(turretNow) ? 0.0 : turretNow, ...)`.
- `Superstructure.java:826`: `guardShovel` uses `tNow = 0.0` when the turret is unknown.

ARCHITECTURE.md 10.5 and the `ClearanceClamp` javadoc say a NaN or infinite position "returns NaN" (hold), and
"table walks fail closed". Before the INIT confirm, the turret stands on the -200 deg stop, yet the clamp checks
0 deg. The interim map has no turret rule, so nothing fails today. Once the CAD grid adds "turret kept out of cells
that cross the shovel" (10.4), a shovel deploy or a hood move can be allowed with the turret in a crossing cell.

**Fix.** Pass the NaN through. `clampHood` and `shovelAllowed` already return NaN or false, so the hood and shovel
hold. Or check the whole turret range (every turret cell) when the angle is unknown. Add a `ClearanceClampTest` case
with a turret-dependent fixture map.

### 8. The field-centric frame ignores the alliance and the driver-heading view (major)

**Evidence.**
- `teleop/TeleOpDrive.java:45`, `70`, `85`, `128`: `frameOffsetRad` starts at 0 for both alliances, and the drive
  frame is `s.headingRad - frameOffsetRad`. For BLUE (the half-turn flip, `FieldFrames.flip`), field +x points at
  the blue drivers. Until someone holds View, "stick forward" drives the robot toward its own drivers. A START PLACE
  seed for BLUE (heading pi) gives the same inverted result.
- `s.headingRad` is the fused best pose, which tag updates correct. LOCALIZATION.md 8.8 and kinetic-requests F9 say
  "the driver's field-centric heading never changes from vision". LOCALIZATION.md 6.4 says it switches to the IMU
  on `HEADING_DISAGREE`. M3 built that view as `PoseViews.driverHeadingRad()` (`localization/PoseViews.java:124`),
  but nothing in TeleOp reads it.
- PORT-MAP.md F19 names `FieldCentricHeadingTest`. It does not exist.

**Fix.**
- Start `frameOffsetRad` at 0 for RED and pi for BLUE, from the INIT alliance (PORT-MAP F19's AUTO hand-off sets it in
  M6).
- Drive from the M3 driver heading view (publish it in `PoseState`), not `s.headingRad`.
- Add `FieldCentricHeadingTest`: BLUE stick forward is field -x; a tag correction does not rotate the drive.

### 9. The G404 0:00.3 cut reaches the drive only (major)

**Evidence.**
- `teleop/ForcedPark.java:504-505`: `outputsCut` is used only by `TeleOpDrive` (line 80) and by `DriverIntent` (line
  203), which then asks IDLE and HOLD FIRE.
- In `superstructure/Superstructure.java:370`, `mech.enabled` drops only on `rules.stopAll()`. `RuleGuards.java:108`
  sets that at `timeLeft <= 0`, by the robot's own clock.
- Under IDLE with balls held, `AimMachine` keeps TRACKING (the aim wants `held || scoreAsked`,
  `AimMachine.java:135`). So the turret moves, and the flywheel and lift hold, until the robot clock's 0:00.

M5-PLAN 1.1 `ForcedParkTest` and DriverIntent's javadoc say "every output 0 at 0:00.3", because of the robot-clock
lag (ARCHITECTURE.md 10.4, Match phase).

**Fix.** Disable the mechanisms when `rules.g404()` holds in TeleOp's last `END_STOP_MARGIN_S` (or pass
`outputsCut` in through `Requests`). Then `mech.enabled = false`, and the turret, wheel, lift, and rollers go to 0.
Add a test: at 0:00.3, every mechanism output is 0.

### 10. The lift and flywheel `JamWatch` results are never applied (major)

**Evidence.** `superstructure/Superstructure.java:851-852` applies only the intake and indexer watches
(`apply(t, power)`).
- The lift watch (lines 486-489) feeds only `SuperState.jam`, which nothing reads except the log copy (grep for
  `.jam[`). It gets no reverse burst, no OVERLOAD cap, and no JAM_FAULT stop.
- The flywheel watch gets no OVERLOAD cap and no burst. Only its FAULT stops it (line 789).

ARCHITECTURE.md 7.2 lists all four EH motors under JAM → "short reverse burst, retry, fault after 3 tries". A lift
stalled at a nonzero command keeps that command.

**Fix.** Route `jams[LIFT].apply` into the lift power, or at least on JAM_FAULT hold the lift at 0 power and refuse
lift goals. Apply the OVERLOAD cap to the flywheel. Note that the lift's position hold must not read as "slow" (see
4): exclude a holding lift (within `atTolM`) from E.

### 11. `TurretRehome` VERIFY and the trusted seek are never fed (minor)

`superstructure/Superstructure.java:450` sets `estAngleRad = NaN`, and line 459 sets `tagResidualRad = NaN`, on every
loop. So:
- VERIFY never checks the tag residual. `REHOME_MISMATCH` (TEST-PLAN 4.10, M5-PLAN `TurretRehomeTest`) cannot happen
  in the robot.
- Every seek is the untrusted slow seek over 400 deg (`TurretRehome.java` `startTry`).

`TurretRehomeTest` passes on the class alone. **Fix:** feed the last-valid-zero estimate, and the localizer's
turret-tag residual (or note it as M6 work in the report).

### 12. `GateCrank.halt()` reports a half-turned crank as closed (minor)

- `superstructure/GateCrank.java:273` `halt()` sets IDLE mid-turn (the phase is kept). `closed()` (line 318) is
  `state == IDLE`, so `TurretRehome`'s `shotPending` check (`Superstructure.java:452-453`) sees a closed gate with the
  finger half open.
- `Superstructure.java:371-373` halts the gate whenever `mech.enabled` is false, for example on `degraded.fatal()`.
  `FireMachine` is aborted only on `rules.stopAll()` (line 351). A FATAL mid-feed leaves `FireMachine` in FEED_ONE with
  no turn running and no timeout.

**Fix.** Make `closed()` require the phase at 0 (or `phaseKnown` with phase 0). Abort `FireMachine` whenever the gate
is halted.

### 13. The interlock facts read last loop's dock values (minor)

`superstructure/Superstructure.java:556-558` fills `facts.deployStandoff`, `sweepClear`, and `dockAligned` from
`shovelArgs`, which `fillShovel` (line 361) fills later in the same loop. The interlocks therefore see last loop's
dock facts and driver sweep check. **Fix:** fill the dock part of `shovelArgs` before `fillFacts`.

### 14. Planned M5 test classes are missing (minor; the report lists most)

These do not exist:
- `RobotSuperWiringTest`, `InitNoMotionTest`, and `ShotInputsFromSuperTest` (M5-PLAN 1.1, CORE B);
- `SuperStateTxSweepTest` (1.3);
- `FieldCentricHeadingTest` (PORT-MAP F19);
- `ReleaseConfirmTest` (ARCHITECTURE.md 10.2, priority B).

`TeleOpScenarioSmokeTest.theProductionWiringRunsInTheLoop` covers part of the first three. It did not catch 1 or 2.
**Fix:** add them, with 1, 2, 5, and 9 as cases.

### 15. The wall-clock CPU budget tests are flaky under load (minor)

`budget/LocCpuBudgetTest.java:52` failed on both re-runs (p95 about 39.5 us against 37.5 us) while other builds ran.
The report says the same. A required unit gate that fails on load is not a reliable done-when gate. **Fix:** move the
wall-clock budgets to a separate, serial CI job (or retry with a load check). Keep the op-count tests in the unit
gate.

### 16. Four shovel values lack the `[VERIFY SHOVEL-v2]` mark (minor)

`config/QbTuning.java:2186` (`STOW_SERVO_POS`), `2261` (`DOCK_AXIS_OFFSET_M`), `2272` (`FB_V_AT_STOW`), and `2282`
(`PULL_BENCH_PASSED`) are marked only `MEASURE`. The task rule is "mark every shovel number [VERIFY SHOVEL-v2]", and
M5-REPORT 4 lists `STOW_SERVO_POS` as one. **Fix:** add the mark to their javadoc.

## Checked and found consistent

- Turret field-lock feedforward: `Superstructure.setTurret` passes `psiDotFF + yaw` with `yaw`, and `Turret` subtracts
  `yaw`. That gives the solver's robot-relative `psiDotFF = phiDot - omega`.
- `TurretZero` arithmetic repair (`offset - lastRaw`) and `turretZeroRad = -offset / CPR`, against
  `ShotStep.java:438` and `QbLocalizer.java:922`.
- `RuleGuards`: the FLOWER unlock subtracts the margin, and `Superstructure.fillShovel` adds it for the 60 s pull ban
  (both on the safe side).
- `ParkSpots` and `StartChoice` mirroring by `FieldFrames.flip`, and `approachRad`.
- The `GateCrank` recovery order (finish slowly, then reverse and retry once, then `GATE_FAULT`; a longer first
  timeout when the phase is unknown).
- `EhLossGuard`: one settle loop, the lift zero invalidated at the loss, and REZERO after START.
- Assists refuse while the heading is SUSPECT, while IMU-sourced and not LOCKED, on trust LOST, and on
  ODOM_UNRELIABLE (the AUTO-SPIN rules).
- `check_public` is clean, and nothing under `com/kinetic` or `docs/design` changed.
