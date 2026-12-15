# M5 TELEOP handoffs

BASE: `b180246` (the `git stash create` of main with this run's staged milestone work; its tree equals CORE's base `8f17a42`).
Worktree: `.worktrees/m5-teleop`. Take the package with `git diff --cached --binary b180246`.

## CORE overlay (exclude from TELEOP's diff; take CORE's versions)

To compile against the CORE contracts, this worktree carries a byte-identical copy of the whole CORE phase A staged
change set (`git diff --cached --name-status 8f17a42` in `.worktrees/m5-core`, 47 files: 18 added, 29 modified).
Each one was checked with `cmp` against `.worktrees/m5-core`, and all of them match. INTEGRATE should apply CORE first,
then apply only TELEOP's own files (listed below). The overlay includes `build.gradle`, `QbTuning`, `RobotHooks`,
`RobotState`, `superstructure/{Goal, Refusal, RequestSource, Requests, ShovelPose, SuperState, SuperStep, BallQueue}`,
`teleop/TeleOpMode`, `arch/ArchitectureTest`, `MatchDefaultsTest`, `InputsRoundTripTest`, the replay golden
`g00-m1-square.{json,wpilog}`, the generated `FieldConfig/QbConfig/Ports/ClearanceMap`, `ShotParams`,
`KineticPort(Live)`, `ShovelOutputs`, `ShovelIOHardware`, `robot-config/QueenBee.xml`, `data/carried.json`,
`data/queen-bee.json`, `docs/HARDWARE.md`, `docs/config-report.md`, `docs/m5/handoffs-m5-core.md`, and
`tools/qbdata/emit.py`.

## TELEOP's own files

- Added (main): `config/Bindings`; `drive/{AccelCaps, DockController, DriveToPose, SpeedBudget, TeleOpDriveMixer}`;
  `game/ParkSpots`; `subsystems/Leds`; `telemetry/DsScreen`; `teleop/{Assists, DriverIntent, Feedback, ForcedPark,
  ModePicker, ParkSpotChooser, ParkTimer, ShotSpots, StartChoice, TargetPicker, TeleOpDrive, TeleOpProgram}`.
- Modified (main): `subsystems/LedPattern` (the PORT-MAP 6.7 priority table, at most 4 changes per second).
- Added (test): `config/{BindingsTest, BindingsKineticLabelsTest, ControlsCarryOverTest, ControlsDocsTest}`;
  `drive/{AccelCapsTest, DockControllerTest, DriveToPoseTest, SpeedBudgetTest, StickShapingTest, StickTakeoverTest,
  TeleOpDriveMixerTest}`; `game/ParkSpotsTest`; `subsystems/LedPatternTest`; `telemetry/DsScreenTest`;
  `teleop/{AimAssistTest, AssistTakeoverTest, AssistsTest, AutoScoreTest, FeedbackTest, ForcedParkTest,
  ManualModeTest, ModePickerTest, ParkTimerTest, RequestPriorityTest, StartChoiceTest, TargetPickerTest,
  TeleOpZeroAllocTest}`, plus the helpers `teleop/{TeleOpRig, TestView}`.
- Added: `test/resources/controls/{golden-sheet.txt, starterbot-controls-f3ea8e6.json}` and `docs/CONTROLS.md`.
  Both are written by `BindingsTest` under `-Pqb.writeControls=true`.

## Deletions (for the main session)

- `config/Controls.java`, `config/ControlSheet.java`, `teleop/Mode.java`, `teleop/ModeSelector.java`, and
  `drive/AccelLimiter.java`. Their replacements are `Bindings`, `ModePicker`, `StartChoice`, `TargetPicker`, and
  `AccelCaps`.
- `test/config/ControlSheetTest.java`, `test/teleop/ModeSelectorTest.java`, and `test/drive/AccelLimiterTest.java`.
  Their cases moved to `BindingsTest`, `ModePickerTest`, and `AccelCapsTest`.

## Handoffs (file needs change because reason)

- `test/.../arch/TunableReadsTest.java` needs `drive/AccelLimiter.java` and `subsystems/LedPattern.java` removed from
  `ALLOWED`. AccelLimiter is deleted, and LedPattern now takes no tunable, so the test reports stale entries. This is
  1 of the 2 failing tests.
- `test/resources/arch/mutable-statics.txt` needs every `config.Controls#...` line removed, because Controls is
  deleted. `MatchDefaultsTest` reports the stale lines, and this is the other failing test.
- `config/QbTuning.java` (`Assist.SCORE_SPOT_RANGE_M`) needs the default changed from 1.5 to 0.99 (the 39 in anchor,
  PORT-MAP 8.5 R_pref). At 1.5 m, every audience-CELL score spot falls outside the field (the aim point sits about
  1.44 m from the wall), so the RT assist always refuses with NO_SPOT. `ShotSpots.DEFAULT_RANGE_M` is already 0.99.
  The tests set 0.99 through `TestView` and also test the NO_SPOT refusal (zero power).
- `config/QbTuning.java` needs the javadoc reference to `drive.AccelLimiter` (Drive accel caps) changed to
  `drive.AccelCaps`, because the class was renamed.
- `config/Button.java` needs the reference to `Controls` in its javadoc changed to `Bindings`, because Controls is
  deleted.
- `test/.../config/TuningCeilingsTest.java` needs its comment that mentions `AccelLimiter` changed to `AccelCaps`
  (comment only).
- `QueenBee/README.md` needs its package table updated:
  - config: drop `Controls, ControlSheet` and add `Bindings`;
  - drive: replace `AccelLimiter` with `AccelCaps, SpeedBudget, TeleOpDriveMixer, DriveToPose, DockController`;
  - teleop: list the M5 classes;
  - subsystems: add `Leds`.
- `superstructure/Requests.java` (CORE B) needs dock fields (contact, lateralM, yawRad, or one `docked` flag) so the
  SUPER SEAT gate can use the LT dock's lateral and yaw gates. `DockController.inGates()/docked()` exist, but CORE A
  has no Requests field to carry them.
- `Robot` and the `QbTeleOp`/`QbManualTeleOp` shells (CORE B) need:
  - `new TeleOpProgram(opMode, view)`;
  - `requestSource()` as step 7 and `driveStep()` as step 10;
  - `prog.outputs(in, s, ctx, gamepadOut, ledOut)` after step 9;
  - `startAllowed(health)` checked at START;
  - `labels()` passed to `Kinetic.controls` when it is non-null;
  - `DsScreen.update(prog, in, s, ctx)` with `setGyro(LocalizationStep.gyroGuard())` and `setSurface(...)`.
- The `LocalizationStep`/`GyroGuard` owner needs `requests.initConfirm`, set by DriverIntent after a 1 s hands-off RS
  hold in INIT, to arm the gyro re-zero (AUTO-SPIN: re-zero only when still). It also needs the START PLACE choice
  (`StartChoice`) to seed the pose (`Robot.seedPose`). There is no seed path in CORE A.
- The SUPER turret-zero owner needs the same `initConfirm` to confirm the turret zero on the ZERO stop (PORT-MAP 6.3).
- The HIVE tracker (M6 vision) needs to call `ShotSpots.setAudienceUp(boolean)`; it defaults to true.
- `ShotRules.END_STOP_MARGIN_S` should move to `RuleGuards` when that class lands. ForcedPark reads it from ShotRules
  for now.
- M6 AUTO needs to call `ForcedPark.setAutoStart(tS)` at AUTO start for the anchored match clock. Without it, TeleOp's
  own start is the anchor.
- M6 needs to feed webcam ball-on-spot flags to `ParkSpotChooser.setBallsOn` and the partner's declared park spot to
  `setPartnerSpot`.
- `KineticSetup` (CORE B) needs to use `Bindings.labels(mode)` instead of the deleted Controls labels.

## Design gaps (deviations, recorded here because docs/design is not edited)

- AUTO-PLANNER 12.3's ParkSpotSearch and RoadPlanner are replaced by:
  - three fixed spots (`ParkSpots` Plow/Pmid/Phigh) plus a fallback spot that overlaps the LOADING ZONE by 0.10 m;
  - a route that is straight, or that goes around the grown HIVE keep-out by one corner or two corners of one side.
  Each leg is a stopping trapezoid, so the estimate never undercounts.
- PORT-MAP 6.6 has no dock-contact field (see the Requests handoff).
- The design's 1.5 m score-spot range does not fit the field (see the QbTuning handoff).
- The Driver Station screen lives in `telemetry/` (impure), so `TeleOpProgram` (pure `teleop/`) does not build it.
  `DsScreen.update(prog, in, s, ctx)` reads the program instead.

## [VERIFY]

- [VERIFY] The LED colors and patterns in `LedPattern`, on the real LED strip.
- [VERIFY SHOVEL-v2] Every DockController number: the approach and back-off speeds, the freeze distance, the estimated
  depth (EXTENT_FRONT + half the FLOWER top opening), the stall detection, and the GATE/DOCK poses from the
  provisional SHOVEL-SPEC-v2. `Shovel.DOCK_AXIS_OFFSET_M` is 0 until measured, so the dock ends on contact.
- [VERIFY] The ParkTimer estimates (cruise power 0.8, lift-down speed of half the free speed, settle and back-off
  times) against timed park runs on the full field.
- [VERIFY] The ForcedPark tolerances (PARKED 0.0381 m / 4 deg, stall 0.05 m/s for 0.3 s) on the robot.
- [VERIFY] The START PLACE pose and the score-spot bearings and spread on the field.
- [VERIFY] AccelCaps box limits (0.328 g, 0.284 g) once the lift and CG are built.

## Results

- `:TeamCode:assembleDebug`: BUILD SUCCESSFUL.
- `:TeamCode:testDebugUnitTest`: 1440 tests, 2 failed, and 9 skipped. The 2 failures are TunableReadsTest and
  MatchDefaultsTest, the stale-entry handoffs above.
- TELEOP's own 27 test classes: 157 cases, all green.
- `tools/guards/check_public.py`: clean (only the known pinned-Kinetic warning).
- `tools/kinetic/pin.py --check`: matches.
