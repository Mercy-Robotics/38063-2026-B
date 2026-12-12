# Notes: the 38063 StarterBot code, mapped for Queen Bee

What this is: a map of the team's current robot code (the goBILDA StarterBot on mecanum wheels), piece by piece, with a
verdict for Queen Bee on each: **PORT** (as is), **ADAPT** (port and change, says how), or **REPLACE** (says why).
Design notes only: no code is written from this file yet.

- Source read: team repo `FTC_2026_2027_Team38063`, branch `main`, commit `f3ea8e6` (2026-12-11), read-only. Paths below
  are under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` unless they start with `docs/`, `tools/` or `test/`.
- Marks: **[VERIFY]** = not measured or not confirmed; **[est]** = an estimate; **[VERIFY against INTEGRATION.md]** = a
  Kinetic assumption. The Kinetic session's `INTEGRATION.md` is not marked STATUS: FINAL yet, so it was not opened; every
  Kinetic statement here comes from the StarterBot's own use of Kinetic 1.8.3 and must be rechecked.
- Partner names: the team repo names its partner-timed routes 30, 31, and 32 after real partner teams. This file
  calls them partners A, B, and C, and Queen Bee ports them only as generic routes M2-30 and M2-31 (and the 32
  pattern) with the partner's timing entered at INIT (`AUTO-PLANNER.md` 4.4 and 15.1). No partner team is named in
  the public repo.
- Rules: TU13 changes no rule from TU12 (`proposal/h/field/MANUAL-TU13.md`), so the StarterBot's TU12 rule checks still hold.

## 1. At a glance

| Piece | Verdict | One line why |
|---|---|---|
| Pure-Java `logic/` with Inputs/Outputs state machines | **PORT** the pattern | Testable on a laptop, matches the house IO style; the best idea in the repo |
| `BioBuzzRobot` OpMode-centric loop (988 lines) | **REPLACE** | Use the Kinetic template's Robot / RobotState / Superstructure with IO layers (house style), so the sim and replay run the same code |
| `subsystems/` Launcher, Intake, MecanumDrive | **REPLACE** | Queen Bee has a turret, hood, lift, indexer, two-roller shooter, shovel tool: different hardware |
| `hardware/PedroDrive`, `LegLimits` | **ADAPT** | Keep "one class owns the drive motors" and the speed-limit trick; retune for Queen Bee |
| `hardware/LimelightVision`, `logic/vision/*` | **ADAPT** | Keep the frame-health and HIVE-tag logic; the camera now rides the turret and lift |
| `FieldPoseEstimator` (+ `OdomHistory`, `OdomTargets`, `PoseStore`, `StartChoice`) | **ADAPT** | Keep the "camera only moves a correction, never writes odometry" design; add wall sensors and turret-aware camera pose |
| `AutoShootController` | **ADAPT** heavily (core aim **REPLACE**) | Keep states, refusals, gate and G407 safety; replace "turn the whole robot" aiming with turret + physics solver + shoot on the move |
| `ScoringPlanner` | **ADAPT** | With a turret it picks a place to stand or a lane to drive, not a heading |
| `ShotTable` | **REPLACE** (keep as a check) | Flat table (1125 ticks/s at 30, 37 and 43 in); the user wants a physics model |
| `ShotGeometry`, `RouteShotGeometry` | **ADAPT** | Same launch-point math, now from the turret pivot, hood angle and lift height |
| Route library (`AutoRoute`, `Step`, `DrivePath`, `PathPlan`, `LegMotion`) | **ADAPT** | Routes as data is right; becomes Mode 2 and the "task" vocabulary of the Mode 1 planner |
| `RouteExecutor` (2006 lines) | **ADAPT** (split) | Its safety rules are gold; its size is not; split into per-step tasks on the Superstructure |
| `RoutePicker`, `RouteValidator`, `RouteAnalysis`, `TimingModel`, `TipModel` | **ADAPT** | Keep the INIT refusal, the rule checks and the scoring math; add NECTAR and turret; feed the planner |
| `PartnerTeamRoutes` (partners A, B, and C) | **REPLACE** with a partner model | Hard-coded to three partners' match videos; Mode 1 takes the partner's plan as data |
| `FlowerAssist` + AUTO FLOWER wiggle | **REPLACE** the mechanism part, **PORT** the lessons | Queen Bee uses the shovel tool with nose-in docking, not a drive wheel |
| `ParkAssist` | **ADAPT** | Same job, Queen Bee footprint and acceleration caps |
| Robot Check (12 steps) | **ADAPT** | Same guided style; new steps for turret zero, lift, hood, indexer, sensors |
| Drive team booklet, route renders, `ControllerBindings` | **ADAPT** | Generated from code with golden-file tests: keep; new robot, new pages |
| `config/` + `ConstantsCheck` + marker words | **ADAPT** | Keep marker words and "Kinetic range = INIT check"; geometry now comes from the CAD-generated config |
| Pedro tuning values in `pedro/Constants.java` | **REPLACE** (values), **PORT** (process) | Different mass, wheels and pods: retune everything |
| Tests (176 files, 1673 `@Test`) | **ADAPT** | Keep sims and golden files; add loop-time budgets, physics, replay |
| Kinetic hooks (`dashboard/`) | **ADAPT** | StarterBot uses about 25 Kinetic calls; Queen Bee should use far more [VERIFY against INTEGRATION.md] |

## 2. Size and shape

- 134 commits, 2026-11-04 to 2026-12-11. Commit style "KEYWORD short text" (ADD, FIX, TUNE, UPDATE, DOCS, CONFIG).
- Team code: about 46,500 lines in `main/java/org/...` and 46,400 lines of tests. A copy of the Kinetic library
  (`main/java/com/kinetic/`, about 49,000 lines, Kinetic 1.8.3) is committed inside TeamCode ("do not edit").
- Libraries: FTC SDK 12.0.0, Pedro Pathing `com.pedropathing.ivy:pedro:1.1.1`, `com.pedropathing:revhub:3.0.1`,
  `com.pedropathing:tuning:1.0.0` (tuners on a web page at the robot's address, port 10158), JUnit 4.13.2.
- Folders: `config/` (every setting), `opmodes/` (teleop, auto, diagnostics), `subsystems/` (Launcher, Intake,
  MecanumDrive), `hardware/` (only classes that touch the SDK: Limelight, Pedro, hub IMU, gamepad, light), `logic/`
  (plain Java: geometry, field, vision, position, shooting, driving, input, routes, run, render, booklet, robotcheck,
  light), `dashboard/` (Kinetic hooks), `pedro/` (Pedro settings and tuners).
- The one hard rule that makes it testable: `config/` and `logic/` import no FTC or Android class, so tools and tests run
  them on a laptop. **PORT** this rule exactly.
- No license file covers TeamCode (the repo's `LICENSE` is FIRST's SDK license). Before any ported code goes into the
  public MIT repo, confirm the team agrees **[VERIFY with the user]**.

## 3. Architecture and the TeleOp loop (`opmodes/teleop/BioBuzzRobot.java`)

**INIT:** runs `ConstantsCheck.runBioBuzz()` (errors throw, so the OpMode refuses), sets bulk caching AUTO on both hubs,
builds Launcher, Intake and the two corner servos, then Pedro (`Constants.create`). If Pedro or the Pinpoint fails, it
falls back to a plain `MecanumDrive` ("LEGACY drive": sticks only, no assists). Then the hub IMU (never throws), the
light, the Limelight (optional), the vision and planning objects, and the alliance from `PoseStore` if a recent OpMode
saved one. **INIT loop:** D-pad left/right picks the alliance (gamepad light shows it), RT steps the start pose
(NONE, AUTO, START PLACE), and the screen lists warnings, placeholders still to measure, Kinetic link state, camera link.
**PLAY:** builds the alliance-dependent objects (HiveTracker, AutoShootController in "fused" TeleOp mode, ParkAssist,
FlowerAssist), sets odometry **once** (never again), seeds the estimator with the start pose if one was chosen.

**Each loop** (`runLoop`, wrapped in a try/catch that drops to sticks-only driving and a red flashing light on any
exception):

1. Sense: `drive.update()` (Pedro reads Pinpoint and powers motors), Pinpoint status, Limelight frame, hub IMU (skipped
   while auto-aim aligns or feeds, to keep the loop short), then `FieldPoseEstimator.update`.
2. Driver input: sticks (field- or robot-centric), jam buttons, shoot button.
3. Decide, in priority order: AutoShootController, then ParkAssist, then FlowerAssist. Each gets `otherFeatureActive`
   so only one drives. The camera correction is **frozen** while park or FLOWER assist is held (a moving correction made
   the robot wander, fixed 2026-12-08).
4. Act: one owner writes the drive (`PedroDrive.apply`), the launcher, gate, feeder and intake.
5. Report: telemetry, Kinetic topics, the light.

Priority of jobs: clear a jam (Y, B) beats shooting; shooting beats intake; A and X (push out) work any time when shooting
by hand; during auto-score the intake and manual buttons are off (G407: at most 4 elements controlled).

**Verdict: REPLACE the OpMode-centric loop, PORT its rules.** Queen Bee follows the Kinetic template
(`Robot`, `RobotState`, `Superstructure`, IO classes; local-only template, MIT) and the user's FRC house style
(state-based Superstructure, IO layers with replay, one constants file with MEASURE/VERIFY/TUNE marks). Carry over:
odometry written once, a single drive owner, the loop guard that degrades to sticks, IMU-read skipping while aiming, one
active automatic feature at a time with a clear priority table, and a frozen correction while a precise assist runs.

## 4. Subsystems and hardware

| StarterBot part | Config name, port | Code | Queen Bee |
|---|---|---|---|
| 4 drive motors (goBILDA 5202) | `frontLeft` ... `backRight`, CH motor 0-3 | Pedro `MecanumConfig`; fallback `MecanumDrive` | **ADAPT** names from the CAD config; keep a no-Pedro fallback |
| Pinpoint, 4-bar pods | `pinpoint`, CH I2C bus 3 | Pedro `PinpointConfig` | **ADAPT**: offsets from the tuner, not CAD (see 15) |
| Hub IMU (BHI260AP) | `imu`, CH I2C 0 | `HubImu` (never throws, NaN if missing) | **PORT** as the second gyro |
| Flywheel (5202, closed loop, max about 2800 ticks/s) | `flywheel`, EH motor 1 | `Launcher` (PIDF P 40, F 12.5; brakes on stop) | **REPLACE**: one motor plus a belted top roller at a 0.900 surface ratio; spin model needed |
| Feeder (CR servo, 0.3 power, about 1.0 s per POLLEN) | `feeder`, EH servo 0 | `Launcher.setFeederOn` | **REPLACE** with the indexer and escapement (one ball per gate cycle) |
| Gate arm (goBILDA dual-mode servo, closed 20 deg / open 60 deg above left, opens in 0.25 s) | `gate`, CH servo 4 | `BallGate` (opens only while the robot stands still) | **ADAPT**: the rule "open only when still" becomes "open only inside the shoot-on-move limit" |
| Intake roller (5202) + 2 corner CR servos | `intakeMotor` EH 0; `servoLeft/Right` CH 0, 1 | `Intake`, `ManualMechanisms` | **REPLACE**: Queen Bee's intake takes POLLEN and NECTAR; add ball sensing (S1 color, S2 break-beam, S3 laser) |
| Limelight 3A, upside down, at the back | `limelight`, CH USB 3 | `LimelightVision` | **ADAPT**: on the turret (shooter plate L, about 36 deg up, portrait, 100 mm offset) |
| goBILDA RGB light | `light`, CH servo 5 | `IndicatorLight`, `LightPattern` | **ADAPT** priorities; Queen Bee lights per `accessory-lights.md` |

- `Launcher` only commands and measures; speed is "at speed" through `FlywheelReady` (window -6 % / +6 %, floor 20
  ticks/s, 0.10 s to rise, 0.03 s to fall). Shots are counted by the speed dip (`ShotCounter`, dip 5 %, 0.15 s
  refractory, HYBRID mode with a 7 s volley limit and "hopper empty" after 1.8 s with no shot). There is no ball sensor.
  Queen Bee has S2/S3: count balls by sensor, use the dip only as a cross-check.
- `PedroDrive` is "the only class that talks to Pedro" and the only drive writer. `apply()` takes robot-centric power,
  waypoints, a DRIVE leg, or a pose hold. **PORT** the single-owner rule.
- `LegLimits` sets Pedro's max velocity every loop to make gentle starts (75 in/s^2 with balls held), gentle stops
  (25 in/s^2), speed zones and slow legs, and clears it when a move ends so TeleOp never sees it. Keep the stop limit
  under Pedro's natural deceleration (about 31 in/s^2 on the StarterBot). **ADAPT**: Queen Bee's TeleOp acceleration
  caps (0.328 g lift down = about 127 in/s^2 [est], 0.284 g lift up = about 110 in/s^2 [est]) must apply in TeleOp too,
  so the limiter lives in the drive layer for every mode, keyed to lift height.

## 5. Controls (every button)

Source: `config/Controls.java`, `docs/CONTROLS.md`, `logic/booklet/ControllerBindings.java` (one table feeds the booklet,
Kinetic's controller sheet and a test). A trigger counts past 0.3. Gamepad 1 = Menu+A, gamepad 2 = Menu+B ("Either"
rows work on both pads).

**BioBuzzRobot, INIT (pad 1):** D-pad left = RED, D-pad right = BLUE; RT press = next start pose (NONE, AUTO, START PLACE).

**BioBuzzRobot, after PLAY:**

| Control | Pad | Kind | Job |
|---|---|---|---|
| Left stick | 1 | analog | Drive (robot-centric at start; field-centric after Menu). A hard push (over 60 % for 0.15 s) takes over from any assist |
| Right stick X | 1 | analog | Turn (right = clockwise) |
| RT | 1 | hold | Auto-score: drive to the UP cell's arc, aim, spin up, open the gate when still, feed until let go (no shot limit in TeleOp) |
| LT | 1 | hold | FLOWER assist: line up on the nearest FLOWER (within 36 in) with the closer wheel, wiggle until let go |
| D-pad down | 1 | hold | Park assist into the own LOADING ZONE |
| D-pad up | either | hold | Shoot by hand at 1125 ticks/s (feeds above 822) |
| RB | either | hold | Intake (roller and corner servos) |
| LB | 1 | hold | Slow drive, 40 % |
| Menu | 1 | press | Field / robot-centric switch (1 buzz = field, 2 blips = robot) |
| View | 1 | hold 0.5 s | Set the field-centric heading ("front faces away from me") |
| Y | either | hold | Feeder backward (clears a jam, cancels auto-score) |
| B | either | hold | Flywheel backward (clears a jam, cancels auto-score) |
| A | either | hold | Intake roller backward |
| X | either | hold | Corner servos backward |
| Not used | | | Left stick press, right stick press, D-pad left and right after PLAY |

**Manual TeleOp (backup, no camera or odometry):** left stick drive, right stick turn, RT (either) shoot, D-pad up/down
(either) speed +/-25 ticks/s (800 to 1600), D-pad left reset to 1125, Menu field/robot-centric, View hold zero heading,
RB/LB/Y/B/A/X as above. LT and D-pad right unused.

**Auto Route Picker (INIT, pad 1):** LB/RB = previous/next set, D-pad up/down = previous/next route in the set,
D-pad left/right = RED/BLUE. **Robot Check:** A yes, B no (stops motors), Y skip, X repeat, RS finish gamepad step,
D-pad up/down scroll. **Shooter Tuner:** D-pad up/down speed +/-10, right/left range +/-0.5 in, LB big steps, A flywheel,
B feed, Y record row, X clear. **Gate Servo Setup:** A open/close, Y middle, B three timed swings.

**Indicator light:** alliance color = ready; orange = pose unknown; yellow flashing = aiming; green fast = shooting;
violet = FLOWER; sage = GARDEN; azure = park; white flashing = last 20 s of TeleOp (first 5 s over everything but a
fault); red fast = gave up or loop error.

**Queen Bee:** **PORT** the layout (user rule: same controls as the StarterBot). New jobs only on the controls the
StarterBot leaves free after PLAY. `proposal/controls.json` (proposal 1, 2026-12-09) does this with modes on D-pad left
(POLLEN), D-pad right (NECTAR), LS press (FLOWER) and RS press (MANUAL). Two things to fix there: (1) its MANUAL mode
mentions "turret homing", but the turret is zeroed by hand on its hard stop before AUTO and never homes in INIT;
(2) mode presses are toggles, while the house rule is "holds, not toggles" (9143 repos) **[VERIFY with the user]**.
Keep Menu+A / Menu+B, the 0.3 trigger threshold, the jam-beats-shoot-beats-intake order, the hard-push override, and the
Logitech MODE-light check in the booklet.

## 6. The route library (autos as data)

**Model.** `AutoRoute` = id, title, start tile, steps, written for RED; BLUE is a **half turn** about the field center,
`(x, y, h)` to `(141.348 - x, 141.348 - y, h + 180)`, not a mirror. Poses are the turn center, inches from the
audience/red corner, +x toward blue, +y away from the audience. `Step` kinds (`StepKind`): START, DRIVE, INTAKE (floor,
GARDEN, FLOWER), SHOOT (count, up cell or side, `endBy` deadline), WAIT, WAIT_FOR_TIP (camera only, give-up time), PARK.
Builder: `driveConstant/Linear/Tangent/ReverseTangent/Facing/BackFacing`, `.via()` (one or two Bezier control points),
`.speed()`, `.allowUnderHive()`, `.gentleStop()`, `.quickStop()`, and PathPlanner-style `.rotationTarget()`,
`.backTowards()` (point-towards zone), `.speedZone()`, `.event(SPIN_UP | INTAKE_ON | INTAKE_OFF)`.
`DrivePath` = a line or Bezier leg with `HeadingMode` (TANGENT, REVERSE_TANGENT, LINEAR, CONSTANT, FACE_POINT; names
match Pedro's heading interpolators) and a turn-in-place first if the start heading differs. `LegMotion` = gentle starts
and stops while balls are held (loose POLLEN roll away from a push).

**Runner.** `RouteExecutor` (plain Java, runs in the sim) with `RouteRunnerHardware` as glue (sense, update, act).
Rules worth keeping word for word:
- The camera decides, never the clock: no tip confirmed, no volley into that cell (G417). A tip is "confirmed" after the
  UP cell is seen steady 0.5 s (`TipConfirmation`, `TipWait`).
- At most 4 elements controlled (G407); a failed step is skipped with a PROBLEM line and the route goes on to LEAVE and
  PARK; everything stops at 30 s.
- Pre-spin the flywheel on the drive to a volley, or during a short tip wait; open the gate only while still.
- Straight GARDEN pick-up: stop 7 in in front, then straight in at 0.3 speed, wall stall (under 2 in/s for 0.2 s) ends
  the drive in; wait 1 s, back 6 in, in again. Reaches 3 of 4 GARDEN POLLEN (the corner one is unreachable).
- Late robots cut "spare" FLOWER wiggles first; a give-up time leaves room to LEAVE and PARK.
- At the end, `saveForTeleOp` stores pose, alliance and HIVE belief in `PoseStore` (offered to TeleOp for 30 s).

**Menu.** `RouteCatalog.MENU_ORDER` (32 routes) in 4 sets (`RouteSet`): SELF TIP 1-11, PARTNER TIP 12-25, NO TIP 26-29,
TEAM ROUTES 30-32; every PARK route is followed by its HIDE twin. `RoutePicker` refuses at INIT on a route ERROR, on a
tip-waiting route with no Limelight, and on every route if the Pinpoint is not READY.

**Checks and planning.** `RouteValidator` plays the route and reports ERROR/WARN in 9 sections: 1 start (G304),
2-3 every leg swept against field, HIVE (with `HiveSolid` legs, so the low lane is known), FLOWERs and the center line
(G402, 0.5 in margin), 4 balls held (G407), 5 time, 6 end pose, 7 shot pose and target, 8 PARK, 9 unplanned moves;
`TipRules` checks the spill zone while a tip falls (G409, 1.0 s fall window, 40 in reach, 6 in margin, all [VERIFY]).
`RouteAnalysis` plays the route without physics (pose, time, balls, UP cell, points). `TimingModel` uses placeholder
speeds (cruise 48 in/s, accel 110 in/s^2, turn 150 deg/s, settle 0.4 s, spin-up 2.0 s, 1.0 s after pre-spin, about 1.0 s
per shot). `TipModel`: POLLEN 1, NECTAR 5/3, a cell tips at 8 (the first tip needs 3 POLLEN because 3 NECTAR are
staged); `ExpectedPointsTest` gives 47.5 % for "3 of 4 land at 0.6 each". `StartPoseSearch`/`StartRules` list legal
starts (G304) and draw them.

**Verdict: ADAPT.** The data model, builder, validator, and analysis are the right base for both AUTO modes.
- Mode 2 (fallback): port the best routes (section 7) as data, with Queen Bee poses re-derived (new footprint, lift down
  at start, turret zeroed at -200 deg, shooter no longer has to face the cell).
- Mode 1 (adaptive planner): reuse `Step` kinds as the planner's task list, `RouteValidator` as its legality filter,
  `RouteAnalysis`/`TipModel` as its scorer, and `TimingModel` with measured speeds as its cost.
- Add: NECTAR in INTAKE and SHOOT steps, a SHOOT_ON_MOVE leg event, turret pre-aim along a leg, a lift state per leg
  (the tip-over caps depend on it), and FLOWER steps for the shovel tool.
- Split `RouteExecutor` into small per-step tasks run by the Superstructure (house style), keeping its rules above.
- Kinetic: the StarterBot already sends the plan (`Kinetic.route`, `routeStep`, marks per step); Queen Bee should also
  use Kinetic's Auto Builder and route plan types if they fit **[VERIFY against INTEGRATION.md]**.

## 7. Which autos score the most

Points per our robot (from `RouteAnalysis` and `docs/autos/index.html`): LEAVE 3, PARK 5, a tip **our** volley makes 20.
A partner's tip is the alliance's and is never counted for us. "Expected" uses `PLAN_SHOT_SUCCESS` 0.6 (a guess): the
first tip needs 3 of 4 to land, 47.5 %, so a SELF TIP PARK route expects about 8 + 9.5 = **17.5** of its 28. Times are
plans from unmeasured speeds. **Only routes 11 and 29 (plus the GARDEN and FLOWER steps) have run on the robot
(2026-12-09).** "Banked" = POLLEN left in the new UP cell toward the next tip (8 needed); "held" = POLLEN carried into
TeleOp; "released" = FLOWER POLLEN knocked onto the floor for TeleOp.

| Rank | Route | Own AUTO points (ceiling / expected) | Extra value for the match | Plan time | Notes |
|---|---|---|---|---|---|
| 1 | 30 partner A (team route, partner tips at 8.0 s) | 8 / 8 | Our 2 + partner A's 6 make the **alliance's second AUTO tip** (+20 alliance, about 20 s); red-wall FLOWER released; holds 2 | 28.6 s | Only 0.4 s slack after the tip; G407 WARN in the no-tip case; partner-specific |
| 2 | 10 SHOOT 4, GARDEN 3, SHOOT 3, PARK | 28 / 17.5 | 3 banked in the cell that came up | 26.6 s | Needs the camera; twin 11 (HIDE, 23 pts, 27.8 s) **ran on the robot** |
| 3 | 32 partner C (we tip) | 28 / 17.5 | 3 held + 4 released (red-wall FLOWER) | 29.1 s | Logic is generic SELF TIP; park spot fitted to one partner |
| 4 | 31 partner B (partner tips) | 8 / 8 | 4 banked + 8 released (two FLOWERs) | 30.0 s (spares cut) | First release while holding 4 = G407 WARN; partner must park by 11.0 s |
| 5 | 5 SHOOT 4, GARDEN 3, PARK | 28 / 17.5 | 3 held | 18.2 s | 6 = HIDE twin (23), 7 = waits loaded at the shot spot (23) |
| 6 | 8 SHOOT 4, RELEASE FLOWER, PARK | 28 / 17.5 | 4 released | 20.7 s | 9 = HIDE twin |
| 7 | 14 BEHIND CELL: SHOOT 4, FLOWER, PARK | 8 / 8 | 4 banked + 4 released | 21.2 s | Partner must tip by 12.8 s |
| 8 | 3 SHOOT 4, PARK | 28 / 17.5 | none | 9.9 s | The safe first choice in the docs |
| 9 | 12, 16, 18, 20, 22, 24 (partner tip, PARK) | 8 / 8 | 4 banked | 19.4-20.7 s | Tip by 19.0-20.3 s; HIDE twins score 3 |
| 10 | 2, 1, NO TIP 26/28 (PARK), 27/29 (HIDE) | 23, 20, 8, 3 | none | 1.0-7.4 s | 28 is "shooter broken" |

What this says for Queen Bee:
- The StarterBot's AUTO ceiling for its own points is **28** (one tip + LEAVE + PARK). The elite benchmark in
  `research/01-biobuzz-rules.md` is about two AUTO tips plus LEAVE and PARK per alliance. Queen Bee's turret (no turning to
  aim), faster feeding (the StarterBot spends about 2 s spinning up and about 1 s per shot [est from its constants]), NECTAR
  (5/3 each) and shooting on the move are what can take one robot past one tip.
- The best ideas to keep: bank the leftovers into the new UP cell (route 10), carry balls into TeleOp (5, 32), release a
  FLOWER early for TeleOp (8, 32), and partner timing as data (30, 31).
- **Mode 2 port list** (in order): 10/11 (self tip + GARDEN + bank), 32 pattern (self tip + GARDEN + FLOWER), 5, 3
  (safe), 18 and 12 patterns (partner tip), 28 and 26 (no shooter). 30 and 31 become **inputs** to the Mode 1 planner (a
  partner model: tip time, lanes, park spot, "no 8th ball before" time), not hard-coded routes.

## 8. FLOWER: `FlowerAssist` (TeleOp, LT) and the AUTO release

How it works: line up on the nearest FLOWER (center within 36 in) with the **closer drive-side intake wheel**, face the
wall, drive straight in slowly (0.3 speed, 6 in approach), **seat** on the wiggle start with braking robot power (at most
1 s, `FlowerSeat`), then slide sideways 3.6 in into the bottom POLLEN and back, 5 times in AUTO (4 + 1 spare), forever in
TeleOp. POLLEN fall on the floor; the robot takes none. States IDLE, LINE_UP, APPROACH, WIGGLE, FAULT (NO_POSE, TOO_FAR,
NO_REACH, ...). Geometry in `FlowerWiggle`, `FlowerPress`, `PressRules`, `FlowerWiggleSequence`, `FlowerSlide`.

Bugs it went through (git log): overshoot 1.4 in per slide turned the wiggle into a circle or square (fixed to 0.2 in with
per-axis braking, 2026-12-08); the drive-in stopped up to 4 in short so each run wiggled at a different depth (seat
added); camera corrections moved the target mid-wiggle (correction frozen while held); the "measured release spot" put the
chassis on the FLOWER plate and the slides stalled, so it was switched back (`FLOWER_USE_RELEASE_SPOT = false`,
2026-12-11). Twelve FLOWER numbers are still ADD placeholders.

**Verdict: REPLACE the mechanism part** (Queen Bee uses the shovel FLOWER tool with nose-in docking and empty-only picks,
`proposal/h/spec-flower.md`). **PORT:** nearest-FLOWER choice, the refusal reasons, the per-axis braking seat controller
(`FlowerSeat`: slow down near the target, brake on measured speed, a growing push when stuck), the frozen correction while
docked, and the realistic-drive sim test. Add the wall sensors for the final docking distance (front REV 2m) instead of
the camera. Scoring NECTAR into a FLOWER top stays a stretch goal, locked until 60 s remain (G410).

## 9. `ParkAssist` (TeleOp, D-pad down)

Needs `Position: KNOWN`. Searches a 1 in grid (headings every 90 deg) for the nearest spot at least 8 in inside the own
LOADING ZONE, clear of walls, HIVE and FLOWERs, with a safe road (`PathPlanner` visibility graph, at most 150 route
checks); drives it on the same road as auto-score, holds it (arrive 2 in, 10 deg, 4 in/s). States IDLE, PLAN, DRIVING,
PARKED, FAULT. Correction frozen while held. **ADAPT:** Queen Bee footprint, lift forced down before the drive (tip-over
caps), and end-game timing from the light (white at 100 s).

## 10. `AutoShootController` (1856 lines)

States IDLE, PLAN, APPROACH, ALIGN, FEED, DONE, FAULT. Faults: NO_POSE, NO_FEASIBLE_POSE, APPROACH_TIMEOUT,
APPROACH_STALLED, ALIGN_TIMEOUT, SPINUP_TIMEOUT, DRIVER_OVERRIDE, HIVE_NOT_VISIBLE, FEED_TIMEOUT. The feeder runs only
when the "refusal" is NONE; refusals in order: POSE_UNTRUSTED, HIVE_UNCONFIRMED, TAGS_LOST, OUT_OF_RANGE, ROBOT_MOVING,
HEADING_ERROR, FLYWHEEL_NOT_AT_SPEED, VOLLEY_COMPLETE, GATE_OPENING (each shown to the driver with advice). Drive
commands: MANUAL, FOLLOW (waypoints), HOLD, ROBOT (camera steers). Modes: camera-only (no field map), fused (TeleOp:
planner picks a spot on the arc, the camera steers when it sees the UP cell), and AUTO with a fixed `standPose` and a
camera "leash" (15 deg, 6 in). Shot gates: speed under 3 in/s, turn under 15 deg/s, heading within 4 deg, align within
1.5 in and 2 deg for 0.2 s. `CameraServo` steers from bearing and range with dead bands, slew limits and coast
prediction; the camera delay is fixed by subtracting the turn made since the image (fixed "hunting", 2026-12-04).
TeleOp feeds until RT is let go (no count, no timeout); AUTO stops at the count, an empty hopper, or a time limit.

**Verdict: ADAPT (keep the frame), REPLACE the aim core.** Keep the state machine shape, the refusal list (it is the
best driver feedback in the repo), "HIVE confirmed by camera before any shot", "pause when UP tags are lost (may be
tipping)", the driver override, G407 limits, and the rumble cues. Replace: aiming by turning the chassis becomes turret
plus hood aim from the physics solver; ROBOT_MOVING becomes "inside the tuned shoot-on-move speed and turn-rate limit";
FLYWHEEL_NOT_AT_SPEED becomes "both rollers at the solver's speeds"; add a "recent Limelight fix" gate (user decision)
and "turret zero valid". TeleOp gets the user's preferred full auto-score (fires on its own when the shot is good) and
the fallback auto-aim with driver fire.

## 11. `ScoringPlanner` (694 lines)

Finds the cheapest legal pose to shoot from: a grid over a cone (half angle 30 deg, 2.5 deg steps) and ranges (1 in steps)
around the UP cell, inside the shot table, clear of HIVE (1.5 in margin), FLOWERs and walls (0.25 in), drivable; cost =
inches driven + 0.15 in/deg of rotation + 0.40 in/in off the 39 in preferred range + 0.20 in/deg off the cell axis. The
TeleOp version stands on the 39 in arc (+/-30 deg, band 10 in, may stand 1 in inside it). Roads come from `PathPlanner`
(visibility graph around rectangles). **ADAPT:** with a turret the heading cost mostly goes away; the planner picks where
to stand or which lane to drive for shooting on the move, scored by the solver's predicted hit chance and the 18 x 18 in
(after start: 18 x 24 in) footprint. Keep the geometry, keep-outs and costs as the first version.

## 12. `ShotTable` and `ShotGeometry`

- `ShotTable`: rows `{range_in, ticks/s}`, straight-line interpolation, nearest row outside the table and `inRange` false.
  The shipped table is flat: **1125 ticks/s at 30, 37 and 43 in** (the squishy flywheel with a weight, 2026-12-04; was 1300
  then 1175 with other flywheels). Range = ball exit to the cell aim point; anchor 39.0 in (tape check: "foot line + 3 in").
  The fixed-angle shooter makes speed the only knob, and the band is narrow.
- `ShotGeometry`: launch point behind the turn center (-5.381 in forward, -0.197 in left), `rangeTo`, `aimHeading` (bearing
  + 180 deg because it fires out the back), `azimuthOffAxis`, `poseForLaunchPoint`.

**Verdict: REPLACE the table with the physics model** (user decision: ball size and mass, drag, roller grip, spin, hood
and turret angle, exit speed; computed on the fly with fused odometry, wall sensors and live Limelight). Keep a
`ShotTable`-shaped **check table** of measured shots to validate the model (and as a last-resort fallback), and port the
Shooter Tuner's "record a row" flow to log measured shots. **ADAPT** `ShotGeometry` so the launch point is a function of
turret angle, hood angle and lift height (all from the CAD config). StarterBot values (1125 ticks/s at about 39 in) are a
starting point only: Queen Bee's spin, grip and flywheel differ.

## 13. Field position and vision

- `FieldPoseEstimator` keeps a correction T (tx, ty, theta) from the Pinpoint frame to the field; the camera only moves
  T (filtered: heading share 0.2, position share 0.3; outliers over 12 deg / 10 in rejected unless 5 / 3 images agree;
  first lock needs 3 images within 4 in and 6 deg). It **never writes odometry**. Camera fixes are dropped above 90 deg/s
  or 40 in/s (blur). Images are matched to the odometry pose at image time (`OdomHistory`, 1 s). Two gyros: Pinpoint and
  hub IMU, switching to the hub IMU if they disagree by over 5 deg + 3 % of the turn in 2 s. Field-centric drive uses its
  own heading that the camera never changes (only the AUTO hand-off and the View hold). In TeleOp, once locked, a camera
  heading counts only from tags at least 9 in apart.
- `TagPoseSolver`: one fix per HIVE cell in view; 2+ tags measure heading, 1 tag needs a heading hint; fit residual under
  2 in. Tags 30-45 on the four HIVE cells; Limelight pipeline 0 AprilTag, marker 82.55 mm, Full 3D.
- `ClusterAnalyzer` (UP/DOWN by tag ID order and height), `HiveTracker` (which cell of our HIVE is UP: 3 new frames over
  0.15 s confirm, steady 0.5 s, lost after 0.6 s; in TeleOp no "tip guess" from tags vanishing), `TipConfirmation`,
  `TipWait`, `CameraModel`, `CameraSignFix` (upside-down camera), `NewFrameDetector` (new vs repeat image, stall after
  400 ms), `VisionFrame` statuses OK, NOT_CONNECTED, NO_RESULT, STALE, STALLED, WRONG_PIPELINE.
- Important fact: **the tags ride the HIVE cells, which tip.** A fixed field tag map (like a plain MegaTag field map) is
  wrong half the match, which is why the StarterBot solves per cell with the UP/DOWN state. Keep this unless Kinetic's
  vision layer handles moving tag sets **[VERIFY against INTEGRATION.md]**.

**Verdict: ADAPT.** Port the T-correction design, filters, outlier rules, first lock, gyro comparison, OdomHistory latency
match, frame health, HiveTracker and TipConfirmation. Change: the camera pose is now a function of turret angle and lift
height at image time (keep a turret-angle history like `OdomHistory`); add the four wall sensors as position fixes near
walls (gated against odometry within about +/-30 mm, median of 3 to 5, user decision); fire only with a recent camera fix.
Calibration must be a written procedure, not trial edits (see weak spot W5).

## 14. Pedro setup and tuning

`pedro/Constants.java`: mecanum (FL and BL reversed), Pinpoint (4-bar pods, x offset -0.165 in, y offset -1.291 in,
y pod reversed), Foresight follower: forward kP 0.219 / 0.081 (under 2.5 in), strafe kP 0.263 / 0.097, coast kV 0.0171,
brake kV 0.0145, heading kP 4.36, brake coefficients, max 63.0 in/s forward and 52.8 in/s strafe, natural deceleration
31.2 / 61.5 in/s^2. Tuner order: Mecanum, Pinpoint (3 runs, average), Foresight, then the two path tests (end within
1-2 in). `Constants.create` clears any leftover AUTO speed limit. Diagnostics: Pinpoint Live, Pedro Pose Live, path tests
with a 6 s / 60 in safety stop.

**Verdict: PORT the process and file shape, REPLACE every value** (new mass, wheels, pods, center of mass that moves with
the lift). Pedro follows; Kinetic plans paths live and feeds the dashboard (user decision) **[VERIFY against
INTEGRATION.md for the Pedro adapter]**. Lesson: pod offsets from CAD made the pose jump (commit `1ac76ea`), so the
CAD-generated config gives a starting value and the Pinpoint tuner's result wins.

## 15. Robot Check

"00 Robot Check": steps 0 safety, 1 battery (pass 12.4 V, fail 11.0 V), 2 hardware names, 3 drive wheels (0.25 power,
0.6 s, encoder must move), 4 Pinpoint (push 12 in, +/-3 in), 5 intake, 6 flywheel, 7 feeder, 8 gate (open 1 s, close),
9 Limelight, 10 gamepad, 11 summary. Power is clamped to 0.6; B stops everything; 0.4 s button lockout after each screen.
Split into `RobotCheck` (when), `RobotCheckJudge` (what a reading means, with advice), `RobotCheckConfig`, `RobotCheckText`.
**ADAPT:** same split; add turret zero on the hard stop ("ZERO" shoe), lift on its stop, hood sweep with Axon feedback,
indexer escapement, both shooter rollers, S1/S2/S3 ball sensors, the four wall sensors, the shovel tool, and the light.
This is the user's "guided Robot Check".

## 16. Drive team booklet and route renders

- `logic/booklet/DriveTeamBooklet` writes one HTML file (US Letter landscape) printed to PDF by `tools/render-booklet.sh`
  (headless Edge or Chrome): cover, match checklist, controller drawings (from `ControllerBindings`), choosing the auto,
  partner pages, route key and one page per route (RED and BLUE), Driver Station messages, troubleshooting, light page,
  judges page, match log. Words come from README/AUTOS/CONTROLS at build time; numbers from code.
- `logic/render/RouteSvgRenderer` (3645 lines) and `RouteGallery` draw every route as SVG plus `docs/autos/index.html`.
- Golden-file tests fail when the committed booklet or pictures differ from what the code draws.

**ADAPT:** keep "generated from code, checked by tests"; the user asked for a drive team booklet. Consider Kinetic's own
route drawing instead of a 3600-line renderer **[VERIFY against INTEGRATION.md]**. Never draw the official field CAD;
draw from measured dimensions only.

## 17. Config and `ConstantsCheck`

- Files: `BioBuzzConstants` (Robot, Shooter, Light, Gate, Vision, CameraServo, Driving, IntakePower, Auto), `Controls`,
  `HardwareNames`, `GameRules`, `FieldGeometry`, `AutoAimSettings`, `AutoPlanning`, `DiagnosticsSettings`.
- Every number starts its comment with one word: FIXED, ADD, VERIFY, TUNE, MEASURED, CAD, DRAWING, Derived. `PLACEHOLDERS`
  lists every ADD (20 now, mostly AUTO timing and FLOWER), shown at INIT; a test keeps the list and the marks in step.
  Units in names (`_IN`, `_DEG`, `_SEC`, `_TPS`).
- `ConstantsCheck` (1156 lines): errors refuse the OpMode at INIT, warnings fail a unit test. Every one-setting rule equals
  its `@KineticTunable` range, so Kinetic can never save a value that refuses INIT (`KineticRangesMatchChecksTest`).
  `RunSettingsCheck` does the same for the route runner.

**ADAPT:** map the marks onto the house words (MEASURE, VERIFY, TUNE) plus CAD; all geometry, sensor offsets and ports
come from the **one config generated from the CAD files**, regenerated on each CAD change and marked unverified until
CAD approval (user decision). Keep the "range = INIT check" rule and the placeholder list. `FieldGeometry` holds field
dimensions read from CAD; in the public repo keep only the numbers (measured dimensions are allowed), never the CAD or
models made from it.

## 18. Tests

176 test files, 1673 `@Test`. Kinds: unit tests per logic class; closed-loop sims (`ShootWorld`, `RouteWorld` with a
partner, FLOWER and GARDEN balls and a rules referee; a "realistic drive" with lagging speed, a pose a few loops old and
stiction); every catalog route on both alliances must run clean (`RealisticDriveAuditTest`); faults injected (dead
Pinpoint, turned start, frozen robot); docs tests (controls tables, route sets, booklet); golden files; Kinetic layout
and version tests. Gaps: **no loop-time budgets**, odometry perfect by default, no ball flight physics, no replay of a
real match log, sims are logic-only. **ADAPT:** keep the sims and golden files; add the user's loop-time budgets, a
desktop match sim that runs the real Superstructure code (Kinetic sim) **[VERIFY against INTEGRATION.md]**, physics
tests for the shot model, and log replay (house style).

## 19. Kinetic in the StarterBot

About 25 calls: `put`, `topic`, `status`, `log`, `warn`, `notify`, `mark`, `loop`, `selectTab`, `path`, `pose`,
`targetPose`, `route`, `routeStep`, `chooser`, `toggle`, `button`, `number`, `drive`, `mechanism`, `odometry`,
`controls`, `tunables`, `setFieldFrame`, `setRobotExtents`, `isCompetitionMode`; `@KineticTunable` ranges and roles;
an 8-tab layout shipped in the APK; competition mode (R704) checked at every INIT. Not used: KineticAuto and
KineticCommands, KineticVision, KineticMechanismControl and the tuning suites, the adapters (Pedro), the simulator, 3D.
**ADAPT:** Queen Bee uses only the public `com.kinetic` API, copies the library from a pinned Kinetic commit or tag, and
uses as many Kinetic functions as fit; gaps go to the Kinetic session as generic requests with round example numbers
**[VERIFY against INTEGRATION.md]**. Keep: hooks that never throw and do nothing in competition mode, the "Kinetic
Competition Mode" OpMode and event checklist (E1 to E7).

## 20. Known weak spots (git log and docs)

| # | Weak spot | Evidence | Queen Bee answer |
|---|---|---|---|
| W1 | Almost nothing auto-related is measured: 20 ADD placeholders, times from guessed speeds; only routes 11 and 29 ran | `PLACEHOLDERS`, `docs/AUTOS.md` | Measure speeds first; planner cost from measured numbers |
| W2 | Flat shot table, one speed; fixed angle; 0.6 hit chance is a guess (47.5 % first-tip chance) | `SHOT_TABLE`, `PLAN_SHOT_SUCCESS` | Physics model + measured check table + logged hit rate |
| W3 | Shots counted by flywheel dip, no ball sensor; "hopper empty" by feeder time | `ShotCounter`, commit `b0279d1` | S1/S2/S3 sensors count balls |
| W4 | Camera pose jumps made assists wander; single-image poses; short tag spans gave shaky headings | commits `f9a05c0`, `d544ebe`, `59b329e` | Frozen correction while docked, heading-span rule, wall sensors near walls |
| W5 | Camera mount calibration churn: tilt 40, 35, 40, 42.4 deg and a 0.96 distance fudge | commits `28655e2`, `63e7c7f`, `f1b1ceb` | Written calibration procedure; camera pose from CAD then measured |
| W6 | Pinpoint offsets from CAD made the pose jump; reverted to tuner values | `897b126`, `1ac76ea` | CAD seeds, tuner wins |
| W7 | FLOWER release spot flip-flopped; wheel wiggle overshoot, depth varied each run | `02abb88`, `39497ef`, `5d091ea`, `75bae71` | Shovel tool, wall-sensor docking |
| W8 | Auto-aim hunting and volleys that never fed (camera delay) | `76ccee2` | Turret aim with latency compensation |
| W9 | Pedro end-of-path crash; loop exceptions | `35bb7b3` | Loop guard kept; sim tests on every path |
| W10 | G407 risk: FLOWER release while holding 4 (routes 31; 14, 15, 30 when no tip is seen) | `docs/AUTOS.md` | Planner treats "4 held" as a hard limit for any push |
| W11 | Partner routes hard-coded from match videos, 0.4 s slack on route 30 | `PartnerTeamRoutes` | Partner model as data in Mode 1 |
| W12 | Spill zone and fall window are guesses (1.0 s, 40 in, 6 in) | `GameRules` | Film a first tip and measure |
| W13 | GARDEN corner POLLEN unreachable (3 of 4) | `GARDEN_REACHABLE_POLLEN` | Corner-reaching intake (concept H) |
| W14 | Field-centric "forward" was 90 deg off after auto-shoot; end-game light time set wrong once | `b4bb870`, `8eaf322`, `f37e11a` | Tests for frames and match clock |
| W15 | Docs drift: README says 31 routes, `docs/AUTOS.md` and the picker say 32 | README vs AUTOS.md | One source of truth, docs tests |
| W16 | Very large code for a student team (46k lines + 49k Kinetic copy; 2000-line runner, 3600-line renderer) | line counts | Smaller classes, Superstructure tasks, lean on Kinetic |
| W17 | Logitech MODE light swaps D-pad and left stick; code cannot see it | `fcdafed` | Keep it in the checklist |
| W18 | No loop-time measurement in tests; Kinetic checks K1-K16 still open on the robot | `docs/KINETIC.md` | Loop-time budgets in JUnit |

## 21. Rules to carry into Queen Bee

1. `config/` and `logic/` stay pure Java; one class per hardware family touches the SDK.
2. Odometry is written once; the camera moves a correction only.
3. One owner per actuator per loop; one automatic feature at a time; jam beats shoot beats intake.
4. Never shoot on a clock: a shot needs a camera-confirmed UP cell and a recent fix.
5. At most 4 elements under control, enforced in code everywhere (intake, push, FLOWER).
6. Every assist refuses with a plain reason, and the driver always gets the sticks back (hard push or release).
7. Every number has a mark word and a unit in its name; every one-setting INIT rule equals its Kinetic range.
8. Docs, booklet and pictures are generated from code and checked by tests.
9. Any precise move (docking, slides) is tested on the realistic sim drive, not only the ideal one.
10. Measure before trusting a plan: a time or speed that is not measured is shown as one.

## 22. Open questions

- Team agreement to publish ported StarterBot code under MIT in the public repo **[VERIFY with the user]**.
- Mode buttons as presses (controls.json) vs the house "holds, not toggles" rule **[VERIFY with the user]**.
- Whether Kinetic's vision layer can model moving HIVE tag sets, and whether Kinetic's route drawing can replace the
  StarterBot renderer **[VERIFY against INTEGRATION.md]**.
- `NECTAR_POLLEN_EQUIVALENT` 5/3 and "tips at 8" are VERIFY in the StarterBot; Queen Bee's NECTAR plan depends on them
  **[VERIFY on a real HIVE]**.
