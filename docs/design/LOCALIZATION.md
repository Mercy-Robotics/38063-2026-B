# Queen Bee localization spec (pose estimation)

Status: DESIGN SPEC, 2026-12-11; reconciled 2026-12-12 against the final Kinetic files (pin 7128e3c, tree 7eaa9c5),
`SOLO-TESTING-SPEC.md`, the field (game-manual values since 2026-12-14, `data/field.json`; TU13), and the research takeaways (championship
L1 to L13, simulators 11.5). M0 started on 2026-12-12 (decisions to 2026-12-13: `CHANGES-2026-12-13.md`). This file is the detailed spec for section 8 of `ARCHITECTURE.md`
("Localization fusion"). It follows that file. Where this spec needs a change to `ARCHITECTURE.md`, the change is
listed in section 20.3; the 2026-12-11 fix pass applied all of them (`ARCHITECTURE.md` 25). The 2026-12-12 pass is
logged in section 20.5, with the `ARCHITECTURE.md` changes it needs; a second 2026-12-12 reconciliation applied them
(`ARCHITECTURE.md` 25.9) and moved this file to the request ids G38 to G40, `Field/Odometry`, the three-argument Pedro
adapter, the rail inset from `FieldConfig`, and `FIX_MAX_AGE_S`.

**2026-12-14: auto-spin reliability pass.** The 38063 StarterBot's AUTO sometimes turns in place instead of running
its route. The research (`research/auto-spin/AUTO-SPIN.md` in the Queen Bee project folder, verified 2026-12-14)
ranks a Pinpoint gyro zero taken while the robot moved as the most likely cause, then a Pinpoint restart, then failed
I2C reads used as a pose. None is proven on that robot yet. Queen Bee shares the risk (the same Pinpoint V2, Pedro
3.0.1, mecanum on printed plates), so this spec now has a start-pose and gyro-zero protocol (new section 6.6), a
stricter odometry guard (6.2), a two-window heading cross-check that holds the robot instead of letting it spin
(6.4, 6.6.6), and the tests that reproduce the race (18.1, 18.2). Section 20.6 lists the edits and what is still
unproven.

**The 2026-12-11 fix pass changed who fuses.** The final `ROADMAP.md` (item 11) says INTEGRATE odometry plus vision
with `KineticPoseEstimator` and BUILD only the distance-sensor part, and Kinetic asked its beta robot to run the
estimator in SHADOW and then APPLY (`INTEGRATION.md` 4.2 item 3). The earlier version of this file tagged all fusion
BUILD (Queen Bee's own `QbFusion` 3-state filter), which rebuilt a feature Kinetic ships in 1.9.0. Now:
`KineticPoseEstimator` is the odometry-plus-tag fusion (INTEGRATE). Queen Bee feeds it the turret- and
lift-corrected robot pose that its own camera chain and tag solve compute from the per-tilt HIVE tag map (BUILD,
because Kinetic plans no moving camera and no tilting tag sets). Queen Bee keeps BUILD only for what Kinetic does not
plan: the wall-sensor and contact corrections (`RangeLayer`) and the pose uncertainty readback (`PoseUncertainty`).
APPLY is gated on the sim and replay comparison (12.3), not on gaps G5 and G10. Keeping `QbFusion` instead would
override a FINAL ROADMAP verdict, so it is only a user question (20.1 item 5).

Robot: Queen Bee, FTC team 38063's 2026-27 BIOBUZZ robot (concept H). Rules: Competition Manual TU13.

## 0. How to read this file

**Marks** (the same as `ARCHITECTURE.md`): [VERIFY] = not measured or not checked yet. [est] = an estimate.
[TUNE] = set on the robot or in the sim. [MEASURE] = the team measures it (on a hub or a field, with the KB or FieldLab
card named). [VERIFY with the user] = a decision the user has not made yet. **Priority tags** from the championship
research (`CHAMPIONSHIP-CODE.md` 9): [A] = in the first code milestone, [B] = after the first calibration or first
floor drive (built, off until then), [C] = only if logged data asks for it.

**Kinetic gates.** The Kinetic session's `INTEGRATION.md`, `ROADMAP.md`, and `BETA-TESTS.md` all say STATUS: FINAL,
for the pin `lib/qb-prerelease` at 7128e3c (library tree 7eaa9c5). This spec follows them; `KINETIC-PLAN.md` 0.1 holds
the gap-to-tag table and the KB id map. The 2026-12-12 pass checked every Kinetic call in this file against those files
and, where they are silent, against the pinned source itself (read only: `KineticPoseEstimator.java`, `Kinetic.java`,
`KineticTunable.java`, `KineticInput.java`, `KineticVision.java`, and `auto/KineticFrames.java` at 7128e3c). **No
[VERIFY against INTEGRATION.md], [VERIFY against ROADMAP.md], or [VERIFY against BETA-TESTS.md] mark is left**; a
fact only a hub can settle carries [MEASURE] with its KB card. The library is copied with `INTEGRATION.md` 2.4
(PIN=de5542d since 2026-12-14, 7128e3c before) and checked by its tree hash (2.4 step 5 and 2.5), never by VERSION (every pre-release says 1.8.3); the
app's Code & Deploy "Install/Update Kinetic" is never used on this repo (2.2).

**One-person testing.** Kinetic is redesigning every test and tuning page for one person (`SOLO-TESTING-SPEC.md`).
This file names the results it needs (pod offsets, signs, measured values) and the library APIs, never today's Drive
Tuning or Mechanisms page steps. The Phase C robot-side guards (stall and frozen-localizer stops, gamepad B or BACK
stop, A to confirm, Driver Hub prompts) are not duplicated here; Queen Bee's own test OpModes use `BetaPrompts`
(BUILD as a thin adapter for request G42 until a public `KineticTestGuard` ships, `ARCHITECTURE.md` 14.1; section
19).

**Capability tags** (from `ARCHITECTURE.md` section 0): INTEGRATE (Kinetic has it), WAIT 1.9.0 or WAIT 1.10.0 (thin
adapter until that named release), WAIT (SOLO Phase C re-cut) (the one WAIT without a release number, for Kinetic's
own library OpModes only; its adapter is the checklist headed `KINETIC-GAP SOLO-C`), BUILD (Queen Bee owns it, with the reason; a gap with no planned release is BUILD and its
request stays open).

**Units.** SI inside all localization code (meters, radians, seconds), with a unit suffix on every name (`xM`,
`headingRad`, `sampleNs`). Millimeters appear in this file where they read better; the code uses meters. Inches
appear only at the Pedro, Kinetic, and ported-route boundaries, through `FieldFrames`.

**Sources.** `ARCHITECTURE.md`; `KINETIC-PLAN.md` 13 (Kinetic's estimator); the sensor-cone study
`proposal/h/sensor-shroud/SENSOR-SHROUD.md`; the field values in `data/field.json` (Competition Manual TU13, with
[MEASURE] items in `docs/FIELD-MEASURE.md`) and `MANUAL-TU13.md` (TU13 changes no rule); the final Kinetic files `INTEGRATION.md`,
`ROADMAP.md`, `BETA-TESTS.md`, and `SOLO-TESTING-SPEC.md`; the research `docs/research/championship/CHAMPIONSHIP-CODE.md`
(sections 3, 9.1, and 10) and `docs/research/simulators/SIMULATORS.md` (sections 11.5 and 12); and the skeleton's
`logic/vision`, `logic/field`, and `logic/drive/OdometryCorrection` classes, which this design keeps and adapts.

**Repo.** The repo is public (`Mercy-Robotics/38063-2026-B`, since 2026-12-14; `ARCHITECTURE.md` 0). This file
holds game-manual field values only (decision 2026-12-14), never the field CAD, a model made from it, or a number
measured in it (`INTEGRATION.md` 7 bars field CAD from every repo), and no email address or local user path.

## 1. The short version

1. **Pinpoint odometry is the backbone.** It is reset once in INIT and never written again. Queen Bee never moves the
   odometry; it keeps a correction `T` (an offset from the odometry frame to the field) and moves only `T`
   (the StarterBot rule, kept).
2. **Kinetic's `KineticPoseEstimator` fuses odometry and tags (INTEGRATE).** Each loop it gets the corrected
   odometry pose (`T` applied to the Pinpoint pose), and each accepted Limelight frame becomes one `addVision` call
   with Queen Bee's own solved robot pose, capture time, and per-axis standard deviations. In APPLY mode its
   correction is added to `T` in the same loop. Its own gates (age, buffer, order, spin, speed, allowed tags, std
   devs, field bounds, and last a position jump with recovery frames) run after Queen Bee's; its area and rate gates
   stay off (7.4). It runs in Kinetic's `ftc` frame in inches; `FieldFrames` converts (3.1).
3. **The Limelight rides the turret and the lift,** so Queen Bee builds the camera pose itself for every frame from
   the odometry, turret angle, and lift height **at the frame's capture time** (two 1.5 s history rings). It solves
   the robot pose from the tags' image angles with a tiny fixed-size least-squares solve (`TagSolver`, BUILD), not
   from the Limelight's own botpose, because the only AprilTags on the field ride the tipping HIVE cells.
4. **Heading from tags is allowed** only with tags at least 9 in apart; otherwise the heading standard deviation
   passed to the estimator is huge, so its per-axis gain leaves heading alone. A tag heading far from the odometry
   heading (4 deg in AUTO, 10 deg in TeleOp) is held instead of fused (`HEADING_JUMP`, 8.6 [B]), because the
   estimator's own JUMP gate checks position only. A turret zero error shows up as a heading error, which cancels in
   the aim because the camera and the shooter share the turret (section 8.9).
5. **The four wall sensors give 1-axis fixes** along the wall's normal (BUILD, `RangeLayer`): median of 3 to 5, only
   near a wall and within 10 deg of square, gated at +/-30 mm (user decision; no escape by default). The real
   perimeter is clear polycarbonate with aluminum rails, so long and short readings both have named reasons. The
   useful range is short: `R_CLEAN` starts at 180 mm from the lens for the front and sides [est, VERIFY bench W1].
6. **Contact re-anchors** (GARDEN corner, LOADING ZONE wall, FLOWER dock stop, start pose) are strong 1-axis or
   2-axis updates in the same `RangeLayer`, confirmed by the drive stalling against the contact.
7. **Hub IMU** is a heading cross-check (StarterBot rule: switch if Pinpoint and IMU disagree by more than 5 deg plus
   3% of the turn) and the tilt watch (`TiltWatch`): after a Pinpoint bump it is read every loop for 0.5 s, and while
   the robot is tilted the odometry is trusted less (dead-wheel pods under-count when lifted) and tag frames are
   dropped; a silent IMU is `TILT_UNKNOWN`, never "level" (6.5, championship L3).
8. **Consumers get views, not the estimator:** the shot solver gets the best pose with velocity, acceleration, a
   per-axis uncertainty (`PoseUncertainty`), and fix age; Pedro gets a slewed view that never jumps; the planner gets
   snapshots at decision points; the driver's field-centric heading never changes from vision.
9. **Drift is measured all match** (`DriftMeter`): correction per meter and per turn, innovation statistics per
   sensor, and a post-match summary. Every accept and reject (Queen Bee's and the estimator's) is logged with its
   reason, so "why did the pose jump?" is answered from the log.
10. **Budget:** localization is at most 0.3 ms p95 on the hub per loop [est], the estimator included; zero
    allocation from Queen Bee code (the estimator allocates nothing per loop except when publishing a changed value,
    which is off in competition mode); no extra hardware transactions beyond `ARCHITECTURE.md` section 5.4.

## 2. Capability tags

Tags follow `KINETIC-PLAN.md` 0.1. Sources: `INTEGRATION.md` (INT), `ROADMAP.md` (RM), the pinned source (PIN).

| Capability | Tag | Kinetic piece | Queen Bee side |
|---|---|---|---|
| Fusion of odometry and tag poses | **INTEGRATE** (pinned 7128e3c, from `main`; ships 1.9.0; RM 3 "Drive and localization": Stable, documented; RM 4 item 11) | `KineticPoseEstimator` (PIN): `addOdometry`, `visionTags`, `addVision` with per-axis std devs, `reset`, `mode(SHADOW or APPLY)`, `correctedThisLoop`, `correctionX/Y/Heading`, `lastDecision`, `count`, `maxJumpIn(in, recoverFrames)`, `maxRangeIn`, `fieldBounds`, `send`. No public read of the correction the estimator absorbed in APPLY (INT 1.3, an open library gap), so `QbLocalizer` infers it (4, `EST_FOLD_MISSED`) | `localization/QbLocalizer` drives it; SHADOW, then APPLY after the gate of 12.3 |
| Turret-aware camera pose and tag solve | BUILD (Kinetic's camera-pose helper is HELD on a lane in no train, RM 3 and INT 3(f); its Limelight part is KB-49, BLOCKED; request G5 and L-R3). A static CAMERA point from `KineticRobot.poi` (RM 4 item 11) cannot follow a turret or a lift | Requested | `CameraChain`, `TagSolver`: their solved robot pose is what goes into `addVision` |
| HIVE tag map per tilt state | BUILD (game-specific) | Never Kinetic | `game/TagMap`, `game/HiveModel`, from `data/field.json` and FieldLab (8.1) |
| Wall-sensor and contact corrections | BUILD (no range-sensor fusion in any plan: RM 4 item 11; INT 5 lists `addWallRange` and `addHeading` as a GAP with no plan item; request G10 and L-R2) | Not planned. RM 4 item 11 calls walls through `addVision` "uncertain"; that path is a sim experiment (12.4), not the design, because the estimator's OUT_OF_ORDER and JUMP gates are built for camera frames | `RangeLayer` (`WallUpdate`, `ContactAnchors`) applies gated 1-axis corrections to `T` |
| Pose uncertainty for the shot solver and trust | BUILD (the pinned estimator has no covariance readback, and no plan adds one, RM 3 and RM 4 item 11; its `Fused/stdDevs` topic holds the latest frame's vision std devs and the odometry std devs, not a pose covariance, PIN; request G38, was L-R1) | Not planned | `PoseUncertainty`: a small per-axis variance model (7.2) |
| Fused pose shown as the fused trace | INTEGRATE (`send()` publishes `Field/Fused` with role `FUSED_POSE` and its frame, plus `Fused/decision`, `correction`, `counts`, `mode`, and `stdDevs`, PIN; INT 4.1; `kinetic/gaps/FusedPoseTopic` is dropped) | `KineticPoseEstimator.send()` | Step 15, practice only |
| Wall-sensor rays on the Field widget | BUILD (request G10), drawn with `Kinetic.field` | Requested | `kinetic/gaps/WallRayDrawing` at 5 Hz |
| Vision page | INTEGRATE (publish; shipped, Stable, RM 3) | `Kinetic.vision("Limelight")` filled by hand; the estimator's name `Fused` differs from the camera name, as INT 4.1 requires | Turret-aware robot pose and solve uncertainty (12.1) |
| Odometry trace | INTEGRATE (shipped) | `Kinetic.odometry("Odometry")` (not `Kinetic.pose`, which allocates per call, bug B5) | Raw odometry trace `Field/Odometry`, frame `pedro` |
| Inputs published per IO | INTEGRATE (pinned `item/tpl`; ships 1.10.0; Moving and undocumented, INT 1.2, RM 3; re-checked at each re-pin; KB-45 measures the cost) | `Kinetic.inputs(group, inputs)`, `@KineticInput(role, units)` | `OdometryInputs`, `ImuInputs`, `WallSensorInputs`, `LimelightInputs`, one class per loop in rotation |
| Tunables | INTEGRATE (shipped, Stable; fixed-length array tunables on `main`, in the pin, ship 1.9.0, RM 3) | `@KineticTunable(min, max, step, units, whileRunning)`, `Kinetic.tunables` (the robot enforces the range, PIN) | `QbTuning.Loc` (section 17); changes logged by `TuningShadow` |
| Pod offsets and drive tuning | INTEGRATE (Kinetic Drive Tuning with the Pedro 3 profile, shipped, RM 3; KB-30) | Kinetic's Drive Tuning; its pages are being redesigned for one person (`SOLO-TESTING-SPEC.md`), so Queen Bee depends on its results, not its steps | CAD seeds the offsets; the measured offsets and pod signs win |
| Robot 3D points for the lens and wall sensors | INTEGRATE (pinned `KineticRobot.poi`, format `kinetic.robot3d/1` Settled, RM 3); app 3D pages WAIT 1.9.0 (item/r3d) | `robot3d.json` | POIs move with the components bound to `Turret/Measured` (deg) and `Lift/Measured` (in); until a POI can follow a component (request G2), `RobotGeometry` moves the lens POI in code |
| Pit sensor watch (IMU, front REV 2m) | INTEGRATE (pinned item/dg `TesterWatch`; ships 1.9.0) | Device Tester sensor watch: no team-code call, only the "Kinetic Device Tester" OpMode in the build (RM 3); at most 4 sensors at 10 Hz (INT 1.2); the pinned watch reads only IMU, I2C distance, switch, and color sensors | Robot Check watches the hub IMU and the front REV 2m there; the Pinpoint and the three analog wall lasers are not watch kinds, so `PortCheck` (BUILD) reads them; KB-05 records which kinds report |
| Pre-match self-check flags | WAIT 1.9.0 (item/dg, in progress W19 to W21, RM 3) | Planned | Thin adapter publishes `Check/Loc*` pass flags |
| Test Day checklists | INTEGRATE (shipped) | Test Day Markdown | Localization steps in `docs/ROBOT-CHECK.md` |
| Uncertainty ellipse drawn with a pose | BUILD (`Loc/Sigma*` number topics); request G38 (was L-R1, section 20.4) | Requested | `Loc/Sigma*` number topics |
| Input log, replay, drift report | BUILD (an on-robot WPILOG logger and AdvantageKit-style replay are NOT PLANNED, RM 3 "Logs and replay"); viewing is INTEGRATE (WPILOG import, shipped) | Kinetic opens WPILOG | `InputLog`, `ReplayHarness`, `LocReport` |
| Robot-side guards for test runs (stall and frozen-localizer stop, stop buttons, A to confirm, Driver Hub prompts) | WAIT (SOLO Phase C re-cut) for Kinetic's library OpModes (`SOLO-TESTING-SPEC.md` 5); BUILD for Queen Bee's own OpModes (request G42) | Planned only for Kinetic's own test runner | Queen Bee's own test OpModes use `kinetic/gaps/BetaPrompts` (headed `KINETIC-GAP G42`; its frozen-localizer stop uses the Pinpoint pose speed, `ARCHITECTURE.md` 14.1); localization builds no other stop of its own for test runs |
| IMU heading and tilt in the estimator | BUILD (INT 5: `addHeading` is a GAP with no plan item; RM 4 item 11: "extra IMU weighting" is in no plan) | Not planned | `HeadingCheck` (6.4) and `TiltWatch` (6.5) |

## 3. Frames, numbers, and time

### 3.1 The field frame

Localization works in the **team field frame in meters**: origin at the inside corner of the red ALLIANCE wall and
the audience wall, on the tile top; +x toward the blue wall; +y away from the audience; +z up; heading 0 = +x,
counter-clockwise positive. This has the same origin and axes as Kinetic's `pedro` frame
(origin at the red-wall and audience corner, `INTEGRATION.md` 4.1), in meters; `FieldFrames`' known-answer tests hold
it. Blue-side elements are the half-turn image
`(L - x, L - y, h + pi)`. A field-center frame (local printouts only) uses the same axes with the origin at the field
center: team = center + (S/2, S/2).

**The estimator's frame.** `KineticPoseEstimator` runs in Kinetic's `ftc` frame (`frame("ftc")`,
`visionFrame("ftc")`), inches, origin at the field center, +x toward the audience wall, +y from the red wall toward
blue (`INTEGRATION.md` 4.1; `KineticFrames`, PIN). `FieldFrames` converts both ways with the one field size
`S` = `field.size` in inches (144 in nominal, Competition Manual TU13 9.2; [MEASURE]; `ARCHITECTURE.md` 12):

```
team (m) -> ftc (in):   x_ftc = S/2 - y / 0.0254,   y_ftc = x / 0.0254 - S/2,   h_ftc = h + pi/2
ftc (in) -> team (m):   x = 0.0254 (y_ftc + S/2),   y = 0.0254 (S/2 - x_ftc),   h = h_ftc - pi/2
```

Both the odometry and the vision pose are passed in `ftc`, so the estimator never converts frames itself. Its
`fieldBounds` half-width also sets the field size it would use for a conversion (`2 x halfWidthIn`, PIN), so it is
set to `S/2`, never a literal 72 (one field size; `ARCHITECTURE.md` 12, Kinetic risk R2). `INTEGRATION.md` 4 writes
the conversion with 72 in (the nominal 144 in field); the pinned `KineticFrames.toPedro("ftc", S, ...)` uses S/2, and
the app converts the estimator's `ftc`-frame `Field/Fused` with the project's `fieldSizeIn`, which Queen Bee's project
sets to S (`ProjectSyncTest`), so `Field/Fused` and the `pedro` traces line up. Its bounds check runs in
the `ftc` frame (`|x| > halfWidthIn + marginIn` is OUT_OF_FIELD, PIN), so `fieldBounds(S/2, S/2, 2)` matches the
wall faces with a 2 in margin.

### 3.2 Field numbers localization uses (game-manual values and [MEASURE] defaults)

| Item | Value | Source |
|---|---|---|
| Field size `L` (wall inside face to inside face) | `field.size`: 3.6576 m (144 in) default [MEASURE] | Competition Manual TU13 9.2 (approximately 144 in; 9.1: +/- 1 in) |
| Contact plane (bottom rail face) | `field.railInset` inside the wall face on every wall (one value, read from `FieldConfig`, `CONFIG-GEN.md` 4.7); 0 until measured [MEASURE] | 9.2 gives one wall plane; no rail value |
| Wall panel and wall top | `field.wallTop` 304.8 mm (12 in), a round planning value, not a manual number; the clear panel must cover the wall-sensor lens heights (z 256 and 153.5 mm) [MEASURE in FL-04 and bench test W1, FL-LOC-6: this sets the clean range, 9.1] | No manual value (`docs/FIELD-MEASURE.md`) |
| AprilTags | Only on the 4 HIVE CELL bottoms: 36h11, 82.55 mm (3.25 in), 4 per CELL; **red rear 30 to 33, red audience 34 to 37, blue audience 38 to 41, blue rear 42 to 45**; no perimeter tags. The map per tilt state is in 8.1. The order inside each group of four is not in any source [VERIFY FL-LOC-5 and KB-38] | Competition Manual TU13 9.9 (`tag.idFirst`) |
| HIVE pivot | Axis parallel to x at y = S/2, z **1.11633 m** (43.95 in); red HIVE center x **1.514729 m**, blue **2.142871 m** (S/2 -/+ 49.46/4 in: the 49.46 in frame centered on the field, each HIVE centered in its half) [MEASURE `hive.redCenterX`, `hive.blueCenterX`] | Competition Manual TU13 9.6 |
| Tilt states | Each HIVE rests in one of two tilt states about its pivot; in a tilt state the tags of both CELLs face down, toward the raised CELL's side. The tilt angle and the tag faces' direction are not in the manual [MEASURE with FieldLab, FL-LOC-5]. Whether a real match starts with the audience or the rear CELL raised is [VERIFY against the TU13 setup figure]. The robot does not depend on it: the INIT frames' tilt-state fit (8.7) tells `HiveModel` the real state before START | Competition Manual TU13 9.6 and 9.9 |
| UP and DOWN tag rows | Out from the pivot plane on the CELL's own side and height of each row's tag centers: UP `hive.tagRowUp` (0.39116 m, z 1.237615 m), DOWN `hive.tagRowDown` (0.39116 m, z 0.946785 m) [MEASURE with FieldLab] | Derived: out = `hive.aimOut` (18.8/2 + 12/2 in, 9.6); z midway between the pivot (43.95 in, 9.6) and the up CELL lip (53.5 in, FAC 1.13), and between the lowest point (30.6 in, TU01) and the pivot |
| Tag centers along the sticker | -190.5, -63.5, +63.5, +190.5 mm in ID order (toward +x on audience CELLs, -x on rear CELLs) [MEASURE, `tag.offsetAlong`] | Derived: the 20 in CELL width in four equal slots (9.6, 9.9) [VERIFY order and spacing, FL-LOC-5] |
| FLOWER axes (team inches) | red wall (2.0, 48.0), rear (48.0, 142.0), blue wall (142.0, 96.0), audience (96.0, 2.0) at the defaults; each axis `flower.axisFromWall` (2 in) from the wall face [MEASURE] | Derived from 9.2 and 9.7 (`flower.redWallAxis`, `flower.audienceAxis`; the blue pair by the half turn) |
| FLOWER footprint at the wall | Base plate and wall bracket: no manual size [MEASURE on a real FLOWER]. The wall sensors skip `flower.bracketAlongWall` (8 in default: the 4 in opening plus 2 in each side, 9.7 and twice the 9.1 tolerance) about each axis | `docs/FIELD-MEASURE.md` |
| GARDENs | red: x 0 to 23 in along the audience wall, a 2 in tape strip (`zone.gardenRed`) [MEASURE]; blue: the half-turn image on the rear wall | Competition Manual TU13 9.3; FAC 3.5 to 3.8 |
| LOADING ZONEs | red: x 0 to 11 in, y 96.5 to 119.5 in (`zone.loadingRed`, the 23 in zone centered on TILE A5) [MEASURE]; blue: the half-turn image | Competition Manual TU13 9.3; FAC 3.4; EFG 8.3 |

`emit.py` writes these into `generated/QbConfig.Field` and `game/FieldGeometry` from the committed JSON. No field CAD
file is read by any committed tool.

### 3.3 The robot frame and the sensor mounts

Robot frame: origin at the footprint center on the floor, +x forward (the intake end), +y left, +z up. The robot is
a 452 mm square (shield faces at +/-226 mm). The wheel-pattern center is 47.5 mm behind the origin (turns in place
move the origin on a 47.5 mm circle).

| Device | Mount (robot frame, mm) | Status |
|---|---|---|
| Pinpoint pods (goBILDA 4-bar) | X pod offset -84, Y pod offset -195 (goBILDA convention, tracking point = robot origin) | CHANGING (R19 b moves both pods to a rigid member); the offsets measured with Kinetic's Drive Tuning win (KB-30; by result, not by page step) [MEASURE] |
| Pinpoint computer | (-167, -80), flat on the belly | LAYOUT |
| Hub IMU | Control Hub vertical on the left, USB up, logo facing -y | LAYOUT [VERIFY on the hub]; chip [VERIFY] |
| Turret axis | (-100, 0), vertical | LAYOUT |
| Limelight lens at turret 0, lift 0 | CAD (-99.9, +95.0, 424.9); the code constant uses the user's fixed 100 mm lateral (decision 8b); the mount calibration (8.9) only checks it and warns | FINAL (100 mm, decision 8b); the CAD's 95.0 lens value is only a note (`ARCHITECTURE.md` 24 item 7, README A7) |
| Limelight aim at turret 0 | yaw 180 deg (looks along the shot, -x), pitch 36 deg up, roll 90 deg (portrait) | FINAL (decision 8b); image rotation setting [VERIFY in the Limelight UI] |
| Lift | raises the whole turret module 0 to 150 mm (lens z 424.9 to 574.9) | FINAL |
| `wallFront` (REV 2m, CH I2C 2) | lens (210, 0, 256), beam +x | LAYOUT |
| `wallLeft` (goBILDA 3124, CH analog 3) | lens (0, 205, 256), beam +y | LAYOUT |
| `wallRight` (goBILDA 3124, EH analog 1) | lens (0, -205, 256), beam -y | LAYOUT |
| `wallRear` (goBILDA 3124, EH analog 3) | lens (-210, 0, 153.5), beam -x | LAYOUT |

All four wall sensors sit on their side's midline (user decision). Section 9.4 shows why that matters: a midline
sensor's reading does not depend on the robot heading near square, so each reading is a clean 1-axis fix.

With the turret hand-set on its -200 deg stop before AUTO, the camera looks 20 deg right of the robot's forward
direction (yaw 180 - 200 = -20 deg) [VERIFY the turret sign convention].

### 3.4 Time stamps

- `Clock` is read once per loop (`ARCHITECTURE.md` 5.1). Hardware IOs stamp their own samples with the system
  monotonic clock (`System.nanoTime()`) and store the stamp **in the Inputs** (`sampleNs`), so replay sees the same
  numbers. Logic never reads a clock. **One time base:** the estimator reads no clock; its ages are the newest
  odometry time minus the capture time (PIN), so every time passed to it must be on the same base
  (`System.nanoTime()` on the hub, `INTEGRATION.md` 4.1; the logged or sim clock in replay and the sim). A capture
  time on another clock is refused by its age and buffer gates.
- **Pinpoint:** `OdometryInputs.sampleNs` = the stamp right after the Pinpoint read. The Pinpoint updates at about
  1500 Hz inside, so its pose is under 1 ms old at the read [VERIFY].
- **Turret and lift:** `MechanismHistory` uses the bulk-read stamp of the hub that carries the encoder (turret on the
  Control Hub, lift on the Expansion Hub).
- **Wall sensors:** sample time = read stamp minus the sensor's latency `WALL_LATENCY_MS` (about 30 ms [est]; the
  ranging budget of these lasers is about 33 ms [VERIFY]; FieldLab measures it, section 13.4). The front REV 2m is
  read non-blocking (`ARCHITECTURE.md` 5.5): its range is read only when the result-ready status says a new
  measurement is ready, so a front sample is stamped at that read and counts as fresh only then (about every 33 ms,
  never every loop); FL-01 measures what one status poll and one range read cost.
- **Limelight [A] (championship L1):** capture time = the result's hub stamp `getControlHubTimeStampNanos()` minus
  (`getCaptureLatency()` + `getTargetingLatency()`), plus a constant `LL_TIME_TRIM_MS` measured in FieldLab (section
  13.4). The older form, read stamp minus (staleness + capture latency + targeting latency), is computed and logged
  beside it; FL-LOC-3 picks one (`LL_TIME_SOURCE`, 8.3). The getter names are from the FTC SDK Javadoc (Hardware
  10.3.0; `CHAMPIONSHIP-CODE.md` 3.9). Open: that the hub stamp is on the `System.nanoTime()` base, and the staleness
  getter's name and whether it counts from receipt [MEASURE in FL-LOC-3]. The frame key is `getTimestamp()`.

Example: a capture age of about 40 ms [est] at 1.2 m/s is 48 mm of robot motion, and with the turret turning at
120 deg/s it is 4.8 deg of camera yaw, about 170 mm sideways at 2 m. That is why every camera frame is matched to the
odometry and the turret **at its capture time**.

## 4. Where localization runs in the loop

Localization is step 5 of `ARCHITECTURE.md` 5.1 ("Fusion: PoseState and PoseViews"). Its inputs were read in step 3
and logged in step 4.

```mermaid
flowchart TD
  IN["Step 3 inputs (logged): OdometryInputs, ImuInputs, TurretInputs, LiftInputs, WallSensorInputs, LimelightInputs"] --> H1
  H1["5a Push OdomHistory and MechanismHistory"] --> H2["5b Odometry health: status, rate, frozen, reset jump, bump, slip; TiltWatch"]
  H2 --> P["5c PoseUncertainty.predict from the odometry delta (tilt term while TILTED)"]
  P --> HC["5d HeadingCheck (only on a fresh IMU sample)"]
  HC --> RL["5e RangeLayer: ContactAnchors (at most 1), then WallUpdate FRONT, LEFT, REAR, RIGHT (at most 4); moves T"]
  RL --> EO["5f est.addOdometry(T applied to the odometry, ftc inches, sample time)"]
  EO --> TU["5g TagUpdate: newest frame, Queen Bee gates, then est.visionTags and est.addVision (at most 1)"]
  TU --> FO["5h APPLY only: fold est.correction into T"]
  FO --> PS["5i PoseState: best pose = est.x, y, heading; velocity, acceleration, uncertainty, ages, trust"]
  PS --> PV["5j PoseViews: Pedro slew, driver heading, planner marks"]
  PV --> DM["5k DriftMeter and event records for the log"]
```

Rules:
- **Fixed order** (anchors, walls, odometry into the estimator, tags) and fixed face order, so replay is bit for bit.
  The estimator is deterministic: it has no clock of its own, and every time stamp it sees comes from the logged
  Inputs (checked in the pinned source: STALE is the newest odometry time minus the capture time). Its settings come
  from `QbTuning` (`tunable(false)`); a logged `TuningShadow` change pushes the new value to its setter
  (`ARCHITECTURE.md` 8.1), so replay sees the same gates.
- **One clock, no rewinding.** The estimator keeps its own 1.5 s odometry ring (`bufferSeconds(1.5)`) and compares
  each tag pose with the fused pose at the frame's capture time. Wall and contact updates use `OdomHistory` the same
  way (7.3). No history replay is needed.
- **One change to `T` per loop.** In APPLY the estimator finds its applied correction as a jump in the next odometry
  pose: the new pose against a linear and a quadratic prediction, matched to the whole offset or to this loop's
  correction within 20% of its size (heading counted as 10 in per radian; corrections under 0.002 in are never looked
  for; PIN). So `RangeLayer` skips the loop right after a folded estimator correction (walls use a median, so a
  skipped loop costs nothing), and the jump it sees is only the estimator's own. The source warns that a sharp start
  or stop in that loop can hide the jump, so the correction then counts twice until later frames remove it;
  `QbLocalizer` detects that case (the fused pose moved by more than half the fold) and logs `EST_FOLD_MISSED` (12.3).
  It has to infer this, because the library has no public read of the absorbed correction (`INTEGRATION.md` 1.3,
  request G40, was L-R5).
- **HIVE state from the last loop.** `TagUpdate` uses `HiveModel`'s state from the previous loop (step 6 runs after
  step 5). `HiveModel` changes state only after its own confirmation, so a one-loop lag is safe and deterministic.
- **Nothing here touches hardware.** The estimator is a pure library object (no hub calls); its `send()` runs only in
  step 15 with competition mode off.

## 5. Inputs

All Inputs classes are plain public fields, reused every loop, logged with explicit `write` and `read` methods, and
published with `Kinetic.inputs(group, inputs)`, one class per loop in rotation (`ARCHITECTURE.md` 6.1). That call is
in the pin (`INTEGRATION.md` 1.2, from `item/tpl`; ships 1.10.0; Moving): it publishes every public instance field
(numbers, booleans, strings, enums, number and boolean arrays, and one nested level), reads the field list by
reflection once per class, allocates nothing when nothing changed, and does nothing in competition mode (pinned
`Kinetic.java`). KB-45 measures its cost on the hub [MEASURE].

| Inputs class | Fields | Transactions per loop |
|---|---|---|
| `OdometryInputs` | `connected`, `status` (READY, CALIBRATING, NOT_READY, FAULT codes [VERIFY driver enum]), `deviceHz`, `xMm`, `yMm`, `headingRad` (Pinpoint frame), `vxMmPerS`, `vyMmPerS`, `omegaRadPerS`, `sampleNs` | 1 (position and velocity in one read [VERIFY Pinpoint V2 bulk window]) |
| `ImuInputs` | `connected`, `fresh` (read this loop), `burst` (a burst read, 6.5), `yawRad`, `pitchRad`, `rollRad`, `sampleNs` | about 0.04 (every 25th loop; every 5th in IMU-heading mode, section 6.4), plus 1 per loop during a burst (0.5 s after a `BUMP`, or while another owner requests one, 6.5) |
| `TurretInputs`, `LiftInputs` | raw counts, counts per second, `connected`, `sampleNs`; zero state comes from `TurretZero` and `LiftMachine` | 0 (in the bulk reads) |
| `WallSensorInputs` | per face: `connected`, `fresh`, `raw` (volts for the analog lasers, mm for the REV 2m), `timedOut` (REV 2m `didTimeoutOccur()`, `SENSOR_TIMEOUT` in 9.3 [B]), `sampleNs` | 0 for the three analog lasers (bulk read); the front REV 2m is paced (`ARCHITECTURE.md` 5.5) |
| `LimelightInputs` | `connected`, `valid`, `frameKey` (`getTimestamp()`, L1), `pipeline`, `hubStampNs` (`getControlHubTimeStampNanos()`), `stalenessMs`, `captureLatencyMs`, `targetingLatencyMs`, `readNs`, `tagCount` (at most 16, which is also Kinetic's vision cap, `INTEGRATION.md` 4.1), per tag `id`, `txDeg`, `tyDeg`, the no-crosshair `txNcDeg`, `tyNcDeg` (L2), `taPct`, and 4 corners; `stddevMt1` and `botposeTagCount` (L11, logged only [B]); the Limelight's own `botpose` for logging only. The getters (`FiducialResult` corners, area, and no-crosshair angles; no ambiguity getter) are in the FTC SDK Javadoc (`CHAMPIONSHIP-CODE.md` 3.9); KB-07 checks the real result keys (`Fiducial` with `fID`, `fam`, `tx`, `ty`, `ta`) | 0 (USB; the SDK poller thread fills the result; step 3 copies primitives into preallocated arrays) [MEASURE in FL-01 that the SDK getters do not allocate on the loop thread] |

## 6. The odometry backbone

### 6.1 Lifecycle

```mermaid
stateDiagram-v2
  [*] --> Waiting: OpMode INIT
  Waiting --> Calibrating: INIT confirm (the same 1 s hold that confirms the turret zero), then pods and hub IMU still for 1 s (6.6.1)
  Calibrating --> Seeded: Pinpoint reset done and READY; start pose from AutoSelector seeds the offset
  Seeded --> Calibrating: robot moved, or the drift check failed (re-zero once still, 6.6.1)
  Seeded --> Refused: 3 zeros in a row all drift (GYRO_REFUSED; AUTO does not arm)
  Seeded --> Seeded: INIT tag check may refine the seed (8.10)
  Seeded --> Running: START
  Running --> Running: predict and updates every loop
  Running --> Handoff: AUTO ends (pose, offset, covariance saved, 30 s expiry)
  Handoff --> Running: TeleOp INIT finds a fresh hand-off and a continuous Pinpoint pose
  Handoff --> Lost: no fresh hand-off, or the Pinpoint was reset
  Lost --> Running: first lock (3 agreeing tag frames) or a contact anchor
```

- **Reset once, never write.** The Pinpoint is reset (`resetPosAndIMU`, which also calibrates its gyro) after the
  INIT confirm, when the robot has been placed and is still, not at the INIT press, when someone may still be
  carrying it. The reset time (about 0.25 s) and the need for stillness are confirmed by the driver's own warning
  and the goBILDA guide (`AUTO-SPIN.md` 8.1, 2026-12-14). Changed 2026-12-14: the reset no longer fires on the
  confirm itself but on the first second after it in which both pods and the hub IMU are still (`GyroGuard`, 6.6.1),
  and later gyro re-zeros before START use `recalibrateIMU` only, so the position is still written exactly once.
  Nothing writes the Pinpoint pose after that. The start pose lives in the offset `T`. (Change from "set once at
  PLAY", section 20.3 item 3: no device write at the moment the match starts, and the AUTO to TeleOp hand-off needs
  no write.)
- **AUTO arms only when** the Pinpoint is READY, its rate is inside the band, the seed exists, and `GyroGuard` says
  OK (a zero taken while still and a measured drift under `GYRO_DRIFT_MAX_DPS`, 6.6.1) (`AutoSelector` refuses
  otherwise, `ARCHITECTURE.md` 11.1).
- **TeleOp INIT:** if `Handoff` is fresh (under 30 s) and the Pinpoint pose read now is within 25 mm and 1 deg of the
  last AUTO odometry pose, TeleOp keeps the offset and covariance, inflated by (10 mm)^2 and (0.3 deg)^2. If the
  hand-off is fresh but the Pinpoint was reset (app restart), TeleOp re-seeds from the hand-off's fused pose with
  (25 mm, 1 deg). With no hand-off the pose is LOST until a first lock (8.10) or a contact anchor (10).

### 6.2 Each loop

1. `OdomHistory.push(sampleNs, x, y, heading)` and `MechanismHistory.push(...)`.
2. Health (the reading first passes `OdometryGuard`, 6.6.3: a NaN, infinite, or exactly (0, 0, 0) value, a
   `FAULT_BAD_READ`, or a jump the robot cannot make is refused before anything below sees it, and counts as not
   READY):
   - `status != READY` for one loop: skip the predict, hold the pose, grow the uncertainty by the last speed times the
     gap, and count `ODOM_NOT_READY`. **Frozen values** (the same x, y, heading, and device counter for 5 loops while
     the drive is commanded) count as not READY, as in `ARCHITECTURE.md` 7.1. This is match fault handling; it is not
     the Phase C frozen-localizer stop for Kinetic test runs (section 2). For more than 0.5 s, or a pod fault:
     `PINPOINT_LOST` (`ARCHITECTURE.md` 7.1, one rule there):
     trust becomes LOST; Pedro paths and field-relative assists stop; shots continue by camera-relative aim (when the
     Limelight sees tags) or by driver presets; intake, feed, turret, hood, and wheel keep running; the driver keeps
     robot-centric drive with the IMU heading. **This is not FATAL.** FATAL (drive-only) is only for a Pinpoint that
     is missing at INIT.
   - **Return after a runtime loss** (`PINPOINT_BACK`): `status` is READY again for 0.2 s [est]. The Pinpoint may
     come back with a reset pose, so the new odometry is re-seeded: `T` is rebuilt so the fused pose equals the last
     good best pose moved by the IMU heading change (position held), `est.reset(...)` is called with that pose, and
     the uncertainty is set to diag((0.3 m)^2, (0.3 m)^2, (5 deg)^2) [est], so trust is UNCERTAIN until the next
     tag lock (8.10) or contact anchor. Paths resume only at LOCKED or COASTING. Tests: runtime loss of 0.3 s (no
     LOST, coast), 1 s, and 5 s (LOST, then return and re-seed) in `PinpointLossTest` (18.1) and the fault matrix
     (`TEST-PLAN.md` 6.7).
   - `deviceHz` outside 900 to 2000 Hz: alert `PINPOINT_RATE`, process noise x4.
   - **Reset jump** (`ODOM_RESET`): the odometry pose moves more than `1.5 x 1.7 m/s x dt + 50 mm` in one loop, or
     falls to exactly (0, 0, 0) from elsewhere (a Pinpoint brownout). The offset absorbs the jump so the fused pose
     stays where it was; covariance += diag((50 mm)^2, (50 mm)^2, (3 deg)^2); alert. The robot never acts on a
     reset odometry pose (the same rule as the turret and Expansion Hub encoders). **Changed 2026-12-14:** a jump is
     a reset only once it is confirmed: 3 READY readings in a row that agree with each other (within the motion
     limit) at the new pose. A single (0, 0, 0) is a failed read, not a reset: on Pinpoint firmware 3 or newer
     with the driver's default check, a failed REV I2C read (all zero bytes) is saved as pose (0, 0, 0) with status
     NOT_READY (`AUTO-SPIN.md` C3, `GoBildaPinpointDriver.java:368-428`, `:560-585`), and absorbing it into `T`
     would move the fused pose twice (once on the bad read, once on the next good one). With CRC on (6.6.2) such a
     read shows as `FAULT_BAD_READ` instead. A confirmed reset also marks the Pinpoint heading SUSPECT (6.6.7),
     because its power-up gyro zero may have been taken while the robot moved.
   - **Bump** (`BUMP`): the Pinpoint velocity changes faster than 8 m/s^2 [est] (2.5 times the 0.328 g cap) or the
     turn rate faster than 30 rad/s^2 [est] between loops. Changed 2026-12-12 [A] (championship L3 and 9.8): a bump
     no longer adds a fixed covariance. It starts the IMU burst (6.5), and the uncertainty grows only while the burst
     shows the robot tilted, in proportion to the tilt and the step. The pods are unpowered and do not slip with the
     drive wheels; what a hit does to them is lift one, which `TILTED` covers.
   - **Slip and push** (`DRIVE_BLOCKED`, `PUSHED`) [A] (championship L9): the Pinpoint's measured velocity against the
     velocity the drive command asks for (`DriveOutputs` through the drive model). Measured speed under 45% of the
     commanded speed for 0.15 s while the command is over 0.2 m/s [est] is `DRIVE_BLOCKED`; measured speed over
     0.15 m/s for 0.2 s with no command, or more than 0.15 m/s sideways to the command [est], is `PUSHED`. Both are
     events for `ContactAnchors` (10.2), the planner's stuck test, and the log; neither changes `P` (the pods measure
     the real motion either way). The drive encoders are not wired (a drive port carries the turret Through Bore), so
     the wheel-fit skid detector of FRC 3476 does not port.
3. Predict (section 7.2) from the odometry delta since the last loop.

### 6.3 Velocity and acceleration

- Field velocity: `v_f = Rz(dTheta) * v_odo`, `omega_f = omega_odo`, from the Pinpoint's own velocity (the same read).
  Offset corrections are **never** velocity: a correction moves the pose but not `v_f`.
- Light low-pass on velocity, time constant `VEL_TAU_S` = 0.03 s [est, TUNE]; acceleration
  `a = d(v_f)/dt` low-passed with 0.1 s (`ARCHITECTURE.md` 8.2), clipped at 4 m/s^2 [est].
- Velocity is the odometry's; it is good to about 1% [est]. FieldLab measures the noise (section 13.4).

### 6.4 IMU heading cross-check (`HeadingCheck`)

The StarterBot rule, ported, with two changes from the auto-spin research (2026-12-14, `AUTO-SPIN.md` 6.1):
- **Window check (fast faults).** Each fresh IMU sample (every 25th loop, about 2 Hz; every 5th loop, about 10 Hz,
  while AUTO runs, 6.6.6), compare the heading change over the last 2 s from the Pinpoint and from the IMU. If they
  differ by more than `5 deg + 3% x |IMU turn|` on two checks in a row, the check trips.
- **Seed check (slow drift, new).** Also compare the heading change since the seed (the INIT confirm zero, or the
  last re-seed) from both sources. More than `HEADING_SEED_TRIP_DEG` (10 deg [est, TUNE]) for 3 checks in a row
  trips too. A bad gyro zero of 2 deg/s gives only 4 deg in a 2 s window, under the window limit forever, but
  60 deg over a 30 s AUTO; only the seed check sees it. (Patch 04's rule, `AUTO-SPIN.md` 4.1.)
- **The IMU must be healthy before it is believed (new).** The BHI260AP can freeze or reset after a static shock
  (`AUTO-SPIN.md` 6.1; Control Hub OS 1.1.4 only reduces it). An IMU sample is refused, and the cross-check is off
  until the IMU recovers, when: the yaw is bit-identical for 10 samples while the Pinpoint turns more than 5 deg; the
  quaternion is the identity (the SDK's "identity quaternion" fallback); the yaw is exactly 0 after being elsewhere;
  or it jumps more than the robot's top turn rate allows between samples. Each refusal is logged
  (`IMU_FROZEN`, `IMU_IDENTITY`, `IMU_ZERO`, `IMU_JUMP`) and the IMU is re-initialized once every 2 s in the paced
  slot (6.6.7). An unhealthy IMU never trips the check and is never followed.
- **What a trip does.** In TeleOp, as before: switch the heading source to the IMU for the rest of the OpMode (no
  switching back, so it cannot flap). In AUTO, changed: `HEADING_DISAGREE` stops every path with zero drive power
  and holds (6.6.6, README decision R-SPIN-1, default "hold"), because a spin that becomes a stop costs one AUTO,
  and following an IMU that may itself be the faulty source can cost a foul.
- In IMU mode: the IMU slot runs every 5th loop (about 10 Hz; about 0.16 more transactions per loop) and every fresh
  IMU sample is a heading-only update `z = yaw_imu + c_imu` with sigma 0.5 deg [est], where `c_imu` is the IMU-to-field
  offset saved at the last agreeing check. Heading process noise x4. Alert `HEADING_SOURCE_IMU`. The driver's
  field-centric heading switches to the IMU too.
- Position still comes from the Pinpoint (it integrates with its own heading), so IMU mode is a degraded mode: the
  fire gate needs a fresh tag fix, which it needs anyway.
- With no IMU: no cross-check (WARNING at INIT).
- The IMU's pitch and roll are logged for the tip-over check (`ARCHITECTURE.md` sensors F23) and feed `TiltWatch`
  (6.5). They are too slow for camera pitch, so the solve still carries its own pitch unknown (8.5).
- **Pinpoint yaw scalar [B]** (championship L11): Robot Check turns the robot 10 times in place against a wall mark
  and compares the Pinpoint heading change with 3600 deg. `PINPOINT_YAW_SCALAR` (`data/measured.json`, applied with
  `setYawScalar` at INIT) is set only if the error is over 0.3 deg per turn; otherwise it stays 1.0 (the driver's
  documentation says tuning it should rarely be needed, `CHAMPIONSHIP-CODE.md` 3.9).

### 6.5 Tilt watch and the IMU burst (`TiltWatch`) [A]

Championship L3 (and 9.8: never count a missing IMU as level). Pinpoint pods are unpowered dead wheels; when a bump
or a ball under a wheel lifts a pod, it stops turning and **under**-counts. So a tilt raises the odometry's process
noise and pauses tag frames; it never scales the odometry steps (6328's swerve fix, which does not port).

| Item | Rule [est, TUNE] |
|---|---|
| Level reference | pitch and roll at the INIT confirm (robot still on the tiles), saved with the hand-off |
| Tilt | `tilt = acos(cos(dPitch) cos(dRoll))` from the level reference; `tiltRate` = the largest pitch or roll rate over the last 0.3 s (burst samples only) |
| Burst | the IMU is read every loop for `IMU_BURST_S` = 0.5 s after a `BUMP` (6.2), after a routine sample (6.4 cadence) over `TILT_ON_DEG`, and while any owner requests it: AUTO collect legs and spill sweeps (`AUTO-PLANNER.md`, beached escape, championship P2) and, if its measured cost allows, the armed shot (`SHOT-PHYSICS.md` 12.4). A burst is extended while the robot stays TILTED |
| States | `LEVEL`; `TILTED` (tilt over `TILT_ON_DEG` = 2.0, back to LEVEL under `TILT_OFF_DEG` = 1.2 for 0.2 s); `TILT_UNKNOWN` (during a burst, no fresh IMU sample for 0.5 s; or a burst requested with no IMU). Never LEVEL from silence |
| Odometry noise while TILTED | each step adds `(ds * min(1, tilt / TILT_FULL_DEG))^2` to both position axes and `(K_TILT_HEADING * ds)^2` to heading, with `TILT_FULL_DEG` = 4 (about where a pod leaves the tile) and `K_TILT_HEADING` = 0.02 rad per m. `TILT_UNKNOWN` uses `tilt = TILT_FULL_DEG` (fails closed) |
| Tags | `ROBOT_TILTED` (8.6) drops tag frames while the tilt is over `TILT_TAG_MAX_DEG` = 3 or the state is `TILT_UNKNOWN`: the camera pitch and roll are then outside what the pitch prior covers |
| Walls | `NOT_SQUARE` (9.3) also fails while the tilt is over `TILT_TAG_MAX_DEG` (the beam leaves its plane) |
| Outputs | `PoseState.tiltState`, `tiltRad`, `tiltRateRadPerS`, `imuBurst` (11.1): read by the `TILTED` and `ROCKING` fire reasons (`SHOT-PHYSICS.md` 12.4) and the planner's beached test |
| Cost | 1 I2C transaction per loop during a burst only; the routine cadence is unchanged (`ARCHITECTURE.md` 5.5 row "Hub IMU", a change listed in 20.5) |

The burst window is short on purpose: one tilt event lasts a few tenths of a second, and the routine 2 Hz sample is
too slow to catch it (`CHAMPIONSHIP-CODE.md` 3.7).

### 6.6 Start pose, gyro zero, and odometry guard (auto-spin research, 2026-12-14) [A]

Source: `research/auto-spin/AUTO-SPIN.md` (Queen Bee project folder; sections 3, 4.1, 6.1, and 8), verified
2026-12-14. Every rule below answers one of its ranked causes: **C1** a Pinpoint gyro zero taken while the robot
moved (the zero takes about 0.25 s and bakes the turn rate of that moment into the gyro bias; the heading then drifts
for the whole match while the device still says READY, and Pedro turns the real robot to cancel a drift that is not
real), **C2** a Pinpoint restart (static, a power blip, or a loose cable: its settings are lost and it zeroes again,
maybe while handled), **C3** failed or corrupted I2C reads used as a pose, and **C5** a NaN drive power that keeps the
last turn. None is proven on the 38063 robot (`AUTO-SPIN.md` 8.3), so every rule logs enough to prove or clear its
cause (6.6.8).

Today's Queen Bee skeleton is weaker than the StarterBot here (`AUTO-SPIN.md` 6): the Pinpoint is configured once
(`queenbee/subsystems/DriveSubsystem.java:51-57`), its status is never read (`:71-83`), `setPose` writes and assumes
(`:89-96`), the AUTO loop decides before it reads the sensors (`queenbee/opmodes/auto/QueenBeeAuto.java:100-108`),
and nothing zeroes the Pinpoint gyro, so its only zero is the power-up one, taken however the robot was handled when
it was switched on. The M0 to M3 code replaces all of that with the classes below; the skeleton is not edited before
then.

#### 6.6.1 `GyroGuard`: the zero is taken only when the robot is still (C1)

Plain Java, unit-tested, the same rules as the StarterBot patch 01 (`AUTO-SPIN.md` 4.1) plus the hub IMU as a second
stillness witness:

| Rule | Value [est, TUNE] |
|---|---|
| **Still** | Both pods move at most `GYRO_STILL_TICKS` (8 ticks) in a 1 s window **and** the hub IMU yaw rate stays under `GYRO_STILL_IMU_DPS` (0.5 deg/s) over the same window, read every INIT loop (INIT has no loop budget to protect). The IMU leg is new: the pods do not turn when the robot is carried in the air, so the pods alone call a carried robot "still" (`AUTO-SPIN.md` 4.1 behavior changes). With no healthy IMU, the pods alone decide and the INIT line says so |
| **First zero** | Armed by the INIT confirm (right stick 1 s hold, `PORT-MAP.md` 6.4); fires on the first still second after it: `resetPosAndIMU()` (the one position write, F2), then `T` is seeded from the start spot once the Pinpoint is READY again |
| **Drift check** | Over each later still second, the Pinpoint heading change must be under `GYRO_DRIFT_MAX_DPS` (0.3 deg/s), and with a healthy IMU within 0.3 deg/s of the IMU's own change |
| **Re-zero** | After a failed drift check, or after any movement (not still) followed by a new still second: `recalibrateIMU()` (gyro only), then `T` is rebuilt so the fused pose equals the pose just before the re-zero (the robot did not move: the stillness rule says so), the same absorb as a reset jump (6.2). [VERIFY on a hub whether `recalibrateIMU` keeps the heading or sets it to 0; the absorb works either way] |
| **Refuse** | 3 zeros in a row that all fail the drift check: `GYRO_REFUSED`, the AUTO does not arm, and the Driver Station shows `Gyro: DRIFTING 0.9 deg/s, REFUSED: hands off, then hold RS 1 s`. A new INIT confirm starts over |
| **Never moving** | If the robot is never still, no zero is taken and the AUTO does not arm (`Gyro: waiting for still`). This differs from patch 01, which then behaves as today; Queen Bee has no "today" to fall back to, and README decision A9 (no Pinpoint, no motion) sets the same spirit |
| **Moved after the seed** | Pods moved more than 3 in or 5 deg since the seed: the line `Robot moved after INIT confirm: re-place, hands off, hold RS 1 s` and `PLACED` fails (`ARCHITECTURE.md` 7.1) until a new confirm; the gyro still re-zeros once still |
| **Calibrating** | While a zero runs (status CALIBRATING, about 0.25 s), the line shows `Gyro: zeroing`; START waits for it (6.6.4) |
| **Only in INIT** | After START, `GyroGuard` zeros nothing, except the recovery of 6.6.7 (a SUSPECT heading, with the robot stopped and still) |

INIT lines (always one of): `Gyro: OK, drift 0.02 deg/s`, `Gyro: waiting for still (pods 31 ticks/s, IMU 4.2 deg/s)`,
`Gyro: zeroing`, `Gyro: DRIFTING 0.9 deg/s, zero 2 of 3`, `Gyro: DRIFTING ... REFUSED`, and `Gyro: no IMU, pods only`.
The light (`PORT-MAP.md` 6.7) shows row 15, the alliance color ("Ready"), only when `GyroGuard` is OK; until then it
shows row 14, orange solid ("field position unknown").

**Pedro never zeroes the gyro.** Queen Bee's Pedro reads `PedroLocalizerShim` (11.3, `ARCHITECTURE.md` 6.4), not
Pedro's own `PinpointLocalizer`, whose constructor path zeroes the gyro with a 500 ms sleep (default reset mode
`RECALIBRATE_IMU`, `AUTO-SPIN.md` C1: `PinpointLocalizer.java:95-107`, `PinpointConfig.java:25`). If the M1 spike's
fallback ever builds Pedro's `PinpointLocalizer`, its config sets the reset mode to none [VERIFY the 3.0.1 field name].
`NoStrayGyroZeroTest` (18.1) holds it: `recalibrateIMU`, `resetPosAndIMU`, and `new PinpointLocalizer` appear only in
`io/hardware/OdometryIOHardware`, called only through `GyroGuard`.

#### 6.6.2 `PinpointSetup`: write, read back, CRC, and a restart watch (C2, C3)

- At INIT, write the pod offsets, the resolution (`goBILDA_4_BAR_POD`), the directions, and the yaw scalar (6.4), then
  read the offsets back (`getXOffset`, `getYOffset`); a mismatch is read a second time before it counts (a failed
  read returns 0), then everything is written again, at most 3 tries, then `PINPOINT_CONFIG_FAILED` (WARNING; arming
  refused, because a lost strafe direction or offset slides the robot sideways).
- Read `getDeviceVersion()` once; when it is 3 or more, turn on the CRC check (`setErrorDetectionType(CRC)`; firmware
  1 and 2 throw on it, `GoBildaPinpointDriver.java:617-619`). A failed CRC keeps the last pose and sets
  `FAULT_BAD_READ`, so a dead link stays visible (`:470-478`, `:563-567`); the CRC8 of an all-zero read is 0x3A, not
  0x00, so the check catches it (`AUTO-SPIN.md` C3, computed). The INIT screen and the log show `Pinpoint fw N, CRC on`.
  Queen Bee's unit is a Pinpoint V2 (3110-0002-0002, `config/HardwareNames.java:83-84`); its firmware is read, not
  assumed [VERIFY on the owned unit; whether the firmware appends the CRC byte as the driver expects was never tested
  on hardware, `AUTO-SPIN.md` 8.3].
- **Restart watch, INIT and runtime:** a READY to NOT_READY or CALIBRATING change that `GyroGuard` did not ask for
  only schedules a settings read-back (it may be one failed read, `AUTO-SPIN.md` 8.2); offsets read back wrong twice
  = `PINPOINT_RESTARTED`: write the settings again, and in INIT, re-zero once still (6.6.1); at runtime, 6.6.7.
- The settings are never written in a match loop except after `PINPOINT_RESTARTED`, through `SlowWriteQueue`
  (`ARCHITECTURE.md` 5.6), one setting per loop.

#### 6.6.3 `OdometryGuard`: device status and NaN guards (C3, C5)

Plain Java (`PoseGuard` in the research), in `QbLocalizer` step 5a, before history, health, or the estimator see the
reading, and therefore before `PedroLocalizerShim` hands anything to Pedro:

| Check | Refused as (a `RejectReason`, logged with the raw reading) |
|---|---|
| status is not READY | `ODOM_NOT_READY` (as before) |
| status is `FAULT_BAD_READ` (CRC) | `ODOM_BAD_READ` |
| any of x, y, heading, or the velocities NaN or infinite | `ODOM_NAN` |
| exactly (0, 0, 0) while the last good pose was elsewhere | `ODOM_ZERO` (a reset only once 6.2 confirms it) |
| moved farther than `1.5 x top speed x dt + 50 mm`, or turned faster than `ODOM_MAX_TURN_DPS` (540 deg/s [est; MEASURE the robot's top turn rate]) since the last good reading | `ODOM_JUMP` (a reset only once 6.2 confirms it) |
| a heading change with no pod motion over 1 s while still (the Pinpoint integrates its own gyro: a real turn moves both pods on a mecanum chassis) | `ODOM_GYRO_ONLY_TURN`, logged only [B]; it is evidence for C1, not a refusal |

- A refused reading holds the last good pose (the coast of 6.2); Pedro sees the held pose, never the refused one.
- **Fault counting, two rules:** 5 refusals in a row, or `ODOM_FAULT_WINDOW` (6 of the last 20 loops [est, TUNE]),
  stops the current path with zero power, `ODOM_UNRELIABLE`. The window rule is new (StarterBot patch 02): a link that
  fails every 2nd or 3rd read never makes 5 in a row but gives jerky turns. Over 0.5 s of refusals is still
  `PINPOINT_LOST` (6.2). FieldLab and practice logs set the window [MEASURE the real fault rate: the research warns
  6 of 20 could stop a noisy robot that otherwise works].
- **Drive output NaN guard:** `DriveOutputs` (written by `PedroDrivetrainShim` and every assist) turns a NaN or
  infinite power into 0 and logs `DRIVE_NAN` once per OpMode with the source. Pedro's `CachedMotor` skips a NaN, so
  without this a "stop" can become "keep the last turn" (`AUTO-SPIN.md` C5: `CachedMotor.java:22`, `Mecanum.java:49-65`).

#### 6.6.4 START: read first, re-assert the pose, then move (C1, C2, C4)

The skeleton writes the start pose at START and starts the route in the same pass (`QueenBeeAuto.java:88-108`). The
new order, in `AutoProgram.start` and the first loops (`ARCHITECTURE.md` 5.1 keeps "read, decide, write"):

1. **Loop 0 (START):** read every input first. Drive power stays 0. No path is built yet.
2. **Wait for a clean reading:** if `GyroGuard` is CALIBRATING (a PLAY pressed during a zero) or the reading is not
   READY, keep zero power and wait, at most `START_ASSERT_MAX_S` (0.5 s). (Queen Bee writes no position at START, so
   the StarterBot's open risk, "the Pinpoint may drop a position written while it calibrates", cannot happen here;
   only the `T` rebuild waits.)
3. **Re-assert:** on the first READY reading that passed `OdometryGuard`, check it against the seed: within 3 in and
   5 deg of the seeded odometry pose (the robot did not move since the INIT confirm). Then rebuild `T` once more from
   that reading and the start spot, so the fused pose equals the chosen start pose exactly, and set Pedro's starting
   pose from the same value. Pedro's own pose is then read back; it must match within 0.5 in and 1 deg, or step 3
   repeats next loop.
4. **No move on the assert loop:** the first path is built on the next loop at the earliest, and only after the
   heading gate passes (6.6.5).
5. **Give up:** no clean, matching reading within 0.5 s: `START_POSE_NOT_SEEN`, hold with zero drive power, and the
   AUTO continues without motion (6.6.5 "what HOLD means").
6. If the robot hardware does write a pose to a device at START (a fallback, for example Pedro owns the motors after
   the M1 spike, `ARCHITECTURE.md` 6.4), the write is sent again every loop until a READY reading shows it within
   3 in and 5 deg, with the same 0.5 s limit (the research's re-send rule, `AUTO-SPIN.md` 4.1 "worth doing later").

The StarterBot's 3 in and 5 deg check (`RouteExecutor.java:440-475`, `:541-551`) is kept word for word (`PORT-MAP.md` 5
F21).

#### 6.6.5 `HeadingGate`: a heading sanity check before the first path (refuse to spin)

Runs on every loop from START until the first path starts, and again before every path that starts within the
first 3 s of AUTO. All must hold [est, TUNE]:

| Condition | Value | Fail reason |
|---|---|---|
| Pinpoint READY and accepted by `OdometryGuard` for the last 10 loops | 10 loops | `GATE_ODOM` |
| `GyroGuard` OK (a still zero with a passed drift check) | 6.6.1 | `GATE_GYRO` |
| The measured turn rate while drive power is 0 | under 2 deg/s | `GATE_TURNING_AT_REST` (a robot that reads as turning while nothing drives it has a bad zero or is being pushed) |
| The Pinpoint heading against the chosen start heading | within 5 deg | `GATE_HEADING_OFF` |
| With a healthy IMU: the IMU's heading change since the seed against the Pinpoint's | within 3 deg | `GATE_IMU_DISAGREE` |
| With a tag fix accepted since START (or in the last 2 s of INIT): the tag heading against the fused heading | within 4 deg | `GATE_TAG_DISAGREE` |

**What HOLD means.** A failed gate never starts the path. Drive power stays exactly 0 (brake mode), the Driver
Station shows `AUTO HOLD: <reason> (robot will not drive)`, the light shows orange solid (`PORT-MAP.md` 6.7 row 14,
"field position unknown"), and the log has the
reason with every value that failed. The gate is re-checked every loop for 2 s (a NOT_READY that clears in time is
fine); after that the hold lasts for the rest of AUTO. During a hold, AUTO still does what needs no drive motion:
it fires the pre-loads by camera-relative aim if the Limelight sees our HIVE tags (the `PINPOINT_LOST` rule of 6.2:
shots continue by camera-relative aim), and it leaves the mechanisms in their safe AUTO-end state. It never turns in
place to "find" a heading. The forced park and TeleOp are not affected.

#### 6.6.6 In AUTO: the cross-check and the spin watchdog

- **`HeadingCheck` at 10 Hz in AUTO** (6.4): the IMU slot runs every 5th loop during AUTO (about 0.16 more
  transactions per loop, the cost of IMU heading mode, 15). Both the window check and the seed check run. A trip in
  AUTO is `HEADING_DISAGREE`: the path stops, drive power 0, hold for the rest of AUTO as in 6.6.5 (README decision
  R-SPIN-1, default hold; the alternative, continue on the IMU heading, needs a healthy IMU and a tag lock first).
- **`SpinWatchdog`** (plain Java, tested): trips when the drive command asks for nearly full turn
  (`|turn| > 0.8` of the heading controller's output) for 1.5 s while the heading error does not shrink; or when the
  healthy IMU measures more than 90 deg/s of turn for 1 s while the commanded path turns less than 15 deg/s and the
  robot translates under 0.1 m/s (the "turning in place" signature). Trip: `SPIN_WATCHDOG`, hold as above. It
  catches a frozen or wrong heading that the fault rules miss.
- **Pedro's heading-first amplifier** (`AUTO-SPIN.md` 2): with Foresight, a heading error over 11.25 deg gets heading
  power first, and the StarterBot's kP saturates near 13 deg, so a large heading fault becomes a turn on the spot.
  Queen Bee's Pedro tuning keeps that, but the guards above stop the robot before a fault grows that large. The
  heading gain and Foresight settings are logged in the header [VERIFY Queen Bee's own values at drive tuning].

#### 6.6.7 ESD and brownout recovery

| Event | Detection | Recovery |
|---|---|---|
| Pinpoint restart in INIT | 6.6.2 restart watch, or `HubPowerCycle` evidence (the SDK's "regained power" message, [VERIFY the SDK call]) | Settings written again; `GyroGuard` re-zeros once still; `PLACED` must pass again; the INIT line `PINPOINT RESTARTED: settings sent again` |
| Pinpoint restart at runtime | Not READY for 12 or more loops (power-up plus calibration), then READY with a confirmed reset (6.2) | `PINPOINT_LOST` while down; on return: settings written again (`SlowWriteQueue`), re-seed as in 6.2, and the heading is **SUSPECT**: its power-up zero may have been taken while the robot moved. While SUSPECT, paths need the heading confirmed by a healthy IMU (seed check from the re-seed) or a tag lock; otherwise the robot holds as in 6.6.5. The next time the robot is commanded still for 1.5 s and is still (6.6.1 rules), `GyroGuard` re-zeros (`recalibrateIMU`) and absorbs it into `T`; then SUSPECT clears |
| Pinpoint reset button pressed (it resets the pose and re-zeros the gyro, goBILDA guide p. 5) | A confirmed reset (6.2) with no restart evidence | As a runtime restart. The CAD covers the button (`cad/stage2/requests-reliability.md`) |
| Hub IMU frozen, identity quaternion, or reset after a shock | 6.4 health rules | Cross-check off, never followed; re-initialized once every 2 s in the paced slot; back on after 10 healthy samples, with a new seed reference |
| Control Hub module reset or brownout | `CH_RESET` (`ARCHITECTURE.md` 7.2) | As there, plus: the Pinpoint is the first I2C device re-initialized, through `PinpointSetup` (settings read back), and its heading becomes SUSPECT |
| I2C bus lock-up | `I2C_BACKOFF` (`ARCHITECTURE.md` 7.2) | As there; after 10 s of back-off, one device re-initialization per device [VERIFY the SDK call that re-inits a hub I2C device] |
| Wi-Fi drop or Driver Hub disconnect | The SDK stops the OpMode (`AUTO-SPIN.md` ruled-out table) | Nothing to do on the robot: the hand-off is written every loop (`ARCHITECTURE.md` 11.1), and the booklet tells the drive team to re-INIT TeleOp |

#### 6.6.8 What it logs (the proof for the next fault)

Every input is already in the WPILOG (`ARCHITECTURE.md` 15). Added for this protocol:
- **Events** (each with its values): `GYRO_ZERO_START`, `GYRO_ZERO_DONE` (pod ticks and IMU rate over the still
  window), `GYRO_DRIFT` (measured deg/s), `GYRO_REFUSED`, `ROBOT_MOVED_AFTER_SEED`, `PINPOINT_RESTART_SUSPECT`,
  `PINPOINT_RESTARTED`, `PINPOINT_CONFIG_FAILED`, `PINPOINT_FW` (version and CRC state), every `OdometryGuard` refusal
  with the raw reading, `ODOM_RESET` (confirmed), `HEADING_SUSPECT`, `START_ASSERTED` (the reading used and the time
  from START), `START_POSE_NOT_SEEN`, `AUTO_HOLD` (the gate reason and every value), `HEADING_DISAGREE` (both changes,
  window and seed), `SPIN_WATCHDOG`, the IMU health refusals, and `DRIVE_NAN`.
- **Rate:** INIT is logged at the full loop rate from the INIT confirm on (the zero window), not at 10 Hz.
- **A short text copy in the Robot Controller log** (`robotControllerLog.txt`, tag `QB-AUTO`; at most about 15 lines
  per match, written from the log writer thread, never from the OpMode thread): the INIT confirm and each zero with
  its drift, the Pinpoint firmware, the arming line, START (route, alliance, `Gyro` line, IMU state), every hold,
  disagreement, restart, or watchdog with its reason, and the AUTO end summary (fault counts, the heading change by
  Pinpoint and by IMU over the AUTO). Reason: the SDK's own power and communication lines (`HubPowerCycle`,
  "regained power", "battery was too low") are in that file (`AUTO-SPIN.md` 5.2), so one `grep` lines them up with
  Queen Bee's events, and the file survives when a WPILOG was not written or its ring dropped records. It is local, so
  R704 allows it in competition mode.
- **Post-match review** (`PORT-MAP.md` 12): the review page adds "turned in place? read the `QB-AUTO` lines and the
  AUTO heading change, Pinpoint against IMU".

## 7. The correction layer (`T`, `PoseUncertainty`, `RangeLayer`)

Changed in the 2026-12-11 fix pass: the earlier 3-state Kalman filter (`OffsetFilter`) did all fusion. Tag fusion is
now Kinetic's estimator (section 2); this section keeps only what Kinetic does not plan.

### 7.1 State and meaning

- **`T = (dx, dy, dTheta)`**, the offset from the odometry frame to the field (the StarterBot design). It changes only
  at a seed, a reset jump, a range or contact update, or (APPLY only) a folded estimator correction. The estimator's
  input each loop is `T o odo`.
- **Best pose:** the estimator's fused pose `est.x(), est.y(), est.heading()`, converted from inches by
  `FieldFrames`. In SHADOW the estimator keeps its tag correction as its own offset; in APPLY that offset is folded
  into `T` (5h) and the estimator's offset shrinks back toward zero. The best pose is the same in both modes (the
  estimator's documented replay property), so SHADOW is a safe start and APPLY only keeps one shared offset.
- **`PoseUncertainty`:** a 3 x 3 covariance `P` of the best pose **at the robot's current position**, not about the
  field origin. Corrections rotate about the robot, never about the field corner. The estimator has no covariance
  readback (request G38, was L-R1), and the shot solver, the trust states, and the wall and contact gates need one.
- Fixed-size math in `math/Kalman3` (3 x 3, 2 x 2, and 1 x 1 updates, no arrays allocated).

### 7.2 Predict (every loop)

```
odometry delta (odometry frame):   do = p_o(k) - p_o(k-1),   dth = wrap(theta_o(k) - theta_o(k-1)),   ds = |do|
field displacement:                df = Rz(dTheta) * do
Jacobian:                          F = [[1, 0, -df_y],
                                        [0, 1,  df_x],
                                        [0, 0,  1   ]]
process noise (robot axes, then turned into the field):
                                   Q_xy = Rz(theta) * diag(k_al^2 * ds, k_cr^2 * ds) * Rz(theta)^T
                                   Q_th = k_turn^2 * |dth| + k_hd^2 * ds + k_ht^2 * dt_moving
covariance:                        P <- F P F^T + Q   (+ Q_tilt while TILTED or TILT_UNKNOWN, 6.5)
```

A `BUMP` adds nothing by itself (changed 2026-12-12, championship L3 and 9.8): it starts the IMU burst, and only a
measured tilt adds `Q_tilt`.

| Noise term | Meaning | Starting value |
|---|---|---|
| `k_al` | along-track position random walk | 0.015 m per sqrt(m) [est, TUNE]: about 47 mm after 10 m, 95 mm after 40 m with no corrections |
| `k_cr` | cross-track position random walk | 0.010 m per sqrt(m) [est, TUNE] |
| `k_turn` | heading growth per angle turned | 0.003 rad per sqrt(rad) [est, TUNE]: about 1.3 deg after 10 full turns |
| `k_hd` | heading growth per distance | 0.001 rad per sqrt(m) [est, TUNE] |
| `k_ht` | heading growth per second while moving | 0 until FieldLab's still-drift test shows a need [MEASURE] |

A still robot's covariance does not grow (`ds = 0`, `dth = 0`, and `dt_moving` counts only while moving), so a
robot parked for 10 s does not become "uncertain" on its own. `DriftMeter`'s consistency check (13.2) tunes these.
The estimator's own `odometryStdDevs` are set from the same terms at a 1 m reference move [TUNE], so its gain and
`P` start from the same belief.

### 7.3 Updates

**Range and contact updates (BUILD, `RangeLayer`)** are exact 1-axis or 2-axis Kalman updates on `P` that move `T`:

```
innovation:     nu = z - h(x)                (heading parts wrapped to (-pi, pi])
                S  = H P H^T + R
gain:           K  = P H^T S^-1
correction:     delta = K nu                 (delta = (dx, dy, dth) at the current position)
T:              rebuilt so the best pose moves by delta
covariance:     P <- (I - K H) P (I - K H)^T + K R K^T      (Joseph form, keeps P symmetric and positive)
```

A wall measurement describes the robot at its capture time, while `P` is about the robot now. With
`dc = p_now - p(t_cap)` (field frame, from `OdomHistory`), `H_cap = [[1, 0, dc_y], [0, 1, -dc_x], [0, 0, 1]]`;
`dc` is usually under 60 mm, so `H_cap` is close to the identity; it is kept because it is cheap and exact.

**Tag updates (INTEGRATE, the estimator).** The solved pose (8.5) goes to `est.addVision(x, y, h, captureNs,
tagCount, avgRangeIn, area, sx, sy, sh)` with `sx, sy, sh` = the square roots of the diagonal of the solve covariance
plus floors plus the timing term. Caller std devs are used as they are, without the estimator's distance and tag-count
scaling (PIN). Per axis the estimator's gain is `g = q / (q + sqrt(q r))` = `1 / (1 + sqrt(r / q))`, with `r` = the
std dev squared and `q` = the odometry std dev squared times (1 + seconds since the last accepted capture) (PIN). In XY
mode `sh` is 10 rad, so the heading gain is near zero (about 0.0004 at `EST_ODO_STD_RAD` 0.003 one second after a
fix) [calc]. 10 rad is accepted: only a negative or non-finite caller std dev is HIGH_STDDEV (pinned `addVision` Javadoc and
gate 6); `EstimatorWiringTest` holds it on every re-pin. When the estimator accepts, `P` gets an uncertainty-only
diagonal update with the same `R` (it never moves the pose).

| Measurement | `z` | `H` | `R` | Applied by |
|---|---|---|---|---|
| Tag, FULL mode (8.5) | solved (x, y, theta) at capture | (estimator) | solve covariance + floors + timing term | `KineticPoseEstimator` |
| Tag, XY mode | solved (x, y) at capture | (estimator) | solve covariance + heading lever term + floors + timing term; heading 10 rad | `KineticPoseEstimator` |
| Wall | median innovation along the wall normal (9.5) | one row, section 9.4 | sensor + model + wall-plane terms | `RangeLayer` |
| Contact anchor | the fixed axis (and heading at the GARDEN corner) | one or two rows (10.3) | (3 mm)^2, heading (1 deg)^2 | `RangeLayer` |
| IMU heading (IMU mode only) | IMU yaw + `c_imu` | `[0, 0, 1]` | (0.5 deg)^2 | `RangeLayer` |

### 7.4 Gates (in this order)

1. **Source gates** (sections 8.6, 9.3, 10.2): each with a named `RejectReason`.
2. **Tags then go to the estimator,** whose gates run next, in the pinned order: DISABLED, NO_TAGS, frame conversion
   (a non-finite pose is OUT_OF_FIELD), STALE (`maxAgeMs` 100; age = newest odometry time minus capture),
   TOO_OLD_FOR_BUFFER (before the 1.5 s ring, or more than 1.5 s either way, so a capture on the wrong clock is
   refused), OUT_OF_ORDER, SPINNING (`maxSpinDegPerSec` 90) and MOVING (`maxSpeedInPerSec` 47), both from odometry
   over 50 ms either side of the capture, LOW_AREA (off: `minArea` 0), TAG_NOT_ALLOWED (ids 30 to 45, after
   `visionTags`), HIGH_STDDEV (`maxRangeIn` set to `MAX_TAG_RANGE_M` = 118 in for a single tag, so it agrees with
   `TOO_FAR`), OUT_OF_FIELD (`fieldBounds(S/2, S/2, 2)`, 3.1), RATE_LIMIT (off: `minIntervalMs` 0), and last JUMP
   (`maxJumpIn(12, 3)`: 0.30 m, position only, against the fused pose at capture time; after 3 refused frames that
   agree with each other within 12 in, the 4th agreeing frame is accepted, so a real error is fixed) [TUNE] (PIN).
   Its decision code is logged with Queen Bee's. The estimator has no heading jump gate, so Queen Bee's
   `HEADING_JUMP` (8.6) covers heading.
   Queen Bee's own consistency check for tags (`d2` against `P`) is logged for `DriftMeter` and the reject-reason
   confusion matrix (18.2), not used to reject by default, because it would block the estimator's recovery frames.
   It is built as `TAG_INCONSISTENT` (8.6) [C], off (`TAG_D2_GATE_ENABLED` false), and is turned on only if the sim
   and logs show the fixed JUMP gate letting bad frames through (`SIMULATORS.md` 11.5 item 6).
3. **Walls and contacts:** absolute jump gate 30 mm (`OUTSIDE_GATE`, the user's decision), then the consistency gate
   (`INCONSISTENT`): `d2 = nu^T S^-1 nu` over the chi-square limit at 99.7%: 9.0 (1 value), 11.8 (2 values).
   There is no wall escape by default (9.6).

### 7.5 Floors, caps, and trust

- **Floors** on the diagonal of `P`: (5 mm)^2 and (0.05 deg)^2, so the gates never become so tight that they refuse
  everything. 5 mm, not 1 mm [A] (championship L5): about 30 frames a second of the same tags are not independent,
  and they share the tag map's bias (`SIGMA_MAP`, 8.1), so `P` never claims to know the pose better than the map.
- **Trust states** (`PoseState.trust`), from `P` at the current position:

| State | Rule [est, TUNE] | Effect |
|---|---|---|
| LOCKED | position sigma (largest axis) 50 mm or less, heading sigma 1.5 deg or less, and an accepted tag or anchor in the last 5 s | Normal |
| COASTING | as LOCKED but no accepted fix for more than 5 s | Normal; the fire gate still needs its own recent fix (11.2) |
| UNCERTAIN | position sigma over 50 mm or heading sigma over 1.5 deg | Assists that need the pose warn; the planner lowers shot success chances; LED amber pattern |
| LOST | position sigma over 300 mm, or Pinpoint lost (6.2), or no seed | No field-relative assists or paths; AUTO falls back (`PlannerFallback`); shots only by camera-relative aim or presets (`ARCHITECTURE.md` 9.1); mechanisms keep running; orange LED (StarterBot) |

### 7.6 Initial covariance

At the seed (robot touching the start wall, `G304`): in wall axes, normal sigma 3 mm (touching the rail), along-wall
sigma 25 mm [est: hand placement on a tape mark], heading sigma 1.5 deg [est], turned into field axes. Seed pose
along the normal: `226 mm` plus the rail inset (`field.railInset`, from `FieldConfig`) from the wall face (the shield touches the rail) [VERIFY which part touches
first: shields at +/-226 mm or a bumper]. `est.reset(...)` is called with the seed pose in the same step.

## 8. Limelight AprilTag updates (`TagUpdate`, `CameraChain`, `TagSolver`)

### 8.1 The tags ride the HIVE

The only AprilTags on the field are the 16 on the four HIVE CELL bottoms, and they move when a HIVE tips. A fixed
field map (the Limelight's MegaTag map) is wrong after the first TIP. So `game/TagMap` gives each tag's 3D center for
each tilt state of its HIVE, and `TagUpdate` uses the state `HiveModel` believes:

The map, from `data/field.json` (`hive.redCenterX`, `hive.tagRowUp`, `hive.tagRowDown`, `tag.offsetAlong`, and
`tag.idFirst`, Competition Manual TU13 9.9), in the team frame (meters), at the manual-derived defaults [MEASURE with
FieldLab, FL-LOC-5]. A HIVE has two states: AUD UP (its audience CELL raised, its rear CELL lowered) and REAR UP.

| CELL | IDs | Row x | y | z when UP | z when DOWN |
|---|---|---|---|---|---|
| Red audience | 34 to 37 | 1.514729 | 1.43764 | 1.237615 | 0.946785 |
| Red rear | 30 to 33 | 1.514729 | 2.21996 | 1.237615 | 0.946785 |
| Blue audience | 38 to 41 | 2.142871 | 1.43764 | 1.237615 | 0.946785 |
| Blue rear | 42 to 45 | 2.142871 | 2.21996 | 1.237615 | 0.946785 |

```
y = S/2 -/+ out (audience -, rear +); out = hive.tagRowUp[0] when UP, hive.tagRowDown[0] when DOWN
   (both 0.39116 m at the defaults, so y does not change with the state until measured)
tag i center x = row x + s_i,   s_i = (-0.1905, -0.0635, +0.0635, +0.1905) m in ID order
   (toward +x on audience CELLs, -x on rear CELLs; team rule, so the two HIVEs are half-turn images)
tag face normal: down, toward the raised CELL's side [MEASURE the angle with FieldLab]
a TIP swaps UP and DOWN for both CELLs of that HIVE and flips both normals' y sign
```

- Kinetic's BIOBUZZ 3D preset (pinned `app/src/field/presets/biobuzz2026.3d.ts`, read only) uses its own along-plate
  offsets, places tags at the plate center, and orders ids left to right facing each CELL's opening, so the two maps
  can differ in id order and spacing. Neither is checked on a real field: FL-LOC-5 and KB-38 settle it, and the
  measured map wins.
- The blue HIVE is the half-turn image of the red one in `TagMap`; FieldLab measures each HIVE on its own.

- `TagMap` is generated from these measured numbers; FieldLab's measurements of a real HIVE in each tilt state
  override them per tag when present (`data/fieldlab.json`, `ARCHITECTURE.md` 17 item 7), including how far the
  HIVE rests from the nominal state (play at the stops) [MEASURE].
- Each tag has a map uncertainty `SIGMA_MAP` = 5 mm [est] until FieldLab measures it.
- UP-CELL tags face the side the robot shoots from, and the camera looks along the shot, so while aiming at our UP
  CELL the camera sees its tags. DOWN-CELL tags face the pivot plane; they are seen, if at all, from the far side
  under the HIVE (a visibility map from FieldLab says where).

### 8.2 What the camera can see

| Item | Value |
|---|---|
| Limelight 3A image | 640 x 480, about 54.5 x 42 deg field of view [VERIFY from Limelight's docs]; portrait, so about 42 deg wide and 54.5 deg tall |
| Vertical view | 36 deg +/- 27 deg: elevations 9 to 63 deg |
| Height to UP-CELL tags | about 813 mm at lift 0, 663 mm at lift 150 (`hive.tagRowUp` z less the lens z) [MEASURE] |
| Closest horizontal distance with UP-CELL tags in view | about 0.41 m (lift 0), 0.34 m (lift 150) [MEASURE] |
| Tag size in the image | about 54 px at 1 m, 27 px at 2 m, 18 px at 3 m (before foreshortening, about x 0.7 to 0.85 at typical angles) [est] |
| `TOO_FAR` limit | 3.0 m slant range or under 15 px across [est, TUNE from FieldLab's detection range] |

The vertical view never limits use beyond about 0.45 m; range and tag size do.

### 8.3 Capture time

```
LL_TIME_SOURCE = HUB_STAMP (default, championship L1 [A]):
   t_cap = hubStampNs - (captureLatencyMs + targetingLatencyMs) * 1e6 + LL_TIME_TRIM_MS * 1e6
LL_TIME_SOURCE = STALENESS (the older form, computed and logged beside it every frame):
   t_cap = readNs - (stalenessMs + captureLatencyMs + targetingLatencyMs) * 1e6 + LL_TIME_TRIM_MS * 1e6
```

FL-LOC-3 picks the source and the trim (3.4). The hub stamp is expected on the `System.nanoTime()` base the estimator
needs (`INTEGRATION.md` 4.1); until FL-LOC-3 confirms it, the logged gap between the two forms is the check.

- `t_cap` older than the history (1.5 s) or `readNs - t_cap` over `LL_MAX_AGE_MS` = 100 ms [est]: `STALE`.
- `t_cap` later than `readNs` (a frame cannot be captured after it was read): also `STALE` [A] (championship L7); it
  means a wrong clock base or a bad latency field, and the frame is never passed on.
- `frameKey` equal to the last processed one: `DUPLICATE` (each frame is fused once, 9143-A rule). Kinetic's answer to
  G34 (`REQUESTS.md`, 2026-12-12): given the real capture time, which `t_cap` is, the estimator itself refuses a
  second `addVision` with the same capture as OUT_OF_ORDER. Queen Bee keeps this earlier gate anyway, because it
  skips the tag solve and logs the reason; the estimator's refusal is the backstop.
- Only the newest frame is available each loop; frames the loop missed are lost, which is fine (counted).

### 8.4 The camera chain (`CameraChain`)

```
At capture time:  robot pose (x, y, theta) = T o odo(t_cap),  turret angle psi = turret(t_cap),  lift height h = lift(t_cap)

Lens in the robot frame:   l(psi, h) = a + Rz(psi) l0 + (0, 0, z0 + h)
   a  = turret axis (-0.100, 0.000) m
   l0 = lens offset from the axis at psi = 0: (+0.0001, +0.1000) m        [fixed 100 mm, decision 8b; CAD 95.0 mm a note]
   z0 = 0.4249 m
Lens in the field:         C = (x, y, 0) + Rz(theta) l(psi, h)
Camera axes in the field:  R_fc = Rz(theta + pi + psi + dpsi_mount) * Ry(-(phi0 + dphi)) * Rx(rho)
   phi0 = 36 deg pitch up [MEASURE], dpsi_mount = mount yaw trim (calibrated), dphi = pitch error solved per frame (8.5),
   rho = image roll: 0 if the Limelight UI turns the image upright, else +/-90 deg [VERIFY in the Limelight UI and with
   the Robot Check tilt step]
Predicted image angles of tag P (tx positive right, `INTEGRATION.md` 4.1; ty positive up, and whether the angles are
pinhole angles or linear in pixels, [MEASURE in KB-39]):
   v = R_fc^T (P - C);   tx_hat = atan2(-v_y, v_x);   ty_hat = atan2(v_z, v_x)
Measured angles: the no-crosshair angles txNc, tyNc per tag (championship L2 [A]), never tx, ty, so a crosshair
nudge in the Limelight web page cannot look like a mount yaw or pitch error.
```

- **Camera pose unknown** (`CAMERA_POSE_UNKNOWN`): turret zero INVALID, lift zero UNKNOWN, or `EH_LOST` (the lift
  encoder is on the Expansion Hub). No tag fix is used then. (Camera-relative aim still works, `ARCHITECTURE.md` 9.1.)
- **Turret backlash:** the Through Bore reads the turret through the gear train [VERIFY where it sits], so the camera
  yaw can be off by up to the backlash right after the turret reverses. `TURRET_MOVING_TOO_FAST` (8.6) skips frames
  within 0.1 s of a reversal, and `R` carries a backlash term `(TURRET_BACKLASH_DEG / 2)^2` (0.4 deg [est, MEASURE]).
  A Robot Check step that measures the backlash (championship O6, priority C: reverse the turret slowly and time how
  long the CR servos run before the Through Bore moves) is deferred until the data asks for it (`PORT-MAP.md` 11.2);
  until then `TURRET_BACKLASH_DEG` is set by hand from the bench.
- **A second tag camera (championship L14, priority C, deferred):** if one is ever added (for example the front
  webcam running AprilTags), each camera's frames go to `est.addVision` as separate measurements with their own
  capture time, `TagSolver` sigma, camera chain, and reject counters, keyed by a camera id; never pick one camera by
  the largest `ta`. Queen Bee has one tag camera today, so nothing is built.
- The skeleton's `LimelightGeometry` becomes `CameraChain`; its pitch-corrected bearing math is replaced by the full
  rotation above.

### 8.5 The tag solve (`TagSolver`)

A small least-squares fit of the robot pose to the tags' image angles. It uses all tags in the frame together (up to
8; if more, the 8 largest) and the HIVE state `HiveModel` believes.

```
unknowns:   q = (x, y, theta, dphi)       start from the predicted pose at t_cap and dphi = 0
measured:   tx_i, ty_i = tag i's no-crosshair angles (txNcDeg, tyNcDeg; 8.4, championship L2)
minimize:   J(q) = sum_i [ (tx_i - tx_hat_i(q))^2 + (ty_i - ty_hat_i(q))^2 ] / sigma_i^2
                   + (dphi / SIGMA_PITCH)^2
                   [ + ((theta - theta_pred) / sigma_theta_pred)^2     in XY mode only ]
per-tag angle noise:
            sigma_i^2 = SIGMA_ANG^2 + (SIGMA_MAP / r_i)^2 + (|omega_cam| * (SIGMA_T + EXPOSURE / 2))^2
            omega_cam = robot turn rate + turret rate (the camera's yaw rate in the field)
method:     Gauss-Newton, exactly 3 iterations, analytic Jacobian, 4 x 4 (or 3 x 3) Cholesky solve, no allocation
covariance: C_q = (J^T W J + priors)^-1 at the solution; the (x, y, theta) block is passed on
residual:   rms = sqrt(mean of the angle residuals^2), in degrees
```

**Two modes:**
- **FULL** (heading measured): at least 2 tags whose centers are at least 9 in (0.2286 m) apart along the plate (an
  outer tag and a tag on the other side of center), all at least 15 px across. No heading prior. The filter gets
  `(x, y, theta)`.
- **XY** (heading held): one tag, or tags too close together. Heading is held near the prediction by the prior with
  `sigma_theta_pred = sqrt(P_thth + floor^2)`. The filter gets `(x, y)` only, with the heading lever folded into `R`:
  `R_xy += g g^T sigma_theta_pred^2`, where `g` is how the solved position moves per radian of heading (about the range
  times the sideways unit vector). This is the MegaTag2 idea done with Queen Bee's own camera chain; the solved heading
  is never fed back (that would be a feedback loop, the user's FRC rule).

**Why a pitch unknown.** Range comes from two places: the tags' elevation (precise, but a 1 deg pitch error moves the
range about 100 mm at 2 m) and the tags' spread (insensitive to pitch, about 20 mm sigma at 2 m with a 330 mm
baseline [est]). The pitch unknown `dphi`, with a prior `SIGMA_PITCH` (0.3 deg plus 1.5 deg per g of measured
acceleration [est]), lets the solve blend both, so robot pitch under braking, lift wobble, and mount error do not
turn into range error.

**Expected accuracy** (one frame, four UP-CELL tags, lift 0) [est, MEASURE in FieldLab 13.4]:

| Horizontal distance | Position sigma | Heading sigma |
|---|---|---|
| 1.0 m | about 8 mm | about 0.3 deg |
| 2.0 m | about 18 mm | about 0.5 deg |
| 3.0 m | about 40 mm | about 0.8 deg |

**`R` for the filter:**
```
R = C_q block  +  diag((|v| SIGMA_T)^2, (|v| SIGMA_T)^2, (TURRET_BACKLASH_DEG/2)^2)  ,  then floors:
    position sigma >= 15 mm, heading sigma >= 0.5 deg  [est, TUNE by NIS, section 13.2]
```

The skeleton's `TagBearingFix` (crossing of bearing lines) stays as a JUnit cross-check for `TagSolver`.

**The hard case** (championship L12 [A]): the four tags of a CELL lie in one row, so at 3 m the solve sees a short,
nearly collinear baseline. `TagSolverTest` (18.1) runs that row at 3 m with a 1 deg pitch error and the loosest
pitch prior, and the solve must stay inside the 8.5 table's 3 m row or report XY mode.

### 8.6 Tag gates

Every rejected frame is logged with one `RejectReason` (the first that fails, in this order) and counted.

| Reason | Rule [est, TUNE] |
|---|---|
| `LL_DISCONNECTED` | `connected` false (alert after 0.5 s) |
| `WRONG_PIPELINE` | pipeline index not the AprilTag pipeline (a switch takes a frame or two) |
| `NO_TAGS` | no tags, or `valid` false |
| `DUPLICATE` | same `frameKey` as the last processed frame |
| `STALE` | capture age over 100 ms, older than the history, or a capture time later than `readNs` (8.3, L7) |
| `CAMERA_POSE_UNKNOWN` | turret zero INVALID, lift zero UNKNOWN, or `EH_LOST` (8.4) |
| `ROBOT_TILTED` [A] | tilt over `TILT_TAG_MAX_DEG` = 3 deg, or `TILT_UNKNOWN` (6.5, championship L3) |
| `UNKNOWN_TAG` | an ID outside 30 to 45 (that tag is dropped; the frame goes on if others remain) |
| `HIVE_STATE_UNKNOWN` | `HiveModel` has no confident state for that tag's HIVE (that HIVE's tags are dropped) |
| `TAG_ON_MOVING_CELL` | that HIVE is mid-tip (swing about 0.6 s plus settle about 1.5 s [VERIFY]) or its tags fit neither tilt state (8.7) |
| `NOT_GOAL_TAG` [B] | while a shot is armed and the frame holds 2 or more tags of the target CELL, the other tags are dropped and the solve uses only the target's (254's exclusive tag, championship L8; `PREFER_GOAL_TAGS`, off until the first calibration). The pose is then best relative to what is being scored on, and a tipped other CELL cannot pull it |
| `TURNING_TOO_FAST` | camera yaw rate in the field `|omega + psi_dot|` over 90 deg/s (blur and timing), taken as the **maximum** over the window from `t_cap - EXPOSURE_MS` to `readNs` (exposure plus latency) from `OdomHistory` and `MechanismHistory`, not the value at one instant [A] (championship L4) |
| `TURRET_MOVING_TOO_FAST` | turret rate over 120 deg/s, the maximum over the same window [A] (L4), or a turret reversal in the last 0.1 s (backlash) |
| `MOVING_TOO_FAST` | robot speed over 1.2 m/s at `t_cap` |
| `TOO_FAR` | every tag beyond 3.0 m slant or under 15 px |
| `RESIDUAL_TOO_BIG` | solve residual over 0.5 deg rms (a bad detection or the wrong tilt state) |
| `PITCH_SOLVE_OFF` [A] | the solved pitch error `|dphi|` over 3 times its prior `SIGMA_PITCH` at the measured acceleration: the robot is not flat on the tiles or the mount moved (Queen Bee's form of the "flat on the floor" gate, championship L7) |
| `OUT_OF_BOUNDS` | the solved footprint is more than 50 mm outside the field, or the robot center is inside the HIVE frame footprint |
| `HEADING_JUMP` [B] | FULL mode only: the solved heading differs from the odometry heading at `t_cap` by more than `HEADING_JUMP_AUTO_DEG` = 4 deg in AUTO or `HEADING_JUMP_TELEOP_DEG` = 10 deg in TeleOp (971 uses 5 and 30; championship L6). The frame is not dropped: it is demoted to XY mode (position kept, heading held) and counted. Off until the first floor drive (`HEADING_JUMP_ENABLED`) |
| `TAG_INCONSISTENT` [C] | `d2` against `P` over the chi-square limit (7.4); built, off (`TAG_D2_GATE_ENABLED` false) |
| `EST_<reason>` | refused by the estimator's own gates (7.4); the estimator's reason name is kept |

Accepted frames are logged with their mode (FULL or XY), tag count, the ids that fed the fix (a 16-bit mask for ids
30 to 45, championship L8), range, residual, solved pitch error, innovation, and `d2`.

### 8.7 HIVE tilt states and tags

- For each HIVE with tags in the frame, `TagUpdate` computes the solve residual of that HIVE's tags in both tilt
  states and reports `fitsBelieved`, `fitsOther`, or `fitsNeither` to `HiveModel` (game logic). The two states differ
  a lot (for example 9 deg of elevation at 2 m), so a pose error of even 0.3 m cannot confuse them.
- `HiveModel` (not localization) decides tips (the StarterBot's `HiveTracker` rules: 3 frames over 0.15 s confirm,
  plus the count model). Localization uses only confirmed states, from the previous loop (section 4).
- The opponent's HIVE tags are used when its state is confident (`USE_OPPONENT_HIVE_TAGS` = true [TUNE]).

### 8.8 Camera settings

AprilTag pipeline only during play, 36h11, tag size 82.55 mm; 640 x 480; short exposure to limit blur while driving;
the Limelight's own 3D botpose not needed (turn it off if it lowers latency) [VERIFY]; the SDK poll rate equals the
pipeline's frame rate (`setPollRateHz(LL_FPS)`, about 50 [VERIFY the frame rate in FL-09]), not a fixed 100 Hz,
because polling faster than frames arrive only costs CPU on the hub (`ARCHITECTURE.md` 5.2). The Limelight's stored camera pose is not used. Its MegaTag outputs are logged for comparison only.
(`ARCHITECTURE.md` 8.1 mentions MegaTag2 as an option; this spec does not use it, section 20.3 item 7.) So Queen Bee
never calls `updateRobotOrientation`: the template's per-loop call is a blocking HTTP POST (`INTEGRATION.md` 1.4,
measured by KB-08), and Queen Bee's loop has no use for it.

### 8.9 Calibration and the turret zero check

- **Mount calibration (`MountCalibrator`, desktop and robot, pure Java):** robot placed against walls at 3 marked
  poses facing the HIVE (contact gives the pose), turret at 5 angles each, lift at 0 and 150 mm. A least-squares fit
  of 6 mount values (lens offset x, y, z from the turret axis, yaw trim, pitch, roll) over every tag angle. Run once
  after CAD approval and after any shooter rebuild; values go to `data/measured.json`. The lateral lens offset is the
  exception: it stays the fixed 100 mm constant (decision 8b), the fitted lateral value is only a check, and a
  disagreement shows a warning; the constant changes only if the user says so. On blocks or on the floor with the
  user present (the turret and lift move).
- **Chain check (Robot Check):** robot still at a marked pose with UP-CELL tags in view; turret sweeps slowly through
  +/-60 deg and the lift goes 0 to 150 mm. The solved robot pose must stay within 20 mm and 0.5 deg [est] the whole
  time. A drift with the turret angle means a lens offset or yaw error; with the lift, a lift-height or pitch error.
- **Turret zero error cancels in the aim.** If the turret's zero is off by `b`, the camera's yaw is off by `b`, so
  FULL-mode fixes pull the fused heading toward `true heading + b`. The turret aim command is then off by `-b`, and
  the shooter (on the same turret) points exactly at the target. So Queen Bee lets tag heading in (with a 0.5 deg
  floor), logs the filtered heading residual as `camYawResidRad` (11.1), and shows it as the turret zero check.
- **INIT turret zero check:** with the robot at a known start pose (heading known to about 1 deg from the wall) and
  tags in view, the Driver Station shows `Turret zero check: +0.4 deg (OK within +/-1.5)` [est limit]. It does not
  move anything.
- **Re-home check (decision A5, 2026-12-12; `ARCHITECTURE.md` 7.3):** while the turret zero is INVALID, tag fixes are
  dropped (`CAMERA_POSE_UNKNOWN`), so the fused heading rests on the Pinpoint and the IMU alone. After `TurretRehome`
  sets a new zero on the -200 deg stop, the first FULL-mode tag frames within 5 s are used only for the check: their
  camera yaw residual against that heading must be within +/-3 deg [TUNE], else the re-home is rejected
  (`REHOME_MISMATCH`) and runs once more. Tag frames feed the fusion again once the check passes, or after 5 s with no
  tag in view (logged as an unverified re-home).
- **Range cross-check [B]** (championship L13, 2910's ranged fallback): a second range to the tags from the tag's
  pixel height (its corner rows) through a table built on the practice field at the FL-LOC-4 poses. It is never fused;
  its difference from `TagSolver`'s range is a health number (`Loc/RangeCheckMm`, `DriftMeter`), and a steady gap
  points at a mount pitch, lift height, or map error.
- **tx scale test [B]** (L13): at the FL-LOC-4 poses, remove the parallax first (the lens sits off the turret axis,
  `l0`), then compare the measured tx with the bearing from the known pose. A slope other than 1 means the angle
  model or field of view is off (with KB-39's pinhole-or-linear answer, 8.4).

### 8.10 INIT and first lock

- **INIT seed refinement:** after the seed, if at least 5 FULL frames in INIT agree within 20 mm and 1 deg and fall
  within 100 mm of the seed, their mean is passed once to `est.addVision` with the std devs of one frame (frames
  from a still robot are not independent, so `R` is not divided by 5). This is the "nudged by a recent agreeing
  Limelight fix in INIT" rule.
- **First lock (from LOST):** 3 FULL frames within 0.5 s agreeing within 0.10 m and 6 deg (the StarterBot numbers):
  `est.reset(newest pose)`, `T` rebuilt so `T o odo` equals it, and `P` set from that frame's `R`. Then trust
  follows 7.5. (The estimator's JUMP recovery handles a smaller error while the pose is not LOST.)

## 9. Wall sensors (`WallSensors`, `WallUpdate`)

### 9.1 What the beam really hits

The perimeter is a clear panel with an opaque top rail; the manual gives neither band nor the wall top, so they are
measured on our field (`field.wallTop`, `field.railInset` [MEASURE], 3.2). The front and side lenses sit at z 256 mm and the rear at
153.5 mm, with a 25 deg cone (+/-12.5 deg).

| Distance from a front or side lens (z 256) | What is in the cone |
|---|---|
| under d_rail = (rail bottom - 256 mm) / tan 12.5 deg | clear panel only (its specular reflection; a clear panel can be read through when off square) |
| d_rail to d_top | clear panel plus the opaque top rail (a good return at the wall plane) |
| over d_top = (wall top - 256 mm) / tan 12.5 deg | the top of the cone passes over the wall top: returns from beyond the wall mix in |

So the **clean range** for the front, left, and right sensors is d_top: about **220 mm** (unverified) at the 304.8 mm planning wall
top, and 253 mm with the sensor-cone study's 312 mm wall top [MEASURE the wall top in FL-04; VERIFY on a real
perimeter in bench test W1].
The rear sensor (z 153.5) is limited by balls on the floor: a NECTAR top enters its cone at about 280 mm (study
number, kept); the wall top would allow about 680 mm at the 304.8 mm planning value (unverified until FL-04).
Starting values: `R_CLEAN` = 180 mm (front, left, right; a chosen margin of about 40 mm under the 220 mm planning
figure), 280 mm (rear) [est, VERIFY W1, TUNE]. If W1 shows that the readings stay good farther out, `R_CLEAN` rises; if the
sensors are tilted after W1 (about 6 deg down), the beam model gains a pitch term (`WALL_PITCH_RAD`, 0 now).

**What this means for the robot:** the wall sensors fix the pose only when a face is within about 160 mm of a wall
(the 180 mm starting `R_CLEAN` less the lens inset, 16 to 21 mm inside the face; [est] until W1). That is exactly where precision matters: the start, the GARDEN corner, the
LOADING ZONE, FLOWER docks, and driving along a wall. Away from walls, the tags do the work.

### 9.2 Reading model and calibration

```
analog lasers:  r = WALL_GAIN[f] * volts + WALL_OFFSET[f]        (nominal 1000 mm / 3.3 V, offset 0) [VERIFY bench]
REV 2m:         r = WALL_GAIN[f] * mm_reported + WALL_OFFSET[f]
valid band:     WALL_MIN_MM[f] <= r <= WALL_MAX_MM[f]            (REV about 50 mm min [VERIFY]; goBILDA 3124 [VERIFY])
```

- Gain and offset per sensor come from a two-point check at 100 and 250 mm against a matte board (Robot Check), then a
  wall bias `WALL_BIAS_MM` (0 to 2.3 mm, default 1.1 [est]) from a real panel in FieldLab (the reading lands between
  the panel and the rail face).
- `WallSensors` (subsystem) converts and stamps samples and keeps a short ring of raw ranges per face for the
  docking servo (9.8). Prediction-based flags (blocked, read-through) live in `WallUpdate`, because they need the
  pose (section 20.3 item 11).

### 9.3 Gates (per face, per loop)

| Reason | Rule [est, TUNE] |
|---|---|
| `WALLS_DISABLED` | `WALL_ENABLED` false (pit switch) |
| `SENSOR_DISCONNECTED` | `connected` false, or `EH_LOST` for the right and rear sensors |
| `SENSOR_TIMEOUT` [B] | front REV 2m only: `didTimeoutOccur()` true on the read (the sensor has no signal-strength getter, so this is its only quality flag; championship L10) |
| `STUCK` [B] | the same raw value (to the last count) for 0.5 s [est] while the predicted range changed by more than 20 mm: a held analog value or a frozen sensor (L10) |
| `OUT_OF_RANGE` | reading outside the sensor's valid band |
| `NOT_SQUARE` | the beam is more than `WALL_SQUARE_DEG` = 10 deg from the wall normal, or the robot tilt is over `TILT_TAG_MAX_DEG` (6.5). 10, not 15: inside the +/-12.5 deg cone the perpendicular foot of the wall stays in view, so the reading is the perpendicular distance; past it, the reading becomes a slant distance of unknown shape |
| `NOT_NEAR_WALL` | predicted distance outside `[WALL_MIN_MM + 10, R_CLEAN - 10]` |
| `CONE_HITS_CORNER` | the cone's spot on the wall, plus 30 mm, reaches within the spot of the other wall at a corner |
| `CONE_HITS_FIELD_ELEMENT` | the spot plus 30 mm overlaps a reject zone on that wall: a FLOWER (axis +/-160 mm [est]), and for the rear sensor a GARDEN (balls in its cone) |
| `MOVING_TOO_FAST` | speed toward or away from the wall over 0.4 m/s, or turn rate over 60 deg/s |
| `TOO_FEW_SAMPLES` | fewer than 3 fresh samples in the window (9.5) |
| `NOT_STEADY` | the samples used spread more than 20 mm |
| `BLOCKED` | median innovation under -60 mm: something is in the cone, nearer than the wall (a ball or a robot) |
| `READ_THROUGH` | median innovation over +60 mm: the beam read through the clear panel or over the wall |
| `OUTSIDE_GATE` | median innovation beyond +/-30 mm (the user's gate) |
| `INCONSISTENT` | over the 1-value consistency gate (7.4) |
| `STILL_REPEAT` | the robot is still and this face already gave an update at this spot (9.7) |

The spot on the wall for beam angle `beta` from the normal and perpendicular distance `d` spans
`d * tan(beta - 12.5 deg)` to `d * tan(beta + 12.5 deg)` along the wall from the perpendicular foot (about +/-40 mm at
180 mm square on). `FieldGeometry.wallSegments` lists the clean stretches of each wall, built by `emit.py`.

### 9.4 Measurement model (why midline mounting pays off)

With the outward wall normal `n` (pointing out of the field), the wall plane `n . q = w` (red wall: `n = (-1, 0)`,
`w = 0`; blue: `n = (1, 0)`, `w = L`; audience: `n = (0, -1)`, `w = 0`; rear: `n = (0, 1)`, `w = L`), the lens offset
`l` and beam direction `b` in the robot frame, and `u = Rz(theta) b`:

```
predicted reading:   r_hat = w - n . (p + Rz(theta) l) - WALL_BIAS
square check:        cos(beta) = n . u  >= cos(10 deg)
Jacobian at capture: dr/dp = -n ;   dr/dtheta = -n . (J Rz(theta) l),   J = [[0, -1], [1, 0]]
row for the filter:  H_wall = (-n)^T * (top two rows of H_cap)  +  [0, 0, dr/dtheta]
```

For a midline sensor, `l` points along `b` (for example the front lens at 210 mm along +x), so
`dr/dtheta = 210 mm x sin(beta)`: zero when square and 0.6 mm per degree at 10 deg. A wall reading is then a clean
position fix along one axis with no heading in it. An off-midline sensor would mix heading in at about its offset
times the heading error.

`R_wall = WALL_SIGMA_MM^2 + (WALL_BIAS_RANGE_MM / sqrt(3))^2 + (d * (1 / cos(beta) - 1))^2`, with
`WALL_SIGMA_MM` = 6 mm [est, MEASURE]. A median of correlated samples is not divided by the sample count.

### 9.5 Samples, time, and the innovation median

- The three analog lasers are in the bulk read every loop; the front REV 2m is non-blocking (`ARCHITECTURE.md` 5.5):
  its result-ready status is polled in its paced slot (every 3rd loop when armed, every 2nd loop while docking) and
  the range is read only when a new measurement is ready, so at the measurement rate (about every 33 ms [VERIFY],
  about every 2nd loop while docking), never every loop. A sample counts as **fresh** if its value changed or its stamp is
  new [VERIFY how to tell a new analog sample; if not possible, all loop samples count and the window is time-based].
- For each fresh sample `k` at sample time `t_k` (read stamp minus `WALL_LATENCY_MS`), `WallUpdate` stores the
  **innovation** `nu_k = r_k - r_hat(pose at t_k)`, not the raw range. Odometry motion between samples drops out, so
  the median works while the robot drives toward or along the wall.
- The update uses the median of the newest 3 to 5 innovations that are under 150 ms old (250 ms for the front sensor
  when paced) and passes 9.3. The update is applied at the newest sample's time through `H_cap`.
- A face's ring is cleared when the facing wall changes or the face fails `NOT_SQUARE` or `NOT_NEAR_WALL`.

### 9.6 The gate escape (off by default; user decision)

The +/-30 mm gate stops balls and robots from pulling the pose. If the odometry has drifted more than 30 mm, the
wall cannot fix it; the tags (the estimator's JUMP recovery, 7.4) and the contact anchors can. The user's rule is
+/-30 mm, so the escape below is built but **off** (`WALL_ESCAPE_ENABLED` false), and turning it on is only a user
question (20.1 item 1): if one face gives 10 or more steady medians over at least 0.5 s that agree with each other
within 10 mm, the predicted spot is clean, and `P` admits the pose may be off (sigma along that axis over 20 mm), the
median is applied with `R` x 4 and event `WALL_ESCAPE`.

### 9.7 Anti-creep

Readings from a still robot facing the same spot are the same measurement again, not new information. A steady
error (a ball against the wall inside the gate) would otherwise pull a parked robot a little more every loop. So
while the robot is still (under 0.02 m/s and 2 deg/s), each face gives at most one update until the robot moves 30 mm
or turns 2 deg (`STILL_REPEAT`).

### 9.8 Ranges for alignment

The user asked for wall-sensor AUTO-ALIGNMENT at the GARDEN, the LOADING ZONE, and the FLOWER. That is drive logic
(`DockController`, `DriveToPose`), but it reads `WallSensors.rangeM(face)` (the raw median) and
`WallUpdate.cleanNow(face)` (passed every geometric gate this loop) directly, so the last 80 mm of a dock can servo on
the measured range instead of waiting for the filter. The front (REV 2m) range is new only about every 33 ms [VERIFY]
(about every 2nd loop while docking), so `DockController` holds the last front range between new ones and uses its
age in the approach speed limit (0.2 to 0.25 m/s over the last 80 mm moves about 7 to 8 mm per new front range). If
FL-01 shows the REV 2m cannot be read without blocking, the analog fallback of `ARCHITECTURE.md` decision 14 gives a
new front range every loop.

**Clearance checks use the range ahead [B]** (championship L10, 254's stow check): any clearance or "near the wall"
test that reads a raw range uses `range - v_n * WALL_REACT_S`, where `v_n` is the speed toward that wall and
`WALL_REACT_S` = 0.2 s [est, TUNE] (the sample's age plus the time to react), so a fast approach is judged where the
robot will be, not where it was.

## 10. Contact anchors (`ContactAnchors`)

### 10.1 Stations

| Station | Contact | Axes fixed | Heading |
|---|---|---|---|
| START (seed, not an update) | one face on the start wall (`G304`) | the wall normal | from the start spot, sigma 1.5 deg |
| GARDEN_CORNER | one face on each wall at the GARDEN corner | x and y | only if already within 2 deg and the turn rate stayed under 2 deg/s for the whole stall (skeleton rule) |
| LOADING_ZONE | a face on the alliance wall inside the zone | the wall normal | never (a corner can stall several degrees off square) |
| FLOWER_DOCK | the frame docking stop on the FLOWER, nose in | along the FLOWER's wall normal; both axes if the stop centers on the FLOWER [WAIT SHOVEL-SPEC-v2: shovel v2 sets the dock stop] | never |

### 10.2 Detection (skeleton values, kept)

All held for `ANCHOR_STALL_S` = 0.3 s: chassis speed under 0.05 m/s; the drive command pushes into every contact face
by at least 0.08 power; the pose within 100 mm of the station on each fixed axis and within 10 deg in heading. One
anchor per contact (it re-arms when the robot leaves). For FLOWER_DOCK also: `ShovelMachine` is in DOCK and the front
sensor reads the measured dock signature `DOCK_RANGE_MM` +/-10 mm [MEASURE]. Reasons: `NOT_STALLED`,
`NOT_AT_STATION`, `HEADING_OFF`, `ALREADY_FIRED`, `ANCHORS_DISABLED`.

### 10.3 Update

The robot center's distance from the contact plane uses the actual heading (a turned robot touches with a corner):
`c = h_n cos(t) + h_a |sin(t)|`, where `h_n` and `h_a` are the half-extents normal to and along the wall (226 mm each)
and `t` is the angle off square. For a wall contact plane at `w_c` (wall face minus the rail inset `field.railInset` from `FieldConfig`) with outward normal
`n`: `z = w_c - c`, `h = n . p`, `H = [n_x, n_y, 0]`, `R` = (3 mm)^2 [est]. FLOWER_DOCK uses the dock stop's point in
the robot frame (from the CAD) and the FLOWER axis from `FieldGeometry`. Contact anchors pass only the consistency
gate with a wide limit (their job is to fix big errors) and the source rules above.

## 11. Outputs and who uses them

### 11.1 `PoseState` (in `RobotState`, filled in place each loop)

| Field | Meaning |
|---|---|
| `sampleNs` | the time this pose is for (the Pinpoint sample) |
| `xM`, `yM`, `headingRad` | best estimate, field frame |
| `vxMps`, `vyMps`, `omegaRadps` | field velocity (6.3) |
| `axMps2`, `ayMps2` | acceleration, 0.1 s filter |
| `pXX`, `pXY`, `pXH`, `pYY`, `pYH`, `pHH` | covariance (m^2, m rad, rad^2) |
| `fixAgeS` | since the capture time of the last accepted tag update (infinite if none) |
| `wallFixAgeS[4]`, `anchorAgeS` | since the last accepted wall update per face, and the last anchor |
| `trust` | LOCKED, COASTING, UNCERTAIN, LOST (7.5) |
| `headingSource` | PINPOINT or IMU |
| `tiltState`, `tiltRad`, `tiltRateRadPerS`, `imuBurst` | LEVEL, TILTED, or TILT_UNKNOWN; tilt from the level reference; the largest pitch or roll rate over 0.3 s (valid only while `imuBurst`); whether the IMU is read every loop now (6.5) |
| `fixTagMask` | which tag ids (30 to 45, one bit each) fed the last accepted tag update (championship L8) |
| `camYawResidRad` | FULL-mode heading residual, low-passed (5 s): the turret zero check and an aim-trim hint for the shot solver |
| `correctionTotal` (x, y, heading) | sum of all corrections since START (for jump detection by consumers) |
| `relocalizedThisLoop` | an escape, a first lock, or an `ODOM_RESET` happened this loop |

Helper: `sigmaAlongCross(bearingRad, out)` gives the position sigma along and across a bearing (for the shot solver).

### 11.2 The shot solver

- Uses the best pose, **unslewed**, with velocity and acceleration, and predicts the release pose itself
  (`ARCHITECTURE.md` 9.1): `p_rel = p + v t_lead + a t_lead^2 / 2`, `theta_rel = theta + omega t_lead`, where `t_lead`
  runs from `PoseState.sampleNs` to the predicted release.
- **Recent fix** (the user's rule "fire only with a recent Limelight fix", user decision 13): `fixAgeS <=
  FIX_MAX_AGE_S`, else `NO_RECENT_FIX`. `FIX_MAX_AGE_S` is one constant in `QbTuning` (1.5 s [TUNE]) owned by
  `SHOT-PHYSICS.md` 12.4; the shot confidence term `qFix` is 1 up to 0.5 s and falls to 0 at `FIX_MAX_AGE_S`.
  A frame that was seen but rejected does not count.
- **Pose uncertainty** (new fire reason `POSE_UNCERTAIN`, section 20.3 item 9): with `r` the range to the aim point
  and `(s_along, s_cross)` from `sigmaAlongCross`, refuse if
  `sqrt(s_cross^2 + (r sigma_theta)^2) > 35 mm` or `s_along > 40 mm` [est], or if `relocalizedThisLoop` was true in the
  last 0.3 s. Where those numbers come from: the CELL opening is 508 mm wide, so a NECTAR (91 mm) has about +/-208 mm
  of sideways room; the vertical window is about +/-107 mm and a range error raises the ball by about 0.7 times
  itself at a 35 deg descent; the pose may use about a third of each margin at 2 sigma [est]. The shot spec may
  replace this guard with its own propagated miss.
- **Accuracy expected while aiming:** the camera looks at the target's tags while aiming, so fixes arrive every frame
  and the position sigma stays near the one-frame values in 8.5 (about 18 mm at 2 m). The guard mostly bites after a
  long stretch with no tags in view. With `PREFER_GOAL_TAGS` on [B] (8.6 `NOT_GOAL_TAG`), the fixes taken while armed
  use only the target CELL's tags, and `fixTagMask` shows which ones.
- **Tilt:** the solver reads `tiltState` and `tiltRateRadPerS` for its `TILTED` and `ROCKING` reasons
  (`SHOT-PHYSICS.md` 12.4); localization only measures them (6.5).

### 11.3 Pedro (slewed view)

`PedroLocalizerShim` returns this view, converted to inches by `FieldFrames`:

```
each loop:   p_ped <- p_ped + Rz(theta_ped - theta_o) * do;   theta_ped <- theta_ped + dth      (follow odometry)
             e = best - pedro;    p_ped += clamp(e_xy, 0.0508 m/s * dt);    theta_ped += clamp(e_th, 5 deg/s * dt)
velocity:    v_ped = Rz(theta_ped - theta_o) * v_odo
```

- 2 in/s and 5 deg/s (`ARCHITECTURE.md` 8.2) [est, TUNE]. Pedro never sees a jump.
- **Snap rule:** if `|e_xy|` is over 0.15 m or `|e_th|` over 5 deg [est] and Pedro is not following a path (between
  tasks), the Pedro view snaps to the best pose. During a path it keeps slewing, and the planner's re-plan trigger
  handles the rest.

### 11.4 `DriveToPose` and `DockController`

They use the Pedro view for the approach and switch to the best pose plus the direct wall range (9.8) for the final
straight-in segment (last 80 mm of a FLOWER dock, the LOADING ZONE, and the GARDEN corner), where precision beats
smoothness and the speed is low (0.2 to 0.25 m/s). This row is added to `ARCHITECTURE.md` 8.2 (section 20.3 item 8).

### 11.5 The planner

- `PlanJob` carries a snapshot: best pose, covariance, trust, fix age, and `correctionTotal`.
- Re-plan trigger "pose jump over about 3 in" = `|correctionTotal_now - correctionTotal_at_plan| > 76 mm` (motion is
  not a jump; corrections are).
- `TaskScorer` lowers a SHOOT task's success chance when the pose is UNCERTAIN and no tag view is expected on the
  way [est]. With trust LOST, `PlannerFallback` runs.

### 11.6 The driver's heading

`driverHeadingRad = theta_o + c_drv`. `c_drv` is set at the INIT confirm (from the start pose), by the hand-off, and
by the driver's View hold ("robot faces away from me"). **Tags, walls, and anchors never change it** (StarterBot and
9143-A rule): an auto-score never turns the driver's "up".

### 11.7 Hand-off (AUTO to TeleOp)

`Handoff` stores: last odometry pose, best pose, offset, covariance, `headingSource`, `c_imu`, `c_drv`, both HIVE
states, and the time. It is written every loop (`ARCHITECTURE.md` 11.1). The pose part expires after 30 s (then TeleOp
INIT re-seeds); the turret offset has no time expiry. TeleOp INIT follows 6.1.

## 12. Kinetic: publishing, the estimator, and SHADOW to APPLY

Tags follow `KINETIC-PLAN.md` 0.1 and the final `INTEGRATION.md` and `ROADMAP.md` (pin 7128e3c).

### 12.1 Publishing (step 15, practice only; nothing under competition mode, R704)

| What | How | Tag |
|---|---|---|
| Pedro pose | `KineticAdapters.pedro(follower, "Pedro", "Path")` at about 10 Hz (`Field/Pedro` and `Field/Path`, frame `pedro`; the one-argument form would write `Field/Robot`) | INTEGRATE |
| Fused best pose for the Field | `Kinetic.odometry("Robot")` with the best pose (`Field/Robot`, frame `pedro`) | INTEGRATE |
| Best pose | the estimator's own `send()` (`Fused` group: pose, decision, correction, counts, mode, std devs) | INTEGRATE |
| Raw odometry | `Field/Odometry`: the odometry through the **start** offset only, so the gap to the fused pose shows the drift | INTEGRATE (`Kinetic.odometry("Odometry")`) |
| Vision page | `Kinetic.vision("Limelight")`: `valid`, `tagCount`, per tag `tag(id, range, bearing, yaw)`, `latencyMs`, `captureAgeMs`, `status` (accepted or the reject reason), `robotPose` (Queen Bee's solve), `robotPoseAlt` (the Limelight's own botpose, for comparison only), `stdDevs` (from the solve), `pipeline` (pinned `KineticVision` builders) | INTEGRATE |
| Wall rays | `kinetic/gaps/WallRayDrawing`: 4 rays at 5 Hz, green accepted, gray gated out, red rejected by reading (`KINETIC-GAP G10: BUILD workaround`) | BUILD (request G10) |
| Numbers | group `Loc`: `SigmaXMm`, `SigmaYMm`, `SigmaHDeg`, `Trust`, `FixAgeMs`, `HeadingSource`, `LastReject`, `Counts/<reason>`, `NisTag`, `NisWall`, `DriftMmPerM`, `DriftDegPerTurn`, `CamYawResidDeg`, `Wall/<face>Mm`, `Wall/<face>InnovMm`, `RangeOffset` | INTEGRATE (topics) |
| Inputs | `Kinetic.inputs` on the four localization Inputs classes, one group per loop in rotation | INTEGRATE (pinned; ships 1.10.0) |
| 3D points | POIs for the lens (riding the components bound to `Turret/Measured` and `Lift/Measured`) and the four wall lenses in `robot3d.json` | INTEGRATE (pinned `KineticRobot.poi`); app pages WAIT 1.9.0 |

### 12.2 The estimator in the loop

- One `KineticPoseEstimator("Fused")`, built in INIT with the settings in 16 and 17. It runs in every OpMode,
  matches included: it is the pose (section 7.1). Only its `send()` is practice-only.
- Each loop: `addOdometry(T o odo)` in inches and the sample time, then at most one `addVision` with Queen Bee's
  solved pose, capture time, tag count, average range, area, and per-axis std devs (7.3). Its decision code is
  logged next to Queen Bee's reason.
- The earlier `ShadowCompare` (Queen Bee's own filter against Kinetic's SHADOW pose) is gone: there is one fusion
  now. `ModeCompare` (test tree) runs SHADOW and APPLY side by side on sim and replay.

### 12.3 SHADOW first, then APPLY (the gate)

The robot ships in SHADOW (`EST_MODE`). The best pose is the same in both modes by design; APPLY only folds the
estimator's correction into `T` so the range layer and the estimator share one offset. APPLY is turned on only after
all of these pass, and the result is recorded in `docs/kinetic-beta-results.md`:

1. `ModeCompare` on the 20 `LocSimTest` seeds and every golden log: SHADOW and APPLY best poses within 1 mm and
   0.05 deg at every loop, and no loop where a range update and a folded correction land together.
2. `LocSimTest` pass bands (18.2) hold in APPLY.
3. `ReplayParityTest` bit for bit in APPLY.
4. Beta test LOC-B1 (19; Kinetic's KB-41, which asks for SHADOW first with sensible gates and corrections before
   APPLY) in APPLY on a field at 0.5 m/s, user present: the correction trace returns toward zero after each fold, no
   `EST_STARVED`, and `EST_FOLD_MISSED` under 1 per minute [est].

If any fails, the robot stays in SHADOW (it still fuses tags), and the failure goes to Kinetic as a generic request.

### 12.4 Walls through the estimator (experiment only)

`ROADMAP.md` notes that wall readings could be fed to `addVision`. A wall gives one axis, and `addVision` takes a
full pose, so the other axes would need a huge std dev, and the RATE_LIMIT and OUT_OF_ORDER gates would make walls
and tags block each other. This is a sim experiment (`LocSimTest` with walls through `addVision`) and not the design;
`RangeLayer` stays BUILD until Kinetic ships one-axis range measurements (G10, L-R2).

## 13. Drift and error: how they are measured and logged

### 13.1 What the log holds (`InputLog`, section 15 of `ARCHITECTURE.md`)

- **Every loop:** the four Inputs classes (already logged as inputs), plus `PoseState` (pose as doubles, the rest as
  floats), the Pedro view, and the trust state.
- **Every update attempt** (an event record): source and face, accepted or the `RejectReason`, mode (FULL or XY),
  `z`, `nu`, `d2`, the diagonal of `R`, the correction `delta`, and the diagonal of `P` before and after. About 40
  bytes each, at most 6 per loop, usually 1 or 2. Tag records add the tag id mask, the solved pitch error, both
  capture-time forms (8.3), and, beside `TagSolver`'s sigma, the Limelight's own `getStddevMt1()` and botpose tag
  count [B] (championship L11), so the two can be compared on real frames.
- **Tilt events:** each `TiltWatch` state change and each burst start and end, with its trigger (`BUMP`, a routine
  sample, or the requesting owner).
- Size: about 150 to 250 bytes per loop for localization [est], inside the about 600 bytes per loop in
  `ARCHITECTURE.md` 15.

### 13.2 `DriftMeter` (live, every loop)

| Metric | Definition | Use |
|---|---|---|
| Distance and turn | sum of `ds` and `|dth|` since START | the denominators |
| Odometry drift rate | `|correctionTotal_xy|` per meter driven (mm/m) and `|correctionTotal_h|` per full turn (deg/turn); also as a rolling 20 s value | "how good are the pods?"; tunes `k_al`, `k_cr`, `k_turn` |
| Drift-rate flag `DRIFTING` [A] (championship L9, 3476's meter) | the slope of (best pose minus raw odometry through the start offset, `Field/Odometry`) over a 1 s window sampled at 20 Hz (at least 8 samples over 0.4 s); on above `DRIFT_ON_MPS` = 0.025 m/s, off below `DRIFT_OFF_MPS` = 0.015 m/s; a step over `DRIFT_STEP_M` = 0.05 m in one sample is a relocalization, not drift (it resets the window). 3476 uses 0.25, 0.15, and 0.5 on an FRC field; Queen Bee starts at a tenth [est, TUNE] | an alert and a log mark; a steady `DRIFTING` with no tag view points at pod scale or a lifted pod |
| Innovation stats per source | mean, rms, and max of `nu` per source and face; mean shows a bias (a wall offset, a mount error) | calibration checks |
| NIS per source | mean of `d2 / dof` over a rolling 50 updates; about 1.0 is a well-tuned filter | over 2: `R` or `Q` too small; under 0.3: too big (`TUNING.md` table) |
| Accept rate | counts per `RejectReason` per source | "why no fixes?" |
| Fix coverage | share of TeleOp time with `fixAgeS <= FIX_MAX_AGE_S` (and with `fixAgeS <= 0.5 s`, where `qFix` is 1); a histogram of gaps between fixes | how often the fire gate can fire |
| Sigma trace | max position sigma and heading sigma over time | trust tuning |
| Estimator decisions | counts per estimator reason, and the SHADOW offset size (how far its correction is from `T`) | Kinetic cross-check |
| Turret zero check | `camYawResidRad` mean over the match | Robot Check and the hand zero |
| Range cross-check [B] | mean and rms of `Loc/RangeCheckMm` (8.9) | mount pitch, lift height, or map error |
| Tilt | time TILTED and TILT_UNKNOWN, burst count, and the largest tilt | pod-lift exposure; IMU cost |

The skeleton's `PoseDrift` becomes `DriftMeter`.

### 13.3 After each run

- **Driver Station** at STOP: one line per source, for example
  `Drift 18 mm/m, 0.4 deg/turn | Tags 412 ok, 37 no (STALE 20, POSE_JUMP 3) NIS 1.1 | Walls 58 ok NIS 0.9`.
- **`LocReport`** (test-tree CLI over a WPILOG): the same summary as Markdown plus a CSV of every update event, for
  the team's notes and `TUNING.md`. Plots come from Kinetic or AdvantageScope opening the WPILOG.
- **Re-tuning on real data:** `ReplayHarness` replays a recorded match with changed `Loc` tunables (a tuning change
  is a logged input, so the comparison is honest); the team tunes until the NIS values sit near 1 and the drift
  rate stays stable across matches.

### 13.4 Ground truth (tests with a tape measure)

FieldLab tests run on the StarterBot (robot-agnostic; `ARCHITECTURE.md` 17), robot tests on Queen Bee in M9. Any
motion needs the user present.

| Test | Where | Procedure | Gives |
|---|---|---|---|
| FL-LOC-1 Pod scale and drift | FieldLab | 5 pushes of 3 m along a wall between tape marks; 5 laps of a 1.5 m square ending in the GARDEN corner (contact = truth); 10 spins in place | scale error, drift per meter and per turn, `k_*` starting values |
| FL-LOC-2 Still drift | FieldLab | 160 s still, logging pose and heading | `k_ht` (0 if no drift) |
| FL-LOC-3 Camera latency by rotation | FieldLab | turn in place +/-45 deg at 30, 60, and 90 deg/s with a tag in view; fit the time shift that best lines up tag bearings with odometry heading | `LL_TIME_TRIM_MS`, a check of the capture-time formula |
| FL-LOC-4 Tag accuracy grid | FieldLab | robot at 9 tile-seam poses (seams at the measured `field.tilePitch`, nominal 24 in) x 3 headings, still, 50 frames each | sigma and bias versus range, the 8.5 table, `TOO_FAR`; the range cross-check table and the tx scale test (8.9) [B] |
| FL-LOC-5 HIVE tag poses per tilt state | FieldLab | `ARCHITECTURE.md` 17 item 7, plus where each tag is visible from, and the id order on each plate (photo of each plate with its ids) | `TagMap` overrides, `SIGMA_MAP`, the visibility map, the id order (8.1; the same answer KB-38 needs) |
| FL-LOC-6 Wall sensors on a real panel (bench W1) | FieldLab bracket | board and real perimeter panel, 0/5/10/15 deg, 40 to 400 mm; a ball at the cone edge; a robot bumper | gain, offset, `WALL_BIAS_MM`, `R_CLEAN`, `WALL_SQUARE_DEG`, the `BLOCKED` and `READ_THROUGH` limits, `WALL_SIGMA_MM` |
| FL-LOC-7 Wall latency by approach | FieldLab | drive at 0.2 and 0.4 m/s toward a wall; compare the range with odometry | `WALL_LATENCY_MS` |
| FL-LOC-8 Contact signatures | FieldLab | push into a wall and a corner; time to stall | `ANCHOR_STALL_S`, push threshold |
| RC-LOC chain check | Queen Bee, Robot Check | section 8.9 | mount and chain errors |
| M9-LOC course | Queen Bee, field | a 60 s course of the match's usual legs, 5 runs, ending at taped marks and the GARDEN corner | final error raw vs fused: target fused within 25 mm and 1 deg at the end marks [est] |

## 14. Faults and degraded modes

| Fault | Detection | Effect |
|---|---|---|
| Pinpoint missing at INIT | no device | FATAL, drive-only (`ARCHITECTURE.md` 7.1); trust LOST. The only FATAL Pinpoint case |
| Pinpoint not READY under 0.5 s (for example 0.3 s) | status | coast: pose held, uncertainty grown; no mode change |
| Pinpoint not READY over 0.5 s (for example 1 s or 5 s), or a pod fault | status, `PINPOINT_LOST` | trust LOST; paths and field-relative assists stop; shots by camera-relative aim or presets; mechanisms keep running; robot-centric drive with the IMU heading (6.2) |
| Pinpoint returns after a runtime loss | READY for 0.2 s, `PINPOINT_BACK` | re-seed (6.2): `T` rebuilt, `est.reset`, uncertainty 0.3 m and 5 deg; paths resume at LOCKED or COASTING |
| Pinpoint reset jump | 6.2 | offset absorbs it; `est` sees no jump; covariance inflated; alert `PINPOINT_RESET` |
| Pinpoint rate out of band | 6.2 | process noise x4; alert |
| Pinpoint heading bad | `HeadingCheck` (window or seed check, 6.4) | TeleOp: IMU heading mode (6.4). AUTO: `HEADING_DISAGREE`, hold with zero drive power (6.6.6) |
| Gyro zero not taken while still, or it drifts (INIT) | `GyroGuard` (6.6.1) | re-zero once still; `GYRO_REFUSED` after 3 drifting zeros; AUTO does not arm |
| Odometry reading NaN, (0, 0, 0), a jump, or a CRC fault | `OdometryGuard` (6.6.3) | refused, last good pose held; 5 in a row or 6 of 20 stop the path (`ODOM_UNRELIABLE`) |
| Pinpoint restart (settings lost) | `PinpointSetup` restart watch (6.6.2) | settings written again; INIT: re-zero once still; runtime: heading SUSPECT until a still re-zero (6.6.7) |
| Heading gate fails before the first path | `HeadingGate` (6.6.5) | `AUTO_HOLD`: no path, zero drive power, camera-relative pre-load shots only |
| Turning in place with no command for it | `SpinWatchdog` (6.6.6) | hold with zero drive power |
| IMU frozen, identity quaternion, exactly 0, or a jump | IMU health rules (6.4) | cross-check off, IMU never followed, re-initialized every 2 s |
| IMU missing | no device | no cross-check; WARNING; `GyroGuard` uses the pods alone |
| Limelight missing or disconnected | `LL_DISCONNECTED` | no tag fixes; fire gate `NO_RECENT_FIX`; fusion coasts on odometry, walls, and anchors |
| Turret zero INVALID, lift zero UNKNOWN, or `EH_LOST` | `CAMERA_POSE_UNKNOWN` | no tag fixes until fixed; `EH_LOST` also drops the right and rear wall sensors |
| A wall sensor failed or blocked | reasons in 9.3; no change for 1 s while moving | that face is skipped; WARNING after 10 s of failures |
| HIVE mid-tip | `TAG_ON_MOVING_CELL` | that HIVE's tags are skipped through the window |
| Estimator refuses every frame for 5 s while tags are in view | `EST_STARVED` | WARNING; trust decays to COASTING, then UNCERTAIN; the log names the estimator's reason |
| Robot tilted (a bump, a ball under a wheel) | `TiltWatch` TILTED (6.5) | odometry noise raised in proportion to tilt and step; tag frames `ROBOT_TILTED`; wall `NOT_SQUARE`; fire reason `TILTED` |
| IMU silent during a burst, or a burst with no IMU | `TILT_UNKNOWN` (6.5) | treated as tilted at `TILT_FULL_DEG` (fails closed); never reported as level |
| Loop overrun | `LoopTimer` | nothing special: every measurement carries its own time stamp |

## 15. Budgets

**CPU on the hub, p95 [est; `CpuBudgetTest` with the measured hub factor]:**

| Part | Time |
|---|---|
| History pushes, health, tilt watch, predict, heading check | 0.04 ms |
| Tag update when a new frame arrives (chain, tilt-state fit, solve: 3 iterations over at most 8 tags, gates, update) | 0.15 ms |
| Wall updates (4 faces: ray, spot check, median of 5, update) | 0.04 ms |
| Contacts, `PoseState`, views, `DriftMeter` | 0.03 ms |
| `KineticPoseEstimator`: `addOdometry`, at most 1 `addVision`, readback | about 0.03 ms [est, VERIFY on the hub] |
| **Total** | **about 0.29 ms** (budget 0.3 ms, `ARCHITECTURE.md` 5.7) |

**Operation counts (hard CI gate):** at most 1 tag solve per loop, exactly 3 iterations, at most 8 tags, at most 4
wall updates, at most 1 anchor update, at most 1 IMU update.

**Transactions:** none beyond `ARCHITECTURE.md` 5.4 (Pinpoint 1, IMU about 0.04, the front REV 2m paced, the rest in
the bulk reads), plus about 0.16 per loop in IMU heading mode and during AUTO (the 10 Hz cross-check, 6.6.6), one
IMU read per INIT loop for `GyroGuard` (INIT has no loop budget), and 1 per loop only during an IMU burst (6.5; a
0.5 s burst is about 25 extra reads). FL-01 measures one hub IMU read so the burst's loop cost is known [MEASURE].

**Memory:** `OdomHistory` 128 slots (1.5 s at up to 85 Hz), `MechanismHistory` 128 slots, wall rings 4 x 5, tag arrays
16; about 10 KB, all allocated at INIT; the estimator's ring (1.5 s) is allocated when it is built in INIT.
**Allocation per loop: 0** (`ZeroAllocTest`; the estimator's `send()` allocates only on a changed value and never
runs in competition mode).

## 16. Classes and methods

All in `localization/` (pure Java) unless noted. Signatures are the plan; names may shift in code review.

```java
public interface FieldPoseEstimator {
    void seed(PoseSeed seed);                         // INIT confirm, hand-off, or first lock
    void update(LocFrame in, PoseState out);          // once per loop, step 5
    void saveHandoff(HandoffPose out);                // AUTO end
}
// LocFrame: references to this loop's OdometryInputs, ImuInputs, TurretInputs, LiftInputs, WallSensorInputs,
// LimelightInputs, the turret and lift zero states, HiveModel's last-loop view, DriveOutputs (for anchors), LoopContext.

public final class QbLocalizer implements FieldPoseEstimator { /* runs 5a to 5k in order; owns T and the estimator */
    // KineticPoseEstimator est = new KineticPoseEstimator("Fused").frame("ftc").visionFrame("ftc")
    //     .bufferSeconds(1.5).maxAgeMs(100).maxJumpIn(12, 3).maxSpinDegPerSec(90).maxSpeedInPerSec(47)
    //     .maxRangeIn(MAX_TAG_RANGE_M / 0.0254).odometryStdDevs(EST_ODO_STD_IN, EST_ODO_STD_IN, EST_ODO_STD_RAD)
    //     .allowedTags(TAG_IDS_30_TO_45).fieldBounds(S_IN / 2, S_IN / 2, 2)      // S/2, never a literal 72 (3.1)
    //     .tunable(false).mode(EST_MODE);   // pure com.kinetic math; minArea and minIntervalMs stay 0 (off)
}

public final class TiltWatch {            // section 6.5 (new, championship L3)
    void process(ImuInputs imu, boolean bump, int burstRequests, LoopContext ctx, TiltOut out);  // state, tilt, rate
    boolean burstWanted();                // read by ImuIO's slot logic for the next loop
    void setLevelReference(double pitchRad, double rollRad);   // INIT confirm, hand-off
}

public final class PoseUncertainty {      // section 7: covariance only; never moves the pose by itself
    void reset(double sNormM, double sAlongM, double sHRad, double wallNormalRad);
    void predict(double dxOdoM, double dyOdoM, double dHRad, double dtMovingS, double tiltFactor);  // 0..1, 6.5
    void tagAccepted(double rx, double ry, double rh);          // diagonal update with the R passed to addVision
    void inflate(double sxM, double syM, double sHRad);
    void covariance(double[] out9);
}

public final class RangeLayer {           // section 7.3: walls, contacts, IMU heading; moves T
    boolean update1(double z, double hHat, double h0, double h1, double h2, double r, Gate g, UpdateRecord rec);
    boolean update2(double zx, double zy, double[] r4, double dcx, double dcy, Gate g, UpdateRecord rec);
    void absorbOdometryJump(Pose2 odoBefore, Pose2 odoAfter);   // reset jump and PINPOINT_BACK re-seed
    void foldEstimatorCorrection(double dxIn, double dyIn, double dHRad);   // APPLY only (5h)
    void offset(Pose2 out);
}

public final class OdomHistory {          // 128-slot ring of (ns, x, y, heading); linear interpolation, heading unwrapped
    void push(long ns, double xM, double yM, double hRad);
    boolean sample(long ns, Pose2 out);   // false if outside the ring
}
public final class MechanismHistory {     // turret angle, lift height, and their valid flags
    void push(long ns, double turretRad, double liftM, boolean turretValid, boolean liftValid);
    boolean sample(long ns, MechSample out);
    double turretRateRadPerS(); long lastReversalNs();
    double maxTurretRateRadPerS(long fromNs, long toNs);   // gate window, 8.6 (L4)
}
// OdomHistory also gives maxTurnRateRadPerS(fromNs, toNs) for the same window.

public final class CameraChain {          // section 8.4; mount values from QbConfig and measured.json
    void cameraInField(double xM, double yM, double hRad, double turretRad, double liftM, double dPitchRad, CamPose out);
    void predictAngles(CamPose cam, double px, double py, double pz, double[] txTyOut);
}
public final class TagSolver {            // section 8.5
    boolean solve(TagObs obs, CamGeom geom, PoseGuess guess, Mode mode, SolveResult out);  // 3 Gauss-Newton steps
}
public final class TagUpdate {            // gates 8.6, tilt-state fit 8.7, INIT refinement and first lock 8.10
    void process(LocFrame in, OdomHistory oh, MechanismHistory mh, KineticPoseEstimator est, PoseUncertainty u, TagUpdateOut out);
}
public final class WallUpdate {           // section 9
    void process(LocFrame in, OdomHistory oh, RangeLayer r, PoseUncertainty u, WallUpdateOut out);
    boolean cleanNow(int face);
}
public final class ContactAnchors {       // section 10 (skeleton class, adapted)
    void process(LocFrame in, RangeLayer r, PoseUncertainty u, AnchorOut out);
}
public final class HeadingCheck {         // section 6.4 (new; window and seed checks, IMU health, 2026-12-14)
    void process(LocFrame in, RangeLayer r, PoseUncertainty u, HeadingOut out);
    boolean imuMode();
    boolean imuHealthy();                 // 6.4 health rules
    void setSeed(double pinpointHeadingRad, double imuYawRad);   // INIT zero, re-seed, START assert
}
public final class GyroGuard {            // section 6.6.1 (auto-spin, 2026-12-14)
    void initConfirm();                   // arms the first zero
    void process(OdometryInputs odo, ImuInputs imu, LoopContext ctx, GyroOut out);  // state, drift, line text
    boolean wantsZero(); boolean wantsFullReset();   // read by OdometryIO's write step; never true after START except 6.6.7
    GyroState state();                    // WAITING_STILL, ZEROING, OK, DRIFTING, REFUSED, NO_IMU_PODS_ONLY
}
public final class PinpointSetup {        // section 6.6.2: plain Java logic over OdometryIO's write and read-back calls
    void process(OdometryInputs odo, PinpointConfigReadback rb, LoopContext ctx, SetupOut out);  // retries, CRC, restart watch
}
public final class OdometryGuard {        // section 6.6.3 (PoseGuard in the research)
    boolean accept(OdometryInputs raw, LoopContext ctx, GuardOut out);   // reason, held pose, fault window counts
    boolean unreliable();                 // 5 in a row or ODOM_FAULT_WINDOW of 20
}
public final class StartAssert {          // section 6.6.4
    void start(LoopContext ctx);
    boolean process(OdometryInputs odo, GyroState g, PoseSeed seed, LoopContext ctx, AssertOut out);  // true once asserted
}
public final class HeadingGate {          // section 6.6.5
    GateResult check(PoseState p, OdometryInputs odo, HeadingOut h, GyroState g, DriveOutputs d, LoopContext ctx);
}
public final class SpinWatchdog {         // section 6.6.6
    boolean process(DriveOutputs cmd, double headingErrRad, ImuInputs imu, PoseState p, LoopContext ctx);
}
public final class PoseViews {            // section 11: Pedro slew and snap, driver heading, planner marks
    void update(PoseState best, Pose2 odo, LoopContext ctx, boolean pedroFollowing);
    Pose2 pedro(); double driverHeadingRad(); void setDriverForward(double fieldHeadingRad);
}
public final class PoseState { /* fields in 11.1; sigmaAlongCross(bearingRad, double[] out) */ }
public enum RejectReason { /* every name in 8.6, 9.3, 10.2, plus ODOM_NOT_READY; HEADING_JUMP is a demotion, not a reject */ }
public final class DriftMeter { void record(UpdateRecord rec); void step(double dsM, double dHRad); void summary(StringBuilder sb); }
public final class ModeCompare { /* section 12.2, test tree: runs SHADOW and APPLY side by side on sim and replay */ }
```

Also: `localization/calib/MountCalibrator` (pure; section 8.9), `localization/RangeCheck` (the tag-pixel-height range
table, 8.9 [B]), `math/Kalman3` (fixed-size filter math),
`math/Median` (kept), `game/TagMap` and `game/HiveModel` (game, not localization), `subsystems/WallSensors`
(conversion, stamps, raw ring), `subsystems/Vision` (Limelight frame bookkeeping), and test-tree
`replay/LocReport`. `QbLocalizer` uses `KineticPoseEstimator` directly: it is pure `com.kinetic` math with no clock
and no hub calls, which `ARCHITECTURE.md` 4 allows in pure packages. Its `send()` is called only from step 15 through
`KineticPort` (the renamed `KineticHooks`), so tests count publishes with a fake.

**What the skeleton gives (`ARCHITECTURE.md` 20):** `OdometryCorrection` becomes `RangeLayer` plus `PoseUncertainty`; `PoseHistory` splits
into `OdomHistory` and `MechanismHistory`; `LimelightGeometry` becomes `CameraChain`; `LimelightTracker` splits into
`TagUpdate` (pose) and `HiveModel` (tilt state, in `game`); `TagBearingFix` stays as a test cross-check; `TagMap`
moves to `game`; `WallRanging` becomes `WallUpdate` (its face, wall, reject-zone, and anti-creep ideas kept; its
5 deg tube numbers replaced); `ContactAnchors` keeps its stations and stall rules; `PoseDrift` becomes `DriftMeter`.

## 17. Tunables (`QbTuning.Loc`)

All `@KineticTunable` with ranges (shipped, Stable, `ROADMAP.md` 3; fixed-length array tunables such as `WALL_GAIN[4]`
are in the pin and ship in 1.9.0). The robot enforces the range, element by element for arrays, and refuses a change
to a `whileRunning = false` field while an OpMode is RUNNING (INIT is allowed) (pinned `KineticTunable` Javadoc);
geometry and limits use `whileRunning = false`. Enums and switches (`EST_MODE`, `*_ENABLED`) carry no range. Values are
starting points: [est] unless marked. Each change is logged by `TuningShadow` and pushed to the estimator's setters
(4), never through `est.tunable(true)`.

| Name | Start | Mark |
|---|---|---|
| `K_ALONG`, `K_CROSS` | 0.015, 0.010 m/sqrt(m) | TUNE (FL-LOC-1, NIS) |
| `K_TURN`, `K_HEAD_DIST`, `K_HEAD_TIME` | 0.003 rad/sqrt(rad), 0.001 rad/sqrt(m), 0 | TUNE, MEASURE (FL-LOC-2) |
| `BUMP_ACCEL_MPS2`, `BUMP_ALPHA_RADPS2` | 8, 30 | TUNE (they start the IMU burst; no covariance of their own) |
| `IMU_BURST_S`, `TILT_ON_DEG`, `TILT_OFF_DEG`, `TILT_FULL_DEG`, `TILT_TAG_MAX_DEG`, `K_TILT_HEADING` | 0.5, 2.0, 1.2, 4, 3, 0.02 rad/m | TUNE (6.5, L3) |
| `PINPOINT_YAW_SCALAR` | 1.0 (set only if over 0.3 deg per turn) | MEASURE (Robot Check, L11 [B]) |
| `P_POS_FLOOR_MM`, `P_HEAD_FLOOR_DEG` | 5, 0.05 | TUNE (7.5, L5) |
| `VEL_TAU_S`, `ACC_TAU_S`, `ACC_CLIP_MPS2` | 0.03, 0.1, 4 | TUNE |
| `HEADING_SWITCH_DEG`, `HEADING_SWITCH_FRAC`, `HEADING_WINDOW_S` | 5, 0.03, 2 | StarterBot values |
| `HEADING_SEED_TRIP_DEG`, `HEADING_SEED_CHECKS` | 10, 3 | TUNE (6.4 seed check; MEASURE the hub IMU drift and scale error over 30 s first, `AUTO-SPIN.md` 8.3) |
| `GYRO_STILL_TICKS`, `GYRO_STILL_IMU_DPS`, `GYRO_STILL_S`, `GYRO_DRIFT_MAX_DPS`, `GYRO_MAX_ZEROS` | 8, 0.5, 1.0, 0.3, 3 | TUNE (6.6.1; the first, fourth, and fifth are patch 01's values) |
| `ODOM_MAX_TURN_DPS`, `ODOM_FAULT_WINDOW` | 540, 6 of 20 | MEASURE (top turn rate), TUNE (the real fault rate) (6.6.3) |
| `START_ASSERT_MAX_S`, `START_POSE_TOL_IN`, `START_POSE_TOL_DEG` | 0.5, 3, 5 | StarterBot values (6.6.4) |
| `GATE_TURN_AT_REST_DPS`, `GATE_HEADING_DEG`, `GATE_IMU_DEG`, `GATE_TAG_DEG`, `GATE_RETRY_S` | 2, 5, 3, 4, 2 | TUNE (6.6.5) |
| `SPIN_TURN_CMD`, `SPIN_NO_PROGRESS_S`, `SPIN_IMU_DPS`, `SPIN_IMU_S` | 0.8, 1.5, 90, 1.0 | TUNE (6.6.6) |
| `AUTO_HEADING_DISAGREE_ACTION` | HOLD | README decision R-SPIN-1 (HOLD or IMU) |
| `LL_MAX_AGE_MS`, `LL_TIME_TRIM_MS`, `LL_TIME_SOURCE` | 100, 0, HUB_STAMP | TUNE, MEASURE (FL-LOC-3, L1) |
| `SIGMA_ANG_DEG`, `SIGMA_MAP_MM`, `SIGMA_T_MS`, `EXPOSURE_MS` | 0.10, 5, 5, 4 | MEASURE |
| `SIGMA_PITCH_DEG`, `PITCH_PER_G_DEG` | 0.3, 1.5 | TUNE |
| `TAG_POS_FLOOR_MM`, `TAG_HEAD_FLOOR_DEG`, `TURRET_BACKLASH_DEG` | 15, 0.5, 0.8 | TUNE, MEASURE |
| `FULL_BASELINE_M`, `MIN_TAG_PX`, `MAX_TAG_RANGE_M`, `MAX_RESID_DEG` | 0.2286, 15, 3.0, 0.5 | TUNE |
| `MAX_CAM_YAW_RATE_DPS`, `MAX_TURRET_RATE_DPS`, `REVERSAL_HOLD_S`, `MAX_SPEED_MPS` | 90, 120, 0.1, 1.2 | TUNE (rates as the maximum over the exposure-plus-latency window, L4) |
| `PITCH_SOLVE_OFF_K` | 3 (times `SIGMA_PITCH`) | TUNE (8.6, L7) |
| `HEADING_JUMP_ENABLED`, `HEADING_JUMP_AUTO_DEG`, `HEADING_JUMP_TELEOP_DEG` | false until the first floor drive, 4, 10 | TUNE (8.6, L6 [B]) |
| `PREFER_GOAL_TAGS` | false until the first calibration | TUNE (8.6, L8 [B]) |
| `TAG_D2_GATE_ENABLED` | false | only if data asks (8.6 [C]) |
| `EST_MODE` | SHADOW (APPLY only after the gate in 12.3) | gate |
| `EST_MAX_JUMP_IN`, `EST_RECOVER_FRAMES` | 12 (0.30 m), 3 | TUNE (passed to `maxJumpIn`; the 4th agreeing frame is accepted) |
| `EST_MAX_AGE_MS`, `EST_MAX_SPIN_DPS`, `EST_MAX_SPEED_IPS` | 100, 90, 47 | TUNE (match Queen Bee's source gates) |
| `EST_MAX_RANGE_IN` | `MAX_TAG_RANGE_M / 0.0254` (118) | derived, not tuned on its own (7.4) |
| `EST_ODO_STD_IN`, `EST_ODO_STD_RAD` | from `K_ALONG`, `K_CROSS`, `K_TURN` at 1 m (about 0.6 in, 0.003) | TUNE |
| `XY_MODE_HEADING_STD_RAD` | 10 | settled: accepted by the pinned estimator (7.3); `EstimatorWiringTest` re-checks each re-pin |
| `DRIFT_ON_MPS`, `DRIFT_OFF_MPS`, `DRIFT_STEP_M` | 0.025, 0.015, 0.05 | TUNE (13.2, L9) |
| `FIRSTLOCK_FRAMES`, `FIRSTLOCK_AGREE_M`, `FIRSTLOCK_AGREE_DEG` | 3, 0.10, 6 | StarterBot values |
| `USE_OPPONENT_HIVE_TAGS` | true | TUNE |
| `WALL_ENABLED` | true | pit switch |
| `WALL_GAIN[4]`, `WALL_OFFSET_MM[4]`, `WALL_BIAS_MM`, `WALL_LATENCY_MS` | 1000/3.3 per V, 0, 1.1, 30 | MEASURE (Robot Check, FL-LOC-6, FL-LOC-7) |
| `R_CLEAN_MM[4]` (F, L, R, rear) | 180, 180, 180, 280 | VERIFY W1 |
| `WALL_SQUARE_DEG`, `WALL_GATE_MM`, `WALL_BLOCKED_MM`, `WALL_READTHROUGH_MM` | 10, 30 (user), 60, 60 | TUNE |
| `WALL_MEDIAN_MIN`, `WALL_MEDIAN_MAX`, `WALL_WINDOW_MS`, `WALL_WINDOW_FRONT_MS`, `WALL_STEADY_MM` | 3, 5, 150, 250, 20 | user (3 to 5), TUNE |
| `WALL_MAX_NORMAL_SPEED_MPS`, `WALL_MAX_TURN_DPS`, `WALL_SIGMA_MM` | 0.4, 60, 6 | TUNE, MEASURE |
| `WALL_STUCK_S`, `WALL_STUCK_MOVE_MM`, `WALL_REACT_S` | 0.5, 20, 0.2 | TUNE (9.3, 9.8, L10 [B]) |
| `WALL_ESCAPE_ENABLED` | false (keeps the user's +/-30 mm rule) | user question (20.1 item 1) |
| `STILL_MOVE_M`, `STILL_TURN_DEG` | 0.03, 2 | TUNE |
| `ANCHOR_*` | skeleton values (10.2) | TUNE (FL-LOC-8) |
| `POSE_AIM_SIGMA_MM`, `POSE_RANGE_SIGMA_MM` | 35, 40 | TUNE (`FIX_MAX_AGE_S`, 1.5 s, lives with the shot constants, `SHOT-PHYSICS.md` 12.4) |
| `PEDRO_SLEW_MPS`, `PEDRO_SLEW_DPS`, `PEDRO_SNAP_M`, `PEDRO_SNAP_DEG` | 0.0508, 5, 0.15, 5 | TUNE |
| `REPLAN_JUMP_M` | 0.076 | `ARCHITECTURE.md` 11.2 |
| `SHADOW_ALERT_M`, `SHADOW_ALERT_S` | 0.076, 1.0 | `ARCHITECTURE.md` 8.1 |

## 18. Tests

### 18.1 JUnit (M3 unless noted; all hard gates)

| Test | Checks |
|---|---|
| `PoseUncertaintyTest` | predict with no motion leaves `P` unchanged; `P` grows with distance and turn only; `F` against a numeric Jacobian; floors hold; a tag accept shrinks only the diagonal and never moves the pose |
| `RangeLayerTest` | Joseph update keeps `P` symmetric and positive; a perfect 1-axis measurement with tiny `R` moves the pose onto it along that axis only; corrections rotate about the robot, not the field origin (known answer); APPLY fold moves `T` by exactly the estimator's correction |
| `PoseUncertaintyConsistencyTest` | in a 2000-update synthetic run with the true noise, mean NIS is 0.8 to 1.2 times the dof |
| `OdomHistoryTest`, `MechanismHistoryTest` | interpolation, heading wrap, ring overwrite, out-of-window false, reversal stamp |
| `CameraChainTest` | known answers at turret 0, +90, 180, -200 deg and lift 0 and 150 mm, computed by hand in the test: lens field point and camera axes; portrait roll flag |
| `TagSolverTest` | tags rendered from a true pose with noise: FULL and XY within the 8.5 table at 1, 2, and 3 m; mode choice by baseline; pitch unknown absorbs a 1 deg pitch error (range error under 30 mm at 2 m); exactly 3 iterations; cross-check against `TagBearingFix`; **the collinear CELL row at 3 m with a 1 deg pitch error and the loosest pitch prior** stays inside the 3 m row or falls back to XY (championship L12 [A]); the solve reads the no-crosshair angles (a crosshair offset in the fake result moves nothing, L2) |
| `TagGateTest` | every reason in 8.6 from a built frame, including `ROBOT_TILTED`, `PITCH_SOLVE_OFF`, a capture time later than `readNs` (`STALE`), a turn-rate spike inside the exposure-plus-latency window but not at `t_cap` (`TURNING_TOO_FAST`, L4), and `HEADING_JUMP` demoting to XY with the AUTO and TeleOp limits; first lock |
| `EstimatorWiringTest` | with the real pinned `KineticPoseEstimator`: the XY-mode heading std dev (10 rad) is accepted, not HIGH_STDDEV, and leaves heading within 0.01 deg; a 0.4 m error is refused as JUMP for 3 agreeing frames and accepted on the 4th; a 4 deg heading error alone is not refused by the estimator (so `HEADING_JUMP` is needed); `fieldBounds(S/2, S/2, 2)` refuses a pose 3 in past the wall; the estimator is fed `T o odo`, so a Pinpoint reset jump moves nothing; a range update and a folded correction never land in the same loop |
| `TiltWatchTest` (L3) | a `BUMP` starts a 0.5 s burst; TILTED with hysteresis; a silent IMU in a burst is `TILT_UNKNOWN`, never LEVEL; `Q_tilt` grows with tilt and step and is zero when still; burst requests from other owners extend it |
| `PinpointLossTest` | runtime loss of 0.3 s (coast, no LOST), 1 s and 5 s (LOST; paths stop; shots by camera or presets; mechanisms run), then return: re-seed, `est.reset`, UNCERTAIN until a fix; FATAL only for a missing device at INIT |
| `HiveFitTest` | tags classify to the right tilt state with a 0.3 m pose error; mid-tip frames rejected |
| `WallGeometryTest` | `dr/dtheta` is 0 square on and about 0.6 mm/deg at 10 deg for the front sensor; spot extents; corner and FLOWER zones |
| `WallUpdateTest` | every reason in 9.3 (`SENSOR_TIMEOUT` and `STUCK` included); the innovation median is unchanged by constant-speed motion; anti-creep (a steady 25 mm bias cannot move a still robot more than one update); escape on and off; a clearance check uses `range - v_n * WALL_REACT_S` |
| `ContactAnchorsTest` | the skeleton's tests, ported; contact plane the rail inset inside the wall face (from `FieldConfig`); FLOWER dock with the signature check |
| `HeadingCheckTest` | no switch on noise; switch on a simulated pod-heading fault within 2 checks; no switch back; the seed check trips on a steady 2 deg/s Pinpoint drift within 6 s and never on a 0.5 deg/min IMU drift over 150 s; a frozen, identity, exactly-0, or jumping IMU turns the check off and is never followed; in AUTO a trip gives `HEADING_DISAGREE` and zero drive power the same loop (2026-12-14) |
| `GyroGuardTest` (2026-12-14) | no zero until the INIT confirm; the first zero only after 1 s still (pods and IMU); a robot turned at 5 to 180 deg/s across the confirm is never zeroed while turning; drift over 0.3 deg/s re-zeros; 3 drifting zeros refuse; movement then stillness re-zeros with `recalibrateIMU` and `T` absorbs it (the fused pose does not move); pods still but IMU turning (carried in the air) is not still; no IMU gives pods-only and says so; nothing after START except the 6.6.7 recovery |
| `NoStrayGyroZeroTest` (2026-12-14, `arch`) | `recalibrateIMU`, `resetPosAndIMU`, `setPosition`, and `new PinpointLocalizer` appear only in `io/hardware/OdometryIOHardware`, and are reached only through `GyroGuard` and `PinpointSetup` (source scan) |
| `PinpointSetupTest` (2026-12-14) | offsets read back twice before a mismatch counts; 3 write tries then `PINPOINT_CONFIG_FAILED`; CRC on only for firmware 3 or newer; one READY to NOT_READY change only schedules a read-back; two wrong read-backs give `PINPOINT_RESTARTED` and a re-write |
| `OdometryGuardTest` (2026-12-14) | each refusal alone (NaN in every field, infinity, exactly (0, 0, 0), `FAULT_BAD_READ`, a jump, a turn over 540 deg/s); the held pose is what the Pedro view gets; 5 in a row and 6 of 20 trip `ODOM_UNRELIABLE`, 5 of 20 scattered does not; a reset counts only after 3 agreeing READY readings |
| `StartAssertTest` (2026-12-14) | inputs are read before any decision on the START loop; no path is built on the assert loop; START during CALIBRATING waits; a reading over 3 in or 5 deg from the seed holds; no clean reading in 0.5 s gives `START_POSE_NOT_SEEN` and zero power; Pedro's start pose read back matches |
| `HeadingGateTest` (2026-12-14) | every fail reason of 6.6.5 alone; a fail keeps drive power at exactly 0 and builds no path; a NOT_READY that clears within 2 s lets the path start; a fail held 2 s holds for the rest of AUTO; camera-relative pre-load shots still allowed; never a turn command during a hold |
| `SpinWatchdogTest` (2026-12-14) | both trip rules on recorded and synthetic traces; no trip on a planned pre-turn of 180 deg, a hard turn that makes progress, or a TeleOp spin |
| `DriveNanGuardTest` (2026-12-14) | NaN and infinite powers from the Pedro shim and each assist become 0 with one `DRIVE_NAN` line; a finite power passes unchanged |
| `PoseViewsTest` | the Pedro view never moves faster than the slew limits; it converges; snap only between paths; the driver heading never changes on tag, wall, or anchor updates |
| `PoseStateTest` | `sigmaAlongCross` known answers; `POSE_UNCERTAIN` thresholds (with M4's `FireGate` tests) |
| `EstimatorPublishTest` | the estimator's `send()` is called only in step 15 with competition mode off (counting `KineticPort` fake) |
| `DriftMeterTest` | known corrections give the expected mm/m and deg/turn; NIS window; `DRIFTING` on and off with hysteresis, and a step over `DRIFT_STEP_M` resets the window instead of counting as drift (L9) |
| `LocZeroAllocTest`, `LocOpCountTest`, `LocCpuBudgetTest` | 0 bytes per loop; the operation counts in 15; per-part times with the hub factor (CI wide margin) |
| `InputsRoundTripTest` (M1) | the four localization Inputs classes, every field |

### 18.2 Sim (`SimWorld`, M3)

The sensor plants follow `SIMULATORS.md` 11.5; `TEST-PLAN.md` 6 owns their detail and the scenario table. What
localization needs from them:

1. **Pinpoint at the tick level:** pod counts rebuilt from the true chassis motion at the pod positions, with scale
   and offset error, quantization, sideways scrub, and lost-count bursts on bumps (a lifted pod reads nothing), a
   Pinpoint-like integrator in substeps that reports READY or not, and an IMU with scale error, a random-walk bias,
   and white noise scaled by sqrt(dt).
2. **A Limelight that outputs what a 3A outputs:** per-tag corners, tx, ty, the no-crosshair angles, the latency
   fields, the hub stamp, and the frame key, served on a modeled poll thread; corners projected from the camera pose
   at capture time (turret and lift from history), with corner noise, occlusion, edge-on and small-tag drops, motion
   blur, and rolling shutter. **The sim never reuses `TagSolver`**, so the solver is tested, not copied.
3. **HIVE tags move with the tilt state,** so frames taken mid-tip exercise `TAG_ON_MOVING_CELL`.
4. **Wall sensors as 25 deg cones** of several rays that balls, robots, the HIVE, and FLOWERs can block.
5. **Truth scoring** (`FusionTruthScoreTest`): ATE (absolute trajectory error) over the match, the pose error at each
   shot, NEES (the 3-dof error against `P`) averaging near 3, and a confusion matrix for every reject reason
   (rejected but good, accepted but bad). The matrix is what decides `TAG_D2_GATE_ENABLED` (8.6 [C]).
6. **Scenarios** (`FusionScenarioTest`, `TEST-PLAN.md` 6): a side shove mid-path, pods lifted on a bump, the turret
   slewing at full speed, tags blocked for 3 s, the HIVE tilting, a Limelight reboot (2 s with no frames), a 150 ms
   latency spike, the Pinpoint not READY at START, and a wall sensor blocked by a ball; each with its stated error bound
   and the reject reasons it expects (`ROBOT_TILTED` and `TILTED` added for the bump case).
7. **Calibrated once from the robot:** corner noise and latency from a still log, sigma versus range from logged
   residuals, and the read times (FL-01, FL-LOC-3, FL-LOC-4). Every number not yet measured is labeled [est].

`LocSimTest`, 20 fixed seeds, a 160 s match path with: Pinpoint scale error 1% and slip events, camera noise per the
8.5 model with latency and the measured frame rate, a HIVE TIP at 40 s, Limelight dropouts, a partner robot that
blocks a wall sensor, a clear-panel read-through, a bump that lifts a pod, and a pod-heading fault in one seed. Pass
bands [est]:

| Measure | Band |
|---|---|
| Position error p95 while `fixAgeS <= 0.5 s` | 30 mm or less |
| Position error p95 over the whole match | 80 mm or less |
| Heading error p95 | 1.0 deg or less |
| Wrong-state tag updates after the TIP | 0 |
| Updates accepted from a blocked or read-through wall reading | 0 |
| Pedro view step size | never over the slew limit, except snaps between paths |
| NIS mean per source | 0.5 to 2 |
| NEES mean (3 dof, against truth) | 2 to 4 |
| Accepted-but-bad tag frames (error over 3 sigma) | under 1% |

Fault runs (`ARCHITECTURE.md` 18 "Faults"): Pinpoint runtime loss of 0.3, 1, and 5 s with return, reset jump,
`EH_LOST`, turret zero loss, Limelight loss; each ends in the named mode with no crash. Every seed runs in SHADOW and
in APPLY (`ModeCompare`, 12.3).

**Auto-spin race runs (`AutoSpinSimTest`, 2026-12-14, M3; the scenarios are owned by `TEST-PLAN.md` 6.14).** The sim
Pinpoint gains a gyro-zero model: a zero lasts 0.25 s [VERIFY on a hub] with status CALIBRATING, and its bias error
equals the mean true turn rate during that window plus the zero's noise; a power-up zero happens on every restart;
a restart also returns the settings to FORWARD and offset 0 (an inference, `AUTO-SPIN.md` C2, so the sim also runs a
"settings kept" variant); a failed read returns zero bytes, which the sim driver model turns into (0, 0, 0)
NOT_READY (firmware 3 without CRC), `FAULT_BAD_READ` (CRC on), or the old pose (firmware 1 and 2). The pass line for
every run: **no turn in place** (true yaw rate over 90 deg/s for over 1 s while the true translation is under
0.1 m/s and the plan asks for under 15 deg/s of turn) in any seed, and each run ends either driving its route within
the normal error bands or holding with zero drive power and the expected named reason.

### 18.3 Replay

`ReplayParityTest` covers localization through the golden logs (bit for bit). One golden log has a TIP, a JUMP recovery,
a wall-gated stretch, and an anchor.

### 18.4 On the field and robot

The FieldLab and robot tests in 13.4, with results in `data/fieldlab.json` and `data/measured.json`. Robot Check
gains these localization steps (Test Day Markdown, one script and two runners, `ARCHITECTURE.md` 16): Pinpoint
READY and rate; a 1 m push against a tape (error under 10 mm [est]); IMU agrees with the Pinpoint over a 90 deg
turn by hand; the Pinpoint yaw scalar from 10 turns in place (6.4 [B], L11); each wall sensor against a 150 mm gauge
(within 5 mm [est]); the Limelight sees tags and the turret zero check is within limits; the chain check (8.9, on
blocks or on the floor, user present). These steps name results, not Kinetic page steps, so Kinetic's one-person
redesign of its test pages (`SOLO-TESTING-SPEC.md`) changes nothing here.

Added 2026-12-14 (auto-spin; on Queen Bee at M9, with the user present, on a clear field area and no balls loaded):
- **Race reproduction (the research's bench test A, `AUTO-SPIN.md` 5.3):** turn the robot slowly by hand across the
  INIT confirm and for 1.5 s after it, then let go. Pass: `GyroGuard` shows `waiting for still`, then zeros once the
  robot is still, and the drift check passes; with the guard switched off on a test build only, the same action shows
  the drift (proves the test is real). Repeat at 3 turn rates.
- **Pinpoint restart in INIT (bench test C, `AUTO-SPIN.md` 5.5):** unplug the Pinpoint I2C cable for 2 s after the
  INIT confirm. Pass: `PINPOINT RESTARTED: settings sent again`, a new zero once still, and a short straight test
  route drives straight.
- **PLAY during a zero:** touch the robot, then press PLAY about 1.2 s later. Pass: START waits for READY and the
  route starts within 0.5 s, or `START_POSE_NOT_SEEN` holds.
- **Cross-check sanity:** a full 30 s practice route; the IMU and Pinpoint heading changes agree within 5 deg at the
  end, and `loopMs` stays inside the budget with the 10 Hz IMU slot (sets `HEADING_SEED_TRIP_DEG`).
- **Firmware and CRC:** the INIT line shows the firmware; with CRC on, unplugging the I2C cable for 0.5 s mid-route
  (on blocks) shows `ODOM_BAD_READ`, never `ODOM_ZERO`.

## 19. Kinetic beta-test hooks

Queen Bee is Kinetic's beta robot. Kinetic's `BETA-TESTS.md` is final; each hook below names its KB test (map in
`KINETIC-PLAN.md` 0.1), and Kinetic's steps win where they differ. No KB test runs on the StarterBot. A hook that needs Queen Bee's code runs from `opmodes/beta` under `BetaGuard`
(on-blocks or user-present confirm, 0.6 power clamp, never with `MATCH_LOCK`, and the one button rule: A confirms; X,
B, and BACK always stop; any other button stops unless the OpMode declares it exempt, `ARCHITECTURE.md` 14.1); a hook that moves nothing needs no wrapper.
Each records with `BetaLog` into
`docs/kinetic-beta-results.md` (raw robot numbers allowed there; generic round numbers in anything sent to Kinetic).
The Kinetic session drives only the Kinetic app, never the Driver Station, is messaged before any Kinetic-driven test
that moves a motor or servo, and never starts motion: motion clicks on Kinetic pages are made by the user, or by the
Queen Bee session with the user present (`BETA-TESTS.md` 1.2 rule 5). Nothing runs during a match (R704, R904).

| Hook | Kinetic feature | Tier | OpMode |
|---|---|---|---|
| LOC-B1 (KB-41, KB-08) | Pose estimator with real odometry and turret-corrected vision: first SHADOW, then APPLY (the last step of the gate in 12.3). KB-08 (the template's per-loop `updateRobotOrientation` cost) runs on a scratch build of the template-style vision code (`BETA-TESTS.md` 1.2 rule 1), because Queen Bee's own code never makes that call (8.8) | D on a field (slow, 0.5 m/s cap), user present | `BetaLocEstimator` |
| LOC-B2 (KB-43, KB-44, KB-39) | Vision page filled by hand from a camera that turns; KB-39's tx and ty definition and ty sign also settle the angle model in 8.4 | KB-43 and KB-44: A; KB-39: D (a tag at a known offset); Queen Bee's turning-camera part runs on blocks (B, the turret moves) | `BetaVisionTurret` |
| LOC-B6 (KB-38) | BIOBUZZ 3D tag order against the real field, done with FL-LOC-5 (8.1) | D (on a field; nothing moves) | none (a field check) |
| LOC-B3 (KB-05) | Device Tester sensor watch on the IMU and the front REV 2m (the pinned watch reads only IMU, I2C distance, switch, and color sensors; the Pinpoint, the analog lasers, Axon feedback, and the Through Bore stay in `QbPortCheck`, `PORT-MAP.md` 3.14) | A, hub only, nothing moves | `BetaSensorWatch` (or Kinetic's own tester OpMode) |
| LOC-B4 (KB-13, KB-59) | Robot 3D POIs that follow the turret and the lift | KB-13: A; KB-59: D (its shots run in `QbShotCalibration`); the POI-follow check itself on blocks (B) | `BetaPoiFollow` |
| LOC-B5 (KB-41) | Field widget traces (`Field/Odometry` raw, `Field/Robot` fused, `Field/Fused`, `Field/Pedro`) and the G10 wall-ray workaround | D with KB-41 (a floor rehearsal first is allowed), user present | `BetaLocEstimator` |

KB-36 (target outline) and KB-37 (PathPlanner offset, BLOCKED) are drive and path tests, not localization hooks, and
KB-40 (`.fmap` axes) does not touch Queen Bee's code (it uses no Limelight field map, 8.8). The earlier LOC-B2 row
listed them; `KINETIC-PLAN.md` 0.1 now gives each a home (KB-36 and KB-37 in beta OpModes, KB-40 on the Vision page
with the Limelight only). KB-49 (the camera-pose helper's Limelight part) stays BLOCKED until its lane is in a train;
when it lands, LOC-B2 compares its answer with `CameraChain` at turret 0.

**One-person test pages.** Kinetic's Phase A app watchdog stops a run when the pose freezes, using the drive
encoders for team-follower runs (`SOLO-TESTING-SPEC.md` 2.5). Queen Bee's drive encoders are not wired (6.2), so the
app (planned, not built yet) would list those runs as "No frozen-position check"; the user stays at the Driver Hub STOP
for them. Kinetic's library OpModes are never wrapped by Queen Bee; Queen Bee's own OpModes get the frozen-localizer
stop from `BetaPrompts` (request G42), which uses the Pinpoint pose speed (section 2). The real-robot checks Kinetic asks of its beta robot
(`SOLO-TESTING-SPEC.md` 13, items 3 and 7: the frozen-pose watchdog and the localization test run alone) are run with
the user, like any KB test.

## 20. Open items and changes

### 20.1 Open decisions for the user

1. **Wall gate escape** (9.6): accept a steady wall reading outside +/-30 mm when `P` says the pose may be that far
   off? Default: **no** (keep the user's +/-30 mm rule; the escape is built but off).
2. **FLOWER dock stop shape:** if the shovel's docking stop centers on the FLOWER, the dock anchors both axes;
   otherwise one. (A CAD question for the shovel v2 front-end design [WAIT SHOVEL-SPEC-v2].)
3. **Pinpoint reset at the INIT confirm** (the 1 s hold) instead of setting it at PLAY (6.1).
4. (`ARCHITECTURE.md` 24, item 7; README A7) Limelight offset. **Resolved 2026-12-11 (the user's decision 8b): a
   fixed 100 mm code constant.** The CAD's 95.0 mm (lens) is only a note. The mount calibration (8.9) checks the
   100 mm and warns if it disagrees; it never replaces it.
5. **Keep Queen Bee's own fusion (`QbFusion`) instead of `KineticPoseEstimator`?** Default: **no**. The final
   `ROADMAP.md` says INTEGRATE; keeping `QbFusion` would rebuild a shipped Kinetic feature.

### 20.2 To verify

- Wall top: no manual value; 304.8 mm (12 in) is a planning value and the sensor-cone study used 312 mm. It sets the
  clean range (about 220 vs 253 mm). FL-04 measures it on our field and bench test W1 on a real perimeter panel
  decides.
- Clear-panel behavior of both sensor models (read-through, angle limit) in W1.
- Limelight 3A FTC API: the getters exist in the SDK Javadoc (`CHAMPIONSHIP-CODE.md` 3.9); still open are the hub
  stamp's clock base and the staleness getter (FL-LOC-3), the no-crosshair sign conventions and the angle model
  (KB-39), the real result keys (KB-07), allocation on the loop thread (FL-01), image rotation, field of view and
  resolution.
- Pinpoint: V2 bulk read with velocity, status enum, reset time and stillness, rate band, pose kept between OpModes,
  and the yaw scalar (Robot Check, 6.4).
- Hub IMU: the cost of one read, which sets the burst's loop cost (FL-01, 6.5).
- How to tell a new analog sample from a held one (9.5; also the `STUCK` rule).
- Turret encoder position in the gear train and the backlash; the turret angle sign.
- Which robot part touches the wall first (shield or bumper).
- Tag id order on each plate (FL-LOC-5, KB-38) and the start tilt state (the TU13 setup figure, 3.2).
- Kinetic items: settled against the final `INTEGRATION.md`, `ROADMAP.md`, and `BETA-TESTS.md` and the pinned source
  (2026-12-12). Re-check sections 2, 7.4, 12, and 16 at each re-pin (a new commit may change the estimator's gates or
  add the absorbed-correction read).

### 20.3 Changes needed in `ARCHITECTURE.md`

Resolved 2026-12-11: every item below is applied or rejected in `ARCHITECTURE.md` 25 (item 2 and 12 were replaced
by the estimator design; item 5's escape is off by default).


1. **Sections 4 and 21 (class list):** add `localization/PoseState` (already used in 5.1 and 9.1 but not listed),
   `CameraChain`, `TagSolver`, `HeadingCheck`, `DriftMeter`, and `localization/calib/MountCalibrator`; add test-tree
   `replay/LocReport`.
2. **Section 8.1, correction:** say that `OffsetFilter`'s covariance is the pose error at the robot's current
   position (an error-state filter with the odometry Jacobian), so corrections rotate about the robot, not the field
   origin.
3. **Section 8.1, backbone:** "set once at PLAY from the start pose" becomes "reset once at the INIT confirm and never
   written; the start pose lives in the offset" (pending decision 20.1 item 3).
4. **Section 8.1, process noise:** add the optional heading time term (default 0) and the `BUMP` inflation.
5. **Section 8.1, wall sensors:** square band 10 deg instead of about 15 (the perpendicular foot must stay inside the
   +/-12.5 deg cone); clean range for the front and sides set by the wall top (about 220 mm at the 12 in planning value;
   253 mm needs the study's 312 mm wall top) [MEASURE FL-04, VERIFY W1]; new reasons `READ_THROUGH`, `NOT_STEADY`, `STILL_REPEAT`,
   `CONE_HITS_CORNER`, `CONE_HITS_FIELD_ELEMENT`, `TOO_FEW_SAMPLES`; the median runs over innovations, not raw
   ranges; the escape rule (pending decision 20.1 item 1).
6. **Section 8.1, tag gates:** add `CAMERA_POSE_UNKNOWN`, `RESIDUAL_TOO_BIG`, `INCONSISTENT`, `UNKNOWN_TAG`,
   `HIVE_STATE_UNKNOWN`, `LL_DISCONNECTED`, and `WRONG_PIPELINE`; define `TURNING_TOO_FAST` on the camera's field yaw
   rate (robot turn plus turret rate), and `TURRET_MOVING_TOO_FAST` to include the backlash hold after a reversal.
7. **Section 8.1, MegaTag2:** replace "If MegaTag2 is used..." with: Queen Bee solves the pose itself from the tags'
   image angles (`TagSolver`); the Limelight's botpose and MegaTag outputs are logged for comparison only.
8. **Section 8.2 table:** add rows for `DriveToPose` and `DockController` (Pedro view on approach, best pose plus the
   direct wall range for the final segment) and for the driver's field-centric heading (never changed by vision);
   the Kinetic display row adds `Field/Odometry` (raw).
9. **Section 9.4:** add fire reason `POSE_UNCERTAIN` (section 11.2), and define `NO_RECENT_FIX` as "no accepted tag
   update within `FIX_MAX_AGE_S`".
10. **Section 5.5:** in IMU heading mode, the IMU slot runs every 5th loop (about 0.16 more transactions per loop).
11. **Sections 6.2 and 21, `WallSensors`:** it keeps conversion, stamps, and the raw ring for docking; the blocked
    flags move to `WallUpdate` (they need the prediction).
12. **Section 8.1 and 14, `ShadowCompare`:** runs only with `MATCH_LOCK` off; after a match, replay runs it on the log.
13. **Section 7.2 faults:** add `PINPOINT_RESET` (odometry pose jump absorbed by the offset) and state that a lift zero
    UNKNOWN or `EH_LOST` stops tag fixes (`CAMERA_POSE_UNKNOWN`) and drops the right and rear wall sensors.
14. **Section 12, frames:** localization works in the team field frame in meters (same axes as Pedro).
15. **Section 18:** list the localization tests (or point to this file's section 18).
16. **Section 23 risks:** add A18 "clear perimeter panels and an uncertain wall top shrink the wall sensors' useful
    range" (handling: W1, `READ_THROUGH`, `R_CLEAN` tunable, tags do the work away from walls) and A19 "a turret zero
    error enters the tag heading" (handling: it cancels in the aim, 8.9; logged as `camYawResidRad`; INIT check).
17. **Section 24:** add the open decisions in 20.1 items 1 to 3.
18. **Sections 0 and 14.1:** the three Kinetic files are FINAL (applied 2026-12-11).

### 20.4 Requests for Kinetic (generic wording, for `kinetic-requests.md`)

- **L-R1 Uncertainty with a pose:** let a published pose carry its standard deviations (x, y, heading) so the Field
  widget draws an ellipse. Use case: a team's own fusion shows 20 mm when tags are in view and 100 mm after a long
  drive without them.
- **L-R2 (adds to G10) one-axis range measurements in the pose estimator:** a distance sensor with a mount pose and
  cone feeds a single-axis correction, with gates for blocked and read-through readings. Use case: 4 distance sensors
  near walls correct one axis each within about 200 mm of a wall.
- **L-R3 (adds to G5) per-frame robot-to-camera transform in the pose estimator:** the camera pose at capture time
  comes from the team's code (a turret angle and lift height history). Use case: a camera on a turret that turns
  180 degrees per second.
- **L-R4 changing tag layouts:** a way to swap the field tag map at run time (a game element that tips and moves its
  tags between two known poses). Use case: tags on a seesaw that swings 60 degrees.
- **L-R5 (Kinetic's own open gap, `INTEGRATION.md` 1.3) absorbed-correction read:** a public read of the correction
  the estimator found in the odometry in APPLY, and a flag when it looked for one and did not find it. Use case: a
  team that also moves its own offset (for example from distance sensors) needs to know the fold landed, instead of
  inferring it from the fused pose.
- **L-R6 optional statistical gate and consistency plots** (`SIMULATORS.md` 12 item 22, `CHAMPIONSHIP-CODE.md` 10
  K8): an optional chi-square gate in the estimator that still lets its jump recovery through, a per-mode heading jump
  limit (tighter in AUTO, for example 5 degrees against 30), and NEES and innovation plots per source. Use case: a
  fixed 12 in jump gate passes a 10 in error from a wrong tag map row, and a heading error has no gate at all.

These map onto `SIMULATORS.md` 12 items 22 (L-R1, L-R6), 24 (L-R2), and 25 (L-R3). **Filed in `kinetic-requests.md`
(second reconciliation, 2026-12-12)** under its ids: L-R1 is G38, L-R2 is part of G10, L-R3 is part of G5, L-R4 is
G39, L-R5 is G40, and L-R6 is merged into G34. This file now cites the G ids.

### 20.5 The 2026-12-12 reconciliation pass

Inputs: the final `INTEGRATION.md`, `ROADMAP.md`, and `BETA-TESTS.md` (pin 7128e3c, tree 7eaa9c5), the pinned
`KineticPoseEstimator`, `KineticTunable`, and `KineticVision` source, `SOLO-TESTING-SPEC.md`, `SIMULATORS.md` 11.5 and
12, `CHAMPIONSHIP-CODE.md` 9.1 and 10, the field measurements of that date (replaced on 2026-12-14 by game-manual
values, `data/field.json`), and `MANUAL-TU13.md` (no rule change).

**Marks.** Resolved: the tunables mark (17, from `ROADMAP.md` 3 and the pinned `KineticTunable`), the "every Kinetic
item" mark (20.2), the XY-mode 10 rad std dev (7.3, pinned gate 6), the tx sign (8.4, `INTEGRATION.md` 4.1), and the
frame match with `pedro` (3.1, `INTEGRATION.md` 4.1). Kept, because no input says: the start tilt state (3.2, the TU13
setup figure), the tag order on each plate (FL-LOC-5, KB-38), the ty sign and angle model (KB-39), and the hub stamp's
clock base (FL-LOC-3).

**Contradictions fixed.** `fieldBounds(72, 72, 2)` in 7.4 and 16 against 3.1's one field size (now S/2); the 8.1
tag map's older numbers against 3.2 (now from `data/field.json`, with ids per CELL and both tilt states); the 8.3
capture time still on the staleness form against 3.4's L1 rule; a fixed bump covariance in 7.2 and 16 against 6.2's
L3 rule; section 6.5 named in 1, 5, and 6.2 (and by `SHOT-PHYSICS.md` and `AUTO-PLANNER.md`) but missing (now
written); the JUMP recovery count (the 4th agreeing frame is accepted, pinned source); the estimator's LOW_AREA and
RATE_LIMIT described as running (both off by default); the covariance-readback cite (not `INTEGRATION.md` 1.3); LOC-B2
listing drive and path KB tests.

**Takeaways applied** (championship tags): L1 [A] 3.4, 8.3; L2 [A] 8.4, 8.5; L3 [A] 6.2, 6.5, 7.2, 8.6, 9.3, 14; L4
[A] 8.6; L5 [A] 7.5; L6 [B] 8.6, 1; L7 [A] 8.3, 8.6; L8 [B] 8.6, 11.2, 13.1; L9 [A] 6.2, 13.2; L10 [B] 9.3, 9.8; L11
[B] 6.4, 13.1, 18.4; L12 [A] 8.5, 18.1; L13 [B] 8.9, 13.4. [B] items are built and off until the first calibration or
floor drive; [C] (`TAG_INCONSISTENT`) is built and off until data asks. Simulators 11.5 items 1 to 8 in 18.2 and 7.4
(item 6 as the [C] tag gate; walls and contacts already gate on `d2`); 12 items 22, 24, and 25 in 20.4.

**Changes needed in other files** (all seven applied in the second reconciliation pass, 2026-12-12; `ARCHITECTURE.md`
25.9 gives each verdict):
1. `ARCHITECTURE.md` 5.5, row "Hub IMU": add the burst (every loop for 0.5 s after a `BUMP`, a routine sample over
   `TILT_ON_DEG`, or a request from the planner's collect legs or the armed shot; 1 transaction per loop while on).
2. `ARCHITECTURE.md` 8.1, tag gates: add `ROBOT_TILTED`, `PITCH_SOLVE_OFF`, `HEADING_JUMP` (a demotion to XY, 4 deg
   AUTO and 10 deg TeleOp, [B]), `NOT_GOAL_TAG` [B], and the window maximum for the rate gates; note the estimator's
   JUMP is position only and the 4th agreeing frame is accepted; `fieldBounds(S/2, S/2, 2)`.
3. `ARCHITECTURE.md` 8.1 and 4/21 class list: add `TiltWatch` and `RangeCheck`; the "HIVE tag map" bullet can point to
   8.1 here for the resolved id table.
4. `ARCHITECTURE.md` 7.1 or 7.2 faults: `TILT_UNKNOWN` (fails closed) and TILTED.
5. `KINETIC-PLAN.md` 27.5 and 27.6: LOC-B2 is KB-43, KB-44, and KB-39; new LOC-B6 (KB-38); KB-36, KB-37, and KB-40
   need a home outside localization; KB-08 runs on a scratch template build.
6. `kinetic-requests.md`: add L-R5 and L-R6 in generic words (20.4).
7. `TEST-PLAN.md` 6 (fusion scenarios): add `ROBOT_TILTED` to the pods-lifted row, and the NEES and accepted-but-bad
   bands of 18.2.

### 20.6 The 2026-12-14 auto-spin reliability pass

Input: `research/auto-spin/AUTO-SPIN.md` (Queen Bee project folder), sections 3 (ranked causes), 4.1 (the seven
StarterBot patches, tested in a scratch clone of the team repo, never applied to it), 6.1 (what to change in Queen
Bee), and 8 (the 2026-12-14 verification). The team repo was only read.

**Edits in this file:** the status note at the top; 6.1 (the zero waits for stillness, `GyroGuard` arms AUTO, two new
lifecycle transitions); 6.2 (every reading passes `OdometryGuard` first; a reset jump counts only once confirmed, and a
single (0, 0, 0) is a failed read); 6.4 (seed check, IMU health rules, AUTO trip = hold); new 6.6 (the whole protocol:
6.6.1 `GyroGuard`, 6.6.2 `PinpointSetup`, 6.6.3 `OdometryGuard` and the drive NaN guard, 6.6.4 the START order and
re-assert, 6.6.5 `HeadingGate`, 6.6.6 the AUTO cross-check and `SpinWatchdog`, 6.6.7 ESD and brownout recovery,
6.6.8 logging); 14 (seven fault rows); 15 (the IMU cost in AUTO and INIT); 16 (six classes, two `HeadingCheck`
methods); 17 (eight tunable rows); 18.1 (nine tests); 18.2 (`AutoSpinSimTest`); 18.4 (five robot checks).

**What changed from the StarterBot patches, and why:**
- The hub IMU is a second stillness witness in `GyroGuard` (patch 01 used the pods alone, so a robot carried in the
  air looked still).
- A robot that is never still does not arm (patch 01 then behaves as today; Queen Bee has no older behavior to keep).
- No position is written at START (Queen Bee keeps the start pose in `T`), so the StarterBot's open risk "the
  Pinpoint may drop a pose written while it calibrates" does not apply; START still waits for a clean reading.
- The heading cross-check has a seed check as well as the window check, and the IMU must pass health rules first.
- A runtime Pinpoint restart marks the heading SUSPECT and re-zeros at the next still moment.

**Still unproven (from `AUTO-SPIN.md` 8.3; each is [VERIFY] above):** whether `recalibrateIMU` keeps the heading;
the zero time on a V2 unit; whether a large bad zero reads `FAULT_IMU_RUNAWAY` or READY; the owned unit's firmware and
whether its CRC byte matches the driver; what the settings fall back to after a power cycle; the robot's top turn
rate, its real fault rate, and the hub IMU drift and scale error over 30 s (they set `ODOM_MAX_TURN_DPS`,
`ODOM_FAULT_WINDOW`, and `HEADING_SEED_TRIP_DEG`). The first five can be measured on any Pinpoint: FieldLab card FL-16
(`TEST-PLAN.md` 8.4) if the user allows it under decision A10.

**Changes needed in other files** (applied in the same pass; `CHANGES-2026-12-14.md` lists each edit):
`ARCHITECTURE.md` 7.1 (the `GYRO` arming check), 7.2 (fault rows), 11.1 (START order), 15 (logging), 21 (classes),
24 (decision 38 = R-SPIN-1), 25.13 (ledger); `AUTO-PLANNER.md` 13.4 (arming and START), 21 (`AutoSpinSimTest`);
`PORT-MAP.md` 5 (F2, F20, F21), 6.4 (INIT lines and refusals), 12 (booklet words); `TEST-PLAN.md` 4.7, 4.11, 6.7,
6.14, 8.4 (FL-16), 11.1, 13; `README.md` 6 and 8.
