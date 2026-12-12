# Queen Bee localization spec (pose estimation)

Status: DESIGN SPEC, 2026-12-11. No code yet. This file is the detailed spec for section 8 of `ARCHITECTURE.md`
("Localization fusion"). It follows that file. Where this spec needs a change to `ARCHITECTURE.md`, the change is
listed in section 20.3; the 2026-12-11 fix pass applied all of them (`ARCHITECTURE.md` 25).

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
[TUNE] = set on the robot or in the sim. [MEASURE] = the team measures it. [VERIFY with the user] = a decision the
user has not made yet.

**Kinetic gates.** On 2026-12-11 the Kinetic session's `INTEGRATION.md`, `ROADMAP.md`, and `BETA-TESTS.md` all say
STATUS: FINAL, for the pin `lib/qb-prerelease` at 7128e3c (library tree 7eaa9c5). This spec follows them;
`KINETIC-PLAN.md` 0.1 holds the gap-to-tag table and the KB id map. A [VERIFY against INTEGRATION.md] mark left here
means "check this call shape in the pinned source when the code is written".

**Capability tags** (from `ARCHITECTURE.md` section 0): INTEGRATE (Kinetic has it), WAIT 1.9.0 or WAIT 1.10.0 (thin
adapter until that named release), BUILD (Queen Bee owns it, with the reason; a gap with no planned release is BUILD
and its request stays open).

**Units.** SI inside all localization code (meters, radians, seconds), with a unit suffix on every name (`xM`,
`headingRad`, `sampleNs`). Millimeters appear in this file where they read better; the code uses meters. Inches
appear only at the Pedro, Kinetic, and ported-route boundaries, through `FieldFrames`.

**Sources.** `ARCHITECTURE.md`; `notes-qb-data.md` (sensor mounts from the CAD); `notes-rules.md` (field numbers);
`notes-starterbot.md` section 13 (the StarterBot's estimator); `notes-user-frc.md` section 7 (the user's FRC vision
fusion); `notes-practice-autos.md` section 3 (best practice); `notes-kinetic.md` section 10 (Kinetic's estimator);
the sensor-cone study `proposal/h/sensor-shroud/SENSOR-SHROUD.md`; the official field measurements
`proposal/h/field/field_official.json` (Queen Bee project folder, local only, never in this repo); and the skeleton's
`logic/vision`, `logic/field`, and `logic/drive/OdometryCorrection` classes, which this design keeps and adapts.

**Public repo.** This file will be public. It holds measured field dimensions only, never the field CAD or a model
made from it, and no email address or local user path.

## 1. The short version

1. **Pinpoint odometry is the backbone.** It is reset once in INIT and never written again. Queen Bee never moves the
   odometry; it keeps a correction `T` (an offset from the odometry frame to the field) and moves only `T`
   (the StarterBot rule, kept).
2. **Kinetic's `KineticPoseEstimator` fuses odometry and tags (INTEGRATE).** Each loop it gets the corrected
   odometry pose (`T` applied to the Pinpoint pose), and each accepted Limelight frame becomes one `addVision` call
   with Queen Bee's own solved robot pose, capture time, and per-axis standard deviations. In APPLY mode its
   correction is added to `T` in the same loop. Its own gates (age, jump with recovery frames, spin, speed, area,
   tags, field bounds, rate) run after Queen Bee's.
3. **The Limelight rides the turret and the lift,** so Queen Bee builds the camera pose itself for every frame from
   the odometry, turret angle, and lift height **at the frame's capture time** (two 1.5 s history rings). It solves
   the robot pose from the tags' image angles with a tiny fixed-size least-squares solve (`TagSolver`, BUILD), not
   from the Limelight's own botpose, because the only AprilTags on the field ride the tipping HIVE cells.
4. **Heading from tags is allowed** only with tags at least 9 in apart; otherwise the heading standard deviation
   passed to the estimator is huge, so its per-axis gain leaves heading alone. A turret zero error shows up as a
   heading error, which cancels in the aim because the camera and the shooter share the turret (section 8.9).
5. **The four wall sensors give 1-axis fixes** along the wall's normal (BUILD, `RangeLayer`): median of 3 to 5, only
   near a wall and within 10 deg of square, gated at +/-30 mm (user decision; no escape by default). The real
   perimeter is clear polycarbonate with aluminum rails, so long and short readings both have named reasons. The
   useful range is short: about 180 mm from the lens for the front and sides [VERIFY bench W1].
6. **Contact re-anchors** (GARDEN corner, LOADING ZONE wall, FLOWER dock stop, start pose) are strong 1-axis or
   2-axis updates in the same `RangeLayer`, confirmed by the drive stalling against the contact.
7. **Hub IMU** is a heading cross-check (StarterBot rule: switch if Pinpoint and IMU disagree by more than 5 deg plus
   3% of the turn).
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

Tags follow `KINETIC-PLAN.md` 0.1.

| Capability | Tag | Kinetic piece | Queen Bee side |
|---|---|---|---|
| Fusion of odometry and tag poses | **INTEGRATE** (pinned 7128e3c; ships 1.9.0; `ROADMAP.md` item 11) | `KineticPoseEstimator`: `addOdometry`, `addVision` with per-axis std devs, `mode(SHADOW or APPLY)`, `correctionX/Y/Heading`, `maxJumpIn(in, recoverFrames)`, `fieldBounds` | `localization/QbLocalizer` drives it; SHADOW, then APPLY after the gate of 12.3 |
| Turret-aware camera pose and tag solve | BUILD (Kinetic's camera-pose helper is held; request G5) | Requested | `CameraChain`, `TagSolver`: their solved robot pose is what goes into `addVision` |
| HIVE tag map per tilt state | BUILD (game-specific) | Never Kinetic | `game/TagMap`, `game/HiveModel` |
| Wall-sensor and contact corrections | BUILD (Kinetic plans no range-sensor fusion; request G10 and L-R2) | Not planned. `ROADMAP.md` notes walls could go through `addVision`; that path is a sim experiment (12.4), not the design, because the estimator's OUT_OF_ORDER, RATE_LIMIT, and JUMP gates are tuned for camera frames | `RangeLayer` (`WallUpdate`, `ContactAnchors`) applies gated 1-axis corrections to `T` |
| Pose uncertainty for the shot solver and trust | BUILD (the estimator has no covariance readback; request L-R1) | Not planned | `PoseUncertainty`: a small per-axis variance model (7.2) |
| Fused pose shown as the fused trace | INTEGRATE (the estimator's own `send()` publishes the `Fused` group; `kinetic/gaps/FusedPoseTopic` is dropped) | `KineticPoseEstimator.send()` | Step 15, practice only |
| Wall-sensor rays on the Field widget | BUILD (request G10), drawn with `Kinetic.field` | Requested | `kinetic/gaps/WallRayDrawing` at 5 Hz |
| Vision page | INTEGRATE (publish) | `Kinetic.vision("Limelight")` filled by hand | Turret-aware robot pose and solve uncertainty |
| Odometry trace | INTEGRATE | `Kinetic.odometry(name)`, `Kinetic.pose(...)` | Raw odometry trace `Field/OdomRaw` |
| Inputs published per IO | INTEGRATE (pinned; ships 1.10.0) | `Kinetic.inputs`, `@KineticInput` | `OdometryInputs`, `ImuInputs`, `WallSensorInputs`, `LimelightInputs` in rotating slices |
| Tunables | INTEGRATE | `@KineticTunable`, `Kinetic.tunables` | `QbTuning.Loc` (section 17); changes logged by `TuningShadow` |
| Pod offsets and drive tuning | INTEGRATE | Drive Tuning page with a Pedro 3 follower | CAD seeds the offsets; the tuner wins |
| Robot 3D points for the lens and wall sensors | INTEGRATE (pinned `KineticRobot.poi`); app 3D pages WAIT 1.9.0 (item/r3d) | `robot3d.json` | POIs bound to `Turret/AngleDeg` and `Lift/HeightMm` |
| Pit sensor watch (Pinpoint, IMU, wall sensors) | INTEGRATE (pinned item/dg `TesterWatch`) | Device Tester sensor watch | Robot Check steps point at it |
| Pre-match self-check flags | WAIT 1.9.0 (item/dg) | Planned | Thin adapter publishes `Check/Loc*` pass flags |
| Test Day checklists | INTEGRATE | Test Day Markdown | Localization steps in `docs/ROBOT-CHECK.md` |
| Uncertainty ellipse drawn with a pose | BUILD (`Loc/Sigma*` number topics); generic request L-R1 proposed (section 20.4) | Requested | `Loc/Sigma*` number topics |
| Input log, replay, drift report | BUILD (replay is Queen Bee's); viewing is INTEGRATE | Kinetic opens WPILOG | `InputLog`, `ReplayHarness`, `LocReport` |

## 3. Frames, numbers, and time

### 3.1 The field frame

Localization works in the **team field frame in meters**: origin at the inside corner of the red ALLIANCE wall and
the audience wall, on the tile top; +x toward the blue wall; +y away from the audience; +z up; heading 0 = +x,
counter-clockwise positive (`notes-rules.md` section 0). This has the same axes as the Pedro frame, in meters
[VERIFY with `FieldFrames`' known-answer tests]. Blue-side elements are the half-turn image
`(L - x, L - y, h + pi)`.

### 3.2 Field numbers localization uses (measured dimensions only)

| Item | Value | Source |
|---|---|---|
| Field size `L` (glass face to glass face) | 3.59024 m (141.348 in) | Official field measurements; `notes-rules.md` 4.1 |
| Contact plane (aluminum rail inner face) | 2.261 mm inside the glass face on every wall | Official field measurements (rail 1792.859 mm vs glass 1795.120 mm from the center) |
| Clear panel ("side glass", polycarbonate) | z 2.3 to 278.5 mm | Official field measurements |
| Top rail (opaque aluminum) | z 266.0 to 295.8 mm | Official field measurements |
| Wall top | **295.757 mm** (11.644 in) | Official field measurements. **Conflict:** `notes-rules.md` says 11.437 in (290.5 mm) and the sensor-cone study used 312 mm. [VERIFY on a real perimeter; this number sets the wall sensors' clean range, section 9.1] |
| AprilTags | Only on the 4 HIVE CELL bottoms: 36h11, 82.55 mm (3.25 in), 4 per CELL, IDs 30 to 45; no perimeter tags | TU13 section 9.9; official field measurements |
| HIVE pivot | Axis parallel to x at y 1.79512 m (70.674 in), z 1.11632 m (43.95 in); red HIVE axis x 1.47127 m, blue x 2.11897 m | `notes-rules.md` 4.2 |
| UP CELL tag row | z 1.26469 m (49.791 in), 0.33284 m (13.104 in) out from the pivot plane | Team measurements (`TagMap`); the official plate centers agree once the tag's 6.1 mm offset up the plate slope is added |
| DOWN CELL tag row | z 0.90226 m (35.522 in), 0.29492 m (11.611 in) out | Same |
| Tag centers along the plate | -165.1, -69.85, +69.85, +165.1 mm in ID order (toward +x on audience CELLs, -x on rear CELLs) | `TagMap` |
| Tag plate tilt | Plate 30 deg from horizontal; the tag faces down at 60 deg below horizontal. UP-CELL tags face away from the pivot plane (toward the side the robot shoots from); DOWN-CELL tags face toward it | Official field measurements (plate normal (0, +/-0.5, -0.866)) |
| FLOWER axes (team inches) | red wall (2.634, 47.281), rear (47.281, 138.714), blue wall (138.714, 94.067), audience (94.067, 2.634) | `notes-rules.md` 4.3 |
| FLOWER footprint at the wall | base plate 4.871 in deep x 5.95 in along the wall; wall bracket 6.67 in long | `notes-rules.md` 4.3 |
| GARDENs | red: x 0.574 to 23.264 in along the audience wall; blue: the half-turn image on the rear wall | `notes-rules.md` 4.1 |

`emit.py` writes these into `generated/QbConfig.Field` and `game/FieldGeometry` from the committed JSON. No field CAD
file is read by any committed tool.

### 3.3 The robot frame and the sensor mounts

Robot frame: origin at the footprint center on the floor, +x forward (the intake end), +y left, +z up. The robot is
a 452 mm square (shield faces at +/-226 mm). The wheel-pattern center is 47.5 mm behind the origin (turns in place
move the origin on a 47.5 mm circle).

| Device | Mount (robot frame, mm) | Status |
|---|---|---|
| Pinpoint pods (goBILDA 4-bar) | X pod offset -84, Y pod offset -195 (goBILDA convention, tracking point = robot origin) | CHANGING (R19 b moves both pods to a rigid member); the Drive Tuning spin test wins [MEASURE] |
| Pinpoint computer | (-167, -80), flat on the belly | LAYOUT |
| Hub IMU | Control Hub vertical on the left, USB up, logo facing -y | LAYOUT [VERIFY on the hub]; chip [VERIFY] |
| Turret axis | (-100, 0), vertical | LAYOUT |
| Limelight lens at turret 0, lift 0 | CAD (-99.9, +95.0, 424.9); the code constant uses the user's 100 mm lateral until the mount calibration (8.9) measures it | LAYOUT; 95.0 (CAD lens) vs 100 (user) is shown as a conflict (`ARCHITECTURE.md` 24 item 7, README A7) [MEASURE] |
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
  monotonic clock and store the stamp **in the Inputs** (`sampleNs`), so replay sees the same numbers. Logic never
  reads a clock.
- **Pinpoint:** `OdometryInputs.sampleNs` = the stamp right after the Pinpoint read. The Pinpoint updates at about
  1500 Hz inside, so its pose is under 1 ms old at the read [VERIFY].
- **Turret and lift:** `MechanismHistory` uses the bulk-read stamp of the hub that carries the encoder (turret on the
  Control Hub, lift on the Expansion Hub).
- **Wall sensors:** sample time = read stamp minus the sensor's latency `WALL_LATENCY_MS` (about 30 ms [est]; the
  ranging budget of these lasers is about 33 ms [VERIFY]; FieldLab measures it, section 13.4). The front REV 2m is
  read non-blocking (`ARCHITECTURE.md` 5.5): its range is read only when the result-ready status says a new
  measurement is ready, so a front sample is stamped at that read and counts as fresh only then (about every 33 ms,
  never every loop); FL-01 measures what one status poll and one range read cost.
- **Limelight:** capture time = read stamp minus (staleness + capture latency + targeting latency) as reported by the
  SDK [VERIFY the Limelight 3A FTC API getter names and whether staleness is counted from receipt], plus a constant
  `LL_TIME_TRIM_MS` measured in FieldLab (section 13.4).

Example: a capture age of about 40 ms [est] at 1.2 m/s is 48 mm of robot motion, and with the turret turning at
120 deg/s it is 4.8 deg of camera yaw, about 170 mm sideways at 2 m. That is why every camera frame is matched to the
odometry and the turret **at its capture time**.

## 4. Where localization runs in the loop

Localization is step 5 of `ARCHITECTURE.md` 5.1 ("Fusion: PoseState and PoseViews"). Its inputs were read in step 3
and logged in step 4.

```mermaid
flowchart TD
  IN["Step 3 inputs (logged): OdometryInputs, ImuInputs, TurretInputs, LiftInputs, WallSensorInputs, LimelightInputs"] --> H1
  H1["5a Push OdomHistory and MechanismHistory"] --> H2["5b Odometry health: status, rate, reset jump, bump"]
  H2 --> P["5c PoseUncertainty.predict from the odometry delta"]
  P --> HC["5d HeadingCheck (only on a fresh IMU sample)"]
  HC --> RL["5e RangeLayer: ContactAnchors (at most 1), then WallUpdate FRONT, LEFT, REAR, RIGHT (at most 4); moves T"]
  RL --> EO["5f est.addOdometry(T applied to the odometry, in inches, sample time)"]
  EO --> TU["5g TagUpdate: newest frame, Queen Bee gates, then est.addVision (at most 1)"]
  TU --> FO["5h APPLY only: fold est.correction into T"]
  FO --> PS["5i PoseState: best pose = est.x, y, heading; velocity, acceleration, uncertainty, ages, trust"]
  PS --> PV["5j PoseViews: Pedro slew, driver heading, planner marks"]
  PV --> DM["5k DriftMeter and event records for the log"]
```

Rules:
- **Fixed order** (anchors, walls, odometry into the estimator, tags) and fixed face order, so replay is bit for bit.
  The estimator is deterministic: it has no clock of its own, and every time stamp it sees comes from the logged
  Inputs.
- **One clock, no rewinding.** The estimator keeps its own 1.5 s odometry ring (`bufferSeconds(1.5)`) and compares
  each tag pose with the fused pose at the frame's capture time. Wall and contact updates use `OdomHistory` the same
  way (7.3). No history replay is needed.
- **One change to `T` per loop.** In APPLY the estimator finds its applied correction as a jump in the next odometry
  pose, matched within 20%. So `RangeLayer` skips the loop right after a folded estimator correction (walls use a
  median, so a skipped loop costs nothing), and the jump it sees is only the estimator's own.
- **HIVE state from the last loop.** `TagUpdate` uses `HiveModel`'s state from the previous loop (step 6 runs after
  step 5). `HiveModel` changes state only after its own confirmation, so a one-loop lag is safe and deterministic.
- **Nothing here touches hardware.** The estimator is a pure library object (no hub calls); its `send()` runs only in
  step 15 with competition mode off.

## 5. Inputs

All Inputs classes are plain fields, reused every loop, logged with explicit `write` and `read` methods, and
published with `Kinetic.inputs` in rotating slices (`ARCHITECTURE.md` 6.1) [VERIFY against INTEGRATION.md].

| Inputs class | Fields | Transactions per loop |
|---|---|---|
| `OdometryInputs` | `connected`, `status` (READY, CALIBRATING, NOT_READY, FAULT codes [VERIFY driver enum]), `deviceHz`, `xMm`, `yMm`, `headingRad` (Pinpoint frame), `vxMmPerS`, `vyMmPerS`, `omegaRadPerS`, `sampleNs` | 1 (position and velocity in one read [VERIFY Pinpoint V2 bulk window]) |
| `ImuInputs` | `connected`, `fresh` (read this loop), `yawRad`, `pitchRad`, `rollRad`, `sampleNs` | about 0.04 (every 25th loop; every 5th in IMU-heading mode, section 6.4) |
| `TurretInputs`, `LiftInputs` | raw counts, counts per second, `connected`, `sampleNs`; zero state comes from `TurretZero` and `LiftMachine` | 0 (in the bulk reads) |
| `WallSensorInputs` | per face: `connected`, `fresh`, `raw` (volts for the analog lasers, mm for the REV 2m), `sampleNs` | 0 for the three analog lasers (bulk read); the front REV 2m is paced (`ARCHITECTURE.md` 5.5) |
| `LimelightInputs` | `connected`, `valid`, `frameKey` (changes with each new result), `pipeline`, `stalenessMs`, `captureLatencyMs`, `targetingLatencyMs`, `readNs`, `tagCount` (at most 16), per tag `id`, `txDeg`, `tyDeg`, `taPct`, and 4 corners if the API gives them [VERIFY]; the Limelight's own `botpose` for logging only | 0 (USB; the SDK poller thread fills the result; step 3 copies primitives into preallocated arrays) [VERIFY that the SDK getters do not allocate on the loop thread] |

## 6. The odometry backbone

### 6.1 Lifecycle

```mermaid
stateDiagram-v2
  [*] --> Waiting: OpMode INIT
  Waiting --> Calibrating: INIT confirm (the same 1 s hold that confirms the turret zero); robot still
  Calibrating --> Seeded: Pinpoint reset done and READY; start pose from AutoSelector seeds the offset
  Seeded --> Seeded: INIT tag check may refine the seed (8.10)
  Seeded --> Running: START
  Running --> Running: predict and updates every loop
  Running --> Handoff: AUTO ends (pose, offset, covariance saved, 30 s expiry)
  Handoff --> Running: TeleOp INIT finds a fresh hand-off and a continuous Pinpoint pose
  Handoff --> Lost: no fresh hand-off, or the Pinpoint was reset
  Lost --> Running: first lock (3 agreeing tag frames) or a contact anchor
```

- **Reset once, never write.** The Pinpoint is reset (`resetPosAndIMU`, which also calibrates its gyro) at the INIT
  confirm, when the robot has been placed and is still, not at the INIT press, when someone may still be carrying it
  [VERIFY the reset time, about 0.25 s, and that it needs stillness]. Nothing writes the Pinpoint pose after that.
  The start pose lives in the offset `T`. (Change from "set once at PLAY", section 20.3 item 3: no device write at
  the moment the match starts, and the AUTO to TeleOp hand-off needs no write.)
- **AUTO arms only when** the Pinpoint is READY, its rate is inside the band, and the seed exists
  (`AutoSelector` refuses otherwise, `ARCHITECTURE.md` 11.1).
- **TeleOp INIT:** if `Handoff` is fresh (under 30 s) and the Pinpoint pose read now is within 25 mm and 1 deg of the
  last AUTO odometry pose, TeleOp keeps the offset and covariance, inflated by (10 mm)^2 and (0.3 deg)^2. If the
  hand-off is fresh but the Pinpoint was reset (app restart), TeleOp re-seeds from the hand-off's fused pose with
  (25 mm, 1 deg). With no hand-off the pose is LOST until a first lock (8.10) or a contact anchor (10).

### 6.2 Each loop

1. `OdomHistory.push(sampleNs, x, y, heading)` and `MechanismHistory.push(...)`.
2. Health:
   - `status != READY` for one loop: skip the predict, hold the pose, grow the uncertainty by the last speed times the
     gap, and count `ODOM_NOT_READY`. For more than 0.5 s: `PINPOINT_LOST` (`ARCHITECTURE.md` 7.1, one rule there):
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
   - `deviceHz` outside 900 to 2000 Hz [S16 in `notes-practice-autos.md`]: alert `PINPOINT_RATE`, process noise x4.
   - **Reset jump** (`ODOM_RESET`): the odometry pose moves more than `1.5 x 1.7 m/s x dt + 50 mm` in one loop, or
     falls to exactly (0, 0, 0) from elsewhere (a Pinpoint brownout). The offset absorbs the jump so the fused pose
     stays where it was; covariance += diag((50 mm)^2, (50 mm)^2, (3 deg)^2); alert. The robot never acts on a
     reset odometry pose (the same rule as the turret and Expansion Hub encoders).
   - **Bump** (`BUMP`): the Pinpoint velocity changes faster than 8 m/s^2 [est] (2.5 times the 0.328 g cap) or the
     turn rate faster than 30 rad/s^2 [est] between loops: covariance += diag((10 mm)^2, (10 mm)^2, (0.5 deg)^2).
     A hit can make a dead-wheel pod skip; drive-wheel slip does not matter (the pods are unpowered).
3. Predict (section 7.2) from the odometry delta since the last loop.

### 6.3 Velocity and acceleration

- Field velocity: `v_f = Rz(dTheta) * v_odo`, `omega_f = omega_odo`, from the Pinpoint's own velocity (the same read).
  Offset corrections are **never** velocity: a correction moves the pose but not `v_f`.
- Light low-pass on velocity, time constant `VEL_TAU_S` = 0.03 s [est, TUNE]; acceleration
  `a = d(v_f)/dt` low-passed with 0.1 s (`ARCHITECTURE.md` 8.2), clipped at 4 m/s^2 [est].
- Velocity is the odometry's; it is good to about 1% [est]. FieldLab measures the noise (section 13.4).

### 6.4 IMU heading cross-check (`HeadingCheck`)

The StarterBot rule, ported:
- Each fresh IMU sample (every 25th loop, about 2 Hz), compare the heading change over the last 2 s from the
  Pinpoint and from the IMU. If they differ by more than `5 deg + 3% x |IMU turn|` on two checks in a row, switch the
  heading source to the IMU for the rest of the OpMode (no switching back, so it cannot flap).
- In IMU mode: the IMU slot runs every 5th loop (about 10 Hz; about 0.16 more transactions per loop) and every fresh
  IMU sample is a heading-only update `z = yaw_imu + c_imu` with sigma 0.5 deg [est], where `c_imu` is the IMU-to-field
  offset saved at the last agreeing check. Heading process noise x4. Alert `HEADING_SOURCE_IMU`. The driver's
  field-centric heading switches to the IMU too.
- Position still comes from the Pinpoint (it integrates with its own heading), so IMU mode is a degraded mode: the
  fire gate needs a fresh tag fix, which it needs anyway.
- With no IMU: no cross-check (WARNING at INIT).
- The IMU's pitch and roll are logged for the tip-over check (`ARCHITECTURE.md` sensors F23); localization does not
  use them (they are too slow for camera pitch; section 8.5 handles pitch in the solve).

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
  readback (request L-R1), and the shot solver, the trust states, and the wall and contact gates need one.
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
covariance:                        P <- F P F^T + Q   (+ Q_bump on a bump)
```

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
plus floors plus the timing term. In XY mode `sh` is 10 rad, so the estimator's heading gain is near zero
(`g = 1 / (1 + sqrt(r / q))`, about 0.002) [VERIFY on the pinned build that 10 rad is not HIGH_STDDEV]. When the
estimator accepts, `P` gets an uncertainty-only diagonal update with the same `R` (it never moves the pose).

| Measurement | `z` | `H` | `R` | Applied by |
|---|---|---|---|---|
| Tag, FULL mode (8.5) | solved (x, y, theta) at capture | (estimator) | solve covariance + floors + timing term | `KineticPoseEstimator` |
| Tag, XY mode | solved (x, y) at capture | (estimator) | solve covariance + heading lever term + floors + timing term; heading 10 rad | `KineticPoseEstimator` |
| Wall | median innovation along the wall normal (9.5) | one row, section 9.4 | sensor + model + wall-plane terms | `RangeLayer` |
| Contact anchor | the fixed axis (and heading at the GARDEN corner) | one or two rows (10.3) | (3 mm)^2, heading (1 deg)^2 | `RangeLayer` |
| IMU heading (IMU mode only) | IMU yaw + `c_imu` | `[0, 0, 1]` | (0.5 deg)^2 | `RangeLayer` |

### 7.4 Gates (in this order)

1. **Source gates** (sections 8.6, 9.3, 10.2): each with a named `RejectReason`.
2. **Tags then go to the estimator,** whose gates run next: STALE (`maxAgeMs` 100), TOO_OLD_FOR_BUFFER,
   OUT_OF_ORDER, SPINNING (`maxSpinDegPerSec` 90), MOVING (`maxSpeedInPerSec` 47), LOW_AREA, TAG_NOT_ALLOWED (ids 30
   to 45), HIGH_STDDEV, OUT_OF_FIELD (`fieldBounds` 72, 72, 2 in), RATE_LIMIT, and JUMP (`maxJumpIn(12, 3)`: 0.30 m,
   with 3 recovery frames, so a real error can be fixed) [TUNE]. Its decision code is logged with Queen Bee's.
   Queen Bee's own consistency check for tags (`d2` against `P`) is logged for `DriftMeter`, not used to reject,
   because it would block the estimator's recovery frames.
3. **Walls and contacts:** absolute jump gate 30 mm (`OUTSIDE_GATE`, the user's decision), then the consistency gate
   (`INCONSISTENT`): `d2 = nu^T S^-1 nu` over the chi-square limit at 99.7%: 9.0 (1 value), 11.8 (2 values).
   There is no wall escape by default (9.6).

### 7.5 Floors, caps, and trust

- **Floors** on the diagonal of `P`: (1 mm)^2 and (0.05 deg)^2, so the gates never become so tight that they refuse
  everything.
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
along the normal: `226 mm + 2.261 mm` from the glass face (the shield touches the rail) [VERIFY which part touches
first: shields at +/-226 mm or a bumper]. `est.reset(...)` is called with the seed pose in the same step.

## 8. Limelight AprilTag updates (`TagUpdate`, `CameraChain`, `TagSolver`)

### 8.1 The tags ride the HIVE

The only AprilTags on the field are the 16 on the four HIVE CELL bottoms, and they move when a HIVE tips. A fixed
field map (the Limelight's MegaTag map) is wrong after the first TIP. So `game/TagMap` gives each tag's 3D center for
each tilt state of its HIVE, and `TagUpdate` uses the state `HiveModel` believes:

```
UP CELL, audience side (red HIVE, start state):   tag i center = (1.47127 + s_i, 1.79512 - 0.33284, 1.26469) m
DOWN CELL, rear side (red HIVE, start state):     tag i center = (1.47127 - s_i, 1.79512 + 0.29492, 0.90226) m
s_i = (-0.1651, -0.06985, +0.06985, +0.1651) m in ID order; blue tags are the half-turn image; a TIP swaps UP and DOWN.
```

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
| Height to UP-CELL tags | 840 mm at lift 0, 690 mm at lift 150 |
| Closest horizontal distance with UP-CELL tags in view | about 0.42 m (lift 0), 0.35 m (lift 150) |
| Tag size in the image | about 54 px at 1 m, 27 px at 2 m, 18 px at 3 m (before foreshortening, about x 0.7 to 0.85 at typical angles) [est] |
| `TOO_FAR` limit | 3.0 m slant range or under 15 px across [est, TUNE from FieldLab's detection range] |

The vertical view never limits use beyond about 0.45 m; range and tag size do.

### 8.3 Capture time

```
t_cap = readNs - (stalenessMs + captureLatencyMs + targetingLatencyMs) * 1e6 + LL_TIME_TRIM_MS * 1e6
```

- `t_cap` older than the history (1.5 s) or `readNs - t_cap` over `LL_MAX_AGE_MS` = 100 ms [est]: `STALE`.
- `frameKey` equal to the last processed one: `DUPLICATE` (each frame is fused once, 9143-A rule).
- Only the newest frame is available each loop; frames the loop missed are lost, which is fine (counted).

### 8.4 The camera chain (`CameraChain`)

```
At capture time:  robot pose (x, y, theta) = T o odo(t_cap),  turret angle psi = turret(t_cap),  lift height h = lift(t_cap)

Lens in the robot frame:   l(psi, h) = a + Rz(psi) l0 + (0, 0, z0 + h)
   a  = turret axis (-0.100, 0.000) m
   l0 = lens offset from the axis at psi = 0: (+0.0001, +0.1000) m        [code 100 mm; CAD 95.0 mm: conflict, MEASURE]
   z0 = 0.4249 m
Lens in the field:         C = (x, y, 0) + Rz(theta) l(psi, h)
Camera axes in the field:  R_fc = Rz(theta + pi + psi + dpsi_mount) * Ry(-(phi0 + dphi)) * Rx(rho)
   phi0 = 36 deg pitch up [MEASURE], dpsi_mount = mount yaw trim (calibrated), dphi = pitch error solved per frame (8.5),
   rho = image roll: 0 if the Limelight UI turns the image upright, else +/-90 deg [VERIFY in the Limelight UI and with
   the Robot Check tilt step]
Predicted image angles of tag P (Limelight convention: tx positive right, ty positive up [VERIFY]):
   v = R_fc^T (P - C);   tx_hat = atan2(-v_y, v_x);   ty_hat = atan2(v_z, v_x)
```

- **Camera pose unknown** (`CAMERA_POSE_UNKNOWN`): turret zero INVALID, lift zero UNKNOWN, or `EH_LOST` (the lift
  encoder is on the Expansion Hub). No tag fix is used then. (Camera-relative aim still works, `ARCHITECTURE.md` 9.1.)
- **Turret backlash:** the Through Bore reads the turret through the gear train [VERIFY where it sits], so the camera
  yaw can be off by up to the backlash right after the turret reverses. `TURRET_MOVING_TOO_FAST` (8.6) skips frames
  within 0.1 s of a reversal, and `R` carries a backlash term `(TURRET_BACKLASH_DEG / 2)^2` (0.4 deg [est, MEASURE]).
- The skeleton's `LimelightGeometry` becomes `CameraChain`; its pitch-corrected bearing math is replaced by the full
  rotation above.

### 8.5 The tag solve (`TagSolver`)

A small least-squares fit of the robot pose to the tags' image angles. It uses all tags in the frame together (up to
8; if more, the 8 largest) and the HIVE state `HiveModel` believes.

```
unknowns:   q = (x, y, theta, dphi)       start from the predicted pose at t_cap and dphi = 0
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

### 8.6 Tag gates

Every rejected frame is logged with one `RejectReason` (the first that fails, in this order) and counted.

| Reason | Rule [est, TUNE] |
|---|---|
| `LL_DISCONNECTED` | `connected` false (alert after 0.5 s) |
| `WRONG_PIPELINE` | pipeline index not the AprilTag pipeline (a switch takes a frame or two) |
| `NO_TAGS` | no tags, or `valid` false |
| `DUPLICATE` | same `frameKey` as the last processed frame |
| `STALE` | capture age over 100 ms, or older than the history |
| `CAMERA_POSE_UNKNOWN` | turret zero INVALID, lift zero UNKNOWN, or `EH_LOST` (8.4) |
| `UNKNOWN_TAG` | an ID outside 30 to 45 (that tag is dropped; the frame goes on if others remain) |
| `HIVE_STATE_UNKNOWN` | `HiveModel` has no confident state for that tag's HIVE (that HIVE's tags are dropped) |
| `TAG_ON_MOVING_CELL` | that HIVE is mid-tip (swing about 0.6 s plus settle about 1.5 s [VERIFY]) or its tags fit neither tilt state (8.7) |
| `TURNING_TOO_FAST` | camera yaw rate in the field `|omega + psi_dot|` over 90 deg/s (blur and timing) |
| `TURRET_MOVING_TOO_FAST` | turret rate over 120 deg/s, or a turret reversal in the last 0.1 s (backlash) |
| `MOVING_TOO_FAST` | robot speed over 1.2 m/s |
| `TOO_FAR` | every tag beyond 3.0 m slant or under 15 px |
| `RESIDUAL_TOO_BIG` | solve residual over 0.5 deg rms (a bad detection or the wrong tilt state) |
| `OUT_OF_BOUNDS` | the solved footprint is more than 50 mm outside the field, or the robot center is inside the HIVE frame footprint |
| `EST_<reason>` | refused by the estimator's own gates (7.4); the estimator's reason name is kept |

Accepted frames are logged with their mode (FULL or XY), tag count, IDs, range, residual, innovation, and `d2`.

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
(`ARCHITECTURE.md` 8.1 mentions MegaTag2 as an option; this spec does not use it, section 20.3 item 7.)

### 8.9 Calibration and the turret zero check

- **Mount calibration (`MountCalibrator`, desktop and robot, pure Java):** robot placed against walls at 3 marked
  poses facing the HIVE (contact gives the pose), turret at 5 angles each, lift at 0 and 150 mm. A least-squares fit
  of 6 mount values (lens offset x, y, z from the turret axis, yaw trim, pitch, roll) over every tag angle. Run once
  after CAD approval and after any shooter rebuild; values go to `data/measured.json`. On blocks or on the floor with
  the user present (the turret and lift move).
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

The perimeter is a clear polycarbonate panel (z 2.3 to 278.5 mm) with an aluminum top rail (z 266.0 to 295.8 mm)
whose inner face is 2.26 mm proud of the panel (3.2). The front and side lenses sit at z 256 mm and the rear at
153.5 mm, with a 25 deg cone (+/-12.5 deg).

| Distance from a front or side lens (z 256) | What is in the cone |
|---|---|
| under about 45 mm | clear panel only (its specular reflection; a clear panel can be read through when off square) |
| about 45 to 179 mm | clear panel plus the opaque top rail (a good return at the wall plane) |
| over about 179 mm | the top of the cone passes over the wall top (295.8 mm): returns from beyond the wall mix in |

So the **clean range** for the front, left, and right sensors is about **179 mm** with the official wall top, not
the 253 mm in the sensor-cone study (which used a 312 mm wall top) [VERIFY on a real perimeter in bench test W1].
The rear sensor (z 153.5) is limited by balls on the floor: a NECTAR top enters its cone at about 280 mm (study
number, kept); the wall top would allow about 640 mm. Starting values: `R_CLEAN` = 180 mm (front, left, right),
280 mm (rear) [VERIFY W1, TUNE]. If W1 shows that the readings stay good farther out, `R_CLEAN` rises; if the
sensors are tilted after W1 (about 6 deg down), the beam model gains a pitch term (`WALL_PITCH_RAD`, 0 now).

**What this means for the robot:** the wall sensors fix the pose only when a face is within about 160 mm of a wall
(lens 16 to 21 mm inside the face). That is exactly where precision matters: the start, the GARDEN corner, the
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
| `OUT_OF_RANGE` | reading outside the sensor's valid band |
| `NOT_SQUARE` | the beam is more than `WALL_SQUARE_DEG` = 10 deg from the wall normal. 10, not 15: inside the +/-12.5 deg cone the perpendicular foot of the wall stays in view, so the reading is the perpendicular distance; past it, the reading becomes a slant distance of unknown shape |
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

## 10. Contact anchors (`ContactAnchors`)

### 10.1 Stations

| Station | Contact | Axes fixed | Heading |
|---|---|---|---|
| START (seed, not an update) | one face on the start wall (`G304`) | the wall normal | from the start spot, sigma 1.5 deg |
| GARDEN_CORNER | one face on each wall at the GARDEN corner | x and y | only if already within 2 deg and the turn rate stayed under 2 deg/s for the whole stall (skeleton rule) |
| LOADING_ZONE | a face on the alliance wall inside the zone | the wall normal | never (a corner can stall several degrees off square) |
| FLOWER_DOCK | the frame docking stop on the FLOWER, nose in | along the FLOWER's wall normal; both axes if the stop centers on the FLOWER [VERIFY with the shovel CAD] | never |

### 10.2 Detection (skeleton values, kept)

All held for `ANCHOR_STALL_S` = 0.3 s: chassis speed under 0.05 m/s; the drive command pushes into every contact face
by at least 0.08 power; the pose within 100 mm of the station on each fixed axis and within 10 deg in heading. One
anchor per contact (it re-arms when the robot leaves). For FLOWER_DOCK also: `ShovelMachine` is in DOCK and the front
sensor reads the measured dock signature `DOCK_RANGE_MM` +/-10 mm [MEASURE]. Reasons: `NOT_STALLED`,
`NOT_AT_STATION`, `HEADING_OFF`, `ALREADY_FIRED`, `ANCHORS_DISABLED`.

### 10.3 Update

The robot center's distance from the contact plane uses the actual heading (a turned robot touches with a corner):
`c = h_n cos(t) + h_a |sin(t)|`, where `h_n` and `h_a` are the half-extents normal to and along the wall (226 mm each)
and `t` is the angle off square. For a wall contact plane at `w_c` (glass face minus 2.261 mm) with outward normal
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
| `camYawResidRad` | FULL-mode heading residual, low-passed (5 s): the turret zero check and an aim-trim hint for the shot solver |
| `correctionTotal` (x, y, heading) | sum of all corrections since START (for jump detection by consumers) |
| `relocalizedThisLoop` | an escape, a first lock, or an `ODOM_RESET` happened this loop |

Helper: `sigmaAlongCross(bearingRad, out)` gives the position sigma along and across a bearing (for the shot solver).

### 11.2 The shot solver

- Uses the best pose, **unslewed**, with velocity and acceleration, and predicts the release pose itself
  (`ARCHITECTURE.md` 9.1): `p_rel = p + v t_lead + a t_lead^2 / 2`, `theta_rel = theta + omega t_lead`, where `t_lead`
  runs from `PoseState.sampleNs` to the predicted release.
- **Recent fix** (the user's rule "fire only with a recent Limelight fix"): `fixAgeS <= FIX_RECENT_S` = 0.5 s
  [est, TUNE], else `NO_RECENT_FIX`. A frame that was seen but rejected does not count.
- **Pose uncertainty** (new fire reason `POSE_UNCERTAIN`, section 20.3 item 9): with `r` the range to the aim point
  and `(s_along, s_cross)` from `sigmaAlongCross`, refuse if
  `sqrt(s_cross^2 + (r sigma_theta)^2) > 35 mm` or `s_along > 40 mm` [est], or if `relocalizedThisLoop` was true in the
  last 0.3 s. Where those numbers come from: the CELL opening is 508 mm wide, so a NECTAR (91 mm) has about +/-208 mm
  of sideways room; the vertical window is about +/-107 mm and a range error raises the ball by about 0.7 times
  itself at a 35 deg descent; the pose may use about a third of each margin at 2 sigma [est]. The shot spec may
  replace this guard with its own propagated miss.
- **Accuracy expected while aiming:** the camera looks at the target's tags while aiming, so fixes arrive every frame
  and the position sigma stays near the one-frame values in 8.5 (about 18 mm at 2 m). The guard mostly bites after a
  long stretch with no tags in view.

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
| Pedro pose | `KineticAdapters.pedro(follower)` at about 10 Hz (`Field/Robot`, frame `pedro`) | INTEGRATE |
| Best pose | the estimator's own `send()` (`Fused` group: pose, decision, correction, counts, mode, std devs) | INTEGRATE |
| Raw odometry | `Field/OdomRaw`: the odometry through the **start** offset only, so the gap to the fused pose shows the drift | INTEGRATE (`Kinetic.pose`) |
| Vision page | `Kinetic.vision("Limelight")`: `valid`, `tagCount`, per tag `tag(id, range, bearing, yaw)`, `latencyMs`, `captureAgeMs`, `status` (accepted or the reject reason), `robotPose` (Queen Bee's solve), `stdDevs` (from the solve), `pipeline` | INTEGRATE |
| Wall rays | `kinetic/gaps/WallRayDrawing`: 4 rays at 5 Hz, green accepted, gray gated out, red rejected by reading (`KINETIC-GAP G10: BUILD workaround`) | BUILD (request G10) |
| Numbers | group `Loc`: `SigmaXMm`, `SigmaYMm`, `SigmaHDeg`, `Trust`, `FixAgeMs`, `HeadingSource`, `LastReject`, `Counts/<reason>`, `NisTag`, `NisWall`, `DriftMmPerM`, `DriftDegPerTurn`, `CamYawResidDeg`, `Wall/<face>Mm`, `Wall/<face>InnovMm`, `RangeOffset` | INTEGRATE (topics) |
| Inputs | `Kinetic.inputs` on the four localization Inputs classes, one group per loop in rotation | INTEGRATE (pinned; ships 1.10.0) |
| 3D points | POIs for the lens (bound to `Turret/AngleDeg` and `Lift/HeightMm`) and the four wall lenses in `robot3d.json` | INTEGRATE (pinned `KineticRobot.poi`); app pages WAIT 1.9.0 |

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
4. Beta test LOC-B1 (19) in APPLY on a field at 0.5 m/s, user present: the correction trace returns toward zero after
   each fold, and no `EST_STARVED`.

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
  bytes each, at most 6 per loop, usually 1 or 2.
- Size: about 150 to 250 bytes per loop for localization [est], inside the about 600 bytes per loop in
  `ARCHITECTURE.md` 15.

### 13.2 `DriftMeter` (live, every loop)

| Metric | Definition | Use |
|---|---|---|
| Distance and turn | sum of `ds` and `|dth|` since START | the denominators |
| Odometry drift rate | `|correctionTotal_xy|` per meter driven (mm/m) and `|correctionTotal_h|` per full turn (deg/turn); also as a rolling 20 s value | "how good are the pods?"; tunes `k_al`, `k_cr`, `k_turn` |
| Innovation stats per source | mean, rms, and max of `nu` per source and face; mean shows a bias (a wall offset, a mount error) | calibration checks |
| NIS per source | mean of `d2 / dof` over a rolling 50 updates; about 1.0 is a well-tuned filter | over 2: `R` or `Q` too small; under 0.3: too big (`TUNING.md` table) |
| Accept rate | counts per `RejectReason` per source | "why no fixes?" |
| Fix coverage | share of TeleOp time with `fixAgeS <= FIX_RECENT_S`; a histogram of gaps between fixes | how often the fire gate can fire |
| Sigma trace | max position sigma and heading sigma over time | trust tuning |
| Estimator decisions | counts per estimator reason, and the SHADOW offset size (how far its correction is from `T`) | Kinetic cross-check |
| Turret zero check | `camYawResidRad` mean over the match | Robot Check and the hand zero |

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
| FL-LOC-4 Tag accuracy grid | FieldLab | robot at 9 tile-seam poses (seams are at known 23.5 in spacing) x 3 headings, still, 50 frames each | sigma and bias versus range, the 8.5 table, `TOO_FAR` |
| FL-LOC-5 HIVE tag poses per tilt state | FieldLab | `ARCHITECTURE.md` 17 item 7, plus where each tag is visible from | `TagMap` overrides, `SIGMA_MAP`, the visibility map |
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
| Pinpoint heading bad | `HeadingCheck` | IMU heading mode (6.4) |
| IMU missing | no device | no cross-check; WARNING |
| Limelight missing or disconnected | `LL_DISCONNECTED` | no tag fixes; fire gate `NO_RECENT_FIX`; fusion coasts on odometry, walls, and anchors |
| Turret zero INVALID, lift zero UNKNOWN, or `EH_LOST` | `CAMERA_POSE_UNKNOWN` | no tag fixes until fixed; `EH_LOST` also drops the right and rear wall sensors |
| A wall sensor failed or blocked | reasons in 9.3; no change for 1 s while moving | that face is skipped; WARNING after 10 s of failures |
| HIVE mid-tip | `TAG_ON_MOVING_CELL` | that HIVE's tags are skipped through the window |
| Estimator refuses every frame for 5 s while tags are in view | `EST_STARVED` | WARNING; trust decays to COASTING, then UNCERTAIN; the log names the estimator's reason |
| Loop overrun | `LoopTimer` | nothing special: every measurement carries its own time stamp |

## 15. Budgets

**CPU on the hub, p95 [est; `CpuBudgetTest` with the measured hub factor]:**

| Part | Time |
|---|---|
| History pushes, health, predict, heading check | 0.04 ms |
| Tag update when a new frame arrives (chain, tilt-state fit, solve: 3 iterations over at most 8 tags, gates, update) | 0.15 ms |
| Wall updates (4 faces: ray, spot check, median of 5, update) | 0.04 ms |
| Contacts, `PoseState`, views, `DriftMeter` | 0.03 ms |
| `KineticPoseEstimator`: `addOdometry`, at most 1 `addVision`, readback | about 0.03 ms [est, VERIFY on the hub] |
| **Total** | **about 0.29 ms** (budget 0.3 ms, `ARCHITECTURE.md` 5.7) |

**Operation counts (hard CI gate):** at most 1 tag solve per loop, exactly 3 iterations, at most 8 tags, at most 4
wall updates, at most 1 anchor update, at most 1 IMU update.

**Transactions:** none beyond `ARCHITECTURE.md` 5.4 (Pinpoint 1, IMU about 0.04, the front REV 2m paced, the rest in
the bulk reads), plus about 0.16 per loop only in IMU heading mode.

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
    //     .allowedTags(TAG_IDS_30_TO_45).fieldBounds(72, 72, 2).tunable(false).mode(EST_MODE);   // pure com.kinetic math
}

public final class PoseUncertainty {      // section 7: covariance only; never moves the pose by itself
    void reset(double sNormM, double sAlongM, double sHRad, double wallNormalRad);
    void predict(double dxOdoM, double dyOdoM, double dHRad, double dtMovingS, boolean bump);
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
}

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
public final class HeadingCheck {         // section 6.4 (new)
    void process(LocFrame in, RangeLayer r, PoseUncertainty u, HeadingOut out);
    boolean imuMode();
}
public final class PoseViews {            // section 11: Pedro slew and snap, driver heading, planner marks
    void update(PoseState best, Pose2 odo, LoopContext ctx, boolean pedroFollowing);
    Pose2 pedro(); double driverHeadingRad(); void setDriverForward(double fieldHeadingRad);
}
public final class PoseState { /* fields in 11.1; sigmaAlongCross(bearingRad, double[] out) */ }
public enum RejectReason { /* every name in 8.6, 9.3, 10.2, plus ODOM_NOT_READY */ }
public final class DriftMeter { void record(UpdateRecord rec); void step(double dsM, double dHRad); void summary(StringBuilder sb); }
public final class ModeCompare { /* section 12.2, test tree: runs SHADOW and APPLY side by side on sim and replay */ }
```

Also: `localization/calib/MountCalibrator` (pure; section 8.9), `math/Kalman3` (fixed-size filter math),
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

All `@KineticTunable` [VERIFY against INTEGRATION.md] with ranges; geometry and limits `whileRunning = false`.
Values are starting points: [est] unless marked.

| Name | Start | Mark |
|---|---|---|
| `K_ALONG`, `K_CROSS` | 0.015, 0.010 m/sqrt(m) | TUNE (FL-LOC-1, NIS) |
| `K_TURN`, `K_HEAD_DIST`, `K_HEAD_TIME` | 0.003 rad/sqrt(rad), 0.001 rad/sqrt(m), 0 | TUNE, MEASURE (FL-LOC-2) |
| `BUMP_ACCEL_MPS2`, `BUMP_ALPHA_RADPS2` | 8, 30 | TUNE |
| `VEL_TAU_S`, `ACC_TAU_S`, `ACC_CLIP_MPS2` | 0.03, 0.1, 4 | TUNE |
| `HEADING_SWITCH_DEG`, `HEADING_SWITCH_FRAC`, `HEADING_WINDOW_S` | 5, 0.03, 2 | StarterBot values |
| `LL_MAX_AGE_MS`, `LL_TIME_TRIM_MS` | 100, 0 | TUNE, MEASURE (FL-LOC-3) |
| `SIGMA_ANG_DEG`, `SIGMA_MAP_MM`, `SIGMA_T_MS`, `EXPOSURE_MS` | 0.10, 5, 5, 4 | MEASURE |
| `SIGMA_PITCH_DEG`, `PITCH_PER_G_DEG` | 0.3, 1.5 | TUNE |
| `TAG_POS_FLOOR_MM`, `TAG_HEAD_FLOOR_DEG`, `TURRET_BACKLASH_DEG` | 15, 0.5, 0.8 | TUNE, MEASURE |
| `FULL_BASELINE_M`, `MIN_TAG_PX`, `MAX_TAG_RANGE_M`, `MAX_RESID_DEG` | 0.2286, 15, 3.0, 0.5 | TUNE |
| `MAX_CAM_YAW_RATE_DPS`, `MAX_TURRET_RATE_DPS`, `REVERSAL_HOLD_S`, `MAX_SPEED_MPS` | 90, 120, 0.1, 1.2 | TUNE |
| `EST_MODE` | SHADOW (APPLY only after the gate in 12.3) | gate |
| `EST_MAX_JUMP_IN`, `EST_RECOVER_FRAMES` | 12 (0.30 m), 3 | TUNE (passed to `maxJumpIn`) |
| `EST_MAX_AGE_MS`, `EST_MAX_SPIN_DPS`, `EST_MAX_SPEED_IPS` | 100, 90, 47 | TUNE (match Queen Bee's source gates) |
| `EST_ODO_STD_IN`, `EST_ODO_STD_RAD` | from `K_ALONG`, `K_CROSS`, `K_TURN` at 1 m (about 0.6 in, 0.003) | TUNE |
| `XY_MODE_HEADING_STD_RAD` | 10 | VERIFY on the pinned build (7.3) |
| `FIRSTLOCK_FRAMES`, `FIRSTLOCK_AGREE_M`, `FIRSTLOCK_AGREE_DEG` | 3, 0.10, 6 | StarterBot values |
| `USE_OPPONENT_HIVE_TAGS` | true | TUNE |
| `WALL_ENABLED` | true | pit switch |
| `WALL_GAIN[4]`, `WALL_OFFSET_MM[4]`, `WALL_BIAS_MM`, `WALL_LATENCY_MS` | 1000/3.3 per V, 0, 1.1, 30 | MEASURE (Robot Check, FL-LOC-6, FL-LOC-7) |
| `R_CLEAN_MM[4]` (F, L, R, rear) | 180, 180, 180, 280 | VERIFY W1 |
| `WALL_SQUARE_DEG`, `WALL_GATE_MM`, `WALL_BLOCKED_MM`, `WALL_READTHROUGH_MM` | 10, 30 (user), 60, 60 | TUNE |
| `WALL_MEDIAN_MIN`, `WALL_MEDIAN_MAX`, `WALL_WINDOW_MS`, `WALL_WINDOW_FRONT_MS`, `WALL_STEADY_MM` | 3, 5, 150, 250, 20 | user (3 to 5), TUNE |
| `WALL_MAX_NORMAL_SPEED_MPS`, `WALL_MAX_TURN_DPS`, `WALL_SIGMA_MM` | 0.4, 60, 6 | TUNE, MEASURE |
| `WALL_ESCAPE_ENABLED` | false (keeps the user's +/-30 mm rule) | user question (20.1 item 1) |
| `STILL_MOVE_M`, `STILL_TURN_DEG` | 0.03, 2 | TUNE |
| `ANCHOR_*` | skeleton values (10.2) | TUNE (FL-LOC-8) |
| `FIX_RECENT_S`, `POSE_AIM_SIGMA_MM`, `POSE_RANGE_SIGMA_MM` | 0.5, 35, 40 | TUNE |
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
| `TagSolverTest` | tags rendered from a true pose with noise: FULL and XY within the 8.5 table at 1, 2, and 3 m; mode choice by baseline; pitch unknown absorbs a 1 deg pitch error (range error under 30 mm at 2 m); exactly 3 iterations; cross-check against `TagBearingFix` |
| `TagGateTest` | every reason in 8.6 from a built frame; first lock |
| `EstimatorWiringTest` | with the real pinned `KineticPoseEstimator`: the XY-mode heading std dev is accepted and leaves heading within 0.01 deg; a 0.4 m error is refused as JUMP and recovered after 3 agreeing frames and not after 2; the estimator is fed `T o odo`, so a Pinpoint reset jump moves nothing; a range update and a folded correction never land in the same loop |
| `PinpointLossTest` | runtime loss of 0.3 s (coast, no LOST), 1 s and 5 s (LOST; paths stop; shots by camera or presets; mechanisms run), then return: re-seed, `est.reset`, UNCERTAIN until a fix; FATAL only for a missing device at INIT |
| `HiveFitTest` | tags classify to the right tilt state with a 0.3 m pose error; mid-tip frames rejected |
| `WallGeometryTest` | `dr/dtheta` is 0 square on and about 0.6 mm/deg at 10 deg for the front sensor; spot extents; corner and FLOWER zones |
| `WallUpdateTest` | every reason in 9.3; the innovation median is unchanged by constant-speed motion; anti-creep (a steady 25 mm bias cannot move a still robot more than one update); escape on and off |
| `ContactAnchorsTest` | the skeleton's tests, ported; contact plane 2.261 mm inside the glass; FLOWER dock with the signature check |
| `HeadingCheckTest` | no switch on noise; switch on a simulated pod-heading fault within 2 checks; no switch back |
| `PoseViewsTest` | the Pedro view never moves faster than the slew limits; it converges; snap only between paths; the driver heading never changes on tag, wall, or anchor updates |
| `PoseStateTest` | `sigmaAlongCross` known answers; `POSE_UNCERTAIN` thresholds (with M4's `FireGate` tests) |
| `EstimatorPublishTest` | the estimator's `send()` is called only in step 15 with competition mode off (counting `KineticPort` fake) |
| `DriftMeterTest` | known corrections give the expected mm/m and deg/turn; NIS window |
| `LocZeroAllocTest`, `LocOpCountTest`, `LocCpuBudgetTest` | 0 bytes per loop; the operation counts in 15; per-part times with the hub factor (CI wide margin) |
| `InputsRoundTripTest` (M1) | the four localization Inputs classes, every field |

### 18.2 Sim (`SimWorld`, M3)

`LocSimTest`, 20 fixed seeds, a 160 s match path with: Pinpoint scale error 1% and slip events, camera noise per the
8.5 model with latency and the measured frame rate, a HIVE TIP at 40 s, Limelight dropouts, a partner robot that
blocks a wall sensor, a clear-panel read-through, and a pod-heading fault in one seed. Pass bands [est]:

| Measure | Band |
|---|---|
| Position error p95 while `fixAgeS <= 0.5 s` | 30 mm or less |
| Position error p95 over the whole match | 80 mm or less |
| Heading error p95 | 1.0 deg or less |
| Wrong-state tag updates after the TIP | 0 |
| Updates accepted from a blocked or read-through wall reading | 0 |
| Pedro view step size | never over the slew limit, except snaps between paths |
| NIS mean per source | 0.5 to 2 |

Fault runs (`ARCHITECTURE.md` 18 "Faults"): Pinpoint runtime loss of 0.3, 1, and 5 s with return, reset jump,
`EH_LOST`, turret zero loss, Limelight loss; each ends in the named mode with no crash. Every seed runs in SHADOW and
in APPLY (`ModeCompare`, 12.3).

### 18.3 Replay

`ReplayParityTest` covers localization through the golden logs (bit for bit). One golden log has a TIP, a JUMP recovery,
a wall-gated stretch, and an anchor.

### 18.4 On the field and robot

The FieldLab and robot tests in 13.4, with results in `data/fieldlab.json` and `data/measured.json`. Robot Check
gains these localization steps (Test Day Markdown, one script and two runners, `ARCHITECTURE.md` 16): Pinpoint
READY and rate; a 1 m push against a tape (error under 10 mm [est]); IMU agrees with the Pinpoint over a 90 deg
turn by hand; each wall sensor against a 150 mm gauge (within 5 mm [est]); the Limelight sees tags and the turret
zero check is within limits; the chain check (8.9, on blocks or on the floor, user present).

## 19. Kinetic beta-test hooks

Queen Bee is Kinetic's beta robot. Kinetic's `BETA-TESTS.md` is final; each hook below names its KB test (map in
`KINETIC-PLAN.md` 0.1), and Kinetic's steps win where they differ. No KB test runs on the StarterBot. Each runs from `opmodes/beta` under `BetaGuard` (on-blocks or user-present confirm,
0.6 power clamp, never with `MATCH_LOCK`, stop on any button) and records with `BetaLog` into
`docs/kinetic-beta-results.md` (raw robot numbers allowed there; generic round numbers in anything sent to Kinetic).
The Kinetic session drives only the Kinetic app and is messaged before any Kinetic-driven test that moves a motor or
servo. Nothing runs during a match (R704, R904).

| Hook | Kinetic feature | Tier | OpMode |
|---|---|---|---|
| LOC-B1 (KB-41, KB-08) | Pose estimator with real odometry and turret-corrected vision: first SHADOW, then APPLY (the last step of the gate in 12.3) | D on a field (slow, 0.5 m/s cap), user present | `BetaLocEstimator` |
| LOC-B2 (KB-43, KB-44, KB-36 to KB-40) | Vision page filled by hand from a camera that turns | B on blocks (the turret moves) | `BetaVisionTurret` |
| LOC-B3 (KB-05) | Device Tester sensor watch on Pinpoint, IMU, and four wall sensors | A, hub only, nothing moves | `BetaSensorWatch` (or Kinetic's own tester OpMode) |
| LOC-B4 (KB-13, KB-59) | Robot 3D POIs that follow the turret and the lift | B on blocks | `BetaPoiFollow` |
| LOC-B5 (KB-41) | Field widget traces (raw odometry and the fused pose) and the G10 wall-ray workaround | C on the floor, user present | `BetaLocEstimator` |

## 20. Open items and changes

### 20.1 Open decisions for the user

1. **Wall gate escape** (9.6): accept a steady wall reading outside +/-30 mm when `P` says the pose may be that far
   off? Default: **no** (keep the user's +/-30 mm rule; the escape is built but off).
2. **FLOWER dock stop shape:** if the shovel's docking stop centers on the FLOWER, the dock anchors both axes;
   otherwise one. (A CAD question for the shovel front-end design.)
3. **Pinpoint reset at the INIT confirm** (the 1 s hold) instead of setting it at PLAY (6.1).
4. (`ARCHITECTURE.md` 24, item 7) Limelight offset: the code constant is the user's 100 mm; the CAD shows 95.0 mm
   (lens), which is listed as a conflict for the user. The mount calibration (8.9) measures the real value and wins.
5. **Keep Queen Bee's own fusion (`QbFusion`) instead of `KineticPoseEstimator`?** Default: **no**. The final
   `ROADMAP.md` says INTEGRATE; keeping `QbFusion` would rebuild a shipped Kinetic feature.

### 20.2 To verify

- Wall top: 295.757 mm (official measurements) vs 290.5 mm (`notes-rules.md`) vs 312 mm (sensor-cone study). It
  sets the clean range (179 vs 253 mm). Bench test W1 on a real perimeter panel decides.
- Clear-panel behavior of both sensor models (read-through, angle limit) in W1.
- Limelight 3A FTC API: staleness and latency getters, per-tag `tx`, `ty`, corners, frame key, allocation on the
  loop thread, image-rotation setting, field of view and resolution.
- Pinpoint: V2 bulk read with velocity, status enum, reset time and stillness, rate band, pose kept between OpModes.
- How to tell a new analog sample from a held one (9.5).
- Turret encoder position in the gear train and the backlash; the turret angle sign.
- Which robot part touches the wall first (shield or bumper).
- Every Kinetic item in sections 2 and 12 [VERIFY against INTEGRATION.md and ROADMAP.md].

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
   +/-12.5 deg cone); clean range for the front and sides about 179 mm with the official wall top (253 mm needs the
   study's 312 mm wall top) [VERIFY W1]; new reasons `READ_THROUGH`, `NOT_STEADY`, `STILL_REPEAT`,
   `CONE_HITS_CORNER`, `CONE_HITS_FIELD_ELEMENT`, `TOO_FEW_SAMPLES`; the median runs over innovations, not raw
   ranges; the escape rule (pending decision 20.1 item 1).
6. **Section 8.1, tag gates:** add `CAMERA_POSE_UNKNOWN`, `RESIDUAL_TOO_BIG`, `INCONSISTENT`, `UNKNOWN_TAG`,
   `HIVE_STATE_UNKNOWN`, `LL_DISCONNECTED`, and `WRONG_PIPELINE`; define `TURNING_TOO_FAST` on the camera's field yaw
   rate (robot turn plus turret rate), and `TURRET_MOVING_TOO_FAST` to include the backlash hold after a reversal.
7. **Section 8.1, MegaTag2:** replace "If MegaTag2 is used..." with: Queen Bee solves the pose itself from the tags'
   image angles (`TagSolver`); the Limelight's botpose and MegaTag outputs are logged for comparison only.
8. **Section 8.2 table:** add rows for `DriveToPose` and `DockController` (Pedro view on approach, best pose plus the
   direct wall range for the final segment) and for the driver's field-centric heading (never changed by vision);
   the Kinetic display row adds `Field/OdomRaw`.
9. **Section 9.4:** add fire reason `POSE_UNCERTAIN` (section 11.2), and define `NO_RECENT_FIX` as "no accepted tag
   update within `FIX_RECENT_S`".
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
