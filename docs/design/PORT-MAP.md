# Queen Bee port map: from the StarterBot and the skeleton to the new code

Status: DESIGN, 2026-12-11. M0 started on 2026-12-12 (decisions to 2026-12-13: `CHANGES-2026-12-13.md`). This file is the detailed spec for moving the team's StarterBot code and the
2026-12-09/10 Queen Bee skeleton into the architecture in `ARCHITECTURE.md`. It follows that file: every class name
here is one of its classes, or is listed as an addition in section 17 (nothing in `ARCHITECTURE.md` is changed
silently).

## 0. How to read this file

**Sources.**
- StarterBot: the team repo `FTC_2026_2027_Team38063`, branch `main`, commit `f3ea8e6` (2026-12-11), read-only. Paths
  are under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` unless they start with `docs/` or `test/`. About
  170 classes and 46,500 lines, 176 test files.
- Skeleton: `code/QueenBee`, package `...teamcode.queenbee`, 89 main classes, 15,300 lines, 25 test classes (195 tests).
- Queen Bee data: `concept-H`, `proposal/controls.json`, `proposal/sensors.md`, `proposal/autos-draft.json`, the notes
  files in this folder, and TU13 (`proposal/h/field/MANUAL-TU13.md`: TU13 changes no rule this file uses).

**Marks.** [VERIFY] = not measured or not checked. [est] = an estimate. [TUNE] = set on the robot or in the sim.
[MEASURE] = the team measures it. [VERIFY with the user] = a decision the user has not made.

**Kinetic gates.** On 2026-12-11 `INTEGRATION.md`, `ROADMAP.md`, and `BETA-TESTS.md` in the Kinetic session's Queen Bee
handoff folder all say STATUS: FINAL, for the pin `lib/qb-prerelease` at 7128e3c (library tree 7eaa9c5; copied with
`INTEGRATION.md` 2.4, checked by the tree hash, never by VERSION, and never with the app's Install/Update Kinetic). This
file follows them; `KINETIC-PLAN.md` 0.1 holds the gap-to-tag table that overrides any older tag here.

**Reconciliation pass (2026-12-12).** Every [VERIFY against INTEGRATION.md] mark was checked against the final files,
Kinetic's `SOLO-TESTING-SPEC.md` (one-person testing), the field documents of that date (the field values are
game-manual values since 2026-12-14, `data/field.json`), and `MANUAL-TU13.md`. A resolved mark is replaced by the fact and its source section. Where
the final files were silent, the pinned source (read only) settled the name (for example `KineticControls.java`,
`KineticCommands.java`, `KineticPath.java`, and `docs/test-day.md`), so no [VERIFY against INTEGRATION.md] mark is left.
The [VERIFY] marks that remain are hardware, CAD, Pedro, or user questions that no Kinetic or field file answers. Research takeaways from `research/championship/CHAMPIONSHIP-CODE.md` 9 that name this file are applied with
their priority: **A** = first code milestone, **B** = after the first calibration or floor drive, **C** = only if data
asks.

**One-person testing (Kinetic SOLO-TESTING-SPEC).** Kinetic is redesigning every test and tuning page for one person
(Phase A, app side, planned and not built yet). Phase C (planned on Kinetic's train-solo, not built; its timing is
the user's decision D6, its release D7) would add
robot-side guards to Kinetic's own test runner: a stall and frozen-localizer stop, B and BACK as stops on either
gamepad, A to confirm, and Driver Hub prompt lines (SOLO-TESTING-SPEC 5). None of it reaches a team's own OpMode, so
every Queen Bee OpMode that moves hardware outside a match (Robot Check's moving steps, the QB tuning OpModes,
`QbShotCalibration`, the beta OpModes; FieldLab compiles the same source) uses one class, `kinetic/gaps/BetaPrompts`
(**BUILD** as a thin adapter, request G42, headed `KINETIC-GAP G42`), with Phase C's buttons and numbers, the one
button rule of 6.5, and the method signature Kinetic proposes for a public `KineticTestGuard` (`KINETIC-PLAN.md`
27.2). At the re-pin that carries Phase C, Queen Bee re-checks that the buttons and numbers still match and removes
nothing; the class goes when a pin carries `KineticTestGuard` (section 11.1). Tests run inside Kinetic's own OpModes are never wrapped
(`ARCHITECTURE.md` 14.1). Procedures
name a KB id and its goal, never today's Drive Tuning or Mechanisms page steps; the library APIs
(`KineticAdapters.pedro`, `mechanismControl`) do not change.

**Fate words** (one per class or feature):

| Fate | Meaning |
|---|---|
| AS IS | Same logic and tests; only the package, units (SI inside), and names change. |
| ADAPT | Port and change; the row says what changes. |
| REPLACE | A different class does the job; the row names it and says why. "REPLACE (drop)" = nothing replaces it. |

**Capability tags** (`ARCHITECTURE.md` section 0): **I** = INTEGRATE (Kinetic has it), **W(x)** = WAIT for the named
release x (1.9.0 or 1.10.0; thin adapter), **B** = BUILD (Queen Bee owns it; game- or robot-specific, or Kinetic has
no planned release, in which case the request id is named). Nearly every ported class is B because it holds BIOBUZZ or Queen Bee logic.

**Repo.** This file lives in the **public** MIT repo `Mercy-Robotics/38063-2026-B` (public since 2026-12-14;
`ARCHITECTURE.md` 0). It names no partner team (the StarterBot's partner routes
are called by route number), holds no official field CAD or anything derived from it (game-manual field values only), no
email address, and no local user paths.

## 1. The short version

1. **The StarterBot's pure-Java logic is the base,** not its OpMode loop. Its rules, refusal lists, route data, route
   checker, timing and tip models, vision filters, Robot Check, and booklet are ported; its mechanisms, flat shot table,
   FLOWER wheel wiggle, and 2,000-line runner are replaced.
2. **The skeleton's tested Queen Bee logic is kept** where it is newer than the StarterBot's (sensors, indexer counts,
   lift, turret wrap and zero, wall ranging, contact anchors, Limelight on the turret) and merged where both have the
   same class (the StarterBot version is the base, both test sets come along).
3. **Gate P0 (passed):** no ported StarterBot code was committed to the repo until the user answered open
   decision 1 (MIT for ported code): yes (A1, 2026-12-14), credited in README and NOTICE. Queen Bee-only code was
   never blocked.
4. **Every ported class carries `@PortedFrom("<path>@f3ea8e6")`,** and `PortMapTest` keeps the annotations and the
   tables in sections 3 and 4 in step.
5. **Controls:** every StarterBot TeleOp control keeps its place and kind of job (section 6). New jobs use only the
   controls the StarterBot leaves free. `ControlsCarryOverTest` freezes the StarterBot table.
6. **Mode 2 route library:** 11 routes (M2-10, M2-11, M2-32, M2-05, M2-03, M2-18, M2-12, M2-28, M2-26, M2-30, M2-31;
   the one menu is `AUTO-PLANNER.md` 15.1) ported from the StarterBot, re-posed for the 452 mm footprint, with Queen
   Bee's turret, GARDEN corner, and shovel. Mode 2 fires all 4 pre-loads first (section 7.5). Routes 30 and 31 become
   generic partner-timed routes and the defaults of presets P3 and P4.
7. **Robot Check:** the steps of section 11.2 in one Test Day script, run on the Driver Station and in Kinetic, with
   the stop and confirm keys behind the `BetaPrompts` adapter (section 11).
8. **Booklet:** the StarterBot generator, re-paged for Queen Bee, with golden-file tests (section 12).
9. **Tests:** the StarterBot's sims and golden files carry over in spirit; 13 skeleton test classes move, 3 retire, 9
   adapt; about 30 new port tests (section 14).

## 2. Port rules

| # | Rule | How it is enforced |
|---|---|---|
| P0 | **License gate.** Ported StarterBot code (AS IS and ADAPT rows in section 3) stays out of the repo until the user answers decision 1 (answered yes, A1, 2026-12-14). If the answer is no, each such row is rewritten from this spec and its tests (no copied code), and the row's fate becomes REPLACE. | Review; the `PortMapTest` list of ported files is the checklist. |
| P1 | **Provenance.** Every ported class has `@PortedFrom("logic/routes/Step.java@f3ea8e6")` (or `skeleton:logic/turret/TurretWrap.java`). A pure-Java annotation in `core` (no runtime cost). | `PortMapTest` parses sections 3 and 4 of this file and the annotations; a row with fate AS IS or ADAPT and no class, or a class with no row, fails. |
| P2 | **Units and frames.** StarterBot logic is in inches and degrees; the skeleton is in inches and radians. Inside Queen Bee logic everything is SI with the unit in the name (`rangeM`, `turretRad`). Inches stay only at the Pedro, Kinetic, and route-data boundaries, through `FieldFrames`. Route poses stay authored in inches (they are read by people on tile maps) and are converted once when a route is built. | `ArchitectureTest` (no `In`/`Deg` names in `localization`, `shot`, `superstructure`); `FieldFramesTest` known answers. |
| P3 | **No allocation on the loop path.** The StarterBot's immutable `Pose2` and `Point2` allocate per call. On the loop path Queen Bee uses the mutable `math/Pose2` and `Vec2`. Immutable route data (`Route`, `Step`, `RouteLeg`) is built once in INIT and may allocate there. | `ZeroAllocTest` (match mode), plus each ported loop-path class in its own allocation test. |
| P4 | **Marks.** The StarterBot's comment words map to Queen Bee marks (table below). | `ConfigCheckTest` and the generated-config status test. |
| P5 | **Tests travel with the code.** A ported class brings its StarterBot or skeleton tests, rewritten for Queen Bee numbers. A known answer that only held for the StarterBot (for example "1125 ticks/s at 39 in") becomes a fixture of the old robot, never an assert on Queen Bee. | Section 14. |
| P6 | **Kinetic through the public API only.** The StarterBot's Kinetic 1.8.3 copy is not ported; the pinned `lib/qb-prerelease` copy replaces it. | `KineticManifestTest`; only `sim/KineticSimHost` (test source set) touches `com.kinetic.core`; the `kinetic/gaps` adapters use the public API only (`ARCHITECTURE.md` 4). |
| P7 | **No field CAD.** `FieldGeometry` keeps game-manual values and [MEASURE] defaults only (`data/field.json`). | `check_public.py` in CI. |
| P8 | **Merging duplicates.** When the StarterBot and the skeleton both have a class (`Angles`, `Pose2`, `Alliance`, `Button`, `Step`, `StepKind`, `AutoRoute`, `IntakeSource`, `TagObservation`), the StarterBot class is the base, the skeleton's Queen Bee additions are merged in, and both test sets are kept. | `PortMapTest` allows one target per pair. |

**Mark mapping (P4):**

| StarterBot word | Queen Bee mark | Where it lives |
|---|---|---|
| FIXED | FINAL | `QbConfig` status, or `static final` in `QbTuning` |
| CAD, DRAWING | FINAL or LAYOUT (from the generator) | `QbConfig` (generated, with source and file hash) |
| MEASURED | MEASURED | `data/measured.json`, wins over CAD |
| VERIFY | [VERIFY] | `QbTuning` or `QbConfig` status |
| TUNE | [TUNE] | `QbTuning` (`@KineticTunable` with a range) |
| ADD (placeholder) | PLACEHOLDER (counted by `HealthReport`, listed in Robot Check step 2.3) | `QbTuning` |
| Derived | computed in code (no mark) | The class that derives it |

## 3. StarterBot class map

Columns: StarterBot class (lines), fate, Queen Bee home (package under `org.firstinspires.ftc.teamcode`), tag, and what
changes. A class name in **bold** is an addition to `ARCHITECTURE.md` section 21 (listed again in section 17).

### 3.1 `config/`

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `AutoAimSettings` (297) | ADAPT | `QbTuning.Aim`, `.Assist`, `.Fusion`, `.Tags` | B | Values become `@KineticTunable` fields with ranges. Camera-servo, turn-to-aim, and "heading within 4 deg" values are dropped (the turret aims). Fusion and tag values seed section 9. |
| `AutoPlanning` (222) | ADAPT | `QbTuning.Auto`, `RouteValidator.Settings` | B | Margins kept as starting values: HIVE keep-out 3.0 in, HIVE lane 3.0 in, FLOWER 0.5 in, LEAVE 1.5 in, PARK overlap 3.0 in, time margin 2.0 s, start contact 0.75 in, placement 1.0 in and 3.0 deg. Render settings move to the booklet. |
| `BioBuzzConstants` (679) | REPLACE | generated `QbConfig` (geometry, ratios, ports) and `QbTuning` (hand values) | B | Every robot number is new. Kept as FINAL vendor values: goBILDA light positions (off 0.0, red 0.277, orange 0.333, yellow 0.388, sage 0.444, green 0.500, azure 0.555, blue 0.611, indigo 0.666, violet 0.722, white 1.0) [VERIFY on the Queen Bee unit: beta test KB-14, `BETA-TESTS.md` 2 tier A; the template's `Leds` positions are also unmeasured, `INTEGRATION.md` 1.4]; trigger threshold 0.3; slow mode 0.40; heading-reset hold 0.5 s; end-game alert 5.0 s. |
| `Button` (97) | AS IS | `config/Button` | B | Same enum, labels, and short labels (merged with the skeleton's copy, P8). |
| `ConstantsCheck` (1156) | ADAPT | **`config/ConfigCheck`** | B | Same contract: errors refuse INIT with a plain line, warnings fail a unit test, and every one-setting rule equals its `@KineticTunable` range. Geometry rules move to the generated invariants test (`ARCHITECTURE.md` 13). New rules: acceleration caps at or below the user's 0.328 g and 0.284 g; soft limits inside hard stops; shovel tilt 4 to 16 deg; fire-gate caps positive. |
| `Controls` (98) | REPLACE | `config/Bindings` | B (labels I) | One table for every OpMode (section 6). |
| `DiagnosticsSettings` (126) | ADAPT | `QbTuning.Check` | B | Robot Check numbers (section 11). |
| `FieldGeometry` (144) | ADAPT | `game/FieldGeometry` (reads the generated `FieldConfig`, `CONFIG-GEN.md` 9.5) | B | Game-manual values only (P7). Same field frame; field size S = `field.size` (144 in nominal, Competition Manual TU13 9.2), rail inset `field.railInset` (0 until measured); FLOWER base plate top and middle ring underside from manual 9.7 (0.4 in; and 3.55 in from the tile, the lower of the two readings of the Retrieval Opening) [MEASURE on a real FLOWER, `docs/FIELD-MEASURE.md`]. |
| `GameRules` (63) | ADAPT | `game/ScoreModel`, **`game/TipModel`**, **`game/SpillZone`** | B | Points (Table 10-2) and RP thresholds (Table 10-3: 16 points, 4 tips, 7 tips; Championship values TBA) as config, unchanged in TU13 (`MANUAL-TU13.md` 3); tip at 8 POLLEN-equivalents, NECTAR 5/3 [VERIFY on a real HIVE]; spill reach 40 in, margin 6 in, fall window 1.0 s [VERIFY: film a tip]. |
| `HardwareNames` (52) | REPLACE | generated `config/generated/Ports` | B | Names and ports from the CAD port map. |
| `HubFacing` (26) | REPLACE | `QbConfig.Imu` (generated orientation) | B | Control Hub vertical on the left, USB up, logo right [VERIFY on the hub]. |

### 3.2 `dashboard/` (Kinetic hooks)

Checked against the final Kinetic files: `Kinetic.route(name)` returns a `RoutePlan` and `Kinetic.routeStep` is
SHIPPED (`ROADMAP.md` Paths row); `Kinetic.controls(...).driver(...)` and `.operator(...)` are SHIPPED Stable
(`INTEGRATION.md` 1.1, `ROADMAP.md` Diagnostics); `setFieldFrame` and `setRobotExtents` are SHIPPED Stable
(`INTEGRATION.md` 1.1, `ROADMAP.md` Drive row); `Kinetic.inputs` and robot POIs are in the pin (`INTEGRATION.md` 2.3).

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `AutoPlan` (266) | ADAPT | `auto/paths/RoutePublisher` | I (pin 7128e3c) | `Kinetic.route(...).nominal()` at INIT, `Kinetic.routeStep` per step, marks per step; Mode 1 adds `Auto/Candidates` until G12. |
| `ControlLabels` (320) | REPLACE | generated from `Bindings`, sent with `Kinetic.controls` by `KineticSetup` | I | No hand-written label table. |
| `DashboardHooks` (616) | ADAPT | `telemetry/Publisher`, `config/Topics`, `kinetic/KineticSetup` | I | Kept: never throws, no-op in competition mode. New: topic handles made once, rotating slices, `Kinetic.inputs` per IO. |
| `DashboardSetup` (61) | ADAPT | `kinetic/KineticSetup` | I | `setFieldFrame("pedro")` once, robot extents, tunables, controls. `INTEGRATION.md` 4.1 measures extents from the turning point (default 18 x 18 in). Queen Bee publishes its pose at the robot origin (footprint center, the Pedro tracking point), so it sends 8.898 in on every side (452 x 452 mm) The pinned `Kinetic.java` `setRobotExtents` settles it: the distances are from "the point its pose names", so with the pose at the footprint center the four sides are equal (sent as `meta.robot` {w, l, front, rear, left, right}; the last of `setRobotSize` and `setRobotExtents` wins; `ROADMAP.md` 3 Drive, SHIPPED Stable; beta test KB-36). The spin center 47.5 mm behind the origin does not enter. |
| `RouteMenuSync` (73) | ADAPT | `auto/exec/AutoSelector` | I + B (request G13) | Shows the choice with `Kinetic.route` (with its alliance) and `routeStep` for display only; makes no `KineticAuto` call: never `KineticAuto.load` (it reads a `.kauto` by name, and Mode 2 has none) and never `KineticAuto.setAlliance` (with no auto loaded it shows nothing and leaves a static alliance that would mask the app's chooser in a later KB-55 run; `KINETIC-PLAN.md` 0.5), and never reads a Kinetic chooser (bug B1). |

### 3.3 `hardware/`

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `GamepadButtons` (61) | ADAPT | `io/hardware/GamepadIOHardware`, `io/GamepadInputs` | B | Raw buttons and axes are logged inputs; edges and holds are computed in `Bindings` so replay re-runs them. |
| `HubImu` (77) | ADAPT | `io/hardware/ImuIOHardware` | B | Kept: never throws, NaN when missing. New: paced reads (every 25th loop). |
| `IndicatorLight` (44) | ADAPT | `io/hardware/LedIOHardware` | B | Writes only on a pattern change, 5 Hz at most. |
| `LegLimits` (122) | ADAPT | `drive/AccelCaps`, `drive/PedroBridge` | B | The speed-limit trick stays; the limit now applies in every mode and is keyed to lift height (section 8.1). |
| `LimelightVision` (290) | ADAPT | `io/hardware/LimelightIOHardware` | B | Capture time = read time minus the frame's reported latency; portrait mount; no upside-down sign fix. |
| `PedroDrive` (375) | ADAPT | `drive/PedroBridge`, `io/hardware/PedroDrivetrainShim`, `PedroLocalizerShim` | B | Single drive owner kept. Writes go through `DriveOutputs` so caching, caps, the sim, and the transaction counter see them. |
| `RouteRunnerHardware` (115) | REPLACE | `Robot.update()` | B | The read, decide, write loop replaces the glue. |

### 3.4 `logic/booklet/` and `logic/render/`

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `BookletMain` (73), `RenderRoutesMain` (66) | ADAPT | **`booklet/BuildDocs`** (JVM main, Gradle `buildBooklet`) | B | One entry point for the booklet, route pictures, `docs/CONTROLS.md`, and `docs/AUTOS.md`. |
| `ControllerBindings` (304) | REPLACE | `config/Bindings` | B | The bindings table is the source; the booklet reads it. |
| `ControllerSvg` (477) | ADAPT | **`booklet/ControllerSvg`** | B | Draws per-mode controller pages from `Bindings`. |
| `DriveTeamBooklet` (1224) | ADAPT | **`booklet/DriveTeamBooklet`** | B | New pages (section 12). |
| `MarkdownText` (249) | AS IS | **`booklet/MarkdownText`** | B | |
| `RouteGallery` (728) | ADAPT | **`booklet/RouteGallery`** | B | `docs/autos/index.html` for the M2- routes. Kinetic's Auto Builder already prints PNG route sheets for Auto Builder routes (`INTEGRATION.md` 3(c)); there is no route-picture export for a team's own runner, so `RouteGallery` stays Queen Bee's for the planner routes and may link the PNG sheets for Auto Builder routes. |
| `RouteStepList` (812) | ADAPT | **`booklet/RouteStepList`** | B | Plain-words step lists with times marked [est] until measured. |
| `RouteSvgRenderer` (3645) | REPLACE | **`booklet/RouteSvg`** (target 600 lines or less) | B | Smaller renderer from `FieldConfig` field numbers: footprint per pose, legs, steps as badges, keep-outs, start bands. Never draws field CAD. |
| `SvgWriter` (134), `TextMetrics` (56) | AS IS | **`booklet/SvgWriter`**, **`booklet/TextMetrics`** | B | |

`booklet` is a JVM-only package compiled from the test source set (never in the APK), see section 17.

### 3.5 `logic/driving/`

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `FieldCentric` (36) | ADAPT | `drive/TeleOpDriveMixer` | B | Its own heading, never moved by the camera (only the AUTO hand-off and the View hold). |
| `FlowerAssist` (519) | REPLACE mechanism, port choice and refusals | `teleop/Assists` (FLOWER), `drive/DockController`, `superstructure/ShovelMachine` | B | Shovel with nose-in docking replaces the wheel wiggle (section 8.2). Kept: nearest FLOWER within 36 in, refusal reasons, frozen correction while docked. |
| `HeadingProfile` (227) | ADAPT | **`auto/routes/HeadingProfile`** | B | Validator sweeps only; Pedro's own heading interpolators drive. |
| `ImuReadGuard` (104) | ADAPT | **`localization/ImuCrossCheck`** | B | NaN keeps the last good heading; IMU LOST after N failed reads; jump flag. Plus the gyro switch rule (section 9). |
| `ParkAssist` (567) | ADAPT | `teleop/Assists` (PARK), **`drive/ParkSpotSearch`** | B | Same search and hold; lift down and shovel stowed first; search runs on the worker (section 8.3). Also feeds the TeleOp forced park (decision U2, 6.2.7). |
| `PathPlanner` (199) | ADAPT | **`drive/RoadPlanner`** | B (the cache and fallback under the one pathfinder rule, `ARCHITECTURE.md` 5.2: Kinetic's pathfinder never runs on the OpMode thread while RUNNING) | Visibility graph around rectangles, at most 150 route checks, run on the worker for TeleOp assists. |
| `RouteSweep` (405) | ADAPT | **`drive/RoadCheck`** | B | Checks assist roads against keep-outs while driving. |

### 3.6 `logic/field/` and `logic/geometry/`

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `Alliance` (41) | AS IS | `game/Alliance` | B | Half-turn flip moves to `RouteFlip` and `FieldFrames`. |
| `CellSpec` (89) | ADAPT | `game/HiveModel` | B | Aim point and tag row per cell; tag poses per tilt state come from `TagMap`. |
| `FieldModel` (220) | ADAPT | `game/FieldGeometry` | B | |
| `HiveSolid` (142) | ADAPT | **`game/HiveSolid`** | B | The low lane under the HIVE (lowest point of the HIVE 30.6 in, TU01; pivot 43.95 in, Competition Manual TU13 9.6) is allowed only with the lift down and the robot's measured height under the lane height minus 1 in (robot height from the approved CAD, then [MEASURE]). |
| `Side` (30), `TileGrid` (79) | AS IS | **`game/Side`**, **`game/TileGrid`** | B | |
| `Angles` (40) | AS IS | `math/Angles` | B | Merged with the skeleton copy (radians). |
| `ConvexPolygon` (274), `Rect` (97) | AS IS | **`math/ConvexPolygon`**, **`math/Rect2`** | B | |
| `Footprint` (306), `RobotShape` (129) | ADAPT | **`game/RobotFootprint`** | B | Pose reference = Queen Bee's robot origin at the footprint center (not a turn center). Extents 8.898 in on every side (452 mm). States: STOWED (452 x 452), SHOVEL_OUT (front reach [WAIT SHOVEL-SPEC-v2]; the v1 estimate was about 536 mm). The mecanum spin center 47.5 mm behind the origin is used in `MecanumMath` and the sim, not here. |
| `IntakeWheel` (45) | REPLACE (drop) | | | StarterBot corner wheels. |
| `Point2` (46), `Pose2` (70) | ADAPT | `math/Vec2`, `math/Pose2` (mutable, SI); **`auto/routes/RoutePose`** (immutable, inches, INIT only) | B | P3. |

### 3.7 `logic/input/` and `logic/light/`

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `ButtonPress` (23) | ADAPT | **`core/EdgeButton`** (merged with the skeleton's) | B | Press edge plus hold time; a button held at START needs a release first. |
| `LightColor` (25) | AS IS | **`subsystems/LedColor`** | B | |
| `LightPattern` (144) | ADAPT | `subsystems/Leds` (+ **`subsystems/LedPattern`**) | B | Priority table in section 6.7. |

### 3.8 `logic/position/`

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `FieldPoseEstimator` (731) | ADAPT | `localization/QbLocalizer` (drives `KineticPoseEstimator`, I), `RangeLayer`, `PoseUncertainty` | B + I | The correction T design is kept (the camera never writes odometry). Tag fusion becomes Kinetic's estimator (`LOCALIZATION.md` 2); the fixed shares seed its odometry and vision std devs (section 9). |
| `OdomHistory` (110) | AS IS | `localization/OdomHistory` | B | SI; ring grows from 1.0 s to 1.5 s. |
| `OdomTargets` (203) | ADAPT | `localization/PoseViews` (Pedro view), `drive/PedroBridge` | B | Field targets are converted to the odometry frame with the slewed offset; a route is re-converted only when the offset moved over 1.0 in, a hold target over 0.5 in [TUNE]; "stay here" holds are never moved. |
| `PoseStore` (78) | ADAPT | `auto/exec/Handoff` | B | Adds turret offset, lift zero, ball queue, gate phase; written every loop; 30 s expiry kept for the pose only (the turret offset has none, ARCH 11.1). |
| `StartChoice` (117) | AS IS | **`teleop/StartChoice`** | B | NONE, AUTO, START PLACE; default AUTO when a fresh hand-off exists. |

### 3.9 `logic/robotcheck/`

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `RobotCheck` (1228) | ADAPT | `check/RobotCheckRunner` | I (Test Day script) + B | "When" logic kept (READY, RUNNING, ASKING, WAITING; B stops at once; 0.4 s lockout); steps come from `RobotCheckScript`. |
| `RobotCheckConfig` (256) | ADAPT | `QbTuning.Check` | B | Section 11 numbers. |
| `RobotCheckDevice` (60) | ADAPT | **`check/CheckDevice`** | B | One per Queen Bee device group. |
| `RobotCheckJudge` (540) | ADAPT | **`check/RobotCheckJudge`** | B | "What a reading means, with advice." |
| `RobotCheckText` (87) | ADAPT | **`check/RobotCheckText`** | B | |

### 3.10 `logic/routes/`

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `AllianceField` (343) | ADAPT | **`game/AllianceField`** | B | Own half, LOADING ZONE, GARDEN, keep-outs per alliance. |
| `AutoRoute` (558) | ADAPT | `auto/routes/Route` | B | Builder kept; adds the lift state per leg and the ball types (section 7.1). |
| `DrivePath` (520) | ADAPT | **`auto/routes/RouteLeg`** | B | Line or Bezier, heading mode, speed, events; converted to a Kinetic cubic path and on to Pedro (section 7.3). |
| `FirstTip` (25), `HeadingMode` (15), `Issue` (100), `LegStop` (11), `ShootTarget` (59), `Sweep` (214), `Wall` (105), `RouteTemplate` (22) | AS IS | **`auto/routes/`** same names; `Wall` to **`game/Wall`** | B | |
| `FlowerPress` (191), `FlowerWiggle` (496), `FlowerWiggleSequence` (191), `PressRules` (53), `WheelChoice` (331) | REPLACE (drop) | `superstructure/ShovelMachine`, `drive/DockController` | B | The wheel wiggle is retired. |
| `FlowerRoutes` (210) | REPLACE | FLOWER_PULL steps in M2-32 | B | Routes 8, 9, 14, 15 are not ported; their idea lives in M2-32 and in Mode 1 (behind `FLOWER_PULL_ENABLED`). |
| `HidePoses` (113), `ParkPoses` (28) | ADAPT | **`auto/routes/ParkSpots`** | B | Re-posed for 452 mm (section 7.2). |
| `IntakeSource` (16) | ADAPT | **`auto/routes/IntakeSource`** | B | FLOOR, GARDEN, GARDEN_CORNER, LOADING_ZONE, SPILL (FLOWER is its own step). |
| `LegMotion` (252) | ADAPT | `drive/AccelCaps` | B | Gentle starts for loose balls are dropped (balls ride inside the indexer); gentle stops kept for docks and walls (section 8.1). |
| `LegSweeps` (178) | ADAPT | **`auto/routes/LegSweeps`** | B | Adds the shovel contact zone (allowed FLOWER contact only in a FLOWER_PULL step). |
| `PartnerTeamRoutes` (1124) | REPLACE | `auto/plan/PartnerModel` presets | B | Routes 30, 31, 32 become partner presets (section 7.9). |
| `PartnerTipRoutes` (458) | ADAPT | `RouteLibrary` M2-18, M2-12 | B | Patterns 12 and 18 ported; 13, 14 to 17, 19, and 20 to 25 not ported. |
| `PathPlan` (261) | ADAPT | **`auto/paths/PedroChains`** | B | Builds Pedro chains for the chosen route at INIT. |
| `RouteAnalysis` (1281) | ADAPT | `auto/routes/RouteAnalysis` | B | Adds NECTAR, the turret, the shovel, and logged hit rates. |
| `RouteCatalog` (200), `RouteMenuNames` (74) | ADAPT | `auto/routes/RouteLibrary` | B | The M2- menu (section 7.6). |
| `RouteSet` (40) | ADAPT | **`auto/routes/RouteSet`** | B | SELF TIP, PARTNER TIP, NO TIP; the picker adds ADAPTIVE (Mode 1) in front. |
| `RouteShotGeometry` (61) | REPLACE | **`shot/LaunchPoint`**, `shot/MovingShotSolver` | B | The turret frees the robot heading; a shot pose is any pose inside the shot surface. |
| `RouteValidator` (578) | ADAPT | `auto/routes/RouteValidator` | B | 9 sections kept, 5 added (section 7.8). |
| `SelfTipRoutes` (485) | ADAPT | `RouteLibrary` M2-10, M2-11, M2-32, M2-05, M2-03 | B | |
| `StartPlacement` (306), `StartRobustness` (253), `StartRules` (192), `StartPoseSearch` (492) | ADAPT | **`auto/routes/StartPlacement`**, **`StartRobustness`**, **`StartRules`**, **`StartPoseSearch`** | B | G304 with the 452 mm cube. `StartPoseSearch` runs in JUnit and the booklet build only, never on the robot. |
| `StartShortcuts` (367) | REPLACE (drop for now) | | | Mode 1 may bring back start choice in M7. |
| `Step` (640), `StepKind` (19) | ADAPT | `auto/routes/Step`, `StepKind` | B | Merged with the skeleton's (adds LIFT and FLOWER_PULL); section 7.1. |
| `StraightPickup` (122) | ADAPT | **`auto/exec/CornerSweep`** | B | The GARDEN corner routine (section 8.4). |
| `TimingModel` (486) | ADAPT | `auto/plan/TimingModel` | B | Queen Bee numbers, measured values replace [est] (section 7.7). |
| `TipCameraPolicy` (80) | AS IS | `auto/exec/AutoSelector` arm checks | B | No Limelight: a partner-first-tip route is REFUSED; our later tip volleys WARN. |
| `TipModel` (211) | AS IS | **`game/TipModel`** | B | NECTAR-first volleys added. |
| `TipRules` (376) | ADAPT | **`game/SpillZone`**, `game/RuleGuards` (G409) | B | |

### 3.11 `logic/run/`

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `DriveCommand` (108) | ADAPT | **`drive/DriveRequest`** | B | MANUAL, FOLLOW, HOLD (ROBOT is dropped: the camera no longer steers the chassis). Still tracked by identity, reused object. |
| `FlowerSeat` (162) | ADAPT | `drive/DockController` | B | Per-axis braking seat and growing push kept (section 8.2). |
| `FlowerSlide` (92) | REPLACE (drop) | | | |
| `RouteExecutor` (2006) | ADAPT (split) | `auto/exec/TaskExecutor`, `QbCommands`, **`auto/exec/StepTasks`** | B; command trees I | One command per step kind (section 7.4); its rules kept word for word. |
| `RoutePicker` (498) | ADAPT | `auto/exec/AutoSelector` | B | Section 6.4. |
| `RunSettingsCheck` (131) | ADAPT | `config/ConfigCheck` (route-runner section) | B | |

### 3.12 `logic/shooting/`

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `AutoShootController` (1856) | ADAPT the frame, REPLACE the aim | `superstructure/AimMachine`, `FireMachine`, `shot/FireGate`, `teleop/Assists` (score) | B | States and refusals map to `FireReason` (section 10.1); chassis aiming replaced by turret and hood from the solver. |
| `BallGate` (153) | REPLACE | `superstructure/GateCrank` | B | "Open only when still" becomes the fire gate's motion caps. |
| `CameraServo` (166) | REPLACE (drop) | | | The camera-delay lesson lives in the solver's release prediction. |
| `Debounce` (51) | ADAPT | `math/HysteresisEdge` | B | Time debounce. |
| `FlywheelReady` (55) | REPLACE | `subsystems/Shooter` with Kinetic `atSpeedBand` | I | Band from the solver per ball type (section 10.2). |
| `ManualRules` (81) | ADAPT | `superstructure/Requests` priority | B | Jam beats shoot beats intake; reverse buttons work any time. |
| `ScoringPlanner` (694) | ADAPT | **`shot/ShotSpotPlanner`** | B | Picks where to stand or which lane to drive (section 8.5). |
| `ShotCounter` (139) | ADAPT | `superstructure/FireMachine` | B | S2 is the shot count; the wheel dip is a NECTAR cross-check. |
| `ShotGeometry` (80) | ADAPT | **`shot/LaunchPoint`** | B | Launch point from the turret angle, hood angle, and lift height. |
| `ShotTable` (89) | ADAPT | **`shot/CheckTable`** | B | Measured shots as a test fixture and the solver check; never the aim source. |

### 3.13 `logic/vision/`

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `CameraModel` (97) | ADAPT | **`localization/CameraChain`** | B | Camera pose per frame from turret angle and lift height at capture time; lens offset is the user's fixed 100 mm code constant (decision 8b), with the CAD's 95.0 mm shown only as a note; the mount calibration only checks it (`ARCHITECTURE.md` 13, 24 item 7). |
| `CameraSignFix` (35) | REPLACE (drop) | | | Camera no longer upside down; roll 90 deg handled by `CameraChain`. |
| `ClusterAnalyzer` (202), `ClusterView` (66), `HiveTracker` (243) | AS IS | **`game/HiveTracker`**, **`game/ClusterView`** | B | Numbers in section 9. Feeds `HiveModel`. |
| `NewFrameDetector` (149), `VisionFrame` (57) | AS IS | **`localization/FrameHealth`** | B | Statuses OK, NOT_CONNECTED, NO_RESULT, STALE, STALLED, WRONG_PIPELINE; stall after 400 ms. |
| `TagObservation` (56) | ADAPT | `io/LimelightInputs` (fixed arrays, up to 8 tags) | B | Merged with the skeleton's. |
| `TagPoseSolver` (304) | ADAPT | `localization/TagUpdate` | B | Per-cell solve kept, now from the moving camera pose. |
| `TipConfirmation` (148), `TipWait` (85) | AS IS | **`game/TipConfirmation`** | B | Steady 0.5 s rule kept. |

### 3.14 `opmodes/`, `pedro/`, `subsystems/`, and the Kinetic copy

| StarterBot | Fate | Queen Bee | Tag | What changes |
|---|---|---|---|---|
| `BioBuzzRobot` (988) | REPLACE | `opmodes/QbTeleOp` over `Robot` | B | Loop rules kept (section 5). |
| `HeadingStatus` (27) | ADAPT | `telemetry/DsScreen` | B | |
| `ManualMechanisms` (260) | ADAPT | EJECT goal and `Bindings` | B | |
| `ManualTeleOp` (386) | ADAPT | **`opmodes/QbManualTeleOp`** | B | `QbTeleOp` with MANUAL forced and fusion off; group "3 Backup". |
| `AutoRoutePicker` (449) | ADAPT | `opmodes/QbAuto` | B | `preselectTeleOp = "QB TeleOp"`. |
| `RobotCheckOpMode` (485) | ADAPT | `opmodes/QbRobotCheck` | B | |
| `ShooterTuner` (211) | ADAPT | `opmodes/tuning/QbShotCalibration` | I (Shot session) + B | Section 6.5. |
| `GateServoSetup` (139) | REPLACE | `opmodes/tuning/QbGateTuning` | B | The gate is now a continuous crank. |
| `LimelightDiagnostic` (149) | ADAPT | **`opmodes/tuning/QbLimelightCheck`** | I (Vision page) + B | Frame health and turret-aware pose; viewing on the Kinetic Vision page. |
| `PinpointLive` (70) | ADAPT | folded into `opmodes/QbPortCheck` (BUILD) | B | The pinned Device Tester watch reads only IMU, I2C distance, switch, and color sensors, so it cannot show the Pinpoint; `QbPortCheck` shows the live Pinpoint pose and status. |
| `PedroPoseLive` (51), `Test_Forward` (108), `Test_Strafe` (108) | REPLACE | Kinetic Drive Tuning (live pose, follow and validation tests) | I; more in 1.10.0 | Procedures name beta tests KB-30 and KB-31 and their goals, not today's page steps: the page is being redesigned for one person (SOLO-TESTING-SPEC), while `KineticAdapters.pedro` stays the same. |
| `pedro/Constants` (99) | ADAPT the shape, REPLACE every value | **`drive/PedroConstants`** | I (tuned on the Drive Tuning page) | CAD seeds pod offsets; the tuner wins (StarterBot lesson W6). |
| `pedro/Tuning` (48), `ForesightTuner` (1258), `MecanumTuner` (95), `PinpointTuner` (277), `Tests` (485) | REPLACE | Kinetic Drive Tuning, profile `pedro3`: its AutoTune bridge runs Pedro's own published tuning OpModes from the page (`INTEGRATION.md` 3(d); beta test KB-31; verified by Kinetic against SDK 12.0 and Pedro 3.0.1) | I | No copied tuner code. The bridge runs Pedro's tuners, so no Queen Bee fallback copy is needed. |
| `subsystems/Intake` (43), `Launcher` (270) | REPLACE | `subsystems/Intake`, `Shooter`, `Indexer` | B | |
| `subsystems/MecanumDrive` (183) | ADAPT | `drive/PedroBridge` LEGACY sticks-only fallback with `drive/MecanumMath` | B | |
| `com/kinetic/**` (Kinetic 1.8.3 copy) | REPLACE | pinned `lib/qb-prerelease` copy (commit de5542d, tree f6947a8, since 2026-12-14; 7128e3c at M0; `INTEGRATION.md` 2.4 and 2.5) | I | P6. |
| Team OpMode groups | ADAPT | "0 Competition" (QB TeleOp, QB Auto), "1 Start here" (00 QB Robot Check, QB Port Check), "3 Backup" (QB Manual TeleOp), "QB Tuning", "QB Beta", "Kinetic" (library OpModes) | B | Same group idea as the StarterBot. |

## 4. Skeleton class map (`code/QueenBee`, package `...teamcode.queenbee`)

`ARCHITECTURE.md` section 20 gives the package fates; this is the class-level map (`ARCHITECTURE.md` 25.1 takes it by
reference). Tests are in section 14.2. Where a class goes to a different home than section 20's short detail says,
this table is the authority, and section 20's wording is listed for update in the reconciliation report.

**Package fates against section 20.** Section 20 uses package words and this file uses class words. They map as
follows: KEEP = every class AS IS or ADAPT (the logic is kept, the home or units change); ADAPT = ported with changes;
REPLACE = a different class does the job; REBUILD = REPLACE (rebuilt on the IO pattern); "and" = a mix of both.

| Skeleton package | Section 20 | Class fates in this file | Agrees? |
|---|---|---|---|
| `config` | REPLACE and ADAPT | `Controls`, `HardwareNames`, `Port`, `PortDocs` REPLACE; `ModuleWiring`, `QueenBeeConstants` ADAPT; `Button` AS IS | Yes in the package word. Two details differ: section 20 says "`Button` and `Controls` become `Bindings`" (here `Button` stays `config/Button`, merged with the StarterBot copy, and only `Controls` becomes `Bindings`), and it lists `ModuleWiring` among the classes the generated `QbConfig` and `Ports` replace (here its rules 15 and 21 move into the `emit.py` rule check, so ADAPT) |
| `hardware` | ADAPT | all ADAPT | Yes |
| `kinetic` | REPLACE | `KineticBridge` REPLACE; `DashboardSetup` ADAPT into `KineticSetup` | Yes in substance (section 20 says the same idea moves); the word for `DashboardSetup` differs |
| `logic/auto` | KEEP and ADAPT | `AutoRoute`, `Step`, `StepKind`, `IntakeSource`, `RoutePicker` ADAPT; `AutoActions`, `RouteRunner` REPLACE; `RouteCatalog` keeps its role as `RouteLibrary`, its draft routes become `ReferenceRoutes` | Yes, with the `RouteCatalog` detail of C9 and C12 |
| `logic/control` | KEEP | `EdgeButton`, `SoftLimits` AS IS; `LedPattern` ADAPT; `Mode`, `ModeSelector` REPLACE | **No**: the modes change (C12), so the package is KEEP and REPLACE; `LedPattern` goes to `subsystems`, not `core` or `math` |
| `logic/drive` | KEEP | all ADAPT | Yes (KEEP = logic kept) |
| `logic/field` | KEEP and ADAPT | `Alliance` AS IS; the rest ADAPT | Yes |
| `logic/flower` | REPLACE | REPLACE (drop) | Yes |
| `logic/game` | KEEP | `BallType` AS IS; `MatchClock` ADAPT | Yes |
| `logic/geometry` | KEEP | ADAPT (merged with the StarterBot copies, mutable, SI) | Yes (KEEP = logic kept); section 20 could say "merged, mutable, SI" |
| `logic/indexer` | ADAPT | all ADAPT | Yes |
| `logic/intake`, `logic/lift` | KEEP and ADAPT | `VisorHeight` dropped (the visor retired with shovel v2); the rest ADAPT | Yes |
| `logic/sensing` | KEEP | all AS IS | Yes; `ColorClassifier`'s home is `subsystems/ColorClassifier`, not `subsystems/Indexer` |
| `logic/shooter` | REPLACE, keep pieces | `AimSolver`, `FlywheelController`, `ShotSelector`, `ShotTable` REPLACE; `DipDetector`, `FireControl`, `FlywheelSpeed` ADAPT | Yes; `FireControl` goes to `shot/FireGate` (section 20: into `FireMachine`) and `FlywheelSpeed` is kept |
| `logic/telemetry` | ADAPT | `ControlSheet`, `SnapshotPublisher`, `Topics` ADAPT; `RobotSnapshot`, `TelemetrySink` REPLACE | **No**: ADAPT and REPLACE (C12) |
| `logic/turret` | KEEP and ADAPT | `TurretWrap` AS IS; `TurretHoming`, `TurretStallWatch`, `TurretZero` ADAPT; `TurretController` REPLACE | Yes; `TurretStallWatch` goes to `TurretZero`'s stall and jump watch, not `TurretRehome` |
| `logic/vision` | KEEP and ADAPT | all ADAPT | Yes; the camera offset is no longer "open": the code constant is the user's fixed 100 mm (decision 8b), with the CAD's 95.0 mm shown only as a note (`ARCHITECTURE.md` 13, 24 item 7) |
| `subsystems`, `robot` | REBUILD | REPLACE (rebuild on IO) | Yes |
| `opmodes` | REBUILD | REPLACE | Yes |
| Tests (195 in 25 classes) | KEEP the logic tests | 13 keep, 3 retire (`FlowerToolTest`, `ShotTableTest`, `LiftHomingTest`), 9 adapt (14.2) | Yes |

| Skeleton class | Fate | New home | What changes |
|---|---|---|---|
| `config/Button` | AS IS | `config/Button` | Merged with the StarterBot copy (P8). |
| `config/Controls` | REPLACE | `config/Bindings` | POLLEN, NECTAR, FLOWER, MANUAL press modes are replaced by the section 6 layout. |
| `config/HardwareNames`, `Port`, `PortDocs` | REPLACE | `tools/qbdata/emit.py` writing `Ports`, `docs/ports.md`, robot config XML | The `PortDocsTest` idea stays: generated files must match the JSON. |
| `config/ModuleWiring` | ADAPT | rule check in `emit.py` plus the generated invariants test | Rules 15 and 21 (labeled disconnects at module edges). |
| `config/QueenBeeConstants` | ADAPT | `QbConfig` and `QbTuning` | Stale values fixed: mass cap 20.0 kg (not 17.1); Y pod offset -195 mm (not -168, CHANGING with R19 b). |
| `hardware/AxonServo` | ADAPT | **`io/hardware/AxonFeedback`** used by `CachedServo` IOs | Volts-to-degrees map from calibration [VERIFY]. |
| `hardware/Devices` | ADAPT | `io/hardware/HardwareParts` | Null-safe lookup plus one plain health line per missing device. |
| `hardware/Pads` | ADAPT | `io/hardware/GamepadIOHardware` | |
| `kinetic/KineticBridge` | REPLACE | direct `com.kinetic` calls | No reflection. |
| `kinetic/DashboardSetup` | ADAPT | `kinetic/KineticSetup` | |
| `logic/auto/AutoActions` | REPLACE | `auto/exec/QbCommands` | Named commands. |
| `logic/auto/AutoRoute`, `Step`, `StepKind`, `IntakeSource` | ADAPT | `auto/routes/*` | Merged into the StarterBot ports (P8); keeps LIFT and FLOWER_PULL. |
| `logic/auto/RouteCatalog` | REPLACE content, keep role | `RouteLibrary` (role); the 5 draft routes become the test fixture **`ReferenceRoutes`** | The draft routes (R1 two-tip and its cut-downs) are a sim benchmark for Mode 1 and a source of GARDEN-corner and FLOWER-seat poses; they are not in the Mode 2 menu (Q6 covers R1). |
| `logic/auto/RoutePicker` | ADAPT | `auto/exec/AutoSelector` | |
| `logic/auto/RouteRunner` | REPLACE | `auto/exec/TaskExecutor` | |
| `logic/control/EdgeButton` | AS IS | `core/EdgeButton` | Merged with the StarterBot `ButtonPress`. |
| `logic/control/LedPattern` | ADAPT | `subsystems/LedPattern` | Merged with the StarterBot `LightPattern`. |
| `logic/control/Mode`, `ModeSelector` | REPLACE | `teleop/TeleOpMode`, `teleop/ModePicker` | AUTO_SCORE, AIM_ASSIST, MANUAL; INIT holds (section 6.3). |
| `logic/control/SoftLimits` | AS IS | **`core/SoftLimits`** | Limits stay `final`, so a tune can never pass a printed stop. |
| `logic/drive/AccelLimiter` | ADAPT | `drive/AccelCaps` | Field-frame slew kept; new caps and lift key (section 8.1). |
| `logic/drive/GoToPose` | ADAPT | `drive/DriveToPose` | Approach angle plus straight-in radius. |
| `logic/drive/MecanumMath` | ADAPT | `drive/MecanumMath` | Real wheel positions, spin center 47.5 mm behind the origin. |
| `logic/drive/OdometryCorrection` | ADAPT | `localization/RangeLayer` and `PoseUncertainty` | |
| `logic/field/Alliance` | AS IS | `game/Alliance` | Merged (P8). |
| `logic/field/ContactAnchors` | ADAPT | `localization/ContactAnchors` | GARDEN corner and FLOWER dock anchors; the dock anchor moves to the shovel's frame stop. |
| `logic/field/FieldPoints` | ADAPT | `game/FieldGeometry` | Dock and park points recomputed for the shovel and 452 mm. |
| `logic/field/PoseDrift` | ADAPT | `localization/DriftMeter` (per-source residual stats, estimator decisions) | |
| `logic/field/WallRanging` | ADAPT | `localization/WallUpdate` | 25 deg cone, +/-30 mm gate, median of 3 to 5, clean ranges 253 and 280 mm. |
| `logic/flower/FlowerTool` | REPLACE (drop) | `superstructure/ShovelMachine` | Swing-rake retired. |
| `logic/game/BallType` | AS IS | `game/BallType` | |
| `logic/game/MatchClock` | ADAPT | `game/MatchClock` | G403 transition, G404 end, G410 at 60 s left plus 1.0 s margin [est]. |
| `logic/geometry/Angles`, `Point2`, `Pose2` | ADAPT | `math/*` | Merged (P8), mutable, SI. |
| `logic/indexer/BallCounter` | ADAPT | `game/BallQueue`, `superstructure/IndexMachine` | S2 is the count authority; S1 gives the type. |
| `logic/indexer/IndexerLogic` | ADAPT | `IndexMachine`, `subsystems/Indexer` | Gate jobs move to `GateCrank`. |
| `logic/indexer/PassMeter` | ADAPT | **`superstructure/PassMeter`** | Two touching balls make one long S1 pass: count 2 [TUNE pass length on the bench]. |
| `logic/indexer/PurgeCheck` | ADAPT | `IndexMachine` count re-anchor | Used when TeleOp starts with an unknown count (section 6.3). |
| `logic/intake/IntakeLogic` | ADAPT | `IndexMachine` (intake part), `subsystems/Intake` | |
| `logic/intake/VisorHeight` | DROP | none | The visor retired with shovel v2 (the GATE pose is the ball gate); its CH servo 4 and SPM 4 drive the indexer's escapement pads (`superstructure/Escapement`). |
| `logic/lift/LiftLogic` | ADAPT | `superstructure/LiftMachine` | No move in INIT; re-zero after START only. |
| `logic/sensing/ColorClassifier` | AS IS | **`subsystems/ColorClassifier`** | Thresholds [TUNE] on the bench. |
| `logic/sensing/HysteresisEdge`, `Median` | AS IS | `math/HysteresisEdge`, `math/Median` | |
| `logic/shooter/AimSolver` | REPLACE | `shot/MovingShotSolver` | |
| `logic/shooter/DipDetector` | ADAPT | `superstructure/FireMachine` | NECTAR dip cross-check. |
| `logic/shooter/FireControl` | ADAPT | `shot/FireGate` | First-blocking check becomes named reasons with a confidence. |
| `logic/shooter/FlywheelController` | REPLACE | Kinetic FLYWHEEL control in `subsystems/Shooter` (I) | Decision D2 A/B stays. |
| `logic/shooter/FlywheelSpeed` | ADAPT | **`subsystems/FlywheelSpeed`** | Windowed speed from positions, passed to Kinetic control as the measured velocity: `mechanismControl` `update(posTicks, velTicks, batteryV)` takes velocity in ticks per second (`INTEGRATION.md` 1.1; `ROADMAP.md` item 6; pinned `KineticMechanismControl.java` `update`), so the windowed speed goes in as `velTicks` in place of the hub's `getVelocity()`. 42 counts per main turn: 100 ms window resolves 14.3 rpm, 0.7% at 2,000 rpm. |
| `logic/shooter/ShotSelector`, `ShotTable` | REPLACE | `shot/ShotSurfaceLoader`; `shot/CheckTable` | |
| `logic/telemetry/ControlSheet` | ADAPT | `Bindings` outputs | |
| `logic/telemetry/RobotSnapshot`, `TelemetrySink` | REPLACE | `XxxInputs` plus `RobotState`; `KineticPort` | |
| `logic/telemetry/SnapshotPublisher`, `Topics` | ADAPT | `telemetry/Publisher`, `config/Topics` | |
| `logic/turret/TurretController` | REPLACE | Kinetic TURRET control in `subsystems/Turret` (I: `softLimits(-190, 190)`, not `continuous()`, which is only for a slip ring; `ROADMAP.md` Mechanisms row) | Page tuning for continuous servos is not planned, so tuning is BUILD in `QbTurretTuning` (gap G7, `KINETIC-PLAN.md` 0.1). |
| `logic/turret/TurretHoming` | ADAPT | `superstructure/TurretRehome` | After START only, when the zero is INVALID and nothing is firing: slow powered move to the -200 deg hard stop, stop recognized by Through Bore speed, re-zero, back off to -185 deg (decision A5, `ARCHITECTURE.md` 7.3). |
| `logic/turret/TurretStallWatch` | ADAPT | `superstructure/TurretZero` (stall and jump watch) | |
| `logic/turret/TurretWrap` | AS IS | **`subsystems/TurretWrap`** | +/-200 deg stops, +/-190 soft, +/-185 idle, taper to 90 deg/s within 30 deg. |
| `logic/turret/TurretZero` | ADAPT | `superstructure/TurretZero` | Offset-based, jump detection, static hand-off. |
| `logic/vision/LimelightGeometry` | ADAPT | `localization/CameraChain` | Lens offset from `QbConfig`: 100 mm (the user's fixed code constant, decision 8b), CAD 95.0 mm shown only as a note. |
| `logic/vision/LimelightTracker` | ADAPT | `localization/TagUpdate`, `FrameHealth` | |
| `logic/vision/PoseHistory` | ADAPT | `localization/OdomHistory`, `MechanismHistory` | |
| `logic/vision/TagBearingFix` | ADAPT | `localization/TagUpdate` (bearing-only path) | |
| `logic/vision/TagMap` | ADAPT | `game/TagMap` | Tag poses per tilt state from FieldLab measurements. |
| `logic/vision/TagObservation` | ADAPT | `io/LimelightInputs` | Merged (P8). |
| `subsystems/*Subsystem` (10 classes) | REPLACE (rebuild on IO) | `subsystems/Drive`, `Turret`, `Shooter`, `Lift`, `Indexer`, `Intake`, `Shovel` (was `FlowerToolSubsystem`), `WallSensors`, `Vision`, `Leds` | |
| `robot/QueenBee` (1254) | REPLACE | `Robot`, `RobotState`, `superstructure/Superstructure` | |
| `opmodes/QueenBeeTeleOp`, `QueenBeeAuto`, `QueenBeePortCheck` | REPLACE | `QbTeleOp`, `QbAuto`, `QbPortCheck` | `QbPortCheck` stays (BUILD): the pinned Device Tester watch reads only IMU, I2C distance, switch, and color sensors, so it cannot check the Pinpoint, the analog lasers, Axon feedback, or the Through Bore (`ARCHITECTURE.md` 20; pinned `core/TesterWatch.java`). |

## 5. Rules and features carried over

Each StarterBot rule worth keeping, where it lives in Queen Bee, and the test that holds it.

| # | Rule (StarterBot) | Queen Bee home | Test |
|---|---|---|---|
| F1 | `config/` and `logic/` import no SDK class. | `pure` packages | `ArchitectureTest` |
| F2 | Odometry is reset once at the INIT confirm and never rewritten; the camera moves only a correction. Amended 2026-12-14: the reset fires on the first still second after the confirm, and later gyro-only re-zeros before START (`recalibrateIMU`, `GyroGuard`, `LOCALIZATION.md` 6.6.1) are not position writes. | `QbLocalizer`, `OdometryIO`, `GyroGuard` | **`OdometryWrittenOnceTest`** (the fake IO counts position writes, `setPose` and `resetPosAndIMU`: exactly 1 per OpMode; `recalibrateIMU` is counted apart and is 0 after START outside the 6.6.7 recovery); `NoStrayGyroZeroTest` |
| F3 | One drive owner per loop; one automatic feature at a time; jam beats score beats park beats FLOWER beats collect; the TeleOp forced park (decision U2) beats all of them, and only the rule stops beat it (6.6). | `Requests`, `PedroBridge` | **`RequestPriorityTest`**, **`SingleDriveOwnerTest`** |
| F4 | Never shoot on a clock: a volley needs a camera-confirmed UP cell (steady 0.5 s) and a recent fix. | `FireGate`, `TipConfirmation` | `FireGateTest` (`UP_CELL_UNKNOWN`, `NO_RECENT_FIX`), `TipConfirmationTest` |
| F5 | At most 4 elements controlled, everywhere (intake, push, FLOWER; the FLOWER stack counts through contact). | `RuleGuards` G407, `IndexMachine`, `ShovelMachine` | `G407Test` (ported `CountSafetyTest` plus the shovel case) |
| F6 | Every assist refuses with a plain reason; the driver always gets the sticks back (hard push over 0.6 for 0.15 s, or release). | `Assists` | **`AssistTakeoverTest`** |
| F7 | Every number has a mark and a unit in its name; every one-setting INIT rule equals its Kinetic range. | `ConfigCheck`, `QbTuning` | **`KineticRangesMatchChecksTest`** (ported) |
| F8 | Docs, booklet, and pictures are generated from code and checked by tests. | `booklet/*` | golden tests (section 14.3) |
| F9 | Any precise move is tested on a realistic drive (lagging speed, pose a few loops old, stiction). | sim plant `RealisticDrive` | `DockControllerSimTest`, `CornerSweepSimTest`, `ParkAssistSimTest`, `RealisticDriveAuditTest` |
| F10 | A time or speed that is not measured is shown as one. | `TimingModel` ([est] flag per number), booklet | `TimingStatusTest` |
| F11 | Loop guard: an exception drops to sticks-only driving and a red flashing light. | `PhaseGuard`, `PedroBridge` LEGACY | `PhaseGuardTest` |
| F12 | The IMU read is skipped while aiming or feeding (to keep that loop short). Queen Bee: the paced IMU slot never shares a loop with a gate feed. | `I2cSchedule` | **`ImuSlotAvoidsFeedTest`** |
| F13 | The camera correction is frozen while park or FLOWER assist holds (the 2026-12-08 wander fix). | `PoseViews` (Pedro view slew rate 0 while `DockController` or the final park approach runs) | **`FrozenCorrectionTest`** |
| F14 | AUTO: a failed step is skipped with a PROBLEM line, the route still LEAVEs and PARKs, everything stops at 30 s; the flywheel pre-spins on the way. | `TaskExecutor`, `StepTasks` | `TaskExecutorTest`, `RealisticDriveAuditTest` |
| F15 | The AUTO end state is offered to TeleOp for 30 s. | `Handoff` | `HandoffTest` (expiry, alliance mismatch refused) |
| F16 | Competition mode is checked at every INIT; a Kinetic link line warns before matches. | `KineticSetup`, `DsScreen` | `CompetitionParityTest` |
| F17 | Trigger counts past 0.3; Menu+A and Menu+B assign gamepads, so no INIT pick uses A, B, or Menu. | `Bindings` | `BindingsTest` |
| F18 | Logitech MODE light swaps the D-pad and left stick (code cannot see it). | `PRE-MATCH.md` step, booklet checklist | `PreMatchScriptTest` (the step exists) |
| F19 | Field-centric "forward" is set by the View hold and the AUTO hand-off only (fix of the 90 deg error, W14). | `TeleOpDriveMixer` | `FieldCentricHeadingTest` |
| F20 | The picker refuses to arm on a route error, a camera route with no Limelight, or a Pinpoint not READY. Added 2026-12-14: or a `GYRO` check not passed (no override). | `AutoSelector` | `AutoSelectorArmTest` |
| F21 | (2026-12-14, from the StarterBot's `RouteExecutor` guards and the seven auto-spin patches, `research/auto-spin/patches/`; the team applies those to its own repo, Queen Bee ports the rules, not the diffs) START holds zero power until the odometry shows the start pose within 3 in and 5 deg, at most 0.5 s; 5 not-READY loops in a row stop the route, and so do 6 of the last 20 (patch 02); only a clean READY reading confirms the start pose; a NaN drive power becomes 0 (patch 06); the heading is cross-checked against the hub IMU (patch 04); the gyro zero waits for stillness (patch 01); an AUTO trace goes to the log (patch 05); the booklet says hands off before INIT (patch 07) | `StartAssert`, `OdometryGuard`, `HeadingCheck`, `GyroGuard`, `DriveOutputs`, `booklet/*` (`LOCALIZATION.md` 6.6) | `StartAssertTest`, `OdometryGuardTest`, `HeadingCheckTest`, `GyroGuardTest`, `DriveNanGuardTest`, `AutoSpinSimTest` |

## 6. Controls

### 6.1 Principles

- **Same layout as the StarterBot** (user decision). Every control the StarterBot's competition TeleOp (BioBuzzRobot)
  or its backup (Manual TeleOp) uses keeps its place and its kind of job. New jobs go only on controls the StarterBot
  leaves free after PLAY: D-pad left, D-pad right, left stick press, right stick press.
- **Holds, not toggles** (house rule) for every action. Two exceptions: Menu (field- or robot-centric), because the
  StarterBot has it [VERIFY with the user], and the gamepad 2 target picker's select presses (6.2.6, approved by the
  user on 2026-12-12); `BindingsTest` lists exactly these.
- **Gamepad 2 target picker** (6.2.6): the user also approved new jobs on free gamepad 2 controls beyond the four
  above (LB and RB on gamepad 2; RB is free there because intake and indexer are gamepad 1 only).
- **Intake and indexer on gamepad 1 only** (user decision 2026-12-12, a deliberate change from the StarterBot's
  "either pad" rows): RB COLLECT, Y indexer backward, A roller backward, and X gentle reverse are gamepad 1 only.
  B (flywheel backward) and D-pad up (hand shot) stay on either pad. Gamepad 2 then has only the target picker
  (LB previous, RB next) plus B and D-pad up.
- **Mode changes are deliberate holds** (1 s) so a brush cannot change them.
- `Bindings` is the only class that reads gamepads. One row per (OpMode, phase, mode, control) with: control, pad (1,
  2, or either), kind (hold, press, hold 1 s, axis), job, short label (12 characters or fewer), booklet text, and the
  StarterBot job it replaces. It generates the TeleOp mapping, `Kinetic.controls` labels (I: the
  `Kinetic.controls(...).driver(...)` and `.operator(...)` builder, `INTEGRATION.md` 1.1, SHIPPED Stable in
  `ROADMAP.md` Diagnostics), `docs/CONTROLS.md`, the booklet's controller pages, and the Driver Station help line.
  The final files name no per-mode label sets. The pinned `KineticControls.java` settles how to do it now: maps are
  named (`Kinetic.controls(name)`, cached per name, at most 32 maps of 64 bindings), `.opMode(name)` ties a map to an
  OpMode, a binding of the same gamepad and control replaces the earlier one, and `clear()` publishes an empty map. Each
  declaration builds its message, so it is done at INIT and on a mode change only, never per loop: on a mode change
  `KineticSetup` calls `clear()` on the "QB TeleOp" map and declares the new mode's rows (allocation is allowed then; the
  match loop never declares). How the Controllers page shows several maps for one OpMode is not said, so per-mode label
  sets stay a request (section 16).
- **Stick shaping** (research takeaway D4, priority A), in `TeleOpDriveMixer`, the same in every mode: radial deadband
  0.05 [TUNE] on the left stick (the magnitude, not each axis), rescaled to 0 to 1 past it, then squared with the
  direction kept; turn = sign x squared x 0.9 [TUNE]; turn halved while COLLECT (RB) is held [TUNE]. Skew compensation
  rotates the field-centric drive vector by minus (turn rate x `tau`), `tau` starting at 0.03 s [TUNE], fitted by the
  spin-and-translate test (drive straight while spinning; pick the `tau` with the least sideways drift). Known-answer
  JUnit: `StickShapingTest` (a 0.04 push gives 0; a full diagonal gives magnitude 1, not 1.41).

### 6.2 TeleOp after PLAY, button by button

Modes: **AUTO_SCORE** (default, the robot fires on its own when the fire gate passes), **AIM_ASSIST** (fallback, the
driver fires), **MANUAL** (backup, presets, the StarterBot Manual TeleOp layout). "Either" = gamepad 1 or 2.

| Control | Pad | Kind | StarterBot job (BioBuzzRobot / Manual TeleOp) | AUTO_SCORE | AIM_ASSIST | MANUAL |
|---|---|---|---|---|---|---|
| Left stick | 1 | axis | Drive, field-centric; hard push takes over | Same. Hard push (over 0.6 for 0.15 s) cancels any assist, except the forced park (6.2.7) | Same | Same |
| Right stick X | 1 | axis | Turn, right = clockwise | Same; the turret keeps aiming while the robot turns | Same | Same |
| RT | 1 | hold | Auto-score: drive to the scoring pose, aim, shoot until let go / Shoot | **Score assist:** drive to the best spot or lane (`ShotSpotPlanner`), the robot keeps firing on its own; release = driver drives | **Fire:** fire one ball per passing gate check while held | **Fire the preset** (StarterBot Manual RT): wheel and hood from the preset, turret at 0 deg (shoots out the back), feeds when at speed and the robot is still |
| LT | 1 | hold | FLOWER assist (line up, wiggle) / unused | **Element assist** at the nearest element (section 6.2.1): FLOWER pull, GARDEN corner sweep, or LOADING ZONE catch | Same | **Shovel by hand:** hold = DEPLOY and INSERT; when the robot is still for 0.3 s, DRAIN; release = RETRACT and STOW. Empty robot only; at a FLOWER only, never a floor scoop (shovel v2 poses [WAIT SHOVEL-SPEC-v2]) |
| LB | 1 | hold | Slow drive 40% | Same | Same | Same |
| RB | 1 | hold | Intake (roller and corner servos), either pad | **COLLECT** (gamepad 1 only, user decision 2026-12-12): intake and index; stops at 4 held (G407); opponent NECTAR rejected at the mouth (G408) | Same | Same |
| D-pad up | either | hold / press | Hand shot at 1125 ticks/s, no aim / speed +25 | **Hand shot:** turret to 0 deg, preset wheel and hood, feeds while held when at speed and still (under 3 in/s and 15 deg/s) | Same | **Press:** preset one step farther |
| D-pad down | 1 / either | hold / press | Park assist / speed -25 | **PARK** assist (lift down and shovel stowed first); from the forced park's takeover the robot parks itself (6.2.7) | Same | **Press:** preset one step nearer |
| D-pad left | 1 / either | (free) / press | Unused / speed reset | **HOLD FIRE** (hold): no auto-fire while held (decision 2) | Hold fire (vetoes RT) | **Press:** preset back to 39 in |
| D-pad right | 1 | (free) | Unused / unused | Unused (reserved) | Unused | **Lift up** while held (only under 0.3 m/s); release = down |
| Left stick press | 1 | (free) | Unused | Unused (reserved) | Unused | Unused |
| Right stick press | 1 | hold 1 s | Unused | **Switch to MANUAL** (one long rumble) | Switch to MANUAL | **Back to the INIT mode** (hold 1 s) |
| Y | 1 | hold | Feeder backward (jam); cancels auto-score | **Indexer backward** (jam); beats shooting; holds fire | Same | Same |
| B | either | hold | Flywheel backward (jam); cancels auto-score | **Flywheel backward** (jam, both rollers through the belt); brakes on release; holds fire | Same | Same |
| A | 1 | hold | Intake roller backward | **Roller backward** (ball out of the mouth) | Same | Same |
| X | 1 | hold | Corner servos backward | **Gentle reverse:** roller and vectoring wheels backward at 0.3 (pushes a pocket ball out; the vectoring wheels share the intake motor) | Same | Same |
| Menu | 1 | press | Field / robot-centric (1 buzz / 2 blips) | Same | Same | Same |
| View | 1 | hold 0.5 s | Set field heading (front away from you) | Same; only when no assist runs | Same | Same |
| View | 2 | hold 1 s | Unused (gamepad 1 only) | **Cancel the forced park** for this match, after 1:00 only (6.2.7; decision U2a [VERIFY with the user]) | Same | Same |
| Guide (Xbox) | | | Not used (SDK) | Not used | | |
| LB | 2 | press | Unused (gamepad 1 only) | **Target picker: previous target** (6.2.6) | Same | Unused (the pick is ignored) |
| RB | 2 | press | Intake (either pad) | **Target picker: next target** (6.2.6) | Same | Unused (the pick is ignored) |

Jam power cap: `UNJAM_MAX_POWER` 0.5 stays FINAL. FLOWER, PARK, and EJECT requests also hold fire (`ARCHITECTURE.md`
12).

**6.2.1 LT element assist.** The StarterBot's LT is "hold at a field element to work it" (a FLOWER). Queen Bee has three
elements worth an assist, so LT picks the nearest one that qualifies, in this order, and the Driver Station shows the
pick live (`LT: FLOWER red wall`) before the driver presses (decision P1, accepted 2026-12-12):

1. **FLOWER pull** (`ShovelMachine`, `DockController`): a FLOWER center within 36 in, the nose within 60 deg of it [est],
   robot holding 0 balls (G407 with the transitive stack), lift down, not refused by the webcam NECTAR check.
2. **GARDEN corner sweep** (`CornerSweep`): own GARDEN corner within 30 in [est], fewer than 4 held.
3. **LOADING ZONE catch** (`Assists`): inside the own LOADING ZONE approach box (front within 30 in of the alliance wall,
   inside the zone's y span), fewer than 4 held.
4. Otherwise: no assist; the line says `LT: nothing near`, one long rumble on press.

If the user prefers "LT = FLOWER only" (as `ARCHITECTURE.md` 10.1 has it), rows 2 and 3 move to Mode 1 tasks only.

**6.2.2 Scoring fallback ladder** (research takeaway D7, priority A). The drivers can always step down one level, on
the same buttons as above, and every shot logs its level (`ShotRecord.level`, topic `Shot/Level`, the booklet's shot
review):

This is the one ladder (`AUTO-PLANNER.md` 17.1 and `ARCHITECTURE.md` 12 point here). **`NO_RECENT_FIX` stays on
every level** (user decision 13: no fix within `FIX_MAX_AGE_S`, no shot; `SHOT-PHYSICS.md` 12.4); a level changes how
the robot aims, never whether it needs a fix.

| Level | How | When |
|---|---|---|
| 1 | AUTO_SCORE, RT: auto-score with a fresh fix (F4) | Normal |
| 2 | AIM_ASSIST, RT: **camera-relative aim** (`CameraRelativeAim`) on our HIVE's tags; it needs those tags in view, which is itself a fresh fix | The fused pose is doubtful but the target's tags are in view |
| 3 | **At known spot:** the robot is pushed against a contact-anchor station (GARDEN corner, FLOWER dock stop, LOADING ZONE wall; `ContactAnchors`) and the driver holds left stick press 0.5 s; the solver's pose view (never odometry, F2) snaps to that station's pose for the next volley. It still **refuses without a recent fix** (`NO_RECENT_FIX`); whether this level may ever shoot without one is README question A27 | The pose is doubtful and a fix is recent |
| 4 | Hand shot (D-pad up): turret at 0 deg, preset wheel and hood; it **still needs a recent fix** (user decision 13; README A12 asks about an exception) | Everything else failed |

The left stick press for level 3 uses a free control from 6.1 [VERIFY with the user].

**6.2.3 Heading hold** (research takeaway D5, priority B). An INIT setting (`QbTuning.Drive.HEADING_HOLD`, shown on the
Driver Station; off until drivers try it): when the turn stick has been inside its deadband for 0.2 s [TUNE], the
Pinpoint heading is latched (254's latch) and held with a P term [TUNE]; any turn input clears the latch. Holding
D-pad right in AUTO_SCORE or AIM_ASSIST turns to the nearest 90 deg and holds it [VERIFY with the user: uses the
reserved D-pad right].

**6.2.4 Intake seek** (research takeaway D9, priority B). An INIT setting (`QbTuning.Assist.INTAKE_SEEK`, off by
default [VERIFY with the user]): while RB (COLLECT) is held, the left stick's direction sets the heading the intake
faces and its size sets the speed along the intake axis, so the robot drives mouth-first; any right stick input
takes the turn back.

**6.2.5 Early requests** (research takeaway D10, priority B). A request whose precondition is not met yet (dock with the
lift still moving, lift move while too fast, a mode change during a volley) is kept for 1.0 s [TUNE] (254 uses 3 s).
It runs as soon as the precondition passes; if the window ends first, it is dropped with one short rumble and line 6
names it (`dropped: dock, lift moving`). `Requests` holds at most one waiting request per kind; `EarlyRequestTest`
checks both paths.

**6.2.6 Target picker on gamepad 2** (research takeaway D11, priority B; **on, user decision 2026-12-12**). Gamepad 2
steps a short target list with two presses: LB = previous, RB = next (user decision 2026-12-12; gamepad 2's RB is
free because intake and indexer controls are on gamepad 1 only, 6.1). The list is the score spot or lane for each CELL,
each FLOWER, and park. Each change gives gamepad 2 one blip, and Driver Station line 5 shows the pick
(`PICK: CELL 2 lane`) in place of the `LT:` line. RT, LT, or D-pad down then runs the drive plus mechanism sequence for
the picked target instead of the chooser's pick (`ShotSpotChooser`, the LT element pick of 6.2.1, `ParkSpotSearch`);
a press whose job does not match the pick (LT with a CELL picked) runs that button's normal job. The pick clears when
the action it started ends, or after 10 s unused [TUNE]. The user approved both exceptions: these new jobs on free
gamepad 2 controls beyond the four of 6.1, and the select press as a second exception to "holds, not toggles" (a press
sets a pick that stays). With nothing picked, gamepad 1 alone works exactly as before. AUTO_SCORE and AIM_ASSIST
only; MANUAL ignores the pick. Every rule stop, the fix check, and the jam holds apply as for the button's own job
(6.6). Tests: **`TargetPickerTest`** (step order, wrap, the 10 s clear, clear on action end, a mismatched press runs
its normal job, MANUAL ignores it).

**6.2.7 Endgame cue and forced park** (decision U2, the user, 2026-12-12: "park time is cue at start of endgame with
LEDs and then forced park (can override driver controls to ensure park points)"). At 1:00 left the LED flashes white
for 2 s (6.7) and Driver Station line 6 shows `ENDGAME: auto park at 0:0X`. Three seconds [TUNE] before the latest
safe park start, two short rumbles and an azure fast LED give the PARK NOW cue; at that start the robot takes over:
lift down, shovel stowed, drive to a free park spot, and hold there at rest until 0:00 (`AUTO-PLANNER.md` 12.3). From
the takeover to 0:00 the sticks, RT, LT, D-pad down, and the target picker's presses do nothing (a gamepad 2 park pick
made earlier is used if that spot is free); HOLD FIRE, the jam holds (Y, B), and the reverse buttons (A, X) still
work, and once parked the robot may fire from the spot in AUTO_SCORE until the fire cut. It runs in all three TeleOp
modes while `Position: KNOWN`; otherwise, or with the pit switch `DISABLE_FORCED_PARK`, it is the cue only. **The one
way out** (decision U2a [VERIFY with the user]): gamepad 2 View held 1 s after 1:00 cancels the forced park for the
rest of the match (one long rumble on both pads, logged, line `AUTO PARK cancelled`); the PARK NOW cue still fires.
Gamepad 2 View is free (the StarterBot uses View on gamepad 1 only), and a 1 s hold on the second pad cannot happen
while the driver fights the sticks. Tests: **`ForcedParkTest`** (`AUTO-PLANNER.md` 21), `RequestPriorityTest` (6.6
row 2), `BindingsTest`.

### 6.3 TeleOp INIT (QB TeleOp, gamepad 1)

| Control | Kind | Job | From |
|---|---|---|---|
| D-pad left / right | press | Alliance RED / BLUE (the gamepad light shows it) | StarterBot, same |
| RT | press | Next start pose: NONE, AUTO, START PLACE | StarterBot, same |
| Y | hold 1 s | Mode AUTO_SCORE | new (decision 3) |
| X | hold 1 s | Mode AIM_ASSIST | new (decision 3) |
| LB | hold 1 s | Mode MANUAL | new (decision 3) |
| D-pad up / down | press | Ball count +1 / -1, only when no fresh AUTO hand-off | skeleton |
| Right stick press | hold 1 s | Turret on its ZERO stop: store the zero (only when the hand-off has no valid zero) | new (`TurretZero`) |

A, B, and Menu are never used in INIT (F17). The mode is shown on the top Driver Station line and by rumble (1 blip
AUTO_SCORE, 2 AIM_ASSIST, 1 long MANUAL). Default: AUTO_SCORE.

**Unknown ball count.** With no fresh hand-off and no driver entry, the count is UNKNOWN. UNKNOWN acts as 4 for G407
(the intake refuses), shooting still works (S2 shows a staged ball), and the count becomes known after the purge check:
the indexer runs forward with the gate closed for 1.0 s [TUNE] and S2 stays clear (count 0), or after the first volley
empties the robot.

### 6.4 AUTO INIT (QB Auto, `AutoSelector`, gamepad 1)

The StarterBot picker keys stay; Mode 1 is a fourth set.

| Control | Kind | Job |
|---|---|---|
| LB / RB | press | Previous / next set: **ADAPTIVE (Mode 1)**, SELF TIP, PARTNER TIP, NO TIP |
| D-pad up / down | press | Previous / next route in the set (ADAPTIVE: previous / next start spot) |
| D-pad left / right | press | RED / BLUE |
| Y | press | Options page on / off: partner preset, task switches (GARDEN, FLOWER, second volley), PARK or HIDE end. On the options page D-pad up / down moves the cursor and D-pad left / right changes the value |
| Right stick press | hold 1 s | Turret on its ZERO stop: store the zero (`TurretZero` HandSet to Valid). This is also the INIT confirm that arms the Pinpoint gyro zero, taken on the first still second after it (`LOCALIZATION.md` 6.6.1); hold it again after anyone touches the robot |
| X | hold 1 s | Show the route's checker lines (WARN and ERROR), scroll with D-pad up / down |
| Left stick press | hold 1 s | Override a failed `PLACED` check (`ARCHITECTURE.md` 7.1): arm anyway, logged with the offset shown |

The screen shows: alliance, set, route or start spot, partner preset, the route hash and "APK" (or "SD, refused" under
`MATCH_LOCK`), Pinpoint state (with its firmware and CRC state, added 2026-12-14), the `Gyro` line (`LOCALIZATION.md`
6.6.1: `OK, drift 0.02 deg/s`, `waiting for still`, `zeroing`, or `DRIFTING ... REFUSED`), Limelight state, turret zero state, `DISABLE_` flags in red, and "ARMED" or the refusal.
Arm refusals: route ERROR; partner-first-tip route with no Limelight (WARN for our own later tip volleys); Pinpoint not
READY; `GYRO` not OK, or the Pinpoint settings not read back right (2026-12-14, no override); turret zero not confirmed; route hash mismatch under `MATCH_LOCK`; `legs.bin` hash mismatch (Mode 1 refuses,
the screen suggests the matching Mode 2 route); a failed `PLACED` check until it passes or the override above. Mode 1
also waits for `PLAN_STABLE`, and `BATTERY_REST` is a WARNING line only (`ARCHITECTURE.md` 7.1).

### 6.5 Robot Check and tuning OpModes

| OpMode | Declared keys (its exempt set) | Stops |
|---|---|---|
| 00 QB Robot Check | A yes / start / next; Y skip (not the safety step); D-pad left repeat (was X); RS finish the gamepad step; D-pad up / down scroll the summary. B means "no" and also stops every motor. 0.4 s lockout after each screen. | X, B, BACK; any other button |
| QB Shot Calibration (from Shooter Tuner; labels as `SHOT-PHYSICS.md` 15) | A = in; D-pad up / down / left / right = miss long / short / left / right; LB held + D-pad up / down = wheel +/-20 rpm main [TUNE], LB held + D-pad right / left = hood +/-0.5 deg; LT held = 5x steps; RT held = flywheel on; RB = ball type POLLEN or NECTAR; left stick press = feed one ball; Y = record the row (`ShotRecord`); right stick press = clear the last row | X, B, BACK; any undeclared button (START, for example) |
| QB Gate Tuning (replaces Gate Servo Setup) | A = one crank turn at the tuned rate; Y = slow quarter turn (to mark phase); D-pad right = three timed turns (servo rate from S2 edges with balls); LB = short indexer reverse (was X); D-pad up / down rate +/-0.02 | X, B, BACK; any other button |
| QB Turret Tuning (BUILD, gap G7) | D-pad right / left = step +30 / -30 deg; Y = sweep -170 to +170 deg; A = confirm each move; power clamp 0.6; on blocks | X, B, BACK; any other button |
| QB Shovel Tuning | D-pad up / down steps the selected shovel v2 pose (step size and limits [WAIT SHOVEL-SPEC-v2], `ARCHITECTURE.md` 10.2; the v1 tilt clamp of 4 deg to `DRAIN_TILT_MAX_DEG` is retired); A = STOW or INSERT; Y = DRAIN | X, B, BACK; any other button |
| `QbBeta_*` (KB tests, under `BetaGuard`) | A only (confirm) | X, B, BACK, and every other button, LB or RB alone included |

**The one button rule** (`ARCHITECTURE.md` 14.1; every OpMode in this table, through `BetaPrompts`, section 11.1): in
INIT, **A confirms** each prompt. During a run, **X, B, and BACK on either gamepad always stop** every output the same
loop. **Any other button also stops** unless it is one of the OpMode's declared keys above; A is in every exempt set
and never stops. No exempt set holds X, B, or BACK, which is why Robot Check's repeat moved to D-pad left, Gate
Tuning's reverse to LB, and Shot Calibration's "clear the last row" to the right stick press. LB+RB together has no
meaning and never starts anything (it is Kinetic's gamepad-remote start chord on Kinetic's own pages). X matches
Phase A's remote stop and B and BACK match Phase C's, so a person learns one set.

### 6.6 Priority and overrides (one table, `Requests`)

1. Fault stops and rule stops (G403 transition, G404 end, EH_LOST) beat everything, the forced park included.
2. **Forced park** (decision U2, 2026-12-12; from its takeover to 0:00, `AUTO-PLANNER.md` 12.3) owns the drive, the
   lift, and the shovel: it beats the sticks (no hard-push takeover), RT's drive, LT, D-pad down, and the target
   picker's drives. Jam handling, the jam holds (Y, B), and the reverse buttons (A, X) keep working, because they never
   drive. Only the U2a cancel (gamepad 2 View hold 1 s, 6.2.7) ends it early.
3. Jam (Y, B) beats SCORE; SCORE beats PARK; PARK beats FLOWER; FLOWER beats COLLECT (`ARCHITECTURE.md` 10.1).
4. **Turret re-home** (decision A5, `ARCHITECTURE.md` 7.3) owns only the turret. It starts only when no volley runs and
   no shot is pending, and every shot is refused (`ZERO_INVALID`) while it waits or runs; nothing else waits for it.
5. A and X (reverse) work any time, as in the StarterBot.
6. A hard stick push beats any drive assist except the forced park; the driver drives robot-centric until the assist
   button is released (StarterBot rule).
7. HOLD FIRE, FLOWER, PARK (while driving; a robot parked by the forced park may fire from its spot), and EJECT all
   hold fire.
8. The scoring ladder (6.2.2) never skips a rule stop or the fix check: every level keeps `NO_RECENT_FIX`, G403,
   G404, G407, the jam holds, and HOLD FIRE; levels 2 and 3 change only the aim source and the pose view.

### 6.7 Feedback

**Rumble** (StarterBot values kept): started 60 ms, arrived 100 ms, done 2 blips, fault 500 ms; mode change as in 6.3.
Added by research takeaway D8 (priority A):

| Rumble | Meaning | From |
|---|---|---|
| 3 short | Requested but not arrived in 0.7 s [TUNE] (score, dock, park) | 1678 |
| 1 long every 1 s while held | Holding intake (RB) while full: 4 held, G407 | 254 |
| 5 blips, 1 per second | Countdown to the G410 NECTAR unlock (60 s left) and to the match end | 6328 |
| 2 short | PARK NOW: the forced park takes over in 3 s [TUNE] (6.2.7) | new (decision U2) |
| 1 of 300 ms | The forced park took over: sticks off until 0:00 | new (decision U2) |
| 1 short | An early request was dropped (6.2.5) | 254 |

**Light** (goBILDA RGB, `Leds`, first match wins; flashes 4 Hz fast and 1 Hz slow [TUNE], at most 4 changes in any
1 s window, under the R202 5 Hz line):

| # | Light | Meaning | From |
|---|---|---|---|
| 1 | red, fast | Loop error, sticks only, or FATAL | StarterBot |
| 2 | red and orange, alternating 1 Hz | Expansion Hub lost | new (`ARCHITECTURE.md` 7.2 "red-amber") |
| 3 | white, fast, for 2 s | Endgame start (1:00 left): the forced park is armed (6.2.7) | new (decision U2) |
| 4 | azure, fast | PARK NOW: the forced park takes over in 3 s or less; or the forced park is unavailable (position unknown: park by hand) | new (decision U2; was the PARK NOW flash) |
| 5 | white, slow | First 5 s after 100 s (last 20 s): go park | StarterBot (end-game alert) |
| 6 | orange, slow | Turret zero INVALID or turret re-homing (no turret shots) | new (`ARCHITECTURE.md` "amber" = goBILDA orange; decision A5) |
| 7 | green, fast | Firing (`FireMachine` FEED_ONE) | StarterBot |
| 8 | green, solid | Shot ready (gate passes) | new |
| 9 | yellow, slow | Score asked but refused (the Driver Station names the reason) | StarterBot "aiming" |
| 10 | violet | FLOWER assist or pull | StarterBot |
| 11 | sage | Collecting (GARDEN, corner, LOADING ZONE) | StarterBot (AUTO intake) |
| 12 | azure solid / slow | Parked / driving to park (the assist or the forced park) | StarterBot |
| 13 | white, slow | End game after the alert | StarterBot |
| 14 | orange, solid | Field position unknown (assists refuse) | StarterBot |
| 15 | alliance color | Ready | StarterBot |

**Driver Station** (`DsScreen`, 5 Hz, one reused `StringBuilder`): line 1 mode, alliance, phase, time left; line 2
balls in physical order (`P N ? .`) and count; line 3 `SHOT: READY` or the first `FireReason` with advice; line 4
`Position: KNOWN` or `UNKNOWN`, fix age; line 5 `LT: <element>`, or `PICK: <target>` while a gamepad 2 pick is set
(6.2.6); line 6 the newest alert. The StarterBot's sticks line
and heading status move here.

### 6.8 Tests for the controls

- **`ControlsCarryOverTest`**: a frozen copy of the StarterBot table (`test/resources/starterbot-controls-f3ea8e6.json`,
  generated once from `Controls.java` and `ControllerBindings.java`) is checked against `Bindings`: every StarterBot
  control has a row with the same place and kind of job; any new job uses only D-pad left, D-pad right, LS press, or RS
  press, or (the target picker, 6.2.6, and the forced-park cancel, 6.2.7) a gamepad 2 control the StarterBot leaves
  free; changed rows carry a reason.
- `BindingsTest`: no control has two jobs in one (OpMode, phase, mode); every action is a hold (Menu and the two
  target picker presses are the listed exceptions); A, B, and Menu unused in INIT; labels 12 characters or fewer.
- **`BindingsKineticLabelsTest`** (ported `ControlLabelsTest`): the `Kinetic.controls` labels equal the table.
- **`ControlsDocsTest`** (ported): `docs/CONTROLS.md` matches the generated file.
- `AssistTakeoverTest` (a hard push cancels every assist but the forced park), `RequestPriorityTest` (section 5; the
  six rows of 6.6, the forced park and the re-home rows included), **`LedPatternTest`** (priority order; at most 4
  changes in any 1 s window over a 158 s sim match; the endgame cue at 1:00 and the PARK NOW flash on time).
- **`ForcedParkTest`** (`AUTO-PLANNER.md` 21): the cue times, the takeover, the sticks ignored, the cancel, re-target,
  and at rest by 0:00.

## 7. The route library (Mode 2)

### 7.1 Data model

- `Route`: id, menu number, title, set (`RouteSet`), `FirstTip` (SELF, PARTNER, NONE), start (`RoutePose`, inches,
  RED frame), steps, end kind (PARK or HIDE), and the StarterBot route it came from.
- `Step` kinds (`StepKind`): START, DRIVE (one `RouteLeg`), COLLECT (`IntakeSource`, target count, give-up time),
  SHOOT (count, `ShootTarget` UP or a fixed side, `endBy`), WAIT, WAIT_FOR_TIP (camera only, give-up time),
  FLOWER_PULL (which FLOWER), LIFT (UP or DOWN), PARK. LEAVE is checked, not a step.
- `RouteLeg` (from `DrivePath`): line or Bezier with one or two via points; `HeadingMode` TANGENT, REVERSE_TANGENT,
  LINEAR, CONSTANT, FACE_POINT; speed scale; `LegStop` GENTLE or QUICK; `allowUnderHive`; rotation targets; speed zones;
  events SPIN_UP, INTAKE_ON, INTAKE_OFF, plus Queen Bee events PRE_AIM (turret tracks the up cell along the leg),
  SHOOT_ON_MOVE (fire window as a fraction of the leg, for example 0.6 to 1.0), LIFT_UP, LIFT_DOWN.
- Builder methods kept: `driveConstant`, `driveLinear`, `driveTangent`, `driveReverseTangent`, `driveFacing`,
  `driveBackFacing`, `.via()`, `.speed()`, `.allowUnderHive()`, `.gentleStop()`, `.quickStop()`, `.rotationTarget()`,
  `.backTowards()`, `.speedZone()`, `.event()`, `.label()`, `.note()`.
- Every route lists its lift state per leg (DOWN unless a LIFT step says UP), so `AccelCaps` and the validator use the
  right cap.

### 7.2 Frames, the alliance flip, and re-posing for Queen Bee

- **Field frame** (unchanged from the StarterBot and Pedro): inches from the red alliance wall and audience wall corner,
  +x toward blue, +y away from the audience, heading 0 = +x, counter-clockwise positive. Field size **S = `field.size`**
  (144 in nominal, Competition Manual TU13 9.2; [MEASURE]). The corner is at the walls' inside faces; a field-center
  frame converts with `in = (mm + S_mm/2) / 25.4`, and Kinetic's `pedro` frame has the same corner and axes (`INTEGRATION.md` 4.1). `INTEGRATION.md` 4 writes Kinetic's `ftc` conversion with a 72 in center
  (a nominal 144 in field), but the pinned `KineticFrames.toPedro("ftc", S, ...)` uses S / 2, the app takes S from
  the project's `fieldSizeIn` (S in Queen Bee's project), and this field's center is at S / 2, so
  every Kinetic-to-team conversion goes through `FieldFrames` with S, never a 72 in constant (`ARCHITECTURE.md` 12). Tile seams sit at S / 2 + P k, k = -3 to 3,
  P = `field.tilePitch` (24 in nominal, 9.2; [MEASURE]), so `TileGrid` counts from the center; on a measured field the
  edge tiles may stop short of the walls.
- **BLUE by a half turn** (`RouteFlip`): `(x, y, h)` to `(S - x, S - y, h + 180 deg)`, for every pose, via point,
  rotation target, and FACE_POINT target. `RouteFlipTest` checks known answers and that flipping twice is the identity.
- **Pose reference.** StarterBot poses are its turn center, with extents front 9.744, rear 8.228, left and right 8.996 in.
  Queen Bee poses are its robot origin at the footprint center, extents **e = 226 mm = 8.898 in** on all four sides.
- **Wall-anchored poses are re-derived, not copied.** The StarterBot writes starts and wall stops through helpers
  (`FRONT_ON_WALL_IN`, edge-on-seam words). Queen Bee ports the helpers as `WallAnchors`:
  - front, back, or side on a wall at coordinate W (facing it): robot coordinate = W -/+ (e + 0.05 in);
  - an edge on a tile seam at coordinate s: robot coordinate = s +/- e;
  - "centered on tile T": `TileGrid.centerX(T)` or `centerY(T)`.
  So each ported start keeps its words ("C1, front on the audience wall, centered") and gets Queen Bee numbers. Example:
  C1 front on the audience wall facing it: `y = 0 + 8.898 + 0.05 = 8.948 in`, heading -90 deg.
- **Mid-field poses** (shot spots, holds, lineups) keep the StarterBot pose as the first version, then
  `ShotSpotPlanner` may move a shot spot inside a 6 in box [est] in M6, with the change recorded in the route's note.
- **Headings are kept** where the StarterBot pointed its back at the cell: on Queen Bee the turret's 0 deg shoots out the
  back (the Limelight looks along -x at turret 0), so these routes aim near turret 0, far from the +/-190 deg soft limits.

### 7.3 Legs to Pedro (one converter)

Each `RouteLeg` becomes a Kinetic cubic path, then goes through the same `KineticToPedro` converter Mode 1 uses
(B, request G3: the final `ROADMAP.md` plans no Kinetic-to-Pedro converter):

- Line `P0 -> P3`: `C1 = P0 + (P3 - P0) / 3`, `C2 = P0 + 2 (P3 - P0) / 3`.
- One via point Q (quadratic): exact degree elevation, `C1 = P0 + (2/3)(Q - P0)`, `C2 = P3 + (2/3)(Q - P3)`.
- Two via points: already cubic.
- Heading modes pass straight to Pedro's interpolators (same names); rotation targets become Pedro heading
  interpolation breakpoints [VERIFY the Pedro 3 heading API: not a Kinetic question].
- `PedroChains` builds the chains for the chosen route only, at INIT (allocation allowed there).
- Legs can be exported as `.kpath` files (`gradle exportKpaths`) so the Kinetic Auto Builder shows them (INTEGRATE
  `KineticPath`, SHIPPED Stable in `ROADMAP.md`; Auto Builder files are in inches, degrees, and seconds and in the
  project's `pedro` frame, `INTEGRATION.md` 4.1; beta test KB-55). The round-trip test reads them back with
  `KineticPath.parse(json)` (`ARCHITECTURE.md` 14; pinned `auto/KineticPath.java`, which also has
  `parse(json, fileName, warnings)` for the warning list).
  The exporter converts radians to degrees at the file edge only. Under `MATCH_LOCK` only the APK copy is used; the
  picker refuses a route whose hash differs from the committed one.
- **`LegConversionTest`**: the elevation equations are exact (sampled points equal to 1e-9 in); the Pedro chain shape is
  within 0.25 in of the `RouteLeg` at 100 samples [est]; BLUE conversion equals the flip of RED.

### 7.4 How a step runs (`TaskExecutor`, `StepTasks`)

Each step kind becomes one command tree (`KineticCommands` sequence, race, deadline, waitUntil) ticked in loop step 7;
the same commands are Mode 1's tasks. (I: `KineticCommands` is SHIPPED Stable and has no select or defer,
`INTEGRATION.md` 5; `KineticCommands.setClock` lets the sim drive time, `ROADMAP.md` item 15.) With no select, a step
whose next command depends on a live choice makes that choice in `StepTasks` before it builds the tree. The pinned
`auto/KineticCommands.java` names are `sequential`, `parallel`, `race`, `deadline(deadline, others...)` (the first
argument is the deadline), `waitSeconds`, `waitUntil`, `runUntil`, `instant`, `run`, `startEnd`, `named`, and `safe`
(the same group kinds as `KGroupType` in `protocol.ts`, `INTEGRATION.md` 3(c)). Whether a tree allocates per tick is still open (question K4 in
`kinetic-requests.md`); the loop budget test measures it.

| Step | Command (leaves set a goal and wait on a measured condition) | Timeout | On timeout |
|---|---|---|---|
| DRIVE | Pedro follows the chain; ends at the arrive check (1.5 in, 6 in/s; gentle 3 in/s; turn done 4 deg) | leg time x 1.5 + 1.0 s [est] | PROBLEM line; next step from where the robot is |
| COLLECT | COLLECT goal plus the source's drive (`CornerSweep`, a floor sweep, or the LOADING ZONE catch); ends at the target count by S2 | give-up time | Keep what is held |
| SHOOT | SCORE goal until the count is fired (S2 edges) or held is 0 | per ball 1.5 x nominal gate turn + 1.0 s recovery; step `endBy` | Skip; the balls stay held |
| WAIT_FOR_TIP | `TipConfirmation`: the expected cell seen UP and steady 0.5 s | give-up time from 7.7 | No volley into that cell (F4); go on |
| FLOWER_PULL | `DockController` then `ShovelMachine` INSERT, DRAIN, RETRACT; robot must hold 0 | 6.0 s [est] | Retract, back off, PROBLEM |
| LIFT | `LiftMachine` UP or DOWN, robot under 0.3 m/s | 1.0 s | Lift down, go on |
| PARK | DRIVE to the park spot, then hold until 30 s | none | |

Global rules (F14): a hard stop at 30 s; at `t_end = 30 - margin - t_park` [est] the executor drops remaining steps and
parks; pre-spin on SPIN_UP events and on drives to a SHOOT step.

### 7.5 First-tip policy and expected points

Changed in the 2026-12-11 fix pass to match `AUTO-PLANNER.md` 14.1 and 15 and `ARCHITECTURE.md` 11.3 (one policy,
one menu, one id scheme).

- **Mode 2 fires all 4 pre-loads** in its first volley (the StarterBot's rule, kept). The fire gate still refuses a
  ball while the CELL is tipping (`HIVE_TIPPING`), so a 4th ball that would land in a tipping CELL waits and is fired
  at the next up CELL or banked. **Mode 1** (the planner) may choose 3 or 4 per match from its own values
  (`AUTO-PLANNER.md` 14.1); that choice is not a Mode 2 rule.
- The chance of the first tip is the same as the StarterBot's (3 hits needed, up to 4 shots):
  `P_tip = sum over j = k..n of C(n, j) p^j (1 - p)^(n - j)` with k = 3, n = 4.
  Known answers (ported `ExpectedPointsTest`): p = 0.6 gives 0.4752; p = 0.8 gives 0.8192.
- Expected own AUTO points: `E = 3 P_leave + 5 P_park + 20 P_tip1 + 20 P_tip2`. `p` is 0.6 until `ShotRecord` logs give
  a measured hit rate per ball type and range band.

### 7.6 The Mode 2 menu

The menu, its order, its steps, and its points are `AUTO-PLANNER.md` 15.1 (the one source). Ids keep the StarterBot
numbers with an `M2-` prefix: **M2-10, M2-11, M2-32, M2-05, M2-03, M2-18, M2-12, M2-28, M2-26, M2-30, M2-31** (port
order from `ARCHITECTURE.md` 11.3). M2-30 and M2-31 are the StarterBot's partner-timed routes 30 and 31, ported as
generic routes with the partner timing as INIT data and no team named. The earlier Q1 to Q14 table of this file is
withdrawn.

Routes with a FLOWER tail (M2-32, M2-12, M2-30, M2-31) lose that tail when `FLOWER_PULL_ENABLED` is off or the shovel
bench gate is not yet recorded (the flag is on by default since 2026-12-12, `ARCHITECTURE.md` 10.4): the route then parks after
its last volley, and `AutoSelector` and the booklet mark it "FLOWER tail off".

Not ported: 1, 2, 4, 6, 7, 13, 19, 27, 29 (twins and variants covered by the menu, or HIDE twins other than M2-11),
8, 9, 14, 15 (FLOWER release, replaced by FLOWER_PULL), 16, 17, 20 to 25 (same pattern as M2-18 and M2-12 from other
starts; Mode 1 covers starts).

**M2-32 in detail** (the two-tip route; compare `ReferenceRoutes` R1). Its timeline is `AUTO-PLANNER.md` 15.3; the
first volley fires all 4 (the 3rd tips the audience CELL; a 4th that would land during the tip waits for the gate and
is banked into the rear up CELL with the GARDEN balls).

### 7.7 Timing model (`TimingModel`)

- **Leg time** for distance d with top speed v and acceleration a: if `d >= v^2 / a`, `t = d / v + v / a`; else
  `t = 2 sqrt(d / a)`. Turn time `theta / omega + t_settle`.
- **Queen Bee starting numbers** (all [est] until FieldLab and M9 measure them): v = 55 in/s (1.4 m/s), a = 108 in/s^2
  (2.75 m/s^2; decision 8 says whether AUTO uses the TeleOp caps), so `v^2 / a = 28 in`; omega = 180 deg/s; settle
  0.15 s; spin-up 0.51 s; turret 300 deg/s; aim settle 0.15 s; shot 0.35 s POLLEN, 0.50 s NECTAR; flight 0.45 s; tip
  swing 0.6 s and settle 1.5 s [VERIFY]; tip confirm 0.5 s steady; GARDEN corner sweep 4.5 s; FLOWER dock 0.4 s plus
  pull 3.1 s.
- **Latest partner tip** for a PARTNER TIP route (printed as "Tip by" in the booklet):
  `t_tip_latest = 30 - m - t_park - t_volley - t_confirm`, with margin m = 2.0 s, `t_volley = 0.15 + n t_shot + 0.45`,
  `t_confirm = 0.5 s` after the cell is seen up. Example: n = 4 POLLEN, t_park = 2.5 s: 30 - 2.0 - 2.5 - 2.0 - 0.5 = 23.0 s.
- Each number carries a status (MEASURED or [est]); `RouteAnalysis` and the booklet print [est] beside any time built on
  an unmeasured number (F10).

### 7.8 Route checks (`RouteValidator`, `RouteAnalysis`)

The StarterBot's 9 sections, plus 5 for Queen Bee. ERROR blocks arming; WARN prints.

| # | Section | Rule (Queen Bee numbers) |
|---|---|---|
| 1 | Start | G304: own half, touching the perimeter wall (0.75 in), not in the LOADING ZONE, not touching a FLOWER scoring volume, inside the 18 in cube (452 mm stowed, turret on its -200 deg stop), 4 pre-loads |
| 2 | Field and HIVE | Every pose of every leg (`Sweep`, proven gap-free) inside the field; clear of the HIVE by 3.0 in, or in the low lane with the lift down (`HiveSolid`) |
| 3 | FLOWERs and center line | Clear of FLOWER plates by 0.5 in except the shovel contact zone in FLOWER_PULL; G402 footprint on our half with 0.5 in margin |
| 4 | Balls held | G407: never over 4, counting a FLOWER stack on the shovel |
| 5 | Time | Ends by 30 - 2.0 s |
| 6 | End pose | LEAVE: not touching the wall (1.5 in) at 30 s |
| 7 | Shots | Every SHOOT pose inside the shot surface at the leg's lift state; target is an UP cell (G417) |
| 8 | PARK | At least 3.0 in into the own LOADING ZONE |
| 9 | Unplanned moves | A pose jump between steps over 3.0 in warns |
| 10 | Turret | Turret target along PRE_AIM legs within +/-185 deg idle limits; WARN when an aim needs to unwind more than 180 deg |
| 11 | Acceleration | Each leg's planned acceleration at or below `AccelCaps` for its lift state |
| 12 | FLOWER_PULL | Robot holds 0 at the step; FLOWER on our half in AUTO; lift down |
| 13 | Spill zone | G409: outside the spill reach (40 in from the pivot plane, 6 in margin) during each planned tip's 1.0 s fall window [VERIFY] |
| 14 | Camera | WAIT_FOR_TIP and tip-dependent SHOOT steps have a give-up time (`TipCameraPolicy`) |

`RouteAnalysis` plays the route without physics: pose, time, held balls by type, which cell is UP, banked balls, and
points (7.5). Both run in JUnit on every route and both alliances, and the chosen route runs again at INIT (budget 200 ms
on the hub [est]).

### 7.9 Partner presets (replace `PartnerTeamRoutes`)

`PartnerModel` presets are data, generic, with no team names; the one table is `AUTO-PLANNER.md` 4.4 (P0 Unknown, P1
Leave and park, P2 Partner shoots first, P3 Partner tips then a FLOWER, P4 Partner tips late, P5 Partner takes the
GARDEN). The StarterBot's route-30 and route-31 timing numbers become the INIT data of M2-30 and M2-31 and the
defaults of P3 and P4 (`partnerTipS`, lanes, `partnerParkSpot`, `partnerParkByS`, `noEighthBallBeforeS`), all
[VERIFY at each event]. Route 32's "we tip" case needs no preset. Mode 2 routes M2-18, M2-12, M2-30, and M2-31 use the
partner tip time to check "Tip by" (7.7).

### 7.10 Tests for the route library

- **`RouteLibraryTest`** (ported `RouteCatalogTest`, `RouteSetTest`, `HideTwinsTest`, `RouteMenuNamesTest`): unique
  ids; menu order; each HIDE twin right after its PARK route; every set non-empty.
- **`RoutePortParityTest`**: each M2- route's step kinds in order equal its StarterBot source's, except the ten listed
  changes of `AUTO-PLANNER.md` 15.1 (GARDEN corner, FLOWER pull, turret pre-aim, and the rest).
- `RouteValidatorTest` (one case per section, ported plus sections 10 to 14), **`RouteValidatorFirstErrorTest`**
  (ported).
- `RouteAnalysisTest`, **`ExpectedPointsTest`** (known answers in 7.5), **`TimingModelTest`** (leg formula; the 28 in
  crossover), **`LatestTipTest`** (the 23.0 s example).
- `RouteFlipTest`, `LegConversionTest`, **`StartRulesTest`** (G304 for the 452 mm cube; ported
  `ConstantsCheckLegalStartTest`, `StartRulesTest`, `StartRobustnessTest`: a start 1.0 in and 3 deg off still validates).
- **`RealisticDriveAuditTest`** (ported): every Q route, both alliances, in the sim with the realistic drive: LEAVE and
  PARK in 100% of 20 seeds, no G402, G407, or G409 flag.
- **`TipCameraPolicyTest`** (ported): REFUSE and WARN cases.
- Sim regression: M2-32 mean own AUTO points over 20 fixed seeds inside a band set at M6 (with and without `FLOWER_PULL_ENABLED`).

## 8. Assists ported (numbers)

### 8.1 `AccelCaps` (from `LegLimits`, `LegMotion`, skeleton `AccelLimiter`)

- Caps (user decision U-6): **a_down = 0.328 g = 3.217 m/s^2 (126.6 in/s^2)** with the lift down, **a_up = 0.284 g =
  2.785 m/s^2 (109.7 in/s^2)** with it up.
- Lift key: `s = clamp(h / 150 mm, 0, 1)` with h the larger of the measured and target lift heights. Because the
  tip-over limit goes with 1 / (CG height) and the CG rises in a straight line with the lift, the cap is interpolated
  harmonically, which is never above the straight-line value: `a(h) = 1 / ((1 - s) / a_down + s / a_up)`. Until the
  lift is zeroed, s = 1.
- Field-frame vector slew (skeleton method): `v_cmd = v_prev + clampNorm(v_want - v_prev, a(h) dt)`, so a diagonal move
  is not faster than a straight one. Braking uses the same cap. Applies in TeleOp, assists, and (decision 8) AUTO.
- Gentle stop (StarterBot 25 in/s^2, kept under its natural deceleration of 31.2 in/s^2) stays for docking, wall
  pushes, and `gentleStop` legs; the Queen Bee value must stay under the measured natural deceleration [TUNE]. The
  StarterBot's 75 in/s^2 "balls held" start limit is dropped.
- **Robot-frame box** (research takeaway D2, priority A). The single cap above becomes four, front, rear, left, and right,
  per lift band, because the CG is not centered over the wheels: the tip limit in each direction is `g x (horizontal
  distance from the CG to the wheel contact line it would tip over) / (CG height)`, from the CAD CG (per lift band) and
  the wheel contact points in `QbConfig`, then capped by a traction limit `mu g` (`mu` [TUNE], from a push test), then
  by the user's caps above (`ConfigCheck`: no box value above 0.328 g lift down, 0.284 g lift up). Each value is
  interpolated harmonically in s as above. The slew turns the field-frame change into the robot frame, scales it by the
  largest factor (at most 1) that keeps it inside the box, and turns it back, so the direction is kept.
- Tests: **`AccelCapsTest`** (ported `AccelLimiterTest` and `LegLimitsTest`): caps never exceeded in the field frame
  over random stick sequences; harmonic values at s = 0, 0.5, 1 (3.217, 2.985, 2.785 m/s^2) for a centered CG; the
  careful height wins during a lift move; known answer: **left acceleration tips over the right wheels**, so the left
  cap uses the CG's distance to the right wheel contact line (and front uses the rear contacts).

### 8.2 FLOWER docking (`DockController` from `FlowerSeat`; `ShovelMachine` new)

The dock numbers below (the 300 mm pre-dock, the +/-10 mm and +/-2 deg window, the 80 mm approach at 0.20 to
0.25 m/s, the 6 mm recovery creep) are the v1 shovel's. Shovel v2 sets its own dock stop and numbers
[WAIT SHOVEL-SPEC-v2] (`ARCHITECTURE.md` 10.2); the states and the seat logic stay.

| State | What | Numbers |
|---|---|---|
| LINE_UP | `DriveToPose` to a pre-dock pose with the nose toward the FLOWER, 300 mm [est] out from the base plate edge | lateral +/-10 mm, yaw +/-2 deg; front REV 2m read every loop while docking |
| APPROACH | Straight in; correction frozen (F13) | last 80 mm at 0.20 to 0.25 m/s |
| SEAT | Braking robot power on measured speed, then a growing push when stuck (StarterBot seat) | push 0.10 to 0.30 power over 0.5 s [TUNE]; seated when speed under 0.5 in/s for 0.2 s and the front reading within +/-5 mm of the dock value [TUNE]; at most 1.0 s |
| HOLD | Small forward push while the shovel drains; the contact anchor fires (`ContactAnchors`) | 0.05 power [TUNE] |
| BACK_OFF | 6 mm creep back for recovery; 80 mm retreat at the end | |

**`DriveToPose`** (research takeaway D3, priority A; the five-team recipe, also in `LOCALIZATION.md` 11.4), used by
LINE_UP, PARK's final approach, and the score spot (8.5):

1. Distance profile: speed = min(v_max, sqrt(2 a d)) on the remaining distance d, with a from the `AccelCaps` box.
2. Seed: the profile starts from the measured speed toward the goal, not from zero, so a moving hand-off has no jerk.
3. Fading feedforward: the profile's speed feeds forward and fades to zero over the last 3 in [TUNE]; a P term on the
   position error takes over.
4. Friction floor: a minimum drive power kS [TUNE] (from the same kS as the sim and Pedro, `SIMULATORS.md` 11.3)
   while outside the settle window, so the last inch does not stall.
5. Settle window: done when inside the tolerance (per caller) for 0.15 s [TUNE], not on the first touch.
6. Timeout: per caller; on timeout the caller's refusal names it.

Tests: **`DriveToPoseTest`** (known answers for each of the six parts on the realistic drive) plus the callers' sim
tests.

Refusals (plain words, ported list plus Queen Bee): NO_POSE, TOO_FAR (over 36 in), NOT_EMPTY (G407), LIFT_UP,
WRONG_HALF (AUTO, G402), NECTAR_SEEN (webcam, G418), DOCK_TIMEOUT. Tests: **`DockControllerSimTest`** (realistic drive,
200 seeds: seated within the dock window in 95% [est]; the window is [WAIT SHOVEL-SPEC-v2]), **`ShovelMachineTest`**
(refuses with any ball held; refuses any target that is not a FLOWER; the v1 shovel's visor interlocks went with the
visor, retired with shovel v2).

### 8.3 Park (`Assists` PARK, `ParkSpotSearch`, `RoadPlanner` from `ParkAssist`, `PathPlanner`)

Needs `Position: KNOWN`. Search on a 1 in grid with headings every 90 deg for the nearest spot at least 8 in into the own
LOADING ZONE, clear of walls (0.25 in), the HIVE, and FLOWERs; road by the visibility graph (at most 150 route checks).
Both run as a worker job (section 17, change C6), result logged; arrive 2 in, 10 deg, 4 in/s; hold. **Velocity-seeded
road** (research takeaway D12, priority B): when PARK starts while the robot moves, the road is planned from the pose
predicted one planner deadline ahead, and its first Bezier handle is `P0 + v T / 3` from the Pinpoint's measured
velocity, capped at a third of the leg and aimed at the goal when the robot is nearly still (`RoadSeedTest`: above
0.3 m/s the road's start direction is within 5 deg of the measured velocity). AUTO re-plans use the same seeding
(research takeaway P11, `AUTO-PLANNER.md` 9 and 10.2). Lift down and
shovel stowed before driving. States IDLE, PLAN, DRIVING, PARKED, FAULT. The TeleOp forced park (decision U2, 6.2.7)
reuses this search, road, and hold; its own states and timing are in `AUTO-PLANNER.md` 12.3. Tests: **`ParkAssistSimTest`**,
**`ParkPoseChoiceTest`**, **`ParkShiftingCorrectionTest`** (all ported).

### 8.4 GARDEN corner sweep (`CornerSweep` from `StraightPickup` and the skeleton's corner routine)

Red GARDEN: tile A1 along the audience wall, ball centers at x 1.4, 4.2, 7.0, 9.8 in, y 1.4 in (Competition Manual TU13
10.3.1: in a line from the corner, against the wall; 2.8 in POLLEN, 9.8, touching each other [est]). The GARDEN
tape: red x 0 to 23 in, y 0 to 2 in in the team frame, outer tape edges (`zone.gardenRed`, Competition Manual TU13
9.3) [MEASURE]. The ball centers stay [VERIFY on a real field].

1. Strafe into the audience wall with the robot facing the red wall (left side on the audience wall); contact anchor
   y = 8.898 in, heading 180 deg.
2. Drive toward the red wall at 0.15 m/s; stop on `front reading - 16 mm < 8 mm` or a stall (under 2 in/s for 0.2 s,
   StarterBot); contact anchor x = 8.898 in.
3. Strafe 50 to 60 mm off the audience wall until S3 trips (left pocket ball) or 1.5 s [TUNE].
4. Wait for S2 counts up to the G407 limit (at most 1.0 s, StarterBot "wait 1 s").
5. Back off 6 in (StarterBot); one retry pass if the count did not rise [TUNE].

Total about 4.5 s [est]. Test: **`CornerSweepSimTest`** (ported `StraightPickupSimTest`): takes all 4 when empty in
90% of seeds [est] and never more than the G407 room.

### 8.5 Score spot and lane (`ShotSpotPlanner` from `ScoringPlanner`)

- Candidates: a cone of +/-30 deg about the up cell's axis in 2.5 deg steps, ranges 30 to 72 in in 1 in steps (25 x 43
  = 1,075), each with the footprint (452 x 452 mm; deeper with the shovel out) inside the field, clear of the HIVE
  (1.5 in), FLOWERs and walls (0.25 in), with a road.
- Cost in inches (StarterBot weights kept, rotation weight moved to the turret):
  `J = d_drive + 0.40 |R - R_pref| + 0.20 |phi_off_axis| + 0.15 max(0, |psi_turret| - 150 deg) + W_hit (1 - P_hit)`,
  R_pref = 39 in to start (StarterBot anchor), W_hit = 30 in [est], P_hit from the shot surface's predicted miss.
- A lane is the road's last 24 in into the spot with SHOOT_ON_MOVE inside the moving-shot caps.
- Runs as a worker job on RT press (change C6); the robot keeps aiming and firing from where it is until the result
  arrives. The road is velocity-seeded as in 8.3 (research takeaway D12, priority B), so a press while driving carries
  on with the robot's motion instead of turning sharply; LT's element roads (8.2, 8.4, 8.6) use the same seeding. The last part of the road into the spot is a `DriveToPose` (8.2) with the spot's tolerance, so the
  settle window, not a first touch, starts the volley when SHOOT_ON_MOVE is off. Tests: **`ShotSpotPlannerTest`** (ported `ScoringPlannerTest`, `ScoringPlannerWallSafetyTest`,
  `PlannerLaneTest`, `ReplanTest`).

### 8.6 LOADING ZONE catch (`Assists`)

Red LOADING ZONE in the team frame: x 0 to 11 in, y 96.5 to 119.5 in (`zone.loadingRed`: 11 in deep, FAC 3.4; 23 in
wide, centered on TILE A5, Competition Manual TU13 9.3 and EFG 8.3) [MEASURE]; blue by the half turn.
Hold the front about 400 mm off the alliance wall facing it (odometry: past the REV 2m's 253 mm clean range); when a
NECTAR is on the zone floor (webcam, or S1 at the mouth), drive in at 0.2 m/s with the intake on until
`front reading - 16 mm < 30 mm`, S2 counts it, or 2.0 s; back off 150 mm [all TUNE]. Human NECTAR must touch the zone
first (G427). Test: **`LoadingZoneCatchSimTest`**.

## 9. Fusion and vision: carried numbers

| StarterBot | Value | Queen Bee |
|---|---|---|
| Camera share of the correction | heading 0.2, position 0.3 per accepted frame | Seeds the estimator's odometry and vision std devs and `PoseUncertainty`'s noise so the steady gain starts the same. For a random walk with process noise Q per update and measurement noise R, the steady gain K solves `K^2 / (1 - K) = Q / R`: K = 0.3 gives Q/R = 0.1286; K = 0.2 gives Q/R = 0.05. So `R_pos = Q_pos / 0.1286`, `R_head = Q_head / 0.05`, with Q from distance driven and angle turned [TUNE] |
| Outliers | 12 deg or 10 in off, unless 5 (heading) or 3 (position) frames agree | `POSE_JUMP` gate: 0.3 m single tag [est]; escape after 3 agreeing frames |
| First lock | 3 frames within 4 in and 6 deg | Same, in SI (0.10 m, 6 deg) |
| Blur gate | over 90 deg/s or 40 in/s | `TURNING_TOO_FAST` 90 deg/s; `MOVING_TOO_FAST` 1.0 m/s; plus `TURRET_MOVING_TOO_FAST` [est] |
| Heading from tags | only from tags 9 in or more apart | Same |
| `OdomHistory` | 1.0 s | 1.5 s, plus `MechanismHistory` for turret and lift |
| Gyro switch | hub IMU if it disagrees with the Pinpoint by over 5 deg + 3% of the turn in 2 s | Same rule in `ImuCrossCheck` |
| `HiveTracker` | 3 new frames confirm a cell UP; steady 0.5 s; lost after 0.6 s; no tip guess from tags vanishing in TeleOp | Same. Tag rows: `hive.tagRowUp` and `hive.tagRowDown` in `data/field.json` (manual-derived defaults, z 48.725 and 37.275 in) [MEASURE]; FieldLab measures the real values, which then replace them |
| `NewFrameDetector` | stall after 400 ms | `FrameHealth` STALLED at 400 ms (link health); the fusion `STALE` gate is 100 ms [est] |
| Tags | 36h11, 3.25 in (82.55 mm), IDs 30 to 45, pipeline 0, Full 3D | Same IDs: red rear CELLs 30 to 33, red audience 34 to 37, blue audience 38 to 41, blue rear 42 to 45 (Competition Manual TU13 9.9); the order inside each group of four [VERIFY on a real HIVE, KB-38]; pipeline per the Limelight setup procedure (W5) |
| Calibration churn (tilt 40, 35, 40, 42.4 deg; 0.96 distance fudge) | lesson | No fudge factors: camera pose from CAD (36 deg up, portrait, lens (-99.9, 95.0, 424.9) mm in CAD; the code uses the user's fixed 100 mm offset, decision 8b), then a written calibration procedure in `docs/procedures/` |

Tests ported: `FieldPoseEstimatorTest` to **`EstimatorWiringTest`** and `RangeLayerTest`, `OdomHistoryTest`, `TagPoseSolverTest` to
`TagUpdateTest`, `VisionLogicTest` and `NewFrameDetectorTest` to **`FrameHealthTest`**, `TipConfirmationTest`,
`PartnerTipSimulationTest`, `TeleOpPositioningSimTest`, `ImuReadGuardTest` to **`ImuCrossCheckTest`**,
`CadTagCentersTest` to **`TagCentersTest`** (measured numbers only).

## 10. Shooting: carried pieces

### 10.1 StarterBot refusals and faults to `FireReason`

| StarterBot | Queen Bee |
|---|---|
| POSE_UNTRUSTED | `NO_RECENT_FIX` (unless `CameraRelativeAim` has our tags) |
| HIVE_UNCONFIRMED | **`UP_CELL_UNKNOWN`** (new reason, section 17) |
| TAGS_LOST | `NO_RECENT_FIX`; a cell's tags lost while it may tip: `HIVE_TIPPING` |
| OUT_OF_RANGE | `OUTSIDE_ENVELOPE` or `NO_SOLUTION` |
| ROBOT_MOVING | `TOO_FAST`, `TURNING_TOO_FAST`, `ACCEL_TOO_HIGH` (moving-shot caps, start 0.5 m/s and 60 deg/s [est]) |
| HEADING_ERROR | `TURRET_OFF_TARGET`, `TURRET_CLAMPED` |
| FLYWHEEL_NOT_AT_SPEED | `WHEEL_NOT_AT_SPEED` |
| VOLLEY_COMPLETE | not a refusal: `FireMachine` DONE (or `NO_BALL_STAGED`) |
| GATE_OPENING | not a refusal: `FireMachine` FEED_ONE |
| Faults NO_POSE, NO_FEASIBLE_POSE, APPROACH_TIMEOUT, APPROACH_STALLED | score assist faults in `Assists` (the robot still fires from where it is) |
| ALIGN_TIMEOUT, SPINUP_TIMEOUT, FEED_TIMEOUT | aim timeout, wheel timeout, `GateCrank` timeout and recovery |
| DRIVER_OVERRIDE | `AssistTakeoverTest` |
| HIVE_NOT_VISIBLE | `UP_CELL_UNKNOWN` |

Every reason has one line of driver advice, shown on the Driver Station and printed on the booklet's messages page
(`DsMessagesPageTest` checks every enum value has text).

### 10.2 Other carried pieces

- **Turret aim tolerance** from the cell window instead of a fixed 4 deg: `theta_tol = (1/3) atan(m_ball / R)` with
  ball-center margin m = 117 mm (POLLEN) or 107 mm (NECTAR) [est]; at R = 1.0 m that is about 2.2 deg (POLLEN). [TUNE]
- **At speed:** Kinetic `atSpeedBand` (I) with the band per ball type, +/-2% POLLEN and +/-3% NECTAR to start
  (`controls.json`), rise 0.10 s (StarterBot) [TUNE].
- **Shot count:** an S2 falling edge is one shot; for NECTAR a wheel dip of 3% or more within 0.15 s confirms it
  (predicted 6 to 12.5%); POLLEN dips are too small to see at 42 counts per main turn. The StarterBot's 7 s volley limit
  and 1.8 s "hopper empty" timer are dropped (sensors count).
- **Check table** (`CheckTable`): rows `{range m, wheel rpm, hood deg, lift mm, ball type, hit}` from `ShotRecord` logs,
  used by `ShotModelCheckTest` (the solver's predicted miss on each logged shot) and by the slow-motion video procedure.
  The StarterBot's flat table (1125 ticks/s at 30, 37, and 43 in) is a fixture of the old robot only; turning it into an
  exit speed needs the StarterBot flywheel's diameter [VERIFY].
- **MANUAL presets:** ranges {30, 34, 39, 45, 52, 60, 72} in [TUNE], each a still-robot lookup in the shot surface at
  turret 0 deg, lift down, for the staged ball type (POLLEN when UNKNOWN). Hand shot (D-pad up) uses the current preset
  (39 in at start). Both still need a valid turret zero (`ZERO_INVALID` refuses).
- **Units:** flywheel speed in main-shaft rpm: `rpm_main = (ticks_per_s / 28) x 60 x (16 / 24)` [VERIFY the 16T:24T
  belt]; turret `deg = (raw - offset) / 62.58`; lift `mm = counts / 4.81` [VERIFY].

## 11. Robot Check

### 11.1 Shape

- One script, `docs/ROBOT-CHECK.md`, in Kinetic Test Day Markdown (I: "Test Day checklists and mechanism checks",
  SHIPPED v1.8.x, `ROADMAP.md` 3 Diagnostics; `ARCHITECTURE.md` 14). Kinetic shows it as a live checklist (steps
  `- [ ] **2.1** ...`, `____` fill-in boxes, `> **STOP**` warning lines, and INIT and START buttons for a quoted OpMode
  name, per the pinned `docs/test-day.md`); `QbRobotCheck` walks the same steps on the Driver Station (`RobotCheckScript` parses the APK copy).
- Split ported from the StarterBot: `RobotCheckRunner` (when), `RobotCheckJudge` (what a reading means, with advice),
  `QbTuning.Check` (numbers), `RobotCheckText` (words).
- Rules kept: power clamped to 0.6; B stops every motor the same loop; the safety step cannot be skipped; 0.4 s button
  lockout; current reads allowed here only (`ARCHITECTURE.md` 5.3).
- One-person keys and prompts (B, request G42): the stop and confirm keys and the Driver Hub prompt lines go through
  `kinetic/gaps/BetaPrompts` (headed `KINETIC-GAP G42`, `ARCHITECTURE.md` 14 and 14.1) with Phase C's own keys and
  numbers (`SOLO-TESTING-SPEC.md` 5) and the one button rule of 6.5: A confirms; X, B, and BACK on either gamepad
  always stop; any other undeclared button stops; and a powered step stops itself when power is at least 0.3 for
  0.75 s while pose speed stays under 1 in/s (drive) or encoder speed stays under 2% of its maximum (mechanisms). The
  same class serves the tuning OpModes, `QbShotCalibration`, and the beta OpModes; FieldLab compiles it too. When the
  re-pin carries Phase C, Queen Bee re-checks that the keys and numbers still match and removes nothing (Phase C's
  guards live in Kinetic's own test runner); the class goes when a pin carries Kinetic's proposed public `KineticTestGuard` (request G42).
- Hand steps (4.1, 4.2, 5.x, 7.1, 11.2, 12.x, 15.1) use the same timing as Kinetic's one-person Robot Check
  (`SOLO-TESTING-SPEC.md` 4.6): one press starts the step, then the robot waits at least 30 s for the person, with a
  tick when each reading is seen; a step's own time window starts at the first change, not at the press.
- Results: pass, fail, or skip per step, published as flags for a Kinetic Indicator grid (thin adapter, W(1.9.0,
  pre-match self-check on `item/dg`)), and written to the input log.

### 11.2 Steps

| Id | Step | How | Pass | Fail |
|---|---|---|---|---|
| 0.1 | Safety | "Robot on blocks, wheels off the floor? Hands clear?" | A | cannot skip |
| 1.1 | Battery | read voltage at rest (the robot is still; the same resting reading is taken at every INIT, research takeaway O3, priority A) | 12.4 V or more | under 11.0 V (between: WARN) |
| 1.2 | Hubs | CH and EH found, EH link healthy, firmware shown | both | either missing |
| 1.3 | Battery resistance (O3, priority B) | battery number picked on the D-pad (or typed in Test Day's `____` box); drive wheels on blocks at 0.5 power for 1.0 s; `R = (V_rest - V_load) / (I_load - I_rest)` from both hubs' `LynxModule` voltage and current (a current read, allowed here) | R 0.030 ohm or less [est] | over 0.050 ohm [est] (between: WARN, "use this battery for practice"); saved to the battery book (`qb/battery-book.json` on the robot's storage, and the input log) with the battery number, date, and resting volts; `PowerModel` takes its resistance from there (`ARCHITECTURE.md` 5.7) |
| 2.1 | Ports | every `Ports` device found (`PortCheck`; Device Tester watch when it covers Queen Bee, I) | all found | lists missing with the fix |
| 2.2 | Switch-offs | every `DISABLE_` flag shown in red | none true, or each one confirmed | |
| 2.3 | Placeholders | count of PLACEHOLDER and [VERIFY] values | shown | (info) |
| 2.4 | Kinetic snapshot | saved tunables that differ from code (Kinetic risk R3), `MATCH_LOCK` state, Kinetic pin, and the project's `fieldSizeIn` (S, from `field.size`); the **Kinetic Competition Mode** OpMode's snapshot is read during its INIT and the OpMode is stopped **without START** (START switches the flag file and restarts the server) | listed and confirmed | |
| 3.1 to 3.4 | Drive wheels FL, BL, FR, BR | 0.25 power for 0.6 s each (drive encoders are not wired) | person sees the right wheel turn forward (A) and current over 0.2 A [est] | B, or no current: "check the motor lead and port" |
| 4.1 | Pinpoint push | robot on the floor, push 12 in straight | 12 +/- 3 in, sideways 3 in or less | under 1 in: "pods not touching or not connected" |
| 4.2 | Pinpoint turn | turn the robot 90 deg by hand | 90 +/- 15 deg | under 5 deg |
| 4.3 | IMU | heading change after 4.2 vs Pinpoint; tilt flat | within 5 deg + 3%; tilt under 5 deg | orientation wrong: "check QbConfig.Imu" |
| 5.1 to 5.4 | Wall sensors F, L, R, Rear | robot face against the printed 100 mm spacer block on a wall | reading = 100 mm + lens inset (16 mm front and rear, 21 mm sides) +/- 15 mm [TUNE] | no change with the block removed |
| 6.1 | Limelight | frames in 1.0 s | 3 or more new frames, pipeline right | none: "USB 3.0 cable, Limelight power" |
| 6.2 | Limelight tags | point at a HIVE tag sheet | a tag 30 to 45 seen within 20 s; latency under 50 ms [est] | |
| 6.3 | Webcam | frames arriving | yes | skip allowed |
| 7.1 | Turret zero | person confirms the turret sits on the ZERO shoe; store the offset | A | |
| 7.2 | Turret move | +30 deg at 0.2 power and back | 30 +/- 5 deg (1,877 +/- 313 counts), right sign | no counts: "Through Bore cable on frontLeft's encoder port" |
| 8.1 | Hood | sweep 46 to 79 deg | feedback within 3 deg, under 0.5 s | |
| 8.2 | Flywheel | spin to 2,000 rpm main [est] | in the at-speed band within 2.0 s; coasts down | under 50 ticks/s: "motor or belt" |
| 9.1 | Lift | on its bottom stop: zero; up 20 mm at 0.3 cap and back (shovel stowed) | 96 +/- 15 counts | |
| 10.1 | Intake | roller 0.4 for 1.5 s | encoder moves; person sees balls-in direction | |
| 10.2 | Escapement | pads open (0.5 deg), clamped (12.3 deg), open again; then 20 clamp cycles holding a ball | person sees the pads clamp and open, the ball held while clamped (no feedback wire) | no motion: "SPM out 4, W-ESC-SRV at J-IDX-ESC" |
| 11.1 | Indexer | 0.3 forward 1.0 s, reverse 0.5 s | over 50 ticks/s both ways | |
| 11.2 | Gate re-phase | person turns the crank by hand to its marked closed position (A), then one slow turn | person sees the finger open and close once | |
| 12.1 | S1 color | hold POLLEN, red NECTAR, blue NECTAR at the window | each classified right | |
| 12.2 | S2 beam | break with a ball, then clear | one edge each way | |
| 12.3 | S3 laser | ball in the left pocket | under the pocket threshold [TUNE] | |
| 13.1 | Shovel | STOW, INSERT, DRAIN at the shovel v2 poses [WAIT SHOVEL-SPEC-v2] | feedback within the v2 tolerance [WAIT SHOVEL-SPEC-v2] | |
| 14.1 | Light | cycle alliance color, green, violet, orange | person confirms | |
| 15.1 | Gamepad | every button in the check list and both triggers; Logitech MODE light off (F18) | all seen within 90 s | |
| 16.1 | Summary | pass, fail, and skip counts, paged (13 lines per page) | | |

Deferred (research takeaway O6, priority C, until data asks): a turret backlash step that reverses the turret slowly
and times how long the CR servos run before the Through Bore moves, converted to a dead band with the speed curve and
warned over `TURRET_BACKLASH_DEG` (`LOCALIZATION.md` 8.4 carries the backlash in the tag noise meanwhile). Takeaway O1
(a turret friction model) is also deferred, priority B: Kinetic's TURRET `kS` is a sign term, so KB-50's data decides
first.

### 11.3 Script format (sample)

```markdown
## 7. Turret

- [ ] **7.1** Turn the turret by hand onto its ZERO stop (the shoe labeled ZERO). Press A.
  - You should see: `Turret zero: SET (offset 1234 counts)`.
  - If not: the encoder is not reading. Check the Through Bore cable on frontLeft's encoder port.
- [ ] **7.2** Press A to turn the turret 30 deg and back.
  - You should see: `30 +/- 5 deg, sign OK`.
  - If not: the servos or the encoder direction is reversed (QbTuning.Turret.DIRECTION).

> **STOP** Hands off the turret ring while step 7.2 runs.

Measured: ____ deg
```

### 11.4 Tests

**`RobotCheckScriptTest`** (step ids in the APK copy equal the Kinetic file; every step has a judge), **`RobotCheckRunnerTest`**
(ported `RobotCheckTest`: B stops the same loop; 0.6 clamp; 0.1 cannot be skipped; lockout), **`RobotCheckJudgeTest`**
(every pass and fail threshold above), `PreMatchScriptTest`.

## 12. Drive team booklet

- Generator: `booklet/DriveTeamBooklet` (JVM only), Gradle task `buildBooklet`, HTML (US Letter landscape) printed to PDF by
  `tools/booklet/render.sh` (headless Edge or Chrome), as the StarterBot does. Words come from `README.md`,
  `docs/AUTOS.md`, `docs/CONTROLS.md`, `docs/PRE-MATCH.md`, and `docs/ROBOT-CHECK.md`; numbers from code.
- Marked DRAFT until the robot passes Robot Check and M2-03 runs on a field.

| Page | Source | From the StarterBot |
|---|---|---|
| Cover | README status line | same |
| Match checklist | `PRE-MATCH.md` (Test Day) | same, plus turret zero, `DISABLE_` flags, Kinetic Competition Mode, Logitech MODE light; added 2026-12-14 from the auto-spin research (`research/auto-spin/PRE-MATCH-CHECKLIST.md`): place the robot, **hands off**, then hold RS 1 s and wait for `Gyro: OK`; touched after that, hold RS 1 s again; nobody touches the robot in the last seconds before the match; touch the frame first, never a wire or the Pinpoint; Match Logging on and the match number typed; strap, Pinpoint and pod cables, and XT30 checks in the pit |
| Controller pages: AUTO_SCORE and AIM_ASSIST; MANUAL; INIT (TeleOp and Auto) | `Bindings` | same idea, per mode |
| Choosing the auto | Mode 1 vs Mode 2 Monte Carlo table (`ARCHITECTURE.md` 11.4), sets and when to pick them | same |
| Autos at a glance | `RouteLibrary`, `RouteAnalysis` (points, time [est], camera, tip by) | same |
| Partner page | `PartnerModel` presets and what we need from a partner | replaces the team-route pages |
| Route key and one page per Q route (RED and BLUE) | `RouteSvg`, `RouteStepList` | same |
| Mode 1 page | task list, values, fallback, what the screen shows | new |
| Driver Station messages | every `FireReason`, `RejectReason`, alert, and refusal with "what to do" | same idea |
| Troubleshooting | `TUNING.md` symptom table (match-day part) | same |
| Light | the 6.7 table | same |
| Robot Check summary | step list from `ROBOT-CHECK.md` | new |
| Judges page | robot at a glance (measured numbers only) | same |
| Match log | blank table | same |
| Post-match review (research takeaway O4, priority C: only if practice data asks) | one routine page: pull the log, then three minutes beside the phone video: the driver names one thing that felt wrong; check the alert timeline, fire refusals by reason, and the battery minimum, by match phase (AUTO, TeleOp, endgame); write one line in the match log. Added 2026-12-14: if the AUTO turned in place or held, read the `QB-AUTO` lines in the Robot Controller log and the AUTO heading change by Pinpoint and by IMU (`LOCALIZATION.md` 6.6.8) | new |

Tests: **`BookletGoldenTest`** (the committed HTML equals the generated one), **`ControlsPageTest`** (every `Bindings`
row appears once), **`DsMessagesPageTest`**, **`RouteSvgGoldenTest`**, **`DiagramReadabilityTest`** (ported: no label
overlaps, minimum font size), **`BlueAllianceWordsTest`** (ported: BLUE pages use BLUE tiles and walls).

## 13. Docs ported

| StarterBot | Queen Bee |
|---|---|
| `docs/CONTROLS.md` | generated `docs/CONTROLS.md` from `Bindings` |
| `docs/AUTOS.md` | generated `docs/AUTOS.md` from `RouteLibrary` and `RouteAnalysis` (fixes W15: one source of truth) |
| `docs/KINETIC.md` (event checklist E1 to E7, checks K1 to K16) | `docs/PRE-MATCH.md` (Test Day) plus `KINETIC-PLAN.md`; K-checks become KB beta results |
| `docs/limelight/` | `docs/procedures/limelight-setup.md` (written calibration, W5) |
| `docs/autos/` pictures | `docs/autos/` from `RouteGallery` |
| `docs/booklet/` | `docs/booklet/` |
| `README.md` | beginner README (start-here table, how to know it worked, honest status) |

## 14. Tests

### 14.1 StarterBot test families

| StarterBot tests | Fate | Queen Bee tests |
|---|---|---|
| `config/ConstantsCheck*` (19 files), `ConstantsDisciplineTest`, `TunableRangesTest`, `KineticRangesMatchChecksTest`, `AtSpeedTunablesTest`, `FeedGateTunablesTest`, `CrossFieldSettingsTest` | ADAPT the method, new cases | `ConfigCheckTest`, `KineticRangesMatchChecksTest`, generated invariants |
| `config/ControlsDocsTest`, `HubOrientationTest` | ADAPT | `ControlsDocsTest`, `ImuOrientationTest` |
| `dashboard/*` (5) | ADAPT | `PublisherTest`, `BindingsKineticLabelsTest`, `RoutePublisherTest`, `KineticManifestTest` (replaces `KineticVersionTest`), `KineticLayoutTest` |
| `hardware/LegLimitsTest`, `PedroLegPathTest` | ADAPT | `AccelCapsTest`, `LegConversionTest` |
| `logic/booklet/*`, `logic/render/*` (14) | ADAPT | section 12 tests; `PureJavaBuildTest` kept (booklet builds without the SDK) |
| `logic/driving/*` (9) | ADAPT (FLOWER ones REPLACE) | `TeleOpDriveMixerTest`, `ImuCrossCheckTest`, `ParkAssistSimTest`, `ParkPoseChoiceTest`, `ParkShiftingCorrectionTest`, `RoadCheckTest`, `DockControllerSimTest` |
| `logic/field/*`, `logic/geometry/*` (12) | AS IS or ADAPT | `FieldGeometryTest`, `HiveSolidTest`, `TileGridTest`, `AnglesAndPoseTest`, `ConvexPolygonTest`, `RobotFootprintTest`, `TagCentersTest`; `WheelDiscGapTest` REPLACE (drop) |
| `logic/input/ButtonPressTest`, `logic/light/LightPatternTest` | ADAPT | `EdgeButtonTest`, `LedPatternTest` |
| `logic/position/*` (6) | ADAPT | `EstimatorWiringTest`, `OdomHistoryTest`, `PoseViewsTest`, `HandoffTest`, `StartChoiceTest`, `TeleOpPositioningSimTest` |
| `logic/robotcheck/RobotCheckTest` | ADAPT | section 11.4 |
| `logic/routes/*` (49) | ADAPT; FLOWER wiggle, wheel, partner-team, and removed-route tests REPLACE (drop) | section 7.10; `FieldSymmetryTest`, `LeaveRuleTest`, `HiveKeepOutTest`, `HiveLaneTest`, `WallSafetyTest`, `TipModelTest`, `TipRulesTest` to `SpillZoneTest`, `TipStopLatencyTest`, `PreSpinPlanTest`, `ManualTu12RulesTest` to `RuleGuardsTu13Test` |
| `logic/run/*` (19) | ADAPT; FLOWER seat and slide sims become `DockControllerSimTest` | `TaskExecutorTest`, `AutoSelectorArmTest`, `RoutePickerSetsTest`, `RealisticDriveAuditTest`, `CornerSweepSimTest`, `PreSpinSimTest`, `GateTipWaitSimTest`, `GentleMoveSimTest`, `BigTurnSimTest`, `ConfigCheckRunnerSectionTest` |
| `logic/shooting/*` (19) | ADAPT the frame tests; chassis-aim tests REPLACE (drop) | `FireGateTest`, `FireMachineTest`, `AimMachineTest`, `ShotSpotPlannerTest`, `RequestPriorityTest` (from `ManualRulesTest`, `UnjamControlsTest`), `CameraLatencyLeadTest` (from `CameraAimDelaySimTest`); `CameraServoTest`, `TurnOnlyVolleyTest`, `BallGateTest` dropped |
| `logic/vision/*` (6) | ADAPT | section 9 list |
| `opmodes/*` (6), `subsystems/*` (8) | REPLACE | `DsScreenTest` (from `BioBuzzSticksLineTest`, `HeadingStatusTest`), `ImuSlotAvoidsFeedTest` (from `BioBuzzImuSkipTest`), `MecanumMathTest` (from the direction tests), IO tests per subsystem |
| Sim worlds `ShootWorld`, `RouteWorld`, `WiggleSim`, `FastFeederRobot` | REPLACE | `test/sim` (`SimWorld`, `MatchRunner`, realistic drive plant) |

### 14.2 Skeleton tests (25 classes, 195 tests)

| Skeleton test | Fate | New test |
|---|---|---|
| `config/PortDocsTest` | ADAPT | `GeneratedPortsTest` (`emit.py --check` plus Java-side names) |
| `logic/auto/RouteCatalogTest` | ADAPT | `RouteLibraryTest` structure cases; `ReferenceRoutesTest` |
| `logic/control/ModeSelectorTest` | REPLACE | `ModePickerTest` (1 s holds, A and B ignored in INIT) |
| `logic/control/SoftLimitsTest` | AS IS | `SoftLimitsTest` |
| `logic/drive/AccelLimiterTest` | ADAPT | `AccelCapsTest` |
| `logic/drive/OdometryCorrectionTest` | ADAPT | `RangeLayerTest`, `PoseUncertaintyTest` |
| `logic/field/ContactAnchorsTest` | ADAPT | `ContactAnchorsTest` (shovel dock anchor) |
| `logic/field/WallRangingTest` | ADAPT | `WallUpdateTest` (25 deg cone, +/-30 mm, median 3 to 5, `BLOCKED`) |
| `logic/flower/FlowerToolTest` | REPLACE (drop) | `ShovelMachineTest` is new |
| `logic/indexer/BallCounterTest` | ADAPT | `BallQueueTest` (S2 authority, S1 type) |
| `logic/indexer/CountSafetyTest` | ADAPT | `G407Test` (adds the FLOWER stack) |
| `logic/indexer/IndexerLogicTest` | ADAPT | `IndexMachineTest`, `GateCrankTest` |
| `logic/intake/IntakeLogicTest` | ADAPT | `IndexMachineTest` intake cases |
| `logic/lift/LiftHomingTest` | REPLACE (drop: homing in INIT) | `LiftRezeroTest` (after START only) |
| `logic/lift/LiftLogicTest` | ADAPT | `LiftMachineTest` |
| `logic/shooter/FireControlTest` | ADAPT | `FireGateTest` |
| `logic/shooter/ShotTableTest` | REPLACE (drop) | `CheckTableTest` |
| `logic/telemetry/ControlSheetTest` | ADAPT | `BindingsKineticLabelsTest` |
| `logic/telemetry/SnapshotPublisherTest` | ADAPT | `PublisherTest` |
| `logic/turret/TurretHomingTest` | ADAPT | `TurretRehomeTest` |
| `logic/turret/TurretWrapTest` | AS IS | `TurretWrapTest` |
| `logic/vision/LimelightGeometryTest` | ADAPT | `CameraChainTest` (runs at the fixed 100 mm code constant and also at the CAD's 95.0 mm note value, `CONFIG-GEN.md` 4.8; `ARCHITECTURE.md` 24 item 7) |
| `logic/vision/LimelightTrackerTest` | ADAPT | `TagUpdateTest` |
| `logic/vision/PoseHistoryTest` | ADAPT | `OdomHistoryTest`, `MechanismHistoryTest` |
| `logic/vision/TagMapTest` | ADAPT | `TagMapTest` (FieldLab-measured poses per tilt state) |

Count check: 13 skeleton test classes keep their logic under a new name or as is, 3 retire (`FlowerToolTest`,
`LiftHomingTest`, `ShotTableTest`), 1 is replaced (`ModeSelectorTest`), and the rest adapt; M0 is done when every kept
case passes in its new package.

### 14.3 New tests for the port itself

| Test | Checks |
|---|---|
| **`PortMapTest`** | Every `@PortedFrom` class appears in sections 3 or 4 of this file with fate AS IS or ADAPT, and every such row names an existing class |
| `ControlsCarryOverTest` | Section 6.8 |
| `RoutePortParityTest` | Section 7.10 |
| `OdometryWrittenOnceTest`, `SingleDriveOwnerTest`, `AssistTakeoverTest`, `FrozenCorrectionTest`, `ImuSlotAvoidsFeedTest` | Section 5 |
| `DsMessagesPageTest` | Every reason enum has driver text |
| **`PortedAllocTest`** | Each ported loop-path class (`HiveTracker`, `TipConfirmation`, `FrameHealth`, `TagUpdate`, `WallUpdate`, `AccelCaps`, `DockController`, `CornerSweep`, `Assists`, `Leds`, `DsScreen`, `EdgeButton`, `Bindings`, `TaskExecutor` tick) allocates 0 bytes per call after warm-up |

### 14.4 Budgets for the ported pieces

Main-thread compute, hub p95 [est], inside the `ARCHITECTURE.md` 5.7 section budgets (checked by `CpuBudgetTest` with
the hub factor):

| Piece | Budget | Inside section |
|---|---|---|
| `Bindings`, `DriverIntent`, `EdgeButton` | 0.05 ms | Intent 0.2 ms |
| `Assists` tick (park hold, dock, corner sweep, catch) | 0.05 ms | Intent |
| `TaskExecutor` tick | 0.10 ms | Intent |
| `HiveTracker`, `TipConfirmation`, `FrameHealth`, `SpillZone` | 0.05 ms | Game model 0.1 ms |
| `TagUpdate` (up to 8 tags), `WallUpdate`, `ImuCrossCheck` | 0.20 ms | Fusion 0.3 ms |
| `AccelCaps` | 0.01 ms | Drive |
| `Leds`, `DsScreen` (5 Hz) | 0.01 ms, 0.10 ms | Publish |

Off the loop: `ShotSpotPlanner` (1,075 candidates), `ParkSpotSearch`, and `RoadPlanner` (150 route checks) run on the
worker, never on the OpMode thread while RUNNING (the one pathfinder rule, `ARCHITECTURE.md` 5.2), result within
150 ms [est] (`WorkerLatencySimTest`), each job with its own copy of its inputs; `RouteValidator` and `RouteAnalysis` for the chosen route
at INIT within 200 ms on the hub [est]; the whole library in CI within 10 s; `StartPoseSearch` and the booklet are
JVM-only (booklet build within 30 s).

Transactions: no ported piece adds a hub transaction except `Leds` (one write per pattern change, 5 Hz at most) and the
REV 2m reads while docking (counted in `ARCHITECTURE.md` 5.5). Robot Check (CHECK goal) is outside `TxBudgetTest`.

## 15. Port order by milestone

| Milestone | Port work (the rest of the milestone is in `ARCHITECTURE.md` 22) |
|---|---|
| M0 | P0 license answer; `@PortedFrom`; math and geometry (`Angles`, `Pose2`, `Vec2`, `ConvexPolygon`, `Rect2`), `Button`, `Alliance`, `Side`, `TileGrid`, `Wall`, `Sweep`, `Issue`, `FieldGeometry`, `ConfigCheck` frame; skeleton kept tests moved; `PortMapTest` |
| M1 | `EdgeButton`, `GamepadIO`, `ImuIOHardware`, `LedIOHardware`, `LimelightIOHardware`, `PedroBridge` with LEGACY fallback, `OdometryWrittenOnceTest` |
| M3 | `QbLocalizer` seeds (`KineticPoseEstimator` wiring), `OdomHistory`, `FrameHealth`, `HiveTracker`, `TipConfirmation`, `TagUpdate`, `CameraChain`, `ImuCrossCheck`, `WallUpdate`, `ContactAnchors` |
| M4 | `LaunchPoint`, `CheckTable`, `FireGate` reasons (10.1), MANUAL presets |
| M5 | `Bindings` (section 6), `ModePicker`, `StartChoice`, `Assists`, `AccelCaps`, `DockController`, `ShovelMachine`, `CornerSweep`, `ParkSpotSearch`, `RoadPlanner`, `ShotSpotPlanner`, `Leds`, `DsScreen`, `IndexMachine` and `PassMeter`, `QbManualTeleOp` |
| M6 | `Route`, `Step`, `RouteLeg`, `RouteFlip`, `WallAnchors`, `RouteLibrary` (the M2- menu), `RouteValidator`, `RouteAnalysis`, `StartRules` family, `PedroChains`, `StepTasks`, `AutoSelector`, `Handoff`, `.kpath` export |
| M7 | `TimingModel` with FieldLab numbers, `PartnerModel` presets, `ReferenceRoutes` benchmark |
| M8 | Robot Check (section 11), booklet and docs (sections 12 and 13), golden files |
| M9 | Robot Check on Queen Bee; measured numbers replace [est] in 7.7 and 8 |

## 16. Open decisions

For the user (new ones from this file; `ARCHITECTURE.md` section 24 has 1 to 14, and P1 is its decision 11):

| # | Question | Recommendation |
|---|---|---|
| P1 | LT = nearest-element assist (FLOWER pull, GARDEN corner, LOADING ZONE catch) instead of FLOWER only? | Yes; the Driver Station shows the pick live |
| P2 | In-match switch to MANUAL with an RS 1 s hold (and back)? | Yes; a lost camera or Pinpoint should not need an OpMode restart |
| P3 | INIT mode keys: Y hold 1 s AUTO_SCORE, X hold 1 s AIM_ASSIST, LB hold 1 s MANUAL (part of decision 3) | Yes (A, B, and Menu stay free for gamepad assignment) |
| P4 | MANUAL mode copies the StarterBot Manual TeleOp layout (RT fires, D-pad steps presets) | Yes (the `ARCHITECTURE.md` 10.1 mode table now follows it; the D-pad up hold stays the preset hand shot in AUTO_SCORE and AIM_ASSIST) |
| P5 | First volley in Mode 2 | **Resolved 2026-12-11:** fire all 4 (`AUTO-PLANNER.md` 14.1 and 15; the fire gate holds a ball that would land in a tipping CELL). Mode 1 may still choose 3 or 4 per match |
| P6 | Mode 2 includes M2-32 (two tips), which extends StarterBot route 32 with the shovel pull | Yes, behind `FLOWER_PULL_ENABLED` (on by default since 2026-12-12; the shovel bench gate first) |
| P7 | Keep a separate "QB Manual TeleOp" backup OpMode | Yes, it costs one class |
| P8 | Partner presets stay generic in the public repo (no team names) | Yes |
| 2 | Hold-fire button (decision 2) | D-pad left hold: never pressed by accident during a hard stick push |
| P9 | Menu stays a press toggle (field or robot-centric), an exception to "holds, not toggles" (the other is the target picker's select press, D11, user-approved) | Yes, as on the StarterBot |
| U2a | One deliberate cancel for the forced park (decision U2, 2026-12-12): gamepad 2 View held 1 s, after 1:00 only (6.2.7) | Yes: a safety valve for a wrong pose or a field fault the code cannot see; logged, and the PARK NOW cue stays |
| D11 | Target picker on gamepad 2 (research takeaway D11) | **Resolved 2026-12-12: on** (the user approved both the extra gamepad 2 jobs and the select press exception); section 6.2.6. Which two free gamepad 2 controls step the list is still [VERIFY with the user] |

For the Kinetic session (generic wording, `kinetic-requests.md`): (1) does `Kinetic.controls` take a per-mode label set
(three TeleOp modes on one OpMode)? (2) can the Auto Builder show a route's step list next to `.kpath` legs that a
team's own runner executes? (3) a route-picture export for printed booklets. Answers from the final files and the pin:
(1) named control maps exist (`Kinetic.controls(name)`, `.opMode`, `clear()`), so Queen Bee re-declares on a mode change
(6.1); how the Controllers page shows several maps for one OpMode is not said, so it is filed as request G41. (2) Yes: `Kinetic.route(name)` with `routeStep` shows the step list (`ROADMAP.md` 3 Paths, SHIPPED; used
in 3.2). (3) Kinetic's PNG route sheets cover Auto Builder files only (`INTEGRATION.md` 3(c)), so `RouteGallery` stays B.

## 17. Changes needed to `ARCHITECTURE.md`

**Resolved 2026-12-11.** Every row below is applied or rejected in `ARCHITECTURE.md` 25 (the merge ledger); C9 was
rewritten to the M2- menu first.

| # | Section | Change |
|---|---|---|
| C1 | 0, 14.1 | The three Kinetic files are FINAL (applied). |
| C2 | 21 (class list) | Add the classes in **bold** in sections 3 and 4: `core/PortedFrom`, `core/EdgeButton`, `core/SoftLimits`; `math/ConvexPolygon`, `math/Rect2`; `game/HiveSolid`, `Side`, `TileGrid`, `Wall`, `AllianceField`, `RobotFootprint`, `TipModel`, `SpillZone`, `HiveTracker`, `ClusterView`, `TipConfirmation`; `localization/CameraChain`, `FrameHealth`, `ImuCrossCheck`; `shot/LaunchPoint`, `CheckTable`, `ShotSpotPlanner`; `superstructure/PassMeter`; `subsystems/TurretWrap`, `FlywheelSpeed`, `ColorClassifier`, `LedColor`, `LedPattern`; `drive/DriveRequest`, `PedroConstants`, `ParkSpotSearch`, `RoadPlanner`, `RoadCheck`; `auto/routes/RouteLeg`, `RoutePose`, `WallAnchors`, `HeadingProfile`, `HeadingMode`, `LegStop`, `LegSweeps`, `Sweep`, `Issue`, `FirstTip`, `ShootTarget`, `IntakeSource`, `RouteSet`, `ParkSpots`, `RouteTemplate`, `StartRules`, `StartPlacement`, `StartRobustness`, `StartPoseSearch`; `auto/paths/PedroChains`; `auto/exec/StepTasks`, `CornerSweep`; `teleop/StartChoice`; `check/CheckDevice`, `RobotCheckJudge`, `RobotCheckText`; `config/ConfigCheck`; `io/hardware/AxonFeedback`; `opmodes/QbManualTeleOp`, `tuning/QbLimelightCheck`, `tuning/QbShovelTuning` (already listed); the JVM-only `booklet` package; the test fixture `ReferenceRoutes`. |
| C3 | 4 (package tree) | Add `booklet/` (JVM only, in the test source set, never in the APK) and say `tools/booklet/` holds only the print script. |
| C4 | 9.4 | Add `FireReason.UP_CELL_UNKNOWN` (the StarterBot's HIVE_UNCONFIRMED and HIVE_NOT_VISIBLE). |
| C5 | 10.1, 12 | LT becomes the nearest-element assist (6.2.1) if the user says yes to P1; MANUAL fire is RT with D-pad preset steps (P4), not D-pad up; add the RS 1 s in-match MANUAL switch (P2); the INIT keys of 6.3 and 6.4. |
| C6 | 5.2 | Add TeleOp worker job kinds SPOT (`ShotSpotPlanner`) and PARK (`ParkSpotSearch` plus `RoadPlanner`), priority after PLAN, results logged like the others. |
| C7 | 7.2 | Light colors: "amber" means goBILDA orange (slow flash); EH lost is red and orange alternating at 1 Hz (6.7). |
| C8 | 10.2 | `IndexMachine` handles the UNKNOWN TeleOp start count and the purge check (6.3). |
| C9 | 11.1, 11.3 | Mode 2 menu is the M2- list of `AUTO-PLANNER.md` 15.1 (7.6); the skeleton's draft routes become `ReferenceRoutes`, a sim benchmark, not menu routes; Mode 2 legs go through the same `KineticToPedro` converter as Mode 1 (7.3). |
| C10 | 16 | Robot Check classes add `RobotCheckJudge`, `RobotCheckText`, `CheckDevice`; booklet generator location per C3. |
| C11 | 18 | Add the section 14.3 test families (`PortMapTest`, `ControlsCarryOverTest`, `RoutePortParityTest`, `PortedAllocTest`). |
| C12 | 20 | `logic/control/Mode` and `ModeSelector` are REPLACE (modes change), not KEEP; `logic/auto/RouteCatalog` content becomes `ReferenceRoutes`; `logic/telemetry/RobotSnapshot` and `TelemetrySink` are REPLACE. |
| C13 | 24 | Add decisions P1 to P9 from section 16. |

**From the 2026-12-12 reconciliation pass.** C14 to C17 are applied in the second reconciliation pass
(`ARCHITECTURE.md` 20, 16, 7.1, and 14.1; verdicts in 25.9). C18 names files outside the design folder and stays with
the main session:

| # | Section | Change |
|---|---|---|
| C14 | 20 | Bring the package words in line with the section 4 comparison table: `logic/control` KEEP and REPLACE (C12 was taken by reference but the row still says KEEP); `logic/telemetry` ADAPT and REPLACE; `config`: only `Controls` becomes `Bindings` (`Button` stays), and `ModuleWiring` becomes an `emit.py` rule check; `LedPattern` to `subsystems`; `ColorClassifier` to `subsystems/ColorClassifier`; `FireControl` to `shot/FireGate`; `TurretStallWatch` to `TurretZero`; `logic/vision` "camera offset 100 mm in code, CAD 95.0 shown as a conflict until measured" in place of "95.0 vs 100 mm open". |
| C15 | 16, 5.7 | Robot Check gains step 1.3, battery resistance into the battery book (11.2, takeaway O3 B), and the resting-battery reading at every INIT (O3 A; the INIT check name, for example `BATTERY_REST`, is the main session's choice). |
| C16 | 16 | The booklet gains the post-match review page, priority C (12, takeaway O4). |
| C17 | 16, 14.1 | Robot Check's hand steps use Kinetic's one-person timing (at least 30 s per hand step, window from the first change; `SOLO-TESTING-SPEC.md` 4.6), and its keys and prompts go through `BetaPrompts` (11.1). |
| C18 | none (other files) | Older design notes gave their own HIVE tag row heights; the rows are now `hive.tagRowUp` and `hive.tagRowDown` (manual-derived [MEASURE] defaults, `data/field.json`); FieldLab's numbers win. |
