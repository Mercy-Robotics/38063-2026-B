# Notes: Kinetic template, API, and simulator, and how Queen Bee should use them

Design notes for the Queen Bee robot code (FTC team 38063, BIOBUZZ 2026-27, concept H). Written 2026-12-11. No code yet.

## How to read these notes

- **Status of the Kinetic answer file.** The Kinetic session's answer file
  (`Kinetic-Dashboard/.claude/handoff/queen-bee/INTEGRATION.md`) did not exist when these notes were written, so it was
  not read. Every statement about Kinetic below was read directly in Kinetic's source, docs, or Git history at the
  commits named in section 1, but each one is still an assumption for Queen Bee's plan until the reconciliation step
  checks it. Every section about Kinetic therefore carries **[VERIFY against INTEGRATION.md]** in its heading, and
  single lines that are inferences or risks carry it again.
- **Other marks.** [VERIFY] = not measured or not run yet. [est] = an estimate. [Inference] = my reasoning, not stated in
  a source. "Read in code" means I read the Java, not ran it.
- **Sources (all read-only).** The local `Kinetic-FTC-Template` checkout (branch `main` at `23035b4`);
  the local `Kinetic-Dashboard` checkout (local `main` at `4049688`, plus the trains `item/tpl`, `item/r3d`,
  `item/practice2`, `item/dg`; docs in `docs/`, `DESIGN.md`, `robot/README.md`, `app/shared/protocol.ts`); the team's
  StarterBot code (read-only); Queen Bee's `research/05-kinetic-contract.md` (2026-12-09, written against 1.8.1) and
  `proposal/h/field/MANUAL-TU13.md`; the existing skeleton in `code/QueenBee` (read, not edited).
- **Team-agnostic rule.** Every gap request in section 20 is written for any team, with round example numbers, so it
  can be sent to the Kinetic session as it is.

---

## 0. The short version

1. **Pin the library from `item/tpl` at `448b08c`.** The template's library copy (`TeamCode/src/main/java/com/kinetic`,
   125 files, 50,855 lines) is byte-identical to Kinetic `item/tpl` `448b08c` (checked with `diff -rq`). It has
   everything Queen Bee needs now (pose estimator, `Kinetic.inputs`, mechanism control, KineticAuto, pathfinder) except
   Robot 3D (`KineticRobot.poi`, on `item/r3d` only). Ask the Kinetic session for the sync command; do not copy by hand.
2. **Replace the reflection bridge.** The skeleton's `queenbee/kinetic/KineticBridge.java` calls Kinetic by reflection
   (written for 1.8.1, no compile-time dependency). With a pinned copy in the project, call `com.kinetic` directly and
   keep one thin Queen Bee facade only where a gap needs an adapter (marked `// KINETIC-GAP Gn: remove when ...`).
3. **Follow the template's shape, not its classes.** Copy the patterns: `Robot.Parts` for hardware or sim parts, one
   `update()` with a fixed order and `Kinetic.loop()` last, `RobotState` filled in place, a `Superstructure` with
   named commands, constants with `@KineticTunable`, IO interfaces per mechanism, and the allocation test. Queen Bee's
   own mechanisms (turret on CR servos, two-piece shooter, lift, indexer, FLOWER tool) replace the template's generic
   Lift, Arm, Flywheel, Turret, Intake, and Claw.
4. **Pedro follows; Kinetic plans and shows.** Kinetic's auto runner follows paths with its own holonomic controller,
   even when Pedro is the drive (Pedro is then only the localizer and the motor output). That does not match the user's
   decision. Queen Bee should use Kinetic's public planning pieces (`KineticPathfinder`, `KineticPath`,
   `KineticTrajectoryGenerator`, `KineticCollision`, keep-outs from `kinetic.project.json`) and hand the resulting cubic
   Bezier segments to Pedro's follower through a thin converter (gap G3).
5. **Competition mode makes every Kinetic input return its default.** Choosers, numbers, and buttons from the laptop do
   nothing in matches (R704.D). Auto and alliance selection must work from the Driver Station gamepad alone. The
   template's `AutoMain` does not do this (likely bug B1, section 21).
6. **The 3D shot view and the match sim are the two big gaps.** Kinetic's 3D shot arc (on unmerged `item/r3d`) is
   computed by the app from the flywheel speed with a simple 2D model aimed at the nearest HIVE cell; it cannot show
   Queen Bee's physics solution (spin, hood, turret lead, robot velocity, two pieces). Kinetic's simulator plays a
   built-in demo robot; it does not run a team's code, and the API that starts the Kinetic server on a laptop is
   internal. Requests G1 and G2 cover both, with interim plans that use only public, documented formats.

---

## 1. Versions, trains, and pinning [VERIFY against INTEGRATION.md]

| Thing | State on 2026-12-11 |
|---|---|
| Published Kinetic | v1.8.3 (tag `v1.8.3`, on `main`). `KineticCore.VERSION` is `"1.8.3"` in every copy below, so the version string does not tell the copies apart. |
| Local `main` | `4049688`, ahead of v1.8.3. Has `KineticPoseEstimator` (not in the v1.8.3 tag), `KineticMechanismControl`, `KineticMechanismView`, `KineticPathfinder`. No `KineticInput`, no `KineticRobot`. |
| `item/tpl` | 17 commits ahead of `main`. Adds `KineticInput`, `Kinetic.inputs(...)`, `core/InputsPublisher`, `KineticGains` changes, and drive tuning steps (OctoQuad). `448b08c` and `cb29bbb` have the same `robot/src`. |
| `item/r3d` | 27 commits ahead. Adds `KineticRobot.java` (POIs from `robot3d.json`), the 3D Field page and widget, robot model import, official field CAD import (local only), Objects list, POI placement, replay bar range. |
| `item/practice2`, `item/dg` | Practice and Auto Builder work; Test Day and diagnostics (`TesterWatch`, Device Tester changes). |
| Template library copy | Byte-identical to `item/tpl` `448b08c`. The template's last commit message names `cb29bbb`; same library either way. |
| StarterBot library copy | 1.8.3 (team repo, read-only). |
| Skeleton `code/QueenBee` | No library copy; `KineticBridge.CHECKED_KINETIC_VERSION = "1.8.3"` with reflection calls written from the 1.8.1 contract. |

**Recommendation.** Pin Queen Bee to `item/tpl` `448b08c` now (what the template builds and tests against), record the
commit in a `KINETIC_VERSION.md` beside the copy, and re-pin when `item/tpl` and `item/r3d` merge and a tag is cut.
Never edit files inside the copied `com/kinetic` folder; a needed change becomes a gap request (section 20).

---

## 2. How a Kinetic robot project is laid out (the template) [VERIFY against INTEGRATION.md]

The template is a normal FTC SDK 12.0 project (AGP and Gradle as the SDK ships; JDK 17; CI on every push and pull
request runs `:TeamCode:assembleDebug` and `:TeamCode:testDebugUnitTest`). It is LOCAL ONLY (never pushed).

| Path | What it holds |
|---|---|
| `TeamCode/src/main/java/com/kinetic/**` | The Kinetic library copy (packages `com.kinetic`, `.adapt`, `.auto`, `.core`, `.ftc`, `.tuning`). Plain Java 8, Android API 24, no dependencies. |
| `TeamCode/kinetic.gradle` | Applied from `TeamCode/build.gradle`. On every build writes APK assets `kinetic/build.json` (commit, branch, dirty flag, time, user, host, last message, project) and `kinetic/source.zip` (`TeamCode/src/main/**`, files under 4 MB), so the app can show the code that is running. |
| `teamcode/Robot.java` (528 lines) | The whole robot, built once, updated once per loop (section 3). |
| `teamcode/RobotConstants.java` (902 lines) | Every value a team changes, nested classes `Team`, `Hardware`, `Drive`, `Localizer`, `Mechanisms.*`, `Vision`, `Field`, `Controls`, `Auto`, with `@KineticTunable` on each tunable field and MEASURE and TUNE marks in comments. |
| `teamcode/RobotState.java` | Plain public fields filled in place each loop: pose and its source (odometry or tag fix), vision decision, alliance, held count, mode, superstructure state. |
| `teamcode/Superstructure.java` (388 lines) | One state machine (IDLE, INTAKE, SCORE, STOW, EJECT) over whichever mechanisms are enabled, plus named commands `intake`, `score`, `stow`, `eject`. |
| `teamcode/subsystems/drive/` | `DriveIO`, `DriveIOHardware`, `MecanumDrive` (a `KineticDrivetrain`). |
| `teamcode/subsystems/localization/` | `Localizer` interface, `Localizers` factory (Pinpoint, OTOS, two- and three-dead-wheel), `VisionCorrection` (one correction path into the localizer). |
| `teamcode/subsystems/mechanisms/` | Lift, Arm, Flywheel, Turret, Intake, Claw (each with an IO interface and a hardware IO), `Homing`, `MechanismBattery`. |
| `teamcode/subsystems/vision/` | `Vision` (camera plus `KineticPoseEstimator`), `VisionIO`, `LimelightVisionIO`, `WebcamAprilTagVisionIO`. |
| `teamcode/subsystems/Leds.java`, `util/` | Lights by priority (`LedSignals`), `AllianceFlip`, `Debounce`, `GamepadEdges`, `SlewRateLimiter`, `Units`. |
| `teamcode/opmodes/` | `TeleOpMain` (iterative OpMode), `AutoMain` (extends `KineticAutoOpMode`), `VisionCheck`. |
| `TeamCode/src/test/**` | 235 JUnit 4 tests: `FakeRobotParts`, `RobotUpdateOrderTest` (order and zero allocation per loop), `RobotBuildTest`, `RobotConstantsTest`, `SuperstructureTest`, `OpModesTest`, controller tests for every mechanism with a `TestClock`, localizer and vision tests. |
| `TeamCode/src/main/assets/kinetic/` | Not present in the template. This is where the Auto Builder saves `kinetic.project.json`, `paths/*.kpath`, `autos/*.kauto`, and (with r3d) `robot/robot3d.json` plus the GLB. |

Not in `RobotConstants` by design: the Kinetic follower's gains and constraints, robot size, track width, wheelbase, max
wheel speed, and strafe multiplier. Those live in `kinetic.project.json`, where the Auto Builder and Drive Tuning read
and write them.

**For Queen Bee.** The user's rule is one config generated from the CAD files. The generator should also write the
robot block of `kinetic.project.json` (size, bumper, track width, wheelbase, wheel diameter, mass, tracking offset,
mechanism positions) so Kinetic's planner and collision checks use the same numbers as the code, with `provenance`
set to `estimated` until CAD approval and `measured` after (the robot block supports a provenance map with `measured`,
`datasheet`, `typed`, and `estimated`).

---

## 3. The Robot class, update order, and superstructure [VERIFY against INTEGRATION.md]

**Lifecycle (the same in every OpMode).** `Robot.create(hardwareMap)` in `init()` builds everything with the robot
still; `robot.update()` in `init_loop()` reads sensors and talks to the app with no mechanism moving;
`robot.start(mode)` at START; `robot.update()` each loop; `robot.stop()`.

**`Robot.Parts`.** An interface with one method per part (`hubs()`, `localizer()`, `drive(poseSource)`,
`vision(localizer)`, each mechanism, `leds()`). `HardwareParts` builds real ones from the hardware map; unit tests pass
`FakeRobotParts`; a simulator can pass its own. An enabled mechanism whose device is missing logs one plain line and
stays off, so INIT never crashes.

**`update()` order (fixed, tested).**
1. `clearBulkCache()` on every hub (MANUAL bulk caching), before any read.
2. Localizer update (applies any vision correction handed over last loop).
3. Vision update.
4. Drive update; after START, each enabled mechanism's update (each publishes its own topics), then the
   superstructure's automatic steps.
5. Fill `RobotState`.
6. Localizer, vision, and superstructure publish.
7. Lights.
8. `Kinetic.loop()` exactly once, last.

No allocation per loop in these classes; `RobotUpdateOrderTest` measures it with the desktop JVM's per-thread
allocation counter (`com.sun.management.ThreadMXBean.getThreadAllocatedBytes`, found by reflection).

**Pose resets.** `Robot.setPose` moves the localizer and resets vision's pose estimator together, and the drive given
to the auto runner resets through it, so a starting-pose reset is never counted as drift.

**Superstructure.** Drivers and autos ask for a job, not a motor. Automatic steps: INTAKE goes to STOW when the intake
sensor sees a piece; SCORE releases when every enabled lift, arm, and turret is at target and the flywheel is at speed.
Named commands map to the same states; a command none of whose mechanisms is enabled logs once and does nothing. The
held count is published as `Superstructure/HeldCount` with role `heldCount` only when a sensor makes it known.

**For Queen Bee.** Keep the lifecycle, `Parts`, the order, the one-correction-path rule, and the allocation test.
Queen Bee's superstructure needs more states (concept H: POLLEN, NECTAR, FLOWER, MANUAL modes; intake to 4 pieces under
G407; staged feed; shot window; FLOWER docking and pick), and the user's FRC style adds a CAD-derived clearance map
(lift height versus turret angle versus FLOWER tool swing). Register Queen Bee's named commands from the superstructure,
as the template does, so Auto Builder files and the adaptive planner call the same jobs.

---

## 4. Constants and tuning [VERIFY against INTEGRATION.md]

| Tool | Survives a restart | Use in Queen Bee |
|---|---|---|
| `Kinetic.tunables(QueenBeeConstants.class)` with `@KineticTunable(label, units, min, max, step, description, role, whileRunning, exclude)` | Yes, once saved on the robot; for good after **Write to code** | The one constants class (gains, setpoints, timings, limits, shot model coefficients). `whileRunning = false` for geometry, gearing, zeros, and limits. `exclude = true` for hardware names and generated CAD geometry. |
| `Kinetic.gains(name, defaults)` (7 volt gains, live topics) | No | Only during a tuning session; keep gains in `@KineticTunable(role = KineticRoles.GAIN)` fields and call `gains().set(...)` every loop, as the template does. |
| `Kinetic.pidf(name, ...)` | No | Avoid (same `<name>/kP` topics as `gains`). |
| `Kinetic.number`, `toggle`, `chooser`, `button` | No | Practice only. In competition mode they return their defaults. |
| `Kinetic.tunable(name, getter, setter, ...)` | No | Values living in an object (for example the shot solver's drag coefficient while testing). Setter runs on the calling thread. |
| `Kinetic.liveTuning(false)` | n/a | Lock all edits from the laptop (for drive practice with a fixed setup). |

Rules from the template: one field per line, a plain literal on the right (the app's writer replaces literals), no
`final` on tunables (javac inlines final values). Arrays (`double[]`, `double[][]`) are tunable, and a `double[][]` whose
name has SHOT, SHOOT, FLYWHEEL, or LAUNCH is found by the Shot table panel.

**Risk for matches.** Values saved on the robot from the laptop stay active in competition mode. The Driver Station
OpMode **Kinetic Competition Mode** lists them at INIT (the "tuning snapshot"). Queen Bee's guided Robot Check should
include a step: run it and confirm the snapshot is empty, or write the values to code first.

**Generated CAD config.** Fields generated from CAD should be `static final` or `exclude = true`, so nobody tunes a
measured geometry value live by accident; MEASURE, VERIFY, and TUNE marks in comments follow the user's FRC style.

---

## 5. Telemetry topics, roles, and the field draw [VERIFY against INTEGRATION.md]

Every call never throws, is cheap in loops (no allocation when a value did not change), works before the server starts,
and returns after one check in competition mode.

| Need | Call | Notes |
|---|---|---|
| Any value | `Kinetic.put(name, v[, units])`; `Kinetic.topic(name).units().label().role().group().meta()` once, then `.put(v)` each loop | Set metadata once in `init`. `put` of a List, Map, or Object converts every call: keep those out of the loop. |
| A subsystem prefix | `Kinetic.group("Turret")` | Short names inside a subsystem. |
| Inputs, AdvantageKit style | `Kinetic.inputs("Lift", inputs)` with `@KineticInput(role, units)` on public fields | `item/tpl` only. Reflection once per class; after that only changed values are put. Publish only: there is no replay that feeds logged inputs back into code. |
| Field frame | `Kinetic.setFieldFrame("pedro")` once, before any pose | Pedro: 0 to field size, origin at the red and audience corner. FTC frame is turned 90 degrees. |
| Robot outline | `Kinetic.setRobotExtents(front, rear, left, right)` | From the generated CAD config (tracking point is the Pinpoint center, not the box center). |
| Robot pose | `Kinetic.odometry("Robot").pose().velocity().tagsInView(n).send()`, or `KineticAdapters.pedro(follower)` | `tagsInView >= 1` draws a solid green tag fix; `0` an amber dashed estimate with an uncertainty ring. |
| Other poses | `Kinetic.pose(name, x, y, h[, tags][, frame])` | A topic may carry its own frame (a Limelight pose in the FTC frame on a Pedro robot). |
| Where the robot drives to | `Kinetic.targetPose(x, y, h)` | Dashed outline labeled Target. The Pedro adapter publishes the follower's closest pose with this role. |
| Paths and shapes | `Kinetic.path(name, xy)`; `Kinetic.field(name).rect().circle().line().poly().text().robot().send()` | Send static drawings once. |
| A planned auto | `Kinetic.route(name).name().alliance().totalSec().start().drive().intake().score().waitAt().park().marker().times().nominal().error().note().send()`; `Kinetic.routeStep(name, i)` | `.nominal()` marks a step decided at run time (dashed): right for the adaptive planner. Send a new plan only when it changes. |
| Status and log | `Kinetic.status(level, text)`, `Kinetic.log/info/warn/error`, `Kinetic.notify`, `Kinetic.mark(label)` | Marks are labeled ticks on recordings and tuning graphs; one log line each, so on events only. Log lines also go to the robot log in competition mode. |
| Controller labels | `Kinetic.controls("Queen Bee TeleOp").driver(...).operator(...).hold()/press()/toggle()/axis().initOnly().note()` | Up to 64 labels per map, 32 maps. Labels only; build them from the one bindings table. |
| Game counts | roles `heldCount` (meta `element` `pollen` or `nectar`), `launchCount`, `scoreCount` (meta `achievement`, `alliance`) | BIOBUZZ pack ids: elements `pollen`, `nectar`; achievements `leave`, `park`, `hiveTip`, `cellLeftover`, `flower`, `garden`. |
| Loop time | `Kinetic.loop()` once per loop | Publishes `Robot/LoopMs`, `LoopMsP95`, `LoopMsMax`, `LoopHz` once a second. In an iterative OpMode call it yourself, or the SDK's extra `telemetry.update()` halves the shown time. |

Units on the wire: inches and radians, headings counterclockwise; `tx` + is right (Limelight), `bearing` + is left (SDK).
Default dashboard tabs find data by role first, then by usual names, so role-tagged topics need no layout work.

**Queen Bee topic plan (names are proposals).** Keep the skeleton's `logic/telemetry/Topics` as the one name table, and
give each topic its role:

| Group | Topics (role) |
|---|---|
| `Robot` | `Field/Robot` via odometry (pose), `Robot/Velocity` (`chassisSpeeds`), `Robot/HeadingDeg` (`heading`), `Robot/Status` (`status`) |
| `Drive` | `Drive/*/power` (`wheelPower`), `Drive/Command` (`chassisCommand`), accel cap state |
| `Fused` | Queen Bee's own fused pose (see G9), source counts, wall-sensor gate decisions |
| `Walls` | four distances (mm or in, label the units), accepted flag per sensor, residual versus odometry |
| `Limelight` | `Kinetic.vision("Limelight")`: `valid`, `tx`, `ty`, `tags`, `tagCount`, `latencyMs`, `captureAgeMs`, `status`, robot pose computed by Queen Bee (section 10) |
| `Turret`, `Shooter`, `Hood`, `Lift`, `Intake`, `Indexer`, `Flower` | mechanism readouts from `KineticMechanismControl` (section 8), plus `heldCount` per element and `launchCount` |
| `Shot` | the shot solver's outputs: range, required exit speed, hood angle, turret lead, time of flight, predicted miss distance, "fire permitted" reason (see G2) |
| `Auto` | planner's chosen task, its expected points, alternatives (see G12), route plan `Field/Auto`, step `Field/AutoStep` |

---

## 6. Roles and adapters, including Pedro [VERIFY against INTEGRATION.md]

`com.kinetic.adapt.KineticAdapters` publishes objects a team already has with one line per loop, after the team's own
`update()`. All adapters use reflection only (no imports of Pedro, Road Runner, or SDK vendor classes), only read, never
throw, and allocate a few boxed numbers per call.

| Adapter | Publishes | Queen Bee use |
|---|---|---|
| `pedro(follower[, poseName, pathName])` | `Field/Robot` (frame `pedro`), `Robot/Velocity`, `Robot/HeadingDeg`, current path `Field/Path` (sent when it changes), `Field/RobotTarget` (closest pose, role `targetPose`) | Yes, once per loop after `follower.update()`. Verified by Kinetic against Pedro Pathing 3.0.1 (the StarterBot's version). |
| `pinpoint(driver[, name])` | `Field/Pinpoint`, velocity, heading, status | Optional, as a second trace to compare raw Pinpoint with Queen Bee's fused pose. |
| `limelight(ll, name, megaTag2)` | Vision leaves and the Limelight's own botpose | **Not for the robot pose:** Queen Bee's Limelight sits on the turret, so the Limelight's fixed robot-to-camera pose is wrong whenever the turret turns, unless the code updates it every frame. Publish through `Kinetic.vision("Limelight")` by hand with Queen Bee's own pose math (section 10). |
| `motor(name, m[, current])` | power, position, velocity (current costs one hub command per read) | Debug only. |
| `KineticCommands.foreign`, `KineticNamedCommands.registerForeign` | Run FTCLib, SolversLib, NextFTC 1, or Ivy commands inside Kinetic groups | Not needed unless Queen Bee uses Ivy (the StarterBot depends on `com.pedropathing.ivy:pedro:1.1.1`). |
| `KineticFtcLib`, `KineticPanels`, `KineticNextFtc`, `ftcDashboardPacket` | Other libraries | Not used. |

**Pedro and KineticAuto.** Kinetic's documented Pedro hookup (`KineticDrivetrains.robotRelative` with
`follower.setTeleOpDrive(...)`) makes Pedro the localizer and motor output only; Kinetic's `KineticHolonomicController`
does the following. Kinetic Drive Tuning can, separately, tune and validate a Pedro 3 or 2.x follower through its own
reflective `FollowerBridge` (internal). For Queen Bee (Pedro follows), see section 7 and gap G3.

---

## 7. KineticAuto: files, runner, planning, and control [VERIFY against INTEGRATION.md]

### 7.1 Files and the runner
- **Files:** `kinetic.project.json` (frame, field preset `biobuzz-2026`, field size 141.348 in, 6 tiles, robot block,
  default constraints, battery scale, alliance flip `none`, `mirrorX`, `mirrorY`, or `rotate180`, default alliance,
  controller gains, linked waypoints, keep-outs, wall margin, collision mode `warn` or `refuse`, named command info);
  `paths/<name>.kpath` (cubic Bezier waypoints with prev and next controls, rotation targets, event markers, constraint
  zones, point-towards zones); `autos/<name>.kauto` (a command tree: sequential, parallel, race, deadline, path, named,
  wait). The robot uses the newer of the APK asset copy and the SD card copy (`/sdcard/FIRST/kinetic/autos/`, written by
  **Send to robot**).
- **`KineticAutoOpMode`:** `init()` clears named commands, calls `registerCommands()`, `createDrivetrain()`,
  `configure(options)`, then `KineticAuto.configure`. `init_loop()` calls `KineticAuto.initLoop()` (choosers
  `Auto/Routine` and `Auto/Alliance`, hot reload at most once a second, route preview). `start()` checks, resets the
  pose, starts. `loop()` runs `KineticAuto.update()` then `onUpdate()`. Each stage catches its own errors.
- **Options:** `alliance`, `resetPose` (true), `collisionMode`, `chooserTopic` (`Auto/Routine`), `allianceChooser`,
  `publish`.
- **Runner topics:** `Field/Auto`, `Field/AutoStep`, `Field/AutoPose`, `Field/Target`, `Field/AutoTrajectory`,
  `Kinetic/Auto/Status|Name|Path|Time|Error/X|Y|Rotation|Distance|Commands|Autos|Warnings`.
- **Drivetrain interface:** `pose()` (inches, radians, project frame, called once per loop, a good place for the
  localizer's update), `setPose(x, y, h)`, `driveFieldRelative(vx, vy, omega)`. Ready adapters: `mecanum`,
  `robotRelative`, `tank`. `KineticMecanum.fromProject` reads max wheel speed, track width, wheelbase, strafe multiplier,
  and feedforward (power or volts units).

### 7.2 Planning and control pieces (all public, plain Java, never throw)
| Class | What it does | Numbers |
|---|---|---|
| `KineticPathfinder.find(name, sx, sy, sRotDeg, gx, gy, gRotDeg, project, alliance, autoPeriod)` | Grid A* around active keep-outs, string pulling, Bezier fit, clearance check with one tighter refit. Returns `Result` with a `KineticPath` (project frame), a warning ("tight"), or an error (no free space near start or goal, no route, too close, not a number). | Grid cell 2 in; inflation = farthest footprint corner from the tracking point plus 1 in; about 71 by 71 cells on a 141.348 in field [est]. Allocates per call (the grid). |
| `KineticTrajectoryGenerator.generate(path, project)` | Rotation track, per-sample constraints, forward and backward velocity profile, time integration. | Sampling 0.5 in; collision check step 0.02 s. |
| `KineticTrajectory` | Time-parameterized path; `sampleInto(t, out)` allocates nothing. | |
| `KineticHolonomicController` | Feedforward plus PID on x and y (shared) and rotation; live gains under `Auto/Controller/*`. | End tolerance 1.0 in and 2.0 deg, end timeout 0.5 s, integral caps 6 in/s and 0.5 rad/s. |
| `KineticKeepOut`, `KineticProject.activeKeepOuts(alliance, autoPeriod)` | Rectangles, circles, polygons with margin, per-alliance, AUTO-only, enabled flag, mirror link. Never flipped with paths. | |
| `KineticCollision.check(traj, pathName, project, alliance)`, `checkPath` | Swept robot footprint (with bumper and margin) against keep-outs and walls. | |
| `KineticFrames` | Pedro and FTC frame conversion, alliance flips. | Uses half the project's field size (70.674 in for 141.348), not Pedro's 72 (see risk R2). |
| `KineticCommands`, `KineticNamedCommands` | WPILib-style commands (`instant`, `run`, `runUntil`, `startEnd`, `waitSeconds`, `waitUntil`, `sequential`, `parallel`, `race`, `deadline`, `named`, `safe`), factory registration, command clock `nowS()` with `setClock` for tests and sims. | |
| `KineticAuto.pathCommand`, `autoCommand`, `pathfindTo(x, y, deg[, autoPeriod])`, `start(command)` | Build and run your own command tree from files or a live pathfind. | `pathfindTo` plans when it starts. There is no public "follow this in-memory `KineticPath`" call. |

### 7.3 How Queen Bee should use it
- **Mode 1 (adaptive planner).** Queen Bee's planner picks the next task (score, intake, FLOWER, park) from expected
  points per second. For the move it calls `KineticPathfinder.find` with the live pose and the task's goal, checks the
  result with `KineticTrajectoryGenerator` plus `KineticCollision` (cheap, already unit-tested in Kinetic), converts
  each cubic segment (anchor, next control, previous control of the next waypoint, next anchor) into a Pedro
  `BezierCurve` with four control points, and gives the chain to Pedro's follower with heading from the path's rotation
  targets [VERIFY Pedro 3 heading interpolation API]. Publish the plan with `Kinetic.route(...)` using `.nominal()` for
  steps still to be decided, and `Kinetic.routeStep` as it runs. Budget: run the pathfinder at a decision point, not
  every loop; measure it in JUnit (target under 10 ms on a laptop [est]; hub speed [VERIFY]), and move it to a worker
  thread with a handoff only if the hub misses the loop budget.
- **Mode 2 (ported StarterBot autos).** Port the best StarterBot routes as Queen Bee code routes (the skeleton's
  `RouteCatalog`), deterministic and unit-tested. Optionally keep a `.kpath` copy of each leg so the team can see and
  tweak them in the Auto Builder; Queen Bee then reads those files with `KineticPath.parse` and runs them through the
  same Pedro converter. Do not run them through `KineticAutoOpMode` until G3 lands.
- **Keep-outs.** Author the HIVE, FLOWERs, and the AUTO-only other half (G402 priority) as project keep-outs from
  Queen Bee's measured field numbers (not from the official field CAD). The same file then serves the Auto Builder's
  collision warnings and Queen Bee's planner.
- **TeleOp.** `pathfindTo(..., false)` style auto-drive to a scoring spot is possible with the Pedro converter; hand back
  to the driver when a stick moves (Kinetic's documented pattern).
- **Auto selection in matches.** Pick the route and alliance from the gamepad in INIT (the StarterBot's picker), and,
  when Kinetic autos are used at all, call `KineticAuto.load(name)` and `KineticAuto.setAlliance(...)` from that picker
  so competition mode cannot silently change them (bug B1).

---

## 8. Mechanisms and tuning tools [VERIFY against INTEGRATION.md]

**`KineticMechanismControl`** (`new KineticMechanismControl(name, type)` or the cached `Kinetic.mechanismControl`):
types LIFT, ARM, TURRET, FLYWHEEL, ROLLER; volts-based feedforward (kS, kV, kA, kG with gravity NONE, STATIC, or
COSINE) plus PID; trapezoid profile; battery filter (0.5 s); integral cap 2 V; soft limits; power cap; limit-switch
blocks; `continuous(period)` for slip rings; `velocityRamp(maxAccel)`; `bangBang(on, ffScale)` (needs FLOAT);
`atSpeedBand(below, above, floor)`; velocity-wrap fix for 16-bit hub velocity. `update(posTicks, velTicksPerSec,
volts)` returns the power; time step from the command clock (or passed in). Runs in competition mode; only publishing
stops. Publishes `Setpoint`, `Goal`, `Measured`, `Output`, `AtTarget`, `Error`, `Velocity`, `AppliedVolts`, and
`meta.mech`. Run motors in `RUN_WITHOUT_ENCODER` (the hub's own loop would stack).

**`KineticMechanismView`:** a Mechanism2d-style drawing (roots, ligaments, wheels; live and target values) as
`<name>/State`. **`KineticProfile`:** the trapezoid profile alone.

**Mechanisms page** (app): types Lift, Arm, Turret, Flywheel, Roller, Servo positions; Devices (motors with one encoder
motor, followers, optional limit switch, servo, feed device, motor model); Calibrate (sweep by hand, jog, travel, soft
limits 3% inside the stops); Check; Tune (Measure automatically: kS, kV, kA fits, flywheel spin-up, spin-down, and burst
with dip and recovery); Save (generates `<Name>Mechanism.java`, or values only). Library OpMode **Kinetic Mechanism
Tuning** runs the tests. Recordings get a **Model check** (R² of the measured model).

| Queen Bee mechanism | Kinetic fit | Notes and gaps |
|---|---|---|
| Turret (2 goBILDA continuous servos, Through Bore read through the `frontLeft` motor's encoder port, one hard stop, hand zero before AUTO, no homing in INIT) | `KineticMechanismControl` TURRET, `units("deg")`, `ticksPerUnit` from the 64T gear ratio [VERIFY], `softLimits` from the cable wrap (not `continuous`), output power written to both servos | The Mechanisms page expects the encoder on one of the mechanism's own motors and has no CR-servo position type (G7). Zero carried in a static field across OpModes, as the template's Turret does. |
| Flywheel and top roller (one motor, belted 0.900) | FLYWHEEL, `velocityRamp`, `atSpeedBand`, group named `Shooter` (or `.names("TargetTps", "VelocityTps", "AtSpeed")`) so the Flywheel tuner, Shot table, and Shot session find it | Two game pieces need two shot rows or a piece column (G6). Speed setpoint comes from the shot solver, not a table. |
| Hood (servo, Axon with feedback) | Servo positions type; `KineticMechanismView` ligament; analog feedback shows as `HW/<name>/voltage` on a robot | |
| Lift (hard stops only, soft limits 0 to 146 mm) | LIFT, `units("in")` (Kinetic has in, deg, rev, ticks only: 146 mm = 5.75 in), gravity STATIC | |
| Intake rollers | ROLLER (power or velocity) | |
| Indexer and gate | ROLLER for rollers, Servo positions for the gate | No indexer type (G8, low priority). |
| FLOWER tool (swing, bolt, shovel) | ARM or Servo positions per joint | |
| Drive | Kinetic **Drive Tuning** page (OpMode **Kinetic Drive Tuning**): IMU, localization, ramps, coast, follow and validation tests; supports a Pedro 3 or 2.x follower through "your own follower"; writes values into code with backups | Use it for Pedro's constants. The TeleOp acceleration caps (0.328 g lift down, 0.284 g lift up) stay Queen Bee tunables. |

---

## 9. Drive tuning, Test Day, Practice Match, Controllers [VERIFY against INTEGRATION.md]

- **Test Day** turns any Markdown checklist (`docs/TEST_DAY.md` by default; `- [ ] **n.n** text`, indented
  "You should see" and "If not" lines, `> **STOP**` boxes, `____` fill-ins) into a live checklist with an exported
  report. Queen Bee's guided Robot Check and pre-match checklist can be written once in this format and used both on the
  Driver Station (the Robot Check OpMode) and in Kinetic.
- **Practice Match** runs the BIOBUZZ clock (AUTO 30 s, transition 8 s, TELEOP 120 s), scores from the season pack, and
  reads the robot's `scoreCount`, `launchCount`, and `heldCount` topics as chips to confirm. Kinetic's own simulator
  feeds it as source **Simulator**; a team's sim cannot yet (G1).
- **Controllers** shows `Kinetic.controls` labels on controller diagrams and prints a sheet; the gamepad monitor shows
  real gamepads on request. Queen Bee keeps the StarterBot layout; generate the labels and the booklet table from one
  bindings table (the user's FRC rule: one bindings file, holds not toggles).

---

## 10. Vision and pose fusion [VERIFY against INTEGRATION.md]

**`Kinetic.vision(name)`** stages `valid`, `target(tx, ty, ta)`, `tags`, `tagCount`, `tag(id, range, bearing, yaw)`,
`latencyMs`, `fps`, `status`, `robotPose`, `robotPoseAlt`, `stdDevs`, `captureAgeMs`, `pipeline`, `imageSize`, up to 16
`detection(...)` and `box(...)` entries, then `send()`.

**`KineticPoseEstimator`** (on `main` and `item/tpl`, not in the v1.8.3 tag) fuses odometry with vision poses: SHADOW
(default; publishes what it would do) or APPLY (your code applies `correctionX/Y/Heading`); gates `maxAgeMs`,
`maxRangeIn`, `maxJumpIn`, `maxSpinDegPerSec`, `maxSpeedInPerSec`, `minArea`, `allowedTags`, `fieldBounds`,
`minIntervalMs`; trust `odometryStdDevs`, `visionStdDevs`, `multiTagScale` (0.25), `distanceScaleIn2` (46,500 in²),
`bufferSeconds` (1.5 s); publishes `Field/<name>` (role `fusedPose`), `<name>/decision`, `counts`, `correction`,
`mode`, `stdDevs`. No allocation per loop. The template's `Vision` runs it in SHADOW unless
`FUSION_ENABLED` is true, and hands corrections to one `VisionCorrection` path.

**For Queen Bee.** Queen Bee's fusion is wider than Kinetic's estimator: Pinpoint odometry, four wall sensors (gated
against odometry by about +/-30 mm, median of 3 to 5), contact re-anchors, and Limelight fixes from a turret-mounted
camera (the skeleton's `LimelightGeometry`, `TagBearingFix`, `PoseHistory`). Recommendation:
1. Queen Bee's own `OdometryCorrection` stays the authority (it never writes the Pinpoint in play).
2. Feed Queen Bee's Limelight robot poses (computed with the turret angle and lift height at capture time) into a
   `KineticPoseEstimator("KFused")` in SHADOW as a cross-check and to light up the Vision page's Fusion card. Its name
   must differ from every camera name.
3. Publish Queen Bee's fused pose as its own pose topic and ask for a way to tag it `fusedPose` (G9).
4. Publish wall-sensor readings and their gate decisions as plain topics until a range-sensor role exists (G10).
5. "Fire only with a recent fix": publish the fix age and the permit reason so the drive team sees why the robot
   holds fire.

---

## 11. Shooter tools and the physics shot model [VERIFY against INTEGRATION.md]

| Kinetic tool | What it assumes | Fit for Queen Bee |
|---|---|---|
| Shot table panel | A tunable `double[][]` `{distance, speed}` the robot interpolates; record rows at the live range | Queen Bee replaces tables with a physics solver. Keep a small table only as the measured truth the solver is checked against (and as the fallback mode). |
| Shot session | Records range, target speed, dip, battery, pose, match time; results Into CELL, Bounced out, Missed HIVE, Wrong CELL; exports CSV and Markdown | Very useful for the team's slow-motion and make-rate tests. Add the piece type and the solver's predicted miss in the note until G6 lands. |
| Flywheel tuner and flywheel tools | Speed-up, spin-down, burst dip and recovery, suggested at-speed band | Use as is for the flywheel. |
| Trajectory estimate (app, `tuning/trajectory.ts`) | Fixed launch angle, exit speed = wheel surface speed times an efficiency (default 0.5), optional quadratic drag (`dragK` 0.0006 per in), no spin or lift, no robot velocity | Too simple for Queen Bee. Do not tune against it; Queen Bee's solver is the model. |

**Queen Bee publishes (proposal):** `Shot/RangeIn`, `Shot/ExitSpeedIps`, `Shot/HoodDeg`, `Shot/TurretLeadDeg`,
`Shot/TimeOfFlightS`, `Shot/ApexIn`, `Shot/EntryAngleDeg`, `Shot/PredictedMissIn`, `Shot/Piece` (POLLEN or NECTAR),
`Shot/Permit` (text reason), `Shot/SolveMs`, and `Kinetic.mark("Shot n")` at each release. Until G2, also draw the
predicted ground track with `Kinetic.path("Shot/Track", xy)` and the landing point with a `Kinetic.field` circle.

---

## 12. Competition mode and R704 [VERIFY against INTEGRATION.md]

- **Rule (TU13).** R704.D: no third-party dashboard streaming and no continuous video in matches; robot control,
  debugging data, and telemetry go only through the Driver Station app. TU13 changes nothing for Queen Bee here
  (`MANUAL-TU13.md`). Kinetic's own docs still cite TU11 (G14, docs only). [VERIFY TU13 wording before each event]
- **What competition mode does.** Turned on by the Driver Station OpMode **Kinetic Competition Mode** (writes or deletes
  `/sdcard/FIRST/kinetic.competition`), by the flag file, or by `Kinetic.competitionMode(true)` in code; any one source
  turns it on. The server stops (a connected laptop is told, then dropped within 250 ms; port 5810 closes); every call
  returns after one check; inputs return their defaults; `button` is false. Still working: OpModes, Driver Station
  telemetry, `Kinetic.tunables` and saved values, `KineticMechanismControl` and `KineticPoseEstimator` math, log lines
  to the robot log.
- **Queen Bee rules.**
  1. No robot behavior may depend on a value from the laptop. Every chooser, number, toggle, and button has a safe
     default and a Driver Station path (gamepad in INIT).
  2. Match OpModes behave the same with Kinetic on or off; a JUnit test runs a whole sim match with competition mode on
     and compares the robot's decisions with a run with it off.
  3. Pre-event checklist: turn on competition mode with the Driver Station OpMode, read its tuning snapshot, confirm it
     is empty or written to code, and keep laptops off the robot Wi-Fi.
  4. Do not call `Kinetic.competitionMode(true)` from match OpModes by default: it lasts until the app restarts and
     would also block pit tuning. Offer it as a `MATCH_LOCK` constant the team can turn on for events [Inference].
  5. Telemetry budget in matches: Driver Station telemetry only, short (the drive team booklet's screen).

---

## 13. Logs, recordings, and replay [VERIFY against INTEGRATION.md]

- **Recordings** are made on the laptop (JSON Lines: `{"lt", "m"}` per robot message, plus marks and link latency), so
  they exist only when a laptop is connected, never in matches. **Replay** plays one through the whole app.
- **WPILOG.** Export any recording to WPILOG (poses in meters by default, or inches; entry metadata JSON with `source`
  `kinetic`, kind, role, group, units, frame), and **Open file…** reads `.wpilog` from other tools (each entry becomes a
  topic; unknown types skipped).
- **Robot log and match logs** are read from the robot (`/api/logs/*`), including the SDK's match logs.
- **Marks** (`Kinetic.mark`) become Robot marks; **Model check** and **Step response** analyze mechanisms in recordings.
- **For Queen Bee.** For post-match review, Queen Bee should keep its own on-robot input log to the SD card during
  matches (local files are not wireless streaming [VERIFY TU13 R704.D]), written in WPILOG so Kinetic (and AdvantageScope,
  the user's FRC tool) can open it. See G11 for asking Kinetic to own this.

---

## 14. The desktop simulator (what it is and is not) [VERIFY against INTEGRATION.md]

- **What it is.** `robot/sim` (`run-sim.ps1` or `.sh`; plain `javac`, JDK 17 preferred) runs the real Kinetic core on
  the laptop with **fake OpModes of a built-in demo shooter robot**, physics plants (drive, flywheel with game-piece
  load, lift, arm, turret, battery, encoders, motor catalog), a simulated Limelight (pinhole model, `--sim-camera`,
  `--tag-layout`), a fake Limelight REST server, hub faults, `--headless` with simulated time, `--speed max`, and
  profiles `demo`, `drive` (Drive Tuning on a simulated mecanum drive with fake Pedro 3, Pedro 2, and Road Runner
  projects), and `mechanisms`. The app connects to `localhost:5810`.
- **What it is not.** It does not run a team's TeamCode. `--source` only serves the folder as `/api/source.zip`. The
  call that starts the server on a laptop (`KineticCore.startOnFirstFree`) and the OpMode control and sim hooks
  (`OpModeControl`, `SimHandler`) are in `com.kinetic.core`, which Kinetic marks internal.
- **What a team sim can use today (public).** The whole `com.kinetic` API runs on a desktop JVM (Kinetic's 98 test
  classes and the template's 235 tests do this). `KineticCommands.setClock(clock)` drives every Kinetic timer
  (commands, mechanism control time steps) from a sim clock. `Robot.Parts` lets a sim pass simulated parts.

**Queen Bee's match sim (plan).** A plain JVM program and JUnit harness in Queen Bee's repo:
1. Sim IOs behind every IO interface (drive and Pinpoint, wall sensors with 25 deg cones and noise, Limelight on the
   turret with latency, flywheel with ball load, turret servos and encoder, lift, intake, indexer sensors, FLOWER tool).
2. A field and game model built from Queen Bee's measured field numbers (never from the official field CAD): balls,
   HIVE cells, FLOWERs, scoring per the season rules, a 30 s AUTO, 8 s transition, 120 s TELEOP.
3. A ball-flight model shared with the robot's solver code, plus independent noise (exit speed spread, spin spread), so
   the sim tests the solver instead of agreeing with itself.
4. The real Queen Bee `Robot`, superstructure, planner, and OpModes on a sim clock (`KineticCommands.setClock` plus
   Queen Bee's own clock interface), deterministic with a seed.
5. JUnit: loop-time budgets per subsystem and per loop, zero allocation per loop, whole-match regression scores, and
   R704 parity (Kinetic on versus off).
6. Viewing: live in Kinetic needs G1. Until then, write a WPILOG file per sim run (topics with Kinetic entry metadata so
   poses draw on the Field widget) and open it with **Open file…** and **Replay** [VERIFY that a non-Kinetic WPILOG with
   that metadata round-trips as poses].

---

## 15. Robot 3D and the 3D field (unmerged `item/r3d`) [VERIFY against INTEGRATION.md]

- **3D Field page and widget:** robot model import (STEP, STL, OBJ, glTF/GLB, 3MF, or an AdvantageScope robot folder)
  saved as one GLB plus `robot3d.json` (format `kinetic.robot3d/1`) in `TeamCode/src/main/assets/kinetic/robot/`;
  alignment (origin at the tracking point, +X forward, +Y left, +Z up, inches); parts panel; components that bind CAD
  parts to topics (rotate or slide) so the model moves; POIs (`camera`, `intake`, `shooterExit`, `sensor`, `wheel`,
  `centerOfMass`, `custom`, with camera field of view); Objects list (robots, ghosts, trajectories, component sets);
  layers including route ribbons, keep-out volumes, and a shot arc; official field CAD import from the user's own
  download, local only, never shipped; Kinetic's own BIOBUZZ 3D preset from measured dimensions (field 141.348 in, tile
  seams, wall heights, HIVE cells and openings).
- **`KineticRobot.poi(name)`** reads POIs on the robot (APK copy or storage copy, newer wins); null when missing; works
  in competition mode.
- **The 3D shot arc today:** starts at the shooter-exit POI placed at the robot pose; aims at the nearest
  upward-facing cell of the alliance; bearing assumed straight at the cell; flight from the app's 2D model (section 11)
  using the flywheel's measured or target speed; label says through the opening or misses. It cannot show a turret lead
  while moving, robot velocity, spin, hood angle, two piece types, or a POI that moves with the turret and lift.

**For Queen Bee.** The CAD-generated config is the source of every offset. When r3d lands: export Queen Bee's own robot
CAD (team-owned, fine to share) as STEP with parts named `Turret`, `Hood`, `Lift`, `FlowerTool`, `Intake`; bind
components to `Turret/Measured`, `Hood/...`, `Lift/Measured`; add POIs for the shooter exit, the Limelight, the four
wall sensors, and the intake mouth; and add a JUnit test that compares `KineticRobot.poi(...)` with the generated config
(within 0.1 in [est]) so a stale model is caught.

---

## 16. Tests worth copying [VERIFY against INTEGRATION.md]

- **Kinetic** (`robot/test`, 98 test classes, JUnit 4, plain `javac`; `robot/sim/test` drive rigs and fixtures): wire
  shape of every API call, allocation of cached handles, competition mode for every API family, adapters against fakes,
  Auto Builder runtime with shared file fixtures (pathfinder, trajectory, collision, frames), mechanism control.
- **Template** (235 tests through Gradle): update order, zero allocation per loop (ThreadMXBean), build with missing
  devices, constants rules (annotations valid, no `final` tunables), superstructure transitions, each controller with
  a test clock, localizers, vision fusion.
- **Queen Bee adds:** loop-time budgets (per subsystem and whole loop, measured over many loops, fail above budget),
  shot solver known-answer tests against hand calculations, pathfinder-to-Pedro conversion tests (shape error under
  0.25 in [est]), frame conversion known answers (R2), whole-match sim regressions, competition-mode parity, and a
  `KineticPath.parse` check of every committed `.kpath` and `.kauto` file (`KineticCollision.checkPath` clean).

---

## 17. Exactly how Queen Bee should integrate [VERIFY against INTEGRATION.md]

**Extend or copy (from the template, adapted):**
- `Robot` with `Parts` (hardware, sim, fakes), fixed `update()` order, `Kinetic.loop()` last, `RobotState`.
- `Superstructure` with Queen Bee states and a CAD clearance map; `registerNamedCommands()` for every job.
- `QueenBeeConstants` with `@KineticTunable`, registered once with `Kinetic.tunables(...)` at robot build (after
  which saved values apply before anything reads them); generated CAD geometry excluded.
- One IO interface per mechanism with an inputs object published by `Kinetic.inputs(group, inputs)`.
- The template's `Leds` priority pattern and `GamepadEdges`.

**Call (per subsystem):**
- App start (`@OnCreateEventLoop`, as the skeleton's `DashboardSetup` does): `Kinetic.setFieldFrame("pedro")`,
  `Kinetic.setRobotExtents(...)` from the generated config, `Kinetic.tunables(QueenBeeConstants.class)`,
  `Kinetic.controls(...)` maps.
- Drive: `follower.update()` then `KineticAdapters.pedro(follower)`; `Kinetic.drive("Drive").wheels(...).command(...).send()`.
- Pose: Queen Bee fusion, then `Kinetic.odometry("Robot")...tagsInView(n).send()` with the fused pose, and a SHADOW
  `KineticPoseEstimator` for the Limelight cross-check.
- Vision: `Kinetic.vision("Limelight")` filled by hand (turret-aware).
- Turret, Shooter, Lift, Intake, Indexer, FLOWER: `new KineticMechanismControl(name, type)` per mechanism with gains
  from tunable fields set every loop; `KineticMechanismView` drawings; `Kinetic.inputs` for raw inputs.
- Shot solver: `Shot/*` topics, marks at release, the 2D track drawing until G2.
- Auto: Queen Bee planner and runner; `KineticPathfinder` plus Pedro converter; `Kinetic.route(...)` and `routeStep`;
  `Kinetic.targetPose`; gamepad picker for the route and alliance.
- Game counts: `heldCount` per element, `launchCount`, and `scoreCount` when a tip sensor or the camera sees one.
- Every loop: `Kinetic.loop()` last. All Kinetic calls from the OpMode thread.

**Do not:** use the Limelight adapter's robot pose; use `KineticAutoOpMode` for match autos before G3 and B1 are
settled; put Queen Bee names or numbers in any Kinetic file; use the app's Trajectory estimate as the shot model.

---

## 18. Risks found while reading [VERIFY against INTEGRATION.md]

| Id | Risk | What to do |
|---|---|---|
| R1 | KineticAuto with Pedro follows with Kinetic's controller, not Pedro's. | Queen Bee runner plus G3. |
| R2 | Frame conversion uses half the project field size (70.674 in for 141.348 in); Pedro's own FTC conversion uses 72 in. A Limelight FTC-frame pose converted by one and compared with the other is off by about 1.3 in [Inference]. | Pick one field size for Queen Bee (from `field_official.json` when present), set it in `kinetic.project.json`, and add known-answer tests for every conversion path. |
| R3 | Saved tunable values stay active in matches. | Robot Check step with the Competition Mode OpMode's snapshot. |
| R4 | Adapters allocate a few boxed numbers per call. | Exclude adapter calls from the zero-allocation test, or keep the Pedro adapter and measure its cost. |
| R5 | Robot 3D, `Kinetic.inputs`, and the pose estimator are not in the published v1.8.3. | Pin `item/tpl` now; design so r3d drops in. |
| R6 | The pathfinder allocates a grid per call. | Call at decisions only; budget it in JUnit. |

---

## 19. Bugs and doc mismatches to report (with repro) [VERIFY against INTEGRATION.md]

| Id | What | Repro (generic) |
|---|---|---|
| B1 | **Likely bug, found by reading code, not run.** In competition mode `Kinetic.chooser` returns its default, so the template's `AutoMain` cannot pick an auto or an alliance from the Driver Station: `seedChoosers` has no effect, `KineticAuto.chooser()` falls back to the first auto in the list, and `alliance()` falls back to the project's default alliance. A blue-alliance match would run the first auto flipped for the default alliance. | Template project with two autos and `allianceFlip` `rotate180`, default alliance red. Turn on competition mode (flag file). INIT `Auto`. Expected: a Driver Station way to choose, or at least `RobotConstants.Auto.DEFAULT_AUTO` and `CHOOSER_ALLIANCE`. Actual (by reading `KineticAuto.chooser`, `alliance`, `Kinetic.chooser`): the first auto and red. Suggest a gamepad picker in `KineticAutoOpMode` during INIT, or `load`/`setAlliance` from the template's constants when `Kinetic.isCompetitionMode()`. |
| B2 | Docs on `main` describe `KineticPoseEstimator` (robot-api.md, vision.md) while the published v1.8.3 library lacks it; `KineticCore.VERSION` is `1.8.3` on `main`, `item/tpl`, and v1.8.3 alike, so a copy cannot tell which it has. | Compare `git show v1.8.3:robot/src/com/kinetic/KineticPoseEstimator.java` (missing) with docs on `main`. Suggest a build id next to `VERSION`. |
| B3 | Template commit `23035b4` says "library copy to item/tpl cb29bbb"; the copy equals `448b08c` (same `robot/src` as `cb29bbb`). Harmless, but the pin should name the merge commit. | `diff -rq` of the template copy against `git archive 448b08c robot/src/com/kinetic`. |
| B4 | Kinetic's match-rules section cites Competition Manual TU11; TU13 is current. | Docs only. |

---

## 20. Gap requests for the Kinetic session (generic, any team) [VERIFY against INTEGRATION.md]

Each has a use case with round numbers and the interim Queen Bee adapter (marked for removal).

| Id | Request | Use case (generic) | Interim in Queen Bee |
|---|---|---|---|
| G1 | **Public desktop host for team code:** start the Kinetic server inside a team's own JVM sim (port, storage folder, sim flag in hello, OpMode list and INIT/START/STOP control, simulated clock). | A team runs its real robot code against its own physics sim at 4 times real time and wants the Field, graphs, Practice Match (source Simulator), and Replay to work as with a robot. | Headless sim writes a WPILOG per run, opened with **Open file…** and **Replay**. No use of `com.kinetic.core`. |
| G2 | **Robot-published shot prediction for the 2D and 3D views:** a role (for example `shotPrediction`) carrying the launch point (x, y, z), launch velocity vector, spin rate and axis, piece type, aim point, predicted 3D polyline (for example 60 points), predicted outcome, and miss distance; the app draws it as the robot computed it, and the Shot session stores it with the measured result. Also a POI that moves with a component (a shooter exit on a turret that also rides a lift). | A turret shooter on a lift shoots while driving at 30 in/s; its exit point rises 6 in and turns 90 degrees; the robot's solver leads the target by 8 degrees and uses 300 rpm of backspin. The app's arc from flywheel speed cannot show that. | `Shot/*` number topics, `Kinetic.path("Shot/Track")` ground track, a landing circle with `Kinetic.field`, marks at release. |
| G3 | **External follower for KineticAuto:** an interface the runner calls with each path (cubic Beziers, rotation targets, constraints, event marker times) so a team's own follower (Pedro, Road Runner) drives it, plus a public `followPath(KineticPath)` command for pathfinder results. | A team tuned its Pedro follower and wants Auto Builder autos and `pathfindTo` to use it, with markers firing at the same times. | Queen Bee's converter from `KineticPath` to Pedro `BezierCurve` chains, and its own marker timing. |
| G4 | Merge and tag `item/tpl` (`Kinetic.inputs`) and `item/r3d` (`KineticRobot.poi`). | Any team using IO layers and the 3D page. | Pin `item/tpl` `448b08c`; read offsets from the generated config only. |
| G5 | **Moving camera support:** a robot-to-camera pose per frame (turret angle, lift height) for the Vision page checks, MegaTag comparisons, and the 3D camera frustum. | A Limelight on a turret that turns 180 degrees; the fixed camera pose makes every robot pose wrong while it turns. | Queen Bee computes the robot pose itself and fills `Kinetic.vision` by hand. |
| G6 | **Two game pieces in shooter tools:** per-element shot rows or a piece column in the Shot table and Shot session, and per-element launch counts in the tip assist. | A game with a 3 in piece and a 4 in piece shot from the same flywheel at different speeds. | Piece type in the session note; two tables if a fallback table is kept. |
| G7 | **Mechanisms page for a CR-servo position mechanism with an external encoder:** outputs on 2 continuous servos, the encoder on another device's encoder port, hand zero on a hard stop. | A turret on 2 continuous servos with a through-bore encoder read through a drive motor's unused encoder port. | Queen Bee tunes the turret with its own test OpMode and the tuning graphs. |
| G8 | Indexer type (sensors, staged pieces, feed) on the Mechanisms page. Low priority. | A 4-slot indexer with 2 color sensors and a gate. | Roller plus servo positions. |
| G9 | **Publish a pose with a role** (for example `Kinetic.odometry(name).role(KineticRoles.FUSED_POSE)`), so a team's own fusion shows as the fused trace. | A team fuses odometry, 4 distance sensors, and a camera itself. | Plain pose topic named `Fused`. [VERIFY whether `Kinetic.topic("Field/Fused").role(...)` already works on a pose topic] |
| G10 | **Range sensors on the Field widget:** a role for a distance sensor with its mount pose, cone (for example 25 degrees), and reading, drawn as a ray, with accepted or rejected state. | 4 wall-distance sensors used to correct odometry near walls. | Number topics per sensor plus a `Kinetic.field` drawing sent at most 5 times a second [est]. |
| G11 | **On-robot input log in competition mode** (local file, WPILOG, no network), listed by the Logs page afterward. | Review a match's inputs and decisions after the match, when no laptop was connected. | Queen Bee writes its own WPILOG to the SD card. [VERIFY TU13 R704.D allows local logging] |
| G12 | **Planner view:** a way to show a live planner's candidate tasks with their scores (for example 3 candidates, points per second) next to the route. | An adaptive auto that re-plans after each task. | `Auto/Candidates` text list and `Auto/CandidateScores` number list. |
| G13 | Competition-safe auto selection in `KineticAutoOpMode` (see B1). | Any team running Auto Builder autos at an event. | Queen Bee's gamepad picker. |
| G14 | Update the docs' manual references from TU11 to the current Team Update. | Docs only. | None. |

---

## 21. What is missing, in one place

**For the 3D shot view:** `item/r3d` merged (G4); Queen Bee's robot CAD imported with named, bound components; POIs
for the shooter exit and camera that move with the turret and lift (G2, G5); a robot-published shot prediction role
(G2); the Shot session storing predicted versus measured (G2, G6).

**For the match sim:** a public desktop host so the Kinetic app can watch Queen Bee's own sim live (G1); until then,
WPILOG files from the sim and Replay. Everything else (sim IOs, physics, game model, scoring, deterministic clock,
budgets) is Queen Bee's own work, built on `Robot.Parts`, the IO layers, and `KineticCommands.setClock`.

## 22. Open questions

1. Kinetic session: is pinning `item/tpl` `448b08c` right, or will a tag come first? What is the sync command?
2. Kinetic session: confirm B1 with a JVM test, and say which of G1 to G14 fit Kinetic's plans.
3. User: is the Pedro converter (section 7.3) acceptable as the interim, given G3 may take a while?
4. User: should the sim's WPILOG files also target AdvantageScope (meters, its 3D field), or Kinetic only?
5. Field size for frames (R2): 141.348 in from Kinetic's measured preset, or the value in `field_official.json` once
   the parallel workflow writes it.
