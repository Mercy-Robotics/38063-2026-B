# Requests to Kinetic from a robot team using the pre-release library

Status: OPEN LIST, updated 2026-12-11 after Kinetic's FINAL integration guide, roadmap, and beta-test list (pin
`lib/qb-prerelease` at 7128e3c, library tree 7eaa9c5). For the Kinetic Dashboard session. Answers go in the Kinetic
session's own reply file. The "Status" section below records what the final files already answered.

## How to read this list

- **Generic by rule.** Every request is written for any FTC team: no team number, robot name, or exact robot value.
  Example numbers are round. Where a request mentions a library (Pedro Pathing, Road Runner, Limelight), it is because
  many teams use it.
- **Source of the facts.** Kinetic behavior below was first read in Kinetic's source at `item/tpl` `448b08c` (and,
  read-only, `item/r3d` and `item/dg`), not run, unless the line says a test measured it, and then checked against the
  final integration guide for the 7128e3c pin. Please correct anything still out of date in the reply.
- **Format.** Each request has a use case, a proposed generic API (a suggestion, not a demand; Kinetic's own design
  wins), a priority, and the temporary adapter the requesting team keeps until it lands (marked for removal in its
  code). Each request can also be answered "already exists" with a pointer.
- **Priorities.**
  - **P1:** safety, or a wrong result any team could hit in a match.
  - **P2:** saves teams a sizable adapter, or enables a workflow Kinetic already half supports.
  - **P3:** nice to have.
- **Ids.** G = gap, B = bug or doc mismatch (with repro), F = pattern from FRC practice that could help Kinetic,
  K = question, T = field tests the team can run for Kinetic.

## Summary

| Id | Request | Priority |
|---|---|---|
| G1 | Public desktop host so a team's own sim shows live in the app | P2 |
| G2 | Robot-published shot prediction for the 2D and 3D views, and POIs that move with a component | P2 |
| G3 | External follower for KineticAuto, and `followPath(KineticPath)` | P2 |
| G4 | A release that includes inputs publishing and robot POIs | P3 |
| G5 | Moving camera: a robot-to-camera pose per frame | P2 |
| G6 | Two game pieces in the shooter tools | P2 |
| G7 | Position mechanism on continuous servos with an encoder on another device's port | P2 |
| G8 | Indexer mechanism type | P3 |
| G9 | A public pose call with a role (team-made fused pose) | P2 |
| G10 | Range sensors on the Field widget | P2 |
| G11 | On-robot log in competition mode, listed by the Logs page afterward | P3 |
| G12 | Planner candidates view | P3 |
| G13 | Competition-safe auto selection (fixes B1) | P1 |
| G14 | Docs: cite the current Team Update | P3 |
| G15 | Public sim plant kit | P3 |
| G16 | Read, decide, write order in the starter template | P3 |
| G17 | `KineticAuto.start(command)` with an external drive (folded into G3) | P3 |
| G18 | Public access to the loaded auto's paths (folded into G3) | P3 |
| G19 | Loop section timers and hardware transaction counts | P2 |
| G20 | Shot session: predicted miss and piece type fields | P2 |
| G21 | Pathfinder with a reusable grid (no allocation per call) | P2 |
| G22 | Thread-safety statement for the planning classes | P1 |
| G23 | Tunable changes applied at a loop boundary, with a sequence number | P2 |
| G24 | Config hash on saved tuning | P2 |
| G25 | Public tuning override count and snapshot | P2 |
| G26 | Safety preamble for library OpModes that move hardware | P1 |
| G27 | Pure parse of `robot3d.json` for desktop tests | P3 |
| G28 | Allocation-free pose publishing | P3 |
| G29 | Library build id and a copy manifest | P2 |
| G30 | Goal velocity input for position controllers that track a moving target | P2 |
| G31 | Partner and dynamic obstacles, with time windows, in the pathfinder | P2 |
| G32 | Model-based flywheel speed estimate for low-count encoders | P3 |
| B1 | Choosers return defaults in competition mode, so the template's auto picks the first auto and the default alliance | P1 |
| B2 | The version string cannot tell library copies apart | P2 |
| B3 | Template commit message names a different commit than the copy | P3 |
| B4 | Docs cite an older Team Update | P3 |
| B5 | `Kinetic.pose` allocates on every call | P3 |
| B6 | `TunableListener` thread not documented; two Javadocs disagree | P3 |
| F1 to F16 | Patterns from FRC practice | P3 |
| K1 to K8 | Questions | |
| T1 to T10 | Field tests the team can run for Kinetic | |

## Status after the final Kinetic files (2026-12-11)

What the team does now for each request. "Built by the team" means the roadmap plans no Kinetic item, so the team
keeps its own code and the request stays open.

| Id | Answer from the final files | What the team does |
|---|---|---|
| G1 | A public host is planned as an example host in 1.10.0; running a team's own OpModes in Kinetic's sim is not planned | Uses the internal `KineticCore` SPI from one desktop-only class, marked Moving, re-checked at every pin |
| G2 | The 3D view draws a game-piece `[x, y, z, ...]` array in inches in 1.9.0 | Publishes that array; the curve topic stays open |
| G3, G17, G18 | No converter planned; the Pedro adapter only publishes | Built by the team |
| G4 | The pin has inputs publishing and robot POIs | Answered |
| G5 | The camera-pose helper is held | Built by the team |
| G6, G20 | Shot analytics in 1.10.0 | Built by the team until then; uses Kinetic's if they cover it |
| G7 | TURRET control with `continuous()` exists; page tuning for continuous servos is not planned | Uses the control with soft limits, not `continuous()` (the turret has hard stops and a cable wrap); builds its own tuning OpMode |
| G8 to G13, G19, G23, G24, G26 to G28, G30 | Not planned | Built by the team; requests stay open |
| G15 | Mechanism testkit (`KineticSimHardware`) in 1.10.0 | Waits for it for mechanisms; builds drive and ball plants |
| G21 | Live pathfinding is supported; grid reuse is not planned | Calls it once per request, never per loop; request stays open |
| G22 | Put and topic calls are thread-safe; planning classes are safe with one instance per thread | Proves it with a two-thread JUnit test, then plans on a worker |
| G25 | Settings snapshot in 1.10.0 | Waits for it |
| G29 | Copy command and tree hash, with a `copyMatchesPin()` JUnit pattern | Answered (the team uses `kinetic.pin`) |
| G31, G32 | New in this update | Built by the team |
| K1, K5 | Answered by the integration guide (copy command) and the roadmap (releases) | Closed |

**Competition mode (R704).** The team's match OpModes call `Kinetic.competitionMode(true)` in `init()` and
`competitionMode(false)` in `stop()`, relying on the pinned behavior that `false` clears only the code's own request
and not the Driver Station OpMode's flag file. Please keep that behavior, or say so in the reply if it changes.

---

## Gaps

### G1. Public desktop host for a team's own sim

- **Priority:** P2.
- **Use case:** a team runs its real robot code against its own physics sim on a laptop at 4 times real time and wants
  the Field, graphs, Practice Match (source Simulator), and Replay to work as they do with a robot.
- **Today:** Kinetic's simulator runs a built-in demo robot. The call that starts a server on a laptop
  (`KineticCore.startOnFirstFree`) and the OpMode control and sim hooks are in `com.kinetic.core`, which Kinetic marks
  internal.
- **Proposed API:**

```java
KineticDesktop host = KineticDesktop.start(new KineticDesktop.Options()
        .port(5810).storageDir(Paths.get("build/kinetic-sim")).simulated(true));
host.opModes(new String[]{"TeleOp", "Auto"}, controlListener);  // the app's INIT, START, STOP go to the team's sim
host.clock(simClock);                                           // simulated time for every timestamp
host.close();
```

- **Temporary adapter:** the sim writes one WPILOG file per run (Kinetic metadata on pose entries) and the team opens it
  with Open file and Replay.

### G2. Robot-published shot prediction, and POIs that move with a component

- **Priority:** P2.
- **Use case:** a turret shooter on a lift shoots while driving at 30 in/s; its exit point rises 6 in and turns 90 deg;
  the robot's solver leads the target by 8 deg and uses backspin. The app's arc, computed from flywheel speed and aimed
  at the nearest goal, cannot show that, and a fixed `shooterExit` POI is wrong whenever the turret turns or the lift
  rises.
- **Proposed API:**

```java
Kinetic.shot("Shot")
    .launch(xIn, yIn, zIn).velocity(vxIps, vyIps, vzIps).spin(rpm, axisX, axisY, axisZ)
    .piece("pieceA").aim(xIn, yIn, zIn)
    .arc(xyzIn, 60)                 // the robot's own predicted 3D polyline, reused array, 60 points
    .outcome("in", missIn)          // predicted
    .send();
// POIs that follow a bound component:
// robot3d.json: "poi": {"id": "exit", "parent": "Turret", ...}  so the POI moves with the Turret component's topic
```

  The Shot session stores the prediction next to the measured result.
- **Temporary adapter:** number topics (`Shot/*`), a 2D ground track with `Kinetic.path`, a landing circle with
  `Kinetic.field`, and a 180-number array topic holding the 60-point arc, all logged.

### G3. External follower for KineticAuto, and `followPath(KineticPath)`

- **Priority:** P2.
- **Use case:** a team tuned a Pedro Pathing (or Road Runner) follower and wants Auto Builder autos and
  `pathfindTo` to be driven by it, with event markers firing at the same path positions. Today the runner follows with
  `KineticHolonomicController`, and the team's follower is only the localizer and motor output. There is no public way
  to follow an in-memory `KineticPath` (for example a pathfinder result).
- **Proposed API:**

```java
public interface KineticExternalFollower {
    void follow(KineticPath path, KineticTrajectory timing);   // cubic Beziers, rotation targets, constraint zones
    boolean isBusy();
    double progress();                                         // waypoint parameter t, for event markers
    void stop();
}
KineticAuto.Options.follower(KineticExternalFollower f);       // the runner calls it instead of its own controller
KineticCommand KineticAuto.followPath(KineticPath path);       // public, for pathfinder results
```

- **Temporary adapter:** the team converts each segment (anchor, next control, previous control of the next waypoint,
  next anchor) into the follower's own cubic Bezier, sets heading interpolation from the rotation targets, and fires
  markers from the follower's progress. G17 and G18 are smaller steps toward the same thing.

### G4. A release that includes inputs publishing and robot POIs

- **Priority:** P3 (the roadmap may already answer it).
- **Use case:** teams using IO layers (`Kinetic.inputs`) and the 3D page (`KineticRobot.poi`) on a tagged release
  instead of a pre-release branch.
- **Temporary adapter:** the team pins a pre-release commit.

### G5. Moving camera: a robot-to-camera pose per frame

- **Priority:** P2.
- **Use case:** a Limelight on a turret that turns 180 deg and rides a lift that rises 6 in. A fixed robot-to-camera
  pose makes every robot pose from the camera wrong while the turret turns; the Vision page checks, MegaTag
  comparisons, the pose estimator, and the 3D camera frustum all assume a fixed camera.
- **Proposed API:**

```java
Kinetic.vision("Limelight").cameraPose(xIn, yIn, zIn, yawDeg, pitchDeg, rollDeg, captureNanoTime);  // per frame
estimator.addVisionCamera(cameraToTargetPoses..., robotToCameraAtCapture...);   // estimator solves the robot pose
```

- **Temporary adapter:** the team keeps a short history of turret angle and lift height, computes the camera pose at
  capture time, solves the robot pose itself, and fills `Kinetic.vision(...).robotPose(...)` by hand.

### G6. Two game pieces in the shooter tools

- **Priority:** P2.
- **Use case:** a game with a 3 in piece and a 4 in piece shot from the same flywheel at different speeds and angles.
- **Proposed API:** a piece column in the Shot table panel and the Shot session (`pieceA`, `pieceB`, taken from the
  season pack's element ids), per-element launch counts (`launchCount` with `meta.element`), and per-piece make rates in
  the session report.
- **Temporary adapter:** the piece type typed in the session note.

### G7. Position mechanism on continuous servos with an external encoder

- **Priority:** P2.
- **Use case:** a turret on 2 continuous servos (one signal or two) with a through-bore encoder read through a drive
  motor's unused encoder port, zeroed by hand on a hard stop before the match (no homing move in INIT). The Mechanisms
  page expects the encoder on one of the mechanism's own motors and has no continuous-servo position type.
- **Proposed API (page and library):** Devices: outputs = 1 to 2 continuous servos; encoder = any motor port's encoder
  by name, with ticks per unit; zero = "hand-set on a hard stop" (stored offset, never written to the encoder). Library:
  `KineticMechanismControl` already takes raw ticks, so only the page and the tuning OpMode need to drive CR servos and
  read the named encoder.
- **Temporary adapter:** the team's own tuning OpMode drives the same `KineticMechanismControl` with step and sweep
  tests and records with Kinetic's graphs.

### G8. Indexer mechanism type

- **Priority:** P3.
- **Use case:** a 4-slot indexer with 2 color sensors, a break-beam that counts pieces at a gate, and a gate that turns
  once per piece. The page could show slots, counts, the gate state, and jam events.
- **Temporary adapter:** roller plus servo positions types.

### G9. A public pose call with a role

- **Priority:** P2 (small: the internal `FieldPose` already takes a role).
- **Use case:** a team fuses odometry, 4 distance sensors, and a camera itself and wants its pose drawn as the fused
  trace and compared on the Vision page's Fusion card.
- **Proposed API:**

```java
Kinetic.odometry("Fused").role(KineticRoles.FUSED_POSE).pose(x, y, h).send();
// or
Kinetic.pose("Fused", x, y, h, tagsInView, frame, KineticRoles.FUSED_POSE);
```

  If both a team pose and a `KineticPoseEstimator` publish `fusedPose`, let the team name the primary one.
- **Temporary adapter:** `Kinetic.topic("Field/Fused").role(KineticRoles.FUSED_POSE)` with a 3-number array at 10 Hz
  (not known to draw as the fused trace; see K7).

### G10. Range sensors on the Field widget

- **Priority:** P2.
- **Use case:** 4 wall-distance sensors, each with a 25 deg cone, used to correct odometry near walls. Drawing each ray
  with its accepted or rejected state shows at once why a correction did or did not happen.
- **Proposed API:**

```java
Kinetic.range("Front").mount(xIn, yIn, yawDeg).cone(25).reading(rangeIn).accepted(true).reason("OK").send();
```

- **Temporary adapter:** number topics per sensor plus `Kinetic.field` line drawings at 5 Hz.

### G11. On-robot log in competition mode, listed afterward

- **Priority:** P3.
- **Use case:** review a match's inputs and decisions after the match, when no laptop was connected (local files, no
  network). The Logs page lists the files the next time the laptop connects.
- **Temporary adapter:** the team writes its own WPILOG to the SD card and opens it with Open file.

### G12. Planner candidates view

- **Priority:** P3.
- **Use case:** an adaptive auto that re-plans after each task wants to show its top 3 candidate tasks with their
  scores (points per second) next to the route.
- **Merged here (was a separate planner-view request):** the same view could also show the chosen sequence's
  undecided steps and a short "why" text per step.
- **Proposed API:** `Kinetic.route("Auto").candidates(String[] names, double[] scores, int count)`, plus an optional
  `String[] why`.
- **Temporary adapter:** a String[] topic and a double[] topic.

### G13. Competition-safe auto selection (fixes B1)

- **Priority:** P1.
- **Use case:** any team running Auto Builder autos at an event, where choosers return their defaults.
- **Proposed API:** a gamepad picker in `KineticAutoOpMode` during INIT (D-pad cycles autos and alliance, shown on the
  Driver Station), used whenever `Kinetic.isCompetitionMode()` is true, plus `Options.defaultAuto(name)` and
  `Options.defaultAlliance(...)` from the team's constants.
- **Temporary adapter:** the team's own gamepad picker calls `KineticAuto.load` and `setAlliance` so the app shows the
  same choice.

### G14. Docs: cite the current Team Update

- **Priority:** P3. The match-rules section cites Competition Manual TU11; TU13 is current. Also see B4.

### G15. Public sim plant kit

- **Priority:** P3.
- **Use case:** a team builds its own match sim and wants Kinetic's motor model, drive plant, flywheel load, elevator,
  encoders, and battery, so tuning in both agrees.
- **Proposed API:** a `com.kinetic.sim` package (pure Java) shipped with the library, or a separate copyable folder.
- **Temporary adapter:** the team's own small plants.

### G16. Read, decide, write order in the starter template

- **Priority:** P3.
- **Use case:** the template updates each mechanism (read, control, write) before the superstructure decides, so a
  decision acts one loop late. A turret leading a moving shot at 1 m/s loses about 2 cm per loop of lag. Split each
  mechanism into `read()` and `write()` and run: read all, decide, write all, `Kinetic.loop()`.
- **Temporary adapter:** the team's own loop order.

### G17. `KineticAuto.start(command)` with an external drive

- **Priority:** P3 (folded into G3). An option so the runner never calls `driveFieldRelative` or a stop on the drive
  while a team's follower owns it.

### G18. Public access to the loaded auto's paths

- **Priority:** P3 (folded into G3). `KineticAuto.loadedFile()` returning the `KineticAutoFile` and its `KineticPath`s
  (APK or storage copy by the newer-wins rule), for an external follower.

### G19. Loop section timers and hardware transaction counts

- **Priority:** P2.
- **Use case:** a team with 14 hardware writes per loop wants to see which loop section costs the time and how many hub
  transactions each loop makes, live and in recordings.
- **Proposed API:**

```java
KineticSections s = Kinetic.sections("Loop");   // made once
s.begin("Read"); ... s.end("Read");             // allocation-free, p50 and p95 published at 1 Hz
Kinetic.transactions(int countThisLoop);         // shown next to loop time
```

- **Temporary adapter:** the team's own timers and counters published as plain topics.

### G20. Shot session: predicted miss and piece type fields

- **Priority:** P2 (a small step toward G2 and G6).
- **Use case:** a team compares 50 measured shots with its model's predictions.
- **Merged here (was a separate miss-direction request):** when calibrating a model, a team needs short, long, left,
  or right, not only in or out. Each shot result could carry an optional miss direction and a free number (for
  example a predicted miss of 2 in).
- **Proposed API:** the Shot session reads `Shot/PredictedMissIn` and `Shot/Piece` (or role-tagged topics) at each shot
  mark and adds them as columns, and the result buttons gain short, long, left, and right.
- **Temporary adapter:** the robot shows a line the operator copies into the note field.

### G21. Pathfinder with a reusable grid

- **Priority:** P2.
- **Use case:** re-planning around a stalled partner during a match on a worker thread. `KineticPathfinder.find` builds
  a new grid every call (about 71 by 71 cells on a 141 in field) and other work arrays, so each call allocates.
  `buildGrid` is already public.
- **Proposed API:**

```java
KineticPathfinder.Workspace ws = new KineticPathfinder.Workspace(project);  // grid, open list, scratch, made once
Result r = KineticPathfinder.find(name, sx, sy, sDeg, gx, gy, gDeg, grid, ws, project, alliance, autoPeriod);
ws.addTemporaryKeepOut(circleX, circleY, radiusIn);  // for a blocked lane, cleared by ws.clearTemporary()
```

- **Temporary adapter:** one live call per request (never per loop), its allocation counted as an event; a
  desktop-built leg library as the fallback.

### G22. Thread-safety statement for the planning classes

- **Priority:** P1 (docs).
- **Use case:** a team wants to run `KineticPathfinder`, `KineticTrajectoryGenerator`, and `KineticCollision` on one
  background thread while the OpMode thread runs. It needs to know whether they share static state, whether
  `KineticProject` objects are safe to share read-only, and whether they call any `Kinetic.*` publishing method (which
  belongs on the OpMode thread).
- **Proposed answer:** a sentence in each class's Javadoc ("safe on any one thread; no shared mutable state; never
  publishes"), and a test.
- **Answer (final guide):** put and topic calls are thread-safe; the planning classes are safe with one instance per
  thread. The team checks this with a two-thread JUnit test before its worker plans.

### G23. Tunable changes applied at a loop boundary, with a sequence number

- **Priority:** P2.
- **Use case:** deterministic replay. A tunable field written by the server thread can change in the middle of a loop,
  and `TunableListener` runs on the writing thread. A team that logs every change to replay it needs the change to
  happen at a known loop.
- **Proposed API:**

```java
Kinetic.tunablesApplyAtLoop(true);    // queue laptop edits; apply them inside Kinetic.loop() on the OpMode thread
Kinetic.addTunableListener((id, value, seq) -> ...);   // called on the OpMode thread with a rising sequence number
```

- **Temporary adapter:** the listener only bumps a counter; the team diffs a copy of every tunable at the start of each
  loop, logs the changes, and its logic reads only the copy.

### G24. Config hash on saved tuning

- **Priority:** P2.
- **Use case:** a lift's gear ratio changes; gains saved on the robot for the old ratio still apply after the rebuild.
  A saved value should carry the hash of the geometry it was tuned against and be ignored (and reported) when the hash
  changes.
- **Proposed API:** `@KineticTunable(..., config = "lift")` plus `Kinetic.tunablesConfigHash("lift", hashString)` at
  init; saved values store the hash; a mismatch is listed in the tuning snapshot as "ignored: geometry changed".
- **Temporary adapter:** the team writes the geometry hash into the tunable's description and lists overrides of such
  fields in red in its pit checklist.

### G25. Public tuning override count and snapshot

- **Priority:** P2.
- **Use case:** a pre-match check on the Driver Station that says "2 tuned values differ from the code" and lists them,
  without running a separate OpMode. Today the count and snapshot are internal
  (`core.tunables().overrideCount()`, `snapshotText()`).
- **Proposed API:** `Kinetic.tuningOverrideCount()` and `Kinetic.tuningSnapshot()` (works in competition mode).
- **Temporary adapter:** the team compares every tunable with its compiled default itself.

### G26. Safety preamble for library OpModes that move hardware

- **Priority:** P1.
- **Use case:** **Kinetic Mechanism Tuning**, **Kinetic Drive Tuning**, and **Kinetic Device Tester** move motors and
  servos on commands from the app. A team wants the same guard it puts on its own test OpModes: a Driver Station
  confirm step ("Robot on blocks? A to confirm", or "Floor test: area clear?"), a team-set power cap (for example 0.6),
  stop on any gamepad button, and a refusal while competition mode is on.
- **Proposed API:** a `kinetic.project.json` (or constants) block:

```json
"safety": {"confirm": "blocks", "maxPower": 0.6, "stopOnAnyButton": true, "refuseInCompetitionMode": true}
```

  read by every library OpMode that commands outputs, shown on the Driver Station at INIT.
- **Temporary adapter:** a written checklist the team runs before each library OpMode.

### G27. Pure parse of `robot3d.json`

- **Priority:** P3.
- **Use case:** a desktop JUnit test checks every POI against the code's constants (within 0.1 in). `KineticRobot.poi`
  reads files only after Kinetic has started.
- **Proposed API:** `KineticRobot.parse(String json)` returning the POI list, no Kinetic start needed.
- **Temporary adapter:** a small JSON reader in the team's tests.

### G28. Allocation-free pose publishing

- **Priority:** P3 (practice-mode cost only).
- **Use case:** a team keeps a per-loop allocation budget in practice. See B5.
- **Proposed API:** double-buffer the pose arrays inside `FieldPose`, and route `Kinetic.pose(...)` through a cached
  `FieldPose` per name.
- **Temporary adapter:** publish poses at 10 Hz.

### G29. Library build id and a copy manifest

- **Priority:** P2.
- **Use case:** a team that copies a pre-release library into its project needs to know exactly which commit it has
  and that nobody edited it. `KineticCore.VERSION` is the same string on the release and on later branches (B2).
- **Proposed API:** `Kinetic.libraryBuild()` returning `{version, commit, branch, dirty}` written by the copy command,
  plus a `MANIFEST.sha256` the copy command writes and a `verify` mode that checks it.
- **Answer (final guide):** the copy command writes a pin file with the commit and the library tree hash, and a
  `copyMatchesPin()` JUnit pattern checks it. The team uses that.

### G30. Goal velocity input for position controllers that track a moving target

- **Priority:** P2.
- **Use case:** a turret holds a field-fixed target while the robot turns at 180 deg/s. The position loop alone lags;
  the team adds a feedforward on the returned power, so `AppliedVolts` and the Mechanisms page's analysis no longer
  match what was sent.
- **Proposed API:** `control.goTo(position, goalVelocityUnitsPerSec)` (the profile and kV term use the goal velocity),
  or `update(pos, vel, volts, dt, extraFeedforwardVolts)` with the extra volts included in `AppliedVolts`.
- **Temporary adapter:** the team adds the feedforward outside and publishes it as its own topic.

### G31. Partner and dynamic obstacles, with time windows, in the pathfinder

- **Priority:** P2.
- **Use case:** an adaptive auto re-plans after each task around an alliance partner whose path was agreed before the
  match (for example "the partner uses the left corridor from 8 to 14 s"), and around a partner that stopped in a lane.
  Keep-outs today are static, per alliance, and AUTO-only.
- **Proposed API:** `KineticKeepOut.circle(x, y, radiusIn).activeBetween(t0, t1)` (and the same for boxes), passed per
  call, so `find` and `pathfindTo` can plan with obstacles that exist only in a time window or only for this call.
- **Temporary adapter:** the team copies the project per re-plan, adds a `KineticKeepOut.circle` at the partner's
  pose, and keeps the time windows in its own leg-cost layer.

### G32. Model-based flywheel speed estimate for low-count encoders

- **Priority:** P3.
- **Use case:** a flywheel with a low-count encoder (about 40 counts per turn) needs a speed estimate better than one
  count per window.
- **Proposed API:** FLYWHEEL control offers a model-based speed estimate (commanded volts plus encoder position) with
  its variance, for example 0.3% at 3,000 rpm.
- **Temporary adapter:** the team runs its own small observer and publishes it as a topic.

---

## Bugs and doc mismatches (with repro)

### B1. Choosers return defaults in competition mode, so the template's auto cannot be chosen

- **Priority:** P1. **Found by reading code, not run.**
- **Repro (generic):** template project with two autos, `allianceFlip` `rotate180`, default alliance red. Turn on
  competition mode with the flag file. INIT the template's auto OpMode and try to pick the second auto for blue.
- **Expected:** a Driver Station way to choose, or at least the template's default-auto and alliance constants.
- **Actual (by reading `KineticAuto.chooser`, `alliance`, `Kinetic.chooser`):** `seedChoosers` has no effect,
  `chooser()` falls back to the first auto, `alliance()` to the project default. A blue match would run the first auto
  flipped for red.
- **Fix idea:** G13. A JVM test with competition mode on would confirm it.

### B2. The version string cannot tell library copies apart

- **Priority:** P2. `KineticCore.VERSION` is `"1.8.3"` on the `v1.8.3` tag, on `main`, and on `item/tpl`, while
  `KineticPoseEstimator` exists only on the later two. Docs on `main` describe it.
- **Repro:** `git show v1.8.3:robot/src/com/kinetic/KineticPoseEstimator.java` (missing) vs the docs on `main`.
- **Fix idea:** G29.

### B3. Template commit message names a different commit than the copy

- **Priority:** P3. The template's last commit says the library copy is `cb29bbb`; the copy equals `448b08c` (same
  `robot/src` as `cb29bbb`). Harmless, but a pin should name the merge commit.
- **Repro:** `diff -rq` of the template copy against `git archive 448b08c robot/src/com/kinetic`.

### B4. Docs cite an older Team Update

- **Priority:** P3. The match-rules section cites TU11; the current manual is TU13. Docs only (G14).

### B5. `Kinetic.pose` allocates on every call

- **Priority:** P3 (practice cost only; everything returns at once in competition mode).
- **Read in code:** `Kinetic.pose(name, x, y, h, tags, frame)` builds a `new double[]` on every call, even when the pose
  did not change; `KineticOdometry.send()` (through `FieldPose.send`) skips unchanged poses but allocates a new array
  for each change. `targetPose`'s Javadoc promises no allocation when unchanged; `pose` makes no such promise.
- **Repro (JVM):** with competition mode off, call `Kinetic.pose("A", 10, 20, 0.5)` 1,000 times with the same values and
  read `ThreadMXBean.getThreadAllocatedBytes` before and after: about 1,000 small arrays. Call `Kinetic.odometry("B")
  .pose(i, 20, 0.5).send()` 1,000 times with a changing x: about 1,000 arrays.
- **Fix idea:** G28.

### B6. `TunableListener` thread not documented; two Javadocs disagree

- **Priority:** P3.
- **Read in code:** `TunableListener` says it is called after a change "from the dashboard, a revert, or a saved
  override"; `Tunables.Listener` says "from the dashboard or a revert". Neither says which thread calls it;
  `KineticCore.onTunableChanged` calls the listeners on the thread that made the change (the server thread for laptop
  edits).
- **Fix idea:** state the thread and whether a saved override at `tunables(...)` registration calls it; or G23.

---

## Patterns from FRC practice that could help Kinetic (ideas)

Offered as ideas, P3 unless a team asks for one. Several already exist in part in Kinetic; please say which.

### F1. Named reject reasons for every pose source

Camera and range readings that are not fused carry a named reason (stale, duplicate, out of field, too far, spinning
too fast, jump too large), counted per reason, with accepted and rejected poses drawn. `KineticPoseEstimator` already
does this for vision; extend it to range sensors (G10) and to team-made fusion (a `Kinetic.poseSource(name).accepted()`
/ `.rejected(reason)` helper). Use case: "camera rejected 340 frames as out-of-field" instead of "vision does not work".

### F2. Readiness gates as a first-class panel

A mechanism or state publishes a named list of conditions (for example 4: at speed, on target, not clamped, in range);
the app shows which are false and logs the first false one. Use case: "why won't it fire" answered at a glance.

```java
Kinetic.gate("Fire").check("At speed", atSpeed).check("On target", onTarget).check("Not clamped", !clamped).send();
```

### F3. Input-level replay

Record each loop's hardware inputs (the `Kinetic.inputs` objects) to a file, then re-run the team's logic offline
against them and compare outputs, so a real match becomes a regression test. Needs one clock read per loop and every
background result entering as an input. `Kinetic.inputs` already has the publishing half.

### F4. Loop-time budgets per named section

Timers per section with a target in ms, p95 shown in the app, and a test hook that fails a build when a budget is
passed (desktop time multiplied by a measured hub factor). Pairs with G19.

### F5. Self-test framework

Steps declared per mechanism ("move 10 deg, expect the encoder to agree within 1 deg"), PASS or FAIL per mechanism,
shown on a pit page and the Driver Station, power capped. The 1.9.0 pre-match self-check may cover this.

### F6. Mechanism clearance in configuration space

A table of safe (axis A, axis B) corridors with a margin, generated from CAD, plus a clamp helper that limits each axis
by the other's measured position, with fail-closed lookups. Use case: a lift and an arm that can collide.

### F7. A turret helper for more than one turn of travel

Shortest path across the wrap; the same heading from the other side when the short way leaves travel; a field-locked
goal with its counter-rotation rate; a "clamped" flag so "at target" never reports success against a trimmed goal.
Use case: a turret with 400 deg of travel.

### F8. Shoot-on-the-move helper with a team-supplied flight model

A virtual-target solver (launch point from the pose and an offset, release velocity including turn rate, a fixed
iteration count) that takes the team's own flight-time and speed model, with refusal flags. The game physics stays the
team's.

### F9. Driver frame kept apart from the pose heading

A helper so camera corrections never rotate the driver's field-centric forward.

### F10. Goal as a filtered fixed field point

For alignment, turn each camera frame into a field point using the pose at capture time, filter that point, and track
it with odometry, so camera lag and noise never reach the wheels.

### F11. Health checks one slice per loop

Costly reads (I2C sensors) checked round-robin, one per loop, so health checks never spike the loop.

### F12. Control modes with a mandatory manual mode

`Kinetic.controls` maps grouped by mode, with a warning if no manual mode exists (an automation that depends on a
camera fails when a tag is blocked; the fallback must be a button). Also a "hold, not toggle" lint for bindings that
move the robot.

### F13. An FTC CI template

A GitHub Actions workflow that builds and runs the unit tests on every pull request (read-only permissions, newer push
cancels the older run, Gradle cache, Java 17, 30 min timeout), plus a `.gitattributes` for line endings, shipped with
the starter template.

### F14. Docs patterns

A "How to know it worked" line after each setup step, and a symptom table (what you see, which value, which way, what
to watch) generated from the tunables' descriptions.

### F15. Direction hints on tunables

An optional `@KineticTunable` field for the symptom a value fixes and which way to move it, so F14's table and the
app's tooltip can be generated.

### F16. Build provenance in recordings and logs

`kinetic.gradle` already writes `build.json` (commit, branch, dirty flag). Show a dirty-build warning in the app and on
the Driver Station, and write the build info into every recording and WPILOG header.

---

## Questions

- **K1.** (Answered by the final integration guide: the copy command and the pin check; the Robot 3D and diagnostics
  library pieces are in the 7128e3c pin.) What is the copy command and version check for the pre-release branch this
  team is pinned to, and when do the Robot 3D (`KineticRobot`) and diagnostics (`TesterWatch`, Device Tester) library
  pieces join it?
- **K2.** Which Kinetic app build should run with each pinned library commit (protocol compatibility)?
- **K3.** Are the planning classes safe on one background thread (G22)? Which thread calls `TunableListener` (B6)?
- **K4.** Do command trees allocate per tick? What does `Kinetic.inputs` cost per group on a Control Hub when values
  change? (The team can measure the second one, T1.)
- **K5.** (Answered by the final roadmap for G1 to G30; see "Status".) Which release, if any, for G31 and G32?
- **K6.** How does the Drive Tuning page find a team's own Pedro 3 follower and its constants class?
- **K7.** Is a role set with `Kinetic.topic(name).role(...)` on a pose topic honored by the Field widget and the Vision
  page's Fusion card (the G9 adapter)?
- **K8.** (The team's answer to "a small test-only field app".) The team keeps a separate robot-side app of measurement
  OpModes (hub costs, field geometry, sensors on real walls) on an older robot. From Kinetic it wants only Test Day
  cards and recordings, which exist today. The app registers no tunables of its own and never saves tuning, and its
  checklist backs up and restores the Kinetic storage folder and the competition flag file. Is there anything in that
  folder the app should never touch?

---

## Field tests the team can run for Kinetic

The requesting team's robot is a beta robot for Kinetic features that need a real robot. Every test that moves runs on
blocks unless it needs the floor, with a responsible adult present, never during a match; the Kinetic session drives
only the Kinetic app and is told before any Kinetic-driven motion. Results come back with round numbers, the pin commit,
steps, expected, and actual. The final beta-test list (KB ids, tiers A to D) is the authority; each T row names its
KB match.

| Id | Feature | Tier | What comes back |
|---|---|---|---|
| T1 | `Kinetic.inputs` cost on a Control Hub (changed, unchanged, competition mode) (KB-45) | A, hub only | p50 and p95 per call, allocation |
| T2 | Competition mode switch (drop time, port closed, snapshot) (KB-11) | A, hub only | Timings and screenshots |
| T3 | Tunables round trip (live edit, `whileRunning` refusal, saved value after restart, Write to code) (no KB match) | A, hub only | Pass or fail per step, listener thread |
| T4 | Robot POIs from the APK and storage copies (KB-13) | A, hub only | Which copy won in each case |
| T5 | Device Tester sensor watch with color, I2C distance, analog distance, and digital sensors (KB-05) | A, hub only | Which kinds report, rate, limit behavior |
| T6 | Mechanism Tuning on a flywheel and a lift (KB-26, KB-50, KB-53) | B, on blocks | Fits, R squared, suggested bands |
| T7 | Drive Tuning with a Pedro 3 follower (KB-30, KB-31) | C, floor | Suggested values, validation error |
| T8 | Pose estimator SHADOW with a real Limelight (fixed, then on a turret) (KB-41, KB-08) | D, field | Disagreement in inches, decision counts |
| T9 | Auto Builder Send to robot and the newer-copy rule (KB-55) | D, field | Behavior, collision warnings compared |
| T10 | WPILOG round trip (robot log into the app, app export into another reader) (KB-29, KB-12) | Desktop | Pose and mark fidelity |
