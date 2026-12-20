# Queen Bee Kinetic integration plan

Status: DESIGN SPEC, 2026-12-11; reconciled with the FINAL Kinetic files on 2026-12-12 (sections 0.2 and 0.3), and
with Kinetic's FINAL answers to the requests (`REQUESTS.md`, 2026-12-12; section 0.5), and re-pinned to
`lib/qb-prerelease` de5542d on 2026-12-14 (section 0.6). M0 started on 2026-12-12 (decisions to 2026-12-13: `CHANGES-2026-12-13.md`). This file is the detailed spec behind `ARCHITECTURE.md` section 14. It
says which Kinetic function Queen Bee uses, how and where, what it costs, how it is tested, what Kinetic lacks (the
requests), what Queen Bee tests for Kinetic (the beta tests), how the library is pulled in, and the conventions. The
generic request list for the Kinetic session is `kinetic-requests.md` beside this file.

Robot: Queen Bee, FTC team 38063's 2026-27 BIOBUZZ robot (concept H). Rules: Competition Manual TU13.

## 0. How to read this file

**Kinetic gates (rechecked 2026-12-11).** The Kinetic session's three Queen Bee handoff files, `INTEGRATION.md`,
`ROADMAP.md`, and `BETA-TESTS.md`, now all say STATUS: FINAL (2026-12-11, pin 7128e3c). They were read in full, and
section 0.1 below reconciles this file with them; where 0.1 and an older line in this file disagree, **0.1 wins**,
and section 0.5 (Kinetic's answers to the requests) wins over both.
The second pass (2026-12-12, section 0.2) replaced every [VERIFY against INTEGRATION.md], [VERIFY against
ROADMAP.md], and [VERIFY against BETA-TESTS.md] mark with the fact and its source section. No mark of those three
kinds is left. A [VERIFY] mark that is still here names what settles it (the pinned source, a beta test, a measurement,
or the user). The same pass applied Kinetic's one-person testing spec (`SOLO-TESTING-SPEC.md`), the field
numbers (game-manual values since 2026-12-14, `data/field.json`; `MANUAL-TU13.md`: TU13 changes no rule), and the simulator and
championship research takeaways. A third pass (2026-12-12, section 0.3) resolved most of the remaining Kinetic
[VERIFY] marks by reading the pinned library source and the app source, brought `kinetic-requests.md` up to the
request ids this file uses, and added Kinetic's own triage of the simulator report (`SIM-TAKEAWAYS-TRIAGE.md`).

**Where the Kinetic facts come from.** Read directly in Kinetic source, not run: the template's library copy (byte
identical to Kinetic `item/tpl` `448b08c`), `git show` of `item/r3d` and `item/dg` in the Kinetic repo (read-only
commands), and Kinetic's app source for the WPILOG format. "Read in code" below means exactly
that. Facts newly read for this file:
- `Kinetic.addTunableListener(TunableListener)` already exists at `448b08c`; the listener runs on a Kinetic server thread,
  never on the OpMode thread, through a `CopyOnWriteArrayList` (corrected by Kinetic's answer to B6: the
  connection's reader thread for laptop edits, saves, and reverts; the broadcaster thread about once a second for
  values robot code assigned; not called when saved values are applied at registration).
- `Kinetic.inputs` does nothing in competition mode; after the first call per class it allocates nothing when no value
  changed (Javadoc).
- `KineticPoseEstimator.addOdometry(x, y, h, nanoTime)` and `addVision(..., captureNanoTime, ...)` take the time as an
  argument and read no clock, so the estimator is deterministic when Queen Bee passes the logged loop time.
- `KineticMechanismControl.update(posTicks, velTicksPerSec, volts, dtSeconds)` has an explicit `dt` form; the 3-argument
  form takes `dt` from `KineticCommands.nowS()`.
- `KineticCommand` is `initialize()`, `execute()`, `isFinished()`, `end(boolean)`. `KineticCommands` has `deadline`,
  `instant`, `named`, `none`, `parallel`, `race`, `run`, `runUntil`, `safe`, `sequential`, `startEnd`, `waitSeconds`,
  `waitUntil` (no `withTimeout`; timeouts are `race` or `deadline` with `waitSeconds`).
- `KineticPathfinder.buildGrid(project, alliance, autoPeriod)` is public, but `find(...)` builds a new grid every call.
- `KineticCollision.footprintInto(robot, x, y, rotDeg, out)` is public, pure, and allocation-free.
- `Kinetic.pose(...)` allocates a new `double[]` on every call; the `KineticOdometry` handle allocates only when the pose
  changed. Both return at once in competition mode. Kinetic confirmed the first (bug B5; fixed in the next library
  lane, 1.10.0); Queen Bee never calls `Kinetic.pose`.
- `KineticRoles.FUSED_POSE` exists, and the internal `FieldPose` class takes a role, but no public pose call sets one.
- (Superseded on 2026-12-11.) The branch `lib/qb-prerelease` was at `448b08c` (item/tpl only) when this list was
  written; the final pin is **7128e3c**, which adds the r3d and dg library pieces (`KineticRobot.java`;
  `core/TesterWatch.java`, `ftc/KineticDeviceTester.java`, and the `KineticCore` change). `item/practice2` changes no
  robot library file (app only).
- Kinetic's WPILOG import reads entry metadata `{"source":"kinetic","kind","role","group","units","frame"}`, poses as
  `double[] [x, y, heading]` in meters (or inches if `units` says so), entry names `"/" + topic`, and marks from one
  string entry `Kinetic/Marks` holding JSON `{"kind","label","data"}` (app `wpilogMap.ts`).

**Marks.** [VERIFY] = not checked yet. [est] = an estimate. [TUNE] = set on the robot or in the sim. [MEASURE] = the
team measures it. [VERIFY with the user] = a decision the user has not made.

**Capability tags** (same meaning as `ARCHITECTURE.md` section 0): INTEGRATE (Kinetic has it, published or pinned),
WAIT 1.9.0 or WAIT 1.10.0 (thin adapter until that named Kinetic release), BUILD (Queen Bee owns it, with the reason;
a gap with no planned release is BUILD and its request stays open). There is no "release not named" tag any more.

**Repo.** This file is in the **public** GitHub repo `Mercy-Robotics/38063-2026-B` (public since 2026-12-14). The
content rules: no official field CAD or anything derived from
it (game-manual field values only, decision 2026-12-14), no email address, no local user paths (`INTEGRATION.md` 7: never ship the
field CAD in either repo). Robot numbers are allowed here; anything sent to Kinetic uses generic round numbers
(`kinetic-requests.md`).

## 0.1 Reconciliation with the FINAL Kinetic files (2026-12-11, pin 7128e3c, tree 7eaa9c5)

**The pin.** `lib/qb-prerelease` at commit **7128e3c**, library tree **7eaa9c5** (`git rev-parse
7128e3c:robot/src/com/kinetic`): item/tpl 448b08c plus the r3d library file (`KineticRobot`, POIs from
`robot3d.json`) and the dg files (`TesterWatch`, `KineticDeviceTester`, `KineticCore`). Kinetic's library unit tests
(1,075) and sim tests (357) pass at this pin (`INTEGRATION.md` 2.3). `KineticCore.VERSION` still says 1.8.3, so the
**tree hash** identifies the copy. A public copy is allowed. Kinetic re-cuts the branch and names the new commit.

**Copy and check.** `INTEGRATION.md` 2.4 steps 1 to 3 as written (step 4 is replaced, 3.2): `git archive` of the pin's `robot/src/com/kinetic` and
`robot/kinetic.gradle` into a scratch folder, delete `TeamCode/src/main/java/com/kinetic`, copy the scratch tree in
(a mirror, never an overlay), add `apply from: 'kinetic.gradle'` once, write `kinetic.pin` at the project root
(`commit=`, `tree=`, the `VERSION = "..."` line), test and commit (Queen Bee replaces 2.4's step 4 with its own
steps, 3.2), and compare `git rev-parse HEAD:TeamCode/src/main/java/com/kinetic` with `tree=` in `kinetic.pin`. If CRLF line endings break the tree compare,
the JUnit check of 2.5 (`copyMatchesPin()`: SHA-256 over sorted relative paths and CR-stripped contents against
`sha256=` in `kinetic.pin`) is the authority. Never use the app's "Install/Update Kinetic" on this repo. Nothing is
added inside `com/kinetic`; the license note and the pin live outside it (3.1).

**Gap-to-tag table.** This overrides every older gap tag in this file and in `ARCHITECTURE.md`, `AUTO-PLANNER.md`,
`SHOT-PHYSICS.md`, `LOCALIZATION.md`, `PORT-MAP.md`, `CONFIG-GEN.md`, and `TEST-PLAN.md`.

| Gap | What | Tag now | Why (final ROADMAP.md 4 or INTEGRATION.md) |
|---|---|---|---|
| G1 | Live view of a team's own desktop sim | INTEGRATE through `KineticCore`'s SPI in one desktop-only `sim/KineticSimHost` (Moving); request stays open | Running a team's own OpModes in Kinetic's sim is not planned; Kinetic's own host spike is planned for 1.10.0 (W21) |
| G2 | Robot-published 3D shot prediction | WAIT 1.9.0 for display (r3-types draws a game-piece `[x, y, z, ...]` array in inches); the robot-side curve topic stays a request | ROADMAP 16 |
| G3, G17, G18 | Kinetic path to a Pedro follower | BUILD (`KineticToPedro`: segment i to i+1 becomes `BezierCurve(anchor_i, next_i, prev_{i+1}, anchor_{i+1})` via `KineticFrames.toPedro`) | `KineticAdapters.pedro` publishes only; no converter planned (ROADMAP 2, INTEGRATION 3(d)). `REQUESTS.md` G17: a pass-through `KineticDrivetrain` runs `KineticAuto.start(command)` with a team's follower; not needed, because `TaskExecutor` ticks the trees (17.1) |
| G4 | Release with inputs and POIs | INTEGRATE (the pin has both) | INTEGRATION 2.3 |
| G5 | Moving camera | BUILD the camera chain and tag solve (Kinetic's camera-pose helper is held); the fusion itself is INTEGRATE `KineticPoseEstimator` (ROADMAP 11: odometry plus vision INTEGRATE, the distance-sensor part BUILD) | ROADMAP 11 |
| Pose fusion | Odometry plus vision | **INTEGRATE** `KineticPoseEstimator`, SHADOW then APPLY after the sim and replay gate (13.3) | ROADMAP 11 |
| G6 | Two pieces in shooter tools | Robot side INTEGRATE: the pinned `KineticRoles` `launchCount` takes `meta.element`, so Queen Bee publishes one count per piece (`Game/LaunchesPollen`, `Game/LaunchesNectar`, 10); the app parts (a piece column in the Shot session and per-piece rows) are BUILD (`ShotRecord`, note field) with the request open; shot analytics are WAIT 1.10.0 and used if they cover it | ROADMAP; pinned `KineticRoles` |
| G7 | CR-servo turret with an external encoder | INTEGRATE the library TURRET control (not `continuous()`; `softLimits(-190, 190)`, setpoints unwrapped by `TurretWrap`; Queen Bee splits the power to the two CR servos); the page tuning is BUILD (`QbTurretTuning`) | ROADMAP 4 |
| G8 | Indexer type | BUILD (ROLLER is INTEGRATE) | ROADMAP 7 |
| G9 | Fused pose with a role | INTEGRATE (the fix pass: `KineticPoseEstimator` is the fusion and its `send()` publishes the `Fused` group with its role); `FusedPoseTopic` dropped | not needed by Queen Bee now |
| G10 | Range sensors on the Field | BUILD (drawn with `Kinetic.field`) | ROADMAP 11 |
| G11 | On-robot log | BUILD | INTEGRATION 3(h): on-robot WPILOG logger not planned |
| G12 (with AP-2 merged) | Planner candidates view | BUILD | ROADMAP 3 |
| G13, B1 | Competition-safe auto choice | BUILD (`AutoSelector`, no `KineticAuto` call) for matches. In KB-55's B1 step only (`QbBeta_55_B1Check`, 0.5 and 27.2): a thin B1 adapter, an INIT gamepad picker that calls `KineticAuto.load(name)` and `setAlliance(a)`, until WAIT 1.10.0: `KineticAuto.Options` `defaultAuto` and `defaultAlliance`, set from `QbTuning` in a new pin | ROADMAP 3; `REQUESTS.md` B1 (BUG-CONFIRMED, fix 1.10.0 on item/tpl) and G13 (the picker in `KineticAutoOpMode` is PROPOSE) |
| G14, G16 | Docs and template requests | no Queen Bee capability; request only. G14 (bug B4) is BUG-CONFIRMED: Kinetic's docs and season pack cite TU11, so Queen Bee treats those citations as stale and checks R704 and R904 against the TU13 manual itself (19 item 6) | `REQUESTS.md` G14, B4 (docs lane or point release) |
| G15 | Public sim plant kit | WAIT 1.10.0 for the mechanism testkit (m3-testkit `KineticSimHardware`); BUILD the drive and ball plants | ROADMAP 15 |
| G19 | Section timers, transaction counts | BUILD | ROADMAP 15 (budget asserts are BUILD) |
| G20 (with NEW-2 merged) | Predicted miss, miss direction in the Shot session | BUILD | ROADMAP |
| G21 | Reusable pathfinder grid | request only; live pathfinding is INTEGRATE through `KineticPathfinder.find` only (never `KineticAuto.pathfindTo`, which follows with Kinetic's own controller), with the allocation accepted (one call per request, never per loop) | ROADMAP 2 and 3; `pathfindTo`'s Javadoc at 7128e3c: "plans a path ... and follows it" |
| G22 | Planning classes off the OpMode thread | **INTEGRATE on the worker now**, on Kinetic's statement (0.5): `KineticPathfinder.find`, `KineticTrajectoryGenerator`, and `KineticCollision` are static and pure, never publish, and share nothing mutable; `KineticProject` and `KineticPath` are immutable and safe to share read-only; Queen Bee never writes their public arrays. `KineticAuto`, the controllers, and `KineticAutoPlan` stay on the OpMode thread. The two-thread JUnit test stays as a re-pin check, not a gate | `REQUESTS.md` G22 (statement usable now; Javadoc, docs row, and test PROPOSE for 1.10.0) |
| G23, G24 | Tunable changes at a loop boundary; config hash on saved tuning | BUILD (`TuningShadow`, description tag) | `REQUESTS.md` G23, G24: PROPOSE, 2.x; the counter plus per-loop copy is the right adapter; listeners never run on the OpMode thread (B6) |
| G25 | Override count and snapshot | **BUILD** (was WAIT 1.10.0): `TuningShadow` computes the count, and Robot Check reads the list from the Kinetic Competition Mode OpMode at INIT, which already shows it (8.4); request open | `REQUESTS.md` G25: the 1.10.0 settings snapshot (m3-snap) is a Device Tester snapshot and does not answer G25; the public calls are PROPOSE, 1.10.0 item/tpl |
| G26 | Safety guards in library OpModes | **WAIT (SOLO Phase C re-cut)**, the one WAIT without a release number (`ARCHITECTURE.md` 0): Kinetic's one-person testing Phase C (PLANNED on train-solo, item/solo, not built; its timing is decision D6 and its release, with 1.9.0 or its own point release, decision D7; `REQUESTS.md` G26) puts robot-side guards in Kinetic's own test OpModes (stall and frozen-localizer stops, B and BACK stops, A to confirm, Driver Hub prompts, a per-trial A gate for full-power tests), and Queen Bee gets them through a re-cut of `lib/qb-prerelease`. The WAIT covers only Kinetic's library OpModes; its thin adapter is the checklist of 27.3 item 6, `docs/beta/LIBRARY-OPMODE-SAFETY.md`, headed `KINETIC-GAP SOLO-C`. Queen Bee never wraps or copies guards into Kinetic's OpModes. Competition mode already stops a running library test (pinned `KineticCore.java:727`), so the request keeps only the team-set power cap, which is PROPOSE (`Kinetic.tuning.maxPower(x)`); Queen Bee keeps `BetaGuard`'s own 0.6 clamp for its own OpModes. The Device Tester's raw `power` command has no cap below 1, so the checklist names a small power for KB-23 and KB-27 | SOLO-TESTING-SPEC 2.7, 5, 11; `REQUESTS.md` G26 |
| G27 | Pure parse of `robot3d.json` | BUILD (small JSON reader) now; **may close with 1.9.0**: r3-export (W22) writes POIs to Java, and if that is a plain constants class the POI test reads it instead (uncertain until it ships) | INTEGRATION 3(b) planned list |
| G28, B5 | Allocation-free pose publishing | INTEGRATE the `KineticOdometry` handles, which skip unchanged poses and allocate one array per change (practice only, 13.4); Queen Bee never calls `Kinetic.pose` | `REQUESTS.md` G28, B5: BUG-CONFIRMED; `Kinetic.pose` goes through a per-name `FieldPose` cache in the next library lane (1.10.0) |
| G29 | Library build id | INTEGRATE (`kinetic.pin` plus the tree hash, INTEGRATION 2.4 and 2.5) | |
| G30 | Goal velocity for a tracking position controller | BUILD (field-lock feedforward, 11.2) | |
| G31 (was AP-1) | Partner and dynamic obstacles, time windows | BUILD (`KineticKeepOut.circle` per re-plan; `LegGraph` costs) | INTEGRATION 3(c): partner and dynamic obstacles not planned; `REQUESTS.md` G31: TEAM-BUILDS, and Kinetic's recipe is exactly this adapter |
| G32 (was NEW-1) | Flywheel speed observer | BUILD (`WheelSpeedObserver`) | not planned |
| G33 (new) | Configurable `dt` cap and a long-gap event in mechanism controllers | INTEGRATE what exists: `KineticMechanismControl` already caps its integrator and profile step at 0.1 s (`KineticProfile.MAX_DT`) and divides its velocity estimate by the true `dt` (read in the pinned source), so Queen Bee passes the **measured** `dt`, never a capped one (11.1); the configurable cap and the event stay a request | CHAMPIONSHIP-CODE 10 K9; not planned |
| G34 (new) | Statistical (Mahalanobis) gate, duplicate-frame guard, and innovation output in `KineticPoseEstimator` | BUILD the statistical (d²) gate and the heading gate in Queen Bee's source gates before `addVision` (`LOCALIZATION.md`). The duplicate-frame guard is INTEGRATE: given the real capture time, which Queen Bee passes, the estimator refuses a repeated capture as OUT_OF_ORDER; Queen Bee's own earlier `DUPLICATE` gate stays (it skips the tag solve). Request open for the gate and the innovation output | SIMULATORS 12 #22, CHAMPIONSHIP-CODE 10 K8; the estimator's 14 reasons (pinned source) have no statistical gate; `REQUESTS.md` G34 (duplicates ANSWERED; gate PROPOSE, app W24 to W25, library 2.x) |
| G35 (new) | Actual-versus-reference path trail with along-track and cross-track error | INTEGRATE the display now: `Kinetic.targetPose` for the drive target (15), the Pedro reference as a second pose `Field/PathRef` set as the practice layout's Field widget compare topic, and `Path/Error` with the `poseError` role. BUILD the along-track and cross-track numbers (logged every loop on every Pedro path, `AUTO-PLANNER.md` P10); request open | CHAMPIONSHIP-CODE 10 K4; `REQUESTS.md` G35 (the reference trace is PROPOSE, W21 to W22) |
| G36 (new) | Follower tuning constants tracked by follower version | The gain is FIXED on Kinetic `main` 71740f7 (heading alpha 12; app only, the library pin is unaffected) and ships with 1.9.0; no train build and not the installed v1.8.3 app has it. Until the app in use is built from 71740f7 or later, Queen Bee compares the Drive Tuning page's suggested heading kP with Pedro's own quickstart tuner before writing it (12), because the old constant (18.25) gives about 2.31 times too high a gain. Constants by follower version are PROPOSE (1.10.0, d3-ff) | SIMULATORS 12 #13; `REQUESTS.md` G36, K2, T7 |
| G37 (new) | Motor-curve acceleration limits in `KineticTrajectoryGenerator` | BUILD (the leg library's times are corrected by Queen Bee's `TimingModel` fit from logged legs); request open | SIMULATORS 12 #6; not planned |
| G38 (new, was `LOCALIZATION.md` L-R1) | A published pose with its uncertainty (x, y, heading std devs, drawn as an ellipse) | BUILD (`PoseUncertainty` publishes `Loc/SigmaXIn`, `Loc/SigmaYIn`, `Loc/SigmaHDeg` as numbers); request open | not planned |
| G39 (new, was L-R4) | Tag layouts that change at run time (a tipping game element) | BUILD (`TagMap` per tilt state; `allowedTags` stays the full id set); request open. The drawing is WAIT 1.9.0: r3-types draws dynamic tags from a tag-pose topic, so once it ships `TagMap` publishes the active state's tag poses (practice only) | `REQUESTS.md` G39 (drawing PLANNED, 1.9.0 item/r3d; layout states TEAM-BUILDS) |
| G40 (new, was L-R5) | A public read of the correction the estimator absorbed, and a "looked but found none" flag | BUILD: Queen Bee uses the pinned `correctedThisLoop()` and `correctionX/Y/Heading()` (13.2) and infers whether the fold landed (`EST_FOLD_MISSED`, `LOCALIZATION.md` 4); the absorbed-correction read and the found-none flag stay a request | `INTEGRATION.md` 1.3 (Kinetic's own open gap) |
| G41 (new) | Several named control maps shown for one OpMode (for example one per TeleOp mode) | BUILD (`ControlsLabels` re-publishes the one map when the mode changes, practice only); request open | not planned |
| G42 (new) | A test guard for a team's own OpModes that move hardware outside a match: prompt, A to confirm, stop buttons, stall and frozen-localizer stop, power cap | **BUILD as a thin adapter** (TEAM-BUILDS until a public `KineticTestGuard` ships): `kinetic/gaps/BetaPrompts`, headed `KINETIC-GAP G42: remove when a pin carries a public KineticTestGuard`, the one stop-and-confirm class for every Queen Bee OpMode that moves hardware outside a match, with exactly the proposed `KineticTestGuard` signature so it can be swapped for the import (27.2); no Kinetic plan covers team OpModes yet (Phase C's guards live in Kinetic's test runner, its gamepad feedback in the internal `core`, and `Kinetic.tuning.requireHold(true)` only makes Kinetic's own tests require a hold) | SOLO-TESTING-SPEC 5; `REQUESTS.md` G42 (PROPOSE, M: Phase C on train-solo, or a 1.10.0 tp library lane if Phase C slips) |
| Live planning | Re-plans and goals that are not stored nodes | INTEGRATE `KineticPathfinder.find` (real coordinates for the given alliance: `find` converts to the pedro frame and does not flip; read in the pinned source) plus `KineticToPedro`; **`KineticAuto.pathfindTo` is not used** (it plans and then follows with Kinetic's own holonomic controller, ROADMAP 4 item 3, so it would fight Pedro) | ROADMAP 2 and 3; INTEGRATION 4.1 Alliance |
| Pre-match self-check | | WAIT 1.9.0 (item/dg) | ROADMAP |
| Expansion envelope data | `robot.envelope` in the project's robot block | INTEGRATE: the pinned `protocol.ts` has it, so `emit.py` always writes it (`CONFIG-GEN.md` 9.7) | pinned `protocol.ts` |
| The app's R105 envelope check | The expansion-limit reach line | WAIT 1.10.0 (item/practice2; KB-54) | ROADMAP |
| Practice match scoring | | WAIT 1.10.0 (item/practice2) | ROADMAP |
| Robot 3D pages | | WAIT 1.9.0 (item/r3d, W19 to W24) | ROADMAP |
| Mechanism testkit, `assertLoop` budgets | | WAIT 1.10.0; `KineticCommands.setClock` is INTEGRATE now | ROADMAP 15 |

**Old QB-BT ids to Kinetic's KB ids.** `BETA-TESTS.md` tiers: A hub-connected (nothing drives; KB-11 and KB-48 move
outputs on blocks, B7), B on blocks, C on the floor, D on a field
(the old H, B, F, and FLD). Kinetic's test and tuning pages are being redesigned for one person, so every Queen Bee
procedure names the KB id and its goal, not today's page steps.

| Old id | KB id | Tier |
|---|---|---|
| QB-BT-01 Inputs cost | KB-45 | A |
| QB-BT-02 Competition mode | KB-11 | A |
| QB-BT-03 Tunables round trip | none (Queen Bee's own check) | A |
| QB-BT-04 Robot POIs | KB-13 | A |
| QB-BT-05 Device Tester sensor watch | KB-05 | A |
| QB-BT-06 Loop time agreement | KB-02 | A |
| QB-BT-07 Battery and hub topics | KB-46 | A |
| QB-BT-08 WPILOG round trip | KB-29 and KB-12 | B (KB-29) and A (KB-12) |
| QB-BT-09 Flywheel tuning | KB-26 (burst into a net) and KB-53 | B |
| QB-BT-10 Lift tuning, QB-BT-11 Servo positions | KB-50 and KB-24 | B |
| QB-BT-12 Turret control | KB-50 (turret with soft limits, not `continuous()`) | B |
| QB-BT-13 Device Tester outputs | KB-23 and KB-27 | B |
| QB-BT-14 Drive Tuning with Pedro 3 | KB-30 and KB-31 | C |
| QB-BT-15 Pedro adapter | KB-56 | C |
| QB-BT-16 Estimator SHADOW, then APPLY | KB-41 (D) and KB-08 (A, the orientation-post loop cost) | D and A |
| QB-BT-17 Vision page | KB-43 and KB-44 (the color tuner is a later extra, WAIT 1.9.0; 27.5) | A |
| QB-BT-18 Kinetic's own auto runner on the real robot | KB-55 | C |
| QB-BT-19 Practice Match chips | KB-57 and KB-60 | C (KB-57) and D (KB-60) |
| QB-BT-20 Test Day Robot Check | KB-51 and KB-06 | B (KB-51) and A (KB-06) |
| QB-BT-21 3D Field with the robot model | KB-59 and KB-13 | D (KB-59) and A (KB-13) |
| QB-BT-22 (new) Mechanism control allocation per `update` on a hub | none (`INTEGRATION.md` 4.2 item 4 asks for it) | A on blocks with outputs off, or B |

The map covers 27 KB tests (KB-02, 05, 06, 08, 11, 12, 13, 23, 24, 26, 27, 29, 30, 31, 41, 43, 44, 45, 46, 50, 51,
53, 55, 56, 57, 59, 60), and the table below gives 7 more a Queen Bee home, so 34 are mapped:

| KB | What | Tier | Queen Bee home |
|---|---|---|---|
| KB-35 | Ivy (Pedro) command end conditions | C | `opmodes/beta/QbBeta_35_IvyEnds` under `BetaGuard`; `IvyWrapperEndTest` is the desktop pre-check |
| KB-36 | `Kinetic.targetPose` and the Target outline | D | `opmodes/beta/QbBeta_36_TargetOutline` under `BetaGuard`: `DriveToPose` drives to taped targets while `FieldDraw` publishes `targetPose` and `KineticSetup` the extents |
| KB-37 | PathPlanner bumper-offset sign | D | BLOCKED until the import dialog lands; then an imported path runs in the KB-55 OpMode (`QbBeta_55_*`) |
| KB-38 | BIOBUZZ 3D tag order | D | App only (3D Field page on a `train-r3d` dev build), compared with the field; LOC-B6 (`LOCALIZATION.md` 19) |
| KB-39 | Limelight tx and ty, ty sign, predicted ty and virtual camera | D | LOC-B2 (`LOCALIZATION.md` 19) with the mount calibration of `LOCALIZATION.md` 8.9; no motion |
| KB-40 | Limelight `.fmap` frame axes | D | Limelight and the Vision page only (a `train-tpl` dev build; the Kinetic session supplies the Kinetic-built `.fmap`); no Queen Bee code; the user downloads the official `.fmap` |
| KB-58 | Shooter page with real shots on the field | D | `QbShotCalibration` (table-shot mode) under `BetaGuard`, after KB-53; shots inside about 120 in until `SHOT-PHYSICS.md` 22 open item 6 is answered |

Queen Bee is the beta robot for **all 60** (`BETA-TESTS.md` 2), so it also runs the other 26 as Kinetic wrote them, in
the order of `BETA-TESTS.md` 3: KB-01, 03, 04, 07, 09, 10, 14, 15, 16, 21, 22, 25, 28, 32, 42, 47, 48, 49, 52, and
54; the scratch builds KB-17, 18, 19, and 20 (third-party jars,
the user's OK each time, `BETA-TESTS.md` 1.2 rule 7); KB-33 (the template deployed to Queen Bee's hub as a scratch
build, then Queen Bee's app and configuration restored); and KB-34 (BLOCKED until the import dialog lands). Tests
whose status is not "shipped" need a Kinetic dev build from the matching train, started by the Kinetic session
(`BETA-TESTS.md` 1.1). `BETA-TESTS.md` 4 lists what Queen Bee does not test (OctoQuad, NextFTC, Road Runner, a
motor-driven wrist, and others). Results use the `BETA-TESTS.md` 1.3 entry format (27.4). **No KB test runs on the
StarterBot.** Tier A tests may run on Queen Bee's own hub before the robot is built only if the user allows it (29,
item 1); KB-11 and KB-48 command motors or servos in some steps, so those steps run on blocks with the user present.

## 0.2 Second pass (2026-12-12): what changed

- **Marks.** Every [VERIFY against INTEGRATION.md / ROADMAP.md / BETA-TESTS.md] mark is resolved in place (sections 5,
  7, 10, 12, 19, 20, and 22), each with its source.
- **Contradictions fixed.** (1) `KineticAuto.pathfindTo` is dropped: it plans and then follows with Kinetic's own
  controller (16.6). (2) G22's "answer" was not in the final files (0.1). (3) `Field/KineticShadow` no longer exists;
  the estimator publishes `Field/Fused` (6.2, `INTEGRATION.md` 4.1 Fusion). (4) The match allocation budget now counts
  Kinetic's own `KineticMechanismControl.update` allocation (24). (5) Beta results use `BETA-TESTS.md`'s entry format
  and its no-names rule (27.4). (6) The repo is public (section 0). (7) The noise view is a Mechanisms step, not a
  Drive Tuning step (12). (8) Old tier "H" is tier A (27.1).
- **One-person testing.** Kinetic's `SOLO-TESTING-SPEC.md` Phase A is app-only; Phase C adds robot-side guards to the
  library. Queen Bee does not duplicate them: G26 is WAIT (0.1) for Kinetic's library OpModes, and Queen Bee's own
  OpModes use `BetaPrompts` (BUILD, request G42, since the 2026-12-12 second reconciliation; 27.2), and procedures never depend on today's page steps (11.4, 12, 27.5). Queen
  Bee runs the spec's real-robot checks (27.7). The drive motors have no encoders on Queen Bee, so Phase A's
  frozen-pose watchdog cannot guard a Pedro follower run (12, 27.5).
- **Field numbers.** Keep-outs and estimator bounds now come from `data/field.json`: game-manual values, with
  [MEASURE] defaults until the team measures its field (13.2, 16.2; `docs/FIELD-MEASURE.md`).
- **Research.** Command leaves post goals every loop and every task ending is tested (17.1, CHAMPIONSHIP-CODE 9.6 T1);
  the measured `dt` goes to Kinetic's controllers (11.1); new generic requests G33 to G37 (0.1, 26).

## 0.3 Third pass (2026-12-12): what changed

**Marks resolved** (each now carries its source in place):
- Control names (9): SDK field names such as `right_trigger` and `dpad_down`, read in the pinned
  `KineticControls.java` (7128e3c).
- Mechanism view size units (11.3): inches unless `units(...)` says otherwise, origin at the bottom left (pinned
  `Kinetic.mechanismView` Javadoc).
- Values-only save (11.4): the Mechanisms page's Save step offers "Copy the values" for `@KineticTunable` fields and
  "Values only, in your library's form" for SolversLib and FTCLib forms (Kinetic `docs/mechanisms.md`, Save, on local
  `main` 4049688).
- `deadline` and `race` argument order (17.1): `deadline(deadlineCommand, others...)`, `race(commands...)` (pinned
  `KineticCommands.java`). This exposed a bug in the SHOOT example, fixed there.
- Shot session (18.4): it reads no arbitrary robot topic (Kinetic `docs/shooter-vision.md`, Shot session).
- WPILOG entry format and mark kinds (22): read in the app's `wpilogMap.ts` and `robot/events.ts` on local `main`
  4049688; KB-29 still checks a real file.
- Rotation target `t` (16.4): the waypoint parameter, and Kinetic interpolates heading in arc distance, so the
  converter does too (pinned `KineticPathSampler` and `KineticTrajectoryGenerator`).
- Practice Match with a team sim (20): narrowed to the one open point (how the page tells a team host from Kinetic's
  own simulator).

**Marks left** (the final inputs do not say): CAD values (5, 11.1); the Pedro 3.0.1 class, heading, progress, and
speed-cap names (16.4, Pedro's own source decides); how the Drive Tuning bridge finds a team's constants class (12,
K6; first KB-30 run); the Practice Match source label for a team host (20); the user's tier A decision (27.1).

**Contradictions fixed:**
1. `kinetic-requests.md` was behind this file: it had G1 to G32 and T1 to T10, still said G22 was answered, and had
   no "Research items not filed" section. It now has G33 to G37, T11 and T12, the corrected G22, G26 as WAIT, K2
   answered, K7 withdrawn, and the research list.
2. The SHOOT command in 17.1 put the `waitSeconds(3.0)` inside a `deadline` whose deadline was the "nothing held"
   condition, so the 3 s time box never ended it.
3. Section 25 headed the G26 checklist `KINETIC-GAP G26` and had no row for `kinetic/gaps/BetaPrompts`. The
   checklist is headed `KINETIC-GAP SOLO-C`; `BetaPrompts` was later made BUILD under request G42 and headed
   `KINETIC-GAP G42` (second reconciliation, 0.4).
4. QB-BT-16 listed KB-08 as a tier D estimator step; KB-08 is the Limelight per-loop orientation-post cost, tier A
   (`BETA-TESTS.md` 2; `ARCHITECTURE.md` 16.1 step 8). QB-BT-17 listed the color tuner under KB-43 and KB-44, which are
   the Limelight card and camera video; `BETA-TESTS.md` 4 lists the color tuner as not Queen Bee's (it assumed no
   webcam color pipeline), so it is now an offered extra (27.5).
5. G36 was P2 here; Kinetic's own triage confirms a suggested heading gain about 2.3 times too high for every Pedro 3
   team, so it is P1, and the Drive Tuning row (12) and QB-BT-14 now check that gain against Pedro's own tuner.
6. Named commands (17.2) used the factory form and a name list of their own; `AUTO-PLANNER.md` 13.2 registers the
   INIT-built trees as shared instances under seven task names (`qb.shoot` and the rest). 17.2 now follows it, and the
   command-core fallback in 17.1 is dropped (ticks allocate nothing, read in the pinned source).

**Kinetic's triage of the simulator report** (`SIM-TAKEAWAYS-TRIAGE.md`, 2026-12-11). Recommendations that wait for
the user's plan amendments, so no tag in 0.1 changes; the requests stay open and the adapter is re-tagged when a plan
item names it. Rows touched: G1 (K12-01, K12-02 truth role), G2 (K12-03 component parents and POI follow, 1.9.0
r3-comp), G5 (K12-25 `Poi.component` and a `cameraPose` role, 1.9.0 r3-comp), G10 (K12-24 range-sensor helper), G15
(K12-28 testkit duty clamps and fuse gauge), G19 (K12-18 loop card), G34 (K12-22 app-side gate and innovation; a
library gate in 2.x), G36 (K12-13, ranked first), G37 (K12-06, 2.x).

**Research applied** (SIMULATORS 11 and 12, CHAMPIONSHIP-CODE 9 and 10; neither section 9 nor 11 names this file, so
these follow from takeaways that touch Kinetic calls):
- `Drive/LimitReason` in the drive topics (12; CHAMPIONSHIP-CODE 9.4 D1, `ARCHITECTURE.md` 12).
- Loop health topics with p99, soft and hard overruns, the worst section, and GC counts (6.2; SIMULATORS 11.4 item 6).
- `Field/Truth` from the desktop sim host only (20; SIMULATORS 11.1 item 4, triage K12-02).
- No Queen Bee flywheel auto-tune OpMode (11.4): CHAMPIONSHIP-CODE 9.7 O2 asks for one in `CONFIG-GEN.md` 10, but
  `ROADMAP.md` 4 item 6 says INTEGRATE Kinetic's flywheel tools, so its settle-test idea went to Kinetic inside G32.
- Simulator items 33 to 37 are not filed (`kinetic-requests.md`, "Research items not filed").

## 0.4 Second reconciliation (2026-12-12): what changed

- **One button rule and one guard class.** `BetaPrompts` is BUILD under new request G42 (headed `KINETIC-GAP G42`)
  for every Queen Bee OpMode that moves hardware outside a match; the G26 checklist stays WAIT (SOLO Phase C re-cut)
  for Kinetic's library OpModes; A confirms; X, B, and BACK always stop; any other button stops unless declared
  (27.2). Phase A is planned, not built (11.4).
- **KB homes.** Kinetic's OpModes are never wrapped and get no 0.6 clamp; `QbShotCalibration` runs KB-53's shot part,
  KB-58, and KB-59 under `BetaGuard`; KB-55 runs Kinetic's own auto runner in `QbBeta_55_*`, the one exception to the
  `KineticAuto` ban (4, 12, 16.6). Tiers follow `BETA-TESTS.md` (QB-BT-08, 17 to 21 fixed), and KB-35 to KB-40 and
  KB-58 have homes (0.1), so 34 KB tests are mapped.
- **Pinned facts used.** Per-piece `launchCount` with `meta.element` (10, G6 trimmed to app parts); the Device Tester
  watch reads IMU, I2C distance, switch, and color only (18.7, `PortCheck` BUILD); the Competition Mode OpMode
  switches the flag on START, so Robot Check reads its snapshot in INIT and stops without START (8.4, 19); the
  envelope data is INTEGRATE and only the app's R105 check waits (0.1, 23); `competitionMode`'s Javadoc is at line
  1849 (19).
- **Copy procedure.** `INTEGRATION.md` 2.4 steps 1 to 3 as written, its step 4 replaced by Queen Bee's checks and a
  commit in the user's format, then the step 5 drift check (3.2).
- **Requests.** G38 to G42 filed (0.1, 26); L-R6 folded into G34; the estimator gets `maxRangeIn` (13.2); logs use
  `WpilogRoundTripTest` and `WpilogKineticOpenCheck` (22).

## 0.5 Kinetic's answers to the requests (2026-12-12): what changed

Kinetic's reply file `REQUESTS.md` is FINAL (2026-12-12; it answers `kinetic-requests.md` against the pin 7128e3c,
from reading code and docs only). Each verdict, its target release, and what Queen Bee does meanwhile are in
`kinetic-requests.md`, "Kinetic's answers". This pass applied every item on Kinetic's "Act now" list. Where 0.5 and an
older line in this file disagree, **0.5 wins**; the rows of 0.1 are updated to match.

- **Pin (K1, B2, G29).** 7128e3c (tree 7eaa9c5) is still current: no train and not `main` changed `robot/src` after
  it. The copy is identified by the commit and tree in `kinetic.pin`, never by `VERSION`. Nothing changes.
- **B1 and G13: auto selection, and the `KineticAuto` rule (a conflict, resolved).** Kinetic confirmed B1: in
  competition mode both chooser reads return their code default, so its template auto runs the alphabetically first
  auto for the project's default alliance, and a blue match can run red's flip. The fix (`KineticAuto.Options`
  `defaultAuto` and `defaultAlliance`, a JVM test, and the template setting both from `RobotConstants`) targets
  1.10.0 on item/tpl (a P1 fix could ship sooner) and reaches Queen Bee only in a new pin. Kinetic's workaround until
  then is a gamepad picker in the team's own OpMode that calls `KineticAuto.load(name)` and
  `KineticAuto.setAlliance(a)`, which stick in competition mode. That looked like a clash with this design's rule that
  `KineticAuto` is used only in beta OpModes. It is not one, and the rule now holds with no exception: **every
  `KineticAuto` call lives in `opmodes/beta/QbBeta_55_*` and nowhere else** (`ArchitectureTest`, 3.3).
  1. Queen Bee's match AUTO never asks Kinetic which auto to run. Mode 1 and Mode 2 are Queen Bee's own, chosen by
     `AutoSelector` (BUILD), so B1 cannot reach a match, and no match OpMode gains a `KineticAuto` call.
  2. `AutoSelector` no longer calls `KineticAuto.setAlliance` either (the one call that broke the rule before). Read
     in the template's library copy (its auto package equals the pin's, `REQUESTS.md` G13): with no auto loaded,
     `setAlliance` only stores a static alliance and publishes nothing, and that value lives on after the OpMode
     until `KineticAuto.reset()`. An explicit alliance beats the app's chooser, so it would have masked the chooser in
     a later KB-55 run. The app sees the alliance through `Kinetic.route("Auto").alliance(a)` (17.3).
  3. The picker goes where Kinetic's choosers really pick what runs: KB-55's B1 step,
     `opmodes/beta/QbBeta_55_B1Check` (27.2, 27.5 QB-BT-18). It is tier A and INIT only: it configures `KineticAuto`
     with no drivetrain, never calls `start`, and writes no output; `MATCH_LOCK` builds refuse it like every beta
     OpMode. It turns competition mode on by code request (`Kinetic.competitionMode(true)`, never the flag file),
     shows what `KineticAuto.chooser()` and `alliance()` return (the bug: the first auto and the default alliance),
     then runs the picker (D-pad up and down step `KineticAuto.autos()` through `load(name)`; D-pad left sets Red and
     D-pad right sets Blue through `setAlliance`; not Kinetic's suggested X and B, which Queen Bee's button rule keeps
     as stops, 27.2) and shows `loadedAuto()` and `alliance()` (the workaround). Its `stop()` clears its own request
     with `competitionMode(false)` and calls `KineticAuto.reset()`. It is a thin adapter headed
     `KINETIC-GAP B1: remove when the pin carries KineticAuto.Options defaultAuto and defaultAlliance (1.10.0)`.
  4. KB-55 itself (T9, the tier C runner `QbBeta_55_AutoRunner`) runs with competition mode off, as Kinetic says, so
     the app's choosers are what it tests. Its `init()` calls `KineticAuto.reset()` first, so no alliance or auto
     left by an earlier OpMode masks them, and it never calls `load` or `setAlliance`.
  5. When a pin carries the 1.10.0 fix (WAIT 1.10.0), both KB-55 OpModes set `Options.defaultAuto` and
     `defaultAlliance` from two `QbTuning` constants, `BETA_55_DEFAULT_AUTO` and `BETA_55_DEFAULT_ALLIANCE` (Queen
     Bee's counterpart of the template's `RobotConstants`); the B1 step then checks that competition mode returns
     them, and the picker is deleted. `AutoSelector` stays (it picks Queen Bee's own modes, not `.kauto` files).
- **G22 and K3: planning classes off the OpMode thread.** Kinetic's statement can be used now: `KineticPathfinder.find`,
  `buildGrid`, and `inflateIn`, `KineticTrajectoryGenerator.generate` and `tryGenerate`, and `KineticCollision.check`,
  `checkPath`, and the geometry helpers are static, pure functions of their arguments; each call allocates its own
  working data; their only static fields are constant arrays that are never written; `find` never throws; none of
  them (nor `KineticProject`, `KineticPath`, `KineticTrajectory`, or `KineticPathSampler`) publishes. `KineticProject`
  and `KineticPath` are immutable and safe to share read-only; the lazy lists of `KineticTrajectory.states()` and
  `KineticPathSampler.samples()` race benignly. Public arrays (`KineticKeepOut.points`, `KineticProject.linkedWaypoints`
  values, `Grid.blocked`, the public static String arrays) are never written. `KineticAuto`,
  `KineticHolonomicController`, `KineticMecanum`, and `KineticAutoPlan` stay on the OpMode thread. So G22 is
  INTEGRATE on the worker now, `KineticCollision` joins the worker's calls, and the two-thread JUnit test stays as a
  re-pin check instead of a gate; FieldLab FL-03's per-use deadline is still the other gate (4, 16.6;
  `ARCHITECTURE.md` 5.2). The Javadoc, a docs row, and Kinetic's own two-thread test are PROPOSE for 1.10.0.
- **B6: the listener thread.** `TunableListener` runs on a Kinetic server thread (the connection's reader thread for
  laptop edits, saves, and reverts; the broadcaster thread about once a second for values robot code assigned), never
  on the OpMode thread, and not when saved values are applied at registration. `TuningShadow`'s counter plus its
  per-loop copy is the right adapter (Kinetic, G23); nothing in it changes (8.3). The Javadoc fix is 1.10.0.
- **G25: WAIT becomes BUILD.** Kinetic corrected Queen Bee's WAIT: the 1.10.0 "settings snapshot" (m3-snap) is a
  Device Tester snapshot of motor settings, not a tuning override count. The count stays `TuningShadow`'s, and Robot
  Check reads the list from the Kinetic Competition Mode OpMode at INIT, which already shows it (8.4). The public
  `Kinetic.tuningOverrideCount()` and `tuningSnapshot()` are PROPOSE for 1.10.0.
- **G26 and G42: test guards.** Phase C (the confirm step and the stop inputs in Kinetic's own test OpModes) is
  PLANNED on train-solo (item/solo); its timing is decision D6 and its release (with 1.9.0 or its own point release)
  decision D7. The team-set power cap is PROPOSE, so Queen Bee keeps `BetaGuard`'s own 0.6 clamp. The Device Tester's
  raw `power` command has no cap below 1, so the `LIBRARY-OPMODE-SAFETY` checklist names a small power for KB-23 and
  KB-27 (27.3 item 6). G42 is PROPOSE (a public `com.kinetic.KineticTestGuard`, M, in Phase C or a 1.10.0 tp library
  lane) and TEAM-BUILDS until then: `BetaPrompts` stays, now a thin adapter headed
  `KINETIC-GAP G42: remove when a pin carries a public KineticTestGuard`, whose public methods keep exactly the
  proposed signature so it can be swapped for the import (27.2, 25).
- **G36 and K2: the heading gain.** FIXED on Kinetic `main` 71740f7 (`PEDRO_HEADING_ALPHA = 12`, app only, so the
  library pin is unaffected); it ships with the next release built from `main` (1.9.0). No train and not the
  installed v1.8.3 app has it, so their suggested heading kP is still about 2.31 times too high. Queen Bee keeps
  comparing it with Pedro's own tuner until the app in use is built from 71740f7 or later (12, QB-BT-14).
- **B4 (G14).** Kinetic's docs and season pack cite TU11 (BUG-CONFIRMED). Queen Bee treats those citations as stale and
  checks R704 and R904 against the TU13 manual itself (19 item 6).
- **B5 (G28).** `Kinetic.pose` allocates on every call (BUG-CONFIRMED; fixed in the next library lane, 1.10.0). Queen
  Bee never calls it: its `KineticOdometry` handles skip unchanged poses and allocate one array per change, practice
  only (13.4).
- **B7.** Fixed in Kinetic's `BETA-TESTS.md`: tier A's header now says two rows move outputs on blocks. KB-11 and KB-48
  run their motion steps on blocks with the user present, and are skipped on a bare hub (27.5, 29 item 1).
- **G17.** A pass-through `KineticDrivetrain` would let `KineticAuto.start(command)` run with Pedro. Queen Bee does not
  need it: `TaskExecutor` ticks its own command trees (17.1), and `KineticAuto` stays in the KB-55 OpModes.
- **G31.** Kinetic's recipe (a copy of the project with an extra `KineticKeepOut.circle`, one `find` per re-plan) is
  exactly `PartnerKeepOut` (16.6). No change.
- **G34.** Duplicate frames are already refused: given the camera's real capture time, a second `addVision` with the
  same capture is OUT_OF_ORDER. Queen Bee passes the hub stamp minus the camera's latency fields (`LOCALIZATION.md`),
  and keeps its own earlier `DUPLICATE` gate (a repeated frame never reaches the tag solve). The d² and heading gates
  stay BUILD; the gate and innovation output are PROPOSE (app W24 to W25, library 2.x).
- **G35.** The display is INTEGRATE now: the drive target already goes out every loop through `Kinetic.targetPose`
  (15); the Pedro reference also goes out as a second pose `Field/PathRef`, which the practice layout sets as the
  Field widget's compare topic (both traces trail), and `Path/Error` (`[x, y, heading]`) carries the `poseError` role
  for the widget's readout. Along-track and cross-track error stay Queen Bee's numbers, logged every loop.
- **G39.** Drawing a tag layout that changes is PLANNED for 1.9.0 (r3-types reads tag poses from a topic), so it is
  WAIT 1.9.0; the per-tilt `TagMap` stays BUILD.
- **K6.** Answered: the app finds config values by builder type (for example `FollowerConstants`), and the robot side
  builds the follower from a factory string the page suggests (`package.Class#createFollower`) (12).
- **K8.** FieldLab never hand-writes `tunables.json` or `server.json`, restores files with their original times (a new
  time on an old `autos/` or `robot3d.json` file can beat the APK copy), and restores the flag file exactly
  (`ARCHITECTURE.md` 17; `TEST-PLAN.md` 8.2).
- **Not changed.** The other PLANNED and PROPOSE answers (G1, G2, G3, G5, G6, G7, G9, G10, G15, G16, G19, G20, G21,
  G23, G24, G27, G30, G32, G33, G37, G38, G40, G41, the F items) need no Queen Bee change now; their tags stay, and
  each is re-tagged only when a pin carries it. Kinetic's DECLINE answers (G8, G12, F3, F6, F8) confirm BUILD.

## 0.6 Re-pin to de5542d (2026-12-14): what changed

The pin moved (user, 2026-12-14) from 7128e3c to `lib/qb-prerelease` at **de5542d** (library tree **f6947a8**),
which is pushed to the public Kinetic-Dashboard, so the commit resolves there. It adds item/tpl's B1 competition
defaults and the solo (one-person testing Phase C), r3d, and dg library changes. `VERSION` still says 1.8.3. The copy
was made with `INTEGRATION.md` 2.4 steps 1 to 3 (`PIN=de5542d`), then `tools/kinetic/pin.py --write` and
`--copy-fieldlab` (3.2): 129 files (127 before; new `KineticTestGuard` and `core/GamepadFeedback`), `kinetic.gradle`
and the license file unchanged. Where 0.6 and an older line in this file disagree, **0.6 wins**; the history in 0.1 to
0.5 is kept as written.

- **API.** Additive only: no Queen Bee or FieldLab call site had to change. New: `Kinetic.tuning` (`maxPower`,
  `requireHold`, `outputCapLine`), the public `com.kinetic.KineticTestGuard`, `KineticAuto.Options` `defaultAuto` and
  `defaultAlliance`, a competition-mode INIT picker and `onInitLoop` and `onStop` hooks in `KineticAutoOpMode`, the
  role `KineticRoles.CAMERA_POSE` (no builder sets it, and its layout is not fixed yet, so G5 stays BUILD), and solo
  guards with rumble and light cues in Kinetic's test runner. `KineticApiSurfaceTest` gains rows 60a and 60b (23).
- **Behavior change: the output cap (G26).** With no `Kinetic.tuning.maxPower` call, Kinetic now caps every Kinetic
  test at 0.6 (its flywheel and roller Max speed test exempt). Queen Bee sets
  `QbTuning.KineticTests.MAX_POWER = 1.0` [TUNE] in `KineticSetup.once()` (the `@OnCreateEventLoop` hook, so it applies
  before any Kinetic test OpMode runs). That keeps this file's rule that Kinetic's library OpModes get no 0.6 clamp
  (0.4, 27.2): Drive Tuning's top-speed and coast runs measure Pedro's real maximum velocities and deceleration, and the
  flywheel tests (KB-25, KB-26, KB-50, KB-51, KB-53's tuner part) reach match shot speeds (0.6 holds the flywheel near
  the 120 in shot range, `SHOT-PHYSICS.md` 22). Lower outputs come from each test's own cap, which can only be lower:
  Kinetic's per-test default (0.4) and the `powerCap` set per mechanism in the app, kept low for the lift, which runs
  into hard stops with no switch. The turret (`TurretTuningProgram`, G7) and the shovel (`ShovelTuningProgram`) have
  no Kinetic test, and Queen Bee's own programs keep their own clamps. In this pin the cap reaches the mechanism tests
  and Burst's feeder; the drive procedures do not report power to the solo guard yet (Kinetic lanes solo-c2a and
  solo-c2b), so the next re-pin re-checks that Drive Tuning runs at full power under the 1.0 cap.
- **Hold to run: off, the team's choice.** `QbTuning.KineticTests.REQUIRE_HOLD = false` [TUNE]
  (`Kinetic.tuning.requireHold`). With true, every powered Kinetic test runs only while Run is held in the app, and
  the robot refuses one started any other way, including every start from an app that sends no `params.run`
  (`KineticTestRunner`'s `HOLD_REQUIRED_UPDATE`). No released Kinetic app sends it: 1.8.3 and Kinetic's main do not;
  only an app built from the unmerged item/solo branch (or later) does, and de5542d adds only the robot side. So true
  would block every powered Kinetic test with the installed 1.8.3 app. It stays false until the team chooses hold-to-run
  (it was not part of the re-pin's OK) and an app with `hello.features.soloRun` is installed; turning it on is a re-pin
  or app-update step. What true would give: the lift, turret, and shovel stop on hard stops with no switch, so letting
  go is the one stop that needs no reach for the Driver Station; the cost is that a walk-up test with both hands at the
  robot (KB-26's hand-fed Burst, 29 open item 4) needs a second person on the button.
- **FieldLab: no `Kinetic.tuning` call, on purpose.** No FieldLab card runs through Kinetic's cap: every card power goes
  through `FieldLabGuard.clamp` (0.6 by default, 0.4 for FL-09's turn, 0.05 and 0.06 in FL-01 and the mix runner), so
  no FieldLab measurement changes. The Kinetic default 0.6 then applies only to Kinetic's own test OpModes in the
  FieldLab APK, which no card uses, and equals `FieldLabGuard.DEFAULT_CLAMP`.
- **B1 and G13: delivered.** `KineticAuto.Options` `defaultAuto` and `defaultAlliance` are in the pin: with no chooser
  choice (competition mode) the auto is the loaded one, else `defaultAuto`, else the first by name; the alliance is
  `setAlliance`, else `options.alliance`, else the chooser, else `defaultAlliance`. Queen Bee's match AUTO still never
  calls Kinetic's auto runner (`AutoSelector`; `ArchitectureTest`), so B1 never reached a match and the new options
  change nothing there. Kinetic's INIT picker (gamepad 1 D-pad up and down for the auto, X for blue, B for red) lives
  in `KineticAutoOpMode` and runs only in competition mode. `QB Auto` is a plain OpMode, so the picker never runs in
  it and cannot clash with QB Auto's own INIT keys (gamepad 1 D-pad up and down for the route, D-pad left and right for
  the alliance, X held 1 s for the route check); `docs/CONTROLS.md` says so. For KB-55 (not built yet): the thin
  picker `QbBeta_55_B1Check` of 0.5 item 3 is not built, since its removal condition is already met. Both KB-55
  OpModes set `Options.defaultAuto` and `defaultAlliance` from `QbTuning`'s `BETA_55_DEFAULT_AUTO` and
  `BETA_55_DEFAULT_ALLIANCE`, added with them (0.5 item 5; the template does the same from `RobotConstants.Auto`),
  and leave `options.alliance` null, so an explicit pick still wins: a loaded auto (`load`, or a file sent from the
  Auto Builder) and `setAlliance` always beat the defaults. The B1 step becomes a check that nothing moves: with
  competition mode on by code request, `chooser()` and `alliance()` return the two constants until a pick. The runner
  `QbBeta_55_AutoRunner` runs with competition mode off (T9), so Kinetic's picker stays off in it; X and B as picker
  keys would act only in INIT, where nothing moves, so they never weaken the run's stop keys (27.2).
- **G42: delivered.** The public `com.kinetic.KineticTestGuard` is in the pin: `Tier` READ, HAND, STAND, WALK, HOLD;
  `drive(tier)` and `mechanism(tier, topEncoderSpeed)`; `exemptKeys` as key bits (X, B, and BACK can never be exempt);
  `maxPower` (never above the team cap); `timeLimit` (10 s default, 600 s at most); `confirmed`, then `arm()`, then
  `mustStop` every loop (an optional turn rate); `clamp`, `disarm`, `reason`; a refusal in competition mode; Phase C's
  stall numbers. Its signature differs from the one proposed (tier names, `arm()` after `confirmed`, int keys, no
  `begin(name)`), and `BetaPrompts` was never built, so it will not be: Queen Bee's own moving OpModes (M8) use
  `KineticTestGuard` directly (row 60a, INTEGRATE), and `BetaGuard` keeps its 0.6 clamp, the `MATCH_LOCK` refusal,
  the Driver Station lines, and `BetaLog` around it (27.2's `BetaPrompts` block now describes the guard's job, not a
  class to build). Tiers: blocks and floor runs STAND (or HOLD for a run that must end when A is released), hub-only
  READ. FieldLab's `FieldLabGuard` (headed `KINETIC-GAP G42`) is the one built adapter; its swap for the import is
  open (it follows M8, with `FieldLabGuardTest`'s cases re-run against the guard).
- **G26: mostly delivered.** Kinetic's test runner now guards every solo run with a `KineticTestGuard` (X, B, and BACK
  on either gamepad stop; the time limit; power over the cap and the stall stop for procedures that report power and
  speed, which none does yet in this pin), refuses in competition mode, and cues start and end with rumble and light;
  the team-set power cap is `Kinetic.tuning.maxPower`. The `LIBRARY-OPMODE-SAFETY` checklist (27.3 item 6, not written
  yet) drops its power-cap line and stays only until the drive and mechanism procedures report power and speed; it
  keeps the Device Tester's small raw `power` (no cap below 1 there).
- **Re-test (27.6) when the robot is built.** One-person testing in the library: SOLO-1 to SOLO-11 (27.7) and the
  guard check of 27.2; the output cap: KB-50, KB-24, KB-26, KB-53's tuner part, QB-BT-22; dg and r3d: KB-05, KB-23,
  KB-13, KB-59; Auto Builder: KB-55 with the B1 check. Nothing moved on a robot for this re-pin.
- **Public guard.** `tools/guards/check_public.py`'s known `KineticProject.java` warning (a field number in the
  pinned copy) is still upstream (the file is unchanged at de5542d).

## 1. The short version

1. **Pin:** the Kinetic library is copied into `QueenBee/TeamCode/src/main/java/com/kinetic` (and FieldLab's) from the
   branch `lib/qb-prerelease` at de5542d (tree f6947a8; 7128e3c until 2026-12-14, 0.6) with `INTEGRATION.md` 2.4's
   copy command, recorded in
   `kinetic.pin` at the project root, never edited, checked by `KineticManifestTest` (the 2.5 `copyMatchesPin`
   pattern) and `KineticApiSurfaceTest` in CI.
2. **One thread, one clock:** only the OpMode thread calls Kinetic (the one exception: the planning classes on the
   worker, on Kinetic's G22 statement, 4). `KineticCommands.setClock` is set to Queen Bee's
   loop clock on the robot, in the sim, and in replay. Mechanism controllers get the loop's `dt` explicitly.
3. **Publishing never feeds logic.** No match decision reads a Kinetic input (`number`, `toggle`, `chooser`, `button`).
   Tunables reach logic only through `TuningShadow`'s snapshot taken at the read phase, and every change is logged.
4. **Match mode costs almost nothing:** in competition mode every publish call returns after one check; Queen Bee's
   match loop allocates 0 bytes and spends about 0.1 ms in Kinetic calls [est].
5. **Practice mode publishes in slices:** about 1.5 ms per loop [est, VERIFY on the hub] with a fixed slice schedule
   and 10 Hz and 5 Hz drawings.
6. **Mechanisms:** `KineticMechanismControl` runs the turret (TURRET), flywheel (FLYWHEEL, group `Shooter`), lift
   (LIFT), intake and indexer rollers (ROLLER); servos with feedback publish under mechanism groups with roles; the
   Mechanisms page and the Mechanism Tuning OpMode tune the lift, flywheel, and rollers; the turret is tuned with
   Queen Bee's own `QbTurretTuning` (BUILD, request G7).
7. **Drive:** Pedro follows; the Drive Tuning page tunes Pedro; `KineticAdapters.pedro(follower, "Pedro", "Path")` at
   10 Hz in practice only.
8. **Pose:** `KineticPoseEstimator` is the fusion (INTEGRATE, `ROADMAP.md` item 11), fed Queen Bee's turret-corrected
   tag poses (BUILD) and odometry through Queen Bee's wall and contact correction layer (BUILD); SHADOW first, APPLY
   after the sim and replay gate (13.3). `Field/Robot` is the fused pose.
9. **Paths:** Kinetic plans paths live on the robot (the user's answer): `KineticPathfinder.find` for re-plans and
   goals that are not stored nodes, with the partner as a `KineticKeepOut.circle`; the desktop-built leg library is
   the cache and fallback; `KineticToPedro` (BUILD) hands paths to Pedro; command trees are ticked by Queen Bee's
   `TaskExecutor` (16). `KineticAuto.pathfindTo` is not used: it follows with Kinetic's own controller, not Pedro.
10. **Requests:** G1 to G42, bugs B1 to B7, ideas F1 to F16, questions K1 to K8, and tests T1 to T12 are in
    `kinetic-requests.md`, all generic. Section 0.1 says which became WAIT 1.9.0, WAIT 1.10.0, WAIT (one-person
    testing Phase C, Kinetic's library OpModes only), INTEGRATE, or BUILD.
11. **Beta robot:** Kinetic's KB tests from the final `BETA-TESTS.md`, mapped from the old QB-BT-01 to QB-BT-21 in
    0.1. Kinetic's own OpModes run under Kinetic's guards and the `LIBRARY-OPMODE-SAFETY` checklist, never wrapped;
    Queen Bee's `QbBeta_*` OpModes and the KB runs in `QbShotCalibration` run under `BetaGuard` (27.2); all with the
    user's safety rules; results in `docs/kinetic-beta-results.md`.
12. **Changes needed in `ARCHITECTURE.md`** are listed in section 30, not made silently.

## 2. What the pin holds

| Piece | Kinetic train | In `lib/qb-prerelease` at de5542d | Queen Bee needs it for |
|---|---|---|---|
| Core API (topics, groups, roles, tunables, controls, status, marks, `Kinetic.loop`, competition mode) | v1.8.3 | Yes | Everything |
| `KineticPoseEstimator` (vision plus odometry fusion) | `main`, ships 1.9.0 | Yes | The fusion; SHADOW, then APPLY (section 13) |
| `KineticMechanismControl`, `KineticMechanismView`, `KineticProfile` | `main` | Yes | Mechanisms (section 11) |
| `KineticPathfinder`, `KineticTrajectoryGenerator`, `KineticCollision`, `KineticProject`, `KineticPath`, commands | `main` | Yes | Leg library and commands (sections 16, 17) |
| `Kinetic.inputs`, `@KineticInput`, `core/InputsPublisher` | `item/tpl`, ships 1.10.0 | Yes | IO inputs publishing (section 7) |
| `KineticGains.gravityAngleOffset`, drive tuning steps (OctoQuad) | `item/tpl`, ships 1.10.0 | Yes | Available; not needed by current mechanisms |
| `KineticRobot` (POIs from `robot3d.json`) | `item/r3d`, ships 1.9.0 | Yes | POI check (section 21) |
| `TesterWatch`, `KineticDeviceTester`, Device Tester sensor watch, the `KineticCore` change | `item/dg`, ships 1.9.0 | Yes | Port checks (section 18.7) |
| `Kinetic.tuning` (output cap, hold to run), `KineticTestGuard`, solo-run guards in the test runner, `KineticAuto.Options` `defaultAuto` and `defaultAlliance` | item/solo, `item/tpl` | Yes (since de5542d, 0.6) | Kinetic test settings (0.6), the guard for Queen Bee's own moving OpModes (27.2), KB-55 |
| Practice match scoring, the app's R105 envelope check (the envelope data itself is already in the pinned `protocol.ts`), Auto Builder additions | `item/practice2`, ships 1.10.0 | App only, no robot library change | Practice tools (section 10) |

Both are in the pin now, so `RobotPoints` can call `KineticRobot.poi` and `PortCheck` retires once the sensor watch
covers Queen Bee's devices (KB-05).

## 3. Pulling the library in and keeping it in sync

### 3.1 What the copy contains

```
QueenBee/TeamCode/src/main/java/com/kinetic/**     the library, byte-identical to the pin's tree; nothing added inside
QueenBee/TeamCode/kinetic.gradle                      from the pin (build info and source zip in the APK)
QueenBee/kinetic.pin                                  the pin record, outside the mirror
QueenBee/KINETIC-LICENSE.md                           Kinetic's license note, outside the mirror
FieldLab/.../com/kinetic/**                           the same copy (FieldLab compiles it); FieldLab/kinetic.pin equal
```

`kinetic.pin` (written by the copy command of `INTEGRATION.md` 2.4, plus one line Queen Bee's pin step adds):

```
commit=<full 40-character hash of de5542d>
tree=<full hash of f6947a8>
VERSION = "1.8.3"
sha256=<SHA-256 over sorted relative paths and CR-stripped contents, as copyMatchesPin() computes it>
```

There is no `KINETIC_VERSION.md` or `MANIFEST.sha256` inside `com/kinetic`, and Queen Bee adds no license file there (from 1.9.9 the pinned tree carries its own `LICENSE` and `NOTICE`, which the mirror copies like any other file): anything added there would
make the folder differ from the pin's tree and break the tree compare.

### 3.2 The copy procedure (one person, one commit)

1. Ask the Kinetic session which commit to take (it names new commits; the user's rule: Queen Bee stays up to date with
   new and pre-releases). Read its change notes for that commit.
2. Run `INTEGRATION.md` 2.4's steps 1 to 3 exactly as written (export, mirror, record the pin). They replace the
   whole `com/kinetic` folder (stale files deleted), never merge, and write `kinetic.pin`. **Skip 2.4's step 4** (its
   test-and-commit line uses a commit message outside the user's format and runs before Queen Bee's checks); Queen
   Bee's steps 3 to 6 below replace it. One adaptation: the git root is `code/` and the Android project is
   `code/QueenBee/`, so steps 1 to 3 run inside `QueenBee/` (paths `TeamCode/...` as written, `kinetic.pin` lands in
   `QueenBee/`, which is the `../kinetic.pin` that 2.5's test reads from `TeamCode/`). After the commit (step 6), run
   2.4's step 5 drift check with the repo path: `git rev-parse HEAD:QueenBee/TeamCode/src/main/java/com/kinetic`.
3. Run Queen Bee's `tools/kinetic/pin.py --write` (BUILD, small): adds the `sha256=` line to `kinetic.pin` and copies
   the same tree and `kinetic.pin` into FieldLab.
4. Build and run, in this order: `:TeamCode:assembleDebug`; `KineticApiSurfaceTest`; all unit tests; `ZeroAllocTest`
   and `TxBudgetTest`; `ReplayParityTest` on the golden logs; `CompetitionParityTest`; the sim regression seeds.
5. Re-run the beta tests whose Kinetic feature changed in this commit (section 27.6), with the user present for any
   that move hardware.
6. One commit for the re-pin, in the user's commit style (a CAPS keyword from ADD, REMOVE, TUNE, FIX, or DOCS, then
   a short description, for example `TUNE: re-pin Kinetic library to <commit>`), touching only the copy, the two pin
   files, FieldLab's copy, and any Queen Bee call sites the change forced. Then the step 5 drift check of item 2. No
   commit or push in this design workflow.
7. Rollback: revert that one commit.

### 3.3 Tests that guard the copy (CI, hard)

| Test | Checks |
|---|---|
| `KineticManifestTest` | The `INTEGRATION.md` 2.5 pattern, with Queen Bee's class name: `versionAcknowledged()` (the copy's `VERSION` equals `ACKNOWLEDGED_KINETIC_VERSION`, so a re-pin that changes it forces a look) and `copyMatchesPin()` (SHA-256 over the sorted relative paths and CR-stripped contents of `com/kinetic`, compared with `sha256=` in `kinetic.pin`); fails on any edit, added file, or missing file. The same test runs in FieldLab and checks both `kinetic.pin` files are equal. |
| `KineticApiSurfaceTest` | Holds a compile-time reference to every Kinetic class, method, field, and role constant in section 23 (method references and constant reads), so a re-pin that removes or renames one fails at compile time with the name. Also asserts the role strings Queen Bee depends on (`heldCount`, `launchCount`, `scoreCount`, `fusedPose`, `targetPose`, `poseError`). |
| `ArchitectureTest` (Kinetic rules) | No import of `com.kinetic.core` anywhere except the one desktop-only class `sim/KineticSimHost` (section 20; the `kinetic/gaps` adapters use the public API only); no `Kinetic.number`, `toggle`, `chooser`, `text`, or `button` call outside `opmodes/tuning` and `opmodes/beta`; no `KineticAuto` call of any kind anywhere except `opmodes/beta/QbBeta_55_*` (the KB-55 OpModes for Kinetic's own auto runner, which build no Pedro follower; `load` and `setAlliance` only in the B1 step `QbBeta_55_B1Check`, 0.5); in `ComputeWorker` jobs only `KineticPathfinder`, `KineticTrajectoryGenerator`, and `KineticCollision` calls (Kinetic's G22 statement) and no write to a Kinetic public array. |
| `GapRegistryTest` | Every class headed `KINETIC-GAP Gn` or `KINETIC-GAP Bn` (the B1 picker, 0.5) exists in section 25's registry, every registry row has its class, and every id appears in `kinetic-requests.md`. |

The Kinetic version string cannot tell copies apart (`KineticCore.VERSION` is `"1.8.3"` on v1.8.3, `main`, `item/tpl`,
7128e3c, and de5542d alike, bug B2), so the tree hash and `kinetic.pin`, not the version string, are the pin's identity. That is
Kinetic's own answer to G29.

### 3.4 License and the copy in the repo

`INTEGRATION.md` 2.3 allows the pinned copy to be published with the Queen Bee repo, which is public (section 0).
The pin's branch `lib/qb-prerelease` is public on Kinetic-Dashboard, so the pinned commit (de5542d since 2026-12-14) resolves there. Kinetic's license note goes in `KINETIC-LICENSE.md` at the project
root, outside the mirror. The copy holds no team data. The repo content guard job (ARCHITECTURE section 18) also
checks that nothing under `com/kinetic` differs from `kinetic.pin`. `kinetic.gradle` is kept as pinned, not forked:
the app's install step would overwrite a fork (`INTEGRATION.md` 2.2), and it is never run on this repo anyway.

## 4. Ground rules for every Kinetic call

1. **Thread.** Only the OpMode thread calls Kinetic, with one exception: the `ComputeWorker` calls the planning
   classes (`KineticPathfinder.find`, `KineticTrajectoryGenerator`, `KineticCollision`) for live re-plans (16.6).
   Kinetic's G22 statement (0.5) makes them safe there: static, pure, never publishing, with immutable
   `KineticProject` and `KineticPath` objects shared read-only; Queen Bee never writes their public arrays.
   `KineticAuto`, the controllers, and `KineticAutoPlan` stay on the OpMode thread. The two-thread JUnit test re-checks
   this at every re-pin. `LogWriterThread` never calls Kinetic. Kinetic's own threads (server, Limelight poller) are Kinetic's
   business; Queen Bee only reads their results through the read phase.
2. **Order.** Publishing happens in step 15 of the loop (`Publisher`), mechanism control in step 11, and
   `Kinetic.loop()` exactly once in step 16, last (`UpdateOrderTest`).
3. **Determinism.** Nothing Kinetic returns may change a decision unless it is logged as an input first. In practice
   that means: mechanism controller outputs (pure math on logged inputs and the logged `dt`, recomputed in replay),
   the pose estimator (pure math on logged inputs, recomputed in replay), and tunables (through
   `TuningShadow`, logged). `Kinetic.isCompetitionMode()` is read only by `Publisher` and the INIT warning line.
4. **Allocation.** Match mode: 0 bytes per loop from Queen Bee code; library allowances (Kinetic mechanism control,
   Pedro, the worker pathfinder) ratcheted (`ZeroAllocTest` with competition mode on, `TEST-PLAN.md` 3.6). Practice mode: a budget
   (section 24). Handles (`Kinetic.topic`, `Kinetic.odometry`, `Kinetic.vision`, mechanism controls) are made once.
5. **Never throws.** Kinetic calls never throw (Kinetic's rule); Queen Bee still runs `Publisher` inside its own
   `PhaseGuard` so a publishing failure drops only publishing.
6. **The seam.** `Robot` takes a `KineticPort` (Queen Bee interface; renamed from `KineticHooks` in every file on 2026-12-11
   because that name clashes with `com.kinetic.ftc.KineticHooks`) with three versions: `KineticPortLive` (real calls),
   `KineticPortCounting` (counts calls for `UpdateOrderTest` and the match cost test), and `KineticPortOff` (no calls,
   for Monte Carlo speed). It wraps only the cross-cutting calls:

```java
public interface KineticPort {
    void loop();                                    // Kinetic.loop(), once per loop, last
    boolean competitionMode();                      // Kinetic.isCompetitionMode(), read once at INIT
    void mark(String label);                        // Kinetic.mark, events only
    void status(String level, String text);         // Kinetic.status
    void notify(String level, String title, String body);   // Kinetic.notify on alert edges
    void battery(double volts);                     // Kinetic.battery, on each paced battery read
}
```

Subsystems call their own handles (`KineticMechanismControl`, topic handles) directly; those calls are pure Java and
run unchanged in JUnit, the sim, and replay.

## 5. App start, OpMode setup, and the clock

Kinetic's own `com.kinetic.ftc.KineticHooks` (SDK annotations in the library) starts the server once per app process
and attaches it to each event loop. Queen Bee adds no `@OnCreate` hook of its own and needs no base class: the SDK
hooks `KineticHooks.onCreate`, `onCreateEventLoop`, and `onDestroy` start the server, plain `OpMode` or
`LinearOpMode` calls `Kinetic.loop()`, and `KineticOpMode` does not exist on any branch (`INTEGRATION.md` 1.1,
Startup).

**`kinetic/KineticSetup`** (INTEGRATE):

```java
public final class KineticSetup {
    private static boolean done;
    /** Once per app process, from Robot.create(); idempotent. */
    public static synchronized void once() {
        if (done) return; done = true;
        Kinetic.setFieldFrame("pedro");
        Kinetic.setRobotExtents(QbConfig.Frame.EXTENT_FRONT_IN, QbConfig.Frame.EXTENT_REAR_IN,
                                QbConfig.Frame.EXTENT_LEFT_IN, QbConfig.Frame.EXTENT_RIGHT_IN); // from the tracking point
        Kinetic.tunables(QbTuning.class);                 // saved values apply now, before anything reads them
        Kinetic.addTunableListener(TuningShadow.LISTENER); // only bumps a volatile counter (section 8.3)
        ControlsLabels.registerAll();                     // from Bindings (section 9)
    }
    /** Every OpMode's init(). */
    public static void forOpMode(Robot robot, OpModeKind kind) {
        KineticCommands.setClock(robot.clock()::loopTimeS); // the loop's one clock read, also on the robot
        if (kind == OpModeKind.AUTO) QbCommands.registerAll(robot);  // named commands (section 17.2)
    }
    /** Every OpMode's stop(). */
    public static void afterOpMode() {
        KineticCommands.setClock(null);                   // library OpModes go back to System.nanoTime()
        KineticNamedCommands.clear();
    }
}
```

- `robot.clock()::loopTimeS` returns the time read once at loop step 1 (logged), so every Kinetic timer (commands,
  `waitSeconds`, the 3-argument mechanism update) sees the same time as Queen Bee's logic, and replay reproduces it.
- Extents are inches from the tracking point (Pinpoint center), from the generated config [VERIFY values until CAD
  approval].
- `Kinetic.status("info", "QB <build hash> | Kinetic <pin commit>")` once at INIT so the app shows what runs.

## 6. Topics, groups, roles, and the publish schedule

### 6.1 Rules

- `config/Topics` is the one name table: name, type, role (a `KineticRoles` constant, never a string literal), group,
  units, label, publish rate, and whether it is a display-only topic. `TopicsTest` checks unique names, a role
  constant where one exists, and that every published name is in the table.
- Handles are made once in each subsystem's constructor: `Kinetic.topic(name).units(u).label(l).role(r).group(g)`.
- Display units are Kinetic's: inches, degrees for display numbers, radians for pose headings. Conversion from Queen
  Bee's SI happens only in `Publisher` and `FieldFrames`. Names carry the display unit (`RangeIn`, `HoodDeg`).
- Topic names are identifiers (the user's FRC rule): a rename breaks a saved layout and needs a note in the change log.

### 6.2 The topic plan

| Group | Topics (role) | Rate in practice | In a match |
|---|---|---|---|
| Field poses | `Field/Robot` via `Kinetic.odometry("Robot")`: the fused best estimate with velocity and `tagsInView` = tags in the last accepted fix if under 0.5 s old, else 0; `Field/Odometry` via `Kinetic.odometry("Odometry")`: raw Pinpoint; `Field/Pedro`, `Field/Path`, and the follower target from `KineticAdapters.pedro(follower, "Pedro", "Path")`; `Field/Fused` from the estimator's own `send()` (`Field/<estimator>`, `INTEGRATION.md` 4.1 Fusion; the estimator's name differs from every camera name, as that section requires) | Robot every loop; Odometry in slices 0 and 4 (every 4th loop); Pedro, Fused 10 Hz | Off |
| Robot | `Robot/Status` (status, via `KineticPort.status`), `Robot/Battery` (via `Kinetic.battery`), `Robot/LoopMs`, `LoopMsP95`, `LoopMsMax`, `LoopHz` (from `Kinetic.loop()`) | Per Kinetic | Off |
| Loop (G19 adapter) | `Loop/SectionP95Ms/<Read, Fusion, Intent, Shot, Super, Drive, Mech, Write, Publish>`, `Loop/LoopMsP99` (1 ms-bin histogram), `Loop/SoftOverruns` (dt over the target), `Loop/HardOverruns` (dt over twice it), `Loop/WorstSection` (of the last hard overrun), `Loop/GcCount` and `Loop/GcMs` (from `art.gc.*` runtime stats; Android has no GC MXBean), `Loop/TxLast`, `Loop/TxP95` (SIMULATORS 11.4 item 6) | 1 Hz (TxLast every loop) | Off |
| Health | `Health/Level` (statusLevel), `Health/Findings` (String[], on change), `Health/Disabled` (the true `DISABLE_` flags, String[]) | On change | Off |
| Fusion | `Fusion/Decision` (visionDecision), `Fusion/Reject/<Reason>` counts, `Fusion/FixAgeMs` (visionCaptureAge), `Fusion/Offset{X,Y}In`, `Fusion/OffsetHDeg`, `Fusion/SigmaIn`, `Fusion/ShadowDiffIn` | Decision every loop; counts 1 Hz | Off |
| Walls | `Walls/<Front, Left, Right, Rear>/RangeMm`, `/Accepted`, `/Reason`, `/ResidualMm`; rays (G10 adapter) | Slice; rays 5 Hz | Off |
| Limelight | `Kinetic.vision("Limelight")` (section 14) | Each new frame, at most 20 Hz | Off |
| Turret, Shooter, Lift, Intake, Indexer | Published by each `KineticMechanismControl` on `update` (`Setpoint`, `Goal`, `Measured`, `Output`, `AtTarget`, `Error`, `Velocity`, `AppliedVolts`) | Every loop | Off (math still runs) |
| Hood, Shovel, Visor, Gate | `<Group>/Measured` (measured), `/Setpoint` (setpoint), `/AtTarget` (atTarget) in degrees; `Gate/PhaseDeg`, `Gate/State` | Every loop | Off |
| IO (raw inputs) | `Kinetic.inputs("IO/<Group>", inputs)` (section 7) | Rotating slice | Off (does nothing) |
| Super | `Super/Goal`, `Super/Index`, `Super/Aim`, `Super/Fire`, `Super/Shovel`, `Super/Lift` (enum names), `Super/Refusal` (last interlock refusal text) | Every loop | Off |
| Shot | `Shot/Permit` (first failing `FireReason` or `OK`), `Shot/Confidence`, `Shot/Reasons` (String[], on change), `Shot/Piece`, `Shot/RangeIn`, `Shot/ExitSpeedIps`, `Shot/HoodDeg`, `Shot/TurretLeadDeg`, `Shot/TimeOfFlightS`, `Shot/ApexIn`, `Shot/EntryAngleDeg`, `Shot/PredictedMissIn`, `Shot/SolveMs`, `Shot/ExitPoint` (double[3], in), `Shot/Arc3d` (double[180]: 60 points x, y, z in inches) | Permit every loop; numbers in slice; Arc3d 5 Hz and at each release | Off |
| Game | `Game/HeldPollen` (heldCount, meta element `pollen`), `Game/HeldNectar` (heldCount, `nectar`), `Game/LaunchesPollen` and `Game/LaunchesNectar` (launchCount, meta element `pollen` or `nectar`), `Game/Score/<Leave, Park, HiveTip, Flower>` (scoreCount, meta achievement and alliance) only when the robot knows it | On change | Off |
| Auto | `Auto/Mode`, `Auto/Task`, `Auto/TaskPoints`, `Auto/Candidates`, `Auto/CandidateScores` (G12 adapter), the route via `Kinetic.route("Auto")` and `Kinetic.routeStep("Auto", i)`, `Kinetic.targetPose` | On change; target every loop while driving | Off |
| TeleOp | `TeleOp/Mode`, `TeleOp/HoldFire`, `TeleOp/Assist` | On change | Off |
| Beta | `Beta/<TestId>/*` (section 27) | Per test | Never runs |

"Off" means Kinetic returns after one check in competition mode; Queen Bee also skips building the values (the
`Publisher` checks `KineticPort.competitionMode()` once per loop), so the match path does no publishing work at all.

### 6.3 The slice schedule (practice)

Every loop: `Field/Robot`, mechanism controls (inside their own `update`), `Shot/Permit`, `Super/*`, `Fusion/Decision`,
`Loop/TxLast`. Then one slice by `loopIndex mod 8`:

| Slice | Contents |
|---|---|
| 0 | `IO/Drive`, `IO/Odometry`, `Field/Odometry` |
| 1 | `IO/Turret`, `IO/Shooter` |
| 2 | `IO/Lift`, `IO/Indexer` |
| 3 | `IO/Intake`, `IO/Shovel`, `IO/Led` |
| 4 | `IO/Walls`, `Walls/*` numbers, `Field/Odometry` |
| 5 | `IO/Hub`, `IO/Imu`, `IO/Limelight`, `IO/Webcam` |
| 6 | `Shot/*` numbers, `Game/*` |
| 7 | `Health/*` (on change), `Auto/*` or `TeleOp/*` (on change), `Fusion/Reject/*` |

Timed items use the loop clock (deterministic, though publishing never feeds logic): 10 Hz Pedro adapter and
`Field/Fused`; 5 Hz `Shot/Arc3d`, `Shot/Track`, the landing circle, wall rays; 1 Hz loop statistics and counts. At about
45 Hz, each slice refreshes about every 0.18 s [est], fast enough for graphs of raw inputs; the mechanism graphs that
tuning needs come from the controllers every loop.

## 7. Inputs (`Kinetic.inputs`, `@KineticInput`)

Tag: INTEGRATE (pinned). Status: DONE, unreleased (`item/tpl` e604bf5), ships 1.10.0, stability **Moving**
(`ROADMAP.md` 3, Basics); not documented yet, and the shape may still change before 1.10.0 (`INTEGRATION.md` 1.2 and
1.5). Kinetic wants shape problems reported before 1.10.0 freezes it (`INTEGRATION.md` 4.2 item 1), so every
`XxxInputs` class goes through one Queen Bee helper (`Publisher.inputs`) and a shape change touches one place. Beta
test KB-45 (old QB-BT-01).

- Every `XxxInputs` class has public non-static fields of supported types (double, float, long, int, boolean, String,
  enum, primitive arrays, one nested level). Queen Bee uses `@KineticInput(role, units)` on fields a Kinetic widget
  should find (battery volts, heading, wheel velocities) and `units` on every number. Static and unsupported fields are
  skipped (one Kinetic log line per class), so `InputsPublishTest` checks every Inputs class has no skipped field.
- Group names are `IO/<Group>` so raw inputs never collide with the controller topics of the same mechanism.
- The input log never uses this path: each Inputs class has explicit `write` and `read` for the WPILOG ring
  (ARCHITECTURE 6.1). `Kinetic.inputs` is display only.
- Cost (read in code): reflection once per class, handles once per class and group, then only changed values are put,
  nothing allocated when nothing changed, nothing at all in competition mode. Queen Bee still measures it: desktop
  `InputsPublishCostTest` (16 groups, about 8 fields each, 10,000 calls, changed and unchanged) and on-hub beta test
  QB-BT-01. Budget: 0.25 ms p95 per slice on the hub [est].

## 8. Tunables, gains, and saved values

### 8.1 `QbTuning`

Tag: INTEGRATE (v1.8.3). One class of `public static` non-final fields, one per line, plain literal on the right,
grouped by job in nested classes (`Shooting`, `Seeing the field`, `Driving`, `Collecting`, `Flower`, `Turret`,
`Lift`, `Safety`, `Pit switch-offs`):

```java
@KineticTunable(label = "Moving-shot speed cap", units = "m/s", min = 0.0, max = 1.5, step = 0.05,
                description = "Raise in 0.25 steps only after the logged hit rate holds; lower if moving shots miss long",
                whileRunning = true)
public static double MOVING_SHOT_MAX_SPEED_MPS = 0.5;   // TUNE
```

- `whileRunning = false` for geometry, limits, directions, ratios, soft limits, acceleration caps, `DISABLE_` flags,
  and anything that changes what is safe. Kinetic refuses those edits while an OpMode is RUNNING (read in code).
- Generated CAD values live in `generated/QbConfig` as `static final` (never tunable).
- Ranges never exceed the user's ceilings (for example the acceleration caps 0.328 g lift down and 0.284 g lift up are
  the `max` of their fields).
- `TunablesTest`: every range contains its default; every field has a label, units, and a description that says which
  way to move it (the user's FRC rule); no `final` tunable; every `whileRunning = false` field is on the safety list.

### 8.2 Gains

Each mechanism holds one `KineticGains` object built once and passed with `useGains(g)`. When `TuningShadow` reports a
gain change at the read phase, Queen Bee calls `g.set(kP, kI, kD, kS, kV, kA, kG)` once; it does not call `set` every
loop. `Kinetic.gains(name, defaults)` and `Kinetic.pidf` are not used in match OpModes (laptop-only values).

### 8.3 Tuning changes as logged inputs (`TuningShadow`)

- Kinetic writes a tunable field from its server thread at any moment, so a value could change in the middle of a
  loop. Rule: **logic never reads `QbTuning` fields directly.** `TuningShadow` copies every field into primitive
  arrays at the read phase (step 3), and logic reads the copy. An `ArchitectureTest` rule enforces it (only
  `TuningShadow`, `KineticSetup`, and the generated booklet may touch `QbTuning`).
- `Kinetic.addTunableListener(TuningShadow.LISTENER)` (exists at `448b08c`) only increments a volatile change counter.
  It runs on a Kinetic server thread, never on the OpMode thread, and is not called when saved values are applied at
  registration (Kinetic's answer to B6), so the first read phase copies whatever registration applied, and the
  override count compares the copy with the compiled defaults (8.4).
  The read phase diffs the fields when the counter moved (and every 25th loop as a backstop), logs each change as
  `(loop index, field id, old, new)`, and applies it to the copy. Replay applies the logged change at the same loop.
- This is INTEGRATE plus a small BUILD. The remaining wish (apply changes at a loop boundary on the OpMode thread, with
  a sequence number) is request G23 (Kinetic: PROPOSE, 2.x; the counter plus per-loop copy is the right adapter).

### 8.4 Saved values in matches

Saved tunables stay active in competition mode (Kinetic risk R3). Rules:
- Robot Check step "Tuning snapshot": select the Driver Station OpMode **Kinetic Competition Mode**, read its
  snapshot during INIT, and press STOP **without START** (START switches the flag file, `writeCompetitionFlag(!fileOn)`
  in the pinned `KineticCompetitionMode`, and restarts the Kinetic server: an R704 risk at an event). Confirm the
  snapshot lists no value, or that each listed value is written to code (the user's FRC rule: what runs in a match is
  in git). START is pressed only in the event checklist step whose job is to set the flag (19 item 6).
- `Health` shows `Tuning overrides: n` at INIT when Kinetic can tell; today the count is internal
  (`core.tunables().overrideCount()`), so Queen Bee computes it from `TuningShadow` (fields that differ from the
  compiled defaults, which `TuningShadow` records at class load). This is BUILD, not WAIT: Kinetic's answer to G25
  says the 1.10.0 settings snapshot is a Device Tester snapshot and does not cover it; the public
  `Kinetic.tuningOverrideCount()` and `tuningSnapshot()` are PROPOSE for 1.10.0. The Kinetic Competition Mode
  OpMode already shows the count and list at INIT, which is the Robot Check step above.
- Saved values made against older geometry are a risk (request G24, config hash). Until then, every `QbTuning` value
  that depends on geometry carries the `QbConfig` hash it was tuned against in its description, and Robot Check lists
  any override of such a field in red.
- `Kinetic.liveTuning(false)` is called in match OpModes when `MATCH_LOCK` is on (belt and braces; competition mode
  already stops the server).

## 9. Controls labels

Tag: INTEGRATE (v1.8.3). `config/Bindings` is the one controls table. `ControlsLabels.registerAll()` turns it into
`Kinetic.controls(...)` maps, one per mode: `QB TeleOp AUTO_SCORE`, `QB TeleOp AIM_ASSIST`, `QB TeleOp MANUAL`,
`QB INIT picker`, `QB Robot Check`. Kinetic's answer to G41 (`REQUESTS.md`): the Controllers page shows only the
first map that matches the running OpMode, so the three TeleOp maps cannot be shown side by side; `ControlsLabels`
re-publishes the one TeleOp map with the active mode's labels when the mode changes (practice only), and the booklet
prints every mode (0.1; tabs and `Kinetic.controlsActive` are PROPOSE for 1.10.0).

```java
Kinetic.controls("QB TeleOp AUTO_SCORE")
    .driver("right_trigger", "Drive to the best shooting lane").hold()
    .driver("right_bumper", "Collect").hold()
    .driver("left_trigger", "FLOWER pull").hold()
    .driver("dpad_down", "Park").hold();
```

Control names are the SDK gamepad field names (`a`, `dpad_down`, `left_bumper`, `right_trigger`, `left_stick`, ...);
PlayStation and Xbox names and short names (`lb`, `rt`, `down`) map to them, combos are written `lb+a`, and an
unknown name is kept as written (read in the pinned `KineticControls.java`, 7128e3c, class Javadoc and the name table).
`BindingsTest` therefore requires SDK field names only, so the printed sheet and the code use one spelling.

- Holds, not toggles (the user's rule); `press()` only for INIT-only choices, marked `initOnly()`.
- Limits (read in code): 64 labels per map, 32 maps. `BindingsTest` checks counts, no duplicate control per mode, and
  that every Bindings row has a label.
- The printed sheet from the Controllers page is a second copy; the drive team booklet's controls page comes from the
  same table (BUILD).

## 10. Game counts and Practice Match

Tag: INTEGRATE (v1.8.3 roles and the BIOBUZZ pack; Practice Match clock). Additions are WAIT 1.10.0: the AUTO
estimate, Rules lint, Game value card, and expansion limit check are DONE, unreleased on `item/practice2` (Moving;
the expansion-box math is already in v1.8.3 with no UI), and sim match scoring and mechanism goals in autos are
PLANNED for 1.10.0 (W19) (`ROADMAP.md` 3, Paths). Beta tests KB-54 and KB-60 need a `train-practice2` dev build.
`meta.element` and `meta.achievement` must be season-pack ids (`INTEGRATION.md` 4.1, Game counts), and
`launchCount` and `scoreCount` never go down during an OpMode (same section).

| Role | Topic | Source in Queen Bee | Meta |
|---|---|---|---|
| `heldCount` | `Game/HeldPollen`, `Game/HeldNectar` | `BallQueue` (S2 counts, S1 types) | `element` `pollen` or `nectar` |
| `launchCount` | `Game/LaunchesPollen`, `Game/LaunchesNectar` | `FireMachine` (S2 edge plus wheel dip, with the piece from `BallQueue`) | `element` `pollen` or `nectar`: the pinned `KineticRoles` `LAUNCH_COUNT` supports `meta.element`, so per-piece launch counts need no adapter; request G6 keeps only the app parts |
| `scoreCount` | `Game/Score/Leave`, `/Park`, `/HiveTip`, `/Flower` | `RuleGuards` (LEAVE, park from the pose), `HiveModel` (tip seen by the camera), `ShovelMachine` (FLOWER emptied) | `achievement` `leave`, `park`, `hiveTip`, `flower`; `alliance` |

- The Practice Match page reads these as chips to confirm. Queen Bee never counts a score it cannot sense (no CELL
  scoring count: the robot cannot see a ball enter a cell reliably).
- The envelope data (`robot.envelope`) is written by `emit.py` now (INTEGRATE, pinned `protocol.ts`); the app's R105
  check waits for 1.10.0 (KB-54); Queen Bee's R105 interlock in code is BUILD (safety) and does not
  wait.

## 11. Mechanisms

### 11.1 Controller setup

Tag: INTEGRATE (`main`, pinned). Each controller is made once in its subsystem and updated in loop step 11 with the
explicit `dt` form, inputs from this loop's logged readings, and the filtered battery voltage:

```java
double power = turretCtl.update(in.rawCounts - zero.offsetCounts(), in.rawCountsPerS, hub.batteryV, loop.dtS);
```

- **`dt` is the measured loop `dt`, never a capped one** (research takeaway, CHAMPIONSHIP-CODE 9.3 A1). Read in the
  pinned source: the controller caps its own integrator and profile step at 0.1 s (`KineticProfile.MAX_DT`) and
  divides its position-derived velocity by the raw `dt`. If Queen Bee passed its own `DtGuard` cap (0.05 s) after a
  long gap, the controller's velocity estimate would come out too large. So `DtGuard` applies to Queen Bee's own
  limiters and integrators, and Kinetic's controllers get `loop.dtS` as measured. A configurable cap and a long-gap
  event are request G33.
- **Allocation.** `KineticMechanismControl.update` allocates about 200 B per call (measured by Kinetic's template
  lane; the Javadoc's "no allocation" covers only the control math, `INTEGRATION.md` 1.3). Five controllers make about
  1 KB per loop. It is a library allowance in `ZeroAllocTest` (24), and QB-BT-22 measures it on the hub in practice
  and in competition mode (`INTEGRATION.md` 4.2 item 4).

All numbers [VERIFY] until CAD approval; gains start at zero and are [TUNE].

| Mechanism | Type, group | Units, ticks per unit | Limits and profile | Gains and extras | Output goes to |
|---|---|---|---|---|---|
| Turret | `TURRET`, `Turret` | `deg`, 62.58 (8192 counts x 2.75 / 360) | `softLimits(-190, 190)` (not `continuous`); `profile(240, 1200)` deg/s and deg/s^2 [est]; `tolerance(0.5)`; `maxPower(1.0)` | Gravity NONE; field-lock feedforward added by Queen Bee (11.2) | Both CR servos (or one Y signal), through `CachedCrServo` |
| Flywheel | `FLYWHEEL`, `Shooter` (so the Flywheel tuner, Shot table, and Shot session find it) | `rev`, 28 times motor revolutions per wheel revolution (28 at 1:1, 42 if the CAD's 16T:24T belt is right) [VERIFY ratio] | `velocityRamp(...)` [TUNE]; `atSpeedBand(0.03, 0.05, 1.0)` [est] | kS, kV, kA; volts loop (decision D2: keep Kinetic's loop unless the bench A/B shows a clear win) | Flywheel motor, `RUN_WITHOUT_ENCODER` |
| Lift | `LIFT`, `Lift` | `in`, 122.17 (4.81 counts per mm x 25.4) [VERIFY] | `softLimits(0.08, 5.83)` (2 to 148 mm; the 0 to 146 mm conflict is open); `profile(10, 40)` in/s and in/s^2 [est]; `tolerance(0.05)` | Gravity STATIC (`KineticGains.Gravity.STATIC`) | Lift motor |
| Intake | `ROLLER`, `Intake` | `ticks` | `power(p)` mode | Velocity published for jam detection (encoder velocity, checked against the hub's over-current bit from the bulk data, decision J1, `ARCHITECTURE.md` 7.2; never a current read) | Intake motor |
| Indexer | `ROLLER`, `Indexer` | `ticks` | `power(p)` mode | Same | Indexer motor |

Servos with feedback (hood, shovel, visor) are not `KineticMechanismControl` types: Queen Bee publishes
`<Group>/Measured`, `/Setpoint`, `/AtTarget` with roles, and the Mechanisms page's servo type (`INTEGRATION.md` 5:
"wizard servo type"; KB-24 checks its range finder) is used to find their positions in practice (values written into
`QbTuning` by hand or by Write to code). The gate crank is a
continuous servo with no feedback (BUILD, `GateCrank`).

Mechanism control runs in competition mode (only publishing stops; read in code), so match behavior equals practice
behavior.

### 11.2 Turret tracking a moving target

Kinetic's TURRET control holds a position; Queen Bee's turret must track a field-locked target while the chassis turns.
Queen Bee adds a feedforward after `update`:

```
ffMax   = min(maxPower, kV_turret * TURRET_TOP_DEGPS * (SOTM_MAX_TURRET_RATE_FRAC + 0.1) / batteryV)
ffPower = clamp( (kV_turret * (-yawRateDegPerS + aimRateDegPerS)) / batteryV , -ffMax, ffMax )   // kV in V per deg/s
power   = clamp(ctlPower + ffPower, -maxPower, maxPower)
taper   : |power| limited so that speed <= min( sqrt(2 * brakeDegPerS2 * distanceToSoftLimitDeg),
                                               (distanceToHardStopDeg - 2) / T_WORST ),
          and 90 deg/s inside 30 deg of a soft limit (concept H). T_WORST is the worst loop time while the CR servos
          hold their last command: 40 ms, or 40 ms + EH_PROBE_MAX_MS while EH_LOST (ARCHITECTURE 7.2). With the soft
          limit at 190 deg and the hard stop at 200 deg: at most 200 deg/s at the soft limit, about 120 deg/s while
          EH_LOST [est].
wrap    : the turret is NOT continuous(): softLimits(-190, 190), and every setpoint is unwrapped by TurretWrap into
          -190 to +190 before update(), so a target across +/-180 deg never commands the short way through the
          hard-stop side or the cable wrap (TurretWrapTest)
```

`aimRateDegPerS` comes from `ShotSolution` (turret rate). The old fixed clamp of +/-0.3 allowed only about 80 deg/s [est] [est]
of feedforward, while the moving-shot ladder (`SHOT-PHYSICS.md` 10.3) goes to 180 deg/s of robot yaw and a needed
turret rate of 0.8 x about 300 deg/s. So the clamp follows the ladder's own limit, `SOTM_MAX_TURRET_RATE_FRAC` plus a
0.1 margin of the turret's top speed (`TURRET_TOP_DEGPS`, about 300 [est, MEASURE]). `TurretTrackingSimTest` runs the
sim turret at each ladder level (L0 to the ceiling) and passes only if the tracking error stays within 1.0 deg. The
feedforward is published as `Turret/FieldLockFF`. Because Kinetic's `AppliedVolts` then no longer equals the sent
output, request G30 asks for a goal-velocity input on position controllers (BUILD here; no release planned). The
turret's page tests run with tracking off.

### 11.3 Mechanism drawings

Tag: INTEGRATE. Two `KineticMechanismView` drawings made once: `Kinetic.mechanismView("QB Side", 18, 18)` (lift
carriage, hood ligament, shovel pose, visor) and `Kinetic.mechanismView("QB Top", 18, 18)` (turret angle and the
current aim line). Width and height are the canvas size in inches unless `KineticMechanismView.units(...)` says
otherwise, with the origin at the bottom left (pinned `Kinetic.mechanismView` Javadoc, 7128e3c), so 18 by 18 is the
robot's 18 in box. Updated in the slice schedule; static parts sent once.

### 11.4 The Mechanisms page and the Mechanism Tuning OpMode

| Mechanism | Page and OpMode | Tag | Notes |
|---|---|---|---|
| Flywheel | Goals: kS, kV, kA from a measured run; spin-up, spin-down, and burst dip and recovery; a suggested at-speed band; model check on recordings | INTEGRATE | Beta KB-26 and KB-53 (old QB-BT-09). Queen Bee builds no flywheel auto-tune OpMode of its own (CHAMPIONSHIP-CODE 9.7 O2 suggested one): `ROADMAP.md` 4 item 6 says INTEGRATE Kinetic's flywheel tools, and O2's statistical settle test went to Kinetic inside request G32 |
| Lift | Goals: calibrated travel, kS, kG, kV, kA fits (Kinetic's "measure automatically" runs three runs as one bounded sequence in the one-person design, SOLO-TESTING-SPEC 2.2), soft limits 3% inside the stops | INTEGRATE | Beta KB-50 and KB-24 (old QB-BT-10); hard stops only, no switches (the user's rule), so no limit-switch blocks |
| Intake, indexer | Roller type | INTEGRATE | |
| Hood, shovel, visor | Goal: stored positions from a servo range check | INTEGRATE | Beta KB-24 and KB-50 (old QB-BT-11) |
| Turret control | TURRET control, not `continuous()`, `softLimits(-190, 190)`, setpoints unwrapped by `TurretWrap` | INTEGRATE | Queen Bee splits the output to the two CR servos |
| Turret page tuning | Not possible: the page expects the encoder on the mechanism's own motor and has no CR-servo position type | BUILD (request G7) | `opmodes/tuning/QbTurretTuning` (section 25); KB-50 covers the library turret |
| Indexer as one unit (sensors, staged pieces, feed) | None | BUILD (request G8, low priority) | ROLLER plus servo positions |

Kinetic is redesigning every test and tuning page for one person (`SOLO-TESTING-SPEC.md`), so Queen Bee's procedures
name the goal and the KB id, not today's page steps. The library APIs (`mechanismControl`, `KineticAdapters.pedro`)
do not change. Phase A (app only; planned, not built yet: the spec's status is "design spec, nothing is built")
will start each powered test with one click and a countdown, and stop it on any key, any click, gamepad X (or LB plus
RB again), window blur, leaving the page, or Driver Station STOP (SOLO-TESTING-SPEC 2.4); a Burst fed by hand is a "walk-up" start that needs a stop the person can reach (the gamepad remote or the
Driver Hub in hand, 2.2).

- Save uses **values only** (Queen Bee keeps its IO pattern and never adds a generated `<Name>Mechanism.java`). The
  page has this path: its Save step says "For `@KineticTunable` fields, use **Copy the values**", and the "Values only,
  in your library's form" card is for SolversLib and FTCLib forms, which Queen Bee does not use (Kinetic
  `docs/mechanisms.md`, Save, on local `main` 4049688). So gains go into `QbTuning` by **Copy the values** or the
  Tunables page's Write to code, never by the first save, which writes a new `<Name>Mechanism.java`. The page is being
  redesigned for one person, so KB-50 re-checks the path on the app build it runs.
- Kinetic's library OpModes that move hardware (**Kinetic Mechanism Tuning**, **Kinetic Drive Tuning**, **Kinetic
  Device Tester**) are not wrapped by Queen Bee's `BetaGuard`. They run only by the procedure in section 27.3 (robot on
  blocks unless the floor is needed, the user present, the Kinetic session told first, the `LIBRARY-OPMODE-SAFETY`
  checklist read; no 0.6 clamp). Request G26 is WAIT: Kinetic's one-person testing Phase C puts the guards inside
  those OpModes (stall and frozen-localizer stops, B and BACK stops, A to confirm, Driver Hub prompts;
  SOLO-TESTING-SPEC 5), and Queen Bee does not build its own copy of them inside Kinetic's OpModes.

## 12. Drive

| Piece | Tag | How |
|---|---|---|
| Pedro follower as the single drive owner | BUILD (the user's decision: Pedro follows) | `PedroBridge`; shims in `io/hardware` (ARCHITECTURE 6.4) |
| Drive Tuning page with a Pedro 3 follower ("your own follower") | INTEGRATE now: the Pedro 3 profile with the AutoTune bridge is SHIPPED v1.8.x, Stable (`ROADMAP.md` 3, Drive). The 1.10.0 drive additions (Road Runner 0.5 profile, the OctoQuad step, the hidden NextFTC profile, the template profile in W21) do not apply to a Pedro 3 robot on a Pinpoint (`ROADMAP.md` 3; `BETA-TESTS.md` 4). The noise view is a Mechanisms Tune step, not a drive step (`ROADMAP.md` 3, Mechanisms) | Library OpMode **Kinetic Drive Tuning**; CAD seeds the pod offsets and the tuner wins; results written into Queen Bee's Pedro constants class. How it finds them (K6, answered in `REQUESTS.md`): the app reads the Gradle files and TeamCode sources and finds config values by builder type (for example `FollowerConstants`), and the robot side builds the follower from a factory string the page suggests (`package.Class#createFollower`), which the team can change; `tuning/FollowerBridge.java` stays internal (`INTEGRATION.md` 3(d)), and the first KB-30 run records the string used. **One-person safety gap on this robot:** Kinetic's Phase A frozen-pose watchdog reads the drive wheel encoders, and Queen Bee's drive motors have none wired (the Through Bore uses `frontLeft`'s port), so a Pedro follower run has no frozen-position check until Phase C's robot-side frozen-localizer stop; it is bounded only by the run's cap and the stop inputs (SOLO-TESTING-SPEC 11 D1). The user keeps the Driver Hub STOP in hand on every floor run (27.5). **Suggested heading gain:** the installed v1.8.3 app's Pedro heading constant is 18.25 while Pedro's current quickstart tuner uses 12, so its suggested heading kP is about 2.31 times too high. Kinetic FIXED it on `main` 71740f7 (alpha 12; ships with 1.9.0), but no train build and not the installed app has it yet (`REQUESTS.md` G36, K2). Until the app in use is built from 71740f7 or later, Queen Bee compares that one value with Pedro's own tuner before writing it, and records both in QB-BT-14 |
| `KineticAdapters.pedro(follower, "Pedro", "Path")` | INTEGRATE | 10 Hz by the loop clock, practice only (it allocates a few boxed numbers per call, Kinetic risk R4). The pose name `Pedro` keeps `Field/Robot` for the fused pose. |
| `Kinetic.drive("Drive")` wheel powers and chassis command | INTEGRATE | Slice 0: four wheel powers (role `wheelPower`), the chassis command (`chassisCommand`), `Drive/AccelCapG`, `Drive/Owner`, and `Drive/LimitReason` (the `SpeedBudget` requester that limits the stick now, on change; `ARCHITECTURE.md` 12, CHAMPIONSHIP-CODE 9.4 D1) |
| `KineticAuto` runner, `KineticHolonomicController` | Not used in match or TeleOp code | Pedro follows (risk R1); `ArchitectureTest` forbids every `KineticAuto` call everywhere except the KB-55 beta OpModes `opmodes/beta/QbBeta_55_*` (27.5), where Kinetic's runner drives a `KineticDrivetrains.mecanum` drivetrain and no Pedro follower is built |
| TeleOp acceleration caps 0.328 g (lift down) and 0.284 g (lift up) | BUILD | `AccelCaps`, keyed to the measured lift height |

## 13. Odometry and the pose estimator

### 13.1 Who owns the pose

Changed 2026-12-11 (the fix pass): **`KineticPoseEstimator` is the fusion (INTEGRATE)**, as the final `ROADMAP.md`
item 11 says ("INTEGRATE odometry plus vision ... BUILD the distance-sensor part"). Queen Bee builds what the
estimator does not plan: the camera pose on the turret and lift and the tag solve against the per-tilt HIVE tag map
(G5), and the wall and contact correction layer (G10). The full design is `LOCALIZATION.md` 2, 7, and 12; the
earlier `QbFusion` authority with the estimator in SHADOW beside it is withdrawn.

### 13.2 `KineticPoseEstimator` as the fusion

Tag: INTEGRATE (pinned 7128e3c; DONE on `origin/main`, ships 1.9.0, Stable: pushed and documented, `ROADMAP.md` 3,
Drive and localization).

```java
KineticPoseEstimator est = new KineticPoseEstimator("Fused")
    .mode(QbTuning.Loc.EST_MODE)                            // SHADOW first, APPLY after the gate in 13.3
    .frame("ftc").visionFrame("ftc")
    .bufferSeconds(1.5)
    .maxAgeMs(100).maxJumpIn(12, 3)                         // 0.30 m jump, 3 recovery frames [TUNE]
    .maxSpinDegPerSec(90).maxSpeedInPerSec(47)              // match Queen Bee's source gates [est]
    .allowedTags(TagMap.HIVE_TAG_IDS)                       // ids 30 to 45 (Competition Manual TU13 9.9)
    .fieldBounds(S / 2, S / 2, 2.0)                         // half width, half length, margin (in); S = FieldFrames.SIZE_IN
    .maxRangeIn(QbTuning.Loc.MAX_TAG_RANGE_M / 0.0254)      // the same range limit as Queen Bee's source gate
    .odometryStdDevs(EST_ODO_STD_IN, EST_ODO_STD_IN, EST_ODO_STD_RAD)   // from the process noise at 1 m [TUNE]
    .tunable(false);
```

Every builder method above exists with these argument lists in the pinned source (read 2026-12-12), including
`fieldBounds(halfWidthIn, halfLengthIn, marginIn)`. The half size is S/2 from `field.size`: the manual's nominal 144 in
(Competition Manual TU13 9.2) until the team measures its field ([MEASURE], `docs/FIELD-MEASURE.md`), never the
`ftc` frame's literal +/-72. The estimator has no statistical (Mahalanobis) gate among its 14 reject reasons, so
Queen Bee's source gates do that before `addVision` (request G34).

Each loop (step 5, `LOCALIZATION.md` 4):
1. `est.addOdometry(xIn, yIn, hRad, inputs.odometry.sampleNs)` with the odometry through Queen Bee's offset `T`
   (walls and contacts already applied).
2. At most one Limelight frame that passed Queen Bee's source gates: `est.visionTags(ids, n)` then
   `est.addVision(xIn, yIn, hRad, frame.captureNs, n, avgRangeIn, ta, sxIn, syIn, shRad)` with **Queen Bee's
   turret-corrected robot pose** and std devs from its solve (heading std 10 rad in XY mode). The decision code is
   logged beside Queen Bee's reason.
3. APPLY only: the correction is folded into `T` (`est.correctionX/Y/Heading()` when `correctedThisLoop()`).
4. The best pose is `est.x(), est.y(), est.heading()`.
5. `est.send()` in step 15, practice only (competition mode publishes nothing).

The estimator reads no clock and allocates nothing per loop (read in code), so it runs the same in replay and in the
sim. Budget: about 0.03 ms p95 on the hub [est], inside the 0.3 ms localization line.

### 13.3 SHADOW to APPLY (the gate)

The robot ships in SHADOW (the best pose is the same in both modes). APPLY only after all of these pass
(`LOCALIZATION.md` 12.3): `ModeCompare` on 20 sim seeds and every golden log (SHADOW and APPLY within 1 mm and 0.05
deg); `LocSimTest` bands in APPLY; `ReplayParityTest` in APPLY; and beta test LOC-B1 in APPLY on a field at 0.5 m/s,
user present. This gives Kinetic its requested SHADOW-then-APPLY test on the beta robot.

### 13.4 Display

`Kinetic.odometry("Robot").pose(x, y, h).velocity(vx, vy, w).tagsInView(n).send()` every loop with the fused best
estimate; `Kinetic.odometry("Odometry")` for raw Pinpoint; Pedro's view from the adapter; the estimator's `Fused` group
from its `send()`. Three traces show disagreement at a glance. The `KineticOdometry` handle allocates
only when the pose changed (read in code); practice only.

## 14. Vision

| Piece | Tag | How |
|---|---|---|
| `Kinetic.vision("Limelight")` filled by hand | INTEGRATE | Per new frame, at most 20 Hz: `valid`, `target(tx, ty, ta)`, `tags(ids, n)`, `tag(id, rangeIn, bearingDeg, yawDeg)` for each tag, `latencyMs`, `fps`, `status`, `robotPose(x, y, h, n)` = Queen Bee's turret-corrected pose, `stdDevs`, `captureAgeMs`, `pipeline`, then `send()` |
| `KineticAdapters.limelight(ll, name, megaTag2)` | Not used for the robot pose (its fixed camera pose is wrong whenever the turret turns) | Used only in beta test QB-BT-16 as a comparison trace named `LimelightRaw` |
| Moving camera (robot-to-camera pose per frame) | BUILD (request G5; the camera-pose helper is held) | Adapter: none beyond the hand-filled vision topic; `TagUpdate` does the geometry (BUILD) |
| Limelight video in the app | INTEGRATE (v1.8.3), practice only | Never in a match (R704: no continuous video) |
| Color tuner | WAIT 1.9.0 (not in v1.8.3; `ROADMAP.md` 3 lists it as done, unreleased, ships 1.9.0; a `train-tpl` dev build until then), practice only | It picks a robot camera's stream, so until Kinetic ships a webcam stream it works only on a camera that has one, such as the Limelight; the front webcam's ball-color thresholds stay in `QbTuning`, set by hand (registry row 27a) |
| Webcam stream in the app | Not available: the webcam stream bridge is held (`INTEGRATION.md` 3(f), "Not in this version: a webcam image through the robot"; `BETA-TESTS.md` 4), and `Kinetic.camera(name, upstreamMjpegUrl)` needs an upstream MJPEG URL, which a USB webcam does not have | None; no `WEBCAM_STREAM` flag is built (registry row 27b) |

## 15. Field drawing

Tag: INTEGRATE (v1.8.3), practice only, all through `telemetry/FieldDraw`:

| Drawing | Call | When |
|---|---|---|
| Keep-outs | Drawn by the app from `kinetic.project.json` | Never sent by the robot |
| HIVE aim point and our up CELL | `Kinetic.field("Shot/Aim").circle(x, y, r).send()` | On change |
| Shot ground track | `Kinetic.path("Shot/Track", xy)` with a reused 40-point array | 5 Hz |
| Landing point and miss ring | `Kinetic.field("Shot/Landing").circle(x, y, missIn)` | 5 Hz |
| Wall-sensor rays (G10 adapter) | `Kinetic.field("Walls/Rays").line(...)` per sensor, color by accepted or rejected | 5 Hz |
| Dock target (FLOWER) | `Kinetic.targetPose("Dock", x, y, h)` | While docking |
| Drive target | `Kinetic.targetPose(x, y, h)` | Every loop while a path or assist drives |
| Path reference and error (G35, Kinetic's answer) | Pedro's reference pose as a second pose `Kinetic.odometry("PathRef")` (`Field/PathRef`, set as the Field widget's compare topic in the practice layout, so both traces trail), and `Path/Error` `[x, y, heading]` through a topic handle with role `KineticRoles.POSE_ERROR` (`poseError`) | Every loop while a Pedro path drives |

## 16. Auto planning: project file, keep-outs, collision, leg library, and Pedro

### 16.1 `kinetic.project.json` (generated in part)

`tools/qbdata/emit.py` writes the **robot block** from `QbConfig` (never by hand): `widthIn`, `lengthIn`, `bumperIn`,
`drivetrain` `mecanum`, `trackWidthIn`, `wheelbaseIn`, `wheelDiameterIn`, `motorRpm` 312, `gearRatio`, `massLb`,
`trackingOffsetXIn`, `trackingOffsetYIn`, `mechanisms` (Turret axis, Limelight, IntakeMouth, ShooterExit at rest), and
`provenance` per key (`estimated` until CAD approval, then `measured`). Emit also owns the project keys `frame` `pedro`,
`fieldSizeIn` = S (`field.size`, never the pinned default), `allianceFlip` `rotate180` (matches `RouteFlip`), and
`defaultAlliance` `red` (`CONFIG-GEN.md` 9.7), written now. The rest is kept by the team in the Auto Builder:
`fieldPreset` `biobuzz-2026`, `fieldTiles` 6, `collisionMode` `refuse` for the leg build, `wallMarginIn` 1.0 [est],
`defaultConstraints` at or below Pedro's tuned limits, and `namedCommands` info (section 17.2). An Auto Builder save
must keep `fieldSizeIn` at S: a newer storage copy wins over the APK asset (pinned `AutoFiles`), so re-run emit after
any save. `ProjectSyncTest` (the user's FRC `PathPlannerSettingsSyncTest` idea) checks `fieldSizeIn` equals
`FieldFrames.SIZE_IN` now; the robot-block check (equals `QbConfig`, constraints not over Pedro's) comes with the
robot block (M6).

### 16.2 Keep-outs (from `data/field.json` numbers only)

All shapes in the project frame `pedro` (origin at the red-wall and audience corner of the walls' inside faces,
inches; `fieldSizeIn` is S). Game-manual values and [MEASURE] defaults only, written by `emit.py` from
`FieldGeometry` (no field CAD in the repo). Numbers below are at the manual defaults (S = 144 in).

| Keep-out | Shape | Alliance | AUTO only | Margin | Why |
|---|---|---|---|---|---|
| `G402 other half` | Rectangle over the other alliance's half; the center line is x = S/2, 72 in at the default (red half x < S/2) | Per alliance | Yes | 0.5 in | G402 (AUTO half; unchanged in TU13, `MANUAL-TU13.md` 3) |
| `HIVE` | Rectangle x 47.27 to 96.73 in, y 52.52 to 91.48 in: the HIVE frame, 49.46 x 38.95 in centered on the field center (Competition Manual TU13 9.6; [MEASURE] on our field). The HIVE's lowest point is 30.6 in (TU01), above the robot's 29 in height limit (R105), so the foot print is the whole obstacle | Both | No | 1.0 in [est] | Driving into the HIVE |
| `FLOWER n` | Circles about each FLOWER axis from `FieldConfig`: (2.0, 48.0), (96.0, 2.0), (142.0, 96.0), (48.0, 142.0) in at the [MEASURE] defaults. Radius 4.0 in [MEASURE]: half the 8 in `flower.bracketAlongWall` default, until the base plate is measured on a real FLOWER (the manual gives no base plate size) | Both | No | 0.5 in [est] | Only the dock move may approach, through `DockController` |
| `Partner lane n` | Rectangles from the partner presets | Per alliance | Yes | 0 | Disabled by default; turned on only to build alternates |

### 16.3 The leg library (build time, desktop; the cache and fallback for live planning)

Tag: INTEGRATE (Kinetic's planner, on the desktop). The library is not the plan: live planning (16.6) is. The library
gives `TimingModel` its leg times and is used whenever a live call fails, times out, or is not yet allowed where it is
needed. Gradle task `buildLegs` runs on the desktop JVM:

```
project  = KineticProject.parse(read("assets/kinetic/kinetic.project.json"), warnings)
for alliance in {red, blue}:
  grid = (not used: find() builds its own; G21 asks for a reusable grid)
  for (from, to) in LegPairs(alliance):                       // about 150 useful pairs per alliance [est]
    r = KineticPathfinder.find(name, from.x, from.y, from.deg, to.x, to.y, to.deg, project, alliance, true)
    if !r.ok(): record error, skip
    traj = KineticTrajectoryGenerator.generate(r.path, project)
    issues = KineticCollision.check(traj, name, project, alliance)   // must be empty ("refuse")
    write leg: path waypoints, rotation targets, total time traj.totalTimeS(), warning flag
    (no stored alternates: a detour around a partner is planned live, 16.6)
write assets/queenbee/legs.bin with header {project SHA-256, constraint values, key-pose list hash, pin commit}
```

- Key poses (about 24 per alliance [est]: start spots, GARDEN collect spots, LOADING ZONE, shooting lanes, FLOWER dock
  approaches, park spots) live in `data/auto-poses.json` from `FieldConfig` field numbers.
- Both alliances are built explicitly (keep-outs are per alliance and are never flipped with paths, read in code), so no
  run-time flip error is possible.
- Build cost: about 450 `find` calls per alliance at 10 to 50 ms each on a laptop [est]: under one minute.
  `legs.bin` about 0.5 MB [est].
- At INIT, `LegTable` checks the header against the APK's project file hash and the pin commit; a mismatch is a
  WARNING ("legs built from another project file"), never FATAL, and the APK copy is used.

### 16.4 Kinetic paths to Pedro (`KineticToPedro`, gap G3)

Tag: BUILD (requests G3, G17, G18 stay open). The final ROADMAP.md (item 2) plans no Kinetic-to-Pedro converter and
`KineticAdapters.pedro` only publishes (`INTEGRATION.md` 3(d)), so `KineticToPedro` is Queen Bee's own class.

For a `KineticPath` in frame `pedro` (an `ftc` path is first converted with `KineticFrames.toPedroInto(frame, S,
x, y, out, 0)`, S = `FieldFrames.SIZE_IN`), each segment between waypoints `i` and `i+1` is a cubic Bezier with

```
P0 = (w[i].ax, w[i].ay)     P1 = w[i].next     P2 = w[i+1].prev     P3 = (w[i+1].ax, w[i+1].ay)
```

and becomes one Pedro `BezierCurve(P0, P1, P2, P3)` in a path chain [VERIFY the Pedro 3.0.1 class and builder names].
Because both sides are the same cubic Bezier, the shape is exact; `KineticToPedroTest` samples 100 points per segment
from both and requires a maximum difference under 0.001 in (the 0.25 in in ARCHITECTURE M6 stays as the ceiling for
segments that are split).

**Heading.** Rotation targets `(t, rotationDeg)` are on the path's waypoint parameter: `t = i` at waypoint `i`,
clamped to 0 to n-1, and segment `floor(t)` at fraction `t - floor(t)` (pinned `KineticPathSampler.distanceAtT`,
7128e3c). Kinetic's own heading track (holonomic paths) interpolates **linearly in arc distance**, not in `t`, by the
shortest angle between the start rotation, the sorted targets, and the end rotation, and a point-towards zone
overrides it with a 6.0 in blend at its edges (pinned `KineticTrajectoryGenerator`, rotation track; `KineticAutoMath.POINT_BLEND_IN`). So Queen Bee
computes each segment-boundary heading the same way (arc distance from `KineticPathSampler`, shortest angle); a target
inside a segment splits that segment there with de Casteljau's rule; each Pedro piece then gets linear heading
interpolation between its two boundary headings [VERIFY the Pedro heading API], which runs over Pedro's own curve
fraction, so the two differ a little inside a piece. `KineticToPedro` refuses a `.kpath` with a point-towards zone
(Queen Bee aims with the turret, not the chassis). Test: headings from `KineticTrajectory.sampleInto` vs Pedro's
heading at the same arc distance within 2 deg.

**Event markers.** `EventMarker(name, t, endT, command)` fire when Pedro's progress (path index plus the follower's
current `t`) passes `t` [VERIFY Pedro's progress getters]; `TaskExecutor` starts the named command. **Constraint
zones** become a per-piece maximum power scale `zoneMaxVel / defaultMaxVel` [VERIFY that Pedro has one], flagged in the
test report as approximate.

### 16.5 Collision helpers at run time

`KineticCollision.footprintInto(robotConfig, x, y, rotDeg, out)` is pure and allocation-free (read in code).
`RuleGuards` uses it for the G402 check: the footprint predicted 0.3 s ahead [est] must stay on our half with the
0.5 in margin. Tag: INTEGRATE (the rule itself stays BUILD).

### 16.6 Live path planning (the plan; the user's answer: "Kinetic plans paths on the fly")

Tag: INTEGRATE (`INTEGRATION.md` 3(c): live on-robot planning). An earlier draft of this file removed live planning;
that went against the user's answer and is reversed here.

**Which call (fixed 2026-12-12).** Queen Bee calls only `KineticPathfinder.find(name, sx, sy, sDeg, gx, gy, gDeg,
project, alliance, autoPeriod)`, which returns a `Result` and moves nothing. It does **not** use
`KineticAuto.pathfindTo`: that returns a command that "plans a path ... and follows it" through the configured
`KineticDrivetrain` with Kinetic's own holonomic controller (pinned Javadoc; `ROADMAP.md` 4 item 3), which would
fight Pedro, and `ArchitectureTest` bans `KineticAuto.configure`, `start`, and `pathfindTo` outside the KB-55 beta
OpModes. Frames: `find` converts the start and goal from
the project frame to the pedro frame and does **not** flip them; only `pathfindTo` goals are flipped for the other
alliance (`INTEGRATION.md` 4.1, Alliance; pinned source). So Queen Bee passes real field coordinates and the real
alliance, the same as the leg build (16.3).

- **What is planned live:** every re-plan after a bump, a block, or a missed pickup, and every goal that is not a
  stored node: a spill cluster, a seen ball group, a detour around a partner that is in the way.
- **Partner avoidance (BUILD, request G31):** each re-plan copies the static `KineticProject` and adds a
  `KineticKeepOut.circle` at the partner's live pose (from the webcam or wall sensors) or its declared lane position,
  radius about the partner's half-diagonal plus a margin [TUNE] (`ROADMAP.md` item 2). Time windows stay in Queen
  Bee's `LegGraph` costs.
- **Where it runs (the one pathfinder rule, `ARCHITECTURE.md` 5.2):** while AUTO or TeleOp is RUNNING the pathfinder
  **never runs on the OpMode thread** (a call builds a 71 x 71 grid and can take tens of ms, during which the drive
  and turret hold their last command). INIT only on the main thread (one call per request, never per loop). TeleOp
  assists and AUTO re-plans use the `ComputeWorker` (safe there by Kinetic's G22 statement, 0.5; the two-thread test
  re-checks it at each re-pin) and only for a use whose FL-03 hub p99 (full loop running) is under that use's deadline (AUTO re-plan 150 ms,
  TeleOp assist 250 ms [est]); otherwise the leg library (16.3) or `RoadPlanner`'s cache. The result is a logged
  worker input, so replay never re-runs it. No new re-plan is accepted in the last stretch before a goal (about 20 in
  [est]; `AUTO-PLANNER.md` P10, from CHAMPIONSHIP-CODE 9.5).
- **Cost and allocation:** FieldLab FL-03 measures the grid build time and the call time on the hub; FL-02 measures
  the GC pauses a worker call causes on the main thread. A worker pathfinder call has an explicit allocation
  allowance, ratcheted in `pathfinder-alloc.json` (`TEST-PLAN.md` 3.6); every other worker job allocates 0 bytes.
  Request G21 (a reusable grid) would remove the allocation.
- **Hand-off:** the result goes through `KineticToPedro` (16.4) like a stored leg.

## 17. Commands, named commands, and the route display

### 17.1 Command trees ticked by Queen Bee

Tag: INTEGRATE. `TaskExecutor` (step 7) owns one root `KineticCommand` per task:

```java
if (!started) { root.initialize(); started = true; }
root.execute();
if (root.isFinished()) { root.end(false); done = true; }
// abort (fault, rule lock, re-plan): root.end(true)
```

Task shapes (each leaf sets a superstructure goal and waits on a measured condition, with a timeout):

```java
// SHOOT: aim and fire until nothing is held, at most 3.0 s
deadline(race(waitUntil(() -> state.heldCount() == 0), waitSeconds(3.0)), run(shootGoal))
// COLLECT: drive a leg while collecting, stop at 4 held or 4.0 s
deadline(race(waitUntil(() -> state.heldCount() == 4), waitSeconds(4.0)), runUntil(collectGoal, legDone))
```

Argument order (read in the pinned `KineticCommands.java`, 7128e3c): `deadline(deadlineCommand, others...)` ends when
its **first** argument ends and interrupts the others; `race(commands...)` ends when any one ends; `parallel` ends
when all have ended; `run(action)` never ends on its own. So every time box is the `race` inside the deadline slot,
and the goal-posting leaf is in the `others` slot. (An earlier SHOOT line put `waitSeconds(3.0)` in the `others` slot
of a deadline whose deadline was the "nothing held" condition, so the 3 s box never ended it.) `TaskEndingTest` has a
case for the time-box exit of each task shape. Allocation, read in the pinned `KineticCommands.java`
(`AUTO-PLANNER.md` 13.2): nothing per tick; one small `boolean[]` per `parallel`, `race`, or `deadline` at
`initialize`; a `named(...)` leaf wraps its command in a new guard at each start. So the earlier BUILD fallback (a
Queen Bee command core) is dropped, and `CommandTickAllocTest` ticks a 3-level tree 10,000 times as a guard that
requires 0 bytes per tick, so a re-pin that changes this fails in CI.

Two rules from the championship research (CHAMPIONSHIP-CODE 9.5 P3 and 9.6 T1; `topic-architecture.md` R1):
- **A leaf's goal lives for one loop.** Each leaf posts its superstructure goal into `Requests` on every `execute()`;
  it never sets a field once. When the root ends, nothing posts, and every sub-machine falls back to its default on
  the next loop. Kinetic's commands need nothing new for this; it is how Queen Bee writes its leaves.
- **Every motion has three exits** (arrived for N ms, a time box, stuck), and the log names which one ended it.
  `TaskEndingTest` runs every ending (normal finish, `end(true)` abort, re-plan, the 30 s AUTO end, STOP pressed, an
  exception in a leaf, a worker timeout fallback) and checks that within one loop no goal from the old task is set and
  the feeder, intake, and gate outputs are at their defaults. A JUnit check also requires a timeout on every leaf.

### 17.2 Named commands

Registered in `QbCommands.registerAll` with `KineticNamedCommands.register(name, KineticCommand)`: the **shared
instance** form, so each name registers the task tree `TaskExecutor` built once in INIT (`AUTO-PLANNER.md` 13.2).
The pinned `KineticNamedCommands` has three forms (read in 7128e3c): a shared command instance ("do not use it twice
at the same time"), a `Runnable` (a fresh instant command per use), and a `KineticCommandFactory` (a fresh command per
use, so it allocates at every task start). Queen Bee uses the first, because a tree built in INIT costs nothing per
start and the executor never runs a task while its own copy runs. (Changed 2026-12-12: an earlier line here said
"factory, a fresh command per use", which `AUTO-PLANNER.md` 13.2 had already replaced.) Each name is described in
`kinetic.project.json` `namedCommands` with `previewSeconds` so the Auto Builder timeline shows it. The names and
trees are `AUTO-PLANNER.md` 13.2's, one per task kind:

| Name | What it does | Ends | previewSeconds [est] |
|---|---|---|---|
| `qb.shoot` | SHOOT: move to the spot with pre-spin, then SCORE up to n | n fired, 0 held, refused for 1.0 s, or a tip seen; time box `min(n x cadence + 1.5 s, budget)` | 1.5 |
| `qb.collectGarden` | COLLECT in a GARDEN corner | 4 held or the task's time box | 3.0 |
| `qb.collectSpill` | COLLECT a spill cluster | 4 held or the task's time box | 2.0 |
| `qb.flowerPull` | Dock, insert, drain, retract, back off (empty robot only) | Stowed, or each step's time box (1.0 s, 2.5 s, 0.6 s) | 3.1 |
| `qb.waitTip` | Wait for the HIVE tip seen by the camera | Tip seen or its time box | 2.0 |
| `qb.park` | PARK in the LOADING ZONE | Parked or its time box | 1.5 |
| `qb.hide` | HIDE at spot H (Mode 2 only) | As PARK | 1.5 |

Removed from this table (they were never in `AUTO-PLANNER.md`'s task list): `qb.leave` (LEAVE is an end rule, not a
task), `qb.prespin` (inside `qb.shoot`'s move), `qb.collect`, `qb.collectLoading` (TeleOp only, a `CollectSeenTask`),
`qb.score`, `qb.scoreOne`, `qb.flower` (now `qb.flowerPull`), and `qb.stow`.

Names are cleared in `KineticSetup.afterOpMode()`. `AutoSelector` shows its choice through `Kinetic.route("Auto")`
(with `.alliance(a)`) and `routeStep` (17.3) and makes no `KineticAuto` call: not `load(name)`, which reads a
`.kauto` file by name and Mode 2 has none, and not `setAlliance` (dropped 2026-12-12: with no auto loaded it only
stores a static alliance that shows nothing and outlives the OpMode, and an explicit alliance would beat the app's
chooser in a later KB-55 run, 0.5). Bug B1 (Kinetic choosers return their defaults in competition mode) therefore
touches only the KB-55 beta OpModes (27.2).

### 17.3 Route display and planner view

- `RoutePublisher`: `Kinetic.route("Auto").name(n).alliance(a).totalSec(t).start(...).drive(...).intake(...)
  .score(...).waitAt(...).park(...).nominal(...).send()` when the plan changes; `.nominal()` on steps Mode 1 has not
  decided yet. `Kinetic.routeStep("Auto", i)` on each task start.
- Mode 1 candidates: `Auto/Candidates` (String[3]) and `Auto/CandidateScores` (double[3], points per second) (BUILD; request G12).
- `Kinetic.mark("Task <n> <kind>")` at each task start, `Kinetic.mark("Shot <n>")` at each release (events only).

### 17.4 Mode 2 routes and `.kpath` files

Mode 2 stays Step-list data (ARCHITECTURE 11.3). A Gradle task `exportKpaths` writes each route leg as
`assets/kinetic/paths/qb-r<route>-<leg>.kpath` so the Auto Builder draws them; `KineticPath.parse` reads them back in a
JUnit check (`KpathRoundTripTest`) and in practice mode only. Under `MATCH_LOCK` only the APK copy is used (Kinetic's
own loader would take the newer SD-card copy, so Queen Bee reads the asset itself). Whole routes as `.kauto` are not
planned: G3 and G13 are BUILD with their requests open, so nothing waits on them. `AutoSelector` makes no `KineticAuto`
call (17.2); the app shows the choice through `Kinetic.route`.

## 18. Tuning tests and tools

| Tool | Tag | Queen Bee use |
|---|---|---|
| 18.1 Mechanism Tuning OpMode and Mechanisms page | INTEGRATE | Section 11.4 |
| 18.2 Drive Tuning page and OpMode | INTEGRATE now; more in 1.10.0 | Section 12 |
| 18.3 Flywheel tuner | INTEGRATE | Flywheel speed-up, spin-down, burst dip; sets the at-speed band |
| 18.4 Shot session | INTEGRATE | Make-rate tests and the slow-motion video sessions. The session reads no arbitrary robot topic: each row keeps speed, dip, battery, pose, and match time from fixed roles or names, a typed note, and a result in the season's words (BIOBUZZ: Into CELL, Bounced out, Missed HIVE, Wrong CELL); "Add a row per launch" adds a row each time `launchCount` rises, which Queen Bee's per-piece `Game/LaunchesPollen` and `Game/LaunchesNectar` drive (one `launchCount` each, `meta.element` set, 10); each shot writes a Shot mark into a running recording (Kinetic `docs/shooter-vision.md`, Shot session, on local `main` 4049688). So the note field holds (BUILD; requests G20 and G6) `piece=<POLLEN or NECTAR> miss=<predicted in> conf=<0-100>`, written by the robot as a status line the operator copies |
| 18.5 Model check, Step response | INTEGRATE | On recordings of lift, flywheel, and turret steps |
| 18.6 Test Day checklists | INTEGRATE | `docs/ROBOT-CHECK.md`, `docs/PRE-MATCH.md`, every FieldLab test, every beta test (section 27) |
| 18.7 Device Tester and its sensor watch (`TesterWatch`: at most 4 sensors, 10 reads per second each, 2 s expiry, read on the OpMode thread) | INTEGRATE: the robot side is in the 7128e3c pin (`item/dg`, ships 1.9.0, "Internal" on the robot side, `ROADMAP.md` 3 Diagnostics); it needs no team-code call, only the **Kinetic Device Tester** OpMode in the build; its app pages need a `train-dg` dev build until 1.9.0 (`BETA-TESTS.md` 1.1) | The pinned watch reads four kinds only: IMU, I2C distance, switch (digital), and color. So it covers the hub IMU, the REV 2m, the break-beam, and the Color V3; `PortCheck` is BUILD for the rest (the Pinpoint, analog lasers, Axon feedback, the Through Bore on a motor port); beta KB-05 (old QB-BT-05) records which kinds report |
| 18.8 Pre-match self-check | WAIT 1.9.0 (IN PROGRESS on `item/dg`, W19 to W21; the Test Day auto-check rules and device-name check are already in v1.8.3, `ROADMAP.md` 3) | Adapter `SelfCheckFlags`: Robot Check publishes `Check/<Step>/Pass` booleans for an Indicator grid; KB-06 runs Kinetic's own self-check |
| 18.9 Shot table panel | Not used as a shot model | A small measured check table stays only as a test fixture |
| 18.10 App trajectory estimate | Not used | Queen Bee's flight model is the model (it is deliberately simple in Kinetic) |

## 19. Competition mode and `MATCH_LOCK`

Tag: INTEGRATE (v1.8.3).

- **What Kinetic does** (read in code and notes): turned on by the Driver Station OpMode **Kinetic Competition Mode**
  (writes or deletes the flag file `/sdcard/FIRST/kinetic.competition`), the flag file, or
  `Kinetic.competitionMode(true)`. The server stops (a connected laptop is dropped within 250 ms; port 5810 closes),
  every call returns after one check, inputs return defaults, and nothing is published; **saved tunables and log
  lines still work** (`INTEGRATION.md` 3(g); `ROADMAP.md` 3, Competition mode). Kinetic has no automatic match
  detection (`INTEGRATION.md` 3(g); trust `docs/controllers.md` over the changelog line that says otherwise). The
  final files do not list mechanism control math or the pose estimator, but both class Javadocs at the pin say so:
  `KineticMechanismControl` "The control math always runs ... only publishing and app edits of live gains" stop, and
  `KineticPoseEstimator` "the math still runs and send() publishes nothing". `CompetitionParityTest` (item 4 below)
  proves it for Queen Bee's loop.
- **What Queen Bee does:**
  1. No behavior depends on a laptop value (section 4, `ArchitectureTest`).
  2. **Match builds turn competition mode on themselves, and keep it on for the whole match (R704).** In a
     `MATCH_LOCK` build, `QbAuto.init()` and `QbTeleOp.init()` call `Kinetic.competitionMode(true)`.
     **`QbAuto.stop()` does not clear it**, so the server stays off through the AUTO-to-TeleOp transition (part of
     the match). Only `QbTeleOp.stop()` (the match is over) or the pit OpMode `QbPitUnlock` calls
     `Kinetic.competitionMode(false)`; that clears only the code's own request, not the Driver Station OpMode's flag
     file (pinned `Kinetic.java`, the `competitionMode` Javadoc at line 1849; `INTEGRATION.md` 1.1 cites line 1807
     on `main`, where only the method is listed, not this behavior; re-read at each re-pin, and the request file asks
     Kinetic to keep this behavior), so pit tuning works again after
     the match. **The event-build checklist also requires the Driver Station "Kinetic Competition Mode" flag file**
     (item 6), so the server is off even if the robot restarts between OpModes. `MatchOpModeCompetitionTest` checks
     that every match OpMode calls `competitionMode(true)` in `init()`, that `QbAuto.stop()` never calls
     `competitionMode(false)`, and that only `QbTeleOp.stop()` and `QbPitUnlock` do. `CompetitionGapSimTest` runs
     AUTO, its stop, a 0 to 40 s transition, and TeleOp init in the sim and checks that the Kinetic server is never
     started in that window. A practice build (`MATCH_LOCK` off) still shows "Kinetic competition mode is OFF" at
     INIT as a warning. Fallback if the user prefers it: `AutoSelector` refuses to arm while
     `Kinetic.isCompetitionMode()` is false in a `MATCH_LOCK` build.
  3. `MATCH_LOCK` (a build constant for event builds, ARCHITECTURE 9.3 and 11.3): APK copies only for routes,
     `.kpath`, and the project file; shot-surface mismatch is a WARNING; `Kinetic.liveTuning(false)`.
  4. `CompetitionParityTest`: a whole sim match with competition mode on vs off makes bit-identical decisions and
     outputs (publishing differs, nothing else).
  5. `KineticMatchCostTest`: with competition mode on, one `Robot.update()` makes at most 60 Kinetic calls [est] (each
     returns after one check) and allocates 0 bytes.
  6. Pre-event checklist (Test Day): the Driver Station "Kinetic Competition Mode" OpMode run with START (the one step
     that presses START, because START switches the flag file; confirm the flag file is present afterward),
     tuning snapshot empty or written to code **except the `DISABLE_` pit flags** (the one listed exception,
     `ARCHITECTURE.md` 7.1, shown in red at INIT and in Robot Check and read aloud by the drive coach), laptops off
     the robot Wi-Fi. Kinetic's docs and season pack still cite TU11 (bug B4, BUG-CONFIRMED in `REQUESTS.md`),
     so their rule citations are treated as stale, and R704 and R904 are checked against the TU13 manual itself.

## 20. Simulator and desktop runs

| Piece | Tag | How |
|---|---|---|
| Kinetic's own simulator (`robot/sim`, demo robot, `--profile drive`, `mechanisms`) | INTEGRATE as a training tool only | Students learn the Drive Tuning and Mechanisms pages before the robot exists; it does not run Queen Bee's code |
| Kinetic calls inside Queen Bee's desktop sim | INTEGRATE | The `com.kinetic` API runs on a plain desktop JVM: Kinetic's simulator runs the real core there (`ROADMAP.md` 3, Simulator, and 4 item 14), Kinetic's 1,075 library unit tests run there (`INTEGRATION.md` 2.3), and so do the template's 235 unit tests (`INTEGRATION.md` 1.4). No server is started unless `KineticSimHost` starts one; `KineticCommands.setClock` is the sim clock (`ROADMAP.md` 4 item 15) |
| Live view of Queen Bee's sim in the app | INTEGRATE through the internal `KineticCore` SPI, in one class (request G1 stays open for a public host, planned as an example host in 1.10.0 W21) | `sim/KineticSimHost` (test source set, excluded from the APK) starts `KineticCore` with its SPI setters: `KineticCore.get()`, `start(port, storageDir)`, `setRobotInfo`, `setOpModeControl`, `setDeviceProvider`, `setGamepadSource`. Marked **Moving**; re-checked at every re-pin by `KineticSimHostSmokeTest` (start, connect, stop). WPILOG per sim run (section 22) stays the record |
| Practice Match page fed by the team's sim | INTEGRATE through `KineticSimHost`: the page reads a connected robot's game counts while a practice match runs (a `scoreCount` rise becomes a chip to confirm, `heldCount` shows "Held n of 4", `launchCount` feeds the tip assist), and counts from Kinetic's own simulator are added without a chip (Kinetic `docs/practice-match.md`, Robot events, on local `main` 4049688). Which of the two a team host counts as is not stated [VERIFY at M8 with `KineticSimHostSmokeTest`] | Score sheet from the sim's referee |
| Truth trace in the sim | BUILD, desktop only | `KineticSimHost` publishes the sim's true pose as `Field/Truth` (the name Kinetic's own sim uses), never on the robot, so the Field shows truth beside `Field/Robot` and `Field/Odometry` (SIMULATORS 11.1 item 4: robot code never reads truth). Kinetic's triage K12-02 recommends a `truthPose` role with `Field/Truth` as its fallback name (request G1) |
| Public sim plant kit (motor model, drive, flywheel load, elevator, encoders, battery) | WAIT 1.10.0 for the mechanism plants (m3-testkit `KineticSimHardware`); BUILD the drive and ball plants (request G15) | Small Queen Bee plants in `test/sim/plants` until 1.10.0 |
| Monte Carlo speed | BUILD | Runs with `KineticPortOff` and competition mode on, so Kinetic calls cost one check each; the parity test proves this changes nothing |

Rule: only `sim/KineticSimHost` calls `com.kinetic.core`, and only on the desktop; `ArchitectureTest` allows that one
class by name and bans every other use. Because the SPI is internal (Moving), the class is small, has one smoke test,
and is the first thing checked at a re-pin. It switches to Kinetic's public host when one ships.

## 21. Robot 3D and the 3D shot view

| Piece | Tag | How |
|---|---|---|
| Robot model import, components, POIs, 3D Field page | WAIT 1.9.0 (item/r3d) for the app pages; `KineticRobot.poi` INTEGRATE (in the 7128e3c pin) | Queen Bee's own CAD (team-owned, never field CAD) exported as STEP with parts named `Turret`, `Hood`, `Lift`, `Shovel`, `Visor`, `Intake`; saved by the app as GLB plus `robot3d.json` (format `kinetic.robot3d/1`) in `assets/kinetic/robot/`. **The GLB is committed, and so published in the public repo, only once the CAD is approved and the design is frozen** (decision R1, 2026-12-12; the `decisions.json` gate of `CONFIG-GEN.md` 6.3); until then it stays on the laptop, git-ignored, and the app imports it locally |
| Components bound to topics | WAIT 1.9.0 | `Turret` rotates about +Z bound to `Turret/Measured` (deg); `Lift` slides +Z bound to `Lift/Measured` (in); `Hood` to `Hood/Measured`; `Shovel` to `Shovel/Measured`; `Visor` to `Visor/Measured` |
| POIs | WAIT 1.9.0 | `ShooterExit` (shooterExit, at turret 0 and lift 0), `Limelight` (camera, with field of view), `WallFront`, `WallLeft`, `WallRight`, `WallRear` (sensor), `IntakeMouth` (intake), `COM` (centerOfMass) |
| POI check | BUILD test | `RobotPointsTest` compares every POI with `QbConfig` within 0.1 in and 1 deg [est]. `KineticRobot.poi` reads files only after Kinetic has started, so the desktop test parses `robot3d.json` with a small JSON reader until request G27 adds a pure parse |
| POI that moves with the turret and lift | BUILD (request G2) | Queen Bee computes the live exit point (`ShotInputs`) and publishes `Shot/ExitPoint` |
| Robot-published 3D shot prediction | WAIT 1.9.0 (r3-types draws a game-piece `[x, y, z, ...]` array in inches); the curve topic stays request G2 | `Shot/Arc3d` (60 points), `Shot/ExitPoint`, `Shot/*` numbers, published now (the arc logged only at shots); the app's own arc (from flywheel speed, aimed at the nearest cell) is not used for tuning |
| Official field CAD import | Kinetic's local feature | Never in the Queen Bee repo; the public-repo guard blocks it |
| GLB size and gate | BUILD guard | Robot GLB under 20 MB [est], or it stays out of the repo; and none in the repo before the CAD is approved and the design frozen (decision R1; `TEST-PLAN.md` 10.2) |

## 22. Logs, recordings, and WPILOG

| Piece | Tag | How |
|---|---|---|
| Kinetic recordings (laptop side), Replay, marks, WPILOG export | INTEGRATE (practice) | Practice review; shot sessions |
| Open file for `.wpilog` | INTEGRATE | Opens Queen Bee's robot and sim logs |
| On-robot input log (SD card, WPILOG, works in matches) | BUILD (on-robot logger not planned; request G11) | `InputLog`, `LogWriterThread` (ARCHITECTURE 15) |
| Deterministic input replay | BUILD (idea F7 offered to Kinetic) | `ReplayHarness` |

**Writing WPILOG that Kinetic draws.** The final files confirm only that WPILOG export and import exist on `main` and
that opening Kinetic's export in AdvantageScope is not checked yet (`INTEGRATION.md` 3(h)); they do not give the
entry format. It was read in the app source on local `main` 4049688 (2026-12-12): `app/src/lib/wpilogMap.ts` (the
mapping) and `app/src/robot/events.ts` (`MARK_KINDS`). The app is not pinned, so the Kinetic import fixture of `WpilogRoundTripTest`
(`TEST-PLAN.md` 4.18) is re-checked against that file at M8 and every re-pin, the desktop card `WpilogKineticOpenCheck`
(`TEST-PLAN.md` 6.9) opens a Queen Bee sim log in the app, and KB-29 (old QB-BT-08) opens a real robot file. `LogSchema` writes
- entry names `"/" + topic name` (for example `/Field/Robot`); the import strips one leading `/`;
- types: numbers as `double`, booleans as `boolean`, text as `string`, numeric arrays as `double[]`, text arrays as
  `string[]`;
- poses as `double[] [x, y, headingRad]` in meters (the export's default; inches are allowed if the metadata says
  `"units":"in"`), with metadata `{"source":"kinetic","kind":"pose","units":"m","frame":"pedro","role":"<role if
  any>"}` (the fourth pose element, tags in view, is not exported);
- other entries with `{"source":"kinetic","units":"<units>","role":"<role>","group":"<group>"}` where set (`frame`
  only on pose, path, field, and route kinds);
- marks as records in one string entry `Kinetic/Marks` (no leading `/`), each the JSON `{"kind","label","data"?}`.
  The kinds are `practice`, `cue`, `shot`, `note`, `gain`, `test`, `robot`, and `diag`; a record of an unknown kind is
  **skipped** on import, and plain text becomes a `note`. Queen Bee uses `robot` for task marks (the kind
  `Kinetic.mark(label)` produces on the robot), `shot` for each release, and `diag` for `LONG_GAP` and fault events;
- timestamps in microseconds from the earliest time in the log.

Queen Bee-only entries (`Inputs/*`, `Outputs/*`, `Worker/*`, `Tuning/*`) use plain types; Kinetic shows them as numbers.
`WpilogRoundTripTest` (`TEST-PLAN.md` 4.18, extended with a Kinetic import fixture) checks the writer's bytes against
a small fixture of the format above; `WpilogKineticOpenCheck` (6.9) and beta test QB-BT-08 open real files in the app.
The sim's true pose is `Field/Truth` (20).

## 23. Capability map (every Kinetic function Queen Bee uses)

Tags follow section 0.1.

| # | Capability | Kinetic API | Tag | Queen Bee class | Section |
|---|---|---|---|---|---|
| 1 | Topics, groups, units, roles | `Kinetic.topic`, `group`, `KineticTopic.units/label/role/group/meta/put`, `KineticRoles` | INTEGRATE (v1.8.3) | `Publisher`, `Topics` | 6 |
| 2 | Loop timing | `Kinetic.loop()` | INTEGRATE | `KineticPort` | 4 |
| 3 | Status, log, notify, marks, battery | `Kinetic.status`, `info/warn/error`, `notify`, `mark`, `battery` | INTEGRATE | `KineticPort`, `Alerts` | 4, 17.3 |
| 4 | Field frame, robot extents | `setFieldFrame("pedro")`, `setRobotExtents` | INTEGRATE | `KineticSetup` | 5 |
| 5 | Inputs | `Kinetic.inputs`, `@KineticInput` | INTEGRATE (pinned; 1.10.0) | `Publisher`, every `XxxInputs` | 7 |
| 6 | Tunables, live-tuning lock, change listener | `@KineticTunable`, `Kinetic.tunables`, `liveTuning`, `addTunableListener`, `TunableListener` | INTEGRATE | `QbTuning`, `TuningShadow` | 8 |
| 7 | Gains | `KineticGains` (`set`, `gravity`, `gravityAngleOffset`) | INTEGRATE (pinned) | Mechanism subsystems | 8.2 |
| 8 | Controls labels | `Kinetic.controls(...).driver/operator(...).hold/press/axis/initOnly` | INTEGRATE | `ControlsLabels` | 9 |
| 9 | Game counts | roles `heldCount`, `launchCount` (per piece with `meta.element`), `scoreCount` with meta | INTEGRATE | `Publisher` | 10 |
| 10 | Practice Match clock and chips | App | INTEGRATE | none | 10 |
| 11 | Practice match scoring, the app's R105 envelope check, match tools | App (item/practice2) | WAIT 1.10.0 (the envelope check is KB-54) | none | 10 |
| 11a | Expansion envelope data | `robot.envelope` in the project's robot block | INTEGRATE (pinned `protocol.ts`) | `emit.py` | 16.1 |
| 12 | Mechanism control | `KineticMechanismControl` (`TURRET`, `FLYWHEEL`, `LIFT`, `ROLLER`) | INTEGRATE | `Turret`, `Shooter`, `Lift`, `Intake`, `Indexer` | 11 |
| 13 | Mechanism drawings | `Kinetic.mechanismView`, `KineticMechanismView` | INTEGRATE | `Publisher` | 11.3 |
| 14 | Mechanisms page and Mechanism Tuning OpMode | App plus `ftc/KineticMechanismTuning` | INTEGRATE (not the turret) | Procedure 27.3 | 11.4 |
| 15 | CR-servo turret with an external encoder on the page | none | BUILD (request G7); the TURRET control itself is INTEGRATE (row 12) | `QbTurretTuning` | 11.4 |
| 16 | Indexer type | none | BUILD (request G8) | none | 11.4 |
| 17 | Goal velocity for a tracking position controller | none | BUILD (request G30) | `Turret` field-lock feedforward | 11.2 |
| 18 | Drive Tuning with Pedro 3 | App plus `ftc/KineticDriveTuning` | INTEGRATE now; more in 1.10.0 | Pedro constants | 12 |
| 19 | Pedro adapter | `KineticAdapters.pedro(follower, poseName, pathName)` | INTEGRATE | `PedroBridge` | 12 |
| 20 | Drive topics | `Kinetic.drive(name)` | INTEGRATE | `Drive` | 12 |
| 21 | Odometry display | `Kinetic.odometry(name)` | INTEGRATE | `Publisher` | 13.4 |
| 22 | Pose estimator | `KineticPoseEstimator` (SHADOW, then APPLY after the gate) | INTEGRATE (pinned; 1.9.0) | `QbLocalizer` feeds it; `RangeLayer` BUILD beside it | 13.2 |
| 23 | Fused pose with a role | `KineticPoseEstimator.send()` | INTEGRATE | none (adapter dropped) | 13.4 |
| 24 | Range sensors on the Field | none | BUILD (request G10) | `gaps/WallRayDrawing` | 15 |
| 25 | Vision page | `Kinetic.vision(name)` | INTEGRATE | `Vision` | 14 |
| 26 | Moving camera | none (camera-pose helper held) | BUILD (request G5) | `TagUpdate` | 14 |
| 27 | Limelight video and the camera widget | App, `Kinetic.camera` | INTEGRATE (v1.8.3), practice only | none | 14 |
| 27a | Color tuner | App | WAIT 1.9.0 (a `train-tpl` dev build until then); it works only on a camera with a stream, such as the Limelight | none | 14, 27.5 |
| 27b | Webcam MJPEG stream | none | Not available: the stream bridge is held, so the front webcam has no stream in the app | none | 14 |
| 28 | Field drawing | `Kinetic.field`, `path`, `targetPose` | INTEGRATE | `FieldDraw` | 15 |
| 29 | Project file and keep-outs | `KineticProject.parse`, `activeKeepOuts`, `KineticKeepOut` | INTEGRATE | `emit.py`, `buildLegs` | 16.1 |
| 30 | Pathfinder, trajectory, collision (live on the robot and on the desktop) | `KineticPathfinder.find`, `KineticTrajectoryGenerator.generate`, `KineticCollision.check`, `KineticKeepOut.circle` (not `KineticAuto.pathfindTo`, which follows with Kinetic's controller) | INTEGRATE | `PathService` (live), `buildLegs`, `LegLibrary` (cache) | 16.3, 16.6 |
| 31 | Footprint check at run time | `KineticCollision.footprintInto` | INTEGRATE | `RuleGuards` | 16.5 |
| 32 | Frames | `KineticFrames.toPedroInto`, `flipPose` | INTEGRATE | `FieldFrames` (known-answer tests) | 16.4 |
| 33 | Path files | `KineticPath.parse`, `KineticPath` fields | INTEGRATE | `KineticToPedro`, `exportKpaths` | 16.4, 17.4 |
| 34 | Kinetic paths followed by Pedro | none | BUILD (requests G3, G17, G18) | `KineticToPedro` | 16.4 |
| 35 | Planning classes on the worker; reusable grid | `KineticPathfinder.find`, `KineticTrajectoryGenerator`, `KineticCollision` (static and pure, Kinetic's G22 statement) | INTEGRATE (the statement is usable now; the two-thread test is a re-pin check); grid reuse is request G21 | `PathService` | 16.6 |
| 36 | Commands and named commands | `KineticCommands.*`, `KineticCommand`, `KineticNamedCommands.register/clear`, `setClock`, `nowS` | INTEGRATE | `TaskExecutor`, `QbCommands` | 17 |
| 37 | Auto choice shown in the app | `Kinetic.route`, `routeStep` (no `KineticAuto` call: not `load`, which reads a `.kauto` by name, and not `setAlliance`, 17.2) | INTEGRATE (display only) | `AutoSelector` | 17.2 |
| 37a | Kinetic's own auto runner | `KineticAuto.reset`, `configure`, `start`, `pathfindTo`, `load`, `setAlliance`, `KineticDrivetrains.mecanum` | INTEGRATE for the KB-55 beta test only, in `opmodes/beta/QbBeta_55_*` (`Options.defaultAuto` and `defaultAlliance` from `QbTuning` constants, in the pin since de5542d; no picker adapter, 0.6); every `KineticAuto` call is banned elsewhere by `ArchitectureTest` | `QbBeta_55_AutoRunner`, `QbBeta_55_B1Check` | 0.5, 0.6, 16.6, 27.5 |
| 38 | Competition-safe auto choice | none for matches (B1 and G13's picker delivered in de5542d for Kinetic's own auto runner, 0.6) | BUILD (`AutoSelector` picks Queen Bee's own modes) | `AutoSelector` | 0.6, 17.2 |
| 39 | Route display | `Kinetic.route(...)`, `routeStep` | INTEGRATE | `RoutePublisher` | 17.3 |
| 40 | Planner candidates view | none | BUILD (request G12, with AP-2 merged) | `gaps/CandidatesTopics` | 17.3 |
| 41 | Flywheel tuner, Shot session, Model check, Step response | App | INTEGRATE | procedures | 18 |
| 42 | Two pieces and predicted miss in shooter tools | none (shot analytics WAIT 1.10.0) | BUILD (requests G6, G20) | `ShotRecord`, note field | 18.4 |
| 43 | Test Day | App (Markdown) | INTEGRATE | `docs/*.md`, `RobotCheckScript` | 18.6 |
| 44 | Device Tester sensor watch | `TesterWatch`, `KineticDeviceTester` | INTEGRATE (in the pin; four kinds: IMU, I2C distance, switch, color) | `PortCheck` (BUILD) for the Pinpoint, analog lasers, Axon feedback, and the Through Bore | 18.7 |
| 45 | Pre-match self-check | App | WAIT 1.9.0 | `gaps/SelfCheckFlags` | 18.8 |
| 46 | Competition mode | `isCompetitionMode`, `competitionMode`, the Driver Station OpMode | INTEGRATE | `KineticPort`, `MATCH_LOCK` | 19 |
| 47 | Override count and snapshot | internal only; the Kinetic Competition Mode OpMode shows them at INIT | BUILD (request G25; the 1.10.0 settings snapshot does not cover it) | `TuningShadow` count | 8.4 |
| 48 | Config hash on saved tuning | none | BUILD (request G24) | description tag and red list | 8.4 |
| 49 | Robot POIs | `KineticRobot.poi`, `Poi` | INTEGRATE (in the pin) | `RobotPoints` | 21 |
| 50 | Robot 3D pages, components | App (item/r3d) | WAIT 1.9.0 | `robot3d.json` | 21 |
| 51 | Robot-published 3D shot prediction, moving POI | r3-types array display | WAIT 1.9.0 for the display; the moving POI is BUILD (request G2) | `Shot/Arc3d`, `Shot/ExitPoint` | 21 |
| 52 | Recordings, Replay, WPILOG export and import | App | INTEGRATE | `LogSchema` format | 22 |
| 53 | On-robot log listed in Logs page | none (not planned) | BUILD (request G11) | `InputLog` | 22 |
| 54 | Team sim live in the app | `KineticCore` SPI (internal) | INTEGRATE in one desktop class (request G1 for a public host) | `sim/KineticSimHost` plus WPILOG per run | 20 |
| 55 | Public sim plants | m3-testkit | WAIT 1.10.0 for mechanisms; BUILD drive and ball plants (request G15) | own plants | 20 |
| 56 | Loop sections and transaction counts | none | BUILD (request G19) | `gaps/LoopSectionTopics` | 6.2 |
| 57 | Read, decide, write order in the template | none | Request G16 (template) | Queen Bee's own order | ARCHITECTURE 5.1 |
| 58 | Build info and source zip | `kinetic.gradle` | INTEGRATE | copied from the template | 3.1 |
| 59 | Library build id | `kinetic.pin` plus the tree hash (`INTEGRATION.md` 2.4, 2.5) | INTEGRATE | `KineticManifestTest` | 3.3 |
| 60 | Safety guards in library OpModes | Kinetic's test runner guards solo runs with `KineticTestGuard` (in the pin since de5542d; the stall stop waits for the procedures to report power and speed) | INTEGRATE (request G26 mostly delivered, 0.6) | procedure 27.3 item 6 checklist, headed `KINETIC-GAP SOLO-C`, until the stall stop covers every procedure | 0.6, 11.4, 27 |
| 60a | Test guard for a team's own OpModes | `KineticTestGuard` (`drive`, `mechanism`, `exemptKeys`, `maxPower`, `timeLimit`, `confirmed`, `arm`, `mustStop`, `clamp`, `disarm`, `reason`; in the pin since de5542d) | INTEGRATE (request G42 delivered, 0.6) | every Queen Bee OpMode that moves hardware outside a match (M8); `BetaGuard` adds the clamp for `QbBeta_*` and `QbShotCalibration`'s KB runs; FieldLab's `FieldLabGuard` until its swap | 0.6, 27.2 |
| 60b | Kinetic test settings | `Kinetic.tuning.maxPower`, `requireHold`, `outputCapLine` | INTEGRATE | `QbTuning.KineticTests` (1.0, hold off until an app with `soloRun` ships), set by `KineticSetup.once()` | 0.6 |
| 61 | Lights | template pattern (MIT) | BUILD | `Leds` | ARCHITECTURE 21 |
| 62 | Shot physics, planner values, HIVE and FLOWER models, superstructure, clearance map, wall and contact fusion, sim game model, booklet, input log and replay | never Kinetic | BUILD (game- or robot-specific) | many | ARCHITECTURE |
| 63 | `dt` cap and long-gap event in mechanism controllers | `KineticProfile.MAX_DT` 0.1 s cap exists (internal) | INTEGRATE what exists; request G33 | measured `dt` passed (11.1) | 11.1 |
| 64 | Statistical gate and duplicate-frame guard for vision poses | the estimator refuses a repeated capture time as OUT_OF_ORDER; no statistical gate | INTEGRATE the duplicate refusal (Queen Bee passes the real capture time); BUILD the d² and heading gates (request G34) | Queen Bee's source gates (`LOCALIZATION.md`) | 13.2 |
| 65 | Path trail with along-track and cross-track error | `targetPose`, a second pose as the Field widget's compare topic, the `poseError` role | INTEGRATE the display; BUILD the along-track and cross-track numbers (request G35) | `FieldDraw` (`Field/PathRef`, `Path/Error`, practice only); errors logged per Pedro path (`AUTO-PLANNER.md` P10) | 15, 16.6 |
| 66 | Follower tuning constants by follower version | App: the heading constant is FIXED on `main` 71740f7 (ships 1.9.0); the installed v1.8.3 is stale | request G36 (constants by version: PROPOSE) | suggested heading kP checked against Pedro's own tuner until the app in use has 71740f7 | 12 |
| 67 | Motor-curve acceleration limits in planned path times | none | BUILD (request G37) | `TimingModel` fit from logged legs | 16.3 |
| 68 | Pose with its uncertainty | none | BUILD (request G38) | `PoseUncertainty` numbers | 13.4 |
| 69 | Tag layouts that change at run time | none | BUILD (request G39) | `TagMap` per tilt state | 14 |
| 70 | Absorbed-correction read | `correctedThisLoop`, `correctionX/Y/Heading` used; no absorbed-correction read | BUILD (request G40) | `QbLocalizer` infers it (`EST_FOLD_MISSED`) | 13.2 |
| 71 | Several named control maps for one OpMode | none | BUILD (request G41) | `ControlsLabels` | 9 |

## 24. Kinetic cost budget and its tests

| Measure | Match (competition mode on) | Practice | Test |
|---|---|---|---|
| Kinetic calls per loop | at most 60 [est], each one check | about 150 [est] | `KineticMatchCostTest`, `PracticePublishBudgetTest` (both use `KineticPortCounting` plus a call counter around `Publisher`) |
| Time per loop on the hub (p95) | 0.1 ms [est] | 1.5 ms [est] | `QbHubBenchmark` on the hub; `CpuBudgetTest` on the desktop times the hub factor |
| Allocation per loop | 0 bytes from Queen Bee code; Kinetic's `KineticMechanismControl.update` (about 200 B per call, 5 controllers, about 1 KB [est]; `INTEGRATION.md` 1.3) is a named library allowance until QB-BT-22 measures it on the hub | at most 5 KB [est] (the same controllers, Pedro adapter at 10 Hz, pose arrays when they change, `Kinetic.inputs` slices with changes) | `ZeroAllocTest` (allowances ratcheted, `TEST-PLAN.md` 3.6), `PracticeAllocBudgetTest` (ThreadMXBean, the template's `RobotUpdateOrderTest.noAllocationPerLoop` method, `INTEGRATION.md` 4.2 item 9) |
| Kinetic topics in total | none sent | at most 400 [est] | `TopicsTest` (counts the table) |
| `Kinetic.inputs` per slice | nothing | 0.25 ms p95 [est] | `InputsPublishCostTest`, QB-BT-01 |
| `KineticPoseEstimator` (the fusion) | 0.03 ms p95 [est] | same | `CpuBudgetTest` |
| Command tree tick | 0 bytes | 0 bytes | `CommandTickAllocTest` |

If the practice budget fails on the hub, the order of cuts is: slices from 8 to 16; `Field/Odometry` to 5 Hz; drop
`Kinetic.inputs` for groups that a mechanism controller already shows; mechanism views to 5 Hz.

## 25. Gap adapters (the registry)

Every adapter lives in `kinetic/gaps/` (or is named here if its home is elsewhere), is small, and starts with:

```java
// KINETIC-GAP G10: BUILD workaround; remove if Kinetic ships range-sensor drawing (no release planned, request open)
// Replaced by: the API proposed in kinetic-requests.md G10
// Removal test: WallRayDrawingTest (delete with the class)
```

| Gap | Adapter | Size [est] | Removal step |
|---|---|---|---|
| G2, G20 | `gaps/ShotPredictionTopics`: `Shot/Arc3d`, `Shot/ExitPoint`, landing circle, the Shot session note line | 80 lines | Publish through the new role; delete the arrays |
| G3 | `auto/paths/KineticToPedro` (BUILD, headed with the request id) | 200 lines | Use Kinetic's external-follower hook if one ever ships |
| G31 | `auto/paths/PartnerKeepOut`: a `KineticKeepOut.circle` added to a copy of the project per re-plan | 40 lines | Kinetic's dynamic obstacles, if ever planned |
| G32 | `subsystems/WheelSpeedObserver` (not in `kinetic/gaps`; it is a full Queen Bee class) | 120 lines | Forward Kinetic's flywheel estimate if one ships |
| G7 | `opmodes/tuning/QbTurretTuning`: drives the same `KineticMechanismControl` with step and sweep tests on blocks, with its own 0.6 clamp and `KineticTestGuard` (the button rule) | 150 lines | Tune the turret on the Mechanisms page |
| G9 | (dropped in the fix pass: the estimator's own `send()` publishes the fused pose with its role) | 0 lines | none |
| G10 | `gaps/WallRayDrawing`: rays as field lines, 5 Hz | 60 lines | Range-sensor role |
| G12 | `gaps/CandidatesTopics` | 30 lines | Planner role |
| G19 | `gaps/LoopSectionTopics`: section p95 and transaction counts | 50 lines | Kinetic's section timers |
| G23 | The listener half of `TuningShadow` | 20 lines | Loop-boundary apply with sequence numbers |
| G25 | Override count from `TuningShadow` (BUILD: Kinetic says the 1.10.0 settings snapshot does not cover it) | 20 lines | `Kinetic.tuningOverrideCount()`, if Kinetic adopts that PROPOSE |
| 1.9.0 self-check | `gaps/SelfCheckFlags` | 40 lines | Kinetic's self-check page |
| G26 (SOLO-C) | `docs/beta/LIBRARY-OPMODE-SAFETY.md` (a checklist, not code), headed `KINETIC-GAP SOLO-C: remove when the Phase C re-cut lands` (the header `ARCHITECTURE.md` 0 uses) | 1 page | Phase C's runner guard and the team-set power cap are in the pin since de5542d (0.6), so the checklist has no power-cap line; it goes once the drive and mechanism procedures report power and speed to the guard (Kinetic lanes solo-c2a and solo-c2b). Until then it also names a small power for the Device Tester's raw `power` command, which has no cap below 1 |
| G42 | Not built: the pin de5542d carries the public `com.kinetic.KineticTestGuard` (0.6), which Queen Bee's moving OpModes use directly. FieldLab's `FieldLabGuard` is the one built adapter (headed `KINETIC-GAP G42`); swap it for the import and delete it, re-running `FieldLabGuardTest`'s cases against the guard. The plan before de5542d, kept for history: `BetaPrompts` (BUILD as a thin adapter), headed `KINETIC-GAP G42: remove when a pin carries a public KineticTestGuard (request G42)`, with exactly the proposed `KineticTestGuard` signature (27.2): the one stop-and-confirm class for every Queen Bee OpMode that moves hardware outside a match (`QbBeta_*`, `QbShotCalibration`, every `opmodes/tuning/` OpMode, Robot Check's moving steps; FieldLab compiles the same source; `ARCHITECTURE.md` 14.1): the A-to-confirm prompt, the one button rule (27.2), and on floor tests a stall and frozen-localizer stop with Phase C's numbers (power at least 0.3 for 0.75 s with pose speed under 1 in/s; mechanism encoder speed under 2% of max; SOLO-TESTING-SPEC 5) | 80 lines [est] | At the re-pin that carries Phase C, re-check that its buttons and numbers still match Phase C's and remove nothing: Phase C's guards live in Kinetic's test runner and its `Kinetic.tuning.requireHold(true)` only makes Kinetic's own tests require a hold, so nothing in it serves a team OpMode. At the pin that carries a public `com.kinetic.KineticTestGuard` (Kinetic's G42 answer: PROPOSE, Phase C or a 1.10.0 tp library lane), run `BetaPromptsTest` against it, swap the class for the import, and delete it |
| G34 | The statistical (d²) and heading gates inside Queen Bee's vision source gates (a full Queen Bee class, not in `kinetic/gaps`); its `DUPLICATE` check stays too, ahead of the estimator's own OUT_OF_ORDER refusal | 40 lines | Use the estimator's gate if one ships |
| B1 | Not built: the pin de5542d carries `KineticAuto.Options` `defaultAuto` and `defaultAlliance` (0.6). The plan before de5542d, kept for history: an INIT gamepad picker in the KB-55 B1 step, headed `KINETIC-GAP B1: remove when the pin carries KineticAuto.Options defaultAuto and defaultAlliance (1.10.0)` (0.5) | 0 lines | Done at the KB-55 build: set `Options.defaultAuto` and `defaultAlliance` from `QbTuning`'s `BETA_55_DEFAULT_AUTO` and `BETA_55_DEFAULT_ALLIANCE` in both KB-55 OpModes, check them with competition mode on, and delete the picker |

Not adapters (they stay): `AutoSelector` (needed even after G13), `InputLog` and `ReplayHarness` (BUILD), the
desktop sim (BUILD), `GateCrank`, `TagUpdate`, the camera chain and tag solve and `RangeLayer` (BUILD beside the INTEGRATE estimator, 13).

## 26. Requests, bugs, and ideas for Kinetic

The full, generic text (use case, proposed API, priority, temporary adapter) is in `kinetic-requests.md`. Kinetic's
FINAL verdicts, target releases, and what Queen Bee does meanwhile are in its "Kinetic's answers" section (from
`REQUESTS.md`, 2026-12-12); 0.5 lists what they changed here. Summary:

| Id | Short name | Priority | Queen Bee adapter |
|---|---|---|---|
| G1 | Public desktop host for a team's own sim, with a truth-pose role | P2 | `KineticSimHost` (internal SPI), `Field/Truth`, and WPILOG per sim run |
| G2 | Robot-published shot prediction and moving POIs | P2 | `ShotPredictionTopics` |
| G3 | External follower for KineticAuto, `followPath(KineticPath)` | P2 | `KineticToPedro` |
| G4 | Tag a release with inputs and robot POIs | Answered (POIs ship 1.9.0, inputs 1.10.0; the pin has both now) | the pin |
| G5 | Moving camera pose per frame | P2 | `TagUpdate` math |
| G6 | Two game pieces in shooter tools | P2 | note field |
| G7 | Position mechanism on continuous servos with an external encoder | P2 | `QbTurretTuning` |
| G8 | Indexer mechanism type | P3 | rollers and servo positions |
| G9 | Public pose call with a role | P3 (not needed by Queen Bee; kept open for teams with their own fusion) | none (adapter dropped) |
| G10 | Range sensors on the Field widget | P2 | `WallRayDrawing` |
| G11 | On-robot log in competition mode, listed afterward | P3 | `InputLog` |
| G12 | Planner candidates view | P3 | `CandidatesTopics` |
| G13 | Competition-safe auto selection | P1 (delivered in de5542d: the INIT picker and the defaults, 0.6) | `AutoSelector` (Queen Bee's own modes) |
| G14 | Docs: current Team Update | P3 | none |
| G15 | Public sim plant kit | P3 | own plants |
| G16 | Read, decide, write order in the template | P3 | own order |
| G17 | `KineticAuto.start` with an external drive | P3 (folded into G3) | not used |
| G18 | Public access to the loaded auto's paths | P3 (folded into G3) | own reader |
| G19 | Loop section timers and transaction counts | P2 | `LoopSectionTopics` |
| G20 | Shot session: predicted miss and piece type fields | P2 | note field |
| G21 | Pathfinder with a reusable grid (no allocation per call) | P2 | live calls one per request; allocation counted |
| G22 | Thread-safety statement for the planning classes | P1 (docs; Kinetic's statement is usable now; Javadoc, docs row, and test PROPOSE for 1.10.0) | Kinetic's statement; the two-thread JUnit test as a re-pin check |
| G23 | Tunable changes applied at a loop boundary with a sequence number | P2 | `TuningShadow` |
| G24 | Config hash on saved tuning | P2 | description tag, red list |
| G25 | Public override count and snapshot | P2 | own count |
| G26 | Safety guards for library OpModes that move hardware | P1; mostly delivered in de5542d (runner guard, `Kinetic.tuning.maxPower`, `requireHold`; the stall stop waits for the procedures to report power and speed, 0.6) | checklist (25), without its power-cap line |
| G27 | Pure parse of `robot3d.json` for desktop tests | P3; may close with 1.9.0's POI export to code | small JSON reader |
| G28 | Allocation-free pose publishing | P3 (BUG-CONFIRMED, next library lane) | `KineticOdometry` handles; never `Kinetic.pose` |
| G29 | Library build id and copy manifest | Answered (`kinetic.pin` and the tree hash, `INTEGRATION.md` 2.4 and 2.5) | `kinetic.pin` |
| G30 | Goal velocity input for tracking position controllers | P2 | field-lock feedforward outside |
| G31 | Partner and dynamic obstacles with time windows in the pathfinder (was AP-1) | P2 | `PartnerKeepOut`, `LegGraph` |
| G32 | Model-based flywheel speed estimate for low-count encoders (was NEW-1), and a statistical settle test in the flywheel Measure steps (CHAMPIONSHIP-CODE 10 K16) | P3 | `WheelSpeedObserver` |
| G33 | Configurable `dt` cap and a long-gap event in mechanism controllers (new; CHAMPIONSHIP-CODE 10 K9) | P3 | measured `dt` passed; Queen Bee's own `DtGuard` elsewhere |
| G34 | Statistical gate, duplicate-frame guard, and innovation output in the pose estimator (new; SIMULATORS 12 #22, CHAMPIONSHIP-CODE 10 K8) | P2 | Queen Bee's source gates |
| G35 | Actual-versus-reference path trail with along-track and cross-track error (new; CHAMPIONSHIP-CODE 10 K4) | P2 | logged errors |
| G36 | Follower tuning constants tracked by follower version, the Pedro heading constant (new; SIMULATORS 12 #13; Kinetic's triage K12-13 confirms the stale 18.25 against Pedro's 12) | P1 | compare the suggested heading gain with Pedro's own tuner (12) |
| G37 | Motor-curve acceleration limits in the trajectory generator (new; SIMULATORS 12 #6) | P3 | `TimingModel` fit |
| G38 | A pose with its uncertainty, drawn as an ellipse (new; was `LOCALIZATION.md` L-R1) | P2 | `PoseUncertainty` numbers |
| G39 | Tag layouts that change at run time (new; was L-R4) | P3 | `TagMap` per tilt state |
| G40 | Read of the correction the estimator absorbed, with a "found none" flag (new; was L-R5) | P3 | `QbLocalizer`'s inference (`EST_FOLD_MISSED`) |
| G41 | Several named control maps shown for one OpMode (new) | P3 | `ControlsLabels` re-publish |
| G42 | Test guard for a team's own OpModes: prompt, A to confirm, stop buttons, stall stop, power cap (new) | P1 (delivered in de5542d: `KineticTestGuard`, 0.6) | none in Queen Bee; FieldLab's `FieldLabGuard` until its swap |
| K8 | Answer to "a small test-only field app" (`INTEGRATION.md` 5 asked what it meant): a separate robot-side app of measurement OpModes; from Kinetic only Test Day cards plus recordings | P3 | FieldLab |
| B1 | Choosers return defaults in competition mode, so the template's auto runs the first auto for the default alliance (BUG-CONFIRMED; delivered in de5542d: `KineticAuto.Options` `defaultAuto` and `defaultAlliance`, 0.6) | P1 | `AutoSelector` in matches; KB-55 sets the defaults (no picker adapter) |
| B2 | Version string cannot tell copies apart | Answered (by design: VERSION moves only at a release; use the tree hash, `INTEGRATION.md` 2.2) | `kinetic.pin` |
| B3 | Template commit message names a different commit than the copy | P3 | none |
| B4 | Docs cite an old Team Update | P3 | none |
| B5 | `Kinetic.pose` allocates per call; odometry handle per change | P3 (BUG-CONFIRMED) | never `Kinetic.pose` |
| B6 | `TunableListener` thread not documented; two Javadocs disagree on which changes call it | P3 | `TuningShadow` diff |
| F1 to F16 | Patterns from FRC practice (named reject reasons, readiness gates, input replay, loop budgets, self-test steps, clearance corridors, multi-turn turret, shoot-on-the-move helper, driver frame, filtered goal points, round-robin health checks, control modes with a manual mode, CI template, docs patterns, direction hints on tunables, build provenance) | P3 | none needed |

Ids are stable. None was deleted in the 2026-12-12 passes; G38 to G42 came from the second reconciliation (0.4), and
L-R6 (a per-mode heading limit and NEES and innovation plots) was folded into G34; closed or answered: G4, G29, B2, K1, K2, K5; withdrawn: K7
(it asked about the dropped G9 adapter); WAIT: G26 (Phase C, PLANNED; only the power cap, PROPOSE,
left open); G25 is BUILD since Kinetic's answer (0.5). Research items merged into existing requests instead of new ids: SIMULATORS 12 #1 and #2 into G1, #3
into G2, #14 and #28 into G15, #18 into G19, #24 into G10, #25 into G5; CHAMPIONSHIP-CODE 10 K1 into F2, K3 into G11,
K5 and K6 into G20 (with K5, K6, and SIMULATORS #31 also listed as use cases on G2 and G20), K11 into G13, K16
into G32. The rest of both lists (SIMULATORS 12 now has 37 items) are not filed,
because Queen Bee does not need them (`kinetic-requests.md`, "Research items not filed"). Tests T1 to T12 are there
too: T11 is QB-BT-22 and T12 is the one-person checks of 27.7.

**Kinetic's triage of the simulator report** (`SIM-TAKEAWAYS-TRIAGE.md`) recommends work on G1, G2, G5, G10, G15,
G19, G34, G36, and G37 (section 0.3). Each recommendation waits for the user's plan amendment, so these requests stay
open and their tags in 0.1 do not change until a plan item names them.

## 27. Beta testing for Kinetic (Queen Bee is the beta robot)

### 27.1 Scope and gate

The user: Queen Bee is the beta test robot for every Kinetic feature that needs real-robot, on-field, or
robot-connected testing, on the pre-release pin. Kinetic's `BETA-TESTS.md` is now FINAL; its KB tests are the
authority. The `QB-BT-nn` cases below were written before it and are kept as Queen Bee's extra repro detail; each one
now names its KB id (map in 0.1), and where Kinetic's KB steps and a QB-BT step differ, Kinetic's steps win.

**When:** tests need Queen Bee's own Control Hub with the Queen Bee app. The user's rule keeps the Queen Bee app off the
team's StarterBot hub, so tier A (hub only) tests start when Queen Bee's own hub exists (possibly before the robot
is built) [VERIFY with the user, 29 item 1], and the rest at M9. Every hub session starts with the user's OK
(`BETA-TESTS.md` 1.2 rule 1). No KB test runs on the StarterBot: the user's rule allows only
robot-agnostic field measurements there, and those are Queen Bee's own FieldLab cards (`TEST-PLAN.md` 8), not Kinetic
beta tests.

### 27.2 Hooks in the code

- `opmodes/beta/QbBeta_<nn>_<Name>`: one OpMode per test that needs robot code, Driver Station group `QB Beta`,
  `@TeleOp` only, never `@Autonomous`, never a match OpMode.
- `kinetic/beta/BetaGuard`:

```java
public enum Tier { HUB_ONLY, ON_BLOCKS, ON_FLOOR, ON_FIELD }
public final class BetaGuard {
    /** In init(): refuses unless every rule passes; shows each step on the Driver Station. */
    public static BetaGuard begin(String testId, Tier tier, boolean kineticDriven, ButtonSet exempt, Telemetry ds);
    /** In init_loop(): true once the person confirmed every prompt with A (BetaPrompts.confirmed). */
    public boolean confirmed(Gamepad g1, Gamepad g2);
    /** Every loop: clamps every motor and servo power through the CachedMotor and CachedCrServo global clamp. */
    public double clamp(double power);            // |power| <= 0.6 (StarterBot Robot Check rule)
    /** Every loop: true means stop now: BetaPrompts.mustStop (X, B, or BACK on either gamepad; any other button not in
     *  the exempt set; the time limit; a stall or frozen localizer with Phase C's numbers) or MATCH_LOCK on.
     *  speed: pose speed in in/s on ON_FLOOR and ON_FIELD tests; a mechanism's encoder speed as a fraction of its
     *  maximum on ON_BLOCKS tests. */
    public boolean mustStop(Gamepad g1, Gamepad g2, double appliedPower, double speed);
}
```

  `BetaPrompts` is the thin G42 adapter (section 25). Kinetic's answer to G42 proposes a public
  `com.kinetic.KineticTestGuard` and asks the team's class to keep exactly its signature, so it can be swapped for the
  import; `BetaPrompts` does, with only its class name different:

```java
// KINETIC-GAP G42: remove when a pin carries a public KineticTestGuard (request G42)
// Replaced by: com.kinetic.KineticTestGuard (proposed in REQUESTS.md G42)
// Removal test: BetaPromptsTest, run against the import first
public final class BetaPrompts {
    public enum Tier { HUB_ONLY, BLOCKS, FLOOR, FIELD }   // [VERIFY the names against Kinetic's class when it ships]
    public static BetaPrompts begin(String name, Tier tier);
    public BetaPrompts exemptKeys(Button... keys);        // the OpMode's own keys; never X, B, or BACK
    public BetaPrompts maxPower(double max);              // shared with G26's cap; BetaGuard passes 0.6
    public BetaPrompts timeLimitS(double seconds);
    public boolean confirmed(Gamepad g1, Gamepad g2);     // init_loop()
    public boolean mustStop(Gamepad g1, Gamepad g2, double power, double speed);   // loop(); allocation-free
}
```

  Like the proposed class, `BetaPrompts.begin` refuses in competition mode. That refusal also reaches Robot Check's
  moving steps, which can run at an event while the Driver Station flag file keeps competition mode on (19 item 6),
  so there they would be refused. [VERIFY with the user] (README 6.3, BP1); default: Robot Check runs its moving
  steps in the pit before the pre-event flag step, and only its static steps at the event (`TEST-PLAN.md` D3). The pads it reads are the same objects
  the read phase copies into the logged `GamepadInputs`, so a beta run still replays. `BetaGuard` stays Queen Bee's
  own (the 0.6 clamp, the `MATCH_LOCK` refusal, the Driver Station lines, and `BetaLog`) and is not removed with
  `BetaPrompts`.

  `ButtonSet` is a preallocated bit set built once in `init()`. The prompts, the button rule, and the stall and
  frozen-localizer stop live in `kinetic/gaps/BetaPrompts` (a thin adapter for request G42, headed `KINETIC-GAP G42`, section 25;
  `ARCHITECTURE.md` 14.1), with Phase C's numbers: power at least 0.3 for 0.75 s
  with pose speed under 1 in/s, or a mechanism's encoder speed under 2% of its maximum (SOLO-TESTING-SPEC 5). Queen
  Bee's drive has no encoders, so the floor check uses the Pinpoint pose speed, which is exactly the
  frozen-localizer case Phase C adds.

  Prompts: tier ON_BLOCKS "Robot on blocks, wheels off the floor? (A)"; ON_FLOOR and ON_FIELD "Floor test: is the user
  present and the area clear? (A)"; `kineticDriven` "Kinetic session told before this Kinetic-driven motion? (A)".
  Refusals: `MATCH_LOCK` on; competition mode on (a match setup); a HUB_ONLY test asks for any power. KB-55's B1
  step (`QbBeta_55_B1Check`, 0.5) is tier A and moves nothing, so it needs no `BetaGuard` (`TEST-PLAN.md` 9.1):
  it turns competition mode on by its own code request only to read the choosers, configures `KineticAuto` with no
  drivetrain, and writes no output. Its picker keys work in INIT only: D-pad up and down step the autos, D-pad left
  sets Red, D-pad right sets Blue (Kinetic's G13 sketch uses X and B, which the button rule below keeps as stops). Every motion test
  has a time limit (30 s default [est]). The `Tier` values are `BETA-TESTS.md`'s tiers A to D in order.
- **Who uses what.** `BetaPrompts` serves every Queen Bee OpMode that moves hardware outside a match: the `QbBeta_*`
  OpModes, `QbShotCalibration`, every `opmodes/tuning/` OpMode, and Robot Check's moving steps; FieldLab compiles the
  same source file. `BetaGuard` (the 0.6 clamp, `MATCH_LOCK` refusal, time limit, plus `BetaPrompts`) wraps only the
  `QbBeta_*` OpModes and the KB runs in `QbShotCalibration`. Kinetic's library OpModes (Mechanism Tuning, Drive
  Tuning, Device Tester) are never wrapped: they get Kinetic's own guards (today's robot-side guards; Phase A in the
  app when it ships, planned and not built yet; Phase C on the robot if it ships, SOLO-TESTING-SPEC 2 and 5) plus the
  `LIBRARY-OPMODE-SAFETY` checklist, and no 0.6 clamp.
- **The one button rule** (`ARCHITECTURE.md` 14.1; each OpMode's own keys in `PORT-MAP.md` 6.5): in INIT, **A**
  confirms each prompt. During a run, **X**, **B**, and **BACK** on either gamepad always stop every output the same
  loop. Any other button also stops unless it is one of the OpMode's declared keys (its exempt set); A is in every
  exempt set and never stops. A `QbBeta_*` OpMode declares no keys besides A, so every other button stops there, LB or
  RB alone included. LB+RB together has no meaning and never starts anything (it is Kinetic's gamepad-remote start
  chord on Kinetic's pages, SOLO-TESTING-SPEC 2.7). No exempt set holds X, B, or BACK. X matches Phase A's remote
  stop and B and BACK Phase C's, so a person learns one set.
- **The removal rule.** Phase C (not built; its timing is the user's decision D6) puts its guards in Kinetic's own
  test runner and its gamepad feedback in the internal `core`; its `Kinetic.tuning.requireHold(true)` only makes
  Kinetic's own tests require a hold, so it gives nothing to a team's own OpMode. At the `lib/qb-prerelease` re-cut
  that carries Phase C (`ARCHITECTURE.md` 0), Queen Bee re-checks that `BetaPrompts`' buttons and numbers still match
  Phase C's and removes nothing. `BetaPrompts` goes when a pin carries a public `KineticTestGuard` (Kinetic's answer
  to G42: PROPOSE, M, in Phase C on train-solo or a 1.10.0 tp library lane); it is swapped for the import after
  `BetaPromptsTest` passes against it.
- `kinetic/beta/BetaLog`: writes the run record (test id, pin commit, Queen Bee build hash, date, tier, measured numbers,
  pass or fail, notes) to the input log and to `/sdcard/FIRST/queenbee/beta/<id>_<date>.json`, marks the start and end
  with `Kinetic.mark`, and shows a one-line summary the team copies into `docs/kinetic-beta-results.md`.
- `BetaGuardTest`: every prompt, the clamp, the exempt set (X, B, and BACK always stop; a declared key does not; A
  never stops; LB+RB starts nothing), the refusal under `MATCH_LOCK`, and that no class in `opmodes/beta` is
  `@Autonomous`. `BetaPromptsTest` checks the same button rule for an OpMode without `BetaGuard`.

### 27.3 Procedure and safety (firm, from the user)

1. Anything that moves runs **on blocks** unless the test needs the floor.
2. **The user is present** for any motion.
3. **Nothing runs during a match** (R704, R904): never at an event's competition time; `MATCH_LOCK` builds refuse
   every beta OpMode.
4. **The Kinetic session drives only the Kinetic app, never the Driver Station, and never starts motion**
   (`BETA-TESTS.md` 1.2 rule 5): motion clicks on Kinetic pages are made by the user, or by the Queen Bee session with
   the user present, never by a Kinetic session. Every Kinetic-driven motion runs inside an OpMode a person started on
   the Driver Station (a Queen Bee beta OpMode or Kinetic's own library OpMode).
5. **Message the Kinetic session before any Kinetic-driven test that moves a motor or servo** (Mechanism Tuning, Drive
   Tuning, Device Tester motor or servo commands, QB-BT-09 to QB-BT-15).
6. Kinetic's library OpModes are not under `BetaGuard`, so before each one the team reads the Test Day checklist
   `docs/beta/LIBRARY-OPMODE-SAFETY.md`: blocks or floor, the user present, the Kinetic session told, a hand on the
   Driver Station stop, and the mechanism's hard stops checked by hand first. This checklist, headed
   `KINETIC-GAP SOLO-C`, is the thin adapter for request G26 (25) until Kinetic's one-person testing Phase C
   (PLANNED on train-solo) puts robot-side guards in those OpModes. The Device Tester's raw `power` command has no
   cap below 1 (Kinetic's answer to G26), so for KB-23 and KB-27 the checklist sets a small power (0.2 or less
   [TUNE]) before each output is commanded.
7. **Never stall a motor or cause a brownout on purpose** (`BETA-TESTS.md` 1.2 rule 6). Game pieces are loaded only
   for the tests that fire into a net (KB-26, KB-53), with the launch path and the net area clear of people (rule 2).
   Third-party jars and downloads need the user's OK each time (rule 7).
8. A failed safety step ends the test; the result is BLOCKED with the reason (`BETA-TESTS.md` 1.3).

### 27.4 Recording and reporting

- `docs/kinetic-beta-results.md`: one entry per run in the `BETA-TESTS.md` 1.3 format: a `### KB-nn, run n` heading,
  then the Kinetic library commit and tree (7128e3c, tree 7eaa9c5, or the newer pin), the app (installed version, or
  a dev build's commit and branch), the date, the tier, PASS, FAIL (with the exact message or value), or BLOCKED (with
  the missing piece), observations with measured numbers and units, battery volts at the start of every B, C, or D
  run, and the log, recording, or video file names. Queen Bee's extra repro detail (`BetaLog`'s summary, the Queen Bee
  build hash) goes under Observations. Runs are named "run 1", "run 2", "practice round 3": no event names, match
  numbers, team numbers, or people's names (`BETA-TESTS.md` 1.3). Measured values are allowed there; anything sent to
  Kinetic as a request uses round numbers.
- To the Kinetic session: a short report per finding with generic wording and round numbers (for example "a 4-motor
  drive at about 50 Hz" rather than robot names or exact counts), the pin commit, steps, expected, actual, and logs on
  request. Bugs get the next B number in `kinetic-requests.md`.

### 27.5 The test cases

Changed 2026-12-11: Kinetic is redesigning its pages, and Queen Bee must not depend on today's page steps. So each case
below names only the KB id, the goal, the preconditions, the safety, and the numbers to record. **The steps are
Kinetic's, in its `BETA-TESTS.md`** (which Kinetic revises); the KB test's own pass line wins. Tiers: A hub only
(nothing moves, except the motion steps of KB-11 and KB-48, which run on blocks with the user present and are
skipped on a bare hub; Kinetic fixed its tier A header to say so, B7), B on blocks, C on the floor, D on a field. Record the battery volts at the start of every B, C, or D
run. Every B, C, and D run: the user present, never with `MATCH_LOCK`, and the Kinetic session messaged before any
Kinetic-driven motion (27.3). Runs in the `QbBeta_*` OpModes and `QbShotCalibration` are under `BetaGuard` (0.6 clamp,
the button rule of 27.2); runs in Kinetic's own OpModes are not wrapped (Kinetic's guards and the checklist of 27.3
item 6, no 0.6 clamp).

| Case | KB | Goal | Tier and preconditions | Safety | Numbers to record |
|---|---|---|---|---|---|
| QB-BT-01 | KB-45 | Inputs publishing cost on a hub | A | none (nothing moves) | p50, p95, max per call; bytes allocated; unchanged, changed, competition mode |
| QB-BT-02 | KB-11 | Competition mode really stops the server | A; laptop connected; its motion step (a mechanism or device test running when competition mode turns on) on blocks, skipped on a bare hub (B7) | the user present for the motion step, and the `LIBRARY-OPMODE-SAFETY` checklist (27.3 item 6) | drop time; port 5810 state; Queen Bee's INIT line |
| QB-BT-03 | none (T3; Kinetic adds a KB row) | Tunables round trip and logging | A; `QbTeleOp` running | none | loop index of the logged change; listener thread (expected: a Kinetic server thread, never the OpMode thread, B6); saved value after restart, and no listener call for it at registration |
| QB-BT-04 | KB-13 | Robot POIs from APK and storage | A; pin includes r3d | none | which copy wins in each order; same in competition mode |
| QB-BT-05 | KB-05 | Device Tester sensor watch on Queen Bee's sensor kinds | A; pin includes dg | none | which kinds report; watch limit; expiry time |
| QB-BT-06 | KB-02 | Loop time agreement | A | none | Kinetic loop ms vs `LoopTimer` p50 and p95 |
| QB-BT-07 | KB-46 | Battery and hub topics | A; meter on the battery | none | three voltages |
| QB-BT-08 | KB-29, KB-12 | WPILOG round trip | KB-29: B; KB-12: A; plus the desktop `WpilogKineticOpenCheck` | none beyond B | pose round-trip error; marks present |
| QB-BT-09 | KB-26, KB-53 | Flywheel model fit (KB-53's shot-detection and live `SHOT_TABLE` part runs in `QbShotCalibration` under `BetaGuard`; the Flywheel tuner part in Kinetic's OpMode) | B; shooter guard on, no ball unless the user allows a hand feed (29 item 4) | Kinetic-driven for the tuner; user at the stop | kS, kV, kA; R squared; suggested at-speed band; time to band |
| QB-BT-10 | KB-50, KB-24 | Lift model fit | B; shovel stowed, turret in its clearance band | Kinetic-driven; user's hand at the stop | kS, kG, kV, kA; overshoot; soft-limit margin |
| QB-BT-11 | KB-50, KB-24 | Servo positions with feedback | B | Kinetic-driven | feedback voltage vs angle fit; stored positions |
| QB-BT-12 | KB-50 | Turret control (not `continuous()`, soft limits -190 to 190) | B | Kinetic-driven; user's hand at the stop | rise time, overshoot, steady error |
| QB-BT-13 | KB-23, KB-27 | Device Tester outputs | B | Kinetic-driven; the raw `power` command has no cap below 1, so the checklist's small power is set first (27.3 item 6) | the tester's power limit (evidence for G26) |
| QB-BT-14 | KB-30, KB-31 | Drive tuning with the Pedro 3 follower | C; clear area up to 96 by 96 in (`BETA-TESTS.md` tier C) | Kinetic-driven; user present with the Driver Hub STOP in hand: with no drive encoders, Kinetic's Phase A frozen-pose watchdog cannot guard these runs (12) | suggested values; validation end error; full-power strafe coast distance and whether it trips the geofence (KB-30); the page's suggested heading kP beside the value from Pedro's own quickstart tuner (evidence for G36; on the installed v1.8.3 expect about 2.31 times Pedro's value, on an app built from `main` 71740f7 or later a match, T7; record the app build; the page's value is not written to code until they agree) |
| QB-BT-15 | KB-56 | Pedro adapter rate and cost | C | user present | allocation per loop; loop p95 at every loop vs 10 Hz |
| QB-BT-16 | KB-41 (KB-08 separately, tier A) | Pose estimator with turret-corrected vision: SHADOW, then APPLY (LOC-B1, the last step of the APPLY gate). KB-08 is a different test: the loop cost of a per-loop Limelight `updateRobotOrientation` POST, measured with and without it, nothing moving (`BETA-TESTS.md` 2, tier A; `ARCHITECTURE.md` 16.1 step 8) | KB-41: D at 0.5 m/s; KB-08: A | user present | static error at 3 measured spots; decision counts; correction trace after each fold in APPLY; KB-08: loop p50 and p95 with and without the POST |
| QB-BT-17 | KB-43, KB-44 | Vision page (Limelight card, pipeline Switch and restore, Capture snapshot, Camera widget overlays) and camera video in recordings | A (nothing moves), practice only | none | latency and capture age vs the Limelight's own; video in step with the recording. **Later extra, offered to Kinetic (WAIT 1.9.0):** the color tuner needs a `train-tpl` dev build until 1.9.0 and works only on a camera with a stream, such as the Limelight; the front webcam has no stream in the app (the MJPEG bridge is held), so the webcam's ball-color thresholds cannot be tuned there. `BETA-TESTS.md` 4 lists the color tuner as not Queen Bee's; the extra is offered only if the Kinetic session wants it |
| QB-BT-18 | KB-55 | Kinetic's own auto runner on the real robot: alliance and auto choosers in INIT, an auto driven by Kinetic's holonomic controller (not Pedro), Send to robot and a new auto on the next INIT, live `Auto/Controller/*` gains, and a `pathfindTo` that reaches its goal. **B1 step** (`QbBeta_55_B1Check`, tier A, INIT only, nothing moves; 0.5): with competition mode on by code request, the choosers' values (expected with the bug: the first auto and the project's default alliance), then the gamepad picker's `load` and `setAlliance` (expected: the picked auto and alliance stick) | C; `opmodes/beta/QbBeta_55_AutoRunner` (with `QbBeta_55_B1Check`, the only places any `KineticAuto` call runs; no Pedro follower built). The runner runs with competition mode **off** (T9, B1) and calls `KineticAuto.reset()` first | `BetaGuard` for the runner; user present | choosers' values; end error at each goal; which `.kauto` copy loads; collision warnings vs `buildLegs`; for the B1 step, the values before and after the picker. At the pin with the 1.10.0 fix: the defaults from `QbTuning` returned with competition mode on |
| QB-BT-19 | KB-57, KB-60 | Practice Match counts | KB-57: C; KB-60: D | user present | chip counts vs a person counting |
| QB-BT-20 | KB-51, KB-06 | Robot Check in Test Day | KB-51: B; KB-06: A | as each step says | step ids and order match; export complete |
| QB-BT-21 | KB-59, KB-13 | 3D field with the robot model | KB-59: D (`QbShotCalibration`, shots inside about 120 in); KB-13: A; 1.9.0 app pages | user present; `BetaGuard` for the shots | component error; shot arc differences (evidence for G2) |
| QB-BT-22 | none (`INTEGRATION.md` 4.2 item 4) | `KineticMechanismControl.update` allocation and cost on a hub | A with outputs not written, or B | none beyond B | bytes per call and p95 time per call, practice and competition mode, for the five controllers (24) |

### 27.6 Re-test on every re-pin

| Kinetic area changed in the new commit | Re-run |
|---|---|
| Topics, inputs, competition mode | KB-45, KB-11, KB-02 (old QB-BT-01, 02, 06) |
| Tunables | QB-BT-03 (Queen Bee's own) |
| r3d | KB-13, KB-59 (old QB-BT-04, 21) |
| dg (Device Tester, watch) | KB-05, KB-23 (old QB-BT-05, 13) |
| Mechanism control, Mechanisms page | KB-50, KB-24, KB-26, KB-53's Flywheel tuner part (old QB-BT-09 to 12) |
| Shooter page, Shot session | KB-53's shot-detection part and KB-58 (`QbShotCalibration`) |
| Drive tuning, adapters | KB-30, KB-31, KB-56 (old QB-BT-14, 15) |
| Vision, estimator | KB-41, KB-08, KB-43, KB-39, KB-40 (old QB-BT-16, 17) |
| Field drawing (`targetPose`, outline) | KB-36 |
| 3D Field page, tag data | KB-38, KB-59 |
| `KineticCommands` (Ivy wrappers) | KB-35 |
| Auto Builder, project files, practice | KB-55, KB-57, KB-60 (old QB-BT-18, 19) |
| Logs, WPILOG | KB-29, KB-12 (old QB-BT-08) |
| `KineticCore` SPI (sim host) | `KineticSimHostSmokeTest` |
| Mechanism control | QB-BT-22 |
| One-person testing (Phase A in the app, or Phase C in the library) | SOLO-1 to SOLO-11 (27.7), and the `BetaPrompts` button and number check of 27.2 |

Kinetic will revise the KB steps that name today's test and tuning pages once the one-person redesign lands, and
message Queen Bee (`BETA-TESTS.md` status line). On that message, re-read each revised KB row before its next run;
Queen Bee's cases above need no change, because they name only goals.

### 27.7 One-person testing checks (SOLO-TESTING-SPEC 13)

Kinetic's one-person spec lists real-robot checks for the beta robot, run with the installed app and the pinned
library after Phase A integrates. Queen Bee runs them like KB tests (same safety, same result format, headings
`SOLO-n, run n`), keeping the robot's name out of anything sent to Kinetic (the spec's own rule):

| Check | Spec item | Tier | Queen Bee note |
|---|---|---|---|
| SOLO-1 Every stop input over real Wi-Fi (keys, click, STOP, blur, minimize, lid close, display sleep, page leave, Driver Station STOP, laptop Wi-Fi pulled) | 13 item 1 | B | Record whether display sleep stops the run or it ends at its cap |
| SOLO-2 Push tests alone (`stillS` 4 s, tape value, short-push prompt, readable from 3 m) | 13 item 2 | C | Pinpoint pushes |
| SOLO-3 Frozen-pose watchdog | 13 item 3 | B, then C | **Queen Bee is the "no drive encoders" case**: record that the watchdog cannot run on a Pedro follower run here, and confirm the run is still bounded by its cap and stops (evidence for Phase C's robot-side frozen-localizer stop) |
| SOLO-4 Budgets end DONE at the cap with results kept | 13 item 4 | C | Pedro 3 profile tests only |
| SOLO-5 Pedro 2.x hold loops with the 0.5 cap | 13 item 5 | none | Not Queen Bee's (Pedro 3); listed as not run |
| SOLO-6 Gamepad remote start and stop, stale stop, virtual pad refused | 13 item 6 | B | Gamepads registered on the Driver Station |
| SOLO-7 LOCALIZATION from the gamepad | 13 item 7 | C | |
| SOLO-8 Mechanisms: Measure automatically, Burst fed by hand (walk-up), Mark in 5 s on the lift, JOG still a hold | 13 item 8 | B | Burst by hand only with the user's OK (29 item 4) |
| SOLO-9 Vision and Shooter timed starts; Autonomous start in 5 s with its forced STOP | 13 item 9 | B, D | |
| SOLO-10 Tones and the run view readable at about 3 m | 13 item 10 | A | |
| SOLO-11 Mechanism full power asks once per session | 13 item 11 | B | Flywheel MAX_SPEED |

## 28. Conventions

1. **Only the public API.** `com.kinetic`, `com.kinetic.auto`, `com.kinetic.adapt`; `com.kinetic.ftc` only through its
   OpModes; never `com.kinetic.core`, except the desktop-only `sim/KineticSimHost` (section 20).
2. **Never edit the copy.** A needed change is a request in `kinetic-requests.md`; the manifest test enforces it.
3. **Nothing Queen Bee in Kinetic.** Requests are generic, with round example numbers; no team number, robot name, or
   exact robot value. Nobody writes into the other session's repos.
4. **One thread, one clock, logged inputs** (section 4).
5. **Roles from `KineticRoles` constants**, never string literals. Topic names from `Topics` only.
6. **Tunables:** `public static`, non-final, one per line, plain literal, label, units, range, step, and a description
   that says which way to move it; marks MEASURE, VERIFY, TUNE, FIXED, ADD in comments (the user's FRC set).
7. **Adapters** are in `kinetic/gaps`, headed `KINETIC-GAP <id>`, registered in section 25, and deleted when their
   release lands.
8. **Every Kinetic fact in docs** carries its source (read in code, beta test, or INTEGRATION.md once final).
9. **Units:** SI inside Queen Bee; inches and radians at the Kinetic boundary for poses; display units in topic names.
10. **Safety first in beta work** (section 27.3); results with raw numbers only in `kinetic-beta-results.md`.
11. **Style:** American English, Oxford comma, plain words, no em dashes; commit style per the user's rule (CAPS
    keyword, short, grouped, no trailer).

## 29. Open items

For the user:
1. May the tier A (hub only) KB tests run on Queen Bee's own Control Hub before the robot is built (no Queen Bee app
   on the team hub either way)? Recommended: yes. Most tier A steps move nothing, but KB-11 (a mechanism or device
   test while competition mode turns on) and KB-48 (the Basic Device Tester on each device) move motors and servos in
   some steps, so those steps run on blocks with the user present, and are skipped on a bare hub (Kinetic fixed its
   tier A header to say this, B7).
2. FieldLab on the StarterBot (ARCHITECTURE decision 10) covers only Queen Bee's robot-agnostic field measurements,
   never a KB test. Is that the right line? Recommended: yes.
3. Match builds turn Kinetic's competition mode on in `init()`; only `QbTeleOp.stop()` or the pit OpMode clears it, never
   `QbAuto.stop()`, and the event checklist requires the Driver Station flag file (section 19). Recommended and the
   default: yes (R704). The alternative is that `AutoSelector` refuses to arm while it is off.
4. KB-26 (old QB-BT-09): may one ball be fed by hand during the burst test on blocks, firing into a net? Kinetic's
   rules allow game pieces for KB-26 and KB-53 with the launch path and net area clear of people (`BETA-TESTS.md` 1.2
   rule 2), and the one-person design makes a hand-fed Burst a walk-up start that needs a reachable stop
   (SOLO-TESTING-SPEC 2.2). Recommended: yes, only with the user's hand at the Driver Hub stop and safety glasses on.
5. KB-58 and KB-59 fire real shots in `QbShotCalibration` under `BetaGuard`, whose 0.6 clamp caps the flywheel at
   about 120 in of range (`SHOT-PHYSICS.md` 22 open item 6). May the flywheel alone run above the clamp in a KB test,
   firing only into a net or a CELL with the path clear? Default: no, so those tests stay inside about 120 in.

For the Kinetic session (generic wording in `kinetic-requests.md`, section Questions). Answered by the final files:
K1 (the copy command, `INTEGRATION.md` 2.4; r3d and dg are in 7128e3c), K2 (the installed app for shipped features, or
a dev build from the train that matches the library copy for anything not shipped, with the app's commit recorded,
`BETA-TESTS.md` 1.1), and K5 (releases, `ROADMAP.md` 1 and 4; G31 to G37 have no plan item). Withdrawn: K7 (the G9
adapter it asked about is dropped). The rest were answered in `REQUESTS.md` (2026-12-12, 0.5):
- K3. Answered in `REQUESTS.md` (0.5): the planning classes are safe off the OpMode thread (G22), and
  `TunableListener` runs on a Kinetic server thread, never the OpMode thread (B6).
- K4. Allocation of command trees per tick: read in the pinned source as nothing per tick and a little per start
  (17.1). Kinetic agrees (foreign commands share their argument arrays) but it is not yet a documented promise (a docs
  row is PROPOSE), so `CommandTickAllocTest` re-checks it at every re-pin. KB-45 measures `Kinetic.inputs` on a hub; QB-BT-22 the
  controllers.
- K6. Answered in `REQUESTS.md`: by builder type in the TeamCode sources, and a factory string the page suggests (12).
- K8. Answered: what FieldLab must not touch (never hand-write `tunables.json` or `server.json`, keep file times on
  restore, restore the flag file exactly); applied in `TEST-PLAN.md` 8.2.

## 30. Changes needed in `ARCHITECTURE.md` (not made here)

**Resolved 2026-12-11.** Every item below is applied or rejected in `ARCHITECTURE.md` 25 (the merge ledger). Items 6
and 13 were superseded earlier (the pin is 7128e3c with r3d and dg; the requests run G1 to G32 with K1 to K8). Item 4
is applied without `Field/KineticShadow` and `Field/Fused` (the estimator is now the fusion and publishes its own
`Fused` group).

1. **Rename Queen Bee's `KineticHooks`** (the `Robot` constructor argument, section 6.3) to `KineticPort`: the name
   clashes with the library class `com.kinetic.ftc.KineticHooks`. Add `KineticPortLive`, `KineticPortCounting`, and
   `KineticPortOff` to the `kinetic` package in sections 4 and 21.
2. **Section 13 (tuning):** `Kinetic.addTunableListener` already exists at `448b08c`. Replace "until Kinetic offers a
   tunable-change stream" with: the listener bumps a counter; `TuningShadow` stays the logged authority; the open
   request is G23 (apply at a loop boundary with a sequence number).
3. **Sections 13 and 15 (determinism):** add the rule "logic never reads `QbTuning` fields directly; it reads
   `TuningShadow`'s copy taken at step 3", because Kinetic's server thread can write a tunable mid-loop.
4. **Section 12 (Pedro adapter):** call `KineticAdapters.pedro(follower, "Pedro", "Path")` so the adapter publishes
   `Field/Pedro`, leaving `Field/Robot` to the fused pose. Section 8.2's display row becomes: `Field/Robot` (fused),
   `Field/Odometry` (raw), `Field/Pedro`, `Field/KineticShadow`, and `Field/Fused` (G9 adapter).
5. **Sections 5.1 and 19 (clock):** `KineticCommands.setClock` is set to the loop clock **on the robot too**, not only
   in the sim; mechanism controllers use the explicit-`dt` `update(pos, vel, volts, dt)`.
6. **Section 14 (pin rows):** `lib/qb-prerelease` points at `448b08c` today; `KineticRobot` and `TesterWatch` are not in
   it yet. Their rows become "INTEGRATE when the pin includes item/r3d (item/dg)", and the beta tests for them wait.
7. **Section 14.1 (beta):** Kinetic's own library OpModes that move hardware are outside `BetaGuard`; add the procedure
   (KINETIC-PLAN 27.3) and request G26.
8. **Section 6.1 and 14:** `Kinetic.inputs` cost is partly answered by its Javadoc (no allocation when unchanged,
   nothing in competition mode); keep the measurement (QB-BT-01).
9. **Section 11.1:** command timeouts are `race` or `deadline` with `waitSeconds` (the API has no `withTimeout`).
10. **Section 10.4 (AUTO half interlock):** the G402 footprint uses `KineticCollision.footprintInto` (INTEGRATE, pure,
    allocation-free); the rule stays BUILD.
11. **Section 18 (tests):** add `KineticApiSurfaceTest`, `GapRegistryTest`, `KineticMatchCostTest`,
    `InputsPublishCostTest`, `CommandTickAllocTest`, `KineticToPedroTest` (0.001 in exact shape), `ProjectSyncTest`,
    `KpathRoundTripTest`, `WpilogKineticImportTest` (now the Kinetic import fixture of `WpilogRoundTripTest`),
    `BetaGuardTest`, `RobotPointsTest`.
12. **Section 22 (M8):** the POI test parses `robot3d.json` itself (`KineticRobot.poi` needs Kinetic started) until G27.
13. **Section 14 (requests):** gaps now run G1 to G30 and bugs B1 to B6 (new: G21 to G30, B5, B6), plus ideas F1 to
    F16; ARCHITECTURE 24's "five questions" become K1 to K7 here.
14. **Section 24 (open decisions):** add the four user items in section 29 above.
15. **Section 3 (repository layout):** add `tools/kinetic/pin.py` (adds the `sha256=` line to `kinetic.pin`),
    `data/auto-poses.json` (key poses for `buildLegs`, `FieldConfig` field numbers only), `docs/beta/LIBRARY-OPMODE-SAFETY.md`
    (the Test Day checklist before Kinetic's library OpModes), and `ControlsLabels` in `config` (or `kinetic`); and the
    Gradle tasks `exportKpaths` beside `buildLegs`.

**Resolved in the second reconciliation pass (2026-12-12):** items 16 to 23 below are applied (`ARCHITECTURE.md`
25.9 gives each verdict; item 19 in `AUTO-PLANNER.md` 13.2, item 22 in `LOCALIZATION.md` 7.4). Kept for the record:

16. **Section 14 (requests):** "G1 to G32" becomes G1 to G37 (G33 `dt` cap, G34 estimator gate, G35 path trail, G36
    follower constants, G37 motor-curve limits), with tests T1 to T12 (T11 = QB-BT-22, T12 = the one-person checks of
    27.7); G36 is P1. Add one line: Kinetic's `SIM-TAKEAWAYS-TRIAGE.md` recommends work on G1, G2, G5, G10, G15, G19,
    G34, G36, and G37, pending the user's plan amendments, so no tag changes yet.
17. **Section 12 (Pedro tuning row):** the Drive Tuning page's suggested heading kP is about 2.3 times too high (stale
    Pedro heading constant 18.25 against 12; triage K12-13); compare it with Pedro's own tuner before writing it
    (KINETIC-PLAN 12, QB-BT-14).
18. **Section 11 (command layer):** the example names `qb.collect`, `qb.score`, `qb.flower` become `AUTO-PLANNER.md`
    13.2's names (`qb.shoot`, `qb.collectGarden`, `qb.collectSpill`, `qb.flowerPull`, `qb.waitTip`, `qb.park`,
    `qb.hide`), registered as shared INIT-built instances. `TEST-PLAN.md` line 616 uses the same old names.
19. **`AUTO-PLANNER.md` 13.2 pseudocode:** `timeout(...)` is written as a sibling inside `sequential(...)`, which would
    run as a later step, not a time box. Its own note says it means `race(body, waitSeconds(t))`; the pseudocode should
    show the race in the deadline slot (`deadline(race(waitUntil(done), waitSeconds(t)), goalLeaf)`), as 17.1 now does.
20. **Section 19 or 22 (sim and logs):** `KineticSimHost` publishes `Field/Truth` (desktop only); WPILOG marks use
    the kinds `robot`, `shot`, and `diag` (an unknown kind is skipped on import; 22).
21. **Section 14.1 (beta):** QB-BT-17's color-tuner part is an extra offered to Kinetic, not a KB step
    (`BETA-TESTS.md` 4 assumed no webcam color pipeline); KB-08 is tier A, as row 8 already says.
22. **`LOCALIZATION.md` 7.4 and its code sketch near line 1087:** `fieldBounds(72, 72, 2)` was a literal; use
    `fieldBounds(S/2, S/2, 2)` with S from `field.size`, as its own 3.1 and 13.2 here do (S/2 also sets the
    estimator's conversion size).
23. **`CONFIG-GEN.md` 10:** do not add CHAMPIONSHIP-CODE 9.7 O2 (a Queen Bee flywheel auto-tune OpMode); Kinetic's
    flywheel tools are INTEGRATE (`ROADMAP.md` 4 item 6), and the settle-test idea is in request G32 (11.4).
