# Queen Bee Kinetic integration plan

Status: DESIGN SPEC, 2026-12-11. No code yet. This file is the detailed spec behind `ARCHITECTURE.md` section 14. It
says which Kinetic function Queen Bee uses, how and where, what it costs, how it is tested, what Kinetic lacks (the
requests), what Queen Bee tests for Kinetic (the beta tests), how the library is pulled in, and the conventions. The
generic request list for the Kinetic session is `kinetic-requests.md` beside this file.

Robot: Queen Bee, FTC team 38063's 2026-27 BIOBUZZ robot (concept H). Rules: Competition Manual TU13.

## 0. How to read this file

**Kinetic gates (rechecked 2026-12-11).** The Kinetic session's three Queen Bee handoff files, `INTEGRATION.md`,
`ROADMAP.md`, and `BETA-TESTS.md`, now all say STATUS: FINAL (2026-12-11, pin 7128e3c). They were read in full, and
section 0.1 below reconciles this file with them; where 0.1 and an older line in this file disagree, **0.1 wins**. A
[VERIFY against INTEGRATION.md] mark left in this file now means "check this one call shape in the pinned source when
the code is written"; a [VERIFY against ROADMAP.md] mark means "re-check at the next re-pin"; a [VERIFY against
BETA-TESTS.md] mark means "use the KB id from the map in 0.1".

**Where the Kinetic facts come from.** Read directly in Kinetic source, not run: the template's library copy (byte
identical to Kinetic `item/tpl` `448b08c`), `git show` of `item/r3d` and `item/dg` in the Kinetic repo (read-only
commands), Kinetic's app source for the WPILOG format, and `notes-kinetic.md`. "Read in code" below means exactly
that. Facts newly read for this file (beyond `notes-kinetic.md`):
- `Kinetic.addTunableListener(TunableListener)` already exists at `448b08c`; the listener runs on whatever thread made
  the change (the server thread for laptop edits), through a `CopyOnWriteArrayList`.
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
  changed. Both return at once in competition mode.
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

**Public repo.** This file is public in `38063-2026-B-Queen-Bee` (MIT). No official field CAD or anything derived from
it, no email address, no local user paths. Robot numbers are allowed here; anything sent to Kinetic uses generic
round numbers (`kinetic-requests.md`).

## 0.1 Reconciliation with the FINAL Kinetic files (2026-12-11, pin 7128e3c, tree 7eaa9c5)

**The pin.** `lib/qb-prerelease` at commit **7128e3c**, library tree **7eaa9c5** (`git rev-parse
7128e3c:robot/src/com/kinetic`): item/tpl 448b08c plus the r3d library file (`KineticRobot`, POIs from
`robot3d.json`) and the dg files (`TesterWatch`, `KineticDeviceTester`, `KineticCore`). Kinetic's library unit tests
(1,075) and sim tests (357) pass at this pin (`INTEGRATION.md` 2.3). `KineticCore.VERSION` still says 1.8.3, so the
**tree hash** identifies the copy. A public copy is allowed. Kinetic re-cuts the branch and names the new commit.

**Copy and check.** Exactly `INTEGRATION.md` 2.4: `git archive` of the pin's `robot/src/com/kinetic` and
`robot/kinetic.gradle` into a scratch folder, delete `TeamCode/src/main/java/com/kinetic`, copy the scratch tree in
(a mirror, never an overlay), add `apply from: 'kinetic.gradle'` once, write `kinetic.pin` at the project root
(`commit=`, `tree=`, the `VERSION = "..."` line), run the unit tests, commit, and compare `git rev-parse
HEAD:TeamCode/src/main/java/com/kinetic` with `tree=` in `kinetic.pin`. If CRLF line endings break the tree compare,
the JUnit check of 2.5 (`copyMatchesPin()`: SHA-256 over sorted relative paths and CR-stripped contents against
`sha256=` in `kinetic.pin`) is the authority. Never use the app's "Install/Update Kinetic" on this repo. Nothing is
added inside `com/kinetic`; the license note and the pin live outside it (3.1).

**Gap-to-tag table.** This overrides every older gap tag in this file and in `ARCHITECTURE.md`, `AUTO-PLANNER.md`,
`SHOT-PHYSICS.md`, `LOCALIZATION.md`, `PORT-MAP.md`, `CONFIG-GEN.md`, and `TEST-PLAN.md`.

| Gap | What | Tag now | Why (final ROADMAP.md 4 or INTEGRATION.md) |
|---|---|---|---|
| G1 | Live view of a team's own desktop sim | INTEGRATE through `KineticCore`'s SPI in one desktop-only `sim/KineticSimHost` (Moving); request stays open | Running a team's own OpModes in Kinetic's sim is not planned; Kinetic's own host spike is planned for 1.10.0 (W21) |
| G2 | Robot-published 3D shot prediction | WAIT 1.9.0 for display (r3-types draws a game-piece `[x, y, z, ...]` array in inches); the robot-side curve topic stays a request | ROADMAP 16 |
| G3, G17, G18 | Kinetic path to a Pedro follower | BUILD (`KineticToPedro`: segment i to i+1 becomes `BezierCurve(anchor_i, next_i, prev_{i+1}, anchor_{i+1})` via `KineticFrames.toPedro`) | `KineticAdapters.pedro` publishes only; no converter planned (ROADMAP 2, INTEGRATION 3(d)) |
| G4 | Release with inputs and POIs | INTEGRATE (the pin has both) | INTEGRATION 2.3 |
| G5 | Moving camera | BUILD the camera chain and tag solve (Kinetic's camera-pose helper is held); the fusion itself is INTEGRATE `KineticPoseEstimator` (ROADMAP 11: odometry plus vision INTEGRATE, the distance-sensor part BUILD) | ROADMAP 11 |
| Pose fusion | Odometry plus vision | **INTEGRATE** `KineticPoseEstimator`, SHADOW then APPLY after the sim and replay gate (13.3) | ROADMAP 11 |
| G6 | Two pieces in shooter tools | BUILD (`ShotRecord`, note field); shot analytics are WAIT 1.10.0 and used if they cover it | ROADMAP |
| G7 | CR-servo turret with an external encoder | INTEGRATE the library TURRET control (not `continuous()`; `softLimits(-190, 190)`, setpoints unwrapped by `TurretWrap`; Queen Bee splits the power to the two CR servos); the page tuning is BUILD (`QbTurretTuning`) | ROADMAP 4 |
| G8 | Indexer type | BUILD (ROLLER is INTEGRATE) | ROADMAP 7 |
| G9 | Fused pose with a role | INTEGRATE (the fix pass: `KineticPoseEstimator` is the fusion and its `send()` publishes the `Fused` group with its role); `FusedPoseTopic` dropped | not needed by Queen Bee now |
| G10 | Range sensors on the Field | BUILD (drawn with `Kinetic.field`) | ROADMAP 11 |
| G11 | On-robot log | BUILD | INTEGRATION 3(h): on-robot WPILOG logger not planned |
| G12 (with AP-2 merged) | Planner candidates view | BUILD | ROADMAP 3 |
| G13 | Competition-safe auto choice | BUILD (`AutoSelector`) | ROADMAP 3 |
| G14, G16 | Docs and template requests | no Queen Bee capability; request only | |
| G15 | Public sim plant kit | WAIT 1.10.0 for the mechanism testkit (m3-testkit `KineticSimHardware`); BUILD the drive and ball plants | ROADMAP 15 |
| G19 | Section timers, transaction counts | BUILD | ROADMAP 15 (budget asserts are BUILD) |
| G20 (with NEW-2 merged) | Predicted miss, miss direction in the Shot session | BUILD | ROADMAP |
| G21 | Reusable pathfinder grid | request only; live pathfinding is INTEGRATE with the allocation accepted (one call per request, never per loop) | ROADMAP 2 |
| G22 | Planning classes off the OpMode thread | INTEGRATE with one instance per thread [VERIFY with a two-thread JUnit test] | ROADMAP 10: put and topic are thread-safe |
| G23, G24 | Tunable changes at a loop boundary; config hash on saved tuning | BUILD (`TuningShadow`, description tag) | |
| G25 | Override count and settings snapshot | WAIT 1.10.0 (settings snapshot) | ROADMAP |
| G26 | Safety preamble in library OpModes | BUILD (`BetaGuard` and procedure 27.3) | |
| G27 | Pure parse of `robot3d.json` | BUILD (small JSON reader) | |
| G28 | Allocation-free pose publishing | BUILD (publish at 10 Hz) | |
| G29 | Library build id | INTEGRATE (`kinetic.pin` plus the tree hash, INTEGRATION 2.4 and 2.5) | |
| G30 | Goal velocity for a tracking position controller | BUILD (field-lock feedforward, 11.2) | |
| G31 (was AP-1) | Partner and dynamic obstacles, time windows | BUILD (`KineticKeepOut.circle` per re-plan; `LegGraph` costs) | INTEGRATION 3(c): partner and dynamic obstacles not planned |
| G32 (was NEW-1) | Flywheel speed observer | BUILD (`WheelSpeedObserver`) | not planned |
| Pre-match self-check | | WAIT 1.9.0 (item/dg) | ROADMAP |
| Practice match scoring, expansion envelope | | WAIT 1.10.0 (item/practice2) | ROADMAP |
| Robot 3D pages | | WAIT 1.9.0 (item/r3d, W19 to W24) | ROADMAP |
| Mechanism testkit, `assertLoop` budgets | | WAIT 1.10.0; `KineticCommands.setClock` is INTEGRATE now | ROADMAP 15 |

**Old QB-BT ids to Kinetic's KB ids.** `BETA-TESTS.md` tiers: A hub only, B on blocks, C on the floor, D on a field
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
| QB-BT-08 WPILOG round trip | KB-29 and KB-12 | A |
| QB-BT-09 Flywheel tuning | KB-26 (burst into a net) and KB-53 | B |
| QB-BT-10 Lift tuning, QB-BT-11 Servo positions | KB-50 and KB-24 | B |
| QB-BT-12 Turret control | KB-50 (turret with soft limits, not `continuous()`) | B |
| QB-BT-13 Device Tester outputs | KB-23 and KB-27 | B |
| QB-BT-14 Drive Tuning with Pedro 3 | KB-30 and KB-31 | C |
| QB-BT-15 Pedro adapter | KB-56 | C |
| QB-BT-16 Estimator SHADOW, then APPLY | KB-41 and KB-08 | D |
| QB-BT-17 Vision page | KB-43 and KB-44 | D |
| QB-BT-18 Auto Builder files to the robot | KB-55 | D |
| QB-BT-19 Practice Match chips | KB-57 and KB-60 | D |
| QB-BT-20 Test Day Robot Check | KB-51 and KB-06 | B |
| QB-BT-21 3D Field with the robot model | KB-59 and KB-13 | D |

Other KB tests Queen Bee runs as Kinetic wrote them, once Queen Bee is built: KB-07 and KB-09 (Limelight), KB-14
(light), KB-36 to KB-40 (target pose, offsets, tag order, tx and ty, `.fmap`), KB-49 (camera-pose helper), KB-52
(wheel vectors), KB-54 (expansion reach), and KB-58 (Shooter page with real shots). Results use the
`BETA-TESTS.md` format in `docs/kinetic-beta-results.md` (pin and tree, app, date, tier, PASS/FAIL/BLOCKED,
observations, battery volts at the start of every B, C, or D run). **No KB test runs on the StarterBot.** Tier A tests
may run on Queen Bee's own hub before the robot is built only if the user allows it (29, item 1).

## 1. The short version

1. **Pin:** the Kinetic library is copied into `QueenBee/TeamCode/src/main/java/com/kinetic` (and FieldLab's) from the
   local branch `lib/qb-prerelease` at 7128e3c (tree 7eaa9c5) with `INTEGRATION.md` 2.4's copy command, recorded in
   `kinetic.pin` at the project root, never edited, checked by `KineticManifestTest` (the 2.5 `copyMatchesPin`
   pattern) and `KineticApiSurfaceTest` in CI.
2. **One thread, one clock:** only the OpMode thread calls Kinetic. `KineticCommands.setClock` is set to Queen Bee's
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
9. **Paths:** Kinetic plans paths live on the robot (the user's answer): `KineticPathfinder.find` and
   `KineticAuto.pathfindTo` for re-plans and goals that are not stored nodes, with the partner as a
   `KineticKeepOut.circle`; the desktop-built leg library is the cache and fallback; `KineticToPedro` (BUILD) hands
   paths to Pedro; command trees are ticked by Queen Bee's `TaskExecutor` (16).
10. **Requests:** G1 to G32, bugs B1 to B6, ideas F1 to F16, questions K1 to K8, and tests T1 to T10 are in
    `kinetic-requests.md`, all generic. Section 0.1 says which became WAIT 1.9.0, WAIT 1.10.0, INTEGRATE, or BUILD.
11. **Beta robot:** Kinetic's KB tests from the final `BETA-TESTS.md`, mapped from the old QB-BT-01 to QB-BT-21 in
    0.1, run through `BetaGuard` with the user's safety rules; results in `docs/kinetic-beta-results.md`.
12. **Changes needed in `ARCHITECTURE.md`** are listed in section 30, not made silently.

## 2. What the pin holds

| Piece | Kinetic train | In `lib/qb-prerelease` at 7128e3c | Queen Bee needs it for |
|---|---|---|---|
| Core API (topics, groups, roles, tunables, controls, status, marks, `Kinetic.loop`, competition mode) | v1.8.3 | Yes | Everything |
| `KineticPoseEstimator` (vision plus odometry fusion) | `main`, ships 1.9.0 | Yes | The fusion; SHADOW, then APPLY (section 13) |
| `KineticMechanismControl`, `KineticMechanismView`, `KineticProfile` | `main` | Yes | Mechanisms (section 11) |
| `KineticPathfinder`, `KineticTrajectoryGenerator`, `KineticCollision`, `KineticProject`, `KineticPath`, commands | `main` | Yes | Leg library and commands (sections 16, 17) |
| `Kinetic.inputs`, `@KineticInput`, `core/InputsPublisher` | `item/tpl`, ships 1.10.0 | Yes | IO inputs publishing (section 7) |
| `KineticGains.gravityAngleOffset`, drive tuning steps (OctoQuad) | `item/tpl`, ships 1.10.0 | Yes | Available; not needed by current mechanisms |
| `KineticRobot` (POIs from `robot3d.json`) | `item/r3d`, ships 1.9.0 | Yes | POI check (section 21) |
| `TesterWatch`, `KineticDeviceTester`, Device Tester sensor watch, the `KineticCore` change | `item/dg`, ships 1.9.0 | Yes | Port checks (section 18.7) |
| Practice match scoring, expansion envelope, Auto Builder additions | `item/practice2`, ships 1.10.0 | App only, no robot library change | Practice tools (section 10) |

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
commit=<full 40-character hash of 7128e3c>
tree=<full hash of 7eaa9c5>
VERSION = "1.8.3"
sha256=<SHA-256 over sorted relative paths and CR-stripped contents, as copyMatchesPin() computes it>
```

There is no `KINETIC_VERSION.md`, `MANIFEST.sha256`, or license file inside `com/kinetic`: anything added there would
make the folder differ from the pin's tree and break the tree compare.

### 3.2 The copy procedure (one person, one commit)

1. Ask the Kinetic session which commit to take (it names new commits; the user's rule: Queen Bee stays up to date with
   new and pre-releases). Read its change notes for that commit.
2. Run `INTEGRATION.md` 2.4's copy command exactly (section 0.1). It replaces the whole `com/kinetic` folder (stale
   files deleted), never merges, and writes `kinetic.pin`.
3. Run Queen Bee's `tools/kinetic/pin.py --write` (BUILD, small): adds the `sha256=` line to `kinetic.pin` and copies
   the same tree and `kinetic.pin` into FieldLab.
4. Build and run, in this order: `:TeamCode:assembleDebug`; `KineticApiSurfaceTest`; all unit tests; `ZeroAllocTest`
   and `TxBudgetTest`; `ReplayParityTest` on the golden logs; `CompetitionParityTest`; the sim regression seeds.
5. Re-run the beta tests whose Kinetic feature changed in this commit (section 27.6), with the user present for any
   that move hardware.
6. One commit for the re-pin, in the user's commit style (CAPS keyword, short), touching only the copy, the two pin
   files, FieldLab's copy, and any Queen Bee call sites the change forced. No commit or push in this design workflow.
7. Rollback: revert that one commit.

### 3.3 Tests that guard the copy (CI, hard)

| Test | Checks |
|---|---|
| `KineticManifestTest` | The `INTEGRATION.md` 2.5 pattern, with Queen Bee's class name: `versionAcknowledged()` (the copy's `VERSION` equals `ACKNOWLEDGED_KINETIC_VERSION`, so a re-pin that changes it forces a look) and `copyMatchesPin()` (SHA-256 over the sorted relative paths and CR-stripped contents of `com/kinetic`, compared with `sha256=` in `kinetic.pin`); fails on any edit, added file, or missing file. The same test runs in FieldLab and checks both `kinetic.pin` files are equal. |
| `KineticApiSurfaceTest` | Holds a compile-time reference to every Kinetic class, method, field, and role constant in section 23 (method references and constant reads), so a re-pin that removes or renames one fails at compile time with the name. Also asserts the role strings Queen Bee depends on (`heldCount`, `launchCount`, `scoreCount`, `fusedPose`, `targetPose`). |
| `ArchitectureTest` (Kinetic rules) | No import of `com.kinetic.core` anywhere except the one desktop-only class `sim/KineticSimHost` (section 20; the `kinetic/gaps` adapters use the public API only); no `Kinetic.number`, `toggle`, `chooser`, `text`, or `button` call outside `opmodes/tuning` and `opmodes/beta`; no `KineticAuto.start` anywhere; in `ComputeWorker` jobs only the worker's own `KineticPathfinder` and `KineticTrajectoryGenerator` instances (after the G22 test). |
| `GapRegistryTest` | Every class headed `KINETIC-GAP Gn` exists in section 25's registry, every registry row has its class, and every id appears in `kinetic-requests.md`. |

The Kinetic version string cannot tell copies apart (`KineticCore.VERSION` is `"1.8.3"` on v1.8.3, `main`, `item/tpl`,
and 7128e3c alike, bug B2), so the tree hash and `kinetic.pin`, not the version string, are the pin's identity. That is
Kinetic's own answer to G29.

### 3.4 License and public copy

`INTEGRATION.md` 2.3 allows the pinned copy to be public with the Queen Bee repo. Kinetic's license note goes in
`KINETIC-LICENSE.md` at the project root, outside the mirror. The copy holds no team data. The public-repo guard job
(ARCHITECTURE section 18) also checks that nothing under `com/kinetic` differs from `kinetic.pin`.

## 4. Ground rules for every Kinetic call

1. **Thread.** Only the OpMode thread calls Kinetic, with one exception: after the G22 two-thread test passes, the
   `ComputeWorker` owns its own `KineticPathfinder` and `KineticTrajectoryGenerator` instances for live re-plans
   (16.6). `LogWriterThread` never calls Kinetic. Kinetic's own threads (server, Limelight poller) are Kinetic's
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
and attaches it to each event loop. Queen Bee adds no `@OnCreate` hook of its own [VERIFY against INTEGRATION.md].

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
| Field poses | `Field/Robot` via `Kinetic.odometry("Robot")`: the fused best estimate with velocity and `tagsInView` = tags in the last accepted fix if under 0.5 s old, else 0; `Field/Odometry` via `Kinetic.odometry("Odometry")`: raw Pinpoint; `Field/Pedro`, `Field/Path`, and the follower target from `KineticAdapters.pedro(follower, "Pedro", "Path")`; `Field/KineticShadow` (Kinetic's estimator, role `fusedPose`); `Field/Fused` (G9 adapter) | Robot every loop; Odometry in slices 0 and 4 (every 4th loop); Pedro, Fused 10 Hz | Off |
| Robot | `Robot/Status` (status, via `KineticPort.status`), `Robot/Battery` (via `Kinetic.battery`), `Robot/LoopMs`, `LoopMsP95`, `LoopMsMax`, `LoopHz` (from `Kinetic.loop()`) | Per Kinetic | Off |
| Loop (G19 adapter) | `Loop/SectionP95Ms/<Read, Fusion, Intent, Shot, Super, Drive, Mech, Write, Publish>`, `Loop/TxLast`, `Loop/TxP95`, `Loop/Overruns` | 1 Hz (TxLast every loop) | Off |
| Health | `Health/Level` (statusLevel), `Health/Findings` (String[], on change), `Health/Disabled` (the true `DISABLE_` flags, String[]) | On change | Off |
| Fusion | `Fusion/Decision` (visionDecision), `Fusion/Reject/<Reason>` counts, `Fusion/FixAgeMs` (visionCaptureAge), `Fusion/Offset{X,Y}In`, `Fusion/OffsetHDeg`, `Fusion/SigmaIn`, `Fusion/ShadowDiffIn` | Decision every loop; counts 1 Hz | Off |
| Walls | `Walls/<Front, Left, Right, Rear>/RangeMm`, `/Accepted`, `/Reason`, `/ResidualMm`; rays (G10 adapter) | Slice; rays 5 Hz | Off |
| Limelight | `Kinetic.vision("Limelight")` (section 14) | Each new frame, at most 20 Hz | Off |
| Turret, Shooter, Lift, Intake, Indexer | Published by each `KineticMechanismControl` on `update` (`Setpoint`, `Goal`, `Measured`, `Output`, `AtTarget`, `Error`, `Velocity`, `AppliedVolts`) | Every loop | Off (math still runs) |
| Hood, Shovel, Visor, Gate | `<Group>/Measured` (measured), `/Setpoint` (setpoint), `/AtTarget` (atTarget) in degrees; `Gate/PhaseDeg`, `Gate/State` | Every loop | Off |
| IO (raw inputs) | `Kinetic.inputs("IO/<Group>", inputs)` (section 7) | Rotating slice | Off (does nothing) |
| Super | `Super/Goal`, `Super/Index`, `Super/Aim`, `Super/Fire`, `Super/Shovel`, `Super/Lift` (enum names), `Super/Refusal` (last interlock refusal text) | Every loop | Off |
| Shot | `Shot/Permit` (first failing `FireReason` or `OK`), `Shot/Confidence`, `Shot/Reasons` (String[], on change), `Shot/Piece`, `Shot/RangeIn`, `Shot/ExitSpeedIps`, `Shot/HoodDeg`, `Shot/TurretLeadDeg`, `Shot/TimeOfFlightS`, `Shot/ApexIn`, `Shot/EntryAngleDeg`, `Shot/PredictedMissIn`, `Shot/SolveMs`, `Shot/ExitPoint` (double[3], in), `Shot/Arc3d` (double[180]: 60 points x, y, z in inches) | Permit every loop; numbers in slice; Arc3d 5 Hz and at each release | Off |
| Game | `Game/HeldPollen` (heldCount, meta element `pollen`), `Game/HeldNectar` (heldCount, `nectar`), `Game/Launches` (launchCount), `Game/Score/<Leave, Park, HiveTip, Flower>` (scoreCount, meta achievement and alliance) only when the robot knows it | On change | Off |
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

Tag: INTEGRATE (pinned; ships 1.10.0 [VERIFY against ROADMAP.md]).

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
  The read phase diffs the fields when the counter moved (and every 25th loop as a backstop), logs each change as
  `(loop index, field id, old, new)`, and applies it to the copy. Replay applies the logged change at the same loop.
- This is INTEGRATE plus a small BUILD. The remaining wish (apply changes at a loop boundary on the OpMode thread, with
  a sequence number) is request G23.

### 8.4 Saved values in matches

Saved tunables stay active in competition mode (Kinetic risk R3). Rules:
- Robot Check step "Tuning snapshot": run the Driver Station OpMode **Kinetic Competition Mode** and confirm its
  snapshot lists no value, or that each listed value is written to code (the user's FRC rule: what runs in a match is
  in git).
- `Health` shows `Tuning overrides: n` at INIT when Kinetic can tell; today the count is internal
  (`core.tunables().overrideCount()`), so Queen Bee computes it from `TuningShadow` (fields that differ from the
  compiled defaults, which `TuningShadow` records at class load) until request G25 lands.
- Saved values made against older geometry are a risk (request G24, config hash). Until then, every `QbTuning` value
  that depends on geometry carries the `QbConfig` hash it was tuned against in its description, and Robot Check lists
  any override of such a field in red.
- `Kinetic.liveTuning(false)` is called in match OpModes when `MATCH_LOCK` is on (belt and braces; competition mode
  already stops the server).

## 9. Controls labels

Tag: INTEGRATE (v1.8.3). `config/Bindings` is the one controls table. `ControlsLabels.registerAll()` turns it into
`Kinetic.controls(...)` maps, one per mode: `QB TeleOp AUTO_SCORE`, `QB TeleOp AIM_ASSIST`, `QB TeleOp MANUAL`,
`QB INIT picker`, `QB Robot Check`.

```java
Kinetic.controls("QB TeleOp AUTO_SCORE")
    .driver("right_trigger", "Drive to the best shooting lane").hold()
    .driver("right_bumper", "Collect").hold()
    .driver("left_trigger", "FLOWER pull").hold()
    .driver("dpad_down", "Park").hold();      // control names [VERIFY the exact strings Kinetic expects]
```

- Holds, not toggles (the user's rule); `press()` only for INIT-only choices, marked `initOnly()`.
- Limits (read in code): 64 labels per map, 32 maps. `BindingsTest` checks counts, no duplicate control per mode, and
  that every Bindings row has a label.
- The printed sheet from the Controllers page is a second copy; the drive team booklet's controls page comes from the
  same table (BUILD).

## 10. Game counts and Practice Match

Tag: INTEGRATE (v1.8.3 roles and the BIOBUZZ pack; Practice Match clock). Additions in 1.10.0 (scoring, expansion
envelope, match tools) are WAIT 1.10.0 [VERIFY against ROADMAP.md].

| Role | Topic | Source in Queen Bee | Meta |
|---|---|---|---|
| `heldCount` | `Game/HeldPollen`, `Game/HeldNectar` | `BallQueue` (S2 counts, S1 types) | `element` `pollen` or `nectar` |
| `launchCount` | `Game/Launches` | `FireMachine` (S2 edge plus wheel dip) | none [VERIFY per-element launch meta] |
| `scoreCount` | `Game/Score/Leave`, `/Park`, `/HiveTip`, `/Flower` | `RuleGuards` (LEAVE, park from the pose), `HiveModel` (tip seen by the camera), `ShovelMachine` (FLOWER emptied) | `achievement` `leave`, `park`, `hiveTip`, `flower`; `alliance` |

- The Practice Match page reads these as chips to confirm. Queen Bee never counts a score it cannot sense (no CELL
  scoring count: the robot cannot see a ball enter a cell reliably).
- The expansion-envelope display waits for 1.10.0; Queen Bee's R105 interlock in code is BUILD (safety) and does not
  wait.

## 11. Mechanisms

### 11.1 Controller setup

Tag: INTEGRATE (`main`, pinned). Each controller is made once in its subsystem and updated in loop step 11 with the
explicit `dt` form, inputs from this loop's logged readings, and the filtered battery voltage:

```java
double power = turretCtl.update(in.rawCounts - zero.offsetCounts(), in.rawCountsPerS, hub.batteryV, loop.dtS);
```

All numbers [VERIFY] until CAD approval; gains start at zero and are [TUNE].

| Mechanism | Type, group | Units, ticks per unit | Limits and profile | Gains and extras | Output goes to |
|---|---|---|---|---|---|
| Turret | `TURRET`, `Turret` | `deg`, 62.58 (8192 counts x 2.75 / 360) | `softLimits(-190, 190)` (not `continuous`); `profile(240, 1200)` deg/s and deg/s^2 [est]; `tolerance(0.5)`; `maxPower(1.0)` | Gravity NONE; field-lock feedforward added by Queen Bee (11.2) | Both CR servos (or one Y signal), through `CachedCrServo` |
| Flywheel | `FLYWHEEL`, `Shooter` (so the Flywheel tuner, Shot table, and Shot session find it) | `rev`, 28 times motor revolutions per wheel revolution (28 at 1:1, 42 if the CAD's 16T:24T belt is right) [VERIFY ratio] | `velocityRamp(...)` [TUNE]; `atSpeedBand(0.03, 0.05, 1.0)` [est] | kS, kV, kA; volts loop (decision D2: keep Kinetic's loop unless the bench A/B shows a clear win) | Flywheel motor, `RUN_WITHOUT_ENCODER` |
| Lift | `LIFT`, `Lift` | `in`, 122.17 (4.81 counts per mm x 25.4) [VERIFY] | `softLimits(0.08, 5.83)` (2 to 148 mm; the 0 to 146 mm conflict is open); `profile(10, 40)` in/s and in/s^2 [est]; `tolerance(0.05)` | Gravity STATIC (`KineticGains.Gravity.STATIC`) | Lift motor |
| Intake | `ROLLER`, `Intake` | `ticks` | `power(p)` mode | Velocity published for jam detection (encoder velocity, never current) | Intake motor |
| Indexer | `ROLLER`, `Indexer` | `ticks` | `power(p)` mode | Same | Indexer motor |

Servos with feedback (hood, shovel, visor) are not `KineticMechanismControl` types: Queen Bee publishes
`<Group>/Measured`, `/Setpoint`, `/AtTarget` with roles, and the Mechanisms page's **Servo positions** type is used to
calibrate their positions in practice (values written into `QbTuning` by hand or by Write to code). The gate crank is a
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
carriage, hood ligament, shovel tilt, visor) and `Kinetic.mechanismView("QB Top", 18, 18)` (turret angle and the
current aim line) [VERIFY the width and height units]. Updated in the slice schedule; static parts sent once.

### 11.4 The Mechanisms page and the Mechanism Tuning OpMode

| Mechanism | Page and OpMode | Tag | Notes |
|---|---|---|---|
| Flywheel | Flywheel type: Calibrate, Check, Tune (spin-up, spin-down, burst dip and recovery), suggested at-speed band; Model check on recordings | INTEGRATE | Beta KB-26 and KB-53 (old QB-BT-09) |
| Lift | Lift type: Calibrate (sweep by hand), Tune (kS, kG, kV, kA fits), soft limits 3% inside the stops | INTEGRATE | Beta KB-50 and KB-24 (old QB-BT-10); hard stops only, no switches (the user's rule), so no limit-switch blocks |
| Intake, indexer | Roller type | INTEGRATE | |
| Hood, shovel, visor | Servo positions type | INTEGRATE | Beta KB-50 (old QB-BT-11) |
| Turret control | TURRET control, not `continuous()`, `softLimits(-190, 190)`, setpoints unwrapped by `TurretWrap` | INTEGRATE | Queen Bee splits the output to the two CR servos |
| Turret page tuning | Not possible: the page expects the encoder on the mechanism's own motor and has no CR-servo position type | BUILD (request G7) | `opmodes/tuning/QbTurretTuning` (section 25); KB-50 covers the library turret |
| Indexer as one unit (sensors, staged pieces, feed) | None | BUILD (request G8, low priority) | ROLLER plus servo positions |

Kinetic is redesigning every test and tuning page for one person, so Queen Bee's procedures name the goal and the KB
id, not today's page steps.

- Save uses **values only** (Queen Bee keeps its IO pattern and never adds a generated `<Name>Mechanism.java`)
  [VERIFY the values-only option on the pinned app].
- Kinetic's library OpModes that move hardware (**Kinetic Mechanism Tuning**, **Kinetic Drive Tuning**, **Kinetic
  Device Tester**) are not wrapped by Queen Bee's `BetaGuard`. They run only by the procedure in section 27.3 (robot on
  blocks unless the floor is needed, the user present, the Kinetic session told first), and request G26 asks Kinetic
  for a built-in safety preamble.

## 12. Drive

| Piece | Tag | How |
|---|---|---|
| Pedro follower as the single drive owner | BUILD (the user's decision: Pedro follows) | `PedroBridge`; shims in `io/hardware` (ARCHITECTURE 6.4) |
| Drive Tuning page with a Pedro 3 follower ("your own follower") | INTEGRATE now; more steps (Road Runner 0.5, OctoQuad, noise math) in 1.10.0 [VERIFY against ROADMAP.md] | Library OpMode **Kinetic Drive Tuning**; CAD seeds the pod offsets and the tuner wins; results written into Queen Bee's Pedro constants class [VERIFY how the reflective `FollowerBridge` finds a team's Pedro constants] |
| `KineticAdapters.pedro(follower, "Pedro", "Path")` | INTEGRATE | 10 Hz by the loop clock, practice only (it allocates a few boxed numbers per call, Kinetic risk R4). The pose name `Pedro` keeps `Field/Robot` for the fused pose. |
| `Kinetic.drive("Drive")` wheel powers and chassis command | INTEGRATE | Slice 0: four wheel powers (role `wheelPower`), the chassis command (`chassisCommand`), `Drive/AccelCapG`, `Drive/Owner` |
| `KineticAuto` runner, `KineticHolonomicController` | Not used | Pedro follows (risk R1); `ArchitectureTest` forbids `KineticAuto.start` |
| TeleOp acceleration caps 0.328 g (lift down) and 0.284 g (lift up) | BUILD | `AccelCaps`, keyed to the measured lift height |

## 13. Odometry and the pose estimator

### 13.1 Who owns the pose

Changed 2026-12-11 (the fix pass): **`KineticPoseEstimator` is the fusion (INTEGRATE)**, as the final `ROADMAP.md`
item 11 says ("INTEGRATE odometry plus vision ... BUILD the distance-sensor part"). Queen Bee builds what the
estimator does not plan: the camera pose on the turret and lift and the tag solve against the per-tilt HIVE tag map
(G5), and the wall and contact correction layer (G10). The full design is `LOCALIZATION.md` 2, 7, and 12; the
earlier `QbFusion` authority with the estimator in SHADOW beside it is withdrawn.

### 13.2 `KineticPoseEstimator` as the fusion

Tag: INTEGRATE (pinned 7128e3c; ships 1.9.0).

```java
KineticPoseEstimator est = new KineticPoseEstimator("Fused")
    .mode(QbTuning.Loc.EST_MODE)                            // SHADOW first, APPLY after the gate in 13.3
    .frame("ftc").visionFrame("ftc")
    .bufferSeconds(1.5)
    .maxAgeMs(100).maxJumpIn(12, 3)                         // 0.30 m jump, 3 recovery frames [TUNE]
    .maxSpinDegPerSec(90).maxSpeedInPerSec(47)              // match Queen Bee's source gates [est]
    .allowedTags(TagMap.HIVE_TAG_IDS)                       // ids 30 to 45
    .fieldBounds(72, 72, 2.0)
    .odometryStdDevs(EST_ODO_STD_IN, EST_ODO_STD_IN, EST_ODO_STD_RAD)   // from the process noise at 1 m [TUNE]
    .tunable(false);
```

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
| Color tuner | INTEGRATE (v1.8.3), practice only | Tunes the front webcam's ball-color thresholds; values written into `QbTuning` |
| Camera MJPEG proxy for the webcam (`Kinetic.camera`) | INTEGRATE, practice only | Behind `QbTuning.Practice.WEBCAM_STREAM = false` by default |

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

## 16. Auto planning: project file, keep-outs, collision, leg library, and Pedro

### 16.1 `kinetic.project.json` (generated in part)

`tools/qbdata/emit.py` writes the **robot block** from `QbConfig` (never by hand): `widthIn`, `lengthIn`, `bumperIn`,
`drivetrain` `mecanum`, `trackWidthIn`, `wheelbaseIn`, `wheelDiameterIn`, `motorRpm` 312, `gearRatio`, `massLb`,
`trackingOffsetXIn`, `trackingOffsetYIn`, `mechanisms` (Turret axis, Limelight, IntakeMouth, ShooterExit at rest), and
`provenance` per key (`estimated` until CAD approval, then `measured`). The rest is kept by the team in the Auto
Builder: `frame` `pedro`, `fieldPreset` `biobuzz-2026`, `fieldSizeIn` 141.348, `fieldTiles` 6, `allianceFlip`
`rotate180` (matches `RouteFlip`), `defaultAlliance` `red`, `collisionMode` `refuse` for the leg build, `wallMarginIn`
1.0 [est], `defaultConstraints` at or below Pedro's tuned limits, and `namedCommands` info (section 17.2).
`ProjectSyncTest` (the user's FRC `PathPlannerSettingsSyncTest` idea) checks the robot block equals `QbConfig` and the
constraints do not exceed Pedro's.

### 16.2 Keep-outs (from measured field numbers only)

| Keep-out | Shape | Alliance | AUTO only | Margin | Why |
|---|---|---|---|---|---|
| `G402 other half` | Rectangle over the other alliance's half | Per alliance | Yes | 0.5 in | G402 (AUTO half) |
| `HIVE` | Polygon from `FieldGeometry` [VERIFY measured] | Both | No | 1.0 in [est] | Driving into the HIVE |
| `FLOWER n` | Circles from `FieldGeometry` [VERIFY measured] | Both | No | 0.5 in [est] | Only the dock move may approach, through `DockController` |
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
  approaches, park spots) live in `data/auto-poses.json` from measured field numbers.
- Both alliances are built explicitly (keep-outs are per alliance and are never flipped with paths, read in code), so no
  run-time flip error is possible.
- Build cost: about 450 `find` calls per alliance at 10 to 50 ms each on a laptop [est]: under one minute.
  `legs.bin` about 0.5 MB [est].
- At INIT, `LegTable` checks the header against the APK's project file hash and the pin commit; a mismatch is a
  WARNING ("legs built from another project file"), never FATAL, and the APK copy is used.

### 16.4 Kinetic paths to Pedro (`KineticToPedro`, gap G3)

Tag: BUILD (requests G3, G17, G18 stay open). The final ROADMAP.md (item 2) plans no Kinetic-to-Pedro converter and
`KineticAdapters.pedro` only publishes (`INTEGRATION.md` 3(d)), so `KineticToPedro` is Queen Bee's own class.

For a `KineticPath` in frame `pedro` (an `ftc` path is first converted with `KineticFrames.toPedroInto(frame, 141.348,
x, y, out, 0)`), each segment between waypoints `i` and `i+1` is a cubic Bezier with

```
P0 = (w[i].ax, w[i].ay)     P1 = w[i].next     P2 = w[i+1].prev     P3 = (w[i+1].ax, w[i+1].ay)
```

and becomes one Pedro `BezierCurve(P0, P1, P2, P3)` in a path chain [VERIFY the Pedro 3.0.1 class and builder names].
Because both sides are the same cubic Bezier, the shape is exact; `KineticToPedroTest` samples 100 points per segment
from both and requires a maximum difference under 0.001 in (the 0.25 in in ARCHITECTURE M6 stays as the ceiling for
segments that are split).

**Heading.** Rotation targets `(t, rotationDeg)` are on the path's waypoint parameter (`t = i` at waypoint `i`)
[VERIFY]. Queen Bee computes the heading at every segment boundary by linear interpolation in `t` between the start
rotation, the rotation targets, and the end rotation; a target inside a segment splits that segment there with de
Casteljau's rule; each Pedro piece then gets linear heading interpolation between its two boundary headings [VERIFY the
Pedro heading API]. Test: headings from `KineticTrajectory.sampleInto` vs Pedro's heading at the same path fraction
within 2 deg.

**Event markers.** `EventMarker(name, t, endT, command)` fire when Pedro's progress (path index plus the follower's
current `t`) passes `t` [VERIFY Pedro's progress getters]; `TaskExecutor` starts the named command. **Constraint
zones** become a per-piece maximum power scale `zoneMaxVel / defaultMaxVel` [VERIFY that Pedro has one], flagged in the
test report as approximate.

### 16.5 Collision helpers at run time

`KineticCollision.footprintInto(robotConfig, x, y, rotDeg, out)` is pure and allocation-free (read in code).
`RuleGuards` uses it for the G402 check: the footprint predicted 0.3 s ahead [est] must stay on our half with the
0.5 in margin. Tag: INTEGRATE (the rule itself stays BUILD).

### 16.6 Live path planning (the plan; the user's answer: "Kinetic plans paths on the fly")

Tag: INTEGRATE (`INTEGRATION.md` 3(c): live on-robot planning with `KineticAuto.pathfindTo(x, y, rotationDeg[,
autoPeriod])` and `KineticPathfinder`). An earlier draft of this file removed live planning; that went against the
user's answer and is reversed here.

- **What is planned live:** every re-plan after a bump, a block, or a missed pickup, and every goal that is not a
  stored node: a spill cluster, a seen ball group, a detour around a partner that is in the way.
- **Partner avoidance (BUILD, request G31):** each re-plan copies the static `KineticProject` and adds a
  `KineticKeepOut.circle` at the partner's live pose (from the webcam or wall sensors) or its declared lane position,
  radius about the partner's half-diagonal plus a margin [TUNE] (`ROADMAP.md` item 2). Time windows stay in Queen
  Bee's `LegGraph` costs.
- **Where it runs (the one pathfinder rule, `ARCHITECTURE.md` 5.2):** while AUTO or TeleOp is RUNNING the pathfinder
  **never runs on the OpMode thread** (a call builds a 71 x 71 grid and can take tens of ms, during which the drive
  and turret hold their last command). INIT only on the main thread (one call per request, never per loop). TeleOp
  assists and AUTO re-plans use the `ComputeWorker` after the G22 two-thread test passes (one instance per thread)
  and only for a use whose FL-03 hub p99 (full loop running) is under that use's deadline (AUTO re-plan 150 ms,
  TeleOp assist 250 ms [est]); otherwise the leg library (16.3) or `RoadPlanner`'s cache. The result is a logged
  worker input, so replay never re-runs it.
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
deadline(waitUntil(() -> state.heldCount() == 0), waitSeconds(3.0)) ...
// COLLECT: drive a leg while collecting, stop at 4 held or 4.0 s
deadline(race(waitUntil(() -> state.heldCount() == 4), waitSeconds(4.0)), runUntil(collectGoal, legDone))
```

[VERIFY the exact `deadline` and `race` argument order in the pinned API.] `CommandTickAllocTest` ticks a 3-level tree
10,000 times and requires 0 bytes per tick; if it fails, a small Queen Bee command core (about 100 lines, BUILD)
replaces the trees, with the same named-command names.

### 17.2 Named commands

Registered in `QbCommands.registerAll` with `KineticNamedCommands.register(name, factory)` (a fresh command per use),
and described in `kinetic.project.json` `namedCommands` with `previewSeconds` so the Auto Builder timeline shows them:

| Name | What it does | Ends | previewSeconds [est] |
|---|---|---|---|
| `qb.leave` | Confirms LEAVE (pose past the line) | Pose test | 0.0 |
| `qb.prespin` | Flywheel to the next shot's speed | At speed or 1.5 s | 1.0 |
| `qb.collect` | COLLECT goal | 4 held or 4.0 s | 2.0 |
| `qb.collectGarden` | Corner routine in the GARDEN | 4 held or 5.0 s | 3.0 |
| `qb.collectLoading` | LOADING ZONE pickup | 4 held or 4.0 s | 2.5 |
| `qb.score` | SCORE until empty | 0 held or 3.0 s | 1.5 |
| `qb.scoreOne` | One ball | One S2 edge or 1.0 s | 0.4 |
| `qb.flower` | Dock, insert, drain, stow (empty robot only) | Stowed or 5.0 s | 3.1 |
| `qb.waitTip` | Wait for the HIVE tip seen by the camera | Tip seen or 6.0 s | 2.0 |
| `qb.park` | PARK goal | Parked or 3.0 s | 1.5 |
| `qb.stow` | Everything to safe | Stowed or 1.0 s | 0.5 |

Names are cleared in `KineticSetup.afterOpMode()`. `KineticAuto.load(name)` and `KineticAuto.setAlliance(...)` are
called only by `AutoSelector` so the app shows the same choice (bug B1 means Kinetic choosers cannot be trusted in
competition mode).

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
own loader would take the newer SD-card copy, so Queen Bee reads the asset itself). Whole routes as `.kauto` wait for
G3 and G13.

## 18. Tuning tests and tools

| Tool | Tag | Queen Bee use |
|---|---|---|
| 18.1 Mechanism Tuning OpMode and Mechanisms page | INTEGRATE | Section 11.4 |
| 18.2 Drive Tuning page and OpMode | INTEGRATE now; more in 1.10.0 | Section 12 |
| 18.3 Flywheel tuner | INTEGRATE | Flywheel speed-up, spin-down, burst dip; sets the at-speed band |
| 18.4 Shot session | INTEGRATE | Make-rate tests and the slow-motion video sessions; the note field holds (BUILD; requests G20 and G6) `piece=<POLLEN or NECTAR> miss=<predicted in> conf=<0-100>` written by the robot as a status line the operator copies [VERIFY whether the session can read a robot topic] |
| 18.5 Model check, Step response | INTEGRATE | On recordings of lift, flywheel, and turret steps |
| 18.6 Test Day checklists | INTEGRATE | `docs/ROBOT-CHECK.md`, `docs/PRE-MATCH.md`, every FieldLab test, every beta test (section 27) |
| 18.7 Device Tester and its sensor watch (`TesterWatch`: at most 4 sensors, 10 reads per second each, 2 s expiry, read on the OpMode thread) | INTEGRATE when the pin includes `item/dg` (1.9.0) | `PortCheck` stays until the watch covers every Queen Bee sensor kind (Color V3, REV 2m, analog lasers, break-beam, Axon feedback, Through Bore on a motor port); beta QB-BT-05 decides |
| 18.8 Pre-match self-check | WAIT 1.9.0 | Adapter `SelfCheckFlags`: Robot Check publishes `Check/<Step>/Pass` booleans for an Indicator grid |
| 18.9 Shot table panel | Not used as a shot model | A small measured check table stays only as a test fixture |
| 18.10 App trajectory estimate | Not used | Queen Bee's flight model is the model (it is deliberately simple in Kinetic) |

## 19. Competition mode and `MATCH_LOCK`

Tag: INTEGRATE (v1.8.3).

- **What Kinetic does** (read in code and notes): turned on by the Driver Station OpMode **Kinetic Competition Mode**
  (writes or deletes the flag file `/sdcard/FIRST/kinetic.competition`), the flag file, or
  `Kinetic.competitionMode(true)`. The server stops (a connected laptop is dropped within 250 ms; port 5810 closes),
  every call returns after one check, inputs return defaults. Still working: tunables and saved values, mechanism
  control math, the pose estimator, log lines to the robot log [VERIFY against INTEGRATION.md].
- **What Queen Bee does:**
  1. No behavior depends on a laptop value (section 4, `ArchitectureTest`).
  2. **Match builds turn competition mode on themselves, and keep it on for the whole match (R704).** In a
     `MATCH_LOCK` build, `QbAuto.init()` and `QbTeleOp.init()` call `Kinetic.competitionMode(true)`.
     **`QbAuto.stop()` does not clear it**, so the server stays off through the AUTO-to-TeleOp transition (part of
     the match). Only `QbTeleOp.stop()` (the match is over) or the pit OpMode `QbPitUnlock` calls
     `Kinetic.competitionMode(false)`; that clears only the code's own request, not the Driver Station OpMode's flag
     file (pinned `Kinetic.java`, near line 1800 [VERIFY the line at each re-pin]), so pit tuning works again after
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
  6. Pre-event checklist (Test Day): the Driver Station "Kinetic Competition Mode" OpMode run (flag file present),
     tuning snapshot empty or written to code **except the `DISABLE_` pit flags** (the one listed exception,
     `ARCHITECTURE.md` 7.1, shown in red at INIT and in Robot Check and read aloud by the drive coach), laptops off
     the robot Wi-Fi, Kinetic docs' rule citations checked against TU13 (bug B4).

## 20. Simulator and desktop runs

| Piece | Tag | How |
|---|---|---|
| Kinetic's own simulator (`robot/sim`, demo robot, `--profile drive`, `mechanisms`) | INTEGRATE as a training tool only | Students learn the Drive Tuning and Mechanisms pages before the robot exists; it does not run Queen Bee's code |
| Kinetic calls inside Queen Bee's desktop sim | INTEGRATE | The whole `com.kinetic` API runs on a desktop JVM (Kinetic's and the template's tests do this) [VERIFY against INTEGRATION.md]; no server is started; `KineticCommands.setClock` is the sim clock |
| Live view of Queen Bee's sim in the app | INTEGRATE through the internal `KineticCore` SPI, in one class (request G1 stays open for a public host, planned as an example host in 1.10.0 W21) | `sim/KineticSimHost` (test source set, excluded from the APK) starts `KineticCore` with its SPI setters: `KineticCore.get()`, `start(port, storageDir)`, `setRobotInfo`, `setOpModeControl`, `setDeviceProvider`, `setGamepadSource`. Marked **Moving**; re-checked at every re-pin by `KineticSimHostSmokeTest` (start, connect, stop). WPILOG per sim run (section 22) stays the record |
| Practice Match page fed by the team's sim | INTEGRATE through `KineticSimHost` when the page reads a connected robot's counts [VERIFY at M8] | Score sheet from the sim's referee |
| Public sim plant kit (motor model, drive, flywheel load, elevator, encoders, battery) | WAIT 1.10.0 for the mechanism plants (m3-testkit `KineticSimHardware`); BUILD the drive and ball plants (request G15) | Small Queen Bee plants in `test/sim/plants` until 1.10.0 |
| Monte Carlo speed | BUILD | Runs with `KineticPortOff` and competition mode on, so Kinetic calls cost one check each; the parity test proves this changes nothing |

Rule: only `sim/KineticSimHost` calls `com.kinetic.core`, and only on the desktop; `ArchitectureTest` allows that one
class by name and bans every other use. Because the SPI is internal (Moving), the class is small, has one smoke test,
and is the first thing checked at a re-pin. It switches to Kinetic's public host when one ships.

## 21. Robot 3D and the 3D shot view

| Piece | Tag | How |
|---|---|---|
| Robot model import, components, POIs, 3D Field page | WAIT 1.9.0 (item/r3d) for the app pages; `KineticRobot.poi` INTEGRATE (in the 7128e3c pin) | Queen Bee's own CAD (team-owned, never field CAD) exported as STEP with parts named `Turret`, `Hood`, `Lift`, `Shovel`, `Visor`, `Intake`; saved by the app as GLB plus `robot3d.json` (format `kinetic.robot3d/1`) in `assets/kinetic/robot/` |
| Components bound to topics | WAIT 1.9.0 | `Turret` rotates about +Z bound to `Turret/Measured` (deg); `Lift` slides +Z bound to `Lift/Measured` (in); `Hood` to `Hood/Measured`; `Shovel` to `Shovel/Measured`; `Visor` to `Visor/Measured` |
| POIs | WAIT 1.9.0 | `ShooterExit` (shooterExit, at turret 0 and lift 0), `Limelight` (camera, with field of view), `WallFront`, `WallLeft`, `WallRight`, `WallRear` (sensor), `IntakeMouth` (intake), `COM` (centerOfMass) |
| POI check | BUILD test | `RobotPointsTest` compares every POI with `QbConfig` within 0.1 in and 1 deg [est]. `KineticRobot.poi` reads files only after Kinetic has started, so the desktop test parses `robot3d.json` with a small JSON reader until request G27 adds a pure parse |
| POI that moves with the turret and lift | BUILD (request G2) | Queen Bee computes the live exit point (`ShotInputs`) and publishes `Shot/ExitPoint` |
| Robot-published 3D shot prediction | WAIT 1.9.0 (r3-types draws a game-piece `[x, y, z, ...]` array in inches); the curve topic stays request G2 | `Shot/Arc3d` (60 points), `Shot/ExitPoint`, `Shot/*` numbers, published now (the arc logged only at shots); the app's own arc (from flywheel speed, aimed at the nearest cell) is not used for tuning |
| Official field CAD import | Kinetic's local feature | Never in the Queen Bee repo; the public-repo guard blocks it |
| GLB size | BUILD guard | Robot GLB under 20 MB [est], or it stays out of the repo |

## 22. Logs, recordings, and WPILOG

| Piece | Tag | How |
|---|---|---|
| Kinetic recordings (laptop side), Replay, marks, WPILOG export | INTEGRATE (practice) | Practice review; shot sessions |
| Open file for `.wpilog` | INTEGRATE | Opens Queen Bee's robot and sim logs |
| On-robot input log (SD card, WPILOG, works in matches) | BUILD (on-robot logger not planned; request G11) | `InputLog`, `LogWriterThread` (ARCHITECTURE 15) |
| Deterministic input replay | BUILD (idea F7 offered to Kinetic) | `ReplayHarness` |

**Writing WPILOG that Kinetic draws** (read in Kinetic's app code, [VERIFY against INTEGRATION.md]): `LogSchema` writes
- entry names `"/" + topic name` (for example `/Field/Robot`);
- poses as `double[] [x, y, headingRad]` in meters, with metadata `{"source":"kinetic","kind":"pose","units":"m",
  "frame":"pedro","role":"<role if any>"}` (the fourth pose element is not exported);
- other entries with `{"source":"kinetic","units":"<units>","role":"<role>","group":"<group>"}` where set;
- marks as records in one string entry `Kinetic/Marks`, each `{"kind":"note","label":"Shot 3"}` [VERIFY which mark kinds
  exist beyond `note`];
- timestamps in microseconds from the first record.

Queen Bee-only entries (`Inputs/*`, `Outputs/*`, `Worker/*`, `Tuning/*`) use plain types; Kinetic shows them as numbers.
`WpilogKineticImportTest` checks the writer's bytes against a small fixture of the format above; beta test QB-BT-08
opens a real file in the app.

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
| 9 | Game counts | roles `heldCount`, `launchCount`, `scoreCount` with meta | INTEGRATE | `Publisher` | 10 |
| 10 | Practice Match clock and chips | App | INTEGRATE | none | 10 |
| 11 | Practice match scoring, expansion envelope, match tools | App (item/practice2) | WAIT 1.10.0 | none | 10 |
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
| 27 | Limelight video, color tuner, MJPEG proxy | App, `Kinetic.camera` | INTEGRATE (v1.8.3), practice only | none | 14 |
| 28 | Field drawing | `Kinetic.field`, `path`, `targetPose` | INTEGRATE | `FieldDraw` | 15 |
| 29 | Project file and keep-outs | `KineticProject.parse`, `activeKeepOuts`, `KineticKeepOut` | INTEGRATE | `emit.py`, `buildLegs` | 16.1 |
| 30 | Pathfinder, trajectory, collision (live on the robot and on the desktop) | `KineticPathfinder.find`, `KineticAuto.pathfindTo`, `KineticTrajectoryGenerator.generate`, `KineticCollision.check`, `KineticKeepOut.circle` | INTEGRATE | `PathService` (live), `buildLegs`, `LegLibrary` (cache) | 16.3, 16.6 |
| 31 | Footprint check at run time | `KineticCollision.footprintInto` | INTEGRATE | `RuleGuards` | 16.5 |
| 32 | Frames | `KineticFrames.toPedroInto`, `flipPose` | INTEGRATE | `FieldFrames` (known-answer tests) | 16.4 |
| 33 | Path files | `KineticPath.parse`, `KineticPath` fields | INTEGRATE | `KineticToPedro`, `exportKpaths` | 16.4, 17.4 |
| 34 | Kinetic paths followed by Pedro | none | BUILD (requests G3, G17, G18) | `KineticToPedro` | 16.4 |
| 35 | Pathfinder on the worker; reusable grid | one instance per thread | INTEGRATE after the G22 two-thread test; grid reuse is request G21 | `PathService` | 16.6 |
| 36 | Commands and named commands | `KineticCommands.*`, `KineticCommand`, `KineticNamedCommands.register/clear`, `setClock`, `nowS` | INTEGRATE | `TaskExecutor`, `QbCommands` | 17 |
| 37 | Auto choice shown in the app | `KineticAuto.load`, `setAlliance` | INTEGRATE (display only) | `AutoSelector` | 17.2 |
| 38 | Competition-safe auto choice | none | BUILD (request G13, bug B1) | `AutoSelector` | 17.2 |
| 39 | Route display | `Kinetic.route(...)`, `routeStep` | INTEGRATE | `RoutePublisher` | 17.3 |
| 40 | Planner candidates view | none | BUILD (request G12, with AP-2 merged) | `gaps/CandidatesTopics` | 17.3 |
| 41 | Flywheel tuner, Shot session, Model check, Step response | App | INTEGRATE | procedures | 18 |
| 42 | Two pieces and predicted miss in shooter tools | none (shot analytics WAIT 1.10.0) | BUILD (requests G6, G20) | `ShotRecord`, note field | 18.4 |
| 43 | Test Day | App (Markdown) | INTEGRATE | `docs/*.md`, `RobotCheckScript` | 18.6 |
| 44 | Device Tester sensor watch | `TesterWatch`, `KineticDeviceTester` | INTEGRATE (in the pin) | `PortCheck` until KB-05 shows the watch covers Queen Bee's sensors | 18.7 |
| 45 | Pre-match self-check | App | WAIT 1.9.0 | `gaps/SelfCheckFlags` | 18.8 |
| 46 | Competition mode | `isCompetitionMode`, `competitionMode`, the Driver Station OpMode | INTEGRATE | `KineticPort`, `MATCH_LOCK` | 19 |
| 47 | Override count and snapshot | internal only | WAIT 1.10.0 (settings snapshot) | `TuningShadow` count | 8.4 |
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
| 60 | Safety preamble in library OpModes | none | BUILD (request G26) | procedure 27.3, `BetaGuard` | 11.4 |
| 61 | Lights | template pattern (MIT) | BUILD | `Leds` | ARCHITECTURE 21 |
| 62 | Shot physics, planner values, HIVE and FLOWER models, superstructure, clearance map, wall and contact fusion, sim game model, booklet, input log and replay | never Kinetic | BUILD (game- or robot-specific) | many | ARCHITECTURE |

## 24. Kinetic cost budget and its tests

| Measure | Match (competition mode on) | Practice | Test |
|---|---|---|---|
| Kinetic calls per loop | at most 60 [est], each one check | about 150 [est] | `KineticMatchCostTest`, `PracticePublishBudgetTest` (both use `KineticPortCounting` plus a call counter around `Publisher`) |
| Time per loop on the hub (p95) | 0.1 ms [est] | 1.5 ms [est] | `QbHubBenchmark` on the hub; `CpuBudgetTest` on the desktop times the hub factor |
| Allocation per loop | 0 bytes | at most 4 KB [est] (Pedro adapter at 10 Hz, pose arrays when they change, `Kinetic.inputs` slices with changes) | `ZeroAllocTest`, `PracticeAllocBudgetTest` (ThreadMXBean, the template's method) |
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
| G7 | `opmodes/tuning/QbTurretTuning`: drives the same `KineticMechanismControl` with step and sweep tests on blocks, through `BetaGuard` limits | 150 lines | Tune the turret on the Mechanisms page |
| G9 | (dropped in the fix pass: the estimator's own `send()` publishes the fused pose with its role) | 0 lines | none |
| G10 | `gaps/WallRayDrawing`: rays as field lines, 5 Hz | 60 lines | Range-sensor role |
| G12 | `gaps/CandidatesTopics` | 30 lines | Planner role |
| G19 | `gaps/LoopSectionTopics`: section p95 and transaction counts | 50 lines | Kinetic's section timers |
| G23 | The listener half of `TuningShadow` | 20 lines | Loop-boundary apply with sequence numbers |
| G25 | Override count from `TuningShadow` | 20 lines | `Kinetic.tuningOverrideCount()` |
| 1.9.0 self-check | `gaps/SelfCheckFlags` | 40 lines | Kinetic's self-check page |

Not adapters (they stay): `AutoSelector` (needed even after G13), `InputLog` and `ReplayHarness` (BUILD), the
desktop sim (BUILD), `GateCrank`, `TagUpdate`, the camera chain and tag solve and `RangeLayer` (BUILD beside the INTEGRATE estimator, 13).

## 26. Requests, bugs, and ideas for Kinetic

The full, generic text (use case, proposed API, priority, temporary adapter) is in `kinetic-requests.md`. Summary:

| Id | Short name | Priority | Queen Bee adapter |
|---|---|---|---|
| G1 | Public desktop host for a team's own sim | P2 | `KineticSimHost` (internal SPI) and WPILOG per sim run |
| G2 | Robot-published shot prediction and moving POIs | P2 | `ShotPredictionTopics` |
| G3 | External follower for KineticAuto, `followPath(KineticPath)` | P2 | `KineticToPedro` |
| G4 | Tag a release with inputs and robot POIs | P3 (roadmap may answer) | the pin |
| G5 | Moving camera pose per frame | P2 | `TagUpdate` math |
| G6 | Two game pieces in shooter tools | P2 | note field |
| G7 | Position mechanism on continuous servos with an external encoder | P2 | `QbTurretTuning` |
| G8 | Indexer mechanism type | P3 | rollers and servo positions |
| G9 | Public pose call with a role | P2 (no longer needed by Queen Bee) | none (adapter dropped) |
| G10 | Range sensors on the Field widget | P2 | `WallRayDrawing` |
| G11 | On-robot log in competition mode, listed afterward | P3 | `InputLog` |
| G12 | Planner candidates view | P3 | `CandidatesTopics` |
| G13 | Competition-safe auto selection | P1 | `AutoSelector` |
| G14 | Docs: current Team Update | P3 | none |
| G15 | Public sim plant kit | P3 | own plants |
| G16 | Read, decide, write order in the template | P3 | own order |
| G17 | `KineticAuto.start` with an external drive | P3 (folded into G3) | not used |
| G18 | Public access to the loaded auto's paths | P3 (folded into G3) | own reader |
| G19 | Loop section timers and transaction counts | P2 | `LoopSectionTopics` |
| G20 | Shot session: predicted miss and piece type fields | P2 | note field |
| G21 | Pathfinder with a reusable grid (no allocation per call) | P2 | live calls one per request; allocation counted |
| G22 | Thread-safety statement for the planning classes | P1 (docs) | one instance per thread, proved by a two-thread JUnit test |
| G23 | Tunable changes applied at a loop boundary with a sequence number | P2 | `TuningShadow` |
| G24 | Config hash on saved tuning | P2 | description tag, red list |
| G25 | Public override count and snapshot | P2 | own count |
| G26 | Safety preamble for library OpModes that move hardware | P1 | procedure |
| G27 | Pure parse of `robot3d.json` for desktop tests | P3 | small JSON reader |
| G28 | Allocation-free pose publishing | P3 | publish poses at 10 Hz |
| G29 | Library build id and copy manifest | P2 | own manifest |
| G30 | Goal velocity input for tracking position controllers | P2 | field-lock feedforward outside |
| G31 | Partner and dynamic obstacles with time windows in the pathfinder (was AP-1) | P2 | `PartnerKeepOut`, `LegGraph` |
| G32 | Model-based flywheel speed estimate for low-count encoders (was NEW-1) | P3 | `WheelSpeedObserver` |
| K8 | Answer to "a small test-only field app": a separate robot-side app of measurement OpModes; from Kinetic only Test Day cards plus recordings | P3 | FieldLab |
| B1 | Choosers return defaults in competition mode, so the template's auto runs the first auto for the default alliance | P1 | `AutoSelector` |
| B2 | Version string cannot tell copies apart | P2 | manifest |
| B3 | Template commit message names a different commit than the copy | P3 | none |
| B4 | Docs cite an old Team Update | P3 | none |
| B5 | `Kinetic.pose` allocates per call; odometry handle per change | P3 | 10 Hz publishing |
| B6 | `TunableListener` thread not documented; two Javadocs disagree on which changes call it | P3 | `TuningShadow` diff |
| F1 to F16 | Patterns from FRC practice (named reject reasons, readiness gates, input replay, loop budgets, self-test steps, clearance corridors, multi-turn turret, shoot-on-the-move helper, driver frame, filtered goal points, round-robin health checks, control modes with a manual mode, CI template, docs patterns, direction hints on tunables, build provenance) | P3 | none needed |

## 27. Beta testing for Kinetic (Queen Bee is the beta robot)

### 27.1 Scope and gate

The user: Queen Bee is the beta test robot for every Kinetic feature that needs real-robot, on-field, or
robot-connected testing, on the pre-release pin. Kinetic's `BETA-TESTS.md` is now FINAL; its KB tests are the
authority. The `QB-BT-nn` cases below were written before it and are kept as Queen Bee's extra repro detail; each one
now names its KB id (map in 0.1), and where Kinetic's KB steps and a QB-BT step differ, Kinetic's steps win.

**When:** tests need Queen Bee's own Control Hub with the Queen Bee app. The user's rule keeps the Queen Bee app off the
team's StarterBot hub, so tier H tests start when Queen Bee's own hub exists (possibly before the robot is built)
[VERIFY with the user], and the rest at M9. No KB test runs on the StarterBot: the user's rule allows only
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
    public static BetaGuard begin(String testId, Tier tier, boolean kineticDriven, Telemetry ds);
    /** In init_loop(): true once the person confirmed every prompt with A. */
    public boolean confirmed(GamepadInputs pads);
    /** Every loop: clamps every motor and servo power through the CachedMotor and CachedCrServo global clamp. */
    public double clamp(double power);            // |power| <= 0.6 (StarterBot Robot Check rule)
    /** Every loop: true means stop now (any gamepad button pressed, MATCH_LOCK on, or the OpMode timer past the limit). */
    public boolean mustStop(GamepadInputs pads);
}
```

  Prompts: tier ON_BLOCKS "Robot on blocks, wheels off the floor? (A)"; ON_FLOOR and ON_FIELD "Floor test: is the user
  present and the area clear? (A)"; `kineticDriven` "Kinetic session told before this Kinetic-driven motion? (A)".
  Refusals: `MATCH_LOCK` on; competition mode on (a match setup); a HUB_ONLY test asks for any power. Every motion test
  has a time limit (30 s default [est]).
- `kinetic/beta/BetaLog`: writes the run record (test id, pin commit, Queen Bee build hash, date, tier, measured numbers,
  pass or fail, notes) to the input log and to `/sdcard/FIRST/queenbee/beta/<id>_<date>.json`, marks the start and end
  with `Kinetic.mark`, and shows a one-line summary the team copies into `docs/kinetic-beta-results.md`.
- `BetaGuardTest`: every prompt, the clamp, the stop on any button, the refusal under `MATCH_LOCK`, and that no class in
  `opmodes/beta` is `@Autonomous`.

### 27.3 Procedure and safety (firm, from the user)

1. Anything that moves runs **on blocks** unless the test needs the floor.
2. **The user is present** for any motion.
3. **Nothing runs during a match** (R704, R904): never at an event's competition time; `MATCH_LOCK` builds refuse
   every beta OpMode.
4. **The Kinetic session drives only the Kinetic app, never the Driver Station.** Every Kinetic-driven motion runs
   inside an OpMode a person started on the Driver Station (a Queen Bee beta OpMode or Kinetic's own library OpMode).
5. **Message the Kinetic session before any Kinetic-driven test that moves a motor or servo** (Mechanism Tuning, Drive
   Tuning, Device Tester motor or servo commands, QB-BT-09 to QB-BT-15).
6. Kinetic's library OpModes are not under `BetaGuard`, so before each one the team reads the Test Day checklist
   `docs/beta/LIBRARY-OPMODE-SAFETY.md`: blocks or floor, the user present, the Kinetic session told, a hand on the
   Driver Station stop, and the mechanism's hard stops checked by hand first.
7. A failed safety step ends the test; the result is "not run" with the reason.

### 27.4 Recording and reporting

- `docs/kinetic-beta-results.md`: one table row per run (date, test, Kinetic pin, Queen Bee build, tier, result, raw
  numbers, notes) and a free section per failure with the full repro. Raw robot numbers are allowed only there.
- To the Kinetic session: a short report per finding with generic wording and round numbers (for example "a 4-motor
  drive at about 50 Hz" rather than robot names or exact counts), the pin commit, steps, expected, actual, and logs on
  request. Bugs get the next B number in `kinetic-requests.md`.

### 27.5 The test cases

Changed 2026-12-11: Kinetic is redesigning its pages, and Queen Bee must not depend on today's page steps. So each case
below names only the KB id, the goal, the preconditions, the safety, and the numbers to record. **The steps are
Kinetic's, in its `BETA-TESTS.md`** (which Kinetic revises); the KB test's own pass line wins. Tiers: A hub only
(nothing moves), B on blocks, C on the floor, D on a field. Record the battery volts at the start of every B, C, or D
run. Every B, C, and D run: the user present, `BetaGuard` (0.6 power clamp, stop on any button), never with
`MATCH_LOCK`, and the Kinetic session messaged before any Kinetic-driven motion (27.3).

| Case | KB | Goal | Tier and preconditions | Safety | Numbers to record |
|---|---|---|---|---|---|
| QB-BT-01 | KB-45 | Inputs publishing cost on a hub | A | none (nothing moves) | p50, p95, max per call; bytes allocated; unchanged, changed, competition mode |
| QB-BT-02 | KB-11 | Competition mode really stops the server | A; laptop connected | none | drop time; port 5810 state; Queen Bee's INIT line |
| QB-BT-03 | none | Tunables round trip and logging | A; `QbTeleOp` running | none | loop index of the logged change; listener thread; saved value after restart |
| QB-BT-04 | KB-13 | Robot POIs from APK and storage | A; pin includes r3d | none | which copy wins in each order; same in competition mode |
| QB-BT-05 | KB-05 | Device Tester sensor watch on Queen Bee's sensor kinds | A; pin includes dg | none | which kinds report; watch limit; expiry time |
| QB-BT-06 | KB-02 | Loop time agreement | A | none | Kinetic loop ms vs `LoopTimer` p50 and p95 |
| QB-BT-07 | KB-46 | Battery and hub topics | A; meter on the battery | none | three voltages |
| QB-BT-08 | KB-29, KB-12 | WPILOG round trip | desktop | none | pose round-trip error; marks present |
| QB-BT-09 | KB-26, KB-53 | Flywheel model fit | B; shooter guard on, no ball unless the user allows a hand feed (29 item 4) | Kinetic-driven; user at the stop | kS, kV, kA; R squared; suggested at-speed band; time to band |
| QB-BT-10 | KB-50, KB-24 | Lift model fit | B; shovel stowed, turret in its clearance band | Kinetic-driven; user's hand at the stop | kS, kG, kV, kA; overshoot; soft-limit margin |
| QB-BT-11 | KB-50, KB-24 | Servo positions with feedback | B | Kinetic-driven | feedback voltage vs angle fit; stored positions |
| QB-BT-12 | KB-50 | Turret control (not `continuous()`, soft limits -190 to 190) | B | 0.6 clamp | rise time, overshoot, steady error |
| QB-BT-13 | KB-23, KB-27 | Device Tester outputs | B | Kinetic-driven | the tester's power limit (evidence for G26) |
| QB-BT-14 | KB-30, KB-31 | Drive tuning with the Pedro 3 follower | C; clear area | Kinetic-driven; user present | suggested values; validation end error |
| QB-BT-15 | KB-56 | Pedro adapter rate and cost | C | user present | allocation per loop; loop p95 at every loop vs 10 Hz |
| QB-BT-16 | KB-41, KB-08 | Pose estimator with turret-corrected vision: SHADOW, then APPLY (LOC-B1, the last step of the APPLY gate) | D at 0.5 m/s | user present | static error at 3 measured spots; decision counts; correction trace after each fold in APPLY |
| QB-BT-17 | KB-43, KB-44 | Vision page and color tuner | D, practice only | none beyond D | latency and capture age vs the Limelight's own; balls classified of 20 |
| QB-BT-18 | KB-55 | Auto Builder files to the robot | D | `MATCH_LOCK` behavior checked | which copy is used; collision warnings vs `buildLegs` |
| QB-BT-19 | KB-57, KB-60 | Practice Match counts | D | user present | chip counts vs a person counting |
| QB-BT-20 | KB-51, KB-06 | Robot Check in Test Day | B | as each step says | step ids and order match; export complete |
| QB-BT-21 | KB-59, KB-13 | 3D field with the robot model | D; 1.9.0 app pages | user present | component error; shot arc differences (evidence for G2) |

### 27.6 Re-test on every re-pin

| Kinetic area changed in the new commit | Re-run |
|---|---|
| Topics, inputs, competition mode | KB-45, KB-11, KB-02 (old QB-BT-01, 02, 06) |
| Tunables | QB-BT-03 (Queen Bee's own) |
| r3d | KB-13, KB-59 (old QB-BT-04, 21) |
| dg (Device Tester, watch) | KB-05, KB-23 (old QB-BT-05, 13) |
| Mechanism control, Mechanisms page | KB-50, KB-24, KB-26, KB-53 (old QB-BT-09 to 12) |
| Drive tuning, adapters | KB-30, KB-31, KB-56 (old QB-BT-14, 15) |
| Vision, estimator | KB-41, KB-08, KB-43 (old QB-BT-16, 17) |
| Auto Builder, project files, practice | KB-55, KB-57, KB-60 (old QB-BT-18, 19) |
| Logs, WPILOG | KB-29, KB-12 (old QB-BT-08) |
| `KineticCore` SPI (sim host) | `KineticSimHostSmokeTest` |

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
   on the team hub either way)? Recommended: yes; nothing moves.
2. FieldLab on the StarterBot (ARCHITECTURE decision 10) covers only Queen Bee's robot-agnostic field measurements,
   never a KB test. Is that the right line? Recommended: yes.
3. Match builds turn Kinetic's competition mode on in `init()`; only `QbTeleOp.stop()` or the pit OpMode clears it, never
   `QbAuto.stop()`, and the event checklist requires the Driver Station flag file (section 19). Recommended and the
   default: yes (R704). The alternative is that `AutoSelector` refuses to arm while it is off.
4. KB-26 (old QB-BT-09): may one ball be fed by hand during the burst test on blocks, firing into a net? Recommended:
   only with the user's hand at the Driver Station stop and safety glasses on.

For the Kinetic session (generic wording in `kinetic-requests.md`, section Q). Answered by the final files: K1 (the
copy command, `INTEGRATION.md` 2.4; r3d and dg are in 7128e3c) and K5 (releases, `ROADMAP.md` 4; section 0.1). Still
open:
- K2. Which Kinetic app build to run with each pin (protocol compatibility).
- K3. One instance per thread for the planning classes (G22), and the threads that call `TunableListener` (B6).
- K4. Allocation of command trees per tick and of `Kinetic.inputs` with changes (KB-45 measures on a hub).
- K6. How the Drive Tuning page finds a team's own Pedro 3 follower constants class (pages are being redesigned).
- K7. Whether a role set with `Kinetic.topic(name).role(...)` on a pose topic is honored (G9 adapter).
- K8. The "small test-only field app" question, answered (FieldLab).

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
    `KpathRoundTripTest`, `WpilogKineticImportTest`, `BetaGuardTest`, `RobotPointsTest`.
12. **Section 22 (M8):** the POI test parses `robot3d.json` itself (`KineticRobot.poi` needs Kinetic started) until G27.
13. **Section 14 (requests):** gaps now run G1 to G30 and bugs B1 to B6 (new: G21 to G30, B5, B6), plus ideas F1 to
    F16; ARCHITECTURE 24's "five questions" become K1 to K7 here.
14. **Section 24 (open decisions):** add the four user items in section 29 above.
15. **Section 3 (repository layout):** add `tools/kinetic/pin.py` (adds the `sha256=` line to `kinetic.pin`),
    `data/auto-poses.json` (key poses for `buildLegs`, measured field numbers only), `docs/beta/LIBRARY-OPMODE-SAFETY.md`
    (the Test Day checklist before Kinetic's library OpModes), and `ControlsLabels` in `config` (or `kinetic`); and the
    Gradle tasks `exportKpaths` beside `buildLegs`.
