# Requests to Kinetic from a robot team using the pre-release library

Status: OPEN LIST, updated 2026-12-11 after Kinetic's FINAL integration guide, roadmap, and beta-test list (the
pre-release library commit 7128e3c, library tree 7eaa9c5), and again on 2026-12-12 after Kinetic's one-person testing
spec (`SOLO-TESTING-SPEC.md`), Kinetic's triage of the simulator report (`SIM-TAKEAWAYS-TRIAGE.md`), and two
research reports (simulators, championship code); G38 to G42 were added in a second 2026-12-12 pass. Kinetic's FINAL
answers (`REQUESTS.md`, 2026-12-12) are recorded in "Kinetic's answers" below, which wins over any older status
line in this file. On 2026-12-14 the team moved to the pre-release library commit de5542d (library tree f6947a8);
what it delivers is in "Delivered at de5542d" below, which wins over older lines for the ids it names. For the
Kinetic Dashboard session. Answers go in the Kinetic
session's own reply file (`REQUESTS.md`, as `INTEGRATION.md` 6 says). The "Status" section below records what the
final files already answered. Ids are stable: nothing is renumbered, and closed or withdrawn ids stay listed.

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
| G1 | Public desktop host so a team's own sim shows live in the app (with a truth-pose role) | P2 |
| G2 | Robot-published shot prediction for the 2D and 3D views, and POIs that move with a component | P2 |
| G3 | External follower for KineticAuto, and `followPath(KineticPath)` | P2 |
| G4 | A release that includes inputs publishing and robot POIs | Answered |
| G5 | Moving camera: a robot-to-camera pose per frame | P2 |
| G6 | Two game pieces in the shooter tools (the app parts; per-element launch counts already exist) | P2 |
| G7 | Position mechanism on continuous servos with an encoder on another device's port | P2 |
| G8 | Indexer mechanism type | P3 |
| G9 | A public pose call with a role (team-made fused pose) | P3 |
| G10 | Range sensors on the Field widget | P2 |
| G11 | On-robot log in competition mode, listed by the Logs page afterward | P3 |
| G12 | Planner candidates view | P3 |
| G13 | Competition-safe auto selection (fixes B1) | Delivered (de5542d) |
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
| G25 | Public tuning override count and snapshot | P2 (Kinetic: PROPOSE for 1.10.0; its 1.10.0 settings snapshot does not cover it, so the team builds the count meanwhile) |
| G26 | Safety guards for library OpModes that move hardware | Mostly delivered (de5542d: the runner guard and the team-set power cap; the stall stop waits for the procedures to report power and speed) |
| G27 | Pure parse of `robot3d.json` for desktop tests | P3 |
| G28 | Allocation-free pose publishing | P3 |
| G29 | Library build id and a copy manifest | Answered |
| G30 | Goal velocity input for position controllers that track a moving target | P2 |
| G31 | Partner and dynamic obstacles, with time windows, in the pathfinder | P2 |
| G32 | Model-based flywheel speed estimate for low-count encoders (and a settle test in Measure) | P3 |
| G33 | Configurable `dt` cap and a long-gap event in mechanism controllers | P3 |
| G34 | Statistical gate, duplicate-frame guard, and innovation output in the pose estimator | P2 |
| G35 | Actual-versus-reference path trail with along-track and cross-track error | P2 |
| G36 | Follower tuning constants tracked by follower version (the heading constant) | P1 (a wrong suggested gain) |
| G37 | Motor-curve acceleration limits in the trajectory generator | P3 |
| G38 | A published pose with its uncertainty, drawn as an ellipse | P2 |
| G39 | Tag layouts that change at run time | P3 |
| G40 | A read of the correction the pose estimator absorbed, with a "found none" flag | P3 |
| G41 | Several named control maps shown for one OpMode | P3 |
| G42 | A test guard for a team's own OpModes that move hardware outside a match | Delivered (de5542d) |
| G48 | A pathfinder start or goal inside an inflated keep-out: plan out along the shortest exit | P2 |
| B1 | Choosers return defaults in competition mode, so the template's auto picks the first auto and the default alliance | Delivered (de5542d) |
| B2 | The version string cannot tell library copies apart | Answered (by design) |
| B3 | Template commit message names a different commit than the copy | P3 |
| B4 | Docs cite an older Team Update | P3 |
| B5 | `Kinetic.pose` allocates on every call | P3 |
| B6 | `TunableListener` thread not documented; two Javadocs disagree | P3 |
| B7 | The beta-test list's tier A header says "nothing moves", but two tier A tests command motors and servos | P2 |
| B8 | The default field size is not the game manual's value (a project file without `fieldSizeIn` uses it) | P2 |
| F1 to F16 | Patterns from FRC practice | P3 |
| K1 to K8 | Questions (all answered in Kinetic's FINAL reply; K7 withdrawn) | |
| T1 to T12 | Field tests the team can run for Kinetic | |

## Status after the final Kinetic files (2026-12-11, rechecked 2026-12-12)

What the team does now for each request. "Built by the team" means the roadmap plans no Kinetic item, so the team
keeps its own code and the request stays open. Sources: `INTEGRATION.md` (IG), `ROADMAP.md` (RM), `BETA-TESTS.md`
(BT), and `SOLO-TESTING-SPEC.md` (SOLO), all in Kinetic's handoff folder.

| Id | Answer from the final files | What the team does |
|---|---|---|
| G1 | Running a team's own OpModes in Kinetic's sim is not planned for FTC (IG 3(a)); an "other-simulator host" spike is planned for 1.10.0 (W21, m3-spike), and the step plan (an example host class) and the schedule (a docs note only) disagree (RM 3, Simulator) | Uses the internal `KineticCore` SPI from one desktop-only class, marked Moving, re-checked at every pin; request stays open |
| G2 | The 3D view draws game pieces from a `[x, y, z, ...]` array in inches in 1.9.0 (W23 r3-types; RM 4 item 16); RM 4 item 16 itself asks for a generic "3D trajectory" topic or role; IG 5 sketches a `ballPath` object type | Publishes that array; the curve topic and the moving POI stay open |
| G3, G17, G18 | No converter planned; the Pedro adapter only publishes (IG 3(d), RM 4 item 2); IG 5's own gap idea is `KineticDrivetrains.pedro(Object follower)`, which would answer this request | Built by the team |
| G4 | The pin has inputs publishing (ships 1.10.0) and robot POIs (ships 1.9.0) (IG 1.5) | Answered |
| G5 | The camera-pose helper is held (RM 3, Drive and localization) | Built by the team |
| G6, G20 | Shot analytics and heat map planned for 1.10.0 (RM 3, Shooter). The pinned `launchCount` role already takes `meta.element`, so per-piece launch counts need nothing new | Publishes one launch count per piece; builds the rest until then; uses Kinetic's if they cover it |
| G7 | TURRET control with `continuous()` exists; the wizard assumes a motor (IG 5); page tuning for continuous servos is not planned | Uses the control with soft limits, not `continuous()` (the turret has hard stops and a cable wrap); builds its own tuning OpMode |
| G8 to G13, G19, G23, G24, G28, G30 | Not planned | Built by the team; requests stay open |
| G9 | Not needed by this team any more: the pose estimator's own `send()` publishes the fused pose with its role (IG 4.1, Fusion) | Kept open at P3 for teams with their own fusion |
| G15 | Mechanism testkit (`KineticSimHardware`) in 1.10.0 (W21, m3-testkit; RM 4 item 15) | Waits for it for mechanisms; builds drive and ball plants |
| G21 | Live pathfinding is supported (IG 3(c)); grid reuse is not planned | Calls `KineticPathfinder.find` once per request, never per loop; request stays open |
| G22 | **Not answered by the final files** (Kinetic's FINAL reply answers it; see "Kinetic's answers"). The final files cover `put`, `topic`, `group`, and laptop inputs (any thread), builders (one thread per name), and `mechanismControl` (OpMode thread) (RM 4 item 10; IG 4.1); they say nothing about `KineticPathfinder`, `KineticTrajectoryGenerator`, or `KineticCollision` | Proved one instance per thread with its own two-thread JUnit test before it planned on a worker (superseded: it now uses Kinetic's statement, and the test is a re-pin check) |
| G25 | Settings snapshot planned for 1.10.0 (RM 3, Mechanisms); Kinetic's answer: it is a Device Tester snapshot and does not cover G25 | Builds the count itself; the request stays open |
| G26 | One-person testing Phase C (not built) plans robot-side guards in the library's test OpModes: stall and frozen-localizer stops, B and BACK stops, A to confirm, Driver Hub prompts, a per-trial A gate for full-power tests (SOLO 5); its timing is open (SOLO D6). Competition mode already stops a running test (pinned `KineticCore`) | Waits; a written checklist until then. Only the team-set power cap stays a request |
| G27 | The 1.9.0 "POI export to code" step (W22 r3-export) may make a plain constants class a test can read (IG 3(b)) | Small JSON reader until then; may close with 1.9.0 |
| G29 | Copy command and tree hash, with a `copyMatchesPin()` JUnit pattern (IG 2.4, 2.5) | Answered (the team uses `kinetic.pin`) |
| G31 | Partner and dynamic obstacles not planned (IG 3(c)); IG 5 sketches `KineticAuto.obstacle(id).circle(x, y, r).ttl(s)` or extra keep-outs per call | Built by the team (a keep-out circle added to a copy of the project per re-plan) |
| G32 to G37 | Not planned in the final files; see Kinetic's triage below for G34, G36, and G37 | Built by the team (G36: checked by hand) |
| G38 to G42 | New in the second 2026-12-12 pass; nothing in the final files or the one-person spec covers them (Phase C's guards and gamepad feedback are inside Kinetic's own test runner and internal package, so G42 is not covered) | Built by the team; requests stay open |
| K1, K2, K5 | Answered (IG 2.4 copy command; BT 1.1 which app build; RM 1 and 4 releases) | Closed |
| K7 | Withdrawn: it asked about the G9 adapter, which the team dropped | Closed |

**Kinetic's own triage of the simulator report (2026-12-11, `SIM-TAKEAWAYS-TRIAGE.md`).** These are recommendations
that wait for the user's plan amendments, not plan items yet, so every request below stays open until a plan item
names it. The team re-tags its adapter when one does.

| Request | Triage item | Recommendation |
|---|---|---|
| G1 (truth role) | K12-01, K12-02 | FOLD the example host facade and sim clock into W21 m3-spike; ADOPT-1.x a `truthPose` role with a dashed true-pose ghost (top six) |
| G2 (moving POI) | K12-03 | FOLD component parents and POIs that follow a component into W20 r3-comp (1.9.0) |
| G5 | K12-25 | FOLD `Poi.component`, a capture-time POI lookup, and an optional `cameraPose` role into W20 r3-comp (1.9.0) |
| G10 | K12-24 | ADOPT-1.x a small `KineticRangeSensor` drawing helper (second tier) |
| G15 | K12-28 | FOLD duty clamps and a fuse gauge into W21 m3-testkit |
| G19 | K12-18 | ADOPT-1.x a loop card with p99, overruns, a histogram, GC, and optional stage marks (second tier) |
| G34 | K12-22 | FOLD innovation, d², and a what-if gate into the app (W24 to W25); a library gate is ADOPT-2.x |
| G36 | K12-13 | FOLD the heading-constant fix and its display into W20 d3-ff (ranked first; the one-line fix could ship sooner) |
| G37 | K12-06 | ADOPT-2.x (about 2.1.0) |

**Competition mode (R704).** The team's match OpModes call `Kinetic.competitionMode(true)` in `init()`. The AUTO
OpMode's `stop()` does not clear it, so the server stays off through the AUTO-to-TeleOp transition; only the TeleOp
OpMode's `stop()` (the match is over) or a pit OpMode calls `competitionMode(false)`. That relies on the pinned
behavior that `false` clears only the code's own request and not the Driver Station OpMode's flag file
(the pinned `Kinetic.competitionMode` Javadoc; IG 1.1 lists only the call). Please keep that behavior, or say so in the reply if it changes.

## Delivered at de5542d (2026-12-14)

The requesting team re-pinned to `lib/qb-prerelease` de5542d (item/tpl's competition defaults plus the solo, r3d, and
dg library changes) and read the library diff from 7128e3c. Every change is additive; no call site had to change.

| Id | Delivered | Left open |
|---|---|---|
| B1, G13 | `KineticAuto.Options` `defaultAuto` and `defaultAlliance`: with no chooser choice (competition mode) the auto is the loaded one, else `defaultAuto`, else the first by name; the alliance is `setAlliance`, else `options.alliance`, else the chooser, else `defaultAlliance`. `KineticAutoOpMode`'s INIT picker in competition mode (gamepad 1 D-pad up and down for the auto, X for blue, B for red) and its `onInitLoop` and `onStop` hooks | The K11 follow-ups (start delay, "no camera" switch, a placed-at-start check) |
| G42 | The public `com.kinetic.KineticTestGuard`: tiers READ, HAND, STAND, WALK, HOLD; `drive` and `mechanism` forms; X, B, and BACK always stop; other keys stop unless exempt; the stall and frozen-localizer stop with Phase C's numbers; a cap never above the team's; a time limit; a refusal in competition mode; allocation-free per loop | None (the signature differs from the proposal, which only suggested one) |
| G26 | Solo runs in Kinetic's test runner get a `KineticTestGuard` (stop keys, time limit, competition-mode refusal) and rumble and light cues; `Kinetic.tuning.maxPower(x)` is the team-set power cap (0.1 to 1.0), shown at INIT ("Output cap 0.6 (Kinetic default)" with no call; the flywheel and roller Max speed test is exempt from the default only); `Kinetic.tuning.requireHold(true)` makes every powered test a hold-to-run | The power-over-cap and stall stops for drive and mechanism procedures (they do not report power and speed to the guard yet); `Kinetic.tuning.maxPower` reaching the drive procedures (see the gap below); a cap below 1 for the Device Tester's raw `power` command |
| G5 | The role `KineticRoles.CAMERA_POSE` (`cameraPose`) | No builder sets it; its array layout and units are not fixed yet; `Poi.component` |

**A behavior change teams should hear about.** With no `Kinetic.tuning.maxPower` call, the mechanism tests (Max
speed excepted) and Burst's feeder are now capped at 0.6. A team that tunes a flywheel at match speed with Kinetic's
tests must set its own cap, or the measured feedforward gains come from 0.6 power. Saying this in the release notes and
on the tuning pages' INIT line (it is there: "Output cap 0.6 (Kinetic default)") would help.

**A gap to report: the drive procedures ignore `Kinetic.tuning.maxPower`.** The `Kinetic.tuning.maxPower` Javadoc says
it caps every Kinetic test, but in de5542d only `MechanismTests`, Burst's feeder, and `KineticTestGuard` read the team
cap (`TuneLimits.powerCap`, `clampPower`, `teamMax`). The Drive Tuning procedures (`DriveTests`, `DriveRampTests`,
`DriveCoastTests`, `DriveFollowTests`, `DriveLoopTests`) use only their own `limits.powerCap`, so the 0.6 default and a
team's cap never reach them, while the runner's start note can still say the test runs at the team's cap. Please
either wire the drive procedures to the team cap (keeping 1.0 reachable for top-speed and coast runs) or narrow the
Javadoc and the start note to the tests the cap governs.

**Hold to run needs an app that does not exist yet.** `Kinetic.tuning.requireHold(true)` refuses every powered test
started by an app that sends no `params.run`, and no released app (1.8.3, main) sends it; only the unmerged item/solo
app does. The requesting team keeps it off until such an app ships. Please say in the release notes that turning it on
needs the matching app.

## Kinetic's answers (REQUESTS.md, FINAL, 2026-12-12)

Kinetic answered this list in its reply file `REQUESTS.md` (STATUS: FINAL, 2026-12-12, answering this file's commit
037966d against the pin `lib/qb-prerelease` 7128e3c). Kinetic read code and docs only; nothing was built or run. The
ids below keep this list's numbering. Where an item's own "Status" line further down and this section disagree, this
section wins.

**Verdict words (Kinetic's).** ANSWERED, CONFIRMED, FIXED, NOT-A-BUG, and ACCEPT: nothing waits on Kinetic.
BUG-CONFIRMED: Kinetic agrees, and the fix and its target are named. PLANNED: already in a Kinetic plan, with a lane
and a release. PROPOSE: a suggested change that waits for the Kinetic user's decision. TEAM-BUILDS: the team keeps its
own code, and the adapter named is the right one. DECLINE: Kinetic will not build it in the stated range.

**What the requesting team does now (Kinetic's "Act now" list, applied in the design).**
- **B1 (with G13):** choosers return their code default in competition mode, so a blue match can run red's flip. The
  team's match autos never use Kinetic's auto runner, so B1 cannot reach a match. The one OpMode that runs Kinetic's
  auto runner (a beta-test OpMode) gets its own INIT gamepad picker that calls `KineticAuto.load(name)` and
  `KineticAuto.setAlliance(a)`; both stick in competition mode. T9 runs with competition mode off. When the 1.10.0 fix
  arrives in a new pin, that OpMode sets `KineticAuto.Options` `defaultAuto` and `defaultAlliance` from the team's
  constants and the picker is removed.
- **B5 (G28):** the team never calls `Kinetic.pose`; its `KineticOdometry` handles already skip unchanged poses.
- **B4 (G14):** the team treats every TU11 citation in Kinetic's docs and season pack as stale and checks R704 and R904
  against the current manual itself.
- **B6:** `TunableListener` never runs on the OpMode thread; the team keeps its counter plus a per-loop copy (the G23
  adapter).
- **G36:** the installed v1.8.3 app suggests a Pedro heading kP about 2.31 times too high; the team keeps comparing
  it with Pedro's own tuner until it tests an app built from main 71740f7 or later.
- **G22:** the planning classes are safe off the OpMode thread (Kinetic's statement, below); the team uses that now,
  and keeps `KineticAuto`, the controllers, and `KineticAutoPlan` on the OpMode thread.
- **K1, B2, G29:** the pin stays 7128e3c, identified by the commit and tree in `kinetic.pin`, not by `VERSION`.
- **G17:** a pass-through drivetrain runs `KineticAuto.start(command)` with a team's own follower. The requesting team
  does not need it (it ticks its own command trees).
- **G31:** a partner keep-out today: a copy of the project with an extra `KineticKeepOut.circle(...)`, one `find` per
  re-plan. That is the team's adapter already.
- **G34:** duplicate frames are already refused when `addVision` gets the camera's real capture time.
- **G35:** actual against reference can be drawn today with `targetPose`, the Field widget's compare topic, and the
  `poseError` role.
- **K8:** the measurement app never hand-writes `tunables.json` or `server.json`, keeps file times on restore, and
  restores the competition flag file exactly.
- **B7:** KB-11 and KB-48 run their motion steps on blocks with the user present, and are skipped on a bare hub.

**Kinetic's G22 statement (usable now; the Javadoc, a docs row, and a two-thread test are PROPOSE for 1.10.0).**
`KineticPathfinder.find`, `buildGrid`, and `inflateIn`, `KineticTrajectoryGenerator.generate` and `tryGenerate`, and
`KineticCollision.check`, `checkPath`, and the geometry helpers are static, pure functions of their arguments; each
call allocates its own working data; the only static fields are constant arrays that are never written; `find` never
throws. None of these classes, nor `KineticProject`, `KineticPath`, `KineticTrajectory`, or `KineticPathSampler`,
publishes or touches `KineticCore` or `KineticAuto`. `KineticProject` and `KineticPath` are immutable and safe to share
read-only; the lazy lists in `KineticTrajectory.states()` and `KineticPathSampler.samples()` race benignly. Never
write a public array (`KineticKeepOut.points`, `KineticProject.linkedWaypoints` values, `Grid.blocked`, the public
static String arrays). `KineticAuto`, `KineticHolonomicController`, `KineticMecanum`, and `KineticAutoPlan` stay on the
OpMode thread.

**Kinetic's B6 answer.** Listeners run on a Kinetic server thread: the connection's reader thread for laptop edits,
saves, and reverts, and the broadcaster thread about once a second for values robot code assigned. Never on the OpMode
thread, and not when saved values are applied at registration (so `TunableListener`'s "or a saved override" is wrong).

| Id | Kinetic's verdict | Target release or owner | What the requesting team does meanwhile |
|---|---|---|---|
| G1 | PLANNED (host spike) + PROPOSE (example host class, truth-pose role) | 1.10.0 (m3-spike, W21; truth role W21 to W22) | Keeps its one desktop-only class on the internal `KineticCore` calls (`start`, `startOnFirstFree`), `KineticCommands.setClock` for sim time, and `Field/Truth` with no role; swaps to the example class when a pin has it |
| G2 | PLANNED (piece array, 1.9.0) + PROPOSE ("3D trajectory" type, component POIs); a library shot builder DECLINED | 1.9.0, item/r3d (r3-types W23, r3-comp W20) | Publishes the `[x, y, z, ...]` array now (seen in 3D from 1.9.0); the flight physics stays the team's |
| G3 | PROPOSE, M (follower interface, `followPath`) | W27 to W30 library lane or 2.1.0 | Keeps its segment-to-Bezier converter (Kinetic: correct) |
| G4 | ANSWERED | 1.9.0 and 1.10.0; both in the pin | Closed |
| G5 | PROPOSE (`Poi.component`, `cameraPose` role) + TEAM-BUILDS (estimator) | 1.9.0, item/r3d (r3-comp W20) | Solves the robot pose from the camera pose at capture time, then `addVision` with the real capture time |
| G6 | PROPOSE, S, app only | 1.10.0 shot analytics | One launch count per piece now; piece type in the session note |
| G7 | TEAM-BUILDS now + PROPOSE, M (page) | 1.10.0, item/tpl | Its own turret tuning OpMode on the same `KineticMechanismControl` (Kinetic: right) |
| G8 | DECLINE (1.x) | 2.3.0 template at most | ROLLER plus the count roles |
| G9 | PROPOSE, S, P3 (`KineticOdometry.role`) | 1.10.0 | Not needed (the estimator's `send()` publishes the fused pose) |
| G10 | PROPOSE, S (K12-24, `KineticRangeSensor`) | v3 lane W26 | Number topics plus `Kinetic.field` lines |
| G11 | TEAM-BUILDS (logger) + PROPOSE, S (a "data log" file kind) | Team; app listing 1.10.0 | Its own WPILOG on the SD card, opened with Open file |
| G12 | DECLINE + TEAM-BUILDS | Team | `Kinetic.put` String[] and double[] topics plus `Kinetic.route` |
| G13 | PROPOSE, S to M (picker in `KineticAutoOpMode`); the B1 fix is BUG-CONFIRMED | 1.10.0, item/tpl | See B1; the team's match auto selection stays its own |
| G14 | BUG-CONFIRMED (same as B4) | Docs lane or point release | Checks R704 and R904 against the current manual itself |
| G15 | PLANNED (mechanism plants) + PROPOSE (fold) + DECLINE (drive and game-piece plants in 1.x) | 1.10.0 (m3-testkit W21) | Waits for the mechanism plants; keeps its own drive and ball plants |
| G16 | PROPOSE, S to M, template only | 1.10.0, before tpl-copy W26 | Its own read, decide, write order |
| G17 | TEAM-BUILDS (works today with a pass-through drivetrain) | Team | Not needed: the team ticks its own command trees and never calls `KineticAuto.start` in match code |
| G18 | PROPOSE, S (folds into G3) | With G3 | Reads its own `.kpath` assets with `KineticPath.parse` |
| G19 | PROPOSE, S to M (K12-18 loop card); hub transaction counts DECLINED in 1.x | dg-loop, W27 to W28 | Its own section timers and transaction counts as topics |
| G20 | PROPOSE, S, app only | 1.10.0 (with G6) | Prediction line copied into the session note |
| G21 | PROPOSE, S (`find(..., Grid)`) or M (workspace) | 1.10.0 free slot or 2.x | One live call per request, never per loop (Kinetic: right) |
| G22 | PROPOSE, S (Javadoc, docs row, two-thread test); the statement is usable now | 1.10.0, tp library lane | Uses the statement now (planning classes on a worker); keeps its own two-thread test as a re-pin check |
| G23 | PROPOSE, M | 2.x suggested | Counter plus per-loop copy (Kinetic: correct) |
| G24 | PROPOSE, M | 2.x suggested | Geometry hash in the tunable's description; overrides listed in red |
| G25 | PROPOSE, S (`Kinetic.tuningOverrideCount()`, `tuningSnapshot()`). Correction: the 1.10.0 "settings snapshot" (m3-snap) is a Device Tester snapshot and does not answer G25 | 1.10.0, item/tpl (beside tpl-tunables W22) | No longer waits for the settings snapshot: computes the count itself, and reads the list from the Kinetic Competition Mode OpMode at INIT, which already shows it |
| G26 | Confirm step and stop inputs: PLANNED (Phase C). Team-set power cap: PROPOSE, S to M | Phase C on train-solo (item/solo); timing is decision D6, release (with 1.9.0 or its own point release) decision D7 | A written checklist before each library OpMode until Phase C; keeps its own power clamp in its own OpModes; the Device Tester's raw `power` command has no cap below 1, so the checklist names a small power |
| G27 | PLANNED (part: "Copy as Java" POI constants) + PROPOSE, S (`KineticRobot.parse`) | 1.9.0, item/r3d (r3-export W22; parse before r3-docs W24) | Small JSON reader in its tests |
| G28 | BUG-CONFIRMED (same as B5) | Next library lane (1.10.0) | Never calls `Kinetic.pose`; `KineticOdometry` handles skip unchanged poses |
| G29 | ANSWERED | Shipped (`kinetic.pin`) | `kinetic.pin` and `copyMatchesPin()` |
| G30 | PROPOSE, S (`goTo(position, goalVelocity)`, `feedforwardVolts`) | 1.10.0, item/tpl | Adds the feedforward to the returned power and publishes the total volts as its own topic (Kinetic's recipe) |
| G31 | TEAM-BUILDS (optional PROPOSE, S: `find` with an extra keep-out list) | Team; 1.10.0 if wanted | A copy of the project with a `KineticKeepOut.circle` per re-plan; time windows in its own costs (Kinetic's recipe) |
| G32 | Settle test: ANSWERED (Measure already ends spin-up on a 1% over 0.3 s steady test). Observer: PROPOSE, M | Observer 2.x; a mean-based settle test (S) 1.10.0 if wanted | Its own observer as a topic; tunes with the Mechanisms page as it is |
| G33 | PROPOSE, S (`maxDt`, a long-gap mark) | 1.10.0; the mark folds into dg-loop | Passes the measured `dt`, caps only its own limiters, logs `LONG_GAP` itself |
| G34 | Duplicate-frame guard: ANSWERED. Gate and innovation: PROPOSE (K12-22) | App replay W24 to W25; library gate 2.x | Passes the real capture time (hub stamp minus the camera's latency fields), so a repeated frame is OUT_OF_ORDER; keeps its own gates (d², heading) before `addVision` |
| G35 | PROPOSE, S (a `reference` trace with along, cross, and heading error) | Main lane W21 to W22 (with K12-02) | Draws actual against reference now (`targetPose`, the Field widget's compare topic, the `poseError` role); along-track and cross-track numbers stay its own |
| G36 | FIXED for the gain (heading alpha 12 on main 71740f7) + PROPOSE (constants by version, alpha shown with damping) | Gain: 1.9.0 (the next release from main). Table: 1.10.0, item/tpl (d3-ff W20) | Keeps the hand check against Pedro's own tuner (T7) until the app in use is built from 71740f7 or later |
| G37 | PROPOSE (K12-06, ADOPT-2.x) | About 2.1.0, FTC only | Its own fit from logged legs |
| G38 | PROPOSE, S (`stdDevs` role drawn as an ellipse) | 2.x with K12-22, or 1.10.0 if pulled forward | Three number topics plus a `Kinetic.field` circle at 5 Hz |
| G39 | Drawing: PLANNED (dynamic tags from a tag-pose topic). Layout states: TEAM-BUILDS | 1.9.0, item/r3d (r3-types W23) | Its own per-state tag map before `addVision`; publishes the active state's tag poses as a topic for the 1.9.0 3D view |
| G40 | PROPOSE, S (`absorbedX/Y/Heading`, `lastFoldResult`) | 1.10.0, item/tpl | Infers the fold from `correctedThisLoop()` and the correction values |
| G41 | PROPOSE, S, mostly app (tabs, `Kinetic.controlsActive`) | 1.10.0 | Keeps one map for the OpMode, re-published with the active mode's labels when the mode changes (practice only), plus every mode's map in the printed booklet; Kinetic's suggested stand-in (one map, each mode's job in the binding's note, up to 200 characters) fits the same one-map limit |
| G42 | PROPOSE, M (a public `KineticTestGuard`, shared with G26's cap); TEAM-BUILDS until then | Phase C on train-solo, or a 1.10.0 tp library lane if Phase C slips | Its own guard class with exactly the proposed signature, marked for removal, so it can later be swapped for the import |
| B1 | BUG-CONFIRMED (full analysis under G13) | 1.10.0, item/tpl (P1, could ship sooner): `KineticAuto.Options` `defaultAuto` and `defaultAlliance`, a JVM test, and the template setting both from `RobotConstants`; reaches the team in a new pin | A gamepad picker in its own OpMode calls `KineticAuto.load` and `setAlliance` (not a `KineticAutoOpMode`, whose `init_loop` is final); with competition mode off the app's chooser wins over `load()` at the next `initLoop()` |
| B2 | ANSWERED (by design) | None | Tree hash in `kinetic.pin` |
| B3 | NOT-A-BUG (the message names the commit actually copied; same library tree) | None | Closed |
| B4 | BUG-CONFIRMED (docs and season data) | Docs lane or point release | As G14 |
| B5 | BUG-CONFIRMED (P3); one array per change stays until the store double-buffers | Next library lane (1.10.0) | As G28 |
| B6 | BUG-CONFIRMED (docs: one Javadoc sentence) | 1.10.0, tp library lane | Counter plus per-loop copy |
| B7 | FIXED in `BETA-TESTS.md` (tier A header and the two rows' needs columns) | Done | KB-11 and KB-48 motion steps on blocks with the user present; skipped on a bare hub |
| F1 | ANSWERED for vision (14 reasons, `decision` and `counts` topics) | Shipped | Range sensors go with G10 |
| F2 | PROPOSE, S to M | 1.10.0 (W27 to W30) or 2.3.0 | Its own fire-gate reasons as topics |
| F3 | DECLINE | None | Its own input log and replay |
| F4 | PROPOSE (folded into G19 and K12-18) | dg-loop | As G19 |
| F5 | ANSWERED (part: Test Day checks shipped, Robot Check sensor watch in 1.9.0) | 1.9.0, item/dg | Its own per-mechanism steps |
| F6 | DECLINE | Team | Its own clearance map |
| F7 | PROPOSE, S | Not set | Its own wrap with soft limits |
| F8 | DECLINE | Team | Its own solver |
| F9, F10, F11 | TEAM-BUILDS | Team | Its own code |
| F12 | Goes with G41 (PROPOSE); the lint is DECLINE for 1.x | 1.10.0 | As G41 |
| F13 | ANSWERED (most, in the template) + PROPOSE, XS (`concurrency`, `timeout-minutes`) | 1.10.0, template (tpl-copy W26) | Its own CI workflow |
| F14, F15 | PROPOSE, S | Not set | Notes in each tunable's description |
| F16 | ANSWERED (part: `build.json`, dirty-build labels in recordings and the Code page) + PROPOSE, S (Driver Station warning, WPILOG header) | Not set | Its own build info in its log header |
| K1 | CONFIRMED: 7128e3c is still the right pin; no train changed `robot/src` after it | 7128e3c | Keeps the pin |
| K2 | CONFIRMED, with one exception: for Drive Tuning heading gains the installed v1.8.3 app still uses alpha 18.25 (G36) | `BETA-TESTS.md` 1.1 | As G36 |
| K3 | ANSWERED (G22 and B6) | Docs in 1.10.0 | As G22 and B6 |
| K4 | ANSWERED: foreign commands share their argument arrays so a loop allocates nothing; `Kinetic.inputs` allocates nothing when unchanged. PROPOSE, S: a commands row in the docs cost table | Not set | Builds its trees once and reuses them; its allocation test re-checks at each re-pin, since this is not yet a documented promise |
| K5 | CONFIRMED: no release for G31 or G32 | None | As G31 and G32 |
| K6 | ANSWERED: the app reads the Gradle files and TeamCode sources and finds config values by builder type (for example `FollowerConstants`); the robot side builds the follower from a factory string the page suggests (`package.Class#createFollower`), which the team can change | Shipped | Records the factory string at the first KB-30 run |
| K7 | CONFIRMED withdrawn | None | Closed |
| K8 | ANSWERED: the storage folder `/sdcard/FIRST/kinetic/` holds `tunables.json`, `server.json`, `layout.json`, `autos/`, `robot/robot3d.json`, and `.tmp` files during writes; the flag file `/sdcard/FIRST/kinetic.competition` is outside it | Team | Never hand-writes `tunables.json` or `server.json`; restores with the original file times (a newer time on an old `autos/` or `robot3d.json` file can beat the APK copy); restores the flag file exactly (deleting it turns competition mode off) |
| T1 to T12 | ACCEPT. T3 has no KB row yet (Kinetic adds one). T7: on v1.8.3 expect the suggested heading kP at about 2.31 times Pedro's, and a match on a build from 71740f7 or later; record both. T8: the turret-camera half is the team's own adapter test until G5. T9: run the choosers with competition mode off (B1). T11 has no KB row. T12 after Phase A integrates | Beta tests | Runs them as listed |

---

## Gaps

### G1. Public desktop host for a team's own sim

- **Priority:** P2.
- **Use case:** a team runs its real robot code against its own physics sim on a laptop at 4 times real time and wants
  the Field, graphs, Practice Match (source Simulator), and Replay to work as they do with a robot.
- **Today:** Kinetic's simulator runs a built-in demo robot. The call that starts a server on a laptop
  (`KineticCore.startOnFirstFree`) and the OpMode control and sim hooks are in `com.kinetic.core`, which Kinetic marks
  internal (RM 3, Simulator: "Internal (`core` package; may change)").
- **Status:** an "other-simulator host" spike is planned for 1.10.0 (W21, m3-spike). The step plan writes an example
  `KineticLaptopHost` class and a README recipe; the schedule calls it "journal and a docs note only" (RM 3 and 4
  item 14). Triage item K12-01 recommends the example class, marked Moving, with sim-clock binding and OpMode control.
  The team asks for the class, so that its own host can drop the internal calls.
- **Proposed API:**

```java
KineticDesktop host = KineticDesktop.start(new KineticDesktop.Options()
        .port(5810).storageDir(Paths.get("build/kinetic-sim")).simulated(true));
host.opModes(new String[]{"TeleOp", "Auto"}, controlListener);  // the app's INIT, START, STOP go to the team's sim
host.clock(simClock);                                           // simulated time for every timestamp
host.close();
```

- **Also (merged here from the simulator research, item 2):** a truth-pose role for sim sessions, so a team sim's
  true pose draws as a ghost beside the fused pose, with "fused vs true" and "odometry vs true" errors shown only when
  a sim is connected. Use case: tuning a pose estimator in the sim, where the truth is known. Until a role exists the
  team publishes `Field/Truth` (the name Kinetic's own sim uses) from its desktop sim only.
- **Sim message details (merged from the simulator research, item 1):** send sensor values on the fixed sim step, not
  on a wall-clock timer, and let the sim clock drive every timestamp, so Replay of a sim run matches sim time.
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
- **Status:** half answered. The 1.9.0 3D view will draw game pieces from a `[x, y, z, ...]` number array in inches
  (W23 r3-types), so a sampled arc in that array shows in 3D; the roadmap itself suggests a generic "3D trajectory"
  topic or role for a robot's own curve (RM 4 item 16). The POI that follows a component is triage item K12-03
  (recommended FOLD into W20 r3-comp).
- **Temporary adapter:** number topics (`Shot/*`), a 2D ground track with `Kinetic.path`, a landing circle with
  `Kinetic.field`, and a 180-number array topic holding the 60-point arc in inches (the r3-types shape), all logged.
- **More use cases (research):** a shot preview in the simulator, drawn from the same array before the shot is taken
  (simulator report #31); a shot timeline under the field view with the valid band of each shot (championship K5).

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

- **Kinetic's own idea:** the integration guide's gap table (IG 5) sketches `KineticDrivetrains.pedro(Object follower)`,
  a `KineticDrivetrain` that converts paths to the follower's curves by reflection. That shape would answer this
  request for Pedro teams, as long as event markers fire from the follower's progress.
- **Temporary adapter:** the team converts each segment (anchor, next control, previous control of the next waypoint,
  next anchor) into the follower's own cubic Bezier, sets heading interpolation from the rotation targets, and fires
  markers from the follower's progress. It calls `KineticPathfinder.find` for live plans, never
  `KineticAuto.pathfindTo`, because that one follows with Kinetic's own controller. G17 and G18 are smaller steps
  toward the same thing.

### G4. A release that includes inputs publishing and robot POIs

- **Status:** answered. Robot POIs ship in 1.9.0 and inputs publishing in 1.10.0; the pre-release pin has both now
  (IG 1.5).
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

- **Status:** the camera-pose helper is held (RM 3). Kinetic's triage item K12-25 recommends `Poi.component`, a
  capture-time POI lookup, and an optional `cameraPose` role for the 3D frustum (FOLD into W20 r3-comp, 1.9.0); the
  estimator half (`addVisionCamera`) is not in the triage.
- **Temporary adapter:** the team keeps a short history of turret angle and lift height, computes the camera pose at
  capture time, solves the robot pose itself, and fills `Kinetic.vision(...).robotPose(...)` by hand.

### G6. Two game pieces in the shooter tools

- **Priority:** P2.
- **Use case:** a game with a 3 in piece and a 4 in piece shot from the same flywheel at different speeds and angles.
- **Already there:** per-element launch counts. The pinned `launchCount` role takes `meta.element`, so a robot can
  publish one launch count per piece today.
- **Proposed API (the app parts):** a piece column in the Shot table panel and the Shot session (`pieceA`, `pieceB`,
  taken from the season pack's element ids, filled from the per-element launch count that rose), and per-piece make
  rates in the session report.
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

- **Priority:** P3 (small: the internal `FieldPose` already takes a role). Lowered from P2: the requesting team now
  feeds `KineticPoseEstimator`, whose `send()` publishes the fused pose with its role (IG 4.1, Fusion), so it no
  longer needs this. Kept open for teams with their own fusion.
- **Use case:** a team fuses odometry, 4 distance sensors, and a camera itself and wants its pose drawn as the fused
  trace and compared on the Vision page's Fusion card.
- **Proposed API:**

```java
Kinetic.odometry("Fused").role(KineticRoles.FUSED_POSE).pose(x, y, h).send();
// or
Kinetic.pose("Fused", x, y, h, tagsInView, frame, KineticRoles.FUSED_POSE);
```

  If both a team pose and a `KineticPoseEstimator` publish `fusedPose`, let the team name the primary one.
- **Temporary adapter:** none now (the estimator publishes the fused pose). The earlier idea,
  `Kinetic.topic("Field/Fused").role(KineticRoles.FUSED_POSE)` with a 3-number array, was dropped, and K7 with it.

### G10. Range sensors on the Field widget

- **Priority:** P2.
- **Use case:** 4 wall-distance sensors, each with a 25 deg cone, used to correct odometry near walls. Drawing each ray
  with its accepted or rejected state shows at once why a correction did or did not happen.
- **Proposed API:**

```java
Kinetic.range("Front").mount(xIn, yIn, yawDeg).cone(25).reading(rangeIn).accepted(true).reason("OK").send();
```

- **Related:** the integration guide's gap table (IG 5) lists wall-range fusion in the estimator (`addWallRange`) as
  a gap idea; this request is only the drawing. Kinetic's triage item K12-24 recommends a small `KineticRangeSensor`
  helper from today's field-drawing calls (ADOPT-1.x, second tier).
- **Temporary adapter:** number topics per sensor plus `Kinetic.field` line drawings at 5 Hz.

### G11. On-robot log in competition mode, listed afterward

- **Priority:** P3.
- **Use case:** review a match's inputs and decisions after the match, when no laptop was connected (local files, no
  network). The Logs page lists the files the next time the laptop connects.
- **Also (merged from the championship research, item K3):** when an OpMode stops and a laptop is connected in
  practice, copy the newest robot log to the laptop, file it by date and session, and open it in the viewer.
- **Status:** an on-robot WPILOG logger is not planned (RM 3, Logs; IG 3(h)).
- **Temporary adapter:** the team writes its own WPILOG to the SD card and opens it with Open file.

### G12. Planner candidates view

- **Priority:** P3.
- **Use case:** an adaptive auto that re-plans after each task wants to show its top 3 candidate tasks with their
  scores (points per second) next to the route.
- **Merged here (was a separate planner-view request):** the same view could also show the chosen sequence's
  undecided steps and a short "why" text per step.
- **Proposed API:** `Kinetic.route("Auto").candidates(String[] names, double[] scores, int count)`, plus an optional
  `String[] why`.
- **Status:** not planned; Kinetic has no live task selector in 1.x or 2.x (RM 4 item 3). The integration guide's gap
  idea (IG 5: `KineticCommands.select` and `defer` plus a small task picker publishing `Kinetic/Planner/*`) would carry
  this view if it is ever planned.
- **Temporary adapter:** a String[] topic and a double[] topic.

### G13. Competition-safe auto selection (fixes B1)

- **Priority:** P1.
- **Use case:** any team running Auto Builder autos at an event, where choosers return their defaults.
- **Proposed API:** a gamepad picker in `KineticAutoOpMode` during INIT (D-pad cycles autos and alliance, shown on the
  Driver Station), used whenever `Kinetic.isCompetitionMode()` is true, plus `Options.defaultAuto(name)` and
  `Options.defaultAlliance(...)` from the team's constants.
- **Also (merged from the championship research, item K11):** follow-up questions per routine on the gamepad (start
  delay, a "no camera" switch), an echo line on the Driver Station, and a "placed at the start pose" check from a
  vision fix.
- **Status:** `defaultAuto` and `defaultAlliance` are an open follow-up with no owner (RM 3, Paths); no picker is
  planned. (Superseded by Kinetic's answer: the B1 fix with these two `Options` fields targets 1.10.0 on item/tpl,
  and the picker is PROPOSE; see "Kinetic's answers".)
- **Temporary adapter:** the team's own gamepad picker calls `KineticAuto.load` and `setAlliance` so the app shows the
  same choice.
- **Delivered (de5542d, 2026-12-14):** the INIT picker in `KineticAutoOpMode` and `Options.defaultAuto` and
  `defaultAlliance`; see "Delivered at de5542d". The temporary adapter is not needed.

### G14. Docs: cite the current Team Update

- **Priority:** P3. The match-rules section cites Competition Manual TU11; TU13 is current. Also see B4.

### G15. Public sim plant kit

- **Priority:** P3.
- **Use case:** a team builds its own match sim and wants Kinetic's motor model, drive plant, flywheel load, elevator,
  encoders, and battery, so tuning in both agrees.
- **Proposed API:** a `com.kinetic.sim` package (pure Java) shipped with the library, or a separate copyable folder.
- **Also (merged from the simulator research, items 14 and 28):** a battery model with an exact solve and a measured
  resistance default, duty clamps, and a fuse gauge, so a sim cannot hide power problems behind a stiff battery.
- **Status:** the mechanism testkit (`robot/testkit`, `KineticSimHardware`) is planned for 1.10.0 (W21 m3-testkit;
  RM 4 item 15), and triage item K12-28 recommends folding duty clamps and a fuse gauge into it. A drive plant and
  game-piece plants are not in the plan.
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

- **Also (merged from the simulator research, item 18):** p99 and a 1 ms histogram beside p50 and p95, soft overruns
  (a loop longer than its target) and hard overruns (more than twice it) with the worst section's name, and GC count
  and time where the platform exposes them. Triage item K12-18 recommends most of this (ADOPT-1.x, second tier).
- **Temporary adapter:** the team's own timers and counters published as plain topics.

### G20. Shot session: predicted miss and piece type fields

- **Priority:** P2 (a small step toward G2 and G6).
- **Use case:** a team compares 50 measured shots with its model's predictions.
- **Merged here (was a separate miss-direction request):** when calibrating a model, a team needs short, long, left,
  or right, not only in or out. Each shot result could carry an optional miss direction and a free number (for
  example a predicted miss of 2 in).
- **Also merged here (from the championship research, items K5 and K6):** a shot timeline (commit, release,
  predicted arrival, wheel dip) and make-or-miss events from a sensor board on a practice goal, matched to shots by
  time.
- **Today (read in the app docs on `main` 4049688, `docs/shooter-vision.md`, Shot session):** each row keeps speed,
  dip, battery, pose, and match time from fixed roles or names, plus a typed note; "Add a row per launch" adds a row
  when the launch count rises; the result buttons use the season's words (for example "Bounced out" and "Missed").
  No column reads an arbitrary robot topic, so a predicted miss or a piece type can only go in the note.
- **Proposed API:** the Shot session reads `Shot/PredictedMissIn` and `Shot/Piece` (or role-tagged topics) at each shot
  mark and adds them as columns, and the result buttons gain short, long, left, and right.
- **Temporary adapter:** the robot shows a line the operator copies into the note field.
- **More use cases (research):** a shot timeline with each shot's valid band (championship K5); results labeled
  automatically from an external practice-goal sensor matched by time (championship K6); the simulator's shot preview
  checked against the real result (simulator report #31).

### G21. Pathfinder with a reusable grid

- **Priority:** P2.
- **Use case:** re-planning around a stalled partner during a match on a worker thread. `KineticPathfinder.find` builds
  a new grid every call (about 72 by 72 cells on the game manual's nominal 144 in field) and other work arrays, so each call allocates.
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
- **Status (before Kinetic's answer; see "Kinetic's answers", where the statement is usable now): still open.** An
  earlier version of this list said the final guide answered it; it does not. The final
  files cover `put`, `topic`, `group`, and laptop inputs (any thread), builders and their `send()` (one thread per
  name), adapters (one thread per source), and `mechanismControl` (the OpMode thread) (RM 4 item 10, IG 4.1). They
  say nothing about the planning classes. The team proves "one instance per thread" with its own two-thread JUnit
  test before it plans on a worker, and asks Kinetic to confirm it in the Javadoc.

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
- **Status:** open (PROPOSE, 1.10.0). Kinetic's answer: the 1.10.0 settings snapshot is a Device Tester snapshot of
  motor settings and does not answer this request; the Kinetic Competition Mode OpMode already shows the count and
  list at INIT.
- **Temporary adapter:** the team compares every tunable with its compiled default itself.

### G26. Safety guards for library OpModes that move hardware

- **Priority:** P1. **Status: WAIT for one-person testing Phase C.** Kinetic's one-person testing spec (SOLO 5)
  plans robot-side guards in the library's test OpModes: a stall and frozen-localizer stop in every mode, B and BACK
  as robot-read stops on either gamepad, A to confirm (and a per-trial A gate for full-power tests), Driver Hub prompt
  lines, speech, and rumble, plus `Kinetic.tuning.requireHold(true)`, which makes the library's own tests require a
  hold. Phase C is not built and its timing is open (SOLO D6). That covers the confirm step and the stop inputs below.
  Competition mode already stops a running test with "Competition mode is on: tests never run during competition"
  (pinned `KineticCore`), so the refusal below exists. **Still asked:** only the team-set power cap (`maxPower`)
  applied by every library OpMode that commands outputs, shown at INIT. Phase A (app only; planned, not built yet)
  will start each powered test with one click and a countdown and stop it on any key, any click, gamepad X, window
  blur, leaving the page, or Driver Station STOP (SOLO 2.4). One residual the spec names (SOLO D1): on a robot whose
  drive motors have no encoders, a team-follower run has no frozen-position check until Phase C, and is bounded only
  by its cap and the stop inputs.
- **Use case:** **Kinetic Mechanism Tuning**, **Kinetic Drive Tuning**, and **Kinetic Device Tester** move motors and
  servos on commands from the app. A team that caps its own test OpModes at a set power (for example 0.6) on a new
  robot wants the same cap on these. The confirm step and the stop buttons are Phase C's (planned), and the
  competition-mode refusal already exists, so neither is asked for here.
- **Proposed API (the power cap only):** a `kinetic.project.json` (or constants) field:

```json
"safety": {"maxPower": 0.6}
```

  read by every library OpMode that commands outputs and shown on the Driver Station at INIT ("Output cap 0.6");
  a test that needs more (a full-power top-speed run) says so in its own confirm step.
- **Temporary adapter:** a written checklist the team runs before each library OpMode (removed when Phase C lands,
  except a line for the power cap if Phase C has none). The guard for the team's own OpModes is a separate request,
  G42.
- **Delivered (de5542d, 2026-12-14):** the runner guard for solo runs and `Kinetic.tuning.maxPower` and
  `requireHold`; still open: the power-over-cap and stall stops for procedures that do not report power and speed yet,
  and the Device Tester's raw `power`. See "Delivered at de5542d".

### G27. Pure parse of `robot3d.json`

- **Priority:** P3.
- **Use case:** a desktop JUnit test checks every POI against the code's constants (within 0.1 in). `KineticRobot.poi`
  reads files only after Kinetic has started.
- **Proposed API:** `KineticRobot.parse(String json)` returning the POI list, no Kinetic start needed.
- **Status:** may close with 1.9.0. The planned W22 r3-export step writes POIs to Java (IG 3(b)); if that is a plain
  constants class, a desktop test can read it instead.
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
- **Answer (final guide, IG 2.4 and 2.5):** the copy command writes a pin file with the commit, the library tree
  hash, and the VERSION line, and a `copyMatchesPin()` JUnit pattern hashes the copy with line endings normalized.
  The team uses that, so this is closed.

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
  The integration guide's own sketch (IG 5: `KineticAuto.obstacle(id).circle(x, y, r).ttl(s)`, or extra keep-outs
  passed to `pathfindTo`) would also work if the same extra keep-outs can be passed to `KineticPathfinder.find`, which
  a team with its own follower calls instead of `pathfindTo`.
- **Temporary adapter:** the team copies the project per re-plan, adds a `KineticKeepOut.circle` at the partner's
  pose, and keeps the time windows in its own leg-cost layer.

### G32. Model-based flywheel speed estimate for low-count encoders

- **Priority:** P3.
- **Use case:** a flywheel with a low-count encoder (about 40 counts per turn) needs a speed estimate better than one
  count per window.
- **Proposed API:** FLYWHEEL control offers a model-based speed estimate (commanded volts plus encoder position) with
  its variance, for example 0.3% at 3,000 rpm.
- **Also (merged from the championship research, item K16):** the Mechanisms page's Measure steps for a flywheel end
  each speed step with a statistical settle test (recent mean against a longer-window mean) instead of a fixed timer.
  With a low-count encoder, a fixed timer either wastes time or fits kV on a wheel that has not settled.
- **Temporary adapter:** the team runs its own small observer and publishes it as a topic, and tunes with the
  Mechanisms page as it is (it does not build its own flywheel tuning OpMode).

### G33. Configurable `dt` cap and a long-gap event in mechanism controllers

- **Priority:** P3.
- **Use case:** a loop stalls for 300 ms (a garbage-collection pause, a slow I2C read). `KineticMechanismControl`
  already caps its integrator and profile step at 0.1 s (`KineticProfile.MAX_DT`, read in the pinned source) and
  divides its velocity estimate by the true `dt`, which is right, so a team must pass the measured `dt`, never its
  own capped one. A team wants to set that cap (for example 0.05 s) and to see each long gap as a mark on the
  loop-time graph.
- **Proposed API:** `control.maxDt(seconds)` and a `Kinetic.mark`-style "long gap" event (kind `diag`) when `dt` passes
  the cap; the same guard in the PID, profile, slew, and feedforward helpers, re-seeding derivatives after a gap.
- **Temporary adapter:** the team passes the measured `dt` to Kinetic's controllers and applies its own cap only in
  its own limiters and integrators, logging `LONG_GAP` itself.

### G34. Statistical gate, duplicate-frame guard, and innovation output in the pose estimator

- **Priority:** P2.
- **Use case:** a camera pose that is 10 in off but inside every fixed gate (age, range, jump, spin, speed, area,
  tags, bounds, rate) still corrects the pose. A gate on the innovation scaled by its covariance (d² against a
  chi-square bound) catches it; so does refusing the same camera frame twice (fusing one frame every loop trusts the
  camera several times as much as tuned). Teams also want the innovation and d² as numbers to tune the trust model.
- **Proposed API:** `est.mahalanobisGate(chi2Bound)` (off by default, its own reject reason, and one that still lets
  the jump recovery through), `est.frameKey(long)` so a repeated key is DUPLICATE, and `est.innovationX/Y/Heading()`
  and `est.lastD2()` readbacks; a capture-time helper from the hub timestamp and the camera's latency fields.
- **Also asked (merged here):** a heading jump limit per mode (tighter in autonomous, for example 5 degrees against
  30 in TeleOp), since a heading error has no gate today; and per-source consistency plots in the app (NEES and the
  innovation over time), so a team can see when a tuned trust is too high or too low. Use case: a fixed 12 in jump gate
  passes a 10 in error from a wrong tag map row.
- **Status:** triage item K12-22 recommends innovation, d², and a what-if gate in the app (W24 to W25) and a library
  gate later (ADOPT-2.x).
- **Temporary adapter:** the team runs its own source gates (including d² and a frame key) before `addVision` and
  logs its own innovation.

### G35. Actual-versus-reference path trail with along-track and cross-track error

- **Priority:** P2.
- **Use case:** a team follows a path with its own follower and wants to see, live and in replay, where the robot
  was against where the path said it should be, with along-track, cross-track, and heading error as numbers.
  Cross-track error predicts wall hits, so it is highlighted. The trail clears when a new path starts and stays after
  it ends.
- **Proposed API:** `Kinetic.pathTrail("Path").reference(x, y, h).actual(x, y, h).send()` each loop, with the errors
  published under the same name; the Field widget draws both traces.
- **Temporary adapter:** the team logs both errors every loop on every path and publishes them as plain topics.

### G36. Follower tuning constants tracked by follower version (the heading constant)

- **Priority:** P1 (a suggested gain that is wrong for every team on one follower).
- **Use case:** a team tunes a Pedro Pathing 3 follower on the Drive Tuning page. The page's heading constant
  (alpha) is 18.25, while the follower's current quickstart tuner uses 12, so the suggested heading kP comes out
  about 2.3 times too high ((18.25 / 12)² = 2.31). Kinetic's own triage (K12-13) confirms the stale value and notes
  that the change is in the quickstart tuner, not in the follower library's version number.
- **Proposed API:** constants per follower and tuner (a small `followerConstants.json` keyed by the tuner's own
  constant or its fingerprint), and alpha shown in words as a closed-loop speed with its damping.
- **Status:** triage item K12-13 recommends the fix first (FOLD into W20 d3-ff; the one-line change could ship
  sooner).
- **Temporary adapter:** the team compares the page's suggested heading gain with the follower's own tuner before it
  writes the value, and records both in its beta-test result.

### G37. Motor-curve acceleration limits in the trajectory generator

- **Priority:** P3.
- **Use case:** a path planned with constant velocity and acceleration limits is optimistic near top speed, where the
  motor's torque falls off, so planned times are short on long legs. A team that ranks autonomous tasks by planned
  time ranks them wrong.
- **Proposed API:** an `accelModel` in the project's constraints (constant by default, then feedforward, then a motor
  curve with a current limit and traction), the same in the app and the robot generator.
- **Status:** triage item K12-06 recommends ADOPT-2.x (about 2.1.0).
- **Temporary adapter:** the team corrects planned leg times with its own fit from logged legs.

### G38. A published pose with its uncertainty

- **Priority:** P2.
- **Use case:** a team's own fusion is good to about 1 in while tags are in view and drifts to about 4 in after a long
  drive without them. The driver and the tuner want to see that on the Field widget, not as three loose numbers.
- **Proposed API:** `Kinetic.odometry(name).pose(x, y, h).stdDevs(sx, sy, sh)` (or a covariance), drawn as an ellipse
  and a heading wedge, and kept in recordings; the pose estimator's own `send()` could fill it from its covariance.
- **Temporary adapter:** three number topics (x, y, and heading standard deviations) and a circle drawn with
  `Kinetic.field` at 5 Hz.

### G39. Tag layouts that change at run time

- **Priority:** P3.
- **Use case:** a game element carries tags and tips between two known poses during a match (for example a seesaw
  that swings about 60 degrees). One static tag layout is wrong half the time.
- **Proposed API:** named layout states (`layout.state("tipped").tag(id, pose)`) and
  `est.tagLayoutState(name)` or `Kinetic.field().tagState(name)` switched by robot code, recorded with the time it
  changed; the Vision page and 3D view draw the active state.
- **Temporary adapter:** the team solves tag poses with its own per-state map before calling `addVision`, and draws
  the tags itself.

### G40. A read of the correction the pose estimator absorbed

- **Priority:** P3.
- **Use case:** a team that also moves its own odometry offset (for example from distance sensors near walls) needs
  to know whether the estimator's correction in APPLY mode landed, and whether it looked for one and found none, to
  avoid folding the same error twice. Today it has to infer that from the fused pose (Kinetic's own open gap in the
  integration guide's 1.3).
- **Proposed API:** `est.absorbedX/Y/Heading()` for the correction folded this loop, and `est.lastFoldResult()`
  (`NONE_NEEDED`, `FOLDED`, `LOOKED_FOUND_NONE`).
- **Temporary adapter:** the team infers it from `correctedThisLoop()` and the correction values, with its own
  "fold missed" warning.

### G41. Several named control maps shown for one OpMode

- **Priority:** P3.
- **Use case:** a TeleOp with three driver modes (for example automatic scoring, aim assist, and manual) gives some
  buttons a different job in each mode. The Controls panel shows one map, so drivers cannot see the other modes'
  jobs while practicing.
- **Proposed API:** `Kinetic.controls("Auto score")...`, `Kinetic.controls("Manual")...` as named maps for the same
  OpMode, with `Kinetic.controlsActive(name)` to mark the one in use; the panel shows tabs.
- **Temporary adapter:** the team re-publishes its one map when the mode changes (practice only), and prints every
  mode's map in its drive-team booklet.

### G42. A test guard for a team's own OpModes that move hardware outside a match

- **Priority:** P1.
- **Use case:** a team writes its own tuning, calibration, and test OpModes that move motors and servos (a turret
  step test, a shot calibration on a practice goal). It wants the same guard on every one of them, with the same
  buttons as Kinetic's own test OpModes, so a person working alone learns one set: a Driver Station prompt ("Robot on
  blocks? A to confirm", or "Floor test, area clear? A to confirm"), stop buttons read on the robot (for example X,
  B, and BACK always stop, and any other button stops unless the OpMode declares it as one of its own keys), a stall
  and frozen-localizer stop (for example power at least 0.3 for about 0.75 s with almost no motion), an optional
  power cap (for example 0.6), and a refusal in competition mode. The one-person spec's Phase C puts these guards in
  the library's own test runner and its gamepad feedback in an internal package, and its `requireHold(true)` only
  makes the library's own tests require a hold, so none of it reaches a team's own OpMode.
- **Proposed API:** a public `KineticTestGuard` a team OpMode builds in `init()`:

```java
KineticTestGuard g = KineticTestGuard.begin("Turret step", KineticTestGuard.Tier.BLOCKS)
    .exemptKeys(Button.DPAD_UP, Button.DPAD_DOWN)   // the OpMode's own keys; never X, B, or BACK
    .maxPower(0.6).timeLimitS(30);
// init_loop(): g.confirmed(gamepad1, gamepad2)
// loop(): if (g.mustStop(gamepad1, gamepad2, appliedPower, measuredSpeed)) { zero every output; }
```

  using the same prompts, numbers, speech, and rumble as Phase C, allocation-free per loop.
- **Temporary adapter:** the team's own small guard class with Phase C's buttons and numbers, re-checked at each
  library update and removed only if this request ships.
- **Delivered (de5542d, 2026-12-14):** the public `com.kinetic.KineticTestGuard`; see "Delivered at de5542d". The
  team swaps its own guard class for it.

### G48. A pathfinder start or goal inside an inflated keep-out

- **Number:** filed as G43; Kinetic renumbered it G48 (2026-12-19) because Kinetic's own G43 is the local GLB field import.

- **Priority:** P2.
- **Use case:** the autonomous TeleOp re-plans on a worker thread with one inflated circle per robot it sees. When our
  robot is already inside a circle (a robot beside us), or the goal is (a score spot next to a parked partner),
  `KineticPathfinder.find` fails, though the right answer is "leave along the shortest way out, then plan as usual".
- **Proposed API:** an option on `find` (for example `exitKeepOuts(true)`) that starts the search from the nearest free
  cell on the shortest exit from any keep-out that holds the start (and ends at the nearest free cell for a goal),
  and reports that it did so in the result.
- **Temporary adapter:** the team shrinks a circle that holds the start or the goal until it just excludes it
  (`nav/PathService`), and falls back to its cached HIVE-corner leg when the live path fails its sweep.
- **Related:** the same lane re-confirms G21 (a reusable grid, so the PATH job allocates nothing per find) and G31
  (time-windowed circle keep-outs, so a moving robot need not be a static circle).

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
- **Status:** the roadmap lists `KineticAuto.Options` `defaultAuto` and `defaultAlliance` as an open follow-up with
  no owner and no wave (RM 3, Paths; IG 1.3). The request stays P1. (Superseded by Kinetic's answer: BUG-CONFIRMED,
  fix in 1.10.0 on item/tpl; see "Kinetic's answers".)
- **Delivered (de5542d, 2026-12-14):** `KineticAuto.Options` `defaultAuto` and `defaultAlliance`, and a gamepad picker
  in competition mode; see "Delivered at de5542d".

### B2. The version string cannot tell library copies apart

- **Priority:** answered (by design). `KineticCore.VERSION` is `"1.8.3"` on the `v1.8.3` tag, on `main`, and on
  `item/tpl`, while `KineticPoseEstimator` exists only on the later two. Docs on `main` describe it.
- **Repro:** `git show v1.8.3:robot/src/com/kinetic/KineticPoseEstimator.java` (missing) vs the docs on `main`.
- **Answer (IG 2.2 and 2.5):** VERSION moves only at a release; a pinned copy is identified by its commit and tree
  hash (G29).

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

### B7. The beta-test list's tier A header says "nothing moves", but two tier A tests move outputs

- **Priority:** P2 (a safety wording mismatch).
- **Read in the doc:** the beta-test list heads tier A "hub-connected only (nothing moves)". Two tier A rows still
  command outputs: the competition-mode test starts a mechanism or device test on blocks and then turns the mode on
  while it runs, and the small-features test runs the Basic Device Tester on each motor and servo (its own needs
  column says "robot on blocks for the Device Tester").
- **Repro:** read the tier A header, then the steps and needs columns of those two rows.
- **Effect:** a team that plans tier A as "no motion" (for example on a bare hub before the robot is built) can be
  surprised by a moving motor or servo in those steps.
- **Fix idea:** head tier A "hub-connected (nothing moves, except the on-blocks steps named in a row)", or move the
  two motion steps to tier B. Meanwhile the team runs those steps on blocks with a person at the stop.

### B8. The default field size is not the game manual's value

- **Priority:** P2.
- **Read in code:** `KineticProject.DEFAULT_FIELD_SIZE_IN` is not the Competition Manual's nominal field size
  (approximately 144 in, TU13 9.2), while `KineticPoseEstimator.DEFAULT_S` is 144. A project file without
  `fieldSizeIn` (for example `KineticProject.parse("{}")`) flips, converts, and pathfinds about the other size, so a
  red pose flipped for blue lands a few inches off where the estimator and a team's own field frame put it.
- **Repro (JVM):** `KineticProject.parse("{}")` and read its field size; compare with the 144 in `KineticPoseEstimator` uses when it has no bounds.
- **Fix idea:** make the default 144 (the manual's nominal value) or make `fieldSizeIn` required; teams that measure
  their own field set it in the project file. Meanwhile the team writes `fieldSizeIn` (the manual's 144 in until it
  measures its own field) into its project file and tests that Kinetic loads it.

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

Also (from the championship research, item K1): enter and exit thresholds, rising and falling debounce, fail-closed
on a stale input, and a per-session histogram of refusals by first failing reason.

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
- **K2.** (Answered by `BETA-TESTS.md` 1.1: the installed app for shipped features, or a dev build from the train
  that matches the library copy for anything not shipped, with the app's commit recorded.) Which Kinetic app build
  should run with each pinned library commit (protocol compatibility)?
- **K3.** Are the planning classes safe on one background thread (G22)? Which thread calls `TunableListener` (B6)?
  (Still open: the final files cover publishing, builders, and `mechanismControl`, not the planning classes.)
- **K4.** Do command trees allocate per tick? What does `Kinetic.inputs` cost per group on a Control Hub when values
  change? (The team measures the second one, T1, and `KineticMechanismControl.update` on a hub, T11. For the first,
  the team read the pinned `KineticCommands`: nothing per tick, one small array per group at `initialize`, and a new
  guard per `named(...)` start. Please confirm that this is a promise, so a team can build its trees once and reuse
  them.)
- **K5.** (Answered by the final roadmap for G1 to G30; see "Status". G31 to G42 have no plan item.) Which release, if
  any, for G31 and G32?
- **K6.** How does the Drive Tuning page find a team's own Pedro 3 follower and its constants class? (Still open: the
  bridge `tuning/FollowerBridge.java` is internal, IG 3(d), and the pages are being redesigned for one person.)
- **K7.** (Withdrawn: it asked about the G9 adapter, which the team dropped.) Is a role set with
  `Kinetic.topic(name).role(...)` on a pose topic honored by the Field widget and the Vision page's Fusion card?
- **K8.** (The team's answer to "a small test-only field app".) The team keeps a separate robot-side app of measurement
  OpModes (hub costs, field geometry, sensors on real walls) on an older robot. From Kinetic it wants only Test Day
  cards and recordings, which exist today. The app registers no tunables of its own and never saves tuning, and its
  checklist backs up and restores the Kinetic storage folder and the competition flag file. Is there anything in that
  folder the app should never touch?

---

## Field tests the team can run for Kinetic

The requesting team's robot is a beta robot for Kinetic features that need a real robot. Every test that moves runs on
blocks unless it needs the floor, with a responsible adult present, never during a match. The Kinetic session drives
only the Kinetic app, never the Driver Station, is told before any Kinetic-driven motion, and **never starts motion**:
motion clicks on Kinetic pages are made by the user, or by the team's own coding session with the user present
(`BETA-TESTS.md` 1.2 rule 5). Results use the `BETA-TESTS.md` 1.3 entry format
(no event names, match numbers, team numbers, or people's names); anything restated as a request uses round numbers.
The final beta-test list (KB ids, tiers A to D) is the authority, and its steps win over anything here; each T row
names its KB match. Kinetic will revise the KB steps that name today's test and tuning pages when the one-person
redesign lands; the T rows name goals only, so they do not change.

| Id | Feature | Tier | What comes back |
|---|---|---|---|
| T1 | `Kinetic.inputs` cost on a Control Hub (changed, unchanged, competition mode) (KB-45) | A, hub only | p50 and p95 per call, allocation |
| T2 | Competition mode switch (drop time, port closed, snapshot) (KB-11) | A, hub only; the running-test step on blocks | Timings and screenshots |
| T3 | Tunables round trip (live edit, `whileRunning` refusal, saved value after restart, Write to code) (no KB match) | A, hub only | Pass or fail per step, listener thread |
| T4 | Robot POIs from the APK and storage copies (KB-13) | A, hub only | Which copy won in each case |
| T5 | Device Tester sensor watch with color, I2C distance, and digital sensors and the hub IMU (the four kinds the pinned watch reads), plus an analog distance sensor and an encoder to confirm they are not read (KB-05) | A, hub only | Which kinds report, rate, limit behavior |
| T6 | Mechanism Tuning on a flywheel and a lift (KB-26, KB-50, and the Flywheel tuner part of KB-53) | B, on blocks | Fits, R squared, suggested bands |
| T7 | Drive Tuning with a Pedro 3 follower (KB-30, KB-31) | C, floor | Suggested values, validation error, and the suggested heading gain next to the follower's own tuner's value (evidence for G36) |
| T8 | Pose estimator SHADOW, then APPLY, with a real Limelight (fixed, then on a turret) (KB-41; KB-08, the per-loop orientation-post cost, runs separately at tier A) | D, field | Disagreement in inches, decision counts |
| T9 | Kinetic's own auto runner on a real robot: alliance and auto choosers, an auto driven by Kinetic's holonomic controller, Send to robot and the new auto on the next INIT, live controller gains, and a `pathfindTo` that reaches its goal (KB-55) | C, floor | Chooser values, end error at each goal, which copy loaded, collision warnings compared |
| T10 | WPILOG round trip (robot log into the app, app export into another reader) (KB-29, KB-12) | B (KB-29) and A (KB-12), plus a desktop open check of a simulator log | Pose and mark fidelity |
| T11 | `KineticMechanismControl.update` allocation and time per call on a hub, practice and competition mode, each controller type (no KB match; IG 4.2 item 4 asks for it) | A with outputs not written, or B | Bytes and p95 time per call |
| T12 | One-person testing real-robot checks, items 1 to 11 of `SOLO-TESTING-SPEC.md` 13, after Phase A integrates (a robot with no drive encoders is the "frozen-pose watchdog cannot run" case; a Pedro 3 robot cannot run item 5) | A to D, per item | Pass or fail per item, stop latencies, and whether display sleep stops a run |

## Research items not filed

Two outside research reports (simulators, section 12, 37 items; championship code, section 10, 16 items) listed
generic ideas for Kinetic. Kinetic's own triage covers the first 32 simulator items. The requesting team filed only
what it needs, with a use case, and merged the rest into existing requests where they fit:

- **Filed as new requests:** simulator #6 (G37), #13 (G36), #22 (G34); championship K4 (G35), K8 (G34), K9 (G33).
- **Merged into existing requests:** simulator #1 and #2 (G1), #3 (G2), #14 and #28 (G15), #18 (G19), #24 (G10),
  #25 (G5), #31 (a use case on G2 and G20); championship K1 (F2), K3 (G11), K5 and K6 (G20, and K5 also on G2), K11
  (G13), K16 (G32). The second pass's localization items became G38 to G40, and the per-mode heading limit and
  consistency plots were merged into G34.
- **Not filed (the team builds its own, does not use it, or Kinetic's triage already covers it):** simulator #4, #5,
  #7 to #12, #15 to #17, #19 to #21, #23, #26, #27, #29, #30, and #32 to #37; championship K2, K7, K10, and K12 to K15.
