# Queen Bee code design: start here

Status: design, with M0 under way since 2026-12-12 (the code now runs alongside the CAD; hardware values stay
[VERIFY] until the CAD approval). Decisions of 2026-12-13 are applied (`CHANGES-2026-12-13.md`), and so is the
2026-12-14 auto-spin reliability pass (`CHANGES-2026-12-14.md`). This page sums up
the design for you. The
other files in this folder hold the detail. The design is checked against Kinetic's FINAL `INTEGRATION.md`,
`ROADMAP.md`, and `BETA-TESTS.md` (pin `lib/qb-prerelease` at 7128e3c, library tree 7eaa9c5), Kinetic's one-person
testing spec, the simulator and championship research, and the TU13 manual (TU13 changes no rule); field values are game-manual values since 2026-12-14.
`ARCHITECTURE.md` 25 records every change and its verdict.
Marks: [MEASURE] = the team measures it, [VERIFY] = not checked yet, [TUNE] = set on the robot or in the sim,
[est] = an estimate.

## 1. What Queen Bee's code will be

Queen Bee is team 38063's BIOBUZZ robot: a mecanum drive, a turret shooter with a hood, a lift, an indexer with a
timed gate, a corner intake, and a shovel for FLOWERs only (being redesigned as shovel v2: full robot width, on
front-corner pivots, never a floor scoop; the code talks to it only through `ShovelIO`, `ARCHITECTURE.md` 10.2). The
code's job is to score more than the StarterBot, safely, and the same way every time.

In plain words:
- **It knows where it is.** Odometry, a turret-mounted Limelight reading the HIVE tags, and four wall lasers are
  combined into one position, and the robot keeps working if one of them drops out.
- **It shoots by physics, not by a hand-tuned table.** It works out each shot from the ball's real size, mass,
  drag, and spin, and fires only when the shot is likely to score. It can shoot while moving, inside tuned speed
  and turn limits.
- **AUTO thinks for itself.** Mode 1 picks the next task by points per second and re-plans as the match changes.
  Mode 2 is the fallback: the StarterBot's best routes, ported to Queen Bee.
- **TeleOp helps the drivers.** In AUTO_SCORE the robot fires on its own when the shot is good; AIM_ASSIST aims and
  the driver fires; MANUAL uses presets.
- **Every number has one home.** Geometry, sensor offsets, and ports come from one config generated from the CAD.
  Values to be set on the robot sit in one constants file marked MEASURE, VERIFY, or TUNE.
- **It is tested before it touches a robot.** A desktop match sim runs the real code and shows it in Kinetic, and
  every logged match can be replayed exactly on a laptop.

## 2. The architecture in a few bullets

- **One loop, one owner.** Only the OpMode loop touches hardware: read every input once, decide, then write. Targets:
  loop p50 20 ms, p95 28 ms, nothing over 40 ms without a logged cause (`ARCHITECTURE.md` 5).
- **One robot, four worlds.** The same `Robot` code runs on the hub, in the desktop match sim, in log replay, and in
  unit tests. Every decision comes from logged inputs, so replay matches bit for bit (`ARCHITECTURE.md` 4 and 15).
- **Position.** Kinetic's pose estimator fuses the Pinpoint and the tag poses Queen Bee solves from the moving
  camera. Queen Bee adds the wall lasers (gated at +/-30 mm) and contact points such as the GARDEN corner
  (`LOCALIZATION.md`).
- **Shot.** A desktop-built physics table, a per-loop solve for the robot's own motion, two short flight checks,
  and a fire gate where every refusal has a named reason (`SHOT-PHYSICS.md`).
- **Mechanisms.** Small state machines (indexer, gate, lift, shovel, turret), a clearance map so nothing collides,
  hard stops only, and holds, not toggles (`ARCHITECTURE.md` 10, `PORT-MAP.md` 6).
- **AUTO.** The Mode 1 planner runs on a worker thread. Kinetic plans paths live, a desktop-built leg library is the
  cache and fallback, and Pedro Pathing follows (`AUTO-PLANNER.md`).
- **Faults.** A lost Pinpoint, Expansion Hub, sensor, or camera drops the robot into a named safe mode instead of
  stopping it (`ARCHITECTURE.md` 7).
- **Repo.** Public (`Mercy-Robotics/38063-2026-B`, since 2026-12-14): no field CAD, no email address in any file, no
  local paths. CI runs the tests and a guard job; the commit-author check only reports (`ARCHITECTURE.md` 3.1).

## 3. Kinetic: what we use, what we wait for, what we build

The library is copied in byte for byte at the pin with `INTEGRATION.md` 2.4 steps 1 to 3, and checked by its tree
hash, not by VERSION (every pre-release says 1.8.3); Queen Bee's own test-and-commit steps replace step 4. The app's
Install/Update Kinetic is never used on this repo. Full table: `KINETIC-PLAN.md` 0.1 and 23. Requests to Kinetic (all
generic) are in `kinetic-requests.md`: G1 to G42, bugs B1 to B7, ideas F1 to F16, questions K1 to K8, and field tests
T1 to T12. Kinetic answered every one (`REQUESTS.md`, FINAL, 2026-12-12): its verdicts and what Queen Bee does
meanwhile are in `kinetic-requests.md`, "Kinetic's answers", and what changed in the design is in `KINETIC-PLAN.md`
0.5. The pin moved from 7128e3c to de5542d on 2026-12-14 (`KINETIC-PLAN.md` 0.6): B1 and G42 are delivered, and
Kinetic's own tests run under Queen Bee's output cap (1.0) with hold to run.

**INTEGRATE (use Kinetic's, available at the pin):**
- Topics, groups, roles, status, battery, loop timing, and game counts (one launch count per piece).
- Tunables and gains (logic reads them only through a logged snapshot), and controls labels.
- Mechanism control for the turret (with soft limits, never "continuous"), flywheel, lift, and rollers; the Mechanisms
  page and Mechanism Tuning OpMode (not for the turret); Kinetic's flywheel tuner and Shot session.
- Drive Tuning for Pedro 3 and the Pedro adapter (by goal, not by today's page steps, since the pages are being
  redesigned for one person).
- `KineticPoseEstimator` as the fusion (already in the pin, ships in 1.9.0; SHADOW first, APPLY after a sim and
  replay check).
- The Vision page and Limelight video (practice only), field drawing, the project file and keep-outs, the expansion
  envelope data.
- Live path planning with `KineticPathfinder.find` (never `KineticAuto.pathfindTo`, which would fight Pedro), the
  trajectory and collision helpers, frames, path files, commands and named commands, and the route display. The
  planning classes also run on Queen Bee's background worker: Kinetic stated they are safe off the main thread (G22).
- The path trail display: Pedro's reference pose as the Field widget's compare trace and the position error readout
  (G35); Kinetic's duplicate-frame refusal in the pose estimator (G34).
- Test Day pages, the Device Tester watch (IMU, I2C distance, switch, color), robot POIs, recordings, and WPILOG.
- Competition mode: match builds turn it on in INIT and keep it on through the AUTO-to-TeleOp change (R704).
- The live sim view, through one desktop-only class (`KineticSimHost`).

**WAIT (a thin stand-in, marked for removal, until the release ships):**
- **1.9.0:** Robot 3D pages and components; the 3D shot-arc display; the pre-match self-check; the color tuner (only
  for a camera with a stream, such as the Limelight); drawing tags that move with the HIVE tilt (G39); and the app's
  fixed Pedro heading gain (G36; until then, its suggested heading gain is checked against Pedro's own tuner).
- **1.10.0:** practice-match scoring and the app's R105 envelope check (KB-54); the mechanism test kit and loop-budget
  asserts; shot analytics (used if they cover two pieces); and the fix for Kinetic's own auto runner choosing the
  wrong auto in competition mode (B1, `KineticAuto.Options` defaults). B1 never touches a Queen Bee match, whose AUTO
  picker is its own; it matters only for the KB-55 beta test, which uses Kinetic's suggested picker until then.
- **One-person testing Phase C (no release number; planned on Kinetic's `train-solo`; its timing is your decision D6
  and its release your decision D7 in Kinetic's one-person testing spec):** stall and frozen-position stops, B and BACK stops, A to confirm, and Driver Hub prompts inside Kinetic's own
  test OpModes. Queen Bee never wraps or copies them; until then a printed checklist covers those OpModes
  (`docs/beta/LIBRARY-OPMODE-SAFETY.md`), which also sets a small power for the Device Tester, whose raw power command
  has no cap.

**BUILD (Queen Bee's own code; the request to Kinetic stays open where one exists):**
- Everything game- or robot-specific: shot physics, the planner, HIVE and FLOWER models, the superstructure, the
  clearance map, the sim's game model, Robot Check, and the drive team booklet.
- The camera chain and tag solve for the turret camera (G5), and the wall and contact layer (drawn with G10).
- `KineticToPedro`, which hands Kinetic paths to Pedro (G3), and partner lanes with time windows (G31).
- The flywheel speed observer (G32), turret page tuning (G7), a competition-safe auto picker (G13; it makes no
  `KineticAuto` call), and the count of tuned values that differ from the code (G25; Kinetic says its 1.10.0 settings
  snapshot is something else, so this moved from WAIT to BUILD).
- The input log and replay (G11), tunable changes at a loop boundary (G23, G24), and loop section timers (G19).
- A planner view (G12), pose uncertainty (G38), tag maps per HIVE tilt (G39), the d² and heading vision gates (G34),
  and the along-track and cross-track path errors (G35).
- `BetaPrompts` (G42): one stop-and-confirm class for every Queen Bee OpMode that moves hardware outside a match. A
  confirms; X, B, and BACK always stop; any other button stops unless the OpMode declares it. `BetaGuard` adds a 0.6
  power clamp for beta tests. Kinetic proposes a public `KineticTestGuard` and says teams build their own until it
  ships, so `BetaPrompts` is a thin adapter with that class's proposed methods, swapped for it when a pin carries it.

**Not available:** a stream from the front webcam in the app (Kinetic's stream bridge is held).

**Queen Bee is Kinetic's beta robot.** It runs all 60 KB tests in `BETA-TESTS.md` order (tier A hub-connected, with KB-11's and KB-48's motion steps on blocks; B on
blocks, C on the floor, D on a field; a few wait for blocked Kinetic work), never on the StarterBot, and never during
a match. Anything that moves runs on
blocks unless it needs the floor, with you present. The Kinetic session never drives the Driver Station. Motion
clicks on Kinetic pages are made only by you, or by the coding session with you present, and the Kinetic session is
told first (`BETA-TESTS.md` 1.2 rule 5).

## 4. Build milestones

M0 to M8 run on the desktop (no Queen Bee app on the team hub); M2 uses a separate test app on the StarterBot if you
allow it (A10). Each milestone ends with passing tests and a release tag (`ARCHITECTURE.md` 22, `TEST-PLAN.md` 12).

**Timeline (your decision, 2026-12-13).** Queen Bee is to be built and driving within 4 weeks (about 2027-01-10),
"but still go as far as possible with the advanced features and complex simulation/automated functions". So the
bring-up-critical code comes first and is made solid: the M0 base, M1's IO seam and hardware parts, the M5
superstructure, interlocks, and TeleOp MANUAL, Robot Check's static and on-blocks steps (from M8), and one Mode 2
route that LEAVEs and PARKs (from M6), all aimed at the M9 gates D0 to D6. Then, as far as time allows: the desktop
simulator, the Mode 1 planner, the shot physics, and auto-score. No milestone is dropped; only the order inside
them changes (`ARCHITECTURE.md` 22). Code that needs the final CAD stays behind interfaces and [VERIFY] marks, and
the shovel code waits for SHOVEL-SPEC-v2.

| # | Milestone | Done when these pass |
|---|---|---|
| M0 | Re-layout and pin: template refresh, library copy, kept skeleton code, generated config and ports, CI | The kept skeleton tests; `ArchitectureTest`; `KineticManifestTest` (copy matches the pin); `MatchOpModeCompetitionTest`; `emit.py --check`; `QbConfigInvariantsTest`; the guard job |
| M1 | IO seam and the four worlds; Pedro on the desktop JVM (spike) | The sim drives a square under Pedro; `ReplayParityTest` bit for bit; `InputsRoundTripTest`; `TxBudgetTest`; `ZeroAllocTest`; `UpdateOrderTest`; `DeterminismTest`; spike verdict recorded |
| M2 | FieldLab: measure the hub, field, and sensors on the StarterBot | FL-00 to FL-03 and FL-15; `data/fieldlab.json` filled; `CpuBudgetTest` with the measured CPU factor |
| M3 | Localization feeding Kinetic's estimator | A test for every gate and reason; sim runs with camera dropouts, a blocked wall laser, and Pinpoint slip and loss stay within error bands |
| M4 | Shot model, solver, and fire gate | Closed-form and drag tests; two solvers agree within 1 cm; every fire reason; solver budget; team measurement procedures written |
| M5 | Superstructure and TeleOp | Interlock and clearance fuzz tests; gate and turret recovery tests; Expansion Hub loss in the sim; `BindingsTest`; a sim TeleOp match scores |
| M6 | Mode 2 routes and the command layer | Every route LEAVEs and PARKs in the sim on both alliances; `KineticToPedroTest`; `CommandTickAllocTest` |
| M7 | Mode 1 planner | Planner determinism; late and failed plan fallback; Monte Carlo table, Mode 1 vs Mode 2 |
| M8 | Kinetic views, Robot Check, booklet, beta hooks | `RobotPointsTest`; booklet golden files; `BetaPromptsTest`; `BetaGuardTest`; `CompetitionParityTest`; 20-seed match regression |
| M9 | Queen Bee bring-up on its own hub | Gates D0 to D6 (desktop green, hub data, config, static Robot Check, on blocks, first drive, drive tuning); `QbHubBenchmark` meets the loop targets; `measured.json` replaces the estimates; the first robot logs replay bit for bit; KB results recorded. After M9: shot gates S1 to S3, AUTO gates A1 and A2, and event gate E1 (`TEST-PLAN.md` 11) |

## 5. Measure these first

Items 1 to 8 need no Queen Bee robot (FieldLab or the bench); items 9 to 12 wait for Queen Bee's bench. Anything that
moves runs on blocks with you present.

1. **Balls:** mass, diameter, and roundness of 20 POLLEN and 20 NECTAR per lot; squish and bounce. Every drag and
   launch number depends on them.
2. **Hub costs (FL-01):** time per bulk read, I2C read, and write; whether the front REV 2m blocks; one Expansion Hub
   probe with its cable pulled; one failed I2C read per device.
3. **Loop and GC (FL-02):** a 10-minute loop histogram under load, GC pauses, and the first 2 s after START.
4. **CPU speed (FL-03):** the hub-to-laptop factor (assumed 8) and the Kinetic pathfinder's time per call.
5. **Field (FL-04):** every [MEASURE] key in `data/field.json` (`docs/FIELD-MEASURE.md`): field size (manual 9.2,
   about 144 in), wall top height (no manual value), rail inset, HIVE positions, FLOWER positions, and whether the
   FLOWER base plate rests on the tile.
6. **SD card (FL-15):** the longest log-write stall.
7. **Limelight (FL-09, FL-10):** latency, frame rate, and the HIVE tag poses per tilt state.
8. **Servo delay:** command to motion at the 50 Hz frame, and whether the servos take a shorter frame.
9. **Bench, ratios:** turret and lift encoder counts, the flywheel belt ratio and spin-down, turret top speed.
10. **Bench, flywheel speed error:** steady and right after a shot (assumed 1.0% until measured).
11. **Bench, sensors:** how many balls the S1 color sensor leaves UNKNOWN at full speed; the Limelight mount
    calibration (tilt, height, and yaw; it checks the fixed 100 mm offset but does not replace it).
12. **Bench, hood:** angle accuracy against its feedback.

## 6. Open decisions for you

**New 2026-12-14 (auto-spin reliability pass, `CHANGES-2026-12-14.md`).** The 38063 StarterBot's AUTO sometimes turns
in place; the research (`research/auto-spin/AUTO-SPIN.md` in the project folder) ranks a Pinpoint gyro zero taken
while the robot moved as the most likely cause (not yet proven on that robot). Queen Bee now takes the zero only when
the robot is still, guards every odometry reading, re-asserts the pose at START, checks the heading before the first
path and holds instead of spinning, and logs the proof (`LOCALIZATION.md` 6.6). Two questions for you: **R-SPIN-1**
(6.2) and **FL-16** (6.3); **L2** (6.2) is amended. Wiring and parts: `cad/stage2/requests-reliability.md` and
`bom/RELIABILITY-ADDS.md`; open items in `OPEN-ITEMS.md` section 7.

Each has a recommended default, and the design runs on the default until you answer. IDs match the other files
(`ARCHITECTURE.md` 24 and each spec's open list). At the M0 start (2026-12-12) you accepted every default in 6.2 to
6.4 (OPEN-ITEMS DEC-01), with A11/P1 = yes; they stay listed so you can still change any of them. U2a is new since
then and still open.

### 6.1 Already answered by you (no action needed)

Tell me if you want to change any of these.

| # | Your decision | How the design applies it |
|---|---|---|
| A7 | Limelight offset: a fixed 100 mm code constant (your decision 8b, 2026-12-11) | 100 mm stays. The CAD's 95.0 mm to the lens is shown only as a note, and the mount calibration fits the other mount values. If it disagrees with 100 mm, you see a warning; the constant changes only if you say so |
| G1 | Commit author email: keep your Gmail (your decision, 2026-12-02; confirmed for the public repo 2026-12-14) | Kept, with no history rewrite. The author check only reports (section 7) |
| A12, A27 | No fix, no shot (your decision 13) | Applies to the preset hand shot and to every level of the scoring fallback ladder |
| L1 | Wall readings gated at about +/-30 mm (2026-12-11) | Kept. The escape for a steady reading outside the gate is built but off |
| L3 | Integrate Kinetic features instead of building our own (your Kinetic roadmap rule) | Kinetic's estimator is the fusion; Queen Bee's own filter is dropped |
| A8 | Tip-over caps in the code: 0.328 g lift down, 0.284 g lift up (2026-12-11) | AUTO uses the same caps; recheck once the mass settles, as you asked |
| D11 | Gamepad 2 target picker on, with both exceptions (2026-12-12) | Built (`PORT-MAP.md` 6.2.6); step controls LB = previous, RB = next (2026-12-12) |
| P5 | Mode 2 fires all 4 pre-loads first | Applied |
| Repo | Public GitHub repo `Mercy-Robotics/38063-2026-B` (2026-12-14; private from 2026-12-12) | Applied everywhere |
| U2 | Endgame park: an LED cue at the start of endgame, then a forced park that overrides the driver's controls to make sure of the PARK points (decided 2026-12-12) | At 1:00 left the LED cue; 3 s before the latest safe park start (p90 drive plus a 1.5 s margin, from wherever the robot is) the PARK NOW cue; at it `ForcedPark` puts the lift down and the shovel away, drives to a free LOADING ZONE spot, and holds at rest to 0:00, ignoring the sticks. Rule stops still win, a blocked spot gives the next free one, and it never pushes a robot over 1 s (`AUTO-PLANNER.md` 12.3; `PORT-MAP.md` 6.2.7). New question U2a in 6.2 |
| A5 | Turret zero lost: wait until not shooting, then turn the turret to a hard stop and re-zero from it (decided 2026-12-12) | `TurretRehome` turns slowly to the -200 deg stop (the CAD's zero stop; the cable chain is safe at either stop), recognizes it by Through Bore speed under clamped power, re-zeros, and backs off; shots refused and amber LED meanwhile (`ARCHITECTURE.md` 7.3) |
| J1 | Jams: use the over-current flag and the encoders as redundancy checks (decided 2026-12-12) | `JamWatch`: both = jam; one alone = suspect, logged, with a disagreement alert after 3; still no current reads in matches (`ARCHITECTURE.md` 5.3, 7.2) |
| R1 | Robot model file: commit and publish only once the CAD is approved and the design is frozen (decided 2026-12-12) | The GLB stays on the laptop until `decisions.json` shows both; the public-repo guard enforces it (`TEST-PLAN.md` 7.3, 10.2; `CONFIG-GEN.md` 6.3) |
| S3 | Roller pulley R: "calculate both and decide on one now" (decided 2026-12-12) | **18T**, with a 47T belt 2 (`SHOT-PHYSICS.md` 5.8, `tools/s3_pulley.py`). The same 6.75 cm per 1% wheel error at 140 in with either; the 18T doubles the backspin (S 0.111), so the spin-sign margin doubles (7.2 mm) and the spin-driven scatter is 2.5 to 3 times smaller, for 5.6% more wheel speed (74% of the solver ceiling at 12.0 V) and 0.06 s more spin-up. A CAD change (pulley R, belt 2), queued for the CAD integration pass; `QbConfig` follows the CAD export |
| F1 (QA-01) | FLOWER pull: "FLOWER pull is legal and teams are already running similar shovel designs this season" (decided 2026-12-12, confirmed 2026-12-13) | `FLOWER_PULL_ENABLED` defaults **true**. Each pull keeps its engineering gates: the robot holds 0 balls, POLLEN only from the bottom, never forcing NECTAR out (G418), no pull from a column with opponent NECTAR (QA-04), the last-60 s pull ban (QA-05), and the shovel bench test before the first match use (`ARCHITECTURE.md` 10.4) |
| Lob (QA-02) | FLOWER lob: "Yes, turn on lob" (decided 2026-12-12, confirmed 2026-12-13) | `FLOWER_LOB_ENABLED` defaults **true**. Gates stay: the last 60 s only, plus the margin (G410); never near a HIVE; the dock-pose interlocks; and the lob bench gate (80% or better over 20) before the first match use (`SHOT-PHYSICS.md` 7.5) |
| QA-03 | FLOWER scoring volume, from the official figure you supplied | A ball at least partly between the top ring and the middle ring scores: a ball seated in the middle ring scores, and a top ball sticking out of the top ring scores; a ball wholly above the top ring, or below the middle ring, does not. `EMPTY_FLOWER_SCORES` stays true (the endgame FLOWER planner) |
| DEC-12 | Endgame FLOWER policy: **risk-aware** (decided 2026-12-13) | The endgame FLOWER planner (built on the risk-aware policy; kept off the public repo) is the logic behind `EndgameAdvisor` and FLOWER_NECTAR (`AUTO-PLANNER.md` 17.4); max-points and time-first are not chosen and stay as history. The last-60 s pull ban stays until QA-05 is answered |
| Shovel v2 | The FLOWER shovel is redesigned: full robot width, on front-corner pivots, **FLOWER only, never a floor scoop** (2026-12-13) | The code uses it only through `ShovelIO` and `ShovelMachine` (`ARCHITECTURE.md` 10.2); every v1 blade value is replaced by [WAIT SHOVEL-SPEC-v2] until that spec exists |
| Timeline | Built and driving within 4 weeks, going as far as possible on the advanced features (2026-12-13) | Bring-up-critical code first, then the simulator, the planner, the shot physics, and auto-score (section 4; `ARCHITECTURE.md` 22) |
| Field values | "Use manual values" (decided 2026-12-14): the public repo holds game-manual field values only | `data/field.json` cites Competition Manual TU13 (or a Team Update, FAC, or EFG) for every value. Where the manual gives no exact value the key is flagged [MEASURE] with a default derived from the manual (or a labeled planning placeholder where the manual gives none), listed by `FieldConfig.UNMEASURED_COUNT` and `FieldConfig.unmeasuredKey(i)` and shown as a `field <key> [MEASURE]` placeholder in the health report until the team measures its own field (`docs/FIELD-MEASURE.md`). Dimensions measured from the official field CAD stay in the local project folder, never in a tracked file; `check_public.py` enforces it where the local inventory exists (`CONFIG-GEN.md` 5.7) |

### 6.2 Needed before the code is written (M0 to M8)

| # | Question | Default | Why |
|---|---|---|---|
| A1 | May ported StarterBot code be used under MIT in this repo, and published? | **Answered yes (2026-12-14):** the ported route and control code stays, credited to the 38063 StarterBot repo in README and NOTICE | The routes and controls are ported at your request |
| A2 | Hold-fire button in AUTO_SCORE: LS press hold or D-pad left hold? | D-pad left hold | An LS press can happen by accident during a hard stick push |
| A3, P3 | Choose the TeleOp mode in INIT with a 1 s hold (Y AUTO_SCORE, X AIM_ASSIST, LB MANUAL)? | Yes | Holds, not toggles; A, B, and Menu stay free |
| A11, P1 | LT as a nearest-element assist (FLOWER, GARDEN corner, LOADING ZONE), not FLOWER only? | Yes (accepted 2026-12-12) | One trigger does the nearest job, and the Driver Station shows the pick live |
| P2 | Switch to MANUAL in a match with an RS 1 s hold, and back? | Yes | A lost camera or Pinpoint should not need an OpMode restart |
| P4 | MANUAL copies the StarterBot layout (RT fires, D-pad steps presets)? | Yes | The drivers already know it |
| P6, U4 | Keep M2-32 (two tips) and the shovel tail on M2-12 in the Mode 2 list? | Yes | Both run their FLOWER part while the FLOWER pull is enabled (on by default since F1; the shovel bench test comes first) |
| P7 | Keep a separate backup "QB Manual TeleOp" OpMode? | Yes | It costs one class |
| P8, U3 | Partner presets P0 to P5 stay generic; partner numbers only in the printed booklet? | Yes | The repo is public and stays generic |
| P9 | Menu stays a press toggle (field or robot-centric), an exception to holds, not toggles? | Yes | Same as the StarterBot; the picker's select press is the only other exception |
| U1 | May the TeleOp FLOWER pull finish its drain (about 2.5 s with the v1 shovel; [WAIT SHOVEL-SPEC-v2]) after LT is released, B to abort? | No: releasing LT stops the pull and holds the shovel | Your holds-not-toggles rule: letting go must stop motion |
| U2a | Keep one deliberate cancel for the forced park (gamepad 2 View held 1 s, after 1:00 only)? | Yes | A safety valve for a wrong pose or a field fault the code cannot see; logged, and the PARK NOW cue stays |
| U5 | Pause the volley after a likely HIVE tip: on in AUTO, off in TeleOp? | Yes | In AUTO a wrong count costs the plan; in TeleOp the driver sees the tip |
| S4 | May the FLOWER lob hold the hood on its 80 deg hard stop (the one exception to the 79 deg soft limit)? | Yes; the lob is on (2026-12-12), so this exception is live once the lob bench gate passes | A hard stop is the most repeatable hood angle |
| A9 | With no Pinpoint at INIT, should AUTO run a timed LEAVE? | No motion | A drive with no position can hit a partner |
| A13 | Match builds turn competition mode on in INIT; AUTO's stop never turns it off; the event checklist needs the Driver Station flag file? | Yes | Required by R704, including the AUTO-to-TeleOp change |
| L2 | Reset the Pinpoint at the INIT confirm (the 1 s hold) instead of at PLAY? **Amended 2026-12-14:** the reset waits for the first second after the confirm in which the pods and the hub IMU are still, the gyro re-zeros before START if the robot is moved or drifts, and a robot that is never still does not arm (`LOCALIZATION.md` 6.6.1) | Yes | A hand on the robot during the 0.25 s zero bakes a turn into the gyro for the whole match: the most likely cause of the StarterBot's turn-in-place AUTO |
| R-SPIN-1 | New 2026-12-14. In AUTO, when the Pinpoint heading and a healthy hub IMU disagree (or the spin watchdog trips), hold with zero drive power for the rest of AUTO, or continue on the IMU heading? | Hold (camera-relative pre-load shots still allowed) | A spin turned into a stop costs one AUTO; following an IMU that may itself be faulty (it can freeze or reset after a static shock) can cost a foul. TeleOp keeps the IMU heading mode either way |
| CG2 | Lift soft limits: 2 to 148 mm or 0 to 146 mm? | 2 to 148 mm | Both ends stay off the hard stops |
| CG3 | `measured.json` names who measured by initials or team role only? | Yes | The team has minors, and the repo is public |
| CG4 | May the CAD workflow write `cad/out/code_export.json`? | Yes | It removes most hand-copied values and gives the real clearance map |
| CG5 | Only you set `cad_approved`; should it also name the CAD stage? | Yes, name the stage | A later CAD change then visibly needs a new OK |

### 6.3 Needed before Queen Bee's hub, bench, and beta tests (M2, M9)

| # | Question | Default | Why |
|---|---|---|---|
| A10 | You allowed robot-agnostic field tests on the StarterBot. May they run as a separate FieldLab app on its hub between events (team app reinstalled and checked after), with FieldLab's shared math counted as robot-agnostic? | Yes; never on or the day before an event | The hub and field numbers set every loop budget |
| S1 | Count StarterBot shots filmed at 240 fps as a robot-agnostic ball test (drag and spin)? | Yes | Fits your rule for robot-agnostic tests |
| S2 | Keep shot videos out of the repo and commit only the point tables? | Yes | Size and students' faces |
| A4 | Drive both turret servos from one signal Y cable (saves a write per loop)? | No change until the wiring plan is checked | Needed only if FieldLab shows the slow hub case |
| A6 | Gate: keep the timed crank with S2 re-phase, or a servo with feedback? | Keep the timed crank | No new part; the feedback servo is the fallback if the bench shows slips |
| A14 | If the front REV 2m blocks the loop (FL-01), swap it for an analog laser? | Yes | A blocking read breaks the loop budget |
| DOCK | Should the shovel's docking stop center on the FLOWER (a CAD choice)? | Yes, if it fits [WAIT SHOVEL-SPEC-v2: the v2 shovel sets the dock stop] | Then the dock fixes both axes of the position, not one |
| FL-16 | New 2026-12-14. May FieldLab card FL-16 (`TEST-PLAN.md` 8.4) run on the StarterBot's Pinpoint, on blocks, nothing driven, to settle the Pinpoint facts the research could not (zero time, heading after `recalibrateIMU`, a pose written while calibrating, settings after a power cycle, CRC on the real firmware)? | Yes, under A10's rules (between events, team app reinstalled and checked after) | They set the sim's gyro-zero model and three thresholds; they are robot-agnostic, and Queen Bee's own hub would only answer them at M9 |
| CH | Safe way to test a Control Hub reset on blocks | The bench log's scripted reset; cycling servo power only with you there | No live power cut without you |
| K1 | Run tier A KB tests on Queen Bee's own hub before the robot is built? | Yes; the motion steps of KB-11 and KB-48 wait for mechanisms, on blocks with you, and are skipped on a bare hub (Kinetic fixed its tier A note, B7) | Finds Kinetic problems early with nothing moving |
| K2 | No KB test ever runs on the StarterBot or in FieldLab? | Yes | Keeps the team robot out of beta testing |
| K3 | KB-26 burst test: may one ball be fed by hand, into a net? | Only with your hand at the Driver Hub stop and safety glasses on | A walk-up start needs a reachable stop |
| K4 | May the flywheel alone run above `BetaGuard`'s 0.6 clamp in KB-58 and KB-59, into a net or a CELL with the path clear? | No: those shots stay inside about 120 in | The clamp is the beta-test safety limit |
| BP1 | `BetaPrompts`, like Kinetic's proposed `KineticTestGuard`, refuses in competition mode, and at an event the Driver Station flag file keeps it on, so Robot Check's moving steps would be refused there. Run them in the pit before the pre-event flag step, or exempt Robot Check from the refusal? | Pit before the flag step; at the event, Robot Check's static steps only | Keeps the swap to Kinetic's class exact, and nothing moves with competition mode on |

### 6.4 Later (publishing and targets)

| # | Question | Default | Why |
|---|---|---|---|
| R2 | May the design notes and the earlier proposals be published in the public repo? | **Answered no (2026-12-14):** they were removed from the repo | They are history, not needed to build |
| TGT | Shot and AUTO pass marks (80% still, 70% moving, and so on) are estimates. Set your own once real hit rates exist? | Use the estimates until then | Targets should come from real data |

## 7. The public repo checklist

The repo is public (`Mercy-Robotics/38063-2026-B`, 2026-12-14). These steps hold for every push
(`ARCHITECTURE.md` 3.1):

1. **Author addresses (G1).** Your rule keeps your Gmail as the commit author (confirmed 2026-12-14, no history
   rewrite). `check_authors.py --report` lists every commit address and passes.
2. **Repo setup.** `tools/setup-repo` sets this repo's `user.email` to the address you chose and installs the pre-push
   hook.
3. **Guards.** `check_public.py` passes in the pre-push hook and CI (no field CAD, no email address, no local paths),
   and `check_authors.py` stays a report in CI (the step "Commit authors (report only)").
4. **Your answers (2026-12-14).** A1 yes: the ported StarterBot code stays, credited in README and NOTICE. R2 no: the
   design notes and earlier proposals were removed. R1 is decided (2026-12-12): the robot model file goes in only
   after the CAD approval and the design freeze, which the guard checks.

## 8. Files in this folder

| File | What it holds |
|---|---|
| `ARCHITECTURE.md` | The single plan: loop, threads, IO, faults, mechanisms, autos, Kinetic map, logging, tuning order, sim, milestones (22), open decisions (24), and the change ledger (25) |
| `SHOT-PHYSICS.md` | Ball flight, launch model, lookup table, real-time solver, fire gate, trims, calibration |
| `LOCALIZATION.md` | Odometry, the Kinetic estimator, tags, wall lasers, contacts, faults |
| `AUTO-PLANNER.md` | Mode 1 planner, Mode 2 routes, partner model, live path planning |
| `AUTONOMY.md` | Element-aware AUTO and the fully autonomous TeleOp: world model, perception, planner horizons, live paths, avoidance, driver override, budgets, sim benchmarks, the 3D view, and the four code lanes |
| `AUTO-LANE-A.md` | What the element-aware AUTO planner, the task executor, and `QbAuto` Mode 1 do as built (lane A) |
| `PERCEPTION-WORLD.md` | The webcam processor, the camera model, the trackers, and the world model as built (lane B) |
| `AUTONOMY-LANE-C.md` | The autonomous TeleOp, live paths, the rule avoider, and the driver override as built (lane C) |
| `SIM-ARENA.md` | The sim arena: contact physics, agent robots, contact fouls, and the autonomy view entries (lane D) |
| `AUTONOMY-BENCHMARK.md` | The merged autonomy measured: the record AUTO route scripted against the planner, the autonomous TeleOp among agents, and the loop budgets |
| `PORT-MAP.md` | What happens to each StarterBot class; controls and bindings |
| `CONFIG-GEN.md` | How robot numbers flow from the CAD to `QbConfig` |
| `KINETIC-PLAN.md` | How Queen Bee uses Kinetic (0.1 is the tag table) and the beta tests |
| `TEST-PLAN.md` | Every test, budget, the sim, FieldLab, CI, and the acceptance gates |
| `kinetic-requests.md` | Generic requests, bugs, ideas, questions, and field tests for Kinetic |
| `tools/s3_pulley.py`, `tools/s3_pulley.json` | The S3 roller-pulley calculation behind `SHOT-PHYSICS.md` 5.8 |
| `CHANGES-2026-12-13.md` | Every edit of the 2026-12-13 docs pass |
| `CHANGES-2026-12-14.md` | Every edit of the 2026-12-14 auto-spin reliability pass |
