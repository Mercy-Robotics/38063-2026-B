# Queen Bee code design: start here

Status: design only, no robot code yet (the CAD comes first). Reconciled on 2026-12-11 with Kinetic's FINAL
`INTEGRATION.md`, `ROADMAP.md`, and `BETA-TESTS.md` (pin `lib/qb-prerelease` at 7128e3c, library tree 7eaa9c5), then
fixed the same day after a review (35 problems; `ARCHITECTURE.md` 25 is the merge ledger).
Marks: [VERIFY] = not measured or checked yet, [est] = an estimate, [TUNE] = set on the robot or in the sim.

## 1. The design on one page

**What the robot does.** Queen Bee is team 38063's BIOBUZZ robot: a mecanum drive, a turret shooter with a hood, a
lift, an indexer with a timed gate, a corner intake, and a shovel for FLOWERs. The code's job is to score more than the
StarterBot, safely and the same way every time.

**How the code is built.**
- **One loop, one owner.** Only the OpMode loop touches hardware. Each loop reads every input once (bulk reads, paced
  I2C), decides, and then writes. Targets: loop p50 20 ms, p95 28 ms, nothing over 40 ms without a logged cause. A
  lost Expansion Hub is probed at most twice a second with a hard time cap, and the turret and lift limits are sized
  for the worst loop (`ARCHITECTURE.md` 5 and 7).
- **Four worlds, one robot.** The same `Robot` code runs on the real hub, in a desktop match sim, in log replay, and
  in scripted unit tests. Every decision comes from logged inputs (timing values included), so any match can be
  replayed bit for bit on a laptop (`ARCHITECTURE.md` 4 and 15, `TEST-PLAN.md` 5).
- **Where am I?** A Pinpoint gives odometry. A turret-mounted Limelight reads the HIVE tags, and Queen Bee solves the
  robot pose from them. **Kinetic's pose estimator fuses odometry and those tag poses** (first in SHADOW, then APPLY
  after a sim and replay check). Queen Bee adds only what Kinetic does not plan: four wall lasers (gated at +/-30 mm)
  and known contact points (`LOCALIZATION.md`). A Pinpoint lost mid-match is not fatal: paths stop, shots fall back to
  the camera or presets, and the pose is re-seeded when it returns.
- **Shooting.** A physics model (drag, spin, the two-wheel launch) builds a lookup table on the desktop. Each loop the
  robot solves the shot for its own motion, then runs two short flight checks: run A on the command (it slowly trims
  the table's small errors) and run B on the measured mechanisms at release time (it decides). It fires only when the
  make chance passes. Every refusal has a named reason (`SHOT-PHYSICS.md`).
- **Mechanisms.** Small state machines for the indexer, gate, lift, shovel, and turret, with a clearance map so
  nothing collides, and hard stops only (no limit switches). The turret is never "continuous": it stays inside -190 to
  +190 deg. S2 counts the balls, and if S2 fails the robot caps itself at 3 (`ARCHITECTURE.md` 7 and 10).
- **AUTO.** Mode 2 is a menu of fixed routes ported from the StarterBot (M2-10, M2-11, M2-32, M2-05, M2-03, M2-18,
  M2-12, M2-28, M2-26, M2-30, M2-31); each fires all 4 pre-loads first. Mode 1 is an adaptive planner that picks the
  next task by points per second (at most 432 sequences per plan, 100 ms on the hub). Kinetic plans paths live, but
  never on the main loop while the robot runs; a desktop-built leg library is the cache, and Pedro Pathing follows
  (`AUTO-PLANNER.md`). The FLOWER pull stays off until the rules question and the shovel bench test both pass.
- **TeleOp.** Three modes: AUTO_SCORE (the robot fires on its own), AIM_ASSIST (the driver fires), and MANUAL
  (presets). The one Bindings table is `PORT-MAP.md` 6.2.
- **Kinetic.** The library is copied in byte for byte at the pin and checked by a JUnit test. Each feature is tagged
  INTEGRATE (use Kinetic's), WAIT 1.9.0 or WAIT 1.10.0 (thin stand-in until that release), or BUILD (Queen Bee's own
  code; the request to Kinetic stays open). `KINETIC-PLAN.md` 0.1 has the full table. Match builds turn Kinetic's
  competition mode on in INIT and keep it on through the AUTO-to-TeleOp transition (R704).
- **Measuring before building.** FieldLab, a separate small app, measures the hub, the field, and the sensors on the
  StarterBot between events, and its numbers feed the sim and the budgets (`TEST-PLAN.md` 8).
- **Tuning.** One ordered path through every [TUNE] value, with a symptom table: `ARCHITECTURE.md` 16.1.
- **Tests and gates.** Unit tests per package, exact budget counts, replay of golden logs, a fault matrix (Pinpoint
  loss and return, hub resets, S2 faults, and more), and acceptance gates D0 to D6 before Queen Bee first drives
  (`TEST-PLAN.md` 11).
- **Public repo.** No field CAD or models made from it, no email address in any file **or in commit metadata** (a
  pre-push hook and CI check every commit author), no local paths (`ARCHITECTURE.md` 3.1).

**Safety rules that hold everywhere.** Anything that moves runs on blocks unless the test needs the floor; the user is
present for any motion; nothing runs during a match (R704, R904); the Kinetic session drives only the Kinetic app,
never the Driver Station, and is told before any Kinetic-driven test that moves a motor or servo.

**Files in this folder.**

| File | What it holds |
|---|---|
| `ARCHITECTURE.md` | The single plan: loop, threads, IO, faults, localization and shot summaries, mechanisms, autos, Kinetic map, logging, tuning order, sim, milestones, open decisions, the merge ledger (25) |
| `SHOT-PHYSICS.md` | Ball flight, launch model, lookup table, real-time solver, fire gate, trims, calibration |
| `LOCALIZATION.md` | Odometry, the Kinetic estimator, tags, wall sensors, contacts, faults |
| `AUTO-PLANNER.md` | Mode 1 planner, Mode 2 routes, partner model, live path planning |
| `PORT-MAP.md` | What happens to each StarterBot class; controls and bindings |
| `CONFIG-GEN.md` | How robot numbers flow from CAD to `QbConfig` |
| `KINETIC-PLAN.md` | How Queen Bee uses Kinetic; the reconciliation table (0.1); beta tests |
| `TEST-PLAN.md` | Every test, budget, the sim, FieldLab, CI, and the acceptance gates |
| `kinetic-requests.md` | Generic requests to Kinetic (G1 to G32, bugs, questions K1 to K8) |
| `notes-*.md`, `arch-*.md` | Source notes and the three earlier proposals (history) |

## 2. Questions for the user

Each has a recommended default. The design runs on the default until the user answers. Where the user already
decided, that decision is the default and the question only asks whether to change it.

| # | Question | Default until answered |
|---|---|---|
| **G1** | **Commit email for the public repo.** Your saved commit style keeps your Gmail as the author, but the public-repo rule forbids your email, and a push cannot be undone. Use the GitHub noreply address for this repo? | Yes (noreply); nothing is pushed until you answer |
| A1 | Publish ported StarterBot code under MIT in the public repo? | Yes; until answered, nothing ported is pushed |
| A2 | Hold-fire button in AUTO_SCORE: LS press hold or D-pad left hold? | D-pad left hold |
| A3 | Pick the TeleOp mode in INIT with a 1 s hold (Y, X, LB)? | Yes |
| A4 | Drive both turret servos from one signal Y cable (saves a write per loop)? | No change until the wiring plan is checked [VERIFY] |
| A5 | Turret re-home after START when the zero is lost and cannot be repaired without motion? | OFF (no turret shots, amber LED); the no-motion repair is always on |
| A6 | Gate: keep the timed crank with S2 re-phase, or a servo with feedback? | Keep the timed crank |
| A7 | Limelight offset: the code uses your 100 mm; the CAD says 95.0 mm to the lens. Switch to the measured value once the mount calibration runs? | 100 mm in code; 95.0 shown as a conflict until measured |
| A8 | Relax the acceleration caps in AUTO? | No: AUTO uses the TeleOp caps |
| A9 | With no Pinpoint at INIT, should AUTO run a timed LEAVE? | No motion until answered |
| A10 | FieldLab on the StarterBot hub between events, robot-agnostic tests only? | Yes; never on or the day before an event |
| A11 | LT as a nearest-element assist (FLOWER, GARDEN corner, LOADING ZONE) instead of FLOWER only? | FLOWER only until answered (recommended: yes) |
| A12 | Your rule is "no fix, no shot", for the hand shot too. Should the preset hand shot ever be exempt, with a "no fix" warning? | No: no fix, no shot |
| A13 | Match builds turn Kinetic competition mode on in INIT; AUTO's stop never turns it off (only TeleOp's stop or a pit OpMode); the event checklist also needs the Driver Station flag file. OK? | Yes |
| A14 | If the front REV 2m blocks the loop (FL-01), swap it for an analog laser? | Yes |
| P2 to P9 | Controls: RS 1 s switch to MANUAL, MANUAL like the StarterBot layout, route M2-32 (two tips with the shovel), a backup MANUAL OpMode, generic partner presets, Menu stays a toggle (`PORT-MAP.md` 16). P5 is settled: Mode 2 fires all 4 pre-loads | Yes to each |
| U1 | **Proposed exception to "holds, not toggles":** may the TeleOp FLOWER pull finish its drain and retract (about 2.5 s) after LT is let go, B to abort? | No: releasing LT stops the pull and holds the blade |
| U2 | Park by itself at the latest park time? | No: cue the driver only |
| U3 | Partner presets P0 to P5, routes M2-30 and M2-31 generic, partner numbers only in the printed booklet? | Yes |
| U4 | Mode 2 route list, with the new shovel tail on M2-12? | Yes (the tail runs only once the FLOWER pull is enabled) |
| U5 | Pause the volley after a likely tip: ON in AUTO, OFF in TeleOp? | Yes |
| F1 | Keep the FLOWER pull (`FLOWER_PULL_ENABLED`) off until the G418 Q&A answer and the shovel bench test both pass? Routes M2-32, M2-12, M2-30, and M2-31 then park without their FLOWER tail | Yes (off) |
| L1 | Your wall gate is +/-30 mm. Add an escape for a steady reading outside it? | No: keep +/-30 mm (the escape is built but off) |
| L2 | Reset the Pinpoint at the INIT confirm instead of at PLAY? | Yes [VERIFY with the user] |
| L3 | Keep Queen Bee's own fusion filter instead of Kinetic's estimator? | No: the final Kinetic roadmap says use Kinetic's (INTEGRATE) |
| S1 | Count StarterBot shots filmed at 240 fps as a robot-agnostic ball test (drag and spin)? | Yes |
| S2 | Keep shot videos off the public repo (size, faces); commit only the point tables? | Yes |
| S3 | Bench the 16T against the 18T roller pulley for launch spread? | Yes (a part swap, no CAD change) |
| S4 | May the FLOWER lob hold the hood against its 80 deg hard stop (the one exception to the 79 deg soft limit)? | Yes, but the lob stays off anyway |
| K1 | Run tier A (hub only) Kinetic beta tests on Queen Bee's own hub before the robot is built? | Yes; nothing moves |
| K2 | Kinetic beta tests never run on the StarterBot or in FieldLab? | Yes |
| K3 | KB-26 burst test: may one ball be fed by hand, into a net? | Only with the user at the stop button and safety glasses on |
| R1 | May Queen Bee's robot model file (its own CAD, no field CAD) be public? | Yes, if it holds no field CAD |
| R2 | May the scrubbed notes and old proposals (`notes-*.md`, `arch-*.md`) be public? | Keep them out of the public repo until the user says yes |

## 3. Measure these first

In this order. Items 1 to 8 need no Queen Bee robot; items 9 to 12 wait for Queen Bee's bench. Every run that moves
anything is on blocks with the user present.

1. **Balls (P1, P2):** mass, diameter, and roundness of 20 POLLEN and 20 NECTAR from each lot; squish and bounce.
   Every drag and launch number depends on them.
2. **FL-01 hub costs:** time per bulk read, I2C read, and write; how long the front REV 2m read blocks; **how long one
   Expansion Hub probe takes** with the RS-485 cable pulled (this sets the probe cap `EH_PROBE_MAX_MS`); and **how long
   one failed I2C read takes** with the Pinpoint, S1, and the wall laser unplugged one at a time.
3. **FL-02 loop and GC:** a 10-minute loop histogram with a busy mix, GC pauses (also with Pedro following a path and
   with a worker pathfinder call), the worker thread's priority and CPU group, and **the first 2 s after START** with
   and without the INIT warm-up.
4. **FL-03 CPU speed:** the hub-to-laptop factor F (loop budgets assume 8 [est], the planner 10) and the Kinetic
   pathfinder's time per call on a field-size grid (it decides which uses may plan live on the worker).
5. **FL-04 field:** wall height (295.8 mm or 290.5 mm), glass-to-glass size, and the HIVE positions.
6. **FL-15 SD card:** the longest log-write stall, which sizes the log ring.
7. **FL-09 and FL-10 Limelight:** latency, frame rate, and HIVE tag poses per tilt state.
8. **P4c servo PWM frame:** the delay from a servo command to motion (0 to 20 ms at the default 50 Hz frame), and
   whether the goBILDA and Axon servos take a shorter frame [VERIFY]; it is most of the release-timing spread.
9. **Queen Bee bench, encoders and ratios:** Through Bore counts per turret turn (22,528 [VERIFY]), lift counts per mm
   (4.81 [VERIFY]), the flywheel belt ratio (16:24 in CAD vs 1:1 in the spec) and its spin-down inertia, and the
   turret's top speed (about 300 deg/s [est]) for the feedforward clamp.
10. **P4b flywheel observer error:** the wheel-speed estimate's real error, steady and right after a shot. Until it is
    measured the solver assumes 1.0%, which makes the fire gate cautious.
11. **Queen Bee bench, sensors:** the S1 color sensor's integration time and how many balls stay UNKNOWN at full
    indexer speed and at `TYPE_SPEED`; the Limelight mount (code 100 mm vs CAD 95.0 mm) by the mount calibration.
12. **Queen Bee bench, hood:** hood angle accuracy against its feedback. The FLOWER lob would need a launch spread
    under about 15 mm (hood about 0.3 deg) even with the backstop catch; if the hood cannot hold that, the lob stays
    off.
