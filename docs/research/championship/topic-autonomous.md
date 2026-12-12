# Topic: autonomous routines in championship robot code

Research for Queen Bee (FTC 38063, BIOBUZZ 2026-27) and the Kinetic dashboard. Written 2026-12-11. No Queen Bee code
exists yet.

**What this file is.** A side-by-side look at how championship FRC teams (and two strong FTC teams) build their
autonomous routines: path planning and following, auto choosers, adaptive or decision-tree autos, vision-based
game-piece pickup, recovery from failures, timing and last-seconds safety, and how they test autos. It explains the
math, ranks the approaches, and says what Queen Bee and Kinetic should add.

**What it builds on (not repeated here).** `docs/design/AUTO-PLANNER.md` (the receding-horizon planner, `ParkGuard`,
re-plan triggers, leg graph, Mode 2 routes, the Mode 1 vs Mode 2 rule), `notes-practice-autos.md` (6328's 2024
centerline autos, Penumbra, utility AI, visibility graph), `LOCALIZATION.md` (`DriveToPose`, `OffsetFilter`),
`TEST-PLAN.md` (desktop match sim, `PartnerBot`, fault matrix, FieldLab), and the six source notes in this folder
(`source-1678.md`, `source-254.md`, `source-2910.md`, `source-4414-site.md`, `source-4414-falcon.md`,
`source-peers.md`). Where a source note already explains an idea, this file names it in one line and links the code.

**How it was read.** Source notes plus new reading of the code itself on github.com and raw.githubusercontent.com,
file by file. Nothing was cloned, downloaded to disk, built, or run. The GitHub API hit its rate limit partway through,
so the 6328 and FTC 8393 files below were read as raw files on the `main` and `states` branches on 2026-12-11. On that
date the head of 6328's `main` was commit `5f53c92` (published 2026-11-06) and the head of 8393's `states` was
`936411d` (2026-10-14), so the links below are pinned to those commits and the line numbers hold at them (counted
from the top of each file, license header included).

**Licenses.** 6328 (MIT), 254 (MIT), 2910 (MIT): ideas and code may be reused with the notice kept. 1678 has no
license of its own (only the WPILib BSD notice): ideas only. FTC 8393 carries only the FTC SDK template license on a
repo whose own files have no header: ideas only. 4414's 2026 code is not public (binder and Chief Delphi posts only).
This file quotes no code; names of classes, methods, and constants are given so you can find them.

**Marks.** [UNVERIFIED] = not confirmed from code or a primary source. [calc] = my own arithmetic. [est] = estimate.
[inference] = my reading of why a team did something. [VERIFY] = check against the FTC library or the robot before
building on it.

---

## 0. The short version

1. **No championship team has a planner like Queen Bee's Mode 1.** The most adaptive FRC autos (6328 in 2026, 254 in
   2025) are branching scripts with a few live decisions inside: "which balls to sweep right now", "which launch pose is
   closest", "retry the piece I dropped". Queen Bee's design is ahead on decision-making. What it can still borrow is
   the **reflexes** around the decisions: stuck detection, tilt escape, time boxes, and scan-then-route pickup.
2. **6328's "beached" reflex is the best new recovery idea.** If the IMU says the robot is tilted more than 3 deg (for
   example sitting on a ball), the follower is overridden and the robot drives downhill, faster the more it is tilted.
   ([BeachedUtil.java][6328-beached])
3. **Blocked-path detection should be a ratio, not only an absolute floor.** 1678 flags a collision when measured
   speed is at most 45% of planned speed for 150 ms, mid-path only. Queen Bee's current rule (commanded over 6 in/s,
   measured under 2 in/s for 0.3 s) misses the partial block, such as pushing a partner at 20 in/s.
4. **Vision pickup at championship level is "look, then route, then drive with a time cap".** FTC 8393 points its
   turret Limelight at two spots, merges the ball blobs, projects them to the floor, picks a path type (lane, cluster,
   or general), and drives it with a stuck check on every waypoint and a 3.5 to 5 s cap. That is the right shape for
   Queen Bee's `COLLECT SEEN` on a Control Hub.
5. **Far balls are badly placed by a camera.** Ground distance from a camera is `h / tan(angle down)`, so one degree of
   pitch error moves a ball 1.5 in at 27 in away but 5.8 in at 57 in away (camera 10 in up) [calc]. Re-look when closer.
6. **Timing: everyone backs out from the end.** 6328 computes the latest moment to leave as AUTO length minus the
   stored trajectory time; 8393 decides at 28.9 s whether to drive a short park or simply stop; 254 jumps to its last
   task at 12 s. Queen Bee's `ParkGuard` already does this better (live path time, p90). Borrow the **time boxes** on
   each task and a **start-delay and per-step time floor** for partner coordination.
7. **Choosers are moving from lists to questions.** 6328's `AutoSelector` shows a routine plus up to six follow-up
   questions that belong to that routine; 254 and 8393 use a typed string ("f lf 3f af af") that is parsed into steps.
   Both suit a gamepad-only INIT menu under FTC's R704.
8. **End every motion on "arrived, or time is up, or stuck".** 2910's autos wait for "at setpoint" with no timeout in
   several places, so a partner in the way hangs the auto; 6328's trajectory follower ends on time only. 8393 does all
   three per waypoint. Queen Bee's "every wait is bounded" rule is right; make "stuck" the third exit.
9. **Testing autos with fake robots.** 6328's sim can add up to four "disruptor" robots, friend or foe, that drive
   stored paths and take balls out of the ball sim. 1678 has a dashboard switch that fakes a crash. Queen Bee's sim has
   a `PartnerBot`; add opponent and partner ghosts that **eat balls**, and a fake-crash and fake-tilt injector for the
   practice field.
10. **Kinetic should offer generic auto tools:** a question-style INIT picker, ghost robots in the sim and field view,
    a stuck/blocked detector helper with field markers, a tilt-escape helper, an AUTO timeline with "latest start"
    bars, and an object-on-the-floor projection helper for a moving camera (section 12).

---

## 1. What Queen Bee already has (so this file only adds)

| Area | Already in the Queen Bee design | Where |
|---|---|---|
| Decision-making | Receding horizon, depth 3, expectimax tip splits, deterministic tie order, commitment bonus | `AUTO-PLANNER.md` 8 |
| Re-plan triggers | Task end, missed pickup, missed tip, blocked path (absolute stall rule), bump, shot refused, device fault, time marks | `AUTO-PLANNER.md` 9 |
| Paths | Leg library built at build time, `LegGraph` time-dependent Dijkstra, joins from a live pose, Pedro follows | `AUTO-PLANNER.md` 10 |
| Recovery | Missed pickup retry, FLOWER stack retry, bump re-plan, yield and back 4 in, device-loss masks | `AUTO-PLANNER.md` 11 |
| Deadline | `ParkGuard` latest-start check every loop with p90 times; outputs zero by 29.7 s | `AUTO-PLANNER.md` 12 |
| INIT | Gamepad picker, partner presets, task off-switches, plan preview, start-pose check | `AUTO-PLANNER.md` 13.4 |
| Fallback | Mode 2 routes; `PlannerFallback` rules | `AUTO-PLANNER.md` 8.7, 15 |
| Tests | Deadline fuzz, fault sim, Monte Carlo mode table, partner presets in sim | `AUTO-PLANNER.md` 21, `TEST-PLAN.md` 6 |

The gaps this file finds are small and concrete: a ratio-based block test, a tilt escape, a scan-route-drive pickup
pipeline with a ball memory, per-task time boxes, partner timing knobs in INIT, ghost robots that eat balls in the sim,
and a few follower details.

---

## 2. Team by team, at a glance

| Team (year) | Path tool and follower | Chooser | Live decisions in AUTO | Vision pickup | Recovery | Timing | Auto tests |
|---|---|---|---|---|---|---|---|
| 6328 (2026) | Choreo trajectories; own follower (x, y PID plus feedforward, ends on time); `DriveToPose` | Routine plus up to 6 questions; start-delay number | Sweep mode by answer; salesman live intake; dynamic bounds from seen robots; closest return pose | Salesman optimizer (off the roboRIO) | Beached escape inside the follower | Time boxes; latest-leave from stored path time | Sim with up to 4 ghost robots; one "builds without error" test |
| 254 (2025) | AD* on a grid plus cached legs; modified PathPlanner follower in the path frame | Start, feeder mode, two typed strings | Interpreter of the strings; retry lost piece; greedy floor pickup | Greedy nearest floor piece | Lost-piece retry after 1.5 s | Jump to the end task at 12 s | None in repo; Maple-Sim |
| 1678 (2026) | Choreo; vector PID on error length | Choreo `AutoChooser`, 12 routines | None (fixed routines) | None | Collision detect and back off; bump by pitch events | 3 s fire timeouts; 3 s bump timeout | Fake-crash switch; sim test commented out |
| 2910 (2026) | Chains of drive-to-point with pass-through radii | Pre-built for both alliances | None | None | None (several waits have no timeout) | Fixed waits; a 15 s floor in one auto | None |
| 4414 (2026) | Drive-to-point state machine, paths drawn in Nautilus | One auto every match | [UNVERIFIED] | "Slam" a known pile-up spot | [UNVERIFIED] | [UNVERIFIED] | [UNVERIFIED] |
| FTC 8393 (DECODE) | Road Runner actions with own waypoint follower | One OpMode per start, a string per OpMode | String grammar; smart park | Turret Limelight scan, ground projection, path types | Stuck check per waypoint; per-waypoint max time; path regenerate | Smart park at 28.9 s; stop-all at 31 s | None found |

Sources: 6328 [AutoCommands][6328-ac], [AutoBuilder][6328-ab], [AutoSelector][6328-sel]; 254 [PathfindingAuto][254-pfauto];
1678 [AutoModeBase][1678-amb], [AutoModeSelector][1678-ams]; 2910 [AutoFactory][2910-af]; 4414
`source-4414-site.md` 5; 8393 [AutoPidNew][8393-auto], [BrainSTEMRobot][8393-robot].

---

## 3. Path planning and following

### 3.1 Four ways to follow a path, with the math

Let `p` be the robot position, `p_ref` the path's reference point now, `v_ff` the path's own velocity there, and
`e = p_ref - p` the error.

**(a) Separate x and y PIDs plus feedforward (6328).** `v_cmd = v_ff + (kP e_x, kP e_y)`, heading has its own PID plus
the path's turn rate. The command ends when the trajectory's time has run out, whatever the error.
([DriveTrajectory.java][6328-dt]) Simple, but the gain is the same in every direction.

**(b) One PID on the error's length (1678).** `v_fb = (e / |e|) PID(|e|)` with a 0.5 in dead zone, so the correction
always points straight at the reference and the gain is the same in every direction. (`source-1678.md` 6.1)

**(c) Path-frame gains (254).** Rotate the error into the path's frame, where `t` is the travel direction:
`e_along = e . t`, `e_cross = e . n` (`n` is `t` turned 90 deg). Then `v_fb = kA e_along t + kC e_cross n`, with
kA 3.0 and kC 6.0. In matrix form this is `v_fb = R diag(kA, kC) R^T e`, a gain that is twice as stiff sideways as
along the path. Why: being late costs a little time; being off to the side hits things and misses shots.
(`source-254.md` 8.1, [PPHolonomicDriveController.java][254-ppctrl])

**(d) Drive-to-point chains with pass-through radii (2910, 4414).** No trajectory at all. Speed toward the next point
is `v = min(|PID(d)| + f, v_max)` with a friction floor `f`, and the robot switches to the next point when it is
within that point's radius (2910 uses 3.5, 2.5, 2.0, 1.0, and 0.5 m on intermediate points). (`source-2910.md` 7.1)

**How much a pass-through radius cuts a corner [calc].** The robot leaves the incoming leg at a point `A`, `r` before
the corner `C`, and heads for the next point. If that point is far away, the new line has about the outgoing direction
`u_out`, and its distance from the corner is `|(C - A) x u_out| = r |u_in x u_out| = r sin(phi)`, where `phi` is the
turn angle. So 2910's 2.0 m radius at a 30 deg turn cuts the corner by about 1.0 m. On an FTC field, a 6 in radius at
a 90 deg turn cuts 6 in. Any keep-out near such a corner must be grown by at least `r sin(phi)` plus the follower's lag.

**FTC mapping.** Pedro Pathing is Queen Bee's follower and already corrects in a path-relative way (translational,
heading, drive, and centripetal terms; `notes-practice-autos.md` 2.1). Do not replace it. Take three things:

1. Log `e_along` and `e_cross` separately for every leg (254); cross-track error is what predicts a wall hit or a bad
   shot. This is already a borrow in `source-254.md` item 12; the new point is to use `e_cross` as a **gate input** for
   shoot-on-the-move legs: refuse to fire while `|e_cross|` is over a limit [TUNE].
2. For planner-built legs (spill clusters, seen balls) that are not in the leg library, a waypoint list with a
   pass-through radius per point is a compact way to describe a route. The `JoinCheck` must then test the **cut
   corner** (grown by `r sin(phi)`), not the polyline.
3. The 1678 dead zone on the error vector and the "divide by |e|" guard apply to Queen Bee's own `DriveToPose`.

### 3.2 Finishing moves (drive-to-pose)

| Team | Law | Finish rule | Source |
|---|---|---|---|
| 254 | 1-D profile on distance, seeded with the current speed toward the goal; feedforward faded to zero inside 0.1 m; P 5.0 | 4 cm and 2 deg | `source-254.md` 5.1 |
| 6328 | 1-D profile on distance (4 m/s, 4 m/s^2), seeded the same way; feedforward faded from 5 cm to 1 cm; kP 1.8 | 1 cm and 1 deg | `source-peers.md` 3.3a |
| 1678 | Vector PID (3.5, 0.1, 0.2) | In tolerance **for 40 ms** (a delayed boolean) | `source-1678.md` 6.2 |
| 2910 | P on distance plus 2% friction floor, capped | Inside the point's radius (6 in default) | `source-2910.md` 7.1 |

The math of "seeded with the current speed": `v0 = max(0, v . u)`, where `u` is the unit vector from the robot to the
goal. Starting the profile at `v0` instead of 0 stops the robot from braking and re-accelerating when a drive-to-pose
takes over from a moving path. **Queen Bee:** `LOCALIZATION.md` 11.4 `DriveToPose` should take all three: seed, fade,
and "in tolerance for N ms" (start at 60 ms, about three Control Hub loops [est]).

### 3.3 Transitions on geometry, not on time (6328, 1678)

6328 ends many steps when the robot **crosses a field line**: helpers `xCrossed` and `yCrossed` compare the pose with a
line (allowing for the robot's half-length), and `waitUntilXCrossed` races a drive. For example, the return drive is
cut short as soon as the robot is back past the starting line, and the shot then starts.
([AutoCommands.java L1119-L1180][6328-ac-cross], `returnLaunchAndIndexMindfully` L767-L816) 1678 crosses its bump by
pitch events (nose down past -10 deg, then level within 5 deg). (`source-1678.md` 6.4)

**FTC mapping.** For Queen Bee, "start the intake when the robot crosses into the GARDEN lane" or "start the shot when
inside the shot cone" is more robust than "start at t = 4.2 s", because a slow or bumped robot still does things in
the right place. Pedro's parametric callbacks (fire at a fraction of the path) are the closest built-in [VERIFY the
Pedro 3 callback API]; a pose-based line test in the task tree is safer because it does not depend on the path's
parameter after a re-plan.

### 3.4 How a motion ends

| Team | Ends on arrival | Ends on time | Ends on stuck |
|---|---|---|---|
| 6328 trajectory follower | No | Yes, only time | No (but the beached override runs inside it) |
| 2910 drive-to-point | Yes | Only where a `raceWith(waitSeconds)` was added; several waits have **no** timeout ([AutoFactory L344-L399][2910-af-dtp]) | No |
| 2910 path follow | Within 0.2 m | Trajectory time | No |
| 254 pathfinding follow | Within 0.2 m | Trajectory time plus 0.25 s | No |
| 1678 Choreo | Trajectory end | Yes | Collision race (section 7.1) |
| FTC 8393 waypoint | Per-waypoint tolerance | Per-waypoint `setMaxTime` (0.6 to 10 s) | Yes: speed under 15 in/s and turn rate under 10 deg/s for 0.15 s, checked only after 0.5 s ([PathDriveParams][8393-pdp]) |

**Queen Bee:** every `MoveTask` ends on the first of: arrived (in tolerance for N ms), time box passed, or stuck
(8393's rule with FTC numbers, start at 6 in/s and 15 deg/s for 0.2 s, after 0.5 s [TUNE]), and logs which one.
The stuck exit feeds the existing `Blocked path` trigger.

---

## 4. Choosers and pre-match setup

### 4.1 Four styles

1. **Routine plus questions (6328).** `AutoSelector` shows a routine list. Each routine declares up to six questions,
   each with a fixed list of answers; only the chosen routine's questions are shown. An unanswered question takes the
   first answer as its default. Once AUTO is running and answers have been read, the selector stops reading the
   dashboard, so a mid-auto click cannot change anything. A separate "offset time" number delays the start (for a
   partner who goes first). ([AutoSelector.java][6328-sel], [RobotContainer.java L136-L141][6328-rc])
   The 2026 answers mix start spots (trench, bump, center), sweep styles, return sides, and "bounds" modes such as
   `DYNAMIC_ETHICAL` (section 5.1).
2. **Typed strings (254, FTC 8393).** 254's drive team types a scoring sequence and a level sequence; a repeating
   "next action" command plays one character at a time and echoes what it understood (`source-254.md` 7.1). 8393's
   autos are strings such as "f lf 3f af af": the first letter is the start (near or far), then each pair is a
   collection source (1, 2, 3, gate, loading, Limelight "a") and a shooting side; a parser builds the action list and
   throws a clear error for an untuned combination. A second string holds per-shot earliest times.
   ([AutoPidNew.java L44-L53, L113-L250][8393-auto])
3. **Named routines, lazily built (1678).** Twelve routines in Choreo's chooser; each records its start pose. A "do
   nothing" option is commented out. ([AutoModeSelector.java][1678-ams])
4. **Pre-built for both alliances (2910).** Every loop while disabled, the selected auto is built for red and blue
   and cached; the selection resets to idle after each match. (`source-2910.md` 7.3)

8393 also ships **variants as separate OpModes**: near "solo" vs near "partner", and far "Limelight" vs far "no
Limelight" ([autosComp folder][8393-comp]). That is a fallback ladder chosen before the match: if the camera is
flaky at an event, the drive team picks the no-camera auto.

### 4.2 FTC mapping

Queen Bee's INIT picker (`AUTO-PLANNER.md` 13.4) already has mode, start, partner preset, partner park, and task
off-switches on the gamepad. Add:

1. **Question model.** Each mode declares its questions, so Mode 2 route M2-18 can ask "give-up time for the partner
   tip" while Mode 1 does not show it. Defaults are the first answer; answers freeze at START (6328).
2. **Start delay** in 0.5 s steps, 0 to 5 s [est], and **per-task earliest-start times** as partner-preset fields
   (8393's shot-time string, 2910's 15 s floor in its depot auto). The planner treats them as hard windows, like the
   partner lanes.
3. **A "no camera" switch** that forces the planner's health mask to "Limelight off" from INIT, so an event-day camera
   problem is a menu choice, not a code change (8393's variants).
4. **Echo line** on the Driver Station: one short string that encodes every answer, for example "R S1 M1 P3 d1.0", so
   the drive coach can read it back before the match (254).

---

## 5. Adaptive and decision-tree autos

### 5.1 6328 (2026): branching script plus live sweeps

The main routine ([AutoBuilder.java][6328-ab], `sempleSalesman` and siblings) is a fixed skeleton with branches chosen
by the INIT answers: enter the neutral zone through the trench or over the bump, then one of about eight sweep styles
(stored Choreo sweeps, or the live "salesman" intake), return to a launch pose, fire, and repeat. Live decisions:

- **Salesman intake for a fixed time box** (2.5 s first, 3.0 s later; section 6.1).
- **Dynamic bounds from seen robots** ([AutoCommands.java L619-L680][6328-ac-bounds]). The neutral zone is split into
  four quadrants. Starting from the robot's "home" quadrant (by return side and alliance), it adds the ally-side
  neighbor if no robot is seen there; if `ethical` is false it may also add the opponent's quadrants when they are
  empty. The salesman is then confined to those bounds. The quadrant indices use a neat trick: with quadrants numbered
  0 to 3 as (x half, y half) bits, `home XOR 1` is the other y half, `home XOR 2` the other x half, and `home XOR 3`
  the diagonal.
- **Closest return with a prediction** ([L684-L701][6328-ac-return]): pick the left or right launch pose by distance
  from the pose **0.8 s ahead** (`p + 0.8 v`), so a robot already heading one way does not U-turn.
- **Return path that bends around obstacles without a planner** (L715-L765): the target's x is blended between the
  launch pose and a point 1.5 m into the neutral zone with `t = cbrt((|dy| - 0.1) / 0.3)`, clamped; while the robot is
  far off in y, it first lines up, then comes home. The heading target switches from "face the goal" to "face travel"
  by zone.
- **Leave-for-coast clock** (section 8.1).

### 5.2 254 (2025): an interpreter

A repeating "next action" reads the step string and builds the step at run time; inside a step it retries a dropped
piece after 1.5 s, intakes while driving if empty, cuts to the end task at 12 s, and picks floor pieces nearest-first.
(`source-254.md` 7.1, [PathfindingAuto.java][254-pfauto] L124-L243, L331-L357, L448-L520)

### 5.3 4414 and 2910: one deterministic state machine of drive-to-point goals

4414 runs one auto every match, chosen for shooting time, end position, and partner safety, built as a state machine
whose states set a drive-to-point goal and subsystem states (`source-4414-site.md` 5.2 to 5.3, from Chief Delphi
posts; no code). 2910's autos are long chains of drive-to-point steps with a few fixed waits.

### 5.4 FTC 8393: string-compiled actions with a smart park

The string (section 4.1) compiles into a fixed action list. The live parts are the Limelight collect (section 6.2), a
gate-hit test (`hitGateVelThreshold` 15 in/s ends the gate drive once speed falls under it; [inference] that a speed
drop means the robot has pushed the gate as far as it goes), and the smart
park (section 8.2). ([AutoParamsPid.java][8393-params], [AutoPidNew.java][8393-auto])

### 5.5 Ranking the decision layer

| Rank | Approach | Adapts to | Cost to build and test | FTC fit |
|---|---|---|---|---|
| 1 | Queen Bee Mode 1: receding-horizon expected points per second (design only) | Misses, tips, partner, blocks, time | High; needs the sim to trust | Good if the hub budget holds (`AUTO-PLANNER.md` 8.3) |
| 2 | 6328: question-branched script plus live sweeps, dynamic bounds, predicted return | Ball spread, other robots in the zone | Medium | Good, except the optimizer (section 6.1) |
| 3 | 254: string interpreter with retry, time cut, greedy pickup | Lost pieces, time | Low to medium | Very good; strings suit a gamepad |
| 4 | 8393: string grammar plus vision collect plus smart park | Ball spread, end time | Low | Proven on a Control Hub |
| 5 | 4414: one fixed partner-safe state machine | Nothing live [UNVERIFIED] | Low | Good as a default plan |
| 6 | 2910: drive-to-point chains with fixed waits | Nothing | Lowest | Fine as a skeleton only |

**Reading the table.** No team at the top of FRC relies on a general planner; they win with a short list of
well-tested routines plus a few live decisions. That supports `AUTO-PLANNER.md` 16 (Mode 1 is used only when the sim
says it beats the best Mode 2 route on both the mean and the worst 10%). The live decisions the FRC teams found worth
coding (sweep a region for a fixed time, pick the closest return, retry a lost piece, cut to the end task) should also
exist **inside Mode 2**, so the fallback is not dumb.

---

## 6. Vision-based game-piece pickup

### 6.1 6328: the salesman, and how it drives

`source-peers.md` 3.3c explains the optimizer (a 1 s quadratic intake path, sigmoid rewards, Sleipnir off the
roboRIO). New here is how the robot **drives** it ([SalesmanCommands.java][6328-sales]):

- Target = the optimizer's path point 0.25 s ahead of the intake's current pose.
- **Turn only if needed:** if the intake heading is within 30 deg of the path's heading, keep the current heading;
  otherwise turn only to 30 deg short of it. This saves time spent turning, since a wide intake does not need to face
  the ball exactly.
- The target is clamped inside the allowed bounds shrunk by the robot's radius.
- **Speed set by how good the sweep is:** `v_max = lerp(3.0, 1.8, (R - 15) / (70 - 15))` m/s, where `R` is the
  optimizer's reward. A rich sweep (many balls) is driven slowly so the intake can swallow them; a poor one fast.
  (WPILib's `interpolate` clamps the fraction to 0..1 [UNVERIFIED in this pass].)
- x and y PIDs (kP 6.0), heading PID (kP 8.0), and the beached override (section 7.2) on top.

### 6.2 FTC 8393: scan, project, route, drive (on a Control Hub)

This is the closest match to Queen Bee: a **turret-mounted Limelight 3A** and Pinpoint.

**Scan** ([BrainSTEMRobot.java L125-L155][8393-robot-scan]). Clear old scans; turn the turret to face look point 1;
wait 0.25 s for the image to settle; take a scan (2 snapshots, blobs within 2.25 in merged). If fewer than 2 balls
were found, turn to look point 2 and scan again. Then the turret goes back to tracking.

**Project to the floor** ([Limelight.java L158-L167][8393-ll]). For a blob at angles `tx` (right) and `ty` (down is
negative), with the camera `h_c` above the floor and a ball radius of 2.5 in:

```
h       = h_c - 2.5 in                 (height of the camera above the ball's center)
forward = h / tan(-ty)                 (plus a fixed axial offset)
side    = sqrt(forward^2 + h^2) * tan(tx)
field   = camera position + rotate((forward, -side), camera heading)
```

The camera heading is robot heading plus turret angle. The code has no camera pitch term, so it assumes `ty` is
already measured from level [UNVERIFIED whether their camera is mounted level].

**How good is that guess [calc]?** Differentiate: `d(forward)/d(ty) = h / sin^2(ty)`. With `h` = 10 in:

| Angle down | Ball distance | Error per 1 deg of angle error | Error per 1 deg of turret yaw error |
|---|---|---|---|
| 20 deg | 27.5 in | 1.5 in | 0.5 in |
| 10 deg | 56.7 in | 5.8 in | 1.0 in |
| 5 deg | 114 in | 23 in | 2.0 in |

So a far ball's distance is close to useless; its bearing is fine. Plan the first leg toward the **bearing** and
re-look (or trust the intake-side webcam) when within about 30 in.

**Route** ([PathGenerationParams.java][8393-pgp], [PathFinder.java][8393-pf], `source-peers.md` 3.3d). Three path
types: a **lane** when balls lie in a 6 in strip (9 in against the back wall), a **cluster strafe** when blobs merge
within 5.5 in, and a **complex** path otherwise, where every order of the seen balls is scored by path length plus 10
in per 90 deg of turning plus an end-heading cost. If the plan is not a lane but a "giant clump" was seen, the code
re-plans to the clump's center alone. Up to 5 regeneration attempts. Balls are kept 2.5 in inside the walls and
outside a rectangle near the gate.

**Drive** ([BrainSTEMRobot.java L227-L288][8393-robot-drive]). Each waypoint gets the stuck exit (section 3.4); the
whole drive gets a cap: 3.5 s for a lane or a one-ball complex path, 5 s for a complex path. If no path appears within
`maxLimelightWaitTime` (1 s), the step gives up.

**How many orders [calc].** Visiting up to 4 of `n` seen balls in order: `n=4`: 4 + 12 + 24 + 24 = 64 orders; `n=6`:
6 + 30 + 120 + 360 = 516. Both are tiny for the hub; cap `n` at 6 by keeping the nearest.

### 6.3 254 and 3476: the simple and the careful memory

- **254** picks the nearest remaining floor piece to the current pose and removes it from the list once chosen
  (`source-254.md` 7.1). Greedy, but never stuck on a ghost.
- **3476** keeps seen balls with a time stamp and forgets one when it should be in view but is not
  (`source-peers.md` 3.3e). This is the rule that keeps a ball map honest.

### 6.4 FTC mapping for Queen Bee

Queen Bee has two cameras: the turret Limelight 3A (AprilTags) and a front UVC webcam for balls in the intake view
(`ARCHITECTURE.md`, `WebcamIO`). `COLLECT SEEN` and `COLLECT SPILL` in `AUTO-PLANNER.md` should use this pipeline:

1. **Look.** Webcam first (no pipeline switch, no turret move). The turret Limelight scan (8393 style) only when the
   planner has no shot pending, because switching the Limelight to a color pipeline costs frames and takes the camera
   off the tags (`notes-practice-autos.md` 3.2) [VERIFY pipeline switch time on the 3A].
2. **Project with a 3D ray, not the 1-D formula.** Use the camera pose **at the frame's capture time** (turret
   angle and robot pose from the history buffers, `LOCALIZATION.md` 8.3):
   - Build the unit ray in the camera frame from `(tx, ty)`: `r_cam = normalize(1, -tan(tx), tan(ty))` (x forward,
     y left, z up; `tx` positive to the right and `ty` positive up, as the Limelight reports them [VERIFY the signs
     on the 3A]).
   - Rotate it by the camera's mount pitch (state the sign: here pitch is positive when the lens tips **down**, so the
     rotation is about +y by `+pitch`), then by the turret yaw, then by the robot pose at capture time. Translate by
     the lens position in the field.
   - Intersect the field ray with the plane `z = ball radius` (the ball's center height): `s = (r_ball - z_lens) /
     r_z`, point = lens + `s·r`. Refuse when `r_z >= 0` (ray at or above level) or `s` is beyond a max range.
   - The 1-D form `angle down = pitch - ty` (with this sign convention) is exact only for a blob on the vertical
     center line (`tx` = 0). For off-center blobs, simply adding pitch to `ty` gives range and side errors that grow
     with `|tx|`, so do not use it there. Add a JUnit case that compares the ray result with the 1-D form at
     `tx` = 0 and checks a known off-center point.
3. **Remember** in `SourceModel` with 3476's forget rule, plus a distance-based confidence from the table above.
4. **Route** with 8393's three path types and the brute-force order cost; hand the result to Pedro as a short chain,
   or to `DriveToPose` for a single ball.
5. **Drive** with a time box from the planner (section 8.3), the stuck exit, and 6328's "turn only if needed" margin
   sized to Queen Bee's corner intake width [TUNE].
6. **Re-look** when the robot is within about 30 in of the first target, because the far estimate is poor.

---

## 7. Recovery from failures

### 7.1 Blocked path: ratio test (1678) vs absolute test (Queen Bee today)

1678: `ratio = |v_measured| / |v_planned|`, collision when `ratio <= 0.45` for 0.15 s, only in the midfield and more
than 1 m from the path's end; recovery backs off at 3 m/s for 0.4 s and drives to the path's end pose
(`source-1678.md` 6.3).

Queen Bee today: commanded over 6 in/s and measured under 2 in/s for 0.3 s (`AUTO-PLANNER.md` 9).

The two catch different cases. The absolute rule catches a dead stop. The ratio rule also catches **partial**
blocks: pushing a partner, sliding along a FLOWER, or a wheel on a ball, where the robot still moves at, say, 20 of a
planned 55 in/s. At Queen Bee's 55 in/s cruise, 0.15 s is about 8 in of travel [calc]. Use both, with a floor so the
ratio is not computed near zero planned speed:

```
blocked = (v_plan >= 8 in/s and v_meas / v_plan <= 0.45 for 0.15 s)    [ratio, est]
       or (v_cmd  >  6 in/s and v_meas <= 2 in/s for 0.3 s)             [absolute, existing]
excluded within 12 in of a leg's start or end, during contact moves, and during the beached escape
```

**FTC note.** Pedro 3 has no time-parameterized trajectory, so "planned speed" is not read off a time sample. Use the
follower's commanded drive vector scaled by the drive's measured free speed, or the leg table's speed at the current
path fraction [VERIFY which Pedro 3 getter exposes the commanded drive vector]. Measured speed comes from Pinpoint
(one I2C read already in the loop).

### 7.2 Stuck on a ball: 6328's beached escape

[BeachedUtil.java][6328-beached], used inside both the trajectory follower and the salesman drive:

```
g_robot  = R^T (0, 0, -1)              (gravity in the robot frame, from the IMU's roll, pitch, yaw)
tilt     = acos(|g_robot.z|)
if tilt < 3 deg: no override
downhill = direction of (-g_robot.x, -g_robot.y)
speed    = lerp(0.4 v_max, 1.0 v_max, (clamp(tilt, 3, 15) - 3) / 12)
command  = speed along downhill, robot-relative, no turning
```

Why it works: a robot riding up on a ball tilts away from it, so "downhill" points off the ball. In the trajectory
follower the override is skipped near the depots (within 2.0 m of either end wall) [inference: ramps or walls there
would trigger it falsely]. ([DriveTrajectory.java][6328-dt])

**FTC mapping.** Pinpoint gives yaw only; roll and pitch come from the Control Hub IMU, one I2C read each time
(`LOCALIZATION.md` reads it every 25th loop today). During AUTO collect and spill legs, read it every 3rd to 5th loop
[est] so a beach is seen within about 0.1 s. Mecanum rollers on a ball may give smaller tilts than swerve, so measure
the tilt over a BIOBUZZ ball on the practice field before picking thresholds [MEASURE]. Gate it off near walls,
the HIVE frame, and during the FLOWER dock. Report it as a `BEACHED` event so the planner can lower that source's
belief (the ball under the robot is probably being pushed around).

### 7.3 The rest of the recovery catalog

| Failure | Team and rule | Queen Bee status |
|---|---|---|
| Piece dropped on the way | 254: no piece and stowed after 1.5 s, redo the step | Covered (missed pickup re-plan) |
| Path empty of pieces | 8393: second scan if under 2 balls; clump fallback; up to 5 regenerations | Add to `COLLECT SEEN` (section 6.4) |
| Robot stopped by contact | 1678: ratio test, back off, re-drive; 8393: per-waypoint stuck exit | Add the ratio test and stuck exit (sections 7.1, 3.4) |
| Robot beached | 6328: downhill escape | Add (section 7.2) |
| Shot never ready | 6328: wait for flywheel at goal and aim within 8 deg, then a fixed launch time box; 1678: 3 s fire timeout | Covered (`refusedFor(1.0 s)` in `ShootTask`) |
| Camera unusable at an event | 8393: no-Limelight OpMode variants | Add an INIT "no camera" switch (section 4.2) |
| Other robots in the sweep area | 6328: dynamic bounds by quadrant occupancy | Add as a `SourceModel` and `RiskModel` input when the webcam sees robots [VERIFY webcam robot detection is feasible] |
| A wait never ends | 2910 counter-example (unbounded waits) | Covered by the house rule; add a JUnit check that every task tree leaf has a timeout |

---

## 8. Timing and last-seconds safety

### 8.1 6328: back out from the end with stored path times

At class load, 6328 reads the total time of each possible final "coast" trajectory into a table. The latest moment to
leave the launch pose is `autoDuration - T_coast(target)`, with `autoDuration` = 21.0 s in their constants (the 2026
FRC AUTO length was not checked here [UNVERIFIED]). The launch step keeps firing until both its 3.0 s time box is up
and that leave time has come. Other time boxes: neutral-zone intake 2.5 s (first) and 3.0 s (later), depot launch
1.5 s, bump crossing 1.5 s. ([AutoBuilder.java L65-L69, L240-L320][6328-ab])

In math: `t_leave = T_auto - T_path - margin`, and every task before it gets `box_i` seconds. This is the same idea as
`ParkGuard`, but with fixed path times. Queen Bee's version is stronger (live path time from the current pose, p90
factor). What 6328 adds is the **time box on every task**, not just a deadline at the end.

### 8.2 FTC 8393: decide between "short park" and "stop"

([AutoPidNew.java L266-L311, L330][8393-auto-park], [AutoParamsPid.java][8393-params] `TimeConstraints`, `Misc`)

- A park line is a line on the field with a unit normal `n`; the signed distance from it is `d = (p - o) . n`.
- **Far side:** after 28.9 s, if `d` is under 20 in (close enough to finish), drive a short park move capped at 0.8 s;
  if the robot is still driving to collect or shoot and is farther, stop where it is.
- **Near side:** after 29.0 s, stop if more than 25 in past the near line or still driving to collect.
- An outer wrapper ends **everything** after 31 s (past the 30 s AUTO, so in practice the SDK's own stop comes first).
- The pose is saved to a static **every loop** (`savePoseContinuously`), so TeleOp gets a pose even if AUTO is cut
  off mid-move.

These numbers are very late compared with Queen Bee's plan (parked by 29.0 s, outputs zero by 29.7 s). In DECODE the
end-of-AUTO move was short [inference], which is why 8393 could wait until 28.9 s. The useful idea is the **two-way
choice** at the deadline: "can I finish the park in the time left? If yes, go; if no, stop where it is legal."

### 8.3 FTC mapping for Queen Bee

1. **Keep `ParkGuard`** as designed. Add 8393's two-way choice as its last resort: if `latestStart` has passed and
   the p90 park time no longer fits, do not start a park that cannot finish; stop in place if the current pose is
   legal for LEAVE (2 in off every wall), otherwise take the nearest legal stop.
2. **Time box every task** from the remaining budget: `box = min(task cap, latestStart - now - T_after)`, where
   `T_after` is the p90 time of the task that must follow (usually the return to a shot spot or the park). A
   `COLLECT SEEN` then shrinks by itself late in AUTO.
3. **Write the hand-off pose every loop** (a few doubles into a static), not only on stop.
4. **Start delay and per-task earliest times** from INIT (section 4.2).
5. **The match clock is an input** (`ARCHITECTURE.md` rule): all of the above read the logged loop time, so replay
   makes the same deadline decision at the same loop.

---

## 9. How top teams test autos

| Team | What they do | Source |
|---|---|---|
| 6328 | Sim mode builds up to four **disruptor** selectors. Each picks a stored path ("friend or foe", "left or right") that a ghost robot drives inside the ball sim, taking balls, so the salesman and dynamic bounds are tested against interference. One JUnit test checks the whole robot builds without an exception. | [RobotContainer.java L566-L622][6328-rc-dis], [SimTrajectory.java][6328-simtraj], [RobotContainerTest.java][6328-test] |
| 1678 | A dashboard switch fakes a collision to exercise the recovery. Two sim tests (run every auto, reach 20 target poses) exist but are commented out. | `source-1678.md` 6.3, 10 |
| 254 | No tests in the repo. Full-robot sim (Maple-Sim), warm-up of every auto while disabled, "near start pose" check, log replay. | `source-254.md` 7.3, 9, 10 |
| 2910 | No tests. AdvantageKit replay. | `source-2910.md` 2 |
| FTC 8393 | No tests found. Paths and blobs drawn on the dashboard field; tuning values as public fields (FTC Dashboard config style) [inference]. | [AutoPidNew.java][8393-auto], [LimelightBallDetection.java][8393-lbd] |

**FTC mapping.** Queen Bee's `TEST-PLAN.md` is already far stronger than any of these. Two additions:

1. **Ghosts that eat balls.** `PartnerBot` and `Defender` (`TEST-PLAN.md` 6.6) should be able to drive a recorded or
   drawn path and **remove balls** they drive over, like 6328's disruptors. Add a "liar partner" that takes the GARDEN
   it said it would leave, and an opponent ghost in TeleOp that takes spills. Feed them from Kinetic path files so the
   drive team can draw a partner's real auto after scouting it.
2. **Fault injection on the real robot.** In practice OpModes only (`FieldLab`, `TEST-PLAN.md` 8), a gamepad chord
   that fakes `BLOCKED`, `BEACHED`, or "Limelight lost" for one second, so the recovery runs on carpet, not only in
   the sim (1678's fake-crash switch). Never present in the competition build.

---

## 10. Overall ranking (my judgment) [ANALYSIS]

Scores 1 to 5. "Robust" means bounded waits and real recovery; "Testable" means what the public repo shows.

| Team | Adaptive | Robust | Testable | FTC fit | Total | Best single idea for Queen Bee |
|---|---|---|---|---|---|---|
| 6328 (2026) | 4 | 4 | 4 | 3 | 15 | Beached escape; ghost robots; question chooser; time boxes |
| FTC 8393 | 3 | 4 | 2 | 5 | 14 | Scan, project, route, drive pickup on a Control Hub; stuck exit per waypoint |
| 254 (2025) | 4 | 3 | 2 | 3 | 12 | Retry, time cut, echo of the plan, path-frame error |
| 1678 (2026) | 2 | 4 | 2 | 4 | 12 | Ratio-based collision test and fake-crash switch |
| 2910 (2026) | 1 | 2 | 1 | 4 | 8 | Pass-through radii (with the corner-cut check) |
| 4414 (2026) | not scored (no code) | | | | | One partner-safe default auto; "pile-up" pickup spots |
| Queen Bee design | 5 | 5 on paper | 5 on paper | 4 | | Must prove itself in the sim (section 16 rule) |

---

## 11. Recommendations for Queen Bee

Ordered by value. "Where" names the design doc section the change belongs in. All numbers are starting values
[TUNE].

| # | Recommendation | Why | Where | FTC hardware note | Effort |
|---|---|---|---|---|---|
| 1 | **Ratio block test** next to the absolute stall rule: `v_meas / v_plan <= 0.45` for 0.15 s when `v_plan >= 8 in/s`, mid-leg only | Catches partial blocks (pushing, sliding) | `AUTO-PLANNER.md` 9 | Pinpoint speed; planned speed from the leg table or Pedro's command [VERIFY getter] | Small |
| 2 | **Beached escape** reflex inside `MoveTask` and collect drives: tilt over 3 deg, drive downhill 0.4 to 1.0 x cap; `BEACHED` event | Balls on the floor are the commonest FTC "stuck" | `AUTO-PLANNER.md` 11; `LOCALIZATION.md` (IMU rate) | Control Hub IMU roll and pitch (I2C), every 3rd to 5th loop on collect legs; measure tilt on a ball first | Small |
| 3 | **Three exits on every motion:** arrived for N ms, time box, stuck (under 6 in/s and 15 deg/s for 0.2 s after 0.5 s); log which | No hung autos; one place to see why a move ended | `AUTO-PLANNER.md` 13.2; JUnit "every leaf has a timeout" | None | Small |
| 4 | **`COLLECT SEEN` pipeline:** webcam look (Limelight turret scan only with no shot pending), floor projection with the capture-time camera pose and pitch, ball memory with the forget rule, 8393 path types and order cost, time-boxed drive, re-look within 30 in | The only proven Control Hub pickup design; far balls are poorly placed | `AUTO-PLANNER.md` 4.3, 6, 10.2 | UVC webcam through VisionPortal costs hub CPU (run only while collecting, `ARCHITECTURE.md`); Limelight pipeline switch time [VERIFY] | Medium |
| 5 | **Time box every task** from the remaining budget: `min(cap, latestStart - now - T_after)` | Late tasks shrink instead of being cut by `ParkGuard` | `AUTO-PLANNER.md` 8.4, 12 | None | Small |
| 6 | **Two-way end choice:** if a park can no longer finish, stop where LEAVE is legal rather than start it | Never be caught moving at 0:30 | `AUTO-PLANNER.md` 12.1 | None | Tiny |
| 7 | **INIT questions per mode, start delay, per-task earliest times, "no camera" switch, echo line** | Partner coordination without code edits; event-day camera fallback | `AUTO-PLANNER.md` 13.4 | Gamepad only under R704 | Small |
| 8 | **Predicted-pose choices with hysteresis** for return spot, shot spot, park spot: choose from `p + 0.8 v` (6328) and switch only when 5% better (254) | No U-turns, no flicker | `AUTO-PLANNER.md` 17.1, `ShotSpotChooser`, `ParkSpotChooser` | None | Tiny |
| 9 | **Geometry-crossing transitions** (start the intake on entering a lane, start the volley inside the cone) instead of times | Right place even when slow or bumped | `AUTO-PLANNER.md` 13.2 | Pose-based tests, not path fractions, so they survive re-plans | Small |
| 10 | **`e_cross` as a fire-gate row** on shoot-on-the-move legs, and logged `e_along`, `e_cross` | Cross-track error predicts misses | `ARCHITECTURE.md` fire gate; Pedro wrapper | None | Small |
| 11 | **Mode 2 gets the live reflexes too** (retry once, closest return, time cut to park, stuck exit) | The fallback should not be dumb | `AUTO-PLANNER.md` 15 | None | Small |
| 12 | **Hand-off pose written every loop** | TeleOp has a pose even after an abrupt stop | `ARCHITECTURE.md` 11.1 `Handoff` | Static fields survive OpMode switches in the same app run [VERIFY] | Tiny |
| 13 | **Ghost robots that eat balls** in the sim, driven from Kinetic path files; a "liar partner" case | Tests pickups and bounds against real interference | `TEST-PLAN.md` 6.6, `AutoFaultSimTest` | Desktop only | Medium |
| 14 | **Practice-only fault injector** chord (fake `BLOCKED`, `BEACHED`, Limelight lost for 1 s) | Recovery tested on carpet | `TEST-PLAN.md` 8 (FieldLab) | Excluded from the competition build | Small |
| 15 | **Pass-through radius routes** for planner-built legs, with joins checked on the cut corner (`r sin(phi)`) | Compact live routes without a path generator | `AUTO-PLANNER.md` 10.2 `JoinCheck` | Pedro chain or `DriveToPose` sequence | Small |

Not recommended: Sleipnir-style optimization on the Control Hub (6328 refuses to run it even on a roboRIO); grid AD*
(already rejected in `notes-practice-autos.md` 2.2); trajectory followers that end on time only.

---

## 12. Generic features Kinetic could offer (any team)

Worded for `kinetic-requests.md`; round example numbers, no team names.

| # | Feature | Use case | Relation to existing requests |
|---|---|---|---|
| K1 | **Question-style auto picker:** a routine declares up to 6 questions with fixed answers; only that routine's questions show; first answer is the default; answers freeze at START; a one-line echo string; works on the gamepad in INIT | A team with 3 routines and 4 start spots picks "start 2, sweep wide, delay 1.5 s" without code edits | Extends G13 |
| K2 | **Ghost robots** in the sim and on the field view: replay a path file or a recorded pose log as another robot with a footprint, marked friend or foe, that blocks space and removes game pieces it drives over | Testing an auto against a partner that takes the same pieces | Extends G1 and G15 |
| K3 | **Blocked and stuck detector helper:** inputs planned speed, measured speed, turn rate; ratio test, absolute test, debounce, start and end exclusion; emits a named event drawn as a marker on the field view | One tested detector instead of every team writing its own | Pairs with the 1678 note's "collision events on the field view" |
| K4 | **Tilt-escape helper:** from roll, pitch, yaw returns a downhill robot-relative velocity and a tilt angle, with thresholds | A robot stuck on a game piece frees itself | New |
| K5 | **AUTO timeline widget:** remaining time, each task's planned and actual window, time boxes, and the latest park start with its slack | "Why did it park early?" at a glance | Pairs with the 1678 note's state timeline and AUTO-PLANNER `Auto/Park/SlackS` |
| K6 | **Floor-projection helper for detected objects** with a camera pose given per frame (moving camera), the pitch term, and a distance-based confidence; plus an object memory that forgets objects that should be visible but are not | Ball pickup with a turret or arm camera | Uses G5 |
| K7 | **Auto string grammar:** a team declares letters and their meaning; the picker validates a typed string in INIT and refuses untuned combinations with a reason | Quick per-match plan edits by the drive team | New |
| K8 | **"Every wait is bounded" lint** for command trees: a test hook that walks a tree and fails if any wait has no timeout or condition race | Prevents hung autos | Pairs with F5 |

---

## 13. Open items

1. [VERIFY] Pedro 3: which getter gives the commanded drive vector or target speed for the ratio test, and the
   parametric callback API.
2. [VERIFY] Limelight 3A pipeline switch time and whether a color pipeline can run while tags are needed.
3. [MEASURE] Tilt angles when a mecanum wheel or the frame rides on a BIOBUZZ ball, and IMU read cost per call.
4. [VERIFY] Whether the front webcam can detect robots (for 6328-style dynamic bounds) at useful range.
5. [UNVERIFIED] 6328's `autoDuration` of 21.0 s against the 2026 FRC AUTO length; whether 8393's camera is mounted
   level; 4414's auto internals (no code).
6. [VERIFY] Static fields survive the AUTO to TeleOp switch in the FTC app (common practice; check with the current
   SDK).

---

## 14. Sources

All read 2026-12-11. Raw-file reads of `main` (6328) and `states` (8393) on that date, linked as permalinks at the
branch heads of that date (6328 `5f53c92`, 8393 `936411d`); permalinks for 2910 at commit
`921c85b`; 254 at commit `ae1aa58`; 1678 at commit `0f403dd`.

**6328 Mechanical Advantage, 2026 (MIT)** https://github.com/Mechanical-Advantage/RobotCode2026Public

[6328-sel]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/AutoSelector.java
[6328-ac]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoCommands.java
[6328-ac-cross]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoCommands.java#L1119-L1180
[6328-ac-bounds]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoCommands.java#L619-L680
[6328-ac-return]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoCommands.java#L684-L765
[6328-ab]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoBuilder.java
[6328-dt]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveTrajectory.java
[6328-sales]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/salesman/SalesmanCommands.java
[6328-beached]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/BeachedUtil.java
[6328-rc]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotContainer.java#L136-L141
[6328-rc-dis]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotContainer.java#L566-L622
[6328-simtraj]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/SimTrajectory.java
[6328-test]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/test/java/org/littletonrobotics/frc2026/RobotContainerTest.java

- AutoSelector: [6328-sel]; auto commands: [6328-ac]; auto builder: [6328-ab]; follower: [6328-dt]; salesman drive:
  [6328-sales]; beached escape: [6328-beached]; disruptors: [6328-rc-dis], [6328-simtraj]; test: [6328-test].

**FTC 8393 BrainSTEM, DECODE, branch `states` (SDK template license only)** https://github.com/BrainStem-FIRST/8393-2026-Decode-v1

[8393-auto]: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmode/autosBase/AutoPidNew.java
[8393-auto-park]: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmode/autosBase/AutoPidNew.java#L266-L330
[8393-params]: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmode/autosBase/AutoParamsPid.java
[8393-comp]: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/tree/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmode/autosComp
[8393-robot]: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BrainSTEMRobot.java
[8393-robot-scan]: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BrainSTEMRobot.java#L125-L155
[8393-robot-drive]: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/BrainSTEMRobot.java#L210-L288
[8393-ll]: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/limelight/Limelight.java#L158-L167
[8393-lbd]: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/limelight/ballDetection/LimelightBallDetection.java
[8393-pdp]: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/limelight/ballDetection/pathGeneration/PathDriveParams.java
[8393-pgp]: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/limelight/ballDetection/pathGeneration/PathGenerationParams.java
[8393-pf]: https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/limelight/ballDetection/pathGeneration/PathFinder.java

- Auto base and smart park: [8393-auto], [8393-auto-park]; constants: [8393-params]; variants: [8393-comp]; scan and
  collect drive: [8393-robot-scan], [8393-robot-drive]; floor projection: [8393-ll]; detection settings: [8393-lbd];
  stuck and path settings: [8393-pdp], [8393-pgp]; order search: [8393-pf].

**254 The Cheesy Poofs, 2025 (MIT)** https://github.com/Team254/FRC-2025-Public

[254-pfauto]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/auto/PathfindingAuto.java
[254-ppctrl]: https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/pathplanner/controllers/PPHolonomicDriveController.java

- Interpreter auto: [254-pfauto]; path-frame follower: [254-ppctrl]; the rest through `source-254.md`.

**1678 Citrus Circuits, 2026 (no project license)** https://github.com/frc1678/C2026-Public

[1678-amb]: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoModeBase.java
[1678-ams]: https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoModeSelector.java

- Collision detection, bump crossing, mirroring: [1678-amb]; chooser: [1678-ams]; a routine:
  https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/midline/LeftSweep.java

**2910 Jack in the Bot, 2026 (MIT)** https://github.com/FRCTeam2910/2026CompetitionRobot-Public

[2910-af]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85b/src/main/java/org/frc2910/robot/autos/AutoFactory.java
[2910-af-dtp]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85b/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L334-L399

- Auto chains, `scoreStationary` (4.0 s race), drive-to-point waits: [2910-af], [2910-af-dtp]; depot auto with the
  15 s floor at L301-L331 of the same file.

**4414 HighTide, 2026 (no public code)** https://2026.team4414.com/ ;
https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602 (posts 116, 124, 127), via
`source-4414-site.md` 5.

**3476 Code Orange (BSD-3-Clause)** FuelTracker, via `source-peers.md` 3.3e:
https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/vision/FuelTracker.java
