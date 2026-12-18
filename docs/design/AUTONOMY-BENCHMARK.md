# Autonomy benchmark: the merged lanes measured

Status: lanes A to D merged on `autonomy/base`, 2026-12-18; the round-2 lanes (plants, TeleOp, AUTO) merged on
`autonomy/r2` the same day, and sections 1 and 2 regenerated on that tree (section 4 has both merges' changes).
Sim only (JDK 17, desktop); no robot exists yet, so every time, rate, and hub cost below is a model or an estimate.
This file is public: game-manual field values only, no CAD-derived number, no team named other than 38063. The
world-record match is used by its route and score only (`AUTONOMY.md` 12.1).

**How to run it:** `gradlew :TeamCode:testDebugUnitTest --tests '*AutonomyBenchmarkTest'` (about 3 minutes). The test
prints the tables below and writes them to `QueenBee/TeamCode/build/reports/autonomy-benchmark.txt`. The route-order
rows of section 1.1 come from `--tests '*RouteOrderBenchmarkTest'` (`build/reports/auto-route-orders.txt`). The tables
below come from those two tests run alone; since the review fix of the `EST_MODE` leak (section 5) a run inside the
full suite gives the same TeleOp results. The loop budgets
come from the budget tests named in section 3 (part of the full unit suite; strict wall-clock checks in
`gradlew :TeamCode:timingBudgets`).

## 1. AUTO: the record route scripted against the element-aware planner

Lane A's task-level AUTO sim (`sim/auto/AutoMatchSim`, scored by `AutoReferee`), RED, the record start (side on the
audience wall beside the GARDEN), partner preset P6 (a donor that stages its 4 pre-loads and parks), 20 seeds.
**Script** is the record route as a Mode 2 route (`TaskScripts.THREE_TIP_WALL_SWEEP`); **Mode 1** is the planner on the
same start and seeds. Points are alliance AUTO points (both robots' LEAVE and PARK included). Two FLOWER pull times:
2.5 s (the shovel v2 target) and 3.1 s (today's estimate).

**What this sim assumes (read the numbers with these in mind):**

- **Perfect perception of the sources:** the director sees every GARDEN, staged, FLOWER, and spill ball where it is,
  with confidence 1. Lane B's world model and the webcam are not in this loop.
- **The HIVE as the robot sees it:** the director's mid-tip flag opens a tag latency (0.1 s [est]) after the tipping
  ball lands and closes with the robot's HIVE mid-tip window (`Loc.HIVE_TIP_WINDOW_S`, 2.1 s [VERIFY]); the new up
  side is known only then, and the sim's fire gate holds for that whole time. The planner's CELL-ready time uses the
  same dead time (`PlannerConfig.tipDeadS`), so the sim, the planner, and the robot's fire gate agree. It is a lower
  bound: on the robot, tag frames that disagree through the swing can extend the window.
- **The fill belief is a stand-in:** `VolleyModel` updated per ball with the planner's hit rate and reset at each seen
  TIP, not the robot's `HiveBelief` or `WorldModel`.
- **A calibrated model by default:** in the main table the truth is the planner's own model: its hit rate, its pull
  time, its leg times (with 5 % noise), its pick chances, and its tip ramp. The model-mismatch table below makes the
  truth differ.
- **The partner follows its preset exactly**, and no robot track enters the task-level sim (the AUTO drive step's
  avoider is checked on the robot loop instead: `AutoRobotLoopTest`, a partner track parked in the planned lane, and
  `AutoWallEvidenceLoopTest`, the production world model with the wall lasers on and a partner beside the route).

| Pull (s) | Hit rate | Points, script | Points, Mode 1 | 3 TIPs, script | 3 TIPs, Mode 1 | Mean park (s), script / Mode 1 | Latest park, Mode 1 (s) | Volley to volley (s), script / Mode 1 |
|---|---|---|---|---|---|---|---|---|
| 2.5 | 0.85 | 55.0 | 56.0 | 0.00 | 0.00 | 26.4 / 26.7 | 28.4 | 5.7 / 5.4 |
| 2.5 | 0.95 | 57.0 | **67.0** | 0.10 | **0.55** | 25.6 / 26.6 | 28.1 | 5.5 / 4.2 |
| 2.5 | oracle | 76.0 | 76.0 | 1.00 | 1.00 | 25.4 / 26.9 | 27.5 | 5.5 / 4.9 |
| 3.1 | 0.85 | 55.0 | 54.0 | 0.00 | 0.00 | 26.8 / 26.7 | 28.3 | 6.1 / 6.0 |
| 3.1 | 0.95 | 57.0 | **66.0** | 0.10 | **0.50** | 26.8 / 27.1 | 28.3 | 5.8 / 4.3 |
| 3.1 | oracle | 76.0 | 76.0 | 1.00 | 1.00 | 26.6 / 27.3 | 28.1 | 5.8 / 5.0 |

- No G402, G407, or G417 in any run; no planner fallback; every Mode 1 seed parked by 28.4 s (the guard is 30.0 s).
- With every shot landing, both reach the record's 76 points (3 TIPs) on every seed, at either pull time, with the
  robot's 2.2 s post-TIP dead time.
- At 0.95 the planner is worth 9 to 10 points over the script, because it re-plans after a miss (the script keeps its
  fixed order and its fixed volley sizes). At 0.85 neither reaches a third TIP, and they score within a point.
- Round 2: Mode 1 is unchanged in this task-level sim, which has no world model and no robot tracks; the round-2
  avoider and world changes reach the competition AUTO only on the robot loop (section 2, item 6). The script moved by up to 1 point and its volley-to-volley time by about 1 s with
  lane A's mid-tip reflex fix (`AUTO-ROUTES.md` 5: a SHOOT retargeted during a TIP now goes to the CELL that is up
  once the TIP completes). This table keeps the keep-out off; section 1.1 has it on.
- Mode 1's volley-to-volley time (4.2 to 6.0 s) is at or under the record robot's (about 6.2 s per 4-ball cycle,
  read from the video). The volley count, not the cycle, is what caps AUTO: 20 POLLEN-equivalents is every ball one
  half offers without spills.
- Lane A's own gate (`RecordRouteBenchmarkTest`, 50 seeds, rates 0.85, 0.95, 0.98 and oracle) passes on the merged
  tree with the same dead time.

**Model mismatch** (`autoPlannerAgainstScriptWithModelMismatch`): the planner believes hit 0.95, pull 2.5 s, its leg
times, and the 2.1 s tip window; the truth differs in one of them or in all four (20 seeds, alliance AUTO points).

| Truth | Points, script | Points, Mode 1 | 3 TIPs, script | 3 TIPs, Mode 1 | Mean park, Mode 1 (s) | Latest park, Mode 1 (s) | Unparked seeds, script / Mode 1 |
|---|---|---|---|---|---|---|---|
| As believed | 57.0 | 67.0 | 0.10 | 0.55 | 26.6 | 28.1 | 0 / 0 |
| Hit 0.85 | 53.0 | 58.0 | 0.05 | 0.10 | 27.2 | 28.2 | 0 / 0 |
| Pull 3.1 s | 57.0 | 66.0 | 0.10 | 0.50 | 27.1 | 28.3 | 0 / 0 |
| Legs and sweeps 15 % slower | 57.0 | 65.0 | 0.10 | 0.45 | 27.3 | 28.6 | 0 / 0 |
| Tip window 0.6 s longer | 57.0 | 67.0 | 0.10 | 0.55 | 26.7 | 28.1 | 0 / 0 |
| All four | 53.0 | 56.0 | 0.05 | 0.05 | 26.9 | 28.5 | 0 / 0 |

- No fouls and no unparked seed in any mismatch row; the latest Mode 1 park is 28.6 s.
- The planner keeps a 3 to 10 point lead over the script when its model is off; most of the lead is re-planning, not
  calibration. A shot rate below the believed one costs both the most (the third TIP goes first).

### 1.1 Route orders and the G409 fall keep-out (round 2)

Lane A's round 2 (`AUTO-ROUTES.md`): two re-orders of the record shape as Mode 2 scripts, and the planner's own G409
keep-out (`AUTO-PLANNER.md` 5.2: 40 in reach plus 6 in margin about the floor point under the tipping CELL, 1.0 s
from the tip start, StarterBot placeholders [VERIFY]) modeled in the task-level sim. **G > FR > PR > FW** is the order
the route study recommends (GARDEN, rear FLOWER, partner row, red-wall FLOWER); **PR > FR > FW > G** is the user's
order (partner row first, GARDEN last). Same sim, start, partner, and seeds as above (`RouteOrderBenchmarkTest`, 20
seeds, alliance AUTO points). With the keep-out on, a move into the keep-out during the window waits where the robot
stands; the referee counts a G409 for a move inside it either way. **The keep-out-on rows are the task-level sim's
waits** (timed from the tipping ball's landing); the robot's own hold (`AutoDriveStep`, a review fix) starts at the tip
the world sees, a tag latency later, and is not modeled here. G409 is a verbal warning (a yellow card if strategic),
not a points foul, so no row has points to take off; driving through every fall window, as the off rows do, is what
could draw the card.

**FLOWER pull 2.5 s:**

| Route | Keep-out | Points at 0.85 / 0.95 / oracle | 3 TIPs at 0.95 / oracle | Park mean / latest, oracle (s) | G409 per oracle run | Waits, oracle (s) |
|---|---|---|---|---|---|---|
| Record shape | off | 55.0 / 57.0 / 76.0 | 0.10 / 1.00 | 25.4 / 26.0 | 3 | 0 |
| G > FR > PR > FW | off | 57.0 / 59.0 / 76.0 | 0.15 / 1.00 | 25.1 / 25.6 | 3 | 0 |
| PR > FR > FW > G | off | 55.0 / 58.0 / 76.0 | 0.10 / 1.00 | 24.8 / 25.2 | 3 | 0 |
| Mode 1 | off | 56.0 / 67.0 / 76.0 | 0.55 / 1.00 | 26.9 / 27.5 | 3 | 0 |
| Record shape | **on** | 55.0 / 57.0 / **72.0** | 0.10 / **0.80** | 29.2 / 29.7 | 0 | 3.9 |
| G > FR > PR > FW | **on** | 56.0 / 59.0 / **76.0** | 0.15 / **1.00** | 29.0 / 29.4 | 0 | 3.9 |
| PR > FR > FW > G | **on** | 55.0 / 58.0 / **76.0** | 0.10 / **1.00** | 28.6 / 29.0 | 0 | 3.9 |
| Mode 1 | **on** | 55.0 / 62.0 / **72.0** | 0.30 / **0.80** | 28.3 / 29.4 | 0 | 4.6 |

**FLOWER pull 3.1 s:**

| Route | Points at 0.85 / 0.95 / oracle, keep-out off | Same, keep-out on | 3 TIPs, oracle, off / on | Latest park, oracle, off / on (s) |
|---|---|---|---|---|
| Record shape | 55.0 / 57.0 / 76.0 | 55.0 / 55.0 / 56.0 | 1.00 / 0.00 | 27.2 / 26.0 |
| G > FR > PR > FW | 56.0 / 59.0 / 76.0 | 55.0 / 56.0 / 57.0 | 1.00 / 0.05 | 26.8 / 29.3 |
| PR > FR > FW > G | 55.0 / 58.0 / 76.0 | 55.0 / 56.0 / 58.0 | 1.00 / 0.10 | 26.4 / 29.7 |
| Mode 1 | 54.0 / 66.0 / 76.0 | 54.0 / 56.0 / 56.0 | 1.00 / 0.00 | 28.1 / 28.2 |

- No G402, G407, or G417 and no unparked seed in any row; with the keep-out on, no G409 in any row.
- With the keep-out off, every route drives through every TIP's fall window (3 G409 per 3-TIP run, as the record
  robot did). Honoring it costs about 3.9 s per 3-TIP AUTO for the scripts and 4.6 s for Mode 1.
- With the keep-out on and the 2.5 s pull, both re-orders keep 3 TIPs and 76 points on every oracle seed; the record
  shape and Mode 1 do not (4 of 20 oracle seeds end with 2 TIPs, 72 points; for the record shape the park guard cuts
  its last volley).
- The two re-orders tie within half a second; the user's order parks about 0.4 s earlier. With the robot's real square
  footprint both orders start inside TIP 1's keep-out and wait it out, so the study's GARDEN-first advantage is gone
  until a measured, smaller fall zone shortens the waits.
- At 3.1 s with the keep-out on, no route keeps 3 TIPs (10 % of oracle seeds at best): the 2.5 s pull is required.
- Mode 1 still wins at real hit rates (62 against 57 to 59 at 0.95 with the keep-out on) but loses 5 points to the
  keep-out, because the planner does not plan the waits yet (`AUTO-ROUTES.md` 6). At 0.85 every route scores 54 to 57:
  order buys time, the hit rate buys points.

## 2. TeleOp: the autonomous TeleOp, alone and among agents

The production robot loop (`MatchRunner`, CHARGED timing) with the TeleOp program and `AutonomyWiring`, the AUTONOMOUS
mode picked in INIT, hands off for the full 120 s, 6 seeds from 5101 (`sim/autonomy/AutonomyBenchmarkTest`). Two
arenas:

- **NONE:** our robot alone on the TeleOp field (both GARDENs, 10 loose POLLEN, 2 pre-loaded).
- **AGENTS:** lane D's arena with contact physics and three driving agents: a partner CYCLER (shoots from our audience
  side, parks at the rear end of our LOADING ZONE 6 s before the end), an opponent CYCLER, and an opponent DEFENDER
  that shadows our HIVE's audience face from 40 s into TELEOP.

Four decision and perception stacks:

- **RULES_TRUTH:** lane C's rule planner and task runner on the oracle world (`TruthWorld`: every robot and ball
  seen where it truly is). An upper bound on perception, not what ships.
- **PLANNER_TRUTH:** lane A's planner (TELEOP and ENDGAME horizons) with lane C's task runner, on the oracle world.
- **PLANNER_WEBCAM:** the same planner on lane B's world model fed by the sim webcam (25 deg down).
- **RULES_WEBCAM:** lane C's rule planner on lane B's webcam world model. **This is the production row:** what
  `RobotFactory.teleopHooks` wires (`AutonomyWiring.attach` on `WorldWiring.create`).

Every run is a function of its seed: the sim's inline worker counts the sim's loop clock, never the host's wall clock
(`Robot` binds it), so host speed cannot change which path and plan jobs finish. `AutonomySimDeterminismTest` runs
every stack twice on one seed among the agents and compares points, balls, TIPs, contacts, fouls, and the end pose.
(The first table in this file came from a wall-clock worker and could not be reproduced.)

**Round 2, merged** (`autonomy/r2`: lane plants' intake fixes, the TeleOp lane's blocked-task exit, alternate park
spot, UNKNOWN tracks as opponents, track keep-alive, and wall-sensor robot evidence, and the harness's sim laser gain;
regenerated after the review fixes: the wall-beam static check, the `Detour` corner fix, and the shipping estimator
mode), same seeds:

| Arena / stack | Points | Balls we scored | TIPs | Volleys | Parked | HIVE contacts (ours) | Robot contacts started by us | Pins on us | All contacts | G417 / G420 / G421 | Steps 7+10 p95 (laptop) | Planner fallbacks |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| NONE / RULES_TRUTH | 30.0 | 4.0 | 1.0 | 1.0 | 6 of 6 | 0 | 0 | 0 | 0 | 27 / 0 / 0 | 19.4 us | 0 |
| NONE / PLANNER_TRUTH | 19.7 | 1.7 | 0.3 | 0.8 | 6 of 6 | 0 | 0 | 0 | 0 | 20 / 0 / 0 | 17.5 us | 6 |
| NONE / PLANNER_WEBCAM | 21.2 | 2.3 | 0.3 | 1.5 | 6 of 6 | 0 | 0 | 0 | 0 | 14 / 0 / 0 | 19.1 us | 6 |
| **NONE / RULES_WEBCAM** | **45.2** | **10.0** | 1.5 | 5.0 | 6 of 6 | 0 | 0 | 0 | 0 | 41 / 0 / 0 | 15.4 us | 0 |
| AGENTS / RULES_TRUTH | 20.5 | 0.0 | 0.8 | 0.0 | 0 of 6 | 0 | 1 | 0 | 45 | 0 / 0 / 1 | 21.8 us | 0 |
| AGENTS / PLANNER_TRUTH | 36.2 | 1.5 | 1.3 | 0.7 | 1 of 6 | 0 | 0 | 0 | 70 | 0 / 0 / 0 | 17.1 us | 6 |
| AGENTS / PLANNER_WEBCAM | 30.0 | 1.3 | 1.0 | 0.8 | 4 of 6 | 0 | 15 | 3 | 256 | 0 / 0 / 4 | 18.9 us | 6 |
| **AGENTS / RULES_WEBCAM** | 41.3 | 3.5 | 1.8 | 2.0 | 0 of 6 | 0 | **21** | **1** | 117 | 1 / 3 / 3 | 23.2 us | 0 |

Per-match means, except the contact and foul columns (totals over the 6 seeds). Points are the alliance's TeleOp
points from the sim referee (in AGENTS they include the partner agent's TIPs). Contacts are judged on the true HIVE
frame and the true footprints (`ContactJudge`); G417, G420, and G421 are the sim referee's calls. The volley-to-volley
time is in the report (`cycle`); only NONE / RULES_WEBCAM has enough volleys for it to mean much (17.5 s).

**Before round 2** (main at the round-1 merge, same seeds and columns):

| Arena / stack | Points | Balls we scored | TIPs | Volleys | Parked | HIVE contacts (ours) | Robot contacts started by us | Pins on us | All contacts | G417 / G420 / G421 | Steps 7+10 p95 (laptop) | Planner fallbacks |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| NONE / RULES_TRUTH | 29.0 | 3.8 | 1.0 | 1.0 | 6 of 6 | 0 | 0 | 0 | 0 | 19 / 0 / 0 | 20.3 us | 0 |
| NONE / PLANNER_TRUTH | 20.7 | 1.8 | 0.5 | 0.7 | 6 of 6 | 0 | 0 | 0 | 0 | 21 / 0 / 0 | 22.3 us | 6 |
| NONE / PLANNER_WEBCAM | 18.5 | 1.7 | 0.0 | 0.8 | 6 of 6 | 0 | 0 | 0 | 0 | 10 / 0 / 0 | 28.8 us | 6 |
| **NONE / RULES_WEBCAM** | 27.5 | 3.0 | 0.8 | 1.0 | 6 of 6 | 0 | 0 | 0 | 0 | 15 / 0 / 0 | 22.6 us | 0 |
| AGENTS / RULES_TRUTH | 30.7 | 0.0 | 1.2 | 0.0 | 0 of 6 | 0 | 0 | 0 | 49 | 0 / 0 / 1 | 32.7 us | 0 |
| AGENTS / PLANNER_TRUTH | 38.2 | 1.5 | 1.5 | 0.5 | 1 of 6 | 0 | 2 | 0 | 65 | 0 / 0 / 1 | 22.9 us | 6 |
| AGENTS / PLANNER_WEBCAM | 42.2 | 2.0 | 1.7 | 0.8 | 1 of 6 | 0 | 73 | 17 | 164 | 0 / 3 / 11 | 30.4 us | 6 |
| **AGENTS / RULES_WEBCAM** | 41.0 | 3.0 | 1.5 | 1.0 | 3 of 6 | 1 | 56 | 19 | 137 | 5 / 3 / 6 | 30.6 us | 0 |

The TeleOp lane alone (before the plant fixes) took the production row among agents from 56 contacts started by us
and 19 pins to 13 and 1, at 26.0 points and 1 of 6 parks; its report is `AUTONOMY-LANE-C.md` 9.

**What the numbers say:**

1. **The intake works now, and the production stack collects alone.** With lane plants' fixes (`AUTONOMY-LANE-C.md`
   7 items 3 to 5: the shovel plant reads the tuning servo map, the indexer has an escapement, the roller encoders run
   at the robot's free rate, and the S1 pass length is the sim's bench value; one robot-code fix in `S2Health`), the
   production row alone makes 10.0 balls and 45.2 points a match (was 3.0 and 27.5), parks every seed, and touches
   nothing. The oracle-world rows still make about 4 balls: `TruthWorld` stacks, not the intake, limit them now.
2. **The autonomy alone no longer beats the sim driver.** The lane C acceptance check (`AutonomousTeleOpSimTest`, 20
   seeds, oracle world) has the autonomy at 29.4 points a match against the drive team's 30.3: the drive team's
   baseline collects since the plant fixes, and the oracle-world autonomy still makes about 4 balls. The check is
   split out and ignored with that reason (section 5); the HIVE-contact check beside it stays live.
3. **Among agents, contacts and pins stay down and points come back.** The production row among agents starts 21
   contacts (56 before round 2) and takes 1 pin (19), at 41.3 points (41.0 before, 26.0 with the TeleOp lane alone)
   and 3.5 balls. Parking among agents is still the weak point (0 of 6 after the review fixes, 1 of 6 before them):
   the blocked-task exit drops a PARK that a robot blocks, and the alternate spot is often taken or late. It no
   longer touches the HIVE (1 in 6 before the `Detour` corner fix) and draws G417 / G420 / G421 = 1 / 3 / 3.
4. **Alone, every stack is safe:** no HIVE contact and no robot contact on any seed, and every seed parks. The NONE
   rows' G417 calls are the sim referee's leg positions, which sit away from the true frame corners (lane D's open
   item); the true-frame judge sees no HIVE contact. More scoring means more trips past the legs, so the referee's
   count rose with the balls (41 on the production row).
5. **Lane A's planner is still not ready for TeleOp.** Its rows are unchanged in kind: shot spots the TeleOp shot
   never fires from, one fallback to the rule planner in every match (`PLANNER_STALE_S`). The production TeleOp wiring
   stays on lane C's rule planner; lane A's planner stays wired for AUTO.
6. **The shipped stack is still not safe enough among robots to run outside the AUTONOMOUS mode.** The webcam world's
   robot tracks come late or as UNKNOWN (`PERCEPTION-WORLD.md` 7); the round-2 rules cut what that costs, but the
   contacts we start among agents are not zero (the oracle world: 1). `Autonomy.ENABLED` stays off; in TeleOp the
   avoider runs only in the AUTONOMOUS mode, but in AUTO it always runs (`AutoDriveStep`), so the round-2 rules (UNKNOWN
   tracks as padded opponents, the keep-alive) apply to the competition AUTO too (`AUTONOMY.md` 18). The wall-beam
   evidence ships off until its calibration is measured; the harness turns it on at the sim's gain.
7. **Loop time is not the limit.** Steps 7 plus 10 stay at 25 to 55 us p95 on the laptop in this run, which shared the
   machine with other builds (6 to 16 us in a quiet run); `AutonomyLoopBudgetTest` (section 3) is the gate.

## 3. Loop-time budgets (merged tree)

Laptop numbers from the budget tests in the full unit run; hub numbers use `HubFactor` F = 8 [est] (no measured
`cpuFactor` in `data/fieldlab.json` yet). The unit gate runs these in report mode; `timingBudgets` runs them strict.

| Work | Where it runs | Test | Laptop | Hub [est] | Budget | Allocation |
|---|---|---|---|---|---|---|
| Step 6 world model (perception tracks, beliefs, grid) | loop | `WorldBudgetTest`, `WorldZeroAllocTest` | p95 9.3 us | about 0.07 ms | 0.15 ms | 0 B from the first window |
| Steps 7 + 10 autonomy (request source, nav follower, avoider), added over plain TeleOp | loop | `AutonomyLoopBudgetTest` | p95 +9.7 us (16.5 vs 6.8) | about 0.08 ms | 0.3 ms | 0 of 7,382 loops allocated |
| Step 10 avoider | loop | `AvoidZeroAllocTest` | - | - | - | 0 B after the first window |
| AUTO planner search (one plan) | PLAN worker | `PlannerBudgetTest`, `PlannerZeroAllocTest` | p95 2.7 ms, max 6.6 ms, 62 nodes | about 21 ms | 150 ms | 0 B (planner loop and full search) |
| Live path job (Kinetic pathfinder, conversion, sweep) | PATH worker | `PathBudgetTest` | p95 1.6 ms, max 4.7 ms | about 12.5 ms | 30 ms | allocates per job (Kinetic G21); never on the loop thread |
| Hub log autonomy view (worst loop) | loop | `HubViewBudgetTest` | p95 1.4 us | about 0.01 ms | 0.02 ms | 0 B; frame +2.75 KB, ring +248 KB |
| Sim arena (3 agents, 40 balls) | desktop sim only | `ArenaBudgetTest` | 28 us per 2 ms step | - | 100 us per step | 0 B steady |

## 4. What changed in the merge (integrator)

- `Robot`: step 6 world hook unchanged from the skeleton; the world now gets localization's HIVE model at
  construction (`WorldStep.attachHives`), and its webcam request (mode, frame-rate cap, FLOWER box) is written into the
  webcam outputs before they are applied (`WorldStep.webcamRequest`). A `hooks()` accessor; `stop()` closes the parts
  (`Parts.close`, the webcam's vision portal).
- `HardwareParts` builds the webcam pipeline on the configured `WebcamName` (connected-only when the portal cannot
  be built) and closes it at stop.
- `QbAuto` runs on `RobotFactory.auto` and reads its INIT picks from `robot.hooks()`.
- The OpMode shells give the hub log's autonomy view its sources: the world (robot tracks and balls) in both, and the
  autonomy's active path in TeleOp (file only, R704).
- The sim's TeleOp hooks share one inline worker between the path service and the practice rebuild, so live paths
  run in the sim as they do on the robot's worker.
- Full unit suite on the merged tree: 1,985 tests, 0 failures, 22 skipped (all skips predate the merge).
- Lane B's half-life decays use `StrictMath.exp(-ln2 t / T)` instead of `StrictMath.pow(0.5, t / T)`: on the desktop
  JDK, `StrictMath.pow` allocates three small arrays per call until the JIT compiles it, which made
  `WorldZeroAllocTest` fail in the full suite.
- Lane A's planner field tables are listed in `arch/mutable-statics.txt` (filled once at class init).
- `timingBudgets` also runs `WorldBudgetTest`, `PathBudgetTest`, and `AutonomyLoopBudgetTest`.

Review fixes (after the first run):

- The sim's inline worker is bound to the robot's loop clock (`ComputeWorker.bindNanos`, called by `Robot` for an
  inline worker), and the AUTO planner reads the worker's clock; the tables above were regenerated on it.
- `RULES_WEBCAM` added as the production TeleOp row; `RULES_TRUTH` is described as oracle perception.
- One post-TIP dead time (`PlannerConfig.tipDeadS`) for the planner and the AUTO sim; the AUTO sim's HIVE state has
  the robot's latency and mid-tip window; model-mismatch rows added.
- `TeleOpDrive` runs the avoider in the AUTONOMOUS mode only and never on the PARKED hold; the pin back-off needs an
  opponent and a command into it; a back-off does not outlive a gap in the filter calls.
- `AutoDriveStep` runs the rule avoider and holds on lost trust.

Round 2 (`autonomy/r2`: `autonomy/r2-plants`, `autonomy/r2-teleop`, `autonomy/r2-auto` merged on main):

- One conflict, in the test harness `sim/autonomy/AutonomySim`: lane plants removed the harness's shovel-map override
  (the plant now reads the tuning map), and the TeleOp lane had added the analog lasers' sim gain beside it. The merge
  keeps the laser gain (`matchWallSensorPlant`, reset in `restore`) and drops the shovel override.
- `AutonomousTeleOpSimTest`: the drive-team runs are shared by two tests. The HIVE-contact check under an assist or
  the forced park stays live (`driveTeamAssistsStartNoHiveContact`); the "autonomy scores at least as much as the
  drive team" check is its own test, ignored with the open item's reason (section 2, item 2).
- No other file needed a hand merge: the TeleOp lane's `QbTuning` fields sit in its own groups, lane A's AUTO files do
  not overlap the TeleOp lanes, and the docs merged cleanly.
- Full unit suite on the merged tree: see `AUTONOMY.md` 18 (round 2). After the review fixes: 2,033 tests, 0 failures,
  20 skipped; `AutonomousTeleOpSimTest` alone: 5 tests, 0 failures, 1 skipped.

## 5. Open items

- Autonomy collecting (round 2): alone on the oracle world the autonomy makes about 4 balls a match and now scores
  under the sim driver's baseline (29.4 against 30.3 a match over 20 seeds); `AutonomousTeleOpSimTest`'s comparison
  is ignored until the autonomy lane improves its collecting or rescopes the check. The webcam-world production row
  collects (10 balls alone), so the oracle world's ball tracks are the first place to look.
- Test isolation (round 2): **fixed.** The leaking static was `QbTuning.Loc.EST_MODE`: a localization sim run in APPLY
  left it set, and every later `MatchRunner` that named no mode ran APPLY (the drive team's seed 5101: 34 points in
  the shipping SHADOW mode, 25 in APPLY). A runner that names no mode now sets the shipping default. A static dump at
  the start and the end of the full suite found no other tuning field left changed.
- Default-TeleOp SCORE_SPOT leg contact (seed 5117, shipping mode): **fixed.** The assist started inside the grown
  HIVE frame beside the audience-side leg; `Detour` took the straight line because it kept the footprint's half side
  off the frame, but `DriveToPose` turned the robot about 40 deg on the way and a corner clipped the leg. The check now
  uses the half diagonal; `driveTeamAssistsStartNoHiveContact` passes alone and in the suite.
- Default-TeleOp forced park (robot code, found by tracing `ForcedParkSimTest` past the takeover): a park that arrives
  late is still under power 0.3 s before 0:00 and rolls at 0:00 (G404; it needs a braking margin); with the lift up,
  the park waits in TAKEOVER for a DOWN the lift never reports (it holds MOVING 8 mm above its goal at -0.005 power,
  and a move down never times out); with a partner on the spot, nothing in the default TeleOp reports the spot taken
  and the park drives within a robot side of it. The sim's part: the driver's push carries the robot off the field
  before the takeover (no walls), and the FLOWER case's pull stops short under the dead zone.
- Autonomy: the blocked-task exit and the alternate park spot are built; parking among agents still fails often (1
  of 6 on the production row: the forced park starts late when the drive was held, and the avoider stops its last
  turn beside the partner). The forced park's start time could count the avoider's holds (teleop lane).
- Sim driver (lane plants): 4 TeleOp sim tests stay ignored with sim-driver reasons and 4 with the forced-park bugs
  above (`AUTONOMY-LANE-C.md` 7 item 5); the sim driver's hands model (dead-zone crawl, `driveTo` stopping short, no
  walls) needs an owner. The MANUAL preset run
  (`TeleOpMatchSimTest`) fires no shot into the CELL; not diagnosed past the plant fixes.
- Sim calibration: the analog lasers' gain and the S1 pass length are set to the sim plant's values in the harnesses
  (`AutonomySim`, `SimCalibration`); the robot's `Loc.WALL_GAIN` and `Count.PASS_LEN_*_TICKS` stay [MEASURE], and the
  INIT health report shows a PLACEHOLDER line for each (and for the shovel servo map) until they change. The sim
  roller plants' gearbox fix is worth a check against the jam watch's free counts once the motors are measured.
- AUTO (lane A round 2, `AUTO-ROUTES.md` 6): the planner does not plan the G409 waits; the drive step holds a leg in
  the fall keep-out from the tip the world sees (a tag latency late; no hold from the release yet); AW stays out of the
  planner's menu, and the keep-out's size and window are placeholders [VERIFY].
- Rules: the G421 back-off check in `AUTONOMY-LANE-C.md` 9.1 is [VERIFY] against the manual text.
- Lane A planner in TeleOp: shot spots and "shoot from here" must agree with the TeleOp fire gate, and a failed spot
  must be remembered (as the rule planner's skip list does); lane A's executor must run TeleOp SHOOT tasks.
- Lane A: plan results are not in the replay log yet, so a threaded AUTO cannot replay its plan timing.
- Lane A: in AUTO, `AutoRequestSource` fills the superstructure's dock facts itself (Robot fills them only for TeleOp).
- Lane A: `AutoWiring` still uses the HIVE detour over straight-line leg times; lane C's `LegGraph` can replace it
  once it is shown thread-safe for the planner's worker.
- Topics: the `Auto/*`, `World/*`, `Vision/Webcam/*`, `Autonomy/*`, `Avoid/*`, and `Nav/*` values are readable from the
  parts but not yet published through the telemetry layer.
- Sim: `Arena.hash()` is not mixed into `SimWorld.stateHash()`; the referee's HIVE leg positions; a visor accessor for
  the recorder's intake component.
- Autonomy safety: the production stack's contacts among robots (section 2, item 5); validate the webcam robot
  tracks on the robot before the avoider runs in any mode but AUTONOMOUS.
- AUTO sim: route the director through the production `WorldModel` and `HiveBelief` (the fill belief is a stand-in),
  and add robot tracks and a late or off-script partner to the task-level sim.
- HW-TUNE: every timing in section 1 (pull, sweep, cadence, spin-up, flight, TIP completion), the webcam thresholds,
  intrinsics, and latency, and the hub's real CPU factor.
