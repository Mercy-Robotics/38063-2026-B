# Autonomy benchmark: the merged lanes measured

Status: first run after lanes A to D merged on `autonomy/base`, 2026-12-18. Sim only (JDK 17, desktop); no robot
exists yet, so every time, rate, and hub cost below is a model or an estimate. This file is public: game-manual field
values only, no CAD-derived number, no team named other than 38063. The world-record match is used by its route and
score only (`AUTONOMY.md` 12.1).

**How to run it:** `gradlew :TeamCode:testDebugUnitTest --tests '*AutonomyBenchmarkTest'` (about 1 minute). The test
prints the tables below and writes them to `QueenBee/TeamCode/build/reports/autonomy-benchmark.txt`. The loop budgets
come from the budget tests named in section 3 (part of the full unit suite; strict wall-clock checks in
`gradlew :TeamCode:timingBudgets`).

## 1. AUTO: the record route scripted against the element-aware planner

Lane A's task-level AUTO sim (`sim/auto/AutoMatchSim`, scored by `AutoReferee`), RED, the record start (side on the
audience wall beside the GARDEN), partner preset P6 (a donor that stages its 4 pre-loads and parks), 20 seeds.
**Script** is the record route as a Mode 2 route (`TaskScripts.THREE_TIP_WALL_SWEEP`); **Mode 1** is the planner on the
same start and seeds. Points are alliance AUTO points (both robots' LEAVE and PARK included). Two FLOWER pull times:
2.5 s (the shovel v2 target) and 3.1 s (today's estimate).

| Pull (s) | Hit rate | Points, script | Points, Mode 1 | 3 TIPs, script | 3 TIPs, Mode 1 | Mean park (s), script / Mode 1 | Latest park, Mode 1 (s) | Volley to volley (s), script / Mode 1 |
|---|---|---|---|---|---|---|---|---|
| 2.5 | 0.85 | 55.0 | 55.0 | 0.00 | 0.00 | 26.8 / 25.9 | 28.3 | 5.6 / 5.2 |
| 2.5 | 0.95 | 57.0 | **65.0** | 0.10 | **0.45** | 25.6 / 26.9 | 28.3 | 5.5 / 4.1 |
| 2.5 | oracle | 76.0 | 76.0 | 1.00 | 1.00 | 25.4 / 26.9 | 28.3 | 5.5 / 4.8 |
| 3.1 | 0.85 | 55.0 | 55.0 | 0.00 | 0.00 | 26.9 / 27.1 | 28.3 | 6.0 / 6.0 |
| 3.1 | 0.95 | 57.0 | **63.0** | 0.10 | **0.35** | 26.8 / 26.7 | 28.3 | 5.8 / 4.2 |
| 3.1 | oracle | 76.0 | 76.0 | 1.00 | 1.00 | 26.6 / 27.3 | 27.9 | 5.8 / 4.8 |

- No G402, G407, or G417 in any run; no planner fallback; every Mode 1 seed parked by 28.3 s (the guard is 30.0 s).
- With every shot landing, both reach the record's 76 points (3 TIPs) on every seed, at either pull time.
- At 0.95 the planner is worth 6 to 8 points over the script, because it re-plans after a miss (the script keeps its
  fixed order and its fixed volley sizes). At 0.85 neither reaches a third TIP, and both score the same.
- Mode 1's volley-to-volley time (4.1 to 6.0 s) is at or under the record robot's (about 6.2 s per 4-ball cycle,
  read from the video). The volley count, not the cycle, is what caps AUTO: 20 POLLEN-equivalents is every ball one
  half offers without spills.
- Lane A's own gate (`RecordRouteBenchmarkTest`, 50 seeds, rates 0.85, 0.95, 0.98 and oracle) passes on the merged
  tree.

## 2. TeleOp: the autonomous TeleOp, alone and among agents

The production robot loop (`MatchRunner`, CHARGED timing) with the TeleOp program and `AutonomyWiring`, the AUTONOMOUS
mode picked in INIT, hands off for the full 120 s, 6 seeds from 5101 (`sim/autonomy/AutonomyBenchmarkTest`). Two
arenas:

- **NONE:** our robot alone on the TeleOp field (both GARDENs, 10 loose POLLEN, 2 pre-loaded).
- **AGENTS:** lane D's arena with contact physics and three driving agents: a partner CYCLER (shoots from our audience
  side, parks at the rear end of our LOADING ZONE 6 s before the end), an opponent CYCLER, and an opponent DEFENDER
  that shadows our HIVE's audience face from 40 s into TELEOP.

Three decision and perception stacks:

- **RULES_TRUTH:** lane C's rule planner and task runner on the oracle world (`TruthWorld`). This is what
  `RobotFactory.teleopHooks` wires today.
- **PLANNER_TRUTH:** lane A's planner (TELEOP and ENDGAME horizons) with lane C's task runner, on the oracle world.
- **PLANNER_WEBCAM:** the same planner on lane B's world model fed by the sim webcam (25 deg down), the full stack.

| Arena / stack | Points | Balls we scored | TIPs | Volleys | Parked | HIVE contacts (ours) | Robot contacts started by us | Pins on us | All contacts | G417 / G420 / G421 | Steps 7+10 p95 (laptop) | Planner fallbacks |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| NONE / RULES_TRUTH | 29.0 | 3.8 | 1.0 | 1.0 | 6 of 6 | 0 | 0 | 0 | 0 | 19 / 0 / 0 | 15.9 us | 0 |
| NONE / PLANNER_TRUTH | 20.7 | 1.8 | 0.5 | 0.7 | 6 of 6 | 0 | 0 | 0 | 0 | 21 / 0 / 0 | 8.2 us | 6 |
| NONE / PLANNER_WEBCAM | 18.5 | 1.7 | 0.0 | 0.8 | 6 of 6 | 0 | 0 | 0 | 0 | 10 / 0 / 0 | 6.4 us | 6 |
| AGENTS / RULES_TRUTH | 38.7 | 0.8 | 1.7 | 0.3 | 0 of 6 | 0 | 3 | 0 | 100 | 0 / 0 / 3 | 10.9 us | 0 |
| AGENTS / PLANNER_TRUTH | 41.5 | 2.2 | 1.7 | 0.7 | 1 of 6 | 3 | 0 | 0 | 63 | 3 / 0 / 2 | 14.5 us | 6 |
| AGENTS / PLANNER_WEBCAM | 39.8 | 1.8 | 1.5 | 0.8 | 2 of 6 | 1 | 74 | 11 | 166 | 1 / 0 / 13 | 15.1 us | 6 |

Per-match means, except the contact and foul columns (totals over the 6 seeds). Points are the alliance's TeleOp
points from the sim referee (in AGENTS they include the partner agent's TIPs). Contacts are judged on the true HIVE
frame and the true footprints (`ContactJudge`); G417, G420, and G421 are the sim referee's calls. A volley-to-volley
time needs two volleys in a match, which almost no run reached, so it is not reported.

**What the numbers say:**

1. **Our robot barely scores in any TeleOp sim (0.8 to 3.8 balls a match).** This is the sim's intake, not the
   autonomy: lane C found that the sim shovel's servo map does not match the tuning defaults and that the indexer's
   held count stays high after a jam loop, so the intake stops after 2 to 4 captures (`AUTONOMY-LANE-C.md` 7, items 3
   to 5; the same cause keeps 9 TeleOp sim tests ignored). TeleOp points are not a fair measure of the autonomy until
   those two plant bugs are fixed.
2. **Alone, the autonomy is safe:** no HIVE contact and no robot contact on any seed, and every seed parks. The NONE
   rows' G417 calls are the sim referee's leg positions, which sit away from the true frame corners (lane D's open
   item); the true-frame judge sees no HIVE contact.
3. **Among driving agents, it parks too rarely (0 to 2 of 6).** In the RULES_TRUTH runs the partner agent drives into
   our robot at the audience wall and holds it there (in 3 of 6 seeds one contact lasts 67 to 107 s), while our SHOOT
   task waits on its spot until the park comes due; the park then fails behind the partner. The rule avoider yields and never pushes
   back, and the task has no "blocked" exit. A real partner would not do this, but an opponent might: the autonomy
   needs a blocked-task timeout that re-plans away from a robot that stays in contact, and the park needs an
   alternate spot.
4. **Lane A's planner is not ready for TeleOp yet.** With lane A's own executor every TeleOp SHOOT fails (the robot
   holds its balls at the spot); with lane C's runner, the planner picks shot spots (seen: "shoot from here"
   against the audience wall) from which the TeleOp shot never fires, so its SHOOT tasks run out their time boxes, and
   it is replaced by the rule planner once in every match (`PLANNER_STALE_S`). The production TeleOp wiring therefore
   stays on lane C's rule planner; lane A's planner stays wired for AUTO.
5. **The full perception stack costs contacts.** On the webcam world, robot tracks come late or as UNKNOWN (far signs
   sit above a 25 deg view; `PERCEPTION-WORLD.md` 7), so the avoider starts 74 contacts in 6 matches against 0 to 3 on
   the oracle world, and 11 pins on us. Treating UNKNOWN tracks as opponents with a wider keep-out, and the REV 2 m
   wall beams as short-range robot evidence (not built yet), are the next steps.
6. **Loop time is not the limit.** Steps 7 plus 10 stay at 6 to 16 us p95 on the laptop with any stack (about 0.05 to
   0.13 ms on the hub at F = 8 [est], against lane C's 0.3 ms added budget).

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

## 5. Open items

- Sim plants (blocks the TeleOp numbers): the shovel servo map and the indexer held count (`AUTONOMY-LANE-C.md` 7).
- Autonomy: a blocked-task exit and an alternate park spot among robots (section 2, item 3).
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
- HW-TUNE: every timing in section 1 (pull, sweep, cadence, spin-up, flight, TIP completion), the webcam thresholds,
  intrinsics, and latency, and the hub's real CPU factor.
