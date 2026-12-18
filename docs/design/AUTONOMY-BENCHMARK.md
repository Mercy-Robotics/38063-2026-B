# Autonomy benchmark: the merged lanes measured

Status: lanes A to D merged on `autonomy/base`, 2026-12-18; tables regenerated after the review fixes (section 4).
Sim only (JDK 17, desktop); no robot exists yet, so every time, rate, and hub cost below is a model or an estimate.
This file is public: game-manual field values only, no CAD-derived number, no team named other than 38063. The
world-record match is used by its route and score only (`AUTONOMY.md` 12.1).

**How to run it:** `gradlew :TeamCode:testDebugUnitTest --tests '*AutonomyBenchmarkTest'` (about 3 minutes). The test
prints the tables below and writes them to `QueenBee/TeamCode/build/reports/autonomy-benchmark.txt`. The loop budgets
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
  avoider is checked on the robot loop instead: `AutoRobotLoopTest`, a partner track parked in the planned lane).

| Pull (s) | Hit rate | Points, script | Points, Mode 1 | 3 TIPs, script | 3 TIPs, Mode 1 | Mean park (s), script / Mode 1 | Latest park, Mode 1 (s) | Volley to volley (s), script / Mode 1 |
|---|---|---|---|---|---|---|---|---|
| 2.5 | 0.85 | 55.0 | 56.0 | 0.00 | 0.00 | 25.5 / 26.7 | 28.4 | 4.8 / 5.4 |
| 2.5 | 0.95 | 58.0 | **67.0** | 0.10 | **0.55** | 25.8 / 26.6 | 28.1 | 4.6 / 4.2 |
| 2.5 | oracle | 76.0 | 76.0 | 1.00 | 1.00 | 26.4 / 26.9 | 27.5 | 4.6 / 4.9 |
| 3.1 | 0.85 | 55.0 | 54.0 | 0.00 | 0.00 | 26.0 / 26.7 | 28.3 | 5.1 / 6.0 |
| 3.1 | 0.95 | 58.0 | **66.0** | 0.10 | **0.50** | 26.4 / 27.1 | 28.3 | 4.9 / 4.3 |
| 3.1 | oracle | 76.0 | 76.0 | 1.00 | 1.00 | 27.6 / 27.3 | 28.1 | 4.8 / 5.0 |

- No G402, G407, or G417 in any run; no planner fallback; every Mode 1 seed parked by 28.4 s (the guard is 30.0 s).
- With every shot landing, both reach the record's 76 points (3 TIPs) on every seed, at either pull time, with the
  robot's 2.2 s post-TIP dead time.
- At 0.95 the planner is worth 8 to 9 points over the script, because it re-plans after a miss (the script keeps its
  fixed order and its fixed volley sizes). At 0.85 neither reaches a third TIP, and they score within a point.
- Mode 1's volley-to-volley time (4.2 to 6.0 s) is at or under the record robot's (about 6.2 s per 4-ball cycle,
  read from the video). The volley count, not the cycle, is what caps AUTO: 20 POLLEN-equivalents is every ball one
  half offers without spills.
- Lane A's own gate (`RecordRouteBenchmarkTest`, 50 seeds, rates 0.85, 0.95, 0.98 and oracle) passes on the merged
  tree with the same dead time.

**Model mismatch** (`autoPlannerAgainstScriptWithModelMismatch`): the planner believes hit 0.95, pull 2.5 s, its leg
times, and the 2.1 s tip window; the truth differs in one of them or in all four (20 seeds, alliance AUTO points).

| Truth | Points, script | Points, Mode 1 | 3 TIPs, script | 3 TIPs, Mode 1 | Mean park, Mode 1 (s) | Latest park, Mode 1 (s) | Unparked seeds, script / Mode 1 |
|---|---|---|---|---|---|---|---|
| As believed | 58.0 | 67.0 | 0.10 | 0.55 | 26.6 | 28.1 | 0 / 0 |
| Hit 0.85 | 52.0 | 58.0 | 0.05 | 0.10 | 27.2 | 28.2 | 0 / 0 |
| Pull 3.1 s | 58.0 | 66.0 | 0.10 | 0.50 | 27.1 | 28.3 | 0 / 0 |
| Legs and sweeps 15 % slower | 58.0 | 65.0 | 0.10 | 0.45 | 27.3 | 28.6 | 0 / 0 |
| Tip window 0.6 s longer | 58.0 | 67.0 | 0.10 | 0.55 | 26.7 | 28.1 | 0 / 0 |
| All four | 50.0 | 56.0 | 0.00 | 0.05 | 26.9 | 28.5 | 0 / 0 |

- No fouls and no unparked seed in any mismatch row; the latest Mode 1 park is 28.6 s.
- The planner keeps a 6 to 9 point lead over the script when its model is off; most of the lead is re-planning, not
  calibration. A shot rate below the believed one costs both the most (the third TIP goes first).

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

Per-match means, except the contact and foul columns (totals over the 6 seeds). Points are the alliance's TeleOp
points from the sim referee (in AGENTS they include the partner agent's TIPs). Contacts are judged on the true HIVE
frame and the true footprints (`ContactJudge`); G417, G420, and G421 are the sim referee's calls. A volley-to-volley
time needs two volleys in a match, which almost no run reached, so it is not reported.

**After the round-2 TeleOp lane** (`AUTONOMY-LANE-C.md` 9: a blocked-task exit, an alternate park spot, UNKNOWN
tracks as opponents with a wider keep-out, track keep-alive, and the wall sensors as short-range robot evidence), same
seeds and columns:

| Arena / stack | Points | Balls we scored | TIPs | Volleys | Parked | HIVE contacts (ours) | Robot contacts started by us | Pins on us | All contacts | G417 / G420 / G421 | Steps 7+10 p95 (laptop) | Planner fallbacks |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| NONE / RULES_TRUTH | 29.0 | 3.8 | 1.0 | 1.0 | 6 of 6 | 0 | 0 | 0 | 0 | 19 / 0 / 0 | 25.6 us | 0 |
| NONE / PLANNER_TRUTH | 19.0 | 1.5 | 0.3 | 0.5 | 6 of 6 | 0 | 0 | 0 | 0 | 19 / 0 / 0 | 17.4 us | 6 |
| NONE / PLANNER_WEBCAM | 18.5 | 1.7 | 0.0 | 0.8 | 6 of 6 | 0 | 0 | 0 | 0 | 13 / 0 / 0 | 20.5 us | 6 |
| **NONE / RULES_WEBCAM** | 27.5 | 3.2 | 0.8 | 1.0 | 6 of 6 | 0 | 0 | 0 | 0 | 16 / 0 / 0 | 17.1 us | 0 |
| AGENTS / RULES_TRUTH | 22.0 | 0.0 | 0.8 | 0.0 | 1 of 6 | 0 | 1 | 0 | 36 | 0 / 0 / 1 | 25.8 us | 0 |
| AGENTS / PLANNER_TRUTH | 32.5 | 0.5 | 1.2 | 0.2 | 1 of 6 | 0 | 2 | 0 | 83 | 0 / 0 / 1 | 25.4 us | 6 |
| AGENTS / PLANNER_WEBCAM | 34.0 | 1.0 | 1.3 | 0.3 | 2 of 6 | 3 | 11 | 3 | 206 | 5 / 2 / 5 | 27.0 us | 6 |
| **AGENTS / RULES_WEBCAM** | 26.0 | 1.3 | 1.0 | 0.5 | 1 of 6 | 1 | 13 | 1 | 79 | 1 / 2 / 3 | 23.0 us | 0 |

On the production row, contacts started by us fall from 56 to 13 and pins from 19 to 1, at a cost in points (41.0 to
26.0) and parks (3 to 1 of 6) on these six seeds. Seeds 5101 to 5106 are the hard ones: over 12 seeds (5101 to 5112)
the same code scores 36.3 points a match and parks 5 of 12, against 42.5 to 45 points and 4 to 6 parks with the new
rules switched off (contacts started by us 107 to 120, pins 23 to 28). The points lost are mostly shots not taken
beside a robot (a SHOOT that is blocked re-plans away instead of pushing through); the intake fix in the plants lane
(item 1) should raise every row. The AutonomySim harness now sets the analog lasers' gain to the sim plant's
(the tuning default reads 0.3 of the true range in the sim, so localization refused the lasers and the wall evidence
would see a robot in every beam; reported to the integrator), which changes the NONE rows slightly.

**What the numbers say:**

1. **Our robot barely scores in any TeleOp sim (0 to 3.8 balls a match).** This is the sim's intake, not the
   autonomy: lane C found that the sim shovel's servo map does not match the tuning defaults and that the indexer's
   held count stays high after a jam loop, so the intake stops after 2 to 4 captures (`AUTONOMY-LANE-C.md` 7, items 3
   to 5; the same cause keeps 9 TeleOp sim tests ignored). TeleOp points are not a fair measure of the autonomy until
   those two plant bugs are fixed. Update: the plant bugs are fixed (lane plants, `AUTONOMY-LANE-C.md` 7 item 4).
   After the fix, NONE/RULES_TRUTH makes 4.0 balls a match (was 3.8) and AGENTS/RULES_TRUTH 0.0 (was 0.0). The sim
   driver's baseline now makes 3 to 8, so the limit in these two rows is the stack's collecting, not the intake.
2. **Alone, every stack is safe:** no HIVE contact and no robot contact on any seed, and every seed parks. The NONE
   rows' G417 calls are the sim referee's leg positions, which sit away from the true frame corners (lane D's open
   item); the true-frame judge sees no HIVE contact.
3. **Among driving agents, it parks too rarely (0 to 3 of 6).** [Round 2: the blocked-task exit and the alternate
   park spot are built (`AUTONOMY-LANE-C.md` 9); parking among agents is still the weak point, see 5.] In the RULES_TRUTH runs the partner agent drives into
   our robot at the audience wall and holds it there (in 5 of 6 seeds one contact lasts 57 to 107 s), while our SHOOT
   task waits on its spot until the park comes due; the park then fails behind the partner. The rule avoider yields
   and never pushes back, and the task has no "blocked" exit. A real partner would not do this, but an opponent
   might: the autonomy needs a blocked-task timeout that re-plans away from a robot that stays in contact, and the
   park needs an alternate spot.
4. **Lane A's planner is not ready for TeleOp yet.** With lane A's own executor every TeleOp SHOOT fails (the robot
   holds its balls at the spot); with lane C's runner, the planner picks shot spots (seen: "shoot from here"
   against the audience wall) from which the TeleOp shot never fires, so its SHOOT tasks run out their time boxes, and
   it is replaced by the rule planner once in every match (`PLANNER_STALE_S`). The production TeleOp wiring therefore
   stays on lane C's rule planner; lane A's planner stays wired for AUTO.
5. **The shipped stack is not safe among robots yet.** On the webcam world, robot tracks come late or as UNKNOWN (far
   signs sit above a 25 deg view; `PERCEPTION-WORLD.md` 7), so the production row (RULES_WEBCAM) starts 56 contacts
   in 6 matches, takes 19 pins, touches the HIVE once, and draws G417 / G420 / G421 = 5 / 3 / 6, against 0 contacts
   started by us and no HIVE contact on the oracle world. This is why `Autonomy.ENABLED` stays off and why the
   avoider runs only in the AUTONOMOUS mode (`AUTONOMY.md` 18). Treating UNKNOWN tracks as opponents with a wider
   keep-out, and the REV 2 m wall beams as short-range robot evidence, are the next steps. [Round 2: both are built
   (`AUTONOMY-LANE-C.md` 9); the after table above shows the production row's contacts started by us and pins.]
6. **Loop time is not the limit.** Steps 7 plus 10 stay at 20 to 33 us p95 on the laptop with any stack in this run,
   which shared the machine with other builds (6 to 16 us in a quiet run); `AutonomyLoopBudgetTest` (section 3) is
   the gate, at about 0.08 ms on the hub against lane C's 0.3 ms added budget.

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

## 5. Open items

- Sim plants (blocks the TeleOp numbers): the shovel servo map and the indexer held count (`AUTONOMY-LANE-C.md` 7).
- Autonomy: the blocked-task exit and the alternate park spot are built; parking among agents still fails often (the
  forced park starts late when the drive was held, and the avoider stops its last turn beside the partner). The
  forced park's start time could count the avoider's holds (teleop lane).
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
