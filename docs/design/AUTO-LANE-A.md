# Element-aware AUTO: the planner, the executor, and the record-route benchmark (lane A)

This is lane A's part of [AUTONOMY.md](AUTONOMY.md) (sections 6, 10, and 12.1). It describes what is built in
`auto/plan`, `auto/exec`, `auto/routes`, and `opmodes/QbAuto`, how it is tested, and what the sim numbers mean. The
planner design it follows is [AUTO-PLANNER.md](AUTO-PLANNER.md); this file only records where the code differs or adds
to it. Values marked [est] are estimates for the sim until FieldLab measures them on the robot. Round 2 (two re-orders
of the record shape, the G409 fall keep-out in the AUTO sim, and their benchmark) is in [AUTO-ROUTES.md](AUTO-ROUTES.md).

## 1. The pieces

| Piece | Package | What it does |
|---|---|---|
| `WorldSnapshot` | auto/plan | The planner's copy of the world and the robot (AUTO-PLANNER.md 4.1), filled once per loop from `WorldView` and `RobotState`, turned into the RED frame on BLUE. Adds source summaries (GARDEN, partner drop, the audience-wall spill row, seen balls), the HIVE fill pmf from `WorldView`, and the director's own facts (pulls done, GARDEN taken, LEAVE, the committed task). |
| `PlannerConfig` | auto/plan | Every planner number, built from `TuningView` (the `QbTuning.Planner` group plus the shovel gates), never read in the loop. Has a `Builder` for tests and the sim. |
| `PlanField`, `Lanes` | auto/plan | The node table in meters: shot spots (GL, S1, A2, the LA lane, R2, FR pre and dock), FLOWER docks, the GARDEN sweep, the park spots, and the HIVE keep-out. Lanes give the start, end, and heading of a sweep pickup (GARDEN, partner drop, spill row). |
| `VolleyModel` | auto/plan | The hit-or-miss enumeration over HIVE fill thirds (31 bins; ramp from 21 thirds, threshold 24), with the pause rule. Known answers: 0.614 (3 POLLEN from the start fill), 0.890 (4), 0.273 (4 then 4 into an empty CELL). |
| `TimingModel`, `DetourLegTimes` | auto/plan | Leg times through a `LegTimes` (the contract's `STRAIGHT` until lane C's graph lands), with the HIVE detour corners, plus the task times (cadence, spin-up, settle, flight, pull, sweep). |
| `PartnerModel` | auto/plan | The partner presets P0 to P6. **P6 DONOR:** the partner's 4 pre-loads are staged along our wall as a partner-drop source; the partner holds still until `P6_HOLD_UNTIL_S`, then leaves and parks, and the alliance gets its LEAVE and PARK. |
| `TaskMenu`, `TaskScorer`, `PlanNode` | auto/plan | The candidate tasks per node (at most `MAX_CANDIDATES`) and their scores on the three horizons. |
| `HorizonSearch` | auto/plan | Expectimax to `MAX_DEPTH` over a fixed node pool (`MAX_NODES`), a per-root node budget, a rule rollout at the leaves, and no allocation per search. |
| `PlanJob`, `PlannerService` | auto/plan | The search as a `ComputeWorker` job on priority PLAN, run in chunks; `PlannerService` implements `TaskPlanner` (post, poll, busy) through the worker's mailbox. |
| `PlannerFallback`, `ParkGuard`, `ReplanTriggers`, `AutoDirector` | auto/plan | The rule fallback, the hard park deadline, the replan triggers, and the director that picks the next task (plan, projected plan, or rules) and owns the script mode. |
| `TaskScript`, `TaskScripts` | auto/plan, auto/routes | Mode 2: fixed task lists, including the record-shape script and every catalog route as a script. |
| `TaskExecutor` | auto/exec | Implements `TaskExecution`: one small command tree per `TaskKind` that writes `Requests` and a `DriveGoal`. |
| `AutoDriveStep` | auto/exec | The AUTO `DriveStep`: follows the `DriveGoal` with `DriveToPose`, and `DockController` for the FLOWER dock. |
| `AutoRequestSource` | auto/exec | The AUTO `RequestSource`: the INIT mode choice, the snapshot, the director, the executor, the dock facts, the end-of-AUTO stops, and the Kinetic records. |
| `AutoWiring` | auto/exec | Builds the AUTO hooks (superstructure, request source, drive step, inline worker when none is given). |
| `QbAuto` | opmodes | The AUTO OpMode: the AUTO hooks, a threaded worker, the alliance and mode choice in INIT, and the same `MatchLock` and `Kinetic.competitionMode` handling as `QbTeleOp`. |

## 2. The AUTO extensions (AUTONOMY.md 6.1)

- **Late TIP credit.** A volley whose tipping ball leaves by `LATE_TIP_RELEASE_S` (29.4 s) earns the TIP even when the
  TIP completes after 30 s; the scorer counts it, and the request source holds fire after that time so no ball is
  wasted.
- **COLLECT_LANE.** The partner drop (P6) and the audience-wall spill row are lanes: drive to the lane start, then sweep
  it with the intake at `LANE_SWEEP_MPS`. The sweep ends when the lane ends, the robot is full, or the row is gone.
- **SHOOT on the leg into PARK.** A SHOOT whose target is a park spot fires while driving into the LOADING ZONE and asks
  PARK on arrival. In this field layout it rarely pays: from the legs into our LOADING ZONE the audience CELL is behind
  the turret's limit, so the planner only picks it for the rear CELL.
- **Two pulls in AUTO.** `FLOWER_PULL` is offered at most `PULLS_MAX_AUTO` times, and only when
  `Shovel.FLOWER_PULL_ENABLED` is on and the pull bench gate passed (`PlannerConfig.flowerPullAllowed`). The pull time
  `FLOWER_PULL_S` (3.1 s [est]) sets whether a second pull fits.
- **Faster GARDEN entry.** The GL start puts the robot's side on the audience wall just centerward of the GARDEN, so the
  pre-loads go from the start with no move and the GARDEN sweep is a straight run along the wall (`GARDEN_SWEEP_S`).

## 3. TeleOp and ENDGAME horizons (AUTONOMY.md 6.2 and 6.4)

- **TELEOP:** the objective is points per second over `TELEOP_HORIZON_S` (12 s), plus a carry for what is held and
  banked. Time on this horizon runs from the start of TELEOP (0 to 120 s).
- **SCAN** (look at a region for `SCAN_S`) and **YIELD** (hold still for `YIELD_S`, or the time the task carries) are
  planner tasks on these horizons.
- **ENDGAME (DEC-12):** from `ENDGAME_S` before the end, every time is a p90 (`TIME_P90_FACTOR`), every task must end
  before the forced park's start, and the up CELL's leftover elements count. `ForcedPark` stays a hard end: the director
  starts PARK when `ParkGuard` says so, whatever the plan.

## 4. Objective notes

- A TIP is worth 20 in either period, so an un-scaled terminal carry made the planner indifferent between tipping in AUTO
  and leaving the balls for TELEOP. On the AUTO horizon the terminal carry is scaled by `TaskScorer.AUTO_CARRY` (0.2).
- Ties (two spots with the same value) break toward the plan that ends sooner (`HorizonSearch.TIE_PTS_PER_S`, 0.02
  points per second of the rollout's end time).
- The replan triggers ignore the changes a task makes on purpose: held-count rises while picking, falls while shooting,
  a source emptying while it is swept, and the up side flipping while picking. Pose jumps are checked against the
  velocity-predicted pose.

## 5. Loop-time safety

- The search runs on `ComputeWorker` priority PLAN: off the loop thread on the robot (QbAuto's threaded worker), or up to
  8 chunks per loop inline in the sim. The node pool, menus, and sequences are allocated once.
- The main-thread side (snapshot fill, director, post and poll, fallback, park guard, executor tick, drive step, the
  Kinetic records) allocates nothing; the tests below measure it.
- The rule fallback answers when no plan arrives within `PLAN_TIMEOUT_MS` of match time.
- No network streaming: the records go through `KineticPort` and the input log like every other step (R704).
- Compute: the Control Hub only. Nothing here needs a co-processor.

## 6. Mode choice (INIT)

D-pad up and down cycle Mode 1 (the planner) and every Mode 2 script (the record-shape script, its two re-orders from
AUTO-ROUTES.md, then the catalog routes).
X picks BLUE, B picks RED. The start pose is seeded from the chosen script's start, or the GL start. START is refused
while the health report has a fatal line.

## 7. Kinetic topics

`Auto/Plan/Next` carries the plan record (mode, script step, next task kind and target, expected points, nodes, compute
time, fallback flag and count, plans, last trigger, horizon, parking, match time). `Auto/Task/Status` carries the task
record (status, phase, distance to goal, tasks started). `Auto/Plan/Nodes`, `ComputeMs`, `Fallback`, and `Horizon` are
fields of the `Next` record rather than separate topics.

## 8. The record-route benchmark (AUTONOMY.md 12.1)

`sim/auto/RecordRouteBenchmarkTest` runs a task-level sim (`AutoMatchSim`, step 0.05 s) with the real `AutoDirector`
in both modes: Mode 1 (the planner on an inline worker) and the scripted record shape (shoot the pre-loads from GL,
sweep the GARDEN, shoot from FR pre, pull the rear FLOWER, shoot from the FR dock, pull the wall FLOWER, shoot from A2,
sweep the partner drop, shoot from A2, park). Partner preset P6. 50 seeds at hit rates 0.85, 0.95, and 0.98, plus the
oracle (every shot hits and every pickup gets its ball), pull 2.5 s. `AutoReferee` scores LEAVE, PARK, TIPs (with the
late credit), and counts G402 (center line), G407 (more than 4 held), and G417 (HIVE frame contact, shots at a down
CELL).

Latest run (alliance AUTO points, mean of 50 seeds; P3 is the share of seeds with 3 TIPs):

| Hit rate | Script | Mode 1 | P3 script | P3 Mode 1 | Latest park | Fallbacks |
|---|---|---|---|---|---|---|
| 0.85 | 56.0 | 57.2 | 0.02 | 0.06 | 28.4 s | 0 |
| 0.95 | 59.2 | 64.8 | 0.18 | 0.44 | 28.4 s | 0 |
| 0.98 | 63.2 | 67.2 | 0.38 | 0.56 | 28.4 s | 0 |
| oracle | 76.0 | 76.0 | 1.00 | 1.00 | 27.5 s | 0 |

The gates: Mode 1 at least the script minus 1 at each hit rate, parked by 30.0 s on every seed, no fouls, and 3 TIPs on
every oracle seed. Three TIPs need 19 hits from 20 POLLEN, so the margin is zero: one miss costs a TIP, which is why the
means sit well below 76 at real hit rates. Mode 1 gains at 0.95 and 0.98 by re-planning after misses instead of
following the fixed order.

Sim assumptions [est]: leg times from `LegTimes.STRAIGHT` with the HIVE detour and noise; the post-TIP
dead time is the robot's own (`PlannerConfig.tipDeadS`: a 0.1 s tag latency plus the HIVE mid-tip window
`Loc.HIVE_TIP_WINDOW_S`, 2.1 s, after the tipping ball lands; the planner's `cellReadyS` uses the same); misses spill to the audience-wall row; the partner's staged pre-loads are where P6 says. These
are sim numbers, not robot numbers.

## 9. Tests

| Test | What it checks |
|---|---|
| `auto/plan/PlanContractsTest` | Snapshot fill and copy, BLUE turn, source summaries, plan result copy, leg times and detours, the node table (our half, outside the HIVE, CELL in view), config defaults. |
| `auto/plan/VolleyModelTest` | The enumeration's known answers, the pause rule, the posterior. |
| `auto/plan/PlannerZeroAllocTest` | Director with post, poll, and fallback over a changing world, and a full search on a warm pool: 0 bytes. |
| `auto/plan/PlannerBudgetTest` | p95 search at depth 3 and 6 candidates times `HubFactor` (PLANNER) at most 150 ms. |
| `auto/plan/PlannerDeterminismTest` | Same snapshot, same plan, 3 runs, chunked and straight, on all horizons; the fallback answers within `PLAN_TIMEOUT_MS`. |
| `auto/exec/TaskExecutorTest` | Each task kind's goals, drive goals, firing, and end; BLUE; abort; no allocation in `tick`. |
| `sim/auto/AutoRefereeTest` | LEAVE, PARK, TIPs with the late credit, partner points, G402, G407, G417, G409 (the fall keep-out). |
| `sim/auto/AutoRobotLoopTest` | The AUTO hooks on the whole robot loop in the sim: plans at START, tasks run, the robot moves, everything stops after AUTO; Mode 2 selectable; lane A's steps allocate nothing in the loop. |
| `sim/auto/RecordRouteBenchmarkTest` | Section 8. |
| `auto/plan/SpillFallZoneTest` | The G409 fall keep-out's geometry: radius, window, centers, footprint distance, paths (AUTO-ROUTES.md 3). |
| `auto/routes/TaskScriptsTest` | The two re-orders' steps, menu order, start, fire-all stop-and-shoot volleys, and the AW node. |
| `sim/auto/RouteOrderBenchmarkTest` | The record shape, both re-orders, and Mode 1 with the keep-out off and on (AUTO-ROUTES.md 4). |

## 10. Open items

See the lane A report: plan results in the replay log, a `Robot.hooks()` accessor, lane C's path follower and leg graph
for long legs, lane B's priors for the partner drop and spill rows, and measured timing in place of the [est] values.
