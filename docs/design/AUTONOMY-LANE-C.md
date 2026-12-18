# Lane C: the autonomous TeleOp, live paths, and avoidance

Status: IMPLEMENTED on the lane branch, 2026-12-18. This file is lane C's part of `AUTONOMY.md`: sections 3, 6.2 to 6.5,
7, 8, 9, 10, and 12 (the TeleOp benchmarks), with `AUTO-PLANNER.md` 9 (paths) and 12.3 (the forced park). Where this file
and `AUTONOMY.md` disagree on a class this file names, this file describes what the code does and the integrator
decides which one changes.

**Public repo.** Game-manual field values only (through `FieldConfig` and `FieldFrames`), no CAD number, no local path.

## 1. What runs where

| Loop step | Class | Work per loop |
|---|---|---|
| 7 (intent) | `autonomy/AutonomousTeleOp` (the TeleOp `RequestSource` when `AutonomyWiring` attached it) | `DriverIntent` first (every binding and assist as before), then the driver override, the hints, the park timing, and the task runner's `DriveGoal` |
| 10 (drive) | `teleop/TeleOpDrive` | the sticks, an assist, the forced park, or the external `nav/NavDriveStep`; machine-made commands then go through `nav/avoid/RuleAvoider` before the mixer and the acceleration caps |
| 12 (worker) | `nav/PathService` jobs on `ComputeWorker.Priority.PATH` | Kinetic's `KineticPathfinder.find`, the conversion, and the sweep; never on the loop thread while RUNNING |

The sticks are never filtered: the avoider acts only on what a machine drives (the autonomy, the RT, LT, and D-pad down
assists, and the forced park). A hard stick push hands the drive to the driver in the loop that reads it.

Compute: Control Hub only. The planner, the path jobs, and the avoider need no co-processor. Nothing streams over the
network (R704).

## 2. Paths (`nav/`)

- **`PathService`** (implements `PathPlanner`): `request` copies the `PathRequest` into one of three job slots and
  posts it at PATH; the job publishes through a `Mailbox`. No answer after `Nav.PATH_TIMEOUT_MS` of match time: the
  cached leg answers (`FROM_CACHE`) and a good live path still follows as `LATE`. No worker bound: the cached leg at
  once. The Kinetic project is the HIVE frame (a rectangle with `Avoid.HIVE_MARGIN_M`), the AUTO center strip, and one
  circle per open obstacle window. A circle that holds the start or the goal shrinks to just exclude it (a robot beside
  us is no wall around us). Every live path is swept with our footprint against the grown frame and the walls
  (`KineticToPedro.sweepClear`) and checked against the circles. A failed check falls back to the cached leg.
- **The cached leg** is `nav/avoid/Detour`: straight, or one, two, or three padded HIVE corners around one side. It
  prefers a route that clears every robot circle, then the shortest. It is refused (`NO_PATH`) only when every route
  crosses a circle. Under the frame (a driver took us there) the exit is clamped toward the middle of the face, between
  the legs.
- **`KineticToPedro`**: Kinetic waypoints (inches) to Pedro-free cubic control points in meters. Over
  `PathResult.MAX_SEGMENTS` it falls back to a Catmull-Rom approximation that keeps the ends. It also provides the
  velocity-seeded first handle and the footprint sweep.
- **`LegLibrary` and `LegGraph`** (implements `LegTimes`): 16 named nodes (six score spots, the GARDEN and LOADING
  fronts, two FLOWER fronts, four HIVE corners, two centers), mirrored for BLUE, built at INIT or decoded from the
  `legs.bin` image.
  - `legTimeS`: the Detour route timed by `LegGraph.Profile`, the same trapezoid `DriveToPose` drives. It adds a cost
    per HIVE corner, the settle time, and the turn's share of the drive power.
  - `route`: a time-dependent Dijkstra over `BlockMap` blocks and soft windows.
  - No allocation per query.
- **`BlockMap` and `JoinCheck`**: blocked edges and nodes with expiry, soft time windows, and the join check from a
  free pose onto the graph (circles, walls, and the AUTO center margin).
- **`NavDriveStep`** (the `TeleOpDrive.External`): runs a `DriveGoal` and is the drive the avoider filters.
  - PATH: requests a path with the robot tracks as time-windowed circles. Each radius is the track's radius plus our
    half side plus `Nav.OBSTACLE_SIGMA_K` times the track's sigma.
  - It follows the newest answer with a carrot on the sampled curve, under the acceleration profile.
  - It re-paths when a track's circle crosses the path within `Nav.REPATH_LOOKAHEAD_S`, when the avoider asks, or when
    the goal moves. It re-paths at most once per 0.5 s.
  - POSE: `DriveToPose` with the HIVE detour.
  - HOLD: zero.
- **`StaticKeepOuts`**: the HIVE frame grown by our half diagonal plus `Avoid.HIVE_MARGIN_M`, the leg centers, the
  walls, the FLOWER brackets, and the AUTO center margin.

## 3. Avoidance (`nav/avoid/RuleAvoider`, AUTONOMY.md 8)

Pure, bounded (3 tracks plus one frame), zero allocation; one instance per robot. In order, the strongest rule names
the reason:

| Rule | Behavior | Tunable |
|---|---|---|
| Back-off | after a push limit or a pin: straight away at 0.3 m/s for 4 in, no turn | - |
| Lost trust | speed capped at a fraction of the command | `Avoid.LOST_TRUST_SPEED` |
| Slow | tracks ahead only; full speed at the slow distance, linear to 0 at the stop distance (edge to edge: their radius plus our footprint's reach at our heading) | `Avoid.SLOW_DIST_M`, `Avoid.STOP_DIST_M` |
| Time to contact | relative closing speed; under the limit: stop | `Avoid.TTC_STOP_S` |
| Yield and wait | stopped by the partner for the yield time, or by an opponent or an UNKNOWN track for the wait time (in the slow band or within reach): ask a re-path, keep waiting | `Avoid.YIELD_WAIT_S`, `Avoid.OPPONENT_WAIT_S` |
| Unknown tracks | an UNKNOWN track counts as an opponent and its radius grows by the pad for slow, stop, reach, and turns; contact, push, and pin timing use its true radius | `Avoid.UNKNOWN_PAD_M` |
| Stationary defender | a non-partner still for `World.STATIONARY_S` is a hard keep-out: the part of the command toward it is removed, re-path | `World.STATIONARY_S` |
| Push limit | in contact and commanding into it for the limit: back off, re-path | `Avoid.PUSH_MAX_S` |
| Pin (G421) | in contact with an OPPONENT or UNKNOWN track, our robot still, our command into it, for the limit (far inside 3 s): back off, re-path; a hold (zero command) or a partner track never starts one (rules check: section 9) | `Avoid.PIN_BACKOFF_S` |
| HIVE frame | the part of the command that enters the grown frame within 0.3 s is removed (slide); inside it, a push back out; under the frame, each leg kept a half diagonal off | `Avoid.HIVE_MARGIN_M` |
| Reach | within a robot's radius plus our reach: only the move straight away is kept | - |
| Turns | scaled from full to none between our half diagonal plus 6 cm and our half diagonal from the frame, a leg, or a robot's radius: no turn swings a corner into them | - |

## 4. The autonomous TeleOp (`autonomy/`)

- **Mode.** `TeleOpMode.AUTONOMOUS` (appended) is picked in INIT by a 1 s hold of gamepad 1 RB, and only when
  `Autonomy.ENABLED` (default off). In the mode, RT is the score assist as in AUTO_SCORE, and every assist hold wins
  over the autonomy.
- **States** (`AutonomousTeleOp.State`): OFF, DRIVER, ASSIST, FORCED_PARK, STOPPED, HOLD_LOST_TRUST, PLANNING, RUNNING.
  - The forced park keeps its authority: while it is active the autonomy only idles.
  - A lost pose holds still.
  - A stop request, or outputs cut at 0:00, idles.
- **Driver override** (`DriverOverride`): a stick push at `TeleOp.HARD_PUSH` takes the drive in that loop; a lighter
  push held `TeleOp.HARD_PUSH_S` takes it too. Sticks idle for `Autonomy.RESUME_IDLE_S` hand it back. The rule stops
  win over the driver's drive only when a machine drives.
- **Hints** (gamepad 2, TeleOp only, decision AU-2): partner to its FLOWER (D-pad left), partner on our face (D-pad
  right), defender on us (D-pad down), FLOWER taken (Y). Each lives `Autonomy.HINT_LIFE_S` in `IntentHints` and steers
  the rule planner.
- **Planner and runner.** The interface is lane A's `TaskPlanner` and `TaskExecution`, passed to
  `AutonomyWiring.attach(hooks, view, world, planner, exec)`. Until lane A lands, `RulePlanner` and
  `BasicTaskExecution` stand in.
  - `RulePlanner`: collect the nearest reachable loose ball, shoot when holding one or when the shot deadline nears,
    then park in time.
  - Score spots inside the grown frame are skipped, and busy spots cost time.
  - After a failed task with a ball held, it shoots first.
  - `BasicTaskExecution`: COLLECT, SHOOT, and PARK. PARK goes along a path to a staging point, then a POSE to the spot.
    SCAN, YIELD, WAIT_FOR_TIP, and HIDE hold briefly.
- **Park timing.** The park comes due at `max(12 s, leg time to the staging point + 6 s)` before the end. A running
  task gives way to it. The forced park still backs it up at its own time.

## 5. Results (sim, 20 seeds from 5101, JDK 17)

| Check | Result |
|---|---|
| Autonomous alone: true-frame HIVE leg contacts | 0 on every seed; every seed parked |
| Autonomous among robots (a parked partner, a patrolling defender; static boxes until lane D) | 0 HIVE contacts, 0 robot contacts started by us, 0 pins; 20 of 20 parked |
| Points: autonomous vs the `teleopAutoScoreSolo` drive team at the same seeds | 560 vs 521 (28.0 vs 26.05 a match) |
| Drive team's assists and forced park | 0 HIVE contacts started by a machine (every contact in those runs is the scripted sim driver's own) |
| Hard push | the sticks own the drive in the loop that reads the push |
| Steps 7 + 10, added p95 | about 4 to 14 us on the laptop, 0.03 to 0.11 ms on the hub (F = 8 [est]), under 0.3 ms |
| Steps 7 + 10, allocation | 0 B after warm-up, except one window at most (JIT) |
| PATH job | p95 about 1.5 ms laptop, about 12 ms on the hub [est], under 30 ms |
| Leg times vs the drive sim | within 7 % on seven legs (gate 15 %) |

These scores are low because of two sim issues outside lane C (section 7), not because of the autonomy itself.

## 6. Tests

- `nav/avoid/AvoidRuleTableTest`: one case per row of section 3.
- `nav/avoid/AvoidZeroAllocTest`, `nav/avoid/AvoidContractsTest`, `nav/avoid/DetourTest`.
- `nav/PathServiceTest`, `nav/PathBudgetTest`, `nav/KineticToPedroTest`, `nav/LegGraphTest`.
- `autonomy/DriverOverrideTest`.
- In `sim/autonomy`: `AutonomousTeleOpSimTest` and `AutonomyLoopBudgetTest`, with the harness `AutonomySim`,
  `TruthWorld` (an oracle `WorldStep`), `StaticBoxes`, `ContactJudge` (true-frame legs and oriented squares), and
  `StepMeter`.

## 7. Open items for the integrator

1. **Worker binding.** `AutonomyWiring.build` binds `hooks.worker` to the `PathService`. When the hooks carry no worker,
   every path is the cached leg. The robot's threaded worker reaches it through `RobotFactory.robotBase`, but
   `Robot`'s own inline fallback worker does not.
2. **Topics.** `Autonomy/*`, `Avoid/*`, and `Nav/*` exist in `Topics`, and the values are readable from the parts
   (`AutonomousTeleOp.state()`, `TeleOpDrive.avoid()`, `NavDriveStep.repaths()`). Their publication in the telemetry
   and log layer is integrator-owned.
3. **Sim: shovel servo map.** Fixed (lane plants): `ShovelPlant` reads `QbTuning.Shovel` (`STOW_SERVO_POS`,
   `SERVO_SIGN`, `SERVO_DEG_PER_UNIT`) at construction, the same map `Shovel` writes, and its feedback volts follow the
   absolute command. The lane C harness no longer sets the plant's map.
4. **Sim: indexer held count.** Fixed (lane plants). Four causes, one in the robot code:
   - `S2Health` (robot code): the stuck-blocked timer ran from the start of the blocked spell, so a ball staged longer
     than 3 s faulted S2 on the first feed turn. It now times from the first gate turn of the spell.
   - `IndexerPath`: no escapement, so a second ball followed the first through one opening and S2 never cleared between
     them. The rocker now holds the next ball while the finger is open.
   - `SimWorld`: the roller plants divided the gearmotor's output speed by its gearbox a second time, so the encoder ran
     3.7 (indexer) and 5.2 (intake) times slower than the jam watch expects, and every feed ran SUSPECT_ENC to JAM.
   - `SimCalibration`: the S1 pass length (`Count.PASS_LEN_*_TICKS`, [MEASURE]) is the sim's own bench value (two loops
     of lane travel at the forward power). The default 43 ticks read every single ball as a double.
5. **The ignored TeleOp sim tests.** `JamSimTest` 2 and `GateFaultSimTest` now run and pass. The jam scenario's ball
   now sits in the capture zone, because the idle driver never drives to it. The other 8 stay ignored. Review: the
   four `ForcedParkSimTest` cases were traced past the takeover and are default-TeleOp forced-park bugs in robot code
   (`AUTONOMY-BENCHMARK.md` 5), with the sim driver's part named in each reason. The rest are in the sim driver:
   - `driveTo`'s proportional push squares under the drive's 0.06 dead zone, so the robot stops short (`FlowerPullSimTest`,
     the forced park's FLOWER case before its takeover).
   - G417 episodes near the HIVE legs (`TeleOpMatchSimTest` 2); see item 6.
   - `EhLossSimTest`'s sticks crawl at 0.025 m/s during the loss. The robot commands no EH power there; the test now
     reads the robot's outputs, because the plants keep the last power that landed.
6. **Referee leg positions.** `Referee.onHiveLeg` counts legs away from the true frame corners (lane D). Lane C judges
   leg contacts itself (`ContactJudge`).
7. **Files outside the lane's paths**, changed for the new mode's buttons: `test/config/BindingsTest.java`,
   `test/resources/controls/golden-sheet.txt`, and `docs/CONTROLS.md` (regenerated).
8. **Stand-ins.** `RulePlanner` and `BasicTaskExecution` stand in until lane A's planner and executor are passed to
   `attach`. FLOWER pulls are not autonomous yet (the LT assist still pulls).
9. **Perception.** The sims use the oracle `TruthWorld`; the lane B world step replaces it through the same `WorldStep`.
10. **HIVE model.** The HIVE is planned as a solid box, which is conservative: the robot may legally pass under the
    frame between the legs. The avoider still handles a robot already under the frame.
11. **Follower.** The PATH follower is a carrot follower on the converted curve, not `PedroBridge.follow`. It runs
    inside `TeleOpDrive`'s budget and caps.

## 8. Kinetic requests (for `kinetic-requests.md`)

- A pathfinder entry that reuses its grid and open set across calls (zero allocation per find), so the PATH job's
  garbage stays off the worker.
- A start or goal inside an inflated keep-out: plan out of it along the shortest exit instead of failing (Queen Bee
  shrinks the circle today).
- Time-windowed circle keep-outs (active from t0 to t1 along the path's own timing), so a moving robot need not be
  approximated by a static circle.

## 9. Round 2: the autonomous TeleOp among robots

Built in the round-2 TeleOp lane against `AUTONOMY-BENCHMARK.md` 2 items 3 and 5. The avoider's gating is unchanged
(TeleOpDrive applies it only in the AUTONOMOUS mode, and `Autonomy.ENABLED` stays off).

- **Blocked-task exit** (`AutonomousTeleOp`). A SHOOT, COLLECT, or PARK task exits when its robot stays blocked for
  `Autonomy.BLOCKED_S` (2 s): a robot track touches our footprint, or the avoider holds us still short of the goal
  (time to contact, yield, or a slow scale under 0.25), or the drive makes no progress (10 cm) toward its goal, or a
  robot stands on the park spot a PARK drives to. It exits at once when the avoider starts a push-limit or pin
  back-off. The target (and, for a collect, the ball) is skipped for 8 s, so the planner re-plans away from that
  robot; a PARK blocks its spot. A PARK within its staging distance of the spot never exits.
- **Alternate park spot** (`RulePlanner`). The PARK takes Pmid while it is free, else the free one of Plow and Phigh
  with the shorter drive, all three in our LOADING ZONE; a spot is not free when it was blocked in the last 6 s or
  when a robot track's square comes within 5 cm of our footprint on it (a robot right beside a spot keeps the
  avoider from driving in). The spot is kept while it stays free. While the forced park is active, the autonomous
  TeleOp reports every taken spot to it (`ForcedPark.spotTaken`): the chooser marks it blocked, and a drive to it from
  farther than 30 cm re-targets. In this mode a stall close to the spot with the robot already partly in the zone
  holds there instead of backing out (`ForcedPark.avoiderOn`); in every other mode the forced park is unchanged.
- **UNKNOWN tracks** (`RuleAvoider`). An UNKNOWN track counts as an opponent (the opponent wait, the pin rule) and
  gets `Avoid.UNKNOWN_PAD_M` (10 cm) more radius for slow, stop, reach, and turns until the webcam classifies it.
- **Track keep-alive** (`RobotTracks`). A confirmed camera track whose confidence fell under the publish level keeps
  publishing for `World.ROBOT_HOLD_S` (1 s) after it was last seen. Track centers stay 15 cm inside the walls, and a
  track unseen for 0.25 s whose prediction runs past that is dropped, not parked on the wall (such phantoms held the
  robot at the wall in early runs).
- **Wall sensors as robot evidence** (`world/WallEvidence`, step 6). Each fresh reading of the four wall sensors
  (front REV 2m, left, right, and rear lasers) is converted with the localization's calibration and compared with the
  range the static field gives at this loop's pose: 9 rays across the 25 deg cone against the wall faces, the four
  HIVE legs and the two foot bars, and the four FLOWERs, each grown 3 cm. A reading inside `World.WALL_ROBOT_RANGE_M`
  (0.6 m) and shorter than the expected range by `World.WALL_ROBOT_MARGIN_M` (10 cm) on 2 fresh samples puts a robot
  center half a robot deep behind the return: it refreshes the camera track it falls on, or adds a beam-only UNKNOWN
  track that lives `World.WALL_ROBOT_LIFE_S` (0.5 s). The legs, the foot bars, and the FLOWERs never look like robots.
  A dropout (0 V) is no sample, and a lost pose gives no evidence. **Review fix:** the evidence ships off
  (`World.WALL_ROBOT_RANGE_M` = 0 until FL-LOC-6 and FL-08 are measured; 0.6 m is the sim's value, which the harness
  sets). When on, a face counts only after a static-wall check (2 readings in a row that agree with the ray-cast wall
  at 0.5 to 0.9 m, so a wrong gain never passes), and in AUTO a beam track takes the half prior (G402: the partner on
  our half). The avoider runs in AUTO too, so these tracks reach the competition AUTO when the evidence is on.
- **Results.** On the production row (AGENTS / RULES_WEBCAM, 6 seeds) contacts started by us fall from 56 to 13 and
  pins from 19 to 1, with fewer points (41.0 to 26.0) and parks (3 to 1); `AUTONOMY-BENCHMARK.md` 2 has both tables
  and a 12-seed comparison.
- **Sim harness.** `AutonomySim` sets the analog lasers' gain to the sim plant's (1 V per m) and the wall-beam range to
  0.6 m for both its runs. The tuning default (0 to 1 m over 3.3 V, FL-LOC-6 [MEASURE]) reads 0.3 of the true range in
  the sim, so the localization refused the lasers and the wall evidence saw a robot in every beam; the static-wall
  check now refuses such a face on the robot. The real gain is a bench measurement (the INIT health report flags it).

### 9.1 Rules check: the pin back-off (G421) [VERIFY against the manual text]

The manual text is not in this repository; this note checks the change against the PIN rule as the sim models it
(lane D's `PinWatch`) and must be read against the game manual before the avoider runs on the robot.

- **What changed.** The pin back-off now also starts against an UNKNOWN track, so a robot the webcam has not
  classified is never held: before, an unclassified opponent pinned against a wall or element got no back-off. A
  partner track still never starts one, and neither does a hold (zero command), so we never back away from our own
  partner into traffic. The back-off itself is unchanged: straight away at 0.3 m/s for 4 in, no turn.
- **Where the change could be short of the rule.** `PinWatch` ends a PIN only when the pinning robot has moved 2 ft
  away and stayed off for 3 s. A 4 in back-off alone does not end a PIN by that model, and a task that came straight
  back would start the count again. The blocked-task exit closes that gap: a back-off exits the task at once and skips
  its target for 8 s, so the planner drives somewhere else rather than back into the robot. Whether the manual counts
  a PIN from first contact or from when the pinned robot is held still, and how far and how long the pinner must back
  off, decides whether `Avoid.PIN_BACKOFF_S` (1.5 s) and the 4 in back-off are enough on their own: [VERIFY].
- **Partner contact.** The sim's judge counts long contacts we start with any robot, the partner included; the
  manual's PIN rule is about opponents. The avoider still yields to the partner and never pushes it, and the blocked
  exit re-plans away from a partner that stays in contact.
- **No new risk found.** Treating UNKNOWN as an opponent only adds back-offs, waits, and keep-out; nothing in the
  change drives toward a robot.

