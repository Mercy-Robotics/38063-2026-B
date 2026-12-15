# Queen Bee AUTO planner and match automation

Status: DESIGN SPEC, 2026-12-11; reconciled 2026-12-12 against the final Kinetic files, the field and
FLOWER numbers (game-manual values since 2026-12-14, `data/field.json`), and the simulator and championship research (log in section 25), and with Kinetic's FINAL
answers to the requests (`REQUESTS.md`, 2026-12-12; section 25.6). M0 started on 2026-12-12 (decisions to 2026-12-13: `CHANGES-2026-12-13.md`). This file details
section 11 of `ARCHITECTURE.md` (AUTO) and the TeleOp assists in its section 12. Where this file needs
`ARCHITECTURE.md` or another design file to change, the change is listed in section 24, not made silently.

Robot: Queen Bee, FTC team 38063's 2026-27 BIOBUZZ robot (concept H; the FLOWER shovel is being redesigned
as shovel v2, FLOWER only, `ARCHITECTURE.md` 10.2). Rules: Competition Manual TU13, which changed no rule from TU12 (`proposal/h/field/MANUAL-TU13.md`).

## 0. How to read this file

**Marks** (same as `ARCHITECTURE.md`): [VERIFY] = not measured or checked yet. [est] = an estimate. [TUNE] = set on
the robot or in the sim. [MEASURE] = the team measures it. [VERIFY with the user] = a decision the user has not made.

**Kinetic gates.** On 2026-12-11 the Kinetic session's Queen Bee handoff files `INTEGRATION.md`, `ROADMAP.md`, and
`BETA-TESTS.md` all say STATUS: FINAL, for the pin `lib/qb-prerelease` at commit 7128e3c (library tree 7eaa9c5). This
file now follows them. `KINETIC-PLAN.md` section 0.1 holds the reconciliation: the pin, the gap-to-tag table that
overrides any older tag, and the map from the old QB-BT test ids to Kinetic's KB ids. **No [VERIFY against ...]
mark is left in this file** (2026-12-12): the two that were left were settled by reading the pinned source
(`lib/qb-prerelease` 7128e3c, library tree 7eaa9c5), read-only, where `INTEGRATION.md` gives the class but not the
detail. Each fact names its source. At the next re-pin, re-check the facts marked "at the pin" (section 25 lists
them). The pin is copied with `INTEGRATION.md` 2.4 and checked by tree hash, not `VERSION` (every pre-release says
1.8.3); the app's Install/Update Kinetic is never used on this repo.

**One-person testing.** Kinetic's `SOLO-TESTING-SPEC.md` makes every Kinetic test and tune page usable by one person.
Phase A (app side, planned and not built) needs nothing from Queen Bee. Phase C (not built) would add robot-side
guards to Kinetic's own test runner (stall and frozen-localizer stops, B and BACK as stops, A to confirm, Driver Hub
prompts); Queen Bee's own test OpModes get the same through `BetaPrompts` (BUILD as a thin adapter for request G42
until a public `KineticTestGuard` ships, 18.2). The planner does
not copy them and does
not depend on today's Drive Tuning or Mechanisms page steps (18.2). The planner's own blocked-path and stuck rules
(9, 11) are match behavior, not test-safety guards, so they stay BUILD.
The `BetaPrompts` and power-cap lines in this file are superseded by the de5542d re-pin; see the note at the top
of 18.2.

**Capability tags** (defined in `ARCHITECTURE.md` section 0): INTEGRATE, WAIT 1.9.0 or WAIT 1.10.0, BUILD, and the
one WAIT without a release number, **WAIT (SOLO Phase C re-cut)**, for the one-person test guards inside Kinetic's own
test OpModes (request G26); the same guards in Queen Bee's own OpModes are BUILD (`BetaPrompts`, request G42). No tag
says "release not named". This file's old requests are filed: AP-1 is G31 (partner and dynamic obstacles, BUILD here)
and AP-2 is merged into G12 (BUILD here).

**Frame and units.** Field numbers in this file are in the team's red frame, in inches, because the
StarterBot routes use it: origin at the inside corner of the red ALLIANCE wall and the audience wall, +x toward
the blue wall, +y away from the audience, heading 0 = +x, counterclockwise positive. Blue is the half turn
`(S - x, S - y, h + 180)`, S = `field.size` (Competition Manual TU13 9.2, nominal 144 in; [MEASURE]). Inside the code every length is in meters and every angle in radians with a
unit suffix (`xM`, `headingRad`); `game/FieldGeometry` converts the inch tables once at class load, and
`game/FieldFrames` is the only place that touches Pedro or Kinetic frames. Robot poses are the footprint center
(QbConfig robot origin), not the mecanum spin center 47.5 mm behind it.

**Public repo** (`Mercy-Robotics/38063-2026-B`, public since 2026-12-14). This file is public: it holds game-manual field values only
(decision 2026-12-14; no official field CAD and nothing derived from it), no email address, no local user paths, and no other team's name or number.

## 1. The short version

1. **Mode 1 is a receding-horizon planner.** It looks 2 to 3 tasks ahead, scores each sequence by expected points
   plus the value of what is banked, held, and still possible in the time left, runs only the first task, and plans
   again. It runs on the compute worker, posts its next decision while the current task runs, and logs every result
   as an input so replay is exact.
2. **It tracks a small, explicit match state:** time and deadlines, our pose and its trust, the balls held in order,
   a probability table of how full our up CELL is, which CELL is up, every ball source on our half (GARDEN slots,
   FLOWER stacks, spills, balls the webcam sees), the partner's declared plan, and every degraded device.
3. **Seven task kinds:** SHOOT (including the pre-loads), COLLECT (GARDEN, SPILL, SEEN, LOADING ZONE), FLOWER_PULL
   (the shovel, empty robot only), WAIT_FOR_TIP, PARK, RELOCALIZE, and HIDE (Mode 2 only). LEAVE is a hard end rule,
   not a task. FLOWER_NECTAR (the endgame lob, TeleOp only) is on by default since 2026-12-12, follows the risk-aware
   endgame logic (decision DEC-12, 17.4), and waits for the lob bench gate.
4. **The tip model is a probability, not a count.** Each volley is scored by enumerating every hit-or-miss outcome
   (at most 16 for 4 balls) against a tip threshold of 8 POLLEN-equivalents with a 7-to-8 ramp. This is what makes the
   planner hold a ball, fetch own NECTAR from a spill for TIP 2, or bank balls for TeleOp.
5. **Always park in time.** A sequence that cannot reach a legal end (parked, off every wall, flywheel stopping by
   29.7 s) is never scored. `ParkGuard` checks the latest park start every loop on the main thread and preempts any
   task, planner or not.
6. **Paths: Kinetic plans live, Queen Bee picks, Pedro follows.** Kinetic's pathfinder plans on the robot on the fly
   (the user's answer): re-plans and goals that are not stored nodes (spills, seen balls, a detour around a partner
   shown as a keep-out circle) use `KineticPathfinder.find`, which returns a path and moves nothing.
   `KineticAuto.pathfindTo` is not used in match code: it plans and then follows with Kinetic's own controller (10.2).
   A desktop-built graph of legs between about 24 key nodes per alliance is the cache and fallback and gives the leg
   times. `LegGraph` adds
   time-windowed partner-lane costs and live blocks, `KineticToPedro` (BUILD) hands paths to Pedro, and short
   finishing moves use `DriveToPose` and `DockController`.
7. **Recovery is part of every task.** A missed pickup tries the next ball, a missed tip updates the fill
   probabilities, a bump re-plans from the live pose, a blocked lane marks the edge blocked for 3 s, and a dead
   device removes the tasks that need it.
8. **Mode 2 is the ported StarterBot route library** (routes 3, 5, 10, 11, 12, 18, 26, 28, the 32 pattern, and the
   partner-timed routes 30 and 31 as generic routes), rebuilt for the turret, the corner intake, and the shovel, run by
   the same task code.
9. **TeleOp reuses the same pieces:** auto-score picks a spot or lane with the planner's scorer, auto-flower picks a
   FLOWER and docks nose-in, and auto-park picks a free spot in the LOADING ZONE; these are holds on the StarterBot's
   buttons. In the endgame an LED cue at 1:00 is followed by a **forced park** at the latest safe park start, which
   overrides the driver's controls until the robot is parked and at rest at 0:00 (decision U2, 2026-12-12; 12.3).
10. **Tests decide the event mode.** Mode 1 is the event default only if the sim shows it beats the best Mode 2
    route on both the mean and the worst 10% for every start and partner preset.

## 2. Capability tags for this file

Tags follow `KINETIC-PLAN.md` 0.1.

| Capability | Tag | Why |
|---|---|---|
| Planner: task values, tip model, search, partner model, recovery rules | BUILD | Game-specific (BIOBUZZ points, HIVE, FLOWER, G-rules). Never goes into Kinetic. |
| Live path planning on the robot (re-plans, spills, seen balls, partner detours) | INTEGRATE | `KineticPathfinder.find` only (`INTEGRATION.md` 3(c), `ROADMAP.md` 4 item 2); INIT on the main thread, the worker while RUNNING (thread safety from Kinetic's G22 statement, `REQUESTS.md`; 10.2). Not `KineticAuto.pathfindTo`: it returns a command that plans and then follows through Kinetic's own holonomic controller (`ROADMAP.md` 4 item 3; `KineticAuto.java` 816-821 at the pin), so it would fight Pedro; it runs only in beta test KB-55 (18.2). |
| Partner as a moving obstacle in a re-plan | BUILD (request G31) | A `KineticKeepOut.circle` at the partner pose in a copy of the `KineticProject` per re-plan (`ROADMAP.md` section 4 item 2: build a project with the public keep-out-list constructor and pass it to `find`); Kinetic plans no partner or dynamic obstacles (`INTEGRATION.md` 3(c) "Not planned", gap table in section 5). |
| Leg library geometry and times (cache and fallback) | INTEGRATE (desktop build time) | `KineticPathfinder`, `KineticTrajectoryGenerator`, `KineticCollision`, keep-outs in `kinetic.project.json`. |
| Time-windowed partner-lane costs and live blocks (`LegGraph`, `BlockMap`, `JoinCheck`) | BUILD (request G31) | Kinetic's pathfinder has keep-outs per alliance and AUTO-only, but no time windows; Queen Bee keeps these costs. |
| Kinetic path to Pedro chain | BUILD (requests G3, G17, G18) | `KineticToPedro`, as in `ARCHITECTURE.md` 11.1; no Kinetic converter is planned (`INTEGRATION.md` 3(c) and 3(d): no adapter hands a Kinetic path to a Pedro `Follower`; the segment mapping is in `ROADMAP.md` 4 item 2, used in 10.3). |
| Task command trees, named commands | INTEGRATE | `KineticCommands`, `KineticNamedCommands`, `setClock`, ticked by `TaskExecutor`. At the pin a tree allocates nothing per tick and can be re-run (13.2), so no Queen Bee command core is needed. |
| Test-run safety in Kinetic's own test OpModes (stall and frozen-localizer stop, B and BACK stop, A to confirm, Driver Hub prompts) | WAIT (SOLO Phase C re-cut, PLANNED on train-solo; request G26) | `SOLO-TESTING-SPEC.md` 5 puts these guards in Kinetic's own test runner, with no release number (its D6 and D7); they never reach a team's own OpMode. |
| The same stop and confirm in Queen Bee's beta and test OpModes | BUILD as a thin adapter (request G42; Kinetic: PROPOSE a public `KineticTestGuard`, TEAM-BUILDS until then) | `kinetic/gaps/BetaPrompts`, headed `KINETIC-GAP G42`, with the proposed `KineticTestGuard` signature, Phase C's buttons and numbers and the one button rule (`ARCHITECTURE.md` 0 and 14.1); kept at the Phase C re-pin; no copy of the guards in match code (18.2). |
| Plan preview and live route | INTEGRATE | `Kinetic.route(...).nominal()`, `Kinetic.routeStep`, `Kinetic.targetPose`. |
| Planner candidate view | BUILD (request G12, with AP-2 merged) | `Auto/Candidates` and `Auto/CandidateScores` topics. |
| Mode 2 legs in the Auto Builder | INTEGRATE | `.kpath` files read with `KineticPath.parse`. Whole routes as `.kauto` are not planned (G3 and G13 are BUILD). |
| Mode 2 route data, validator, analysis | BUILD | Ported StarterBot code (`ARCHITECTURE.md` 11.3). |
| Auto selection in INIT | BUILD | `AutoSelector`, with no `KineticAuto` call; Kinetic choosers return defaults in competition mode (bug B1, BUG-CONFIRMED, fixed in 1.10.0 for Kinetic's own runner). B1 cannot reach Queen Bee's match AUTO, which never asks Kinetic which auto to run (18.2). |
| Practice-match scoring and match tools | WAIT 1.10.0 (item/practice2) | AUTO estimate chip DONE unreleased, sim match scoring PLANNED W19, both ship 1.10.0 (`ROADMAP.md` 3, "Paths, autos, and commands"); no robot-side API for them (`ROADMAP.md` 4 item 3). The sim referee that scores planner runs is BUILD (game-specific). |
| TeleOp spot, FLOWER, and park choosers, endgame advisor | BUILD | Use the planner's scorer and Queen Bee's mechanisms. |

## 3. Where the planner sits

### 3.1 Data flow

```mermaid
flowchart LR
  subgraph Main["OpMode loop (main thread)"]
    R["Step 3 read: inputs, Mailbox copy of PlanResult (logged)"] --> G["Step 6 game model: HiveModel, SourceModel, FlowerModel, MatchClock"]
    G --> PG["ParkGuard and ReplanTriggers"]
    PG --> TE["Step 7 TaskExecutor: tick the current task's command tree"]
    TE --> RQ["Requests: one goal per loop"]
    TE --> DR["Step 10: Pedro chain or DriveToPose"]
    TE --> PJ["Step 12: post PlanJob (WorldSnapshot copy) on task start or trigger"]
  end
  PJ --> MB["Mailbox (triple buffer, seq numbers)"]
  MB --> W["ComputeWorker: HorizonSearch over TaskScorer, LegGraph, PartnerModel"]
  W --> MB
  MB --> R
```

- The planner never touches hardware, never calls Kinetic, and never commands a mechanism. It returns a
  `PlanResult`; the `TaskExecutor` turns the chosen task into goals (`Requests`) and drive commands.
- `ParkGuard`, `ReplanTriggers`, and `TaskExecutor` run every loop on the main thread inside the "Intent" budget of
  0.2 ms (`ARCHITECTURE.md` 5.7).
- In INIT the worker plans from the start snapshot, so the first task is ready at START and the preview is shown
  while the robot is still.

### 3.2 Classes

Packages follow `ARCHITECTURE.md` section 4. New classes are marked (new) and listed again in section 24.

| Package | Class | One line |
|---|---|---|
| `game` | `HiveModel` | Up side, tip detection, fall window, and (expanded here) the `HiveBelief` fill table. |
| `game` | `SourceModel` (new) | GARDEN slots, FLOWER stacks (with `FlowerModel`), spill clusters, webcam ball groups, LOADING ZONE NECTAR. |
| `game` | `FlowerModel` | One `FlowerColumn` per FLOWER (k POLLEN, the entered balls with colors, freshness: FRESH, STALE, UNKNOWN), which replaces the full, emptied, or unknown states (decision DEC-12), and the shovel lock. |
| `auto/plan` | `WorldSnapshot` (new) | Primitive copy of everything the planner reads, taken at post time. |
| `auto/plan` | `Task`, `TaskKind`, `TaskMenu` | Task kinds and parameters; the candidate list for a search node. |
| `auto/plan` | `TaskScorer` | Duration, expected points, risk, and next node state for one task. |
| `auto/plan` | `VolleyModel` (new) | Outcome enumeration for a volley against the fill table. |
| `auto/plan` | `RatesTable` (new) | Success chances: hit rates, pickup yields, FLOWER drain, from `data/measured.json`. |
| `auto/plan` | `RiskModel` (new) | Foul and conflict penalties per leg and task. |
| `auto/plan` | `HorizonSearch` | Depth-limited search with chance splits, pruning, fixed tie order, node pool. |
| `auto/plan` | `PartnerModel` | INIT answers and presets: claims, lanes with time windows, park spot, tip time. |
| `auto/plan` | `TimingModel` | Leg times from `LegTable`, mechanism times, p90 factors. |
| `auto/plan` | `LegTable` | Loads `legs.bin`, checks its hash, gives leg times and leg references. |
| `auto/plan` | `PlanJob`, `PlanResult` (new name) | The worker job; the preallocated result. |
| `auto/plan` | `PlannerFallback` | The rule-based next task when no fresh plan is ready. |
| `auto/plan` | `ParkGuard` (new) | Latest park start, preemption, end-of-AUTO sequence; in TeleOp, the latest safe park start and cue time that `ForcedPark` acts on (12.3). |
| `auto/plan` | `ReplanTriggers` (new) | Event bits that ask for a new plan, rate-limited. |
| `auto/paths` | `LegLibrary`, `PathService` | Live Kinetic re-plans with the partner keep-out circle; desktop build of the leg graph. |
| `auto/paths` | `LegGraph` (new), `BlockMap` (new), `JoinCheck` (new) | Leg choice from the cache, time-windowed costs, live blocks, straight-join check (BUILD, request G31). |
| `auto/paths` | `KineticToPedro`, `RoutePublisher` | Converter (BUILD, request G3); route display. |
| `auto/exec` | `TaskExecutor`, `QbCommands`, `AutoSelector`, `Handoff` | Runner, named commands, INIT picker, AUTO-to-TeleOp hand-off. |
| `auto/exec/tasks` (new) | `ShootTask`, `CollectGardenTask`, `CollectSpillTask`, `CollectSeenTask`, `FlowerPullTask`, `WaitTipTask`, `ParkTask`, `RelocalizeTask`, `HideTask`, `MoveTask` | One command-tree builder per task kind, built once in INIT and reused. |
| `auto/routes` | `Step`, `StepKind`, `Route`, `RouteLibrary`, `RouteFlip`, `RouteValidator`, `RouteAnalysis` | Mode 2 data and checks. |
| `teleop` | `Assists` plus `ShotSpotChooser`, `FlowerChooser`, `ParkSpotChooser`, `EndgameAdvisor` (new) | TeleOp automation on holds. |
| `teleop` | `ForcedPark` (new, decision U2) | The endgame cue at 1:00 and the forced park at the latest safe park start, overriding the driver (12.3). |

## 4. The match state the planner tracks

### 4.1 WorldSnapshot

`WorldSnapshot` is a flat object of primitives and fixed-size arrays (no lists, no maps). The main thread fills it in
step 12 from `RobotState` and the game models, so it describes the world as of this loop's read phase. The worker
reads only its own copy.

| Group | Fields | Source | Notes |
|---|---|---|---|
| Time | `matchPhase`, `tS` (AUTO or TeleOp elapsed), `autoEndS` 30.0, `teleEndS` 120.0, `loopIndex` | `MatchClock` (one clock read per loop) | The planner never reads a clock. |
| Alliance and start | `alliance`, `startSpot`, `mode`, task off-switches | `AutoSelector` | |
| Pose | `xM`, `yM`, `headingRad`, `vxMps`, `vyMps`, `omegaRadps`, `poseSigmaM`, `fixAgeS`, `poseTrusted` | `PoseViews` planner view (best estimate at decision points) | `poseTrusted` = covariance and fix rules of `ARCHITECTURE.md` 8. |
| Mechanisms | `liftMm`, `liftZeroed`, `turretZeroValid`, `turretRad`, `flywheelReady`, `shovelState`, `visorState` | sub-machines | Lift height picks the acceleration-cap leg table. |
| Balls held | `heldCount`, `heldType[4]` in physical order (POLLEN, NECTAR, UNKNOWN), `heldSource[4]` | `BallQueue` | S2 is the count authority. |
| HIVE | `upSide` (AUDIENCE or REAR), `fillPmf[31]`, `midTip`, `tipStartS`, `ourTips`, `allianceTips`, `unmodeledShooters` | `HiveModel` | See 4.2. |
| Sources | `gardenSlotP[4]`, `flowerState[2]` with `flowerP[2]`, `spill[2]` (count mean, own NECTAR mean, center, radius, readyS), `seen[4]` (x, y, type, shape, ageS) | `SourceModel`, `FlowerModel` | See 4.3. AUTO keeps only our half. |
| Partner | `partnerPreset`, `claims` bit mask, `lanes[4]` (edge set, from S, to S), `partnerParkSpot`, `partnerTipS`, `partnerEqToOurCell`, `partnerAutoPark` | `PartnerModel` | See 4.4. |
| Health | `degradedMask` (no shooter, no lift, no shovel, no intake, no webcam, no Limelight, EH lost), `limelightOk`, `pinpointOk` | `DegradedModes`, `HealthReport` | `TaskMenu` drops every task that needs a missing device. |
| History | `taskHistory[16]` (kind, outcome), `attempts[source]`, `blockedEdges` copy | `TaskExecutor`, `BlockMap` | For recovery rules (no third try of the same source). |
| Versions | `worldVersion`, `snapshotSeq`, `plannedFromLoop` | `ReplanTriggers` | A result is used only if its version is still current (8.5). |

Size: about 1.2 KB. Copying it costs about 2 microseconds on a laptop [est]; it is copied only when a job is posted.

**Config travels with the job (no shared reads).** The worker never reads `TuningShadow`, `QbTuning`, or the live
`RatesTable`: the main thread changes those in its read phase, so a worker read would be a data race and a change
could land mid-plan. Instead each `PlanJob` carries an immutable `PlannerConfig` (every `QbTuning.Planner` value and
the `RatesTable` numbers) next to the snapshot. `PlannerConfig` is rebuilt on the main thread only when a tunable or a
rate changes, and handed over by reference through the `Mailbox` (publication through the Mailbox's sequence write
gives the happens-before order); a plan uses the config it was posted with from start to end. The same rule holds for
the TeleOp advisor, SPOT, and PARK jobs (their tunables in the job), and the shot-surface rebuild already carries its
whole input block (`SHOT-PHYSICS.md` 6.2).

### 4.2 HIVE belief: a fill table, not a count

The up CELL's fill is a probability table `fillPmf[31]` over 0 to 10 POLLEN-equivalents in steps of one third (a
POLLEN is 3 thirds, a NECTAR is 5 thirds, `NECTAR_EQ = 5/3` [VERIFY on a calibrated HIVE]).

- **Start of the match:** our starting up CELL holds 3 staged NECTAR, so the table is all at 15 thirds (5 eq). The
  CELL on the other face starts empty.
- **After our volley:** for each fired ball in physical order, convolve the table with "adds w thirds with chance p,
  else 0", where p comes from the shot's predicted hit chance (8.2). A ball the fire gate never released is not
  counted. Fired-ball count comes from `FireMachine` (S2 edge plus wheel dip).
- **Tip chance for a fill f:** `P_tip(f) = 0` below 7 eq, rising linearly to 1 at 8 eq, and 1 above
  (`TIP_RAMP_LOW_EQ` 7.0, `TIP_THRESHOLD_EQ` 8.0) [VERIFY on a calibrated HIVE; the field calibration says a tossed
  8th POLLEN tips and a tossed 7th does not].
- **Tip seen** (`HiveModel` tip detection: our HIVE's tags show the other CELL up and steady for 0.5 s): the old
  table becomes the spill estimate (4.3), the up side flips, the table resets to all at 0, `ourTips` and
  `allianceTips` count up (ours only if our ball was the last expected one before the tip [est]).
- **No tip by the confirm window** (`TIP_CONFIRM_S` 1.6 s after the last ball's release: flight 0.45, swing 0.6,
  steady check 0.5 [est]): condition the table on "no tip": multiply each bin by `1 - P_tip(f)` and renormalize. This
  is how a missed tip turns into "probably 7 eq, one more ball will do it" (example in 14.2).
- **Partner shots** in AUTO come from `PartnerModel` as scheduled fill events (for example "about 6 eq at about
  8 s, chance 0.6"), added at their time with their chance. In TeleOp the partner's shots are unknown, so
  `unmodeledShooters` is true and the table is used only for display and the TeleOp advisor's rough guess.
- **Mid-tip:** `midTip` is true from the first sign of HIVE motion (tags moving or lost on the up CELL) until the new
  up CELL is steady; no task may shoot and no leg may enter the spill zone during the fall window (G409).

The table costs 31 doubles and at most 4 convolutions per volley (about 0.5 microseconds each [est]).

### 4.3 Ball sources

| Source | Belief | Updated by |
|---|---|---|
| GARDEN (our color, 4 POLLEN at x 1.4, 4.2, 7.0, 9.8, y 1.4: in a line from the corner against the audience wall, Competition Manual TU13 10.3.1, 2.8 in POLLEN touching [est]; inside the tape, x 0 to 23, y 0 to 2, `zone.gardenRed`, Competition Manual TU13 9.3 [MEASURE]) | `gardenSlotP[i]` = chance slot i still holds a ball: starts 1.0 each, or `PARTNER_CLAIM_AVAIL` 0.1 if the partner claims it | Our pickup counts (S2) after `CollectGardenTask`; webcam view on approach (later milestone); time (opponents may take from our GARDEN in TeleOp: no decay in AUTO, G402) |
| FLOWERs on our half: red wall (2.0, 48.0), rear (48.0, 142.0) (FLOWER axes, `flower.redWallAxis` and its half-turn copy, tile-seam placeholders with no manual basis [MEASURE]) | `flowerState` FULL, EMPTIED, UNKNOWN; `flowerP` = chance it still holds 4 | Our pulls; partner claims; an UNKNOWN FLOWER counts 0.7 [est] |
| Spills | Up to 2 clusters: count mean (from the tipped CELL's fill table at the tip), own NECTAR mean (the 3 staged NECTAR in the first spill), center and radius, `readyS` = tip time + fall 1.0 s + settle 1.5 s [VERIFY: film a first tip], fraction on our half | `HiveModel` at each tip; webcam groups refine center and count; our pickups reduce count |
| Seen balls | Up to 4 groups from the webcam (x, y, type, shape, age); opponent NECTAR is never a target (G408) | `Vision` webcam detections (later milestone, `ARCHITECTURE.md` 6.2). Floor position from a 3D ray out of the camera pose at capture time, not a flat-floor table (1 deg of pitch error moves a ball 1.5 in at 27 in but 5.8 in at 57 in); a group is remembered after it leaves view, and re-looked within 30 in. Each group also carries its shape, which picks the pickup move (FTC 8393's path types): a **lane** (balls in a line: drive along it, intake on), a **cluster** (a sweep, as for a spill), or a **single** ball (a join, then `DriveToPose` nose-in), each with the stuck exit and the time box of 6.1 (`CHAMPIONSHIP-CODE.md` 6 and 9.5 P5, priority B) |
| LOADING ZONE NECTAR (TeleOp only) | Count of own NECTAR the human player has entered (one per own TIP, all after 1:00) | Tips counted by `HiveModel`; webcam |

Spill geometry: a spill lands under the CELL that went down, out to about 40 in from the pivot plane with a 6 in
margin (StarterBot values, all [VERIFY]). The first red spill is centered near (59.6, 41.5) and the second near
(59.6, 102.5) [est]; x 59.6 is the red HIVE's axis (`hive.redCenterX`, S/2 - 49.46/4 in [MEASURE]; the pivot plane at
y = S/2 with the pivot 43.95 in up, Competition Manual TU13 9.6). In AUTO only the part with the robot center at
x 62.6 or less is usable (team margin, G402).

### 4.4 Partner model

The partner has no radio link, so the only coordination is what the drive teams agree before the match, entered in
INIT with `AutoSelector` (section 13.4). Presets are data in `PartnerModel`; each answer can be changed one by one.

| Preset | What the partner does | Claims | Lanes (edge set, window) | Park | Fill events in our up CELL |
|---|---|---|---|---|---|
| P0 Unknown | Nothing known | none (every source availability 0.7 [est]) | left corridor 0 to 30 s, cost only | unknown: we take the zone's rear end | none |
| P1 Leave and park | LEAVE and PARK only | none | its start to the zone, 0 to 6 s | audience end of the zone | none |
| P2 Partner shoots first | Fires its 4 pre-loads into our starting up CELL early | none | its start area, 0 to 4 s | audience end | 4 POLLEN at about 2 s, hit chance 0.6 each [est] |
| P3 Partner tips, then a FLOWER | Tips with its pre-loads at about 8 s, then takes the red-wall FLOWER | red-wall FLOWER | left corridor 8 to 14 s | audience end | tip expected at `partnerTipS` 8.0 |
| P4 Partner tips late | Tips at about 19 to 20 s from behind the CELL (the StarterBot's partner-tip routes) | none | rear area 10 to 20 s | rear end | tip at `partnerTipS` 20.0 |
| P5 Partner takes the GARDEN | Takes our GARDEN first | GARDEN | audience wall 0 to 10 s | audience end | none |

The patterns of the StarterBot's partner-timed routes (30 and 31) are both presets (P3 and P4 here) and generic Mode 2
routes M2-30 and M2-31 (15.1), with the partner timing entered as INIT data: `partnerTipS`, the partner lanes,
`partnerParkSpot`, `partnerParkByS`, and `noEighthBallBeforeS` (the time before which our ball that would make the 8th
in a CELL may not be fired). No team is named in code or data. Their timing values stay [VERIFY at each event]: the planner treats every partner claim as a probability, not a promise, and the sim tests
"liar partners" that do not follow their preset (17.3).

## 5. The planning field: nodes, keep-outs, and shot spots

All numbers [est] until `RouteValidator`, `KineticCollision`, and the shovel CAD confirm them, except the field
numbers, which are game-manual values or [MEASURE] defaults from `data/field.json` (Competition Manual TU13 9.2 to 9.9;
`docs/FIELD-MEASURE.md`), cited where used. They are written here at the manual defaults (S = 144 in). Robot
half-width 8.90 in (226 mm shield faces), half-diagonal about 12.6 in.

**Walls.** The team frame's walls are the walls' inside faces (S apart; manual 9.2). The bottom rail face stands
`field.railInset` in from them ([MEASURE]; 0 until measured, since the manual gives one wall plane). A robot part at
rail height touches the rail first, so a pose "on the wall" has its center 8.90 in plus the rail inset out when the
shield's contact face is at rail height [VERIFY with the shield CAD which face touches]. Wall
clearances below (`LEAVE_CLEAR_IN`, the park and hide spots) are measured to the rail face.

### 5.1 Key nodes (red; blue by the half turn)

| Node | Pose (x, y, heading deg) | Use |
|---|---|---|
| S1 Anchor | (58.75, 8.90, -90), front on the audience wall | Start; first-volley spot for the audience CELL (about 44 in from the turret axis to the aim point, 1 deg off axis) |
| S2 Garden side | (35.0, 8.90, -90) | Start (autos draft R1) |
| S3 Red wall rear | (8.90, 128.0, 180) | Start; partner-tip routes |
| S4 Red wall middle | (8.90, 82.0, 180) | Start (StarterBot route 18 and 26 area) |
| A2 | (44.0, 22.0, free) | Audience CELL spot, 24 deg off its axis, about 38 in from the robot center (the turret axis moves it by up to 3.9 in with the heading) |
| LA0 to LA1 | (30.0, 20.0) to (56.0, 20.0), heading 0 | Shoot-on-the-move lane for the audience CELL. It fires only from x 42.5 on, where the turret axis is inside the 30 deg team cone (at LA0 it is 43 deg off axis, inside only the 70 deg hard limit); at LA1 it is 37 in and 12 deg off axis |
| GL | (30.0, 9.4, 180) | GARDEN line-up: left side on the audience wall, facing the red wall |
| GP | (9.4, 9.4, 180) | GARDEN pick end (corner, drive stall) |
| FWpre, FWdock | (24.71, 48.0, 180), (12.90, 48.0, 180) | Red-wall FLOWER pre-dock and nose-in dock (derivation below the table) |
| FRpre, FRdock | (48.0, 119.29, 90), (48.0, 131.10, 90) | Rear FLOWER pre-dock and nose-in dock; FRdock is also a rear CELL spot (about 41 in, 16 deg off axis) |
| R2 | (60.0, 126.0, 90) | Rear CELL spot (about 35 in, 1 deg off axis; the spot nearest the 30 in low end of the envelope, 5.3) |
| C1, C2, C3 | (25.5, 24.0), (25.5, 72.0), (25.5, 108.0) | Left corridor between the red-wall FLOWER and the HIVE keep-outs |
| T1 | (44.0, 108.0) | Above the HIVE, toward the rear spots |
| SPa | (50.0, 26.0) | Access to the first (audience) spill |
| SPr | (48.0, 108.0) | Access to a rear spill |
| Plow, Pmid, Phigh | (12.7, 94.1, 0), (12.7, 108.0, 0), (12.7, 121.9, 0) | Park spots: 6.5 in into the LOADING ZONE along y at either end, or centered; 3.8 in off the red wall (less the rail inset). Zone: `zone.loadingRed`, x 0 to 11.0 (Competition Manual TU13 9.3, FAC 3.4), y 96.5 to 119.5 (the 23 in zone centered on TILE A5, EFG 8.3) [MEASURE]. PARK needs the robot at least partly in the zone, so either edge gives over 7 in of overlap in x |
| H | (12.7, 132.6, 0) | Hide spot above the zone, 2.50 in off the rear wall (less the rail inset) (Mode 2 HIDE twins) |

**FLOWER dock poses, from the FLOWER numbers in `data/field.json`.** [WAIT SHOVEL-SPEC-v2: these poses use the v1 docking stop; shovel
v2 (`ARCHITECTURE.md` 10.2) sets its own dock stop, and the poses are then recomputed by the same method from the
same FLOWER numbers.] The v1 shovel's docking stop is the hinge knuckles' front at robot
x 226.0 mm, the shield plane (`proposal/h/flower-alt/gravity-ramp-shovel.md` 3.1); docked, the knuckles sit on the
base plate's field edge, a distance D from the FLOWER axis at knuckle height. The manual gives no base plate size, so
D is [MEASURE on a real FLOWER] (with the other FLOWER items; not yet a `data/field.json` key); until then the table uses D = 2.0 in (half the 4 in top
opening, Competition Manual TU13 9.7) [est]. So the docked footprint center is D + 226 mm (10.90 in at the default)
from the axis along the wall normal: x 2.0 + 10.90 = 12.90 for the red-wall FLOWER and y 142.0 - 10.90 = 131.10 for
the rear one, square to the wall and centered on the axis (y 48.0, x 48.0; the axes are [MEASURE]). The real dock depth is set by contact with the stop, so
`DockController` ends on the stall plus the front wall reading, and these poses are the targets the reading is
checked against. The pre-dock is 300 mm (11.81 in) farther out (`PORT-MAP.md` LINE_UP, [est]); `DockController`
then creeps the last 80 mm (6.4). The base-plate height (`flower.basePlateTop`, about 0.4 in, manual 9.7)
changes the shovel's insert height, not these poses [MEASURE on a real FLOWER].

Center-line check: with the robot square to the field its edge reaches x + 8.90, so S1 and R2 are legal (edges at
67.65 and 68.9; the center line is x = S/2, 72 at the manual default [MEASURE with `field.size`]). Turning in place
sweeps the half-diagonal (x + 12.6), so no leg may turn while its center is past x 58.9 in AUTO; legs from S1 and R2 slide or drive away first, then turn. `LegLibraryTest` checks the swept shape.

### 5.2 Keep-outs

| Keep-out | Shape (red) | When |
|---|---|---|
| HIVE frame | x 47.27 to 96.73, y 52.52 to 91.48 (the 49.46 x 38.95 in frame centered on the field, Competition Manual TU13 9.6; [MEASURE] on our field), inflated by the robot's swept radius | Always. The under-HIVE lane stays off: the lowest point of the HIVE is 30.6 in up (TU01) and its legs stand inside the frame. A side entry between the legs is not checked and not planned |
| FLOWER plates and brackets | No manual size: [MEASURE] on a real FLOWER (`docs/FIELD-MEASURE.md`). Until then a 4.0 in radius about each FLOWER axis (half the 8 in `flower.bracketAlongWall` default) plus the wall bracket, 8 in along the wall at the wall-sensor heights | Always, except the final dock move into that FLOWER |
| Center line (G402) | Every swept robot point at x 71.5 or less (center line S/2 = 72 at the default, 0.5 in team margin) | AUTO |
| Spill fall zone (G409) | Circle of 40 in reach plus 6 in under the tipping CELL | From the tip start for `SPILL_FALL_S` 1.0 s |
| Partner lanes | Edge sets from `PartnerModel` | Inside their time windows (cost, or blocked for a "hard" claim) |
| Ball rows | GARDEN row, unpicked FLOWER bottoms | Soft cost on legs that are not collecting there (do not plow balls away) |

The static keep-outs live in `kinetic.project.json` (authored from `data/field.json` numbers, never from the field CAD), so the
Auto Builder shows the same ones. The time-windowed ones live in `BlockMap` (BUILD, request G31); a live re-plan
adds the partner as a `KineticKeepOut.circle` (10.2).

### 5.3 Shot spots

A shot spot is any pose from which the shot surface says the up CELL is inside the envelope: horizontal range 30 to
72 in from the launch point, within the 30 deg team cone of the CELL axis (70 deg hard limit), and the CELL opening
facing the robot (the opening faces away from the pivot plane, so the audience CELL is shot from the audience side
and the rear CELL from the rear side). `ShotSpotChooser` keeps a fixed list per CELL (S1, A2, the LA lane for the
audience CELL; FRdock, R2, and a rear lane for the rear CELL) and refreshes each spot's hit chance from the shot
surface when the surface is swapped in.

Ranges and angles in 5.1 are from the turret axis (robot x -100 mm, behind the footprint center; `CONFIG-GEN.md` 9.2) to
the up CELL's aim point, the opening center 15.4 in out from the pivot plane (`hive.aimOut` [MEASURE]) on the red
HIVE's axis: audience (59.64, 56.6), rear (59.64, 87.4) (`SHOT-PHYSICS.md` 7.1; `hive.redCenterX` and the pivot plane
y = S/2 at the manual defaults). The release point sits at most about 1 in farther along the shot than the turret axis
(`SHOT-PHYSICS.md` 5.5, u up to 23.5 mm), so these ranges hold to about 1 in; R2, at about 34 in from the release
point, is the spot nearest the 30 in low end of the envelope [est].

## 6. The task set

### 6.1 Summary

| Kind | Parameters | Preconditions (hard) | Asks the superstructure | Ends when (success) | Fails or aborts when | Timeout |
|---|---|---|---|---|---|---|
| SHOOT | target CELL, spot or lane, `n` balls (1 to held), `holdAfterTip` | held at least 1; shooter, turret zero, and Limelight fix OK (or the camera-relative rule); target CELL up and not mid-tip, or a planned WAIT; not G403 or G404 | SCORE with a ball limit `n` | `n` balls fired, or the queue is empty | fire gate refuses for `SHOT_REFUSE_S` 1.0 s for the same reason; the CELL tips mid-volley (remaining balls held) | `n x cadence + 1.5 s` |
| COLLECT GARDEN | slots to take (up to 4 minus held) | held below 4; our GARDEN has an expected ball; intake OK | COLLECT with a count limit | count reached, or the corner routine ends | stall without pickups twice | 4.0 s from line-up |
| COLLECT SPILL | cluster, count limit | spill `readyS` passed; cluster on our half in AUTO; intake OK | COLLECT | count reached | 2 sweeps with no pickup | 5.0 s |
| COLLECT SEEN | ball group | webcam on; group age under 1.0 s; own color or POLLEN | COLLECT | ball taken | ball lost from view for 0.5 s | 3.0 s |
| COLLECT LOADING ZONE | count | TeleOp only (the advisor scores it; it runs as a `CollectSeenTask` on the zone); own NECTAR in the zone | COLLECT | count reached | none in view | 3.0 s |
| FLOWER_PULL | which FLOWER | held is 0 (G407: the robot plus the 4 FLOWER POLLEN must be 4 or fewer); FLOWER expected full; not in the last 60 s plus margin; shovel and lift OK; webcam (if running) does not see NECTAR in the stack | FLOWER (dock, insert, drain, retract) | S2 counts 4, or drain time ends with the stack empty | dock not seated in 1.0 s; webcam NECTAR abort; stack does not start after the recovery creep | 5.0 s from pre-dock |
| WAIT_FOR_TIP | CELL, give-up time | camera OK | HOLD (aim tracking, pre-spin) | the CELL is seen up and steady (camera decides, never the clock) | give-up time | give-up time |
| PARK | spot | lift able to go down | PARK (lift down first, shovel stowed) | inside the spot tolerance (1.5 in, 4 deg) and still | none: PARK is never given up; it re-targets the next free spot | until the end of AUTO |
| RELOCALIZE | wall pair or tag view | pose not trusted | HOLD | pose trusted again | 1.5 s | 1.5 s |
| HIDE (Mode 2) | spot H | as PARK | as PARK | as PARK | as PARK | as PARK |
| FLOWER_NECTAR | FLOWER, and the plan from `EndgameAdvisor` (17.4) | `FLOWER_LOB_ENABLED` (true by default since 2026-12-12) and the lob bench gate recorded (`ARCHITECTURE.md` 9.5); TeleOp, 60 s or less remain plus 1.0 s; the interlocks and gates of the endgame FLOWER planner (17.4) | SCORE (lob) | the plan's lobs are fired | a G14 check fails before a lob; G3 turns the lob off | LEAVE BY (the planner's G2) |

LEAVE is not a task: every sequence must end off every wall (`LEAVE_CLEAR_IN` 2.0 in), and every park and hide spot
meets it. Moves are not tasks either: each task owns the move to its start pose (a `MoveTask` inside its tree).

**Three exits on every move and every task** (`CHAMPIONSHIP-CODE.md` 9.5 P3, priority A; FTC 8393's waypoints):
(1) arrived, meaning inside its tolerance for `ARRIVE_HOLD_S` 0.10 s [TUNE]; (2) its time box; (3) stuck (section 9:
the absolute stall rule or the ratio rule). The exit that ended it goes into `Auto/TaskOutcome` and the log; a
follower that can end only on time is not allowed.

**Time box from the budget** (P4, priority A): a task's timeout is `min(cap, latestStart - now - T_after)`, where
`cap` is the Timeout column above, `latestStart` is `ParkGuard`'s (12.1), and `T_after` is the p90 time of the plan's
remaining steps before the park (0 for the task just before PARK). PARK itself is never given up while the robot
can still get at least partly into the zone by 29.7 s (PARK needs only part of the robot in the zone). Only when even
that is out of reach (for example after a late bump far from the zone) does the robot stop where LEAVE is legal (off
every wall by `LEAVE_CLEAR_IN`, on our half) instead of ending against a wall; 12.2 still powers everything down by
29.7 s.

### 6.2 SHOOT details

- **Pre-loads are a SHOOT from the start pose** with no move. The planner chooses `n` (3 or 4 for the first tip;
  14.1).
- **Lanes:** a SHOOT may be a lane (shoot on the move). The leg is marked `shootOnMove`, the drive is capped at the
  tuned moving-shot limits (start 0.5 m/s and 60 deg/s [est], `ARCHITECTURE.md` 9.4), and the fire gate is the
  trigger. A lane SHOOT ends at the lane end even if balls remain; the remaining balls stay held.
- **Volley pause (`holdAfterTip`):** after each fired ball the task asks `VolleyModel` for the chance that the CELL is
  already tipping. Once it is at least `TIP_PAUSE_P` 0.8 [TUNE], the task pauses firing for up to `TIP_CONFIRM_S`
  1.6 s; the fire gate reports `TIP_PENDING` (a new fire reason, section 24). If the tip is seen, the task ends with
  the rest held (the new up CELL faces the other way); if not, the table is conditioned and firing resumes. This
  stops extra balls landing in a CELL that is already going down. Default ON in AUTO, OFF in TeleOp (unknown partner
  shots) [TUNE].
- **Order:** the volley fires in the physical queue order (single-file indexer). NECTAR-first is a collecting
  preference, not a firing choice.

### 6.3 COLLECT GARDEN: the corner routine

From GL the robot drives -x along the audience wall with its left side on the wall, intake on, the last 12 in at
0.15 m/s, until the drive stalls in the corner (under 2 in/s for 0.2 s, StarterBot rule); the full-width mouth and
the left corner pocket sweep the row of 4 [VERIFY on the bench: all 4 including the corner ball]. Dwell 0.5 s, then
back out 6 in straight (never sideways across the row). The intake stops at 4 held (G407) and the visor closes; the
task counts by S2. Duration about 2.9 s from GL [est].

### 6.4 FLOWER_PULL details (shovel v2, pending SHOVEL-SPEC-v2)

The shovel is being redesigned (the user, 2026-12-13): a full-robot-width shovel on front-corner pivots, used only on
FLOWERs, never as a floor scoop (`ARCHITECTURE.md` 10.2). The task keeps its shape and its rules; every mechanism
number waits for `SHOVEL-SPEC-v2.md`:
1. From the pre-dock pose, `ShovelMachine` DEPLOY on the way in; `DockController` drives the last stretch onto the dock
   stop at a slow speed, inside lateral and yaw tolerances [all WAIT SHOVEL-SPEC-v2]. The front wall sensor is the
   depth check, and the drive stall plus the wall reading confirm the seat and give a contact anchor (fusion,
   `ARCHITECTURE.md` 8.1).
2. INSERT and DRAIN through the v2 poses: the balls run down the shovel to the roller and are counted by S2 (S1 types
   them) [poses and drain timing: WAIT SHOVEL-SPEC-v2].
3. RETRACT, then back out.
4. The no-start recovery ladder and its timeouts [WAIT SHOVEL-SPEC-v2].

Until the spec lands, `TimingModel` keeps the v1 estimate (3.1 s from the pre-dock, p90 3.5 s, 8.6) as a marked
placeholder, so the planner's FLOWER values stay comparable; the v2 bench test (OPEN-ITEMS TEST-02, redone) replaces
it. The FLOWER facts below hold for any shovel; the v1 blade values (the 80 mm creep at 0.2 to 0.25 m/s, the +/-10 mm
and +/-2 deg window, the 10 deg drain tilt tunable 4 to 16 deg, `DRAIN_TILT_MAX_DEG`, the 90 mm blade) are retired.

The v1 sequence, kept for reference until the v2 spec replaces it: from the pre-dock pose: `ShovelMachine` DEPLOY (blade level, visor closed) on the way in; `DockController` drives the
last 80 mm nose-in at 0.2 to 0.25 m/s onto the frame-mounted stop (lateral +/-10 mm, yaw +/-2 deg); the front wall
sensor is the depth check; the drive stall plus the wall reading confirm the seat and give a contact anchor (fusion,
`ARCHITECTURE.md` 8.1). Then tilt (about 10 deg, tunable 4 to 16 deg but never past `DRAIN_TILT_MAX_DEG`), drain
(balls roll about 0.35 s each, all 4 in 1.3 to 2.0 s), retract, and back out 6 in. If the stack does not start within
0.8 s: one 6 mm back-creep, then a 1 deg extra tilt (capped at `DRAIN_TILT_MAX_DEG`, so it adds nothing when the
drain tilt is already at the cap), then FAIL. Total about 3.1 s (2.7 to 3.5) from pre-dock [est, bench test pending].

What a real FLOWER can change for this task: the tilt limit is either the middle ring (where it first touches ball 1)
or the wall bracket (where a stack leaning toward the wall first touches it). The manual gives neither angle, so both
are measured at the bench on a real FLOWER [MEASURE bench], together with whether the base plate rests on the tile
(`flower.basePlateTop`). So the recovery's
extra tilt never goes past `DRAIN_TILT_MAX_DEG`, set at the bench from the bracket check: start 10 deg, a conservative
start until the contact angles are measured; raise it toward 11 only if the bench shows room [VERIFY bench]. The stack
may start at a smaller tilt than the eval thought (6.7 to 12.9 deg frictionless), so the
0.8 s no-start window stays but may shrink after the bench test [TUNE]. Ball 1 can sit off center (how far is
[MEASURE] on a real FLOWER); the 90 mm v1 blade caught it only within the +/-10 mm lateral window; the v2 shovel spans the robot's
width [WAIT SHOVEL-SPEC-v2].

**Rules this task enforces:** empty robot only (TU13 CONTROL is transitive, so all 4 FLOWER POLLEN count, G407);
never in the last 60 s plus margin, because a FLOWER may hold NECTAR then and emptying it could force NECTAR out of
the middle ring (G418; the last-60 s ban stays until QA-05); webcam NECTAR abort; no dither that shakes the FLOWER
(G418 example). The pull itself is legal (the user, 2026-12-12, QA-01 settled).

### 6.5 WAIT_FOR_TIP, PARK, RELOCALIZE

- **WAIT_FOR_TIP** holds at a shot spot with the flywheel pre-spun and the turret on the CELL that is expected to
  come up. Its give-up time is computed so the rest of the plan and the park still fit.
- **PARK** puts the lift down first (`LiftMachine` DOWN; acceleration caps use the lift-up cap until the lift
  reads down), stows the shovel, drives to the spot, and holds it. If the spot is occupied (drive stall or a wall
  sensor reading shorter than predicted), it re-targets the next free spot in the zone. The TeleOp forced park
  (12.3) runs the same `ParkTask` tree.
- **RELOCALIZE** is chosen only when the pose is not trusted and a shot or a dock needs it: it holds still facing two
  walls inside the clean wall-sensor range (about 253 mm), or turns the turret to see our HIVE's tags, until fusion
  accepts a correction.

## 7. How a task is valued

### 7.1 The score of a sequence

For a candidate sequence S of up to `MAX_DEPTH` 3 tasks from the snapshot state s0, with an automatic PARK appended
at the leaf:

```
J(S) = EP(S) + Phi(s_end) + rho * T_free(s_end) - Risk(S) + commit_bonus(S)

EP(S)       = sum over tasks of expected points realized in AUTO
              (20 x tip chance, plus 5 x P_park and 3 x P_leave at the leaf,
               plus SWARM_INSURANCE_PTS x P_park when the partner has no AUTO PARK)
Phi(s)      = kappa_bank * 2.5 * E[fill of our up CELL in POLLEN-eq]           (banked toward a later tip)
            + sum over held balls of kappa_hold * 2.5 * w(ball) * p_hit(ball)  (carried into TeleOp)
T_free(s)   = autoEndS - t_end - p90(T_park from the end pose) - PARK_MARGIN_S
Risk(S)     = sum over legs  [ P_G402(leg) * 20 + P_conflict(leg) * C_conflict ]
            + sum over tasks [ P_foul(task) * foul points ]
commit_bonus = COMMIT_BONUS_PTS if the first task equals the task the last plan predicted, else 0
```

- `w(ball)` = 1 for POLLEN, 5/3 for NECTAR. 2.5 points per POLLEN-equivalent = 20 points per 8 eq.
- `kappa_bank` 0.85 and `kappa_hold` 0.7 [est, TUNE in the Monte Carlo]: the chance a banked eq or a held ball
  turns into tip points later.
- `rho` 1.0 point per second [est, TUNE]: what a free second of AUTO is worth to the tasks past the horizon. It makes
  a short sequence and a long sequence with the same points compare fairly.
- **Hard rule, not a score term:** if `T_free < 0` at any node, the node is pruned (it cannot park in time). If
  every child of the root is pruned, the plan is PARK now.
- When a tip happens inside the sequence, its 20 points enter `EP` and the fill resets, so `Phi` drops by the banked
  part: completing a tip is always worth more than leaving 8 eq banked (20 against 17 at `kappa_bank` 0.85).

### 7.2 Expected points of a volley (`VolleyModel`)

For `n` balls with weights `w_i` (thirds) and hit chances `p_i` fired at a CELL with fill table `f`:

```
for each outcome o in {hit, miss}^n                       (at most 16)
    P(o) = product of p_i or (1 - p_i)
    L(o) = sum of w_i over hits
    tipChance += P(o) * sum_f fillPmf[f] * P_tip(f + L(o))
EP_tip = 20 * tipChance
new fill table = (fill convolved with landed) conditioned on "no tip", weight (1 - tipChance)
                 plus a reset table (all at 0) with weight tipChance, on the other CELL
```

Known answers (`VolleyModelTest`), POLLEN hit chance 0.85, NECTAR 0.80, ramp 7 to 8 eq:

| Case | Tip chance |
|---|---|
| First CELL (5 eq staged), 3 POLLEN | 0.614 |
| First CELL, 4 POLLEN | 0.890 |
| Empty CELL, 4 POLLEN banked, then 4 more POLLEN | 0.273 |
| Empty CELL, 4 POLLEN banked, then 3 own NECTAR and 1 POLLEN | 0.719 |
| Empty CELL, 4 POLLEN banked, then 3 own NECTAR | 0.523 |

The table shows why the planner chases own NECTAR from the first spill for TIP 2: the same 8 balls are worth 0.27 of
a tip as POLLEN and 0.72 with 3 NECTAR among them. These numbers move a lot with the real threshold and hit rates,
which is why both are [VERIFY] and live in `data/measured.json`.

### 7.3 Success chances (`RatesTable`)

Starting values [est]; the team replaces them from logged practice (`ShotRecord`, task outcomes) by editing
`data/measured.json`. Nothing is learned inside a match (replay must be exact).

| Rate | Start value | Indexed by |
|---|---|---|
| Hit chance, standing | POLLEN 0.85, NECTAR 0.80 | ball type x range band (30 to 42, 42 to 56, 56 to 72 in) x cone (team, wide) |
| Hit chance, on the move | standing x 0.90 | speed band |
| Hit chance, camera-relative aim | standing x 0.85 | |
| GARDEN slot pickup | 0.95, 0.95, 0.95, corner 0.85 | slot |
| FLOWER drain, all 4 | 0.90 (else 2 expected) | FLOWER |
| Spill pickup per ball | 0.75 with webcam groups, 0.50 by sweep | webcam on or off |
| Seen ball pickup | 0.80 | |
| Dock seated first try | 0.90 | |
| Park inside the zone | logistic in the time slack, 0.5 at 0 s slack, 0.99 at 1.5 s | slack |
| LEAVE | 0.99 (every end pose is off the walls) | |

### 7.4 Risk, partner interference, and availability

- **G402 crossing:** legs are built with the 0.5 in margin, so the chance is small but not zero after a bump:
  `P_G402 = 0` for a swept margin of 2 in or more, rising linearly to 0.2 at 0.5 in [est].
- **Partner conflict:** a leg whose time window overlaps a partner lane's window gets
  `P_conflict` = overlap fraction x 0.5 [est] and `C_conflict` = 2 s x `rho` + 10% of the value of the task the leg
  leads to. A "hard" lane (the partner said it will be there) blocks the edge instead.
- **Source availability:** a claimed source has availability `PARTNER_CLAIM_AVAIL` 0.1 before its claim time ends
  and 0 after (assumed emptied); an unclaimed source 1.0; unknown partner 0.7. Expected pickups are multiplied by it.
- **Fouls:** each task carries a small foul chance from the game manual (for example a FLOWER_PULL near an opponent
  FLOWER in TeleOp, or a spill pickup near the center line), times the foul's points (5 MINOR, 20 MAJOR).

### 7.5 Values by game stage (kept as config)

| Use of a ball | Points |
|---|---|
| POLLEN into the starting up CELL in AUTO | about 6.7 (20 / 3) |
| POLLEN toward a later tip | 2.5 |
| Own NECTAR toward a later tip | about 4.2 |
| Any ball left in the final up CELL at 0:00 | 2 (TeleOp end only) |
| Own GARDEN ball | 1 (never a planner goal: always worth less than a HIVE ball) |

These are the meaning of the equations above, not extra terms: the tip model and `Phi` produce them.

## 8. How the next task is chosen

### 8.1 Candidate generation (`TaskMenu`)

At each search node, `TaskMenu` lists at most `MAX_CANDIDATES` tasks (default 6; 8 only after the hub check in 8.3), in this fixed order (which is also the tie
order):

1. SHOOT at the up CELL from the best 2 spots or lanes by `ShotSpotChooser` (each with `n` = held and, if the fill
   table says fewer will likely tip, the smallest `n` with tip chance at least 0.85 [TUNE]).
2. FLOWER_PULL at each of our FLOWERs that is expected full (only if held is 0).
3. COLLECT GARDEN (if any slot is expected and held is below 4).
4. COLLECT SPILL for each ready cluster on our half.
5. COLLECT SEEN for the best seen group (webcam).
6. WAIT_FOR_TIP at a spot for the other CELL (only if a partner tip is expected in the window, or our own tip is
   pending).
7. RELOCALIZE (only if the pose is not trusted and a candidate above needs it).
8. PARK (always present).

Tasks the health mask forbids, tasks the INIT off-switches forbid, and tasks whose preconditions fail are not listed.
FLOWER_PULL is listed only when `FLOWER_PULL_ENABLED` is true (19; true by default since 2026-12-12) and the shovel
bench gate is recorded. With 6 candidates, the list is cut in this order after the first 6 that pass.

### 8.2 The search (`HorizonSearch`)

- **Depth-first over a preallocated node pool** (`MAX_NODES` 600), depth `MAX_DEPTH` 3, children in menu order.
- **Chance splits:** when a task's tip chance is between 0.1 and 0.9, the node splits into "tipped" and "not
  tipped" children, scored separately and combined by their chances (an expectimax step). At most
  `MAX_CHANCE_SPLITS` 1 per sequence by default (2 only after the hub check in 8.3); beyond that the expected fill
  table is used.
- **Node state** (`NodeState`, fixed fields): time, pose node, held queue, fill table (31 doubles), up side, source
  beliefs, lift state, and the running `EP`. `TaskScorer.apply(node, task, child)` fills the child in place.
- **Pruning:** a child with `T_free < 0` is dropped (8.4). A child whose upper bound cannot beat the best complete
  sequence found so far is skipped (branch and bound). The bound is never below the true best completion: its `EP`,
  plus 20 for every tip still reachable in the time left, plus the largest possible `Phi` (a full CELL and 4 held
  NECTAR), plus `rho * T_free`. So pruning changes only the node count, never the answer (`HorizonSearchTest` checks
  this against the unpruned search).
- **Choice:** the sequence with the highest `J`; ties within 0.01 points go to the earlier menu order, then the
  lower task id. Never hash order.
- **Output:** `PlanResult` holds the chosen first task with its parameters, the whole best sequence (for the
  preview), the top 3 first tasks with their `J` (for `Auto/Candidates`), the predicted end state of the first task,
  the node count, the compute time, the snapshot sequence number, and the `worldVersion` it was planned for.

### 8.3 Size and budget

**The one plan budget (2026-12-11; the same numbers in `ARCHITECTURE.md` 11.2 and `TEST-PLAN.md` 3.5 and 3.7).**
The levers are **on by default**: `MAX_CANDIDATES` 6, `MAX_DEPTH` 3, `MAX_CHANCE_SPLITS` 1. The worst case is then
6 x 6 x 6 x 2 = 432 leaf sequences, and at most 12 + 72 + 432 = 516 nodes, so the node pool is 600. Each
`TaskScorer.apply` is table lookups plus at most one 16-outcome enumeration over 31 bins (about 500 multiply-adds),
so a worst plan is about 0.3 M multiply-adds [est]. The laptop limit is derived from the hub budget: 100 ms / F,
with F = 10 until FieldLab measures the hub factor (the top of the 5 to 10 range on purpose; the loop budgets of
`TEST-PLAN.md` 3.2 use F = 8), so 10 ms p95. The wider search (8 candidates, 2 splits: 2,048
leaves, 2,500 nodes) is turned on only if `QbHubBenchmark` shows its p95 under 100 ms at the measured F with the full
loop running; then all three files change together.

| Measure | Target | Gate |
|---|---|---|
| Nodes per plan | 600 or fewer, leaf sequences 432 or fewer (exact count) | `PlannerBudgetTest` and `OpCountTest`, hard, the same cap |
| Allocation per plan | 0 bytes after warm-up (node pool, buffers preallocated) | `PlannerAllocTest`, hard (a GC pause on the worker also pauses the main thread) |
| Laptop time per plan | p95 100 ms / F (10 ms at F = 10) [est] | `CpuBudgetTest`, 3x margin in CI |
| Hub time per plan | p95 100 ms or less, and any plan over 150 ms counts as late (it meets `PLAN_TIMEOUT_MS` and the fallback runs) [est, MEASURE with `QbHubBenchmark` with the full loop running] | strict on the hub; **the same numbers in `ARCHITECTURE.md` 5.2 and `TEST-PLAN.md` 3.7** |
| Main-thread cost (executor, guard, triggers, snapshot copy at post) | 0.2 ms p95 on the hub [est] | inside the Intent budget of `ARCHITECTURE.md` 5.7 |

If the hub still misses 100 ms with the default levers, the next levers are, in order: depth 2 after 20 s of AUTO,
then `MAX_CANDIDATES` 5.

### 8.4 Time guard inside the search

Every node checks `t + p90(T_park from its pose) + PARK_MARGIN_S <= autoEndS - END_STOP_MARGIN_S`, using the p90
times from `TimingModel` (8.6). The executor applies the same budget to the running task as its time box (6.1). A task that cannot be cut short with value (FLOWER_PULL, a SHOOT whose next ball
completes a tip) is checked at its full p90 duration; a task that can be cut with value (COLLECT, a SHOOT that only
banks) is checked at its minimum useful duration and then cut by `ParkGuard`.

### 8.5 When plans are made and used

- **Predictive posting:** when a task starts, the executor posts a `PlanJob` built from the task's predicted end
  state (`TaskScorer.predictEnd`), so the next decision is ready when the task ends.
- **At task end** the executor uses the newest `PlanResult` if (1) its `worldVersion` matches, or the only
  difference is the task's own normal end, (2) the live pose is within `STALE_POSE_IN` 4 in of the pose it planned
  from (the **predicted end pose** of the task, not the pose when the job was posted; `ARCHITECTURE.md` 5.2), (3) the
  held count and up side match, and (4) the time is within 0.5 s of the prediction. Otherwise it posts a fresh job at
  once.
- **No result in `PLAN_TIMEOUT_MS` 150 ms after a task ends,** or the worker threw: `PlannerFallback` (8.7). While
  waiting, the robot keeps its safe defaults (flywheel pre-spin if balls are held, turret tracking, drive holding
  its pose), so a wait never wastes motion state.
- **Commitment:** the predicted next task gets `COMMIT_BONUS_PTS` 0.5 [TUNE] so two nearly equal plans do not
  flip-flop between re-plans.
- **Determinism:** the decision "use result, re-post, or fall back" reads only logged inputs (the loop clock, the
  Mailbox copy, the snapshot sequence), so replay makes the same choice at the same loop (`ARCHITECTURE.md` 5.2).

### 8.6 Timing model (`TimingModel`)

Starting values [est]; the team updates them from logs (actual over predicted, per task kind) in
`data/measured.json`. Mean times score the sequence; p90 times (mean x `TIME_P90_FACTOR` 1.15 until logs give a
real spread) guard the deadline.

| Item | Value | Source |
|---|---|---|
| Drive cruise | 1.4 m/s (55 in/s) | autos draft; 312 rpm free 1.70 m/s |
| Acceleration and braking | 0.328 g lift down (about 127 in/s^2), 0.284 g lift up (about 110 in/s^2) | user decision U-6; AUTO use is open decision 8 of `ARCHITECTURE.md` |
| Turn rate | 180 deg/s | autos draft |
| Leg time | from `LegTable` (two tables: lift down, lift up), built by `KineticTrajectoryGenerator` with these limits | 10.1 |
| Settle at a spot | 0.15 s | autos draft |
| Flywheel spin-up | 0.5 s, hidden by pre-spin on the leg | [VERIFY: rerun at the 16T:24T belt] |
| Cadence | 0.35 s per POLLEN, 0.50 s per NECTAR | concept H gate estimate |
| Flight | 0.45 s | autos draft |
| Tip confirm after the tipping ball's release | 1.6 s | 4.2 |
| GARDEN corner routine from GL | 2.9 s | 6.3 |
| FLOWER_PULL from pre-dock | 3.1 s (p90 3.5) | v1 shovel evaluation; placeholder [WAIT SHOVEL-SPEC-v2] |
| Spill ready after the tip | 2.5 s (fall 1.0, settle 1.5) | [VERIFY: film a tip] |
| Spill pickup | 0.6 s per ball plus the path | autos draft |
| Lift move | 0.5 s, only under 0.3 m/s | concept H |
| Turret zero repair or re-home | 0 s for the arithmetic repair (a jump while still). The re-home (decision A5) starts only once no volley runs and no shot is pending; with a trusted last angle: `abs(angle - (-200 deg) - 20 deg) / 120 deg/s + 1.0 s + 0.35 s detect + 0.75 s back-off` (about 5 s worst, from the +190 deg soft limit); with no known angle, about 21 s worst (up to 403 deg at 20 deg/s plus 1.1 s). SHOOT leaves the menu until it ends | `ARCHITECTURE.md` 7.3 |
| Park settle | 0.3 s | StarterBot |

### 8.7 Fallback (`PlannerFallback`)

A pure function of the snapshot, in this order:

1. If held is at least 1 and a shot spot for the up CELL is within 1.5 s with a hit chance of 0.6 or more: SHOOT
   there with all held balls. If no spot is that close but the deadline allows the trip, SHOOT from the closest
   spot instead (6328's return to the closest shot spot, `CHAMPIONSHIP-CODE.md` 9.5 P6).
2. If the INIT pick named a Mode 2 reference route, the next not-done step of that route whose preconditions hold.
3. If held is below 4 and the GARDEN or a ready spill on our half is within 2.0 s and the deadline allows: COLLECT
   there.
4. PARK.

Two fallbacks in a row, or two worker exceptions in one AUTO, latch "fallback only" for the rest of the period and
raise an alert; the match keeps scoring by rules.

## 9. Re-plan triggers (`ReplanTriggers`)

Each trigger bumps `worldVersion` and posts a job, at most once per `REPLAN_MIN_INTERVAL_S` 0.25 s, except the
deadline trigger, which never waits.

| Trigger | Detected by | Notes |
|---|---|---|
| Task ended (success, fail, or abort) | `TaskExecutor` | Normal case; usually the predicted plan is used (8.5). |
| Missed pickup | COLLECT ended with fewer balls than 70% of expected | Source belief lowered first. |
| Missed tip | No tip by `TIP_CONFIRM_S` after a volley with tip chance at least 0.5 | Fill table conditioned on "no tip" first. |
| Tip seen (ours or the partner's) | `HiveModel` | Up side flips; spill cluster created. |
| Blocked path | Either rule, mid-leg only (not in the first 0.3 s of a leg or inside the finishing move): (1) absolute stall, commanded over 6 in/s but measured under 2 in/s for `STALL_S` 0.3 s; (2) ratio, measured over planned speed at or under `BLOCK_RATIO` 0.45 for `BLOCK_RATIO_S` 0.15 s while the planned speed is at least 8 in/s (1678's AUTO detector, `CHAMPIONSHIP-CODE.md` 5.8 and 9.5 P1, priority A); or a wall sensor reading much shorter than predicted in the travel direction | `BlockMap` marks the edge blocked for `BLOCK_HOLD_S` 3.0 s. The ratio rule catches a partial block (a partner leaning on us) that never drops under 2 in/s. |
| Beached (on a ball) | IMU tilt over `BEACHED_TILT_DEG` 3 deg for 0.1 s, read in an IMU burst that collect legs and spill sweeps turn on (the burst and `TILTED` state of `LOCALIZATION.md` 6.5, `TiltWatch`, takeaway L3) (6328's escape, `CHAMPIONSHIP-CODE.md` 6 and 9.5 P2, priority A) | The leg is overridden: drive downhill (along the tilt's fall line) at 0.4 to 1.0 of the leg's speed cap, more for more tilt, until level for 0.2 s; then a `BEACHED` event and a re-plan from the live pose. Pose trust drops while tilted (`TILTED`). If the IMU is silent, the state is "tilt unknown", never "level". |
| Bump or pose jump | Fusion correction over `POSE_JUMP_IN` 3 in, or follower error over 4 in | Re-plan from the live pose. |

**Velocity-seeded re-plans** (research takeaways D12 and P11, priority B): every re-plan in mid-leg (a bump, a blocked
path, a detour) starts the new road from the pose predicted one planner deadline ahead, and its first Bezier handle is
`P0 + v T / 3` from the Pinpoint's measured velocity, capped at a third of the leg and aimed at the goal when the robot
is nearly still (10.2), so the robot carries on with its motion instead of turning sharply. The angle between the
robot's motion and the new road's start direction is logged at every re-plan (`Auto/ReplanTurnDeg`).
| Shot refused too long | Fire gate refuses one reason for `SHOT_REFUSE_S` 1.0 s | Aim reasons: try another spot; HIVE_TIPPING: wait; device reasons: the health mask drops SHOOT. |
| Device fault | `DegradedModes` mask changed | Tasks that need the device leave the menu. |
| New webcam group | A new own-color or POLLEN group seen, age under 0.5 s | Only if held is below 4. |
| Deadline | `ParkGuard` | Preempts; no planner needed (12). |
| Time marks | t = 20.0 s and t = 25.0 s in AUTO | Cheap insurance that the plan still fits. |

**No new plan in the last stretch** (`CHAMPIONSHIP-CODE.md` 5.9 and 9.5 P10, priority A; 254's 0.5 m rule): once the
robot is within `NO_REPLAN_IN` 20 in [est] of the current leg's goal, a trigger other than the deadline, a bump, a
block, or a device fault only queues; the result is used at the goal. A live path is never swapped this close in.

**Leg ends by geometry, not by time** (P6, priority B): where a leg's purpose is to cross a line (the center-line
margin, the corridor entry, the spill edge), its end condition is `Crossed(line, direction, margin)` with half the
robot's length as the margin (6328's `xCrossed`), with the time box as the backup exit.

## 10. Paths: built by Kinetic, chosen by Queen Bee, followed by Pedro

### 10.1 The leg library (desktop, build time; INTEGRATE; the cache and fallback for live planning)

The Gradle task `buildLegs` runs on the desktop:

1. Reads the key nodes (5.1) for both alliances from `data/queen-bee.json` plus the measured field numbers, and the
   static keep-outs from `kinetic.project.json`.
2. For every ordered node pair the planner may use (about 24 x 23 = 552 per alliance, minus pairs a rule forbids),
   calls `KineticPathfinder.find`, then `KineticTrajectoryGenerator.generate` twice (lift down and lift up limits),
   then `KineticCollision.check` with the 0.5 in center-line margin. A pair with an error or a "tight" warning is
   stored as "no direct leg" and is reached through other nodes.
3. Writes `assets/queenbee/legs.bin`: per leg the cubic Bezier controls (Kinetic's form), rotation targets, the two
   times, the swept minimum margin to each keep-out, and the set of partner-lane edges it crosses. A header holds a
   hash of the project file, the node list, and the drive limits; `LegTable` checks it at INIT and refuses Mode 1 on
   a mismatch (Mode 2 still runs).
4. Size about 0.3 to 0.6 MB [est]; load time measured in `QbHubBenchmark`.

The library is not the only source of paths. It gives `TimingModel` its leg times and is the fallback whenever a live
call (10.2) fails, is too slow, or is not yet allowed on the thread that needs it.

### 10.2 Live planning and choosing legs on the robot (`PathService`, `LegGraph`)

- **Live planning (INTEGRATE, the user's answer "Kinetic plans paths on the fly"):** `PathService` calls
  `KineticPathfinder.find(name, sx, sy, sDeg, gx, gy, gDeg, project, alliance, autoPeriod)` for each re-plan and for
  goals that are not nodes (spill clusters, seen ball groups, a detour around a partner in the way). `find` returns a
  `Result` (a `KineticPath`, a warning, or an error) and moves nothing. It never calls `KineticAuto.pathfindTo`: at
  the pin that returns a command that plans and then follows the path through the configured `KineticDrivetrain`
  with Kinetic's own holonomic controller (`ROADMAP.md` 4 item 3; `KineticAuto.java` 816-821 and its
  `PathfindCommand`), which would fight Pedro and needs `KineticAuto.start`, which the executor never calls (13.1).
  `pathfindTo` runs only in beta test KB-55 (18.2). Each call uses a copy of the static project, built with the
  public `KineticProject` constructor that takes a keep-out list, plus a `KineticKeepOut.circle` at the partner's
  live or declared pose (`ROADMAP.md` 4 item 2; BUILD, request G31). The
  one pathfinder rule (`ARCHITECTURE.md` 5.2): while AUTO or TeleOp is RUNNING it **never runs on the OpMode
  thread**; INIT only on the main thread; on the worker (safe there by Kinetic's G22 statement; the two-thread test
  re-checks it at each re-pin) after FieldLab FL-03's per-use deadline (AUTO re-plan: hub p99 under 150 ms with the full loop running); otherwise the leg graph below. The result
  is a logged input; the worker call's grid allocation has its own ratcheted allowance (`TEST-PLAN.md` 3.6). A
  non-node goal (spill cluster, seen group) with no live path allowed joins the nearest node by `JoinCheck`.
- **Frames and alliance at the pin** (`INTEGRATION.md` 4.1, "Alliance" and "Exceptions in degrees";
  `KineticPathfinder.java` `find` at 7128e3c): `find` takes the start and goal in the project frame, in inches with
  the rotations in degrees, converts them to the pedro frame inside, and returns the path in the project frame again;
  it never flips anything for the other alliance. Keep-outs and `Field/` topics are never flipped either. (Only the
  auto runner flips Auto Builder paths and `pathfindTo` goals, `KineticAuto.java` 811-814 and 1131, one more reason
  `pathfindTo` is not used.) So `PathService` passes real field coordinates and the real alliance, the same as the
  leg build (10.1), and the partner circle goes in real field coordinates too; `FieldFrames` is the one place that
  converts the team frame to the project frame, and `PathServiceTest` runs both alliances. `autoPeriod` is true in
  AUTO and false in TeleOp, where `find` ignores the keep-outs marked "auto only" (`INTEGRATION.md` 3(c)).
- **Velocity seeding** (D12 and P11, priority B; 9): when a live path or a join starts while the robot moves,
  `PathService` plans from the pose predicted one planner deadline ahead and `KineticToPedro` sets the first Bezier
  handle to `P0 + v T / 3` from the Pinpoint's measured velocity (capped at a third of the leg; aimed at the goal
  below 0.3 m/s). `RoadSeedTest` (shared with `PORT-MAP.md` 8.3): above 0.3 m/s the start direction is within 5 deg
  of the measured velocity.
- **Final-curve check:** the path Pedro will follow (after `KineticToPedro`) is swept against the keep-outs and the
  center-line margin with the real footprint, not only the planner's grid path, because a smoothed curve can cut a
  corner the grid avoided (FalconLibrary's trap, `CHAMPIONSHIP-CODE.md` 5.7).

- **Graph:** the nodes and stored legs form a graph of about 24 nodes. `LegGraph.route(fromNode, toNode, tStartS,
  liftUp, out)` runs a time-dependent Dijkstra (label setting on arrival time, O(N^2), about 600 relaxations) with
  edge cost = leg time + partner-lane conflict cost in the edge's arrival window + ball-row soft cost; edges in
  `BlockMap` or in a hard partner window are skipped. Zero allocation (fixed arrays).
- **Joins from a live pose:** the robot is rarely exactly on a node after a bump or a pickup. `JoinCheck.clear` tests
  the straight segment from the live pose to a candidate node's first leg point against the inflated keep-outs and
  the center-line margin (convex polygons, swept by the robot's radius). The nearest clear node is the join; the
  join is a Pedro `BezierLine` with linear heading. If no node within 30 in is clear, the task fails with
  `NO_PATH` and the planner re-plans with that goal removed.
- **Why `LegGraph` stays:** Kinetic's pathfinder does keep-outs, but it has no time windows (a lane blocked from 8 to
  14 s), allocates a grid per call (request G21), and runs only where the one pathfinder rule allows it (10.2). `LegGraph` keeps the time-windowed
  costs (BUILD, request G31) over the cached legs; live paths are scored with the same costs before they are used.

### 10.3 Following (Pedro) and finishing moves

- `KineticToPedro` (BUILD, request G3) converts each chosen leg's or live path's cubic segments into a Pedro `PathChain` of 4-control-point
  `BezierCurve`s with heading from the rotation targets [VERIFY the Pedro 3 heading interpolation API]; the converted
  shape must stay within 0.25 in of the Kinetic path (`KineticToPedroTest`). The mapping (`ROADMAP.md` 4 item 2):
  `find` returns a `Result` whose `path` is a `KineticPath` of cubic Bezier waypoints (anchor `ax`, `ay` with `prev`
  and `next` handles, null meaning the anchor itself), in the project frame; segment i to i+1 is
  `BezierCurve(anchor_i, next_i, prev_{i+1}, anchor_{i+1})`, converted with `KineticFrames.toPedro` when the project
  frame is `ftc`.
- **Along-track and cross-track error are logged every loop** on every Pedro path (`CHAMPIONSHIP-CODE.md` 5.9 and
  9.5 P10, priority A): cross-track error is the number that predicts a wall hit or a missed spot. Pedro's own
  correction is not replaced. In practice they are also drawn (Kinetic's answer to G35): Pedro's reference as the
  second pose `Field/PathRef`, set as the Field widget's compare topic, and `Path/Error` with the `poseError` role
  (`KINETIC-PLAN.md` 15).
- Chains are built from preallocated objects where Pedro allows it [VERIFY whether Pedro 3 path objects can be
  reused]; if not, they are built at task start (not every loop) and counted in the practice allocation budget.
- **Finishing moves** do not use paths: `DriveToPose` (approach angle plus a straight-in radius) for spots and park;
  `DockController` for the nose-in FLOWER dock; the GARDEN corner routine is a slow straight push to a stall.
- **Shoot-on-the-move legs** carry a speed cap (the moving-shot limit) from the leg's start to its end; the shot
  solver gets the planned velocity through `RobotState`, not from the leg.
- Pedro sees the slewed fused pose (`ARCHITECTURE.md` 8.2), so corrections never jerk a leg.

### 10.4 Partner and opponent avoidance

| Layer | What it does |
|---|---|
| Before the match | Partner lanes with time windows from INIT make edges cost more or block them. |
| Planning | Sources the partner claims are worth less; tasks on the partner's lanes in its windows lose `C_conflict`. |
| Live | A stall or a short wall reading marks the edge blocked for 3 s; the task asks `PathService` for a live detour with the partner as a keep-out circle, or takes the next cached route, once, then fails to the planner. |
| Yield | On a live block the robot stops, backs 4 in, waits 0.5 s, then takes the alternate (never pushes for more than 0.5 s: G421 pin rules and partner damage). |

Opponents may not disrupt our AUTO on our half (G402), so AUTO avoidance is mostly about the partner. In TeleOp the
same stall and short-reading rules feed the assists.

## 11. Recovery from misses and bumps

| Event | Detection | Response inside the task | Planner response |
|---|---|---|---|
| Missed shot (no tip when likely) | 4.2 confirm window | Volley pause ends; firing resumes if balls remain and the CELL is still up | Fill table conditioned; "one more ball" plans win (14.2) |
| Missed pickup | S2 count below expected at the routine's end | GARDEN: one back-and-in retry if time allows; spill: one more sweep | Source belief lowered; no third try of the same source (`attempts`) |
| FLOWER stack will not start | No S2 count 0.8 s after tilt | 6 mm back-creep, then 1 deg more tilt, then retract | FLOWER marked UNKNOWN at 0.3; the planner may try the other FLOWER |
| FLOWER has NECTAR on top | Webcam | Abort before INSERT | FLOWER removed from the menu for the match |
| Bump (contact by a robot) | Pose jump, follower error over 4 in, or an IMU impact spike | Pedro chain cancelled, robot holds | Re-plan from the live pose; join check |
| Pose not trusted | Covariance over the limit, or no fix for shots | Shots refused (`NO_RECENT_FIX`) | RELOCALIZE enters the menu |
| Path blocked | 9 (absolute stall or the ratio rule) | Yield (10.4) | Alternate route or another goal |
| Beached on a ball | 9 (IMU tilt over 3 deg) | Drive downhill until level, then hold | `BEACHED` logged; re-plan from the live pose; the spill or seen-group belief near that spot is lowered |
| Task out of time | Its time box (6.1) | The task ends with what it has (balls stay held) | Next plan from the live state; if even a partial park is out of reach, stop off the walls (6.1) |
| Shot refused for 1.0 s | Fire gate | Ends the SHOOT with the rest held | Other spot, or WAIT if mid-tip |
| Jam or gate fault | `IndexMachine`, `GateCrank` | Superstructure recovery (`ARCHITECTURE.md` 10.3) | SHOOT leaves the menu until cleared; COLLECT may stay |
| Expansion Hub lost | `EH_LOST` | Safe holds | Only PARK and HIDE stay (drive and turret are on the Control Hub); the lift-down step is skipped if the lift is unknown and the lift-up caps are used |
| Turret zero lost | `TurretZero` jump watch | No turret shots unless the arithmetic repair fixes it at once; `TurretRehome` starts once no volley runs and no shot is pending (decision A5) | SHOOT leaves the menu for the `TimingModel` re-home time (8.6: about 5 s worst from a known angle, about 21 s with none); COLLECT, PARK, and the other turret-free tasks go on meanwhile |
| Pinpoint missing at INIT | `HealthReport` FATAL | Drive-only safe mode | AUTO runs only a timed LEAVE if the start allows [VERIFY with the user, `ARCHITECTURE.md` decision 9] |
| Pinpoint lost during AUTO (not READY over 0.5 s, frozen, or a pod fault) | `PINPOINT_LOST` (`ARCHITECTURE.md` 7.2, one rule) | Pedro chain cancelled, robot holds; mechanisms keep running; shots only by camera-relative aim | Menu shrinks to SHOOT by camera-relative aim (if our HIVE's tags are in view) and WAIT; no paths. When READY returns: re-seed and first lock (`LOCALIZATION.md` 6.2), then re-plan from the live pose; PARK by `ParkGuard` only once trust is LOCKED or COASTING |
| Worker late or threw | 8.5 | Safe defaults | `PlannerFallback` |

## 12. Time guards: always park in time

### 12.1 ParkGuard (main thread, every loop)

```
T_park_p90  = TIME_P90_FACTOR * (LegGraph time from the live pose to the chosen park spot, current lift state)
            + lift-down time if the lift is up + shovel retract time if the shovel is out + PARK_SETTLE_S
latestStart = autoEndS - END_STOP_MARGIN_S - PARK_MARGIN_S - T_park_p90
if t >= latestStart - GUARD_LEAD_S: preempt the current task, start PARK
```

- Start values: `END_STOP_MARGIN_S` 0.3 (everything still by 29.7 s), `PARK_MARGIN_S` 1.0, `GUARD_LEAD_S` 0.1,
  `PARK_SETTLE_S` 0.3 [TUNE].
- `T_park_p90` is recomputed only when the pose moves more than 2 in or the lift state changes (a table lookup plus
  the join), so the guard costs about 10 microseconds.
- **Preemption is clean:** a SHOOT stops after the current gate turn; a COLLECT stops the intake (balls held stay
  held); a FLOWER_PULL that has inserted finishes its drain only if `latestStart` allows the p90 rest of the drain,
  else it retracts at once (the stack drops back, a legal outcome) [VERIFY on the bench that a mid-tilt retract does
  not push NECTAR or balls out sideways].
- `ParkGuard` runs in Mode 1, Mode 2, and fallback alike. Mode 2 routes are also checked at build time (15.4).

### 12.2 End of AUTO

| Time | Action |
|---|---|
| latest park start | PARK (if not already parked) |
| 29.0 s | Target: parked and holding |
| 29.4 s | Intake and indexer off; no new gate turn starts |
| 29.7 s | Flywheel power 0 (it coasts); drive power 0; every powered output 0 (G403 for the transition) |
| 30.0 s | The SDK ends AUTO; `Handoff` statics were already written every loop, so the non-blocking `stop()` saves nothing (`ARCHITECTURE.md` 11.1) |

The final pose is checked against `LEAVE_CLEAR_IN` 2.0 in from every wall: a robot that touches a wall at the end of
AUTO loses LEAVE (StarterBot rule from the Q&A). The check is to the rail face, which stands `field.railInset` in from the
wall face (5, "Walls"; [MEASURE], 0 until measured). Every park and hide spot keeps at least 2.50 in to the wall face,
less the rail inset.

### 12.3 TeleOp: the endgame cue and the forced park

**Decision U2 (the user, 2026-12-12):** "park time is cue at start of endgame with LEDs and then forced park (can
override driver controls to ensure park points)". It replaces the old "cue the driver only". `ParkGuard` runs in
TeleOp against `teleEndS` (120 s, read by the **earlier** of the two clock anchors, TeleOp START and AUTO START +
38.0 s, as the endgame FLOWER planner's gate G1 sets deadlines), and `teleop/ForcedPark` acts on it:

```
T_park_p90  = TIME_P90_FACTOR * (LegGraph time from the predicted pose p + 0.8 s x v to the chosen spot, lift state)
            + lift-down time if the lift is up + shovel retract time if the shovel is out
            + the exit time of a running FLOWER action (below) + PARK_SETTLE_S
forcedStart = teleEndS - END_STOP_MARGIN_S - PARK_MARGIN_TELE_S - T_park_p90
cueStart    = forcedStart - PARK_CUE_LEAD_S
```

Start values: `TIME_P90_FACTOR` 1.15, `END_STOP_MARGIN_S` 0.3, `PARK_SETTLE_S` 0.3 (section 19), and in
`QbTuning.Assist` (`whileRunning = false`): `PARK_MARGIN_TELE_S` 1.5 (larger than AUTO's 1.0 because TeleOp has
defense, and it covers one re-target to the next spot, about 1 s inside the 23 in zone), `PARK_CUE_LEAD_S` 3.0, and
`PARK_PUSH_MAX_S` 1.0 [all TUNE]. From mid-field (about 60 in from the zone, lift down) `T_park_p90` is about 2.2 s,
so the takeover comes at about 0:04; from the far side with the lift up, at about 0:06 to 0:07 [est]. The guard
recomputes when the pose moves 2 in or the lift, shovel, or FLOWER state changes (a table lookup plus the join, about
10 microseconds), as in AUTO.

**States** (`ForcedPark`, one per TeleOp OpMode; cues in `PORT-MAP.md` 6.7):

| State | Entered when | What it does | Cue |
|---|---|---|---|
| OFF | Before 1:00 left; `DISABLE_FORCED_PARK` (pit switch); or cancelled by gamepad 2 View held 1 s (decision U2a, `PORT-MAP.md` 6.2) | Nothing moves; `ParkGuard` still computes, and the PARK NOW cue still fires when cancelled | none |
| ARMED | 1:00 left | The **endgame cue** once: LED white fast for 2 s, ending the existing 5-blip countdown; then the Driver Station line `ENDGAME: auto park at 0:0X` (the live `forcedStart`, 5 Hz). The worker's PARK job refreshes the spot every 0.5 s | LED, line |
| CUE | `t >= cueStart` | **PARK NOW**: two short rumbles, LED azure fast, line `AUTO PARK IN 3`. The driver may still park by hand or hold D-pad down (the same tree and spot) | rumble, LED, line |
| TAKEOVER | `t >= forcedStart - GUARD_LEAD_S` | Writes the FORCED_PARK request (priority 2 in `PORT-MAP.md` 6.6). Preemption as in AUTO (12.1): a SHOOT stops after the current gate turn, a COLLECT stops the intake (balls held stay held), a FLOWER action exits as below. Lift DOWN and shovel STOW first, as the PARK task (6.5) | one 300 ms rumble; LED azure slow; line `AUTO PARK: sticks off` |
| DRIVING | The lift reads down (with a lift fault or `EH_LOST`: skipped, and the lift-up caps apply) | `RoadPlanner` road (velocity-seeded, `PORT-MAP.md` 8.3), then `DriveToPose` to the spot; `AccelCaps` on; fire held | LED azure slow |
| RETARGET | The road or spot is blocked: `BlockDetector`'s absolute stall or ratio rule (9) for 0.3 s, a wall sensor short near the spot, or contact with a robot | Marks the spot blocked for 3 s, backs off 4 in if it was pushing, and drives to the next free spot. It never pushes a robot longer than `PARK_PUSH_MAX_S` (G421 allows a pin for 3 s). With no free spot left: the deepest reachable pose with the footprint at least partly in the zone | LED azure slow |
| PARKED | Inside 1.5 in and 4 deg of the spot and under 0.5 in/s for `PARK_SETTLE_S` | Holds the pose (Pedro hold); re-parks if bumped out while time allows. Fire is allowed again from the spot (the chassis holds; turret, hood, and wheel only) until the fire cut below | LED azure solid, 2 blips |
| STOPPED | `teleEndS - END_STOP_MARGIN_S` | Every powered output 0 (G404): the robot is at rest by 0:00, parked or not | as G404 |
| UNAVAILABLE | `Position: KNOWN` is false at `forcedStart` (trust LOST) | The cue only, line `AUTO PARK off: position unknown, park now`; it re-arms if trust returns while a park still fits | LED azure fast |

If the robot already sits on a free spot at the takeover, it goes straight to PARKED. A driver's D-pad down hold
before the takeover is the ordinary assist (release gives the sticks back); from the takeover the same tree cannot be
released.

**How the spot is picked** (`ParkSpotChooser`, then `ParkSpotSearch`):
1. A park target picked on gamepad 2 (`PORT-MAP.md` 6.2.6), if it is free.
2. Otherwise the best of Plow, Pmid, and Phigh (two headings each, 5.1): skip the partner's declared park spot
   (`PartnerModel.partnerParkSpot`), any spot marked occupied in the last 3 s (a stall, or a short wall reading near
   it), and any spot with balls the webcam sees on it (G411; no beaching); then the lowest p90 drive time from the
   predicted pose, switching only for a 5% better choice (17.1).
3. If none of the three is free, `ParkSpotSearch` (`PORT-MAP.md` 8.3: 1 in grid, headings every 90 deg, at least 8 in
   into the zone, 0.25 in off the walls) runs on the worker; if its newest result is older than 1 s, the main thread
   takes the nearest of the three that is not blocked.

The spot is re-chosen only in ARMED, CUE, and RETARGET; once DRIVING, it changes only when blocked.

**An endgame FLOWER action in progress.** `T_park_p90` includes the exit time of a running FLOWER action, so the
takeover comes earlier by that much:
- A FLOWER pull before INSERT is cancelled at the takeover; its exit time is the shovel retract.
- A FLOWER pull after INSERT finishes its drain only if `t + remaining drain p90 + retract + T_park_p90 (from the
  dock) <= forcedStart`; otherwise at the takeover the drain stops and the shovel retracts at once (the stack drops
  back, a legal outcome, as in AUTO 12.1) [VERIFY on the bench that a mid-tilt retract pushes nothing sideways]. The
  U1 strict hold does not apply then: the forced park asks for RETRACT.
- A FLOWER lob or NECTAR plan (`FLOWER_LOB_ENABLED`, on by default; the risk-aware plan of 17.4) stops after the
  current gate turn and leaves the dock;
  unfired balls stay held (the planner's G2 "LEAVE BY").
- A new FLOWER action is refused once it cannot finish before `forcedStart` (`FlowerChooser` "No time: park", 17.2;
  `EndgameAdvisor` drops it, 17.4).

**Rules it keeps.** G404: at rest and unpowered by 0:00 (STOPPED; TELEOP PARK is judged at rest after 0:00). G421: it
never pins (the push limit, then back off and re-target); if an opponent pins Queen Bee, it keeps trying under the
caps and logs the pin time. G411: no park on a pile (the spot filter). G405 and G407: nothing is ejected and balls held
stay held; the intake is off while it drives. G410 and G418: it starts no FLOWER action. I-HUMAN of
the endgame FLOWER planner (the park leg waits for the human NECTAR entry to end) is normally met long before the takeover,
because the entry follows the 1:00 chime; if the driver's "entry done" flag is still unset at `forcedStart`, the
forced park drives anyway and logs `PARK_BEFORE_ENTRY_DONE` [VERIFY with the user]. The rule stops (row 1 of
`PORT-MAP.md` 6.6) beat it; the jam holds and the reverse buttons still work, because they never drive.

**End of TeleOp** (by the earlier clock anchor):

| Time left | Action |
|---|---|
| 1:00 | Endgame cue (ARMED) |
| `cueStart` (about 0:07 to 0:10) | PARK NOW cue |
| `forcedStart` (about 0:04 to 0:07) | Forced park takes over |
| 0:01.0 | Target: parked and holding |
| 0:00.6 | Intake and indexer off; no new gate turn starts |
| 0:00.3 | Flywheel power 0; drive power 0; every powered output 0 (G404) |
| 0:00 | At rest in the zone (TELEOP PARK) |

## 13. The executor and the task trees

### 13.1 TaskExecutor

`TaskExecutor.tick(LoopContext, RobotState, Requests)` runs in step 7. It owns one current task, ticks its
`KineticCommands` tree with the command clock set from Queen Bee's clock (`KineticCommands.setClock`), reads the
tree's result, and applies the selection rules of 8.5. It never calls `KineticAuto.start`, so no Kinetic drive call
can fight Pedro (and Queen Bee runs its own OpMode, not `KineticAutoOpMode`, whose lifecycle methods are final and
which allocates every loop, `INTEGRATION.md` 1.3 and `ROADMAP.md` 4 item 3).

Two facts at the pin (`KineticCommands.java` in `lib/qb-prerelease` 7128e3c) shape the executor:
- `setClock` is one static clock for every command, read by `waitSeconds` through `nowS()`. The executor sets it once
  in INIT to the logged loop clock, so command waits replay exactly.
- A child that throws is caught, logged as a warning, and **counts as finished**, and the group goes on. So
  "finished" is not "succeeded": every leaf writes its outcome (SUCCESS, FAIL, ABORT, with the exit of 6.1) into the
  task's parameter object, and the executor reads that, never the bare finished flag. A leaf that ends without
  writing one counts as FAIL.

```mermaid
stateDiagram-v2
  [*] --> Armed: INIT plan ready, start pose confirmed
  Armed --> Running: START (first task from the INIT plan)
  Running --> Choosing: task ended (success, fail, abort)
  Choosing --> Running: fresh valid PlanResult
  Choosing --> Waiting: none yet (safe defaults)
  Waiting --> Running: result within 150 ms
  Waiting --> Fallback: 150 ms passed or worker threw
  Fallback --> Running: PlannerFallback task
  Running --> Parking: ParkGuard preempts, or PARK chosen
  Parking --> Done: parked and still
  Done --> [*]: 30 s
```

### 13.2 Task trees (built once in INIT, reused)

Each builder makes its tree once with a mutable parameter object, so starting a task sets fields instead of building
objects. Leaves set one superstructure goal and wait on a measured condition with a timeout (house rule: every wait
is bounded).

```
ShootTask(spot, n):
  sequential(
    deadline(race(waitUntil(atSpot || laneArmed), waitSeconds(legBox)),
             MoveTask(spot) with goal HOLD and pre-spin),
    deadline(race(waitUntil(fired >= n || held == 0 || refusedFor(1.0 s) || tipSeen),
                  waitSeconds(min(n * cadence + 1.5 s, budget))),
             goal(SCORE, limit n, pauseOnLikelyTip)))

FlowerPullTask(flower):
  sequential(
    MoveTask(predock) with goal HOLD (shovel DEPLOY allowed in the last 12 in),
    deadline(race(waitUntil(seated), waitSeconds(1.0)), goal(FLOWER, DOCK)),
    deadline(race(waitUntil(s2Count == 4 || drainDone), waitSeconds(2.5)), goal(FLOWER, INSERT then DRAIN)),
    deadline(race(waitUntil(stowed), waitSeconds(0.6)), goal(FLOWER, RETRACT)),
    MoveTask(back 6 in))
```

Every wait is the first child of a `deadline`, written `deadline(race(waitUntil(done), waitSeconds(t)), goalLeaf)`:
the race ends on the condition or the time box, whichever comes first, and the deadline then ends the goal leaf. A
goal leaf never ends by itself, so it is never the deadline's first child. `MoveTask` carries its own three exits
(6.1). Which way each race ended is logged (`TaskExitTest`, 21).

`QbCommands` registers the same builders as named commands (`qb.shoot`, `qb.collectGarden`, `qb.collectSpill`,
`qb.flowerPull`, `qb.waitTip`, `qb.park`, `qb.hide`) with `KineticNamedCommands`, so Auto Builder files can call them
(INTEGRATE).

**Allocation and reuse, settled at the pin** (`KineticCommands.java` and `KineticNamedCommands.java` in
`lib/qb-prerelease` 7128e3c; `INTEGRATION.md` 1.1 lists the classes, `ROADMAP.md` 3 rates them Stable):
- **Per tick: nothing.** `sequential`'s and `parallel`'s `execute` walk their child list by index, and `waitSeconds`
  and `waitUntil` only compare numbers, so a tree allocates nothing per tick as long as its own leaf lambdas do not.
- **Per start: a little.** Each `parallel`, `race`, or `deadline` group makes a `boolean[]` of its child count in
  `initialize`, and a `named(...)` leaf wraps the registered command in a new guard object each time it starts. This
  is task-start cost, counted like the Pedro chain build (20), not per-loop cost.
- **Reuse: yes.** `initialize` resets a group (`sequential` back to its first child, the guard's failed flag cleared,
  a `waitSeconds` start time re-read), so one tree built in INIT runs again with new values in its parameter object.
  A registered `KineticCommand` instance is returned as itself on every lookup, so `qb.*` names register the INIT-built
  trees, not factories. Kinetic's rule applies: one instance never runs in two places at once (the executor runs one
  task at a time, and a `qb.*` name is not used while the executor's own copy runs).
- **No timeout factory.** Every time box above is a `race(waitUntil(...), waitSeconds(t))` inside a `deadline`, and
  `budget` and `legBox` are the time boxes of 6.1, set in the parameter object at task start. There is no `select` or `defer` either
  (`INTEGRATION.md` 5, gap table), which is why the executor, not a command, picks the next task.

So the BUILD fallback (a small Queen Bee command core) is dropped. `CommandTickAllocTest` (21) keeps it that way: it
ticks every task tree 10,000 times after warm-up and requires 0 bytes per tick; if a re-pin ever breaks that, the
core comes back as a thin adapter.

### 13.3 One task, one owner

The executor is the only AUTO source of `Requests`. Goal priority from `ARCHITECTURE.md` 10.1 still applies (a jam
beats SCORE beats PARK beats FLOWER beats COLLECT), so a jam clear inside any task wins automatically, and the task
waits for it.

### 13.4 INIT: picking the mode and the partner answers (`AutoSelector`)

Gamepad 1 in INIT (StarterBot picker style, every choice shown on the Driver Station):

| Control | Choice |
|---|---|
| D-pad left / right | Alliance RED / BLUE |
| LB / RB | Start spot S1 to S4 |
| D-pad up / down | Mode 1, or a Mode 2 route (list order of 15.1) |
| Y (hold 0.5 s to cycle) | Partner preset P0 to P5 |
| X (hold 0.5 s to cycle) | Partner park spot (low, middle, high, none) |
| A (hold 0.5 s) | Task off-switch menu (no FLOWER, no spill, no GARDEN, **no camera**), then the **start delay** (0 to 10 s in 0.5 s steps; the planner and `ParkGuard` count it) |
| B (hold 0.5 s) | Mode 1's fallback reference route |

Added from `CHAMPIONSHIP-CODE.md` 6 and 9.5 P8 (priority B; 6328's question-style `AutoSelector`, gamepad only under
R704): the picker asks only the questions the chosen mode needs (a Mode 2 partner-timed route asks for its partner
timing; Mode 1 asks for the preset), and the Driver Station keeps one **echo line** with every answer, for example
"RED S1 MODE1 P3 park-high off:none delay 0.0 cam ON", so the drive team reads back the whole setup in one glance.
"No camera" sets the webcam and Limelight bits of `degradedMask`, so the menu shrinks exactly as it would for a dead
camera (4.1, Health).

The worker plans from the start snapshot after each change; the Driver Station shows the planned sequence and its
expected points, and `Kinetic.route(...)` shows it on the field with `.nominal()` steps. `AutoSelector` refuses to arm
only on a leg-table hash mismatch (Mode 1), a route error (Mode 2), or a missing Pinpoint, as in `ARCHITECTURE.md`
11.1. **With an invalid turret zero it arms in a degraded mode:** SHOOT tasks are dropped (Mode 1's menu, and every
SHOOT step of a Mode 2 route is skipped), LEAVE, COLLECT, and PARK still run, and the Driver Station shows "Turret
zero invalid: AUTO without shots". **Arming checks from `ARCHITECTURE.md` 7.1** (research takeaway O3): a failed
`PLACED` check (a fix or the seeded Pinpoint pose disagrees with the chosen start spot by over 2 in or 3 deg) refuses
until it passes or the driver holds the override (left stick press 1 s, logged; `PORT-MAP.md` 6.4); Mode 1 waits for
`PLAN_STABLE` (the same first two tasks and start leg for 3 planner cycles; after 5 s it arms on the last plan with a
WARNING); `BATTERY_REST` (resting volts at least 12.8 V [est] and the logged resistance under its limit) is a WARNING
only. With `FLOWER_PULL_ENABLED` off (it is on by default) or the shovel bench gate not yet recorded, every Mode 2
route with a FLOWER tail is shown as
"FLOWER tail off" in the route line and in the booklet. At START the StarterBot's start-pose check runs (odometry within 3 in and 5 deg [TUNE]).

**Added 2026-12-14 (auto-spin research, `LOCALIZATION.md` 6.6; `ARCHITECTURE.md` 7.1, 11.1).** A fourth arming
check, `GYRO`, has no override: the Pinpoint gyro zero must have been taken after the INIT confirm while the pods
and the hub IMU were still for 1 s, with a measured drift under 0.3 deg/s and the Pinpoint settings read back right.
The Driver Station shows the `Gyro` line beside the echo line. At START the start-pose check becomes the START order
of `LOCALIZATION.md` 6.6.4 (read first, wait at most 0.5 s for a clean reading, re-assert the pose, no move on that
loop), and `HeadingGate` (6.6.5) must pass before the first task's first leg starts. A hold is `AUTO_HOLD`: the
planner gets a `HOLD` world state, plans no motion task, may still choose a camera-relative SHOOT of the pre-loads
from the start spot, and never schedules a turn to find a heading; `ParkGuard` does not try to park a holding robot
in AUTO (the position is not trusted). A mid-AUTO `HEADING_DISAGREE`, `SPIN_WATCHDOG`, or `ODOM_UNRELIABLE` ends the
current leg the same loop with zero drive power and moves the planner to the same `HOLD` state (decision 38 in
`ARCHITECTURE.md` 24, default hold).

## 14. Worked examples [est]

All with POLLEN hit 0.85, NECTAR 0.80, `rho` 1.0, `kappa_bank` 0.85, red, start S1, partner P1 (leave and park at the
audience end).

### 14.1 The first decision: fire 3 and hold 1, or fire 4?

| Sequence (first task differs) | First tip chance | Time to the next move | Value of the held 4th ball | J difference |
|---|---|---|---|---|
| SHOOT n=4, then GARDEN, SHOOT rear, PARK | 0.890 at about 1.9 s | 1.9 s | none | reference |
| SHOOT n=3 with pause, then GARDEN (3 only, G407), ... | 0.614 at 1.6 s, plus 0.276 from the 4th fired after the confirm window in the no-tip branch | 1.6 s, plus a 1.6 s wait in 39% of cases | kept in 61% of cases (about 1.5 points), but the GARDEN then takes 3 instead of 4 | about -0.6 |

So the planner fires all 4 pre-loads at once, as the StarterBot does. With a lower hit chance or a partner that also
shoots our first CELL (P2), the answer can flip; the planner recomputes it each match.

### 14.2 A missed first tip

The 4 pre-loads fly and no tip is seen by 3.5 s. Conditioned on "no tip", the fill table says 7 eq with 0.89, 6 eq
with 0.10, and 5 eq with under 0.01. The robot holds nothing, and the rear CELL is not up, so every rear-CELL plan
drops out. The planner picks GARDEN, then the LA lane volley at the audience CELL: with up to 4 balls the tip chance
is about 0.99, and the volley pause stops after the first likely tipping ball, so usually 1 or 2 balls are spent and
the rest stay held for the rear CELL once it comes up. Had a ball been held (an `n` = 3 first volley), SHOOT 1 from
S1 at once (tip chance about 0.76) would have won on time.

### 14.3 Partner claims the GARDEN (P5)

GARDEN availability drops to 0.1. After the first volley the best sequence becomes FLOWER_PULL at the red-wall FLOWER
(the robot is empty after firing 4), then the up-the-corridor lane to the rear CELL, bank 4, then PARK at the rear
end of the zone.

### 14.4 TIP 2 with own NECTAR

After TIP 1 (at about 3.5 s) the first spill holds about 3 own NECTAR and 1 to 3 POLLEN near (59.6, 41.5), ready at
about 6 s. The rear CELL (now up) can only be shot from the rear side, so the planner's usual AUTO is: GARDEN 4 (to
about 6 s), up the corridor to FRpre, bank 4 at the rear CELL (to about 11 s), and then one of two branches:

- FLOWER_PULL rear and shoot 4 POLLEN from FRdock: TIP 2 chance 0.27, done by about 15.5 s, parks close by.
- Back down to SPa for the spill's 3 own NECTAR and 1 POLLEN, then back up to a rear spot: TIP 2 chance 0.72, but
  about 7 s more driving and a spill that may be partly on the blue half.

The scores decide: with these numbers the spill branch wins when it can finish before about 22 s and at least 3 own
NECTAR are expected on our half; otherwise the FLOWER branch. This is exactly the choice a fixed route cannot make.

### 14.5 Blocked corridor

The partner sits in the left corridor at 9 s (not in its preset). The follower stalls for 0.3 s; the robot yields,
`BlockMap` blocks C2 to C3 for 3 s, and `LegGraph` routes through T1 above the HIVE keep-out instead (about 0.8 s
longer). The plan's next task does not change.

## 15. Mode 2: the ported StarterBot routes (fallback)

### 15.1 Which routes, and how each adapts

Order follows `ARCHITECTURE.md` 11.3. Ids keep the StarterBot numbers with an `M2-` prefix. The StarterBot's
partner-timed routes 30 and 31 (ranks 1 and 4 in its own table) are ported as **generic** routes M2-30 and M2-31: the
partner's timing is INIT data (`partnerTipS`, lanes, `partnerParkSpot`, `partnerParkByS`, `noEighthBallBeforeS`, 4.4)
and no team is named. They are also `PartnerModel` presets (P3, P4) for Mode 1. Points: own AUTO points with LEAVE 3, PARK 5, and tips at the hit chances above; bank values are toward
TeleOp and not counted. All times [est] from the Queen Bee timing model; nothing has run.

**First volley:** every Mode 2 route fires all 4 pre-loads (the fire gate holds a ball that would land in a tipping
CELL; `PORT-MAP.md` 7.5 matches). **FLOWER tails** (M2-32, M2-12, M2-30, M2-31) run only with `FLOWER_PULL_ENABLED`
(19; true by default) and the shovel bench gate recorded; otherwise the route parks after its last volley, and its
points drop by the FLOWER part.

| Id | From StarterBot | Queen Bee steps | Start | Expected own AUTO points | Plan time |
|---|---|---|---|---|---|
| M2-10 | 10 (self tip, GARDEN, bank, park) | SHOOT 4 at S1; GARDEN 4 (corner routine); corridor to FRdock; WAIT_FOR_TIP rear (camera) then SHOOT 4 (bank); PARK high | S1 | about 25.7, plus about 3.1 eq banked | about 13 s |
| M2-11 | 11 (HIDE twin of 10) | As M2-10, then HIDE at H | S1 | about 20.8, plus the bank | about 14 s |
| M2-32 | the 32 pattern (self tip, GARDEN, FLOWER) with the shovel | SHOOT 4; GARDEN 4; corridor to FRpre; bank 4 at the rear CELL from FRpre; FLOWER_PULL rear; SHOOT 4 from FRdock (TIP 2 attempt); PARK high | S1 | about 31 (TIP 2 chance about 0.27), or about 6.8 eq banked | about 18 s |
| M2-05 | 5 (self tip, GARDEN carry) | SHOOT 4; GARDEN 4; PARK low holding 4 | S1 | about 25.7, plus 4 held into TeleOp | about 9 s |
| M2-03 | 3 (shoot, park) | SHOOT 4; PARK | S1 | about 25.7 | about 6 s |
| M2-18 | 18 (red-wall start, partner tips, bank) | Corridor to FRpre (pre-aim, pre-spin); WAIT_FOR_TIP rear (give-up from the park deadline); SHOOT 4 (bank) or carry; PARK high | S4 | 8, plus the bank if the partner tips | about 21 s |
| M2-12 | 12 (rear start behind the CELL, partner tips) | WAIT_FOR_TIP rear at R2; SHOOT 4 (bank); then, new for Queen Bee, FLOWER_PULL rear if the robot is empty and the deadline allows; SHOOT 4; PARK high | S3 | 8, plus the bank (up to 8 eq: a TIP 2 chance about 0.27 for the alliance) | about 20 to 27 s |
| M2-28 | 28 (shooter broken: from the shot spot to the zone) | PARK low, carrying the pre-loads | S1 | 8 | about 4 s |
| M2-26 | 26 (next to the zone: park) | PARK low (short slide along the red wall) | S4 | 8 | about 1.5 s |
| M2-30 | 30 pattern (partner tips first; our balls help make the alliance's second tip) | Pre-aim at the CELL that comes up after the partner's tip; WAIT_FOR_TIP (camera; give-up from the park deadline); SHOOT into the new up CELL, never firing the ball that would make the 8th before `noEighthBallBeforeS`; FLOWER_PULL (shovel) if empty and the deadline allows, instead of the StarterBot's wheel release; PARK at the spot the partner leaves free | S1 or S4 [est] | 8, plus a share of the alliance's second tip (StarterBot plan: our 2 of its 8) | about 20 to 27 s [est]; the StarterBot had 0.4 s of slack, so the give-up time comes from `TimingModel` p90 |
| M2-31 | 31 pattern (partner tips; we bank and work FLOWERs) | WAIT_FOR_TIP (camera); SHOOT 4 (bank); FLOWER_PULL at the nearer FLOWER only when empty (this removes the StarterBot's G407 warning, which released a FLOWER while holding 4); a second FLOWER_PULL if the deadline allows; PARK after `partnerParkByS` | S3 [est] | 8, plus the bank (4 eq) and FLOWER POLLEN carried into TeleOp | about 25 to 29 s [est] |

What changes for every ported route:

1. **Poses** are re-derived from `QbConfig` (452 mm square footprint, half-width 8.90 in, tracking point at the
   footprint center); the StarterBot's front and rear extents do not apply.
2. **Turret:** SHOOT steps lose their heading; the route heading is chosen for the next leg (intake toward the next
   pickup). The camera still decides every volley into a CELL that must come up (StarterBot rule).
3. **Shot spots** are re-checked against Queen Bee's envelope (5.3); StarterBot shot poses that face the CELL with the
   back of the robot simply become spots.
4. **GARDEN:** the corner routine takes all 4 [VERIFY bench] instead of 3, capped by G407 with held balls.
5. **FLOWER:** the StarterBot's wheel "release" (POLLEN knocked onto the floor) becomes FLOWER_PULL (POLLEN into the
   robot), allowed only when empty, so each route shoots before it pulls.
6. **NECTAR:** steps accept own NECTAR (G408) where the StarterBot was POLLEN-only.
7. **Lift:** down for every Mode 2 leg (no route needs the extra height for 30 to 45 in shots) [est]; legs use the
   lift-down caps.
8. **Pre-spin and pre-aim** on every leg that ends in SHOOT; legs marked `shootOnMove` only where the route analysis
   shows the lane is inside the cone.
9. **Timing and deadlines** come from the Queen Bee `TimingModel`; WAIT_FOR_TIP give-up times are computed from the
   park deadline, not copied.
10. **Ends early.** Most Queen Bee ports finish well before 30 s (the StarterBot spent about 2 s spinning up and about
    1 s per shot). Mode 2 keeps the route's shape and parks early; using the spare time is Mode 1's job.
11. **Same reflexes as Mode 1** (`CHAMPIONSHIP-CODE.md` 9.5 P9, priority B): every step has the three exits and the
    time box of 6.1, the blocked and beached rules of 9, one retry of a missed pickup, a return to the closest shot
    spot when a held ball's step is skipped, and the time cut to park. The route's shape stays fixed; only these
    reflexes react.

### 15.2 Route data and the Auto Builder

Routes stay `Step`-list data in `RouteLibrary` (the skeleton's `RouteCatalog` moved, RED-written, BLUE by
`RouteFlip`). Each `Step` maps to one task: SHOOT to `ShootTask`, INTAKE GARDEN to `CollectGardenTask`, INTAKE FLOWER
to `FlowerPullTask`, WAIT_FOR_TIP to `WaitTipTask`, PARK to `ParkTask`, DRIVE to `MoveTask` (the route's own leg,
converted by the same `KineticToPedro`), and HIDE to `HideTask`. Each route's legs can also be written as `.kpath`
files so the team sees and edits them in the Auto Builder (INTEGRATE `KineticPath.parse`); whole routes as `.kauto`
are not planned (G3 and G13 are BUILD, `KINETIC-PLAN.md` 0.1). Under `MATCH_LOCK` only the APK copy is used, and INIT shows each
route's hash (`ARCHITECTURE.md` 11.3).

### 15.3 Mode 2 timelines

M2-32, red, start S1 [est]:

| t (s) | Step |
|---|---|
| 0.0 to 0.5 | Spin up, turret onto the audience CELL (zero hand-set on the -200 deg stop) |
| 0.5 to 1.9 | 4 pre-loads; tip expected on ball 3 or 4 |
| 1.9 to 3.0 | Slide along the audience wall to GL |
| 3.0 to 5.9 | GARDEN corner routine, 4 POLLEN; tip confirmed by about 3.5 s |
| 5.9 to 9.2 | Up the left corridor to FRpre (pre-aim the rear CELL, pre-spin) |
| 9.2 to 10.8 | Bank 4 at the rear CELL from FRpre |
| 10.8 to 13.9 | FLOWER_PULL rear: dock, insert, drain 4, retract |
| 13.9 to 15.5 | 4 POLLEN from FRdock; TIP 2 if all land (chance about 0.27) |
| 15.5 to 17.5 | Back out, PARK high; parked with about 11 s spare |

If the first tip is not seen by 5.9 s, the route skips both rear volleys (the camera decides), carries its balls, and
still parks.

### 15.4 Validation (BUILD, ported)

`RouteValidator` keeps the StarterBot's sections (start G304, every leg swept against the field, HIVE, FLOWERs, and
the center line with 0.5 in, 4 held G407, time, end pose, shot pose and target, PARK, unplanned moves, the spill fall
window G409) and adds: FLOWER_PULL only with 0 held; lift state per leg and its caps; the end pose 2 in off every
wall (LEAVE); the park deadline with p90 times; turret sweep clearance at walls during pre-aim. `RouteAnalysis`
reports time, balls, the up CELL, and expected points with `VolleyModel`. Both run for every route on both alliances
in JUnit, plus a whole-route sim run.

## 16. Choosing Mode 1 or Mode 2 for an event

The sim runs Mode 1 and every Mode 2 route (M2-30 and M2-31 included, with their partner timing as the preset's INIT
data) for each start (S1 to S4) and partner preset (P0 to P5), 500 seeds each,
with disturbances: start placement off by up to 1 in and 2 deg, hit chances drawn around the table values, missed
pickups, a partner that follows its preset with chance 0.7 and otherwise does something else, Limelight dropouts,
and the loop period sampled from FieldLab data (`ARCHITECTURE.md` 19). Per start and preset, the drive team booklet
gets a table: mean, worst 10%, foul rate, and park rate.

**Rule:** Mode 1 is the default for a start and preset only if it beats the best Mode 2 route there on both the mean
and the worst 10%, with a park rate of at least 0.99 and no more fouls. Otherwise the booklet names the Mode 2 route.

The sim cases also include ghost robots that drive stored paths and **take balls** (6328's disruptors) and a
practice-only fault injector (a fake block, a fake beach, a Limelight lost for 1 s) (`CHAMPIONSHIP-CODE.md` 9.6 T3;
the sim side belongs to `TEST-PLAN.md`). Every run's summary carries an **AUTO timeline**: each task's start and end
on the sim clock, with its exit (6.1), drawn as bars under the field view so a plan that runs late is obvious; a
task's leftover time carries into the next one (`SIMULATORS.md` 11.1 item 9).

## 17. TeleOp automation

Same controls layout as the StarterBot (user decision), holds not toggles. All three assists give the sticks back on
a hard push (over 60% for 0.15 s), except the FLOWER pull after INSERT (17.2) and the forced park (17.3, decision U2),
which ignores the sticks from its takeover to 0:00.

### 17.1 Auto-score (RT hold, and the AUTO_SCORE mode)

- In AUTO_SCORE mode the robot fires on its own whenever the fire gate passes (`ARCHITECTURE.md` 12); the driver
  drives and collects.
- **RT hold adds a drive:** `ShotSpotChooser` scores each spot and lane for the up CELL by
  `p_hit(spot) x value of the volley / (drive time + volley time)` with the volley value from `VolleyModel` (TeleOp:
  `unmodeledShooters` true, so the value uses only the ball count and the cell side, not the fill), skips spots on a
  blocked edge or inside a spill fall zone, and drives the best one with a join and `DriveToPose`. Lanes are
  preferred when the robot is already moving toward one. It re-chooses only when the up CELL flips, the target is
  blocked, or the robot is pushed more than 6 in off its path.
- **Choices from the predicted pose, with hysteresis** (`CHAMPIONSHIP-CODE.md` 9.5 P7, priority B): spot, return,
  and park choosers score from `p + 0.8 s x v` (where the robot will be, not where it is) and switch to a new choice
  only when it is at least 5% better [TUNE], so a moving robot does not flicker between two spots.
- **Scoring fallback ladder** (`CHAMPIONSHIP-CODE.md` 9.4 D7, priority A; 2910's ladder), one level per shot,
  highest that works:
  1. Auto-score with a fresh fix (the normal case above).
  2. Camera-relative aim on our HIVE's tags when the fused pose is doubtful (the planner's "camera-relative" rate,
     7.3); the tags in view are themselves the fresh fix.
  3. "At known spot X": the driver holds a spot button while the robot sits on a contact-anchor station (a wall
     corner or a FLOWER dock), and the solver's pose view snaps to that station.
  4. Hand shot: turret at 0 deg, preset wheel and hood, still only with a recent fix.
  The level of every shot is logged with its `ShotRecord`, so practice shows which level is carrying the match.
  The ladder itself (levels, buttons, and gates) is defined once, in `PORT-MAP.md` 6.2.2; this list only summarizes
  it. **`NO_RECENT_FIX` stays on every level** (user decision 13): level 2 needs our HIVE's tags in view, level 3's
  snap refuses without a recent fix (README A27 asks whether it may ever shoot without one), and level 4's hand shot
  still needs a recent fix.
- **Gamepad 2 target picker** (research takeaway D11, on by user decision 2026-12-12; `PORT-MAP.md` 6.2.6): when the
  operator has picked a target, RT, LT, or D-pad down drives to the pick instead of the chooser's best spot, element,
  or park spot (17.1 to 17.3). The pick clears when that action ends or after 10 s unused [TUNE]; with no pick the
  choosers work as described here.
- Volley pause after a likely tip is OFF by default in TeleOp (4.2), switchable by `QbTuning`.
- After 0:20 the advisor marks "bank" shots: balls left in the final up CELL score 2 each, so firing everything is
  still right unless a tip cannot be finished; no behavior change, only the cue.

### 17.2 Auto-flower (LT hold)

- `FlowerChooser` lists all four FLOWERs (FLOWERs are neutral in TeleOp), keeps those that are FULL or UNKNOWN,
  scores each by `flowerP x 10 points (4 POLLEN toward tips) / (drive time + the FLOWER_PULL time of 8.6)` minus a
  cost for FLOWERs on the
  opponent half (contact risk) [est], and picks the best.
- **Refusals with a plain reason** (Driver Station line and two rumbles): "Empty the robot first" (held over 0),
  "FLOWER lock: last 60 s" (60 s or less remain plus `FLOWER_UNLOCK_MARGIN_S` 1.0 s), "No FLOWER left", "Shovel
  fault", "Lift up" (the lift goes down first automatically if it can), and "No time: park" (the pull's p90 plus the
  park from the dock no longer fits before the forced park's start, 12.3).
- Drives to the pre-dock pose (join plus leg), then the same `FlowerPullTask` tree as AUTO.
- **Releasing LT (the user's "holds, not toggles" rule is the default):** releasing LT stops the pull at once at any
  stage: before INSERT it cancels; after INSERT the drive stops and the shovel **holds where it is** (no further
  drain motion, no retract) until LT is held again (resume) or B is held (retract). **Proposed exception, waiting for the user
  (decision U-1, README U1):** after INSERT, finish the drain and retract (at most about 2.5 s) even if LT is released,
  because backing out with a loaded shovel can spill balls. It is built behind
  `FLOWER_FINISH_ON_RELEASE` (false) and changes nothing until the user says yes. (FLOWER_PULL itself runs while
  `FLOWER_PULL_ENABLED` is true, its default since 2026-12-12, 19.)

### 17.3 Auto-park (D-pad down hold) and the forced park

- `ParkSpotChooser` picks from Plow, Pmid, Phigh (two headings each) by the partner's declared park spot, live
  occupancy (a stall or a short wall reading near the spot), balls seen on a spot, and drive time; the lift goes down
  first; `DriveToPose` ends inside 1.5 in and 4 deg and holds there (Pedro hold [VERIFY the Pedro 3 hold-point API]).
- Before the forced park, D-pad down is an ordinary hold: release gives the sticks back.
- **Forced park (decision U2, 2026-12-12):** the endgame cue at 1:00, the PARK NOW cue 3 s before the latest safe park
  start, and the takeover at it, with the same chooser and tree; the sticks are ignored until 0:00, and the robot is
  at rest there. Full design in 12.3.

### 17.4 Endgame advisor

`EndgameAdvisor` runs as a low-priority worker job at 60, 30, 20, and 10 s remaining and whenever the held count or
the up CELL changes in the last 60 s. **Its FLOWER logic is the risk-aware endgame policy (decision DEC-12, the user,
2026-12-13):** the endgame FLOWER planner, the synthesis built on the risk-aware policy (kept off the public repo). The max-points and
time-first policies were not chosen; the few ideas the synthesis keeps from them are listed in its section 9. The
advisor runs that file's planning gates G0 to G13 (switch levels, tag before targeting, the park budget, TIP first,
`RISK_MARGIN`), the executor runs G14 before every lob, and the code items are its section (g). With the lob on
(2026-12-12) the match runs at level B (the NECTAR lob) once the lob bench gate is recorded, and at level C (HIVE
shots and PARK) until then or after G3's two-miss degrade; level A waits for a POLLEN lob surface and its own bench
gate. The last-60 s pull ban (`ENDGAME_PULL_OK` false) stays until QA-05 is answered. It scores four options with
the same scorer: finish a tip (needs a fill guess: shown as a range because the partner's shots are unknown), bank
shots (2 each), FLOWER_NECTAR (the planner's G12 plan search), and PARK by its latest start. One Driver Station line shows the best ("NEXT: shoot 4,
then auto park at 0:05"); `Auto/Candidates` shows all four. The advisor never drives the robot; the forced park
(12.3) does, at the time shown, so the advisor drops any option that cannot finish before the forced park's start.

## 18. Kinetic display and beta-test hooks

### 18.1 Topics (names in `config/Topics`)

| Topic | Content | Rate |
|---|---|---|
| `Kinetic.route("Auto/Plan")` | The planned sequence, `.nominal()` for steps after the first | On change |
| `Kinetic.routeStep` | Current step index | On change |
| `Kinetic.targetPose` | The current task's goal pose | On change |
| `Field/PathRef`, `Path/Error` | Pedro's reference pose (the Field widget's compare topic) and the `[x, y, heading]` error with the `poseError` role (G35) | Every loop while a Pedro path drives |
| `Auto/Task`, `Auto/TaskReason`, `Auto/TaskOutcome` | Current task, why it was chosen, how the last one ended | On change |
| `Auto/Candidates`, `Auto/CandidateScores` | Top 3 first tasks and their J (until G12) | On plan |
| `Auto/Hive/FillMeanEq`, `Auto/Hive/TipChance`, `Auto/Hive/UpSide` | Belief summary | 10 Hz |
| `Auto/Park/LatestStartS`, `Auto/Park/SlackS` | ParkGuard | 10 Hz |
| `Auto/Plan/ComputeMs`, `Auto/Plan/Nodes`, `Auto/Plan/Fallbacks` | Planner health | On plan |
| `Field/Blocked` | Blocked edges and partner lanes in their windows (a `Kinetic.field` drawing) | 5 Hz |

All publishing stops in competition mode (R704); the input log keeps everything (`ARCHITECTURE.md` 15).

### 18.2 Beta-test hooks

**Superseded by the re-pin to de5542d (2026-12-14; `KINETIC-PLAN.md` 0.6 wins).** `BetaPrompts` is not built: Queen
Bee's moving OpModes use the pinned public `com.kinetic.KineticTestGuard` directly, and the team-set power cap for
Kinetic's own tests is `Kinetic.tuning.maxPower` (in the pin, not PROPOSE). Older lines in this file that call
`BetaPrompts` BUILD or the power cap PROPOSE are kept as history.

From the final `BETA-TESTS.md` (section 2 tables; ids mapped in `KINETIC-PLAN.md` 0.1): KB-55 (the auto runner
`KineticAuto` and a `pathfindTo` on the real robot, driven by Kinetic's own holonomic controller, not Pedro, with
`Kinetic.chooser` for the alliance and auto; tier C; the KB-55 beta OpModes are the only place any `KineticAuto` call runs, because match code
follows with Pedro (10.2) and picks with `AutoSelector`, since Kinetic choosers return defaults in competition mode,
bug B1; the runner runs with competition mode off and calls `KineticAuto.reset()` first, and its INIT-only B1 step
`QbBeta_55_B1Check` carries Kinetic's workaround picker, `KineticAuto.load` and `setAlliance`, until a pin brings
the 1.10.0 `Options.defaultAuto` and `defaultAlliance`, which then come from `QbTuning`; `KINETIC-PLAN.md` 0.5),
KB-56 (the Pedro adapter on the Field, tier C), KB-57 (Practice Match "Follow the robot", optional, tier C), KB-36
(`Kinetic.targetPose` and the Target outline against the real robot, tier D), and KB-60 (the Estimated AUTO chip and
the measured tip parameters, tier D, dev build from `train-practice2`, 1.10.0). Tier C is the robot on the floor in
clear space; tier D is a field with tags and walls (`BETA-TESTS.md` section 2 headings). Planner pieces in them, all
through `opmodes/beta` and `BetaGuard` (`ARCHITECTURE.md` 14.1; the INIT-only B1 step moves nothing and needs no
`BetaGuard`), and only once Queen Bee is built:

- Live route display while an adaptive plan changes (`Kinetic.route` with `.nominal()` and `routeStep`): a floor
  test, the user present, slow legs (power clamp 0.6).
- A `.kpath` leg edited in the Auto Builder, sent to the robot, and followed by Pedro through the G3 converter: a
  floor test.
- Named commands from an Auto Builder file calling `qb.shoot` with the shooter disabled (`DISABLE_` flags): on blocks.
- `Kinetic.targetPose` from each task's goal (18.1), checked against the real robot at the goal (KB-36), with the
  robot extents set by `setRobotExtents` from `QbConfig`.
- KB-60's "measured on your field" tip parameters: the count of launched pieces that tip the CELL, entered as
  `firstTipLaunches` and `tipThreshold`, is the same field measurement that sets `TIP_THRESHOLD_EQ` and
  `TIP_RAMP_LOW_EQ` (4.2, 19). One test session fills both; the raw counts go to the results file and
  `data/measured.json`, never into Kinetic.

Rules: nothing runs in a match (R704, R904); moving tests run on blocks unless the floor is needed, with the user
present; the Kinetic session drives only the Kinetic app and never starts motion (`BETA-TESTS.md` 1.2 rule 5: the user
or the team's own coding session starts every Kinetic-driven move, after a message); KB-55 is tier C (robot on the
floor in clear space) and runs in `QbBeta_55_*`, the only beta OpModes allowed to call `KineticAuto`; it stops on X, B,
BACK, any other button not in its declared exempt set, the Driver Station STOP, or the end of the AUTO period; results go
to `docs/kinetic-beta-results.md` (raw robot numbers allowed there only). The library copy is identified by commit
and tree hash, never by `VERSION` (`BETA-TESTS.md` 1.1).

**One-person testing (`SOLO-TESTING-SPEC.md`).** The user may run these alone once Kinetic's Phase A lands: the
app's Autonomous runner offers "Start in 5 s" with a forced STOP at the end of the period (its section 4.9), which
fits the planner's floor runs. Phase C (PLANNED on train-solo, not built) would add robot-side guards to Kinetic's own test runner: a
stall and frozen-localizer stop (power at least 0.3 for 0.75 s with the pose under 1 in/s), B and BACK as stops on
either gamepad, A to confirm, and Driver Hub prompts (its section 5). Those never reach a team's own OpMode, so the
Queen Bee layer is `BetaGuard`'s power clamp of 0.6 plus `kinetic/gaps/BetaPrompts` (**BUILD** as a thin adapter, request G42, headed
`KINETIC-GAP G42`; the A-to-confirm prompt, the one button rule, and on floor tests the stall and frozen-localizer
stop with Phase C's numbers; `ARCHITECTURE.md` 14.1). It stays at the Phase C re-pin and goes when a pin carries a public `KineticTestGuard`
(Kinetic's answer to G42); the 0.6 clamp stays, because G26's team-set cap is PROPOSE. The planner adds nothing to it.
Beta OpModes declare only A, so X, B, BACK, and every other button stop (the one button rule). (Match OpModes may use B: `AutoSelector` in INIT, 13.4, and
the FLOWER retract in TeleOp, 17.2. Phase C's stops belong to Kinetic's test runs: the files `SOLO-TESTING-SPEC.md` 5
names are the test runner and the drive and mechanism tests.) This file does not depend on today's Drive Tuning or
Mechanisms page steps, which Kinetic is redesigning (`BETA-TESTS.md` status note).

## 19. Planner configuration (`QbTuning.Planner`)

All `@KineticTunable` with ranges equal to their INIT checks (StarterBot rule). What the annotation does at the pin
(`KineticTunable.java` in `lib/qb-prerelease` 7128e3c; `INTEGRATION.md` 1.1 lists `@KineticTunable` with
`Kinetic.tunablesFromAnnotations`): the robot itself refuses a value outside `[min, max]` with a readable message,
ignores a saved value outside the range at start with a warning, and with `whileRunning = false` refuses a change, a
save, or a revert while an OpMode is RUNNING (INIT is allowed). A bad annotation never throws; the field is published
as undeclared, so `PlannerConfigTest` checks every annotation in this group is valid.

Which values are `whileRunning = false`: the search size and pool (`MAX_DEPTH`, `MAX_CANDIDATES`, `MAX_NODES`,
`MAX_CHANCE_SPLITS`; the node pool is built in INIT), the rule flag `FLOWER_PULL_ENABLED`, the deadline guard
(`PARK_MARGIN_S`, `END_STOP_MARGIN_S`, `GUARD_LEAD_S`, `PARK_SETTLE_S`, `LEAVE_CLEAR_IN`), and `AUTO_SPILL_X_MAX_IN`
(a G402 margin). The scoring weights and detector times may change while running in practice: the worker never reads
them directly (the data-race rule of 4.1), so a change is a logged input through `TuningShadow` and reaches the
worker only inside the next `PlanJob`'s immutable `PlannerConfig`. Saved tunables still load in competition mode
(`INTEGRATION.md` 3(g)), so the values a match uses are the saved ones.

| Name | Start | Mark | Meaning |
|---|---|---|---|
| `MAX_DEPTH` | 3 | TUNE | Tasks per sequence |
| `MAX_CANDIDATES` | 6 | TUNE (8 only after the hub check, 8.3) | Tasks per node |
| `MAX_NODES` | 600 | FIXED cap (2,500 only with the wider search, 8.3) | Node pool size |
| `MAX_CHANCE_SPLITS` | 1 | TUNE (2 only after the hub check, 8.3) | Tip-branch splits per sequence |
| `FLOWER_LOB_ENABLED` | **true** (the user, 2026-12-12) | rule flag (`ARCHITECTURE.md` 9.5) | FLOWER_NECTAR in TeleOp; it still waits for the lob bench gate recorded in `measured.json`, and the endgame FLOWER planner's G3 turns it off for the match after two tagged misses in a row or a make rate under 0.6 |
| `FLOWER_PULL_ENABLED` | **true** (the user, 2026-12-12) | rule flag (`ARCHITECTURE.md` 10.4) | FLOWER_PULL in AUTO and TeleOp; each pull still waits for the shovel bench gate recorded in `measured.json`. When off, M2-32, M2-12, M2-30, and M2-31 lose their FLOWER tail (15.1), shown by `AutoSelector` and the booklet |
| `RHO_PTS_PER_S` | 1.0 | TUNE | Value of a free AUTO second |
| `KAPPA_BANK`, `KAPPA_HOLD` | 0.85, 0.70 | TUNE | Later value of banked eq and held balls |
| `SWARM_INSURANCE_PTS` | 3.0 | TUNE | Extra AUTO PARK value when the partner has no AUTO PARK |
| `COMMIT_BONUS_PTS` | 0.5 | TUNE | Anti-flip-flop bonus |
| `TIP_THRESHOLD_EQ`, `TIP_RAMP_LOW_EQ` | 8.0, 7.0 | VERIFY | Tip model |
| `NECTAR_EQ` | 1.6667 | VERIFY | NECTAR in POLLEN-equivalents |
| `TIP_CONFIRM_S` | 1.6 | MEASURE | Tip seen after the tipping ball's release |
| `TIP_PAUSE_P` | 0.8 | TUNE | Volley pause threshold |
| `TIME_P90_FACTOR` | 1.15 | MEASURE | p90 over mean, until logs give it |
| `PARK_MARGIN_S`, `END_STOP_MARGIN_S`, `GUARD_LEAD_S`, `PARK_SETTLE_S` | 1.0, 0.3, 0.1, 0.3 | TUNE | Deadline guard |
| `LEAVE_CLEAR_IN` | 2.0 | TUNE | End pose clearance from every wall |
| `PLAN_TIMEOUT_MS` | 150 | TUNE | Wait for a plan before the fallback |
| `REPLAN_MIN_INTERVAL_S` | 0.25 | TUNE | Trigger rate limit |
| `STALE_POSE_IN`, `POSE_JUMP_IN` | 4.0, 3.0 | TUNE | Plan validity, bump trigger |
| `STALL_S`, `STALL_SPEED_IN_S`, `BLOCK_HOLD_S` | 0.3, 2.0, 3.0 | TUNE | Blocked path, absolute rule |
| `BLOCK_RATIO`, `BLOCK_RATIO_S`, `BLOCK_RATIO_MIN_IN_S` | 0.45, 0.15, 8.0 | TUNE | Blocked path, ratio rule (9) |
| `BEACHED_TILT_DEG` | 3.0 | TUNE | Beached escape (9) |
| `ARRIVE_HOLD_S` | 0.10 | TUNE | "Arrived" exit (6.1) |
| `NO_REPLAN_IN` | 20.0 | TUNE [est] | No new plan this close to a leg's goal (9) |
| `SHOT_REFUSE_S` | 1.0 | TUNE | Shot refused too long |
| `PARTNER_CLAIM_AVAIL` | 0.1 | TUNE | Availability of a claimed source |
| `AUTO_SPILL_X_MAX_IN` | 61.0 | TUNE (team rule) | Spill pickups in AUTO |
| `FLOWER_UNLOCK_MARGIN_S` | 1.0 | TUNE | Margin on the 60 s FLOWER rules |

Rates and times live in `data/measured.json` (7.3, 8.6), not in `QbTuning`, because they come from logs.

## 20. Budgets

| Where | Item | Budget |
|---|---|---|
| Main thread, every loop | `ReplanTriggers`, `ParkGuard`, `TaskExecutor.tick`, task leaf conditions | 0.2 ms p95 hub [est], 0 bytes |
| Main thread, on post | `WorldSnapshot` copy and Mailbox post | 0.05 ms [est], 0 bytes |
| Main thread, task start | Pedro chain from `LegTable` (and the join); task tree `initialize` (one small `boolean[]` per parallel group, one guard per named leaf, 13.2) | 0.5 ms [est]; allocation counted in the practice budget until Pedro reuse is confirmed |
| Main thread, every tick of a task tree | `KineticCommands` groups and waits | 0 bytes (at the pin, 13.2; `CommandTickAllocTest`) |
| Worker | One plan | 600 nodes (432 leaves), 0 bytes, 100 ms p95 hub, laptop 100 ms / F, late over 150 ms [est] |
| Worker only while RUNNING (main thread only in INIT) | One live Kinetic re-plan (`PathService`) | one call per request, never per loop; grid allocation inside the ratcheted pathfinder allowance; allowed per use only under FL-03's deadline [MEASURE] |
| Worker | One advisor job (TeleOp) | 500 nodes, 20 ms p95 hub [est] |
| Memory | Node pool 600 x about 400 bytes | about 0.24 MB [est] |
| Asset | `legs.bin` both alliances | 0.3 to 0.6 MB [est] |
| Log | `PlanResult` per plan about 200 bytes; triggers and task events | under 50 KB per match |

## 21. Tests

Every test runs in JUnit on the desktop (`ARCHITECTURE.md` 18). "Hard" = fails CI.

| Test | What it checks | Pass line |
|---|---|---|
| `VolleyModelTest` | Known answers in 7.2; outcome probabilities sum to 1; order matters only through the queue | Within 1e-9 of hand values; hard |
| `HiveBeliefTest` | First CELL starts at 5 eq; convolution; "no tip" conditioning (example 14.2); reset on tip; partner fill events | Hand values; hard |
| `TaskScorerTest` | Duration, EP, and next state for each task kind on hand-built worlds; preconditions (G407 shovel rule, 60 s FLOWER lock, G402 spill limit) | Hand values; hard |
| `HorizonSearchTest` | Same snapshot gives the same plan (1,000 random snapshots, run twice and in reverse order of creation); tie order; branch and bound never changes the answer (compared with the unpruned search on 200 snapshots) | Identical results; hard |
| `PlannerBudgetTest` | Node count at most 600 and leaf sequences at most 432 on the worst-case snapshot set (2,500 only once the wider search of 8.3 is on); laptop p95 | Exact count hard; time with a 3x margin in CI |
| `PlannerAllocTest` | 0 bytes per plan after warm-up (ThreadMXBean) | Hard |
| `DeadlineFuzzTest` | 10,000 random worlds and times: every chosen sequence parks by 29.0 s with p90 times; ParkGuard preempts at the right loop on a stepped clock | No miss; hard |
| `PlannerFallbackTest` | Late result, thrown result, stale pose, wrong version, two fallbacks latch | Named behavior; hard |
| `ReplanTriggerTest` | Each trigger fires once per event; rate limit; the deadline is never rate-limited | Hard |
| `LegLibraryTest` | Every stored leg passes `KineticCollision.checkPath` with the 0.5 in center-line margin, both alliances; hash check refuses a changed project | Hard |
| `LegGraphTest` | Blocked edge gives the alternate; hard partner window blocks; soft window adds cost; zero allocation | Hard |
| `PathServiceTest` | A live re-plan with a partner keep-out circle never crosses the circle or the center line; the same request gives the same path; a failed or slow call falls back to the cached leg; two instances on two threads match a single-thread golden (the G22 check) | Hard |
| `TimingModelTest` | The turret re-home time from a known angle (fast then slow, plus detect and back-off: about 5 s from +190 deg), the about 21 s no-angle case, and 0 s for the arithmetic repair | Hard |
| `ForcedParkTest` (decision U2) | On a stepped clock and in the sim: the endgame cue at 1:00 (by the earlier anchor); `forcedStart` and `cueStart` from the formula of 12.3 against hand values; the takeover on the right loop; the sticks, RT, LT, and the picker ignored after it, while the rule stops, jam holds, and reverse buttons still act; lift down and shovel stowed before the drive; a blocked spot gives RETARGET to the next free spot; never a push on a robot over `PARK_PUSH_MAX_S`; a FLOWER pull mid-drain finishes only when it fits, else retracts; trust LOST gives the cue only; `DISABLE_FORCED_PARK` and the U2a cancel give the cue only; at rest (under 0.5 in/s) and unpowered by 0:00 in every seed | Hard; sim: parked at 0:00 in at least 99% of 500 seeds with defense on [est] |
| `JoinCheckTest` | Property test: no accepted join crosses an inflated keep-out (100,000 random segments against a brute-force sampler) | Hard |
| `KineticToPedroTest` | Converted chains within 0.25 in of the Kinetic path; the converted curve swept with the real footprint stays outside every keep-out and inside the center-line margin (10.2) | Hard |
| `CommandTickAllocTest` (the test of `KINETIC-PLAN.md` 17.1, extended to every task tree) | Every task tree ticked 10,000 loops after warm-up at the pin; the same tree re-run with new parameters gives the same leaf order | 0 bytes per tick; hard |
| `TaskExitTest` | Every leaf and every move has the three exits of 6.1 (arrived, time box, stuck), and the time box shrinks with the budget; a leaf that throws is read as FAIL, not success (13.1); every way a task can end, STOP included (`TEST-PLAN.md` T1 `TaskEndingTest`) | Hard |
| `BlockDetectorTest` | Absolute and ratio rules on recorded and synthetic traces: a partner leaning at 40% speed trips the ratio rule; slow finishing moves and leg starts never trip; beached tilt over 3 deg starts the escape; a silent IMU gives "tilt unknown" | Hard |
| `PlannerConfigTest` | Every `QbTuning.Planner` annotation is valid (no field published as undeclared); the `whileRunning = false` list of 19 | Hard |
| `FieldPosesTest` | Dock poses rebuilt from the `FieldConfig` FLOWER numbers (5.1: axis, plate edge D [MEASURE], 226 mm stop) match the node table within 0.01 in, both alliances; park spots overlap the zone; every end pose clears the rail face by `LEAVE_CLEAR_IN` | Hard |
| `RouteLibraryTest` | Every Mode 2 route (M2-30 and M2-31 included, run against their partner timing data), both alliances: validator clean, analysis points, park deadline, LEAVE clearance; no team name in any route or preset | Hard |
| `PartnerModelTest` | Presets P0 to P5 and the M2-30 and M2-31 timing data: `noEighthBallBeforeS` blocks the ball that would make the 8th; `partnerParkByS` delays our PARK | Hard |
| `ChooserTests` (`ShotSpotChooser`, `FlowerChooser`, `ParkSpotChooser`) | Refusals with reasons (including "No time: park"); occupied park spot, the partner's spot, and a spot with balls on it skipped; the picker's park target wins when free; `ParkSpotSearch` used only when all three are blocked; 60 s lock; neutral FLOWERs | Hard |
| `ReplayParityTest` (AUTO golden logs) | Mode 1 logs with worker results replay bit for bit, including a fallback case | Hard |
| `AutoSimRegressionTest` | 20 fixed seeds per start and preset for Mode 1 and the top Mode 2 routes: mean and foul count inside a band; park rate 1.0 | Every pull request |
| `AutoFaultSimTest` | One fault each: bump at 8 s, partner parked in the corridor, partner leaning on us at 40% speed (ratio rule), beached on a spill ball, a ghost robot that takes 2 GARDEN balls, hit chance 0.5, Limelight dropout during the tip window, EH lost at 12 s, turret zero lost (the re-home runs when nothing fires, and SHOOT returns after it), worker throws | Parked by 30 s, no G402, G407, or G409 flag from the referee; hard |
| `AutoSpinSimTest` (2026-12-14; `TEST-PLAN.md` 6.14) | The ten auto-spin race scenarios R1 to R10 with Mode 1 and the top Mode 2 routes: gyro zero while handled, bump after the zero, carried in the air, PLAY during a zero, Pinpoint restart in INIT and mid-AUTO, scattered bad reads, slow drift, IMU ESD; and the planner in `HOLD` plans no motion | No turn in place in any seed; each run drives its route or holds with the named reason; hard |
| `MonteCarloModeTable` | 500 seeds per start and preset (section 16) | Nightly or by hand; feeds the booklet |

Milestones (from `ARCHITECTURE.md` 22): M6 brings Mode 2, the executor, the named commands, `KineticToPedro`,
`buildLegs`, `RouteLibraryTest`, and `KineticToPedroTest`. M7 brings everything else in this file, ending with the
Monte Carlo table. The TeleOp choosers land with M5 (superstructure and TeleOp) using a stub scorer, and switch to
the real scorer in M7.

## 22. Risks

| # | Risk | Handling |
|---|---|---|
| P1 | The tip threshold, ramp, and NECTAR weight are wrong | All [VERIFY] config; the sim's referee uses its own "true" values drawn around them, so the planner is tested against the wrong guess too; measure on a calibrated HIVE |
| P2 | Hit chances in the rates table are optimistic | Log every shot (`ShotRecord`); update `measured.json` after each practice; the Monte Carlo runs at 0.6 to 0.9 |
| P3 | The planner flip-flops between nearly equal plans | Commitment bonus; triggers rate-limited; replay shows each switch with its reason |
| P4 | Hub planning time over 100 ms | Node cap levers (8.3); predictive posting hides most of it; fallback after 150 ms |
| P5 | The partner does not follow its preset | Claims are probabilities; live blocks and yields; "liar partner" sim cases |
| P6 | Spill positions and settle times are guesses | Webcam groups when available; sweep yields are low on purpose; film a real tip |
| P7 | Pedro path objects allocate | Build at task start only; practice budget; ask about reuse [VERIFY] |
| P8 | Shovel v2 timings and the drain rate are unknown (no spec yet) | v1 placeholders marked [WAIT SHOVEL-SPEC-v2]; the v2 bench test sets them; FLOWER tasks drop out of the menu if the shovel is disabled |
| P9 | A Mode 2 route is better than Mode 1 at an event | Section 16 rule; the booklet names it |
| P10 | Live Kinetic planning is too slow on the hub, or a re-pin breaks Kinetic's G22 thread statement (the two-thread test fails) | The leg library is the fallback; live calls run on the main thread only in INIT, never on the OpMode thread while AUTO or TeleOp is RUNNING (the one pathfinder rule, 10.2); time windows stay in `LegGraph` (BUILD, request G31) |
| P11 | A re-pin changes a fact this file read in the pinned source (13.2, 19) | `CommandTickAllocTest` and `PlannerConfigTest` fail first; section 25 lists the facts to re-check |
| P12 | The dock poses rest on the eval's 226 mm stop and the [MEASURE] FLOWER numbers in `data/field.json` | `DockController` ends on contact, not on the pose; the pose is the check target; `FieldPosesTest` rebuilds them from the numbers |

## 23. Open decisions

For the user (new in this file; `ARCHITECTURE.md` section 24 lists the others):

1. **U-1 FLOWER pull after INSERT (a proposed exception to "holds, not toggles"):** may the TeleOp FLOWER pull finish
   its drain and retract (at most about 2.5 s) after LT is released, with only B to abort? Until the user answers,
   the strict hold applies (release stops the pull and holds the shovel, 17.2).
2. **U-2 Automatic TeleOp park: decided 2026-12-12** (the user: "park time is cue at start of endgame with LEDs and
   then forced park (can override driver controls to ensure park points)"). Applied in 12.3 and 17.3. Still open,
   from it: **U-2a**, the one deliberate cancel (gamepad 2 View held 1 s; default: keep it).
3. **U-3 Partner presets:** are P0 to P5 the right short menu for INIT? Routes 30 and 31 are now ported as generic
   routes M2-30 and M2-31 with the partner timing as INIT data and no team named (15.1). Recommended: keep it generic;
   known partners' numbers live only in the drive team's printed booklet, never in the repo (it is public).
4. **U-4 Mode 2 ports:** is the list in 15.1 right, and is the new shovel tail on M2-12 welcome?
5. **U-5 Volley pause:** keep the pause after a likely tip ON in AUTO and OFF in TeleOp?

For the Kinetic session (generic wording, round numbers, no team names; goes to `kinetic-requests.md`):

1. **G31 (was AP-1), filed 2026-12-11:** partner and dynamic obstacles in the pathfinder, with time windows (for
   example a box that is blocked from 8 to 14 s), for an adaptive auto that re-plans after each task around a
   partner's declared lanes. Not planned by Kinetic, so BUILD here; grid reuse and thread safety are G21 and G22.
2. **Merged into G12 (was AP-2):** a planner view that can show 3 candidate next tasks with scores and the chosen
   sequence's undecided steps, plus a "why" text per step.
3. **Answered 2026-12-12 from the pinned source, no request needed:** `KineticCommands` trees allocate nothing per
   tick and can be re-run after `initialize` (13.2). If this was filed in `kinetic-requests.md`, it can be closed
   there with that note.

## 24. Changes needed in ARCHITECTURE.md

**Resolved 2026-12-11.** Every item below is applied or rejected in `ARCHITECTURE.md` 25 (the merge ledger). Item 9's
sequence count is replaced by the one plan budget of 8.3 (432 leaves, 600 nodes).

1. **Header and section 0:** the three Kinetic files are FINAL (applied).
2. **Section 4, package tree:** add `game/SourceModel`; add to `auto/plan` `WorldSnapshot`, `VolleyModel`,
   `RatesTable`, `RiskModel`, `ParkGuard`, `ReplanTriggers`, and `PlanResult` (split from `PlanJob`); add
   `auto/exec/tasks/` with the ten task builders; add to `auto/paths` `LegGraph`, `BlockMap`, and `JoinCheck`; add
   to `teleop` `ShotSpotChooser`, `FlowerChooser`, `ParkSpotChooser`, and `EndgameAdvisor` (or say `Assists` holds
   them).
3. **Section 21, class list:** the one-line entries for the classes in item 2; `HiveModel` gains "fill as a 31-bin
   table in thirds of a POLLEN-equivalent, with no-tip conditioning".
4. **Section 5.2, worker jobs:** add a fourth job kind, the TeleOp `EndgameAdvisor` (lowest priority, at most 500
   nodes).
5. **Section 9.4, fire reasons:** add `TIP_PENDING` (volley paused after a likely tip, 6.2 here).
6. **Section 10.4, interlocks:** add "FLOWER pulls are refused when 60 s or less remain plus a margin (G418 risk
   with NECTAR on top; shovel evaluation)"; the current table locks only NECTAR into a FLOWER.
7. **Section 11.1, leg library:** replace "about 20 key poses per alliance ... two alternates that avoid the usual
   partner lanes" with "a graph of about 24 key nodes per alliance, every usable node pair built by Kinetic at build
   time in two lift-state time tables, chosen on the robot by `LegGraph` with time-windowed partner lanes and live
   blocks (BUILD, request G31)" (applied as live planning with the library as the cache).
8. **Section 11.1, hand-off:** `Handoff` also carries the HIVE belief, the source and FLOWER beliefs, and the partner
   answers (TeleOp choosers use them).
9. **Section 11.2, tasks:** add COLLECT SPILL and SEEN, RELOCALIZE, HIDE (Mode 2), and FLOWER_NECTAR (on by default
   since 2026-12-12); state
   that a SHOOT chooses its ball count `n` and may pause after a likely tip; "about 500 sequences" becomes "at most
   2,048 leaf sequences in a 2,500-node pool, with up to 2 tip-chance splits".
10. **Section 11.3, port order:** add M2-12 with the optional shovel tail, and list the ten adaptations of 15.1 here
    by reference.
11. **Section 14, integration map:** add the row "Partner and dynamic obstacles: BUILD (request G31)"; note AP-2 as
    merged into G12 (applied).
12. **Section 18, tests:** add `PlannerBudgetTest`, `PlannerAllocTest`, `DeadlineFuzzTest`, `JoinCheckTest`,
    `LegGraphTest`, and `AutoFaultSimTest` to the hard families.
13. **Section 24, open decisions:** add U-1 to U-5 from section 23 here.

**From the 2026-12-12 reconciliation.** Items 14 and 15 are applied in the second pass (`ARCHITECTURE.md` 10.2 and
6.2; verdicts in 25.9).

14. **Section 10.2, `ShovelMachine` row (DRAIN):** keep "about 10 deg, tunable 4 to 16", and add "never past
    `DRAIN_TILT_MAX_DEG`, start 10 deg (the wall bracket can touch a wall-ward column near that tilt; the contact angle is
    measured at the bench on a real FLOWER, [MEASURE bench]) [VERIFY bench]; the no-start recovery's extra 1 deg is capped by it" (6.4 here). Add `DRAIN_TILT_MAX_DEG` to the
    shovel's constants with a VERIFY mark.
15. **Section 6.2, `WebcamIO` row, and the `Vision` ball groups:** each group carries a shape (lane, cluster, or
    single), which `CollectSeenTask` uses to pick its pickup move (4.3 here; championship P5, priority B).

## 25. Reconciliation log (2026-12-12)

Inputs, all read in full where this file uses them: `INTEGRATION.md`, `ROADMAP.md`, and `BETA-TESTS.md` (each
STATUS: FINAL, pin `lib/qb-prerelease` 7128e3c, library tree 7eaa9c5); `SOLO-TESTING-SPEC.md` (revision 2,
2026-12-11); `SIMULATORS.md` 11 and 12; `CHAMPIONSHIP-CODE.md` 9 and 10; the field and FLOWER
measurements of that date (replaced on 2026-12-14 by game-manual values, `data/field.json`); `MANUAL-TU13.md` (TU13
changes no rule). Where a final file names a
class but not the detail this file needs, the detail was read in the pinned source, read only.

### 25.1 Marks

Every [VERIFY against INTEGRATION.md], [VERIFY against ROADMAP.md], [VERIFY against BETA-TESTS.md], and field
[VERIFY] mark is resolved; the field numbers are now game-manual values with [MEASURE] items (`docs/FIELD-MEASURE.md`).
**None is left.** Where the facts now live:

| Topic | Section here | Source |
|---|---|---|
| Pin, copy, and check; tag rules | 0, 2 | `INTEGRATION.md` 0 and 2.2 to 2.5; `ROADMAP.md` "Read this first", 3, and 4; `ARCHITECTURE.md` 0 |
| Live planning, keep-outs, partner circle | 2, 10.2 | `INTEGRATION.md` 3(c) and 5 (partner obstacles "Not planned", a gap); `ROADMAP.md` 4 item 2 |
| `pathfindTo` drives with Kinetic's controller | 1, 2, 10.2, 18.2 | `ROADMAP.md` 4 item 3; pinned `KineticAuto.java` 816-821 and `PathfindCommand` |
| Kinetic path to Pedro mapping | 2, 10.3 | `ROADMAP.md` 4 item 2; `INTEGRATION.md` 3(d) (no adapter hands a path to a Pedro `Follower`) |
| Frames, alliance, units in degrees | 10.2 | `INTEGRATION.md` 4.1 ("Alliance", "Exceptions in degrees"); pinned `KineticPathfinder.find` |
| Own OpMode, not `KineticAutoOpMode` | 13.1 | `INTEGRATION.md` 1.3; `ROADMAP.md` 4 item 3 |
| Command trees: allocation, reuse, clock, thrown children | 13.1, 13.2 | `INTEGRATION.md` 1.1 (classes); pinned `KineticCommands.java`, `KineticNamedCommands.java` |
| `@KineticTunable` rules; saved tunables in competition mode | 19 | pinned `KineticTunable.java`; `INTEGRATION.md` 3(g) |
| Practice-match scoring and the AUTO estimate | 2 | `ROADMAP.md` 3 ("Paths, autos, and commands") and 4 item 3 |
| Beta tests and safety rules | 18.2 | `BETA-TESTS.md` 1.1, 1.2, and 2 (KB-36, KB-55, KB-56, KB-57, KB-60) |
| One-person testing | 0, 2, 18.2 | `SOLO-TESTING-SPEC.md` 4.9 and 5; `ARCHITECTURE.md` 0 and 14.1 |
| Field positions: GARDEN, FLOWER axes, HIVE frame and axis, LOADING ZONE, walls and rails, center line | 4.3, 5 | `data/field.json` (Competition Manual TU13 9.2 to 9.7, FAC, EFG; [MEASURE] items in `docs/FIELD-MEASURE.md`) |
| FLOWER dock depth, plate and bracket keep-outs, tilt limits, ball-1 offset | 5.1, 5.2, 6.4 | Competition Manual TU13 9.7; [MEASURE] on a real FLOWER and at the bench |
| CONTROL is transitive (G407), G418 | 6.4, 6.1 | `MANUAL-TU13.md` 2 items 3 and 4 |

Marks kept on purpose, because no input can settle them: the tip threshold, ramp, and NECTAR weight (a calibrated
HIVE); spill geometry and timing (film a tip); the GARDEN corner routine taking all 4, the drain tilt and
`DRAIN_TILT_MAX_DEG`, a mid-tilt retract, and the real base-plate height (bench and a real field FLOWER); which shield
face touches the rail (shield CAD); the 90 mm blade catching an off-center ball 1 (CAD); lifting the stack under G418
(the Q&A); the Pedro 3 heading interpolation, hold-point, and path reuse APIs (Pedro, not a Kinetic file); the
flywheel spin-up at the new belt; partner timing (each event); and decision 9 (the user).

### 25.2 Facts read in the pinned source (re-check at every re-pin)

| # | Fact at 7128e3c | Used in | Caught by |
|---|---|---|---|
| 1 | `KineticCommands` groups allocate nothing per tick; `parallel`, `race`, and `deadline` make a `boolean[]` in `initialize`; a `named` leaf wraps a new guard per start; `initialize` resets a tree; a registered command is returned as itself; there is no timeout, `select`, or `defer` | 13.2, 20 | `CommandTickAllocTest` |
| 2 | `KineticCommands.setClock` is one static clock read through `nowS()`; a child that throws counts as finished | 13.1 | `TaskExitTest`, `ReplayParityTest` |
| 3 | `@KineticTunable`: the robot refuses out-of-range values, ignores an out-of-range saved value at start, refuses changes under `whileRunning = false` while RUNNING, and publishes a bad annotation as undeclared without throwing | 19 | `PlannerConfigTest` |
| 4 | `KineticPathfinder.find(name, sx, sy, sDeg, gx, gy, gDeg, project, alliance, autoPeriod)` takes and returns the project frame, works in the pedro frame inside, never flips, never throws (errors come back in `Result`) | 10.2 | `PathServiceTest` |
| 5 | `KineticAuto.pathfindTo` returns a command that plans and then follows through `KineticDrivetrain` | 2, 10.2 | `ArchitectureTest` (no `KineticAuto.start` anywhere outside `QbBeta_55_*`, the KB-55 exception; `KINETIC-PLAN.md` 3.3 and 4) |
| 6 | `KineticProject` has public constructors that take a keep-out list | 10.2 | `PathServiceTest` |
| 7 | `find`'s `KineticPath` holds cubic waypoints (anchor `ax`, `ay`; `prev` and `next` handles, null meaning the anchor) | 10.3 | `KineticToPedroTest` |

### 25.3 Contradictions fixed

1. **`KineticAuto.pathfindTo` was listed as a live planning call** (1 item 6, 2, 10.2). It plans and then follows with
   Kinetic's own controller (`ROADMAP.md` 4 item 3; pinned source), so it would fight Pedro and needs
   `KineticAuto.start`, which the executor never calls. Match code now uses `KineticPathfinder.find` only, as
   `ARCHITECTURE.md` 5.2 and 11 and `KINETIC-PLAN.md` 0.1 (G21) and 16 already say; `pathfindTo` runs only in KB-55.
   The frames bullet of 10.2 now describes `find` (project frame in and out, no flip) instead of `pathfindTo`'s flip.
2. **Thread rule:** section 2 and risk P10 said live calls run "on the main thread in TeleOp". The one pathfinder rule
   (`ARCHITECTURE.md` 5.2, 10.2 here) allows the main thread only in INIT.
3. **One-person guards tag:** "WAIT (no release named yet)" broke this file's own "no release-not-named tag" line. It is
   now **WAIT (SOLO Phase C re-cut)**, request G26, for Kinetic's own test OpModes only; Queen Bee's own OpModes use
   `kinetic/gaps/BetaPrompts`, **BUILD**, request G42, headed `KINETIC-GAP G42` (second pass; `ARCHITECTURE.md` 0 and
   14.1; `SOLO-TESTING-SPEC.md` 5).
4. **`DRAIN_TILT_MAX_DEG` started at 11 deg,** possibly past a FLOWER contact limit, and that angle is
   unmeasured ([MEASURE bench]). It now starts at 10 deg, and the recovery's extra
   1 deg is capped by it (6.4).
5. **Shot-spot ranges mixed two bases** (S1 from the turret axis, R2 and FRdock from the robot center). All are now from
   the turret axis to the aim point (5.3); 5.1 and 5.3 hold the ranges at the manual defaults.
   The LA lane's start was 43 deg off the CELL axis, outside the 30 deg team cone, so the lane fires only from x 42 on.
6. **Section 25 was cited** (header, 0, P11) **but missing.** This is it.

**FLOWER docking poses (updated 2026-12-14 to the game-manual field values).** FWdock (12.90, 48.0, 180) and FRdock
(48.0, 131.10, 90) rebuild from the FLOWER axes in `data/field.json` ((2.0, 48.0) and (48.0, 142.0) at the [MEASURE]
defaults), the base plate's field edge D from the axis ([MEASURE on a real FLOWER]; 2.0 in until then), and the
shovel's knuckle front at robot x 226.0 mm (`gravity-ramp-shovel.md` 3.1): D + 226 mm from the axis, square to the
wall, on the axis line; the pre-docks are 300 mm (11.81 in) farther out. The blue poses follow by the half turn. The
plate and bracket keep-outs of 5.2 use the same [MEASURE] items. The start poses S1 to S4 sit inside the legal start
wall segments, which clear the red-wall FLOWER bracket (y 44 to 52 at the defaults: 48 +/- half of
`flower.bracketAlongWall`) and the LOADING ZONE tape (y 96.5 to 119.5).

### 25.4 Research takeaways applied

| Takeaway | Priority | Where here |
|---|---|---|
| `CHAMPIONSHIP-CODE.md` 9.5 P1, ratio block test | A | 9 (blocked path), 11, 19, `BlockDetectorTest` |
| P2, beached escape (needs the IMU burst of L3) | A | 9, 11, 19, `BlockDetectorTest` |
| P3, three exits on every move and task, logged | A | 6.1, 13.1, `TaskExitTest` |
| P4, time box from the remaining budget; stop where LEAVE is legal | A | 6.1, 8.4, 11 |
| P5, `COLLECT SEEN` pipeline: 3D ray, memory, re-look, path types, time cap | B | 4.3 (path types added this pass), 6.1 |
| P6, geometry-crossing leg ends; return to the closest shot spot | B | 9, 8.7 |
| P7, predicted-pose choices with hysteresis | B | 17.1 |
| P8, INIT questions per mode, start delay, "no camera", echo line | B | 13.4 |
| P9, Mode 2 routes get the same reflexes | B | 15.1 item 11 |
| P10, along-track and cross-track error logged; no new plan in the last 20 in | A | 9, 10.3 |
| 9.4 D7, scoring fallback ladder, level logged per shot | A | 17.1 |
| 9.6 T1, every way a task ends, STOP included | A | 21 (`TaskExitTest`) |
| 9.4 D11, gamepad 2 target picker (on, user decision 2026-12-12) | B | 17.1; buttons in `PORT-MAP.md` 6.2.6 |
| 9.4 D12, velocity-seeded roads | B | 10.2; `PORT-MAP.md` 8.3 and 8.5 (`RoadSeedTest`) |
| 9.5 P11, re-plans use D12's seeding, turn angle logged | B | 9, 10.2 |
| `CHAMPIONSHIP-CODE.md` 9.7 O3, INIT checks `PLACED`, `PLAN_STABLE`, `BATTERY_REST` | A / B | 13.4 (mirrors `ARCHITECTURE.md` 7.1) |
| 9.6 T3, ghost robots that take balls, practice fault injector (sim side in `TEST-PLAN.md`) | B | 16, 21 (`AutoFaultSimTest`) |
| 5.7, check the final smoothed curve with the real footprint | (practice) | 10.2, `KineticToPedroTest` |
| 9.8, no waits without a timeout, no follower that ends only on time | (do not copy) | 6.1, 13.2 |
| `SIMULATORS.md` 11.1 item 9, AUTO timeline in the run summary, leftover time carried | (sim) | 16 |
| `SIMULATORS.md` 11.4 item 1, one injected clock | (sim) | 4.1 (the planner reads no clock), 13.1 (`setClock` from the logged loop clock) |

Kinetic-side takeaways that touch this file (`CHAMPIONSHIP-CODE.md` 10 K4, K10, K11, and K12; `SIMULATORS.md` 12
item 34) are generic features for Kinetic to weigh. None is on the final `ROADMAP.md`, so the Queen Bee versions above
stay BUILD and nothing here waits for them.

### 25.5 At the next re-pin

Re-check the seven facts of 25.2 (the named tests fail first), re-read `BETA-TESTS.md` for revised KB steps once the
one-person pages land (its status note), and when a re-cut carries `SOLO-TESTING-SPEC.md` Phase C, re-check that
`BetaPrompts` still uses Phase C's buttons and numbers and remove nothing (18.2); it goes when a pin carries a public
`KineticTestGuard` (request G42). At the pin that carries the B1 fix (1.10.0), both KB-55 OpModes take
`Options.defaultAuto` and `defaultAlliance` from `QbTuning`, and the B1 picker goes.

### 25.6 Kinetic's answers to the requests (`REQUESTS.md`, FINAL, 2026-12-12)

Kinetic's reply file is FINAL; every verdict is in `kinetic-requests.md`, "Kinetic's answers", and the design-wide
changes in `KINETIC-PLAN.md` 0.5. What changed in this file:

1. **Auto selection and B1 (a conflict, resolved).** Kinetic confirmed B1 (choosers return their code default in
   competition mode; fix in 1.10.0 with `KineticAuto.Options` `defaultAuto` and `defaultAlliance`) and suggested a
   picker in the team's own OpMode that calls `KineticAuto.load(name)` and `setAlliance(a)`. Queen Bee's match AUTO
   never asks Kinetic which auto to run, so B1 cannot reach a match and `AutoSelector` stays BUILD (2). `AutoSelector`
   also drops its one `KineticAuto.setAlliance` call, so the rule "`KineticAuto` only in the KB-55 beta OpModes" now
   holds with no exception; the picker lives in KB-55's INIT-only B1 step (18.2).
2. **Thread safety (G22).** Kinetic's statement makes `KineticPathfinder.find` and the other planning classes safe on
   the worker now; the two-thread test in `PathServiceTest` stays as a re-pin check (2, 10.2, risk P10).
3. **Path trail (G35).** Pedro's reference and the `[x, y, heading]` error are drawn now through a compare topic and
   the `poseError` role (10.3, 18.1); along-track and cross-track numbers stay BUILD.
4. **Test guards (G26, G42).** Phase C is PLANNED on train-solo; `BetaPrompts` is a thin adapter with Kinetic's
   proposed `KineticTestGuard` signature, removed when a pin carries that class; the 0.6 clamp stays (18.2, 25.5).
