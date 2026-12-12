# Queen Bee AUTO planner and match automation

Status: DESIGN SPEC, 2026-12-11. No code yet. This file details section 11 of `ARCHITECTURE.md` (AUTO) and the
TeleOp assists in its section 12. Where this file needs `ARCHITECTURE.md` to change, the change is listed in section
24, not made silently.

Robot: Queen Bee, FTC team 38063's 2026-27 BIOBUZZ robot (concept H with the gravity-ramp shovel). Rules:
Competition Manual TU13, which changed no rule from TU12 (`proposal/h/field/MANUAL-TU13.md`).

## 0. How to read this file

**Marks** (same as `ARCHITECTURE.md`): [VERIFY] = not measured or checked yet. [est] = an estimate. [TUNE] = set on
the robot or in the sim. [MEASURE] = the team measures it. [VERIFY with the user] = a decision the user has not made.

**Kinetic gates.** On 2026-12-11 the Kinetic session's Queen Bee handoff files `INTEGRATION.md`, `ROADMAP.md`, and
`BETA-TESTS.md` all say STATUS: FINAL, for the pin `lib/qb-prerelease` at commit 7128e3c (library tree 7eaa9c5). This
file now follows them. `KINETIC-PLAN.md` section 0.1 holds the reconciliation: the pin, the gap-to-tag table that
overrides any older tag, and the map from the old QB-BT test ids to Kinetic's KB ids. A [VERIFY against
INTEGRATION.md] mark left here means "check this one call shape in the pinned source when the code is written"; a
[VERIFY against ROADMAP.md] mark means "re-check at the next re-pin".

**Capability tags** (defined in `ARCHITECTURE.md` section 0): INTEGRATE, WAIT 1.9.0 or WAIT 1.10.0, BUILD. No tag says
"release not named". This file's old requests are filed: AP-1 is G31 (partner and dynamic obstacles, BUILD here) and
AP-2 is merged into G12 (BUILD here).

**Frame and units.** Field numbers in this file are in the team's red frame, in inches, because the rules notes and
the StarterBot routes use it: origin at the inside corner of the red ALLIANCE wall and the audience wall, +x toward
the blue wall, +y away from the audience, heading 0 = +x, counterclockwise positive. Blue is the half turn
`(141.348 - x, 141.348 - y, h + 180)`. Inside the code every length is in meters and every angle in radians with a
unit suffix (`xM`, `headingRad`); `game/FieldGeometry` converts the inch tables once at class load, and
`game/FieldFrames` is the only place that touches Pedro or Kinetic frames. Robot poses are the footprint center
(QbConfig robot origin), not the mecanum spin center 47.5 mm behind it.

**Public repo.** This file will be public. It holds measured field numbers only (no official field CAD and nothing
derived from it as a model), no email address, no local user paths, and no other team's name or number.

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
   not a task. FLOWER_NECTAR exists but is switched off until the Q&A answers.
4. **The tip model is a probability, not a count.** Each volley is scored by enumerating every hit-or-miss outcome
   (at most 16 for 4 balls) against a tip threshold of 8 POLLEN-equivalents with a 7-to-8 ramp. This is what makes the
   planner hold a ball, fetch own NECTAR from a spill for TIP 2, or bank balls for TeleOp.
5. **Always park in time.** A sequence that cannot reach a legal end (parked, off every wall, flywheel stopping by
   29.7 s) is never scored. `ParkGuard` checks the latest park start every loop on the main thread and preempts any
   task, planner or not.
6. **Paths: Kinetic plans live, Queen Bee picks, Pedro follows.** Kinetic's pathfinder plans on the robot on the fly
   (the user's answer): re-plans and goals that are not stored nodes (spills, seen balls, a detour around a partner
   shown as a keep-out circle) use `KineticPathfinder.find` or `KineticAuto.pathfindTo`. A desktop-built graph of legs
   between about 24 key nodes per alliance is the cache and fallback and gives the leg times. `LegGraph` adds
   time-windowed partner-lane costs and live blocks, `KineticToPedro` (BUILD) hands paths to Pedro, and short
   finishing moves use `DriveToPose` and `DockController`.
7. **Recovery is part of every task.** A missed pickup tries the next ball, a missed tip updates the fill
   probabilities, a bump re-plans from the live pose, a blocked lane marks the edge blocked for 3 s, and a dead
   device removes the tasks that need it.
8. **Mode 2 is the ported StarterBot route library** (routes 3, 5, 10, 11, 12, 18, 26, 28, the 32 pattern, and the
   partner-timed routes 30 and 31 as generic routes), rebuilt for the turret, the corner intake, and the shovel, run by
   the same task code.
9. **TeleOp reuses the same pieces:** auto-score picks a spot or lane with the planner's scorer, auto-flower picks a
   FLOWER and docks nose-in, auto-park picks a free spot in the LOADING ZONE, and a park cue fires at the latest
   park time. All are holds on the StarterBot's buttons.
10. **Tests decide the event mode.** Mode 1 is the event default only if the sim shows it beats the best Mode 2
    route on both the mean and the worst 10% for every start and partner preset.

## 2. Capability tags for this file

Tags follow `KINETIC-PLAN.md` 0.1.

| Capability | Tag | Why |
|---|---|---|
| Planner: task values, tip model, search, partner model, recovery rules | BUILD | Game-specific (BIOBUZZ points, HIVE, FLOWER, G-rules). Never goes into Kinetic. |
| Live path planning on the robot (re-plans, spills, seen balls, partner detours) | INTEGRATE | `KineticPathfinder.find`, `KineticAuto.pathfindTo` (`INTEGRATION.md` 3(c)); main thread in TeleOp assists and INIT, worker after the G22 test (10.2). |
| Partner as a moving obstacle in a re-plan | BUILD (request G31) | A `KineticKeepOut.circle` at the partner pose in a copy of the `KineticProject` per re-plan (`ROADMAP.md` item 2); Kinetic plans no partner or dynamic obstacles. |
| Leg library geometry and times (cache and fallback) | INTEGRATE (desktop build time) | `KineticPathfinder`, `KineticTrajectoryGenerator`, `KineticCollision`, keep-outs in `kinetic.project.json`. |
| Time-windowed partner-lane costs and live blocks (`LegGraph`, `BlockMap`, `JoinCheck`) | BUILD (request G31) | Kinetic's pathfinder has keep-outs per alliance and AUTO-only, but no time windows; Queen Bee keeps these costs. |
| Kinetic path to Pedro chain | BUILD (requests G3, G17, G18) | `KineticToPedro`, as in `ARCHITECTURE.md` 11.1; no Kinetic converter is planned. |
| Task command trees, named commands | INTEGRATE | `KineticCommands`, `KineticNamedCommands`, `setClock`, ticked by `TaskExecutor`. Small Queen Bee command core if trees allocate per tick. |
| Plan preview and live route | INTEGRATE | `Kinetic.route(...).nominal()`, `Kinetic.routeStep`, `Kinetic.targetPose`. |
| Planner candidate view | BUILD (request G12, with AP-2 merged) | `Auto/Candidates` and `Auto/CandidateScores` topics. |
| Mode 2 legs in the Auto Builder | INTEGRATE | `.kpath` files read with `KineticPath.parse`. Whole routes as `.kauto` are not planned (G3 and G13 are BUILD). |
| Mode 2 route data, validator, analysis | BUILD | Ported StarterBot code (`ARCHITECTURE.md` 11.3). |
| Auto selection in INIT | BUILD | `AutoSelector`; Kinetic choosers return defaults in competition mode (bug B1). |
| Practice-match scoring and match tools | WAIT 1.10.0 (item/practice2) | The sim referee that scores planner runs is BUILD (game-specific). |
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
| `game` | `FlowerModel` | Which FLOWERs are full, emptied, or unknown, and the shovel lock. |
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
| `auto/plan` | `ParkGuard` (new) | Latest park start, preemption, end-of-AUTO sequence. |
| `auto/plan` | `ReplanTriggers` (new) | Event bits that ask for a new plan, rate-limited. |
| `auto/paths` | `LegLibrary`, `PathService` | Live Kinetic re-plans with the partner keep-out circle; desktop build of the leg graph. |
| `auto/paths` | `LegGraph` (new), `BlockMap` (new), `JoinCheck` (new) | Leg choice from the cache, time-windowed costs, live blocks, straight-join check (BUILD, request G31). |
| `auto/paths` | `KineticToPedro`, `RoutePublisher` | Converter (BUILD, request G3); route display. |
| `auto/exec` | `TaskExecutor`, `QbCommands`, `AutoSelector`, `Handoff` | Runner, named commands, INIT picker, AUTO-to-TeleOp hand-off. |
| `auto/exec/tasks` (new) | `ShootTask`, `CollectGardenTask`, `CollectSpillTask`, `CollectSeenTask`, `FlowerPullTask`, `WaitTipTask`, `ParkTask`, `RelocalizeTask`, `HideTask`, `MoveTask` | One command-tree builder per task kind, built once in INIT and reused. |
| `auto/routes` | `Step`, `StepKind`, `Route`, `RouteLibrary`, `RouteFlip`, `RouteValidator`, `RouteAnalysis` | Mode 2 data and checks. |
| `teleop` | `Assists` plus `ShotSpotChooser`, `FlowerChooser`, `ParkSpotChooser`, `EndgameAdvisor` (new) | TeleOp automation on holds. |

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
| Sources | `gardenSlotP[4]`, `flowerState[2]` with `flowerP[2]`, `spill[2]` (count mean, own NECTAR mean, center, radius, readyS), `seen[4]` (x, y, type, ageS) | `SourceModel`, `FlowerModel` | See 4.3. AUTO keeps only our half. |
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
| GARDEN (our color, 4 POLLEN at x 1.40, 4.29, 7.18, 10.07, y 1.40) | `gardenSlotP[i]` = chance slot i still holds a ball: starts 1.0 each, or `PARTNER_CLAIM_AVAIL` 0.1 if the partner claims it | Our pickup counts (S2) after `CollectGardenTask`; webcam view on approach (later milestone); time (opponents may take from our GARDEN in TeleOp: no decay in AUTO, G402) |
| FLOWERs on our half: red wall (2.634, 47.281), rear (47.281, 138.714) | `flowerState` FULL, EMPTIED, UNKNOWN; `flowerP` = chance it still holds 4 | Our pulls; partner claims; an UNKNOWN FLOWER counts 0.7 [est] |
| Spills | Up to 2 clusters: count mean (from the tipped CELL's fill table at the tip), own NECTAR mean (the 3 staged NECTAR in the first spill), center and radius, `readyS` = tip time + fall 1.0 s + settle 1.5 s [VERIFY: film a first tip], fraction on our half | `HiveModel` at each tip; webcam groups refine center and count; our pickups reduce count |
| Seen balls | Up to 4 groups from the webcam (x, y, type, age); opponent NECTAR is never a target (G408) | `Vision` webcam detections (later milestone, `ARCHITECTURE.md` 6.2) |
| LOADING ZONE NECTAR (TeleOp only) | Count of own NECTAR the human player has entered (one per own TIP, all after 1:00) | Tips counted by `HiveModel`; webcam |

Spill geometry: a spill lands under the CELL that went down, out to about 40 in from the pivot plane with a 6 in
margin (StarterBot values, all [VERIFY]). The first red spill is centered near (57.9, 40) and the second near
(57.9, 101) [est]. In AUTO only the part with the robot center at x 61 or less is usable (team margin, G402).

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

All numbers [est] until `RouteValidator`, `KineticCollision`, and the shovel CAD confirm them. Robot half-width
8.90 in (226 mm shield faces), half-diagonal 12.58 in.

### 5.1 Key nodes (red; blue by the half turn)

| Node | Pose (x, y, heading deg) | Use |
|---|---|---|
| S1 Anchor | (58.75, 8.90, -90), front on the audience wall | Start; first-volley spot for the audience CELL (about 41 in from the aim point) |
| S2 Garden side | (35.0, 8.90, -90) | Start (autos draft R1) |
| S3 Red wall rear | (8.90, 128.0, 180) | Start; partner-tip routes |
| S4 Red wall middle | (8.90, 82.0, 180) | Start (StarterBot route 18 and 26 area) |
| A2 | (44.0, 22.0, free) | Audience CELL spot, 23 deg off its axis, about 35 in |
| LA0 to LA1 | (30.0, 20.0) to (56.0, 20.0), heading 0 | Shoot-on-the-move lane for the audience CELL |
| GL | (30.0, 9.4, 180) | GARDEN line-up: left side on the audience wall, facing the red wall |
| GP | (9.4, 9.4, 180) | GARDEN pick end (corner, drive stall) |
| FWpre, FWdock | (19.5, 47.3, 180), (13.3, 47.3, 180) | Red-wall FLOWER pre-dock and nose-in dock [VERIFY shovel CAD] |
| FRpre, FRdock | (47.3, 116.5, 90), (47.3, 127.5, 90) | Rear FLOWER pre-dock and nose-in dock; FRdock is also a rear CELL spot (about 42 in, 15 deg off axis) [VERIFY shovel CAD] |
| R2 | (60.0, 126.0, 90) | Rear CELL spot (about 39 in, on axis) |
| C1, C2, C3 | (25.5, 24.0), (25.5, 70.7), (25.5, 108.0) | Left corridor between the red-wall FLOWER and the HIVE keep-outs |
| T1 | (44.0, 108.0) | Above the HIVE, toward the rear spots |
| SPa | (50.0, 26.0) | Access to the first (audience) spill |
| SPr | (48.0, 108.0) | Access to a rear spill |
| Plow, Pmid, Phigh | (12.7, 92.2, 0), (12.7, 105.9, 0), (12.7, 119.7, 0) | Park spots: 6.5 in into the LOADING ZONE (x 0 to 11.0, y 94.584 to 117.274) at either end, or centered; 3.8 in off the red wall |
| H | (12.7, 130.0, 0) | Hide spot above the zone, 2.45 in off the rear wall (Mode 2 HIDE twins) |

Center-line check: with the robot square to the field its edge reaches x + 8.90, so S1 and R2 are legal (edges at
67.65 and 68.9). Turning in place sweeps the half-diagonal (x + 12.58), so no leg may turn while its center is past
x 57.6 in AUTO; legs from S1 and R2 slide or drive away first, then turn. `LegLibraryTest` checks the swept shape.

### 5.2 Keep-outs

| Keep-out | Shape (red) | When |
|---|---|---|
| HIVE frame | x 45.941 to 95.407, y 51.202 to 90.146, inflated by the robot's swept radius | Always (the under-HIVE lane is off [VERIFY with the CAD height and G409]) |
| FLOWER plates and brackets | Base plate 4.871 deep x 5.95 along the wall, bracket 1.67 out, around each FLOWER axis | Always, except the final dock move into that FLOWER |
| Center line (G402) | Every swept robot point at x 70.174 or less (0.5 in team margin) | AUTO |
| Spill fall zone (G409) | Circle of 40 in reach plus 6 in under the tipping CELL | From the tip start for `SPILL_FALL_S` 1.0 s |
| Partner lanes | Edge sets from `PartnerModel` | Inside their time windows (cost, or blocked for a "hard" claim) |
| Ball rows | GARDEN row, unpicked FLOWER bottoms | Soft cost on legs that are not collecting there (do not plow balls away) |

The static keep-outs live in `kinetic.project.json` (authored from measured numbers, never from the field CAD), so the
Auto Builder shows the same ones. The time-windowed ones live in `BlockMap` (BUILD, request G31); a live re-plan
adds the partner as a `KineticKeepOut.circle` (10.2).

### 5.3 Shot spots

A shot spot is any pose from which the shot surface says the up CELL is inside the envelope: horizontal range 30 to
72 in from the launch point, within the 30 deg team cone of the CELL axis (70 deg hard limit), and the CELL opening
facing the robot (the opening faces away from the pivot plane, so the audience CELL is shot from the audience side
and the rear CELL from the rear side). `ShotSpotChooser` keeps a fixed list per CELL (S1, A2, the LA lane for the
audience CELL; FRdock, R2, and a rear lane for the rear CELL) and refreshes each spot's hit chance from the shot
surface when the surface is swapped in.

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
| FLOWER_NECTAR | FLOWER | `FLOWER_LOB_ENABLED` (false until the Q&A, `notes-rules.md` 2.3); TeleOp, 60 s or less remain plus 1.0 s | SCORE (lob) | | | |

LEAVE is not a task: every sequence must end off every wall (`LEAVE_CLEAR_IN` 2.0 in), and every park and hide spot
meets it. Moves are not tasks either: each task owns the move to its start pose (a `MoveTask` inside its tree).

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

### 6.4 FLOWER_PULL details (the gravity-ramp shovel)

From the pre-dock pose: `ShovelMachine` DEPLOY (blade level, visor closed) on the way in; `DockController` drives the
last 80 mm nose-in at 0.2 to 0.25 m/s onto the frame-mounted stop (lateral +/-10 mm, yaw +/-2 deg); the front wall
sensor is the depth check; the drive stall plus the wall reading confirm the seat and give a contact anchor (fusion,
`ARCHITECTURE.md` 8.1). Then tilt (about 10 deg, tunable 4 to 16 deg), drain (balls roll about 0.35 s each, all 4 in
1.3 to 2.0 s), retract, and back out 6 in. If the stack does not start within 0.8 s: one 6 mm back-creep, then a
1 deg extra tilt, then FAIL. Total about 3.1 s (2.7 to 3.5) from pre-dock [est, bench test pending].

**Rules this task enforces:** empty robot only (TU13 CONTROL is transitive, so all 4 FLOWER POLLEN count, G407);
never in the last 60 s plus margin, because a FLOWER may hold NECTAR then and emptying it could force NECTAR out of
the middle ring (G418); webcam NECTAR abort; no dither that shakes the FLOWER (G418 example) [VERIFY Q&A].

### 6.5 WAIT_FOR_TIP, PARK, RELOCALIZE

- **WAIT_FOR_TIP** holds at a shot spot with the flywheel pre-spun and the turret on the CELL that is expected to
  come up. Its give-up time is computed so the rest of the plan and the park still fit.
- **PARK** puts the lift down first (`LiftMachine` DOWN; acceleration caps use the lift-up cap until the lift
  reads down), stows the shovel, drives to the spot, and holds it. If the spot is occupied (drive stall or a wall
  sensor reading shorter than predicted), it re-targets the next free spot in the zone.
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
- **Fouls:** each task carries a small foul chance from the rules notes (for example a FLOWER_PULL near an opponent
  FLOWER in TeleOp, or a spill pickup near the center line), times the foul's points (5 MINOR, 20 MAJOR).

### 7.5 Values by game stage (from `notes-rules.md` section 6, kept as config)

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
FLOWER_PULL is listed only when `FLOWER_PULL_ENABLED` is true (19; off until the G418 Q&A answer and the shovel bench
test both pass). With 6 candidates, the list is cut in this order after the first 6 that pass.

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
times from `TimingModel` (8.6). A task that cannot be cut short with value (FLOWER_PULL, a SHOOT whose next ball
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
| FLOWER_PULL from pre-dock | 3.1 s (p90 3.5) | shovel evaluation |
| Spill ready after the tip | 2.5 s (fall 1.0, settle 1.5) | [VERIFY: film a tip] |
| Spill pickup | 0.6 s per ball plus the path | autos draft |
| Lift move | 0.5 s, only under 0.3 m/s | concept H |
| Turret zero repair or re-home | 0 s for the arithmetic repair (a jump while still); with motion, from the last known angle: `abs(angle - (-200 deg) - 20 deg) / 120 deg/s + 1.0 s` (about 4 s worst, from the +190 deg soft limit); with no known angle, 20 s worst (390 deg at 20 deg/s), so SHOOT leaves the menu until it ends. With the re-home OFF (the default until decision 5) SHOOT stays off the menu | `ARCHITECTURE.md` 7.3 |
| Park settle | 0.3 s | StarterBot |

### 8.7 Fallback (`PlannerFallback`)

A pure function of the snapshot, in this order:

1. If held is at least 1 and a shot spot for the up CELL is within 1.5 s with a hit chance of 0.6 or more: SHOOT
   there with all held balls.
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
| Blocked path | Follower stall: commanded over 6 in/s but measured under 2 in/s for `STALL_S` 0.3 s; or a wall sensor reading much shorter than predicted in the travel direction | `BlockMap` marks the edge blocked for `BLOCK_HOLD_S` 3.0 s. |
| Bump or pose jump | Fusion correction over `POSE_JUMP_IN` 3 in, or follower error over 4 in | Re-plan from the live pose. |
| Shot refused too long | Fire gate refuses one reason for `SHOT_REFUSE_S` 1.0 s | Aim reasons: try another spot; HIVE_TIPPING: wait; device reasons: the health mask drops SHOOT. |
| Device fault | `DegradedModes` mask changed | Tasks that need the device leave the menu. |
| New webcam group | A new own-color or POLLEN group seen, age under 0.5 s | Only if held is below 4. |
| Deadline | `ParkGuard` | Preempts; no planner needed (12). |
| Time marks | t = 20.0 s and t = 25.0 s in AUTO | Cheap insurance that the plan still fits. |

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
  `KineticPathfinder.find` (or `KineticAuto.pathfindTo`) for each re-plan and for goals that are not nodes (spill
  clusters, seen ball groups, a detour around a partner in the way). Each call uses a copy of the static project plus
  a `KineticKeepOut.circle` at the partner's live or declared pose (`ROADMAP.md` item 2; BUILD, request G31). The
  one pathfinder rule (`ARCHITECTURE.md` 5.2): while AUTO or TeleOp is RUNNING it **never runs on the OpMode
  thread**; INIT only on the main thread; on the worker after the G22 two-thread test and FieldLab FL-03's per-use
  deadline (AUTO re-plan: hub p99 under 150 ms with the full loop running); otherwise the leg graph below. The result
  is a logged input; the worker call's grid allocation has its own ratcheted allowance (`TEST-PLAN.md` 3.6). A
  non-node goal (spill cluster, seen group) with no live path allowed joins the nearest node by `JoinCheck`.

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
  14 s), allocates a grid per call (request G21), and is per-thread only (G22). `LegGraph` keeps the time-windowed
  costs (BUILD, request G31) over the cached legs; live paths are scored with the same costs before they are used.

### 10.3 Following (Pedro) and finishing moves

- `KineticToPedro` (BUILD, request G3) converts each chosen leg's or live path's cubic segments into a Pedro `PathChain` of 4-control-point
  `BezierCurve`s with heading from the rotation targets [VERIFY the Pedro 3 heading interpolation API]; the converted
  shape must stay within 0.25 in of the Kinetic path (`KineticToPedroTest`).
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
| Path blocked | 9 | Yield (10.4) | Alternate route or another goal |
| Shot refused for 1.0 s | Fire gate | Ends the SHOOT with the rest held | Other spot, or WAIT if mid-tip |
| Jam or gate fault | `IndexMachine`, `GateCrank` | Superstructure recovery (`ARCHITECTURE.md` 10.3) | SHOOT leaves the menu until cleared; COLLECT may stay |
| Expansion Hub lost | `EH_LOST` | Safe holds | Only PARK and HIDE stay (drive and turret are on the Control Hub); the lift-down step is skipped if the lift is unknown and the lift-up caps are used |
| Turret zero lost | `TurretZero` jump watch | No turret shots unless the arithmetic repair fixes it at once | Re-home (if decision 5 allows it) costs the `TimingModel` re-home time (8.6: about 4 s worst from a known angle, 20 s with none); else SHOOT leaves the menu |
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
AUTO loses LEAVE (StarterBot rule from the Q&A). Every park and hide spot keeps at least 2.45 in.

### 12.3 TeleOp

`ParkGuard` runs in TeleOp too, against `teleEndS` 120 s, but it does not take the robot: at `latestStart` it gives
the "PARK NOW" cue (two short rumbles, azure LED flash, Driver Station line). An automatic park takeover is open
decision U-2 (default off).

## 13. The executor and the task trees

### 13.1 TaskExecutor

`TaskExecutor.tick(LoopContext, RobotState, Requests)` runs in step 7. It owns one current task, ticks its
`KineticCommands` tree with the command clock set from Queen Bee's clock (`KineticCommands.setClock`), reads the
tree's result, and applies the selection rules of 8.5. It never calls `KineticAuto.start`, so no Kinetic drive call
can fight Pedro.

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
    deadline(waitUntil(atSpot || laneArmed), MoveTask(spot) with goal HOLD and pre-spin),
    deadline(waitUntil(fired >= n || held == 0 || refusedFor(1.0 s) || tipSeen),
             goal(SCORE, limit n, pauseOnLikelyTip)),
    timeout(n * cadence + 1.5 s))

FlowerPullTask(flower):
  sequential(
    MoveTask(predock) with goal HOLD (shovel DEPLOY allowed in the last 12 in),
    deadline(waitUntil(seated), goal(FLOWER, DOCK)), timeout 1.0 s,
    deadline(waitUntil(s2Count == 4 || drainDone), goal(FLOWER, INSERT then DRAIN)), timeout 2.5 s,
    goal(FLOWER, RETRACT) until stowed, timeout 0.6 s,
    MoveTask(back 6 in))
```

`QbCommands` registers the same builders as named commands (`qb.shoot`, `qb.collectGarden`, `qb.collectSpill`,
`qb.flowerPull`, `qb.waitTip`, `qb.park`, `qb.hide`) with `KineticNamedCommands`, so Auto Builder files can call them
(INTEGRATE). If the trees allocate per tick, a small Queen Bee command core with the same shapes replaces them
(BUILD, about 100 lines) [VERIFY against INTEGRATION.md].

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
| A (hold 0.5 s) | Task off-switch menu (no FLOWER, no spill, no GARDEN) |
| B (hold 0.5 s) | Mode 1's fallback reference route |

The worker plans from the start snapshot after each change; the Driver Station shows the planned sequence and its
expected points, and `Kinetic.route(...)` shows it on the field with `.nominal()` steps. `AutoSelector` refuses to arm
only on a leg-table hash mismatch (Mode 1), a route error (Mode 2), or a missing Pinpoint, as in `ARCHITECTURE.md`
11.1. **With an invalid turret zero it arms in a degraded mode:** SHOOT tasks are dropped (Mode 1's menu, and every
SHOOT step of a Mode 2 route is skipped), LEAVE, COLLECT, and PARK still run, and the Driver Station shows "Turret
zero invalid: AUTO without shots". With `FLOWER_PULL_ENABLED` off, every Mode 2 route with a FLOWER tail is shown as
"FLOWER tail off" in the route line and in the booklet. At START the StarterBot's start-pose check runs (odometry within 3 in and 5 deg [TUNE]).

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

After TIP 1 (at about 3.5 s) the first spill holds about 3 own NECTAR and 1 to 3 POLLEN near (57.9, 40), ready at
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
(19); with it off the route parks after its last volley, and its points drop by the FLOWER part.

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

## 17. TeleOp automation

Same controls layout as the StarterBot (user decision), holds not toggles. All three assists give the sticks back on
a hard push (over 60% for 0.15 s), except the FLOWER pull after INSERT (17.2).

### 17.1 Auto-score (RT hold, and the AUTO_SCORE mode)

- In AUTO_SCORE mode the robot fires on its own whenever the fire gate passes (`ARCHITECTURE.md` 12); the driver
  drives and collects.
- **RT hold adds a drive:** `ShotSpotChooser` scores each spot and lane for the up CELL by
  `p_hit(spot) x value of the volley / (drive time + volley time)` with the volley value from `VolleyModel` (TeleOp:
  `unmodeledShooters` true, so the value uses only the ball count and the cell side, not the fill), skips spots on a
  blocked edge or inside a spill fall zone, and drives the best one with a join and `DriveToPose`. Lanes are
  preferred when the robot is already moving toward one. It re-chooses only when the up CELL flips, the target is
  blocked, or the robot is pushed more than 6 in off its path.
- Volley pause after a likely tip is OFF by default in TeleOp (4.2), switchable by `QbTuning`.
- After 0:20 the advisor marks "bank" shots: balls left in the final up CELL score 2 each, so firing everything is
  still right unless a tip cannot be finished; no behavior change, only the cue.

### 17.2 Auto-flower (LT hold)

- `FlowerChooser` lists all four FLOWERs (FLOWERs are neutral in TeleOp), keeps those that are FULL or UNKNOWN,
  scores each by `flowerP x 10 points (4 POLLEN toward tips) / (drive time + 3.1 s)` minus a cost for FLOWERs on the
  opponent half (contact risk) [est], and picks the best.
- **Refusals with a plain reason** (Driver Station line and two rumbles): "Empty the robot first" (held over 0),
  "FLOWER lock: last 60 s" (60 s or less remain plus `FLOWER_UNLOCK_MARGIN_S` 1.0 s), "No FLOWER left", "Shovel
  fault", "Lift up" (the lift goes down first automatically if it can).
- Drives to the pre-dock pose (join plus leg), then the same `FlowerPullTask` tree as AUTO.
- **Releasing LT (the user's "holds, not toggles" rule is the default):** releasing LT stops the pull at once at any
  stage: before INSERT it cancels; after INSERT the drive stops and the blade **holds where it is** (no further tilt,
  no retract) until LT is held again (resume) or B is held (retract). **Proposed exception, waiting for the user
  (decision U-1, README U1):** after INSERT, finish the drain and retract (at most about 2.5 s) even if LT is released,
  because backing out with a tilted, loaded blade can spill balls sideways. It is built behind
  `FLOWER_FINISH_ON_RELEASE` (false) and changes nothing until the user says yes. (FLOWER_PULL itself is off until
  `FLOWER_PULL_ENABLED`, 19.)

### 17.3 Auto-park (D-pad down hold)

- `ParkSpotChooser` picks from Plow, Pmid, Phigh (two headings each) by the partner's declared park spot, live
  occupancy (a stall or a short wall reading near the spot), and drive time; the lift goes down first; `DriveToPose`
  ends inside 1.5 in and 4 deg and holds there (Pedro hold [VERIFY the Pedro 3 hold-point API]).
- The PARK NOW cue (12.3) tells the driver when to hold it.

### 17.4 Endgame advisor

`EndgameAdvisor` runs as a low-priority worker job at 60, 30, 20, and 10 s remaining and whenever the held count or
the up CELL changes in the last 60 s. It scores four options with the same scorer: finish a tip (needs a fill guess:
shown as a range because the partner's shots are unknown), bank shots (2 each), FLOWER_NECTAR (shown as "off" while
`FLOWER_LOB_ENABLED` is false), and PARK by its latest start. One Driver Station line shows the best ("NEXT: shoot 4,
then park by 1:47"); `Auto/Candidates` shows all four. It never drives the robot.

## 18. Kinetic display and beta-test hooks

### 18.1 Topics (names in `config/Topics`)

| Topic | Content | Rate |
|---|---|---|
| `Kinetic.route("Auto/Plan")` | The planned sequence, `.nominal()` for steps after the first | On change |
| `Kinetic.routeStep` | Current step index | On change |
| `Kinetic.targetPose` | The current task's goal pose | On change |
| `Auto/Task`, `Auto/TaskReason`, `Auto/TaskOutcome` | Current task, why it was chosen, how the last one ended | On change |
| `Auto/Candidates`, `Auto/CandidateScores` | Top 3 first tasks and their J (until G12) | On plan |
| `Auto/Hive/FillMeanEq`, `Auto/Hive/TipChance`, `Auto/Hive/UpSide` | Belief summary | 10 Hz |
| `Auto/Park/LatestStartS`, `Auto/Park/SlackS` | ParkGuard | 10 Hz |
| `Auto/Plan/ComputeMs`, `Auto/Plan/Nodes`, `Auto/Plan/Fallbacks` | Planner health | On plan |
| `Field/Blocked` | Blocked edges and partner lanes in their windows (a `Kinetic.field` drawing) | 5 Hz |

All publishing stops in competition mode (R704); the input log keeps everything (`ARCHITECTURE.md` 15).

### 18.2 Beta-test hooks

From the final `BETA-TESTS.md` (ids mapped in `KINETIC-PLAN.md` 0.1): KB-55 (KineticAuto and `pathfindTo` on the
robot, tier D), KB-56 (the Pedro adapter on the Field, tier C), KB-57 (Practice Match follow, tier D), and KB-60 (the
auto scoring chip, tier D). Planner pieces in them, all through `opmodes/beta` and `BetaGuard` (`ARCHITECTURE.md`
14.1), and only once Queen Bee is built:

- Live route display while an adaptive plan changes (`Kinetic.route` with `.nominal()` and `routeStep`): a floor
  test, the user present, slow legs (power clamp 0.6).
- A `.kpath` leg edited in the Auto Builder, sent to the robot, and followed by Pedro through the G3 converter: a
  floor test.
- Named commands from an Auto Builder file calling `qb.shoot` with the shooter disabled (`DISABLE_` flags): on blocks.

Rules: nothing runs in a match (R704, R904); moving tests run on blocks unless the floor is needed, with the user
present; the Kinetic session drives only the Kinetic app and is messaged before any Kinetic-driven motion; results go
to `docs/kinetic-beta-results.md` (raw robot numbers allowed there only).

## 19. Planner configuration (`QbTuning.Planner`)

All `@KineticTunable` with ranges equal to their INIT checks (StarterBot rule); `whileRunning = false` for anything
the search reads mid-plan [VERIFY against INTEGRATION.md]. Every change is a logged input through `TuningShadow`,
and reaches the worker only inside the next `PlanJob`'s immutable `PlannerConfig` (4.1).

| Name | Start | Mark | Meaning |
|---|---|---|---|
| `MAX_DEPTH` | 3 | TUNE | Tasks per sequence |
| `MAX_CANDIDATES` | 6 | TUNE (8 only after the hub check, 8.3) | Tasks per node |
| `MAX_NODES` | 600 | FIXED cap (2,500 only with the wider search, 8.3) | Node pool size |
| `MAX_CHANCE_SPLITS` | 1 | TUNE (2 only after the hub check, 8.3) | Tip-branch splits per sequence |
| `FLOWER_PULL_ENABLED` | **false** | rule flag (`ARCHITECTURE.md` 10.4) | FLOWER_PULL in AUTO and TeleOp; on only after the G418 Q&A answer and the shovel bench test both pass. When off, M2-32, M2-12, M2-30, and M2-31 lose their FLOWER tail (15.1), shown by `AutoSelector` and the booklet |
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
| `STALL_S`, `STALL_SPEED_IN_S`, `BLOCK_HOLD_S` | 0.3, 2.0, 3.0 | TUNE | Blocked path |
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
| Main thread, task start | Pedro chain from `LegTable` (and the join) | 0.5 ms [est]; allocation counted in the practice budget until Pedro reuse is confirmed |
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
| `PlannerBudgetTest` | Node count at most 2,500 on the worst-case snapshot set; laptop p95 | Exact count hard; time with a 3x margin in CI |
| `PlannerAllocTest` | 0 bytes per plan after warm-up (ThreadMXBean) | Hard |
| `DeadlineFuzzTest` | 10,000 random worlds and times: every chosen sequence parks by 29.0 s with p90 times; ParkGuard preempts at the right loop on a stepped clock | No miss; hard |
| `PlannerFallbackTest` | Late result, thrown result, stale pose, wrong version, two fallbacks latch | Named behavior; hard |
| `ReplanTriggerTest` | Each trigger fires once per event; rate limit; the deadline is never rate-limited | Hard |
| `LegLibraryTest` | Every stored leg passes `KineticCollision.checkPath` with the 0.5 in center-line margin, both alliances; hash check refuses a changed project | Hard |
| `LegGraphTest` | Blocked edge gives the alternate; hard partner window blocks; soft window adds cost; zero allocation | Hard |
| `PathServiceTest` | A live re-plan with a partner keep-out circle never crosses the circle or the center line; the same request gives the same path; a failed or slow call falls back to the cached leg; two instances on two threads match a single-thread golden (the G22 check) | Hard |
| `TimingModelTest` | The turret re-home time from a known angle (fast then slow), the 20 s no-angle case, and 0 s for the arithmetic repair | Hard |
| `JoinCheckTest` | Property test: no accepted join crosses an inflated keep-out (100,000 random segments against a brute-force sampler) | Hard |
| `KineticToPedroTest` | Converted chains within 0.25 in of the Kinetic path | Hard |
| `RouteLibraryTest` | Every Mode 2 route (M2-30 and M2-31 included, run against their partner timing data), both alliances: validator clean, analysis points, park deadline, LEAVE clearance; no team name in any route or preset | Hard |
| `PartnerModelTest` | Presets P0 to P5 and the M2-30 and M2-31 timing data: `noEighthBallBeforeS` blocks the ball that would make the 8th; `partnerParkByS` delays our PARK | Hard |
| `ChooserTests` (`ShotSpotChooser`, `FlowerChooser`, `ParkSpotChooser`) | Refusals with reasons; occupied park spot; 60 s lock; neutral FLOWERs | Hard |
| `ReplayParityTest` (AUTO golden logs) | Mode 1 logs with worker results replay bit for bit, including a fallback case | Hard |
| `AutoSimRegressionTest` | 20 fixed seeds per start and preset for Mode 1 and the top Mode 2 routes: mean and foul count inside a band; park rate 1.0 | Every pull request |
| `AutoFaultSimTest` | One fault each: bump at 8 s, partner parked in the corridor, 2 GARDEN balls missing, hit chance 0.5, Limelight dropout during the tip window, EH lost at 12 s, turret zero lost, worker throws | Parked by 30 s, no G402, G407, or G409 flag from the referee; hard |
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
| P8 | Shovel timings and the drain rate are unproven | The bench test sets them; FLOWER tasks drop out of the menu if the shovel is disabled |
| P9 | A Mode 2 route is better than Mode 1 at an event | Section 16 rule; the booklet names it |
| P10 | Live Kinetic planning is too slow on the hub, or its thread check fails | The leg library is the fallback; live calls stay on the main thread in TeleOp and INIT; time windows stay in `LegGraph` (BUILD, request G31) |

## 23. Open decisions

For the user (new in this file; `ARCHITECTURE.md` section 24 lists the others):

1. **U-1 FLOWER pull after INSERT (a proposed exception to "holds, not toggles"):** may the TeleOp FLOWER pull finish
   its drain and retract (at most about 2.5 s) after LT is released, with only B to abort? Until the user answers,
   the strict hold applies (release stops the pull and holds the blade, 17.2).
2. **U-2 Automatic TeleOp park:** at the latest park time, should the robot park itself if the driver is not
   holding any assist (default off), or only cue the driver?
3. **U-3 Partner presets:** are P0 to P5 the right short menu for INIT? Routes 30 and 31 are now ported as generic
   routes M2-30 and M2-31 with the partner timing as INIT data and no team named (15.1). Recommended: keep it generic;
   known partners' numbers live only in the drive team's printed booklet, never in the public repo.
4. **U-4 Mode 2 ports:** is the list in 15.1 right, and is the new shovel tail on M2-12 welcome?
5. **U-5 Volley pause:** keep the pause after a likely tip ON in AUTO and OFF in TeleOp?

For the Kinetic session (generic wording, round numbers, no team names; goes to `kinetic-requests.md`):

1. **G31 (was AP-1), filed 2026-12-11:** partner and dynamic obstacles in the pathfinder, with time windows (for
   example a box that is blocked from 8 to 14 s), for an adaptive auto that re-plans after each task around a
   partner's declared lanes. Not planned by Kinetic, so BUILD here; grid reuse and thread safety are G21 and G22.
2. **Merged into G12 (was AP-2):** a planner view that can show 3 candidate next tasks with scores and the chosen
   sequence's undecided steps, plus a "why" text per step.
3. Confirm whether `KineticCommands` trees allocate per tick, and whether one tree can be reset and reused with new
   parameters (the executor builds trees once in INIT).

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
9. **Section 11.2, tasks:** add COLLECT SPILL and SEEN, RELOCALIZE, HIDE (Mode 2), and FLOWER_NECTAR (off); state
   that a SHOOT chooses its ball count `n` and may pause after a likely tip; "about 500 sequences" becomes "at most
   2,048 leaf sequences in a 2,500-node pool, with up to 2 tip-chance splits".
10. **Section 11.3, port order:** add M2-12 with the optional shovel tail, and list the ten adaptations of 15.1 here
    by reference.
11. **Section 14, integration map:** add the row "Partner and dynamic obstacles: BUILD (request G31)"; note AP-2 as
    merged into G12 (applied).
12. **Section 18, tests:** add `PlannerBudgetTest`, `PlannerAllocTest`, `DeadlineFuzzTest`, `JoinCheckTest`,
    `LegGraphTest`, and `AutoFaultSimTest` to the hard families.
13. **Section 24, open decisions:** add U-1 to U-5 from section 23 here.
