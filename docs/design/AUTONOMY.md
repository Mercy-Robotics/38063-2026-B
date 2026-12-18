# Queen Bee autonomy: element-aware AUTO and a fully autonomous TeleOp

Status: DESIGN SPEC, built by four lanes and merged on 2026-12-18 (section 18 links what each lane built and the
benchmark of the merged code). This file extends `AUTO-PLANNER.md` (the Mode 1 planner,
which stays the source for every AUTO rule it already covers) to the stretch goal: an AUTO that sees the game pieces
and re-paths on the fly, and a TeleOp mode in which the robot drives, collects, scores in the HIVE and the FLOWERs, and
parks on its own while it avoids the partner, the opponents, and the HIVE frame. It also fixes the sim, benchmark, and
3D-view plan for that work. Where this file and an older design file disagree, this file wins for the classes it
names and lists the change in section 16.

Marks: [VERIFY] not checked yet, [est] an estimate, [TUNE] set on the robot or in the sim, [MEASURE] the team
measures it, [DECIDE] a user decision (section 15). Lengths in code are meters and angles radians with a unit suffix;
tables below use the units of the source (the manual uses inches).

**Public repo.** This file is public. It holds game-manual field values only, no number derived from the official
field CAD or the robot CAD (camera mount poses, lens heights, and mount angles stay in the local data file and reach
the code only through the generated config), no local path, no team name or number other than 38063, and no link into
the local endgame FLOWER folder. The world-record match it uses as a benchmark is described by its route and its
score only.

## 0. Capability tags used here

Every feature carries one of four tags. They answer the user's question "what can be built now".

| Tag | Meaning |
|---|---|
| **NOW** | Buildable and testable today on the desktop (JUnit plus the sim); no robot needed. |
| **HW-TUNE** | The code is NOW, but its numbers (thresholds, rates, latencies, gains) need the built robot or the shop field. Ships with [TUNE]/[MEASURE] defaults. |
| **CO-PROC** | Would need a co-processor besides the Limelight 3A. R702 allows none, so it is **not built**; a legal substitute is named. |
| **DECIDE** | Waits for a user decision (section 15); the code is built behind a switch with the recommended default. |

## 1. The short version

1. **One world model for both periods.** `world/WorldModel` (pure, fixed size, zero allocation per loop) holds every
   ball the robot knows about (type, alliance, position, confidence that decays with time), up to 3 robot tracks
   (partner, two opponents) plus a coarse occupancy grid, the HIVE fill belief (`AUTO-PLANNER.md` 4.2, extended),
   each FLOWER's full / partial / released belief, the GARDEN and spill sources, and the partner preset (P0 to P6). It
   runs at loop step 6 and is read through `world/WorldView` by the planner and the autonomous TeleOp.
2. **Perception is legal and cheap.** One allocation-free color processor on the Control Hub reads the C270 webcam
   (POLLEN, red and blue NECTAR, ROBOT SIGN rectangles, a free-space scan, a FLOWER column check). The Limelight 3A
   keeps its job: HIVE tags (which CELL is up, every TIP, pose fixes). The four wall beams, the drive's block
   detector, and the IMU add short-range robot evidence. A full-field neural detector or a 360 deg robot tracker would
   need a co-processor (**CO-PROC**, not built).
3. **The webcam angle decides the range.** As built, the webcam looks steeply down and sees only the floor right in
   front of the mouth. Re-pitched to about 25 deg down it sees balls out to about 2.3 m and robot bodies and FLOWER
   stacks in a 45 deg cone. This is a CAD decision ([DECIDE] P1); everything below works with either angle, with less
   range and more reliance on belief at the steep angle.
4. **The planner is `AUTO-PLANNER.md`'s, with three extensions:** a TeleOp horizon (a rolling 10 to 15 s look-ahead
   scored in points per second), the risk-aware endgame policy (decision DEC-12) as the last-30 s value function, and
   the world-record lessons (a TIP that completes in the transition counts; a "donor" partner preset; spill rows along
   the walls; the last volley shot on the move into PARK).
5. **Paths are planned live and checked against obstacles.** Pedro follows; a leg library built at desktop time is
   the cache and gives times; `nav/PathService` re-plans on the worker with Kinetic's pathfinder and dynamic
   keep-out circles for every robot track; `nav/avoid` scales speed, yields, and stops between plans.
6. **Avoidance rules are explicit:** never enter the inflated HIVE frame, never push a robot for more than 1 s, never
   pin (G421), slow down near any track, yield to the partner by a fixed right-of-way rule, back off on contact.
7. **The driver keeps control.** Autonomous TeleOp is a TeleOp mode picked in INIT; a hard stick push takes over the
   drive at once (the existing rule); gamepad 2 gives the robot intent hints (partner going where, defender on us).
   The forced park (decision U2), the rule stops, and every interlock stay above the autonomy.
8. **Loop safety is unchanged in kind:** heavy work (plans, live paths, the vision pixels) is off the loop thread; the
   loop adds at most about 0.45 ms p95 on the hub for the world step, the executor, and the avoidance filter
   (section 10). Budget tests pin every number.
9. **The world-record route is a scripted benchmark in the sim.** The planner must match or beat the scripted Queen
   Bee version of it on the same seeds (section 12).
10. **The 3D view stays AdvantageScope first, Kinetic 3D when it ships;** opponents, partner, tracks, and the robot's
    moving parts are logged under the existing G47 names plus a few new ones; the CAD robot model stays local until
    the CAD is approved and frozen (decision R1).

## 2. What can be built now (summary)

| Feature | Tag | Why / what is still needed |
|---|---|---|
| World model: ball map, robot tracks, occupancy grid, HIVE fill belief, FLOWER belief, sources, partner presets | NOW | Pure logic; sim feeds it |
| Webcam color processor (POLLEN, NECTAR, signs, free space, FLOWER column) | NOW (code), HW-TUNE (thresholds, exposure lock, intrinsics, latency, hub CPU) | FieldLab cards in section 13 |
| Ball positions out to about 2.3 m ahead | HW-TUNE + DECIDE P1 | Needs the 25 deg mount; at the steep mount about 0.5 m |
| Whole-field ball picture at once | CO-PROC (not built) | Legal substitute: belief (spill model, GARDEN, partner drops, history) plus the forward cone, and "look" as a planner action |
| Robot avoidance ahead | NOW (code), HW-TUNE | Webcam free space plus signs plus the front beam |
| Robot awareness beside and behind | HW-TUNE, weak by physics | One beam per side; track memory; contact rules |
| 360 deg robot tracker, opponent identity, defense prediction | CO-PROC (not built) | Legal substitute: 3 tracks, grid, priors, driver hints |
| HIVE keep-out and HIVE state | NOW | Static frame map; tags already built |
| Up-CELL fill seen by a camera | HW-TUNE (experiment only) | One FieldLab test of a Limelight "peek" between volleys; belief otherwise |
| FLOWER full vs released | NOW (belief), HW-TUNE (camera confirm) | Camera confirm at range needs P1 |
| FLOWER ownership (top NECTAR) at range | not feasible with either camera | Belief from our own placements only |
| Element-aware AUTO planner, live re-path, AUTO OpMode | NOW | Times [est] until the robot runs |
| Autonomous TeleOp (drive, collect, HIVE, FLOWER, park) | NOW (sim), HW-TUNE | After the M5 `@Ignore`d TeleOp sims pass |
| Sim: robot-robot, robot-wall, robot-HIVE, robot-ball contact; rolling balls; moving partner and opponents | NOW | Hand-written 2D solver (decision AU-3 recommends no new library) |
| 3D view of sims and logs | NOW (AdvantageScope), Kinetic 3D when it ships | Robot model local until R1 |

## 3. Where the pieces sit in the loop

The loop order of `ARCHITECTURE.md` 5.1 does not change. Four steps gain work, and the worker gains one priority.

```mermaid
flowchart LR
  subgraph Main["OpMode loop (main thread)"]
    R3["Step 3 read: WebcamInputs (copied from the processor's seqlock buffer), Mailbox copies (logged)"]
    R6["Step 6 game model + WorldStep: perception -> ball tracks, robot tracks, grid, HIVE and FLOWER beliefs"]
    R7["Step 7 RequestSource: AUTO TaskExecutor or AutonomousTeleOp (tasks -> Requests)"]
    R10["Step 10 DriveStep: Pedro chain / DriveToPose, then the avoidance filter"]
    R12["Step 12 worker post: PLAN job (WorldSnapshot), PATH job (PathRequest)"]
    R3 --> R6 --> R7 --> R10 --> R12
  end
  P["Vision thread (VisionPortal): BallColorProcessor, 320x240"] --> R3
  R12 --> W["ComputeWorker: PLAN = HorizonSearch; PATH = Kinetic pathfinder + keep-out circles"]
  W --> R3
```

- **Step 3.** `WebcamIOHardware` copies at most 16 detections, 4 sign boxes, the 32-bin free-space scan, and the
  FLOWER column counts from the processor's double buffer into `WebcamInputs` (fixed arrays, logged). Replay reads the
  same record, so every perception decision replays bit for bit.
- **Step 6.** `world/WorldStep.update` (the hook `RobotHooks.world`, default `NONE`) runs after the existing game
  model. Lane B's `WorldModel` projects pixels to the field with the pose at the frame's capture time, updates the
  trackers, decays the grid one row per loop, and applies HIVE and FLOWER events.
- **Step 7.** In AUTO the request source is lane A's `TaskExecutor` (`auto/exec/TaskExecution`). In TeleOp's
  AUTONOMOUS mode it is lane C's `AutonomousTeleOp`, which runs the same executor and the same task trees.
- **Step 10.** The drive step follows the active leg (Pedro through `drive/PedroBridge`, or `DriveToPose` for short
  finishing moves), then `nav/avoid/LocalAvoider.filter` scales or stops the command (section 8).
- **Step 12.** Jobs are posted with immutable inputs (`WorldSnapshot` plus `PlannerConfig`; `PathRequest` plus a
  keep-out copy). The worker's priorities become **PLAN, PATH, REBUILD** (PATH added by this skeleton). In the sim
  and in replay the PLAN and PATH jobs run inline at step 12 while RUNNING, so the run is deterministic
  (`Robot.stepWorker`).

**Replay rule (unchanged in kind).** A worker result is used at a loop the log names (`WorkerInputs.seq` and
`jobKind`): replay recomputes the job inline from the logged snapshot and uses its result on the same loop. A job is a
pure function of its posted inputs, so the bytes match (`ReplayParityTest` with AUTO and autonomy goldens, lane A and
lane C).

## 4. World model (`world/`, lane B)

`WorldModel implements WorldView, WorldStep`. Everything is a preallocated array of primitives; nothing allocates
after INIT. Times are match seconds from `MatchClock`; positions are in the field frame (meters). The planner never
reads `WorldModel` directly: step 12 copies what it needs into its own `WorldSnapshot`.

### 4.1 Balls (`BallMap`, `BallTracker`)

| Field | Size | Meaning |
|---|---|---|
| `x`, `y` | 48 tracks | Field position (m) |
| `kind` | 48 | `BallKind`: POLLEN, NECTAR_RED, NECTAR_BLUE, UNKNOWN |
| `conf` | 48 | 0 to 1, the chance the ball is still there |
| `sigma` | 48 | Position sigma (m); grows with time since last seen |
| `source` | 48 | SEEN, PRIOR_GARDEN, PRIOR_SPILL, PRIOR_PARTNER_DROP, PRIOR_WALL_ROW, PRIOR_LOADING_ZONE |
| `lastSeenS` | 48 | Last time a detection was associated |
| `group` | 48 | Group id: lane (a line along a wall), cluster, or single (`AUTO-PLANNER.md` 4.3) |

- **Association:** nearest neighbor within a gate of 0.10 m plus 2 sigma, same color class; at most 16 detections x 48
  tracks per frame. A detection with no match opens a track at confidence 0.5; a second frame confirms it (0.8).
- **Decay:** a track in view but not detected loses confidence fast (half-life 0.3 s [TUNE]); out of view it decays
  slowly (half-life 8 s in TeleOp, none in AUTO for priors on our half, because G402 keeps opponents off it) and its
  sigma grows at 0.05 m/s [TUNE]. A pickup counted by S2 removes the nearest track in the mouth.
- **Priors** seed tracks at known places with their own confidence: the GARDEN line (4 POLLEN against the audience
  wall, manual 10.3.1), the partner's staged pre-loads (preset P6), the spill clusters predicted from the HIVE belief
  at each TIP (`AUTO-PLANNER.md` 4.3 geometry), the LOADING ZONE NECTAR count, and wall rows: spilled balls roll to the
  walls (the world-record video shows rows along the audience and rear walls).
- **Opponent NECTAR** is tracked too, never a target (G408): it feeds the visor guard and adds path cost.
- **Across the field:** the map holds the whole field, but only the forward camera cone refreshes it. In TeleOp the
  planner treats "look" as an action (section 6.3).

### 4.2 Robots (`RobotTracks`, `OccupancyGrid`)

- **Grid:** 24 x 24 cells of 6 in (the manual's 144 in field), one byte each, log-odds with decay (half-life 2 s,
  faster for cells just seen empty). Static elements (walls, HIVE legs and foot bars, FLOWER bases, GARDEN tape) are
  masked from the static map so they never read as robots. Decay is time-sliced: one row per loop.
- **Tracks:** at most 3 (partner, two opponents), each a constant-velocity filter (x, y, vx, vy, covariance 4 x 4),
  with `kind` (PARTNER, OPPONENT, UNKNOWN), `conf`, `lastSeenS`, and `stationaryS` (time still, which makes a parked
  defender a keep-out that removes shot spots and sources, as the record match showed).
- **Evidence:** webcam free-space clusters (a robot-sized obstacle above the floor), ROBOT SIGN rectangles (R401/R402
  guarantee a red or blue patch at least 6.5 x 2.5 in on two faces) for partner versus opponent, a wall beam much
  shorter than the ray cast of the static map (balls beyond about 0.75 m can cause this, so a beam alone gives
  "occupied, unknown kind"), the block detector and IMU contact (`AUTO-PLANNER.md` 9), and priors (partner lanes and
  park from the preset; opponents on their half in AUTO).
- **Output to paths:** each confident track becomes a keep-out circle of radius (robot half-diagonal + ours + 2 sigma)
  valid for a time window (`nav/PathRequest.obstacles`, the G31 path of `AUTO-PLANNER.md` 10.4).

### 4.3 HIVE fill belief (`HiveBelief`)

The 31-bin fill table of `AUTO-PLANNER.md` 4.2, kept per HIVE face (ours and the opponent's, for spill prediction),
with these extensions:

- **TeleOp:** the partner's shots are unknown, so between TIPs the table spreads by a cadence model (the record
  alliance tipped every 8.0 s on average in TeleOp, which is about 1 POLLEN-equivalent per second across both robots)
  and collapses at every TIP seen on the tags. Used for the "finish a TIP" value, shown as a range.
- **Transition TIPs count as AUTO** (manual 10.5.B): a TIP that completes before TELEOP starts scores as an AUTO TIP.
  The belief credits a volley released by 29.4 s with its TIP value even when the TIP is seen after 30 s.
- **Mid-tip** blocks shots and spill-zone legs (G409), as before.

### 4.4 FLOWER belief (`FlowerBelief`)

Per FLOWER: `pollenMean` (0 to 4), `state` (`FlowerState`: FULL, PARTIAL, RELEASED, UNKNOWN), `freshness` (FRESH,
STALE, UNKNOWN), `ourNectarOnTop`, `lastCheckS`.

- Start: all four FULL with 4 POLLEN.
- Our pulls: exact, from S2 counts.
- Partner: from the preset's claims; P0 counts 0.7 availability.
- AUTO: our two FLOWERs cannot be touched by opponents (G402), so the belief is deterministic except for the partner.
- TeleOp: a robot track (or occupied grid cells) at a FLOWER's retrieval side for about 2 s raises P(released); time
  since the last check decays toward UNKNOWN.
- Camera confirm: the FLOWER column box projected into the image with the pose at capture time; yellow, red, and blue
  pixel and blob counts inside it (`WebcamInputs.flower*`) give 4, 3, 2, 1, or 0 and stamp FRESH. At the 25 deg mount
  this works from about 0.5 to 2 m; at the steep mount only the bottom ball within about 0.4 m (a go/no-go at
  pre-dock).
- Ownership (the top NECTAR near the top ring) is never seen at range; it is a belief from our own placements.

### 4.5 Sources and partner presets

`AUTO-PLANNER.md` 4.3 and 4.4, with one new preset and two new source kinds:

| Preset | What the partner does | New fields |
|---|---|---|
| P0 to P5 | As in `AUTO-PLANNER.md` 4.4 | none |
| **P6 Donor** (new) | Stages its 4 pre-loads on the tiles touching it (G304.G) at a spot declared in INIT, holds still until a declared time, then leaves and parks | `dropX`, `dropY`, `dropHeading` (the row), `holdUntilS`, `parkSpot` |

New sources: **PARTNER_DROP** (a 4-ball lane at the P6 spot, ready at 0 s) and **WALL_ROW** (balls that rolled to a
wall after a spill, refreshed by the camera; a lane pickup). The partner's identity is never in code or data.

## 5. Perception (`perception/`, `io/hardware/BallColorProcessor`, lane B)

### 5.1 Sensors and what each can see

| Sensor | Sees | Does not see |
|---|---|---|
| Limelight 3A (turret, pitched up for the HIVE tags) | HIVE tags (up CELL, TIPs, fixes), the HIVE, tall robots close by | The floor (its lowest ray rises above horizontal) |
| C270 webcam (front, fixed) | The floor ahead in a 45 x 35 deg [VERIFY intrinsics] cone: balls, lower robot bodies, FLOWER stacks (range per mount, 5.2) | Behind and beside; the last 0.3 m before the mouth at the 25 deg mount |
| Four wall beams | One range each (front, left, right, rear) | Kind of object |
| S1 color, S2 beam, S3 laser | Held balls | The field |
| Pinpoint, IMU | Pose history (gives each frame its capture pose), tilt, contact jerk | Obstacles |

### 5.2 Webcam mount ([DECIDE] P1)

| Pitch down | Floor seen ahead of the front face | Use |
|---|---|---|
| As built (steep, local CAD value) | about 0.1 to 0.5 m, narrower than the robot | Mouth camera only: G408 guard, final nose-in |
| 30 deg | about 0.27 to 1.4 m | Compromise |
| **25 deg (recommended)** | **about 0.32 to 2.3 m, 0.4 to 2.0 m wide** | Spill rows, GARDEN, partner drops, robots ahead, FLOWER stacks |

Range error grows with the square of range: about 3 cm at 1 m and 11 cm at 2 m per 0.5 deg of pitch error, so the
usable range for choosing a target is 2 to 2.5 m. Farther balls are low-confidence hints the planner re-looks before
committing. A movable two-position mount is not allowed by the hard-stop rule, so one angle is picked.

### 5.3 Pipeline

1. **VisionPortal** at 320 x 240 MJPEG, up to 30 fps, live view off in competition builds, exposure, gain, and white
   balance locked [VERIFY each C270 control]. Streaming is never stopped mid-match (about 1 s to resume); work is
   switched with `setProcessorEnabled` and a frame-rate cap (10 to 15 fps when not collecting).
2. **One custom `BallColorProcessor`** (not the SDK blob processor, which allocates per frame): one YCrCb conversion,
   three `inRange` masks (yellow, red, blue), one morphological open, `connectedComponentsWithStats` into
   preallocated Mats; no `findContours`, no per-frame Java objects. Region of interest below the projected horizon.
3. **Per-blob filters**, in order: roundness and fill; size versus range (a blob must be the size a POLLEN or NECTAR
   would be at the floor point it projects to: rejects tape, trim, signs, and robot parts); in-field check (the floor
   point lies inside the field minus a wall margin and outside the HIVE footprint: rejects people in yellow vests and
   red or blue clothing behind the clear walls, seen in the record video); two-frame persistence in the tracker.
4. **Touching balls** merge into one blob: count estimate from area over single-ball area at that range, and the group
   shape (lane if elongated along a wall).
5. **Free-space scan:** per column bin (32 bins), the lowest pixel row that is neither floor (gray tile, learned in
   INIT from the patch ahead) nor a ball blob; static elements are masked by projecting the known map.
6. **ROBOT SIGN boxes:** red or blue rectangles of aspect near 2.6 above the floor, up to 4 per frame.
7. **FLOWER column check:** the loop sends the projected box of the FLOWER of interest in `WebcamOutputs`; the
   processor counts colored pixels and blobs inside it.
8. **Hand-off:** the processor thread writes a seqlock double buffer of primitives; the loop copies it at step 3 into
   `WebcamInputs`. All geometry (pixel to floor, track association) runs on the loop thread from logged inputs, so it
   replays.

**Budget [est, MEASURE on the hub]:** 8 to 15 ms per frame on one hub core, so 25 to 45 % of one core at 30 fps. The
loop runs on another core but shares memory bandwidth and GC, so the loop period is measured with the processor on
and off (FieldLab card FL-VIS-2). Latency about 60 to 90 ms capture to use; every detection uses the pose at its
capture time, and detections are dropped while the camera yaw rate is over a limit (motion blur).

**Practice display:** boxes through `Kinetic.vision("Front")`, no image stream (R704). Field markers for ball and robot
tracks and a coarse grid heat map are requests to Kinetic (`kinetic-requests.md`, filed by lane B), never edits to the
pinned copy.

### 5.4 What perception cannot do, and the legal substitute

| Wanted | Why not | Substitute |
|---|---|---|
| See every ball on the field at once | One forward camera; a second UVC camera is legal but doubles hub vision CPU; any extra processor is illegal (R702) | Belief from priors and history; "look" actions; a second webcam only if FieldLab shows headroom ([DECIDE] P2) |
| Neural ball or robot detection | No legal accelerator; CPU-only on the hub is too slow | Color blobs, signs, free space |
| Robot-to-robot or scoreboard link | R704 | INIT presets, driver hints in TeleOp |
| LiDAR, depth, or stereo cameras | R707/R708 | Wall beams, free space |
| Multizone ToF sensor | Needs a Q&A ruling (firmware upload, R702) and is slow on hub I2C | Not planned |

## 6. Task planner (`auto/plan/`, lane A)

Reuse `AUTO-PLANNER.md` 3 to 12 as written: `WorldSnapshot`, `Task`/`TaskKind`/`TaskMenu`, `TaskScorer`,
`VolleyModel`, `RatesTable`, `RiskModel`, `HorizonSearch` (depth 3, 6 candidates, 600-node pool, one chance split),
`PartnerModel`, `TimingModel`, `PlanJob`/`PlanResult`, `PlannerFallback`, `ParkGuard`, `ReplanTriggers`. The planner
reads `WorldView` only through `WorldSnapshot.copyFrom` at post time.

### 6.1 Extensions for AUTO (from the world-record analysis)

1. **Late TIP credit:** a volley whose last ball is released by 29.4 s (the existing no-new-gate-turn time) scores its
   TIP value even if the TIP is seen after 30 s (manual 10.5.B).
2. **P6 donor preset and the PARTNER_DROP source** (4.5).
3. **WALL_ROW source** for spill balls along our half's walls, with own NECTAR worth 5/3 (the route to a 4th AUTO TIP
   needs at least 7 equivalents from spills).
4. **Shoot on the move into PARK:** a SHOOT task variant on a lane leg whose end is the park spot, so the last volley
   costs no stop.
5. **Faster GARDEN entry:** the GARDEN pickup is a wall-lane sweep at speed (the record route takes 2.0 s including the
   back-out), with the 6.3 corner routine as the fallback when the camera or the count says balls are out of line.
6. **Two FLOWER pulls in AUTO** are allowed when the timing model says they fit; the shovel v2 pull time decides
   (a pull of 2.5 s or less from pre-dock is what makes the record shape fit; `TimingModel` keeps the v1 placeholder
   until SHOVEL-SPEC-v2 times land).
7. **Element awareness:** a source the camera sees missing (GARDEN slot empty, partner row gone) drops its probability
   at once and triggers a re-plan; a source seen that was not expected (a spill row) joins the menu.
8. **New shot spots** for the AUTO node table (`AUTO-PLANNER.md` 5.1): the rear CELL from the field side of the rear
   FLOWER and from its dock pose (the dock pose is already a rear-CELL spot, so no move after the pull), and the
   audience CELL from the GARDEN side of the red-wall FLOWER or the audience lane (the red-wall FLOWER's dock pose is
   about 79 deg off the audience CELL's axis, past the 70 deg turret limit [est]).

### 6.2 TeleOp horizon (`Horizon.TELEOP`)

- **Value:** points per second over a rolling 10 to 15 s window (3 tasks at most), plus a terminal value of held
  balls and the fill belief. The AUTO terminal rule (always parked by 29.0 s) is replaced by the endgame rule (6.4).
- **Menu additions:** COLLECT_SEEN over the whole field (TeleOp allows the opponent half; opponent NECTAR never),
  COLLECT_LOADING_ZONE (own NECTAR), COLLECT_WALL_ROW, SCAN (turn to sweep the camera over a region whose ball
  confidence is low and whose expected value is high: active perception), YIELD (wait at a safe spot while a track
  clears a lane), and FLOWER_PULL / FLOWER_NECTAR under their existing gates (FLOWER_NECTAR only in the last 60 s,
  G410, and the lob bench gate).
- **Shot spot choice** uses the robot tracks: a spot within a track's keep-out, or behind a stationary defender, is
  dropped (the record alliance kept its 8 s cadence from rear and wall-side spots while a defender sat in front of
  the audience face).
- **The target flips every TIP:** the planner plans the hold-through-TIP and move-to-the-other-face pattern
  explicitly (the up side is part of the node state).
- **Re-plan triggers:** the AUTO list (`AUTO-PLANNER.md` 9) plus: a new confident ball group, a robot track entering
  the active leg's corridor, a FLOWER belief change, the driver's intent buttons, and every 2.0 s as insurance.
- **Budget:** the same node pool and the same 100 ms p95 hub budget per plan; posted predictively at task start.

### 6.3 Active perception (the SCAN task)

The value of a SCAN is the expected gain in reachable points from turning the camera over a region: (prior
probability of balls there) x (value of collecting them) x (chance the camera sees them) minus the time cost. The
robot's heading on legs is also a choice: when the planner can choose, legs lead with the camera (mecanum can strafe,
but strafing blind into traffic is the main contact risk).

### 6.4 Risk-aware endgame (decision DEC-12)

From 0:30 left the TeleOp value function is the risk-aware endgame policy the user chose: TIP first, then bank shots,
then the FLOWER NECTAR lob when its gates pass, with the park budget always reserved. The policy's FLOWER details stay
in the local endgame folder; the public code carries only its gates as named checks. `ForcedPark` (decision U2) still
owns the final drive: the planner drops every option that cannot finish before the forced park's start, and never
overrides it.

### 6.5 Interfaces lane A implements

- `auto/plan/TaskPlanner`: `post(WorldSnapshot, Horizon)`, `poll(PlanResult)`; the worker job lives behind it.
- `auto/plan/LegTimes` (lane C implements it from `nav`): leg time between two poses, lift up or down.
- `auto/exec/TaskExecution`: start a `Task`, tick it each loop into `Requests` and a drive goal, report its status.
  Lane C's autonomous TeleOp drives tasks only through this interface.

## 7. On-the-fly paths (`nav/`, lane C)

Unchanged from `AUTO-PLANNER.md` 10 in principle: **Kinetic plans, Queen Bee picks, Pedro follows.** This design moves
the live path code into `nav/` (used by AUTO and TeleOp alike) and adds dynamic obstacles.

| Class | Job |
|---|---|
| `nav/PathPlanner` (contract) | `plan(PathRequest, PathResult)`: a path from a pose to a goal around static keep-outs and the request's obstacle circles |
| `nav/PathService` | The worker job (priority PATH): Kinetic `KineticPathfinder.find` on a copied `KineticProject` with one `KineticKeepOut.circle` per obstacle; INIT on the main thread, the worker while RUNNING; a failed or late call falls back to the cached leg |
| `nav/LegLibrary`, `nav/LegGraph`, `nav/BlockMap`, `nav/JoinCheck` | `AUTO-PLANNER.md` 10.1 and 10.2: desktop-built legs between key nodes (`legs.bin`), time-dependent Dijkstra, live blocks, straight-join check; `LegGraph` also implements `auto/plan/LegTimes` |
| `nav/KineticToPedro` | Kinetic cubic segments to Pedro-free control points (0.25 in shape check, footprint sweep against keep-outs); `drive/PedroBridge` (the only Pedro owner) builds the chain from them |
| `nav/StaticKeepOuts` | The HIVE frame base (49.46 x 38.95 in, manual 9.6) inflated by half the robot plus a margin, FLOWER bases, the walls, and the AUTO center-line margin (G402); one table used by paths, avoidance, ray casts, and the camera's static mask |

- **Live re-path triggers:** a track's keep-out crosses the active path within the next 1.5 s of travel, a block, a
  bump, or a goal change. Re-plans start from the pose one planner deadline ahead with the velocity-seeded first
  handle (`AUTO-PLANNER.md` 9). No new path inside `NO_REPLAN_IN` of the goal except for a block or a contact.
- **Every finishing move gets keep-outs too:** `DriveToPose` assists today drive straight, which is why the sim flags
  G417 (a HIVE leg) on TeleOp score-spot drives. All assist drives move to a `JoinCheck`ed join or a `LegGraph` leg.

## 8. Local avoidance (`nav/avoid/`, lane C)

The path planner handles obstacles seconds ahead; `nav/avoid/LocalAvoider` handles the next half second, every loop,
after the drive step computes its command (pure, zero allocation, about 0.05 ms).

| Rule | Behavior | Default [TUNE] |
|---|---|---|
| HIVE frame | Never enter the inflated frame base. A command whose next 0.3 s would cross it is projected onto the boundary (slide along it) | inflation = half-diagonal + 2 in |
| Speed near tracks | Scale speed by distance to the nearest track's edge along the travel direction: full at 0.9 m, linear to 0 at 0.15 m; tracks behind count only through their beams | 0.9 m, 0.15 m |
| Time to contact | Stop if the time to contact with a track (relative velocity) is under 0.4 s | 0.4 s |
| Yield (partner) | Right of way: the robot already in a shared lane keeps it; at a tie, the robot heading toward its own LOADING ZONE yields; ours yields by default in TeleOp when the partner track's intent is unknown | yield wait 1.5 s, then re-path |
| Yield (opponent) | Never wait more than 1.0 s for an opponent (or an UNKNOWN track); re-path around it | 1.0 s |
| Unknown tracks | An UNKNOWN track counts as an opponent (wait, pin) and gets a wider keep-out for slow, stop, reach, and turns until it is classified; contact and push timing use its true size | 0.10 m |
| Push limit | Contact (block detector or IMU jerk) while commanding into a track: at most 1.0 s of push (the forced park's `PARK_PUSH_MAX_S` rule), then back off 4 in and re-path | 1.0 s |
| Pin (G421) | Never hold an opponent against a wall or element: if contact with an opponent lasts 1.5 s with the robot still while our command pushes into it, back off at once (far inside the 3 s limit). A hold (zero command) or a partner track never starts a back-off; an UNKNOWN track does (`AUTONOMY-LANE-C.md` 9 has the rules check) | 1.5 s |
| Tip and entangle (G420) | No wedge moves: avoidance never drives into a robot at an angle under 30 deg to its face while it is turning | n/a |
| Stationary defender | A track still for 3 s becomes a hard keep-out for paths and removes its shot spots and sources from the menu | 3 s |
| Lost pose trust | Speed capped at 0.3 of full and no new path until trust returns (`ARCHITECTURE.md` 8) | 0.3 |

**Contact rules in AUTO:** never cross the center-line margin (G402); a robot on our half in AUTO can only be the
partner, so the partner preset's lanes are time-windowed costs, and an unexpected track is treated as the partner.

## 9. Driver override and safety (`autonomy/`, lane C)

- **The mode:** `AUTONOMOUS` is a new `TeleOpMode` (append-only enum), picked in INIT like the other modes. Gamepad 1
  keeps its rule stops; the robot drives, collects, shoots, pulls, and parks on its own. ([DECIDE] AU-1: this is the
  recommended form; the alternatives are a hold-to-run deadman or a gamepad 2 toggle, both weaker for the driver.)
- **Take over:** a hard stick push (`QbTuning.TeleOp.HARD_PUSH` for `HARD_PUSH_S`, the existing rule) hands the drive
  to the driver at once; the autonomy keeps the mechanisms safe (no new shot starts while the driver drives) and
  resumes after `Autonomy.RESUME_IDLE_S` of no stick input. RT held still fires through the fire gate; any assist hold
  wins over the autonomy while held. This keeps holds-not-toggles: the only toggle is the INIT mode pick, already an
  approved exception.
- **Driver intent buttons** on gamepad 2 (P4, legal in TeleOp): taps for "partner going to the rear FLOWER", "partner
  shooting the audience face", "defender on us", "FLOWER taken". They are logged inputs that set world model hints
  (claims and keep-outs with a time window). ([DECIDE] AU-2.)
- **Authority order (top wins):** rule stops and interlocks (G407 count, G408 visor, G409 mid-tip, clearance), the
  forced park (U2), the driver's hard push, assist holds, the autonomy.
- **Safe states:** pose trust LOST gives HOLD (no drive, mechanisms safe) with an alert; a worker failure or two late
  plans in a row gives the rule-based fallback (`PlannerFallback`); a perception fault drops perception-only tasks
  (COLLECT_SEEN, SCAN) and keeps belief-driven ones; `Autonomy.ENABLED` false (whileRunning = false) removes the mode
  from the INIT picker.
- **Never in AUTO:** gamepad input is ignored in AUTO (G401); intent buttons work only in TeleOp.

## 10. Loop-time budget

Main thread, hub p95 [est], added to `ARCHITECTURE.md` 5.7 (total compute target 4 ms p95):

| Section | Work | Budget | Test |
|---|---|---|---|
| Step 3 | Copy the webcam buffer (fixed arrays) | 0.02 ms | `ZeroAllocTest` (extended) |
| Step 6 `WorldStep` | 16 detections x 48 tracks association; 3 robot tracks; one grid row decay; HIVE and FLOWER events; priors on events only | 0.15 ms, 0 bytes | `WorldZeroAllocTest`, `WorldCpuBudgetTest` (lane B) |
| Step 7 executor | `TaskExecutor.tick`, `ParkGuard`, `ReplanTriggers` (unchanged from `AUTO-PLANNER.md` 20) | 0.2 ms, 0 bytes | `CommandTickAllocTest` (lane A) |
| Step 7 autonomy | Mode logic, override, intent hints | 0.03 ms, 0 bytes | `AutonomyZeroAllocTest` (lane C) |
| Step 10 avoidance | `LocalAvoider.filter` over 3 tracks and the static keep-outs | 0.05 ms, 0 bytes | `AvoidZeroAllocTest` (lane C) |
| Step 12 post | `WorldSnapshot` copy (about 2 KB with the TeleOp fields) or a `PathRequest` | 0.05 ms, 0 bytes | `PlannerAllocTest` (lane A) |
| **Added** | | **about 0.45 ms** | |

Off the loop thread: one plan, 600 nodes, 0 bytes, 100 ms p95 hub, late over 150 ms; one live path, one call per
request, 30 ms p95 hub [est] inside the pathfinder's ratcheted allocation allowance; the vision processor 8 to 15 ms
per frame on its own thread. Laptop limits are hub limits divided by `HubFactor` F (8 until FieldLab measures it).

## 11. Simulator (`sim/`, lanes D, B, A)

### 11.1 Physics (lane D, `sim/world/`)

- **Contact:** a hand-written 2D solver (decision AU-3: no new library, so `--offline` builds and the public repo stay
  simple): oriented box versus oriented box (robots), box versus segment (walls, HIVE legs and foot bars, FLOWER
  bases), circle versus box (balls versus robots and elements), circle versus circle (ball-ball). Sequential impulses
  with friction and restitution, fixed 2 ms steps, seeded `SplittableRandom`, no wall clock, `SimStateHashTest` holds.
- **Balls roll:** rolling resistance and wall restitution (the existing `BallWorld` slide becomes the default of a
  physical mode; `ModeCompare` keeps RULE mode as the reference).
- **Robots:** our chassis gets contact forces into `DrivePlant` (a push slows and turns it; wheels slip beyond
  mu N); partner and opponents are `SimAgent`s with the same box and a simple drive model.
- **Agents and policies:** `AgentPolicy` implementations: STATIONARY (today's box), DONOR (P6: staged pre-loads, hold,
  then park), SCRIPTED (waypoints with times, for the record route's partner), CYCLER (collect nearest own-color
  balls, shoot from a spot, park late; for TeleOp traffic), DEFENDER (drive to a face of our HIVE and sit, or shadow
  our robot within G421 limits). Each agent is drawn in the 3D view and blocks wall beams and the camera (it registers
  with `FieldBlockers`).
- **HIVE hinge physics** (gravity, ball torques, dampers, stops) is MV-P in `SIM-3D-DESIGN`; lane D builds it only
  after the contact solver passes its tests.

### 11.2 Sensors (lane B, `sim/perception/`)

`GeometricWebcam implements SimWebcamModel`: projects true balls, agents' sign faces and lower bodies, and FLOWER
contents through the same pinhole model as `perception/CameraModel`, with pixel noise, pitch noise, a size-dependent
miss rate, occlusion by agents (ray test), merging of touching balls, false positives at a set rate, latency, and a
frame rate; fills `WebcamInputs` exactly as the hardware would. Rendering real frames for threshold tuning is a later
desktop-only tool, never in CI.

### 11.3 Referees

The TeleOp referee stays in `sim/ball/Referee` (lane D owns it). Lane A adds `sim/auto/AutoReferee`: LEAVE, AUTO
PARK, AUTO TIPs including TIPs that complete in the transition, AUTO fouls (G402, G403, G407, G409).

## 12. Benchmarks

### 12.1 The world-record AUTO route as a scripted benchmark (lane A, `sim/auto/`)

The route (red, all on red's half; times are AUTO seconds read from the match video, +/- 0.5 s):

| # | Leg | Record time |
|---|---|---|
| 1 | Shoot 4 pre-loads at the audience CELL from the start against the audience wall, beside the GARDEN (TIP 1 at 3.9 s) | 0.4 to 3.9 |
| 2 | Sweep the GARDEN along the audience wall | 3.9 to 6.0 |
| 3 | Drive up the alliance-wall side to the rear wall | 6.0 to 7.7 |
| 4 | Shoot 4 at the rear CELL from the LOADING ZONE side of the rear FLOWER | 7.7 to 9.9 |
| 5 | Pull the rear FLOWER (the intake noses in; no separate tool) | 10.1 to 13.6 |
| 6 | Shoot 4 from the same spot (TIP 2 at 17.4 s) | 14.1 to 16.1 |
| 7 to 8 | Drive to the alliance-wall FLOWER and pull it | 16.6 to 20.2 |
| 9 | Shoot 4 at the audience CELL from the GARDEN side of that FLOWER | 20.7 to 23.2 |
| 10 | Sweep the partner's 4 staged pre-loads | 23.7 to 25.1 |
| 11 | Shoot them at the audience CELL | 25.7 to 28.2 |
| 12 | Park in the LOADING ZONE | 28.6 to 29.6 |
| - | TIP 3 completes in the transition and counts as AUTO | 30.9 to 32.2 |

76 points = LEAVE 2 x 3 + AUTO PARK 2 x 5 + 3 TIPs x 20. 20 POLLEN feed 3 TIPs, which is every POLLEN AUTO can reach on
one half without spills, so 76 is the ceiling of a spill-free AUTO; a 4th TIP (96) needs spill balls and two scoring
robots.

**Benchmark harness:**

1. `RecordRouteBenchmark` runs a **scripted Queen Bee version** of the route as a Mode 2 route (`auto/routes`, a
   generic name, no team named) with the partner as a P6 DONOR agent: start at GL (side on the audience wall), rear
   CELL from FRpre then FRdock, audience CELL from A2 or the audience lane.
2. The same harness runs **Mode 1** (the planner) with preset P6 on the same start and seeds.
3. Both are scored by `AutoReferee` over 50 seeds at shot hit rates 0.85, 0.95, and 0.98 (the sim's shot truth set to
   that rate), and with oracle shots.
4. The report prints a leg-by-leg timeline next to the record times, the park time, P(3 TIPs), and mean AUTO points.

**Pass lines (hard, `AutoSimRegressionTest` and the nightly table):** Mode 1 mean AUTO points at least the scripted
route's on every hit rate, minus 1 point of seed noise; Mode 1 parks by 30.0 s in every seed; with oracle shots and a
shovel pull time of 2.5 s or less, both reach 3 TIPs. The expected numbers from the hit-or-miss enumeration are 57,
65, and 70 points at hit rates 0.85, 0.95, and 0.98 for the record shape, and 59, 67, and 72 when the last volley is
swapped for own NECTAR from the first spill [est]. Hit rate is the lever: each 0.05 is worth about 5 AUTO points.

**Timing reality [est, `TimingModel` today]:** the scripted version parks at about 29.5 s, 1 to 2 s past the park
guard. It fits with a shovel pull of 2.5 s or less, a GARDEN wall sweep instead of the slow corner creep, and the last
volley shot on the move into PARK. The benchmark prints which of these it used.

The merged run of this benchmark (20 seeds, two pull times) and of the TeleOp runs below is in
`AUTONOMY-BENCHMARK.md`.

### 12.2 TeleOp benchmarks (lane C, `sim/autonomy/`)

- Solo autonomous TeleOp, no opponents: TIPs per minute and points; the record alliance's cadence was one TIP every
  8.0 s for two robots.
- With a CYCLER partner and two CYCLER opponents: no G417 flag, no pin over 1.5 s, contact time per minute under a band.
- With a DEFENDER parked at the audience face from 1:20: the cadence drops by at most 25 % (the record alliance kept
  its cadence from other spots).
- Endgame: parked at 0:00 in at least 99 % of 200 seeds; the forced park never overridden.

## 13. FieldLab and hardware tuning list (HW-TUNE)

FL-VIS-1 C270 intrinsics at 320 x 240 (checkerboard or the SDK calibration); FL-VIS-2 hub CPU and loop period with the
processor on and off at 10, 15, and 30 fps; FL-VIS-3 exposure, gain, and white-balance lock; FL-VIS-4 detection range
for POLLEN and NECTAR on gray tiles under event-like light; FL-VIS-5 false positives with bright clothing behind the
walls; FL-VIS-6 capture-to-use latency (turn in place with a ball in view); FL-VIS-7 pitch residual under
acceleration; FL-VIS-8 Driver Station link quality with the webcam on USB 2.0 versus a powered hub on USB 3.0
([DECIDE] P3); FL-VIS-9 FLOWER column check at 0.5, 1, and 2 m with 4, 2, and 0 POLLEN; FL-VIS-10 wall beam against a
robot versus a ball at 0.5 to 1.5 m; FL-VIS-11 the Limelight peek at a loaded up CELL (experiment). Plus the planner's
rates and times (`data/measured.json`), the avoidance gains, and the block detector thresholds.

## 14. 3D view

- **Now: AdvantageScope** with the built-in 2026-2027 field and the G47 log names (`SIM-VIEW.md`). New entries
  (written by the sim recorder and the hub writer, lane D): `AScope/Field/Partner` and `AScope/Field/Opponents`
  (Pose3d), `AScope/Field/Tracks/Robots` (Pose3d[] of the belief tracks), `AScope/Field/Tracks/Balls/<kind>`
  (Translation3d[] of the belief ball map, so belief and truth can be compared), `AScope/Field/Path/Active`
  (Translation3d[]), and `AScope/Robot/Components` (Pose3d[] in the order of the robot model's components: turret,
  hood, lift, shovel, intake).
- **Robot model:** AdvantageScope's custom robot format is a folder with a config file and one glTF per moving
  component. A **local** tool outside the repo converts the robot STEP to that folder (one glTF per component,
  component origins from the CAD), runs under the CAD memory guard, and is first proven on one small module. The model
  and its config stay local until `data/decisions.json` shows `cad_approved` and `design_frozen` (decision R1);
  `check_public.py` and `CommittedLogsStayManualTest` guard it. The repo carries only a template config with no CAD
  numbers.
- **Later: Kinetic 3D** (G47 playback, live sim through `KineticSimHost`) when Kinetic ships it; the same names are
  kept, so nothing changes on the Queen Bee side. Live streaming stays desktop-only (R704), checked by an `arch/`
  source scan.

## 15. Decisions for the user

Decided 2026-12-18: P1 is 25 deg down (applied in the CAD), and AU-1 to AU-5 are approved as recommended. P2 and P3
stay open until FieldLab.

| # | Question | Recommendation |
|---|---|---|
| P1 | Webcam pitch (a CAD change) | **Decided: 25 deg down** |
| P2 | Second webcam | Not now; only if FieldLab shows hub headroom |
| P3 | Webcam USB port | FieldLab test first (USB 2.0 shares the Wi-Fi radio) |
| AU-1 | How the driver keeps control of the autonomous TeleOp | INIT-picked mode, hard stick push takes over, resume after idle (section 9) **Approved.** |
| AU-2 | Driver intent buttons on gamepad 2 | Yes, four taps (section 9) **Approved.** |
| AU-3 | Rigid-body library for the sim, or hand-written | Hand-written 2D solver **Approved.** |
| AU-4 | Could the full-width intake pull a FLOWER stack without the shovel (the record robot does) | A bench question for the shovel v2 work; the planner supports both through `TimingModel` **Approved.** |
| AU-5 | One FieldLab test of a Limelight "peek" at the up CELL fill | Yes, as an experiment only **Approved.** |

## 16. Changes to other design files

- `ARCHITECTURE.md` 4: new packages `world/` (pure), `perception/` (pure), `nav/` (live paths; uses Kinetic's
  pathfinder), `nav/avoid/` (pure), `autonomy/`; `ComputeWorker` gains the PATH priority; `RobotHooks` gains the
  step 6 `world` hook. `auto/paths/` stays reserved; its classes live in `nav/` because TeleOp uses them too.
- `AUTO-PLANNER.md` 3.2: `SourceModel` and `FlowerModel` become `world/` classes (`WorldModel`, `FlowerBelief`);
  `HiveBelief` lives in `world/` and reads `game/HiveModel`'s tilt state and TIP events; `PartnerModel` stays in
  `auto/plan` and reads `world/PartnerPreset` (P6 added). Section 4.4 gains P6; section 7 gains the late TIP credit.
- `io/WebcamInputs` and `WebcamOutputs` gain the fields of 5.3 (count estimates, signs, free space, FLOWER column;
  the processor mode and the FLOWER box); the replay golden was regenerated for the new record layout.

## 17. Lanes and file ownership

Four lanes work in parallel on local branches cut from `autonomy/base`. Each lane owns its files alone; a lane that
needs a change in a file it does not own writes the request in its report, and the integrator makes it.

| Lane | Owns (main) | Owns (test) |
|---|---|---|
| A planner and AUTO | `auto/plan/**`, `auto/exec/**`, `auto/routes/**`, `opmodes/QbAuto.java`, `game/FieldPoints.java` (new nodes only) | `auto/**`, `sim/auto/**` |
| B perception and world | `perception/**`, `world/**` (except the contract files below), `io/hardware/WebcamIOHardware.java`, new `io/hardware/BallColorProcessor.java` | `perception/**`, `world/**`, `sim/perception/**` (except the contract) |
| C autonomy and paths | `nav/**`, `autonomy/**`, `teleop/**`, `drive/**`, `config/Bindings.java` | `nav/**`, `autonomy/**`, `teleop/**`, `drive/**`, `sim/autonomy/**` |
| D sim physics and 3D view | `logging/AScopeContract.java`, `logging/AScopeFrame.java`, `logging/AScopeView.java` (the new view entries of section 14), plus the view-entry block of `logging/LogSchema.java` only | `sim/world/**` (except the contract), `sim/ball/**`, `sim/view/**`, `sim/DrivePlant.java`, `sim/FieldBlockers.java`; outside the repo, the local glTF tool |

**Contract files (created by this skeleton; only the integrator changes them):** `world/WorldView.java`,
`world/WorldStep.java`, `world/BallKind.java`, `world/TrackKind.java`, `world/FlowerState.java`,
`world/PartnerPreset.java`, `world/WorldTable.java`, `nav/DriveGoal.java`, `auto/plan/TaskPlanner.java`, `auto/plan/Horizon.java`, `auto/plan/TaskKind.java`,
`auto/plan/Task.java`, `auto/plan/PlanResult.java`, `auto/plan/LegTimes.java`, `auto/exec/TaskExecution.java`,
`nav/PathPlanner.java`, `nav/PathRequest.java`, `nav/PathResult.java`, `nav/avoid/LocalAvoider.java`,
`nav/avoid/AvoidResult.java`, test `sim/world/SimArena.java`, `sim/world/SimAgent.java`,
`sim/world/AgentPolicy.java`, `sim/perception/SimWebcamModel.java`.

**Lane wiring files (each lane's own, the only way it reaches the hooks):** `world/WorldWiring.java` (B),
`auto/exec/AutoWiring.java` (A), `autonomy/AutonomyWiring.java` (C). `RobotFactory.teleopHooks` and
`RobotFactory.autoHooks` call them; the lanes never edit `RobotFactory`.

**Shared files (integrator only):** `Robot.java`, `RobotHooks.java`, `RobotFactory.java`, `RobotState.java`,
`config/Topics.java`, `config/QbTuning.java` (each lane edits only inside its own marked group; see below),
`config/TuningShadow.java`, `core/**`, `io/*.java` (Inputs and Outputs layouts), `logging/LogSchema.java`,
`io/replay/**`, test `sim/SimWorld.java`, `sim/SimParts.java`, `sim/WebcamIOSim.java`, `sim/MatchRunner.java`,
`arch/**`, `budget/BudgetHarness.java`, `budget/HubFactor.java`, the replay goldens, `docs/design/*.md` other than a
lane's own report, `docs/design/kinetic-requests.md` (lanes send requests in their reports).

**QbTuning groups:** `Planner` (lane A), `Perception` and `World` (lane B), `Autonomy`, `Avoid`, and `Nav` (lane C).
A lane adds fields only inside its own groups (they sit apart in the file, so merges stay clean); a lane never adds a
new group.

**Topics:** the skeleton adds one block per lane (`Auto/Plan/*`, `World/*`, `Vision/Webcam/*`, `Autonomy/*`,
`Avoid/*`, `Nav/*`). A lane needing a new name asks the integrator.

## 18. As built (2026-12-18)

Each lane's report says what its code does where it differs from this file; where they disagree, the report
describes the code.

| Lane | Report | What it built |
|---|---|---|
| A planner and AUTO | `AUTO-LANE-A.md` | The element-aware planner (`auto/plan`), the task executor (`auto/exec`), `QbAuto` Mode 1, and the record-shape scripts |
| B perception and world | `PERCEPTION-WORLD.md` | The webcam color processor, the camera model, the ball, sign, and free-space trackers, and the world model (`world/`) |
| C autonomy and paths | `AUTONOMY-LANE-C.md` | The autonomous TeleOp mode, live paths on the PATH worker, the rule avoider, the leg graph, and the driver override |
| D sim and 3D view | `SIM-ARENA.md` | The sim arena (2D contact physics, agent robots, contact fouls) and the autonomy view entries in the hub log and the sim recorder |
| Integration | `AUTONOMY-BENCHMARK.md` | The merge's wiring changes, the record AUTO route scripted against the planner, the autonomous TeleOp among agents, and the loop budgets |
| Round 2: plants | `AUTONOMY-LANE-C.md` 7 | The sim intake fixed (shovel map, indexer escapement, roller encoder rates, S1 pass length) and the `S2Health` stuck-blocked timer |
| Round 2: TeleOp | `AUTONOMY-LANE-C.md` 9 | The blocked-task exit, the alternate park spot, UNKNOWN tracks as opponents, track keep-alive, and wall-sensor robot evidence (`world/WallEvidence`) |
| Round 2: AUTO | `AUTO-ROUTES.md` | Two re-ordered record routes as Mode 2 scripts, the G409 fall keep-out in the AUTO sim and referee (`SpillFallZone`), and the mid-tip reflex fix |

**Integration decisions:**

- AUTO runs lane A's planner and executor (`RobotFactory.auto`). The TeleOp autonomy runs lane C's rule planner and
  task runner: lane A's planner is not TeleOp-ready yet (`AUTONOMY-BENCHMARK.md` 2, item 4).
- The world model runs in every match robot; it gets the HIVE model at construction and sets the webcam's mode,
  frame-rate cap, and FLOWER box each loop. The webcam pipeline runs on the Control Hub (no co-processor) and closes
  at OpMode stop.
- The hub log's autonomy view gets the world and, in TeleOp, the active path (file only, R704).
- Avoidance in TeleOp: `TeleOpDrive` runs the rule avoider in the AUTONOMOUS mode only (the forced park, the assists,
  and the autonomy), never on the forced park's PARKED hold and never on the sticks. The default competition TeleOp
  (AUTO_SCORE) and the other modes run unfiltered until the webcam robot tracks are validated on the robot
  (`AUTONOMY-BENCHMARK.md` 2).
- Avoidance in AUTO: `AutoDriveStep` runs the same rule avoider on the world model's robot tracks (section 8: the
  partner and an unknown track slow, stop, and yield; the HIVE slide; the back-offs), and holds still with BRAKE while
  pose trust is LOST or no pose is seeded (section 9's HOLD), so section 3's step 10 holds in AUTO too.
- One post-TIP dead time: the planner's CELL-ready time and the AUTO sim's TIP completion both use the robot's HIVE
  mid-tip window plus a tag latency (`PlannerConfig.tipDeadS`), the window the fire gate holds `HIVE_TIPPING` for.
- Kinetic needs from the lanes are in `kinetic-requests.md` (G43, plus G21 and G31 re-confirmed).

**Round 2 (`autonomy/r2`, 2026-12-18):** the plants, TeleOp, and AUTO lanes merged on main; the numbers are in
`AUTONOMY-BENCHMARK.md` 1.1 and 2.

- **Robot code changed in round 2:** `S2Health` times stuck-blocked from the first gate turn of a blocked spell (a ball
  staged over 3 s no longer faults S2 on its first feed). In TeleOp, `RulePlanner` and `AutonomousTeleOp` drop a
  SHOOT, COLLECT, or PARK that stays blocked for `Autonomy.BLOCKED_S` (2 s; at once on a pin or push back-off) and skip
  the target for 8 s; the park goes to Pmid, else the free and quicker of Plow and Phigh; `ForcedPark` takes the
  taken spots and, in the AUTONOMOUS mode only, holds a stall already partly in the zone. `RuleAvoider` treats UNKNOWN
  tracks as opponents with `Avoid.UNKNOWN_PAD_M` more keep-out (section 8's table); `RobotTracks` keeps a lost camera
  track for `World.ROBOT_HOLD_S` and drops one predicted into a wall; `WallEvidence` turns short wall-laser readings
  into 0.5 s tracks (off by default, see the review fixes below). In AUTO, lane A added `THREE_TIP_GARDEN_FIRST` and
  `THREE_TIP_PARTNER_FIRST` (second and third in the INIT menu), the AW script stand, `SpillFallZone`, and the
  director's mid-tip reflex fix. `Autonomy.ENABLED` stays off. **Where the avoider runs:** in TeleOp only in the
  AUTONOMOUS mode; in AUTO always (`AutoDriveStep`, since round 1), so the round-2 avoider and world changes (UNKNOWN
  tracks as padded opponents, the track keep-alive) change the competition AUTO on the robot loop too. The task-level
  AUTO sim (`AutoMatchSim`) has no world model and no robot tracks, so "Mode 1 is unchanged" there says nothing about
  them; `AutoWallEvidenceLoopTest` runs the AUTO on the robot loop with the production world model.
- **What it bought (sim):** the production TeleOp stack alone makes 10.0 balls and 45.2 points a match (3.0 and 27.5
  before) and parks every seed; among agents it starts 21 contacts and takes 1 pin in 6 matches (56 and 19 before) at
  41.3 points, but parks 0 of 6 (after the review fixes below). In the task-level AUTO sim with its G409 waits on and
  the 2.5 s pull, both re-orders keep 3 TIPs (76 points) on every oracle seed while the record shape and Mode 1 drop
  to 72; the waits cost about 3.9 s per 3-TIP AUTO, and at 3.1 s no route keeps 3 TIPs. Those waits are the sim's, timed from the landing; the
  robot's own hold (`AutoDriveStep`, review fixes) starts at the tip the world sees and is not in that sim. G409 is a
  verbal warning (a yellow card if strategic), not points, so the points columns need no penalty taken off.
- **Integration decisions:** the AutonomySim harness sets the sim plant's laser gain for both the autonomy and the
  baseline (the tuning default reads 0.3 of the true range in the sim; the robot value stays [MEASURE]), and no longer
  overrides the shovel map. `AutonomousTeleOpSimTest`'s "autonomy scores at least as much as the drive team" check is
  ignored with its reason (the sim driver collects since the plant fixes; the oracle-world autonomy does not yet); its
  HIVE-contact check stays live.
- **Review fixes (round 2):**
  - Wall-beam robot evidence is **off by default** (`World.WALL_ROBOT_RANGE_M` = 0, [MEASURE]) until the wall sensors'
    calibration is measured (FL-LOC-6 gain and offset, FL-08 laser scale): with the shipped gain against a laser at the
    sim's scale every beam reads short. When on, each face must first pass a static-wall check (its reading agrees with
    the ray-cast wall at 0.5 to 0.9 m on 2 samples in a row), and in AUTO a beam track gets the half prior (G402: the
    partner on our half, an opponent on theirs), as the webcam's tracks do. The INIT health report shows a PLACEHOLDER
    line while the laser gain, the S1 pass lengths, or the shovel servo map hold their shipped placeholders.
  - `AutoDriveStep` holds still for the G409 fall keep-out: for `SpillFallZone.FALL_S` after the world sees our HIVE
    tip, a leg whose footprint is in the tipping CELL's keep-out, or would enter it within 0.4 s, holds with BRAKE.
  - The test-isolation leak was `QbTuning.Loc.EST_MODE`: a localization run in APPLY left it set, and every later sim
    run in the JVM ran APPLY. A `MatchRunner` that names no mode now sets the shipping default (SHADOW).
  - The drive team's SCORE_SPOT leg contact (seed 5117, shipping SHADOW mode): `Detour`'s inside-start shortcut checked
    the straight line with the footprint's half side while `DriveToPose` turned, so a corner clipped a leg; it now
    checks the half diagonal.
  - A blocked PARK in the AUTONOMOUS mode marks its own task's spot (`targetId`), not the rule planner's current one.
- **Open after round 2** (`AUTONOMY-BENCHMARK.md` 5): the autonomy's collecting on the oracle world; parking among
  agents; three default-TeleOp forced-park bugs (a late park rolls at 0:00, a lift that stops 8 mm above down holds
  the park in TAKEOVER, a partner on the spot is driven into); the other TeleOp sim tests ignored on the sim driver's
  hands model; the AUTO planner does not plan the G409 waits yet (the drive step only holds).

## 19. Optional rear webcam

Status: **DESIGN ONLY**, gated on the shop bench test (cards FL-RW-1 to FL-RW-8 below), flag **off by default**.
Nothing is bought or built until the bench passes. History: the rear Limelight 3A option was dropped on 2026-12-18
because the REV Control Hub supports one Limelight 3A. This section replaces it with a second UVC webcam, which the
Control Hub's own vision code runs (VisionPortal). Two webcams on one Control Hub are untested, so the bench decides.
**User decisions 2026-12-18:** the mount is reserved (RW-1), USB layout A (RW-2), the pitch is set for the floor,
balls, and robots, with AprilTags only a bonus (RW-3), and the parts are listed as Hold items.

- **What it is.** A second Logitech C270 at the robot's top rear corner, facing rearward. It is mounted **portrait**
  (about 32.5 deg wide, 42.5 deg tall, from the SDK's built-in 640 x 480 calibration) and pitched **15 deg down**
  (RW-3, decided by the user 2026-12-18: "Prioritize for floor and game piece/robot recognition; additional AprilTag
  data is a bonus") as a fixed printed angle (hard stops only). The top edge of the view is about 6 deg above the
  horizon and the bottom edge about 36 deg below it. At that pitch it sees:
  - the floor from about 0.56 m behind the lens out to the far wall (the horizon stays in view), 0.6 m wide at 1 m,
    1.2 m at 2 m, and 1.8 m at 3 m;
  - balls (POLLEN 71 mm, NECTAR 91 mm) as targets from about 0.6 m to 3 m (POLLEN 54 px at 1 m, 29 px at 2 m, 19 px
    at 3 m) and as low-confidence hints to about 4 m (15 px), with a range error of about 0.09 m at 2 m and 0.2 m at
    3 m per 0.5 deg of pitch error;
  - robots: everything up to 18 in tall from 0.6 m out (start-size robots and every side sign), and up to 29 in (the
    R105 limit) from about 3 m. A 6.5 x 2.5 in ROBOT SIGN is about 126 x 48 px at 1 m, 66 x 26 px at 2 m, and
    34 x 13 px at 4 m;
  - FLOWERs: the column base from about 0.6 m and the whole column (top ring at 21.5 in) from about 1.2 m.
  - **AprilTags (bonus only): none.** The HIVE tags hang on the CELL bottoms, well above the lens, so at any pitch
    steeper than about 6 deg down no HIVE tag enters the view within the 2.6 m slant rule (level would give at most
    39 % of back-to-HIVE positions, and only if the tag faces tilt 30 deg). The rear tag path below stays in the design
    for a later re-pitch, dormant at 15 deg down.
  Steeper than 15 deg gains only 2 to 6 cm of near floor per step but drops robot tops and the FLOWER top out of view;
  shallower gives no tags and loses near floor. Landscape does not fit the mount zone. For comparison, the front C270 at
  25 deg down sees about 0.32 to 2.3 m ahead. No mount pose is in this file or the code until the generated config
  carries it.
- **Mount (RW-1, decided by the user 2026-12-18).** A printed cradle bolts to the lift module's side tie QB-LIFT-16
  (two new M4 holes) in the rear-left zone. The CAD work is queued after the current fix round, and the cradle is
  built only after the bench test passes.
- **Parts (decided by the user 2026-12-18).** The rear C270, the StarTech 5G4AC-USB-A-HUB powered hub, and the Adafruit
  4449 and 4474 power leads are Hold items on the team's parts list: bought only after the bench gate.
- **Why it is legal.** R708.A allows UVC webcams. Q65 says no rule limits their number, and R707.B allows a USB hub.
  R611.B allows a powered hub fed from a REV hub's 5V auxiliary port, and Q1 says webcams on a powered hub are fine
  however the hub is legally powered. No trigger or sync wiring between the cameras (Q51). No video stream in matches
  (R704.D). The IO drives no actuator (R701).
- **USB and power (RW-2, decided by the user 2026-12-18: layout A).** The Control Hub has two USB-A host ports, and
  both are in use, so a third device needs a hub. **Layout A (decided):** one powered 4-port hub on the Control Hub's
  USB 3.0 port carries the Limelight 3A and both webcams; the USB 2.0 port is left empty. This follows the FTC docs'
  advice for two webcams and keeps cameras off the USB 2.0 bus, which shares the Wi-Fi radio (this also settles P3).
  **Layout B (bench fallback only):** the front webcam stays on USB 2.0, and the hub carries the Limelight and the rear
  webcam. The hub's power input is fed from the Control Hub's +5V port through COTS USB leads (no crimping, soldering,
  or splicing). Worst-case load is 1.9 A of the port pair's 2 A in layout A and 1.4 A in layout B [est, MEASURE
  FL-RW-3], close to the 2 A pair limit and the leads' ratings. The rear camera adds about 1 W and the hub about 0.5 W,
  about 10 mAh per match at most.
- **Streams (RW-7).** The front stays at 320 x 240 MJPEG. The rear runs 640 x 480 MJPEG: MJPEG keeps the shared bus
  light, MJPEG below about 432 x 240 can block AprilTag detection, and 640 x 480 is the C270's calibrated mode in the
  SDK. The FTC docs also warn that higher MJPEG resolutions may stop the RC app, so two streams at these settings are
  a bench question (FL-RW-2, FL-RW-7). Resolution is fixed for the match, because restarting a stream takes about 1 s.
- **Code.** `io/RearWebcamIO` follows the existing IO pattern:
  - **Inputs:** `RearWebcamInputs` holds a nested `WebcamInputs` for balls (same layout as the front, so `PixelRules`
    and the trackers are shared), count-prefixed tag arrays (ids, center pixels, corners, decision margins, capture
    time), the active mode, and `fps`.
  - **Outputs:** `RearWebcamOutputs` holds only the mode, frame-rate caps, decimation, and the FLOWER box (R701 test).
  - **Hardware:** `RearWebcamIOHardware` builds its own VisionPortal with live view off, holding a rear
    `BallColorProcessor` (portrait camera model, floor band only) and `RearTagProcessor`. `RearTagProcessor` is a thin
    wrapper over the SDK `AprilTagProcessor`: 36h11, 82.55 mm, decimation 2 (3 when every forecast tag is within
    1.5 m), capped at 15 fps.
  - **Others:** a replay IO, a sim IO (`GeometricWebcam` and the tag corner model with the rear camera spec, honoring
    the mode), and a null IO in `FakeParts`. `Inputs` grows from 19 to 20 groups, with a log format version bump.
  - **Build order:** the rear portal is built first, inside a guard. If it does not stream, or the front's frame rate
    falls under 20 fps while it streams, the rear portal is closed with a fault and the front is untouched.
- **Automatic switching (RW-4, approved).** `perception/RearCamScheduler` (pure, tail of loop step 7) picks BALLS or
  TAGS every loop from:
  - pose sigma and fix age, discounted while the turret Limelight covers;
  - the forecast of rear-visible tags along the active leg;
  - the running task's ball value.
  It keeps dwell times and hysteresis, starvation timers both ways, forced tag bursts (PARK, bump, long shot, turret
  re-home), and a forced BALLS window as the robot leaves a FLOWER. In AUTO the planner marks the legs where rear tags
  are useful. **At the RW-3 pitch the forecast shows no rear-visible tag, so the scheduler stays in BALLS:** forced
  tag bursts and `rearTagsUseful` legs run only when the forecast shows a visible tag.
  - **How a switch is made:** the IO enables and disables the two processors with `setProcessorEnabled` at the write
    step (a lock-free flag write in the SDK source, timed in FL-RW-6), with no stream restart and no worker thread. A switch counts as done when the newly enabled processor
    publishes its first record: about two frames are planned, with at most 4 switches per second. Three timeouts lock
    BALLS for the match.
  - **BOTH mode (RW-5):** both processors run on the same frames (balls 10 fps, tags 7.5 fps). It stays off until the
    bench shows the CPU headroom.
- **Pose fusion (dormant at the RW-3 pitch; kept for a re-pitch).** Each rear tag frame goes through `TagUpdate` as
  camera `REAR`. This builds LOCALIZATION.md 8.4's deferred second tag camera:
  - a fixed-mount `CameraChain` from the generated config;
  - angles from the tag center pixels through the C270 intrinsics;
  - `TagSolver` in XY mode by default (heading held at the Pinpoint yaw at capture), FULL only for first lock, a
    re-seed, and the turret zero checks;
  - the 8.6 gates with a rear `TOO_FAR` of 2.6 m slant or 15 px;
  - a rear sigma scale of 1.3 until the bench measures it, and d2 logged, not gating (the same flag as the turret
    Limelight);
  - at most one `addVision` per camera per loop, oldest capture first.
  When both cameras give FULL frames within 0.2 s, the heading difference measures the turret zero error.
- **World model and planner (4.1, 4.2, 4.4, 6.3).**
  - **Balls and robots:** rear BALLS frames refresh ball tracks and robot tracks behind the robot without a SCAN turn,
    from about 0.6 m out. While TAGS runs, rear tracks are unobserved (they decay, never cleared), rear robot keep-outs
    grow, and `rearBallAgeS` raises the rear SCAN value.
  - **Distance sensors:** the rear and side wall beams give "occupied, unknown kind" when a beam reads short. A rear
    ROBOT SIGN or robot-sized free-space cluster on that bearing makes it a robot keep-out, and ball blobs make it a
    ball row.
  - **FLOWERs:** the FLOWER belief gets a second look as the robot backs away from a FLOWER: the column counts confirm
    RELEASED or still FULL and stamp FRESH. The column base is in view from about 0.6 m, so the look starts almost as
    soon as the robot backs off.
  - **Recovery:** a "turn the back to the HIVE" look for a LOST pose needs rear tags, so it is dormant at the RW-3
    pitch.
- **CPU and loop time [est, MEASURE FL-RW-4].**
  - **Vision on the hub's four cores:** about 0.5 core today (front only, collecting). At 15 deg down the rear floor
    band (5 deg above the horizon to the bottom edge) is about 619 of 640 rows, or 297 k pixels: 2.2 times the band at
    the earlier upward pitch, and 3.9 times the front's 77 k. The rear ball pass then costs about 31 to 58 ms per frame
    at 10 fps. With the rear on BALLS, about 1.0 to 1.3 cores; on TAGS, about 1.4 cores; BOTH about 1.1 to 1.6. The
    rear camera's decoding at 30 fps costs about 12 to 21 % of a core even with its processors off. If FL-RW-4 fails on
    BALLS, the rear ball cap drops to 7.5 fps, or the near rows (balls 40 px or more) are processed 2 x 2 binned
    [TUNE].
  - **Loop thread:** about 0.3 ms p95 and 0 bytes added (mailbox copy 0.03, world 0.08, rear tag solve 0.15 on tag
    frames, scheduler 0.03).
  - **Loop period:** an expected rise of 0.5 to 2 ms p95 from shared memory and GC. The ARCHITECTURE.md 5.7 gates must
    still hold, with a p95 rise of 2 ms or less over front-only.
- **Flag and fail-safe.** `QbTuning.RearCam.ENABLED` (false by default) AND the CAD-fed `QbConfig.RearCam.MOUNTED` AND
  a configured `Webcam 2`. If any is false the IO is a null object: no portal, no thread, the inputs log as absent, and
  the robot behaves exactly as without it. If the camera goes stale (more than 250 ms [TUNE]) or disconnects in a
  match, its evidence drops out, which is the same as the flag off, plus a fault and an alert. `MATCH_LOCK` freezes the
  flag at START; the switching stays live.
- **Bench gate (shop, before buying; Queen Bee's own Control Hub, the team's Limelight 3A and webcams, any powered
  hub).** FL-RW-5 (AprilTags) is a bonus card, not a gate: its lines are targets for a later re-pitch. FL-RW-8 (floor,
  balls, robots) is the vision gate:

| Card | Test | Pass |
|---|---|---|
| FL-RW-1 | Enumeration of two webcams and the Limelight through the hub, 10 cold power cycles | All three found every time; each C270 has its own serial and keeps its name |
| FL-RW-2 | Both streams at the planned settings with the Limelight running, 2 min, layout A (B only if A fails) | Both streaming within 3 s, 28 fps or more each, no stream stop, Limelight rate within 10 % of alone |
| FL-RW-3 | Power on the +5V feed, everything streaming, gate servo stalled | Pair current 1.6 A or less sustained, 4.5 V or more at every device |
| FL-RW-4 | Loop time and CPU: front only, plus rear BALLS (full 15 deg floor band), TAGS, BOTH | Loop p50 20 ms or less, p95 28 ms or less, p95 rise 2 ms or less; front fps at least 90 % of front-only; rear ball pass 60 ms per frame or less. Bonus target, not a gate: rear tags 10 fps or more |
| FL-RW-5 (bonus) | AprilTag at 1 to 3 m slant, frontal and 45 deg off, decimation 2 and 3, static and driving | Bonus targets, not a gate: decimation 2, 95 % of frames to 2.5 m frontal and 2.0 m at 45 deg; XY sigma 30 mm or less at 2 m; 80 % of frames at 0.5 m/s |
| FL-RW-6 | 100 BALLS and TAGS toggles at 2 Hz | `setProcessorEnabled` p99 1 ms or less on the loop thread; first record after a switch p95 100 ms or less |
| FL-RW-7 | 10 min soak, everything on, Driver Station on Wi-Fi | No USB drop, stream stop, RC restart, or DS link drop; loop p95 at minute 10 within 1 ms of minute 1 |
| FL-RW-8 | Floor, balls, robots: rear C270 clamped at its lens height, portrait, 15 deg down. POLLEN, red NECTAR, and blue NECTAR on the floor at 0.6, 1, 1.5, 2, 3, and 4 m behind, at the center and at the side edge; a robot (or an 18 in box with red and blue 6.5 x 2.5 in signs low and high) at 0.6, 1, 2, and 3 m | Floor edge 0.65 m or nearer behind the lens. Balls: right color in 95 % of frames from 0.6 to 3 m, range error 0.15 m or less to 2 m and 0.3 m or less at 3 m; seen as hints in 50 % of frames at 4 m. Signs: right color in 90 % of frames from 0.6 to 3 m, never counted as NECTAR. Free space on the robot within 0.15 m to 2 m |

  Then the sim gate: the TeleOp benchmarks (12.2) and the record route (12.1) with the flag off and on over the same
  seeds. It is built only if points rise or contacts fall by the margin the user sets.

| # | Question | Status |
|---|---|---|
| RW-1 | Reserve the rear mount now (a queued CAD item); build only after the bench and sim gates pass | **Decided by the user 2026-12-18: yes.** The cradle bolts to the lift module's side tie QB-LIFT-16 (two new M4 holes), rear-left zone; CAD after the current fix round |
| RW-2 | USB layout: all USB devices on one powered hub on the Control Hub's USB 3.0 port (A), or the front webcam stays on USB 2.0 (B) | **Decided by the user 2026-12-18: A** (Limelight 3A and both C270s on the hub, USB 2.0 empty; also settles P3). B is only the bench fallback |
| RW-3 | Rear webcam mount pitch | **Decided by the user 2026-12-18: portrait, 15 deg down** (floor, balls, and robots first; AprilTags a bonus, none at this pitch). Replaces the 8 deg up proposal |
| RW-4 | The rear camera switches automatically between ball finding and AprilTag fixes (processor enable and disable under `RearCamScheduler`) | **Approved 2026-12-18** (carried over from the rear Limelight plan; still gated on the bench; stays in BALLS at the RW-3 pitch) |
| RW-5 | BOTH mode (balls and tags on the same frames) | Proposed: off until FL-RW-4 shows headroom |
| RW-6 | Rear camera model: a second Logitech C270 (a global-shutter UVC camera only if moving tag tests fail) | Proposed |
| RW-7 | Rear stream: 640 x 480 MJPEG, decimation 2 (3 within 1.5 m), tags 15 fps, balls 10 fps | Proposed |
| Parts | Rear C270, StarTech hub, Adafruit 4449 and 4474 | **Decided by the user 2026-12-18:** Hold items, bought only after the bench gate |
