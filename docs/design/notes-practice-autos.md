# Notes: world-class practice for autos and robot software

Queen Bee robot code, FTC 38063, BIOBUZZ 2026-27. Research notes, draft of 2026-12-11. No code yet.

What this file is: what the best FRC and FTC teams do for autonomous planning, on-the-fly paths, pose fusion,
simulation and log replay, loop time on the REV Control Hub, match state machines, and fault handling, and what
Queen Bee should copy. Every section ends with **Recommendations for Queen Bee**. Sources are listed at the end
(S1, S2, ...). Marks: **[VERIFY]** = not measured or not confirmed from a primary source; **[est]** = estimate;
**[VERIFY against INTEGRATION.md]** = a Kinetic assumption the reconciliation step must check (the Kinetic answer
file was not marked STATUS: FINAL when this was written, so it was not opened).

Short version (the ten things that matter most):

1. **Plan with a short look-ahead, not a fixed script.** Score candidate task sequences 2 to 3 tasks deep by
   expected points per second, run only the first task, then plan again (Section 1.4). Keep the best StarterBot autos
   as Mode 2 and let the simulator decide which mode is better (mean AND worst 10 percent).
2. **Build paths when you need them, from a small graph.** The field is small and has few obstacles, so a
   visibility graph around grown keep-outs (the StarterBot already has one) beats a grid A* or AD*. Pedro follows.
   Pre-build the common legs at INIT and only build the joins live (254 does this) (Section 2).
3. **Odometry is the backbone; everything else corrects it.** Keep a 3-number correction (odometry frame to field
   frame) and update it with gated, latency-matched Limelight MegaTag2 positions, 1-axis wall-sensor ranges, and
   wall contacts. Heading comes from the gyros, never from the camera alone (Section 3).
4. **Every subsystem reads hardware only through an IO layer**, so the same code runs on the robot, in the desktop
   match simulator, and in log replay (Section 4).
5. **Count hardware transactions, not lines of code.** Each Lynx transaction costs about 4 ms on the serial link
   (S12). One bulk read per hub per loop, analog wall sensors ride in the bulk read for free, I2C reads are paced,
   writes are skipped when nothing changed (Section 5).
6. **No allocation in the loop, no hardware calls from worker threads**, and a loop-time histogram in every log.
7. **One match state machine** that owns time: INIT checks, AUTO with a hard park deadline, the 8 s transition with
   no motion, TeleOp, and the last-60-s rules (G410 FLOWER lock) as first-class gates (Section 6).
8. **Every wait is bounded** (a condition, a path end, or a timeout), and every fault has a planned way to degrade
   (Section 7).
9. **Refuse shots the robot cannot make** (no recent vision fix, turret clamped at a stop, out of the model's valid
   range, moving too fast) and log the reason (user's FRC template, S22).
10. **Measure before trusting**: loop time, Limelight latency, wall-sensor timing, and Pinpoint health are all
    [VERIFY] until measured on Queen Bee.

---

## 1. Autonomous planning: adaptive and utility-based autos

### 1.1 What the best teams do

**FRC 6328 Mechanical Advantage (2024, "thinking on your feet").** Their championship autos drove along the
centerline until the intake actually felt a note, then returned to a shooting spot, so the robot "always" came back
with a note (S1). On the second trip, if a note was missing (stolen by the other alliance or missed), the robot kept
going to the next-closest note instead of stopping. All autos shared the same first trajectory, so the
decision logic only started after it. Key details:

- Note possession came from the intake motor's torque current while spinning, not from a later beam break,
  which saved about 0.5 s per pickup. They checked the change against real match logs (S1).
- Every 15 cm along the centerline path, the code pre-generated a return path to the nearest shooting spot. They had
  over 100 pre-generated trajectories and a build time over a minute (S1). Lesson: the "decision" is cheap if every
  branch already has a path.
- The driver picked one pre-match option (keep racing for centerline notes, or return to clean up near notes), and
  in cleanup mode the centerline phase ended at a fixed time so cleanup always fit (S1).
- They dropped visual path tools for these autos because the tools could not express the branching (S1).

**FRC 254 The Cheesy Poofs (2025).** The driver picks a custom scoring sequence on the dashboard selector before the
match; A* and AD* build reef paths in real time with collision avoidance and dynamic obstacles; pre-computed paths
(feeder to each branch) are cached at robot start and merged with the on-the-fly paths; red is a simple mirror of
blue (S2). TeleOp uses one central state machine with driver-chosen modes and automatic transitions (S2).

**FTC 11138 Penumbra (DECODE 2025-26, open source, Pedro + Ivy + Limelight 3A).** A close FTC cousin of Queen Bee:
turret, flywheel, hood, MegaTag2 fusion (S6). Their auto rules worth copying:

- Every wait is a race against a condition, a path end, or a timeout. Example gate exit: leave at 3 balls at once,
  300 ms after 2 balls, or a 950 ms fallback with 0 to 1 balls, under a 2 s cap (S6).
- Red autos are blue autos mirrored through named constants; final pose, turret angle, and alliance carry into
  TeleOp (S6).
- A simpler fallback auto is kept beside the main ones (S6).

**FRC 4322 (2024, off-season, example of the same idea).** Rush to the centerline; if no note is detected, pivot to
the next closest note instead of returning empty (S3).

**Game AI "utility" practice.** Utility systems score every possible action with weighted considerations and pick the
highest score; Dave Mark's Infinite Axis Utility System is the best-known stand-alone version (S4). Pure greedy
(best next action only) is fast but short-sighted; multi-step look-ahead fixes the worst cases (S5). In our field the
classic trap is greedy choosing a near ball over finishing a tip that pays 20 points.

**What I could not find.** No public FRC or FTC writeup of a full points-per-second auto planner turned up (Chief
Delphi threads say most "smart" autos are single-purpose and game-dependent, S7). 1678 and 971 auto-planning
writeups were not found in this pass [VERIFY if needed]. The DECODE world winning alliance was 30030, 21087, and
11228 (S8); no auto writeups from them were found.

### 1.2 What BIOBUZZ changes

- 30 s AUTO, 8 s transition with no powered motion (G403), then 2:00 TeleOp; 4 pre-loads; never more than 4 balls
  controlled (G407); each alliance has priority on its own half in AUTO (G402), and the repo already keeps the whole
  robot 0.5 in or more from the center line (rules notes, `research/01-biobuzz-rules.md`, `proposal/h/field/MANUAL-TU13.md`).
- Points are lumpy: a tip is 20 points but needs about 3 POLLEN on the first cell and about 8 POLLEN-equivalents on
  later cells (game analysis). So a ball's value depends on how close the up CELL is to tipping. A planner that
  values "1 ball = 1 ball" will make bad choices.
- The partner robot shares our half. Without a radio link, the only coordination is a pre-match agreement entered
  in INIT (which zones and FLOWERs the partner takes).

### 1.3 Options

| Option | How it decides | Good | Bad |
|---|---|---|---|
| A. Fixed script (StarterBot Mode 2 today) | Order fixed before the match | Predictable, easy to test | Wastes time when a ball is missing or blocked |
| B. Script with skip rules (6328, 4322) | Script plus "if missed, go to next" | Small change, big gain | Only handles the cases someone thought of |
| C. Greedy utility | Best points per second for the next task only | Adapts to anything | Short-sighted near tip thresholds and the deadline |
| D. Short look-ahead utility (receding horizon) | Score sequences 2 to 3 tasks deep, run the first, re-plan | Adapts and sees tips and deadlines coming | More to test; must be deterministic for replay |

### 1.4 Recommendations for Queen Bee

1. **Mode 1 = option D**, with option B behavior inside each task (a missed pickup moves on to the next-best ball
   without waiting for a full re-plan).
2. **Tasks are a small fixed menu** built from the game: SHOOT (from a chosen pose, includes the pre-loads), COLLECT
   (a pile, a spike, or a dumped-cell spill seen by vision), FLOWER_PULL (POLLEN out of the bottom only, empty-only
   picks for the shovel), LOAD (LOADING ZONE, when it applies), PARK and LEAVE. Each task knows its preconditions
   (ball count, G407, G402, G410 lock) and its expected duration from a timing model (the StarterBot has
   `TimingModel`, `TipModel`, and `ScoringPlanner` to start from).
3. **Score = expected points / expected time**, where expected points use the tip model: the value of a ball is the
   chance it completes or advances a tip times 20, plus GARDEN or FLOWER points, times the chance of success (pickup
   rate, shot hit rate, from test data [VERIFY]). Add a penalty for risk (near the center line, near the partner's
   declared zone, through a crowded lane).
4. **Look 2 to 3 tasks ahead, then run only the first.** With about 8 candidate tasks and depth 3, that is at most
   about 500 sequences [est], each scored with straight-line travel estimates; only the chosen first leg gets a real
   path. Re-plan at every task end and on events (missed pickup, path blocked, partner seen in the way, a tip seen
   by the camera, time check).
5. **The deadline is a hard rule, not a score term.** Every candidate sequence must leave time to reach a legal end
   (LEAVE secured, robot parked or safe, flywheel stoppable before 0:00 per G404). If nothing fits, run PARK now.
6. **Pre-match questions, not code edits** (6328 style choosers, 254's driver-picked sequence, the user's FRC
   `AutoComposer`): start spot, partner's zones and FLOWERs, "stay near" or "go far", and an off switch for any task
   type. Show the plan's preview on the dashboard while disabled (user's template draws the selected auto in
   Kinetic [VERIFY against INTEGRATION.md]).
7. **Deterministic:** the same inputs must give the same plan (stable tie-breaks by task id, no wall-clock reads,
   no random numbers), so a match can be replayed and the planner tested.
8. **Mode 2 stays**: the most complex StarterBot autos, ported. The desktop simulator runs both modes many times with
   random disturbances (placement off by up to 1 in and 2 deg [est], missed pickups, a partner that blocks, slow
   shots) and reports mean score AND the worst 10 percent. Use Mode 1 at an event only when it wins on both.
9. **Feel the ball, don't wait for it.** Like 6328's current sensing, detect pickup at the earliest sensor (intake
   current rise, or the S1 count) and start the next leg at once [VERIFY sensor timing on the bench].

---

## 2. On-the-fly paths

### 2.1 What the tools do

- **PathPlanner (FRC):** `pathfindToPose(pose, constraints, goalEndVel, rotationDelayDistance)` and
  `pathfindThenFollowPath(path, constraints)` run AD* on a grid (`navgrid.json`) in a background thread, with
  dynamic obstacles as boxes (S9). Known limits: AD* keeps refining, so the robot can start one way and reverse;
  there is no control of heading at the start and end, so the docs say to chain a pre-planned path for the final
  alignment; first run is slow, so call the warm-up at start; replay needs the logged `LocalADStarAK` version (S9).
- **254 (2025):** A* and AD* on the fly, merged with cached pre-computed legs (S2).
- **Autopilot (FRC library):** drive-to-pose with an optional entry angle (approach direction) and a "beeline"
  radius where it drives straight in to avoid overshoot; heading is a separate controller (S10). Good model for
  the last half meter into a FLOWER or the LOADING ZONE.
- **Pedro Pathing 3 (FTC):** follows Bezier paths with translational, heading, drive, and centripetal correction;
  paths can be built at run time because the follower can go to any pose; Pedro 3 adds the Foresight deceleration
  (36 percent top-speed gain on one robot's line test), a Pose Factory with mirroring, per-path and per-chain
  heading interpolation, AutoTune, and built-in logging of a `FollowerLog` on each `update()` (S11). Callbacks
  (temporal and parametric) and `holdPoint` exist per a docs mirror [VERIFY against the Pedro 3 Javadoc]. The
  StarterBot already uses `com.pedropathing:revhub:3.0.1` and Ivy 1.1.1 (team repo `build.dependencies.gradle`).
- **StarterBot `PathPlanner.java`:** a visibility graph with Dijkstra around rectangular keep-outs grown by the
  robot size plus a margin, in the Pedro frame, inches; it already steps out of a keep-out if the start is inside
  one (team repo).

### 2.2 Recommendations for Queen Bee

1. **Use a visibility graph, not a grid.** Queen Bee's keep-outs are a handful of convex shapes (HIVE frame with
   G409/G417 clearance, four FLOWERs, the center-line band in AUTO, the partner's declared zone). A visibility
   graph gives the exact shortest route with few nodes (about 20 to 40 [est]) in well under a millisecond [est], with
   no AD* reversals. Port and extend the StarterBot planner (convex polygons, not only rectangles).
2. **Turn the waypoints into a Pedro `PathChain`** (lines, with corners smoothed into short curves), heading
   interpolated toward the next task's needed heading (turret helps: the chassis heading matters less while
   shooting).
3. **Cache the common legs at INIT** (start to first shoot pose, shoot pose to each pile, each FLOWER approach), and
   build only the joins live (254 pattern). Also do a warm-up run of the planner and solver in INIT so the first
   real call is not slow (PathPlanner warm-up lesson, S9).
4. **Final approach is not a path.** For FLOWER nose-in docking and the LOADING ZONE, finish with a short
   drive-to-pose controller with an entry angle and a beeline radius (Autopilot idea, S10), then the wall-sensor
   and contact checks.
5. **Re-plan triggers:** the follower is stalled (commanded speed but little motion for about 0.3 s [est]), the
   pose correction jumps by more than about 3 in [est], or a new task is chosen. Never re-plan every loop.
6. **Shoot on the move** uses the planned path's velocity: the shot solver gets the robot's field velocity and
   turn rate; the speed and turn-rate limit chosen by the user applies while a shot is armed (see Section 3.4).

---

## 3. Pose estimation and fusion

### 3.1 What the best teams do

- **WPILib pose estimators (FRC standard):** odometry every loop; vision added with its capture timestamp; the
  filter corrects at that past time and re-applies the motion since; trust set by standard deviations; for
  AprilTags, make the vision heading trust very low, keep the gyro heading trust high, and grow the vision x and y
  standard deviation with distance to the tag (S13).
- **Limelight MegaTag2:** the robot code sends the robot yaw every frame (`SetRobotOrientation` in FRC,
  `updateRobotOrientation(yaw)` in the FTC SDK); MT2 then gives a stable XY from a single tag at any distance and
  removes the pose ambiguity of MegaTag1 (S14). Limelight's example rejects updates when the gyro turns faster than
  360 deg/s or no tag is seen, and uses about 0.7 m XY standard deviation with a huge yaw deviation (S14). FTC API:
  `Limelight3A.setPollRateHz`, `start`, `pipelineSwitch`, `getLatestResult`, `LLResult.isValid`, `getBotpose_MT2`,
  `getStaleness` (age in ms) (S15). Capture and processing latency getters are not on that page [VERIFY Javadoc].
- **254 (2025):** MegaTag1 with checks on tag count, tag area, and ambiguity near tags; odometry far from tags with
  periodic vision correction (S2).
- **FTC 11138 Penumbra (DECODE):** yaw sent every loop; corrections only below 8 in/s; reject a camera pose more
  than 30 in from odometry or more than 25 deg off in heading; need 3 frames in a row passing all gates (about
  200 ms at 15 Hz) before a correction; blend with alpha = 1 - e^(-dt/tau), tau = 1 s, using frame timestamps;
  each frame used once; driver hard reset needs a two-button chord (S6).
- **38063 StarterBot `FieldPoseEstimator` and `OdomHistory`:** already this design: a correction T (odometry to
  field) that the camera changes and that never rewrites the odometry; a pose history to match an image to where the
  robot was; outlier checks with "N agreeing outliers in a row are accepted"; field-centric drive heading kept
  separate so an auto-shoot never turns the driver's "up" (team repo).
- **goBILDA Pinpoint:** fuses two dead-wheel pods and its IMU on board at about 1500 Hz, versus 100 to 300 Hz for
  typical FTC odometry; a reported device loop rate under 900 or over 2000 Hz suggests a problem; velocity getters
  cost their own I2C read; Pinpoint V2 adds configurable bulk-read windows (S16).
- **Distance sensors in FTC:** teams use them to reset one axis of odometry against a known wall, not as the only
  localizer (S17). A touch on a known wall can reset one axis too (S17).
- **Kalman filter lessons:** use ONE filter for all measurements, not two chained filters (S18); vision is noisy and
  can jump, so gate it (S18). 971 is known for an EKF that rewinds and replays history for delayed camera data
  [VERIFY, from memory; no primary source found in this pass].

### 3.2 Sensor limits that matter for Queen Bee

- **Wall sensor range is short.** The left, right, and rear goBILDA lasers read 0 to 1000 mm in analog mode
  (`proposal/sensors.md`). The front REV 2m Distance Sensor uses the VL53L0X; REV says the FTC SDK supports only the
  default profile, about 120 cm, while 200 cm needs the long-range profile (S19). So each wall sensor can correct
  only when that side is within about 1 m of a wall. That is still the most useful place: FLOWERs, the LOADING
  ZONE, the GARDEN, and parking are all at walls.
- **Wall sensor timing:** the VL53L0X default timing budget is about 33 ms [VERIFY datasheet], so the front sensor
  gives new data at most about 30 times a second, and each read is an I2C transaction. The analog lasers come in the
  hub's bulk read at no extra cost (S20) but their own update rate is [VERIFY].
- **Limelight on the turret** (decision 12) means the camera's robot-space pose changes with the turret angle: the
  camera-to-robot transform must use the turret angle at the frame's capture time (from the pose and turret
  history), not the current one. Fire only with a recent fix (user rule).
- **Pipeline switches** take a frame or two; skip results whose pipeline index is not the one asked for (S21).

### 3.3 Recommendations for Queen Bee

1. **Keep the StarterBot structure** (odometry is never rewritten; a 3-number correction T maps odometry to field),
   but run T as a small Kalman filter with 3 states (x, y, heading offset) so every sensor fits one rule:
   - Process noise grows with distance driven and angle turned (slip), not with time [est values, TUNE].
   - **Limelight MT2 XY:** a 2-axis update. Match the frame to odometry at capture time from `OdomHistory` (the
     correction T does not change fast, so no full replay is needed: innovation = vision pose minus T applied to the
     odometry pose at capture time). Standard deviation grows with distance squared and drops with tag count
     [TUNE]. Gates: |turn rate| under a limit (Penumbra-style tight FTC limits, e.g. 90 deg/s [est]) and speed
     under about 8 to 20 in/s [est] while the filter is still settling, a recent frame (staleness under about 100 ms
     [est]), distance from the estimate under a gate unless 3 frames in a row agree (Penumbra and StarterBot).
   - **Heading:** from Pinpoint (with the hub IMU as a cross-check, as in the StarterBot). The camera may nudge the
     heading offset only with a wide tag baseline, and slowly.
   - **Wall ranges:** a 1-axis update along the wall's normal. Predicted range = ray from the sensor pose to the
     known wall. Use only when the predicted range is inside the sensor's good range, the ray hits the wall within
     about 15 deg of square [est; the 25 deg cone also widens the spot], the spot is clear of FLOWERs, corners, and
     the LOADING ZONE gap, the median of 3 to 5 readings is used, and the innovation is inside about +/-30 mm
     (user decision). A reading much SHORTER than predicted is a robot or ball in the way: ignore it, do not
     correct.
   - **Contact re-anchors** (drive stall against a wall, the FLOWER knuckle stop): a strong 1-axis update.
2. **Log every measurement with its accept or reject reason.** "Why did the pose jump" must be answerable from the
   log and visible in Kinetic as an overlay [VERIFY against INTEGRATION.md].
3. **Start pose:** seed from the chosen start spot, but replace it at once if the Limelight has a recent, agreeing
   fix in INIT (user's FRC template does this: "seed only if vision has no recent fix").
4. **Hand-off:** carry the final pose, turret angle, and alliance to TeleOp (Penumbra; StarterBot `PoseStore`).
5. **Pinpoint health check** each loop: status ready, device loop rate inside 900 to 2000 Hz (S16); call the
   position update once per loop; do not call velocity getters that cost extra reads (S16), unless the V2 bulk
   window includes them [VERIFY].

### 3.4 Shooting on the move (short notes; the shot model has its own design note)

- Standard method: lead the target by the ball's inherited field velocity times flight time, iterating because
  flight time depends on the aim; MARSLib uses 3 passes and claims under 1 cm error at 5 m/s [VERIFY, third-party
  claim] (S23). Team 190 describes the same "project the target back along the shooter's velocity" idea (S24, page
  not reachable when checked).
- The user's FRC `AimingCalculator` adds the turret's tangential velocity from chassis rotation and projects the
  release velocity over the solve-to-release latency, and refuses shots when the turret was clamped or the range is
  outside the model (S22). Keep both refusals.
- Penumbra pre-aims the turret at the planned shoot pose while driving, then switches to live aim within 3 in, and
  fires only with turret error under 2 deg and position within 5 in (S6). Good default gates for Queen Bee [TUNE].

---

## 4. IO layers, simulation, and log replay

### 4.1 What the best teams do

- **AdvantageKit (6328):** each subsystem talks to hardware only through an IO interface with an inputs object;
  `io.updateInputs(inputs)` fills it from hardware on the robot or from the log in replay; the logic acts only on
  the inputs; anything not logged as an input (time read directly, background threads inside the IO) breaks
  deterministic replay (S25). PathPlanner's pathfinder needs a special logged version for the same reason (S9).
- **User's FRC template** (house style): REAL, SIM, and REPLAY modes; replay uses an empty `XxxIO(){}`; a state
  machine Superstructure, not commands; one Constants file (S22).
- **254 (2025):** simulated the whole robot (masses, gear ratios, moments of inertia, vision with AprilTags) in
  Maple-Sim with AdvantageScope to test autos without the robot (S2).
- **Pedro 3:** built-in follower logging each `update()` (S11), useful as a cross-check.

### 4.2 Recommendations for Queen Bee

1. **One IO interface per subsystem** (drive, odometry, vision, turret, shooter, hood, lift, indexer, intake,
   FLOWER tool, wall sensors, lights) with three implementations: hardware, desktop sim, and replay (empty). The
   logic is plain Java with no FTC SDK imports, as the StarterBot `logic/` already does, so JUnit runs it.
2. **Time is an input.** The loop timestamp is read once per loop inside the IO layer and passed down. No
   `System.nanoTime()` or `ElapsedTime` inside logic.
3. **Background data becomes inputs.** The Limelight SDK poller and any worker thread publish their latest result;
   the loop copies it into the inputs once at loop start, and that copy is what gets logged.
4. **Log inputs every loop and outputs (commands, chosen task, plan, gates) every loop** to a compact binary file on
   the Control Hub; Kinetic plays it back [VERIFY against INTEGRATION.md: Kinetic log format and replay support].
   Keep the log small: fixed-size records, no strings in the loop.
5. **The desktop match simulator runs the real logic** with sim IOs (drive dynamics, ball physics, a simple partner
   and opponent model, noisy sensors), faster than real time, many matches per minute, for the Mode 1 vs Mode 2
   comparison and regression tests. Kinetic shows the sim live [VERIFY against INTEGRATION.md: Kinetic sim API].
6. **Replay test in CI:** a recorded log re-run through the logic must give the same outputs bit-for-bit (the
   user's FRC repos run CI on every pull request).

---

## 5. Loop-time discipline on the REV Control Hub

### 5.1 Facts

- **Each hardware transaction costs real time.** A FIRST community answer says each transaction over the hub's
  serial link has about 4 ms latency; the poster measured `setTargetPosition`, `setMode`, and `setVelocity` at 4 to 8
  ms (sometimes about 14 ms), and `setPower` usually under 1 ms but sometimes 4 to 8 ms (S12). Most loop time is
  hardware talk, not math (S26).
- **Bulk reads:** one command reads every non-I2C value on a hub; ten sensors cost the same as one (S20). Modes:
  OFF (default), AUTO (a repeat read in one loop triggers a new bulk read), MANUAL (cleared by `clearBulkCache()`
  once per loop; stale data if you forget) (S20). The StarterBot uses AUTO today (team repo); Penumbra uses MANUAL
  with one bulk read per loop (S6).
- **I2C is never in the bulk read** (S20): Pinpoint, the REV 2m, and the hub IMU each cost their own transactions.
- **Writes:** skip a write when the value has not changed, or changed by less than a small threshold (S26). The
  forum also says unchanged values are not sent [VERIFY in the current SDK].
- **Threads:** the SDK runs `loop()` and `runOpMode()` separately from its own hardware thread (S27). Extra threads
  that touch hardware do not make the serial link faster [est] and break replay (Section 4).
- **Garbage:** Java garbage collection pauses the program while it runs (WPILib note, S28); FTC guides say reuse
  objects in the loop (S29).
- **Penumbra** runs with no extra threads and no locks, six subsystems each with one `periodic()` (S6).

### 5.2 Queen Bee transaction budget (first estimate, all [est], measure on the robot)

| Item per loop | Transactions | Note |
|---|---|---|
| Control Hub bulk read (encoders, analog wall lasers, digital inputs, motor current if in bulk data [VERIFY]) | 1 | MANUAL mode, cleared once at loop start |
| Expansion Hub bulk read, if used | 1 | only if a second hub exists |
| Pinpoint position read | 1 | velocity from the same read or from differencing |
| REV 2m front distance | 1 every 3rd loop | about 30 Hz new data at most |
| Hub IMU (cross-check only) | 1 every 5th to 10th loop | Pinpoint is the main heading |
| Motor writes (up to 7 of 8) | 0 to 7 | only when changed by more than the threshold |
| Servo writes (up to 8) | 0 to 8 | only when changed |
| Limelight | 0 | USB, SDK poller thread; read the latest result |
| Lights | 0 to 1 | only on a pattern change |

At about 2 to 4 ms per transaction [est, S12], a quiet loop is about 4 transactions (8 to 16 ms) and a busy loop
about 12 (24 to 48 ms). That is why write caching matters more than any math.

### 5.3 Recommendations for Queen Bee

1. **Targets:** loop p50 under 15 ms, p99 under 25 ms, no loop over 40 ms in a match [est, TUNE after the first
   measurement]. Show p50, p95, p99, and max in Kinetic and log the histogram [VERIFY against INTEGRATION.md].
2. **MANUAL bulk caching**, cleared at exactly one place (top of the loop, inside the IO layer).
3. **Write caching in the IO layer:** motor power threshold about 0.005 [est], servo position threshold about
   0.001 [est], always send an exact 0 and any mode change. Never set modes or PID settings in the loop.
4. **Pace I2C** with a fixed schedule (front distance every 3rd loop, IMU every 5th) so loop time stays flat.
5. **Heavy math is bounded:** the planner runs only at task boundaries and events; the shot solver has a fixed
   iteration count; nothing scans a grid each loop. JUnit tests assert compute budgets on the desktop (for example,
   planner under 2 ms, shot solve under 0.5 ms [est]) and a factor for the slower Control Hub CPU, about 5 to 10
   times slower than a laptop [est, VERIFY by running the same benchmark on the hub once].
6. **No allocation in the loop:** pre-allocated arrays and mutable pose objects, no streams, no boxing, no
   `String.format` per loop; driver telemetry built at about 5 Hz, not every loop.
7. **One thread touches hardware.** Workers (if ever needed) only compute and hand results back as inputs.

---

## 6. Match state machine

### 6.1 What the best teams do

- 254 and the user's FRC template: one central state machine; each loop applies safe defaults for every actuator,
  then the current state overrides only what it names, so no state leaves a motor running by accident (S2, S22).
- FTC SDK: an `@Autonomous(preselectTeleOp = "...")` auto queues the TeleOp, which loads when the auto ends by
  itself or by the 30 s timer, and pressing stop cancels the preselection (S30).
- Penumbra: final pose, turret angle, and alliance carry into TeleOp (S6).

### 6.2 Recommendations for Queen Bee

| Phase | What the code does | Gates |
|---|---|---|
| INIT | Load the one config, Robot Check (quick), confirm the turret was zeroed by hand at the stop (no homing move), alliance and start spot, pre-match questions, Limelight start, path cache and warm-up, show the plan preview | Nothing moves (G304 motionless after INIT); refuse to arm if a required device is missing |
| AUTO 0 to 30 s | Planner (Mode 1) or script (Mode 2); hard deadline for the legal end; flywheel off before the end | G402 center-line band, G407 count, G410 lock (always on in AUTO) |
| Transition 8 s | TeleOp INIT only; no powered motion; restore pose and turret angle from AUTO | G403: no servo twitch in INIT |
| TeleOp 2:00 | Superstructure modes: full auto-score (preferred) or auto-aim with driver fire (fallback); controls as on the StarterBot | Shot refusal gates; speed and turn-rate limit while a shot is armed |
| Last 60 s | FLOWER NECTAR allowed (G410 lock opens at 1:00), human players load all remaining NECTAR | Lock is a time gate in code, not a driver habit |
| 0:00 | Everything stops | G404: flywheel stopped |

Also: the match clock comes from the OpMode start time (an input), and the TeleOp clock can be cross-checked by the
driver; holds, not toggles, for driver actions (user's FRC 9143 rules).

---

## 7. Fault handling

### 7.1 What the best teams do

- **Bounded everything:** every auto wait races a condition, a path end, or a timeout (Penumbra, S6). The StarterBot
  route runner already gives up on a turn or move after a time based on distance and speed, and skips a failed step
  (team repo).
- **Current signatures for jams:** Penumbra classifies intake and indexer jams by current and time (for example,
  intake at or above 4 A for 160 ms when idle, release below 3 A; spindexer above 3 A for 200 ms while turning), and
  recovery bypasses the scheduler so it works during an auto (S6).
- **Persistent alerts:** WPILib's `Alert` has error, warning, and info levels; code sets each alert every loop and the
  dashboard sorts by level and recency (S31).
- **Refuse instead of guessing:** the user's FRC template will not shoot if the turret aim was clamped or the range
  is outside the table, and logs which condition failed (S22).

### 7.2 Recommendations for Queen Bee

| Fault | How it is detected | What the robot does |
|---|---|---|
| Pinpoint not ready or loop rate outside 900 to 2000 Hz (S16) | Status and rate each loop | AUTO: switch to Mode 2 timing-safe park; TeleOp: field-centric off, warn driver |
| Limelight stale (no valid frame for about 0.5 s [est]) | `getStaleness`, `isValid` | No auto-fire (user rule); keep odometry; TeleOp drops to auto-aim with driver fire |
| Pose jump or long rejection streak | Filter innovation log | Warn; after N agreeing frames accept (Section 3) |
| Wall sensor out of range, NaN, or always short | Range and median checks | Ignore that sensor for the match, warn |
| Turret encoder disagrees with motion (servo powered, no ticks) | Commanded vs measured | Stop the turret, hold at last good angle, aim with the chassis, warn |
| Flywheel not at speed within about 1.5 s [est] | Velocity vs target | Do not feed; retry once; then mark the shooter degraded |
| Intake or indexer jam | Current and time signature (S6) | Short reverse burst, then resume; count jams |
| Hub lost or I2C errors | Exceptions and stale bulk data | Safe stop of that subsystem; never crash the OpMode loop |
| Low battery or brownout | Hub voltage | Lower acceleration caps; warn |
| Loop overrun | Loop-time monitor | Warn; drop optional work (telemetry rate, I2C pacing) |

Rules: every fault is a persistent alert with a level, shown in Kinetic and on the Driver Station
[VERIFY against INTEGRATION.md: Kinetic alert support], logged with its time, and listed in the guided Robot Check
and the pre-match checklist. No exception may escape the main loop; each subsystem catches its own errors and goes
to a safe state.

---

## 8. Kinetic touch points (all [VERIFY against INTEGRATION.md])

Queen Bee should use only the public com.kinetic API. Likely uses, each to be checked: field view of pose, path,
plan preview, and rejected vision frames; loop-time histogram; alert list; log playback for replay; the desktop
simulator view; live tuning of TUNE values. Gaps to request generically (with round example numbers, no team names)
if they are missing: a "planned task sequence" overlay, a measurement accept/reject overlay, and a loop-time
histogram widget.

---

## 9. Sources

All accessed 2026-12-11. Paraphrased; no quote over 15 words.

- S1. FRC 6328 Mechanical Advantage 2024 Build Thread, page 16, Chief Delphi.
  https://www.chiefdelphi.com/t/frc-6328-mechanical-advantage-2024-build-thread/442736?page=16
- S2. Team 254, 2025 Tech Binder (Autonomous, Tele-op, Localization, Simulation pages).
  https://media.team254.com/2025/09/985607eb-2025-Tech-Binder-254.pdf (2024 binder:
  https://media.team254.com/2024/10/8f2607a0-2024-Tech-Binder.pdf)
- S3. FRC 4322 off-season vision auto (via search summary; primary page not opened) [VERIFY].
- S4. Dave Mark, Infinite Axis Utility System. https://gameai.com/iaus.php ; GDC talk listing
  https://gdcvault.com/play/1018040/Architecture-Tricks-Managing-Behaviors
- S5. Greedy vs multi-step task allocation (general robotics): https://arxiv.org/pdf/2107.00144 and
  https://arxiv.org/pdf/2601.23038
- S6. FTC 11138 Penumbra (DECODE 2025-26) README. https://github.com/FelixYBW/FTC11138
- S7. Chief Delphi, "How much AI can and is being used in FRC?"
  https://www.chiefdelphi.com/t/how-much-ai-can-and-is-being-used-in-frc/483243
- S8. FIRST blog, DECODE FIRST Championship teams.
  https://www.firstinspires.org/community-blog/congratulations-to-our-decode-first-championship-teams
- S9. PathPlanner docs, pathfinding. https://pathplanner.dev/pplib-pathfinding.html
- S10. Autopilot docs. https://therekrab.github.io/autopilot/about.html and
  https://therekrab.github.io/autopilot/usage.html
- S11. Pedro Pathing home and Pedro 3 page. https://pedropathing.com/ and https://pedropathing.com/docs/pathing/pedro3 ;
  docs mirror for PathBuilder, callbacks, and holdPoint: https://context7.com/pedro-pathing/pedropathing [VERIFY]
- S12. FIRST Tech Challenge Community, "Slow software performance when commanding motors."
  https://ftc-community.firstinspires.org/t/slow-software-performance-when-commanding-motors/536
- S13. WPILib, State-space pose estimators.
  https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html
- S14. Limelight docs, MegaTag2.
  https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2
- S15. Limelight docs, FTC programming. https://docs.limelightvision.io/docs/docs-limelight/apis/ftc-programming
- S16. goBILDA Pinpoint: product page https://servocity.com/pinpoint-odometry-computer-imu-sensor-fusion-for-2-wheel-odometry ;
  driver Javadoc https://trc492.github.io/FtcJavaDoc/ftclib/sensor/GoBildaPinpointDriver.html ; V2
  https://core-electronics.com.au/catalog/product/view/sku/GB-3110-0002-0001
- S17. Distance-sensor localization guide https://alphago.gitbook.io/agdistancelocalization/why-distance-sensors ;
  SparkFun OTOS thread https://community.sparkfun.com/t/sparkfun-otos-returning-incorrect-distance-values-despite-calibration-attempts/66597/8
- S18. Kalman filter notes: https://ftc-1.gitbook.io/ftc++/data/kalman-filter ;
  https://cmontigel.github.io/quail_docs/localization/vision
- S19. REV 2m Distance Sensor docs. https://docs.revrobotics.com/rev-crossover-products/sensors/2m-distance/specs and
  https://docs.revrobotics.com/rev-crossover-products/sensors/2m-distance/application-examples
- S20. Game Manual 0, Bulk Reads. https://gm0.org/en/latest/docs/software/tutorials/bulk-reads.html
- S21. Tennessee Robotics Center, Limelight 3A guide for BIOBUZZ (pipeline switching, frame skipping).
  https://irp.cdn-website.com/3a1d1852/files/uploaded/TRC_Limelight_Guide_BIOBUZZ.pdf
- S22. The user's FRC template (local, read-only): its `README.md`
  (Architecture, Shoot-on-the-move, Autonomous sections).
- S23. MARSLib, Shooting on the move. https://marslib.pages.dev/subsystems/sotm/
- S24. Team 190 code standards, SOTM (search summary; page returned 404 when opened).
  https://team-190.github.io/190-Robot-Code-Standards/SOTM
- S25. AdvantageKit docs: https://docs.advantagekit.org/getting-started/what-is-advantagekit/ ;
  https://docs.advantagekit.org/getting-started/common-issues/non-deterministic-data-sources
- S26. FTC cookbook, Improving Loop Times. https://arushyadlapati.github.io/cookbook/improving_loop_times/improving_loop_times.html
- S27. FTC docs, Troubleshooting common control system issues.
  https://ftc-docs.firstinspires.org/control_system_troubleshooting/troubleshooting_common_issues/troubleshooting-common-issues.html
- S28. WPILib, Java garbage collection. https://docs.wpilib.org/en/latest/docs/software/basic-programming/java-gc.html
- S29. FTC performance guide. https://mantik.netlify.app/ftc/performance-optimization
- S30. FTC docs, Automatically loading a driver-controlled OpMode.
  https://ftc-docs.firstinspires.org/en/latest/programming_resources/shared/auto_load_opmode/auto-load-opmode.html
- S31. WPILib, Persistent alerts. https://docs.wpilib.org/en/2025/docs/software/telemetry/persistent-alerts.html
- Team 38063 StarterBot code (read-only): `logic/position/FieldPoseEstimator.java`, `OdomHistory.java`,
  `logic/driving/PathPlanner.java`, `logic/shooting/ScoringPlanner.java`, `logic/run/RouteExecutor.java`,
  `config/AutoPlanning.java`, `build.dependencies.gradle`.
- Queen Bee data: `proposal/game-analysis.md`, `proposal/sensors.md`, `research/01-biobuzz-rules.md`,
  `proposal/h/field/MANUAL-TU13.md`.

## 10. Open items for the user or later steps

1. Measure on the Control Hub: time per transaction (bulk read, Pinpoint read, REV 2m read, motor and servo
   write), loop p50 and p99, and the desktop-to-hub CPU factor.
2. Measure Limelight 3A MegaTag2 latency and frame rate in the AprilTag pipeline, with the camera on the turret.
3. Confirm the REV 2m range under the SDK (default profile about 120 cm) and the goBILDA laser update rate.
4. Confirm the Pedro 3 API names (`holdPoint`, callbacks, PathBuilder) against the Javadoc.
5. Reconcile every Kinetic item above with INTEGRATION.md once it is final.
