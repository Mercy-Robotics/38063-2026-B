# Queen Bee code architecture: the loop-time-first proposal

Status: PROPOSAL for the user's review, 2026-12-11. Nothing here is built yet. This is one of several architecture
proposals; its angle is loop time first: a lean single loop with bulk reads, a fixed-rate main loop, one background
worker thread for shot and plan work with a lock-free handoff, almost no allocation, and the simplest structure that
meets every requirement in `queen-bee-code.md` and `queen-bee-project.md`.

Sources: the seven notes files in this folder (`notes-starterbot.md`, `notes-kinetic.md`, `notes-qb-data.md`,
`notes-rules.md`, `notes-practice-shooting.md`, `notes-user-frc.md`, `notes-practice-autos.md`), the existing skeleton
in `code/QueenBee` (195 JVM tests, `robot/QueenBee.java` 1,254 lines, MANUAL bulk caching already on), and the
Kinetic-FTC-Template's `Robot`, `RobotState`, and `Superstructure`.

Gates checked today:
- `Kinetic-Dashboard/.claude/handoff/queen-bee/INTEGRATION.md` and `ROADMAP.md` both exist now, but neither has
  STATUS: FINAL in its first 10 lines. I did not open them. Every Kinetic fact below comes from `notes-kinetic.md`
  (read from Kinetic source) and is marked [VERIFY against INTEGRATION.md]. Every INTEGRATE / WAIT / BUILD verdict is
  marked [VERIFY against ROADMAP.md].
- TU13 changes no rule from TU12 (`notes-rules.md`).

Marks used: [VERIFY] means not yet measured or confirmed; [est] means an estimate; [TUNE] means set on the robot.
"Transaction" means one command over the hub's serial link (a Lynx command), the main cost in an FTC loop.

---

## 1. The main choices in one page

1. **One loop, one thread on the hardware.** The OpMode thread is the only thread that ever touches a hub. It runs
   sense, think, act, in that order, once per tick.
2. **Fixed rate, 20 ms (50 Hz) to start [est, TUNE].** Every tick has the same length when it can, so controllers,
   the sim, and replay all see the same time step. A late tick never sleeps and never runs twice to catch up.
3. **Count transactions, not lines of code.** Two bulk reads (one per hub) plus one Pinpoint read cover almost every
   sensor. Other I2C devices run on a fixed pacing schedule. Every write goes through a write cache and a per-tick
   write budget with priorities.
4. **One IO seam for the whole robot,** split into sections per mechanism. `RobotIO.read(Inputs)` and
   `RobotIO.write(Outputs)` are the only two hardware calls in a tick. Three versions: hardware, sim, and replay.
5. **One background worker thread** for heavy, allocation-prone work: the AUTO Mode 1 planner, Kinetic path planning
   and the Pedro path conversion, the TeleOp scoring-spot search, shot-surface rebuilds, and the full RK4 shot check.
   Handoff is a triple buffer (no locks, no allocation). Every worker result is logged as an input in the tick that
   uses it, so replay stays exact.
6. **One small I/O thread** that only drains the log ring buffer to the SD card. It never touches hardware.
7. **The per-tick shot solve stays on the main thread** and is cheap: a lookup in a precomputed shot surface plus the
   field-frame vector subtraction for shooting on the move (about 15 to 20 lookups, under 1 ms p95 on the hub [est]).
8. **Pedro runs as pure math inside the tick.** Queen Bee gives Pedro a localizer that returns the fused pose from
   `Inputs` and a drivetrain that writes into `Outputs`, so Pedro never does its own hardware I/O [VERIFY Pedro 3
   API].
9. **No allocation in the tick,** checked by a JUnit test that measures bytes allocated per tick, as the
   Kinetic-FTC-Template already does.
10. **One Gradle module for the robot (TeamCode), plus a product flavor for the field-test app.** The desktop match
    sim runs from TeamCode's JVM test classpath with a Gradle `runSim` task. No new library modules, so Kinetic's
    `@KineticTunable` annotations and the library copy work everywhere.
11. **Kinetic is used as a library and a window, never as the loop's owner.** Queen Bee calls `Kinetic.loop()` once,
    last, every tick (the template rule), publishes at fixed lower rates, and keeps every Kinetic item tagged
    INTEGRATE, WAIT, or BUILD.
12. **Budgets are tests.** JUnit checks CPU time per section (laptop time times a hub factor), transactions per tick in
    every superstructure state, and zero allocation. The field-test app measures the real per-transaction cost on the
    StarterBot's Control Hub now, before Queen Bee exists.

---

## 2. Speed rules every file follows

| # | Rule | Why |
|---|---|---|
| P1 | Only `io/hw` code touches the hardware map, and only from the OpModes' thread. | Hardware talk is the loop's biggest cost and the hub link is serial; a second thread cannot make it faster and breaks replay. |
| P2 | Bulk caching MANUAL, cleared exactly once per tick, at the top of `RobotIO.read`. | One bulk read per hub gets every encoder, velocity, analog, and digital value. |
| P3 | I2C devices are read on a fixed schedule (Section 6.3), never on demand. | Each I2C read costs its own transactions and is not in the bulk read. |
| P4 | Every write goes through `WriteCache` (skip if unchanged within a threshold; always send an exact 0) and `WriteScheduler` (priority order, per-tick cap). | Writes are the part of the loop that grows with features. |
| P5 | Never set modes, PIDF values, or directions in the tick, except through a paced, logged "slow write" (Section 6.4). | `setMode` and similar calls cost 4 to 8 ms, sometimes about 14 ms (`notes-practice-autos.md` 5.1). |
| P6 | No `new`, no boxing, no streams, no lambdas that capture, no `String.format` in the tick. Preallocated mutable objects only. | Garbage collection pauses the loop. |
| P7 | Time is read once per tick (`Inputs.nowNanos`), and every controller uses the measured `dt`. | Fixed rate is a target, not a promise. |
| P8 | Heavy math runs at events, not every tick, and on the worker if it can allocate or take more than about 1 ms on the hub. | Keeps the tick flat. |
| P9 | Driver Station text is built at 4 Hz with one reused `StringBuilder`; Kinetic topics publish at 50, 10, or 2 Hz by group. | Telemetry is the easiest place to waste time. |
| P10 | Every budget has a JUnit test, and the robot logs a loop-time histogram and the transactions per tick. | What is not measured drifts. |

---

## 3. Package layout and build modules

All robot code stays in the FTC project's one `TeamCode` module, under
`org.firstinspires.ftc.teamcode.queenbee`. Pure packages (no FTC SDK, Android, Pedro, or Kinetic imports) are marked
"pure" and checked by an `ImportRulesTest` that scans the sources.

```
queenbee/
  config/          pure   QbConfig.java (GENERATED from the CAD data), Ports.java (GENERATED),
                          QbTuning.java (hand-written, @KineticTunable fields), Bindings.java (the one controls file)
  core/            pure   TickLoop (fixed-rate scheduler), LoopStats (histogram, p50/p95/p99/max),
                          TxCounter, TripleBuffer, Worker, WorkerJob, LogRing, Alerts, Clock
  io/              pure   RobotIO (interface), Inputs and Outputs (sectioned per mechanism), DeviceSet (presence flags)
  io/hw/                  HardwareRobotIO, WriteCache, WriteScheduler, ReadSchedule, PedroLocalizerShim,
                          PedroDrivetrainShim, LimelightReader, LogWriterThread
  io/replay/       pure   ReplayRobotIO (reads a Queen Bee binary log)
  model/           pure   geometry (Pose2, Vec2, frames, units), field (measured field numbers, keep-outs),
                          game (rules gates, HIVE / FLOWER / GARDEN state, tip model, scoring), kinematics (mecanum with
                          the real wheel positions)
  localization/    pure   Fusion (3-state filter), PoseHistory, TurretCameraGeometry, WallRanging, ContactAnchors
  shot/            pure   BallModel, LaunchModel, FlightModel (RK4), ShotSurface, ShotSurfaceBuilder,
                          MovingShotSolver, ShotVerifier, FireGate, TrimTable
  mech/            pure   DriveControl (TeleOp drive, assists, acceleration caps), TurretControl, ShooterControl
                          (flywheel and hood), IndexerControl, IntakeControl, LiftControl, ShovelControl, VisorControl,
                          LightsControl
  superstructure/  pure   Superstructure, Goal, Phase enums, Interlocks, Clearance (GENERATED table)
  auto/            pure   planner/ (Mode 1), routes/ (Mode 2), exec/ (TaskExecutor), match/ (MatchClock, phase gates)
  auto/path/              KineticPathPlanner (calls com.kinetic), PedroPathAdapter (WAIT G3, marked for removal)
  teleop/          pure   TeleOpModes (AUTO_SCORE, AIM_ASSIST, MANUAL), DriverIntent
  check/           pure   RobotCheck steps as data; check/kinetic/ thin adapter to Kinetic's self-check (WAIT 1.9.0)
  telemetry/       pure   Publisher (interface, primitive-only methods), Topics (names, groups, rates)
  telemetry/kinetic/      KineticPublisher (the only class that calls Kinetic.put / topic / route / mark)
  opmodes/                QueenBeeTeleOp, QueenBeeAuto, QueenBeeRobotCheck, tuning OpModes
TeamCode/src/test/java/.../queenbee/
  sim/                    SimRobotIO, plants, FieldWorld, partner and opponent agents, MatchRunner (CLI), MonteCarlo
  budget/                 CpuBudgetTest, TxBudgetTest, ZeroAllocTest, ReplayParityTest, CompetitionParityTest
  ...                     unit tests mirror the main packages
TeamCode/src/fieldtest/java/.../fieldtest/   field-test flavor only (Section 18)
tools/qbdata/             extract.py (local only) and emit.py (CI-safe), per notes-qb-data.md
tools/logconv/            Queen Bee binary log to WPILOG (runs from the test classpath)
```

Why no separate pure-Java Gradle module: it would be the cleaner wall, but `QbTuning` needs Kinetic's annotation and
the Kinetic library copy lives in TeamCode. The template already runs its `Robot` in JVM tests with fake parts, so a
sim on the test classpath is proven. The `ImportRulesTest` gives the same wall with less build plumbing.

---

## 4. Threads

| Thread | Owner | Touches hardware? | Allocates? | Job |
|---|---|---|---|---|
| OpMode (main) | SDK, runs Queen Bee's `TickLoop` | Yes, the only one | No (tested) | Every tick: read, fuse, decide, solve, control, write, log record, publish, `Kinetic.loop()` |
| Worker | Queen Bee | Never | Yes, but bounded | Planner, path planning and conversion, scoring-spot search, shot-surface rebuild, RK4 shot check |
| Log writer | Queen Bee | Never (SD card only) | No (writes preallocated records) | Drains `LogRing` to a file in large blocks |
| Limelight poller | FTC SDK | USB only | Yes (SDK side) | Polls the Limelight; the main thread reads the latest result |
| Webcam (VisionPortal) | FTC SDK | USB only | Yes (SDK side) | Ball color guard; enabled only while intaking (Section 6.5) |
| Kinetic server | Kinetic | Never | Yes | Laptop link; stops in competition mode [VERIFY against INTEGRATION.md] |

The Control Hub has a four-core CPU; the worker and log writer run at background priority so the main thread wins
when they compete [VERIFY on the hub].

### 4.1 The lock-free handoff

`TripleBuffer<T>`: three preallocated slots and one `AtomicInteger` that holds the index of the "ready" slot plus a
"new" bit.

- The producer fills its private back slot, then swaps back and ready with one atomic `getAndSet` and sets the new bit.
- The consumer, once per tick, checks the bit with one atomic read; if set, it swaps ready and front. It then reads
  the front slot as long as it likes.
- Neither side ever waits or allocates. Old results are simply overwritten.

Two triple buffers connect the main thread and the worker:

```
main  --(WorkerRequest: snapshot of pose, velocity, held balls, game state, match time, job kind, sequence n)-->  worker
main  <--(WorkerResult: job kind, sequence n, plan / path arrays / spot / surface swap / verify flag, compute ms)--  worker
```

- The main thread wakes the worker with `LockSupport.unpark` after posting; the worker parks when it has nothing to do.
- Every result carries the sequence number and the input pose it was computed from. The main thread throws away a
  result whose sequence is older than the newest request of that kind, or whose pose is more than a set distance from
  the live pose [TUNE, about 4 in est].
- Job priority on the worker: (1) shot-surface rebuild, (2) plan, (3) path, (4) shot verify. Plan and path jobs are
  written to finish in one piece; the verify job is small and repeats.
- Only the main thread calls Kinetic, Pedro's follower, or hardware. The worker calls only pure Queen Bee code and
  Kinetic's pure path math (`KineticPathfinder`, `KineticTrajectoryGenerator`, `KineticCollision`)
  [VERIFY against INTEGRATION.md that these are thread-safe with no shared state].

### 4.2 Determinism and replay with a worker

- The tick that consumes a worker result copies it into `Inputs.worker`, which the log records like any sensor.
  Replay feeds the logged results back in, so a replayed tick sees exactly what the robot saw. Replay never runs
  the worker.
- In the desktop sim the worker runs inline on the sim thread, and the result is held back a modeled number of ticks
  (from measured hub compute times, for example 3 ticks for a plan [est]). Runs with the same seed give the same
  match.

---

## 5. The main loop

### 5.1 One tick, in order

```
tick():
   1  io.read(in)                 clear bulk caches; CH bulk read; EH bulk read; Pinpoint; paced I2C (schedule);
                                  latest Limelight result (no transaction); nowNanos; tx count so far
   2  in.worker <- results        one atomic read of the worker's triple buffer
   3  log.recordInputs(in)        copy into the preallocated ring slot
   4  match.update(in)            phase, clock, rule gates (G402, G403, G404, G407, G408, G410)
   5  fusion.update(in, state)    pose, velocity, acceleration; camera, wall, and contact corrections
   6  intent = teleop or auto     bindings (TeleOp) or TaskExecutor (AUTO) -> Goal + drive request
   7  shot.update(in, state)      surface lookup + moving-shot vector solve + fire gate (main thread)
   8  superstructure.update(...)  safe defaults, then the goal's overrides, then interlocks and clearance clamps
   9  drive.update(...)           Pedro follower or driver drive, acceleration caps by lift height -> out.drive
  10  mech controllers            turret PIDF, flywheel target, hood map, lift, indexer, intake, shovel, visor -> out
  11  worker requests             post if an event asked for one (task end, path blocked, tunable changed)
  12  io.write(out)               WriteCache + WriteScheduler
  13  log.recordOutputs(out)      plus tick timing and tx count
  14  publish (decimated), lights
  15  Kinetic.loop()              exactly once, last (template rule) [VERIFY against INTEGRATION.md]
  16  wait for the next tick      sleep to the deadline only if early; never if late
```

This differs from the template's order (drive, then mechanisms, then superstructure steps) in one way: all writes
happen together in step 12, after every decision. Each tick's outputs then come from one consistent snapshot, and
the write scheduler sees the whole tick's writes at once.

### 5.2 Fixed rate

- `TickLoop` holds a period `T` (starts at 20 ms [est, TUNE]). At the end of a tick it sleeps until
  `start + T` if there is time left (Android sleep is good to about 1 ms [VERIFY]), else it starts the next tick at
  once and counts an overrun.
- `T` is chosen from measurement: about the p95 of the natural (free-running) tick plus 2 ms. If the hub turns out
  faster than estimated, `T` drops to 15 ms. `T = 0` means free-running, for comparison runs.
- Fixed rate costs up to a few ms of slack per tick. What it buys: controllers tuned at one step size, a sim that
  steps exactly like the robot, replay with matching `dt`, and paced I2C that lands on a predictable beat. Pinpoint
  fuses at about 1,500 Hz on its own and the flywheel can run on the hub's own velocity loop (Section 7.2), so the
  50 Hz main tick is not the limit for either.
- INIT runs the same loop at the same `T` with the mechanisms off, so INIT and PLAY have the same timing.

### 5.3 Slack work

Optional work runs only in the slack before the deadline, cheapest first, and is skipped (not delayed into the next
tick's critical path) if the slack is too small:

- Driver Station text at 4 Hz.
- Kinetic slow groups (10 Hz and 2 Hz topics).
- Health checks one slice per tick (round robin, Rootstock style): one device's presence or one sensor's sanity.

---

## 6. Loop-time budget on a Control Hub

All numbers are [est] until the field-test app measures them on the StarterBot's Control Hub (Section 18). The model
uses about 2.5 ms per read transaction, about 3 ms per I2C read, and about 1 ms per write (with 4 ms as the bad case),
from the FIRST forum figures in `notes-practice-autos.md` 5.1.

### 6.1 What one bulk read covers

| Hub | In the bulk read (free) | Not in the bulk read |
|---|---|---|
| Control Hub | Turret Through Bore (CH encoder 0, read through `frontLeft`), S3 laser, visor feedback, hood feedback, left wall laser (analog), S2 break-beam (digital) | Pinpoint (I2C 3), S1 Color V3 (I2C 1), front REV 2m (I2C 2), hub IMU, battery voltage [VERIFY], motor currents |
| Expansion Hub | Flywheel, lift, intake, and indexer encoders and velocities; shovel feedback; right and rear wall lasers (analog) | Motor currents |

Choices that follow from this table:
- **Jam and stall detection use encoder velocity against command,** not motor current, because current is not in the
  bulk read. Current reads are allowed only in Robot Check.
- **The three goBILDA wall lasers are analog, so they are free.** Only the front REV 2m costs I2C time.
- **Battery voltage is read every 10th tick** and low-pass filtered (0.5 s) for feedforward [VERIFY whether it is in
  the bulk data on SDK 12].

### 6.2 Transactions per tick by state

| State | Reads | Writes (typical) | Tx typical | Time typical [est] | Bad case [est] |
|---|---|---|---|---|---|
| INIT, nothing moving | CH, EH, Pinpoint | 0 to 1 (LED) | 3 to 4 | 9 ms + 2 ms CPU = 11 ms | 20 ms |
| TeleOp, driving, turret tracking, flywheel idling | CH, EH, Pinpoint | 4 drive, 1 to 2 turret, about 0.5 hood and flywheel | 8.5 to 9.5 | 8 + 6 + 3 CPU = 17 ms | 35 ms |
| TeleOp, driving and intaking | + S1 color | + intake, indexer, gate on change (about 0.5) | 10 to 11 | 20 ms | 40 ms |
| Shooting on the move | CH, EH, Pinpoint | 4 drive, 1 to 2 turret, hood, flywheel, gate or indexer | 10 to 11 | 8 + 7 + 3.5 = 18.5 ms | 40 ms |
| AUTO path and shoot (Pedro running) | CH, EH, Pinpoint | as above | 10 to 11 | 8 + 7 + 4 = 19 ms | 40 ms |
| Wall docking (FLOWER, LOADING ZONE, GARDEN) | + front REV 2m every 3rd tick | 4 drive, shovel or visor | about 9 | 17 ms | 35 ms |

Targets (same as `notes-practice-autos.md`): **p50 under 16 ms, p95 under 20 ms, p99 under 25 ms, no tick over 40 ms
in a match.** A tick over 40 ms raises an alert and is logged with its transaction list.

### 6.3 The read schedule (paced I2C)

| Device | When | Rate at T = 20 ms |
|---|---|---|
| Pinpoint position and velocity | Every tick | 50 Hz |
| S1 Color V3 | Every tick while the intake runs forward; else off | 50 Hz or 0 |
| Front REV 2m | Every 3rd tick, only while the pose says the front is within about 1 m of a wall or FLOWER and within 15 deg of square [est] | about 17 Hz or 0 |
| Battery voltage | Every 10th tick | 5 Hz |
| Hub IMU | INIT, then every 25th tick as a Pinpoint cross-check and tilt check | 2 Hz |

Rule: no two paced reads share a tick. The schedule offsets them (front on ticks 0, 3, 6, ..., voltage on tick 1 mod
10, IMU on tick 2 mod 25 with a shift if it collides) so the worst tick has at most one paced read.

Bus speed: put each I2C device alone on its bus (already true: Pinpoint bus 3, front laser bus 2, S1 bus 1) and set
fast 400 kHz where the device allows [VERIFY the SDK call and each device's limit]. Count how many Lynx commands one
Pinpoint update costs (an I2C read may be a request plus a status poll) [VERIFY with the field-test benchmark].

### 6.4 The write path

**WriteCache** (one slot per output): skip the write if the new value is within a threshold of the last sent value
(motor power 0.005, CR servo power 0.005, servo position 0.001 [est, TUNE]); always send an exact 0; resend every
value once a second as a keep-alive in case a write was lost [est].

**WriteScheduler:** after the cache filters, if more than `MAX_WRITES` (8 [est, TUNE]) remain, it sends them in this
priority order and carries the rest to the next tick (newest value wins):

1. Safety zeros (any output going to 0 because of a fault, a stop, or the G403/G404 gates). Never deferred and never
   counted against the cap.
2. Gate and indexer during FEED (shot timing).
3. Drive motors (all four in the same tick, never split).
4. Turret.
5. Flywheel target.
6. Hood.
7. Intake, lift.
8. Visor, shovel.
9. LED.

**Slow writes** (mode changes, PIDF coefficient updates, direction changes) go through a queue of at most one per
tick, only in ticks with spare budget, and are logged. Examples: the flywheel's battery-compensated F term at most once
per 2 s, mode setup once in INIT.

**Quantizing to save writes:** hood targets snap to 0.2 deg of hood; flywheel targets snap to 0.2% of speed (about
1.2 cm of height at the CELL, from the 5.9 cm per 1% sensitivity in `notes-practice-shooting.md`); the LED changes at
most 5 times a second.

### 6.5 Hardware choices that save transactions (need the user's OK)

| Idea | Saves | Cost | Status |
|---|---|---|---|
| **One PWM signal to both turret servos** through a Y lead before the two Servo Power Module channels | 1 write per tick while tracking (about 1 ms, 5% of the tick) and frees CH servo 1 | Both servos must turn the same way for the same signal [VERIFY in CAD]; one lead fault stops both | Proposal, user decision D1 |
| **Flywheel on the hub's own velocity loop** (`setVelocity` only when the target changes) | About 1 write per tick, and the hub loop runs much faster than 50 Hz | Hub loop is not battery-compensated (fix with a slow F update), and Kinetic's FLYWHEEL tuning tools expect the software loop [VERIFY against INTEGRATION.md] | Bench A/B test, decision D2 |
| **Webcam only while intaking,** low resolution and frame rate | Hub CPU for the main loop (VisionPortal runs on the hub's CPU; the Limelight does not) | Ball-color guard is off when not intaking | Default in this proposal |

### 6.6 CPU budget (main thread)

Measured in JUnit on the laptop, multiplied by a hub factor (start at 8 [est]; replace with the field-test benchmark
result). Budgets are p95 on the hub.

| Section | Hub p95 budget [est] |
|---|---|
| Inputs copy and log record | 0.2 ms |
| Match gates, fusion | 0.4 ms |
| Intent (bindings or TaskExecutor) and superstructure | 0.3 ms |
| Shot: surface lookup, vector solve, fire gate | 1.0 ms |
| Pedro follower update | 1.0 ms [VERIFY] |
| Mechanism controllers | 0.3 ms |
| Publish (fast group) and `Kinetic.loop()` | 0.8 ms practice, about 0.1 ms in competition mode [VERIFY against INTEGRATION.md] |
| **Total** | **about 4 ms** |

---

## 7. Hardware layer and how the sim swaps in

### 7.1 One IO seam

```java
public interface RobotIO {
    void read(Inputs in);       // all sensor reads for this tick
    void write(Outputs out);    // all actuator writes for this tick
    DeviceSet devices();        // which devices were found at INIT
}
```

`Inputs` and `Outputs` are plain classes with primitive fields, one nested section per mechanism (`in.drive`,
`in.turret`, `in.shooter`, `in.indexer`, `in.intake`, `in.lift`, `in.shovel`, `in.vision`, `in.walls`, `in.match`,
`in.worker`). Each section has a fixed-order `writeTo(ByteBuffer)` and `readFrom(ByteBuffer)` for the log; a JUnit test
checks the round trip field by field.

| Version | Where | What it does |
|---|---|---|
| `HardwareRobotIO` | `io/hw` | The only class that holds SDK device objects. Owns bulk caching, the read schedule, `WriteCache`, `WriteScheduler`, and the transaction counter. |
| `SimRobotIO` | test classpath, `sim/` | Plant models step the world by `dt`, then fill `Inputs` with noise; applies `Outputs` to the plants. Counts transactions with the same rules as hardware, so the transaction budget test runs on the laptop. |
| `ReplayRobotIO` | `io/replay` | Fills `Inputs` from a log; records `Outputs` for comparison. |

Why one seam instead of one IO per mechanism (the template's style): the cost of a tick is set per hub, not per
mechanism, so the read and write order belongs in one place. Each mechanism still has its own section and its own
presence flag, so one broken mechanism turns off alone.

### 7.2 Device presence and the disable list

At INIT, `HardwareRobotIO` looks up every device by its generated name. A missing device logs one line, clears its
presence flag, and the matching mechanism goes to OFF (never a crash), as in the template's `Robot.Parts`. A Rootstock
style INIT report lists FATAL (drive missing: no OpMode runs past INIT), WARNING (a mechanism off), and PLACEHOLDER
(a value still marked [VERIFY]).

### 7.3 Pedro shims

- `PedroLocalizerShim` implements Pedro's localizer interface and returns the fused pose and velocity from the
  current tick's state. It does no I/O.
- `PedroDrivetrainShim` implements Pedro's drivetrain interface and writes the four wheel powers into `out.drive`.
- Result: Pedro's follower is pure math inside step 9, it runs in the sim and in replay, and its motor writes go
  through the cache and scheduler.
- [VERIFY Pedro 3 localizer and drivetrain interface names and that the follower can be built without a hardware map.]
  If Pedro cannot be fully separated, the fallback is to let Pedro own the four drive motors and count its writes in
  the transaction counter.

---

## 8. Mechanism controllers (`mech/`)

Each controller is a small pure class: `update(Inputs, Setpoint, dt) -> Outputs section`. No controller knows about
any other; the superstructure coordinates them.

| Controller | Control | Notes |
|---|---|---|
| DriveControl | Field- or robot-centric TeleOp drive, assists (aim heading, go to pose, dock), hard-stick takeover (over 60% for 0.15 s), acceleration caps 0.328 g with the lift down and 0.284 g with it up (about 127 and 110 in/s^2 [est]), slewed in the field frame | Caps read the measured lift height, not the command. Reuse the skeleton's `AccelLimiter`. |
| TurretControl | PIDF on the Through Bore (62.58 counts per deg if the V2 has 8192 counts per turn [VERIFY]), field-locked feedforward (minus yaw rate plus line-of-sight rate), taper near the soft limits (90 deg/s within 30 deg of a limit), unwrap within plus or minus 190 deg (reach the heading from the side with room) | Zero: hand-set on the -200 deg stop before AUTO; INIT zeroes there with no motion; carried to TeleOp in a static field; never reset the encoder. No zero, no power, no turret shots, amber light. Kinetic TURRET control math if it can drive a CR servo output [VERIFY against INTEGRATION.md, G7]. |
| ShooterControl | Flywheel: hub velocity loop or Kinetic FLYWHEEL volts control (decision D2). Hood: Axon position through a calibration map from the feedback, 45 to 80 deg stops, 46 to 79 soft | Idle spin about 1,500 rpm in TeleOp [est, TUNE]. Wheel speed is read at the moment each ball is fed (for the shot log). Note the 16T:24T belt conflict in `notes-qb-data.md`: the ratio comes from the generated config only. |
| IndexerControl | Indexer roller and the gate crank (one turn per ball, about 0.35 s per POLLEN), S1 entry count and type, S2 staged and shot edges | No crank phase sensor yet (open item 4 in `notes-qb-data.md`): the gate uses the indexer encoder and S2 edges, with a timeout. Reuse the skeleton's `BallCounter` and `IndexerLogic`. |
| IntakeControl | Roller on or reverse, stop at 4 held (G407), reject opponent NECTAR at the mouth (G408) | Jam by velocity against command (Section 6.1). |
| LiftControl | Kinetic LIFT control (volts feedforward and PID, trapezoid) [VERIFY against INTEGRATION.md], 0 to 146 mm soft limits (conflict with 2 to 148, open item) | Zero in INIT on the bottom stop with no move. |
| ShovelControl | One Axon: STOW, INSERT (level), DRAIN (tilt about 10 deg, tunable 4 to 16) | Nose-in docking and empty-only picks (accepted if the bench test passes). |
| VisorControl | Axon: open, FLOWER, closed | Blade is the visor's center panel in the new front end. |
| LightsControl | goBILDA RGB indicator positions | Pattern change only, at most 5 Hz. |

---

## 9. Superstructure and its state machine

One polled state machine (house rule 1): every tick, every output starts at its safe default, then the current goal
overrides only what it names, then interlocks and clearance clamps have the last word.

### 9.1 Goals

The goal comes from the driver's held buttons in TeleOp or from the `TaskExecutor` in AUTO. Priority when more than
one is asked for (from the StarterBot): JAM beats SCORE beats PARK beats FLOWER beats INTAKE.

| Goal | What it does | Ends when |
|---|---|---|
| IDLE | Defaults only | A goal is asked for |
| INTAKE | Visor to floor height, intake forward, indexer stages balls, stops at 4 | 4 held, or the button is released |
| SCORE | Turret tracks, flywheel and hood to the solution, lift to the chosen height, fire through the gate when the gate says yes | Empty, or released |
| AIM | As SCORE without firing (the AIM_ASSIST fallback; driver fires) | Released |
| FLOWER | Lift down, visor to FLOWER height, nose-in dock (last 80 mm at 0.2 to 0.25 m/s), shovel INSERT, DRAIN, back to STOW, intake takes the POLLEN | Shovel empty and stowed, or a refusal |
| PARK | Lift down first, drive to the park spot, hold | In the zone |
| EJECT | Indexer and intake in reverse | Released |
| JAM | Short reverse burst, then retry | Cleared, or a fault after 3 tries [TUNE] |
| MANUAL | Each mechanism under direct driver control, within soft limits | Mode change |
| CHECK | Robot Check steps only | Check done |

### 9.2 Sub-machines

| Sub-machine | States |
|---|---|
| Intake | OFF, RUN, FULL, REVERSE |
| Indexer | IDLE, STAGE, READY, FEED, CLEAR |
| Shooter | OFF, IDLE_SPIN, SPIN_UP, AT_SPEED |
| Turret | UNZEROED, HOLD, TRACK, CLAMPED |
| Lift | DOWN, RISING, UP, LOWERING |
| Front end | STOW, FLOWER_HEIGHT, INSERT, DRAIN, OPEN |

### 9.3 Safe defaults (start of every tick)

Intake off, indexer holding, gate closed, flywheel at idle spin in TeleOp (off in INIT and after 0:00), turret
tracking the HIVE if the zero is valid (else zero power), hood at its stow-safe angle, lift holding, shovel stowed,
visor per the last goal.

### 9.4 Interlocks (each one logs its own reason when it blocks)

- No turret power and no shot without a valid zero.
- No feed unless every fire-gate term passes (Section 10.4).
- No powered motion in the 8 s transition (G403); flywheel and everything else stopped at 0:00 (G404).
- No NECTAR into a FLOWER before the 1:00 chime plus a margin of about 1.0 s [est] (G410).
- Never more than 4 balls (G407); never hold opponent NECTAR (G408).
- AUTO stays on its own half with a 0.5 in margin (G402).
- Lift goes down before PARK, before FLOWER docking, and whenever the robot brakes hard [VERIFY threshold].
- Only IDLE, MANUAL, or CHECK while a required sensor is missing.
- Shots pause while the target HIVE is mid-tip, and the robot does not shoot at the opponent's HIVE (G417).

### 9.5 Clearance

Lift, turret, hood, shovel, and visor share space. The CAD checker writes a clearance table (lift height bands by
turret angle bands by hood band by front-end state) into the generated config [VERIFY pairs from CAD]. Two clamps read
each other's measured position (9143-A pattern): a mechanism may only move into a band the other mechanism's measured
state allows; handovers happen on measured state, never on timers. The table is a fixed array walk (a few dozen
entries), cheap enough to run every tick.

---

## 10. The shot solver: place and data flow

### 10.1 Data flow

```
 Pinpoint (I2C) ----\
 Wall lasers --------+--> Fusion --> fused pose, field velocity, yaw rate, acceleration (last 0.1 s filtered)
 Limelight (USB) ---/        |
 Turret enc, lift enc -------+--> launch point in the field (turret axis 100 mm behind center, lift height)
 S1 / S2 counts -------------> ball type at the feed position (POLLEN or own NECTAR)
 HIVE model (tag votes, own shot count) --> target CELL aim point and "mid-tip" flag
                     |
                     v
  [main thread, every tick]
  1. predict release point: pose pushed ahead by the feed-to-exit delay (60 to 120 ms [est, VERIFY])
  2. range and height to the CELL aim point from that point
  3. MovingShotSolver: for about 15 to 20 launch angles inside the hood range, look up the still-air shot in the
     ShotSurface (range x height x angle), subtract the launch point velocity in the field frame, keep the feasible
     shot with the lowest launch speed and an entry angle above the minimum
  4. outputs: wheel speed target, hood angle, turret field heading, flight time, predicted miss (from the
     surface's stored sensitivities), confidence terms
  5. FireGate: every term pass/fail, logged one by one
                     |
                     v
  setpoints -> ShooterControl (wheel, hood), TurretControl (heading + feedforward), IndexerControl (FEED)

  [worker, continuous, lowest priority]
  ShotVerifier: full RK4 flight (2 ms steps, drag, Magnus) of the latest armed solution -> verified miss + sequence n
  ShotSurfaceBuilder: rebuild when a shot tunable changes; swapped in through the triple buffer
```

### 10.2 The shot surface

- Built on the desktop at build time from the generated config and the fitted physics numbers, saved as a binary
  asset with a hash of its inputs. Range 0.8 to 4.2 m in 0.05 m steps, three heights (lift low, lift raised, FLOWER
  only if allowed), launch angle 20 to 85 deg in 1 deg steps, with interpolation (from `notes-practice-shooting.md`,
  with a coarser angle step to keep the file small) [est size about 0.3 MB].
- INIT loads it on the worker and checks the hash against `QbConfig` and `QbTuning`. A mismatch starts a rebuild on
  the worker; no shots until it is ready (a 5962-style build is about 200 ms on a desktop; 1 to 2 s on the hub
  [est]).
- A thin per-range trim table (logged, tunable) sits on top, refit from logged shots.

### 10.3 Why the RK4 check moves to the worker

The full RK4 flight for an 0.8 s shot is about 400 steps. On the hub that is roughly 0.3 to 1 ms with a variable
runtime [est]. The tick does not need it: the surface already stores how height changes with speed, which gives a
linear miss estimate in microseconds. The worker runs the full RK4 on the latest armed solution and returns a
verified miss with the solution's sequence number. The gate accepts the verify result only if it matches the current
solution within 1% speed and 0.5 deg hood [est]; if the verify is late, the gate uses the linear estimate with a
tighter margin [TUNE]. If the hub benchmark shows the RK4 check fits in 0.3 ms p95, it moves back to the main thread
and this split goes away (simpler).

### 10.4 Fire gate terms

Flywheel within 2% at feed; hood within its tolerance; turret on target and not clamped; zero valid; solution
feasible and inside the validated range; predicted miss inside the CELL margin; pose fresh and a Limelight fix newer
than the limit [TUNE]; speed, turn rate, and acceleration under the shoot-on-the-move limits (start at about 0.5 m/s
and 60 deg/s [est]); a ball staged; lift settled; target HIVE not mid-tip. A 0 to 100 confidence score (geometric mean)
is published for the driver and the log; any single failed term blocks the shot.

### 10.5 FLOWER shots

Off by default behind `FLOWER_LOB_ENABLED = false` until the Q&A rules on it (`notes-rules.md`: not confirmed legal).
The third surface height exists only when the switch is on.

---

## 11. Localization fusion

- **Backbone:** Pinpoint pose (odometry frame), read every tick. Heading from Pinpoint; the hub IMU is only a slow
  cross-check.
- **Correction:** the StarterBot rule: odometry is written once at PLAY; corrections move a field-from-odometry
  transform and never rewrite odometry. Here the transform is a 3-state filter (x, y, heading offset), with process
  noise that grows with distance driven and angle turned, not with time (`notes-practice-autos.md` 3).
- **Limelight (on the turret):** only when its result timestamp changed. The camera pose comes from the turret angle
  and lift height at the frame's capture time, looked up in `PoseHistory` (a preallocated ring of 1.5 s at the tick
  rate). Gates: turn rate (about 90 deg/s [est]), speed, staleness (about 100 ms [est]), distance, and a jump gate with
  an "N agreeing frames" escape. Tag map is per HIVE cell state (tags ride the tipping cells), so the HIVE model feeds
  the tag positions.
- **Wall lasers:** a one-axis update along the wall normal, median of 3 to 5, only within about 15 deg of square
  [est], gated at plus or minus 30 mm against the predicted range; a much shorter reading means something is in the
  way and is ignored. Useful only within about 1 m of a wall (the goBILDA lasers read 0 to 1000 mm).
- **Contacts:** GARDEN corner, LOADING ZONE, and FLOWER seat give strong one-axis anchors.
- **Smoothing toward Pedro:** the pose Pedro sees changes by at most a set rate per tick while a path runs [TUNE,
  about 1 in/s est], and the correction is frozen during the last part of a dock (the StarterBot's rule), so a fix
  never jerks the follower.
- **Every accept and reject is logged with a named reason** (house rule 6). All math uses preallocated objects.
- **Kinetic's pose estimator** runs in SHADOW as a cross-check only (WAIT 1.9.0 for merged vision fusion; moving
  camera support is gap G5) [VERIFY against INTEGRATION.md].

---

## 12. AUTO

### 12.1 Shared pieces

- `MatchClock` owns time and the rule gates. The 30 s end is a hard rule: when the time left is less than the PARK
  time estimate plus a margin, the executor drops everything and parks.
- `TaskExecutor` runs one task at a time as a small state machine per task kind (SHOOT, COLLECT, FLOWER_PULL, LOAD,
  PARK, LEAVE, WAIT_FOR_TIP). Every wait races a condition against a timeout. A failed task is skipped and the plan
  moves on. It sets the superstructure goal and the drive request; it never writes hardware.
- At the end of AUTO the pose, turret zero, ball count, and HIVE state carry to TeleOp in static fields for 30 s
  (StarterBot rule).

### 12.2 Mode 1: adaptive planner (on the worker)

- **When it runs:** while a task runs, the worker plans the next task assuming the current one ends as predicted, so a
  plan is ready the tick the task ends. Events (a missed pickup, a blocked path, a pose jump over about 3 in [est], a
  HIVE tip seen) trigger a fresh plan.
- **How:** look 2 to 3 tasks ahead, score each sequence by expected points per second with the tip model, the timing
  model, and the shot hit chance, then hand back only the first task. About 500 sequences [est]. Travel times come from
  a distance table between key points precomputed at INIT, so evaluating a sequence is table lookups, not path
  planning.
- **Rules as preconditions,** not scores: G402, G407, G408, G410, and the park deadline.
- **Inputs from INIT questions:** start spot, partner's zones and tip time (routes 30 and 31 become partner-model
  inputs), and an off switch per task kind.
- **Deterministic:** same inputs, same plan (no time-based randomness), so replay and the sim match.
- **Budget:** under 50 ms per plan on the hub [est]; it is on the worker, so this is about readiness, not tick time.

### 12.3 Paths: Kinetic plans, Pedro follows

1. The worker calls `KineticPathfinder.find` from the predicted start to the task's goal with the measured-field
   keep-outs (grid A*, 2 in cells, string pulling, Bezier fit) [VERIFY against INTEGRATION.md].
2. It checks the result with `KineticTrajectoryGenerator` and `KineticCollision`.
3. `PedroPathAdapter` turns each cubic segment into four control-point arrays plus heading targets (plain arrays,
   built on the worker). This is the interim for gap G3, marked for removal.
4. The main thread builds the Pedro `PathChain` from the arrays at handoff (one allocation burst per task, at a task
   boundary, allowed by the allocation test's event exemption) and starts the follower.
5. The plan is shown with `Kinetic.route(...)` using `.nominal()` for steps still to be decided, plus `routeStep` as
   tasks run [VERIFY against INTEGRATION.md].
6. Final approaches to the FLOWER, LOADING ZONE, and GARDEN corner end in a drive-to-pose dock with the wall lasers,
   not a path.
7. Common legs are planned during INIT (warm-up) and cached.

### 12.4 Mode 2: ported StarterBot routes

Routes are data (`Step` lists for RED; BLUE is the half turn `(141.348 - x, 141.348 - y, h + 180)`), run by the same
`TaskExecutor` and the same Pedro adapter. Port order from `notes-starterbot.md`: 10/11, the 32 pattern, 5, 3, the 18
and 12 patterns, 28 and 26. The route validator (G304, legs, G407, time, end, shot, PARK) runs in JUnit for every route
on both alliances and again in INIT. Optional `.kpath` copies can be read with `KineticPath.parse` (WAIT for Auto
Builder additions in 1.10.0) [VERIFY against ROADMAP.md].

### 12.5 Picking the mode

The INIT picker runs on the gamepad (never a Kinetic chooser, because of bug B1 in competition mode). The sim runs
both modes many times with disturbances; Mode 1 is the event default only if it wins on both the mean score and the
worst 10% (`notes-practice-autos.md`).

---

## 13. TeleOp modes

Controls keep the StarterBot layout (`notes-starterbot.md`): RT hold auto-score, LT hold FLOWER assist, D-pad down
hold park, D-pad up hold hand shot, RB hold intake, LB hold slow, Menu field/robot-centric, View hold 0.5 s zero
heading, Y/B/A/X holds for the reverse jobs, a hard stick push takes over from any assist. All bindings live in one
`Bindings.java` with a test.

| Mode | What the robot does | What the driver does |
|---|---|---|
| AUTO_SCORE (preferred) | Always tracks and spins; while RT is held it picks a scoring spot (worker), drives there or shoots on the move, and fires on its own each time the gate passes | Drives, holds RT, lets go to stop |
| AIM_ASSIST (fallback) | Turret, hood, and flywheel track; the gate still applies | Fires with RT; nothing feeds unless RT is held and the gate passes |
| MANUAL | Each mechanism by hand within soft limits; the turret holds unless the zero is valid | Everything |

The mode is picked in INIT with a hold (house rule: holds, not toggles; decision D4 because `proposal/controls.json`
uses toggles). Whether AUTO_SCORE fires with no button held at all is decision D5.

---

## 14. The CAD-fed config

- From `notes-qb-data.md`: `tools/qbdata/extract.py` (local only, reads the CAD and concept files) writes
  `data/queen-bee.json` (value, unit, source, hash, status per number); `tools/qbdata/emit.py` (CI-safe) writes
  `config/QbConfig.java`, `config/Ports.java`, `docs/ports.md`, and the robot-config XML. `data/measured.json`
  overrides CAD values once measured.
- **Speed angle:** everything in `QbConfig` is `public static final` primitives, so the compiler inlines them; nothing
  is looked up at run time. Derived numbers (counts per degree, wheel positions relative to the spin center at
  (-47.5, 0) mm, release height by lift) are computed by `emit.py`, not in the tick.
- `QbTuning.java` is hand-written: non-final `@KineticTunable` fields for gains and limits. Values that change the shot
  surface are tagged so a change posts a surface rebuild to the worker.
- The clearance table, the shot-surface input hash, and the kinetic.project.json robot block are emitted from the same
  data.
- Generated invariants test: soft limits inside hard stops, unique ports, port counts, start box, turret sweep.
- Guards: never open `cad/vendor/andymark`; fail on any email address.

---

## 15. Pedro integration

- Pedro owns path following only (Section 7.3 shims). Queen Bee owns the pose, the motors (through `Outputs`), and
  when paths start and stop.
- Use Pedro's own tuners for the follower constants (PORT the process, REPLACE all values: `notes-starterbot.md`). The
  pod offsets from CAD are only seeds; the tuner wins (StarterBot lesson from commits 897b126 to 1ac76ea).
- Frame: Pedro inches at the Pedro boundary, SI inside physics; one field size (141.348 in) with known-answer tests
  for every frame conversion (risk R2 in `notes-kinetic.md`: half-field 70.674 against Pedro's 72 in).
- TeleOp assists (go to pose, dock) use Queen Bee's own `GoToPose` on the fused pose, not Pedro, so a stick takeover
  is immediate.

---

## 16. Kinetic integration and the capability table

Every Kinetic call from robot code goes through `telemetry/kinetic/KineticPublisher`, `auto/path/KineticPathPlanner`,
`check/kinetic/`, or `QbTuning`. Kinetic is called only from the main thread, once-per-tick `Kinetic.loop()` last.

Publishing rates: fast group (pose, turret, flywheel, shot solution, loop stats) every tick; medium group (mechanism
states, ball count, gate terms) at 10 Hz; slow group (alerts, plan text, health) at 2 Hz. Topic names are interned
once at INIT; the tick passes only primitives [VERIFY against INTEGRATION.md that `Kinetic.put` with a primitive does
not allocate; risk R4 says adapters allocate per call].

Competition mode: no behavior may depend on laptop values (R704.D). A JUnit parity test runs a sim match with
competition mode on and off and requires identical outputs. A `MATCH_LOCK` constant, not a default
`competitionMode(true)` call.

| Capability | Verdict | Release named | Queen Bee's part |
|---|---|---|---|
| Telemetry topics, roles, groups, units, field drawing, odometry, targetPose | INTEGRATE | v1.8.3 shipped | Publisher with fixed rates |
| Tunables, gains, live-tuning lock | INTEGRATE | v1.8.3 | `QbTuning`; surface-rebuild hook |
| Controller labels (`Kinetic.controls`) | INTEGRATE | v1.8.3 | From `Bindings.java` |
| Loop stats (`Robot/LoopMs`, p95, max) | INTEGRATE | v1.8.3 | Plus Queen Bee's per-section budgets (BUILD, gap request 8 in `notes-user-frc.md`) |
| Status, log, notify, mark (events only) | INTEGRATE | v1.8.3 | Marks at each shot release, tip, task change |
| Game-count roles and BIOBUZZ achievements | INTEGRATE | v1.8.3 | heldCount, launchCount, scoreCount |
| Lift mechanism control | INTEGRATE | v1.8.3 | LiftControl uses it |
| Flywheel mechanism control | INTEGRATE or not used | v1.8.3 | Decision D2 (hub loop vs Kinetic volts loop) |
| Turret on CR servos with an external encoder (Mechanisms page) | BUILD (gap G7) | not planned as far as known | Own test OpMode and graphs |
| Path planning (`KineticPathfinder`, trajectory, collision) | INTEGRATE | on main and item/tpl | Called on the worker |
| External follower in KineticAuto (G3) | BUILD thin adapter, marked for removal | not planned as far as known | `PedroPathAdapter` |
| Auto Builder `.kpath` for Mode 2 copies, scoring, match tools | WAIT | 1.10.0 (item/practice2) | Read-only parse until then |
| Vision fusion (`KineticPoseEstimator`) | WAIT, SHADOW only | 1.9.0 | Thin adapter feeding it Queen Bee's turret-corrected observations |
| Moving camera (G5) | BUILD | not planned as far as known | `TurretCameraGeometry` |
| Pre-match self-check and Test Day diagnostics | WAIT | 1.9.0 (item/dg) | Robot Check steps as data; thin adapter |
| Robot 3D, POIs, 3D Field | WAIT | 1.9.0 (item/r3d) | Interim 2D shot track |
| Robot-published 3D shot prediction (G2) | BUILD interim topics, gap requested | not planned as far as known | `Shot/*` topics, 2D track, marks |
| Drive tuning page | WAIT | 1.10.0 (item/tpl) | Pedro's own tuners until then |
| Recordings, Replay, WPILOG import | INTEGRATE | shipped (laptop side) | Queen Bee logs converted to WPILOG |
| On-robot input log in competition mode (G11) | BUILD | not planned as far as known | `LogRing` and log writer thread |
| Desktop host for a team's own sim (G1) | BUILD own sim; live view WAIT on G1 | not planned as far as known | WPILOG per sim run |
| Shot physics, planner task values, HIVE model | BUILD | never (game-specific) | Queen Bee only |

Every row: [VERIFY against INTEGRATION.md] for the facts and [VERIFY against ROADMAP.md] for the verdict.

---

## 17. Logging, replay, and the Kinetic 3D view

- **Robot log:** one fixed-size binary record per tick (Inputs, Outputs, tick timing, transactions, consumed worker
  results), about 600 bytes [est]; a 2:38 match at 50 Hz is about 4.7 MB. The main thread copies into a preallocated
  ring (4 s deep); the log writer thread writes blocks to `/sdcard/FIRST/qb-logs/` [VERIFY R704 allows local logging].
  Events (shots, tips, task changes, alerts) go in a small text side file.
- **Replay:** `ReplayRobotIO` plus the real tick code on the laptop. CI checks that a replayed log gives bit-identical
  outputs (ReplayParityTest).
- **Viewing:** `tools/logconv` writes WPILOG with Kinetic's metadata for **Open file...** and **Replay** in Kinetic
  [VERIFY against INTEGRATION.md that metadata round-trips], and for AdvantageScope if the user wants it (open
  question from `notes-kinetic.md`).
- **3D shot view:** WAIT for Robot 3D (1.9.0) and G2. Until then: `Shot/*` number topics, a 2D ground track,
  a landing circle, and a mark at each release. When r3d lands, the Queen Bee CAD import with named, bound components
  (Turret, Hood, Lift, FlowerTool) and moving POIs.

---

## 18. Desktop match sim (test classpath)

- **Runs the real code:** the same `TickLoop` and everything below it, with `SimRobotIO` in place of hardware.
- **Fixed step equal to `T`** (20 ms), so the sim ticks exactly like the robot. Runs headless faster than real time
  (one 2:38 match in a few seconds [est]); a `--realtime` flag paces it for watching.
- **Plants:** mecanum with the real wheel positions and the acceleration limits, Pinpoint with drift, turret servos
  with lag and backlash [est], flywheel with inertia and per-ball speed loss, hood servo lag, lift, indexer and gate
  timing, wall lasers with cone and noise, Limelight frames with latency and dropouts.
- **Game:** measured field numbers only (no official CAD), HIVE tip model, FLOWERs, GARDENs, LOADING ZONE, ball flight
  with the same `FlightModel` plus independent noise, partner and opponent agents that follow simple scripts.
- **Worker:** inline, with results held back a modeled number of ticks (Section 4.2). Seeded randomness.
- **Uses:** whole-match regressions (score floor per route and per Mode 1 seed), Monte Carlo for Mode 1 against
  Mode 2, the transaction budget per state, and the competition-mode parity test.
- **Viewing:** WPILOG per run (interim for G1).
- `./gradlew runSim --args="--mode 1 --alliance RED --seed 7 --runs 200"` (a `JavaExec` task over the unit-test
  runtime classpath) [VERIFY that the Android unit-test classpath runs outside JUnit; if not, the sim runs as a JUnit
  "test" with system properties].

---

## 19. Test-only field app (StarterBot)

- **What:** a `fieldtest` product flavor of TeamCode that contains only measurement OpModes and Queen Bee's pure
  `core`, `model`, and log code. No Queen Bee robot OpModes, so it cannot drive Queen Bee hardware by mistake.
- **Tests:** per-transaction timing benchmark (bulk read, I2C read, motor and servo writes, mode change), hub CPU
  factor benchmark (the same code JUnit times on the laptop), drive velocity and acceleration profiles, Pinpoint drift
  and its loop rate, IMU tilt and impact, wall-laser range against a tape, Limelight latency and frame rate.
- **Why first:** the budget in Section 6 is only as good as the transaction cost. The StarterBot's Control Hub gives
  real numbers months before Queen Bee is built.
- **Device names:** read from a small mapping file so the OpModes use the StarterBot's configured names read-only.
- **Risk:** an FTC hub runs one Robot Controller app, so installing the field-test APK replaces the team's app until it
  is reinstalled [VERIFY whether a different application id can be launched]. Use it only with the team's OK, keep
  the team's last APK ready, and reinstall it right after. Decision D6.

---

## 20. Tests and CI

| Test | Checks |
|---|---|
| CpuBudgetTest | Each tick section's p95 over 5,000 sim ticks, times the hub factor, under its budget (Section 6.6) |
| TxBudgetTest | Transactions per tick in every superstructure state, using `SimRobotIO`'s counter, under the Section 6.2 numbers; no tick has two paced reads |
| ZeroAllocTest | Bytes allocated per tick (thread allocation counter) is zero after warm-up, except listed task-boundary events |
| ReplayParityTest | A recorded log replays to bit-identical outputs |
| CompetitionParityTest | A sim match gives identical outputs with Kinetic competition mode on and off |
| TripleBufferTest | Stress test with two real threads: no torn reads, no lost newest value |
| ImportRulesTest | Pure packages import no SDK, Android, Pedro, or Kinetic class |
| Route and planner tests | Every Mode 2 route on both alliances passes the validator; Mode 1 plans are deterministic and meet the park deadline |
| Shot tests | Surface against direct RK4; moving-shot solve against a Newton flight-time cross-check; refusal reasons |
| Generated config tests | Invariants (Section 14); `emit --check` matches the JSON |

CI (GitHub Actions, the 9143 workflow shape): on pull requests and pushes to main, JDK 17, Gradle cache,
`testDebugUnitTest`, `assembleDebug`, a short sim regression, `emit --check`, and a guard job that fails on field-CAD
files or an email address. The Android SDK setup on CI is [VERIFY].

---

## 21. Build

- FTC SDK 12.0.0 project (the skeleton), JDK 17. Kinetic library copied into TeamCode from a pinned Kinetic commit with
  the Kinetic session's sync command (the pin is item/tpl 448b08c per `notes-kinetic.md`) [VERIFY against
  INTEGRATION.md].
- Pedro dependency versions match a tested set [VERIFY Pedro 3 coordinates].
- Java language level: if TeamCode cannot use records, the generated geometry uses final classes [VERIFY].
- Flavors: `robot` (Queen Bee) and `fieldtest`.
- Gradle tasks: `runSim`, `logconv`, `updatePortDocs` (exists), `emitConfig`.

---

## 22. What happens to the existing skeleton

| Skeleton part | Fate |
|---|---|
| `logic/**` (indexer, intake, lift, turret, vision, field, drive math, telemetry topics) | Keep and move into the new packages; most are already pure with tests |
| `robot/QueenBee.java` (1,254 lines) | Replace with `TickLoop`, `Superstructure`, and `HardwareRobotIO` |
| `subsystems/*` | Fold into `HardwareRobotIO` sections |
| `kinetic/KineticBridge` (reflection, written for 1.8.1) | Replace with direct `com.kinetic` calls in `KineticPublisher` |
| `config/QueenBeeConstants`, `HardwareNames` (stale values: mass cap, Y pod offset, rake ports) | Replace with generated `QbConfig` and `Ports`, plus `QbTuning` |
| `logic/shooter/ShotTable` | Replace with the shot surface; keep a measured check table |
| `logic/flower/FlowerTool` (rake) | Replace with `ShovelControl` |

---

## 23. Risks

| # | Risk | What it would cost | Mitigation |
|---|---|---|---|
| R1 | Transaction costs differ from the estimates | The whole budget shifts | Field-test benchmark first; `T` and `MAX_WRITES` are tunables |
| R2 | Fixed rate adds up to a few ms of delay per tick | Slightly slower reaction | `T` from measurement; `T = 0` free-running option |
| R3 | Worker races or stale results | Wrong plan or path | Triple buffer with a stress test; sequence numbers; pose-distance check; results logged as inputs |
| R4 | Sim timing of worker results differs from the hub | Sim too optimistic | Model delay from measured hub compute times |
| R5 | Pedro cannot run without its own hardware I/O | Pedro's writes bypass the cache; sim needs a fake | Fallback: Pedro owns drive motors, counted by the transaction counter [VERIFY Pedro 3] |
| R6 | Allocation from Kinetic, Pedro, or the SDK threads | GC pauses | Measure with the allocation test; decimate publishing; gap request if Kinetic allocates per call |
| R7 | Hub velocity loop vs Kinetic flywheel tools | Lose a Kinetic tuning page, or lose 1 write per tick | Bench A/B (D2) |
| R8 | The Y-lead turret wiring | One lead fault stops both servos | User decision D1; keep two leads if declined (costs about 1 ms per tick) |
| R9 | Gate crank has no phase sensor | Mis-timed feeds | Encoder and S2 edges with timeouts; open hardware item |
| R10 | Shot surface size or INIT rebuild time | Slow INIT, no shots until ready | Coarser grid; build at desktop time; hash check |
| R11 | Field-test app replaces the team app on the StarterBot hub | Team robot down if not restored | Team OK, keep their APK, reinstall right after |
| R12 | Kinetic items unreleased or different from the notes | Rework of adapters | Every Kinetic item is behind one adapter class and marked [VERIFY] |
| R13 | Porting StarterBot code under MIT | License question | Team consent (open in `notes-starterbot.md`) |

---

## 24. Decisions for the user

- **D1:** Y one PWM signal to both turret servos (saves a write per tick) or keep two leads?
- **D2:** Flywheel on the hub's own velocity loop (fewer writes, faster loop) or Kinetic's volts loop (Kinetic tuning
  tools)? Proposed: bench A/B, keep the faster recovery.
- **D3:** Start the main tick at 20 ms fixed, retuned from the field-test benchmark?
- **D4:** TeleOp mode picked in INIT by a hold (house rule), replacing the toggles in `proposal/controls.json`?
- **D5:** In AUTO_SCORE, fire only while RT is held, or fire whenever the gate passes with no button?
- **D6:** May the field-test app be installed on the StarterBot's hub for short sessions (team app reinstalled after)?
- **D7:** One background worker plus one log writer thread (this proposal), or no extra threads at all (everything on
  the main thread, as Penumbra does)? The no-thread version is simpler but needs the planner and path planning to fit
  in a tick, or to be split across ticks.

## 25. Requests to Kinetic raised by this design (generic, for `kinetic-requests.md`)

- Confirm `Kinetic.put` and topic publishing do not allocate per call with primitive values, or add a primitive path.
- Confirm `KineticPathfinder`, `KineticTrajectoryGenerator`, and `KineticCollision` are safe to call from a non-main
  thread.
- Per-section loop-time budgets and a transactions-per-loop topic role in the loop stats view (any team with two hubs
  and I2C sensors needs this).
- A way to register tunables from a class without the annotation, if Kinetic adds team-side pure-Java modules.
- Existing gaps this design relies on: G1, G2, G3, G5, G7, G11 (see `notes-kinetic.md`).
