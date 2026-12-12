# Topic: code architecture and practices (championship teams compared, and what Queen Bee should add)

Research for Queen Bee (FTC 2026-27) and the Kinetic dashboard, 2026-12-11. Inputs: the six source notes in this
folder (`source-1678.md`, `source-254.md`, `source-2910.md`, `source-4414-site.md`, `source-4414-falcon.md`,
`source-peers.md`) plus new reading done for this topic: 971's control-loop framework, mechanism state machine, sim
plant, superstructure tests and replay tool; 6328's 2026 `Constants`, `Robot`, Gradle build, subsystem base classes,
tunables, and log writers; 3476's test folder and hardware-run fixtures; 1678's `Robot.java` loop; 254's log sync;
2910's CI; FTC 8393's motor cache. All of it was read on github.com through the GitHub API, read only: nothing was
cloned, downloaded as a project, built, or run.

**Marks.** [UNVERIFIED] = could not confirm from the source. [VERIFY] = to check on Queen Bee hardware or in the FTC
SDK. [VERIFY with the user] = a decision that is the user's. [est] = estimate. [calc] = my arithmetic, shown.
[inferred] = my reading of the code, not stated by the team. **Quotes:** none longer than 15 words; code is described
in my own words.

**What this file does not repeat.** Queen Bee's chosen design already holds most of what these teams do:
`docs/design/ARCHITECTURE.md` (IO layers with hardware, sim, replay, and fake versions; read, decide, write; goals
plus five sub-machines with safe defaults; `PhaseGuard`; degraded modes; the input log and bit-for-bit replay),
`TEST-PLAN.md` (exact transaction, allocation, and operation budgets; golden logs; the fault matrix; log slices),
`notes-user-frc.md` (house style: safe defaults first, holds not toggles, one constants file with marks, named
reasons), `notes-practice-autos.md` sections 4, 6, and 7 (IO layers, match state machine, fault table), and
`KINETIC-PLAN.md`. Engines, physics, and loop timing on the hub belong to the parallel run in
`docs/research/simulators/` (`topic-timing.md` covers overrun policies, logging cost, and garbage collection). This
file compares the teams, explains the math behind the practices, ranks them, and lists only what is **new** for
Queen Bee and Kinetic.

---

## 1. The short version

1. **Queen Bee's design is already at or above every public championship repo on structure, replay, and tests.**
   Counted from each repo's public file tree: 971 has 225 `*_test.cc` files (all years and libraries); 3476 has 23
   test classes (in its ports to the new Systemcore control system, none in its 2026 competition project
   `Rebuilt-Roborio`); 1678 has 3 test files with 5
   live tests; 6328's 2026 repo has 1 test (it builds the robot container); 254 (2025) and 2910 (2026) have none.
   Queen Bee's plan keeps 164 skeleton tests and adds hard budget, replay, and fault-matrix families. Only 971 is in
   the same league, and 971 needs its own C++ framework.
2. **The best architecture in the set is 971's:** every mechanism group is one loop with four records (goal,
   position, output, status), a strict per-mechanism life cycle (uninitialized, zeroing, running, emergency stop),
   outputs forced to zero whenever the robot is not enabled, and a replay tool that re-runs one loop against a real
   log. Queen Bee already has the same shape in Java; three 971 details are worth adding (section 4.6).
3. **The command framework causes a specific class of bug, and a top team's own tests prove it.** 3476 wrote a
   regression test for a feeder that kept running after an AUTO path was cancelled, because the path's event command
   was independent of the path and left a "shooting" latch set. Queen Bee's goals-every-loop rule prevents this, but
   its AUTO does tick Kinetic command trees, so the rule needs a test over every way a task can end (R1).
4. **The biggest robustness gap found is the measured `dt`.** Queen Bee rightly uses the measured loop time
   everywhere, but nothing caps it. One 0.5 s loop (an I2C or SD-card stall) lets the drive's acceleration cap
   change the commanded speed by 1.61 m/s in a single step, which is almost the drive's free speed [calc, section
   10.2]. Cap `dt` in limiters and integrators and reset filters after a long gap (R2).
5. **Twelve more additions,** all small: a latched fault when a mechanism reads past its own hard stop (971), a
   fail-closed test for every fire-gate input (1678 shows the opposite), a match-defaults gate in `tools/precheck`
   (6328), an allowlist for mutable statics (FTC keeps statics alive across OpModes), periodic `fsync` of the log
   (6328, 254), plant invariants in the sim (971), an A/B replay log (971), detector tests on real traces with
   provenance (3476), a measured heartbeat for `EH_LOST`, a formatter check (1678, 2910, 6328, 1114), and two choices
   for the user (event-install commits and a second read of safety files). Section 12 ranks them.
6. **For Kinetic:** eight generic features, led by an OpMode life-cycle test harness, an A/B log overlay, a durable
   recorder, a slice-to-fixture export, and `dt` guards in its own controllers (section 13).

---

## 2. Scoreboard: what each team's code is built on

| Team, robot | Repo and commit read | License | Framework and logic shape | IO seam and replay | Tests in the public tree | CI and review |
|---|---|---|---|---|---|---|
| 971 Spartan Robotics (2024 code in a multi-year repo) | [971-Robot-Code](https://github.com/frc971/971-Robot-Code) at `fce615b` (2025-07-20) | Apache-2.0 | C++ on 971's own AOS event loop with message channels and Bazel; each mechanism group is a `ControlLoop` over goal, position, status, and output messages; a state enum inside one `RunIteration` | Every channel is logged; any loop binary can be re-run against a log | 225 `*_test.cc` files; superstructure tests run a simulated plant in simulated time | Gerrit; every change reviewed by a second person; sign-off required; lint run in CI ([README](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/README.md)) |
| 6328 Mechanical Advantage, 2026 | [RobotCode2026Public](https://github.com/Mechanical-Advantage/RobotCode2026Public) at `5f53c92` (2026-11-06) | MIT | Java, WPILib commands, AdvantageKit; subsystem bases split "read before commands" and "write after commands" | AdvantageKit inputs; replay writes a `_sim` log beside the original | 1 (`RobotContainerTest`) | No workflow in the public tree; Gradle gates on deploy and on merge; formatter with license header runs before every compile |
| 254 Cheesy Poofs, 2025 | [FRC-2025-Public](https://github.com/Team254/FRC-2025-Public) at `ae1aa58` | MIT | Commands plus AdvantageKit; a measured-time graph planner for the elevator and wrist; one 1,200-line trigger file | AdvantageKit replay | 0 | None in the public tree |
| 2910 Jack in the Bot, 2026 | [2026CompetitionRobot-Public](https://github.com/FRCTeam2910/2026CompetitionRobot-Public) at `921c85b` | MIT (AdvantageKit files GPL-3.0) | Two-layer "wanted" and "current" state machines at robot and subsystem level; no safe defaults | AdvantageKit replay | 0 | Build, Spotless (Palantir format), Error Prone |
| 1678 Citrus Circuits, 2026 | [C2026-Public](https://github.com/frc1678/C2026-Public) at `0f403dd` | None of its own (WPILib BSD notice only) | Singletons plus commands; a state enum that nothing reads | Real or sim IO picked at construction; no inputs record; no replay | 3 files, 5 live tests, 2 files commented out | Tests, Spotless, build |
| 3476 Code Orange, 2026 | [FRC-2026-Public](https://github.com/FRC3476/FRC-2026-Public) at `f531ed3` (2026-12-04) | BSD-3-Clause | AdvantageKit-style IO (its fixtures come from `akit_*.wpilog` files) with commands | AdvantageKit logs | 23 test classes and 11 CSV fixtures cut from real robot logs | No workflow in the public tree [UNVERIFIED whether CI runs privately] |
| 4414 HighTide, 2026 | Code not public (binder site and Chief Delphi only) | Site states none | State machines, no command framework [site, CD] | [UNVERIFIED] | [UNVERIFIED] | AI agents draft, humans review, logs fed in as context [site, CD] |
| 4481 Team Rembrandts, 2026 | [2026-robot-public](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public) at `e00d344` | Mixed (BSD robot code, GPL-3.0 library) | IO classes such as `RealTurretIO` (`source-peers.md` 2.4) | AdvantageKit [inferred] | 0 found | Build workflow; a bot closes outside pull requests because the repo mirrors a private one ([close-pr.yml](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/.github/workflows/close-pr.yml)) |
| 1114 Simbotics, 2026 | [2026-Simbot-Tim](https://github.com/Simbotics/2026-Simbot-Tim) at `b02f508` | MIT | Commands [inferred] | IO classes such as `VisionIOHardware` (`source-peers.md` 2.5); replay [UNVERIFIED] | 0 found | Build, format, auto-assign the pull request's author ([auto-assign.yml](https://github.com/Simbotics/2026-Simbot-Tim/blob/b02f50832cc0ca7694798f61d41cf230edfd62b8/.github/workflows/auto-assign.yml)) |
| FTC 8393 BrainSTEM, DECODE | [8393-2026-Decode-v1](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1) branch `states` at `936411d` | FTC SDK template license only | Plain OpMode loop with subsystem classes | A motor cache: read once, write once per loop | [UNVERIFIED] | [UNVERIFIED] |

**What the scoreboard says [inferred].** Winning robots may not need many tests: 254 and 2910 have none in public.
Caution: the 1678, 254, and 2910 public repos are each a single-commit, post-season code dump, so missing tests or
CI there may not reflect what the teams run privately, and no source read here shows that these teams use practice
time, logs, and replay as a substitute for tests. If they do lean on practice instead, Queen Bee cannot buy that
practice time (one robot, one team, a short build
season), so its heavy test plan is the right trade, not overkill. The two teams that test a lot (971, 3476) test the
same things: the mechanism life cycle, what happens on disable and interruption, and behavior against real recorded
data.

---

## 3. Subsystem and IO layers

### 3.1 The patterns seen

- **AdvantageKit IO (6328, 254, 2910, 3476, 4481).** Each subsystem reads hardware only through an `XxxIO`
  interface that fills an inputs object; the inputs are logged; logic reads only the inputs; replay fills the inputs
  from a log. Queen Bee already chose this shape by hand (ARCHITECTURE 6.1), because AdvantageKit and WPILib do not
  run on the Control Hub [VERIFY, as `notes-user-frc.md` 2.2 says].
- **6328 makes the loop order explicit in the base classes.** `VirtualSubsystem` has a `periodic()` that runs before
  the command scheduler and a `periodicAfterScheduler()` that runs after it, "for applying outputs"; `FullSubsystem`
  adds the same after-scheduler hook to a normal subsystem; `Robot` calls them in that order and times each part
  ([VirtualSubsystem.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/VirtualSubsystem.java),
  [FullSubsystem.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/FullSubsystem.java),
  [Robot.java L254-L262](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/Robot.java#L254-L262)).
  That is the read, decide, write split Queen Bee chose (ARCHITECTURE 5.1) and asked Kinetic for (gap G16). A
  perennial top team (this is its 2026 code) arriving at the same split independently is good evidence for it.
- **971 uses messages instead of interfaces.** A loop subscribes to a position message, fetches the latest goal,
  and publishes an output and a status message
  ([control_loop.h](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/frc971/control_loops/control_loop.h),
  [control_loop-tmpl.h](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/frc971/control_loops/control_loop-tmpl.h)).
  The 2024 superstructure is `ControlLoop<Goal, Position, Status, Output>`
  ([superstructure.h](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/y2024/control_loops/superstructure/superstructure.h)).
  The **status** record is the part AdvantageKit-style code usually lacks: it holds each mechanism's life-cycle
  state, whether it is zeroed, whether it is in emergency stop, and the planner state, so a log answers "what did the
  code believe" as well as "what did it read" and "what did it send".
- **1678 has a seam without a record.** Real or sim IO is picked at construction, but there is no inputs object, so
  nothing can be replayed. Its useful piece is the `Setpoint` object: a control mode plus a target, so "flywheel at
  speed" is false whenever the active setpoint is not a velocity mode (`source-1678.md` section 2).
- **3476's test double records every request.** `RecordingMotorIO` keeps a list of every mode and value sent, every
  gain and current-limit update, and throws an assertion if code ever puts an independent roller into follower mode
  ([RecordingMotorIO.java L13, L61-L62](https://github.com/FRC3476/FRC-2026-Public/blob/f531ed3194821f0013f888112e7084ee009e5f75/Rebuilt-Systemcore/src/test/java/frc/lib/subsystems/RecordingMotorIO.java#L61-L62)).
  A fake that refuses illegal calls turns a wiring mistake into a failing test.
- **FTC 8393's `MotorCacher`** reads encoder and velocity once per loop, stores the power the logic wants, and sends
  it once; it throws if the power is sent twice in one loop
  ([MotorCacher.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utils/misc/MotorCacher.java)).
  This is the FTC version of the same seam, and the only FTC code read that enforces "one write per loop" at run time.

### 3.2 Why the seam matters (the reasoning, not just the habit)

Replay works only if the logic is a pure function of what was logged: `outputs(k) = f(inputs(0..k), state(0))`.
Anything the logic reads that is not in the log (a clock call, a thread's result, a tunable read straight from the
dashboard) breaks that equation, and replay then disagrees for reasons that have nothing to do with the bug being
chased. AdvantageKit, 971's logger, and Queen Bee's `InputLog` all exist to make the equation true. 1678 cannot replay
because it never made its inputs a record; 2910 can, but its odometry timestamp field holds a period instead of a time
(`source-2910.md` section 10), which shows how one wrong input field quietly weakens replay.

### 3.3 Ranking (IO and replay)

| Rank | Approach | Why |
|---|---|---|
| 1 | 971 messages with goal, position, output, and status | Everything logged by construction; status makes beliefs visible; needs a whole framework |
| 2 | AdvantageKit IO (6328 ordering, 3476 recording fakes) | Proven, simple, replayable; status is ad hoc |
| 3 | 1678 seam without a record | Swappable for sim, not replayable |
| 4 | FTC 8393 cache | Good loop hygiene, no seam for tests |

### 3.4 Queen Bee mapping

Queen Bee's IO plan (ARCHITECTURE 6) is rank 2 built by hand, with exact transaction counts on top, which already
catch a second write in a loop (a double write changes the `TxBudgetTest` count). Two small additions, both priority C:
- **Outputs carry a mode** (1678): each `XxxOutputs` field pair is (mode, value), so `AimMachine`'s "flywheel in band"
  check returns false when the flywheel is in a power or coast mode. On FTC this matters for `DcMotorEx`, which can
  be in `RUN_WITHOUT_ENCODER` power mode or a velocity mode.
- **A status record per subsystem** (971): sub-machine state, zero state, fault latch, and the active cap, logged every
  loop and compared in `ReplayParityTest` like outputs (R14). A difference in status shows a divergence one or more
  loops before it changes an output.

---

## 4. Superstructure: state machines, commands, and goals

### 4.1 Five shapes seen

1. **971: one goal message, one iteration, an explicit state enum.** The 2024 `Goal` table holds the whole request
   as data: intake goal, intake pivot, climber voltage, a shooter goal (auto-aim mode, turret and hood positions when
   not aiming, a preloaded flag), a note goal, and a fire flag
   ([superstructure_goal.fbs L66-L90](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/y2024/control_loops/superstructure/superstructure_goal.fbs#L66-L90)).
   The loop keeps a `SuperstructureState` enum and the times each step started
   ([superstructure.h](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/y2024/control_loops/superstructure/superstructure.h)).
   The goal may be many loops old or missing, and the loop must cope with both (the framework's own comment on
   `RunIteration`, [control_loop.h L136-L146](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/frc971/control_loops/control_loop.h#L136-L146)).
2. **2910: wanted state and current state at every level.** Buttons and autos set a public wanted state; each loop
   maps wanted to current, then one function per current state sets every subsystem's own wanted state; a subsystem
   may refuse (the hood stays homing until homed) (`source-2910.md` 3.1,
   [SuperStructure.java L142-L216](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L142-L216)).
   There are no safe defaults: each state function must set everything itself.
3. **4414: state machines and no command framework,** with each auto a deterministic state machine of drive-to-point
   goals (`source-4414-site.md` 5.1 and 5.2; no code to check).
4. **254: commands plus a measured graph.** The elevator and wrist move along a graph of 24 named poses with 312
   measured transition times, routed by A*, with a 3 s buffered "future desired state"; all automation sits in one
   1,200-line trigger file (`source-254.md` 3 and 6).
5. **1678 and 6328: commands.** 1678's `Superstructure` is a command factory and its state enum drives nothing
   (`source-1678.md` 2). 6328 uses commands with the read and write ordering of 3.1.

### 4.2 Evidence: what goes wrong with commands

- **3476's feeder run-on.** In `AutonomousFeederCleanupTest`, cancelling only the AUTO path leaves the path's event
  command scheduled, the shooting latch set, and the feeder output above zero; the test reproduces that, then a
  parameterized test runs every way a routine can end and requires the feeder to stop each time
  ([AutonomousFeederCleanupTest.java L166-L215](https://github.com/FRC3476/FRC-2026-Public/blob/f531ed3194821f0013f888112e7084ee009e5f75/Rebuilt-Systemcore/src/test/java/frc/robot/subsystems/feeder/AutonomousFeederCleanupTest.java#L166-L215)).
  Two other files test the same family: `HopperReadinessGateTest` (cancelling or disabling clears the latched
  feeding state, [L105-L118](https://github.com/FRC3476/FRC-2026-Public/blob/f531ed3194821f0013f888112e7084ee009e5f75/Rebuilt-Systemcore/src/test/java/frc/robot/subsystems/hopper/HopperReadinessGateTest.java#L105-L118))
  and `HoodHomingTest` (a timeout leaves the encoder reference unchanged; disabling stops homing without writing a
  zero; a reused homing command needs fresh stall evidence each cycle,
  [L91-L200](https://github.com/FRC3476/FRC-2026-Public/blob/f531ed3194821f0013f888112e7084ee009e5f75/Rebuilt-Systemcore/src/test/java/frc/robot/subsystems/shooter/HoodHomingTest.java#L91-L200)).
- **1678's catch-all.** `robotPeriodic` wraps the shooting update and the whole command scheduler in one try/catch
  that only publishes the error message and time
  ([Robot.java L150-L172](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/Robot.java#L150-L172)).
  An exception part way through skips the rest of that loop's commands and sets no safe output, so motors keep their
  last command [inferred]. Queen Bee's `PhaseGuard` drops only the failing subsystem to its safe output
  (ARCHITECTURE 7.2), which is better.
- **2910's missing defaults** (`source-2910.md` 3.1): a state that forgets a mechanism leaves it running.

The common cause is **state that outlives the code that set it**: a latch set by a command, a goal set once, a
mechanism left at its last power. The cure, which Queen Bee's house style already states, is that every actuator falls
to a safe default every loop unless something asks again this loop.

### 4.3 971's per-mechanism life cycle

Every 971 position mechanism runs this small machine inside the superstructure
([static_zeroing_single_dof_profiled_subsystem.h L212-L218, L280-L372](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/frc971/control_loops/static_zeroing_single_dof_profiled_subsystem.h#L280-L372)):

| State | What happens |
|---|---|
| UNINITIALIZED | Waits for the sensors to initialize; output off |
| DISABLED_INITIALIZED | While disabled, the goal is forced to the current position so enabling never jumps; the slower zeroing profile is loaded |
| ZEROING | Holds still until the zeroing estimator is sure; voltage capped at the lower zeroing value |
| RUNNING | Follows the goal, clamped to range; on disable, the goal is again forced to where it stands |
| ESTOP | Entered from any state on an estimator error or when the position is **outside the hard limits**; output off; the state machine has no way out (only a full reset of the loop clears it) ([profiled_subsystem.h L443-L455](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/frc971/control_loops/profiled_subsystem.h#L443-L455)) |

Two framework rules sit above it ([control_loop-tmpl.h L29-L86](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/frc971/control_loops/control_loop-tmpl.h#L29-L86)):
- When outputs are not enabled, the loop **still runs** with no output builder (so filters and zeroing keep working)
  and then sends an all-zero output. A subsystem whose "off" is not zero overrides one method.
- Outputs count as disabled if no robot-state message has arrived for 100 ms (a value the code says came from
  watching a motor controller on an oscilloscope, [control_loop.h L151-L156](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/frc971/control_loops/control_loop.h#L151-L156)).
  If the sensor-reading process restarts, the loop sees a new process id and flags a reset, so mechanisms re-zero.

The key idea Queen Bee lacks is **ESTOP on an impossible reading**. A turret that reads 215 deg when its hard stop is
at 200 deg is not at 215 deg: its zero is wrong or its encoder slipped. Driving it "back into range" with full trust in
that reading is how printed parts break. 971 refuses to drive it at all.

### 4.4 The math: routing a mechanism graph

If Queen Bee ever routes mechanism moves through named poses (254's method, `source-254.md` 6), the route search is
a shortest path with measured edge times `c(u, v)` in seconds. A* expands nodes in order of `g(n) + h(n)`, where `g`
is the time spent so far and `h` a guess of the time left. A* is guaranteed to return the fastest route only if `h`
never overestimates: `h(n) <= h*(n)` for every node, where `h*` is the true fastest remaining time. 254's `h` is 1 s
for every non-goal node while most measured edges take under 1 s, so `h > h*` near the goal and A* can return a slower
route. With 24 poses, Dijkstra (`h = 0`) costs at most 24 x 23 = 552 edge checks per route [calc], and routes for every
pair can be computed once at INIT, as 254 does. Use `h = 0`.

### 4.5 Ranking (superstructure shape)

| Rank | Shape | Why |
|---|---|---|
| 1 | Goal as data, one iteration, safe defaults, per-mechanism life cycle (971 plus the user's template) | Every loop decides from scratch; nothing can outlive its request; testable as a function |
| 2 | Wanted and current state machines (2910) | Clear and logged at both layers; unsafe without defaults |
| 3 | Commands plus a measured planner (254) | The planner is excellent; the trigger file and command life cycles are hard to reason about |
| 4 | Commands only (1678, 6328) | Fast to write; state outlives commands unless every ending is tested (3476) |

### 4.6 Queen Bee mapping

Keep the chosen design (goals through `Requests`, five sub-machines, safe defaults, holds not toggles). Add:

- **R1. A goal lives for one loop, in AUTO too.** In TeleOp, holds already do this. In AUTO, each command leaf
  (`KINETIC-PLAN.md` 17.1) must post its goal into `Requests` on every `execute()`, never set a field once; when the
  root ends, nothing posts, and every sub-machine falls back to its default the next loop. Test: `TaskEndingTest`,
  parameterized over every ending (normal finish, `end(true)` abort, re-plan, the 30 s hard stop, STOP pressed, an
  exception in a leaf, a worker timeout fallback): within one loop of the ending, no goal is set by the old task, the
  feeder, intake, and gate outputs are at their defaults, and no latch survives. This is 3476's test, aimed at Queen
  Bee's own command layer. On FTC the STOP case matters most: AUTO can end by its 30 s timer or by a STOP press (which
  cancels the `preselectTeleOp` hand-off, `notes-practice-autos.md` 6.1), and either way the next OpMode runs in the
  same app process.
- **R3. Latched FAULT on an impossible reading** (971 ESTOP). Each position mechanism gets a check: measured position
  outside `[stop_low - m, stop_high + m]` for 2 loops in a row latches `FAULT_RANGE` for that mechanism: power 0,
  goals refused, alert, logged. Margins [est, TUNE]: turret m = 3 deg (0.5 deg backlash plus encoder and frame give);
  lift m = 5 mm; hood and visor m = 2 deg on the Axon feedback; shovel m = 3 deg. Leaving the fault follows the rules
  that exist: the re-home after START (ARCHITECTURE 7.3), never in INIT. This differs from `TurretZero`'s jump watch,
  which catches a reset to about 0, not a slow slip or a wrong hand-set zero.
- **R15 (C). Name raw requests as unsafe.** 971 names the incoming target `unsafe_goal` until it is clamped. In
  Queen Bee, `Requests` fields are raw driver or task wishes; only the superstructure's clamped, interlocked result
  reaches the controllers. Naming the raw ones `unsafe...` makes a missed clamp visible in review.
- **Not adopted: 254's 3 s buffered request.** With holds, a driver who presses SCORE before a ball arrives is still
  holding it when the ball arrives, so nothing is lost; AUTO tasks wait on measured conditions with timeouts. A
  buffer would only add a hidden latch (the bug class of 4.2).

---

## 5. Constants and tunables

### 5.1 The patterns seen

- **6328: a tuning-mode constant and two Gradle gates.** `Constants.tuningMode` is a compile-time `false`; the loop
  runs every 5 ms with a 0.1 s overrun warning
  ([Constants.java L16-L19](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/Constants.java#L16-L19)).
  `LoggedTunableNumber` creates a dashboard entry only in tuning mode and otherwise returns the coded default; the
  dashboard entry is an AdvantageKit logged input, so replay sees every change; `hasChanged(id)` tells each consumer
  separately whether a value moved, so a controller is rebuilt only when needed
  ([LoggedTunableNumber.java L62, L88](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/LoggedTunableNumber.java#L88)).
  Two small `main` methods guard the code: `CheckDeploy` refuses a deploy with the sim robot selected, and
  `CheckPullRequest` fails if the robot type is not the competition robot or tuning mode is on
  ([Constants.java L57-L75](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/Constants.java#L57-L75));
  the deploy task depends on the first, and a Gradle task runs the second
  ([build.gradle L318-L329](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/build.gradle#L318-L329)).
- **971: constants as data per robot, and separate test constants.** The superstructure tests load
  `y2024/constants/test_constants.json`, not the competition robot's values
  ([superstructure_lib_test.cc L305-L310](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/y2024/control_loops/superstructure/superstructure_lib_test.cc#L305-L310)),
  so re-tuning the robot never breaks a test.
- **1678: tune only while disabled** (gains pushed to motors only when disabled, `source-1678.md` 2).
- **2910: robot identity by controller serial number,** one config class per physical robot (`source-2910.md` 3.4).

### 5.2 Ranking

| Rank | Approach | Why |
|---|---|---|
| 1 | 6328 (off by default, logged tunables, merge and deploy gates) | Tuning cannot leak into a match unnoticed; replay sees changes |
| 2 | 971 (per-robot data, test constants apart) | Tests are stable; config is data |
| 3 | 1678 (tune while disabled) | Safe, but slow to tune a moving shot |
| 4 | 2910 (identity switch) | Useful only with two robots |

### 5.3 Queen Bee mapping

Already planned: CAD-generated `QbConfig`, `QbTuning` through Kinetic tunables, tunable changes as logged inputs
(`TuningShadow`), the CAD-hash guard, `MATCH_LOCK`, `StatusMarksTest`, and `LaunchModelTest` using fixture values
"not the live config". Add:

- **R5. `MatchDefaultsTest`, run by `tools/precheck` and CI** (6328's `CheckPullRequest`). Because Queen Bee commits
  go straight to `main` (TEST-PLAN 10.3), this is the only gate before a tagged event build. It fails if any code
  default is not match-safe: a `DISABLE_` flag true, a verbose or debug logging switch on, a beta or tuning OpMode
  missing its guard, `MATCH_LOCK` off in a build tagged for an event, or a FieldLab-only switch present in QueenBee.
  The pit can still flip a `DISABLE_` flag in Kinetic and save it (ARCHITECTURE 7.1); this test only keeps the
  *committed* defaults clean.
- **Rule for tests (971):** every test that needs tuned numbers reads a fixture file under `test/resources/`, never
  `QbTuning` or `measured.json`, so tuning the robot never turns CI red. TEST-PLAN already does this for some tests;
  make it a rule in `ArchitectureTest` (no test class imports `QbTuning` directly) [est effort: 1 h].

---

## 6. Logging and replay

### 6.1 The patterns seen

- **6328: compressed, durable, and quiet on the field.** `WPILOGXZWriter` writes LZMA2-compressed logs and flushes
  every 250 ms with a full `fsync` so a hard power cut loses at most a quarter second
  ([WPILOGXZWriter.java L41, L157-L180, L404-L409](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/logging/WPILOGXZWriter.java#L157-L180)).
  `NoFMSNT4Publisher` sends live data only when the field system is not attached
  ([NoFMSNT4Publisher.java L35](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/logging/NoFMSNT4Publisher.java#L35)).
  Every log records project, build date, git SHA, git date, branch, dirty state, host name, and platform, and every
  command's start and end ([Robot.java L81-L105, L185-L202](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/Robot.java#L81-L105)).
  Replay reads a log and writes a new one with a `_sim` suffix.
- **6328's event commits.** A Gradle task runs before every deploy: on a branch whose name starts with `event`, it
  stages everything and commits with a time stamp, so every deployed build has a real commit and every log's SHA can
  be checked out later ([build.gradle L342-L375](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/build.gradle#L342-L375)).
- **254:** AdvantageKit replay, every mechanism setpoint logged at the call, and an asynchronous file-system sync every
  10 s while disabled after a match ([Robot.java L211-L216](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/Robot.java#L211-L216)),
  plus a script that pulls logs off the robot (`source-254.md` 9).
- **971: replay one loop against a real log.** `superstructure_replay.cc` opens a log, renames the logged
  superstructure status and output channels so they survive as the originals, starts a fresh superstructure on the
  logged inputs, and writes a new log holding both versions side by side
  ([superstructure_replay.cc L27-L71](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/y2024/control_loops/superstructure/superstructure_replay.cc#L27-L71)).
  A plotting page reads it ([superstructure_plotter.ts](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/y2024/control_loops/superstructure/superstructure_plotter.ts)).
- **2910:** debug logging behind a dashboard switch that leaves a sticky warning (`source-2910.md` 3.3).
- **1678:** no replay; garbage-collection count and time every loop; every command's start and end
  (`source-1678.md` 9).
- **4414:** TideLog finds robots, watches enable state, and pulls logs automatically (`source-4414-site.md` 7).

### 6.2 The math: size, durability, and compression

- **Rate.** At ARCHITECTURE 15's 600 bytes per loop [est] and 50 loops per second: 600 x 50 = 30 KB/s; a 158 s match
  is 30 x 158 = 4.7 MB [calc], inside ARCHITECTURE's 3.6 to 5.1 MB range.
- **What a hard power cut loses.** Data not yet synced is at most `rate x T_sync`. With `T_sync` = 0.25 s (6328) that
  is 7.5 KB, a quarter second; with 10 s (254) it is 300 KB and 10 s of match [calc]. FTC robots lose power suddenly
  more often than FRC robots (a loose battery lead, the main switch bumped at the end of a match, a brownout), and the
  log of the match that went wrong is the one that matters most.
- **Compression.** LZMA-class compressors often shrink repetitive telemetry several times over [UNVERIFIED for
  Queen Bee's binary records], but they cost CPU. On a Control Hub that CPU is shared with the loop; the SD card holds
  hundreds of 5 MB logs. So: write uncompressed on the hub, compress on the laptop after pulling.

### 6.3 Ranking

| Rank | Approach | Why |
|---|---|---|
| 1 | 971 (everything logged; one loop replayed beside the originals) | Best for "what would the new code have done in that match" |
| 2 | 6328 (AdvantageKit, metadata, quarter-second durability, event commits, quiet on the field) | Most complete for a Java team |
| 3 | 254 (AdvantageKit, setpoint logging, slow sync) | Strong, but a power cut can lose 10 s |
| 4 | 2910 (AdvantageKit, debug switch) | Good hygiene |
| 5 | 1678 (logs, no replay) | Health data only |

### 6.4 Queen Bee mapping

Already planned: the input log, metadata in the header, gaps made visible by loop index, replay parity, log slices,
SD-stall measurement in FieldLab, and no wireless streaming in matches (R704). Add:
- **R7. `fsync` every 0.25 to 0.5 s and in `stop()`,** on `LogWriterThread` only (`FileDescriptor.sync()` on
  Android [VERIFY its cost with FieldLab's SD-stall card]); write the header first and sync it at once.
- **R9. A/B replay log** (971's renamed channels). `ReplayHarness` writes one WPILOG holding `Original/...` (the logged
  outputs and status) and `Replay/...` (recomputed), plus `Diff/FirstLoop` and `Diff/Count`. Opening it in Kinetic or
  AdvantageScope overlays the two, which is what "try new tuning on a recorded match" (ARCHITECTURE 15) needs.
- **R13 (C). Event-install commits** (6328), [VERIFY with the user]: a Gradle hook on the install task that, on a
  branch named `event-*` with uncommitted changes, commits them first with the user's style, for example
  `TUNE: event install 2027-01-16 10:42` (no trailer), so every log's build hash exists in git. On `main` nothing
  changes: the dirty-build warning already exists. This touches the user's commit rules, so it waits for the user.

---

## 7. Simulation (the architecture side only)

The engines and plant models are the simulators run's subject. Three architecture ideas from these teams:

- **254 makes sims speak the real formats.** Its camera sim writes Limelight-format entries and its game-piece sim
  drives fake beam breaks, so the real vision filter and the real piece tracker run in sim (`source-254.md` 9). Queen
  Bee already plans `LimelightIO` and `IndexerIO` sims that produce frames, S1 colors, and S2 edges (ARCHITECTURE 6.2).
- **971 puts invariants inside the sim plant.** Every 5 ms simulated step, `SubsystemSimulator::Simulate` checks that
  the commanded voltage is within the cap for the mechanism's current state (the lower zeroing cap or the operating
  cap), that position stays inside the hard limits, and that velocity and acceleration stay under set peaks
  ([subsystem_simulator.h L37-L66](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/frc971/control_loops/subsystem_simulator.h#L37-L66)).
  So every behavior test is also a safety test, for free.
- **971 brute-forces collision avoidance** over every start state and goal state of intake, turret, and extend
  ([collision_avoidance_test.cc L215](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/y2024/control_loops/superstructure/collision_avoidance_test.cc#L215)).
  Queen Bee's clearance tests already cover every legal move pair plus fuzz (ARCHITECTURE 10.5).

**R8. Plant invariants for Queen Bee's sim** (priority B). In every `SimWorld` plant step, assert:
1. **Stop contact speed.** Any contact with a hard stop happens at no more than the re-home speed (turret 20 deg/s,
   ARCHITECTURE 7.3) unless the mechanism is in a stall-home state. Why: energy into the stop is `E = 1/2 I w^2`, so a
   turret slewing at 300 deg/s [est] puts (300 / 20)^2 = **225 times** the re-home energy into its printed stop
   [calc]. Queen Bee uses hard stops only, with no limit switches (the project's hardware rules), so the code is the
   only thing keeping that number low.
2. **Power caps by state.** Commanded power is at most the active cap: 0 in INIT and the transition (G403), 0.6 in
   CHECK, the re-home cap while re-homing.
3. **Profile limits.** Turret, lift, and hood speed and acceleration stay under their configured peaks plus 10%.
A violation fails the test that was running, whatever that test was about.

---

## 8. Unit and integration tests

### 8.1 What the teams that test actually test

**971** (the y2024 superstructure, [superstructure_lib_test.cc](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/y2024/control_loops/superstructure/superstructure_lib_test.cc)):
a fixture builds the real superstructure, a simulated plant for every joint, and a goal sender on a simulated event
loop stepping every 5 ms (L300-L346). Tests send a goal, run simulated time, and check the result:
`DoesNothing` (L548), `ReachesGoal` (L593), `SaturationTest` (L647: a saturated motor's voltage is pulled back, and a low-acceleration goal stays capped),
`ZeroNoGoal` (L738: zeroes with no goal at all), `DisableTest` (L756: its comment says it checks that running
disabled works; it checks zeroing),
and behavior tests such as `TransferBeamBreakStopsIntake` (L899). The sim plant's invariants (section 7) run inside
every one of them.

**3476** (in `Rebuilt-Systemcore`, [test folder](https://github.com/FRC3476/FRC-2026-Public/tree/f531ed3194821f0013f888112e7084ee009e5f75/Rebuilt-Systemcore/src/test)):
- life-cycle tests (section 4.2);
- a recording fake that refuses illegal calls (section 3.1);
- **fixtures cut from real robot logs.** Eleven CSV files under `test/resources/flywheel/`, each documented in a
  README with the source log file name, the time window, how the samples were extracted, the hash of the program that
  ran, what the fixture proves, and, just as plainly, what it does **not** prove
  ([README.md](https://github.com/FRC3476/FRC-2026-Public/blob/f531ed3194821f0013f888112e7084ee009e5f75/Rebuilt-Systemcore/src/test/resources/flywheel/README.md)).
  One example: a real 1.24 s flywheel step that falsely tripped an oscillation detector (five crossings of the mean
  while still accelerating) became a test that the detector now ignores, while still calling the ramp unsettled.
  The writing style suggests an agent produced these notes [inferred], which fits 4414's agent-first workflow.

**1678:** five drive smoke tests; its commented-out auto test had the right idea, "every auto finishes in sim"
(`source-1678.md` 10). **6328:** one test, that the robot container builds
([RobotContainerTest.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/test/java/org/littletonrobotics/frc2026/RobotContainerTest.java)).
**254 and 2910:** none.

### 8.2 Ranking

| Rank | Team | Why |
|---|---|---|
| 1 | 971 | Behavior tests in simulated time with invariants in every plant step |
| 2 | 3476 | Life-cycle tests and real-trace fixtures with honest provenance |
| 3 | 1678, 6328 | Smoke tests only |
| 4 | 254, 2910 | None public |

### 8.3 Queen Bee mapping

TEST-PLAN already matches 971's style (fake, sim, and replay worlds; the fault matrix; golden logs). Add:
- **R1** `TaskEndingTest` (section 4.6).
- **R4. Fail closed when a source is lost** (priority A). 1678's fire gate counts the robot as level when the IMU is
  disconnected (`source-1678.md` 11): the gate passes exactly when it knows least. For every fire-gate term that
  reads a sensor (tilt from the hub IMU, fix age from the Limelight, pose trust from Pinpoint, wheel speed from the
  flywheel encoder, hood feedback, S2 for the gate phase), `FireGateSourceLossTest` feeds a disconnected source and a
  stale one and requires that term to refuse with its own reason. TEST-PLAN's `FireGateTest` checks each reason alone,
  not each missing source.
- **R6. Mutable statics allowlist** (priority A, FTC-specific). The FTC Robot Controller app runs every OpMode in one
  process, so a static field keeps its value from AUTO into TeleOp and from one match to the next until the app
  restarts [VERIFY that the SDK does not reload OpMode classes]. Queen Bee uses this on purpose (`Handoff`, 30 s
  expiry). `ArchitectureTest.mutableStatics` scans for non-final static fields and allows only `Handoff`, `QbTuning`,
  and the competition flag (TEST-PLAN 2.3 names those three); anything else fails the build. A stale static is the
  FTC form of 3476's "latched state survives a disable".
- **R10. Detector fixtures from real traces, with provenance** (priority B, from milestone M9 when real logs exist).
  For each detector threshold (jam at 30% for 0.25 s, `EH_LOST` frozen data for 5 loops, flywheel recovery band,
  re-home stall, gate timeout), cut the first real occurrence, and the first false alarm, with `LogSlicer`
  (TEST-PLAN 5.4), and add a header: source log hash, build hash, loop window, what it proves, what it does not.
  Then a later threshold change that would have missed a real jam, or re-raised a real false alarm, fails CI.

---

## 9. CI and code review

### 9.1 What the teams run

| Team | CI in the public tree | Format and static checks | Review |
|---|---|---|---|
| 971 | Lint run in CI, per the README ([README L89](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/README.md)) | Bazel lint tool | Gerrit; a second person must look before a change merges; every commit signed off ([README L33, L77-L80](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/README.md)) |
| 6328 | None public | Spotless applies format and a license header before every compile ([build.gradle L377-L401](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/build.gradle#L377-L401)); deploy and merge gates (5.1) | [UNVERIFIED] |
| 2910 | Build and `spotlessCheck` ([main.yml](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/.github/workflows/main.yml)) | Palantir format, Error Prone (`source-2910.md` 9) | [UNVERIFIED] |
| 1678 | Tests, Spotless, build (`source-1678.md` 10) | Spotless | [UNVERIFIED] |
| 1114 | Build, format, auto-assign | Format check | The author is assigned to their own pull request |
| 4481 | Build | [UNVERIFIED] | Private repo; a bot closes outside pull requests on the public mirror |
| 4414 | Not public | Not public | Agents draft, humans review, logs as context (`source-4414-site.md` 6) |

### 9.2 Queen Bee mapping

Queen Bee's CI (TEST-PLAN 10) already beats every public FRC workflow here: guard, generator check, build, all hard
test families, sim smoke, and a nightly Monte Carlo. Its review model is different by the user's choice: commits go
straight to `main`, with `tools/precheck` first. Add:
- **R12. A formatter check** (priority B). Spotless with google-java-format or Palantir format: `spotlessApply` in
  `tools/precheck`, `spotlessCheck` in CI. Every team above that publishes CI runs one. For a student team it removes
  whitespace noise from every diff, which makes the history readable when a log's build hash is traced back.
  [VERIFY that Spotless runs on the TeamCode module under the Android Gradle plugin; if not, run
  google-java-format from a small Gradle task on the source folders.]
- **R16 (C). A second read of safety files,** [VERIFY with the user]: a short list of files where a change needs one
  more person's read before the next robot install, recorded in the D0 gate's sign-off line that already exists
  (TEST-PLAN 11): the interlock table, `RuleGuards`, `ClearanceMap` use, `PhaseGuard`, `DegradedModes`, competition
  mode, and the fire gate. An agent review (4414's model) can be the first read; a person is the second. No pull
  requests are needed.
- **R17 (C). Error Prone** (2910) on the pure Java packages [VERIFY it works with the Android build; it may run only
  on the unit-test compile].

---

## 10. Robustness: watchdogs, fault detection, and graceful degradation

### 10.1 Watchdogs

- **971:** outputs are zeroed if the robot-state message is 100 ms old (section 4.3). This is a true dead-man rule:
  the loop must prove the robot is enabled, every 100 ms, to keep its outputs.
- **6328 and 2910** reach into WPILib's loop watchdog by reflection and raise its time-out (6328 to 0.1 s for a
  5 ms loop, [Robot.java L145-L157](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/Robot.java#L145-L157);
  2910 to 67 ms, `source-2910.md` 3.3). That watchdog only prints overrun warnings; raising it hides overruns unless
  loop time is logged elsewhere (6328 logs it; 2910 has a debug switch).
- **FTC.** Queen Bee lets only the OpMode thread touch hardware (ARCHITECTURE 5.2), so no second thread can stop the
  motors if the loop hangs. The Robot Controller app and the hub firmware have their own communication watchdogs that
  stop motors after a loss of contact [VERIFY the values in SDK 12.0 and the Lynx firmware]. The defense in code is
  to keep every blocking call short (paced I2C, one slow write per loop) and to handle the loop that comes after a
  long one (10.2).

### 10.2 The math: what a long loop does to a controller (R2)

Queen Bee scales every limiter and filter by the measured `dt` (ARCHITECTURE 2.2). That is right for normal jitter
(14 to 42 ms) and wrong after a stall, because the allowed change grows with `dt`:

- **Acceleration cap.** The drive cap is 0.328 g with the lift down (`notes-user-frc.md` 2.1). The allowed change in
  commanded speed per loop is `dv = a x dt`. At `dt` = 0.020 s: 0.328 x 9.81 x 0.020 = **0.064 m/s**. At `dt` = 0.5 s
  (one SD or I2C stall): 0.328 x 9.81 x 0.5 = **1.61 m/s** [calc], about the whole speed range of a 312 rpm mecanum
  drive (312 / 60 x pi x 0.104 m = 1.70 m/s with 104 mm wheels [VERIFY the wheel size]). The cap exists to keep a
  raised lift from tipping the robot, and one slow loop removes it.
- **Slew on the Pedro pose view.** LOCALIZATION 11.3 slews the correction at 0.0508 m/s times `dt`; at 0.5 s that is a
  25 mm step in one loop instead of 1 mm. Small here, but the same pattern.
- **Integrators.** An integral term grows by `e x dt`; one 0.5 s loop adds 25 times a normal step.
- **Derivatives** go the other way: a short `dt` after a repeated reading can spike `(e - e_prev) / dt`.

**The fix (priority A):** one `DtGuard` in `core`. Every limiter, integrator, and filter uses
`dt_ctl = min(dt, DT_MAX)` with `DT_MAX` = 0.05 s [est, about 2 times the 28 ms p95 gate]; when `dt > DT_RESET`
(0.15 s [est]) derivatives and velocity filters re-seed from the current reading instead of differencing across the
gap, and the event `LONG_GAP` is logged (it already raises `LOOP_OVERRUN` above 40 ms). Fusion keeps the true `dt` for
odometry (Pinpoint integrates its own pose on the device, so a long gap loses no distance), but its process noise
should use the true `dt` so the filter trusts the pose less after a gap. 971's drivetrain filter (`HybridEkf`) has a
similar 20 ms step guard (`source-peers.md` 3.1c). Test: `DtGuardTest` feeds a 0.5 s loop into the drive mixer, the lift profile,
and the flywheel PIDF and checks each output step is no larger than after a 0.05 s loop.

### 10.3 The math: debounce and stale-data detection

**Debounce.** If a fault condition is falsely true in a fraction `p` of loops, independently, then requiring it on
`k` loops in a row gives a false alarm chance of about `p^k` per window, and roughly `N x p^k` false alarms in a
match of `N` loops (`N` = 158 s / `dt`: about 7,100 loops at 45 Hz, 7,900 at 20 ms, 3,950 at 40 ms [calc]).
Detection delay is `k x dt`. Example, the jam detector (30% of command for 0.25 s, ARCHITECTURE 7.2), with a ball
causing a brief slowdown in `p` = 0.1 of loops: at 20 ms loops `k` = 12 and `7,900 x 0.1^12` is about 8e-9 per
match; at 40 ms loops `k` = 6 and `3,950 x 0.1^6` is about 0.004 [calc]. Two lessons: (1) time-based debounce gives a different `k` when the loop slows, so require **both** the time
and a minimum count (for example at least 5 loops); (2) real slowdowns are not independent from loop to loop, so the
formula is optimistic, which is why R10 tests thresholds against real traces.

**Frozen data (the `EH_LOST` rule).** ARCHITECTURE 7.2 calls the Expansion Hub lost when every EH encoder and analog
value is bit-identical for 5 loops while an EH motor is commanded. Encoders on a stalled mechanism are legitimately
frozen, so the analog channels carry the proof of life. If an analog reading has Gaussian noise with standard
deviation `s` (in least-significant bits, with `s` about 1 or more), the chance that `n` samples in a row are
identical is about

`P(n) = (2 pi s^2)^(-(n-1)/2) / sqrt(n)`

(the sum of each quantized level's probability to the power `n`, approximated by an integral of the Gaussian density
to the power `n`). For `n` = 5: `s` = 2 gives P = 1 / (25.1^2 x 2.24) = 7.1e-4; `s` = 1 gives 1.1e-2 [calc]. The
Expansion Hub has three analog inputs in use (shovel feedback, right and rear wall lasers, ARCHITECTURE 5.3); if all
three must freeze, the false-alarm chance per window at `s` = 2 is about (7.1e-4)^3 = 3.6e-10, or 2.5e-6 per match
[calc]. If the lasers are quiet (`s` well under 1 bit), the readings repeat by themselves and the rule will cry wolf
whenever the robot sits still with a jammed motor commanded. **R11 (priority B):** FieldLab measures the noise of each
EH analog input at rest; the rule uses only channels with `s` of at least 1 bit as its heartbeat, and adds the flywheel
encoder whenever the flywheel is commanded above idle (a spinning wheel's count always changes).

### 10.4 Graceful degradation

| Pattern | Team | Verdict for Queen Bee |
|---|---|---|
| Driver-chosen fallback ladder: tag required, then no tag, then a known spot, then ignore gates | 2910 (`source-2910.md` 5.3) | Already in the borrow list there; keep it, with the level logged per shot |
| A sensor that fails to start is replaced by a fake that reads "nothing" | 1678 (`source-1678.md` 10) | Queen Bee already makes the subsystem a no-op and names the fix (ARCHITECTURE 7.1) |
| Latched emergency stop on an impossible reading | 971 (4.3) | Add (R3) |
| Zero outputs whenever not enabled; keep estimators running | 971 (4.3) | Already: nothing moves in INIT, logic still runs |
| Lower power cap while finding zero | 971 (4.3) | Already: the re-home is power-capped |
| Throttle cameras and coprocessors after 5 s disabled | 6328 ([Robot.java L362-L364](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/Robot.java#L362-L364)) | Already: keep the Limelight cool (`notes-user-frc.md` 7) |
| Catch everything, set nothing | 1678 (4.2) | Do not copy; `PhaseGuard` is better |
| Gate passes when its sensor is missing | 1678 (10.1 there) | Do not copy; R4 tests the opposite |

### 10.5 Ranking (robustness)

| Rank | Team | Why |
|---|---|---|
| 1 | 971 | Dead-man outputs, life cycle with a latched stop, reset detection, invariants in sims |
| 2 | 2910 | The fallback ladder keeps scoring when vision fails |
| 3 | 6328 | Alerts, durable logs, power throttling |
| 4 | 1678 | Fallback fakes and a never-dying loop, but fail-open gates and no safe outputs on error |

---

## 11. Rankings by area, in one table

| Area | First | Second | Third | Queen Bee today |
|---|---|---|---|---|
| IO seam and replay | 971 | 6328, 254, 2910, 3476 (AdvantageKit) | 1678 | Rank 2 shape by hand, plus exact transaction counts |
| Superstructure | 971 goal plus life cycle | 2910 wanted and current | 254 planner with commands | Goals, sub-machines, safe defaults (rank 1 shape without the life-cycle latch) |
| Constants and tunables | 6328 | 971 | 1678 | Generated config, logged tunables, hash guard (rank 1 without the merge gate) |
| Logging | 971 | 6328 | 254 | Input log with replay parity (rank 2 without periodic sync) |
| Tests | 971 | 3476 | 1678, 6328 | Planned at rank 1 depth |
| CI and review | 971 | 2910, 1678 | 1114 | Strongest CI here; no formatter; no second read |
| Robustness | 971 | 2910 | 6328 | Strong fault table; `dt` uncapped; no impossible-reading latch |

---

## 12. Recommendations for Queen Bee (ranked)

Priority A: add while the M0 and M1 skeleton is laid out (cheap now, expensive later). B: before the first floor
drive (gate D5). C: optional or waits on the user. Effort is [est].

| # | What | From | FTC form | Lands in | Effort | Priority |
|---|---|---|---|---|---|---|
| R1 | Goals posted every loop by AUTO command leaves; `TaskEndingTest` over every ending, STOP included | 3476 test, 971 goal model | `TaskExecutor` and `QbCommands` leaves; FTC STOP at the buzzer and the preselected TeleOp | ARCHITECTURE 11.1, KINETIC-PLAN 17.1, TEST-PLAN 4.14 | 3 h | A |
| R2 | `DtGuard`: cap `dt` in limiters and integrators at 0.05 s, re-seed derivatives after 0.15 s, log `LONG_GAP` | 971 filter step guard; math in 10.2 | `core/DtGuard`; drive mixer, lift profile, flywheel PIDF, turret controller, Pedro slew | ARCHITECTURE 5.1 and 7.2, LOCALIZATION 11.3, TEST-PLAN 4.3 | 3 h | A |
| R3 | `FAULT_RANGE` latch when a mechanism reads past its hard stop plus a margin | 971 ESTOP | Turret, lift, hood, visor, shovel; re-home after START only | ARCHITECTURE 7.2 and 10.4 | 3 h | A |
| R4 | `FireGateSourceLossTest`: each sensor-fed gate term refuses when its source is disconnected or stale | 1678 counterexample | Hub IMU tilt, Limelight age, Pinpoint, flywheel encoder, hood feedback, S2 | TEST-PLAN 4.8 | 2 h | A |
| R5 | `MatchDefaultsTest` in `tools/precheck` and CI | 6328 `CheckPullRequest` | Committed `DISABLE_` defaults false, debug off, guards present, `MATCH_LOCK` in event builds | TEST-PLAN 4.1 and 10.3 | 1 h | A |
| R6 | `ArchitectureTest.mutableStatics` allowlist | FTC process model; 3476 latch tests | Only `Handoff`, `QbTuning`, competition flag | TEST-PLAN 4.1 | 1 h | A |
| R7 | `fsync` every 0.25 to 0.5 s and in `stop()` on the log thread | 6328 (0.25 s), 254 (10 s) | `LogWriterThread`, `FileDescriptor.sync()` | ARCHITECTURE 15 | 1 h | B |
| R8 | Plant invariants in every sim step: stop contact speed, power caps by state, profile limits | 971 `SubsystemSimulator` | `SimWorld` plants | TEST-PLAN 6.3 | 4 h | B |
| R9 | A/B replay log with `Original/`, `Replay/`, and `Diff/` | 971 replay tool | `ReplayHarness` writes WPILOG | ARCHITECTURE 15, TEST-PLAN 5.2 | 3 h | B |
| R10 | Detector fixtures from real traces with a provenance header | 3476 fixtures | `LogSlicer` slices from M9 logs | TEST-PLAN 5.4 | 1 h per detector | B |
| R11 | Measured heartbeat channels for `EH_LOST` | Math in 10.3 | FieldLab noise card; flywheel encoder when commanded | ARCHITECTURE 7.2, FieldLab | 2 h | B |
| R12 | Formatter in `precheck` and CI | 1678, 2910, 6328, 1114 | Spotless or google-java-format task [VERIFY on the Android build] | TEST-PLAN 10 | 2 h | B |
| R13 | Event-install commits on `event-*` branches | 6328 `eventDeploy` | Gradle hook on install; user's commit style | TEST-PLAN 10 | 2 h | C, [VERIFY with the user] |
| R14 | Status record per subsystem, compared in replay | 971 status messages | `XxxStatus` beside `XxxOutputs` | ARCHITECTURE 6.1, TEST-PLAN 5.1 | 4 h | C |
| R15 | Outputs carry a mode; raw requests named `unsafe...` | 1678 `Setpoint`, 971 `unsafe_goal` | `XxxOutputs`, `Requests` | ARCHITECTURE 6.1 and 10.1 | 2 h | C |
| R16 | Second read of safety files before an install | 971 review rule, 4414 agent plus human | Initials on the D0 sign-off; agent first read | TEST-PLAN 11 | none | C, [VERIFY with the user] |
| R17 | Error Prone on pure Java code | 2910 | Unit-test compile only if needed [VERIFY] | TEST-PLAN 10 | 2 h | C |

---

## 13. Generic features Kinetic could offer

These are new relative to `kinetic-requests.md` (G1 to G30, F1 to F16); where one extends an existing item, it says so.
Each is generic: no team, robot, or game names belong in the request text.

| # | Feature | Why (source) | Shape |
|---|---|---|---|
| K1 | **OpMode life-cycle test harness** | 3476's ending tests; FTC's STOP and preselected TeleOp | A JUnit helper that runs an OpMode on fake hardware through INIT, START, loops, and STOP at random points, then asserts every motor and servo output is zero after STOP, nothing moved in INIT, and lists static fields that changed between two OpMode runs |
| K2 | **A/B log overlay** | 971's replay log; extends F3 | Open two logs, or one log with `Original/` and `Replay/` prefixes, on one timeline; plot pairs together; mark the first loop where they differ |
| K3 | **Durable recorder** | 6328's quarter-second sync | Kinetic's own recordings sync every 0.25 to 0.5 s and on stop; the file shows the last synced time, and gaps by loop index |
| K4 | **Slice-to-fixture export** | 3476's fixtures | Select a time window in a recording, export a small file plus a header (log hash, build id from F16, window, a free-text "proves" and "does not prove") |
| K5 | **Plant invariants in the sim plant kit** | 971's simulator; extends G15 | Each plant takes limits (stop contact speed, power cap per named state, peak speed and acceleration) and records violations as events the sim view highlights |
| K6 | **`dt` guards in Kinetic's controllers** | Math in 10.2 | Kinetic's PID, profile, slew, and feedforward helpers clamp `dt` and re-seed after a gap, with a "long gap" event on the loop-time graph |
| K7 | **Mechanism life-cycle state** | 971's per-mechanism machine | The mechanism API reports UNINITIALIZED, ZEROING, RUNNING, or FAULT; a reading past the configured hard stop plus a margin latches FAULT; the Mechanisms page shows it |
| K8 | **Formatter and match-defaults steps in the CI template** | 1678, 2910, 6328; extends F13 | Add a format check, and a hook where a team lists "must be false in committed code" flags, to the starter workflow |

---

## 14. Looked at and not adopted

- **Commands for TeleOp and the superstructure** (1678, 254, 6328): the bug class in 4.2; Queen Bee keeps commands only
  inside AUTO tasks, with R1.
- **971's framework itself** (AOS, message channels, Bazel, C++): far beyond what a Control Hub app needs; the ideas
  carry over in Java.
- **One trigger file for all automation** (254): hard to review; Queen Bee's goal table is easier.
- **Raising the loop watchdog to hide overruns** (2910; 6328 raises it but logs loop time): Queen Bee measures every
  loop and alerts at 40 ms.
- **Compressing logs on the hub** (6328): costs hub CPU for space the SD card does not need.
- **A 5 ms loop** (6328): impossible on a Control Hub, where one bulk read costs about 1.5 to 4 ms (ARCHITECTURE 5.7).
- **254's buffered request** (4.6) and **2910's state functions without defaults** (4.1).

---

## 15. Open items

1. [VERIFY] Whether the FTC SDK reloads OpMode classes between runs (decides how strict R6 must be).
2. [VERIFY] The communication watchdog times of the Robot Controller app and the REV hub firmware (10.1).
3. [VERIFY] The cost of `FileDescriptor.sync()` on the Control Hub's SD card (R7), with FieldLab's SD-stall card.
4. [VERIFY] Spotless and Error Prone under the Android Gradle plugin for the TeamCode module (R12, R17).
5. [VERIFY] Queen Bee's mecanum wheel diameter, used in the 10.2 example.
6. [VERIFY with the user] R13 (event branches and automatic commits) and R16 (a second read of safety files).
7. [UNVERIFIED] Whether 6328, 254, 3476, and 1114 run more CI privately than their public trees show.
8. [UNVERIFIED] 4414's code and tests (not public).

---

## 16. Sources

All read 2026-12-11 through the GitHub API (read only). Commit permalinks are used where the file was read for this
topic; the source notes in this folder carry the rest.

**971 Spartan Robotics** (Apache-2.0), commit `fce615bd7ce3134e532799449e22402f45492dcf`:
- https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/frc971/control_loops/control_loop.h
- https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/frc971/control_loops/control_loop-tmpl.h
- https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/frc971/control_loops/static_zeroing_single_dof_profiled_subsystem.h
- https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/frc971/control_loops/profiled_subsystem.h
- https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/frc971/control_loops/subsystem_simulator.h
- https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/y2024/control_loops/superstructure/superstructure.h
- https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/y2024/control_loops/superstructure/superstructure_goal.fbs
- https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/y2024/control_loops/superstructure/superstructure_lib_test.cc
- https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/y2024/control_loops/superstructure/collision_avoidance_test.cc
- https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/y2024/control_loops/superstructure/superstructure_replay.cc
- https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/README.md

**6328 Mechanical Advantage** (MIT), commit `5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3`:
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/Constants.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/Robot.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/build.gradle
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/VirtualSubsystem.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/FullSubsystem.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/LoggedTunableNumber.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/LoggedTracer.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/logging/WPILOGXZWriter.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/logging/NoFMSNT4Publisher.java
- https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/test/java/org/littletonrobotics/frc2026/RobotContainerTest.java

**3476 Code Orange** (BSD-3-Clause), commit `f531ed3194821f0013f888112e7084ee009e5f75`:
- https://github.com/FRC3476/FRC-2026-Public/blob/f531ed3194821f0013f888112e7084ee009e5f75/Rebuilt-Systemcore/src/test/java/frc/lib/subsystems/RecordingMotorIO.java
- https://github.com/FRC3476/FRC-2026-Public/blob/f531ed3194821f0013f888112e7084ee009e5f75/Rebuilt-Systemcore/src/test/java/frc/robot/subsystems/feeder/AutonomousFeederCleanupTest.java
- https://github.com/FRC3476/FRC-2026-Public/blob/f531ed3194821f0013f888112e7084ee009e5f75/Rebuilt-Systemcore/src/test/java/frc/robot/subsystems/hopper/HopperReadinessGateTest.java
- https://github.com/FRC3476/FRC-2026-Public/blob/f531ed3194821f0013f888112e7084ee009e5f75/Rebuilt-Systemcore/src/test/java/frc/robot/subsystems/shooter/HoodHomingTest.java
- https://github.com/FRC3476/FRC-2026-Public/blob/f531ed3194821f0013f888112e7084ee009e5f75/Rebuilt-Systemcore/src/test/resources/flywheel/README.md

**1678 Citrus Circuits** (no license of its own), commit `0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677`:
- https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/Robot.java

**254 Cheesy Poofs** (MIT), commit `ae1aa582b1cadb8462e6cb90718880d11a8f42b1`:
- https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/Robot.java

**2910 Jack in the Bot** (MIT; AdvantageKit files GPL-3.0), commit `921c85bf725fbd9c488eb7d557e0e065640da095`:
- https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/.github/workflows/main.yml
- https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java

**Others:**
- 1114 Simbotics (MIT): https://github.com/Simbotics/2026-Simbot-Tim/blob/b02f50832cc0ca7694798f61d41cf230edfd62b8/.github/workflows/auto-assign.yml
- 4481 Team Rembrandts (mixed): https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/.github/workflows/close-pr.yml
- FTC 8393 BrainSTEM (SDK template license): https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utils/misc/MotorCacher.java
- 4414 HighTide: https://2026.team4414.com/ and https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602 (through `source-4414-site.md`)

**License notes.** 971 (Apache-2.0), 6328, 254, 1114, and 2910's own code (MIT), and 3476 (BSD-3-Clause) allow reuse
with their notices kept; 1678 has no license of its own, 4414's site states none, and 4481's library is GPL-3.0, so
those are ideas only. Nothing in this file copies code; every pattern is described in plain words.
