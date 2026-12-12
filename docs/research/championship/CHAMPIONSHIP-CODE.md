# Championship-level FRC code: what top teams do, and what Queen Bee and Kinetic should take

Research report, written 2026-12-11, for Queen Bee (FTC, BIOBUZZ 2026-27: a turret shooter that fires foam balls on
the move with a physics solver, mecanum drive, goBILDA Pinpoint odometry, the Control Hub IMU, a Limelight 3A for
AprilTags, four wall distance sensors, an adaptive AUTO planner, full auto-score in TeleOp, Pedro Pathing, and the
Kinetic dashboard). It answers the request to research championship-level FRC team code, automation, sensor filtering
(such as Kalman filters), and automated scoring and driving practices, starting from five links: 1678's
`C2026-Public`, 4414's 2026 binder site, 4414's `FalconDashboard`, 254's `FRC-2025-Public`, and 2910's
`2026CompetitionRobot-Public`.

**How this was done.** Every repo was read on github.com and raw.githubusercontent.com. The 4414 binder and its Chief
Delphi thread were read in a browser. Nothing was cloned, downloaded, built, or run. Seven peer code bases were added
where the five links leave gaps: 6328, 971, 3476, 4481, 1114, FTC 8393, and FTC 16379. This file is the one report.
The detail behind each claim (file paths, line numbers, constants, and the long math) is in the topic and source
files listed in `README.md`. A pointer such as `[est 7.2]` means `topic-estimation.md` section 7.2. The prefixes are:
`est` estimation, `sco` auto-scoring, `drv` auto-driving, `aut` autonomous, `tools` driver tools, `arch`
architecture, `s1678`, `s254`, `s2910`, `s4414` (binder site), `s4414-23` (4414's 2023 robot, Tsunami), `sfal`
(FalconDashboard), and `peers`. The 2023 Tsunami material was added on 2026-12-12 after a summary of it was pasted into
the chat; `source-4414-2023.md` checks that summary claim by claim, and most of its software claims rest on one video.

**Marks.** [UNVERIFIED] = could not confirm in a primary source. [inferred] = a reconstruction of something a team
described but did not publish. [ANALYSIS] = my own reading or math, not stated by the source. [calc] = arithmetic done
here. [VERIFY] = check on the robot or in the FTC SDK. [TUNE] = a starting value. Quotes from any source are 15 words
or fewer. Spot-checked again for this report: 1678's fire-gate constants
([ShotVerifierConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/verification/ShotVerifierConstants.java)),
WPILib's fixed-gain formula and 1.5 s buffer
([PoseEstimator.java v2026.2.1](https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/estimator/PoseEstimator.java)),
and 2910's skew constant of -0.03
([SwerveSubsystem.java](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L65)).
A completeness pass also re-read on GitHub: 1678's collision constants (`AutoConstants.java`), heading-lock gains,
CANrange validity test, trench look-ahead, Choreo follower, and fixed 0.02 s derivative; 254's ready-to-score gate
(including its fail-open rocking check), path-frame gains, 3 s future-state expiry, 95% face hysteresis, and
auto-stow thresholds; and 2910's vision reset, fallback-ladder paddles, and hopper sensor settings.

---

## 0. The short answer: ten practices that most separate championship code

None of these is a fancy algorithm. What sets the best code apart is discipline around simple math: refusing bad
data, saying why, timing things correctly, and failing gracefully.

| # | Practice | Who does it best | Link | FTC form for Queen Bee |
|---|---|---|---|---|
| 1 | **State machines that take a goal every loop, behind an IO seam.** Each mechanism gets "what is wanted" each loop and decides on its own. No hidden latches. Hardware sits behind an interface so sim and replay can stand in. | 971 (one loop per mechanism with goal, position, output, and status records; outputs forced to zero when disabled). 2910 and 4414 run two-layer "wanted and current" machines. | [971-Robot-Code](https://github.com/frc971/971-Robot-Code); [2910 SuperStructure.java](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java) | Already the Queen Bee house style. The new step is a test over every way an AUTO task can end. |
| 2 | **A simple filter with strict, named gates.** Almost everyone runs the stock fixed-gain estimator. The difference is which camera frames get refused, and that each refusal has a name. | 254: eight per-camera gates, plus single-tag fusion that takes its heading from the gyro. 971 counts and publishes each named reason. | [254 VisionSubsystem.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/vision/VisionSubsystem.java) L217-L362 | Already in `LOCALIZATION.md` 7 and 8. Queen Bee's chi-square gate is ahead of every team read. |
| 3 | **Time matching.** Each frame is fused at the moment the camera took it, including a camera that rides a moving turret, and the same frame is never fused twice. | 6328: 2 s pose buffers, rewind and replay, and a camera pose that is a function of time. 4414 keeps a turret-angle history. | [6328 RobotState.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotState.java) L187-L246 | Build the Limelight capture time from the Control Hub stamp and the two latency getters. |
| 4 | **A named, logged "ready to score" gate.** Fire only when every condition passes, and log which one failed. | 254 `poseReadyToScore`: vision fresh (0.5 s), vision agrees with odometry (0.2 m), on the approach line (0.10 m), and not rocking (0.3 rad/s over 0.3 s). | [254 PathfindingAutoAlignCommand.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java) L266-L350 | Add `TILTED` (fail closed), `ROCKING`, and enter/exit hysteresis to `FireGate`. |
| 5 | **Pick the most error-tolerant shot offline, then tune one or two knobs on the robot.** | 4414 (2026 Championship winner): shots that land between the near and far rims, the most robust one picked, fit to polynomials, then tuned with a hood offset from slow-motion video and one speed ratio. | [Chief Delphi post 116](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/116); [binder](https://2026.team4414.com/) | Queen Bee's robust-shot search already matches this (`SHOT-PHYSICS.md` 9.4). Adopt the two-knob bring-up order. |
| 6 | **Honest shoot-on-the-move math.** Lead the shot with the ball's real ground velocity, use drift time rather than air time, check that the iteration converged, and feed the turret its rate. | 971 turret rate feedforward; 3476 fires only if the virtual target converged; 6328 uses drift time. | [971 aiming.cc](https://github.com/frc971/971-Robot-Code/blob/main/frc971/control_loops/aiming/aiming.cc); [3476 ShootingValues.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/subsystems/shooter/ShootingValues.java) | Queen Bee's vector method is exact. Every fallback path needs the drift time. |
| 7 | **One owner per drive axis, plus a slewed speed governor.** Nobody blends driver and robot continuously. The robot owns rotation, or takes over while a button is held, and only limits speed, ramping the limit. | 4481 (a turret robot): 1.7 m/s and 1 rad/s while shooting, with the limit slewed at 5 m/s per second. | [4481 SpeedManager.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/robot/src/main/java/frc/robot/util/SpeedManager.java) | A `SpeedBudget` (the lowest of named limit requests, slewed) in the TeleOp mixer. |
| 8 | **Every motion ends on "arrived, out of time, or stuck", and a block is detected as a ratio.** | 1678: actual speed under 45% of planned speed for 150 ms means a collision, then a 0.4 s back-off. FTC 8393 gives every waypoint three exits. | [1678 AutoModeBase.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoModeBase.java) L117-L183 and [AutoConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/autos/AutoConstants.java) L21-L33; [8393 AutoPidNew.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmode/autosBase/AutoPidNew.java#L266-L330) | Pinpoint speed against Pedro's planned speed, inside `MoveTask`. |
| 9 | **A fallback ladder for scoring.** When vision or localization fails, the driver steps down a level and still scores. | 2910: score with a fresh tag, then without one, then "I am at known spot X", then ignore the gates. | [2910 RobotContainer.java](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java#L262) L262-L272 | Gamepad levels under auto-score. Contact anchors serve as the known spots. |
| 10 | **Logs that actually get looked at.** Pull them with no manual steps, replay them, and turn real traces into tests. | 4414 TideLogs (a pit server pulls every log automatically); 6328 replay; 3476 test fixtures cut from real robot logs. | [binder Tide Apps](https://2026.team4414.com/#web-apps); [6328 repo](https://github.com/Mechanical-Advantage/RobotCode2026Public); [3476 repo](https://github.com/FRC3476/FRC-2026-Public) | Kinetic pulls the newest log when the OpMode stops. Queen Bee slices fixtures from logs. |

**The one-line verdict [ANALYSIS].** Queen Bee's design is already at or past every public championship code base on
the hard math: a 3-state error-state Kalman filter with a chi-square gate, a field-frame vector shot with an RK4
check, and a utility planner. What it still lacks are the **edges** the top teams polish: fail-closed gates, rocking
and tilt checks, speed governors, stuck detection, fallback ladders, signals the driver can feel, and log tooling.
Section 9 lists those changes by design file and section.

---

## 1. Who the teams are, and what their results do and do not prove

Results come from Statbotics' copy of FIRST match data, read 2026-12-11. The Blue Alliance refused automated reads
(HTTP 403). An event is called "won" only where finals data shows it. The 2023 row was read on 2026-12-12 from
FIRST's FRC Events pages and The Blue Alliance's team page [s4414-23 1].

| Team | Code read | Result that season | Source |
|---|---|---|---|
| 4414 HighTide | 2026 binder (no public code) | **2026 Championship winner** (Einstein finals with 4065 and 1323, 2-1 over 868, 2910, and 2046) | [2026cmptx_f1m3](https://www.statbotics.io/match/2026cmptx_f1m3) |
| 2910 Jack in the Bot | 2026 | **2026 Championship finalist**; Newton Division 5-0. **2025 Championship winner** | [2026cmptx_f1m1](https://www.statbotics.io/match/2026cmptx_f1m1), [team events](https://api.statbotics.io/v3/team_events?team=2910&year=2026) |
| 1678 Citrus Circuits | 2026 | Milstein Division winner (5-0); Einstein 0-2 | [team events](https://api.statbotics.io/v3/team_events?team=1678&year=2026) |
| 254 Cheesy Poofs | 2025 | Two regionals at 5-0; Milstein Division 5-3 | [team events](https://api.statbotics.io/v3/team_events?team=254&year=2025) |
| 6328 Mechanical Advantage | 2026 | Two district events at 5-0; Hopper Division 0-2 | [team events](https://api.statbotics.io/v3/team_events?team=6328&year=2026) |
| 3476, 1114, 4481 | 2026 | Each went 5-0 in the playoffs of at least one 2026 event; 1114 went 10-0 in Archimedes Division qualifications | [3476](https://api.statbotics.io/v3/team_events?team=3476&year=2026), [1114](https://api.statbotics.io/v3/team_events?team=1114&year=2026), [4481](https://api.statbotics.io/v3/team_events?team=4481&year=2026) |
| 971 Spartan Robotics | 2024 and 2025 | 2025 Galileo Division playoffs, 4-3 | [team events](https://api.statbotics.io/v3/team_events?team=971&year=2025) |
| FTC 8393 BrainSTEM | DECODE 2025-26 | The repo calls the team a state champion [UNVERIFIED beyond the repo] | `source-peers.md` 2.6 |
| 4414 HighTide (2023, Tsunami) | None: the team chose not to release 2023 code or CAD; read from a pit-tour video and its Chief Delphi thread | **2023 Championship winner** as the first pick of Hopper Division Alliance 1 (captain 1323, with 4096 and 2609); Einstein 5-0, finals 2-0 over Daly | [FRC Events 2023 CMPTX playoffs](https://frc-events.firstinspires.org/2023/CMPTX/playoffs), [FRC Events 4414 2023](https://frc-events.firstinspires.org/2023/team/4414) |

**What this proves [ANALYSIS].** These teams' code works well enough to win. It does **not** show that the code is why
they won: robots, drivers, strategy, and partners matter at least as much. Read every "teams do X" below as "teams
that did well did X". Also, the public 1678, 254, and 2910 repos are single-commit, post-season dumps, so missing
tests or tools may exist privately.

---

## 2. Architecture and code practices

### 2.1 What the teams build on

| Team | Shape | IO seam and replay | Tests in the public tree | License |
|---|---|---|---|---|
| 971 | C++ on its own event loop. Each mechanism group is one `ControlLoop` over goal, position, output, and status messages, with a strict life cycle (uninitialized, zeroing, running, emergency stop). | Every channel is logged, and any loop can be re-run against a log | 225 `*_test.cc` files | Apache-2.0 |
| 6328 | Java with WPILib commands and AdvantageKit. Subsystems split into "read before commands" and "write after commands". | AdvantageKit inputs, and a replay that writes a `_sim` log beside the original | 1 | MIT |
| 254 | Commands, plus an A* planner over measured elevator and wrist transition times ([transition_costs.txt](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/deploy/transition_costs.txt), 312 timed edges) | AdvantageKit | 0 | MIT |
| 2910 | Two-layer "wanted" and "current" state machines at the robot and in every subsystem | AdvantageKit | 0 | MIT (AdvantageKit files GPL-3.0) |
| 1678 | Singletons plus a command factory. The `Superstructure` state enum drives nothing. | Real or sim IO chosen at build time; no replay | 5 live tests | None of its own |
| 3476 | AdvantageKit-style IO with commands | Logs | 23 test classes and 11 CSV fixtures cut from real robot logs | BSD-3-Clause |
| 4414 | Fully state machines; dropped WPILib commands, saying they are easier for AI agents to reason about [s4414 6] | [UNVERIFIED] | [UNVERIFIED] | Site states none |

Sources: [arch 2] (with commit hashes and links), [971 README](https://github.com/frc971/971-Robot-Code/blob/fce615bd7ce3134e532799449e22402f45492dcf/README.md),
[2910 SuperStructure.java](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java),
[1678 Superstructure.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java).

### 2.2 The practices worth copying

1. **Goals every loop, not latched commands.** 3476 wrote a regression test for a feeder that kept running after an
   AUTO path was cancelled: the path's event command was independent of the path and left a "shooting" latch set
   [arch 4.2]. A goal that is re-posted every loop cannot outlive the task that posted it. *FTC:* the Control Hub runs
   one Java loop, so this shape fits directly. Queen Bee already does it, but its AUTO ticks Kinetic command trees, so
   it needs a test over every way a task can end, STOP included.
2. **Read, decide, write.** 6328 splits each subsystem into a read step before the logic and a write step after it.
   *FTC:* one bulk read of each hub, then the logic, then one write pass. This is already `ARCHITECTURE.md` 5.1.
3. **Measured edge costs.** 254 times every superstructure transition with a self-run routine and searches the graph
   with A* [s254 6.2]. Note that its heuristic is not admissible, so A* is not guaranteed to find the shortest route
   [s254 6.4]. *FTC:* Queen Bee's clearance map from CAD is the same idea. Timing each move once on the robot and
   saving the times would let the planner's `TimingModel` use measured numbers.
4. **Loop-time hygiene.** 2910 refreshes all sensor signals in one batch per loop, with per-signal decimation, and
   keeps debug logging behind a switch. 1678 logs per-section loop time and a garbage-collection counter every loop,
   and wraps the robot loop in try/catch so one exception does not kill the robot [s2910 3.3; s1678 9]. *FTC:* bulk
   reads plus a paced I2C schedule (`ARCHITECTURE.md` 5.5) is the FTC equivalent. Per-section timers are already a
   Kinetic request (G19).
5. **A cap on the measured loop time (`dt`).** 971's filter will not integrate a step longer than 20 ms
   [peers 3.1c]. One 0.5 s stall (an I2C or SD-card hiccup) would let an acceleration cap change the commanded speed
   by 1.61 m/s in one step, almost the drive's free speed [calc, arch 10.2]. *FTC:* cap `dt` at 0.05 s in limiters
   and integrators, and re-seed derivatives after a gap over 0.15 s.
6. **Fail closed, and test it.** 1678 treats a missing IMU as level, and 6328's `atPitchAndRollTolerance` returns true
   when no 3D rotation is available
   ([DriveCommands.java L183-L196](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java#L183-L196)).
   254's "not rocking" check takes the peak pitch and roll rate over the last 0.3 s, but uses `orElse(0.0)` when
   the window holds no samples
   ([PathfindingAutoAlignCommand.java L299-L310](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java)).
   All three checks pass when the sensor is gone. *FTC:* the hub IMU is an I2C device that can drop out, so every
   sensor-fed gate needs a test that it refuses when its source is stale.
7. **Hard-stop homing without a homing move.** Every 1 s while disabled, 1678 snaps any encoder that reads past its
   hard stop back to the stop's value [s1678 8]. *FTC:* this fits Queen Bee's "hard stops only, no homing move in
   INIT" rule. 971's version latches a fault when a mechanism reads past its stop by a margin.
8. **AI agents with tests as the check.** 4414 has agents write most features, humans review, and logs pasted in as
   context. Its tilt-compensation code was written in a single agent run, not hand-reviewed, and checked by tests
   comparing the fast solver to the slow full-rotation math
   ([post 62](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/62)). *FTC:* this
   matches how this project already works. The transferable rule is "every hot-loop shortcut has a slow reference
   test".
9. **Formatter and build checks in CI** (1678, 2910, 6328, 1114). 6328 also checks match defaults before a merge
   [arch 9]. *FTC:* a precheck that fails if a `DISABLE_` or debug flag is committed as true.

---

## 3. Sensor filtering and state estimation

### 3.1 What each team actually runs

| Team | Estimator | Vision trust (std dev of x and y) | Gates |
|---|---|---|---|
| 1678 | CTRE's built-in fusion, WPILib-style fixed gain | 0.3·d normally, 0.1·d while aiming, 0.02·d right after the bump in AUTO; heading never from vision ([CamerasConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/vision/CamerasConstants.java)) | Pitch under 5 deg only; no new-frame check |
| 254 | CTRE built-in, fixed gain; state std devs 1.0 when disabled, 0.3 when enabled | Limelight's own MegaTag1 std devs divided by a quality factor | Eight: new frame, ambiguity 0.19, area 1%, small-tag yaw, not at origin, height 0.2 m, exclusive tag, history exists |
| 2910 | **None**: vision hard-resets translation every loop a tag is seen ([SuperStructure.java L155-L167](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L155-L167); the team's own TODO there says the reset ignores latency) | n/a | A shot-burst latch stops resets while feeding |
| 4414 | WPILib `SwerveDrivePoseEstimator` ([post 107](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/107)) | [UNVERIFIED] | Inside the field, flat on the floor, not moving or turning too fast |
| 6328 | Its own code, same fixed-gain formula | 0.01·d²/n² (n = tag count); odometry 0.003 m | Off-field 0.5 m, height -0.5 to 1.0 m, ambiguity ratio 0.4 |
| 971 | 2024: a 12-state hybrid EKF with replay ([hybrid_ekf.h](https://github.com/frc971/971-Robot-Code/blob/main/frc971/control_loops/drivetrain/hybrid_ekf.h)). 2025: a 6-state Kalman filter plus a weighted-average option | Measured in bearing, range, and skew: 0.06 rad, 0.5 m, 0.3, growing with distance and speed | Named, counted reasons; yaw gate 5 deg in AUTO and 30 deg in TeleOp |
| 3476, 1114, 4481 | WPILib-style fixed gain (3476 adds a skid detector and a drift-rate meter) | 3476: steep, d⁴ for one tag; 1114: Limelight MegaTag2 std devs times 0.35; 4481: base·d, doubled for one tag | 3476 ambiguity 0.05; 1114 a numbered reject ladder (turn rate 60 deg/s, distance 5.5 m, heading 25 deg); 4481 ambiguity ratio 0.5 |
| FTC 8393 | A blend with trust 0.5, at most once every 5 s | Fixed | Only when the drive and turret have been still for 0.2 s, averaging 4 frames |
| **Queen Bee (plan)** | 3-state error-state Kalman filter on the odometry-to-field offset (`LOCALIZATION.md` 7) | From `TagSolver`'s own covariance, plus timing and backlash terms | 16 named reasons, a jump gate, and a chi-square gate |

[est 2] has the full table with links. **The pattern:** seven of the nine FRC teams above (all but 2910 and 971) use
one formula, the fixed per-axis gain of section 3.3. The differences are in the gates, the trust, and the timing.

### 3.2 The Kalman filter in plain words (one axis)

The filter keeps a best guess `x` and how unsure it is, the variance `P` (a standard deviation squared).

```
predict (every loop):   x <- x + odometry_step          P <- P + Q      (Q: how wrong odometry can be this step)
update (measurement z with variance R):
                        K = P / (P + R)                                  (gain: 0 = ignore z, 1 = jump to z)
                        x <- x + K (z - x)               P <- (1 - K) P
```

The gain is large when the filter is unsure and small when it is sure. Worked example with Queen Bee's starting
values [calc, est 3.1]: after 10 m with no tag, sigma is 47 mm. A tag fix at 2 m has a sigma of about 18 mm. The
first frame gets `K` = 0.87 (sigma drops to 17 mm), the second 0.47, the third 0.32, and by the tenth about 0.1.

### 3.3 The fixed-gain version almost every top team runs

WPILib's estimator does not track `P`. It computes one gain per axis from the odometry variance `q` and the camera
variance `r` ([PoseEstimator.java, v2026.2.1](https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/estimator/PoseEstimator.java)):

```
K = q / (q + sqrt(q * r))   =   sigma_q / (sigma_q + sigma_r)
```

**Where it comes from [ANALYSIS].** For a value that only drifts and is measured directly, the Kalman filter settles
at `P = sqrt(q r)`. Put that into `K = P / (P + r)` and you get the formula above. So the fixed gain is "the gain the
filter would reach if the noise never changed". Its weakness is that frame 1 and frame 10 get the same weight. Teams
patch this by changing sigma by phase: 1678's "0.02·d after the bump" is a hand-made version of a filter whose `P`
just grew. The estimator keeps a pose history (1.5 s by default in WPILib, 2.0 s at 6328) so it can **rewind** to the
frame's capture time, apply the correction there, and **replay** odometry up to now (6328
[RobotState.java L187-L246](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotState.java)).

*FTC:* Queen Bee's filter tracks `P` and grows it with distance driven and angle turned, so it gets this right by
itself. It applies the correction now, using the motion since capture (`H_cap`), rather than rewinding. 971's 2024
localizer does the same thing to save CPU [peers 3.1c], which is independent support for "apply now, matched to
then".

### 3.4 Complementary filters, EKF, and UKF

- **Complementary filter:** `x <- x + alpha (z - x)`, with `alpha = 1 - exp(-dt / tau)`. This is a Kalman filter told
  the noise never changes. Its steady gain matches `tau = sqrt(r / q)` [ANALYSIS, est 3.3]. FTC 11138 uses tau = 1 s.
  On Queen Bee, the hub IMU already blends gyro and accelerometer for tilt on its own chip, so no hand-written one is
  needed.
- **EKF (extended Kalman filter):** uses the slope (the Jacobian) of a curved model at the current guess. 971's 2024
  EKF has 12 states and treats the IMU's accelerations as inputs, with velocities decaying toward zero so bias cannot
  build up. 971 moved to a simpler filter in 2025.
- **UKF (unscented Kalman filter):** pushes 2n + 1 sample points through the real function. **No 2025 or 2026
  championship code read here uses one.** Queen Bee does not need one either: `TagSolver`'s Gauss-Newton solve already
  handles the hard nonlinear step, so what is left for the filter is a nearly linear 3-state problem [est 3.4].

### 3.5 Gates: the part that matters

- **Statistical (Mahalanobis) gate:** `d2 = nu^T S^-1 nu`, where `S = H P H^T + R` and `nu` is the innovation (the
  measurement minus the prediction). It measures surprise in units of the expected spread. It loosens when the robot
  is lost and tightens when it is sure. Right after a lock, the 3-sigma limit is about 75 mm. After 10 m blind it is
  about 150 mm [calc, est 3.5]. **No team read here uses it**; Queen Bee does, at the 99.7% chi-square limit.
- **Duplicate frames.** 1678 adds the latest Limelight result every loop with no "is this frame new" check. With a
  fixed gain `K`, fusing one frame `m` times leaves `(1 - K)^m` of the error. At `K` = 0.33 and a camera at half the
  loop rate, each frame is fused twice, acting like `K` = 0.55: the same noise reaches the pose about 1.7 times as
  strongly [calc, est 5.1]. *FTC:* key each frame on `LLResult.getTimestamp()`. Queen Bee's `DUPLICATE` reason
  already does this.
- **Rate gates over a window.** 254 rejects a single-tag frame if the gyro rate exceeded 5 rad/s **at any time** in
  the 0.3 s before it, not just at the frame [s254 4.4]. *FTC:* take the maximum over the exposure-plus-latency
  window (about 50 ms [est]) from Pinpoint and turret histories.
- **Tighter heading gate in AUTO.** 971 refuses a frame whose implied yaw is off by more than 5 deg in AUTO and 30 deg
  in TeleOp. In AUTO, heading is known well.
- **Exclusive tag.** While aligning, 254 accepts only estimates that include the scoring face's tag, so the pose is
  best relative to the thing being scored on [s254 4.5]. *FTC:* prefer our goal's tags while aiming. Because
  BIOBUZZ tags ride tipping CELLs, this also limits damage from a tipped cell.

### 3.6 Two ways to combine estimates without bugs

- **Single tag: range from the camera, heading from the gyro.** 254's `fuseWithGyro` takes the tag's offset as the
  camera saw it, `d = R(-theta_vision)(p_tag - p_vision)`, rotates it by the gyro heading instead,
  `p_robot = p_tag - R(theta_gyro) d`, and sets the heading sigma to 1e6 so the filter ignores it [s254 4.4]. *FTC:*
  Pinpoint fuses its own IMU heading on board at about 1.5 kHz, so "heading from the gyro" is free. This is Queen
  Bee's XY mode.
- **Inverse-variance fusion with a circular mean.** 254 first moves the older estimate to the newer time using
  odometry, then fuses per axis: `x = (x_A/var_A + x_B/var_B) / (1/var_A + 1/var_B)`. Headings are averaged as unit
  vectors weighted by `1/var` and turned back into an angle with `atan2` [s254 4.6]. 254's own pose EMA, by contrast,
  averages heading as a plain number with no wrap-around
  ([ExponentialMovingAveragePose.java L23-L28](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/util/ExponentialMovingAveragePose.java)),
  which is wrong near +/-180 deg. *FTC:* one `circularMean` helper with a wrap test, used everywhere.

### 3.7 IMU, tilt, and slip

- **Heading from the gyro, always** (254, 1678, 2910, 6328). 254 even takes the chassis turn rate from the gyro, not
  the wheels.
- **Tilt.** 6328 scales each odometry step's x and y by `t = 1 - clamp(tilt / 25 deg)`, with
  `tilt = acos(cos(pitch) cos(roll))` ([RobotState.java L133-L152](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotState.java)).
  That fixes driven swerve wheels, which spin and over-count on a bump. *FTC:* **do not copy this.** Pinpoint pods
  are unpowered dead wheels that stop turning and **under**-count when one lifts. Raise the filter's process noise
  while tilted instead, so the next tag frames pull harder [est 7.2].
- **The hub IMU is slow to read.** It is an I2C transaction outside the bulk read, and `LOCALIZATION.md` 6.4 reads it
  every 25th loop (2 to 3 Hz). That is too slow for tilt events lasting a few tenths of a second. *FTC:* on a
  Pinpoint `BUMP`, or while a ball is staged and auto-fire is armed, read the IMU every loop for 0.5 s (a "burst").
- **Slip and pushes.** 3476 fits one rigid-body motion to all four wheel velocities by least squares, drops the worst
  wheel if its residual exceeds 0.35, and flags a skid when the fitted turn rate differs from the gyro by more than
  0.5 rad/s ([SkidDetector.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Godzilla-Systemcore/src/main/java/first/lib/orangeswerve/SkidDetector.java)).
  *FTC:* mecanum has the same structure, but Queen Bee's drive encoders are not wired (a drive motor's encoder port
  carries the turret Through Bore). Compare Pinpoint's measured velocity with the drive command instead [est 9.2].
- **Drift rate.** 3476 keeps a private odometry that vision never corrects. The slope of (fused pose minus private
  odometry) over 1 s is the drift rate, switched on above 0.25 and off below 0.15. *FTC:* this maps onto Queen Bee's
  `DriftMeter` (`LOCALIZATION.md` 13.2).

### 3.8 Game-piece and range sensors

- 1678 and 2910 treat a time-of-flight sensor as a debounced boolean with a signal-strength floor (2500 and 3500).
  1678 counts a reading only when the signal strength is high enough **and** the distance is under the limit
  ([CANRangeSensorIO.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/trigger/CANRangeSensorIO.java)
  L45-L48), with a different debounce per job (0.75 s for "hopper has balls", 0.06 s for "ball in the tunnel"
  [s1678 7]). 2910 sets a 0.57 m threshold with 0.01 m of hysteresis
  ([ReBlitz.java L320-L328](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/config/ReBlitz.java#L326))
  and a 0.25 s rising-edge debounce on "hopper full" [s2910 5.4].
  *FTC:* the REV 2m sensor has no signal-strength getter, only `didTimeoutOccur()` (FTC SDK Javadoc, Hardware 10.3.0
  [est 4]). Use a timeout reason and a "stuck value" reason instead.
- 254 decides "safe to stow" from two range sensors after **subtracting 0.2 s of forward travel** from the reading
  [est 8.1]. *FTC:* clearance checks near walls should use `range - v·t_react`.
- The flywheel's speed dip is itself a ball sensor: 254's current-spike detector holds a condition for a set time
  before it counts [est 10]. *FTC:* pair the dip with the S2 break-beam edge.

### 3.9 FTC facts that close old questions

From the FTC SDK Javadoc (Hardware 10.3.0) [est 4]: `LLResult` has `getCaptureLatency()`, `getTargetingLatency()`,
`getControlHubTimeStampNanos()`, `getTimestamp()`, `getStddevMt1()`, and `getBotposeTagCount()`.
`FiducialResult` has corner and area getters and **no-crosshair** angle getters, but **no ambiguity getter**, so
254's and 6328's ambiguity gates do not port. `GoBildaPinpointDriver.setYawScalar` exists, and its doc says tuning it
should rarely be needed. Recommended capture time [ANALYSIS]:

```
t_cap = getControlHubTimeStampNanos() - (getCaptureLatency() + getTargetingLatency()) * 1e6   [VERIFY clock base]
```

### 3.10 Velocity filtering, and the delay it adds

1678 smooths the chassis velocity with a 5-sample moving average before its shot look-ahead and heading lock use it,
and takes acceleration as a difference of those averages divided by a **fixed** 0.02 s, not the measured loop time
([Drive.java L51-L69 and L161-L167](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/Drive.java);
[LinearFilterDerivativeTracker.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/util/tracker/LinearFilterDerivativeTracker.java))
[s1678 5.4].

- **Every smoothing filter makes the number late [ANALYSIS].** An N-sample moving average reports the value from
  `(N - 1) / 2` samples ago: 2 samples, or 40 ms, at 1678's 20 ms loop. A one-pole low-pass with time constant `tau`
  lags a steady ramp by `tau`. A late velocity aims the shot where the robot was, not where it is.
- **A fixed `dt` is wrong on a Control Hub [calc].** FTC loops vary from about 5 to 30 ms. Dividing a 5 ms change by
  0.02 s reports a quarter of the true acceleration; a 30 ms change reads 1.5 times too high.
- *FTC:* Pinpoint reports velocity directly, so nothing needs to be differentiated from pose. `LOCALIZATION.md` 6.3
  already low-passes velocity with `VEL_TAU_S` = 0.03 s, but the delay table in `SHOT-PHYSICS.md` 10.2 lists the
  Pinpoint velocity as "fresh". While the robot accelerates at 2 m/s^2, a 30 ms lag is 0.06 m/s of velocity error,
  which over about 0.8 s of drift moves the ball about 5 cm [calc], the same size as the drift-time error in
  section 4.2. The cheap fix: add `VEL_TAU_S` to the latency over which the solver already projects acceleration
  (`notes-user-frc.md` 4.1), and divide every derivative by the measured `dt` (takeaways S16 and A1).

### 3.11 A turret camera with no turret absolute encoder (4414)

4414 ran one Limelight on its **turret** with MegaTag1 (pose from the tags alone), plus two USB cameras on an Orange
Pi as a backup. It tried MegaTag2 and gyro-assisted hybrids and found small gains compared with a well-placed camera
pointed at what matters ([post 107](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/107)).
It has **no absolute encoder** on the turret and zeroes it by eye. Because the camera rides the turret and tag
estimates also update the gyro zero, a turret zero error becomes a small heading offset, and the shooter, on the same
turret, still points at the goal. The team calls this a hot take, not best practice [s4414 4.3; post 107 and its
replies]. Two Orange Pi USB ports also died at Championship, likely from static discharge [s4414 4.1].

*FTC:* Queen Bee's turret Limelight 3A is the same layout, and `LOCALIZATION.md` 8.9 already says the turret zero
error cancels in the aim. What this adds is evidence for the existing choice of tag geometry over a fancier solve
(camera placement beat the MegaTag2 variants), and a reason to keep the wall sensors as the backup when the one
camera fails. Queen Bee keeps its turret Through Bore and its stricter heading rule (heading from tags only with
widely spaced tags), because Pinpoint's heading is better than a turret-skewed one.

### 3.12 Several cameras: pick one, or fuse them (4414, 2023)

4414's 2023 Championship robot carried **three Limelights** for AprilTags (thread post 143), which a student said
covered almost 180 deg. The stated goal was to keep tags in view to the end of an automatic drive to the scoring
grid; no source says how well that worked. When more than one camera saw tags, the robot trusted the **one camera
with the largest target area** (`ta`, the tags' share of the image). This comes from one pit-tour video, in
auto-captions read once with no text kept; the thread confirms the three cameras, but its question about how they
were combined (post 253) was never answered [s4414-23 1, rows 7 to 10]. Nothing says how the chosen pose was then
used (estimator, trust, or gates) [UNVERIFIED].

**How it compares [ANALYSIS].** Largest `ta` is a cheap stand-in for "closest, most tags", and using one camera at a
time avoids mixing two cameras that disagree. It is weaker than the methods earlier in this section:

| Method | Who | What it gives up |
|---|---|---|
| One camera by largest `ta` | 4414 (2023) | The other cameras' frames; a step in the pose whenever the chosen camera changes; `ta` ignores viewing angle, tag spread, and latency |
| Every camera's frame into the estimator, each with its own trust | 6328 (d²/n²), 1678 (by phase), 1114 | Little, if each frame is time-matched and gated |
| Per-camera gates, then inverse-variance fusion with a circular mean | 254 (3.6) | Both estimates must first be moved to one time |
| Named, counted reject reasons; trust in bearing, range, and skew | 971 | More code |
| A Kalman update per frame with its own `R` and a chi-square gate | Queen Bee's plan (`LOCALIZATION.md` 7) | Nothing new; it already takes any number of sources |

Two numbers [calc]. Fusing two independent estimates of equal quality leaves 1/sqrt(2) = 0.71 times the error of
either, so picking one camera gives up about 29% of the accuracy when both see tags well (less when their errors
share a cause, such as tag-map error). And if each camera's mounting error is 10 mm, independent, switching from one
camera to the other moves the pose by about 14 mm RMS (sqrt(2) x 10 mm) in a single frame: the kind of jump that
upsets a shot or a path follower. A fused or filtered pose moves gradually instead.

*FTC:* Queen Bee has one tag camera, the turret Limelight 3A. The front webcam is for balls and runs only while
collecting (`ARCHITECTURE.md` 5.7). If a second tag camera is ever added, each camera's frames go to the estimator as
separate measurements, each with its own capture time, `TagSolver` sigma, camera chain, and reject counters. Choose
one camera per loop only if hub CPU forces it, and then by `TagSolver`'s predicted sigma with hysteresis, not by `ta`
(takeaway L14).

---

## 4. Automated scoring: aim, shoot on the move, and fire gates

### 4.1 Aiming

| Team | Points with | Controller |
|---|---|---|
| 1678 | The whole chassis | A trapezoid profile on heading (about 11 rad/s and 50 rad/s^2), kP 5.0 (5.5 on the second robot), plus a feedforward on profile velocity that **fades linearly to zero** as the turn completes; tolerance 0.5 deg (gains and tolerance in [DynamicShootingPlannerConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/driveplanner/DynamicShootingPlannerConstants.java) L21-L38; the profiled request in [DriveConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/DriveConstants.java)) |
| 6328 | Chassis, plus a hood-rate feedforward | PD (8, 0.5) plus a heading-rate feedforward. The robot turns about the **launcher**, not its center, for small errors ([DriveCommands.java L270-L310](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java)) |
| 971 | Turret | Bearing-rate feedforward and anti-wrap with a 0.15 rad buffer ([aiming.cc](https://github.com/frc971/971-Robot-Code/blob/main/frc971/control_loops/aiming/aiming.cc)) |
| 4481 | Turret | Analytic turret rate including the lead, and `kV w + kA a + kS tanh(150 err)` ([ShotManager.java](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/main/robot/src/main/java/frc/robot/util/ShotManager.java)) |
| 1114 | Chassis | Aim, then lock and **widen** the tolerance so the lock does not unlock itself ([DriveAimDrive.java](https://github.com/Simbotics/2026-Simbot-Tim/blob/main/src/main/java/frc/robot/commands/drive/DriveAimDrive.java)) |

**The math.**

- *Bearing-rate feedforward (971, 4481).* With `D` = target minus launcher and launcher velocity `v`, the bearing
  `phi = atan2(D_y, D_x)` changes at `phi_dot = (D_y v_x - D_x v_y) / |D|^2`. The turret must turn at
  `phi_dot - omega_robot`. Use the **turret point's** velocity, `v_turret = v + omega x r_turret`, which in components
  is `(v_x - omega r_y, v_y + omega r_x)` [peers 3.2b].
- *Fading feedforward (1678).* `omega = kP e + c v_profile (1 - progress)`. The feedforward makes the start fast, and
  the fade stops it pushing at the goal, the usual cause of overshoot.
- *Smooth static push (4481).* `kS tanh(k e)` acts like `kS sign(e)` for big errors but is smooth near zero, so a
  servo with a dead band does not chatter.

*FTC:* Queen Bee's turret runs on continuous servos with a Through Bore encoder. Add `kS tanh(k e)` to its PIDF
(start with k near 85 per rad, so the push reaches 90% at 1 deg [TUNE]). Lead the hood Axon by its lag:
`hood_target + hood_rate x tau_servo`. Use the 1678 fading profile for target flips over 90 deg. Skip 6328's
turn-about-the-launcher trick for aiming: a turret makes chassis heading irrelevant to aim.

### 4.2 Shoot on the move, ranked

| Rank | Method | Teams | Verdict for Queen Bee |
|---|---|---|---|
| 1 | Field-frame vector subtraction from the predicted release point (solve the still-robot shot, then subtract the launcher's velocity) | Queen Bee (plus an RK4 check), 4481, FTC 8393 ([ShootingMath.java](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1/blob/936411d5043e508eb2eaef468d0c0a40339ce1da/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/ShootingMath.java)) | Keep. Exact with drag, because air does not move with the robot. |
| 2 | Iterated virtual target with drift time, damped, and "converged or refuse" | 6328 ([LaunchCalculator.java L254-L366](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/LaunchCalculator.java)), 3476, 971 | Test oracle and fallback |
| 3 | Offline robust map over (distance, radial speed); turret cancels sideways speed | 4414 [inferred details] | Independent check |
| 4 | One-pass lead from the current distance | 1678 ([MotionCompensatedShootingPlanner.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/shootingplanner/MotionCompensatedShootingPlanner.java)) | Do not use |
| 5 | Stop to shoot | 2910 (feeds only under 0.15 m/s) | The lowest ladder level |

**The math worth knowing.**

1. *Why one pass is not enough.* 1678 aims from `L = P + v T(d0)` using the air time at the **current** distance. If
   the robot closes at radial speed `v_r`, the distance changes by about `v_r T` during the flight, so the lead is off
   by about `v T'(d) v_r T`. 1678's own example: 1 m/s straight at the hub gives about 0.14 m of lead error [s1678 4.3].
2. *When iteration converges.* Repeating `d_{k+1} = |target - (P + v T(d_k))|` shrinks the error by about `v_r / u`
   per pass, where `u` is the ball's horizontal ground speed [calc]. So it converges only when the robot's radial speed
   is below the ball's horizontal speed. Oblarg's "shot speed at least twice robot speed" rule
   ([Chief Delphi](https://www.chiefdelphi.com/t/a-note-on-optimal-driving-for-shoot-on-the-move/512979)) is a safer
   margin. 3476 damps the update (keep 20% of the old point), stops under 0.1 m, and **fires only if it converged**.
   6328 runs 20 fixed passes and never checks [ANALYSIS, sco 2.2].
3. *Drift time, not air time.* With linear drag rate `k`, a sideways velocity `u` moves the ball
   `u (1 - e^(-kT)) / k`, less than `u T`. 6328 uses k = 0.375 1/s. For Queen Bee's POLLEN at the 140 in shot, an RK4
   run with quadratic drag gives a ratio of **0.897**, equal to linear k of about 0.25 1/s. A table-plus-lead fallback
   using `v T` would lead 11% too far: 4.5 cm at 0.5 m/s [calc, sco 2.2].
4. *Which velocity.* 6328 leads with the **commanded** velocity (no noise, but ahead of the real motion). Everyone
   else uses measured velocity. *FTC:* blend `v = w v_cmd + (1 - w) v_meas`, starting with w = 0 in TeleOp and 0.5
   in AUTO (Pedro's target velocity) [TUNE], and let logged data choose w.
5. *Dead zone.* Below 0.09 m/s, 1678 ignores velocity so noise at rest does not wobble the aim. *FTC:* zero the lead
   when `|v|` is under 3 sigma of Pinpoint's velocity noise at rest.

**The 4414 method [inferred, s4414 3.1].** For each (distance, radial speed), simulate shots from the near rim to the
far rim, giving a band in (launch angle, exit speed). Pick the point whose largest tolerance diamond,
`|dv|/(k sigma_s) + |dtheta|/(k sigma_theta) <= 1`, still fits inside the band (biggest k wins). The Shot Calculator
screenshot is headed "Tolerance Region (Rhombus)". Then fit
`theta(d, v_r) = a0 + a1 d + a2 v_r + a3 d^2 + a4 d v_r + a5 v_r^2` (the same form for speed), and let the turret
cancel sideways speed: `delta_psi = atan2(-v_t, h)`. The tolerances in the binder images (exit speed +/-0.31 m/s on
8.2 m/s, angle at least 6 deg) say **exit speed decides makes, not hood angle** [calc]. Queen Bee's sensitivity
table reaches the same conclusion (`SHOT-PHYSICS.md` 4.3). The Orbit 1690 talk that 4414 names as its base could not
be reviewed, so the selection rule and turret math here are reconstructions.

**Tilt compensation (4414, [post 62](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/62)).**
Above 2 deg of tilt, rotate the desired launch direction into the tilted body frame:
`d = (cos theta cos psi, cos theta sin psi, sin theta)`, `b = R^T d` with `R = Ry(pitch) Rx(roll)`, then
`psi' = atan2(b_y, b_x)` and `theta' = atan2(b_z, sqrt(b_x^2 + b_y^2))` [inferred form]. *FTC:* low priority on a
flat field. Log tilt at every release first, and build this only if tilt is often over 1 deg.

### 4.3 Fire gates

| Condition | 1678 | 6328 | 2910 | 254 (placing) | Queen Bee |
|---|---|---|---|---|---|
| Aim | 1.3 deg hub, 4 deg ferry | 10 deg chassis yaw | 4 deg | 6 deg, 0.10 m cross-track | Turret 1.0 deg; P(make) |
| Flywheel | Within 80 rpm | Hub shot: the **ramped setpoint** within 2 rad/s | Within 3000 rpm (effectively off) | n/a | Observer within 2%; P(make) |
| Hood | 0.5 deg | `atGoal()` | 3 deg | n/a | 0.8 deg |
| Robot speed | At most 1.0 m/s | Capped by a driver governor | 0.15 m/s | 0.3 m/s sideways, 0.3 rad/s | Ladder limits |
| Tilt | 5 deg, **fails open** | 5 deg, **fails open** | None | **Rate** under 0.3 rad/s over 0.3 s; an empty history counts as 0, so it **fails open** too | None yet |
| Debounce | Falling edge 40 ms | Falling edge 100 ms | None | None | 2 loops rising |
| Override | 0.45 s helper (unused) | One switch that bypasses the whole gate | 4-level ladder | Skipped in AUTO | MANUAL mode |

Sources: [ShotVerifierConstants.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/shooting/verification/ShotVerifierConstants.java),
[6328 RobotContainer.java L641-L711](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotContainer.java),
[6328 Flywheel.java L217](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/flywheel/Flywheel.java),
[2910 SuperStructure.java L561-L589](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L561-L589),
[s254 5.3].

**Lessons.**

- **Strictness follows the game.** REBUILT rewarded volume, and 2910 fed early with loose gates. BIOBUZZ holds at
  most 4 balls and scores by tipping a CELL, so each ball matters more. Queen Bee's probabilistic P(make) gate, plus
  named hard reasons, is the right call [sco 2.3].
- **Debounce the falling edge** so a volley does not stutter on a one-loop flicker (1678: 40 ms; 6328: 100 ms). Use
  **enter/exit hysteresis** (1114 widens its tolerance once locked): arm at P(make) 0.80, keep firing above 0.75.
- **Gate on the measured wheel, never the setpoint.** 6328's hub-shot check compares the ramped setpoint to the goal,
  so it reports "at speed" when the profile ends, not when the wheel gets there [ANALYSIS]. That may be fine with a
  fast FRC motor loop. It is not fine with one goBILDA 5203 and a low-count encoder.
- **Each override clears exactly one reason.** 6328's "no tilt check" switch sits after an `||` that covers the whole
  condition, so it bypasses hood, flywheel, aim, and tilt together [ANALYSIS; whether intended is UNVERIFIED].
- **Test the condition, not the comment.** 6328's operator rumble has a comment about inactive-hub launches, but the
  trigger never checks hub state, so it buzzes on every hub shot that reaches tolerance (L683-L692).

### 4.4 Feeding several balls, and the flywheel between them

- **1678 overrun:** when the tunnel is pre-loaded, the flywheel is commanded 16.7% above target at the start of a
  volley, ramped to zero over 0.25 s. The flywheel never brakes, and idles at 2100 rpm [s1678 4.8]. *FTC [calc,
  sco 4.2]:* Queen Bee's wheel recovers in about 0.05 to 0.13 s at 12 V, while its gate crank needs about 0.35 s per
  ball, so the overrun only helps if feeding ever outpaces recovery. Do not copy it now.
- **6328 recovery boost and battery budget:** below the setpoint on long shots, the flywheel adds a doubled
  feedforward, and spin-up is limited by a battery power budget
  ([Flywheel.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/flywheel/Flywheel.java)).
  *FTC:* full power after each S2 edge until within 1% is cheap and useful.
- **Agitation:** 4414's dye-rotor indexer turns slowly backward all the time to stir balls, and stops stirring while
  firing [s4414 5.5]. 1678 pulses an "agitate" late in a burst. *FTC:* a short counter-rotation of the indexer while
  holding, never during a feed.
- **Freeze the pose during a burst:** 2910 stops vision resets while feeding, so the aim point does not jump between
  balls ([L591](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L591)).
  *FTC:* hold the shot solver's view of the offset during the feed window. The filter keeps updating underneath.

### 4.5 Turning misses into better shots

- **No team closes the loop automatically during a match.** The best practice is (a) one or two physical knobs
  (4414: a hood offset from slow-motion video, then one speed ratio; ball wear is fixed by nudging the ratio), (b) a
  driver trim (1678: 10 rpm per press on the operator pad; 2910: two dashboard sliders from -10% to +50%), and (c) a
  **sensorized practice goal**: 6328's `HubCounter` counts made balls and logs them beside the shot data
  ([HubCounter.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/hubcounter/HubCounter.java)).
- *FTC:* a laptop trim is practice-only under R704, so any match trim must come from the gamepad. A break-beam board
  on a practice CELL, read into Kinetic, can auto-label every logged shot as a make or a miss.

### 4.6 Mechanism automation around the shot

Automated scoring is more than aiming. The top robots also stage pieces, choose targets, stow, and duck on their own.

- **Auto-stow only when it is safe (254).** After a score, the robot stows by itself only when three things hold: both
  front range sensors read more than 0.43 m **after subtracting 0.2 s of forward travel**; the pose predicted 0.2 s
  ahead is outside the reef; and the robot has been level (pitch and roll under 10 deg) for 0.5 s. Each auto-stow
  has a 3 s timeout
  ([ModalSuperstructureTriggers.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/superstructure/ModalSuperstructureTriggers.java)
  L578-L663) [s254 5.4]. *FTC:* the same "safe to move" rule fits Queen Bee's lift and intake moves near a wall, using
  the wall sensor that faces the motion (takeaway L10 already carries `range - v·t_react`).
- **Remember an early request (254).** If the driver asks to score before the robot holds a piece, the request is
  stored as a "future desired state" and applied when the piece arrives, unless 3 s pass first
  ([SuperstructureStateMachine.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/subsystems/superstructure/SuperstructureStateMachine.java)
  `getFutureDesiredState`) [s254 6.3]. This removes "I pressed it too early and nothing happened". *FTC
  [ANALYSIS]:* Queen Bee's default AUTO_SCORE mode fires by itself, so this matters for the other requests (a dock, a
  lift move, a mode change) whose precondition is not met yet. Keep each one for a short window, then drop it with a
  rumble (takeaway D10).
- **Choose the target from where the robot will be, with hysteresis (254).** The reef face is picked from the pose
  predicted 0 to 1 s ahead (more look-ahead when farther away), and the choice only changes when the new face is
  closer than 95% of the current one's distance (same file, L461-L517) [s254 5.5]. *FTC:* this is takeaway P7, and it
  applies to TeleOp goal choice too.
- **Geometry clamps run during a shot, from a look-ahead pose (1678).** While shooting, a repeating command stows the
  hood whenever the pose is inside the trench and restores the solver's angle outside it. A separate "nearing the
  trench" flag uses the look-ahead pose, a distance limit, and a check that the velocity points toward the trench
  ([Superstructure.java L202-L221 and L1068-L1071](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/superstructure/Superstructure.java))
  [s1678 4.9: 1.5 m and 0.1 s ahead]. *FTC:* Queen Bee's CAD clearance map (`notes-user-frc.md` 5) should check
  the pose about 0.1 s ahead in the direction of travel, so a lift or hood move starts before the robot arrives
  (takeaway O5).
- **Stage the next piece without being asked (1678, 2910).** 1678 runs its tunnel slowly whenever the hopper sensor
  sees balls and the tunnel sensor is clear, until the tunnel trips [s1678 7]. 2910 runs its hopper at 7% to stage a
  ball when the hopper is full and the feeder is clear, and at full power when shooting
  ([HopperSubsystem.java L38 and L90](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/hopper/HopperSubsystem.java));
  while shooting, its intake arm also folds to 10 deg with rollers at 15% to push balls toward the feeder [s2910 5.4].
  *FTC:* the pattern is "stage slowly, feed fast, and debounce the 'full' signal on the rising edge only". Queen Bee's
  `IndexMachine` with S2 as the count authority (`PORT-MAP.md`) is the place for it.
- **Know what is held from sensors, not cameras (4414, 2023).** Tsunami did no camera object detection at
  Championship. A cone and cube sensor on the arm and another sensor in the intake told the robot what it held
  (video 8:42 to 8:59). The paste's further claim, that these sensors **automated the handoff between intakes and the
  stow after scoring**, is [UNVERIFIED]: no source read describes that logic [s4414-23 1, row 14]. The control
  style comes from later posts by the team's mentor: by late 2023 its position systems ran on a motion profile (CTRE
  Motion Magic Voltage; said in Nov 2023 about the intake of its second robot, 4414B), the elevator was zeroed at the
  bottom at match start with setpoints clamped to its travel (Oct 2024), and the team credits near-zero tuning to
  light, stiff, low-backlash mechanisms rather than to clever gains (posts 222 and 259). Tsunami's elevator and arm
  pivot each had two Falcons (post 91), so "one Falcon per mechanism" does not describe it. *FTC:* Queen Bee
  already counts balls with S2 and types them with S1, and `AimMachine` stows when nothing is held
  (`ARCHITECTURE.md` 10.2). What is worth adding is an explicit "release confirmed" event (an S2 edge plus a wheel
  dip in one window) as the only trigger for post-volley moves, with 254's "safe to move" check before any stow near a
  wall (takeaway A10). 4414's zero is a known start position with no limit switch, and its clamp keeps setpoints
  inside the travel; Queen Bee's hard-stop rule and takeaway A2's range fault do the same jobs.

---

## 5. Automated driving: assists, auto-align, and on-the-fly paths

### 5.1 How the driver and the robot share control

Every team read either gives each axis one owner (the robot owns rotation while the driver owns translation: 1678,
6328, 2910, 1114, 4481) or hands the whole drive to the robot while a button is held (254's align, 2910's
drive-to-point). The only "blend" is a **speed limit** [drv 1, 8]. *FTC:* same on mecanum: axis ownership, held
takeovers, and one governor.

### 5.2 Stick shaping

```
m  = min(|s|, 1)                                       (s = left stick vector)
m' = 0 if m <= d,  else (m - d) / (1 - d)              (radial deadband, rescaled)
v  = v_max * m'^2 * s / |s|                            (square the magnitude, keep the direction)
```

A per-axis deadband snaps slight diagonals to a pure axis. A radial one does not (6328, 2910; 2910's deadband is 0.1).
1114 squares the turn and scales it by 0.9. *FTC:* a deadband of 0.05 to 0.08 [TUNE], in one pure `StickShaper`
function with tests.

### 5.3 Heading hold with a latch (254)

254 counts the driver as "turning" while the stick is past 0.05, or for 0.25 s after release while the yaw rate is
over 10 deg/s. Only then does it capture the heading and hold it with P = 5.0
([DriveMaintainingHeadingCommand.java L85-L107](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/DriveMaintainingHeadingCommand.java#L59-L164)).
Without the latch, the robot snaps back against its own coasting turn. *FTC:* mecanum drifts in heading, so hold on
the Pinpoint heading with this latch, as an INIT on/off setting.

### 5.4 Skew compensation (2910) and rotating about the shooter (6328, 4481)

- When a holonomic robot translates while spinning, the path bends toward the spin. 2910 rotates the field-frame
  command by `k omega` with k = -0.03 s before converting to the robot frame
  ([SwerveSubsystem.java L65](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L65)).
  6328 uses WPILib's `discretize`, which is close to rotating by `-omega dt / 2`. At 3 rad/s with 30 ms of
  uncorrected delay, travel bends 5.2 deg, about 3.5 in per meter [calc]. *FTC:* the same one-line fix before the
  mecanum mix. Fit `tau` by spinning at a fixed rate while driving straight, then `tau = phi / omega`.
- To make a point at offset `r` move at `v_P` while turning at `omega`, command the center with
  `v_center = (v_Px + omega r_y, v_Py - omega r_x)` [drv 5.2]. 4481 rotates about the turret while a shot is
  requested; 6328 slides the rotation point from the launcher to the center as heading error grows from 15 to 30 deg.
  *FTC:* rotating about the turret axis while armed means a chassis turn does not move the turret, so the solver sees
  only translation. Cap `omega` while armed.

### 5.5 Speed, acceleration, and tip limits

- **Governors.** 4481 drops to 1.7 m/s and 1 rad/s while shooting, slewed at 5 m/s per second, so the driver feels a
  ramp, not a wall. 6328 caps speed so the bearing to the hub cannot swing too far during the flight (about 1.28 m/s
  driving across the hub at 3 m, 2.73 m/s straight at it [calc, drv 6.3]). 2910 scales translation by 0.3 while
  passing.
- **Tip limits form a box, not a circle.** With the center of gravity (CG) at height `h` and horizontal distances `b`
  to each wheel line, the robot tips when `a_x > g b_rear / h` (accelerating forward), `|a_x| > g b_front / h`
  (braking), `a_y > g b_right / h` (accelerating left loads the right wheels), and `-a_y > g b_left / h` [drv 6.2].
  254's "0.8 forward, 0.4 sideways, tighter with the elevator up" is a hand-tuned version of this box. *FTC:*
  Queen Bee's single acceleration caps should become four per lift band, from CAD mass properties, with a JUnit
  known-answer case so a swapped side fails the build.

### 5.6 Drive-to-pose: the recipe five teams converge on

254 ([AutoAlignToPoseCommand.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/commands/AutoAlignToPoseCommand.java)),
6328 ([DriveToPose.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveToPose.java)),
1678 ([PIDToPoseCommand.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/commands/PIDToPoseCommand.java)),
and 2910 ([L432-L480](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L432-L480))
share one shape [drv 7]:

1. A 1-D motion profile on the **distance** to the goal, so the robot drives a straight line.
2. Seeded with the current approach speed, so there is no lurch.
3. A feedforward that fades out in the last few centimeters.
4. A separate heading controller.
5. "Done" only after staying in tolerance for a short time (1678's settle window).
6. Extras: a static-friction floor (2910) and a drive-holds-until-the-mechanism-is-done handshake (1678).

*FTC:* this is Queen Bee's `DriveToPose` for short final approaches, outside Pedro.

### 5.7 On-the-fly paths and staging (254)

254 pathfinds with AD* on a background thread to a **stitch point** 1.0 m outside the scoring face, then follows a
short join path straight in. The mechanism's staging starts where the remaining distance equals
`0.7 v_max t_stage`. Until the ready gate passes, the join path is capped at 0.001 m/s, so the robot waits just
outside the target, then drives in [s254 5.2]. *FTC:* spin the flywheel and pre-aim the turret by time-to-arrival,
and hold at a stitch point until ready. Queen Bee already rejects grid AD* on the Control Hub
(`notes-practice-autos.md` 2.2). **FalconLibrary's path finder** shows a trap: it collision-checks the graph but not
the smoothed spline, so the spline can cut a corner the graph avoided [sfal 3.3]. Always check the final curve with
the real footprint.

### 5.8 Collisions and defense

1678's AUTO detector: actual speed at or below 45% of planned for 150 ms, mid-path only, then back off 0.4 s and
drive to the path's end. Defense handling in FRC code is a wheel lock (X or O shape), which mecanum cannot do; the
FTC form is an active position hold with a time cap [drv 10].

### 5.9 Path following: correct sideways error harder

- **Errors in the path's own frame (254).** 254 changed PathPlanner's holonomic controller to rotate the target and
  the robot by minus the path's heading, then correct the **along-track** error with P = 3.0 and the
  **cross-track** error with P = 6.0, before rotating back
  ([PPHolonomicDriveController.java L100-L157](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/lib/pathplanner/controllers/PPHolonomicDriveController.java);
  gains in [Constants.java L257-L260](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/Constants.java)).
  The reason [s254 8.1]: running a little behind costs time, but drifting sideways hits things and misses scores,
  so sideways error gets twice the gain. Plain x and y controllers cannot do that.
- **One controller on the error's length (1678).** 1678's Choreo follower adds to the path's own velocity a
  correction along the error vector, from one PID on the error's length (kP 6.0), and switches it off inside 0.5 in
  so the robot does not buzz at rest. Heading gets its own PID (kP 4.0)
  ([DriveConstants.java L66-L80 and L309+](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/drive/DriveConstants.java))
  [s1678 6.1]. The gain is the same in every direction. Guard the division by the error's length at zero.
- **Live replanning rules (254).** Plan from the pose predicted 30 ms ahead with the current speed; take a new path
  whenever one is ready **except within 0.5 m of the goal**; trim the new path to where the robot already is; count
  it done when time is up and the robot is within 0.2 m, with 0.25 s of grace; and command zero speed at the end only
  if the path is meant to stop, so it can hand off to an align routine without a jerk [s254 8.2]. Each leg also
  carries its own speed and acceleration fractions (for example 0.7 of both for floor pickups) [s254 7.2].
- *FTC:* Pedro Pathing already corrects toward the closest point on the path with separate translational, heading,
  and drive terms, so there is nothing to replace. What transfers is (a) **logging**: record along-track and
  cross-track error every loop on every Pedro path, because cross-track error is the number that predicts a wall hit
  or a missed shot spot (takeaway P10, Kinetic K4); (b) the "no new plan in the last stretch" rule for any replan in
  `AUTO-PLANNER.md` (about 20 in on an FTC field [est]); and (c) the 1678 shape for Queen Bee's own short assists
  outside Pedro (park, dock, re-anchor pushes).

### 5.10 On-the-fly paths to a picked target (4414, 2023)

Confirmed: Tsunami generated trajectories on the fly (the pit-tour video's description, in the video maker's
words). Claimed by the pasted
summary, and not confirmed by any source that could be read [UNVERIFIED]: each of 27 operator buttons returned one
scoring node's field pose; the trajectory started from the robot's current velocity and heading; and picking a node
also ran the elevator to low, mid, or high and scored. 4414 named no path library and kept its drive code private
[s4414-23 1, rows 11 to 13].

The idea has the same shape as 254's (5.7 and 5.9), so the lessons stand whether or not 4414's details are right
[ANALYSIS]:

1. **Plan from where the robot will be when the path is ready.** 254 plans from the pose predicted 30 ms ahead, then
   trims the new path to where the robot actually is.
2. **Leave in the direction the robot is already moving.** For a cubic Bezier `P0, P1, P2, P3` traveled in time `T`,
   the starting velocity is `3 (P1 - P0) / T`, so `P1 = P0 + v T / 3` makes the path start along the current velocity
   `v` with no lurch [calc]. At 1 m/s on a 1.5 s leg, `P1` sits 0.5 m ahead along `v`. Cap the handle at about a third
   of the leg's straight-line length, and point it at the goal instead when the robot is nearly still. (Pedro drives
   along a curve at its own speed, so this fixes the start direction and early bend, not the exact speed.)
3. **One goal moves the drive and the mechanism together**, with the mechanism staged by time to arrival (254, 5.7),
   so the lift or flywheel is ready when the robot gets there.

*FTC:* Queen Bee's `DriveToPose` already seeds its profile with the measured speed (`PORT-MAP.md` 8.2 step 2), and
RT and LT already run combined drive and mechanism sequences. The gap is the Pedro road in front of `DriveToPose`.
`KineticPathfinder.find` takes a start pose and heading but no start velocity (`AUTO-PLANNER.md` 10.2), and it runs
on a worker thread, with a target of 150 ms at p99 for an AUTO re-plan. So a road planned while the robot moves can start from a stale pose, and at
an angle to the robot's motion. Plan from the pose predicted one deadline ahead, and set the first handle from the
measured velocity (takeaways D12 and K17).

---

## 6. Autonomous

- **Structure.** The most adaptive public FRC autos are branching scripts with a few live choices. 6328 (2026)
  repeats an intake-and-shoot cycle until time runs out and returns to the closest shot spot
  ([AutoCommands.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoCommands.java)).
  254 (2025) runs an **interpreter**: the driver types a scoring sequence as a short string, and a repeating "next
  action" command plays it, retries a dropped piece, and skips ahead after 12 s
  ([PathfindingAuto.java](https://github.com/Team254/FRC-2025-Public/blob/main/src/main/java/com/team254/frc2025/auto/PathfindingAuto.java)).
  4414 and 2910 use one deterministic state machine of drive-to-point goals. **No team has a planner like Queen Bee's
  Mode 1** [aut 0]. Borrow the reflexes, not the decision layer.
- **One auto that works with any partner.** 4414 says shooting time and end position mattered more than pickup
  count, and watched top events to find where balls pile up [s4414 5.3].
- **Geometry, not time.** 6328 ends legs when the robot crosses a field line, with half the robot's length as
  margin (`xCrossed`, [L1119-L1180](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoCommands.java#L1119-L1180)).
  1678 drives over the bump until the IMU pitch says "going down", then "flat", then until fresh vision is seen
  [s1678 6.4].
- **Recovery reflexes.** 6328's "beached" escape: if the IMU says the robot is tilted more than 3 deg (sitting on a
  ball), the follower is overridden and the robot drives downhill, faster the more it tilts
  ([BeachedUtil.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/BeachedUtil.java)).
  1678 uses ratio-based blocking. FTC 8393 gives every waypoint three exits.
- **Vision pickup on a Control Hub (FTC 8393).** Point the turret Limelight at two spots, merge the ball blobs,
  project them to the floor, pick a path type (lane, cluster, or general), and drive with a stuck check per waypoint
  and a 3.5 to 5 s cap [aut 6.2]. Far balls are badly placed: ground distance is `h / tan(angle down)`, so 1 deg of
  pitch error moves a ball 1.5 in at 27 in but 5.8 in at 57 in (camera 10 in up) [calc, aut 6.4]. Use a 3D ray from
  the capture-time camera pose, and look again when closer.
- **Timing.** Everyone backs out from the end. 6328 computes the latest moment to leave from stored path times. 8393
  decides at 28.9 s between a short park and stopping. Queen Bee's `ParkGuard` (live path time, p90) is already
  better. Add a **time box** on every task.
- **Choosers.** 6328's `AutoSelector` shows a routine plus up to six follow-up questions
  ([AutoSelector.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/AutoSelector.java)).
  254 and 8393 parse a typed string. Both fit a gamepad-only INIT menu under FTC's R704.
- **Testing autos.** 6328's sim adds up to four "disruptor" robots that drive stored paths and remove balls from the
  ball sim. 1678 has a dashboard switch that fakes a crash [aut 9].

---

## 7. Driver and pit tools

### 7.1 The FTC difference

FRC drivers see a laptop dashboard (Elastic) during matches. FTC rule R704 allows only the Driver Station app during
a match, so Queen Bee's in-match channels are Driver Station text, Driver Station speech, gamepad rumble, the
gamepad light bar, and the robot light. Kinetic is a practice and pit tool [tools 1].

### 7.2 Signals the driver can feel and see

- **Lights:** 6328 uses one priority chain that maps robot state to one color and one blink rate per loop
  ([Leds.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/leds/Leds.java)),
  and shows the alliance color while disabled. 1678's LEDs show vision freshness, "pose stable", IMU connection, and
  "allowed to shoot" ([LEDs.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/robot/subsystems/leds/LEDs.java)).
  *FTC:* keep every blink slow. 1678's and 6328's 5.6 to 10 Hz strobes would draw scrutiny under R202 [tools 5].
- **Rumble:** 1678 rumbles when a request has not arrived in 0.7 s. 254 rumbles when you hold intake while already
  full. 6328 counts down 5-4-3-2-1 before a timed event [tools 6]. *FTC:* the SDK replaces a running rumble with the
  newest one, so one arbiter must own each pad.
- **Alerts:** 6328 follows WPILib's persistent-alert rules (set every loop, sorted by level, then recency). 1678's
  pop-ups vanish and were sent four at a time [tools 3].

### 7.3 Pre-match checks

254 rebuilds the auto whenever a chooser changes, runs the pathfinder while disabled to warm the JIT, and shows
"near the auto start pose" (within 0.25 m and 8 deg)
([Robot.java](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/Robot.java)).
*FTC:* in INIT, check "placed at the start pose" from a Limelight fix against the chosen plan, check that the plan has
not changed for N seconds, and take a **resting-battery reading**. The robot cannot move in INIT, so the hub's
voltage there is close to resting voltage. 1678 pushes debounced low-battery warnings
([BatteryCheckerIO.java](https://github.com/frc1678/C2026-Public/blob/main/src/main/java/frc/lib/io/battery/BatteryCheckerIO.java)),
and 6328 models battery state and breakers
([BatteryEstimator.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/energy/BatteryEstimator.java)).
*FTC pit check:* internal resistance `R = dV / dI`, from `LynxModule` current and voltage during a load step.

### 7.4 FalconDashboard (4414's fork)

[Team4414/FalconDashboard](https://github.com/Team4414/FalconDashboard) is **not 4414's 2026 software**. It is a 2021
fork of FRC 5190's Kotlin and JavaFX tool, with about 150 lines changed: Java code export for WPILib, a "load from
text" parser, field sizes, and defaults. It has **no license**, so read it, do not copy it [sfal 0-1]. It has two tabs:

- **Live visualizer.** It is a NetworkTables client polling every 20 ms
  ([Network.kt](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/Network.kt#L18)).
  Its best idea: on the rising edge of "following a path", clear two trails, then draw the **actual** pose and the
  **reference** pose until the path ends, and keep both on screen. After every auto path you see what was asked and
  what happened, overlaid. The robot outline has a nose point 4 in ahead so forward is obvious
  ([FieldChart.kt L103](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/livevisualizer/charts/FieldChart.kt#L103)).
- **Trajectory generator.** It wraps WPILib's `TrajectoryGenerator` (clamped cubic or quintic splines) with a
  centripetal limit `v <= sqrt(a_c,max / |kappa|)` (4414's default is 3.0 ft/s^2, which is gentle), and regenerates
  the path and the speed chart on every drag
  ([GeneratorView.kt L196](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/generator/GeneratorView.kt#L196)).
- **Weak points (a do-not list):** no timestamps, so the two trails are not time-aligned; no error number; robot and
  field size hard-coded; and a settings file stored as a positional array that is silently deleted when it fails to
  parse. Two bugs: interior waypoints are dropped when path finding is on (line 228), and the text loader relies on
  fixed character offsets [sfal 3.2].

### 7.5 4414's 2026 tools ("Tide Apps")

The binder lists 12 in-house apps ([binder](https://2026.team4414.com/#web-apps); [s4414 7]). The ones that matter
for code:

- **TideLogs:** a pit computer finds robots on the network, watches enable state, pulls logs by SFTP, streams a log
  still being written, and serves an AdvantageScope-style viewer in the browser
  ([post 116](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/116)).
- **TidePower:** energy and peak power per subsystem.
- **Shot Calculator:** the valid-shot band with the chosen point.
- **TideShot:** balls per second from video.
- **Nautilus:** a path planner that draws the true robot footprint.
- **TideScout Film Review and TideMatch:** match video paired with scouting data, reviewed by game phase.

4414 said in public that it cannot open-source these apps, so everything above is from descriptions [UNVERIFIED in
code].

### 7.7 An operator target board (4414, 2023) and its FTC form

The pasted summary says Tsunami's operator had a **27-button board, one button per scoring node** (2023 had three
grids of nine nodes per alliance, so 27 is the right count). One press chose the node, and the robot drove there and
scored. This rests on the video alone, no exact caption text was kept, and none of the 271 thread posts mentions a
board or panel, so treat it as [UNVERIFIED] [s4414-23 1, row 11]. The idea is still worth stating: the operator
names the **target**, and the robot does the **driving and the mechanism moves** toward it.

*FTC:* a custom button board cannot be used. FTC drivers may use gamepads only, and R704 allows only the Driver
Station app during a match (7.1), so the "board" becomes a short target list on a gamepad, echoed on a Driver Station
line. Queen Bee's choosers already pick a target on their own (`ShotSpotChooser`, `FlowerChooser`, and
`ParkSpotChooser`, `AUTO-PLANNER.md` 17), so a picker is an override for the cases they get wrong: a partner in the
way, or a FLOWER that `FlowerModel` thinks is full but is not. Kinetic can show the list and labels in practice, but
in a match the gamepad and the Driver Station line are the whole interface (takeaways D11 and K18).

### 7.6 Post-match review and driving practice

**Tools in the code:** 254 ships a script that pulls the newest logs off the robot
([pull_latest_logs_from_rio.sh](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/pull_latest_logs_from_rio.sh))
and a saved dashboard layout. 6328 syncs its log every 0.25 s, and its replay writes a second log beside the original.
AdvantageScope opens several logs on one timeline, shows statistics by match phase, and syncs to match video
[tools 8, 9].

**How drive teams practice (the human side): no public source was found.** Nothing read here states practice hours,
drills, driver selection, or a feedback routine. The 4414 binder and thread say nothing on it, and the Behind the
Bumpers video (the 2026 interview) could not be transcribed [s4414 11]. What the sources show is the **review tooling** above. An FTC
practice plan built from that tooling [ANALYSIS, not from a source]:

1. After every practice match, pull the log automatically, open it beside the phone video, and spend three minutes:
   the driver names one thing that felt wrong, then check the alert timeline, fire refusals by reason, and the
   battery minimum. Write one line.
2. Review by match phase (AUTO, TeleOp, endgame), as TideMatch does.
3. Practice the fallbacks on purpose, with a practice-only fault injector (fake blocked path, fake Limelight loss)
   and the scoring ladder, so drivers have used the no-vision shot before a match needs it. 4414's localization
   failed in an Einstein match by a partner's report
   ([post 47](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/47)).
4. Track fire refusals per driver and shots per minute across sessions, so driver choices rest on data.

---

## 8. Team by team

| Team | Repo or source | Standout ideas | License |
|---|---|---|---|
| **1678** Citrus Circuits (2026) | [frc1678/C2026-Public](https://github.com/frc1678/C2026-Public) (`source-1678.md`) | Vision trust by phase (0.1·d aiming, 0.02·d after the bump); strict fire gate (1.3 deg, 80 rpm, 0.5 deg hood, 1.0 m/s); falling-edge feed debounce; flywheel overrun; ratio collision detection and recovery; sensor-driven bump crossing; hood duck from a look-ahead pose; automatic ball staging; passive hard-stop re-zero; per-section loop timing. Weak: duplicate-frame fusion, a tilt check that fails open, and a one-pass lead with an air-time line fitted to long shots. A -0.5 s look-ahead offset is set in every `ShootingState` but never read; velocity is averaged over 5 samples (40 ms late) and differentiated with a fixed 0.02 s. | None of its own (GitHub: NOASSERTION): ideas only |
| **4414** HighTide (2026 binder) | [2026.team4414.com](https://2026.team4414.com/); [CD thread 519602](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602) (`source-4414-site.md`) | Offline robust shot map fitted to polynomials; two-knob tuning (hood offset, then one speed ratio); tilt-compensated aim above 2 deg with fast-versus-slow tests; turret camera time-matched to turret angle; fully state machines; AI-agent development with tests as the check; dye-rotor agitation; 12 apps (TideLogs, TidePower, Shot Calculator). Code not public. | Site states none; posts belong to authors: paraphrase only |
| **4414** FalconDashboard | [Team4414/FalconDashboard](https://github.com/Team4414/FalconDashboard) (`source-4414-falcon.md`) | A 2021 fork of 5190's tool. Actual-versus-reference trail per path; a footprint outline with a nose; live speed chart while editing. Weak: no timestamps or error numbers. | None: read only |
| **4414** HighTide (2023, Tsunami) | No code (never released); [CD thread 428584](https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584) and the [pit-tour video](https://www.youtube.com/watch?v=URZEkOANGHQ) (`source-4414-2023.md`) | 2023 Championship winner (first pick of Hopper Alliance 1). Confirmed: 12-Falcon swerve on modified SDS MK4i modules (two drive, one steer each, about 4.6:1, 23.3 ft/s theoretical); FOC drive Falcons (Phoenix Pro inferred, not stated); by late 2023, Motion Magic Voltage on the team's position systems and light, stiff, low-backlash mechanisms (said about its second robot); match-start elevator zero with clamped setpoints; three Limelights, trusting the one with the largest `ta` (video only); on-the-fly trajectories; game-piece sensors on arm and intake, no camera object detection. [UNVERIFIED]: the 27-button node board, velocity-seeded paths, node-triggered scoring, and sensor-driven handoffs. The "20% less power with FOC" test in the thread is 1771's, not 4414's. | Posts belong to authors; video by FUN: paraphrase only |
| **254** Cheesy Poofs (2025) | [Team254/FRC-2025-Public](https://github.com/Team254/FRC-2025-Public) (`source-254.md`) | Eight vision gates; single-tag gyro fusion; exclusive tag; inverse-variance two-camera fusion with a circular mean; named ready-to-score gate including "not rocking"; staging by time-to-arrival and hold at a stitch point; A* over measured transition costs; string-driven auto interpreter; disabled-mode warm-up and start-pose check; heading-hold latch; path-frame correction (cross-track gain twice along-track); auto-stow gated on range minus travel; early requests kept 3 s. Weak: no tests, a pose EMA that averages heading without wrap-around, a rocking check that passes on an empty history, and an A* heuristic that is not admissible. | MIT |
| **2910** Jack in the Bot (2026) | [FRCTeam2910/2026CompetitionRobot-Public](https://github.com/FRCTeam2910/2026CompetitionRobot-Public) (`source-2910.md`) | Simple and well gated: no filter (vision hard-resets translation); range from AprilTag pixel height through a 10-point table, and `tx` scaled by 1.21 (likely camera parallax, not a lens error); scoring fallback ladder; shot-burst vision latch; skew compensation (-0.03 s); drive along the intake ("seek"); chained drive-to-point autos; batched signal refresh. Weak: waits with no timeout, and an effectively disabled flywheel gate. | MIT (AdvantageKit files GPL-3.0) |
| **6328** Mechanical Advantage (2026) | [RobotCode2026Public](https://github.com/Mechanical-Advantage/RobotCode2026Public) at `5f53c92` (`source-peers.md`) | Hand-written fixed-gain estimator with rewind and replay; d²/n² trust; moving-camera pose; launch calculator with drift time; speed cap from shot geometry; rotate about the launcher; `HubCounter`; battery-budget flywheel; beached escape; line-crossing triggers; question-style auto picker; disruptor robots in sim. Weak: gates on the flywheel setpoint, one override bypasses the whole gate, tilt check fails open, no convergence test. | MIT |
| **971** Spartan Robotics | [971-Robot-Code](https://github.com/frc971/971-Robot-Code) | 12-state hybrid EKF (2024), then a simpler filter (2025); measurement in bearing, range, and skew; named, counted rejection reasons; yaw gate 5 deg in AUTO and 30 deg in TeleOp; turret bearing-rate feedforward and anti-wrap; per-mechanism life cycle; true A/B log replay; 225 test files. | Apache-2.0 |
| **3476** Code Orange (2026) | [FRC3476/FRC-2026-Public](https://github.com/FRC3476/FRC-2026-Public) | Damped virtual target that fires only if converged; skid detector and drift-rate meter; flywheel auto-tuner with a Welch t-test settle detector ([FlywheelAutoTuneCommand.java](https://github.com/FRC3476/FRC-2026-Public/blob/main/Rebuilt-Roborio/src/main/java/frc/robot/commands/FlywheelAutoTuneCommand.java)); test fixtures from real logs. | BSD-3-Clause |
| **4481** Team Rembrandts (2026) | [2026-robot-public](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public) | Turret robot: vector shot, analytic turret rate, `kS tanh` static term, slewed speed manager, rotate about the turret while shooting. | Mixed (robot code BSD; `lib/` GPL-3.0): math re-derived only |
| **1114** Simbotics (2026) | [2026-Simbot-Tim](https://github.com/Simbotics/2026-Simbot-Tim) | Limelight MegaTag2 reject ladder (turn rate 60 deg/s, distance 5.5 m, heading 25 deg); aim, lock, and widen the tolerance; slow mode as a hold with a light. Weak: one rung of its ladder can never run. | MIT |
| **FTC 8393** BrainSTEM (DECODE) | [8393-2026-Decode-v1](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1) branch `states` at `936411d` | Turret Limelight 3A and Pinpoint on a Control Hub; corrects only when still; closed-form shot; scan, project, route, and drive ball pickup; three exits per waypoint; a smart park decided at 28.9 s. | FTC SDK template only: ideas only |
| **FTC 16379** KookyBotz (CENTERSTAGE) | [FusedLocalizer.java](https://github.com/KookyBotz/CenterStage/blob/master/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/common/drive/localizer/FusedLocalizer.java) | Wall-distance sensors used one-sided and heading-corrected | FTC SDK template only |

---

## 9. TAKEAWAYS FOR QUEEN BEE

Each change names the design file and section it affects. Priority A = add in the first code milestone (cheap now,
expensive later); B = after first calibration or first floor drive; C = only if data asks for it. Every number is
[TUNE]. Items marked "new" are not in the earlier design notes (`notes-practice-autos.md`,
`notes-practice-shooting.md`, `notes-user-frc.md`, `LOCALIZATION.md`). Evidence pointers are in brackets.

### 9.1 `LOCALIZATION.md`

| # | Change | Section | Pri | Evidence |
|---|---|---|---|---|
| L1 | Build the Limelight capture time from `getControlHubTimeStampNanos()` minus the capture and targeting latencies. Log it beside today's staleness formula, and let FieldLab test FL-LOC-3 choose. Set `frameKey = getTimestamp()`. (new) | 3.4, 8.3 | A | [est 5.2, E1-E2] |
| L2 | `TagSolver` reads the **no-crosshair** angles (`getTargetXDegreesNoCrosshair()`, `getTargetYDegreesNoCrosshair()`), so a crosshair nudge in the web UI cannot look like a mount-yaw error. (new) | 8.4, 8.5 | A | [est 6.2] |
| L3 | Add `TILTED` with an **IMU burst**: on a Pinpoint `BUMP`, read the hub IMU every loop for 0.5 s. While tilted, raise process noise in proportion to tilt and step size (not 6328's step scaling). If the IMU is silent for 0.5 s, report `TILT_UNKNOWN`, never "level". (new) | 6.2, 6.4, 8.6 | A | [est 7.2, E6] |
| L4 | Rate gates (`TURNING_TOO_FAST`, `TURRET_MOVING_TOO_FAST`) use the **maximum** over the exposure-plus-latency window from the histories (254). (new) | 8.6 | A | [est 5.3, E7] |
| L5 | Raise the position floor on `P` from 1 mm to about 5 mm (the tag-map bias), because 30 frames a second of the same tags are not independent. (new) | 7.5, 17 | A | [est E9] |
| L6 | Make the AUTO heading-jump gate tighter than TeleOp's (971's 5 versus 30 deg; start at 4 versus 10 deg). (new) | 7.4, 17 | B | [est 6.4, E8] |
| L7 | Add `PITCH_SOLVE_OFF` (the solved pitch error beyond 3 times its prior) as Queen Bee's form of the "flat on the floor" gate, and let `STALE` also catch a capture time later than `readNs`. (new) | 8.6 | A | [est 6.4, E5, E10] |
| L8 | Prefer our goal's tags while aiming (254's exclusive tag), and log which tag ids fed each fix. | 8.6, 11.2 | B | [s254 4.5] |
| L9 | Slip and push detection from Pinpoint against the drive command. Drop the motor-encoder skid fit, because the drive encoders are not wired. Take 3476's drift-rate window and hysteresis (on above 0.25, off below 0.15) for `DriftMeter`. | 6.2, 13.2 | A | [est 9.2, E14; peers 3.1g] |
| L10 | Wall reasons `SENSOR_TIMEOUT` (REV 2m `didTimeoutOccur`) and `STUCK` (held analog value). Range checks use `range - v·t_react`. (new) | 9.3, 9.8 | B | [est E11-E12] |
| L11 | Pinpoint yaw scalar: measure it in Robot Check with 10 turns, and set it only if the error is over 0.3 deg per turn. Log Limelight `getStddevMt1()` and tag count beside `TagSolver`'s sigma. (new) | 13.1, 18.4 | B | [est 7.3, E4, E13] |
| L12 | `TagSolverTest` case: the collinear CELL tag row at 3 m with a 1 deg pitch error and the loosest prior. | 18.1 | A | [est 6.3, E18] |
| L13 | Ranged fallback cross-check: range from tag corner height through a table built on the practice field (2910), compared with `TagSolver`'s range as a health number. A `tx` scale test that removes parallax first. | 8.9 | B | [s2910 4.2] |
| L14 | If a second tag camera is ever added (for example the front webcam running AprilTags), each camera's frames go to `est.addVision` as separate measurements, with their own capture time, `TagSolver` sigma, camera chain, and reject counters, keyed by a camera id. Never pick one camera by largest `ta` (4414, 2023). If hub CPU allows only one camera per loop, choose by predicted sigma with hysteresis, and log which camera fed each fix. (new) | 7.3, 8.4, 8.6 | C | [section 3.12; s4414-23 1 row 10] |

### 9.2 `SHOT-PHYSICS.md`

| # | Change | Section | Pri | Evidence |
|---|---|---|---|---|
| S1 | `TILTED` fire reason that **fails closed**, with the IMU stale limit tied to the real read period, or burst reads while armed. | 12.4 | A | [sco 2.3 item 1] |
| S2 | `ROCKING` fire reason: peak pitch or roll rate over 0.3 rad/s in the last 0.3 s (254). It exists only while the IMU burst is on, and an empty window refuses (unlike 254's `orElse(0.0)`). (new) | 12.4 | A | [sco 2.3 item 2; section 2.2 #6] |
| S3 | Enter/exit hysteresis: arm at P(make) 0.80 and keep firing above 0.75 within a volley; turret "at target" enters at 1.0 deg and stays to 1.5 deg. (new) | 12.3 | A | [sco 2.3 item 4] |
| S4 | Latch the target at `FEED_ONE` entry until release (1678 freezes its target while firing). Add a lead dead zone under 3 sigma of Pinpoint's resting velocity noise. (new) | 9.3 | A | [sco rec 4-5] |
| S5 | A drift-time lead in every fallback path (MANUAL on the move, lane mode), plus a `FlightModelTest` case: the vector method and "table plus drift-time lead" agree within 1 cm at 0.5 m/s sideways. | 9.5, 10.2, 20 | A | [sco 2.2] |
| S6 | Tests: each override clears exactly one `FireReason`, and the wheel gate reads the observer, never the setpoint. Add `FireGateSourceLossTest`: every sensor-fed term refuses when its source is stale. | 12.4, 20 | A | [sco rec 6-7; arch R4] |
| S7 | Turret rate feedforward from the **turret point's** velocity, with a JUnit against a numeric derivative (spin in place, and a moving case). | 9.3 step 5 | A | [peers 3.2b-3.2c] |
| S8 | Flywheel recovery boost after each S2 edge (full power until within 1%); battery-budget spin-up later. | 5.4 | A / B | [sco rec 9, 14] |
| S9 | Write the shooter bring-up order: the hood angle offset from 240 fps video first, then one `eta` per game piece, nothing else; log a ball-age note so `eta` drift shows. | 17.1 | A | [s4414 3.3] |
| S10 | Hold the solver's view of the pose offset during the feed window (2910's burst latch). | 11.1 | A | [s2910 4.3] |
| S11 | `V_TRANSFER` knob (default 1.0, bounds 0.8 to 1.1), fitted from ladder data, and a commanded/measured velocity blend (w = 0 in TeleOp, 0.5 in AUTO) chosen from the same data. (new) | 9.2, 10.2, 17.1 | B | [sco 2.2] |
| S12 | Sensorized practice CELL (a break-beam board) to auto-label `ShotRecord`s as makes or misses. (new) | 15, 17 | B | [sco 2.6; 6328 HubCounter] |
| S13 | Cross-check the shot surface against a 4414-style 6-term polynomial in (range, radial speed) in JUnit, and keep the polynomial as a load-failure fallback. | 8, 20 | B | [s4414 3.1; sfal B6] |
| S14 | Tilt compensation of turret and hood (4414), only if logged tilt at release is often over 1 deg. | 16, 22 | C | [s4414 3.2] |
| S15 | 1678-style overrun only if feed cadence ever beats wheel recovery. | 5.4 | C | [sco 4.2] |
| S16 | Add the velocity filter's lag (`VEL_TAU_S`, 0.03 s) to the delay table and to the latency over which the solver projects acceleration, and log raw beside filtered velocity at every release. (new) | 10.2; `notes-user-frc.md` 4.1 | A | [section 3.10; s1678 5.4] |

### 9.3 `ARCHITECTURE.md`

| # | Change | Section | Pri | Evidence |
|---|---|---|---|---|
| A1 | `DtGuard`: cap `dt` at 0.05 s in limiters and integrators, re-seed derivatives after 0.15 s, and log `LONG_GAP`. Every derivative divides by the measured `dt`, never a fixed period (1678 hard-codes 0.02 s). Every time-out in the ball tracker runs on the loop clock. (new) | 5.1, 7.2 | A | [arch R2; est E17; section 3.10] |
| A2 | `FAULT_RANGE` latch when a mechanism reads past its hard stop plus a margin (971), with re-homing after START only. (new) | 7.2, 10.4 | A | [arch R3] |
| A3 | Refusal rumble and light by reason class (rule, aim, robot motion, mechanism) after 0.5 s of held fire, with the rule check (`RULE_LOCK`) inside the trigger. All through one `Signals` arbiter per channel. | 9.4, 10.4 | A | [sco 2.3 item 5; tools QB1-QB3] |
| A4 | Indexer agitation: slow counter-rotation while holding, stopped while firing (4414 dye rotor, 1678 late-burst pulse). (new) | 10.2 | B | [s4414 5.5] |
| A5 | Flywheel dip as a ball sensor paired with S2 edges; S2 debounce sized from measured pulses (separate rising and falling times); S1 majority vote. (new) | 10.2, 10.3 | A | [est E15-E16] |
| A6 | `math/Angles.circularMean` with a wrap test; never average raw angles. | 21 | A | [est E19; s254 4.6] |
| A7 | Log `fsync` every 0.25 to 0.5 s and in `stop()`; an A/B replay log with `Original/`, `Replay/`, and `Diff/` (971). (new) | 15 | B | [arch R7, R9] |
| A8 | Hand-off pose written every loop, so TeleOp has a pose even after an abrupt AUTO stop. | 11.1 | A | [aut rec 12] |
| A9 | Agent skill files (build an auto from the planner config, summarize a log's shots and misses, find the slow part of a loop) and a "fast path equals slow path" test for every hot-loop shortcut. | 18 | B | [s4414 6; sfal B9-B10] |
| A10 | A "release confirmed" event (an S2 edge plus a wheel dip inside one window [TUNE]) is the only trigger for post-volley moves: the lift back down and `AimMachine` to STOWED when the count reaches 0. Each move passes 254's "safe to move" check near a wall first. JUnit: an S2 edge with no dip does not count as a release, and the lift is down within its time cap after the last release. (new) | 10.2 | B | [section 4.6; s254 5.4; s4414-23 1 row 14, where 4414's own handoff and stow logic is [UNVERIFIED]] |

### 9.4 `ARCHITECTURE.md` 12 (TeleOp and drive) and `PORT-MAP.md`

| # | Change | Section | Pri | Evidence |
|---|---|---|---|---|
| D1 | `SpeedBudget`: the lowest of named limit requests (shot armed, lift band, slow hold, wall near, assist), slewed up and down, applied to the shaped stick; publish `Drive/LimitReason`. Off by default for the shot governor until drivers try it. (new) | `ARCHITECTURE.md` 12; `SHOT-PHYSICS.md` 10.3 | A | [drv rec 1; sco rec 19] |
| D2 | `AccelCaps` as a robot-frame box: front, rear, left, and right limits per lift band from CAD CG and wheel contacts, then a traction cap, with the known-answer JUnit (left acceleration tips over the right wheels). (new) | `PORT-MAP.md` 8.1 | A | [drv 6.2] |
| D3 | `DriveToPose` per the five-team recipe: distance profile, seed, fading feedforward, friction floor, settle window, timeout. | `PORT-MAP.md` 8.2, 8.5; `LOCALIZATION.md` 11.4 | A | [drv 7.3] |
| D4 | Stick shaping (radial deadband, rescale, square; turn squared times 0.9; turn halved while intaking) and skew compensation `tau` (start at 0.03 s) with the spin-and-translate fit. (new) | `PORT-MAP.md` 6.1, 6.2; `ARCHITECTURE.md` 12 | A | [drv 3.2, 5.1] |
| D5 | Heading hold with 254's latch on Pinpoint heading (an INIT setting); snap to the nearest 90 deg on a hold. | `PORT-MAP.md` 6.2 | B | [drv 4.1-4.2] |
| D6 | Rotate about the turret axis while auto-fire is armed, with a turn-rate cap. (new) | `ARCHITECTURE.md` 12 | B | [drv 5.2] |
| D7 | Scoring fallback ladder on the gamepad: auto-score with a fresh fix, then without one, then "at known spot X" (snap the solver's view to a contact-anchor station), then fire now. Log the level of every shot. | `PORT-MAP.md` 6.2, 6.6; `AUTO-PLANNER.md` 17.1 | A | [s2910 5.3] |
| D8 | Rumble table: "requested but not arrived in 0.7 s" (1678), "holding intake while full" (254, maps to the G407 four-ball limit), and a 5-4-3-2-1 countdown before the NECTAR unlock and the match end (6328). | `PORT-MAP.md` 6.7 | A | [tools 6.3] |
| D9 | Intake drive ("seek") hold: the stick sets heading and the robot drives along the intake axis. | `PORT-MAP.md` 6.2 | B | [drv 5.3] |
| D10 | Remember an early request: a driver request whose precondition is not met yet (dock, lift move, mode change) is kept for a short window (254 uses 3 s; start near 1 s [TUNE]), runs when the precondition passes, and is dropped with a rumble when the window ends. (new) | `PORT-MAP.md` 6.2; `ARCHITECTURE.md` 12 | B | [section 4.6; s254 6.3] |
| D11 | Target picker on gamepad 2: a short list (the score spot or lane for each CELL, each FLOWER, and park), stepped with two free gamepad 2 controls, shown on Driver Station line 5, one blip per change. RT, LT, or D-pad down then runs the drive plus mechanism sequence for the picked target instead of the chooser's pick. The pick clears when that action ends, or after 10 s unused [TUNE]. **On (user decision 2026-12-12):** the user approved both exceptions: new jobs on free gamepad 2 controls beyond `PORT-MAP.md` 6.1, and a select press as a second exception to "holds, not toggles". Gamepad 1 alone still works as today when nothing is picked. (new) | `PORT-MAP.md` 6.1, 6.2, 6.7; `AUTO-PLANNER.md` 17.1 to 17.3 | B | [section 7.7; s4414-23 1 row 11, where the 4414 board is [UNVERIFIED]] |
| D12 | Velocity-seeded roads: when an assist (RT score spot, LT element, D-pad down park) starts while the robot moves, plan the Pedro road from the pose predicted one planner deadline ahead, and set its first Bezier handle to `P0 + v T / 3` from Pinpoint's measured velocity, capped at a third of the leg and aimed at the goal when the robot is nearly still. JUnit: above 0.3 m/s, the road's start direction is within 5 deg of the measured velocity. (new) | `PORT-MAP.md` 8.3, 8.5; `AUTO-PLANNER.md` 10.2 | B | [section 5.10; s254 8.2; s4414-23 1 row 12, where 4414's seeding is [UNVERIFIED]] |

### 9.5 `AUTO-PLANNER.md`

| # | Change | Section | Pri | Evidence |
|---|---|---|---|---|
| P1 | Ratio block test next to the absolute stall rule: `v_meas / v_plan <= 0.45` for 0.15 s when `v_plan >= 8 in/s`, mid-leg only. | 9, 11 | A | [aut rec 1] |
| P2 | Beached escape: tilt over 3 deg, drive downhill at 0.4 to 1.0 of the cap, `BEACHED` event (needs the IMU burst on collect legs). (new) | 11 | A | [aut 7.2] |
| P3 | Three exits on every motion (arrived for N ms, time box, stuck), and log which one ended it; JUnit "every leaf has a timeout". | 13.2 | A | [aut rec 3] |
| P4 | Time-box every task from the remaining budget: `min(cap, latestStart - now - T_after)`; if a park can no longer finish, stop where LEAVE is legal. | 8.4, 12.1 | A | [aut rec 5-6] |
| P5 | `COLLECT SEEN` pipeline: look, project with a 3D ray from the capture-time camera pose, remember, route by 8393's path types, drive with a time cap, and look again within 30 in. (new) | 4.3, 6, 10.2 | B | [aut 6.4] |
| P6 | Geometry-crossing triggers (`Crossed(line, direction, margin)`) instead of times, and a return to the closest shot spot. | 8.7, 13.2 | B | [aut rec 9; drv rec 13] |
| P7 | Predicted-pose choices with hysteresis for return, shot, and park spots: choose from `p + 0.8 v`, switch only when 5% better. | 17.1 | B | [aut rec 8] |
| P8 | INIT questions per mode, a start delay, a "no camera" switch, and an echo line (6328-style picker, gamepad only). | 13.4 | B | [aut rec 7] |
| P9 | Mode 2 routes get the same reflexes (retry once, closest return, time cut to park, stuck exit). | 15 | B | [aut rec 11] |
| P10 | Log along-track and cross-track error every loop on every Pedro path, and accept no new replan in the last stretch before a goal (254: 0.5 m; about 20 in on an FTC field [est]). (new) | 13.2 | A | [section 5.9; s254 8.1-8.2] |
| P11 | AUTO re-plans (`ReplanTriggers`: a bump, a blocked path, a detour) use D12's seeding, so a re-plan in mid-leg carries on with the robot's motion instead of turning sharply. Log the angle between the robot's motion and the new road's start direction at every re-plan. (new) | 9, 10.2 | B | [section 5.10; s254 8.2] |

### 9.6 `TEST-PLAN.md`

| # | Change | Section | Pri | Evidence |
|---|---|---|---|---|
| T1 | `TaskEndingTest` over every way an AUTO task can end, STOP included (3476's latch bug). | 4.14 | A | [arch R1] |
| T2 | `MatchDefaultsTest` in precheck and CI, plus a `mutableStatics` allowlist (FTC keeps statics alive across OpModes). (new) | 4.1 | A | [arch R5-R6] |
| T3 | Ghost robots that **remove balls** in the sim, driven from path files, plus a practice-only fault injector (fake `BLOCKED`, `BEACHED`, Limelight lost for 1 s). (new) | 6.6, 6.7 | B | [aut rec 13-14] |
| T4 | Detector fixtures sliced from real logs with a provenance header (3476). | 5.4 | B | [arch R10] |
| T5 | Plant invariants in every sim step (stop contact speed, power caps by state, profile limits; 971). (new) | 6.3 | B | [arch R8] |

### 9.7 Other design files

| # | Change | File and section | Pri | Evidence |
|---|---|---|---|---|
| O1 | Turret PIDF gets `kS tanh(k e)`; the hood Axon gets a lead by its measured lag. | `notes-user-frc.md` 4.3 | B | [sco 2.1] |
| O2 | Flywheel auto-tune OpMode (not in competition builds) with 3476's Welch t-test settle detector, writing kS, kV, and kP to the generator's JSON. (new) | `CONFIG-GEN.md` 10 | B | [peers 3.4a] |
| O3 | INIT checks `PLACED`, `PLAN_STABLE`, and `BATTERY_REST`, plus a Robot Check battery-resistance step that saves to a battery book. | `notes-practice-autos.md` 6.2; `PORT-MAP.md` 11.2 | A / B | [tools 4] |
| O4 | Post-match review routine (section 7.6) in the drive team booklet. | `PORT-MAP.md` 12 | C | [tools 9.2] |
| O5 | Clearance clamps check the pose about 0.1 s ahead in the direction of travel, and keep running during a shot, so a lift or hood move starts before the robot arrives (1678's trench duck). (new) | `notes-user-frc.md` 5 | B | [section 4.6; s1678 4.9] |
| O6 | Stiffness before gains. Build rule for the CAD review: shimmed gear stacks, and no belt in a position path except one tensioned last stage. Software check only where a sensor sits after the play: Robot Check reverses the turret slowly and times how long the CR servos run before the Through Bore moves, converts that with the speed curve to a dead band, and warns over `TURRET_BACKLASH_DEG` [TUNE]; this sees only the play between the servos and the encoder [VERIFY where the Through Bore sits]. The lift (encoder on the motor) and the hood and shovel (Axon feedback on the servo's own shaft) cannot see their play, so they get a hand step: hold the actuator, rock the output, and note the play. 4414 credits near-zero tuning to stiffness. (new) | `PORT-MAP.md` 11.2; `LOCALIZATION.md` 8.6 | C | [section 4.6; s4414-23 2] |

### 9.8 What Queen Bee should not copy

| Item | Team | Why |
|---|---|---|
| Tilt checks that count a missing IMU or rotation as level, or an empty rate history as "not rocking" | 1678, 6328, 254 | They fail open |
| Fusing the same camera frame every loop | 1678 | Trusts the camera about 1.7 times as much as tuned |
| Averaging headings as plain numbers | 254 (pose EMA) | Wrong near +/-180 deg |
| Flywheel "at goal" from the ramped setpoint | 6328 | Reports ready before the wheel is |
| One override joined to the whole gate by `||` | 6328 | Bypasses more than its name says |
| Fixed-pass virtual target with no convergence check | 6328 | Fire only if converged (3476) |
| One-pass lead from the current distance | 1678 | Error grows with radial speed |
| Scaling Pinpoint steps down on tilt | 6328 (adapted) | Dead-wheel pods under-count when lifted |
| Inflating the pose filter on blocks or shoves | earlier draft idea | Pinpoint pods do not slip with the drive wheels |
| Waits with no timeout; followers that end on time only | 2910, 6328 | They hang, or end in the wrong place |
| A UKF or a many-state EKF on the Control Hub | 971 (2024, then dropped) | No accuracy gain once `TagSolver` handles the nonlinear step |
| Trusting one tag camera picked by largest `ta` | 4414 (2023, video only) | Throws away the other cameras and steps the pose when the choice changes; the filter can take every frame (3.12) |
| FOC, Phoenix Pro, and Motion Magic as such | 4414 (2023 and later) | FTC-legal motors are brushed and run from the hubs' own controllers, so FOC has no FTC form [VERIFY against the 2026-27 motor list]. The FTC form of Motion Magic is a motion profile plus feedforward in our own code |
| A 12-motor swerve | 4414 (2023) | Queen Bee is mecanum; nothing in the module design carries over |
| A custom button board | 4414 (2023, [UNVERIFIED]) | FTC drivers use gamepads only; use a gamepad picker (D11) |
| "FOC saves 20% power" as a 4414 or FTC fact | 1771's test, posted in the 4414 thread | Wrong team, FRC brushless motors, no gear ratio or current limits, and the same post warns FOC can raise current draw on some mechanisms |

---

## 10. TAKEAWAYS FOR KINETIC (generic features for any team)

Practice, tuning, and pit use only. Nothing here is shown or connected during a match (R704). The evidence column
points to the section above.

| # | Feature | Shape | Evidence |
|---|---|---|---|
| K1 | **Readiness gate panel** | A class plus a lamp panel: named conditions, enter and exit thresholds, rising and falling debounce, fail-closed on stale inputs, first failing reason, and a refusal histogram per session. | 0 #4, 4.3 |
| K2 | **Speed governor helper** | Named limit requesters, the lowest wins, slewed up and down, with a "who is limiting" topic and a plot of stick versus applied speed. | 5.1, 5.5 |
| K3 | **Automatic log pull** | When an OpMode stops, copy the newest log from the hub to the laptop, file it by date and session, open it in the viewer, and optionally follow a log that is still being written. | 7.5, 7.6 |
| K4 | **Actual-versus-reference path trail** | Cleared when a new path starts and kept after it ends, with time-aligned along-track, cross-track, and heading error as numbers, in live view and in replay; cross-track error highlighted, since it predicts wall hits (254 gives it twice the gain). | 5.9, 7.4 |
| K5 | **Shot timeline and valid-band plot** | Commit, release, predicted arrival, and wheel dip on one timeline. For the current range, the scoring band in (launch angle, exit speed), the chosen point, its tolerance shape, and measured shot dots. | 4.2, 7.5 |
| K6 | **Shot auto-labeling from an external practice sensor** | Ingest make or miss events from a sensor board on a practice goal, and match them to logged shots by time. | 4.5 |
| K7 | **Signals helper** | Lights and rumble with a priority arbiter per channel, a minimum gap, change-only output, and a blink-rate guard. | 7.2 |
| K8 | **Pose estimator helpers** | Capture-time helper from the hub stamp and latency fields; duplicate-frame guard; circular mean; optional chi-square gate; named reject reasons with counters per pose source; vendor std-dev logging beside the team's own. | 3.5, 3.6, 3.9 |
| K9 | **`dt` guards** | Kinetic's PID, profile, slew, and feedforward helpers clamp `dt` and re-seed after a gap, with a "long gap" mark on the loop-time graph. | 2.2 #5 |
| K10 | **Bounded-motion and stuck helper** | Three exits (arrived, time, stuck), ratio-based block detection against the planned speed, and a tilt-escape helper, with field markers where each fired. | 5.8, 6 |
| K11 | **Question-style INIT picker and start check** | A routine plus follow-up questions on the gamepad, an echo line, and a "placed at the start pose" arrow from a vision fix. | 6, 7.3 |
| K12 | **Sim ghost robots and a fault injector** | Robots that drive stored paths and take game pieces out of the sim; a practice-only chord that fakes a blocked path, a tilt, or a lost camera. | 6 |
| K13 | **Life-cycle test harness and log tools** | Run an OpMode on fake hardware through INIT, START, loops, and STOP at random points, and assert outputs are zero after STOP. An A/B overlay of two logs. Export a time slice as a test fixture with a provenance header. | 2.2 #1, 7.6 |
| K14 | **Battery and energy pages** | A battery book with internal resistance from a load step; per-subsystem energy (`E = sum(V I dt)`), peak power, and mean power from logs. | 7.3, 7.5 |
| K15 | **Footprint polygon with a nose** | Draw the real outline (with protrusions) and a forward marker at waypoints and in the live view; collision-check the final smoothed path against it. | 5.7, 7.4 |
| K16 | **Flywheel tuning routine** | A tuning OpMode with feedforward-first phases and a statistical settle test (compare recent and long-window means), not a fixed timer. | 9.7 O2 |
| K17 | **Start velocity for the pathfinder** | An optional start velocity in `KineticPathfinder.find`, used to set the first curve handle so a path planned while moving leaves along the current motion; a helper that predicts the start pose one planning deadline ahead; and the angle between motion and path start drawn on the path view. | 5.10 |
| K18 | **In-match target picker** | Named targets (pose plus the mechanism goal) stepped on gamepad buttons, echoed as one telemetry line and a rumble blip, with a timeout that clears the pick; in practice, Kinetic draws the list and the current pick on the field view. Gamepad and Driver Station only during a match (R704). | 7.7 |

---

## 11. Open items

- The Orbit 1690 shoot-on-the-move talk (the base of 4414's solver) and the 4414 Behind the Bumpers video (2026) could not be
  reviewed. 4414's shot selection rule and turret math are reconstructions [inferred].
- No primary source on drive-team practice was found (section 7.6).
- FTC checks for Queen Bee [VERIFY]: the hub IMU read cost at every-loop cadence; the Limelight 3A no-crosshair sign
  conventions and the hub stamp's clock base; Pedro's target-velocity getter; whether the drive encoders will ever be
  wired (with the user).
- 1678's hub lead is about half its measured air time, which drag alone does not explain (drag explains about 18%
  for an FRC ball) [calc]. Tuned on purpose or a bug [UNVERIFIED].
- 4414's 2023 pit-tour video ([URZEkOANGHQ](https://www.youtube.com/watch?v=URZEkOANGHQ)): watch the "Programming and
  automation" chapter (6:40 to 9:23) by hand to confirm or drop the 27-button board, velocity-seeded paths,
  node-triggered scoring, and sensor-driven handoff and stow (`source-4414-2023.md` 5). Takeaways D11, D12, P11, and
  A10 do not depend on the answer.

---

## Sources

**The five requested sources**

- FRC 1678, [C2026-Public](https://github.com/frc1678/C2026-Public) (no license of its own). Files cited: `Shooting.java`, `MotionCompensatedShootingPlanner.java`, `ShotVerifierConstants.java`, `DriveConstants.java`, `CameraSubsystem.java`, `CamerasConstants.java`, `CANRangeSensorIO.java`, `AutoModeBase.java`, `AutoConstants.java`, `DynamicShootingPlannerConstants.java`, `Drive.java`, `LinearFilterDerivativeTracker.java`, `Superstructure.java`, `PIDToPoseCommand.java`, `LEDs.java`, `BatteryCheckerIO.java` (links in the text and in `source-1678.md` 1).
- FRC 4414 binder, [2026.team4414.com](https://2026.team4414.com/) (no license stated), and the Chief Delphi thread [519602](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602) (posts [47](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/47), [62](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/62), [107](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/107), [116](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/116)); images [software.webp](https://2026.team4414.com/binder_assets/CadPhotos/software.webp) and [shot calculator.webp](https://2026.team4414.com/binder_assets/WebAppPhotos/shot%20calculator.webp).
- FRC 4414, [FalconDashboard](https://github.com/Team4414/FalconDashboard) at `4de4e0e` (no license); upstream [FRC5190/FalconDashboard](https://github.com/FRC5190/FalconDashboard); [FalconLibrary](https://github.com/FRC5190/FalconLibrary) (MPL-2.0).
- FRC 4414 2023 (Tsunami), added 2026-12-12 (`source-4414-2023.md`): Chief Delphi thread [428584](https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584) (posts [91](https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584/91), [143](https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584/143), [150](https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584/150), [212](https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584/212), [222](https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584/222), [259](https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584/259), and pages [3](https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584?page=3), [4](https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584?page=4), [5](https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584?page=5), and [13](https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584?page=13)); FUN Robotics Network, [Behind the Bumpers: 4414 HighTide, World Champions](https://www.youtube.com/watch?v=URZEkOANGHQ) (2023-04-26; title, description, chapters, and auto-captions where readable); [Team4414 repositories](https://github.com/orgs/Team4414/repositories); [FRC Events 2023 CMPTX playoffs](https://frc-events.firstinspires.org/2023/CMPTX/playoffs), [FRC Events 4414 in 2023](https://frc-events.firstinspires.org/2023/team/4414), [The Blue Alliance 4414 in 2023](https://www.thebluealliance.com/team/4414/2023), and [FIRST's 2023 Championship reflections](https://www.firstinspires.org/node/20616).
- FRC 254, [FRC-2025-Public](https://github.com/Team254/FRC-2025-Public) (MIT). Files cited: `VisionSubsystem.java`, `PathfindingAutoAlignCommand.java`, `AutoAlignToPoseCommand.java`, `DriveMaintainingHeadingCommand.java`, `ExponentialMovingAveragePose.java`, `PathfindingAuto.java`, `Robot.java`, `ModalSuperstructureTriggers.java`, `SuperstructureStateMachine.java`, `PPHolonomicDriveController.java`, `Constants.java`, `transition_costs.txt`, `pull_latest_logs_from_rio.sh`.
- FRC 2910, [2026CompetitionRobot-Public](https://github.com/FRCTeam2910/2026CompetitionRobot-Public) at `921c85b` (MIT; AdvantageKit files GPL-3.0). Files cited: `SuperStructure.java`, `SwerveSubsystem.java`, `RobotContainer.java`, `RobotState.java`, `VisionIOLimelight.java`, `HopperSubsystem.java`, `ReBlitz.java`.

**Peers**

- FRC 6328, [RobotCode2026Public](https://github.com/Mechanical-Advantage/RobotCode2026Public) at `5f53c92` (MIT): `RobotState.java`, `DriveCommands.java`, `LaunchCalculator.java`, `Flywheel.java`, `HubCounter.java`, `DriveToPose.java`, `AutoCommands.java`, `AutoSelector.java`, `BeachedUtil.java`, `Leds.java`, `BatteryEstimator.java`.
- FRC 971, [971-Robot-Code](https://github.com/frc971/971-Robot-Code) (Apache-2.0): `hybrid_ekf.h`, [y2024 localizer.cc](https://github.com/frc971/971-Robot-Code/blob/main/y2024/localizer/localizer.cc), [y2025 kalman_filter_localizer.cc](https://github.com/frc971/971-Robot-Code/blob/main/y2025/localizer/kalman_filter_localizer.cc), [weighted_average_localizer.cc](https://github.com/frc971/971-Robot-Code/blob/main/y2025/localizer/weighted_average_localizer.cc), `aiming.cc`.
- FRC 3476, [FRC-2026-Public](https://github.com/FRC3476/FRC-2026-Public) (BSD-3-Clause): `ShootingValues.java`, `SkidDetector.java`, `FlywheelAutoTuneCommand.java`.
- FRC 4481, [2026-robot-public](https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public) (mixed): `SpeedManager.java`, `ShotManager.java`.
- FRC 1114, [2026-Simbot-Tim](https://github.com/Simbotics/2026-Simbot-Tim) (MIT): `DriveAimDrive.java`, [VisionSubsystem.java](https://github.com/Simbotics/2026-Simbot-Tim/blob/main/src/main/java/frc/robot/subsystems/vision/VisionSubsystem.java).
- FTC 8393, [8393-2026-Decode-v1](https://github.com/BrainStem-FIRST/8393-2026-Decode-v1) at `936411d`: `ShootingMath.java`, `AutoPidNew.java`.
- FTC 16379, [CenterStage](https://github.com/KookyBotz/CenterStage): `FusedLocalizer.java`.

**Libraries, docs, and results**

- WPILib [PoseEstimator.java v2026.2.1](https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/estimator/PoseEstimator.java) (BSD).
- FTC SDK Javadoc, Hardware 10.3.0: [LLResult](https://javadoc.io/static/org.firstinspires.ftc/Hardware/10.3.0/com/qualcomm/hardware/limelightvision/LLResult.html), [FiducialResult](https://javadoc.io/static/org.firstinspires.ftc/Hardware/10.3.0/com/qualcomm/hardware/limelightvision/LLResultTypes.FiducialResult.html), [GoBildaPinpointDriver](https://javadoc.io/static/org.firstinspires.ftc/Hardware/10.3.0/com/qualcomm/hardware/gobilda/GoBildaPinpointDriver.html), [Rev2mDistanceSensor](https://javadoc.io/static/org.firstinspires.ftc/Hardware/10.3.0/com/qualcomm/hardware/rev/Rev2mDistanceSensor.html).
- Oblarg, [A note on optimal driving for shoot-on-the-move](https://www.chiefdelphi.com/t/a-note-on-optimal-driving-for-shoot-on-the-move/512979) (Chief Delphi).
- Statbotics: [2026cmptx_f1m3](https://www.statbotics.io/match/2026cmptx_f1m3), [2026cmptx_f1m1](https://www.statbotics.io/match/2026cmptx_f1m1), and the [team events API](https://api.statbotics.io/v3/team_events?team=1678&year=2026).
- Every other link, line number, and constant is in the topic and source files of this folder (`README.md` lists them).
