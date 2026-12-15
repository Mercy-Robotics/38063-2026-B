# M5 plan: Superstructure and TeleOp (sub-machines, gate crank, interlocks, clearance, turret zero and re-home, jams, degraded modes, EH loss, bindings, TeleOp modes, forced park, health report, and the shovel v2 machine)

Status: PLAN, 2026-12-14. Written from `docs/design/` (ARCHITECTURE.md 5.1, 7, 10, 12, 21, 22 M5 row, 23, 24;
PORT-MAP.md 4, 6, 8.1 to 8.3, 15; AUTO-PLANNER.md 12.3 and 17.3; TEST-PLAN.md 3.3 to 3.6, 4.2, 4.3, 4.6, 4.10, 4.11,
4.15, 6.3, 6.5 to 6.7, 12; KINETIC-PLAN.md 11; README.md 6), the M1 to M4 reports and their M5 handoffs
(`docs/m1/M1-REPORT.md` 5, `docs/m3/M3-REPORT.md` 5.3 and S13, `docs/m4/M4-REPORT.md` 5.3 and 9.4,
`docs/m4/handoffs-m4-solve.md`), the code in the main working tree (`343be98` plus the staged M2, M3, and M4 diffs),
and the provisional shovel spec `proposal/h/shovel-v2/SHOVEL-SPEC-v2.md` version 2.2 (Queen Bee project folder;
the user has **not** approved it). Nothing in this plan is built yet. Design gaps and the choices made are in section
9 (cited as G1, G2, and so on); open decisions run on the README defaults listed in section 10.

**M5 (ARCHITECTURE.md 22):** sub-machines, `GateCrank`, interlocks, the clearance map, `TurretZero` and
`TurretRehome`, `JamWatch`, `DegradedModes`, EH-loss handling, `Bindings`, the TeleOp modes, `ForcedPark`, and
`HealthReport`. Done when the interlock and clearance fuzz tests, the gate crank recovery tests, `TurretRehomeTest`,
`JamRedundancyTest`, `ForcedParkTest`, the EH-loss sim test (no action on zeroed encoders), `BindingsTest`, a sim
TeleOp match that scores with `SimDriver`, and `TxBudgetTest` for every superstructure state pass. Added by the
user's 2026-12-13 and 2026-12-14 decisions: the **shovel v2 sub-machine** (STOW, GATE, DEPLOY for the FLOWER release;
FLOWER only, never a floor scoop), coded against `ShovelIO`, with every shovel number from SHOVEL-SPEC-v2 marked
**[VERIFY SHOVEL-v2]**, its GATE pose replacing the visor as the ball gate, and its interlocks with the intake and the
turret.

**Why it matters for the 4-week build.** Queen Bee must be built and driving within 4 weeks (about 2027-01-10). M5 is
the bring-up milestone: the TeleOp drive, intake, indexer, shooter, and turret have to be **robust and simple to
tune** before anything else in it. So M5 is split into a **bring-up set** (section 2.1) that SUPER and TELEOP build,
test, and get reviewed first, and the rest (AUTO_SCORE wiring, assists, forced park, the shovel, the ball sim, the
sim match), built in the same milestone right after ("as far as possible with the advanced features"). No test gate
is dropped; only the order inside the milestone changes. Every gain is a `QbTuning` tunable with its mark, every
mechanism has one tuning path (a Kinetic page goal and KB id, or a Queen Bee tuning OpMode), and
`docs/m5/BRINGUP-TUNING.md` gives the one-person order.

**Shovel and endgame.** SHOVEL-SPEC-v2 is provisional: the shovel code sits behind `ShovelIO` and `ShovelMachine`,
reads every pose, angle, time, and gate from `QbTuning.Shovel` (each value [VERIFY SHOVEL-v2]), and the FLOWER pull
is refused under `MATCH_LOCK` until its bench test is recorded (G35). DEC-12 (risk-aware) is the M7 planner's; M5
only keeps the FLOWER pull ON (F1) and the lob ON (its dock pose needs the shovel at STOW, G21) with their engineering
gates. Partner presets (P0 to P5 and the unknown-partner default) are AUTO (M6, M7); M5 only keeps the partner's
declared park spot as an input the forced park can skip (empty in TeleOp until M6 passes it on).

**AUTO-SPIN lessons applied where M5 touches INIT, the start pose, or localization (G24).** TeleOp INIT shows the gyro
line and the turret zero state; the TeleOp INIT confirm arms the Pinpoint gyro zero only on a still second
(`GyroGuard`, M3); pose-driven assists, the dock, and the forced park drive refuse with zero assist power while the
heading is SUSPECT, the Pinpoint and hub IMU disagree, odometry is unreliable, or trust is LOST (the sticks stay,
robot-centric on the IMU heading as in ARCHITECTURE.md 7.2); NaN or infinite drive powers are written as 0
(`DriveNanGuard`, M3); a NaN or non-finite mechanism reading is treated as missing, never as a position.

## 1. Done when

All of these pass. Package names are in section 8. "Hard" is the default; [est] marks are first guesses the team
replaces with measurements.

### 1.1 Unit gates (`:TeamCode:testDebugUnitTest`)

| Gate | Package |
|---|---|
| **`GoalPriorityTest`**: rule and fault stops beat the forced park, which beats every driver goal and assist; jam beats SCORE beats PARK beats FLOWER beats COLLECT; the turret re-home takes only the turret; a released hold falls back to the mode default the same loop | CORE A |
| **`BallQueueTest`** (up to 4 typed balls in physical order, UNKNOWN kept), **`SuperStateLogTest`** and **`RequestsLogTest`** (round trip through `LogRecord`, fixed layout), `InputsRoundTripTest` (the new `ShovelOutputs` field), `ShovelContractTest` (limp sends no PWM), `ClearanceMapTest` and `ClearanceMapClosedTest` on the regenerated map (v2 poses; closed; fails closed between grid points), `MatchDefaultsTest` (every `DISABLE_` flag false, `Shovel.PULL_BENCH_PASSED` false, `Lift.AUTO_RAISE` false), `KineticPortMechanismTest` (the factory: live registers with Kinetic, tests and sim get a plain controller) | CORE A |
| **`IndexMachineTest`** (TEST-PLAN.md 4.10: S2 the count authority, S1 types only, typing recovery at `TYPE_SPEED` with the second sample at P1, UNKNOWN fired only when both piece checks pass, 4 held stops the intake and closes the mouth by the shovel GATE, REJECT on opponent NECTAR, JAM_CLEAR on a `JamWatch` JAM), **`PassMeterTest`**, **`S2HealthTest`** (stuck clear and stuck blocked, `S2_FAULT`, cap 3, FLOWER pulls refused) | SUPER |
| **`GateCrankTest`** (the gate crank recovery tests): open-loop phase from the calibrated rate; re-phase on each S2 edge; timeout at 1.5 x nominal marks the shot suspect; recovery in order: finish the turn slowly, reverse the indexer briefly and retry once, then `GATE_FAULT` (no feeding until re-phased); a longer first timeout when the phase is unknown after a restart; each step on a stepped clock | SUPER |
| **`FireMachineTest`** (one gate turn per ball; the shot marked by the S2 edge plus the wheel dip; RECOVER waits for the wheel band; ABORT the moment the gate fails; the feed window and `noteFired` events published for the solver; `DriftLead.stillEnough` gates the preset and hand shots), **`AimMachineTest`** (TRACKING only with a valid zero and a ball held or SCORE asked; READY inside every band; the turret commanded on the led track `psiC - psiDotFF tau`) | SUPER |
| **`LiftMachineTest`** (moves only with the shovel STOW or GATE and no ball between S2 and the wheels; ZERO_UNKNOWN and REZERO after START only), **`ShovelMachineTest`** (section 5: every state and refusal, the docked-moves rule, the staged drain, the seat reference, FLOWER only), **`ShovelV2ValuesTest`** (every shovel pose read from `QbTuning.Shovel`; nothing reads the v1 `QbConfig.Shovel.TILT_*` placeholders; no floor, scoop, ground, or pick name, with `ShovelOwnerTest`) | SUPER |
| **`InterlocksTest`**: each row of ARCHITECTURE.md 10.4 and each shovel row of section 5.3 alone refuses and names itself (`Refusal` code, logged once per episode) | SUPER |
| **`ClearanceFuzzTest`** (10,000 seeded request sequences, 500 loops each, mid-move interrupts, a stepped clock: no output ever enters a forbidden `ClearanceMap` cell; every legal move pair completes), **`ClearanceClampTest`** (the two clamps each read the other mechanism's measured position; table walks fail closed), **`ClearanceOpCountTest`** (64 cell checks or fewer per loop [est]) | SUPER |
| **`TurretZeroTest`** (the turret jump tests: offset stored, never an encoder write; the arithmetic repair of a jump to about 0 while still; INVALID on a jump while moving or with no last raw count; no false alarm through raw 0 at speed; the TeleOp INIT confirm on the -200 deg stop; the static expires) | SUPER |
| **`TurretRehomeTest`** (TEST-PLAN.md 4.10, every clause: WAIT_SAFE with no volley and no shot pending, the shovel at STOW or GATE (G20), the lift in the full-sweep band, not G403 or after 0:00; SEEK the -200 deg stop under `REHOME_POWER_MAX`; DETECT; SET; BACK_OFF to -185 deg; VERIFY by the tag residual; `REHOME_SUSPECT`, `REHOME_MISMATCH`, `REHOME_FAULT`; `ZERO_INVALID` and the orange LED meanwhile) | SUPER |
| **`JamRedundancyTest`** (every row of the ARCHITECTURE.md 7.2 J1 table for each EH motor; `JAM_SENSOR_DISAGREE`, `OVERCURRENT_STUCK`; nothing decided while the EH is quarantined; zero allocation) | SUPER |
| **`FaultRangeTest`** (the range latch per mechanism; clears only by a re-home after START or the next INIT confirm), **`DegradedModesTest`** (all 16 IOs missing or faulted: the allowed goals match ARCHITECTURE.md 7.2; 1,000 loops with no exception), **`EhLossGuardTest`** (on `EH_LOST`: lift, flywheel, intake, indexer, and shovel to safe holds, goals refused, the lift zero UNKNOWN, every EH-derived reading marked stale and never used as data, zeroed encoders included; on return: dirty outputs re-sent by M1's `HubBulk`, flywheel resumes, lift REZERO), **`WaitsHaveTimeoutsTest`** | SUPER |
| **`RuleGuardsTest`** (G402, G403, G404, G407 with the transitive FLOWER stack, G408, G409, G410, G417, G418: each scripted violation refused), `ShotRulesTest` still green with the margins read from `RuleGuards` | SUPER |
| **`TurretTest`** (field lock and feedforward, the `T_WORST` taper, never past +/-190 deg, the two CR servo outputs), **`TurretTrackingSimTest`** (tracking error within 1.0 deg at every moving-shot ladder level on the sim turret plant), **`ShooterTest`** (Kinetic FLYWHEEL control fed by `FlywheelSpeed`; the hood two-point feedback map, G10), **`LiftTest`**, **`IndexerTest`**, **`IntakeTest`**, **`ShovelTest`** (the only shovel writer; limp at INSERT and at the STOW seat) | SUPER |
| **`HealthReportTest`** (each ARCHITECTURE.md 7.1 example in its level with its fix text; `DISABLE_` flags listed; the shovel v2 values counted as one PLACEHOLDER line), **`GateTuningProgramTest`**, **`TurretTuningProgramTest`**, **`ShovelTuningProgramTest`** (declared keys only; X, B, BACK, and any undeclared key stop every output the same loop; the shovel tuning clamps DRAIN to the low and high setpoints in 0.25 deg steps and stores alpha) | SUPER |
| **`SuperZeroAllocTest`**: steps 9 and 11 allocate 0 bytes per loop after warm-up, except the ratcheted Kinetic `update` allowance | SUPER |
| **`BindingsTest`** (no control with two jobs in one OpMode, phase, and mode; every action a hold except Menu and the two picker presses; A, B, and Menu unused in INIT; labels 12 characters or fewer; golden sheet equal), **`ControlsCarryOverTest`**, **`BindingsKineticLabelsTest`**, **`ControlsDocsTest`** (`docs/CONTROLS.md` equals the generated text) | TELEOP |
| **`ModePickerTest`** (1 s holds in INIT; rumble and LED), **`StartChoiceTest`**, **`TargetPickerTest`**, **`RequestPriorityTest`** (the six rows of PORT-MAP.md 6.6), **`AutoScoreTest`**, **`AimAssistTest`**, **`ManualModeTest`** (the StarterBot Manual layout: RT fires the preset, D-pad steps presets, RS 1 s back), **`AssistsTest`** (RT score spot, LT FLOWER, D-pad park), **`AssistTakeoverTest`** and **`StickTakeoverTest`** (a hard push cancels every assist but the forced park) | TELEOP |
| **`ForcedParkTest`** (TEST-PLAN.md 4.15, every clause, hard: the cue at 1:00 by the earlier clock anchor, `forcedStart` and `cueStart` against hand values, PARK NOW 3 s before, the takeover loop, the sticks, RT, LT, D-pad down, and picker presses ignored while the rule stops, jam holds, reverse buttons, and HOLD FIRE act; lift down and shovel stowed first; the spot pick; RETARGET; no push over `PARK_PUSH_MAX_S`; trust LOST, `DISABLE_FORCED_PARK`, and the gamepad 2 View cancel give the cue only; intake off at 0:00.6, every output 0 at 0:00.3, at rest by 0:00), **`ParkTimerTest`**, **`ParkSpotsTest`** | TELEOP |
| **`StickShapingTest`**, **`TeleOpDriveMixerTest`** (field- and robot-centric, slow mode, skew compensation), **`SpeedBudgetTest`** (the lowest named limit wins, slewed, `Drive/LimitReason`), **`AccelCapsTest`** (from `AccelLimiterTest`: the robot-frame box per lift band under the user's 0.328 g and 0.284 g ceilings, keyed to the more careful of measured and target lift height), **`DriveToPoseTest`**, **`DockControllerTest`** (100 seeded sim docks inside the spec's lateral and yaw gates [est]) | TELEOP |
| **`LedPatternTest`** (priority order; at most 4 changes in any 1 s window over a whole sim match; the endgame cue and PARK NOW on time), **`FeedbackTest`** (the rumble table), **`DsScreenTest`** (12 lines or fewer, 5 Hz, one reused `StringBuilder`, 0 bytes per build), **`TeleOpZeroAllocTest`** (step 7 and the TeleOp drive step allocate 0 bytes) | TELEOP |
| **`BallWorldTest`** (capture, the 1-D path, S1 integration period, S2 edges exact to the physics step), **`GateCrankTruthTest`**, **`ShovelPlantV2Test`** (alpha, the INSERT shoes and STOW pads as hard stops, the slip hub, feedback), **`FlowerDrainTest`** (balls leave the bed only while tilted with the roller on), **`RefereeTest`** (Table 10-2 subset and the foul flags), **`SimDriverTest`** (presses only through `GamepadIOSim`, seeded reaction delay and stick noise) | SIM |
| **`RobotSuperWiringTest`** (step 7 runs `RequestSource`, step 9 the superstructure, step 11 the mechanisms; safe defaults first; `PhaseGuard` drops only the mechanisms on a throw), **`InitNoMotionTest`** (a whole INIT in the sim sends only zero drive power, the LED, rumble, and slow writes), **`ShotInputsFromSuperTest`** (the M4 "unknown" sources now filled: ball staged and piece, gate phase and fault, lift state, turret zero, hood feedback, hold-fire, the fire mode; the feed window and `noteFired` applied one loop later, replay-exact), `RobotShotWiringTest` updated, `UpdateOrderTest`, `TunableReadsTest` (superstructure and teleop read tunables through the view), new `OpModeShellTest` (`QbTeleOp`, `QbManualTeleOp`, the three tuning shells: 60 lines or fewer, delegate only), `NoStrayGyroZeroTest` still green, `MatchOpModeCompetitionTest`, `LogMetadataTest` (the health findings in the log header) | CORE B |

### 1.2 Sim gates (seeded; the match tests run once `SuperSimGate.WIRED` is true, CORE phase B)

| Gate | Package |
|---|---|
| **`TeleOpMatchSimTest`**: `teleop-autoscore-solo` with `SimDriver` `collectThenScore`, 5 seeds: every seed scores at least 4 balls in our CELL [est], no G403, G404, G407, G408, or G417 foul, no exception; `teleop-manual` (MANUAL presets) scores at least 1 per seed [est]; the referee report written | SIM (case), CORE B (wiring) |
| **`ForcedParkSimTest`** (`teleop-endgame-park-<from>`: far spot, lift up, a partner on the chosen spot, a FLOWER pull mid-drain at the takeover; `SimDriver` keeps pushing the sticks): parked and at rest by 0:00 in each | SIM, CORE B |
| **`EhLossSimTest`** (the EH-loss sim test): the RS-485 cable "pulled" mid-volley by the existing `HubLinkPlant`: no action on zeroed encoders, the lift zero UNKNOWN, no shots, drive and turret keep working, every non-probe loop under 40 ms; on return the flywheel resumes and the lift re-zeros | SIM, CORE B |
| **`GateFaultSimTest`** (a stuck crank: recovery steps, then `GATE_FAULT`), **`JamSimTest`** (a ball wedged in the lane: both sources, reverse burst, retry, fault after 3), **`FlowerPullSimTest`** (LT at a FLOWER: deploy, dock, seat, staged drain, 4 counted with the transitive stack, back off, GATE; refusals with a ball held or a pocket not known empty) | SIM, CORE B |

### 1.3 Budgets and closing gates (CORE phase B)

- **`TxBudgetTest`** for every superstructure state (G28): the TEST-PLAN.md 3.4 cases with exact counts in
  `tx-golden.json` (INIT, IDLE, DRIVING_QUIET kept; BUSY, COLLECT, FLOWER_DOCK, PARK, EH_LOST, TURRET_REHOME,
  BUSY_IMU_BURST, COLLECT_BURST new; JAM_SUSPECT only if FL-01 shows the over-current bit outside the bulk data),
  re-recorded once now that the turret and flywheel controllers exist (M1 handoff), each under its ceiling; plus
  **`SuperStateTxSweepTest`**, which drives every sub-machine state at least once and checks the ceilings (no golden
  per state).
- **`CpuBudgetTest`** rows 9 (superstructure and clearance, 0.3 ms hub p95) and 11 (mechanism controllers, 0.4 ms);
  **`ZeroAllocTest`** with `busy-shot-intake-wall` (TEST-PLAN.md 3.6, the M4 G19 handoff), the Kinetic `update`
  allowance ratcheted in `kinetic-alloc.json`; `BudgetHarness` scenarios for each 3.4 case.
- **Goldens**: `ReplayParityTest` bit for bit with the superstructure running; `g00-m1-square` re-recorded once with
  a reason (new log entries and tunables); a new `g03-m5-teleop` golden (a short scripted TeleOp with a volley).
- Every M1 to M4 test still green; `python tools/qbdata/emit.py --check`; `python tools/kinetic/pin.py --check`;
  nothing under `QueenBee/**/com/kinetic` or `docs/design/` changed; `python tools/guards/check_public.py` clean
  except the one known pinned-Kinetic warning (`KineticProject.java`); no field-CAD number, no endgame-flower number,
  and no shovel-spec number derived from the official FLOWER file in any tracked file; `sh tools/precheck` green;
  `docs/m5/BRINGUP-TUNING.md` and `docs/m5/M5-REPORT.md` written.

## 2. Start state, order of work, and ownership

**Start state.** `main` at `343be98` with M2, M3, and M4 staged, not committed. **Commit M2, M3, and M4 first** (the
main session); M5 starts from that commit. The shared-file warning of M2 and M4 stands: `sim/MatchRunner`,
`GoldenRuns`, `arch/*`, and `budget/*` belong to CORE; SIM puts its new work in `sim/ball/` and `sim/teleop/`.

```
CORE phase A (serial: contracts, tunables, IO and config changes)  ->  SUPER  \
                                                                       TELEOP  >  (parallel, disjoint files)  ->  CORE phase B (serial)
                                                                       SIM    /
```

1. **CORE phase A** (section 3): the shared contracts (`Goal`, `Requests`, `RequestSource`, `SuperState`,
   `SuperStep`, `Refusal`, `ShovelPose`, `TeleOpMode`, `BallQueue`), every M5 tunable in `QbTuning` (shovel v2 values
   [VERIFY SHOVEL-v2]), the `ShovelOutputs` limp field, the v2 clearance rules in `data/carried.json` regenerated by
   `emit.py`, the `KineticPort.mechanismControl` factory, `RobotState.sup` and `RobotState.requests`, and
   `SuperSimGate`. Ends green. The main session commits it.
2. **SUPER**, **TELEOP**, and **SIM** start from that commit, each in its own git worktree inside `code/`
   (`code/.worktrees/m5-super`, `m5-teleop`, `m5-sim`; copy `QueenBee/local.properties` into each). Workers never
   commit; the main session merges each diff. They talk only through CORE's contracts: TELEOP writes `Requests` and
   reads `SuperState`; SUPER reads `Requests` and writes `SuperState` and the outputs; SIM drives the robot only
   through `GamepadIOSim` and the plants.
3. **CORE phase B** (section 7) runs after the merges: the wiring into `Robot`, the M5 sources into `ShotStep`, the
   OpModes, Kinetic and logging, the budgets and goldens, `SuperSimGate.WIRED = true`, and the report.

Handoffs: a package that needs a change in another package's file writes it to `docs/m5/handoffs-<package>.md`;
CORE phase B applies them. A package that needs a new tunable writes it there too (CORE A adds every tunable the
specs name, so this should be rare).

### 2.1 The bring-up set (built, tested, and reviewed first)

Inside each parallel package, this set comes first and is handed to review before the rest, so the main session can
merge a bring-up build early (ARCHITECTURE.md 22 "4-week" order):

- **SUPER:** the mechanism controllers (`subsystems/Turret`, `Shooter`, `Lift`, `Indexer`, `Intake`), `TurretZero`,
  `JamWatch`, `RangeLatch`, `EhLossGuard`, `S2Health`, `IndexMachine`, `GateCrank`, `FireMachine` (MANUAL preset and
  hand shot first), `LiftMachine`, `Interlocks`, `ClearanceClamp`, `DegradedModes`, `HealthReport`, `Superstructure`
  with the shovel held at its safe default, and the three tuning programs. Then `AimMachine` for AUTO_SCORE and
  AIM_ASSIST, `TurretRehome`, `RuleGuards`, and `ShovelMachine`.
- **TELEOP:** `Bindings`, `DriverIntent`, `ModePicker`, `StartChoice`, `TeleOpDriveMixer` with stick shaping,
  `SpeedBudget`, `AccelCaps`, `TeleOpDrive` (sticks and MANUAL), `Leds`, `Feedback`, `DsScreen`. Then the assists,
  `TargetPicker`, `ForcedPark`, `ParkTimer`, `ParkSpots`, `DockController`.
- **CORE phase B** can wire a bring-up build (MANUAL TeleOp, the tuning OpModes, the health report) before the rest of
  SUPER and TELEOP lands; if it does, it records which tests ran in that intermediate step.

## 3. CORE phase A: contracts, tunables, IO and config (serial, first)

`generated/*`, `docs/config-report.md`, `docs/HARDWARE.md`, `QueenBee/robot-config/QueenBee.xml`, and
`assets/kinetic/kinetic.project.json` change only through `emit.py` (never by hand). No package edits
`QueenBee/**/com/kinetic/**`, `docs/design/**`, `data/field.json` (M5 needs no new field key, G13 and G16),
`data/fieldlab.json`, `data/measured.json`, or any CAD file, and no package imports or runs a CAD module.

### 3.1 Shared contracts (pure, SI, preallocated, with `write(LogRecord)` and `read`)

- `superstructure/Goal`: IDLE, COLLECT, HOLD, SCORE, FLOWER, PARK, EJECT_INDEXER, EJECT_FLYWHEEL, EJECT_ROLLER,
  GENTLE_REVERSE, MANUAL, CHECK (ARCHITECTURE.md 10.1).
- `superstructure/Requests`: this loop's asks with their sources (DRIVER, ASSIST, FORCED_PARK, RULE, FAULT, AUTO):
  one goal by the fixed priority of PORT-MAP.md 6.6 (`ask(goal, source)`; the arbitration lives here, so SUPER and
  TELEOP share one table), the hold flags (hold fire, the jam and reverse holds), the fire request (AUTO_SCORE
  auto-fire, AIM_ASSIST RT, MANUAL RT, the D-pad up hand shot), the MANUAL presets and lift hold, the shovel request
  (none, FLOWER pull, MANUAL shovel by hand), the TeleOp mode, the target pick, the INIT confirm (turret zero and
  gyro), and the ball-count entry. Cleared each loop.
- `superstructure/RequestSource`: `update(Inputs, RobotState, LoopContext, Requests)`, `NONE` (G7).
- `superstructure/SuperState`: the state of each sub-machine (nested enums `Index`, `Gate`, `Fire`, `Aim`, `Lift`,
  `Shovel`, `Zero`, `Rehome`, one `Jam` record per EH motor), the ball count and `BallQueue`, the pocket states, the
  fault flags (`GATE_FAULT`, `S2_FAULT`, `EH_LOST`, range latches), the newest `Refusal` per goal, the LED and rumble
  requests the machines raise, the fire events (feed window open, ball fired, piece, time), and the turret and lift
  zeros for localization.
- `superstructure/SuperStep`: `update(Inputs, RobotState, Requests, LoopContext, Outputs)` for step 9 and
  `mechanisms(...)` for step 11; `NONE` keeps the safe defaults.
- `superstructure/Refusal`: every interlock and rule refusal by name with an `int` code (ARCHITECTURE.md 10.4 rows,
  section 5.3 shovel rows, `RuleGuards` rules).
- `superstructure/ShovelPose`: STOW, GATE, SWEEP, INSERT, DRAIN (the clearance-map axis, G4).
- `teleop/TeleOpMode`: AUTO_SCORE, AIM_ASSIST, MANUAL.
- `game/BallQueue` (from `BallCounter`'s queue part): up to 4 typed balls in physical order with entry time and source.

### 3.2 Tunables (`config/QbTuning`)

Every value of the specs below with its start value, range, and mark (`// TUNE`, `// MEASURE`, `// VERIFY`):
`Super` (goal timeouts), `Index` (`TYPE_SPEED`, debounce times, the purge check), `Gate` (calibrated servo rate,
nominal turn times, the 1.5 x timeout, the first-feed factor, recovery speeds), `Fire` (dip window, recover band),
`Aim` (bands), `Lift` (profile, gravity, the CG2 soft limits, end-of-travel cap, re-zero power, `AUTO_RAISE` false),
`Turret` (`REHOME_*` of ARCHITECTURE.md 7.3, `HANDOFF_RAW_TOL`, taper), `Jam` (`JAM_*`, `UNJAM_MAX_POWER` 0.5),
`Hood` (`FB_V_AT_MIN`, `FB_V_AT_MAX` [MEASURE], G10), `TeleOp` (stick shaping, skew `tau`, `SpeedBudget` limits,
the robot-frame `AccelCaps` box), `Assist` (`PARK_MARGIN_TELE_S` 1.5, `PARK_CUE_LEAD_S` 3.0, `PARK_PUSH_MAX_S` 1.0,
`TIME_P90_FACTOR` 1.15, `SCORE_SPOT_RANGE_M` and bearings, picker clear time 10 s), `Shovel` (section 5.4, every
value [VERIFY SHOVEL-v2]), the `DISABLE_` pit switches (`DISABLE_LIFT`, `DISABLE_SHOVEL`, `DISABLE_WEBCAM`,
`DISABLE_FORCED_PARK`, and one per other mechanism), and `Shot.MECH_MAX_AGE_S` (M4 handoff). Limits and geometry set
`whileRunning = false`.

### 3.3 IO, config data, Kinetic seam, and state

- `io/ShovelOutputs` gains `pwmEnabled` (false = limp, no signal: the seat at INSERT and at STOW, spec 8.1 and F6;
  R203), logged; `io/hardware/ShovelIOHardware` disables and enables PWM through `SlowWriteQueue` on change. The sim IO
  follows in SIM (G19).
- `data/carried.json` `clearance_interim`: the shovel axis becomes the v2 poses (STOW, GATE, SWEEP, INSERT, DRAIN);
  CI-1 applies to SWEEP, INSERT, and DRAIN; the v1 visor rules CI-2 and CI-3 are removed (the code never moves the
  visor, G3); the rule texts cite SHOVEL-SPEC-v2 as provisional [VERIFY SHOVEL-v2]. `python tools/qbdata/emit.py`
  regenerates `ClearanceMap` (and the hash-only lines of the other outputs).
- `core/KineticPort.mechanismControl(name, type)` (default a plain `KineticMechanismControl`; `KineticPortLive` uses
  `Kinetic.mechanismControl` so the app's pages find it), with `CountingKineticPort` and `SimKineticPort` (G22).
- `RobotState.sup` (`SuperState`) and `RobotState.requests` (`Requests`); `RobotHooks.requests` (`RequestSource`,
  default `NONE`).
- `QueenBee/TeamCode/build.gradle`: `systemProperty` `qb.writeControls` (the `docs/CONTROLS.md` and golden sheet
  writer, G26).
- `T/sim/teleop/SuperSimGate`: `WIRED = false` until phase B.

## 4. SUPER: sub-machines, interlocks, clearance, zero and re-home, jams, faults, mechanism controllers (parallel; bring-up set first)

| Class | Spec | Key behavior |
|---|---|---|
| `superstructure/Superstructure` | ARCH 10, 5.1 step 9 | Implements `SuperStep`: reads `Requests`, runs `RuleGuards`, `DegradedModes`, `EhLossGuard`, the five sub-machines plus `GateCrank`, `TurretZero`, `TurretRehome`, `Interlocks`, and the two `ClearanceClamp` passes, then sets mechanism setpoints; every machine starts from safe defaults each loop and overrides only what its state names; handovers on measured state, every wait with a timeout |
| `superstructure/Mechanisms` | KINETIC-PLAN 11.1, step 11 | The controllers' `update(pos, vel, batteryV, dt)` with the measured, uncapped `dt`; outputs into `Outputs` |
| `IndexMachine`, `PassMeter`, `S2Health` | ARCH 10.2, 7.2 | From `BallCounter`, `IndexerLogic`, `IntakeLogic`, `PurgeCheck`, `PassMeter`: EMPTY, COLLECTING, TYPING, STAGING, HOLDING(n), REJECT, JAM_CLEAR; S2 counts, S1 types (majority vote, second sample at P1); the unknown-count purge check; at 4 held asks the shovel for GATE (G3) |
| `GateCrank` | ARCH 10.3 | Phase estimate, S2 re-phase, timeout, recovery, `GATE_FAULT`; CH servo 3 continuous |
| `FireMachine` | ARCH 10.2, SHOT-PHYSICS 12 | IDLE, FEED_ONE, RECOVER, DONE, ABORT; feeds on `RobotState.fire`'s permit for the current fire request; the dip cross-check (from `DipDetector`); publishes the feed window and fired events in `SuperState` (G8); no feed while the shovel is out of STOW and GATE (G21) |
| `AimMachine` | ARCH 10.2 | STOWED, TRACKING, READY, BLOCKED; turret on the led track, hood, wheel, lift from `ShotSolution`; MANUAL and hand-shot presets from `QbTuning.Shot.PRESET_*` with the turret at 0 deg |
| `LiftMachine` | ARCH 10.2, 7.3 | From `LiftLogic`: DOWN, MOVING, UP, ZERO_UNKNOWN, REZERO (after START only, stall on the bottom stop); moves only with the shovel STOW or GATE; `AUTO_RAISE` off (G11); MANUAL D-pad right hold under 0.3 m/s |
| `ShovelMachine` | section 5 | The v2 machine, FLOWER only |
| `TurretZero`, `TurretRehome` | ARCH 7.3 | Adapt `TurretZero`, `TurretStallWatch`, `TurretHoming`: offset zero, jump watch, arithmetic repair, the TeleOp INIT confirm on the -200 deg stop, the static hand-off check; the A5 re-home state machine |
| `JamWatch` | ARCH 7.2 (J1) | One per EH motor (intake, indexer, lift, flywheel): E and C sources, arming from `PowerModel` stall current, the result table, disagreement count, `OVERCURRENT_STUCK`; drives JAM_CLEAR and the reverse burst |
| `RangeLatch` | ARCH 7.2 | `FAULT_RANGE` per mechanism |
| `DegradedModes`, `EhLossGuard` | ARCH 7.2 | Goals each missing or faulted device blocks; the EH-loss holds and "stale, never data" rule; resume and re-zero |
| `Interlocks`, `ClearanceClamp` | ARCH 10.4, 10.5 | The one interlock table (each refusal named, logged once per episode); two clamps over `ClearanceMap` reading the other mechanism's measured position, failing closed |
| `game/RuleGuards`; `shot/ShotRules` (margins only) | ARCH 21, M4 G5 | G402 to G418 checks; `ShotRules` reads `AUTO_LAST_GATE_S` and `END_STOP_MARGIN_S` from `RuleGuards` |
| `subsystems/Turret`, `Shooter`, `Lift`, `Indexer`, `Intake`, `Shovel`; `FlywheelSpeed` (kept) | KINETIC-PLAN 11.1, 11.2 | Kinetic TURRET (not `continuous()`, `softLimits(-190, 190)`, `TurretWrap`, field-lock feedforward, `T_WORST` taper, split to two CR servos), FLYWHEEL (windowed speed in), LIFT (profile, STATIC gravity), two ROLLERs; the hood map (G10); `Shovel` is the only `ShovelOutputs` writer; `TurretController` retires |
| `core/HealthReport` | ARCH 7.1 | FATAL, WARNING, PLACEHOLDER with fix text; `DISABLE_` flags; the shovel v2 PLACEHOLDER line; START refused on FATAL (the shell asks it) |
| `check/GateTuningProgram`, `TurretTuningProgram`, `ShovelTuningProgram` | PORT-MAP 6.5 | Pure programs behind the tuning shells (G30): gate rate and phase mark; turret steps and sweep on blocks (Kinetic request G7 adapter); shovel v2 DRAIN tuning per spec 8.3 |

Retired by SUPER (deletions listed for the main session): `superstructure/{BallCounter, DipDetector, IndexerLogic,
IntakeLogic, LiftLogic, PurgeCheck, TurretHoming, TurretStallWatch}.java`, `subsystems/TurretController.java`, and
their tests, each replaced by the adapted class and test (`@PortedFrom` moved).

`docs/m5/BRINGUP-TUNING.md` (SUPER): the one-person tuning order for the 4-week build, robot on blocks first, the user
present for anything that moves: drive (Kinetic Drive Tuning goals, KB ids), intake and indexer rollers (direction,
jam thresholds, `TYPE_SPEED`, S1 and S2 debounce), gate crank (QB Gate Tuning), flywheel (Kinetic flywheel goals
kS, kV, kA, at-speed band), hood (servo range check, the two-point map), turret (QB Turret Tuning, then the field-lock
`kV`), lift (Kinetic lift goals), MANUAL presets, then the shovel v2 (QB Shovel Tuning, the field angle procedure of
spec 8.3) [VERIFY SHOVEL-v2]. Each step names the tunable it writes and its acceptance.

## 5. The shovel v2 sub-machine (SUPER; every number [VERIFY SHOVEL-v2])

### 5.1 Poses and states

The user's three poses are the top level; DEPLOY carries the FLOWER release. Alpha is the bail angle of the spec
(0 = INSERT on its shoes, 180 = STOW on its pads); the servo command is `(STOW_ALPHA - alpha) / SHAFT_PER_SERVO`
servo degrees from the STOW contact, mapped to servo units by `Shovel.SERVO_DEG_PER_UNIT` [VERIFY the Axon's
programmed range].

| State | Pose | Entered when | Does |
|---|---|---|---|
| STOW | alpha 180 | Default with 0 balls and no pull; after the forced park's retract | Commands the STOW contact, seats (feedback still for the seat time), re-reads the reference, then limp (PWM off). The mouth is open |
| TO_GATE, GATE | alpha 29 | 4 held (G407); an opponent NECTAR at the mouth (G408); driving with balls aboard; a pocket holds a ball and the robot drives | The mouth closed (the visor's old job, G3). Never while docked |
| DEPLOY: SWEEP_OUT | STOW or GATE to INSERT | A FLOWER pull asked (LT, or MANUAL shovel by hand) and every deploy gate passes (5.3) | Swings the bail forward and down over the front face |
| DEPLOY: DOCK | INSERT | Swept out | Hands `DockController` (TELEOP) the dock target; waits for contact |
| DEPLOY: SEAT | INSERT | Docked within the lateral and yaw gates | Drives the bail down at the low seat power until the feedback is still for the seat time, reads the INSERT reference, goes limp |
| DEPLOY: DRAIN | DRAIN alpha from the reference | Seated, roller on first | The staged drain: tilt to the stored DRAIN angle with no overshoot; no ball at the roller in the stage wait: step up one stage (to the cap first, then up to the staged ceiling); logs the step that started the stack; S2 counts each ball |
| DEPLOY: HOLD | where it is | LT released (U1), 4 held, the webcam abort, or the forced park's preemption | No bail motion except DRAIN to INSERT |
| DEPLOY: BACK_OFF | INSERT | From HOLD, or after the drain | Asks the drive to back off to the deploy standoff (the front range shows it); the only docked move is DRAIN to INSERT |
| DEPLOY: SWEEP_IN | INSERT to GATE (balls aboard) or STOW (empty) | The standoff reached | Returns to the default pose |
| FAULT | hold, limp | Feedback missing or out of its band, a seat or move timeout, a slipped hub seen at the next reference | `FAULT_RANGE` latch rules; goals refused; Driver Station line |
| TUNE | any (tuning program only) | QB Shovel Tuning | Spec 8.3; never in a match OpMode |

Spec state names (STOWED, DEPLOY, INSERT, DOCK, DRAIN, HOLD, GATE, STOW, ABORT, TUNE) and the v1 names of ARCHITECTURE.md
10.2 (STOW, DEPLOY, DOCK, INSERT, DRAIN, RETRACT, FAULT) map onto these (G2): ABORT is HOLD then BACK_OFF then
SWEEP_IN; RETRACT is SWEEP_IN.

### 5.2 Rule checks (kept from ARCHITECTURE.md 10.2 and 10.4)

The pull runs only at a FLOWER (the target must be a FLOWER from `FieldConfig`; no task, assist, or mode uses the
shovel as a floor intake), only with 0 balls held (G407 transitive), POLLEN only from the bottom and never forcing
NECTAR out (G418), not from a column with opponent NECTAR (QA-04), not in the last 60 s plus the margin (QA-05 open),
with `FLOWER_PULL_ENABLED` true and, under `MATCH_LOCK`, `Shovel.PULL_BENCH_PASSED` true (G35).

### 5.3 Interlocks with the intake and the turret

| Interlock | Rule |
|---|---|
| Deploy gate | SWEEP_OUT and SWEEP_IN only with the FLOWER at least the spec's deploy standoff farther out than docked, plus the front sensor's tolerance, from the front range reading; in TeleOp the LT hold stands for the "no loose ball in the sweep" check until the webcam detector exists (G17) |
| Docked moves | While DOCK, SEAT, DRAIN, HOLD, or BACK_OFF: the only bail move is DRAIN to INSERT; GATE never while docked |
| Dock gate | SEAT only within the spec's lateral offset (50 mm) and yaw (2 deg) gates |
| Corner pockets | No SEAT or DRAIN unless both corner pockets are known empty (spec decision 18.4 (a), G18) |
| Intake: mouth | COLLECT needs STOW (mouth open); the reverse holds A and X move a GATE shovel to STOW first when not docked; at 4 held or an opponent NECTAR at the mouth the shovel goes to GATE (or HOLD then BACK_OFF when docked) |
| Intake: drain | DRAIN only with the intake roller running forward first (staged drain); the roller stays on until SWEEP_IN; JAM on the roller stops the drain at HOLD |
| Intake: count | The count gate stays in code while touching the FLOWER: 4 or fewer, through the stack |
| Lift | SWEEP, INSERT, and DRAIN need the lift down (clearance rule CI-1); the lift moves only with STOW or GATE |
| Turret: re-home | `TurretRehome` waits unless the shovel is STOW or GATE (G20) |
| Turret: aim | Every turret angle is allowed at every shovel pose with the lift down (the spec's sweep keeps clear of the turret group) [VERIFY SHOVEL-v2 against the CAD clearance grid, CG4] |
| Turret: shots | No feed while the shovel is SWEEP, INSERT, or DRAIN, or in any docked sub-state for a pull; GATE is not a shot obstacle (G21) |
| Lob dock | The FLOWER lob docks with the shovel at STOW only |
| Forced park | At the takeover: a pull before SEAT is cancelled (SWEEP_IN); after SEAT the drain finishes only if it fits before `forcedStart` (AUTO-PLANNER.md 12.3), else HOLD, BACK_OFF, SWEEP_IN at once |
| Pit switch | `DISABLE_SHOVEL`: the shovel stays limp at STOW and every FLOWER pull is refused |

### 5.4 `QbTuning.Shovel` (every value [VERIFY SHOVEL-v2], from SHOVEL-SPEC-v2 sections 1, 5, 8, and 16)

`STOW_ALPHA_DEG` 180, `GATE_ALPHA_DEG` 29, `INSERT_ALPHA_DEG` 0, `SHAFT_PER_SERVO` 1.1, `SERVO_DEG_PER_UNIT`
[VERIFY Axon range], the DRAIN default set (`DRAIN_LOW_DEG` 8.5, `DRAIN_DEG` 9.0 [TUNE on the field],
`DRAIN_HIGH_DEG` 9.3, `DRAIN_CAP_DEG` 10.0), `DRAIN_STAGE_STEP_DEG` 1.0, `DRAIN_STAGE_MAX_DEG` 13.0 (a code constant,
not tuned), `DRAIN_STAGE_WAIT_S` 0.4, `RIDING_BRACKET_SET` false (the spec's case-B set, [MEASURE] on our FLOWER),
`SEAT_STILL_S` 0.15, the seat power, `TUNE_STEP_DEG` 0.25, `DOCK_LATERAL_TOL_M` 0.050, `DOCK_YAW_TOL_DEG` 2.0,
`DEPLOY_STANDOFF_M` (the spec's standoff) plus `FRONT_SENSOR_TOL_M` [MEASURE], `DOCK_AXIS_OFFSET_M` [MEASURE on our
FLOWER] (G16), move timeouts from the spec's stow and deploy time [est] plus margins, the feedback map (volts at the
STOW contact and at INSERT, re-read each seat) and its fault band, and `PULL_BENCH_PASSED` false [MEASURE F1]. No
number derived from the official FLOWER file is written (the dock depth and the standoff distance are measured on
our own FLOWER).

## 6. TELEOP: bindings, modes, drive, assists, forced park, feedback (parallel; bring-up set first)

| Class | Spec | Key behavior |
|---|---|---|
| `config/Bindings` | PORT-MAP 6.1 to 6.5 | The one controls table as Java rows (OpMode, phase, mode, control, pad, kind, job, label, booklet text, StarterBot job); the only class that reads gamepads; `labels(mode)` for `Kinetic.controls`; writes `docs/CONTROLS.md` and the golden sheet under `qb.writeControls` (G26). Replaces `config/Controls` and `ControlSheet` |
| `teleop/DriverIntent` | ARCH 12, PORT-MAP 6.2, 6.6 | The `RequestSource` for TeleOp: `Bindings` to `Requests` with holds, the 1 s holds, Menu and picker presses; INIT jobs (6.3) |
| `teleop/ModePicker`, `StartChoice`, `TargetPicker` | PORT-MAP 6.3, 6.2.6 | Replace `teleop/Mode` and `ModeSelector`; mode by 1 s hold (default AUTO_SCORE), RS 1 s to MANUAL and back (P2); start pose NONE or START PLACE (G25); the gamepad 2 picker (LB previous, RB next, 10 s clear, clear on action end) |
| `teleop/Assists`, `ShotSpots` | PORT-MAP 6.2, 8.2, 8.3; AUTO-PLANNER 17 | RT score spot (G14), LT FLOWER pull with `DockController` (G15), D-pad park; stick takeover except the forced park; pose-driven assists refuse on the auto-spin conditions (G24) |
| `teleop/ForcedPark`, `ParkTimer`, `ParkSpotChooser`; `game/ParkSpots` | AUTO-PLANNER 12.3 | OFF, ARMED, CUE, TAKEOVER, DRIVING, RETARGET, PARKED, STOPPED, UNAVAILABLE; the time estimate and route of G12; the three spots of G13; the U2a cancel |
| `teleop/TeleOpDrive` | ARCH 12 | The TeleOp `DriveStep`: forced park, then the assist, then the sticks; then `SpeedBudget` and `AccelCaps` last; `PedroBridge` stays the AUTO step (G23) |
| `drive/TeleOpDriveMixer`, `SpeedBudget`, `AccelCaps`, `DriveToPose`, `DockController` | PORT-MAP 6.1, 8.1, 8.2 | Stick shaping and skew compensation; named speed limits; the robot-frame cap box (from `AccelLimiter`); approach angle plus straight-in radius (from `GoToPose`, which stays for the AUTO skeleton until M6); the v2 dock (G16) |
| `subsystems/Leds`, `LedPattern`; `teleop/Feedback`; `telemetry/DsScreen` | PORT-MAP 6.7 | The light table (first match wins, at most 4 changes per second), the rumble table, the six Driver Station lines at 5 Hz with one `StringBuilder`; the INIT screen adds the gyro line, the turret zero state, the shot-surface line, and the `DISABLE_` flags in red |
| `teleop/TeleOpProgram` | ARCH 14 item 1 | The pure program the `QbTeleOp` and `QbManualTeleOp` shells delegate to (INIT screen, START refusal on FATAL, mode, stop) |

Retired by TELEOP: `config/{Controls, ControlSheet}.java`, `teleop/{Mode, ModeSelector}.java`,
`drive/AccelLimiter.java`, and their tests (adapted into `BindingsTest`, `ModePickerTest`, `AccelCapsTest`). The
frozen StarterBot controls table for `ControlsCarryOverTest` is transcribed once into
`src/test/resources/controls/starterbot-controls-<commit>.json` from the read-only StarterBot repo, with its commit
(G27).

## 7. CORE phase B: wiring and closing (serial, last)

1. `Robot`: step 7 runs `hooks.requests` (TeleOp: `DriverIntent` with `ForcedPark`); step 9 the superstructure after
   the safe defaults and the localization requests; step 10 `TeleOpDrive` in TeleOp; step 11 the mechanisms; the LED
   and rumble from `Feedback`; staggered enables kept. `Robot.create` (production wiring) builds `Parts`, the
   superstructure, and the hooks for each OpMode kind.
2. `ShotStep`: fills the M4 "unknown" sources from `SuperState` (ball staged and piece, gate phase and fault, lift
   state and height, turret zero, hood feedback, hold-fire), takes the `FireMode` from `Requests` (G9), applies last
   loop's feed window and `noteFired` events (G8), reads `MECH_MAX_AGE_S` from `ShotParams`. `LocalizationStep`:
   `setMechanismZeros` from `TurretZero` and `LiftMachine` (M3 handoff; closes M3 S13).
3. OpModes: `QbTeleOp` and the new `QbManualTeleOp` (P7), shells of 60 lines or fewer over `TeleOpProgram`, build
   `HardwareParts`, `KineticPortLive`, and `Robot`, implement `MatchSource`, show `health()` and the INIT lines,
   refuse START on FATAL, call `competitionMode(true)` under `MATCH_LOCK`; the threaded `ComputeWorker` started at
   INIT, the static `ShotSurfaceRebuild.Carry` with its `mutable-statics.txt` line, and `ShotSurfaceSource.fromStreams`
   on the asset manager (M4 handoffs); the three tuning shells under `opmodes/tuning/`.
4. Kinetic and logging: `KineticSetup` declares `Bindings.labels(mode)` at INIT and on a mode change only; the
   mechanism controls through the factory; `Publisher` adds `Super/*` topics, the servo `Measured`, `Setpoint`, and
   `AtTarget` roles, and the game counts (`heldCount`, `launchCount`); `InputRecorder` and `LogSchema` record
   `/Super/State` and `/Super/Requests` (written when changed, always in a key frame) and the health findings in the
   log header (M1 handoff).
5. Budgets: section 1.3; `BudgetHarness` scenarios; re-record `tx-golden.json` and the replay goldens with
   `-PupdateTxGolden` and `-PupdateGolden` and a reason; seed the Kinetic `update` allowance ratchet.
6. `SuperSimGate.WIRED = true`; run the whole suite, the PR sim set, and once the nightly set.
7. Retire `core/IntentSource` (replaced by `RequestSource`) with its `RobotHooks` field; apply the package handoffs.
8. `docs/m5/M5-REPORT.md`: results, the bring-up set status, budgets, deviations, open items.

## 8. Packages and file ownership

Paths are relative to `code/`. `M/` = `QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`,
`T/` = `QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/`, `R/` =
`QueenBee/TeamCode/src/test/resources/`. A file belongs to exactly one package.

| Package | Files |
|---|---|
| **CORE** (phase A, then phase B) | A: `M/superstructure/{Goal,Requests,RequestSource,SuperState,SuperStep,Refusal,ShovelPose}.java`; `M/teleop/TeleOpMode.java`; `M/game/BallQueue.java`; `M/config/QbTuning.java`; `M/RobotState.java`; `M/RobotHooks.java`; `M/core/KineticPort.java`; `M/kinetic/KineticPortLive.java`; `M/io/ShovelOutputs.java`; `M/io/hardware/ShovelIOHardware.java`; `data/carried.json`; `M/config/generated/{ClearanceMap,QbConfig,Ports,FieldConfig}.java` (regenerated); `T/config/generated/**` (regenerated and the map tests); `QueenBee/robot-config/QueenBee.xml`, `QueenBee/TeamCode/src/main/assets/kinetic/kinetic.project.json`, `docs/HARDWARE.md`, `docs/config-report.md` (emit outputs); `QueenBee/TeamCode/build.gradle`; `T/core/CountingKineticPort.java`; `T/sim/SimKineticPort.java`; `T/superstructure/{GoalPriorityTest,SuperStateLogTest,RequestsLogTest}.java`; `T/game/BallQueueTest.java`; `T/io/ShovelContractTest.java`; `T/kinetic/KineticPortMechanismTest.java`; `T/arch/{InputsRoundTripTest,MatchDefaultsTest,ArchitectureTest}.java`; `T/sim/teleop/SuperSimGate.java`. B: `M/Robot.java`; `M/RobotFactory.java` (new, `Robot.create`); `M/shot/{ShotStep,ShotParams,FireGate,ShotSurfaceRebuild}.java`; `M/localization/LocalizationStep.java`; `M/core/IntentSource.java` (removed); `M/opmodes/{QbTeleOp,QbManualTeleOp,QbAuto}.java`; `M/opmodes/tuning/{QbGateTuning,QbTurretTuning,QbShovelTuning}.java`; `M/kinetic/KineticSetup.java`; `M/telemetry/Publisher.java`; `M/config/Topics.java`; `M/logging/{InputRecorder,LogSchema}.java`; `T/budget/{BudgetHarness,TxBudgetTest,SuperStateTxSweepTest,CpuBudgetTest,ZeroAllocTest}.java`; `R/budget/**`; `R/replay/**`; `R/arch/mutable-statics.txt`; `T/replay/{ReplayHarness,ReplayParityTest}.java`; `T/sim/{MatchRunner,GoldenRuns}.java`; `T/arch/{UpdateOrderTest,TunableReadsTest,OpModeShellTest,MatchOpModeCompetitionTest,NoStrayGyroZeroTest}.java`; `T/logging/LogMetadataTest.java`; `T/superstructure/{RobotSuperWiringTest,InitNoMotionTest}.java`; `T/shot/{RobotShotWiringTest,ShotInputsFromSuperTest}.java`; `T/RobotLoopTest.java`; `docs/m5/M5-REPORT.md`; `docs/m5/handoffs-core.md` |
| **SUPER** | `M/superstructure/{Superstructure,Mechanisms,IndexMachine,PassMeter,S2Health,GateCrank,FireMachine,AimMachine,LiftMachine,ShovelMachine,TurretZero,TurretRehome,JamWatch,RangeLatch,DegradedModes,EhLossGuard,Interlocks,ClearanceClamp}.java`; removed `M/superstructure/{BallCounter,DipDetector,IndexerLogic,IntakeLogic,LiftLogic,PurgeCheck,TurretHoming,TurretStallWatch}.java`; `M/subsystems/{Turret,Shooter,Lift,Indexer,Intake,Shovel,FlywheelSpeed,ColorClassifier}.java`; removed `M/subsystems/TurretController.java`; `M/game/RuleGuards.java`; `M/shot/ShotRules.java`; `M/core/HealthReport.java`; `M/check/{GateTuningProgram,TurretTuningProgram,ShovelTuningProgram}.java`; `T/superstructure/**` except the CORE files above (new and adapted tests; removed `BallCounterTest`, `CountSafetyTest`, `IndexerLogicTest`, `IntakeLogicTest`, `LiftHomingTest`, `LiftLogicTest`, `TurretHomingTest` after their cases move); `T/subsystems/{TurretTest,TurretTrackingSimTest,ShooterTest,LiftTest,IndexerTest,IntakeTest,ShovelTest}.java`; `T/game/RuleGuardsTest.java`; `T/shot/ShotRulesTest.java`; `T/core/HealthReportTest.java`; `T/check/{GateTuningProgramTest,TurretTuningProgramTest,ShovelTuningProgramTest}.java`; `T/arch/ShovelOwnerTest.java`; `docs/m5/BRINGUP-TUNING.md`; `docs/m5/handoffs-super.md` |
| **TELEOP** | `M/config/Bindings.java`; removed `M/config/{Controls,ControlSheet}.java`; `M/teleop/{DriverIntent,ModePicker,StartChoice,TargetPicker,Assists,ShotSpots,ForcedPark,ParkTimer,ParkSpotChooser,TeleOpDrive,Feedback,TeleOpProgram}.java`; removed `M/teleop/{Mode,ModeSelector}.java`; `M/game/ParkSpots.java`; `M/drive/{TeleOpDriveMixer,SpeedBudget,AccelCaps,DriveToPose,DockController}.java`; removed `M/drive/AccelLimiter.java`; `M/subsystems/{Leds,LedPattern}.java`; `M/telemetry/DsScreen.java`; `docs/CONTROLS.md`; `R/controls/**`; `T/config/{BindingsTest,BindingsKineticLabelsTest,ControlsCarryOverTest,ControlsDocsTest}.java`; removed `T/config/ControlSheetTest.java`; `T/teleop/**`; removed `T/teleop/ModeSelectorTest.java`; `T/drive/{AccelCapsTest,TeleOpDriveMixerTest,StickShapingTest,SpeedBudgetTest,DriveToPoseTest,DockControllerTest,StickTakeoverTest}.java`; removed `T/drive/AccelLimiterTest.java`; `T/subsystems/LedPatternTest.java`; `T/telemetry/DsScreenTest.java`; `T/game/ParkSpotsTest.java`; `docs/m5/handoffs-teleop.md` |
| **SIM** | `T/sim/ball/**` (new: `BallWorld`, `FieldBalls`, `IntakeCapture`, `IndexerPath`, `S1Model`, `GateCrankTruth`, `FlowerDrain`, `Referee`, `HumanPlayer`, and their tests); `T/sim/teleop/**` except `SuperSimGate.java` (`SimDriver`, `DriverPolicy`, the scenarios `teleop-autoscore-solo`, `teleop-manual`, `teleop-endgame-park-<from>`, `teleop-eh-loss`, `teleop-gate-stuck`, `teleop-jam`, `teleop-flower-pull`, and the gated tests of 1.2); `T/sim/{SimWorld,SimParts,IndexerIOSim,IntakeIOSim,ShooterIOSim,ShovelIOSim,ShovelPlant,RollerPlant,FlywheelPlant,GamepadIOSim,HivePlant,Scenarios}.java`; `docs/m5/SIM-NIGHTLY-TRACE.md` (G33); `docs/m5/handoffs-sim.md` |

## 9. Design gaps and the choices made

| # | Where | What the design says | Choice for M5 | Why |
|---|---|---|---|---|
| G1 | ARCH 10.2, CONFIG-GEN 9.6 | Shovel values in `QbConfig` and `QbTuning` [WAIT SHOVEL-SPEC-v2] | Every shovel v2 value in `QbTuning.Shovel` (5.4), marked [VERIFY SHOVEL-v2]; `QbConfig.Shovel` (v1 placeholders) stays generated and unread (`ShovelV2ValuesTest`); the CAD approval moves the geometry into `data/` and `emit.py` | The spec is provisional; generated files change only through emit; the drain angle must be live-tunable on the field |
| G2 | Spec 16; ARCH 10.2 | Two state lists (spec, v1) | The user's STOW, GATE, DEPLOY at the top, DEPLOY sub-states, FAULT, TUNE (5.1); a mapping table for both lists | One machine that reads the same as the user's words |
| G3 | Spec decision 18.1; the task | GATE replaces the visor | No code commands the visor (`visorCommanded` stays false); GATE does the mouth-closed job; A and X move a GATE shovel to STOW first; the visor IO and `VisorHeight` stay until the CAD drops the part | The task names GATE as the ball gate; no IO change is needed to stop using the visor |
| G4 | CONFIG-GEN 9.6 | Interim clearance rules for v1 | `clearance_interim` takes the v2 poses; CI-1 on SWEEP, INSERT, DRAIN; CI-2 and CI-3 (visor) removed; no turret rule (the spec's sweep clears the turret group with the lift down) [VERIFY SHOVEL-v2 until CG4's clearance grid] | Data change through emit, the same path as M0 |
| G5 | ARCH 21 | `S2Health` in `io/hardware` | `superstructure/S2Health` (pure) | It must run in the sim and in replay, and it reads only logged inputs |
| G6 | M4 G5 | `RuleGuards` absorbs `ShotRules` | `game/RuleGuards` owns the match-rule checks and margins; `ShotRules` keeps the arc checks and reads the margins from it | One home per rule without moving M4's tested arc code |
| G7 | `core/IntentSource` | Step 7 intent, core cannot name `RobotState` | `superstructure/RequestSource` with `RobotState` and `Requests`; `IntentSource` retired in phase B | Assists and the forced park need the pose, time, and `SuperState` |
| G8 | M4 solve handoff | `FireMachine` calls `setFeedWindow` and `noteFired` | `FireMachine` publishes the events in `SuperState`; `ShotStep` applies them on the next loop (step 8 runs before step 9) | Keeps the step order and replays exactly; a one-loop latch delay is inside the volley window |
| G9 | M4 `ShotStep` | Gate mode fixed at AUTO_SCORE in TeleOp | The fire mode comes from `Requests` (AUTO_SCORE, AIM_ASSIST, MANUAL, HAND_SHOT) | The modes of ARCH 12 |
| G10 | M4 report 5.3 | Hood feedback needs the HOOD_MAP stamp group | Two-point map `QbTuning.Hood.FB_V_AT_MIN/MAX` [MEASURE] from the servo range check (KB-24); feedback invalid until both are set, so AUTO_SCORE and AIM_ASSIST refuse and MANUAL and the hand shot run on the hood command as their gate list allows | No CAD data for the map; bring-up must still shoot presets |
| G11 | SHOT-PHYSICS lift advice | The lift follows the solver's advice | `Lift.AUTO_RAISE` false [TUNE]: the lift stays down except the MANUAL D-pad right hold, until the drivers try it | Fewer moving parts during bring-up; M4's surfaces cover lift down |
| G12 | AUTO-PLANNER 12.3 | `T_park_p90` from `LegGraph` and `RoadPlanner`; `ParkSpotSearch` on the worker | `ParkTimer`: straight-line (or one keep-out corner) trapezoid at the `AccelCaps` limits times `TIME_P90_FACTOR`, plus lift-down, shovel retract, FLOWER exit, settle; the route straight or around one HIVE keep-out corner; no free spot: the nearest unblocked of the three. `LegGraph`, `RoadPlanner`, `ParkSpotSearch` stay M7 | They are planner pieces; the forced park must work in the 4-week build |
| G13 | AUTO-PLANNER 5.1 | Plow, Pmid, Phigh | `game/ParkSpots` derives them from `FieldConfig` (the LOADING ZONE keys, rail inset) and the robot size, flipped for BLUE; no new `field.json` key | Manual values only |
| G14 | PORT-MAP 8.5 | `ShotSpotPlanner` lanes and spots | `teleop/ShotSpots`: a short list at `SCORE_SPOT_RANGE_M` [TUNE] from our up CELL's aim point at three bearings [TUNE], filtered by the field and keep-outs; the full planner is M7 | M4 found a short real envelope; RT must still do something useful |
| G15 | PORT-MAP 6.2.1 (P1 accepted) | LT nearest of FLOWER, GARDEN corner, LOADING ZONE | M5 builds the FLOWER row; GARDEN corner (`CornerSweep`) and LOADING ZONE catch come with M7; the LT line says "nothing near" for them | Keeps the bring-up scope; P1 stays accepted |
| G16 | Spec 5, 16; PORT-MAP 8.2 | Dock depth from the dock plate and the FLOWER sockets | `DockController` targets the `FieldConfig` FLOWER axis less `Shovel.DOCK_AXIS_OFFSET_M` [MEASURE on our FLOWER], ends on contact (front range plus drive stall), gates lateral and yaw per spec F8; `ContactAnchors`' FLOWER dock anchor stays off | No field-CAD number may be used; M3 keeps the anchor off until the spec is approved |
| G17 | Spec 16 deploy gate | Webcam sees no loose ball in the sweep | TeleOp: the LT hold is the driver's visual check, logged `SWEEP_CLEAR_BY_DRIVER`; AUTO (M6, M7) refuses without the webcam detector | The webcam ball detector is a later milestone; failing closed would block every TeleOp pull |
| G18 | Spec decision 18.4 | Pockets: interlock (a) | No SEAT or DRAIN unless both pockets are known empty: left by S3, right by the INIT count entry or the AUTO hand-off (M6); unknown refuses with a Driver Station line [VERIFY] | The recommended option; fails closed |
| G19 | Spec 8.1, F6, R203 | Seat then limp; PWM off at STOW | `ShovelOutputs.pwmEnabled`; the hardware IO toggles PWM through `SlowWriteQueue`; the sim IO and plant model limp (SIM) | A limp servo needs an output the IO did not have |
| G20 | ARCH 7.3 | Re-home needs the shovel at STOW | STOW or GATE [VERIFY SHOVEL-v2] | GATE is the default pose with balls aboard, and the spec's sweep keeps clear of the turret group |
| G21 | M4 G9 | Shovel not an arc obstacle | No feed while the shovel is out of STOW and GATE; GATE is not an obstacle [VERIFY SHOVEL-v2]; the lob dock needs STOW | GATE sits low at the front; a moving or docked shovel must never meet a shot |
| G22 | KINETIC-PLAN 11.1 | `Kinetic.mechanismControl` in each subsystem | `KineticPort.mechanismControl` factory (live: Kinetic's registry; tests and sim: a plain controller) | Subsystems stay testable without the Kinetic core; the app pages still find the live ones |
| G23 | ARCH 12 | `PedroBridge` is the single drive owner | `TeleOpDrive` is the TeleOp drive step (sticks, assists by `DriveToPose`, forced park); `PedroBridge` stays the AUTO step; Pedro paths in TeleOp assists come with M6 | One owner per OpMode kind; no Pedro tuning needed to drive in TeleOp |
| G24 | AUTO-SPIN; LOCALIZATION 6.6 | Still-only gyro zero, heading cross-check, NaN guards | TeleOp INIT: the RS 1 s confirm arms `GyroGuard` (no fresh hand-off pose) and shows the gyro line; assists, dock, and forced park refuse with zero assist power on heading SUSPECT, HEADING_DISAGREE, ODOM_UNRELIABLE, or trust LOST (forced park UNAVAILABLE = cue only); sticks keep the IMU heading; non-finite mechanism readings are missing | The user's rule, applied to every place M5 touches INIT and pose |
| G25 | PORT-MAP 6.3 | Start pose NONE, AUTO, START PLACE | M5 builds NONE and START PLACE; AUTO (the hand-off) is M6; the turret zero is INVALID until the INIT confirm on the stop; the count is the INIT entry or UNKNOWN (purge check) | `Handoff` is M6 |
| G26 | PORT-MAP 6.1 | `Bindings` generated from one table | The table is Java data in `config/Bindings`; `docs/CONTROLS.md` and the golden sheet are written by a test under `-Pqb.writeControls=true`; the booklet is M8 | Same pattern as `qb.writeShotSurface` |
| G27 | PORT-MAP 6.8 | Frozen StarterBot table | Transcribed once from the read-only StarterBot repo into a JSON resource with its commit | Never edit the team repo; A1 allows the ported control table |
| G28 | TEST-PLAN 3.4 | `TxBudgetTest` per state | The 3.4 cases with exact goldens, plus `SuperStateTxSweepTest` (every sub-machine state visited, ceilings only) | A golden per state would churn on every tuning change |
| G29 | ARCH 7.2 | No action on zeroed encoders | `EhLossGuard` marks EH-derived readings stale and holds their consumers; the lift zero UNKNOWN; resume on fresh data | Makes the rule testable on its own and in the sim |
| G30 | PORT-MAP 6.5 | Tuning OpModes with the one button rule (`BetaPrompts` is M8) | Pure programs in `check/` with a local declared-key stop rule; thin SDK shells | Bring-up needs them now |
| G31 | ARCH 7.1 | PLACEHOLDER count | Adds one "Shovel v2 values provisional" line and the `FieldConfig.UNMEASURED_COUNT` line | Visible at INIT without a marker framework |
| G32 | ARCH 10.2, PORT-MAP 6.2.3 to 6.2.5 | Priority B items | Release-confirmed moves, indexer agitation, early requests, heading hold, intake seek, and turning about the turret axis are not in M5 | After the first calibration |
| G33 | M4 report 9.3 | Nightly moving-grid collapse | SIM traces it and writes `docs/m5/SIM-NIGHTLY-TRACE.md`; any fix to M4 files is a handoff | Out of M5's scope to change the shot gates |
| G34 | M4 report 5.3 | Static rebuild carry, threaded worker, asset streams | Done in CORE phase B with the OpMode wiring | They wait for the OpModes |
| G35 | ARCH 10.4; TEST-PLAN 11 F1 | Bench test before the first match use | `Shovel.PULL_BENCH_PASSED` false [MEASURE]; under `MATCH_LOCK` the pull is refused until true; in practice it runs with a WARNING (the bench test needs it) | Same shape as M4's `LOB_BENCH_PASSED` |

## 10. Open decisions: the defaults M5 runs on

Every one is the README.md 6 (or ARCHITECTURE.md 24) default, or the shovel spec's recommendation where the task
points to the spec; the user may still change any.

| # | Default used | Where M5 uses it |
|---|---|---|
| A2 | Hold fire on D-pad left hold | `Bindings`, `DriverIntent` |
| A3, P3 | Mode picked in INIT by a 1 s hold (Y, X, LB); default AUTO_SCORE | `ModePicker` |
| A11, P1 | LT nearest-element assist (accepted) | FLOWER row in M5, the rest in M7 (G15) |
| P2 | RS 1 s switches to MANUAL and back | `ModePicker` |
| P4 | MANUAL copies the StarterBot layout | `Bindings`, `ManualModeTest` |
| P7 | A separate `QbManualTeleOp` | CORE phase B |
| P9 | Menu stays a press toggle | `BindingsTest` exception list |
| U1 | Releasing LT stops the pull and holds the shovel | `ShovelMachine` HOLD |
| U2a | Gamepad 2 View held 1 s after 1:00 cancels the forced park | `ForcedPark` |
| U5 | No volley pause after a likely tip in TeleOp | `FireMachine` |
| A5, J1, U2 | Decided by the user | `TurretRehome`, `JamWatch`, `ForcedPark` |
| A6 | Timed gate crank with S2 re-phase | `GateCrank` |
| A4 | Two turret servo signals (no Y cable) | `subsystems/Turret` |
| CG2 | Lift soft limits off both stops (the CG2 default) | `LiftMachine`, `Lift` |
| F1, QA-04, QA-05 | Pull ON; the opponent-NECTAR gate kept; the last-60 s pull ban kept | `ShovelMachine` rule checks |
| Lob, S4 | Lob ON; hood on its 80 deg stop for the lob | lob dock needs STOW (G21); `FireGate` unchanged |
| DEC-12 | Risk-aware endgame | not used by M5 (M7) |
| A12, A27 | No fix, no shot (hand shot included) | `FireMachine` uses M4's gate |
| Shovel 18.1 | Visor retired; GATE is the ball gate (the task) | G3 |
| Shovel 18.4 | Pocket interlock, option (a) | G18 |
| Shovel 18.7 | No shaft angle sensor | the reference is re-read at each seat |
| ARCH 24 item 30, TGT | Pass marks are estimates | 1.2 [est] marks |

## 11. What M5 does not build (and where it goes)

`Handoff`, `AutoSelector`, the Mode 2 routes and `QbAuto`'s superstructure use beyond the shared wiring (M6); the
Mode 1 planner, `LegGraph`, `RoadPlanner`, `ParkSpotSearch` on the worker, `ShotSpotPlanner`, `CornerSweep`, the
LOADING ZONE catch, `FlowerChooser` and `EndgameAdvisor` (M7); Robot Check, the booklet, `BetaPrompts`, the
mechanism views, and `CompetitionParityTest` (M8); `QbShotCalibration` and the hub benchmark (M9); the webcam ball
detector (later); the priority-B items of G32; the real clearance grid from the CAD (CG4); any shovel number as
final (the CAD approval and the user's approval of SHOVEL-SPEC-v2).

## 12. Commands

PowerShell, in the foreground:

```powershell
$env:JAVA_HOME = "C:\Program Files\Eclipse Adoptium\jdk-17.0.19.10-hotspot"
# from code\QueenBee (or a worktree's QueenBee)
.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.superstructure.*"
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.teleop.*"
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "*BindingsTest" -Pqb.writeControls=true
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.sim.teleop.*"
```

From `code/`: `python tools/qbdata/emit.py` (CORE phase A, once, after the `carried.json` edit), `python
tools/qbdata/emit.py --check`, `python tools/kinetic/pin.py --check`, `python tools/guards/check_public.py`, and
`sh tools/precheck` (phase B). Worktrees (allowed; never `--force`, never removed by a worker): `git worktree add
.worktrees/m5-<package> <CORE commit>` from `code/`, then copy `QueenBee/local.properties` into the worktree's
`QueenBee/`.

## 13. Suggested commits (the main session makes them; "KEYWORD: short description", grouped)

1. `ADD: Superstructure contracts, M5 tunables, shovel v2 clearance rules, and the shovel limp output` (CORE phase A)
2. `ADD: Sub-machines, gate crank, interlocks, clearance clamps, turret zero and re-home, jam watch, and mechanism controllers` (SUPER; `REMOVE` of the skeleton superstructure classes in the same group)
3. `ADD: Bindings, TeleOp modes, drive mixer and caps, assists, forced park, lights, and Driver Station screen` (TELEOP)
4. `ADD: Ball world, referee, and SimDriver for the TeleOp match sim` (SIM)
5. `ADD: Wire the superstructure and TeleOp into the robot loop and OpModes; TUNE budgets and goldens` (CORE phase B)
