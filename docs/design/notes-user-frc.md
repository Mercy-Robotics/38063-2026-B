# Design notes: the user's FRC work as Queen Bee's house style

Status: design notes, 2026-12-11. No code yet. Written for the Queen Bee robot code (FTC team 38063, 2026-27
BIOBUZZ, concept H).

What this is: a map of the patterns in four FRC repositories the user wrote, and for each one, how it carries over to
an FTC robot on a Control Hub that follows paths with Pedro Pathing and talks to the Kinetic dashboard. The last
section lists the patterns that would also improve Kinetic itself, written generically for the Kinetic session.

Sources read (all read-only, by name and commit, so this file holds no local paths):

| Repo | Commit read | What it is |
|---|---|---|
| `0000-XXXX-Robot-Template` | `f09fba3` | WPILib 2026 template: state machine, AdvantageKit IO layers and replay, one Constants file, shoot-on-the-move, live-tuning protocol `frc-tuning/1.1`, swerve test suite |
| `9143-2025-A-Updated` | `5d834a7` (tag `v1.0`) | Real robot "Leviathan": CAD-derived clearance map, MegaTag fusion and tag alignment, controls rules, CI, pre-competition checklist |
| `9143-2025-B-Updated` | `763e07c` (tag `v1.0`) | Second real robot "Megalodon" on the same chassis: same conventions, a smaller mechanism set |
| `Rootstock` | `4d9d117` | Unreleased FRC library: mechanisms declared as data, failures as values, self-test, health, tuning wizard (`DESIGN.md`, `DECISIONS.md`, `ROADMAP.md`) |

Marks used here: **[VERIFY]** = not measured or not confirmed yet. **[est]** = an estimate. **[VERIFY against
INTEGRATION.md]** = an assumption about Kinetic. The Kinetic session's answer file did not say `STATUS: FINAL` in its
first lines when this was written, so it was not opened, and every Kinetic fact below carries that mark for the
reconciliation step. One thing to reconcile already: the Kinetic-FTC-Template's latest commit names its library copy
as `item/tpl cb29bbb`, while the brief says `448b08c` [VERIFY against INTEGRATION.md].

---

## 1. The short version

The user's style, in ten rules, each one adopted for Queen Bee unless section 10 says otherwise:

1. **One state machine drives every mechanism.** Safe defaults for every actuator first, then the current state
   overrides only what it names. Controllers are read, not bound to commands.
2. **Every mechanism sits behind an IO seam.** The logic reads only an inputs snapshot, so the same logic runs on the
   robot, in the desktop match sim, and against a recorded log.
3. **One place for every number.** A table of contents at the top, a port map, the unit in every name or comment, and
   a mark on every value: MEASURE, VERIFY, or TUNE (plus FIXED and ADD from the template).
4. **Holds, not toggles.** Anything that moves the robot by itself runs only while a button is held. Rare or dangerous
   actions are disabled-only behind a 1 s hold. One bindings file, tested.
5. **Refuse the shot you cannot make.** The fire gate is a list of named conditions, each logged on its own, so "why
   won't it shoot" is answered by the log.
6. **Every rejected sensor reading has a named reason**, counted and logged, and no single frame may teleport the robot.
7. **Geometry comes from the CAD, with a margin, and is tested.** Mechanisms that can hit each other are clamped every
   loop by each other's measured position, with handovers on measured state, never timers.
8. **Tuning is safe by construction.** The robot enforces every range, refuses geometry and limit changes while
   running, and keeps a list of every value that differs from the code until someone writes it back.
9. **Failures name themselves and the robot still starts.** Errors are collected and shown together with the fix.
10. **Docs a beginner can follow.** "Start here" tables with times, "How to know it worked" lines, symptom tables,
    a numbered pre-competition checklist, honest status banners, CI on every pull request, and tagged releases.

---

## 2. Architecture

### 2.1 The state-based Superstructure

**What the user built.**

- Template (`Superstructure.java`): the robot is always in one `SuperState` (IDLE, INTAKE, HOLD, EJECT, AIM, SHOOT,
  SCORE_LOW/MID/HIGH, CLIMB_DEPLOY, CLIMB, MANUAL, TEST). `periodic()` first applies a **safe default to every
  actuator**, then the state's case overrides only what it names, so no state can inherit a spinning roller from the
  last one. An `onEntry` latch (the state changed since last loop) fires one-time actions; `resetStateEntry()` re-arms
  it on disable. TEST is hands-off (characterization owns the motors). Subsystems are plain actuator classes with
  setters, getters, and `periodic()`; they read no sensors themselves. The only command-based pieces are the outside
  tools that demand it (PathPlanner, SysId).
- 9143-A: a command-based superstructure, but the rules carry over: every move is planned from **measured** state when
  the button is pressed, handovers between stages are measured heights and angles (never timers), "nothing waits"
  (one mechanism is always doing the work that opens the other's gate), setpoints are **latched** (re-sent only when
  they really change, because some controllers restart their profile on every new setpoint), and the robot latches a
  closed-loop hold where it stands on every enable.
- Rootstock: states declare a typed goal per mechanism; a `SafetyModel` forbids regions of configuration space and
  names safe corridors; an `Interlock` refuses a transition with a message ("nothing but IDLE until both axes are
  homed").

**Queen Bee mapping.** Carries over as is, and it fits FTC better than FRC: an FTC OpMode is already one polling loop.

- One `Superstructure` with the template's shape: safe defaults first, then the state. The Kinetic-FTC-Template
  already has this shape (IDLE, INTAKE, SCORE, STOW, EJECT, with automatic steps in `update()` and Auto Builder named
  commands that call the same states) [VERIFY against INTEGRATION.md]. Queen Bee extends that class rather than
  starting over.
- Queen Bee states (first draft, to be settled in the architecture note): IDLE, INTAKE, HOLD, REJECT (opponent NECTAR),
  AIM, SHOOT (auto-score), FLOWER_APPROACH, FLOWER_PICK, LIFT_RAISED variants of AIM and SHOOT, PARK, EJECT, MANUAL,
  ROBOT_CHECK, TEST.
- Pedro Pathing is the drive owner during a path; the Superstructure asks for a path, it does not drive wheels itself.
  Kinetic named commands map one to one onto Superstructure states [VERIFY against INTEGRATION.md].
- Interlocks Queen Bee needs from day one (from concept H and the project memory): no turret motion or turret shot
  without a valid zero; no lift raise while the FLOWER tool is deployed [VERIFY from CAD]; drive acceleration capped
  at 0.328 g lift down and 0.284 g lift up; nothing but IDLE, MANUAL, and ROBOT_CHECK while a required sensor is
  missing.
- Keep "hold where you stand on enable" (9143): at TeleOp start, latch the lift and hood at their measured positions,
  so an AUTO that ends raised does not sag.

### 2.2 IO layers and deterministic replay

**What the user built.**

- Template: every subsystem, the drivetrain included, is `XxxIO` (interface plus an `@AutoLog` inputs struct of
  everything read from hardware), one or two hardware IOs, and the subsystem class. `periodic()` calls
  `io.updateInputs(inputs)`, logs them, then decides only from `inputs`. Three modes: REAL, SIM (the physics runs
  inside the IO), and REPLAY (a no-op IO, inputs from the log, time from the log). Time comes from AdvantageKit's
  deterministic clock (`Timer.getTimestamp()`), never the wall clock, so filters and windows replay exactly.
- 9143-A says plainly that it has logging but **not** replay (no IO layer), which is the honest version of the claim.
- Rootstock makes AdvantageKit a hard dependency so replay is a guarantee, rejects a separate `XxxIOSim` class per
  mechanism (simulation runs through the vendor's own sim state, "no second code path"), and treats any wall-clock
  gate as a replay defect.

**Queen Bee mapping.** The seam carries over; the replay machinery changes.

- AdvantageKit and WPILib do not run on the Control Hub as shipped [VERIFY]. Queen Bee keeps the *shape* by hand:
  `TurretIO`, `TurretInputs` (a plain class of fields), `TurretIOHardware`, `TurretIOSim`. The Kinetic-FTC-Template
  already does this for drive and vision (`DriveIO`, `VisionIO`) [VERIFY against INTEGRATION.md].
- FTC has no vendor physics sim for servos or hub motors, so Rootstock's "no second code path" cannot hold. The
  compromise: the `IOSim` classes are thin, and the physics lives in pure-Java models (flywheel, turret, lift, ball
  flight) shared by the JUnit tests and the desktop match sim. That is the closest FTC gets to Rootstock's rule.
- One read pass per loop: both hubs in MANUAL bulk caching, cleared once per loop (already in `proposal/sensors.md`).
  That bulk read *is* the inputs snapshot. Paid I2C reads (color sensor, Pinpoint, IMU at 10 Hz while raised) fill
  their fields in the same pass.
- One clock: the loop reads the time once and passes it down. No `System.nanoTime()` or `ElapsedTime` inside logic.
  FTC loops are not a fixed 20 ms, so every filter takes the measured `dt`.
- Replay for Queen Bee means: record every loop's inputs (through Kinetic logs if they carry them [VERIFY against
  INTEGRATION.md]), then a JUnit harness feeds a recorded match back through the same logic and diffs the outputs.
  Golden logs from real matches become regression tests.

### 2.3 One constants file, with marks

**What the user built.**

- Template: `Constants.java` is "the one and only constants file", nested classes per subsystem, a CAN ID map in the
  header, the unit in every trailing comment, and five marks: TUNE (a gain to dial in), VERIFY (a physical fact to
  confirm before the gains above it mean anything), ADD (something you must supply), LIVE (also a live tunable), and
  FIXED (deliberately not live-tunable: gear ratios, wheel sizes, IDs, inversions, offsets, frame size).
- 9143-A and B: "every changeable number and setting lives in Constants.java"; every other class is logic only. The
  header has a **table of contents** (each nested class, what it configures, and which classes read it), a CAN ID,
  DIO, and USB map, and the rule for what stays outside and why (log and NetworkTables keys stay with their publisher
  because renaming breaks a widget; math and unit constants; vendor and generated files). Marks: MEASURE or VERIFY
  (a physical fact), TUNE (a starting point); an unmarked value is a design choice.
- Rootstock argues the opposite for a library: flat `static final` fields cannot describe two of the same mechanism and
  cannot be validated, so configs are immutable records built by named-field builders.

**Queen Bee mapping.** The user already decided: one config generated from the CAD files. That splits cleanly:

| File | Holds | Marks | Edited by |
|---|---|---|---|
| `QueenBeeGeometry` (generated) | Every CAD-derived fact: frame, wheel and pod positions, turret axis and travel (stops +/-200 deg, soft limits +/-190 deg), lift travel (0 to 146 mm), hood range, camera and wall-sensor poses, launch point, hub ports and config names, the clearance table (section 5) | FIXED for CAD facts; VERIFY until the CAD is approved (the user's rule); MEASURE where the CAD cannot know (wheel wear) | The generator only. A header records the CAD source files, their hash, and the date |
| `Constants` (hand-written) | Gains, speeds, tolerances, debounce times, shot-model coefficients, LED and rumble cues, controller ports | TUNE, MEASURE, VERIFY, ADD | People and Kinetic's write-back |

- Keep the 9143 table of contents and the "read by" column in both files, and the port map at the top of the generated
  one (it replaces the CAN ID map).
- Kinetic's template rules apply to the hand-written file: tunable fields are `public static` and not `final`, one
  field per line, a plain literal on the right (the app's writer replaces literals), and `@KineticTunable` carries the
  label, units, range, step, and description [VERIFY against INTEGRATION.md]. FIXED maps to `whileRunning = false`.
- The generated file uses Rootstock's records (one record per mechanism), because it is data, never tuned live, and
  validated at start (section 9).
- Marks for Queen Bee code: **MEASURE, VERIFY, TUNE** (the 9143 set, which the Kinetic template's MEASURE and TUNE
  already match), plus **FIXED** and **ADD** from the template. Docs keep [VERIFY] and [est].

---

## 3. Conventions

### 3.1 Naming and source format

From the 9143 "one naming convention" and "4 spaces" commits:

- Fields and locals in camelCase; no `m_` field prefix; constants in UPPER_SNAKE (no `k` prefix); setters that set a
  value say so (`setTrackingEnabled`).
- Four-space indent everywhere; every text file stored with LF line endings (`.gitattributes`: `* text=auto eol=lf`,
  `*.bat` keeps CRLF, binaries untouched).
- String literals that other software binds to (topic keys, saved-value keys, alert text) are identifiers: a rename is
  a breaking change and needs a note.
- Vendor and generated files keep their own style and license header.

Carries over as is. For FTC add: Robot Controller configuration names are identifiers too (the generated file owns
them, and a test checks them against `docs/HARDWARE.md`).

### 3.2 Units in names, and conversions applied once

- Template: `TRACK_WIDTH_METERS`, `RELEASE_LATENCY_SEC`, `IDLE_RPS`, `ACCEL_FILTER_TIME_CONSTANT_SEC`; human units in
  constants (degrees, inches), converted inside the subsystem.
- 9143-B: each value gives its unit in its name or its comment.
- Rootstock: the gearbox (`Reduction`) and the geometry (`Axis`) are each applied exactly once; nothing else multiplies
  by a ratio; ratios are positive only and direction lives on an invert flag (it deleted a family of negative-ratio
  sign bugs in the user's own 2025 code); gains are volts per SI unit with named fields only (a positional constructor
  once silently dropped a feedforward).

Queen Bee:

- Physics (the shot model, fusion, tip-over caps) runs in SI: meters, radians, seconds, kilograms. Every name carries
  its unit suffix (`exitSpeedMps`, `turretAngleRad`, `distanceIn`), because Pedro Pathing and the StarterBot work in
  inches and ticks per second [VERIFY Pedro units]. Conversions happen at the boundary, once, in one small `Units`
  class (the Kinetic template has one [VERIFY against INTEGRATION.md]).
- Each mechanism record carries its reduction and its axis; the IO converts once. Example: the turret Through Bore
  reads 0.016 deg per count through a 64T gear on the ring (concept H); that number appears once.
- Positive ratios only, direction as an invert flag.

### 3.3 Holds, not toggles; one bindings file

- 9143-A and B: anything that drives the robot by itself is a hold, never a toggle; the operator's manual sticks do
  nothing unless a modifier (LB) is held, and pressing it cancels the running move; rare or dangerous actions are
  disabled-only behind a 1 s hold, or Test mode only; `RobotContainer` is the single place every binding is made, and
  the ports, trigger thresholds, zeroing hold time, and rumble cues are constants. `ControlsBindingTest` presses
  simulated buttons and checks the scheduler's response.
- Rootstock D30: control maps have modes, and one must be MANUAL, because an automation that depends on a camera fails
  the moment a tag is blocked, and the fallback has to be a button, not a rebuild.
- The StarterBot already follows the hold rule: RT hold auto-score, LT hold FLOWER assist, D-pad down hold park, RB
  hold intake, the four reverse buttons held, View held 0.5 s for the heading. The user wants Queen Bee to keep the
  StarterBot's layout, so the two agree.

Queen Bee:

- One `Bindings` class reads both gamepads once per loop (edge detection through the Kinetic template's
  `GamepadEdges` or Kinetic's controls API [VERIFY against INTEGRATION.md]) and sets the Superstructure state.
- Modes: AUTO_SCORE (the preferred TeleOp: the robot fires on its own when the gate opens), AIM_ASSIST (fallback: the
  robot aims, the driver fires), and MANUAL (no automation). The mode selector is a hold-in-INIT choice or a dedicated
  hold, never a stray single press [VERIFY with the drive team].
- The turret re-zero is disabled-only (INIT) behind a 1 s hold, with the turret on its -200 deg ZERO stop.
- `BindingsTest` drives fake gamepad snapshots through the real class, and a test checks `docs/CONTROLS.md` against
  the bindings (the StarterBot already has `ControlLabelsTest` for its labels).

### 3.4 Logging and alerts

- Template: outputs are logged by annotation on getters, with a test (`AutoLogOutputTest`) that every annotated key
  reaches the log. A `Draggables/` folder gathers every field-space pose (robot, components, aim target, selected auto,
  active path) to drop onto a 3D field at once. Log metadata: project name, git SHA, branch, dirty flag, build date,
  the AprilTag layout chosen. Alerts: each disconnected device named, brownout, CAN over 90 %, loop overrun, unknown
  alliance, missing controller, dirty-build deploy, and the live-tuning override count. One `Driver/Ready` light.
- 9143-A: subsystems publish nothing; one `Dashboard` class publishes everything. Alert thresholds belong to their
  mechanism's constants. Rumble patterns tell the driver what happened (piece acquired, pose reached, aligned, back
  away).

Queen Bee: carry over through Kinetic topics and roles [VERIFY against INTEGRATION.md].

- Every gate condition, every reject reason, and every mode is its own topic.
- A `Draggables`-style group for Kinetic's 3D view: robot pose, turret and hood and lift poses, the aim point, the
  predicted shot path, and the planned path.
- Build metadata (git SHA, dirty flag, build date) shown at INIT and written to every log; a dirty-build warning.
- One `Ready` line for the drive team: zero valid, Limelight connected with a recent fix, Pinpoint OK, all four wall
  sensors reading, alliance set, battery above the threshold.

---

## 4. Shoot-on-the-move and the turret

### 4.1 The template's solver

`AimingCalculator` (game-agnostic, the target is an input):

1. Launch point in field coordinates from the pose plus the launcher offset; chassis turn rate adds a sideways velocity
   at an off-center launcher.
2. Release velocity = launch-point velocity + field acceleration x release latency (0.05 s, TUNE). The ball is
   ballistic after release, so acceleration is **never** integrated over the flight. A one-pole low-pass filter
   (0.1 s) on acceleration keeps the turret from chasing noise.
3. Five fixed iterations of a "virtual target": aim point = target - release velocity x flight time(distance).
4. Flywheel speed and launch angle looked up at the converged distance; turret angle = field bearing - heading.
5. `withinTableRange` is false past the measured rows, because an interpolating table silently returns its last row.

The fire gate refuses a shot unless all four hold, each logged on its own: flywheel at speed (debounced on both edges,
0.06 s), turret at target (close **and** slow), turret target **not clamped**, distance inside the table. A field-trim
knob (`Shooter/TrimRps`) adds to every speed.

### 4.2 Queen Bee mapping

The user replaces shot tables with a physics model computed on the fly. The solver's *structure* carries over; the
lookups change.

- Keep: launch point from the CAD-generated offset (now on a turret on a lift, so it moves with turret angle and lift
  height); turn-rate tangential velocity; acceleration only over the release latency; the low-pass filter; a fixed
  iteration count (bounded loop time); the field trim knob.
- Change: flight time, exit speed, and hood angle come from the ball model (drag, spin lift from the flywheel's grip
  and backspin or topspin, real ball mass and size, measured exit-speed loss), solved for POLLEN and NECTAR separately
  and for the FLOWER in endgame if TU13 allows it. "Within table range" becomes **"inside the validated envelope"**:
  distance, exit speed, and hood angle inside what slow-motion video has confirmed, and the solver converged.
- Loop budget: a fixed-step integrator over a sub-second flight inside five iterations is a few hundred small steps
  [est]; it gets a JUnit timing budget (section 6.3) and a fallback of fewer iterations or a coarser step if the hub
  runs slow. Budget target: at most 1 ms p95 on the Control Hub [est, VERIFY on the hub].
- Shoot on the move with the user's tuned limit: two extra gate conditions, robot speed under a cap and turn rate under
  a cap (both TUNE).
- Queen Bee's full gate list, each a logged boolean: flywheel at speed; hood at angle (Axon feedback); turret at
  target; turret target not clamped or unwrapped past a soft limit; turret zero valid; solution inside the envelope;
  Limelight fix newer than the recent-fix window (the user's rule: fire only with a recent fix); robot speed and turn
  rate under the shoot-on-move caps; a ball is held; the lift is settled (when raised).

### 4.3 The turret

- Template turret: limited travel, a position loop with a chassis turn-rate feedforward (counter-rotate to stay
  field-locked), a `TargetClamped` flag (a request outside travel is trimmed, and without the flag "at target" would
  report success against the trimmed number), "at target" = close **and** slow, soft limits and current limits live
  but frozen while enabled, and every tunable with a plain English description of which way to move it.
- Rootstock `ContinuousUnwrap`: for an azimuth with more than one turn of travel, take the shortest path across the
  wrap, and if that leaves the travel, reach the **same heading from the other side**; plus the field-locked goal and
  its counter-rotation velocity, all as stateless math with one remembered value, unit-testable on a bare JVM.

Queen Bee's turret has hard stops at +/-200 deg (400 deg of travel) and soft limits at +/-190 deg (concept H, section
2.5), so it is exactly Rootstock's case, not the template's:

- Use the unwrap rule: inside +/-190 deg the headings near the rear (between 170 and 190 deg either way) have two
  answers; pick the one nearest the current angle that stays inside the soft limits; flag `TargetClamped` only when no
  answer exists.
- The turret runs on two continuous Super Speed servos, so there is no on-controller position loop: the hub runs the
  PIDF on the Through Bore feedback every loop, with the chassis turn-rate feedforward as servo power, and concept H's
  speed taper near the soft limits (speed capped at the square root of 2 x braking rate x distance to the limit, and
  90 deg/s inside 30 deg of a limit; braking rate MEASURE on the bench).
- The zero: no homing move in INIT (G304, R103). The drive team turns the turret by hand onto the -200 deg ZERO stop
  and the encoder is zeroed there. AUTO keeps the zero in a static variable for TeleOp. This is the same problem as
  the template's `BootSeed` (a redeploy must not redefine "zero") and 9143-A's pivot zero that survives a restart
  (stored, restored, and **refused with an alert** if the restored angle is outside travel). Queen Bee: zero valid only
  if set by the hand-zero hold this power cycle or carried from AUTO; a missing or suspect zero (a stall inside the
  soft limits: under 30 counts in 0.15 s while commanded) means zero power, no turret shots, amber LED, and a Ready
  line that says why.

---

## 5. The CAD-derived clearance map (9143-A)

**What the user built.** The free region of (carriage height, arm angle) was computed from the robot CAD: every claw
part's outline swept about the pivot against the elevator stages, funnel, frame, and bumpers, then checked against
two contacts measured on the robot (both reproduced within 0.5 in). The result is a 32-row corridor table with a 1 in
margin. Two clamps run every loop, each from the **other** mechanism's measured position: the carriage is clamped by
the angles the arm still has to sweep, and the arm is clamped 2.5 deg short of the first row the carriage has not
opened (a row counts as open 0.1 in inside its band, nested inside the 0.5 in limit, so neither waits on the other).
The table walks fail closed. The per-loop geometry is a table walk, not a search, because a grid search overran the
loop. Paces (FULL, 0.8, 0.6, 0.4 of cruise) were chosen in sim so the carriage never brakes for the arm. A
single-mechanism test move that would collide is refused with a message saying what to do instead. Tests:
`SuperstructureCorridorTest` (table shape, measured contacts, every preset), `SuperstructureClampSimTest` (slow arm,
60 % carriage, a carriage stalled for a second mid-move), and `SuperstructureSequenceSimTest` (all 56 pose-to-pose
moves and 245 mid-move interrupts on a stepped 5 ms clock, CSV output). The README says what the model leaves out (the
funnel lips) and when to redo it.

**Queen Bee mapping.** Carries over, generated by the same CAD pipeline that already checks interference
(`check_h.py`, `cad/LAYOUT-REPORT.md`).

- Axes that can meet: lift height (0 to 146 mm), turret angle (+/-190 deg), hood angle, and the FLOWER tool (stowed or
  deployed); the turret envelope (swept radius 124.8 mm) against the cable chain, the Limelight on shooter plate L, the
  FLOWER tool, and the shields [VERIFY each pair from the CAD].
- The generator writes the clearance table into `QueenBeeGeometry` with a margin, plus the contacts it predicts, so the
  first bench check can confirm or correct it.
- The same two-clamp rule and fail-closed walk; handovers on measured state; a table walk per loop.
- The tip-over caps (0.328 g lift down, 0.284 g lift up) are an envelope of the same kind: a limit on one axis set by
  another axis's measured state. Treat them in the same code path and the same tests.
- Tests: a corridor test (every preset and the start pose inside the table), a clamp sim test with a slow turret and a
  stalled lift, and a sequence sim test of every state-to-state move on a stepped clock.

---

## 6. Tuning protocols and test suites

### 6.1 Live tuning

- Template, `TUNING-PROTOCOL.md` (`frc-tuning/1.1`): every tunable has a **request** topic (a client writes) and an
  **applied** topic (what the robot really uses after clamping and lockouts). A JSON manifest gives each one a label,
  a group named for the job ("Shooting", "Seeing the field"), a unit, a range the robot enforces, a step, whether it is
  safe while enabled, the constant it belongs in, and one line of English. Gains and setpoints apply at once; current
  and soft limits are held until the next disable. Typing a number never moves anything. A runtime switch defaults
  off, an attached FMS forces it off, a snapshot lists every value that differs from the deployed code and names its
  constant, and an alert stays up while any differ.
- 9143-A: tunables persist on the robot across deploys, with a `DEFAULTS_VERSION` that overwrites them once and
  targeted migrations; calibration values apply only at the hard stop while disabled.
- Rootstock: a guided wizard (it asks the student to predict the outcome before anything moves; motion is impossible
  outside Test mode by construction); gains resolve in layers (code, committed file, saved on robot, live) and a saved
  file whose mechanism config hash changed is **ignored**; `Gains.UNTUNED` makes a real mechanism refuse closed-loop
  control.

Queen Bee: Kinetic already does most of this (`@KineticTunable`: label, units, robot-enforced range, step,
description, a role, `whileRunning = false`, saved values, write back to code) [VERIFY against INTEGRATION.md]. So:

- Use `@KineticTunable` on every TUNE value, grouped by job, with a description that says which way to move it.
- Adopt the template's discipline on top: what runs in a match must be in git. Before an event, the count of values
  that differ from the code must be zero or written down.
- Adopt Rootstock's hash guard for the generated geometry: a saved tuned value for a mechanism whose CAD hash changed
  is ignored and reported.
- Write `docs/TUNING.md` in the template's form: a symptom table (what you see, which knob, which way, what to watch),
  in the order a season needs them.

### 6.2 On-robot test suites

- Template: a "Swerve Tests" folder of autos, each isolating one failure: straight 3 m, strafe 2 m, rotate 270 deg,
  drive while spinning, a 3 m square back to start, a high-acceleration sprint, and the full suite. Each row says
  what a failure means.
- Rootstock: a one-button pit self-test (every mechanism moves, every sensor reports, every device answers, PASS or
  FAIL per subsystem) and health monitors that poll one slice per loop, round-robin.

Queen Bee: Pedro and Kinetic Drive Tuning cover the drive tests [VERIFY against INTEGRATION.md]; Queen Bee adds the
guided **Robot Check** (already in the project plan) built as Rootstock's self-test: a list of steps per mechanism,
each with an expectation (turret moves 10 deg and the encoder agrees, hood reaches both feedback marks, lift reaches
50 mm and back, each wall sensor reads the bench target, the color sensor sees a ball), PASS or FAIL per mechanism,
shown in the app and on the Driver Hub. Health checks for the paid I2C reads run one per loop, round-robin, so they
never spike the loop.

### 6.3 JUnit tests

| User's test | What it guards | Queen Bee version |
|---|---|---|
| `RobotContainerTest` | the whole robot wires up and full loops run | `RobotWiringTest`: the robot builds with sim IO and runs 1,000 loops |
| `CanIdMapTest` | every ID unique and in range, offending field named | `PortMapTest`: every config name and hub port unique, and matching `docs/HARDWARE.md` |
| `PathPlannerSettingsSyncTest` | the path tool's robot file agrees with the code constants | `FollowerSyncTest`: Pedro's constants and Kinetic's project file agree with the generated geometry |
| `AimingCalculatorTest`, `ShotRefusalTest` | lead = release velocity x flight time; clamp and out-of-range are reported, not trimmed | `ShotModelTest` (no drag and no spin reduces to the closed form; energy and drop checks), `ShotRefusalTest` (each gate condition alone blocks the shot) |
| `AutoLogOutputTest` | every logged key reaches the log | `TelemetryTopicsTest`: every published topic and role is reachable |
| `TunableSpecTest` | a range must contain its own default; no description missing | `TunablesTest`: every `@KineticTunable` range contains its default, and each has a description |
| 9143 corridor, clamp, and sequence tests | the clearance map and every move | section 5 |
| `ControlsBindingTest` | the operator workflow | `BindingsTest` (section 3.3) |
| `VisionGeometryTest` | camera-to-robot conversion per mounting | `CameraGeometryTest`: the turret-mounted Limelight at several turret angles and lift heights |

New for Queen Bee (the user asked for it): **loop-time budgets in JUnit**. Rootstock's loop budget table gives every
domain a millisecond budget (its FRC example: 9.8 ms of a 20 ms loop for the library, the rest for team code) and
gates on the measured p95, not on a byte count. Queen Bee writes its own table (shot solver, fusion, Superstructure,
telemetry), times each domain in the desktop sim, and fails the build when a domain's p95 passes its budget times a
desktop-to-hub factor [est, VERIFY by timing on the hub].

---

## 7. Vision fusion

**What the user built.**

- Template `Vision`: every rejected frame carries a named reason (NO_OBSERVATION, DUPLICATE_FRAME, STALE_TIMESTAMP,
  TOO_FAR, OUT_OF_BOUNDS, ROTATING_TOO_FAST, POSE_JUMP), counted per reason, with the accepted and rejected poses
  logged. The last gate, POSE_JUMP, is the only one that compares a frame with where the robot thinks it is (single
  tag 0.75 m, multi-tag 1.5 m), and it steps aside after 2 s with nothing accepted, so a robot set down far from its
  seeded pose can still find itself. While disabled it reads MegaTag1 (a full solve with heading) to place the robot
  before the match; while enabled MegaTag2. It never fuses MegaTag2's heading back in (MegaTag2 takes its heading from
  the robot, so that would be a feedback loop). Trust scales with distance (1 + d^2/30) and tag count; a fix counts as
  recent for 2 s; frames older than 0.5 s are stale.
- 9143-A adds: each frame fused once (identified by its timestamp) and oldest first; camera mounting poses pushed from
  code at boot, only for cameras marked measured; a heading re-seed button (MegaTag1 for 2 s); the **driver's forward
  is kept apart from the pose heading**, so vision never turns the sticks; alignment treats a tag as a fixed field
  point, computed from the pose the robot had **when the image was taken**, filtered, so camera lag and noise never
  reach the wheels; a tag latch carried on odometry for 1.5 s; LEDs off and processing throttled while disabled to keep
  the cameras cool; separate readouts for "what the cameras see" and "what the aligner can use".

**Queen Bee mapping.**

- Keep the named reasons, the counts, the logged accepted and rejected poses, the jump gate with its escape, the
  duplicate and stale checks, the recent-fix window (it drives the fire gate), and the driver-frame rule (the
  StarterBot already says the camera never changes the driver's heading).
- Change for the turret-mounted camera: the Limelight 3A rides the turret on shooter plate L, about 36 deg up, in
  portrait, with a fixed 100 mm offset. Its robot-to-camera transform changes with turret angle and lift height, so a
  static mounting pushed at boot is wrong. Queen Bee keeps a short history of turret angle and lift height, looks up
  the values at the frame's capture time, and converts the camera's tag solve to a robot pose itself (or pushes the
  camera pose every loop, if the Limelight 3A supports that [VERIFY]).
- Scale the FRC numbers to an FTC field (about 3.66 m square): the jump gates and the max tag distance shrink
  [est: single-tag jump about 0.3 m, TUNE].
- Wall sensors (four, at the side midlines, 25 deg cones; front REV 2m on I2C, the other three goBILDA lasers in
  analog mode) go through the same reject machinery: median of 3 to 5 samples, then gated against odometry at about
  +/-30 mm, with their own named reasons (out of range, cone sees a robot or a ball, disagrees with odometry, stale).
- Pinpoint is the odometry; Pedro follows on the fused pose; Kinetic shows it [VERIFY against INTEGRATION.md for which
  estimator class Pedro and Kinetic share].
- The StarterBot pauses camera corrections while an assist drives (a jumping pose made the robot wander, 2026-12-09).
  9143-A solved the same problem differently: keep fusing, but treat the goal as a filtered fixed field point. Queen Bee
  should prefer the 9143 way for auto-score and park, and keep the StarterBot rule as a fallback switch.
- Keep the camera cool: AprilTags only during play (already in `proposal/sensors.md`), and a lower processing rate
  while disabled if the Limelight 3A allows it [VERIFY].

---

## 8. README, docs, CI, and releases

### 8.1 README and docs style

From the template README, both 9143 READMEs, and the 9143 "house style pass" commit:

- A **Start here** table (step, what, how long), each step ending in a **How to know it worked** line, and a table of
  the three errors a beginner actually hits (what it says, what is wrong, what to do).
- **The first hour** and **What to skip until later**, so a beginner knows what not to touch yet.
- A **symptom table** (what you see, which knob, which way, what to watch).
- Controls as tables with the constant that sets each one (the StarterBot's `CONTROLS.md` already does this).
- A numbered **pre-competition checklist** of what is still unmeasured or untuned.
- An honest **status line**: 9143 says everything was run on the robot unless the text says otherwise; Rootstock's
  banner says nothing is released, and records the day its own banner was wrong. Queen Bee's README must say plainly
  that nothing has run on Queen Bee hardware until it has.
- What the model or the CAD leaves out, and when to redo it.
- Typography: no em or en dashes, no arrows, check marks, or curly quotes; ranges with a hyphen or "to"; sentence-case
  headings; bold only for run-in labels, button names, and real warnings; exact product capitalization; American
  spelling. These match the user's saved style preferences (American English, Oxford comma).
- Rootstock principle 12: a doc error is a release blocker; snippets come from compiled code and numeric claims are
  checked by tests. Queen Bee applies this to the numbers in `CONTROLS.md` and the drive team booklet.

Queen Bee docs: `README.md`, `docs/CONTROLS.md` (same layout as the StarterBot's), `docs/HARDWARE.md` (generated port
map), `docs/TUNING.md`, `docs/ROBOT-CHECK.md`, `docs/PRE-COMPETITION.md`, `DECISIONS.md` (Rootstock's decision-log
form: chosen, rejected, why), and these design notes.

### 8.2 CI

9143's workflow: builds and runs every test on each pull request and each push to main; read-only permissions; a newer
push cancels the run it replaces; 30 min timeout; Gradle cache; Temurin Java 17; the Windows JDK path in
`gradle.properties` overridden on the runner; comments that tell a student how to read a red X.

Queen Bee changes: an FTC project builds with the Android Gradle plugin, so CI needs the Android SDK on the runner and
runs the TeamCode unit tests [VERIFY the task name and runner setup]. Add one guard job for the public repo: fail if
any file looks like official field CAD or a model derived from it (by extension and path), or if the user's email
appears anywhere.

### 8.3 Releases and commits

- 9143: a tag `v1.0` with release notes and source archives, linked from the top of the README.
- Queen Bee: tag at each milestone a drive team can name (first drive, first shot, each event), with notes that say
  what ran on the robot.
- Commit messages differ on purpose: the 9143 commits use a sentence subject, a body, and a co-author trailer; the
  user's rule for Queen Bee is "KEYWORD: short description" (ADD, REMOVE, TUNE, FIX, DOCS), few grouped commits, and
  no Claude trailer. Queen Bee follows its own rule. (No commits in this workflow.)

---

## 9. Rootstock: mechanisms as data

**What the user designed.**

- A mechanism is a config, not a subsystem you write: `PositionConfig` (elevator, arm, turret), `VelocityConfig`
  (flywheel), `SimpleConfig` (rollers), each handed to a mechanism class the library already wrote.
- The reduction and the axis applied once each; gains in volts per SI with named fields.
- **Failures are values.** Nothing in a builder throws. Every problem is collected and printed together, each naming
  the mechanism, the field, the value, the expected range, and a "Fix:" line. Three levels: FATAL (impossible: the
  robot boots in SAFE_MODE and refuses commands), WARNING (implausible: an alert), PLACEHOLDER (a blank, not a
  measurement: a line on the first-setup checklist).
- Sim-first: declaring a mass is the only sim code; everything works with no robot.
- The location of every control loop is explicit and logged.
- A boot dump (`describe()`) prints the derived physical model.
- Degrade, never crash: a kill-switch file drops one named mechanism to neutral with no code change.
- One-button self-test and health monitors that name their failures in English.
- `ContinuousUnwrap` (section 4.3), interlocks, and homing strategies as data.

**Queen Bee mapping.** Rootstock is WPILib-based and unreleased, so Queen Bee does not depend on it; it borrows the
ideas into a small Queen Bee package.

- The CAD-generated config **is** mechanisms as data: one record per mechanism (turret: servos, ring and pinion,
  Through Bore resolution, stops, soft limits, start pose; lift: 5203 13.7:1 motor, belt axis, 0 to 146 mm, stall
  homing on the low stop; hood: Axon with feedback, sector gear and 26T pinion; flywheel; intake; indexer; FLOWER
  tool). Shared mechanism classes take those records.
- Validation as values at INIT: every problem listed on the Driver Hub and in Kinetic at once; FATAL means drive only
  (SAFE mode), PLACEHOLDER lists every value still marked VERIFY (all of them until the CAD is approved, per the user).
- A disable list in `Constants` (and in Robot Check): a mechanism marked out drops to neutral and the rest of the robot
  plays, so a broken hood does not cost the match.
- A boot summary in telemetry: the derived numbers (degrees per count, mm per motor turn, top flywheel surface speed)
  so a wrong ratio shows before the robot moves.
- Gains start as UNTUNED for closed-loop mechanisms that have never been tuned, and the hardware refuses closed loop
  until a TUNE value is set; the sim runs on physics-derived first guesses.

---

## 10. What changes for FTC, and where the user's repos disagree

### 10.1 Does not carry over as is

| FRC piece | Why not | Queen Bee instead |
|---|---|---|
| AdvantageKit `@AutoLog`, REPLAY mode | not available on the Control Hub [VERIFY] | hand-written inputs classes, Kinetic logs, a JUnit replay harness |
| WPILib geometry, pose estimator, `InterpolatingDoubleTreeMap` | no WPILib on FTC | Pedro's pose types, Kinetic's pose and estimator [VERIFY against INTEGRATION.md], small pure-Java math |
| CommandScheduler, PathPlanner, Choreo | FTC tools differ | the OpMode loop, Pedro Pathing following, Kinetic planning paths live and Auto Builder named commands [VERIFY against INTEGRATION.md] |
| FMS-attached lockout | no FMS signal on an FTC robot | Kinetic competition mode (rule R704) forces tuning off [VERIFY against INTEGRATION.md] |
| CAN IDs, Phoenix and REV on-controller loops | hub ports; servos have no closed loop | port map from the CAD; hub-side PIDF for the turret; hub motor velocity control for the flywheel [VERIFY] |
| Fixed 20 ms loop | FTC loop time varies | measured `dt` everywhere; loop budget tests |
| Elastic, Glass, AdvantageScope | FRC tools | Kinetic (field, 3D, tuning, logs) |
| Robot Preferences | FRC storage | Kinetic saved values and write-back [VERIFY against INTEGRATION.md] |
| SystemCore and 2027 notes | FRC only | none |

### 10.2 Where the user's repos disagree, and the Queen Bee pick

| Topic | Template | 9143 | Rootstock | Queen Bee pick |
|---|---|---|---|---|
| Control style | state-based, polled | command-based | serves both | state-based (FTC is a polled loop already) |
| Config | flat `static final` | flat `static final` | immutable records, validated | records for the generated geometry; Kinetic's non-final static fields for TUNE values |
| Marks | ADD, VERIFY, TUNE, LIVE, FIXED | MEASURE, VERIFY, TUNE | severities FATAL, WARNING, PLACEHOLDER | MEASURE, VERIFY, TUNE, FIXED, ADD in code; PLACEHOLDER as the INIT report of VERIFY values |
| Live edits | RAM only, snapshot to paste | persisted, defaults version | layered with a config hash | Kinetic saved values plus write-back, plus the hash guard, plus "zero differences before an event" |
| Sim | a sim inside each hardware IO | WPILib sims and stepped-clock test models | no second code path | thin sim IOs over shared pure-Java physics |
| Turret travel | clamp, flag it | none | unwrap past one turn | unwrap (Queen Bee has 400 deg of travel) |

---

## 11. Suggestions for the Kinetic session

Patterns from this house style that would also help Kinetic for every team. Written generically, with round example
numbers and no team or robot names, ready to send as gap requests. Each is marked [VERIFY against INTEGRATION.md]
because Kinetic may already do it; drop any that it does.

1. **Named reject reasons for every pose source.** Camera and range-sensor readings that are not fused carry a reason
   (stale, duplicate, out of field, too far, spinning too fast, jumps too far from the current estimate), counted per
   reason, with the accepted and rejected poses drawn on the field view. Use case: a team sees "camera rejected 340
   frames for out-of-field" instead of "vision does not work".
2. **A jump gate with an escape.** No single reading may move the estimate more than, for example, 0.3 m, unless
   nothing has been accepted for 2 s, so a robot placed far from its seeded pose still finds itself.
3. **Readiness gates as a first-class panel.** A mechanism or state publishes a named list of conditions (for example
   four: at speed, on target, not clamped, in range); the app shows which ones are false. Use case: "why won't it
   fire" answered at a glance and from a log.
4. **An override count and snapshot.** The number of tuned values that differ from the code, a persistent warning
   while it is above zero, and a plain-text list naming the constant each belongs in.
5. **A config hash on saved tuning.** A saved value for a mechanism whose geometry or gearing changed is ignored and
   reported, so stale gains do not survive a rebuild.
6. **Validation as values at INIT.** A library helper to collect config problems with three levels (fatal, warning,
   placeholder), show them all at once in the app and on the Driver Hub, and keep the robot startable in a safe mode.
7. **Input-level replay.** Record each loop's hardware inputs, then re-run the team's logic offline against them and
   diff the outputs, so a real match becomes a regression test.
8. **Loop-time budgets per named section.** Timers per domain with a target in ms, p95 shown in the app, and a test
   hook that fails a build when a budget is passed.
9. **A self-test or pre-match check framework.** Steps declared per mechanism (move by an amount, expect a sensor to
   agree), PASS or FAIL per mechanism, shown on a pit page.
10. **Mechanism clearance in configuration space.** A table of safe (axis A, axis B) corridors with a margin, a clamp
    helper that limits each axis by the other's measured position, and fail-closed lookups. Use case: a lift and an arm
    that can collide.
11. **A turret helper for more than one turn of travel.** Shortest path across the wrap, the same heading from the
    other side when the short way leaves travel, a field-locked goal with its counter-rotation rate, and a clamped flag.
12. **Shoot-on-the-move helper and 3D shot view.** A virtual-target solver that takes a team-supplied flight model, with
    refusal flags, and a 3D view of the predicted ball path next to the measured one.
13. **Build provenance.** Git SHA, branch, dirty flag, and build date shown in the app and stored in each log, with a
    warning for a dirty build.
14. **Driver frame separate from the pose heading.** A helper so camera corrections never rotate the driver's
    field-centric "forward".
15. **Goal as a filtered fixed field point.** For alignment, turn each new camera frame into a field point using the
    pose at capture time, filter that point, and track it from odometry, so camera lag never reaches the wheels.
16. **Health checks one slice per loop.** Costly reads (I2C sensors) checked round-robin, one per loop, so checks never
    spike the loop.
17. **Control modes with a mandatory manual mode.** A controls helper where every binding belongs to a mode and the app
    warns if no manual mode exists.
18. **An FTC CI template.** A GitHub Actions workflow that builds and runs the unit tests on every pull request, plus a
    `.gitattributes` for line endings.
19. **Docs patterns.** "How to know it worked" after each setup step, and a symptom table (what you see, which value,
    which way) generated from the tunables' descriptions.
20. **"Which way to move it" in tunable metadata.** An optional field on each tunable for the direction hint and the
    symptom it fixes, so item 19 can be generated.

---

## 12. Open items for the user

1. Confirm the code marks: MEASURE, VERIFY, TUNE, FIXED, ADD.
2. Confirm SI inside the physics with unit-suffixed names, inches only at the Pedro and StarterBot boundary.
3. Confirm the TeleOp modes AUTO_SCORE, AIM_ASSIST, and MANUAL, and how the driver picks one (a hold in INIT is the
   draft).
4. Confirm that live-tuned values must be written back to the code (zero differences) before each event.
