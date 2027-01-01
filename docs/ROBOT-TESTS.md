# First tests on the real robot

Do these in order; do not skip ahead. The safest tests come first, and each one makes the next one safe.
An adult is present with a hand on STOP. Hands stay clear. Nobody stands in the shot line.

- Save live values with Kinetic "Write to code", then rebuild and reinstall ([TUNING.md](TUNING.md)).
- Until the version with the STOP, indexer, turret, and shovel fixes is on the robot, keep the **indexer motor** and
  the **shovel servo** unplugged.
- No match OpMode (`QB TeleOp`, `QB Manual TeleOp`, `QB Auto`) before test 10: on START the lift drives down, the turret
  may seek its stop, and the hood, escapement, and shovel move by themselves.
- Files in **(parentheses)** say where a limit comes from. "This list" means no other file has it.
  "No limit yet" means write down the number and decide later.

## Motors and servos unplugged, wheels off the floor

### 1. Weigh 10 POLLEN and 10 NECTAR
- Do: weigh each ball, and measure its diameter.
- Measure: mass and diameter of all 20; the average and spread of each type.
- Pass: no limit yet. The code assumes 0.025 kg (POLLEN) and 0.043 kg (NECTAR), spread 0.001 kg and 0.5 mm
  (`shot/ShotParams.java`).
- If different: enter the values in `ShotParams`, then rebuild the shot tables ([FIELD-RUNBOOK.md](FIELD-RUNBOOK.md) section 2).

### 2. Check by hand
- Do: look at the indexer bracket QB-IDX-03. Turn the turret slowly from stop to stop (Device Tester reads the counts).
- Measure: bracket size and weight; turret counts; cables.
- Pass: new bracket: longest side 129 mm, smallest side 47 mm, about 50 g without supports (old: 124 mm, 38 mm, 24 g
  at most) (this list). Counts change one way by about 25,000 over 400 deg (`config/generated/QbConfig.java`). No cable snags.
- If it fails: old bracket: do not run the indexer until it is replaced. Snag or wrong count: fix the cable or encoder.

### 3. Servos on the bench (Axon programmer)
- Do: program the hood, escapement, and shovel servos.
- Measure: mode, range, stall current on the SPM channel (clamp meter).
- Pass: servo mode, same range on all three, stall under 3.0 A (this list).
- If it fails: reprogram, or replace the servo.

## On blocks, no balls, low power

### 4. Directions (Device Tester)
- Do: one at a time at 0.2 or less: drive wheels, intake, indexer, flywheel, gate, both turret servos (turret at
  mid-travel). Not the lift, hood, escapement, or shovel yet.
- Measure: which part moves and which way.
- Pass: each name moves only its own part, the right way. Both turret servos turn the ring the same way. Nothing creeps
  at 0. Indexer never over 0.7 forward or 0.35 reverse ([KINETIC.md](KINETIC.md)).
- If it fails: fix the wiring, configuration name, or direction before anything else.

### 5. STOP
- Do: with one wheel turning, press STOP. In each QB tuning OpMode also try X, B, and BACK.
- Measure: what still moves.
- Pass: everything stops at once (this list). A positional servo may keep holding: know where the power switch is.
- If it fails: stop testing and fix the software.

### 6. Hood and escapement servos (Device Tester, measured before the code moves them)
- Do: no gear fitted, command 0.4, then 0.6. Find both hood stops in 0.005 steps. Command 0.5 before fitting the
  escapement gear, then find its open stop in 0.002 steps.
- Measure: degrees turned; servo position and feedback volts at each stop.
- Pass: 0.2 turns about 71 deg (355 deg per unit, `subsystems/Shovel.java`). No buzz at a stop. Clamped angle 6 to
  12.3 deg without stalling (`config/QbTuning.java`).
- If it fails: about 64 deg means 320 deg per unit: fix the degrees-per-unit constants. Else save the measured
  `SERVO_AT_LOW_STOP`, `SERVO_AT_HIGH_STOP`, `FB_V_AT_MIN`, `FB_V_AT_MAX`, `OPEN_STOP_SERVO_POS`, and `SERVO_SIGN`.

### 7. Indexer reverse (QB Gate Tuning)
- Do: tap LB.
- Measure: direction and volts.
- Pass: turns backward briefly, never above 3 V (0.25 at 12 V) (`io/IndexerOutputs.java`). No strain on QB-IDX-03.
- If it fails: if it turns forward, the motor direction is wrong. Stop and fix it: the limit guards the wrong way.

### 7a. Stall test of bracket QB-IDX-03 (two adults, safety glasses)
Why: a stall loads this printed bracket. Reverse pulls the print layers apart at the bearing seat. The code allows
10 V forward and 3 V reverse (`io/IndexerOutputs.java`). The strength is calculated, not measured on our print.

- Setup: robot on blocks, test 2 passed (new bracket), charged battery, lane and column empty, spare bracket at hand.
  Photograph the bracket from both sides. One adult runs the Device Tester; the other watches from behind a clear shield.
- Power off. Wedge wood against the column wheel on QB-IDX-03 so it cannot turn forward. Fingers stay out from here.
- Power = wanted volts / battery volts. The Device Tester has no limits: check the number twice.
- Forward: half a second at 6 V, 8 V, then five times at 10 V.
- Reverse: power off, move the block so the wheel cannot turn backward. Half a second at 2 V, then five times at 3.0 V.
  **Never more than 3 V in reverse here.**
- After every stall: power off, look with a bright light, wait 30 seconds. Film each stall.
- Measure: whitening, bend, and above all a **crack along the print layers at the bearing seat** (photograph the
  seat). Also look at the post's lip and the saddle around the pulley.
- Pass: no whitening, crack, or lasting bend after five stalls at 10 V and five at 3.0 V (this list).
- If it fails: **stop at once** (also on a creak, slipping belt, hot motor, or a wheel that turns against the block).
  Replace the bracket, tell the team. A mark from reverse only: never run the indexer backward. A mark forward: do not
  run the indexer until the team has a fix.

Optional, only after both directions pass and only if the team wants 12 V forward: block the forward way again, stall
five times at 12 V, look after each one. If all are clean, change `MAX_FORWARD_V` in `io/IndexerOutputs.java` from
10.0 to 12.0, then repeat test 17.

### 8. Shovel servo, measured before power (Device Tester, lift down)
- Do: command 0.5 before fitting the shovel gear. Creep to STOW, then INSERT.
- Measure: servo position and feedback volts at both.
- Pass: volts at least 0.05 V apart (`subsystems/Shovel.java`). Commanding STOW reads the STOW volts.
- If it fails: check the feedback wire. Save `STOW_SERVO_POS`, `FB_V_AT_STOW`, `FB_V_AT_INSERT`. While
  `STOW_SERVO_POS` is the placeholder 0.95, the code never powers the servo (if it really is 0.95, enter 0.951).

### 9. Turret stops and speed (QB Turret Tuning)
- Do: put the turret on the -200 deg stop, hold the right stick button 1 s, turn by hand to mid-travel. Arm one 30 deg
  step, then the sweep.
- Measure: direction, end angle, closeness to the stops, speed at full power.
- Pass: right way, within 2 deg (`check/TurretTuningProgram.java`), never touches a hard stop at 200 deg
  (`QbConfig.java`). Speed: no limit yet.
- If it fails: wrong way: fix the sign. Hunting: lower `KP` or add `KD`. Enter the measured speed in `FREE_DEG_PER_S`
  (the code assumes 507 deg/s; too low and it can hit its stops, `config/QbTuning.java`).

## First match OpMode, still on blocks

### 10. Lift and first START (Device Tester, then QB Manual TeleOp)
- Do: move the lift full travel by hand, then taps of 0.15 or less from mid-travel. Zero the turret in INIT as in test
  9. START, then lift up and down.
- Measure: counts, travel, what moves in INIT.
- Pass: about 721 counts in 150 mm, rising going up; runs 2 to 148 mm without touching a stop
  (`QbConfig.java`). INIT moves nothing. No servo buzzes. Turret and USB cables stay free.
- If it fails: fix counts, direction, or limits before going on.

### 11. Shovel holding at STOW
- Do: hold at STOW for 10 minutes, current meter on its lead.
- Measure: current and case temperature at 0, 2, 5, and 10 minutes.
- Pass: within 0.05 A of the same servo idling unloaded and under 0.25 A, no buzz, case under 45 C and less than 10 C
  warmer (this list).
- If it fails: check the STOW position (test 8) and for binding.

### 12. Shovel at match end
- Do: end the match clock, or trigger the end cut, while the shovel swings. Film it.
- Measure: what the bail does then, and after power is cut.
- Pass: stops where it is: no drop, no kick back (this list).
- If it fails: tell the team; keep hands clear of the shovel.

### 13. Sensors (INIT)
- Do: hold a ball at each sensor; check each wall sensor with a tape.
- Measure: type, count, range.
- Pass: right type and count. Range: no limit yet (write down the error).
- If it fails: adjust the sensor or `WALL_GAIN`.

### 14. Gate turns (QB Gate Tuning)
- Do: one turn, then a quarter turn.
- Measure: turn time with each ball type.
- Pass: one full turn, no rubbing. Turn time: no limit yet (code assumes 0.35 s POLLEN, 0.5 s NECTAR,
  `config/QbTuning.java`).
- If it fails: free the crank; set `TURN_POLLEN_S` and `TURN_NECTAR_S`.

### 15. Flywheel spin-up (QB Manual TeleOp, safety glasses, shot line clear)
- Do: spin up to the preset three times, and let it coast down.
- Measure: time to ready, measured speed, hood angle on a gauge.
- Pass: right way; speed within 2% (POLLEN) and 3% (NECTAR) (`config/QbTuning.java`); hood within 1 deg (this list).
  Spin-up time: no limit yet (the AUTO planner assumes 0.5 s, `auto/plan/PlannerConfig.java`).
- If it fails: set `KV` until speed matches, then `KP` ([TUNING.md](TUNING.md)). Slower than 0.5 s: change `spinupS`.

## On blocks, with balls

### 16. Feed by hand
- Do: ten of each ball. Never into a running flywheel.
- Measure: counts, types, jams.
- Pass: ten counts of the right type ([FIELD-RUNBOOK.md](FIELD-RUNBOOK.md)), no false jam, stops at 4 held, shovel
  reaches GATE.
- If it fails: set the pass lengths (`PASS_LEN_POLLEN_TICKS`, `PASS_LEN_NECTAR_TICKS`) and sensor settings.

### 17. Feed speed, lift up, low battery
- Do: battery near 10.5 V (the code will not fire below that, `shot/ShotParams.java`). Lift up, feed both balls, fast,
  then slowly, also while driving hard. Also feed with the lift down. Film it.
- Measure: feed speed lift up and lift down, from the video; battery volts.
- Pass: every ball reaches the wheels, none slips out above the column. The raised lift needs at least 2.27 m/s
  (from `shot/KickerFeed.java` and the 150 mm travel in `QbConfig.java`).
- If it fails: do not shoot with the lift up. Tell the team; 12 V forward needs test 7a's optional part first.
  Enter the measured speeds in `feedDownMps` and `feedRaisedMps` (`ShotParams`).

### 18. Gate with balls
- Do: timed turns, then 20 single feeds.
- Measure: faults and double feeds.
- Pass: no `GATE_FAULT`, no double feed ([FIELD-RUNBOOK.md](FIELD-RUNBOOK.md)).
- If it fails: retune the turn times, or fix the crank.

### 19. Indexer jam
- Do: jam the indexer gently.
- Measure: volts, how long a reverse that cannot turn runs, whether it clears.
- Pass: backs up at 3 V or less (`io/IndexerOutputs.java`) and clears. A blocked reverse stops within about 0.3 s, and
  after three tries the driver sees a jam; each new press of reverse tries once more (this list).
- If it fails: if 3 V does not clear a real jam, tell the team. Only after a clean test 7a may `MAX_REVERSE_V` go up,
  to 4.25 at most (`io/IndexerOutputs.java`).

### 20. Filmed shots into a net
- Do: 240 fps video at several speeds and hood angles, both ball types, lift down and up.
- Measure: exit speed, launch angle, side angle, command-to-release time.
- Pass: no limit yet.
- If different from the code: set `ETA0_*`, `DALPHA_*_DEG`, `DPSI_DEG`, `CMD_TO_RELEASE_*_S` (`config/QbTuning.java`),
  with the lift-down values for the release time.

## On the floor and field

### 21. Weigh the robot
- Do: weigh it, ready to play.
- Measure: mass.
- Pass: 23.0 kg or less (`QbConfig.java`).
- If it fails: remove weight. Enter the measured mass.

### 22. Drive
- Do: slow mode first, then 2 m and a 90 deg turn.
- Measure: stick directions, pod counts, end position.
- Pass: every direction right, ends inside the goal ([FIELD-RUNBOOK.md](FIELD-RUNBOOK.md)), no wheel lifts. Distance
  error: no limit yet.
- If it fails: fix directions; tune follower gains and pod offsets.

### 23. Hard starts and stops
- Do: 20 each way, lift down, then lift up.
- Measure: shovel angle and wheel lift.
- Pass: shovel stays within 2 deg of STOW (`superstructure/ShovelMachine.java`), no wheel lifts.
- If it fails: lower `CAP_LIFT_DOWN_G` or `CAP_LIFT_UP_G`. Never raise them.

### 24. Measure the field
- Do: [FIELD-RUNBOOK.md](FIELD-RUNBOOK.md) section 3, wall inside faces and FLOWER centers first.
- Measure: three readings of each value.
- Pass: no limit yet (note the spread).
- If different: enter each value with its source.

### 25. Tags and webcam
- Do: under event light, park on a taped spot.
- Measure: robot pose against the spot.
- Pass: does not jump. Error: no limit yet.
- If it fails: check the camera mount, light, and `SIGMA_ANG_DEG` / `MAX_TAG_RANGE_M`.

### 26. FLOWER pull, shovel up to 13 degrees
- Do: on a real FLOWER, slowly, lift down, robot empty, intake running forward, hold LT in QB Manual TeleOp. Run it
  with balls, then with an empty FLOWER: with nothing rolling out, the tilt steps up from 9 to 13 deg (the ceiling,
  `superstructure/ShovelMachine.java`). QB Shovel Tuning stops at 9.2 deg, so it cannot reach 13.
- Measure: clearance at 13 deg, whether the balls drain, pull time.
- Pass: clears everything, balls drain, pull ends within 8 s (`ShovelMachine.java`). Clearance: no limit yet.
- If it fails: let go of LT. Fix the shape or standoff; set `DRAIN_DEG` if balls do not roll. Set `PULL_BENCH_PASSED`
  only after this passes.

### 27. FLOWER pipe color (before the first match)
- Do: look at the pipes. If any is yellow, press LT in INIT to turn the camera check off: an empty FLOWER could look full.
- Measure: what INIT shows.
- Pass: `FLOWER camera check: OFF` with yellow pipes, `ON` with green. With green, an empty and a full FLOWER read right.
- If it fails: leave the check off.

### 28. Still shots, then moving shots
- Do: still shots at the real HIVE from several spots, then moving shots, 20 per level.
- Measure: makes and misses.
- Pass: no limit yet. Raise speed only while the make rate holds ([FIELD-RUNBOOK.md](FIELD-RUNBOOK.md)).
- If it fails: set trims and aim. Raise `CAL_STAGE` only as each stage passes (AUTO will not fire below 2).

### 29. HIVE tips
- Do: film the first tips.
- Measure: tip time and how far balls spill.
- Pass: no limit yet.
- If different: enter the values for the team to use.

### 30. Auto and park
- Do: QB Auto on both alliances, then the forced park.
- Measure: contact and park time.
- Pass: no contact, parked before 0:00.
- If it fails: tell the team; `DISABLE_FORCED_PARK` only as a pit switch.
