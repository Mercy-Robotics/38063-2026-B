# First tests on the real robot

**Steps 1 to 10 and 25 are open. Steps 11 to 24 are open only with the safety release, commit `________`: while that blank
is empty, they are closed. Step 26 and later stay closed.** Step 25 is only tape measuring: it can be done at any time, with any version. Step 26 also waits until
the measured values are in the code and that version is checked.

Do these in order; do not skip ahead. Each step makes the next one safe. An adult is present with a hand on STOP, and
hands stay clear. Values marked placeholder or MEASURE in the code come from here. Save live values with Kinetic
"Write to code", then rebuild and reinstall.

**In every step where the flywheel turns or a ball can leave the robot:** safety glasses for everyone near it, nobody in the
shot line or behind the robot, and a hand on STOP. With the version for steps 1 to 25, this holds
whenever the robot is switched on, not only in the shooting steps: it can start a shot for a ball that is gone. **In every step where the shovel, lift, or turret can move, which starts
at the moment of START:** everyone stays outside its reach, except where a step has you move
a part by hand, with that part unpowered. Nobody reaches into an intake, lane, or gate that can turn.

Keep the **shovel servo** unplugged through step 5a; plug it in at step 6, only after 5a has passed. Keep the **indexer
motor** unplugged until step 7, except for its low-power check in step 1.

The **escapement servo** is on hold and not fitted: skip the escapement parts of steps 3 and 5, and leave its name in the
robot configuration.

If the robot loses its position and the turret then finds its zero again by itself, the next position can be wrong by the
turret's error, more the farther the HIVE is. Drive by eye, and zero the turret again in INIT before the next run.

No match OpMode (`QB TeleOp`, `QB Manual TeleOp`, `QB Auto`) is started before step 11: on START the lift drives down,
the turret may seek its stop, and the hood, escapement, and shovel move by themselves.

## Steps to repeat after an update

The team loads one version at a time. At each load, run `git log -1 --format=%h` in the folder it was built from, and write
that version and the date on this sheet: the robot does not show it. Then repeat these steps if they were already done.

The team's version for steps 1 to 10 is commit `32d61ca9d4736ea69525bf722eaeb5f79ea71b4c`, not the newest main. Load it with:

```
git fetch
git checkout 32d61ca9d4736ea69525bf722eaeb5f79ea71b4c
```

Print the newest sheet (from main), not the one in that commit. That version is not for matches.

For steps 11 to 24, load the safety release instead: `git checkout` followed by the commit named at the top of this sheet.

This table starts at version 30730ead. If the robot ran an older version, or you do not know which, start again at step 1.

| Change | Repeat |
|---|---|
| The safety release: the turret starts on the LEFT stop (+200), no longer on the -200 stop | 9, before step 11 or any match OpMode |
| QB Auto has a turret confirm in INIT, and needs it | 31 |
| A ball count that is too high clears itself (11) | 15, 17, 19, 20, and 20a |
| One ball at the gate, text only (12) | 20, if it was done with more than one ball loaded |
| BLUE goes to the right side of its HIVE (13) | None |
| The scoring spot assist follows the TIPs (15) | None |
| Limelight pipeline and warning (17) | None. Look for a Limelight line in INIT |
| Self-driving TELEOP looks for balls (16) | None |
| Shovel orders and indexer reads after a hub dropout (19) | 11a and 13 |
| Official field sizes, wall sensors, and parking (9) | None |
| Front distance sensor (14) | 14, the tape check of the front sensor |
| The intake ball sensor measures faster, loop time on the screen (18) | 11 and 16 for the loop time, 14 for the ball sensor, and 17, then do 17b and 17c |
| No false gate beam fault, and no wait on a ball that is not there (22) | 19, 20, and 20a |
| TELEOP takes the HIVE's side from AUTO (24) | None |
| A wheel dip with the gate beam still blocked ends the turn: no second turn, and no `GATE_FAULT` (25) | 15, 20, and 20a |
| A short Control Hub read gap in a turn no longer loses the turret's zero (26) | 9, 11, and 11a |
| The flywheel's gains have their own step (26) | 15a, then 16 again |
| INIT names a webcam that did not start and a lost Pinpoint pod (26) | None. Look for both lines in INIT |
| INIT lists the values not measured yet, the most important first. Nothing in the list stops START (26) | None. Read the list before START, and do the step that names the value |
| The self-driving park keeps off an opponent on the spot, and gives up stepping around a robot after three tries (27) | None |
| While the Control Hub is not read, the gate sensor (S2) proves nothing: no shot starts, and no ball is counted as gone (28) | 20 |
| A front distance sensor that stops answering for 1 s counts as unplugged (29) | 14, the tape check of the front sensor. With the robot still in INIT, no fault for it may show |

## On blocks, no balls, low power

- The Device Tester moves things from INIT on, before START.
- A positional servo jumps to its first position at full speed and keeps holding it.
- In QB Turret Tuning, one A after Y runs the whole turret sweep.
- The lift and the shovel can sink with the power off.

| # | With | Do | Pass |
|---|---|---|---|
| 1 | Kinetic Device Tester | Move each drive wheel, the intake, indexer, flywheel, gate, and both turret servos, one at a time at 0.2 power or less. Turret at mid-travel. Flywheel with no ball in the robot and safety glasses on. Not the lift, hood, escapement, or shovel yet | Each name moves only its own part, the right way. Both turret servos turn the ring the same way. Nothing creeps at 0. The indexer stays at 0.2 or less both ways (2.8 V), with power only, never velocity, on `indexer` |
| 2 | Device Tester, then each tuning OpMode | Press STOP with one wheel turning | Everything stops at once. In the QB tuning OpModes X, B, and BACK stop it too. A positional servo may keep holding after STOP: know where the power switch is |
| 3 | Axon programmer, servos on the bench | Program the hood, escapement, and shovel servos | Servo mode, the same range on all three, stall current under 3.0 A on the SPM channel (clamp meter) |
| 4 | Device Tester | Servo scale, no gear fitted: command 0.4, then 0.6. Then find both hood stops in 0.005 steps and record the volts | 0.2 turns about 71 deg (355 deg per unit). About 64 deg means 320: fix the degrees-per-unit constants before going on. No buzzing at a stop. `Hood.SERVO_AT_LOW_STOP`, `Hood.SERVO_AT_HIGH_STOP`, and the volts at the low and high stop, `Hood.FB_V_AT_MIN` and `Hood.FB_V_AT_MAX`, saved: until the volts are in, only preset shots fire |
| 5 | Device Tester | Command 0.5 before fitting the escapement gear, then find the open stop in 0.002 steps | `OPEN_STOP_SERVO_POS` and `SERVO_SIGN` saved; clamped does not stall |
| 5a | Robot power off, lift down, shovel servo unplugged | Swing the shovel by hand through its full travel with the turret at mid-travel, near each stop, and at four angles between, each with the hood at both ends | Nothing touches the turret, hood, or cables at any angle. The code only checks the lift height here, not the turret, so do not power the shovel until this passes |
| 5b | Robot power off | Look at how the gate finger's horn is fitted on its servo. Then push a POLLEN and a NECTAR by hand against the closed finger, the way each one feeds | The finger is within half a spline step (7 deg) of closed: if the next tooth would bring it closer, refit the horn. Neither ball can pass |
| 6 | Device Tester, lift down | Command 0.5 before fitting the shovel gear. Everyone outside its swing. Creep to STOW, then INSERT. Record position and volts at both | `STOW_SERVO_POS`, `FB_V_AT_STOW`, and `FB_V_AT_INSERT` saved (volts at least 0.05 apart). Commanding STOW reads the STOW volts. Until `STOW_SERVO_POS` differs from the placeholder 0.95, match code and QB Shovel Tuning never power this servo (if it really measures 0.95, enter 0.951) |
| 7 | QB Gate Tuning | Tap LB (indexer backward) | Turns backward briefly, never above 3 V (0.25 at 12 V), no strain on bracket QB-IDX-03. If it turns forward, the motor direction is wrong: stop and fix it, because the limit would guard the wrong way. If it turns backward, set `Indexer.DIRECTION_VERIFIED`: until then the indexer gets 3 V at most both ways, and the robot does not shoot |
| 7a | Device Tester, two adults, safety glasses | **Supervised stall test of bracket QB-IDX-03**, steps below | No whitening, crack, or lasting bend after five stalls at 12 V forward and five at 3 V in reverse. Until then the forward limit stays at 10 V |
| 8 | Device Tester, turret unpowered | Turn the turret slowly by hand from stop to stop | Counts change one way by about 25,000. No cable snags |
| 9 | QB Turret Tuning | Turret on the LEFT stop (+200: turn it LEFT, counter-clockwise from above, until it stops), hold the right stick button 1 s, turn by hand to mid-travel. The turret has no power until A starts a move. Hands off and out of its reach, then D-pad and A for one 30 deg step, then Y and A for the sweep | Right way, within 2 deg, never touches a stop. Hands and objects stay off the turret: if something holds it, press STOP and zero it again in INIT. Measure the full-power speed and set `Turret.FREE_DEG_PER_S` (the code assumes 507 deg/s, which makes the turret slower than it may need to be) |
| 10 | Device Tester | Lift: full travel by hand at power 0, then hands off and out of its reach, and taps at 0.15 or less from mid-travel | About 721 counts in 150 mm, rising going up. Moves the commanded way. The timed run is the one exception to the 0.15 limit: at a low battery, hands off and out of the lift's reach, power back to 0 as soon as the lift rests on its stop. Time the whole travel from the top down at `rezeroPower` (-0.2, `superstructure/LiftMachine.java`): `______` s. It must be under `rezeroBailPushS` (3.0 s); if not, stop and tell the team |

**After STOP, then INIT:** check the alliance and the position before START. A new INIT forgets things: QB Auto goes back
to RED and to the planner, and a TeleOp loses the ball count, the lift zero, the turret zero that AUTO handed over, and
any HIVE state from AUTO. Enter and confirm them again.

**Empty robot: press D-pad down in INIT until it shows `Balls: 0`.** The flywheel also starts when one ball is counted.
Glasses on, nobody behind the robot, nobody reaches in before STOP and a still flywheel. **Forced park:** only QB TeleOp parks by itself. QB Manual TeleOp
never does (its INIT shows `Forced park OFF: park by hand`), except with the version for steps 1 to 10, which parks in both.
Where it can park, press STOP within 1:30 of START, or set `Pit.DISABLE_FORCED_PARK` to true before INIT, and back to false
before step 31. A value set only live is lost at every power-off: set it again after each one, or use "Write to code" (then
rebuild and reinstall). With it off, INIT must list `OFF: DISABLE_FORCED_PARK`. If it does not, press STOP within 1:30.

**From step 16 on:** before every START, power off and check by eye that the gate finger is closed.

INIT may last several minutes before START. Step 14a checks that a long INIT raises no flywheel fault.

| # | With | Do | Pass |
|---|---|---|---|
| 11 | QB Manual TeleOp, first START | Zero the turret in INIT as in step 9. START, then lift up and down. Hands off the turret; if something held it, press STOP and zero it again in INIT. Then drive and run the intake for 2 minutes, flywheel off, and watch the bottom line of the Driver Station screen the whole time, `Loop N ms, worst M`: N is the average and M the longest loop of the last 3 s. Write down the highest N and M, and whether M was mostly over 25 | INIT moves nothing. Lift runs 2 to 148 mm without touching a stop. No servo buzzes. Turret and USB cables stay free. **Stop and tell the team** if N is over 20 or M over 40: the code counts loops over 20 and 40 ms as overruns (`LoopTimer`), and its loop budget test is 20 ms typical, 28 ms at the 95th percentile (`LoopPeriodPredictionTest`). Also **stop and tell the team before step 15 or any later gate step** if M is over 25 in more than half of the readings: in the simulator, loops of 30 ms with 5 ms of jitter left a fifth of the gate's turns in doubt |
| 11a | QB Manual TeleOp, wheels clear, lift down, turret at mid-travel and not aiming, no balls | Power off: lead the plug of the Expansion Hub's data cable, or an extension, out to where no moving part reaches. Pull it and plug it in only there. If that can't be done, leave out the last part (plugging it in again with the roller running) and tell the team. START, hold the indexer running forward, then pull the cable. Film it. Press STOP, plug the cable in, and repeat with STOP pressed right after the pull | The roller stops within 3 s both times. Write down how long it ran on: no code can reach a hub with its cable out, so only the hub's own timeout stops it. Then pull the cable and plug it in again in under 1 s, with the roller running: it stops, and it turns again only on a new command |
| 11b | QB Manual TeleOp, wheels clear, no balls | START, hold a drive stick, and pull that gamepad's plug | The wheels stop. If they do not, press STOP and tell the team |
| 12 | QB Manual TeleOp | Before START, fix a current meter and a temperature probe to the shovel servo, to be read from outside the shovel's reach. Shovel held at STOW for 10 minutes: note current and case temperature at 0, 2, 5, and 10 minutes | Within 0.05 A of the same servo idling with no load and under 0.25 A, no buzz or hunting, case under 45 C and less than 10 C warmer |
| 12a | QB Manual TeleOp | Shovel still at STOW, then at INSERT, drive running, flywheel off: log its feedback volts for 10 s each, and write them down. If the robot refuses INSERT, do only the STOW part | Standard deviation 10 mV or less. If it is higher, widen `seatStillBandRad` before the shovel is used |
| 13 | QB Manual TeleOp | End a match clock, or trigger the end cut, while the shovel swings. Everyone stays clear of its swing | The bail stops where it is: no drop, no kick back. Film what it does once the OpMode ends and the servo loses power |
| 13a | QB Manual TeleOp, wheels clear, **no balls**, turret zeroed as in step 11, a hand on STOP, nobody within reach of the shovel or the lift. Only after steps 5a, 6, 11, and 12a passed | Drop a pull as the lift starts up: hold LT until the shovel is swinging out, then let go and at once hold D-pad right for under half a second. Do it 5 times, letting go of LT earlier and later in the swing | Both come home by themselves within about 5 s: lift down, shovel at STOW, no fault. If the lift zero shows as unknown, do not do this step. With the shovel out and no lift zero, the robot pushes the lift down for 3 s (`rezeroBailPushS`, the travel timed in step 10), stows the shovel, then tests the lift encoder. Known limit: a lift jammed part way up reads as down. If the two touch, or one stays out, press STOP, take the power off, and tell the team. If the shovel does not swing out (`Shovel.PULL_BENCH_PASSED` is still false), leave this step out, write that down, and do it after step 27 |
| 14 | QB Manual TeleOp in INIT, do not press START. Then the Device Tester, with no motor or servo command | In INIT, compare each wall sensor with a tape. Then the ball sensors, in the Device Tester because QB Manual TeleOp reads S1 only after START: power off, fix a ball at S1 and one at S2 with tape, hands out, power on, and read `s1Color` and `s2Beam`. Read both empty too. Take the tape and the balls out with the power off, before any other step | Ranges within a few mm. If not, correct `Loc.WALL_GAIN`. `World.WALL_ROBOT_RANGE_M` stays 0 until step 26a. `s1Color` under 40 mm with a ball and over 40 mm without, and `s2Beam` Off (false) with a ball and On (true) without. Type and count are checked in 17 |
| 14a | QB Manual TeleOp in INIT, no balls, do not press START | Leave it in INIT for 5 minutes, hands off the robot, then read the screen | No flywheel fault on the screen. Nothing moves |
| 15 | QB Gate Tuning | One turn, then a quarter turn. Then read the rate on the screen after a full turn lands where it started, and write it down on this sheet | One full turn, no rubbing, at 0.85 to 1.05 of the code's rate, now 15.3 to 18.8 rad/s. Below or above that, stop: no step from 16 on with a ball in the robot until the team has put the measured rate in the code, because the gate can stop open and let a second ball out |
| 15a | QB Manual TeleOp, safety glasses, **no ball in the robot**, shot line clear, turret zeroed as in step 11, hands off the robot (the turret and hood move too), Kinetic's Tunables panel and the flywheel's speed graph open | Hold RT: the flywheel spins to the preset and no ball is fed. Start with `Shooter.KV` as shipped and `Shooter.KS` and `Shooter.KP` at 0. (1) Press D-pad up 3 times for the far preset, and change `KV` by 0.0005 at a time until the measured speed meets the target. (2) Press D-pad down 6 times for the near preset, and raise `KS` by 0.05 V at a time until it meets the target there. (3) Repeat 1 and 2, and stop as soon as both presets are within 2%; it takes several rounds. (4) Set `KP` to 0.01 and double it until the speed swings, then save half of that. Release RT between changes if anything sounds wrong | Measured speed within 2% of the target at both presets, steady, and back at the target without swinging after each start. `KV`, `KS`, and `KP` saved |
| 15b | No OpMode: **wheel off and power off**, hands only, nothing spinning. Lift down | Turn the gate crank by hand until the finger has opened 34 mm from closed (90 deg of the crank) and push one ball of each type by hand onto it from the indexer side. Then open it 2 mm at a time, pushing again each time, and write down on this sheet the opening at which a ball first slips past | No ball slips at 34 mm, and none before 51 mm (120 deg). The code lets the lane push a ball onto a finger that may be 90 deg past closed (`holdTurns` in `GateCrank.java`), and 120 deg is only an estimate in that file: nobody has measured it. If a ball slips first at 46 mm, set `holdTurns` to 0.22; at 41 mm, 0.20; at 34 mm, 0.17; below 31 mm, 0.15 (the same as `closedTurns`, which turns the rule off). If a ball slips at 14 mm or less, stop: no step with a ball in the robot until the programmer has changed `closedTurns` too. Have the change made before step 17 |
| 16 | QB Manual TeleOp, safety glasses, shot line clear | Put the angle gauge on the hood before START and read it from outside, or measure the hood with the flywheel stopped. Spin the flywheel to the preset. With it running, repeat the shovel log of step 12a, and read the `Loop` line again and write it down | Right way, within 2% (POLLEN) and 3% (NECTAR). Hood within 1 deg on an angle gauge. Shovel feedback within step 12a's limit. `Loop` within step 11's limits |

Step 15b: between two values, use the next smaller opening's setting. For 46 to 51 mm that is 0.22.

### Step 7a: stall test of QB-IDX-03

The code limits the indexer motor to 10 V forward and 3 V in reverse, because a stall loads this printed bracket.
Reverse is the weak way: it pulls the print layers apart at the bearing seat. Calculated stress leaves room for 12 V
forward, but the strength is from a data sheet, not from our print.

1. Confirm that the **new QB-IDX-03** is on the robot. New: longest side 129 mm, smallest overall side 47 mm, about 50 g
   without supports. Old: 124 mm, 38 mm, and about 24 g at most. If it is the old one, **stop**: do not run this test, and
   do not run the indexer until the bracket is replaced.
2. Do it after step 7, with the robot on blocks, a charged battery, the lane and column empty, and a spare bracket at
   hand. Photograph the bracket from both sides, close up. One adult runs the Device Tester, the other watches the
   bracket from behind a clear shield and has a hand on STOP.
3. Power off. Wedge a block of wood against the column wheel that QB-IDX-03 carries, so that it cannot turn forward.
   Fingers stay out from here on.
4. Read the battery volts. Power = wanted volts / battery volts. The Device Tester skips the limits, so check the number
   twice. **Forward first. Never go over 3 V in reverse: 12 V in reverse would break it.**
5. Stall it for half a second at 6 V, then 8, 10, and 12 V. After each one: power off, look (next step), and wait
   30 seconds so the motor cools. Film each stall.
6. Look with a bright light for whitening, cracks along the print layers, and bending, above all at the post's lip and the
   saddle around the pulley. Compare with the photos.
7. If 12 V is clean, stall it four more times at 12 V and look again after each.
8. Power off. Move the block so that the wheel cannot turn backward. Stall it in reverse for half a second at 2 V, then
   five times at 3 V (0.25 at 12 V), and look after each one: above all for a **crack along the print layers at the
   bearing seat**. Photograph the seat.

**Stop at once** on any crack, whitening, creak, bend that stays, slipping belt, hot motor, or wheel that turns against the
block. Replace the bracket, keep the limit at 10 V, and tell the team.

If all of them pass, change one constant, `MAX_FORWARD_V` in `io/IndexerOutputs.java`, from 10.0 to 12.0. Then measure the
feed speed and release time again (step 21). The reverse limit stays. If only a reverse stall marks the bracket,
do not run the indexer backward, and tell the team.

## On blocks, with balls

**One ball at a time:** until step 20a has passed, have only one ball in the robot whenever the gate turns (step 20a itself
loads two). After step 17, take the four balls out by hand with the power off.

**Forced park, steps 17 to 21a:** QB Manual TeleOp never parks by itself, so this is only for a step run in QB TeleOp:
press STOP within 1:30 of START, or have `Pit.DISABLE_FORCED_PARK` true. The robot knows its position when tags are in view
(step 20a), and it would then drive its wheels on the blocks. A value set only live is lost at every power-off: set it
again, or write it to code. INIT must list `OFF: DISABLE_FORCED_PARK`. Set it back to false before step 31.

**Count the balls by eye.** The robot's count can be too low. Look into the robot before each gate turn: nothing
turning, hands out, from the side, never from behind.

**In MANUAL the robot shoots out the back:** nobody stands behind it until the flywheel has stopped.

**After a gate that was held or may not have closed:** press STOP, switch the power off, take the ball out, and check that
the gate finger is fully closed. Then start the OpMode again. The code cannot see a gate that is held half open.

| # | Do | Pass |
|---|---|---|
| 17 | Feed ten of each ball: let it roll into the intake, hands never closer than the ball. Everyone outside the shovel's swing. Count the balls by eye: the robot's count can be too low. Look into the robot before each gate turn: nothing turning, hands out, from the side, never from behind | Ten counts of the right type, `Count.PASS_LEN_POLLEN_TICKS` and `Count.PASS_LEN_NECTAR_TICKS` saved, no false jam, stops at 4 held, shovel reaches GATE |
| 17a | One loose POLLEN on a tile, drive at it at walking speed with the intake on, 10 tries, film from the side | The roller pulls it in every time and does not push it ahead |
| 17b | **Repeat step 17 after the S1 rate fix**, also when it passed before: S1 now measures every 6.25 ms (color every 25 ms) instead of every 100 ms. No "S1 color sensor is slow" warning at INIT, and no `S1_NOT_WORKING` while running. Let each ball roll into the running intake, hands never closer than the ball. Everyone outside the shovel's swing | Ten of each: ten counts of the right type, none counted twice or missed. A miss or a double count fails the step: write down the `Loop` line and tell the team. By calculation a fast POLLEN is missed 0.5% of the time at a 20 ms loop, 12% at 28 ms, and 41% at 40 ms |
| 17c | S1 noise, in the Device Tester with no motor or servo command: watch the distance of `s1Color` for 10 s with the sensor empty, then for 10 s with one ball fixed at S1 with tape (POLLEN, then NECTAR). Power off each time to put the ball in or take it out, hands out before power on. Take the tape and the ball out with the power off, before any other step. Write down the lowest and highest value of each. NaN with the sensor empty: tell the team. MEASURE the read's time with no ball in the robot and hands out: in QB Manual TeleOp after START, touch no button and note the `Loop` line with S1 working, then remove `s1Color` from the robot configuration, INIT again, note it again, and put it back | Every ball reading under 40 mm, every empty reading over 40 mm, and the spread small beside the distance between them. Write down the difference (estimated 2 to 7 ms) |
| 18 | **Safety glasses, shot line clear.** Lift up, let one POLLEN, then one NECTAR roll in, one at a time, fast and then slowly, hands never closer than the ball | No ball slips out of the gap above the column, and every ball reaches the wheels, also while driving hard on a low battery (the raised lift needs about 2.45 m/s for POLLEN; the 10 V limit gives about 3.0 with one ball and 2.6 with four on an 11 V battery, both calculated). Film it: nobody has measured the drag |
| 19 | Power off. Put a soft foam block in the indexer, hands out, then START and run it forward. Power off again to take the block out. Never a hand or a stick while it can turn | It backs up at 3 V or less and clears. A reverse that cannot turn stops within about 0.3 s, and after three tries the driver sees a jam; each new press of the reverse button tries once more. After three presses in a row that do not turn it, the next press works only after 2 s. If 3 V does not clear a real jam, tell the team: after a clean step 7a, `MAX_REVERSE_V` may go up to 4.25, never higher |
| 20 | Gate: 20 single feeds, one ball loaded each time, with the rate from step 15. Leave out the timed turns (D-pad right in QB Gate Tuning) until 20a has passed: two balls in one turn would save a wrong rate | No `GATE_FAULT`, no double feed. After a `GATE_FAULT`, never press Y: press STOP and clear the gate as described above |
| 20a | **QB Manual TeleOp, safety glasses, two balls loaded, lift down.** Hold RT until the first ball leaves, then let go at once, because holding it fires again. Letting go of RT is not a stop: a turn that has started goes on, so STOP is the stop. RT is refused without a position fix under 1.5 s old (AprilTags in view). Film from the side: 5 tries with two POLLEN, 5 with a POLLEN in front of a NECTAR, and 5 with a NECTAR in front of a POLLEN. Press STOP if the gate buzzes or a ball holds it, and clear it as described above | One ball out per turn, and the gate closes every time. Write down for each try: balls out, whether the gate closed, every `GATE_FAULT`, and every second gate turn that starts by itself. Save the match log of each try, and write down the battery volts and wheel speed. After a `GATE_FAULT`, never press Y (it is for matches only): press STOP and clear the gate as described above. An empty robot with a faulted gate beam shows the same fault. Nobody knows yet whether this passes. **Passed: one ball per turn and a closed gate in all 15 tries. This clears only two balls with the lift down, for the next steps. Three or four balls and two or more with the lift up wait for 20b. It clears no match. Anything else: stop, send the film and the logs, and load and fire only one ball at a time in every later step** |
| 20b | **Like 20a, only after 20a has passed, and only when more than two balls are needed.** Film from the side, one ball per pull of RT, until the robot is empty. In this order: lift down with three balls, lift down with four, lift up with two, lift up with four. Ten tries each: four with POLLEN only, two with NECTAR only, two that start with POLLEN and alternate, two that start with NECTAR and alternate | The same as 20a for every ball of every try. Each part clears only its own load and lift height; go to the next part only after all ten tries passed. Anything else: stop, send the film and the logs, and stay with the last load that passed |
| 21 | **Safety glasses, shot line clear.** Shoot into a net and film at 240 fps | Feed speed (lift down and up) and command-to-release time (`Shot.CMD_TO_RELEASE_POLLEN_S`, `Shot.CMD_TO_RELEASE_NECTAR_S`, lift down) saved |
| 21a | **Safety glasses, shot line clear.** Lift up (hold the manual raise), let the balls roll in, hands never closer than the ball, indexer at 10 V, film the ball leaving the column at 240 fps: five of each ball at 11, 12, and 13 V, one ball aboard, and only after 20b has passed with the lift up also the first of four | At least 2.45 m/s for POLLEN and 2.3 m/s for NECTAR every time (it climbs 288 and 253 mm without drive). If not, do not use lift-up shots: the code lowers the lift before it fires, so nothing else changes. Save the speeds |

## On the floor and field

**Empty robot: press D-pad down in INIT until it shows `Balls: 0`.** The flywheel also starts when one ball is counted.
Glasses on, nobody behind the robot, nobody reaches in before STOP and a still flywheel. **Forced park:** only QB TeleOp parks by itself. QB Manual TeleOp
never does (its INIT shows `Forced park OFF: park by hand`), except with the version for steps 1 to 10, which parks in both.
Where it can park, press STOP within 1:30 of START, or set `Pit.DISABLE_FORCED_PARK` to true before INIT, and back to false
before step 31. A value set only live is lost at every power-off: set it again after each one, or use "Write to code" (then
rebuild and reinstall). With it off, INIT must list `OFF: DISABLE_FORCED_PARK`. If it does not, press STOP within 1:30.

| # | Do | Pass |
|---|---|---|
| 22 | **Weigh the robot** | 23.0 kg or less. Enter the measured mass |
| 23 | Drive in slow mode, then 2 m and a 90 deg turn | Every stick direction right, pods count the right way, ends inside the goal, no wheel lifts |
| 24 | 20 hard starts and stops each way, lift down only: the code lowers a raised lift above 0.3 m/s | The shovel stays within 2 deg of STOW |
| 25 | Measure the field with the form [FIELD-FORM.md](FIELD-FORM.md), walls and FLOWERs first | The form is filled in and sent to the team. The values are entered with their source ([FIELD-RUNBOOK.md](FIELD-RUNBOOK.md) section 3) |
| 26 | Tags and webcam under event light. First note the pipeline shown in the Limelight web page, set it to another one, and start INIT | The Limelight returns to pipeline 0 (the AprilTag pipeline) and tags appear. Pose matches a taped spot and does not jump. Set `Loc.SIGMA_ANG_DEG` from the spread of the tag angles with the robot still |
| 26a | QB Manual TeleOp after steps 14 and 26, with a second robot or a box of its size that somebody places while ours stands still. Field page open | Set `World.WALL_ROBOT_RANGE_M` to 0.6 (the simulator's value). First stand with each of the four sides in turn 0.5 to 0.9 m from a bare field wall for 2 s, because a side counts only after it has read a wall right. Then stand for 60 s with nothing near. Then put the box 0.4 m from each side in turn | Nothing near: no red robot circle from these sensors. Box: a circle on its side within 1 s, gone within 1 s after it is taken away. If a circle appears with nothing near, set it back to 0 and do step 14 again |
| 27 | Shovel at a real FLOWER, slowly, lift down | Clears everything, balls drain. Set `PULL_BENCH_PASSED` only after this |
| 28 | **Look at the FLOWER pipes before the first match.** The camera check is on and counts yellow pixels. If any pipe is yellow, hold LT for 1 s in INIT to turn it off, because an empty FLOWER could look full | INIT shows `FLOWER camera check: OFF` with yellow pipes, `ON` with green ones. With green pipes, an empty and a full FLOWER both read right |
| 29 | **Safety glasses, shot line clear, everybody outside the field.** QB TeleOp in AIM_ASSIST (in every INIT, hold X 1 s: 2 blips): from `CAL_STAGE` 2 on, the default AUTO_SCORE fires with no button. RT, here and in MANUAL, is refused without a position fix under 1.5 s old. Still shots, then moving shots. Fit `Shot.ETA0_*`, `Shot.DALPHA_*`, and `Shot.DPSI_DEG`, then the `Shot.SIGMA_*` spreads ([FIELD-RUNBOOK.md](FIELD-RUNBOOK.md) section 2) | Raise `CAL_STAGE` only as each stage passes |
| 30 | Film the first HIVE tips | Tip time and spill reach taken from the video |
| 30a | On the same film, and five hand pushes of a CELL as hard as a bumped robot would, our robot off: time each from the HIVE's first movement until the CELL is at rest | Write down the longest time in seconds. It goes in `swingS` in `localization/TagUpdate.java` (3.0 now, from the simulator) |
| 30b | QB Manual TeleOp, flywheel stopped, robot still, tags of both CELLs of one HIVE in view (four on each), Field page open. First 60 s with nobody near the HIVE, then push one CELL slowly about 10 mm with a pole, a hand on STOP, and let it swing, the pole clear of the tags | Write down how far the drawn pose moves in each part (cm). Still: tag fixes keep coming. Swinging: the pose moves 3 cm or less. If fixes stop on a still HIVE, raise `swingShare` in `localization/TagUpdate.java` by 0.005; if the pose follows the swing, lower it by 0.005 (0.025 now, from the simulator) |
| 30c | QB TeleOp, flywheel stopped, lift down, no balls, nobody on the field, one person with a hand on STOP. Forced park with a stand-in, **not with another robot**: a light, empty cardboard box, 18 in long and wide, with an opponent's ROBOT SIGN on each side. Let the match clock run down and leave the sticks alone. First three runs without the box. Then three each with the box on our parking spot, and with it beside the spot in our LOADING ZONE, on both alliances. Film from above or from the side | Without the box: parked before 0:00. With it: the box is never touched, and the robot parks on free space or stops short. Ending outside the zone is fine here. Write down the smallest gap, from the film. If the box is touched or the robot heads for it at speed, press STOP, save the log, and do no step after this one |
| 31 | **Not yet, and no matches, until 30c has passed on this robot with a version that has the parking fix (27).** Then, with safety glasses and the shot line clear: QB Auto on both alliances (in INIT, every time: push the turret against the LEFT stop; Lift down, turret on the LEFT stop, hands off, hold RS 1 s, read on the Driver Station that the zero is set. LEFT is counter-clockwise from above; the first line reads `Turret set by hand, no tag yet.` or `Turret confirmed.` (`TURRET CONFIRM REFUSED`: the turret is off its stop, or the robot stands crooked on its start), and during the run `TURRET NOT CHECKED BY A TAG` is gone within a few seconds), then the forced park | No contact, ends parked before 0:00 |
| 31a | **Not yet, like step 31.** Forced park beside a second robot, five tries each: it stands still for the whole park; then it drives slowly at ours once ours is parked | Write down, standing: how often the Driver Station says `AUTO PARK: giving a robot way` (must be 0); driving: the gap when it says so, from video. False yields: raise `YIELD_MPS` or `YIELD_MOVE_M` in `teleop/ForcedPark.java`; a yield after contact: lower them (0.15 m/s and 0.08 m now, from the simulator) |
