# Queen Bee robot code (team 38063, BIOBUZZ 2026-27)

This is the code skeleton for Queen Bee, robot concept H. It is a standard FTC Robot Controller project on SDK 12.0.0, the same SDK version the team repo uses. All team code is in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/queenbee`.

Status: the project compiles, builds a debug APK, and passes 195 JVM unit tests in 25 classes. No part of it has run on a robot yet. Every value marked `[VERIFY]` or `[TUNE]` in `config/` is a placeholder until it is measured on the robot.

The app uses the same application id as the team app (`com.qualcomm.ftcrobotcontroller`). Installing this APK replaces the team's app on the Control Hub.

## Layout

| Folder | What is in it | Hardware imports? |
|---|---|---|
| `config/` | `QueenBeeConstants` (all tunables), `HardwareNames` (configuration names and the `PORTS` table, the single source for ports and connector labels), `Port` (one row of it), `PortDocs` (builds `docs/ports.md` and `robot-config/QueenBee.xml` from `PORTS`), `Controls` (gamepad map), `Button` | No |
| `logic/` | All the decision logic. It is pure Java and is unit-tested on the JVM. | No |
| `logic/game` | `BallType` (POLLEN, own NECTAR, opponent NECTAR, unknown) and `MatchClock` | No |
| `logic/sensing` | Color classifier, hysteresis edges, median filter | No |
| `logic/indexer` | `BallCounter`: count, FIFO, limitCount, tokens, the feed rule, the AUTO-to-TeleOp snapshot, and the e/c/u gate-window accounting. `IndexerLogic`: staging, gate, shot window, misfeed retry, jam rule, and purge. `PassMeter`: the S1 double-pass rule. `PurgeCheck`: the purge pass or fail. | No |
| `logic/intake` | `IntakeLogic`: intake, stop at 4 (G407), FULL pulse and the NNN skip, S1 reject (G408), webcam guard, and FLOWER hand-back | No |
| `logic/shooter` | Shot tables and selector, flywheel speed and control, dip detector, `FireControl` (the one-button fire gate, including the Limelight fix window), and `AimSolver` | No |
| `logic/turret` | `TurretWrap` (cable-wrap and soft limits), `TurretZero` (the encoder offset: the hand zero on the left stop, a stall re-home, or carried), `TurretHoming` (the driver's fallback stall re-home: stall on the stop ring, zero, back off, FAULT on a timeout or a dead encoder), `TurretStallWatch` (a stall, measured as travel over a window, flags a bad zero; turret power is then cut and auto-fire blocked until a re-home), and `TurretController` (PD with the speed taper near the soft limits) | No |
| `logic/vision` | The Limelight on the turret (decisions 12, 13, and 15): `LimelightGeometry` (camera pose from the turret angle and lift height, pitch-corrected bearing and elevation, portrait roll), `TagMap` (HIVE-state tag positions and the own-alliance filter), `PoseHistory` (pose, turret, and lift at the frame's capture time), `TagBearingFix` (camera position where two or more tag bearing lines cross: range from angular spacing, not from elevation and pitch), and `LimelightTracker` (frame gates, the HIVE-state vote and tip detection, aim trim, the zero-suspect check, the fix for the fire permit, and pose fixes) | No |
| `logic/lift` | `LiftLogic`: stall homing on the lower stop (FAULT on a timeout or no encoder motion), soft limits 0 to 146 mm, the carried-zero check, and the shed check before lowering | No |
| `logic/flower` | `FlowerTool`: the FLOWER state machine from concept-H.md sections 4 and 5 | No |
| `logic/control` | Modes (POLLEN, NECTAR, FLOWER, MANUAL), button edges, the LED pattern, and `SoftLimits` (hood, visor, FLOWER swing and bolt, gate) | No |
| `logic/drive`, `logic/geometry`, `logic/field` | Mecanum math, go-to-pose, `AccelLimiter` (the TeleOp acceleration and braking cap, slewed in the field frame), `OdometryCorrection` (the software field-from-odometry correction: pose fixes never write the Pinpoint in play), poses and angles, alliance half turn, field points (Pedro frame, inches), `WallRanging` (the four wall distance sensors), `ContactAnchors` (GARDEN corner, LOADING ZONE, and FLOWER seat re-anchors), and `PoseDrift` (drift per source) | No |
| `logic/auto` | Route library: `Step`, `AutoRoute`, `RouteCatalog`, `RouteRunner`, `RoutePicker`, and the `AutoActions` interface | No |
| `logic/telemetry` | `Topics` (Kinetic names and roles), `RobotSnapshot`, `SnapshotPublisher`, `TelemetrySink`, and `ControlSheet` (controller labels) | No |
| `hardware/` | Null-safe device lookup, the Axon servo with feedback, and the gamepad helper | Yes |
| `subsystems/` | One class per mechanism: Drive (mecanum and Pinpoint), Intake, Indexer, Lift, Turret, Shooter (with hood), FlowerTool, Vision (Limelight frames with latency, webcam placeholders), WallSensor (the four wall distance sensors), and LED | Yes |
| `robot/QueenBee.java` | Connects the logic to the subsystems and runs the loop. It also implements `AutoActions`. | Yes |
| `kinetic/` | `KineticBridge`: Kinetic telemetry, tunables, and controller labels through reflection. Every call does nothing when the library is missing. `DashboardSetup`: runs the setup once at app start (`@OnCreateEventLoop`). | No compile-time Kinetic dependency |
| `opmodes/` | `Queen Bee TeleOp`, `Queen Bee Auto` (Driver Station route picker), and `Queen Bee Port Check` | Yes |

Unit tests are in `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/queenbee/`.

## How to build

Use JDK 17. Run these commands in PowerShell from this folder:

```powershell
$env:JAVA_HOME = "C:/Program Files/Eclipse Adoptium/jdk-17.0.19.10-hotspot"
.\gradlew.bat --offline :TeamCode:assembleDebug        # APK: TeamCode/build/outputs/apk/debug/TeamCode-debug.apk
.\gradlew.bat --offline :TeamCode:testDebugUnitTest    # JVM unit tests
```

`local.properties` points to the Android SDK at `C:\Users\ericj\AppData\Local\Android\Sdk`. Remove `--offline` if the Gradle cache does not have the dependencies yet.

## Kinetic telemetry

The project does not copy Kinetic's source. `KineticBridge` looks up `com.kinetic.Kinetic` at run time:

- If the team installs the library (Kinetic: Settings > About > Update Kinetic in this project), the bridge publishes to it.
- Without the library, the bridge does nothing.
- In competition mode, the bridge returns at once.
- The bridge never throws into robot code.
- Each OpMode calls `kinetic.loop()` as the first line of `init_loop()` and `loop()`, as the contract asks.
- At app start, `DashboardSetup` registers `QueenBeeConstants`, `Controls`, and `HardwareNames` as tunables, sets the field frame and robot size, and sends the controller labels for both OpModes (`ControlSheet`, built from `Controls`). The tunables work in competition mode too; the labels are sent only outside it.
- `KineticBridge.CHECKED_KINETIC_VERSION` is `1.8.3`. If the installed library reports another version, the Driver Station shows a warning in INIT.

| Data | Topic and role |
|---|---|
| Pose | odometry `Robot`: pose, velocity, and tags in view. The field frame is set to `pedro`. |
| Ball count | `Indexer/HeldPollen` and `Indexer/HeldNectar` (`heldCount`, element pollen or nectar; they add up to `held`, with UNKNOWN balls in HeldPollen), `Indexer/HeldUnknown`, `Intake/HasPiece` (`gamePiece`), `Shooter/Shots` (`launchCount`) |
| Count model | `Indexer/Held`, `Indexer/LimitCount`, `Indexer/Unconfirmed`, `Indexer/Mix`, `Indexer/Suspect` |
| States | `Robot/Mode`, `Intake/State`, `Intake/Visor`, `Indexer/State`, `Flower/State`, `Flower/Reason`, `Flower/Pulls`, `Shooter/FireBlock`, `Shooter/RangeIn`, `Turret/Homed`, `Turret/HomeState` and `Lift/HomeState` (`IDLE`, `HOMING`, `DONE`, or `FAULT`), `Auto/Step` |
| Sensors | `Sensors/S1Mm`, `Sensors/S1Hue`, `Sensors/S2BeamBroken`, `Sensors/S3Mm`, `Sensors/WallFrontMm`, `Sensors/WallLeftMm`, `Sensors/WallRightMm`, `Sensors/WallRearMm` |
| Limelight and drift | `Vision/FixAgeSec`, `Vision/AimTrimDeg`, `Vision/Reject`, and `Drift/Wall`, `Drift/Tags`, `Drift/Contact` (count, RMS, and last reference-minus-odometry error per source) |
| Mechanisms | `Shooter` (rpm), `Turret`, `Hood`, `Lift`, and `FlowerSwing`, each with a setpoint, a measured value, and an at-target flag |
| Events | `status` (sent only when it changes; a turret or lift homing FAULT is an `error`), plus `mark` on each shot and each new ball |

## Ports and connector labels

`HardwareNames.PORTS` is the only port plan. Two files are generated from it, and `PortDocsTest` fails if either one differs from the code:

- [`docs/ports.md`](docs/ports.md): every lead with its hub port, connector label, hub-side label, module, and module disconnect, plus a printable label list and the spare ports.
- [`robot-config/QueenBee.xml`](robot-config/QueenBee.xml): the Driver Station configuration for both hubs. Copy it to the Control Hub's `/sdcard/FIRST/` and activate it. Add the Limelight and the webcam with Scan (they carry per-unit serial numbers).

To change a port, edit `HardwareNames`, then run `.\gradlew.bat --offline :TeamCode:testDebugUnitTest -PupdatePortDocs=true` to rewrite both files.

Label rule (standing rule 21): each lead carries its configuration name. A second lead adds its role: `flywheel (enc)` for a motor's encoder cable, `frontLeft (enc: turret)` for the turret Through Bore on the front-left motor's encoder port, and `s2Beam (emitter power)`. Each shared analog connector's Y lead is labeled with both names at the hub end: `s3Laser + visorFeedback`, `hoodFeedback + wallLeft`, `flowerSwingFeedback + wallRight`, and `flowerBoltFeedback + wallRear`.

## Controls (TeleOp, gamepad 1)

The layout keeps the team's controls and adds four mode buttons.

| Control | Job |
|---|---|
| Left stick | Drive (field-centric; Menu switches to robot-centric) |
| Right stick x | Turn |
| LB | Slow mode |
| RB | Intake (stops at 4) |
| RT | Fire. One button: each ball fires when every check in `FireControl` passes. |
| LT | The mode's assist. In FLOWER mode, it runs the FLOWER tool while held. |
| Y and B | Unjam the indexer (Y) or the shooter (B). Hold both for 1 s to run the purge check. |
| A and X | Reverse the intake fast (A) or gently (X) |
| View (hold) | Reset the heading |
| D-pad up | Hand shoot |
| D-pad down | Park: lowers the lift now. The drive to the LOADING ZONE is a placeholder. |
| D-pad left | POLLEN mode |
| D-pad right | NECTAR mode |
| Left stick press | FLOWER mode |
| Right stick press | MANUAL mode (press again to go back) |

In MANUAL mode, the D-pad sets the shot range in steps and controls the lift. Hold D-pad right for 1 s to re-home the lift, or D-pad left for 1 s to re-home the turret by a slow stall into its left hard stop (the fallback when the hand zero is wrong). Each hold starts one homing. The turret never homes by itself.

The stick drive is slew-limited to the TeleOp acceleration and braking cap (decision 11): 0.45 g with the lift down, 0.36 g with it raised, interpolated by lift height (`DriveAccel`; the braking cap has its own tunables, `BRAKE_CAP_*`, equal by default). The slew runs in the field frame, so spinning while driving straight is not slowed. Letting go of the sticks ramps the robot to a stop at the cap instead of locking the wheels. Drivers, plan for it [calc]:

| Case | Stopping |
|---|---|
| Lift down, from about 1.5 m/s at 0.45 g | about 0.34 s and 0.26 m (10 in); locked wheels in BRAKE would take roughly 0.12 to 0.19 m |
| Lift raised (drive scale 0.5, about 0.75 m/s) at 0.36 g | about 0.21 s and 0.08 m (3 in) |
| Full forward to full reverse, lift down | about 0.7 s |

Gamepad 2 View (Back) toggles a driver override of the "recent Limelight fix" fire rule. It is a proposal (P8 below) and does nothing until `Vision.TELEOP_OVERRIDE_ALLOWED` is set.

In INIT, D-pad left and right pick RED or BLUE. In AUTO INIT, D-pad up and down pick the route. In TeleOp INIT with no count from AUTO, D-pad up and down set the number of balls in the robot (see "Ball count between OpModes").

## Ball count between OpModes

| Case | Count at TeleOp INIT |
|---|---|
| AUTO ran and stopped less than `Count.HANDOFF_MAX_SEC` (120 s) ago in the same app process | Carried from AUTO STOP: held, types, unconfirmed, and suspect. A FLOWER token still pending is carried as one more held ball (type unknown). The handoff is used once. |
| No AUTO handoff (practice, restart, or a second TeleOp) | `held = 4`, types unknown, suspect (sensors.md F36). The intake stays stopped until shots or a passed purge check bring the count down. The driver can count the balls by eye in INIT and set the number with D-pad up and down. |

`QueenBee.stop()` also carries the pose, the alliance as picked at PLAY, the turret offset (the hand zero or a stall re-home), and the lift zero to the next OpMode. A TeleOp that starts without a carried turret zero (on its own, or after an app restart between AUTO and TeleOp, when the turret is wherever AUTO left it) zeros the turret where it sits in INIT, shows a high-priority warning with the checklist line, and blocks auto-fire until a stall re-home or a Limelight fix confirms the zero. TeleOp INIT keeps the lift zero only if the encoder still reads the deck within 6 mm of its lower stop; otherwise PLAY re-homes the lift.

## Pre-match checklist

The Driver Station shows these in INIT. Do them before INIT:

1. **Turret turned fully clockwise (seen from above) onto its marked ZERO stop?** Turn the turret by hand until its shoe sits on the -200 deg end stop (called the left stop in the code). Label that stop shoe ZERO on the robot [the direction is VERIFY with `Turret.ENCODER_SIGN` on the robot]. There is no potentiometer and no homing move (decision 16): AUTO INIT zeros the encoder there with no motion and re-takes that zero every INIT loop. The INIT screen also shows a Limelight zero check ("tags say X deg": ok, check, or SUSPECT, which blocks auto-fire) and, if an earlier OpMode in this app left a zero, warns when that zero says the turret is not on its stop. TeleOp INIT asks again only if no zero came from AUTO. If the zero was wrong in play, the Limelight bearing error (over 5 deg) or the stall watch catches it: fire is blocked, a stall also cuts turret power, and the Driver Station says so; in MANUAL, hold D-pad left 1 s to re-home it by a stall.
2. Lift deck on its lower stop (AUTO PLAY confirms it with a short stall).
3. Pre-loads in the robot, alliance and route picked on the Driver Station.

## Safe choices made where the docs were unclear

| Topic | Choice |
|---|---|
| Webcam guard against RB | When the webcam sees an opponent NECTAR near the mouth, the visor closes even while RB is held (`IntakeLogic.WEBCAM_GUARD_OVERRIDES_DRIVER`). |
| Unclear S1 hue | Rejected, unless the webcam confirmed it was an own ball (`Count.REJECT_UNCLEAR`). |
| S3 short reading | A reading under 152 mm at CHECK aborts as possible NECTAR. The docs' POLLEN band of 151 to 170 mm overlaps this; the abort side was chosen. |
| S3 from 170 to 190 mm | Treated as a ball present. At worst, this wastes one pull. |
| No S3 follow on a pull | Retry once, then stow. |
| FLOWER token expiry | If S1 counts nothing within 1.0 s, the tool stows, the count stays high, and the suspect flag is set. |
| Boom and visor | The boom moves only after the Axon confirms the visor is closed. A visor that does not close while stowing is a FAULT. |
| FLOWER fault | The tool freezes and alerts. A new press of the control retries the stow. |
| Manual FLOWER | No seat check, no S3 checks, and no 1:00 lock. A webcam NECTAR sighting still aborts. |
| Lift raising and lowering | In the game modes the lift rises while RT is held and the robot is still, but only while the webcam is healthy (it cannot check the sheds otherwise). It lowers on a hard stick push, a hard brake (sticks under 0.15 above 0.5 m/s), D-pad down (park), and at the start of an AUTO PARK step. A lower waits for clear sheds when the webcam is healthy; while it is not (always, for now), the lower goes ahead and the Driver Station shows "lowered without a shed check". So the robot never stays raised in normal play. MANUAL (D-pad right) still raises and lowers it by hand. While raised, the drive sticks are scaled down. |
| S1 entry with the indexer stopped | If the intake roller runs forward at `Count.FEED_MIN_ROLLER_POWER` or more, the entry counts (intaking while firing, or during a jam alert). Only an intake or indexer reverse makes a return token. With nothing feeding, an S1 edge changes nothing. A count that is too high is the safe side. |
| FLOWER tool at 4 | The tool stows only after S1 has counted the 4th pulled ball. Until then, the visor stays at FLOWER height and the roller runs. An abort with a pulled ball still in the mouth waits the same way. A token that expires (1.0 s) stows it. |
| Second misfeed | The jam alert stays open while P1 stays full, so the gate does not keep cycling on a stuck ball. It ends when P1 empties (the driver clears it with Y) or a purge check runs. The misfeed check also runs after the gate closes (the gate is open 0.12 s; the check is at 0.2 s). |
| Purge check | Visor closed, roller and indexer forward, gate open, 1.0 s. It passes only with S1 off, no S2 edge, no flywheel dip, and both motor currents under their no-load baselines plus a margin (start-up current in the first 0.25 s is skipped). A missing current reading fails it. |
| Limelight aim | The Limelight rides the turret (option B, decision 12), portrait, 36 deg up. Each new frame is matched to the pose, turret angle, and lift height at its capture time (staleness plus capture and targeting latency). Only own-alliance tags are used, each checked against the HIVE-state tag map by its pitch-corrected elevation. Each own tag votes for the HIVE state (its CELL up or down) whose predicted elevation is nearer, by 2 deg; a tag 8 deg from both is dropped. That relative test survives a few inches of odometry range error and a degree of pitch error. Three frames in a row for the other state report a tip, and the robot swaps its up CELL. On the own UP CELL's tags, the measured minus predicted bearing is low-pass filtered (time constant 0.3 s) into an aim trim (clamped to 5 deg) that is added to the pose aim while the robot stays within 12 in of where the fix was taken; it corrects heading error and turret zero error together, and is dropped after any pose correction over 1 in. A mean error over 5 deg gives NO fix and latches "turret zero suspect" (fire blocked). Two or more tags give a pose fix where their bearing lines cross (range from their angular spacing, not from elevation and pitch); it is recorded as drift, and corrects the position only if `USE_TAG_POSE` is turned on (off until the bench calibrates the mount), at 25 percent per fix, while the chassis turns under 90 deg/s and accelerates under 1.5 m/s^2. Heading is never taken from the tags. |
| Fire permit and the Limelight | The fire permit needs a Limelight fix (an accepted frame with own UP CELL tags) captured within `Vision.FIX_WINDOW_SEC` (3 s, tunable; `REQUIRE_FIX_TO_FIRE` turns the rule off). MANUAL and hand shots skip it. Proposal P8 (both parts off by default) would exempt AUTO's first volley from the start pose and add a TeleOp driver override. |
| Wall distance sensors | Four, one per side (decision 14). Pose corrections from them are OFF (`Wall.ENABLED` false) until eval bench test 2 passes and the sensor positions are measured; until then every gated reading is recorded as `Drift/Wall`. A reading fixes one axis (x on the red or blue wall, y on the audience or rear wall) only when its face is within 8 deg of square, the robot is under 0.1 m/s, the median of 3 is 50 to 900 mm and agrees with the previous median within 5 mm, the beam does not land on a FLOWER or a listed clear-panel stretch, and the reading is within 50 mm of what the pose predicts. Each fix moves the axis by half the error but at most 10 mm, and one face moves the pose at most 30 mm in total until the robot moves again, so a ball or robot sitting in the beam cannot walk a still robot's pose onto it. The front REV 2m is read over I2C only when it could fix, at most every 50 ms. |
| Contact re-anchors | A stall pushing into the walls at the GARDEN corner sets x and y, and sets heading only if the odometry heading is already within 2 deg of 180 and the chassis did not turn during the stall. At the LOADING ZONE (one wall) it sets x only, never heading. The center's distance from a contacted wall uses the actual heading (a robot 10 deg off square touches with a corner, about 36 mm farther out). At the FLOWER seat there is no stall evidence, so only the along-heading axis is corrected from S3. Each fires once per contact. The AUTO GARDEN step drives 3 in past the corner so the drive pushes into both walls. |
| Re-anchor rule 1 (upward only) | Wired in `QueenBee`: S2 full and steady for 0.6 s, gate closed, not firing or purging, no indexer over-current, and held 0: held becomes 1 (type unknown, suspect). The doc's "the indexer has run 0.6 s" is read as "P1 steady for 0.6 s", because the indexer stops once P1 is full. |
| S3 pocket early count | In AUTO GARDEN intake steps only, an S3 reading under 90 mm counts a left-pocket entry early. It adds to `predictedCount`, which the stop at 4 and the GARDEN start check use, until S1 counts a ball or 3 s pass. |
| Double pass and resting ball | A pass longer than 1.5 single-ball lengths of L1 travel adds one ball. The resting rule (S1 on 0.3 s with the indexer forward) wins over it: a pass that rested never adds a count, as sensors.md rule 5 says. |
| "NECTAR first" | The physical FIFO cannot be reordered. The code keeps the longer NECTAR recovery wait, and the AUTO intake order puts NECTAR at the head. |
| FULL at NNN | For NNNN and NNNP, there is no reverse pulse. Leaving the FLOWER tool at 4 held also skips the pulse. |
| TELEOP INIT (R103) | No servo or motor is commanded until PLAY. AUTO INIT holds the hood at 80 deg and the FLOWER tool on its stow stop, and zeros the lift and turret on their stops without moving them (the lift deck rests on its lower stop; the team sets the turret on its left stop by hand). |
| Hard-stop homing (rule 20) | No limit or zero switches. The turret's zero is the hand zero on its left stop (decision 16). Its stall homing is only the driver's fallback (MANUAL, hold D-pad left 1 s): it first probes a few degrees to prove its Through Bore moves (so "already on the stop" and "encoder unplugged" can be told apart), then drives slowly into its negative stop ring. A stall on the Through Bore after the spin-up grace sets the zero to `Turret.HOME_STOP_DEG` (-200 deg), and the turret backs off to -185 deg. No stall within `HOME_TIMEOUT_SEC`, no encoder motion either way, or probe motion against the drive (a wrong `Turret.ENCODER_SIGN`, which would otherwise zero on the positive stop) is a FAULT: status error, turret power 0, fire blocked, LED amber. The lift stalls on its lower stop the same way. |
| Turret zero (decision 16, replaces proposal P1) | No potentiometer and no homing move in AUTO: the team turns the turret by hand against ONE hard stop, the ZERO (left) stop (-200 deg), and INIT zeros the encoder there. Soft limits stay at +/-190, with a speed taper within 30 deg of them (a command toward the limit is capped at `TAPER_MAX_POWER` and cut while the turret turns toward it faster than 90 deg/s). A stall during play (`TurretStallWatch`: power 0.3 or more with under 1 deg of travel in 0.4 s, anywhere, including on the starting stop) cuts turret power to 0 and blocks auto-fire until a re-home; a Limelight bearing error over 5 deg blocks auto-fire too; a driver re-home that finds the stop more than 2 deg from the old zero shows a warning. PLAY still confirms the lift zero with a short stall (0.5 s). |
| Pose corrections (decisions 14 and 15) | The Pinpoint is written only at rest (the AUTO start pose, the TeleOp INIT carried pose). In play every correction (tags, walls, contacts) changes a software field-from-odometry transform (`OdometryCorrection`), so no motion the Pinpoint integrates between its read and a write is lost, and its heading changes only when a correction actually sets heading. |
| HIVE state in AUTO | The shot-count model: a volley built with `Step.shootTip` swaps the up CELL on its tipping shot (ball 3 of the pre-load volley, autos-draft R1; ball 4 of volley 3 [VERIFY]) and holds fire 2.1 s while the CELL swings and settles. The Limelight's tip report corrects the model if it was wrong (ignored during that settle window). |
| Soft limits (rule 20) | Turret: `min(SOFT_LIMIT_DEG, 190)`, idle no more than that, and outward power is cut at the limit. Lift: targets clamped to 0 to 146 mm, no upward power at 146 mm or above. Hood shots 45.5 to 79.5 deg (stow seats on the 80 deg stop). Visor, FLOWER bolt, and gate positions clamped inside their stops. FLOWER swing clamped to -0.5 to 35.14 deg (the far-stop preload is the one seating exception). The limits are final constants, so a Kinetic tune cannot move them. |
| End of period (G403, G404) | All outputs stop when the period ends. |
| Unjam power | Capped at `Controls.UNJAM_MAX_POWER`. |

## Placeholders and [VERIFY] items

| Item | Where | State |
|---|---|---|
| Front webcam pipeline: G408 guard, FLOWER NECTAR check, and shed check | `subsystems/VisionSubsystem` | PLACEHOLDER. It always reports not healthy, so the guard never triggers, the lift lowers only by hand, and the FLOWER NECTAR check is off. |
| HIVE up-CELL choice and mid-tip tracking | `QueenBee` (`audienceSideUp`, `hiveMidTip`, `tipSeen`) | Partly done: the AUTO shot-count model and the Limelight tip report swap the up CELL; mid-tip is the model's 2.1 s settle window. The full HIVE tracker (tip in progress seen by the tags, TeleOp mid-tip) is not ported. The tipping shot numbers are [VERIFY]. |
| Limelight on the turret: mount offsets (lens 100 mm left of the shot line at turret 0, z 425 mm lowered), pitch 36 deg, portrait roll handling, tx sign, extra latency, pipeline index | `Vision` constants | [VERIFY] on the bench (eval bench tests 5, 8, and 9). The H generator still draws option A. |
| Tag geometry: UP row 49.791 in high and 13.104 in out, DOWN row 35.522 in and 11.611 in out, tag offsets -6.5, -2.75, 2.75, 6.5 in | `TagMap` | From the team FieldGeometry (field CAD). [VERIFY] the ID order along each sticker on the field. |
| Wall sensor positions and the analog scale; clear-panel reject zones (empty until bench test 2); the gate, step, and budget numbers | `Wall` constants | [VERIFY] in CAD and on a real perimeter; corrections are off (`Wall.ENABLED` false) until then |
| Limelight pose corrections | `Vision.USE_TAG_POSE` | Off until bench tests 5, 8, and 9 calibrate the mount; the Port Check Limelight page shows raw and upright tx/ty, the predicted vs. measured elevation per tag, the vote, and the reject reason for those tests |
| Hub IMU fusion and the wall-sensor alignment assists (GARDEN, LOADING ZONE, FLOWER) | none | Not written. Pinpoint's own IMU is the heading; the TeleOp LT and park assists are placeholders. |
| Contact re-anchor windows and the stall test | `Anchor` constants | [TUNE] |
| TeleOp acceleration cap and the full-power speed it uses (1.6 m/s) | `DriveAccel` | [VERIFY] full-power speed on the robot; [TUNE] the caps with the driver |
| AUTO routes: all five have placeholder poses and timings | `logic/auto/RouteCatalog` | PLACEHOLDER. Routes: `two_tips_garden_flower_park`, `garden_shoot_park`, `flower_shoot_park`, `shoot_leave_park`, and `leave_park`. AUTO pre-loads are seeded as 4 POLLEN [VERIFY]. |
| LT assist in POLLEN and NECTAR modes (corner routine and LOADING ZONE), and the D-pad down park assist | `QueenBeeTeleOp` | PLACEHOLDER. For now, LT runs the intake. |
| Hold the FLOWER seat on Pinpoint | `QueenBee` | Brake-only hold for now |
| Motor directions, Pinpoint pod offsets, and encoder directions | `DriveSubsystem`, `Drive` constants | [VERIFY] |
| Servo calibrations: visor, hood, swing, and bolt positions and feedback angles | `QueenBeeConstants` | [VERIFY] |
| Analog channels: all eight are used, through four Y leads (`s3Laser + visorFeedback`, `hoodFeedback + wallLeft`, `flowerSwingFeedback + wallRight`, `flowerBoltFeedback + wallRear`) | `HardwareNames.PORTS` | Wire each signal to its channel's pin [VERIFY on the hub] |
| Soft-limit servo positions (`VISOR_MIN_POS`, `VISOR_MAX_POS`, `BOLT_MIN_POS`, `BOLT_MAX_POS`, `GATE_MIN_POS`, `GATE_MAX_POS`) and the turret stop angle (`HOME_STOP_OFFSET_DEG`) | `QueenBeeConstants` | [VERIFY] on the linkages and the stop ring. They are final: change them in the code, not in Kinetic. |
| Turret re-home speed and timeout (the driver's fallback) and the in-play stall watch | `Turret.HOME_POWER`, `HOME_TIMEOUT_SEC`, `STALL_WATCH_*` | [TUNE]: time a full 400 deg home and keep the timeout above it |
| LED colors and positions | `Led` constants | [VERIFY] |
| Shot tables | `Shooter.SHOT_TABLE*` | From proposal/h. Tune on the field. |
| Flywheel, turret, and lift gains | `QueenBeeConstants` | [TUNE] |
| S1 read time (over 15 ms marks S1 dead) | `IntakeSubsystem` | [TUNE] |
| Count-safety bench values: single-ball pass lengths in L1 ticks, the S3 pocket threshold, and the purge no-load currents and margin | `Count.PASS_LEN_*`, `Count.S3_POCKET_*`, `Indexer.PURGE_*` | [VERIFY] on the bench. Until then, the double-pass rule and the S3 pocket count use estimates, and the purge may fail on a healthy robot (safe: the count stays high). |
| Purge baselines from a calibration OpMode saved to a file (sensors.md) | none | Not written. The baselines are constants for now. |
| Double pass while L1 is stopped | `PassMeter` | Known gap. A pass pushed by the roller while the indexer is stopped shows little L1 travel, so two touching balls then count as one. The resting rule and the intake over-current rule are the backup. |
| First-2-sample S1 typing and the flywheel current spike as a second shot confirmation | `ColorClassifier`, `DipDetector` | Not written. S1 types from one sample; only the speed dip confirms a shot. |
| Robot configuration XML | `robot-config/QueenBee.xml` | Generated from `PORTS`. The device type tags are from the FTC SDK 12.0 classes; the IMU tag assumes a BHI260AP Control Hub (`LynxEmbeddedIMU` on a BNO055 hub) and the Expansion Hub address is 2 [VERIFY on the Driver Station]. |

## Standing rules compliance

The 23 standing design rules (user, 2026-12-09) are mostly mechanical. This table says how each one applies to the robot code. "Not applicable" means the rule is checked in CAD, the BOM, or the build, not here.

| Rule | Topic | Status in the code |
|---|---|---|
| 1 | M4 bolts and nuts | Not applicable (hardware) |
| 2 | Printed through holes with captive nut pockets | Not applicable (CAD) |
| 3 | Zip ties where a bolt is overkill | Not applicable (hardware) |
| 4 | Plug-and-play modules with wiring through a disconnect | Complies: every lead in `HardwareNames.PORTS` names its module, and `docs/ports.md` lists each module's leads and disconnects. The drive is two side modules (`DRIVE_LEFT`, `DRIVE_RIGHT`, the CAD's `drive_left` and `drive_right`), each motor through its own labeled disconnect. Only the chassis modules in `HardwareNames.CHASSIS_MODULES` (ELECTRONICS: Pinpoint, LED, IMU; SENSING: front webcam) plug straight into the hubs, because the hubs are on the chassis too. |
| 5 | Shield pods and electronics | Not applicable (CAD) |
| 6 | Printed M4 hole and nut-pocket sizes | Not applicable (CAD) |
| 7 | Nyloc nuts only | Not applicable (hardware) |
| 8 | Socket head cap screws | Not applicable (hardware) |
| 9 | At most four bolt lengths | Not applicable (hardware) |
| 10 | Heat-set inserts only where needed | Not applicable (hardware) |
| 11 | Print standard | Not applicable (printing) |
| 12 | 256 mm bed and embossed part numbers | Not applicable (CAD). The module names in `PORTS` (TURRET, SHOOTER, LIFT, INTAKE, INDEXER, FLOWER) match the `QB-<MECHANISM>` part numbers; DRIVE_LEFT and DRIVE_RIGHT add a side to QB-DRIVE. |
| 13 | Fillets | Not applicable (CAD) |
| 14 | At most 4 M4 bolts per module | Not applicable (CAD) |
| 15 | One labeled, locking disconnect per module | Complies: `PORTS` records a disconnect for every module lead, either the module's shared `QB-<MECHANISM>` disconnect or, for each drive motor, a latched JST VH labeled with the motor's configuration name (`frontLeft`, `backLeft`, `frontRight`, `backRight`, as on the CAD's `drive_left` module). `ModuleWiring` checks it and `PortDocsTest` fails if a non-chassis lead has no disconnect, if a disconnect is not named for its module or its lead, or if a module mixes the two layouts. Each drive side module therefore has two motor disconnects, not one (an open question for the user). The Limelight rides the turret, so its USB lead passes `QB-SHOOTER` as a tied USB coupler, not a latching connector (see proposal P6). The four wall distance sensors are chassis sensors (SENSING, no disconnect) [VERIFY in CAD: a sensor that mounts on a drive side module needs its own labeled disconnect]. |
| 16 | Any module swapped in 5 minutes | Supports it: no calibration file. After a turret swap, set it on its left stop by hand before INIT (or hold D-pad left 1 s in MANUAL to re-home by a stall); after a lift swap, hold D-pad right 1 s in MANUAL. |
| 17 | Service access to the battery, hub ports, and switch | Not applicable (CAD) |
| 18 | Strain relief and service loops | Not applicable (wiring) |
| 19 | Enclosed, spring-loaded odometry pods | Not applicable (CAD). Pod offsets are `[VERIFY]` constants. |
| 20 | Hard stops only for homing; soft limits enforced | Complies. S4 and every trace of it are gone (configuration name, port, hardware read, constants, edge logic, Kinetic topic, Port Check line, tests, and this README). The turret zeros by hand on its left stop (decision 16), with a stall re-home on its stop ring as the driver's fallback (`TurretHoming`, with a FAULT on a timeout or a dead encoder) and the lift by stall on its lower stop (`LiftLogic`, FAULT on a timeout or no encoder motion). Soft limits on the turret, lift, hood, visor, FLOWER swing, FLOWER bolt, and gate are final constants with unit tests. Exceptions (hard-stop seating by design): the hood's stow pose rests on its 80 deg stop (R103), and the FLOWER swing preloads up to 0.5 deg into its far stop and seats on its stow stop. The S2 break-beam is a ball sensor, not a mechanism switch. |
| 21 | Connector labels equal the code's port names | Complies: `HardwareNames.PORTS` is the single source; `docs/ports.md` (with a printable label list) and `robot-config/QueenBee.xml` are generated from it and checked by `PortDocsTest`. The label convention for second leads is proposal P2. |
| 22 | Interference and ball-sweep check after each change | Not applicable (CAD) |
| 23 | Mass per module with a 10 percent reserve under 17.1 kg | Complies in the code: `Robot.MASS_LIMIT_KG` = 17.1 is the ceiling and `Robot.MASS_BUDGET_KG` = 15.39 is the build target. The per-module mass table is in `bom/BOM.md` (its roll-up is over budget, which is a BOM item). |

### Proposals that need your OK

These are the defaults the code uses now. Each is easy to change.

| # | Proposal | Default applied | Alternatives |
|---|---|---|---|
| P1 | How AUTO zeros the turret (R103 forbids motion in INIT) | DECIDED (decision 16, 2026-12-09): the team sets the turret by hand against its left stop; INIT zeros it there with no motion and no PLAY stall. The driver's stall re-home is the fallback. The lift still confirms its zero with a short stall at PLAY. | (none open) |
| P2 | Labels for leads that are not a configuration entry of their own | The configuration name plus the lead's role: `frontLeft (enc: turret)` for the turret Through Bore on the front-left motor's encoder port, `<motor> (enc)` for every motor encoder cable, `s2Beam (emitter power)`, and `s3Laser + visorFeedback` on the hub end of the shared analog Y lead. | Label by hub port (`CH enc 0 / frontLeft`); moving the Through Bore does not help: every EH encoder is in use, and a free CH encoder port (1 to 3) is also read through a drive motor |
| P3 | Turret homing probe | Before seeking the stop, the turret drives a few degrees away from it (then the other way if blocked) to prove the Through Bore moves. Without it, a turret already resting on its stop (the P1 start) cannot be told from an unplugged encoder. | Seek only, and accept that an unplugged encoder looks like a stall at the stop |
| P4 | Lift "no encoder motion" fault | Detected while the lift runs (0.3 power or more for 0.6 s with under 3 ticks of travel), not during homing, where a lift already on its stop is the stall. | A short upward probe before each lift home (like the turret), at the cost of about 0.5 s |
| P5 | Soft-limit numbers | Turret 190 deg (10 deg inside the stop, idle 185), lift 0 to 146 mm (4 mm under the top stop, so `UP_MM` drops from 150 to 146: the raised shot tables assume 150, about 4 mm higher), hood 45.5 to 79.5 deg, visor 0.12 to 0.88, FLOWER bolt 0.18 to 0.97, gate 0.08 to 0.64, swing preload 0.5 deg. All `[VERIFY]` on the built linkages. | Wider or narrower margins once the stops are measured |
| P6 | Analog channels, the wall sensors, and the Limelight lead | Eight analog channels, all used: CH 0 `s3Laser`, CH 1 `visorFeedback`, CH 2 `hoodFeedback`, CH 3 `wallLeft`, EH 0 `flowerSwingFeedback`, EH 1 `wallRight`, EH 2 `flowerBoltFeedback`, EH 3 `wallRear`, through four labeled Y leads. Only three analog channels were free for four wall sensors, so the front one (`wallFront`) is a REV 2m Distance Sensor on CH I2C 2, read only when it could fix. The Limelight now rides the turret: it is a SHOOTER lead through `QB-SHOOTER`, high-flex USB through the lift cable chain and the turret U-loop. | Four goBILDA analog wall sensors by dropping the hood Axon feedback (the hood then runs open loop); or an I2C analog expander |
| P7 | Re-home controls | MANUAL: hold D-pad left 1 s to re-home the turret (D-pad right already re-homes the lift). A homing FAULT shows as a status error on the Driver Station and in Kinetic, plus `Turret/HomeState` and `Lift/HomeState`. | Another button, or an automatic retry |
| P8 | Fire permit exceptions (decision 13 kept as written) | Both off: (a) `Vision.AUTO_PRELOAD_EXEMPT` would let AUTO's first volley fire without a fix while the robot is within 2 in of its start pose (a known pose and a hand zero); (b) `Vision.TELEOP_OVERRIDE_ALLOWED` would let gamepad 2 View toggle a TeleOp override that fires aimed shots without a fix. Without them, every aimed shot needs the portrait roll, the tag ID order, the HIVE state, and the USB link through two moving cable paths to all be right. | Turn either on |
| P9 | More analog channels | All eight analog channels are used. The planned way to add more is an I2C analog expander on a spare EH I2C bus (EH I2C 0 to 3 are free). `wallFront` stays on CH I2C 2: moving it to an EH bus frees no extra bus overall and adds the Control Hub to Expansion Hub hop to every read. | Move `wallFront` to EH I2C 0 |
