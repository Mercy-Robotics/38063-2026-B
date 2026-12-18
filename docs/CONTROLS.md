# Queen Bee controls

Generated from `QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/Bindings.java` by `ControlsDocsTest`; do not edit by hand. Rewrite it with
`.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "*ControlsDocsTest" -Pqb.writeControls=true`.

Xbox names: Menu = START, View = BACK. Pad "either" = gamepad 1 or 2. Every action after PLAY is a hold, except Menu,
the gamepad 2 target picker presses, and the MANUAL preset steps. Mode changes are 1 s holds. A, B, and Menu are never
used in INIT. QB Auto is Queen Bee's own OpMode, not a Kinetic auto OpMode, so Kinetic's competition-mode
INIT picker (gamepad 1 D-pad up and down for the auto, X for blue, B for red) never runs in it; its INIT rows below are
the only INIT controls (KINETIC-PLAN.md 0.6).

## QB TeleOp

### INIT

| Control | Pad | Kind | Modes | Label | What it does | StarterBot job |
|---|---|---|---|---|---|---|
| D-pad left | 1 | press |  | RED | Alliance RED (the gamepad light shows it). | Alliance RED |
| D-pad right | 1 | press |  | BLUE | Alliance BLUE (the gamepad light shows it). | Alliance BLUE |
| RT | 1 | press |  | Start pose | Next start pose: NONE, START PLACE (AUTO comes with the M6 hand-off). | Next START POSE choice |
| Y | 1 | hold 1 s |  | AUTO_SCORE | Hold 1 s: mode AUTO_SCORE (default; 1 blip). | (free); changed: mode changes are 1 s holds (PORT-MAP.md 6.1, decision 3) |
| X | 1 | hold 1 s |  | AIM_ASSIST | Hold 1 s: mode AIM_ASSIST (2 blips). | (free); changed: mode changes are 1 s holds (PORT-MAP.md 6.1, decision 3) |
| LB | 1 | hold 1 s |  | MANUAL | Hold 1 s: mode MANUAL (1 long rumble). | (free); changed: mode changes are 1 s holds (PORT-MAP.md 6.1, decision 3) |
| RB | 1 | hold 1 s |  | AUTONOMOUS | Hold 1 s: mode AUTONOMOUS (only when Autonomy.ENABLED): the robot drives, collects, scores, and parks; a hard stick push takes over, sticks idle hands it back. | (free); changed: mode changes are 1 s holds (PORT-MAP.md 6.1, decision 3) |
| D-pad up | 1 | press |  | Balls +1 | Ball count +1 (only when no fresh AUTO hand-off). | (free); changed: skeleton INIT count entry (PORT-MAP.md 6.3) |
| D-pad down | 1 | press |  | Balls -1 | Ball count -1 (only when no fresh AUTO hand-off). | (free); changed: skeleton INIT count entry (PORT-MAP.md 6.3) |
| RS press | 1 | hold 1 s |  | Zero confirm | Hold 1 s, hands off, turret on its ZERO stop: store the turret zero and arm the gyro zero (taken on the first still second). | (free); changed: the INIT confirm (TurretZero, GyroGuard; AUTO-SPIN) |

### After PLAY

| Control | Pad | Kind | Modes | Label | What it does | StarterBot job |
|---|---|---|---|---|---|---|
| Left stick | 1 | axis | all modes | Drive | Drive, field-centric by default. A hard push (over 0.6 for 0.15 s) takes over from any assist except the forced park; you then drive robot-centric until you let go of the assist button. | Drive (field-centric by default) |
| Right stick X | 1 | axis | all modes | Turn | Turn (right = clockwise). The turret keeps aiming while the robot turns. | Turn (right = clockwise) |
| RT | 1 | hold | AUTO_SCORE, AUTONOMOUS | Score spot | Score assist: drive to the best score spot; the robot keeps firing on its own. Let go: you drive. | Auto-score: drive, aim, shoot until you let go |
| RT | 1 | hold | AIM_ASSIST | Fire | Fire one ball per passing gate check while held. | Auto-score: drive, aim, shoot until you let go; changed: AIM_ASSIST: the driver fires (ARCHITECTURE.md 12) |
| RT | 1 | hold | MANUAL | Fire preset | Fire the preset: wheel and hood from the preset, turret at 0 deg (out the back); feeds when at speed and the robot is still. | SHOOT: flywheel spins up, feeds when fast enough; changed: RT on gamepad 1 only (PORT-MAP.md 6.2) |
| LT | 1 | hold | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | FLOWER pull | Element assist at the nearest element: the FLOWER pull (M5; GARDEN corner and LOADING ZONE catch come with M7). Empty robot, lift down. Let go: the shovel holds, then backs off. | FLOWER assist: line up, wiggle the POLLEN out |
| LT | 1 | hold | MANUAL | Shovel | Shovel by hand at a FLOWER only (never a floor scoop): hold = deploy and insert; still 0.3 s = drain; let go = retract and stow. Empty robot only. | (free); changed: new job on the StarterBot Manual TeleOp's free LT (PORT-MAP.md 6.2, shovel v2) |
| LB | 1 | hold | all modes | Slow drive | Slow drive (40%). | Slow drive (40% speed); changed: gamepad 1 only in every mode (PORT-MAP.md 6.2; the Manual TeleOp had either pad) |
| RB | 1 | hold | all modes | Collect | COLLECT: intake and index; stops at 4 held (G407); opponent NECTAR is rejected at the mouth (G408). | INTAKE: roller and corner servos pull POLLEN in; changed: intake and indexer jobs on gamepad 1 only (user decision 2026-12-12) |
| D-pad up | either | hold | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | Hand shot | Hand shot: turret to 0 deg, preset wheel and hood; feeds while held when at speed and still. Still needs a recent fix. | SHOOT by hand at 1125 ticks/s |
| D-pad down | 1 | hold | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | Park | Park assist: lift down and shovel stowed first, then drive into the own LOADING ZONE. Needs Position: KNOWN. | Park assist: drive into own LOADING ZONE |
| D-pad left | 1 | hold | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | Hold fire | HOLD FIRE: no shot while held (vetoes auto-fire and RT). | (free) |
| D-pad up | either | press | MANUAL | Preset far | Preset one step farther. | Shoot speed +25 ticks/s |
| D-pad down | either | press | MANUAL | Preset near | Preset one step nearer. | Shoot speed -25 ticks/s |
| D-pad left | either | press | MANUAL | Preset 39in | Preset back to 39 in. | Shoot speed back to 1125 ticks/s |
| D-pad right | 1 | hold | MANUAL | Lift up | Lift up while held (only under 0.3 m/s); let go = down. | (free) |
| RS press | 1 | hold 1 s | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | To MANUAL | Hold 1 s: switch to MANUAL (one long rumble). | (free) |
| RS press | 1 | hold 1 s | MANUAL | Back to mode | Hold 1 s: back to the mode picked in INIT. | (free) |
| Y | 1 | hold | all modes | Indexer back | Indexer backward (jam); beats shooting and holds fire. | Feeder backward slowly (clear a jam); changed: intake and indexer jobs on gamepad 1 only (user decision 2026-12-12) |
| B | either | hold | all modes | Wheel back | Flywheel backward (jam, both rollers through the belt); brakes on release; holds fire. | Flywheel backward slowly (clear a jam) |
| A | 1 | hold | all modes | Roller back | Intake roller backward (a ball out of the mouth); a GATE shovel goes to STOW first. | Intake roller backward (push POLLEN out); changed: intake and indexer jobs on gamepad 1 only (user decision 2026-12-12) |
| X | 1 | hold | all modes | Gentle rev | Gentle reverse: roller and vectoring wheels backward at 0.3 (pushes a pocket ball out). | Corner servos backward (push POLLEN out); changed: intake and indexer jobs on gamepad 1 only (user decision 2026-12-12) |
| Menu | 1 | press | all modes | Field/robot | Press: field-centric or robot-centric (1 buzz = field, 2 blips = robot). | Switch field-centric / robot-centric |
| View | 1 | hold 0.5 s | all modes | Set heading | Hold 0.5 s with the front away from you: set the field heading. Only when no assist runs. | Set heading: robot faces away from you (hold 0.5 s) |
| View | 2 | hold 1 s | all modes | Cancel park | Hold 1 s after 1:00: cancel the forced park for this match (U2a); the PARK NOW cue still fires. | (free) |
| LB | 2 | press | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | Pick prev | Target picker: previous target (shown on line 5); RT, LT, or D-pad down runs it. | (free) |
| RB | 2 | press | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | Pick next | Target picker: next target; clears after 10 s unused or when its action ends. | (free); changed: gamepad 2 RB is free once intake is gamepad 1 only (user decision 2026-12-12) |
| D-pad left | 2 | press | AUTONOMOUS | Partner FLWR | AUTONOMOUS hint: the partner is going to the FLOWER nearest it; the robot leaves that FLOWER and its lane alone for a while. | (free); changed: new (AUTONOMY.md 9, decision AU-2) |
| D-pad right | 2 | press | AUTONOMOUS | Partner face | AUTONOMOUS hint: the partner is shooting at our up CELL's face; the robot scores from the other spots for a while. | (free); changed: new (AUTONOMY.md 9, decision AU-2) |
| D-pad down | 2 | press | AUTONOMOUS | Defender | AUTONOMOUS hint: a defender is on us; the robot treats the nearest opponent as a hard keep-out for a while. | (free); changed: new (AUTONOMY.md 9, decision AU-2) |
| Y | 2 | press | AUTONOMOUS | FLOWER taken | AUTONOMOUS hint: the FLOWER nearest the robot has been pulled; it is skipped for a while. | (free); changed: new (AUTONOMY.md 9, decision AU-2) |

## QB Manual TeleOp

### INIT

| Control | Pad | Kind | Modes | Label | What it does | StarterBot job |
|---|---|---|---|---|---|---|
| D-pad left | 1 | press |  | RED | Alliance RED (the gamepad light shows it). | (free); changed: new in the MANUAL TeleOp |
| D-pad right | 1 | press |  | BLUE | Alliance BLUE (the gamepad light shows it). | (free); changed: new in the MANUAL TeleOp |
| RT | 1 | press |  | Start pose | Next start pose: NONE, START PLACE (AUTO comes with the M6 hand-off). | (free); changed: new in the MANUAL TeleOp |
| D-pad up | 1 | press |  | Balls +1 | Ball count +1 (only when no fresh AUTO hand-off). | (free); changed: skeleton INIT count entry (PORT-MAP.md 6.3) |
| D-pad down | 1 | press |  | Balls -1 | Ball count -1 (only when no fresh AUTO hand-off). | (free); changed: skeleton INIT count entry (PORT-MAP.md 6.3) |
| RS press | 1 | hold 1 s |  | Zero confirm | Hold 1 s, hands off, turret on its ZERO stop: store the turret zero and arm the gyro zero (taken on the first still second). | (free); changed: the INIT confirm (TurretZero, GyroGuard; AUTO-SPIN) |

### After PLAY

| Control | Pad | Kind | Modes | Label | What it does | StarterBot job |
|---|---|---|---|---|---|---|
| Left stick | 1 | axis | MANUAL | Drive | Drive, field-centric by default. A hard push (over 0.6 for 0.15 s) takes over from any assist except the forced park; you then drive robot-centric until you let go of the assist button. | Drive (field-centric by default) |
| Right stick X | 1 | axis | MANUAL | Turn | Turn (right = clockwise). The turret keeps aiming while the robot turns. | Turn (right = clockwise) |
| RT | 1 | hold | MANUAL | Fire preset | Fire the preset: wheel and hood from the preset, turret at 0 deg (out the back); feeds when at speed and the robot is still. | SHOOT: flywheel spins up, feeds when fast enough; changed: RT on gamepad 1 only (PORT-MAP.md 6.2) |
| LT | 1 | hold | MANUAL | Shovel | Shovel by hand at a FLOWER only (never a floor scoop): hold = deploy and insert; still 0.3 s = drain; let go = retract and stow. Empty robot only. | (free); changed: new job on the StarterBot Manual TeleOp's free LT (PORT-MAP.md 6.2, shovel v2) |
| LB | 1 | hold | MANUAL | Slow drive | Slow drive (40%). | Slow drive (40% speed); changed: gamepad 1 only in every mode (PORT-MAP.md 6.2; the Manual TeleOp had either pad) |
| RB | 1 | hold | MANUAL | Collect | COLLECT: intake and index; stops at 4 held (G407); opponent NECTAR is rejected at the mouth (G408). | INTAKE: roller and corner servos pull POLLEN in; changed: intake and indexer jobs on gamepad 1 only (user decision 2026-12-12) |
| D-pad up | either | press | MANUAL | Preset far | Preset one step farther. | Shoot speed +25 ticks/s |
| D-pad down | either | press | MANUAL | Preset near | Preset one step nearer. | Shoot speed -25 ticks/s |
| D-pad left | either | press | MANUAL | Preset 39in | Preset back to 39 in. | Shoot speed back to 1125 ticks/s |
| D-pad right | 1 | hold | MANUAL | Lift up | Lift up while held (only under 0.3 m/s); let go = down. | (free) |
| Y | 1 | hold | MANUAL | Indexer back | Indexer backward (jam); beats shooting and holds fire. | Feeder backward slowly (clear a jam); changed: intake and indexer jobs on gamepad 1 only (user decision 2026-12-12) |
| B | either | hold | MANUAL | Wheel back | Flywheel backward (jam, both rollers through the belt); brakes on release; holds fire. | Flywheel backward slowly (clear a jam) |
| A | 1 | hold | MANUAL | Roller back | Intake roller backward (a ball out of the mouth); a GATE shovel goes to STOW first. | Intake roller backward (push POLLEN out); changed: intake and indexer jobs on gamepad 1 only (user decision 2026-12-12) |
| X | 1 | hold | MANUAL | Gentle rev | Gentle reverse: roller and vectoring wheels backward at 0.3 (pushes a pocket ball out). | Corner servos backward (push POLLEN out); changed: intake and indexer jobs on gamepad 1 only (user decision 2026-12-12) |
| Menu | 1 | press | MANUAL | Field/robot | Press: field-centric or robot-centric (1 buzz = field, 2 blips = robot). | Switch field-centric / robot-centric |
| View | 1 | hold 0.5 s | MANUAL | Set heading | Hold 0.5 s with the front away from you: set the field heading. Only when no assist runs. | Set heading: robot faces away from you (hold 0.5 s) |
| View | 2 | hold 1 s | MANUAL | Cancel park | Hold 1 s after 1:00: cancel the forced park for this match (U2a); the PARK NOW cue still fires. | (free) |

## QB Auto

### INIT

| Control | Pad | Kind | Modes | Label | What it does | StarterBot job |
|---|---|---|---|---|---|---|
| LB | 1 | press |  | Set prev | Previous set: ADAPTIVE (Mode 1), SELF TIP, PARTNER TIP, NO TIP. | Previous set |
| RB | 1 | press |  | Set next | Next set. | Next set |
| D-pad up | 1 | press |  | Route prev | Previous route in the set (ADAPTIVE: previous start spot). | Previous route |
| D-pad down | 1 | press |  | Route next | Next route in the set (ADAPTIVE: next start spot). | Next route |
| D-pad left | 1 | press |  | RED | Alliance RED. | Alliance RED |
| D-pad right | 1 | press |  | BLUE | Alliance BLUE. | Alliance BLUE |
| Y | 1 | press |  | Options | Options page on or off (partner preset, task switches, PARK or HIDE end). | (free); changed: new AUTO options page (PORT-MAP.md 6.4) |
| RS press | 1 | hold 1 s |  | Zero confirm | Hold 1 s on the ZERO stop: store the turret zero; arms the gyro zero on the first still second. | (free); changed: the INIT confirm (TurretZero, GyroGuard; AUTO-SPIN) |
| X | 1 | hold 1 s |  | Route check | Hold 1 s: show the route's checker lines (WARN and ERROR). | (free); changed: new (PORT-MAP.md 6.4) |
| LS press | 1 | hold 1 s |  | Override | Hold 1 s: arm despite a failed PLACED check (logged with the offset). | (free); changed: new (PORT-MAP.md 6.4) |
