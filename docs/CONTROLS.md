# Queen Bee controls

Generated from `config/Bindings.java` by `ControlsDocsTest`; do not edit by hand. Rewrite it with
`.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "*ControlsDocsTest" -Pqb.writeControls=true`.

Xbox names: Menu = START, View = BACK. Pad "either" = gamepad 1 or 2. Every action after PLAY is a hold, except Menu,
the gamepad 2 target picker and hint presses, and the MANUAL preset steps. Mode changes are 1 s holds. A, B, and
Menu are never used in INIT. Kinetic's competition-mode auto picker does not run in QB Auto; the INIT rows below are its
only INIT controls.

## QB TeleOp

### INIT

| Control | Pad | Kind | Modes | Label | What it does |
|---|---|---|---|---|---|
| D-pad left | 1 | press |  | RED | Alliance RED (the gamepad light shows it). |
| D-pad right | 1 | press |  | BLUE | Alliance BLUE (the gamepad light shows it). |
| RT | 1 | press |  | Start pose | Next start pose: NONE, START PLACE. |
| Y | 1 | hold 1 s |  | AUTO_SCORE | Hold 1 s: mode AUTO_SCORE (default; 1 blip). |
| X | 1 | hold 1 s |  | AIM_ASSIST | Hold 1 s: mode AIM_ASSIST (2 blips). |
| LB | 1 | hold 1 s |  | MANUAL | Hold 1 s: mode MANUAL (1 long rumble). |
| RB | 1 | hold 1 s |  | AUTONOMOUS | Hold 1 s: mode AUTONOMOUS (only when Autonomy.ENABLED): the robot drives, collects, scores, and parks; a hard stick push takes over, sticks idle hands it back. |
| D-pad up | 1 | press |  | Balls +1 | Ball count +1 (only when no fresh AUTO hand-off). |
| D-pad down | 1 | press |  | Balls -1 | Ball count -1 (only when no fresh AUTO hand-off). |
| RS press | 1 | hold 1 s |  | Zero confirm | Hold 1 s, hands off, turret on its ZERO stop: store the turret zero and arm the gyro zero (taken on the first still second). |
| LT | 1 | hold 1 s |  | FLOWER check | Hold 1 s: camera FLOWER check on or off (shown in INIT): off if any FLOWER pipe is yellow. Kept until the app restarts. |

### After PLAY

| Control | Pad | Kind | Modes | Label | What it does |
|---|---|---|---|---|---|
| Left stick | 1 | axis | all modes | Drive | Drive, field-centric by default. A hard push (over 0.6 for 0.15 s) takes over from any assist except the forced park; you then drive robot-centric until you let go of the assist button. |
| Right stick X | 1 | axis | all modes | Turn | Turn (right = clockwise). The turret keeps aiming while the robot turns. |
| RT | 1 | hold | AUTO_SCORE, AUTONOMOUS | Score spot | Score assist: drive to the best score spot; the robot keeps firing on its own. Let go: you drive. |
| RT | 1 | hold | AIM_ASSIST | Fire | Fire one ball per passing gate check while held. |
| RT | 1 | hold | MANUAL | Fire preset | Fire the preset: wheel and hood from the preset, turret at 0 deg (out the back); feeds when at speed and the robot is still. |
| LT | 1 | hold | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | FLOWER pull | Element assist: the FLOWER pull at the nearest FLOWER. Empty robot, lift down. Let go: the shovel holds, then backs off. |
| LT | 1 | hold | MANUAL | Shovel | Shovel by hand at a FLOWER only (never a floor scoop): hold = deploy and insert; still 0.3 s = drain; let go = retract and stow. Empty robot only. |
| LB | 1 | hold | all modes | Slow drive | Slow drive (40%). |
| RB | 1 | hold | all modes | Collect | COLLECT: intake and index; stops at 4 held (G407); opponent NECTAR is rejected at the mouth (G408). |
| D-pad up | either | hold | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | Hand shot | Hand shot: turret to 0 deg, preset wheel and hood; feeds while held when at speed and still. Still needs a recent fix. |
| D-pad down | 1 | hold | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | Park | Park assist: lift down and shovel stowed first, then drive into the own LOADING ZONE. Needs Position: KNOWN. |
| D-pad left | 1 | hold | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | Hold fire | HOLD FIRE: no shot while held (vetoes auto-fire and RT). |
| D-pad up | either | press | MANUAL | Preset far | Preset one step farther. |
| D-pad down | either | press | MANUAL | Preset near | Preset one step nearer. |
| D-pad left | either | press | MANUAL | Preset 39in | Preset back to 39 in, robot center to the CELL aim point. |
| D-pad right | 1 | hold | MANUAL | Lift up | Lift up while held (only under 0.3 m/s); let go = down. |
| RS press | 1 | hold 1 s | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | To MANUAL | Hold 1 s: switch to MANUAL (one long rumble). |
| RS press | 1 | hold 1 s | MANUAL | Back to mode | Hold 1 s: back to the mode picked in INIT. |
| Y | 1 | hold | all modes | Indexer back | Indexer backward (jam); beats shooting and holds fire. |
| B | either | hold | all modes | Wheel back | Flywheel backward (jam, both rollers through the belt); brakes on release; holds fire. |
| A | 1 | hold | all modes | Roller back | Intake roller backward (a ball out of the mouth); a GATE shovel goes to STOW first. |
| X | 1 | hold | all modes | Gentle rev | Gentle reverse: roller and vectoring wheels backward at 0.3 (pushes a pocket ball out). |
| Menu | 1 | press | all modes | Field/robot | Press: field-centric or robot-centric (1 buzz = field, 2 blips = robot). |
| View | 1 | hold 0.5 s | all modes | Set heading | Hold 0.5 s with the front away from you: set the field heading. Only when no assist runs. |
| View | 2 | hold 1 s | all modes | Cancel park | Hold 1 s after 1:00: cancel the forced park for this match; the PARK NOW cue still fires. |
| LB | 2 | press | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | Pick prev | Target picker: previous target (shown on line 5); RT, LT, or D-pad down runs it. |
| RB | 2 | press | AUTO_SCORE, AIM_ASSIST, AUTONOMOUS | Pick next | Target picker: next target; clears after 10 s unused or when its action ends. |
| D-pad right | 2 | press | AUTONOMOUS | Partner face | AUTONOMOUS hint: the partner is shooting at our up CELL's face; the robot scores from the other spots for a while. |
| D-pad down | 2 | press | AUTONOMOUS | Defender | AUTONOMOUS hint: a defender is on us; the robot treats the nearest opponent as a hard keep-out for a while. |

## QB Manual TeleOp

### INIT

| Control | Pad | Kind | Modes | Label | What it does |
|---|---|---|---|---|---|
| D-pad left | 1 | press |  | RED | Alliance RED (the gamepad light shows it). |
| D-pad right | 1 | press |  | BLUE | Alliance BLUE (the gamepad light shows it). |
| RT | 1 | press |  | Start pose | Next start pose: NONE, START PLACE. |
| D-pad up | 1 | press |  | Balls +1 | Ball count +1 (only when no fresh AUTO hand-off). |
| D-pad down | 1 | press |  | Balls -1 | Ball count -1 (only when no fresh AUTO hand-off). |
| RS press | 1 | hold 1 s |  | Zero confirm | Hold 1 s, hands off, turret on its ZERO stop: store the turret zero and arm the gyro zero (taken on the first still second). |
| LT | 1 | hold 1 s |  | FLOWER check | Hold 1 s: camera FLOWER check on or off (shown in INIT): off if any FLOWER pipe is yellow. Kept until the app restarts. |

### After PLAY

| Control | Pad | Kind | Modes | Label | What it does |
|---|---|---|---|---|---|
| Left stick | 1 | axis | MANUAL | Drive | Drive, field-centric by default. A hard push (over 0.6 for 0.15 s) takes over from any assist except the forced park; you then drive robot-centric until you let go of the assist button. |
| Right stick X | 1 | axis | MANUAL | Turn | Turn (right = clockwise). The turret keeps aiming while the robot turns. |
| RT | 1 | hold | MANUAL | Fire preset | Fire the preset: wheel and hood from the preset, turret at 0 deg (out the back); feeds when at speed and the robot is still. |
| LT | 1 | hold | MANUAL | Shovel | Shovel by hand at a FLOWER only (never a floor scoop): hold = deploy and insert; still 0.3 s = drain; let go = retract and stow. Empty robot only. |
| LB | 1 | hold | MANUAL | Slow drive | Slow drive (40%). |
| RB | 1 | hold | MANUAL | Collect | COLLECT: intake and index; stops at 4 held (G407); opponent NECTAR is rejected at the mouth (G408). |
| D-pad up | either | press | MANUAL | Preset far | Preset one step farther. |
| D-pad down | either | press | MANUAL | Preset near | Preset one step nearer. |
| D-pad left | either | press | MANUAL | Preset 39in | Preset back to 39 in, robot center to the CELL aim point. |
| D-pad right | 1 | hold | MANUAL | Lift up | Lift up while held (only under 0.3 m/s); let go = down. |
| Y | 1 | hold | MANUAL | Indexer back | Indexer backward (jam); beats shooting and holds fire. |
| B | either | hold | MANUAL | Wheel back | Flywheel backward (jam, both rollers through the belt); brakes on release; holds fire. |
| A | 1 | hold | MANUAL | Roller back | Intake roller backward (a ball out of the mouth); a GATE shovel goes to STOW first. |
| X | 1 | hold | MANUAL | Gentle rev | Gentle reverse: roller and vectoring wheels backward at 0.3 (pushes a pocket ball out). |
| Menu | 1 | press | MANUAL | Field/robot | Press: field-centric or robot-centric (1 buzz = field, 2 blips = robot). |
| View | 1 | hold 0.5 s | MANUAL | Set heading | Hold 0.5 s with the front away from you: set the field heading. Only when no assist runs. |
| View | 2 | hold 1 s | MANUAL | Cancel park | Hold 1 s after 1:00: cancel the forced park for this match; the PARK NOW cue still fires. |

## QB Auto

### INIT

| Control | Pad | Kind | Modes | Label | What it does |
|---|---|---|---|---|---|
| LB | 1 | press |  | Set prev | Previous set: ADAPTIVE (Mode 1), SELF TIP, PARTNER TIP, NO TIP. |
| RB | 1 | press |  | Set next | Next set. |
| D-pad up | 1 | press |  | Route prev | Previous route in the set (ADAPTIVE: previous start spot). |
| D-pad down | 1 | press |  | Route next | Next route in the set (ADAPTIVE: next start spot). |
| D-pad left | 1 | press |  | RED | Alliance RED. |
| D-pad right | 1 | press |  | BLUE | Alliance BLUE. |
| Y | 1 | press |  | Options | Options page on or off (partner preset, task switches, PARK or HIDE end). |
| RS press | 1 | hold 1 s |  | Zero confirm | Hold 1 s on the ZERO stop: store the turret zero; arms the gyro zero on the first still second. |
| X | 1 | hold 1 s |  | Route check | Hold 1 s: show the route's checker lines (WARN and ERROR). |
| LS press | 1 | hold 1 s |  | Override | Hold 1 s: arm despite a failed PLACED check (logged with the offset). |
| LT | 1 | hold 1 s |  | FLOWER check | Hold 1 s: camera FLOWER check on or off (shown in INIT): off if any FLOWER pipe is yellow. Kept until the app restarts. |

## QB Shot Practice

### INIT

| Control | Pad | Kind | Modes | Label | What it does |
|---|---|---|---|---|---|
| D-pad left | 1 | press |  | RED | Alliance RED (the gamepad light shows it). |
| D-pad right | 1 | press |  | BLUE | Alliance BLUE (the gamepad light shows it). |
| RT | 1 | press |  | Start pose | Next start pose: NONE, START PLACE. |
| D-pad up | 1 | press |  | Balls +1 | Ball count +1 (only when no fresh AUTO hand-off). |
| D-pad down | 1 | press |  | Balls -1 | Ball count -1 (only when no fresh AUTO hand-off). |
| RS press | 1 | hold 1 s |  | Zero confirm | Hold 1 s, hands off, turret on its ZERO stop: store the turret zero and arm the gyro zero (taken on the first still second). |

### After PLAY

| Control | Pad | Kind | Modes | Label | What it does |
|---|---|---|---|---|---|
| Left stick | 1 | axis | AIM_ASSIST | Drive | Drive, field-centric by default. A hard push (over 0.6 for 0.15 s) takes over from any assist except the forced park; you then drive robot-centric until you let go of the assist button. |
| Right stick X | 1 | axis | AIM_ASSIST | Turn | Turn (right = clockwise). The turret keeps aiming while the robot turns. |
| RT | 1 | hold | AIM_ASSIST | Fire | Fire one ball per passing gate check while held. |
| LB | 1 | hold | AIM_ASSIST | Slow drive | Slow drive (40%). |
| RB | 1 | hold | AIM_ASSIST | Collect | COLLECT: intake and index; stops at 4 held (G407); opponent NECTAR is rejected at the mouth (G408). |
| Y | 1 | hold | AIM_ASSIST | Indexer back | Indexer backward (jam); beats shooting and holds fire. |
| B | either | hold | AIM_ASSIST | Wheel back | Flywheel backward (jam, both rollers through the belt); brakes on release; holds fire. |
| A | 1 | hold | AIM_ASSIST | Roller back | Intake roller backward (a ball out of the mouth); a GATE shovel goes to STOW first. |
| X | 1 | hold | AIM_ASSIST | Gentle rev | Gentle reverse: roller and vectoring wheels backward at 0.3 (pushes a pocket ball out). |
| Menu | 1 | press | AIM_ASSIST | Field/robot | Press: field-centric or robot-centric (1 buzz = field, 2 blips = robot). |
| View | 1 | hold 0.5 s | AIM_ASSIST | Set heading | Hold 0.5 s with the front away from you: set the field heading. Only when no assist runs. |
| D-pad down | either | press | AIM_ASSIST | Short | The ball fell short or hit below the opening. |
| D-pad right | either | press | AIM_ASSIST | Good | The ball went in, also when it popped back out. |
| D-pad up | either | press | AIM_ASSIST | Long | The ball flew over the CELL. |
| D-pad left | either | press | AIM_ASSIST | Top edge | The ball hit the top edge and dropped in front. It is too fast, not short. |
| LT | either | press | AIM_ASSIST | Skip | No mark: it missed to the side, hit another ball, or nobody saw it. |
