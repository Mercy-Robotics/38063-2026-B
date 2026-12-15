# Watch a sim match in Kinetic or AdvantageScope

The desktop sim records every view run as a WPILOG file in the viewer contract agreed with Kinetic (request G47): the
true robot, the robot's own pose belief (as a ghost), every POLLEN and NECTAR with its roll, both HIVEs' angles, the
predicted and true shot arcs, and the match phase, under one root, `AScope/`. Kinetic's 3D page is the first viewer;
AdvantageScope is the fallback. Both open the same file.

## 1. Run a match and get the log

From the `QueenBee/` folder:

```sh
sh ./gradlew :TeamCode:simMatch -Pqb.seed=7                  # Git Bash
.\gradlew.bat :TeamCode:simMatch '-Pqb.seed=7'               # PowerShell: quote each -P option
```

It plays one whole TeleOp match at full speed (about 10 s on a laptop) and prints where it wrote two files:

- `QueenBee/build/sim-runs/<yyyymmdd-hhmmss>-<scenario>-s<seed>.wpilog`: the log (about 15 to 25 MB for a whole match);
- the same name with `.summary.txt`: the run summary line and the referee report.

Options: `-Pqb.seed=<n>`, `-Pqb.scenario=teleop-autoscore-solo` (the default) or `teleop-manual`, and
`-Pqb.playS=<s>` to stop after that many seconds of TELEOP. `build/` is git-ignored, so the logs never get committed.

## 2. Open it in Kinetic (first)

Once Kinetic's 3D page ships its G47 playback, open the `.wpilog` in Kinetic. There is nothing else to set up: Kinetic
finds the entries by the `AScope/` root and their role metadata, draws the true robot solid and the belief as a ghost,
places the pieces, turns the HIVEs, draws the arcs, and shows the phase on its timeline. Until that page ships, use
AdvantageScope.

## 3. Open it in AdvantageScope (fallback)

1. `File` > `Open Log(s)...` and pick the `.wpilog`.
2. Add a 3D Field tab (`+` > `3D Field`) and pick AdvantageScope's built-in **2026-2027 Field** (its FTC field in the
   Center/Rotated frame). No custom field asset is needed.
3. Import the layout (`File` > `Import Layout...`). The layout file is kept locally, not in this repo. It binds the
   entries generically: the true pose as the robot, the estimated pose as a ghost, each piece entry to the field's own
   game piece type (`Pollen`, `Nectar (Red)`, `Nectar (Blue)`), both shot entries as trajectories, and a line graph of
   the two HIVE angles and the phase.

Without the layout, drag the entries from the sidebar onto the 3D Field's Poses list and set their type:

| Entry | Type |
|---|---|
| `AScope/Field/Truth` | Robot (until the robot model exists, the built-in FTC drive base) |
| `AScope/Field/Robot` | Ghost |
| `AScope/Field/Pieces/pollen` | Game Piece: `Pollen` |
| `AScope/Field/Pieces/nectar/Red`, `AScope/Field/Pieces/nectar/Blue` | Game Piece: `Nectar (Red)`, `Nectar (Blue)` |
| `AScope/Field/Shots/TrueArc`, `AScope/Field/Shots/Predicted` | Trajectory |

The built-in field's HIVEs are static, so AdvantageScope does not tip them: plot `AScope/Field/Elements/hiveRed` and
`hiveBlue` in a Line Graph tab instead (Kinetic turns them). The field hides its start-position pieces as soon as any
Game Piece row is added, so add all three. For other numbers, plot `Sim/Referee/Score`, `Sim/Shot/Launches`,
`Sim/Match/TimeS`, or the `Sim/Truth/*` joints. `Kinetic/Marks` holds the phase marks and one `shot` mark per launch.

`-Pqb.hiveHalfSwingDeg=<deg>` (on `simMatch`) scales the HIVE angles for a local field model with other stops. Such a
log says `"fieldModel":"local-override"` in `Sim/Meta`. Keep it on your laptop: never commit or share it.
`-PupdateGolden` refuses to run while any local override is set.

## 4. What is in the log

The sim is the only physics; the recorder only reads it, so a run's state hash is the same with recording on or off.
A frame is written at the first robot loop at or after each 20 ms of sim time (about 47 to 50 frames per second); log
time is sim time since the run began. Poses and the match clock are written every frame, everything else only when it
changes.

### The viewer contract (G47)

WPILib struct entries (the schemas are in the file, `/.schema/struct:*`), meters and radians in the FTC field-center
frame. Every entry carries JSON metadata with its role, and every spatial entry also `"frame":"ftc"`.

| Entry | Type | What | Metadata |
|---|---|---|---|
| `AScope/Field/Robot` | `struct:Pose2d` | Estimated pose (a ghost when Truth exists) | `{"role":"estimatedPose","frame":"ftc"}` |
| `AScope/Field/Truth` | `struct:Pose2d` | True pose (the solid robot; sim logs only) | `{"role":"truthPose","frame":"ftc"}` |
| `AScope/Field/Pieces/pollen` | `struct:Pose3d[]` | Every POLLEN, with its roll | `{"role":"gamePieces","element":"pollen","frame":"ftc"}` |
| `AScope/Field/Pieces/nectar/Red` | `struct:Pose3d[]` | Every red NECTAR | `{"role":"gamePieces","element":"nectar","alliance":"red","frame":"ftc"}` |
| `AScope/Field/Pieces/nectar/Blue` | `struct:Pose3d[]` | Every blue NECTAR | `{"role":"gamePieces","element":"nectar","alliance":"blue","frame":"ftc"}` |
| `AScope/Field/Elements/hiveRed` | `double` | The red HIVE's angle about its pivot axis, rad | `{"role":"fieldComponent","component":"hiveRed","frame":"ftc"}` |
| `AScope/Field/Elements/hiveBlue` | `double` | The blue HIVE's angle, rad | `{"role":"fieldComponent","component":"hiveBlue","frame":"ftc"}` |
| `AScope/Field/Shots/TrueArc` | `struct:Translation3d[]` | Where the last ball really flew, kept 2 s after it lands | `{"role":"shotPath","frame":"ftc"}` |
| `AScope/Field/Shots/Predicted` | `struct:Translation3d[]` | The shot solver's predicted arc while a ball is held (10 Hz) | `{"role":"shotPath","frame":"ftc"}` |
| `AScope/Match/Phase` | `string` | `auto`, `transition`, `teleop`, `endgame` (from 1:00 of TELEOP left: our definition, see below), `ended`; written on change | `{"role":"matchPhase"}` |

**Phase: ours, to agree with Kinetic.** The manual defines no ENDGAME period: 10.1 and G426 give only the 1:00
all-NECTAR cue, and Table 9-1 the FLOWER Ownership Unlocked cue. So `endgame` starting at 1:00 of TELEOP left (the G426
cue, not the usual FTC 30 s) is the team's own definition, and so is the `{"role":"matchPhase"}` metadata (the contract
lists no role for the phase entry). Both still need Kinetic's agreement.

**HIVE angle.** The right-hand rotation about the axis pointing from the red HIVE's pivot toward the blue HIVE's pivot,
0 = level, stops at +/-0.5236 rad (30 deg). A negative angle raises the audience-side CELL. At match start the red HIVE
is at -0.5236 (its audience CELL up) and the blue HIVE at +0.5236 (its rear, scoring, CELL up): Competition Manual TU13
10.3 (the down CELL is the one that points at a FLOWER) and the Event Field Setup Guide 11.1. The sim starts both HIVEs
there. The 30 deg is `hive.halfSwing` in `data/field.json`: the manual gives no swing angle, so it is a [MEASURE]
default taken from the contract's stop (Kinetic's BIOBUZZ preset), to be measured on a real HIVE (FL-11).

Later: `AScope/Field/Robot/Components` (`struct:Pose3d[]`, robot-relative) for the moving parts (MV-2). Live (MV-1b):
a sim hosting Kinetic's core publishes the same names as `double[]` in inches.

### The sim's own entries

| Entries | Type and units |
|---|---|
| `/Field/Truth`, `/Field/Robot` | `double[3]` x, y, heading in the Pedro frame, meters and radians, with Kinetic pose metadata |
| `Sim/Pieces/<Kind>`, `<Kind>Ids`, `<Kind>State` | Ball centers in inches (Pedro frame), view ids, and states (1 floor, 2 indexer path, 3 shovel bed, 4 flight, 5 CELL, 6 FLOWER) |
| `Sim/Hive/<Red or Blue>/Tip`, `Moving`, `UpCount` | Tip state s (+1 = audience-side CELL up, -1 = rear CELL up; the angle is -s times 30 deg), swinging or settling, balls in the up CELL (POLLEN, NECTAR) |
| `Sim/Shot/TrueArc`, `Landing`, `Shot/Arc3d` | Arcs in inches (Pedro frame) |
| `Sim/Truth/Lift`, `Turret`, `Hood`, `Shovel`, `FlywheelRadPerS` | True joints: in, deg, deg, deg, rad/s |
| `Sim/Partner/Pose` | The partner robot: x, y in, heading deg (Pedro frame); only in runs with a partner |
| `Sim/Match/Phase`, `TimeS`, `LeftS`, `Sim/Referee/Score` | Phase (INIT, TRANSITION, TELEOP, END), seconds since the run began, TELEOP seconds left, live points (red, blue) |
| `Sim/Shot/Launches`, `Made`, `Fired` | Launch and make counts, true on a frame with a new launch |
| `Sim/Meta` | Seed, scenario, config hash, field model (`manual` or `local-override`), half swing |

**The frame.** The Pedro to FTC center transform, with c the field center's offset from the Pedro corner (half of
`field.size`): `X = c - y_P`, `Y = x_P - c`, `Z = z_P`, heading = heading_P + 90 deg, and every rotation is turned by
+90 deg about z. It lives in one class (`AScopeFrame`), so a correction is one edit. Kinetic will confirm with a hand
pose that this frame equals AdvantageScope's FTC Center/Rotated frame.

## 5. Logs from a robot or a replay

A log that has only Kinetic's `/Field/Robot` pose (a robot's input log, a replay, an older sim log) gets the contract
entries with:

```sh
sh ./gradlew :TeamCode:ascopeConvert -Pqb.log=<absolute path to in.wpilog> [-Pqb.out=<out.wpilog>]
```

It copies the log and adds `AScope/Field/Robot` (and `AScope/Field/Truth` when the log has `/Field/Truth`), with the
contract metadata, and `AScope/Match/Phase` from the `practice` phase marks in `Kinetic/Marks` when the log has them.
The default output name ends in `-ascope.wpilog`, next to the input. A robot's poses are measured from the real walls,
so a log from a field whose center is not at half of `field.size` can pass that field's center offset from the Pedro
corner with `-Pqb.ascopeCenterM=<m>` (this option is for `ascopeConvert` only). A log that reuses an entry id is refused;
records the reader cannot use are left out and counted in a warning.

## 6. Real matches: the hub writer (plan)

Kinetic writes no log on the hub, so the robot's own log must carry the contract entries for Kinetic to list and play a
real match over USB. Plan (not built yet; until then, `ascopeConvert` adds them to a copy on the laptop):

- **Where.** In the input log the robot already writes for every OpMode, `/sdcard/FIRST/queenbee/logs/*.wpilog`
  (`LogWriterThread.ROBOT_LOG_DIR`), so Kinetic finds them under `FIRST/`. No second file and no second writer thread.
- **What the robot knows.** No truth pose, no piece positions, and no measured HIVE angle, so the robot writes only:
  `AScope/Field/Robot` (the belief, `struct:Pose2d`, every loop with a valid pose, beside `/Field/Robot`),
  `AScope/Match/Phase` (from the OpMode kind, its phase, and the match timer; on change), and
  `AScope/Field/Shots/Predicted` (the solver's arc while a ball is held, 10 Hz). A real log is belief-main: Kinetic
  draws the belief as the robot.
- **Size budget.** A Pose2d record is about 30 bytes: about 1.5 kB/s at 50 Hz, under 250 kB for a 2:38 match, about
  4% of a typical 800-byte loop. A 60-point arc is about 1.45 kB per record, so it is written at 10 Hz and only while a
  ball is held (about 14.5 kB/s then). The worst-case frame size and the ring grow by one pose, one phase string, and
  one arc.
- **Loop-time budget.** Encoding only, into the frame buffer `InputLog` already fills (no allocation, no I/O on the
  loop thread). Target: under 20 us per loop on the hub [est], checked by the CPU budget test, with the size checked by
  `LogSizeTest`.
- **Switch.** A `QbTuning` flag, on by default (practice and matches), so it can be turned off if a loop overruns.
- **Work it needs.** The struct encoder (`WpiStruct`), the frame transform (`AScopeFrame`), and the contract names
  (`AScopeContract`) move from the sim's test code into main code, so the robot and the sim share one copy. Seven new
  entries (three contract entries and the four struct schemas `Translation2d`, `Rotation2d`, `Pose2d`, and
  `Translation3d`) go after the output groups (only ids 13 to 15 are free below them), the frame size and the ring
  grow to match, and the committed replay golden is regenerated once with a reason. That touches the input log's frame
  layout and a committed golden, so it is its own step.

## 7. Not yet

- **Live view.** Watching a running sim live is the next step (MV-1b: Kinetic's live host publishing the same names
  as `double[]` in inches; MV-3F: an RLOG server for AdvantageScope). Today a run is recorded and opened after it ends.
- **The robot model** (turret, hood, lift, and shovel moving on the CAD robot) waits for the stage-2 CAD export (MV-2,
  `AScope/Field/Robot/Components`).
- **The hub writer** (section 6), the Kinetic mirror of the robot's own topics, moving AprilTags on the HIVEs
  (`Sim/Hive/Tags`, after the rigid tag-row fix), and partner motion come later.
- The sim's balls are kinematic (RULE mode): a TIP is a fixed 0.6 s swing, floor balls slide and their roll is drawn
  from their speed, spilled balls jump to their landing spots, and balls in a CELL or on a FLOWER are drawn from counts.
  A shot that leaves the field flies through the walls in the view (the sim has no wall contact for flights yet).
