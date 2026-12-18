# Watch a sim match in Kinetic or AdvantageScope

The desktop sim records every view run as a WPILOG file in the viewer contract agreed with Kinetic (request G47): the
true robot, the robot's own pose belief (as a ghost), every POLLEN and NECTAR with its roll, both HIVEs' angles, the
predicted and true shot arcs, and the match phase, under one root, `AScope/`. Kinetic's 3D page is the first viewer;
AdvantageScope is the fallback. Both open the same file. The robot's own match logs carry the same names for what the
robot knows (section 6), so a real match plays the same way (section 7 says how to get the files off the hub).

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
`Sim/Match/TimeS`, or the `Sim/Truth/*` joints. `Kinetic/Marks` holds the phase marks, the 1:00 `FLOWER OPENS` mark,
and one `shot` mark per launch.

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
| `AScope/Match/Phase` | `string` | `auto`, `transition`, `teleop`, `endgame` (the final 0:20 of TELEOP, see below), `ended`; written on change | `{"role":"matchPhase"}` |
| `/DriverStation/Enabled` | `boolean` | AdvantageScope's timeline: true in `auto`, `teleop`, and `endgame`; written at the first frame and on change | none |
| `/DriverStation/Autonomous` | `boolean` | AdvantageScope's timeline: true in `auto`; written with `Enabled` | none |

**Timeline bands.** The two `/DriverStation/*` booleans (leading slash: AdvantageScope's own names) make AdvantageScope
shade the timeline green in AUTO and blue in TELEOP. They follow `AScope/Match/Phase` exactly, so the bands and the
phase string always agree; ENDGAME is still TELEOP to AdvantageScope (no band of its own).

**Phase and the 1:00 mark.** ENDGAME is the final 0:20 of TELEOP (Competition Manual Table 9-1; Kinetic's BIOBUZZ
pack `final20`), so `endgame` starts at 0:20 left (`AScopeContract.ENDGAME_LEFT_S`, the same number as the sim's
`MatchTimeline.ENDGAME_LEFT_S`). The 1:00 cue (10.1 and G426: FLOWER scoring opens and all remaining NECTAR may come
in) is a moment, not a phase: one `practice` mark in `Kinetic/Marks` labeled `FLOWER OPENS`, with the data
`{"cue":"flowerOpens","leftS":60}`. It has no `phase` key, so phase readers skip it. The `{"role":"matchPhase"}`
metadata is ours (the contract lists no role for the phase entry).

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

## 5. Logs from a replay or an older robot

A robot's match log already has the contract entries (section 6), and `ascopeConvert` leaves such a log as it is. A
log that has only Kinetic's `/Field/Robot` pose (a replay, an older robot log, an older sim log) gets them with:

```sh
sh ./gradlew :TeamCode:ascopeConvert -Pqb.log=<absolute path to in.wpilog> [-Pqb.out=<out.wpilog>]
```

It copies the log and adds `AScope/Field/Robot` (and `AScope/Field/Truth` when the log has `/Field/Truth`), with the
contract metadata, and `AScope/Match/Phase` from the `practice` phase marks in `Kinetic/Marks` when the log has them.
The default output name ends in `-ascope.wpilog`, next to the input. A robot's poses are measured from the real walls,
so a log from a field whose center is not at half of `field.size` can pass that field's center offset from the Pedro
corner with `-Pqb.ascopeCenterM=<m>` (this option is for `ascopeConvert` only). A log that reuses an entry id is refused;
records the reader cannot use are left out and counted in a warning.

## 6. Real matches: the hub writer

Kinetic writes no log on the hub, so the robot's own input log carries the contract entries: Kinetic and
AdvantageScope open a hub log as written, with no conversion. The writer is `logging/AScopeView`, an adapter to remove
when Kinetic's `KineticView` API (1.10.0) writes these entries itself.

**Where.** One file per OpMode run, in the input log the robot already writes, under the hub's `FIRST/` folder:
`/sdcard/FIRST/queenbee/logs/` (`LogWriterThread.ROBOT_LOG_DIR`). No second file and no second writer thread.

**Name.** `qb-<yyyyMMdd>-<HHmmss>-<kind>.wpilog`, for example `qb-20261215-143205-auto.wpilog`, where the date and
time are the hub clock's when the OpMode's INIT opened the log, in the hub's default time zone (which may be UTC), and
`kind` is `auto`, `teleop`, `pit`, or `tuning`. The header's `kind` key holds the same kind, so a reader can also tell
the files apart by header. A `-2`, `-3`, and so on is added only when that name already exists; if every name of that
second up to `-999` is taken, no log is opened rather than overwrite one. Names sort in time order, so "newest first"
is the reverse name order (`logging/HubLogName`). The hub's clock is read once, at INIT, for the name only; log
time is still the loop clock from the first loop. [VERIFY on the hub that the Driver Station sets the hub's clock when
it connects; a hub with a wrong clock still writes valid logs, only with a wrong date in the name.]

**AUTO and TELEOP of one match.** Taking the names in time order, each `auto` file pairs with the last `teleop` file
before the next `auto` file that is at most 15 minutes after it (`HubLogName.PAIR_WINDOW_S` [est]: a robot can sit in
INIT on the field for minutes before the match starts, then 30 s of AUTO and the transition). `pit` and `tuning` files
in between are skipped, a TELEOP INIT'd again after a stop replaces the aborted one, and a practice TELEOP with no AUTO
before it stands alone. `HubLogNameTest` holds the rule's cases. The name format and this rule are Queen Bee's;
Kinetic's support for pairing hub logs (by these names or by the header `kind`) is pending. Today only the TeleOp OpModes write a log; `QB Auto` joins when its robot code
lands (M6), through the same opener (`io/hardware/HubLogFiles`).

**What the robot writes.** The robot has no truth pose, no piece positions, and no measured HIVE angle, so it writes:

| Entry | Type | When |
|---|---|---|
| `AScope/Field/Robot` | `struct:Pose2d` | The pose belief, every loop with a valid pose, at the same time as `/Field/Robot`. With no truth in the log, Kinetic draws it as the robot (belief-main) |
| `AScope/Field/Shots/Predicted` | `struct:Translation3d[]` | The shot solver's 60-point arc while it has one, at most 10 Hz, and one empty record when it ends |
| `AScope/Match/Phase` | `string` | On change: `auto` while an AUTO OpMode runs; `teleop` while a TELEOP OpMode runs, `endgame` from 0:20 left (counted from the first running loop), and `ended` once the OpMode stops. The robot has no field timer, so it never writes `transition`; pit and tuning runs write no phase |
| `Kinetic/Marks` | `string` | One `FLOWER OPENS` mark at 1:00 left in a TELEOP run (section 4), beside the robot's own marks |
| `/DriverStation/Enabled`, `/DriverStation/Autonomous` | `boolean` | From the phase, at the first loop and on change (section 4) |
| `/.schema/struct:Translation2d`, `Rotation2d`, `Pose2d`, `Translation3d` | `structschema` | Once, in the header |

`AScope/Field/Truth`, the pieces, the HIVE angles, and `TrueArc` are absent, so Kinetic keeps its staged pieces and
the HIVEs' start tilt. The plain entries stay as they were (`/Field/Robot` as `double[3]` in the Pedro frame, the raw
input and output groups replay reads, `Kinetic/Marks`). A sim input log (a golden, a replay test) also writes
`AScope/Field/Truth`. The frame is always the manual one (half of `field.size`); `ascopeConvert -Pqb.ascopeCenterM`
cannot move the center of a hub log that already has the entries.

**Ids.** The new entries go right after the raw output groups (ids 49 to 58 today; fixed ids 13 to 15 stay free).
Readers find every entry by name, so adding a group moves them harmlessly. `LogMetadata.FORMAT_VERSION` is 2.

**Loop time.** Everything is encoded on the loop thread into the frame buffer the input log already fills: no
allocation (`HubViewBudgetTest`, `ZeroAllocTest`), no file I/O. The worst loop (the pose source read and its
`/Field/Robot` record, both new on the robot, then the view's pose, truth, a full arc, a phase change, and both
booleans) measured 0.6 to 1.4 us p95 on the laptop, about 5 to 11 us on the hub at F = 8 [est], under the 20 us share
it is given [est]. The typical busy loop grows from 722 to 752 bytes (about 5.9 MB for a whole match at
50 Hz; `LogSizeTest`). The worst frame grows by 1,560 bytes (16,395 to 17,955) and the ring with it (1.48 to 1.62 MB,
still 1.5 s of worst-case loops). As before, the writer thread does every write; a frame that does not fit in the ring
(an SD stall) is dropped whole and counted, and the next frame writes the phase, the booleans, and the arc again.

**Disk.** Before its first write, the writer thread deletes the oldest Queen Bee logs in the folder until they total
at most `QbTuning.Log.DISK_CAP_MB` (512 MB) and number at most `QbTuning.Log.MAX_FILES` (400) (`logging/LogFolder`).
Oldest goes by the date-time in the name (read in the hub's zone), or the file's modification time for a name without
one. It never deletes the file being written or any file not named like a Queen Bee log. Inside a run, one file stops
growing at `QbTuning.Log.FILE_CAP_MB` (64 MB, about 30 minutes of busy loops at 50 Hz), and the writer stops when the
card's usable space falls under `QbTuning.Log.MIN_FREE_MB` (64 MB; checked on the writer thread before the first write
and every sync period). Past either, the bytes written so far are synced, nothing more is written, the dropped bytes
are counted, and the `LOG_OFF` alert says why (`InRunCapTest`); the file reads up to that point, like after a power
cut. So the folder passes its cap by at most one file.

**Switch.** `QbTuning.Log.ASCOPE_VIEW`, on by default, read once at INIT. The entries are file-only (nothing
streams), so they stay on in competition mode too (R704 bars streaming, not files); turn them off only if a loop
overruns. Off, the log is the plain input log.

**The golden.** The committed replay golden `g00-m1-square.wpilog` was regenerated once for this change (its JSON
sidecar says why): the header gained the new entries and the `kind` key, and each frame the two poses (354,879 to
386,765 bytes). It also absorbs two earlier changes the replay did not compare then: the logged `/Shot/Fire` record
without the fire-gate `ACCEL_TOO_HIGH` bit, and the header's Kinetic pin `de5542d`. Every replayed output is the same
(replay outputs sha256 `d1df7f99...` before and after), and replay now also compares `/Shot/Solution` and `/Shot/Fire`
in every loop.

## 7. Pull match logs off the hub

After a match, plug the laptop into the Control Hub's USB-C port.

- **Kinetic (1.9.0 and later):** on the 3D page, `Hub logs...` lists the logs newest first and downloads them. Joining
  the AUTO and TELEOP of one match into one timeline by Queen Bee's rule (section 6) is pending in Kinetic. It is
  greyed out while competition mode is on (R704): pull logs in the pit, not at the field.
- **adb (fallback):** with the Android platform tools installed,

  ```sh
  adb devices                                         # the hub is listed
  adb shell ls -t /sdcard/FIRST/queenbee/logs         # newest first
  adb pull /sdcard/FIRST/queenbee/logs/qb-20261215-143205-auto.wpilog
  adb pull /sdcard/FIRST/queenbee/logs/qb-20261215-143412-teleop.wpilog
  adb pull /sdcard/FIRST/queenbee/logs                 # or the whole folder
  ```

  Over the hub's Wi-Fi instead of USB: `adb connect 192.168.43.1:5555` first. Open each file in Kinetic or
  AdvantageScope (section 3); AdvantageScope opens the AUTO and TELEOP files one at a time.

Keep match logs on the laptop; they hold only robot data, but do not commit them to this repository.

## 8. Not yet

- **Live view.** Watching a running sim live is the next step (MV-1b: Kinetic's live host publishing the same names
  as `double[]` in inches; MV-3F: an RLOG server for AdvantageScope). Today a run is recorded and opened after it ends.
- **The robot model** (turret, hood, lift, and shovel moving on the CAD robot) waits for the stage-2 CAD export (MV-2,
  `AScope/Field/Robot/Components`).
- The Kinetic mirror of the robot's own topics, moving AprilTags on the HIVEs (`Sim/Hive/Tags`, after the rigid
  tag-row fix), and partner motion come later. The hub writer stays until `KineticView` (1.10.0) replaces it.
- The sim's balls are kinematic (RULE mode): a TIP is a fixed 0.6 s swing, floor balls slide and their roll is drawn
  from their speed, spilled balls jump to their landing spots, and balls in a CELL or on a FLOWER are drawn from counts.
  A shot that leaves the field flies through the walls in the view (the sim has no wall contact for flights yet).
