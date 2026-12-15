# Watch a sim match in AdvantageScope

The desktop sim records every view run as a WPILOG file that AdvantageScope opens as is: the true robot, the robot's
own pose belief (as a ghost), every POLLEN and NECTAR with its roll, both HIVEs tipping, the predicted and true shot
arcs, and the match numbers. This is step MV-1a of the sim 3D view design. Kinetic's 3D page is the planned viewer;
AdvantageScope is the fallback viewer until Kinetic 3D ships; both are meant to open the same log.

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

## 2. Open it in AdvantageScope

1. `File` > `Open Log(s)...` and pick the `.wpilog`.
2. Add a 3D Field tab (`+` > `3D Field`) and pick the field: the local BIOBUZZ field asset if you have it (loaded with
   `App` > `Use Custom Assets Folder`, from a folder outside this repo), or AdvantageScope's own 2026-27 FTC field.
3. Drag these entries from the sidebar onto the Poses list and set their type:

| Entry | Type | Notes |
|---|---|---|
| `AScope/Truth` | Robot | The true robot. Until the robot model exists, use the built-in FTC drive base |
| `AScope/Robot` | Ghost | What the robot code believes |
| `AScope/Pieces/Pollen` | Game Piece | The POLLEN variant of the field asset |
| `AScope/Pieces/NectarRed`, `AScope/Pieces/NectarBlue` | Game Piece | The red and blue NECTAR variants |
| `AScope/Field/HiveRed`, `AScope/Field/HiveBlue` | Game Piece | The HIVE variants (a HIVE model whose origin is on its pivot) |
| `AScope/Shot/TrueArc` | Trajectory | Where the last ball really flew, kept 2 s after it lands |
| `AScope/Shot/Arc3d` | Trajectory | The shot solver's predicted arc while a ball is held |

A field asset hides its start-position pieces as soon as any Game Piece row is added, so add all the Game Piece rows.

For numbers, add a Line Graph tab with `Sim/Hive/Red/Tip` (+1 to -1), `Sim/Referee/Score`, `Sim/Shot/Launches`,
`Sim/Match/TimeS`, or the `Sim/Truth/*` joints. `Kinetic/Marks` holds the phase marks (TRANSITION, TELEOP, END) and
one `shot` mark per launch.

Both HIVEs start AUD UP in the sim (the audience-side CELL raised) until the start state is checked against the game
manual's setup figure. If a field asset stages a HIVE at the other stop, AdvantageScope draws it at the sim's stop
once the HIVE rows are added.

### With the local BIOBUZZ field asset

The sim uses only game-manual field values, so its HIVE swing and its whole field (the walls, the HIVE pivots, the
HIVEs' places) come from `data/field.json`. A local field asset made from the official field model can differ
slightly. To make the HIVEs reach the asset's own stops, pass the asset's half swing:

```sh
sh ./gradlew :TeamCode:simMatch -Pqb.seed=7 -Pqb.hiveHalfSwingDeg=<deg>
```

Such a log says `"fieldModel":"local-override"` in `Sim/Meta`. Keep it on your laptop: never commit or share it.

Any small offset between the sim's field and the asset's stays: the sim's field is built on
`field.size`, so moving only the frame center would move every sim object off center. Lining the two up exactly waits
for the local field model (`-Dqb.fieldCad`, not built yet), which moves the walls, the pivots, and the HIVEs together.

## 3. Logs from a robot or a replay

A log that has only Kinetic's `/Field/Robot` pose (a robot's input log, a replay, an older sim log) gets the
AdvantageScope poses with:

```sh
sh ./gradlew :TeamCode:ascopeConvert -Pqb.log=<absolute path to in.wpilog> [-Pqb.out=<out.wpilog>]
```

It copies the log and adds `AScope/Robot` (and `AScope/Truth` when the log has `/Field/Truth`). The default output
name ends in `-ascope.wpilog`, next to the input. A robot's poses are measured from the real walls, so a log from a
field whose center is not at half of `field.size` can pass that field's center offset from the Pedro corner with
`-Pqb.ascopeCenterM=<m>` (this option is for `ascopeConvert` only). A log that reuses an entry id is refused; records
the reader cannot use are left out and counted in a warning.

## 4. What is in the log

The sim is the only physics; the recorder only reads it, so a run's state hash is the same with recording on or off.
A frame is written at the first robot loop at or after each 20 ms of sim time (about 47 to 50 frames per second); log
time is sim time since the run began. Poses and the match clock are written every frame, everything else only when it
changes.

| Entries | Type and units |
|---|---|
| `AScope/*` | WPILib structs (`Pose2d`, `Pose3d`, `Pose3d[]`, `Translation3d[]`) in AdvantageScope's Center/Rotated field frame: meters and radians from the field center. The schemas are in the file (`/.schema/struct:*`) |
| `/Field/Truth`, `/Field/Robot` | `double[3]` x, y, heading in the Pedro frame, meters and radians, with Kinetic pose metadata |
| `Sim/Pieces/<Kind>`, `<Kind>Ids`, `<Kind>State` | Ball centers in inches (Pedro frame), view ids, and states (1 floor, 2 indexer path, 3 shovel bed, 4 flight, 5 CELL, 6 FLOWER) |
| `Sim/Hive/<Red or Blue>/Tip`, `Moving`, `UpCount` | Tip state s (+1 = audience-side CELL up, -1 = rear CELL up), swinging or settling, balls in the up CELL (POLLEN, NECTAR) |
| `Sim/Shot/TrueArc`, `Landing`, `Shot/Arc3d` | Arcs in inches (Pedro frame) |
| `Sim/Truth/Lift`, `Turret`, `Hood`, `Shovel`, `FlywheelRadPerS` | True joints: in, deg, deg, deg, rad/s |
| `Sim/Match/Phase`, `TimeS`, `LeftS`, `Sim/Referee/Score` | Phase, seconds since the run began, TELEOP seconds left, live points (red, blue) |
| `Sim/Shot/Launches`, `Made`, `Fired` | Launch and make counts, true on a frame with a new launch |
| `Sim/Meta` | Seed, scenario, config hash, field model (`manual` or `local-override`), half swing |

The Pedro to AdvantageScope transform, with c the field center's offset from the Pedro corner (half of `field.size`):
`X_A = c - y_P`, `Y_A = x_P - c`, `Z_A = z_P`, heading_A = heading_P + 90 deg, and every rotation is turned by +90 deg
about z. A HIVE's pose is its pivot (manual 9.6: 43.95 in above the tiles) turned by `phi = -s * halfSwing` about the
field's x axis, which is `Rotation3d(phi, 0, PI / 2)` in frame A.

## 5. Not yet

- **Live view.** Watching a running sim live is the next step (MV-3F: an RLOG server that AdvantageScope connects to,
  and later Kinetic's live host). Today a run is recorded and opened after it ends.
- **The robot model** (turret, hood, lift, and shovel moving on the CAD robot) waits for the stage-2 CAD export (MV-2).
- **Moving AprilTags** on the HIVEs, the Kinetic mirror of the robot's own topics, and the partner robot come later.
- The sim's balls are kinematic (RULE mode): a TIP is a fixed 0.6 s swing, floor balls slide and their roll is drawn
  from their speed, spilled balls jump to their landing spots, and balls in a CELL or on a FLOWER are drawn from counts.
  A shot that leaves the field flies through the walls in the view (the sim has no wall contact for flights yet).
