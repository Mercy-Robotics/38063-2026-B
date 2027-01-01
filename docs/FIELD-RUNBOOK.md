# Field runbook

What still has to be done on the robot and the field. Enter each result, then run `sh tools/precheck`.

## Safety

- Anything that moves runs on blocks unless the step needs the floor. An adult is present, with STOP in reach.
- Nobody stands in the shot line. Wear safety glasses near a spinning flywheel or a squeezed ball.
- Never hand-feed a ball into a running flywheel. Disable the shooter before reaching in.
- Never on a competition day.
- Official field sizes may be used when the source is named. Never add field CAD files, meshes, or pictures made from
  them. Write no names or email addresses into any file.

## Before every match

- FLOWER pipe color: all green, leave the camera FLOWER check on. Any yellow pipe, hold LT for 1 s in INIT (QB Auto or
  either TeleOp) until the screen shows `FLOWER camera check: OFF`. The choice carries from AUTO into TELEOP. It goes back to on
  when the robot restarts, so read that line in every INIT.

## 1. Robot measurements (in this order)

Write each value into `config/QbTuning`, or into the class that holds the constant, and change its mark. See [TUNING.md](TUNING.md) for live tuning.

1. Drive: Pedro follower gains and pod offsets. A 2 m run and a 90 deg turn should end inside the goal.
2. Intake and indexer: motor directions, S1 and S2 debounce, ball typing speed, pass lengths, purge baseline currents,
   jam thresholds. Ten balls fed by hand must give ten counts.
3. Gate: servo rate, turn times, release phase, open and closed positions. Twenty single feeds with no `GATE_FAULT`.
4. Escapement: `OPEN_STOP_SERVO_POS`, `SERVO_SIGN`, `SERVO_DEG_PER_UNIT`, open and clamped angles, clamp and
   release delays.
5. Flywheel: kS, kP, then ready bands.
6. Hood: `SERVO_AT_LOW_STOP`, `SERVO_AT_HIGH_STOP`, then the feedback volts at both stops. Until then AUTO_SCORE and
   AIM_ASSIST refuse.
7. Turret: encoder sign, gains, stop offset, shot-forward angle. Check both CR servos turn the same way.
8. Lift: ticks per mm, gains, and travel without touching a hard stop.
9. Shovel: feedback volts, servo range and sign, drain angle, pull test. Every shovel value is provisional until the
   shovel design is approved.
10. Left pocket sensor band (`s3BallLowV`, `s3BallHighV` in `Intake`), loaded full-power speed, LED colors.

For the gate, turret, and shovel, use the `QB Gate Tuning`, `QB Turret Tuning`, and `QB Shovel Tuning` OpModes (robot on
blocks).

## 2. Shot calibration

`Shot.CAL_STAGE` starts at 0. AUTO_SCORE and AUTO will not fire until it reaches 2.
No automatic shot is fired more than 1.5 s after the last AprilTag fix (`ShotParams.fixMaxAgeS`), or before the first one.

| Stage | Do | Sets (in `QbTuning.Shot` or `ShotParams`) |
|---|---|---|
| 0 | Weigh and measure at least 10 of each ball; squish and bounce tests | Mass, diameter, spreads |
| 1 | Film ball flight; a tall drop as a drag check | `cd*`, `clScale*`, `spinDecayTauS` |
| 2 | Shooter on blocks into a net: 3 spin-ups and coast-downs, then 240 fps video at several speeds and hood angles; measure gate-to-ball delay | Flywheel inertia, exit speed fit, release timing |
| 3 | Still shots at the real HIVE from several spots | Sigmas, trims, aim height |
| 4 | Moving shots, 20 per level, raising speed only while the make rate holds | Moving-shot limits |

**Exit speed comes first (stage 2).** In the simulator, no other wrong value costs nearly as many shots. Still shots go in
while the real exit speed is from 5% below to 2% above what the robot expects. At 5% above, a third go in, and at 10% off
either way, none. Get both `ETA0_*` within 2% on video before shooting at the HIVE, then run
[QB Shot Practice](SHOT-PRACTICE.md).

**Reading a miss.** Film from the side and note where the ball was heading before it touched anything. A ball that hits
the top edge and drops in front is a high shot, not a low one; read as low, the correction goes the wrong way.

**Measure in this order** (shots lost in the simulator when one value is wrong): exit speed; shot-to-shot spread of speed
and angle; bounce in a loaded CELL, which matters only above about 0.60. Launch angle, turret zero, feed speed, and
release time cost almost nothing on their own.

**Spread (stage 3, after the trims settle).** The shipped extra spreads are guesses on the safe side: in the simulator the
robot expects to make 91% of its still shots and makes 98%. It still fires nearly all of them.

1. Wheel: hold 3 speeds, compare the logged speed with a tachometer or the encoder count over 1 s, 10 times each. Set
   `Shot.SIGMA_WHEEL_REL` to the standard deviation of (logged / real - 1).
2. Set `Shot.SIGMA_MODEL_LAT_M` and `Shot.SIGMA_MODEL_VERT_M` to 0. Film 30 still shots of each ball from each of 3
   spots, facing the up CELL, with a ruler in the picture. Drive off and back between shots, so the position error counts
   too. Measure where each ball crosses the opening, misses included.
   If you stop before step 3, put 0.020 and 0.030 back: at 0 the robot is too sure of its shots.
3. For each axis, take the standard deviation seen per ball and spot, and the logged `sigmaLat` or `sigmaVert`. The
   extra spread is sqrt(seen^2 - logged^2), or 0 if that is negative. Enter the largest of the six.

**Wheel wear.** The first calibration is separate for each piece. Later, when shots fall short, run
[QB Shot Practice](SHOT-PRACTICE.md) with one piece: it corrects `ETA0_POLLEN` and `ETA0_NECTAR` alike, because it is one
wheel. Fit new wheels when the ratio is under 75% of the new wheels' value and the robot refuses shots with `WHEEL_LIMIT`.
If the ratio is still good, `WHEEL_LIMIT` means a weak battery or a wrong value, not worn wheels. The simulator assumes 1%
lost per 20 shots: 75% comes after about 500 shots, and the far spots run out of wheel speed after about 840 (estimates:
log the shots per set and the ratio to replace them).

After changing drag or lift, run `.\gradlew.bat buildShotSurface` and commit the new `shot-*.bin`.

The FLOWER lob stays off (`lobBenchPassed = false` in `ShotParams`) until the top ring depth is measured and 16 of 20 docked lobs on
a real FLOWER go in. Rerun this after any change to the shovel, dock stop, or hood stop.

## 3. Field measurements

`data/field.json` holds game-manual values. Keys flagged `measure` still use a default; the INIT health report lists
them. Frame: origin at the red alliance wall and audience wall corner, on the tile top; +x toward blue, +y away from the
audience, +z up. Millimeters (angles in degrees). Measure each three times with a tape, calipers, plumb bob, and angle
gauge.

| Keys | What to measure |
|---|---|
| `field.size`, `field.railInset`, `field.wallTop`, `field.tilePitch` | Wall inside faces both ways; bottom rail stick-out; wall height; tile spacing |
| `flower.axisFromWall`, `flower.redWallAxis`, `flower.audienceAxis` | FLOWER opening center from the walls |
| `flower.bracketAlongWall`, `flower.basePlateTop`, `flower.ringUnderside`, `flower.topRingDepth` | Bracket length along the wall; ring heights; top ring inner wall depth |
| `hive.redCenterX`, `hive.blueCenterX`, `hive.legSize` | HIVE centers from the red wall; leg width |
| `hive.aimOut`, `hive.aimZ`, `hive.cellOpeningSide`, `hive.cellOpeningTilt` | Up CELL opening center, side edge height, plane angle (both tip states) |
| `hive.tagRowUp`, `hive.tagRowDown`, `hive.tagFaceTilt`, `tag.offsetAlong` | AprilTag positions and tilt (FL-10 gives the positions) |
| `hive.halfSwing` | Half the angle between the two HIVE stops |
| `zone.loadingRed`, `zone.gardenRed` | Outer tape edges from the walls |

To enter one: set `value`, set `source` to `"Team measurement YYYY-MM-DD (what)"`, remove the `measure` flag, put the
spread in `note`, then run `python tools/qbdata/emit.py`.

## 4. FieldLab session (StarterBot)

FieldLab measures the hub and camera and fills `data/fieldlab.json`, which is still empty. It replaces the team app on
the StarterBot hub, so the session ends only when the team app is restored. Every screen says
`FIELDLAB, NOT FOR MATCHES`. X, B, and BACK stop everything. It drives only the wheels.

Start:

1. Build from `FieldLab/`: `.\gradlew.bat --offline :TeamCode:assembleDebug`.
2. Back up the hub: `python tools/fieldlab/hub_snapshot.py backup --out fieldlab-runs/<date>/before`. Note the team
   app's commit and configuration name.
3. `adb install -r FieldLab/TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`. If the signature does not match,
   stop and ask before uninstalling.
4. `adb push FieldLab/robot-config/FieldLab.xml /sdcard/FIRST/FieldLab.xml`, then activate `FieldLab`.

Cards (battery above 12.5 V; most important first):

| OpMode | Where | What you do |
|---|---|---|
| FL-00 Session Info | Anywhere | Run first; check every device is present |
| FL-01 Hub Costs | Blocks | Follow each step on screen (unplug cables when asked); repeat on a second day |
| FL-03 CPU Factor | Anywhere | Wait for "done" |
| FL-02 Loop Histogram | Blocks | Mixes EMPTY, QUIET, BUSY with the Kinetic laptop connected, then QUIET and BUSY without |
| FL-02 First Two Seconds | Blocks | Optional: 20 short runs |
| FL-10 HIVE Tags | Field | 15 robot poses per HIVE tip state, plus tape checks of 2 tags |
| FL-09 Limelight Latency | Field | Parts a and c on blocks; part d on the floor. Do not change Limelight settings |
| FL-16 Pinpoint Facts | Blocks | Follow the screen |
| FL-15 SD Stall | Anywhere | Two 10-minute writes |

FL-10 also needs `FL-10_poses.csv` (`pose,hive,hiveState,dxMm,dyMm,headingDeg`), `FL-10_camera.csv`
(`forwardMm,leftMm,upMm,pitchDeg,rollDeg,yawDeg`), and `FL-10_tape.csv` (`hive,hiveState,id,dxMm,dyMm,zMm`), measured
from the floor point under the pivot, midway between the HIVE side faces.

End (never skip):

1. `python tools/fieldlab/hub_snapshot.py pull-cards --out fieldlab-runs/<date>/cards`
2. `python tools/fieldlab/hub_snapshot.py restore --from fieldlab-runs/<date>/before`
3. Reinstall the team app, activate its configuration, power-cycle, and run the team's robot check.
4. `python tools/fieldlab/hub_snapshot.py check --against fieldlab-runs/<date>/before` must say the snapshot is equal.

Analyze (set `JAVA_HOME` first; dry run, then without `--dry-run`), once per card:

```
python tools/fieldlab/analyze.py --card FL-01 --runs fieldlab-runs/<date>/cards --date <date> --by <initials> --field <label> --dry-run
```

Re-run a card that warns. Raw files in `fieldlab-runs/` are never committed.

## 5. Open items in the software

- AUTO has no way to re-mark the right corner pocket empty after collecting, so a later FLOWER pull is refused.
- The moving-shot sim grid does not meet its pass mark.
- Some match sim tests are skipped with `@Ignore`; each gives its reason.
- The values match the final CAD (2026-12-20). `cad_approved` in `data/decisions.json` stays false until every
  match-critical value is measured on the robot.
