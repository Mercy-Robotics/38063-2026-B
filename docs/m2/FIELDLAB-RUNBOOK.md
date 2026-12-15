# FieldLab runbook: measuring the hub, the field, and the camera with the StarterBot

This is the procedure the team follows at the shop, on the full field, with the StarterBot. It fills
`data/fieldlab.json`: the hub's transaction costs, the CPU speed factor, the loop-period histogram, the Limelight's
latency, the HIVE tag positions in each tilt state, the storage stall times, and a set of Pinpoint facts. Queen Bee's
simulator and timing tests use these numbers in place of the estimates they use today.

Status: written with the M2 plan ([M2-PLAN.md](M2-PLAN.md)) and checked against the built FieldLab app and tools at the
M2 integration ([M2-REPORT.md](M2-REPORT.md)). The OpMode names, file names, and commands below are the ones M2 built.
If a screen or a command differs from this page when you run it, stop and tell the coding session.

## 0. Ground rules (read before every session)

- **Never on a competition day, and never the day before an event.** The user approves each session.
- FieldLab **replaces the team's Robot Controller app** on the StarterBot's Control Hub for the session. The session
  is not over until the team app is back, the team's configuration is active, the team's "00 Robot Check" passes,
  and the snapshot check says the Kinetic files are exactly as they were (section 6).
- **The user is present for anything that moves.** Wheels are off the floor (on blocks) unless the step says floor.
- Every FieldLab screen says **FIELDLAB, NOT FOR MATCHES**. If you do not see it, you are in the wrong app.
- **Stopping:** A confirms. **X, B, and BACK on either gamepad (1 or 2) always stop** with all power at zero, and so
  does any button a step does not list, on either gamepad. The Driver Station's own stop button works too.
- FieldLab's Driver Station list holds only the **FL-xx** cards: Kinetic's own test OpModes (its "Kinetic" group) are
  left out of the FieldLab app on purpose. If you ever see a Kinetic-group OpMode while FieldLab is installed, do not
  run it; tell the coding session.
- FieldLab never drives a StarterBot mechanism (intake, flywheel, feeder, gate). It drives only the wheels, and only
  where a step says so, at 0.6 power or less (0.4 for the Limelight turning step).
- FieldLab stops the wheels if the Pinpoint heading and the hub IMU heading disagree, if the Pinpoint returns a bad
  reading, if the hub IMU stops answering, or, on the floor, if the wheels push at 0.3 power or more for 0.75 s
  without the robot turning (the stall stop). If that happens, write down what the screen says and carry on with the next step.
- Write **initials only** (2 or 3 capital letters) anywhere a name is asked. No names or email addresses go into any
  file.
- Raw files stay on the laptop in `code/fieldlab-runs/` (not committed). Only the analyzed numbers go into the repo.

## 1. What to bring and prepare (the day before)

**People:** one operator at the Driver Station, one helper (two for the field session), the user.

**Equipment:**
- The StarterBot with a full battery (and a spare), its Driver Station, and blocks that lift all four wheels.
- The laptop with this repo, JDK 17, Python 3, and `adb` on the PATH; a USB-C data cable for the Control Hub.
- Steel tape measure (1 mm marks), a 4 ft straightedge or level, a carpenter's square, a plumb bob, painter's tape, a
  marker, a phone with an inclinometer app (for the camera pitch), a stopwatch.
- Optional test-bracket sensors, if on hand: a REV 2m distance sensor and a REV Color Sensor V3, each with a cable to a
  free Control Hub I2C bus. Without them FieldLab skips their rows and the sim keeps its estimates for them.
- A few sheets of paper and tape to cover AprilTags (FL-09).

**Build FieldLab** (on the laptop, PowerShell, from `code\FieldLab`):

```powershell
$env:JAVA_HOME = "C:\Program Files\Eclipse Adoptium\jdk-17.0.19.10-hotspot"
.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
```

The APK is `FieldLab\TeamCode\build\outputs\apk\debug\TeamCode-debug.apk`. Write down the repo commit
(`git rev-parse --short HEAD`): every card file records it.

**Print the tape sheet** (section 5.2) and the session log below. Fill one log per session:

| Item | Value |
|---|---|
| Date, field label (for example `shop`), operator and helper initials | |
| StarterBot app: the team repo commit it was built from, and its configuration name (for example `Competition`) | |
| Battery voltage at start and end | |
| Control Hub and Expansion Hub firmware (from FL-00) | |
| Cards run, run numbers, and anything unusual | |

## 2. Session start (FL-00: back up, install, configure)

1. Connect the laptop to the Control Hub (USB-C cable, or the hub's Wi-Fi then `adb connect 192.168.43.1:5555`).
   Check: `adb devices` lists one device.
2. Write the StarterBot app's commit and configuration name into the session log.
3. **Back up** (from `code/`; `<date>` is today, for example `2027-01-03`):

   ```
   python tools/fieldlab/hub_snapshot.py backup --out fieldlab-runs/<date>/before
   ```

   It copies `/sdcard/FIRST/*.xml`, the whole `/sdcard/FIRST/kinetic/` folder, and `/sdcard/FIRST/kinetic.competition`
   (if it exists), with their file times, and records each file's hash and time in `snapshot.json`. Check that the
   command ends with "backup complete" and lists the flag file as present or absent.
4. **Install FieldLab** over the team app:

   ```
   adb install -r FieldLab/TeamCode/build/outputs/apk/debug/TeamCode-debug.apk
   ```

   If it fails with `INSTALL_FAILED_UPDATE_INCOMPATIBLE` (the team app was signed with a different key), stop and ask
   the user. Uninstalling the team app is safe for the files under `/sdcard/FIRST` (they stay, and they are backed up),
   but it is the user's call.
5. **Configuration:** push FieldLab's configuration, then make it active on the Driver Station:

   ```
   adb push FieldLab/robot-config/FieldLab.xml /sdcard/FIRST/FieldLab.xml
   ```

   Driver Station: three-dot menu, Configure Robot, select `FieldLab`, Activate. Never edit the team's configuration.
   If you added bracket sensors, check that `flRev2m` and `flColor` are on the I2C buses you plugged them into
   (edit only the `FieldLab` configuration).
6. Run **FL-00 Session Info** (Read: press INIT, then START). Copy the firmware lines into the session log. Check the
   device list: every StarterBot device `present=true`; bracket sensors as you expect; the Pinpoint status READY; the
   IMU status OK. Fix any cable before going on.

## 3. Session A: the hub, robot on blocks (about 3.5 hours)

Do these in this order. Kinetic laptop **disconnected** unless the step says connected. Battery above 12.5 V at the
start of each card; swap it when it drops below 12.0 V.

### 3.1 FL-01 Hub Costs (about 30 minutes)

1. Robot on blocks. INIT **FL-01 Hub Costs**. Confirm "Robot on blocks? (A to confirm)" with A. This is a Stand-back
   card (the Costs step creeps the wheels): after START, a 3 s countdown; stay clear of the wheels.
2. Step 1, **Costs** (D-pad up and down to pick it, then START). The wheels creep at a very low power for part of it.
   About 3 minutes; do not touch the robot. Each step writes its own file. When a step ends, the screen says "step
   done": D-pad up and down pick the next step and A runs it, in the same OpMode run (no need to stop and INIT again).
3. Step 2, **REV 2m** (only with the bracket sensor). About 2 minutes. If the screen says "SDK path cannot read the
   status register", write that in the session log: it answers decision A14.
4. Step 3, **EH timeout**. All outputs are at zero. When the screen says so, pull the Expansion Hub's RS-485 cable
   at the Control Hub end and press A. When it says "plug it back in", reconnect it and press A. Wait for "EH back".
5. Step 4, **I2C fail**. When asked, unplug the named sensor's cable (the Pinpoint, then the Color V3, then the REV 2m;
   skipped if absent), press A, plug it back in, press A. Wait for the Pinpoint to show READY again before the next one.
6. Step 5, **Flags** (a few seconds).
7. **Repeat FL-01 on a second day** (start of session B is fine). The analyzer compares the two days and warns when a
   cost differs by more than 20%.

### 3.2 FL-03 CPU Factor (about 15 minutes)

Read card: INIT, START, leave it alone until "done". Nothing moves. If a kernel line says **CHECKSUM MISMATCH**, write
it in the session log: the hub did not run the same work as the laptop (the file's `checksums` header records it, and
the analyzer warns).

### 3.3 FL-16 Pinpoint Facts (about 30 minutes)

Robot on blocks; nothing is driven. INIT **FL-16 Pinpoint Facts**, confirm blocks with A, then follow the screen:
1. Steps 1 to 4 are automatic (firmware and CRC, 20 resets and 20 recalibrations, heading after a recalibration, a
   position written while calibrating).
2. Step 5: unplug the Pinpoint's I2C cable for about 2 s when asked, plug it back, press A.
3. Step 6 (Hand, 3 trials): start turning the odometry pods by hand at a steady speed, press A, and keep turning
   through the 3 s countdown to the zero and until the screen says to stop. Then hold the robot still and press A; it
   records the drift for 10 s. This is the one zero taken while moving, on purpose.
4. Step 7: with CRC on, pull the Pinpoint cable and plug it back as fast as you can (about half a second), press A.
5. Step 8: leave the robot completely still for 150 s. (Before step 7 the card recalibrates once the robot is still,
   undoing step 6's deliberate zeros; at the end it writes the Pinpoint's own offsets back over step 5's test values.)

### 3.4 FL-15 SD Stall (about 25 minutes)

Read card. Runs two 10-minute writes (small and large records) to the hub's internal storage. Nothing moves. Do not
pull files while it runs.

### 3.5 FL-02 Loop Histogram (about 60 minutes)

Robot on blocks; the wheels turn slowly in the QUIET and BUSY mixes, so this is a Stand-back card: after A, a 3 s
countdown, and stay clear of the wheels.
1. Connect the Kinetic laptop. Each mix and variant is its own OpMode run: in INIT, D-pad up and down pick the mix and
   left picks **laptop** and right picks **competition** (check the screen); confirm blocks with A, then START. Pick variant **laptop**. Run mix **EMPTY** (2
   minutes), then **QUIET** (10 minutes), then **BUSY** (10 minutes). For BUSY the Limelight must be on and plugged in.
2. Disconnect the Kinetic laptop. Pick variant **competition** and run **QUIET** and **BUSY** again.
3. Optional, about 10 minutes: **FL-02 First Two Seconds**. Repeat 20 times: INIT, wait 5 s, START, wait 3 s, stop.
   The card alternates "warm" and "cold" runs by itself.

## 4. Pull the files (end of each session, before the restore)

```
python tools/fieldlab/hub_snapshot.py pull-cards --out fieldlab-runs/<date>/cards
```

It copies the card files from `/sdcard/FIRST/fieldlab/` (only the files named `FL-xx_<yyyymmdd>_<run>.csv`; anything
else there, such as FL-15's scratch file after a crash, is listed and left for the restore to remove). It also copies
every Kinetic file that is new or changed since the backup into `cards/kinetic-session/` (it finds
`../before/snapshot.json` by itself, or pass `--before <folder>`). Open one file to check it has rows. Then go to section 6 (restore) unless session B follows
the same day.

## 5. Session B: on the field (about 3 hours with two people)

### 5.1 FL-09 Limelight Latency (about 30 minutes)

1. In INIT, **D-pad left and right pick the part** (a, c, or d) and **D-pad up and down pick the Limelight pipeline**:
   the team's AprilTag (36h11) pipeline number [check it in the Limelight's web page first; do not change any
   Limelight setting]. Each part is its own OpMode run: pick it, confirm with A, START.
2. **Parts a and c (on blocks):** put the robot on blocks on the field, about 1.5 m from the red HIVE, facing the raised
   CELL's tags. Run part a (60 s), then part c. For part c the screen asks for 1, 2, then 4 tags in view: cover the
   other tags of that CELL with paper (uncover them when asked) and press A each time; each count runs 60 s.
3. **Part d (floor, user present, 0.4 power):** robot on the floor at the same spot, facing the tags. Picking part d
   asks the floor prompt again ("Floor test, user present?"). The robot first turns briefly to learn its turn
   direction, then turns back and forth about 15 deg each side of the tags (so they stay in the camera's view) at 30,
   60, 90, then 180 deg/s. Stand-back start (3 s countdown). If the screen lists "Rates not reached", write them in
   the session log (the analyzer files those frames under the rate the robot really reached). If it stops with
   "heading disagreement", "hub IMU read failed", or "stall", note it, re-square the robot, and restart part d.

### 5.2 FL-10 HIVE Tags (about 90 minutes for one HIVE)

Measure the **red HIVE in both tilt states** (the code builds the blue one by the half turn). Measure the blue HIVE too
if there is time: the analyzer reports any difference.

**Mark the HIVE origin O.** O is on the floor in the HIVE's pivot plane (the field's center line, where the pivot axis
runs) and midway between the HIVE frame's two side faces: plumb down from each side face onto the center line, mark
both points with tape, and mark O halfway between them. All measurements below are from O along the field's axes:
`dx` toward the blue alliance wall, `dy` away from the audience (so the audience side is negative).

**Measure the camera on the robot** (once): the robot reference point is on the tile, under the middle between the
four wheel centers; mark that middle on top of the robot. Measure the Limelight lens center from it: forward and left
(mm), and **up = the lens height above the tile** (mm). Put the phone flat on the Limelight's front face for the pitch
(deg). Write them into `FL-10_camera.csv`.

**The poses.** In each state, put the robot on the side the raised CELL faces, square to the tiles (sides parallel to
the tile seams; check with the straightedge), facing the HIVE. Use 12 poses: `dy` at 1.0, 1.5, 2.0, and 2.5 m from the
pivot plane, each with `dx` at -0.6, 0, and +0.6 m from O. Number them 1 to 12. Then **3 poses on the other side of the
HIVE, facing the lowered CELL**: `dy` 1.5 m from the pivot plane on that side, `dx` at -0.6, 0, and +0.6 m, numbered 13
to 15 (without them the lowered CELL's tag row cannot be measured, and its `[MEASURE]` default stays). For each
pose:
1. Place the robot, plumb down from the reference point, and measure `dx` and `dy` to the nearest mm. Write them and
   the heading (90 or 270 deg: facing +y or -y) on the tape sheet.
2. On the Driver Station: in INIT, D-pad up and down pick the Limelight pipeline (as in FL-09); START once for the
   whole session. Then D-pad up and down pick the pose number (it also steps to the next pose by itself after each
   one, from 15 back to 1), D-pad left picks the **red** HIVE and right the **blue** one, LB or RB the state (`audUp` = the audience
   CELL is raised, `rearUp` = the rear CELL is raised). Check the screen, press A, and keep everyone out of the
   camera's view until it shows 0 frames left. Write down the tag ids the screen saw. The file is saved again after
   every pose.
3. After all 15, **tape-check 2 tags**: for two tags of the raised CELL, measure the tag center's height above the tile
   (straightedge and level), its `dx` from O, and its `dy` (plumb down to the floor first). Write them into
   `FL-10_tape.csv`.
4. Tip the HIVE by hand to its other state and repeat the 15 poses (the raised CELL is now on the other side).

Type the tape sheet into three files in `fieldlab-runs/<date>/cards/` (columns exactly as shown, one header line):

```
FL-10_poses.csv   pose,hive,hiveState,dxMm,dyMm,headingDeg
FL-10_camera.csv  forwardMm,leftMm,upMm,pitchDeg,rollDeg,yawDeg
FL-10_tape.csv    hive,hiveState,id,dxMm,dyMm,zMm
```

(`rollDeg` and `yawDeg` are 0 unless the camera is visibly turned; the analyzer solves the yaw.) Also take a photo of
each tag sticker with its ids readable: it settles the id order inside each sticker (LOCALIZATION.md, FL-LOC-5).

### 5.3 FL-04 Field geometry (no robot; can run beside session A or B)

Measure the `[MEASURE]` keys of `data/field.json` with the methods in [docs/FIELD-MEASURE.md](../FIELD-MEASURE.md),
two people, each item twice. Those results go into `data/field.json` as that page says, not through FieldLab. Never
copy a number from any official field CAD file.

## 6. Session end: restore the team robot (about 30 minutes; never skip)

1. Pull the files (section 4) if you have not.
2. **Restore** (from `code/`):

   ```
   python tools/fieldlab/hub_snapshot.py restore --from fieldlab-runs/<date>/before
   ```

   Type RESTORE when asked. It refuses (and changes nothing) while a card file on the hub is missing from
   `fieldlab-runs/<date>/cards/`: pull the files first (section 4; pass `--cards <folder>` if you pulled them
   elsewhere). Only if the cards are truly not wanted, `--discard-cards` restores anyway. It puts `/sdcard/FIRST/kinetic/` and the competition flag file back exactly as they were
   (the flag file deleted again if there was none), sets every file time back, and removes `/sdcard/FIRST/fieldlab/`
   and `/sdcard/FIRST/FieldLab.xml`. Never edit `tunables.json` or `server.json` by hand.
3. **Reinstall the StarterBot app** the way the team always deploys it, built from the commit in the session log.
4. Driver Station: Configure Robot, select the team's configuration from the session log, **Activate**.
5. Power-cycle the robot (this also puts the Limelight back on its default pipeline).
6. Run the team's **00 Robot Check** on blocks. It must pass.
7. **Check the snapshot:**

   ```
   python tools/fieldlab/hub_snapshot.py check --against fieldlab-runs/<date>/before
   ```

   It must say "snapshot equal". If it lists a file, run step 2 again, then this check again. If it still differs,
   do not use the robot for a match until the coding session has looked at it.

The session is over only when steps 6 and 7 both pass. Write the result in the session log.

## 7. Analyze and enter the results (on the laptop)

From `code/`, for each card you ran (`<initials>` is the operator's, `<label>` the field label). `analyze.py` finds
JDK 17 only through `JAVA_HOME` (or a JDK 17 `javac` on the PATH), so set it first in the same window, as in section 1:

```powershell
$env:JAVA_HOME = "C:\Program Files\Eclipse Adoptium\jdk-17.0.19.10-hotspot"
```

```
python tools/fieldlab/analyze.py --card FL-01 --runs fieldlab-runs/<date>/cards --date <date> --by <initials> --field <label> --dry-run
python tools/fieldlab/analyze.py --card FL-01 --runs fieldlab-runs/<date>/cards --date <date> --by <initials> --field <label>
```

Do the dry run first and read what it prints: sample counts, p50 and p95 per item, and any warning (a second-day
difference over 20% for FL-01, a kernel spread over 10% or a checksum mismatch for FL-03, a tag more than 10 mm from
its tape check for FL-10, rows lost to a full buffer, a run that ended early). A warning means re-run that card on
another day before you enter it, or ask the coding session. Lines starting `context` are facts the card recorded
beside the numbers (for example FL-01's CH bulk baseline); they are printed, not stored.

| Card | Writes section | Extra files it reads |
|---|---|---|
| FL-01 | `txCostsMs` | both days' files in the folders you pass (`--runs` can be given twice) |
| FL-02 | `loopPeriodMs` | |
| FL-03 | `cpuFactor` | |
| FL-09 | `limelight` | |
| FL-10 | `hiveTags` | `FL-10_poses.csv`, `FL-10_camera.csv`, `FL-10_tape.csv` |
| FL-15 | `sdStall` | |
| FL-16 | `pinpointFacts` | |

Then, from `code/`:

```
python tools/qbdata/emit.py
python tools/guards/check_public.py
python -m unittest discover -s tools/qbdata -p "test_*.py"
```

and from `code\QueenBee` (PowerShell, JDK 17 as in section 1):

```powershell
.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
```

What to expect:
- `emit.py` regenerates the generated files (their headers name the `fieldlab.json` hash). After FL-10, `FieldConfig`
  takes the measured HIVE tag rows, and the count of unmeasured field keys drops by 3.
- The simulator now says "measured costs (FieldLab FL-01 <date>)" instead of "estimated costs", and the CPU budget
  report names the measured factor.
- `LoopPeriodSamplerTest` is now a hard test. If it fails with "stale cost table", the FL-01 costs and the FL-02 loop
  times disagree by more than 20%: re-run FL-01 and FL-02 in one session, and tell the coding session.
- If `check_public.py` flags a number in `data/fieldlab.json`, do not round it away: tell the coding session, which
  allows a real team measurement by its hash with a note.

Hand the changed files (`data/fieldlab.json` and the regenerated files) to whoever commits, with a message such as
`TUNE: FieldLab hub costs and loop histogram (<date>)`. The raw files in `fieldlab-runs/` stay on the laptop; keep
them (the section's `meta.raw` lists their hashes).

## 8. Which cards matter most

If time is short, run them in this order: FL-01 (it decides the loop-time levers and the REV 2m question), FL-03,
FL-02, FL-10, FL-09, FL-16, FL-15. Cards that are not run leave their estimates in place, and every report says so.
