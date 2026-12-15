# FieldLab

FieldLab is a separate robot app that measures the facts Queen Bee's code needs from real hardware. It runs on the
StarterBot's hubs, before Queen Bee is built: hub call costs, loop periods, the CPU factor, Limelight latency, HIVE tag
poses, SD write stalls, and Pinpoint behavior. The procedure is `docs/m2/FIELDLAB-RUNBOOK.md`. The design is
`docs/m2/M2-PLAN.md` section 4. The analyzer that turns the card files into `data/fieldlab.json` is `tools/fieldlab/`.

**FieldLab is never used in a match.** Every screen starts with `FIELDLAB, NOT FOR MATCHES`.

## Build and install

It is its own Gradle root. It shares the SDK 12.0 build files with `QueenBee/` and has no `kinetic.gradle`.

```
cd FieldLab
gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
gradlew.bat :TeamCode:installDebug
```

- `local.properties` (the Android SDK path) is copied from `QueenBee/` and never committed.
- The application id is the same as the team app's, so installing FieldLab replaces the team app. After the session,
  reinstall the team app (runbook section 6).
- `libs/ftc.debug.keystore` is the stock public FTC debug key. An install over the team app works only if that app was
  signed with the same key [VERIFY on the first install, G13].

## What is in here

- `TeamCode/src/main/java/org/firstinspires/ftc/fieldlab/`: the cards and their helpers.
- `TeamCode/src/main/java/com/kinetic/`: the pinned Kinetic copy. **Never edit it.**
  - `python tools/kinetic/pin.py --copy-fieldlab` copies it from `QueenBee/` and writes `kinetic.pin`.
  - `python tools/kinetic/pin.py --check` checks it.
  - `FieldLabManifestTest` fails when the copy and the pin differ.
  - FieldLab sets no `Kinetic.tuning` cap on purpose: every card power goes through `FieldLabGuard.clamp`, so Kinetic's
    default cap (0.6) applies only to Kinetic's own test OpModes in this APK, which no card uses
    (`docs/design/KINETIC-PLAN.md` 0.6).
- `../shared/fieldmath` and `../shared/bench` are compiled in through `main.java.srcDirs`. They provide the file
  format (`CardFormat`, `CsvTable`), the key names (`FieldLabKeys`), the kernels, and the transaction mixes. These
  sources are the same ones the laptop tests and the analyzer use.
- `robot-config/FieldLab.xml`: the robot configuration. Push it with
  `adb push FieldLab/robot-config/FieldLab.xml /sdcard/FIRST/FieldLab.xml`, then activate `FieldLab` on the Driver
  Station. Never edit the team's own configuration.
- The build stamps the git commit (`FieldLabBuild.COMMIT`, with `-dirty` for uncommitted changes) into every card
  file's `fieldlab` header.

## The OpModes

All are `@TeleOp`, in group `FieldLab`.

| OpMode | Start | File mode(s) |
|---|---|---|
| FL-00 Session Info | Read | `all` |
| FL-01 Hub Costs | Read, blocks; steps picked with the D-pad | `cost`, `rev2m`, `ehTimeout`, `i2cFail`, `flag` (one file per step) |
| FL-02 Loop Histogram | Stand-back, blocks; mix with D-pad up and down, variant with left and right | `<MIX>/<variant>` |
| FL-02 First Two Seconds | Read; alternates warm and cold by itself | `firstTwoS/warm`, `firstTwoS/cold` |
| FL-03 CPU Factor | Read | `all` (`partial` if stopped) |
| FL-09 Limelight Latency | part a and c: Read, blocks. Part d: Stand-back, floor, clamp 0.4 | `a`, `c`, `d` |
| FL-10 HIVE Tags | Read at each pose | `poses` (saved again after every pose) |
| FL-15 SD Stall | Read | `good/600`, `good/2000` (one file per record size) |
| FL-16 Pinpoint Facts | Read, blocks, Hand steps | `all` (`partial` if stopped) |

Files go to `/sdcard/FIRST/fieldlab/FL-xx_<yyyymmdd>_<run>.csv`. The rows are buffered in memory and written after
the timed part; a full buffer drops rows and says so in the header (`droppedRows`, which the analyzer warns about). The columns are `CardFormat`'s, and so are the row words below (its "row vocabulary" constants):
`FieldLabOpModesTest` fails if a card retypes one as a literal, and `FieldLabRowsTest` (in `shared/fieldmath`) writes
rows the way the cards do and checks what the analyzer makes of them. Conventions the analyzer relies on:

- **FL-01** `section` is `cost`, `rev2mGap`, `ehTimeout`, `i2cFail`, or `flag`, and `kind` is the `txCostsMs` key.
  - `i = -1` with note `absent` marks a missing device (or a step that stopped); it is never a sample.
  - A timed row with a note (`exception <Type>`) is a failed call: counted and left out of the times.
  - EH-timeout rows: `bulk` rows are noted `ok` or `fail` (only the `fail` rows time the timeout), then `setPower`,
    `sideThreadStallsCH` (note `true` or `false`), and `reconnect`. Context rows: `chBaseline` and `chSideProbe` (CH
    bulk times before and during the side-thread probe), and `sideProbeCalls`.
  - I2C-fail notes: `exception <Type>`, `zeros`, `stale`, or `changed`.
  - Flag rows: `bulkCHRef` and `isOverCurrentAfterBulk`. Their `overCurrentBitInBulk` verdict is `true` when the
    `isOverCurrent()` read after a bulk read costs under a quarter of a bulk read [est].
  - The REV 2m register-path verdict is the `flag`/`rev2mNote` row.
- **FL-02** has one row per loop. A run's first row (`loop` 0) has `periodNs` 0: it starts the clock.
  - First Two Seconds rows have `mix = FIRST2S` and `variant = warm|cold`.
  - The header carries `mainCgroup`, `workerCgroup`, `mainPriority`, `workerPriority`, `kineticConnected`,
    `competitionMode`, `missing`, `skippedOps`, and `pollerFrames`.
- **FL-03** has one row per kernel run (`K7grid` included, `ns` for `calls` builds); `bytes` is -1 without an
  allocation meter. The header `checksums` is `ok`, or the ids whose checksum differed from the laptop's pin.
- **FL-09** `part` is `a`, `c1`, `c2`, `c4`, or `d`.
  - There is one row per tag per new frame. A frame with no tag has `id = -1`.
  - `frameKey` is the bits of the result timestamp.
  - `turnDps` is the nominal rate in part d.
  - The header carries `pipeline` and `probeDpsPerPower`.
- **FL-10** has one row per tag per frame, with the camera-space target pose: `camX..camZ` in m, and
  `camRoll..camYaw` in deg.
- **FL-15**: one row per writer pass. `fsyncNs` is 0 when the pass did not sync. The header carries `recordBytes`,
  `offered`, and `dropped`.
- **FL-16**: `step,trial,key,value` with the `pinpointFacts` keys. Extra keys are written beside them:
  - step 2: a time may carry ` noCalibratingSeen`; a zero that never reached READY is `timeout`
  - step 4: `statusAtWrite`
  - step 5: `xOffsetBefore`, `xOffsetAfter`, and so on
  - step 6: `handRateTicksPerS`, `zeroMs`, `headingAtStillDeg`, `driftDegPerS` (the analyzer reports them; it does
    not turn them into `turnDuringZeroDegPerDeg`, see `docs/m2/M2-REPORT.md`)
  - step 7: the answers as counts (`badReadFault`, `zeroPose`), and `reads`
  - step 8: `imuDriftDeg.<s>` (the key the analyzer stores), `pinpointDriftDeg.<s>`, `moved`

## Safety

`FieldLabGuard` applies the TEST-PLAN.md 8.2 rule to every card:

- **Start kinds:** Read, Hand, Stand-back (3 s countdown), and Walk-up (10 s countdown).
- **Confirmation:** "Robot on blocks? (A to confirm)" or "Floor test, user present? (A to confirm)", confirmed with
  A.
- **Stopping:** X, B, or BACK always stops. Any button the card did not declare also stops. A stop latches zero
  power until the OpMode restarts.
- **Power clamp:** 0.6, or 0.4 for FL-09's turning.
- Buttons held at INIT are ignored until they are released, except the stop keys.
- Cards that read the Pinpoint follow the AUTO-SPIN lessons:
  - show the Pinpoint status, firmware, and IMU status in INIT;
  - reject NaN, infinite, and exactly (0, 0, 0) reads (`PinpointReadGuard`);
  - zero only after 1 s still (`StillCheck`). The exception is FL-16 step 6, the one deliberate zero while moving;
  - in FL-09 part d, stop at zero power when the Pinpoint heading and the hub IMU disagree by more than 10 deg [est]
    (`HeadingCheck`).

## [VERIFY] before the first session

- The spare ports in `FieldLab.xml` are free on the StarterBot:
  - `flMotorEhSpare` on EH motor 2
  - `flServoSpare` on CH servo 2
  - `flCrServoSpare` on CH servo 3
- The optional bracket sensors are on hand and on the I2C buses in `FieldLab.xml`, or are left unplugged (they are then
  reported absent):
  - `flColor`, a Color V3, on CH I2C bus 1
  - `flRev2m`, a REV 2m, on CH I2C bus 2
- The `limelight` Ethernet entry matches the camera. If it does not connect, rescan it on the Driver Station.
- The hub IMU orientation in `Devices` (logo up, USB forward) matches how the Control Hub is mounted. It matters only
  for the yaw rate in FL-09 part d.
- The drive motor directions: FieldLab sets all four drive motors FORWARD, so the same power on all four turns the
  robot in place. FL-09 part d probes the turn direction and rate with the IMU before it turns, and stops if the robot
  does not turn.
- The pipeline index of the team's AprilTag (36h11) pipeline. It is picked in INIT, with a default of 0.
- The debug keystore install over the team app (above).
- The step 5 offsets in FL-16 are synthetic test values. The team app writes its own settings at INIT.
