# M0 PKG-CONFIG handoffs

BASE: `c31c107da6c40fb896b7e11868ebb0756bb9e5ee` (`git stash create` on main after `git add -A`, 2026-12-14).
Worktree: `code/.worktrees/m0-config` (detached). Nothing committed; everything is staged (`git add -A`), so INTEGRATE
can take `git diff --cached --binary c31c107da6c40fb896b7e11868ebb0756bb9e5ee`. M0-PLAN.md 6 names this file
`docs/m0/handoffs-config.md`; the workflow task named it `handoffs-m0-config.md`, which is used here.

## What is here

- `tools/qbdata/`: `extract.py` (static snapshot mode), `emit.py`, `schema.py`, `manifest.py` (204 records),
  `devices.py` (35 port rows), `posemath.py`, `derive.py`, `safe_eval.py`, `common.py`, `check_field.py`,
  `stale.json`, `stamps.json`, and 9 test files (59 tests).
- `tools/guards/`: `check_public.py`, `check_authors.py`, `pre-push`, and 2 test files (15 tests). `tools/setup-repo`.
- `data/`: `queen-bee.json` (written by extract), `carried.json` (140 witnessed values and `clearance_interim`),
  `decisions.json`, `measured.json` (empty), `field.json` (37 numbers), `fieldlab.json` (empty).
- Generated: `config/generated/{QbConfig, Ports, ClearanceMap, FieldConfig}.java`, the test fixture `GoldenPoses.java`,
  `QueenBee/robot-config/QueenBee.xml`, `docs/HARDWARE.md`, `docs/config-report.md`. Hand-written:
  `config/RobotGeometry.java` and `game/FieldFrames.java`.
- JUnit in `config/generated/`: `QbConfigInvariantsTest` (17, 1 skipped: I14 mass waits for the approval),
  `PortsTest` (16), `ConfigMetaTest` (5), `ClearanceMapTest` (6), `ShotGeometryTest` (5), `GoldenPosesTest` (2),
  `FramesKnownAnswerTest` (10). 61 tests in all.
- Removed: `QueenBee/docs/ports.md` (replaced by `docs/HARDWARE.md`, as M0-PLAN.md 6 assigns).
- Shovel: `QbConfig.Shovel.FLOWER_ONLY = true` (decision `shovel-v2`: the shovel is used at a FLOWER only, never as a
  floor scoop). Every other shovel value is a v1 placeholder marked [WAIT SHOVEL-SPEC-v2]. Tests check FLOWER_ONLY, that
  `ClearanceMap.Shovel` has no floor pose, and that emit refuses `flowerOnly = false`.

## Results (2026-12-14)

- `python -m unittest discover -s tools/qbdata -p "test_*.py"`: 59 tests, OK. `tools/guards`: 15 tests, OK.
- `python tools/qbdata/extract.py --verify`: exit 0. `python tools/qbdata/emit.py --check`: exit 0.
- `python tools/guards/check_public.py`: 3 findings, where M0-PLAN.md 4.7 expects 1. The expected one is
  `QueenBee/README.md:46` (a local user path). The other two are BASE files over 5 MB (see the handoffs).
- `python tools/guards/check_authors.py --report`: exit 0 (report only).
- Gradle `:TeamCode:assembleDebug`: OK. `:TeamCode:testDebugUnitTest`: 260 tests, 2 failed, 2 skipped. The two
  failures are the expected `queenbee.config.PortDocsTest.portsDocMatchesTheCode` and
  `robotConfigurationMatchesTheCode`.
- `config.generated.*` alone: 61 tests, all pass (1 skipped).

## Handoffs

- `QueenBee/README.md` needs the local user path on line 46 removed, because `check_public.py` flags it. RELAYOUT
  rewrites this file.
- The endgame FLOWER planner's scenario table (22.9 MB) and capacity results (8.5 MB) need to move out of the tracked tree, be shrunk, or get an exception the user approves, because
  `check_public.py` fails any file over 5 MB. They came into BASE from the design work, not from this package, and
  `docs/design/` is not edited after the Docs phase. (2026-12-14: the whole planner is kept off the public repo.)
- `TC/test/java/T/queenbee/config/PortDocsTest.java` needs deleting (RELAYOUT), because its two file checks fail
  against the generated XML and the removed `docs/ports.md`. Its 13 intents now live in `PortsTest`, the emit C5 check,
  and `test_devices.py`.
- Moved code that uses `queenbee.config.HardwareNames` (RELAYOUT, INTEGRATE) needs to switch to
  `config.generated.Ports` constants, because `HardwareNames`, `Port`, `PortDocs`, and `ModuleWiring` are deleted.
  The names match, except that the CAD's `flowerSwing` and `flowerSwingFeedback` are now `Ports.SHOVEL` and
  `Ports.SHOVEL_FEEDBACK`, and the FLOWER bolt names are retired.
- Code that reads geometry from `QueenBeeConstants` (RELAYOUT, M1) needs to read `QbConfig`, `RobotGeometry`, and
  `FieldFrames` instead, because CONFIG-GEN.md 16 step 3 replaces the draft geometry.
- `.github/workflows/ci.yml` (INTEGRATE) needs these guard-job steps:
  - `python tools/guards/check_public.py`
  - `python tools/guards/check_authors.py --report`
  - `python -m unittest discover -s tools/qbdata -p "test_*.py"`
  - `python -m unittest discover -s tools/guards -p "test_*.py"`
  - `python tools/qbdata/emit.py --check`

  PKG-CONFIG provides only the scripts. `test_extract.SnapshotTest` skips itself when the CAD tree is absent.
- The CAD workflow needs `cad/out/code_export.json` (CONFIG-GEN.md 15.2), because `limelight.lens` uses its carried
  fallback (WARN) and `ClearanceMap` uses the interim rules CI-1 to CI-3.
- The CAD wiring needs a stable snapshot that holds each cable's hub end (for example a JSON of the wiring tables),
  because in M0 every hub port is carried in `devices.py` and flagged VERIFY. The snapshot
  `queen_bee_wiring_parts.json` lists cables and their runs, not hub ends.
- The CAD needs to rename its `flowerSwing` disconnect and leads to `shovel`, `shovelFeedback`, and `QB-SHOVEL`,
  because the code names follow decision 11 (CONFIG-GEN.md 17 item 11) and `stale.json` refuses `flowerSwing` values.
- The CAD needs the v2 shovel (SHOVEL-SPEC-v2 does not exist yet), because these are v1 placeholders marked
  [WAIT SHOVEL-SPEC-v2]:
  - every `shovel.*` value
  - the `SHOVEL_POSITIONS` stamp
  - the `ClearanceMap` shovel poses (STOW, INSERT, DRAIN) and the interim rules
  - the `shovel` and `shovelFeedback` ports and the actuator
  - `size.playLength` (536.2 mm, from the v1 `shovel_insert` R105 entry)
- The M1 code for INIT, start pose, and localization needs the AUTO-SPIN.md 6.1 items, because they sit outside this
  package:
  - `GyroStillCheck`
  - `PinpointSetup` with a read-back and CRC on firmware 3 or later
  - `OdometryHealth` and `PoseGuard`
  - `HeadingCrossCheck` against the hub IMU
  - Pedro `resetMode` set to NONE
  - a START sequence that re-sends the start pose until a READY reading shows it
  - `SpinWatchdog`
  - NaN sanitizing
  - a per-loop AUTO trace

  Applied here: `PortsTest` asserts that the Pinpoint is alone on Control Hub I2C bus 3 (the IMU is on bus 0), and that
  the four drive motors and the Pinpoint are on the Control Hub (AUTO-SPIN.md 6.2).
- The CAD wiring (or the user) needs to decide whether `W-CAM-USB` stays on the Control Hub USB 2.0 port. AUTO-SPIN.md
  6.2 suggests moving it to USB 3.0 through a hub, or dropping the webcam. `Ports` keeps it on CH USB 2 [VERIFY].
- `TuningCeilingsTest` and `TunedAgainstTest` (CONFIG-GEN.md 16, part of "M0 is done") need an owner, because
  `QbTuning` and `@TunedAgainst` are not PKG-CONFIG files. The stamps they compare against are in
  `QbConfig.Meta.STAMP_*`.
- The Kinetic robot block (`kinetic.project.json`) and the POIs in `robot3d.json` are not written, because
  CONFIG-GEN.md 16 step 6 puts them in M6 and M8.

## Design gaps (found while building)

- M0 reads snapshots only. `cad/assemblies/*.py` is being edited by other runs and is not read, so there are no `ast`
  or variant reads.
  - Values the snapshots do not hold are carried, with regex witnesses checked against `code/docs/design/CONFIG-GEN.md`
    or `review/design-review-2026-12/DESIGN-REVIEW.md` (C4).
  - The manifest has 204 records, not about 260. The C7 variant check is a WARN until `cad/assemblies` is a stable
    input.
  - `extract.py --cad` is not built.
- `Ports.COUNT` is 35 rows (every lead, including encoder leads and the S2 emitter power), not the design's "31 [est]".
  The CAD already dropped `W-SPM-IN6` and `W-BOLT-FB`, so those rows were removed rather than kept as retired.
- The start box is 452.2 x 452.0 x 455.2 mm (front extent 226.2), not 452.0 mm square. It still fits the 455.2 mm
  limit.
- `ClearanceMap`'s 10 mm lift step cannot hold the 2 mm interim rule. Snap distances (lift 2 mm, turret 0.5 deg, hood
  0.5 deg) were added: a value within a snap distance counts as on the grid point, and anything else needs every
  neighboring grid point to be allowed (fails closed).
- `config-report.md` has no "what changed" section, because the generated files must be byte-stable. `extract.py`
  prints the diff when it runs instead.
- Decision `QB_M09` is `separate` (the CAD and the user, 2026-12-11), while CONFIG-GEN.md says `merged` (N8).
- The total mass is 22.0 kg, over the 20.0 kg cap. I14 is APPROVAL level: the JUnit test skips it and emit WARNs
  until `cad_approved` is true.
- `check_public.py` assumes the one allowed robot model path is `*assets/kinetic/robot/*.glb` (KINETIC-PLAN.md 21),
  with a 20 MB limit. A Kinetic request "names the team" when the `## Gaps` section of
  `docs/design/kinetic-requests.md` mentions 38063 or Queen Bee.
- The Python code uses the standard library only. It was run on 3.14.6 here; it has not been run on 3.12.

## [VERIFY]

- Every hub port (carried, flagged VERIFY) against the CAD wiring hub ends; Expansion Hub address 2; the hub IMU chip
  (`ControlHubImuBHI260AP`).
- Motor, servo, encoder, and pod directions: conventional defaults until Robot Check measures them.
- `turret.encoderCountsPerRev` 8192 (written for the V1 Through Bore; check the V2 datasheet and run a turn test).
- `lift.softLow` and `lift.softHigh`: CONFLICT. The interim 2 and 148 mm stand until the user answers CG2.
- The odometry pod offsets: CHANGING (R19 b moves the pods).
- The S2 emitter port (R16 a) and the roller gear (16T in the CAD against 18T in decision S3).
- The Limelight lens lateral offset: 100 mm in the code (decision 8b) against 95.0 mm in the CAD (C13 note).
- The release model z at hood 80 is 410.54 mm; the concept says 425 mm. That is 14.5 mm, under the 25 mm WARN.
- All hardware values stay unverified until the user approves the CAD (`QbConfig.Meta.CAD_APPROVED = false`,
  116 placeholders listed in `docs/config-report.md`).
