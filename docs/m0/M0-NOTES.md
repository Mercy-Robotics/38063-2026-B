# M0 notes: design gaps, choices, and handoffs

The design in `docs/design/` is not edited during M0 (another workflow is editing it). Where it is wrong, unclear, or
self-contradictory for M0, the choice made and why are recorded here. The design workflow can fold these back in.
`M0-PLAN.md` cites them as N1, N2, and so on.

## Design gaps and the choices made (2026-12-12)

| # | Where | What the design says | Choice for M0 | Why |
|---|---|---|---|---|
| N1 | ARCHITECTURE.md 22 vs CONFIG-GEN.md 16 | ARCH's M0 gate names "generated invariants"; CONFIG-GEN's M0 done list also needs `PortsTest`, `GoldenPosesTest`, `FramesKnownAnswerTest`, `ShotGeometryTest`, `TuningCeilingsTest`, `TunedAgainstTest`, `RobotGeometry`, `FieldFrames` | Take CONFIG-GEN's list, except what CONFIG-GEN itself defers (Kinetic `kinetic.project.json` robot block to M6, POIs to M8, `AssetHashTest` to M4 and M6) and `extract.py --cad` (needs the CAD's CadQuery environment; for stage ends and approval) | CONFIG-GEN is the detail spec for this piece; the extras are cheap once the generator exists |
| N2 | ARCHITECTURE.md 3 vs KINETIC-PLAN.md 3.1 and 3.2 | ARCH puts `kinetic.pin` and `KINETIC-LICENSE.md` at the repo root (`code/`); KINETIC-PLAN puts both in `QueenBee/` | `QueenBee/kinetic.pin`, `QueenBee/KINETIC-LICENSE.md` | KINETIC-PLAN is the later, more detailed text, and INTEGRATION.md 2.5's test reads `../kinetic.pin` from `TeamCode/` |
| N3 | PORT-MAP.md 14.2 and 14.3, TEST-PLAN.md 4.2 and 12, CONFIG-GEN.md 13 | `PortMapTest` names two different tests: the `@PortedFrom` provenance check (PORT-MAP 14.3) and the successor of `PortDocsTest` (TEST-PLAN 4.2); the ports test is also called `GeneratedPortsTest` (PORT-MAP 14.2) and `PortsTest` (CONFIG-GEN 13) | `arch/PortMapTest` = provenance; `config/generated/PortsTest` = the ports test | PORT-MAP owns the "port map" name; CONFIG-GEN's `PortsTest` is the generator's own name. TEST-PLAN 12's M0 row is met by both |
| N4 | ARCHITECTURE.md 3 vs CONFIG-GEN.md 9.1 and TEST-PLAN.md 4.2 | ARCH: emit writes `docs/HARDWARE.md` ("the old ports.md name is not used"); CONFIG-GEN and TEST-PLAN: `docs/ports.md` | `code/docs/HARDWARE.md`; the skeleton's `QueenBee/docs/ports.md` is deleted | ARCH is the plan and states the rename on purpose |
| N5 | TEST-PLAN.md 4.21 vs PORT-MAP.md 14.2 | Different final homes for some skeleton tests (for example `TurretWrapTest` to `math/AnglesTest` vs kept as `TurretWrapTest`; `SoftLimitsTest` to `ClearanceClamp` tests vs kept; `FireControlTest` to `FireMachineTest` vs `FireGateTest`) | In M0 every test moves with its class under its skeleton name (PORT-MAP P5). The final name is chosen when the class is adapted, with PORT-MAP.md 4 as the authority for class homes | Renaming tests before their classes adapt would split the tests from the code they test |
| N6 | README.md 4 and TEST-PLAN.md 12 vs ARCHITECTURE.md 22 | README and TEST-PLAN list `MatchOpModeCompetitionTest` in the M0 gate; ARCH 22 does not; the test as specified needs a counting `KineticPort` (M1) and real match OpModes (M5, M6) | M0 adds `opmodes/QbTeleOp` and `QbAuto` shells and a source-scan form of the test; the counting form replaces it in M1 | Locks the R704 rule (README A13) from day one at little cost |
| N7 | PORT-MAP.md 15 (M0 row) vs ARCHITECTURE.md 22 | PORT-MAP's M0 row also ports StarterBot classes (merged `Angles`, `Pose2`, new `Vec2`, `ConvexPolygon`, `Rect2`, `Side`, `TileGrid`, `Wall`, `Sweep`, `Issue`, `FieldGeometry`, `ConfigCheck`) | Deferred to the start of M1; M0 keeps `@PortedFrom` and `PortMapTest` for the skeleton rows only. Decision A1 (ported code allowed in the repo, and published, 2026-12-14) is accepted, so nothing blocks M1 | The P8 merges make `Pose2` mutable and SI, which changes every kept consumer and its tests; that cannot be done while M0's gate is "kept tests green in their new packages" |
| N8 | CONFIG-GEN.md 5.4, 6.1, 6.3 | CAD variant `QB_M09 = merged` | `decisions.json` `variants.QB_M09 = "separate"` | The CAD now says `M09 = os.environ.get("QB_M09", "separate")` with the comment "USER DECISION 2026-12-11: (b) skirt L stays its own blue PETG-CF part"; with `merged` in decisions, check C7 would mark it CONFLICT |
| N9 | TEST-PLAN.md 4.1 `bannedCalls`; PORT-MAP.md P2 | Pure packages may not call `Math.sin` and the like, and `localization`, `shot`, `superstructure` may not use `In`/`Deg` unit names | Moved skeleton code switches `Math.*` trig to `StrictMath.*` in M0 (mechanical; about 100 calls in 13 classes). The unit-name rule exempts classes annotated `@PortedFrom("skeleton:...")` until they are adapted to SI | `StrictMath` is a safe one-for-one swap; converting units would change the kept tests |
| N10 | TEST-PLAN.md 10.2 | The local-path guard pattern is `C:\Users\`, `C:/Users/`, `/Users/<name>`, `/home/<name>`; TEST-PLAN.md itself contains that pattern table | `check_public.py` requires a user-name character after the `Users` or `home` folder (`[Cc]:[\\/]Users[\\/][A-Za-z0-9._-]`, `/Users/[A-Za-z]`, `/home/[a-z]`) | Otherwise the design file would fail the guard, and the design is not edited in M0 |
| N11 | ARCHITECTURE.md 3, KINETIC-PLAN.md 3.4; the user's rule "never put the user's name or email in code" | `code/LICENSE` (MIT) and `KINETIC-LICENSE.md` need copyright lines; Kinetic's own LICENSE names a person | `code/LICENSE`: "Copyright (c) 2026 FTC Team 38063". `KINETIC-LICENSE.md`: names the license and points at the LICENSE file of the Kinetic-Dashboard repo at the pinned commit, without copying the name | **Decided 2026-12-14: notice copied.** MIT asks for the copyright notice to travel with copies, so Kinetic's notice is in `NOTICE` |
| N12 | KINETIC-PLAN.md 3.3 | `KineticApiSurfaceTest` and `GapRegistryTest` guard the copy in CI | Both wait for M1 | M0 has no Kinetic call sites beyond `KineticSetup` and the shells, and no gap adapters |
| N13 | M0 task text, INTEGRATION.md 1.4 | "template item/tpl 448b08c" | Build files come from Kinetic-FTC-Template `23035b4` (the TPL HEAD INTEGRATION.md names). `448b08c` is the Kinetic-Dashboard `item/tpl` commit, already inside the pin `7128e3c`. Template `main` is now `ac45d04`; its build files equal `23035b4`'s | Checked with `git ls-tree` and `git diff --stat` on the template (read only) |
| N14 | ARCHITECTURE.md 20 | Classes whose fate is REPLACE but whose skeleton tests are kept (`AimSolver`, `ShotSelector`, `Mode`, `ModeSelector`, `Controls`, `RobotSnapshot`, `TelemetrySink`) | They move with `@PortedFrom(retireIn = "M<n>")` and go when their replacement lands | `LimelightTrackerTest` uses `AimSolver`, `SoftLimitsTest` uses `ShotSelector`, `SnapshotPublisher` uses the two telemetry classes |
| N15 | TEST-PLAN.md 4.21 | "a measured check table stays as a solver fixture" (from `ShotTable`) | No fixture is made from the skeleton's `ShotTable` | Its rows are design estimates, not measurements; `CheckTable` (M4) takes real measured shots |
| N16 | M0-PLAN.md 1.2 (BASE) | Only `QueenBee/.gitattributes` gets the template's LF rule | BASE also adds a root `code/.gitattributes` (`* text=auto eol=lf`, CRLF for `*.bat`/`*.cmd`, a binary list) | `core.autocrlf=true` on this laptop: without it, files outside `QueenBee/` (`docs/HARDWARE.md`, `data/*.json`, `tools/**`) check out as CRLF in a new worktree, so `emit.py --check` and the guards would see different bytes than CI. Every file in the index is already LF, so no stored content changes |
| N17 | M0-PLAN.md 1.2 | "Take the template's bytes" for `doc/legal/**` | Kept the skeleton's `doc/legal/**` as it is | The template at `23035b4` has no `doc/` folder |
| N18 | M0-PLAN.md 1.2 | Take the template's `.gitattributes` | Taken as is; the skeleton's `robot-config/*.xml -text` line is dropped | The XML is generated by `emit.py` from M0 on (LF, byte-stable), so the "keep the Robot Controller's bytes" rule no longer applies; it is plain LF text now |
| N19 | M0-PLAN.md 1.2 | The template's root files | Not copied: `LICENSE-TEMPLATE` (the template's MIT notice names a person; N11 applies) and `.github/workflows/build.yml` (CI is the root `ci.yml`, INTEGRATE) | Same reasons as N11 and plan 1.2 |
| N20 | INTEGRATION.md 2.4 step 2 | `cp -r "$SCRATCH/robot/src/com/kinetic" TeamCode/src/main/java/com/kinetic` | Ran `mkdir -p TeamCode/src/main/java/com` first | In a project that has never had the library, `TeamCode/src/main/java/com` does not exist and the `cp -r` fails ("cannot create directory"). Worth a one-line note to the Kinetic session for its guide |
| N21 | M0-PLAN.md 7 (aliases) vs `localization/ContactAnchors` | The skeleton assumed a 452 mm square footprint: `FieldPoints.CONTACT_IN` (half the length) was both the front-on-wall and the side-on-wall distance | `ContactAnchors.redGardenCorner()` and `redLoadingZone()` use the front extent for x and the half width for y, the same distances `anchored()` already used; `ContactAnchorsTest` compares against the station poses (3 asserts, each with a comment naming the alias) | The CAD start box is 452.2 x 452.0 mm with a 226.2 mm front extent, so the old single constant disagreed with `anchored()` by 0.1 to 0.2 mm and three kept tests failed |
| N22 | CONFIG-GEN.md 10.4 (six stamp groups) vs the M0 `QbTuning` | Stamps go on the fields tuned against each group | `VISOR_POSITIONS`: `Visor.CLOSED_POS`, `FLOWER_POS`, `OPEN_POS`. `GATE_PHASE`: `Indexer.GATE_CLOSED_POS`, `GATE_OPEN_POS`. `RELEASE_OFFSETS`: the four `Shooter.SHOT_TABLE*` (they rest on the release model; they retire in M4). `TURRET_ZERO`: `Turret.SOFT_LIMIT_DEG`, `IDLE_LIMIT_DEG`, `SHOT_FORWARD_AT_ZERO_DEG`. `HOOD_MAP` and `SHOVEL_POSITIONS` have no M0 field (no hood servo map yet; no shovel code until SHOVEL-SPEC-v2); `TunedAgainstTest` lists them as waiting and fails once a field is stamped against them without the list being updated | Only groups with an M0 field can be stamped |
| N23 | CONFIG-GEN.md 10.2 (TeleOp caps at or under the ceilings) | The skeleton's caps 0.45 and 0.36 g (accel and brake) | Defaults set to the ceilings, 0.328 g (lift down) and 0.284 g (lift up), ranges 0.05 to the ceiling in 0.002 g steps; `AccelLimiterTest` uses the new values (named constants with a comment), and the `AccelLimiter` braking estimate reads 0.47 s and 0.35 m | The ceiling is the most the user allows; the bench tune (TUNE) may lower it |
| N24 | M0-PLAN.md 7 (lift soft limits 0/146 to 2/148, CONFLICT) | `Lift.DOWN_MM` default 0 and ranges 0 to 146 | `DOWN_MM` 2.0, `UP_MM` 148.0, both ranges 2 to 148 | A default below the soft low would be clamped on every use and fail `TuningCeilingsTest`; follows the interim CONFLICT values until the user answers CG2 |
| N25 | TEST-PLAN.md 10.2 (no tracked file over 5 MB) vs the design work in BASE | The endgame FLOWER planner's scenario table (23.0 MB) and capacity results (9.1 MB) are staged with the design work | Left as they are; `check_public.py` reports both, so `precheck` and the CI guard job stay red until the user decides | `docs/design/` is not edited after the Docs phase, and removing or excepting files is the user's call. **Review fix (2026-12-14):** both were new in the index (not in HEAD), so the recommended option (a) was applied before any commit: `git rm --cached` (the files stay on disk) and two root `.gitignore` lines; their generator scripts and summaries stay tracked. Reversible: `git add -f` them back if the user picks (b) or (c). **2026-12-14 (the user):** the whole endgame FLOWER planner is kept off the public repo |
| N26 | M0-PLAN.md 6 INTEGRATE step 5 (optional `checkConfig` Gradle task) | A `QueenBee/TeamCode/qbconfig.gradle` running `emit.py --check` | Not written | Optional; `tools/precheck` and the CI guard job already run `emit.py --check`, and a Gradle task would make every Android build need Python |
| N27 | INTEGRATE, staging | `git add -A` in the main tree | It also staged another run's new edits to `docs/design/ARCHITECTURE.md` and `LOCALIZATION.md`; their index entries were put back to the BASE blobs (`git restore --staged --source=<BASE>`), and the edits stay in the working tree, unstaged, for the main session | M0 must not change `docs/design/`; that run's notes are its own commit. **Correction (review, 2026-12-14):** "BASE" here is the stash commit `504f5a9`, which holds the uncommitted 2026-12-13 Docs pass. So the index still differs from HEAD in 36 `docs/design/` files (the Docs pass: the endgame FLOWER planner, since kept off the public repo, `tools/s3_pulley.*`, `CHANGES-2026-12-13.md`, and edits to 9 design docs). Those are the Docs pass's output, not M0's, and get their own `DOCS:` commit before the M0 commits. The other run's newer edits (6 files `MM`, plus the untracked `CHANGES-2026-12-14.md`) stay unstaged |
| N28 | Review rules M3 (`TuningCeilingsTest` claim) | `DriveAccel.ENABLED` (true) and `FULL_POWER_SPEED_MPS` 1.6 with a 0.5 m/s floor | `DISABLE_ACCEL_CAP` (false), so the pre-match check lists a saved switch-off in red; `FULL_POWER_SPEED_MPS` default 1.7 and floor 1.7 (the 312 rpm, 104 mm free speed); a new test bounds the effective cap (cap max x free speed / speed min) by each ceiling; the test's claim now names what it does not check (`double[][]` ranges per column, `DISABLE_` flags) | A tune under the real speed let the cap reach about 3 times the ceiling. Err high: 1.7 gives a 6% gentler step than 1.6 until the bench measures the loaded speed (VERIFY) |
| N29 | Review spec M2: CONFIG-GEN.md 9.6 rule CI-1 (shovel out of STOW only at lift 2 mm or under) vs the interim lift soft low and `DOWN_MM` (both 2 mm, CG2) | `data/carried.json` `clearance_interim`: CI-1 at 2 mm, lift grid 10 mm, snap 2 mm | CI-1 at 5 mm (the soft low plus 3 mm [est]), lift grid 5 mm, snap 2 mm; `ClearanceMapTest` checks `DOWN_MM` + 1 mm and soft low + 3 mm | One encoder count is 0.21 mm, so a lift holding at 2 mm would flap the FLOWER shovel interlock that DEC-12's endgame depends on. **Design gap, open for the user with CG2:** CONFIG-GEN.md still says 2 mm (the C4 witness still points at it; `docs/design/` is not edited after the Docs phase) |
| N30 | Review spec m7: `Directions.TURRET_ENCODER` emitted as independent | The turret Through Bore is read through the `frontLeft` motor port | **M1 rule for `TurretIOHardware`:** undo `frontLeft`'s direction (`Directions.FRONT_LEFT`) before applying `TURRET_ENCODER`, or read through a separately configured motor object; a Robot Check case flips `FRONT_LEFT` and expects the same turret sign. The coupling is now in the `Directions` Javadoc and `docs/config-report.md` | The SDK's `setDirection(REVERSE)` also negates `getCurrentPosition()`, and Pedro sets the drive directions when it builds the follower |
| N31 | Review spec M3 and rules m6; M0-PLAN.md 3.1 rule 6 | `ShotTableTest` (7) and `LiftHomingTest` (8) retired | Both restored in the new packages (`shot/`, `superstructure/`), imports only; 166 moved tests now | `ShotTable` stays until M4 (used by `ShotSelector`) and `LiftLogic` keeps its HOMING and FAULT paths (homing after START, never in INIT), so PORT-MAP.md P5 applies: the tests travel with their class and retire with it |
| N32 | Review spec m11; CONFIG-GEN.md 4.7 | Contact poses one extent from the glass | `ContactAnchors.RAIL_INSET_IN` (the rail inset from `FieldConfig.FIELD_RAIL_INSET_M`) is added on each contacted axis in `redGardenCorner()`, `redLoadingZone()`, and `anchored()`; `ContactAnchorsTest` updated and one assert added. `FieldPoints.CONTACT_IN` (only the `near()` window center and a route check) is unchanged | The shield touches the bottom rail, the rail inset (`field.railInset`) inside the wall face at F's origin |
| N33 | Review spec m8 / rules m2 (`pureImports`) | "pure packages import only pure team packages" | Pure packages may import pure and pure* team packages; `io/hardware`, `opmodes`, `kinetic`, `telemetry`, `auto/exec`, and every other impure package are refused | Three kept pure classes (`AimSolver`, `IntakeLogic`, `TurretHoming`; four imports) use pure Java classes in `subsystems` (`TurretWrap`, `VisorHeight`, `TurretController`); `pureStarSeams` keeps `subsystems` free of platform imports except the public Kinetic API, which no imported class uses |
| N34 | Review spec m1 (`RELEASE_OFFSETS`) | The stamp group missed four inputs of the release tables | Added `shooter.floatPollen`, `shooter.floatNectar`, `turret.axis`, `hood.stopLow`; the stamp is now `e3e99a4a` on the four `Shooter.SHOT_TABLE*` | A CAD change to any of them changes `QbConfig.ShotGeometry` and must fail `TunedAgainstTest` |

## Facts found while planning (2026-12-12)

- Skeleton baseline: 195 tests in 25 classes pass offline with JDK 17 (`:TeamCode:testDebugUnitTest`, about 16 s
  warm). Last skeleton code commit: `dbced1d`.
- Pin: `lib/qb-prerelease` is still at `7128e3cba54c4be2fd90ca39cd10251b731a5c1c`; library tree
  `7eaa9c5c1dc5eceef870b631dc9ee16ea4cfb8f6`; 127 `.java` files; `KineticCore.VERSION = "1.8.3"`; `robot/kinetic.gradle`
  blob `fdcb88e` equals the template's `TeamCode/kinetic.gradle`. No email address or local user path in the pinned
  files.
- The skeleton's root build files already equal the template's at `23035b4` (ignoring CR), except
  `build.dependencies.gradle` (Pedro) and `.gitattributes`, `.gitignore`. `FtcRobotController/**` blobs are identical.
- `QueenBee/README.md` (skeleton) holds a local user path on line 46; it is the only guard finding in tracked files.
- `cad/out/code_export.json` does not exist; the shovel is not in the CAD; `render/` holds field models
  (blocklisted, never opened).
- `kinetic.gradle` writes the builder's OS user name and host name into the APK's `kinetic/build.json` (not into the
  repo). Kept as pinned (KINETIC-PLAN.md 3.4 forbids a fork).

## BASE results (2026-12-12)

- Build files: the template's bytes (Kinetic-FTC-Template `23035b4`) for `build.gradle`, `build.common.gradle`,
  `settings.gradle`, `gradle.properties`, `gradlew`, `gradlew.bat`, `gradle/wrapper/*`, `LICENSE`, `libs/ftc.debug.keystore`,
  `FtcRobotController/**`, `.gitattributes`, `TeamCode/libs/.gitkeep`. Their content already equaled the skeleton's;
  only line endings in the working tree changed (CRLF to LF; `gradlew.bat` stays CRLF). `build.dependencies.gradle` is
  the skeleton's (Pedro), LF. `QueenBee/.gitignore` = the skeleton's plus the template's extra lines.
- `TeamCode/build.gradle` = the template's plus the `qb.timing` and `qb.updateGolden` system properties (plan 1.2);
  the skeleton's `queenbee.updatePortDocs` property is gone (`PortDocsTest` defaults it to `false` and still passes;
  `-PupdatePortDocs=true` no longer rewrites anything).
- Root package `org.firstinspires.ftc.teamcode` (namespace already set); application id
  `com.qualcomm.ftcrobotcontroller` (template's `build.common.gradle`), unchanged.
- Kinetic copy: INTEGRATION.md 2.4 steps 1 to 3 from pin `7128e3c` (plus N20), 127 `.java` files (root 26, `adapt` 7,
  `auto` 27, `core` 41, `ftc` 11, `tuning` 15), all LF. The copy's git tree, computed with a scratch index under this
  repo's attributes, is `7eaa9c5c1dc5eceef870b631dc9ee16ea4cfb8f6`, equal to `tree=`. `kinetic.gradle` equals blob
  `fdcb88e`. `sha256=06df994718a9e91a0e9d9806bf723e67e21964b7dc8b0fb638c051f5d0005918`.
- `tools/kinetic/pin.py --check` exits 0 (the tree part is skipped until a commit holds the copy).
- `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest`: BUILD SUCCESSFUL (22 s). 199 tests in
  26 classes: the 195 skeleton tests pass, `KineticManifestTest` 3 pass and 1 skipped (`fieldLabPinMatches`, no
  FieldLab until M2). The APK carries `assets/kinetic/build.json` and `source.zip`.
- The old `queenbee/**` files, `QueenBee/README.md`, `docs/ports.md`, and `robot-config/QueenBee.xml` are still CRLF in
  this working tree (LF in git); RELAYOUT and CONFIG replace them.
- The endgame FLOWER planner is untracked output of the design workflow; it is not part of the BASE commit, and it is
  kept off the public repo.

## Handoffs to INTEGRATE

INTEGRATE folds in `docs/m0/handoffs-relayout.md` and `docs/m0/handoffs-config.md` here (each package writes only
its own file, one line per item: `<file> needs <change> because <reason>`).

The packages named their files `handoffs-m0-relayout.md` and `handoffs-m0-config.md` (the workflow task's names). Both
stay in this folder as the packages' own records; every item is folded in below with what INTEGRATE did.

| From | Item | Done in INTEGRATE |
|---|---|---|
| RELAYOUT | Alias the CAD-geometry finals in `QbTuning` to `QbConfig` | Done: 17 aliases (section "Value changes from aliasing") |
| RELAYOUT | `Lift.DOWN_MM` and `UP_MM` ranges and the `UP_MM` default follow the aliased soft limits | Done (N24) |
| RELAYOUT | `DriveAccel` caps above the 0.328 and 0.284 g ceilings; `AccelLimiterTest` hard-codes 0.45 and 0.36 | Done (N23) |
| RELAYOUT | `KineticSetup` needs `setFieldFrame("pedro")` and `setRobotExtents` from `QbConfig.Size.EXTENT_*_M` | Done: inside `once()`, in inches (8.906, 8.898, 8.898, 8.898 in) |
| RELAYOUT | PKG-CONFIG Java must pass the arch rules (`StrictMath`, no hash collections, no clocks, no mutable statics, plain generated imports) | `RobotGeometry` (7 calls) and `FieldFrames` (2 calls) switched from `Math.cos`/`sin` to `StrictMath`; the only failure of the first merged run. `GoldenPosesTest` and `FramesKnownAnswerTest` still pass |
| RELAYOUT | Fold the handoff file into `M0-NOTES.md` | This section |
| RELAYOUT | Design gaps (classes kept with `retireIn`, `RouteCatalog` retireIn, nothing to alias for the mass cap and Y pod offset, the setup hook, geometry kept tunable, `bannedCalls` on pure* packages, Kinetic imports in pure packages, the allowlist, `SourceScan`) | Accepted as written; listed in M0-REPORT.md "Gaps and choices" |
| RELAYOUT | [VERIFY] `ShotTable` has no test until M4 (restore the 7 `ShotTableTest` cases?) | Open for the user |
| RELAYOUT | [VERIFY] Kinetic Write to code on multi-line `double[][]`; how a range applies to array elements | Open (Kinetic session or robot check). `TuningCeilingsTest` checks every table row against the hood stops and the motor free speed |
| RELAYOUT | [VERIFY] `preselectTeleOp = "QB TeleOp"` in step with the TeleOp's name | Open (checked by eye: both say `QB TeleOp`) |
| CONFIG | `QueenBee/README.md` local path | Done by RELAYOUT's rewrite; `check_public.py` no longer flags it |
| CONFIG | Two endgame FLOWER planner files over 5 MB | Closed: the planner is kept off the public repo (N25) |
| CONFIG | Delete `PortDocsTest` | Done by RELAYOUT |
| CONFIG | Code using `HardwareNames` switches to `config.generated.Ports` | Nothing to switch: no moved class reads a device name in M0 (`io/hardware/Devices` takes the name as an argument). M1's IO classes read `Ports` |
| CONFIG | Code reading geometry from `QueenBeeConstants` reads `QbConfig` | Done for every CAD final through the aliases; the skeleton classes adapt to SI in their milestones |
| CONFIG | `ci.yml` guard steps | Done: `.github/workflows/ci.yml` (guard job plus build-test), and `tools/precheck` |
| CONFIG | CAD workflow: `cad/out/code_export.json`, a wiring snapshot with hub ends, the `flowerSwing` to `shovel` rename, the v2 shovel | Open for the CAD workflow (M0-REPORT.md) |
| CONFIG | M1: the AUTO-SPIN.md 6.1 items | Carried to M1 (M0-REPORT.md). M0 code zeroes nothing and sets no start pose |
| CONFIG | The webcam on Control Hub USB 2.0 (AUTO-SPIN.md 6.2) | Open for the user |
| CONFIG | `TuningCeilingsTest` and `TunedAgainstTest` need an owner | Done: both written (7 and 3 tests), with `config/TunedAgainst` |
| CONFIG | Kinetic robot block and POIs | Deferred to M6 and M8 as CONFIG-GEN.md 16 says |

## Value changes from aliasing (INTEGRATE, 2026-12-14)

Every CAD final in `QbTuning` is now a compile-time expression over `QbConfig` (comment `ALIAS of ...`). Same value:
`Robot.WIDTH_MM` 452.0, `Lift.TRAVEL_MM` 150.0, `Turret.AXIS_X_IN` (-100 mm), `AXIS_Y_IN`, `COUNTS_PER_REV` 22,528,
`HARD_LIMIT_DEG` 200, `SOFT_MARGIN_DEG` 10 (hard stop minus the CAD soft limit), `HOME_STOP_DEG` -200 (the CAD ZERO stop
plus the measured offset), `Hood.MIN_DEG` 45, `MAX_DEG` 80, `STOW_DEG` 80. Values that moved (CAD wins):

| Field | Was | Now | Alias | Kept tests changed |
|---|---|---|---|---|
| `Robot.LENGTH_MM` | 452.0 | 452.2 | `QbConfig.Size.START_BOX_LENGTH_M` | none (`RouteCatalog.ON_WALL_IN` and `FieldPoints.CONTACT_IN` move 0.004 in) |
| `Robot.FRONT_EXTENT_MM` | 226.0 | 226.2 | `QbConfig.Size.EXTENT_FRONT_M` | `ContactAnchorsTest`, 3 asserts (N21) |
| `Hood.SOFT_MIN_DEG` | 45.5 | 46.0 | `QbConfig.Hood.SOFT_LOW_DEG` | none (`SoftLimitsTest` reads the field) |
| `Hood.SOFT_MAX_DEG` | 79.5 | 79.0 | `QbConfig.Hood.SOFT_HIGH_DEG` | none |
| `Lift.SOFT_MIN_MM` | 0.0 | 2.0 | `QbConfig.Lift.SOFT_LOW_M` (CONFLICT, CG2) | none (`LiftLogicTest` reads the fields) |
| `Lift.SOFT_MAX_MM` | 146.0 | 148.0 | `QbConfig.Lift.SOFT_HIGH_M` (CONFLICT, CG2) | none |

Tunables changed with them (not aliases; M0-PLAN.md 7.4): `Lift.DOWN_MM` 0 to 2 and `UP_MM` 146 to 148 with ranges 2 to
148 (N24); the four `DriveAccel` caps to the ceilings (N23), with `AccelLimiterTest` updated. The mass cap (17.1 to 20.0
kg) and the Y pod offset (-168 to -195 mm) have no `QbTuning` field to alias: the move removed both as unused, and their
M1 readers use `QbConfig` directly.

## Geometry not yet in the manifest (INTEGRATE, 2026-12-14)

- `Turret.HOME_STOP_OFFSET_DEG` (0.0, VERIFY): the measured TPU preload at the ZERO stop; marked
  `// NOT IN THE MANIFEST: add a record in tools/qbdata/manifest.py` (it belongs in `data/measured.json`).
- `Flower.FAR_STOP_DEG`, `MAX_PRELOAD_DEG`, `PULL_END_DEG`, `STOW_DEG`: retired swing-rake geometry, not in the manifest on
  purpose (invariant I15 bars `flower_tool` values); marked so, and removed when `SoftLimits` and `ContactAnchors` adapt
  to shovel v2 [WAIT SHOVEL-SPEC-v2].
- Kept tunable although they are geometry or one-time measurements (RELAYOUT's choice; M0-PLAN.md 7.4 forbids aliasing a
  tunable): `Wall.*_X_MM`/`*_Y_MM` (the CAD has `QbConfig.WallSensors`), `Vision.CAMERA_*` (`QbConfig.Limelight`,
  `QbConfig.Webcam`), `Lift.TICKS_PER_MM` 4.8 (the CAD derives 4.80625 counts per mm, `QbConfig.Lift.COUNTS_PER_M`),
  `Turret.SHOT_FORWARD_AT_ZERO_DEG`, `Sensors.AXON_VOLTS_FULL`. They move to `QbConfig` or `measured.json` when
  `WallUpdate` and `CameraChain` adapt (M3).
- Servo soft limits (`Visor.VISOR_MIN_POS`/`MAX_POS`, `Indexer.GATE_MIN_POS`/`MAX_POS`, `Flower.BOLT_*`) are servo-map
  values, which CONFIG-GEN.md 10.1 puts in `QbTuning`, not CAD geometry; they stay literals marked VERIFY.

## Results (INTEGRATE, 2026-12-14)

INTEGRATE, 2026-12-14, in the main working tree on top of BASE (`504f5a9`, the same tree as PKG-CONFIG's `c31c107`):
both package diffs applied with `git apply --3way --index` with no conflicts (disjoint files).

- First merged run, before any edit: build OK; 242 tests, 1 failed (`ArchitectureTest.bannedCalls`: 9 `Math.cos`/`sin`
  calls in `RobotGeometry` and `FieldFrames`), 2 skipped.
- After the aliases: 3 `ContactAnchorsTest` failures from the non-square start box (N21), fixed.
- Final: `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` BUILD SUCCESSFUL; 252 tests in 35
  classes, 0 failures, 2 skipped (`KineticManifestTest.fieldLabPinMatches`, no FieldLab until M2;
  `QbConfigInvariantsTest` I14 mass, APPROVAL level until the CAD approval).
- Python (3.14.6; 3.12 not installed here): `tools/qbdata` 59 OK, `tools/guards` 15 OK; `emit.py --check` 8 files match;
  `extract.py --verify` matches (196 values, 35 ports); `pin.py --check` sha256 and committed tree match;
  `check_authors.py --report` passes (report only). `check_public.py`: 2 findings, both the BASE design files over 5 MB
  (N25); no finding in any M0 file.
- `sh tools/precheck`: every step passes except the public-repo guard (N25).
- Mutation checks of the new tests: a cap range above its ceiling fails `TuningCeilingsTest`; a wrong stamp fails
  `TunedAgainstTest` with the re-tune message.

The full report is [`M0-REPORT.md`](M0-REPORT.md).
