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
| N7 | PORT-MAP.md 15 (M0 row) vs ARCHITECTURE.md 22 | PORT-MAP's M0 row also ports StarterBot classes (merged `Angles`, `Pose2`, new `Vec2`, `ConvexPolygon`, `Rect2`, `Side`, `TileGrid`, `Wall`, `Sweep`, `Issue`, `FieldGeometry`, `ConfigCheck`) | Deferred to the start of M1; M0 keeps `@PortedFrom` and `PortMapTest` for the skeleton rows only. Decision A1 (ported code allowed in the private repo) is accepted, so nothing blocks M1 | The P8 merges make `Pose2` mutable and SI, which changes every kept consumer and its tests; that cannot be done while M0's gate is "kept tests green in their new packages" |
| N8 | CONFIG-GEN.md 5.4, 6.1, 6.3 | CAD variant `QB_M09 = merged` | `decisions.json` `variants.QB_M09 = "separate"` | The CAD now says `M09 = os.environ.get("QB_M09", "separate")` with the comment "USER DECISION 2026-12-11: (b) skirt L stays its own blue PETG-CF part"; with `merged` in decisions, check C7 would mark it CONFLICT |
| N9 | TEST-PLAN.md 4.1 `bannedCalls`; PORT-MAP.md P2 | Pure packages may not call `Math.sin` and the like, and `localization`, `shot`, `superstructure` may not use `In`/`Deg` unit names | Moved skeleton code switches `Math.*` trig to `StrictMath.*` in M0 (mechanical; about 100 calls in 13 classes). The unit-name rule exempts classes annotated `@PortedFrom("skeleton:...")` until they are adapted to SI | `StrictMath` is a safe one-for-one swap; converting units would change the kept tests |
| N10 | TEST-PLAN.md 10.2 | The local-path guard pattern is `C:\Users\`, `C:/Users/`, `/Users/<name>`, `/home/<name>`; TEST-PLAN.md itself contains that pattern table | `check_public.py` requires a user-name character after the `Users` or `home` folder (`[Cc]:[\\/]Users[\\/][A-Za-z0-9._-]`, `/Users/[A-Za-z]`, `/home/[a-z]`) | Otherwise the design file would fail the guard, and the design is not edited in M0 |
| N11 | ARCHITECTURE.md 3, KINETIC-PLAN.md 3.4; the user's rule "never put the user's name or email in code" | `code/LICENSE` (MIT) and `KINETIC-LICENSE.md` need copyright lines; Kinetic's own LICENSE names a person | `code/LICENSE`: "Copyright (c) 2026 FTC Team 38063". `KINETIC-LICENSE.md`: names the license and points at the LICENSE file of the Kinetic-Dashboard repo at the pinned commit, without copying the name | **Open for the user:** MIT asks for the copyright notice to travel with copies; whether to copy Kinetic's notice into this repo is the user's call |
| N12 | KINETIC-PLAN.md 3.3 | `KineticApiSurfaceTest` and `GapRegistryTest` guard the copy in CI | Both wait for M1 | M0 has no Kinetic call sites beyond `KineticSetup` and the shells, and no gap adapters |
| N13 | M0 task text, INTEGRATION.md 1.4 | "template item/tpl 448b08c" | Build files come from Kinetic-FTC-Template `23035b4` (the TPL HEAD INTEGRATION.md names). `448b08c` is the Kinetic-Dashboard `item/tpl` commit, already inside the pin `7128e3c`. Template `main` is now `ac45d04`; its build files equal `23035b4`'s | Checked with `git ls-tree` and `git diff --stat` on the template (read only) |
| N14 | ARCHITECTURE.md 20 | Classes whose fate is REPLACE but whose skeleton tests are kept (`AimSolver`, `ShotSelector`, `Mode`, `ModeSelector`, `Controls`, `RobotSnapshot`, `TelemetrySink`) | They move with `@PortedFrom(retireIn = "M<n>")` and go when their replacement lands | `LimelightTrackerTest` uses `AimSolver`, `SoftLimitsTest` uses `ShotSelector`, `SnapshotPublisher` uses the two telemetry classes |
| N15 | TEST-PLAN.md 4.21 | "a measured check table stays as a solver fixture" (from `ShotTable`) | No fixture is made from the skeleton's `ShotTable` | Its rows are design estimates, not measurements; `CheckTable` (M4) takes real measured shots |
| N16 | M0-PLAN.md 1.2 (BASE) | Only `QueenBee/.gitattributes` gets the template's LF rule | BASE also adds a root `code/.gitattributes` (`* text=auto eol=lf`, CRLF for `*.bat`/`*.cmd`, a binary list) | `core.autocrlf=true` on this laptop: without it, files outside `QueenBee/` (`docs/HARDWARE.md`, `data/*.json`, `tools/**`) check out as CRLF in a new worktree, so `emit.py --check` and the guards would see different bytes than CI. Every file in the index is already LF, so no stored content changes |
| N17 | M0-PLAN.md 1.2 | "Take the template's bytes" for `doc/legal/**` | Kept the skeleton's `doc/legal/**` as it is | The template at `23035b4` has no `doc/` folder |
| N18 | M0-PLAN.md 1.2 | Take the template's `.gitattributes` | Taken as is; the skeleton's `robot-config/*.xml -text` line is dropped | The XML is generated by `emit.py` from M0 on (LF, byte-stable), so the "keep the Robot Controller's bytes" rule no longer applies; it is plain LF text now |
| N19 | M0-PLAN.md 1.2 | The template's root files | Not copied: `LICENSE-TEMPLATE` (the template's MIT notice names a person; N11 applies) and `.github/workflows/build.yml` (CI is the root `ci.yml`, INTEGRATE) | Same reasons as N11 and plan 1.2 |
| N20 | INTEGRATION.md 2.4 step 2 | `cp -r "$SCRATCH/robot/src/com/kinetic" TeamCode/src/main/java/com/kinetic` | Ran `mkdir -p TeamCode/src/main/java/com` first | In a project that has never had the library, `TeamCode/src/main/java/com` does not exist and the `cp -r` fails ("cannot create directory"). Worth a one-line note to the Kinetic session for its guide |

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
- `docs/design/endgame-flower/` is untracked output of the design workflow; it is not part of the BASE commit.

## Handoffs to INTEGRATE

INTEGRATE folds in `docs/m0/handoffs-relayout.md` and `docs/m0/handoffs-config.md` here (each package writes only
its own file, one line per item: `<file> needs <change> because <reason>`).

## Value changes from aliasing (INTEGRATE fills this in)

## Geometry not yet in the manifest (INTEGRATE fills this in)

## Results (INTEGRATE fills this in)
