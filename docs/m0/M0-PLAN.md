# M0 plan: re-layout and pin

Status: PLAN, 2026-12-12. Written from `docs/design/` (working copy of 2026-12-12) and a read of the skeleton, the
Kinetic pin, the template, and the CAD. Nothing in this plan is done yet. Design gaps and the choices made for them
are in [`M0-NOTES.md`](M0-NOTES.md) (cited below as N1, N2, and so on).

**M0 (ARCHITECTURE.md 22):** refresh the build from the template, sync `lib/qb-prerelease`, move the skeleton's kept
logic and tests, `extract.py` and `emit.py`, generated `QbConfig` and `Ports`, CI with guards.

**M0 is done when all of these pass** (ARCHITECTURE.md 22, TEST-PLAN.md 12, README.md 4, CONFIG-GEN.md 16):

| Gate | Where it runs | Owner |
|---|---|---|
| The 164 kept skeleton tests green in their new packages (151 moved as they are, 13 from `PortDocsTest` rewritten as `PortsTest`) | `testDebugUnitTest` | RELAYOUT (151), CONFIG (13) |
| `ArchitectureTest` (M0 rule set, section 5.3) | `testDebugUnitTest` | RELAYOUT |
| `KineticManifestTest` (`versionAcknowledged`, `copyMatchesPin`) | `testDebugUnitTest` | BASE |
| `MatchOpModeCompetitionTest` (M0 source-scan form, N6) | `testDebugUnitTest` | RELAYOUT |
| `PortMapTest` (the `@PortedFrom` provenance check, N3) | `testDebugUnitTest` | RELAYOUT |
| `emit.py --check` | CI guard job and `tools/precheck` | CONFIG |
| Generated invariants: `QbConfigInvariantsTest`, plus `PortsTest`, `ConfigMetaTest`, `ClearanceMapTest`, `ShotGeometryTest`, `GoldenPosesTest`, `FramesKnownAnswerTest` | `testDebugUnitTest` | CONFIG |
| `TuningCeilingsTest`, `TunedAgainstTest` (CONFIG-GEN.md 16 asks for them in M0) | `testDebugUnitTest` | INTEGRATE |
| Python tests (`tools/qbdata`, `tools/guards`) | CI guard job | CONFIG |
| The guard job: `check_public.py` (hard), `check_authors.py --report` (report only while private), `emit.py --check`, the Kinetic pin check | CI | CONFIG (scripts), INTEGRATE (workflow) |

Scope choices where the design files disagree on what M0 holds: N1 (CONFIG-GEN.md's longer M0 list is taken, minus
the Kinetic files and `--cad`), N6 (`MatchOpModeCompetitionTest` in a source-scan form), N7 (the StarterBot ports that
PORT-MAP.md 15 puts in M0 move to the start of M1), N12 (`KineticApiSurfaceTest` and `GapRegistryTest` wait for M1).

Baseline checked on 2026-12-12: the skeleton builds offline with JDK 17 and passes 195 tests in 25 classes
(`.\gradlew.bat --offline :TeamCode:testDebugUnitTest`, 16 s warm). The skeleton's last code commit is `dbced1d`;
every deleted class stays readable with `git show dbced1d:QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/queenbee/<path>`.

## 0. Order of work and file ownership

```
BASE (one worker, serial)  ->  PKG-RELAYOUT  \
                               PKG-CONFIG    /  (parallel, disjoint files)  ->  INTEGRATE (one worker, serial)
```

1. **BASE**: template refresh, Kinetic copy and pin, `KineticManifestTest`, repo-level files. Ends green (the old
   `queenbee` tree still builds; 195 + 2 tests pass). The main session commits it.
2. **PKG-RELAYOUT** and **PKG-CONFIG** start from the BASE commit, each in its own git worktree inside `code/`
   (`code/.worktrees/relayout`, `code/.worktrees/config`; BASE adds `.worktrees/` to the root `.gitignore`; copy
   `QueenBee/local.properties` into each worktree). Workers edit only their own files (section 6) and never commit;
   the main session commits each worktree on a branch (`m0-relayout`, `m0-config`) or applies each diff to `main`.
   Because the file sets are disjoint, the two merge without conflicts.
3. **INTEGRATE**: merges both, wires the pieces that need both (aliases from `QbTuning` to `QbConfig`, robot extents,
   ceilings and stamps), adds CI, runs everything, finishes `M0-NOTES.md`.

A file that one package owns is never edited by the other. If a worker finds it needs a file it does not own, or
finds a design gap, it writes one line in its own handoff file (`docs/m0/handoffs-relayout.md` or
`docs/m0/handoffs-config.md`; separate files so the two worktrees never touch the same file) and works around it;
INTEGRATE does the edit and folds both files into `M0-NOTES.md`. `M0-PLAN.md` and `M0-NOTES.md` are not edited by
either package.

Every file written in M0, docs included, holds no email address, no person's name, and no local user path
(`check_public.py` fails the build on them): name the local Kinetic clones as "the local Kinetic-Dashboard clone",
not by path.

## 1. BASE: template refresh, root package, application id

### 1.1 Which template commit

Build files come from the **Kinetic-FTC-Template** repo at **`23035b4`** (the TPL HEAD that `INTEGRATION.md` names;
full hash `23035b4581a8cd6d1c70e1585f78a84bee1062ed`). `448b08c` is not a template commit: it is the Kinetic-Dashboard
`item/tpl` train commit the template's library copy came from, and the pin `7128e3c` already contains it. The template's
current `main` (`ac45d04`) differs from `23035b4` only under `TeamCode/src` (starter assets and tests), so the build
files are the same either way (N13). Read the template with plumbing only, never a checkout:

```sh
TPL="<path of the local Kinetic-FTC-Template clone>"   # read only
git -C "$TPL" show 23035b4:<path> > QueenBee/<path>          # one file
```

### 1.2 Build files: what comes from the template and what stays

Compared on 2026-12-12 (`diff --strip-trailing-cr`): the skeleton's root build files are already the template's,
except where noted.

| File (under `QueenBee/`) | Action | Why |
|---|---|---|
| `build.gradle`, `build.common.gradle`, `settings.gradle`, `gradle.properties`, `gradle/wrapper/*`, `gradlew`, `gradlew.bat`, `FtcRobotController/**`, `libs/ftc.debug.keystore`, `LICENSE` (the FIRST SDK license), `doc/legal/**` | Take the template's bytes (content already equal; this fixes CRLF in the working tree) | Same SDK 12.0, AGP 8.13.2, Gradle 9.1.0, compileSdk 34, Java 8 language level |
| `build.dependencies.gradle` | **Keep the skeleton's** (the template's lines plus the Dairy maven repo and Pedro `revhub:3.0.1`, `tuning:1.0.0`, `ivy:pedro:1.1.1`) | ARCHITECTURE.md 18: Pedro as the skeleton has it; the template has no Pedro |
| `.gitattributes` | **Take the template's** (`* text=auto eol=lf`, CRLF for `*.bat`, binary list) | LF in the working tree, so the Kinetic tree hash and generated files are byte-stable on Windows (`core.autocrlf=true` here) |
| `.gitignore` | Keep the skeleton's and add the template's extra lines (`*.aar`, `*.ap_`, `bin/`, `gen/`, `out/`, `.navigation/`, `.cxx/`, `.externalNativeBuild/`, `*.code-workspace`) | The skeleton's file is the stricter one (CAD, PDFs, AI settings) |
| `TeamCode/build.gradle` | **Take the template's** and add Queen Bee's lines (below) | Template applies `kinetic.gradle` and the `libs/*.jar` test fileTree |
| `TeamCode/libs/.gitkeep` | Add from the template | Test-kit jars drop-in folder |
| `TeamCode/kinetic.gradle` | From the **pin** (`7128e3c:robot/kinetic.gradle`, blob `fdcb88e`), identical to the template's | INTEGRATION.md 2.4 step 2; never forked (KINETIC-PLAN.md 3.4) |
| `TeamCode/src/main/AndroidManifest.xml` | Already the template's; no change | |
| `.github/workflows/build.yml` (template) | Not copied; Queen Bee's `ci.yml` lives at the repo root (section 5) | The git root is `code/`, not `QueenBee/` |
| `QueenBee/README.md` | Rewritten by RELAYOUT (it holds a local user path, which `check_public.py` rejects, and describes the old packages) | |
| `QueenBee/docs/ports.md`, `QueenBee/robot-config/QueenBee.xml` | Left for PKG-CONFIG (it deletes `docs/ports.md` and regenerates the XML) | |

`TeamCode/build.gradle` (template text, plus):

```groovy
android {
    namespace = 'org.firstinspires.ftc.teamcode'
    packagingOptions { jniLibs.useLegacyPackaging true }
    testOptions {
        unitTests.returnDefaultValues = true
        unitTests.all {
            // Timing budgets: strict (laptop), ci (3x margin), report (never fails). TEST-PLAN.md 2.3.
            systemProperty 'qb.timing', project.findProperty('qb.timing') ?: 'strict'
            // Golden files: -PupdateGolden=<name> rewrites one file. TEST-PLAN.md 4.22.
            systemProperty 'qb.updateGolden', project.findProperty('updateGolden') ?: ''
        }
    }
}
```

The skeleton's `queenbee.updatePortDocs` property is dropped (`PortDocsTest` reads it with a default of `false`, so
the old test still passes until RELAYOUT deletes it).

### 1.3 Root package and application id

- **Root package:** `org.firstinspires.ftc.teamcode` (ARCHITECTURE.md 4: the template's root; the skeleton's extra
  `queenbee` level is dropped). The namespace in `TeamCode/build.gradle` is already `org.firstinspires.ftc.teamcode`.
- **Application id:** **`com.qualcomm.ftcrobotcontroller`**, unchanged (ARCHITECTURE.md 20: "The application id stays
  the standard Robot Controller id; Queen Bee's app is never installed on the team hub"). It is set in
  `build.common.gradle`, which stays the template's file. No change.

### 1.4 Repo-level files BASE adds

| File | Content |
|---|---|
| root `.gitignore` | add `.worktrees/` |
| `QueenBee/KINETIC-LICENSE.md` | Kinetic is MIT-licensed; points at `LICENSE` in the Kinetic-Dashboard repo at the pinned commit; no copyright name copied in (N11: the user decides) |
| `code/LICENSE` | MIT for Queen Bee code; copyright line "FTC Team 38063" (N11) |

## 2. BASE: the Kinetic copy, the pin, and `KineticManifestTest`

### 2.1 Copy (INTEGRATION.md 2.4 steps 1 to 3, run inside `code/QueenBee` in Git Bash)

KINETIC-PLAN.md 3.2 item 2: steps 1 to 3 as written, step 4 skipped (Queen Bee's own test and commit replace it), run
inside `QueenBee/` so `TeamCode/...` paths work and `kinetic.pin` lands in `QueenBee/` (N2). The scratch folder is the
session scratchpad, not `/tmp`. Kinetic-Dashboard is read with `git archive` and `git rev-parse` only.

```sh
cd QueenBee                         # from the repo root, code/
KD="<path of the local Kinetic-Dashboard clone>"     # read only (git archive and rev-parse)
PIN=7128e3c
SCRATCH="<scratchpad>/kinetic-$PIN"; rm -rf "$SCRATCH"; mkdir -p "$SCRATCH"
# 1. Export (read-only on KD)
git -C "$KD" archive "$PIN" robot/src/com/kinetic robot/kinetic.gradle | tar -x -C "$SCRATCH"
# 2. Mirror (never overlay)
rm -rf TeamCode/src/main/java/com/kinetic
cp -r "$SCRATCH/robot/src/com/kinetic" TeamCode/src/main/java/com/kinetic
cp "$SCRATCH/robot/kinetic.gradle" TeamCode/kinetic.gradle
grep -q "^[[:space:]]*apply from: .kinetic.gradle." TeamCode/build.gradle || echo "apply from: 'kinetic.gradle'" >> TeamCode/build.gradle
# 3. Record the pin (outside com/kinetic)
TREE=$(git -C "$KD" rev-parse "$PIN:robot/src/com/kinetic")
VER=$(grep -o 'VERSION = "[^"]*"' TeamCode/src/main/java/com/kinetic/core/KineticCore.java | head -1)
printf 'commit=%s\ntree=%s\n%s\n' "$(git -C "$KD" rev-parse "$PIN")" "$TREE" "$VER" > kinetic.pin
# Queen Bee's step (KINETIC-PLAN.md 3.2 item 3): add the sha256= line
python ../tools/kinetic/pin.py --write
```

Expected: 127 files under `com/kinetic` (26 at the root, `adapt` 7, `auto` 27, `core` 41, `ftc` 11, `tuning` 15),
all `.java`. `kinetic.pin`:

```
commit=7128e3cba54c4be2fd90ca39cd10251b731a5c1c
tree=7eaa9c5c1dc5eceef870b631dc9ee16ea4cfb8f6
VERSION = "1.8.3"
sha256=<from pin.py>
```

**Never** use the Kinetic app's Install/Update Kinetic on this repo. Nothing is added inside `com/kinetic`.

### 2.2 `tools/kinetic/pin.py` (BASE, standard library only)

- `--write`: computes the digest exactly as `copyMatchesPin()` does (files under
  `QueenBee/TeamCode/src/main/java/com/kinetic` sorted by relative path with `/`, for each file update with the UTF-8
  path, then the UTF-8 content with every `\r` removed; SHA-256; 64 lowercase hex) and writes or replaces the
  `sha256=` line in `QueenBee/kinetic.pin`.
- `--check`: recomputes and compares with `sha256=`; also, when run inside a git checkout, compares
  `git rev-parse HEAD:QueenBee/TeamCode/src/main/java/com/kinetic` with `tree=` (INTEGRATION.md 2.4 step 5; skipped
  with a note before the first commit). Exit 0 equal, 1 different. CI's guard job runs it.
- FieldLab copying (KINETIC-PLAN.md 3.2 item 3) is a no-op until `FieldLab/` exists (M2).

### 2.3 `KineticManifestTest` (BASE)

`QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/arch/KineticManifestTest.java`, the INTEGRATION.md 2.5
pattern with Queen Bee's class name (TEST-PLAN.md 4.1, KINETIC-PLAN.md 3.3):

- `versionAcknowledged()`: `ACKNOWLEDGED_KINETIC_VERSION = "1.8.3"` equals `com.kinetic.core.KineticCore.VERSION`
  (a test may name `com.kinetic.core`; the `coreInternal` rule covers main code only).
- `copyMatchesPin()`: the digest above over `src/main/java/com/kinetic` (unit tests run with `TeamCode/` as the working
  directory, as the skeleton's `PortDocsTest` already relies on; find the project root by walking up to
  `settings.gradle`) equals `sha256=` in `../kinetic.pin`; the failure message prints the actual digest.
- `pinFileShape()`: `kinetic.pin` has `commit=` (40 hex), `tree=` (40 hex), the `VERSION` line, and `sha256=`.
- `fieldLabPinMatches()`: skipped with `Assume` until `FieldLab/kinetic.pin` exists.

### 2.4 BASE done when

`.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` passes: 195 skeleton tests plus the
`KineticManifestTest` cases; `python tools/kinetic/pin.py --check` passes after the main session's commit. Suggested
commit: `UPDATE: Refresh the build from the Kinetic template and pin Kinetic lib/qb-prerelease 7128e3c`.

## 3. PKG-RELAYOUT: keep, adapt, or replace, class by class

### 3.1 Rules for the move

1. **M0 moves, it does not adapt.** A kept class moves to the package of its new home (PORT-MAP.md 4 is the
   authority for homes) **under its skeleton name**; it is renamed and rewritten in the milestone that adapts it
   (for example `localization/WallRanging` becomes `WallUpdate` in M3). AS IS classes keep their names anyway.
2. **A REPLACE class stays (moved) in M0 only if a kept test or a kept class still uses it**; it goes in the
   milestone that builds its replacement, and that milestone re-homes its test cases. Every other REPLACE or REBUILD
   class is deleted in M0 (readable at `dbced1d`).
3. **Tests travel with their class** (PORT-MAP.md P5) into the mirrored test package, under their skeleton names.
   TEST-PLAN.md 4.21 and PORT-MAP.md 14.2 name the final test homes; those renames happen with the class (N5).
4. **Mechanical edits allowed in moved code:** package and import lines; `QueenBeeConstants` to `QbTuning`;
   `Math.sin cos tan asin acos atan atan2 exp log pow hypot cbrt` to the same `StrictMath` call (the `bannedCalls`
   rule, TEST-PLAN.md 4.1 and 5.3; N9); the one `AimSolver.TURRET_X_IN` and `TURRET_Y_IN` read in `LimelightGeometry`
   to the `QbTuning.Turret` fields that replace them; `@PortedFrom` annotations. No behavior change; if a
   `StrictMath` swap moves an exact-equality assert, change the assert to a named tolerance (1e-12) and list it in
   `docs/m0/handoffs-relayout.md`.
5. **Every moved class gets `@PortedFrom("skeleton:<old path under queenbee/>")`** (PORT-MAP.md P1). A REPLACE class
   kept for its tests uses `@PortedFrom(value = "skeleton:...", retireIn = "M<n>")`.
6. **Retired tests go in their own commit with the reason** (TEST-PLAN.md 4.22: no test is deleted to make a build
   pass): `FlowerToolTest` (16, swing-rake retired), `ShotTableTest` (7, the physics solver replaces the table; the
   skeleton's rows are design estimates, not measurements, so no check fixture is made from them), `LiftHomingTest`
   (8, homing in INIT is not allowed). 195 - 31 = 164 kept.

### 3.2 Class map (main code; 112 classes; all paths under `org/firstinspires/ftc/teamcode/`)

Fate words: AS IS, ADAPT (later), REPLACE, REBUILD, as PORT-MAP.md 4 uses them. "M0 action" is what this package does.

| Skeleton class (`queenbee/...`) | Fate | M0 action and new path | Adapted or replaced in |
|---|---|---|---|
| `config/Button` | AS IS | move `config/Button` | M5 merge with StarterBot (P8) |
| `config/Controls` | REPLACE | move `config/Controls` (kept: `ControlSheet` and `ControlSheetTest` use it) | M5 `Bindings` |
| `config/HardwareNames`, `Port`, `PortDocs` | REPLACE | **delete**; generated `Ports` (PKG-CONFIG) | M0 |
| `config/ModuleWiring` | ADAPT | **delete**; rules 15 and 21 move into `emit.py` (PKG-CONFIG) | M0 |
| `config/QueenBeeConstants` | ADAPT | **becomes `config/QbTuning`** (3.3); geometry aliases to `QbConfig` at INTEGRATE | M0 |
| `hardware/AxonServo`, `Devices`, `Pads` | ADAPT | move `io/hardware/AxonServo`, `Devices`, `Pads` | M1 (`AxonFeedback`, `HardwareParts`, `GamepadIOHardware`) |
| `kinetic/KineticBridge` | REPLACE | **delete** (direct `com.kinetic` calls) | M0 |
| `kinetic/DashboardSetup` | ADAPT | **rewrite as `kinetic/KineticSetup`**: `@OnCreateEventLoop`, `Kinetic.tunables(QbTuning.class)`, never throws (robot extents added at INTEGRATE) | M0, grows in M1 |
| `logic/auto/AutoRoute`, `Step`, `StepKind`, `IntakeSource` | ADAPT | move `auto/routes/*` | M6 (merge, P8) |
| `logic/auto/RouteCatalog` | REPLACE content, keep role | move `auto/routes/RouteCatalog` | M6 `RouteLibrary`, `ReferenceRoutes` |
| `logic/auto/RoutePicker` | ADAPT | move `auto/exec/RoutePicker` | M6 `AutoSelector` |
| `logic/auto/RouteRunner`, `AutoActions` | REPLACE | **delete** (no test uses them) | M6 `TaskExecutor`, `QbCommands` |
| `logic/control/EdgeButton` | AS IS | move `core/EdgeButton` | M1 |
| `logic/control/SoftLimits` | AS IS | move `core/SoftLimits` | M5 |
| `logic/control/LedPattern` | ADAPT | move `subsystems/LedPattern` | M5 |
| `logic/control/Mode`, `ModeSelector` | REPLACE | move `teleop/Mode`, `teleop/ModeSelector`, `retireIn = "M5"` (kept: `ModeSelectorTest`) | M5 `TeleOpMode`, `ModePicker` |
| `logic/drive/AccelLimiter`, `GoToPose`, `MecanumMath` | ADAPT | move `drive/AccelLimiter`, `drive/GoToPose`, `drive/MecanumMath` | M5 `AccelCaps`, `DriveToPose` |
| `logic/drive/OdometryCorrection` | ADAPT | move `localization/OdometryCorrection` | M3 `RangeLayer`, `PoseUncertainty` |
| `logic/field/Alliance` | AS IS | move `game/Alliance` | merge P8 |
| `logic/field/FieldPoints` | ADAPT | move `game/FieldPoints` | M3/M6 `FieldGeometry` |
| `logic/field/ContactAnchors`, `PoseDrift`, `WallRanging` | ADAPT | move `localization/ContactAnchors`, `PoseDrift`, `WallRanging` | M3 (`DriftMeter`, `WallUpdate`) |
| `logic/flower/FlowerTool` | REPLACE (drop) | **delete** (with `FlowerToolTest`) | M5 `ShovelMachine` |
| `logic/game/BallType`, `MatchClock` | AS IS, ADAPT | move `game/BallType`, `game/MatchClock` | M5 |
| `logic/geometry/Angles`, `Point2`, `Pose2` | ADAPT | move `math/Angles`, `math/Point2`, `math/Pose2` | M1 (merge, mutable, SI) |
| `logic/indexer/BallCounter`, `IndexerLogic`, `PassMeter`, `PurgeCheck` | ADAPT | move `superstructure/BallCounter`, `IndexerLogic`, `PassMeter`, `PurgeCheck` | M5 `BallQueue`, `IndexMachine` |
| `logic/intake/IntakeLogic` | ADAPT | move `superstructure/IntakeLogic` | M5 |
| `logic/intake/VisorHeight` | AS IS | move `subsystems/VisorHeight` | M5 (`Intake` enum) |
| `logic/lift/LiftLogic` | ADAPT | move `superstructure/LiftLogic` (its INIT homing code stays until M5; only its test is retired) | M5 `LiftMachine` |
| `logic/sensing/ColorClassifier` | AS IS | move `subsystems/ColorClassifier` | |
| `logic/sensing/HysteresisEdge`, `Median` | AS IS | move `math/HysteresisEdge`, `math/Median` | |
| `logic/shooter/AimSolver` | REPLACE | move `shot/AimSolver`, `retireIn = "M4"` (kept: `LimelightTrackerTest` uses it) | M4 `MovingShotSolver` |
| `logic/shooter/ShotSelector` | REPLACE | move `shot/ShotSelector`, `retireIn = "M4"` (kept: `SoftLimitsTest` uses it) | M4 `ShotSurfaceLoader` |
| `logic/shooter/ShotTable` | REPLACE | **delete** (with `ShotTableTest`); first check that `ShotSelector` does not use it | M4 `CheckTable` |
| `logic/shooter/FlywheelController` | REPLACE | **delete** | M5 Kinetic FLYWHEEL control |
| `logic/shooter/DipDetector` | ADAPT | move `superstructure/DipDetector` | M5 `FireMachine` |
| `logic/shooter/FireControl` | ADAPT | move `shot/FireControl` | M4 `FireGate` |
| `logic/shooter/FlywheelSpeed` | ADAPT | move `subsystems/FlywheelSpeed` | M5 |
| `logic/telemetry/ControlSheet` | ADAPT | move `config/ControlSheet` (next to `Controls`; both become `Bindings`) | M5 |
| `logic/telemetry/Topics` | ADAPT | move `config/Topics` | M1 |
| `logic/telemetry/SnapshotPublisher` | ADAPT | move `telemetry/SnapshotPublisher` | M1 `Publisher` |
| `logic/telemetry/RobotSnapshot`, `TelemetrySink` | REPLACE | move `telemetry/RobotSnapshot`, `telemetry/TelemetrySink`, `retireIn = "M1"` (kept: `SnapshotPublisher` uses them) | M1 `XxxInputs`, `KineticPort` |
| `logic/turret/TurretController` | REPLACE | **delete** | M5 Kinetic TURRET control |
| `logic/turret/TurretWrap` | AS IS | move `subsystems/TurretWrap` | |
| `logic/turret/TurretHoming`, `TurretStallWatch`, `TurretZero` | ADAPT | move `superstructure/TurretHoming`, `TurretStallWatch`, `TurretZero` | M5 `TurretRehome`, `TurretZero` |
| `logic/vision/LimelightGeometry`, `LimelightTracker`, `PoseHistory`, `TagBearingFix` | ADAPT | move `localization/*` | M3 `CameraChain`, `TagUpdate`, `OdomHistory` |
| `logic/vision/TagMap` | ADAPT | move `game/TagMap` | M3 |
| `logic/vision/TagObservation` | ADAPT | move `io/TagObservation` | M1 `LimelightInputs` |
| `subsystems/*Subsystem` (10) | REBUILD | **delete** | M1, M5 |
| `robot/QueenBee` | REBUILD | **delete** | M1 `Robot`, `RobotState` |
| `opmodes/teleop/QueenBeeTeleOp`, `opmodes/auto/QueenBeeAuto`, `opmodes/diagnostics/QueenBeePortCheck` | REBUILD | **delete**; add the two M0 shells (3.4) | M5, M6, M8 |

Before deleting any class, RELAYOUT runs a compile: a deletion that breaks a kept class means rule 2 applies (keep it,
`retireIn`), and the case goes in `docs/m0/handoffs-relayout.md`.

### 3.3 `QueenBeeConstants` becomes `config/QbTuning` (one constants home)

`QueenBeeConstants` (858 lines, 21 nested classes, 283 tunable fields and 64 `static final`) is read by 15 of the 21
kept test classes and most kept logic. RELAYOUT turns it into `config/QbTuning` with the same nested class names and
field names, so the move is a rename for every consumer:

- Every non-final field: `@KineticTunable(label, units, min, max, step, description, whileRunning)` with a range that
  contains its default, a description with a direction word, a `// TUNE`, `// VERIFY`, or `// MEASURE` mark, and
  `whileRunning = false` for limits, servo maps, and `DISABLE_` flags (CONFIG-GEN.md 10.2; one field per line, a plain
  literal on the right, so Kinetic's Write to code can edit it).
- Every `static final` field stays `static final` with a `FINAL` or `VERIFY` mark (PORT-MAP.md P4: FIXED maps to
  "`static final` in `QbTuning`"), **as a literal** in M0. INTEGRATE replaces the CAD-geometry ones with aliases to
  `QbConfig` (section 7).
- `AimSolver.TURRET_X_IN` and `TURRET_Y_IN` move into `QbTuning.Turret` as `static final` (geometry, aliased at
  INTEGRATE); `AimSolver` reads them from there.
- Fields used only by deleted classes (`FlowerTool`, `ShotTable`, `FlywheelController`, `TurretController`,
  `RouteRunner`, the subsystems, `robot/QueenBee`) are removed; the compiler's unused check after the deletions is the
  list. `Flower` constants still read by `SoftLimits` and `ContactAnchors` stay until those adapt.
- Header comment: the one-home rule (hand values here; CAD values in `config/generated/QbConfig`; one-time
  measurements in `data/measured.json`), and the mark legend.

### 3.4 New Java that RELAYOUT writes

| File | What |
|---|---|
| `core/PortedFrom.java` | `@Retention(RUNTIME) @Target(TYPE)` (runtime, so `PortMapTest` can read it): `String value()`, `String retireIn() default ""` (P1) |
| `config/MatchLock.java` | `public static final boolean MATCH_LOCK = false;` and a comment on what it locks (ARCHITECTURE.md 21) |
| `opmodes/QbTeleOp.java`, `opmodes/QbAuto.java` | M0 shells (`@TeleOp`, `@Autonomous`, iterative `OpMode`): `init()` calls `Kinetic.competitionMode(true)` when `MatchLock.MATCH_LOCK` (README A13, R704) and shows "Queen Bee M0: no robot code yet"; `loop()` calls `Kinetic.loop()` last; `QbAuto.stop()` never calls `competitionMode(false)`. Rebuilt in M5 and M6 |
| `kinetic/KineticSetup.java` | from `DashboardSetup` (3.2) |
| `QueenBee/README.md` | short: what the project is, the package tree (ARCHITECTURE.md 4), build and test commands (section 8), link to `docs/design/`; no local paths |

### 3.5 Tests: where each skeleton test class goes

All under `QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/`. Counts are `@Test` methods.

| Skeleton test (`queenbee/...`) | Count | M0 path | Later name (TEST-PLAN.md 4.21, PORT-MAP.md 14.2) |
|---|---|---|---|
| `logic/auto/RouteCatalogTest` | 8 | `auto/routes/RouteCatalogTest` | `RouteLibraryTest`, `ReferenceRoutesTest` (M6) |
| `logic/control/ModeSelectorTest` | 1 | `teleop/ModeSelectorTest` | `ModePickerTest` (M5) |
| `logic/control/SoftLimitsTest` | 5 | `core/SoftLimitsTest` | `SoftLimitsTest` and `ClearanceClamp` cases (M5) |
| `logic/drive/AccelLimiterTest` | 10 | `drive/AccelLimiterTest` | `AccelCapsTest` (M5) |
| `logic/drive/OdometryCorrectionTest` | 3 | `localization/OdometryCorrectionTest` | `RangeLayerTest` (M3) |
| `logic/field/ContactAnchorsTest` | 8 | `localization/ContactAnchorsTest` | same (M3) |
| `logic/field/WallRangingTest` | 12 | `localization/WallRangingTest` | `WallUpdateTest` (M3) |
| `logic/indexer/BallCounterTest` | 13 | `superstructure/BallCounterTest` | `BallQueueTest`, `IndexMachineTest` (M5) |
| `logic/indexer/CountSafetyTest` | 11 | `superstructure/CountSafetyTest` | `G407Test` (M5) |
| `logic/indexer/IndexerLogicTest` | 9 | `superstructure/IndexerLogicTest` | `IndexMachineTest`, `GateCrankTest` (M5) |
| `logic/intake/IntakeLogicTest` | 6 | `superstructure/IntakeLogicTest` | `IndexMachineTest` intake cases (M5) |
| `logic/lift/LiftLogicTest` | 4 | `superstructure/LiftLogicTest` | `LiftMachineTest` (M5) |
| `logic/shooter/FireControlTest` | 6 | `shot/FireControlTest` | `FireGateTest` (M4) |
| `logic/telemetry/ControlSheetTest` | 1 | `config/ControlSheetTest` | `BindingsTest` golden sheet (M5) |
| `logic/telemetry/SnapshotPublisherTest` | 4 | `telemetry/SnapshotPublisherTest` | `PublisherTest` (M1) |
| `logic/turret/TurretHomingTest` | 14 | `superstructure/TurretHomingTest` | `TurretRehomeTest` (M5) |
| `logic/turret/TurretWrapTest` | 7 | `subsystems/TurretWrapTest` | `TurretWrapTest` (kept) |
| `logic/vision/LimelightGeometryTest` | 7 | `localization/LimelightGeometryTest` | `CameraChainTest` (M3) |
| `logic/vision/LimelightTrackerTest` | 13 | `localization/LimelightTrackerTest` | `TagUpdateTest` (M3) |
| `logic/vision/PoseHistoryTest` | 5 | `localization/PoseHistoryTest` | `OdomHistoryTest`, `MechanismHistoryTest` (M3) |
| `logic/vision/TagMapTest` | 4 | `game/TagMapTest` | `TagMapTest` (M3) |
| **Moved, total** | **151** | 21 classes | |
| `config/PortDocsTest` | 13 | **deleted by RELAYOUT; its 13 checks rewritten by PKG-CONFIG** as `config/generated/PortsTest` (Java) plus the `emit.py` rule check (4.6) | |
| `logic/flower/FlowerToolTest`, `logic/shooter/ShotTableTest`, `logic/lift/LiftHomingTest` | 31 | **retired**, own commit with reasons | |

New RELAYOUT tests (all `arch/` unless noted):

| Test | M0 checks |
|---|---|
| `arch/ArchitectureTest` | Section 5.3 rule set |
| `arch/PortMapTest` | Every class with `@PortedFrom("skeleton:<path>")` has a row for `<path>` in `docs/design/PORT-MAP.md` section 4; the row's fate is AS IS or ADAPT, or REPLACE with `retireIn` set; every skeleton row with fate AS IS or ADAPT whose class was not deleted in M0 has an annotated class (section 3's StarterBot rows join when M1 starts the ports, N7). Parse only the section 4 table; a missing file or table fails with a plain message |
| `arch/MatchOpModeCompetitionTest` | M0 source-scan form (N6): `QbAuto.init()` and `QbTeleOp.init()` call `Kinetic.competitionMode(true)` under `MatchLock.MATCH_LOCK`; no `competitionMode(false)` in `QbAuto`; only `QbTeleOp.stop()` may call it. Replaced by the counting-`KineticPort` form in M1 |
| `arch/MatchDefaultsTest` | Championship T2, the source-scan half (TEST-PLAN.md 4.23 puts T2 in M0): every non-final static field in team main code is in `QbTuning` or in the reviewed allowlist `src/test/resources/arch/mutable-statics.txt`; the runtime half comes with the real OpModes (M5) |

### 3.6 PKG-RELAYOUT done when

In its worktree: `assembleDebug` and `testDebugUnitTest` pass; no file remains under `teamcode/queenbee/`; 151 moved
tests plus the new `arch` tests pass; `KineticManifestTest` still passes (the copy is untouched).

## 4. PKG-CONFIG: `extract.py`, `emit.py`, generated Java

### 4.1 Where things live (CONFIG-GEN.md 3 and 9.1; ARCHITECTURE.md 3)

```
code/tools/qbdata/   safe_eval.py, manifest.py, devices.py, posemath.py, derive.py, schema.py, extract.py, emit.py,
                     stale.json, stamps.json, check_field.py (local, print only), test_*.py
code/tools/guards/   check_public.py, check_authors.py, pre-push, test_check_public.py, test_check_authors.py
code/tools/setup-repo                (sh: sets this repo's user.email from an argument, installs pre-push; holds no address)
code/data/           queen-bee.json (extract only), carried.json, decisions.json, measured.json, field.json, fieldlab.json
code/docs/           HARDWARE.md (generated port tables, N4), config-report.md (generated)
code/QueenBee/robot-config/QueenBee.xml                                  (generated; replaces the skeleton's)
code/QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
    config/generated/QbConfig.java, Ports.java, ClearanceMap.java, FieldConfig.java   (generated)
    config/RobotGeometry.java                                             (hand: turret, camera, release, sensor rays)
    game/FieldFrames.java                                                 (hand: F, Pedro, Kinetic, FTC frames, flip)
code/QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/config/generated/
    GoldenPoses.java (generated fixture), QbConfigInvariantsTest, PortsTest, ConfigMetaTest, ClearanceMapTest,
    ShotGeometryTest, GoldenPosesTest, FramesKnownAnswerTest
```

Python is standard library only, written to run on 3.12 (CI) and 3.14 (this laptop). Gradle never runs Python;
generated files are committed. Every generated file: header "GENERATED by tools/qbdata/emit.py ... Do not edit.",
input hashes, `CONFIG_HASH`, no date, LF, byte-stable.

### 4.2 Inputs: what the CAD has today (read 2026-12-12)

Work folder = the folder above `code/` (`extract.py --root`, default `..`). Extract reads only the CONFIG-GEN.md 5.2
allowlist, read-only, and writes only under `code/`.

| Source | State today | How M0 reads it |
|---|---|---|
| `cad/assemblies/*.py` (24 modules: `turret`, `shooter`, `shooter_parts`, `chassis`, `drive`, `lift`, `indexer`, `intake`, `electronics`, `wiring`, ...) | Present, layout stage (dated 2026-12-09 to 12-12) | `ast` records through `safe_eval.py` (e.g. `turret.py` `AX = (-100.0, 0.0)`, `STOP_DEG = 200.0`, `RING_PITCH_R = 0.8 * 176 / 2`; `chassis.py` `WALL_LENS`; `intake.py` `S3_C`; `drive.py` `POD_FWD_C`, `POD_STRAFE_WHEEL`) |
| Variant switches | `QB_LL` default `plate_l` (`turret.py`, `shooter.py`), `QB_R21` `b`, **`QB_M09` `separate`** (`shooter.py`, user decision 2026-12-11), `QB_U3` `e` (`electronics.py`) | `decisions.json` `variants` = these four (N8: CONFIG-GEN.md says `merged`, the CAD's user decision says `separate`) |
| `cad/assemblies/wiring.py` `CABLES` | 55 cables, all literal `C(...)` calls; hub ends like `CH M0`, `EH S1`, `CH A3`, `CH I2C2`, `CH D3`, `CH D4-5`, `CH E0` | `wiring` records joined with `devices.py` (CONFIG-GEN.md 5.6 table); `W-SPM-IN5` and `W-SWING-FB` renamed `shovel`, `shovelFeedback`; `W-SPM-IN6`, `W-BOLT-FB` retired (WARN) |
| `cad/test/layout/clashes.json` | Present: `size`, `mass`, `poses`, `wall_beam_poses`, ... | `json` records (size, mass) |
| `cad/layout_plan.json`, `cad/LAYOUT-REPORT.md`, `cad/WIRING-PLAN.md`, `cad/CABLE-WRAP.md` | Present | `json` records and carried witnesses |
| `cad/out/code_export.json` | **Absent** (requested from the CAD workflow, CONFIG-GEN.md 15.2) | every `cad_call` record uses its carried fallback with a WARN; `ClearanceMap` uses the interim rules (CONFIG-GEN.md 9.6) |
| Shovel | **Not in the CAD** (`flower_tool.py`, the retired swing-rake, is still there) | `shovel.*` carried, CHANGING; `flower_tool` values refused by the stale list (I15) |
| `concepts/concept-H.json`, `concept-H.md`, `proposal/h/*.md`, `proposal/h/flower-alt/*.md`, `proposal/h/sensor-shroud/*.md` | Present | allowlisted concept keys and witnesses only |
| `render/` | Holds `field_model.json`, `flower_model.json`, and field-building scripts | **never opened** (`render/field_model.json` is on the blocklist; nothing in `render/` is on the allowlist) |
| `cad/vendor/andymark/**`, `proposal/h/field/field_official.json`, `proposal/h/field/tools/**`, `*.step`, `*.stl`, `*.glb`, `*.npy`, `*.npz` | Field CAD and models | blocklisted: extract exits 2 if asked |

M0 runs **static mode only**. `--cad` (runs the CAD's own Python and CadQuery) is for stage ends and before approval
(CONFIG-GEN.md 14); its C8a check waits for then. Golden points come from `posemath.py`.

### 4.3 Build steps (CONFIG-GEN.md 16 steps 1 to 5)

1. `safe_eval.py` (5.4, including the `QB_*` variant pattern), `manifest.py` (the records of CONFIG-GEN.md 5.5, about
   260), `stale.json` (5.8), `devices.py` (5.6), `posemath.py` (frames of section 4 and the 4.8 known answers),
   `derive.py` (ratios, counts, wheel geometry, pod offsets, sensor directions, release tables, golden points),
   `schema.py`; their Python tests (CONFIG-GEN.md 13).
2. `extract.py` (CONFIG-GEN.md 7, static mode, exit codes 0 to 5, `--verify`, `--root`), first run, then hand files:
   `carried.json` (witnessed values, `clearance_interim`), `decisions.json` (`approval: {cad_approved: false,
   approved_on: null, stage: null}` per README CG5, the variants above, decisions U-6, 8b, 16, 1, shovel-tilt;
   `lift.softLow/High` interim 2 and 148 per README CG2), `measured.json` (`{"schema": 1, "values": {}}`),
   `field.json` (CONFIG-GEN.md 5.7: about 45 named numbers, at most 150), `fieldlab.json` (empty until M2).
3. `emit.py` (CONFIG-GEN.md 8: merge by layer, C2, C5, C6, C7, the early invariants, `CONFIG_HASH`, stamp hashes per
   `stamps.json` for `HOOD_MAP`, `VISOR_POSITIONS`, `SHOVEL_POSITIONS`, `GATE_PHASE`, `RELEASE_OFFSETS`,
   `TURRET_ZERO`), `--check`, `--approved`. Writes the generated files of 4.1, deletes nothing else. Kinetic files
   (`kinetic.project.json` robot block, `robot3d.json` POIs) are **not** written in M0 (CONFIG-GEN.md 16 step 6: M6 and
   M8).
4. Hand Java: `config/RobotGeometry` (pure, no allocation after construction; reproduces the golden points within
   0.01 mm) and `game/FieldFrames` (one field size, `/0.0254` to Pedro and Kinetic inches, the half-turn alliance
   flip, the CAD-field offset known answer); the JUnit tests of 4.1.
5. Guards: `check_public.py` (TEST-PLAN.md 10.2 table and CONFIG-GEN C17; scans `git ls-files`; the local-path
   pattern needs a user-name character after `Users/` so the pattern table in `TEST-PLAN.md` does not trip it, N10;
   `field.json` shape limits; files over 5 MB) and `check_authors.py` (`git log --format='%ae %ce'`; `--report`
   prints and exits 0 while private; without it, exits 1 on any non-noreply address). Their tests build email-like
   and path-like fixtures by string concatenation, so no address or path sits in the repo.

### 4.4 `QbConfig` and the other generated Java

As CONFIG-GEN.md 9.2 to 9.6: `public static final` primitives and `String` only, SI units with the unit in the name and
`_DEG` / `_G` twins, points as three fields, nested classes `Frame`, `Size`, `Mass`, `Drive`, `Odometry`, `Imu`,
`Turret`, `Shooter`, `Hood`, `ShotGeometry`, `Limelight`, `Webcam`, `Lift`, `Indexer`, `Intake`, `Shovel`,
`WallSensors`, `Lights`, `Directions`, `Meta`; `enum Status`; under 3,000 lines. Imports nothing outside `java.*`.
`Limelight` lateral offset = the user's fixed 100 mm (decision 8b), the CAD's 95.0 mm only in the Javadoc and the
report. `Ports` with `COUNT` and the accessor table (31 entries [est]); `TURRET_ENCODER_MOTOR = FRONT_LEFT`; `gate` is
a `ContinuousRotationServo`. `ClearanceMap` from the interim rules, every cell CHANGING. `FieldConfig` from `field.json`
(RED frame, meters).

### 4.5 The generated invariants and the other config tests

| Test | Checks |
|---|---|
| `QbConfigInvariantsTest` | CONFIG-GEN.md 11.1 I1 to I16 (I14 mass is APPROVAL: a WARN-level skip until `cad_approved`); C12 wall lenses on midlines; C13 Limelight body minus lens |
| `PortsTest` | C10 (XML elements equal `Ports`), I11, plus the 13 `PortDocsTest` intents (4.6) |
| `ConfigMetaTest` | `CONFIG_HASH` shape; `PLACEHOLDER_COUNT` equals the placeholder table length; every status is a known one |
| `ClearanceMapTest` | bit decoding; fail-closed neighbors; the three interim rules |
| `ShotGeometryTest` | release tables strictly increasing in hood angle (I12); the 4.8 release-center known answers |
| `GoldenPosesTest` | C8: `RobotGeometry` reproduces every point in `GoldenPoses` within 0.01 mm |
| `FramesKnownAnswerTest` | C11: every CONFIG-GEN.md 4.8 row, the lens rows at 95.0 and at 100 mm |

### 4.6 Where the 13 `PortDocsTest` checks go

| `PortDocsTest` case | M0 home |
|---|---|
| `portsDocMatchesTheCode`, `robotConfigurationMatchesTheCode` | `emit.py --check` (C1) plus `PortsTest.xmlMatchesPorts` |
| `everyNameHasARowAndEveryRowHasAName`, `labelsAreTheConfigNamesAndUnique`, `everyConfigEntryHasOneMainLead` | C5 in `emit.py` and `PortsTest` (unique names, one row per device) |
| `noLimitOrZeroSwitches` | C5: `devices.py` refuses a limit or zero switch kind (hard stops only); `PortsTest` asserts no switch entries |
| `everyModuleLeadLeavesThroughALabeledDisconnect`, `driveMotorsLeaveThroughDisconnectsLabeledWithTheirNames`, `onlyChassisLeadsPlugStraightIn`, `aModuleWithoutALabeledDisconnectFails`, `sharedAnalogConnectorCarriesBothNames` | the `ModuleWiring` rules 15 and 21 as an `emit.py` rule check over `CABLES` (`DISC ...` ends), with Python tests including the failing-module case |
| `fourWallSensorsAreChassisSensorsLabeledByTheirNames` | `PortsTest` (`wallFront`, `wallLeft`, `wallRight`, `wallRear` present) plus the C5 rule |
| `theLimelightRidesTheTurretWithTheShooterModule` | `emit.py` rule (cable `W-LL-USB` routed with the turret wrap) and a `PortsTest` assert on the USB entry |

### 4.7 PKG-CONFIG done when

- `python -m unittest discover -s tools/qbdata -p "test_*.py"` and the guards' tests pass.
- `extract.py --verify` exits 0 against the committed `queen-bee.json`; `emit.py --check` exits 0.
- `check_public.py` reports exactly one finding in this worktree: the local path in the skeleton's
  `QueenBee/README.md`, which RELAYOUT rewrites. Nothing else.
- `testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.config.generated.*"` passes. In the full suite, the old
  tree's `queenbee.config.PortDocsTest` has exactly two expected failures (`portsDocMatchesTheCode` and
  `robotConfigurationMatchesTheCode`), because this package regenerates the XML and removes `QueenBee/docs/ports.md`.
  They are not fixed here: RELAYOUT deletes that test.
- The config report lists every placeholder and the open conflicts of CONFIG-GEN.md 12.

## 5. CI (`.github/workflows/ci.yml`), the guard job, and `ArchitectureTest`

### 5.1 Workflow (INTEGRATE writes it; TEST-PLAN.md 10.1 shape)

`on: push (main), pull_request`; `permissions: contents: read`; `concurrency: ci-${{ github.ref }}`,
cancel in progress. Jobs:

1. **`guard`** (ubuntu-latest, 5 min): checkout with `fetch-depth: 0`; Python 3.12;
   `python tools/guards/check_public.py`; `python tools/guards/check_authors.py --report` (report only while the repo
   is private: prints the addresses, passes; drop `--report` in the go-public checklist, README 7);
   `python -m unittest discover -s tools/qbdata -p "test_*.py"`; `python -m unittest discover -s tools/guards -p "test_*.py"`;
   `python tools/qbdata/emit.py --check`; `python tools/kinetic/pin.py --check` (sha256 and tree; no Kinetic repo
   needed).
2. **`build-test`** (needs `guard`, 30 min): checkout; Temurin JDK 17; `gradle/actions/setup-gradle@v4`;
   `chmod +x QueenBee/gradlew`; in `QueenBee/`: `./gradlew --no-daemon :TeamCode:assembleDebug
   :TeamCode:testDebugUnitTest -Pqb.timing=ci`; upload `QueenBee/TeamCode/build/reports/tests/**` on failure. The
   hosted image's Android SDK is [VERIFY on the first run]; if AGP cannot find platform 34, add
   `android-actions/setup-android@v3` before the build.
3. No `sim-smoke` job and no FieldLab build in M0 (no sim until M1, no FieldLab until M2); the comments in `ci.yml` say
   where they go. No `nightly.yml` in M0.

Student notes in the file: how to read a red X (TEST-PLAN.md 10.3). No secrets.

### 5.2 `tools/precheck` (INTEGRATE)

A short sh script: the guard job's Python steps, then `./gradlew --offline :TeamCode:testDebugUnitTest -Pqb.timing=ci`
in `QueenBee/` (with `JAVA_HOME` from the environment). Commits go straight to `main` here, so this is the
before-push check.

### 5.3 `ArchitectureTest`, M0 rule set (RELAYOUT writes, INTEGRATE runs it over the merged tree)

A source scan (no extra library) over `QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/**`, skipping
`com/kinetic`. Package marks from ARCHITECTURE.md 4.

| Rule | M0 form |
|---|---|
| `knownPackagesOnly` | every package is in the ARCHITECTURE.md 4 tree (`config`, `config/generated`, `core`, `math`, `io`, `io/hardware`, `io/replay`, `subsystems`, `localization`, `shot`, `game`, `superstructure`, `drive`, `auto/plan`, `auto/routes`, `auto/exec`, `auto/paths`, `teleop`, `telemetry`, `kinetic`, `kinetic/gaps`, `kinetic/beta`, `logging`, `check`, `opmodes`, `opmodes/tuning`, `opmodes/beta`, or the root); nothing under `queenbee` |
| `pureImports` | pure packages (`config` with `generated`, `core`, `math`, `io`, `io/replay`, `localization`, `shot`, `game`, `superstructure`, `auto/plan`, `auto/routes`, `teleop`, `logging`, `check`) import no `com.qualcomm`, `org.firstinspires.ftc.robotcore`, `org.firstinspires.ftc.ftccommon`, `android`, or `com.pedropathing`; `com.kinetic` public annotations and math allowed |
| `pureStarSeams` | `subsystems`: may also import public `com.kinetic`; `drive`: `com.pedropathing` only in `drive/PedroBridge` (none in M0) |
| `sdkHardwareOnlyInHardwareAndOpModes` | `com.qualcomm.robotcore.hardware` only in `io/hardware` and `opmodes` |
| `generatedIsPlain` | `config/generated` imports only `java.*` |
| `coreInternal` | no `com.kinetic.core` import in main code (`sim/KineticSimHost` does not exist yet) |
| `kineticAuto` | no `KineticAuto` reference anywhere |
| `kineticInputsOnlyInTuning` | no `Kinetic.number`, `toggle`, `chooser`, `text`, `button` outside `opmodes/tuning` and `opmodes/beta` |
| `bannedCalls` | in pure packages: no `System.nanoTime`, `System.currentTimeMillis`, `ElapsedTime`, `Math.random`, unseeded `new Random(`, `Thread.sleep`, `HashMap`/`HashSet`, or `Math.sin cos tan asin acos atan atan2 exp log pow hypot cbrt` |
| `unitNames` (P2) | no `In`/`Deg` unit names in `localization`, `shot`, `superstructure`, **except classes annotated `@PortedFrom("skeleton:...")`** until they are adapted (N9) |
| `ioTriplets` | every `XxxIO` has hardware, sim, and replay versions; vacuous in M0 (no IO yet), the rule exists so M1 cannot skip it |

## 6. The two parallel packages and file ownership

Paths are relative to `code/`. `TC` = `QueenBee/TeamCode/src`; `T` = `org/firstinspires/ftc/teamcode`.

### BASE (serial, before both)

`QueenBee/{build.gradle, build.common.gradle, build.dependencies.gradle, settings.gradle, gradle.properties, gradlew,
gradlew.bat, gradle/wrapper/*, .gitattributes, .gitignore, LICENSE, KINETIC-LICENSE.md, kinetic.pin}`;
`QueenBee/FtcRobotController/**`; `QueenBee/TeamCode/{build.gradle, kinetic.gradle, libs/.gitkeep}`;
`TC/main/java/com/kinetic/**`; `TC/test/java/T/arch/KineticManifestTest.java`; `tools/kinetic/pin.py`;
`LICENSE`; root `.gitignore`.

### PKG-RELAYOUT (Java moves and tests)

| Owns | Files |
|---|---|
| Deletes | `TC/main/java/T/queenbee/**` and `TC/test/java/T/queenbee/**` (all of them, including `config/PortDocsTest` and the three retired tests) |
| Moved main code | `TC/main/java/T/{config/Button, config/Controls, config/ControlSheet, config/Topics, config/QbTuning, config/MatchLock, core/*, math/*, io/TagObservation, io/hardware/*, subsystems/*, localization/*, shot/*, game/{Alliance, BallType, MatchClock, FieldPoints, TagMap}, superstructure/*, drive/*, auto/**, teleop/*, telemetry/*, kinetic/KineticSetup, opmodes/*}.java` |
| Moved and new tests | `TC/test/java/T/{auto, core, drive, localization, superstructure, shot, telemetry, subsystems, teleop, game}/**`, `TC/test/java/T/config/ControlSheetTest.java`, `TC/test/java/T/arch/{ArchitectureTest, PortMapTest, MatchOpModeCompetitionTest, MatchDefaultsTest}.java`, `TC/test/resources/arch/mutable-statics.txt` |
| Docs | `QueenBee/README.md` |
| Never touches | `config/generated/**`, `config/RobotGeometry.java`, `game/FieldFrames.java`, `TC/test/java/T/config/generated/**`, `QueenBee/robot-config/**`, `QueenBee/docs/**`, `tools/**`, `data/**`, `docs/**` (except its own `docs/m0/handoffs-relayout.md`) |

### PKG-CONFIG (Python tools plus generated Java in its own package)

| Owns | Files |
|---|---|
| Python | `tools/qbdata/**`, `tools/guards/**`, `tools/setup-repo` |
| Data | `data/**` |
| Generated and hand config Java | `TC/main/java/T/config/generated/{QbConfig, Ports, ClearanceMap, FieldConfig}.java`, `TC/main/java/T/config/RobotGeometry.java`, `TC/main/java/T/game/FieldFrames.java` |
| Config tests | `TC/test/java/T/config/generated/**` (`GoldenPoses` fixture and the seven tests of 4.5) |
| Generated docs and XML | `docs/HARDWARE.md`, `docs/config-report.md`, `docs/m0/handoffs-config.md` (hand), `QueenBee/robot-config/QueenBee.xml`; deletes `QueenBee/docs/ports.md` |
| Never touches | anything under `T/queenbee/**`, any RELAYOUT path above, BASE files, `docs/design/**` |

Handoff files: RELAYOUT owns `docs/m0/handoffs-relayout.md`, CONFIG owns `docs/m0/handoffs-config.md`. Read-only for
everyone in M0:
`docs/design/**` (another workflow edits it), and everything outside `code/`.

The `game/` package is shared at the folder level only: RELAYOUT owns `Alliance`, `BallType`, `MatchClock`,
`FieldPoints`, `TagMap`; CONFIG owns `FieldFrames`. Same for `config/`: CONFIG owns `generated/**` and
`RobotGeometry`; RELAYOUT owns the rest.

### INTEGRATE (serial, after both)

1. Merge both worktrees onto the BASE commit (disjoint, no conflicts expected). Run the full build and tests once
   before any edit; record any failure in `M0-NOTES.md`.
2. **Aliases (section 7):** edit `config/QbTuning` geometry fields to `QbConfig`.
3. `kinetic/KineticSetup`: add `Kinetic.setRobotExtents(front, rear, left, right)` in inches from
   `QbConfig.Size.EXTENT_*_M` (8.898 in each today), CONFIG-GEN.md 2.
4. New: `config/TunedAgainst.java` (annotation: `stamp`, `value`), stamps on the `QbTuning` fields of the six stamp
   groups that exist in M0; `TC/test/java/T/config/TuningCeilingsTest.java` (C15: ranges inside `QbConfig` limits and
   the 0.328 g and 0.284 g ceilings), `TC/test/java/T/config/TunedAgainstTest.java` (C16).
5. `.github/workflows/ci.yml` (5.1), `tools/precheck` (5.2); optional `checkConfig` Gradle task in
   `QueenBee/TeamCode/qbconfig.gradle` plus one `apply from` line in `TeamCode/build.gradle`.
6. Root `README.md`: new package path, status line, how to run `precheck`.
7. Run section 8 in full; fold both handoff files into `M0-NOTES.md` and finish it (results, open items for the user).

INTEGRATE owns, in M0, the edits to files the packages own that need both outputs: `config/QbTuning.java`,
`kinetic/KineticSetup.java`, `TeamCode/build.gradle`, root `README.md`, plus its new files above.

## 7. Aliasing `QbTuning` geometry to `QbConfig` (INTEGRATE)

1. For each `static final` CAD-geometry field in `QbTuning` (sizes, wheel and pod geometry, turret axis, stops,
   ratios, counts, hood stops, lift travel, sensor and lens offsets), find its `QbConfig` record (the config report
   lists the Java names). Replace the literal with a compile-time constant expression over `QbConfig`, converting units
   in place, e.g. `public static final double LENGTH_MM = QbConfig.Size.LENGTH_M * 1000.0;` with the comment
   `// ALIAS of QbConfig.Size.LENGTH_M; the class that reads it adapts to SI in M<n>`.
2. **CAD wins** (one home): where the values differ, the alias still points at `QbConfig`. Expected moves: the mass
   cap 17.1 to 20.0 kg (decision 1), the Y pod offset -168 to -195 mm, the hood soft limits 45.5 and 79.5 to 46 and 79,
   the lift soft limits 0 and 146 to the interim 2 and 148 (CONFLICT, README CG2). A kept test that hard-codes an old
   value gets the new value with a one-line comment naming the alias; each such change is listed in `M0-NOTES.md`.
3. A geometry field with no `QbConfig` record stays a literal with a `VERIFY` mark and the line
   `// NOT IN THE MANIFEST: add a record in tools/qbdata/manifest.py`; the list goes in `M0-NOTES.md`.
4. No tunable (non-final) field becomes an alias; `Kinetic.tunables` skips `static final` fields, so aliases never
   appear as tunables.

## 8. Commands

PowerShell (from `code\QueenBee`):

```powershell
$env:JAVA_HOME = "C:\Program Files\Eclipse Adoptium\jdk-17.0.19.10-hotspot"
.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.arch.*"
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.config.generated.*"
```

Git Bash (from `code/QueenBee`):

```sh
export JAVA_HOME="C:/Program Files/Eclipse Adoptium/jdk-17.0.19.10-hotspot"
./gradlew --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
```

Run the full build in the background and wait for it (16 s warm for tests only; a first `assembleDebug` after the
refresh takes longer). Drop `--offline` only if Gradle reports a missing artifact. Results:
`QueenBee/TeamCode/build/test-results/testDebugUnitTest/*.xml` (count `tests=` and `failures=`), report
`QueenBee/TeamCode/build/reports/tests/testDebugUnitTest/index.html`.

Python and guards (from `code/`):

```sh
python -m unittest discover -s tools/qbdata -p "test_*.py"
python -m unittest discover -s tools/guards -p "test_*.py"
python tools/qbdata/extract.py              # local only: reads ../cad read-only, writes data/queen-bee.json
python tools/qbdata/extract.py --verify     # CAD unchanged since the committed JSON?
python tools/qbdata/emit.py                 # writes the generated files
python tools/qbdata/emit.py --check         # CI: generated files match data/
python tools/guards/check_public.py
python tools/guards/check_authors.py --report
python tools/kinetic/pin.py --check         # sha256 of the copy and, after a commit, the tree hash
test "$(git rev-parse HEAD:QueenBee/TeamCode/src/main/java/com/kinetic)" = "$(sed -n 's/^tree=//p' QueenBee/kinetic.pin)" && echo "Kinetic copy matches pin"
sh tools/precheck                           # everything above plus the unit tests
```

Final M0 check (INTEGRATE): `precheck` green; test results show 164 kept skeleton tests (151 moved plus the 13-case
`PortsTest` and its `emit.py` rules) and every gate test of the table at the top; `git status` shows no file under
`docs/design/` changed and nothing outside `code/` touched.

## 9. Suggested commits (the main session makes them; the user's style: "KEYWORD: short description", grouped, no Claude trailer)

1. `UPDATE: Refresh the build from the Kinetic template and pin Kinetic lib/qb-prerelease 7128e3c` (BASE)
2. `REMOVE: Retire the swing-rake, shot-table, and INIT-homing skeleton tests` (reasons in the body)
3. `UPDATE: Move the skeleton into the org.firstinspires.ftc.teamcode package tree` (RELAYOUT)
4. `ADD: CAD-fed config generator, generated QbConfig and Ports, and repo guards` (CONFIG)
5. `ADD: CI with the guard job; alias tuning geometry to QbConfig` (INTEGRATE)

Then the milestone tag `v0.0-m0` is the team's call (ARCHITECTURE.md 22).
