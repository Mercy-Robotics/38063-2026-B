# M0 report: re-layout and pin

Status: INTEGRATED in the main working tree on 2026-12-14, staged, not committed (the main session commits after
review). Plan: [`M0-PLAN.md`](M0-PLAN.md). Gaps, choices, and the folded package handoffs: [`M0-NOTES.md`](M0-NOTES.md)
(N1 to N27). The package records stay as [`handoffs-m0-relayout.md`](handoffs-m0-relayout.md) and
[`handoffs-m0-config.md`](handoffs-m0-config.md).

## What works

- **Build:** the template-refreshed Android project builds offline with JDK 17 (`:TeamCode:assembleDebug`). The Kinetic
  copy matches pin `7128e3c` (sha256 and committed tree).
- **Package tree:** the skeleton's 65 kept main classes live in their ARCHITECTURE.md 4 homes with `@PortedFrom`;
  nothing is left under `teamcode/queenbee/`. `ArchitectureTest` holds the 11 M0 rules over the merged tree, including
  PKG-CONFIG's files.
- **One home per value:** CAD values come from the generated `config/generated/QbConfig` (`tools/qbdata/extract.py`
  reads stable CAD snapshots into `data/queen-bee.json`; `emit.py` writes `QbConfig`, `Ports`, `ClearanceMap`,
  `FieldConfig`, the Robot Controller XML, `docs/HARDWARE.md`, and `docs/config-report.md`). Hand-tuned values live in
  `config/QbTuning` (189 tunables with `@KineticTunable` ranges). The CAD finals the skeleton still reads in mm or deg
  are 17 aliases over `QbConfig`, so there is no second copy of a CAD number.
- **Guards on tuning:** `TuningCeilingsTest` keeps every tunable range inside the config's stops and the user's
  ceilings (TeleOp caps at or under 0.328 g lift down and 0.284 g lift up; turret, hood, lift, servo, and shot-table
  limits). `TunedAgainstTest` fails with a re-tune message when the CAD changes the geometry a stamped tunable was
  tuned for (`@TunedAgainst`, 4 of the 6 stamp groups in use).
- **Kinetic:** `KineticSetup.once()` registers `QbTuning`, sets the Pedro field frame, and sends the robot extents from
  the CAD start box (front 8.906 in, rear, left, and right 8.898 in). The `QB TeleOp` and `QB Auto` shells turn on
  competition mode under `MatchLock` and never turn it off in AUTO.
- **Shovel:** FLOWER only, never a floor scoop. `QbConfig.Shovel.FLOWER_ONLY = true`, `ClearanceMap` has no floor pose,
  and emit refuses `flowerOnly = false`. No shovel code was written: `SHOVEL-SPEC-v2.md` does not exist yet, so every
  shovel value is marked [WAIT SHOVEL-SPEC-v2].
- **CI and before-push check:** `.github/workflows/ci.yml` (a `guard` job, then `build-test` with `-Pqb.timing=ci`, with
  notes on reading a red X) and `tools/precheck` (the same steps locally).

## Done-when tests (M0-PLAN.md table)

| Gate | Result |
|---|---|
| Kept skeleton tests in their new packages | 151 moved tests in 21 classes pass; `PortsTest` (16 cases, the 13 `PortDocsTest` intents plus the AUTO-SPIN wiring checks) passes |
| `ArchitectureTest` (M0 rule set) | 14 pass |
| `KineticManifestTest` | 3 pass, 1 skipped (`fieldLabPinMatches`: no FieldLab until M2) |
| `MatchOpModeCompetitionTest` (source-scan form) | 5 pass |
| `PortMapTest` (provenance) | 4 pass |
| `MatchDefaultsTest` | 3 pass |
| Generated invariants and config tests | 61: `QbConfigInvariantsTest` 17 (1 skipped: I14 mass 22.0 kg over the 20 kg cap, APPROVAL level), `PortsTest` 16, `FramesKnownAnswerTest` 10, `ClearanceMapTest` 6, `ConfigMetaTest` 5, `ShotGeometryTest` 5, `GoldenPosesTest` 2 |
| `TuningCeilingsTest`, `TunedAgainstTest` | 7 and 3 pass |
| Whole JVM suite | **252 tests in 35 classes, 0 failures, 2 skipped** (BUILD SUCCESSFUL) |
| Python tests | `tools/qbdata` **59 OK**, `tools/guards` **15 OK** (Python 3.14.6) |
| `emit.py --check` | 8 generated files match `data/` |
| `extract.py --verify` | matches the CAD snapshot (196 values, 35 ports) |
| `pin.py --check` | sha256 (127 files) and committed tree match |
| `check_authors.py --report` | passes (report only; it lists one non-noreply address) |
| `check_public.py` | **2 findings, both Docs-pass design files over 5 MB, new in the index (not in HEAD)** (below); no finding in any M0 file. Clean after the review fixes |
| `sh tools/precheck` | every step passes except the public-repo guard (the same 2 findings) |

The new tests were checked by breaking the code: a cap range above its ceiling fails `TuningCeilingsTest`, and a wrong
stamp fails `TunedAgainstTest`. RELAYOUT checked its arch tests the same way.

## What INTEGRATE changed

- Applied both package diffs (disjoint, no conflicts). First merged run: 242 tests, 1 failure (`bannedCalls`: 9
  `Math.cos`/`sin` calls in `RobotGeometry` and `FieldFrames`), now `StrictMath`.
- `QbTuning`: 17 aliases to `QbConfig`; `@TunedAgainst` on 12 fields; lift targets and TeleOp caps moved inside the new
  limits. Values that moved: start length 452.0 to 452.2 mm, front extent 226.0 to 226.2 mm, hood soft limits 45.5/79.5
  to 46/79 deg, lift soft limits 0/146 to the interim 2/148 mm (CONFLICT), lift down/up targets 0/146 to 2/148 mm, TeleOp
  caps 0.45/0.36 g to 0.328/0.284 g (accel and brake).
- `ContactAnchors`: station poses use the front extent and the half width, the same distances its re-anchor already
  used, because the CAD start box is not exactly square (N21). Three `ContactAnchorsTest` asserts and the
  `AccelLimiterTest` cap values changed, each with a comment naming the alias.
- New: `config/TunedAgainst`, `config/TuningCeilingsTest`, `config/TunedAgainstTest`, `.github/workflows/ci.yml`,
  `tools/precheck`; `KineticSetup` field frame and extents; root `README.md` (package path, status, precheck, red X);
  small `QueenBee/README.md` row updates; `M0-NOTES.md` filled in.

## [est] and [VERIFY] still open

- **All hardware values stay unverified until the CAD is approved:** `QbConfig.Meta.CAD_APPROVED = false`, 116
  placeholders and 2 conflicts, every one listed in [`docs/config-report.md`](../config-report.md).
- `QbTuning`: 46 values marked VERIFY, 6 MEASURE, 149 TUNE. The TeleOp caps sit at the user's ceilings until the bench
  tune.
- Lift soft limits 2 and 148 mm: CONFLICT until the user answers CG2.
- Every hub port, Expansion Hub address 2, and the hub IMU chip (carried, not yet from a wiring snapshot with hub ends).
- Motor, servo, encoder, and pod directions (defaults until Robot Check); pod offsets (CHANGING with R19 b).
- Turret encoder 8192 counts per rev (V1 figure; check the V2 datasheet); `Lift.TICKS_PER_MM` 4.8 against the CAD's
  4.80625.
- S2 emitter port; roller gear 16T (CAD) against 18T (decision S3); Limelight lateral 100 mm (code) against 95 mm (CAD).
- Release z at hood 80: 410.5 mm against the concept's 425 mm (under the 25 mm warning).
- Kinetic Write to code on the multi-line `double[][]` shot tables, and how a range applies to array elements.
- The hosted CI image's Android SDK (first CI run); the Python tools on 3.12 (only 3.14 is installed here).
- `@OnCreateEventLoop` registration order against Kinetic's own hooks (the call is no-throw and idempotent).

## Gaps and choices (details in M0-NOTES.md)

- Four classes the plan said to delete stay with `retireIn` because kept code uses them: `RouteRunner` and
  `AutoActions` (M6), `TurretController` (M5), `ShotTable` (M4). `RouteCatalog` also carries `retireIn = "M6"`.
- Nothing to alias for the mass cap and the Y pod offset (removed as unused by the move; M1 reads `QbConfig`).
- Stamp groups: `VISOR_POSITIONS`, `GATE_PHASE`, `RELEASE_OFFSETS` (the shot tables), and `TURRET_ZERO` are stamped;
  `HOOD_MAP` and `SHOVEL_POSITIONS` have no M0 field and are listed as waiting (N22).
- TeleOp caps default to the ceilings (N23); lift down target 0 to 2 mm (N24).
- Geometry kept tunable for now (wall sensor and camera poses, lift ticks per mm, shot heading at turret 0, Axon volts):
  they move to `QbConfig` or `measured.json` in M3.
- Snapshot-only extract (204 manifest records, no `cad/assemblies` reads, C7 variant check is a WARN); `Ports.COUNT` 35
  (not 31 [est]); start box 452.2 x 452.0 x 455.2 mm; `ClearanceMap` snap distances for the 2 mm lift rule; `QB_M09 =
  separate` (N8).
- The optional `checkConfig` Gradle task was not written; `precheck` and CI run `emit.py --check` (N26).
- Staging: `git add -A` picked up another run's new, unstaged edits to `docs/design/ARCHITECTURE.md` and
  `LOCALIZATION.md`. Their index entries were put back to BASE; the edits remain in the working tree, unstaged, for the
  main session to commit separately (N27). M0 changes no file under `docs/design/` and nothing outside `code/`, but the
  index also holds the uncommitted 2026-12-13 Docs pass (36 `docs/design/` files against HEAD; corrected in N27): it
  gets its own `DOCS:` commit before the M0 commits.
- AUTO-SPIN.md has a "Verification" section (8). Applied in M0: `PortsTest` asserts the Pinpoint is alone on Control
  Hub I2C bus 3 (the IMU is on bus 0) and the drive motors and Pinpoint stay on the Control Hub. M0 code zeroes no gyro,
  sets no start pose, and moves nothing in INIT. The section 6.1 code items go to M1: `GyroStillCheck`, Pedro
  `resetMode` NONE, `PinpointSetup` with read-back and CRC on firmware 3+, `OdometryHealth` and `PoseGuard`,
  `HeadingCrossCheck`, the START pose re-send, `SpinWatchdog`, NaN sanitizing, and a per-loop AUTO trace.

## Open user decisions

1. **The two design files over 5 MB** (the endgame FLOWER planner's scenario table, 23.0 MB, and its capacity
   results, 9.1 MB) keep `check_public.py`, `precheck`, and the CI
   guard job red. Options: (a) untrack them and add them to `.gitignore` (both are generated by scripts in the same
   folder, and the summaries stay tracked; recommended), (b) shrink them (for example compress, or keep a sample), or
   (c) add a reviewed size exception for these two paths to `check_public.py`. **Settled 2026-12-14 (the user):** the
   whole endgame FLOWER planner is kept off the public repo.
2. **Lift soft limits (CG2):** keep the interim 2 and 148 mm, or set others. The code follows whatever `data/` says.
3. **`ShotTable` coverage until M4:** restore the 7 retired `ShotTableTest` cases, or leave it untested until the solver
   replaces it.
4. **Webcam on Control Hub USB 2.0** (AUTO-SPIN.md 6.2): keep it there, move it behind a USB hub on USB 3.0, or drop the
   webcam.
5. **Commits:** the suggested grouping is in M0-PLAN.md 9 (retired tests, the move, the config generator, CI and
   aliases). The other run's `docs/design` edits are not part of M0.
6. Carried from earlier: N11 (copy Kinetic's MIT notice into this repo or not), the milestone tag `v0.0-m0`.

Requests to the CAD workflow (not user decisions): `cad/out/code_export.json`; a wiring snapshot with each cable's hub
end; the `flowerSwing` to `shovel` / `shovelFeedback` / `QB-SHOVEL` rename; the v2 shovel (SHOVEL-SPEC-v2).

## Review fixes (2026-12-14)

Two reviews ([`review-spec.md`](review-spec.md), [`review-rules.md`](review-rules.md)) found 1 blocker (the same one in
both), 7 majors, and 24 minors between them. Every blocker and major is fixed, and so are most minors. Still staged,
not committed. New notes N28 to N34 are in [`M0-NOTES.md`](M0-NOTES.md); N25 and N27 are corrected.

### Re-run after the fixes

| Check | Result |
|---|---|
| `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17) | BUILD SUCCESSFUL; **274 tests in 38 classes, 0 failures, 2 skipped** (the same two: `fieldLabPinMatches`, I14 mass) |
| Moved skeleton tests | 166 in 23 classes (151 plus the restored `ShotTableTest` 7 and `LiftHomingTest` 8) |
| Python (3.14.6) | `tools/qbdata` **61 OK**, `tools/guards` **16 OK** |
| `emit.py --check`, `extract.py --verify`, `pin.py --check` | exit 0 (8 files match; 196 values, 35 ports; sha256 and tree match) |
| `check_public.py` | **clean** (the guard job is green) |
| `check_authors.py --report` | exit 0; the non-noreply address now prints as its domain only |

### Blocker

- **B1, the guard job (both reviews).** The two files over 5 MB were new in the index, not in HEAD, so they were taken
  out before any commit could put 33 MB into history: `git rm --cached` (both stay on disk) and two lines in the root
  `.gitignore`, the recommended option (a). Their generator scripts and summaries
  stayed tracked until 2026-12-14, when the whole endgame FLOWER planner was kept off the public repo. `check_public.py` is clean. This reverses easily (`git add -f`) if the user prefers option
  (b) or (c). The `.gitignore` also gains `__pycache__/` and `*.pyc`.

### Majors

- **ClearanceMap fails open on NaN (spec M1, rules M1).** The `emit.py` template now returns false first when any
  of the lift, turret, or hood inputs is NaN or infinite, or when an enum is null. `ClearanceMapTest` covers NaN and
  +/-infinity on each axis, plus both nulls.
- **ClearanceMap allocates (rules M2).** `cellIndex` uses `SHOVEL_COUNT` and `VISOR_COUNT`, declared above it, instead
  of `values().length`.
- **CI-1 has no margin (spec M2).** Interim CI-1 is now lift at or under 5 mm (the soft low 2 mm plus 3 mm [est]). The
  lift grid is 5 mm and the snap stays 2 mm, so `ClearanceMap.java` grows from 363 to 598 lines. New test: the shovel
  is allowed at `DOWN_MM`, `DOWN_MM` + 1 mm, and soft low + 3 mm. This is a **design gap for the user, tied to CG2**
  (N29), because CONFIG-GEN.md 9.6 still says 2 mm.
- **ShotTable lost its tests (spec M3, rules m6).** `ShotTableTest` (7) is restored under `shot/` and retires with
  `ShotTable` in M4. `LiftHomingTest` (8) is restored under `superstructure/` because `LiftLogic` keeps HOMING and
  FAULT (N31). This settles open decision 3.
- **Live tuning could break the acceleration ceilings (rules M3).** `DriveAccel.ENABLED` is now `DISABLE_ACCEL_CAP`
  (default false). `FULL_POWER_SPEED_MPS` defaults to 1.7 with a floor of 1.7 m/s, the free speed. The new test
  `effectiveAccelCapStaysUnderTheCeilingsForEveryAllowedTune` checks that the cap max x free speed / speed min stays
  at or under each ceiling. The `TuningCeilingsTest` Javadoc now says what the test does not check (N28).
- **Design files in the index (rules M4, spec m10).** N27 and the "Gaps and choices" bullet are corrected. The index
  still holds the 2026-12-13 Docs pass: 36 `docs/design/` files against HEAD, the same blobs as the BASE stash
  `504f5a9`, without the two B1 files. **The main session should commit these first, as their own `DOCS:` commit.**
  The other run's newer edits stay unstaged and out of every M0 commit. That is the `MM` layer on `ARCHITECTURE.md`,
  `AUTO-PLANNER.md`, `LOCALIZATION.md`, `PORT-MAP.md`, `README.md`, and `TEST-PLAN.md`, plus the untracked
  `CHANGES-2026-12-14.md`. The final staging step excluded `docs/design/`.

### Minors fixed

- **Stamps (spec m1):** `RELEASE_OFFSETS` adds `shooter.floatPollen`, `floatNectar`, `turret.axis`, and
  `hood.stopLow`. The new stamp `e3e99a4a` is on the four shot tables (N34).
- **Shooter ratio (spec m2):** the `QbTuning.Shooter` Javadoc gives the CAD's 16T:24T belt. It also says the table rpm
  (motor rpm, sized for 1:1) reads low until re-tuned. Table hood angles are now checked against the soft limits
  (46 and 79), not the stops.
- **Frames in the Javadoc (spec m3):** each converted turret-class record in `QbConfig` now says its CAD numbers are
  in the robot frame and its fields are in the turret frame.
- **QbTuning text (spec m4, rules m11):** the header no longer says "no value changes", and the field frame is
  0 to `FieldFrames.SIZE_IN` (`field.size`, data/field.json). A new test checks that `SHOT_FORWARD_AT_ZERO_DEG` equals
  `RobotGeometry.shotHeadingRobotRad(0)`. The `TRANSPARENT_ZONES_IN` range max is
  145 in (the manual's nominal 144 in plus its 1 in drawing tolerance, Competition Manual TU13 9.1).
- **Retired swing-rake tunables (spec m5, rules m4):** the class has `@KineticTunable(exclude = true)`, so Kinetic no
  longer shows the group. The fields stay for `SoftLimits` and `ContactAnchors` until shovel v2.
- **C13 (spec m6):** the CAD lens record is emitted as `Limelight.LENS_CAD_*`. C13 now asserts that body center minus
  the CAD lens equals the 5.0 mm vendor offset, within 0.1 mm.
- **Turret encoder sign (spec m7):** the coupling is noted in the `Directions` Javadoc and in `docs/config-report.md`.
  It is also an M1 rule for `TurretIOHardware` (N30).
- **ArchitectureTest (spec m8, rules m2):** these are now caught, each with a scanner self-test:
  - `java.util.HashMap` and `java.lang.Math.sin` written out in full;
  - `IdentityHashMap`, `WeakHashMap`, `Hashtable`, and `ConcurrentHashMap`;
  - `sinh`, `cosh`, `tanh`, `expm1`, `log10`, and `log1p`;
  - `ThreadLocalRandom`, `SplittableRandom`, `Instant.now`, `SystemClock`, and `new java.util.Random()`;
  - a static import of a Kinetic input;
  - every full-name use of an SDK hardware class, not only the first.

  Pure packages may no longer import impure team packages (pure* is allowed, N33).
- **AUTO-SPIN carry list (spec m9):** see below.
- **Contact anchors (spec m11):** the contact poses now add the bottom-rail inset (`field.railInset`, N32).
- **Field size (spec m12, rules m11):** `FieldPoints.SIZE_IN` is now an alias of `FieldFrames.SIZE_IN`.
- **MatchDefaultsTest (rules m1):** a non-private `static final` array, collection, or map now counts as mutable.
  `FieldPoints.FLOWER_CENTERS_IN` is on the allowlist with a reason (it goes private in M3).
- **GapAdapterHeaderTest (rules m3):** new, with 2 tests. The real rule is vacuous until `kinetic/gaps` has a class.
  The other test checks that the scanner itself catches a missing header and an unknown id.
- **Carried controls (rules m5):** `Controls`, `ModeSelector`, and `ControlSheet` are headed "SUPERSEDED by
  PORT-MAP.md 6 ... do not wire it".
- **check_authors (rules m7):** a non-noreply address prints as `***@domain`.
- **extract.py (rules m8):** absolute paths and `..` segments are refused first, matching runs on the normalized path,
  and an exact blocklisted file is refused by name in any folder. Tests added.
- **Guards (rules m9):** `check_public.py` text-scans files over 5 MB too, and `pre-push` falls back to `python3`.
- **Locking tunables (rules m10):** the four shot tables are `whileRunning = false` until `TuningShadow` lands.
- **precheck (rules m12):** it now runs `:TeamCode:assembleDebug` as well, like CI.

### AUTO-SPIN items carried forward (spec m9, adds to the list above)

- **M6:** keep the route and alliance across INIT. `auto/exec/RoutePicker` still starts at route 1 and RED.
- **M6:** the short-leg guard, and signed turns near 180 deg, in the Pedro leg builder.
- **M1/M3:** the Pedro 3.0.2 `linear(0, 90 deg)` heading test.
- **M1:** never follow the hub IMU after a disagreement without first rejecting a frozen yaw.

### What remains

- **User decisions:**
  - CI-1 against CG2 (N29), together with the lift soft limits.
  - Confirm option (a) for B1, or pick (b) or (c) before the commit.
  - The webcam on USB 2.0 (decision 4).
  - The commit grouping, with the Docs-pass `DOCS:` commit first.
  - N11 and the tag.
- **Not done (minor or nit):**
  - `MatchDefaultsTest` still loads only the class named after each file, so a second top-level class in a file is
    not scanned.
  - The M0 shells add a telemetry line every loop.
  - The `qb.timing` property is not read by any test yet (M1).
  - The `KineticSetup` latch is set before its calls, so a failed registration is never retried.
  - `TuningShadow` is not built (M1, before any loop reads `QbTuning`).
  - The shot-table range applies per element rather than per column. This needs Kinetic support, or it goes away when
    the tables retire in M4.
- **Unchanged:** every hardware value stays unverified until the CAD approval, and the shovel stays FLOWER only.
  `SHOVEL-SPEC-v2.md` still does not exist, so shovel values stay [WAIT SHOVEL-SPEC-v2].
