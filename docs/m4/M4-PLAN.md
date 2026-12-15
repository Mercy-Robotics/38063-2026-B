# M4 plan: Shot (ball and flight models, the shot surface, the moving-shot solver, the fire gate, and the measurement procedures)

Status: PLAN, 2026-12-14. Written from `docs/design/` (ARCHITECTURE.md 5.1, 5.2, 9, 18, 21, 22 M4 row, 24; SHOT-PHYSICS.md
0 to 23 and appendices A to D; TEST-PLAN.md 3, 4.8, 6.4, 6.10, 7, 11.2, 12; README.md 6), `docs/m0/M0-NOTES.md`,
`docs/m3/M3-PLAN.md` and `docs/m3/M3-REPORT.md` (their M4 handoffs), the code in the main working tree (`343be98` plus
the staged M2 and M3 diffs), the game-manual field values in `data/field.json`, and the provisional shovel spec
`proposal/h/shovel-v2/SHOVEL-SPEC-v2.md` (Queen Bee project folder; read only for the lob seat, no number copied).
Nothing in this plan is built yet. Design gaps and the choices made are in section 9 (cited as G1, G2, and so on);
open decisions run on the README defaults listed in section 10.

**M4 (ARCHITECTURE.md 22):** `BallSpec`, the flight and launch models, `buildShotSurface`, the solver, the fire gate,
camera-relative aim, and `ShotArc`; closed-form and drag tests; the vector solve against a Newton cross-check within
1 cm; every fire reason; the surface hash and the `MATCH_LOCK` WARNING behavior; the solver budget and operation
counts; the team's measurement procedures, written for the full field (`docs/m4/SHOT-MEASURE.md`). The FLOWER NECTAR
lob is ON (2026-12-12) under the risk-aware endgame policy (DEC-12). SHOT-PHYSICS.md 21 splits the work into M4a
physics, M4b surface, M4c solve and gate, and M4d truth sim and fit; this plan keeps that split.

**Why it matters for the 4-week build.** Queen Bee must be built and driving within 4 weeks, with drive, intake,
indexer, shooter, turret, TeleOp, and Robot Check solid first. The shot solver is not on the drive path, but the
first shots are: the shooter's bring-up needs `LaunchModel.wheelFor` (a preset wheel speed from a wanted exit speed),
`WheelSpeedObserver` (the "at speed" signal from the 42-count encoder), `FireGate` in the preset hand-shot mode
(rule and safety gates only, SHOT-PHYSICS.md 12.3), and the procedures the team runs at the bench now (P1 and P2 at
C0) and on the field later. So CORE phase A (physics) and `FireGate` are reviewed first. Everything else (the moving
solver, P(make), the truth sim, the fit) follows in the same milestone ("as far as possible with the advanced
features"), but nothing in M4 can block driving or a manual shot: M4 runs the shot step **compute-only**. Firing
belongs to M5's `FireMachine`, so no M4 code writes a gate command.

**Shovel and endgame.** The lob seat comes from the dock stop of shovel v2, which is provisional: every lob number
that depends on it is marked [VERIFY SHOVEL-v2], and the lob surface spans the spec grid (range 0.25 to 0.60 m), which
covers either dock stop (G9). The lob stays refused until the FLOWER ring depth is measured and the F2 lob bench gate
is recorded (G8). DEC-12 (risk-aware) is the planner's (M7) use of the lob's P(make); M4 supplies that P(make) and the
rule locks. The FLOWER pull and the partner presets are not touched by M4.

## 1. Done when

All of these pass. Package names are in section 8. "Hard" is the default; [est] bands are first guesses (TEST-PLAN.md
6.10) that the team replaces with measurements.

### 1.1 Unit gates (`:TeamCode:testDebugUnitTest`)

| Gate | Package |
|---|---|
| **`FlightModelNoAirTest`**: Cd = CL = 0 matches `z(x) = x tan(a) - g x^2 / (2 v^2 cos^2 a)` within 0.01 mm over 4 m | CORE |
| **`FlightModelTerminalTest`**: a drop with drag reaches the closed-form terminal speed `sqrt(2 m g / (rho Cd A))` within 0.5% after 10 s (14.3 m/s for the planning POLLEN) | CORE |
| **`FlightModelEnergyTest`**: with drag, mechanical energy falls every step; CL = 0 with spin equals drag only to 1e-12 | CORE |
| **`FlightModelStepTest`**: 5 ms against 0.5 ms steps at the CELL plane, 50 shots across the surface, within 0.5 mm; the Hermite plane crossing with 3 secant steps | CORE |
| **`FlightModelSensitivityTest`**: the SHOT-PHYSICS.md 4.3 columns (+1% speed, +1 deg, Cd 0.50 to 0.40, at 49 deg and at the 52.1 deg design shot) within 10% of each number | CORE |
| **`MagnusTest`**: the lift is along `w_hat x v`; backspin raises the path; `clScale` 0 (the shipped value) gives drag only; spin decay and buoyancy signs | CORE |
| **`LaunchModelTest`**: the SHOT-PHYSICS.md 5.2 fixture (G 1.35, 16T) within 1% (POLLEN from rest, NECTAR from rest, POLLEN fed); the 18T row (G 1.20) from `docs/design/tools/s3_pulley.json`; `wheelFor` inverts `exitSpeed` within 0.1% (quadratic plus 2 Newton steps); `KickerFeed` feed speed | CORE |
| **`LaunchEnergyPropertyTest`**: 1,000 seeded cases; from rest never above 50% of the wheels' lost energy; fed never above 100%, the fixture within 0.69 to 0.71 | CORE |
| **`ReleaseGeometryTest`**: the release point from the `QbConfig.ShotGeometry` tables at hood 45 to 80 deg, lift 0 and raised, turret -190 to +190 deg; the formula as a 2 mm cross-check; the lever from the turret axis | CORE |
| **`WheelSpeedObserverTest`**: the 2-state filter on synthetic 42-count positions settles within the band; `predictAtRelease`; an input older than one loop is refused (fails closed) | CORE |
| **`ShotSurfaceAccuracyTest`**: 1,000 seeded points inside the grid and the descent window, the cubic-in-elevation lookup against a direct 5 ms RK4 run: p99 2 mm or less, max 5 mm or less (the one gate of SHOT-PHYSICS.md 8.4); the lob grid separately | CORE |
| **`ShotSurfaceShapeTest`**: the one grid (R 0.60 to 4.40 by 0.05, dz 0.70 to 1.20 by 0.05, elevation 15 to 85 by 1); needed speed rises with range; feasible cells cover 1.0 to 3.5 m, lift low and raised, both pieces; NaN outside the descending branch, no extrapolation; a chunked build cancelled between rows gives the same `contentCrc` | CORE |
| **`NormalCdfTest`**, **`Vec3Test`**, **`ShotSolutionLogTest`** (the solution and gate record round-trip through `LogRecord`), `InputsRoundTripTest` (new `WorkerInputs` fields), **`MatchDefaultsTest`** (under `MATCH_LOCK`: trims frozen, rebuild off, `HAND_SHOT_IGNORES_FIX` false, `FLOWER_LOB_ENABLED` true) | CORE |
| **`ShotSurfaceLoaderTest`**: write then read is bit-identical; sizes (about 1.44 MB per piece, about 8 KB lob); bad magic, version, or CRC refused with an alert (MANUAL preset only, G20); one `float[]`, no boxing | SURFACE |
| **`ShotSurfaceHashTest`**: the header stores every input value and their SHA-256 `inputHash`; the solver uses the stored values; a mismatch at INIT posts a rebuild in practice and, under `MATCH_LOCK`, raises the WARNING "Saved shot tuning not applied: write it to code or clear it", uses the committed surface, and leaves scoring on (never FATAL, ARCHITECTURE.md 9.3) | SURFACE |
| **`AssetHashTest`**: each committed `assets/queenbee/shot-*.bin` header hash equals the hash of the current inputs, else it fails with "shot-pollen.bin is stale: run ./gradlew buildShotSurface" (CONFIG-GEN.md C14) | SURFACE |
| **`ShotSurfaceRebuildTest`**: every trigger (Cd, clScale, spin decay, spinEta, mass, diameter, event air, Sspin0 change over 0.003) posts one rebuild; never while AUTO or TeleOp is RUNNING; START cancels and keeps the old surface; the next INIT resumes from the first unfinished row; `SURFACE_REBUILDING` from post to swap; the swap only at a loop boundary, as a logged `WorkerInputs` value; never under `MATCH_LOCK` | SURFACE |
| **`MailboxTest`**, **`ComputeWorkerTest`**: sequence-number publish never torn; lowest priority for the rebuild; cancel checked between rows; the inline mode (sim and replay) gives the same bytes as the thread | SURFACE |
| **`ApertureCheckTest`**: each of the 6 make conditions of SHOT-PHYSICS.md 7.2 alone; the projected-polygon margins match the 7.2 table within 1 mm; the FLOWER cylinder window per descent matches the 7.5 thin-edge formula; `bestAimPoint` at INIT | SOLVE |
| **`HiveModelTest`** (extended): `target(...)` gives our alliance's up CELL per tilt state, flips after a TIP, aim point from `FieldConfig` plus `AIM_BIAS_LONG_M`, frame legs as obstacles; the opponent's CELL is never a target (G417) | SOLVE |
| **`FlowerTargetTest`**: the cylinder from `FieldConfig` keys only; a NECTAR arc within 0.15 m of a FLOWER axis below z 0.70 m before the unlock is `RULE_LOCK` / `FLOWER_PATH_CONFLICT`; the lob refused while the ring depth is unmeasured or the bench gate is unrecorded (G8) | SOLVE |
| **`MovingShotGalileanTest`**: 200 cases (1.0 to 3.5 m, 0 to 1.5 m/s in 8 directions, yaw -90 to +90 deg/s) cross the CELL plane within 10 mm of the aim point | SOLVE |
| **`MovingShotNewtonCrossCheckTest`**: the vector solve against the flight-time Newton iteration (kept only in this test) within **1 cm** | SOLVE |
| **`MovingShotFeasibilityTest`**, **`ShotRefusalTest`**: hood outside 45 to 80, wheel out of range, turret past a soft limit, entry angle low, each alone gives `NO_SOLUTION` with its `NoShotReason` bit; out of range is refused, never clamped | SOLVE |
| **`MovingShotSolverTest`**: 7 warm and 16 cold candidates plus 2 golden-section steps; the 3-pass release fixed point; hysteresis 0.10; snaps; the feed-window latch; the lead dead zone; run A nudge clamps (+/-1.5%, +/-0.5 deg, `NUDGE_TAU` 0.15 s); the UNKNOWN path (both pieces, mean wheel, one run B each); lift advice every 8th loop and never on a cold or UNKNOWN loop | SOLVE |
| **`ReleasePredictionTest`** (within 1 mm, using the logged `readToWriteS`), **`TurretRateFeedforwardTest`** (within 1% of a numeric derivative of the turret point's bearing), **`DriftLeadAgreementTest`** (vector method and drift-time lead within 1 cm at 0.5 m/s sideways), **`ShotCheckSplitTest`** (run A and run B) | SOLVE |
| **`ShotUncertaintyTest`**: the sigma budget of 11.2; the 8-point Gauss-Legendre P(make) over at most 4 pieces against a 200k-sample Monte Carlo within 0.01 | SOLVE |
| **`FireGateTest`**: **every `FireReason` of SHOT-PHYSICS.md 12.4 alone blocks and is logged, with its sub-reason**; the geometric-mean confidence; `HOLD_FIRE` always wins; the mode thresholds (AUTO_SCORE 85 / 0.80, keep 0.75; AIM_ASSIST 0.50; AUTO 0.75); volley hysteresis; turret on-target 1.0 / 1.5 deg; `UNCALIBRATED` before C2 for AUTO_SCORE and AUTO; the hand shot's listed gates including `NO_RECENT_FIX` (A12); an UNKNOWN ball only when both piece checks pass; the lob hood exception at the 80 deg stop | SOLVE |
| **`FireGateSourceLossTest`**: each sensor-fed term (fix age, pose trust, wheel observer, turret, hood feedback, lift, IMU tilt and rate, S2) refuses when stale, missing, faulted, or non-finite (NaN and infinity included); `TILTED` and `ROCKING` fail closed | SOLVE |
| **`FireOverrideScopeTest`**: each override clears exactly one named reason (`HAND_SHOT_IGNORES_FIX` clears only `NO_RECENT_FIX`) | SOLVE |
| **`CameraRelativeAimTest`**: with the fused pose untrusted and our CELL's tags fresh (0.15 s), both aim paths reach the same aim point within 1 mm (default and changed `hive.aimZ` and `AIM_BIAS_LONG_M`); aim within 0.5 deg of truth; `CAM_AIM_MIN_P` 0.90 used; mid-tip blocks; the live cross-check (`AIM_XCHECK_DEG` 1.5, 0.10 m) | SOLVE |
| **`ShotTrimTest`** (bounded, rate-limited, logged, keyed by piece, lift, and range bin, frozen under `MATCH_LOCK`, applied exactly once: the trimmed check equals the truth crossing within 1 mm), **`ShotArcTest`** (60 points equally spaced in time to the plane or the floor, each within 1 mm of `FlightModel`), **`ShotRulesTest`** (G410, G417, G403, G404 windows) | SOLVE |
| **`ShotDeterminismTest`**: two runs of 500 scripted loops give bit-identical solutions and gate records (`StrictMath`) | SOLVE |
| **`ShotOpCountTest`** (exact, hard): surface lookups at most 72 (worst `busy-shot-unknown-cold` 63), RK4 steps at most 500, derivative calls at most 2,000, transcendental calls at most 120 plus 96 per P(make) integral, at most 2 integrals; **`ShotZeroAllocTest`**: 0 bytes per solve, check, gate, and arc after warm-up; **`ShotSolveTimingTest`** (`qb.timing`): laptop p95 125 us or less (CI 375 us) | SOLVE |
| **`TruthLaunchTest`**, **`TruthFlightTest`** (0.5 ms truth against `FlightModel` with the same coefficients within 0.1 mm), **`CellContactTest`** (grip-or-slide rule; the swept test) | SIM |
| **`ShotSimValidationTest`**: V1 (crossings within 10 mm over 2,000 shots), V2 (P(make) calibration within 5 points per bin), V3 (model error: at least 80% made after 30 calibration shots, refusals not guesses), V8 (launch reduction: 3 mm mean, 10 mm worst [TUNE]), V9 (contact and drain known answers; no tunneling in 10,000 fast hits); small seeds in CI | SIM |
| **`ShotFitTest`**: synthetic tracked points with pixel noise; the fit recovers Cd within 0.02, clScale within 0.2, eta within 1% | SIM |
| **`RobotShotWiringTest`**: step 8 runs `ShotStep` after localization; `ShotInputs` built once per loop; the solution and gate record logged every loop; no gate command written in M4; `poseTrusted` false (heading SUSPECT, `HEADING_DISAGREE` hold, Pinpoint lost) refuses the field-frame aim and allows only camera-relative aim; `loc.setGoalCell` follows the armed target; the INIT line shows the shot-surface state | CORE phase B |
| **`CpuBudgetTest`** (the shot row 1.0 ms with the hub factor; the "SHOT is `stepNothing`" assertion replaced), **`ZeroAllocTest`** and **`BudgetHarness`** with `busy-shot-unknown-cold` and `shot-moving` scenarios | CORE phase B |

### 1.2 Sim gates (seeded; the grid tests run once `ShotSimGate.WIRED` is true, phase B)

| Gate | Package |
|---|---|
| **`ShotRigOracleTest`**: the shot rig with a perfect-knowledge oracle policy makes at least 98% of still shots in the nominal world (proves the rig, not the solver) | SIM |
| **`shots-still-grid`**: 1.0 to 3.5 m, nominal world, 200 shots per piece through the robot's solver and gate: **90% or more** score [est] | SIM (case), CORE phase B (wiring) |
| **`shots-moving-grid`**: the starting caps 0.5 m/s and 60 deg/s: **80% or more** score [est] | SIM (case), CORE phase B (wiring) |
| **`shots-mismatch`** (nightly, `-Pqb.simSet=nightly`): hit rate, refusal mix, and trim drift reported, no gate | SIM |
| **Goldens**: `ReplayParityTest` bit for bit with the shot step running (surface from the committed asset); the M1 to M3 goldens re-recorded once (new `WorkerInputs` fields and tunables) with a reason | CORE phase B |

### 1.3 Closing gates (CORE phase B)

Every M1 to M3 test still green; `python tools/qbdata/emit.py --check`; `python tools/kinetic/pin.py --check`;
nothing under `QueenBee/**/com/kinetic` or `docs/design/` changed; `python tools/guards/check_public.py` clean except
the one existing pinned-Kinetic warning (`KineticProject.java`); no field-CAD number and no endgame-flower number in
any tracked file; `sh tools/precheck` green; `docs/m4/SHOT-MEASURE.md` written; `docs/m4/M4-REPORT.md` written.

## 2. Start state, order of work, and ownership

**Start state.** `main` at `343be98` with M2 and M3 staged, not committed. **Commit M2 and M3 first** (the main
session); M4 starts from that commit. The M2 shared-file warning stands: `sim/MatchRunner`, `SimWorld`, `GoldenRuns`,
`arch/ArchitectureTest`, and `budget/*` are edited by several milestones; M4's sim work lives in a new
`sim/shot/` package so it never edits them in the parallel phase.

```
CORE phase A (serial: contracts + physics)  ->  SURFACE \
                                                SOLVE    >  (parallel, disjoint files)  ->  CORE phase B (serial)
                                                SIM     /
```

1. **CORE phase A** (section 3): the shared shot types (`ShotInputs`, `ShotSolution`, `ShotTarget`, `ShotParams`,
   `FireMode`, `FireReason`, `NoShotReason`, `FireReasons`), the physics of M4a (`BallSpec`, `AirSpec`,
   `FlightModel`, `LaunchModel`, `ReleaseGeometry`, `KickerFeed`, `WheelSpeedObserver`), the in-memory surface of M4b
   (`SurfaceGrid`, `ShotSurface`, `ShotSurfaceBuilder`), `math/Vec3` and `math/NormalCdf`, `QbTuning.Shot`, the new
   field keys, the Gradle properties and the `buildShotSurface` task, and `ShotSimGate`. Ends green. The main
   session commits it. Physics sits in phase A because SURFACE, SOLVE, and SIM all compile against it.
2. **SURFACE**, **SOLVE**, and **SIM** start from that commit, each in its own git worktree inside `code/`
   (`code/.worktrees/m4-surface`, `m4-solve`, `m4-sim`; copy `QueenBee/local.properties` into each). Workers never
   commit; the main session merges each diff. **Review and merge SOLVE's `FireGate` first** (the hand-shot gates are
   bring-up relevant). The three packages talk only through CORE's types: SOLVE takes a `ShotSurface` object (not a
   file), SIM drives shots through its own `ShotPolicy` interface, SURFACE never calls the solver.
3. **CORE phase B** (section 7) runs after the three merges: `ShotStep` in `Robot` step 8, retiring the skeleton shot
   classes, `ShotSimGate.WIRED = true`, the budget scenarios, golden re-records, and the report.

Handoffs: a package that needs a change in another package's file writes it to `docs/m4/handoffs-<package>.md`;
CORE phase B applies them.

## 3. CORE phase A: the contracts and the physics (serial, first)

`generated/*`, `docs/config-report.md`, `docs/HARDWARE.md`, `QueenBee/robot-config/QueenBee.xml`, and
`assets/kinetic/kinetic.project.json` change only through `emit.py` (never by hand). No package edits
`QueenBee/**/com/kinetic/**`, `docs/design/**`, `data/fieldlab.json`, `data/measured.json`, or any CAD file.

### 3.1 Shared shot types (`shot/`, pure, SI, preallocated)

- `ShotInputs` (SHOT-PHYSICS.md 9.2): built once per loop in step 8, filled in place: pose, velocity, acceleration,
  yaw rate, pose sigmas and trust, fix age, heading-suspect flag; turret angle, rate, zero valid, soft-limit room;
  hood angle, feedback valid, stall-release flag; observer wheel speed and its age; lift height, speed, zero known;
  head ball type and staged flag, gate phase and fault (M5 sources, fail closed until then, G4); HIVE tilt state and
  mid-tip; IMU tilt and rate with sample age; `readToWriteS`; loop overrun, EH lost, battery; hold-fire; match phase
  and time left; surface rebuilding; the latest own-CELL tag vector and capture time (camera-relative aim, G27).
  `validate()` marks every non-finite sensor-fed value as missing (AUTO-SPIN lesson: no NaN reaches the solver).
- `ShotSolution` (SHOT-PHYSICS.md 19): feasible, `NoShotReason` bits, target piece, elevation, wheel command, hood and
  turret setpoints, turret feedforward, release point and time, predicted crossing and margins, P(make), confidence,
  lift-advice score, nudge state; `write(LogRecord)` and `read` (about 150 bytes).
- `ShotTarget`: aim point, normal, width and height axes, the opening polygon (at most 5 points) or the FLOWER cylinder
  (radius, top z, depth), obstacles (at most 8 capsules), approach limit; preallocated.
- `ShotParams`: every value the solver, check, gate, aperture, and trims read (G14), filled each loop by `ShotStep`
  from `TuningView` slots; `ShotParams.defaults()` from `QbTuning.Shot` for tests.
- `FireMode` (AUTO_SCORE, AIM_ASSIST, MANUAL, HAND_SHOT, AUTO), `FireReason` (all 26 names of 12.4, each with an
  `int` code), `NoShotReason` (the 14 bits of 9.7), `FireReasons` (blocking set, first reason, sub-reason, confidence
  terms; no allocation).

### 3.2 Physics (M4a) and the in-memory surface (M4b part)

| Class | Spec | Key behavior |
|---|---|---|
| `BallSpec`, `AirSpec` | 4, 6.4 | `BallSpec.of(piece, ShotParams)`: mass, diameter, inertia factor, Cd, clScale (0 ships), spin decay, buoyancy; diameters from `FieldConfig.PIECE_*_DIAMETER_M` (manual 9.8), mass [est] until P1; `AirSpec.fromEvent(elevationM, tempC, g)` |
| `FlightModel`, `Crossing` | 6 | RK4 on a 6-state array, drag plus Magnus plus buoyancy, `StrictMath`; `setLaunch`, `runToPlane` (Hermite crossing, 3 secant steps), `sampleArc`, `lastStepCount`; caps 250 steps per run; zero allocation |
| `LaunchModel`, `KickerFeed` | 5.2, 5.3, 5.8 | `idealExit449` (fixture tests), the reduced eta model with the feed-speed term (eta0 to eta4), `exitSpeed`, `wheelFor` (quadratic plus 2 Newton), `spinRadPerS`; G and wheel sizes from `QbConfig.Shooter` (G10) |
| `ReleaseGeometry` | 5.5 | `pointInField(hoodDeg, liftM, turretRad, pose, out)` from the `QbConfig.ShotGeometry` tables; `leverFromTurretAxis` |
| `WheelSpeedObserver` | 5.4 | 2-state filter on the main-shaft counts, `predictAtRelease`, input age; replaces nothing yet (`subsystems/FlywheelSpeed` stays for Kinetic control) |
| `SurfaceGrid`, `ShotSurface`, `SurfaceSample`, `ShotSurfaceBuilder` | 8.1, 8.2, 8.4 | the HIVE grid and the lob grid (elevation 73 to 82, range 0.25 to 0.60 m, height -0.10 to +0.20 m); 6 float32 fields; `lookup` (Catmull-Rom in elevation, bilinear R and dz, NaN corner = `OUT_OF_SURFACE`, no extrapolation); `inputBlock`, `inputHash` (SHA-256), `contentCrc` (CRC-32); deterministic chunked build by elevation row with a cancel flag |
| `math/Vec3`, `math/NormalCdf` | 9, 12.1 | plain mutable vector helpers; A&S 26.2.17 |

### 3.3 Tunables (`config/QbTuning.Shot`)

Every gain of SHOT-PHYSICS.md 19 with its start value, range, and mark (`// TUNE`, `// MEASURE`, `// VERIFY`):
`CD_*`, `CL_SCALE_*`, `SPIN_DECAY_TAU_S`, mass and diameter spreads, `ETA0_*` (18T starting values, S3), `ETA1_*` to
`ETA4_*`, `SPIN_ETA_*`, `DALPHA_*` (carrying `@TunedAgainst(RELEASE_OFFSETS)` from phase B, G16), `DPSI`,
`CMD_TO_RELEASE_*`, `EVENT_ELEVATION_M`, `EVENT_TEMP_C`, `EVENT_G`, `AIM_BIAS_LONG_M`, `BETA_MIN_DEG`,
`DESCENT_MIN_DEG`, `DESCENT_MAX_DEG`, `ARRIVE_MAX_MPS`, `APPROACH_LIMIT_DEG`, the sigma defaults, `FIX_MAX_AGE_S`,
`AUTO_FIRE_MIN_CONF`, `AUTO_FIRE_MIN_P`, `AUTO_FIRE_KEEP_P`, `ASSIST_MIN_P`, `AUTO_MIN_P`, `CAM_AIM_MIN_P`,
`CAM_AIM_MAX_AGE_S`, `AIM_XCHECK_DEG`, `TURRET_ON_ENTER_DEG`, `TURRET_ON_STAY_DEG`, `VOLLEY_GAP_S`, `TILT_FIRE_MAX_DEG`,
`SOTM_*`, `NUDGE_TAU_S`, the trim bounds and tables, `LOB_DESCENT_MIN_DEG`, `FLOWER_UNLOCK_MARGIN_S`,
`FLOWER_LOB_ENABLED` (true, the user 2026-12-12), `LOB_BENCH_PASSED` (false, [MEASURE] F2, G8), `CAL_STAGE` (0 = C0,
G2), `HAND_SHOT_IGNORES_FIX` (false, A12), `SURFACE_REBUILD_ENABLED` (true; ignored under `MATCH_LOCK`), and the
hand-shot presets `PRESET_*` (wheel speed and hood per piece [TUNE], G16). Lob numbers that depend on the dock seat
carry [VERIFY SHOVEL-v2].

### 3.4 Field data, build, and state

- `data/field.json` gains (G6), each with a manual citation or a `measure` flag: `hive.cellOpeningWidth` and
  `hive.cellOpeningPeak` (manual 9.6), `hive.cellDepth` (9.6), `hive.cellLipZ` (FAC 1.13), `hive.cellOpeningSide`
  ([MEASURE], third-party planning placeholder, no manual basis), `hive.cellOpeningTilt` ([MEASURE], the 60 deg
  assumption of SHOT-PHYSICS.md 7.1, no manual basis), `flower.backstopHeight` (manual 9.7), and
  `flower.topRingDepth` ([MEASURE], placeholder 0 = thin edge, no manual basis). `python tools/qbdata/emit.py`
  regenerates `FieldConfig` (`UNMEASURED_COUNT` grows by the 3 [MEASURE] keys) and the other emit outputs;
  `docs/FIELD-MEASURE.md` gains a row per new key (how to measure it on our full field). Never a field-CAD value. If
  the guard flags a manual value, its `MANUAL_VALUES_IN` entry is added in `tools/guards/check_public.py` with the
  manual section, nothing else.
- `QueenBee/TeamCode/build.gradle`: `systemProperty` `qb.writeShotSurface` and `qb.shotFitDir`; a `buildShotSurface`
  task (a `Test` task on the unit-test classpath that runs `ShotSurfaceWriter` with `qb.writeShotSurface=true`,
  `failOnNoMatchingTests = false` until SURFACE lands) (G12).
- `io/WorkerInputs`: the surface fields (job seq, piece, `inputHash` prefix, `contentCrc`, swapped this loop, rows done).
- `RobotState.shot` (`ShotSolution`) and `RobotState.fire` (`FireReasons`).
- `sim/shot/ShotSimGate` (test tree): `WIRED = false` until phase B (G17).

### 3.5 CORE phase A tests

The CORE rows of 1.1 (physics, surface accuracy and shape, `NormalCdfTest`, `Vec3Test`, `ShotSolutionLogTest`,
`InputsRoundTripTest`, `MatchDefaultsTest`), with `T/shot/ShotFixtures` (surfaces built once per test JVM, a
coarse fixture grid for fast tests and the full grid for the accuracy gate).

## 4. SURFACE: files, loading, the hash rule, and the worker (parallel)

| Class | Spec | Key behavior |
|---|---|---|
| `ShotSurfaceFile` | 8.3 | `QBSHOT1` little-endian header (version, piece, three grids, the full input block, `inputHash`, `contentCrc`, builder version), then `float[]` in [thetaG][dz][R][field] order; write and read |
| `ShotSurfaceLoader` | 8.3 | `load(InputStream, BallSpec, AirSpec)`, `matches(...)`; CRC and size checks; no boxing; a failed load raises an alert and gives no surface (MANUAL preset only, G20) |
| `ShotSurfaceRebuild` | 8.2, ARCH 9.3 | the one rebuild rule; trigger detection on the input block; `MATCH_LOCK` WARNING path (the alert text of 1.1, the committed surface used, scoring on); `SURFACE_REBUILDING`; the swap at a loop boundary through `WorkerInputs`; `MATCH_LOCK` is injected (`boolean matchLock`) so both branches are tested |
| `core/Mailbox`, `core/ComputeWorker` | ARCH 5.2 | minimal versions (G3): a lock-free triple buffer published by sequence number; one worker thread with two priorities (plan slot reserved for M6, rebuild lowest), cancel flag, and an inline mode for sim and replay |
| Assets | 8.3 | `assets/queenbee/shot-pollen.bin`, `shot-nectar.bin`, `shot-lob.bin`, written by `./gradlew buildShotSurface` (G12, G25) |

Tests: the SURFACE rows of 1.1, `ShotSurfaceWriter` (the `buildShotSurface` entry, skipped unless
`qb.writeShotSurface=true`), and `WorkerBudgetTest` (rebuild time measured and reported, not gated).

## 5. SOLVE: targets, solver, uncertainty, gate, aim, trims, arc (parallel; `FireGate` reviewed first)

| Class | Spec | Notes |
|---|---|---|
| `game/HiveModel` (extended) | 7.1, 7.4 | `target(alliance, ShotTarget out)` for our up CELL in the believed tilt state; aim point from `FieldConfig` (`HIVE_AIM_Z_M`, `HIVE_AIM_OUT_M`) plus `AIM_BIAS_LONG_M`; polygon from the new CELL keys; legs from `HIVE_FRAME_*` and `HIVE_LEG_SIZE_M` (G7); the tag-to-aim offset of 7.4 |
| `FlowerTarget` | 7.5 | the lob cylinder from `FLOWER_TOP_OPENING_M`, `FLOWER_TOP_RING_TOP_M`, `flower.topRingDepth`, and the backstop; the FLOWER axes from `FieldConfig`; `FLOWER_PATH_CONFLICT` (0.15 m, z 0.70 m) |
| `ApertureCheck` | 7.2, 7.5 | `evaluate` (6 conditions, signed margins `mLat+/-`, `mVert+/-`), cylinder case, `bestAimPoint` at INIT |
| `MovingShotSolver` | 9, 10 | the field-frame vector method; release prediction over tau; the 3-pass fixed point; warm and cold candidates; robustness score; hysteresis and snaps; turret feedforward from the turret point; feed-window latch; lead dead zone; trims applied once; run A and run B (`verify`); the UNKNOWN path; lift advice; `swapSurface` at a loop boundary; one instance per thread |
| `ShotUncertainty` | 11.2, 12.1 | the sigma budget; P(make) by 8-point Gauss-Legendre over at most 4 pieces |
| `FireGate` (adapts skeleton `FireControl`) | 12 | `evaluate(ShotInputs, ShotSolution, FireMode, minP, FireReasons)`; every reason of 12.4, fail closed; thresholds and hysteresis by mode; the hand-shot gate list; the lob hood exception; `UNCALIBRATED` sub-reasons `STAGE`, `LOB_BENCH`, `RING_DEPTH`; `NO_RECENT_FIX` sub-reason `POSE_UNTRUSTED` when only an untrusted pose and no camera aim exist (G23) |
| `CameraRelativeAim` | 11.3, 11.4 | `aimVector` from the fresh own-CELL tag vector through turret and lift, pushed forward by odometry motion; the live cross-check |
| `ShotRules` | 7.5, 12.4 | the shot's rule locks (G410 with `FLOWER_UNLOCK_MARGIN_S`, G417, G403 and G404 windows) until M5's `RuleGuards` absorbs them (G5) |
| `ShotTrim`, `ShotRecord`, `ShotArc`, `DriftLead` | 15, 18, 10.1 | trims (frozen under `MATCH_LOCK`), the per-shot record, the 60-point arc (`float[180]`), the MANUAL drift-time lead |

Tests: the SOLVE rows of 1.1, with a test-only `NewtonFlightTimeSolver` for the 1 cm cross-check.

## 6. SIM: truth sim, Monte Carlo, the fit, and the measurement procedures (parallel)

- `sim/shot/`: `TruthLaunch` (449 with feed speed, per-ball draws, slip limit, release scatter), `TruthFlight` (0.5 ms,
  true coefficients drawn per ball, never the robot's fitted ones), `CellContact` (rims, cup, impulse bounce, swept
  test; the FLOWER cylinder and backstop), `ShotTruthWorld` (the true-world draws of TEST-PLAN.md 6.4),
  `ShotMonteCarlo`, `ShotRig` (scripted robot kinematics plus sensor noise feeding a `ShotPolicy`), `ShotPolicy` (the
  interface the rig calls), `OraclePolicy`, `ShotScenarios` (`shots-still-grid`, `shots-moving-grid`,
  `shots-mismatch`).
- `shotfit/` (test tree, G13): `ShotFit` (Levenberg-Marquardt over tracked points with the same `FlightModel` at
  0.5 ms) and `ShotFitCli` (reads `qb.shotFitDir`); `data/shotfit/README.md` (the point-table format; no video, S2).
- `docs/m4/SHOT-MEASURE.md`: the team's measurement procedures for the full field (section 6.1).
- Tests: the SIM rows of 1.1 and 1.2; the grid tests call `Assume.assumeTrue(ShotSimGate.WIRED)` until phase B.
  Truth stays in the sim (`SimTruthIsolationTest` keeps passing).

### 6.1 What `SHOT-MEASURE.md` holds

The SHOT-PHYSICS.md appendix A to D procedures, rewritten for our full field and current hardware, each with tools,
steps, checks, acceptance, the data sheet, and where the numbers go today (`QbTuning.Shot`, `data/field.json` with
`docs/FIELD-MEASURE.md`, or `data/shotfit/`; the `measured.json` shot block once it exists, G1): P1 ball mass and size
and P2 squish and bounce (C0, now, no robot); P2 bounce also on a real CELL cup and a real FLOWER ring; P3 part 2 ball
flight at 240 fps with any launcher, the StarterBot included (S1) and P5 tall drop (C1); P3 part 1, P4 spin-up and
spin-down with Kinetic's flywheel tools, P4b observer error, P4c servo frame, and P6 LED sync (C2, Queen Bee on blocks,
in the 4414 bring-up order of 17.1); P7 make maps on our real HIVE (5 spots, 10 shots per piece, lift down then
raised) (C3); P8 the moving ladder on the field (C4); the F2 lob bench gate (20 lobs at the dock pose on a real FLOWER,
80% or more, backstop catch checked) [VERIFY SHOVEL-v2]; and the field items the shot reads: the CELL opening plane
tilt, side height, lip height, and aim point (`hive.aimZ`, `hive.aimOut`), the FLOWER ring depth and whether its inner
face is continuous, the backstop height and arc, and the event air (elevation and temperature). Safety rules of the
appendices (nobody in the shot line, glasses, user present for anything that moves, nothing at an event), the refit
triggers of 17.5, and the rule that no number from the official field CAD is ever written down.

## 7. CORE phase B: wiring and closing (serial, last)

1. `shot/ShotStep` (new): fills `ShotParams` from `TuningView` slots, builds `ShotInputs` (validated), runs the
   observer, `HiveModel.target`, the solver and check, `FireGate` for the current mode, and `ShotArc` every 5th loop;
   writes `RobotState.shot` and `RobotState.fire`; posts and swaps surfaces through `ShotSurfaceRebuild`; calls
   `loc.setGoalCell(hive, cell)` when the armed target changes (M3 handoff, G22). `Robot` step 8 runs it; the INIT
   lines gain "Shot surface: OK / stale (WARNING) / rebuilding / failed". Compute-only: no gate command (G4).
2. Retire the skeleton (G16): `shot/{AimSolver,ShotSelector,ShotTable,FireControl}.java` and
   `T/shot/{ShotTableTest,FireControlTest}.java`; `FireGate` takes `FireControl`'s `@PortedFrom` (ADAPT);
   `QbTuning.Shooter.SHOT_TABLE*` removed; `@TunedAgainst(RELEASE_OFFSETS)` moved to `DALPHA_*`; `SoftLimitsTest`
   checks the hood limits through `MovingShotFeasibilityTest`'s path instead of `ShotSelector`; the two
   `TunableReadsTest` rows removed; `TunedAgainstTest` updated. The deletions are listed for the main session.
3. `sim/shot/SolverPolicy` (the `ShotPolicy` adapter over `MovingShotSolver` and `FireGate`) and
   `ShotSimGate.WIRED = true`; run the whole suite, the PR sim set, and once the nightly set.
4. Budgets: `BudgetHarness` gains `busy-shot-unknown-cold` and `shot-moving`; `CpuBudgetTest` and `ZeroAllocTest`
   cover them (G19). Replay: `ReplayHarness` rebuilds a surface from a logged input block when a log carries a swap
   (SHOT-PHYSICS.md 13). Re-record the goldens and the tx golden with `-PupdateGolden` and `-PupdateTxGolden` and a
   reason.
5. Kinetic: scalar `Shot/*` topics and `Shot/Arc3d` every 5th loop through `telemetry/Publisher` when competition
   mode is off; if `Publisher` has no array put, the arc topic is a handoff to M8 (G24).
6. `docs/m4/M4-REPORT.md`: results, sim hit rates, op counts and times, deviations, and the open items.

## 8. Packages and file ownership

Paths are relative to `code/`. `M/` = `QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`,
`T/` = `QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/`. A file belongs to exactly one package.

| Package | Files |
|---|---|
| **CORE** (phase A, then phase B) | A: `M/shot/{ShotInputs,ShotSolution,ShotTarget,ShotParams,FireMode,FireReason,NoShotReason,FireReasons,BallSpec,AirSpec,FlightModel,Crossing,LaunchModel,KickerFeed,ReleaseGeometry,WheelSpeedObserver,SurfaceGrid,ShotSurface,SurfaceSample,ShotSurfaceBuilder}.java`; `M/math/{Vec3,NormalCdf}.java`; `M/config/QbTuning.java`; `M/io/WorkerInputs.java`; `M/RobotState.java`; `M/config/generated/{FieldConfig,QbConfig,Ports,ClearanceMap}.java` (regenerated); `T/config/generated/GoldenPoses.java` (regenerated); `QueenBee/robot-config/QueenBee.xml` (regenerated); `QueenBee/TeamCode/src/main/assets/kinetic/kinetic.project.json` (regenerated); `docs/HARDWARE.md`; `docs/config-report.md`; `data/field.json`; `docs/FIELD-MEASURE.md`; `tools/guards/check_public.py` (manual allowlist only, if needed); `QueenBee/TeamCode/build.gradle`; `T/shot/{FlightModelNoAirTest,FlightModelTerminalTest,FlightModelEnergyTest,FlightModelStepTest,FlightModelSensitivityTest,MagnusTest,LaunchModelTest,LaunchEnergyPropertyTest,ReleaseGeometryTest,WheelSpeedObserverTest,ShotSurfaceAccuracyTest,ShotSurfaceShapeTest,ShotSolutionLogTest,ShotFixtures}.java`; `T/math/{Vec3Test,NormalCdfTest}.java`; `T/arch/{InputsRoundTripTest,MatchDefaultsTest}.java`; `T/sim/shot/ShotSimGate.java`. B: `M/Robot.java`; `M/shot/ShotStep.java`; `M/shot/{AimSolver,ShotSelector,ShotTable,FireControl}.java` (removed); `T/shot/{ShotTableTest,FireControlTest}.java` (removed); `T/shot/RobotShotWiringTest.java`; `T/sim/shot/SolverPolicy.java`; `T/core/SoftLimitsTest.java`; `T/arch/TunableReadsTest.java`; `T/config/TunedAgainstTest.java`; `T/budget/{BudgetHarness,CpuBudgetTest,ZeroAllocTest}.java`; `T/replay/ReplayHarness.java`; `QueenBee/TeamCode/src/test/resources/replay/**`; `QueenBee/TeamCode/src/test/resources/budget/**`; `docs/m4/M4-REPORT.md`; `docs/m4/handoffs-core.md` |
| **SURFACE** | `M/shot/{ShotSurfaceFile,ShotSurfaceLoader,ShotSurfaceRebuild}.java`; `M/core/{Mailbox,ComputeWorker}.java`; `QueenBee/TeamCode/src/main/assets/queenbee/{shot-pollen.bin,shot-nectar.bin,shot-lob.bin}`; `T/shot/{ShotSurfaceWriter,ShotSurfaceLoaderTest,ShotSurfaceHashTest,ShotSurfaceRebuildTest}.java`; `T/config/AssetHashTest.java`; `T/core/{MailboxTest,ComputeWorkerTest}.java`; `T/budget/WorkerBudgetTest.java`; `docs/m4/handoffs-surface.md` |
| **SOLVE** | `M/game/HiveModel.java`; `M/shot/{FlowerTarget,ApertureCheck,MovingShotSolver,ShotUncertainty,FireGate,CameraRelativeAim,ShotRules,ShotTrim,ShotRecord,ShotArc,DriftLead}.java`; `T/game/HiveModelTest.java`; `T/shot/{FlowerTargetTest,ApertureCheckTest,MovingShotGalileanTest,MovingShotNewtonCrossCheckTest,NewtonFlightTimeSolver,MovingShotFeasibilityTest,ShotRefusalTest,MovingShotSolverTest,ReleasePredictionTest,TurretRateFeedforwardTest,DriftLeadAgreementTest,ShotCheckSplitTest,ShotUncertaintyTest,FireGateTest,FireGateSourceLossTest,FireOverrideScopeTest,CameraRelativeAimTest,ShotTrimTest,ShotArcTest,ShotRulesTest,ShotDeterminismTest,ShotOpCountTest,ShotZeroAllocTest,ShotSolveTimingTest}.java`; `docs/m4/handoffs-solve.md` |
| **SIM** | `T/sim/shot/{TruthLaunch,TruthFlight,CellContact,ShotTruthWorld,ShotMonteCarlo,ShotRig,ShotPolicy,OraclePolicy,ShotScenarios}.java`; `T/sim/shot/{TruthLaunchTest,TruthFlightTest,CellContactTest,ShotSimValidationTest,ShotRigOracleTest,ShotSimGridTest,ShotMismatchReportTest}.java`; `T/shotfit/{ShotFit,ShotFitCli,ShotFitTest}.java`; `QueenBee/TeamCode/src/test/resources/shotfit/**`; `data/shotfit/README.md`; `docs/m4/SHOT-MEASURE.md`; `docs/m4/handoffs-sim.md` |

## 9. Design gaps and the choices made

| # | Where | What the design says | Choice for M4 | Why |
|---|---|---|---|---|
| G1 | SHOT-PHYSICS.md 17.3, 17.4 | Fitted values go into a `measured.json` `shot` block; `emit.py` makes the `QbTuning` defaults | M4 keeps every shot value in `QbTuning.Shot` with [est] or [MEASURE] marks; the `shot` block and its emit records (C6) are added when the first P1 data arrive | `measured.json` is empty and emit needs a config record per value; the values must be live-tunable anyway (a change posts a rebuild) |
| G2 | 12.3 | AUTO_SCORE unlocks when `measured.json` records C2 | `Shot.CAL_STAGE` (0 = C0) [MEASURE]; `UNCALIBRATED` reads it | Same reason as G1; under `MATCH_LOCK` it is a code constant |
| G3 | ARCH 5.2, SHOT-PHYSICS.md 13 | Rebuild on `ComputeWorker` through the `Mailbox` | SURFACE builds minimal `Mailbox` and `ComputeWorker` (two priorities, cancel flag, inline mode); M6 extends them for the planner | Neither exists yet; the rebuild rule needs them |
| G4 | ARCH 10, 22 M5 | `FireMachine`, `IndexMachine`, `GateCrank`, `LiftMachine` feed the gate | M4 runs `ShotStep` compute-only; their `ShotInputs` fields fail closed (no ball staged, lift state unknown refuses, gate fault unknown refuses) | They are M5; the gate's logic is fully tested now with scripted inputs |
| G5 | ARCH 21 `RuleGuards` | One rule class | `shot/ShotRules` holds the shot's checks (G410, G417, G403, G404); M5's `RuleGuards` absorbs it | `RuleGuards` is M5 |
| G6 | SHOT-PHYSICS.md 7.1, 7.5 | CELL opening, lip, plane tilt, side height; FLOWER ring depth and backstop | New `data/field.json` keys (3.4): manual 9.6 and 9.7 and FAC 1.13 values cited; side height, plane tilt, and ring depth as [MEASURE] placeholders with no manual basis, listed first in `FIELD-MEASURE.md` | Field values live in `field.json`; no field-CAD number may be used |
| G7 | 7.1 obstacles | Frame legs as capsules and center signs as boxes | Legs only (from `HIVE_FRAME_*` and `HIVE_LEG_SIZE_M`); signs are added when measured | The manual gives no sign size; the approach limit covers most sign paths |
| G8 | 7.5, TEST-PLAN.md 11.2 F2 | Lob on, after the bench gate; ring depth [MEASURE] | `FLOWER_LOB_ENABLED` true; the lob refused with `UNCALIBRATED` (`RING_DEPTH`, `LOB_BENCH`) until `flower.topRingDepth` is measured and `LOB_BENCH_PASSED` is set; the risk-aware planner (M7) gets the lob's P(make) | The thin-edge placeholder is an upper bound, so the lob fails closed until measured |
| G9 | 7.5 lob seat | Dock distance from the v1 stop; v2 sets it | The lob grid (0.25 to 0.60 m) covers either stop; `FlowerTarget` takes the docked pose as given; the shovel body is not an arc obstacle in M4 [VERIFY SHOVEL-v2]; no number from the shovel spec's FLOWER axis is written | SHOVEL-SPEC-v2 is provisional; `DockController` is M5 |
| G10 | 5.8 (S3) | 18T roller pulley decided | `LaunchModel` reads G from `QbConfig` (still the 16T CAD value); 18T starting etas in `QbTuning`; tests use the fixtures; the CAD approval changes `QbConfig` through emit [VERIFY CAD] | One source for each ratio; generated files are never hand-edited |
| G11 | 21 | Procedures move to `docs/procedures/` at M4a | `docs/m4/SHOT-MEASURE.md` (this milestone's task); the gate checklists of TEST-PLAN.md 11 stay for `docs/procedures/gates/` later | The task names the file; one home for the procedures |
| G12 | 8.2, 17.3 | `./gradlew buildShotSurface` | A `Test` task over the unit-test classpath running `ShotSurfaceWriter` with `qb.writeShotSurface=true`; fallback `testDebugUnitTest --tests "*ShotSurfaceWriter" -Pqb.writeShotSurface=true` | Reuses the existing test classpath and the property pattern of `qb.updateGolden` |
| G13 | 17.2 | `ShotFit` in `tools/shotfit` | Test source set package `shotfit`, sharing `FlightModel`; run by `ShotFitCli` with `qb.shotFitDir` | No new Gradle module; same code as the robot's model |
| G14 | ARCH 13, M1 `TunableReadsTest` | Loop logic reads tunables through `TuningView` | `ShotStep` fills `ShotParams` from slots each loop; solver, gate, and aperture read only `ShotParams` | Keeps `TunableReadsTest` strict and makes the parallel packages testable without the shadow |
| G15 | ARCH 24 item 12, README A12 | Hand-shot exemption from `NO_RECENT_FIX`? | No exemption: `HAND_SHOT_IGNORES_FIX` false, built so the user can flip it; `FireOverrideScopeTest` proves it clears only that reason | README default (no fix, no shot) |
| G16 | PORT-MAP 20, M0 N22 | Skeleton `AimSolver`, `ShotSelector`, `ShotTable` retire in M4; `FireControl` adapts into `FireGate`; `CheckTable` (B) | Retired in phase B; `SHOT_TABLE*` removed; `RELEASE_OFFSETS` stamp moves to `DALPHA_*`; the MANUAL preset is `Shot.PRESET_*`; `CheckTable` not built | `retireIn = "M4"`; the preset is what MANUAL fires before calibration |
| G17 | TEST-PLAN.md 6.10 | Shot sim gates in the match sim | Run on `ShotRig` (solver, gate, truth world, scripted kinematics) behind `ShotSimGate.WIRED`; full-loop shots arrive with M5's `FireMachine` | Firing is M5; the gates still test the solver against truth now |
| G18 | 9.6, 12.4 | A verify lane only if the hub forces it | The check runs in the loop; `VERIFY_STALE` exists and is raised only by a stale lane result, which a test forces | No hub numbers yet |
| G19 | TEST-PLAN.md 3.2 | `busy-shot-intake-wall` | M4 adds `busy-shot-unknown-cold` and `shot-moving`; the intake-wall scenario lands with M5's intake machines | It needs the intake |
| G20 | 8.3 | Polynomial fallback (B) | Not built; a failed load leaves the MANUAL preset only, with an alert | Priority B, after calibration |
| G21 | M3-REPORT | Single-CELL creep guard, `HiveModel` tip count | Not M4; `HIVE_TIPPING` uses the M3 mid-tip window | Open user decision; M5 |
| G22 | M3-REPORT | `loc.setGoalCell` needs an armed target | `ShotStep` calls it on a target change | Enables `PREFER_GOAL_TAGS` |
| G23 | AUTO-SPIN lessons, LOCALIZATION.md 6.6 | Fail closed on bad pose or heading | Untrusted pose (heading SUSPECT, `HEADING_DISAGREE` hold, Pinpoint lost) refuses the field-frame aim (`NO_RECENT_FIX` / `POSE_UNTRUSTED`); only camera-relative aim at `CAM_AIM_MIN_P`; `ShotInputs.validate` turns NaN and infinity into missing | M3 G11 left the pre-load allowance during a hold to M4; NaN never reaches the solver |
| G24 | TEST-PLAN.md 7, KINETIC-PLAN | `Shot/*` topics and the 3D shot view | Scalar topics and `Shot/Arc3d` (every 5th loop, not logged except at shots) in phase B; `ShotView`, `ShooterExitKinematicsTest`, `ArcMatchesTruthTest` are M8 | The view page is M8 |
| G25 | 8.3, 14 | 2.9 MB of committed surfaces | Committed (under the 5 MB per-file guard), re-written only when inputs change (`AssetHashTest`) | The robot never needs a rebuild to run |
| G26 | TEST-PLAN.md 3 | Hub factor | `CpuBudgetTest` uses the existing `HubFactor` (SHOT family, F 8 [est]); `QbHubBenchmark` is M9 | No hub data yet |
| G27 | 11.4 | Camera-relative vector | `ShotInputs` carries the latest own-CELL tag vector and capture time from localization; if `QbLocalizer` has no read-only accessor, phase B adds one (handoff) | Localization owns the tag solve |

## 10. Open decisions: the defaults M4 runs on

Every one is the README.md 6 (or ARCHITECTURE.md 24) default; the user may still change any.

| # | Default used | Where M4 uses it |
|---|---|---|
| A12, A27 (ARCH 24 item 12) | No fix, no shot, the hand shot included | `HAND_SHOT_IGNORES_FIX` = false (G15) |
| S4 (ARCH 24 item 18) | The lob holds the hood on its 80 deg hard stop | `FireGate` hood exception; lob surface to hood 80 |
| Lob, QA-02 (ARCH 24 item 34) | Lob ON | `FLOWER_LOB_ENABLED` = true, locked by G8 until measured |
| DEC-12 | Risk-aware endgame | M4 supplies the lob's P(make) and rule locks; the policy is M7 |
| S1 | StarterBot 240 fps shots count for C1 | `SHOT-MEASURE.md` P3 part 2 |
| S2 | Videos out of the repo; point tables only | `data/shotfit/README.md` |
| S3 | 18T roller pulley | starting etas (G10) |
| K4 (ARCH 24 item 22) | `BetaGuard` clamp stays; KB shots inside about 120 in | not changed |
| A2 | Hold-fire on D-pad left hold | `HOLD_FIRE` input (bindings are M5) |
| A6 | Timed gate crank with S2 re-phase | gate-phase inputs (M5) |
| ARCH 24 item 30 | Pass marks are estimates | 90% still, 80% moving [est] |
| F1, partner presets | Not touched by M4 | none |
| Shovel v2 | Provisional | [VERIFY SHOVEL-v2] on lob seat items (G9) |

## 11. What M4 does not build (and where it goes)

`FireMachine`, `GateCrank`, `AimMachine`, `IndexMachine`, and the actual firing (M5); `RuleGuards` (M5, G5);
`busy-shot-intake-wall` (M5, G19); the lob's dock and the endgame planner (M5, M7); `ShotPolynomial` and
`ShotPolynomialCrossCheckTest` (priority B, G20); `CheckTable` (B); the sensorized practice CELL (B); the Kinetic 3D
shot view and its tests (M8, G24); `QbShotCalibration` and `QbHubBenchmark` (M9); C2 to C4 on the robot (M9); the
`measured.json` shot block (with the first P1 data, G1); V4 to V7, V10, V11 (nightly or by hand, after M5).

## 12. Commands

PowerShell, in the foreground:

```powershell
$env:JAVA_HOME = "C:\Program Files\Eclipse Adoptium\jdk-17.0.19.10-hotspot"
# from code\QueenBee (or a worktree's QueenBee)
.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.shot.*"
.\gradlew.bat --offline :TeamCode:buildShotSurface
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.sim.shot.*" -Pqb.simSet=nightly
```

From `code/`: `python tools/qbdata/emit.py` (CORE phase A, once, after the `field.json` edit), `python
tools/qbdata/emit.py --check`, `python tools/kinetic/pin.py --check`, `python tools/guards/check_public.py`, and
`sh tools/precheck` (phase B). Worktrees (allowed; never `--force`, never removed by a worker): `git worktree add
.worktrees/m4-<package> <CORE commit>` from `code/`, then copy `QueenBee/local.properties` into the worktree's
`QueenBee/`.

## 13. Suggested commits (the main session makes them; "KEYWORD: short description", grouped)

1. `ADD: Shot contracts, ball and flight models, launch model, and shot surface build` (CORE phase A)
2. `ADD: Shot surface files, loader, rebuild rule, and compute worker` (SURFACE)
3. `ADD: Moving shot solver, fire gate, camera aim, trims, and shot arc` (SOLVE)
4. `ADD: Shot truth sim, fit, and measurement procedures` (SIM)
5. `ADD: Wire the shot step into the robot loop; REMOVE skeleton shot classes` (CORE phase B)
