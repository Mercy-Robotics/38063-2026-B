# Queen Bee shot physics and the real-time shot solver

Status: DETAILED SPEC, 2026-12-11; reconciled 2026-12-12 with the FINAL Kinetic files, `SOLO-TESTING-SPEC.md`, the
simulator and championship research, and the field values (game-manual values since 2026-12-14; section 0). M0 started on 2026-12-12 (decisions to 2026-12-13: `CHANGES-2026-12-13.md`). This file details
section 9 of `ARCHITECTURE.md` (the shot solver) and follows its package names, loop order, threads, and tests. Where
this spec needs `ARCHITECTURE.md` to change, the change is listed in section 23, not made silently.

Robot: Queen Bee, FTC team 38063's 2026-27 BIOBUZZ robot (concept H: hooded turret shooter on the 150 mm lift, one
5203 flywheel motor driving two 72 mm Gecko main wheels and an 82 mm steel flywheel, a belted 48 mm Gecko top roller at
a 0.900 surface ratio, Limelight 3A on shooter plate L, four wall sensors on the side midlines). Rules: Competition
Manual TU13 (no rule change from TU12, `proposal/h/field/MANUAL-TU13.md`).

## 0. How to read this file

**Marks** (as in `ARCHITECTURE.md`): [VERIFY] = not measured or checked yet. [est] = an estimate. [calc] = computed
here from the stated inputs (a scratch RK4 script with the numbers in this file). [TUNE] = set on the robot or in the
sim. [MEASURE] = the team measures it with a procedure in appendix A to D. [VERIFY with the user] = a decision the user
has not made.

**Kinetic gates.** On 2026-12-11 the Kinetic session's Queen Bee handoff files `INTEGRATION.md`, `ROADMAP.md`, and
`BETA-TESTS.md` all say STATUS: FINAL, for the pin `lib/qb-prerelease` at commit 7128e3c (library tree 7eaa9c5). This
file now follows them. `KINETIC-PLAN.md` section 0.1 holds the reconciliation: the pin, the copy and check steps
(`INTEGRATION.md` 2.4 and 2.5), the gap-to-tag table that overrides any older tag, and the map from the old QB-BT test
ids to Kinetic's KB ids. On 2026-12-12 every [VERIFY against INTEGRATION.md], [VERIFY against ROADMAP.md],
[VERIFY against BETA-TESTS.md], and field [VERIFY] mark in this file was replaced by the fact and
its source section; none is left (a second pass on 2026-12-12 replaced the three that the first pass missed, in
section 18 and appendix B.2). The pin is copied with `INTEGRATION.md` 2.4 and checked by its tree hash (2.4 step
5 and 2.5), never by VERSION (every pre-release says 1.8.3), and the app's Code & Deploy "Install/Update Kinetic" is
never used on this repo (`INTEGRATION.md` 2.2). A re-pin re-checks sections 2 and 18 (`KINETIC-PLAN.md` 27.6).

**One-person testing.** Kinetic is redesigning every test and tuning page for one person (`SOLO-TESTING-SPEC.md`).
Phase A changes only the app (single-click starts, countdowns, a Distances list and large Made and Missed buttons in
the Shot session, section 4.8 there). Phase C (planned on Kinetic's train-solo, not built; its timing is the user's
decision D6 and its release D7,
`SOLO-TESTING-SPEC.md` 5 and 11) would add robot-side guards to Kinetic's own test runner: stall and frozen-localizer
stops, B and BACK as stops on either gamepad, A to confirm, and Driver Hub prompts. None of that reaches a team's own
OpMode. So this file names each procedure's goal and its KB id, never today's page steps, and `QbShotCalibration`
uses Queen Bee's one stop-and-confirm class, `kinetic/gaps/BetaPrompts` (**BUILD** as a thin adapter, request G42, headed
`KINETIC-GAP G42`; `ARCHITECTURE.md` 14.1, `KINETIC-PLAN.md` 27.2), and, for its KB runs, `kinetic/beta/BetaGuard`.
At the re-pin that carries Phase C, the buttons and numbers are re-checked and nothing is removed. Kinetic's own
library OpModes (Mechanism Tuning with its flywheel tools) are never wrapped: they get Kinetic's guards (section 18).

**Capability tags** (from `ARCHITECTURE.md` section 0): INTEGRATE (Kinetic has it), WAIT 1.9.0 or WAIT 1.10.0 (thin
adapter until that named Kinetic release), BUILD (Queen Bee owns it, with the reason). No tag says "release not named"
any more: an open gap with no planned release is BUILD, and its request stays filed in `kinetic-requests.md`. Section
2 tags every shot capability.

**Repository.** This file lives in the **public** GitHub repo `Mercy-Robotics/38063-2026-B` (public since
2026-12-14). The public-repo rules apply (`BETA-TESTS.md` 1.3), and `INTEGRATION.md` 7 bars the field CAD from any repo: game-manual field values only (decision
2026-12-14; never field CAD, a model made from it, or a number measured in it), no email address, and no local user paths. Shot videos are never committed (size,
and students' faces); only the tracked point tables are (section 17).

**Sources.** Queen Bee numbers: `proposal/h/spec-shooter.md` (sections 3 to 11), the field values in
`data/field.json` (game-manual values since 2026-12-14, with [MEASURE] items in `docs/FIELD-MEASURE.md`; the public
repo never holds the field CAD, a model made from it, or a number measured in it). Sections 7.1, 7.4, and 7.5 use
those values: the HIVE pivot, CELL size, and tag ids come from the manual (9.6, 9.9), the lip from FAC 1.13, the
FLOWER top opening from 9.7, and the aim point, tag rows, opening plane, and FLOWER ring depth are [MEASURE] items.
The manual gives no materials, so the CELL's plastic
stays a bench question (appendix B.2). `MANUAL-TU13.md`: TU13 changes no rule. Research applied on 2026-12-12:
`docs/research/championship/CHAMPIONSHIP-CODE.md` 9.2 (S1 to S16, by priority tag: A in the first code milestone,
B after the first calibration, C only if data asks; each is named where it lands: S1 to S8, S10, and S16 in 5.4,
9.3, 10, 11, and 12; S9 in 17.1; S11 in 10.3; S12 in 15 and 17.1; S13 in 8.3; S14 in 22; S15 in 5.4; S5 for Mode 2 table and lane shots
only, with the hand shot and MANUAL declined and kept still-only, 10.1) and 9.4 D1,
and `docs/research/simulators/SIMULATORS.md` 11.2 items 1 to 8 (the truth sim in section 16, the turret
feedforward in 9.3 step 5, the velocity source in 10.3). Practice and physics:
FRC 449's dual-wheel launch paper, FRC 5987, 5962, 1757, 3061, 254, 6328, Nathan's baseball aerodynamics, and Kim
et al. on inverse Magnus. House style: the user's FRC `AimingCalculator` (refuse
shots outside the model's range, a launch point that moves with the yaw rate, acceleration only over the release
delay).

## 1. The short version

1. **One physics model, three users.** The same `FlightModel` (point mass, quadratic drag, Magnus lift, optional spin
   decay, buoyancy, RK4) and `LaunchModel` (FRC 449's dual-wheel model, then a fitted per-piece efficiency) build the
   shot surface on the desktop, check the chosen shot on the robot every loop, and fly the balls in the desktop match
   sim (with separate "true" values, section 16).
2. **The surface is ball physics only.** `ShotSurface` answers: "from this release point, what ground-frame launch
   speed reaches this target point at this elevation, how long does it fly, and how steeply does it arrive?" It
   depends on the ball, the air, and the spin ratio, **not on the launcher**. Wheel efficiency, hood offset, turret
   offset, and trims apply after the lookup, so tuning them needs no rebuild (section 8).
3. **The per-loop solve is a field-frame vector solve** (FRC 3061's method): predict the release point and the
   launcher's velocity at release, try 7 to 16 ground elevations from the surface, subtract the launcher velocity to
   get the shooter-frame launch vector, and turn that into turret angle, hood angle, and main-wheel speed. It picks the
   most robust feasible elevation, not just the slowest (section 9). About 0.6 ms on the hub [est]; the budget is 1.0
   ms (`ARCHITECTURE.md` 9.2).
4. **Two RK4 runs, two jobs** (section 9.6). Run A flies the **command** and finds the model-versus-surface error
   (spin axis, nominal spin ratio); its bias sets a slow, rate-limited nudge that is stored with the solution. Run B
   flies the **mechanisms as they really are**, each pushed to the release time (turret by its measured rate, hood by
   its measured rate, wheel speed by the observer's own model), and it alone feeds P(make) and the gate. So the
   predicted miss includes a wheel still recovering from the last ball, a turret still slewing, or a hood that lags,
   and tracking error is never fed back into the command.
5. **The fire gate is a make probability.** Edge margins of the HIVE CELL opening, projected along the ball's path,
   divided by an error budget built from the pose covariance, velocity error, release timing, wheel-speed error,
   launch scatter, and the model's own residuals, give P(make). The confidence score is a geometric mean of P(make),
   fix freshness, and pose trust, times the hard rule gates (section 12). In TeleOp AUTO_SCORE it is the trigger.
   Every sensor-fed gate fails closed when its source is stale (`TILTED` and `ROCKING` included), and the gate has
   enter and exit hysteresis so a volley does not stall on a flicker (12.3, 12.4).
6. **Shoot on the move** starts at 0.5 m/s, 0.3 m/s toward or away from the HIVE, and 60 deg/s [est], and climbs a
   logged ladder (section 10).
7. **Calibration is a fit, not hand tuning:** ball mass and size, squish, and bounce on the bench now; ball drag and
   lift from 240 fps video; launch efficiency, launch-angle offset, and spin from 240 fps video of Queen Bee's shooter;
   then make maps on a real HIVE and the moving ladder. `ShotFit` uses the same `FlightModel` code (section 17,
   appendices A to D).

## 2. Capability tags for the shot system

Sources for every row (checked 2026-12-12 against the FINAL files, pin 7128e3c): `INTEGRATION.md` 1.1 to 1.3, 3 (b),
(e), (h), 4.1, and 5 (the gap table); `ROADMAP.md` 3 (the feature tables) and 4 items 6, 10, 15, 16, 18, and 19.

| Capability | Tag | Why, and what Queen Bee writes |
|---|---|---|
| Ball models, flight model, launch model, release geometry | BUILD | Game- and robot-specific physics. A robot-side shot solver is NOT PLANNED in Kinetic (`ROADMAP.md` 3, "Shooter, vision, and game pieces"; `INTEGRATION.md` 5, "Physics shot solver" GAP). Kinetic's app-side trajectory estimate uses placeholder defaults (a 60 deg launch angle and a 12 in exit height, `BETA-TESTS.md` KB-58; `ROADMAP.md` 4 item 10) with no spin and no robot velocity, and is never tuned against. |
| Shot surface, builder, loader, Gradle task `buildShotSurface` | BUILD | Game-specific. Kinetic's Shot table builder is PLANNED 2.1.0 (`ROADMAP.md` 3 "Later"); not waited for. |
| Live `SHOT_TABLE` tunable (a `double[][]` of distance and speed rows edited from the Shooter page) | INTEGRATE, as a check only (`ROADMAP.md` 3 and 4 item 10, SHIPPED v1.8.x) | `QbShotCalibration` fills a `SHOT_TABLE` at INIT from the still-robot surface (lift down, one row per 0.25 m, per piece) and has a "table shot" mode that fires from it, so KB-53 and KB-58 can run on Queen Bee and the table and the solver can be compared. No match OpMode and no solver path reads it; an edit in practice is logged, never written back into the surface. |
| Moving-shot solver, release prediction, turret feedforward | BUILD | Robot-specific (turret on a lift, off-center launcher). Kinetic's shoot-on-the-move readouts are FRC-only (`ROADMAP.md` 4 item 10). |
| HIVE and FLOWER target models, aperture check, rule keep-outs | BUILD | Game-specific (`ARCHITECTURE.md` 14: never Kinetic). |
| Uncertainty model, P(make), fire gate | BUILD | Game- and robot-specific. |
| Trims from logged shots, `ShotFit`, truth sim, Monte Carlo | BUILD | Queen Bee's model. The flywheel plant may move to Kinetic's mechanism testkit (m3-testkit `KineticSimHardware`, WAIT 1.10.0, `ROADMAP.md` 4 item 15) after a plant-fit comparison (`TEST-PLAN.md` 6.11); the ball, launch, and CELL contact plants stay Queen Bee's (request G15). |
| Flywheel velocity control, at-speed band, flywheel tools (spin-up, coast-down, burst dip, counted versus fed) | INTEGRATE | `Kinetic.mechanismControl(name, Type.FLYWHEEL)` with `velocityRamp`, `bangBang`, `atSpeedBand`, and `batteryFilter` in group `Shooter` (`ROADMAP.md` 3 and 4 item 6; `INTEGRATION.md` 3 (e) and 5, SHIPPED v1.8.x, Stable); decision D2 in `ARCHITECTURE.md` 14 keeps Kinetic's volts loop unless a bench A/B shows a clear win. Its `update` allocates about 200 bytes per call while publishing (`INTEGRATION.md` 1.3, open follow-up), so `ZeroAllocTest` measures it in competition mode, where nothing is published (section 14). Kinetic's flywheel tools are used by goal and KB id, not by today's page steps (section 0). |
| Flywheel speed observer for a low-count encoder (42 counts per main-shaft turn) | BUILD | `subsystems/WheelSpeedObserver` (small; not in `kinetic/gaps/`). Neither FINAL file lists a model-based flywheel speed estimate (`ROADMAP.md` 3 lists only `bangBang`, `velocityRamp`, and `atSpeedBand`; `INTEGRATION.md` 5, "Flywheels"), so the request is filed as G32 for the record (section 18); if Kinetic ever ships an equal estimate, the observer only forwards it. |
| Live tuning of Cd, CL scale, efficiencies, offsets, gate thresholds, trim tables | INTEGRATE | `@KineticTunable` fields in `QbTuning`, `Kinetic.tunables(QbTuning.class)` (`ROADMAP.md` 3, SHIPPED, Stable); the trim tables use the fixed-length array tunables, which are in the pin and ship in 1.9.0 (`ROADMAP.md` "Read this first" and 3). Changes logged by `TuningShadow`. Saved tunables still apply in competition mode (`ROADMAP.md` 3 and 4 item 19); `MATCH_LOCK` freezes the shot ones. |
| Shot session (make-rate tests, results, CSV export, shot log by distance) | INTEGRATE | Shooter page, SHIPPED v1.8.x, Stable (`ROADMAP.md` 3; the Markdown and CSV export, with a `note` column, is in `docs/shooter-vision.md` at the pin); its one-person Phase A version adds a Distances list and large Made and Missed buttons (`SOLO-TESTING-SPEC.md` 4.8). It adds a row per launch when the robot publishes the `launchCount` role (section 18). Used for calibration stages C3 and C4, by goal (section 0). |
| Predicted miss, piece type, and miss direction in the Shot session | BUILD | `ShotRecord` in the input log carries them, and the session's note field shows them. The request stays open as G20 (NEW-2 merged into it) and G6; Kinetic's shot analytics and heat map are PLANNED 1.10.0, W23 to W27 (`ROADMAP.md` 3), so WAIT 1.10.0 and used if they cover it. |
| Robot-published 3D shot prediction | WAIT 1.9.0 (item/r3d, W23 r3-types: game pieces drawn from a `[x, y, z, ...]` number array in inches; `ROADMAP.md` 3 "3D" and 4 item 16) | `Shot/Arc3d` (60 points, a `double[180]` in inches through `Kinetic.put(name, double[])`, which v1.8.3 has) is published now (logged only at shots, section 14); the 2D track and landing circle draw with `Kinetic.path` and `Kinetic.field(name).circle(...)` (SHIPPED). The Objects list's Trajectory type draws only a floor ribbon from a 2D path, not a flight arc (`ROADMAP.md` 4 item 16), so a robot-side 3D curve topic stays request G2. |
| Robot 3D shooter-exit POI | INTEGRATE (pinned `KineticRobot.poi(name)`, `pois()`, `reload()`, format `kinetic.robot3d/1`; DONE on item/r3d 9d41efb, Settled, undocumented, ships 1.9.0: `INTEGRATION.md` 1.2, `ROADMAP.md` 3 "3D"); the app's 3D pages WAIT 1.9.0 | POI read from `robot3d.json`; a JUnit test checks it against `ReleaseGeometry` within 2.5 mm (0.1 in); KB-13 checks the read on the hub. The POI is fixed to the robot, so the live exit point (turret and lift) is `Shot/ExitPoint` (BUILD, request G2). |
| Topics, marks, recordings, WPILOG viewing | INTEGRATE | Section 18 (`ROADMAP.md` 3 and 4 item 18; AdvantageScope opening of the WPILOG export is not checked yet, `INTEGRATION.md` 3 (h), so KB-29 checks it). |
| Kinetic's own 3D shot arc (app-computed from the shooter-exit POI and the flywheel speed topic, `Shooter/VelocityTps` or the shooter's `measured` and `setpoint` roles) | Not used for decisions | It is the app's estimate, not Queen Bee's solver (`ROADMAP.md` 4 item 16), and it cannot show a turret lead or a moving launch; shown only beside Queen Bee's own arc. KB-59 compares it with real shots. |
| Robot-side stop and confirm for shot calibration (A confirms; X, B, and BACK stop; Driver Hub prompts; a stall stop) | BUILD (request G42; Phase C covers only Kinetic's own test OpModes) | `kinetic/gaps/BetaPrompts` serves `QbShotCalibration` (with `BetaGuard` for its KB runs; section 0, `ARCHITECTURE.md` 14.1); kept at the Phase C re-pin; swapped for Kinetic's proposed public `KineticTestGuard` when a pin carries it. |

## 3. Frames, symbols, and units

**Units.** SI inside every shot class (m, s, kg, rad), with unit suffixes on names (`rangeM`, `hoodRad`). Inches and
degrees appear only in topics, the Driver Station, and data sheets, all converted in one place (`FieldFrames`,
`Topics`). Degrees in this file are for reading only.

**Frames.**
- **Field frame F** (`LOCALIZATION.md` 3.1, the StarterBot's red frame, in meters inside the shot code): origin at the
  inside corner of the red ALLIANCE wall and the audience wall on the tile top, +x toward the blue wall, +y away from
  the audience, +z up. Field size S = `field.size` (3.6576 m, 144 in nominal, Competition Manual TU13 9.2;
  [MEASURE]). A center-origin frame maps by x_F = x_c + S/2, y_F = y_c + S/2. F has the axes and
  origin of Kinetic's `pedro` frame (origin at the red-wall and audience corner; `INTEGRATION.md` 4.1 gives
  x_p = y_ftc + 72, y_p = 72 - x_ftc), so shot drawings go out in inches in that frame with the field size S (`KINETIC-PLAN.md`, `fieldSizeIn`).
- **Robot frame B** (`LOCALIZATION.md` 3.3): origin on the floor at the footprint center, +x forward (intake end), +y
  left, +z up. Robot pose (x, y, theta) in F.
- **Turret angle psi:** 0 shoots rearward (-x of B). The shot heading in F is `theta + pi + psi`. Turret axis at
  B (-0.100, 0). Soft limits +/-190 deg, hard stops +/-200 deg.
- **Shot frame S** (`spec-shooter.md` 3): u along the shot (horizontal, from the turret axis), z up, w to the left.
  Hood angle alpha = launch elevation in S, 45 to 80 deg between hard stops, 46 to 79 deg soft.

**Symbols used below.**

| Symbol | Meaning | Value or source |
|---|---|---|
| g | gravity | 9.80665 m/s^2 (standard); per-event value optional (section 6.4) |
| rho | air density | 1.204 kg/m^3 at 20 C, sea level; per event (section 6.4) |
| d, r_b, m | ball diameter, radius, mass | section 4 |
| A | frontal area | pi r_b^2 |
| k | drag factor per unit Cd | rho A / (2 m) |
| Cd, CL | drag and lift coefficients | section 4 |
| S | spin ratio | r_b abs(omega_b) / abs(v) |
| r1, r2 | main wheel and top roller radii | 0.036 m (72 mm Gecko), 0.024 m (48 mm Gecko) |
| G | roller to main angular ratio | **1.20 with the 18T roller pulley (S3 decision, 5.8)**; 1.35 with the 16T the CAD still shows (36T:40T gears, 24T:24T belt 1, 24T:16T belt 2). Read from `QbConfig`; the worked tables in sections 4.3, 5.2, and 9.4 are 16T values |
| omega_m | main-shaft angular speed | from the flywheel motor encoder: 28 counts per motor turn, HTD5 16T:24T, so **42 counts per main-shaft turn** (section 5.1; the spec's 1:1 is STALE) |
| V_m | main-wheel surface speed | omega_m r1 |
| eta_p | launch efficiency of piece p | V_exit / V_m, fitted (section 5.3) |
| u_g, u_s | ground-frame and shooter-frame launch velocity | section 9 |
| v_L | launcher (release point) velocity in F | section 9.3 |
| tau | command-to-release time | section 10.2 |

## 4. Ball models (`shot/BallSpec`)

### 4.1 What the model holds

`BallSpec` is an immutable record per piece, built once from `QbConfig`, `data/measured.json`, and `QbTuning`:

```java
public final class BallSpec {
    public final BallType type;            // POLLEN or NECTAR
    public final double diameterM, massKg; // measured means (appendix A)
    public final double inertiaFactor;     // I = inertiaFactor * m * r^2 (hollow shell)
    public final double cd;                // drag coefficient, constant over Queen Bee's Reynolds range
    public final double clScale;           // signed multiplier on the CL(S) curve (section 4.4)
    public final double spinDecayTauS;     // 0 = no decay (default)
    public final double squeezeTableMm[], squeezeTableN[]; // force against squish (appendix B)
    public final double corTile, corPc;    // bounce coefficients (appendix B), used by the sim only
    public final double massSdKg, diameterSdM; // spreads, used by the uncertainty model and the sim
    public final long paramHash;           // hash of every field above (surface header check)
}
```

### 4.2 Starting values

| Property | POLLEN | NECTAR | Source and mark |
|---|---|---|---|
| Diameter | 71.1 mm | 91.4 mm | Manual 9.8 ("about 2.8 in" and "about 3.6 in"); sizes vary [MEASURE, appendix A] |
| Mass | 25 g | 43 g (41 to 45) | Third-party listings [MEASURE, appendix A] |
| Material | hollow polyethylene (Gopher ResisDent) | same | Manual 9.8 |
| Shell thickness | about 1.74 mm | about 1.79 mm | [calc] from the mass, the diameter, and polyethylene at 950 kg/m^3 [est]; cut one worn ball to check [VERIFY] |
| Inertia factor | 0.635 | 0.641 | [calc] thick-shell formula `0.4 (1 - q^5) / (1 - q^3)`, q = inner/outer radius (a thin shell is 0.667) |
| Frontal area A | 39.70 cm^2 | 65.61 cm^2 | [calc] |
| k = rho A / (2m) | 0.0956 1/m | 0.0919 1/m | [calc] at sea level |
| Mass per area | 6.30 kg/m^2 | 6.55 kg/m^2 | [calc]; nearly equal, so one drag model fits both if the weighed masses agree |
| Terminal speed at Cd 0.50 | 14.3 m/s | 14.6 m/s | [calc] |
| Cd | 0.50 | 0.50 | [est] smooth-sphere plateau; FRC 2017 hollow FUEL about 0.45 (team 4926), FRC 2026 foam about 0.63 (5987) [MEASURE, appendix C] |
| CL scale | 0 (ships at 0 until C1 or C2) | 0 | The honest prior: the sign is unknown at this Reynolds number and spin, and inverse Magnus is possible (section 4.4). With 0, the robot's first committed surface matches every worked table in this file ("no lift"). The baseball-fit value +1.0 (CL about 0.08 at S 0.053) would move the 140 in shot about +4.7 cm [calc, 2026-12-11 review]. [MEASURE, appendix C] |
| Spin decay tau | 0 (off) | 0 (off) | [est] baseball 20 to 25 s; a few percent over a 0.9 s flight |
| Buoyancy | 0.91% of weight | 1.12% of weight | [calc] rho times the outer volume over the mass; **kept in the model** (section 6.2) |
| Bounce (COR) and squish | none published | none published | [MEASURE, appendix B] |

**Reynolds number.** Re = v d / nu with nu = 1.5e-5 m^2/s: POLLEN 24,000 (5 m/s) to 35,000 (7.4 m/s), NECTAR 30,000 to
45,000 [calc]. That is on the flat part of a sphere's drag curve, far below the drag crisis near 3e5, so Cd is a
constant. No Reynolds table.

### 4.3 Why each number matters (140 in POLLEN shot, low lift, sensitivity at the CELL) [calc]

The old version of this table was the spec's 49 deg shot, labeled as the minimum-speed shot. Both are now shown: the
52.1 deg column is the design shot of section 9.4 and is the one used for budgets in this file.

**The pinned test shots.** Both columns fly from the same release point to the same aim point: horizontal range
R = 3.556 m (140 in), height gain dz = 1.065 m (a synthetic test geometry, not a field value: the real dz follows `hive.aimZ`
[MEASURE], about 1.12 m at the manual-derived default), POLLEN, sea level, Cd 0.50, no lift, buoyancy on, h 0.5 ms. The
design shot is V = 7.37 m/s at theta = 52.1 deg; the spec's shot is V = 7.40 m/s at theta = 49 deg. `FlightModelTest`
and `MagnusTest` use exactly these four numbers per shot, so a slightly different dz can never move the optimum
under a test.

| Change | 52.1 deg (minimum-speed shot, 9.4) | 49 deg (the spec's shot) |
|---|---|---|
| Exit speed +1% | +6.75 cm | +5.85 cm |
| Launch angle +1 deg | -0.36 cm | +1.47 cm |
| Launch angle -1 deg | -0.28 cm | -1.88 cm |
| Cd 0.50 to 0.40 | +10.9 cm | +9.07 cm |
| Cd 0.50 to 0.60 | about -11 cm [est] | about -9 cm [est] |
| CL 0 to +0.05 (constant CL) | +1.63 cm | +2.14 cm |
| Buoyancy left out | about -3 cm (1% of g over 0.88 s) | about -3 cm |
| Air density at a 1,600 m event left at sea level | like Cd 0.50 to 0.41: about +10 cm [est] | about +8 cm |

All the [calc] values in this table are from two independent RK4 checks made in the 2026-12-11 fix pass (they agree
to 0.01 cm). Near the minimum-speed angle a 1 deg error either way costs only about 3 mm, which is why the robustness
score (9.4) likes that angle. Because these second-order values swing with a 0.1 deg shift of the optimum, the test
pins them only as "both negative, each under 5 mm", not as values within 10%.

So the order of effort is: exit speed (launch model and wheel speed), drag, air density, then lift and spin. Mass
matters through k and through the launch (heavier balls leave slower from the same wheel).

### 4.4 Lift (Magnus) model

`CL(S) = clScale * f(S)`, with the baseball fit quoted by Nathan (Sawicki, Hubbard, and Stronge): `f(S) = 1.5 S` for
S under 0.1 and `f(S) = 0.09 + 0.6 S` above. Queen Bee's pinch gives S near 0.053 [calc, section 5.2], where f is
about 0.08. At this Reynolds number and low spin, smooth spheres can show inverse Magnus (Kim et al. 2014 measured it
just above Queen Bee's range), so `clScale` may come out negative or near zero. It is fitted, never assumed: the
robot **ships with clScale 0** until stage C1 or C2 fits it (section 4.2), and every worked table in this file is
"no lift" to match. Allowed range -1.5 to +2.0 [TUNE].

The lift acts along `omega_hat x v_hat` (section 6.1). Backspin about the axis to the right of the travel direction
lifts the ball when clScale is positive.

### 4.5 Spread and variation

The manual says sizes vary and balls are not perfectly round. `BallSpec` keeps the measured standard deviations; the
uncertainty model (section 11) turns mass spread into exit-speed spread through the launch model, and the sim draws a
mass, diameter, Cd (plus or minus 5% [est]), and CL per ball. A worn ball lot that drifts from the calibrated means
is a refit trigger (section 17.5).

## 5. Launch model (`shot/LaunchModel`, `shot/ReleaseGeometry`)

### 5.1 The shooter as the CAD has it

| Item | Value | Source and status |
|---|---|---|
| Flywheel motor | goBILDA 5203 1:1 (6000 rpm free), EH motor 0, encoder 0 | `ARCHITECTURE.md` 6.2, FINAL |
| Motor to main shaft | HTD5 16T:24T, main = 2/3 motor; main free speed about 4,000 rpm at 12 V | CAD LAYOUT; the spec's 1:1 is STALE |
| Encoder | 42 counts per main-shaft turn; 1,718 counts/s at 2,454 rpm | [calc] |
| Main wheels | 2 x Gecko 72 mm, 30A, at abs(w) 5 to 35 mm | LAYOUT |
| Steel flywheel | 82 mm, on the main shaft | LAYOUT |
| Top roller | 3 x Gecko 48 mm; **18T pulley R (S3 decision, 5.8): 1.20 x main speed, surface ratio 0.800 (20% slower)**; the CAD's 16T gives 1.35 and 0.900 | 18T DECIDED 2026-12-12; CAD still 16T until the CAD integration pass |
| Pinch gap | 61.0 mm at rest; float 0 to 27 mm (gap 61 to 88) on 2 springs (about 20 N preload, 0.9 N/mm) | LAYOUT; springs CHANGING |
| Hood | alpha 45 to 80 deg on printed stops; Axon MINI MK2 through a 4:1 sector; feedback on CH analog 2 | FINAL range, LAYOUT gearing |
| Inertia on the main shaft | about 3.05e-4 kg m^2 at 1:1; with the 16:24 belt the motor-side part reflects 2.25 times larger, about 3.3e-4 [est] | Spin-down test [MEASURE, appendix D] |
| Kicker feed into the pinch | about 4.07 m/s at the column top; about 3.9 m/s at the low contact, 3.5 m/s raised | `spec-shooter.md` 9 [est] |

### 5.2 Ideal launch (no slip), FRC 449's dual-wheel model

For two counter-rotating wheels geared together, with no slip at the end of contact:

```
V_exit   = omega_f (r1 + G r2) / 2
r_b w_b  = omega_f (r1 - G r2) / 2          (positive = backspin with the main wheel below)
omega_f  = [4 Iw omega_i + 2 (r1 - G r2)(I_b / r_b) w_bi + 2 (r1 + G r2) m V_i]
           / [4 Iw + (r1 - G r2)^2 I_b / r_b^2 + (r1 + G r2)^2 m]
```

Iw is the inertia reflected to the main shaft, omega_i the main-shaft speed at feed, V_i the ball's speed into the
pinch, I_b = inertiaFactor m r_b^2. For Queen Bee, r1 - G r2 = 0.036 - 1.35 x 0.024 = 0.0036 m and r1 + G r2 = 0.0684
m, so the ideal spin ratio is **S = 0.0036 / 0.0684 = 0.053** for both pieces.

Model results [calc, Iw 3.05e-4, the old 1:1 figure; rerun with the measured Iw]:

| Main rpm | Piece, feed speed | Exit (m/s) | Exit / V_m | Wheel drop | Spin (rad/s) |
|---|---|---|---|---|---|
| 1,600 | POLLEN fed 3.9 | 5.57 | 0.923 | 2.8% | 8.2 |
| 1,600 | NECTAR fed 3.9 | 5.47 | 0.907 | 4.5% | 6.3 |
| 2,000 | POLLEN fed 3.9 | 6.88 | 0.912 | 4.0% | 10.2 |
| 2,000 | NECTAR fed 3.9 | 6.70 | 0.889 | 6.5% | 7.7 |
| 2,454 | POLLEN fed 3.9 | 8.36 | 0.904 | 4.9% | 12.4 |
| 2,454 | NECTAR fed 3.9 | 8.09 | 0.875 | 7.9% | 9.3 |
| 2,454 | POLLEN from rest | 8.02 | 0.867 | 8.8% | 11.9 |
| 2,454 | NECTAR from rest | 7.54 | 0.815 | 14.2% | 8.7 |

These are ceilings. Real shooters lose more to slip, ball squish, and wheel squish. The ideal model is used in two
places only: (1) the desktop truth sim (section 16), with slip added; (2) a sanity bound on the fit: a fitted
eta_p above the fed ideal ratio (about 0.92 POLLEN, 0.90 NECTAR) means the video measurement is wrong (scale or
perspective, appendix C), and `ShotFit` refuses it.

### 5.3 The reduced launch model used on the robot

```
V_exit  = eta_p * V_m,                V_m = omega_m * r1,  omega_m = measured (filtered) main-shaft speed at feed
eta_p   = eta0_p + eta1_p * (V_m - 7.0) + eta2_p * (V_feed - 3.9)
          + eta3_p * (V_m - 7.0)^2 + eta4_p * (V_m - 7.0) * (V_feed - 3.9)    (m/s; fitted per piece; eta3, eta4 start 0)
V_feed  = KickerFeed.speed(liftState, gateRate)   (about 3.9 m/s lift down, 3.5 m/s raised; section 5.1)
w_b     = spinEta_p * omega_m * (r1 - G r2) / (2 r_b)            (spin magnitude)
alpha_launch = alpha_hood_measured + dAlpha_p    (fitted launch-angle offset per piece)
heading_launch = theta + pi + psi_measured + dPsi                (fitted turret azimuth offset)
```

Starting values: eta0 POLLEN 0.80, NECTAR 0.77; eta1 0; eta2 POLLEN 0.012, NECTAR 0.019 per m/s of feed speed [calc
from the ideal model below; refit]; spinEta = eta0_p / 0.95 (0.842 POLLEN, 0.811 NECTAR), where 0.95 =
(r1 + G r2) / (2 r1) is the ideal no-slip exit ratio, so the starting spin ratio equals FRC 449's value (S 0.053,
section 8.1); dAlpha 0; dPsi 0 [est; the spec used a flat 0.80].

**Why spinEta starts below 1.** Slip lowers the exit speed (eta0 0.80 against the ideal 0.95). If the same slip acts at
both wheels, it lowers the spin in the same proportion, and the spin ratio stays at the 449 value. Starting spinEta at
1.0 would assume slip lowers speed but not spin (S 0.0625), an arbitrary choice. The P3 stripe counts fit spinEta.

**Why the feed term.** In FRC 449's model a ball fed at 3.93 m/s leaves faster than one fed at 3.53 m/s (lift down
against raised): POLLEN by 0.63%, 0.51%, and 0.42% at 1,600, 2,000, and 2,454 rpm, NECTAR by 1.04%, 0.85%, and
0.70% [calc]. At 6.75 cm per 1% (4.3) that is about 2.5 to 3.5 cm for POLLEN and 4 to 6 cm for NECTAR between lift
states, too large to leave inside eta. So `ShotFit` fits eta0, eta1, and eta2 with the lift state as a factor, and the
P3 matrix (appendix C) must include raised shots at three wheel speeds, not only lift-down shots. Trims are keyed by
lift state too (section 15). If the bench shows the kicker speed changes with the gate rate, `KickerFeed` gets a
measured table [MEASURE].

**Curvature and the feed cross term.** The ideal exit ratio is curved in speed (POLLEN 0.923, 0.912, and 0.904 at
1,600, 2,000, and 2,454 rpm), and the feed effect shrinks as wheel speed rises (the percentages above). Fitted to the
449 model over 1,500 to 2,500 rpm, feed 3.5 and 3.9 m/s, and Iw 3.05e-4 and 3.3e-4, the worst residuals are [calc,
2026-12-11 fix pass, two independent fits]:

| Model | POLLEN worst | NECTAR worst | NECTAR at 140 in |
|---|---|---|---|
| Linear (eta0, eta1, eta2) | 0.28 to 0.30% | 0.46 to 0.50% | about 3 cm |
| Plus `eta3_p (V_m - 7)^2` | 0.10 to 0.11% | 0.165 to 0.177% | about 11 mm |
| Plus `eta4_p (V_m - 7)(V_feed - 3.9)` too | 0.04% | 0.065 to 0.070% | about 4 mm |

The fitted eta2 values (0.0111 to 0.0119 POLLEN, 0.0180 to 0.0192 NECTAR) match the starting values. All of these sit
well inside the HIVE margin of about 13 cm and inside the model term of 11.2, but the linear form does **not** meet
the V8 gate (10 mm worst) for NECTAR, and eta3 alone misses it by about 1 mm. So the robot code carries all five
terms (eta3 and eta4 start at 0), and the V8 fallback (section 16.2) is "fit eta3 and eta4". The inverse stays a
2-step Newton solve from the linear root (`LaunchModelTest` checks the round trip to 1e-9). The other way out, kept
as a note, is the 449 form itself with one fitted slip factor per piece.
eta absorbs slip, squish, and the change of contact radius under compression; nothing models squish on the robot.
**Wheel speed at feed is the measured speed**, so the dip from the previous ball is in the prediction; the dip during
this ball's own contact is inside eta.

Inverse used by the solver (wheel speed needed for a shooter-frame speed V_s): V_feed is known before the solve (it
depends only on the lift state and the gate rate), so with `e0 = eta0 + eta2 (V_feed - 3.9)` and
`e1 = eta1 + eta4 (V_feed - 3.9)`, first solve `V_s = (e0 + e1 (V_m - 7)) V_m` for V_m (one quadratic, the positive
root; with e1 = 0 it is `V_m = V_s / e0`), then take 2 Newton steps on the full form with eta3 (skipped when
eta3 = 0). Then `omega_m = V_m / r1`.

### 5.4 Wheel speed: measurement, observer, and dip

- **Resolution.** 42 counts per main-shaft turn. At 2,454 rpm the hub reports about 1,718 counts/s. One count of
  error in a 100 ms window is 0.6% of speed, which is about 4 cm at the CELL at 140 in (0.6 x 6.75 cm, 4.3). That is
  too coarse to ignore.
- **Observer (`subsystems/WheelSpeedObserver`, BUILD; request G32).** A 2-state steady-state Kalman filter on
  (omega_m, load torque) driven by the commanded motor volts (the FLYWHEEL loop's output) and the encoder position
  counts: `J omega_dot = Kt/R (V - Ke N omega_m) N - b omega_m - tau_load`, N = 1.5 motor turns per main turn. Gains
  precomputed from the measured inertia and the motor constants. Two measurements, both from the EH bulk read (no
  extra transaction): (1) the **encoder position**, and (2) the **hub's own velocity register** (counts per second,
  computed in the hub's firmware from its own clock, so it carries no Android timing jitter, but it is quantized and
  averaged over the firmware's window; the window, the quantum, and the wrap are measured by beta test KB-25,
  `BETA-TESTS.md` tier B, "window, quantum, and wrap measured" [MEASURE], and the observer's noise model takes them
  from there).
- **Timing is part of the noise.** Positions are stamped on the Android side when the bulk read returns. At 42 counts
  per main-shaft turn (about 34 counts per 20 ms loop at 2,454 rpm), 1 ms of read-time jitter equals about
  1.7 counts, or about 5% of one loop's counts. The filter therefore models the read-time jitter (FL-01 measures its
  spread) as position measurement noise: `sigmaPos_counts^2 = q^2 / 12 + (omega_counts_per_s x sigmaReadTime)^2`.
  With that noise, position alone reaches 0.3% only after roughly 0.3 s or more of steady averaging [calc], which the
  50 to 80 ms post-shot recovery does not give. The velocity register is what makes the observer useful right after
  a shot.
- **The design target is not the gate input.** 0.3% at shot speeds stays a design target [est] only. Stage C2 adds a
  bench test (appendix D, P4b): the observer's real error against a reference (a 240 fps video of a stripe on the
  steel flywheel, or a high-count encoder clamped on for the test) at steady speed **and in the first 100 ms after
  each shot**, at three wheel speeds. `measured.json` stores both numbers, and the uncertainty model uses
  `sigmaWheelRel` from them (the steady value, and the post-shot value for the first 100 ms after a ball) instead of
  0.3%. Until C2 records them, AUTO_SCORE cannot fire anyway (`UNCALIBRATED`, 12.3), and the default for AIM_ASSIST
  is a conservative 1.0% [est].
- **Output.** The filtered speed, its variance, and its predicted speed at release (next bullet) go into
  `ShotInputs`. The pinned FLYWHEEL control has no such estimate (`INTEGRATION.md` 5, "Flywheels": `velocityRamp`,
  `bangBang`, `atSpeedBand`; `ROADMAP.md` 3); if a later pin adds one, the observer only forwards it. **Every wheel
  gate reads the observer, never the setpoint** (6328 reads its ramped setpoint and reports ready early,
  `CHAMPIONSHIP-CODE.md` 9.8; S6, tested in `FireGateTest`, section 20).
- **Predicted speed at release** (used by run B of the check, 9.6): the observer runs its own model forward over tau
  with the commanded volts and the current load estimate, `omegaRel = omega_m + tau x omega_dot(V_cmd, omega_m,
  tau_load)` (one Euler step; tau is about 0.12 s, under one-tenth of the flywheel's time constant [est]). During
  recovery after a ball (a 5 to 8% dip that recovers in about 50 to 80 ms [est]) this predicts the faster wheel the
  ball will really meet, so volleys are not refused for a short ball that will not happen.
- **Dip prediction** (volley timing and the sim): the 449 formula gives the post-shot speed. The fire gate does not
  use the prediction; it uses the measured speed of the next ball, so recovery is automatic (section 12).
- **Speed ceiling for the solver:** `omegaMaxAvail = 0.90 * omegaFree * (Vbatt / 12)` where omegaFree is about 4,000
  rpm main at 12 V [est]. The longest shots need about 2,450 rpm (61%), so this binds only on a weak battery.
- **Recovery boost (priority A, championship S8).** After each S2 edge (a ball is on its way into the wheels), `ShooterIO`
  writes full power to the flywheel until the observer reads within `WHEEL_BOOST_BAND_REL` = 1% [TUNE] of the
  target, then hands back to the FLYWHEEL control's output. The FLYWHEEL `update` still runs every loop, so its
  state stays current; the boost is logged and is active only in `FireMachine` FEED_ONE and RECOVER. If Kinetic's own
  `bangBang` mode (`ROADMAP.md` 3) gives the same recovery on the bench A/B of decision D2, that is used instead
  (INTEGRATE first). Planned: a battery-budget spin-up (spin up only as fast as the battery allows while driving and
  intaking; priority B, after the first bench data). Only if data asks (priority C, S15): a 1678-style overrun (a
  setpoint above the target during a volley), and only if the feed cadence ever beats the wheel's recovery.

### 5.5 Release geometry (`ReleaseGeometry`)

The ball leaves contact near the line of centers of the main wheel and the roller. In the shot frame at lift 0, with
the main shaft at S0 = (u, z) = (0.072, 0.399) m from the turret axis:

```
e_r(alpha)  = (-sin alpha, cos alpha)         (main shaft toward the roller)
e_t(alpha)  = ( cos alpha, sin alpha)         (launch direction)
P_release   = S0 + (r1 + r_b - c_p) * e_r(alpha),   c_p = main-wheel-side compression at release [MEASURE, est 3 mm]
```

Then into the robot frame: horizontal direction of the shot in B is `(-cos psi, -sin psi)`, so
`x_B = -0.100 - u cos psi`, `y_B = -u sin psi`, `z_B = z + h_lift`. Then into F with the robot pose.

Release points [calc, c_p = 3 mm]:

| alpha | POLLEN (u, z) mm | NECTAR (u, z) mm |
|---|---|---|
| 45 | (23.5, 447.5) | (16.4, 454.6) |
| 55 | (15.8, 438.3) | (7.5, 444.1) |
| 65 | (9.9, 428.0) | (0.7, 432.3) |
| 80 | (4.5, 410.9) | (-5.5, 412.7) |

(Recomputed in the 2026-12-11 fix pass at c_p = 3 mm, the value in the text and in `measured.json`; the earlier table
had been computed at c_p = 5 mm, about 1.4 to 2 mm off.) These agree with the spec's "release z 425 to 446, lift down" within about 15 mm at the stow end; the spec measured
the release a little downstream. **The real table comes from the CAD:** `tools/qbdata/extract.py` tabulates the
release point per piece at every 1 deg of hood from `shooter_parts.hood_xz()` and the pinch geometry, and `emit.py`
writes `QbConfig.Shooter.RELEASE_U_M[piece][deg]` and `RELEASE_Z_M[piece][deg]`. The formula above is the JUnit
cross-check (within 2 mm) and the fallback. The 240 fps video (appendix C) measures where the ball really leaves; if
it differs from the CAD table by more than 5 mm, `measured.json` overrides the table.

### 5.6 Release time

The gate crank turns once per ball (`ARCHITECTURE.md` 10.3). The ball leaves the gate at crank angle phi_rel
[MEASURE on the bench], rises from the column top to the pinch (about 113 mm at about 4 m/s, about 28 ms [calc]), and
crosses the pinch (about 5 ms [est]). So

```
tau_cmdToRelease = (phi_rel - phi_hat) / omegaGate_hat + tau_rise_p + tau_pinch
```

with `phi_hat` and `omegaGate_hat` from `GateCrank`. Nominal about 0.12 s [est] (POLLEN, gate turn 0.35 s). The LED
sync video (appendix D, P6) measures each term. The solver adds `tau_readToWrite` because the gate command leaves in
this loop's write phase. That value is a **logged input**, not a live `LoopTimer` reading: step 3 of the loop
(`ARCHITECTURE.md` 5.1) copies the median read-to-write time of earlier loops into `Inputs.timing.readToWriteS`, the
log records it, and replay feeds the logged value back. `LoopTimer` itself stays diagnostic only (`TEST-PLAN.md` 3.2).

**The servo PWM frame.** A command to the gate crank servo (which times the release) or to the turret's CR servos
takes effect at the next PWM pulse, 0 to 20 ms later at the default 50 Hz frame. That is a uniform delay with a mean
of 10 ms and a standard deviation of about 5.8 ms. tau therefore includes `+ 0.5 x framePeriod` for the gate term,
and `SIGMA_TAU_S` includes `framePeriod / sqrt(12)` (section 11.2). The turret controller adds the same 10 ms mean
delay to its tracking lag (its feedforward leads by it). The sim's servo plants model the frame phase. A shorter frame
through `PwmControl` (for example 4 ms, 250 Hz) would cut this to about 1.2 ms; whether the gate, turret, and hood
servos accept it is [VERIFY on the bench], and the P6 LED sync video measures the real delay.

### 5.7 Grip and slip (bench and truth sim only)

Slip happens when the force needed to accelerate the ball exceeds what friction can give. A rough check [est]: the
ball goes from about 3.9 to 8 m/s in a contact of about 8 ms, so it needs about 13 N (POLLEN) to 22 N (NECTAR) of
tangential force from the two wheels together. The normal force is the float springs' 20 N preload plus the ball's
squish force (unknown, appendix B). With a Gecko-on-polyethylene friction coefficient near 0.8 [est, VERIFY], slip is
possible at the top speeds, which is one reason eta must be fitted at several speeds (eta1). The truth sim
(section 16) models this check so the sim can show what a weak spring does to the shot spread. The robot code does
not model slip.

### 5.8 S3 decision (2026-12-12)

The user's answer to S3 (`README.md` 6.3): "calculate both and decide on one now". Both roller pulleys (pulley R on
the top-roller shaft) were calculated by `tools/s3_pulley.py` (output `tools/s3_pulley.json`; plain Python, re-run
with `--cad` to repeat the CAD clash check) from `spec-shooter.md` 3, 4, 6, 10, and 11, `cad/assemblies/shooter.py`
(read only), and sections 4, 5, 7.5, and 9.4 of this file.
Assumptions [est]: one slip factor per piece for both pulleys (eta0 = slip x the ideal exit ratio (r1 + G r2) /
(2 r1); slip 0.842 POLLEN, 0.811 NECTAR, from 5.3), 12.0 V at the motor, the linear 5203 curve through the 16T:24T
belt (main free 4,000 rpm, main stall 0.216 N m), 0.015 N m of drag, Iw 3.3e-4 kg m^2 with the 16T, feed 3.9 m/s,
Cd 0.50, and for the lift rows the baseball CL(S) fit at clScale +1 (4.4). The lob rows use the spec's basis (11,
eta 0.80 with the 16T: 1,000 to 1,224 rpm main for 3.02 to 3.69 m/s); with NECTAR's own eta0 both pulleys need 3.9%
more.

| Item | 16T (as the CAD has it) | 18T |
|---|---|---|
| Roller to main ratio G = (36/40)(24/24)(24/N) | 1.35 | 1.20 |
| Surface speed ratio (roller over main) | 0.900 | 0.800 |
| Ideal exit ratio (r1 + G r2) / (2 r1) | 0.950 | 0.900 |
| Spin ratio S = (r1 - G r2) / (r1 + G r2) | 0.053 | 0.111 |
| Starting eta0, POLLEN and NECTAR | 0.80 and 0.77 | 0.758 and 0.730 |
| Main rpm, HIVE 40 to 140 in (9.4 speeds 5.12 to 7.37 m/s), POLLEN | 1,698 to 2,444 | 1,792 to 2,579 |
| Main rpm, HIVE 40 to 140 in, NECTAR | 1,764 to 2,539 | 1,862 to 2,680 |
| Backspin, HIVE 40 to 140 in, POLLEN and NECTAR | 7.6 to 10.9 and 5.9 to 8.5 rad/s | 16.0 to 23.0 and 12.4 to 17.9 rad/s |
| Turns in flight, 140 in POLLEN | 1.5 | 3.2 |
| FLOWER lob (NECTAR, 3.02 to 3.69 m/s): main rpm and backspin | 1,000 to 1,224; 3.5 to 4.3 rad/s | 1,056 to 1,292; 7.3 to 9.0 rad/s |
| 140 in at 12.0 V, motor rpm (POLLEN and NECTAR) | 3,666 and 3,808 (61 and 63% of free) | 3,869 and 4,020 (64 and 67% of free) |
| 140 in NECTAR at 12.0 V: volts to hold, headroom | 8.45 V, 3.55 V | 8.87 V, 3.13 V |
| 140 in NECTAR: share of the solver ceiling (0.90 free), battery volts where it binds | 70.5%, 8.46 V | 74.4%, 8.93 V |
| Spin-up from rest to 140 in, POLLEN and NECTAR | 0.68 and 0.73 s | 0.74 and 0.79 s |
| Spin-up from the 1,500 rpm idle to 140 in | 0.35 and 0.40 s | 0.42 and 0.47 s |
| Spin-up from rest to the lob | 0.20 to 0.26 s | 0.21 to 0.27 s |
| Wheel dip per ball at 140 in, 449 model and pessimistic (KE x 2): POLLEN | 4.5% and 6.5% | 4.2% and 6.0% |
| Same, NECTAR | 7.6% and 10.6% | 7.1% and 9.7% |
| Recovery at full power back to within 1%: POLLEN, NECTAR (449 dip) | 41 ms, 83 ms | 43 ms, 89 ms |
| Same, from the pessimistic dip | 63 ms, 117 ms | 65 ms, 123 ms |
| 1% wheel-speed error: 140 in landing, no lift and baseball lift | +6.75 and +6.95 cm | +6.75 and +7.11 cm |
| 1% wheel-speed error: lob, along the track | +8.0 to +8.8 mm | the same |
| Spin-driven scatter at 140 in (baseball lift): 1% roller-only slip | -3.6 mm | -1.2 mm |
| Spin-driven scatter at 140 in: 0.5 mm less main contact radius (squish, wear) | -5.5 mm | -2.2 mm |
| Spin-sign margin: main contact radius lost before the backspin stops (r1 - G r2) | 3.6 mm | 7.2 mm |
| Lift bias at clScale +1, fitted away by C1 or C2: 140 in, lob | +4.1 cm, -7.7 mm | +6.2 cm, -13.4 mm |
| Encoder at the lob (42 counts per main turn): counts/s, 1 count in 100 ms | 700 to 857; 1.43 to 1.17% | 739 to 904; 1.35 to 1.11% |
| Encoder at 140 in, 1 count in 100 ms | 0.58% (POLLEN) | 0.55% |
| Belt 2 (J 24T to R at 64.69 mm, fixed by the float arm) | needs 230.01 mm: the 46T (230 mm) fits | needs 234.73 mm: the 46T cannot fit; a 47T (235 mm, 235-5M-9 [VERIFY stock]) sits at 64.82 mm, 0.13 mm long (slack only, no tensioner) |
| Belt 2 tension and J torque at the spec's 0.30 N m roller torque | 23.6 N, 0.45 N m | 20.9 N, 0.40 N m |
| Pulley R tooth OD and flange | 24.32 mm, 27.96 mm (vendor STEP) | 27.50 mm, about 31.1 mm [est, VERIFY the SKU] |
| CAD clash, whole robot, 10 poses (stowed, hood 62.5 and 45, deployed, turret +/-200 raised and at start, float 27 at hood 80, 62.5, and 45) | nothing under 2.0 mm | no new contact. Changed clearances: pulley R to side plate R 4.61 to 3.27 mm at hood 62.5 and float 27 (its 2.0 mm y gap is unchanged), belt 2 to the hood pinion 7.98 to 7.43 mm stowed. Swept radius unchanged (122.4 mm, set by the J end); belt 2 top +1.6 mm (671.7 deployed, under the roller shroud's 688.9) |
| Mass, pulley R plus belt 2 | 21 + 9.2 = 30.2 g | 24 + 9.4 = 33.4 g [est]: +3 g on the float |
| Inertia on the main shaft | 3.30e-4 kg m^2 | 3.22e-4 kg m^2 (the roller reflects 1.20^2, not 1.35^2) |

**Decision: the 18T roller pulley, with a 47T belt 2.**

**Why.** The term that dominates the spread, exit speed, is the same for both: a 1% wheel-speed error moves the
140 in landing by 6.75 cm with either pulley (the solver commands exit speed, so the ratio cancels), and the lob's
8 mm per 1% is unchanged. What differs is the spin, and there the 18T is the more robust choice: it doubles the
backspin (S 0.111 against 0.053), so the main wheel's contact radius can lose 7.2 mm to ball squish, Gecko squish,
or wear before the spin stops, against 3.6 mm with the 16T; both pieces are squeezed about 10 mm in this pinch
(spec 5), so the 16T's margin is the one at risk. The spin-driven part of the scatter is 2.5 to 3 times smaller with
the 18T (2.2 against 5.5 mm per 0.5 mm of contact radius, 1.2 against 3.6 mm per 1% roller slip), and
the ball turns about 3.2 times in flight instead of 1.5, which steadies a ball that is not perfectly round (manual
9.8) against knuckle wobble [est]. It also moves S out of the low-spin zone where
CL is least predictable (4.4). The costs are small and all inside the budgets: 5.6% more wheel speed (the 140 in
NECTAR shot is 74% of the solver ceiling at 12.0 V and binds only under 8.9 V), 0.06 s more spin-up from rest
(0.07 s from idle), a 6 ms longer NECTAR recovery, a new 18T pulley and 47T belt, and +3 g. It lowers the dip, the
belt 2 tension, and the inertia slightly. It fits the CAD with no new contact.

**The one cost to watch: the lob.** The 18T's larger spin roughly doubles the lob's lift bias (-13.4 against -7.7
mm along the track at clScale +1). That bias is fitted away with clScale, and the lob (on by default since 2026-12-12, S11) has a budget
that the hood dominates (about 20 mm, 7.5), but the residual clScale error after the fit counts about 1.7 times more
at the lob. The lob bench gate (7.5, 80% over 20 shots) is unchanged and decides it.

**What changes in the design (all through config, nothing hard-wired):**
- `QbConfig` `shooter.rollerPerMain` 1.20 and `surfaceRatio` 0.800, from the CAD export once the CAD integration pass
  fits the 18T (`CONFIG-GEN.md` row and check I4 must read 1.20 x 48 / 72 = 0.800; until then they carry 1.35 and
  0.900 and the generator's check passes on the old CAD).
- Starting eta0 0.758 POLLEN and 0.730 NECTAR (5.3); spinEta stays 0.842 and 0.811; Sspin0 becomes 0.111 (8.1); the
  `ShotFit` sanity bound (5.2's fed ideal ratio) scales by 0.900 / 0.950, to about 0.87 POLLEN and 0.85 NECTAR.
- The 140 in figure of 9.4 becomes about 2,579 rpm main (motor 3,869, 64% of free) for POLLEN; the idle speed
  (1,500 rpm) is [TUNE] against the 0.07 s it costs.
- `LaunchModelTest` keeps its 16T fixture (it checks the formula) and adds an 18T row from `s3_pulley.json`.
- The worked tables in 4.3, 5.2, and 9.4 stay 16T numbers (exit speeds and landings do not depend on the pulley; the
  rpm and spin columns do).

**Spare and revert.** The 16T pulley and the 46T belt stay in the spares box. A swap back is a part swap plus a
full refit (17.5), never a trim.

## 6. Flight model (`shot/FlightModel`)

### 6.1 Equations

State in F (still air): position p, velocity v, spin vector w (9 numbers, in a preallocated `double[9]`).

```
dp/dt = v
dv/dt = -g_eff z_hat  -  k Cd |v| v  +  k CL(S) |v| (w_hat x v)
dw/dt = -w / tau_w           (only if spinDecayTauS > 0)
g_eff = g (1 - rho V_ball / m)        (buoyancy; V_ball = 4/3 pi r_b^3)
S     = r_b |w| / |v|
```

Initial state at release: `p0 = P_release` (section 5.5, in F); `v0 = u_s + v_L`, where u_s is the shooter-frame launch
vector (exit speed along `e_t` at the launch heading) and v_L the launcher velocity (section 9.3); spin
`w0 = w_b * normalize(v_s_hat x z_hat) + (omega_robot + psiDot) z_hat`. The first term is backspin about the axis to
the right of the **shooter-frame** launch direction v_s_hat (on the move the spin axis follows the shooter, not the
ground velocity, so the surface's spin, built along the ground direction, is slightly off; run A of the check and
its persistent nudge in 9.6 take care of it); the second is the small spin about the vertical the ball carries from the turning
pinch [est; the fit may drop it]. Added mass (about half the displaced air) changes only how the ball answers drag
and lift, by about 0.5%, and is left out [est].

### 6.2 Integrator and step

Classic fixed-step RK4 over a preallocated state (`math/Rk4`), no allocation per step.

| Use | Step h | Steps for a 0.9 s flight | Why |
|---|---|---|---|
| Per-loop check on the robot (`MovingShotSolver.verify`) | 5 ms | at most 200 (cap 250, which covers the 1.2 s flight-time limit of 9.3) | RK4's error is tiny for this smooth problem: the 5 ms and 0.5 ms results differ by under 0.5 mm [calc, a JUnit gate]. Keeps one run near 0.25 ms on the hub [est]. At most two runs per loop (run A and run B, 9.6), so at most 500 steps, on every path including UNKNOWN (9.9) and lift advice (9.8); section 14 has the worst-case loop. |
| Surface build on the desktop | 2 ms | about 450 | Build time does not matter on a laptop. |
| Surface rebuild on the hub (practice only) | 4 ms | about 225 | Halves the rebuild time; the same 0.5 mm gate. |
| Truth sim and `ShotFit` | 0.5 ms | about 1,800 | Reference accuracy. |

**Target crossing.** After each step, the signed distance to the target plane, `s = (p - C) . n_hat`, is checked. When
it changes from positive to negative (the ball enters), the crossing time inside the step comes from a cubic Hermite
curve through the two end states (positions and velocities known at both ends), solved with 3 secant iterations. The
crossing point, the velocity there, and the time go to the target check (section 7). The run also stops when z drops
below 0, when t passes 2.0 s, or when the ball passes the target's far side by 0.5 m.

**Determinism.** The flight code uses only `+ - * /` and `Math.sqrt` (both exact in IEEE 754). Every transcendental
call in the shot package (atan2, asin, sin, cos, exp) uses `StrictMath`, so two builds **with the same input block**
give bit-identical surfaces, on the hub or on a laptop (a change to `ARCHITECTURE.md` 15, section 23). The step size
is part of the input block (8.1 and 8.3): a hub practice rebuild at 4 ms and a desktop build at 2 ms are different
surfaces with different hashes, each one reproducible bit for bit from its own block. Replay rebuilds from the logged
block, so it always uses the step the robot used.

### 6.3 Cost

One derivative is about 30 floating-point operations and 2 square roots; one RK4 step is 4 derivatives plus about 30
more. On a laptop that is about 0.1 to 0.2 us per step [est]; the hub factor is measured in FieldLab (`shared/bench`
times the same kernel). `CpuBudgetTest` checks the per-loop check at 200 steps against 0.3 ms times the hub factor.

### 6.4 Air density and gravity per event

`QbTuning.EVENT_ELEVATION_M` and `EVENT_TEMP_C` (set before each event, written to code, `whileRunning = false`):

```
p   = 101325 * (1 - 2.25577e-5 * elevationM) ^ 5.25588     (Pa)
rho = p / (287.05 * (tempC + 273.15))
```

Sea level at 20 C gives 1.204 kg/m^3; 1,600 m at 20 C gives about 0.99 [calc]. rho is a surface input, so a new
event means a new committed surface. Robot Check gains a step: "Event air density matches the committed shot surface"
(a mismatch under `MATCH_LOCK` is the existing WARNING, `ARCHITECTURE.md` 9.3). Local gravity varies about +/-0.25%
(under 1 cm at the CELL [calc]); `EVENT_G` defaults to 9.80665.

## 7. Target models (`game/HiveModel`, `shot/ShotTarget`, `shot/ApertureCheck`)

### 7.1 The HIVE up CELL

Field numbers are game-manual values or [MEASURE] defaults from `data/field.json` (decision 2026-12-14;
`docs/FIELD-MEASURE.md`); rows the manual does not cover keep their own marks:

| Item | Value | Source |
|---|---|---|
| HIVE axes | red x 1.5147 m (59.635 in), blue x 2.1429 m (84.365 in) at the defaults (S/2 -/+ 49.46/4 in) [MEASURE `hive.redCenterX`, `hive.blueCenterX`]; pivot plane y = S/2 (1.8288 m at the default); pivot z 1.11633 m (43.95 in) | Competition Manual TU13 9.6 (pivot height; the 49.46 in frame in the center of the field) |
| CELL | opening about 20 x 14 in, about 12 in deep; the CELLs about 18.8 in apart; the CELL boxes per tilt state [MEASURE with FieldLab] | Competition Manual TU13 9.6 |
| Up CELL lip (opening bottom edge) | z 1.3589 m (53.5 in +/- 0.5) | FAC 1.13 |
| Aim point default | z 1.5367 m (60.5 in = the lip plus half the 14 in opening), 0.39116 m (15.4 in = 18.8/2 + 12/2) out from the pivot plane | `hive.aimZ`, `hive.aimOut` [MEASURE] (derived from 9.6 and FAC 1.13) |
| Opening | 0.508 m (20 in) wide; 0.3556 m (14 in) at the peak, about 0.193 m (7.6 in) at the sides | manual 9.6; side height from a third-party sim [VERIFY on a real CELL] |
| Opening plane | assumed 60 deg from horizontal; outward normal 30 deg above horizontal, pointing away from the pivot plane | [calc] (below); [MEASURE on a real CELL] |
| Cup depth | about 0.305 m (12 in) | manual 9.6 |
| Tags | 4 per CELL (36h11, 3.25 in) on one sticker on the CELL's bottom face. Row centers out 0.39116 m from the pivot plane, z 1.2376 m on a raised CELL and 0.9468 m on a lowered one; tags at +/-63.5 and +/-190.5 mm along x (`hive.tagRowUp`, `hive.tagRowDown`, `tag.offsetAlong`, manual-derived defaults [MEASURE with FieldLab]). The tags face down, toward the raised CELL's side (angle [MEASURE]). Ids: red rear 30 to 33, red audience 34 to 37, blue audience 38 to 41, blue rear 42 to 45. After a TIP, each sticker moves with its CELL | Competition Manual TU13 9.9; `LOCALIZATION.md` 8.1. The order of the 4 ids within a sticker is [VERIFY on a real field] |

**Why the plane is assumed 60 deg from horizontal [calc].** With the opening a pentagon (flat bottom at the lip, sides
193 mm, peak 355.6 mm), its centroid is about 141 mm above the lip along the plane. If the plane is 60 deg from
horizontal, the centroid sits about 122 mm above the lip in z (z about 1.48 m), lower than the `hive.aimZ` default
(the lip plus 7 in, which assumes a vertical opening). The code aims at `hive.aimZ` (the one definition, below); the
plane-based point is the explained alternative; both are [MEASURE] on a real CELL. A third-party simulator
models the cup bottom tilted 30 deg, square to a 60 deg opening plane, which matches the effective-aperture rule
(aperture = 14 in times cos(descent - 30 deg)). The manual gives no plane angle, so it stays a risk (S1 in section 22)
until FieldLab measures a real CELL, and the opening's side height (193 mm) still comes from a third-party sim [VERIFY
on a real CELL].

**Target geometry that `HiveModel.target(...)` hands the solver** (for our alliance's up CELL in the current tilt
state; `ShotTarget` is a preallocated object):
- `aimPoint` C: the `FieldConfig` aim point, `hive.aimZ` above the tile and `hive.aimOut` out from the pivot plane
  (60.5 in and 15.4 in at the defaults: the lip plus half the 14 in opening, taken as vertical) [MEASURE], plus
  `AIM_BIAS_LONG_M` (default 0.010 m into the plane [TUNE]). This is the one aim-height definition: the code reads it
  (`FieldPoints.AIM_Z_IN`, `UP_CELL_OUT_IN`), and the solver, both aim paths, and the tag-to-aim offset (7.4) use it.
  **Alternative (explained, not used; [MEASURE]):** if FieldLab finds the opening plane tilted 60 deg from horizontal,
  a point 0.170 m [calc] above the lip along the plane (about 0.147 m above it in z) balances the projected margins
  better than the centroid (0.141 m): for a ball path at the usual 35 to 45 deg descent, the vertical room above the
  centroid (215 mm) is far larger than below it (141 mm), and a ball that clips the lip bounces out while a ball that
  grazes the top edge often drops in. A measured tilt goes into `hive.aimZ` and `hive.aimOut` in `data/field.json`
  (`docs/FIELD-MEASURE.md`), never into a second constant. `ApertureCheck` recomputes the best point at INIT for the
  current budget and logs it.
- `normal` n_hat = (0, -cos 30, sin 30) for an audience-side CELL, (0, +cos 30, sin 30) for a rear-side CELL.
- `widthAxis` = x_hat; `heightAxis` = n_hat rotated into the plane, pointing up and toward the pivot plane.
- `polygon`: the pentagon in (width, height-above-lip) meters: (-0.254, 0), (0.254, 0), (0.254, 0.193), (0, 0.3556),
  (-0.254, 0.193) (width and peak from manual 9.6; the 0.193 m side height [VERIFY on a real CELL]).
- `obstacles`: the HIVE frame legs as capsules and the center signs as boxes from `FieldGeometry`, used by
  the arc check (section 9.6).
- `approachLimitRad`: the largest allowed angle between the ball's horizontal travel and the inward normal, default
  55 deg [est, TUNE in the sim with the frame obstacles].

### 7.2 What counts as a make (`ApertureCheck`)

At the crossing time t* (section 6.2), with the ball center p*, the path direction d_hat = v(t*)/|v(t*)|:

1. **Entering, not leaving:** `d_hat . n_hat < 0`.
2. **Projected aperture.** Project the opening polygon and p* onto the plane square to d_hat. A sphere moving along a
   straight line through a flat opening clears an edge exactly when the projected center is at least r_b from the
   projected edge. So the **edge clearance** is `c = (signed distance from the projected p* to the projected polygon's
   boundary, inside positive) - r_b`. Over the last 0.1 m before the plane, the path's curvature changes this by
   under 0.5 mm [calc], so a straight line is fine.
3. **Entry angle:** `beta = asin(-d_hat . n_hat)` (the angle between the path and the opening plane) at least
   `BETA_MIN` = 35 deg [TUNE]. With the plane at 60 deg, beta = 90 - abs(descent - 30), so beta is 90 deg for a
   30 deg descent and 35 deg only at 85 deg descent or when the ball comes in very far off the CELL's axis.
4. **Descent window:** descent angle delta (below horizontal) between `DESCENT_MIN` = 20 deg and `DESCENT_MAX` = 65 deg
   [TUNE on a real HIVE]. Rising balls never count, even though a flat line drive could pass the tilted opening.
5. **Arrival speed:** at most `ARRIVE_MAX` = 5.5 m/s [TUNE]; a fast ball can bounce back out of a 12 in cup. The
   longest Queen Bee shots arrive at about 4.8 m/s [calc].
6. **Clear path:** the arc (section 9.6) misses every obstacle inflated by r_b.

**Make** = all six true and `c >= 0`. The solver and the gate use the **margins** in the projected plane: along the
projected width axis (lateral) and the projected height axis (vertical), from p* to the boundary in each direction,
minus r_b: `mLatPlus, mLatMinus, mVertPlus, mVertMinus`.

Center-column margins for a ball aimed at the mid-height of the opening [calc]:

| Descent | Projected height | POLLEN vertical / lateral half-margin | NECTAR vertical / lateral half-margin |
|---|---|---|---|
| 20 deg | 350 mm | +/-140 / +/-219 mm | +/-129 / +/-209 mm |
| 30 deg | 356 mm | +/-142 / +/-219 mm | +/-132 / +/-209 mm |
| 40 deg | 350 mm | +/-140 / +/-219 mm | +/-129 / +/-209 mm |
| 50 deg | 334 mm | +/-132 / +/-219 mm | +/-121 / +/-209 mm |
| 60 deg | 308 mm | +/-118 / +/-219 mm | +/-108 / +/-209 mm |

The roof slopes, so a ball off the center line has less room above it; the projected-polygon test handles that
exactly.

### 7.3 Rim behavior

The solver treats `c < 0` as a miss. The truth sim (section 16) models the lip and edges as rounded rims (radius
5 mm [est]) with the measured bounce coefficient, so a near-miss on the top edge may drop in and a near-miss on the
lip bounces out. Those sim results set `AIM_BIAS_LONG_M` and check `hive.aimZ` (7.1); the real HIVE make maps
(appendix D, P7) confirm them.

### 7.4 HIVE state the solver depends on

- **Which CELL:** our alliance's up CELL only (G417). `HiveModel` gives the tilt state; after a TIP the up CELL changes
  side and the target flips with it.
- **Mid-tip:** while our HIVE is tipping or settling (`TIP_SWING_S` plus `TIP_SETTLE_S`),
  `ShotTarget.valid` is false and the gate refuses with `HIVE_TIPPING`.
- **Tag-to-aim offset** for camera-relative aim (section 11.4): from the tag plate center to the aim point, in the
  CELL's own frame. It is **derived at INIT from `HiveModel`'s live aim point** (`hive.aimZ`, `hive.aimOut`,
  `AIM_BIAS_LONG_M`, section 7.1) minus the tag plate center, never typed in as a constant, so both aim paths always
  point at the same spot. The old fixed value landed on the opening's centroid, not the aim point; the derived offset follows
  the `FieldConfig` tag rows and aim point, so it changes with them when they are measured [calc]. `CameraRelativeAimTest` checks that both paths reach the same point (section 20).

### 7.5 The FLOWER target (seated NECTAR lob only; on since 2026-12-12)

`ARCHITECTURE.md` 9.5 stands: only the seated NECTAR lob, behind `FLOWER_LOB_ENABLED`, which defaults true (the user,
2026-12-12: "Yes, turn on lob"; the user settled that a launch into the top counts as placing, G418 A: entry through
the top is what matters). It stays hard-locked until 60 s remain plus `FLOWER_UNLOCK_MARGIN_S`
(G410), never runs near a HIVE, and runs only after the bench gate below is recorded. What to lob and when is the
risk-aware endgame logic (decision DEC-12; the endgame FLOWER planner is kept off the public repo).

| Item | Value | Source |
|---|---|---|
| Top ring | top opening d **101.6 mm** (4 in) at z 0.5461 m (21.5 in above the tiles; FAC 1.7: +/- 0.25 in); the ring's depth h, and whether its inner face is continuous over that depth or only at ribs, [MEASURE on a real FLOWER]; the model takes the conservative continuous cylinder | Competition Manual TU13 9.7 (`flower.topOpening`, `flower.topRingTop`) |
| Height | A 0.25 in (6.35 mm) height error moves the lob's crossing by about 1.1 mm at an 80 deg descent (6.35 / tan 80 deg) [calc]; the base plate's seating (`flower.basePlateTop`) does not move the top ring if the FLOWER stands on the tiles [MEASURE] | FAC 1.7 |
| NECTAR radial room | (101.6 - 91.44) / 2 = 5.08 mm | [calc] from 9.7 and 9.8 |
| Backstop | wall side, approximately 1.25 in tall; its height, radius, and arc [MEASURE on a real FLOWER] | Competition Manual TU13 9.7 |
| Lob seat | the nose-in dock pose from `DockController` (FLOWER axis about 0.40 m from the turret axis with the v1 dock stop) | `spec-shooter.md` 11 pose B [WAIT SHOVEL-SPEC-v2: the v2 dock stop sets this distance] |

**The ring is a cylinder, not a thin edge.** `FlowerTarget` (and the truth sim's `CellContact` FLOWER case) model the
top ring as a cylinder of inner d 101.6 mm and depth h below the top face, with rounded top and bottom edges. A sphere
can touch a cylinder wall only while its center is between the wall's top and bottom heights, so the ball center must
stay within 5.08 mm (horizontally) of the FLOWER axis over the whole depth h. A ball descending at delta (below
horizontal) moves sideways by h / tan(delta) while it crosses that depth, so the usable horizontal window for the
center at mid-depth is +/-(5.08 - (h / 2) / tan(delta)) mm, and never more than the thin-edge window
+/-(50.8 sin(delta) - 45.72) mm [calc]. The manual gives no ring depth, so the table holds the thin-edge bound (h = 0)
and the depth that closes the window; **recompute the cylinder column once h is measured on a real FLOWER** [MEASURE]:

| Descent | Thin-edge window (upper bound, h = 0) | Depth h that closes the cylinder window |
|---|---|---|
| 85 deg | +/-4.9 mm | 116 mm |
| 80 deg | **+/-4.3 mm** | 58 mm |
| 75 deg | +/-3.3 mm | 38 mm |
| 71 deg | +/-2.3 mm | 30 mm |

So the lob needs a steep descent: `LOB_DESCENT_MIN` = 78 deg [TUNE; recompute from the measured ring depth], not 70.
The make test is `ApertureCheck` against the cylinder: a descending crossing of the top-face plane whose center path
stays inside the shrunk cylinder down to the ring's bottom, the path clear of the pipes and the backstop, and aim 5 to
10 mm long, toward the backstop (a long ball hits the backstop and drops in [VERIFY on the bench]).

**The hood for the lob: a deliberate exception.** The lob needs hood 80 deg, but the hood's soft range is 46 to 79
(section 3). The lob, and only the lob, drives the hood **against its 80 deg printed hard stop** at a low holding
power [TUNE] with the stall-release flag active, while docked and raised. This is named in the interlocks as the one
hood exception, and it fits the user's "hard stops only" rule. A hard stop is also the most repeatable hood angle
the robot has, which is exactly what the lob budget below needs. The lob surface therefore spans only what this hood
can reach: elevation 73 to 82 deg (hood 75 to 80 plus a fitted dAlpha of up to +/-2 deg), range 0.25 to 0.60 m,
height -0.10 to +0.20 m (about 8 KB). If the user rejects the exception, the lob surface stops at hood 79 and the
lob's descent drops by about 1 deg (the budget below then loses about 0.3 mm of margin). Lob values from the spec
(pose B, raised, hood 80): about 3.5 m/s, descent about 80 deg [est].

**Lob error budget** [calc, no drag, est inputs; horizontal errors at the FLOWER, compared with the horizontal window
above]:

| Term | Horizontal error | Note |
|---|---|---|
| Hood, sigmaHood 0.5 deg | about 20.5 mm | dR/dtheta = 2 V^2 cos(2 theta) / g = -2.35 m/rad at 3.5 m/s and 80 deg; against the hard stop this term should be far smaller [MEASURE] |
| Exit speed, 1% | about 8.5 mm | dR/dV = 2 V sin(2 theta) / g = 0.244 m per m/s, times 0.035 m/s |
| Turret 0.3 deg at 0.40 m, docked pose | about 2 mm (across the path) | the dock fixes the pose |
| Combined | about 22 mm | against a window of at most about +/-4.3 mm (thin edge at 80 deg) |

Expected P(make) [est, at the thin-edge window w = 4.3 mm, an upper bound until the ring depth is measured]: at most
about 0.15 if a long ball is a miss (2 Phi(w / 22) - 1); at most about 0.74 if the backstop catches every long ball
and the aim is 10 mm long (then only short misses count: Phi((w + 10) / 22)). **Hood accuracy dominates.** The bench
gate (80% or better over 20 shots, `spec-shooter.md` 11) therefore needs the backstop catch to be real and a spread
under (w + 10) / 0.84, about 17 mm at most, which means sigmaHood about 0.35 deg or better with exit-speed scatter
inside 1%. **Without the backstop catch the lob is not possible on this robot:** the gate would need a total spread
under w / 1.28, about 3.4 mm at most, so exit-speed scatter under about 0.4% even with a perfect hood, and sigmaHood
under about 0.08 deg even with a perfect wheel. Recompute w, these probabilities, and the spreads with the measured
ring depth (the method above) [MEASURE]. The lob also needs the lift raised, the
FIFO head own-alliance NECTAR, and the G14 room check of the endgame FLOWER planner (the model's room, a
FRESH FLOWER state or a driver tag, and a launch check), which replaces the stale "S3 sees the FLOWER top clear"
interlock.

**Normal HIVE shots and FLOWERs (G410).** Before the unlock, a NECTAR shot whose arc passes within 0.15 m
horizontally of any FLOWER axis while descending below z 0.70 m is refused (`RULE_LOCK`, sub-reason
`FLOWER_PATH_CONFLICT`). The arc check (section 9.6) does this with the same 60 points.

## 8. The shot surface (`ShotSurface`, `ShotSurfaceBuilder`, `ShotSurfaceLoader`)

### 8.1 What it stores

For one piece, a grid over:
- **R**, horizontal range from the release point to the aim point: 0.60 to 4.40 m in 0.05 m steps (77 values).
- **dz**, aim height minus release height: 0.70 to 1.20 m in 0.05 m steps (11 values). Lift down, the release is at
  z 0.41 to 0.45 m; raised, 0.56 to 0.60 m; the aim is near z 1.51 m, so dz runs 0.91 to 1.10 [calc].
- **thetaG**, ground-frame launch elevation: 15 to 85 deg in 1 deg steps (71 values), read with cubic interpolation
  (8.4).

This is the one grid for the whole design; `TEST-PLAN.md` 4.8 uses the same numbers.

Each cell holds 6 float32 values, for a ball passing through the aim point on its way down:

| Field | Meaning |
|---|---|
| `vgMps` | ground-frame launch speed needed (NaN if unreachable or not descending there) |
| `tofS` | flight time |
| `descentRad` | descent angle at the aim point |
| `arriveMps` | speed at the aim point |
| `dzdvS` | height change at the aim range per +1 m/s of launch speed (m per m/s) |
| `dzdthM` | height change at the aim range per +1 rad of elevation (m per rad) |

60,137 cells x 24 bytes = **1.44 MB per piece** (2.9 MB for both; a practice rebuild holds a second copy while it
builds). The FLOWER lob surface is about 8 KB (7.5).

**Inputs (and only these):** the `BallSpec` (diameter, mass, Cd, clScale, spin decay), rho, g, the nominal spin ratio
Sspin0, and the step size (all part of the input block and its hash, 8.3). The spin ratio is taken against the exit
speed, so it includes eta: `Sspin0 = spinEta (r1 - G r2) / (2 eta0_p r1)`. With the starting spinEta = eta0_p / 0.95
(5.3) that is 0.053 for both pieces, FRC 449's ideal value [calc]; the old start (spinEta 1.0) gave 0.0625 and 0.065.
A change of eta0 or spinEta that moves Sspin0 by more than 0.003 is a rebuild trigger; smaller changes, trims, and
the moving case (spin axis along the shooter, 6.1) are left to run A of the check and its persistent nudge (9.6). Wheel efficiency, hood and turret offsets,
release geometry, and trims are **not** inputs: they act after the lookup. So the live tunables that need a rebuild
are Cd, clScale, spin decay, spinEta, mass, diameter, and the event air; eta and the offsets change the shot at once.

### 8.2 How it is built (deterministic)

For each elevation thetaG and each launch speed V from 2.00 to 11.00 m/s in 0.02 m/s steps (451 values), one RK4 run
(h = 2 ms desktop, 4 ms hub) from the origin with spin Sspin0 V / r_b as backspin. Along the run, record the descending
branch: for each dz row, the horizontal distance x where the ball passes down through height dz (cubic Hermite
between steps), with the flight time, descent, and speed there. Then, for each (dz, R), invert x(V) = R by monotone
interpolation in V (x grows with V on the descending branch; if a row is not monotone the builder takes the smallest
V and logs it). `dzdvS` comes from the neighboring V runs at the same R; `dzdthM` from the neighboring thetaG rows
(central differences after all rows exist). Cells the ball cannot reach on its way down are NaN.

Cost: 71 x 451 = 32,021 runs of at most about 500 steps (runs stop once the ball drops below the lowest dz row), about
16 million RK4 steps: **about 2 to 3 s on a laptop, about 30 s on the hub at 2 ms and about 15 s at 4 ms** [est;
FieldLab measures it, `ARCHITECTURE.md` 9.3].

**The one rebuild rule** (same text in `ARCHITECTURE.md` 9.3 and `TEST-PLAN.md` 3.7): the robot never needs a rebuild
to run; the committed surface always loads. A practice rebuild (never under `MATCH_LOCK`) runs on the worker at the
lowest priority, in chunks of one elevation row with a cancel flag checked between rows, and **only while no AUTO or
TeleOp OpMode is RUNNING**: during an OpMode's INIT wait or inside `QbShotCalibration`. START cancels it and the old
surface stays in use; the next INIT resumes from the first unfinished row. However fast the hub turns out to be, a
rebuild is never a required INIT step.

### 8.3 File format and loading

`assets/queenbee/shot-pollen.bin`, `shot-nectar.bin`, `shot-lob.bin`, little-endian:
- Header: magic `QBSHOT1`, format version, piece, the three grid definitions (start, step, count), the full input
  block (every input value as a double, in a fixed order), `inputHash` (SHA-256 of the input block), `contentCrc`
  (CRC-32 of the float data), and the builder's code version.
- Data: `float[]` in the order [thetaG][dz][R][field].

`ShotSurfaceLoader.load(InputStream, BallSpec, AirSpec)` reads the arrays into one `float[]` (no boxing), checks the
CRC, and compares `inputHash` with a hash of the live values. A mismatch posts a rebuild in practice; under
`MATCH_LOCK` it is the WARNING in `ARCHITECTURE.md` 9.3 and the committed surface is used. **The solver always uses
the input values stored in the surface it is using** (`ARCHITECTURE.md` 9.3), so the surface and the RK4 check can
never disagree about Cd or CL.

**Planned (priority B, after the first calibration; championship S13): a polynomial cross-check and load-failure
fallback.** `buildShotSurface` also fits, per piece and lift state, a 6-term polynomial in range R and radial speed
v_rad (4414's form: 1, R, R^2, v_rad, R v_rad, v_rad^2) for the wheel speed and the hood angle of the surface's
most-robust still shot, and writes its 12 coefficients into the surface header and `QbConfig`.
`ShotPolynomialCrossCheckTest` (`TEST-PLAN.md` 4.8) checks the surface against it on the seeded points of 8.4. The
polynomial is used only when a surface asset fails its CRC or does not load: then the robot aims with the polynomial
and the drift-time lead of 10.1, AIM_ASSIST and MANUAL fire, and AUTO_SCORE and AUTO refuse (`NO_SOLUTION`, sub-reason
`OUT_OF_SURFACE`), with the alert "Shot surface failed to load: polynomial fallback". Until it lands, a failed load
leaves only MANUAL's preset shot, as today.

### 8.4 Lookup

`ShotSurface.lookup(rangeM, dzM, thetaIndexOrRad, SurfaceSample out)`: trilinear interpolation. The R and dz weights
are computed once per solve pass and reused for every elevation candidate. A candidate whose 8 corners include a NaN
is infeasible (`OUT_OF_SURFACE`). Outside the R or dz grid there is no answer and no extrapolation: the user's house
rule from `AimingCalculator` (a guessed shot is worse than no shot).

**Elevation is read with cubic (Catmull-Rom) interpolation over 4 elevation rows**, R and dz bilinearly. Plain
linear interpolation at 1 deg steps fails the gate below at high elevation: about 17 mm of vertical error at 75 deg
against about 0.8 mm at 52 deg [calc, 2026-12-11 review], because the speed needed grows fast as the shot steepens.
The cubic read costs 16 corner reads per candidate instead of 8. If the cubic read still fails above 65 deg, the
fallback is a 0.5 deg grid (2.9 MB per piece) with the same gate.

Accuracy gate (the one gate, also in `TEST-PLAN.md` 4.8): on 1,000 random (R, dz, thetaG) points inside the grid and
inside the descent window, a direct RK4 run (5 ms, the check's step) at the looked-up speed passes the aim point
within **2 mm vertically at p99 and 5 mm at the worst point** (`ShotSurfaceTest`).

## 9. The real-time solver (`MovingShotSolver`)

### 9.1 What it solves

Unknowns: **turret angle psi, hood angle alpha, main-wheel speed omega_m** (plus the choice of ground elevation, which
sets the other three). Given: the predicted release state, the piece, the measured lift height, and the target. The
lift height is not an unknown: `LiftMachine` owns it, and the solver only advises (section 9.8).

### 9.2 Inputs (`ShotInputs`, built once per loop in step 8 of `ARCHITECTURE.md` 5.1)

Plain fields, preallocated, logged as part of the loop record:

```java
public final class ShotInputs {
    // pose and motion (QbLocalizer best estimate, unslewed)
    public double xM, yM, thetaRad, vxMps, vyMps, omegaRadPerS, axMps2, ayMps2, alphaRadPerS2;
    public double covXX, covXY, covYY, covTT, fixAgeS; public boolean poseTrusted;
    public double velSdMps, omegaSdRadPerS;
    // mechanisms (measured)
    public double turretRad, turretRateRadPerS, hoodRad, hoodRateRadPerS, wheelRadPerS, wheelVarRel,
                  wheelAtReleaseRadPerS /* observer model over tau, 5.4 */, liftM;
    public boolean turretZeroValid, liftMoving;
    // ball and gate
    public BallType piece; public boolean ballStaged; public double gatePhaseRad, gateRateRadPerS;
    // timing
    public double tNowS, readToWriteS /* logged input: median of earlier loops, 5.6 */, pwmFrameS, batteryV;
    // target (from HiveModel or FlowerModel)
    public final ShotTarget target = new ShotTarget();
    // camera-relative path (section 11.4)
    public boolean cellTagsVisible; public double camAimX, camAimY, camAimZ, camAimAgeS;
}
```

### 9.3 Step by step, each loop

```
1  tau = readToWriteS + cmdToRelease(piece, gatePhase, gateRate)           (sections 5.6, 10.2)
2  Predict the robot at release (constant acceleration over tau, acceleration clamped to
   1.25 x SOTM_MAX_ACCEL_MPS2, never below it, and 6 rad/s^2): pose_r, v_r, omega_r. Any shot the
   ACCEL_TOO_HIGH gate lets through is therefore predicted with its real acceleration; the acceleration's
   own error enters sigmaR and sigmaPerp (11.2). The velocity is projected over tau + VEL_TAU_S, because
   the low-passed velocity lags by about VEL_TAU_S = 0.03 s under acceleration (LOCALIZATION.md 6.3;
   championship S16); the position over tau. Lead dead zone (S4): when |v| is under SOTM_LEAD_DEADBAND_MPS
   (3 sigma of Pinpoint's resting velocity noise, from the FL-LOC-2 still log, LOCALIZATION.md 13.4 [MEASURE]) and
   |omega| under its own 3 sigma, v_r and omega_r are taken as 0, so a still robot does not dither the lead.
3  Fixed point on the release point, at most 3 passes (stop when it moves under 1 mm):
   a  P = ReleaseGeometry.point(pose_r, psi_k, alpha_k, liftM, piece)            (in F)
   b  v_L = v_r + omega_r z_hat x (P - robotCenter_r) + psiDot_k z_hat x (P - turretAxis_r)
      (psiDot_k = the planned turret rate, last loop's psiDotFF)
   c  D = C - P (or the camera-relative vector when CameraRelativeAim is active, section 11.4);
      R = |D_xy|;  dz = C_z - P_z;  phi = atan2(D_y, D_x)
   d  Range and side checks: R and dz inside the grid; the horizontal approach (-D_xy_hat) within
      approachLimitRad of the inward normal; else NO_SOLUTION with OUT_OF_RANGE_NEAR, OUT_OF_RANGE_FAR,
      WRONG_SIDE, or OFF_AXIS.
   e  Candidates thetaG: warm start = the last loop's best +/-1.5 deg in 0.5 deg steps (7); cold start =
      16 evenly from 15 to 85 deg. For each candidate:
        s   = surface.lookup(R, dz, thetaG)                      (vg, tof, descent, arrive, dzdv, dzdth)
        u_g = vg (cos thetaG cos phi, cos thetaG sin phi, sin thetaG)
        u_s = u_g - v_L                                          (the vector method)
        V_s = |u_s|;  alpha_s = asin(u_s.z / V_s);  hood = alpha_s - dAlpha_p
        psiC = unwrapNear(wrap(atan2(u_s.y, u_s.x) - theta_r - pi - dPsi - trimPsi(piece, lift, R)),
                          turretRad, soft limits)
        omega_m = LaunchModel.wheelFor(V_s / (1 + trimV(piece, lift, R)), piece, V_feed)
        feasible if hood in [46, 79] deg (the lob alone may use 80 against the stop, 7.5),
                    omega_m <= omegaMaxAvail, psiC inside +/-190 deg,
                    descent in [DESCENT_MIN, DESCENT_MAX], arrive <= ARRIVE_MAX, tof <= 1.2 s
                    (the check's 250-step cap at 5 ms covers 1.25 s)
        score = robustness(s, V_s, ...)                          (section 9.4)
   f  Two golden-section steps on thetaG between the best candidate's neighbors (if it is not at an end).
   g  psi_k, alpha_k = the best candidate's turret and hood; repeat from a.
4  Hysteresis: keep last loop's thetaG unless the new best scores at least 0.10 higher or the old one is infeasible
   (stops hood dither). Add the stored model nudge from run A (9.6): omega_m x (1 + nudgeV), psiC + nudgePsi.
   Hood targets snap to 0.2 deg, wheel targets to 0.2% (ARCHITECTURE.md 5.4).
5  Turret feedforward rate, from the turret point's own velocity (championship S7): T = the turret axis
   in F at release, D_T = C - T, R_T = |D_T,xy|, v_T = v_r + omega_r z_hat x (T - robotCenter_r);
   phiDot = (D_T,y v_T.x - D_T,x v_T.y) / R_T^2;  psiDotFF = phiDot - omega_r
   (the line-of-sight rate to the target from the turret axis, minus the chassis yaw rate: the two
   feedforwards of SIMULATORS.md 11.2 item 7). Using the turret point keeps psiDot out of its own input
   (v_L holds the turret's own turn, 3b).
6  Check (section 9.6): run A flies the command and updates the nudge for the next loop; run B flies the measured
   mechanisms pushed to release and feeds the gate.
7  Fill ShotSolution; log it.
```

**Trims are applied exactly once.** `trimV` is the learned fractional excess of the real exit speed over the model
(real = (1 + trimV) x model), and `trimPsi` the learned excess of the real launch azimuth. The command divides by
(1 + trimV) and subtracts trimPsi (step e); the check (9.6) multiplies by (1 + trimV) and adds trimPsi once. Nothing
else applies them. `ShotTrimTest` proves it (section 20).

**Feed-window latch (priority A, championship S4 and S10).** From `FireMachine` FEED_ONE entry until the ball's
predicted release, the solver keeps two inputs that can jump: the **target** it fired at (`ShotTarget` copied at
entry; 1678 freezes its target while firing) and the **pose offset** of the fused pose (the correction the estimator
has absorbed, `LOCALIZATION.md`; 2910's burst latch). The odometry motion, the mechanism states, and the solve itself
stay live, so the turret keeps tracking the committed ball's shot. A CELL flip, a switch to camera-relative aim, or a
vision correction that lands inside the window applies from the next ball. Both latches are logged, and
`MovingShotSolverTest` covers them (section 20).

Each step uses preallocated objects and primitive fields only (`ZeroAllocTest`).

### 9.4 Choosing the elevation: the most robust shot

For each feasible candidate, the solver computes the make margins it would have if executed perfectly, in the
projected plane for that candidate's path direction (the descent from the surface and the approach azimuth phi), and
the error budget from section 11 using that candidate's sensitivities (`dzdvS`, `dzdthM`):

```
score = min( mLat / sigmaLat , mVert / sigmaVert )          (each margin to the nearer edge)
```

The best candidate has the highest score; ties (within 0.02) go to the lower shooter-frame speed V_s, then to the hood
angle nearer the measured one. This keeps FRC 5987's lesson (the lowest-speed shot with an entry constraint beats a
flat fast shot) and adds the rest of the error budget: near the minimum-speed elevation `dzdthM` is near zero, so hood
errors cost little, and the score finds that on its own [calc: at 140 in the minimum-speed elevation is 52.1 deg with
a 39.3 deg descent].

Minimum-speed shots, still robot, POLLEN, lift down, sea level, Cd 0.50, no lift [calc] (spec 10 agrees within 1%):

| Range | Speed | Elevation | Flight time | Descent | Arrival speed |
|---|---|---|---|---|---|
| 40 in (1.02 m) | 5.12 m/s | 67.5 deg | 0.54 s | 23.5 deg | 2.0 m/s |
| 60 in | 5.55 | 61.5 | 0.61 | 28.8 | 2.7 |
| 80 in | 6.01 | 58.0 | 0.68 | 33.7 | 3.4 |
| 100 in | 6.47 | 55.0 | 0.74 | 35.4 | 3.9 |
| 120 in | 6.93 | 53.5 | 0.81 | 38.1 | 4.4 |
| 140 in (3.56 m) | 7.37 | 52.1 | 0.876 | 39.3 | 4.78 |

The 140 in row was rechecked by an independent RK4 in the 2026-12-11 review (it was 7.38, 52.0, 0.87, 39.7, and 4.8);
the other rows are the original scratch script and are re-run by `FlightModelTest` [VERIFY].

Main-wheel speed for the 140 in shot at eta 0.80: 7.37 / 0.80 / 0.036 = 256 rad/s, about 2,445 rpm (motor about
3,670 rpm, 61% of free speed) [calc].

### 9.5 Warm start and convergence

- **Warm start:** the last loop's best thetaG, psi, alpha. Cold start when the last solution was infeasible, the
  target changed (CELL flip, piece change), or the pose jumped over 0.10 m. A warm bracket whose best is at its edge
  widens to a cold start next loop.
- **Convergence:** the only iteration is the release-point fixed point (step 3). A 10 deg turret change moves the
  release point by about 4 mm (it is about 22 mm from the turret axis), so 2 passes almost always meet the 1 mm test.
  If 3 passes do not, the solution is marked `NOT_CONVERGED` and the gate refuses (a test injects this).
- **Accuracy:** thetaG to 0.1 deg after the golden steps; the vector method is exact for drag in still air (drag acts
  on the ground velocity), so no flight-time recursion is needed. Spin effects are not exact (the spin axis follows
  the shooter, 6.1, and the surface's Sspin0 is a nominal value, 8.1); run A of the check and its persistent,
  rate-limited nudge (9.6) correct them over a few loops. The flight-time Newton solver (5962 and 1757 style) is kept
  only as a JUnit cross-check: both must agree within 1 cm at the CELL (`ARCHITECTURE.md` 9.1).

### 9.6 The per-loop check (verify): run A and run B

The solve says what to command. The check answers two different questions, so it makes two different RK4 runs. They
are kept apart because they measure two different errors: **model error** (the surface's nominal spin ratio Sspin0,
the spin axis following the shooter on the move) and **tracking error** (a turret that lags on purpose on the move, a
wheel still recovering from the last ball, a hood still moving). Feeding tracking error back into the command would
add an outer integral loop that fights the turret and flywheel controllers; it is never done.

**Run A: the command (model check).** Flies exactly the commanded state: the solver's psiC, hood target, and wheel
target (with trims applied once, without the nudge), from the predicted release point and v_L of 9.3.

```
A: V_exit = (1 + trimV) * eta_p(V_m_cmd, V_feed) * V_m_cmd;  alpha = hood_cmd + dAlpha_p;
   heading = theta_r + pi + psiC + dPsi + trimPsi;  spin from section 6.1
   FlightModel (h = 5 ms, at most 250 steps) -> biasVertA, biasLatA
```

Its bias is pure model-versus-surface error. It sets a **persistent nudge**, stored with the solution and carried
from loop to loop: `nudgeV` (fractional wheel speed) and `nudgePsi` (rad), each moved toward its target
`-biasVertA / (dzdvS cos delta) / V` and `-biasLatA / R` through a first-order low-pass (`NUDGE_TAU_S` = 0.15 s
[TUNE]) and a rate limit (at most 0.1% and 0.05 deg per loop [TUNE]), clamped to +/-1.5% and +/-0.5 deg (beyond that
the surface is wrong: alert "Rebuild the shot surface"). It resets on a cold start (9.5). The nudge is added to the
command in step 4 of 9.3. Run A is the only source of the nudge.

**Run B: the measured mechanisms (gate check).** Flies what would really happen if the gate turned this loop, with
every measured mechanism state pushed to the release time tau:

```
psi_rel   = turretRad + turretRateRadPerS * tau            (clamped to the soft limits)
alpha_rel = hoodRad + hoodRateRadPerS * tau + dAlpha_p     (Axon feedback and its 3-sample rate; clamped to the hood range)
V_m_rel   = WheelSpeedObserver.predictAtRelease(tau) * r1  (the observer's own model over tau, 5.4)
V_exit    = (1 + trimV) * eta_p(V_m_rel, V_feed) * V_m_rel (trim applied once)
launch    = V_exit along (alpha_rel, theta_r + pi + psi_rel + dPsi + trimPsi), plus v_L;  spin from section 6.1
FlightModel (h = 5 ms, at most 250 steps) to the target plane; ApertureCheck -> crossing p*, margins, beta,
    descent, arrival
sample 60 arc points (every 1/59 of the flight) into ShotArc for display, the obstacle check, and the G410 check
```

Run B alone feeds P(make) (12.1) and the fire gate. It never changes the command. Both runs fit inside the
500-step budget (two runs of at most 250, section 14).

**Still robot, settled mechanisms:** the two runs fly the same state (apart from the nudge), so run A is skipped and
its bias is taken from run B (`rk4Steps` drops to one run). That is the "skip a run at still shots" lever below.

**Test (`ShotCheckSplitTest`).** (1) A turret that lags its target by a steady 0.5 deg on the move: the nudge and the
command must not wind up (nudgePsi stays under 0.05 deg after 200 loops), while run B's lateral bias shows the lag.
(2) A wheel 6% low right after a ball and recovering: the command is unchanged, run B's predicted wheel speed at
release is within 0.5% of the sim's true speed at release. (3) A surface built with Sspin0 0.0625 against a truth of
0.053: the nudge converges to remove the bias within 20 loops, with no overshoot over 10%.

Outputs (from run B): `missM` (distance from p* to the aim point in the projected plane), signed bias along the
lateral and vertical axes, the four margins, and `verified = true`; from run A: `biasLatA`, `biasVertA`, and the
updated `nudgeV`, `nudgePsi`. **The check stays on the main thread.** If the hub benchmark puts it over 0.3 ms p95,
the first lever is the step count (cap the arc sampling, skip run A at still shots and on the UNKNOWN path, 9.9); only
if that fails does it move to a dedicated verify lane (its own thread, never queued behind a plan or a
rebuild, `ARCHITECTURE.md` 9.1). Then the gate uses the newest verify result only if it is under 60 ms old and the
current solution matches the verified one **after the verified one is pushed forward by the logged turret rate**
(turret within 0.3 deg of `psi_v + psiDot_v x age`, hood within 0.3 deg, wheel within 0.5%), else it refuses with
`VERIFY_STALE` (a new fire reason, section 23). A fixed 0.3 deg window would refuse every shot on the move, where
the turret is meant to be turning.

### 9.7 When there is no solution

`ShotSolution.feasible = false` with `NoShotReason` bits (the ones that blocked every candidate): `OUT_OF_RANGE_NEAR`,
`OUT_OF_RANGE_FAR`, `OUT_OF_SURFACE`, `HOOD_LIMIT_LOW`, `HOOD_LIMIT_HIGH`, `WHEEL_LIMIT`, `TURRET_LIMIT`, `WRONG_SIDE`,
`OFF_AXIS`, `DESCENT`, `ARRIVAL`, `BLOCKED` (arc hits the HIVE frame), `NOT_CONVERGED`, `NO_TARGET`. The fire gate
shows `NO_SOLUTION` with the first bit as the sub-reason.

What the robot does:
- **Aim keeps tracking a best effort:** the turret points along the bearing to the target (clamped), the hood and
  wheel go to the nearest feasible candidate of the last 0.5 s (or the hood's mid angle and the idle speed), so the
  shot is ready the moment it becomes feasible.
- **The driver is told which limit:** Driver Station line and LED pattern ("Too close: back up 0.4 m", "Too far",
  "Wrong side of the HIVE", "Turret at its limit: turn the robot left"). The distance hint comes from the surface's
  range bounds.
- **AUTO_SCORE never fires; AIM_ASSIST and MANUAL refuse too** (MANUAL's hand shot uses its preset, not the solver).
- **AUTO:** the planner counts it as a failed SHOOT step and re-plans (`ARCHITECTURE.md` 11.2); the RT "drive to the
  best spot" assist drives toward the feasible region.

### 9.8 Lift advice

Every 8th loop (rotating slot, no extra transactions) the solver also scores the other lift state at the same pose.
The lift-advice score is **surface-only**: one warm pass (at most 9 lookups) and the robustness score of 9.4, with no
RK4 run. It is **skipped** (moved to the next loop's slot) on any loop that runs a cold start or the UNKNOWN path
(9.9), so it never stacks on the worst case (section 14). `ShotSolution.liftAdviceScore` lets `LiftMachine` raise the shooter when the raised shot scores much better (2 to 6%
less speed and a steeper descent at long range [calc in the spec]); the lift never moves while a ball is between S2
and the wheels (`ARCHITECTURE.md` 10.2).

### 9.9 Unknown ball type

S1 sees a fast POLLEN for only about 10 ms, so at full indexer speed about half the balls could reach the gate
UNKNOWN [est, 2026-12-11 review]. Typing is therefore recovered before the shot, in `IndexMachine`
(`ARCHITECTURE.md` 10.2): the indexer slows to `TYPE_SPEED` while a ball crosses S1, and a second S1 sample is taken
when the ball stops at the gate position P1. The sim's S1 plant models the sensor's integration period, and the bench
test and the sim regression both gate the UNKNOWN rate (`TEST-PLAN.md` 4.10 and 6.3).

If the head is still UNKNOWN, the solver solves both pieces. POLLEN and NECTAR need launch speeds within 0.5% of each
other at the same range [calc in the spec], but eta differs by about 3%, so the wheel speeds differ: the robot
commands the mean of the two wheel speeds and runs the check for both pieces. To stay inside the loop budget
(section 14), the UNKNOWN path is cut down: the second piece's solve is one warm pass (at most 9 lookups) from the
first piece's best elevation and converged release point (moved by the per-piece release offset of 5.5); **run A is
skipped** (both pieces' nudges hold their last values); each piece gets **one run B** (two runs, at most 500 steps
in all); and lift advice is skipped on that loop (9.8). If the hub benchmark still finds this loop over budget, the
fallback is to check one piece per loop, alternating, with the gate needing both results from the last 2 loops.
**Every mode, AUTO_SCORE included, may
fire when both piece checks pass the mode's threshold** (in practice short and middle range, where 1.5% of speed costs
little). Otherwise the gate refuses with `NO_BALL_STAGED`, sub-reason `TYPE_UNKNOWN`.

## 10. Shoot on the move

### 10.1 The vector method

Air is still in the field frame, so only the ball's ground velocity sets its path, drag and lift included. The solver
finds the ground launch vector u_g from the surface and subtracts the launcher velocity v_L (section 9.3). This is
exact for drag; spin effects (the spin axis follows the shooter) are corrected by run A of the check and its
persistent nudge (9.6). No virtual-target loop is needed.

`v_L` includes three parts: the robot's velocity, the robot's turn times the lever from the robot center to the release
point, and **the turret's own turn times the lever from the turret axis to the release point** (about 22 mm; at
5 rad/s of turret rate that is 0.11 m/s, as large as a slow drive).

Worked example [calc]: a POLLEN shot at 100 in (2.54 m), still: 6.47 m/s at 55 deg. Moving 0.5 m/s square to the
shot line: the shooter-frame speed is 6.48 m/s (+0.3%), the turret leads by 7.7 deg, and the shooter-frame elevation
is 54.8 deg.

**Drift-time lead for Mode 2 table and lane shots (priority A, championship S5).** A table or lane-mode shot of AUTO
Mode 2 (`AUTO-PLANNER.md`) does not run the vector solve but still leads for the robot's motion. The preset hand shot
(12.3) and MANUAL's preset shots are **declined from S5**: they stay still-only (they feed only under 3 in/s and
15 deg/s, `PORT-MAP.md` 6.2), so they need no lead. It aims at C - v_L x T, where v_L is the launcher velocity of 9.3
(from Pinpoint velocity, which stays good without a pose fix) and T is the flight time of the preset's (or the
table row's) shot from the surface, and it sets the wheel speed for the range to that led point. 1678's one-pass lead
from the current distance grows wrong with radial speed (`CHAMPIONSHIP-CODE.md` 9.8), so radial motion still has its
own lower limit (10.3). `DriftLeadAgreementTest` checks that the vector method and "table plus drift-time lead" agree within
1 cm at the CELL at 0.5 m/s sideways (section 20).

### 10.2 Latency and lead

| Delay | Value | How it is handled |
|---|---|---|
| Limelight capture to result | capture time = read stamp minus (staleness + capture latency + targeting latency) as the Limelight reports them (`LOCALIZATION.md` 3.3 and 8.3; championship L1 adds the hub-stamp form, and FieldLab FL-LOC-3 picks one and sets `LL_TIME_TRIM_MS`) | Fusion uses the capture time against `OdomHistory` and `MechanismHistory` (`ARCHITECTURE.md` 8.1), so the pose is "now" |
| Pinpoint read | read this loop | the velocity is fresh |
| Velocity low-pass | `VEL_TAU_S` = 0.03 s [est, TUNE] (`LOCALIZATION.md` 6.3) | the velocity projection runs over tau + `VEL_TAU_S` (9.3 step 2); raw and filtered velocity are both logged at every release (championship S16) |
| Read to write | median of earlier loops' read-to-write times (about 10 to 20 ms [est]), copied into the logged inputs at step 3 (5.6) | in tau |
| Servo PWM frame | 0 to 20 ms at 50 Hz (mean 10 ms, standard deviation about 5.8 ms) | mean in tau, spread in `SIGMA_TAU_S` (5.6) |
| Gate command to ball release | about 0.12 s [est]: gate phase to release angle, rise, pinch (section 5.6) | in tau, from `GateCrank`'s phase |
| Mechanism motion until release | measured turret and hood rates times tau; wheel speed from the observer's model | run B uses all three (9.6) |

The fire decision is made in a loop's decide phase and the gate command leaves in the same loop's write phase, so the
loop period does not add timing error; only the jitter of tau does (`SIGMA_TAU_S` = 8 ms [est], section 11; the PWM
frame alone is about 5.8 ms of it at 50 Hz, so the rest has about 5.5 ms). At
1 m/s, 20 ms of unmodeled delay is about 2 cm of miss; at 3 m/s it is 6 cm (1757's 15 cm at 3 m/s with no latency
model at all).

### 10.3 Limits (hard gates) and the ladder

The P(make) gate already grows the error budget with speed. The hard limits stay because the error model can be
optimistic before it is calibrated at speed:

| `QbTuning` value | Start [est] | Ceiling | Fire reason |
|---|---|---|---|
| `SOTM_MAX_SPEED_MPS` | 0.50 | 2.0 (shot speed at least twice robot speed, Oblarg) | `TOO_FAST` |
| `SOTM_MAX_RADIAL_MPS` (toward or away from the HIVE) | 0.30 | 1.5 | `TOO_FAST` |
| `SOTM_MAX_YAW_DEGPS` | 60 | 180 | `TURNING_TOO_FAST` |
| `SOTM_MAX_ACCEL_MPS2` | 1.0 | 3.2 (the 0.328 g TeleOp cap) | `ACCEL_TOO_HIGH` |
| `SOTM_MAX_TURRET_RATE_FRAC` (needed turret rate over its top speed, about 300 deg/s [est]) | 0.6 | 0.8 | `TURRET_OFF_TARGET` |

Radial motion has its own, lower limit because it is the worst case (it changes the range during the flight, and
range errors cost height): Oblarg's result says to drive across the shot line. TeleOp shows a hint arrow when the
driver could cross the line instead, and the AUTO planner's SHOOT lanes run across it.

These limits refuse a shot; they never slow the drive. Slowing the drive is `ARCHITECTURE.md` 12's `SpeedBudget`
(championship D1, priority A): the lowest of named limit requests, slewed, applied to the shaped stick, with
`Drive/LimitReason` published. The shot solver may post a "shot armed" request at the current ladder level's speed,
but that request is **off by default** until the drivers try it.

**Planned (priority B, after the first ladder data; championship S11 and `SIMULATORS.md` 11.2 item 8).** Two knobs,
fitted from the P8 ladder shots and chosen only by data: `V_TRANSFER` (default 1.0, bounds 0.8 to 1.1 [TUNE]), the
fraction of the launcher velocity v_L the ball really carries; and the velocity source for the lead, a blend of the
commanded chassis velocity and the measured one, `v = w v_cmd + (1 - w) v_meas` (start w = 0 in TeleOp, 0.5 in AUTO,
where Pedro's command is smooth), with the measured-minus-commanded residual low-passed at 0.1 s (MoSim's form: no
lag while accelerating, unlike a plain low-pass). The truth sim compares the sources first (V10, section 16.2). Until
then v_L is the measured velocity of 9.3 and `V_TRANSFER` is 1.0.

**The ladder** (`QbShotCalibration` OpMode, practice only; levels L0 still, L1 0.5 m/s and 60 deg/s, then +0.25 m/s
and +30 deg/s per level): promote when at least 20 moving shots at the level have a make rate no more than 5 points
below the still make rate and the mean predicted-vs-seen bias is under 3 cm; demote when the last 10 shots at the
level fall 15 points below. Each change is logged, saved as a tunable, and written to code before an event
(`MATCH_LOCK` freezes it). The desktop sim (section 16, V4) predicts where the ladder should stop before anyone
drives.

## 11. Inputs and their uncertainty (`ShotInputs`, `ShotUncertainty`, `CameraRelativeAim`)

### 11.1 Where each input comes from

| Input | Source | Note |
|---|---|---|
| Pose and covariance | `QbLocalizer` best estimate (the estimator's fused pose) and `PoseUncertainty`, unslewed (`ARCHITECTURE.md` 8.2) | Never the slewed Pedro view |
| Velocity, turn rate | Pinpoint, this loop, low-passed with `VEL_TAU_S` = 0.03 s (`LOCALIZATION.md` 6.3) | Low noise; error grows with speed (wheel slip). The filter's lag is in the projection (9.3 step 2, 10.2); raw and filtered values are logged at every release (S16) |
| Acceleration | 0.1 s filter of the velocity (`LOCALIZATION.md` 6.3) | Used only over tau. The planned commanded-plus-residual source is in 10.3 (priority B) |
| Pose offset during the feed window | Latched at `FireMachine` FEED_ONE entry (9.3, S10) | A vision correction inside the window applies from the next ball |
| Tilt and tilt rate | Hub IMU pitch and roll (`LOCALIZATION.md` 6.4 cadence, about 2 Hz; every loop for 0.5 s after a Pinpoint `BUMP`, the tilt watch of `LOCALIZATION.md` 1 item 7 and 6.5, championship L3; a silent IMU is `TILT_UNKNOWN`, never level) | Only the `TILTED` and `ROCKING` gates (12.4) and the tilt logged at release (S14 data) |
| Wall sensors | Into fusion only (1-axis updates near walls) | They tighten the pose at GARDEN, LOADING ZONE, and FLOWER shooting spots; the solver never reads them directly |
| Limelight | Into fusion (turret-aware tag solve); plus camera-relative aim (11.4) and the aim cross-check (11.3) | Fire only with a recent fix (user decision 13) |
| Turret, hood, wheel, lift | Through Bore (offset zero), Axon feedback, `WheelSpeedObserver`, lift encoder | Measured values feed the check |
| Battery | Paced read, 0.5 s low-pass | Wheel ceiling and `LOW_BATTERY` |

### 11.2 The error budget

Defaults below are [est] until calibration replaces them with measured spreads (section 17). All one standard
deviation.

| Term | Default | Replaced by |
|---|---|---|
| `sigmaPos` along and across the shot | 25 mm right after a fix, plus 1% of the distance driven since the last accepted fix | Fusion covariance (live) |
| `sigmaHeading` | 0.5 deg | Fusion covariance |
| `sigmaVel` | 0.02 m/s + 3% of speed | FieldLab Pinpoint test |
| `sigmaAcc` | 0.3 m/s^2 + 10% of the acceleration | FieldLab Pinpoint test (the 0.1 s filter's error) |
| `sigmaTau` | 8 ms: sqrt(5.8^2 + 5.5^2), the 50 Hz PWM frame phase (5.6) plus loop jitter, gate phase, rise, and pinch | P6 LED sync video |
| `sigmaTurret` | 0.3 deg (backlash and flex, worse raised) | P7 make maps |
| `sigmaHood` | 0.5 deg | Hood sweep against a digital angle gauge |
| `sigmaWheelRel` | 1.0% [est] until C2; never the 0.3% design target | The bench-measured observer error from C2 (5.4): the steady value, and the post-shot value for the first 100 ms after a ball |
| `sigmaEtaRel` per piece (ball-to-ball launch scatter) | 1.0% | P3 video fit residual |
| `sigmaModelLat`, `sigmaModelVert` | 20 mm, 30 mm | P7 make maps (residuals after the fit) |

Combined, for the chosen candidate (T = flight time, v_par and v_perp the launcher velocity along and across the
shot, delta the descent):

```
sigmaV/V    = sqrt(sigmaEtaRel^2 + sigmaWheelRel^2)
sigmaR      = sqrt(sigmaPosPar^2 + (T sigmaVelPar)^2 + (v_par sigmaTau)^2
                   + (0.5 tau^2 sigmaAccPar)^2 + (tau T sigmaAccPar)^2)
sigmaPerp   = sqrt(sigmaPosPerp^2 + (T sigmaVelPerp)^2 + (v_perp sigmaTau)^2 + (R sigmaAz)^2
                   + (0.5 tau^2 sigmaAccPerp)^2 + (tau T sigmaAccPerp)^2),
              sigmaAz = sqrt(sigmaTurret^2 + sigmaHeading^2)
sigmaZatR   = sqrt((dzdvS V sigmaV/V)^2 + (dzdthM sigmaHood)^2)
sigmaLat    = sqrt(sigmaPerp^2 + sigmaModelLat^2)
sigmaVert   = sqrt((cos delta sigmaZatR)^2 + (sin delta sigmaR)^2 + sigmaModelVert^2)
```

(Errors at fixed range project onto the plane square to the path by cos delta; range errors move the crossing along
the path's drop by sin delta.)

Worked example, still POLLEN at 100 in (descent about 35 deg), just after a fix [calc, est inputs]: the height
sensitivity at 100 in is about 4.5 to 5 cm per 1% of speed (scaled from 6.75 cm per 1% at 140 in, 4.3; the code uses
the surface's `dzdvS`), so sigmaV/V = 1.04% gives about 5 cm at fixed range [est]; the hood adds about 0.7 cm; range
2.5 cm; with the model term, sigmaVert is about 5.5 cm. The margins around the aim point (worked at the plane-based alternative of 7.1, 0.170 m above the lip; recomputed at `hive.aimZ` once FieldLab measures the CELL) are
about 13 cm below and about 14 cm above: the top margin is set by the sloped roof (32.6 deg), where the ball center must
stay r_b / cos 32.6 = 42 mm under the edge, so it is about 143 mm at the center line, not 150. That is 2.4 and 2.6
sigma; sigmaLat is about 4 cm against 22 cm. P(make) is about 0.97 for this still shot right after a fix [est]; it
falls with fix age, speed, and range. (This example uses the post-C2 target of 0.3% for the wheel term; with the
pre-C2 default of 1.0%, sigmaV/V is 1.4%, sigmaVert about 6.4 cm, and P(make) a few points lower [est].) Launch-speed scatter and the model term
dominate, which is why the observer, its bench-measured error, and the eta fit matter most.

### 11.3 Live Limelight cross-check

When our up CELL's tags are in view, `CameraRelativeAim` computes the bearing and range to the aim point from the
camera alone (tag pose in the camera frame [VERIFY the Limelight 3A API], camera pose from the turret angle and lift
height at capture time, the tag-to-aim offset from 7.4). If the fused-pose bearing differs by more than
`AIM_XCHECK_DEG` = 1.5 deg [TUNE] or the range by more than 0.10 m, `sigmaAz` and `sigmaR` are inflated to cover the
difference (so P(make) drops honestly) and the disagreement is logged and alerted. This is how the live Limelight
protects the shot even when the fusion has accepted a bad update.

### 11.4 Camera-relative aim (`CameraRelativeAim`)

When the fused pose is untrusted (`poseTrusted` false) but our CELL's tags were seen within `CAM_AIM_MAX_AGE_S` =
0.15 s [TUNE], the solver replaces C - P with the camera-relative vector (moved to the release point through the
turret and lift geometry) and pushes it forward by the odometry motion since capture (Pinpoint velocity stays good
even when its position offset is not). `sigmaPos` becomes the tag solve's spread [est 30 mm at 2.5 m, MEASURE in
FieldLab test 6]. The gate needs P(make) at least `CAM_AIM_MIN_P` = 0.90 [TUNE]. `TAG_ON_MOVING_CELL` (HIVE mid-tip)
blocks it.

## 12. Shot quality and the fire gate (`FireGate`, `FireReason`)

### 12.1 P(make)

From the check (section 9.6): the predicted crossing p* sits at signed biases inside the projected aperture, with
margins to the boundary on each side. Per axis:

P(make) is the chance that a 2D normal error (sigmaLat across, sigmaVert up, centered on the predicted crossing p*)
lands the ball center inside the **shrunk projected polygon**: the projected opening with every edge moved in by the
ball's clearance (r_b for an edge square to the axis, r_b / cos(slope) for a sloped edge, so 42 mm for POLLEN under
the 32.6 deg roof). It is integrated, not split into two independent axes, and **only over the shrunk polygon's own
lateral extent**:

```
P_make = sum over pieces [x_i, x_i+1] of  GaussLegendre8( f, x_i, x_i+1 )
f(x)   = phi((x - x*) / sigmaLat) / sigmaLat
         * [ Phi((top(x) - z*) / sigmaVert) - Phi((bottom(x) - z*) / sigmaVert) ]
pieces = [xL, xR] (the shrunk polygon's lateral extent; nothing outside it is integrated), split at the lateral
         coordinate of every shrunk-polygon vertex (x = -w, 0, +w for a head-on shot; up to 5 split points when an
         off-axis entry shears the projected polygon), and also at x* +/- 2.5 sigmaLat when a piece is wider than
         6 sigmaLat; at most 4 pieces
top(x), bottom(x) = the shrunk polygon's upper and lower edges, each linear on every piece
```

**Why not Gauss-Hermite.** The earlier version used 8-point Gauss-Hermite nodes across the whole lateral axis. That
rule is only accurate for smooth integrands, and this one is not: it drops to zero at the shrunk polygon's vertical
sides and has a kink at the roof peak. Checked on a 1-D step at b standard deviations against Phi(b), the 8-point rule
was off by -0.19 at b = 0.5, +0.032 at 1.0, -0.060 at 1.5, and +0.013 at 2.0 [calc, 2026-12-11 review], and it jumped
in steps as x* moved. Real shots land in that range: an off-axis approach at the allowed 55 deg leaves a projected
half-width of about 254 x cos 55 - 35.5 = 110 mm, which is 1.6 to 2.2 sigma at a moving sigmaLat of 5 to 7 cm, right
where the 0.80 threshold sits. Splitting at the vertices makes every piece smooth (a Gaussian weight times a smooth
function), so 8-point Gauss-Legendre per piece is accurate to about 1e-5 or better for pieces up to 6 sigmaLat wide,
and the extra split keeps wider pieces there [calc, 2026-12-11 fix pass].

**Shortcut.** On a piece where `bottom(x)` is constant (the lip edge of a head-on shot), the bottom term is closed form,
`Phi((bottom - z*) / sigmaVert) * [Phi((x_i+1 - x*) / sigmaLat) - Phi((x_i - x*) / sigmaLat)]`, and only the top term
uses the nodes. A fully rectangular region would be one product of two Phi differences.

Phi is the standard normal CDF, by the Abramowitz and Stegun 26.2.17 rational form (error under 1e-7, no allocation,
deterministic); phi is one `StrictMath.exp`. The nodes and weights are constants; the polygon edges are 5 line
segments, so `top` and `bottom` are a few multiply-adds. Cost: at most 4 pieces x 8 nodes x 3 transcendental calls =
96 per integral (section 14). The old product of two one-axis probabilities treated the roof as flat at its highest
point and was **optimistic**, not conservative, for a ball near the sloped roof.

**Tests.** The sim's calibration test (V2) checks the result. `ShotUncertaintyTest` checks the integral against a
100,000-sample brute force within 0.005 on a fixed case set that includes: margins of 0.5, 1.0, 1.5, and 2.0 sigma on
each side; an off-axis entry at 0, 30, and 55 deg; p* biased toward either side and toward the roof peak and the roof
corners; and sigmaLat from 1 cm to 10 cm. It also checks that P(make) changes smoothly as x* moves in 1 mm steps (no
step larger than 0.002 between neighbors).

### 12.2 The confidence score

```
confidence = 100 * cbrt(P_make * qFix * qPose) * (all hard gates pass ? 1 : 0)
qFix  = 1 for a fix age up to 0.5 s, falling linearly to 0 at FIX_MAX_AGE_S = 1.5 s [TUNE]
qPose = 1 when trust is LOCKED and the aim cross-check (11.3) passes, 0.7 when either fails [TUNE]
```

A geometric mean, so any zero blocks (`ARCHITECTURE.md` 9.4). Every term and every hard gate is logged each loop.

### 12.3 Thresholds by mode

| Mode | Fires when | Default [TUNE] |
|---|---|---|
| TeleOp AUTO_SCORE | confidence at least `AUTO_FIRE_MIN_CONF` and P_make at least `AUTO_FIRE_MIN_P`, for 2 loops in a row, and no `HOLD_FIRE`; once a volley has started, the next balls keep firing while P_make stays at or above `AUTO_FIRE_KEEP_P` (hysteresis) | 85, 0.80, and 0.75 |
| TeleOp AIM_ASSIST | RT held, hard gates pass, P_make at least `ASSIST_MIN_P` | 0.50 |
| TeleOp MANUAL, and the preset hand shot in every mode | MANUAL: RT held fires the preset; AUTO_SCORE and AIM_ASSIST: D-pad up held is the hand shot (bindings in `PORT-MAP.md` 6.2, the single Bindings table); only rule and safety gates (`RULE_LOCK`, `HIVE_TIPPING`, `EH_LOST`, `GATE_FAULT`, `ZERO_INVALID` for the turret) **plus `NO_RECENT_FIX`** | none beyond those. The user's decision 13 ("fire only with a recent Limelight fix") applies to the hand shot too: no fix, no shot. The open question (README A12) is only whether to make an exception for the preset shot, which uses its preset, not the pose |
| AUTO (both modes) | the task's `minPMake` (the planner may lower it near the end of AUTO when holding balls has no value) | 0.75 |

**Uncalibrated robot.** Until `measured.json` records calibration stage C2 (section 17), AUTO_SCORE and AUTO firing
refuse with `UNCALIBRATED` (a new reason, section 23); AIM_ASSIST and MANUAL work, so the first practice sessions can
still shoot.

**Enter and exit hysteresis (priority A, championship S3).** A 4-ball volley must not stall on a threshold flicker.
A volley is the balls fired with no gap over `VOLLEY_GAP_S` = 0.5 s [TUNE] between gate commands and no change of
target or piece; inside it, P_make only has to stay at or above `AUTO_FIRE_KEEP_P` = 0.75 (AUTO uses the task's
`minPMake` minus 0.05 the same way). The turret's "on target" uses the same pair: it enters at 1.0 deg and stays on
until 1.5 deg (`TURRET_ON_ENTER_DEG`, `TURRET_ON_STAY_DEG` [TUNE]). The hard rule and safety gates have no
hysteresis. `FireGateTest` covers both edges (section 20).

**Overrides clear exactly one reason (priority A, championship S6).** A practice override, or a level of the
driver's scoring ladder (`PORT-MAP.md` 6.2, championship D7), names the one `FireReason` it clears and clears only
that one; nothing joins an override to the whole gate with an "or" (6328's mistake, `CHAMPIONSHIP-CODE.md` 9.8). The
preset hand shot is not an override: it is the mode in the table above, with its own listed gates.

### 12.4 Every fire reason and its test

| Reason (`ARCHITECTURE.md` 9.4) | Condition | Threshold [TUNE unless marked] |
|---|---|---|
| `NO_SOLUTION` | `ShotSolution.feasible` false (sub-reason from `NoShotReason`) | section 9.7 |
| `MISS_TOO_BIG` | P_make under the mode's threshold | 12.3 |
| `WHEEL_NOT_AT_SPEED` | observer speed (never the setpoint, 5.4) outside +/-2% of the target (kept as a plain readout even though P_make also sees it); the observer's input older than one loop refuses | 2% (spec gate) |
| `TURRET_OFF_TARGET` | turret error over 1.0 deg to enter "on target", staying on until 1.5 deg (12.3 hysteresis), or the needed turret rate over the limit in 10.3 | 1.0 and 1.5 deg |
| `TILTED` (new, priority A, S1) | pitch or roll over `TILT_FIRE_MAX_DEG`, **or** the IMU tilt sample missing or older than 1.5 times the IMU's real read period (at the default cadence of about 2 Hz, 0.75 s), or `TILT_UNKNOWN` from `LOCALIZATION.md`. **Fails closed**: a missing IMU is never "level" (1678 and 6328 fail open, `CHAMPIONSHIP-CODE.md` 9.8) | 5 deg [TUNE] |
| `ROCKING` (new, priority A, S2) | the largest pitch or roll rate over the last 0.3 s above 0.3 rad/s (254). It exists only while the IMU is read every loop (the post-`BUMP` tilt watch, or the armed burst below); inside that window, an empty or short history refuses (254's `orElse(0.0)` passes) | 0.3 rad/s over 0.3 s [TUNE] |
| `TURRET_CLAMPED` | the solution sits within 2 deg of a soft limit | 2 deg |
| `HOOD_OFF_TARGET` | hood feedback more than 0.8 deg from the target, or the stall-release flag set | 0.8 deg |
| `ZERO_INVALID` | turret zero not valid (`TurretZero`) | rule |
| `NO_RECENT_FIX` | fix age over `FIX_MAX_AGE_S` (user decision 13) | 1.5 s |
| `TOO_FAST`, `TURNING_TOO_FAST`, `ACCEL_TOO_HIGH` | section 10.3 limits | 10.3 |
| `LIFT_MOVING` | lift speed over 5 mm/s or `LiftMachine` MOVING | rule |
| `NO_BALL_STAGED` | `IndexMachine` has no ball at the gate (sub-reason `TYPE_UNKNOWN` for an untyped ball whose two piece checks do not both pass, 9.9) | rule |
| `HIVE_TIPPING` | `HiveModel` mid-tip or settle window | rule |
| `OUTSIDE_ENVELOPE` | release point outside the field or the robot outside its legal area for shooting | rule |
| `LOOP_OVERRUN` | last loop over 40 ms | `ARCHITECTURE.md` 5.7 |
| `SURFACE_REBUILDING` | auto-fire waits for a practice rebuild (`ARCHITECTURE.md` 9.3) | rule |
| `EH_LOST`, `GATE_FAULT`, `LOW_BATTERY` | `ARCHITECTURE.md` 7.2 | 7.2 |
| `HOLD_FIRE` | driver veto held | rule |
| `RULE_LOCK` | G410 before the unlock (lob, or `FLOWER_PATH_CONFLICT`), G417 (not our up CELL), G403 and G404 windows | rule |
| `VERIFY_STALE` (new) | only if the check moved to its own lane: result too old, or not matching the current solution after extrapolation by the logged turret rate (9.6) | 60 ms |
| `UNCALIBRATED` (new) | calibration stage under C2 (12.3) | rule |

**Every sensor-fed term fails closed (S6).** The pose terms (fix age, trust), the wheel (observer), the turret
(Through Bore), the hood (Axon feedback), the lift (encoder), the ball (S1 and S2), and the IMU (`TILTED`, `ROCKING`)
each refuse when their source is stale, missing, or faulted; none counts as "fine" by default. `FireGateSourceLossTest`
(section 20) cuts each source in turn.

**The armed IMU burst (option, measured first).** The hub IMU is an I2C read outside the bulk read, so the default
cadence stays about 2 Hz plus the post-`BUMP` burst. Reading it every loop while a ball is staged and AUTO_SCORE or
AIM_ASSIST is armed would make `ROCKING` cover every shot; it is turned on only after FieldLab measures its cost
against the loop budget (`ARCHITECTURE.md` 5, transaction counts in `TEST-PLAN.md` 3.5) [MEASURE].

## 13. Threads, hand-off, determinism, and replay

| Work | Thread | How it reaches the loop |
|---|---|---|
| Per-loop solve, check, gate | OpMode main thread (step 8 of `ARCHITECTURE.md` 5.1) | Directly; `ShotSolution` is logged every loop |
| Practice surface rebuild | `ComputeWorker`, lowest priority, chunked by elevation row with a cancel flag, never while AUTO or TeleOp is RUNNING (the rebuild rule in 8.2) | `Mailbox`: `SurfaceJob(seq, piece, inputBlock)` -> `SurfaceResult(seq, piece, inputHash, contentCrc, surface)`. Step 3 copies a fresh result into `Inputs.worker` (the hashes, not the arrays); the swap happens at the loop boundary and is a logged input (`ARCHITECTURE.md` 9.3) |
| RK4 check | Main thread; only if the hub benchmark forces it, a dedicated verify lane (never the plan worker) | `VerifyJob(seq, solution snapshot, turret rate)` -> `VerifyResult(seq, margins, bias, crossing)`, used under the rules in 9.6 |
| Planner shot scoring (SHOOT task value and lane choice) and the RT spot assist | `ComputeWorker` inside the plan job | The planner owns its own `MovingShotSolver` instance (solvers are never shared between threads); it reads the same immutable `ShotSurface` |

**Thread safety.** A `ShotSurface` is immutable after the builder finishes (final arrays, handed over through the
`Mailbox`'s sequence-number publish), so both threads may read it. A `MovingShotSolver` holds scratch state and
belongs to one thread.

**Replay.** Replay feeds the logged worker hashes back at their logged loops. The 1.44 MB surface is too big to log,
so `ReplayHarness` rebuilds a surface from the logged input block (a pure, deterministic function, with `StrictMath`)
before the replay starts and checks its `contentCrc` against the log; a mismatch flags the replay as "surface not
bit-identical" instead of failing silently. This is the one place replay runs a worker job's code, and it is listed in
section 23.

## 14. Budgets

| Budget | Value | Test |
|---|---|---|
| Per-loop shot time, hub p95 | about 0.75 ms [est] for a typical moving shot (warm start, one piece): surface lookups (27 with 3 passes, 16 corner reads each) about 0.08 ms, lift advice (every 8th loop, 9 lookups, no RK4) about 0.03 ms, vector math and trig about 0.05 ms, error budget and the P(make) integral about 0.05 ms, run A and run B at up to 250 steps each about 0.5 ms (run A skipped when still), aperture and arc about 0.05 ms, gate about 0.02 ms. Budget 1.0 ms (`ARCHITECTURE.md` 9.2) | `CpuBudgetTest` (laptop time times the FieldLab hub factor, 3x margin in CI) and `QbHubBenchmark` on the hub, with the full loop running |
| **The true worst-case loop** (designed to fit; the budget scenario must contain it) | **UNKNOWN head on a cold start, moving**: first piece cold (18 lookups x 3 passes = 54), second piece one warm pass (9), so 63 lookups (cap 72) about 0.18 ms; run A skipped, one run B per piece (2 x 250 = 500 steps) about 0.5 ms; two P(make) integrals about 0.1 ms; vector math, apertures, and two arcs about 0.12 ms; gate 0.02 ms; lift advice skipped. About **0.92 ms** [est] against 1.0 ms. The other candidates are lower: a cold start with one piece (54 lookups, two runs, no lift advice) about 0.85 ms; a warm loop with lift advice (36 lookups, two runs) about 0.8 ms. Lift advice never runs on a loop with a cold start or two pieces (9.8). If the hub measures the worst loop over 1.0 ms, the UNKNOWN fallback of 9.9 (one piece per loop) applies | `CpuBudgetTest` and `QbHubBenchmark` run the scenario `busy-shot-unknown-cold` (an UNKNOWN head arriving on a cold start while moving, with the lift-advice slot due) as well as `busy-shot-intake-wall` (`TEST-PLAN.md` 3.2) |
| Operation counts per loop | surface lookups at most 72 (true worst 63); RK4 steps at most 500 at 5 ms (two runs of at most 250, on every path: run A plus run B, or one run B per piece on the UNKNOWN path; lift advice runs none); release-point passes at most 3 for the first piece and 1 for the second; transcendental calls at most 120 in the solves and geometry, plus at most 96 per P(make) integral and at most 2 integrals per loop | `ShotOpCountTest` (exact, hard gate, with the UNKNOWN-cold and lift-advice cases); the same numbers in `TEST-PLAN.md` 3.5 |
| Allocation | 0 bytes per loop in match mode | `ZeroAllocTest` |
| Memory | 2.9 MB of surfaces, plus 2.9 MB during a practice rebuild | `ShotSurfaceLoaderTest` checks sizes |
| Surface rebuild | 15 to 30 s on the hub [est] | FieldLab benchmark |
| Logged bytes per loop | Solution, check, and gate terms about 150 bytes every loop [est]. The 60-point arc (`Shot/Arc3d`, 60 x 3 float32 = 1,440 bytes) is **logged only at each shot**; it is published every 5th loop but not logged then, because replay recomputes it from the logged inputs. (Logging it every 5th loop would average 288 bytes a loop on its own; the old "180 of the 600" was wrong.) Worst single loop from the shot system: about 1,600 bytes (a shot loop) | `LogSizeTest` sizes the record from `LogSchema` (`ARCHITECTURE.md` 15) |

## 15. Trims and learning (`ShotTrim`, `ShotRecord`)

- **What a trim is:** per piece, per lift state (down or raised, because the feed speed differs, 5.3), and per range
  bin (0.5 m bins from 0.6 to 4.4 m, 8 bins), a speed trim `trimV` (the real exit speed's fractional excess over the
  model) and an azimuth trim `trimPsi` (rad), applied exactly once after the physics: the command divides by
  (1 + trimV) and subtracts trimPsi, the check multiplies and adds (sections 9.3 and 9.6). Bounds +/-3% and
  +/-1.5 deg [TUNE]; at the bound the gate keeps working but an alert says "Refit the shot model".
- **Where they come from:** only practice shots with a known result. In `QbShotCalibration` (and the Kinetic Shot
  session), the operator marks each shot with the gamepad: A = in, D-pad up = long or high, down = short or low,
  left, right, while X, B, and BACK stop the shooter (the one-person button set, section 18) (the miss direction is
  what a trim needs; Kinetic's session has only in or out today, so the direction
  goes in the note; request G20, with NEW-2 merged). Each `ShotRecord` holds the full `ShotInputs`, the solution, the check's prediction,
  and the result.
- **How they update:** a robust mean (Huber, 2 sigma) of the predicted-vs-seen offsets per bin, at most 0.5% or 0.2
  deg per 10 shots, written as tunables and to code. **Frozen in matches** (`MATCH_LOCK`).
- **Refit triggers** (section 17.5): any trim over half its bound, a new ball lot, new wheels or springs, or a make
  rate 10 points under the model's average P_make over 30 shots.
- **Ball age (priority A, championship S9).** Every `ShotRecord` carries the ball lot and a ball-age note (the lot's
  first-use date and the session's shot count on it), so an eta drift from worn balls shows in the log instead of
  hiding in the trims.
- **Planned (priority B, after the first calibration; championship S12): a sensorized practice CELL.** A break-beam
  board across the practice CELL's opening (practice only, never on a competition field) sends a time-stamped "ball
  in" event; `ShotTrim` matches it to the `ShotRecord` whose predicted arrival time is nearest (within 0.2 s [TUNE]) and
  labels the shot a make without the operator. A shot with no event within 1.0 s after its predicted arrival is a miss
  with no direction, so the operator still gives the direction of a miss, and trims still need it. The board is
  Queen Bee's own; a generic "auto-label shots from an external sensor" idea is the championship research's Kinetic
  takeaway K6 (cross-file note in section 23).

## 16. The desktop truth simulator and how it validates the reduced model

The match sim (`ARCHITECTURE.md` 19) flies balls with the same `FlightModel` code but **its own "true" values and the
fuller physics below**, so it tests the robot's reduced model instead of agreeing with it.

### 16.1 Truth classes (test sources, `sim/shot/`)

| Class | What it models that the robot model does not |
|---|---|
| `TruthLaunch` | FRC 449's dual-wheel model with the feed speed, wheel inertia, and a slip limit from the squish table and friction; each ball's mass, diameter, and grip (friction coefficient) drawn **once per ball** when the ball is created, from a seeded stream (`SIMULATORS.md` 11.2 item 1, as FRS does); the wheel's real speed from the flywheel plant (motor model, the FLYWHEEL loop, battery sag); gate timing jitter; release point scatter. **Per-shot wheel drain** (11.2 item 2): the 449 momentum exchange is the default; FRS's energy form (the ball's gained energy, `1/2 m v^2 + 1/2 (k m r_b^2) w_b^2` with this ball's own inertia factor k, divided by an efficiency) and MoSim's "extra feedforward per ball in contact" run as comparisons in V9; a fixed percent dip (MoSim's 8%) is never used. **Launch velocity** (11.2 item 3): the exit point's true velocity on the moving chassis (robot velocity, robot turn, and turret turn, as v_L in 9.3 but from the sim's truth state) plus the exit velocity; the ball's spin includes the chassis and turret turn rates (6.1). **Optional roller pinch** (11.2 item 5, flag `--pinch`): MoSim's squish spring (0.9 N/mm, the measured squeeze table once P2 exists) on each ball in contact at the world's 2 ms step with symplectic Euler (omega dt about 0.38 for a 25 g POLLEN, stable [calc in `SIMULATORS.md`]), a cross-check of the 449 launch, never the default |
| `TruthFlight` | RK4 at 0.5 ms (four substeps of the sim world's 2 ms step, `ARCHITECTURE.md` 19), true Cd and clScale drawn per ball (around the "true" means, which differ from the robot's fitted values by a seeded error), spin decay on, buoyancy, the vertical spin from the chassis and turret. It shares the `FlightModel` code but never the robot's fitted coefficients (`SIMULATORS.md` 11.2 item 1) |
| `CellContact` | The HIVE CELL as rims (rounded edges) plus cup walls, ribs, and floor; a ball counts when it settles in the cup. **Bounce as an impulse event** (11.2 item 4) with the measured restitution e and friction mu (appendix B): the contact grips when `mu (1 + e) abs(v_n) >= (k / (1 + k)) abs(u)` (u the contact point's sliding speed, k the ball's inertia factor `I / (m r^2)`: 2/3 for a thin shell, which gives `k / (1 + k)` = 0.4 as in `SIMULATORS.md` 11.2 item 4; POLLEN's measured k of 0.635 gives about 0.39 [calc]) and otherwise slides with the friction impulse capped at `mu (1 + e) m abs(v_n)`; the spin-transfer code is checked against FuelSim v2's open Java (V9). **Swept test** (11.2 item 6): above 10 m/s, or whenever a step moves the ball farther than the thinnest CELL part (a rib or the plate), the contact test sweeps the sphere along the step instead of testing the end point, so no ball passes through a thin surface in one step |
| `ShotMonteCarlo` | Runs thousands of shots over positions, speeds, and headings; writes reliability tables, make maps, and a WPILOG |

The turret controller in the sim and on the robot carries both feedforwards of 11.2 item 7 (chassis yaw rate and
line-of-sight rate, 9.3 step 5), and fire is gated on the P(make) and confidence of section 12, as that item asks.

### 16.2 Validation gates (JUnit, seeded)

| Id | Test | Pass |
|---|---|---|
| V1 | Truth with noise off, the robot's own values, **and the reduced launch model as the truth's launch**, vs the robot's check, 2,000 random still and moving shots | Crossing points agree within 10 mm (finds flight reduction errors: spin coupling, release geometry, step size) |
| V8 | The launch reduction alone: the reduced model (eta0 to eta2 fitted on truth shots over the P3 matrix, both lift states) vs FRC 449's truth launch with the feed speed | Height at the CELL within 3 mm mean and 10 mm worst [TUNE the budget once it runs]. The linear form is expected to fail the worst case for NECTAR (about 3 cm, 5.3), and eta3 alone about 11 mm; the fallback is to fit eta3 **and** the cross term eta4 (about 4 mm) |
| V2 | P(make) calibration, 10,000 shots with noise | In each 0.1-wide bin of predicted P with at least 200 shots, the seen make rate is within 5 points |
| V3 | Model error: truth Cd x1.2, clScale sign flipped, eta -3%, rho -10% | After at most 30 simulated calibration shots (trims plus refit), fired shots make at least 80% and the gate refuses rather than guesses |
| V4 | Moving ladder | Reports the highest ladder level with a make rate within 5 points of still; this is the sim's prediction for section 10.3 |
| V5 | Four-ball volleys with the wheel dip | The gate waits for recovery; no volley ball fired outside its band; volley time reported per piece |
| V6 | Delay error: tau off by +/-20 ms | Effect reported per speed (shows how well tau must be measured) |
| V7 | Rim behavior | Sets `AIM_BIAS_LONG_M` and checks `hive.aimZ` (section 7.1) |
| V9 | Contact and drain known answers (`SIMULATORS.md` 11.2 items 2, 4, and 6): the grip-or-slide rule against FuelSim v2's open Java on a fixed case set; a ball at 12 m/s aimed at a rib edge-on never passes through in one step; the three wheel-drain forms side by side over a 4-ball volley | Grip and slide cases match the reference within 1%; no tunneling in 10,000 seeded fast hits; drain forms reported (the 449 form stays the default unless P4b's post-shot dip data says otherwise) |
| V10 | Velocity source for the lead (`SIMULATORS.md` 11.2 item 8, championship S11): measured velocity against commanded plus a 0.1 s low-passed residual, over the ladder speeds with acceleration and braking cases | Miss per source reported; feeds the priority B choice of 10.3 (`V_TRANSFER` and the blend weight); no gate until ladder data exists |
| V11 | Tilt at release (data for championship S14, priority C): the robot pitched or rolled 0.5 to 3 deg at release | Miss per degree of tilt reported; it sets the logged-tilt threshold in section 22 (risk S14) |

V1 to V3, V8, and V9 run in CI (small seeds); V4 to V7, V10, and V11 run nightly or by hand (`./gradlew simShots`).

## 17. Calibration plan

### 17.1 Stages

| Stage | When and where | Procedures | Sets |
|---|---|---|---|
| C0 | Now, bench, no robot | P1 ball mass and size (appendix A); P2 squish and bounce (appendix B) | `BallSpec` mass, diameter, spreads, inertia check, squeeze table, COR |
| C1 | Before Queen Bee exists, optional: ball flight only | P3 part 2 (appendix C) with balls launched by any launcher, the StarterBot included, filmed at 240 fps; plus a tall drop check (appendix D, P5) | Cd and clScale (the launcher does not matter: the fit treats each launch state as unknown). Whether StarterBot shots count as a robot-agnostic field test is [VERIFY with the user] |
| C2 | Queen Bee shooter on its own hub, on blocks or a bench stand | Spin-down (Kinetic Flywheel tuner), P3 part 1 (exit speed, angle, spin per wheel speed and hood angle), P6 LED sync delay | Iw, eta0, eta1, and eta2 per piece (lift state as a factor), spinEta, dAlpha, the release point check, tau terms |
| C3 | On a field with a real or measured HIVE CELL, robot still | P7 make maps: 5 spots x 10 shots per piece (planned, priority B: results from the sensorized practice CELL of section 15, championship S12) | sigmaModel, trims, aim height and long bias, P(make) check |
| C4 | Same, moving | P8 ladder (section 10.3) | SOTM limits; planned (priority B): `V_TRANSFER` and the velocity blend (10.3) |

AUTO_SCORE unlocks at C2 (section 12.3). Each stage's results go into `data/measured.json` with the procedure id, the
date, the ball lot, the ball-age note (section 15), and the fit statistics.

**The shooter bring-up order (priority A, championship S9; 4414's order).** Inside C2, one thing at a time, each
written to `measured.json` before the next starts:
1. **The hood's launch-angle offset `dAlpha_p` first**, from the 240 fps video (P3 part 1), with every other launch
   value at its starting value. An angle error looks like a speed error at one range and the opposite at another,
   so it is pinned before any speed term.
2. **Then one efficiency per piece, `eta0_p`, and nothing else**: eta1, eta3, and eta4 stay at 0, eta2 at its 449
   starting value, and spinEta at eta0_p / 0.95 (5.3). The robot shoots from here on.
3. **Only then the rest**, each only when the P3 matrix covers it: eta1 (three wheel speeds), eta2 (both lift states),
   eta3 and eta4 (only if V8 asks, 16.2), and spinEta (stripe counts). A term the data cannot separate stays at its
   starting value and is logged as "not fitted".
Every C2 and later `ShotRecord` and `measured.json` entry carries the ball lot and its age note (section 15), so an
eta that drifts with ball wear is seen as wear, not refitted away.

### 17.2 `ShotFit` (desktop, `tools/shotfit`, Java, same `FlightModel`)

- **Input:** tracked point tables from the video tool (appendix C data sheet C-3), the shot log (C-2), and the scale
  bar data.
- **Unknowns:** per shot, the launch state in the shot plane (release x, z, speed, angle: 4 numbers); shared, Cd and
  clScale (and optionally spinDecayTau). A joint fit over at least 20 shots by Levenberg-Marquardt on the tracked
  points, with RK4 at 0.5 ms.
- **Then:** per-shot exit speeds against the logged wheel speeds give eta0 and eta1 per piece (weighted line fit);
  per-shot angles against the logged hood feedback give dAlpha; stripe counts give spin and spinEta.
- **Outputs:** values, 95% intervals, residual spreads (which become sigmaEtaRel and the model sigmas), and plots
  (PNG, committed only as small images).
- **Acceptance** (else repeat the session): Cd interval within +/-0.03; clScale within +/-0.3; eta residual spread
  at most 1.0%; angle offset within +/-0.3 deg; eta below the 449 ceiling (5.2).
- **Self-test:** `ShotFitTest` makes synthetic tracked points from known values with pixel noise and checks the fit
  recovers Cd within 0.02, clScale within 0.2, and eta within 1%.

### 17.3 Data flow

```mermaid
flowchart LR
  P1["P1 mass and size"] --> MJ["data/measured.json"]
  P2["P2 squish and bounce"] --> MJ
  P3["P3 240 fps video"] --> TR["Tracked point CSVs (data/shotfit/, no video)"]
  P6["P6 LED sync"] --> TR
  TR --> SF["ShotFit (desktop)"]
  SF --> MJ
  P7["P7 make maps, P8 ladder"] --> SR["ShotRecords in WPILOG"]
  SR --> TRIM["ShotTrim update (practice)"]
  MJ --> EM["emit.py: QbConfig and QbTuning defaults"]
  EM --> BS["Gradle buildShotSurface"]
  BS --> AS["assets: shot-*.bin (hash-stamped)"]
  TRIM --> QT["QbTuning trims (written to code)"]
```

### 17.4 `measured.json` keys for the shot model

```
"shot": {
  "air":   { "eventName": "...", "elevationM": 0, "tempC": 20, "densityKgM3": 1.204, "g": 9.80665 },
  "ball":  { "POLLEN": { "massKg": 0.025, "massSdKg": 0, "diameterM": 0.0711, "diameterSdM": 0,
                         "outOfRoundM": 0, "squeezeMm": [], "squeezeN": [], "corTile": 0, "corPc": 0,
                         "cd": 0.50, "clScale": 0.0, "spinDecayTauS": 0, "lot": "...", "lotFirstUse": "...",
                         "ageNote": "...", "procedure": "P1,P2,P3" },
             "NECTAR": { ... } },
  "launch":{ "POLLEN": { "eta0": 0.80, "eta1PerMps": 0, "eta2PerMps": 0.012, "eta3": 0, "eta4": 0,
                         "etaSdRel": 0.01, "spinEta": 0.842, "dAlphaRad": 0,
                         "releaseCompressionM": 0.003, "tauRiseS": 0.028 }, "NECTAR": { ... },
             "observer": { "steadyErrRel": null, "postShotErrRel": null, "readTimeSdS": null },
             "dPsiRad": 0, "gateReleasePhaseRad": 0, "flywheelInertiaKgM2": 3.3e-4, "flywheelFrictionNm": 0.015 },
  "stage": "C0"
}
```

Every value carries a status (MEASURED or [est]) and a date in the generator's JSON wrapper (`ARCHITECTURE.md` 13).

### 17.5 Refit triggers

New wheels or a new roller pulley (the 18T is the decision, 5.8; a swap back to the 16T and its 46T belt is a full
refit, not a trim), new springs or shims, a new ball lot, a trim over half its bound, a make rate 10 points
under the model's average P(make) over 30 shots, or a new event's air.

## 18. Kinetic: what the shot system publishes and uses

Sources (checked 2026-12-12 against the FINAL files, pin `lib/qb-prerelease` 7128e3c, tree 7eaa9c5): `INTEGRATION.md`
1.1 (the facade calls), 1.3 (the allocation follow-up), 3 (b), (e), and (h), and 4.1 (topic names, units, rates, game
counts); `ROADMAP.md` 3 (status and stability of each row) and 4 items 6, 10, 16, 18, and 19; `BETA-TESTS.md` 1.2,
1.3, 2, and 3 (KB ids, tiers, and order). Every row is SHIPPED v1.8.x and Stable unless it says otherwise. Nothing
here runs in a match: `MATCH_LOCK` builds turn on competition mode, where every call is a no-op and only saved
tunables still apply (`ROADMAP.md` 4 item 19; R704).

| Item | Kinetic piece | Queen Bee side |
|---|---|---|
| Shot topics (group `Shot`) | `Kinetic.topic(name)` and `Kinetic.group(prefix)` handles made once at INIT, metadata set once (changing it re-announces the topic), units through `put(name, value, units)` (`INTEGRATION.md` 1.1 and 4.1). `put` and `topic(...).put` are safe from any thread (`ROADMAP.md` 4 item 10). Values go out at most 50 Hz, changed topics only (`INTEGRATION.md` 4.1) | `Shot/RangeIn`, `Shot/ExitSpeedIps`, `Shot/HoodDeg`, `Shot/TurretLeadDeg`, `Shot/TimeOfFlightS`, `Shot/ApexIn`, `Shot/EntryAngleDeg`, `Shot/PredictedMissIn`, `Shot/PMake`, `Shot/Confidence`, `Shot/Piece`, `Shot/Permit` (the first fire reason as text), `Shot/SolveMs`, at 10 Hz in rotating slices. Wire units are inches and radians except the named degree roles (`INTEGRATION.md` 4.1), so the `Deg` topics carry no role, only their units |
| Game counts | Roles `launchCount` and `heldCount` (`ROADMAP.md` 3, Shooter row; `INTEGRATION.md` 3 (e): a shooter is FLYWHEEL control plus a `launchCount` counter); `launchCount` never goes down during an OpMode (`INTEGRATION.md` 4.1) | `FireMachine` adds 1 at each S2-confirmed launch (`ARCHITECTURE.md` 14), so the Shot session's "add a row per launch" and KB-53's one-for-one shot detection see every ball |
| Shot marks | `Kinetic.mark` | `Shot n` at each gate command, with the piece. The Shot session writes its own **Shot** mark when the operator records a shot (`docs/shooter-vision.md` at the pin); Queen Bee's carry the number and piece, so the two are told apart |
| 2D track and landing | `Kinetic.path("Shot/Track", ...)` and `Kinetic.field(name).circle(...)` (`ROADMAP.md` 3, Paths; 4 item 16) | Until G2 |
| 3D arc | WAIT 1.9.0: W23 r3-types draws game pieces from a `[x, y, z, ...]` number array in inches (PLANNED inside 1.9.0, `ROADMAP.md` 3 "3D" and 4 item 16; `INTEGRATION.md` 3 (b)); the Objects list's Trajectory type draws only a floor ribbon. A robot-side 3D curve stays request G2 | `Shot/Arc3d` (60 points, `Kinetic.put(name, double[])`, which v1.8.3 has) published every 5th loop and at each shot, logged only at each shot |
| Tunables | `@KineticTunable` in `QbTuning`, read with `Kinetic.tunables(...)`; its `whileRunning` flag (default true; false refuses a change, save, or revert while an OpMode is RUNNING, `KineticTunable.java` at the pin) is `true` in practice for Cd, clScale, eta, offsets, gate thresholds, and SOTM limits, `false` for event air and grid sizes. The trim tables use the fixed-length array tunables (DONE on `origin/main`, in the pin, ships 1.9.0, `ROADMAP.md` 3) | Changes logged by `TuningShadow`; surface inputs post a rebuild |
| Flywheel | FLYWHEEL control (`bangBang`, `velocityRamp`, `atSpeedBand`, `batteryFilter`) in group `Shooter`, the Flywheel tuner widget, and the Mechanisms page flywheel tools (burst dip and recovery, counted versus fed, hub PIDF starting point; `INTEGRATION.md` 3 (e), `ROADMAP.md` 4 item 6). `update` allocates about 200 bytes per call while publishing (`INTEGRATION.md` 1.3) | The solver's wheel target is the FLYWHEEL setpoint; the at-speed band mirrors `WHEEL_NOT_AT_SPEED`, which reads the observer (5.4); `ZeroAllocTest` runs in competition mode (section 14) |
| Shot session | Results with the season's words (for BIOBUZZ: Into CELL, Bounced out, Missed HIVE, Wrong CELL), Markdown and CSV export with a `note` column, shot log by distance (`ROADMAP.md` 3; `docs/shooter-vision.md` at the pin); Phase A adds the Distances list and large Made and Missed buttons (`SOLO-TESTING-SPEC.md` 4.8). Shot analytics and the heat map are PLANNED 1.10.0, W23 to W27 (`ROADMAP.md` 3) | Calibration stages C3 and C4; piece, P(make), and miss direction in the note (BUILD until the 1.10.0 analytics cover them; requests G6 and G20) |
| Recordings, WPILOG | Logs page: recordings, WPILOG export and import, Replay, compare runs, model check (`ROADMAP.md` 3 and 4 item 18). AdvantageScope opening of the export is not checked yet (`INTEGRATION.md` 3 (h)); an on-robot WPILOG logger is NOT PLANNED | `ShotFit` reads the shot log from Queen Bee's own WPILOG; KB-29 checks the AdvantageScope path |
| Beta tests (`BETA-TESTS.md` 2; tier and status from its table) | KB-25 (hub velocity window, quantum, and wrap; tier B, shipped), KB-26 (flywheel max speed and a burst into a net; B, shipped), KB-29 (recordings into SysId and AdvantageScope; B, shipped), KB-50 item 3 and KB-51 (flywheel modes and checks; B, shipped), KB-53 (Shooter page on blocks with live `SHOT_TABLE`; B, shipped), KB-58 (Shooter page with real shots; D, shipped), KB-59 (3D estimated arc against real shots; D, 1.9.0, needs a `train-r3d` dev build, KB-13 and KB-58 first) | **Two kinds** (`ARCHITECTURE.md` 14.1). Tests started from Kinetic's Mechanisms page (KB-25, KB-26, KB-50, KB-51, and KB-53's Flywheel tuner part) run inside Kinetic's own Mechanism Tuning OpMode under Kinetic's guards; Queen Bee adds nothing. Tests that need Queen Bee's shooter firing (KB-53's live `SHOT_TABLE` and shot detection, KB-58 with the table-shot mode, KB-59 with the solver) run in `QbShotCalibration` under `BetaGuard`'s rules (`MATCH_LOCK` off, the user's OK, user present, Driver Station STOP, prompts from `BetaPrompts`), with the one button rule of `ARCHITECTURE.md` 14.1: its declared keys (A and the D-pad label results, section 15, plus its adjust keys, `PORT-MAP.md` 6.5) do not stop; X, B, and BACK always stop; any undeclared button stops. Game pieces only for the net tests (KB-26, KB-53) and the field tests, with the launch path clear (`BETA-TESTS.md` 1.2 rule 2). Battery volts recorded at the start of every run; results in `docs/kinetic-beta-results.md` in the 1.3 format. All wait until Queen Bee is built; none runs on the StarterBot |

**`BetaGuard`'s 0.6 power clamp and real shots.** At the clamp the flywheel's main shaft tops out near 0.6 x 4,000 rpm
x (battery / 12 V), so a still POLLEN shot reaches only about 120 in (2,300 rpm, 5.3 and 9.4) on a full battery
[calc]. KB-58 and KB-59 want the full range, so whether the flywheel (only the flywheel, only in `QbShotCalibration`,
only into a net or a CELL with the path clear) may run above the clamp during a KB test is open item 6 in section 22.
Until the user answers, those tests stay inside 120 in. The clamp belongs to beta tests only: calibration stages C2
to C4 in `QbShotCalibration` follow the appendix safety rules.

**Generic gap requests** (filed in `kinetic-requests.md` on 2026-12-11, round numbers, no team names; both are BUILD
on the Queen Bee side):
- **G32 (was NEW-1) Flywheel speed observer.** "A flywheel with a low-count encoder (about 40 counts per turn) needs a speed
  estimate better than one count per window. Could FLYWHEEL control offer a model-based speed estimate (commanded
  volts plus encoder position) with its variance, for example 0.3% at 3,000 rpm?"
- **Merged into G20 (was NEW-2): miss direction in the Shot session.** "When calibrating a model, a team needs short, long, left, or right,
  not only in or out. Could each shot result carry an optional miss direction and a free number (for example a
  predicted miss of 2 in)?"
- G2 (robot-published shot prediction) gains one use case: "a launcher on a turret that leads moving shots by up to 10
  degrees; the app's own arc cannot know the lead."

## 19. Classes and methods

All in `org.firstinspires.ftc.teamcode.shot` unless named; all pure Java (`ArchitectureTest`), no allocation after
construction, SI units.

```java
// ---- ball and air ------------------------------------------------------------------------------
public final class BallSpec { /* section 4.1 */ static BallSpec of(BallType t, QbConfig c, Measured m, QbTuning q); }
public final class AirSpec { public final double rhoKgM3, gMps2; static AirSpec fromEvent(double elevM, double tempC, double g); }

// ---- launch ------------------------------------------------------------------------------------
public final class LaunchModel {
    double exitSpeed(BallType p, double wheelRadPerS);                // eta_p(V_m) * V_m
    double wheelFor(BallType p, double shooterSpeedMps);              // inverse, section 5.3
    double spinRadPerS(BallType p, double wheelRadPerS);
    double idealExit449(BallSpec b, double wheelRadPerS, double feedMps, double iwKgM2, double[] outWheelAfter); // sim and fit bound
}
public final class ReleaseGeometry {
    void pointInField(double x, double y, double theta, double turretRad, double hoodRad, double liftM,
                      BallType p, Vec3 out);                          // table from QbConfig, section 5.5
    void leverFromTurretAxis(double turretRad, double hoodRad, BallType p, Vec3 out);
}

// ---- flight ------------------------------------------------------------------------------------
public final class FlightModel {
    FlightModel(BallSpec b, AirSpec a, double stepS);                 // preallocates the RK4 state
    void setLaunch(Vec3 p0, Vec3 v0, Vec3 spin0);
    boolean runToPlane(Vec3 planePoint, Vec3 planeNormal, double maxTimeS, Crossing out); // Hermite crossing
    void sampleArc(int points, float[] outXyz);                       // ShotArc, from the last run's stored steps
    int lastStepCount();                                              // for ShotOpCountTest
}
public final class Crossing { public double tS, x, y, z, vx, vy, vz; public boolean found; }

// ---- targets -----------------------------------------------------------------------------------
public final class ShotTarget {                                       // filled by HiveModel or FlowerModel
    public boolean valid; public int kind;                            // HIVE_CELL or FLOWER_TOP
    public final Vec3 aim = new Vec3(), normal = new Vec3(), widthAxis = new Vec3(), heightAxis = new Vec3();
    public final double[] polyW = new double[8], polyH = new double[8]; public int polyCount;
    public double approachLimitRad, descentMinRad, descentMaxRad, betaMinRad, arriveMaxMps;
    public double ringDepthM;                                         // FLOWER_TOP only: cylinder depth (7.5); 0 for a CELL
}
public final class ApertureCheck {
    void evaluate(ShotTarget t, Crossing c, double ballRadiusM, ApertureResult out); // margins, beta, make
    void bestAimPoint(ShotTarget t, double ballRadiusM, double sigLat, double sigVert, Vec3 out); // INIT only
}

// ---- surface -----------------------------------------------------------------------------------
public final class ShotSurface {
    boolean lookup(double rangeM, double dzM, double thetaGRad, SurfaceSample out);   // false = infeasible
    void prepare(double rangeM, double dzM, SurfaceCursor cur);       // shared R and dz weights per pass
    boolean lookup(SurfaceCursor cur, double thetaGRad, SurfaceSample out);
    long inputHash(); int contentCrc(); BallSpec ball(); AirSpec air(); double spinRatio();
}
public final class ShotSurfaceBuilder { static ShotSurface build(BallSpec b, AirSpec a, double spinRatio, Grid g, double stepS); }
public final class ShotSurfaceLoader  { static ShotSurface load(InputStream in) throws IOException; static boolean matches(ShotSurface s, BallSpec b, AirSpec a, double spin); }

// ---- solve, check, gate ------------------------------------------------------------------------
public final class ShotInputs { /* section 9.2 */ }
public final class MovingShotSolver {
    MovingShotSolver(ShotSurface pollen, ShotSurface nectar, LaunchModel lm, ReleaseGeometry rg,
                     ShotUncertainty unc, ShotTrim trims, QbTuning t);
    void solve(ShotInputs in, ShotSolution out);                      // sections 9.3 to 9.5, 9.7
    void verify(ShotInputs in, ShotSolution io);                      // section 9.6
    void swapSurface(BallType p, ShotSurface s);                      // loop boundary only
}
public final class ShotSolution {
    public boolean feasible, verified, converged; public int noShotBits;
    public double turretRad, turretRateRadPerS, hoodRad, wheelRadPerS, thetaGRad, shooterSpeedMps;
    public double releaseX, releaseY, releaseZ, launchVx, launchVy, launchVz, tofS, descentRad, arriveMps;
    public double missM, biasLatM, biasVertM, mLatPlus, mLatMinus, mVertPlus, mVertMinus, sigmaLat, sigmaVert;
    public double pMake, liftAdviceScore, solveMs; public int lookups, rk4Steps, passes;
}
public final class ShotUncertainty { void compute(ShotInputs in, SurfaceSample s, double tauS, ShotSolution io); }
public final class FireGate { double evaluate(ShotInputs in, ShotSolution s, FireMode mode, double minP, FireReasons out); } // FireMode: AUTO_SCORE, AIM_ASSIST, MANUAL, AUTO
public enum FireReason { /* ARCHITECTURE.md 9.4 list plus VERIFY_STALE, UNCALIBRATED */ }
public final class NoShotReason { public static final int OUT_OF_RANGE_NEAR = 1, OUT_OF_RANGE_FAR = 2, /* ... */ NO_TARGET = 1 << 13; }
public final class CameraRelativeAim { boolean aimVector(ShotInputs in, double tauS, Vec3 outFromRelease, double[] outSigma); }
public final class ShotTrim { double trimV(BallType p, double rangeM); double trimPsi(BallType p, double rangeM); void addRecord(ShotRecord r); }
public final class ShotRecord { /* inputs, solution, check, result code, miss direction */ }
public final class ShotArc { public final float[] xyz = new float[180]; void fill(FlightModel f); }
public final class ShotPolynomial { /* planned, priority B (8.3, championship S13): 12 coefficients per piece and lift state; CRC-failure fallback only */ }

// ---- math (math/) ------------------------------------------------------------------------------
public final class NormalCdf { static double phi(double z); }        // A&S 26.2.17

// ---- gap adapter (kinetic/gaps/) ---------------------------------------------------------------
// BUILD (request G32): forward Kinetic's estimate instead if a later pin's FLYWHEEL control offers one
public final class WheelSpeedObserver { void update(double cmdVolts, long encoderCounts, double dtS); double radPerS(); double varRel(); }

// ---- desktop only (tools/shotfit, test sources) ------------------------------------------------
public final class ShotFit { static FitResult fit(List<TrackedShot> shots, FitOptions o); }   // allocation is fine here
```

`QbTuning` gains (all `@KineticTunable` with ranges and marks): `CD_POLLEN`, `CD_NECTAR`, `CL_SCALE_*`,
`SPIN_DECAY_TAU_S`, `ETA0_*`, `ETA1_*`, `SPIN_ETA_*`, `DALPHA_*`, `DPSI`, `CMD_TO_RELEASE_*`, `EVENT_ELEVATION_M`,
`EVENT_TEMP_C`, `EVENT_G`, `AIM_BIAS_LONG_M`, `BETA_MIN_DEG`, `DESCENT_MIN_DEG`,
`DESCENT_MAX_DEG`, `ARRIVE_MAX_MPS`, `APPROACH_LIMIT_DEG`, the sigma defaults of 11.2, `FIX_MAX_AGE_S`,
`AUTO_FIRE_MIN_CONF`, `AUTO_FIRE_MIN_P`, `ASSIST_MIN_P`, `CAM_AIM_MIN_P`, `CAM_AIM_MAX_AGE_S`, `AIM_XCHECK_DEG`, the
`SOTM_*` limits, and the trim tables. Geometry (wheel radii, ratios, release table, hood range) stays in the generated
`QbConfig`.

## 20. Tests

| Test class | What it checks | Pass |
|---|---|---|
| `FlightModelTest` | No drag and no lift against the closed form; drag only against terminal speed; energy never rises; step 5 ms vs 0.5 ms; Hermite crossing against a fine-step crossing; buoyancy sign; the 4.3 first-order sensitivities (exit speed, Cd) on the two pinned shots (R, dz, V, theta fixed, 4.3); the +/-1 deg values at 52.1 deg; the 9.4 140 in row | 1e-6 m; 0.1%; 0.5 mm; 0.1 mm; first-order within 3%; +/-1 deg: both negative, each under 5 mm; 2 mm |
| `MagnusTest` | Backspin with clScale > 0 lifts; clScale < 0 drops; side spin moves the ball sideways in the right direction; the pinned design shot (R 3.556 m, dz 1.065 m, 7.37 m/s, 52.1 deg, 4.3) with a constant CL 0.05 | signs; +1.63 cm within 0.1 cm [calc] |
| `LaunchModelTest` | 449 known answers (POLLEN fed 3.9 m/s at 2,454 rpm: 8.36 m/s, 4.9% drop, S 0.053 with Iw 3.05e-4); the five-term eta fit to the 449 model (5.3 table: linear NECTAR worst about 0.5%, with eta3 and eta4 under 0.08%); inverse `wheelFor` round trip with eta3 and eta4 set (2 Newton steps); starting Sspin0 0.053; ceiling refusal in `ShotFit` | 0.01 m/s; 0.02 points; 1e-9 |
| `ReleaseGeometryTest` | CAD table vs the formula; turret and lift transforms; POI vs `ReleaseGeometry` | 2 mm; 2.5 mm |
| `ShotSurfaceTest` | Lookup accuracy (cubic in elevation) on 1,000 random points inside the descent window, checked with a 5 ms RK4 run; NaN cells infeasible; monotone speed in range at fixed elevation; build determinism (same CRC twice, and laptop vs a fixed golden CRC); chunked build with a cancel between rows gives the same CRC | p99 2 mm, max 5 mm; exact |
| `ShotSurfaceLoaderTest` | Header, CRC, hash mismatch behavior (practice rebuild vs `MATCH_LOCK` WARNING) | exact |
| `ApertureCheckTest` | Known answers: centered ball, ball touching each edge, off-axis entry, a leaving ball, a rising ball, a grazing entry under BETA_MIN; projected-margin formula vs a brute-force sphere sweep | 0.1 mm |
| `MovingShotSolverTest` | Still robot equals the surface; vector method vs the flight-time Newton cross-check (moving 0 to 2 m/s, turning 0 to 180 deg/s) | 1 cm at the CELL |
| `MovingShotSolverTest` (limits) | Each `NoShotReason` produced by a built case; turret branch choice near +/-190 deg; warm vs cold start give the same answer; hysteresis stops dither; the feed-window latch holds the target and the pose offset from FEED_ONE entry to release while odometry stays live (S4, S10); the lead dead zone zeroes v_r and omega_r under 3 sigma of resting noise (S4); the velocity projection over tau + `VEL_TAU_S` (S16) | exact |
| `TurretRateFeedforwardTest` (championship S7, A) | Analytic `psiDotFF` from the **turret point's** velocity vs a numeric derivative of the bearing from two solves 1 ms apart, spinning in place and while driving and turning | within 1%, or 0.5 deg/s near zero |
| `DriftLeadAgreementTest` (championship S5, A) | The vector method vs "table plus drift-time lead" (a Mode 2 table or lane shot), 0.5 m/s sideways; and the preset hand shot and MANUAL refuse to feed above 3 in/s or 15 deg/s | 1 cm at the CELL; no hand or MANUAL feed while moving |
| `FireGateSourceLossTest` (championship S1, S2, S6, A) | Each sensor-fed term cut in turn (fix age, observer, Through Bore, Axon feedback, lift encoder, S1 and S2, IMU tilt and rate) refuses; `TILTED` refuses on a silent IMU or a sample older than 1.5 read periods; `ROCKING` refuses on an empty or short rate window; the wheel term never reads the setpoint | each source alone refuses |
| `FireOverrideScopeTest` (championship S6, A) | Each override (a practice override, each level of the driver's scoring ladder, `HOLD_FIRE`) clears exactly its one named `FireReason` | exactly one each |
| `ShotPolynomialCrossCheckTest` (championship S13, B, planned) | The surface vs its 6-term polynomial in (R, v_rad) on the 8.4 points; the fallback path on a CRC failure fires only in AIM_ASSIST and MANUAL | within the 8.4 band, or refused |
| `ShotUncertaintyTest` | Each sigma term alone; the worked example of 11.2; the P(make) integral against a 100,000-sample brute force on the case set of 12.1 (margins 0.5 to 2 sigma, off-axis entry, biased p*); smoothness as x* moves | 1%; 0.005; 0.002 per mm |
| `ShotCheckSplitTest` | Run A and run B (9.6): a 0.5 deg turret lag does not wind up the command; a recovering wheel does not change the command and run B predicts its speed at release; the nudge removes a spin-ratio error without overshoot | as listed in 9.6 |
| `WheelSpeedObserverTest` | Position-only vs position plus hub velocity, with read-time jitter in the sim; error at steady speed and in the first 100 ms after a shot; the release-time prediction during recovery | reports; release prediction within 0.5% of the plant |
| `FireGateTest` | Every `FireReason` (each built to fire alone, `TILTED` and `ROCKING` included); geometric-mean blocking; 2-loop debounce; mode thresholds; both hysteresis edges (enter at 0.80 and keep at 0.75 inside a volley; turret on target at 1.0 deg, off at 1.5 deg; championship S3) | exact |
| `CameraRelativeAimTest` | Turret-aware tag-to-aim vector vs the fused-pose vector on a perfect pose; **both aim paths reach the same aim point** (the derived tag-to-aim offset of 7.4 against `HiveModel`'s aim point, for default and changed `hive.aimZ` and `AIM_BIAS_LONG_M`); inflation on disagreement | 1 mm; 1 mm; rule |
| `ShotOpCountTest`, `ZeroAllocTest`, `CpuBudgetTest` | Section 14, including the UNKNOWN-cold worst loop and the lift-advice slot | exact; 0 bytes; budget |
| `FlowerTargetTest` | The ring as a cylinder (7.5): margins against the table at 75, 80, and 85 deg; no pass at 71 deg; a brute-force sphere sweep against the cylinder | 0.1 mm |
| `ShotDeterminismTest` | The same `ShotInputs` give a bit-identical `ShotSolution`; a replayed shot loop matches | exact |
| `ShotTrimTest` | Bounds, rate limits, frozen under `MATCH_LOCK`, keyed by piece, lift state, and range bin; **applied once**: on a perfect robot (truth = model) with trims 0, and on a truth robot 2% fast and 0.5 deg left with the learned trims, the check's predicted crossing equals the truth crossing, and the trimmed prediction on the second robot equals the untrimmed model's prediction on the perfect robot | exact; 1 mm |
| `ShotFitTest` | Synthetic recovery (17.2) | as listed |
| `ShotSimValidationTest` | V1 to V3 (16.2) | as listed |

## 21. Fit with the milestones (`ARCHITECTURE.md` 22)

M4 (shot) splits into four steps, each ending in passing tests:
1. **M4a physics:** `BallSpec`, `AirSpec`, `FlightModel`, `LaunchModel`, `ReleaseGeometry`; `FlightModelTest`,
   `MagnusTest`, `LaunchModelTest`, `ReleaseGeometryTest`. The procedures in appendices A to D are copied to
   `docs/procedures/` (C0 can start the same week).
2. **M4b surface:** builder, loader, Gradle `buildShotSurface`; `ShotSurfaceTest`, `ShotSurfaceLoaderTest`.
3. **M4c solve and gate:** `ShotTarget`, `ApertureCheck`, `MovingShotSolver`, `ShotUncertainty`, `FireGate`,
   `CameraRelativeAim`, `ShotArc`; the solver, gate, budget, and determinism tests.
4. **M4d truth sim and fit:** `TruthLaunch`, `TruthFlight`, `CellContact`, `ShotMonteCarlo`, `ShotFit`; V1 to V3 and
   `ShotFitTest`.

C1 can run whenever the user allows StarterBot shots; C2 to C4 belong to M9.

## 22. Risks and open items

| # | Risk or open item | Handling |
|---|---|---|
| S1 | The HIVE opening shape and plane angle are derived, not given by the manual | Open: the 60 deg plane is an assumption (7.1) and the 193 mm side height comes from a third-party sim; FieldLab measures both on a real CELL [MEASURE] |
| S2 | CL sign unknown (inverse Magnus possible) | Signed `clScale` fitted in C1 or C2 |
| S3 | Wheel speed resolution (42 counts per turn) | Observer (BUILD, request G32); P(make) honest about it |
| S4 | Launch scatter larger than 1% | The pulley is decided (18T, 5.8): it does not change the exit-speed term (6.75 cm per 1% at 140 in either way) but halves the spin-driven part and doubles the spin-sign margin. What is left: bench the spring preload and shims for the lowest spread (P3, appendix C), the observer's wheel-speed error (5.4), and the gate refuses doubtful shots |
| S5 | Air density at events | Per-event setting, committed surface, Robot Check step |
| S6 | tau (gate to release) unmeasured | P6 LED sync; the sim's V6 shows the cost |
| S7 | The hub is slower than estimated | RK4 check to its own verify lane (9.6, ARCH 9.1; never a worker job), step 5 ms, op-count gates |
| S8 | Rebuild on the hub takes too long | Practice only; AIM_ASSIST stays on; desktop rebuild and commit is the normal path |
| S9 | `StrictMath` slower on the hub | About 40 calls per loop; measured in `QbHubBenchmark` |
| S10 | Real ball variation (mass, roundness, wear) | P1 lots and spreads; per-ball draws in the sim; refit triggers |
| S11 | FLOWER lob legality and make rate | Legality settled by the user (2026-12-12: lob on; G418 A); `FLOWER_LOB_ENABLED` true, gated by the lob bench gate (7.5) and by G3's two-miss degrade (the endgame FLOWER planner) |
| S12 | Tag-to-aim offset and tag order on the CELL | The ids per CELL are settled (Competition Manual TU13 9.9); the tag poses are [MEASURE] with FieldLab, and the order of the 4 ids within a sticker is not in the manual and is checked in FieldLab test 7 and Kinetic's KB-38 |
| S13 | Shot surface asset fails to load | Today only MANUAL's preset shot remains; planned (priority B, championship S13): the polynomial fallback of 8.3 |
| S14 | Robot tilted at release (a ball, a GARDEN edge, a bump) | `TILTED` and `ROCKING` refuse past their limits (12.4), and the tilt is logged at every release (11.1). Only if data asks (priority C, championship S14): tilt compensation of the turret and hood (4414's form, the release frame rotated by the measured pitch and roll), and only if the logged tilt at release is over 1 deg on more than about 1 shot in 10 [TUNE], with V11 (16.2) giving the miss per degree |
| S15 | Phase C of Kinetic's one-person testing changes the stop and confirm buttons | `BetaPrompts` (BUILD, request G42) is re-checked against Phase C's buttons and numbers at the re-pin that carries it and nothing is removed (`KINETIC-PLAN.md` 27.2); `QbShotCalibration` keeps A and the D-pad as declared keys for results, and X, B, and BACK always stop (section 18) |

Open items for the user (short):
1. May StarterBot shots, filmed at 240 fps, count as a robot-agnostic field test for ball drag and lift (stage C1)?
2. Shot videos stay out of the repo (size, students' faces; the repo is public); only tracked point tables are committed. OK?
3. **Closed 2026-12-12** (user: "calculate both and decide on one now"): the 18T roller pulley with a 47T belt 2
   (5.8). It is a CAD change (pulley R and belt 2), queued for the CAD integration pass; no bench comparison.
4. Should the preset hand shot get an exception to decision 13 ("fire only with a recent Limelight fix")? The
   default is the user's decision: no fix, no shot, for the hand shot too (12.3). The question is only whether to
   relax it.
5. May the FLOWER lob hold the hood against its 80 deg hard stop (the one exception to the 79 deg soft limit, 7.5)?
   Default: yes, because a hard stop is the most repeatable hood angle; with the lob on (2026-12-12) the exception is
   live once the lob bench gate passes.
6. `BetaGuard` clamps every output to 0.6 power, which caps beta-test shots at about 120 in (section 18). May the
   flywheel alone run above the clamp when `QbShotCalibration` runs a KB test, firing only into a net or a CELL with
   the path clear and the user present? Default: no; KB-58 and KB-59 stay inside 120 in until the user says yes. (The
   C2 to C4 calibration shots are not beta tests and follow the appendix safety rules, not the clamp.)

## 23. Changes this spec needs in ARCHITECTURE.md

**Items 1 to 15 resolved 2026-12-11.** Each is applied or rejected in `ARCHITECTURE.md` 25 (the merge ledger). Items
16 to 22, from the 2026-12-12 second pass, are open.

Items 1, 2, 3, and 5 were applied in the first reconciliation pass; the fix pass of the same day settled the rest
(`ARCHITECTURE.md` 25.4).

1. **9.1 and 21 (`FlightModel`):** "RK4 at 2 ms" becomes: per-loop check at 5 ms (at most 250 steps per run, two runs at
   most: run A and run B, 9.6), desktop surface build at 2 ms, hub practice rebuild at 4 ms, truth sim and `ShotFit` at 0.5 ms (section 6.2).
2. **9.3 (rebuild triggers):** only Cd, clScale, spin decay, spinEta, mass, diameter, the event air, and an Sspin0 change
   over 0.003 rebuild the surface; launch efficiencies, hood and turret offsets, and trims act after the lookup and
   need no rebuild (section 8.1). The rebuild estimate is 15 to 30 s on the hub [est]; the one rebuild rule of 8.2
   applies (never required at INIT, never while AUTO or TeleOp is RUNNING).
3. **9.4 (`FireReason`):** add `VERIFY_STALE` (only when the check moves to its own lane) and `UNCALIBRATED` (auto-fire
   before calibration stage C2); `NO_SOLUTION` gets sub-reasons from a new `NoShotReason`; `RULE_LOCK` gets the
   `FLOWER_PATH_CONFLICT` sub-reason; `NO_BALL_STAGED` gets `TYPE_UNKNOWN`.
4. **21 (class list):** add `shot/ShotInputs`, `shot/ShotTarget`, `shot/ApertureCheck`, `shot/ReleaseGeometry`,
   `shot/ShotUncertainty`, `shot/AirSpec`, `shot/NoShotReason`, `math/NormalCdf`, `subsystems/WheelSpeedObserver`
   (BUILD, request G32), `subsystems/KickerFeed`, and in test sources `sim/shot/TruthLaunch`, `TruthFlight`, `CellContact`, `ShotMonteCarlo`;
   desktop tool `tools/shotfit/ShotFit`.
5. **14 (Kinetic map):** add rows for the flywheel speed observer (BUILD, request G32) and the miss direction in the
   Shot session (BUILD, merged into request G20), and the G2 use case in section 18.
6. **15 (determinism):** transcendental functions in `shot/` and the surface builder use `StrictMath`; two builds with
   the same input block (which includes the step size) are bit-identical; replay rebuilds a surface from the logged
   input block and checks its CRC (the one exception to "replay never runs worker code", section 13); the
   read-to-write median is a logged input (`Inputs.timing.readToWriteS`, section 5.6), never a live `LoopTimer`
   value.
7. **13 and 16 (config, Robot Check):** add the event air settings (`EVENT_ELEVATION_M`, `EVENT_TEMP_C`, `EVENT_G`)
   and a Robot Check step "event air density matches the committed shot surface".
8. **3 (repository):** add `data/shotfit/` (tracked point CSVs and small plots, never video) and `tools/shotfit/`;
   Gradle tasks `simShots` and `shotFit`.
9. **9.1 (the step list in the diagram):** "15 to 20 launch angles" becomes 7 (warm) or 16 (cold) plus 2
   golden-section steps, chosen by the robustness score, not only the lowest speed (section 9.4); the check is two
   runs: run A flies the command and sets a persistent, rate-limited model nudge, and run B flies the measured
   turret, hood, and wheel states pushed to the release time (turret and hood by their measured rates, the wheel by
   the observer's model) and alone feeds the gate (section 9.6).
10. **12 (TeleOp):** name the thresholds `AUTO_FIRE_MIN_CONF`, `AUTO_FIRE_MIN_P`, and `ASSIST_MIN_P` (section 12.3).
11. **22 (M4):** split into M4a to M4d (section 21).
12. **9.4 (shoot on the move):** add a separate, lower limit for motion toward or away from the HIVE
    (`SOTM_MAX_RADIAL_MPS`, 0.3 m/s to start), an acceleration limit, and a turret-rate limit, and describe the
    ladder's promote and demote rules (section 10.3).
13. **9.1 (`LaunchModel`):** "dual-wheel launch with an efficiency per piece and wheel speed" stays, and it uses the
    CAD's 16T:24T motor belt (42 counts per main-shaft turn), not the spec's 1:1 (section 5.1).
14. **Not ARCHITECTURE, for the record:** an earlier note said the motor-side inertia reflects "(24/16)^2 less"
    with the 16:24 belt; it reflects 2.25 times **more** to the main shaft (section 5.1). An earlier note also called
    buoyancy negligible; at about 1% of weight it moves a long shot about 3 cm, so it is in the model.
15. **5.1 and 9.1 (the 2026-12-11 fix pass):** tau includes half the servo PWM frame and `SIGMA_TAU_S` its spread
    (5.6); the observer uses the hub's velocity register as a second measurement and its bench error feeds
    `sigmaWheelRel` (5.4); the UNKNOWN path and lift advice are bounded so the true worst loop fits 1.0 ms (14).

**From the 2026-12-12 reconciliation (second pass).** All seven are applied (`ARCHITECTURE.md` 25.9): 16 in 14.1
(with the one button rule in place of "only X, B, and BACK stop"), 17 in 9.4, 18 in 9.3, 19 in 19, 20 in 16.1, 21 in
21, and 22 as use cases on requests G2 and G20 in `kinetic-requests.md`.

16. **14.1 (beta hooks):** 14.1 lists KB-50 to KB-58 as tests that run inside Kinetic's own OpModes. KB-53's live
    `SHOT_TABLE` and shot-detection part, KB-58, and KB-59 need Queen Bee's shooter firing, so they run in
    `QbShotCalibration` under `BetaGuard`'s rules, with A and the D-pad as its declared keys that label results;
    X, B, and BACK always stop (section 18). KB-25, KB-26, KB-50, KB-51, and KB-53's Flywheel tuner part stay in Kinetic's
    Mechanism Tuning OpMode. Also note that the 0.6 clamp caps beta-test shots at about 120 in (open item 6, 22).
17. **9.4 (fire gate):** name `TILTED` and `ROCKING` in the `FireReason` list itself (today only by pointer), and
    put them in the "robot motion" refusal class of the refusal signals.
18. **9.3 (shot surface):** a planned fallback (priority B, championship S13) for a surface asset that fails its CRC:
    a 6-term polynomial in range and radial speed, AIM_ASSIST and MANUAL only (section 8.3).
19. **19 (desktop match sim), "Flight":** the truth launch and contact details of section 16.1 (`SIMULATORS.md` 11.2:
    per-ball draws made once at creation, the exit point's true chassis velocity, the impulse bounce with the
    grip-or-slide rule, the swept test for thin CELL parts, the wheel-drain comparison, and the optional roller pinch),
    and validation gates V9 to V11.
20. **16.1 (tuning order), step 9:** follow the shooter bring-up order of 17.1 (championship S9): `dAlpha` from video
    first, then one `eta0` per piece and nothing else, then the other eta terms and spinEta only as the data covers
    them; log the ball lot and age note with every shot.
21. **21 (class list), planned (priority B):** `shot/ShotPolynomial` (the S13 fallback) and a practice-only input for
    the sensorized practice CELL (S12, section 15), never in a match build.
22. **Not ARCHITECTURE, for `kinetic-requests.md`:** the championship research's generic Kinetic takeaways K5 (a shot
    timeline and valid-band plot) and K6 (auto-labeling shots from an external practice sensor), and the simulator
    research's Kinetic takeaway 31 (a shot preview in the sim) are candidates to file as generic requests or to add as
    use cases to G2 and G20, in round numbers with no team names.

---

# Appendices: measurement procedures and data sheets

These procedures move to `docs/procedures/` at milestone M4a (section 21); this file is their first home because this
workflow writes only under `docs/design/`. Each one says what to measure, with what, how, how to check it, and where
the numbers go.

**Safety for every procedure.** Anything that moves runs on blocks unless the test needs the floor, and the user is
present for any robot motion. Nothing runs during a match or at a competition (R704, R904). Shots go into a net or a
CELL with nobody in front of the robot; everyone near a running shooter wears safety glasses. Procedures A, B, and
part 2 of C (and D-P5) need no robot. Queen Bee's own shooter is filmed only once Queen Bee exists (stage C2); Queen
Bee's code is never installed on the team's StarterBot hub.

## Appendix A. P1: ball mass and size

**Goal.** Mean and spread of mass and diameter for POLLEN and NECTAR, new and worn, and how round they are.

**Equipment.** A digital pocket scale with 0.01 g resolution and at least 100 g capacity, with a calibration weight
(20 g or 50 g). Digital calipers (0.01 mm, jaws at least 100 mm). A strip of thin paper about 10 mm wide and 350 mm
long, and a ruler (circumference check). Labels or a fine marker. A thermometer.

**Sample.** At least 10 new POLLEN, 10 new NECTAR (5 red, 5 blue), and 5 worn balls of each piece from practice. Label
each one: P01 to P15, NR01 to NR08 (red NECTAR), NB01 to NB08 (blue NECTAR). Write the lot or purchase date on the
summary sheet.

**Steps.**
1. Write the room temperature. Tare the scale. Weigh the calibration weight; it must read within 0.02 g. Write it.
2. Weigh each ball 3 times, lifting it off between readings. The 3 readings must agree within 0.05 g; if not, check
   for drafts and weigh again.
3. Diameter with the calipers: close the jaws **until they just touch** (the ball squishes; do not squeeze). Take 3
   readings at about right angles to each other: across the molding seam, along the seam, and between the two. Write
   all 3.
4. On 3 balls of each piece, also wrap the paper strip once around the widest part, mark the overlap, measure the
   length on a ruler, and divide by pi (3.1416). This diameter has no squish; it checks the caliper method. If it
   differs from the caliper mean by more than 0.3 mm, redo step 3 with a lighter touch.
5. Note anything unusual: a seam ridge, dents, scuffs, a flat spot, a loose rattle.
6. Optional, destructive, one worn ball of each piece only: cut it in half with a fine saw and measure the wall
   thickness at 4 places with the calipers.

**Calculations.** Per piece and per new or worn group: mean and standard deviation of mass (use the mean of each ball's
3 readings) and of diameter (the mean of each ball's 3 readings); out of round = largest minus smallest reading per
ball, then the group mean. Mass per area = mass / (pi d^2 / 4). If POLLEN and NECTAR mass per area differ by more than
5%, note it (the model keeps a drag number per piece anyway).

**Where the numbers go.** `data/measured.json` `shot.ball.<piece>`: `massKg`, `massSdKg`, `diameterM`, `diameterSdM`,
`outOfRoundM`, `lot`, procedure `P1`, the date. Then `emit.py` and `buildShotSurface` (section 17.3).

**Data sheet A-1: per ball**

| Ball ID | Piece and color | New or worn | Mass 1 (g) | Mass 2 (g) | Mass 3 (g) | D across seam (mm) | D along seam (mm) | D between (mm) | Circumference (mm, optional) | Notes |
|---|---|---|---|---|---|---|---|---|---|---|
| P01 | POLLEN yellow | new | | | | | | | | |
| ... | | | | | | | | | | |

**Data sheet A-2: summary**

| Group | Count | Mass mean (g) | Mass SD (g) | Diameter mean (mm) | Diameter SD (mm) | Out of round mean (mm) | Mass per area (kg/m^2) |
|---|---|---|---|---|---|---|---|
| POLLEN new | | | | | | | |
| POLLEN worn | | | | | | | |
| NECTAR new | | | | | | | |
| NECTAR worn | | | | | | | |

Header lines on each sheet: date, names, room temperature, scale model and calibration reading, caliper model, ball
lot.

## Appendix B. P2: squish and bounce

### B.1 Squish (force against squeeze)

**Goal.** How hard each ball pushes back when squeezed, to set the shooter's float springs and pinch, and to feed the
truth sim's slip model. The shooter design squeezes POLLEN about 10 mm and NECTAR about 10 mm (with the roller lifted
about 20 mm on springs of about 20 N preload and 0.9 N/mm, about 38 N at 20 mm) (`spec-shooter.md` 5).

**Equipment.** A kitchen scale (at least 5 kg, 1 g resolution) as the force gauge. Two flat, stiff plates (a scrap
goBILDA plate or 6 mm aluminum). A way to push the top plate down in small, held steps: an **unplugged** drill press
with its depth stop, or a bench vise turned on its side with the scale in it, or a screw clamp over the scale. Digital
calipers (or the drill press depth scale) to read the gap between the plates. Safety glasses (a squeezed ball can
jump out).

**Steps** (3 balls of each piece, new):
1. Put the bottom plate on the scale and tare it. Put the ball on the plate. Bring the top plate down until it just
   touches (the scale starts to move). This is squeeze 0; write the plate gap (it should equal the diameter).
2. Squeeze in 1 mm steps: POLLEN to 15 mm, NECTAR to 25 mm. At each step **wait 5 s** (the plastic creeps), then
   write the scale reading in grams.
3. Release in the same steps and write the readings again (the difference is energy lost, hysteresis).
4. Repeat with the ball turned 90 deg (the seam may be stiffer).
5. Optional: repeat one ball of each piece pressed against a 72 mm Gecko wheel instead of the top plate (the pinch's
   real contact).

**Calculations.** Force (N) = grams x 0.00981. Plot force against squeeze, loading and unloading. Write the starting
slope (N/mm over the first 3 mm) and the force at 10 mm.

**Design check (send to the CAD side).** If NECTAR's force at 10 mm squeeze is well under about 38 N, the roller will
not lift as far as planned and NECTAR is squeezed more; if POLLEN's force at 10 mm is over about 20 N, POLLEN lifts the
roller off its rest. Either changes the spring choice (`spec-shooter.md` 5 says to bench-set it).

**Where the numbers go.** `shot.ball.<piece>.squeezeMm` and `squeezeN` (loading curve, mean of the balls), the
unloading curve in the notes, procedure `P2`.

**Data sheet B-1: squish**

| Ball ID | Orientation | Squeeze (mm) | Load reading (g) | Unload reading (g) | Notes |
|---|---|---|---|---|---|
| P02 | seam up | 0 | | | |
| P02 | seam up | 1 | | | |
| ... | | | | | |

### B.2 Bounce (coefficient of restitution)

**Goal.** How much speed a ball keeps when it hits a field tile, a CELL-like plastic sheet, and a rigid plate, at the
speeds balls hit things in a match (about 2 to 5 m/s). The truth sim uses these for rim hits and cup captures.

**Equipment.** Phone with 240 fps slow motion on a tripod. A 2 m tape or meter sticks fixed vertically on a wall just
behind the drop line (black and white marks help). Surfaces: (a) a field tile on a hard floor, (b) a polycarbonate or
HIPS sheet at least 3 mm thick on the floor (similar to the CELL; the real CELL material is not in the manual, so it
is [VERIFY on a real CELL or with the field supplier]), (c) a rigid steel or aluminum plate on the floor. A simple release: hold the ball under a flat
ruler at the drop height and pull the ruler out sideways (no spin, no push). Good light.

**Steps.**
1. Camera about 3 m away, square to the wall, lens at about 0.5 m height, zoomed so the drop and rebound fill the
   frame. Write the true frame rate from the video file's details.
2. Drop heights (ball bottom above the surface): 0.50, 1.00, and 1.50 m (impact about 3.1, 4.4, and 5.4 m/s [calc]).
3. For each surface, height, and ball (3 balls of each piece): 5 drops. Film each one.
4. In the video tool (Tracker or Kinovea), track the ball center for 4 frames before and 4 frames after the impact.

**Calculations.** Speed just before and just after impact from the tracked points (straight-line fit over the 4
frames on each side, gravity corrected): e = v_after / v_before. Cross-check: e is about sqrt(rebound height / drop
height) (a little low because of drag). Mean and spread per surface, piece, and height.

**Where the numbers go.** `shot.ball.<piece>.corTile`, `corPc` (and a rigid-plate value in the notes), procedure
`P2`. Only the sim uses them.

**Data sheet B-2: bounce**

| Ball ID | Surface | Drop height (m) | Drop no. | v before (m/s) | v after (m/s) | e | Rebound height (m) | Video file | Notes |
|---|---|---|---|---|---|---|---|---|---|
| N03 | tile | 1.00 | 1 | | | | | | |
| ... | | | | | | | | | |

## Appendix C. P3: 240 fps shot video

Two parts. **Part 1** films Queen Bee's shooter close up to measure each ball's exit speed, launch angle, spin, and
release point against the logged wheel speed and hood angle (stage C2). **Part 2** films whole flights to measure
drag and lift (stage C1 with any launcher, or C2).

### C.1 Equipment

- Phone with 240 fps slow motion (or faster) on a sturdy tripod; write the true frame rate and resolution from the
  file (many phones save 240 fps video marked for 30 fps playback: set the true rate in the tracking tool).
- Two bright LED work lights pointed at the shot path (a fast shutter means less blur). Aim for 1/1000 s or faster:
  at 7 m/s that is 7 mm of blur, a tenth of a POLLEN.
- A dark backdrop behind the path if possible (black cloth or foam board).
- **Two scale bars:** 1 m sticks or foam boards with black and white 100 mm stripes (or a printed checkerboard).
  Bar A stands exactly in the shot plane. Bar B stands 0.30 m nearer the camera.
- Floor tape: one straight line on the floor under the shot path (the shot plane) and one mark for the origin.
- Stripe-marked balls: draw one thin black line all the way around each test ball (a great circle) with a permanent
  marker, and one dot off the line. Label and weigh each ball first (P1).
- A net or a CELL mock-up to catch the balls; nobody downrange.
- For Part 1: Queen Bee on blocks, its hub running `QbShotCalibration` (turret locked to the tape line's heading,
  hood and wheel speed set from the gamepad, LED flash at each gate command, everything logged).

### C.2 Camera setup and why distance matters

- Camera **square to the shot plane**, lens at about the height of the part being filmed. Part 1: frame about 1.5 m
  wide around the shooter exit, camera about 3 m away. Part 2: frame the whole arc (about 4 m wide), camera **6 to
  8 m away, zoomed in** (less perspective error), or two cameras side by side.
- **Plane error becomes speed error.** If the ball flies a distance e off the plane where the scale was set, every
  length is wrong by e / D (D = camera distance). At D = 6 m, 10 mm is 0.17%, but 100 mm is 1.7%, which is about 10
  cm at the CELL [calc]. So: tape the shot line, lock the turret along it, set bar A exactly on it, and use bar B to
  measure how much the scale changes with depth. Check where each ball lands relative to the tape line; throw out
  shots that land more than 50 mm off it.
- Film bars A and B in place **before and after** each session (remove them during shots if they are in the path).
  Do not move the camera or the zoom during a session; if it moves, film the bars again.

### C.3 Sync (Part 1)

`QbShotCalibration` flashes the robot LED at the gate command and logs the command time, the wheel speed (observer and
raw counts), the hood feedback, the turret angle, the lift height, and the battery voltage. The LED's first lit frame
ties the video clock to the log clock (to 4.2 ms at 240 fps). The same video gives the gate-to-release delay (P6).

### C.4 Shot matrix

Part 1, for each piece: 5 wheel speeds across the range (for example 1,600, 1,800, 2,000, 2,200, and 2,450 rpm main
shaft) x 2 hood angles (50 and 65 deg) x 5 shots = **50 shots per piece with the lift down**, plus **raised shots at
3 wheel speeds (1,600, 2,000, and 2,450 rpm) x 2 hood angles x 5 shots = 30 per piece**, so `ShotFit` can fit the feed
term eta2 with the lift state as a factor (5.3), plus 10 repeats with worn balls. Let the
wheel recover between shots (the tool waits for the at-speed band). Use labeled balls in a fixed rotation so each
ball's mass is known.

Part 2: at least 20 full flights per piece across the speed range (Part 1 shots filmed from far away work if the whole
arc is in frame). With the StarterBot (stage C1, if the user allows), any speeds that reach about 1.5 m high.

### C.5 Tracking

In Tracker or Kinovea: set the true frame rate; calibrate the scale on bar A; put the origin at the floor mark with x
along the shot line and z up; auto-track the ball center (check each frame; fix any jumps by hand); export a CSV per
shot (data sheet C-3). For spin, step frame by frame and count how many frames the stripe takes for one full turn (or
half a turn if that is all you see): spin (rad/s) = 2 pi x fps / frames per turn. A POLLEN at about 12 rad/s turns
about twice a second, about 125 frames per turn at 240 fps [calc].

**Quality checks per shot:** blur under a third of the ball; at least 15 tracked frames in the first 0.1 s after the
exit (Part 1); the whole arc down to the catch height (Part 2); the ball within 50 mm of the shot line.

**What accuracy to expect [calc, est].** At 240 fps a 7 m/s ball moves 29 mm per frame. At 1080p across 3 m (about 1.6
mm per pixel) the center is good to about 2 mm. A line fit over 10 frames gives the exit speed to about 0.7%, over 20
frames to about 0.25%. Drag from 20 full arcs: Cd to about +/-0.03.

### C.6 Fit and acceptance

`ShotFit` (section 17.2) reads the CSVs, the shot log, and the scale data. Accept the session when Cd is within
+/-0.03, clScale within +/-0.3, the eta residual spread is at most 1.0%, the angle offset is within +/-0.3 deg, and no
eta is above the 449 ceiling. Otherwise check the plane and scale first (most bad fits come from them), then film
again.

### C.7 Data sheets

**C-1: session setup** (one per session)

| Item | Value |
|---|---|
| Date, place, names | |
| Camera model, frame rate (true), resolution, shutter if known | |
| Camera distance to the shot plane (m), lens height (m), zoom | |
| Bar A position, bar B position (m from the plane), bar lengths | |
| Lights | |
| Robot build (git hash), wheels (date fitted), roller pulley (16T or 18T), spring shims, float stop | |
| Ball lot and IDs used | |
| Room temperature (C), event elevation if not home (m) | |
| Battery IDs | |

**C-2: shot log** (one row per shot; most columns fill from the robot log automatically)

| Shot | Ball ID | Piece | Mass (g) | Wheel cmd (rpm) | Wheel at feed (rpm, log) | Hood cmd (deg) | Hood meas (deg) | Turret (deg) | Lift (mm) | Battery (V) | LED frame | Exit frame | Video file | Landed off line (mm) | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | P04 | POLLEN | | | | | | | | | | | | | |

**C-3: tracked points CSV** (one file per shot, committed in `data/shotfit/`, never the video)

```
shot_id,frame,t_s,x_m,z_m,stripe_deg,flag
S2026-12-20-014,0,0.000000,0.0123,0.4471,,ok
S2026-12-20-014,1,0.004167,0.0291,0.4712,35,ok
```

`stripe_deg` is optional (the stripe's angle when visible); `flag` is ok, blur, or hand-fixed.

## Appendix D. Other procedures (short form)

| Id | Procedure | Stage | Steps in short | Sets |
|---|---|---|---|---|
| P4 | Flywheel spin-up and spin-down | C2 | Use Kinetic's flywheel tools (INTEGRATE; goal: a first-order speed-up at fixed volts and a coast-down from 3,000 rpm, as in KB-26 and KB-50 item 3; follow the page as it is then, since Kinetic is redesigning it for one person, section 0). Fit `J dw/dt = -b w - tau_c` to the coast-down and J from the spin-up with the motor curve. | `flywheelInertiaKgM2`, friction; observer gains; 449 dip check |
| P4b | Wheel-speed observer error | C2 | Shooter on blocks or a bench stand, nobody in front, a net. Put a white stripe on the steel flywheel and film it at 240 fps (or clamp a high-count encoder on the main shaft for the test). At 1,600, 2,000, and 2,450 rpm: 10 s steady, then 10 hand-fed balls into the net with the user at the stop button. Compare the observer's speed (log) with the reference, at steady speed and over the first 100 ms after each ball; also log the bulk-read time stamps. | `observer.steadyErrRel`, `observer.postShotErrRel`, `observer.readTimeSdS`; `sigmaWheelRel` (11.2) |
| P4c | Servo PWM frame | C2 | With the P6 LED sync: time from the gate command to the first crank motion over 40 commands at the default frame, then at a shorter `PwmControl` frame if the servo accepts it [VERIFY]. | `pwmFrameS`; part of `sigmaTau` |
| P5 | Tall drop (drag check, no robot) | C0 or C1 | Drop balls from at least 8 m (a gym balcony or stairwell, a spotter below keeping the area clear). Film the last 2 m at 240 fps. A POLLEN reaches about 10.5 m/s at 8 m with Cd 0.50; Cd 0.40 against 0.55 changes that by about 5% [calc] (no drag would be 12.5 m/s). | Cd check against P3 |
| P6 | Gate-to-release delay (LED sync) | C2 | From the P3 Part 1 videos: LED frame to the ball leaving the gate, to the ball at the pinch, to the exit; 20 shots per piece; log `GateCrank`'s phase at each command. | `CMD_TO_RELEASE_*`, `tauRiseS`, `gateReleasePhaseRad`, `sigmaTau` |
| P7 | HIVE make map (still) | C3 | Robot still at 5 spots: 1.0, 1.8, 2.6, and 3.4 m on the CELL's axis, and 2.6 m at 40 deg off the axis. 10 shots per piece per spot, lift down, then 5 per spot raised. Mark each result and miss direction (section 15). Compare the seen make rate with the mean predicted P(make) per spot. | `sigmaModel*`, trims, aim height and long bias, the P(make) check |
| P8 | Moving ladder | C4 | Lanes across the shot line at 2.0 to 2.8 m, then toward and away; 20 shots per ladder level (section 10.3); user present; field only. | `SOTM_*` limits |

**Data sheet D-7: make map** (one row per shot; most columns from the log)

| Spot | Shot | Ball ID | Piece | Lift | Predicted P(make) | Result (in, high, low, left, right, bounced out) | Notes |
|---|---|---|---|---|---|---|---|
| 2.6 m on axis | 1 | N05 | NECTAR | down | | | |
