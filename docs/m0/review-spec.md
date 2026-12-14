# M0 review: correctness against the design

Status: REVIEW, 2026-12-14. Scope: milestone M0 (re-layout and pin) as it stands uncommitted on top of BASE `4c411a8`
(`git diff HEAD`, staged and unstaged, and new files) and its report [`M0-REPORT.md`](M0-REPORT.md). Lens: does every
M0 done-when test exist, mean something, and pass; does the behavior match the design and the user's decisions (shovel
FLOWER only, never a floor scoop; DEC-12 risk-aware; FLOWER pull and lob on; the 4-week order); logic, unit, frame,
sign, and failure-handling errors. No code was edited by this review.

## Re-run results (this review, 2026-12-14)

| Check | Result |
|---|---|
| `.\gradlew --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17) | BUILD SUCCESSFUL; 252 tests in 35 classes, 0 failures, 2 skipped (`KineticManifestTest.fieldLabPinMatches`, `QbConfigInvariantsTest.i14`) |
| Moved skeleton tests | 151 in 21 classes, every count equal to M0-PLAN.md 3.5 |
| `python -m unittest` `tools/qbdata` / `tools/guards` (Python 3.14.6) | 59 OK / 15 OK |
| `emit.py --check`, `extract.py --verify`, `pin.py --check` | exit 0 (8 files match; 196 values, 35 ports; sha256 and tree match) |
| `check_authors.py --report` | exit 0 |
| `check_public.py` | **exit 1**: 2 findings (endgame FLOWER planner files over 5 MB) |
| Moved classes vs the skeleton | Only the allowed mechanical edits (package and import lines, `QueenBeeConstants` to `QbTuning`, `StrictMath`, `@PortedFrom`, the `AimSolver` axis read), plus the documented INTEGRATE changes (`ContactAnchors` station poses, `AccelLimiter` caps and test) and Javadoc path fixes |
| Shovel FLOWER only | Holds: `QbConfig.Shovel.FLOWER_ONLY = true`, `ClearanceMap.Shovel` = STOW, INSERT, DRAIN (no floor pose), emit refuses `flowerOnly = false` (`tools/qbdata/emit.py:383`), tests in `ClearanceMapTest` and `QbConfigInvariantsTest`. Every `FLOOR` left in the code is the roller intake (`IntakeSource.FLOOR`, `teleop/Mode`), not the shovel. `SHOVEL-SPEC-v2.md` does not exist, so [WAIT SHOVEL-SPEC-v2] is correct |
| Frames and signs | `FieldFrames` F/Pedro/FTC conversions, the half-turn flip, heading wraps to (-pi, pi], `RobotGeometry` turret frame (theta 0 shoots -x), the Limelight known answers at 95.0 and 100 mm, goBILDA pod-offset signs (X pod left-positive, Y pod forward-positive), IMU logo/USB orthogonal: all match CONFIG-GEN.md 4 and pass their known answers |

## Problems

Severity: **blocker** = an M0 done-when gate fails; **major** = wrong behavior or a broken design rule that later
milestones inherit; **minor** = a weak test, a misleading document, or a latent risk.

### B1 (blocker). The guard job, an M0 done-when gate, fails

- Evidence: `python tools/guards/check_public.py` exits 1: the endgame FLOWER planner's scenario table (23.0 MB) and
  capacity results (9.1 MB) are over the 5 MB limit (TEST-PLAN.md 10.2). Both are
  in the index today (`git diff --cached --stat -- docs/design` lists 38 staged files). ARCHITECTURE.md 22 and TEST-PLAN.md
  12 list "the guard job" in the M0 gate; CI (`.github/workflows/ci.yml:41-42`) and `tools/precheck:25` will both be red,
  and `build-test` never runs (`needs: guard`). M0-NOTES.md N25 and M0-REPORT.md "Open user decisions" 1 already say so.
- Fix: the user picks one option of M0-REPORT.md decision 1 before the commit (recommended: untrack both, since scripts in
  the same folder regenerate them, and add them to `.gitignore`). Then re-run `check_public.py` and `sh tools/precheck`. (2026-12-14: the whole planner is kept off the
  public repo.)
  M0 is not done until this is green.

### M1 (major). `ClearanceMap.allowed` fails OPEN on NaN

- Evidence: generated `QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/generated/ClearanceMap.java:326-361`
  (template `tools/qbdata/emit.py:837-870`). With `liftM = NaN`, `Math.round(NaN)` is 0 and `(int) Math.floor(NaN)` is 0, so
  the lookup reads grid row 0 (lift down). A probe against the built classes printed:
  `allowed(0.15, 0, 60 deg, INSERT, CLOSED) = false` but `allowed(NaN, 0, 60 deg, INSERT, CLOSED) = true`, and
  `allowed(0, NaN, ...) = true` (turret NaN reads as -200 deg). The class Javadoc and CONFIG-GEN.md 9.6 promise "fails
  closed". A NaN lift or turret reading (an unplugged encoder path, a divide by zero, AUTO-SPIN.md cause C5) would let the
  shovel deploy with the lift raised.
- Fix: in the emit template, return false first when any of `liftM`, `turretRad`, `hoodRad` is not finite
  (`!Double.isFinite(x)`; Java 8 level, so `Double.isNaN(x) || Double.isInfinite(x)`), regenerate, and add
  `ClearanceMapTest` cases for NaN and +/-infinity on each axis.

### M2 (major). Interim rule CI-1 leaves no margin at the lift's own down position, so the FLOWER shovel interlock flaps

- Evidence: CI-1 allows the shovel out of STOW only at lift "at or under 2 mm" (CONFIG-GEN.md 9.6; `ClearanceMap.java:11`,
  `LIFT_SNAP_M = 0.002` at line 28). The interim lift soft low is also 2 mm (`QbTuning.java:334`, `SOFT_MIN_MM`), and the
  lift's down target is 2 mm (`QbTuning.java:338`, `DOWN_MM`, N24). One encoder count is 0.21 mm (4.806 counts/mm), and the
  probe printed `allowed(0.0022, 0, 60 deg, INSERT, CLOSED) = false`. In M5 the lift will hold at 2.0 mm plus normal
  position error, and the FLOWER shovel (the one mechanism DEC-12's endgame depends on) will be refused or drop out
  intermittently.
- Fix: this is a design gap between CG2's interim soft low and CI-1, so record it in `M0-NOTES.md` for the user and tie it
  to CG2. Interim proposal: CI-1 threshold = lift soft low + 3 mm [est] (5 mm today) in `data/carried.json`
  `clearance_interim` (snap 5 mm), regenerate, and add a `ClearanceMapTest` case "shovel allowed at `DOWN_MM` + 1 mm".

### M3 (major). `ShotTable` is kept, but its 7 tests were retired

- Evidence: `shot/ShotTable.java:9` (`@PortedFrom(..., retireIn = "M4")`) stays because `shot/ShotSelector` uses it, yet
  `ShotTableTest` (7) was retired on the plan's assumption that the class is deleted (M0-PLAN.md 3.1 rule 6, 3.2 row
  `logic/shooter/ShotTable`). PORT-MAP.md P5 says tests travel with their class, and TEST-PLAN.md 4.22 says no test is
  deleted to make a build pass. Kept code now has no test until M4. M0-REPORT.md lists it only as open user decision 3.
- Fix: move `ShotTableTest` back under `shot/` as it was at `dbced1d` (with the `StrictMath` swap if needed); it retires
  with `ShotTable` in M4. The gate count becomes 158 moved tests. If the user prefers otherwise, record the exception in
  `M0-NOTES.md`.

### m1 (minor). Stamp group `RELEASE_OFFSETS` misses inputs of the release tables

- Evidence: `tools/qbdata/stamps.json:9` hashes `shooter.mainShaft`, `rollerRest`, `hoodJ`, `hoodPhiStow`,
  `floatDegAtMax`, `floatMax`, `mainWheelDiameter`, `rollerDiameter`, `hood.stopHigh`. The tables also depend on
  `shooter.floatPollen`, `shooter.floatNectar`, `turret.axis` (x is stored in the turret frame), and `hood.stopLow` (row
  range): `tools/qbdata/emit.py:389-399`. A CAD change to the NECTAR float changes `QbConfig.ShotGeometry` but leaves the
  `@TunedAgainst("RELEASE_OFFSETS")` stamps on `Shooter.SHOT_TABLE*` green, so C16 misses it.
- Fix: add the four keys to the group, regenerate, and update the 4 stamps in `QbTuning.Shooter`.

### m2 (minor). Shooter speed units: the tables assume a 1:1 flywheel, the CAD has a 16T:24T belt

- Evidence: `QbTuning.java:516` says "one 5203 1:1 flywheel motor" and the table rows are motor rpm (encoder ticks/s =
  rpm x 28 / 60); `QbConfig.Shooter.MAIN_PER_MOTOR_RATIO = 0.667` (16T motor, 24T main). The skeleton's table speeds were
  sized for 1:1, so with the CAD's belt the same motor rpm spins the wheel at 2/3 the speed. Also
  `TuningCeilingsTest.java:132` checks table hood angles against the hard stops (45, 80) instead of the soft limits
  (46, 79) that every shot command must respect.
- Fix: correct the Javadoc to the CAD ratio and note that the tables are design estimates for the old ratio (they
  retire in M4); check hood rows against `Hood.SOFT_MIN_DEG`/`SOFT_MAX_DEG`.

### m3 (minor). Generated Javadoc shows robot-frame CAD numbers next to turret-frame values

- Evidence: `QbConfig.java:303-304` "shooter.mainShaft: (-172.0, 399.0) mm" above `MAIN_SHAFT_X_M = -0.072`;
  `:312-313` rollerRest -52.8 vs `0.0472`; `:511-512` limelight.lensCode -99.9 vs `LENS_X_M = 0.0001`; `:516`
  bodyCenter -93.12 vs `0.00688`. The values are right (record minus the turret axis, CONFIG-GEN.md 4.3), but a student
  reading the file sees a 100 mm "error".
- Fix: emit add "(record in the robot frame at turret 0; turret frame x = record x - turret.axis x)" to each converted
  point's Javadoc.

### m4 (minor). `QbTuning` header and comments now say things that are not true

- Evidence: `QbTuning.java:17-18` "no value changes" (INTEGRATE changed the four TeleOp caps, `Lift.DOWN_MM`, `UP_MM`,
  N23 and N24); `:35` "Field frame (in): Pedro, 0 to 144" against `FieldFrames.SIZE_IN` (from `field.size`)
  (CONFIG-GEN.md 4.7). `Turret.SHOT_FORWARD_AT_ZERO_DEG` (`:492`) is a live tunable while `RobotGeometry.shotHeadingRobotRad`
  hard-codes theta 0 = rearward: two homes for one geometric fact (listed in M0-NOTES.md as kept tunable, but nothing
  checks they agree).
- Fix: correct the two comments; add a `TuningCeilingsTest` (or `TunedAgainst`) assert that
  `SHOT_FORWARD_AT_ZERO_DEG` equals `Math.toDegrees(RobotGeometry.shotHeadingRobotRad(0))` until it leaves `QbTuning` in M3/M4.

### m5 (minor). Retired swing-rake values are still live tunables in Kinetic

- Evidence: `QbTuning.Flower` (`QbTuning.java:596-626`) registers `FAR_STOP_CMD_DEG`, `BOLT_IN_POS`, `BOLT_OUT_POS`,
  `POST_UP_POS`, `SEAT_TARGET_MM` for live tuning. The bolt servo is retired (W-BOLT-FB, W-SPM-IN6) and the shovel is now
  FLOWER-only v2; students see a "Flower" tuning group for a removed mechanism next to the shovel.
- Fix: class-level `@KineticTunable(label = "Flower (retired swing-rake)", exclude = true)` on `QbTuning.Flower`
  (CONFIG-GEN.md 10.2: `exclude` works on a class); the fields stay for `SoftLimits` and `ContactAnchors` until M3/M5.

### m6 (minor). C13 is checked against itself

- Evidence: `QbConfigInvariantsTest.java:220-229` computes the "CAD lens" as `BODY_CENTER_Y_M - LENS_LOCAL_Y_M` and
  asserts 0.095. C13 (CONFIG-GEN.md 11) is "Limelight body center minus lens equals the vendor lens offset (5.0 mm within
  0.1 mm)"; the CAD's own lens record (`limelight.lens`, 95.0) is never emitted, so a CAD move of the lens would not fail.
- Fix: emit the CAD lens record (for example `Limelight.LENS_CAD_Y_M`) and assert body minus that equals 5.0 +/- 0.1 mm.

### m7 (minor). The turret encoder's sign is coupled to the drive motor direction

- Evidence: `Ports.java:32-33` reads the Through Bore through `frontLeft`; `QbConfig.Directions.FRONT_LEFT = "REVERSE"`
  (`QbConfig.java:794`) and `TURRET_ENCODER = "FORWARD"` (`:820`) are emitted as independent. In the FTC SDK,
  `DcMotor.setDirection(REVERSE)` also negates `getCurrentPosition()`, and Pedro sets the drive directions when it builds
  the follower, so the turret encoder sign flips with the drive motor setting.
- Fix: record it in `M0-NOTES.md` as an M1 rule for `TurretIOHardware` (compensate for `frontLeft`'s direction, or read
  through a separately-configured motor object), and note the coupling in the `Directions` Javadoc and the config report.

### m8 (minor). `ArchitectureTest` holes

- Evidence: `arch/ArchitectureTest.java`: `pureImports` (`:310-327`) lets a pure package import impure team packages
  (`io.hardware`, `opmodes`, `kinetic`, `telemetry`, `auto.exec`), which defeats purity transitively (no violation today);
  `BANNED` (`:272-279`) misses `java.lang.Math.sin(` (preceded by `.`), `java.util.HashMap`, `ConcurrentHashMap`, and
  `ThreadLocalRandom`; `sdkHardwareOnlyInHardwareAndOpModes` (`:365-368`) checks only the first full-name occurrence.
- Fix: add the team-package rule (pure packages import only pure team packages), widen the regex, loop over every
  occurrence; add scanner self-tests for each.

### m9 (minor). The AUTO-SPIN carry list is incomplete

- Evidence: `M0-REPORT.md:106-110` carries AUTO-SPIN.md 6.1 items to M1 but omits three: save and restore the route and
  alliance across INIT (`auto/exec/RoutePicker.java:17` still starts at route 1 and RED, moved as is), the short-leg
  guard and signed turns near 180 deg in the Pedro leg builder, and the Pedro 3.0.2 `linear(0, 90 deg)` heading test;
  also the rule never to follow the hub IMU after a disagreement without rejecting a frozen yaw.
- Fix: add them to the carry list with their milestones (M6 for `RoutePicker`, M6 for legs, M1/M3 for the rest).

### m10 (minor). The commit set mixes the docs phase into M0

- Evidence: M0-REPORT.md "Gaps and choices" and N27 say no `docs/design/` file is changed by M0, but the index holds 38
  staged `docs/design/` files (the 2026-12-13 docs phase, the endgame FLOWER planner, `tools/s3_pulley.*`), plus unstaged edits
  from another run (`ARCHITECTURE.md`, `AUTO-PLANNER.md`, `LOCALIZATION.md`, `PORT-MAP.md`, `README.md`, `TEST-PLAN.md`).
  The suggested M0 commits (M0-PLAN.md 9) would sweep them in, with B1's oversized files.
- Fix: commit the docs phase as its own `DOCS:` commit first (after B1), then the M0 groups; leave the other run's
  unstaged edits out.

### m11 (minor, pre-existing). Contact anchors ignore the bottom-rail inset

- Evidence: CONFIG-GEN.md 4.7: contact anchors use the bottom-rail face, the rail inset inside the glass
  (`FieldConfig.FIELD_RAIL_INSET_M`, from `field.railInset`), but F's origin is the glass. INTEGRATE rewrote the station poses
  (`localization/ContactAnchors.java:58-65`) and `anchored()` (`:120-131`) still places the center one extent from the
  glass, a bias of the rail inset on x and y at every contact re-anchor (and in `FieldPoints.CONTACT_IN`).
- Fix: add the rail inset (in inches) to the station poses and `anchored()` now, with the `ContactAnchorsTest` expectations,
  or record it as an M3 item in `M0-NOTES.md`.

### m12 (minor). Two homes for the field size

- Evidence: `game/FieldPoints.java:18` `SIZE_IN` (a numeric literal, used by `Alliance` flips) and
  `game/FieldFrames.java:32` `SIZE_IN = FieldConfig.FIELD_SIZE_M / 0.0254`. They agree to 3e-5 in today, but
  a `field.json` change moves only one.
- Fix: `FieldPoints.SIZE_IN = FieldFrames.SIZE_IN` (a mechanical alias, like section 7's).

## Verdict

M0 is close: the build, 252 JVM tests, 74 Python tests, the generator check, and the pin check pass; the moves are clean;
frames, signs, and heading wraps match the design; and the shovel is FLOWER only everywhere. M0 is **not done** until B1
(the guard job) is green. Fix M1 before any code calls `ClearanceMap` (M5), decide M2 with CG2, and restore the
`ShotTable` tests (M3) or record the exception. The minor items can go with the M0 commits or the start of M1.
