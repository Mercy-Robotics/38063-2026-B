# Queen Bee CAD-fed config: the generator spec

Status: DESIGN SPEC, 2026-12-11. M0 started on 2026-12-12 (decisions to 2026-12-13: `CHANGES-2026-12-13.md`). This file is the detailed plan for `ARCHITECTURE.md` section 13 (the
CAD-fed config and tuning). Where this file needs a change to `ARCHITECTURE.md`, it says so in section 17 instead of
changing it quietly.

Robot: Queen Bee, FTC team 38063's 2026-27 BIOBUZZ robot (concept H, shovel v2 pending its spec, Limelight on shooter plate
L, four wall sensors on the side midlines). The user's rule: **all geometry, sensor offsets, and ports come from ONE
config generated from the CAD files; regenerate on every CAD change; hardware values stay marked unverified until the
user approves the CAD.**

## 0. How to read this file

**Marks.** [VERIFY] = not measured or not checked yet. [est] = an estimate. [TUNE] = set on the robot or in the sim.
[MEASURE] = the team measures it. [VERIFY with the user] = a decision the user has not made yet.

**Kinetic gates.** On 2026-12-11 the Kinetic session's `INTEGRATION.md`, `ROADMAP.md`, and `BETA-TESTS.md` all say
STATUS: FINAL, for the pin `lib/qb-prerelease` at 7128e3c (library tree 7eaa9c5). This file follows them;
`KINETIC-PLAN.md` 0.1 holds the gap-to-tag table. The pin is copied with `INTEGRATION.md` 2.4 and checked by the
library tree hash, never by VERSION.

**Reconciliation pass (2026-12-12).** Every [VERIFY against INTEGRATION.md] and field [VERIFY] mark
was checked against the final Kinetic files and the field documents of that date (`MANUAL-TU13.md`; the field values
are game-manual values since 2026-12-14, 5.7). A resolved mark is replaced by the fact and its source section. Where the
Kinetic files were silent, the pinned source (read only) settled it: `Kinetic.java`, `KineticTunable.java`,
`core/Tunables.java`, `auto/KineticRobotConfig.java`, `auto/KineticFrames.java`, `core/AutoFiles.java`,
`KineticRobot.java`, and `app/shared/protocol.ts`; SDK device names were read from the SDK 12.0 libraries. No Kinetic
or field [VERIFY against ...] mark is left; what the inputs do not say became a [MEASURE] or [VERIFY] with its beta
test (the tag order inside each group of four, KB-38; the Limelight field-map axes, KB-40; the FLOWER heights,
[MEASURE] on a real FLOWER). The other [VERIFY] marks are CAD, bench, hub, or user questions. Research takeaway O2 (`research/championship/CHAMPIONSHIP-CODE.md` 9.7) is applied
in 10.5 with its priority (B = after the first calibration).

**Capability tags** (same meaning as `ARCHITECTURE.md` section 0): INTEGRATE (Kinetic has it), WAIT 1.9.0 or WAIT
1.10.0 (thin adapter until that named Kinetic release), BUILD (Queen Bee owns it, with the reason; a gap with no planned
release is BUILD and its request stays open).

**Repo.** This file lives in the **public** repo `Mercy-Robotics/38063-2026-B` (MIT; public since 2026-12-14;
`ARCHITECTURE.md` 0). Paths are written relative to the Queen Bee work folder (the folder that
holds `cad/`, `concepts/`, `proposal/`, and `code/`). No local user paths, no email, no official field CAD and nothing
derived from it: game-manual field values only (section 5.7); `INTEGRATION.md` 7 bars field CAD from every repo.

## 1. The short version

1. **Two steps.** `tools/qbdata/extract.py` (local only, needs the CAD tree) reads the CAD and proposal files
   read-only and writes `data/queen-bee.json`. `tools/qbdata/emit.py` (pure, runs anywhere, CI included) reads only
   the committed `data/*.json` files and writes every generated file. CI cannot see the CAD, so it checks that the
   generated files match the committed JSON byte for byte.
2. **Every value is a record**: value, unit, frame, status (FINAL, LAYOUT, CHANGING, MEASURED, CONFLICT), flags
   (`verify`, `est`), source (file, key, how it was read, the file's SHA-256), and a note.
3. **Sources have a fixed order.** Team measurements (`measured.json`) beat the CAD; the CAD beats values a person
   carried by hand from a document (`carried.json`); those beat the concept JSON. User decisions (`decisions.json`)
   must **agree** with whichever source wins, or the value becomes CONFLICT.
4. **The CAD is read without running it.** A safe Python AST evaluator reads module constants from
   `cad/assemblies/*.py` (numbers, tuples, dicts, and simple math only). Pose math is a small pure-Python copy
   (`posemath.py`) that a local `--cad` mode checks against the CAD's own functions. Anything the evaluator cannot
   reach is carried by hand with a **witness** text that must still be in the source file, so a CAD edit near a
   carried value is caught.
5. **The generated Java** is `config/generated/QbConfig.java` (SI units with the unit in every name, plus degree twins
   for angles), `Ports.java`, `ClearanceMap.java`, and `FieldConfig.java`, plus the robot configuration XML,
   `docs/ports.md`, the robot block of `kinetic.project.json`, the Queen Bee POIs in `robot3d.json`, a golden-pose test
   fixture, and a human-readable `docs/config-report.md`.
6. **Three frames do most of the work**: the robot frame (floor, footprint center, +x forward), the turret frame (the
   robot frame turned by the turret angle about the turret axis and raised by the lift; at turret 0 its axes match the
   robot's), and the Queen Bee field frame (the Pedro frame in meters: red-audience corner at the walls' inside faces, +x toward the
   blue wall, +y away from the audience). Equations and known answers are in section 4.
7. **Hand-tuned values never live in the generated files.** They live in `QbTuning.java` (Kinetic tunables) or, for
   one-time physical measurements, in `data/measured.json`. Tunables whose meaning depends on CAD geometry carry a
   `@TunedAgainst` stamp, and a test fails when the geometry under them changes.
8. **Twenty named checks fail the build when the CAD and the code disagree** (section 11): byte-equal generated
   files, stale inputs, witness texts, the wiring join, invariants, golden poses within 0.01 mm, POIs within 2.54 mm,
   the Kinetic robot block, stale shot surfaces and legs, tuning ceilings, and the CAD-approval gate.
9. **Budgets:** extract under 5 s (static) and under 90 s (`--cad`) [est]; emit under 2 s; the CI config job under
   60 s; config JUnit tests under 2 s; about 260 JSON records and about 420 Java constants [est]; zero allocation at
   run time (constants are inlined; tables are read through accessors).

## 2. Capability tags for this piece

| Capability | Tag | Why, and the Kinetic piece |
|---|---|---|
| Extract, emit, `QbConfig`, `Ports`, `FieldConfig`, `ClearanceMap`, golden poses, all checks | BUILD | Robot-specific data pipeline; Kinetic has no CAD-to-code generator and none is planned for robot geometry in this form. Kinetic stays generic. |
| Robot block of `kinetic.project.json` (size, track, wheelbase, wheel, motor, mass, tracking offset, mechanisms, provenance) | INTEGRATE ("Alliance flip, project and robot config", SHIPPED v1.8.x, `ROADMAP.md` 3 Paths, `KineticRobotConfig`, Stable) | Emit writes Queen Bee's numbers into Kinetic's existing file format (`KRobotConfig` in the pinned `protocol.ts`; `auto/KineticRobotConfig.java` keeps unknown keys as extras, so the file round-trips), so Kinetic's planner, collision checks, and Drive Tuning use the CAD numbers. Fields in 9.7. |
| `Kinetic.setRobotExtents(front, rear, left, right)` | INTEGRATE (`ROADMAP.md` 3 Drive, SHIPPED Stable; `INTEGRATION.md` 4.1; beta test KB-36) | Called once in `KineticSetup` from `QbConfig.Size`. Inches from "the point its pose names" (pinned `Kinetic.java`), sent as `meta.robot` {w, l, front, rear, left, right}; the last of `setRobotSize` and `setRobotExtents` wins. Queen Bee's pose point is the footprint center, so all four are 8.898 in (452 mm / 2). |
| `@KineticTunable` on `QbTuning`, `exclude` for generated geometry | INTEGRATE (`Kinetic.tunables(...)`, `INTEGRATION.md` 1.1; facts from the pinned `KineticTunable.java` and `core/Tunables.java` in 10.2) | Generated classes are `static final` and never registered; the pinned `Tunables` skips `static final` fields anyway ("javac copies the value into the code"), so a generated value can never show as tunable. |
| POIs in `robot3d.json`, read with `KineticRobot.poi` | INTEGRATE (pinned `lib/qb-prerelease`, item/r3d); the app's 3D pages WAIT 1.9.0 | Emit updates only Queen Bee's named POIs (and writes a POIs-only file, `model: null`, when none exists; 9.7); a JUnit test compares them with `QbConfig`. POIs that follow a component stay request G2. |
| R105 expansion envelope in the robot block (`robot.envelope`) | Data: INTEGRATE (the pinned `protocol.ts` already defines `KRobotEnvelope`; the Java side keeps it as an extra). The app's expansion-limit check: WAIT 1.10.0 (item/practice2; beta test KB-54) | Emit always writes it (9.7); no capability flag is needed, so `kinetic_caps.json` is dropped. Queen Bee's own R105 interlock in code stays BUILD (safety). |
| A config hash on saved tunables, so values saved against older geometry are ignored | BUILD (request G24; Kinetic: PROPOSE, 2.x suggested); the tuning override count and list are BUILD too (request G25: Kinetic says its 1.10.0 settings snapshot is a Device Tester snapshot and does not cover them; the Kinetic Competition Mode OpMode already shows the list at INIT) | Queen Bee's own `@TunedAgainst` stamps (section 10.4) and the Robot Check tuning-snapshot step. |

## 3. The pipeline and its files

```mermaid
flowchart LR
  subgraph LOCAL["Local only (needs the CAD tree, never in CI)"]
    CAD["cad/assemblies/*.py, cad/test/layout/clashes.json,\ncad/assemblies/wiring.py, cad/out/code_export.json (requested)"]
    DOC["concepts/concept-H.json, proposal/h/*.md,\ncad/LAYOUT-REPORT.md (witness texts only)"]
    EX["tools/qbdata/extract.py\n(safe AST reader, posemath, derive, wiring join)"]
    CAD --> EX
    DOC --> EX
  end
  CJ["data/carried.json (hand)"] --> EX
  EX --> QJ["data/queen-bee.json (committed)"]
  subgraph REPO["In the repo (CI can run all of this)"]
    QJ --> EM["tools/qbdata/emit.py"]
    CJ --> EM
    DJ["data/decisions.json (hand)"] --> EM
    MJ["data/measured.json (hand)"] --> EM
    FJ["data/field.json (hand)"] --> EM
    LJ["data/fieldlab.json (FieldLab)"] --> EM
    EM --> G1["config/generated/QbConfig.java"]
    EM --> G2["config/generated/Ports.java,\nrobot-config/QueenBee.xml, docs/ports.md"]
    EM --> G3["config/generated/ClearanceMap.java"]
    EM --> G4["config/generated/FieldConfig.java"]
    EM --> G5["assets/kinetic/kinetic.project.json (robot block)\nassets/kinetic/robot/robot3d.json (Queen Bee POIs)"]
    EM --> G6["test fixture GoldenPoses.java"]
    EM --> G7["docs/config-report.md"]
    G1 --> GR["Gradle buildShotSurface, buildLegs\n(hash-stamped assets)"]
    G5 --> GR
  end
```

| File | Written by | Read by | Committed | Notes |
|---|---|---|---|---|
| `data/queen-bee.json` | `extract.py` only | `emit.py` | Yes | The CAD snapshot: one record per value, plus input hashes and the CAD file list |
| `data/carried.json` | People | `extract.py` (witness check), `emit.py` | Yes | Values a person read from a file the evaluator cannot reach, each with a witness |
| `data/decisions.json` | People (user decisions, with ids) | `emit.py` | Yes | Decision values, CAD variant choices, and the approval flag (only the user flips it) |
| `data/measured.json` | People (the team's measurements) | `emit.py` | Yes | Win over the CAD; each records date, method, uncertainty, and the CAD value it was compared with |
| `data/field.json` | People | `emit.py` | Yes | Game-manual field values, with [MEASURE] defaults until the team measures its field (section 5.7) |
| `data/fieldlab.json` | FieldLab export (M2) | `emit.py`, sim | Yes | Transaction costs, CPU factor, loop histogram, Limelight latency, HIVE tag poses per tilt state |
| `tools/qbdata/*.py`, `manifest.py`, `devices.py`, `stale.json` | People | extract, emit | Yes | The generator itself; standard library only (Python 3.11 or newer) |
| Generated files (section 9) | `emit.py` only | Robot, sim, tests, Kinetic, booklet | Yes | Header "GENERATED ... Do not edit."; LF line endings; byte-stable |

**Gradle never runs Python.** The generated files are committed, so a student with only Android Studio can build.
CI runs `emit.py --check`; an optional Gradle task `checkConfig` runs the same check for anyone with Python.

## 4. Frames and units

### 4.1 Units

| Where | Lengths | Angles | Mass | Time | Notes |
|---|---|---|---|---|---|
| CAD files and `data/*.json` | mm | deg | g | s | As the CAD writes them; every record has a `unit` field |
| Java (`QbConfig`, `FieldConfig`, all logic) | m | rad, plus a `_DEG` twin for every angle | kg | s | Unit suffix on every name (section 9.2); the twin comes from the same JSON number |
| Pedro, Kinetic, ported StarterBot routes | in | Pedro: rad. Kinetic: rad on the wire, except `HeadingDeg`, tx, ty, bearing, tagYaw, mechanism-view angles, the `pathfindTo` rotationDeg, vision detection yaw, pitch, roll, and rh, and Auto Builder files (in, deg, s) (`INTEGRATION.md` 4.1); the robot block's `mechanisms[].headingDeg` and `robot3d.json` POI angles are deg | lb in the Kinetic robot block (`massLb`; `moiLbIn2` in lb in^2; pinned `KineticRobotConfig`: "inches, degrees, pounds") | s | Only through `FieldFrames` (field) and `KineticSetup` (robot block), each with known-answer tests |
| Encoders | counts | | | | Ratios are pure numbers; each ratio is applied in exactly one class (`ARCHITECTURE.md` section 4) |

Emit converts mm to m by dividing by 1000 and deg to rad with `math.radians`, then writes the shortest decimal that
round-trips (`repr(float)`). Java parses that literal to the same double, so the Java number equals the Python
number bit for bit. `ConfigMetaTest` checks every `_RAD` and `_DEG` pair agree within 1e-12.

### 4.2 Robot frame (R)

Origin on the floor (tile top, z 0) at the center of the 452 x 452 mm footprint. **+x forward** (the intake end),
**+y left**, **+z up**. Angles are counterclockwise seen from above. This is the frame of every CAD file, so robot-frame
points copy straight from the CAD after mm to m.

- The **tracking point** (the point Pinpoint reports and Pedro follows) is the robot origin. The Pinpoint pod offsets
  are measured from it (section 5.5.2).
- The **wheel-pattern center** is (-47.5, 0) mm, not the origin: a turn in place swings the footprint center on a
  47.5 mm circle. `MecanumMath` and the sim use the four wheel positions, never a centered box.

### 4.3 Turret frame (T)

The turret frame is **the robot frame turned by the turret angle theta about the turret axis, and raised by the lift
height h**. At theta = 0 and h = 0 its axes line up with the robot's, and its origin is the turret axis on the floor:
(AX_x, AX_y, 0) = (-100, 0, 0) mm. So a turret-frame point is simply "the CAD point at turret 0 and lift 0, minus the
axis in x and y". z stays the CAD z at lift 0.

```
p_R = (AX_x, AX_y, h) + Rz(theta) * p_T          Rz(theta) = [[cos, -sin, 0], [sin, cos, 0], [0, 0, 1]]
p_T = p_CAD(theta = 0, h = 0) - (AX_x, AX_y, 0)
```

This is the CAD's own `shooter_parts.turret_matrix(turret, lift)` (`T(0, 0, lift) @ rotation about the axis`), and
the golden-pose test (check C8) holds the Java copy to it.

- **theta** is counterclockwise seen from above. **theta = 0 shoots -x** (backward). The shot heading is
  `180 deg + theta` in the robot frame and `psi + theta + 180 deg` in the field frame (psi = robot heading).
- Travel: hard stops at -200 and +200 deg (the -200 deg stop is the hand-set ZERO stop, user decision 16), soft
  limits +/-190 deg. theta = +/-180 deg shoots forward over the intake.
- Encoder: `theta_deg = ZERO_STOP_DEG + dir * (raw - offset) / COUNTS_PER_DEG`, with `ZERO_STOP_DEG = -200`,
  `COUNTS_PER_DEG = 8192 * 2.75 / 360 = 62.578` [VERIFY V2 counts], and `dir` from `measured.json`. Only `Turret`
  applies this (`ARCHITECTURE.md` 6.5).
- Lift: `h_mm = dir * (raw - offset) / COUNTS_PER_MM`, 0 on the bottom hard stop, `COUNTS_PER_MM = 384.5 / 80 =
  4.806` [VERIFY].

### 4.4 Hood, float, and the release point (S plane)

The shooter is drawn in the turret frame's x-z plane (y = 0 is the ball's path center [VERIFY]). The numbers below
are robot-frame x and z at turret 0 and lift 0, as the CAD writes them; subtract the axis x (-100) to get turret-frame
x. The hood pivots on the main shaft S = (-172, 399) mm (turret-frame x -72). The CAD's `hood_matrix(alpha)` turns the hood about the y axis through S by `-(80 - alpha)`
deg; `float_matrix(f)` turns the float arm about jackshaft J (on the hood) by `24.07 * f / 27` deg.

**Launch elevation alpha** is the angle of the ball's exit above the shot direction (-x_T at the turret). Hard stops
45 and 80 deg, soft limits 46 and 79. **The release model [est]:**

```
R(alpha, f) = hood(alpha) o float(f) applied to the roller axle at rest R0 = (-52.8, 420) mm     (x-z plane)
u = (R - S) / |R - S|                 line of centers, main shaft to top roller
g = |R - S| - r_main - r_roller       pinch gap (r_main 36, r_roller 24; 61.04 mm at rest)
C = S + (r_main + g / 2) * u          ball center at release: mid-gap on the line of centers
n = (-u_z, u_x)                       exit direction (90 deg from u, pointing up and along -x)
alpha_geom = atan2(n_z, -n_x)         actual launch elevation
```

Known answers at f = 0 (rest): angle of u at stow = atan2(21, 119.2) = 9.992 deg, so alpha_geom = alpha + 0.008 deg.
The release center C, turret frame at lift 0: alpha 80 gives (-6.49, 410.54) mm, alpha 62.5 gives (-12.99, 429.71),
alpha 45 gives (-24.96, 446.03). The concept's "release height 425 to 446" (`concept-H.md` section 1) matches at 45 deg
and differs by about 15 mm at 80 deg, because the concept measured a different point; the generator reports that
difference as a WARN (tolerance 25 mm) and the slow-motion shot video procedure sets `RELEASE_OFFSET_ALONG_M` and
`RELEASE_OFFSET_UP_M` in `QbTuning`.

The float differs by ball: POLLEN f_P and NECTAR f_N = 20.4 mm (`spec-shooter.md` sections 3.1 and 5) [VERIFY: bench
squeeze test]. A NECTAR's float tilts the line of centers, so **alpha_geom differs from the hood angle for NECTAR**.
The generator writes one release table per ball type (section 9.3), and the solver inverts the table (wanted elevation
to hood angle) per ball. `ShotGeometryTest` checks each table is strictly increasing in alpha (so it can be inverted)
and that the POLLEN table stays within 0.5 deg of alpha.

### 4.5 Camera frames

**Limelight 3A (on shooter plate L, decision 8b).** Lens at turret 0, lift 0: robot (-99.9, 95.0, 424.95) mm, so
turret frame (+0.1, +95.0, 424.95). Looks along the shot (yaw 180 deg in the robot frame at turret 0), **pitched 36 deg
up**, roll 90 deg (portrait, USB-C end down [VERIFY the image rotation setting]). The body center is 5.0 mm outboard of
the lens (y 100.0), so decision 8b's "fixed 100 mm offset" matches the body, and the lens (what the math needs) is
95.0 in the CAD. **The code constant for the lens lateral offset is the user's fixed 100 mm (decision 8b)**; the
CAD's 95.0 is shown only as a note in the config report, and the mount calibration checks the 100 mm and warns if it
disagrees (check C13, WARNING); the constant changes only if the user says so (section 12; `ARCHITECTURE.md` 13 and
24 item 7).

Rather than fix a rotation order in words, the camera frame is pinned by known answers that both Python and Java must
reproduce (`FramesKnownAnswerTest`): at theta = 0 and h = 0, a point 1 m along the optical axis is at turret frame
`(0.1 - 1000 cos 36, 95.0, 424.95 + 1000 sin 36)` mm = (-808.917, 95.0, 1012.735) mm; the image "up" direction
(portrait) is the turret frame's +y side [VERIFY against the Limelight UI and the first bench frame].

The camera's field pose each frame follows the chain `field <- robot (fused pose at capture time) <- turret (theta at
capture time) <- lift (h at capture time) <- camera (QbConfig)`. If MegaTag2 is used, it is fed the camera heading
`psi + theta + 180 deg` through `Limelight3A.updateRobotOrientation(yawDeg)` and read back with
`LLResult.getBotpose_MT2()` (both in the SDK 12.0 Hardware library). Which way that yaw's zero points depends on the
uploaded field map [MEASURE: beta test KB-40, the `.fmap` frame axes].

**Front webcam.** Body center (200, 0, 352) mm robot frame, yaw 0, pitched 50 deg down (`concept-H.json`
`extrinsics.webcam`), CHANGING; lens [VERIFY].

### 4.6 Sensor rays

Each wall sensor is a ray in the robot frame: origin = lens point L, direction d (front +x, left +y, right -y, rear
-x), full cone 25 deg (half-angle 12.5 deg). Predicted reading against a wall plane with inward normal n_w and offset c
(n_w . p = c on the wall face): `r = (c - n_w . L_F) / (n_w . d_F)`, used only when `n_w . d_F <= -cos(15 deg)` (near
square) and r is inside the clean range. Robot-face inset = 226 - 210 = 16 mm (front, rear) and 226 - 205 = 21 mm
(sides). S3 (left pocket) is a ray from (116, 154, 40) mm along +x.

### 4.7 Field frames

| Frame | Origin | Axes | Units | Used by |
|---|---|---|---|---|
| **Queen Bee field (F)** | Red-alliance-wall and audience-wall corner at the **walls' inside faces**, on the tile top | +x toward the blue alliance wall, +y away from the audience, +z up; heading psi counterclockwise from +x | m, rad | All Queen Bee logic |
| Pedro / team / Kinetic | Same corner and axes | Same | in, rad (Pedro) | Pedro follower, ported routes, `Kinetic.setFieldFrame("pedro")`: origin at the red-alliance-wall and audience corner, +x toward blue, headings CCW with 0 = +x (`INTEGRATION.md` 4.1; pinned `Kinetic.java` `setFieldFrame` and `auto/KineticFrames.java`). Kinetic's text says "0..144 in"; Queen Bee's project file sets `fieldSizeIn` = S (`field.size`), and `FieldFrames` uses S/2, never a literal 72 (they agree only while S is the manual's nominal 144 in) |
| Field center | Field center on the tile top | +x toward blue, +y away from the audience | mm | Local `check_field.py` printout only |
| FTC SDK field frame (Kinetic `ftc`) | Field center | +x toward the audience, +y from the red wall toward blue: `x_p = y_f + S/2`, `y_p = S/2 - x_f`, `h_p = h_f - 90 deg` (`INTEGRATION.md` 4.1; pinned `KineticFrames.toPedro`) | in or m | AprilTag library outputs and Limelight poses, tagged `ftc` by the adapters and converted only in `FieldFrames`. The Limelight botpose axes follow the uploaded field map [MEASURE: KB-40] |

```
x_F[m] = (x_c[mm] + S[mm]/2) / 1000          y_F likewise (x_c from the field center);  x_pedro[in] = x_F / 0.0254
field size L = S = field.size (wall inside face to inside face; manual 9.2 nominal 144 in, [MEASURE])
  bottom-rail faces are field.railInset inside the walls' faces ([MEASURE]; 0 until measured)
alliance flip (point reflection): (x, y, psi) -> (L - x, L - y, psi + pi)
  = Kinetic's allianceFlip "rotate180" (pinned KineticFrames: x' = S - x, y' = S - y, r' = r + 180)
robot point to field: p_F = (x_r, y_r) + Rz(psi) * p_R_xy;  z_F = z_R (tile top = floor)
```

Which wall plane: wall sensors aim at the **wall panel** (their beams at z 256 and 153.5 must hit the clear panel,
checked when `field.wallTop` is measured, `docs/FIELD-MEASURE.md`); contact anchors use the **bottom rail face**
(`field.railInset` inside the wall face), which the robot touches first.

### 4.8 Known answers (both Python and Java tests use these)

The lens rows are given at the CAD value (lateral 95.0 mm). Because the code constant is the user's fixed 100 mm
(4.5), `FramesKnownAnswerTest` and `CameraChainTest` also run them at 100 mm: theta 0 gives (-99.9, 100.0,
424.95); theta +90, h 150 gives (-200.0, 0.1, 574.95); theta -200 gives (-134.296, -93.935, 424.95); theta +180 gives
(-100.1, -100.0, 424.95) mm. The golden-pose check C8 compares the CAD record (95.0), never the code constant.

| Case | Input | Expected |
|---|---|---|
| Lens, turret frame to robot | theta 0, h 0 | (-99.9, 95.0, 424.95) mm |
| Lens | theta +90 deg, h 150 | (-195.0, 0.1, 574.95) mm |
| Lens | theta -200 deg (zero stop), h 0 | (-132.586, -89.237, 424.95) mm |
| Lens | theta +180 deg, h 0 | (-100.1, -95.0, 424.95) mm |
| Shot heading, robot frame | theta 0 / -200 / +180 | 180 / -20 / 0 deg (wrapped to -180..180) |
| Release center, POLLEN, turret frame | alpha 80 / 45, lift 0 | (-6.49, 410.54) / (-24.96, 446.03) mm |
| Front sensor lens to field | robot at (1.0, 2.0) m, psi 90 deg | (1.000, 2.210) m |
| Field center to F (synthetic) | x_c -1700.0 mm, half size 1800.0 mm | 100.0 mm; 254.0 mm = 10.0 in |
| Alliance flip (synthetic) | (10.0, 20.0) in, psi 0, S 100 in | (90.0, 80.0) in, psi 180 deg; in Java the `FieldConfig` red-wall FLOWER flips onto the blue-wall one |
| Counts | turret, lift | 62.578 counts/deg; 4.806 counts/mm |
| Drive | wheel 104 mm at 312 rpm | 1.699 m/s free (66.89 in/s) |
| Accel caps | 0.328 g, 0.284 g | 3.2166 m/s^2 (126.6 in/s^2), 2.7851 m/s^2 (109.6 in/s^2) |

```mermaid
flowchart LR
  F["Field F (m, red-audience corner)"] -->|"(x_r, y_r, psi): fused pose"| R["Robot R (floor, footprint center)"]
  R -->|"axis (-100, 0) mm, lift h, turret theta"| T["Turret T"]
  T -->|"hood alpha about S, float f about J"| S["Shooter plane: release C, exit n"]
  T -->|"lens (0.1, 95.0, 424.95) mm, pitch 36, roll 90"| C["Limelight camera"]
  R -->|"lens L, direction d, 25 deg cone"| W["Wall sensor rays"]
  F -->|"- S/2 (local printout only)"| O["Field-center frame (mm)"]
  F -->|"/0.0254"| P["Pedro and Kinetic (in)"]
```

## 5. Inputs

### 5.1 Source layers and who wins

| Layer | File | Holds | Wins over |
|---|---|---|---|
| L0 | `data/measured.json` | The team's measurements on the real robot or parts | Everything below, for physical facts |
| L1 | CAD: `cad/assemblies/*.py` constants (AST), the CAD pose functions (`--cad` mode or `cad/out/code_export.json`), `cad/test/layout/clashes.json`, `cad/assemblies/wiring.py` `CABLES` | Geometry, ratios from tooth counts, ports, mass, size | L2, L3 |
| L2 | `data/carried.json` | Values a person read from a CAD or proposal file the evaluator cannot reach, or a vendor datasheet | L3 |
| L3 | `concepts/concept-H.json` (allowlisted keys only) | A few structured values not yet in the layout CAD (webcam pose, Pinpoint offsets as a cross-check) | Nothing |
| Agree | `data/decisions.json` | The user's decisions (caps, cap mass, Limelight pitch and mount, zero stop, CAD variants, approval) | Never wins: a decision value that differs from the winning source makes the record CONFLICT |
| Field | `data/field.json`, `data/fieldlab.json` | Measured field dimensions; FieldLab results | Separate key space (`field.*`, `fieldlab.*`) |

Rules:
- A decision-only value (for example the TeleOp acceleration caps, which no CAD file holds) comes from
  `decisions.json` with status FINAL.
- A measured value that differs from the CAD by more than the tolerance (2 mm, 1 deg, or 2%) must say which CAD value
  it was compared with (`ack_cad`). If the CAD has moved since, emit fails (check C6): the team re-measures or updates
  `ack_cad`. A CAD change never silently overwrites a measurement, and a measurement never silently hides a CAD change.

### 5.2 Allowlist and blocklist

- **Allowlist** (extract opens nothing else): `cad/assemblies/*.py` (read as text, never imported in static mode),
  `cad/test/layout/clashes.json`, `cad/layout_plan.json`, `cad/out/code_export.json` (when it exists),
  `cad/LAYOUT-REPORT.md`, `cad/WIRING-PLAN.md`, `cad/CABLE-WRAP.md`, `concepts/concept-H.json`,
  `concepts/concept-H.md`, `proposal/h/*.md`, `proposal/h/flower-alt/*.md`, `proposal/h/sensor-shroud/*.md`.
- **Blocklist** (extract refuses and exits 2): `cad/vendor/andymark/**`, `proposal/h/field/field_official.json`,
  `proposal/h/field/tools/**`, `render/field_model.json`, `concepts/flower-H.json` (superseded by
  `data/field.json`), any `*.step`, `*.stl`, `*.glb`, `*.npy`, `*.npz`.
- `tools/qbdata/check_field.py` is local only and print only: it prints `data/field.json` in frame F, the field-center
  frame, and Pedro inches, with MEASURE beside the unmeasured defaults, for comparing against field measurements. It
  opens nothing outside `data/`, writes nothing, and CI never runs it.

### 5.3 Source kinds (how each record is read)

| Kind | Form in `manifest.py` | How |
|---|---|---|
| `ast` | `ast("cad/assemblies/turret.py", "STOP_DEG")`, with an optional path `["axle", 2]` | Safe evaluator (5.4) over the module's top-level assignments, in file order |
| `json` | `json("cad/test/layout/clashes.json", "mass.stowed.total_g")`, list items picked by a field match (`size[check~"R102 start"]`) | Standard `json` module |
| `wiring` | `wiring("W-DRV-FL")` | `CABLES` list read by the safe evaluator (the `C(...)` calls hold only literals), joined with `devices.py` (5.6) |
| `cad_call` | `cad_call("shooter.ll_extrinsics", "lens_lift0")` | `--cad` mode imports the CAD module under the CAD's own Python; otherwise read from `cad/out/code_export.json`; otherwise the record's `fallback` (a carried value) with a WARN |
| `derived` | `derived("turret.countsPerDeg", f, ["turret.encoderCountsPerRev", "turret.ringTeeth", "turret.pinionTeeth"])` | A small pure function in `derive.py`; its inputs are listed so the report shows why it changed |
| `carried` | key in `carried.json` | Value plus a witness regex that must match the named source file (check C4) |
| `decision` | key in `decisions.json` | Agreement check against the winning source (check C7) |
| `concept` | `concept("extrinsics.webcam.center")` | Allowlisted concept-H.json paths only; any key on the stale list is refused |

### 5.4 The safe evaluator

`tools/qbdata/safe_eval.py` walks each CAD module's top-level `Assign` and `AnnAssign` nodes in order and keeps a
table of names it could evaluate. Allowed: number and string constants; tuples, lists, and dicts (literals and
`dict(...)` with keyword arguments); names already in the table; unary `-` and `+`; binary `+ - * / // ** %`; calls to
`math.sin cos tan atan2 radians degrees sqrt hypot pi`, `round`, `abs`, `min`, `max`, `float`, `int`, `tuple`,
`list`; `tuple(<expr> for k in range(n))` and the same over a literal tuple; subscripts of evaluated values; and tuple
unpacking (`HOOD_STOW, HOOD_MIN = 80.0, 45.0`). Anything else (attribute calls, other function calls, comprehensions
over unknown names, `Path`, `np.*`) marks that name UNREACHABLE; asking the manifest for an UNREACHABLE name is an error
that says "use cad_call or carried". Time: about 0.1 s per file [est].

**CAD variant switches.** The CAD picks variants from environment variables with the pattern
`os.environ.get("QB_X", "d").strip().lower() or "d"`. The evaluator recognizes exactly this pattern, returns the
default `d`, and records the variant. Today: `QB_LL = plate_l` (`turret.py`, `shooter.py`), `QB_R21 = b` and
`QB_M09 = merged` (`shooter.py`), `QB_U3 = e` (`electronics.py`). `decisions.json` lists the decided variant for each;
a different default in the CAD is a CONFLICT (check C7). In `--cad` mode extract clears every `QB_*` variable before
importing, so the CAD runs its defaults.

### 5.5 Every value, its file, and its key

Status today in the last column. Java names are in section 9; JSON keys are `group.name`. Paths start at the work
folder. "LR" = `cad/LAYOUT-REPORT.md`, "WP" = `cad/WIRING-PLAN.md`, "SS" = `proposal/h/spec-shooter.md`, "CH" =
`concepts/concept-H.md`, "CJ" = `concepts/concept-H.json`, "SE" = `proposal/h/flower-alt/FLOWER-SHOVEL-EVAL.md`, "GR" =
`proposal/h/flower-alt/gravity-ramp-shovel.md`, "SR" = `proposal/h/sensor-shroud/SENSOR-SHROUD.md`, "clashes" =
`cad/test/layout/clashes.json`.

#### 5.5.1 Size and mass

| Key | Value now | Unit | Kind: source and key | Status |
|---|---|---|---|---|
| `size.startBox` | 452.0, 452.0, 455.2 | mm | json: clashes `size[check~"R102 start"][0]` hi - lo | LAYOUT |
| `size.startMargins` | 2.6, 2.6, 2.0 | mm | json: same entry `margins` | LAYOUT |
| `size.shieldFace` | 226.0 | mm | derived: half of `size.startBox` x and y (clashes `lo`/`hi`) | LAYOUT |
| `size.playLength`, `playWidth`, `playHeight` | 602.3, 452.0, 683.7 | mm | json: clashes `size[check~"R105 in play"][0]` | CHANGING (shovel v2 sets a new front reach [WAIT SHOVEL-SPEC-v2]; the v1 estimate was about 536 mm) |
| `size.turretSweepRadius` | 130.93 | mm | json: clashes `size[check~"full turret sweep"].radius` | LAYOUT |
| `size.turretSweepLimit` | 131.3 | mm | carried: LR section 7, witness `131\.3` | LAYOUT |
| `size.ruleStartCube`, `ruleMaxLength`, `ruleMaxWidth`, `ruleMaxHeight` | 457.2, 609.6, 457.2, 736.6 | mm | carried: `research/01-biobuzz-rules.md` R102, R105 (18 x 24 x 29 in in play; unchanged in TU13, `MANUAL-TU13.md` 3) | FINAL |
| `mass.total` | 22,147.1 | g | json: clashes `mass.stowed.total_g` | LAYOUT |
| `mass.cgStowed`, `mass.cgDeployed` | (-17.9, -2.5, 181.4), (-10.1, -0.3, 209.5) | mm | json: clashes `mass.stowed.cg_mm`, `mass.deployed.cg_mm` | LAYOUT |
| `mass.module.<name>` (12 modules) | e.g. turret 1,391.6 g at (-107.2, -0.1, 277.8) | g, mm | json: clashes `mass.stowed.modules.<name>` | LAYOUT (`flower_tool` is the retired rake: excluded from the Java, kept in the report) |
| `mass.cap` | 20,000 | g | decision 1 (2026-12-09) | FINAL |
| `mass.liftCarried` | 3,538 | g | cad_call (requested in `code_export.json` `carriers.lift.mass_g`); fallback carried: CJ `mass_plan` "Lift-carried (H)" | LAYOUT [est] |
| `mass.yawInertia` | 0.75 | kg m^2 | cad_call (`code_export.json` `inertia.izz`); fallback carried [est] upper bound (uniform 452 mm square) | [est] |

#### 5.5.2 Drive and odometry

| Key | Value now | Unit | Kind: source and key | Status |
|---|---|---|---|---|
| `drive.wheelDiameter`, `wheelWidth` | 104.0, 40.0 | mm | ast: `drive_corner_fl.py` `DEFAULTS["wheel_d"]`, `["wheel_w"]` | FINAL (part); rolling diameter [MEASURE] |
| `drive.frontAxle` | 65.0, 188.0, 52.0 | mm | ast: `drive_corner_fl.py` `DEFAULTS["axle"]` | LAYOUT |
| `drive.rearAxleXz` | -160.0, 52.0 | mm | carried: `drive_parts.py`, witness `-160` near `rear_axle` | LAYOUT |
| `drive.wheelPositions` (FL, BL, FR, BR) | (65, 188), (-160, 188), (65, -188), (-160, -188) | mm | derived (mirror in y) | LAYOUT |
| `drive.trackWidth`, `wheelbase`, `patternCenter` | 376, 225, (-47.5, 0) | mm | derived | LAYOUT |
| `drive.beltTeethFront`, `beltTeethRear`, `motorToWheel` | 72, 55, 1.0 (24T:24T) | count | ast: `DEFAULTS["belt_teeth"]`; ast `drive_parts.py` `REAR_BELT_TEETH`; carried 24T:24T | LAYOUT |
| `drive.motorRpm`, `drive.motorPart` | 312, "5203-2402-0019" | rpm | carried: CJ actuators "Drive FL", witness `312 rpm` | FINAL (confirm after weighing) |
| `drive.freeSpeed` | 1.699 | m/s | derived | [est] |
| `drive.accelCapLiftDown`, `accelCapLiftUp` | 0.328, 0.284 | g | decision U-6 (2026-12-11); LR section 15 as witness | FINAL (ceilings) |
| `drive.tipThreshold.*` (6) | stowed 0.457 fwd, 0.783 rear, 1.02 side; deployed 0.358, 0.716, 0.895 | g | carried: LR section 8 | LAYOUT [est] |
| `odometry.podForwardCenter` | -120.0, -84.0 | mm | ast: `drive.py` `POD_FWD_C` | CHANGING (R19 b) |
| `odometry.podStrafeWheel` | -195.0, 0.0 | mm | ast: `drive.py` `POD_STRAFE_WHEEL` | CHANGING (R19 b) |
| `odometry.xPodOffset` | -84.0 | mm | derived: `podForwardCenter[1]` (goBILDA: how far left of the tracking point the forward pod is); cross-check concept CJ `extrinsics.pinpoint_pods.x_pod_offset_mm` | CHANGING, then [MEASURE] (spin test) |
| `odometry.yPodOffset` | -195.0 | mm | derived: `podStrafeWheel[0]` (how far forward the strafe pod is); cross-check CJ `y_pod_offset_mm` | CHANGING, then [MEASURE] |
| `odometry.pinpointCenter` | -167.0, -80.0, 15.0 | mm | ast: `electronics.py` `PINPOINT_C` | LAYOUT |
| `odometry.podKind` | "goBILDA 4-bar pod" | text | carried: `drive.py` comment at `POD_FWD_C` | FINAL; SDK preset `GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD` (SDK 12.0 Hardware library) |
| `imu.hubFlip` | true | bool | ast: `electronics.py` `HUB_FLIP["L"]` | LAYOUT |
| `imu.logoFacing`, `imu.usbFacing` | RIGHT, UP | enum | derived from `electronics.py` `CH`, `HUB_FLIP` (outboard face at y +140, turned 180 deg) | LAYOUT [VERIFY on the hub] |

#### 5.5.3 Turret

| Key | Value now | Unit | Kind: source and key | Status |
|---|---|---|---|---|
| `turret.axis` | -100.0, 0.0 | mm | ast: `turret.py` `AX` | LAYOUT |
| `turret.housingZ` | 255.0 | mm | ast: `turret.py` `Z_HOUSING` | LAYOUT |
| `turret.ringPitchRadius`, `pinionPitchRadius`, `meshRadius` | 70.4, 25.6, 96.0 | mm | ast: `RING_PITCH_R`, `PINION_PITCH_R`, `MESH_R` | FINAL |
| `turret.ringTeeth`, `pinionTeeth`, `ratio` | 176, 64, 2.75 | count | derived: teeth = 2 x pitch radius / 0.8 (MOD 0.8, carried witness `0\.8 \* 176`) | FINAL |
| `turret.pinionAngles` | A 135, B 225 | deg | ast: `PINION_DEG` | FINAL |
| `turret.encoderGearAngle` | 0.0 | deg | ast: `ENC_DEG` | FINAL |
| `turret.hardStop` | 200.0 | deg | ast: `STOP_DEG` | FINAL |
| `turret.softLimit` | 190.0 | deg | ast: `SOFT_DEG` | FINAL |
| `turret.zeroStop` | -200.0 | deg | decision 16 (hand-set on the -200 stop, no motion in INIT); must equal `-turret.hardStop` | FINAL |
| `turret.idleTrackLimit` | 185.0 | deg | carried: SS section 7, witness `185` | FINAL (limit) |
| `turret.encoderCountsPerRev` | 8192 | count | carried: SS section 7 (written for the V1) | [VERIFY for the V2 REV-11-3174] |
| `turret.countsPerDeg` | 62.578 | count/deg | derived | [VERIFY] (follows the counts) |
| `turret.servoTopSpeed` | 300 | deg/s | carried: SS section 7 | [est] |
| `turret.wrapSpareMin` | 26 | deg | carried: LR section 12 | LAYOUT |
| `turret.rotatingMass` | 1,391.6 + 1,840.8 | g | derived from `mass.module.turret`, `.shooter` | LAYOUT |

#### 5.5.4 Shooter and hood

| Key | Value now | Unit | Kind: source and key | Status |
|---|---|---|---|---|
| `shooter.motorPart`, `motorCountsPerRev` | "5203-2402-0001", 28 | count | carried: CJ actuators "Flywheel", SS section 2 | FINAL |
| `shooter.motorPulleyTeeth`, `mainPulleyTeeth` | 16, 24 | count | carried: `shooter.py`, witnesses `3417-4008-0016` and `3417-4008-0024` | LAYOUT (SS's 1:1 is STALE) |
| `shooter.mainPerMotor`, `mainCountsPerRev` | 0.6667, 42 | ratio, count | derived | LAYOUT |
| `shooter.mainShaft` | -172.0, 399.0 | mm (x, z) | ast: `shooter_parts.py` `SHAFT` | LAYOUT |
| `shooter.mainWheelDiameter` | 72 | mm | carried: `shooter.py` witness `3613-0014-0072` | CHANGING (R21 a or b) |
| `shooter.flywheelDiameter`, `flywheelY` | 82, -49.0 | mm | carried witness `3628-0032-0082`; ast `FLY_Y` | LAYOUT |
| `shooter.rollerRest` | -52.8, 420.0 | mm (x, z) | ast: `shooter.py` `ROLLER_XZ` | LAYOUT |
| `shooter.rollerDiameter` | 48 | mm | carried: witness `3613-4008-0048` | LAYOUT |
| `shooter.gearG1Teeth`, `gearG2Teeth` | 36, 40 | count | carried: `shooter.py` witness `36 \* 0\.8, 40 \* 0\.8` | LAYOUT |
| `shooter.rollerPerMain`, `surfaceRatio` | 1.35, 0.900 (the CAD's 16T pulley R); **1.20, 0.800 once the CAD integration pass fits the 18T** (decision S3, `SHOT-PHYSICS.md` 5.8) | ratio | carried: SS section 4, then the CAD export; check: `surfaceRatio = rollerPerMain x 48 / 72` within 0.005 | CHANGING (S3: the 18T decided 2026-12-12; the CAD still shows the 16T); spin [VERIFY on video] |
| `shooter.inertiaMain` | 3.05e-4 | kg m^2 | carried: SS section 6 | [est] (recompute at 16:24) |
| `shooter.restGap` | 61.04 | mm | derived (4.4) | LAYOUT |
| `shooter.floatMax`, `floatDegAtMax` | 27.0, 24.07 | mm, deg | ast: `shooter_parts.py` `FLOAT_DEG_27`; carried 27 (`float_matrix` range) | LAYOUT |
| `shooter.floatPollen`, `floatNectar` | 0.0, 20.4 | mm | carried: SS sections 3.1 and 5 | [VERIFY: bench squeeze test] |
| `shooter.hoodK`, `hoodJ`, `hoodPhiStow` | (30.4, 0), (150.4, 0), -14.66 | mm, deg | ast: `shooter_parts.py` `HOOD_K`, `HOOD_J`, `PHI_STOW` | LAYOUT |
| `hood.stopHigh`, `hood.stopLow` | 80.0, 45.0 | deg | ast: `shooter_parts.py` `HOOD_STOW, HOOD_MIN` | FINAL |
| `hood.softHigh`, `hood.softLow` | 79.0, 46.0 | deg | carried: CJ actuators "Hood", witness `46` | FINAL |
| `hood.sectorPitchRadius`, `pinionPitchDiameter`, `ratio` | 78.0, 39.0, 4.0 | mm, ratio | ast: `shooter.py` `SECTOR_R[1]`, `PINION_PD`; derived ratio | LAYOUT |
| `shot.release.<ball>.<alpha>` (2 x 36 rows) | section 4.4 | mm, deg | derived (`posemath.py`); cad_call cross-check in `--cad` mode | LAYOUT [est] |
| `shot.releaseConceptZ` | 425 to 446 | mm | carried: CH section 1 (WARN-level cross-check only) | LAYOUT |

#### 5.5.5 Limelight and webcam

| Key | Value now | Unit | Kind: source and key | Status |
|---|---|---|---|---|
| `limelight.lens` | -99.9, 95.0, 424.95 (robot, turret 0, lift 0) | mm | cad_call: `shooter.ll_extrinsics()["lens_lift0"]`; fallback carried LR section 15, witness `95\.0 mm` | LAYOUT |
| `limelight.bodyCenter` | -93.12, 100.0, 420.0 | mm | ast: `shooter.py` `LLP_CENTER` | LAYOUT |
| `limelight.lensLocal` | -0.02, 5.0, 8.4 | mm | ast: `shooter.py` `LL_LENS_LOCAL` (vendor STEP) | FINAL (vendor) |
| `limelight.pitch` | 36.0 | deg | ast: `shooter.py` `LL_PITCH`; decision 8b must agree | FINAL |
| `limelight.yawAtTurret0`, `roll` | 180.0, 90.0 | deg | cad_call `ll_extrinsics()` `yaw_deg`, `roll_deg`; fallback carried | FINAL; image rotation [VERIFY] |
| `limelight.mount` | plate_l | variant | ast variant `QB_LL`; decision 8b | FINAL |
| `limelight.bodyOffsetDecision` | 100.0 | mm | decision 8b ("fixed 100 mm offset") | FINAL; check C13 ties it to the lens |
| `webcam.center`, `yaw`, `pitch` | (200, 0, 352), 0, -50 | mm, deg | concept: CJ `extrinsics.webcam` | CHANGING; lens [VERIFY] |

#### 5.5.6 Lift

| Key | Value now | Unit | Kind: source and key | Status |
|---|---|---|---|---|
| `lift.travel` | 150.0 | mm | ast: `lift.py` `TRAVEL` | FINAL |
| `lift.deckZ` | 249.0, 255.0 | mm | ast: `Z_DECK` | LAYOUT |
| `lift.motorAxis`, `motorPart` | (50.0, 230.0), "5203-2402-0014" | mm | ast: `MOTOR_C`; carried CJ actuators "Lift" | LAYOUT |
| `lift.mmPerPulleyTurn` | 80 | mm | carried: CH section 2.4 (16T HTD5) | LAYOUT |
| `lift.motorCountsPerRev` | 384.5 | count | carried: SS section 8 | [VERIFY goBILDA] |
| `lift.countsPerMm` | 4.806 | count/mm | derived | [VERIFY] |
| `lift.softLow`, `lift.softHigh` | 2.0, 148.0 (CJ) vs 0.0, 146.0 (CH 2.4) | mm | carried, both | **CONFLICT** (interim 2 and 148; section 12) |
| `lift.freeSpeed` | 580 | mm/s | carried: CH 2.4 | [est] |

#### 5.5.7 Indexer

| Key | Value now | Unit | Kind: source and key | Status |
|---|---|---|---|---|
| `indexer.motorPart`, `motorRpm` | "5203-2402-0003", 1,620 | rpm | carried: CJ actuators "Indexer" | LAYOUT |
| `indexer.laneShaft`, `columnShaft` | (42, 113), (-66, 60) | mm | ast: `indexer.py` `LANE_SHAFT`, `COL_SHAFT` | LAYOUT |
| `indexer.kickerZ`, `columnTopZ` | 222.5, 247.0 | mm | ast: `KICK_Z`, `TOP` | LAYOUT |
| `indexer.gateSpline` | -2.0, -55.5, 204.5 | mm | ast: `GATE_SPLINE` | LAYOUT |
| `indexer.gateCrankRadius`, `gateStroke` | 34, 68 | mm | carried: `indexer.py` docstring, witness `34 mm crank` | LAYOUT |
| `indexer.gateFingerZ` | 202.0, 208.0 | mm | ast: `FINGER_Z` | LAYOUT |
| `indexer.ballSpeed` | 4.07 | m/s | carried: CH 2.3 | FINAL as designed |
| `indexer.s1Lens` | 50, (left wall), 47.5 | mm | carried: CJ sensors S1 | LAYOUT |
| `indexer.s2Beam` | -134, +/-53, 150 | mm | carried: `indexer.py` S2 mates | LAYOUT |
| `indexer.cadencePollen`, `cadenceNectar` | 0.35, 0.5 | s | carried: CH 2.6 | [est] |

#### 5.5.8 Intake

| Key | Value now | Unit | Kind: source and key | Status |
|---|---|---|---|---|
| `intake.motorPart`, `motorRpm` | "5203-2402-0005", 1,150 | rpm | carried: CJ actuators "Intake" | FINAL |
| `intake.jackshaftToRollerTeeth` | 20, 40 (belt 57T) | count | ast: `intake.py` `RL_N1, RL_N2, RL_BELT_T` | LAYOUT |
| `intake.rollerDiameter`, `rollerRpm`, `rollerSurfaceSpeed` | 96, 575, 2.89 | mm, rpm, m/s | carried 96; derived the rest | LAYOUT |
| `intake.s3Center`, `s3LensX` | (111.5, 154.0, 40.0), 116 | mm | ast: `S3_C`; derived lens face | LAYOUT |
| `intake.vectorWheelZ` | 38.0, 56.0 | mm | ast: `VEC_Z` | LAYOUT |
| `intake.visorHeights` | none (dropped) | mm | was carried from `intake.py` docstring, CH 2.2 | RETIRED: the visor retired with shovel v2; its servo port drives the escapement |

#### 5.5.9 FLOWER shovel v2 (not in the CAD yet; every value [WAIT SHOVEL-SPEC-v2])

The shovel is being redesigned (the user, 2026-12-13): full robot width, on front-corner pivots, FLOWER only, never a
floor scoop (`ARCHITECTURE.md` 10.2). The keys below are the v1 gravity-ramp blade's. They stay only as placeholders,
so the generator and its tests run, and each is replaced from `proposal/h/shovel-v2/SHOVEL-SPEC-v2.md` (and later the
CAD export) when that spec exists; no v1 number is carried into the v2 shovel. The v2 keys are expected to cover the
pivot axis, the STOW and FLOWER-side poses, the feedback map, the dock stop and its tolerances, the drain time, and the
front reach; their names and values come from the spec.

| Key | Value now | Unit | Source | Status |
|---|---|---|---|---|
| `shovel.insertUndersideZ`, `tipX` | v1: 11.73, 310 | mm | GR "poses" (v1 blade) | CHANGING (v1 placeholder) [WAIT SHOVEL-SPEC-v2] |
| `shovel.tiltNominal` | v1: 10 | deg | SE section 1 (v1 drain tilt) | CHANGING (v1 placeholder) [WAIT SHOVEL-SPEC-v2] |
| `shovel.tiltMin`, `shovel.tiltMax` | v1: 4, 16 | deg | decision (2026-12-11, for the v1 blade: tunable 4 to 16 without reprinting) | v1 decision; re-confirm for v2 [WAIT SHOVEL-SPEC-v2] |
| `shovel.dockSlowSpeed`, `dockSlowDistance` | v1: 0.2 to 0.25, 80 | m/s, mm | SE section 7 | CHANGING (v1 placeholder) [WAIT SHOVEL-SPEC-v2] |
| `shovel.dockLateralTol`, `dockYawTol` | v1: 10, 2 | mm, deg | SE section 7 | CHANGING (v1 placeholder) [WAIT SHOVEL-SPEC-v2] |
| `shovel.secondsPerFlower` | v1: 3.1 | s | SE | [est] (v1 placeholder) [WAIT SHOVEL-SPEC-v2] |

#### 5.5.10 Wall sensors and lights

| Key | Value now | Unit | Kind: source and key | Status |
|---|---|---|---|---|
| `wall.<front,left,right,rear>.lens` | (210, 0, 256), (0, 205, 256), (0, -205, 256), (-210, 0, 153.5) | mm | ast: `chassis.py` `WALL_LENS` | LAYOUT |
| `wall.<name>.direction` | +x, +y, -y, -x | unit vector | derived from the lens's non-zero axis; check C12 | LAYOUT |
| `wall.coneFull` | 25 | deg | carried: SR | FINAL (part) |
| `wall.cleanRange` | 253 (front, left, right), 280 (rear) | mm | carried: SR, LR section 15 | LAYOUT |
| `wall.window` | 15 (front, rear), 20 (sides) | mm | carried: user decision (rear 15), notes | LAYOUT |
| `wall.analogFullScaleMm`, `analogFullScaleV` | 1000, 3.3 | mm, V | carried: SR table (goBILDA 3124 analog) | [VERIFY on the bench] |
| `wall.inset.<name>` | 16, 21, 21, 16 | mm | derived: `size.shieldFace` - lens | LAYOUT |
| `lights.ledXy` | -34.0, 182.0 | mm | ast: `electronics.py` `LED_XY` | LAYOUT |
| `lights.colorPositions` | off 0.0 ... white 1.0 (11 values) | servo position | carried: the StarterBot's goBILDA color table (read only) | FINAL (vendor) [VERIFY on the Queen Bee unit: beta test KB-14] |

### 5.6 Ports: the wiring join

The port map comes from `cad/assemblies/wiring.py` `CABLES` (one `C(id, text, end_a, end_b, kind, ...)` per cable,
all literals). The hub-port end is parsed from text like `CH M0`, `EH S1`, `CH A3`, `CH I2C2`, `CH D3`, `CH E0`,
`CH USB3`. Config names are a code decision, so they live in `tools/qbdata/devices.py`, keyed by cable id:

| Cable id | Hub port | Config name | XML element | Java type | Note |
|---|---|---|---|---|---|
| W-DRV-FL, -BL, -FR, -BR | CH M0 to M3 | `frontLeft`, `backLeft`, `frontRight`, `backRight` | `goBILDA5202SeriesMotor` | `DcMotorEx` | Drive encoders not wired |
| W-TUR-ENC | CH E0 | (read through `frontLeft`) | none | encoder of `frontLeft` | `Ports.TURRET_ENCODER_MOTOR = "frontLeft"` |
| W-FLY-PWR, W-FLY-ENC | EH M0, E0 | `flywheel` | `goBILDA5202SeriesMotor` | `DcMotorEx` | |
| W-LIFT-*, W-INT-*, W-IDX-* | EH M1/E1, M2/E2, M3/E3 | `lift`, `intake`, `indexer` | `goBILDA5202SeriesMotor` | `DcMotorEx` | |
| W-SPM-IN1, IN2 | CH S0, S1 | `turretA`, `turretB` | `ContinuousRotationServo` | `CRServo` | Through SPM 1, 2 |
| W-SPM-IN3 | CH S2 | `hood` | `Servo` | `Servo` | SPM 3 |
| W-GATE-SRV | CH S3 | `gate` | **`ContinuousRotationServo`** | `CRServo` | The draft XML's `Servo` is wrong: the crank turns full circles |
| W-SPM-IN4 | CH S4 | **`escapement`** | `Servo` | `Servo` | SPM 4 to the indexer's escapement Axon (W-ESC-SRV, J-IDX-ESC); `renamed_from: visor` |
| W-LED | CH S5 | `led` | `Servo` | `Servo` | PWM color |
| W-SPM-IN5 (CAD name "FLOWER swing") | EH S0 | **`shovel`** | `Servo` | `Servo` | Renamed for the shovel; `renamed_from: flowerSwing` (the v2 actuator and port [WAIT SHOVEL-SPEC-v2]) |
| W-SPM-IN6, W-BOLT-FB (CAD "FLOWER bolt") | EH S1, EH A2 | none | none | none | `retired: true` (free with the shovel): WARN until the CAD drops them |
| W-S3, W-HOOD-FB, W-WALL-L | CH A0, A2, A3 | `s3Laser`, `hoodFeedback`, `wallLeft` | `AnalogInput` | `AnalogInput` | CH A1 is free (the visor feedback W-VISOR-FB retired with the visor) |
| W-SWING-FB, W-WALL-R, W-WALL-B | EH A0, A1, A3 | `shovelFeedback`, `wallRight`, `wallRear` | `AnalogInput` | `AnalogInput` | |
| W-S2-RX | CH D3 | `s2Beam` | `DigitalDevice` | `DigitalChannel` | |
| W-S2-TX | CH D4-5 | none (power only) | none | none | CHANGING: R16 (a) moves it to an EH digital port |
| W-S1, W-WALL-F, W-PINPOINT | CH I2C1, I2C2, I2C3 | `s1Color`, `wallFront`, `pinpoint` | `RevColorSensorV3`, `REV_VL53L0X_RANGE_SENSOR` (the SDK 12.0 tag of `Rev2mDistanceSensor`), `goBILDAPinpoint` (the tag of `GoBildaPinpointDriver`) | as named | Each alone on its bus |
| (internal) | CH I2C0 | `imu` | `ControlHubImuBHI260AP` (an SDK 12.0 tag; which IMU chip this Control Hub has [VERIFY on the hub: older hubs have the BNO055]) | `IMU` | No cable; carried in `devices.py` |
| W-LL-USB, W-CAM-USB | CH USB3, USB2 | `limelight`, `Webcam 1` | added by Scan on the Driver Station (serial numbers) | `Limelight3A`, `WebcamName` | Not in the XML body; listed in its header comment |

The join rules (check C5): every CAD cable that ends on a hub port has a `devices.py` row; every row has a CAD cable
(or is marked `internal`); no hub port is used twice; the XML element fits the port kind (motor, servo, analog,
digital, I2C); per-hub counts stay at or under 4 motors, 4 encoders, 6 servos, 4 analog ports (two channels per Y lead
are separate config entries on ports 0 to 3), 8 digital, 4 I2C buses; SPM channels at or under 6; config names are
unique Java identifiers (or a quoted camera name). A retired device still wired in the CAD is a WARN, not an error,
so the shovel rename does not block the build while the CAD catches up.

### 5.7 Field values and FieldLab values

**Rule (decision 2026-12-14, "Use manual values").** `data/field.json` holds **game-manual field values only**, each
with a source line: Competition Manual TU13 (cited by section, for example "Competition Manual TU13 9.7"), a Team
Update (TU01's correction to Figure 9-10), or an official FIRST field document (the Field Acceptance Checklist, FAC, and
the Event Field Setup Guide, EFG). Where the manual gives no exact value, the key carries the flag `measure`, a default
derived from manual numbers (or, where the manual gives nothing to derive from, a planning placeholder the note labels
as such: `field.wallTop` and the FLOWER tile-seam positions), and a note that starts with `[MEASURE` and states the
derivation; the team measures it on
its own full field (`docs/FIELD-MEASURE.md`) and replaces the default with a dated team measurement. Until then the code
reports it: `FieldConfig.UNMEASURED_COUNT` and `unmeasuredKey(i)` list the keys, and the health report shows one
`field <key> [MEASURE]` placeholder for each. **Dimensions measured from the official field CAD, or from anything
measured in it, never enter a tracked file** (data, generated code, Java, Python, tests, comments, or docs): they stay in
the local project folder outside the repo, and `check_public.py` fails on them wherever that local inventory exists. A
test may use a synthetic number only if it is clearly not a field dimension. No meshes, no polygons with more than 4
corners, no arrays over 8 numbers, at most 150 numbers in the file; `check_public.py` enforces this (check C17).

Values in mm, frame F (4.7); S = `field.size`. M = a [MEASURE] key with a default (manual-derived, or a labeled placeholder).

| Group | Keys, values, and sources |
|---|---|
| Perimeter | `field.size` 3657.6 (144 in, 9.2) M; `field.railInset` 0.0 (9.2 gives one wall plane) M; `field.wallTop` 304.8 (no manual value: a round 12 in planning bound) M; `field.tilePitch` 609.6 (24 in, 9.2) M |
| FLOWERs (4) | `flower.axisFromWall` 50.8 (half the 4 in top opening, 9.7; a lower bound) M; `flower.redWallAxis` (50.8, 1219.2) and `flower.audienceAxis` (2438.4, 50.8) (the tile seams 2 and 4 tiles from the corner, 24 in tiles, 9.2; the seam placement is an assumption) M, the blue pair by the half turn (4.7 flip); `flower.bracketAlongWall` 8 in (the 4 in opening plus 2 in each side, 9.7 and twice the 9.1 tolerance; long on purpose) M; `flower.basePlateTop` 10.16 (lower ring 0.4 in, 9.7) M; `flower.ringUnderside` 90.17 (3.55 in from the tile, 9.7: the lower reading) M; `flower.topOpening` 101.6 (4 in, 9.7); `flower.topRingTop` 546.1 (21.5 in, 9.7; FAC 1.7) |
| HIVE | `hive.pivotZ` 1116.33 (43.95 in, 9.6), pivot axis along the field's x at the center line; `hive.redCenterX` 1514.729 and `hive.blueCenterX` 2142.871 (S/2 -/+ 49.46/4 in: the 49.46 in frame centered, each HIVE in its half, 9.6) M; `hive.lowestCellZ` 777.24 (30.6 in, TU01); `hive.aimOut` 391.16 (15.4 in = 18.8/2 + 12/2, 9.6) M; `hive.aimZ` 1536.7 (60.5 in = the 53.5 in lip, FAC 1.13, + 14/2) M; `hive.tagRowUp` (391.16, 1237.615) and `hive.tagRowDown` (391.16, 946.785) (z midway between the pivot and the lip, and between the lowest point and the pivot) M |
| Zones | `zone.loadingRed` (0, 279.4, 2451.1, 3035.3): x 0 to 11 in (9.3, FAC 3.4), y 96.5 to 119.5 in (the 23 in zone centered on TILE A5, EFG 8.3) M; `zone.gardenRed` (0, 584.2, 0, 50.8): 23 x 2 in in the corner (9.3, FAC 3.5 to 3.8) M. Blue is the half-turn copy |
| Pieces | `piece.pollenDiameter` 71.12 (2.8 in), `piece.nectarDiameter` 91.44 (3.6 in), nominal (9.8); the team's own measurements go in `measured.json` and win |
| Tags | `tag.idFirst` (30, 34, 38, 42): red rear, red audience, blue audience, blue rear, four IDs each (9.9; order within a group [VERIFY], KB-38); `tag.offsetAlong` (63.5, 190.5): the 20 in CELL width in four equal slots (9.6, 9.9) M |

AprilTag poses per HIVE tilt state come from FieldLab (`data/fieldlab.json`, `ARCHITECTURE.md` 17), measured on the
team's field; the manual gives the IDs and the 3.25 in tag size only. Emit writes the field values into
`FieldConfig.java` (section 9.5), marks each [MEASURE] key in its Javadoc, and adds a Measure column to
`docs/config-report.md`.

### 5.8 The stale list

`tools/qbdata/stale.json` lists every source key known to be out of date. The
manifest may not point at one (check C3), and the extract prints the replacement:

| File and key | Why it is stale | Use instead |
|---|---|---|
| CJ `extrinsics.wall_*`, CJ sensors text (12 mm holes, tubes, 5 deg cones) | Before the midline move and the windows | `chassis.py` `WALL_LENS`, SR |
| CJ `extrinsics.limelight` (lens -100, 100, 425) | Body point, not the lens | `ll_extrinsics()` |
| CJ `extrinsics.s3` (119, 160, 40) | Moved | `intake.py` `S3_C` |
| CJ actuators "FLOWER swing", "FLOWER bolt"; CJ `flower_tool`; `cad/assemblies/flower_tool.py` | Swing-rake retired | Shovel records (5.5.9) |
| SS section 2 and 6 (flywheel 1:1, 28 counts per main turn, spin-up) | Before the 16T:24T belt | `shooter.py` pulleys |
| SS section 7 (S4 switch, Through Bore V1) | S4 dropped; V2 part | `turret.py`, decision 16 |
| CH 2.2 intake drive (16T:16T belt, 24T:48T) | Miter drive, 20T:40T | `intake.py` |
| `concepts/flower-H.json` FLOWER heights | Superseded by `data/field.json` (manual values, [MEASURE] items) | `field.json` |
| Draft `QueenBeeConstants` (17.1 kg cap, Y pod -168) | Old | `mass.cap`, `odometry.yPodOffset` |

## 6. The data files

### 6.1 `data/queen-bee.json` (written only by extract)

```json
{
  "schema": 1,
  "generator": {"extract": "1.0", "mode": "static", "manifest_sha256": "…", "posemath_sha256": "…"},
  "inputs": {
    "carried_sha256": "…",
    "files": {"cad/assemblies/turret.py": {"sha256": "…", "bytes": 48113, "mtime": "2026-12-11"}}
  },
  "variants": {"QB_LL": "plate_l", "QB_R21": "b", "QB_M09": "merged", "QB_U3": "e"},
  "cad_stage": "LAYOUT",
  "values": {
    "turret.hardStop": {
      "value": 200.0, "unit": "deg", "frame": null, "status": "FINAL", "flags": [],
      "source": {"kind": "ast", "file": "cad/assemblies/turret.py", "key": "STOP_DEG"},
      "note": "floating shoe; the -200 deg stop is the ZERO stop"
    },
    "limelight.lens": {
      "value": [-99.9, 95.0, 424.95], "unit": "mm", "frame": "robot@turret0,lift0", "kind": "point3",
      "status": "LAYOUT", "flags": ["verify"],
      "source": {"kind": "carried", "file": "cad/LAYOUT-REPORT.md", "witness": "95\\.0 mm", "fallback_for": "cad_call shooter.ll_extrinsics"}
    }
  },
  "golden": {"source": "posemath", "points": [{"pose": {"turret": -200, "lift": 0, "hood": 80, "float": 0}, "name": "limelight.lens", "robot_mm": [-132.586, -89.237, 424.95]}]},
  "conflicts": [{"key": "lift.softLow", "candidates": [[2.0, "CJ actuators Lift"], [0.0, "CH 2.4"]], "interim": 2.0, "why": "both ends off the stops"}],
  "report": {"unreachable_asked": [], "warnings": ["W-SPM-IN6 still wired in the CAD (retired)"]}
}
```

- Keys are sorted, numbers are written as the CAD wrote them (no rounding), and there is **no wall-clock time** in the
  file (only source mtimes), so two extracts of an unchanged CAD write the same bytes.
- `status` is one of FINAL, LAYOUT, CHANGING, MEASURED (emit sets it), CONFLICT. `flags` holds `verify` and `est`.
- Size about 120 to 200 KB [est].

### 6.2 `data/carried.json` (hand)

```json
{"schema": 1, "values": {
  "shooter.motorPulleyTeeth": {"value": 16, "unit": "count", "status": "LAYOUT",
    "file": "cad/assemblies/shooter.py", "witness": "3417-4008-0016",
    "note": "HTD5 16T on the flywheel motor; spec-shooter's 1:1 is stale"}
}}
```

A carried value needs `file` and `witness` unless it is a vendor datasheet value (then `url_text` names the document
without a link to a personal location, and `flags` must include `verify`).

### 6.3 `data/decisions.json` (hand; the approval flag is the user's alone)

```json
{"schema": 1,
 "approval": {"cad_approved": false, "approved_on": null, "stage": null, "design_frozen": false},
 "variants": {"QB_LL": "plate_l", "QB_R21": "b", "QB_M09": "merged", "QB_U3": "e"},
 "decisions": {
   "U-6": {"date": "2026-12-11", "what": "TeleOp acceleration caps (ceilings)",
           "values": {"drive.accelCapLiftDown": [0.328, "g"], "drive.accelCapLiftUp": [0.284, "g"]}},
   "8b":  {"date": "2026-12-11", "what": "Limelight on shooter plate L, 36 deg up, portrait, fixed 100 mm offset",
           "values": {"limelight.pitch": [36.0, "deg"], "limelight.mount": ["plate_l", "variant"],
                      "limelight.bodyOffsetDecision": [100.0, "mm"]}},
   "16":  {"date": "2026-12-09", "what": "Turret zeroed by hand on one hard stop; no homing in INIT",
           "values": {"turret.zeroStop": [-200.0, "deg"]}},
   "1":   {"date": "2026-12-09", "what": "Mass cap raised", "values": {"mass.cap": [20000, "g"]}},
   "shovel-tilt": {"date": "2026-12-11", "what": "Shovel tilt tunable on a real field without reprinting",
           "values": {"shovel.tiltMin": [4, "deg"], "shovel.tiltMax": [16, "deg"]}}
 }}
```

### 6.4 `data/measured.json` (hand)

```json
{"schema": 1, "values": {
  "odometry.yPodOffset": {"value": -193.8, "unit": "mm", "date": "2027-01-10", "by": "initials or role only",
    "method": "Pinpoint spin test, 10 turns each way (docs/procedures/pinpoint-offsets.md)",
    "uncertainty": 0.5, "ack_cad": -195.0},
  "directions.frontLeft": {"value": "REVERSE", "unit": "enum", "date": "…", "by": "…", "method": "Robot Check step 4"}
}}
```

- `by` holds initials or a team role, never a full name (the repo is public and the team has minors).
- Directions (every motor, servo, and encoder, and both Pinpoint pods) live here, not in `QbTuning`: they are
  physical facts measured once, and a wrong direction saved live from a laptop would stay active in a match (Kinetic
  risk R3). Until measured, emit uses the conventional defaults (left drive motors REVERSE) flagged `verify`.

### 6.5 `data/field.json` and `data/fieldlab.json`

`field.json` follows section 5.7, one record per named dimension (`value`, `unit`, `frame: "F"`, `source`).
`fieldlab.json` is written by the FieldLab export (M2): transaction costs per kind, the laptop-to-hub CPU factor, a
loop-period histogram, Limelight latency, shot-surface rebuild time, and HIVE tag poses per tilt state, each with the
date and the number of samples.

## 7. `extract.py` (local only)

**Steps.**
1. Load `manifest.py` (the list of records to produce) and `stale.json`; refuse any manifest entry on the stale list.
2. Hash every allowlisted file it will read (SHA-256); refuse any blocklisted path.
3. For each CAD module named in the manifest, run the safe evaluator once and cache its name table; read the variant
   switches.
4. Read JSON sources (`clashes.json`, `layout_plan.json`, `code_export.json` if present, concept allowlist).
5. Read `CABLES` and join with `devices.py` (5.6).
6. Read `carried.json`; check every witness regex matches its file (check C4).
7. In `--cad` mode only: run the CAD's own Python (the CAD tree's virtual environment) on a small driver that calls
   `shooter.ll_extrinsics()`, `shooter_parts.carrier_matrix(...)` at every pose in `turret.POSES` and `shooter.POSES`,
   and the lift-carrier mass, and writes a temporary JSON; compare `posemath.py` with the CAD's matrices (worst
   difference must be under 1e-6 mm, check C8a).
8. Run `derive.py` (ratios, counts, wheel geometry, pod offsets, sensor directions, IMU orientation, the release
   tables, golden points).
9. Build conflicts; write `data/queen-bee.json` with sorted keys and LF line endings.
10. Print the diff report against the previous `queen-bee.json` (key, old, new, source, status change) and write it to
    `build/qbdata/extract-report.md` (not committed; the commit message carries the short form).

**Command line.**

| Command | What it does | Exit codes |
|---|---|---|
| `python tools/qbdata/extract.py` | Static mode: AST, JSON, carried, derived; golden points from `posemath.py` | 0 ok; 1 a check failed; 2 a source is missing or blocklisted; 3 a stale key was asked for; 4 a witness is missing; 5 a name is UNREACHABLE |
| `... --cad` | Also runs the CAD's own functions; golden points from the CAD | Same, plus 6 if `posemath.py` disagrees with the CAD |
| `... --verify` | Re-reads the CAD and compares with the committed `queen-bee.json`; writes nothing | 0 same; 1 differs (lists the keys) |
| `... --root <work folder>` | Where `cad/` lives (default: the folder above `code/`) | |

**Budgets** [est]: static mode under 5 s on a laptop (about 15 files, about 0.1 s each to evaluate); `--cad` mode
under 90 s (importing CadQuery dominates); memory under 300 MB.

## 8. `emit.py` (CI-safe)

**Steps.**
1. Read `queen-bee.json`, `carried.json`, `decisions.json`, `measured.json`, `field.json`, and `fieldlab.json`
   (`kinetic_caps.json` is dropped: the envelope is always written, section 2); validate each against its schema (`tools/qbdata/schema.py`, standard library only).
2. Check `queen-bee.json.inputs.carried_sha256` equals the SHA-256 of `carried.json`, and the manifest hash equals the
   current `manifest.py` (check C2). If not: "carried.json or manifest.py changed since the last extract: run
   extract.py locally (it checks the witnesses)".
3. Merge by layer (5.1): measured over CAD over carried over concept; set status MEASURED where `measured.json` won;
   run the divergence check (C6) and the decision agreement check (C7).
4. Run the invariants that Python can check before writing (the same list as `QbConfigInvariantsTest`, so a broken
   value fails fast with a plain message; the Java test is still the authority).
5. Compute `CONFIG_HASH` (SHA-256 of the canonical merged value set: sorted keys, numbers as `repr`, first 16 hex
   digits shown) and `GEOMETRY_HASH` per stamp group (section 10.4).
6. Write the generated files (section 9) with fixed formatting, LF endings, and a header naming the inputs and their
   hashes (no date, so unchanged inputs give unchanged bytes).
7. Merge into `assets/kinetic/kinetic.project.json` (robot block only) and `robot3d.json` (Queen Bee POIs only)
   without touching other keys (section 9.7).
8. Write `docs/config-report.md`: every value with status, source, and the Java name; the placeholder list; the
   conflict list; a "what changed" section.

**Command line.**

| Command | What it does | Exit codes |
|---|---|---|
| `python tools/qbdata/emit.py` | Writes every generated file | 0 ok; 1 a check failed (message names the check id) |
| `... --check` | Writes nothing; compares what it would write with the committed files | 0 equal; 1 different (prints the first differing line of each file) |
| `... --approved` | Also runs the approval gate (check C20), as if `cad_approved` were true | 0 ok; 1 a match-critical value is still LAYOUT, CHANGING, CONFLICT, or `verify` |

**Budgets:** under 2 s; the CI config job (set up Python, Python tests, `emit.py --check`, `check_public.py`) under 60
s.

## 9. The generated files

### 9.1 Where they go

| File | Package or path | Contents |
|---|---|---|
| `QbConfig.java` | `org.firstinspires.ftc.teamcode.config.generated` | Every robot value, nested by subsystem (9.2), plus `ShotGeometry` tables and `Meta` |
| `Ports.java` | same | Config names, hub, port kind, port number, XML type, cable id, and the `ALL` table for `PortCheck` |
| `ClearanceMap.java` | same | Allowed (lift, turret, hood, shovel) cells as a bitset (9.6) |
| `FieldConfig.java` | same | Field dimensions in F (m), FLOWER and zone geometry, HIVE geometry, FieldLab tag poses per tilt state |
| `GoldenPoses.java` | `src/test/java/.../config/generated` | CAD (or posemath) points at named poses for the golden-pose test |
| `robot-config/QueenBee.xml` | `QueenBee/robot-config/` | The Robot Controller configuration (copy to the hub's FIRST folder and activate); the header comment carries `CONFIG_HASH` |
| `docs/ports.md` | `code/docs/` | Port tables per hub with heat-shrink cable ids (W-xxx), for the pit and the booklet |
| `kinetic.project.json` project keys (written now: `fieldSizeIn` = S from `field.size`, checked by `ProjectSyncTest`) and robot block (M6) | `TeamCode/src/main/assets/kinetic/` | Section 9.7 |
| `robot3d.json` Queen Bee POIs | `TeamCode/src/main/assets/kinetic/robot/` | Section 9.7 |
| `docs/config-report.md` | `code/docs/` | Human-readable list, placeholders, conflicts, changes |

All generated Java is pure (no FTC SDK, Android, or Pedro import), so the sim and JUnit use it; `ArchitectureTest`
already checks this for `config`.

### 9.2 `QbConfig.java`: layout and naming

- **Nested classes in robot order:** `Frame`, `Size`, `Mass`, `Drive`, `Odometry`, `Imu`, `Turret`, `Shooter`, `Hood`,
  `ShotGeometry`, `Limelight`, `Webcam`, `Lift`, `Indexer`, `Intake`, `Shovel`, `WallSensors`, `Lights`,
  `Directions`, `Meta`. A table of contents in the header names each class and which classes read it (the 9143 style).
- **Frames by class:** `Turret`, `Shooter`, `Hood`, `ShotGeometry`, and `Limelight` hold **turret-frame** points
  (section 4.3); every other class holds robot-frame points. Each point field's Javadoc says its frame; emit refuses a
  record whose `frame` disagrees with its class.
- **Names:** the JSON key's last part in UPPER_SNAKE plus the SI unit suffix: `_M`, `_RAD` (and a `_DEG` twin), `_S`,
  `_KG`, `_KG_M2`, `_MPS`, `_MPS2` (and a `_G` twin for the acceleration ceilings), `_V`, `_RATIO`, `_COUNTS_PER_REV`,
  `_COUNTS_PER_RAD` (and `_COUNTS_PER_DEG`), `_COUNTS_PER_M`, `_TEETH`. Points become three fields (`LENS_X_M`,
  `LENS_Y_M`, `LENS_Z_M`), never arrays, so code never indexes by number.
- **Every field** is `public static final` with a primitive or `String` value (so javac inlines it and nothing is
  read at run time), and a one-line Javadoc: the CAD number in its CAD unit, the status, the flags, and the source.
- **Tables** (release tables, color positions, clearance bits) are `private static final` arrays read through static
  methods that never allocate.
- **Size:** about 420 constants and about 2,500 lines [est], under 3,000 (a test fails above 3,000 so the class stays
  reviewable).

```java
// GENERATED by tools/qbdata/emit.py from data/queen-bee.json, carried.json, decisions.json, measured.json.
// Do not edit. CONFIG_HASH 3f9a1c07e2b4d815. CAD stage LAYOUT. 41 placeholders (see Meta and docs/config-report.md).
package org.firstinspires.ftc.teamcode.config.generated;

public final class QbConfig {
    private QbConfig() {}

    /** Turret: goBILDA 3208 gear-driven turret, two continuous 25-4 servos. Points: TURRET frame. Read by Turret,
     *  TurretZero, TurretRehome, RobotGeometry, ClearanceClamp. */
    public static final class Turret {
        private Turret() {}
        /** Turret axis x, robot frame. -100.0 mm. LAYOUT. cad/assemblies/turret.py#AX[0]. */
        public static final double AXIS_X_M = -0.1;
        /** Turret axis y, robot frame. 0.0 mm. LAYOUT. cad/assemblies/turret.py#AX[1]. */
        public static final double AXIS_Y_M = 0.0;
        /** Hard stops at +/-200.0 deg (the -200 deg stop is the ZERO stop). FINAL. turret.py#STOP_DEG. */
        public static final double HARD_STOP_RAD = 3.490658503988659;
        public static final double HARD_STOP_DEG = 200.0;
        /** Ring 176T over pinion 64T. FINAL. derived from turret.py#RING_PITCH_R, #PINION_PITCH_R. */
        public static final double RATIO = 2.75;
        /** 8192 counts per encoder turn x 2.75 / 2 pi. VERIFY (Through Bore V2 counts). derived. */
        public static final double COUNTS_PER_RAD = 3585.4425579742183;
        public static final double COUNTS_PER_DEG = 62.577777777777776;
    }

    /** Release tables per ball (section 4.4 of CONFIG-GEN.md). Points: TURRET frame at lift 0. LAYOUT, est. */
    public static final class ShotGeometry {
        private ShotGeometry() {}
        public static final int ROWS = 36;                 // hood 45 to 80 deg in 1 deg steps
        public static double hoodDeg(int row) { return 45.0 + row; }
        public static double pollenElevationRad(int row) { return POLLEN_ELEV_RAD[row]; }
        public static double pollenReleaseXM(int row) { return POLLEN_REL_X_M[row]; }
        public static double pollenReleaseZM(int row) { return POLLEN_REL_Z_M[row]; }
        // nectar...(row) likewise
        private static final double[] POLLEN_ELEV_RAD = { /* 36 values */ };
        private static final double[] POLLEN_REL_X_M = { /* 36 values */ };
        private static final double[] POLLEN_REL_Z_M = { /* 36 values */ };
    }

    public enum Status { FINAL, LAYOUT, CHANGING, MEASURED, CONFLICT }

    /** Facts about this config for HealthReport, the log header, and Robot Check. */
    public static final class Meta {
        private Meta() {}
        public static final String CONFIG_HASH = "3f9a1c07e2b4d815";
        public static final String CAD_STAGE = "LAYOUT";
        public static final boolean CAD_APPROVED = false;
        public static final int PLACEHOLDER_COUNT = 41;      // LAYOUT, CHANGING, CONFLICT, or verify, match-critical
        public static final int CONFLICT_COUNT = 1;
        public static String placeholderKey(int i) { return PLACEHOLDERS[i]; }
        private static final String[] PLACEHOLDERS = { "lift.softLow", "turret.encoderCountsPerRev", /* ... */ };
    }
}
```

### 9.3 `ShotGeometry` tables

Rows: hood angle 45 to 80 deg in 1 deg steps (36 rows) for each of POLLEN and NECTAR. Columns: `ELEV_RAD` (alpha_geom),
`REL_X_M` and `REL_Z_M` (release center, turret frame at lift 0), and `GAP_M` (pinch gap at that ball's float). The
solver adds the lift height to z, turns x and y by theta about the axis (4.3), and interpolates between rows (`Interp`,
no allocation). The inverse (wanted elevation to hood angle) uses the same table, which `ShotGeometryTest` proves is
strictly increasing.

### 9.4 `Ports.java`

```java
public final class Ports {
    public static final String FRONT_LEFT = "frontLeft";   // CH motor 0, cable W-DRV-FL, goBILDA5202SeriesMotor
    public static final String TURRET_ENCODER_MOTOR = FRONT_LEFT; // CH encoder 0, W-TUR-ENC (Through Bore)
    public static final String GATE = "gate";              // CH servo 3, W-GATE-SRV, ContinuousRotationServo
    public static final String SHOVEL = "shovel";          // EH servo 0 (SPM 5), W-SPM-IN5, Servo
    // ...
    public static final int COUNT = 31;
    public static String name(int i) { ... }  public static Hub hub(int i) { ... }  public static Kind kind(int i) { ... }
    public static int port(int i) { ... }      public static String cable(int i) { ... }
}
```

`HardwareParts` looks up only `Ports` names; a missing device becomes a no-op IO and a `HealthReport` line that names
the port and the cable label ("shovel not found: EH servo 0, cable W-SPM-IN5").

### 9.5 `FieldConfig.java`

Field size and wall planes (wall face and rail), FLOWER positions and heights, zone rectangles, HIVE geometry, nominal
piece sizes, the FieldLab tag poses per HIVE tilt state, and the [MEASURE] list (`UNMEASURED_COUNT`, `unmeasuredKey(i)`), all in F (meters, radians) for the RED alliance;
`game/FieldGeometry` (hand-written) applies the alliance flip once.

### 9.6 `ClearanceMap.java`

The grid (the 9143-A method, `ARCHITECTURE.md` 10.5): lift height 0 to 150 mm in 10 mm steps (16), turret angle -200 to
+200 deg in 5 deg steps (81), hood angle 45 to 80 deg in 5 deg steps (8), shovel pose STOW, INSERT, DRAIN (3; the v2 poses
[WAIT SHOVEL-SPEC-v2]; the visor axis went with the visor): one bit per cell, stored as a string literal decoded once into a
`long[]` at class load. A cell is allowed when the CAD finds every pair of parts 2.0 mm or more apart (rule 22) in every
pose inside the cell. `allowed(liftM, turretRad, hoodRad, shovel)` checks the cell and its neighbors (fails
closed between grid points).

**Source.** Requested from the CAD workflow as `code_export.json` `clearance` (section 15.3), computed by the CAD's
layout checker, which already poses every carrier. **Until then** emit builds the map from interim rules in
`carried.json` `clearance_interim`: shovel not STOW requires lift at or under 2 mm (the v1 visor rules went with the visor, retired with shovel
v2). All interim cells are status CHANGING.

### 9.7 Kinetic files

Sources: `KRobotConfig`, `KRobotEnvelope`, and `KMechanism` in the pinned `app/shared/protocol.ts`;
`auto/KineticRobotConfig.java`, `auto/KineticProject.java`, `core/AutoFiles.java`, and `KineticRobot.java` in the pinned
library; `app/shared/robot3d.ts` and `app/electron/cad/cadWorker.ts` on `item/r3d` (the 3D pages, WAIT 1.9.0).

**Robot block of `kinetic.project.json`.** Emit writes only the keys below, keeps every other key (Auto Builder and
Drive Tuning write them; the Java reader keeps unknown keys as extras, so nothing is lost), and never overwrites a
field whose `provenance` entry is `measured` unless `measured.json` holds the same key. On the robot the file is the
APK asset `kinetic/kinetic.project.json` or the storage copy `<storage>/autos/kinetic.project.json`; the newer copy wins
(pinned `AutoFiles`), and under `MATCH_LOCK` only the APK copy is used. The project keys emit owns besides the robot
block: `frame` `pedro`, `fieldSizeIn` = S from `field.size` (never the pinned default), `allianceFlip` `rotate180` (4.7), `defaultAlliance` `red`.

| Field | Value now | From |
|---|---|---|
| `widthIn`, `lengthIn` | 17.795, 17.795 | `size.startBox` / 25.4 (the frame, side to side and front to back) |
| `bumperIn` | 0 | no bumpers (FTC); added on every side, so 0 = the perimeter is the frame |
| `drivetrain` | `mecanum` | FINAL (`mecanum`, `xdrive`, `swerve`, or `tank`) |
| `trackWidthIn`, `wheelbaseIn`, `wheelDiameterIn` | 14.803, 8.858, 4.094 | drive records |
| `maxWheelSpeedIn` | 66.89 (free) | derived; in/s at the wheel surface, the physical speed cap; Drive Tuning's measured value wins once written |
| `motor` | `{rpm: 312, gearRatio: 1.0}` | `rpm` = the motor's output speed (the goBILDA 312 rpm gearmotor's output shaft), `gearRatio` = motor turns per wheel turn (the 24T:24T belt, 1.0); the pinned `KineticRobotConfig.motorWheelSpeedIn` = rpm / 60 x pi x d / gearRatio gives the same 66.89 in/s, which C18 checks |
| `massLb` | 48.83 (CAD 22,147 g, LAYOUT) | `mass.total`, or `measured.json` after weighing |
| `moiLbIn2` | null until `mass.yawInertia` comes from the CAD | lb in^2 |
| `trackingOffset` | `{xIn: 0, yIn: 0}` | "the pose point (odometry center) from the frame center"; Queen Bee's pose point is the footprint center (4.2) |
| `mechanisms[]` | `Intake mouth` (8.90, 0, 0 deg), `Turret axis` (-3.94, 0, 180 deg), `Wall front`, `Wall left`, `Wall right`, `Wall rear` | `{name, xIn, yIn, headingDeg}` from the frame center, x forward, y left. Emit keeps the `kinetic` object (the Mechanisms page's config) of any entry with the same name, and never touches an entry it did not write |
| `provenance` | a map from field name to `measured`, `datasheet`, `typed`, or `estimated`, for example `{"massLb": "estimated", "wheelDiameterIn": "datasheet"}` | per field from the record status: LAYOUT or CHANGING gives `estimated`, vendor FINAL gives `datasheet`, MEASURED gives `measured` |
| `envelope` | `{longAxis: "length", heightIn: 17.921, extensions: [...]}` | Always written (2). `heightIn` from `size.startBox` z (455.2 mm). Extensions: `{name: "Shovel", side: "front", mechanicalMaxIn: 5.917}` = (`size.playLength` - 452) / 25.4, CHANGING (the v2 shovel's reach [WAIT SHOVEL-SPEC-v2]; the v1 estimate was about 3.3 in); `{name: "Lift and hood", side: "up", mechanicalMaxIn: 8.996}` = (`size.playHeight` 683.7 - 455.2) / 25.4. Once the Mechanisms page has a `Lift` entry with a hand-swept calibration, the up extension names it (`mechanism: "Lift"`, `inPerUnit`, `baseIn`) and the typed number is dropped, because the measured travel is then the one source of reach. `softwareMaxIn` is never written: software stops do not count for R105 (`MANUAL-TU13.md` 3). The app's check is WAIT 1.10.0 (KB-54); the robot never reads the block |

`Kinetic.setRobotExtents(front, rear, left, right)` uses `QbConfig.Size.EXTENT_FRONT_M` and so on (226 mm each now)
converted to inches in `KineticSetup` (8.898 in each), measured from the pose point (2).

**POIs in `robot3d.json`** (format `kinetic.robot3d/1`; robot frame with the origin at the tracking point, the
odometry pose point, +X forward, +Y left, +Z up from the floor; inches and degrees; yaw counterclockwise from +X, pitch
up positive within -90 to 90, roll right-handed about the POI's forward axis). Emit writes the APK copy
`TeamCode/src/main/assets/kinetic/robot/robot3d.json`; the robot also reads `<storage>/robot/robot3d.json`, and the newer
copy wins (pinned `KineticRobot`; parsed once, unknown keys ignored, a bad value takes its default without hiding the
other POIs). `KineticRobot.poi(name)` finds a POI by name or by id.

| POI (id and name) | `type` | Point |
|---|---|---|
| `qb.limelight` | `camera` (with the `camera` block: field of view and resolution) | lens, pitch 36, roll 90 |
| `qb.wallFront`, `qb.wallLeft`, `qb.wallRight`, `qb.wallRear` | `sensor` | lens point L and ray direction (4.6) |
| `qb.shooterExit` | `shooterExit` | release center at hood 62.5, POLLEN |
| `qb.intakeMouth` | `intake` | intake mouth center |
| `qb.centerOfMass` | `centerOfMass` | CAD center of mass |

Emit updates only these ids and leaves the model, the components, and every other POI alone. If `robot3d.json` does not
exist yet, emit writes a **POIs-only file** (`model: null`, which the `item/r3d` format allows), so `KineticRobot.poi`
and beta test KB-13 work before any model is imported; a later model import keeps the file's POIs, components, and name
(`cadWorker.ts`: an existing sidecar keeps them, and a damaged one is never overwritten). A POI cannot follow a
component in the pinned format (components move model parts only), so turret-riding POIs (`qb.limelight`,
`qb.shooterExit`) are written at turret 0 and lift 0, and `RobotGeometry` moves them in code; POIs that follow a
component stay request G2.

## 10. Hand-tuned values

### 10.1 Which file holds what

| Kind of value | Lives in | Why | Changed by |
|---|---|---|---|
| Geometry, ratios, tooth counts, ports, travel, hard stops, sensor and camera poses, masses | `QbConfig` (generated) | The CAD knows them | The CAD, then extract and emit |
| Ceilings set by the user (acceleration caps, mass cap, shovel tilt range) | `QbConfig` (from `decisions.json`) | They bound tuning; tuning may not exceed them | The user |
| One-time physical measurements (pod offsets, wheel rolling diameter, ball mass and diameter, Limelight pose, wall insets, encoder counts, every direction) | `measured.json`, emitted into `QbConfig` (status MEASURED) | Measured once, never changed in a match, reviewed in a pull request | The team, with method and date |
| Behavior values (gains, feedforward, gates, thresholds, timeouts, speed tapers, servo maps, shot-model coefficients, the starting wall-sensor gate and median window, `DISABLE_` flags) | `QbTuning.java` (`@KineticTunable`, hand-written) | Tuned on the robot and in the sim | Kinetic live tuning, then Write to code |
| Field dimensions | `field.json`, emitted into `FieldConfig` | Measured, not tuned | People |

### 10.2 `QbTuning` rules

- Kinetic template rules: `public static`, not `final`, one field per line, a plain literal on the right (so **Write
  to code** can change only the value), `@KineticTunable(label, units, min, max, step, description, role,
  whileRunning)`, and a MEASURE, VERIFY, or TUNE mark in the comment. Facts from the pinned `KineticTunable.java` and
  `core/Tunables.java`: the elements are `label`, `units`, `min`, `max`, `step`, `description`, `role`, `whileRunning`
  (default true), and `exclude` (default false); on a class only `label`, `description`, and `exclude` are used
  (`exclude` leaves the class and its nested classes out); **the robot enforces the range**, and a saved value outside
  it is ignored at start with a warning; `whileRunning = false` refuses change, save, and revert while an OpMode is
  RUNNING (used for turret and lift limits, servo maps, and every `DISABLE_` flag); an invalid annotation never throws,
  it is logged once and the field is published without a range (so `TuningCeilingsTest`, not the annotation, is the
  guard); and `static final` fields are skipped ("remove 'final' to tune it"). Only `QbTuning` is registered
  (`Kinetic.tunables(QbTuning.class)`, `INTEGRATION.md` 1.1); `QbConfig`, `FieldConfig`, `Ports`, and `ClearanceMap`
  are never registered, and are `static final` as a second guard.
- **Ranges sit inside the config.** Every tunable that has a physical bound names it, and `TuningCeilingsTest` fails
  otherwise: turret soft limits and idle track limit inside `Turret.HARD_STOP_DEG`; hood soft limits inside 45 to 80
  deg; lift soft limits inside 0 to `Lift.TRAVEL_M`; the TeleOp caps at or under `Drive.ACCEL_CAP_LIFT_DOWN_G` and
  `_UP_G`; the shovel poses inside their ceilings (the v1 tilt range 4 to 16 deg until SHOVEL-SPEC-v2 replaces it); flywheel speed under the derived free speed of the main shaft.
- **Starting values** come from the sources (for example exit-speed factor 0.80,
  Cd 0.5, idle 1,500 rpm, wall gate 30 mm, median window 5, Limelight fix age 100 ms) and carry TUNE.
- `TuningShadow` keeps a primitive copy of every field and logs any change at its loop (`ARCHITECTURE.md` 13); a test
  fails if `TuningShadow` and `QbTuning` drift apart.
- Shot-model inputs that feed the shot surface (Cd, CL, efficiencies, spin factor, release offsets) are part of the
  surface header hash with the `QbConfig` values it reads (`ARCHITECTURE.md` 9.3).

### 10.3 The starting list (names indicative; the full list is written in M0)

| Group | Tunables |
|---|---|
| Turret | position loop gains, speed taper (90 deg/s within 30 deg of a limit), jump-watch threshold; re-home (decision A5, `ARCHITECTURE.md` 7.3): `REHOME_POWER_MAX` 0.2, fast 120 deg/s and slow 20 deg/s, stall rule (under 30 counts in 0.15 s after 0.2 s, held 0.15 s), predicted-stop window 15 deg, back-off to -185 deg, tag residual limit 3 deg; the stop angle -200.0 deg is a `QbConfig` value from the CAD, not a tunable |
| Shooter | flywheel kS, kV, kA, kP; at-speed band (2% and 3%); idle speed; hood servo map (PWM to angle) and feedback map (volts to angle); hood stall release (3 deg for 0.3 s) |
| Shot model | Cd, CL per ball; exit-speed factor per ball; spin factor; release offsets along and up; moving-shot caps (0.5 m/s and 60 deg/s to start); fire-gate thresholds |
| Lift | PIDF, gravity feedforward, hold command, soft limits (inside 0 to 150), taper over the last 15 mm |
| Indexer | intake and indexer speeds, gate servo rate (deg/s at command), gate crank S2 phase angle, timeouts |
| Intake and escapement | S3 thresholds; escapement open and clamped angles, servo map, clamp settle and release delay |
| Shovel (v2, [WAIT SHOVEL-SPEC-v2]) | servo map, STOW, INSERT, DRAIN positions, dock speeds; the v1 tilt range (4 to 16 deg) is a placeholder |
| Sensors | S1 color thresholds, S2 debounce, wall gate (30 mm), median window (3 to 5), clean-range margins, Limelight fix age |
| Drive | TeleOp caps (at or under the ceilings), stick takeover (60% for 0.15 s), slew limits for Pedro's view (2 in/s, 5 deg/s) |
| Jams (`JamWatch`, decision J1) | `JAM_CURRENT_ALERT_A` per EH motor (start about 65% of the 12 V stall current [MEASURE]), encoder rule (30% for 0.25 s), over-current debounce 0.25 s, arming factor 1.25, inrush mask 0.3 s, one-source escalation 0.75 s, `OVERLOAD` 1.0 s and 70%, disagreement limit 3, stuck-bit time 1 s |
| Assist (forced park, decision U2) | `PARK_MARGIN_TELE_S` 1.5, `PARK_CUE_LEAD_S` 3.0, `PARK_PUSH_MAX_S` 1.0, the endgame cue length 2 s, the U2a cancel hold 1 s (all `whileRunning = false`) |
| Pit | `DISABLE_LIFT`, `DISABLE_SHOVEL`, `DISABLE_WEBCAM`, `DISABLE_FORCED_PARK`, ... |

### 10.4 Geometry stamps: `@TunedAgainst`

Some tunables only make sense for a given geometry: the hood servo map depends on the sector and pinion radii; the
shovel positions on the linkage; the release offsets on the release table;
the gate phase angle on the crank and finger. If the CAD changes under them, the old tuning is silently wrong.

- `tools/qbdata/stamps.json` names each stamp group and the config keys it depends on, for example `HOOD_MAP`:
  `hood.sectorPitchRadius`, `hood.pinionPitchDiameter`, `hood.stopHigh`, `hood.stopLow`.
- Emit writes `QbConfig.Meta.STAMP_HOOD_MAP = "a41c9e02"` (the first 8 hex digits of the SHA-256 of those values).
- The tunable carries a Queen Bee annotation: `@TunedAgainst(stamp = "HOOD_MAP", value = "a41c9e02")`.
- `TunedAgainstTest` fails when the two differ: "Hood geometry changed in the CAD since HOOD_SERVO_MAP was tuned:
  re-run the hood step of QbShotCalibration, then set @TunedAgainst value to 7be0d113."

Stamp groups at M0: `HOOD_MAP`, `VISOR_POSITIONS` (since dropped with the visor), `SHOVEL_POSITIONS`, `GATE_PHASE`, `RELEASE_OFFSETS`, `TURRET_ZERO`
(axis, stops, ratio, counts). This is BUILD until Kinetic offers a config hash on saved tuning (section 2).

### 10.5 Flywheel gains: Kinetic's tools first (research takeaway O2, priority B)

O2 (`research/championship/CHAMPIONSHIP-CODE.md` 9.7) proposes a flywheel auto-tune OpMode with 3476's Welch t-test
settle detector (BSD-3-Clause), writing kS, kV, and kP "to the generator's JSON". Applied with three changes:

1. **Kinetic first (INTEGRATE).** The flywheel's kS, kV, kA, and kP come from Kinetic's Mechanisms page (**Measure
   automatically**, `bangBang`, `velocityRamp`, `atSpeedBand`, `batteryFilter`) and the Shooter page's Flywheel tuner
   (**Suggest kV and kA**), both SHIPPED (`ROADMAP.md` 4 item 6; beta tests KB-50 and KB-53).
2. **The results go into `QbTuning`, not the JSON.** Gains are behavior values (10.1): they are tuned live and written
   back with **Write to code**. Only the one-time physical numbers the tuning rests on (the belt ratio, counts per main
   turn, and the wheel's moment of inertia once measured) go in `measured.json`. This keeps one home for each kind of
   value.
3. **No Queen Bee flywheel tuning OpMode.** The settle test O2 asks for is already requested from Kinetic: takeaway
   K16 is merged into request G32 ("Also: ... a statistical settle test (recent mean against a longer-window mean)
   instead of a fixed timer"), whose temporary adapter says the team tunes with the Mechanisms page as it is and does
   not build its own flywheel tuning OpMode. Kinetic's answer (`REQUESTS.md` G32): Measure already ends spin-up on a
   steady test (speed change under 1% over 0.3 s, never before 0.5 s), not only a fixed timer; with a low-count
   encoder that test may trip late or fall back to the timer, and a mean-based test is PROPOSE (S, 1.10.0 if Kinetic's
   user wants it). So `QbFlywheelTune` is not written. If KB-53 shows a fit taken before the
   wheel settled (for example kV moving more than 5% [est] between two Measure runs, or a settle call while the per-ball
   dip is still recovering), the run is repeated with longer steps, the KB-53 result is attached to G32, and G32's
   priority is raised. The Welch t-test (no difference between the mean of the last 0.25 s and the mean of the 1.0 s
   before it, p over 0.05 [TUNE]) is used only offline, in the log analysis of a Measure run, to judge that run.

## 11. Checks that fail the build when the CAD and the code disagree

Levels: **ERROR** fails the build or the extract; **WARN** prints and appears in `config-report.md`; **APPROVAL**
is a WARN until `cad_approved` is true, then an ERROR.

| Id | Check | Where it runs | Level | Message when it fails |
|---|---|---|---|---|
| C1 | Generated files equal what emit would write from the committed JSON | CI `emit.py --check`; `checkConfig` | ERROR | "QbConfig.java does not match data/: run emit.py" |
| C2 | `queen-bee.json` input hashes match `carried.json` and `manifest.py` | emit | ERROR | "carried.json changed since the last extract: run extract.py locally" |
| C3 | No manifest entry or carried key on the stale list; no blocklisted path opened | extract | ERROR | "concept-H.json extrinsics.limelight is stale: use shooter.ll_extrinsics()" |
| C4 | Every carried value's witness still matches its source file | extract | ERROR | "Witness 3417-4008-0016 not found in shooter.py: the CAD changed near shooter.motorPulleyTeeth; re-read it" |
| C5 | Wiring join: cables and devices match, no port twice, element fits port kind, per-hub and SPM counts | extract and emit | ERROR (retired device still wired: WARN) | "CAD cable W-XYZ on EH S2 has no device name in devices.py" |
| C6 | Measured value vs CAD: inside tolerance, or `ack_cad` equals the current CAD value | emit | ERROR | "odometry.yPodOffset measured -193.8 against CAD -195.0, but the CAD is now -180.0: re-measure or update ack_cad" |
| C7 | Decisions agree with the winning source; CAD variant defaults equal the decided variants | emit | ERROR (record marked CONFLICT) | "limelight.pitch: CAD 35.0, decision 8b 36.0" |
| C8 | Golden poses: Java `RobotGeometry` reproduces every golden point within 0.01 mm (C8a: in `--cad` mode, `posemath.py` matches the CAD within 1e-6 mm) | JUnit `GoldenPosesTest`; extract `--cad` | ERROR | "Lens at turret -200, lift 0: Java (-132.59, -89.24) mm, CAD (-132.59, -89.24); ok" / the worst miss |
| C9 | Invariants (11.1) | JUnit `QbConfigInvariantsTest`; emit (early copy) | ERROR, some APPROVAL | Names the invariant and both numbers |
| C10 | Ports table vs the committed XML (parsed in Java) | JUnit `PortsTest` | ERROR | "XML has gate as Servo; Ports says ContinuousRotationServo" |
| C11 | Frames known answers (4.8) | JUnit `FramesKnownAnswerTest`; Python `test_frames.py` | ERROR | Case and both values |
| C12 | Wall sensor lenses on their midlines (within 0.5 mm) and beams axis-aligned, unless `carried.json` records the offset on purpose | invariants | ERROR | "wallRear lens y 12.0 mm off the midline with no recorded offset (user rule)" |
| C13 | Limelight body center minus lens equals the vendor lens offset (5.0 mm within 0.1 mm), ERROR; the code constant (the user's fixed 100 mm, decision 8b) against the CAD lens lateral (95.0), a note only; against the mount calibration's fitted lateral value in `measured.json`, once one exists, a WARNING if they differ by more than 1 mm [est], never an ERROR (the constant changes only if the user says so) | invariants | ERROR / WARNING | Both numbers |
| C14 | Shot surfaces and the leg library were built from the current `QbConfig`, `QbTuning` shot defaults, and robot block | JUnit `AssetHashTest` | ERROR | "shot-pollen.bin is stale: run ./gradlew buildShotSurface" |
| C15 | Tuning ranges inside config limits and ceilings | JUnit `TuningCeilingsTest` | ERROR | "TELEOP_ACCEL_LIFT_UP_G max 0.30 is above the 0.284 g ceiling" |
| C16 | `@TunedAgainst` stamps current | JUnit `TunedAgainstTest` | ERROR | Section 10.4 |
| C17 | Public-repo rules: no blocklisted paths, no field CAD or meshes, no number measured in the field CAD (where the local inventory exists, 5.7), `field.json` shape limits, no email address, no local user paths in `data/`, generated files, or docs | CI `check_public.py` | ERROR | The file and the line |
| C18 | Kinetic robot block equals the emitted values (except fields whose `provenance` entry is `measured`); the `motor` block's speed (rpm / 60 x pi x d / gearRatio) equals `maxWheelSpeedIn` within 1% until Drive Tuning measures it; the envelope's reach equals the in-play size | JUnit `KineticProjectRobotBlockTest` | ERROR | Field and both values |
| C19 | `robot3d.json` Queen Bee POIs within 2.54 mm (0.1 in) of `QbConfig`, with the pinned `type` names | JUnit `PoiTest` | ERROR (emit writes a POIs-only file when none exists, 9.7) | POI name and miss |
| C20 | Approval gate: with `cad_approved` true, no match-critical value is LAYOUT, CHANGING, CONFLICT, or `verify`; golden points came from the CAD (`--cad`), not posemath | emit `--approved`; CI when the flag is true | APPROVAL | The list of open keys |

### 11.1 Invariants (`QbConfigInvariantsTest`, hand-written)

| # | Invariant | Level |
|---|---|---|
| I1 | Turret: idle track limit (185) < soft limit (190) < hard stop (200); zero stop = -hard stop | ERROR |
| I2 | Hood: 45 = stop low <= soft low (46) < soft high (79) <= stop high (80) | ERROR |
| I3 | Lift: 0 <= soft low < soft high <= travel (150) | ERROR (CONFLICT records use the interim value) |
| I4 | Ratios equal tooth counts: turret 176/64 = 2.75; hood 78/19.5 = 4.0; intake 40/20 = 2.0; flywheel main per motor 16/24; roller surface `rollerPerMain` x 48/72 = `surfaceRatio` within 0.005 (1.35 and 0.900 with the CAD's 16T today; 1.20 and 0.800 with the 18T of decision S3) | ERROR |
| I5 | Counts: turret counts per deg = encoder counts x ratio / 360; lift counts per mm = motor counts / mm per turn; flywheel main counts = 28 x 24/16 = 42 | ERROR |
| I6 | Start box at or under 457.2 mm minus 2.0 mm (rule 22) on every axis | ERROR |
| I7 | In-play size at or under 609.6 x 457.2 x 736.6 mm | ERROR (CHANGING while the shovel is unmodeled) |
| I8 | Turret sweep radius at or under the 131.3 mm limit | ERROR |
| I9 | Wheel positions mirror in y; pattern center = mean of the four wheels | ERROR |
| I10 | Pinpoint offsets equal the pod positions (forward pod y, strafe pod x) and agree with concept-H.json's cross-check | ERROR (WARN once measured) |
| I11 | Every port unique; counts per hub and SPM inside limits (C5 in Java) | ERROR |
| I12 | Release tables strictly increasing in hood angle; POLLEN within 0.5 deg of the hood angle; gap at least 1 mm less than the ball diameter (it squeezes) | ERROR |
| I13 | `_RAD` and `_DEG` twins agree; `_MPS2` and `_G` twins agree | ERROR |
| I14 | Mass at or under the 20.0 kg cap | APPROVAL (the user set mass aside for now) |
| I15 | No STALE key, no `flower_tool` value in any generated class | ERROR |
| I16 | `QbConfig.java` under 3,000 lines | ERROR |

## 12. Open conflicts today and interim choices

The generator shows these; it never hides them (`ARCHITECTURE.md` 13).

| Key | Candidates | Interim value | Status | Who closes it |
|---|---|---|---|---|
| `lift.softLow`, `lift.softHigh` | 2 and 148 (CJ actuators Lift) vs 0 and 146 (CH 2.4, the draft code) | 2 and 148 (both ends off the stops) | CONFLICT | The user |
| `limelight.lens` lateral | 95.0 (lens, CAD and vendor STEP) vs 100 (decision 8b wording) | **100 in the code, fixed** (the user's decision 8b, README A7); 95.0 shown only as a note in the config report; the mount calibration (`LOCALIZATION.md` 8.9) checks the 100 and C13 warns if it disagrees, never an ERROR | FINAL (decision 8b) | Closed by the user (README A7): the constant changes only if the user says so |
| `shooter.motorPulleyTeeth`, `mainPulleyTeeth` | 16:24 (CAD) vs 1:1 (SS, stale) | 16:24 | LAYOUT | Closed by the stale list; the spin-up model must be rerun |
| `turret.encoderCountsPerRev` | 8192 (written for the V1) | 8192 | verify | The bench (V2 datasheet and a turn test) |
| `odometry.*PodOffset` | CAD now; R19 (b) moves the pods | CAD | CHANGING | The CAD stage, then the spin test |
| `shovel.*` | Not in the CAD | carried (v1 placeholders) | CHANGING | SHOVEL-SPEC-v2, the shovel CAD, then the bench test |
| S2 emitter port | CH D4-5 (CAD) vs an EH digital port (R16 a) | CH D4-5 | CHANGING | The CAD wiring update |

## 13. Tests and budgets

**Python** (`python -m unittest discover tools/qbdata`, standard library only, under 10 s; the CAD is not needed
except where noted):

| Test | Checks |
|---|---|
| `test_safe_eval.py` | Allowed nodes evaluate (including `dict(...)`, tuple unpacking, `tuple(... for k in range(n))`); calls to anything else give UNREACHABLE; the `QB_*` variant pattern returns the default |
| `test_manifest.py` | No duplicate keys; no stale keys; every key has unit, status, and a Java class; frames match classes |
| `test_posemath.py` | Known answers of section 4.8 (no CAD needed); `--cad` cross-check skipped unless the CAD tree is present |
| `test_derive.py` | Ratios, counts, release tables, IMU orientation, pod offsets from fixtures |
| `test_emit_determinism.py` | Emit twice from the same fixture: byte-equal; changing one input changes only the expected lines |
| `test_merge.py` | Layer precedence; divergence check (C6); decision agreement (C7); approval gate (C20) |
| `test_check_public.py` | The guard catches a blocklisted path, an email address, a local user path, and an oversized `field.json` |

**JUnit** (in `src/test/java/.../config/`, all under 2 s): `QbConfigInvariantsTest`, `ConfigMetaTest`, `PortsTest`,
`GoldenPosesTest`, `FramesKnownAnswerTest`, `ShotGeometryTest`, `TuningCeilingsTest`, `TunedAgainstTest`,
`AssetHashTest`, `KineticProjectRobotBlockTest`, `PoiTest`, `ClearanceMapTest` (bit decoding, fail-closed neighbors,
the interim rules).

**Run-time cost:** none per loop. `QbConfig` fields are compile-time constants; table accessors are array reads;
`ClearanceMap` decodes once at class load (under 5 ms on the hub [est]) and allocates nothing after.

## 14. Workflows

**The CAD changed (any stage).**
1. `python tools/qbdata/extract.py` (add `--cad` at stage ends and before approval).
2. Read the diff report. A witness failure means a person re-reads that value and updates `carried.json`.
3. `python tools/qbdata/emit.py`, then run the unit tests. Fix any C6 (measured vs CAD), C14 (rebuild assets with
   `./gradlew buildShotSurface buildLegs`), or C16 (re-tune and update the stamp).
4. Commit `data/`, the generated files, and the assets together, with the short diff in the message, for example:

```
TUNE: config from CAD stage 2 (5 values moved)
  turret.axis            (-100.0, 0.0) -> (-100.0, 0.0)   unchanged
  limelight.lens         z 424.95 -> 425.40   shooter.py ll_extrinsics
  odometry.xPodOffset    -84.0 -> -78.0       drive.py POD_FWD_C   CHANGING
  lift.softHigh          CONFLICT unchanged
  stamps: HOOD_MAP unchanged; RELEASE_OFFSETS changed -> re-check QbShotCalibration
```

**The team measured something.** Add a record to `measured.json` (value, unit, date, initials or role, method,
uncertainty, `ack_cad`), run emit, run the tests, commit.

**Someone re-tuned in Kinetic.** Write to code changes `QbTuning.java` only; if a stamped group was re-tuned, update its
`@TunedAgainst` value in the same commit.

**Before an event.** Robot Check shows `CONFIG_HASH`, the placeholder count, and every `DISABLE_` flag; the robot
configuration XML on the hub carries the same hash in its header. SDK 12.0's `RobotConfigFileManager().getActiveConfig()`
gives the active file's name and `getFullPath()`, so `QbRobotCheck` reads the header and compares the hash (Kinetic's
pinned `FtcPlatform.configName` uses the same call for the name, which Kinetic shows); a configuration that is not a
file on the hub gets a name check only, and the pit crew compares the hash by eye.

**CAD approval.** Only the user sets `approval.cad_approved` to true in `decisions.json`. Then CI runs
`emit.py --approved`, and every APPROVAL check becomes an ERROR.

**Design freeze (decision R1, the user, 2026-12-12: the robot model file is committed and published "only once
approved and design is frozen").** `approval.design_frozen` is the user's second flag, also set only by the user, and
only with `cad_approved` true and `approval.stage` naming the final stage (CG5). The public-repo guard
(`TEST-PLAN.md` 10.2) allows the one robot model path (the GLB for Kinetic's 3D pages, `KINETIC-PLAN.md` 21) only when
both flags are true; until then the GLB stays on the laptop, git-ignored. A later CAD change that clears
`cad_approved` also blocks a new GLB until the user approves and freezes again.

## 15. Requests

### 15.1 To the Kinetic session (generic wording, round numbers, no team names)

The five questions asked earlier, answered from the final files and the pinned source (2026-12-12):

1. **Answered.** `motor.rpm` is the motor's speed and `gearRatio` is motor turns per wheel turn
   (`KRobotConfig` comment; `KineticRobotConfig.motorWheelSpeedIn`); `trackingOffset` is "the pose point (odometry
   center) from the frame center" (9.7).
2. **Answered in part.** The POI schema is `kinetic.robot3d/1` (pinned `KineticRobot`, `item/r3d` `robot3d.ts`); a
   model import keeps existing POIs (`cadWorker.ts`). A POI cannot follow a component: that stays request G2 (open).
3. **Answered.** Only registered tunables are listed and written, and `static final` fields are never tunable (pinned
   `core/Tunables.java`); `QbConfig` and the other generated classes are never registered (10.2), so Write to code
   has nothing in them to change.
4. **Answered.** The pinned `protocol.ts` defines `robot.envelope`, and the Java reader keeps it as an extra, so emit
   writes it always; only the app's check waits for 1.10.0 (2).
5. **Open.** A config hash on saved tunables is request G24 (no release planned); Queen Bee's `@TunedAgainst` stamps
   (10.4) cover it until then.

Nothing new is filed from this file: G2, G24, and G32 (with K16 merged) already cover what is open.

### 15.2 To the CAD workflow (this workflow writes only under `code/`)

Please add `cad/out/code_export.json`, written by `run_all.py` after the layout check, with:

| Section | Contents |
|---|---|
| `limelight` | `shooter.ll_extrinsics()` output |
| `poses` | For every pose in `turret.POSES` and `shooter.POSES`: the carrier matrices from `shooter_parts.carrier_matrix` |
| `release` | Main shaft, roller axle at rest, J, and the float pose math inputs (so the code's release model and the CAD agree by construction) |
| `carriers` | Mass and CG of everything on the lift carrier, the turret, and the hood |
| `inertia` | Robot yaw inertia about the wheel-pattern center (per-part masses and positions) |
| `clearance` | The grid of section 9.6 with the 2.0 mm rule-22 margin, as a bitset, plus the grid definition |
| `constants` | Named constants for the values that are now only part numbers inside build code (flywheel pulleys, Gecko and flywheel diameters, rear axle, crank radius) |

Until it exists, the `cad_call` records use their carried fallbacks with a WARN, and `ClearanceMap` uses the interim
rules.

## 16. Where this sits in the build order

All of this is milestone **M0** in `ARCHITECTURE.md` 22, in this order:
1. `safe_eval.py`, `manifest.py` (the records of section 5.5), `stale.json`, `devices.py`, `posemath.py`,
   `derive.py`; Python tests.
2. First `extract.py` run; commit `data/queen-bee.json`, `carried.json`, `decisions.json`, an empty `measured.json`,
   and the first `field.json`.
3. `emit.py`; generate `QbConfig`, `Ports`, `FieldConfig`, `ClearanceMap` (interim), the XML, `ports.md`, and the
   report; move the draft `QueenBeeConstants` geometry out (it is replaced) and its behavior values into `QbTuning`.
4. Hand-write `RobotGeometry`, `FieldFrames` known answers, `@TunedAgainst`, and the JUnit tests of section 13.
5. CI config job (C1, C2, C17, Python tests).
6. Later milestones: `kinetic.project.json` robot block and `KineticProjectRobotBlockTest` (M6, with `buildLegs`), POIs
   and `PoiTest` (M8), `AssetHashTest` (M4 and M6), `--cad` golden points before approval.

**M0 is done when:** `emit.py --check` passes in CI; `QbConfigInvariantsTest`, `PortsTest`, `GoldenPosesTest`,
`FramesKnownAnswerTest`, `ShotGeometryTest`, `TuningCeilingsTest`, and `TunedAgainstTest` pass; and the report lists
every placeholder and the open conflicts of section 12.

## 17. Changes needed in `ARCHITECTURE.md`

**Resolved 2026-12-11.** Every item below is applied or rejected in `ARCHITECTURE.md` 25 (the merge ledger); item 6
is applied with the user's 100 mm as the code constant. Items 6 and 18 are history: by decision 8b (README A7) the
100 mm is fixed, the CAD's 95.0 is only a note, and the calibration only warns (4.5, 12, C13).

1. **Section 3 (layout):** add `data/carried.json`, `data/decisions.json` (holds the approval flag), and
   `data/field.json`; add `tools/qbdata/manifest.py`, `safe_eval.py`, `posemath.py`, `derive.py`, `devices.py`,
   `schema.py`, `stale.json`, `stamps.json`, `kinetic_caps.json`, `check_field.py` (local only, print only), and their
   tests; add `docs/config-report.md` and `docs/ports.md` as generated files.
2. **Sections 4 and 21 (classes):** add `config/generated/FieldConfig` (generated) and `QbConfig.ShotGeometry` and
   `QbConfig.Meta` (nested); add hand-written `config/RobotGeometry` (turret, camera, release, and sensor-ray
   transforms over `QbConfig`) and `config/TunedAgainst` (annotation); add the test fixture `GoldenPoses`.
   `game/FieldGeometry` reads `FieldConfig` and owns the alliance flip.
3. **Section 13, units:** `QbConfig` is emitted in SI with the unit in every name plus `_DEG` (and `_G`) twins from the
   same number. (An earlier note proposed mm and deg; this spec follows section 4's SI rule.)
4. **Section 13, the invariants test:** hand-written over generated data, not generated (a test generated from the
   same data could not disagree with it). Emit runs an early Python copy for fast messages.
5. **Section 13, directions:** motor, servo, encoder, and Pinpoint pod directions move from `QbTuning` to
   `measured.json`, emitted as `QbConfig.Directions` (a wrong direction saved live would stay active in a match).
6. **Sections 13 and 24 item 7 (Limelight offset):** the config carries both numbers (lens 95.0 mm from the CAD, body
   100 mm from decision 8b); the code constant is the user's 100 mm until measured, and the 95.0 mm CAD value is shown
   as a conflict (applied as the README A7 default, 2026-12-11).
7. **Section 13, the flywheel ratio:** no longer an open conflict; the 1:1 spec is on the stale list and the CAD's
   16T:24T wins (the spin-up model still needs a rerun).
8. **Section 10.5 (clearance map):** the grid definition of section 9.6, its source (`code_export.json` from the CAD
   workflow), and the interim rules until then.
9. **Section 12 (frames):** state the Queen Bee field frame (the Pedro corner and axes in meters), the wall plane for
   wall sensors and the rail plane (`field.railInset` inside) for contact anchors, and that the tracking point is the robot
   origin, so the Kinetic robot block's `trackingOffset` is (0, 0) (an earlier note said the Pinpoint center).
10. **Section 18 (CI):** add the config job (Python tests, `emit.py --check`, `check_public.py`, under 60 s); state
    that Gradle never runs Python; the public-repo guard allows `data/field.json` within the shape limits of 5.7.
11. **Section 6.2 and the ports:** `flowerSwing` and `flowerSwingFeedback` become `shovel` and `shovelFeedback`;
    `gate` is a `ContinuousRotationServo` in the XML; the FLOWER bolt ports are retired.
12. **Section 14 (Kinetic map):** add rows for the robot block (INTEGRATE), the envelope flag (WAIT 1.10.0), and the
    `@TunedAgainst` stamps (BUILD until a config hash on saved tuning exists).

**From the 2026-12-12 reconciliation pass.** Items 13 to 18 are applied in the second pass (`ARCHITECTURE.md` 14,
13, 12, and 16.1; verdicts in 25.9), and `LOCALIZATION.md` now reads the rail inset from `FieldConfig`
everywhere:

13. **Sections 3 and 14 (the envelope):** drop `kinetic_caps.json` (item 1) and the envelope flag (item 12). The
    pinned `protocol.ts` already has `robot.envelope`, so emit always writes it; the row becomes "data INTEGRATE, the
    app's R105 check WAIT 1.10.0 (KB-54)".
14. **Section 13 (Robot 3D POIs):** emit writes a POIs-only `robot3d.json` (`model: null`) when none exists, with the
    pinned POI types (`camera`, `sensor`, `shooterExit`, `intake`, `centerOfMass`); a model import keeps them. POIs
    cannot follow a component (G2), so `RobotGeometry` moves the turret-riding POIs in code.
15. **Section 13 (`QbTuning`):** the pinned `@KineticTunable` facts of 10.2 (the robot enforces the range;
    `whileRunning = false` for limits, maps, and `DISABLE_` flags; `static final` is never tunable).
16. **Section 16.1 or 13 (flywheel tuning):** takeaway O2 is applied as Kinetic's Mechanisms and Shooter tools with
    the gains in `QbTuning` and no Queen Bee tuning OpMode (10.5, request G32 with K16 merged).
17. **Section 12 (frames):** Kinetic's `ftc` frame and the alliance flip `rotate180` as stated in 4.7, with the rail
    inset from `FieldConfig` (`LOCALIZATION.md` had written its own value in four places; fixed).
18. **Section 13 (open conflicts), check C13:** WARNING for the Limelight 100 mm code constant against the CAD's 95.0
    until measured, as section 12 here and `ARCHITECTURE.md` 13 already say (4.5 and C13 are now in line).

## 18. Open questions

For the user:
1. (A7) Limelight constant. **Resolved 2026-12-11 (the user's decision 8b): a fixed 100 mm code constant.** The
   CAD's 95.0 mm lens value is only a note; the mount calibration checks the 100 mm and C13 warns if it disagrees;
   the constant changes only if the user says so (`ARCHITECTURE.md` 24 item 7, README A7).
2. (CG2) Lift soft limits: 2 to 148 mm (recommended) or 0 to 146 mm?
3. (CG3) `measured.json` records who measured with initials or a team role only. Is that the right privacy level for
   a public repo?
4. (CG4) May the CAD workflow add `cad/out/code_export.json` (section 15.2)? It removes most hand-carried values and
   gives the real clearance map.
5. (CG5) Only you set `cad_approved`. Is that the approval step you want, or should it name the CAD stage too?

For the Kinetic session: section 15.1. For the CAD workflow: section 15.2.
