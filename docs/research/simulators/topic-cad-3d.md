# Topic research: 3D robot CAD rendering and mechanism poses

Part of the simulator survey for Queen Bee. This file sweeps across every tool in the survey and the wider literature
for one topic: how CAD gets from Onshape, SolidWorks, Fusion, or code CAD into a simulator or viewer; how moving parts
(joints) are described; how mechanism poses are driven from logged or simulated state; Mechanism2d; the rendering
engines; and performance. It ends with what fits (a) a desktop FTC match sim that runs the real Java robot code and (b)
Kinetic's 3D dashboard and simulator.

**What this file adds.** The per-tool files already describe each tool's own pipeline: AdvantageScope's asset folder,
`T_robot * T_logged * T_zeroed` chain, and worker-side merge and radius culling (`tool-advantagescope.md` sections 4
and 5); MoSim's Onshape glTF to Blender to Unity recipe and its 1 million triangle budget (`tool-mosim.md` section
7.2); FRS Mods' PCA and circle-fit axis finder (`tool-frs.md`); xRC's per-part `myRobot.txt` (`tool-xrc.md`);
Synthesis's Mirabuf (`tool-ftc-sims.md` 3.5); and WPILib `Mechanism2d` (`tool-wpilib-maple.md`). Kinetic's own robot
3D import is summarized in `docs/design/notes-kinetic.md` section 15. This file does not repeat those. It adds the
underlying math (tessellation, decimation, joint transforms, interpolation), the tools not covered yet (Onshape's own
URDF and glTF export, onshape-to-robot, the SolidWorks URDF exporter, CadQuery's glTF writer, the Omniverse and Unity
URDF importers, three.js URDF loading, Foxglove), a side-by-side comparison, and a check of Kinetic's `item/r3d`
source against what Queen Bee needs.

**How I read things.** Docs and source files on the web (raw.githubusercontent.com, readthedocs, vendor help pages),
read as text. Nothing was cloned, downloaded, installed, or run. Kinetic was read from the local repository with
`git show` and `git grep` on branch `item/r3d` at commit `f270f24` (read only). Marks: **[UNVERIFIED]** = could not
confirm in a primary source; **[ANALYSIS]** = my own math or judgment, not stated by a source; **[CHECK]** = a fact
about Kinetic or Queen Bee that the owner should confirm. Numbers in brackets like [12] point to the source list at
the end. Written 2026-12-11.

---

## 0. Bottom line

1. **Every pipeline has the same six stages:** (1) turn exact CAD surfaces into triangles (tessellation), (2) keep or
   rebuild the part structure (which triangles belong to which moving part), (3) cut triangles (decimation or culling),
   (4) package and compress (GLB, meshopt), (5) describe the joints (pivot, axis, parent, limits), and (6) drive the
   joints every frame from state. Tools differ mainly in where stage 5 lives: in the CAD (URDF exporters, Synthesis,
   Omniverse), in a sidecar file written by hand (AdvantageScope, Kinetic, FRS Mods), or inside a game engine scene
   (Unity in xRC and MoSim).
2. **Joint math is the same everywhere.** A part's world pose is the product of 4x4 transforms down a tree:
   `T_world = T_robot * T_joint1(q1) * T_joint2(q2) * ... * T_partOffset`. URDF writes each joint as a fixed origin
   (xyz plus fixed-axis roll, pitch, yaw) followed by a motion along or about one axis [21]. AdvantageScope flattens
   the tree: your code must multiply the chain itself and log one finished pose per component [36][37].
3. **The big performance lever is draw calls, then triangles.** AdvantageScope merges the whole robot into at most
   three meshes; Kinetic and MoSim use triangle budgets (Kinetic: 50k, 150k, 400k; MoSim: under 1M) [Kinetic
   `robot3d.ts`][tool-mosim]. A moving part cannot be merged with the chassis, so the best structure is one merged
   mesh per moving component, or three.js `BatchedMesh` (many different meshes, one draw call, one matrix each) [38].
4. **Tessellation settings decide most of the triangle count, before any decimation.** A 96 mm round part gets about
   32 edge segments at Onshape's Coarse STL setting, 58 at Medium, 144 at Fine, and about 487 at CadQuery's default
   glTF tolerance (0.001 in model units) [8][10][19][ANALYSIS]. Queen Bee's CAD is CadQuery code, so the cheapest win
   is to set the export tolerance on purpose (section 2.4).
5. **Queen Bee should not round-trip through Onshape for joints.** The CAD is Python (CadQuery) that already knows
   every pivot, axis, and parent (for example `hood_matrix(alpha)` and the turret frame in `CONFIG-GEN.md` section
   4.3). The generator can write the joint tree straight into `robot3d.json` and the Java config, and tests can
   compare both against the CAD's own functions. Onshape's URDF export and onshape-to-robot are the right path for
   teams whose CAD lives only in Onshape [1][11].
6. **Kinetic gaps found in the source [CHECK]:** on `item/r3d` at `f270f24`, a `Component` has a pivot, an axis, a
   topic, and a scale and offset, but **no parent**, so a turret that rides the lift and a hood that rides the turret
   cannot be chained; a `Poi` has no link to a component, so the shooter exit and the turret Limelight cannot follow
   the turret; and a `git grep` found no renderer code that reads `pivotIn`, so components may not animate the model
   yet (component sets draw as 3 inch boxes). Section 9 lists the additions.

---

## 1. The tools and what each one does for this topic

Confidence in identity is in the per-tool files. Only the 3D and pose parts are summarized here.

| Tool | Where CAD comes from | Moving parts described by | Poses driven by | Renderer | Source |
|---|---|---|---|---|---|
| AdvantageScope | STEP to Open CASCADE CAD Assistant to GLB; one GLB per component | `config.json` `components[]` with `zeroedRotations` and `zeroedPosition` | Logged `Pose3d[]`, one robot-relative pose per component, sample-and-hold | three.js, worker load, merge to 3 meshes, radius cull | [36][37], tool-advantagescope |
| Kinetic (`item/r3d`) | STEP, STL, OBJ, glTF/GLB, 3MF, or an AdvantageScope folder; STEP read by occt-import-js (OpenCascade in WebAssembly) | `robot3d.json` components: parts, `rotate` or `slide`, pivot, axis, topic, scale, offset | Topic value times scale plus offset [CHECK that the renderer applies it] | three.js, meshopt plus quantization, triangle budget presets | Kinetic source, section 9 |
| MoSim | Onshape glTF, Blender cleanup and decimate, Unity prefab | Unity transform hierarchy plus joints | The physics engine (true joint states) | Unity | tool-mosim |
| xRC Simulator | Built by the xRC team in Unity from public CAD | Unity scene | Physics; exposes per-part global pose in `myRobot.txt` | Unity (URP) | tool-xrc |
| FRS Simulator | Stock robots from primitives; FRS Mods adds team GLB | Named revolute and prismatic joints in the game; Mods fits axes by PCA and circle fits | Game joint state | three.js via React Three Fiber | tool-frs |
| Synthesis | Fusion add-in writes Mirabuf (protobuf) | Fusion joints: rigid, revolute, slider, cylindrical, pin-slot, planar, ball [30] | Jolt physics | Web (Three.js-based "Fission") [UNVERIFIED renderer detail] | [30][31], tool-ftc-sims |
| onshape-to-robot | Onshape API: STL per part, mass properties per part | Joints prefixed `dof_*`, frames `frame_*`, closing loops `closing_*` [1] | Whatever consumes the URDF, SDF, or MuJoCo file | none (exporter) | [1]-[7] |
| Onshape native URDF | Onshape assembly export (since 1.212, March 2026) | Assembly mates map to joints; frames and tool points added in 1.215 [11][12] | Consumer | none | [11][12] |
| SolidWorks URDF exporter | SolidWorks add-in | Links from the assembly tree; joints set in the add-in | Consumer | none | [43] |
| Omniverse / Isaac Sim Onshape importer | Onshape API, tessellated in the importer | Mates to articulation joints; cylindrical = revolute + slider with a massless proxy body [28] | PhysX articulations | RTX | [28] |
| Unity URDF Importer | URDF | `ArticulationBody` tree (reduced coordinates) | PhysX drives | Unity | [25]-[27] |
| urdf-loaders (three.js) | URDF plus STL, DAE, OBJ, or glTF via a mesh callback | URDF joints | `setJointValue(name, value)` | three.js | [22][23] |
| Foxglove 3D panel | URDF from a URL, file, parameter, or topic; GLB preferred | URDF joints | Transforms, or a joint-states topic that must carry every joint each message | Web (three.js) [UNVERIFIED engine] | [24] |
| WPILib Mechanism2d | none | Root plus ligament tree (2D) | `setAngle`, `setLength` each loop, NetworkTables | Glass, AdvantageScope (as boxes in 3D) | [32][33][36] |
| frc-3d-sim, rebuilt-sim-2026 (browser REBUILT sims) | Not stated in the READMEs | "Pose-based" mechanism gallery; climbs are kinematic animations | Game state | three.js plus Rapier | [44][45] |
| frc2026sim, frc4206, virtual_robot, vendor sims | No 3D CAD (2D or none) | n/a | n/a | SVG, JavaFX 2D, none | per-tool files |

---

## 2. Stage 1: from exact CAD to triangles (tessellation)

### 2.1 What the knobs mean

CAD files (STEP, Onshape, SolidWorks) store exact surfaces (B-rep: planes, cylinders, splines). A renderer needs
triangles, so every pipeline tessellates. Two limits control it everywhere:

- **Chord (linear) tolerance, also called sag or distance tolerance:** the largest gap allowed between a straight
  triangle edge and the true curved surface. Onshape's API gives it in meters [9]; Open CASCADE's mesher uses it as
  "linear deflection" [17].
- **Angle tolerance (angular deflection):** the largest turn allowed between neighboring segments. Onshape's API
  limits the sum of the two endpoint deviations to under pi/2 radians [9]; Open CASCADE suggests about 12 to 20
  degrees as a default [17].
- Onshape also has a **maximum facet width** (longest edge) [9], and Open CASCADE a **relative mode** that scales the
  deflection by model size [17].

### 2.2 The math: how many segments a round edge gets [ANALYSIS]

For a circle of radius r cut into equal chords that each span angle theta, the gap at the middle of each chord is
`s = r * (1 - cos(theta / 2))`. Keeping `s <= chord tolerance d` gives `theta <= 2 * acos(1 - d / r)`. The angle
tolerance a also caps theta. The mesher obeys both, so

```
theta = min( 2 * acos(1 - d / r),  a )
segments N = ceil( 2 * pi / theta )
a cylinder wall costs about 2N triangles; a round hole through a plate costs about 2N more
```

Worked numbers (r in mm; preset values for Onshape are the STL presets reported on Onshape's forum, not confirmed for
glTF [10] [UNVERIFIED for glTF]):

| Setting | d (mm) | a | M4 hole, r = 2 | Hubcap, r = 48 | Turret ring, r = 70.4 |
|---|---|---|---|---|---|
| Onshape Coarse (STL) [10] | 0.24 | 12.5 deg | 29 | 32 | 39 |
| Onshape Medium (STL) [10] | 0.12 | 6.25 deg | 58 | 58 | 58 |
| Onshape Fine (STL) [10] | 0.06 | 2.5 deg | 144 | 144 | 144 |
| CadQuery glTF default [19] | 0.001 (model units) | 0.1 rad | 100 | 487 | 590 |
| Kinetic STEP import default (box ratio 0.001 of a 450 mm robot) | 0.45 | 0.5 rad | 13 | 23 | 28 |
| Suggested for Queen Bee export | 0.1 | 0.35 rad | 18 | 49 | 59 |

What the table shows: the **angle limit sets the count for small holes**, and the **chord limit sets it for big
round parts**. Onshape's presets are angle-limited below about 40 mm radius (Coarse), 80 mm (Medium), and 250 mm
(Fine), found by solving 2·acos(1 − d/r) = a for r [calc]; above those radii the chord limit takes over (Coarse is
already chord-limited at the 48 mm hubcap). So under Medium or Fine every M4 hole costs as much as a wheel. A goBILDA robot has hundreds of holes, so hole walls, screw threads, and nut flats dominate the
triangle count. That is why AdvantageScope drops small meshes and MoSim swaps in simplified hardware.

### 2.3 What each exporter does

- **Onshape UI export:** glTF, GLB, OBJ, 3MF, and STL take Coarse, Medium, Fine, or Custom (distance tolerance,
  angular tolerance, maximum chord length), plus a "Compress" option and "Export unique parts as individual files"
  [8]. The help page does not say whether glTF keeps the assembly tree or appearances [8] [UNVERIFIED].
- **Onshape API glTF export:** `angleTolerance` (radians, under pi/2), `chordTolerance` (meters), `maxFacetWidth`,
  `outputFaceAppearances`, `outputSeparateFaceNodes` (one node per face or per part), and `precomputedLevelOfDetail`
  (coarse, medium, fine; overrides tolerances) [9].
- **AdvantageScope's advice:** export STEP and convert in CAD Assistant with "merge faces", because Onshape's own glTF
  files get very large (tool-advantagescope 4.2).
- **MoSim's advice:** Onshape glTF at Medium if you will optimize in Blender, Coarse if not (tool-mosim 7.2).
- **Open CASCADE in the browser (occt-import-js, LGPL-2.1):** reads STEP, IGES, and BREP; returns a node tree with
  names, meshes, per-face colors, positions, normals, and indices; params `linearUnit` (default millimeter),
  `linearDeflectionType` (`bounding_box_ratio` default, or `absolute_value`), `linearDeflection`, `angularDeflection`
  [16]. In box-ratio mode the absolute deflection is the ratio times the average of the bounding box's three sides,
  with a 1 mm fallback if that is tiny [18]. Kinetic uses this with ratio 0.001 and angle 0.5 rad (Kinetic
  `step.ts`).
- **CadQuery (`Assembly.export("x.glb")`):** calls `exportGLTF(assy, path, binary, tolerance=1e-3,
  angularTolerance=0.1)`, builds an OCAF document, and writes it with Open CASCADE's `RWGltf_CafWriter` [19]. It turns
  the whole assembly -90 degrees about X before writing (CAD's Z-up to glTF's Y-up) [19]. Colors are kept for all
  assembly exports [20]. Whether the writer converts millimeters to meters is not shown in that file [UNVERIFIED].
- **onshape-to-robot:** downloads one STL per part through the Onshape API and does not set tessellation in the
  builder (`get_stl` calls `part_studio_stl_m`) [4].
- **Omniverse Onshape importer:** chord tolerance (meters), angle tolerance (under 90 degrees), and max chord, with
  per-part overrides that re-import just that part [28].

### 2.4 Lesson for Queen Bee [ANALYSIS]

Queen Bee's CAD is CadQuery code that already writes STEP AP242 for Onshape. If the same code also writes a GLB for
Kinetic, pass `tolerance` and `angularTolerance` explicitly. With the defaults, `tolerance=1e-3` is a thousandth of a
millimeter for a millimeter model, which gives hundreds of segments per round part (table above). About 0.1 mm and
0.35 rad looks right on screen and keeps a 96 mm hubcap near 50 segments.

---

## 3. Stage 2 and 3: structure and cutting triangles

### 3.1 Keeping the part structure

A moving part has to stay a separate mesh (or a separate batch entry) so it can get its own transform. The ways tools
keep that:

| Approach | Used by | Cost and limits |
|---|---|---|
| One file per component, zeroed at its pivot | AdvantageScope | Simple; the user must export each moving part separately and zero it by trial and error on the axes view (tool-advantagescope 4.1) |
| Part names in one GLB, grouped in a sidecar | Kinetic, FRS Mods | One import; names must survive the exporter. STEP keeps names; Onshape glTF's tree is not documented [8] |
| CAD joints exported with the meshes | URDF exporters, Synthesis, Omniverse | Exact pivots and axes; depends on clean mates and assembly hierarchy (section 4.4) |
| Scene hierarchy in a game engine | Unity (MoSim, xRC) | Hand work per robot; parts parented under joint transforms (tool-mosim 7.2) |
| Primitives | FRS stock robots | Cheapest; nothing from CAD |

### 3.2 Decimation math (edge collapse with quadric error)

Most simplifiers (meshoptimizer, MeshLab, Blender's Decimate in collapse mode) are descendants of Garland and
Heckbert's quadric error metric (SIGGRAPH 1997) [15]. The idea, in plain terms [the PDF could not be text-extracted
here, so the equations are the standard published form, ANALYSIS]:

```
each triangle lies on a plane p = [a, b, c, d] with a^2 + b^2 + c^2 = 1
the squared distance from point v = [x, y, z, 1] to that plane is (p . v)^2 = v^T (p p^T) v
each vertex keeps Q = sum of (p p^T) over the triangles around it (a 4x4 matrix)
collapsing edge (v1, v2) into one point v costs  v^T (Q1 + Q2) v
the best v solves a 3x3 linear system (the derivative of that cost = 0); else pick v1, v2, or the midpoint
put every edge in a heap by cost; collapse the cheapest; update neighbors; repeat until the target count or error
```

So the error is "how far the new surface moved from the old planes", which keeps flat plates flat and spends
triangles on curves. **meshoptimizer** (used by Kinetic) works this way: `meshopt_simplify` collapses edges to a
target index count or a target error relative to the mesh size (1e-2 is about 1 percent), needs welded vertices, and
returns the error reached; options include `LockBorder` (keeps open edges so separately simplified pieces do not
crack), `Prune` (drops tiny disconnected bits), and an attribute-aware variant for normals and colors;
`meshopt_simplifySloppy` ignores topology for far-away levels of detail [14]. **onshape-to-robot** runs MeshLab's
`meshing_decimation_quadric_edge_collapse` through pymeshlab, but picks how much to cut by **file size**: any STL
over `max_stl_size` (default 3 MiB) keeps `max_stl_size / size` of its faces [3].

### 3.3 Culling instead of cutting

- **By size:** AdvantageScope drops any mesh whose bounding radius is under 2, 4, or 8 cm (times 0.25 for FTC)
  unless its name contains `NOSIMPLIFY` (tool-advantagescope 4.3).
- **By hand:** MoSim deletes hidden parts and swaps in simplified swerve modules, motors, and electronics; FRS Mods
  strips screws, bearings, and wires (tool-mosim 7.2, tool-frs).
- **By budget:** Kinetic picks one simplify ratio for all parts, measures, and corrects it until the total is within
  8 percent of the budget (at most 6 tries, bisecting if it overshoots), simplifying each part on its own so names and
  colors never mix, and never touching `NOSIMPLIFY` parts (Kinetic `simplify.ts`).

[ANALYSIS] For an FTC robot built under Queen Bee's rule "model ALL hardware", a size cull alone is a poor fit: an M4
socket screw is under AdvantageScope's FTC Standard radius (1 cm) and disappears, but so would a small sensor that
matters for checking a POI. Queen Bee's part-name rule (every part is `<ID> <Name>`, with vendor codes such as
`GOBILDA-2800-...` for hardware) gives a better key: hide or merge by **category** (fasteners, bearings, standoffs)
first, then simplify what is left to the budget.

### 3.4 Normals after cutting

Simplifying a smooth part can make it look faceted. MoSim's recipe adds Blender's "weighted normals" after decimating
(tool-mosim 7.2). [ANALYSIS] A crease-angle rule (average normals across an edge only when the faces meet at under
about 30 to 40 degrees) keeps plates sharp and round parts smooth with no extra triangles.

---

## 4. Stage 4 and 5: packaging and describing joints

### 4.1 File formats compared

| Format | Geometry | Colors | Part tree and names | Joints | Mass and inertia | Notes |
|---|---|---|---|---|---|---|
| STEP (AP214, AP242) | Exact B-rep | Yes | Yes | No (mates are not in STEP) | No (Onshape ignores STEP density from most sources, per Queen Bee's own test notes) | Kinetic reads it with occt-import-js |
| STL | Triangles | No | No | No | No | Foxglove: no materials or hierarchy [24] |
| OBJ | Triangles | Only with a `.mtl` file | Groups | No | No | Foxglove ignores `.mtl` [24] |
| glTF / GLB | Triangles | Yes | Node tree with TRS | Only as animation tracks | No | Right-handed, +Y up, +Z front, meters, radians; node world matrix = parent world x local; local = T x R x S; quaternions stored x, y, z, w [13] |
| 3MF | Triangles | Yes | Components | No | No | Kinetic imports it |
| URDF | Links reference mesh files | Basic | Link tree | Yes: revolute, continuous, prismatic, fixed, floating, planar, with limits and mimic [21] | Yes | One parent per link: no closed loops [21] |
| SDF, MJCF (MuJoCo) | Same idea | Yes | Yes | Yes, plus loops in MJCF via equality constraints [1] | Yes | onshape-to-robot writes both [1] |
| OpenUSD | Yes | Yes | Yes | Physics joints | Yes | Omniverse; Onshape "SimReady Publisher" is early-stage [UNVERIFIED status] |
| Mirabuf | Meshes | Yes | Yes | Rigid, revolute, slider, cylindrical, pin-slot, planar, ball, custom; origin, axis, limits [30] | Yes | Synthesis only |
| AdvantageScope folder | GLB per component | Yes | One file per component | Zero pose only | No | [37] |
| Kinetic `robot3d.json` + GLB | GLB (meters, meshopt, quantized) | Yes | Part list | `rotate` and `slide` components with pivot, axis, topic, scale, offset (no parent, no limits) | No (a `centerOfMass` POI type exists) | Kinetic `robot3d.ts`, `glbWrite.ts` |

**Compression.** meshoptimizer's codec is carried in glTF as `EXT_meshopt_compression` (a `KHR_` version also
exists), usually with quantized attributes such as 16-bit positions and 10-10-10 normals [14]. Kinetic writes both
and decodes with meshoptimizer's pure JavaScript decoder because the app's Content Security Policy blocks WebAssembly
in the renderer (Kinetic `robotMesh.ts` header).

### 4.2 Joint math used across tools

**URDF joint** [21]: `origin` is the transform from the parent link to the child link, `xyz` in meters and `rpy` as
fixed-axis roll about x, then pitch about y, then yaw about z, in radians; `axis` (default 1, 0, 0) is in the joint
frame; limits are `lower`, `upper`, `effort`, and `velocity` (rad or m, rad/s or m/s); `mimic` sets
`value = multiplier * other + offset`; `dynamics` holds damping and friction.

```
R_rpy = Rz(yaw) * Ry(pitch) * Rx(roll)                    (fixed axes x, then y, then z)
T_child = T_parent * [R_rpy, xyz] * M(q)
revolute or continuous:  M(q) = rotation by q about axis   (Rodrigues: R = I + sin q K + (1 - cos q) K^2,
                                                              K = the cross-product matrix of the unit axis)
prismatic:               M(q) = translation by q * axis
```

The three.js URDF loader does exactly this: it stores the joint's original position and quaternion on the first call,
then applies `origQuaternion * axisAngle(axis, q)`, clamps revolute and prismatic values to the limits (continuous
joints are not clamped), and updates any mimic joints with `q * multiplier + offset` [23].

**Pivot-and-axis component** (Kinetic, FRS Mods): the pivot p is in the robot frame, not at a joint origin, so

```
rotate:  T(q) = Translate(p) * Rotate(axis, q) * Translate(-p)
slide:   T(q) = Translate(q * axis / |axis|)
q = topicValue * scale + offset   (Kinetic)
```

This is the same as a URDF joint whose origin sits at p with no rotation; it is enough for a flat list of parts that
each hang off the chassis, but not for a chain (section 9).

**AdvantageScope component**: `T_world = T_robot * T_logged * T_zeroed`, where `T_zeroed` moves the CAD part so its
pivot is at the robot origin and `T_logged` is the full robot-relative pose your code computed, chain included
(tool-advantagescope 5.1). AdvantageKit can turn a Mechanism2d into these poses (`generate3dMechanism`), emitting
`Rotation3d(0, -angle, 0)` per ligament depth first [36] (tool-advantagescope 5).

**Mechanism2d** (2D stick figure) [32][33]: a canvas `(width, height)`, roots at `(x, y)`, and ligaments appended to
roots or to other ligaments. Each ligament's angle is in degrees **relative to its parent**, counterclockwise
positive; lengths and line widths are in canvas units. Forward kinematics:
`angle_i = angle_parent + a_i`, `end_i = start_i + L_i * (cos angle_i, sin angle_i)`. Over NetworkTables each ligament
is a table with `.type = "line"`, `angle`, `length`, `color` (`#RRGGBB`), and `weight` [33]. AdvantageScope draws a
Mechanism2d inside the 3D field as boxes on the robot's XZ or YZ plane [36].

**Physics articulations** (Unity, used by the URDF importer): an `ArticulationBody` tree in reduced coordinates keeps
only the free axes, so locked directions cannot drift or stretch, unlike ordinary joints that a solver enforces by
iteration [25]. Joints are fixed, prismatic, revolute, or spherical; one root, no loops, at most 64 deep [25]. A drive
pushes with `F = stiffness * (position - target) - damping * (velocity - targetVelocity)` as written in Unity's
reference, capped by `forceLimit` [26]. (The sign on the stiffness term as printed would push away from the target;
the conventional PD form is `stiffness * (target - position)` [ANALYSIS; the docs' wording is ambiguous].)

**Pose data formats on the wire:**

| Format | Layout | Source |
|---|---|---|
| WPILib struct `Pose3d` | `Translation3d translation; Rotation3d rotation`; `Quaternion` is `double w; double x; double y; double z`, 4 doubles; so a Pose3d is 7 doubles (56 bytes) [ANALYSIS from the two schemas] | [34][35] |
| AdvantageKit components | `Pose3d[]`, one per component, robot-relative | [36], tool-advantagescope |
| Foxglove | Transform tree messages, or a joint-states message that must list every joint (no merging of partial messages); keeps up to 10,000 transforms per frame; looks up by message timestamp | [24] |
| xRC | `myRobot.txt` JSON of every part's global position and Euler angles, about 60 Hz | tool-xrc |
| Kinetic | One number topic per component (for example `Turret/AngleDeg`), mapped by scale and offset | Kinetic `robot3d.ts` |

[ANALYSIS] Sending **joint values** (one number per joint) is smaller, keeps the CAD offsets in one place, and lets
the viewer clamp to limits. Sending **finished poses** (AdvantageScope) lets any viewer draw any chain with no joint
file, but every offset lives in robot code and must match the CAD by hand.

### 4.3 Finding pivots and axes

- **From CAD joints (exact):** onshape-to-robot takes each joint frame from the mate connector's world transform,
  with the joint axis along that frame's z axis [1][4]. Joints are marked with a `dof_<name>` prefix (the docs say to
  use it "when placing a mate connector" [1]); revolute or
  cylindrical mates become `revolute` (or `continuous` if the name contains `wheel` or `continuous`), sliders become
  `prismatic`, fastened becomes `fixed`; `_inv` flips the axis; Onshape mate limits are read; gear, linear, and rack
  relations become URDF `mimic` or MuJoCo equality constraints [1].
- **From the geometry (fitted):** FRS Mods fits axes by PCA and circle fits (tool-frs). The math [ANALYSIS]: for the
  points of a ring (say the turret bearing race), the covariance matrix's eigenvector with the **smallest** eigenvalue
  is the ring's normal, which is the rotation axis; project the points onto the ring plane and fit a circle by linear
  least squares on `x^2 + y^2 + D x + E y + F = 0` (the Kasa fit), giving center `(-D/2, -E/2)` and radius
  `sqrt(D^2/4 + E^2/4 - F)`. It works well on clean rings and poorly on partial arcs or noisy meshes.
- **By hand:** AdvantageScope's zeroing by trial and error; Kinetic's align and component panels.

### 4.4 Lessons from CAD-joint importers (what goes wrong)

- **Export at the zero pose.** The Omniverse importer warns that the assembly must sit at its zero pose, or every
  joint limit is offset by the current mate value [28]. The same holds for any "pose at export = zero" convention,
  including AdvantageScope's.
- **Rotation direction flips.** Users report all revolute joints turning backwards after an Onshape import into Isaac
  Sim [29]; onshape-to-robot gives `_inv` for this [1]. Always test the sign of each joint against the robot's sensor.
- **Hierarchy decides the links.** Synthesis's exporter docs say most user problems are hierarchy mistakes [31]; the
  Omniverse importer walks up to the top sub-assembly with no joint mate to pick the rigid body [28]; onshape-to-robot
  treats the first instance as the base and fixes orphan parts to it with a warning [1].
- **Mass needs a material.** Omniverse computes mass only for parts with a material [28]; onshape-to-robot reads
  mass, centroid, and the 3x3 inertia per part from the Onshape mass-properties call and zeroes parts with no mass [4].
- **No loops in URDF.** One parent per link, so four-bar linkages need a cut (`closing_*` in onshape-to-robot, an
  equality constraint in MuJoCo) [1][21].
- **Onshape native URDF** (1.212, March 2026) maps mates to joints and takes inertia from mass properties, and 1.215
  (May 2026) added frames, tool points, and adjustable STL and glTF mesh quality [11][12]. Users report that groups
  instead of mates break the export and composite parts can go missing [search results; UNVERIFIED in a primary
  source].

---

## 5. Stage 6: driving poses from state

### 5.1 Where the joint value comes from

| Source of the value | Tools | What it shows | Trap |
|---|---|---|---|
| Physics engine (true state) | MoSim, xRC, Synthesis, FRS, Isaac | What the simulated mechanism did | Hides sensor error: the picture is always right even when the robot's estimate is wrong |
| Logged sensor reading | AdvantageScope, Kinetic, Foxglove | What the robot believed | Needs the same zero and sign as the CAD |
| Logged setpoint | AdvantageScope ghosts, Kinetic target values | What the robot asked for | A ghost of the setpoint next to the measured pose shows lag at a glance |
| Scripted animation | frc-3d-sim climbs [44] | A canned motion | Not physics |

[ANALYSIS] A sim that runs real code should publish **three** sets: true (sim truth), measured (what the code read),
and target (what the code commanded). Drawing measured on the robot and true as a faint ghost is the clearest test
of the pose fusion and encoder zeroing, which is what Queen Bee's sim exists to test.

### 5.2 Timing: sample-and-hold versus interpolation

- **Sample-and-hold:** AdvantageScope shows the last value at or before the cursor time, never interpolated
  (tool-advantagescope 11). Foxglove looks transforms up at or before the object's timestamp [24].
- **Render interpolation:** Glenn Fiedler's fixed-step loop runs physics in fixed steps, then draws
  `state = current * alpha + previous * (1 - alpha)` with `alpha = accumulator / dt`, using slerp for quaternions, and
  caps steps per frame to avoid the "spiral of death" [39].
- **[ANALYSIS] Interpolate joint values, not finished poses.** Blending two finished poses of a hood tip moves it in a
  straight line (cutting the arc); blending the hood angle and then running forward kinematics keeps it on the arc.
  For a robot pose, blend x and y linearly and heading by the shortest angle (or slerp). Turn interpolation off when
  scrubbing a recording to analyze it, and mark interpolated frames in the UI.
- **Capture-time poses.** When a camera rides a turret, the camera's pose at the frame's capture time needs the
  turret angle at that same time, not the latest one (see `tool-vendor-sim.md` on PhotonVision's camera-transform
  history). A joint-value history per component makes that lookup cheap.

### 5.3 Data rate [ANALYSIS]

A Queen Bee component set is about 5 numbers per loop (turret, lift, hood, shovel tilt, plus flywheel angle if drawn).
At 50 Hz that is 250 doubles per second, which is small next to the pose and shot topics. There is no reason to send
meshes or full part poses from the robot.

---

## 6. Rendering engines and performance

### 6.1 Engines

| Engine | Used by | Strengths | Limits for us |
|---|---|---|---|
| three.js (WebGL) | AdvantageScope, Kinetic, FRS, frc-3d-sim, rebuilt-sim-2026, urdf-loaders, Foxglove [UNVERIFIED for Foxglove] | Runs in Electron and browsers; GLTFLoader with meshopt; `InstancedMesh`, `BatchedMesh` | You build culling, levels of detail, and batching yourself |
| Unity (URP, PhysX) | xRC, MoSim, VRS, FTCSim | Editor, physics, asset bundles | Heavy; C# side cannot run the FTC Java code; per-robot hand work |
| JavaFX 3D, ODE4J | virtual_robot's `vr_physics` (stale) | Same JVM as robot code | Little tooling; stale (tool-ftc-sims) |
| Webots, MuJoCo, Isaac Sim | Research sims | Robot formats (URDF, MJCF, USD) and full physics | Large installs; no FIRST team use found (tool-ftc-sims) |

### 6.2 What costs frame time, in order [ANALYSIS, supported by the sources cited]

1. **Draw calls.** Each separate mesh and material is a draw call. AdvantageScope merges the whole robot into at most
   three meshes and turns material colors into vertex colors so one material serves every part (tool-advantagescope
   4.3). three.js `BatchedMesh` packs many different geometries into shared buffers, drawn in one multi-draw call with
   one shared material, and still lets each piece have its own matrix (`setMatrixAt`) and per-object frustum culling
   [38]. That is the natural fit for an articulated robot: one batch, one matrix per component.
2. **Triangles.** Budgets: Kinetic 50k, 150k (default), 400k, and Original up to 2M (Kinetic `robot3d.ts`,
   `simplify.ts`); MoSim under 1M (tool-mosim). Ghost robots multiply the count unless instanced (AdvantageScope
   instances robots and ghosts).
3. **Shadows and lighting.** AdvantageScope turns shadows on only in Cinematic (2048 x 2048 PCF soft shadow maps)
   (tool-advantagescope 4.3); FRS has quality tiers and a frame-time governor that lowers resolution when frames are
   slow (tool-frs).
4. **Loading.** Parse and optimize GLBs in a Web Worker and hand back transferable buffers (AdvantageScope); Kinetic
   has a mesh worker for import (`meshWorker.ts`).
5. **Per-frame updates.** Setting a handful of component matrices per frame is negligible; rebuilding geometry per
   frame is not.

### 6.3 Collision geometry is a separate model

Every physics sim uses simpler shapes for contact than for drawing: FRS uses separate boxes; MoSim fits primitive or
compound colliders with editor tools (tool-mosim 7.2); MuJoCo collides meshes as their convex hulls [42] [secondary
source]; CoACD (Wei et al., SIGGRAPH 2022) splits a concave mesh into convex pieces with a collision-aware concavity
measure and a tree search over cutting planes, with a default concavity threshold of 0.05 [40][41]. onshape-to-robot
offers CoACD and OpenSCAD pure-shape approximations as processors [7].

[ANALYSIS] For Queen Bee's ball contacts (intake, shovel, indexer, shooter pinch), hand-placed primitives taken from
the CAD numbers (cylinders for rollers, boxes for plates) are more stable and faster than any mesh collider, and they
stay in sync because the same generated config feeds both.

---

## 7. Side-by-side comparison of approaches

| Approach | Math | Accuracy of joints | Effort per robot | Runtime cost | Limits |
|---|---|---|---|---|---|
| A. AdvantageScope: one GLB per component, logged `Pose3d[]` | `T_robot * T_logged * T_zeroed`; chain done in robot code | As good as the robot code's offsets | Medium (export and zero each part) | Very low (merged meshes) | Offsets live in two places; chain is manual |
| B. Kinetic: one GLB, sidecar components bound to topics | `Tr(p) R(axis, q) Tr(-p)`, `q = v * scale + offset` | Good for single joints; no chains | Low (pick parts, set pivot and axis in the app) | Low | No parent, no limits, POIs fixed to the chassis [CHECK] |
| C. URDF tree from CAD (Onshape native, onshape-to-robot, SolidWorks exporter) | URDF FK with mimic | Exact if mates are clean | Low after the CAD is set up; mates must be named and at zero pose | Low | One parent per link; tooling is Python or CAD add-ins; Onshape API keys for onshape-to-robot [6] |
| D. Physics-engine scene (Unity, Isaac, Synthesis) | Articulation dynamics, drives | Exact from CAD (Synthesis, Isaac) or hand-built (Unity) | High | High | Cannot run the FTC Java code; pose is always "true" |
| E. Code CAD emits the joint table (Queen Bee) | Same FK as C, generated from the CAD functions | Exact by construction, testable against `hood_matrix` and the turret frame | Low after the generator exists | Low | Only for teams whose CAD is code |
| F. Primitives | Hand-coded joints | Approximate | Low | Lowest | No CAD fidelity |
| G. Mechanism2d | 2D FK, relative angles | Schematic | Very low | Negligible | 2D only; drawn as boxes in 3D |

---

## 8. What best fits (a): an FTC desktop match sim running real Java code

[ANALYSIS throughout this section.]

1. **The sim does no rendering.** It runs the real OpModes on a sim clock and publishes state; Kinetic draws. This
   matches the survey: every tool that renders well (Unity, three.js) is separate from the code that computes.
2. **One joint table, generated from the CAD code.** Extend the `CONFIG-GEN.md` generator to emit, for each moving
   part, `{name, parent, kind (revolute or prismatic), origin xyz, axis, limits, zero, units, sign}`. Queen Bee's
   chain is chassis, then lift (prismatic, z), then turret (revolute about the turret axis, parent lift), then hood
   (revolute about y through S, parent turret); shovel tilt hangs off the chassis. Java gets it in `QbConfig`;
   Kinetic gets it as components in `robot3d.json`.
3. **One forward-kinematics routine in Java, tested against the CAD.** The sim, `RobotPoints`, the shot solver's
   release point, and the Limelight pose on the turret all use it. Golden poses already planned in `CONFIG-GEN.md`
   (within 0.01 mm) become the shared fixture, and the same fixture runs in Kinetic's TypeScript tests so both FK
   copies agree.
4. **Publish joint values, not poses,** plus the true robot pose and the estimated pose. Also publish true, measured,
   and target joint values so the app can draw ghosts (section 5.1). Optionally also publish a `Pose3d[]` of finished
   component poses (struct, meters) so the same WPILOG opens in AdvantageScope (tool-advantagescope recommendation 1).
5. **Contact shapes from the same numbers:** primitives for rollers, plates, the shovel, and the bumper box. Keep
   meshes out of the physics.
6. **Mass and inertia from CAD for the sim plants.** The CAD code already computes volumes and centroids through Open
   CASCADE (`GProp`), and Onshape test imports matched masses within 0.006 percent (Queen Bee notes). For a part that
   pivots, move its inertia from its center of mass to the pivot with the parallel-axis rule:
   `I_pivot = I_cm + m * (|d|^2 * I3 - d d^T)`, with d the vector from the pivot to the center of mass, then take the
   component along the joint axis: `J = a^T I_pivot a`. Turret, hood, and lift-carriage inertias then come from CAD
   instead of estimates (the hood's reflected inertia is currently `[est from CAD]` in `notes-practice-shooting.md`).
7. **No game engine, no URDF runtime.** A JVM sim with its own FK and analytic plants is simpler, deterministic, and
   runs the real code. URDF is useful only as an exchange format (section 9, item 5).

## 9. What best fits (b): Kinetic's dashboard and simulator

What Kinetic already has on `item/r3d` (read in source, so not to re-request): STEP, STL, OBJ, glTF/GLB, 3MF, and
AdvantageScope folder import; occt-import-js tessellation with ratio 0.001 and 0.5 rad; meshoptimizer per-part
simplification to a budget with `NOSIMPLIFY`; meters, `EXT_meshopt_compression`, and `KHR_mesh_quantization` in the
saved GLB; a pure JavaScript meshopt decoder in the renderer; a Z-up or Y-up choice and an alignment matrix; POIs
with camera field of view; components (`rotate` or `slide`) bound to topics with scale and offset; component sets
drawn as 3 inch boxes.

Additions, most useful first [ANALYSIS; each needs a check against Kinetic's `INTEGRATION.md` and `ROADMAP.md`]:

1. **Component parent.** Add `parent` (another component's name) and compose
   `T = T_parent(q_parent) * Tr(p) * R(axis, q) * Tr(-p)`, with pivots and axes given in the parent's zero pose
   (robot frame at all-zero joints). Without it, Queen Bee's turret cannot ride the lift and the hood cannot ride
   the turret. Reject cycles; draw in parent-first order.
2. **POIs that follow a component.** Add `component` to a POI so `qb.shooterExit` and the turret Limelight move with
   turret and lift. `KineticRobot.poi(name)` on the robot would then need the joint values to give a live answer, so
   keep it returning the zero-pose point and let robot code apply its own FK (Queen Bee's `RobotPoints`).
3. **Confirm components animate the model.** A `git grep` on `item/r3d` at `f270f24` found `pivotIn` only in the
   schema, the demo files, and tests, not in the renderer [CHECK]. If missing, the per-frame step is: read each bound
   topic, compute q, clamp, build T, set the component's matrix.
4. **Limits, zero, and sign per component.** `min` and `max` (clamp and show a red tint when the value is out of
   range), and a sign check in the Robot Check flow ("turn the turret left; did the model turn left?"), because sign
   flips are the most common CAD-joint import bug [29].
5. **Import joints instead of typing them.** Accept a URDF (from Onshape's native export or onshape-to-robot) and map
   revolute and prismatic joints to components with parents and limits, and `mimic` to scale and offset on a shared
   topic. Also accept components written by a team's generator (Queen Bee's `emit.py` today writes POIs only;
   `CONFIG-GEN.md` section 9.7 would need a components block).
6. **Ghosts per joint set.** Draw measured, target, and (in sim) true joint sets on the same model, the target and
   true ones as translucent instances, so lag and estimator error are visible at a glance.
7. **Per-component batching.** Merge each component's parts into one geometry (or one `BatchedMesh` entry) with
   vertex colors and one material, so a 5-component robot is about 6 draw calls no matter how many parts it has.
8. **Hardware categories before triangle budgets.** Let a team hide or merge fasteners, bearings, and standoffs by
   name pattern (vendor codes), then run the budget simplifier on what is left. Keep size culling as a fallback, with
   AdvantageScope's 0.25 FTC factor.
9. **Display interpolation of joint values** at the screen rate between telemetry samples, off when scrubbing, with
   an "interpolated" mark (section 5.2).
10. **Mass properties in the sidecar.** Optional `mass`, `centerOfMass`, and `inertia` per component, so the sim and
    a tip-over estimate (center of mass versus lift height) use CAD numbers.
11. **Tessellation note in the import dialog:** show the segment count a 50 mm round part will get at the chosen
    setting (formula in section 2.2), so a team sees why its model is heavy before simplifying.
12. **Mechanism2d interop.** Accept WPILib's Mechanism2d table shape (`.type`, `angle`, `length`, `color`, `weight`)
    in `KineticMechanismView` and offer a one-click "use these ligaments as 3D components" mapping, the way
    AdvantageKit's `generate3dMechanism` does.

---

## 10. Open items and unverified points

- Kinetic: whether components animate the model on `item/r3d` and how `glbWrite.ts` uses `options.components`
  (the grep was narrow) [CHECK]; whether POIs can follow a component (also open in `CONFIG-GEN.md`) [CHECK].
- Onshape: glTF preset tolerances (only STL presets were found [10]); whether Onshape's glTF keeps the part tree and
  names [8]; native URDF details (mesh units, base link choice, closed loops) [11][12] [UNVERIFIED].
- CadQuery: whether `RWGltf_CafWriter` converts millimeters to meters for CadQuery documents [19] [UNVERIFIED]; check
  with one exported part's bounding box.
- onshape-to-robot: its docs tie the `dof_` prefix to "placing a mate connector" [1]; whether a mate's own name
  is enough was not confirmed. It matters because Queen Bee's mate connectors made inside custom features cannot be
  named, so onshape-to-robot may need hand-named mates on top of the generated assembly.
- Unity `ArticulationDrive` sign convention as printed [26].
- Garland and Heckbert equations were written from the standard published form because the PDF text could not be
  extracted here [15].
- MuJoCo mesh collision as convex hull came from a secondary source [42].
- Synthesis's and Foxglove's renderer internals were not read.

---

## Sources

1. onshape-to-robot, design-time conventions: https://onshape-to-robot.readthedocs.io/en/latest/design.html
2. onshape-to-robot, `config.json`: https://onshape-to-robot.readthedocs.io/en/latest/config.html
3. onshape-to-robot, `processor_simplify_stls.py`: https://raw.githubusercontent.com/Rhoban/onshape-to-robot/master/onshape_to_robot/processor_simplify_stls.py
4. onshape-to-robot, `robot_builder.py`: https://raw.githubusercontent.com/Rhoban/onshape-to-robot/master/onshape_to_robot/robot_builder.py
5. onshape-to-robot repository (MIT): https://github.com/Rhoban/onshape-to-robot
6. onshape-to-robot, getting started (API keys): https://onshape-to-robot.readthedocs.io/en/latest/getting_started.html
7. onshape-to-robot, processors (CoACD, pure shapes, OBJ): https://onshape-to-robot.readthedocs.io/en/latest/processors.html
8. Onshape Help, Exporting Files: https://cad.onshape.com/help/Content/exporting-files.htm
9. Onshape Java client, `PartStudiosExportGltfRequest.Builder`: https://onshape-public.github.io/java-client/com/onshape/api/requests/PartStudiosExportGltfRequest.Builder.html
10. Onshape forum, STL export settings (preset values, secondary): https://forum.onshape.com/discussion/4077/stl-export-settings-explanation
11. Onshape 1.212 release note (URDF export): https://www.onshape.com/en/resource-center/what-is-new/urdf-export-control-point-edit-curve-g3-support-connection-analysis
12. Onshape 1.215 release note (URDF frames, mesh quality): https://www.onshape.com/en/resource-center/what-is-new/mate-connectors-explicit-lights-render-studio-advanced-urdf-mate-limit-support-robotics-applications
13. glTF 2.0 specification (sections 3.4, 3.5.3): https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html
14. meshoptimizer README: https://github.com/zeux/meshoptimizer
15. Garland and Heckbert, "Surface Simplification Using Quadric Error Metrics", SIGGRAPH 1997: https://www.cs.cmu.edu/~garland/Papers/quadrics.pdf
16. occt-import-js (LGPL-2.1): https://github.com/kovacsv/occt-import-js
17. Open CASCADE mesh user guide: https://occt3d.com/dev/doc/overview/html/occt_user_guides__mesh.html
18. occt-import-js, `importer-utils.cpp`: https://raw.githubusercontent.com/kovacsv/occt-import-js/main/occt-import-js/src/importer-utils.cpp
19. CadQuery, `exporters/assembly.py` (`exportGLTF`): https://raw.githubusercontent.com/CadQuery/cadquery/master/cadquery/occ_impl/exporters/assembly.py
20. CadQuery, import and export docs: https://cadquery.readthedocs.io/en/latest/importexport.html
21. URDF joint specification (ROS wiki mirror): https://mirror.umd.edu/roswiki/urdf(2f)XML(2f)joint.html
22. urdf-loaders JavaScript README (Apache-2.0): https://github.com/gkjohnson/urdf-loaders/blob/master/javascript/README.md
23. urdf-loaders, `URDFClasses.js`: https://raw.githubusercontent.com/gkjohnson/urdf-loaders/master/javascript/src/URDFClasses.js
24. Foxglove 3D panel docs: https://docs.foxglove.dev/docs/visualization/panels/3d
25. Unity Manual, articulations: https://docs.unity.com/en-us/engine/current/manual/physics-section/physics-overview/articulations-section/physics-articulations
26. Unity Scripting Reference, `ArticulationDrive`: https://docs.unity3d.com/ScriptReference/ArticulationDrive.html
27. Unity URDF Importer (Apache-2.0): https://github.com/Unity-Technologies/URDF-Importer
28. NVIDIA Omniverse Onshape importer: https://docs.omniverse.nvidia.com/extensions/latest/ext_onshape.html
29. Onshape forum, Isaac Sim import flips rotational mates: https://forum.onshape.com/discussion/31141/nvidia-isaac-sim-import-from-onshape-flips-all-rotational-mates
30. Mirabuf `joint.proto`: https://raw.githubusercontent.com/HiceS/mirabuf/master/joint.proto
31. Synthesis Fusion exporter codelab: https://synthesis.autodesk.com/codelab/FusionExporterCodelab/
32. WPILib docs, Mechanism2d widget: https://docs.wpilib.org/en/stable/docs/software/dashboards/glass/mech2d-widget.html
33. WPILib v2026.2.1, `MechanismLigament2d.java`: https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.2.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/smartdashboard/MechanismLigament2d.java
34. WPILib v2026.2.1, `Pose3dStruct.java`: https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/geometry/struct/Pose3dStruct.java
35. WPILib v2026.2.1, `QuaternionStruct.java`: https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/geometry/struct/QuaternionStruct.java
36. AdvantageScope docs, 3D Field tab: https://docs.advantagescope.org/tab-reference/3d-field
37. AdvantageScope docs, custom assets: https://docs.advantagescope.org/more-features/custom-assets/
38. three.js docs, `BatchedMesh`: https://threejs.org/docs/pages/BatchedMesh.html
39. Glenn Fiedler, "Fix Your Timestep!": https://gafferongames.com/post/fix_your_timestep/
40. Wei, Liu, Ling, Su, "Approximate Convex Decomposition for 3D Meshes with Collision-Aware Concavity and Tree Search" (CoACD), SIGGRAPH 2022: https://arxiv.org/abs/2205.02961
41. CoACD repository: https://github.com/SarahWeiii/CoACD
42. NVIDIA SimReady, MuJoCo mesh collision (secondary): https://nvidia.github.io/simready-foundation/latest/rules_and_reqs/physics_bodies/physics_rigid_bodies/requirements/mujoco-mesh-collision-api.html
43. SolidWorks to URDF exporter (ROS wiki mirror): https://mirror.umd.edu/roswiki/sw_urdf_exporter.html
44. frc-3d-sim (browser REBUILT, CRESCENDO, REEFSCAPE sim): https://github.com/ryanabraham1/frc-3d-sim
45. rebuilt-sim-2026: https://github.com/TylerHandel/rebuilt-sim-2026

Kinetic source read locally (branch `item/r3d`, commit `f270f24`, read only): `app/shared/robot3d.ts`,
`app/shared/cad/simplify.ts`, `app/shared/cad/formats/step.ts`, `app/src/field/3d/robotMesh.ts`,
`app/src/field/3d/objectObjects.ts`. Queen Bee files read: `code/docs/design/CONFIG-GEN.md` (sections 1, 4.3, 9.7),
`code/docs/design/notes-kinetic.md` section 15. Per-tool files in this folder are cited by name.
