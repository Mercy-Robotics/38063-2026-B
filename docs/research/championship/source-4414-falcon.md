# Source deep-dive: FRC 4414 HighTide (FalconDashboard fork and the 2026 binder)

Research for Queen Bee (FTC, BIOBUZZ 2026-27). Read on 2026-12-11. Everything was read on github.com, through the
GitHub API (`gh api`, read-only), on chiefdelphi.com, and on 2026.team4414.com. Nothing was cloned, downloaded, or run.

Tags: **[code]** read in the source file linked; **[site]** read on the 4414 binder site; **[CD]** read in a Chief
Delphi post; **[calc]** my own arithmetic; **[UNVERIFIED]** could not confirm; **[VERIFY]** check against the Kinetic or
Queen Bee docs before relying on it.

This note adds to, and does not repeat, `docs/design/notes-practice-shooting.md`, `notes-practice-autos.md`,
`notes-user-frc.md`, `notes-kinetic.md`, `SHOT-PHYSICS.md`, and `LOCALIZATION.md`.

---

## 0. The short version

1. **Team4414/FalconDashboard is not 4414's own design.** It is a 2021 fork of FRC 5190's FalconDashboard (Kotlin,
   JavaFX, TornadoFX, NetworkTables 3, WPILib 2021). 4414 changed about 150 lines: Java code export for WPILib,
   a rewritten "load from text" parser, the 2021 at-home 30 x 15 ft field and back to the full 54 x 27 ft field, and new
   defaults. It has two tabs: a **trajectory generator** and a **live visualizer**. Last push: 2021-10-21. [code]
2. **4414's 2026 robot code is not public.** The Team4414 GitHub org's newest push is that 2021 fork; GitHub search
   found no 2026 repo; in the 2026 binder thread on Chief Delphi a 4414 mentor says they will share approach and best
   practices but not their implementation. [code, CD] What we know of the 2026 software comes from the binder site and
   that thread (section 4).
3. **The 2026 software ideas worth taking** (all from the binder and the CD thread, none from code):
   - a **precomputed shot map** that finds, for each (distance, radial speed), the shot most tolerant to errors, then
     fits a 2nd-order polynomial for fast lookup; tangential speed is handled by the turret with 3D vector math;
   - **tilt-compensated shooting**: rotate the desired launch direction through the chassis yaw, pitch, and roll and
     solve new turret and hood setpoints, only when tilt is over 2 degrees, with unit tests proving the fast solver
     matches the slow full-rotation math;
   - **state machines, not commands**, and **AI-agent skill files** for building autos, parsing logs, and cutting loop
     time;
   - a family of small web tools: a log server (TideLogs), an energy and peak-power analyzer (TidePower), a shot
     calculator, and a path planner that draws the true robot footprint (Nautilus).
4. **For Queen Bee and Kinetic**, the best borrows are: the reference-versus-actual trail that resets when a new path
   starts (FalconDashboard), a shot "valid region" plot with the chosen point and its tolerance box (4414 Shot
   Calculator), a tilt check with a measured threshold, a per-subsystem energy table from logs, and agent skill files.
   Details in section 6.

---

## 1. Licenses and what that means for us

| Source | License | What we may do |
|---|---|---|
| [Team4414/FalconDashboard](https://github.com/Team4414/FalconDashboard) | **None** (GitHub reports no license; the upstream [FRC5190/FalconDashboard](https://github.com/FRC5190/FalconDashboard) also has none) [code] | All rights reserved by default. Read and learn the ideas; do not copy code into Kinetic or Queen Bee. |
| [FRC5190/FalconLibrary](https://github.com/FRC5190/FalconLibrary) (the robot-side publisher and the path finder used by the dashboard) | MPL-2.0 [code] | File-level copyleft. Ideas are free; copied files stay MPL and must keep their header. We copy nothing. |
| [2026.team4414.com](https://2026.team4414.com/) binder and its images | None stated | Paraphrase only; quotes under 15 words. |
| [Chief Delphi thread 519602](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602) | Chief Delphi terms | Paraphrase only. |

---

## 2. FalconDashboard: file map

Permalink base (4414 HEAD `4de4e0e`):
`https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/`
(written below as `FD/`).

| File | What it does |
|---|---|
| [`FD/Main.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/Main.kt) | Loads the WPILib native libraries (`ntcore`, `wpiutil`), starts the JavaFX app, hooks WPILib's trajectory error handler to a "path is invalid" pop-up, saves settings on exit. |
| [`FD/MainView.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/MainView.kt) | Two fixed tabs: **Generator** and **Live Visualizer**. |
| [`FD/Network.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/Network.kt) | The whole robot link: an NT3 client to the robot IP, then a 20 ms polling loop that reads pose, path reference, and vision targets and pushes changes to the field chart (section 3.1). |
| [`FD/Settings.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/Settings.kt) | Path constraints and the robot IP, saved to `settings.json` as a positional JSON array; on a parse error it deletes the file and writes defaults (line 62). Defaults by 4414: max speed 9.711 ft/s, max accel 8.2 ft/s², max centripetal accel 3.0 ft/s², IP `172.22.11.2` (the roboRIO's USB address). |
| [`FD/Properties.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/Properties.kt) | Hard-coded robot size (30 x 30 in, 4414's change from 31 x 29) and vision target size (14.5 in wide). |
| [`FD/livevisualizer/LiveVisualizerView.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/livevisualizer/LiveVisualizerView.kt) | IP box (needs an app restart to take effect) above the field chart. |
| [`FD/livevisualizer/charts/FieldChart.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/livevisualizer/charts/FieldChart.kt) | A JavaFX line chart, 0 to 54 ft by 0 to 27 ft, with a field image behind it. Four series: actual robot trail, reference path trail, robot outline, vision targets. Keeps the field's 2:1 aspect on resize (line 53). |
| [`FD/livevisualizer/charts/VisionTargetNode.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/livevisualizer/charts/VisionTargetNode.kt) | Draws each vision target as a green rectangle at its field pose, rotated to its heading, sized from the chart scale. |
| [`FD/generator/GeneratorView.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/generator/GeneratorView.kt) | Path editor: constraint boxes, reversed, clamped cubic, experimental auto path finding, waypoint table, buttons for JSON and code export. Rebuilds the trajectory whenever any input changes (`update()`, line 196). |
| [`FD/generator/charts/PositionChart.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/generator/charts/PositionChart.kt) | Field view of the path: double-click adds a waypoint; the path is sampled every 0.02 s, and each dot has a tooltip with x, y, and heading. |
| [`FD/generator/charts/PositionNode.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/generator/charts/PositionNode.kt), [`RobotNode.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/generator/charts/RobotNode.kt) | Each waypoint is a robot-sized box: drag the box to move it, drag around it to turn it (heading from `atan2` of the mouse offset). |
| [`FD/generator/charts/VelocityChart.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/generator/charts/VelocityChart.kt) | Speed versus time of the generated path, sampled every 0.02 s, in ft/s. |
| [`FD/generator/tables/WaypointsTable.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/generator/tables/WaypointsTable.kt) | Editable x, y, angle table; drag rows to reorder; `loadFromText` turns pasted Java `Pose2d` lines back into waypoints (4414's rewrite). |
| [`FD/generator/fragments/KtCodeFragment.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/generator/fragments/KtCodeFragment.kt), [`CodeFragment.kt`](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/generator/fragments/CodeFragment.kt) | Export: Java source for WPILib's `TrajectoryGenerator` (start pose, interior translations, end pose, converted from feet to meters), or the whole trajectory as WPILib JSON. |
| Robot side: [FalconLibrary `debug/FalconDashboard.kt`](https://github.com/FRC5190/FalconLibrary/blob/928db04e8b64435b2ebe5cb2b981757b799c7a46/wpi/src/main/kotlin/org/ghrobotics/lib/debug/FalconDashboard.kt) | The robot writes the same keys through Kotlin property delegates on table `Live_Dashboard`; vision targets go as a string array of small JSON objects (x, y, angle). |
| Path finder: [FalconLibrary `PathFinder.kt`](https://github.com/FRC5190/FalconLibrary/blob/928db04e8b64435b2ebe5cb2b981757b799c7a46/core/src/main/kotlin/org/ghrobotics/lib/mathematics/twodim/trajectory/optimization/PathFinder.kt) | The "Auto Path Finding (Experimental)" box: a shortest path around rectangles (section 3.3). |

What 4414 changed, by commit [code]: `5acb325` (2021-01-31, Java export, 30 x 15 ft field for the at-home challenges
[the at-home reason is my inference, UNVERIFIED]); `f00cb91` and `8541881` (2021-09, Java-format text loader, back to
54 x 27 ft, a 5000 px wide chart); `4de4e0e` (2021-10, new defaults and robot size). See the
[commit list](https://github.com/Team4414/FalconDashboard/commits/master).

---

## 3. FalconDashboard: key techniques

### 3.1 How it talks to the robot

- **Transport:** NetworkTables 3, table `Live_Dashboard`. The dashboard is a client; the robot is the server
  ([`Network.kt` line 18](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/Network.kt#L18)). [code]
- **Keys** (robot side in [FalconLibrary](https://github.com/FRC5190/FalconLibrary/blob/928db04e8b64435b2ebe5cb2b981757b799c7a46/wpi/src/main/kotlin/org/ghrobotics/lib/debug/FalconDashboard.kt)):
  `robotX`, `robotY` (feet), `robotHeading` (radians), `isFollowingPath` (boolean), `pathX`, `pathY`, `pathHeading`
  (the follower's current reference point), and `visionTargets` (string array of JSON, x and y in **meters**, angle in
  degrees). Units are mixed on one table: feet for poses, meters and degrees for targets. [code]
- **Loop:** a coroutine polls every 20 ms (`delay(20)`, line 70), builds two poses, and redraws only what changed
  (`robotPose != lastRobotPose`). All chart updates are posted to the JavaFX thread. [code]
- **Trail logic** (lines 48 to 66): on the rising edge of `isFollowingPath`, clear both trails; while it stays true,
  add the actual pose to the robot trail and the reference pose to the path trail whenever either changes; when it goes
  false, stop adding but keep the trails on screen. So after each auto path, you see the commanded path and what the
  robot really did, overlaid, until the next path starts. [code] This is the most useful single idea in the tool.
- **Robot outline:** a 5-point polygon, the four corners plus a point 4 in ahead of the front center, so the outline has
  a nose that shows which way is forward ([`FieldChart.kt` lines 103 to 125](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/livevisualizer/charts/FieldChart.kt#L103)). Each corner is `pose.transformBy(offset)`, that is
  `x' = x + dx cos(h) - dy sin(h)`, `y' = y + dx sin(h) + dy cos(h)`. [code]

**Weak points** (useful as a "do not do" list) [code]:
- No timestamps. Values are sampled at whatever moment the 20 ms poll runs, so the actual and reference trails are not
  time-aligned, and short events can be missed. There is no recording or replay.
- No error number. You see the gap between trails but nothing computes it.
- Robot size and field size are constants in code; changing the IP needs an app restart.
- Vision targets are rebuilt as new JavaFX nodes every 20 ms.
- Settings are a positional array: adding a field breaks old files, and a bad file is silently deleted.

### 3.2 The trajectory generator

- **Splines:** it calls WPILib's `TrajectoryGenerator`
  ([`GeneratorView.kt` line 196 on](https://github.com/Team4414/FalconDashboard/blob/4de4e0eeba380a603cbe2f9ae83cad4f736e0882/src/main/kotlin/org/ghrobotics/falcondashboard/generator/GeneratorView.kt#L196)).
  With **Clamped Cubic** on, only the start and end headings are fixed and the interior points are plain (x, y)
  translations: WPILib picks the interior tangents so the path is smooth (clamped cubic Hermite splines). With it off,
  every waypoint has a heading and WPILib uses quintic Hermite splines. [code; the spline types are WPILib behavior,
  see the [WPILib trajectory docs](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/trajectories/trajectory-generation.html)]
- **Speed profile:** WPILib's time parameterization does a forward pass (`v_i^2 <= v_(i-1)^2 + 2 a_max ds`), a backward
  pass from the end speed, and caps each point by constraints. The one constraint added here is centripetal
  acceleration: `v^2 * |kappa| <= a_c,max`, so `v <= sqrt(a_c,max / |kappa|)` where `kappa` is the path curvature.
  4414's default `a_c,max` = 3.0 ft/s^2 (about 0.09 g) is gentle: it slows the robot hard in turns. [code, calc]
- **Live feedback:** any edit (drag a box, type a number) regenerates the path and redraws both the position and the
  velocity charts at once. The 0.02 s dots on the path are evenly spaced in time, so dot spacing shows speed. [code]
- **Round trip:** export the waypoints as Java, and paste Java back in to edit it later (`loadFromText`). [code]
- **Bugs found** [code]:
  - In the clamped-cubic branch the interior list is cut with the expanded list (`wayPoints`, after path finding) but
    the original length (`waypoints.size`), line 228. With path finding on, the inserted interior points get dropped.
  - `loadFromText` finds numbers by fixed character offsets (29 or 36) and a length test (> 79), lines 160 to 184. Any
    other formatting (a different variable name, `Units.inchesToMeters`, no `new`) fails.

### 3.3 The experimental path finder (FalconLibrary)

[`PathFinder.kt`](https://github.com/FRC5190/FalconLibrary/blob/928db04e8b64435b2ebe5cb2b981757b799c7a46/core/src/main/kotlin/org/ghrobotics/lib/mathematics/twodim/trajectory/optimization/PathFinder.kt), MPL-2.0 [code]:

1. **Nodes:** each obstacle rectangle's corners, pushed out diagonally by `robotSize / sqrt(2)` in x and y (line 39),
   plus the crossing points of "channel center lines" (lines halfway between two parallel walls that are at least half a
   robot apart, line 201). Nodes outside the field or inside an obstacle are dropped.
2. **Search:** Dijkstra (line 121). An edge from node u to node v is allowed if a box two-thirds of the robot size,
   swept from u to v, hits no obstacle (line 173). Edge cost is straight-line distance.
3. **Smoothing:** a cubic spline through the found nodes, parameterized by distance traveled, sampled at only 4 points
   (start, 2 interior, end, line 66); headings come from the spline's slope (`atan2(dy/ds, dx/ds)`).
4. **Limits:** the obstacles are the 2018 FRC field; the field rectangle is half the field (27 x 27 ft, line 235); the
   smoothed path is **not** checked for collisions again, so the spline can cut a corner that the graph avoided.

---

## 4. 4414's 2026 software (binder site and Chief Delphi; no code is public)

### 4.1 Where the code is

- [github.com/Team4414](https://github.com/Team4414) has 7 public repos; the newest push is FalconDashboard (2021-10-21).
  None is 2026 robot code. GitHub repo search for 4414 and HighTide found nothing for 2026. [code]
- In the [binder thread](https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602), a 4414
  mentor says some tools cannot be open-sourced, and the team offers to explain approaches instead. In the
  [2023 Tsunami thread](https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584) the team also kept its
  swerve software private. [CD] So: **4414 2026 code: not public** [as of 2026-12-11].

### 4.2 The robot, in one line

RIPCURRENT: 25 x 32 in swerve (7.67:1, "for lower current draw"), a turret (55.7:1 on one Kraken X44, cable chain with a
constant-force tensioner), a 3 in flywheel on four X44s with copper mass, a hood on a sector gear (85.3:1), a "dye
rotor" indexer, and a hopper of 85+ balls. [site: [2026.team4414.com](https://2026.team4414.com/)]

### 4.3 Precomputed shot map, picked for robustness [site]

From the binder's Software section and its two images
([software.webp](https://2026.team4414.com/binder_assets/CadPhotos/software.webp),
[shot calculator.webp](https://2026.team4414.com/binder_assets/WebAppPhotos/shot%20calculator.webp)):

1. For a grid of inputs (distance to the goal, robot radial speed), simulate **every** (launch angle, launch speed)
   pair and keep the ones that score. In the side view, the upper limit trajectories are drawn green and the lower
   limit red.
2. Plot the scoring set in **angle-speed space**: a band between a lower speed curve (just clears the front lip) and an
   upper speed curve (just reaches the back), both U-shaped in angle.
3. Pick the **most robust** shot in that band: the image marks one point with a yellow ellipse, and the Shot
   Calculator screenshot has a panel headed "Tolerance Region (Rhombus)" (partly cut off at its bottom edge). Readings,
   by image (three different images, three different inputs):
   - `software.webp`: 55.0 deg at 8.20 m/s, speed -0.31/+0.31 m/s, angle -13.0/+6.0 deg, time of flight 1.165 s.
   - `shot calculator.webp`: 52.9 deg at 8.27 m/s, speed -0.29/+0.29 m/s, angle -7.9/+8.1 deg.
   - Chief Delphi post 116, second image
     ([20949547...cd3ac9af.png](https://www.chiefdelphi.com/uploads/default/original/4X/2/0/9/20949547a467df3f5a81016b2d250be4cd3ac9af.png)):
     56.1 deg at 8.32 m/s, -0.32/+0.32 m/s, -12.1/+5.9 deg (also listed in `source-4414-site.md` 3.1).
   [site and thread, read from the screenshots; re-checked 2026-12-11]
4. Fit a **2nd-order polynomial** over the grid so the robot gets hood angle and flywheel speed in microseconds. A 3D
   plot shows angle as a near-flat surface over distance (about 1 to 6 m) and radial speed. [site]
5. The polynomial handles **radial** robot speed (toward or away from the goal). **Tangential** speed (across the shot
   line) is handled at run time by the turret with 3D vector math. [site]

My reading of the math [UNVERIFIED, not stated by 4414; `source-4414-site.md` 3.1 uses the same reconstruction]:
- A "rhombus" tolerance region is a diamond in (speed, angle): `|dv|/a + |dtheta|/b <= 1`. Picking the point whose
  largest diamond still fits inside the scoring band maximizes how much combined speed and angle error the shot
  survives. It is the same goal as Queen Bee's "most robust elevation" score in `SHOT-PHYSICS.md` 9.4
  (`min(margin / sigma)`), but measured in launch space instead of at the target plane.
- A full 2nd-order polynomial in two inputs has 6 terms:
  `f(d, v_r) = c0 + c1 d + c2 v_r + c3 d^2 + c4 d v_r + c5 v_r^2`, one set each for hood angle and wheel speed.

Notes for Queen Bee:
- The split "radial into the fit, tangential into the turret" is cheaper than Queen Bee's full field-frame vector
  subtraction (`notes-practice-shooting.md` 7.1) and slightly less exact (tangential speed also changes the needed
  launch speed a little). Queen Bee's method stays; 4414's is a good second opinion for a JUnit cross-check.
- The plot itself is the borrow: show the scoring band, the chosen point, and its tolerance box for the current range.

### 4.4 Tilt-compensated shooting [site, CD]

- Binder: robot pitch and yaw transform the 3D shot so the robot can shoot while on the bump and under defense. [site]
- CD post by a 4414 mentor (paraphrased): the hub, feed, and pass shots send their nominal turret and hood setpoints
  through a helper first. It runs only when a config flag is on, a shoot-on-the-fly tilt lockout is off, and total tilt
  is over **2 degrees**. It builds the desired launch vector in the world frame from the nominal turret and hood
  angles, rotates it back through the robot's yaw, pitch, and roll, and turns the result into a new turret azimuth and
  hood elevation. Unit tests check that the optimized solver matches the older full `Rotation3d` math. The code was
  written by an AI agent in one run. [CD]

The math, in plain steps [calc; sign conventions depend on your axis choice]:

```
d_world = [cos(el) cos(az), cos(el) sin(az), sin(el)]      desired launch direction (level robot, robot yaw frame)
d_body  = R(roll, pitch)^T * d_world                        the same direction seen by the tilted chassis
turret  = atan2(d_body.y, d_body.x)
hood    = atan2(d_body.z, hypot(d_body.x, d_body.y))
```

How big it is [calc]: with elevation 50 deg and 5 deg of pitch, a forward shot needs the hood about 5 deg lower (the
tilt adds straight to elevation), while a sideways shot needs the **turret** about 6 deg off and the hood only 0.3 deg.
For a sideways shot the turret error is about `atan(sin(pitch) * tan(elevation))`. At Queen Bee's 140 in (3.56 m), 2 deg
of tilt and a 50 deg launch give about 2.4 deg, roughly 0.15 m (6 in) sideways at the target.

### 4.5 Development practice [site, CD]

- **AI-first:** agents draft features, humans review, logs are fed in as context when debugging. [site]
- **State machines, no command framework,** because it is easier for an agent to reason about. [site] Queen Bee's
  state-based Superstructure (`notes-user-frc.md` 2.1) already agrees.
- **Skill files** that teach agents to build autos, parse logs, and optimize loop time. [site]
- **Fast path must equal slow path:** the tilt solver's tests compare the optimized math to the reference math. [CD]

### 4.6 Tide Apps (in-house tools) [site]

| Tool | What it is (paraphrased) | Dashboard lesson |
|---|---|---|
| Nautilus | Auto path planner and viewer; the image draws the true chamfered robot outline at each waypoint, in a different color each, with a heading arrow, over a 3D-rendered field ([image](https://2026.team4414.com/binder_assets/WebAppPhotos/nautilus%20autonomous.webp)) | Draw the real footprint, not a box, at key poses, so clearance to field structures is visible. |
| Autonomous Sim | Shared drawing of all three alliance autos for match strategy | Plan partner autos together; check for crossings. |
| Shot Calculator | Physics sim for exit speed and release angle (section 4.3) | Show the scoring band and tolerance. |
| TidePower | Drop in a `.wpilog`; get duration, total energy (Wh), peak robot power (W), and per-subsystem energy, peak power, and average power, with summary, timeline, and table tabs ([image](https://2026.team4414.com/binder_assets/WebAppPhotos/power%20analyzer.webp); the sample shows 335 s, 64.76 Wh, 2,424 W peak) | Energy per subsystem from logs finds the battery hog. |
| TideLogs | A server that hosts AdvantageScope logs so anyone can open any log anywhere | Logs belong on a shared server, not one laptop. |
| TideShot | Balls-per-second analyzer | Measure feed rate from video or logs. |
| TideScout, Film Review, Pick Lists, TideMatch, TideSim, TideParts | Scouting, video review with data, picklists, match review on iPad, an early-season strategy game, inventory | Out of scope for robot code. |

---

## 5. What is impressive or novel

1. **Reference-versus-actual trails that reset on each new path** (FalconDashboard, 2019-2021). Simple, cheap, and it
   answers the first question after every auto: did the follower track? [code]
2. **Choosing the shot by tolerance, shown as a picture.** Many teams fit "the" shot per distance; 4414 shows the whole
   scoring band and picks the center of the largest error box, then fits a polynomial. [site]
3. **Tilt compensation with a threshold and a lockout**, tested against the slow reference math. [CD]
4. **A tool for each question** (energy, feed rate, shot, path, logs), each tiny and single-purpose, mostly built with
   AI help. [site, CD]
5. **Agent skill files** as part of the codebase, so the robot software is easy to work on with an assistant. [site]

---

## 6. What Queen Bee and Kinetic could borrow (with the FTC mapping)

FTC facts that shape every item: Control Hub (Android, Java), no NetworkTables (Kinetic has its own protocol over
Wi-Fi), no CAN or PDH, mecanum drive, goBILDA Pinpoint (I2C) for odometry, the hub IMU for pitch and roll, Limelight 3A
for tags, 8 servo ports per hub, and R704 limits on what may run in a match [VERIFY TU13].

| # | Idea | Source | FTC and Kinetic mapping | Where |
|---|---|---|---|---|
| B1 | **Actual-vs-reference trail per path**, cleared on the rising edge of "following," kept on screen after; plus the time-aligned error (along-track, cross-track, heading) as numbers | FalconDashboard `Network.kt` | Publish the follower's reference pose each loop with the same time stamp as the fused pose (Pedro's closest point already goes out as `targetPose` through the Kinetic adapter). Kinetic Drive Tuning already reports cross-track error for its own tests; the ask is the same trail and error during any AUTO, and in Replay. [VERIFY whether Kinetic already draws the trail outside Drive Tuning] | Kinetic request; Queen Bee `Auto/*` topics |
| B2 | **Time stamps on every value; never poll and hope** | FalconDashboard weak point | Kinetic already sends values from the robot loop; keep the capture time on fused pose, reference, and shot topics so the app can align them. | Queen Bee telemetry |
| B3 | **Footprint, not box**: draw the real outline with a nose arrow at key poses and in the live view | FalconDashboard outline, Nautilus | `Kinetic.setRobotExtents` gives a box; Queen Bee's shields and turret may stick out. Ask for a polygon footprint, or draw it with `Kinetic.field().poly()` at waypoints. [VERIFY] | Kinetic request (small) |
| B4 | **Shot band plot**: for the current range, the scoring band in (hood angle, exit speed), the chosen point, its tolerance box, and the measured shot dots | 4414 Shot Calculator | Queen Bee's `ShotSurface` can export the band for a range on the desktop; on the robot, publish the chosen point and margins only (cheap). Fits next to request G2 (robot-published shot prediction) in `notes-kinetic.md`. | Desktop tool first; Kinetic later |
| B5 | **Tilt check**: compute tilt from the hub IMU's pitch and roll; if over a threshold (start at 2 deg, like 4414), correct turret and hood with the rotation in 4.4, or refuse the shot | 4414 CD post | The hub IMU (BHI260AP on newer hubs) gives pitch and roll; `LOCALIZATION.md` reads them every 25th loop, which is too slow at release: read them on the shot loop when a shot is armed. The hub may not be mounted level: calibrate the zero on a flat floor. First **log tilt at every release** and compare to misses; build the correction only if tilt is often over 1 deg [est]. JUnit: fast path equals a full 3D rotation within 1e-9. | Queen Bee `shot` package |
| B6 | **Polynomial fallback** for hood and wheel speed over (range, radial speed), 6 terms each | 4414 shot map | A cross-check and an emergency fallback if the surface file fails to load. Microseconds on the hub. Keep the vector method as the main path. | Queen Bee JUnit and fallback |
| B7 | **Energy and peak power per subsystem from logs** | TidePower | FTC has no PDH. `DcMotorEx.getCurrent()` costs a hub command per read (`notes-kinetic.md` section 6), so: read one motor per loop in turn (a 4-loop cycle for 4 drive motors) in practice and test OpModes only, plus hub battery volts every loop. Energy `E = sum(V * I * dt)`, reported per subsystem in Wh, peak W, mean W. Servos have no per-port current. [VERIFY which bus currents `LynxModule` exposes] | Kinetic Logs page request; Queen Bee test OpMode |
| B8 | **Logs on a shared place** | TideLogs | Copy WPILOG files from the hub to a team folder after each session; Kinetic's Logs page lists them. | Team practice |
| B9 | **Agent skill files** in the Queen Bee repo: "build an auto from the planner config," "summarize a WPILOG's shots and misses," "find the slow part of a loop from timing topics" | 4414 binder | Fits how this project is already built. Each skill lists the files, the commands, and the checks to run. | Queen Bee `.claude/skills/` [proposal] |
| B10 | **Fast path equals slow path tests** for every optimized math routine (shot surface vs RK4, tilt vs full rotation, polynomial vs surface) | 4414 CD post | `TEST-PLAN.md` already has cross-checks for the shot; extend the pattern to tilt and any lookup table. | Queen Bee tests |
| B11 | **Live velocity chart next to the path editor**, regenerating as you drag | FalconDashboard generator | Kinetic's Auto Builder already profiles paths [VERIFY it shows speed vs time]; Pedro paths have no time profile, so show Pedro's predicted speed if the adapter can. | Kinetic (check first) |
| B12 | **Path finder lesson**: always collision-check the **smoothed** path, not just the graph | FalconLibrary `PathFinder.kt` | Applies to Kinetic `pathfindTo` and Queen Bee's planner legs: after smoothing into Bezier curves, sweep the real footprint along the curve against field structures. [VERIFY what Kinetic checks] | Kinetic and Queen Bee planner |

### 6.1 A checklist for a driver-facing and a debugging dashboard

From FalconDashboard, the 4414 tools, and what both lack:

**Driver screen (match):** field with robot footprint and forward nose; shot readiness (one big go or no-go with the
failing reason); held ball count; turret angle and soft-limit margin; battery volts; loop time; Limelight fix age. Large
text, nothing that needs reading mid-drive. (R704: confirm what may be shown or connected during a match [VERIFY].)

**Pit and debug screen:** actual vs reference trail and error numbers per path (B1); vision targets and tag fixes drawn
where the robot thinks they are; fused pose vs raw odometry vs camera pose as three traces; the shot band with the
chosen point (B4); per-subsystem energy (B7); every value time-stamped and recorded, with replay; settings stored with
names, not positions.

---

## 7. Open items

1. [VERIFY] Does Kinetic already draw a reference-vs-actual trail during AUTO and Replay outside Drive Tuning (B1)?
2. [VERIFY] Can `Kinetic.setRobotExtents` take a polygon, or does the field drawing need `Kinetic.field().poly()` (B3)?
3. [MEASURE] Tilt at release on the real robot (B5): log pitch and roll at every shot for one practice session.
4. [VERIFY] Which current readings the REV hub gives without a per-motor command (B7).
5. 4414's 2026 code: re-check github.com/Team4414 and the binder thread after the season; nothing public as of today.

## Sources

- Team4414/FalconDashboard: https://github.com/Team4414/FalconDashboard (HEAD `4de4e0e`), commits
  https://github.com/Team4414/FalconDashboard/commits/master
- FRC5190/FalconDashboard (upstream): https://github.com/FRC5190/FalconDashboard
- FRC5190/FalconLibrary (MPL-2.0): https://github.com/FRC5190/FalconLibrary , files linked above at `928db04`
- 4414 2026 binder: https://2026.team4414.com/ and https://2026.team4414.com/print.html
- Binder images: https://2026.team4414.com/binder_assets/CadPhotos/software.webp ,
  https://2026.team4414.com/binder_assets/WebAppPhotos/shot%20calculator.webp ,
  https://2026.team4414.com/binder_assets/WebAppPhotos/nautilus%20autonomous.webp ,
  https://2026.team4414.com/binder_assets/WebAppPhotos/power%20analyzer.webp
- Chief Delphi, 2026 binder thread: https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602
- Chief Delphi, 2023 Tsunami thread: https://www.chiefdelphi.com/t/team-4414-hightide-2023-robot-tsunami/428584
- WPILib trajectory generation: https://docs.wpilib.org/en/stable/docs/software/advanced-controls/trajectories/trajectory-generation.html
