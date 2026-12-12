# Tool research: frc4206 (frc4206.com, "FRC Sim")

Part of the simulator survey for Queen Bee. This file covers frc4206.com: what it is, who makes it, and how it
handles each topic in the request (physics, 3D CAD, mechanism poses, trajectories, motion limits, PID tuning,
current, loop time, AprilTags, and odometry). It adds to, and does not repeat, `docs/design/notes-kinetic.md`
(Kinetic's own sim) and `docs/design/notes-practice-shooting.md` (the shot solver).

**How I read it (2026-12-11).** I read the public pages and the browser-side JavaScript the site serves to every
visitor (`/landing.js`, `/app.js`, `/core.js`, `/scene.js`, `/cad.js`, `/halsim.js`, `/deploy.js`, `/store.js`),
plus `/LICENSE`, `/NOTICE`, `/robots.txt`, `/sitemap.xml`, the privacy and terms pages, and github.com/frc4206.
I did not import a repository, press "Build & run," upload CAD, buy anything, or download or run any program. The
server code (`server.js`, `lib/ingest.js`, `lib/parse.js`, `lib/sandbox.js`) is not public, so anything about it
comes from the site's own words and is marked as such. I read the public repository list at `/api/repos` once before
I saw that `robots.txt` asks crawlers to stay out of `/api/`; I did not read any other `/api/` or `/vendor/` path.
(The home page's own script, `landing.js`, calls `/api/repos` every time a browser shows the page, so the same list
is visible on [home].) The code is proprietary: **use ideas, not code.** Quotes are kept under 15 words.

**Second pass (adversarial check, same day).** Every URL below was reopened and every code claim re-read against the
served files. Corrections from that pass are folded into the text and listed in the "Verification log" at the end.
Statements marked **[inference from the code]** are my reading of the browser code, not something I ran.

Short URL names used below: **[home]** https://www.frc4206.com/ , **[sim]** https://www.frc4206.com/sim ,
**[core]** https://www.frc4206.com/core.js , **[scene]** https://www.frc4206.com/scene.js ,
**[cad]** https://www.frc4206.com/cad.js , **[hal]** https://www.frc4206.com/halsim.js ,
**[deploy]** https://www.frc4206.com/deploy.js , **[app]** https://www.frc4206.com/app.js ,
**[store]** https://www.frc4206.com/store.js , **[license]** https://www.frc4206.com/LICENSE ,
**[notice]** https://www.frc4206.com/NOTICE .

---

## 1. Bottom line

- **What it is.** frc4206.com is "FRC Sim" (page title "FRC Robot Simulator"), a free browser app. You paste a
  *public* GitHub repository of WPILib robot code. The server clones and parses it, and the page puts that robot on
  a 3D field you can drive with a keyboard or gamepad, run its PathPlanner autos on, dress with your own CAD, and
  play a 2:30 practice match in [home][sim]. An optional "Build & run" mode compiles the real robot program with
  Gradle in a locked-down container and attaches the page to its HAL over WebSocket, so the team's own code drives
  and the browser acts as the hardware [home][deploy].
- **Who.** Copyright "2026 Peter Ewan," operated from Texas; the travel page calls him an FRC parent [license]
  (https://www.frc4206.com/privacy.html, https://www.frc4206.com/team-travel.html). The domain uses Team 4206's
  number, links to github.com/frc4206, and uses `frc4206/26-c-0002` as the default repository [home][app]. Team 4206
  is also in Texas (Fort Worth; https://frc-events.firstinspires.org/team/4206), and the gear page says orders
  support "the team's robotics travel fund" without naming the team (https://www.frc4206.com/gear.html). The site
  never says it is an official Team 4206 project, and the GitHub org (9 repos) has no repository for it and no link to
  the site (https://github.com/frc4206). So the link to the team is likely but **[UNVERIFIED]**.
- **Open source?** No. Proprietary, "all rights reserved," no license granted by using the service [license]. Its
  browser code can be read (it is not minified) but not reused. Third-party parts: three.js r160 (MIT) and
  occt-import-js 0.0.23 (LGPL-2.1, for STEP and IGES) [notice].
- **Price and platform.** Free, no account. Paid for by Google AdSense ads, a "gear" shop (Stripe checkout and
  drop-ship partners), and travel-agent referrals (https://www.frc4206.com/privacy.html,
  https://www.frc4206.com/gear.html, https://www.frc4206.com/team-travel.html). Runs in any WebGL browser; gamepads
  through the browser Gamepad API [app].
- **How current.** New and active. The sitemap lists four pages, all dated 2026-11-13
  (https://www.frc4206.com/sitemap.xml); privacy and terms are dated November 16, 2026
  (https://www.frc4206.com/privacy.html, https://www.frc4206.com/terms.html). The home page lists 16 loaded repos:
  seven of Team 4206's plus others such as 254, 1678, 1899, 3419, and 5026; the newest shows a commit "6d ago" [home].
  (Those ages are each repo's last commit, not when the site synced it; the first pass's "sync times on 2026-12-11"
  came from the one-time `/api/repos` read and is not rechecked: **[UNVERIFIED]**.)
- **Fidelity in one line.** It is a **kinematic** sim with good tooling around it. There is no motor model, mass,
  friction, traction, current, battery, or sensor noise; the site says plainly that current, brownouts, CAN latency,
  and defense are not modeled [home]. Its strengths are elsewhere: reading a team's real project, replaying its autos
  as command trees with a timeline, mounting CAD in the browser (including STEP), a field editor, and the
  "your real code drives, the browser is the plant" bridge.
- **Biggest ideas for Queen Bee and Kinetic** (section 6): a project-reader with an explicit "what I could not read"
  list; an auto replay with a command-scheduler timeline; a bindings list parsed from code; CAD mount points that
  articulate from mechanism state; in-browser STEP import with a clean LGPL setup; and an "honest about limits" panel.

---

## 2. Identification

### 2.1 The earlier guess, and why it was half right

The first pass of this survey (same file, earlier on 2026-12-11) could not find a simulator named frc4206. It
treated the GitHub org of FRC Team 4206 (Robo Vikes, Fort Worth, Texas; https://github.com/frc4206,
https://frc-events.firstinspires.org/team/4206) as the best match, at low confidence, and analyzed its robot code.

- **Wrong on the main point.** "frc4206" is a real simulator web app at frc4206.com, not a robot-code org.
- **Right on the link.** The site is built around that org's code. Its example repo is `frc4206/26-c-0002` [home];
  its shot model reads two tables by the exact names that repo uses, `hdssm` (distance to flywheel RPM) and `hdftm`
  (distance to flight time) [core]
  (https://raw.githubusercontent.com/frc4206/26-c-0002/main/src/main/java/frc/robot/RobotContainer.java); and its
  aim-assist follows the same idea as that repo, including slowing translation to 10% while aiming, though with a
  different gain and no camera in the loop (section 4.4). So the robot code analysis kept in Appendix A is still the
  best guide to what the sim was tuned against.
- **Why the search missed it.** The site is about a month old (sitemap dated 2026-11-13), its `robots.txt` blocks
  AI and dataset crawlers (CCBot, GPTBot, ClaudeBot, Google-Extended, and others) from the whole site
  (https://www.frc4206.com/robots.txt), and a fresh search for "frc4206.com" simulator on 2026-12-11 still returned
  no page from it (web search, no hit). Searches tried in the first pass: "frc4206" simulator; FRC 4206 sim with
  Chief Delphi and 2026; "4206 simulator"; the digit swaps frc6204, frc4260, frc2046, frc4026; and 6328 as a typo.
- **Still not related:** the 2018 POWER UP game simulator whose README credits Team 4206
  (https://github.com/jackderuntz/FRC-PowerUp-Simulator) is a separate, old project (an IntelliJ project; "Java Swing,
  no physics" is from the first pass and was not rechecked: **[UNVERIFIED]**).
- **Name check:** FIRST lists the team as "Robo Vikes" (https://frc-events.firstinspires.org/team/4206); the GitHub
  org calls itself "The Robovikes" (https://github.com/frc4206).

### 2.2 Tech stack

| Layer | What | Source |
|---|---|---|
| Server | `server.js`, `broker.js`, `lib/ingest.js`, `lib/parse.js`, `lib/sandbox.js`, `scripts/sync.js`; the `.js` names suggest Node.js [inference] | [license] |
| Repo import | Server clones public repos into a server-side cache and parses them into a "manifest" (constants, paths, autos, named commands, bindings, subsystems, TOML configs, AprilTag layout, warnings) | [notice], [app], https://www.frc4206.com/landing.js |
| Sandbox | Docker image, an allowlist proxy, and a firewall service; Gradle build with vendor libraries pulled from their Maven repos at build time; no network otherwise, CPU and time limits; **one session for the whole server** | [license], [notice], [home], [deploy] |
| Robot link | WPILib's HALSim WebSocket protocol (`/api/sim/ws`), JSON messages with `<` for outputs and `>` for inputs; one joystick (port 0) only | [hal], [deploy] |
| Front end | Plain ES modules, no framework; three.js r160 with OrbitControls and STL, OBJ, and GLTF loaders; occt-import-js (OpenCascade as WebAssembly) for STEP and IGES. An MTL loader is shipped but `cad.js` never imports it, so OBJ material files are not applied [inference from the code] | [notice], [sim], [cad] |
| Storage | Field layouts and settings in `localStorage`; imported CAD bytes in IndexedDB, re-parsed on load; "nothing here leaves" the visitor's machine | [store] |
| Languages read | Java projects (all 16 listed repos are Java per the one-time `/api/repos` read; not rechecked); TunerConstants, YAGSL, or plain `Constants.java` for swerve. C++ and Python support **[UNVERIFIED]** (not mentioned) | [home], https://www.frc4206.com/api/repos |

**Privacy note for the team.** Loading a repository lists it publicly on the site and lets anyone run it in the
sandbox (https://www.frc4206.com/terms.html). The site also runs ad cookies. Only public repos are accepted.

---

## 3. How the app runs

- **Main loop.** One `requestAnimationFrame` loop in the page. Each frame: dt = real frame time, capped at 50 ms,
  times a "Sim speed" multiplier; then the Build & run hook, input, `sim.step(dt)`, game step, scene update, render,
  panels [app]. So the step is **variable and tied to the display rate** (about 16.7 ms at 60 Hz), not fixed. The
  model has no random terms, so seeding does not apply; runs still are not repeatable, because dt changes with frame
  timing [inference from the code].
- **Two drive modes.**
  1. *Model mode (default).* The page's own `RobotSim` drives the robot from keyboard or gamepad, or replays a
     chosen auto [core]. Keys: WASD or arrows drive, Q and E turn, Shift is 25% speed, Space aims, G intakes,
     H stows the intake, F feeds, 0 stops the flywheel, R zeroes heading; on a gamepad the right trigger sets a fixed
     2750 RPM flywheel and the left trigger aims [app][sim]. Driving is always field-relative with +x away from the
     blue wall, so on the red alliance "forward" moves toward the red driver [inference from the code].
  2. *Build & run mode.* The real robot program runs on the server. The page checks a 40 ms timer once per frame and
     then sends joystick axes and buttons, the simulated gyro heading, and drive-encoder travel; a driver-station
     heartbeat goes every 100 ms on its own timer. Because the 40 ms check only runs on a frame, the real rate is
     frame-quantized: at 60 Hz it is every third frame, about 50 ms (20 Hz), not 25 Hz [inference from the code]. The
     page reads motor outputs back and turns them into chassis motion only while the robot is enabled and the "drive
     the 3D robot from its motor outputs" box is checked; otherwise the page model drives [deploy][hal][sim].
- **Panels.** Side tabs Drive (driver station, auto chooser, sim speed, match), Code (Build & run, driver station,
  HAL devices, build log), CAD, and Field; inspector tabs Bindings, Code, Autos, and Specs; telemetry for pose, speed,
  omega, clock, per-module speed and angle, shot data, match score; a command scheduler timeline [sim][app].

---

## 4. Topic by topic

### 4.1 Physics models

From [core] `integrate()` and `resolve()`:

- **Chassis:** a commanded field velocity (stick × `speedAt12Volts`, or PathPlanner's max speed, default 4.5 m/s)
  approached under a single **vector acceleration cap** (PathPlanner `defaultMaxAccel`, default 6 m/s²), with a
  turn-rate cap (PathPlanner `defaultMaxAngVel`, default 270°/s) and a separate angular-acceleration cap (default
  720°/s²). Translation and rotation are capped independently, so a hard turn never costs translation as it would on
  real swerve modules. The update is semi-implicit Euler: velocity first, then x += vx·dt with the new velocity. No
  mass, inertia, motor curve, friction, wheel slip, or battery.
- **Tank drives** cannot strafe; their command is rotated into the field frame. The same path is used for any robot
  in Build & run mode (section 4.9).
- **Collisions:** the robot is a circle with the bumper's *circumscribed* radius, clamped to the field and pushed out
  of solid boxes (along the shallower axis) or circles. Boxes are axis-aligned in the collision test even though the
  renderer can rotate them. Only the pose is corrected; the velocity is not, so a robot pinned against a wall still
  reports full speed in telemetry and keeps adding wheel travel in Build & run mode [inference from the code]. No
  contact forces, no rotation from impacts, no robot-robot contact (no other robots).
- **Game pieces:** 15 cm balls laid on a 5 × 5 grid across mid-field; the bumper pushes floor balls out of a smaller
  circle (half the narrower bumper side plus the ball radius); the intake grabs any ball within 0.36 m of a point
  8 cm ahead of the front bumper; capacity 8; one shot every 0.3 s when the feeder runs and the flywheel is above
  200 RPM [core].
- **Shot model (table-driven, not ballistic):** ratio = flywheel RPM ÷ table RPM for this distance (clamped 0.2 to
  2). Range = distance × ratio² (the drag-free rule that range grows with speed squared at a fixed launch angle and
  equal launch and landing heights); flight time = table time × ratio (also the drag-free rule). Both assume exit
  speed is proportional to flywheel RPM. Landing point = robot + heading × range + robot velocity × flight time, so the
  ball always leaves along the chassis heading (no turret). It counts as scored if it lands within 0.6 m of the goal.
  The ball's height is drawn as a parabola for show only. With no tables, it falls back to 1500 + 300·d RPM and
  0.5 + 0.12·d s, and a generic goal at 28% of the field length [core]. If the team's tables were measured on a real
  robot (likely, but **[UNVERIFIED]**), they already include drag at table speed; only the scaling away from table
  speed is drag-free.
- **Flywheel:** a first-order lag toward its target, rpm += (target − rpm) × min(1, 2.2·dt) (time constant about
  0.45 s), snapped when within 1 RPM [core]. No inertia, no current, no speed drop when a ball passes through.
- The site calls the motor-output-to-chassis mapping in Build & run mode a heuristic [home][hal].

**Compared with the others:** the lowest physics fidelity in the survey. FRS, MoSim, and maple-sim all model motors,
traction, and contact (`topic-physics.md`); even CTRE's swerve sim uses DC-motor plants. It is closest to
frc2026sim's flow-level model, but with a 3D robot.

### 4.2 3D CAD rendering

From [scene] and [cad]:

- **Renderer:** three.js WebGL with soft shadow maps (2048² sun shadow), hemisphere plus directional light, fog,
  orbit camera with "Field," "Robot," and "Follow" views. One function maps WPILib (x forward, y left, z up) to
  three.js (y up): field (x, y, z) → (x, z, −y), and heading θ → rotation −θ about y. The comment says the
  convention lives "in exactly one place" [scene].
- **Placeholder robot:** bumper box, a heading wedge, and swerve modules drawn as wheels with a "vane" that turns to
  the module angle, grows with speed, and shifts green to red [scene].
- **CAD import:** STL, OBJ, GLTF/GLB natively; STEP and IGES through occt-import-js (OpenCascade WASM), loaded only
  when needed; 60 MB file cap; SolidWorks, Inventor, Fusion 360, NX/Creo (`.prt`), and CATIA native files are refused
  with a plain "export as STEP or STL" message [cad]. A STEP assembly comes in as one group of meshes with their
  colors, not as separate movable parts; a `.gltf` that points to separate `.bin` or texture files probably fails,
  because only the one dropped file is parsed [inference from the code]. Imports over 900,000 triangles get a
  "may run slowly" warning [app]. Each part is centered, set on the floor, given a default metal material if it has
  none, and auto-scaled **only** if its largest horizontal size is off from the bumper size by more than 5× (a units
  mistake such as millimeters read as meters), not to fit [scene]. Saved parts are not re-scaled on reload [app].
- **Placement:** per part scale, forward, up, left, pitch, yaw, and roll sliders, plus a mount: chassis, intake
  pivot, shooter, climber, or turret [sim][scene]. The sliders write three.js local axes directly, so two labels look
  wrong: "Left" sets three.js +z, which is the robot's **right** (field +y maps to three.js −z), and "Pitch" turns
  about the forward axis while "Roll" turns about the side axis, which is swapped from the usual robot meaning
  [inference from the code; not tried in the page].
- **LGPL handling:** the NOTICE says the STEP library is shipped unmodified, unminified, as a separate module so it
  can be swapped, with source available [notice]. A clean pattern if Kinetic ever bundles occt-import-js.

**Compared with the others:** AdvantageScope uses glTF robots with a configured component chain and real logged joint
values (`tool-advantagescope.md`); Synthesis turns full CAD assemblies into jointed physics bodies. frc4206 is
simpler (one mount per part) but the only tool here that takes **STEP in the browser** with no conversion step.

### 4.3 Mechanism poses and motion

From [scene] `articulate()` and `setModuleStates()`:

- Intake pivot eases toward −1.05 rad (about 60°) when deployed, by 12% of the gap *per frame* (so the speed depends
  on frame rate) [scene].
- Shooter mount spins at a visual 2% of the flywheel RPM [scene].
- Climber mount rises 0.4 m × |climber command| [scene].
- A turret mount exists but nothing turns it [scene]. The mount pivots sit at fixed guessed spots (intake at the
  front, 0.20 m up; shooter 0.45 m up at center; climber near the back), not at points read from the code [scene].
- Swerve modules show inverse-kinematics states of the robot's *true* velocity, rotated into the robot frame
  (vx − ω·y, vy + ω·x per module) [core]. There are no "target vs measured" states and no joint limits.
- In autos, named commands are mapped to mechanisms by **guessing from the code text** [core]: the class after
  `new` in the command's code; its last number as the power or RPM; and its `withTimeout(...)` value (else 1.5 s)
  as the duration. Class names containing "hopper," "feed," or "index" run the feeder; "flywheelspeed" or
  "setshooterrpm" set an RPM; "shoot" or "flywheel" set a percent and an RPM of percent × 6000; "intake" runs and
  deploys the intake; "climb" runs the climber. Anything else does nothing, and a name not found in the code is a
  1 s no-op.
- In Build & run mode no motor output is mapped to a mechanism, only to the chassis, so the intake, feeder, and
  flywheel stay as they were and the team's code cannot score in the match model [inference from the code].

**Compared with the others:** AdvantageScope and Mechanism2d show logged poses; MoSim drives jointed Unity
mechanisms. frc4206's poses are cosmetic, driven by on/off mechanism state, which is enough for a driving and strategy
view but not for checking reach, clearance, or timing.

### 4.4 Trajectories

From [core] `makeRunner()`, `profile()`, `polyline()`:

- **Autos run as command trees:** sequential, parallel, race, deadline, wait, named, and path nodes, matching
  PathPlanner's `.auto` format. Each wait, named, and path command is logged as a bar on a **scheduler timeline**
  (start, end, running); group nodes are not drawn as bars [core][app].
- **Timing at command boundaries.** When a command in a sequential group finishes, the next one starts in the same
  frame but is stepped with dt = 0; the code comment says the remaining time "belongs to the next command," but the
  unused part of the frame is actually dropped, and a wait also drops its overshoot past the set time. So each
  boundary can lose up to one frame (up to 50 ms × sim speed), and an auto with many steps reads slightly long, more
  so on a slow display [inference from the code].
- **Path following is replay, not control.** The server provides sampled path points (`samples`, presumably from
  PathPlanner's Bézier curves **[UNVERIFIED]**, server code not public). The page builds an arc-length table and
  moves the robot pose *directly* along it at the distance a **trapezoid profile** gives at time t. Velocity is then
  back-computed from the pose change. Heading is interpolated linearly *in time* (not distance) from the robot's
  current heading to the path's end rotation, the short way round; mid-path rotation targets, event markers, and
  constraint zones are not used [core]. Pose is still passed through the collision check, so a solid field element
  can shove the replayed robot [core].
- The trapezoid uses the path's global max velocity and acceleration (default 3 and 3) and its end velocity; it
  always starts from rest, so in a chain of paths with a nonzero end velocity the speed drops to zero at each joint.
  Triangular profiles are handled when the path is too short to reach cruise [core]. One edge case is not handled:
  if a short path has an end velocity it cannot reach from rest (v_end² > 2·a·length), the deceleration time comes
  out negative and the robot stops short of the path's end [inference from the code].
- If the auto resets odometry, the robot is placed at the first path's first waypoint and ideal start rotation [core].
- Choreo routines are advertised [home]; how they are converted is server-side **[UNVERIFIED]**.
- **Shooting on the move (aim assist, Space key):** target heading = atan2 toward the goal minus robot velocity ×
  table flight time at the *current* distance (one pass, no iteration); turn rate = 4.0 × wrapped heading error,
  clamped to the turn-rate cap; translation cut to 10%; flywheel set to the table RPM [core]. The robot code in
  `26-c-0002` does the same lead and 10% slowdown, but differs in three ways: it uses the joystick command × 0.1 as
  "velocity" and adds the lead only above 0.1 m/s; its gain is 1.0 × the max angular rate; and its position comes from
  a single visible AprilTag, with no turn at all when no tag is seen. The sim uses its simulated velocity and the true
  pose, so it never loses the target
  (https://raw.githubusercontent.com/frc4206/26-c-0002/main/src/main/java/frc/robot/RobotContainer.java,
  https://raw.githubusercontent.com/frc4206/26-c-0002/main/src/main/java/frc/robot/subsystems/VisionSub.java).

**Compared with the others:** PathPlanner and Choreo generate time-parameterized trajectories with motor and
traction limits; FRS and maple-sim make a controller *follow* the path against physics. frc4206 shows path *timing
and sequence*, not tracking error. Good for "does the auto do things in the right order, and how long is it."

### 4.5 Motion optimization (velocity, acceleration, jerk)

- Teleop: velocity cap plus one acceleration cap (vector) and one angular-acceleration cap [core].
- Autos: trapezoidal profile (velocity and acceleration caps) along arc length [core].
- **No jerk limit, no S-curve, no motor-torque curve, no time-optimal solve, no current-aware limits.** The landing
  page itself says "trapezoidal motion profile" [home].
- Compare: PathPlanner limits acceleration from the motor curve and current limit; Choreo solves time-optimal paths;
  MoSim uses an S-curve; CTRE Motion Magic adds jerk (`topic-motion.md`).

### 4.6 PID tuning and optimization

- **None in the sim.** The model mode is a perfect velocity follower (commanded speed reached at the acceleration
  cap), so gains do not matter there [core].
- The "Specs" tab shows the drive constants it parsed (drivetrain type and where it was found, free speed, gear
  ratio, wheel radius in inches, bumpers, mass from PathPlanner settings, WPILib year, language, tag count) and every
  TOML config file as key-value lists [app][sim]. For Team 4206 those TOML files hold per-motor PID and Motion Magic
  values (from the first pass; Appendix A). Display only: nothing in the page model reads the gains.
- In Build & run mode the team's own controllers run, but the plant they control is the kinematic chassis and the
  feedback sent back is idealized (4.9), so tuning results would not carry to a real robot [inference].
- Compare: WPILib SysId, PathPlanner's feedforwards, Pedro AutoTune, and MoSim's tire model (`topic-control.md`).

### 4.7 Current and current limits

- **Not modeled**, and the site says so: motor current and brownouts are listed under "Honest about limits" [home].
  No battery voltage is sent to the robot program in Build & run mode (only DS, joystick, gyro, and encoder messages)
  [hal][deploy].
- Compare: FRS has a brownout state machine and duty-clamp current limits; WPILib `BatterySim` and the vendor sims
  compute current and sag (`topic-electrical.md`).

### 4.8 Robot loop time and slowdowns

- **Not modeled** in the physics: CAN latency is listed as not modeled [home]. The page loop is frame-driven with a
  50 ms dt cap and a speed multiplier, so a slow browser slows or coarsens the sim rather than showing a loop overrun
  [app].
- In Build & run mode the robot program keeps its own real-time loop in the container while the browser sends
  inputs at most every 40 ms, in practice about every 50 ms (20 Hz) on a 60 Hz display, over a WebSocket; the two are
  **not lockstepped** [deploy][hal] [inference from the code]. So the robot code sees its gyro and encoders change in
  steps every two or three of its own 20 ms loops. Network delay between server and browser is real but not
  controlled.
- The driver-station message always says station Blue 1, FMS not attached, match time −1, whatever alliance the page
  is set to [hal]. Code that reads the alliance from the driver station will always see blue [inference from the
  code].
- The HAL panel shows message and device counts, the derived chassis command, the 14 busiest motor outputs (drive
  motors tagged), and traffic by device type, redrawn every 400 ms (2.5 Hz) because traffic "can be thousands of
  updates a second" [deploy].
- Compare: WPILib `SimHooks` lockstep, xRC's real-time vs game-clock check, AdvantageKit's deterministic replay
  (`topic-timing.md`).

### 4.9 AprilTags, alignment, and odometry

- **Tags:** read from the project's `deploy/` AprilTag layout and drawn as 16.5 cm squares on posts at each tag's x,
  y, z, and yaw (tag pitch and roll are ignored); can be hidden [home][scene]. The one-time repo-list read showed 32
  tags for `26-c-0002` (https://www.frc4206.com/api/repos; not rechecked).
- **No camera or vision sim:** no field of view, no detection, no PnP, no noise, no latency, no pose estimate. Tags
  are scenery [core][scene].
- **Odometry is ground truth.** The model has one pose; there is no separate "what the robot believes" pose [core].
  In Build & run mode the page writes the true heading, in degrees counterclockwise-positive, to any gyro device
  (`Gyro` or `AnalogGyro` as `angle_x`, or a SimDevice named like Pigeon, navX, or gyro as `Yaw`), and the **total
  distance traveled** plus the current speed (both always positive) to every SimDevice whose name ends in
  `RELATIVE ENCODER` [hal][deploy]. So reverse driving still counts up, all modules get the same distance, steer
  (absolute) encoders get nothing, and the value is in meters even where the code expects motor rotations
  [inference from the code]. Plain WPILib `Encoder` devices get nothing: `halsim.js` has a sender for them, but
  neither `deploy.js` nor `app.js` calls it [inference from the code]. WPILib's analog gyros and the navX report
  clockwise-positive angles, so for those the heading the code sees is likely mirrored [inference, not tested].
- **Which motors drive.** The page first looks for motor controllers that have a sibling encoder device named
  "... RELATIVE/ALTERNATE/ABSOLUTE ENCODER" and treats those as drive motors; if fewer than two are found, it uses
  every CAN motor (or every PWM channel if no CAN motor is moving). It sorts them by CAN ID or channel, calls the
  lower half "left" and the upper half "right," and averages each side into forward and turn, with no strafe. The
  result goes through the same speed and acceleration caps as the keyboard [hal][deploy]. Swerve robots are therefore
  driven as a tank in this mode, and steer motors can be counted as drive motors when they carry an absolute encoder
  [inference from the code]. The code comments say REV and CTRE controllers appear as named SimDevices; whether
  Phoenix 6 devices (which Team 4206 uses) show up over the HALSim WebSocket at all is **[UNVERIFIED]**.
- The R key, or a gamepad's first button, sets the *true* heading to 0 (a "zero gyro" that turns the robot itself)
  [app][sim].
- **Alignment:** only the aim assist above (true pose, no tag in the loop).
- Compare: PhotonVision sim, maple-sim's truth vs odometry, and Pedro's FusionLocalizer (`topic-vision-odom.md`).

---

## 5. Where it sits among the surveyed tools

| | frc4206.com | Nearest relatives |
|---|---|---|
| Input | The team's real GitHub repo, parsed | AdvantageScope reads logs; WPILib sim runs the code on your PC; robotpy-websim (old, browser) |
| Physics | Kinematic, accel caps, circle collision | FRS, MoSim, maple-sim (real); frc2026sim (flow-level) |
| 3D CAD | three.js; STL, OBJ, GLTF, **STEP and IGES in the browser**; five mount points | AdvantageScope (glTF, component chain); Synthesis (full assemblies) |
| Autos | PathPlanner command trees with timeline, kinematic replay | PathPlanner and Choreo previews; FRS and maple-sim follow with physics |
| Real code | Optional: Gradle build in a sandbox, HALSim WebSocket, browser as plant | WPILib HALSim GUI and halsim_ws; DeepBlueSim (Webots) |
| Current, loop time, vision | None | FRS, WPILib, vendor sims, PhotonVision sim |
| License | Proprietary, free to use, ads | Mixed (`SIMULATORS.md` section 10) |

**Unique in the survey:** zero-install "paste a repo, drive it" with static parsing of constants, autos, bindings,
TOML, and tags, plus an optional server-side build of the real code. **Weakest in the survey:** physics, sensors,
current, and timing.

---

## 6. What Queen Bee's desktop sim and Kinetic could borrow

Ranked by value. Queen Bee is FTC; this site only reads FRC WPILib projects, so these are ideas, not a tool to use.

1. **A project reader with a visible "could not read" list.** Parse the team's own FTC project (Pedro constants,
   OpMode names, gamepad bindings, hardware-map names, config files) into one manifest, and show a warning count with
   the list of what was skipped instead of guessing [home][app]. Fits Kinetic's setup pages and the desktop sim's
   loader.
2. **Auto replay with a command-scheduler timeline.** Show each step of an auto as a bar (start, end, running) under
   the field view [app][core]. For Queen Bee: Pedro path chains, waits, and mechanism actions on one timeline; a run
   that goes over 30 s is obvious at a glance.
3. **Bindings parsed from code, shown next to the controller.** Lets drivers check the map against the code [home].
   Kinetic's Controllers page could list the bindings it finds in the OpMode.
4. **"Honest about limits" panel.** A short, fixed list of what the sim does not model, always visible [home]. Cheap,
   and it stops a team from trusting a number the sim never computed.
5. **CAD mount points that move with mechanism state.** Chassis, intake pivot, shooter, climber, and turret groups
   that parts attach to, with per-part offset and rotation [scene]. For Queen Bee the turret mount must actually turn
   (frc4206's does not), and poses should come from logged or simulated joint values (AdvantageScope style), not
   on/off flags.
6. **STEP in the browser or Electron, done right.** occt-import-js as an unmodified, separately loaded module, loaded
   only on demand, with a size cap and a clear "export as STEP" message for native CAD files; keep the source offer
   in a NOTICE file [cad][notice]. Store the original bytes and re-parse on load rather than storing meshes [store].
7. **A table-driven shot mode as a cheap fallback.** Range ∝ (speed ratio)² and flight time ∝ ratio from the team's
   own range table, scored inside a radius [core]. Useful as a "no physics model yet" practice mode and as a check
   against the full flight model in `notes-practice-shooting.md`.
8. **One coordinate-conversion function** between the field frame and the renderer, used everywhere [scene]. (Even
   here, the CAD sliders bypass it and end up with a wrong-signed "Left" axis, section 4.2: route UI offsets through
   the same function.)
9. **Field editor with solid elements and JSON export** for practice layouts [sim][app].

**Do not copy:**

- Frame-driven, variable dt (Queen Bee plans a fixed 2 ms seeded step, `SIMULATORS.md` 11.1).
- Per-frame lerp smoothing (speed changes with frame rate).
- Dropping the leftover part of a step when one command ends; carry it into the next command instead.
- Sensor sends gated by a frame-checked timer (the real rate drifts with display rate); send on the fixed sim step.
- Correcting pose on a collision but not velocity (speed and wheel travel stay wrong while pinned).
- UI labels that do not match the axes they move (frc4206's "Left" and "Pitch"/"Roll" sliders); test each sign once.
- Pose set directly from the path (shows no tracking error); use a follower against the plant.
- Ground-truth odometry and true-pose aim assist; keep truth and belief separate (`SIMULATORS.md` 11.1 item 4).
- Guessing mechanism actions from class names and numbers in code text.
- Mapping motors to drive sides by CAN ID; Queen Bee should map by hardware-map names from its own config.
- A "zero gyro" button that rotates the true robot.

---

## Appendix A. Team 4206's robot code (from the first pass, still relevant)

The sim's shot and aim logic follows `26-c-0002`, so these notes on Team 4206's code still matter. Details and links
are in the first pass; this keeps the parts the summary files cite. The second pass rechecked the physics, paths,
shot-table, and shoot-on-the-move bullets against the linked files; the current-limit, vision std-dev, loop-health,
tuning, and "other ideas" bullets are carried over from the first pass and were not rechecked.

- **Stack:** WPILib command-based Java; CTRE Phoenix 6 swerve generated by Tuner X; PathPlannerLib; PhotonLib;
  AdvantageKit in `26-c-0002`; TOML config through the team's GPL-3.0 `battleaid` library
  (https://github.com/frc4206/26-c-0000, https://github.com/frc4206/26-c-0002, https://github.com/frc4206/battleaid).
  The robot repos carry no project license, so treat them as all rights reserved.
- **Physics:** none of its own; CTRE's swerve sim runs in a 4 ms `Notifier` with measured dt and battery voltage
  (https://raw.githubusercontent.com/frc4206/26-c-0000/main/src/main/java/frc/robot/subsystems/CommandSwerveDrivetrain.java).
- **Paths:** PathPlanner with P = 5 for translation and rotation; the planner's feedforwards are dropped (same file).
- **Shot tables** in `26-c-0002` `RobotContainer.java`: `hdssm` (1.4 m: 1675 RPM up to 5.0 m: 2825 RPM) and `hdftm`
  (1.4 m: 0.7825 s up to 5.0 m: 1.2375 s); the RPM table is not monotonic (2.1 m: 1875, 2.9 m: 1775)
  (https://raw.githubusercontent.com/frc4206/26-c-0002/main/src/main/java/frc/robot/RobotContainer.java).
- **Shoot on the move:** virtual target = hub − v·t(d), one pass, applied only above 0.1 m/s; v is the joystick
  command × 0.1, not measured velocity; heading error wrapped with atan2, gain 1.0, then scaled by the max angular
  rate; robot x and y come from the best single AprilTag, and the turn command is 0 with no tag in view (same file and
  https://raw.githubusercontent.com/frc4206/26-c-0002/main/src/main/java/frc/robot/subsystems/VisionSub.java).
- **Current limits:** shooter supply 60 A and stator 90 A; swerve drive stator 120 A ("slip current"); a TOML loader
  whose current-limit lines are commented out (`ShooterSub.java`, `TunerConstants.java`, `ConfigTalonFX.java` in
  `26-c-0000`).
- **Vision:** single-tag pose by chained transforms; vision heading std dev 99999 so the gyro owns heading; vision
  timestamps converted to the drivetrain's clock before fusing (`26-c-0002` `VisionSub.java`,
  `CommandSwerveDrivetrain.java`).
- **Loop health:** odometry frequency published from the measured period (`26-c-0000` `Telemetry.java`).
- **Tuning:** SysId routines with a 4 V drive step "to prevent brownout"; a 2024 SparkMax dashboard tuner that writes
  every loop and turns missing keys into 0 (`2024Carson` `SparkPIDTuner.java`).
- **Other ideas kept from the first pass:** battleaid's radial dead zone with named power curves and its fail-fast
  TOML loader (ideas only, GPL); a battery-ID scanner in `2024Carson` (`BatteryScanner.java`).

---

## Sources

- Site home: https://www.frc4206.com/ ; simulator page: https://www.frc4206.com/sim
- License: https://www.frc4206.com/LICENSE ; third-party notices: https://www.frc4206.com/NOTICE
- Privacy: https://www.frc4206.com/privacy.html ; terms: https://www.frc4206.com/terms.html
- Team travel: https://www.frc4206.com/team-travel.html ; gear shop: https://www.frc4206.com/gear.html
- robots.txt: https://www.frc4206.com/robots.txt ; sitemap: https://www.frc4206.com/sitemap.xml
- Browser code: https://www.frc4206.com/landing.js , https://www.frc4206.com/app.js , https://www.frc4206.com/core.js ,
  https://www.frc4206.com/scene.js , https://www.frc4206.com/cad.js , https://www.frc4206.com/halsim.js ,
  https://www.frc4206.com/deploy.js , https://www.frc4206.com/store.js
- Loaded repository list (read once): https://www.frc4206.com/api/repos
- FRC Team 4206 GitHub org: https://github.com/frc4206 ; team page: https://frc-events.firstinspires.org/team/4206
- 4206 robot code: https://github.com/frc4206/26-c-0000 , https://github.com/frc4206/26-c-0002 ,
  https://github.com/frc4206/2024Carson , https://github.com/frc4206/battleaid
- 2018 POWER UP score sim (unrelated): https://github.com/jackderuntz/FRC-PowerUp-Simulator
- three.js: https://github.com/mrdoob/three.js ; occt-import-js: https://github.com/kovacsv/occt-import-js
- 4206 vision code (second pass): https://raw.githubusercontent.com/frc4206/26-c-0002/main/src/main/java/frc/robot/subsystems/VisionSub.java ;
  drivetrain sim (second pass): https://raw.githubusercontent.com/frc4206/26-c-0000/main/src/main/java/frc/robot/subsystems/CommandSwerveDrivetrain.java

---

## Verification log (second pass, 2026-12-11 to 12)

Reopened: [home], [sim] (page HTML, for labels), all eight browser scripts, LICENSE, NOTICE, robots.txt, sitemap,
privacy, terms, gear, team travel, the frc4206 GitHub org, the FIRST team page, the POWER UP sim repo, and the two
4206 source files above. A fresh web search for the site still found nothing from it. What changed:

- **Wrong, fixed:** sequential groups do *not* hand leftover time to the next command; it is dropped (4.4).
- **Wrong, fixed:** Build & run inputs are not a steady 25 Hz; the 40 ms gate is checked per frame, so about 20 Hz
  at 60 Hz (3, 4.8).
- **Wrong, fixed:** "sync times on 2026-12-11" is not what the home page shows (commit ages); marked unverified (1).
- **Wrong, fixed:** "Pose is plain Euler" → semi-implicit Euler (4.1); "MTL loader" in the stack → shipped but unused
  (2.2); "each command is a bar" → groups are not (4.4); "unseeded" → the model has no random terms (3, 6).
- **Overstated, fixed:** "aim-assist copies the repo" → same lead and slowdown, but different gain, velocity source,
  speed threshold, and tag requirement (2.1, 4.4, Appendix A). "Java Swing, physics-free" POWER UP sim → unverified.
- **Missing, added:** turn-rate cap (270°/s); independent translation and rotation caps; collision fixes pose but
  not velocity; axis-aligned collision boxes; inscribed push circle for game pieces; shots leave along the heading;
  generic-goal fallback; flywheel update formula; native Creo refusal; STEP assemblies flattened; multi-file glTF;
  900,000-triangle warning; slider axis and sign problems; mount pivot spots; named-command keyword table; Build &
  run never drives mechanisms; red-alliance keyboard direction; DS always Blue 1; drive-motor detection by encoder
  pairing; WPILib `Encoder` devices never fed; gyro sign risk; Phoenix 6 visibility unverified; path heading is
  linear in time and can be shoved by collisions; zero-speed joints between chained paths; short-path end-velocity
  edge case; HAL panel contents; R key zeroes heading; side-tab and inspector-tab layout; team-link evidence (Texas,
  "travel fund"); Robovikes name spelling.
- **Checked and correct as written:** coordinate mapping, renderer and lights, placeholder robot, 60 MB cap, 5×
  auto-scale rule, intake lerp, shooter 2% spin, climber 0.4 m, unturned turret, module kinematics, trapezoid and
  triangle math, default 3 m/s and 3 m/s², odometry reset, ground-truth odometry, shot ratio, range, flight time,
  0.6 m radius, fallbacks, 0.3 s feed, 200 RPM gate, capacity 8, 0.36 m intake reach, flywheel time constant, 50 ms dt
  cap, 100 ms heartbeat, 2.5 Hz HAL panel, one server-wide session, storage design, license, NOTICE terms,
  robots.txt, operator and funding, "Honest about limits" list, 16 repos, shot tables, 4 ms Notifier, PathPlanner
  P = 5 with feedforwards dropped.
