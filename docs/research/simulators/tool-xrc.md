# Tool research: xRC Simulator

Part of the simulator survey for Queen Bee. This file covers xRC Simulator (xrcsimulator.org): what it is exactly,
and how it handles each topic in the request (physics, 3D models and poses, trajectories and motion limits, PID
tuning, current, loop time and slowdowns, AprilTags, and odometry). It adds to, and does not repeat,
`docs/design/notes-kinetic.md` (Kinetic's own simulator plan, section 14) and
`docs/design/notes-practice-shooting.md` (the shot solver and shoot-on-the-move).

How I read it: the official site and its public WordPress REST feed (every release note from 2018 to 2026), the
`readme.txt` that ships inside a release build (read as text from a public GitHub mirror, nothing downloaded or run),
the Unity web-build page source, the open-source community tools around xRC (Second Robotics' website and Discord
bots, OBS overlay scripts, community automation scripts), Chief Delphi threads, and Unity's own physics docs. xRC's
own game source code is **not public**, so anything about its insides that is not in a release note or the readme is
marked [inferred] or [UNVERIFIED].

---

## 1. Bottom line

- **What it is.** A free, closed-source, Unity-based *driving game* for FRC, FTC, and VEX games: 25 seasons,
  single player, online multiplayer (up to 3 vs 3), VR, replays, and leaderboards. It is made by people tied to
  FTC Team 11115 "Gluten Free" and is not affiliated with FIRST. Confidence that "xRC Simulator" means this: **very
  high** (it is the only product by that name, and the task gave its URL).
- **It already has BIOBUZZ.** Version 21.0a added BIOBUZZ with one robot, Robo Raiders "Ri30H" (FTC 7129); both the
  version and the team number are in the v21.0 notes on the old-downloads page (https://xrcsimulator.org/old-downloads/),
  and the release post is dated 2026-09-20 (https://xrcsimulator.org/biobuzz-out/). It is playable in a web browser today. Drivers can practice the game flow now; the robot is not
  Queen Bee's.
- **It does not run robot code.** There is no PID tuning, no motor current model, no battery, no AprilTags, no
  odometry sensors, and no path planner that I could find. Robots are hand-built game objects, tuned by feel, with an
  "Easy" mode where the game aims and shoots for you. Players and Chief Delphi call it "arcade" and its drive
  "slippery."
- **What is worth copying is the plumbing, not the physics:** a separate physics tick rate and network snapshot rate
  with a byte budget and client interpolation; a headless server with plain `KEY=value` options; a file-based
  side door (`myRobot.txt` out, `Controls.txt` in) that lets outside scripts read the true pose and drive the robot;
  per-run "clean codes" that pack version, settings, score, and a real-time versus game-clock trace so a slowed-down
  run can be caught; and a strict "major.minor must match" version rule. Section 9 maps each to Queen Bee.

---

## 2. Identification

| Item | Finding | Source |
|---|---|---|
| Name | xRC Simulator ("xRC Sim"). Called "FTC Simulator" from 2018 to early 2020 (old site ftcsimulator.org); renamed when FRC and VEX were added. | release notes v0.2.4 to v4.7; Chief Delphi 382563 |
| Maker | Build metadata says company "Gluten Free" (`companyName: "Gluten Free"` in the web build; `app.info` in the desktop build). FTC 11115 is Gluten Free; the readme's server example uses `admin=GF11115` and default port 11115. A maintainer contact is on the privacy page. Events are run by a separate community group, Second Robotics (SRC, STC, SVC). | web build page; readme; privacy page; secondrobotics.org |
| Links | Site https://xrcsimulator.org/ ; web editions `/web/BioBuzz/`, `/web/REBUILT/`, `/web/OVERRIDE/`; Discord https://discord.gg/Zq3HXRc ; donations https://buymeacoffee.com/xrcsimulator ; YouTube https://www.youtube.com/@xRC | site |
| License | Free to play, closed source. The footer says it is a free, fan-made project, unaffiliated with FIRST, REC Foundation, or VEX. No source repo exists. One Crescendo field was shared as a `.unitypackage` (Unity 2021.3.33f1, URP). | site footer; old-downloads page |
| Tech stack | Unity (C#, Mono runtime), Unity's built-in 3D physics (NVIDIA PhysX), OpenVR for VR, Unity WebGL (Brotli-compressed WebAssembly) for the web edition, Autodesk FBX SDK runtime and ProBuilder (with its STL module) in the build, URP rendering in recent versions. | build file list in a public mirror; web build page; old-downloads page |
| Platforms | Windows x64, macOS, Linux x64, a headless Linux server build, and browser (Chrome, Edge, Firefox) for the newest three seasons. | site |
| Active? | Yes, very. v21.4a is current (site, December 2026); releases land within days of each kickoff (BIOBUZZ 2026-09-20, REBUILT pre-release 2026-01-10, OVERRIDE 2026-06-23). | site; WordPress feed |

Release history worth knowing (from the release notes): v0.2.4 beta July 2018; v3.2b VR (2019); v3.4 "Drivetrain"
settings menu and rule enforcement (2019); v3.5 active braking, max frame rate, world scaling, network frame smoothing
(2020); v4.0 first FRC game (2020); v4.3 tried Unity's newer PhysX and reverted it; v4.7 first VEX game (2020);
v5.8 save and load recordings (2021); v10.0b in-game high-score submission (2023); v19 to v21 REBUILT, OVERRIDE,
BIOBUZZ (2026).

---

## 3. Physics model

**Engine.** Unity's built-in 3D physics is "an integration of the Nvidia PhysX engine" (Unity manual). xRC does not
write its own rigid-body solver. Facts about that engine that matter here (Unity 2021.3 docs, PhysX 4.1 since Unity
2019.3):

- **Integrator and solver.** PhysX steps rigid bodies at a fixed time step (`Time.fixedDeltaTime`; Unity's default is
  0.02 s, or 50 Hz [UNVERIFIED: the Unity page I read uses 0.02 only as an example]). Contacts and joints are solved
  with an iterative solver: Projected Gauss-Seidel (PGS) by default, or Temporal Gauss-Seidel (TGS) as an option. The
  default is 6 position iterations per step; more iterations make stacked or jointed objects steadier but cost CPU.
- **Catch-up rule.** If a frame takes longer than one fixed step, Unity runs several physics steps in the next frame
  to catch up, up to a "maximum allowed timestep," after which simulated time is simply dropped. So on a slow
  computer, a Unity game either slows down or loses time. This is the reason for xRC's anti-cheat time check
  (section 7).
- **Spin limit.** The 2021.3 scripting-API page for `Rigidbody.maxAngularVelocity` still shows the old 7 rad/s default
  (Unity warns it blocks fast spins "such as wheels"), but the project-wide Physics Manager setting "Default Max
  Angular Speed" is 50 rad/s and replaces it, and the current scripting reference also gives 50. A flywheel at 5,000 rpm
  is about 524 rad/s, so a game-engine flywheel must override this. [Unity docs; whether xRC models flywheels as
  spinning bodies is unknown.]
- **Wheels.** Unity's `WheelCollider` models a tire as a slip-based friction curve (extremum slip 0.4 at force 1,
  then asymptote slip 0.8 at force 0.5, scaled by a stiffness) plus a spring-damper suspension (defaults
  35,000 N/m and 4,500 N·s/m). Whether xRC uses `WheelCollider` or applies forces straight to the chassis is not
  public [UNVERIFIED]. Players say swerve is "way too slippery" and coasts, which fits a low-friction or force-based
  drive more than real wheel scrub [inferred].

**What xRC adds on top (from its own release notes).**

- **Per-game, hand-tuned piece behavior.** Notes say things like "block behavior tuned for more realistic behavior"
  (Skystone), "changed physics around rings to speed game up" (Tipping Point), "fuel physics speed-up" and "reduced
  bounce when hitting ball against wall" (REBUILT), "slight increase to goal friction" (Push Back), and "improved
  shooting consistency" for one REBUILT robot. Pieces are tuned until play feels right; they are not fit to measured
  ball data.
- **A physics accuracy knob.** Power Play added a menu option "to increase physics accuracy" for cones, with a warning
  that it can lower frame rate. OVERRIDE is called "very physics demanding." Most likely this raises solver iterations
  or the physics rate [inferred].
- **Engine upgrades are risky.** v4.3 moved to Unity's newer PhysX and was reverted because it "created too many
  issues." v3.0 reported multiplayer problems "due to the new Unity release."
- **World scale.** Until v3.5 the field was built at **2 times real size**; v3.5 added a "World scaling" setting to
  make it more life-like. Building a world bigger than real is a known way to keep small objects stable in a game
  physics engine (bigger contact margins relative to object size) [inferred motive].
- **Robot settings.** v3.4 added a "Drivetrain" menu to customize drive and control; v3.5 added "Active Braking"
  (stop fast instead of coasting); v4.8 added "VEX motor specs" to robot customization; v6.0a says robot weight
  matters for crossing barriers and suggests the minimum, 15 lb. The Tips page notes that on some robots the speed and
  acceleration settings "do not work" because they are "hard-coded." The exact fields and the math behind them are
  not published [UNVERIFIED].
- **Assist modes.** "Easy" mode automates aiming and scoring; "Pro" gives manual joints and presets; each has its own
  leaderboard. For BIOBUZZ, holding Y makes the robot auto-align and shoot when the alliance's HIVE is up and the path
  is clear; the player manages distance (site "How to play").
- **Rules in the engine.** Since v3.4 the game enforces blocking, interference, and penalties; later versions add
  per-game rules (for example possession limits, protected zones, and a "only 2 defenders" xRC rule). Robots are
  indestructible and can be reset after a tip (SRC rules).

**Verdict for Queen Bee.** xRC's physics is a game physics engine tuned for fun and balance. It is not a source of
motor, ball-flight, or drivetrain equations. Queen Bee's analytic models (flywheel, drag and Magnus flight, mecanum
kinematics) in `notes-practice-shooting.md` and Kinetic's physics plants are already more physical.

---

## 4. 3D robot models, mechanism poses, and motion

- **Where robots come from.** The xRC team builds each robot inside Unity, often from a team's public CAD or a
  Robot-in-3-Days reveal (for example "Ri30H" from Robo Raiders 7129, "Gojira" from 3128, "Broncobots" 1987). Players
  cannot import their own robot or CAD: "There is no process for uploading your own custom robot" (xRC moderator,
  Chief Delphi 437370, 2023); the same answer was given again in January 2026 (Chief Delphi 511342). The build
  includes the FBX SDK and ProBuilder's STL module, which suggests CAD arrives as FBX or STL meshes [inferred].
- **Mechanisms.** Arms, slides, turrets, hoods, and intakes are Unity objects with scripted presets (for example
  "Raise-Lower Arm = D-PAD," "rotate hood forward and backward" in the community scripts). There is no joint
  controller you can tune and no motor model exposed.
- **Pose readout (the useful part).** xRC writes a JSON file `myRobot.txt` that community scripts read at about
  60 Hz. Each entry in a `myrobot` array is one robot part, with `global pos` (x, y, z), `global rot` (Euler angles in
  degrees), `local rot`, and `velocity`. Index 1 is the chassis; a later index holds a mechanism's local angle. The
  frame is Unity's left-handed, y-up frame in meters, and the scripts measure distance to the scoring target from
  the origin, so the origin seems to sit at the target or field center [inferred]. This is shown only by community code
  (`CallMe-Keys/xRC-Sim-Autonomous`, `Celesteisscool/XRC-Sim-Automation`); I found no official documentation, and the
  setting that turns it on is not documented [UNVERIFIED]. Scripts also hit half-written files and catch
  `JSONDecodeError` and retry, which shows the file is rewritten in place with no atomic swap.
- **Rendering.** URP in current versions; the older v7 build used Unity's baked global illumination. VR through
  OpenVR (Oculus Rift tested) and a world-scale setting for VR size. The camera cannot be rotated outside VR;
  players pick a driver-station viewpoint or a robot-follow camera (Chief Delphi 452242, 465187).

---

## 5. Trajectories, motion limits, and PID

- **No trajectory tools.** I found nothing in any release note, the readme, or community posts about path planning,
  trajectory generation, or velocity, acceleration, or jerk limits inside xRC. Motion is the player's stick through
  per-robot drive settings.
- **Autonomous** in xRC means the player drives during the auto period. Single player has restart "Options" for
  skills runs.
- **Outside "autos" through the file bridge.** Community scripts close the loop outside the game: read
  `myRobot.txt`, run a PID, write `Controls.txt`. One REBUILT/Crescendo script (`Crescendo-auton.py`) uses
  `simple_pid` with heading gains P = 0.022, D = 0.004 (output clipped to ±1, 10 ms sample time) and position gains
  P = 1, D = 0.1, loops at 60 Hz with `time.sleep`, and writes `Controls.txt` as `name=value` lines (`left_x`,
  `left_y`, `right_x`, buttons, triggers). These gains were tuned by hand against the game; they say nothing about
  real robots.
- **Shoot-on-the-move in that script.** It turns robot velocity into parts along and across the line to the hub,
  assumes a fixed lead time `t = 1.25 s`, and aims off by a lead angle:
  `d' = hypot(d + v_par·t, v_perp·t)`, `lead ≈ sin(1.4 · v_perp·t / d')` in degrees. The geometric form is
  `asin(v_perp·t / d')`; the script uses `sin` and a hand-fit factor of 1.4 instead. That is a fixed-time,
  hand-tuned version of the vector method in `notes-practice-shooting.md` section 7.1 (which solves flight time per
  shot). It shows what a game-feel tune looks like next to a physics solve.

---

## 6. Current, current limits, and battery

No evidence of any motor current model, current limit, battery voltage, or brownout in xRC. The only motor-related
item is v4.8's "VEX motor specs added to robot customization," with no published math [UNVERIFIED]. Kinetic's sim
already has a battery and motor catalog (notes-kinetic section 14), so there is nothing to take from xRC here.

---

## 7. Loop time, frame rate, network rate, and slowdowns

This is xRC's strongest area, and the details are public in the readme and server tools.

- **Two clocks on the server.** `FRAMERATE` (1 to 120, "recommend ~60") sets the server's game tick. `UPDATETIME`
  (milliseconds) sets the network snapshot rate, which is `1 / UPDATETIME`: 33 ms is 30 snapshots per second, 25 ms
  is 40. The readme warns that too low a value "will flood the network," and that the most data goes out when the most
  objects move, near end game. Hosting tools use 10 to 30 ms (Second Robotics' ranked bot uses `FrameRate=60`,
  `UpdateTime=10`).
- **Byte budget.** `MAXDATA` caps bytes sent in any burst "before cooling off" to spread packets and avoid loss; the
  readme suggests 3,000 to be safe and 6,000 on good links. Too low slows the frame rate; too high causes packet loss
  and jitter.
- **Client smoothing.** "Network frame smoothing" (v3.5) interpolates between snapshots so play looks like the
  client's frame rate. "Camera smoothing" (v4.8) is a 3-frame filter by default. A client "Max frame rate" setting
  prevents overheating.
- **Server shape.** A headless Linux build runs with `-batchmode -nographics` and plain `KEY=value` arguments
  (`GAME`, `PORT`, `TMODE`, `SPECTATORS`, `GAMESETTINGS`, `NETSTATS`, `OUTPUT_SCORE_FILES`, and newer
  `MinPlayers`, `RestartAll`, `Profiling`). The physics runs on the server and clients connect over UDP (a v19.3
  note fixes a client "with higher UDP drop-out rate"), so the server is the authority [inferred from those two
  facts]. Load: 6 players in Infinite Recharge used about 80 to 85% of an AWS t2.micro at 25 ms updates (AWS page).
  `NETSTATS=ON` prints outgoing packet statistics every minute.
- **Version rule.** Servers and clients must share the same major.minor (for example v14.0) but may differ in the
  letter (v14.0a and v14.0d). The site repeats this for every download.
- **Catching slowed-down runs.** Each single-player run makes an AES-encrypted "clean code" that the Second Robotics
  website decrypts (`highscores/lib.py`, open source). The decrypted text is comma-separated: client version, game
  index, time of score, red score, blue score, robot position, robot model, auto or teleop, restart option, game
  options (a `:`-separated list), timer left, then "time data" samples. Each sample is `|`-separated and starts with
  real time (seconds) and game clock (`m:ss.s`), then scores and other fields. The site checks:
  - samples are 8 to 12 s apart (about every 10 s);
  - there are enough samples for the game time played;
  - staff can view a "rate delta" per interval: `rate Δ = real-time Δ + game-clock Δ` (the game clock counts down,
    so a run at true speed gives 0; positive means the game ran fast, negative means it ran slow).
  - minimum client version (currently `21.3e`), no pre-release builds, the right robot, the right game settings, and
    no reused codes.
  This is a cheap, robust way to prove a simulation ran in real time, using only two numbers every 10 seconds.
- **Score files.** `OUTPUT_SCORE_FILES=<dir>` (or the chat command `/SET OUTPUT_SCORE_FILES`) makes xRC write one
  small text file per value (for example `Timer.txt`, `Score_R.txt`, `Auto_R.txt`, `MajFouls_B.txt`, `GameState.txt`,
  `NetFPS.txt`). OBS scripts poll them for stream overlays. Commands can go back in through `execute.txt` in the same
  folder (for example `/SERVER RESTART`). Simple, language-neutral, and good enough for 1 to 10 Hz data.

---

## 8. AprilTags, vision, and odometry

None. No AprilTags, cameras, vision pipeline, odometry pods, IMU, or sensor noise are mentioned anywhere I could
find. Players see the field directly, and outside scripts read the **true** pose from `myRobot.txt`. That makes xRC
useless for testing Queen Bee's pose fusion (Pinpoint, IMU, Limelight, wall sensors). Kinetic's simulated Limelight
(pinhole model, tag layout) and Queen Bee's planned sim IOs with noise are the right tools for that.

---

## 9. Transferable ideas for Queen Bee and Kinetic (most useful first)

1. **Real time versus sim clock check.** Record `(wall-clock s, match clock s)` every 10 s in every sim run and
   recording; compute `rate Δ = wall Δ − match Δ` (or `+` if the clock counts down). In real-time mode, flag a run
   where any interval drifts beyond, say, ±0.2 s per 10 s [est]. The same pair, logged on the robot, shows when loop
   overruns are eating match time. Add to notes-kinetic section 14 item 5 (loop-time budgets).
2. **Split the sim tick from the publish rate.** Run physics at a fixed step (Queen Bee: match the robot loop, for
   example 5 to 10 ms [est]), publish telemetry to Kinetic at a lower fixed rate with a byte budget per burst, and
   have the app interpolate between samples for the 3D view. xRC's `FRAMERATE` / `UPDATETIME` / `MAXDATA` trio and
   its warning that end game sends the most data are a good checklist.
3. **A dumb, language-neutral side door.** xRC's `myRobot.txt` (true pose, velocity, mechanism angles) and
   `Controls.txt` (stick and button values) let anyone script against the game. A Queen Bee sim could offer the same
   over Kinetic's protocol or a file, so students can write test drivers in Python. Do it better than xRC: write to a
   temp file and rename it (atomic), add a sequence number and sim time, and state the frame (Queen Bee is +X
   forward, +Y left, +Z up, inches; xRC is y-up, left-handed, meters).
4. **Run summary with version, settings, seed, and score.** Like the clean code, have every sim run emit one line:
   code version, sim version, robot config hash, seed, field model version, score breakdown, and the time samples
   from idea 1. Refuse to compare runs whose versions or config differ (xRC rejects old clients, pre-releases, and
   wrong settings).
5. **Version rule.** "major.minor must match, the letter may differ" is a clear rule for Kinetic app versus robot
   library compatibility.
6. **Fidelity knob with a cost warning.** Expose sim substeps or contact iterations as a setting, and print its
   cost, like xRC's Power Play "physics accuracy" option. Default to fast; turn it up for collision-heavy tests.
7. **If any 3D game engine is used** (for example a browser physics engine in Kinetic's 3D view): watch the spin
   cap (Unity's default maxAngularVelocity is 50 rad/s in Unity 2021.3 and later, 7 in older Unity; either would clamp
   a flywheel at hundreds of rad/s), keep small pieces stable (xRC's original 2x world scale), and
   pin the engine version (xRC reverted a PhysX upgrade). Keep the flywheel and ball flight analytic, as
   notes-practice-shooting already does.
8. **A line-of-sight gate.** xRC's BIOBUZZ auto-shot fires only when the HIVE is up and the path is clear. Queen
   Bee's confidence gate (notes-practice-shooting 7.4) could add a "clear path" factor from the sim's or robot's view
   of other robots, if a sensor can see them [idea, not tested].
9. **Headless server conventions.** `-batchmode -nographics`, plain `KEY=value` arguments, and a per-port log file
   make xRC easy to host from Discord bots and cloud scripts. Kinetic's sim already has `--headless` and
   `--speed max`; adding `KEY=value` config files and per-run log folders would make CI runs as easy.
10. **Driver practice now.** The BIOBUZZ web edition (https://xrcsimulator.org/web/BioBuzz/) lets drivers learn
    the field, timing, and HIVE play before Queen Bee drives. Expect a slippery, arcade feel and a different robot;
    use it for strategy and awareness, not for muscle memory of Queen Bee's handling.

---

## 10. What I could not confirm

- The game's internal drive model (wheel colliders or applied forces), its fixed time step, solver iterations, and
  what the "physics accuracy" option changes. Closed source.
- The exact fields in the Drivetrain and robot customization menus, and whether "motor specs" use a DC motor model.
- The official name of the option that writes `myRobot.txt` and reads `Controls.txt`, and whether these are
  supported features or debug hooks. Only community scripts show them.
- The readme claim that `-batchmode` "will use Graphics card in windows if able for physics simulation." Unity's
  PhysX normally runs on the CPU, so this may mean graphics work, not physics [UNVERIFIED].
- A Chief Delphi user's claim that xRC is "partnered with FIRST" and gets games early (Chief Delphi 521308)
  conflicts with the site's footer, which says it is unaffiliated [UNVERIFIED].
- The meaning of time-data fields 5 to 9 in the clean code (the website labels them only F4 to F8).

---

## Sources

xRC official
- Home page (versions, seasons, Easy and Pro modes, BIOBUZZ auto-align text, footer): https://xrcsimulator.org/
- Release notes feed (all posts 2018 to 2026): https://xrcsimulator.org/feed/ and https://xrcsimulator.org/wp-json/wp/v2/posts
  - Understanding multiplayer (port 1446, 2018): https://xrcsimulator.org/understanding-multi-player/
  - v3.0 (Unity release issues): https://xrcsimulator.org/652-2/
  - VR support: https://xrcsimulator.org/virtual-reality-support-added/
  - v3.4 drivetrain menu, rules: https://xrcsimulator.org/738-2/
  - v3.5 active braking, world scaling, frame smoothing: https://xrcsimulator.org/version-3-5-released/
  - v4.3 PhysX revert: https://xrcsimulator.org/851-2/
  - v4.8 motor specs, camera smoothing: https://xrcsimulator.org/v4-8-released/
  - v5.8 recordings: https://xrcsimulator.org/v5-8-released/
  - v6.0a robot weight: https://xrcsimulator.org/v6-0a-freight-frenzy/
  - Power Play physics accuracy option: https://xrcsimulator.org/power-play-released/
  - Charged Up high-score submission: https://xrcsimulator.org/charged-up-released-v10-0b/
  - REBUILT based on CAD: https://xrcsimulator.org/rebuilt-released/
  - OVERRIDE physics demanding: https://xrcsimulator.org/vex-override/
  - BIOBUZZ release: https://xrcsimulator.org/biobuzz-out/
- Downloads and version-matching rule: https://xrcsimulator.org/downloads/
- Older versions (BIOBUZZ v21.0 notes, REBUILT physics notes, Unity 2021.3.33f1 URP field package): https://xrcsimulator.org/old-downloads/
- AWS hosting page (CPU load, 25 ms updates): https://xrcsimulator.org/amazon-web-services/
- Tips (hard-coded speed and acceleration on some robots): https://xrcsimulator.org/tips/
- Useful links (xRC's own list of other sims): https://xrcsimulator.org/useful-links/
- Privacy policy (accounts, leaderboards, maintainer contact): https://xrcsimulator.org/privacy-policy/
- Web build page source (Unity WebGL, `companyName`, version 21.4): https://xrcsimulator.org/web/BioBuzz/

Build contents (read as text on GitHub; this is an unofficial mirror of a v7.0a Linux server build, not source code)
- File list (Unity modules, FBX SDK, ProBuilder, OpenVR, Mono): https://github.com/devsamuelv/xrc-source
- Bundled readme (command-line options, FRAMERATE, UPDATETIME, MAXDATA, score files, execute.txt): https://github.com/devsamuelv/xrc-source/blob/HEAD/readme.txt
- Boot config (OpenVR): https://github.com/devsamuelv/xrc-source/blob/HEAD/xRC%20Simulator_Data/boot.config

Community open source around xRC
- Second Robotics website, clean-code decrypt and checks, time-data check: https://github.com/SecondRobotics/SecondWebsite/blob/main/highscores/lib.py
- Time-data analysis view (rate delta): https://github.com/SecondRobotics/SecondWebsite/blob/main/highscores/views.py
- Ranked Discord bot, server launch flags: https://github.com/SecondRobotics/xRCRankedBot/blob/main/server_utils.py
- OBS overlay scripts (score file names): https://github.com/NicholasBottone/OBS-Sim-Sync
- Pterodactyl server egg (option descriptions): https://github.com/NicholasBottone/xRC-Pterodactyl-Egg
- Azure hosting scripts: https://github.com/brandonmartinez/xrc-simulator-server-azure
- Community auto-aim and PID script (myRobot.txt, Controls.txt): https://github.com/CallMe-Keys/xRC-Sim-Autonomous/blob/HEAD/Crescendo-auton.py
- Community automation script (mechanism local rotation): https://github.com/Celesteisscool/XRC-Sim-Automation/blob/HEAD/HOT67.py
- SRC tournament rules: https://docs.google.com/document/d/1PSwHMpRQfo9oJhTo1wsajvEXSY1tM4Q4huuCYo6Cciw/edit

Chief Delphi
- Rename to xRC, ftcsimulator.org: https://www.chiefdelphi.com/t/382563
- No custom robots (2023): https://www.chiefdelphi.com/t/437370
- No custom models (2026), BIOBUZZ release announcement: https://www.chiefdelphi.com/t/511342
- "Game more than strict simulator," no code upload: https://www.chiefdelphi.com/t/387681
- Controls feel light: https://www.chiefdelphi.com/t/460091
- xRC versus MoSim (slippery swerve, arcade): https://www.chiefdelphi.com/t/521308
- Swerve practice (coasting, field-centric option): https://www.chiefdelphi.com/t/465187
- Camera views: https://www.chiefdelphi.com/t/452242
- Alternatives (no AI bots, no own robot): https://www.chiefdelphi.com/t/514959

Unity physics (engine facts)
- PhysX integration: https://docs.unity3d.com/2021.3/Documentation/Manual/PhysicsOverview.html
- Physics settings (PGS and TGS, max angular speed 50, contact offset 0.01): https://docs.unity3d.com/2021.3/Documentation/Manual/class-PhysicsManager.html
- Solver iterations default 6: https://docs.unity3d.com/2021.3/Documentation/ScriptReference/Physics-defaultSolverIterations.html
- maxAngularVelocity (2021.3 page shows 7): https://docs.unity3d.com/2021.3/Documentation/ScriptReference/Rigidbody-maxAngularVelocity.html ; current reference (50): https://docs.unity.com/en-us/engine/current/script-reference/unityengine/rigidbody/maxangularvelocity ; 2021.3 Physics Manager (50): https://docs.unity3d.com/2021.3/Documentation/Manual/class-PhysicsManager.html
- Fixed updates and catch-up: https://docs.unity.com/en-us/engine/6000.0/manual/scripting/managing-time-and-frame-rate/fixed-updates
- Maximum allowed timestep: https://docs.unity3d.com/2021.3/Documentation/Manual/class-TimeManager.html
- WheelCollider friction curve and suspension: https://docs.unity3d.com/2021.3/Documentation/Manual/class-WheelCollider.html
- PhysX 3.4 to 4.1 in Unity 2019.3: https://blog.unity.com/en/technology/physics-updates-in-unity-2019-3
