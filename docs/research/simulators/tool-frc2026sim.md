# Tool research: frc2026sim (frc2026sim.com, "frc rebuilt simulator")

Researched 2026-12-11 for the Queen Bee match simulator and its Kinetic integration. This file adds to
`docs/design/notes-kinetic.md` (section 14, the sim plan) and `docs/design/notes-practice-shooting.md`; it does not
repeat them.

How to read the tags:
- **[src]** I read it in the site's public client JavaScript (the minified bundle every browser receives). The
  project has no public repository, so these are my reading of minified code with renamed variables. I describe the
  behavior in my own words and do not copy code.
- **[post]** stated by the author or users in the Chief Delphi thread.
- **[inferred]** my conclusion from the code, not stated anywhere.
- **[UNVERIFIED]** I could not confirm it.

---

## 1. Identification (STEP 1)

### 1.1 What it most likely is (confidence: high, about 90 percent)

**frc2026sim** is **frc2026sim.com**, a browser-based **match and strategy simulator** for the 2026 FRC game
REBUILT, made by the Chief Delphi user **howlongismyname**. It is not a driving game and not a robot-code simulator.
It simulates whole 160 s matches for six configurable robots at the level of "rates and roles" (hopper capacity,
intake rate, shooting rate, accuracy, speed, acceleration, climb) and plays the result back on a 2D field.

Evidence:
- Chief Delphi announcement, 2026-01-13: "Introducing FRC2026sim.com: an insanely overkill match and strategy
  simulator + visualizer" — https://www.chiefdelphi.com/t/introducing-frc2026sim-com-an-insanely-overkill-match-and-strategy-simulator-visualizer/511260 [post]
- A third-party GitHub tool calls itself a "batch optimizer for frc2026sim" and targets www.frc2026sim.com —
  https://github.com/pmazumder3927/sim-optimizer
- A later simulator, XploreSim, says it was "Inspired by frc2026sim" —
  https://www.chiefdelphi.com/t/xploresim-the-strategy-planner-all-in-the-browser/525581 [post]

### 1.2 Other candidates for the name

| Candidate | What it is | Likelihood it is "frc2026sim" |
|---|---|---|
| **frc2026sim.com** (also served at https://frc2026.vercel.app/, same title and author [inferred]) | Closed-source match and strategy sim, Next.js on Vercel | **High** (the name, the CD thread, two other projects refer to it by this name) |
| **ormaq/Frc2026Sim** — https://github.com/ormaq/Frc2026Sim (demo https://ormaq.github.io/Frc2026Sim/) | MIT-licensed, one `index.html`, about 5 commits, described as a simple "feed sim"; last push 2026-01-16 (GitHub API) | Low (exact name match, but tiny, 0 stars, no community references) |
| XploreSim — https://github.com/CaryWang1234/XploreSim_dev | Browser strategy planner, "0.1 s tick engine", MIT per its author [post] | Not it; a descendant inspired by it |
| TylerHandel/rebuilt-sim-2026, ryanabraham1/frc-3d-sim, Ya0mqZhao/frc-digital-twin, Team488/Rebuilt-RobotSim | Other 2026 REBUILT browser sims | Not it; name differs. See 1.2b |

### 1.2b Other 2026 REBUILT sims (short table)

No other file in this folder analyzes these; topic-cad-3d.md only notes how two of them animate mechanisms. Each row
is from the repo's GitHub page and README only; no source code was read, so every row is [UNVERIFIED] beyond what the
README states.

| Sim | Engine and stack | Tick rate | Physics level | Pathfinding and strategy | Source |
|---|---|---|---|---|---|
| **XploreSim** | Plain browser JavaScript, canvas, a Web Worker for runs; no build step or server | "0.1 s-tick kinematic engine"; decisions every 0.2 s | Kinematic: positions, hopper counts, intake mouths, shots, contact; ball flight is a straight ground chord with no height | No path planner named; Monte Carlo tree search over shift-level plans plus a per-robot utility policy; robots are "cards" (speed, chassis, driver level) fillable from scouting CSV. Repo archived 2026-10-29; inspired by frc2026sim | https://github.com/CaryWang1234/XploreSim_dev ; https://www.chiefdelphi.com/t/xploresim-the-strategy-planner-all-in-the-browser/525581 |
| **Team 488 Rebuilt-RobotSim** | React, TypeScript, Vite | Not stated | Not specified beyond "robot movement, ball interactions" | A* on a grid for autonomous navigation; strategy scored by expected value (EV); robot roles (collectors and scorers) | https://github.com/Team488/Rebuilt-RobotSim |
| **frc-3d-sim** (ryanabraham1) | TypeScript, Vite, three.js rendering, Rapier physics; Node multiplayer server, Cloudflare Workers relay | Not stated | Rigid bodies. Per wheel, push force is the lesser of motor force and tread grip μ × the weight on that wheel; off-center hits turn the robot. FUEL is a rigid sphere with a slightly small collider "to model squish", no air drag. Also has 2024 and 2025 games | No algorithm named; bots prefer dense ball clusters, skip unreachable ones, and try other escapes when stuck | https://github.com/ryanabraham1/frc-3d-sim |
| **rebuilt-sim-2026** (TylerHandel) | three.js plus Rapier (per the repo description), browser, `serve.py` | Not stated | Single robot, all 504 FUEL, three team robots (2910, 4414, 8793), shoot on the move; drive and ball models not described | None mentioned; `nn-*` files suggest neural-network training tooling [inferred] | https://github.com/TylerHandel/rebuilt-sim-2026 |
| **frc-digital-twin** (Ya0mqZhao) | TypeScript, three.js, Vite; glTF/GLB robot CAD with Draco decoding in a worker; GitHub Pages | Not stated | No physics engine named; intake, indexer, shooter, and a "jam" failure mode | None mentioned | https://github.com/Ya0mqZhao/frc-digital-twin |

What this adds for Queen Bee [ANALYSIS]: frc-3d-sim's per-wheel min(motor force, μ·N_i) rule is the same traction cap
topic-physics.md section 5 recommends; XploreSim and Team 488 show that strategy sims stay kinematic and put their
effort into planning (MCTS, A* plus EV), which is the right split for a Kinetic strategy view but not for testing
Queen Bee's real code.

### 1.3 Facts sheet

| Item | Finding | Source |
|---|---|---|
| Maker | howlongismyname (also runs a CAD stream; links frcdesign.org and its Discord on the site) | CD thread [post]; site footer, https://www.frc2026sim.com |
| Open source | **No.** A user asked "Is this open source?" in post 2; no answer in the thread. No repo linked anywhere. | CD thread [post] |
| License | None published [UNVERIFIED that one exists privately]. Treat it as all rights reserved: learn the ideas, copy no code. | — |
| Cost | Free, with a Ko-fi donate link | site |
| Tech stack | Next.js (Turbopack build chunks under `/_next/static/chunks/`), React, a persisted client store named `frc-rebuilt-sim-store` (version 2, with a migration step; the API shape matches Zustand's `persist` [inferred]), Radix-style popovers [inferred], 2D SVG field plus one 540 by 270 canvas for flying balls, hosted on Vercel | page HTML and main bundle [src]; "just a webapp hosted on vercel" [post 9] |
| Status | Launched 2026-01-13; patch with "abstracted swerve physics" 2026-01-14; last thread reply 2026-02-18. The author said school limits further updates (post 11). Site still loads as of 2026-12-11. Treat as **dormant beta** [inferred]. | CD thread [post] |
| Size | Main app chunk about 574 KB minified | [src] |
| Video | Demo linked from the first post: https://www.youtube.com/watch?v=fEBJOafYRns | [post]; content [UNVERIFIED] |

---

## 2. Deep dive (STEP 2), topic by topic

### 2.0 The big picture: what kind of simulator this is

frc2026sim is a **discrete-time, agent-based flow model**. Game pieces are not individual physics bodies. FUEL is a
**number** stored in "pools" (neutral zone, red zone, blue zone, each depot, each hub, each alliance's robots, plus
balls in flight). Each tick, robots move FUEL between pools at their configured rates. Robots are agents with a state
machine (or, in an optional "emergent" mode, a utility-scoring AI). Positions are only used for travel time,
congestion, collisions, and drawing.

This is the opposite end of the spectrum from Queen Bee's planned sim (real robot code on simulated hardware). Its
value to Queen Bee is the **strategy layer and the bookkeeping patterns**, not robot physics.

### 2.1 Physics model

**Time step and integration [src]**
- Fixed step **dt = 0.05 s** (20 Hz). The main loop runs at most `ceil(3200)` steps and stops after 160.05 s.
- Every tick makes a **new copy of the whole match state** (robots, pools, scores) and appends it to an array. The
  whole match is computed up front; the field view, timeline, and charts then just index into that array. This is
  why scrubbing and "speed playback" are instant.
- The sim reruns automatically 100 ms after any config change (a debounce on the JSON of the config).

**Units and field frame [src]**
- Positions are **normalized** 0 to 1 in x and y. The x scale is 54.27 ft (651.2 in); the robot half-size is coded as
  14 in on both axes (a 28 in square robot), and robots are clamped to x in [0.02, 0.98], y in [0.08, 0.92].
- Speeds and accelerations are in ft/s and ft/s².

**Drive motion: "abstracted swerve" [src]**
There are no wheel, motor, or swerve module models. "Abstracted swerve" means a holonomic point (box) robot whose speed
is capped:
1. Each tick the agent logic gives a **target position** on its route (see 2.3).
2. A step function moves the robot from its previous position toward that target. If the needed speed
   (distance / dt) is at or below the speed cap, it lands on the target. Otherwise it moves exactly
   `speedCap × dt` along the straight line to the target. Velocity is stored as distance moved / dt.
3. The speed cap is `maxSpeed × controlAuthority` (control authority drops after collisions, below).

This is first-order (kinematic) motion: acceleration limits shape **travel time** through a closed-form profile
(2.3), but the per-tick step only clamps speed. There is no jerk limit and no rotational dynamics; heading is set
instantly each tick to `atan2` toward the current target.

**Gear presets [src]** (match common swerve L1 to L4 ratios; numbers are the site's, not measured):

| Preset | Ratio | Max speed (ft/s) | Accel (ft/s²) |
|---|---|---|---|
| L1 | 8.14:1 | 12.9 | 24 |
| L2 (default) | 6.75:1 | 15.5 | 22 |
| L3 | 6.12:1 | 17.1 | 20 |
| L4 | 5.14:1 | 20.4 | 18 |

Higher gearing trades acceleration for top speed, which is the right sign. But the numbers are a lookup table, not
derived from a motor curve, mass, or current limit.

**Traction [src]**
The acceleration tooltip states a traction limit of 32.2 ft/s² (1 g), a slip threshold of 28 ft/s², and a 60 percent
penalty past it. I found these values only in tooltip text, not in the motion code, so slip is **probably not
simulated** [inferred]. The acceleration slider allows 5 to 35 ft/s².

**Lane modifiers [src]:** trench lanes use speed × 1.2 and accel × 1.0; bump lanes use speed × 0.75 and accel × 0.8.
A tooltip says speed drops to 0.6 × at maximum angular velocity; I did not find that in the motion code [inferred
cosmetic].

**Robot-robot collisions [src]** (added in the 2026-01-14 patch [post 15])
Each tick, after moving every robot:
1. **Sweep test by bisection.** If a robot's new position overlaps another robot (axis-aligned boxes plus a small
   buffer), it binary-searches 8 times along its move to find the last position that does not overlap.
2. **Overlap resolution.** For every overlapping pair, push apart along the axis of **least overlap** (the standard
   AABB "minimum translation" rule), shared between the two robots, and never more than `MAX_PUSH_DISTANCE` (0.05 of
   the field, about 2.7 ft) per tick. The split appears to favor the robot that is not against a wall [inferred].
3. **Impulse.** Using the line between centers as the normal and the relative velocity:
   - only if the robots are closing (normal speed d > 0);
   - normal impulse = -(1 + 0.08) × d / 2 per robot (equal masses, restitution 0.08, nearly dead hits);
   - tangential "friction" impulse = 0.3 × (1 + p) × tangential speed, opposing sliding, where
     p = min(1, |d| / 20) is a hit-severity factor;
   - velocity damping = 0.3 + 0.7 × (1 - p); then both velocities are multiplied by 0.7.
4. **Stun and recovery.** Both robots get a 0.4 s stun with control authority 0.2 (speed and accel caps × 0.2), then
   authority ramps linearly back to 1.0 over the next 0.6 s.
5. **Shot penalty.** A robot's stored `collisionImpulse` lowers its accuracy by
   `max(0.5, 1 - 0.1 × impulse)`.

Two quirks worth learning from [inferred]: the stored impulse is only ever raised (`max`) and I found no code that
decays it, so one bump may halve a robot's accuracy for the rest of the match; and the impulse is computed in ft/s and
then multiplied by the 54.27 ft field scale again, so even a gentle bump likely saturates the 0.5 floor. Also, because
the next tick recomputes velocity from position, the impulse velocity mostly affects the stun timing, not the path.
There are **no robot-field-element collisions** beyond the edge clamp; field elements are handled by lane routing.

**Game-piece "physics" [src]**
- Shooting moves `min(shootingRate × dt, hopper)` FUEL per tick. `accuracy × modifiers` of it is queued as a
  projectile; the rest goes straight back to the neutral-zone pool.
- Every projectile has a **fixed 0.5 s flight time**. The drawing is a straight-line blend from shooter to target with
  a hash-based sideways wobble, fading out over the last 20 percent. No gravity, drag, spin, or arc. (The patch note
  "shot animation is now accurate" [post 15] means timing, not ballistics [inferred].)
- Scored FUEL returns to the field after a 2 s "recirculation" delay.
- **Conservation check (very good idea):** every tick the code sums all pools plus in-flight FUEL and **throws an error
  if the total drifts from 504 by more than 0.05**, and warns past 0.01. A return-wave shortfall is logged by name.

**Rate modifiers [src]** (these are the "physics" that matter in this model):
- **Intake vs drive speed:** intake rate × 0.6 when nearly stopped (below 10 percent of max speed), rising linearly to
  × 1.2 at full speed. Driving through balls collects faster.
- **Scarcity:** rate × `max(0.2, 1 - penalty × (1 - min(1, pool / ref)))`, with ref = 200 (neutral), 120 (alliance
  zone), 24 (depot). Fewer balls in a region means slower collection; the user slider sets the penalty 0 to 1.
- **Neutral congestion:** count robots within 0.15 of the field center; penalty = 0 for 0 or 1 robot, else
  `min(0.15 × (n - 1), 0.6)`. Zone congestion is capped at 35 percent.
- **Defense:** rates × (1 - defensePenalty), default 0.15.
- **Shoot on the move / while intaking:** accuracy × `movingAccuracyMultiplier` (default 0.85). A robot that is not
  allowed to shoot on the move only shoots below 1 ft/s.
- **Deterministic noise:** zone and dump rates get a multiplier from a "fract(sin(...))" hash (the GPU shader trick)
  keyed by position and time, in the range [0.85, 1.15], floored at 0.4. Same inputs give the same match.

### 2.2 3D robot CAD rendering and mechanism poses

**None.** The field is a 2D SVG with robots as boxes and a heading; flying FUEL is drawn on a 540 by 270 canvas
[src]. There are no robot models, no CAD import, no mechanism joints or poses. Robot "state" shown is a text action
(intaking, traveling, aligning, scoring, dumping, climbing) and a hopper count. Climb is a timer (climbTime, default
6 s) with tower points by level.

### 2.3 Trajectories and motion optimization

**Routes [src]:** paths are short polylines through fixed "lanes": three hub-front y slots (0.38, 0.5, 0.62), trench
lanes at y = 0.15 and 0.85, bump lanes at 0.3 and 0.7, and per-robot offsets so partners do not stack. A robot picks
the free hub slot nearest its lane and nudges by an ID hash if all are taken. A "lane shift" kicks in after repeated
collisions (constants for a 6-collision threshold, 0.1 shift, 3 s duration).

**Travel time is closed form [src]** — the trapezoidal profile, stated in the tooltip as
"Travel uses trapezoidal motion profile with acceleration, cruise, and deceleration phases":

```
t_ramp = vmax / a                 time to reach top speed
d_ramp = vmax² / a                distance spent speeding up AND slowing down
if d >= d_ramp:  t = 2·t_ramp + (d - d_ramp) / vmax      (trapezoid)
else:            t = 2·sqrt(d / a)                        (triangle, never reaches vmax)
```

Path length is the polyline length in feet. That time becomes the action duration; the robot's drawn position follows
the route by progress, with the per-tick speed clamp in 2.1.

**Optimization:** none inside the app, no jerk limits, no time-optimal paths, no velocity constraints from curvature.
The "optimization" people do with it is **outside, over strategy parameters**: the third-party `sim-optimizer` drives
the site in headless Chromium with Playwright, about 0.28 s per config on 8 workers, and sweeps one parameter at a time
(for example accuracy 0.5 to 1.0 by 0.05), reporting fuel scored, cycles, and expected points —
https://github.com/pmazumder3927/sim-optimizer.

**Decision-making [src]:** two modes.
- Default: a rule-based state machine per role (cycler, passer, shooter, stealer), feeding style (dump, launch,
  hybrid), and shot timing (burst at start, continuous, burst at end). It reads the hub window schedule (AUTO 0 to 20 s,
  shifts every 25 s from 30 s, endgame 130 to 160 s). For climbing, it **leaves when time left ≤ travel time + climb
  time** using the same closed-form profile.
- "Emergent" mode (off by default): utility AI. Each candidate action (TRAVEL_TO, INTAKE, SCORE_TO_HUB,
  DUMP_TO_ZONE, WAIT, CLIMB) gets a weighted score from "drives" (scoring 1.0, collection 1.0, preparation 0.8,
  conservation 0.5, climb 1.2, risk tolerance 0.5), plus uniform noise of ±0.05 (opponents ±0.1 with weights × 0.9),
  and the highest score wins. This noise uses unseeded `Math.random`, so emergent runs are **not reproducible** [src].

Known modeling bug reported by users [post 20]: bigger hoppers sometimes scored **less**, because a robot keeps
collecting until full even when the hub window is about to close. Lesson: decisions must look at time remaining.

### 2.4 PID tuning and optimization

**None.** No controllers exist; motion is a speed-clamped move toward a target. "Align time" (default 0.5 s, 0 to 5 s)
is a flat delay added before every shot; its tooltip says vision-assisted robots can align faster, but nothing models
how [src].

### 2.5 Current calculations and current limits

**None.** No motors, no battery, no brownout. Gear presets map to speed and acceleration by table [src].

### 2.6 Robot loop time and slowdowns

The simulator's own clock is a fixed 0.05 s step computed ahead of time, so it has **no notion of robot loop time,
loop jitter, CAN or I2C latency, or overruns** [src]. Its only time-cost knobs are "align time", "dump time", a
±seconds "cycle variance", and the 0.4 s collision stun.

On the app side, the author debounced reruns to 100 ms and moved the flying-ball drawing to a single canvas driven by
`requestAnimationFrame` instead of SVG nodes [src], which is the usual fix for a slow React field view.

### 2.7 AprilTag alignment and odometry or positioning

**None.** The sim always knows true positions. No tags, no cameras, no pose estimator, no sensor noise [src].

### 2.8 Other features worth noting

- **Config sharing:** a bit-packed binary writer serializes a whole six-robot config into a share link
  ("share match feature" [post 15]) [src]. Users had asked to pass configs over chat (post 4).
- **Formula mode:** every slider has a "datasheet" popover with a formula line, a description, a list of mechanics,
  related parameters, and bounds; a global toggle shows formulas inline [src]. Example formulas:
  `intakeTime = capacity / intakeRate`, `throughput = capacity / cycleTime`,
  `climbStart = 160 - climbTime`.
- **Randomize:** a button fills robots with random values on each slider's step grid [src].
- **Outputs:** FUEL scored with a range, cycles by type, a "freeze" (zone stockpile) history chart, auto winner, RP
  detection, export [src; site].

---

## 3. What transfers to Queen Bee (most useful first)

Queen Bee's sim runs the real robot code against simulated hardware (notes-kinetic.md §14). frc2026sim is a
strategy-layer model. These are the ideas worth taking, translated to an FTC robot and Kinetic.

1. **Game-piece conservation assert every tick.** Keep every ball in exactly one place (field region, intake, indexer,
   hopper, in flight, scored, out of play) and fail the JUnit run if the total ever changes. Cheap, and it catches
   double-counting bugs in intake, indexer, and scoring code the first time they happen. Log the place that went
   negative.
2. **Precompute, then play back.** For headless runs, store a compact per-tick snapshot (or the WPILOG already planned)
   so Kinetic Replay can scrub a whole match instantly. frc2026sim gets instant scrubbing from this design alone.
3. **Determinism done right.** Use one seeded RNG (seed in the run header) for every noise source. frc2026sim's
   hash-of-position-and-time noise is deterministic, but its AI noise is unseeded `Math.random`, so those runs cannot
   be repeated. Queen Bee should never have that split.
4. **A "strategy mode" alongside the full sim.** Before Queen Bee's mechanisms are final, a rates-and-roles model
   (capacity, intake rate vs drive speed, shoot rate, accuracy, align time, travel by trapezoid, endgame departure)
   answers design questions in seconds: hopper size, whether shoot-on-the-move is worth it, park timing. The same
   formulas can feed Kinetic's auto builder as quick time estimates. Use FTC numbers in inches.
5. **Closed-form trapezoid travel time** for planning and "leave now" checks: leave for park or climb when
   `timeLeft ≤ travelTime(path) + actionTime + margin`. Pedro Pathing gives the real path; the closed form is a fast,
   good-enough estimate for the auto builder's timeline and for the robot's own endgame trigger.
6. **Decisions must see the clock.** frc2026sim's "bigger hopper scores less" bug came from filling to full while the
   window closed. Queen Bee's superstructure should decide "shoot now with what I have" vs "collect more" from time left
   and travel time, and the sim should have a regression test for it.
7. **Intake rate depends on drive speed and ball density.** Model intake as a function of robot speed over the balls
   and of how many balls are near, not a constant. Fit the curve from practice video (same method as
   notes-practice-shooting.md §8).
8. **Collision response pattern (if Queen Bee's sim adds robot contact):** bisection sweep to the last free position,
   push apart along the least-overlap axis with a per-tick cap, low-restitution impulse with sliding friction, then a
   short loss of control that ramps back. But **decay every sim-only penalty** (the sticky collision impulse is the
   anti-example) and keep units straight (the double field-scale multiply is the other anti-example).
9. **Datasheet tooltips for every tunable.** Kinetic's tuning pages could show, per constant, the formula, units,
   bounds, and what it affects, like frc2026sim's formula mode. This fits the "explain the math" goal for students.
10. **Shareable configs.** A compact, versioned config blob (with a migration step, like the store's version 2
    migration) lets students trade sim setups. Kinetic already stores tuning; a share string for sim scenarios is a
    small addition.
11. **Headless batch API instead of browser automation.** People wrapped frc2026sim in Playwright because it had no
    batch mode. Queen Bee's sim should expose a plain command line batch (config in, JSON results out) from day one;
    Kinetic's sim already has `--headless` and `--speed max` (notes-kinetic.md §14).

What **not** to copy: the kinematic point-robot drive (Queen Bee needs a mecanum plant with motor curves, current, and
voltage sag), the fixed 0.5 s straight-line ball flight (Queen Bee's ball-flight model is the shared physics solver),
the speed and accel lookup table by gear ratio (derive from motor data), and the lack of sensors (Queen Bee must
simulate Pinpoint, IMU, Limelight tags, and wall sensors with noise and latency).

---

## 4. Sources

- Site: https://www.frc2026sim.com (also https://frc2026.vercel.app/)
- Main client bundle read for this file (minified, public):
  https://www.frc2026sim.com/_next/static/chunks/99cfe83fba3ab5c5.js (chunk names change on redeploy)
- Chief Delphi announcement and patch notes (posts 1, 2, 9, 11, 15, 20):
  https://www.chiefdelphi.com/t/introducing-frc2026sim-com-an-insanely-overkill-match-and-strategy-simulator-visualizer/511260
- Demo video from the first post: https://www.youtube.com/watch?v=fEBJOafYRns [UNVERIFIED content]
- Batch optimizer: https://github.com/pmazumder3927/sim-optimizer
- Name candidate: https://github.com/ormaq/Frc2026Sim
- Descendant: https://www.chiefdelphi.com/t/xploresim-the-strategy-planner-all-in-the-browser/525581 and
  https://github.com/CaryWang1234/XploreSim_dev
