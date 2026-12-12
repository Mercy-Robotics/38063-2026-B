# Source deep-dive: FRC 4414 HighTide, 2026 technical binder (RIPCURRENT)

Queen Bee research notes, championship series. Draft of 2026-12-11. Read-only research: nothing was cloned, built,
or run.

**What this file is.** FRC 4414 HighTide won the 2026 FRC Championship (REBUILT) with RIPCURRENT, on an alliance with
4065 and 1323 that beat 868, 2910, and 2046 two matches to one in the Einstein finals
([2026cmptx_f1m3 on Statbotics](https://www.statbotics.io/match/2026cmptx_f1m3); The Blue Alliance's event page,
https://www.thebluealliance.com/event/2026cmptx , refused automated reads, so the result was confirmed through
Statbotics' copy of the match data; the binder itself states no result). RIPCURRENT is a swerve robot
with a turret shooter that shoots on the move. Their binder site, https://2026.team4414.com/ , has a short Software
section and a "Tide Apps" section. This file pulls together everything the site and the team's own follow-up posts
say about software, automation, filtering, and driving, explains the math in plain words, and says what Queen Bee
(FTC 38063, BIOBUZZ 2026-27) and Kinetic can borrow.

**The big caveat first.** 4414 has **not published its 2026 robot code**. The site has no code links. The
`Team4414` GitHub organization was last pushed in 2021 (newest repo: a `FalconDashboard` fork), a GitHub code search
for the helper name the team quoted (`getTiltCompensatedAim`) finds nothing, and the team said in public that it
cannot open-source its apps. So there are **no file paths for robot code** here. Every technical claim below comes
from (a) the binder text and its figures, (b) posts by 4414 mentors and students on the Chief Delphi binder thread,
or (c) the old FalconDashboard repo. What 4414 described but nobody can check in code is marked **[UNVERIFIED]**.
My own math that fills in a described idea is marked **[inferred]**.

**Licenses.** The binder site states no license (treat as all rights reserved; describe, do not copy). Chief Delphi
posts belong to their authors. `Team4414/FalconDashboard` is a fork of `FRC5190/FalconDashboard`; GitHub reports
**no license** on either, so its code is all rights reserved by default: read it, do not copy it.

**Marks:** [UNVERIFIED] = 4414 said it, no code to check. [inferred] = my reconstruction. [calc] = my arithmetic.
Quotes are 15 words or fewer.

---

## 0. Short version (what matters for Queen Bee)

1. **Shot solver: solve offline, look up online, tune one number.** 4414 simulates every shot that lands between the
   near and far rim for each (distance, radial robot speed), picks the shot with the most room for error measured in
   standard deviations of speed and angle error, fits a 2nd-order polynomial, and evaluates only the polynomial on
   the robot. Sideways robot speed is canceled by the turret with 3D vector math (section 3.1). Queen Bee's
   `SHOT-PHYSICS.md` already does the same "most robust shot, in sigma units" choice (its section 9.4). The 2026
   Championship winner used this approach, which is good (not proof-level) evidence that it works, and it adds a
   **tuning recipe** Queen Bee should adopt:
   fix the launch-angle offset from slow-motion video first, then tune a **single** speed-ratio constant until the
   balls go in (section 3.3).
   **Caveat:** 4414's code is not public and the Orbit 1690 talk that 4414 names as its base could not be reviewed
   for this note (section 11), so the selection rule and the turret "tangential" math in section 3.1 are
   **reconstructions** [inferred], not 4414's stated formulas. Only the plan (offline map, robustness pick,
   polynomial, radial in the fit, tangential in the turret) is from 4414.
2. **Tilt compensation.** When the IMU says the chassis is tilted more than 2 degrees, they rotate the desired
   world-frame launch vector back into the tilted body frame and recompute turret yaw and hood angle (section 3.2).
   Cheap on a Control Hub; low priority on a flat FTC field, but useful when Queen Bee is pushed up on a wheel.
3. **A tested slow reference, a fast production version.** Their tests check that the optimized tilt solver matches
   the full `Rotation3d` math exactly. Queen Bee should keep this pattern for every hot-loop math shortcut (section
   3.2).
4. **Vision is simple and gated.** Turret Limelight, MegaTag1, a time-interpolated history of gyro and turret angle
   to place the camera at the capture time, three sanity gates (inside the field, flat on the floor, not moving or
   turning too fast), then the standard WPILib pose estimator. They let tags correct the gyro zero, so a sloppy
   turret zero cancels out in the aim. Queen Bee's `LOCALIZATION.md` already does each of these; 4414 confirms the
   choices (section 4).
5. **"Find what matters."** 4414 skipped a turret absolute encoder and fancy MegaTag2 fusion because vision would
   not move their score. They spent the time on shot setup and the shooter. Their localization still failed in one
   Einstein match, by a partner's report (section 4.4). Queen Bee lesson: have a non-vision fallback for the shot.
6. **State machines, no commands, autos built on drive-to-point.** Their autos are big deterministic state machines;
   each state sets a drive-to-point goal (tolerances, heading rule, speed scale) and sets subsystem states. Queen Bee
   is already state-machine based; borrow the **goal object** shape for Pedro and for short final approaches
   (section 5).
7. **One auto that works with any partner** beat cleverer autos, because shooting time and end position mattered
   more than pickup count. They also watched top events to find where balls pile up and drove there (section 5.3).
8. **AI-first development.** Agents write most features; humans review; logs are pasted in as context when
   debugging; "skill" files teach agents to build autos, parse logs, and optimize loop time (section 6). Queen Bee
   can copy this with three project skills; Kinetic can make logs easy to hand to an agent.
9. **TideLog: zero-touch log collection.** A pit computer finds the robot on the network, watches its enable state,
   pulls logs by SFTP, streams the live log, and shows a browser log viewer plus power analysis (section 7). This is
   the strongest Kinetic idea in the binder.

---

## 1. File map (what exists and where)

There is no robot-code repository. This is the map of the **sources** that exist.

| Source | What is in it | Link |
|---|---|---|
| Binder site, Software section (07) | Three feature groups: precomputed trajectory map, tilt-compensated shooting, AI-first development | https://2026.team4414.com/#software |
| Binder figure `software.webp` | Shot-simulator screenshot: fan of trajectories, the valid shot region (angle vs. speed), the chosen shot with tolerances, and the 3D fitted surface | https://2026.team4414.com/binder_assets/CadPhotos/software.webp |
| Binder site, Tide Apps (section 11) | 12 named apps: Nautilus (auto paths), TideScout (scouting), TideShot (balls-per-second analyzer), Autonomous Sim (alliance path visualizer), TideScout Film Review, TideMatch (iPad match review with shift timings), Shot Calculator, TidePower (current and battery), TideLogs, TideSim (early-season multiplayer game), TideScout Pick Lists, TideParts | https://2026.team4414.com/#web-apps |
| Binder site, Dye Rotor (mechanical 03) | The indexer: constant slow counter-rotation to stir balls, single-stream feed for high balls per second, passive rollers against jams (section 5.5) | https://2026.team4414.com/#dye-rotor |
| Binder site, Mechanical (01 to 06) | Robot numbers that drive the software: 7.67:1 swerve (for lower current), 3 in flywheel on four Kraken X44, hood 85.3:1 on one X44, turret 55.7:1 on one X44 | https://2026.team4414.com/#drivetrain , https://2026.team4414.com/#shooter , https://2026.team4414.com/#turret |
| Chief Delphi binder thread | 166 posts; 4414 answers on shot solver, tuning, tilt compensation, vision, autos, TideLog, AI | https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602 |
| Post 62 (mentor) | Tilt-compensation summary, gates, and the reference-math test | https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/62 |
| Post 75 (mentor) | Why to build your own single-use apps; AI-agent workflow philosophy (also mentions the unreviewed tilt PR) | https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/75 |
| Posts 105, 107, 109, 111 (mentor) | Turret Limelight, MegaTag1, history buffer, gates, no turret absolute encoder, PhotonVision backups | https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/107 |
| Post 116 (programming team) | Shot solver based on 1690's 2022 talk, robustness selection images, tuning recipe, auto framework, TideLog hosting | https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/116 |
| Posts 124, 127 | Auto strategy choice; the "hub slam" to collect a ball pile | https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/124 |
| Orbit 1690 talk (the base of 4414's solver) | "Software Sessions Part II: PoseTracker and Shoot on the Move" | https://www.youtube.com/watch?v=N6ogT5DjGOk |
| Behind the Bumpers video | Interview including state machines and the shooter model | https://www.youtube.com/watch?v=XM7l9Z1HiDs |
| Einstein 11 match (linked by 4414) | Tilt compensation working on the bump | https://www.youtube.com/watch?v=nArbAFk-0CM&t=146 |
| `Team4414/FalconDashboard` | 2021 fork of 5190's Kotlin trajectory generator and live field viewer, edited to emit Java | https://github.com/Team4414/FalconDashboard |

---

## 2. What the binder says about software (the whole list)

The Software section has one tagline (precomputed trajectories, tilt-compensated shots, AI-first dev loop) and
three groups (https://2026.team4414.com/#software):

- **Precomputed trajectory map.** For a range of inputs (distance, robot velocity) compute all shots that score;
  pick the shot at each input most robust to errors; precompute a 2nd-order polynomial for hood angle and flywheel
  speed; the polynomial covers **radial** robot speed and the turret handles **tangential** speed at runtime with 3D
  vector math.
- **Tilt-compensated shooting.** Robot pitch and yaw transform the 3D shot so they can shoot while on the bump under
  defense.
- **AI-first development.** Agents attempt features, humans review, little code by hand, logs added as context while
  debugging; fully state-machine based with no commands ("Easier for AI to reason about."); skill files to build
  autos, parse logs, and optimize loop time.

That is the full software text on the site. Everything deeper comes from the thread.

---

## 3. Shooting

### 3.1 The precomputed shot map

**Where it comes from.** 4414 says the solver follows Orbit 1690's 2022 talk, with one change: instead of only
simulating shots that hit the **center** of the goal, they find all shots between the **near rim and far rim**. That
gives a region of valid shots and a way to measure each shot's tolerance (post 116,
https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/116).

**What the figure shows** (https://2026.team4414.com/binder_assets/CadPhotos/software.webp, read from the image):

- Left: a fan of ball paths from a release point about 0.6 m up to a goal line about 1.83 m up, red for paths that
  clip the near rim and green for the far rim; the chosen path is drawn in blue.
- Top right, "Valid Shot Region (Angle vs Speed)": launch angle on x (about 37 to 72 degrees), launch speed on y
  (about 8 to 10 m/s). The green curve is the **upper** speed limit (far rim) and the red curve the **lower** limit
  (near rim) for each angle. The shaded band between them is every shot that scores.
- A star marks the chosen shot with an ellipse drawn inside the band. The readout for that input (from
  `software.webp`): optimal 55.0 deg at 8.20 m/s; speed tolerance -0.31/+0.31 m/s; angle tolerance -13.0/+6.0 deg;
  time of flight 1.165 s.
- Bottom right: a 3D surface of hood angle over (distance 1 to 6 m, radial speed about -2 to +2 m/s). This is the
  table the polynomial is fit to.
- Two more images show the same plot for other inputs (three different images, so three different readings):
  - Post 116's second image
    ([20949547...cd3ac9af.png](https://www.chiefdelphi.com/uploads/default/original/4X/2/0/9/20949547a467df3f5a81016b2d250be4cd3ac9af.png)):
    56.1 deg at 8.32 m/s, -0.32/+0.32 m/s, -12.1/+5.9 deg.
  - The binder's Tide Apps screenshot
    ([shot calculator.webp](https://2026.team4414.com/binder_assets/WebAppPhotos/shot%20calculator.webp)): 52.9 deg at
    8.27 m/s, -0.29/+0.29 m/s, -7.9/+8.1 deg. Its selection panel is headed "Tolerance Region (Rhombus)" (the label is
    partly cut off at the bottom edge of the screenshot), even though the marker itself is drawn as an ellipse.

**The math, step by step** (the plan is 4414's; the formulas are [inferred] from the text and figures):

1. **Grid.** Distance d from 1 to 6 m and radial robot speed v_r over the expected range.
2. **Simulate.** For each grid point and each launch angle theta in a sweep, find by bisection the exit speed
   `s_low(theta)` that just clears the near rim and `s_high(theta)` that just reaches the far rim. Each shot is
   integrated with gravity, and 4414 says adding drag, Magnus lift, and rim collisions was trivial once the base sim
   existed (post 116). Whether those were on in the final table is [UNVERIFIED].
3. **Pick the most robust shot.** Post 116 says they selected the shot by the standard deviation of exit speed and
   angle error. The Shot Calculator's own panel label, "Tolerance Region (Rhombus)", is the best primary clue to the
   shape, so this note uses the same reconstruction as `source-4414-falcon.md` 4.3: scale the speed axis by the
   expected speed error sigma_s and the angle axis by the expected angle error sigma_theta, and pick the point whose
   largest **diamond** `|dv|/(k sigma_s) + |dtheta|/(k sigma_theta) <= 1` still fits inside the band (largest k
   wins) [inferred]. The ellipse in the images is a drawing of the chosen point, not evidence of an elliptical
   rule. A diamond guards against speed and angle errors adding up in the worst direction, which an axis-only
   check would miss.
4. **Fit.** For hood angle and for flywheel speed, fit a 2D quadratic by least squares over the grid:
   `theta(d, v_r) = a0 + a1 d + a2 v_r + a3 d^2 + a4 d v_r + a5 v_r^2` (6 numbers; the same for speed). Whether they
   used the full 6-term quadratic or a separate quadratic per input is [UNVERIFIED].
5. **Run time.** Two polynomial evaluations per loop (about 12 multiplies). Then the turret cancels tangential speed:
   in a frame with x toward the goal and robot velocity (v_r, v_t), the robot-relative horizontal launch velocity
   must be (h, -v_t), where h is the horizontal speed from the table. So the turret leads by
   `delta_psi = atan2(-v_t, h)` and the horizontal speed grows to `sqrt(h^2 + v_t^2)` [inferred: a reconstruction
   from the binder's one-line description. 1690's talk is the stated reference for the exact form, and it was not
   reviewed for this note (section 11), so treat this as standard vector math, not as 4414's method].

**What the numbers say** [calc]: speed tolerance of +/-0.31 m/s on 8.2 m/s is about +/-3.8%, while angle tolerance
is at least 6 degrees. So **exit speed is the error that decides makes**, not hood angle. The chosen angle sits a
little above the minimum-speed angle (the bottom of the red curve, about 53 to 54 deg), where the band is tall and a
hood error moves the speed limits least. Queen Bee's own sensitivity table (`SHOT-PHYSICS.md` section 9.4) reaches
the same conclusion for BIOBUZZ.

**More than one shot family.** They repeated the whole process for feeding shots: one low shot tuned for low bounce
and one over the back of the net (post 116). Each family gets its own table.

**FTC mapping.** All of this runs offline (desktop Java or Python), then ships to the Control Hub as a small
constants file. Evaluation cost is trivial for the Control Hub's ARM CPU. Queen Bee's design uses a trilinear lookup
on a precomputed surface (`SHOT-PHYSICS.md` 8.4) plus a live robust search; a polynomial is smaller and smoother but
less exact near the edge of range. **Recommendation:** keep Queen Bee's surface, but add the 4414 polynomial as an
**independent check** in the unit tests (both should agree within a set tolerance across the grid), and as a cheap
fallback if the live solver ever runs over its time budget.

### 3.2 Tilt compensation

**What they said** (post 62, https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/62):
every hub, feed, and net-feed shot passes its nominal turret and hood setpoints through one helper before commanding
hardware. The helper only acts when a tunable flag `Shot/TiltComp/Enabled` is on, a shoot-on-the-fly tilt lockout is
not active, and total tilt is **above 2 degrees**. It builds the desired world-space launch vector from the nominal
turret and hood, rotates it back through yaw, pitch, and roll, and converts it to a new turret azimuth and hood
elevation. Their tests check that the optimized solver matches the older full `Rotation3d` math exactly. The mentor
also said the code was written in a single agent run and was not hand-reviewed (post 62; post 75 mentions the
unreviewed pull request again); the tests were the check.

**The math** [inferred, standard rotation math]:

```
desired direction, level frame:   d = ( cos(theta) cos(psi), cos(theta) sin(psi), sin(theta) )
chassis tilt from the IMU:        R = Ry(pitch) * Rx(roll)          (yaw is already handled by psi)
direction in the tilted body:     b = R^T * d
new turret yaw:                   psi'   = atan2(b.y, b.x)
new hood angle:                   theta' = atan2(b.z, sqrt(b.x^2 + b.y^2))
apply only if  sqrt(pitch^2 + roll^2) > 2 deg,  then clamp theta' to the hood range
```

The "optimized" version writes out the 3x3 products by hand (no object allocation), and a JUnit test compares it to
the slow `Rotation3d` version on random inputs. The release point also moves when the chassis tilts (the turret is
higher on one side); 4414 did not mention correcting that, and at 2 to 10 degrees it is a few centimeters [calc
for a 0.5 m tall turret: 0.5 x sin(5 deg) = 4.4 cm].

**FTC mapping.** Pitch and roll come from the Control Hub IMU (BHI260AP or BNO055 via the `IMU` interface,
`getRobotYawPitchRollAngles()`); the goBILDA Pinpoint gives yaw only. Reading the hub IMU is an I2C transaction
(several ms), so read it at a slower rate or only when the shooter is active. BIOBUZZ is a flat field, so the gain is
small; it matters when Queen Bee is shoved onto a wheel or rides up on a field element or another robot.
**Recommendation:** low priority. If added: a tunable enable flag, a 2 deg dead band, a lockout while the robot is
accelerating hard, and the fast-vs-reference unit test.

### 3.3 How they tune it on the real robot

This is the most useful practical part (post 116):

1. **Launch angle first.** Measure the real launch angle from well-framed slow-motion video. They found the offset
   from the hood command stays near constant across angles, so it becomes one constant +/- on hood angle.
2. **Then one speed constant.** The ratio from flywheel rps to ball exit m/s was nearly linear for most shooter
   versions. Tune that one ratio until shots go in; then every distance works at once.
3. **If not linear,** a small 1D map of rps to m/s (one revision needed it). Still far easier than a full
   distance-speed-angle table.
4. **Ball wear** is handled by a small change to the same ratio, which fixes the whole range at once. A fully
   empirical table cannot be nudged that way.

Their stated goal: not to remove empirical tuning, but to fold the unknowns into **one number** you can tune. They
say the system was built before the robot ran and was mostly set-and-forget, apart from feedforward and ratio
updates when the shooter changed. They also admit it was not the best shot or best shoot-on-the-move in the event.

**FTC mapping.** Queen Bee already has a launch efficiency `eta_p` per game piece (`SHOT-PHYSICS.md` 5.3) and a
hood offset, which are exactly 4414's two knobs. **Recommendation:** write the tuning procedure in that order as the
standard Queen Bee shooter bring-up (angle offset from 240 fps video, then `eta` per piece, nothing else), expose both
as Kinetic tunables, and log a "ball age" or session note so `eta` drift over a set of balls can be seen.

---

## 4. Localization and filtering

### 4.1 Cameras

- One Limelight on the **turret**, running **MegaTag1** (pose from the tags alone). Two USB cameras on an Orange Pi
  running PhotonVision on the turret plate give extra estimates when the Limelight sees nothing (post 107,
  https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/107).
- They tried MegaTag2 and hybrids on the roboRIO (for example transforming MegaTag1 estimates with the gyro) and
  found small gains compared to **a well-placed camera pointed at what you care about**.
- Reliability: they distrust PhotonVision after years of trouble, and two Orange Pi USB ports died at Championship
  (likely ESD), so elims ran on one USB camera (post 111). They fried Limelights trying to run Ethernet and HDMI
  together (post 105).

### 4.2 The fusion pipeline

From post 107, in order:

1. Save gyro heading and turret angle in WPILib `TimeInterpolatableBuffer`s (a time-stamped history that
   interpolates between samples).
2. When a tag pose arrives, look up gyro and turret **at the frame's capture time**, and use them to turn the
   camera pose into a robot pose.
3. Reject the estimate unless it is inside the field, approximately flat on the floor, and the robot is not moving
   or rotating too fast. (Thresholds [UNVERIFIED].)
4. Merge into WPILib's `SwerveDrivePoseEstimator`.

**What the estimator does (the "Kalman" part).** `SwerveDrivePoseEstimator` is a simplified Kalman filter. Each
loop, odometry moves the pose. A vision pose with standard deviations `sigma_v` (x, y, heading) is blended with the
odometry pose using a fixed per-axis gain `K = q / (q + sqrt(q * r))`, which equals
`sigma_odom / (sigma_odom + sigma_vision)`, where `q = sigma_odom^2` is the odometry variance and `r = sigma_v^2` the
vision variance ([PoseEstimator.java, WPILib v2026.2.1](https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/estimator/PoseEstimator.java),
`setVisionMeasurementStdDevs`). For example, `sigma_odom` 0.1 and `sigma_vision` 0.3 give `K` = 0.25. Because measurements are old, it rewinds to the capture time in its own pose history, applies the
correction there, and replays odometry to now. (This is WPILib's documented behavior; 4414's standard-deviation
values are [UNVERIFIED].)

### 4.3 No turret absolute encoder, on purpose

4414 has no absolute encoder on the turret and no exact zeroing; they set it near zero by eye. Because the camera
rides the turret and tag estimates also update the **gyro zero**, any turret zero error shows up as a heading offset,
and the turret still points at the goal. The cost is a degree or so of gyro skew that drivers do not notice (posts
107, 109). They call this a hot take and say it is not the best way, but vision was not where their points were.

### 4.4 A warning from the field

An alliance partner thanked them for carrying the match "when localization took a dump in Einstein 4" (post 47,
https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/47). The cause is not stated
[UNVERIFIED]. Even the eventual Championship winner's pose estimate failed in a top match.

### 4.5 FTC mapping and what Queen Bee already does

| 4414 practice | Queen Bee today (`LOCALIZATION.md`) | Verdict |
|---|---|---|
| Camera on the turret, pose built from turret angle at capture time | `CameraChain` with `OdomHistory` and `MechanismHistory` rings (1.5 s) | Same idea; keep |
| Turret zero error cancels in aim because camera and shooter share the turret | Section 8.9 says the same | Same; keep |
| Tags update gyro zero | Heading from tags only with tags 9 in or more apart | Queen Bee is stricter; keep stricter (Pinpoint yaw is very good) |
| MegaTag1 over MegaTag2 | Own `TagSolver` | No change; the Limelight 3A can do either, and 4414's result says camera placement matters more |
| Gates: in field, flat, not moving fast | Gates in section 7.4 | Add an explicit "flat on the floor" check (solved z and roll/pitch near zero) if not there |
| Backup cameras | One Limelight 3A, four wall distance sensors | Wall sensors are Queen Bee's backup; keep them |
| WPILib pose estimator (fixed gains) | `OffsetFilter` (3-state Kalman on the odometry-to-field offset) | Queen Bee's is more complete; keep |

**New takeaway for Queen Bee:** add a **shot fallback that does not need vision**: a driver-selected fixed shot
from a known spot (for example a field wall contact point) and a "trust odometry only" mode, so a camera or tag
failure in a final match does not end scoring. Section 4.4 is the reason.

---

## 5. Autonomous and match automation

### 5.1 Why they left command-based and existing path tools

Asked why they wrote their own auto path tool, 4414 said the open-source tools are good, but they rely on commands
to schedule actions, and 4414 went fully state-machine based, so those tools no longer fit (post 116).

### 5.2 Their auto framework

Built around **drive-to-point** (post 116):

- Each auto **state** sets a drive-to-point **goal**: position tolerances, heading behavior, and velocity scaling.
- The same state sets subsystem state machines (intake, shoot) directly.
- Each auto is one large **deterministic state machine**. Transitions fire on conditions such as drive-to-point
  done or heading within tolerance.
- Paths are designed in **Nautilus**, their in-house path planner and visualizer
  (https://2026.team4414.com/#web-apps). How Nautilus output reaches the robot is [UNVERIFIED].

**FTC mapping.** Queen Bee uses Pedro Pathing and an adaptive planner (`AUTO-PLANNER.md`). The borrowable part is
the **goal object**: one small value class per motion step with target pose, position and heading tolerances, a
heading rule (hold, face target, face travel), a speed scale, and the subsystem states to set on entry and exit. The
same object can drive either a Pedro path or a short PID drive-to-point for the last few inches (the fastest way to
settle a mecanum robot at a shooting spot). Transitions should be on **conditions**, never on fixed waits.

### 5.3 Strategy lessons from their autos

- **One auto for every match.** They tested several two-sweep variants and chose a single auto because it gave the
  most time spent shooting, a good position at the end of auto (not ending center can cost 30 to 40 balls if you
  cannot get back in time), and compatibility with any third robot (they cross the bump only once, so a stuck
  partner does not block them) (post 124,
  https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602/124). They said autos were not
  their strong suit, so one auto they could always run paid off.
- **Scout where pieces end up.** After watching top events they saw balls collect in a triangle behind the hub, so
  the auto "slams" the hub to collect them. It is for pickup, not for odometry reset (post 127).

**Queen Bee mapping.** For `AUTO-PLANNER.md`: (1) score candidate plans on **shooting time and end pose** as well
as pickups; (2) add a "where pieces pile up" prior from watching early BIOBUZZ events and let the planner consider
those spots as pickup targets; (3) keep a default plan that never interferes with a partner, and make it the first
choice when the partner's auto is unknown.

### 5.4 TeleOp automation

The binder does not describe driver controls or TeleOp assists beyond shoot-on-the-move, the tilt lockout, and
state machines [UNVERIFIED beyond that]. The drivetrain note (7.67:1 swerve to reduce current when accelerating) shows
the team picked gearing for **current draw**, not top speed. FTC mapping: with 4 drive motors plus shooter and
turret on one 12 V battery, Queen Bee should check acceleration current in the log (see section 7, power analyzer).

### 5.5 Feed automation: the dye rotor

The binder's Dye Rotor section (https://2026.team4414.com/#dye-rotor, mechanical 03) describes the indexer's
automatic behavior, which the software section does not mention:

- **Constant slow counter-rotation.** The rotor always turns slowly in the opposite direction, past a "dolphin fin"
  ramp, to stir the balls and cut packing pressure, so balls do not lock into a jam in the hopper.
- **Single-stream feed for a high balls-per-second rate.** The section's tagline says it is tuned for high
  balls-per-second shooting in a single stream; a "shrink wrap" surface lets balls fall smoothly around the rotor and
  reduces stirring while firing.
- **Passive rollers against jams.** Free-spinning plastic rollers on bearings at the hook and ramp let balls push
  each other through and lower current draw.
- Hardware context: two Kraken X60s on the rollers and one on rotation (36.4:1).

**FTC mapping.** Queen Bee holds at most 4 balls, so packing pressure is small, but the pattern still applies to the
indexer: while **holding**, run a slow reverse or a short back-and-forth agitate on the indexer motor or servo
(power and period [TUNE]) so a ball does not sit wedged against the gate crank; **stop agitating while firing**, so
the feed is a clean single stream timed by the S2 break-beam. Cross-reference 1678's late-burst "agitate" pulse
(`source-1678.md` 6.5), which clears the last ball of a volley. Log agitate time so a jam rate can be compared with and
without it in practice.

---

## 6. AI-first development (how they write code)

From the binder and posts 62 and 75:

- Agents attempt features; humans review; little code is written by hand.
- When debugging, they paste **logs** into the agent's context.
- The code is all state machines, no commands, because that is easier for an agent to reason about.
- **Skill files** teach agents three jobs: build autos, parse logs, optimize loop time. People asked for the skill
  files (post 142); none were released.
- The tilt compensation was a single agent run with tests and no human review (posts 62 and 75). The mentor's view:
  students now architect systems and manage agents like a team of interns.
- Their apps are "single-use software": the mentor says do not copy theirs, build your own, because each fits one
  team's need (post 75).

**Queen Bee mapping.** Queen Bee is being designed with an agent already, so the fit is natural. Concrete steps:

1. Add three project skills under `.claude/skills/` (or the team's agent tool of choice): **build an auto** (how to
   write a planner task and its goal objects, with a checklist), **read a match log** (where Kinetic logs live,
   field names, what to plot first), **loop-time audit** (count hardware transactions per loop against the budget
   in `notes-practice-autos.md` section 5).
2. Keep **human review** for robot code even if 4414 skipped it once: require a reference test (slow math vs. fast
   math) for every optimized function, like their tilt test.
3. Keep the code state-machine based with one file per machine and plain names; it helps people and agents.

**Kinetic mapping.** A one-click "export this match log as compact text or CSV for an agent" in the dashboard
would make the logs-as-context loop easy.

---

## 7. Tide Apps (tools around the robot)

From https://2026.team4414.com/#web-apps and the thread:

| App | What it does (paraphrased) | Queen Bee or Kinetic idea |
|---|---|---|
| **TideLogs** | Server-hosted AdvantageScope-style log viewer: anyone can view any log | See below; best Kinetic idea here |
| **TidePower** | Current draw and battery health across subsystems | Kinetic page: per-motor current and battery voltage over a match, with brownout markers |
| **Shot Calculator** | Physics sim for best exit speed and release angle | Queen Bee's offline shot-table builder (`SHOT-PHYSICS.md`) is the same tool; add the valid-region plot as a Kinetic or desktop view |
| **TideShot** | Balls-per-second analyzer from video | A 240 fps video tool to measure feed rate and exit angle; fits the Queen Bee calibration procedure |
| **Nautilus** | Auto path planner and visualizer | Queen Bee: Pedro paths plus the planner's preview |
| **Autonomous Sim** | Shared drawing of all three alliance autos for strategy | For FTC: two-robot alliance auto overlay to check for collisions before a match |
| **TideScout** | Scouting app with multiplayer pick lists and AI agents | Outside robot code; note for the strategy side |
| **TideScout Film Review** | Pairs match video with scouting data | Post-match review: video next to the robot log (see `CHAMPIONSHIP-CODE.md` 7.6, driving practice) |
| **TideMatch** | iPad match review lined up with the game's shift timings | Same: review by match phase |
| **TideScout Pick Lists** | Ranks teams by scoring efficiency and reliability for playoffs | Outside robot code |
| **TideSim** | Early-season multiplayer top-down game to choose the robot architecture | Matches the simulator research in `docs/research/simulators/` |
| **TideParts** | Part tracking from Onshape and Fabworks with little data entry | Outside robot code |

**How TideLog works** (post 116): a pit computer on the robot's 6 GHz network runs a Docker container that scans the
subnet for robots as they join, connects to each (threaded, so several robots at once), listens over NetworkTables 4
for enable and disable, downloads logs by **SFTP**, and also **streams the log while it is still being written**
(by reading the growing file). It adds power and motor analysis and a modified AdvantageScope Lite in the browser, so
nobody has to download logs to compare them.

**FTC and Kinetic mapping.** The Control Hub is reachable over its Wi-Fi at a fixed address, with adb and the file
system. A Kinetic feature: when the OpMode stops, **pull the newest log automatically** to the laptop, file it by
date and match, and open it in the viewer; optionally tail the log during a practice run. This removes the most
common reason logs are never looked at (nobody copied them off the robot). Mark as a request for the Kinetic session;
check against Kinetic's existing log handling before proposing.

---

## 8. The old code that does exist: `Team4414/FalconDashboard`

https://github.com/Team4414/FalconDashboard (fork of https://github.com/FRC5190/FalconDashboard; no license file;
Kotlin and JavaFX; last push 2021-10-21).

| File | What it does |
|---|---|
| [`README.md`](https://github.com/Team4414/FalconDashboard/blob/master/README.md) | Says it is 5190's dashboard, edited slightly by 4414; lists the `Live_Dashboard` NetworkTables keys: `robotX`, `robotY` (feet), `robotHeading` (radians), `pathX`, `pathY`, `isFollowingPath`, `visionTargets` |
| [`Network.kt`](https://github.com/Team4414/FalconDashboard/blob/master/src/main/kotlin/org/ghrobotics/falcondashboard/Network.kt) | Polls the table every 20 ms; draws the robot pose and, while a path is running, the **reference pose and the actual pose** side by side, clearing the trail when a new path starts |
| [`generator/GeneratorView.kt`](https://github.com/Team4414/FalconDashboard/blob/master/src/main/kotlin/org/ghrobotics/falcondashboard/generator/GeneratorView.kt) | Waypoint editor built on WPILib `TrajectoryGenerator`: start and end speed, max speed, max acceleration, max centripetal acceleration, reversed, clamped cubic splines, an experimental path finder |
| `generator/fragments/CodeFragment.kt` | 4414's main change (commit `5acb325`, "Makes the code outpt in java"): export the waypoints as Java code |

**Why it matters for Queen Bee.** The one idea worth keeping is the **reference-vs-actual trail**: while following
a path, draw where the path wanted the robot and where it really was, on the same field view. The gap is the
path-following error, which is the first thing to look at when an auto misses. Kinetic should show Pedro's target
pose next to the fused pose during autos (check whether it already does). The **max centripetal acceleration**
limit is also worth keeping in Queen Bee's path settings: on mecanum it is what keeps the wheels from sliding in
turns, which protects Pinpoint odometry.

---

## 9. What is impressive or new

1. **Near-rim to far-rim simulation** gives a measured tolerance for every shot, not just a center hit, and the
   robust choice falls out of it. Simple and powerful.
2. **One tuning constant.** Folding all of the launcher's unknowns into one ratio, plus one angle offset, made
   in-season tuning almost free.
3. **The software was ready before the robot ran.** The whole shot pipeline was built and tested in simulation first.
4. **Tilt compensation shipped with a reference-math test**, written in one agent run.
5. **Ruthless prioritization:** no turret absolute encoder, MegaTag1 only, one auto for every match, all because
   those choices did not move points.
6. **Tooling everywhere** (12 apps in binder section 11), built mostly by students with agents.

---

## 10. Borrow list for Queen Bee and Kinetic (ranked)

| # | Borrow | Where it goes | Effort | Notes |
|---|---|---|---|---|
| 1 | Shooter bring-up order: angle offset from slow-motion video, then one `eta` per piece | `SHOT-PHYSICS.md` tuning section, `TEST-PLAN.md` | Small | Same knobs Queen Bee already has; adds the order and the "one knob" rule |
| 2 | Non-vision shot fallback (fixed spot, odometry-only mode) | `LOCALIZATION.md`, driver bindings | Small | Section 4.4 |
| 3 | Reference-vs-fast unit tests for every optimized math routine | `TEST-PLAN.md` | Small | 4414's tilt test |
| 4 | Auto goal object (pose, tolerances, heading rule, speed scale, subsystem states) | `AUTO-PLANNER.md` | Medium | Works with Pedro and a final drive-to-point |
| 5 | Planner scores shooting time and end pose; "pile-up" pickup priors; a partner-safe default | `AUTO-PLANNER.md` | Medium | Section 5.3 |
| 6 | Auto log pull on OpMode stop, plus an agent-friendly log export | Kinetic request | Medium | TideLog |
| 7 | Reference-vs-actual path trail during autos | Kinetic request | Small | FalconDashboard |
| 8 | Per-motor current and battery page | Kinetic request | Medium | Power analyzer; note each motor current read costs a hub transaction |
| 9 | Three agent skills: build an auto, read a log, loop-time audit | Project `.claude/skills/` | Small | Section 6 |
| 10 | Polynomial fit as a test oracle and fallback for the shot surface | `SHOT-PHYSICS.md` | Small | Section 3.1 |
| 11 | Tilt compensation with 2 deg dead band, enable flag, and lockout | `SHOT-PHYSICS.md` | Small | Low priority on a flat field |
| 12 | "Flat on the floor" gate for tag poses | `LOCALIZATION.md` 7.4 | Small | If not already there |

---

## 11. Open items

- 4414's robot code is not public. If it is ever released, re-check sections 3 to 5 against the real files.
- The exact polynomial form, the sigma values used for shot selection, the vision gate thresholds, and the pose
  estimator standard deviations are all [UNVERIFIED].
- The Orbit 1690 talk (https://www.youtube.com/watch?v=N6ogT5DjGOk) is the base of 4414's solver and could not be
  reviewed: the video page gives no transcript or slides to an automated reader, and a web search found no written
  summary. So the tangential and lead math in 3.1 stays a reconstruction [inferred]; the short version says so.
  1690 has no public code (`source-peers.md` 7), so the talk remains the only primary source. A person should watch
  it and correct 3.1 step 5 if it differs.
- The Behind the Bumpers interview (https://www.youtube.com/watch?v=XM7l9Z1HiDs) was not transcribed. Its Chief
  Delphi thread (https://www.chiefdelphi.com/t/4414-high-tide-behind-the-bumpers-2026/520190, 3 posts, read in full)
  only mentions that the video covers state machines and the shooter model, and praises 4414's scouting culture
  (8 to 10 scouts, each making a pick list); it says nothing about drive practice.

## Sources

- S1. 4414 binder site: https://2026.team4414.com/ (read in full; sections #software, #web-apps, #dye-rotor,
  #shooter, #turret, #drivetrain); figures https://2026.team4414.com/binder_assets/CadPhotos/software.webp and
  https://2026.team4414.com/binder_assets/WebAppPhotos/shot%20calculator.webp
- S0. 2026 Championship result: https://www.statbotics.io/match/2026cmptx_f1m3 (Einstein finals, 4065, 4414, 1323
  beat 868, 2910, 2046, 2 to 1)
- S2. Chief Delphi binder thread: https://www.chiefdelphi.com/t/team-4414-hightide-2026-tech-binder-ripcurrent/519602
  (posts 47, 62, 75, 105, 107, 109, 111, 116, 124, 127, 142)
- S3. Shot-selection image from post 116:
  https://www.chiefdelphi.com/uploads/default/original/4X/2/0/9/20949547a467df3f5a81016b2d250be4cd3ac9af.png
- S4. Orbit 1690 Software Sessions Part II: https://www.youtube.com/watch?v=N6ogT5DjGOk
- S5. Behind the Bumpers: https://www.youtube.com/watch?v=XM7l9Z1HiDs ; thread
  https://www.chiefdelphi.com/t/4414-high-tide-behind-the-bumpers-2026/520190
- S6. Einstein 11 (tilt compensation in play): https://www.youtube.com/watch?v=nArbAFk-0CM&t=146
- S7. `Team4414/FalconDashboard`: https://github.com/Team4414/FalconDashboard ; upstream
  https://github.com/FRC5190/FalconDashboard
- S8. `Team4414` organization repo list (newest push 2021): https://github.com/orgs/Team4414/repositories
