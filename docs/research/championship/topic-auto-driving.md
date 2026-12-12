# Topic: automated driving (what championship FRC teams do, and what Queen Bee should do)

Queen Bee robot code, FTC 38063, BIOBUZZ 2026-27. Research notes, 2026-12-11. No Queen Bee code yet.

**What this file is.** A comparison of how championship FRC teams (254, 1678, 2910, 6328, 1114, 4481, and 4414 by
description only) handle **automated driving**: auto-align to scoring spots, driver-assist blending, on-the-fly paths,
heading lock and snap, acceleration and tip limits, collisions and defense, autos that adapt during the match, and
driver controls. For each idea it gives the math, ranks the approaches, and says how it maps to Queen Bee's FTC
hardware (REV Control Hub, Java, mecanum, goBILDA Pinpoint, hub IMU, Limelight 3A, four wall sensors, Pedro Pathing 3,
no CAN bus, 8 servo ports, I2C sensors) and which generic features Kinetic could offer.

**How it was built.** From the six source notes in this folder (`source-1678.md`, `source-254.md`, `source-2910.md`,
`source-4414-site.md`, `source-4414-falcon.md`, `source-peers.md`), plus a new read of the driving code itself
(section 2 lists the files). Read through the GitHub API and raw file views only; nothing was cloned, built, or run.
No code is copied; quotes stay under 15 words.

**What it does not repeat.** Queen Bee's design already has: holds not toggles and the 60 %-for-0.15 s hard-push
takeover (`ARCHITECTURE.md` 8, `AUTO-PLANNER.md` 17); `AccelCaps` at 0.328 g lift down and 0.284 g lift up; Pedro as
the single drive owner through `PedroBridge`; a slewed pose view for Pedro (`LOCALIZATION.md` 11.3); a leg library
built on the desktop plus live joins (`AUTO-PLANNER.md` 10); partner lanes and a yield rule (10.4); recovery rows
(11); `DriveToPose` with an approach angle and a straight-in radius; and the utility-based AUTO planner. The source
notes already cover 1678's collision detector, 254's ready-to-score gate, and 6328's speed cap in detail; this file
only uses them for the comparison and adds what the new code reading found.

**Marks.** **[UNVERIFIED]** = not confirmed from code or a primary source. **[est]** = estimate. **[VERIFY]** = check
on the robot, in the FTC SDK, in Pedro, or in Kinetic before building. **[idea]** = a Queen Bee proposal no team was
seen doing.

---

## 0. Licenses for the code read in this pass

| Repo (commit read) | License | What that allows |
|---|---|---|
| Team254/FRC-2025-Public (`ae1aa58`) | MIT | Ideas and code with the notice kept; this file copies none |
| Mechanical-Advantage/RobotCode2026Public (`5f53c92`) | MIT | Same |
| FRCTeam2910/2026CompetitionRobot-Public (`921c85b`) | MIT (AdvantageKit inside is GPL v3) | Same; never paste AdvantageKit source |
| Simbotics/2026-Simbot-Tim (`b02f508`) | MIT | Same |
| FRC-4481-Team-Rembrandts/2026-robot-public (`e00d344`) | GitHub reports none; `robot/` files cite the WPILib BSD license, `lib/` files cite GPL-3.0 | Describe ideas only |
| frc1678/C2026-Public (`0f403dd`) | No license of its own (stock WPILib BSD notice; GitHub reports NOASSERTION) | Borrow ideas, not code |
| 4414 (no 2026 code is public) | Binder site states none | Described from posts only |

---

## 1. The short version

1. **Nobody blends driver and robot continuously.** Every team read either gives each axis one owner (the robot
   owns rotation while the driver owns translation: 1678, 6328, 2910, 1114, 4481) or hands the whole drive to the
   robot while a button is held (254's align, 2910's drive-to-point). The only "blend" is a **speed limit** the robot
   puts on the driver's sticks. Queen Bee should do the same: axis ownership, held takeovers, and one speed governor.
2. **The speed governor is the best driver assist for a shoot-on-the-move robot.** 4481 (a turret robot) drops the
   drive limit to 1.7 m/s and 1 rad/s while a shot is requested and **slews the limit** at 5 m/s per second so the
   driver feels a ramp, not a wall. 6328 computes the cap from the shot geometry. 2910 scales translation by 0.3 when
   passing. Queen Bee: a `SpeedBudget` that takes the lowest of named limit requests, slews it, and shows the reason.
3. **Two teams rotate the robot about the shooter, not the frame center, while aiming** (6328 blends it in by heading
   error; 4481 does it whenever a shot is requested). For a turret robot this keeps the turret axis still when the
   driver turns, so the shot lead sees translation only. Cheap on mecanum: one line of kinematics.
4. **Drive-to-pose controllers converge on one recipe:** a 1-D motion profile on the **distance** to the goal (so the
   robot drives a straight line), seeded with the current approach speed, a feedforward that fades out in the last
   few centimeters, a separate heading controller, and "done" only after staying in tolerance for a short time. 2910
   adds a static-friction floor; 1678 adds a settle window and a drive-holds-until-mechanism-done handshake.
5. **Heading hold needs a latch rule.** 254 waits until 0.25 s after the turn stick is released, or until the turn
   rate drops under 10 deg/s, before it captures the heading, so the robot never snaps back.
6. **Skew compensation** (2910): rotate the field-centric command by minus turn rate times about 30 ms. Mecanum
   field-centric drive curves the same way when spinning; this is a one-line fix with a simple tuning test.
7. **Tip and acceleration limits are direction-dependent** at 254 (align moves use 0.8 of the drive's maximum
   acceleration forward but 0.4 sideways, tighter still with the elevator up). The physics says the right shape is a per-axis, asymmetric box in the robot
   frame. Queen Bee's single 0.328 g and 0.284 g caps should become four numbers per lift band.
8. **Collision handling in public code is AUTO-only and simple:** 1678's "actual speed under 45 % of planned for
   150 ms" detector, and "end the path on pose reached or time up" (254, 2910). Defense handling is a wheel lock
   (X or O shape), which mecanum cannot do; the FTC form is an active position hold, time-capped.
9. **Adaptive autos in public code are simpler than Queen Bee's planner.** The best pieces to borrow are 6328's
   **line-crossing triggers** (end a leg when the robot crosses a field line, with the robot's half-length as
   margin), 6328's **repeat-the-cycle-until-time** structure with "return to the closest shot spot", and 254's
   lost-piece retry and fixed-time cut. Queen Bee's utility planner is ahead of all of them.
10. **Driver controls:** radial deadband then square the magnitude (6328), squared turn scaled to 0.9 (1114), slow
    mode as a hold with a light (1114), turn boost on a stick click (4481), pose-reset buttons that need two buttons
    held for 0.2 s (4481), and rumble for "refused" and "jammed" (1678). FTC gamepads have fewer buttons, so 2910's
    back-paddle fallback ladder moves to gamepad2.

The ranked list of what Queen Bee should build is in section 11; Kinetic features are in section 12.

---

## 2. Code read for this topic (new in this pass)

| Team | File | What it does for driving |
|---|---|---|
| 254 | [DriveMaintainingHeadingCommand.java][254-head] | TeleOp field-centric drive, heading-hold latch (L85-L107), snap to nearest reef face (L111-L135), barge lock with a 1 m band (L137-L164) |
| 6328 | [DriveCommands.java][6328-dc] | Stick shaping (L85-L115), snap to +/-90 deg under the tower (L145-L181), tilt check (L183-L196), drive while launching with heading feedforward, speed cap, center-of-rotation blend, and O-lock (L210-L357) |
| 6328 | [Drive.java][6328-drive] | `runVelocity` discretizes the command (L166-L182); X and O wheel locks (L213-L234) |
| 6328 | [AutoBuilder.java][6328-ab], [AutoCommands.java][6328-ac] | Autos from chooser answers, legs that end on line crossings, a repeating intake-and-shoot cycle (L476-L578), `xCrossed` (L1119-L1135) |
| 1678 | [DriveConstants.java][1678-dc] | TeleOp request and linear scaled deadband (L160-L191, L249-L257), heading lock with fading feedforward (L201-L247) |
| 2910 | [SwerveSubsystem.java][2910-sw] | Deadband and skew constants (L56-L65), center-of-rotation offset (L220), rotation-lock states, anti-defense wheel lock (L401-L431), drive-to-point (L432-L470) |
| 2910 | [RobotContainer.java][2910-rc], [SuperStructure.java][2910-ss] | One-controller layout with back paddles (L225-L298); wheel-lock override (L528-L542) |
| 1114 | [DriveTeleop.java][1114-tele], [DriveOverBump.java][1114-bump], [DriveLockBump.java][1114-lockbump], [DriveConstants.java][1114-dcon] | Turn shaping, slow mode, slower turning while intaking, bump crossing by tilt, diagonal heading lock, tolerances |
| 4481 | [SpeedManager.java][4481-sm], [TeleopBindings.java][4481-tb], [SwerveDriveConstants.java][4481-sdc] | Slewed speed limits per mode, rotation about the turret while shooting, turn boost, pose-reset buttons, target by zone |

---

## 3. Driver controls and stick shaping

### 3.1 What each team does

| Team | Deadband | Curve | Speed modes | Source |
|---|---|---|---|---|
| 6328 | 0.1 on the **stick vector's length** (radial), then rescaled | Square the length, keep the direction; turn squared with sign | None in TeleOp; caps while launching | [DriveCommands L85-L115][6328-dc-shape] |
| 2910 | 0.1 per axis | Square each axis, keep the sign | Translation scalar per state (1.0 score, 0.3 pass) | [SwerveSubsystem L56-L65][2910-sw-db], `source-2910.md` 6.1 |
| 1678 | 0.05 per axis, rescaled so output starts at 0 | Linear | Robot owns rotation while shooting | [DriveConstants L249-L257][1678-db] |
| 254 | 5 % of max speed, 0.05 on turn | Linear (CTRE request deadband) | Modal controls change every button | [DriveMaintainingHeadingCommand L59-L71][254-head] |
| 1114 | Per stick | Turn squared, times 0.9; turn halved while intaking | Slow-drive hold divides translation by 1.5 and lights an LED | [DriveTeleop L53-L102][1114-tele] |
| 4481 | [UNVERIFIED] (in the library drive) | [UNVERIFIED] | Normal turn rate is 0.42 of the theoretical; stick click doubles it; shooting and feeding limits | [SwerveDriveConstants L27-L40][4481-sdc], [TeleopBindings L101-L110][4481-tb] |

### 3.2 The math, and why radial beats per-axis

Per-axis deadband zeroes each axis separately, so a slightly diagonal push snaps to a pure axis (the robot drives in
an L instead of a line) and the diagonal top speed differs from the straight one. A **radial** deadband works on the
stick vector `s = (x, y)`:

```
m  = |s|                                   (0 to about 1.41 on the corners of a square gate; clamp to 1)
m' = 0                     if m <= d
m' = (m - d) / (1 - d)     otherwise       (rescale so output starts at 0 just past the deadband)
v  = v_max * m'^p * s / |s|                (p = 2 at 6328 and 2910; direction unchanged)
```

Squaring (`p = 2`) gives fine control near center and full speed at the edge; at half stick the robot goes a quarter
speed. 1114 squares only the turn and then multiplies by 0.9, which tames the turn rate without a separate setting.

**FTC mapping.** FTC gamepads read through the Driver Station; drift at rest varies by controller [VERIFY on the
team's pads]. Use a radial deadband of 0.05 to 0.08 [TUNE] on the left stick, rescaled, with `p = 2`; turn squared
times 0.9 [TUNE]. Keep the shaping in one pure function (`StickShaper`) that `BindingsTest` covers, and log raw and
shaped values in practice so a Kinetic plot can show the curve.

### 3.3 Speed modes and buttons that matter

- **Slow mode as a hold, with a light** (1114 divides translation by 1.5 and requests a "slow drive" LED,
  [DriveTeleop L73-L78][1114-tele]). Queen Bee's `TeleOpDriveMixer` already lists a slow mode; make it a hold and
  show it on the LED or rumble once on entry.
- **Turn boost** (4481: normal turn limit is 0.42 of the theoretical maximum; a right-stick click doubles it, but only
  when no shot is requested, [TeleopBindings L101-L110][4481-tb]). A low default turn rate makes aiming and intaking
  easier; the boost is for spinning around to defend or to grab a ball behind. With a turret, Queen Bee's driver
  rarely needs fast chassis turns, so a lower default plus a boost hold fits well [TUNE].
- **Slower turning while intaking** (1114 halves the turn input when the intake runs, [DriveTeleop L68-L71][1114-tele]).
  Good for mecanum pickups, where a fast spin pushes balls away.
- **Pose resets that are hard to hit by accident** (4481: minus or plus alone resets the heading; both held for 0.2 s
  reset the pose to a fixed corner, [TeleopBindings L58-L68][4481-tb]). Queen Bee's View-hold heading reset already
  follows this idea; the corner reset maps to 2910's "known spot" fallback (section 3.4).
- **Target chosen by field zone** (4481 picks hub, depot, or outpost by which zone the turret is in,
  [TeleopBindings L113-L135][4481-tb]; 1678 does the same and freezes it while firing). Queen Bee's `ShotSpotChooser`
  already re-chooses only on events; no change.

### 3.4 Layouts and feedback

- **One driver does everything** at 1678 and 2910. 2910 puts its fallback ladder (no tag needed, a known spot, ignore
  every gate) on **back paddles**, and one paddle does two things at once (snap and "ignore tolerances",
  [RobotContainer L253-L273][2910-rc]), which the code comment admits. Lesson: never bind two effects to one button
  by accident; `BindingsTest` should fail on a duplicate.
- **Modal controls** at 254 (three driver modes change what every button means). With FTC's two gamepads and fewer
  buttons, Queen Bee's three TeleOp modes (AUTO_SCORE, AIM_ASSIST, MANUAL) picked in INIT are the right size; do not
  add live mode switching.
- **Feedback:** 1678 rumbles when the intake has not reached its angle 0.7 s after the button, and refuses auto-climb
  with a 1 s rumble beyond 3.5 m (`source-1678.md` 3). Queen Bee's `AUTO-PLANNER.md` 17.2 already refuses with two
  rumbles and a Driver Station line; add the **jam rumble** (a deadline on "mechanism reached target while held").
  The FTC SDK gamepad has rumble and, on PS4-style pads, a light bar [VERIFY the current `Gamepad` methods].
- **FTC mapping for the ladder:** FTC-legal gamepads have no back paddles in general [VERIFY the allowed gamepad list
  in the current Competition Manual]. Put the fallback ladder on gamepad2's D-pad with holds, as `source-2910.md`
  item 1 suggests.

### 3.5 Ranking (controls)

| Rank | Approach | Why |
|---|---|---|
| 1 | Radial deadband, rescale, square (6328) | Straight diagonals, fine control, no extra modes |
| 2 | Turn squared x 0.9, slower turn while intaking (1114) | Two lines, real benefit on mecanum pickups |
| 3 | Low default turn rate plus a boost hold (4481) | Fits a turret robot that rarely needs fast chassis turns |
| 4 | Slow-mode hold with a light (1114) | Docking and defense; the light avoids "why is it slow?" |
| 5 | Per-axis deadband, linear (1678, 254) | Works, but diagonals suffer |

---

## 4. Heading hold, heading lock, and snap

### 4.1 Heading hold with a latch (254)

254's TeleOp drive ([DriveMaintainingHeadingCommand L85-L107][254-head]):

```
driver is turning  = |turn stick| > 0.05
                     or (the stick was touched within the last 0.25 s and |yaw rate| > 10 deg/s)
if driver is turning:  open-loop turn rate from the stick; clear the held heading
else:                  if no held heading yet, capture the current heading;  heading PID (P = 5.0) holds it
```

Why: without the latch, the hold captures the heading the instant the stick is released and pulls the robot back
against its own coasting turn. Waiting for the turn to slow (or 0.25 s) captures where the robot actually stops.
After an auto-snap, 254 also re-captures the current heading so the robot does not snap back to an old one
(L133-L135).

**FTC mapping.** Mecanum drives drift in heading from roller and weight imbalance, so a heading hold in TeleOp is
worth having. Hold on the Pinpoint heading (not the hub IMU; Pinpoint is the heading source in `LOCALIZATION.md`),
in power units (FTC drive is open-loop power through Pedro's TeleOp drive [VERIFY the Pedro 3 TeleOp call]), with the
254 latch. Start values: stick deadband 0.05, latch at 0.25 s or under 10 deg/s, P in power per radian [TUNE]. Make
it a setting the driver can turn off in INIT; some drivers dislike it.

### 4.2 Snap and lock variants

| Team | Behavior | Target rule | Source |
|---|---|---|---|
| 254 | Face the nearest reef face while holding a game piece; driver keeps x and y | Nearest face from the predicted pose, 5 % hysteresis | [L111-L135][254-head], `source-254.md` 5.5 |
| 254 | Barge lock: face 0 or 180 deg by field half | Changes only when more than 1.0 m from the center line (a dead band) | [L137-L164][254-head] |
| 6328 | Under the tower: face +90 or -90 deg, whichever is nearer | Sign of current heading; PD kP 6, kD 0.05 | [DriveCommands L145-L181][6328-dc-tower] |
| 2910 | Paddle snap to the nearest 90 deg in the right stick's direction | Stick past 0.8 | `source-2910.md` 6.4 |
| 2910 | "Seek": left stick sets the heading; the robot drives only along its intake axis | Stick direction; rotation center 0.20 m back | `source-2910.md` 6.3 |
| 1114 | Bump lock: face the nearest of 20, 160, 200, or 340 deg (a diagonal across the bump), slow drive on | Quadrant of current heading | [DriveLockBump L38-L58][1114-lockbump] |

The pattern: **the target is chosen from a small set by a simple rule with a dead band**, so it never flickers
between two choices. 254's 1 m band and 5 % hysteresis are the two forms.

### 4.3 Aim locks (the chassis aims the shooter)

Every team without a turret aims the chassis, with a different control law:

| Team | Law (omega = commanded turn rate, e = heading error) | Notes |
|---|---|---|
| 1678 | `omega = kP*(profile setpoint - heading) + FF * v_profile * (1 - progress)`, FF 1.0 on epsilon and 0.8 on the other robot; trapezoid about 11 rad/s (11.35 on epsilon, about 11.016 otherwise), 50 rad/s^2; kP 5.0 | Feedforward fades as the profile nears the goal ([DriveConstants L201-L247][1678-lock]) |
| 6328 | `omega = omega_ff + 8.0*e + 0.5*(omega_ff - omega_measured)` | `omega_ff` is the target heading's own rate from the launch calculator ([DriveCommands L215-L226][6328-dc-launch]) |
| 2910 | PID 5.0 / 0 / 0.15 on heading; translation times a scalar | [SwerveSubsystem L401-L428][2910-sw-states] |
| 1114 | Profiled PID 5 / 0.01 / 0.25, I-zone 2.0; X-lock when aimed and still, tolerance 2.75 deg to enter and 3.5 deg to leave | [DriveConstants L16-L45][1114-dcon], `source-peers.md` 3.2f |

**FTC mapping.** Queen Bee aims with the turret, so none of these run on the chassis for shooting. The 6328 form
(feedback plus the target's own rate as feedforward plus a damping term on rate error) is the right law for the
**turret** and matches `source-peers.md` items 1 and 2. On the chassis, Queen Bee uses heading control only for:
TeleOp hold (4.1), wall squaring for the wall sensors (snap to 90 deg; the sensors accept readings within about
10 to 15 deg of square, `LOCALIZATION.md` 9.3), the intake drive (section 5.3), and finishing moves.

### 4.4 Ranking (heading)

| Rank | Approach | Why for Queen Bee |
|---|---|---|
| 1 | 254 latch for TeleOp hold | Fixes mecanum heading drift without fighting the driver |
| 2 | Snap to the nearest 90 deg on a hold (2910) | Squares up for wall-sensor fixes and docking |
| 3 | Intake drive / "seek" (2910) | Tank-like pickups on mecanum, which strafes poorly |
| 4 | Target from a small set with a dead band (254, 6328, 1114) | The general rule for every auto-heading choice |
| 5 | Profile with fading feedforward (1678) | Better for the turret than the chassis on Queen Bee |

---

## 5. Skew compensation, discretizing, and the center of rotation

### 5.1 Skew compensation (2910) and discretize (6328)

When a holonomic robot translates while it spins, the wheel commands are computed for the heading at the start of
the loop but act while the robot keeps turning, so the path bends toward the spin. Two fixes are in the code:

- **2910:** rotate the field-frame command by `k * omega` with `k = -0.03 s` before converting to the robot frame
  ([SwerveSubsystem L65][2910-sw-db]). In words: aim the robot-frame command for the heading the robot will have
  about 30 ms later.
- **6328:** every command goes through WPILib's `ChassisSpeeds.discretize` before the wheel math
  ([Drive.java L166-L170][6328-drive-run]). Discretize treats one loop's motion as a twist (a constant-rate arc) and
  solves for the straight-line speeds that land on the intended pose after one period. For small turns it is close
  to rotating the command by `-omega * dt / 2`.

```
field command V = (Vx, Vy), heading theta, turn rate omega, delay tau
robot-frame command = R(-(theta + omega * tau)) * V          (2910 form; tau about 0.03 s)
discretize, first order: tau = dt / 2                          (6328 form; 10 ms at a 20 ms loop)
uncorrected error angle = omega * tau;  sideways drift per unit distance = sin(omega * tau)
```

Example [calc]: spinning at 3 rad/s with 30 ms of uncorrected delay bends the travel direction by 0.09 rad
(5.2 deg), about 3.5 in of sideways drift per meter of travel.

**FTC mapping.** Queen Bee's field-centric TeleOp has the same delay: loop period (target p50 20 ms, `ARCHITECTURE.md`
budgets) plus motor response. Rotate the field-frame stick vector by `-omega * tau` before the mecanum mix, with
`omega` from Pinpoint and `tau` starting at 0.03 s [TUNE]. Tuning test (practice OpMode): drive a straight line at a
fixed speed while spinning at a fixed rate; measure the angle `phi` between the commanded field direction and
Pinpoint's measured velocity direction; then `tau = phi / omega` (a least-squares fit over the run). Pedro does its
own path following in AUTO, so this applies to TeleOp and to Queen Bee's own `DriveToPose`.

### 5.2 Rotate about the shooter (6328 and 4481)

Both teams move the **center of rotation** to the launcher while aiming:

- **4481** (turret robot): while a shot is requested, the drive's point of rotation is the turret offset, and it goes
  back to the frame center when the request ends ([TeleopBindings L79-L99][4481-tb]).
- **6328** (fixed shooter): the rotation point slides from the launcher to the frame center as the heading error
  grows: `s = clamp((|e| - 15 deg) / (30 deg - 15 deg), 0, 1)`, rotation point = launcher offset times `(1 - s)`
  ([DriveCommands L271-L292][6328-dc-cor]). Small corrections spin about the launcher (it stays put); big turns
  spin about the center (fastest). The launch calculator is always fed the speed of the launcher point, so the lead
  does not jump when the rotation point moves (L311-L329).
- **2910** uses a fixed offset of 0.09 m behind center for all TeleOp driving ([SwerveSubsystem L220][2910-sw-cor]).

**The math (any holonomic drive).** To make point `P` (offset `r = (r_x, r_y)` from the frame center, robot frame)
move at `v_P` while the robot turns at `omega`, command the frame center with

```
v_center = v_P - omega x r = (v_Px + omega * r_y,  v_Py - omega * r_x)
```

then run the normal mecanum inverse kinematics on `(v_center, omega)`.

**FTC mapping.** Queen Bee's turret axis is at (-100, 0) mm and the wheel-pattern center 47.5 mm behind the origin
(`LOCALIZATION.md` 3.3). While auto-fire is armed, rotating about the turret axis means a chassis turn does not
move the turret axis, so the shot solver sees only the driver's translation, and the turret just counter-rotates by
`-omega`. Two costs: the turret must absorb `omega` on top of the bearing change (so cap `omega` while armed; 4481
uses 1 rad/s), and the outer wheels speed up during turns (the existing `AccelCaps` and wheel-power normalization
cover that). Priority B [TUNE on the robot: turn in place with and without it and watch the turret's tracking error].

### 5.3 Intake drive ("seek", 2910)

The left stick sets the heading, and the robot drives only along its intake axis at a speed from the stick length,
with the rotation center moved 0.20 m back (`source-2910.md` 6.3, [SwerveSubsystem L767][2910-sw-seek]). On mecanum
this turns strafing (slow, slippery) into driving forward (fast, grippy), and the intake meets balls straight on.
Queen Bee's intake is the +x end; the heading controller from 4.1 does the turning. Priority B.

---

## 6. Acceleration, speed, and tip limits

### 6.1 What the teams do

| Team | Limit | How | Source |
|---|---|---|---|
| 254 | Align and pathfinding accel 0.8 of max, sideways 0.4; with the elevator above 1.0 m, 0.45 forward and 0.35 sideways; join path 0.6 speed, 0.3 accel | Per-leg `PathConstraints` | `source-254.md` 5.2, 7.2 |
| 6328 | Trajectories limited by wheel torque (4 N m) and wheel friction (1.5); TeleOp has **no** acceleration limit, only `discretize` and wheel-speed desaturation | Choreo constraints; [Drive L166-L182][6328-drive-run], [DriveConstants][6328-dcon] |
| 4481 | Speed **limits** per mode (5.8 m/s normal, 3 m/s and 3 rad/s when passing to a feed zone [inferred from the target setters], 1.7 m/s and 1 rad/s when shooting at the hub), each slewed at 5 m/s per second (turn: 10 rad/s per second) | `SpeedManager` with two slew limiters ([SpeedManager][4481-sm], [constants L27-L40][4481-sdc]) |
| 1678 | 12 m/s^2 (16 in a fast mode) for profiled moves; TeleOp open-loop voltage, no slew | [DriveConstants L49-L60][1678-dc] |
| 2910 | Translation scalar 0.3 while passing; runtime stator current limit state | [SwerveSubsystem L415-L428, L545][2910-sw-states] |
| 3476 | Tip monitor in sim only (zero-moment point) | `source-peers.md` 2.3 |

Note how 4481's slewed limit works: the cap moves toward its target at most 5 m/s per second, and the stick command
is clamped to the cap, so when shooting starts at full speed the robot slows at no more than 5 m/s^2. The limit is a
gentle brake, not a step. How 4481's drive applies the cap (clamp versus scale) is in its library, not read
[UNVERIFIED].

### 6.2 The tip math: a box, not a circle

A robot standing on its wheels tips when the acceleration shifts the support force past a wheel line. For a robot
whose wheel contacts form a rectangle, with the center of gravity (CG) at height `h` and horizontal distances
`b_front`, `b_rear`, `b_left`, `b_right` from the CG to each wheel contact line:

```
tips forward when braking or reversing:  |a_x| > g * b_front / h     (for decelerating while moving forward)
tips backward when accelerating forward:  a_x  > g * b_rear  / h
tips over the right wheels when accelerating left:   a_y > g * b_right / h
tips over the left wheels when accelerating right:  -a_y > g * b_left  / h
```

Sign note: robot frame with +x forward and +y left (`LOCALIZATION.md`). The inertial load shifts **away** from the
direction of acceleration, so accelerating forward loads the rear wheel line and accelerating left (`a_y > 0`) loads
the right wheel line. Add a JUnit known-answer case with an off-center CG (for example `b_left` = 0.10 m,
`b_right` = 0.20 m, `h` = 0.25 m: the left-acceleration cap is `g·0.20/0.25` = 7.8 m/s^2 and the right-acceleration
cap is `g·0.10/0.25` = 3.9 m/s^2) so a swapped side fails the build [calc].

Each direction has its own limit, and the safe set is a **box in the robot frame** (with different sides if the CG
is not centered), not one number. A single cap must be set by the worst side, which wastes the others. 254's
"sideways 0.4, forward 0.8" and "tall: 0.45 forward, 0.35 sideways" are hand-tuned versions of this box. A
traction limit `|a| <= mu_eff * g` sits on top of it; for mecanum, strafing traction is lower than forward [est;
measure it].

Example [est, illustration only]: CG 5 in up and 6.5 in from the side wheel line gives `g * 6.5 / 5 = 1.3 g` (traction
limits first); lifting the turret module 150 mm (5.9 in) raises the CG to maybe 8 to 9 in and halves the limit. The
real numbers come from CAD mass properties and the measured wheel contacts.

### 6.3 Shot-driven speed limits (governors)

| Team | Rule | Effect |
|---|---|---|
| 6328 | Law-of-sines cap: bearing to the hub may swing at most `alpha = 0.4 rad/s * T` per flight time `T` ([DriveCommands L236-L269][6328-dc-cap]) | Example [calc], 3 m, T 1.1 s: driving across the hub, 1.28 m/s; straight at it, 2.73 m/s; straight away, no cap |
| 4481 | Flat 1.7 m/s and 1 rad/s while a shot is requested, slewed | Simple, predictable |
| 2910 | Feed only below 0.15 m/s; translation x 0.3 when passing | Effectively shoot while still |
| 1678 | Fire gate requires speed at most 1.0 m/s for hub shots | A gate, not a governor |

**FTC mapping, direction-aware for a turret [idea].** A turret robot pays for **tangential** motion (the bearing
changes, so the turret must track and the lead grows sideways) differently from **radial** motion (the range changes,
so wheel speed and hood must follow). The turret's tracking demand is

```
bearing rate  beta_dot = v_t / d                  (v_t = speed across the line of sight, d = range)
turret rate   = beta_dot - omega                  (relative to the chassis)
keep |v_t| <= d * (Omega_T - |omega|)             (Omega_T = turret tracking budget)
```

Example [calc]: with a tracking budget of 2 rad/s [est] and no chassis turn, the turret limits tangential speed only
inside about 24 in (48 in/s) of the HIVE; farther out the shot solver's accuracy is the real limit. So Queen Bee's
governor should (1) cap tangential and radial speed separately, (2) set both caps from **logged hit rates binned by
radial and tangential speed** (4414 also treats radial speed in its shot map and tangential speed with the turret,
`source-4414-falcon.md` 4.3), starting from `ARCHITECTURE.md` 9.4's 0.5 m/s and 60 deg/s, and (3) slew the cap like
4481.

### 6.4 Ranking (limits)

| Rank | Approach | Why |
|---|---|---|
| 1 | One limit manager: lowest of named requests, slewed (4481) | Every assist, shot, lift band, and wall check asks for a limit; one place applies it and logs why |
| 2 | Per-axis, asymmetric tip box in the robot frame (physics; 254 by hand) | Uses the robot's real stability instead of the worst side |
| 3 | Direction-aware shot governor [idea from 6328 + 4414] | Matches what a turret actually pays for |
| 4 | Per-leg path constraints below the caps (254) | Pedro never fights the TeleOp-style caps |
| 5 | Flat shot speed cap (4481) | Good first version before hit-rate data exists |

---

## 7. Auto-align and drive-to-pose

### 7.1 The controllers compared

| Team | Translation law | Heading | Done when | Source |
|---|---|---|---|---|
| 254 | Trapezoid on distance `d` (3.6 m/s, 10 m/s^2 times a factor), seeded with current approach speed; `v = v_profile * s + 5.0 * d`, `s = clamp(d / 0.1 m, 0, 1)` | Profiled, P 5.0, 8.2 rad/s, 20 rad/s^2 | 4 cm and 2 deg | `source-254.md` 5.1 |
| 6328 | Trapezoid on distance (4 m/s, 4 m/s^2), seeded with projected speed; kP 1.8; feedforward fades from 5 cm to 1 cm | Profiled PD kP 5, kD 0.5, plus goal-rate feedforward | 1 cm and 1 deg | `source-peers.md` 3.3a |
| 1678 | Vector PID on the error length: `v = e_hat * PID(|e|)` (3.5, 0.1, 0.2, I-zone 0.1 m); off inside 0.5 in | Separate PID | Inside 4 cm and 0.8 deg **for 40 ms** | `source-1678.md` 6.1, 6.2 |
| 2910 | `v = min(|PID(d)| + f, v_max)`, kP 3.0 auto / 3.6 TeleOp, kD 0.1; friction floor `f = 0.02 * v_max` beyond 0.5 in | PID 5 / 0 / 0.15, capped 5 rad/s | Per-point radius (huge for pass-through points, 6 in at the end) | [SwerveSubsystem L432-L470][2910-sw-dtp] |
| 1114 | Profiled PID 4 / 0 / 0, tolerance 0.05 m | Profiled PID 5 / 0.01 / 0.25 | 0.05 m and 2.75 deg | [DriveConstants L16-L45][1114-dcon] |

**Shared pieces, and why each matters.**

1. **One controller on distance, not two on x and y.** The robot drives straight at the goal; separate x and y
   controllers finish one axis first and drive an L.
2. **Seed the profile with the current speed toward the goal** (`v0 = max(0, v . u_hat)`), so calling the move while
   already driving does not brake to zero first.
3. **Fade the feedforward near the goal** so the profile cannot push past it; feedback alone finishes the last
   centimeters.
4. **A friction floor** (2910) so the last inch does not stall where `kP * d` is below what it takes to move. Mecanum
   rollers need more than swerve [est]; measure the minimum power that moves the robot.
5. **"In tolerance for a time"** (1678's 40 ms) so a pass through the tolerance zone is not "done".
6. **Guard the division** `e / |e|` at zero error (`source-1678.md` 6.2).

### 7.2 Approach shape: stitch, join, and hold-until-ready (254)

254's align ([PathfindingAutoAlignCommand][254-pfalign], `source-254.md` 5.2): pathfind to a **stitch point** 1.0 m
outside the target (1.5 m in auto), then a short straight **join path** in. Mechanism staging starts when the
remaining distance equals `0.7 * v_max * t_stage`, and until the ready gate passes, the join leg is capped at
0.001 m/s (the robot waits outside). 1678 does the same with a "safety pose" before the climb pose, and holds the
drive until the mechanism reports done (a two-flag handshake).

**FTC mapping.** Queen Bee's finishing moves (`AUTO-PLANNER.md` 10.3) already use an approach angle and a straight-in
radius. Add: (a) the stitch distance as a per-target constant (FTC field is 3.6 m wide, so 12 to 18 in [est]);
(b) start flywheel spin-up and lift moves by **time to arrival** (`remaining distance / current speed <= t_stage`);
(c) hold at the stitch with Pedro's hold-point until the mechanism is ready, then go [VERIFY the Pedro 3 hold API];
(d) the handshake for dock plus shovel: `DriveToPose` keeps holding until `ShovelMachine` reports done.

### 7.3 Recommended Queen Bee `DriveToPose` (merging the five)

```
inputs : goal pose (x, y, theta), approach direction, stitch distance L, limits from SpeedBudget, tolerances
phase 1: if farther than L from the goal along the approach line, go to the stitch point (Pedro join or this law)
phase 2: straight in along the approach line:
         d     = |goal - pose|;  u_hat = (goal - pose) / d   (skip if d < 0.05 in)
         profile on d with v_max, a_max = current AccelCaps along u_hat, seeded v0 = max(0, v_meas . u_hat)
         s     = clamp((d - 0.4 in) / (2.0 in - 0.4 in), 0, 1)          (6328's 5 cm and 1 cm, scaled)
         v_cmd = (v_profile * s + kP * d + f * [d > 0.5 in]) * u_hat     (f from the breakaway test)
         omega = heading PD toward theta (profiled), plus goal-rate feedforward if the goal moves
         command through skew compensation (5.1) and AccelCaps
done   : |d| < tol and |theta error| < tol_theta for 60 ms (3 loops at 20 ms) [TUNE];
         or time-out (fault STALLED or TIMEOUT, as the StarterBot ParkAssist already reports)
```

Start values [TUNE]: park 1.5 in and 4 deg (already in `AUTO-PLANNER.md` 17.3); shot spots 2 in and 5 deg (the turret
absorbs heading); dock final segment from `DockController` at 0.2 to 0.25 m/s.

### 7.4 Ranking (auto-align)

| Rank | Approach | Why |
|---|---|---|
| 1 | Distance profile, seeded, fading feedforward, settle window (254 + 6328 + 1678) | Straight, smooth, no overshoot, honest "done" |
| 2 | Stitch point plus straight join, hold-until-ready (254) | Contact moves stay square; mechanism never rushes |
| 3 | Time-to-arrival staging (254) | Saves the spin-up time on every approach |
| 4 | P-on-distance with friction floor (2910) | Simplest; good for pass-through waypoints |
| 5 | Separate x and y PIDs (common, not used by these teams) | Drives an L; avoid |

---

## 8. How the driver and the robot share control

### 8.1 What the code shows

| Pattern | Teams | What the driver keeps |
|---|---|---|
| **Axis ownership:** robot owns rotation, driver owns translation | 1678 (shoot trigger), 6328 (launching), 2910 (rotation lock), 1114 (aim), 254 (snap to reef face) | Full translation, sometimes scaled |
| **Speed governor** on the driver's translation | 4481, 6328, 2910 | Direction and relative speed; magnitude capped |
| **Held takeover:** the robot drives while the button is held | 254 (align buttons), 2910 (drive-to-point), 1678 (climb) | Release to stop |
| **Driver picks the target, robot drives** | 254 (left or right branch), 2910 (known spots on the D-pad) | The choice |
| Continuous weighted blend of stick and assist | None found in the code read | |

No team blends the driver's stick with an assist output by a weight. The reason is clear from the cases: a blend
makes the robot do something neither the driver nor the controller asked for, and it is hard to tune or explain.
Splitting by **axis** (who owns x, y, and turn) and by **magnitude** (who sets the cap) keeps each owner fully in
charge of what it owns.

### 8.2 FTC mapping for Queen Bee

Queen Bee's turret already takes aiming off the chassis, so in AUTO_SCORE the driver owns all three chassis axes and
the robot only adds the speed governor. The assists (RT drive to a spot, LT FLOWER, D-pad park) are held takeovers
with the existing hard-push escape. Two additions:

1. **Show who owns each axis.** One topic `Drive/Owner` (DRIVER, ASSIST, HOLD, AUTO per axis) and one
   `Drive/LimitReason` (for example SHOT_ARMED, LIFT_UP, WALL_NEAR, SLOW_HOLD), so a driver complaint ("it felt
   slow") is answered by the log.
2. **A rail assist for the final dock [idea, priority C]:** while LT is held after the pre-dock pose, the driver's
   stick sets only the speed along the approach line; the robot owns cross-track and heading (254's path-frame
   split, `source-254.md` 8.1, applied to TeleOp). This is axis ownership in the path frame, not a blend, and only
   worth building if drivers want manual control of the final push.

---

## 9. On-the-fly paths

### 9.1 What the teams do

| Team | Method | Detail worth knowing |
|---|---|---|
| 254 | AD* on a 0.2 m grid, three keep-out maps (auto, TeleOp, backing away), 120-path cache, DP shortcut, replan from the pose 30 ms ahead, no new paths within 0.5 m of the goal | `source-254.md` 8.2, 8.3 |
| 2910 | No planner: chains of drive-to-point with pass-through radii 3.5, 2.5, 2.0, 1.0, 0.5 m | `source-2910.md` 7.1 |
| 6328 | Drive-to-pose legs that end when the robot **crosses a field line**; an optimizer picks the intake path | [AutoCommands L476-L578, L1119][6328-ac-cycle] |
| 1678 | Choreo trajectories plus `PIDToPose` finishes | `source-1678.md` 6.1 |
| 4414 | Drive-to-point goals inside state machines (tolerances, heading rule, speed scale) | `source-4414-site.md` 5.2 [from posts] |
| FalconLibrary | Visibility-style nodes, Dijkstra, then a spline that is never re-checked for collisions | `source-4414-falcon.md` 3.3 |

### 9.2 Line-crossing triggers (6328)

6328's autos end legs on **where the robot is**, not on time: `xCrossed(x, towardCenter)` is true once the estimated
pose is past a vertical field line in the given direction (mirrored for red), and the lines are offset by the
robot's half-length so "crossed" means the whole robot is over ([AutoCommands L1119-L1135][6328-ac-x]). A
drive-to-pose toward a far point runs `.until(crossed)`, so the next step starts the moment the robot clears the
obstacle, without stopping at a point. This is the same idea as 2910's pass-through radius, but for a line.

**FTC mapping.** Add a `Crossed(line, direction, margin)` condition to Queen Bee's task trees (and, generically, to
Kinetic's command conditions): for example "the whole robot is past the center line band" or "the rear is clear of
the FLOWER". Margins come from the footprint (452 mm square, so 226 mm) plus a safety band [TUNE].

### 9.3 Ranking (on-the-fly paths) and where Queen Bee stands

| Rank | Approach | Fit for Queen Bee |
|---|---|---|
| 1 | Prebuilt legs plus live joins, finishing with drive-to-pose (254's cache idea, Queen Bee's leg library) | Already the plan (`AUTO-PLANNER.md` 10); no planner call in a match |
| 2 | Spatial triggers: line crossings and pass-through radii (6328, 2910) | Add as conditions; cheap and robust |
| 3 | Live replanning with "freeze within the last stretch" (254) | Only if in-match pathfinding is added later; keep the 0.5 m (about 20 in) freeze rule |
| 4 | Grid AD* on the robot (254) | Too heavy and allocating for the Control Hub; already rejected |
| 5 | Spline smoothing without a re-check (FalconLibrary) | A bug pattern: always re-check the smoothed path (`KineticCollision` does) |

---

## 10. Collisions, blocking, and defense

### 10.1 Detecting a blocked path

1678's detector (`source-1678.md` 6.3): blocked when the measured speed is at most 0.45 of the trajectory's planned
speed at the current time, for 150 ms, only in the middle of the field and more than 1.0 m from the path's end;
recovery backs off at 3 m/s for 0.4 s, then drives to the path's end pose. 254 and 2910 end every path on "time up
and close enough" (254: within 0.2 m, else 0.25 s grace) or "close enough or time up" (2910: 0.2 m), so a blocked
path never hangs the auto.

```
ratio = |v_measured| / max(|v_planned|, v_floor)
blocked = ratio <= 0.45 for 150 ms
          and |v_planned| > v_floor                 (do not judge while the plan itself is slow)
          and time since path start > t_accel      (do not judge the first acceleration)
          and distance to path end > d_end          (do not judge the final slowdown)
```

**FTC mapping.** `AUTO-PLANNER.md` 10.4 and 11 already mark an edge blocked on a stall of about 0.3 s and yield.
Use 1678's ratio as the stall test, with Pedro's target velocity at the current progress against Pinpoint's speed
[VERIFY how Pedro 3 exposes the target velocity], `v_floor` 8 in/s, `t_accel` 0.3 s, `d_end` 12 in [all TUNE]. Keep
the "fake a crash" switch for the desktop sim and practice. Let the planner, not a fixed back-off, decide what
happens next. Do **not** inflate the pose filter on every block: Pinpoint's dead-wheel pods are unpowered, so
drive-wheel slip from a hit does not corrupt odometry (`LOCALIZATION.md` 6.2; `topic-estimation.md` 9.2 assigns "no
localization change" to a blocked path). Call `OffsetFilter.inflate(BUMP)` only when the Pinpoint `BUMP` or tilt
detector fires (a pod skip or lift).

### 10.2 Being pushed [idea]

None of the public code flags "being pushed" in TeleOp. With Pinpoint it is cheap: commanded chassis speed near zero
(or opposite) but measured speed above a threshold for a short time.

```
pushed = |v_measured - v_commanded_expected| > 6 in/s for 0.2 s   while |v_commanded| < 4 in/s   [TUNE]
```

Uses: refuse shots for a moment and log it for the drive team. The reason is **shot dynamics**, not pose slip: a
shove accelerates the robot and disturbs the turret, so the release point and the turret aim move in ways the solver
did not predict (add a `PUSHED` fire reason or fold it into `ACCEL_TOO_HIGH`). Pinpoint's unpowered pods keep counting
true motion while the robot is shoved, so being pushed is not a localization event and does not inflate the filter
(`topic-estimation.md` 9.2); inflate only on a Pinpoint `BUMP` or tilt. 3476's skid detector (`source-peers.md` 3.1g)
is the wheel-level version, but it needs drive encoders, and Queen Bee's are not wired (`PORT-MAP.md` Robot Check rows
3.1 to 3.4; the `frontLeft` encoder port carries the turret Through Bore). So use Pinpoint against the drive command,
as above; wiring the drive encoders is only an optional item [VERIFY with the user].

### 10.3 Resisting defense

| Team | Lock | When |
|---|---|---|
| 2910 | X-lock (wheels in an X) | Driver override state ([SuperStructure L528-L542][2910-ss-lock]) |
| 6328 | O-lock (wheels tangent to a circle) | Automatically while launching, when commanded speed is under 0.1 m/s and 0.15 rad/s ([DriveCommands L294-L309][6328-dc-olock], [Drive L227-L234][6328-drive-lock]) |
| 1114 | X-lock with tolerance hysteresis | When aimed (2.75 deg) and still; unlock past 3.5 deg ([DriveConstants L20-L21][1114-dcon]) |

**FTC mapping.** Mecanum wheels cannot form an X. The options, best first: (1) **active hold** with Pedro's hold-point
on the Pinpoint pose while stationary-firing, entered with hysteresis like 1114's (enter when the driver's stick is
idle and the robot is slower than 2 in/s, leave on any stick input), and time-capped so a long shove does not cook
motors [TUNE]; (2) brake zero-power behavior (passive, free). Pushing back is a game-rule question: Queen Bee's
existing "never push for more than 0.5 s" rule (pin rules) stands, and holding a spot should be checked against the
current manual's contact rules [VERIFY].

### 10.4 Ranking (collisions and defense)

| Rank | Approach | Why |
|---|---|---|
| 1 | End every path on "pose or time" (254, 2910) | No hang, ever; costs nothing |
| 2 | Ratio-based blocked detector, planner decides (1678 adapted) | Catches partner collisions in AUTO early |
| 3 | Pushed flag feeding the fire gate and filter [idea] | Protects shot accuracy under defense |
| 4 | Active hold when stationary-firing, with hysteresis (6328, 1114 adapted) | The mecanum stand-in for a wheel lock |
| 5 | Fixed back-off recovery (1678) | Too blunt for a planner that knows the field |

---

## 11. Autos that adapt during the match

### 11.1 What the teams do

| Team | Structure | Adaptive behavior |
|---|---|---|
| 254 | A typed scoring string run by an interpreter, one step at a time | Lost-piece retry after 1.5 s; jump to the end task at 12 s; nearest-first floor pickups; rebuild and warm up while disabled (`source-254.md` 7) |
| 6328 | Chooser answers (start, first sweep, second sweep, return choice) build a sequence; an intake optimizer picks the sweep path | A **repeating cycle**: rush through the nearer bump until a line is crossed, sweep for a fixed time, return to the **closest** launch pose (or the chosen one), fire once within 0.25 m, repeat until AUTO ends ([AutoCommands L476-L578][6328-ac-cycle]); a start delay option ([AutoBuilder L120-L220][6328-ab-semple]) |
| 1678 | Choreo paths with event markers | Collision detection and recovery; bump crossing ends on pitch events; mirrored autos (`source-1678.md` 6) |
| 2910 | Fixed chains of drive-to-point | Prebuilt for both alliances while disabled; little live adaptation (`source-2910.md` 7) |
| 4414 | Deterministic state machines of drive-to-point goals | One partner-safe auto every match, chosen for shooting time and end pose (`source-4414-site.md` 5.3) |

### 11.2 Ranking, and what Queen Bee should take

| Rank | Approach | Queen Bee status |
|---|---|---|
| 1 | Utility planner with re-plan triggers (Queen Bee's own `AUTO-PLANNER.md`) | Ahead of every public FRC auto read |
| 2 | Interpreter with retry and time cut (254) | Queen Bee's recovery rows cover retries; confirm a **fixed-time jump to PARK** exists besides `ParkGuard`'s computed deadline [check `AUTO-PLANNER.md` 12] |
| 3 | Repeating cycle with spatial triggers and closest-spot return (6328) | Borrow the **line-crossing conditions** and make "return to the closest shot spot, fire, repeat until the guard" the body of `PlannerFallback` when the worker is late |
| 4 | One robust partner-safe default (4414) | Already a recommendation in `source-4414-site.md`; Mode 2's routes are the default |
| 5 | Start delay as an INIT option (6328) | Cheap partner-compatibility knob for Mode 2 routes [idea for `AutoSelector`] |
| 6 | Static chains (2910) | Below Queen Bee's design |

---

## 12. Generic features Kinetic could offer (any FTC team)

All are generic (no BIOBUZZ terms). Dashboard parts are practice-only under R704; the pure-Java helpers are robot code
and fine in matches. Check each against Kinetic's current API before filing (it already has a holonomic controller,
a pathfinder, Drive Tuning, controller labels, and a gamepad monitor; `notes-kinetic.md`) [VERIFY against
INTEGRATION.md].

| # | Feature | From | What it does |
|---|---|---|---|
| K-D1 | **`DriveAssist` helper** (pure Java, any holonomic drive) | 6328, 1114, 4481, 2910, 254 | Radial deadband and curve, field-centric with alliance flip, skew compensation with a `tau` knob, center-of-rotation offset, heading hold with the 254 latch, snap to a set of angles with a dead band, slow and boost holds. Outputs `(vx, vy, omega)` or mecanum wheel powers |
| K-D2 | **Speed limit manager** | 4481 | Any code calls `requestLimit(reason, v, omega)`; the manager applies the lowest, slews it, and publishes the reason; robot-frame per-axis acceleration caps with asymmetric sides |
| K-D3 | **Drive-to-pose with the shared recipe** | 254, 6328, 1678, 2910 | Distance profile seeded with approach speed, feedforward fade, friction floor, settle window, approach line with a stitch point, pass-through radius mode, "pose or time" ending |
| K-D4 | **Spatial conditions for commands** | 6328, 2910 | `crossed(line, direction, margin)`, `within(pose, tol)`, `insideZone(polygon)`, mirrored by alliance |
| K-D5 | **Path-blocked event** | 1678 | Ratio test on any follower's target speed versus measured speed; an event on the field view; a fake-crash button in practice |
| K-D6 | **Drive input page** | 1678 (stick logging), 254 | Live raw stick, deadband circle, shaped output curve, per-axis owner lamp (DRIVER, ASSIST, HOLD, AUTO), and the active limit reason |
| K-D7 | **Skew `tau` auto-tune** | 2910 (idea), physics | Practice OpMode: translate while spinning, fit `tau = phi / omega` by least squares, write the value back |
| K-D8 | **Tip box from CAD** | physics, 254 | From the robot's mass properties and wheel contacts, compute `g * b / h` per side for each mechanism pose and suggest acceleration caps [VERIFY that Kinetic's CAD import has a CG] |

These overlap with suggestions already in other notes (along- and cross-track error on the path view, near-start-pose
lamp, collision events on the field view); those are not repeated here.

---

## 13. Recommendations for Queen Bee, ranked

Priority A = do in the first TeleOp drive milestone; B = after A works on the robot; C = only if testing asks for it.

| # | What | From | Where it lands | Priority |
|---|---|---|---|---|
| 1 | `SpeedBudget`: lowest of named limit requests (shot armed, lift band, slow hold, wall near, assist), slewed up and down, applied to the shaped stick vector; topics `Drive/LimitReason` and `Drive/Owner` | 4481, 6328, 2910 | `drive/TeleOpDriveMixer`, `ARCHITECTURE.md` 8 | A |
| 2 | `AccelCaps` as a robot-frame box: front, rear, left, right limits per lift band, from CAD CG and wheel contacts, then a traction cap; Pedro leg limits set just under them | physics, 254 | `drive/AccelCaps`, leg build constraints | A |
| 3 | `DriveToPose` per section 7.3 (distance profile, seed, fade, friction floor, settle window, guard, timeout) | 254, 6328, 1678, 2910 | `drive/DriveToPose` | A |
| 4 | Every Pedro follow ends on "pose reached or time up"; `PATH_BLOCKED` by the speed ratio with start and end exclusions | 254, 2910, 1678 | `PedroBridge`, `AUTO-PLANNER.md` 10.4 and 11 | A |
| 5 | Stick shaping: radial deadband, rescale, square; turn squared x 0.9; turn halved while intaking | 6328, 1114 | `StickShaper`, `BindingsTest` | A |
| 6 | Skew compensation `tau` with the spin-and-translate test | 2910, 6328 | `TeleOpDriveMixer`, `DriveToPose`; FieldLab test | A |
| 7 | Heading hold with the 254 latch on Pinpoint heading (INIT on/off setting) | 254 | `TeleOpDriveMixer` | B |
| 8 | Snap to the nearest 90 deg on a hold (wall squaring) | 2910, 6328 | `Bindings`, `TeleOpDriveMixer` | B |
| 9 | Direction-aware shot governor from hit rates binned by radial and tangential speed; start flat (4481 style) until data exists | 6328, 4481, 4414 | `SpeedBudget`, shot logs, `ARCHITECTURE.md` 9.4 | B |
| 10 | Rotate about the turret axis while auto-fire is armed, with a turn-rate cap | 4481, 6328 | `TeleOpDriveMixer`, `MecanumMath` | B |
| 11 | Stitch point, time-to-arrival staging, hold-until-ready, drive/mechanism handshake | 254, 1678 | `DriveToPose`, `DockController`, assists | B |
| 12 | Intake drive ("seek") hold | 2910 | `TeleOpDriveMixer`, `Bindings` | B |
| 13 | `Crossed(line, direction, margin)` and closest-spot return in task trees and `PlannerFallback` | 6328 | `auto/exec`, `AUTO-PLANNER.md` 8.7 and 13 | B |
| 14 | Jam rumble and turn-boost hold; slow mode as a hold with a light | 1678, 4481, 1114 | `Bindings`, `LedIO` | B |
| 15 | Pushed flag (fire reason from shot dynamics; no filter inflate) | [idea], 3476 | `RobotState`, fire gate | C |
| 16 | Active hold while stationary-firing, with hysteresis and a time cap | 6328, 1114 adapted | `PedroBridge` | C |
| 17 | Rail assist for the final dock | 254 path-frame split [idea] | `DockController` | C |
| 18 | Start delay option for Mode 2 routes | 6328 | `AutoSelector` | C |

**Do not copy:** 2910's double-bound paddle; 254's and 1678's per-axis deadband; tilt checks that pass when the
reading is missing (6328's check returns true when no 3D rotation is available, [DriveCommands L183-L196][6328-dc-tilt],
the same fail-open weakness noted for 1678; Queen Bee's tilt gate must fail closed); fixed back-off recoveries.

---

## 14. Open items

1. **Pedro 3 APIs** [VERIFY]: the TeleOp drive call and whether it takes field-centric input; hold-point; how to read
   the target velocity at the current progress (for the blocked ratio); whether a center-of-rotation offset can be
   passed or must be done before the call.
2. **FTC SDK gamepad** [VERIFY]: rumble and light-bar methods on the team's controllers; the allowed gamepad list.
3. **CAD numbers** [MEASURE]: CG height and position for lift down and lift up; wheel contact rectangle; then the
   tip box.
4. **Robot tests** [MEASURE]: minimum power that moves the robot forward and sideways (friction floor); strafe versus
   forward acceleration; skew `tau`; turret tracking budget `Omega_T`.
5. **4481's limit application** (clamp versus scale) is in its library drive, not read [UNVERIFIED].
6. **Rules** [VERIFY]: whether holding position against a push is ever penalized under the current contact rules.
7. **Kinetic overlap** [VERIFY against INTEGRATION.md]: which of K-D1 to K-D8 already exist in some form
   (`KineticDrive`, `KineticHolonomicController`).

---

## Sources

Source notes in this folder: `source-1678.md`, `source-254.md`, `source-2910.md`, `source-4414-site.md`,
`source-4414-falcon.md`, `source-peers.md`. Design notes: `../../design/ARCHITECTURE.md`, `AUTO-PLANNER.md`,
`LOCALIZATION.md`, `notes-practice-autos.md`, `notes-user-frc.md`.

Repos: <https://github.com/Team254/FRC-2025-Public>, <https://github.com/Mechanical-Advantage/RobotCode2026Public>,
<https://github.com/FRCTeam2910/2026CompetitionRobot-Public>, <https://github.com/frc1678/C2026-Public>,
<https://github.com/Simbotics/2026-Simbot-Tim>, <https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public>,
<https://2026.team4414.com/>, <https://github.com/Team4414/FalconDashboard>.

[254-head]: https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/DriveMaintainingHeadingCommand.java#L59-L164
[254-pfalign]: https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java
[6328-dc]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java
[6328-dc-shape]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java#L85-L115
[6328-dc-tower]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java#L145-L181
[6328-dc-tilt]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java#L183-L196
[6328-dc-launch]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java#L210-L226
[6328-dc-cap]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java#L236-L269
[6328-dc-cor]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java#L271-L329
[6328-dc-olock]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java#L294-L309
[6328-drive]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/drive/Drive.java
[6328-drive-run]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/drive/Drive.java#L166-L182
[6328-drive-lock]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/drive/Drive.java#L213-L234
[6328-dcon]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/drive/DriveConstants.java#L20-L34
[6328-ab]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoBuilder.java
[6328-ab-semple]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoBuilder.java#L120-L220
[6328-ac]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoCommands.java
[6328-ac-cycle]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoCommands.java#L476-L578
[6328-ac-x]: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/commands/auto/AutoCommands.java#L1119-L1135
[1678-dc]: https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/DriveConstants.java#L49-L60
[1678-db]: https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/DriveConstants.java#L160-L191
[1678-lock]: https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/DriveConstants.java#L201-L257
[2910-sw]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java
[2910-sw-db]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L56-L65
[2910-sw-cor]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L220
[2910-sw-states]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L401-L431
[2910-sw-dtp]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L432-L470
[2910-sw-seek]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L767
[2910-rc]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java#L225-L298
[2910-ss]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java
[2910-ss-lock]: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java#L528-L542
[1114-tele]: https://github.com/Simbotics/2026-Simbot-Tim/blob/b02f50832cc0ca7694798f61d41cf230edfd62b8/src/main/java/frc/robot/commands/drive/DriveTeleop.java#L53-L102
[1114-bump]: https://github.com/Simbotics/2026-Simbot-Tim/blob/b02f50832cc0ca7694798f61d41cf230edfd62b8/src/main/java/frc/robot/commands/drive/DriveOverBump.java#L65-L119
[1114-lockbump]: https://github.com/Simbotics/2026-Simbot-Tim/blob/b02f50832cc0ca7694798f61d41cf230edfd62b8/src/main/java/frc/robot/commands/drive/DriveLockBump.java#L38-L58
[1114-dcon]: https://github.com/Simbotics/2026-Simbot-Tim/blob/b02f50832cc0ca7694798f61d41cf230edfd62b8/src/main/java/frc/robot/subsystems/drive/DriveConstants.java#L16-L45
[4481-sm]: https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/robot/src/main/java/frc/robot/util/SpeedManager.java
[4481-tb]: https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/robot/src/main/java/frc/robot/commands/bindings/TeleopBindings.java#L57-L136
[4481-sdc]: https://github.com/FRC-4481-Team-Rembrandts/2026-robot-public/blob/e00d344b705b5e272229ba6ca5b6de26d93337af/robot/src/main/java/frc/robot/constants/SwerveDriveConstants.java#L27-L40
