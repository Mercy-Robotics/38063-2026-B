# Shot measurement procedures (M4)

What the team measures so the shot model matches Queen Bee, our balls, and our full practice field: the balls (P1,
P2), their flight (P3, P5), Queen Bee's shooter (P3 part 1, P4, P4b, P4c, P6), shots on our real HIVE (P7) and on the
move (P8), the FLOWER lob bench gate (F2), and the field items the shot reads. Each procedure says what to measure, with
what, how, how to check it, when it passes, the data sheet, and where the numbers go today.

These are the procedures of SHOT-PHYSICS.md appendices A to D and sections 7, 10.3, 15, and 17, rewritten for our full
field and the current hardware (M4-PLAN.md 6.1). The design files stay the reference for the physics; this file is the
one the team runs from. The gate checklists of TEST-PLAN.md 11 (S1 to S3, F2) point here for their steps.

**Public repo.** This file, the data sheets you copy from it, and everything entered in the repo hold no person names,
no emails, no local paths, and no number taken from the official field CAD or from anything measured in it. Cite the
game manual (Competition Manual TU13, section numbers below) or our own measurement. Write who measured on the paper
sheet, never in the repo.

## 1. Order of work

| Stage | When and where | Procedures | Sets |
|---|---|---|---|
| C0 | Now, at a table, no robot | P1 ball mass and size; P2 squish and bounce (tile, CELL cup, FLOWER ring, plates); the field items of section 9 | Ball mass, size, spreads, squish, restitution and friction; the CELL and FLOWER field keys |
| C1 | Before Queen Bee shoots, optional | P3 part 2 (flight video) with any launcher, the StarterBot included (decision S1); P5 tall drop | Cd and clScale per piece |
| C2 | Queen Bee's shooter on blocks or a bench stand | In 4414's bring-up order (section 5): P4 spin-up and spin-down, P3 part 1 with P6 and P4c from the same videos, then the fit in order (dAlpha, then eta0, then the rest), then P4b | Flywheel inertia, timing, dAlpha, eta0 to eta4, spinEta, the observer's error |
| C3 | Our full field, our real HIVE, robot still | P7 make maps | Model sigmas, trims, aim height and long bias, the P(make) check |
| C4 | Our full field, moving | P8 ladder | The shoot-on-the-move limits |
| F2 | A real FLOWER on field tiles, docked, endgame setup | The lob bench gate (section 8) | `LOB_BENCH_PASSED` |

AUTO_SCORE and AUTO firing stay refused (`UNCALIBRATED`) until stage C2 is written down (SHOT-PHYSICS.md 12.3; M4 keeps
the stage in `QbTuning.Shot.CAL_STAGE`, G2). AIM_ASSIST and MANUAL shoot from the first practice. The lob stays refused
until the FLOWER ring depth is measured (section 9.2) and F2 has passed (G8).

## 2. Safety (every procedure)

- Anything that moves runs on blocks unless the test needs the floor. An adult (the user) is present for any robot
  motion, and someone holds the Driver Station with STOP in reach.
- Nobody stands in front of the shooter or in the shot line. Shots go into a net, a CELL, or the HIVE. Everyone within
  3 m of a running shooter wears safety glasses. Squish tests (P2) need glasses too: a squeezed ball can jump out.
- The flywheel is spun only with the shooter guard on. Unplug or disable the shooter before reaching into the pinch,
  the gate, or the column. Never hand-feed a ball into a running pinch; use the gate.
- P5 (tall drop): a spotter below keeps the landing area clear, and nobody stands under the drop.
- Nothing here runs during a match or at a competition (R704, R904). Queen Bee's code is never installed on the
  team's StarterBot hub; C1 shots with the StarterBot run on the StarterBot's own code.
- Kinetic's practice tools (Flywheel tuner, Shot session) are practice only; match OpModes turn competition mode on.

## 3. Where the numbers go

`data/measured.json` has no `shot` block yet (M4-PLAN.md G1), so M4 keeps every shot value in `QbTuning.Shot` with a
`// MEASURE`, `// TUNE`, or `// VERIFY` mark. When the first P1 data come in, the `shot` block of SHOT-PHYSICS.md 17.4
is added to `measured.json` and its emit records make the `QbTuning` defaults; until then, enter results like this:

| Result | Today | Then |
|---|---|---|
| Ball mass, diameter, and their spreads (P1) | `QbTuning.Shot` mass, diameter, and spread values, with the date and "P1" in the comment; the manual diameters in `data/field.json` (`piece.*`, manual 9.8) stay as they are | `measured.json` `shot.ball.<piece>` |
| Squish curve, restitution, friction (P2) | Squish: the shooter notes (spring choice) and the truth sim's `TruthLaunch.squishNPerM`; restitution and friction: the truth sim's contact values in `sim/shot/ShotTruthWorld` (`COR_*`, `MU_*`) | `shot.ball.<piece>.squeezeMm`, `squeezeN`, `corTile`, `corPc` |
| Cd, clScale, spin decay (P3, P5) | `QbTuning.Shot` Cd and clScale per piece; then `./gradlew buildShotSurface` and commit the new `shot-*.bin` | `shot.ball.<piece>` |
| Flywheel inertia and friction (P4) | `QbTuning.Shot` (observer inputs) | `shot.launch.flywheelInertiaKgM2`, `flywheelFrictionNm` |
| eta0 to eta4, spinEta, dAlpha, dPsi (P3 part 1) | `QbTuning.Shot` per piece | `shot.launch.<piece>` |
| Observer error, read-time spread (P4b) | `QbTuning.Shot` sigma values (`sigmaWheelRel` steady and post-shot) | `shot.launch.observer` |
| Command-to-release, PWM frame, sigmaTau (P6, P4c) | `QbTuning.Shot` `CMD_TO_RELEASE_*` and the sigma values | `shot.launch.<piece>.tauRiseS`, `gateReleasePhaseRad` |
| Model sigmas, trims, `AIM_BIAS_LONG_M` (P7) | `QbTuning.Shot`, written to code | the same |
| Shoot-on-the-move limits (P8) | `QbTuning.Shot` `SOTM_*` | the same |
| Lob bench gate (F2) | `QbTuning.Shot.LOB_BENCH_PASSED`, written to code with the date in the comment | `measured.json` F2 record |
| CELL and FLOWER field items, event air (section 9) | `data/field.json` with `docs/FIELD-MEASURE.md`; event air in `QbTuning.Shot` (`EVENT_ELEVATION_M`, `EVENT_TEMP_C`, `EVENT_G`) | the same |
| Tracked points (P3, P5) | `data/shotfit/<session>/` (format in `data/shotfit/README.md`; never the video, decision S2) | the same |

A change to Cd, clScale, spin decay, spinEta, mass, diameter, or the event air changes the shot surface: run
`./gradlew buildShotSurface` (from `code/QueenBee`), commit the new `assets/queenbee/shot-*.bin` with the value, and let
`AssetHashTest` confirm they match. eta, dAlpha, dPsi, and trims act after the surface and need no rebuild.

Every entry carries the date, the procedure id, the ball lot, and the ball-age note (the lot's first-use date and the
session's shot count on it, SHOT-PHYSICS.md 15), so a drift from worn balls shows as wear.

## 4. C0: the balls

### P1. Ball mass and size (SHOT-PHYSICS.md appendix A)

**Goal.** Mean and spread of mass and diameter of POLLEN and NECTAR, new and worn, and how round they are. Manual 9.8
gives only "about 2.8 in" (POLLEN) and "about 3.6 in" (NECTAR) and says sizes vary; the mass has no manual value.

**Tools.** A pocket scale with 0.01 g resolution and at least 100 g capacity, with a 20 g or 50 g calibration weight.
Digital calipers (0.01 mm, jaws at least 100 mm). A paper strip about 10 x 350 mm and a ruler. Labels or a fine marker.
A thermometer.

**Sample.** At least 10 new POLLEN, 10 new NECTAR (5 red, 5 blue), and 5 worn balls of each piece from practice. Label
each: P01 to P15, NR01 to NR08 (red NECTAR), NB01 to NB08 (blue NECTAR). These labels follow the balls into every later
procedure.

**Steps.**
1. Write the room temperature. Tare the scale and weigh the calibration weight; it must read within 0.02 g.
2. Weigh each ball 3 times, lifting it off between readings. The readings must agree within 0.05 g; if not, check for
   drafts and weigh again.
3. Diameter with the calipers, closed until they just touch (do not squeeze): 3 readings at about right angles (across
   the molding seam, along it, and between).
4. On 3 balls of each piece, wrap the paper strip once around the widest part, mark the overlap, measure the length,
   and divide by pi. This diameter has no squish.
5. Note seams, dents, flat spots, or a rattle.
6. Optional, destructive, one worn ball of each piece: cut it in half and measure the wall at 4 places.

**Checks.** The strip diameter and the caliper mean agree within 0.3 mm (else redo step 3 lighter). The calibration
weight reads right before and after the session.

**Calculations.** Per piece and group: mean and standard deviation of mass (each ball's mean of 3) and diameter; out of
round = largest minus smallest reading per ball, then the group mean; mass per area = m / (pi d^2 / 4). If POLLEN and
NECTAR mass per area differ by more than 5%, note it.

**Acceptance.** At least 10 balls per piece measured, every check passed.

**Data sheets.** A-1 (per ball: id, piece and color, new or worn, 3 masses, 3 diameters, circumference, notes) and A-2
(summary per group: count, mass mean and SD, diameter mean and SD, out of round, mass per area). Header: date, room
temperature, scale and calibration reading, caliper, ball lot.

**Where the numbers go.** Section 3, first row. Then rebuild the shot surface.

### P2. Squish and bounce (SHOT-PHYSICS.md appendix B)

#### P2a. Squish (force against squeeze)

**Goal.** How hard each ball pushes back when squeezed, to check the shooter's float springs and pinch and to feed the
truth sim's slip limit (SHOT-PHYSICS.md 5.7).

**Tools.** A kitchen scale (at least 5 kg, 1 g) as the force gauge; two flat stiff plates (scrap goBILDA plate or 6 mm
aluminum); a way to push the top plate down in small held steps (an unplugged drill press with a depth stop, or a screw
clamp over the scale); calipers; safety glasses.

**Steps** (3 new balls of each piece):
1. Bottom plate on the scale, tare. Ball on the plate; bring the top plate down until the scale just moves. Write the
   gap (squeeze 0).
2. Squeeze in 1 mm steps (POLLEN to 15 mm, NECTAR to 25 mm), wait 5 s at each step (the plastic creeps), write grams.
3. Release in the same steps and write the readings again (hysteresis).
4. Repeat with the ball turned 90 deg.
5. Optional: one ball of each piece pressed against a 72 mm Gecko wheel instead of the top plate.

**Checks.** The loading curves of the 3 balls agree within 20% at 10 mm; the two orientations are both kept.

**Calculations.** Force (N) = grams x 0.00981. Starting slope (N/mm over the first 3 mm) and the force at 10 mm.
Design check for the CAD side: NECTAR well under about 38 N at 10 mm means the roller lifts less than planned; POLLEN
over about 20 N at 10 mm lifts the roller off its rest (SHOT-PHYSICS.md B.1).

**Data sheet.** B-1 (ball, orientation, squeeze mm, load g, unload g, notes).

**Where the numbers go.** Section 3, second row; the design check goes to the shooter notes.

#### P2b. Bounce on the tile, a plate, a real CELL cup, and a real FLOWER ring

**Goal.** The coefficient of restitution e (and, in P2c, friction mu) of each piece against everything a shot can hit,
at match speeds (about 2 to 5 m/s). The truth sim uses them for rim hits, cup captures, bounce-outs, and the lob
(SHOT-PHYSICS.md 7.3 and 16.1, `sim/shot/CellContact`).

**Tools.** A phone with 240 fps slow motion on a tripod; a 2 m tape or meter sticks fixed vertically behind the drop
line; a flat ruler for a clean release; good light. Surfaces: (a) a field tile on the floor; (b) a rigid steel or
aluminum plate; (c) **a real CELL cup** on our field's HIVE: the cup floor, a side wall, and the lip edge; (d) **a real
FLOWER**: the top ring's top face and, if the ring is deep enough to hit, its inner face; the backstop.

**Steps.**
1. Camera about 3 m away, square to the drop line, lens at the impact height, zoomed so the drop and rebound fill the
   frame. Write the true frame rate.
2. Drop heights (ball bottom above the surface): 0.50, 1.00, and 1.50 m on (a) and (b) (impact about 3.1, 4.4, and
   5.4 m/s). On (c) and (d) drop from 0.50 and 1.00 m above the surface you are hitting (stand on a step stool beside
   the HIVE, never on it). For the cup floor, hold the ball just inside the opening and drop it onto the floor; for the
   lip and the FLOWER ring top, aim the ball's center over the edge.
3. For each surface, height, and ball (3 balls of each piece): 5 drops, each filmed.
4. Track the ball center for 4 frames before and 4 after the impact (Tracker or Kinovea).

**Checks.** The ball left the ruler without spin (no sideways drift before the impact). e from the speeds agrees with
`sqrt(rebound height / drop height)` within 0.05.

**Calculations.** Speed just before and after from a straight-line fit over 4 frames on each side, gravity corrected:
e = v_after / v_before. Mean and spread per surface, piece, and height. A sloped surface (the cup floor, the lip edge)
gives e along the surface normal only: track the rebound direction too and note it.

**Data sheet.** B-2 (ball, surface, height, drop no., v before, v after, e, rebound height, video file, notes). Mark
surfaces (c) and (d) clearly: "CELL floor", "CELL side", "CELL lip", "FLOWER ring top", "FLOWER ring inside",
"FLOWER backstop".

**Where the numbers go.** Section 3, second row (tile: `COR_TILE`; CELL: `COR_CELL`; FLOWER: `COR_FLOWER`).

**Why the CELL cup comes first.** The truth sim's capture is very sensitive to the CELL's e: with perfect aim on the
still grid (arrivals of 2 to 4.8 m/s), e 0.30 keeps about 99% of the balls in the cup, e 0.40 about 70%, and e 0.50
under half (the ball hits the cup back nearly square and comes straight out; `ShotMismatchReportTest` prints the sweep).
The sim uses 0.30 [est] today, the value at which SHOT-PHYSICS.md 7.2's arrival limit (`ARRIVE_MAX_MPS`) holds. If the
real cup measures higher, the arrival limit and the hood choice (steeper, slower shots) need a new look before the shot
sim's grid results mean anything; flag it to the programmers the same day.

#### P2c. Friction against the same surfaces

**Goal.** Sliding friction mu for the contact law (grip or slide, SHOT-PHYSICS.md 16.1).

**Tools.** Three balls of one piece taped into a triangle (so they slide, not roll); a protractor or a digital angle
gauge; flat samples of each surface (a tile, the plate, the CELL plastic if a spare panel or the cup floor can be
tilted safely; otherwise skip (c)).

**Steps.** Set the triangle on the surface. Raise one end slowly until the triangle slides. Write the angle. 5 times
per surface and piece. mu = tan(angle).

**Data sheet.** B-3 (piece, surface, 5 angles, mu mean, notes). **Where:** `MU_TILE`, `MU_CELL`, `MU_FLOWER` (section 3).

## 5. C1: ball flight with any launcher

### P3 part 2. Flight video (SHOT-PHYSICS.md appendix C, decision S1)

**Goal.** Cd and clScale per piece from whole flights. The launcher does not matter: the fit treats each shot's launch
state as unknown. The StarterBot's shooter counts (decision S1), on its own code.

**Tools.** A phone with 240 fps (or faster) on a sturdy tripod; two LED work lights; a dark backdrop if possible; two
scale bars (1 m sticks or boards with black and white 100 mm stripes): bar A exactly in the shot plane, bar B 0.30 m
nearer the camera; floor tape for the shot line and an origin mark; stripe-marked balls (one great circle in permanent
marker plus one dot), labeled and weighed (P1); a net or a CELL to catch; the launcher.

**Steps.**
1. Tape the shot line on the floor and mark the origin. Set the launcher so it shoots along the line. Nobody downrange.
2. Camera square to the shot plane, 6 to 8 m away, zoomed to the whole arc (about 4 m wide), lens at mid-arc height.
   Film bars A and B in place before and after the session (remove them during the shots if they are in the path). Do
   not move the camera or the zoom during the session; if it moves, film the bars again.
3. At least 20 full flights per piece across the launcher's speed range (any speeds that reach about 1.5 m high).
   Use the labeled balls in a fixed rotation and write each ball's id.
4. Write where each ball landed relative to the tape line.
5. Track each shot (appendix C.5): true frame rate, scale on bar A, origin at the floor mark, x along the line, z up,
   auto-track the center, fix jumps by hand, export one CSV per shot in the `data/shotfit` format.
6. Run `ShotFitCli` on the session folder (`data/shotfit/README.md`).

**Checks per shot.** Blur under a third of the ball; the whole arc down to the catch height; the ball within 50 mm of
the shot line (else `use` = `no`). Bar B's scale over bar A's is what the plane-error estimate uses (appendix C.2: 10 mm
off the plane at 6 m is 0.17% of every length).

**Acceptance** (SHOT-PHYSICS.md 17.2; else film again, checking the plane and scale first): the Cd 95% interval within
+/-0.03, clScale within +/-0.3. (`ShotFitTest` proves the fit recovers Cd within 0.02 and clScale within 0.2 from
synthetic points with pixel noise.)

**Data sheets.** C-1 (session setup), C-2 (shot log), C-3 (tracked points CSV), all in `data/shotfit/README.md` form.

**Where the numbers go.** Section 3 (Cd, clScale; rebuild the surface). The tables go to `data/shotfit/<session>/`.

### P5. Tall drop (drag check, no robot; SHOT-PHYSICS.md appendix D)

**Goal.** A check of Cd independent of any launcher.

**Tools.** A gym balcony or stairwell of at least 8 m with a clear landing area and a spotter; the 240 fps camera; a
scale bar at the landing end.

**Steps.** Drop each labeled ball from rest at least 5 times. Film the last 2 m. Track as in P3 (a vertical "shot line").

**Checks.** A POLLEN reaches about 10.5 m/s after 8 m at Cd 0.50; Cd 0.40 against 0.55 changes that by about 5%; no drag
would be 12.5 m/s [calc].

**Acceptance.** The Cd from the drops agrees with P3's within its interval; if not, look for a plane or scale error in
P3 before trusting either.

**Where the numbers go.** A check only; the P3 fit sets Cd. Keep the tables in `data/shotfit/<date>-drop/`.

## 6. C2: Queen Bee's shooter, in 4414's bring-up order

Queen Bee on blocks or the shooter on a bench stand, its own hub, the user present, a net in front, nobody downrange.
One thing at a time, each written down (section 3) before the next starts (SHOT-PHYSICS.md 17.1, championship S9).
The calibration OpMode (`QbShotCalibration`) is M9; until it exists, use Kinetic's Flywheel tuner and Shot session
(practice only) and the robot log.

### Step 1. P4: flywheel spin-up and spin-down

**Goal.** The main shaft's inertia and friction, for the wheel-speed observer and FRC 449's wheel-drop check.

**Tools.** Kinetic's flywheel tools (follow the page as it is then; Kinetic is redesigning its tuning pages for one
person), the robot log.

**Steps.** A first-order spin-up at fixed volts from rest, then a coast-down from about 3,000 rpm main with the motor
off; 3 of each. Log the main-shaft speed (42 counts per main turn) and the battery voltage.

**Calculations.** Fit `J dw/dt = -b w - tau_c` to the coast-downs; J from the spin-up with the motor curve.

**Checks and acceptance.** The 3 coast-downs agree within 5% in J. The fitted J is near the CAD's 3.0e-4 to 3.3e-4
kg m^2 [est]; a value far off means a dragging bearing or a loose pulley.

**Data sheet.** D-4 (run, kind, volts, start and end speed, fitted J and b, notes). **Where:** section 3.

### Step 2. P3 part 1, with P6 and P4c from the same videos

**Goal.** Each ball's exit speed, launch angle, spin, and release point against the logged wheel speed and hood angle;
from the same videos, the gate-to-release delay (P6) and the servo frame delay (P4c).

**Tools.** As P3 part 2, but the camera about 3 m away and the frame about 1.5 m wide around the shooter exit; the
robot LED flashing at each gate command (sync, appendix C.3); the turret locked along the tape line's heading.

**Shot matrix** (appendix C.4), per piece: 5 main-wheel speeds across the range (about 1,600, 1,800, 2,000, 2,200, and
2,450 rpm main) x 2 hood angles (50 and 65 deg) x 5 shots, lift down (50 shots); then lift raised at 3 speeds (1,600,
2,000, 2,450) x 2 hoods x 5 shots (30 shots); then 10 repeats with worn balls. Let the wheel recover between shots.

**Steps.** As P3 part 2 steps 1 to 5, plus: write the LED frame and the exit frame of every shot; log the gate phase at
each command. For P4c, time the gate command to the first crank motion over 40 commands at the default 50 Hz frame,
then at a shorter frame if the servo accepts it [VERIFY].

**Checks per shot.** At least 15 tracked frames in the first 0.1 s after the exit; blur under a third of the ball; the
LED's first lit frame found.

**The fit, in order** (one step at a time, each written down before the next):
1. **dAlpha per piece first**, with every other launch value at its starting value. An angle error looks like a speed
   error at one range and the opposite at another, so it is pinned before any speed term.
2. **Then eta0 per piece and nothing else**: eta1, eta3, and eta4 stay 0, eta2 at its starting value, spinEta at
   eta0 / 0.95 (the 16T ratio; with the 18T pulley the ideal ratio is 0.900, SHOT-PHYSICS.md 5.8). The robot shoots from
   here on.
3. **Only then the rest**, each only when the matrix covers it: eta1 (three wheel speeds), eta2 (both lift states),
   eta3 and eta4 (only if the sim's V8 check asks for them), spinEta (stripe counts). A term the data cannot separate
   stays at its starting value and is written down as "not fitted".

**Acceptance** (SHOT-PHYSICS.md 17.2): the eta residual spread at most 1.0%; the angle offset within +/-0.3 deg; every
eta below FRC 449's ceiling (about 0.87 POLLEN and 0.85 NECTAR with the 18T pulley; a higher value means a scale or
perspective error). P6: the gate-to-release delay per piece and its spread from 20 shots per piece; P4c: the frame
delay's mean and spread.

**Data sheets.** C-1, C-2, C-3; D-6 (shot, LED frame, gate-exit frame, pinch frame, exit frame, gate phase, notes);
D-4c (command, frame setting, delay frames, notes).

**Where the numbers go.** Section 3 (eta, spinEta, dAlpha, dPsi; `CMD_TO_RELEASE_*`, the sigma of tau).

### Step 3. P4b: wheel-speed observer error

**Goal.** The observer's real error at steady speed and in the first 100 ms after each shot, which replaces the 1.0%
[est] wheel term (SHOT-PHYSICS.md 5.4, 11.2). Never the 0.3% design target.

**Tools.** A white stripe on the steel flywheel and the 240 fps camera, or a high-count encoder clamped on the main
shaft for the test; the net; the user at the stop button.

**Steps.** At 1,600, 2,000, and 2,450 rpm main: 10 s steady, then 10 balls fed by the gate into the net. Log the
observer's speed and the bulk-read time stamps.

**Calculations.** Observer speed minus the reference: RMS at steady speed, and RMS over the first 100 ms after each
ball; the read-time spread from the stamps.

**Acceptance.** Both numbers written down for all 3 speeds. **Where:** section 3. After this, the stage is C2: set
`QbTuning.Shot.CAL_STAGE` to C2 (written to code with the date).

## 7. C3 and C4: shots on our field

### P7. HIVE make maps (still), on our real HIVE

**Goal.** The make rate against the model's P(make) on the real HIVE, the miss directions for trims, the aim height,
and the long bias (SHOT-PHYSICS.md 15, 17.1; the sim's V7 suggests the starting bias).

**Setup.** Our full field with its HIVEs, our alliance's up CELL as the target, the HIVE at rest. Measure the CELL items
of section 9.1 first. The robot still, AIM_ASSIST or the calibration OpMode, the operator marking each result (A = in;
D-pad up long or high, down short or low, left, right; X, B, BACK stop the shooter).

**Spots.** 5 spots: 1.0, 1.8, 2.6, and 3.4 m from the aim point along the CELL's axis, and 2.6 m at 40 deg off the axis.
Mark them with tape. **10 shots per piece per spot with the lift down, then 10 per piece per spot with the lift raised**
(200 shots; split them over sessions if needed, but finish a spot's set in one session).

**Steps.** Drive to the spot, wait for a fix (`NO_RECENT_FIX` clear), fire, mark the result and the miss direction.
Retrieve balls only with the shooter stopped.

**Checks.** The log has every shot with its predicted P(make); no shot fired with a stale fix; the ball lot and age note
written.

**Calculations.** Per spot, piece, and lift: make rate and mean predicted P(make); miss directions; the long-short and
left-right offsets (Huber mean, SHOT-PHYSICS.md 15).

**Acceptance** (TEST-PLAN.md 11.2 S2 runs on the same setup): the seen make rate is within 10 points of the mean
predicted P(make) at every spot; otherwise refit (section 10) before trusting AUTO_SCORE. 80% or more at about 1.5,
2.5, and 3.5 m [est] for S2.

**Data sheet.** D-7 (spot, shot, ball, piece, lift, predicted P(make), result, notes).

**Where the numbers go.** Model sigmas, trims, `AIM_BIAS_LONG_M` (section 3); a changed aim point goes to
`hive.aimZ` and `hive.aimOut` in `data/field.json` (section 9.1), never into a second constant.

### P8. The moving ladder

**Goal.** How fast Queen Bee can shoot while moving (SHOT-PHYSICS.md 10.3).

**Setup.** Our full field, only after P7 and S2 pass; the user present; lanes taped across the shot line at 2.0 to
2.8 m from the aim point, then lanes toward and away from the HIVE.

**Levels.** L0 still; L1 0.5 m/s and 60 deg/s; then +0.25 m/s and +30 deg/s per level. 20 shots per level.

**Rules.** Promote when at least 20 moving shots at the level make no more than 5 points below the still make rate and
the mean predicted-against-seen bias is under 3 cm. Demote when the last 10 shots at the level fall 15 points below.
Radial lanes (toward and away) keep their own, lower limit (`SOTM_MAX_RADIAL_MPS`).

**Data sheet.** D-8 (level, lane, shot, speed, yaw rate, predicted P(make), result, bias, notes).

**Where the numbers go.** `SOTM_*` (section 3), each change logged and written to code before an event.

## 8. F2: the FLOWER lob bench gate [VERIFY SHOVEL-v2]

The NECTAR lob into the FLOWER's top is on by default (the user, 2026-12-12) and stays refused until this gate passes
(M4-PLAN.md G8; TEST-PLAN.md 11.2 F2). The shovel v2 and its dock stop are provisional, so the dock pose, the lob seat
distance, and the lob surface's seat all carry [VERIFY SHOVEL-v2]; rerun this gate after any change to the shovel, the
dock stop, the hood stop, or the roller pulley.

**Before.** The FLOWER ring depth and its inner face are measured (section 9.2). The hood's 80 deg hard stop is in
place (the lob drives the hood against it, the one hood exception, SHOT-PHYSICS.md 7.5). The robot docks on the real
FLOWER with the shovel at its docked pose.

**Setup.** A real FLOWER on field tiles against a wall (as on the field), with its backstop on the wall side; Queen Bee
docked nose-in at the dock pose; the lift raised; own-alliance NECTAR only. Nobody near the FLOWER's far side; glasses.

**Steps.**
1. Dock. Check the docked pose against the shovel's dock reference (the shovel's own docking table) and write it.
2. Lob 20 NECTAR, one at a time, letting the wheel recover. After each, write: in, short, long and caught by the
   backstop (then in or out), long and over, or rim out.
3. Every 5 lobs, undock and dock again (the gate covers the docking scatter).
4. Film the last 0.3 s of each lob at 240 fps from the side, the camera square to the shot line.

**Checks.** Every long lob that touched the backstop is noted: the backstop catch must be real (SHOT-PHYSICS.md 7.5:
without it the lob is not possible on this robot). The hood read 80 deg at the stop for every lob.

**Acceptance.** **16 or more of 20 in (80%)** [est]. If the catch is not real, stop: the gate fails whatever the count.

**Data sheet.** F2 (lob, dock no., docked offset, hood reading, wheel at feed, result, backstop touched, notes).

**Where the numbers go.** `QbTuning.Shot.LOB_BENCH_PASSED` = true, written to code with the date and the count in the
comment; the F2 record into `measured.json` once the shot block exists.

## 9. Field items the shot reads

Measure these on our full field before C3, and again at each event (field setups differ). Enter each in
`data/field.json` as `docs/FIELD-MEASURE.md` says ("Entering a measurement"), then run `python tools/qbdata/emit.py`
and rebuild what it asks. Use a steel tape, a digital angle gauge, a plumb bob, calipers with a depth rod, a straightedge,
and a step stool beside the HIVE (never stand on the field elements). Measure each item three times; enter the mean and
write the spread in the note. **Never take a value from the official field CAD.**

### 9.1 The up CELL

| Key | Manual basis | How to measure |
|---|---|---|
| `hive.cellLipZ` | FAC 1.13: the lip 53.5 in +/- 0.5 | Tile top to the top of the lip at the CELL's center, plumb. Both tilt states (the up CELL changes). |
| `hive.cellOpeningWidth` | 9.6: about 20 in | Inside face to inside face across the opening at the lip. |
| `hive.cellOpeningPeak` | 9.6: about 14 in | Along the opening plane, from the lip's inside edge to the peak's inside edge at the center. |
| `hive.cellOpeningSide` | none [MEASURE] (a third-party planning placeholder) | Along the opening plane, from the lip to the corner where each side meets the roof; mean of both sides. |
| `hive.cellOpeningTilt` | none [MEASURE] (the 60 deg assumption of SHOT-PHYSICS.md 7.1) | Lay the straightedge across the opening from the lip to the peak (in the opening plane) and read its angle from horizontal with the gauge. Both tilt states, both CELLs. |
| `hive.cellDepth` | 9.6: about 12 in | From the opening plane straight in to the cup's back, at the center. |
| `hive.aimZ`, `hive.aimOut` | 9.6 and FAC 1.13 (derived) | As `docs/FIELD-MEASURE.md` says (the plumb bob from the opening's center). If P7 or the measured tilt moves the best aim point, the new point goes into these two keys. |

**Checks.** The two CELLs of one HIVE agree within 0.5 in; the tilt reads within 1 deg between the two tilt states.

### 9.2 The FLOWER top ring and backstop

| Key | Manual basis | How to measure |
|---|---|---|
| `flower.topRingDepth` | none [MEASURE] (placeholder 0 = a thin edge, the upper bound of the lob window) | Calipers' depth rod from the ring's top face down the inside to where the inner face ends (the ring's bottom edge), at 4 places around. |
| Inner face continuity (a note on `flower.topRingDepth`) | none | Look and feel: is the ring's inner face one continuous band over its depth, or ribs with gaps? If ribs: their count, width, and depth. The model takes the conservative continuous cylinder; write what you find in the key's note. |
| `flower.topOpening`, `flower.topRingTop` | 9.7 (4 in at about 21.5 in; FAC 1.7: +/- 0.25 in) | Check only: inside diameter of the top ring (two directions), tile top to the ring's top face. Change the key only if outside the tolerance. |
| `flower.backstopHeight` | 9.7: about 1.25 in | From the ring's top face to the backstop's top edge. Also write in the note the backstop's arc (the angle it spans around the ring, from a photo straight down with a protractor template) and its distance from the ring's inner face. |

**Then.** Recompute the lob window from the measured depth (SHOT-PHYSICS.md 7.5: the usable window at mid-depth is
+/-(5.08 - (h / 2) / tan(descent)) mm, never more than the thin-edge window), and check `LOB_DESCENT_MIN_DEG` against
it (TUNE).

### 9.3 Event air

| Value | Where | How |
|---|---|---|
| Elevation above sea level | `QbTuning.Shot.EVENT_ELEVATION_M` | From a map or the venue; to 10 m. |
| Air temperature at the field | `QbTuning.Shot.EVENT_TEMP_C` | A thermometer at the field at the start of the event day. |
| Gravity | `QbTuning.Shot.EVENT_G` | Leave 9.80665 unless a local value is known (under 1 cm at the CELL, SHOT-PHYSICS.md 6.4). |

Write them to code before the event and rebuild the shot surfaces (`./gradlew buildShotSurface`); commit the new
`shot-*.bin`. Robot Check then confirms the committed surface matches the event air; a mismatch under `MATCH_LOCK` is
the WARNING "Saved shot tuning not applied: write it to code or clear it", never a block.

## 10. Refit triggers (SHOT-PHYSICS.md 17.5)

Repeat the stage that sets the value (and everything after it) when any of these happens:

- New wheels, or a new roller pulley (the 18T is the decision; a swap back to the 16T and its 46T belt is a full refit,
  never a trim): C2 from step 2.
- New float springs or shims: C2 from step 2.
- A new ball lot: P1, then P3 part 2 (or a C2 refit), then a short P7.
- Any trim over half its bound (the alert "Refit the shot model"): C2 step 2 and P7.
- A make rate 10 points under the model's average P(make) over 30 shots: P7, then C2 step 2 if P7 agrees.
- A new event's air: section 9.3 and a surface rebuild (no new shots needed).
- A change to the shovel, the dock stop, the hood stop, or the pulley: F2 again.

## 11. Data sheet index

| Sheet | Procedure | Columns |
|---|---|---|
| A-1, A-2 | P1 | section 4, P1 |
| B-1 | P2a | ball, orientation, squeeze mm, load g, unload g, notes |
| B-2 | P2b | ball, surface, drop height, drop no., v before, v after, e, rebound height, video file, notes |
| B-3 | P2c | piece, surface, 5 slide angles, mu, notes |
| C-1, C-2, C-3 | P3, P5 | `data/shotfit/README.md` (`session.csv`, `shots.csv`, `points/*.csv`) |
| D-4 | P4 | run, kind, volts, start and end speed, fitted J and b, notes |
| D-4b | P4b | wheel speed, reference, observer, steady or post-shot, error, read-time spread, notes |
| D-4c | P4c | command, frame setting, delay frames, notes |
| D-6 | P6 | shot, LED frame, gate-exit frame, pinch frame, exit frame, gate phase, notes |
| D-7 | P7 | spot, shot, ball, piece, lift, predicted P(make), result (in, high, low, left, right, bounced out), notes |
| D-8 | P8 | level, lane, shot, speed, yaw rate, predicted P(make), result, bias, notes |
| F2 | lob gate | lob, dock no., docked offset, hood reading, wheel at feed, result, backstop touched, notes |
| FS-1 | section 9 | key, reading 1, 2, 3, mean, spread, tilt state, notes |

Every sheet's header: date, place (our field or the event), the stage, the ball lot and age note, the robot build (git
hash) where a robot is used, and the room temperature. Names stay on paper.
