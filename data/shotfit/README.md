# Shot fit data (`data/shotfit/`)

Tracked ball points from the 240 fps shot videos (`docs/m4/SHOT-MEASURE.md` P3, P5, and P6), one folder per filming
session. `ShotFit` reads them (test source set, package `shotfit`) and fits the drag and lift of each piece and, from
Queen Bee's own shooter, the launch efficiency, the hood's launch-angle offset, and the spin efficiency
(SHOT-PHYSICS.md 17.2). The fit flies every shot with the robot's own `FlightModel` at 0.5 ms steps, so the numbers it
writes back are the numbers the robot uses.

**No video goes in the repo** (decision S2). Keep the video files on the team drive; commit only the point tables below.
The tables must not hold names, emails, or local paths. Write who filmed and tracked on the paper data sheet, not here.

## Running the fit

From `code/QueenBee` (PowerShell, JDK 17):

```powershell
$env:JAVA_HOME = "C:\Program Files\Eclipse Adoptium\jdk-17.0.19.10-hotspot"
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "*ShotFitCli" -Pqb.shotFitDir=data/shotfit/2026-12-20-c1
```

A relative folder is read from the repository root (the folder above `QueenBee`); an absolute one as is.
`ShotFitCli` does nothing when `qb.shotFitDir` is empty (the normal test run). With a folder it fits every usable shot
in it, prints the results, the 95% intervals, the residual spreads, and the acceptance checks, and writes
`fit-report.txt` into the same folder. Commit the report with the tables. A failed acceptance check means the session is
repeated (SHOT-MEASURE.md P3, "Acceptance"); do not copy its numbers into `QbTuning`.

## Folder layout

```
data/shotfit/<YYYY-MM-DD>-<label>/     one filming session (label: c1, c2-pollen, drop, ...)
  session.csv                          key,value lines (below)
  shots.csv                            one row per shot (below)
  points/<shot_id>.csv                 tracked points of one shot (data sheet C-3)
  fit-report.txt                       written by ShotFitCli
```

All files are plain CSV: comma separated, a header line first, `.` as the decimal point, no thousands separators, UTF-8.
Empty cells mean "not known". Lines starting with `#` are comments.

### `session.csv`

| key | Meaning | Example |
|---|---|---|
| `date` | Filming date | `2026-12-20` |
| `stage` | Calibration stage: `C1` (any launcher, flight only) or `C2` (Queen Bee's shooter) | `C1` |
| `launcher` | `QueenBee`, `StarterBot`, `hand`, or `drop` | `StarterBot` |
| `fps` | True frame rate from the video file (not the playback rate) | `240` |
| `resolution` | Width x height in pixels | `1920x1080` |
| `camera_distance_m` | Lens to the shot plane | `6.5` |
| `scale_bar_a_m`, `scale_bar_b_m` | Measured bar lengths (bar A in the plane, bar B 0.30 m nearer) | `1.000`, `1.000` |
| `scale_ratio_b_over_a` | Bar B's pixels per meter over bar A's (the depth check, C.2) | `1.047` |
| `temp_c` | Room temperature | `20` |
| `elevation_m` | Site elevation above sea level (event air, SHOT-PHYSICS.md 6.4) | `250` |
| `g_mps2` | Local gravity if known, else blank (9.80665 is used) | |
| `roller_pulley` | `16T` or `18T` (C2 only) | `18T` |
| `robot_build` | Git hash of the robot code used (C2 only) | `1a2b3c4` |
| `ball_lot` | Lot or purchase date of the balls | `lot A, first used 2026-12-01` |
| `notes` | Anything unusual | |

### `shots.csv`

One row per shot, filled from data sheet C-2 and the robot log.

```
shot_id,ball_id,piece,mass_g,diameter_mm,part,wheel_feed_rpm,hood_meas_deg,lift_mm,feed_mps,spin_rad_s,off_line_mm,use,notes
S2026-12-20-014,P04,POLLEN,25.31,71.05,2,,,,,,12,yes,
S2026-12-21-003,N05,NECTAR,43.20,91.30,1,2205,52.1,0,3.9,15.8,6,yes,
```

| Column | Meaning |
|---|---|
| `shot_id` | Unique id; the point file is `points/<shot_id>.csv` |
| `ball_id` | The labeled ball (P1 labels: P01, NR01, NB01, ...) |
| `piece` | `POLLEN` or `NECTAR` |
| `mass_g`, `diameter_mm` | That ball's P1 means (required: drag depends on them) |
| `part` | P3 part: `1` (close-up exit, Queen Bee only) or `2` (whole flight) |
| `wheel_feed_rpm` | Main-shaft speed at feed from the log (observer), rpm. Blank for any other launcher |
| `hood_meas_deg` | Hood feedback at the gate command, degrees. Blank for any other launcher |
| `lift_mm` | Lift height. Blank for any other launcher |
| `feed_mps` | Kicker feed speed (3.9 lift down, 3.5 raised [est], or the bench value). Blank: from `lift_mm` |
| `spin_rad_s` | Backspin from the stripe count (C.5), positive = backspin. Blank: fitted from `stripe_deg` if present, else the spin model |
| `off_line_mm` | How far the ball landed from the taped shot line |
| `use` | `yes` or `no` (a shot that failed a quality check stays in the table with `no` and a note) |

`ShotFit` drops any shot with `use` = `no`, `off_line_mm` over 50, or fewer than 15 usable points.

### `points/<shot_id>.csv` (data sheet C-3)

```
shot_id,frame,t_s,x_m,z_m,stripe_deg,flag
S2026-12-20-014,0,0.000000,0.0123,0.4471,,ok
S2026-12-20-014,1,0.004167,0.0291,0.4712,35,ok
```

| Column | Meaning |
|---|---|
| `frame` | Frame number in the video |
| `t_s` | Time from the first tracked frame, s (frame / true fps) |
| `x_m` | Distance along the taped shot line from the origin mark, m (the shot travels toward +x) |
| `z_m` | Height of the ball center above the tile top, m |
| `stripe_deg` | Optional: the stripe's angle in the image when visible (spin, C.5) |
| `flag` | `ok`, `hand-fixed` (both used), or `blur` (dropped) |

Track the ball **center**, not an edge. Keep every frame from the first clear frame after the exit (part 1) or after the
launcher (part 2) to the catch height; do not thin the points.

## What the fit returns

Shared per piece: `Cd`, `clScale` (and the spin decay time if asked), each with a 95% interval. `clScale` is fitted only
for a piece whose shots carry spin (`spin_rad_s`, or the spin model from a logged wheel speed); otherwise it stays 0.
Per shot: x, z, speed, and angle at the first tracked frame; for shots with a logged wheel speed, that state flown back
to the CAD release height at the logged hood angle gives the exit speed and angle. From part 1 shots with logged wheel speeds: `eta0` and `eta1` per piece (and `eta2`
when both lift states are in the session), the hood's launch-angle offset `dAlpha`, and `spinEta`. The acceptance checks
are those of SHOT-PHYSICS.md 17.2: the Cd interval within +/-0.03, clScale within +/-0.3, the eta residual spread at
most 1.0%, the angle offset's 95% interval within +/-0.3 deg, every eta below FRC 449's ceiling, at least 20 usable shots, and a
converged fit. Where each number goes is in
`docs/m4/SHOT-MEASURE.md`, "Where the numbers go".

## Synthetic example

`QueenBee/TeamCode/src/test/resources/shotfit/synthetic-c1/` is a made-up session in this format (known Cd, clScale,
and eta, with pixel noise). `ShotFitTest` fits it on every build; use it as a template.
