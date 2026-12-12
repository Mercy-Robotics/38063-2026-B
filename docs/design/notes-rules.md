# Game model notes: BIOBUZZ rules for the planner and the shot solver

Written 2026-12-11 for the Queen Bee robot code (FTC team 38063, 2026-27). This is a design note, not code. It is the
single list of game facts that the AUTO planner, the TeleOp auto-score logic, the shot solver, and the match simulator
will read. Every number has a source tag. Anything nobody has measured carries **[VERIFY]**; my own estimates carry
**[est]**.

## 0. Sources and tags

| Tag | Source |
|---|---|
| **[M]** | Competition Manual **TU13** (Dec 10, 2026), HTML version, read for this note on 2026-12-11: <https://ftc-resources.firstinspires.org/ftc/game/cm-html/BIOBUZZ%20Competition%20Manual%20-%20TU13.htm>. Section, rule, and table numbers are the manual's own. |
| **[TU13]** | `proposal/h/field/MANUAL-TU13.md` (project check of TU13 against TU12: **TU13 changes no rule**; Team Update 13 says no updates). |
| **[FAC]** | Field Acceptance Checklist rev. 26-27.3, via `research/01-biobuzz-rules.md`. |
| **[EFG]** | Event Field Setup Guide V1.0 (HIVE tip calibration, staging), via `research/01-biobuzz-rules.md`. |
| **[CAD-meas]** | Numbers measured from the official field CAD by the team or the user (`FieldGeometry.java` in the team repo, read-only; `render/field_model.json`; the user's FLOWER heights in `MANUAL-TU13.md` item 5). Measured numbers may go into the public repo; the CAD files and any model or mesh made from them may not. |
| **[3P]** | Third party, unofficial (simulators, vendor listings, Control Scout's summary of Q&A answers). Treat as unverified. |
| **[est]** | My estimate or inference, not a rule and not a measurement. |
| **[VERIFY]** | Must be measured or confirmed (bench, practice field, or the official Q&A) before the code relies on it. |

Not yet available when this note was written: `proposal/h/field/FIELD-OFFICIAL.md`, `field_official.json`, and
`FLOWER-OFFICIAL.md` (a parallel workflow is producing them from the official field CAD). When they land, re-check the
geometry table (section 4) against them; where they disagree, the official-CAD numbers win (manual 9.1: the CAD is the
official field, drawing numbers are +/- 1 in).

The official Q&A board needs a login, so no official Q&A answer is used here. Items that need a ruling are in
section 11.

Frame used everywhere (same as the StarterBot code and `render/field_model.json`): **red frame**, origin at the inside
corner of the red ALLIANCE wall and the audience wall, on the tile top; +x toward the blue wall, +y away from the
audience, +z up; heading 0 = +x, counter-clockwise positive. Blue element = half-turn: x -> 141.348 - x,
y -> 141.348 - y, heading + 180.

---

## 1. Match timing [M 10.1, 10.4, Table 9-1]

| Period | Length | Field clock | Robot code view | Notes |
|---|---|---|---|---|
| AUTO | 30 s | 2:30 to 2:00 | AUTO OpMode, 0 to 30 s after START | No driver input (G401). The SDK stops AUTO at 30 s. |
| Transition | 8 s | "2:00" held | Between OpModes | No powered motion (G403). TELEOP INIT may run only if nothing moves. A TIP completed before TELEOP starts counts as AUTO (10.5). |
| TELEOP | 2:00 | 2:00 to 0:00 | TELEOP OpMode, 0 to 120 s after START | Drivers in control. |
| "Endgame" cue | last 60 s | 1:00 | TELEOP elapsed 60 s | Chime: FLOWER ownership unlocked (Table 9-1). NECTAR may enter a FLOWER scoring volume only from here (G410). Humans may enter all remaining NECTAR from here (G426.B). |
| Final cue | last 20 s | 0:20 | TELEOP elapsed 100 s | Train whistle. Plan the TELEOP PARK around it. |
| Match end | | 0:00 | TELEOP elapsed 120 s | Robots must be motionless (G404); flywheels stop. |

Notes for the code:

- The manual has **no formal "endgame period"**; the 1:00 mark is the only rule change late in the match (G410, G426).
  The code should call it "endgame" for the drivers but key it to 60 s remaining.
- The field timer is the official one (Table 9-1: audio cues are a courtesy). The robot's clock starts when the driver
  presses START, which can lag the field by a fraction of a second **[VERIFY at a scrimmage]**. So the NECTAR-to-FLOWER
  lock should open at TELEOP elapsed 60 s **plus a tunable margin** (start at 1.0 s **[est]**), never earlier.
- Achievements before the start or after 0:00, and scoring during the transition, may be penalized (10.5
  box). The code fires nothing during the transition and nothing after 0:00.
- Scoring assessment (10.5): TIPs are judged all match until everything comes to rest; CELL contents, the GARDEN, and
  TELEOP PARK at rest after 0:00; LEAVE and AUTO PARK at the end of AUTO; FLOWERs are assessed throughout the match,
  with a final assessment at the end of TELEOP.

---

## 2. Scoring table [M Table 10-2, 10.5.1 to 10.5.4]

| Action | AUTO | TELEOP | Who earns it | Criteria (plain words) | Rule |
|---|---|---|---|---|---|
| LEAVE | 3 | - | Each robot | Robot no longer touching the perimeter wall at the end of AUTO. | 10.5.4 |
| PARK | 5 | 5 | Each robot | Robot at least partly in its own LOADING ZONE. AUTO PARK at the end of AUTO; TELEOP PARK at the end of the match. | 10.5.4 |
| HIVE TIP | 20 | 20 | The HIVE's alliance | HIVE moves to its other stable state and the damper on the previously free side touches the frame. LAUNCHING into the up CELL is the only allowed way. | 10.5.1, G417 |
| POLLEN or NECTAR left in a CELL | - | 2 each | The HIVE's alliance | Elements in an upward-facing CELL when everything comes to rest after 0:00. Same value for POLLEN and NECTAR. | 10.5.1 |
| Bottom NECTAR Bonus | - | 5 per FLOWER | One alliance | Alliance whose own-color NECTAR is the bottom-most scoring NECTAR in that FLOWER. | 10.5.2 |
| Owned FLOWER | - | 2 each | FLOWER owner | Alliance whose own-color NECTAR is top-most in that FLOWER gets 2 per POLLEN and NECTAR at least partly in its scoring volume, no matter who put them there. | 10.5.2 |
| GARDEN | - | 1 each | The GARDEN's color | POLLEN or NECTAR (any color) at least partly in a GARDEN at the end. GARDENs are not protected: either alliance may take from either GARDEN. | 10.5.3 |
| Foul: MINOR | | | Opponent | 5 points to the other alliance. | Table 10-4 (via `research/01` [M]) |
| Foul: MAJOR | | | Opponent | 20 points to the other alliance. | Table 10-4 (via `research/01` [M]) |

There are **no multipliers** in Table 10-2. A TIP is worth 20 no matter which balls caused it [M; 3P Control Scout
summary of Q&A agrees].

### 2.1 Ranking points [M Table 10-3]

| RP | Value | Threshold (all events except Championship) | FIRST Championship |
|---|---|---|---|
| WIN | 3 | Win | same |
| TIE | 1 | Tie | same |
| SWARM | 1 | Alliance LEAVE + PARK points (AUTO and TELEOP) **16 or more** | TBA |
| POLLINATOR 1 | 1 | **4 or more** TIPs (alliance) | TBA |
| POLLINATOR 2 | 1 | **7 or more** TIPs (alliance) | TBA |

Premier Events may set their own thresholds; Regional Championships use the same numbers as other events (Team Update
values). The code must keep these as config values, not literals, because Championship values are TBA.

SWARM math **[est]**: 2 robots x (LEAVE 3 + TELEOP PARK 5) = 16 exactly, so one missed TELEOP PARK loses the RP unless an
AUTO PARK covers it. Both robots doing LEAVE + AUTO PARK + TELEOP PARK = 26, a 10-point margin. **Recommendation:** the
planner treats AUTO PARK as worth more than 5 points when the partner has no AUTO PARK.

### 2.2 FLOWER scoring rules in detail [M 10.5.2, G410, G418]

- Scoring volume: between the top ring and the middle ring. A ball scores when at least partly inside it.
- NECTAR may not enter a FLOWER scoring volume until the last 60 s: **MAJOR FOUL per NECTAR** (G410). 10.5.2 says
  FLOWER scoring cannot begin before 1:00 for the same reason.
- Robots may only enter balls through the **top** and remove only **POLLEN** through the **bottom** (G418). NECTAR may never
  be removed.
- G418 STRATEGIC examples (MAJOR + YELLOW): pulling POLLEN through the side, grabbing and shaking a FLOWER, forcing
  NECTAR out of the middle ring, ramming the wall to knock a ball loose, **holding NECTAR against the pipes to make it
  count**. Not violations: touching the FLOWER or its balls while entering or removing legally.
- Ownership and the bonus are per FLOWER; the manual sets no limit on how many FLOWERs one alliance can own [M].
- Humans may never score into a FLOWER or HIVE (G427).

### 2.3 Can Queen Bee SHOOT a ball into a FLOWER in endgame? (the shot solver's question)

**Answer: not confirmed legal. Do not count on it; ask the official Q&A.** Rule text:

- **10.5.2** says placing elements into the top of the FLOWER is "the only allowable way to score" [M].
- **G418** says robots may "only enter POLLEN and NECTAR into the top" of a FLOWER [M].
- The word LAUNCH appears in the manual only for the HIVE (10.5.1, G417). No rule mentions launching or shooting into a
  FLOWER, for or against [M, searched].
- Glossary LAUNCH (via `research/01` [M]) covers shooting into the air, propelling across the floor, or forceful throws.

My reading **[est]**: a long-range shot is a LAUNCH, not "placing", so it is at best unclear whether it scores. A short
lob from a robot seated against the FLOWER (concept H's `LOB_SEAT`, `concepts/concept-H.md` lines 713 to 716,
`proposal/h/spec-shooter.md` section 11) enters through the top and is closer to "placing", but it still uses the
shooter. Also, the top opening is only about 4 in for a 3.6 in NECTAR (about 5 mm radial margin), and the lob needs
about +/-0.4% speed (concept H item 12), so it is a precision move even if legal.

**Recommendation for the code:**

1. The shot solver supports a FLOWER target type only for the seated lob, behind a config switch
   `FLOWER_LOB_ENABLED = false` (**[VERIFY Q&A]**). No long-range FLOWER shots at all.
2. NECTAR-into-FLOWER (lob or the tool) is hard-locked until 60 s remain plus the timing margin (section 1), because a
   mistake costs a MAJOR FOUL per NECTAR.
3. Add to the Q&A list (section 11): "Does a NECTAR LAUNCHED by a robot that is touching the FLOWER, entering through the
   top opening, count as placed under 10.5.2?" and the open "empty FLOWER" question.

---

## 3. Game pieces [M 9.8, 10.3; 3P for mass]

| Property | POLLEN | NECTAR | Source |
|---|---|---|---|
| Diameter | about 2.8 in (71.1 mm) | about 3.6 in (91.4 mm) | [M 9.8] |
| Size spread | sizes vary a little and balls are not perfectly round | same | [M 9.8] **[VERIFY: measure 10 of each, new and worn]** |
| Material | polyethylene ball (Gopher ResisDent) | same | [M 9.8, research/01] |
| Color | yellow (am-5851) | red and blue (am-5852) | [M] |
| Mass | about 25 g | about 41 to 45 g | [3P] trajectory simulator and vendor listing; **[VERIFY: weigh]** |
| Mass per frontal area | 0.631 g/cm^2 | 0.635 g/cm^2 | [est] from the [3P] masses: nearly equal, so drag slows both about the same; exit speed per range differs by under 0.5% (`research/09` 6.2) |
| Drag coefficient | Cd 0.5 assumed | same | [est] smooth sphere, sea-level air 1.204 kg/m^3 **[VERIFY: slow-motion video fit]** |
| Bounce, squish, grip | no official figure | no official figure | **[VERIFY: bounce, squeeze, and shot-video tests; procedures in the shot-model note]** |
| Count per match | 40 | 8 red + 8 blue | [M 9.8] |

Staging [M 10.3]:

- POLLEN: 4 in each of the 4 FLOWERs (16), 4 in each GARDEN (8), 4 pre-loads per robot (16).
- NECTAR: 3 in each alliance's starting up CELL (6); 5 in each ALLIANCE AREA (10), entered by humans.
- Pre-loads: in or on the robot, or on tiles fully on own side; the robot must touch exactly 4 (G304.G, 10.3.4).

---

## 4. Geometry table

All lengths in inches unless marked; field frame as in section 0. "CAD-meas" numbers come from the team's measurements
of the official field CAD (`FieldGeometry.java` constants, read-only) and the user's FLOWER measurements.

### 4.1 Field, zones, and start

| Item | Value | Source | Notes |
|---|---|---|---|
| Field inside size | 141.348 x 141.348 (manual: about 144) | [CAD-meas]; [M 9.2] | Use 141.348 for planning; manual tolerance +/- 1 in (9.1). |
| Tiles | 6 x 6, pitch 23.5 (manual: about 24), 0.59 thick | [CAD-meas]; [M 9.2] | Columns A to F along +x, rows 1 to 6 along +y. |
| Center line | x = 70.674 | derived | Red half x < 70.674 (columns A to C). |
| Wall top | 11.437 above tile | [CAD-meas] | Wall sensors must look below this. |
| Red LOADING ZONE | x 0 to 11.0 (FAC) or 11.573 (CAD outer tape edge), y 94.584 to 117.274 (tile A5) | [FAC 3.4]; [CAD-meas] | Manual: about 23 x 11 (9.3). Plan PARK with the FAC 11 in depth (events check that). Blue is F2 by half-turn. |
| Red GARDEN | x 0.574 to 23.264, y 0.574 to 2.574 (tile A1, audience wall) | [CAD-meas]; [M 9.3] | 4 POLLEN centers at x 1.40, 4.29, 7.18, 10.07; y 1.40. Blue GARDEN on F6, rear wall. |
| ALLIANCE AREA | about 97 wide x 54 deep, outside the field | [M 9.3] | Humans stage NECTAR here. |
| Start rules | Fully on own half; not attached; touching the perimeter wall; not touching or inside a FLOWER scoring volume; not in the LOADING ZONE; inside the 18 in start cube; touching exactly 4 pre-loads; motionless after INIT | [M G304.A to .H] | Penalty: match waits, else DISABLED. |
| Legal red start wall segments | red wall y 0 to 44.0, 50.6 to 94.5, 117.3 to 141.348; audience wall x 11.6 to 70.674 (clear of GARDEN balls); rear wall x 0 to 44.0, 50.6 to 70.674 | [est] `render/field_model.json` start_rules | Robot center about 9 in off the wall it touches (452 mm cube **[VERIFY CAD]**). |
| Placement order | In qualification matches, Red 1 / Blue 1 (the team nearer the audience) places its robot first | [M 10.3.2] | The partner may take the start pose Queen Bee wants: the planner needs 2 or more start options. |
| Current AUTO starts | R1 and R2: audience wall, x 35, heading -90; R3: red/rear corner, heading -90; R4: audience wall, x 52, heading 90 | `proposal/autos-draft.json` | Draft; nothing driven yet. |

### 4.2 HIVE [M 9.6, 9.9; FAC 1.13; TU01; CAD-meas]

| Item | Value | Source | Notes for the shot solver |
|---|---|---|---|
| Frame footprint | 49.466 wide (x) x 38.944 deep (y), centered on the field: x 45.941 to 95.407, y 51.202 to 90.146 | [M 9.6] about 49.46 x 38.95; [CAD-meas] | Path keep-out; foot bars 2.148 tall; legs lean inward. |
| HIVEs | Red and blue HIVE share the frame; axes 25.5 apart: red axis x 57.924, blue x 83.424 | [CAD-meas], manual Fig 9-10 | The red HIVE sits on the red half. |
| Pivot axle | z 43.95, on the plane y = 70.674 | [M 9.6]; [CAD-meas] | Bi-stable seesaw about an axis parallel to x. |
| CELLs per HIVE | 2, about 18.8 apart | [M 9.6] | One up, one down. |
| CELL opening | about 20 wide x 14 tall x 12 deep (CAD width 20.03) | [M 9.6]; [CAD-meas] | Opening tilted 30 deg from horizontal and faces **away from the pivot plane** (out toward the audience or rear wall). Shoot from that side. |
| Up CELL opening bottom (lip) | 53.5 +/- 0.5 above tiles | [FAC 1.13] | Ball must clear this lip; it is the main "rim" constraint. |
| Up CELL aim point (opening center) | z 58.254, 16.518 out from the pivot plane. Red audience CELL: (57.924, 54.156, 58.254); red rear CELL: (57.924, 87.192, 58.254) | [CAD-meas] | Blue CELLs at x 83.424. |
| Opening shape | 14 at the peak, about 7.6 at the sides (not a rectangle) | [3P] trajectory simulator **[VERIFY with FIELD-OFFICIAL]** | Matters for off-center shots. |
| Vertical window for a descending ball | about 12.1 in seen along the descent; ball-center margin about +/-107 mm (NECTAR) and +/-117 mm (POLLEN) | `research/09` 6.3 [est] | Effective aperture = 14 x cos(descent - 30 deg); aim for a descent near 30 to 40 deg. |
| Backboard | **None in the manual.** The CELL is a 12 in deep cup; there is no backboard or separate rim beyond the opening edges | [M 9.6, searched] **[VERIFY with FIELD-OFFICIAL]** | A ball that hits the cell's outside faces on purpose is a G417 violation; honest misses are not. |
| Lowest HIVE point | 30.652 (rim of a down CELL) | [M TU01: 30.6]; [CAD-meas] | Robot max height 29 in (R105) fits under, but legs leave only about a 19 in lane on one half. |
| Up/down sides at the start | Red up CELL on the **audience** side; blue up CELL on the **rear** side. The down CELL is the one aimed at a FLOWER | [M 10.3]; [EFG 11.1] | After every TIP the up CELL switches side (audience <-> rear). |
| Tip swing | 60 deg about the axle | [CAD-meas] | Swing and settle time **[VERIFY]**: planning 0.6 s swing, 1.5 s settle. |
| AprilTags | 36h11, 3.25 in, 4 per CELL on the CELL bottom face, facing down. IDs: red rear 30 to 33, red audience 34 to 37, blue audience 38 to 41, blue rear 42 to 45 | [M 9.9] | Tag row height tells up (z 49.791) from down (z 35.522) [CAD-meas]. Tag x offsets -6.5, -2.75, 2.75, 6.5. |

### 4.3 FLOWER [M 9.7; FAC 1.7; CAD-meas]

| Item | Value | Source | Notes |
|---|---|---|---|
| Count and place | 4, one per wall. Centers (POLLEN stack axis): red wall (2.634, 47.281), rear (47.281, 138.714), blue wall (138.714, 94.067), audience (94.067, 2.634) | [CAD-meas] | Red half: red-wall and rear FLOWERs; blue half: blue-wall and audience. FLOWERs are neutral: either alliance may own any. |
| Top opening | about 4.0 diameter at z 21.5 (+/- 0.25) | [M 9.7]; [FAC 1.7] | NECTAR 3.6: about 0.2 in (5 mm) radial margin. |
| Backstop | about 1.25 tall, on the wall side, top at about z 22.75 | [M 9.7] | Guides balls in; a lob should land toward it (concept H decision 21). |
| Retrieval Opening (bottom) | about 3.55 tall x 3.57 deep, measured from the base plate top | [M 9.7]; [TU13] item 5 | POLLEN may leave only here (G418). |
| Base plate top | 8.993 mm (0.354) above tile | [CAD-meas, user 2026-12-11] | `render/field_model.json` still says 0.43; **use 0.354** [VERIFY with FIELD-OFFICIAL]. |
| Middle ring underside | 99.163 mm (3.904) above tile | [CAD-meas, user] | Model says 3.55; **use 3.904**. Ring top about 4.3 **[VERIFY]**. |
| Lower ring | about 0.4 tall, about 2.79 hole | [M 9.7] | |
| Scoring volume | between the top ring and the middle ring, about z 3.9 to 21.5 | [M 10.5.2]; [est] heights | Official "FLOWER scoring volume" Onshape model exists (field page); use FLOWER-OFFICIAL.md when it lands. |
| Structure | 4 HIPS pipes join the upper and middle rings | [M 9.7] | Holding NECTAR against the pipes to make it score is STRATEGIC (G418.H). |
| Base plate | 4.871 deep (from wall gap 0.162) x 5.95 along the wall | [CAD-meas] | What the robot bumps when docking. |
| Wall bracket | sticks out 1.67, 6.67 long, z 11.437 to 11.837 | [CAD-meas] | |
| Starting stack | 4 POLLEN, bottom one in the Retrieval Opening | [M 10.3] | **[est]** with base plate 0.354 and 2.8 in balls: POLLEN 1 spans z 0.35 to 3.15 (below the middle ring, does **not** score), POLLEN 2 to 4 span 3.15 to 11.55 and are at least partly in the volume, so **3 POLLEN score** in an untouched FLOWER [VERIFY on the team's real FLOWER]. |
| Room on top | stack top about 11.55; top opening 21.5: about 2 NECTAR fit fully, a 3rd would stick up past the opening | [est] **[VERIFY on the real FLOWER]** | A full FLOWER cannot take more balls, so a stack topped with own NECTAR cannot be stolen by adding NECTAR (see 6.3). |

### 4.4 Robot size limits that touch the game model [M R102, R105, G416]

- Start: 18 x 18 x 18 in cube (pre-loads may stick out).
- In play: 18 x 24 in footprint, 29 in tall, limited mechanically, not by software (R105.B). Concept H in play is
  602.3 x 452 mm, top 689.9 mm (`concepts/concept-H.md`).

---

## 5. HIVE tip model (not in the manual; set by field calibration) [EFG 12; FAC 2.3 to 2.6]

| Up CELL holds | Add | Result | Requirement |
|---|---|---|---|
| 3 NECTAR + 1 POLLEN | 2nd POLLEN tossed in | No tip | Necessary |
| 3 NECTAR + 2 POLLEN | 3rd POLLEN placed gently | Tip | Preferred |
| 3 NECTAR + 2 POLLEN | 3rd POLLEN tossed in | Tip | Necessary |
| 6 POLLEN | 7th tossed in | No tip | Necessary |
| 7 POLLEN | 8th placed gently | Tip | Preferred |
| 7 POLLEN | 8th tossed in | Tip | Necessary |

Model for the planner (same as the StarterBot `GameRules`, all VERIFY there too):

- Threshold: **8 POLLEN-equivalents**. NECTAR = **5/3 POLLEN** (the lower bound; the calibration allows up to 2).
- The starting up CELL holds 3 NECTAR (= 5 equivalents), so it **tips on the 3rd POLLEN**. Every later up CELL starts
  empty and needs **8 POLLEN** (or a mix: for example 3 NECTAR + 3 POLLEN).
- G407 caps a robot at 4 balls, so **no single volley tips an empty CELL**; each later TIP needs two volleys (one robot
  twice, or both robots). The last ball should arrive with speed ("tossed in"), because field calibration varies.
- Where balls sit in the cell matters, not just mass (EFG note) **[VERIFY on a practice field]**.
- After a TIP: the other CELL comes up on the opposite side of the HIVE; the CELL that went down dumps everything under
  itself (the first TIP also dumps the 3 staged NECTAR). Spill reach about 40 in from the pivot line, 6 in margin, 1.0 s
  fall window (StarterBot values, all guesses **[VERIFY]**).
- 10.5.1 box: shooting at the down CELL while the HIVE is tipping may disrupt the tip; pause firing until the new up CELL
  is steady (fire gate "HIVE not mid-tip").

---

## 6. Planner value model [est, from the rules above]

These are expected-value numbers the AUTO planner (Mode 1) and TeleOp auto-score can start from. All are estimates to
tune in the match simulator.

### 6.1 Points per ball

| Use of one ball | Points | Why |
|---|---|---|
| POLLEN into the starting up CELL (AUTO) | about 6.7 | 20 / 3 balls |
| POLLEN toward a later TIP | 2.5 | 20 / 8 |
| NECTAR toward a later TIP | 4.2 (up to 5.0) | 20 x 5/3 / 8 (calibration allows 2/8) |
| Any ball left in the final up CELL at 0:00 | 2 | 10.5.1; balls in a CELL that later tips do not count |
| Ball in own GARDEN | 1 | 10.5.3; worth less than any HIVE use |
| First own NECTAR in an untouched FLOWER (endgame) | about 13 | owner 2 x (3 POLLEN + 1 NECTAR) + bottom bonus 5 [est: 3 POLLEN in the volume] |
| First own NECTAR in an emptied FLOWER | 7 | owner 2 + bonus 5 |
| Each extra ball in a FLOWER we own | 2 | 10.5.2 |
| Each TIP also gives | +1 human NECTAR (up to 5) | G426.A; more balls to cycle |

### 6.2 What this means for the planner

1. **The game is a TIP race** (`research/01` section 9: top alliances 8 to 13 TIPs, almost no FLOWER points). TIPs
   dominate until the last 60 s. NECTAR is the best HIVE ball (4.2 vs 2.5 per ball), so fire NECTAR first in a volley
   (concept H already does).
2. **AUTO:** TIP the staged CELL with 3 pre-loads at once (20 points for 3 balls), gather 8 more (GARDEN, FLOWER bottoms,
   spill) for TIP 2, then LEAVE and AUTO PARK. Stay on own half (G402). No FLOWER scoring in AUTO (G410 blocks NECTAR;
   POLLEN alone scores nothing without an owner).
3. **Depollinating a FLOWER** (taking its 4 POLLEN) moves about 10 points of TIP value into the HIVE but cuts that
   FLOWER's later value from about 13 to 7 for a first NECTAR. Either alliance may depollinate any FLOWER, so untouched
   FLOWERs on our half are not safe for later.
4. **Endgame FLOWER:** a first own NECTAR in an untouched FLOWER (about 13) beats any single HIVE ball (at most 5). But
   the opponent can take ownership by putting its NECTAR on top. Counter **[est]**: fill the FLOWER so no more balls
   fit (about 2 NECTAR on 3 POLLEN, section 4.3), or claim it in the last seconds before PARK. Both need the real FLOWER
   test **[VERIFY]**.
5. **Balls in the final up CELL** are worth 2 each only if the CELL does not tip after them. In the last about 15 s, if
   a TIP cannot be completed, a short volley still banks 2 per ball. If a TIP can be completed, it is worth 20 and
   resets the cell.
6. **SWARM RP:** protect TELEOP PARK time (both robots). AUTO PARK is the SWARM insurance.
7. **POLLINATOR RPs at 4 and 7 alliance TIPs:** the planner counts alliance TIPs (ours plus the partner's, seen by tag
   height) and values the 4th and 7th TIP higher in qualification matches.

---

## 7. Possession and control limits [M G407, G408, G409, G411, Glossary]

| Rule | Limit | Penalty | Code interlock |
|---|---|---|---|
| G407 | Never CONTROL more than **4** balls, POLLEN and NECTAR together. CONTROL includes balls supported by, stuck in, on, or under the robot, herded with a flat or concave face, and balls touching the robot **through other balls** (Glossary, TU13 note). Not CONTROL: bulldozing, deflecting, launched balls no longer touching. A brief 5th quickly reversed is likely not STRATEGIC; 6+ moved to score, or repeated 5s, are | VERBAL; MAJOR + YELLOW if STRATEGIC | Hard count; intake stops and reverses at 4; the shovel FLOWER tool counts the whole stack it lifts (onboard + FLOWER stack of 4 or fewer, so "empty only"). |
| G408 | Never CONTROL the **opponent's NECTAR**; an auto-reject sorter does not excuse repeats | VERBAL; YELLOW if STRATEGIC | Color check before the ball is fully on board; refuse, do not eject out of the field (G405). |
| G409 | Do not catch or deflect balls falling from a TIPPED HIVE until they touch something else. Repeatedly waiting under the HIVE to collect, or a wide-open top, is STRATEGIC | VERBAL; YELLOW if STRATEGIC | Stay out of the spill zone during the fall window; sloped top sheds balls. |
| G411 | Do not deny the opponent access to more than 8 balls (corralling, including in the GARDEN) | VERBAL; MAJOR + YELLOW if STRATEGIC | Planner never parks on piles. |
| G405 | No deliberate ejection out of the field | MAJOR per ball | Reject wrong NECTAR toward the field, low speed. |
| G418 | Remove only POLLEN, only from the FLOWER bottom | VERBAL; MAJOR + YELLOW if STRATEGIC | Shovel only in the Retrieval Opening; webcam NECTAR abort. |

---

## 8. Launching and shooting zone rules

- **No launch zones, no launch-speed limit, no protected zones** anywhere in TU13 [M, searched; TU13]. Queen Bee may shoot
  from anywhere on the field, moving or still, in AUTO (own half priority) and TELEOP.
- LAUNCHING into the up CELL is the only allowed way to TIP (10.5.1, G417). G417 STRATEGIC: ramming the frame, shooting at
  a CELL's bottom, side, or top faces on purpose, **launching at the opponent's HIVE to impede its TIP**, or touching the
  HIVE with a held ball. Honest misses and accidental bumps are not STRATEGIC.
- Shooting into the opponent's up CELL is not banned as such ([3P] Control Scout), but it helps them TIP and G417.D
  forbids using it to impede. **The solver targets only our own HIVE's up CELL.**
- G412: the robot must not be an undue hazard; misses that leave the field during real scoring attempts are not G405
  (`research/01` section 7).
- Pause firing while the HIVE is mid-tip (10.5.1 box).
- G403 and G404: no firing or any powered motion in the transition or after 0:00. The flywheel stops at 0:30 AUTO end and
  at 0:00.
- AUTO: G402 gives each alliance priority on its own half; crossing is risky (MAJOR per match). Team margin: whole robot
  0.5 in or more from x = 70.674 in AUTO (StarterBot `AutoPlanning`, a team rule stricter than the manual).

---

## 9. What partners and opponents may do (blocking and defense)

| Situation | Allowed? | Rule |
|---|---|---|
| Opponent robot blocks our shot lane or sits between us and the HIVE | Allowed. No rule bans blocking a shot | [M, searched]; [3P] Control Scout |
| Opponent pins Queen Bee | Up to 3 s; ends at 2 ft separation for 3 s, either robot moving 2 ft from the start point for 3 s, or the pinner being pinned | G421: MAJOR, plus MAJOR every 3 s |
| Heavy contact, defense | Allowed; the manual calls the game highly interactive; design to be robust. Damage to exposed parts in normal play is not a foul | G419 |
| Tipping, attaching, entangling a robot | Not allowed | G420 |
| Opponent takes POLLEN from "our" FLOWERs or GARDEN | Allowed: FLOWERs are neutral, GARDENs are not protected | 10.5.2, 10.5.3 |
| Opponent tops our FLOWER with its NECTAR (endgame) | Allowed: it becomes the owner | 10.5.2 |
| Opponent bumps us into a violation (for example knocking NECTAR in early) | The victim is excused; the forcer is penalized | G204 |
| AUTO: opponent enters our half | Penalized if it disrupts our AUTO (we have priority on our half) | G402 |
| Waiting near or under a HIVE | Allowed, but repeated catching is STRATEGIC | G409 |
| Humans | Enter only own NECTAR, only through the LOADING ZONE, touching the tile first, no tool; one per own TIP or all once 60 s or less remain. A drive team may not block a robot from scoring in a FLOWER (G425, per the TU13 text summary) | G426, G427, G425 |
| Partner | Shares the HIVE race and the LOADING ZONE. Both robots PARK in one 23 x 11 in zone | 10.5.4 |

Consequences for the code **[est]**: the shot solver must re-plan when the lane is blocked (fire gate waits, or the
planner moves); a pin timer in telemetry helps the driver see a 3 s pin; the endgame FLOWER plan must expect the
opponent to top a FLOWER.

---

## 10. Constants the code will carry (proposal for the generated config)

Marks follow the user's house style: **FIXED** (rule; change only on a manual or Q&A change), **MEASURE** (measure on
the field or bench), **VERIFY** (check before relying), **TUNE** (adjust by test).

| Name (proposed) | Value | Mark | Source |
|---|---|---|---|
| `AUTO_S`, `TRANSITION_S`, `TELEOP_S` | 30, 8, 120 | FIXED | 10.4 |
| `FLOWER_UNLOCK_REMAINING_S` | 60 | FIXED | G410 |
| `FLOWER_UNLOCK_MARGIN_S` | 1.0 | TUNE | [est] clock lag |
| `FINAL_CUE_REMAINING_S` | 20 | FIXED | Table 9-1 |
| `MAX_CONTROLLED` | 4 | FIXED | G407 |
| `POINTS_*` (LEAVE 3, PARK 5, TIP 20, CELL 2, BONUS 5, FLOWER 2, GARDEN 1, MINOR 5, MAJOR 20) | as listed | FIXED | Tables 10-2, 10-4 |
| `RP_SWARM_POINTS`, `RP_TIPS_1`, `RP_TIPS_2` | 16, 4, 7 | FIXED (Championship TBA) | Table 10-3 |
| `TIP_THRESHOLD_EQ`, `NECTAR_EQ` | 8, 5/3 | VERIFY | EFG 12, FAC 2.3 to 2.6 |
| `STAGED_NECTAR_IN_UP_CELL` | 3 | FIXED | 10.3 |
| `HUMAN_NECTAR` | 5 | FIXED | 10.3 |
| `POLLEN_D_MM`, `NECTAR_D_MM` | 71.1, 91.4 | MEASURE (spread) | 9.8 |
| `POLLEN_MASS_G`, `NECTAR_MASS_G` | 25, 43 | MEASURE | [3P] |
| `BALL_CD` | 0.5 | MEASURE (video fit) | [est] |
| `UP_CELL_LIP_Z_IN` | 53.5 | VERIFY (+/- 0.5) | FAC 1.13 |
| `UP_CELL_AIM_Z_IN`, `UP_CELL_AIM_OUT_IN` | 58.254, 16.518 | FIXED (CAD-meas) | team measurement |
| `CELL_TILT_DEG`, `CELL_OPENING_IN` | 30; 20.03 x 14 x 12 | FIXED (CAD-meas, manual) | 9.6 |
| `HIVE_AXIS_X_IN` (red, blue) | 57.924, 83.424 | FIXED (CAD-meas) | team measurement |
| `FLOWER_TOP_Z_IN`, `FLOWER_TOP_D_IN` | 21.5, 4.0 | FIXED (+/- 0.25) | 9.7, FAC 1.7 |
| `FLOWER_PLATE_TOP_MM`, `FLOWER_MID_RING_UNDER_MM` | 8.993, 99.163 | VERIFY (FIELD-OFFICIAL) | user CAD measurement |
| `FLOWER_SCORING_POLLEN_AT_START` | 3 | VERIFY (real FLOWER) | [est] |
| `FLOWER_LOB_ENABLED` | false | VERIFY (Q&A) | section 2.3 |
| `TIP_SWING_S`, `TIP_SETTLE_S`, `SPILL_FALL_S` | 0.6, 1.5, 1.0 | MEASURE | [est] |
| `AUTO_CENTER_MARGIN_IN` | 0.5 | TUNE (team rule) | StarterBot |

The field geometry should come from the same CAD-fed config the user asked for (one config generated from the CAD
files). The Kinetic field view and POIs would read the same values through the public `com.kinetic` API
**[VERIFY against INTEGRATION.md]**; nothing Queen Bee-specific goes into Kinetic.

**Public repo rule:** the numbers above may be committed; the official field CAD, `render/field_model.json`,
`render/flower_model.json`, and any mesh or model derived from the CAD may not. The generated config carries plain
numbers with source tags only.

---

## 11. Open questions for the official Q&A (ask with a student account)

New for the code (add to the list in `research/12-rules-checklist.md` section 7):

1. **FLOWER lob:** does a NECTAR launched by a robot that is touching the FLOWER, entering through the top opening,
   count as "placing" under 10.5.2? (Blocks `FLOWER_LOB_ENABLED`.)
2. **Empty FLOWER:** after all 4 POLLEN are removed, does a NECTAR resting in the middle ring count as at least partly in
   the scoring volume? (concept H open item 10.)
3. **POLLEN before 1:00:** 10.5.2 says FLOWER scoring cannot begin before 1:00 by reference to G410, but G410 names only NECTAR.
   May POLLEN be entered into a FLOWER before 1:00, and does it count at the end?
4. **Shovel lift (still open from TU13 check):** does lifting the FLOWER stack 25 to 30 mm to pull POLLEN count as
   meddling under G418?

Still open from earlier research: Q&A items 1 to 9 in `research/12-rules-checklist.md` section 7 (turret legality,
LED count, telemetry under R704.D, LOADING ZONE pickup, and others).

---

## 12. Key recommendations (summary)

1. Model the game as a TIP race with a FLOWER endgame: TIP = 20, threshold 8 POLLEN-equivalents, NECTAR = 5/3, the
   staged first CELL tips on 3 POLLEN, every later TIP needs two 4-ball volleys.
2. Shot solver targets: **own HIVE up CELL only** (aim z 58.254, lip 53.5, opening faces away from the pivot plane,
   tilted 30 deg; target flips side after each TIP). FLOWER lob only behind a default-off switch until Q&A.
3. Hard interlocks: 4-ball count (G407), own-NECTAR only (G408), NECTAR-to-FLOWER lock until 60 s remain plus margin
   (G410), no motion in the transition or after 0:00 (G403, G404), own half in AUTO with a 0.5 in margin (G402), no firing
   while the HIVE is mid-tip, stay out of the spill zone during the fall window (G409).
4. Measure before trusting: ball mass and size spread, Cd, bounce and squish, tip swing and settle, FLOWER stack
   heights and how many balls fit (on the team's real FLOWER), and re-check geometry against FIELD-OFFICIAL.md when it
   lands.
5. Protect SWARM (both robots LEAVE and PARK; AUTO PARK as insurance) and weight the 4th and 7th alliance TIP for the
   POLLINATOR RPs; keep RP thresholds as config (Championship TBA).
