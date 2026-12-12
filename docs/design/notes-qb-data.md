# Queen Bee data map: every number the code needs, where it comes from, and how it gets into the code

Design notes for the Queen Bee robot code (FTC team 38063, 2026-27 BIOBUZZ, concept H). Written 2026-12-11.
No code yet. This file maps each robot number to its source in the CAD and proposal files, says how settled it
is, and proposes the generator that turns them into one Java config class plus a JSON copy.

**Marks.** [VERIFY] = not measured or not confirmed (check on the part or the robot). [est] = an estimate.
[VERIFY against INTEGRATION.md] = a Kinetic assumption; the Kinetic session's answer file was not available
(the `queen-bee/` folder does not exist yet), so no Kinetic fact here is confirmed.

**Status words** (one per row):

| Status | Meaning |
|---|---|
| FINAL | A user decision or a catalog fact that the CAD already carries. Changes only if the user reopens it. |
| LAYOUT | In the stage-1 layout CAD (2026-12-11). Expect moves of a few mm in stages 2 to 4 (holes, lightening, fillets). |
| CHANGING | An open decision, a pending bench test, or a redesign in progress. Do not hard-code. |
| STALE | A source that disagrees with a newer one. Listed so nobody copies it. |

**Robot frame** (every CAD file and this note): origin on the floor at the footprint center, +x forward (the
intake end), +y left, +z up, mm and deg. Angles are counterclockwise seen from above. **Turret 0 shoots -x**
(backward), so the shot heading in the robot frame is 180 deg + turret angle (`shooter_parts.turret_matrix`
rotates counterclockwise about the axis at (-100, 0)).

**Which source wins.** Newest first: the layout CAD (`cad/assemblies/*.py`, `cad/test/layout/clashes.json`,
`cad/LAYOUT-REPORT.md`, `cad/WIRING-PLAN.md`), then the user's decisions in memory, then `concepts/concept-H.md`,
then `concepts/concept-H.json` (last written 2026-12-10 20:19, before the layout stage), then
`proposal/h/spec-*.md` (2026-12-09 and 2026-12-10, with an "integrated values" header that already defers to
concept H). The old proposal files (`proposal/sensors.json`, `controls.json`, `autos-draft.json`) predate concept
H and hold no hardware number the code should take.

**A draft already exists.** `code/QueenBee/TeamCode/.../queenbee/config/QueenBeeConstants.java` (858 lines),
`HardwareNames.java`, `ports.md`, and `robot-config/QueenBee.xml` were hand-written on 2026-12-09 and 2026-12-10.
Several of their numbers are now STALE (section 14). The generator below replaces their geometry and port parts;
their hand-tuned parts move to a separate tuning class.

---

## 1. Drive base

| Value | Number | Source (file, key) | Status |
|---|---|---|---|
| Wheel | goBILDA GripForce mecanum, 104 mm, 40 mm wide | `cad/assemblies/drive_corner_fl.py` `DEFAULTS.wheel_d`, `wheel_w` | FINAL (part); effective rolling diameter [VERIFY: measure under load] |
| Wheel centers | front x +65, rear x -160, y +/-188, axle z 52 | `drive_corner_fl.py` `DEFAULTS.axle` (65, 188, 52); `drive_parts.py` `rear_axle` (-160, 52) | LAYOUT |
| Wheelbase, track | 225 mm, 376 mm | derived from the wheel centers; `concept-H.md` section 1 | LAYOUT |
| Wheel-pattern center | (-47.5, 0) | derived: the mid-point of the 4 wheels | LAYOUT. **Note:** it is 47.5 mm behind the robot origin. A mecanum robot spins about this point, so a turn in place moves the footprint center on a 47.5 mm circle. Kinematics and the simulator must use the wheel positions, not a centered box. |
| Roller pattern | "X" (the wheels swap hand on the mirrored side) | `drive.py` docstring | FINAL; [VERIFY on the assembled robot: rollers form an X seen from above] |
| Drive motors | 4 x goBILDA 5203-2402-0019, 19.2:1, 312 rpm free | `concept-H.json` `actuators` Drive FL to BR | FINAL (user: 312 rpm, confirm after weighing) |
| Motor to wheel | 1:1, HTD5 24T:24T; belt 72T front, 55T rear | `drive_corner_fl.py` `DEFAULTS.belt_teeth`; `drive_parts.py` `REAR_BELT_TEETH` | LAYOUT |
| Drive encoders | not wired (Pinpoint does odometry); 537.7 counts per output turn if ever used [VERIFY goBILDA] | `WIRING-PLAN.md` section 2 "Free ports" | FINAL |
| Free speed | 312 x pi x 0.104 / 60 = 1.70 m/s (66.9 in/s) | derived | [est] (real top speed about 80 to 85% of free [est]) |
| TeleOp acceleration caps | 0.328 g lift down, 0.284 g lift up | user decision U-6 (memory, 2026-12-11); `LAYOUT-REPORT.md` section 15 | FINAL as a ceiling; recheck when the mass settles |
| Static tip thresholds | stowed 0.457 g forward, 0.783 g rear, 1.02 g sideways; deployed 0.358, 0.716, 0.895 g | `LAYOUT-REPORT.md` section 8 | LAYOUT [est] (from the CAD CG) |

## 2. Odometry and IMU

| Value | Number | Source (file, key) | Status |
|---|---|---|---|
| Pinpoint computer | goBILDA 3110-0002-0002, flat on the belly at (-167, -80, z 15), CH I2C 3 | `electronics.py` `PINPOINT_C`; `WIRING-PLAN.md` CH I2C3 | LAYOUT |
| Pods | 2 x goBILDA 4-bar pod (3110-0001-0002); Pinpoint resolution preset for the 4-bar pod [VERIFY the preset name in the Pinpoint driver] | `drive.py` comment at `POD_FWD_C` | FINAL (part) |
| Forward (X) pod | wheel at (-115.25, -84); footprint center (-120, -84) | `drive.py` `POD_FWD_C` and its comment | CHANGING: R19 (b) moves both pods onto a rigid chassis member (`cad/STAGE2-PLAN.md` DRV-30/31) |
| Strafe (Y) pod | wheel at (-195, 0) | `drive.py` `POD_STRAFE_WHEEL` | CHANGING (same R19 (b)) |
| Pinpoint offsets (goBILDA convention, tracking point = robot origin) | X pod offset **-84 mm** (forward pod's left offset), Y pod offset **-195 mm** (strafe pod's forward offset) | `concept-H.json` `extrinsics.pinpoint_pods.x_pod_offset_mm`, `y_pod_offset_mm`; CAD agrees | CHANGING; then MEASURE on the robot (spin test) |
| Pod encoder directions | unknown | none | [VERIFY on the robot] |
| Control Hub IMU | mounted vertical on the left, outboard face at y +140, turned 180 deg (HUB_FLIP) so its servo and USB edge is on top. So **USB faces UP, logo faces RIGHT (-y)** | `electronics.py` `CH`, `HUB_FLIP`, `hub_frame()` | LAYOUT; [VERIFY on the hub before the first run] |
| IMU chip | the draft config says BHI260AP | `robot-config/QueenBee.xml` (draft) | [VERIFY which IMU this Control Hub has] |

## 3. Turret

| Value | Number | Source (file, key) | Status |
|---|---|---|---|
| Bearing and ring | goBILDA 3208-0004-0001 Gear-Driven Turret, 176T MOD 0.8 ring, 105 mm bore | `turret.py` docstring, `RING_PITCH_R` | FINAL |
| Axis | (x -100, y 0); housing bottom z 255 (+ lift) | `turret.py` `AX`, `Z_HOUSING` | LAYOUT |
| Drive | 2 x goBILDA 25-4 Super Speed 2000-0025-0004, continuous, 64T MOD 0.8 pinions at 135 deg (A, left) and 225 deg (B, right), mesh radius 96.0 | `turret.py` `PINION_DEG`, `MESH_R` | FINAL |
| Ratio | 176 / 64 = **2.75:1** | `turret.py` `RING_PITCH_R`, `PINION_PITCH_R` | FINAL |
| Speed | about 300 deg/s turret, 180 deg in 0.55 to 0.6 s | `spec-shooter.md` section 7 | [est]; [VERIFY on the bench] |
| Encoder | REV Through Bore V2 (REV-11-3174) on a third 64T gear at 0 deg, CH encoder 0, read through `frontLeft` | `turret.py` `ENC_DEG`; `concept-H.md` section 6 | FINAL (part) |
| Counts | 8192 per encoder turn [VERIFY for the V2] x 2.75 = **22,528 per turret turn, 62.58 per deg** | `spec-shooter.md` section 7 (written for the V1 REV-11-1271) | [VERIFY] |
| Hard stops | **-200 deg (ZERO stop) and +200 deg**, a floating shoe in a track (dog on the table pushes the shoe) | `turret.py` `STOP_DEG`, `STOP_TAB_DEG`; `build_concept_H.shoe_angle` | FINAL |
| Soft limits | +/-190 deg; idle tracking +/-185 deg; taper to 90 deg/s or less within 30 deg of a limit | `turret.py` `SOFT_DEG`; `spec-shooter.md` section 7; `concept-H.json` actuators Turret A | FINAL (limits); taper TUNE |
| Zeroing | turned by hand onto the -200 deg stop before AUTO; the code zeroes the encoder there in INIT with **no motion**; the AUTO zero carries to TeleOp in a static variable | user decision 16 (memory); `concept-H.json` sensors text | FINAL |
| Unknown-zero recovery | slow drive into the -200 deg stop after START only: command about 0.2 (45 to 60 deg/s), stall = under 30 counts in 0.15 s after 0.2 s of motion, accept within -200 +/-10 deg, timeout 2.5 s (8 s full sweep) | `concept-H.json` sensors text | TUNE |
| Cable wrap | 33-link printed ring chain (QB-WRAP-01) in the tray, r 67 to 112; the U moves 0.402 x the turret angle; 26 to 30 deg of spare chain past each hard stop; worst bends 40.1 deg (stop 42) and 9.6 deg (stop 12) | `LAYOUT-REPORT.md` section 12; `cad/CABLE-WRAP.md` | FINAL as a concept; the link is not detailed or print-tested yet. The hard stops, not the chain, are the travel limit. |
| Rotating parts | turret 1,391.6 g, CG (-107.2, -0.1, 277.8); shooter 1,840.8 g on top | `cad/test/layout/clashes.json` `mass.stowed.modules` | LAYOUT |

## 4. Shooter

### 4.1 Wheels, rollers, and drive train

| Value | Number | Source (file, key) | Status |
|---|---|---|---|
| Flywheel motor | goBILDA 5203-2402-0001 (1:1 gearbox, 6000 rpm free, 28 counts per motor turn), EH motor 0 and encoder 0; the only shooter motor | `concept-H.json` actuators; `spec-shooter.md` section 2 | FINAL |
| Motor to main shaft | **HTD5 16T on the motor, 24T on the main shaft, 45T belt: main = 2/3 x motor** (free 4000 rpm; **42 counts per main turn**) | `shooter.py` `pulley_motor` (3417-4008-0016), `pulley_main` (3417-4008-0024), `motor_belt` 45T | LAYOUT. **Conflict:** `spec-shooter.md` section 2 table says 1:1 18T:18T and its spin-up, energy, and 28-count numbers assume 1:1 (STALE); its own review-round-2 note and `concept-H.md` ("the 42-count encoder") agree with the CAD. Rerun the spin-up model at 16:24. |
| Main wheels | 2 x Gecko 72 mm, 30A durometer, 24 mm wide, 3613-0014-0072 on 1309 Sonic Hubs (R21 option b), \|y\| 5 to 35 | `shooter.py` `GECKO_W`, `GECKO_HUB_Y`, `R21`; `spec-shooter.md` section 2 | CHANGING: R21 (a) swaps in a REX-bore 72 mm Gecko (3613-4008-0072 [VERIFY SKU]) if it exists |
| Steel flywheel | 82 mm steel, 3628-0032-0082, y -52 to -46 (center -49), on its own hub (44 mm envelope [VERIFY SKU]) | `shooter.py` `FLY_Y`, `FLY_HUB_Y`, `FLY_HUB_D` | LAYOUT |
| Main shaft | 8 mm REX; at (x -172, z 399) stowed, turret 0, lift 0 (72 mm from the turret axis along the shot) | `shooter_parts.py` `SHAFT` | LAYOUT |
| Top roller | 3 x Gecko 48 mm (3613-4008-0048), 91 mm long, durometer [VERIFY], on 8 mm REX; rest at (x -52.8, z 420) stowed | `shooter.py` `ROLLER_HALF`, `ROLLER_XZ`; `spec-shooter.md` | LAYOUT |
| Roller drive | G1 36T (main) to G2 40T (stub K), MOD 0.8, center 30.4; belt 1 K to J 24T:24T 72T; belt 2 J to roller 24T:16T | `shooter.py` `G1_PD`, `G2_PD`; `spec-shooter.md` section 4 | LAYOUT |
| Ratios | roller rpm = **1.35 x main rpm**; surface ratio **0.900** (roller surface 10% slower, mild backspin). Swap pulley R: 18T gives 0.80, 14T gives 1.03 | `spec-shooter.md` section 4 | FINAL as designed; the spin it makes is [VERIFY on slow-motion video] |
| Inertia on the main shaft | 3.05e-4 kg m^2 (flywheel 1.65e-4, Geckos 0.70e-4, motor and pulleys 0.17e-4, roller 0.40e-4 x 1.35^2) + K and J 0.12e-4 | `spec-shooter.md` section 6 | [est]; recompute with the 16:24 belt (the motor side reflects x (24/16)^2 less) |
| Pinch gap | rest gap 61.0 mm (main radius 36 + roller radius 24 from 121 mm centers); float 0 to 27 mm (gap 61 to 88); POLLEN (71.1) is squeezed about 10 mm, NECTAR (91.4) lifts the roller about 20.4 mm (10 mm squeeze), at least 3.4 mm at the outer stop | `spec-shooter.md` sections 3.1 and 5 | LAYOUT; ball stiffness and the right squeeze are [VERIFY: bench squeeze test] |
| Float springs | 2 extension springs, about 0.45 N/mm and 10 N preload each (20 N, 0.9 N/mm total) | `spec-shooter.md` section 2 | CHANGING: the spring has no real home yet (`LAYOUT-REPORT.md` section 13); bench-set |
| Float angle | float arm turns 24.07 deg about J at float 27 | `shooter_parts.py` `FLOAT_DEG_27` | LAYOUT |
| Exit speed model | exit = 0.80 x main surface speed | `spec-shooter.md` section 10 | [VERIFY on the bench]; a TUNE input of the shot model |
| Spin-up, dip, recovery | idle about 1,500 rpm with a ball on board; NECTAR dip 6 to 12.5%, recovery 0.15 to 0.3 s; POLLEN dip too small to see with 42 counts | `spec-shooter.md` section 6; `concept-H.md` section 2.6 | [est] (1:1 model, see the conflict above) |

### 4.2 Hood

| Value | Number | Source (file, key) | Status |
|---|---|---|---|
| Launch angle range | **alpha 45 to 80 deg between printed hard stops**; stow and rest is 80 (gravity holds it); hood angle theta = 90 - alpha | `shooter_parts.py` `HOOD_STOW, HOOD_MIN = 80.0, 45.0`; `spec-shooter.md` 3.1 | FINAL |
| Soft limits | 46 to 79 deg | `concept-H.json` actuators Hood | FINAL |
| Actuator | Axon MINI MK2 (CH servo 2 via SPM ch 3, feedback CH analog 2), 26T pinion to a 104T-equivalent sector (pitch r 78), MOD 1.5 printed PC Black: **4:1**, so 35 deg of hood = 140 deg of servo, about 0.25 s end to end | `shooter.py` `SECTOR_R`, `PINION_XZ`; `spec-shooter.md` section 2 | LAYOUT; servo PWM-to-angle and feedback volts-to-angle maps are [VERIFY: calibrate] |
| Stall release | feedback more than 3 deg behind the command for 0.3 s: command the measured angle | `concept-H.json` actuators Hood | TUNE |
| Hood kinematics | carriage pivots on the main shaft; K at hood-local (30.4, 0), J at (150.4, 0); arm angle -14.66 deg at hood 80 | `shooter_parts.py` `HOOD_K`, `HOOD_J`, `PHI_STOW`, `hood_xz()` | LAYOUT; the generator should tabulate the ball contact and release point per hood angle from these (spec-shooter 3.2 has the older table) |
| Release height | z 425 to 446 lifted down, 577 to 600 raised (hood 80 to 45) | `concept-H.md` section 1 | LAYOUT |
| Shot reaction | about 5.4 N m on the hood, 69 N at the mesh | `spec-shooter.md` section 7 | [est]; [VERIFY on a bench shot] |

### 4.3 Ball path into the shooter

| Value | Number | Source | Status |
|---|---|---|---|
| Kicker exit | about 4.07 m/s at the column top (z about 247) | `concept-H.md` section 2.3; `spec-shooter.md` section 9 | [est] |
| Feed tube | ID 105, z 318 to 355 (+ lift); sprung throat flap rests 18 mm into the tube, folds to 9 mm for a NECTAR | `turret.py` `FEED_RO`, `FEED_Z1`; `shooter.py` flap notes | LAYOUT |
| Ball meets the main wheel | POLLEN about z 360, NECTAR z 343 to 360 (lift down) | `spec-shooter.md` section 5 | [est] |
| Lob (NECTAR into a FLOWER top) | indexer about 75% so the ball arrives at about 2.1 m/s; locked until 60 s remain (G410) | `spec-shooter.md` sections 9 and 11 | bench-gated stretch goal only (user) |

## 5. Indexer

| Value | Number | Source (file, key) | Status |
|---|---|---|---|
| Motor | goBILDA 5203-2402-0003, 3.7:1, 1,620 rpm, EH motor 3 and encoder 3; axis x along y -100, z 113, gearbox face x 12.5 | `indexer.py` docstring; `concept-H.md` 2.3 | LAYOUT (an old open item asked 13.7 vs 3.7; the CAD and concept use 3.7) |
| Drive train | 24T miter pair 1:1 to the lane shaft (x 42, z 113); MOD 0.8 1:1 to L1, L2, and E; 3M 16T:16T motor belt to the column shaft (y -66, z 60); belts to pinch C and the kicker | `indexer.py` `LANE_SHAFT`, `COL_SHAFT`, `P16` | LAYOUT |
| Ball speed | 4.07 m/s at every driven station (48 mm Geckos at 1,620 rpm) | `concept-H.md` 2.3 | FINAL as designed |
| Stations | L1 (70, z 99) floats 26; L2 (14, z 101) floats 26; E at 52 deg on the elbow floats 40.4; pinch C z 160 (16 float); kicker z 222.5 | `indexer.py` `KICK_Z`; `concept-H.md` 2.3 | LAYOUT |
| Lane and column | lane floor z 12, walls \|y\| 51.5 to 54.5; elbow R 130.5 about (-15, 142.5); column 100 x 100, x -147 to -47.5, top z 247 | `indexer.py` docstring, `TOP` | LAYOUT |
| Gate | 25-4 Super Speed on **CH servo 3 (plain 5 V port, not the SPM)**; spline at (-2, -55.5, 204.5); 34 mm crank, Scotch yoke, 68 mm finger stroke; **one full 360 deg crank turn per ball**; finger z 202 to 208 | `indexer.py` `GATE_SPLINE`, `CRANK_R`, `FINGER_Z` | LAYOUT. **Open:** the crank turns full circles, so the servo must run in continuous mode; the draft config declares a position `Servo`, and nothing senses the crank phase [VERIFY servo mode; choose timing or S2 edges for phase] |
| Escapement | rocker on the same crank clamps ball 2 (TPU pads \|y\| 28 to 37) before the finger clears ball 1 | `concept-H.md` 2.3 | LAYOUT; bench test |
| Cadence | about 0.35 s per POLLEN, about 0.5 s per NECTAR (recovery) | `concept-H.md` 2.6 | [est] until the gate bench test |
| Capacity | stages P1 under the gate (ball top z 201 for both sizes); 4-ball limit (G-rule), close the visor at 4 | `concept-H.md` 2.2 and 2.3 | FINAL (rule); counts are TUNE logic |
| S1 | REV Color Sensor V3, CH I2C 1 (0x52), outside the left lane wall at x 50, z 47.5, looking -y through a window; snap socket | `concept-H.json` sensors; `indexer.py` (S1 snap, IDX-08) | LAYOUT; color and distance thresholds TUNE |
| S2 | Adafruit 2168 IR break-beam across the column at (-134, +/-53, 150): emitter at -y, receiver at +y; receiver on CH digital 3 (pull-up) | `indexer.py` S2 mates; `WIRING-PLAN.md` CH D3 | LAYOUT. **Changing:** R16 (a) (user, 2026-12-11) moves the emitter power from CH digital 4 to a free Expansion Hub digital port; `wiring.py` still shows CH D4-5 |

## 6. Intake

| Value | Number | Source (file, key) | Status |
|---|---|---|---|
| Motor | goBILDA 5203-2402-0005, 5.2:1 (about 1,150 rpm), EH motor 2 and encoder 2; **fore-aft** (axis x) at (y 76, z of J) on a 4-screw sled | `intake.py` `MOTOR_AX`, `MOTOR_FACE_X`, `SLED_*` | FINAL (user decision 3) |
| Motor to jackshaft | 24T MOD 1 miter pair, 1:1 | `intake.py` docstring | FINAL |
| Jackshaft | J at (x 102, z 118.4) | `intake_parts.py` `J` (via `intake.py`) | LAYOUT |
| Roller drive | 20T on J to 40T on the roller, 57T belt, **2:1 down**; roller **575 rpm** | `intake.py` `RL_N1, RL_N2, RL_BELT_T` | LAYOUT; belt length [VERIFY stock] |
| Roller | 96 mm; ten 96 mm Geckos plus the right outer Gecko, two 96 mm mecanum ends; axle (166.21, 105.15) at rest on 65.56 mm arms | `intake.py` docstring, `A`, `RL_C` | LAYOUT |
| Roller surface speed | 575 x pi x 0.096 / 60 = 2.89 m/s | derived | [est] |
| Float | 0 to 26 mm on the compliant upper stop (yields above 35 N at about 4 N/mm), rigid end stop at 30 mm; down-springs 15 to 25 N | `concept-H.md` 2.2; `concept-H.json` `mass_plan.float_end` | LAYOUT; springs [VERIFY SKU] |
| Vectoring wheels | 2 x 48 mm Gecko per corner on vertical shafts at (102, +/-98), z 30 to 64, driven by miters from J | `intake.py` `VEC_Z`; `concept-H.md` 2.2 | LAYOUT; miter ratio [VERIFY: assumed 1:1] |
| Corner pockets | x 125 to 226, \|y\| 150 to 211, open to z 118 under the visor; back walls x 120 to 125 with 45 deg chamfers to (113, +/-138) | `concept-H.md` sections 1 and 2.2 | LAYOUT |
| Lip and ramp | lip x 128, 13 deg ramp to the z 12 floor; funnel walls (60, +/-53) to (88, +/-75) | `concept-H.md` 2.2 | LAYOUT |
| Visor | one rigid frame; Axon MINI MK2 on CH servo 4 (SPM ch 4), feedback CH analog 1; three heights: open (z 118 to 233), FLOWER (bottom edge z 80: POLLEN passes, NECTAR cannot), closed (z 3 to 118); travel 115 mm | `intake.py` `POSES`, docstring ("closed -115, FLOWER height -38"); `concept-H.md` 2.2 | CHANGING: the shovel makes the blade the visor's center panel (a 92 mm "mouse hole"); the visor linkage is still a CAD item, so servo positions are [VERIFY] |
| S3 | goBILDA laser 3124-0001-0001 (analog), CH analog 0; body center (111.5, 154, 40), lens face x 116, beam +x through a 12 mm window in the left pocket wall | `intake.py` `S3_C` | LAYOUT. STALE: `concept-H.json` `extrinsics.s3` (119, 160, 40). With the shovel, S3 no longer checks FLOWER balls; it stays a left-pocket ball sensor and close-wall stop |

## 7. Lift

| Value | Number | Source (file, key) | Status |
|---|---|---|---|
| Purpose | raises the whole turret module (turret, shooter, Limelight) 150 mm for higher release and the NECTAR lob; also changes the camera height | `lift.py` docstring | FINAL |
| Travel | 0 to **150 mm** between hard stops (TPU bottom pads, printed top stops); deck z 249 to 255 at 0 | `lift.py` `TRAVEL`, `Z_DECK` | FINAL |
| Rails | 2 x goBILDA Viper-Slide 240 mm (2500-0010-0240 [VERIFY]) at the rear, 2 printed guide posts at the front; 90% constant-force springs | `lift.py` docstring | LAYOUT |
| Motor | goBILDA 5203-2402-0014, 13.7:1, 435 rpm, EH motor 1 and encoder 1; at (x 50, z 230), axis y | `lift.py` `MOTOR_C`, `MOTOR_FACE_Y` | FINAL (part), LAYOUT (place) |
| Drive | HTD5 16T pulley (80 mm per turn), 97T belt in the plane y -142, idler at (50, 432.5) | `lift.py` `PULLEY_Y`, `BELT_Y`; `concept-H.md` 2.4 | LAYOUT |
| Counts | 384.5 counts per output turn [VERIFY goBILDA] / 80 mm = **4.81 counts per mm** | `spec-shooter.md` section 8 ("4.8 counts per mm") | [VERIFY] |
| Speed | 580 mm/s free; about 0.50 s for 150 mm at 70% and 3 m/s^2 | `concept-H.md` 2.4 | [est] |
| Holding | carried mass about 3.27 to 3.5 kg; springs leave about 3.2 N; about 2% of stall to hold | `concept-H.md` 2.4; `concept-H.json` `mass_plan.modules` "Lift-carried (H)" 3.538 kg | [est]; the generator should sum the CAD parts on the lift carrier |
| Zeroing | starts on the lower hard stop: zero in INIT with no move; re-home by a slow stall into the lower stop after START only | `concept-H.json` actuators Lift | FINAL |
| Soft limits | **conflict:** 2 to 148 mm (`concept-H.json` actuators Lift) vs 0 to 146 mm (`concept-H.md` 2.4 and the draft code); speed taper over the last 15 mm | both files | CHANGING: pick one (recommend 2 to 148: both ends off the stops) |
| Interlocks | raise only under 0.3 m/s drive speed; wait 0.2 s after a lift move before spinning up | `spec-shooter.md` section 8 | TUNE |

## 8. FLOWER shovel (gravity-ramp blade)

The swing-rake (`cad/assemblies/flower_tool.py`, 931 g, 2 servos) is **retired** by the user's decision
(2026-12-11 night) but is still in the CAD and in `concept-H.json`. The shovel is not in the CAD yet. Every
number below is CHANGING until the shovel is modeled and benched.

| Value | Number | Source | Status |
|---|---|---|---|
| Actuator | 1 x Axon MINI MK2 with feedback on **EH servo 0 (SPM ch 5) and EH analog 0** (the freed `flowerSwing` ports) | `proposal/h/flower-alt/gravity-ramp-shovel.md` part 11; `FLOWER-SHOVEL-EVAL.md` section 7 | FINAL (ports); placement open (servo and fork location, fix 1) |
| Freed ports | EH servo 1 (SPM ch 6) and EH analog 2 | same | FINAL |
| Linkage | 15 mm crank on a 4 mm hinge rod at about (x 222, z 7) with the visor closed; fork rocker on the servo horn | `gravity-ramp-shovel.md` parts 5, 9, 10 | CHANGING |
| Blade | 1.27 mm 5052 aluminum, 90 wide x 89 long, UHMW tape under, bead 6 mm behind the tip | `gravity-ramp-shovel.md` part 1 | CHANGING |
| Poses | STOW (blade vertical, the visor's center panel); INSERT (level, hard stop; underside z 11.73 on the old FLOWER model, tip at x 310); DRAIN = INSERT + tilt | `gravity-ramp-shovel.md` section on poses | CHANGING |
| Tilt | about 10 deg nominal, **tunable on a real field from about 4 to 16 deg without reprinting** (user requirement); 6.7 to 12.9 deg needed to start the stack | user (memory 2026-12-11); `FLOWER-SHOVEL-EVAL.md` section 1 | TUNE; bench test pending |
| FLOWER heights (user measured, official field CAD) | base plate top 8.993 mm over the tile (model 10.9); middle ring underside 99.163 mm (model 90.17) | user (memory 2026-12-11, FLOWER MEASURED) | FINAL measurements; they override `concepts/flower-H.json`, so the INSERT height and the tilt cap must be recomputed (about 9 mm more headroom under the ring) |
| Docking | nose-in (accepted), empty robot only (accepted); last 80 mm of the docking push at 0.2 to 0.25 m/s slides the blade under; lateral +/-10 mm, yaw +/-2 deg; depth set by a frame-mounted hard stop; `wallFront` is the depth check | `FLOWER-SHOVEL-EVAL.md` sections 3 and 7 | CHANGING |
| Timing | about 3.1 s per FLOWER (2.7 to 3.5); balls roll about 0.35 s each, all 4 drain in 1.3 to 2.0 s; recovery is a 6 mm back-creep (and a +/-2 deg dither only if the rules allow it) | `FLOWER-SHOVEL-EVAL.md` | [est] |
| Interlocks | visor moves only when the blade reads STOWED; blade deploys only when the visor reads CLOSED; hard 1:00 lock and webcam NECTAR abort kept | `gravity-ramp-shovel.md`; `FLOWER-SHOVEL-EVAL.md` | FINAL (logic) |

## 9. Cameras

### 9.1 Limelight 3A (on shooter side plate L, decision 8b)

| Value | Number | Source (file, key) | Status |
|---|---|---|---|
| Part | Limelight 3A (goBILDA 3122-0002-0001), CH USB 3.0, continuous-flex USB-C through both cable chains | `shooter.py` docstring; `WIRING-PLAN.md` CH USB3 | FINAL |
| Lens at turret 0, lift 0 | **(-99.9, 95.0, 424.9)** robot frame; relative to the turret axis **(+0.1, +95.0)** | `shooter.py` `ll_extrinsics()` (lens from the vendor STEP, `LL_LENS_LOCAL`) | LAYOUT. The user's "fixed 100 mm offset" is the camera body; the lens is 5 mm inboard, so the code constant is **95.0 mm** (`LAYOUT-REPORT.md` section 15) |
| Lens at lift 150 | z 574.9 | `ll_extrinsics()` `lens_lift150` | LAYOUT |
| Aim | yaw 180 deg at turret 0 (looks along the shot, -x), **pitch 36 deg up**, roll 90 deg: portrait, USB-C end down | `shooter.py` `LL_PITCH`, `ll_extrinsics()` | FINAL (decision 8b); image rotation setting [VERIFY in the Limelight UI] |
| Moves with | turret angle (about the axis at (-100, 0)) and lift height (+0 to +150 z) | `concept-H.json` `extrinsics.limelight.note` | FINAL |
| Fire rule | fire only with a recent Limelight fix | user decision 13 | FINAL; the age limit (ms) is TUNE |
| Sensor numbers | field of view, resolution, latency | not in the project files | [VERIFY from Limelight's docs] |

**Why this matters for the code.** The Limelight stores one fixed camera pose, but on Queen Bee the camera
moves with the turret and the lift. So the camera pose should be set in the Limelight UI relative to the
**turret frame at lift 0**, and the code should finish the chain itself each loop: field <- tag <- camera <-
turret (encoder angle) <- lift (encoder height) <- robot. If MegaTag2 is used, the heading it is fed must be the
camera's heading (robot heading + turret angle + 180 deg), not the robot's. [VERIFY the Limelight 3A FTC API: which
pose outputs it gives and whether the camera pose can change at run time.]

### 9.2 Front webcam

| Value | Number | Source | Status |
|---|---|---|---|
| Camera | front UVC webcam (global shutter), CH USB 2.0, name `Webcam 1` | `concept-H.json` sensors; `WIRING-PLAN.md` CH USB2 | SKU [VERIFY]; its STEP was held, so the CAD has only an envelope |
| Pose | body center (200, 0, 352), yaw 0, pitch 50 deg down | `concept-H.json` `extrinsics.webcam`; `chassis.py` `front_webcam` (envelope, bracket not designed) | CHANGING; lens position [VERIFY] |

## 10. Wall distance sensors

All four lenses sit on their side's midline (decision 6) and look straight out through open matte windows
(decision B7; the tubes are retired). `WALL_LENS` is the real optical axis (decision B8).

| Sensor | Part and port | Lens (x, y, z) | Beam | Window | Clean range | Source and status |
|---|---|---|---|---|---|---|
| `wallFront` | REV 2m Distance Sensor REV-31-1505, CH I2C 2 (0x52, alone on its bus) | (210, 0, 256) | +x | 15 mm | 253 mm | `chassis.py` `WALL_LENS["front"]`: LAYOUT; lens z [VERIFY against REV's drawing] |
| `wallLeft` | goBILDA laser 3124-0001-0001, analog, CH analog 3 | (0, 205, 256) | +y | 20 mm | 253 mm | `WALL_LENS["left"]`, in a pocket on the left sign dock (R7f): LAYOUT |
| `wallRight` | goBILDA 3124, analog, EH analog 1 | (0, -205, 256) | -y | 20 mm | 253 mm | `WALL_LENS["right"]`: LAYOUT |
| `wallRear` | goBILDA 3124, analog, EH analog 3 | (-210, 0, 153.5) | -x | 15 mm (user, 2026-12-11 night) | 280 mm | `WALL_LENS["rear"]`, inside the bee's thorax hexagon: LAYOUT; still needs a removal sled (fix item) |

- **Shield faces** are at x and y = +/-226, so the lens sits 16 mm (front, rear) and 21 mm (sides) inside the
  robot's outer face. Wall distance from the robot face = reading - inset; from the robot origin = reading + 210
  (or 205).
- **Cones:** 25 deg full (+/-12.5 deg) for both models; the emitter keep-out is 35 deg. Clean range is the
  distance at which the cone first reaches the perimeter wall top (front and sides, lens z 256) or a NECTAR top
  (rear, lens z 153.5). `proposal/h/sensor-shroud/SENSOR-SHROUD.md`; `LAYOUT-REPORT.md` decision B6.
- **Read scaling:** goBILDA analog 0 to 1000 mm over 0 to 3.3 V, linear (mm = V / 3.3 x 1000); REV 2m through
  the stock driver (5 to 200 cm listed, about 1.2 m in the default profile). `SENSOR-SHROUD.md` table. The 3.3 V
  full scale is [VERIFY on the bench] (hub analog inputs and the sensor's real output).
- **Filter (user decision):** use a reading only when the odometry-predicted wall distance is inside the clean
  range and the robot is near square to the wall; gate about +/-30 mm around the prediction [VERIFY on the
  bench]; reject readings much shorter than predicted (a ball or robot in the cone); median of 3 to 5. Tilt
  (about 6 deg down front and sides, 5.3 deg up rear, about 490 mm clean) only after bench test W1. All TUNE.
- **STALE:** `concept-H.json` `extrinsics.wall_*` (old off-midline points, 5 deg cones, 652 to 966 mm) and
  `concept-H.json` sensors text (12 mm holes, tubes).

## 11. Lights

| Value | Number | Source | Status |
|---|---|---|---|
| Part | goBILDA RGB Indicator 3118-0808-0002 (owned), the robot's only light; the optional Prism bar stays off | memory (BOM purchases 2026-12-11); `electronics.py` `driver_led` | FINAL |
| Port | CH servo 5, plain 5 V port (`led`), PWM; R613 | `WIRING-PLAN.md` CH S5 | FINAL |
| Place | under side top cover L at (x -34, y 182), tilted 25 deg with the cover | `electronics.py` `LED_XY`, `COVER_TILT` | LAYOUT (moved 4 mm toward -x for the wallLeft lift-out) |
| Color positions | off 0.0, red 0.277, orange 0.333, yellow 0.388, sage 0.444, green 0.500, azure 0.555, blue 0.611, indigo 0.666, violet 0.722, white 1.0 | the StarterBot's `BioBuzzConstants.Light` (marked "FIXED (goBILDA)"), read only | FINAL (vendor); [VERIFY against goBILDA's chart on the Queen Bee unit] |
| Rate | 5 Hz or slower | `concept-H.json` actuators Driver LED | FINAL (rule-driven); flash rates TUNE |
| Reserved | EH I2C 0 for a future light bar; EH servo 2 for the lights' plan B PWM | `concept-H.md` section 6 | reserved, not used |

## 12. Ports (every lead in concept-H, updated for the CAD and the shovel)

The port map is `cad/WIRING-PLAN.md` section 2 (newest) and `concept-H.md` section 6 (37 leads, equal to the draft
`HardwareNames.PORTS`). Config names are the draft `HardwareNames` names.

| Hub port | Config name | Device | Note |
|---|---|---|---|
| CH motor 0 to 3 | `frontLeft`, `backLeft`, `frontRight`, `backRight` | drive 5203 312 rpm | through the vertical drive disconnects |
| CH encoder 0 | (read through `frontLeft`) | turret Through Bore V2 | drive encoders are not wired |
| CH encoder 1 to 3 | | spare | |
| EH motor 0 + encoder 0 | `flywheel` | 5203 1:1, 16T:24T to the main shaft | lift chain and turret ring chain |
| EH motor 1 + encoder 1 | `lift` | 5203 13.7:1 | |
| EH motor 2 + encoder 2 | `intake` | 5203 5.2:1 | |
| EH motor 3 + encoder 3 | `indexer` | 5203 3.7:1 | |
| CH servo 0, 1 (SPM 1, 2) | `turretA`, `turretB` | 25-4 Super Speed, continuous | `ContinuousRotationServo` |
| CH servo 2 (SPM 3) | `hood` | Axon MINI MK2 | |
| CH servo 3 (plain 5 V) | `gate` | 25-4 Super Speed | mode [VERIFY], see section 5 |
| CH servo 4 (SPM 4) | `visor` | Axon MINI MK2 | |
| CH servo 5 (plain 5 V) | `led` | goBILDA RGB Indicator | |
| EH servo 0 (SPM 5) | `flowerSwing` (rename to `shovel` when the code is written) | Axon MINI MK2, the shovel | |
| EH servo 1 (SPM 6) | (was `flowerBolt`) | **free** with the shovel | |
| EH servo 2 to 5 | | spare (EH 2 reserved for lights plan B) | no SPM channel left |
| CH analog 0 / 1 | `s3Laser` / `visorFeedback` | S3 / visor feedback | Y lead on one 4-pin connector |
| CH analog 2 / 3 | `hoodFeedback` / `wallLeft` | hood feedback / wall left | Y lead |
| EH analog 0 / 1 | `flowerSwingFeedback` (rename `shovelFeedback`) / `wallRight` | shovel feedback / wall right | Y lead |
| EH analog 2 / 3 | (was `flowerBoltFeedback`) / `wallRear` | **free** with the shovel / wall rear | Y lead |
| CH digital 3 | `s2Beam` | S2 receiver, pull-up | |
| CH digital 4 (now) or an EH digital port (R16) | (emitter power) | S2 emitter | CHANGING (R16 a) |
| CH digital 0 to 2, 5 to 7; EH digital | | spare | |
| CH I2C 0 | `imu` | Control Hub IMU | |
| CH I2C 1 | `s1Color` | REV Color Sensor V3 (0x52) | |
| CH I2C 2 | `wallFront` | REV 2m (0x52) | |
| CH I2C 3 | `pinpoint` | goBILDA Pinpoint | |
| EH I2C 0 to 3 | | spare (0 reserved for a light bar, 1 for a Color V3 add-back) | |
| CH USB 3.0 / 2.0 | `limelight` / `Webcam 1` | Limelight 3A / UVC webcam | both used |
| SPM out 1 to 6 | | turret A, turret B, hood, visor, shovel, (free) | the SPM is fed from the EH XT30 out |

Count with the shovel: 8 of 8 motors, 6 servos on SPM channels plus the gate and the LED on plain ports, 7 of 8
analog inputs. The Expansion Hub address in the draft XML is "2" [VERIFY].

## 13. Mass, CG, and size

| Value | Number | Source (file, key) | Status |
|---|---|---|---|
| Modeled mass | **22,147.1 g** (737 parts, no fasteners or labels yet) | `cad/test/layout/clashes.json` `mass.stowed.total_g` | LAYOUT |
| CG stowed / deployed | (-17.9, -2.5, 181.4) / (-10.1, -0.3, 209.5) mm | `clashes.json` `mass.*.cg_mm` | LAYOUT |
| Per module (g, CG) | drive 5,952.7; intake 3,284.0; shields 2,150.3; shooter 1,840.8; lift 1,807.2; indexer 1,629.5; chassis 1,416.3; turret 1,391.6; electronics 1,294.5; FLOWER (retired rake) 931.2; wiring 359.1; cable chains 89.9 | `clashes.json` `mass.stowed.modules` | LAYOUT |
| Projection | 22.8 to 23.2 kg all-in before lightening; about 21.0 to 22.0 kg after the decided truss pass; the shovel saves about 0.5 to 0.7 kg more [est] | `LAYOUT-REPORT.md` section 8; `FLOWER-SHOVEL-EVAL.md` | CHANGING (U-1 mass decision open) |
| Cap | 20.0 kg (user, 2026-12-09) | memory | FINAL |
| Yaw inertia | not computed anywhere. A uniform 452 mm square at 22.1 kg gives about 0.75 kg m^2; the real value is lower because the mass sits low and inboard | derived | [est]; the generator should sum point masses from the CAD parts once a part export exists (section 15) |
| Start box | 452.0 x 452.0 x 455.2 mm (stowed and turret at -200), margins 2.6, 2.6, 2.0 mm to 457.2 | `clashes.json` `size[0..1]` | LAYOUT |
| In play | 602.3 long (swing-rake at its far stop) x 452 wide x 683.7 tall (limits 609.6, 457.2, 736.6) | `clashes.json` `size[2..4]` | CHANGING: the shovel sets a new front reach (blade tip about x 310 at INSERT [est], about 536 mm long) |
| Turret sweep | hood arm R's end ear at radius 130.93 of 131.3 allowed (0.37 mm left) | `clashes.json` `size[6]` | LAYOUT (the tightest number on the robot) |
| Footprint for path planning | 452 x 452 mm, centered on the origin; collision circle about 320 mm radius [est] | derived | LAYOUT |

## 14. Stale numbers to keep out of the code

| Where | Stale value | Current value |
|---|---|---|
| Draft `QueenBeeConstants.Robot.MASS_LIMIT_KG` | 17.1 kg | 20.0 kg cap |
| Draft `Drive.PINPOINT_Y_POD_OFFSET_MM` | -168 | -195 (and changing with R19 b) |
| `spec-shooter.md` section 2 and section 6 | flywheel 1:1, 28 counts per main turn, spin-up times | 16T:24T, 42 counts per main turn; rerun the model |
| `concept-H.json` `extrinsics.wall_*` and sensors text | off-midline lenses, +/-5 deg, 12 mm holes, tubes, 652 to 966 mm | midline lenses, +/-12.5 deg, open windows, 253 and 280 mm |
| `concept-H.json` `extrinsics.limelight` | lens (-100, 100, 425) | lens (-99.9, 95.0, 424.9) |
| `concept-H.json` `extrinsics.s3` | (119, 160, 40) | body (111.5, 154, 40), lens face x 116 |
| `concept-H.json` actuators FLOWER swing and bolt; `flower_tool` block | swing-rake, 2 servos | shovel, 1 servo |
| `concept-H.md` 2.2 intake drive | 16T:16T motor belt; 24T:48T roller belt | 24T miter 1:1; 20T:40T, 57T |
| `spec-shooter.md` section 7 | S4 sector switch; Through Bore V1 REV-11-1271 | S4 dropped (hard-stop rule); V2 REV-11-3174 |
| `shooter.py` R21 comment | "the main shaft spins up to 6000 rpm" | 4000 rpm free at 16:24 |

---

## 15. Proposed generator

### 15.1 Shape: two steps, so the public repo can check itself

1. **Extract (local only, needs the CAD tree).** `python tools/qbdata/extract.py`, run from
   the code folder (`code/`). It reads `../cad`, `../concepts`, and `../proposal` read-only and
   writes **`data/queen-bee.json`** (committed). This is the JSON copy and, inside the code repo, the single
   source of truth.
2. **Emit (pure, runs anywhere, including CI).** `python tools/qbdata/emit.py` reads only `data/queen-bee.json`
   and writes **`TeamCode/src/main/java/.../queenbee/config/generated/QbConfig.java`**, plus the generated
   `docs/ports.md` and `robot-config/QueenBee.xml` (today `PortDocs.java` makes those two from `HardwareNames`;
   both paths can coexist until the port list moves into the JSON).

Why two steps: the public GitHub repo will not contain the CAD folder, so CI cannot rerun the extract. CI can
run `emit.py --check` and fail the pull request when `QbConfig.java` does not match the committed JSON (the 9143
repos' "CI on every pull request" pattern). It also follows Rootstock's DESIGN A4: config is data, but the
robot reads reviewed Java, not a JSON file loaded at run time (Rootstock rejected deploy-folder JSON because a
wrong value is invisible to code review).

### 15.2 How the extract reads the CAD

- **Static first:** parse each `cad/assemblies/*.py` with Python's `ast` and take literal module constants
  (`AX`, `STOP_DEG`, `SOFT_DEG`, `WALL_LENS`, `S3_C`, `POD_FWD_C`, `LED_XY`, `CH`, `HUB_FLIP`, `SHAFT`,
  `HOOD_STOW`, `GATE_SPLINE`, `TRAVEL`, `MOTOR_C`, ...). No cadquery import, about a second to run, works without
  the CAD venv.
- **Derived values** that need code (the Limelight lens from the vendor STEP, the hood contact and release table,
  the lift-carried mass, the yaw inertia) come from a small export the CAD side would write, for example
  `cad/out/code_export.json` from `run_all.py` (calling `shooter.ll_extrinsics()`, `shooter_parts.hood_xz()`,
  and per-part mass and position). **This is a request to the CAD workflow, not something this workflow may
  add** (we write only under `code/`). Until it exists, the extract can call those functions under
  `cad/.venv/Scripts/python.exe` as an optional `--cad` mode, or carry the numbers from `LAYOUT-REPORT.md`
  section 15 by hand with status LAYOUT.
- **JSON sources:** `cad/test/layout/clashes.json` (mass, CG, size), `cad/layout_plan.json`,
  `concepts/concept-H.json` (only fields not superseded; the extract refuses keys on the STALE list), and
  `cad/out/wiring_cache/wiring_audit.json` for the port map.
- **Every value records** its unit, its source file and key, the source file's SHA-256 and date, its status
  (FINAL, LAYOUT, CHANGING, VERIFY, EST), and a note. Example:
  `"turret.hardStopDeg": {"value": 200.0, "unit": "deg", "status": "FINAL", "source": "cad/assemblies/turret.py#STOP_DEG", "sha256": "...", "note": "floating shoe; -200 is the ZERO stop"}`.
- **Measured overrides:** `data/measured.json` (hand-edited, committed) holds what the team measures on the
  robot (pod offsets from the spin test, Limelight pose, wall-sensor insets, wheel diameter, encoder directions,
  ball mass and diameter), each with a date and who measured it. Precedence: measured > CAD > concept. The
  extract prints every value whose CAD number moved away from a measured one, so a CAD change never silently
  overwrites a measurement.
- **Guards:** a source allowlist (`cad/assemblies`, `cad/test/layout`, `cad/*.json`, `concepts`,
  `proposal/h`); it never opens `cad/vendor/andymark/` or anything derived from the official field CAD, and the
  emit step fails if the JSON contains an email address. The user-measured FLOWER heights (two numbers) are
  allowed: measured dimensions are fine.
- **Report:** each run prints a diff against the previous JSON (value, old, new, source), so a CAD change shows
  up as a short list in the commit.

### 15.3 What the Java class looks like

- One file, `QbConfig.java`, nested classes in robot order: `Frame`, `Drive`, `Odometry`, `Imu`, `Turret`,
  `Shooter`, `Hood`, `Indexer`, `Intake`, `Lift`, `Shovel`, `Limelight`, `Webcam`, `WallSensors`, `Lights`,
  `Ports`, `Mass`, `Size`. Header: "GENERATED from data/queen-bee.json by tools/qbdata/emit.py. Do not edit."
- Every field is `public static final`, with the unit in the name (`STOP_DEG`, `LENS_TURRET_FRAME_MM`) and a
  Javadoc line giving the status mark and source, in the StarterBot and 9143 style (FIXED, LAYOUT, VERIFY,
  MEASURE). Points are three named fields (`LENS_X_MM`, `LENS_Y_MM`, `LENS_Z_MM`), not arrays, so the code never
  indexes by number.
- Pure Java (no FTC SDK imports), so the desktop match simulator and JUnit tests can use it.
- Units: mm and deg as in the CAD; a hand-written helper converts to Pedro's inches and radians in one place.
- A generated JUnit test (`QbConfigInvariantsTest`) checks: soft limits inside hard stops (turret, hood, lift),
  gear ratios equal their tooth counts, no port used twice, analog inputs at most 8, servo ports at most 12 and
  SPM channels at most 6, the start box under 457.2 mm, the turret sweep under 131.3 mm.
- **Kinetic:** the same JSON can feed Kinetic's robot model and points of interest (lens, shot exit, sensor cones,
  wheel centers) through the public com.kinetic API in a thin Queen Bee adapter [VERIFY against
  INTEGRATION.md]. If Kinetic cannot load geometry from data, that is a generic gap request ("load robot
  geometry and named points from a JSON file", with round example numbers and no team names).

### 15.4 Values that stay hand-tuned (never generated)

These live in a hand-edited `QbTuning.java` (Kinetic tunables where they fit [VERIFY against INTEGRATION.md]),
next to the generated class, and the generator never touches them:

- **Gains:** flywheel PIDF and feedforward (kS, kV, kA), turret position loop, hood servo, lift PIDF and hold
  command, Pedro drive and heading gains, Pedro's zero-power acceleration numbers.
- **Shot model inputs:** exit-speed slip (0.80 start), drag coefficient (Cd 0.5 start), spin-to-lift factor,
  ball mass, diameter, and squish per ball type until the team's measurements land in `measured.json`, aim
  tolerances, the shoot-on-the-move speed and turn-rate limits, the idle rpm (about 1,500), and the fire gates
  (2% and 3% speed windows).
- **Calibration maps:** each servo's PWM-to-angle and each Axon feedback volts-to-angle (hood, visor, shovel),
  the shovel's STOW, INSERT, and DRAIN positions (tilt about 4 to 16 deg), the visor's open, FLOWER, and closed
  positions, the gate crank timing, the LED flash rates.
- **Sensor logic:** S1 color and distance thresholds, S2 debounce, wall-sensor gate (+/-30 mm start), median
  window (3 to 5), clean-range margins, the Limelight fix age limit.
- **Safety and timing:** turret and lift speed tapers, stall thresholds and timeouts, homing commands, the
  TeleOp acceleration caps (the user's 0.328 g and 0.284 g are ceilings; the tuned value may be lower).
- **Directions:** every motor and servo direction and both Pinpoint encoder directions (MEASURE, then FIXED).

### 15.5 Order of work

1. Write `extract.py` against the numbers in this note, with status marks, and commit the first
   `data/queen-bee.json`.
2. Write `emit.py` and the invariants test; generate `QbConfig.java`; move the draft `QueenBeeConstants`
   geometry to it and its tuning to `QbTuning.java`.
3. Ask the CAD workflow for `cad/out/code_export.json` (Limelight lens, hood table, per-part masses with
   positions and carriers) and switch the extract to it.
4. Rerun after each CAD stage (2, 3, 4) and after the shovel lands; the diff report tells the code owners what
   moved.

## 16. Open items that block final numbers

1. Pod mounting (R19 b): new pod positions, then the Pinpoint offsets.
2. Shovel CAD and bench test: servo place, linkage ratio, INSERT height with the measured 8.99 mm base, tilt cap
   with the measured 99.16 mm ring, new in-play length.
3. Flywheel ratio: confirm 16T:24T and rerun spin-up and dip with it.
4. Gate servo mode (continuous vs position) and how the code knows the crank phase.
5. Lift soft limits (2 to 148 vs 0 to 146).
6. S2 emitter port (R16 a: move to the Expansion Hub).
7. Through Bore V2 counts per turn; turret and pod encoder directions.
8. Control Hub IMU orientation and chip type.
9. Mass decision U-1 (affects Pedro's mass and the tip thresholds).
10. Limelight 3A API details (pose outputs, run-time camera pose) and its image rotation setting.
11. Ball mass, diameter, squish, and bounce: the team will measure them (procedures are a separate note).
12. Front REV 2m lens height against REV's drawing; the 3124 analog full scale on the bench.
