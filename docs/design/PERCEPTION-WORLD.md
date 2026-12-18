# Perception and world model (lane B)

This is the lane B part of [AUTONOMY.md](AUTONOMY.md) (sections 4, 5.3, 11.2, 13, and 15 P1 to P3): the webcam color
processor, the camera model and trackers, the world model behind `WorldView`, and the sim webcam. Numbers marked
[est] are estimates, and [HW-TUNE] numbers need the robot (FieldLab cards FL-VIS-1 to FL-VIS-3).

## 1. Data flow

```
C270 (VisionPortal thread)                     loop thread (step 3)          loop thread (step 6, WorldModel)
BallColorProcessor ── Mailbox<WebcamInputs> ──► WebcamIOHardware ──► Inputs.webcam (logged) ──► trackers ──► WorldTable
   pixels only                                                                       ▲
                                                 RobotState pose, S2 counts, volleys ┘ (step 5, last loop's superstructure)
```

- **No geometry on the camera thread.** The processor publishes pixel boxes, counts, sign boxes, the free-space rows,
  and FLOWER pixel counts. Every pixel is placed on the field on the loop thread, with the pose at the frame's capture
  time, from logged inputs. Replay therefore recomputes the world bit for bit (`WorldReplayParityTest`).
- **Hand-off.** AUTONOMY.md 5.3 asks for a seqlock double buffer. The repo's lock-free triple buffer (`core/Mailbox`)
  gives the same guarantee without waiting: the writer never blocks, the reader always gets a whole frame, and each
  frame carries its sequence number as `frameKey`.
- **Outputs.** `WorldModel.webcamRequest(inputs, state, outputs.webcam)` fills the webcam outputs: on or off, the
  frame-rate cap (`Perception.FPS_COLLECT` while collecting, `FPS_IDLE` otherwise), and the FLOWER box (the FLOWER in
  check range whose last check is oldest). It changes no world state.

## 2. Webcam processor (`io/hardware/BallColorProcessor`)

One `VisionProcessor` runs at 320 x 240 with live view off (R704: no stream in competition). Mats and arrays are made
once, so a frame allocates no Java object:

1. RGB(A) to YCrCb, then three `inRange` masks (POLLEN, red NECTAR, blue NECTAR) with the `Perception.*_YCRCB_*`
   thresholds [HW-TUNE], a 3 x 3 open, and `connectedComponentsWithStats`.
2. Blob rules (`perception/PixelRules`, pure and tested): the expected ball diameter for each image row comes from
   `CameraModel` at INIT. A blob is one ball when its short side is within `BALL_SIZE_TOL` of that diameter, it is at
   most 1.6 times as long as wide, and it fills `BALL_MIN_FILL` of its box. Touching balls (up to 4) make an elongated
   blob (a lane) or an oversize one (a clump), and the count estimate is its area over one ball's disc. Anything
   centered above the horizon is refused: walls, people, vests and clothing behind the clear walls, robot tops.
3. ROBOT SIGN boxes: solid red or blue blobs with an aspect ratio between `SIGN_MIN_ASPECT` and `SIGN_MAX_ASPECT`
   (up to 4 per frame).
4. Free space: the floor color is learned from a patch at the bottom center (fast for 30 frames, then slowly). In each
   of 32 column bins, the scan finds the lowest run of 4 rows that are neither floor nor inside a ball box.
5. FLOWER column: yellow, red, and blue pixels, plus yellow blob centers, inside the box the loop asked for.
6. The frame-rate cap skips frames. `procNs` is logged for FL-VIS-2 (budget 8 to 15 ms per frame [est]).

`WebcamIOHardware` wires the portal (MJPEG, 320 x 240), sets the processor's mode and box, turns the processor on and
off with `setProcessorEnabled` (it never stops the stream mid-match), and locks exposure, gain, and white balance
(`Perception.EXPOSURE_MS`, `GAIN`, `WHITE_BALANCE_K` [HW-TUNE]) once the camera streams. Without a camera, or when the
portal fails, it reports connected-only. The old `WebcamIOHardware(boolean)` constructor stays for `HardwareParts`
until the integrator switches it to `WebcamIOHardware(WebcamName)` and calls `close()` at stop.

All of this runs on the Control Hub with the C270 on its USB port. It needs no co-processor.

## 3. Camera model and trackers (`perception/`)

- **`CameraModel`**: a pinhole model. The mount (position, yaw, pitch) comes from the generated `QbConfig.Webcam`,
  never from a literal. The intrinsics are `Perception.FX_PX`, `FY_PX`, `CX_PX`, and `CY_PX` (the C270 nominal
  45 x 35 deg) [VERIFY FL-VIS-1], with a `PITCH_TRIM_DEG` [MEASURE]. `fromConfigAtPitch` gives the P1 study and the
  sim's 25 deg mount. It provides pixel to plane, plane to pixel, depth, the horizon row, the expected ball diameter for
  each row, and the ground range for each row. `CameraModelTest` checks the round trip and the horizon, and checks that
  the range error for a 0.5 deg pitch error stays within 20 % of the research table at 1, 2, and 3 m.
- **`StaticMap`**: the static field (walls, HIVE footprint and legs, FLOWER axes, GARDEN and LOADING ZONE tape), built
  only from `FieldConfig` manual values. Balls are not masked under the whole HIVE footprint, because spills land
  there. Only the legs and FLOWER bases are masked (a deliberate change from AUTONOMY.md 4.1).
- **`PoseHistory`**: a 128-entry ring of the fused pose. It is interpolated at `captureNs`, so a frame is placed where
  the robot was when the frame was taken. A frame is not used when the robot turned faster than
  `MAX_TURN_DEG_PER_S` at capture.
- **`BallTracker`** (48 tracks):
  - Association: each detection is split into its count, and pairs are matched globally nearest-first within
    `World.BALL_GATE_M + 2 sigma`, same kind only.
  - Update: a scalar Kalman fold, with the measurement sigma taken from the pitch error at that range.
  - Confirmation: a track is published after 2 frames. A one-frame blob is deleted after 2 misses in view.
  - In-view decay: `BALL_IN_VIEW_HALF_LIFE_S`.
  - Out-of-view decay: `BALL_OUT_OF_VIEW_HALF_LIFE_S`, but none in AUTO on our half (G402). Sigma grows at
    `BALL_SIGMA_GROWTH_MPS`.
  - Range: beyond `MAX_TARGET_RANGE_M` a track is capped at 0.5 confidence (a hint to look again).
  - Occlusion: a ball hidden by a robot track is not counted as missed.
  - Labels: confirmed rows along a wall are tagged as wall rows (lanes).
  - Priors: the source keeps where a track came from.
- **`FreeSpace`**:
  - Rays: the 32 rows become floor rays. Hits that the static map explains are not obstacles.
  - Robot observations: hit clusters at least 0.12 m wide, centered 0.25 m behind the face that was seen, with
    sigma 0.08 + 0.04 per meter of range [est].
- **`SignTracker`**: a sign over a cluster gives that robot's kind (PARTNER when the sign is our alliance color,
  OPPONENT otherwise). A sign with no cluster adds a range-from-width observation (width 0.20 m [est]).

## 4. World model (`world/`)

`WorldModel implements WorldStep` runs every loop, INIT included, in this order:

1. Clock and reset. INIT re-seeds when the alliance or the preset changes.
2. Pose history, then a new frame if there is one: the trackers, the grid rays, the robot observations, and a FLOWER
   check.
3. Out-of-view decay.
4. S2 pickups. A count gained with the mouth at a FLOWER (within 0.40 m, or 0.65 m with the shovel docked) is a FLOWER
   pull. Otherwise it removes the track nearest the mouth.
5. Our volleys (launch count and fired piece).
6. TIPs from the attached `HiveModel`.
7. The belief clocks, the robot tracks, the priors, one grid row's decay, and the publish.

`worldVersion` bumps when anything the planner reads changes: the counts, the kinds, the FLOWER states, the TIPs,
mid-tip, the up side, the preset, or the spill sequence.

- **Robot tracks** (`RobotTracks`): 3 tracks, each a constant-velocity Kalman filter per axis.
  - Gate `World.ROBOT_GATE_M`, and a track is dropped after `ROBOT_LOST_S` unseen. Velocity fades while a track is
    unseen.
  - Kind: votes from signs, plus the AUTO half prior (G402). A track that is in view but not seen loses confidence.
  - `stationaryS` comes from the speed.
- **Occupancy grid** (`OccupancyGrid`): 24 x 24 cells over the field.
  - A robot hit adds evidence. A floor ray lowers each cell it crosses, at most once per frame, using every other bin
    plus every hit.
  - Static cells (the HIVE footprint and the FLOWERs) stay 0. One row decays per loop with `GRID_HALF_LIFE_S`.
- **HIVE belief** (`HiveBelief`): the fill pmf of our up CELL, in thirds of a POLLEN-equivalent.
  - Start: 5 eq, from the 3 staged NECTAR.
  - Our volleys: POLLEN 1 eq and NECTAR 5/3 eq, each landing with probability `VOLLEY_HIT_P`.
  - The partner: its AUTO volley by preset, and in TeleOp `PARTNER_EQ_PER_S` [est].
  - "No TIP": after `TIP_CONFIRM_S`, the table is conditioned on no TIP (7 to 8 eq ramp).
  - A TIP resets the table, flips the up side, records the spill, and counts AUTO TIPs, including a late AUTO release
    that tips after AUTO ends.
  - Mid-tip comes from the `HiveModel`.
- **FLOWER belief** (`FlowerBelief`):
  - Our pulls are exact.
  - P0 discounts our two FLOWERs to `P0_AVAIL`. P3 claims our wall FLOWER at 14 s.
  - TeleOp dwell: a robot at a FLOWER's retrieval side for `FLOWER_DWELL_S` halves the mean.
  - Staleness: no evidence for `FLOWER_STALE_S` gives UNKNOWN.
  - Camera check, from the bottom slots that are in view. At the 25 deg mount, a column's top is above the image at
    check ranges, so the check reads only the bottom slots that are fully in view (fewer as the range grows). Fewer yellow balls than visible slots is an
    exact count. A full set means "at least that many". This still separates RELEASED from not, which is what the
    planner needs.
- **Priors** (`Priors`):
  - The GARDEN line: 4 POLLEN against the audience wall, confidence 1.0, or `CLAIM_AVAIL` for P5.
  - The P6 partner drop row (`P6_DROP_*` [HW-TUNE with the partner]).
  - A spill cluster `SPILL_READY_S` after each TIP: a sunflower layout of radius 0.30 m, 30.5 in out from the pivot
    plane under the side that tipped.
  - LOADING ZONE NECTAR: one per TeleOp TIP, and all five after 60 s.
- **Wiring** (`WorldWiring`): `create(view)` builds the configured world. The partner preset is read every loop
  through the view (`World.PARTNER_PRESET`). `attachHives(world, robot.localization().hives())` connects the TIP
  model.

## 5. Sim webcam (`test sim/perception/GeometricWebcam`)

`GeometricWebcam` implements `SimWebcamModel`. It projects the true floor balls, the arena agents and the scenario
partner, and the FLOWER stacks through the same `CameraModel`. Touching balls merge into one blob with their count.
Each robot shows signs on two faces. The free-space rows come from floor rays into robots, walls, the HIVE base, and
the FLOWERs, and the FLOWER pixel counts come from the drain state.

Errors modeled:

- pixel noise
- per-frame pitch jitter (0.25 deg)
- misses that rise for small balls
- occlusion by robots
- seeded false floor blobs and people behind the walls
- 30 fps, capped by the loop
- 70 ms latency

All of it is seeded from `SimWorld.arenaSeed`. `ScriptedArena` (test only) moves up to 3 agents at constant velocity
until lane D's arena lands.

## 6. Results (sim, 25 deg pitch, default errors)

| Check | Result | Target |
|---|---|---|
| Ball recall within 2.3 m, in view 0.3 s or more | 1.00 (4,829 samples) | 90 % or more |
| False ball tracks | 0 in 60 s | 1 per 10 s at most |
| Ball position error at 1.8 to 2.3 m | mean 0.027 m, p90 0.046 m | 0.11 m at most |
| Robot tracks within 0.2 m while in view | 1.00 (mean 0.068 m) | 0.2 m |
| Robot kind | never wrong. Right for every robot within 1 m. UNKNOWN farther out, where a sign about 0.2 m up [est] is above the top of the view | |
| GARDEN line and spill cluster | 4 of 4 and 8 of 8 (spill mean error 0.011 m) | found |
| FLOWER after our pulls and after a camera check | exact (contracts test); a drained FLOWER reads RELEASED | correct |
| World step CPU (laptop p95) | 9 to 13 us, limit 18.8 us (0.15 ms over F = 8 [est]) | 0.15 ms on the hub |
| Allocation | 0 bytes per 1,000 loops | 0 |
| Replay | bit for bit over 1,500 loops; a half-pixel change in one frame is found | bit for bit |

The sim errors are estimates, and a real C270 will do worse (motion blur, lighting, exposure, color drift). These
numbers show that the logic holds; they do not show what the real camera will deliver. FL-VIS-1 to FL-VIS-3 measure
the real numbers.

## 7. Open items

- The integrator wires `WorldWiring.attachHives`, calls `webcamRequest` into `outputs.webcam`, switches
  `HardwareParts` to `WebcamIOHardware(WebcamName)` with `close()`, publishes the `Vision/Webcam/*` and `World/*`
  topics, and adds `*.WorldBudgetTest` to the `timingBudgets` filter.
- Wall-beam evidence for robot tracks is built (`world/WallEvidence`, `AUTONOMY-LANE-C.md` 9): a wall-sensor reading
  shorter than the static field's ray cast (walls, HIVE legs and foot bars, FLOWERs) inside `World.WALL_ROBOT_RANGE_M`
  adds a short-lived UNKNOWN track on the beam (`World.WALL_ROBOT_LIFE_S`), or refreshes the camera track it falls on.
  The calibration is the localization's (`Loc.WALL_GAIN`, `Loc.WALL_OFFSET_MM`), so the evidence ships off
  (`World.WALL_ROBOT_RANGE_M` = 0) until FL-LOC-6 and FL-08 are measured; when on, each face must pass a static-wall
  check first (its reading agrees with the ray-cast wall at 0.5 to 0.9 m), and in AUTO a beam track takes the half
  prior (the partner on our half). The rear lens's ball case stays [VERIFY]. Camera tracks the webcam loses keep publishing for `World.ROBOT_HOLD_S`, and a
  prediction that runs into a wall is dropped.
- At the 25 deg mount, signs on far robots are above the view, so far robots stay UNKNOWN and avoidance must treat
  UNKNOWN as an opponent. A sign-height measurement on real robots, or the P1 pitch decision, would change this.
- [HW-TUNE] items: the YCrCb thresholds, `FLOOR_BAND`, the exposure, gain, and white balance, the intrinsics, the pitch
  trim, the latency, `procNs` on the hub, the sign size and height, and the P6 drop row.
- [est] items: the robot observation sigma, `ROBOT_HALF_DEPTH`, the TeleOp partner fill rate, the opponent spill
  contents, and the spill layout.
