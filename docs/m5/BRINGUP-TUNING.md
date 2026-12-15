# M5 bring-up tuning order (one person)

The order to tune Queen Bee during the 4-week build, written for one person with the robot. Each step names the
tunables it writes and the acceptance that ends it. Do the steps in order: each one leaves something the next one
needs.

Ground rules for every step:

- **Robot on blocks first.** The wheels are off the floor for every step except step 1's floor runs and step 9's dock.
- **The user is present for anything that moves**, with the Driver Hub STOP in hand.
- **One-button stop.** In the QB tuning programs (`check/GateTuningProgram`, `check/TurretTuningProgram`, and
  `check/ShovelTuningProgram`), any button that the program does not use (always B, X, and BACK) stops everything.
  A restarts the program from IDLE. Every move in these programs has a timeout.
- **The QB tuning OpModes are not built yet.** The three programs above are pure, tested state machines; their thin
  SDK shells (QB Gate Tuning, QB Turret Tuning, QB Shovel Tuning) are still to come (M5-REPORT.md, Review fixes,
  "What remains"). Steps 3, 6, and 9 wait for them; the other steps do not.
- **Kinetic pages.** Where a step uses a Kinetic page, it is "the pinned Kinetic mechanism or drive page, whatever its
  current steps are": Kinetic is redesigning every tuning page for one person, so this order never depends on a
  page's current steps. Each acceptance below is stated against a `QbTuning` value or the robot's own behavior.
- **Write values into code.** A value tuned live in Kinetic is copied into `QbTuning` (or the Pedro constants class)
  before the next session. Under `MATCH_LOCK` nothing changes live.
- **Pit switches.** If a mechanism is not ready, set its `QbTuning.Pit.DISABLE_*` switch. INIT then shows a WARNING
  line with its fix text, and the rest of the robot still runs (`DegradedModes`).
- **INIT lines.** Before each session, read the INIT health report (`core/HealthReport`). FATAL blocks START.
  WARNING and PLACEHOLDER lines do not. The "Shovel v2 values provisional" and "field values not measured" lines stay
  until the CAD approval and the field measurements.

| Step | What | OpMode | Tunables written | Acceptance |
|---|---|---|---|---|
| 1 | Drive | The pinned Kinetic drive page, whatever its current steps are | The Pedro constants class: the follower gains, the pod offsets (CAD seeds them; the tuner's values win) | A 2 m straight run and a 90 deg turn end inside the follower's end-error goal. If Kinetic's suggested heading kP and Pedro's own tuner disagree (KINETIC-PLAN.md G36), record both and write Pedro's value. No drive encoders are wired, so no frozen-pose watchdog guards these runs: STOP in hand |
| 2 | Intake and indexer rollers | QB TeleOp (COLLECT hold), then Robot Check | The motor direction in the hardware config; `Index.TYPE_SPEED`, `Index.S2_RISE_S`, `Index.S2_FALL_S`, `Index.S1_DEBOUNCE_S`; the `Jam.*` thresholds (`ENC_FRAC`, `ENC_SEC`, `CUR_SEC`, `CUR_ARM_FACTOR`, `INRUSH_MASK_S`) | Both rollers pull a ball in at `Intake.ROLLER_POWER`. Ten balls fed by hand give ten S2 rising edges and no double counts. S1 types each ball (POLLEN, own NECTAR, opponent NECTAR) at `TYPE_SPEED`. A ball held by hand at the roller raises one JAM and the reverse burst runs; a roller started from rest raises no JAM (the `INRUSH_MASK_S` mask), and nothing is raised in 30 s of free running |
| 3 | Gate crank | QB Gate Tuning (shell not built yet) | `Gate.SERVO_RATE_RAD_PER_S` (from the timed run), `Gate.TURN_POLLEN_S`, `Gate.TURN_NECTAR_S`, `Gate.RELEASE_PHASE_RAD` | A runs one turn and the finger stops shut. D-pad right (the timed run, the indexer feeding) measures the rate from the S2 edges; write it. Y turns a slow quarter to check the release phase by eye. Twenty single feeds in a row with no GATE_FAULT. After an app restart the first feed runs with the longer first timeout and its S2 edge sets the phase (no Robot Check re-phase needed unless a GATE_FAULT was raised) |
| 4 | Flywheel | QB TeleOp in MANUAL (preset wheel speeds), with the pinned Kinetic mechanism page for live gains | `Shooter.KS`, `Shooter.KV`, `Shooter.KA`, `Shooter.KP`, `Shooter.READY_BAND_POLLEN`, `Shooter.READY_BAND_NECTAR`; `Jam.SPIN_UP_MASK_S` | From rest to each preset speed the wheel enters the at-speed band and stays there for `Shooter.STEADY_SEC`. The start values (kV only, kS and kP 0) leave the wheel a few percent under its band in the sim (friction): set kS first, then kP. No JAM while the wheel spins up (the spin-up mask). The wheel never runs in reverse. With a ball fed by hand into a net (the KB-26 burst rule), the dip recovers inside `Shooter.POLLEN_RECOVERY_SEC` or `Shooter.NECTAR_RECOVERY_SEC` |
| 5 | Hood | QB TeleOp in MANUAL (the presets move the hood) | `Hood.SERVO_AT_LOW_STOP`, `Hood.SERVO_AT_HIGH_STOP` [MEASURE], then `Hood.FB_V_AT_MIN`, `Hood.FB_V_AT_MAX` [MEASURE] | The servo reaches both hard stops without stalling against them. The feedback voltage at each stop is written, both positive, and the span is at least `Hood.FB_MIN_SPAN_V`. Until both points are set the hood feedback is invalid: AUTO_SCORE and AIM_ASSIST refuse (`HOOD_OFF_TARGET`), and MANUAL presets still shoot on the hood command (M5-PLAN.md G10) |
| 6 | Turret | QB Turret Tuning (shell not built yet) | `Turret.KP`, `Turret.KD`, `Turret.KS`, `Turret.MAX_POWER`, `Turret.TAPER_ZONE_DEG`, `Turret.TAPER_MAX_DEG_PER_SEC`, then the field-lock `Turret.KV_V_PER_DEG_S` | INIT confirm: the turret pushed by hand onto its -200 deg stop, confirmed, reads -200 deg (the INIT confirm assumes the stop: a turret confirmed anywhere else aims wrong by the difference). D-pad right or left queues a 30 deg step, A runs it, and it settles inside `Turret.AIM_TOLERANCE_DEG`. Y then A runs the -170 to +170 deg sweep with no taper trip. Field-lock kV: on blocks, turn the robot by hand at a steady rate; the turret holds its field bearing within 1 deg (`TurretTrackingSimTest` is the sim check) |
| 7 | Lift | QB TeleOp (the lift goals), with the pinned Kinetic mechanism page for live gains | `Lift.KG`, `Lift.KP_PER_MM`, `Lift.KS_V`, `Lift.KV_V_PER_MPS`, `Lift.KA_V_PER_MPS2`, `Lift.PROFILE_MAX_MPS`, `Lift.PROFILE_ACCEL_MPS2` | With the shovel at STOW or GATE (the lift refuses otherwise), the lift moves from `Lift.DOWN_MM` to `Lift.UP_MM` and back inside `Lift.TOLERANCE_MM`, holds against gravity with no creep, and never touches a hard stop (the end cap slows it inside `Lift.END_CAP_ZONE_M`). `Lift.AUTO_RAISE` stays false |
| 8 | MANUAL presets, then the calibration stage | QB TeleOp in MANUAL | The preset table (wheel speed, hood angle, turret angle per preset), `Shot.PRESET_STEP_FRAC` (0.03 [est]); then `Shot.CAL_STAGE` | From each preset spot, 8 of 10 shots score [est] with the presets and with the hand shot. The hand shot needs a tag fix unless `Shot.HAND_SHOT_IGNORES_FIX`; with the planning default for the HIVE tag faces (straight down, [MEASURE FL-LOC-5] in data/field.json) the sim's turret camera sees them only from about 1 m out, not from under the HIVE. AUTO_SCORE refuses (`UNCALIBRATED`) until `Shot.CAL_STAGE` reaches C2 (SHOT-PHYSICS.md 17.1) |
| 9 | Shovel v2 [VERIFY SHOVEL-v2] | QB Shovel Tuning (spec 8.3; shell not built yet) | `Shovel.FB_V_AT_STOW`, `Shovel.FB_V_AT_INSERT` [MEASURE], `Shovel.STOW_SERVO_POS`, `Shovel.SERVO_SIGN`, then `Shovel.DRAIN_DEG` | First, the servo range check gives the two feedback points. Then, docked on our own FLOWER: A seats the bed at INSERT (it moves, holds still for `Shovel.SEAT_STILL_S`, reads the INSERT reference, then goes limp). Y drains at the tuned angle. D-pad up and down step the drain angle by `Shovel.TUNE_STEP_DEG` (0.25 deg), clamped to `Shovel.DRAIN_LOW_DEG` and `Shovel.DRAIN_HIGH_DEG`. Check the bed with an inclinometer: within 0.25 deg passes. Then run the F1 drop-load bench test and set `Shovel.PULL_BENCH_PASSED`. Every shovel value is provisional until the spec is approved |

## Notes

- **Order reasons.** The rollers and the gate come before the flywheel, so a feed can be tested at speed. The hood
  comes before the turret, because the turret's aim check uses the shot. The lift comes after the turret, because the
  re-home and the lift both need the shovel at STOW or GATE. The shovel comes last: its values are provisional, and
  no other step needs it (it holds limp at STOW).
- **The sim's bench values.** The gated M5 match sims run with `sim/teleop/SimCalibration` (calibration stage C2,
  the sim hood's servo and feedback map, flywheel kS and kP): the same values steps 4, 5, and 8 write on the robot.
- **The three QB tuning programs** are pure state machines in `check/`, with tests. Their thin SDK OpMode shells
  (QB Gate Tuning, QB Turret Tuning, and QB Shovel Tuning) are still to come; the shovel shell saves
  `drainAlphaDeg()` into `Shovel.DRAIN_DEG`.
