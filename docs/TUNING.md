# Tuning Queen Bee

76 values are live in Kinetic, all in `config/QbTuning.java`. Work down the list: each step relies on the ones above it.

1. Open the Tunables panel in Kinetic and pick the group.
2. Change one value, watch the graph, and repeat. An edit applies at the start of the next robot loop.
3. Use Write to code to keep it. Live edits are off in competition mode.

MEASURE = measure it on the built robot. VERIFY = check it once on the built robot. INIT only = cannot change while an
OpMode runs. Every other number is a constant in the class that uses it.

**1. Shooter.** Wheel free to spin, no balls. Set kV at the far preset and kS at the near one until the measured speed matches the target at both, then add kP (step 15a of ROBOT-TESTS.md). Set the ready bands last.

- `KV` kV: from CAD V/(rad/s), range 0 to 0.2
- `KS` kS: 0.0 V, range 0 to 3
- `KP` kP: 0.0 V/(rad/s), range 0 to 1
- `READY_BAND_POLLEN` Ready band, POLLEN: 0.02, range 0.005 to 0.1
- `READY_BAND_NECTAR` Ready band, NECTAR: 0.03, range 0.005 to 0.1

**2. Hood.** Measure the servo and the feedback volts at both end stops.

- `SERVO_AT_LOW_STOP` Servo at low stop: 0.30, range 0 to 1, MEASURE (INIT only)
- `SERVO_AT_HIGH_STOP` Servo at high stop: from CAD, range 0 to 1, MEASURE (INIT only)
- `FB_V_AT_MIN` Feedback volts at low stop: 0.0 V, range 0 to 3.3, MEASURE (INIT only)
- `FB_V_AT_MAX` Feedback volts at high stop: 0.0 V, range 0 to 3.3, MEASURE (INIT only)

**3. Turret.** Measure its full-power speed first and enter it (the default 507 deg/s keeps it slow). Raise kP until it holds, add kD to stop overshoot, then kS. Set the field-lock kV while turning the chassis.

- `KP` kP: 0.02 power/deg, range 0 to 0.1
- `KD` kD: 0.0006 power/(deg/s), range 0 to 0.005
- `KS` kS: 0.06 power, range 0 to 0.3
- `KV_V_PER_DEG_S` Field-lock kV: 0.0 V/(deg/s), range 0 to 0.2

**4. Lift.** Set kG so the lift holds still, then kP, then the heights and the speed.

- `KG` kG: 0.04 power, range 0 to 0.3
- `KP_PER_MM` kP: 0.02 power/mm, range 0 to 0.1
- `DOWN_MM` Down height: 2.0 mm, range 2 to 148 (INIT only)
- `UP_MM` Up height: 148.0 mm, range 2 to 148 (INIT only)
- `PROFILE_MAX_MPS` Profile speed: 0.5 m/s, range 0.05 to 1.5

**5. Intake.**

- `ROLLER_POWER` Roller power: 1.0 power, range 0 to 1

**6. Indexer.**

- `FORWARD_POWER` Forward power: 1 power, range 0 to 1 (the motor gets 10 V at most)
- `DIRECTION_VERIFIED` Direction verified: false, range on/off, MEASURE VERIFY (INIT only). false: 3 V at most both ways, no shots

**7. Count.** Run one ball of each type past S1 and copy the pass length.

- `PASS_LEN_POLLEN_TICKS` Pass length, POLLEN: 43.0 ticks, range 10 to 150, MEASURE
- `PASS_LEN_NECTAR_TICKS` Pass length, NECTAR: 55.0 ticks, range 10 to 150, MEASURE

**8. Gate.** Time one full crank turn with each ball type.

- `FEED_POWER` Feed power: 1.0 power, range 0.1 to 1
- `TURN_POLLEN_S` Turn time POLLEN: 0.35 s, range 0.1 to 1.5, VERIFY
- `TURN_NECTAR_S` Turn time NECTAR: 0.5 s, range 0.1 to 1.5, VERIFY

**9. Escapement.** Find the open stop and the sign before the clamped angle.

- `OPEN_STOP_SERVO_POS` Open stop servo position: 0.5, range 0 to 1, MEASURE (INIT only)
- `SERVO_SIGN` Servo sign: 1, range -1 to 1, VERIFY (INIT only)
- `CLAMPED_DEG` Clamped angle: 12.3 deg, range 6 to 12.3, VERIFY (INIT only)

**10. Shovel.** Find STOW first. Turn on "Pull bench passed" only after the shovel bench test passes.

- `STOW_SERVO_POS` STOW servo position: 0.95, range 0 to 1, MEASURE VERIFY (INIT only)
- `FB_V_AT_STOW` Feedback volts at STOW: 0.0 V, range 0 to 3.3, MEASURE VERIFY (INIT only)
- `FB_V_AT_INSERT` Feedback volts at INSERT: 0.0 V, range 0 to 3.3, MEASURE (INIT only)
- `GATE_ALPHA_DEG` GATE alpha: 29.0 deg, range 15 to 60, VERIFY (INIT only)
- `DRAIN_DEG` DRAIN: 9.0 deg, range 4 to 13, VERIFY
- `PULL_BENCH_PASSED` Pull bench passed: false, range on/off, MEASURE VERIFY (INIT only)

**11. TeleOp.** Driver preference.

- `STICK_DEADBAND` Stick deadband: 0.05, range 0 to 0.3
- `TURN_SCALE` Turn scale: 0.9, range 0.1 to 1
- `SPEED_SLOW_HOLD` Speed: slow hold: 0.4, range 0.1 to 1

**12. DriveAccel.** Tip limits. Lower them if the robot rocks. The range tops are ceilings; never raise them.

- `CAP_LIFT_DOWN_G` Cap, lift down: 0.328 g, range 0.05 to 0.328
- `CAP_LIFT_UP_G` Cap, lift up: 0.284 g, range 0.05 to 0.284

**13. DrivePath.** Heading first, then forward, then strafe. The gains apply at the next INIT; the settle time applies at once.

- `HEADING_KP` Heading kP: 4.3633 power/rad, range 0 to 20 (INIT only)
- `FORWARD_KP_NEAR` Forward kP (near): 0.0811 power/in, range 0 to 2 (INIT only)
- `STRAFE_KP_NEAR` Strafe kP (near): 0.0970 power/in, range 0 to 2 (INIT only)
- `LEG_SETTLE_S` Leg settle time: 0.10 s, range 0 to 1

**14. Loc.** Calibrate the wall lasers against a tape measure, then set tag trust.

- `SIGMA_ANG_DEG` Tag angle sigma: 0.1 deg, range 0.01 to 2, MEASURE
- `MAX_TAG_RANGE_M` Max tag range: 3.0 m, range 0.5 to 6
- `WALL_GAIN` Wall gain: {1.0, 303.0303, 303.0303, 303.0303} mm/V (front mm/mm), range 0 to 2000, MEASURE (INIT only)

**15. World.** Turn on the wall-beam range only after the lasers are calibrated.

- `WALL_ROBOT_RANGE_M` Wall-beam robot range: 0.0 m, range 0 to 1.5, MEASURE
- `PARTNER_PRESET` Partner preset: 0, range 0 to 6 (INIT only)

**16. Shot.** After steps 1 to 14. Presets first, then exit speed (range), launch angle, and azimuth, then release time while moving. Raise the calibration stage as each stage passes.

- `PRESET_HOOD_DEG` Preset hood: 60.0 deg, range 46 to 79
- `PRESET_POLLEN_WHEEL_RAD_PER_S` Preset wheel, POLLEN: 237.0 rad/s, range 50 to 400
- `PRESET_NECTAR_WHEEL_RAD_PER_S` Preset wheel, NECTAR: 246.0 rad/s, range 50 to 400
- `ETA0_POLLEN` Exit speed ratio, POLLEN: 0.758, range 0.5 to 1.0, MEASURE
- `ETA0_NECTAR` Exit speed ratio, NECTAR: 0.730, range 0.5 to 1.0, MEASURE
- `DALPHA_POLLEN_DEG` Launch angle offset, POLLEN: 0.0 deg, range -5 to 5, MEASURE
- `DALPHA_NECTAR_DEG` Launch angle offset, NECTAR: 0.0 deg, range -5 to 5, MEASURE
- `DPSI_DEG` Turret azimuth offset: 0.0 deg, range -5 to 5, MEASURE
- `CMD_TO_RELEASE_POLLEN_S` Command to release, POLLEN: 0.15 s, range 0.02 to 0.4, MEASURE
- `CMD_TO_RELEASE_NECTAR_S` Command to release, NECTAR: 0.15 s, range 0.02 to 0.4, MEASURE
- `CAL_STAGE` Calibration stage: 0, range 0 to 4, MEASURE (INIT only)
- `AUTO_FIRE_MIN_P` Auto-fire min P: 0.80, range 0 to 1
- `SIGMA_WHEEL_REL` Wheel speed spread: 0.01, range 0 to 0.05, MEASURE
- `SIGMA_MODEL_LAT_M` Extra spread, sideways: 0.020 m, range 0 to 0.1, MEASURE
- `SIGMA_MODEL_VERT_M` Extra spread, height: 0.030 m, range 0 to 0.1, MEASURE

**17. Autonomy.**

- `ENABLED` Autonomous TeleOp: false, range on/off (INIT only)

**18. Pit.** Turns a broken mechanism off. All false for a match, except `DISABLE_FLOWER_CHECK` where a FLOWER pipe is yellow.

- `DISABLE_LIFT` Disable lift: false, range on/off (INIT only)
- `DISABLE_SHOVEL` Disable shovel: false, range on/off (INIT only)
- `DISABLE_WEBCAM` Disable webcam: false, range on/off (INIT only)
- `DISABLE_FORCED_PARK` Disable forced park: false, range on/off (INIT only)
- `DISABLE_INTAKE` Disable intake: false, range on/off (INIT only)
- `DISABLE_INDEXER` Disable indexer: false, range on/off (INIT only)
- `DISABLE_SHOOTER` Disable shooter: false, range on/off (INIT only)
- `DISABLE_TURRET` Disable turret: false, range on/off (INIT only)
- `DISABLE_HOOD` Disable hood: false, range on/off (INIT only)
- `DISABLE_FLOWER_CHECK` Disable FLOWER check: false, range on/off (INIT only; holding LT 1 s in INIT also flips it)
