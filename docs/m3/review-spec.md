# M3 review: correctness against the design

Status: REVIEW, 2026-12-14, of the staged M3 diff (CORE A, SPIN, FUSION, SIM, CORE B) in `code/`, read against
`docs/design/` (LOCALIZATION.md 4, 6.2, 6.4 to 6.6.8, 8.6, 8.10, 11.3, 12.3; TEST-PLAN.md 6.14), `docs/m3/M3-PLAN.md`
section 1, and `docs/m3/M3-REPORT.md`. No code was changed. Paths: `M/` =
`QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`, `T/` = the same under `src/test/java`.

## Re-run results

| Check | Result |
|---|---|
| `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17, the default `qb.timing=strict`) | **967 tests, 1 failure, 8 skipped.** The failure was `LocCpuBudgetTest`: p95 48.2 us against a 37.5 us limit, while other runs loaded the machine. Re-run alone, it passed with p95 21.5 us. See finding 10 |
| Done-when classes of M3-PLAN 1.1 and 1.2 | All present. All pass except the one timing failure above. `AutoSpinSimTest` has 7 nightly skips |
| `python tools/guards/check_public.py` | Clean. The only warning is the known pinned-Kinetic one (`KineticProject.java:104`) |
| `python tools/kinetic/pin.py --check`, `python tools/qbdata/emit.py --check` | Both match |
| `docs/design/` and `com/kinetic/` | Unchanged |

## Findings

Findings are ordered by severity: blocker, then major, then minor. No finding blocks driving with every fusion source
off. Findings 1 to 4 are in the bring-up-critical AUTO chain. Finding 5 means the milestone is not yet done by its own
done-when list.

### 1. MAJOR: SpinWatchdog rule 2 always sees a commanded path turn of 0, so any planned turn in place trips it

- **Evidence.**
  - `M/drive/DriveStep.java:31`: `pathTurnRadPerS()` defaults to 0.
  - `M/drive/PedroBridge.java:326-339` overrides only `following()` and `headingErrorRad()`. No class implements
    `pathTurnRadPerS`.
  - `M/Robot.java:366` passes `d.pathTurnRadPerS()`, which is always 0, into
    `M/localization/LocalizationStep.java:231`.
  - `M/localization/SpinWatchdog.java:141`: `cond` is true whenever the healthy IMU turns faster than 90 deg/s while
    the translation is under 0.1 m/s.
- **Effect.** A Pedro path that turns the robot in place faster than 90 deg/s for 1 s trips the watchdog. Examples are
  a heading change at the start of a leg, or the "planned 180 deg pre-turn" that the 6.6.6 and done-when text says
  must never trip it. The trip is `SPIN_WATCHDOG` plus a hold for the rest of AUTO.
- **Why the tests miss it.** `T/localization/SpinWatchdogTest.java:96` sets `pathTurnRadPerS` to 250 deg/s by hand, so
  it passes. The wired robot never supplies that value. The PR races use the square route, whose turns stay under the
  limits.
- **Fix.**
  - Implement `PedroBridge.pathTurnRadPerS()`: the rate of change of the path's target heading, or Pedro's heading
    feedforward, on the last step.
  - Add a `RobotLocWiringTest` case: a sim path with an in-place 180 deg turn at about 150 deg/s must not trip the
    watchdog.
  - Until that lands, gate rule 2 on `following()` together with a known path turn.

### 2. MAJOR: HeadingCheck counts a confirmed Pinpoint reset as a turn, which gives a false HEADING_DISAGREE (or IMU mode in TeleOp)

- **Evidence.**
  - `M/localization/HeadingCheck.java:208-216`: `pinU += Angles.error(lastPinRaw, pinpointHeadingRad)` on every
    accepted reading.
  - On the loop a reset is confirmed, `OdometryGuard` accepts the new heading (`M/localization/OdometryGuard.java:346-356`,
    `take` at :233). The whole reset step therefore lands in `pinU`, which drives both the 2 s window (`:313`) and the
    seed check (`:321`).
  - Nothing tells HeadingCheck about `sig.resetSeen`. `LocalizationStep` re-seeds it only at the INIT confirm (`:141`)
    and at the START assert (`:165`). The ring is never cleared.
- **Effect.**
  - **AUTO.** A runtime Pinpoint restart (6.6.7) puts the power-up heading step into the window, and two checks
    (0.2 s) give `HEADING_DISAGREE` and a hold.
  - **START during a zero.** The same happens when a GyroGuard zero lands within 2 s of START, if the zero moves the
    heading. That case is now allowed by deviation 4 (finding 6). A full `resetPosAndIMU` always moves the heading;
    `recalibrateIMU` may [VERIFY].
  - **TeleOp.** The same restart switches the heading source to the IMU for the rest of the OpMode. That is not the
    6.6.7 recovery, which is a re-seed, SUSPECT, and a still re-zero.
  - **The gate at START.** `HeadingGate`'s `GATE_IMU_DISAGREE` also reads the polluted since-seed values until the
    START re-seed lands.
  - **Sim evidence.** This may be part of the nightly R7 failure (restart mid-AUTO) and of the R3 failure
    (`GATE_IMU_DISAGREE`).
- **Fix.**
  - Pass `sig.resetSeen` (and `pinpointBack`) into `HeadingCheck.process`.
  - On a confirmed reset, set `lastPinRaw` to the new heading without accumulating, so the reset step counts as 0
    turn.
  - Re-seed the seed check after a reset.
  - Add tests to `HeadingCheckTest`: a reset with a 30 deg heading step while still gives no trip in AUTO, and no IMU
    mode in TeleOp.

### 3. MAJOR: ODOM_UNRELIABLE latches a hold for the rest of AUTO, so the 0.3 s "coast" and the PINPOINT_BACK resume cannot happen in AUTO

- **Evidence.**
  - `M/localization/LocalizationStep.java:173-176` calls `sig.latchHold(ODOM_UNRELIABLE)`. `LocSignals.latchHold`
    keeps the hold until `reset()`.
  - 5 refusals in a row (`OdometryGuard.unreliable()`) is 0.1 s at 50 Hz. A 0.3 s Pinpoint loss therefore always
    latches once the START assert has passed.
- **What the design says.**
  - 6.2: "runtime loss of 0.3 s (no LOST, coast)", and after `PINPOINT_BACK`, "Paths resume only at LOCKED or
    COASTING".
  - 6.6.3: ODOM_UNRELIABLE "stops the current path with zero power". It does not say the hold lasts for the rest of
    AUTO.
- **Corroboration.** The nightly R7 (a 0.3 s power loss mid-AUTO) fails with an unexpected `ODOM_UNRELIABLE`
  (M3-REPORT 5.1).
- **Why the tests miss it.** `T/sim/LocFaultMatrixTest.java:49-51` accepts either outcome, a hold with any reason or
  no hold, so "loss 0.3 s" passes even though the robot stops for the rest of AUTO.
- **Fix.**
  - Make ODOM_UNRELIABLE a non-latched stop: hold while `unreliable()` or `pinpointLost`, then release on
    `PINPOINT_BACK` once trust is LOCKED or COASTING (finding 4).
  - Keep the permanent latch only for the 6.6.5 gate, `HEADING_DISAGREE`, and `SPIN_WATCHDOG`.
  - Tighten the fault-matrix rows: 0.3 s must end with no hold and the route driven; 1 s and 5 s must end held or
    resumed by the trust rule.
  - Ask the user if the permanent stop was intended (R-SPIN-1 covers heading faults only).

### 4. MAJOR: Heading SUSPECT and the trust state gate nothing

- **Evidence.**
  - `PoseState.trust` has no reader outside `localization/`. `headingSuspect` is read only by
    `M/Robot.java:399`, for an alert.
  - `M/localization/QbLocalizer.java:488` sets `ownSuspect` on `PINPOINT_BACK`, and `GyroGuard.java:258-260` sets
    SUSPECT on a foreign reset, but neither `LocalizationStep` nor `PedroBridge` acts on them.
- **What the design says.**
  - 6.2: "Paths resume only at LOCKED or COASTING".
  - 6.6.7: "While SUSPECT, paths need the heading confirmed by a healthy IMU (seed check from the re-seed) or a tag
    lock; otherwise the robot holds as in 6.6.5".
- **Effect.** In TeleOp, Pedro assists (and in AUTO once finding 3 is fixed) restart on an UNCERTAIN pose with an
  unconfirmed heading after a Pinpoint restart.
- **Fix.**
  - Add a non-latched AUTO hold, and a PedroBridge refusal (`HOLD`, or a new `UNTRUSTED`), while
    `loc.headingSuspect && !confirmed` or `loc.trust` is UNCERTAIN or LOST. Confirmed means a healthy-IMU seed check
    has passed since the re-seed, or a tag lock.
  - Test it in `PinpointLossTest` and `LocFaultMatrixTest`.

### 5. MAJOR: The M3 done-when list is not met. The APPLY divergence has a likely root cause in SHADOW's additive offset

- **Gates that are measured but not asserted, or that fail.** M3-PLAN 1.2 says "All of these pass", and ARCHITECTURE
  22 lists ModeCompare and the error bands for M3. These do not pass:
  - **`LocSimTest` 18.2 bands** (`T/sim/LocSimGate.java`, `CALIBRATED = false`). Re-run: fresh-fix p95 46 mm
    (band 30), match p95 81 mm (band 80), heading p95 2.47 deg (band 1.0), NEES 21 (band 2 to 4).
  - **`ModeCompareTest`** (`APPLY_GATE_PASSES = false`). SHADOW and APPLY separate by 0.2 to 1.8 m.
  - **`AutoSpinSimTest`.** 6 of 10 nightly races fail. The R4 control run does not show the spin (0 of 50), so the
    race set does not yet prove the guards prevent anything.
  - **The `g01-m3-loc` golden** is not recorded.
  - **`ReplayParityTest` in APPLY** is not run.
- **Likely root cause of the divergence (PLAUSIBLE; verify before fixing).**
  - The pinned estimator's fused pose is `odometry + (ox, oy)` and `heading + oh` (additive; `com/kinetic/KineticPoseEstimator.java`
    header, math step 1). QbLocalizer mirrors this at `M/localization/QbLocalizer.java:706-708`.
  - In SHADOW, a heading correction `oh` therefore never rotates later odometry displacements.
  - In APPLY, the fold rotates `T` about the robot (`RangeLayer.foldEstimatorCorrection`), so it does.
  - The two modes then separate by about the distance driven times `oh`. At 1 to 5 deg of heading offset (M3-REPORT
    5.2) over 10 to 20 m, that is 0.2 to 1.7 m, which matches the measured 0.2 to 1.8 m. The divergence also starts once
    FULL fixes have built an `oh`.
  - The same effect biases the shipped SHADOW pose between fixes.
  - LOCALIZATION.md 12.3 ("the best pose is the same in both modes by design") does not hold for heading corrections
    with this estimator.
- **Fix.**
  - Confirm the cause by running `ModeCompare` with every tag frame forced to XY (heading std 10 rad). If the
    separation drops to fold-timing noise, the cause is confirmed.
  - Then choose one:
    - (a) Fold heading corrections into `T` in both modes. QbLocalizer owns `T`, and the estimator's heading offset
      would then stay near 0.
    - (b) Compute the SHADOW best pose as a rigid transform of `T o odo` about the correction point.
  - File a generic Kinetic request for a rigid-transform offset.
  - Record each unmet gate as an explicit user decision: M3-REPORT 7 items 2 and 3 already ask, but the R4 control and
    the nightly races are not in that list.

### 6. MINOR: Deviation 4 lets AUTO run on a zero with no drift check

- **Evidence.** `M/localization/GyroGuard.java:567-572` turns ZEROING into OK when the zero lands after START.
- **What the design says.** 6.6.5 `GATE_GYRO` requires "a still zero with a passed drift check".
- **Mitigation.** The zero was requested from a still window, and the seed check backs it up after about 6 s.
- **Effect.** The 0.25 s zero itself was never checked: a bump during it is exactly C1.
- **Fix.** Ask the user to choose:
  - keep it (log `GYRO_UNCHECKED` and show it on the INIT and QB-AUTO lines); or
  - hold for one still drift window after START, bounded by the 2 s gate retry.

### 7. MINOR: GATE_TAG_DISAGREE reads only this loop's frame and compares it with a heading that frame already moved

- **Evidence.** `M/localization/LocalizationStep.java:222-224`. `tagFixValid` is this loop's accepted FULL frame only,
  and `fusedHeadingRad = pose.headingRad` already includes that frame's estimator gain (both modes fuse).
- **What the design says.** 6.6.5: "a tag fix accepted since START (or in the last 2 s of INIT)".
- **Effect.** The disagreement is under-read by the factor (1 - gain), and it is skipped on every loop without a frame.
- **Fix.** Keep the last accepted FULL frame's solved heading and its capture time from the last 2 s of INIT onward.
  Compare it with the pre-update heading at capture (`prH`, `TagUpdate.java:324`).

### 8. MINOR: The Pedro view follows raw odometry steps across a reset or re-seed

- **Evidence.** `M/localization/PoseViews.java:73-80` adds `odo - lastOdo` with no reset awareness.
  `QbLocalizer.java:787` passes the raw Pinpoint-frame pose even on a confirmed reset or `PINPOINT_BACK`.
- **What the design says.** 11.3: "Pedro never sees a jump".
- **Effect.**
  - A reset step under the snap limits (0.15 m, 5 deg) stays in the Pedro view and slews out at 5 deg/s.
  - A larger one is fed to Pedro while a path runs.
- **Fix.** On `relocalizedThisLoop` from a reset, a re-seed, or `PINPOINT_BACK`, re-base `lastOdo*` before the
  follow step. Test it in `PoseViewsTest`.

### 9. MINOR: The GyroGuard IMU stillness witness gets about 2 samples a second in INIT

- **Evidence.**
  - `M/localization/LocalizationStep.java:243`: `fastHeading` is off in INIT.
  - `M/io/I2cSchedule.java:81`: the IMU is read every 25th loop.
- **What the design says.** 6.6.1: the IMU is "read every INIT loop (INIT has no loop budget to protect)".
- **Effect.** The rate leg judges a 1 s window on 2 or 3 samples. The yaw-change fallback (`GyroGuard.java:476-479`)
  helps but cannot see a turn that reverses within the window.
- **Fix.** Set `imuReq.fastHeading` (or a burst) from the INIT confirm until START.

### 10. MINOR: `LocCpuBudgetTest` fails in the default strict mode under machine load

- **Evidence.**
  - This review's first full run: p95 48.2 us against the 37.5 us limit (`T/budget/LocCpuBudgetTest.java:44`).
  - Re-run alone: 21.5 us.
  - M3-REPORT 1 shows the gate with `-Pqb.timing=ci`, not the plan's default command.
- **Fix.** Either take the strict figure as the best of 3 to 5 timed passes, or state in the report and in CI that the
  PR gate is `qb.timing=ci`.

### 11. MINOR: The START-wait hold is labeled GATE_ODOM

- **Evidence.** `M/localization/LocalizationStep.java:237` falls back to `GATE_ODOM` when the hold comes from
  StartAssert WAITING.
- **Effect.** The INIT line reads "HOLD GATE_ODOM" during the START wait, which misleads the post-match review.
- **Fix.** Use a `START_WAITING` reason, or reuse `START_POSE_NOT_SEEN` once given up.

### 12. MINOR: The 6.6.8 events carry no values

- **Evidence.**
  - `M/Robot.java:151-156` builds `"LOC " + eventName` once.
  - `M/Robot.java:404-408` writes only that string: no hold reason, no drift deg/s, no raw reading.
  - No event goes to the WPILOG.
- **What the design says.** 6.6.8: "Events (each with its values)", "every OdometryGuard refusal with the raw
  reading", and QB-AUTO lines with the reason and drift.
- **Note.** Replay can rebuild most of this from the inputs, but the QB-AUTO copy exists for when the WPILOG is
  missing.
- **Fix.** Add a preallocated per-event value block. The text line can be formatted on the writer thread.

### 13. MINOR: The turret zero is assumed valid while tags are on by default

- **Evidence.**
  - `M/localization/LocalizationStep.java:189`: `turretZeroValid = in.turret.connected`, marked [VERIFY M5].
  - `QbTuning.Loc.TAGS_ENABLED = true`.
- **Effect.** Before M5's TurretZero, a turret not at raw count 0 at power-up makes every FULL fix pull the fused
  heading by the turret offset (8.9). In SHADOW the fused heading is what Pedro follows, so bring-up would drive with
  a heading bias.
- **Fix.** Until M5, either:
  - set `TAGS_ENABLED` false (or force XY mode); or
  - document it as a bring-up step: start with the turret on its stop.

### 14. MINOR: TILT_UNKNOWN never clears with no IMU

- **Evidence.** `M/localization/TiltWatch.java:207-215`. With the IMU disconnected, a bump makes the state
  TILT_UNKNOWN, and the burst is extended for as long as the state is not LEVEL. It is not LEVEL forever, because LEVEL
  needs fresh samples.
- **Effect.** One bump turns tags off (`ROBOT_TILTED`) for the rest of the OpMode, and the step noise of factor 1
  inflates P until trust is LOST.
- **Note.** The design's "never LEVEL from silence" allows this. M3-REPORT 6 lists it as [VERIFY].
- **Fix.** User decision: with the IMU absent (not merely silent), skip the burst and keep LEVEL. Say so on the INIT
  line.

### 15. MINOR: The START re-assert does not rebuild `T` on the normal path, and the Pedro read-back is missing

- **Evidence.** `M/localization/LocalizationStep.java:164-169` seeds only when `sa.retaken`.
- **What the design says.** 6.6.4 step 3: "rebuild `T` once more from that reading and the start spot ... Pedro's own
  pose is then read back; it must match within 0.5 in and 1 deg".
- **Fix.** Either:
  - re-seed on every assert; or
  - record it as a deviation, because the INIT refinement (8.10) would be discarded.

  Then add the Pedro read-back check to `PedroBridge` (the Pedro view against the best pose on the assert loop).

### 16. MINOR: Done-when tests that do not test what the plan says

- **`RobotLocWiringTest`.** The plan asks for the step order "guards, then QbLocalizer, then the gates" (M3-PLAN
  1.1). The test checks only the hold, the outputs, and the publish. Add an order probe (the event bits of one loop in
  sequence), or a `LocalizationStep` spy.
- **`LocFaultMatrixTest`.** See finding 3.
- **`SpinWatchdogTest`.** See finding 1.

### 17. MINOR: Two documented behavior changes outside the design need user sign-off

- **Single-CELL creep guard.** `Loc.TAG_CREEP_MM`, `TAG_CREEP_TAU_S`; M3-REPORT 4 item 7 and 7 item 1.
- **The heading gate runs only before the first path.** `LocalizationStep.java:205-209`; the design re-checks within
  3 s. `HeadingGate.mustCheck` (`HeadingGate.java:122`) exists but is unused.

Both are listed in the report. Keep them out of the commit message's "matches the design" claim until the user
decides.

## What was checked and found correct

- **Frame conversions.** `QbLocalizer.ftcX/ftcY/ftcHeading` (`:202-214`), and the offset and fold rotations
  (`:619-623`, `:686`), match LOCALIZATION.md 3.1. The std-dev axis swap in `TagUpdate.send` (`:603`) is correct.
- **The GARDEN and LOADING ZONE anchor poses and their BLUE half-turn mirror** (`ContactAnchors.java:151-258`).
- **Mecanum turn and left signs** in `SpinWatchdog.turnOf` and the anchor `left` command, against `MecanumMath`.
- **Heading wraps.** HeadingCheck accumulates unwrapped deltas. HeadingGate and the Pedro slew use
  `Angles.distance`/`normalize`.
- **OdometryGuard's reset confirmation.** ZERO and JUMP candidates count only after 3 agreeing readings, and a
  near-zero after a zero is not refused once the good pose is zero.
- **The AUTO hold.** Exactly 0 power with `POSE_HOLD` and brake, in AUTO RUNNING only (`Robot.java:459-462`,
  `PedroBridge.java:203-209`, `:272`).
- **Public-repo guard** clean. Pin and generated config unchanged.
