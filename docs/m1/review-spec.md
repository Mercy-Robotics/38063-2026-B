# M1 review: correctness against the design

Status: REVIEW, 2026-12-14. Lens: correctness against `docs/design/`, `docs/m1/M1-PLAN.md`, and the user's decisions
(done-when tests present, meaningful, and passing; behavior against the spec; logic, unit, frame, and sign errors;
races; missing failure handling). Scope: the uncommitted tree (`git diff HEAD`, staged and unstaged, plus new files) and
`docs/m1/M1-REPORT.md`. No code was edited. Paths are relative to
`QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` unless they start with `QueenBee/`, `docs/`, or
`test:` (= `QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/`).

## 1. Re-run

| Check | Result |
|---|---|
| `.\gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17) | BUILD SUCCESSFUL; 95 classes, **530 tests, 0 failures, 0 errors, 2 skipped** (the M0 skips) |
| Every M1 test named in M1-PLAN.md 1, 3.7, 4, 5.4, 6.1, and 6.2 | All 57 classes present and green (`SimSquareTest` 4, `ReplayParityTest` 3, `InputsRoundTripTest` 3, `TxBudgetTest` 1, `ZeroAllocTest` 3, `UpdateOrderTest` 1, `PedroTimeSourcesTest` 4, `DeterminismTest` 3, `ArchitectureTest` 19, `RobotLoopTest` 11, and the rest) |
| Frame probe (review only, in a scratch copy outside the repo, not committed) | The sim square at start headings 2.5 rad and -2.0 rad, a square that turns 90 deg per leg, and one that crosses +/-pi every leg all end within 3.3 to 6.4 mm and 0.15 deg of the start. The rotation paths (seed offset, field-frame velocity to Pedro, heading wrap) are consistent inside the sim (see finding 10: no committed test covers them) |
| `proposal/h/shovel-v2/SHOVEL-SPEC-v2.md` | Still absent, so every shovel value correctly stays [WAIT SHOVEL-SPEC-v2]. `ShovelIO` is FLOWER only with no floor pose; `ShovelOwnerTest` holds it in main code |

The done-when gates of ARCHITECTURE.md 22 and M1-PLAN.md 1 all exist and pass. The findings below are where the code
or a gate does not match the design.

## 2. Findings

Severity: **blocker** (M1 must not be committed as is), **major** (wrong against the design or unsafe on the robot;
fix in M1 or before the first robot run), **minor** (a gap, a weaker gate, or a latent issue; fix or hand off with a
line).

No blocker was found.

### 1. MAJOR: the start-pose seed (and the alliance) are not logged inputs, so robot logs cannot replay

- Evidence: `Robot.java:155-158` (`seedPose` is a direct call from the OpMode, outside the loop's inputs);
  `localization/OdometryOnlyPose.java:42-47` (the request is held in private state); `io/MatchInputs.java:19-25` (phase,
  started, stopRequested, kind: no alliance, no seed). Replay works only because the harness re-issues the seed out of
  band: `test:sim/GoldenRuns.java:78`, `test:replay/ReplayHarness.java:94`. `test:replay/ReplayParityTest.java:115`
  proves that a different seed changes `Outputs/Drive`.
- Design: ARCHITECTURE.md 2 rule 5 (line 115) and 15 (line 1675): everything that enters a decision enters "only as a
  logged input"; 6.2 (line 588): `MatchIO` carries the alliance; 22 M9: "first golden logs from the real robot replay
  bit for bit". The seed pose comes from the AUTO start chooser at INIT and again at START (LOCALIZATION.md 6.6.4), so
  a robot log replayed without it diverges from the first leg.
- Fix: make the seed request an input: a `seedSeq`, `seedXM`, `seedYM`, `seedHeadingRad` group (in `MatchInputs` or a
  small `CommandInputs`) that `Robot.seedPose` sets, step 3 copies, step 4 logs, and step 5 applies on a new sequence
  number; replay then needs no setup hook. Add `alliance` to `MatchInputs` (`MatchSource.alliance()`). Add a
  `ReplayParityTest` case with `setup = null`.

### 2. MAJOR: tunables are read live from `QbTuning`, so a mid-loop Kinetic edit breaks replay (and the counter can lose an edit)

- Evidence: `config/TuningShadow.java:14-17` claims "the loop never reads a tunable that changed mid-loop unseen", but
  the shadow only diffs and logs (`Robot.java:291`); logic reads the static fields directly, for example
  `drive/LegEnd.java:69-77` reads `QbTuning.DrivePath.LEG_*` every loop (live while RUNNING, M1-REPORT.md 4). Kinetic
  writes those fields on its reader thread (ARCHITECTURE.md 5.2, line 324). An edit that lands after the step 3 diff
  and before step 10 is used in loop N but logged at loop N+1, so replay of that robot log differs at loop N. The sim
  golden cannot show it (its edit happens between loops). Also `TuningShadow.java:48-50`: `changes++` on a `volatile`
  int from two Kinetic threads (reader and broadcaster) can lose an increment, so a second edit can stay unseen until
  the next bump.
- Design: KINETIC-PLAN.md 3 rule 3 (line 404): "Tunables reach logic only through `TuningShadow`'s snapshot taken at the
  read phase"; ARCHITECTURE.md 25.2 item 3 (line 2439): "logic reads `TuningShadow` only".
- Fix: at step 3, logic must read a snapshot, not the live static: either (a) `TuningShadow.diff` also writes the
  observed values into a per-loop snapshot object and `LegEnd` (and every later reader of a live tunable) reads that, or
  (b) a `QbTuning` mirror class filled at step 3. Add an arch rule that only `config/` and setup code read non-final
  `QbTuning` fields. Make the counter an `AtomicInteger` (`incrementAndGet`). Add a test that writes a field from a
  second thread between step 3 and step 10 and checks that loop N still uses the old value and the log carries the
  change at the loop that used it.

### 3. MAJOR: Pedro's drive turns the drive motors to FLOAT for the whole path, and every later zero coasts

- Evidence: `io/hardware/PedroDrivetrainShim.java:53` sets `brake = false` on every `drive()`; `drive/PedroBridge.java:188`
  copies it into `DriveOutputs.brake`; `io/hardware/DriveIOHardware.java:36` and `io/hardware/CachedMotor.java:66-71`
  turn each change into a `MOTOR_MODE` slow write (4 writes, one per loop, about 4 to 8 ms each, at every path start and
  stop; the sim models the same, `test:sim/DriveIOSim.java:37-43`). Nothing sets BRAKE again: `io/DriveOutputs.java:62-71`
  (`zero()` and `safe()` keep `brake`), `drive/SticksDrive.java:20-31`, and `Robot.java:352-357`, `:382` (the
  SAFE_ALL, STOP, and INIT zeros). So after a path has run, a Pedro exception (sticks-only with zero sticks in AUTO), a
  NaN power (written as 0), a READ or INTENT fault (SAFE_ALL), and STOP all leave the robot coasting instead of braking.
- Design: ARCHITECTURE.md 7.2 (zero power is the safe output; the NaN row "Written as 0"); 5.6 (mode changes are rare
  setup writes, "Mode setup happens once in INIT"); the zero-power behavior is a mode, not a per-loop drive command.
- Fix: keep BRAKE as the drive's zero-power behavior; `PedroBridge` should not mirror Pedro's `drive()` into
  `DriveOutputs.brake` (map only an explicit `stop(false)` coast request, or ignore it). Make `DriveOutputs.safe()` set
  `brake = true`. Add a `RobotLoopTest` case: after a Pedro path, a drive fault and STOP send BRAKE (no FLOAT), and a
  `TxBudgetTest` window that includes a path start shows no `MOTOR_MODE` writes.

### 4. MAJOR [VERIFY on a hub]: every servo's PWM is enabled in INIT before any position, which can move positional servos in INIT

- Evidence: `io/hardware/HardwareParts.java:208-213` queues `queueSetup()` for every CH and EH output at build time;
  `io/hardware/CachedServo.java:46-50` and `CachedCrServo.java:46` queue `SERVO_PWM_ENABLE`; `io/hardware/SdkDev.java:158-163`
  calls `PwmControl.setPwmEnable()`. This covers the hood, the visor, the LED, and the FLOWER shovel (EH servo 0). No
  `setPosition` precedes it (`Robot.java:381-393` sends no mechanism output in INIT). On the REV hub an enabled PWM
  output drives the servo to the hub's held pulse width (power-on default 1500 us [VERIFY], or the last OpMode's), so
  the hood, the visor, and the full-width shovel can move in INIT. `io/hardware/HubIOHardware.java:144-148` does the
  same after an EH recovery while the shovel is not commanded. The sim does not model it, so no test can see it.
- Design: ARCHITECTURE.md 5.1 (line 311) "Nothing moves in INIT"; 7.2 START stagger (servos on loop 2); M1-PLAN.md 3.3
  (shovel: "nothing is sent and nothing moves" until commanded).
- Fix: do not enable servo PWM at INIT. The SDK enables PWM on the first `setPosition`/`setPower`, which the stagger
  already places on RUNNING loop 2. After a hub recovery, re-enable only a servo whose output is dirty and commanded,
  and only by re-sending its position. If an explicit enable is kept, send the position first. Check on the hub in
  FL-01 (servo on a bench, INIT only, watch for motion).

### 5. MINOR: a Pedro exception is swallowed with no alert, no log line, and no `sticksOnly` state

- Evidence: `drive/PedroBridge.java:194-197`, `:216-222` catch and switch to sticks, but nothing reads `failed()` outside
  tests (`Robot.java:342-348`, `:331` set `state.sticksOnly` only from `PhaseGuard`). So `PHASE_DRIVE` is never raised
  and the log has no record of why AUTO stopped driving.
- Design: ARCHITECTURE.md 7.2 row 1 ("Logs once, raises an alert"); M1-PLAN.md 3.1 `PhaseGuard`; AUTO-SPIN 6.1 (logging
  that proves the cause).
- Fix: after switching, rethrow once so `PhaseGuard` records `DRIVE` (Robot's STICKS_ONLY path then zeroes this loop),
  or give `PedroBridge` a fault hook that calls `PhaseGuard.fault(LoopSection.DRIVE, e)`. Test: a throwing follower
  raises `PHASE_DRIVE` once and sets `RobotState.sticksOnly`.

### 6. MINOR: an active path keeps driving on a held pose when the Pinpoint stops being READY

- Evidence: `drive/PedroBridge.java:163-179` checks the odometry status only before a path starts; while `active`, the
  follower runs on whatever `RobotState` holds. `localization/OdometryOnlyPose.java:69-71` holds the last pose and
  `:86-92` keeps the last velocity when a reading is refused, so Pedro pushes against a frozen pose and `LegEnd` sees a
  stale speed until the 6 s budget ends.
- Design: ARCHITECTURE.md 7.2 (line 681) "Pinpoint lost at runtime: ... Pedro paths stop"; LOCALIZATION.md 6.6.3 (5
  refusals in a row: the path stops with zero drive power). `OdometryGuard` is M3, and the M1 report's M3 handoff names
  `PoseGuard` but not the path stop.
- Fix: an interim rule in `PedroBridge`: while active, if `!state.poseUsedThisLoop` for N loops [TUNE, 5], stop
  following and output zero (record the reason); zero the held velocity in `OdometryOnlyPose` when a reading is
  refused. At least add the line to the M3 handoff so `OdometryGuard` wires the stop into `PedroBridge`.

### 7. MINOR: a robot-log replay diverges after any step fault, because faults are not inputs

- Evidence: `Robot.java:201-250`: a READ or BULK_CLEAR exception sets `safeAllThisLoop` and zeroes every output, but the
  fault is not in the log; replay of that loop does not throw and writes the normal outputs.
- Design: ARCHITECTURE.md 15 (replay bit for bit; decisions only from logged inputs).
- Fix: log the steps that faulted this loop (a bit mask in `LoopContext` or a `Faults` input) and have replay apply
  the same safe actions; or document that parity is checked only up to the first fault and have `ReplayHarness` stop
  there with a reason.

### 8. MINOR: the IMU read is three transactions counted as one, and it allocates

- Evidence: `io/hardware/SdkDev.java:243-253` calls `getRobotYawPitchRollAngles`, `getRobotAngularVelocity`, and
  `getRobotOrientationAsQuaternion` (each an I2C read on the hub IMU, each returning a new object), while
  `io/hardware/ImuIOHardware.java:64` counts one `I2C_READ`. The yaw and the quaternion also come from different
  samples. During an IMU burst (every loop) that is 3 transactions per loop and three objects; `TxBudgetTest` and
  `tx-golden.json` count one.
- Design: ARCHITECTURE.md 5.4, 5.5 (exact counts; the burst is 1 transaction per loop), TEST-PLAN.md 3.6 (zero
  allocation in match mode).
- Fix: read the quaternion once and compute yaw, pitch, and roll from it in pure code; read the angular velocity
  (2 transactions, counted as 2 in hardware and sim). Mark the remaining SDK allocation [MEASURE FL-01]. Also note
  that `IMU.initialize` (the `IMU_REINIT` slow write) may block far longer than a slow write [VERIFY FL-01].

### 9. MINOR: `OutputCache` silently keeps the last power on a NaN for every non-drive channel

- Evidence: `io/OutputCache.java:79-81` returns "do not send" for NaN or infinity, so a turret, lift, flywheel, intake,
  or indexer power that goes NaN leaves the motor at its last power. Only `DriveOutputs` turns NaN into 0.
- Design: ARCHITECTURE.md 7.2 NaN row and AUTO-SPIN C5 (keeping the last power on NaN is the failure being fixed).
- Fix: for motor and CR-servo channels, treat NaN or infinity as an exact 0 (sent the same loop) and count a fault
  with the device; keep "do not send" for positional servos. Add `OutputCacheTest` cases.

### 10. MINOR: no committed test drives at a non-zero heading or checks a turning path

- Evidence: every driving test starts at heading 0 and keeps it (`test:sim/Scenarios.java:111-120`,
  `test:sim/SimSquareTest.java`, `test:drive/PedroSpikeTest.java:42`, `test:budget/ZeroAllocTest.java:133`).
  `drive-quiet` turns (tangent heading through pi) but asserts only hashes and transaction counts. So the seed-offset
  rotation, the field-frame velocity handed to Pedro, and the heading wrap are not covered by any gate. The review's
  scratch probe shows they work today (section 1).
- Fix: add `SimSquareTest` cases at a start heading of about 2.5 rad and with a heading change per leg that crosses
  +/-pi, with the same end tolerance; assert the `drive-quiet` truth stays within a band of the path.

### 11. MINOR: `ZeroAllocTest` does not hold Queen Bee's drive-step code to 0 bytes

- Evidence: `test:budget/ZeroAllocTest.java:44-50` puts `PedroBridge`, `LegEnd`, and the shims inside the Pedro
  allowance (`QueenBee/TeamCode/src/test/resources/budget/pedro-alloc.json`, 4,000 B per loop); `io/hardware/PedroLocalizerShim.java:80-86`
  allocates a `MotionState`, a `Pose`, and a `Velocity` per changed loop.
- Design: M1-PLAN.md 1 ("0 bytes from Queen Bee code; Pedro and Kinetic ... measured on their own").
- Fix: measure the `follower.update(dt)` and `follower.follow` calls on their own (an `AllocMeter` window around them
  inside a test-only wrapper) and hold the rest of the drive step to 0 bytes, or record the shim's three objects per
  loop as the Queen Bee share with a reason.

### 12. MINOR: `TxBudgetTest` DRIVING_QUIET is lighter than G2 asks

- Evidence: `test:budget/TxBudgetTest.java:36-37` (no turret or flywheel); `tx-golden.json` DRIVING_QUIET averages 5.96
  per loop against the design's quiet loop of about 10 (ARCHITECTURE.md 5.4: 2 turret writes per loop).
- Design: M1-PLAN.md G2: "driving plus a scripted turret power that changes every loop, flywheel idle".
- Fix: script the turret power (it needs no controller) in the DRIVING_QUIET case and re-record the golden with a
  reason; keep the M5 re-record handoff for the real controllers.

### 13. MINOR: EH slow writes still run while the Expansion Hub is quarantined

- Evidence: `io/hardware/CachedMotor.java:98`, `CachedServo.java:53`, `CachedCrServo.java:53` (`slowWrite` ignores
  `OutputCache.quarantined`); `io/SlowWriteQueue.java` `runOne`. After a recovery re-queues about 9 EH setup writes
  (`io/hardware/HubIOHardware.java:144-148`), a second loss inside those loops makes each queued write wait for an EH
  timeout on the OpMode thread.
- Design: ARCHITECTURE.md 7.2 EH quarantine ("every per-loop EH read and write stops at once").
- Fix: skip (and keep queued, or drop and re-queue on recovery) any slow write whose device's hub is quarantined.

### 14. MINOR: `ShovelOwnerTest` does not scan the sim shovel

- Evidence: `test:arch/ShovelOwnerTest.java:43-48` scans only team main files; M1-PLAN.md 3.3 names the sim plant in the
  "no floor pose anywhere" rule. `test:sim/ShovelPlant.java` and `ShovelIOSim.java` are clean today.
- Fix: include the test `sim` shovel files in `noFloorOrScoopInTheShovelCode`.

### 15. MINOR (process): the tree holds more than M1

- Evidence: `HEAD` is still `4c411a8`, so `git diff HEAD` is the Docs pass, M0, and M1 together (M1-PLAN.md 2 expected
  M0 committed first); `LICENSE`, `QueenBee/KINETIC-LICENSE.md`, and `README.md` have unstaged edits and `NOTICE` is
  untracked, none of them M1 work.
- Fix: commit the Docs pass and M0 first, then the five M1 commits of M1-REPORT.md 8 with path-based staging; leave the
  license and README edits to their own run.

## 3. Checked and correct

- Step order, one clock read, reads before logic, writes after, `recordInputs` before fusion, `Kinetic.loop()` once and
  last (`UpdateOrderTest`); nothing but zero drive, LED, and requests in INIT; START stagger (drive and turret, then
  servos with the motor powers held at 0, then the motors and lift); STOP sends every safe output.
- Mecanum mixes: `MecanumMath`, `PedroDrivetrainShim.mix`, and `DriveOutputs` all use FL, BL, FR, BR with +y left and
  CCW turn positive; the stick signs in `SticksDrive` match the SDK gamepad axes.
- `OdometryOnlyPose`: the offset rotation and the velocity rotation are correct (probe in section 1); a seed lands only
  on a READY, connected, finite reading; the seed loop is marked and `PedroBridge` refuses to start on it.
- Pinpoint safety (AUTO-SPIN 6.1 and 8): no zero, reset, or position write in M1 code; CRC only at firmware 3 or newer;
  Pedro's `PinpointLocalizer` never built; `setPose` and `reset` on the shim record only.
- Turret and lift encoder signs undo the motor object's direction before applying their own (N30).
- `LinkWatch`, `OutputCache` (exact 0 always sent, keep-alive, dirty marks, quarantine), `I2cSchedule` (no two paced
  reads, burst outside the rule), `SlowWriteQueue` (no stop kind, one per loop), `ByteRing` (single producer and
  consumer, whole frames), `DtGuard` (cap 0.05 s, gap over 0.15 s in ns).
- `ShovelIO`: FLOWER only, `commanded = false` sends nothing, a second channel is never driven on a one-channel shovel,
  every value [WAIT SHOVEL-SPEC-v2], a PLACEHOLDER finding at build.
