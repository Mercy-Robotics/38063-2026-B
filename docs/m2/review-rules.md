# M2 review: rules and robustness

Status: REVIEW, 2026-12-14. Adversarial review of M2 (FieldLab) as staged in the main working tree against `343be98`
(300 files; `git diff --cached`, nothing unstaged), with [M2-REPORT.md](M2-REPORT.md) as the claim under test. Lens:
house style, holds not toggles, loop budget and zero allocation, thread safety, the Kinetic roadmap rule, the IO seam,
the public-ready rules, and test quality. No code was edited.

## Re-run results

| Check | Result |
|---|---|
| QueenBee `--offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17) | BUILD SUCCESSFUL; **680 tests, 0 failures, 1 skipped** (`QbConfigInvariantsTest.i14MassIsUnderTheCapAfterApproval`), as reported |
| FieldLab `--offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (tests forced with `--rerun`) | BUILD SUCCESSFUL; **49 tests, 0 failures** |
| `tools/fieldlab` tests | 15 OK |
| `tools/guards` tests | 41 OK |
| `tools/qbdata` tests | 82 run, 1 failure: `test_extract...test_the_snapshot_read_equals_the_committed_data` (the known live-CAD snapshot failure, not M2's) |
| `emit.py --check`, `pin.py --check` | match (9 generated files; QueenBee and FieldLab Kinetic copies, 127 files) |
| `check_public.py` | **FAILS (exit 1): 1 finding**, see B1. The report says "clean". |

Severity: **blocker** (must fix before commit), **major** (fix before the first FieldLab session), **minor** (fix when
the file is next touched, or record as a deviation). "Plausible" marks a finding that depends on hub behavior not
proven on the laptop.

## Blocker

### B1. The public guard fails on the M2 report itself
- Evidence: `docs/m2/M2-REPORT.md:18` quotes the pinned-Kinetic warning's number as a literal. `python
  tools/guards/check_public.py` prints `docs/m2/M2-REPORT.md:18: number ... matches the local field CAD inventory` and
  exits 1. CI's guard job and `tools/precheck` run this check, so the first push goes red, and the report's results
  table and gate rows ("`check_public.py` clean") are false.
- Fix: describe the warning without the number (for example "the only warning is the existing pinned-Kinetic
  `KineticProject.java` line"), re-run `check_public.py`, and correct the report's results row.

## Major

### M1. The stop keys work on gamepad 1 only
- Evidence: `FieldLab/.../fieldlab/FieldLabOpMode.java:98` and `:117` pass only `gamepad1` to the guard;
  `FieldLabGuard.buttons(Gamepad)` (`FieldLabGuard.java:353`) takes one pad. ARCHITECTURE.md 14.1 (the rule
  FieldLabGuard copies, M2-PLAN.md G7): "X, B, and BACK on **either gamepad** always stop". The runbook
  (`FIELDLAB-RUNBOOK.md:20`) says "X, B, and BACK always stop" with no pad named, so a second person holding gamepad 2
  during FL-02 or FL-09 part d believes they can stop the robot and cannot.
- Fix: in `FieldLabOpMode`, compute `buttons(gamepad1)` and `buttons(gamepad2)`; feed `(b1 | b2) & STOP_KEYS` as a
  stop on either pad, and declared keys and A from gamepad 1 only (or from either, documented). Add a
  `FieldLabGuardTest` case for a gamepad 2 stop, and name both pads in the runbook.

### M2. FL-09 part d keeps spinning, unchecked, when the hub IMU read fails
- Evidence: `Fl09LimelightLatency.java:232-233` take `imuYaw` and `imuRate` from `Devices.imuYawRad()` and
  `imuYawRateDps()`, which return NaN on any failure (`Devices.java:262-284`). `sense()` halts only on a rejected
  Pinpoint read or a tripped `HeadingCheck` (`:234-241`), but `HeadingCheck.update` skips a non-finite heading
  without tripping (`HeadingCheck.java:51-53`). In the sweep (`Fl09LimelightLatency.java:289-298`) a NaN `off` matches
  neither reversal test, so `dir` never flips, and `measured` becomes 0, so `u = 1.5 * target / gain` is clamped to
  0.4: the robot turns in one direction at up to 0.4 power on the floor for every remaining rate (up to about 80 s),
  with the AUTO-SPIN cross-check silently off. The AUTO-SPIN rule is "cross-check ... and stop (zero power) on
  disagreement"; losing one side of the check must count as a disagreement, not a pass. The probe has the same hole:
  a NaN yaw passes `Math.abs(dps) < PROBE_MIN_DPS` (`:265`) and stores a NaN gain.
- Fix: in `sense()`, once `phase > 0`, `halt(...)` on a non-finite `imuYaw` or `imuRate` (or after N consecutive
  bad IMU reads, N small and [est]); make `HeadingCheck.update` return a distinct "unchecked" state the card treats as
  a stop while moving; reject a non-finite probe gain. Add `HeadingCheckTest` and a card-level test for both.

### M3. FL-09 part d (a floor run) has no stall or frozen-localizer stop
- Evidence: ARCHITECTURE.md 14.1 and KINETIC-PLAN.md G42: the guard gives, "on floor runs, a stall and
  frozen-localizer stop with Phase C's numbers (power at least 0.3 for 0.75 s with pose speed under 1 in/s ...)".
  `FieldLabGuard` has no such check, and part d (`Fl09LimelightLatency.java:288-306`) commands up to 0.4 (the 180
  deg/s rate saturates the clamp) for 20 s per rate with no check that the robot is actually turning; only the 0.5 s
  probe at 0.15 power (`:259-275`) ever checks motion.
- Fix: add the floor stall rule to the guard (a `mustStop(power, speed)` style input, matching the proposed
  `KineticTestGuard` signature) and feed it the commanded power and the IMU yaw rate (or Pinpoint pod speed) in part d.

### M4. FL-01's EH side-probe thread is never stopped on a guard stop or a Driver Station stop
- Evidence: `Fl01HubCosts.java:594-608` starts `FlEhProbe`, a daemon thread looping `while (probing)` on EH bulk
  reads; only the normal end of phase 3 sets `probing = false` (`:549`). `onGuardStop` (`:202-207`) writes the file
  but leaves `probing` true, and FL-01 has no `onStop`. A daemon thread outlives the OpMode in the Robot Controller app,
  so after X, B, BACK, or the Driver Station stop during phase 3 it keeps hammering the EH for the rest of the session,
  inside every later card, which corrupts the FL-02 loop histogram and the FL-01 cost rows the session exists to
  measure. Also, `side.join(5_000L)` (`:550`) runs inside `loop()` while the EH is unplugged.
- Fix: keep the step reachable from the card, and in both `onGuardStop` and an `onStop` override set `probing =
  false` and join with a short timeout; record "side probe still alive" in the header if the join times out. Do the
  phase 3 end join with a short timeout too. Add a lifecycle test with a fake `Step` (see m11).

### M5. Card files are written inside `stop()`, past the SDK's 900 ms stop limit
- Evidence: the SDK's `OpModeInternal.msStuckDetectStop` is 900 ms in RobotCore 12.0.0 (checked with `javap`); a
  stop that runs longer is force-stopped, then the app is restarted. `FieldLabOpMode.stop()` (`:135-149`) calls
  `onStop()`, and: FL-02 `onStop` -> `finish` joins the worker and poller (up to 4 s, `Fl02LoopHistogram.java:186-197`)
  and writes up to 200,000 rows (`:35`, `:162`); FL-15 `stopWriter` waits up to 5 s for the writer and an fsync, then
  writes the pass file (`Fl15SdStall.java:136-147`); FL-03 joins the bench thread for up to 20 s
  (`Fl03CpuFactor.java:224-233`). A Driver Station stop is the normal way to end a 10-minute FL-02 or FL-15 run early,
  so the likely result is a truncated CSV (the analyzer then rejects the file on its short last row) or a lost file,
  and an app restart mid-session. Plausible on the hub; certain for the FL-03 join.
- Fix: set `msStuckDetectStop` (a public field) to a value that covers the worst write, for example 15,000 ms, in
  `FieldLabOpMode.init()`, and keep the joins short; or end runs from `loop()` (stop request on a button) so the write
  never lands in `stop()`. Note the choice in `docs/m2/`.

### M6. The FieldLab APK carries Kinetic's own hardware OpModes onto the StarterBot hub
- Evidence: FieldLab compiles the whole pinned copy, which registers `@TeleOp` OpModes in group "Kinetic":
  `com/kinetic/ftc/KineticDeviceTester.java:94` (raw device power, no cap below 1, per KINETIC-PLAN.md G26),
  `KineticDriveTuning.java:37`, `KineticMechanismTuning.java:36`, `KineticCompetitionMode.java:20`. They appear in the
  Driver Station list next to the FL cards. Decision K2 (M2-PLAN.md 10): "No KB test runs on the StarterBot or in
  FieldLab"; ARCHITECTURE.md 17: no StarterBot mechanism control beyond driving. Nothing in the runbook or in
  `FieldLabOpModesTest` (which scans only `org/firstinspires/ftc/fieldlab`) mentions them.
- Fix (no edit to the copy): exclude the four `com/kinetic/ftc` OpMode files from FieldLab's compile in
  `FieldLab/TeamCode/build.gradle` (`sourceSets.main.java.exclude ...`; nothing else in the copy references them
  except a Javadoc link), and add a FieldLab test that lists every `@TeleOp`/`@Autonomous` in the compiled sources and
  allows only `FL-xx` names; or, at minimum, a runbook rule "never select a Kinetic-group OpMode in FieldLab" plus that
  test as a report.

## Minor

### m1. FieldLabGuard is a Kinetic-gap adapter without its removal header or the proposed signature
- Evidence: `FieldLabGuard.java:5-23` stands in for `kinetic/gaps/BetaPrompts` (G42), whose rule (ARCHITECTURE.md 0
  and 14.1) is a header `KINETIC-GAP G42: remove when a pin carries a public KineticTestGuard` and "exactly the proposed
  signature" (`begin(name, tier)`, `exemptKeys`, `maxPower`, `timeLimitS`, `confirmed(g1, g2)`, `mustStop(g1, g2,
  power, speed)`). The class has neither, so the M8 swap is a rewrite and a reader cannot see it is temporary.
- Fix: add the KINETIC-GAP header line (removal trigger: BetaPrompts in M8, then `KineticTestGuard`) and either adopt
  the proposed method names now or record the deviation in `docs/m2/`.

### m2. Press toggles for selections (FL-02 variant, FL-10 HIVE)
- Evidence: `Fl02LoopHistogram.java:97-99` flips the variant on either D-pad side; `Fl10HiveTags.java:80-82` flips
  the HIVE on either side. The only approved toggle exceptions are P9 (Menu) and the picker's select press. A double
  press records a run or a pose under the wrong label (FL-10 keeps going pose after pose with the wrong HIVE).
- Fix: explicit selection, as FL-10 already does for the state (LB audUp, RB rearUp): D-pad left = laptop or red,
  right = competition or blue.

### m3. A freshly reset Pinpoint reads exactly (0, 0, 0), which stalls the still checks and fakes rejections (plausible)
- Evidence: `PinpointReadGuard.java:240` rejects exactly (0, 0, 0); `StillCheck.update` treats a rejected read as
  "not still" (`StillCheck.java:159-161`). After `resetPosAndIMU` on blocks the pods do not move, so x and y stay
  exactly 0; if the heading also reads exactly 0, FL-16 step 2 (`Fl16PinpointFacts.java:241-246`, 40 back-to-back
  resets) and FL-09 phase 0 (`Fl09LimelightLatency.java:252`) wait forever with no timeout. The INIT line
  (`FieldLabOpMode.java:163-165`, `Devices.java:325`) reads at 5 Hz through the card's own `reads` guard, so a healthy
  just-reset Pinpoint shows "REJECTED (ZERO)" and the card file's `pinpointRejected` header (`Fl09...:319`,
  `Fl16...:504`) counts INIT and post-reset reads as faults.
- Fix: let StillCheck use the pod counts of a read rejected only for ZERO when the status is READY (the counts are
  still valid), add a still-wait timeout with a screen message, and give the INIT line its own `PinpointReadGuard` so
  card counts start at START.

### m4. FL-16 overwrites the Pinpoint offsets and never restores them
- Evidence: `Fl16PinpointFacts.java:340` writes synthetic offsets (12, -34 mm) without reading the originals first;
  the Javadoc (`:31-32`) relies on "the team app writes its own settings at INIT". If step 5 answers `settingsKept`,
  the synthetic offsets survive the power cycle, and any app that does not rewrite them runs with them.
- Fix: read and record the original offsets (and yaw scalar) before step 5, write them back in `finish()`, and add the
  check to the session-end list in the runbook.

### m5. Card files are closed without an fsync
- Evidence: `CardFile.java:147-149` and `:165-167` close the stream but never `getFD().sync()`; the runbook ends a
  session with a power cycle, and FL-10's "a crash loses at most one pose" (`Fl10HiveTags.java:21`) depends on the
  data reaching storage.
- Fix: `FileOutputStream fos = ...; ...; w.flush(); fos.getFD().sync();` in both methods (after the timed part, so it
  costs nothing measured).

### m6. Long blocking work inside one `loop()` in FL-01
- Evidence: phase 0 runs 200 CH bulk reads in one call (`Fl01HubCosts.java:495-500`), Flags runs 400 timed calls in
  one call (`:784-792`), and phase 3 joins for up to 5 s (`:550`), against the class's own rule "Timing runs in slices
  of SLICE_NS per loop so the OpMode never blocks for long" (`:44`). The stop keys are not read during those calls.
- Fix: run them through `Timed.slice` like the cost kinds.

### m7. FL-01 records an NPE as an EH `setPower` timing when the spare motor is absent
- Evidence: `Fl01HubCosts.java:528` calls `dev.motorEhSpare.setPower` without a null check; the caught
  `NullPointerException` becomes the `ehTimeout.setPower` row's note with a measured time.
- Fix: write the absent marker row (`FL01_NOTE_ABSENT`) when `motorEhSpare` is null, as the other steps do.

### m8. FL-02's own instrument allocates in the measured loop
- Evidence: `LoopRecorder.java:516-517` calls `Debug.getRuntimeStat` twice per loop (`ThreadFacts.java:230`: a new
  String each, plus a parse), and the base refreshes the screen at 5 Hz with `String.format` and list building. FL-02
  measures GC pauses and the EMPTY floor, so the measuring code adds its own garbage to every mix (documented as "the
  same in every mix", but not measured or reported).
- Fix: read the GC counters every N loops (for example 10) or measure the recorder's bytes per loop once in INIT with
  `Debug.getThreadAllocSize` and write it as a header key, so the analyzer can state the floor of instrument garbage.

### m9. Report figures that do not match the code
- Evidence: `M2-REPORT.md:127` says the FL-02 buffer is "about 4 MB per mix"; `Fl02LoopHistogram.java:35` allocates
  200,000 rows of 7 longs and 2 references (about 12.8 MB) at START. The handoff sized 60,000 rows.
- Fix: correct the figure (or size `CAPACITY` from the mix length and an [est] floor) and keep the [VERIFY] heap item.

### m10. Thread hygiene in FL-02 and FL-03
- Evidence: FL-02 BUSY calls `dev.limelight.start()` in the poller (`Fl02LoopHistogram.java:236`) and never `stop()`
  (FL-09 and FL-10 do). FL-03 writes `lines[k]` on the bench thread (`Fl03CpuFactor.java:201`) and reads it on the
  OpMode thread (`:243-246`) with no happens-before; on a guard stop the bench thread keeps running its current kernel
  (up to about 20 runs) after the OpMode is gone (`:219-221`), loading the CPU of the next card.
- Fix: stop the Limelight after the poller joins; publish `lines` through a volatile array reference or an
  `AtomicReferenceArray`; check `cancel` between runs inside the kernel loop (a cancel flag passed to `BenchRunner`).

### m11. Test gaps on exactly the code that failed review
- Evidence: no test drives `FieldLabOpMode`'s lifecycle (guard stop, `stop()`, `onGuardStop` file writes, thread
  shutdown), so M4 and M5 pass the suite. No test checks that every power write goes through `guard.clamp` (the
  claim "every OpMode goes through FieldLabGuard" is checked only as `extends FieldLabOpMode`,
  `FieldLabOpModesTest.java:76-77`). `theRunbookNamesEveryOpMode` accepts the bare card id (`:140-141`), so "FL-02"
  satisfies both FL-02 OpModes; `movingCardsSayHowTheyStart` (`:146-153`) is a substring search. `SdWriterCopyTest`
  uses `pump()` only and never runs the real thread (`start`, `requestStop`, `awaitStop`). `FieldLab/TeamCode/
  build.gradle:29` sets `unitTests.returnDefaultValues = true`, so a test that touches an Android call gets silent
  defaults. The report's gate "INIT shows Pinpoint status, firmware, and IMU" (M2-REPORT.md 2) has no test.
- Fix: add a fake-hardware lifecycle test for the base (a minimal `Devices` seam or a test card), a source scan that
  every `setPower`/`turnRaw` argument is `guard.clamp(...)` or `0.0`, exact OpMode names in the runbook test, one
  threaded `SdWriterCopy` test, and an INIT screen test for the Pinpoint and IMU lines.

### m12. The laptop analyzer is compiled into both robot APKs, and only `shared.bench` is fenced off
- Evidence: `QueenBee/TeamCode/build.gradle:30` and `FieldLab/TeamCode/build.gradle:24` add all of
  `shared/fieldmath/src/main/java`, including `analyze/` (`FieldLabAnalyze.java:70` calls `System.exit`; file and
  digest work). `ArchitectureTest.java:136` bans only `org.firstinspires.ftc.shared.bench` in team main code, so a
  match-path class could import `FieldLabWriter` or the analyzers (file I/O, allocation) without a failing test.
- Fix: exclude `org/firstinspires/ftc/shared/fieldmath/analyze/**` from both APK source sets (keep it in the test
  source set and in `analyze.py`), and extend the ArchitectureTest rule to `shared.fieldmath.analyze` (and, until M3
  reads it, `FieldLabWriter`).

### m13. `hub_snapshot.py restore` deletes the card folder without checking it was pulled
- Evidence: `tools/fieldlab/hub_snapshot.py:255` removes `/sdcard/FIRST/fieldlab/` after the RESTORE prompt, whether
  or not `pull-cards` ran; a restore run first loses the session's measurements.
- Fix: before the prompt, list the hub's card files and refuse (or require a `--discard-cards` flag) when any is
  missing from a local `pull-cards` folder named on the command line.

### m14. The build-stamp task's git timeout cannot fire
- Evidence: `FieldLab/TeamCode/build.gradle:48-49` reads the whole stdout before `waitFor(15 s)`, so a hung `git`
  blocks the build forever.
- Fix: `waitFor` first (stdout of `rev-parse` and `status --porcelain` is small), or read on a separate thread.

## Checked, no finding

- **Kinetic copy:** `pin.py --check` matches both copies (FieldLab 127 files); nothing under either `com/kinetic`
  changed; `check_public.py` skips the FieldLab copy only while byte-equal to QueenBee's.
- **Match code and the IO seam:** no file under `QueenBee/TeamCode/src/main/java/org/**` changed; the sim changes stay
  in test code; `Distribution.sample` allocates nothing, so `ZeroAllocTest` stays valid once `fieldlab.json` fills;
  `GoldenRuns` and `SimSquareTest` pin the middle case; the SIM fixtures are derived and drift-checked.
- **Holds, not toggles, for motion:** moving cards start through A, a place prompt, START, and a countdown, and stop on
  X, B, BACK, or any undeclared button, as TEST-PLAN.md 8.2 and ARCHITECTURE.md 14.1 define for test OpModes (apart
  from M1 and M3 above).
- **Re-zero only when still:** every FL-16 zero except the declared step 6 waits for `StillCheck`; FL-09 references
  without zeroing; no other card zeroes the Pinpoint.
- **Public-ready:** no email address, person name, local path, or secret in the staged files; the forbidden library
  name appears nowhere; `FieldLab/libs/ftc.debug.keystore` is byte-equal to QueenBee's stock key; the FieldLab build
  files and `FtcRobotController/` are byte-equal to QueenBee's; raw card files are gitignored (`fieldlab-runs/`).
