# M4 review: rules and robustness

Status: REVIEW, 2026-12-14. Adversarial review of M4 (Shot) as staged in the main working tree (`git diff HEAD`; M2 and
M3 are staged in the same tree, and only the M4 files are reviewed here), with [M4-REPORT.md](M4-REPORT.md) as the
claim under test. Lens: house style, holds not toggles, loop budget and zero allocation, thread safety, the Kinetic
roadmap rule, the IO seam, the public-ready rules, and test quality. No code was edited.

## Re-run results

| Check | Result |
|---|---|
| QueenBee `--offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest` (JDK 17) | BUILD SUCCESSFUL; **1,226 tests, 0 failures, 9 skipped** (`QbConfigInvariantsTest`, `ShotSurfaceWriter`, `ShotFitCli`, 6 auto-spin races), as reported. The first attempt failed on a locked `FtcRobotController` `classes.jar` (another build in the same tree); the retry was clean |
| `python tools/guards/check_public.py` | **FAILS (exit 1): 1 finding**, `docs/m4/M4-REPORT.md:85` (blocker B1), plus the known pinned-Kinetic `KineticProject.java` warning |
| `python tools/kinetic/pin.py --check` | matches (QueenBee and FieldLab copies); nothing under `com/kinetic` changed |
| `python tools/qbdata/emit.py --check` | 9 generated files match `data/` |
| `tools/guards` tests | 41 OK |
| `tools/qbdata` tests | 82 run, 1 failure: the known live-CAD `test_extract` snapshot failure, not M4's |
| `tools/fieldlab` tests | 16 OK (3 skipped) |
| `docs/design/` | unchanged |

Severity: **blocker** (must fix before commit), **major** (fix before the OpMode wiring of M5 or before the robot
fires, or before the next milestone builds on it), **minor** (fix when the file is next touched, or record as a
deviation). Most findings are latent: no OpMode builds `Robot` yet, and M4 writes no gate command.

## Blocker

### B1. The public guard fails on the M4 report, and the report says it is clean
- Evidence: `python tools/guards/check_public.py` exits 1 with one finding, `docs/m4/M4-REPORT.md:85`: the lob
  "max" figure in the `ShotSurfaceAccuracy` row is a 3-digit rounding of a named dimension in the local field-CAD
  inventory. M4-REPORT.md 1 (gate table) says "Clean, except the one known pinned-Kinetic warning". `tools/precheck`
  and the CI guard job run the same script, so the commit would go red.
- Fix: write the lob accuracy as the gate it met ("max under 2 mm on the lob") or with one more digit, re-run
  `check_public.py` until only the `KineticProject.java` warning is left, and correct the gate row.

## Major

### M1. `HiveModel` never gets the loop's `ShotParams`: the target's aim bias and arc limits are a frozen snapshot
- Evidence: `game/HiveModel.java:242` (`target`) and `:307` (`tagToAim`) read `params()`, which falls back to
  `ShotParams.defaults()` (`:334-339`), a new `TuningShadow` read from the `QbTuning` statics once, at the first call.
  `setShotParams` (`:209`) has no caller in main code (`Robot` builds `ShotStep` with its own `ShotParams` at
  `Robot.java:177` and passes `loc.hives()` at `:492`, but never links the two). So on the robot `AIM_BIAS_LONG_M`,
  `APPROACH_LIMIT_DEG`, `ARRIVE_MAX_MPS`, `BETA_MIN_DEG`, and `DESCENT_MIN/MAX_DEG` copied into `ShotTarget`
  (`HiveModel.java:259-282`) and the tag-to-aim offset of the camera path never follow a Kinetic edit, while the solver
  reads the live values from `ShotStep`'s params: the two aim paths and the solver can disagree. It is also a direct
  `QbTuning` read outside the step-3 snapshot (G14), which `TunableReadsTest` cannot see (it goes through
  `TuningShadow`), and a replay takes the statics of the replay JVM, not the log. The test hides it:
  `RobotShotWiringTest.java:133` calls `hives.setShotParams(p)` by hand.
- Fix: in the `Robot` constructor, `loc.hives().setShotParams(shot.params())` (or pass the params into `target` and
  `tagToAim`); in main code make a missing params object throw instead of building defaults; add a wiring test that
  changes `Shot.AIM_BIAS_LONG_M` through the tuning channel and sees `inputs().target.aim` move on the same loop.

### M2. The rebuild runs inline on the loop thread by default, a full surface row per INIT loop
- Evidence: `Robot.java:176` makes `ComputeWorker.inline(...)` whenever the hooks give no worker (the robot's case
  until M5); `Robot.java:503-507` runs `worker.runInline(1)` on every loop whose phase is not RUNNING; `ShotStep.java:274`
  posts the job in the INIT of a match OpMode too (only RUNNING blocks it). One chunk is one elevation row: 7 to 12 ms on
  the laptop (`WorkerBudgetTest` in `handoffs-m4-surface.md`), so about 60 to 95 ms per loop on the hub at F = 8 [est],
  for about 9 s of INIT after any surface-input edit, with no time limit. INIT is where the gyro zero, StartAssert, and
  the INIT screen run, and the same path runs during RUNNING of a non-match OpMode. `CpuBudgetTest` and
  `BudgetHarness` never measure a loop with a rebuild pending.
- Fix: run inline chunks only when the hooks say so explicitly (a `RobotHooks` sim flag that `MatchRunner` sets); on
  the robot use no rebuild (or the threaded worker, started at INIT) until the M5 wiring; if an inline chunk must stay,
  bound it by a `NanoSource` deadline per loop. Add a budget case with a rebuild pending in INIT.

### M3. `ComputeWorker` can run two threads on one job after a stop and a restart; an `Error` stalls it silently
- Evidence: `core/ComputeWorker.java:96-103` sets `stopped`, joins for `waitMs`, and drops `thread` even when the join
  timed out; `Robot.stop()` uses 100 ms (`Robot.java:222`), shorter than a hub chunk can take (M2). The next `start()`
  (`:83-93`) sets `stopped = false`, so the old thread (`threadMain`, `:198-204`) keeps looping, and both threads call
  `runChunk` on the same carried `Job` (`ShotSurfaceRebuild.java:191-234`: shared `builders[]`, not thread-safe). The
  result is a corrupted surface whose CRC is computed from the corrupted data, so nothing downstream notices. Also
  `runOne` catches only `RuntimeException` (`:225`): an `OutOfMemoryError` from a 1.4 MB `float[]` ends the thread with
  the job still posted, so `pending` stays true and `SURFACE_REBUILDING` blocks auto-fire with no alert.
  `ComputeWorkerTest` stops only with a 2 s join and never restarts.
- Fix: give each thread its own stop token (loop while `thread == Thread.currentThread()`, or a generation number), make
  `start()` wait for or refuse while an old thread is alive, report a join timeout as an alert, catch `Throwable` in
  `threadMain` (mark `THREW`, clear the slot), and add a test: a slow chunk, `stop(1)`, `start()`, and exactly one
  thread running chunks.

### M4. Three sim gates are counted as passes but can pass with nothing asserted; no job runs the nightly set
- Evidence: V2 in the PR set runs 60 shots (`sim/shot/ShotSimValidationTest.java:171`) and asserts only bins with 200
  or more shots (`:174-176`), so it asserts nothing, and it fails nightly (M4-REPORT.md 5.2). V3 asserts
  `mc.fired() == 0 || makeRate >= 0.80` (`ShotSimValidationTest.java`, `v3RecoversFromModelError`): a solver that
  refuses everything passes. The moving grid asserts `fired() > 0` and the made share of the fired shots
  (`sim/shot/ShotSimGridTest.java:49-50`); the plan's gate is "80% or more score" (M4-PLAN.md 1.2), and the PR run
  fires 17 of 48, so a regression that refuses most moving shots (a `TOO_FAST` or turret-rate bug) stays green.
  `.github/workflows/` has only `ci.yml` (M3 review M3 still open).
- Fix: add fired-share floors from the measured numbers with a margin (a committed ratchet, as for the budgets); V3
  requires a minimum fired count; V2 in the PR set either pools bins with a wider band or is marked
  `@Ignore("M4-REPORT 5.2 ...")`; add `nightly.yml`; list V2 as "measured, not passed" in M4-REPORT.md 3.

### M5. A new field key takes its default from a third-party simulator
- Evidence: `data/field.json:237-245` `hive.cellOpeningSide`: "Placeholder ... from a third-party planning simulator,
  no manual basis". The rule for a new key is a manual citation, or a `[MEASURE]` flag with a manual-derived default;
  a third-party planning value has unknown provenance and may come from the official field CAD, which this public repo
  must not carry. The same value is a literal in `sim/shot/CellContactTest.java:78`.
- Fix: derive the default from the manual 9.6 width and peak with a stated assumption (for example a regular
  pentagon), cite that, drop the third-party mention, and use `FieldConfig` in the test (m8).

## Minor

### m1. The wheel observer's age is the loop time, not the encoder sample time
- Evidence: `shot/ShotStep.java:389-402` feeds the observer `t` (the loop time) whenever `io.shooter.connected`;
  `ShooterInputs.sampleNs` exists (`io/ShooterInputs.java:23`) but is unused, unlike the turret (`ShotStep.java:383`).
  A repeated stale bulk read is taken as a fresh sample and `wheelAgeS` stays 0, so `WHEEL_NOT_AT_SPEED / STALE` can
  never trip on the robot. `wheelAtReleaseRadPerS` is the current speed, not `predictAtRelease` (`:401`).
- Fix: time the observer by `io.shooter.sampleNs` and skip an update when it did not advance; note the release
  prediction as an M5 item.

### m2. A rebuild job that throws is posted again every loop, with no alert
- Evidence: after a throw `ComputeWorker` clears the slot (`ComputeWorker.java:226-229`), and
  `ShotSurfaceRebuild.update` reposts the same job whenever it is not pending (`ShotSurfaceRebuild.java:471-473`);
  nothing outside `ComputeWorker` reads `THREW` or `lastThrow`. `SURFACE_REBUILDING` stays up for good.
- Fix: on `lastOutcome(REBUILD) == THREW` drop the job, raise an alert with `lastThrow()`, keep the committed surface,
  and show the WARNING.

### m3. The retired `FireControl` left two live, unread fire knobs
- Evidence: `config/QbTuning.java:978-983` `Vision.REQUIRE_FIX_TO_FIRE` ("false = fire without one") and
  `FIX_WINDOW_SEC` (3.0 s) are still Kinetic tunables, but their only reader, `FireControl`, is removed; the gate uses
  `Shot.FIX_MAX_AGE_S` (1.5 s, `:769`) and `HAND_SHOT_IGNORES_FIX`. A driver who flips the old switch sees no effect.
- Fix: remove both with the skeleton (G16), or point them at the new values, and list it in the report.

### m4. `WheelSpeedObserver` has no `KINETIC-GAP G32` removal line
- Evidence: Kinetic's final answers approve a FLYWHEEL observer for 2.1.0 (G32 in the Kinetic `REQUESTS.md` status
  table) and call the team's observer, published as a topic, "the right adapter" until then. `shot/WheelSpeedObserver.java:5-20`
  names no request and no removal trigger; the repo's convention is a `KINETIC-GAP Gnn: remove when ...` line.
- Fix: add `KINETIC-GAP G32: replace with Kinetic's FLYWHEEL observer when a pin ships it` and publish its speed and
  variance as a topic.

### m5. `RobotShotWiringTest` proves less than the report says
- Evidence: `noTargetWithoutTheHiveStateAndNoGoalCell` asserts only inside `if (!confident)` (`:113-118`), so it can
  pass with no assertion. `anUntrustedPoseRefusesFieldAim` runs with `ShotSurfaceSource.NONE` (`:124-125`), so the
  solver is infeasible and `permit` is false for that reason alone; the SUSPECT, hold, and Pinpoint-lost cases check
  only `in.poseTrusted` (`:143-154`), never the gate's `NO_RECENT_FIX / POSE_UNTRUSTED`, and there is no positive
  control (trusted pose, no `POSE_UNTRUSTED`) and no case where camera-relative aim is allowed.
- Fix: assert the precondition (`assertFalse(confident)` or `assumeFalse`), load the committed surfaces, assert the
  sub-reason for each untrusted case, and add the trusted and the camera-aim controls.

### m6. The shot zero-allocation test takes the best window and covers TeleOp only
- Evidence: `budget/ZeroAllocTest.java:149-154` passes if any one window is zero (`steadyState` "best"), with the
  TeleOp `shotStill` rig; AUTO mode and a practice edit while RUNNING (`ShotSurfaceRebuild.java:463-464` and
  `newJob`, `:476-493`, allocate the job; `Live.fill` allocates an `AirSpec`) are not measured or documented as an
  allowance.
- Fix: require the last two windows to be zero, add an AUTO case, and state the practice-edit allocation as an
  allowance (impossible under `MATCH_LOCK`) in the class comment and the report.

### m7. The lob grid's range span is not marked [VERIFY SHOVEL-v2]
- Evidence: `shot/SurfaceGrid.java:52-60` `lob()`; M4-PLAN.md G9 and M4-REPORT.md 6 say the span depends on the dock
  stop of the provisional shovel. The user rule is to mark every shovel-dependent number.
- Fix: add the mark to the `lob()` comment.

### m8. A sim test hard-codes field geometry
- Evidence: `sim/shot/CellContactTest.java:78-79` (the CELL opening, side, peak, depth, lip, and aim values) and
  `:157`, `:174` (the FLOWER), with "this test keeps its own". A measured update to `data/field.json` will not reach
  them.
- Fix: build the test CELL and FLOWER from `FieldConfig` like `ShotRig` does.

### m9. The sim grids pass only with a sim-only refit fed exact crossings
- Evidence: `sim/shot/SolverPolicy.java:39-43`, `:156-173`: when a trim passes half its bound the policy refits the
  piece's etas from the truth crossings; the robot has no automatic refit (the team runs `ShotFit` by hand). M4-REPORT.md
  4 says the 200-shot nightly grid made 30% of fired shots without it.
- Fix: report the no-refit numbers next to the refit numbers, and gate the PR grids on a run short enough that no refit
  trips (or count the refits and fail above a bound).

### m10. Stale comments
- Evidence: `sim/shot/ShotSimGridTest.java:15` says the still grid is 1.0 to 3.5 m (now 1.0 to 2.0 m);
  `shot/ShotStep.java:37` says the goal cell is set "when it changes" (now every loop, by `Robot`);
  `shot/ShotSurfaceRebuild.java:275` says "4 ms hub" (`ShotStep.PRACTICE_STEP_S` is 2 ms on both).
- Fix: update the three comments.

## What held up

- Holds not toggles: M4 adds no gamepad binding (hold-fire is M5's D-pad-left hold; `in.holdFire` is false and the
  gate lets `HOLD_FIRE` always win). The new booleans are Kinetic settings with `whileRunning = false`.
- Compute-only (G4): no gate command is written (`RobotShotWiringTest` checks `gatePower` 0); the M5 sources fail
  closed (`liftKnown`, `ballStaged`, `gateKnown`, `turretZeroValid`, `hoodFeedbackValid` false).
- Fail closed: `ShotInputs.validate` clears every non-finite group, and every `FireGate` comparison is written so a
  NaN refuses; an untrusted pose, heading SUSPECT, the HEADING_DISAGREE hold, or a lost Pinpoint reach the gate as
  untrusted (the AUTO-SPIN lessons).
- Determinism: no `Math` transcendental call in `shot/`, `math/`, or `HiveModel` (all `StrictMath`); the surface swap
  is a logged `WorkerInputs` value, and `ReplaySurfaceSwapTest` replays a rebuild bit for bit.
- Thread safety in the steady state: `Mailbox` is a correct single-writer, single-reader triple buffer (the atomic
  swap orders the slot writes); the job carries its own inputs; the loop-side worker calls do not allocate or block.
- Loop budget: the solver runs its full UNKNOWN path even with the M5 sources unknown, and the measured shot row
  (p95 about 16 us laptop) is far inside the 1.0 ms row with the hub factor; the per-loop shot code allocates nothing
  in the measured TeleOp case.
- Kinetic: the copy is untouched (`pin.py`); the shot solver is the team's by Kinetic's own answer (declined as a
  library feature), so no adapter or removal mark is owed for it; the publish is two `Kinetic.inputs` calls, no-ops in
  competition mode.
- Public-ready (apart from B1 and M5): no local user paths, names, or addresses in the M4 files; no shovel-spec or
  endgame-flower number found in the added lines.
