# M2 SIM handoffs (parallel, after SHARED phase A)

BASE: `94c159e9b0bb52efca481fb6d9e3ce76821e2a50` (a `git stash create` of `main` at `343be98` plus the staged
`docs/m2/` plan; INTEGRATE takes `git diff --cached --binary 94c159e9b0bb52efca481fb6d9e3ce76821e2a50`).

SHARED phase A was still running when SIM started, so SIM built against SHARED's in-progress `shared/` sources and its
`TeamCode/build.gradle` change, copied into this worktree for compiling only. Those borrowed files are removed before
staging: the staged diff holds SIM's files only, and it compiles once SHARED phase A is merged under it. The fixtures
were derived from `full-fixture.json` with SHA-256 `776e3ee420990a6cdf2ecc77b5a926fbc5f5575ebdb1dc7d367840c46db27ab7`.

Gate run in this worktree with those borrowed files: `assembleDebug testDebugUnitTest` green (647 tests, 0 failures,
2 skipped, SHARED's shared tests included), and green again with `-Pqb.timing=ci`; `g00-m1-square.wpilog`,
`ReplayParityTest`, and `DeterminismTest` unchanged; `check_public.py` clean on every SIM file (inventory found).

## Changes needed in other packages' files

- `QueenBee/TeamCode/src/test/java/org/firstinspires/ftc/teamcode/sim/SimSquareTest.java` needs its options pinned
  with `.costTable(IoCostTable.middleCase())` (or its line 112 check relaxed to `summary.contains("costs=")`) because it
  asserts "estimated costs" in a CHARGED run summary, which stops being true once `data/fieldlab.json` holds FL-01
  costs (G12 audit; SimSquareTest is not a SIM-owned file).
- SHARED (`full-fixture.json`) needs to keep `txCostsMs` (all 14 cost keys as distributions, with `meta`),
  `loopPeriodMs` (`floorMs`, `spikes`, `quiet` and `busy` variants), and `cpuFactor.hubNsPerCall` because SIM's three
  fixtures are derived from it; a change there means regenerating them with `-PupdateGolden=fieldlab`
  (`IoCostTableTest.fixturesAreDerivedFromTheSharedFullFixture` fails until then).
- No new `FieldLabData` accessor was needed.

## Design gaps and the choices made

- "k of 8 kinds" counts the `TxKind`s whose every fine cost is measured. A kind with only some fine costs measured is
  still drawn from its G4 mixture (its unmeasured fine kinds at their middle-case medians with the M1 log-normal
  jitter), and the source says "partly measured".
- The estimate path keeps M1's random-number use exactly: an unmeasured kind takes one log-normal draw; the M1 spike
  process and T = 0 apply until FL-02's `spikes` and `floorMs` exist. Stored hash of M1's CHARGED idle loop starts
  (seed 5, 300 loops, recorded on `343be98` before any M2 change): `0x27970149426874bf`.
- A measured spike adds a `spikes.sizeMs` draw (ms over the QUIET p50, per `FieldLabKeys.Loop`) to the loop's end,
  as M1's spike does.
- `LoopPeriodSampler` compares with the `competition` variant of `loopPeriodMs.quiet` when present, else `laptop`.
- `LoopPeriodPredictionTest`: p50 = counts x per-kind p50 + compute 3.6 ms (ARCHITECTURE.md 5.7 total); p95 = counts x
  per-kind p95 + the 4.0 ms compute gate; both at least the floor T. A kind's p95 is the mean of its fine kinds' p95s
  [est]. Lever savings [est]: lever 1 one write, lever 2 two writes, lever 3 every REV 2m status poll and range read
  plus 1/25 I2C read, lever 4 two writes' EH-minus-CH cost, levers 5 and 6 not counted.
- `CpuBudgetTest` rows: step 15 holds both the Driver Station text and Kinetic publishing, so they are one row at
  0.2 ms (0.1 + 0.1, match); game model and intent are one row at 0.3 ms; step 12 (worker posts) has no row of its
  own and counts in the whole-compute row. Rows under 50 us at F form the "small sections" group (TEST-PLAN.md 3.2),
  so with F = 8 every 0.3 ms row joins it. "Not built" steps are read from `Robot.java` (steps bound to
  `stepNothing`: shot, mechanisms, worker posts).
- `BudgetHarness` runs IDEAL sim timing (transactions free, plants advanced before `update()`), so sections hold no
  physics sub-steps; step 3 still includes the sim IOs' bookkeeping, so the inputs row is an upper bound.
- `HubFactor`: the shot family's F is (hub K1 + hub K3) / (laptop K1 + laptop K3); a family whose kernel is missing
  uses the median F. The laptop kernels run only when `cpuFactor` exists (G21), 3 runs each.

## [VERIFY]

- The G4 mixture weights (equal within a kind) [est] until the M5 re-record splits kinds by device.
- The 20% stale threshold [est]; F = 8 [est]; the lever savings [est].
- `CpuBudgetTest` in `strict` mode uses real nanoseconds: a heavily loaded laptop can push a p95 over its limit (the
  Pedro row's p95 was about a third of its 100 us limit here); `-Pqb.timing=ci` is the CI setting.
