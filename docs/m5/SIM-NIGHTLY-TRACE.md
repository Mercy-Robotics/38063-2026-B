# M5 SIM: trace of the M4 nightly moving-grid collapse (G33)

M4-REPORT.md 9.3 left one nightly result untraced: `shots-moving-grid` made 251 of 400 (62.8%) against the 80% mark,
with most misses NECTAR, LOW or HIGH, clustered in shots 200 to 300 of the run. This note traces it. Nothing in M4 was
changed: the fixes below are handoffs (`docs/m5/handoffs-m5-sim.md`), because `ShotScenarios`, `ShotTruthWorld`, and
`SolverPolicy` are M4 files and the shot gates are out of M5's scope (M5-PLAN.md G33).

## 1. How it was traced

A temporary diagnostic test in `sim.shot` (deleted after the trace) ran the exact nightly case: the drawn world, seed
6102, `ShotRig`, the M4 `SolverPolicy`, and `ShotScenarios.moving(...)` spots, 200 shots per piece. It bucketed the made
shots by run index (25 a bucket), counted misses by piece and outcome, and logged every stand-in refit. It then reran
the same 400 spots with one thing changed at a time. Every number below is from those runs (sim results, not field
predictions; M4-REPORT.md 9.3 already notes the strong dependence on the CELL geometry).

## 2. What happens

The baseline reproduces M4 exactly: **251 of 400 made**, 363 fired; shots 200 to 299 made 17 (M4 saw 17 of 87 fired).

| Run index | 0-99 | 100-199 | 200-299 | 300-399 |
|---|---|---|---|---|
| Piece | POLLEN | POLLEN | NECTAR | NECTAR |
| Made of 100 | 93 | 76 | 17 | 65 |

- POLLEN: 169 of 200. NECTAR: 82 of 200. NECTAR misses: 64 LOW, 22 HIGH, 7 LEFT or RIGHT, 25 unfired.
- Stand-in refits: 10 on POLLEN (shots 58 to 154), then **none on NECTAR until shot 266**, then 3 more.

The cause is the order of the set against the drift:

1. `ShotScenarios.runMoving` shoots all 200 POLLEN, then all 200 NECTAR.
2. The drawn world's efficiency drift (-1% per 20 shots, TEST-PLAN.md 6.4 [est]) is driven by
   `ShotTruthWorld.shots`, which `ShotRig` increments for **every** fired shot of **either** piece. So NECTAR's first
   shot already has about -9% efficiency, and its last about -18%: twice the range a 200-shot set was meant to test
   (the `SolverPolicy` comment: "-10% eta by shot 200").
3. NECTAR's trims start at zero (POLLEN's trims and refits do not carry over: the refit is per piece). The trims are
   rate-limited per shot and per range bin, and the stand-in refit waits for a bin past half its bound and 10 learned
   NECTAR shots. So the first 60 or so NECTAR shots are fired with a model about 9% hot on efficiency: the LOW misses.
4. Once refits start, the fold (current trim times the mean residual of the window) over-corrects NECTAR in steps: the
   HIGH misses after shot 266. The run recovers to 20 to 22 of 25 a bucket only from shot 325.

## 3. One change at a time

| Run (same 400 spots, seed 6102) | Made | Of all | Of fired | Notes |
|---|---|---|---|---|
| M4 as is (blocks, shared drift count) | 251 | 0.63 | 0.69 | NECTAR 82 of 200 |
| Drift off | 353 | 0.88 | 0.96 | passes: the drift is the whole cause |
| NECTAR first, then POLLEN | 333 | 0.83 | 0.89 | passes, but only because POLLEN tracks better |
| Pieces interleaved (shared count) | 273 | 0.68 | 0.74 | both pieces hit -10% to -20% before 2 refits each |
| Drift counted per piece | 300 | 0.75 | 0.82 | POLLEN 185, NECTAR 115 (34 HIGH: the refit over-corrects NECTAR) |
| Shared count, refit folds the trim only | 150 | 0.38 | 0.40 | under-corrects: both pieces collapse |
| Per piece, refit folds the trim only | 307 | 0.77 | 0.83 | NECTAR 163, POLLEN 144 (POLLEN lags) |
| Per piece, refit folds the mean implied correction | 330 | 0.83 | 0.89 | POLLEN 188, NECTAR 142 |

"Mean implied correction" folds the mean, over the refit window, of (the trim in force at each shot) times (that
shot's residual), instead of the current trim times the mean residual. The current fold counts the part of the residual
that the trim has absorbed since the shot twice, which is the NECTAR over-correction.

## 4. Findings

- **F1. The collapse is the test set, not the robot code.** With the drift off, the M4 solver makes 88% of the moving
  grid nightly. The aperture check on moving shots (M4's other suspect) is not the cause: the unfired share is the same
  (27 to 37 of 400) in every run above.
- **F2. The drift count is shared across pieces**, so the second block of a 400-shot set sees up to -18% efficiency.
  The drift models wheel heating and wear, which is the same wheel for both pieces, so a shared count is physically
  fair; but then the set is longer than the drift's intended window, and the second piece starts with no learned trim.
- **F3. The stand-in refit's fold double-counts** the trim already absorbed in the window's residuals. It is fine for
  POLLEN in these runs and over-corrects NECTAR. The real team refit (`ShotFit` on the logged shots) does not have this
  step; the stand-in should match it better before the moving grid joins a nightly job.
- **F4. No single change gets the nightly set comfortably above 80% with the drift on.** The best (per-piece count plus
  the mean-implied fold) makes 82.5% of all and 89% of fired, with two NECTAR buckets still at 5 and 8 of 25.

## 5. Recommended fixes (handoffs, for CORE or the next shot milestone)

1. `ShotScenarios.runMoving` and `runStill`: reset the drift between the two piece blocks
   (`world.shots = 0` before each block), so each 200-shot block spans the designed -10%; or keep one shared count and
   shoot 100 per piece per nightly block. Either keeps the PR set (24 per piece) unchanged.
2. `SolverPolicy` stand-in refit: keep, per window shot, the implied correction (1 + trim at the shot) times
   (1 + residual) minus 1, and fold its mean (section 3), not the current trim times the mean residual.
3. Then rerun the nightly set once and record it in the M5 report; if NECTAR still dips, the next knob is the trim rate
   limit against a -1% per 20 shots drift (`trimRateVRel`), which is a tuning value [est] for the C2 calibration, not a
   sim fix.
4. Until then the nightly moving grid stays "measured, not passed", as M4-REPORT.md 9.3 says.
