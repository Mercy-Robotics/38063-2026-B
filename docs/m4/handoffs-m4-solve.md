# M4 SOLVE handoffs

BASE: `b51b32377fb56c302e06345dfdb1cc27245e22ef` (the `git stash create` of main with this run's earlier staged work).
Worktree: `code/.worktrees/m4-solve`. Take the package with `git diff --cached --binary b51b32377fb56c302e06345dfdb1cc27245e22ef`.

## How this package was built (deviation)

- CORE phase A was not committed when SOLVE started. So that SOLVE compiles and tests, CORE's 57 in-progress files
  from `.worktrees/m4-core` are copied into this worktree **unstaged** (the last copy was taken just before the final
  build). Only SOLVE's own files are staged. Apply CORE's package before this one.
- With CORE's files in place, `:TeamCode:assembleDebug :TeamCode:testDebugUnitTest` runs 1144 tests: 1143 pass and 7
  are skipped. The one failure is `game/TagMapTest.theFaceTiltIsAMeasureItem`: it expects 21 but finds 24, because CORE
  regenerated `FieldConfig` and now has `UNMEASURED_COUNT = 24`. This is a CORE item (see below), not a SOLVE item.
- All 121 SOLVE tests pass. `tools/guards/check_public.py` is clean; its only warning is the existing pinned-Kinetic
  141.348.

## Handoffs (one per line: file needs change because reason)

- `T/game/TagMapTest.java` needs its expected `UNMEASURED_COUNT` changed from 21 to 24 because CORE's regenerated
  `FieldConfig` lists three more [MEASURE] keys (CORE or INTEGRATE).
- `M/shot/ShotStep.java` (CORE phase B) needs to fill `FireGate.ctx` every loop because the gate reads its non-input
  context from there:
  - `ruleLockSub = ShotRules.check(in, alliance, in.target, in.piece, solver.arc.xyz, solver.arc.count)`;
  - `cameraAim = solver.usedCameraAim`;
  - `aimCrossCheckOk = solver.crossCheckAgree`;
  - `ringDepthMeasured = FlowerTarget.ringDepthMeasured()`;
  - `verifyLaneOn`, `verifyAgeS`, `verifyMatches` from the verify lane;
  - `override` from the driver's one named override.
- `M/shot/ShotStep.java` needs to call `hive.setShotParams(params)` when the tunables change and
  `hive.target(alliance, nowNs, in.target)` each loop, because HiveModel now builds the CELL ShotTarget (aim bias, limits).
- `M/shot/ShotStep.java` needs to call `solver.swapSurface(slot, s)` only from the loop thread, because the swap is
  applied at the next solve (a loop boundary, a cold start).
- `M/localization/*` (fusion) needs to fill `ShotInputs.camAimX/Y/Z`, `camAgeS`, `camCaptureS`, and `cellTagsVisible`
  because camera-relative aim and the live cross-check (11.3, 11.4, G23, G27) read them. Build `camAim` as
  `CameraRelativeAim.camAimFromTag(lensToTagPlateField, aim)`, after `hive.tagToAimField(alliance, aim)`, so both aim
  paths name the same point (7.4).
- `M/shot/FireMachine` (M5) needs to:
  - call `solver.setFeedWindow(true/false)` around each feed;
  - call `gate.noteFired(t, target, piece)` per ball;
  - gate the preset and MANUAL feeds on `DriftLead.stillEnough(in)`;
  - use `DriftLead.lead(...)` for Mode 2 table and lane shots,

  because the latch, the volley hysteresis, and S5 live there.
- `M/shot/ShotParams.java` and `QbTuning.Shot` need `MECH_MAX_AGE_S` (now `FireGate.MECH_MAX_AGE_S = 0.040`, the
  freshness limit for the turret, hood, and wheel feedback) as a tunable, because it is a timing threshold, not geometry.
- `M5 RuleGuards` needs `ShotRules.AUTO_LAST_GATE_S` (0.6 s, G403) and `END_STOP_MARGIN_S` (0.3 s, G404) because those
  are match-rule margins that M5 owns. They are local constants until then.
- `M/shot/ShotSolution.java` (CORE) could carry the run-B `dzdvS` because `ShotTrim.addRecord` needs the caller to pass
  `vertPerVRel = dzdvS V cos(descent)`. ShotRecord does not carry it today.
- `M/shot/FireGate.java` needs its `@PortedFrom` and the removal of the skeleton `FireControl` in phase B, because the
  task kept the skeleton untouched.
- `docs/design/SHOT-PHYSICS.md` 10.1 (design owner) needs a note that the drift lead uses the drift time
  `R / (V cos thetaG)`, not the flight time, because drag slows a sideways velocity exactly as it slows the horizontal
  one. With the flight time the lead misses by about 2 cm at 2 m and 0.5 m/s sideways; with the drift time it is
  within 1 cm (DriftLeadAgreementTest).

## Design gaps and choices

- **FLOWER obstacles:** the FLOWER backstop and pipes are not modeled as obstacles, because their size is not
  measured. The lob is refused anyway until `flower.topRingDepth` is measured and the bench gate is recorded (G8).
- **Lob and shovel values:** `LOB_AIM_LONG_M`, `LOB_SEAT_SD_M`, and the lob seat are [VERIFY SHOVEL-v2]. The shovel is
  not an arc obstacle. No shovel-spec FLOWER-axis number is used.
- **HIVE leg capsules:** the legs are vertical capsules from the tiles to `HIVE_PIVOT_Z_M` ([VERIFY on a real HIVE]).
  Their radius is the leg's half-diagonal.
- **Refusal bits:** there is no dedicated NoShotReason bit for a low entry angle, so it maps to `OFF_AXIS`. A flight
  time over 1.2 s maps to `OUT_OF_RANGE_FAR`.
- **Turret limit:** with the 190 deg soft limit every azimuth is reachable by unwrapping. So `TURRET_LIMIT` comes only
  from a nudge that carries the command past the limit, or from a NaN unwrap. `MovingShotSolver.setNudge` is a
  package-private test seam for this.
- **Candidate scoring:** the scoring uses a polynomial sin/cos to keep within the transcendental cap. The final fill
  uses StrictMath.
- **UNKNOWN head:** the command uses POLLEN's hood and turret with the mean wheel. Run B is flown for each piece and
  run A is skipped. P(make) is the lower of the two.
- **Refusal output:** a refusal writes the best-effort tracking of 9.7: the turret along the bearing, and the hood and
  wheel held (mid-range and 0 before any command). It never writes a clamped "feasible" command. A missing target clears
  the solution and forces a cold start.
- **Shrink collapse:** when shrinking a projected opening by r_b collapses it or removes an edge, the region is refused
  (P(make) 0, conservative).
- **Camera vector:** with camera aim on but the vector unusable (no velocity or no turret), the solver falls back to the
  field aim and clears `usedCameraAim`, so the gate sees the untrusted pose (`NO_RECENT_FIX`/`POSE_UNTRUSTED`).
- **Cross-check cost:** the cross-check runs once per pass (at most 3 a loop, 5 transcendental calls each).

## Measured

- Laptop timing: solve and check p95 is about 29 us (p50 about 20 us), against a 125 us limit.
- Allocation: 0 bytes per 500 loops after warm-up. The scenario includes cold starts, the UNKNOWN head, camera aim,
  the cross-check, the gate, and the rules.
- Lookups: the worst case is 63 (a cold UNKNOWN head that never converges), against a cap of 72.

## [VERIFY]

- [VERIFY SHOVEL-v2] the lob seat spread and the lob aim offset.
- [VERIFY] the HIVE leg height (`HiveModel.LEG_TOP_Z_M`).
- [MEASURE] `flower.topRingDepth`, which gates the lob.
