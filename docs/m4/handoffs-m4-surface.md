# M4 SURFACE handoffs

BASE: `b210ba9adb6135c53ceb7d6d5a73099471b33e92`. When SURFACE started, main did not yet hold CORE phase A (main's
`git stash create` gave `5f52375`, without the shot physics). CORE phase A was finished and fully staged in
`.worktrees/m4-core`, so BASE is `git stash create` run there: CORE's staged diff on top of `5f52375`. Nothing in the
CORE worktree was changed. Worktree: `.worktrees/m4-surface` (detached). Nothing is committed. The diff is staged
(`git diff --cached --binary b210ba9adb6135c53ceb7d6d5a73099471b33e92`). It adds only new files, so it applies the
same way on main once CORE phase A is merged there.

## What was built

- `shot/ShotSurfaceFile`: the `QBSHOT1` format (SHOT-PHYSICS.md 8.3), little-endian. The header holds the magic, the
  format version, the builder code version, the piece, the R, dz, and thetaG grids (start, step, count), the full
  input block (24 doubles in `ShotSurface`'s order), the SHA-256 `inputHash`, and the CRC-32 `contentCrc`. The data
  is `float[]` in [thetaG][dz][R][field] order. `read` checks the magic, both versions, the block length and version,
  that the header grids agree with the block, the float count, the hash of the stored block, the CRC, a short file,
  and trailing bytes. `toSurface` builds the surface from the stored values.
- `shot/ShotSurfaceLoader`: `load(InputStream, BallSpec, AirSpec)` gives one `float[]` with no boxing. A failed load
  raises `SHOT_SURFACE_LOAD_FAILED` (ERROR, "Shot surface failed to load: MANUAL preset only (...)") and returns no
  surface (G20). `matches`/`triggers` compare a surface with the live values, using only the rebuild triggers.
  `hashMatches` is the exact identity check. `lastAirMatches` serves Robot Check's event-air step (6.4).
- `shot/ShotSurfaceRebuild`: the one rebuild rule for 3 slots (POLLEN, NECTAR, and the NECTAR lob):
  - Triggers: Cd, clScale, spin decay, mass, diameter, event air (rho and g), and Sspin0 over 0.003. spinEta and eta0
    reach the surface only through Sspin0.
  - One job is posted at the lowest priority, one elevation row per chunk, only while no AUTO or TeleOp is RUNNING.
  - START cancels the job. The job and its finished rows live in a `Carry`, so the next INIT resumes.
  - `rebuilding()` (`SURFACE_REBUILDING`, plus an INFO alert) is true from the post to the last swap.
  - `collect` writes the swap into `WorkerInputs`, and `apply` swaps from those logged fields at the loop boundary.
    Replay uses `provideReplaySurface` and `swapMisses`.
  - `MATCH_LOCK` is injected. Under it, a mismatch is only the WARNING `SHOT_TUNING_NOT_APPLIED` ("Saved shot tuning
    not applied: write it to code or clear it"): the committed surface stays in use, there is no rebuild, and scoring
    stays on.
- `core/Mailbox`: a lock-free triple buffer (one `AtomicInteger` swap per publish or poll) with sequence numbers. A
  read is never torn, and it allocates nothing.
- `core/ComputeWorker`: one daemon thread at `NORM_PRIORITY` (`threaded`), or `inline` for the sim and replay
  (`runInline`, the same job code and the same bytes). It has two priorities: `PLAN` (reserved for M6) and `REBUILD`
  (the lowest). Between chunks it checks the cancel flag, the time limit, and preemption. It reports a job that runs
  over its time limit or throws. The loop-side calls allocate nothing.
- Assets, written by `.\gradlew.bat --offline :TeamCode:buildShotSurface`:

  | Asset | Bytes | Feasible cells | inputHash | contentCrc |
  |---|---|---|---|---|
  | `shot-pollen.bin` | 1,443,604 | 33,807 of 60,137 | `0efd781924fabd3d` | `1ab7599e` |
  | `shot-nectar.bin` | 1,443,604 | 33,919 of 60,137 | `328f0a44b7f400a0` | `5881df0d` |
  | `shot-lob.bin` | 14,716 | 599 of 600 | `1c893c52edaac8ec` | `c6225cd1` |

  All three are under the 5 MB guard.
- Tests: `ShotSurfaceLoaderTest` (12), `ShotSurfaceHashTest` (5), `ShotSurfaceRebuildTest` (14), `AssetHashTest` (2),
  `MailboxTest` (5), `ComputeWorkerTest` (7), and `WorkerBudgetTest` (1, reported). `ShotSurfaceWriter` (1) is skipped
  unless `qb.writeShotSurface=true`.
- `WorkerBudgetTest` report (laptop; F = 8 [est], since `fieldlab.json` has no cpuFactor):

  | Surface | Laptop | Row p50 | Row max |
  |---|---|---|---|
  | POLLEN | 0.57 s | 7.8 ms | 11.8 ms |
  | NECTAR | 0.49 s | 6.8 ms | 11.2 ms |
  | Lob | 0.08 s | 8.1 ms | 9.8 ms |
  | All three | 1.14 s | | |

  The hub estimate for all three is about 9 s at 2 ms and about 5 s at 4 ms, inside the 15 to 30 s [est] of 8.2.

## Items for other packages (one per line)

- `Robot.java` (CORE phase B) needs to build `ShotSurfaceLoader` and `ShotSurfaceRebuild(alerts, worker, MatchLock.MATCH_LOCK, stepS, carry)` at construction and load `assets/queenbee/` + `ShotSurfaceFile.assetName(slot)` for each slot (`setCommitted`, null on a failed load), because loading and alert registration are setup and must never happen in the loop.
- `Robot.java` (CORE phase B) needs to call `rebuild.collect(inputs.worker)` at step 3 before the inputs are logged (live and sim only), then `apply(inputs.worker)` and `update(autoOrTeleOpRunning, params.surfaceRebuildEnabled, live)` every loop (replay included), because the swap must be a logged input. `collect` already clears `surfaceSwapped`, `surfacePiece`, `surfaceInputHash`, and `surfaceContentCrc` every loop, which covers CORE's handoff about a stale `surfaceSwapped`.
- `shot/ShotStep` (CORE phase B) needs to keep one `ShotSurfaceRebuild.Live` and call `live.fill(params, launchModel)` each loop, set `ShotInputs.surfaceRebuilding = rebuild.rebuilding()`, and hand `rebuild.surface(slot)` to the solver whenever `rebuild.swappedSlot() >= 0`, because the solver must swap only at the loop boundary. `fill` allocates only when the event air changes.
- An OpMode base or `Robot` (CORE phase B) needs to keep one `ShotSurfaceRebuild.Carry` in a static, listed in `src/test/resources/arch/mutable-statics.txt` with the reason "practice rebuild resumes at the next INIT (one rebuild rule)", because the rule resumes across OpModes. It also needs to call `ComputeWorker.stop(waitMs)` when the OpMode ends, before the next INIT posts the carried job.
- `Robot.java` (CORE phase B) needs to create `ComputeWorker.threaded(nanoSource)` with `start()` at INIT and `stop` at the end. The sim and replay need `ComputeWorker.inline(...)`, with the sim calling `runInline(n)` each loop (or after a FieldLab-sampled delay, ARCH 5.2). This is the M6 seam too.
- `replay/ReplayHarness` (CORE phase B) needs to rebuild a surface with `ShotSurfaceBuilder` from the logged tuning when the log carries `surfaceSwapped`, call `rebuild.provideReplaySurface(slot, s)` before the replay starts, and flag "surface not bit-identical" when `rebuild.swapMisses() > 0` (SHOT-PHYSICS.md 13).
- `io/WorkerInputs` (CORE) could gain a `surfaceSlot` field, because `surfacePiece` cannot tell the NECTAR HIVE surface from the lob. `apply` matches the logged hash and CRC, so this works without the field; it is optional.
- CORE phase B needs to put the practice rebuild step in main code (for example `ShotSurfaceBuilder.PRACTICE_STEP_S`). I recommend 2 ms on the hub too (about 9 s for all three surfaces [est]), because only the 2 ms surfaces have passed the accuracy gate. 8.2's 4 ms hub step would need `ShotSurfaceAccuracyTest` re-run at 4 ms first.
- `core/NanoSource` (not SURFACE's) says it is for `LoopTimer` only. `ComputeWorker` also reads it, for the job time limit on the worker side (never a loop decision), so the doc needs one line.
- `QueenBee/.gitattributes` could add `*.bin binary`. Today `text=auto` detects the assets as binary (the magic holds a NUL byte, and the staged bytes were checked identical), but an explicit rule is safer.
- SOLVE's `FireGate` needs to block AUTO_SCORE and AUTO on `ShotInputs.surfaceRebuilding` (`SURFACE_REBUILDING`) and keep MANUAL and AIM_ASSIST available, because ARCH 9.3 keeps auto-fire off only until the swap.

## Design gaps and the choices made

- **What counts as a mismatch.** A mismatch is a difference in a rebuild trigger, not any difference in the hash. A
  Sspin0 change of 0.003 or less is left to the check's nudge (8.1), and the step size is not a trigger (a hub rebuild
  may use another step). The WARNING also shows in practice when `SURFACE_REBUILD_ENABLED` is off or a live trigger
  value is not finite (no rebuild from a NaN).
- **START against "swaps when the rebuild finishes."** ARCH 9.3 has both "START cancels it" (the one rebuild rule)
  and "if INIT ends before a practice rebuild finishes ... swaps when the rebuild finishes." The rule wins: START
  cancels. `SURFACE_REBUILDING` stays true (auto-fire off; AIM_ASSIST and MANUAL on) until a later INIT finishes the
  rebuild and swaps it. That happens in practice only.
- **A failed load is not rebuilt** from the live values, even in practice (G20: MANUAL preset only). A failed asset
  means a broken build, which `AssetHashTest` catches first.
- **One job for every stale slot.** The job publishes after every row, carrying all of its finished surfaces, so the
  mailbox's "newest wins" can never lose a finished slot. Two slots that finish together are swapped one per loop.
- **Lob asset 14.7 KB, not about 8 KB.** This comes from CORE's 25 mm lob range step (CORE handoff). The size test
  checks the grid arithmetic and a 16 KB ceiling.
- **TEST-PLAN.md 4.3 names.** `MailboxStressTest` is folded into `MailboxTest` (the fast version, 10,000 two-thread
  handoffs; no `SlowTest` long version yet). `ComputeWorkerTest`'s "RK4 verify" priority is not a worker job
  (ARCH 5.2), so the worker has only `PLAN` and `REBUILD`.
- **AssetHashTest is stricter than C14.** Besides the header hash, it checks the committed CRC against a fresh build
  of the same inputs, so a change to the builder's math without a version bump also reads "stale". It shares the
  per-JVM builds of `ShotFixtures`, about 0.5 s each.
- **The handoff file name.** The package list says `docs/m4/handoffs-surface.md`, and the worktree step says
  `handoffs-m4-surface.md`. This file follows the worktree step and CORE's `handoffs-m4-core.md`.

## [VERIFY] and [MEASURE] items

- [VERIFY SDK 12.0, FieldLab FL-02] The worker thread's `NORM_PRIORITY` and its CPU group on the hub.
- [MEASURE FieldLab] The hub rebuild time (the estimate above uses F = 8 [est]).
- [VERIFY CAD] and [MEASURE] The assets carry the current G ratio (16T CAD value), masses, Cd, clScale, and spin
  ratio. Any change to those values, or to the event air, needs `.\gradlew.bat --offline :TeamCode:buildShotSurface`;
  `AssetHashTest` fails until it is run.
- [VERIFY SHOVEL-v2] The lob asset spans CORE's lob grid (range 0.25 to 0.60 m), which covers either dock stop (G9).
  No shovel number is written here.
