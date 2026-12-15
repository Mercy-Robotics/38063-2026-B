# M2 FIELDLAB: changes needed in other packages' files

Each line follows the pattern "file needs change because reason". The full package handoff is
`handoffs-m2-fieldlab-parallel-after-shared-phase-a-.md`.

- `shared/fieldmath/.../FieldLabKeys.java` (SHARED) needs constants for the extra row names FieldLab writes as literals.
  FieldLab can then use the constants, and ANALYZE can match them without copying strings. The names:
  - FL-01 kinds: `chBaseline`, `chSideProbe`, `sideProbeCalls`, `bulkCHRef`, `isOverCurrentAfterBulk`
  - FL-01 i2cFail note: `changed`
  - FL-02 mix label: `FIRST2S`
  - FL-16 extra keys: `statusAtWrite`, `xOffsetBefore`, `xOffsetAfter`, `yOffsetBefore`, `yOffsetAfter`,
    `yawScalarBefore`, `yawScalarAfter`, `handRateTicksPerS`, `zeroMs`, `headingAtStillDeg`, `driftDegPerS`, `reads`,
    `pinpointDriftDeg.<s30|s150>`, `moved`
- `tools/fieldlab/` (ANALYZE) needs to read the row conventions in `FieldLab/README.md` "The OpModes".
  - FL-01: one file per step, with mode = the step.
  - FL-02 First Two Seconds: rows have `mix=FIRST2S` and `variant=warm|cold`, and mode is `firstTwoS/<variant>`.
  - FL-09: `part` is `a`, `c1`, `c2`, `c4`, or `d`. A frame with no tag has `id=-1`.
  - FL-10: one file per session (mode `poses`), rewritten after every pose.
  - FL-15: one file per record size, with mode `good/600` or `good/2000` and the header `recordBytes`.
  - FL-16: the extra keys listed above.
  - Header extras: `missing`, `skippedOps`, `end`, `pipeline`, `probeDpsPerPower`, `droppedRows`.
- `tools/fieldlab/hub_snapshot.py pull-cards` (ANALYZE) needs to copy only `FL-*.csv` from `/sdcard/FIRST/fieldlab/`.
  The reason: FL-15 writes a scratch file `fl15-scratch-<bytes>.bin` there and deletes it after each phase, but a crash
  can leave it behind.
- `docs/m2/FIELDLAB-RUNBOOK.md` (SHARED phase B) needs the key details FieldLab implements but the runbook leaves out:
  - FL-01: after a step ends, the D-pad picks the next step and A runs it in the same OpMode run.
  - FL-09: in INIT, D-pad left and right pick the part (a, c, d) and up and down pick the pipeline. Part d re-asks the
    floor prompt.
  - FL-10: in INIT, D-pad up and down pick the pipeline. After START they pick the pose, and the pose advances by itself
    from 12 back to 1.
  - FL-16 step 6: press A while turning, keep turning through the 3 s countdown to the zero, then hold still when
    asked and press A.
