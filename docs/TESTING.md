# Testing

## Unit tests

From `QueenBee/` (JDK 17):

```powershell
.\gradlew.bat --offline :TeamCode:testDebugUnitTest
.\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.arch.*"
```

Run the same command in `FieldLab/`. Results are in `TeamCode/build/reports/tests/`.

| Option | Effect |
|---|---|
| `-Pqb.timing=strict\|ci\|report` | How hard the loop timing budgets are |
| `-Pqb.bench=full` | Longer CPU benchmark |
| `-Pqb.writeControls=true` | Rewrite `docs/CONTROLS.md` and the controls golden sheet |
| `-PupdateGolden=<name>` | Rewrite one golden file |

A changed golden file means the robot behaves differently. Update one only when that change is intended, and say why in
the commit. Never fix a failing test by deleting or weakening it.

## Simulator

Tests under `sim/` run the whole robot loop against a simulated drive, mechanisms, balls, and camera. Sim numbers are
estimates, so a passing sim test does not prove the robot works.

## Replay

The robot logs every input. `ReplayParts` feeds a log back through the same loop, and `replay/` tests check that the
outputs match bit for bit.

## Python tools

```
python -m unittest discover -s tools/qbdata -p "test_*.py"
python -m unittest discover -s tools/guards -p "test_*.py"
python -m unittest discover -s tools/fieldlab -p "test_*.py"
```

The snapshot test in `tools/qbdata` runs only on a machine that has the CAD folder. It skips when the CAD has moved on
since `data/queen-bee.json` was last extracted.

## Before you push

`sh tools/precheck` runs the public-repo guard, the Python tests, the generated-file check, the Kinetic pin check, and
both apps' builds and tests. CI runs the same steps.

## Checks on the robot

Put the robot on blocks for anything that moves, keep an adult present, and keep a hand on STOP. Read the INIT health
report before START: FATAL blocks START; WARNING and PLACEHOLDER lines name what is missing or unmeasured. The open
measurements are in [FIELD-RUNBOOK.md](FIELD-RUNBOOK.md).
