# FieldLab

A separate app that measures hub call costs, loop periods, CPU speed, Limelight latency, HIVE tag poses, SD stalls, and
Pinpoint behavior on the StarterBot. **Never use it in a match.** The session steps are in
[../docs/FIELD-RUNBOOK.md](../docs/FIELD-RUNBOOK.md).

```
gradlew.bat --offline :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
```

Copy `local.properties` from `QueenBee/`. Installing FieldLab replaces the team app, so reinstall it afterward.

- `TeamCode/src/main/java/org/firstinspires/ftc/fieldlab/`: the measurement OpModes (FL-xx).
- `TeamCode/src/main/java/com/kinetic/`: a byte copy of the pinned Kinetic library. Never edit it; use
  `python tools/kinetic/pin.py --copy-fieldlab` and `--check`.
- `../shared/`: the file format, kernels, and transaction mixes, also used by the laptop analyzer.
- `robot-config/FieldLab.xml`: its robot configuration. Never edit the team's own.
