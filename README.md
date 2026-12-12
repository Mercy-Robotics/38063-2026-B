# Queen Bee robot code (FTC team 38063, BIOBUZZ 2026-27)

Robot code for Queen Bee, team 38063's 2026-27 robot (concept H): a mecanum drive, a turret shooter that scores
POLLEN and NECTAR in the HIVE, an indexer, a roller intake, a lift, and a shovel FLOWER tool.

| Folder | What is in it |
|---|---|
| [`QueenBee/`](QueenBee) | The Android Studio project (FTC SDK 12.0). Team code is in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/queenbee`. See [`QueenBee/README.md`](QueenBee/README.md). |
| [`docs/design/`](docs/design) | The code design: [`ARCHITECTURE.md`](docs/design/ARCHITECTURE.md), the specs (shot physics, AUTO planner, localization, port map, config generator, Kinetic plan, test plan), and the research notes behind them. |
| [`docs/research/`](docs/research) | Research reports: how FRC and FTC simulators model physics, tuning, timing, and odometry, and how championship FRC teams write their code. |

**Status:** `QueenBee/` holds an early skeleton (it compiles and passes its JVM unit tests; it has not run on a robot).
It predates the current CAD, so the design in `docs/design/` decides what is kept, adapted, or replaced. Values marked
`[VERIFY]` or `[TUNE]` are placeholders until they are measured.

The robot's dashboard is [Kinetic](https://github.com/XrxcGH/Kinetic-Dashboard), pinned to a pre-release library copy.
