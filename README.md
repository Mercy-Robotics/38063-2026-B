# Queen Bee robot code

[![CI](https://github.com/Mercy-Robotics/38063-2026-B/actions/workflows/ci.yml/badge.svg)](https://github.com/Mercy-Robotics/38063-2026-B/actions/workflows/ci.yml)

Robot code for Queen Bee, the 2nd 2026-27 BIOBUZZ robot for FIRST Tech Challenge Team 38063 Mercy Bears. Queen Bee has a mecanum drive, a turret shooter that scores POLLEN and NECTAR in the HIVE, an indexer,
a roller intake, a lift, and a shovel tool for the FLOWER. The code follows paths with Pedro Pathing, uses the Kinetic
dashboard for tuning, plans, and logs, and reads its geometry and ports from a config generated from the robot CAD.

## Status

| | Now |
|---|---|
| Milestone | M1 of M0 to M9 done: the IO seam and the four worlds (hardware, desktop sim, replay, and test fakes). |
| What runs | The app builds, and every unit test runs on a desktop JVM in CI. The desktop sim drives a square under the real Pedro follower, and a logged run replays bit for bit. |
| Not yet verified | No code has run on a robot. The match OpModes `QB TeleOp` and `QB Auto` are shells. The CAD is not approved, so every hardware value is a placeholder; values marked `VERIFY`, `MEASURE`, or `TUNE` wait for measurement or tuning on the robot. |
| Next | Bring-up code first (aiming to drive by about 2027-01-10), then the simulator, the adaptive AUTO planner, and the shot physics. The milestone list is in [`docs/design/ARCHITECTURE.md`](docs/design/ARCHITECTURE.md) section 22. |

## How the code is organized

| Folder | What is in it |
|---|---|
| [`QueenBee/`](QueenBee) | The Android Studio project (FTC SDK 12.0). Team code is in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`, one package per layer. See [`QueenBee/README.md`](QueenBee/README.md). |
| [`data/`](data) | Config data: `queen-bee.json` (read from the CAD), carried values, decisions, measurements, and field numbers. |
| [`tools/`](tools) | `qbdata/` (the config generator), `guards/` (public-repo checks), `kinetic/pin.py` (the Kinetic pin check), `precheck`, and `setup-repo` (sets the commit address and installs the pre-push guard). |
| [`docs/`](docs) | The generated port table ([`HARDWARE.md`](docs/HARDWARE.md)), the open placeholders ([`config-report.md`](docs/config-report.md)), the design and specs ([`design/`](docs/design)), research notes ([`research/`](docs/research)), and milestone reports (`m0/`, `m1/`). |

The config is never edited by hand: `tools/qbdata/extract.py` reads the CAD into `data/queen-bee.json`, and
`tools/qbdata/emit.py` writes the Java config, the Robot Controller XML, and the docs from it.

## Build and test

You need Android Studio (or the Android SDK), JDK 17, and Python 3.

```sh
cd QueenBee
sh ./gradlew :TeamCode:assembleDebug :TeamCode:testDebugUnitTest   # on Windows: .\gradlew.bat ...
```

The tests check timing budgets. On a slow computer, add `-Pqb.timing=ci` (the wider margin CI uses).

Before you push, run `sh tools/precheck` from the repo root (Git Bash on Windows, with `JAVA_HOME` set to a JDK 17).
It runs the same steps as CI: the public-repo guard, the Python tool tests, `emit.py --check`, the Kinetic pin check,
the build, and every unit test. Precheck builds offline, so run the Gradle command above once (online) first.

Install the pre-push guard once in each clone, from the repo root (Git Bash on Windows):

```sh
h="$(git rev-parse --git-path hooks)" && cp tools/guards/pre-push "$h/pre-push" && chmod +x "$h/pre-push"
```

Every `git push` then runs `tools/guards/check_public.py` on the tree and on each commit the push sends, and stops the
push if something must not be public. Copy it again when `tools/guards/pre-push` changes. `sh tools/setup-repo
<commit-address>` installs it the same way and also sets this repo's commit address.

If CI shows a red X, open the run and read the first red step. `guard` means a file must not be public, the
generated config is stale, a Python tool test failed, or the Kinetic copy changed. `build-test` means a compile error
or a failing test (the `test-reports` artifact says which). Fix it with a new commit, never by deleting a test.

## Documentation

The design documents live in [`docs/`](docs) for now. They will move to the repo's wiki later. To record a sim match
and watch it in Kinetic (or AdvantageScope), see [`docs/SIM-VIEW.md`](docs/SIM-VIEW.md).

## Credits

- [FTC SDK](https://github.com/FIRST-Tech-Challenge/FtcRobotController) by FIRST: the Robot Controller project.
- [38063 StarterBot code](https://github.com/mercyhsb-robotics/FTC_2026_2027_Team38063): the team's earlier robot
  code, which Queen Bee's route and control code was ported from (now under this repo's MIT License).
- [Pedro Pathing](https://pedropathing.com/): the path follower, pulled in as a Gradle dependency.
- [Kinetic](https://github.com/XrxcGH/Kinetic-Dashboard): the dashboard and robot library. A pinned, unmodified copy
  of the library is in `QueenBee/TeamCode/src/main/java/com/kinetic` (commit in
  [`QueenBee/kinetic.pin`](QueenBee/kinetic.pin)). Queen Bee is a beta test robot for Kinetic.

## License

The team code is under the [MIT License](LICENSE). The FTC SDK files keep FIRST's license
([`QueenBee/LICENSE`](QueenBee/LICENSE)), and the Kinetic copy keeps its MIT license
([`QueenBee/KINETIC-LICENSE.md`](QueenBee/KINETIC-LICENSE.md)). [`NOTICE`](NOTICE) lists every part that came from another source.
