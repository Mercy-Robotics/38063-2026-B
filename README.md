# Queen Bee robot code

Robot code for Queen Bee (FTC BIOBUZZ 2026-27): a Java app for two REV hubs, built on the FTC SDK, Pedro Pathing, and
the Kinetic dashboard. No part of it has run on the finished robot yet. Values marked `VERIFY` or `MEASURE`
are estimates until someone checks them.

## Build

Install JDK 17 and the Android SDK. Point `QueenBee/local.properties` at the SDK (never commit it). In PowerShell:

```powershell
$env:JAVA_HOME = "<path of your JDK 17>"
cd QueenBee
.\gradlew.bat --offline :TeamCode:assembleDebug
```

In Git Bash use `./gradlew`. Drop `--offline` the first time, or when Gradle reports a missing artifact.

## Deploy

Connect the Control Hub (USB-C, or Wi-Fi with `adb connect 192.168.43.1:5555`), then run
`.\gradlew.bat :TeamCode:installDebug`. Copy `QueenBee/robot-config/QueenBee.xml` to the hub's `/sdcard/FIRST/` and
activate it on the Driver Station. The OpModes are `QB TeleOp`, `QB Manual TeleOp`, and `QB Auto`.

## Test

```powershell
.\gradlew.bat --offline :TeamCode:testDebugUnitTest
```

Run `sh tools/precheck` from the repo root before you push. See [docs/TESTING.md](docs/TESTING.md).

## Repo map

| Folder | What is in it |
|---|---|
| `QueenBee/` | The robot app (Android project) |
| `FieldLab/` | A separate app that measures hub and field facts on the StarterBot |
| `shared/` | Plain Java used by both apps and the laptop tools |
| `data/` | Robot, field, and measurement numbers; the config generator reads these |
| `tools/` | Config generator, public-repo guard, Kinetic pin, FieldLab analyzer |
| `docs/` | The documents below |

## Docs

- [Architecture](docs/ARCHITECTURE.md): the loop, packages, data flow, and safety rules.
- [Controls](docs/CONTROLS.md) (generated) and [hardware](docs/HARDWARE.md) (generated).
- [Testing](docs/TESTING.md).
- [First robot tests](docs/ROBOT-TESTS.md): the safe order, on blocks first.
- [Field runbook](docs/FIELD-RUNBOOK.md): what still has to be measured on the robot and field.
- [Tuning](docs/TUNING.md) and [Kinetic](docs/KINETIC.md).
- [Config report](docs/config-report.md) (generated): every config value and where it came from.

## Public repo

This repo is public. Never add names, email addresses, or local user paths. Official field and FIRST sizes are allowed
when their source is named. Field CAD files, meshes, and pictures made from them are not.
`tools/guards/check_public.py` checks this.
