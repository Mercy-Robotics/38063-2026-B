# Championship FRC code research: start here

Research for Queen Bee (FTC, BIOBUZZ 2026-27) and Kinetic, written 2026-12-11. It answers this request: research
championship-level FRC team code, automation, sensor filtering (such as Kalman filters), and automated scoring and
driving practices, starting from five links (section 2). Everything was read on github.com, raw.githubusercontent.com,
chiefdelphi.com, javadoc.io, statbotics.io, and the 4414 binder site. Nothing was cloned, downloaded, built, or run.

**Read `CHAMPIONSHIP-CODE.md` first. It is the one report.** It opens with the ten practices that most separate
championship code, then covers architecture, filtering and state estimation (with the equations), automated scoring,
automated driving, autonomous, and driver and pit tools (including FalconDashboard). It ends with a team-by-team table,
the takeaways for Queen Bee (each naming the design file and section it changes), the takeaways for Kinetic, and
sources.

---

## 1. Files and reading order

| Order | File | What it is | Size |
|---|---|---|---|
| 1 | `CHAMPIONSHIP-CODE.md` | **The report**: short answer, every theme, team table, Queen Bee and Kinetic takeaways, sources | medium |
| 2 | `topic-estimation.md` | Sensor filtering and pose estimation compared across teams; Kalman gain math; FTC SDK facts; Queen Bee deltas E1 to E19 | long |
| 3 | `topic-auto-scoring.md` | Aiming, shoot on the move, fire gates, feeding, miss feedback (recommendations 1 to 24) | long |
| 4 | `topic-auto-driving.md` | Stick shaping, heading lock, drive-to-pose, speed and tip limits, collisions (recommendations 1 to 18) | long |
| 5 | `topic-autonomous.md` | Auto structure, choosers, adaptive autos, vision pickup, recovery, timing (recommendations 1 to 15) | long |
| 6 | `topic-driver-tools.md` | Alerts, pre-match checks, lights, rumble, Driver Station screen, dashboards, post-match review (QB1 to QB10) | long |
| 7 | `topic-architecture.md` | Code structure, logging and replay, tests, CI, robustness (R1 to R17) | long |
| 8 | `source-1678.md` | FRC 1678 Citrus Circuits 2026 code, file by file | reference |
| 9 | `source-254.md` | FRC 254 Cheesy Poofs 2025 code, file by file | reference |
| 10 | `source-2910.md` | FRC 2910 Jack in the Bot 2026 code, file by file | reference |
| 11 | `source-4414-site.md` | FRC 4414 HighTide 2026 binder and Chief Delphi thread (no public 2026 code) | reference |
| 12 | `source-4414-falcon.md` | 4414's `FalconDashboard` fork, plus the binder's shot and tool images | reference |
| 12a | `source-4414-2023.md` | 4414's 2023 robot (Tsunami): a claim-by-claim check of a pasted summary, and what 4414 did in 2023 (added 2026-12-12) | reference |
| 13 | `source-peers.md` | 6328, 971, 3476, 4481, 1114, FTC 8393, FTC 16379 | reference |
| - | `CHAMPIONSHIP.md` | Superseded: a pointer to `CHAMPIONSHIP-CODE.md`, kept so old links still work | stub |

The topic files compare teams and make the recommendations. The source files hold the file paths, links, constants,
and line numbers that back them. `CHAMPIONSHIP-CODE.md` cites them with short pointers: `[est 7.2]` means
`topic-estimation.md` section 7.2. The other prefixes are `sco`, `drv`, `aut`, `tools`, `arch`, `s1678`, `s254`,
`s2910`, `s4414`, `s4414-23` (the 2023 robot), `sfal`, and `peers`. The parallel simulator research is in `../simulators/` (start at its
`README.md`).

**Marks used in every file.**

- [UNVERIFIED] = could not confirm in a primary source.
- [VERIFY] = an FTC-side fact to check on the robot or in the SDK.
- [calc] = arithmetic done here.
- [inferred] or [ANALYSIS] = a reading or reconstruction that the source does not state.
- [TUNE] = a starting value.

Quotes from any source are 15 words or fewer.

---

## 2. The five sources the request named

**FRC 1678, `C2026-Public`** (https://github.com/frc1678/C2026-Public; `source-1678.md`). A single-commit,
post-season dump of the 2026 robot (Milstein Division winner).

- The whole chassis aims (no turret), with a one-pass look-ahead. It uses an air-time line fitted to long shots, so
  it leads hub shots by about half the measured air time.
- The fire gate is strict: 1.3 deg heading, 80 rpm, 0.5 deg hood, and 1.0 m/s.
- Vision trust changes by phase of play.
- Collisions in AUTO are detected from planned versus actual speed.
- The flywheel "overruns" at the start of a volley.
- No license of its own: ideas only.

**FRC 4414 binder site** (https://2026.team4414.com/; `source-4414-site.md`). The 2026 Championship winner's
technical binder. No robot code is public, so the material is the binder text, its images, and the team's Chief
Delphi posts:

- An offline, robustness-picked shot map fitted to polynomials, tuned with two knobs.
- Tilt-compensated shots.
- A turret camera time-matched to the turret angle.
- A fully state-machine robot.
- AI-agent development with tests as the check.
- 12 in-house apps (log server, power analyzer, shot calculator, film review).
- A dye-rotor indexer that stirs balls.

The exact shot math is a reconstruction here [inferred].

**FRC 4414, `FalconDashboard`** (https://github.com/Team4414/FalconDashboard; `source-4414-falcon.md`). A 2021 fork
of 5190's Kotlin trajectory generator and live field viewer, with about 150 lines changed. It is not 4414's 2026
software. Useful for Kinetic: the actual-versus-reference trail per path and the footprint drawing. No license: read,
do not copy.

**FRC 254, `FRC-2025-Public`** (https://github.com/Team254/FRC-2025-Public; `source-254.md`). The 2025 robot, under
MIT.

- A named, logged "ready to score" gate, including "not rocking".
- Eight vision gates, and single-tag vision that keeps the gyro heading.
- An exclusive-tag lock while aligning.
- Mechanism staging by time-to-arrival, with a hold point.
- An A* superstructure graph with measured edge costs.
- An auto interpreter driven by typed strings.

**FRC 2910, `2026CompetitionRobot-Public`** (https://github.com/FRCTeam2910/2026CompetitionRobot-Public;
`source-2910.md`). The 2026 Championship finalist's robot (2025 Championship winner), MIT, with GPL AdvantageKit
files.

- Simple: no filter (vision hard-resets translation).
- Range from AprilTag pixel height through a 10-point table.
- Two five-point shot tables.
- A loose flywheel gate.
- A scoring fallback ladder.
- Skew compensation for field-centric driving.

**Peers added for coverage** (`source-peers.md`). Each published 2025 or 2026 code with something the five named
sources lack:

- 6328 (2026, MIT): a hand-written fixed-gain Kalman estimator with rewind and replay, a launch calculator, and a
  battery model.
- 971 (Apache-2.0): an EKF, named rejection reasons, and a turret rate feedforward.
- 3476 (2026, BSD-3): a skid detector, a flywheel auto-tuner, and tests from real logs.
- 4481 (2026): a turret robot.
- 1114 (2026, MIT): a Limelight reject ladder.
- FTC 8393 and FTC 16379: FTC baselines, including a turret with a Limelight 3A and Pinpoint.

Results are in `CHAMPIONSHIP-CODE.md` section 1. "Championship-level" here means the 2026 Championship winner and
finalist, plus event winners and Championship division contenders.
