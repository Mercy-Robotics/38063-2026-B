# Sim arena, agents, and the autonomy view (lane D)

Status: implemented on `autonomy/D` (test code under `sim/world`, `sim/ball`, `sim/view`; main code in
`logging/AScope*` and the view-entry block of `logging/LogSchema`). Part of AUTONOMY.md sections 11, 12, and 14; the
integrator links this file from there.

## 1. What it adds

- **Contact physics** (`sim/world/Arena`, `ContactSolver`): our chassis, up to four agent robots, the perimeter walls,
  the HIVE base (four legs and two foot bars), the four FLOWER pipes, and the balls, in 2D. No new dependency.
- **Agents** (`Scripted`, `Donor`, `Cycler`, `Defender`, plus the contract's `STATIONARY`): deterministic other
  robots that drive, push, collect, shoot, defend, and park.
- **Referee events** for robot contact: G417 (HIVE contact), G420 (a ram into an opponent), and G421 (a PIN past
  3 s, with the MAJOR every 3 s).
- **View entries** (AUTONOMY.md 14) in the sim recorder and the hub writer, file only (R704), allocation-free in the
  loop, and a public AdvantageScope template (`tools/ascope/`).

With no arena (`SimArena.NONE`, the default) nothing changes: no arena draw, no chassis change, the same goldens and
state hashes (`SimArenaContractTest`, `ArenaDeterminismTest`, `SimStateHashTest`, `ReplayParityTest`).

## 2. Using it

```java
SimWorld w = runner.world;                       // or new SimWorld(options.balls(true))
Arena a = Arena.attach(w);                       // turns off the static partner box; the ball world goes physical
double[] p = Donor.recordStart(true);
a.add(true, true, p[0], p[1], p[2], Donor.recordPartner(true));   // the world-record partner
a.add(false, false, x, y, h, new Cycler(...));                     // an opponent cycler
a.add(false, false, x, y, h, Defender.audienceFace(true, 78.0));  // an opponent defender
a.teleopStartsNow();                             // for a TELEOP-only run: match time 38 s now
```

`Arena.replacePartner(policy)` swaps a scenario's static partner box (`SimWorld.partnerRobot`) for a driving agent at
the same pose. `ArenaFixtures.standardThree` is the test set-up used by the acceptance run.

## 3. One arena step

`SimWorld.advanceToNs` calls `arena.step` after the plants (drive, Pinpoint, IMU) and the ball world, every 2 ms:

1. **Policies and drive.** Each agent's policy gives a field velocity; a first-order drive (time constant
   `AGENT_TAU_S`) tracks it with its push capped by traction (`AGENT_MU` m g), so a heavier or faster robot can shove
   it. A NaN command is counted and ignored.
2. **Robot contact.** The solver resolves robot-robot (oriented boxes), robot-wall, robot-leg, robot-foot-bar, and
   robot-pipe contact for our chassis (a box of the start-box length, the robot's mass and yaw inertia from the
   generated config) and the agents.
3. **Chassis feedback.** Our chassis's velocity change and overlap correction go to `SimChassis.addContact`; the drive
   plant applies them on its next step as an acceleration and a displacement, so a push slows and turns the robot and
   the Pinpoint and the IMU see it (`ArenaContactTest`). With no contact nothing is written, so an arena with nothing
   touching leaves the run bit for bit the same.
4. **Events.** HIVE contact, rams (our approach speed at least `RAM_MPS` into an opponent, the faster robot being us),
   PIN clocks both ways (`PinWatch`: two opposed contact normals hold a robot; the PIN ends after the pinner backs
   off 2 ft and stays off 3 s), contact seconds with the partner and opponents. They go to the referee
   (`Referee.contact`) when the ball world runs.
5. **Balls.** Agents push floor balls with their bumpers (and capture them in their mouth zone when their intake is
   on), balls bounce off the HIVE base and the pipes, and hit each other (impulse with restitution `BALL_COR`). The
   ball world's own rolling, wall bounce, and our robot's push run before this, in its physical mode.
6. **Blockers.** Each agent's box moves in `FieldBlockers`, so agents block the wall-sensor cones and the camera.

## 4. The contact solver

`ContactSolver` is a small sequential-impulse solver (the Box2D-lite scheme) over preallocated arrays: at most
`MAX_BODIES` bodies and `MAX_CONTACTS` contacts (an overflow is counted, never thrown).

- **Detection**: separating-axis test between oriented boxes, with the contact points from the corners of each box
  inside the other; box-circle; circle-circle; and the four walls as half-planes.
- **Velocity pass**: `velocityIterations` rounds of normal impulses (accumulated and clamped at 0) and Coulomb
  friction (clamped by `friction` times the normal impulse; `wallFriction` on walls). Restitution `restitution` only
  above `restitutionThresholdMps`, so resting contact does not jitter.
- **Position pass**: `positionIterations` rounds of non-energetic projection (Baumgarte-free): overlap beyond `slopM`
  is removed at `positionFactor` per round, at most `maxCorrectionM` per contact, without touching velocities. This is
  what keeps a robot pushed into a wall from sinking in or being launched back out.
- **Reports**: each contact's bodies, normal, depth, approach speed, and normal impulse, for the event step.

Energy never grows in a collision (`ContactSolverTest`: head-on, glancing, pushing into a wall, and a 10 s crowd at
full restitution with no friction).

## 5. Static geometry and balls

- **HIVE base**: the four frame legs (the manual's leg size at the frame corners of the single central frame) and two
  foot bars along the frame depth between the audience and rear legs on each side, as static boxes
  (`FieldBlockers.hiveContactBoxes`). The foot-bar width equals the leg size [MEASURE on the real field].
- **FLOWER pipes**: circles of the manual's top-opening radius at the four FLOWER axes (`FieldBlockers.flowerPipes`).
- **Balls** (`BallWorld.physical`, set by the arena): rolling resistance `ROLL_CRR` g plus a viscous term
  `ROLL_VISCOUS_PER_S` times the speed (a ball stops where the closed form says, `BallRollTest`), wall bounce with
  `WALL_COR` and `WALL_TANGENT_KEEP` of the slide, our robot's bumpers as a moving surface (`ROBOT_COR`), ball masses
  [est] for the ball-ball impulse. With the physical mode off, the older fixed slide is unchanged.

## 6. Agents

| Policy | What it does | Uses |
|---|---|---|
| `STATIONARY` | holds its pose (the contract's default) | blocking tests |
| `Scripted` | time-stamped waypoints (match s, x, y, heading); feed-forward along each segment, led by the drive's time constant, plus a proportional correction; holds the first pose before and the last after | the record partner's route, hand-written traffic |
| `Donor` | stages 4 POLLEN in a row touching one face at match start (G304.G), holds still, then leaves on its route and parks | the world-record partner: against our alliance wall, rear of the wall FLOWER, its 4 pre-loads along its audience face from the wall out, still until 26 s, then into the LOADING ZONE by 29 s [est from the match video] |
| `Cycler` | from its start time: seeks the nearest ball it may take (POLLEN or its own NECTAR, never an opponent NECTAR, at most 4), drives to its shooting spot, shoots one ball per `shotPeriodS` at its alliance's up CELL (made with `hitRate`, a miss lands near the HIVE), and parks at its time | traffic and contested balls |
| `Defender` | still in AUTO; in TELEOP shadows our robot from the field-center side with a small standoff; backs off 1 m when its PIN clock on us reaches 2 s (so it never earns G421); from `laneFromS` parks in our lane at our HIVE's audience face | avoidance and pathing tests |

All agents steer around the HIVE frame (`Steer.detour`), draw nothing random but from the arena's stream, and allocate
nothing per step.

## 7. Referee events

| Rule | Sim check | Where |
|---|---|---|
| G417 | with an arena, our chassis touching a HIVE leg or foot bar (the solver's contact), instead of the footprint check | `Referee.step` |
| G420 | a ram into an opponent at `RAM_MPS` or more, we being the faster robot (2D physics cannot tip a robot, so this is the stand-in for a tipping or entangling hit) | `Referee.contact` |
| G421 | a PIN of an opponent past 3 s: one episode per PIN, and a MAJOR every 3 s after (`Referee.pinMajors`) | `Referee.contact` |

The footprint check that G417 uses without an arena places legs at each HIVE's CELL center rather than at the shared
frame's corners; it is left unchanged so older runs keep their referee reports (an open item for the integrator).

## 8. Determinism and budget

- One `SplittableRandom` from `SimWorld.arenaSeed`, drawn only when an arena is set; `Arena.hash()` covers every
  agent, policy state, and counter. Same seed, same hash (`ArenaDeterminismTest`); the integrator may mix it into
  `SimWorld.stateHash`.
- `ArenaBudgetTest`: a 150 s physics-only match with the three standard agents and 40 balls runs the arena at 12 to
  32 us per 2 ms step on the desktop, depending on the laptop's load (budget 100 us, a twentieth of the step), and the
  whole match in 1 to 3 s of wall time (budget 20 s); a steady second of world and arena steps allocates nothing.
- `ArenaMatchTest` (the acceptance run): the DONOR partner, a CYCLER, and a DEFENDER run 150 s with 40 balls over 20
  seeds with no NaN, no robot or ball through a wall, no agent center inside the HIVE base, the deepest robot overlap
  under 3 cm, and the contact table never full.

## 9. View entries (AUTONOMY.md 14)

| Entry | Type | Writer | Source |
|---|---|---|---|
| `AScope/Field/Partner` | `struct:Pose3d` | sim recorder | the partner agent (truth) |
| `AScope/Field/Opponents` | `struct:Pose3d[]` | sim recorder | the opponent agents (truth) |
| `AScope/Field/Tracks/Robots` | `struct:Pose3d[]` | hub writer and sim recorder | `WorldView` robot tracks (a moving track faces its motion) |
| `AScope/Field/Tracks/Balls/<kind>` | `struct:Translation3d[]` | hub writer and sim recorder | `WorldView` balls by `BallKind`: `pollen`, `nectar/Red`, `nectar/Blue`, `unknown` |
| `AScope/Field/Path/Active` | `struct:Translation3d[]` | hub writer and sim recorder | the active path, sampled 4 points per cubic segment plus the end |
| `AScope/Field/Robot/Components` | `struct:Pose3d[]` | hub writer and sim recorder | the joints through a component rig: turret, hood, lift, shovel, intake |

- **Late start.** Each entry is started in the frame where its source is first set (`AScopeView.setWorld`, `setPath`,
  `setRig` plus `joints`), with the Quaternion, Rotation3d, and Pose3d schemas before the first Pose3d entry. A log
  with no source set is byte for byte the older form, so the replay golden and every committed log stay as they are.
  A frame that is dropped after starting an entry starts it again in the next frame.
- **Cadence.** One group per frame, the next due one in turn: tracks and balls at 10 Hz, components at 20 Hz on change,
  the path on change. `AScopeView.worstFrameBytes()` adds the largest single group (`Autonomy.worstBytes`, about
  1.2 KB for a full ball map), so the frame buffer and the ring grow by that much (`HubViewBudgetTest` checks the
  sum).
- **Components and R1.** The components entry keeps the G47 name agreed with Kinetic
  (`AScope/Field/Robot/Components`; AUTONOMY.md 14 shortens it to `AScope/Robot/Components`). It is written only with a
  rig installed; no rig is installed by default, so no committed log has robot joint poses
  (`CommittedLogsStayManualTest`). `AScopeView.Rig.standard()` uses only pivots the generated config already has (the
  turret axis, the hood about the shooter's main shaft [VERIFY]); the shovel pivot and the zeros are placeholders until
  the data file has them.
- **Path source.** `logging` is a pure package and cannot import `nav`, so the view reads the path through
  `AScopeView.PathSource`; `sim/view/PathResultSource` is the adapter the robot wiring can copy.
- **Wiring (integrator).** `InputLog.view()` returns the view; the wiring calls `setWorld(worldTable)`,
  `setPath(adapter)`, and, only locally until R1, `setRig(...)` plus `joints(...)` each loop before `InputLog.commit`.
  The sim recorder takes the same sources (`SimRecorder.setWorld`, `setPath`, `setRig`) and adds the truth entries
  from the arena by itself.

## 10. The robot model (local only)

A local tool in the `render/ascope-model` folder next to the code folder (never committed) converts the robot STEP into
AdvantageScope's custom robot folder: one GLB per moving component (drive base, turret, hood, lift, intake, shovel),
with the `config.json` offsets taken from the local CAD. It runs only under the CAD memory guard (2.5 GB cap) and was
proven on one small module. The folder stays local until `data/decisions.json` shows `cad_approved` and
`design_frozen` (decision R1). The repo has only `tools/ascope/robot-template/` (placeholders, no numbers, no meshes).

## 11. Open items

- `SimWorld` has no public visor accessor, so the recorder's intake component is 0 (needs `visorM()` or similar).
- `data/queen-bee.json` has no shovel pivot, visor travel origin, or hood pivot record: `Rig.standard()` uses
  placeholders for those (`shovel.pivot`, `intake.visorPivot`, `hood.pivot`).
- The integrator may mix `Arena.hash()` into `SimWorld.stateHash()` and wire the view's sources in `InputLog`'s
  owner.
- The footprint G417 check's leg positions (section 7).
- Agent drive numbers, ball masses, and the record partner's pose and timing are estimates.
