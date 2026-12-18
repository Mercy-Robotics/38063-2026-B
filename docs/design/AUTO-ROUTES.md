# AUTO route orders and the G409 fall keep-out (lane A, round 2)

This is lane A's round 2 report, next to [AUTO-LANE-A.md](AUTO-LANE-A.md) (the planner, the executor, and the record
benchmark) and [AUTONOMY.md](AUTONOMY.md) 12.1 (the record route). It adds two re-orders of the record shape as Mode 2
scripts, models the planner's own G409 spill fall keep-out (`AUTO-PLANNER.md` 5.2) in the task-level AUTO sim, and
compares the record shape, both re-orders, and Mode 1 with the keep-out off and on. Sim only: every time is [est] until
the robot runs. This file is public: game-manual field values only, no CAD-derived number, no team named other than
38063. The re-ordered route comes from a local route study (not in this repo); this file describes its nodes by role.

## 1. What was added

| Piece | Where | What it does |
|---|---|---|
| `THREE_TIP_GARDEN_FIRST` | `auto/routes/TaskScripts` | The order the route study recommends: GARDEN > rear FLOWER > partner row > red-wall FLOWER (section 2). Second in the INIT menu, right after the record shape |
| `THREE_TIP_PARTNER_FIRST` | `auto/routes/TaskScripts` | The user's proposed order: partner row > rear FLOWER > red-wall FLOWER > GARDEN (section 2). Third in the INIT menu |
| `FieldPoints.AW`, `PlanField.SPOT_AW` | `game`, `auto/plan` | A new audience CELL stand off the audience wall (section 2.1). A script node: the planner's menus use the first `PlanField.PLANNER_SPOTS` spots, which leave AW out, so Mode 1 is unchanged |
| `SpillFallZone` | `auto/plan` | The keep-out's geometry: center, radius, window, footprint distance, and a path test (section 3). Pure and allocation-free, ready for the planner to use |
| Keep-out in the sim | `sim/auto/AutoMatchSim` (`Options.spillKeepOut`) | Off: legs drive through a fall window. On: a move into the keep-out during the window waits where the robot stands until the window ends |
| G409 in the referee | `sim/auto/AutoReferee` | Counts a move inside the tipping CELL's keep-out during its fall window, on or off |
| Mid-tip reflex fix | `auto/plan/AutoDirector` | Mode 2's "shoot the up CELL" reflex now uses the CELL that is up once a TIP under way completes (section 5) |
| `RouteOrderBenchmarkTest` | `sim/auto` | The comparison of section 4; writes `build/reports/auto-route-orders.txt` |

## 2. The two re-orders

Both start at the record start (GL: side on the audience wall, centerward of the GARDEN, the 4 pre-loads aboard), use
the P6 donor partner's staged row, stop to shoot every volley, and fire every ball held (no pause rule, so the 4th
pre-load is fired too and lands in the swinging HIVE, as in the record match). Mode 2's reflexes stay on: a SHOOT goes
to the actual up CELL, and a FLOWER pull with balls aboard shoots them first.

| Volley or move | G > FR > PR > FW (recommended) | PR > FR > FW > G (user) |
|---|---|---|
| V1 | Audience CELL in place at the start (TIP 1) | Same |
| Pickup 1 | GARDEN wall sweep from the line-up spot (the start) | Partner row |
| V2 | Rear CELL from the rear FLOWER's stand (its pre-dock) | Same |
| Pickup 2 | Rear FLOWER pull | Same |
| V3 | Rear CELL from the rear FLOWER's dock, no move (TIP 2) | Same |
| Pickup 3 | Partner row | Red-wall FLOWER pull |
| V4 | Audience CELL from AW (off the audience wall, where spill balls collect) | Same |
| Pickup 4 | Red-wall FLOWER pull | GARDEN wall sweep |
| V5 | Audience CELL from A2 (the GARDEN side of the red-wall FLOWER) (TIP 3) | Same |
| End | PARK at the LOADING ZONE's audience-end spot (Plow) | Same |

### 2.1 Nodes

- **GL, the FLOWER pre-docks and docks, A2, and the park spots** are the existing `FieldPoints` nodes (AUTONOMY.md
  6.1 item 8 and 12.1). V2 uses the rear FLOWER's pre-dock, which is also where the pull starts; a stand closer to
  the dock would save about 0.1 s.
- **AW** is new: the robot's side stays one POLLEN row plus a 3 in gap [TUNE] off the audience wall, so it never sits
  on the spill balls that collect there after TIP 1; it stands 25 deg [TUNE] off the audience CELL's outward axis on
  the red-wall side (inside the 30 deg team cone), and it faces the red wall, so the leg to the red-wall FLOWER needs
  no turn. It is built from the HIVE axis and aim point only.
- **V5 "beside the red-wall FLOWER"** is A2. No spot right beside that FLOWER sees the audience CELL: its dock pose is
  past the turret's 70 deg limit (AUTONOMY.md 6.1 item 8), so the record shape's GARDEN-side spot is used.

## 3. The G409 fall keep-out

G409 bans catching or deflecting the balls that fall from a tipping CELL. The planner's own keep-out
(`AUTO-PLANNER.md` 5.2) is modeled as written:

- **Shape:** a circle of 40 in reach plus 6 in margin (StarterBot values [VERIFY]) about the floor point under the
  tipping CELL's aim point. The circle reaches across the pivot plane, so the rear CELL's keep-out also covers a strip
  on the audience side of the HIVE.
- **Window:** from the tip start (the tipping ball lands) for 1.0 s [VERIFY: film a first tip].
- **The footprint is the robot's real square**, not a circle of its half-width: a corner counts.
- **Keep-out on:** a drive leg, a lane sweep, a FLOWER pull, or the on-the-move lane that would put the footprint
  inside the circle at any point while it overlaps the window waits where the robot stands until the window ends. A
  robot standing where it just shot may stay. The sim knows the window from the tipping ball's release (a planned
  TIP); on the robot the TIP is seen only from the mid-tip detection, a tag latency after the ball lands (section 6).
- **The referee** counts one G409 per window when the robot moves (more than 2 cm or 5 deg) while its footprint is
  inside the keep-out, with the keep-out on or off. The pose when the window opens is the reference.

**What this changes in the routes:** the record start is close enough to the HIVE that the footprint's field-side
corner is inside TIP 1's keep-out, so the move after V1 waits about 1 s whether it is the GARDEN sweep or the drive to
the partner row. Backing out of the rear FLOWER's dock after TIP 2 waits about 1.4 s in every route, and so does the
park leg after a TIP 3 volley from A2. Each route that tips 3 times waits about 3.9 s in all.

## 4. Results

`RouteOrderBenchmarkTest`: task-level AUTO sim, RED, the record start, partner preset P6, 20 seeds per row (the same
seeds in every row), alliance AUTO points (the partner's LEAVE and PARK included). "Oracle" is every shot hitting a
good spot and every pickup taking its balls. Times are AUTO seconds. The timing model is `AUTO-LANE-A.md` 8's; the
planner believes the truth (no model mismatch).

**FLOWER pull 2.5 s (the shovel v2 target):**

| Route | Keep-out | Points at 0.85 / 0.95 / oracle | 3 TIPs at 0.95 / oracle | Park mean / latest, oracle (s) | Waits, oracle (s) |
|---|---|---|---|---|---|
| Record shape | off | 55.0 / 57.0 / 76.0 | 0.10 / 1.00 | 25.4 / 26.0 | 0 (3 G409 per run) |
| G > FR > PR > FW | off | 57.0 / 59.0 / 76.0 | 0.15 / 1.00 | 25.1 / 25.6 | 0 (3 G409 per run) |
| PR > FR > FW > G | off | 55.0 / 58.0 / 76.0 | 0.10 / 1.00 | 24.8 / 25.2 | 0 (3 G409 per run) |
| Mode 1 | off | 56.0 / 67.0 / 76.0 | 0.55 / 1.00 | 26.9 / 27.5 | 0 (3 G409 per run) |
| Record shape | **on** | 55.0 / 57.0 / **72.0** | 0.10 / **0.80** | 29.2 / 29.7 | 3.9 |
| G > FR > PR > FW | **on** | 56.0 / 59.0 / **76.0** | 0.15 / **1.00** | 29.0 / 29.4 | 3.9 |
| PR > FR > FW > G | **on** | 54.0 / 58.0 / **76.0** | 0.10 / **1.00** | 28.6 / 29.0 | 3.9 |
| Mode 1 | **on** | 55.0 / 62.0 / **72.0** | 0.30 / **0.80** | 28.3 / 29.4 | 4.6 |

**FLOWER pull 3.1 s (today's estimate):**

| Route | Keep-out | Points at 0.85 / 0.95 / oracle | 3 TIPs, oracle | Park latest, oracle (s) |
|---|---|---|---|---|
| Record shape | off / on | 55.0 / 57.0 / 76.0 and 55.0 / 55.0 / 56.0 | 1.00 / 0.00 | 27.2 / 26.0 |
| G > FR > PR > FW | off / on | 56.0 / 59.0 / 76.0 and 55.0 / 56.0 / 57.0 | 1.00 / 0.05 | 26.8 / 29.3 |
| PR > FR > FW > G | off / on | 54.0 / 58.0 / 76.0 and 53.0 / 54.0 / 58.0 | 1.00 / 0.10 | 26.4 / 29.7 |
| Mode 1 | off / on | 54.0 / 66.0 / 76.0 and 54.0 / 56.0 / 56.0 | 1.00 / 0.00 | 28.1 / 28.2 |

Every run in both tables: no G402, G407, or G417; no unparked seed; with the keep-out on, no G409 (the waits make
every route legal, Mode 1 included).

**What the numbers say:**

1. **Driving through the keep-out is what every route does today.** With it off, every TIP's fall window is driven
   through (3 G409 per oracle run in every route, as the record robot did). Honoring it costs about 3.9 s per 3-TIP
   AUTO.
2. **With the keep-out on and the 2.5 s pull, both re-orders keep 3 TIPs on every oracle seed; the record shape does
   not** (its park guard cuts the last volley in 4 of 20 seeds, 72 points). Both re-orders park by 29.4 s at worst.
3. **The two re-orders tie within half a second in this sim; the user's order parks about 0.4 s earlier** (28.6 against
   29.0 s mean, oracle). The route study ranked the GARDEN-first order ahead because its GARDEN sweep runs during
   TIP 1's fall. With the real square footprint the sweep start is inside that keep-out too, so both orders wait out
   TIP 1, and the difference is gone. A measured, smaller fall zone would bring the study's ranking back.
4. **The 2.5 s pull is required.** At 3.1 s with the keep-out honored, no stop-and-shoot route keeps 3 TIPs (5 to 10 %
   of oracle seeds at best).
5. **Mode 1 still wins at real hit rates** (62 against 57 to 59 at 0.95 with the keep-out on), but it loses 4 to 5
   points to the keep-out because the planner does not plan the waits (section 6). It still parks by 29.4 s.
6. **Order buys time, not points:** at 0.85 every route scores 53 to 57; hit rate stays the lever.

## 5. Director fix: the mid-tip reflex

Mode 2 sends a SHOOT step to the nearest spot of the actual up CELL when the step's spot is for the other CELL. While a
TIP was under way the reflex used the old up side, so a pickup that ended inside a TIP's swing sent the robot back to
a spot for the CELL that was tipping, where the fire gate refused every ball; the re-orders lost a whole volley to it.
The reflex now uses the CELL that is up once the TIP completes (`AutoDirector.upAfterTip`, the same view as
`PlanNode`), and a fire-all step keeps its count when it is retargeted. Mode 1 does not use the reflex and is unchanged
(`RecordRouteBenchmarkTest`: identical Mode 1 numbers); the record shape's means move by up to 0.4 points.

## 6. Open items

- **The planner does not plan the fall waits.** `TimingModel` and `TaskScorer` should add the wait to a leg that
  starts inside a planned TIP's window and crosses `SpillFallZone`; until then Mode 1 under-plans by about 1.4 s per
  TIP when the keep-out is honored.
- **The robot holds legs (review fix), late by the tag latency.** `AutoDriveStep` holds still with BRAKE for
  `SpillFallZone.FALL_S` after the world's `midTip` rises when the footprint is in the tipping CELL's keep-out (the CELL
  up before the TIP) or would enter it within 0.4 s; a running dock is left alone (`AutoDriveFallHoldTest`). The
  robot sees a TIP only a tag latency after the ball lands, so its window starts and ends that much later than the
  sim's; a hold from every release that could tip the CELL is still open. The section 4 rows with the keep-out on are
  the task-level sim's waits, not this hold. G409 itself is a verbal warning (a yellow card if strategic), so the
  points columns carry no penalty either way.
- **AW joins the planner's menu** (`PLANNER_SPOTS`) only after a benchmark shows a gain.
- **[VERIFY] the keep-out:** the 40 in reach, the 6 in margin, and the 1.0 s window are StarterBot placeholders. Film a
  first tip; a smaller measured zone shortens every wait.
- **Integrator:** the `AUTONOMY-BENCHMARK.md` AUTO section can take section 4's rows; its AUTO table (the record
  shape in `AutonomyBenchmarkTest`) moves by up to 0.4 points with the reflex fix and should be regenerated.
