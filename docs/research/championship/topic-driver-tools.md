# Topic: driver and pit tools (dashboards, alerts, pre-match checks, lights, rumble, and log review)

Research for Queen Bee (FTC 2026-27, BIOBUZZ) and for generic Kinetic features. Written 2026-12-11.

**Method.** I read the code on github.com through raw file and page fetches only: nothing was cloned, built, or run. I
also used the five source notes in this folder (`source-1678.md`, `source-254.md`, `source-2910.md`,
`source-4414-site.md`, `source-4414-falcon.md`, `source-peers.md`) and did not repeat what they or the Queen Bee design
notes already say; where an item is already covered, this note points to it. Code is described in my own words; no
quote is longer than 15 words. Marks: **[UNVERIFIED]** could not confirm; **[VERIFY]** check on the robot or in the
current SDK; **[TUNE]** / **[MEASURE]** a number to set from data; **[est]** my estimate.

**What already exists in Queen Bee's design (so this note adds, not repeats):** the INIT report with FATAL, WARNING, and
PLACEHOLDER levels and named fixes (`ARCHITECTURE.md` 7.1); runtime faults and degraded modes (7.2); `Alerts` (named,
leveled, edge-triggered) and `Kinetic.notify` on edges (`KINETIC-PLAN.md`); one `Ready` line (`notes-user-frc.md`
3.4); `DsScreen` at 5 Hz; `Leds` "priority signals" on one goBILDA RGB light on Control Hub servo port 5 (`ARCHITECTURE.md`
5.3 and 6.2); Robot Check and `PRE-MATCH.md` as one Test Day script; the WPILOG input log with replay (section 15);
`Shot/Permit` and `Shot/Reasons` topics; competition mode under R704. **Not designed yet:** a rumble vocabulary, the
light's color table, a pre-match "placed at the start pose" check, a resting-battery check, speech, an AUTO summary, and
the post-match review routine. This note fills those.

---

## 0. The short version

1. **The big FTC difference.** FRC drivers see a laptop dashboard (Elastic) during matches. FTC rule R704 allows only
   the Driver Station app during a match, so Queen Bee's in-match channels are: Driver Station text, Driver Station
   speech (`telemetry.speak`), gamepad rumble, the gamepad's own light bar (PS4/PS5-style pads), and the robot light.
   Kinetic is a practice and pit tool. Every in-match signal must work without a laptop (section 1).
2. **Lights: copy 6328's single priority chain**, not 1678's segment-collision system or 254's command-scheduled
   lights. One pure function maps robot state to one color and one blink rate per loop. Keep every blink at 5 Hz or
   slower: R202 says faster flashing invites scrutiny, and 1678's and 6328's fast strobes (5.6 to 10 Hz) would not pass
   that line (section 5).
3. **Rumble: borrow the three best patterns.** 1678's "you asked, it did not arrive in 0.7 s" rumble; 254's "you are
   holding intake but already full" rumble (maps to the G407 four-ball limit); 6328's 5-4-3-2-1 countdown blips before
   a timed event (maps to the 1:00 NECTAR unlock and the end of the match). Use one arbiter, because the FTC SDK replaces
   any running rumble with the newest one (section 6).
4. **Alerts: use WPILib's persistent-alert rules** (set every loop, sorted by level then recency), as 6328 does, and
   not 1678's pop-ups, which vanish and were sent four at a time. On FTC, mirror the top two alerts into fixed Driver
   Station lines and speak only FATAL edges (section 3).
5. **Pre-match: copy 254's disabled-mode loop** in INIT: a "placed at the start pose" check from the Limelight's
   MegaTag1 fix against the chosen plan's start, a "plan unchanged for N seconds" timer, and log sync. Add a
   **resting-battery check**: INIT is motionless by rule, so the hub's battery reading there is close to the resting
   voltage (section 4).
6. **Show the alliance on the light while in INIT** (6328 shows the alliance color while disabled). On FTC the alliance
   is picked by the drive team in INIT, so the light confirms the pick from across the field (section 5).
7. **Pit battery health:** a Robot Check step estimates each battery's internal resistance, R = drop in volts divided
   by rise in current, from `LynxModule.getCurrent` and `getInputVoltage` (section 4.4).
8. **Post-match:** an AUTO summary on the Driver Station during the 8 s transition, a log name that a pit person can
   map to a match, a sync of the log file at the end of AUTO and at STOP (254 syncs every 10 s), and a three-minute
   review routine (section 9).
9. **Dashboards:** Kinetic already covers what Elastic and AdvantageScope do for these teams in practice. Queen Bee's
   WPILOG also opens in AdvantageScope, which adds a video-sync tab and phase-aware statistics (section 8).
10. **Ten generic Kinetic features** (section 12), the most useful being a signals helper (lights and rumble with a
    priority arbiter and a 5 Hz guard), a pre-match "placed at start" arrow, a battery book, and a match report built
    from the on-robot log.

---

## 1. Which channels reach the driver during a match

| Channel | FRC equivalent in the code read | Allowed in an FTC match? | How much it can say | Cost on the hub |
|---|---|---|---|---|
| Driver Station text (`telemetry`) | Elastic tabs (1678, 254, 6328), Shuffleboard (2910) | Yes, the only screen (R704) | About 8 to 10 short lines [est], read at a glance | Queen Bee already sends it at 5 Hz with one reused `StringBuilder` |
| Driver Station speech (`telemetry.speak`) | none in the repos read | Yes: it is the Driver Station app speaking, not the robot [VERIFY the volume is fine with the head referee] | One short phrase per event | One string, on events only |
| Gamepad rumble (`Gamepad.rumble`, `rumbleBlips`, `runRumbleEffect`) | `setRumble` in 1678, 254, 6328 | Yes | Feel only: a few distinct patterns | Sent through the Driver Station link; one call per event |
| Gamepad light bar (`setLedColor`, `runLedEffect`) | none | Yes, on pads that have a light bar [VERIFY which pads the team uses] | One color the driver sees at the edge of vision | One call per change |
| Robot light (goBILDA RGB indicator on servo port 5) | CANdle strips (1678, 254), addressable strip (6328) | Yes; flashing faster than 5 Hz invites scrutiny (R202) | One color at a time, a blink rate | One servo write per change |
| Control Hub status LED (`LynxModule.setConstant`, `pushPattern`) | none | Possible, but field staff read the hub's state from it (R606) | Not recommended in matches | One hub command per change |
| Laptop dashboard (Kinetic, Elastic, AdvantageScope) | Elastic, AdvantageScope | **No** (laptops off the network, R704) | Everything | Competition mode makes Kinetic nearly free |

Sources: the FTC SDK Javadoc for `Gamepad` (rumble and light-bar methods), `Telemetry` (`speak`), and `LynxModule`
(`setConstant`, `pushPattern`, `getInputVoltage`, `getCurrent`) at RobotCore/Hardware 10.1.1 [S20, S21, S22]
[VERIFY the method names against the SDK version in the team repo]; R202, R606, and R704 as summarized in
`research/12-rules-checklist.md`; the goBILDA light's 500 to 2500 microsecond PWM range [S23].

**FTC detail for the robot light.** The SDK's default servo pulse range is narrower than 500 to 2500 microseconds
[VERIFY: the SDK default], so the light's full color range may need the port's PWM range widened through
`ServoImplEx.setPwmRange`. The color-per-position table is on goBILDA's documentation, not in the product page text
[VERIFY the table before choosing colors].

---

## 2. What each team does, side by side

| Team (repo, license) | In-match driver display | Alerts and pop-ups | Pre-match checks | Lights | Rumble | Logs and review |
|---|---|---|---|---|---|---|
| **1678** (no license; ideas only) | Elastic; SmartDashboard keys | Elastic notifications for battery; a last-loop error string | Passive zero clamp every 1 s; start-pose reset button; "Coast After Auto" toggle; battery checker (switched off) | CANdle with 3 segments; vision freshness, pose stable, IMU lost, shot allowed or not, intaking | Intake not deployed within 0.7 s; climb refused when too far | WPILib DataLog to a USB stick; commands logged at start and end; no replay |
| **254** (MIT) | Elastic "Teleoperated" tab: battery, match time, choosers, score order, field, distance from start pose, beam breaks; a CAN status tab | Dashboard booleans per motor (connected or not) | Rebuild auto on change; warm up pathfinder; "near start pose" (0.25 m, 8 deg); "time since auto not valid"; log sync every 10 s | Mode colors; staging level as how much of the strip is lit; low-time blink; off while disabled | "Already holding a piece" while the intake button is held | AdvantageKit with replay; git metadata; a shell script that pulls the newest 4 logs |
| **2910** (MIT) | Shuffleboard "Operator Dashboard" with RPM trim sliders | A sticky "debug logging was on" box | Auto pre-built while disabled; "Is Robot Homed" light | **None in the public code** | **None in the public code** | AdvantageKit; git metadata plus a robot-identity tag; CANivore health |
| **6328** (MIT; peer, read for this topic) | Elastic "Pre-Match" and "Teleoperated" tabs; per-gate booleans (flywheel, hood, drive, pitch and roll) | WPILib `Alert`s shown in an Alerts widget on both tabs | Controllers connected; non-default AprilTag layout; auto questions; "auto winner not set" | Priority chain on 40 LEDs: e-stop, coast, low battery, alliance wave, auto, missing data, shift ending, in tolerance | Countdown blips before a shift ends; both pads when game data is missing; operator buzz when a hub shot reaches tolerance (its comment says wrong-time launch; the code does not check hub state); characterization pass or fail | AdvantageKit with replay; compressed WPILOG; live data only when not on the field |
| **4414** (2026 code not public) | Not public | Not public | Not public | Not public | Not public | TideLog (pulls logs, streams live, browser AdvantageScope Lite), TidePower energy reports (`source-4414-site.md` 7, `source-4414-falcon.md` 5) |

Each row is detailed with file links in sections 3 to 9. 1678's other driver touches are in `source-1678.md` 7 and
9; 254's in `source-254.md` 7.3 and 9; 2910's in `source-2910.md` 5 and 7.3.

---

## 3. Alerts and pop-ups

### 3.1 What the teams do

- **6328: persistent alerts.** Robot code creates each `Alert` once and sets it true or false every loop: primary
  and secondary controllers disconnected (warning), override box disconnected (info), "auto winner not set" (error),
  and a non-default AprilTag layout (info, with the layout's name in the text) [S1 L125-L133, L1201-L1213]. The energy
  code adds "battery is low", "brownout detected", and "breaker damage is high", each with a 0.5 s debounce [S5]. An
  Alerts widget sits on both Elastic tabs [S6].
- **WPILib's rules for alerts** [S30]: three levels (error, warning, info); the dashboard lists active alerts by level,
  then by how recently each turned on; code should call `set` every loop and let the built-in change check decide
  when an alert turned on. That is what makes the list order meaningful.
- **1678: Elastic pop-ups.** The battery checker sends a warning pop-up and an emergency pop-up that never closes by
  itself ("CHANGE BATTERY NOW"), switches the dashboard to a "Battery Warning" tab, and flips a dashboard boolean on
  and off to make it flicker [S10 L20-L52, S11 L78-L120]. The warning pop-up is sent four times in a row each time
  [S11 L101]. In `Robot.java` the checker's `disable()` call toggles it to off at startup, so none of this runs
  [S12 L123; S13 L205-L208]; `source-1678.md` 9 found the same.
- **2910: a sticky reminder.** Turning on the debug-logging switch (labeled with a loop-overrun warning) adds a box that
  says to restart the code and dashboard to clear it [S40 L61-L78]. It cannot be forgotten.
- **254: per-device "connected" booleans.** Each motor's supply-voltage signal is refreshed once per loop; a device
  counts as connected if that signal came back OK [S50]. A dashboard tab shows one box per device [S51].

### 3.2 The math

- **Debounce** (WPILib `Debouncer`, used by 1678 and 6328): a rising debounce of T seconds reports true only after the
  raw condition has been true for T seconds without a break. 1678 uses 5 s below 12.3 V for "warning" and 2 s below
  12.0 V for "emergency" [S10 L20-L26]. These are FRC lead-acid numbers; do not copy them to an FTC NiMH pack.
- **Order:** sort active alerts by (level, then newest activation first). With change detection, an alert that stays
  true keeps its place; one that flickers moves to the top each time, which is itself a hint that it is flickering.
- **1678's flicker rate** (an urgency curve worth knowing even though it is off): the time between flickers is
  `clamp( 40 * (V_min - V) * 1 / (1 + e^t), 0.5 s, 5 s )`, where t is seconds spent below the threshold [S11 L89-L93].
  The factor `1 / (1 + e^t)` is one minus the logistic curve: 0.5 at t = 0, 0.12 at t = 2 s. Example: 0.2 V under the
  limit flickers every 4.0 s at first, about every 0.95 s after 2 s, and hits the 0.5 s floor soon after. So the
  signal gets more urgent with both depth and time.

### 3.3 FTC mapping for Queen Bee

- Keep `Alerts` as designed; make sure `set(condition)` is called every loop and that the list sorts by level, then
  recency. Log each edge with its loop index (already planned).
- **Driver Station:** reserve two fixed lines for the top two alerts, as short codes plus a fix ("EH LOST: check
  RS-485"). Never scroll; a driver cannot read a scrolling list mid-match.
- **Speech:** speak only FATAL edges and three WARNING edges (`EH_LOST`, `LOW_BATTERY`, `TURRET_ZERO_INVALID`), at most
  once per alert per match, with a 10 s gap between any two phrases [TUNE]. Short words: "Expansion hub lost".
- **Sticky practice warnings** (2910): a true `DISABLE_` flag, verbose logging, or any live-tuning difference shows a
  sticky WARNING at INIT that stays until the OpMode restarts. Queen Bee already shows `DISABLE_` flags in red at INIT;
  extend the same rule to verbose logging.
- **No pop-up spam.** Kinetic notifications only on edges, once per edge (already `Kinetic.notify` on edges).

---

## 4. Pre-match checks

### 4.1 What the teams do

- **254, disabled-mode loop** (about once a second while disabled) [S52 L210-L240]:
  - rebuilds the auto when any chooser or the alliance changes, and warms up the pathfinder from the robot's actual
    pose (`source-254.md` 7.3);
  - publishes **"Near Auto Starting Pose"**: true when the robot is within 0.25 m and 8 deg of the selected auto's
    start [S53 L456-L471]; Elastic also shows the raw distance [S51];
  - publishes **"Time Since Auto Command Not Valid"**: the seconds since the auto last became valid, reset to 0 while
    it is invalid [S52 L222-L230], so the drive team can see the selection has been stable;
  - after the robot has been enabled once, runs the operating system's `sync` every 10 s on a background thread so a
    power cut does not lose the log tail [S52 L213-L216, S54].
- **6328 "Pre-Match" Elastic tab** [S6]: the Alerts list, a recording switch, the auto routine and up to six auto
  questions (each a question text plus a chooser), an AprilTag layout chooser, a start-delay slider, a flywheel speed
  offset, and a "Restart Code" button. Controllers-connected and layout alerts are part of it [S1 L1201-L1213].
- **2910:** builds the selected auto in `disabledPeriodic` every loop, and shows an "Is Robot Homed" light
  [S40 L145, L190-L193] (`source-2910.md` 7.3).
- **1678:** a driver button (allowed while disabled) sets the pose to the selected auto's start; every 50 loops (1 s)
  encoders past a hard stop snap to it; a "Coast After Auto" toggle [S12 L86, L183-L221] (`source-1678.md` 7 and 8).

### 4.2 FTC mapping: what Queen Bee's INIT should add

Queen Bee's INIT already loads config, runs a quick Robot Check, confirms the turret zero, takes alliance and start
spot and pre-match questions, starts the Limelight, warms the path cache, and shows the plan preview
(`notes-practice-autos.md` 6.2). Add these, all motionless and all shown on the Driver Station:

| Check | How | Pass rule | Source idea |
|---|---|---|---|
| `PLACED` | Limelight MegaTag1 fix (full solve, heading included) compared with the chosen plan's start pose | Within 1.0 in and 2 deg [TUNE; FTC tiles allow tighter than 254's 0.25 m] for 1 s; else the Driver Station line says which way to move ("move 2.3 in toward the wall") | 254 near-start check |
| `PLAN_STABLE` | Seconds since the plan last changed | At least 3 s [TUNE]; the plan preview line shows the count | 254 time-since-valid |
| `BATTERY_REST` | Hub `getInputVoltage` averaged over 2 s in INIT (nothing moves, so this is close to resting voltage) | At least the measured "fresh pack" floor [MEASURE: log each team battery at rest after charging and after one match] | 1678 battery checker, done honestly |
| `PADS` | Both gamepads have sent input since INIT [VERIFY the SDK's way to tell an assigned pad] | Driver pad assigned; operator pad if the mode needs it | 6328 controller alerts |
| `ALLIANCE` | Alliance picked and shown on the robot light (section 5) | Picked | 6328 alliance color while disabled |
| `ZERO_CLAMP` | Every 1 s in INIT, an encoder past its hard stop snaps to the stop and logs `ZERO_CLAMPED` | Never more than a few counts [TUNE] | 1678 passive clamp (`source-1678.md` borrow 10) |
| `LOG_OPEN` | The match log file is open and the last sync succeeded | Yes | 254 sync |

The `Ready` line becomes true only when all rows pass; the light turns to the alliance color then (section 5).

### 4.3 The math for `PLACED`

With the plan's start pose (x0, y0, h0) and the camera's pose (x, y, h), the position error is
`d = sqrt((x - x0)^2 + (y - y0)^2)` and the heading error is the wrapped difference `dh = atan2(sin(h - h0), cos(h -
h0))`. 254 takes the heading difference by rotating one rotation by the other's inverse [S53 L462-L467], which is the
same thing. For the move hint, turn the error into the robot's frame: `forward = cos(h) dx + sin(h) dy`, `left = -sin(h)
dx + cos(h) dy`, and print the larger one ("move 2.3 in left"). Average 5 to 10 frames first; one MegaTag1 frame can
jump by more than the pass band [est].

### 4.4 Battery health in the pit (FTC form of 6328's battery model)

6328 models the battery as an open-circuit voltage behind a resistance (`source-peers.md` 3). In the pit, a simpler
version tells which packs are tired:

- Read `V_rest` and `I_rest` (sum of `LynxModule.getCurrent` on both hubs) with nothing moving.
- Run a fixed load for 2 s (flywheel to its full target and the drive wheels off the ground at a fixed power [TUNE]),
  read `V_load` and `I_load` near the end.
- `R = (V_rest - V_load) / (I_load - I_rest)`.
- Predicted voltage at a peak current `I_pk`: `V_pk = V_rest - I_pk * R`.

Example with round made-up numbers: 13.1 V at 0.5 A at rest and 12.2 V at 9 A under load give R = 0.9 / 8.5 = 0.11 ohm;
at a 20 A peak the hub would see about 13.1 - 2.2 = 10.9 V, which is under Queen Bee's 11.5 V warning line
(`ARCHITECTURE.md` 7.2) [est]. Track R per battery across an event; a pack whose R climbs is retired from matches.
`getCurrent` is a hub command outside the bulk read, so this runs only in Robot Check, which matches the existing rule
"current reads only in Robot Check" (`ARCHITECTURE.md` 5.3).

---

## 5. Light status codes

### 5.1 What the teams do

- **6328: one priority chain** [S2 L79-L150]. Each loop the code starts from "off" and walks a fixed if-else ladder:
  e-stopped (red, latched for the rest of the run) beats disabled; while disabled: mechanism in coast (white), then low
  battery (strobe), then the alliance color as a slow wave once the field reports it, or team colors if it has not;
  in auto: a fast gold and blue wave; in teleop: "auto winner not set" (fast white and red strobe), then "shift ends in
  5 s" (alliance and white wave), then "in launch tolerance" (green and white wave). The first true rung wins.
  Note: the low-battery flag is never set in the two files I read that set the other flags [UNVERIFIED elsewhere].
- **6328's pattern math** [S2 L181-L235; S3]:
  - Strobe: color 1 shows when `frac(t / T) > 0.5`, so the flash rate is 1/T; with T = 0.1 s that is **10 Hz**.
  - Breath: `ratio = (sin(2 pi t / T) + 1) / 2`, and the color is the straight blend `c1 (1 - ratio) + c2 ratio`.
  - Wave: the same blend per LED, with phase stepping 2 pi per cycle length along the strip and moving one full cycle
    per duration; the sine is raised to the power 0.4 to flatten the crests, so most of the strip shows a solid color
    with quick changes between.
- **1678: wanted states with collisions** [S14 L22-L56; S15 L45-L95; S16 L24-L46]. Each loop, code adds the states it
  wants; each state covers an LED interval; if two intervals overlap, by default the newer state replaces the older
  one, and a state marked "incoming cancel" keeps its place (used for the battery states). Codes: vision fixed within
  0.5 s and pose stable (lime, side strips), vision fixed but not yet stable (aqua and green flashing), no recent vision
  (red and purple flashing), IMU disconnected (all red), trigger held with the shot allowed (yellow and blue) or not
  (off and red), intaking (orange and yellow). A dynamic state blinks faster as the count of agreeing fixes nears the
  "stable" threshold: the period is `min(1 s, fixes still needed)` seconds, so it reaches a steady color when stable.
  Flash states hold each color for the given interval [S17 L24-L36], so 80 to 90 ms per color is **about 5.6 to
  6.3 Hz**.
- **254: lights as a mode and level display** [S55; S56 L1078-L1222; S57]. White for coral mode, green for algae,
  cyan for manual; the selected scoring level is shown by how many LEDs are lit (12 of 18 for one level, 15 of 18 for
  the next); climb deployed is purple; climber latched is blue; lights are off while disabled. **Low-time warning:**
  in a field-connected teleop, between 25 s and 15 s of match time left, the lights blink purple against the mode color
  for 0.3 s of each second (on when `t - floor(t) > 0.7`) [S56 L1088-L1101]; the blink helper itself alternates every
  0.25 s, which is **2 Hz** [S57 L152-L162]. A battery-color command exists (12.3 V threshold) but nothing calls it
  [S57 L76-L87; S58].
- **2910:** no lights in the public code (no LED subsystem in the source tree) [S41].

### 5.2 How the three ways compare

| Approach | Good | Bad | Fit for one FTC light |
|---|---|---|---|
| 6328 priority chain, recomputed each loop | One place shows every rule and its order; no stale state; easy to unit-test as a pure function | Long chains get hard to read | **Best**: one light, one function |
| 1678 interval states with collision rules | Many segments can show different things at once | Order of `add` calls decides the winner, which is easy to break; states are rebuilt each loop anyway | Overkill for one light |
| 254 lights as scheduled commands | Reuses the command framework | Lights can get stuck on an old command; interrupt rules are spread over 140 lines | Does not fit Queen Bee's polled state design |

### 5.3 Queen Bee's light table (one goBILDA light, all blinks at 2 Hz or slower)

Rules: one pure `Signals.light(RobotState)` returns (color, blink period) each loop; `LedIO` writes only on change
(already planned: at most 5 Hz); every blink at 1 or 2 Hz, so well under R202's 5 Hz line; no more than six codes so the
drive team can learn them; the booklet's controls page prints the table from the same code table.

| Rank | Condition | Light | Why |
|---|---|---|---|
| 1 | FATAL (drive-only safe mode) | Red, solid | Already in `ARCHITECTURE.md` 7.1 |
| 2 | `EH_LOST` or another subsystem fault in a match | Red and amber, alternating at 1 Hz | Already in 7.2 |
| 3 | Turret zero INVALID | Amber, solid | Already in 7.2 |
| 4 | INIT and `Ready` false | White, 1 Hz blink | "Not ready" from across the field |
| 5 | INIT and `Ready` true | **Alliance color, solid** | Confirms the alliance pick (6328 idea) |
| 6 | Pose LOST or UNCERTAIN (`LOCALIZATION.md` 7) | Amber, 1 Hz blink | Matches "amber pattern" there |
| 7 | Timed cue: 5 s before the 1:00 unlock and the last 10 s [TUNE] | Violet, 2 Hz blink | 254 low-time and 6328 shift-ending ideas |
| 8 | AUTO_SCORE armed, ball held, fire gate passing | Green, solid | 1678 "allowed to shoot", 6328 "in tolerance" |
| 9 | Ball held, gate not passing | Yellow, solid | The driver knows a ball is aboard and why the robot waits (the reason is on the Driver Station) |
| 10 | Nothing else | Off | Saves attention for real signals |

Also: a **sync flash** for slow-motion video (already planned in `notes-practice-shooting.md`) runs only in a practice
OpMode, never in matches. Do **not** take over the Control Hub's own LED in matches: field staff use it to read the
hub's state (R606).

---

## 6. Controller rumble

### 6.1 What the teams do

- **1678** [S18 L225-L235, L366-L384]: while the intake trigger is held, if the intake has not reached its deployed
  angle (within 3 deg) after 0.7 s, the driver pad rumbles at full strength until it does or the trigger is released.
  A climb request more than 3.5 m from the climb spot is refused with a 1 s rumble (`source-1678.md` 7).
- **254** [S56 L747-L757, L976-L998]: rumble for as long as the driver holds an intake button while the robot already
  has that piece, or holds the algae intake while carrying coral. The message is "let go, you are full".
- **6328** [S1 L683-L692, L922-L935, L1018-L1064]:
  - **Countdown:** for k = 5, 4, 3, 2, 1, when fewer than k seconds remain in the current hub shift, a 0.25 s
    right-motor blip. Five evenly spaced blips the driver can count without looking.
  - **Missing data:** in teleop, if the field's game data is still empty after 1 s and no override is set, both pads
    rumble continuously, an error alert shows, and the lights strobe, until it is fixed.
  - **"In tolerance" buzz (commented as a wrong-time warning):** a 0.5 s buzz on the operator pad. The comment says it
    warns about launching in an inactive hub period, but the trigger is only "launch bumper held, not passing, and
    in tolerance"; it never tests hub state, so as written it fires on every hub shot that reaches tolerance (a
    likely 6328 bug or leftover) [ANALYSIS]. Queen Bee should keep the idea but put the rule check into the trigger
    condition explicitly (`topic-auto-scoring.md` 2.3 item 5).
  - **Test result:** after a flywheel characterization, a 0.5 s buzz only if the fitted kS or kV is out of tolerance.
- **2910:** no rumble in the public code [S42].

### 6.2 FTC rules of the road

- The SDK offers `rumble(ms)`, `rumble(left, right, ms)`, `rumbleBlips(n)`, `runRumbleEffect(effect)` (a list of
  steps), `stopRumble()`, and `isRumbling()`; each new call **displaces** whatever is running [S20]. So two parts of
  the code that rumble on their own will cut each other off. One arbiter must own each pad.
- Rumble needs a pad with motors [VERIFY the team's pads]. Whether rumble plays during INIT is [VERIFY].
- Rumble is a lossy, low-bandwidth channel: use at most five patterns, each with a different "feel" (length, count,
  left versus right motor).

### 6.3 Queen Bee's rumble table

One `Signals.rumble(RobotState, events)` per pad, with a priority order, a 0.5 s minimum gap between new patterns, and
no repeat of the same pattern within 1 s [TUNE]:

| Rank | Event | Pad | Pattern | Source idea |
|---|---|---|---|---|
| 1 | New FATAL or `EH_LOST` | Both | `rumbleBlips(3)`, once | 6328 missing-data (both pads) |
| 2 | Intake held while 4 balls are controlled (G407) | Driver | Two short blips, repeated each second while held | 254 "already full" |
| 3 | Requested mechanism not at target 0.7 s after the request [TUNE] (intake down, lift up) | Driver | Continuous light rumble (0.4 power [TUNE]) until reached or released | 1678 |
| 4 | Countdown before 1:00 (NECTAR unlock, G410) and before the end | Driver | 0.25 s right-motor blip at 5, 4, 3, 2, 1 s | 6328 |
| 5 | AIM_ASSIST: fire held but gate closed for 0.3 s | Driver | One 0.15 s left-motor tap; the reason is on the Driver Station | Queen Bee idea (6328's buzz comment hints at a refusal cue; its code does not test the rule) |
| 6 | A request refused (park assist too far, mode change refused) | Driver | 1 s steady | 1678 climb refusal |
| 7 | INIT: mode picked after the 1 s hold | Driver | One blip [VERIFY rumble in INIT] | Confirmation |

AUTO_SCORE fires on its own, so it gets **no** per-shot rumble: a buzz on every shot would hide the rare ones that
matter.

---

## 7. The Driver Station screen and speech (FTC only)

No FRC repo has an equivalent, because FRC drivers have Elastic. Queen Bee's `DsScreen` is the in-match dashboard, so
lay it out like 254's and 6328's driver tabs [S51, S6]: the few values the driver acts on, nothing else.

| Line | Content (example) | From |
|---|---|---|
| 1 | Mode, balls held, fire permit or first refusal reason: `AUTO_SCORE  3/4  FIRE: TURRET_SETTLING` | `Shot/Permit` |
| 2 | Match phase and time to the next event: `TELEOP 1:12  unlock in 0:12` | Match clock |
| 3 | Pose state: `POSE OK  tag 0.4 s ago` | `LOCALIZATION.md` 7 |
| 4 to 5 | Top two alerts with fixes | `Alerts` |
| 6 | Battery under load (filtered) and loop p95 | Hub, `LoopTimer` |
| 7 | INIT only: `PLACED`, `PLAN_STABLE`, `BATTERY_REST`, `PADS` (section 4) | INIT checks |
| 8 | INIT only: build SHA, dirty flag, tuning differences | Existing |

Fixed line positions, short codes, and a width check in a unit test (the Driver Station phone screen is narrow
[VERIFY the character width]).

---

## 8. Dashboards: Elastic, AdvantageScope, FalconDashboard, Shuffleboard

| Tool | How the teams use it | What it does well | Kinetic or FTC equivalent |
|---|---|---|---|
| **Elastic** (MIT) [S31, S32] | 1678, 254, 6328 driver tabs | Robot-sent notifications with level, title, and display time; the robot can switch the visible tab; a layout file deployed with the code and downloaded from the robot | Kinetic layouts and `Kinetic.notify`; in matches the Driver Station replaces it |
| **AdvantageScope** (BSD-style) [S33, S34, S35] | Log review for 254, 2910, 6328; 254 ships a saved layout [S59] | Opens several logs aligned in time; downloads logs from the robot; Statistics over Enabled, Auto, or Teleop ranges; a Video tab synced to a match video | Kinetic recordings and logs; AdvantageScope can open Queen Bee's WPILOG directly |
| **FalconDashboard** (no license) | 4414's fork, 2021 | Reference versus actual path trail | `source-4414-falcon.md` B1 |
| **Shuffleboard** | 2910's operator tab: two RPM trim sliders from -10 to +50 percent, multiplier `1 + p/100` [S43] | Quick trims | Under R704 a laptop trim is practice only; the match trim must come from the gamepad (`source-2910.md` borrow 15) |

**FTC mapping.** Kinetic is the practice and pit dashboard; the Driver Station is the match dashboard. Make the
Kinetic practice layout mirror the Driver Station lines (same codes, same order), so the driver practices reading
exactly what they will see in a match. For AdvantageScope's phase statistics to work on Queen Bee logs, write
enabled, autonomous, and teleop flags in the log under the names AdvantageScope expects [VERIFY the key names].

---

## 9. Post-match log review

### 9.1 What the teams do

- **254:** a three-line shell script copies the newest 4 `.wpilog` files from the robot over SSH, packed into one
  archive [S60]; the log is synced to disk every 10 s while disabled after the first enable [S52 L213-L216].
- **6328:** logs are written compressed (`.wpilogxz`) and replay reads either kind [S4 L106-L130]; live data streams
  to the network only when the robot is **not** on the field (its `NoFMSNT4Publisher`) [S7]; the console prints how
  long auto took, or that it was cancelled [S4 L282-L292]; the energy estimate resets after 10 s disabled, as a
  stand-in for "the battery may have been swapped" [S4 L262-L270]; metadata includes git SHA, date, branch, build
  date, hostname, and platform [S4 L80-L105].
- **2910:** git metadata plus a robot-identity tag, so logs from a practice robot and the competition robot never mix
  [S40 L252-L260]; CANivore health (utilization, bus-off count, error counts) logged each loop [S40 L164-L173].
- **1678:** command start and end, loop timing per section, and garbage collection per loop (`source-1678.md` 9).
- **4414:** TideLog pulls logs automatically and shows them in a browser viewer; TidePower turns a log into energy per
  subsystem (`source-4414-site.md` 7).

### 9.2 FTC mapping for Queen Bee

Queen Bee already writes a WPILOG per OpMode run with build, config, and route hashes, and has replay (section 15).
Add:

1. **A name a pit person can map to a match.** FTC fields do not send a match number to the robot, so name files by
   date, time, OpMode, and a run counter (`20270214_1032_auto_017.wpilog`), and let the pit tag the match number when
   the file is pulled (Kinetic feature K6 below).
2. **Sync at the end of AUTO and at STOP** (Android `FileDescriptor.sync`, on `LogWriterThread`) [VERIFY on the Control
   Hub], plus every 10 s while in INIT, as 254 does. A robot power-cycled right after a match must not lose the end.
3. **A robot-identity tag** (2910): `QB-1` versus a test chassis, written into the header.
4. **AUTO summary on the TeleOp INIT screen** (FTC only): during the 8 s transition, the Driver Station shows what AUTO
   did: finished at 27.4 s, 6 balls fired, 1 path blocked, alerts raised. 6328 prints the auto time; FTC can put it
   in front of the driver.
5. **End-of-match summary record** in the log: shots fired, fire refusals by reason, jam count, min and filtered
   battery, loop p95 and max, alerts raised with first time, and the battery's label if the pit set one.
6. **A three-minute review routine** (pit, after each match): the driver says one thing that felt wrong; the pit pulls
   the log; open the match report (K5); check the alert timeline, refusal counts, and battery minimum; write one line in
   the match notes. Only the routine is new; the tools exist.

---

## 10. Ranking

Scored for Queen Bee on FTC hardware: value to the drive team in a match, cost on the hub, rule safety, and effort.

| Rank | Approach (team) | Value | Hub cost | Rules | Effort | Verdict |
|---|---|---|---|---|---|---|
| 1 | Persistent leveled alerts, set every loop, mirrored to fixed Driver Station lines (6328, WPILib) | High | Tiny | Safe | Small | Adopt (mostly designed) |
| 2 | INIT "placed at start" check with a move hint (254) | High: wrong placement ruins AUTO | Uses the existing MegaTag1 fix | Safe (no motion) | Small | Adopt |
| 3 | Priority-chain light, one pure function (6328) | High | One write per change | Keep blinks at or under 2 Hz (R202) | Small | Adopt |
| 4 | Rumble vocabulary with one arbiter (1678, 254, 6328) | High | One call per event | Safe | Small | Adopt |
| 5 | Resting-battery check in INIT, internal resistance in Robot Check (1678 idea, 6328 model) | Medium to high | INIT and pit only | Safe | Small | Adopt |
| 6 | AUTO summary in the transition, end-of-match summary record (6328 print, FTC form) | Medium | Tiny | Safe | Small | Adopt |
| 7 | Log sync and identity tags (254, 2910) | Medium | Background thread | Safe | Tiny | Adopt |
| 8 | Speech for FATAL edges (FTC only) | Medium | Tiny | [VERIFY with the head referee] | Tiny | Adopt with care |
| 9 | Plan-stable timer (254) | Low to medium | Tiny | Safe | Tiny | Adopt |
| 10 | Segment-collision lights (1678) | Low on one light | Low | Their fast flashes break the 5 Hz line | Medium | Skip |
| 11 | Pop-up notifications, sent several at a time (1678) | Low | n/a | Laptop only | n/a | Skip |
| 12 | Lights as scheduled commands (254) | Low | n/a | n/a | n/a | Skip |
| 13 | Code restart button that exits the program (6328) | n/a | n/a | The Driver Station already has "Restart Robot" | n/a | Skip on FTC |

---

## 11. Recommendations for Queen Bee (what to build, and where it lands)

| # | Item | Lands in | Priority |
|---|---|---|---|
| QB1 | `Signals` (pure): `light(state)`, `rumble(state, events)` per pad, `speech(alerts)`; each returns a small value object; one arbiter per channel with priority, minimum gap, and change-only output | `ARCHITECTURE.md` `subsystems/Leds` and `DsScreen`; new `SignalsTest` | A |
| QB2 | Light table of section 5.3; a test that no code blinks faster than 2 Hz and that each condition maps to exactly one rung | `Leds`, booklet | A |
| QB3 | Rumble table of section 6.3; a test with fake events that checks order, gaps, and the G407 rule | `Bindings`, `Signals` | A |
| QB4 | INIT checks `PLACED`, `PLAN_STABLE`, `BATTERY_REST`, `PADS`, `ZERO_CLAMP`, `LOG_OPEN` folded into `Ready` | `notes-practice-autos.md` 6.2, `PRE-MATCH.md` | A |
| QB5 | Driver Station line layout of section 7, with a width test | `DsScreen` | A |
| QB6 | Robot Check step "Battery health": R per battery, saved to the battery book | `ROBOT-CHECK.md` | B |
| QB7 | Speech on FATAL and three WARNING edges, once each, 10 s gap | `Alerts`, `DsScreen` | B |
| QB8 | AUTO summary on TeleOp INIT; end-of-match summary record | `InputLog`, `DsScreen` | B |
| QB9 | Log file naming, robot identity, sync at end of AUTO, STOP, and every 10 s in INIT | `LogWriterThread` | B |
| QB10 | Post-match review routine in the drive team booklet | `docs/booklet/` | C |

Constants to add, all [TUNE] or [MEASURE]: `PLACED_TOL_IN` 1.0, `PLACED_TOL_DEG` 2, `PLAN_STABLE_S` 3,
`BATTERY_REST_MIN_V` [MEASURE], `RUMBLE_MIN_GAP_S` 0.5, `RUMBLE_REPEAT_S` 1.0, `ARRIVE_DEADLINE_S` 0.7,
`COUNTDOWN_S` 5, `SPEECH_GAP_S` 10, `LIGHT_BLINK_HZ_MAX` 2.

---

## 12. Generic Kinetic features (any team, round numbers, no team names)

Already requested elsewhere, so not repeated here: readiness gates panel (F2), self-test framework (F5), build
provenance (F16), on-robot log in competition mode (G11), loop section timers (G19), override count (G25), and the
`source-1678.md` and `source-4414-*.md` Kinetic lists (fire-gate panel, pose-trusted light, battery pop-up and energy,
match phase, path trail, log auto-pull, agent-readable export). New ones:

| # | Feature | Use case | Notes |
|---|---|---|---|
| K1 | **Signals helper**: a priority arbiter for a robot light (servo-port light or LED driver) and for gamepad rumble and light-bar effects; change-only writes; a guard that refuses any blink faster than a set limit (default 5 Hz, the FTC scrutiny line) | Teams copy 10 Hz FRC strobes without knowing the FTC rule; two parts of the code cut off each other's rumble | Pure Java, works in competition mode |
| K2 | **Signals page**: shows the current light color and the last rumble on a gamepad drawing, and prints a legend from the team's table | Drive team learns the codes; the legend goes in the booklet | Ties to the Controllers page |
| K3 | **Alerts semantics**: leveled, persistent, set every loop, sorted by level then recency, with counts and first and last time; a helper that formats the top N into fixed Driver Station lines | Same alert text in the pit and on the field | [VERIFY what `Kinetic.status` and `notify` already do] |
| K4 | **"Placed at start" check**: compares the camera pose with the selected auto's start, draws an arrow on the field view, and gives a Driver Station hint string | Wrong placement is a common cause of a failed auto | Uses the existing auto start pose |
| K5 | **Match report** from an on-robot log: alerts timeline, refusal counts by reason, auto end time, loop p95, battery minimum, marks; Markdown export | Three-minute post-match review | Extends G11 |
| K6 | **Log inbox**: on connect, lists logs newer than the last pull, pulls them, lets the pit tag a match number, keeps originals | FTC robots do not know the match number | Like a pit log puller |
| K7 | **Battery book**: battery label, resting volts at INIT, internal resistance from a Test Day step, minimum volts per match, trend per pack | Retire tired packs with data | Uses hub voltage and current |
| K8 | **Video sync**: load a phone video and align it to a log by a light flash or a mark | Slow-motion shot review and match review | AdvantageScope's Video tab is the model |
| K9 | **Phase statistics**: histogram and summary of any number over AUTO, TELEOP, or the whole match | "Was the loop slower in TELEOP?" | AdvantageScope's Statistics tab is the model |
| K10 | **Driver Station layout helper**: fixed line slots, width-checked, built from the same topic list as the Kinetic layout | Drivers practice with what they see in matches | Driver Station text is the only in-match screen |

---

## 13. Weak spots in the code read (do not copy)

- 1678: the battery checker is switched off at startup by a toggle call [S12 L123]; its warning pop-up is sent four
  times per firing [S11 L101]; flash rates of about 5.6 to 6.3 Hz would exceed FTC's 5 Hz line [S15, S17].
- 6328: a 0.1 s strobe is 10 Hz [S3]; the LED low-battery flag is not set in the files read [S2; UNVERIFIED elsewhere];
  the restart button ends the program, which has no safe FTC equivalent [S4 L208-L228].
- 254: the battery light command is never called [S57 L76-L87]; lights are off while disabled, so no pre-match light
  information [S56 L1207-L1209]; the low-time cue only runs when the field is attached, so it cannot be practiced at
  home [S56 L1091].
- 2910: no light or rumble feedback at all; drivers depend on the screen.

---

## 14. Open items

1. [VERIFY] Gamepad rumble and light-bar calls, `telemetry.speak`, and `LynxModule.getCurrent` in the SDK version the
   team repo pins; whether rumble works during INIT.
2. [VERIFY] Which gamepads the team uses (rumble motors, light bar).
3. [VERIFY] The goBILDA light's color table and the servo port's default PWM range.
4. [MEASURE] Resting voltage of each team pack, fresh and after one match; internal resistance per pack.
5. [VERIFY with the head referee or Q&A] Driver Station speech during matches; light patterns at 1 to 2 Hz.
6. [VERIFY] AdvantageScope's key names for enabled, autonomous, and teleop ranges.

---

## 15. Sources

All accessed 2026-12-11. Line numbers are at the commits named.

Repos and licenses: 1678 C2026-Public at `0f403dd` (no license; GitHub reports NOASSERTION); 254 FRC-2025-Public at
`ae1aa58` (MIT); 2910 2026CompetitionRobot-Public at `921c85b` (MIT); 6328 RobotCode2026Public at `5f53c92` (MIT);
Elastic (MIT); AdvantageScope (BSD-style, Littleton Robotics).

- S1. 6328 `RobotContainer.java`: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/RobotContainer.java
- S2. 6328 `Leds.java`: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/leds/Leds.java
- S3. 6328 `LedConstants.java`: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/subsystems/leds/LedConstants.java
- S4. 6328 `Robot.java`: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/Robot.java
- S5. 6328 `FinanceDepartment.java`: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/energy/FinanceDepartment.java
- S6. 6328 Elastic layout: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/2026_Elastic.json
- S7. 6328 `NoFMSNT4Publisher.java`: https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5f53c922f3bac7607c73b57f71a4e3fa2c1c95f3/src/main/java/org/littletonrobotics/frc2026/util/logging/NoFMSNT4Publisher.java
- S10. 1678 `BatteryCheckerConstants.java`: https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/BatteryCheckerConstants.java
- S11. 1678 `ElasticBatteryCheckerIO.java`: https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/io/battery/ElasticBatteryCheckerIO.java
- S12. 1678 `Robot.java`: https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/Robot.java
- S13. 1678 `BatteryCheckerIO.java`: https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/io/battery/BatteryCheckerIO.java
- S14. 1678 `LEDs.java`: https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/leds/LEDs.java
- S15. 1678 `LEDsConstants.java`: https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/leds/LEDsConstants.java
- S16. 1678 `LightsSubsystem.java` and `LEDClosedInterval.java`: https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/bases/LightsSubsystem.java , https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/util/lights/LEDClosedInterval.java
- S17. 1678 `FlashingLightsState.java`: https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/util/lights/state/FlashingLightsState.java
- S18. 1678 `ControlBoard.java`: https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/controlboard/ControlBoard.java
- S19. 1678 `Elastic.java` (Elastic's helper, carries Elastic's license header): https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/util/Elastic.java
- S20. FTC SDK `Gamepad` Javadoc (RobotCore 10.1.1): https://javadoc.io/static/org.firstinspires.ftc/RobotCore/10.1.1/com/qualcomm/robotcore/hardware/Gamepad.html
- S21. FTC SDK `Telemetry` Javadoc (`speak`): https://javadoc.io/static/org.firstinspires.ftc/RobotCore/10.1.1/org/firstinspires/ftc/robotcore/external/Telemetry.html
- S22. FTC SDK `LynxModule` Javadoc (Hardware 10.1.1): https://javadoc.io/static/org.firstinspires.ftc/Hardware/10.1.1/com/qualcomm/hardware/lynx/LynxModule.html
- S23. goBILDA RGB Indicator Light (3118-0808-0002), PWM 500 to 2500 microseconds: https://www.gobilda.com/rgb-indicator-light-pwm-controlled/
- S30. WPILib, Recording Faults with Persistent Alerts: https://docs.wpilib.org/en/stable/docs/software/telemetry/persistent-alerts.html
- S31. Elastic, ElasticLib and robot notifications: https://frc-elastic.gitbook.io/docs/additional-features-and-references/robot-notifications-with-elasticlib
- S32. Elastic, Remote Layout Downloading: https://frc-elastic.gitbook.io/docs/additional-features-and-references/remote-layout-downloading
- S33. AdvantageScope, Log Files (formats, multi-log alignment, downloading from the robot): https://docs.advantagescope.org/overview/log-files
- S34. AdvantageScope, Statistics tab: https://docs.advantagescope.org/tab-reference/statistics
- S35. AdvantageScope, Video tab: https://docs.advantagescope.org/tab-reference/video
- S40. 2910 `Robot.java`: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/Robot.java
- S41. 2910 subsystems folder (no LED subsystem): https://github.com/FRCTeam2910/2026CompetitionRobot-Public/tree/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems
- S42. 2910 `RobotContainer.java` (no rumble calls): https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java
- S43. 2910 `OperatorDashboard.java`: https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/util/OperatorDashboard.java
- S50. 254 `CANStatusLogger.java`: https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/lib/util/CANStatusLogger.java
- S51. 254 Elastic layout: https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/layouts/2025%20Elastic%20Layout.json
- S52. 254 `Robot.java`: https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/Robot.java
- S53. 254 `RobotContainer.java` (`odometryCloseToPose`): https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/RobotContainer.java#L456-L471
- S54. 254 `OSUtil.java`: https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/lib/util/OSUtil.java
- S55. 254 `LedState.java` and `LedSubsystem.java`: https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/led/LedState.java , https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/led/LedSubsystem.java
- S56. 254 `ModalSuperstructureTriggers.java`: https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/superstructure/ModalSuperstructureTriggers.java
- S57. 254 `LedFactory.java`: https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/factories/LedFactory.java
- S58. 254 `Constants.java` (`LEDConstants`, 12.3 V threshold): https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/Constants.java#L273-L280
- S59. 254 layouts folder: https://github.com/Team254/FRC-2025-Public/tree/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/layouts
- S60. 254 `pull_latest_logs_from_rio.sh`: https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/pull_latest_logs_from_rio.sh
- Rules: `research/12-rules-checklist.md` rows R202, R503, R606, R704 (Competition Manual TU13).
- Source notes in this folder: `source-1678.md`, `source-254.md`, `source-2910.md`, `source-4414-site.md`,
  `source-4414-falcon.md`, `source-peers.md`.
