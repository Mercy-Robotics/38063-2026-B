# Topic: robot loop time and slowdowns

Research for the Queen Bee match simulator, which runs the real Java robot code on a laptop, and for Kinetic's
dashboard and simulator. Written 2026-12-11. This file compares tools and adds what the per-tool files do not cover.
Where a detail is already written down, it points there instead of repeating it:

- `tool-wpilib-maple.md` 2.8: the `TimedRobot` grid formula, `Watchdog` epochs, and `SimHooks` stepping.
- `tool-advantagescope.md` 9: AdvantageKit's `LoggedRobot` loop, the five loop-health fields, the 2,000-cycle log
  queue, deterministic timestamps, and 6328's replay comparison.
- `tool-vendor-sim.md` 4.2 and 5.6: CTRE's 250 Hz odometry thread (median of 3, then a 50-sample average) and the FTC
  `Limelight3A` driver's blocking `updateRobotOrientation` POST.
- `tool-frs.md` 2.7, `tool-xrc.md` 7, `tool-mosim.md` 2.3, `tool-ftc-sims.md` 8, `tool-frc2026sim.md` 2.6: how each game
  or FTC sim handles its clock.
- `code/docs/design/arch-perf-first.md` 5 and 6: Queen Bee's proposed fixed 20 ms tick, transaction budget, paced I2C
  schedule, write cache, and write scheduler. `notes-practice-autos.md` 5: the FTC forum transaction figures.

Tags: [UNVERIFIED] = not confirmed in a primary source. [calc] = arithmetic I did from sourced numbers. [analysis] = my
judgment. [inferred] = read from code but not stated by the authors. Source code was read as text on github.com,
raw.githubusercontent.com, and through `gh api` single-file reads. The FTC SDK internals come from OpenFTC's
`Extracted-RC` mirror of the SDK. Nothing was cloned, built, downloaded as a package, or run. No search included the
team, the project, or any person's name.

---

## 0. The short version

1. **On an FTC Control Hub, almost all loop time is waiting on the serial link, not running Java.** The SDK sends one
   Lynx command at a time per hub link and blocks until the hub answers. Each command costs about 2 ms on the Control
   Hub's internal UART and about 3 ms over USB (gm0), and a forum answer gives about 4 ms per transaction, with
   `setMode` or `setVelocity` taking 4 to 8 ms. So the useful unit is "Lynx commands per loop", not lines of code.
2. **An I2C read is not one command.** The SDK sends a write-then-read command and then polls a read-status command in a
   tight loop with no sleep until the data is ready (source, section 3.3). The default bus speed is reset to
   100 kHz for every OpMode. The goBILDA Pinpoint driver switches its bus to 400 kHz and reads one 40-byte block per
   `update()`.
3. **A bulk read is 34 bytes of payload:** digital inputs, 4 encoder counts, a motor status byte (at-target and
   over-current flags), 4 velocities, and 4 analog inputs (source). Battery voltage, motor current values, I2C, and
   servos are **not** in it. That settles the `[VERIFY]` on battery voltage in `arch-perf-first.md` 6.1: it is a
   separate command.
4. **FRC and FTC handle a late loop differently.** WPILib's `TimedRobot` skips missed 20 ms slots and stays on its grid.
   AdvantageKit's `LoggedRobot` starts the next cycle at once and shifts its grid. The FTC SDK has no fixed period: an
   iterative OpMode runs `loop()`, calls `telemetry.update()`, and sleeps 1 ms, over and over. None of them bursts to
   catch up.
5. **Garbage collection is a different problem on each platform.** The roboRIO ran Serial GC with tuned flags; the
   2027 Systemcore templates dropped those flags. The Control Hub runs Android 7.1, which is older than the Android 8
   switch to ART's concurrent-copying collector. Java's `GarbageCollectorMXBean`, which AdvantageKit uses, is not part
   of Android [analysis]. On Android the counters come from `android.os.Debug.getRuntimeStat("art.gc.*")` (API 23+).
6. **The SDK's own drivers allocate every loop.** `GoBildaPinpointDriver.update()` makes a 40-byte read buffer and 10
   `Arrays.copyOfRange` copies per call (source). Queen Bee's zero-allocation JUnit test on the laptop cannot see this,
   so GC must be measured on the hub too.
7. **Simulators use one of five clock strategies:** wall-clock pacing, a fixed-step accumulator, lockstep, a whole-match
   precompute, or replay as fast as possible (section 7). Only lockstep (Webots, PX4, WPILib `SimHooks`, Kinetic
   `--headless`) is both deterministic and able to run faster than real time.
8. **No FIRST simulator charges the robot's loop cost to the sim clock.** Each one steps the physics by a fixed dt no
   matter how long the robot code took or how stale its reads were. Kinetic's "Sim/Loop delay ms" only sleeps the
   thread (and does nothing at `--speed max`). The plant still steps exactly 20 ms.
9. **Why it matters:** a loop that reads at its start and writes at its end acts like a pure delay of about
   `C + T/2` (read-to-write time plus half the period). At T = 20 ms and C = 15 ms that is 25 ms, which costs 18° of
   phase margin at a 2 Hz turret bandwidth [calc]. A sim that hides this will approve gains that oscillate on the robot.
10. **Best fit:** (a) Queen Bee's sim should be a lockstep, discrete-event sim where every simulated hardware call
    charges a measured cost to the sim clock and every read samples the plant at the moment it happens (section 11).
    (b) Kinetic should show loop-time tails and causes (p99, worst stage, commands per loop, GC) and let its own
    simulator charge loop cost to the plant (section 11.2).

---

## 1. The robot loop: how each framework schedules and what happens when it runs late

### 1.1 Overrun policies, side by side

Let `P` be the period, `E` the scheduled start, and `T` the time the loop actually ends.

| Framework | Rule after a late loop | Effect | Source |
|---|---|---|---|
| WPILib `TimedRobot` (2026) | `E += P + floor((T − E)/P)·P` | Runs once, then waits for the next slot on the original grid. A 70 ms loop at P = 20 ms runs again at 80 ms. Each callback runs at most once per wakeup. | [W1] |
| AdvantageKit `LoggedRobot` (2026 and 2027) | if `next < now`: `next = now`, then `next += P` | Starts at once and shifts the grid. Never bursts. | [A1], [A2] |
| WPILib `CommandScheduler` | Its own `Watchdog` with epochs per subsystem `periodic()`, per command `execute()`, and `buttons.run()` | Prints which piece was slow. | [W4] |
| CTRE swerve odometry thread | Waits up to 2 periods for fresh CAN data, then counts a failed read | Loop rate tied to the bus. | `tool-vendor-sim.md` 4.2 |
| FTC iterative `OpMode` | No period. Each pass: `loop()`, `telemetry.update()`, then `Thread.sleep(1)` | Rate = work + about 1 ms. A slow pass just makes that pass long. | [F1] |
| FTC `LinearOpMode` | No period. `opModeIsActive()` calls `idle()`, which is only `Thread.yield()` | The user's `while` loop sets the rate. | [F2] |
| Queen Bee proposal | Fixed `T` (20 ms to start), sleep to `start + T`, else start at once and count an overrun | The LoggedRobot rule. | `arch-perf-first.md` 5.2 |

Details worth knowing:

- **WPILib's loop body.** `IterativeRobotBase.loopFunc` resets a `Watchdog` set to the period, then adds an epoch after
  the mode's periodic method, `robotPeriodic()`, `SmartDashboard.updateValues()`, `LiveWindow.updateValues()`,
  `Shuffleboard.update()`, and, in sim, `simulationPeriodic()`. It then calls `flushLocal()` on NetworkTables. If the
  watchdog expired, it prints every epoch [W2]. `Watchdog` and `Tracer` rate-limit their printing to once per second
  (`kMinPrintPeriod` = 1,000,000 µs) [W3].
- **AdvantageKit main branch is already on 2027 WPILib.** It uses `org.wpilib` packages and monotonic nanoseconds. It
  sets the loop watchdog's timeout to **4 × the period** (`defaultLoopOverrunMultipler = 4.0`), while the method's
  Javadoc says overrun warnings are off by default. The code and the comment disagree; the code wins. It also adds
  `LoggedOpModeRobot`, an OpMode-style base class for robots with separate OpMode classes [A1], [A3].
- **Real-time thread priority.** AdvantageKit's templates ship `Threads.setCurrentThreadPriority(true, 99)` commented
  out, with a matching line that drops back to normal priority at the end of `robotPeriodic()`. Their docs say to use it
  only when the loop is well under 20 ms, because it blocks NetworkTables and vendor threads during the cycle [A4].
- **FTC stop timing.** After a stop request the SDK waits about 900 ms
  (`MS_BEFORE_FORCE_STOP_AFTER_STOP_REQUESTED`) before it treats an OpMode as stuck. The event-loop thread polls for the
  OpMode thread to finish every 5 ms [F3]. A sim that runs FTC code should give the same 900 ms grace, so a sim match
  ending does not hide a hang.
- **FTC Driver Station telemetry** defaults to one transmission every **250 ms**. `update()` called more often only
  marks data dirty. A call that does transmit builds a new `TelemetryMessage` and formats every line with
  `String.format` under a lock, so it allocates [F4].

### 1.2 What the 1 ms sleep means [analysis]

An iterative OpMode cannot run faster than about 1 kHz even with no hardware calls. On real hardware the loop is
5 to 30 ms anyway, so the sleep is small. In a sim, it matters only if the sim uses the wall clock: 1,000 passes of
`Thread.sleep(1)` take at least 1 s of real time, which caps how fast a wall-clock sim can go. A lockstep sim should
call the OpMode's `loop()` directly and charge the 1 ms as sim time.

---

## 2. FRC bus costs (for comparison, and for 2027)

### 2.1 CAN

- **Frame time [calc].** A CAN 2.0B frame with a 29-bit ID and 8 data bytes is 131 bits before bit stuffing, and up to
  about 160 bits with worst-case stuffing. At 1 Mbit/s that is 0.13 to 0.16 ms per frame, or about 6,000 to 7,600
  frames per second at 100% use.
- **Bus health from WPILib:** `RobotController.getCANStatus()` returns `percentBusUtilization`, `busOffCount`,
  `txFullCount`, `receiveErrorCount`, and `transmitErrorCount` [W5].
- **Phoenix 6 status signals** [V1]:
  - Getters read a cached value and refresh it without blocking; `BaseStatusSignal.refreshAll()` batches several.
  - `waitForAll(timeout, signals…)` blocks until all signals have fresh data; a 0 timeout is a non-blocking refresh.
    Signals waited on together should share one update rate.
  - `optimizeBusUtilization()` turns any signal the code did not set a rate for down to 4 Hz (opt-in model).
  - When signals share a frame, the highest requested rate wins. CTRE warns of indeterminate behavior above 90% bus use.
  - On a CANivore with Pro devices, Timesync makes devices sample on the same schedule.
- **Lesson for FTC [analysis].** FRC gets non-blocking reads because the motor controllers broadcast status frames on
  their own. An FTC hub only answers when asked. So FTC code pays for every read with a blocking round trip, and the
  FRC habit of "read whatever you want, it is cached" is wrong on a Control Hub unless bulk caching is on.

### 2.2 roboRIO I2C

WPILib lists a known issue: using the roboRIO's onboard I2C port, on roboRIO 1 or 2, "can result in system lockups",
sometimes so badly that the DS, web page, and SSH cannot reach it. The only sure fix is the MXP I2C port or a
coprocessor [W6]. The general lesson is that I2C is the riskiest bus on both FRC and FTC.

### 2.3 What changes in 2027

- FRC moves to **Systemcore** (Raspberry Pi Compute Module 5, quad Cortex-A76, an RP2350 for I/O, real-time Linux,
  5 CAN FD ports) in the 2026-27 FRC season [S1], [S2].
- FTC gets Systemcore plus **Motioncore** (a power and CAN board with 20 device ports at 1 Mbit/s CAN, linked to
  Systemcore over CAN FD) starting in **2027-28**. The legacy system stays legal through at least 2030-31 [S3].
- **For Queen Bee (2026-27):** the robot stays on the Control Hub. A sim timing model should keep the hub's costs in a
  data file, not in code, so a Systemcore profile can be added later [analysis].

---

## 3. FTC Control Hub specifics (the main new material)

### 3.1 The hardware and the link

- **Compute board:** Rockchip RK3328 (quad Cortex-A53), 1 GB DDR3, customized Android 7.1 [G1].
- **Link to the hub board:** the Control Hub sends Lynx commands over an internal UART. An Expansion Hub on USB goes
  through an FTDI USB-to-serial chip. An Expansion Hub on RS-485 is reached through the parent hub, which re-sends the
  packets and adds a small delay that gm0 does not quantify [G2].
- **Baud rate:** `LynxConstants.SERIAL_MODULE_BAUD_RATE = 460800` and `USB_BAUD_RATE = 460800`. On USB the SDK sets the
  FTDI latency timer to 1 ms. The SDK's comment says the 1 ms versus 2 ms difference was seen at times as 5 to 10 ms
  of extra latency on a USB sniffer [F5].
- **Packet size:** every Lynx datagram has 11 fixed bytes (frame bytes, length, addresses, message numbers, packet type,
  checksum) plus its payload [F6]. The bulk-read response payload is 34 bytes [F7].
- **Wire time [calc]:** at 460,800 baud with 10 bits per byte, one byte takes 21.7 µs. A bulk read is an 11-byte request
  and a 45-byte response, so about 1.2 ms of pure wire time. A motor-power write plus its ack is under 0.6 ms of wire
  time. gm0's "about 2 ms per command on the Control Hub" means roughly half of each command is wire time and half is
  firmware and Android scheduling [analysis].
- **One command at a time.** Each USB device (and the Control Hub's embedded link) has one lock; `send()` and
  `sendReceive()` must hold it [G2], [R1]. The Control Hub, and an Expansion Hub reached through it over RS-485, share
  that path [inferred from G2]. So a second thread cannot make hardware calls faster. It only adds jitter between
  readings that should be simultaneous, which hurts odometry and adds control lag [R1].
- **Keep-alive:** if no other command goes out, the SDK pings each hub after about 1.95 s (the hub's timeout is 2.5 s)
  [F8]. A running loop never hits this.

### 3.2 Bulk reads and what they cover

From `LynxModule` and `LynxGetBulkInputDataResponse` [F7], [F8]:

| Mode | Behavior |
|---|---|
| OFF (default; reset to OFF for each OpMode) | Every read is its own command. |
| AUTO | Reads come from the cache. The cache clears and a new bulk read happens when the same command (same module, command number, and payload) is asked for a second time. |
| MANUAL | Reads come from the cache until `clearBulkCache()`. Forgetting to clear returns stale data forever. |

**In the bulk data:** 8 digital inputs (1 byte), 4 encoder counts (4 bytes each), a motor status byte with
`isAtTarget(m)` and `isOverCurrent(m)` per motor, 4 velocities in counts per second (2 bytes each), and 4 analog inputs
in mV (2 bytes each).

**Not in the bulk data:** battery voltage, motor current values, anything I2C (Pinpoint, color sensors, distance
sensors, the hub IMU), and servo state. Each of these is its own command [inferred from the payload layout].

**A free current alarm [analysis].** The over-current flag comes free with each bulk read. With
`DcMotorEx.setCurrentAlert(amps)` set once in INIT, jam and stall checks can use the flag every loop without paying
for `getCurrent()`. This needs a bench check that the flag follows the alert level [UNVERIFIED].

### 3.3 How an I2C read actually runs

From `LynxI2cDeviceSynch` and `LynxI2cDeviceSynchV2` (firmware 1.8.2 and later) [F9], [F10]:

1. Take the hub's I2C lock, so no other I2C traffic on that hub interleaves with this read.
2. Send `LynxI2cWriteReadMultipleBytesCommand` (register address, byte count). On `I2C_MASTER_BUSY` or
   `I2C_OPERATION_IN_PROGRESS`, retry immediately, with no delay and no limit.
3. Poll `LynxI2cReadStatusQueryCommand` in a `while` loop with **no sleep and no timeout**. Busy answers retry at once.
   Any other NACK, or a length mismatch, gives up, marks the device as a problem, and returns made-up placeholder data.

So one I2C read costs `1 + k` Lynx commands, where `k` is how many status polls it takes. `k` depends on the I2C wire
time and the device.

**Bus speed.** `BusSpeed` has `STANDARD_100K` and `FAST_400K`. `resetDeviceConfigurationForOpMode()` sets 100 kHz
every OpMode [F9]. The SDK's goBILDA Pinpoint driver sets 400 kHz in `doInitialize()` [F11].

**I2C wire time [calc].** A register read moves about `(n + 3) × 9` bits for `n` data bytes, plus start and stop bits.

| Read | 100 kHz | 400 kHz |
|---|---|---|
| Pinpoint `update()`: 40 bytes | about 3.9 ms | about 1.0 ms |
| One 4-byte register | about 0.7 ms | about 0.2 ms |

At 100 kHz a 40-byte read would need about two extra status polls just waiting on the wire. So the 400 kHz setting
matters, and any other I2C device Queen Bee reads should be checked for a speed setting [analysis].

**Known numbers** (all need re-measuring on Queen Bee's hub):

- gm0: an I2C interaction takes "upward of 7 ms" over USB, and SDK 5.5 made Control Hub I2C much faster by raising the
  polling rate [G2].
- RevExtensions2 issue #9 (2019, Expansion Hub on SDK 5.3): IMU read about 7 ms; one motor-power command about 3 ms;
  a bulk-read-only loop could run above 300 Hz; four motor writes plus a bulk read capped the loop near 66 Hz [R2].
- FTC community forum (2023), accepted answer by phil.malone: any transaction "about a 4 mS latency";
  `setTargetPosition`, `setMode`, and `setVelocity` 4 to 8 ms; `setPower` usually under 1 ms but sometimes 4 to 8 ms;
  repeated calls with unchanged values are not re-sent [R3].

### 3.4 The goBILDA Pinpoint driver (SDK version)

From `GoBildaPinpointDriver.java` [F11]:

- `update()` reads 40 bytes from the `BULK_READ` register (18): status, the device's own loop time in µs, both raw
  encoder counts, x, y, heading, and three velocities. Velocity getters that read their own registers carry a warning:
  "uses its own I2C read, avoid calling this every loop."
- `getFrequency()` = 1,000,000 / loopTime (Hz). `update(ReadData.ONLY_UPDATE_HEADING)` reads 4 bytes.
- **Allocation:** each `update()` allocates the 40-byte read buffer and 10 four-byte copies via `Arrays.copyOfRange`
  [inferred from the code]. The I2C stack under it also builds a `TimestampedI2cData` per read [inferred]. With Java
  object headers that is about 250 to 400 bytes per call, so at 50 Hz roughly 10 to 20 KB per second of garbage from
  odometry alone [calc, rough].

### 3.5 Write caching and other speed-ups

- **The SDK already skips some repeats.** The forum answer says unchanged `setPower`, `setMode`, and `setVelocity` calls
  take under 1 ms because nothing is re-sent [R3].
- **Dairy Foundation CachingHardware** wraps motors and servos and skips a write when the change is under a tolerance
  (default 0.005 for motor power and 0.001 for servo position). `setPowerResult` returns whether the write was actually
  sent [D1]. Queen Bee's proposed `WriteCache` uses the same thresholds (`arch-perf-first.md` 6.4).
- **PhotonFTC (archived).** It replaced the per-link lock with a semaphore that lets up to 8 Lynx commands be in flight
  at once (`@Photon(maximumParallelCommands = 8)`), so commands overlap instead of waiting one by one [P1]. Its author
  archived it because it was not stable. Community notes mention motors and servos reversing unexpectedly [P2]. Not
  recommended for a competition robot [analysis], but it shows the size of the prize: most loop time is waiting on
  acks, not wire time.

### 3.6 A cost model that matches these facts

The sim's hub model, with all numbers to be replaced by bench measurements (section 12):

```
cost(command) = base_link (≈ 2 ms CH, ≈ 3 ms EH over USB, + rs485_hop if chained) + jitter
bulk_read(hub)    = cost(command)                                  // once per hub per loop
write(motor/servo)= cost(command) if |new − last| > tol, else 0    // write cache
slow_write        = 4–8 ms                                         // setMode, setVelocity, PIDF [R3]
i2c_read(n bytes) = cost(write_read) + k·cost(status_poll),
                    k = ceil(wire_time(n, bus_hz) / cost(status_poll)) + 1
voltage, current  = cost(command) each
```

---

## 4. Logging and telemetry overhead

| System | How it keeps logging off the loop | Default rate | Source |
|---|---|---|---|
| WPILib `DataLogManager` | Background writer thread flushes to disk | every 0.25 s; deletes old logs below 50 MB free | [W7] |
| NetworkTables 4 | Publishers send changes in batches | every 0.1 s | [W8] |
| AdvantageKit | Clones each cycle's table into a 2,000-cycle queue; a separate thread writes. Drops data on the robot and blocks in replay. A warning alert fires after the queue stays above 20% for 3 s. | every cycle | [A5] |
| FTC Driver Station telemetry | Throttled transmit; formats strings on the calling thread when it sends | every 250 ms | [F4] |
| FTC Dashboard | Packets queue; a "dash telemetry" thread sends the latest batch | every 100 ms (`DEFAULT_TELEMETRY_TRANSMISSION_INTERVAL`) | [D2] |
| Kinetic | `Robot/LoopMs`, `LoopMsP95`, `LoopMsMax`, `LoopHz` once a second; recordings made on the laptop | 1 Hz for loop stats | `notes-kinetic.md` |

Notes:

- `tool-path-tools.md` marked FTC Dashboard's 100 ms default [UNVERIFIED]. It is confirmed in `DashboardCore.java` [D2].
- AdvantageKit's 2026 template compiles with `-XDstringConcat=inline` [A6]. My reading is that this avoids the
  `invokedynamic` bootstrap the first time a string concatenation runs, which would stall the loop [UNVERIFIED reason].
  Android's D8 compiler already turns string concatenation into `StringBuilder` calls, so this does not apply to FTC
  [analysis].
- **The common rule:** the loop thread only copies values into a preallocated buffer. Formatting, compression, and disk
  or network I/O happen on another thread, at a fixed lower rate, with a bounded queue that drops (robot) or blocks
  (replay). Every tool that does well on loop time follows it.

---

## 5. Garbage collection and JIT warm-up

### 5.1 roboRIO and Systemcore

- GradleRIO used the G1 collector in 2023 and Serial in 2024. Its README shows the old G1 flags:
  `-XX:+UseG1GC -XX:MaxGCPauseMillis=1 -XX:GCTimeRatio=1` [W9].
- AdvantageKit's 2026 template sets `-XX:+UseSerialGC -XX:GCTimeRatio=5 -XX:MaxGCPauseMillis=50` (with
  `UnlockExperimentalVMOptions`). For the roboRIO 2 only, it offers a fixed 100 MB heap (`-Xmx`/`-Xms`) plus
  `-XX:+AlwaysPreTouch` [A6]. Its main branch (Systemcore) has none of these flags [A7].
- WPILib's GC page: the robot program pauses while GC runs; roboRIO 1 has 256 MB and roboRIO 2 has 512 MB. It suggests
  fewer allocations, primitive collections, heap dumps on out-of-memory (`-XX:+HeapDumpOnOutOfMemoryError`), and, as a
  last resort, `System.gc()` every 5 s plus Linux memory settings [W10]. The latest version of the page talks about
  Systemcore and keeps only the heap-dump flags [W11].
- AdvantageKit logs `GCTimeMS` and `GCCounts` every cycle by summing `GarbageCollectorMXBean.getCollectionTime()` and
  `getCollectionCount()` deltas [A5].

### 5.2 The Control Hub (Android ART)

- The Control Hub runs Android 7.1 [G1]. ART's concurrent-copying (CC) collector became the default only in Android 8;
  CMS is the other supported plan [AN1]. So the Control Hub most likely runs CMS [inferred].
- ART is "mostly concurrent" with "a single GC pause" whose length does not depend on heap size [AN2]. Android's
  sample dumps show pauses well under 3 ms on phones [AN1]. A "blocking" GC, which stops the allocating thread until it
  finishes, is counted separately.
- **How to measure on the hub:** `android.os.Debug.getRuntimeStat(name)` (API 23 and later) gives `art.gc.gc-count`,
  `art.gc.gc-time` (ms), `art.gc.bytes-allocated`, `art.gc.bytes-freed`, `art.gc.blocking-gc-count`,
  `art.gc.blocking-gc-time`, and 10-second rate histograms [AN3]. It returns a `String`, so it allocates. Read it once
  a second, not every loop [analysis].
- `java.lang.management` (the MXBeans AdvantageKit uses) is not part of the Android API [analysis, high confidence], so
  a ported logger needs the `Debug.getRuntimeStat` path on the robot and the MXBean path on the laptop.

### 5.3 JIT warm-up

- On the JVM, code first runs in the interpreter and only later gets compiled, so the first runs of a code path are
  slow [J1]. PathPlanner ships `FollowPathCommand.warmupCommand()` to "warmup on-the-fly generation, replanning, and the
  path following command" before a match [PP1].
- ART also starts code in the interpreter and JIT, and later compiles hot methods ahead of time from a saved profile
  [AN4]. A freshly installed APK therefore runs slower until it warms up [analysis].
- **For Queen Bee [analysis]:** run every heavy path once during INIT (shot solver over the whole surface, planner,
  pathfinder, Pedro path build), and measure the first AUTO loop separately from steady-state loops. On the laptop,
  JUnit loop-time budgets must skip a warm-up block (for example 2,000 loops) before timing, or they measure the
  interpreter.

---

## 6. Replay determinism (AdvantageKit) and what it means for Queen Bee

The AdvantageKit rules, from its docs [A8], [A9], [A10]:

1. **One clock read per cycle.** The timestamp is read once at the start of the cycle, injected so every
   `Timer.getTimestamp()` in that cycle returns it, and logged. Replay feeds the logged value back.
2. **Performance timing uses the real clock** (`Timer.getMonotonicTimestamp()`), which is not replayed. That is right
   for measuring code, wrong for control logic.
3. **Exact sample times belong to the input.** Odometry and vision samples carry their own timestamps from the IO layer.
4. **Threads only inside IO implementations.** Their results must be handed to the main loop as logged inputs. Logging
   calls are main-thread only.
5. **Known non-deterministic sources:** raw FPGA time, NetworkTables or dashboard values used as inputs, hardware
   libraries that bypass the IO layer, files, random numbers, and iteration over unordered maps.
6. **Replay runs with `setUseTiming(false)`** (as fast as possible) and the log queue blocks instead of dropping.
   "Replay watch" re-runs replay automatically when the source changes, which works best on short logs and fast
   single-core CPUs.

**Findings in Queen Bee's current code [inferred from the code].** `QueenBee.update(nowSec)` already takes time as an
input, which is good, but three places read the real clock directly:

- `robot/QueenBee.java`: `loopStartNanos = System.nanoTime()` in `update()` and `initVisionCheck()`, passed to vision.
- `subsystems/VisionSubsystem.java`: `System.nanoTime()` for the read time.
- `subsystems/IntakeSubsystem.java`: times the S1 color sensor read and marks the sensor dead if it took over 15 ms.

In a sim on a laptop, the S1 read takes microseconds, so the "dead sensor" branch can never fire, while on the hub it
might. The vision age math also depends on how fast the laptop runs. All three should read one injected clock that the
sim advances, and the IntakeSubsystem check should compare against the sim's charged cost for that read. The S1 read
itself is two I2C reads (`getDistance` and `getNormalizedColors`), so on the hub it costs two I2C transactions, each
with status polls [inferred].

---

## 7. How simulators handle time

### 7.1 Every tool in this survey

| Tool | Clock strategy | Physics step | Faster than real time? | What happens when slow | Source |
|---|---|---|---|---|---|
| FRS (FRSim) | Fixed-step accumulator, render interpolation | 1/60 s ticks, 4 substeps (240 Hz) | About 6.5× by mods scaling the browser clock | Catch-up ticks; counts frames over 17, 33, 100 ms; match timer bug (ran on wall time) | `tool-frs.md` 2.7 |
| xRC | Unity fixed step on a server; snapshots at a separate rate | Server `FRAMERATE` 1 to 120 | No | Clean code logs real time vs game clock every ~10 s; site rejects gaps outside 8 to 12 s | `tool-xrc.md` 7 |
| MoSim | Unity fixed step | 0.0045 s | No | Slow PC → slow motion (Max Allowed Timestep 1 s) | `tool-mosim.md` 2.3 |
| frc2026sim | Whole match precomputed | 0.05 s | Instant scrub | Not applicable | `tool-frc2026sim.md` |
| virtual_robot (FTC) | Wall clock; physics timer and OpMode thread not locked | 20 ms | No | Sim time falls behind, uncorrected | `tool-ftc-sims.md` 8 |
| Team 6448 Webots bridge | Lockstep: one `loop()` per sim step | 32 ms default | Webots Fast mode | Waits | `tool-ftc-sims.md` 8 |
| WPILib sim | Real time by default; `SimHooks.pauseTiming()` / `stepTiming(dt)` for lockstep tests | User's choice | In tests | Real-time mode overruns like the robot | `tool-wpilib-maple.md` 2.8 |
| maple-sim | 5 sub-ticks per 20 ms robot loop | 4 ms | With WPILib stepping | Publishes its own CPU time per loop | `tool-wpilib-maple.md` |
| CTRE swerve sim | Its own `Notifier` at 4 ms with measured dt | 4 ms | No | Uses actual dt | `tool-frc4206.md` |
| AdvantageKit replay | Replays logged timestamps as fast as possible | From the log | About 50× in 6328's test | Not applicable | `tool-advantagescope.md` 9 |
| Kinetic sim | Paced sleep at `--speed N`, none at `--speed max`; `--headless` = sim clock | 20 ms fixed | Yes | On overrun sets `next = now` (no catch-up); reported loop time is 20 ± 1 ms plus step time | Kinetic source, section 7.3 |
| Gazebo (SDF) | Paced by `real_time_factor` (default 1.0) and `real_time_update_rate` (default 1000/s) | `max_step_size` default 0.001 s | Set the factor above 1 | Runs below target factor | [GZ1] |
| Webots | Modes: pause, step, real-time, fast (as fast as possible) | `basicTimeStep` default 32 ms | Fast mode | With `synchronization TRUE` (default) the sim waits for the controller's `wb_robot_step` | [WB1], [WB2], [WB3] |
| Unity | Fixed step catch-up bounded by `maximumDeltaTime` | `fixedDeltaTime` | `timeScale` | At most `maximumDeltaTime / fixedDeltaTime` fixed steps per frame; beyond that, slow motion | [U1] |
| PX4 SITL | Lockstep with the simulator through sensor and actuator messages | Simulator's | `PX4_SIM_SPEED_FACTOR` | Both wait | [PX1] |

### 7.2 The five strategies and their math

1. **Wall-clock pacing.** Step, then sleep until the next frame. Simple and looks right on screen. Not deterministic,
   since thread scheduling changes results. It cannot run faster than the robot code allows, and a laptop is about 5 to
   10 times faster than a Control Hub at CPU work [UNVERIFIED factor; `arch-perf-first.md` 6.6 uses 8], so wall-clock
   loop times on a laptop say little about the hub.
2. **Fixed-step accumulator** (Glenn Fiedler's "Fix Your Timestep!") [GF1]:
   ```
   frame = min(now − last, 0.25 s)            // cap to avoid the "spiral of death"
   acc += frame
   while acc >= dt: step(dt); acc −= dt
   alpha = acc / dt                           // draw lerp(previous, current, alpha)
   ```
   When steps cost more real time than they simulate, the loop falls further behind each frame. The fix is a cap,
   which turns overload into slow motion (Unity's `maximumDeltaTime` does the same) [GF1], [U1]. Good for a viewer,
   not for a test.
3. **Lockstep.** The sim advances only when the controller has finished its step (Webots `synchronization`, PX4,
   `SimHooks.stepTiming`). Deterministic, and it can run at any speed. The cost: the controller's own time is invisible
   unless the sim charges it on purpose.
4. **Precompute.** Compute the whole match up front (frc2026sim). Instant scrubbing, but no live interaction.
5. **Replay as fast as possible.** Feed logged inputs and timestamps (AdvantageKit). Exact for the code's logic, but it
   cannot answer "what if" questions about the plant, because the plant's response is fixed in the log.

### 7.3 Kinetic's simulator today (read in the local Kinetic checkout)

- `KineticSim.DT = 0.02`. The main loop calls `loopOnce(tick)`, then either sleeps to the next frame (paced) or yields
  every 256 ticks (`--speed max`). If a frame runs late it sets `next = now`, so it does not catch up.
- The reported loop time is synthetic: `loopMs = own + (DT_MS − 1) + rnd·2`, where `own` is the step's laptop time, or 0
  with the sim clock (so a seeded run repeats).
- "Sim/Loop delay ms" adds a random 0.5 to 1.5 times the set value, by sleeping the thread only when paced. With
  `--speed max` it draws the number and does nothing. In both modes the physics still steps exactly 20 ms.
- `HeadlessDeterminismTest` exists, and `--headless` makes every timer read sim time.

So Kinetic already has the hard part, a deterministic sim clock. What it lacks is charging the loop's cost to the
plant and showing the cause of slow loops (section 11.2).

---

## 8. Measuring loop time and raising alerts

### 8.1 What each tool measures

| Tool | Measures | Alerting |
|---|---|---|
| WPILib | Per-stage epochs (`Watchdog`, `Tracer`), CAN status | Prints epochs on overrun, at most once a second; `Alert` class (error, warning, info) published to NetworkTables [W3], [W12] |
| AdvantageKit | FullCycleMS, UserCodeMS, LogPeriodicMS, GCTimeMS, GCCounts, every `Logger/...MS` step, queue depth | Queue alerts with a 3 s rise time and 30 s minimum on time [A5] |
| CTRE odometry | Period as a 50-sample moving average of a 3-sample median; good and failed reads | None built in |
| FRS | Frames over 17, 33, 100 ms; catch-up and owed ticks; worst frames | On-screen stats |
| xRC | Real time versus game clock every ~10 s | Server-side rejection |
| Kinetic | Mean, p95, max, Hz each second | Loop card |
| FTC SDK | Nothing built in | None |

### 8.2 The math to use [analysis]

- **Tails, not averages.** A mean of 18 ms can hide a 60 ms spike every 2 s. CTRE's median-of-3 then average-of-50
  filter is designed to hide GC spikes (`tool-vendor-sim.md` 4.2). That is fine for a dt estimate but wrong for health.
  Log the raw dt every loop and compute p50, p95, p99, and max per window.
- **Cheap percentiles with no allocation.** Use a fixed histogram, for example 1 ms bins from 0 to 99 ms plus an
  overflow bin. p95 is the first bin where the running count reaches 0.95·N. That costs one array increment per loop.
- **Overruns.** Count loops with dt > T (soft) and dt > 2T (hard). Keep the worst stage name for each hard overrun.
  Rate-limit printing to once a second, like WPILib.
- **Commands per loop.** Count Lynx commands per tick by type (bulk, write, I2C poll, slow write) through the IO layer
  wrapper. This explains a slow loop better than any timer.
- **Alerts with hysteresis.** Raise a "loop slow" alert when p95 stays above budget for 3 s, and clear it after 30 s
  below. This is the shape of AdvantageKit's queue alert. It keeps the driver's screen calm.
- **Real-time ratio check (from xRC).** Every 10 s, log (wall seconds, match seconds). On the robot this catches loops
  that silently stretch AUTO timing; in the sim it shows the speed-up factor and proves a "real-time" run was real time.

---

## 9. Why loop time changes control results

**Sampled-data delay [calc, standard result].** If a loop reads sensors at the start, takes C to compute and write,
and the output is held until the next write (a zero-order hold), the loop behaves as if it had a pure delay of about

```
τ ≈ C + T/2        phase loss at frequency f:  φ = 360° · f · τ
```

| Case | T | C | τ | Phase loss at 1 Hz | at 2 Hz | at 5 Hz |
|---|---|---|---|---|---|---|
| Lean loop | 15 ms | 8 ms | 15.5 ms | 5.6° | 11° | 28° |
| Proposed Queen Bee | 20 ms | 15 ms | 25 ms | 9° | 18° | 45° |
| Slow loop with I2C spikes | 40 ms | 35 ms | 55 ms | 20° | 40° | 99° |

Turret and heading loops near 2 to 5 Hz bandwidth feel this directly. A sim that always uses 20 ms with zero read-to-write
time removes most of it.

**Intra-loop skew.** The Pinpoint read and the bulk reads are several milliseconds apart in one loop, so heading and
wheel data are not from the same moment. rbrott's note makes the same point about threads adding time between
"simultaneous" readings [R1]. A sim that samples every sensor at the same instant hides this.

**Stale data.** The hub's velocity value, the Pinpoint's internal loop (about 1,500 Hz, "every 0.00065 seconds", per goBILDA's
[product page](https://www.gobilda.com/pinpoint-odometry-computer-imu-sensor-fusion-for-2-wheel-odometry/); the 900 to
2,000 Hz "healthy" range in `notes-practice-autos.md` is the team's own check, and virtual_robot's stub always reports
1000 Hz as a sim constant, not a hardware spec), and the Limelight's capture time each add their own age. The Limelight is already modeled in
Kinetic; the others are not.

---

## 10. Comparison of sim timing approaches for robot-code testing

| Approach | Used by | Accuracy for loop effects | Determinism | Speed | Cost to build | Main limit |
|---|---|---|---|---|---|---|
| Fixed ideal dt | Most sims, Kinetic today | Low: no delay, no skew | Yes | Fast | None | Approves gains that fail on the hub |
| Wall-clock real time | virtual_robot, game sims | Wrong platform: laptop CPU, not hub link | No | 1× only | None | Not repeatable; laptop is not a hub |
| Random dt jitter | Kinetic loop delay (display only), mjlab actuator delay (`tool-ftc-sims.md`) | Medium for robustness checks | Yes if seeded | Fast | Low | Jitter is not tied to what the code does |
| Measured dt trace | Suggested in `tool-wpilib-maple.md` (draw dt from hub logs) | Medium: right distribution | Yes | Fast | Low | Does not react to code changes (a new I2C read costs nothing) |
| **Charged-cost lockstep (discrete event)** | None found in FIRST tools [analysis] | High for delay, skew, staleness, and pacing; as good as the cost table | Yes | Fast (no sleeping) | Medium | Cost table must be measured; CPU time needs a hub factor |
| Hardware in the loop | Not found for FTC | Highest | No | 1× | High | Needs the real hub on the bench |

---

## 11. Recommendations

### 11.1 (a) Queen Bee's FTC desktop match sim running the real Java code

1. **One clock, owned by the sim.** Add a `Clock` interface (monotonic nanoseconds plus a "loop start" value) to the IO
   seam. The robot uses `System.nanoTime()`; the sim uses its event clock. Replace the three direct `System.nanoTime()`
   calls in section 6. Add a JUnit guard that fails if `System.nanoTime` or `currentTimeMillis` appears outside
   `io/hw` and the clock class (a simple source scan).
2. **Lockstep with charged costs (a small discrete-event sim).** Inside one robot loop:
   ```
   t = loopStart
   for each IO call in program order:
       advance plant to t (substeps h ≤ 1 ms, RK4 or exact)
       if read:  value = sensor model sampled at t (plus device age and noise)
       if write: schedule actuator change at t + cost/2
       t += cost(call)          // from the hub cost table, seeded jitter
   t += cpu(stage) for each logic stage      // measured laptop time × hub factor, or a table
   loop end = t;  next start = max(loopStart + T, t)   // the LoggedRobot rule (arch-perf-first 5.2)
   ```
   This makes every effect in section 9 appear with no special code: delay, skew, stale reads, the gain from write
   caching, and the cost of adding a new I2C read.
3. **Four timing modes, one switch:** `IDEAL` (fixed 20 ms, zero cost, for logic tests), `CHARGED` (the default for
   match regressions), `TRACE` (dt and per-call costs replayed from a robot log), and `STRESS` (CHARGED plus seeded
   spikes: a 30 ms GC pause, a 100 ms Limelight POST stall, an I2C NACK and retry burst, an 8 ms `setMode`). Every
   whole-match regression runs in CHARGED and STRESS.
4. **Model the FTC SDK's loop shape.** Call `loop()` directly, charge the 1 ms sleep and the telemetry transmit cost
   every 250 ms, and give stop requests the 900 ms grace.
5. **Model bulk-cache rules,** not just costs. In MANUAL mode, a read with no `clearBulkCache()` that loop returns last
   loop's values, exactly like the robot. A test should fail if any loop reads a hub before clearing it.
6. **Count, do not just time.** The sim's IO layer counts Lynx commands per loop by type. JUnit budgets: commands per
   loop for each robot state in `arch-perf-first.md` 6.2 and charged loop time p95 and p99. These catch a stray
   `getCurrent()` or velocity getter at once, even on a fast laptop.
7. **Allocation, both places.** Keep the laptop zero-allocation test for Queen Bee classes. On the robot, log
   `art.gc.gc-count`, `art.gc.gc-time`, and the blocking counts once a second, because SDK drivers allocate (3.4).
8. **Warm up before measuring.** Skip the first 2,000 loops in JUnit timing, and run a one-time warm-up pass of the
   shot solver and planner in INIT on the robot.
9. **Match clock from sim time,** never wall time (the FRS bug). Log (wall s, match s) every 10 s and report the
   speed-up factor.
10. **Seed everything,** including cost jitter, with the one sim seed. Write the timing mode, seed, and cost-table hash
    into the run summary so runs that do not match cannot be compared (the xRC lesson in `tool-xrc.md`).

### 11.2 (b) Kinetic's dashboard and simulator

Dashboard:

1. **A Loop card that explains, not just reports.** Add `LoopMsP99`, the soft and hard overrun counts, a 1 ms-bin
   histogram, the worst stage name, and the Lynx commands per loop by type. Accept them as optional topics with roles
   (for example `loopStage`, `loopTx`) so teams that do not publish them still see today's card.
2. **GC on the card.** Show GC count, GC time, and blocking GC per second, read from `Debug.getRuntimeStat` on the robot
   and from MXBeans in the desktop sim. Label which source it came from.
3. **A real-time ratio readout** in the simulator source (sim seconds per wall second), plus the xRC-style check that
   flags a "real-time" run that drifted.
4. **Keep sending it at 1 Hz.** All of this fits in Kinetic's existing once-a-second loop stats, so the cost to the
   robot stays near zero.

Simulator:

5. **Make "Sim/Loop delay ms" act on the plant.** In `--headless` and `--speed max`, add the drawn delay to the sim
   clock and step the plant over the real loop length (substeps), instead of only sleeping. Then the Loop card,
   Drive Tuning, and mechanism tuning all show what a slow loop does to control.
6. **A hub cost table as a sim input** (JSON: per-command base and jitter, I2C bytes and bus speed, slow writes), with
   built-in estimates and a "measured" provenance flag, like the motor catalog's. The same file drives Queen Bee's sim.
7. **Timing mode selector** in the sim panel: Ideal, Charged, Trace, Stress (11.1 item 3).
8. **Gap request for G1 (public desktop host):** include the sim clock and a hook for a team sim to report its charged
   loop time, so Kinetic shows the team sim's loop stats the same way as the robot's.

---

## 12. Measurements to take on the real Control Hub

This extends the field-test app in `arch-perf-first.md` 18. Run each case 1,000 times after 200 warm-up loops, with
MANUAL bulk caching, and save p50, p95, p99, and max to a JSON cost table the sim reads:

| Case | Why |
|---|---|
| Empty loop (iterative and linear) | Base cost, including the 1 ms sleep |
| Bulk read, Control Hub | `base_link` |
| Bulk read, Expansion Hub (RS-485 and USB if both are possible) | The hop cost |
| `setPower` changed vs unchanged; servo `setPosition` | Write cost and the SDK's skip |
| `setMode`, `setVelocity`, PIDF set | Slow-write tail |
| Pinpoint `update()` at 400 kHz; `ONLY_UPDATE_HEADING` | I2C cost per byte count |
| S1 color: `getDistance`, `getNormalizedColors`, both; at 100 and 400 kHz if allowed | The intake's real cost |
| Front REV 2m read | Paced I2C cost |
| Hub IMU read | Cross-check cost |
| Battery voltage read; one `getCurrent()` | Confirms both are separate commands |
| `Limelight3A.getLatestResult()` vs `updateRobotOrientation()` | Non-blocking read vs blocking POST |
| `telemetry.update()` when it transmits | Telemetry cost |
| `art.gc.*` before and after 60 s of TeleOp | Garbage rate with SDK drivers |
| Over-current flag vs `setCurrentAlert` level on a stalled motor | Whether the free flag works (3.2) |

---

## 13. Open items and unverified points

- [UNVERIFIED] Per-command and I2C poll costs on Queen Bee's SDK version and hub firmware; all numbers here are from
  gm0, a 2019 GitHub issue, and a 2023 forum thread.
- [UNVERIFIED] The Control Hub's ART collector (CMS is inferred from Android 7.1) and its real pause times.
- [UNVERIFIED] That the bulk-read over-current flag tracks `setCurrentAlert`.
- [UNVERIFIED] The laptop-to-hub CPU factor (8 in `arch-perf-first.md` is an estimate).
- [UNVERIFIED] Why AdvantageKit compiles with `-XDstringConcat=inline`.
- [UNVERIFIED] Gazebo Classic's "0 means as fast as possible" for `real_time_update_rate` (the SDF description does not
  say it).
- [UNVERIFIED] Unity's default `maximumDeltaTime` (the page fetched did not state it).
- AdvantageKit's `LoggedRobot` Javadoc says overrun warnings are off by default, but the constructor sets a 4× period
  timeout. Check which one is current before relying on it.
- PhotonFTC's actual speed-up was never published with data I could find.

---

## 14. Sources

WPILib
- [W1] TimedRobot (v2026.2.1): https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/TimedRobot.java
- [W2] IterativeRobotBase: https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/IterativeRobotBase.java
- [W3] Watchdog and Tracer: https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/Watchdog.java , https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/Tracer.java
- [W4] CommandScheduler: https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibNewCommands/src/main/java/edu/wpi/first/wpilibj2/command/CommandScheduler.java
- [W5] CANStatus: https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/hal/src/main/java/edu/wpi/first/hal/can/CANStatus.java
- [W6] Known issues (onboard I2C): https://docs.wpilib.org/en/2025/docs/yearly-overview/known-issues.html
- [W7] DataLogBackgroundWriter and DataLogManager: https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpiutil/src/main/native/include/wpi/DataLogBackgroundWriter.h , https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/DataLogManager.java
- [W8] NetworkTables publish and subscribe: https://docs.wpilib.org/en/stable/docs/software/networktables/publish-and-subscribe.html
- [W9] GradleRIO README (garbage collector): https://github.com/wpilibsuite/GradleRIO/blob/main/README.md
- [W10] Java garbage collection (stable): https://docs.wpilib.org/en/stable/docs/software/basic-programming/java-gc.html
- [W11] Java garbage collection (latest, Systemcore): https://docs.wpilib.org/en/latest/docs/software/basic-programming/java-gc.html
- [W12] Alert: https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/Alert.java

AdvantageKit
- [A1] LoggedRobot (main): https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/akit/src/main/java/org/littletonrobotics/junction/LoggedRobot.java
- [A2] LoggedRobot (v4.1.2): https://github.com/Mechanical-Advantage/AdvantageKit/blob/v4.1.2/akit/src/main/java/org/littletonrobotics/junction/LoggedRobot.java
- [A3] LoggedOpModeRobot: https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/akit/src/main/java/org/littletonrobotics/junction/LoggedOpModeRobot.java
- [A4] TalonFX swerve template docs (real-time priority): https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/docs/docs/getting-started/template-projects/talonfx-swerve-template.md
- [A5] Logger.java and built-in logging docs: https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/akit/src/main/java/org/littletonrobotics/junction/Logger.java , https://docs.advantagekit.org/data-flow/built-in-logging
- [A6] Template build.gradle (v4.1.2): https://github.com/Mechanical-Advantage/AdvantageKit/blob/v4.1.2/template_projects/template/build.gradle
- [A7] Template build.gradle (main): https://github.com/Mechanical-Advantage/AdvantageKit/blob/main/template_projects/template/build.gradle
- [A8] Deterministic timestamps: https://docs.advantagekit.org/theory/deterministic-timestamps
- [A9] Multithreading and non-deterministic sources: https://docs.advantagekit.org/getting-started/common-issues/multithreading , https://docs.advantagekit.org/getting-started/common-issues/non-deterministic-data-sources
- [A10] Replay watch: https://docs.advantagekit.org/getting-started/replay-watch

CTRE, Systemcore
- [V1] Phoenix 6 status signals: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/api-usage/status-signals.html
- [S1] Systemcore introduction: https://docs.wpilib.org/en/2027/docs/software/systemcore-info/systemcore-introduction.html
- [S2] FIRST: introducing the future mobile robot controller: https://www.firstinspires.org/community-blog/introducing-the-future-mobile-robot-controller , March update: https://community.firstinspires.org/march-updates-on-the-future-robot-controller
- [S3] FIRST: control system update, FTC edition (2025-12-08): https://www.firstinspires.org/community-blog/control-system-update-first-tech-challenge-edition

FTC SDK (OpenFTC Extracted-RC mirror) and FTC community
- [F1] OpMode: https://github.com/OpenFTC/Extracted-RC/blob/master/RobotCore/src/main/java/com/qualcomm/robotcore/eventloop/opmode/OpMode.java
- [F2] LinearOpMode: https://github.com/OpenFTC/Extracted-RC/blob/master/RobotCore/src/main/java/com/qualcomm/robotcore/eventloop/opmode/LinearOpMode.java
- [F3] OpModeInternal: https://github.com/OpenFTC/Extracted-RC/blob/master/RobotCore/src/main/java/com/qualcomm/robotcore/eventloop/opmode/OpModeInternal.java
- [F4] TelemetryImpl: https://github.com/OpenFTC/Extracted-RC/blob/master/RobotCore/src/main/java/org/firstinspires/ftc/robotcore/internal/opmode/TelemetryImpl.java
- [F5] LynxConstants and LynxUsbUtil: https://github.com/OpenFTC/Extracted-RC/blob/master/RobotCore/src/main/java/com/qualcomm/robotcore/hardware/configuration/LynxConstants.java , https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/lynx/LynxUsbUtil.java
- [F6] LynxDatagram: https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/lynx/commands/LynxDatagram.java
- [F7] LynxGetBulkInputDataResponse: https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/lynx/commands/core/LynxGetBulkInputDataResponse.java
- [F8] LynxModule: https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/lynx/LynxModule.java
- [F9] LynxI2cDeviceSynch: https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/lynx/LynxI2cDeviceSynch.java
- [F10] LynxI2cDeviceSynchV2: https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/lynx/LynxI2cDeviceSynchV2.java
- [F11] GoBildaPinpointDriver: https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/gobilda/GoBildaPinpointDriver.java
- ConceptMotorBulkRead sample: https://github.com/OpenFTC/Extracted-RC/blob/master/FtcRobotController/src/main/java/org/firstinspires/ftc/robotcontroller/external/samples/ConceptMotorBulkRead.java
- [G1] gm0, control system internals: https://gm0.org/en/latest/docs/software/adv-control-system/control-system-internals.html
- [G2] gm0, SDK communication: https://gm0.org/en/latest/docs/software/adv-control-system/sdk-communication.html ; bulk reads: https://gm0.org/en/latest/docs/software/tutorials/bulk-reads.html
- [R1] rbrott, "Multithreading FTC SDK Hardware Calls" (2022): https://gist.github.com/rbrott/83c8c54dc1776fb91f2c2000af92ec29
- [R2] RevExtensions2 issue #9 (2019): https://github.com/openftc/revextensions2/issues/9
- [R3] FTC community forum, slow software performance when commanding motors (2023): https://ftc-community.firstinspires.org/t/slow-software-performance-when-commanding-motors/536
- [D1] Dairy Foundation CachingHardware: https://github.com/Dairy-Foundation/CachingHardware
- [D2] FTC Dashboard DashboardCore: https://github.com/acmerobotics/ftc-dashboard/blob/master/DashboardCore/src/main/java/com/acmerobotics/dashboard/DashboardCore.java
- [P1] PhotonFTC (archived): https://github.com/Eeshwar-Krishnan/PhotonFTC , `Photon.java` and `PhotonCore.java` in `PhotonCore/src/main/java/com/outoftheboxrobotics/photoncore/`
- [P2] Improving loop times cookbook (third party): https://arushyadlapati.github.io/cookbook/improving_loop_times/improving_loop_times.html

Android
- [AN1] ART GC debugging: https://source.android.com/docs/core/runtime/gc-debug
- [AN2] ART and Dalvik: https://source.android.com/docs/core/runtime
- [AN3] `Debug.getRuntimeStat`: https://developer.android.com/reference/android/os/Debug#getRuntimeStat(java.lang.String)
- [AN4] ART JIT compiler: https://source.android.com/docs/core/runtime/jit-compiler

JVM and path tools
- [J1] Azul, analyzing and tuning warm-up: https://docs.azul.com/prime/analyzing-tuning-warmup
- [PP1] PathPlanner FollowPathCommand: https://github.com/mjansen4857/pathplanner/blob/main/pathplannerlib/src/main/java/com/pathplanner/lib/commands/FollowPathCommand.java

Simulators and literature
- [GF1] Glenn Fiedler, "Fix Your Timestep!": https://gafferongames.com/post/fix_your_timestep/
- [GZ1] SDFormat physics element (1.11): https://github.com/gazebosim/sdformat/blob/main/sdf/1.11/physics.sdf
- [WB1] Webots WorldInfo: https://github.com/cyberbotics/webots/blob/master/docs/reference/worldinfo.md
- [WB2] Webots Robot `synchronization`: https://github.com/cyberbotics/webots/blob/master/docs/reference/robot.md
- [WB3] Webots user interface (run modes): https://github.com/cyberbotics/webots/blob/master/docs/guide/the-user-interface.md
- [U1] Unity `Time.maximumDeltaTime`: https://docs.unity.com/en-us/engine/current/script-reference/unityengine/time/maximumdeltatime
- [PX1] PX4 simulation (lockstep): https://docs.px4.io/main/en/simulation/

Local sources read (not public): Kinetic `robot/sim/src/com/kinetic/sim/KineticSim.java` and
`robot/src/com/kinetic/core/KineticCore.java` in the local Kinetic checkout; Queen Bee
`code/QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/queenbee/` (`robot/QueenBee.java`,
`subsystems/IntakeSubsystem.java`, `subsystems/VisionSubsystem.java`).
