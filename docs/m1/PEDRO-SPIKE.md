# M1 Pedro-on-JVM spike (ARCHITECTURE.md 6.4, M1-PLAN.md 5.1)

**Verdict: V1. Real Pedro (`com.pedropathing:core:3.0.1`) runs in every sim test, golden and hash tests included.**
No wall-time source that Queen Bee's configuration reaches changes a wheel power. `SimFollower` (G6) is not built.

Tests that hold this: `drive/PedroTimeSourcesTest`, `drive/PedroSpikeTest`, `drive/PedroHeadingInterpTest`,
`drive/PedroBridgeTest`, `sim/SimSquareTest`, `sim/SimStateHashTest`, `sim/TimingModesTest`.

## 1. Does the follower run on the JVM with no hardware map?

Yes. `PedroBridge.newFollower` builds `new Follower(PedroLocalizerShim, PedroDrivetrainShim, new Foresight(config))`.
Nothing touches the FTC SDK. Pedro's `PinpointLocalizer` and `Mecanum` are never built (AUTO-SPIN C1).

- `PedroSpikeTest` drives a 1.2 m square on both drive plants through `PedroRig`. That is Pedro alone on a
  `SimWorld`: localizer fed from the sim Pinpoint, writes landing 5 ms into each 20 ms loop, each leg ended by
  `LegEnd`. Result: full plant 1.4 mm and 0.1 deg; simple plant 1.0 mm and 0.0 deg.
- Pedro asked the localizer for no pose write and no reset (`poseRequests == 0`, `resetRequests == 0`).
- `SimSquareTest` runs the same square through the real `Robot` and `PedroBridge`, IDEAL and CHARGED, on both plants:

| Timing | Plant | Seed | Loops | End error |
|---|---|---|---|---|
| IDEAL | full | 11 | 398 | 2.8 mm, 0.02 deg |
| CHARGED | full | 12 | 537 | 1.9 mm, 0.0 deg |
| IDEAL | simple | 13 | 446 | 1.0 mm, 0.0 deg |
| CHARGED | simple | 14 | 663 | 1.6 mm, 0.05 deg |

The gate is 25 mm and 2 deg [est].

## 2. Every wall-time source in Pedro core 3.0.1

`PedroTimeSourcesTest.everyWallTimeCallInPedroCoreIsListed` scans every class in the jar for `System.nanoTime` or
`System.currentTimeMillis`. The found set must equal this list exactly, so a Pedro upgrade that adds or removes one
fails the build.

| Class | Wall-time use | Reached by Queen Bee? | Changes wheel powers? |
|---|---|---|---|
| `follower/Follower` | `update()` measures its own dt | **Avoided.** `PedroBridge` always calls `update(ctx.dtS)` with the logged dt; a source scan holds this | No |
| `utils/Timer` | `nanoTime` stopwatch. `Foresight` resets it on follow and hold, and reads it only in `timeoutCondition()` inside `calculateHold` | **Reached** | **No.** It only clears Foresight's `busy` flag, which feeds only `isBusy()`. The hold output depends on `useHoldScaling`, not on `busy`. `LegEnd` never reads `isBusy()` (source scans in `LegEndTest` and `PedroTimeSourcesTest`) |
| `controllers/PIDController` | constructor, `reset()`, `calculate(double, double)`, `calculate(double, double, double)`: dt from `nanoTime` (under 1 ms it returns `kP*e + kI*integral`) | **Not reached.** Queen Bee's Foresight config uses only `proportional`, `staticFeedforward`, and `proportionalFeedforward`, and `PiecewiseController` wraps only proportional ones | Would (I and D terms) |
| `controllers/Controller$TimedController` | the `integral(...)` and `derivative(...)` controllers: dt from `nanoTime` | **Not reached** (same rule) | Would |
| `localization/FusionLocalizer` | its predict step stamps readings with `nanoTime` | **Not reached.** The localizer is `PedroLocalizerShim` | Would |

**Empirical check** (`realPacingDoesNotChangeOneOutputBit`): the same 200-loop run, a 1 m diagonal leg with a quarter turn
followed by the end hold, is run twice:

- back to back;
- with real `Thread.sleep` pacing between loops: 2 to 4 ms, and 40 ms every 50th loop. That is past Pedro's 1 ms PID
  floor and past Foresight's hold timeout.

The four wheel powers match bit for bit on every loop.

**Negative control** (`aWallClockPidWouldBeSeen`): the same pair of runs with `headingFeedback = Controller.pid(4, 0,
0.4)` does differ. The check can therefore see a reached wall-time source.

**The rule that keeps V1 true:** `PedroBridge.applyTuning` may hold only proportional, static, and feedforward
controllers. A `Controller.pid`, `integral`, or `derivative` there would bring wall time into the wheel powers. The
pacing test would then fail, and the verdict would move to V2.

## 3. Verdict

**V1.** Real Pedro everywhere. Golden and hash tests run real Pedro (`SimStateHashTest`: same hash at 1x and at maximum
speed; `TimingModesTest`: CHARGED repeats bit for bit per seed). The run summary line names the follower as
`Pedro 3.0.1 (real, V1)`.

## 4. Pedro allocation (seeds LOG's `pedro-alloc.json`)

Measured in `PedroSpikeTest.pedroAllocationIsMeasured` with the ThreadMXBean, after a warm-up (desktop JVM 17):

| What | Bytes |
|---|---|
| per `follower.update(dt)` while following | about **6,000** (6,004 in the last run) |
| per path start (`Paths.line(...).linear(...)` plus `follow(path)`) | about **1,200** (1,224) |

The test only bounds these loosely (64 KB per update, 1 MB per start) as a gross regression check. The real ratchet
is LOG's `pedro-alloc.json` and `ZeroAllocTest`. Pedro allocates every update, so the match-mode zero-allocation rule
has to give Pedro's update its own allowance.

Two things are not measured here:
- ART allocation on the Control Hub [VERIFY in FL-01].
- GC pauses on the hub [MEASURE].

## 5. Heading interpolation on 3.0.1

`PedroHeadingInterpTest` (AUTO-SPIN.md 6.1):

- `linear(0, 90 deg)` gives 0 deg at the start, 45 deg at the midpoint, and 90 deg at the end.
- A 170 to -170 deg turn goes the short way.

It must pass again before any move past 3.0.1.

## 6. What the spike settled for `PedroBridge`

- **Single owner.** Only `PedroBridge` builds a follower in team main code (source scan). The sim rig calls the same
  `newFollower` factory.
- **Units and frame.** The shim feeds Pedro inches through `FieldFrames.toInches`, in the field frame, with the
  velocity in the field frame (`MotionState.ofVelocity`).
- **Wheel order.** The shim mixes like Pedro's `Mecanum` into `Ports` order (FL, BL, FR, BR, as `DriveOutputs`).
  `PedroBridge` copies the powers into `DriveOutputs`, so the write cache, the sim, and `TxCounter` all see them. A NaN
  from Pedro zeroes all four and latches `DRIVE_NAN` with source PEDRO (`PedroBridgeTest`).
- **Tuning [TUNE, M9 on Queen Bee].** The StarterBot's Foresight result is the base. On top of it:
  - `staticFeedforward(0.055)` summed into both translational controllers, just under the 0.06 dead zone, so the hold
    closes the last centimeters;
  - `maxBrakingPower = 0.5`.

  With the StarterBot values alone, the sim prototype overshot a leg by 68 mm and then stalled 19 mm short of the
  end. Both added values are sim-derived [est] and must be re-tuned with Pedro's tuners on the real robot.
- **Legs end on `LegEnd`:** within 12.7 mm and 1 deg, under 0.03 m/s and 0.05 rad/s, held 0.10 s, or a loop-clock time
  budget. Never `isBusy()`, `atParametricEnd()`, or a Pedro timeout.
