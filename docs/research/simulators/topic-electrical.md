# Topic: current, current limits, battery sag, brownout, fuses, and how simulators show them

Research for Queen Bee's desktop match sim and for Kinetic. Written 2026-12-11. This file sweeps across all the tools
(the per-tool files in this folder plus tools they did not cover) for one topic. It does not repeat what the tool files
already say in detail; it points to them and adds the comparison, the FTC numbers, and the recommendations.

Tags: [UNVERIFIED] = could not confirm in a primary source. [ANALYSIS] = my own math or judgment. [est] = estimate.
[secondary] = only seen in a search summary or a second-hand source, not read in the primary source.

---

## 0. Short answer

1. **Every serious tool uses the same motor equation** for current: stator current `I = (V_applied - w/Kv) / R`
   (WPILib, maple-sim, MoSim, FRS, ReCalc, Kinetic's sim). The battery-side current is
   `I_supply = I_stator * V_applied / V_bus` (power in equals power out). The difference between tools is only in
   (a) whether they track supply current at all, (b) how they model the battery, and (c) whether limits are modeled.
2. **Battery models come in four levels:** none (fixed 12 V: MoSim, xRC, virtual_robot); one resistor ("Rint": WPILib,
   ReCalc, maple-sim, Kinetic, FRS); resistor plus RC pairs (Thevenin: automotive and Simscape); and state-of-charge
   models (Shepherd and Tremblay, Simscape). FRC robot tools stop at Rint plus a small filter. That is enough for
   a 2.5-minute match if R is measured, not guessed.
3. **Current limits** are best modeled as a clamp on the applied voltage (or duty), solved in closed form: a linear
   band for a stator limit and a quadratic for a supply limit (FRS, MoSim, ReCalc all use this). It is exact, cheap,
   and needs no iteration.
4. **FTC is different from FRC in three ways that matter:** there is no settable hardware current limit on a REV hub
   motor port (only a thermal self-protect and a current *alert* flag); the battery is a 10-cell NiMH pack with a
   **20 A fuse** and much higher resistance than an FRC lead-acid battery; and the REV hubs signal low battery at
   **7 V**, with the SDK reporting that the hub is too low to run motors and servos.
5. **New, cheap finding for Queen Bee:** the REV hub's per-motor **over-current bit is inside the bulk read** (the
   FTC SDK reads it from the bulk cache), so a one-time `setCurrentAlert` at INIT gives a free per-loop "this motor
   is above X amps" flag without a per-motor current read. Per-motor current itself is not in the bulk read.
6. **Kinetic's sim already has a good Rint battery** (implicit Newton solve, hub wire resistance), but its default pack
   resistance (0.03 ohm) is likely several times too low for a NiMH FTC pack, and its brownout is a fault toggle, not
   something that falls out of the load. Both are easy to fix.

---

## 1. The physics every tool shares

### 1.1 Brushed DC motor (stator current)

From the datasheet (nominal voltage `V_n`, stall torque `T_s`, stall current `I_s`, free speed `w_f`, free current
`I_f`):

```
R  = V_n / I_s                       winding resistance (ohm)
Kt = T_s / I_s                       torque per amp (N*m/A)
Kv = w_f / (V_n - R * I_f)           speed per volt (rad/s per V)
I_stator = (V_applied - w / Kv) / R  current in the windings (A); w = motor shaft speed (rad/s)
T = Kt * I_stator                    (some tools subtract Kt * I_f * sign(w) as friction)
```

Source: WPILib `DCMotor` (v2026.2.1), `getCurrent(speed, voltage) = -1/Kv/R * speed + 1/R * voltage`,
https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpimath/src/main/java/edu/wpi/first/math/system/plant/DCMotor.java .
Kinetic's sim uses exactly the same three formulas (`MotorModel.java`, local repo
`Kinetic-Dashboard/robot/sim/src/com/kinetic/sim/physics/MotorModel.java`, and it subtracts `Kt * I_f * sign(w)` from torque).

**Kt and Kv do not agree on real datasheets.** In a perfect motor `Kt = 1/Kv`. Datasheet `Kt` comes from the stall
point and `Kv` from the free-speed point, so they differ. Two tools handle this explicitly:
- ReCalc computes shaft power as back-EMF times (stator current minus free current), because `Kt * I * w` can exceed
  100% efficiency near free speed when `Kt * Kv > 1`. Source: ReCalc `motor_curve_sim.h` comment,
  https://github.com/tervay/recalc/blob/main/wpilib/patches/wpilibc/wasm/motor_curve_sim.h
- MuJoCo's `dcmotor` takes both and uses the geometric mean `K = sqrt(Kt * Ke)`, with `Ke = 1/Kv`.
  Source: MuJoCo XML reference, `actuator/dcmotor`,
  https://github.com/google-deepmind/mujoco/blob/main/doc/XMLreference.rst

**goBILDA 5203 worked numbers [ANALYSIS].** All of Queen Bee's motors are 5203 Yellow Jackets with the same RS-555
motor. The bare (1:1) motor's sheet: 12 V, 6,000 rpm free, 1.47 kg*cm stall torque (0.144 N*m), 9.2 A stall,
0.25 A free [secondary: https://www.servocity.com/content/spec_sheets/5203-2402-0001_spec_sheet.pdf , via search].
The 312 rpm (19.2:1) version: 24.3 kg*cm (2.38 N*m), 9.2 A stall, 0.25 A free
(https://www.servocity.com/5203-series-yellow-jacket-planetary-gear-motor-19-2-1-ratio-24mm-length-8mm-rex-shaft-312-rpm-3-3-5v-encoder/ ,
[secondary]).

```
R  = 12 / 9.2               = 1.304 ohm
Kt = 0.144 / 9.2            = 0.0157 N*m/A
Kv = 628.3 / (12 - 0.33)    = 53.8 rad/s per V    (so 1/Kv = 0.0186 V*s/rad; Kt*Kv = 0.84)
Gearbox check: 2.38 N*m / 19.2 = 0.124 N*m at the motor, against 0.144 bare: the 19.2:1 gearbox keeps about 86%.
```

So a model built from the bare-motor sheet with a perfect gearbox overstates drive stall torque by about 14%.
Use per-ratio sheet numbers or, better, SysId-fitted `kS, kV, kA` (see `tool-wpilib-maple.md` section 2.5).

### 1.2 Supply current vs stator current

The motor controller is a switch. It chops the battery voltage at duty `d = V_applied / V_bus`. Power in equals power
out (ignoring switch losses), so:

```
V_bus * I_supply = V_applied * I_stator   ->   I_supply = d * I_stator
```

CTRE states this directly and gives the example of 80 A stator at 50% output being 40 A supply.
Source: https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/talonfx/improving-performance-with-current-limits.html
WPILib 2027 sims, maple-sim, and ReCalc all use it (see `tool-wpilib-maple.md` section 2.7; ReCalc `sim_util.h`
`SupplyCurrentFromStator`, which also keeps the sign so negative means regeneration,
https://github.com/tervay/recalc/blob/main/wpilib/patches/wpilibc/wasm/sim_util.h).

**Why it matters:** at stall with low duty, the motor can have high torque current while the battery barely notices.
A lift held against a hard stop at 0.2 power: stator current 0.2 * 13 / 1.304 = 2.0 A, supply current 0.4 A [ANALYSIS].
A full-power start from rest: stator = supply = about 9.2 A per motor (less after battery sag).

**One FTC caveat [UNVERIFIED].** `I_supply = d * I_stator` assumes the controller keeps current flowing during the
off part of each PWM cycle (synchronous or "brake" decay). If a REV hub port coasts during the off time (slow vs fast
decay), current can stop flowing part of each cycle at low duty, and both currents come out lower than the formula.
REV does not document the port's decay mode. Measure it once: hold a motor at stall at duty 0.25 and 0.5 and compare
the hub's `getCurrent` to `d * V / R`.

### 1.3 Battery: the Rint model and the implicit loop

```
V_bus = E - R_batt * sum(I_supply)          E = open-circuit voltage, R_batt = pack + fuse + switch + wires
```

The loop is implicit: `I_supply` depends on `V_bus` (the motors see `d * V_bus`), and `V_bus` depends on `I_supply`.
Tools handle it three ways:

| Approach | Who | Cost | Weakness |
|---|---|---|---|
| Use last step's voltage (one-step lag) | WPILib `BatterySim` + `RoboRioSim.setVInVoltage` (voltage applies next loop) | Free | At 20 ms steps, a big current step is one loop late; can ring if `R_batt * dI/dV` is large |
| Low-pass the current or voltage | FRS (20 ms lag on current), maple-sim (50-sample moving average of supply current at 4 ms = 0.2 s), ReCalc (single-pole IIR on voltage, time constant 0.1 s) | Free | Smooths away real fast sag; the filter time constant is a made-up parameter, not physics |
| Solve the loop exactly each step | Kinetic `BatteryModel.solve`: Newton on `f(v) = v - E + R * I(v)` (motor load is linear in volts, so one pass lands on the answer; 8 passes max) | A few multiplies per motor | None at these sizes |

Sources: WPILib `BatterySim` (default `E = 12 V`, `R = 0.02 ohm`, clamp at 0)
https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/simulation/BatterySim.java ;
ReCalc `elevator_sim.h` (IIR filter, 0.1 ms sim step, energy integral `sum(I_supply * V_bus * dt)`)
https://github.com/tervay/recalc/blob/main/wpilib/patches/wpilibc/wasm/elevator_sim.h and `app/routes/linear.tsx`
(defaults: 80 A stator, 60 A supply, 12 V, 0.015 ohm, filter 0.1 s); maple-sim and FRS from `tool-wpilib-maple.md`
2.7 and `tool-frs.md` 2.1; Kinetic from the local repo `robot/sim/src/com/kinetic/sim/physics/BatteryModel.java`.

Kinetic's comment notes that a plain fixed-point update oscillates once `R_batt` times the motors' current slope
passes about 1 (about 0.3 ohm with four motors near stall). With NiMH resistances (section 3) Queen Bee is close to that
range, so **use the exact solve, not the lagged one** [ANALYSIS].

---

## 2. Current limits: how each vendor and tool models them

### 2.1 CTRE (Talon FX, Phoenix 6)

- **Stator limit** caps torque (wheel slip, hard stops, heat) and also caps supply current. **Supply limit** caps
  battery current. If the supply limiter has been active for `SupplyCurrentLowerTime`, the limit drops to
  `SupplyCurrentLowerLimit` until supply current falls below it (to keep breakers from tripping).
  https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/talonfx/improving-performance-with-current-limits.html
- **Defaults** (both enabled): stator 120 A; supply 70 A; lower limit 40 A after 1.0 s.
  https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/configs/CurrentLimitsConfigs.html
- CTRE's slip-current method: robot on carpet against a wall, raise voltage slowly, watch for velocity becoming
  nonzero while stator current drops; set the stator limit below that (their example slips at about 130 A).
- **In simulation:** Phoenix 6 computes supply and torque current itself (`TalonFXSimState.getSupplyCurrent`,
  `getTorqueCurrent`), clamps the supply voltage you give it to at least 4 V, and its docs say PID and current limits
  only behave right if you feed rotor position and velocity back each step. The internal equations are closed.
  https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/sim/TalonFXSimState.html ,
  https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/simulation/simulation-intro.html

### 2.2 REV (SPARK MAX and Flex)

- **Smart current limit** holds a constant phase (stator) current. Parameters: stall limit (default 80 A) below a set
  RPM (default 10,000, which disables the taper), dropping linearly to the free limit (default 20 A) at free speed.
- **Secondary limit ("current chop")**: if the bridge sees a current above `kCurrentChop` (default 115 A, max 125),
  it switches off for `kCurrentChopCycles` PWM cycles of 50 microseconds, braking meanwhile.
  https://docs.revrobotics.com/brushless/spark-max/parameters
- REV says smart limiting adjusts output to keep phase current constant [secondary, REV FAQ via search:
  https://docs.revrobotics.com/brushless/faq]. A Chief Delphi document notes REV has no separate supply limit, so the
  stator-style smart limit is the only one [secondary].
- **In simulation:** `SparkSim` runs REV's ported smart current limit and voltage compensation algorithms; the page
  does not say whether the secondary limit is simulated. https://docs.revrobotics.com/revlib/spark/sim/revlib-simulation-feature-overview

### 2.3 Closed-form duty clamps (FRS, MoSim, ReCalc)

With back-EMF `e = w / Kv`, bus voltage `V`, duty `d`:

```
Stator limit:   |d*V - e| <= I_s * R            ->   (e - I_s*R)/V  <=  d  <=  (e + I_s*R)/V
Supply limit:   d * (d*V - e)/R <= I_sup        ->   d <= (e + sqrt(e^2 + 4*V*R*I_sup)) / (2V)
                                                     d >= (e - sqrt(e^2 + 4*V*R*I_sup)) / (2V)
Applied duty = clamp(requested, max of the lower bounds, min of the upper bounds), then clamp to [-1, 1].
```

ReCalc writes the same thing in volts (`V_applied^2 - e*V_applied - I_sup*R*V_bus <= 0`),
https://github.com/tervay/recalc/blob/main/wpilib/patches/wpilibc/wasm/sim_util.h . FRS: `tool-frs.md` 2.1.
MoSim solves the supply limit as the largest stator current allowed: `tool-mosim.md` section 3.

**maple-sim** is cruder: if predicted current is over 1.2 times the limit, it sets `V = w/Kv + R*I_limit`
(`tool-wpilib-maple.md` 2.7). The 20% dead zone lets current overshoot the limit.

**Why closed form wins [ANALYSIS]:** it is exact for the motor model, costs a square root, has no tolerance band, and
is the same math a real controller's limiter converges to. It is also the right shape for an FTC *software* limit,
because the robot has all the inputs (command, bulk-read velocity, filtered battery voltage).

**FTC example [ANALYSIS]:** lift motor (5203, R = 1.304 ohm) pushing a hard stop (e = 0), software stator limit 5 A,
bus 13 V: `d <= 5 * 1.304 / 13 = 0.50`. At 1,000 motor rpm (e = 1.95 V): `d <= (1.95 + 6.52)/13 = 0.65`. The limit
loosens as the motor speeds up, which is what a stator limit should do.

### 2.4 FTC hardware: what a REV hub port actually does

- **Ratings:** Control Hub and Expansion Hub motor ports: 10 A continuous, 20 A absolute maximum (limited by the
  battery fuse). Outputs "self protect" near their thermal limit; no settable limit. Input range 8 to 15 V.
  https://docs.revrobotics.com/duo-control/control-system-overview/control-hub-basics ,
  https://docs.revrobotics.com/duo-control/control-system-overview/expansion-hub-basics
- **Current alert, not a limit:** `DcMotorEx.setCurrentAlert(amps)` sets a threshold; `isOverCurrent()` is true above
  it. The SDK writes the threshold once (`LynxSetMotorChannelCurrentAlertLevelCommand`, in mA) and reads
  `isOverCurrent` **from the bulk-read cache** when caching is on. The bulk response has one status byte: bit `m` is
  over-current for motor `m`, bit `m+4` is at-target. It has no per-motor current value.
  https://javadoc.io/static/org.firstinspires.ftc/RobotCore/10.1.0/com/qualcomm/robotcore/hardware/DcMotorEx.html ,
  https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/lynx/LynxDcMotorController.java
  (`isMotorOverCurrent` uses `recordBulkCachingCommandIntent`),
  https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/lynx/commands/core/LynxGetBulkInputDataResponse.java
- **Per-motor current, hub current, and battery voltage are separate ADC reads** (one hub command each): channels for
  each motor's current, total battery current, GPIO, I2C, and servo current, the 5 V rail, the battery monitor, and
  hub temperature. `LynxVoltageSensor.getVoltage()` is one such read.
  https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/lynx/commands/core/LynxGetADCCommand.java ,
  https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/lynx/LynxVoltageSensor.java
- **Software limits in FTC:** I found no FTC library (FTCLib, SolversLib, NextFTC, Pedro, Road Runner) with a modeled
  stator or supply limit; teams use voltage compensation and slew limits instead [UNVERIFIED: one search; no hit].

---

## 3. Batteries: numbers and models

### 3.1 FRC lead-acid (for comparison)

- 12 V 18 Ah SLA. Internal resistance: ideal under 0.015 ohm, manufacturer spec 0.011 ohm, retire above 0.020 ohm.
  Fully charged open-circuit 12.7 to 13.5 V. Can briefly supply over 180 A.
  https://docs.wpilib.org/en/stable/docs/hardware/hardware-basics/robot-battery.html
- WPILib's brownout article: NP18-12 at 54 A stays above 7 V for over 6 minutes; 240 A for more than a second or two
  likely causes trouble; it suggests a 180 A sustained power budget.
  https://docs.wpilib.org/en/stable/docs/software/roborio-info/roborio-brownouts.html

### 3.2 FTC NiMH (what Queen Bee runs on)

- Three legal packs (TETRIX MAX, Matrix/goBILDA, REV Slim), all 12 V 3000 mAh NiMH with an attached **20 A ATM
  blade fuse**. Expect 200 to 300 cycles before internal resistance justifies replacement. Main power wires at least
  18 AWG. https://ftc-docs.firstinspires.org/tech_tips/tech-tips/tech-tip-battery-care/tech-tip-battery-care.html
- REV Slim: 10 cells, 3000 mAh, inline 20 A ATM fuse; cells rated 10C (30 A) but the fuse limits to 20 A; 567 g.
  https://www.revrobotics.com/rev-31-1302/
- **Internal resistance:** no vendor publishes a new-pack value. goBILDA's Battery Health Analyzer reports IR in
  milliohms and suggests retiring packs above 200 mOhm (low-power robots), 160 (average), or 130 (high power draw).
  https://www.gobilda.com/12v-battery-health-analyzer-nimh-3000mah/
  So healthy FTC packs are on the order of 0.05 to 0.13 ohm **[est, UNVERIFIED: measure]**, which is 5 to 10 times an
  FRC battery. Wiring adds more: 18 AWG copper is about 0.021 ohm per meter of wire, for a single conductor at 20 °C
  (standard AWG table, https://en.wikipedia.org/wiki/American_wire_gauge). Double it for a supply-and-return run:
  1 m of two-wire cable is about 0.042 ohm round trip [calc]. The sag table in section 6 uses lumped totals (pack plus
  wiring), not this per-meter figure, so it does not change; but Kinetic's 0.02 ohm per hub wire matches only about
  0.5 m of 18 AWG cable counted both ways [calc].
- Kinetic's sim default is `E = 13.0 V`, `R = 0.03 ohm` (pack, fuse, and switch) plus 0.02 ohm per hub wire, both
  marked as estimates in the code. Against the goBILDA thresholds, **0.03 ohm is probably 2 to 4 times too low**
  [ANALYSIS]. That makes Kinetic's sim too optimistic about sag.

### 3.3 Model levels beyond Rint

| Model | Equation | Captures | Used by |
|---|---|---|---|
| Rint | `V = E - R*I` | Instant sag | WPILib, ReCalc, maple-sim, Kinetic, FRS |
| Rint + drain | `E = E0 - k * Ah_used` | Slow fade over a match | FRS (0.06 V per Ah, presets fresh 12.9 V/0.015 ohm, used 12.5/0.023, tired 12.15/0.029), `tool-frs.md` 2.1 |
| Thevenin (1 or 2 RC) | `V = E(SOC) - R0*I - V1`, `dV1/dt = I/C1 - V1/(R1*C1)` | Extra sag that builds over seconds of pushing, and recovery after | Automotive 12 V lead-acid models use 2 RC blocks (SAE 2017-01-1211, https://www.epa.gov/sites/production/files/2017-06/documents/sae-2017-01-1211-modeling-validation-of-12v-lead-acid-battery-for-stop-start-technology.pdf) [secondary]; Simscape Battery block allows 0 to 5 RC sections |
| SOC-shaped OCV | Simscape: `V = V0*SOC / (1 - beta*(1 - SOC))`, plus fade with cycle count (`R0` grows as `1 + k2*sqrt(N)`) and thermal terms | Low-charge cliff, aging | https://www.mathworks.com/help/sps/ref/battery.html |
| Shepherd / Tremblay generic | Polarization term that grows as charge runs out, plus an exponential zone near full; one form each for lead-acid, NiCd, NiMH, Li-ion; filtered current in the polarization term | Whole discharge curve from 3 datasheet points | Tremblay, Dessaint, Dekkiche, IEEE VPPC 2007 (via https://citelec.vub.ac.be/EVS24/files/proceedings/EVS-24-2230080.pdf) [secondary: exact NiMH form not read] |

**What fits a 2.5-minute FTC match [ANALYSIS]:** Rint plus one RC pair plus a linear drain. A 3000 mAh pack that
averages 10 A for 150 s uses 0.42 Ah (14%), so the slow fade is real but small; the RC pair matters for 2 to 5 second
pushing fights and for flywheel spin-up right after a drive burst. A Shepherd curve is overkill unless the team runs
packs flat.

### 3.4 Estimating battery resistance online (ArduPilot)

ArduPilot's battery monitor estimates resistance in flight from voltage and current it already measures (GPL-3.0;
idea only). Each update:

```
alpha_f = clamp(dt / (dt + 0.5 s), 0, 0.5)                       filter on voltage and current
alpha_R = min(1, 0.1 * |I - I_filt| / I_max_seen)                learn faster on bigger current steps
R_est   = -(V - V_filt) / (I - I_filt)                            if positive: R = R*(1 - alpha_R) + R_est*alpha_R
R       = min(R, (V_ref - V)/(I - I_ref))                         V_ref, I_ref = highest-voltage sample seen
V_rest  = V + I * R                                               "voltage without sag"
```

https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_BattMonitor/AP_BattMonitor_Backend.cpp (function
`update_resistance_estimate`; constants `AP_BATT_MONITOR_RES_EST_TC_1 = 0.5`, `_TC_2 = 0.1` in `AP_BattMonitor.h`).

The same idea, battery-aware load limiting from `V_sys = V_oc - R_bat * I_sys`, appears in an FRC Chief Delphi deck that
predicts bus voltage from commanded current and scales the drivetrain down until the prediction is above brownout
(deck: https://www.chiefdelphi.com/uploads/default/original/3X/4/4/4471663f1238c99aa13be9e3389842693f6da3b2.pdf ;
[secondary]: I could not read the PDF text, only a search summary; author attribution to team 1736 is unconfirmed).

---

## 4. Brownout thresholds

| Device | Threshold | What happens | Recovery | Source |
|---|---|---|---|---|
| roboRIO 1 and 2, stage 1 | 6.8 V | 6 V PWM rail starts to drop | | WPILib brownout doc (below) |
| roboRIO 1, stage 2 | 6.3 V (fixed) | PWM, user rails, relays, GPIO off; CAN motor controllers get a disable; pneumatics off; DS shows "Voltage Brownout", logs it | Above 7.5 V | https://docs.wpilib.org/en/stable/docs/software/roborio-info/roborio-brownouts.html |
| roboRIO 2, stage 2 | 6.75 V default, settable (`RobotController.setBrownoutVoltage`) | Same | Above 7.5 V | Same |
| roboRIO, stage 3 | 4.5 V (may be lower, load dependent) | May black out | Boots again above 4.65 V | Same |
| REV Control Hub and Expansion Hub | **7 V** | LED blinks orange; the hub sets a "battery low" status bit; the SDK warns that the hub's battery is too low to run motors and servos | Clears once above 7 V (no stated hysteresis or hold time) | https://docs.revrobotics.com/duo-control/troubleshooting-the-control-system/led-blink-codes ; SDK `LynxModuleWarningManager` and `LynxGetModuleStatusResponse.bitBatteryLow`, https://github.com/OpenFTC/Extracted-RC/blob/master/Hardware/src/main/java/com/qualcomm/hardware/lynx/LynxModuleWarningManager.java |
| REV hubs, rated minimum | 8 V | Below the rated operating range | | REV hub basics pages (section 2.4) |
| REV hub reset | [UNVERIFIED] | The SDK reports a "module reset" during an OpMode (encoders and hub state lost) | Re-init | `LynxModuleWarningManager.reportModuleReset` |
| Kinetic app rule | 9 V minimum while code runs = "possible brownout" | App fault chip | Manual clear | local repo `app/src/robot/powerLimits.ts` (`BROWNOUT_V = 9`) |

That FTC hubs actually stop driving motors below 7 V is my reading of the SDK's warning text plus the LED doc, not
a REV statement [inferred]. Whether a hub *resets* at some lower voltage, and at what voltage, is undocumented.

**How sims copy brownout:** FRS runs a state machine (enter below 6.75 V, hold at least 60 ms, exit at 7.5 V or more,
count a new event only after 1 s) and caps load current meanwhile (`tool-frs.md` 2.1). maple-sim clamps the bus at the
brownout voltage and prints an error (`tool-wpilib-maple.md` 2.7). Kinetic's sim has a `brownout` **fault toggle**
that forces a hub's input reading to 8.5 V for 1.5 s (`KineticSim.java`, `BROWNOUT_V = 8.5, BROWNOUT_SEC = 1.5`);
it does not arise from load and does not cut motor output. None of the FTC sims (`tool-ftc-sims.md`) model battery or
brownout at all.

---

## 5. Breakers and fuses

- **FRC:** 120 A main breaker and 40 A (and smaller) auto-resetting thermal breakers. A thermal breaker trips when a
  bimetal strip heats, so trip time falls as current rises (a time-current curve). One generic 40 A auto-reset thermal
  breaker table: 150% trips within 1 hour, 200% in 5 to 35 s [secondary, Carling catalog via search; not the FRC part].
  CTRE's supply "lower limit after a time" exists to stay under breaker curves (section 2.1). **No FRC simulator I
  found models breaker heating or trips.**
- **FTC:** the 20 A ATM fuse is the only overcurrent part between the battery and the hubs. Blade fuses of this
  class open at 135% of rating in 0.75 s to many minutes and at 200% in 0.15 to 5 s [secondary: Bussmann ATM-LP and
  Littelfuse low-profile mini tables via search; the standard ATM table was not read]. The wide spread is real:
  fuses are not precise timers.
- **A simple fuse or breaker model [ANALYSIS]:** a heat accumulator `H += (I^2 - I_rated^2) * dt`, floored at 0 (it
  cools when current is under the rating), "trip" when `H > H_trip`. Time to trip at `k` times rating is
  `H_trip / ((k^2 - 1) * I_rated^2)`. Fitting 200% to 1 s gives `H_trip = 1,200 A^2*s` for a 20 A fuse, which then
  predicts 3.6 s at 135%, inside the datasheet band. Use it as a **stress gauge** (percent of `H_trip`), not as a
  promise that the fuse will or will not open.

**Why the fuse matters for Queen Bee [ANALYSIS]:** four 5203 drive motors at stall draw about 9.2 A each from a stiff
supply. With battery sag (section 6) a full-power pushing match puts roughly 25 to 35 A through a 20 A fuse, that is
125% to 175% of rating, for as long as the push lasts. That is inside the region where the fuse can open in seconds.
The 20 A fuse, not the hubs, is the robot's real supply limit.

---

## 6. Worked FTC sag numbers for Queen Bee [ANALYSIS]

Motors: 4 drive (5203 312 rpm), flywheel (5203 1:1), lift (13.7:1), intake (5.2:1), indexer (3.7:1); all R = 1.304 ohm
(`../../design/notes-qb-data.md` section 12). Open-circuit `E = 13.0 V` [est]. At stall with full power, each motor
draws `V_bus / R`, so `V_bus = E / (1 + N * R_batt / R)` for N motors at stall.

| Case | R_batt = 0.05 ohm (Kinetic default total) | 0.13 ohm (goBILDA "high power" retire line) | 0.20 ohm (worn pack plus wiring) |
|---|---|---|---|
| 4 drive motors at stall (pushing) | 11.3 V, 34.6 A | 9.3 V, 28.5 A | 8.1 V, 24.7 A |
| Drive start + flywheel start + lift half (5.5 stall-equivalents) | 10.7 V, 45.3 A | 8.4 V, 35.4 A | 7.1 V, 29.7 A |
| All 8 at stall (worst case) | 10.0 V, 61 A | 7.2 V, 44 A | 5.8 V, 36 A (below the 7 V hub cutoff) |

What the table says:
- With a realistic pack, **a hard push plus a flywheel spin-up lands near the hubs' 8 V rated minimum**, and a worn pack
  reaches the 7 V cutoff. A sim with 0.05 ohm would never show it.
- The fuse sees 125% to 300% of rating in these bursts. Bursts are short (spin-up is about 1 s), so the risk is in
  long pushes, not in shots.
- Torque falls with voltage: with the same E = 13.0 V used for the table, a push at 9.3 V has about 72% (71.5%) of
  the stall torque the motors would have at 13.0 V [calc]. Drive pushing force and flywheel
  spin-up time both depend on battery health; the sim should show that spread.

---

## 7. How tools show current and power

| Tool | What it shows |
|---|---|
| FRC Driver Station and log viewer | Battery voltage, 12 V fault count, brownouts as a bright orange line in the DS log (WPILib brownout doc) |
| CTRE Tuner X | Live plots of stator current against velocity (used for the slip test) |
| AdvantageScope | Whatever is logged (motor currents, PDH channels, battery voltage) on line graphs; no model of its own (`tool-advantagescope.md`) |
| ReCalc | Motor-curve charts from a WPILib sim compiled to WebAssembly: stator current, supply current, torque, applied voltage, and efficiency from stall to free speed at a chosen voltage, stator limit, and supply limit; linear and flywheel calculators add battery resistance, voltage filter, and energy used (https://github.com/tervay/recalc , MIT) |
| FRS Simulator | "Driver practice" toggles for brownout and battery state, a per-robot push stat at 60 A per motor (`tool-frs.md`) |
| Kinetic | Hub cards: input voltage, minimum since INIT, motor current bars scaled to 10 A, an 8 A default motor warning, a 9 V "possible brownout" fault, an over-current fault on two readings in a row, a Device Tester current guard (local repo `app/src/robot/powerLimits.ts`, `hubs.ts`) |
| MoSim, xRC, frc2026sim, virtual_robot, FTCSim, VRS | Nothing: fixed voltage, no current (tool files) |

---

## 8. Comparison: approach, accuracy, cost, limits

| Approach | Accuracy (my judgment) | Cost per step | Main limits |
|---|---|---|---|
| Fixed 12 V, no current | Poor; hides every power problem | 0 | Cannot test brownout, fuse, or voltage compensation |
| Stator current only (WPILib 2026 `getCurrentDraw`) | Right torque, wrong battery load at low duty | 1 multiply per motor | Overstates supply current at low duty |
| Stator + supply, Rint, lagged voltage | Good if R is measured | Tiny | One-step lag; can ring with high R |
| Stator + supply, Rint, exact solve (Kinetic) | Good if R is measured | Tiny | Still no slow sag or recovery |
| + 1 RC pair + linear drain | Better for multi-second pushes | Tiny | Needs a step test to fit R1 and C1 |
| + SOC curve (Simscape, Shepherd/Tremblay) | Best over a full discharge | Small | Needs discharge curves; FTC packs not characterized |
| Closed-form current limit clamps | Exact for the motor model | 1 square root | Only as good as R, Kv, and the PWM decay assumption |
| Vendor device sims (Phoenix 6, SparkSim) | Matches firmware behavior | Vendor library | FRC only; closed source |
| Fuse/breaker I^2t accumulator | Order of magnitude | Tiny | Real parts have wide tolerance |
| Motor thermal (MuJoCo: lumped winding temperature, resistance rising with temperature) | Matters for stalls longer than tens of seconds | Tiny | Needs thermal resistance and capacitance per motor |

On thermal: MuJoCo's `dcmotor` has an optional thermal state (thermal resistance, capacitance, time constant,
temperature coefficient, reference and ambient temperature) and an optional inductance state; with both off the current
is algebraic. https://github.com/google-deepmind/mujoco/blob/main/doc/XMLreference.rst . Copper's resistance rises
0.393% per degree C (https://copper.org/publications/newsletters/innovations/2001/08/intro_fac.php [secondary]), so a
winding 50 C above room temperature has about 20% more resistance and about 17% less stall current and torque
[ANALYSIS]. For FTC matches this is a "late in a pushing match" effect, not a first-order one.

On inductance: a small brushed motor's electrical time constant `L/R` is short compared with a 20 ms loop, so every
robot tool drops it [ANALYSIS; L for the RS-555 is not published].

---

## 9. What best fits (a): Queen Bee's FTC desktop match sim running real Java code

Ranked. Each is small.

1. **One shared `PowerModel` (pure Java, no SDK) used by both the robot and the sim.**
   Inputs: each motor's command, bulk-read velocity, and the filtered battery voltage. Outputs: stator and supply
   current per motor, total current, predicted bus voltage. On the robot it is a **virtual current sensor**, because
   Queen Bee's rule is no per-motor current reads in match OpModes (`../../design/ARCHITECTURE.md` section 5). In the
   sim the same class, fed with the true plant state, is the plant's electrical side. One code path, so the sim
   and the robot cannot disagree (the house rule from `notes-practice-shooting.md`).
2. **Battery plant: Rint plus one RC pair plus a linear drain, solved exactly each physics substep** (reuse Kinetic's
   Newton solve). Parameters come from a measured step test (item 9), with three seeded presets (fresh, used, tired)
   like FRS. Pick a preset per match from the match seed.
3. **Hub behavior below 7 V:** the sim hub sets the battery-low status, zeroes motor and servo outputs while below 7 V,
   and raises the SDK's low-battery warning; it recovers above 7 V. Add a hub-reset fault at a lower, configurable
   voltage [UNVERIFIED value] that zeroes that hub's encoder counts, because the Through Bore on `frontLeft`'s port
   loses its zero on a Control Hub reset (`ARCHITECTURE.md` section 6).
4. **Over-current bit in the sim's bulk data:** set when `|I_stator|` is above the alert level the code set. Then use
   it on the robot: `setCurrentAlert` once at INIT and read `isOverCurrent` from the bulk cache each loop. This is free
   and would let jam and stall detection use current again. **This conflicts with the current rule** that jam and stall
   detection use encoder velocity only; the rule was written because current is not in the bulk read, and the
   over-current bit is. Propose it to the user as an option, not a change.
5. **Fuse stress gauge:** the I^2t accumulator from section 5, logged every loop. A JUnit match regression fails if any
   scripted match goes over, say, 80% of `H_trip` [est threshold].
6. **Same voltage cadence as the robot:** read battery voltage on the same tick schedule (every 10th tick, 0.5 s
   low-pass, `arch-perf-first.md` section 5) so the sim shows the same lag in voltage compensation that the robot has.
7. **Software current limits via the closed-form duty clamps** (section 2.3) for the lift at its hard stops, the
   intake and indexer on jams, and optionally the drive (a traction and fuse limit). Same function on robot and sim.
8. **A power arbiter (optional, later):** before writing outputs, predict `V_bus` with `PowerModel`; if it is under a
   floor (for example 8.5 V [est]), scale low-priority outputs down by bisection (12 steps, like MoSim's braking
   search) in a fixed priority order (intake and indexer first, then drive; never the flywheel during a shot). Test it
   in the sim with the tired-battery preset.
9. **Measure before trusting any of it** (Robot Check OpMode, current reads allowed there):
   - Battery: stall the four drive motors against a wall at duty 0.25 and then 0.5 for 0.5 s each, reading
     `getInputVoltage` and the hub's total `getCurrent` as fast as possible. Fit `V = E - R*I` (slope) and the slow
     recovery after release (RC pair). Repeat for each team battery and log it with a battery ID (the 4206 idea in
     `tool-frc4206.md`).
   - Motor R and the PWM decay question: hold one motor at stall at two duties; compare hub motor current with
     `d*V/R`.
   - Fuse and hub wire drop: compare the two hubs' input voltages under load (Kinetic already flags a 0.5 V gap).
10. **Optional thermal state** for the lift and intake motors only, if long stalls show up in testing.

What not to copy: the fixed 12 V of MoSim and virtual_robot; WPILib's 0.02 ohm default (an FRC lead-acid number);
maple-sim's 20% limit dead zone; FRS's mechanism speed share `V/12` shortcut (use the motor model instead).

---

## 10. What best fits (b): Kinetic's dashboard and simulator

These are written as generic requests any FTC team could use (Kinetic's team-agnostic rule).

1. **Re-default the sim battery after a measurement.** Change `BatteryModel.DEFAULT_INTERNAL_OHMS` from 0.03 to the
   measured value (likely 0.08 to 0.15 ohm [est]) and add an RC pair and a drain term. Offer presets (fresh, used,
   tired) as a sim option.
2. **Make brownout emergent in the sim:** hub input under 7 V zeroes that hub's outputs and sets the low-battery
   warning; keep the existing fault toggle for UI audits.
3. **Power page or widget:** per motor, modeled stator and supply current next to measured current (when sampled);
   battery voltage raw and filtered; predicted bus voltage; lines at 9 V (Kinetic's brownout sign), 8 V (hub minimum),
   and 7 V (hub cutoff); a fuse stress gauge (I^2t percent of a 20 A fuse); energy used in Wh this run.
4. **Battery health card:** an online resistance estimate (ArduPilot-style, section 3.4) from the hub's input voltage
   and total current whenever hub sampling is on, plus a dedicated "battery step test" in Robot health that runs the
   measurement in section 9 item 9 and stores R per battery ID. A trend per battery over the season tells the team
   when to retire it, using the goBILDA thresholds (130, 160, 200 mOhm) as default lines.
5. **Motor curve view (ReCalc-style):** for any catalog motor, at a chosen voltage and software stator and supply
   limits, plot stator current, supply current, torque, and efficiency from stall to free speed. Use it in mechanism
   tuning to preview what a duty cap does.
6. **Over-current bit as a free signal:** document `setCurrentAlert` plus bulk-cached `isOverCurrent` as the
   match-safe current check, and show the bit per motor in the hub card (Kinetic already raises an over-current fault
   from current readings).
7. **Publish the electrical plants in the sim kit** (Kinetic gap G15 in `arch-kinetic-native.md`): `MotorModel`,
   `BatteryModel` with the exact solve, the duty clamps, and the fuse accumulator, so a team's own match sim uses the
   same math as Kinetic's sim.
8. **Recordings:** store battery ID, measured R, and resting voltage with every recording, so shot and drive results
   can be compared across batteries.

---

## 11. Open items

- REV hub port PWM decay mode (affects `I_supply = d * I_stator` at low duty). Measure.
- Whether hubs stop motors exactly at 7 V, with what hysteresis or hold time, and at what voltage a hub resets.
- Whether the Control Hub's own battery current reading includes current passed through to the Expansion Hub
  (depends on wiring; [UNVERIFIED]).
- Real internal resistance of new and used FTC NiMH packs; the Chief Delphi FTC battery study PDF
  (https://www.chiefdelphi.com/uploads/default/original/3X/8/7/87bc358b85c6a6572d698330119e0600ac56d6db.pdf) could not
  be read as text, so its numbers are not used here.
- Standard ATM 20 A time-current table (only related families were seen).
- Whether REV's secondary (chop) limit is simulated in `SparkSim`, and Phoenix 6's internal current equations (closed).
- How long a single ADC read (voltage or current) takes on the Control Hub; Queen Bee's timing table assumes about
  0.1 ms for battery voltage in INIT (`TEST-PLAN.md`), which should be checked with the loop-time harness.

---

## 12. Sources

Primary (read):
- WPILib brownout: https://docs.wpilib.org/en/stable/docs/software/roborio-info/roborio-brownouts.html and latest
  source text https://docs.wpilib.org/en/latest/_sources/docs/software/systemcore-info/roborio-brownouts.rst.txt
- WPILib battery basics: https://docs.wpilib.org/en/stable/docs/hardware/hardware-basics/robot-battery.html
- WPILib `BatterySim` and `DCMotor` v2026.2.1: https://github.com/wpilibsuite/allwpilib/tree/v2026.2.1
- CTRE current limits: https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/talonfx/improving-performance-with-current-limits.html
- CTRE `CurrentLimitsConfigs`: https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/configs/CurrentLimitsConfigs.html
- CTRE `TalonFXSimState`: https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/sim/TalonFXSimState.html
- CTRE sim intro: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/simulation/simulation-intro.html
- REV SPARK MAX parameters: https://docs.revrobotics.com/brushless/spark-max/parameters
- REV sim overview: https://docs.revrobotics.com/revlib/spark/sim/revlib-simulation-feature-overview
- REV Control Hub specs: https://docs.revrobotics.com/duo-control/control-system-overview/control-hub-basics
- REV Expansion Hub specs: https://docs.revrobotics.com/duo-control/control-system-overview/expansion-hub-basics
- REV LED codes (7 V): https://docs.revrobotics.com/duo-control/troubleshooting-the-control-system/led-blink-codes
- REV Slim battery: https://www.revrobotics.com/rev-31-1302/
- FTC battery care: https://ftc-docs.firstinspires.org/tech_tips/tech-tips/tech-tip-battery-care/tech-tip-battery-care.html
- goBILDA battery analyzer: https://www.gobilda.com/12v-battery-health-analyzer-nimh-3000mah/
- FTC SDK (OpenFTC Extracted-RC): `LynxDcMotorController.java`, `LynxGetBulkInputDataResponse.java`,
  `LynxGetADCCommand.java`, `LynxVoltageSensor.java`, `LynxModule.java`, `LynxModuleWarningManager.java`,
  `LynxGetModuleStatusResponse.java`, `LynxSetMotorChannelCurrentAlertLevelCommand.java`, under
  https://github.com/OpenFTC/Extracted-RC/tree/master/Hardware/src/main/java/com/qualcomm/hardware/lynx
- `DcMotorEx` javadoc: https://javadoc.io/static/org.firstinspires.ftc/RobotCore/10.1.0/com/qualcomm/robotcore/hardware/DcMotorEx.html
- ReCalc (MIT): https://github.com/tervay/recalc (`sim_util.h`, `motor_curve_sim.h`, `elevator_sim.h`, `battery_sim.h`,
  `app/lib/math/batterySim.ts`, `app/routes/linear.tsx`)
- ArduPilot battery resistance estimate (GPL-3.0, idea only):
  https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_BattMonitor/AP_BattMonitor_Backend.cpp
- MuJoCo `dcmotor`: https://github.com/google-deepmind/mujoco/blob/main/doc/XMLreference.rst
- Simscape Battery block: https://www.mathworks.com/help/sps/ref/battery.html
- Kinetic (local repo, commit 4049688): `robot/sim/src/com/kinetic/sim/physics/BatteryModel.java`, `MotorModel.java`,
  `robot/sim/src/com/kinetic/sim/KineticSim.java`, `app/src/robot/powerLimits.ts`, `app/src/robot/hubs.ts`

Secondary (search summaries only):
- goBILDA 5203 spec sheets via ServoCity listings (stall torque, stall and free current).
- Blade fuse opening times (Bussmann ATM-LP, Littelfuse low-profile mini) and the Carling thermal breaker table.
- REV FAQ on smart current limit; Chief Delphi decks on battery load limiting and FRC battery testing.
- Tremblay generic battery model (EVS24 paper) and the SAE lead-acid 2-RC model.
- Copper temperature coefficient (copper.org).

Per-tool files used for the comparison: `tool-frs.md`, `tool-mosim.md`, `tool-wpilib-maple.md`, `tool-vendor-sim.md`,
`tool-ftc-sims.md`, `tool-advantagescope.md`, `tool-frc4206.md`, `tool-path-tools.md`, `tool-xrc.md`,
`tool-frc2026sim.md` (all in this folder).
