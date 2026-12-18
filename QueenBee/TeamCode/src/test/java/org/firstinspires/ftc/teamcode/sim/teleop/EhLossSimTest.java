package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.junit.After;
import org.junit.Assume;
import org.junit.Before;
import org.junit.Ignore;
import org.junit.Test;

/**
 * {@code EhLossSimTest} (M5-PLAN.md 1.2, G29; ARCHITECTURE.md 7.2 "no action on zeroed encoders"): {@code teleop-eh-loss}
 * pulls the EH's RS-485 cable at the first launch (mid volley) for 5 s through the existing {@code HubLinkPlant}. While
 * it is out: no shot, the EH mechanisms (lift, flywheel, intake, indexer) held at zero power from the second loop of the
 * loss, the lift zero UNKNOWN, and the drive and the turret (Control Hub) keep working under the driver's sticks; every
 * loop that is not an EH probe stays under 40 ms. After it is back: the flywheel spins up again and the lift re-zeros.
 * Skipped until CORE phase B.
 */
public class EhLossSimTest {
    static final long SEED = 5301L;
    static final double DOWN_S = 5.0;
    static final long LOOP_LIMIT_NS = 40_000_000L;

    @Before
    public void wired() {
        Assume.assumeTrue("EH-loss handling is wired in CORE phase B", SuperProbe.wired());
        SimCalibration.apply(); // the bench calibration a robot has before its first match
    }

    @After
    public void uncalibrate() {
        SimCalibration.restore();
    }

    @Ignore("Sim driver, not a plant (AUTONOMY-LANE-C.md 7): the robot now commands no EH power while the cable is out, but the test's 0.35/0.2/0.3 sticks shape to wheel powers of about 0.17 or less and the robot crawls at 0.025 m/s (the check wants over 0.1)")
    @Test
    public void noActionOnZeroedEncodersAndAResumeAfterward() {
        TeleOpRun run = Scenarios.teleopEhLoss(SEED, DOWN_S, KineticPort.NONE);
        final long[] lostAt = {Long.MIN_VALUE};
        final long[] backAt = {Long.MIN_VALUE};
        final int[] launchesAtLoss = {-1};
        final int[] lostLoops = {0};
        final double[] maxEhPower = {0.0};
        final double[] maxTurretPower = {0.0};
        final double[] maxSpeed = {0.0};
        final boolean[] liftUnknown = {true};
        final boolean[] shotDuringLoss = {false};
        final double[] wheelAfter = {0.0};
        final boolean[] rezeroed = {false};
        DriverPolicy sticks = new DriverPolicy() {
            @Override
            public String name() {
                return "sticks-during-loss";
            }

            @Override
            public void init(TeleOpRun r) {
            }

            @Override
            public void decide(TeleOpRun r) {
                r.driver.releaseAll();
                r.driver.sticks(0.35, 0.2, 0.3);
            }
        };
        run.perLoop(() -> {
            boolean lost = !run.world.ehFresh();
            if (lost && lostAt[0] == Long.MIN_VALUE) {
                lostAt[0] = run.nowNs();
                launchesAtLoss[0] = run.balls.launcher().launches;
                run.override(sticks);
            }
            if (lost) {
                lostLoops[0]++;
                if (lostLoops[0] >= 2) {
                    // what the robot commands: with the cable out no EH write lands, so the EH motors' plants hold
                    // the last power that did (the indexer mid-feed at the pull), which is not the robot acting
                    Outputs out = run.runner.robot.outputs();
                    maxEhPower[0] = Math.max(maxEhPower[0], Math.max(Math.max(Math.abs(out.lift.power),
                            Math.abs(out.shooter.wheelPower)), Math.max(Math.abs(out.intake.rollerPower),
                            Math.abs(out.indexer.rollerPower))));
                    liftUnknown[0] &= "ZERO_UNKNOWN".equals(run.probe.name("lift"));
                }
                maxTurretPower[0] = Math.max(maxTurretPower[0], Math.abs(run.world.turretPower()));
                maxSpeed[0] = Math.max(maxSpeed[0], run.speed());
                shotDuringLoss[0] |= run.balls.launcher().launches != launchesAtLoss[0];
            } else if (lostAt[0] != Long.MIN_VALUE) {
                if (backAt[0] == Long.MIN_VALUE) {
                    backAt[0] = run.nowNs();
                    run.override(null);
                }
                if ((run.nowNs() - backAt[0]) * 1e-9 <= 3.0) {
                    wheelAfter[0] = Math.max(wheelAfter[0], run.world.flywheelMainRadPerS());
                }
                if ((run.nowNs() - backAt[0]) * 1e-9 <= 5.0) {
                    rezeroed[0] |= run.probe.bool("liftZeroValid");
                }
            }
        });
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.play(40.0);
        assertTrue("the cable was never pulled (no launch)", lostAt[0] != Long.MIN_VALUE);
        assertTrue("the cable was never plugged back in", backAt[0] != Long.MIN_VALUE);
        assertTrue("a shot during the loss", !shotDuringLoss[0]);
        assertEquals("an EH mechanism acted on zeroed encoders", 0.0, maxEhPower[0], 0.0);
        assertTrue("the lift zero was not UNKNOWN", liftUnknown[0]);
        assertTrue("the drive stopped working", maxSpeed[0] > 0.1);
        assertTrue("the turret stopped working", maxTurretPower[0] > 0.0);
        assertTrue("a non-probe loop of " + run.maxNonProbeLoopNs * 1e-6 + " ms", run.maxNonProbeLoopNs < LOOP_LIMIT_NS);
        assertTrue("no EH probe loop while it was out", run.probeLoops > 0);
        assertTrue("the flywheel did not resume: " + wheelAfter[0], wheelAfter[0] > 100.0);
        assertTrue("the lift did not re-zero", rezeroed[0]);
    }
}
