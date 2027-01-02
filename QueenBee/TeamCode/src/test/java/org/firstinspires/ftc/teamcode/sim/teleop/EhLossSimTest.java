package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.io.LinkWatch;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

/**
 * The Expansion Hub's RS-485 cable is out for 5 s from the first launch. Meanwhile no shot, no EH power, and no lift
 * zero, but the Control Hub's drive and turret still work; afterward the flywheel spins up and the lift re-zeros.
 */
public class EhLossSimTest {
    static final long SEED = 5301L;
    static final double DOWN_S = 5.0;
    static final long LOOP_LIMIT_NS = 35_000_000L;

    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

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
        final long[] probesSeen = {0};
        final long[] lastNs = {Long.MIN_VALUE};
        final long[] maxLoopNs = {0};
        final double[] lastXy = {Double.NaN, Double.NaN};
        final double[] probeTravelM = {0.0};
        final double[] maxTurretDeg = {0.0};
        final int[] launchesAfter = {0};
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
                r.driver.sticks(0.6, 0.3, 0.4);
            }
        };
        run.perLoop(() -> {
            boolean lost = !run.world.ehFresh();
            // the loss must not slow the loops: every loop counts, less the random stall the sim itself added to it
            if (lost && lastNs[0] != Long.MIN_VALUE && run.probeLoops == probesSeen[0]) {
                maxLoopNs[0] = Math.max(maxLoopNs[0], run.nowNs() - lastNs[0] - run.runner.timing.lastSpikeNs());
            }
            if (lost && run.probeLoops != probesSeen[0]) {
                probeTravelM[0] = Math.max(probeTravelM[0], Math.hypot(run.x() - lastXy[0], run.y() - lastXy[1]));
            }
            lastXy[0] = run.x();
            lastXy[1] = run.y();
            if (lostAt[0] != Long.MIN_VALUE || lost) {
                // from the loss on: in INIT the turret rests on its start stop
                maxTurretDeg[0] = Math.max(maxTurretDeg[0], Math.abs(Math.toDegrees(run.balls.robot().turretRad())));
            }
            probesSeen[0] = run.probeLoops;
            lastNs[0] = run.nowNs();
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
                    liftUnknown[0] &= run.sup().lift == SuperState.Lift.ZERO_UNKNOWN;
                }
                maxTurretPower[0] = Math.max(maxTurretPower[0], Math.abs(run.world.turretPower()));
                maxSpeed[0] = Math.max(maxSpeed[0], run.speed());
                shotDuringLoss[0] |= run.balls.launcher().launches != launchesAtLoss[0];
            } else if (lostAt[0] != Long.MIN_VALUE) {
                if (backAt[0] == Long.MIN_VALUE) {
                    backAt[0] = run.nowNs();
                    launchesAfter[0] = run.balls.launcher().launches;
                    run.override(null);
                }
                if ((run.nowNs() - backAt[0]) * 1e-9 <= 3.0 + LinkWatch.RETRY_PERIOD_S) {
                    wheelAfter[0] = Math.max(wheelAfter[0], run.world.flywheelMainRadPerS());
                }
                if ((run.nowNs() - backAt[0]) * 1e-9 <= 5.0 + LinkWatch.RETRY_PERIOD_S) {
                    rezeroed[0] |= run.sup().liftZeroValid;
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
        assertTrue("a non-probe loop of " + maxLoopNs[0] * 1e-6 + " ms", maxLoopNs[0] > 0 && maxLoopNs[0] < LOOP_LIMIT_NS);
        assertTrue("no EH probe loop while it was out", run.probeLoops > 0);
        assertTrue("the flywheel did not resume: " + wheelAfter[0], wheelAfter[0] > 100.0);
        assertTrue("the lift did not re-zero", rezeroed[0]);
        assertTrue("no shot after the hub came back", run.balls.launcher().launches > launchesAfter[0]);
        assertTrue("the turret hit a stop: " + maxTurretDeg[0], maxTurretDeg[0] < Turret.HARD_STOP_DEG);
        System.out.printf("EHLOSS probe loops %d, travel in one %.3f m, top speed %.2f m/s, turret max %.1f deg%n", run.probeLoops,
                probeTravelM[0], maxSpeed[0], maxTurretDeg[0]);
    }
}
