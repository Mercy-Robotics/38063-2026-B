package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.util.Random;

import org.firstinspires.ftc.teamcode.config.generated.ClearanceMap;
import org.junit.Test;

/**
 * ClearanceFuzzTest (M5-PLAN.md 1.1 SUPER row; ARCHITECTURE.md 10.5): 10,000 seeded sequences of 500 loops each, the
 * lift, turret, hood, and shovel driven through the clamps the way step 9 drives them, with mid-move interrupts (new
 * targets at random) and a stepped clock (random loop times). The robot never stands in a forbidden cell, and the
 * last legal target of every sequence, held to its end, is reached: every legal move pair completes.
 */
public class ClearanceFuzzTest {
    static final int SEQUENCES = 10_000;
    static final int LOOPS = 500;
    static final int SETTLE_LOOPS = 250;
    private static final double[] DTS = {0.005, 0.01, 0.02, 0.035, 0.05, 0.1};
    private static final double LIFT_MPS = 0.4;
    private static final double TURRET_RAD_PER_S = 5.0;
    private static final double HOOD_RAD_PER_S = 3.0;
    private static final int SHOVEL_TRANSIT_LOOPS = 3;
    private static final ShovelPose[] POSES = ShovelPose.values();
    private static final double LIFT_LO = 0.002;
    private static final double LIFT_HI = 0.148;
    private static final double TURRET_LIM = Math.toRadians(190.0);
    private static final double HOOD_LO = Math.toRadians(45.0);
    private static final double HOOD_HI = Math.toRadians(80.0);

    /** The robot: positions, the shovel's pose (SWEEP while in transit), and its transit. */
    private static final class Bot {
        double lift = LIFT_LO;
        double turret;
        double hood = HOOD_HI;
        ShovelPose shovel = ShovelPose.STOW;
        ShovelPose transitTo;
        int transitLeft;
    }

    /** One target state. */
    private static final class Goal {
        double lift;
        double turret;
        double hood;
        ShovelPose shovel;

        void random(Random r) {
            for (int tries = 0; tries < 1000; tries++) {
                shovel = POSES[r.nextInt(POSES.length)];
                lift = shovel.isOut() ? LIFT_LO + r.nextDouble() * 0.002 : LIFT_LO + r.nextDouble() * (LIFT_HI - LIFT_LO);
                turret = -TURRET_LIM + r.nextDouble() * 2.0 * TURRET_LIM;
                hood = HOOD_LO + r.nextDouble() * (HOOD_HI - HOOD_LO);
                if (legal(lift, turret, hood, shovel)) {
                    return;
                }
            }
            fail("no legal target found");
        }
    }

    static boolean legal(double lift, double turret, double hood, ShovelPose p) {
        return ClearanceMap.allowed(lift, turret, hood, p.clearance(), ClearanceClamp.VISOR);
    }

    private static double toward(double now, double set, double maxStep) {
        double d = set - now;
        return Math.abs(d) <= maxStep ? set : now + Math.signum(d) * maxStep;
    }

    /** One loop: the clamps as step 9 runs them (lift, turret, hood, shovel), then the robot moves. */
    private static void loop(ClearanceClamp c, Bot b, Goal g, double dt) {
        c.beginLoop();
        ShovelPose cmd = b.transitTo != null ? b.transitTo : g.shovel;
        double liftCmd = c.clampLift(g.lift, b.lift, b.turret, b.hood, b.shovel, cmd);
        if (Double.isNaN(liftCmd)) {
            liftCmd = b.lift;
        }
        double turretCmd = c.clampTurret(g.turret, b.turret, b.lift, liftCmd, b.hood, b.shovel);
        if (Double.isNaN(turretCmd)) {
            turretCmd = b.turret;
        }
        double hoodCmd = c.clampHood(g.hood, b.hood, b.lift, liftCmd, b.turret, b.shovel);
        if (Double.isNaN(hoodCmd)) {
            hoodCmd = b.hood;
        }
        if (b.transitTo == null && g.shovel != b.shovel
                && c.shovelAllowed(g.shovel, b.shovel, b.lift, liftCmd, b.turret, b.hood)) {
            boolean sweeps = g.shovel.isOut() || b.shovel.isOut();
            b.transitTo = g.shovel;
            b.transitLeft = SHOVEL_TRANSIT_LOOPS;
            if (sweeps) {
                b.shovel = ShovelPose.SWEEP;
            }
        }
        assertTrue("checks per loop", c.checks() <= ClearanceClamp.MAX_CHECKS_PER_LOOP);
        // the robot moves, never past its clamped setpoint
        b.lift = toward(b.lift, liftCmd, LIFT_MPS * dt);
        b.turret = toward(b.turret, turretCmd, TURRET_RAD_PER_S * dt);
        b.hood = toward(b.hood, hoodCmd, HOOD_RAD_PER_S * dt);
        if (b.transitTo != null && --b.transitLeft <= 0) {
            b.shovel = b.transitTo;
            b.transitTo = null;
        }
    }

    @Test
    public void tenThousandSequencesNeverEnterAForbiddenCellAndEveryLegalMoveCompletes() {
        ClearanceClamp c = new ClearanceClamp();
        Goal g = new Goal();
        for (int seq = 0; seq < SEQUENCES; seq++) {
            Random r = new Random(0xC1EA2L * 31 + seq);
            Bot b = new Bot();
            if (r.nextBoolean()) {
                g.random(r);
                b.lift = g.lift;
                b.turret = g.turret;
                b.hood = g.hood;
                b.shovel = g.shovel;
            }
            g.random(r);
            int interruptUntil = LOOPS - SETTLE_LOOPS;
            for (int k = 0; k < LOOPS; k++) {
                if (k < interruptUntil && r.nextInt(25) == 0) {
                    g.random(r);
                }
                loop(c, b, g, DTS[r.nextInt(DTS.length)]);
                if (!legal(b.lift, b.turret, b.hood, b.shovel)) {
                    fail("seq " + seq + " loop " + k + ": forbidden cell lift " + b.lift + " turret "
                            + Math.toDegrees(b.turret) + " hood " + Math.toDegrees(b.hood) + " shovel " + b.shovel);
                }
            }
            boolean done = Math.abs(b.lift - g.lift) < 1e-9 && Math.abs(b.turret - g.turret) < 1e-9
                    && Math.abs(b.hood - g.hood) < 1e-9 && b.shovel == g.shovel && b.transitTo == null;
            if (!done) {
                fail("seq " + seq + ": the legal move did not complete: at lift " + b.lift + " shovel " + b.shovel
                        + ", wanted lift " + g.lift + " shovel " + g.shovel);
            }
        }
    }
}
