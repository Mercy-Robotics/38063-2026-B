package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.junit.Test;

/**
 * ClearanceOpCountTest (M5-PLAN.md 1.1 SUPER row; ARCHITECTURE.md 10.5): at most 64 ClearanceMap checks per loop, in
 * the worst case of every clamp and in 2,000 loops of the whole superstructure with random goals.
 */
public class ClearanceOpCountTest {
    @Test
    public void theWorstCaseLoopFitsTheBudget() {
        ClearanceClamp c = new ClearanceClamp();
        c.beginLoop();
        double hood = Math.toRadians(60.0);
        c.clampLift(0.14, 0.002, 0.0, hood, ShovelPose.STOW, ShovelPose.GATE);
        c.clampTurret(3.0, -3.0, 0.002, 0.14, hood, ShovelPose.STOW);
        c.clampHood(Math.toRadians(80.0), Math.toRadians(45.0), 0.002, 0.14, 0.0, ShovelPose.STOW);
        c.shovelAllowed(ShovelPose.DRAIN, ShovelPose.STOW, 0.002, 0.004, 0.0, hood);
        assertTrue("checks " + c.checks(), c.checks() <= ClearanceClamp.MAX_CHECKS_PER_LOOP);
        int bound = 2 * ClearanceClamp.LIFT_WINDOW + 1 + 2 * ClearanceClamp.TURRET_WINDOW
                + 2 * ClearanceClamp.HOOD_WINDOW + 2 * ClearanceClamp.SHOVEL_LIFT_SAMPLES;
        assertTrue("the static bound " + bound, bound <= ClearanceClamp.MAX_CHECKS_PER_LOOP);
    }

    @Test
    public void theWholeSuperstructureStaysInsideTheBudget() {
        SuperRig r = new SuperRig();
        r.startTeleOp();
        Random rnd = new Random(64);
        Goal[] goals = Goal.values();
        for (int k = 0; k < 2000; k++) {
            r.req.clear();
            r.req.ask(goals[rnd.nextInt(goals.length)], Requests.Source.DRIVER);
            r.req.liftUpHold = rnd.nextBoolean();
            r.req.fireAsked = rnd.nextBoolean();
            r.loop();
            assertTrue("loop " + k, r.sup.clamp.checks() <= ClearanceClamp.MAX_CHECKS_PER_LOOP);
        }
        assertTrue(r.sup.clamp.maxChecks() <= ClearanceClamp.MAX_CHECKS_PER_LOOP);
    }
}
