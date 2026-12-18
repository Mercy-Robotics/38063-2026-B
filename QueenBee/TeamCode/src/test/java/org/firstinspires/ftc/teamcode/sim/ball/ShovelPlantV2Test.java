package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.sim.ShovelPlant;
import org.junit.Test;

/**
 * {@code ShovelPlantV2Test} (M5-PLAN.md 1.1 SIM, 5, G19): the v2 bail angle alpha, the INSERT shoes and STOW pads as
 * hard stops, the slip hub (and that the feedback, read before the hub, cannot see a slip), gravity about the
 * over-center angle, the feedback volts, and limp with the PWM off. Every number is from the provisional SHOVEL-SPEC-v2
 * or an estimate [VERIFY SHOVEL-v2]; the test checks the plant's behavior against its own constants.
 */
public class ShovelPlantV2Test {
    private static final double H = 0.002;
    /** Feedback noise is 0.01 V per step; 4 sigma. */
    private static final double V_TOL = 0.04;

    private static ShovelPlant plant() {
        return ShovelPlant.forTest(11L, ShovelPlant.SLIP_NOMINAL_NM);
    }

    private static void run(ShovelPlant p, double seconds) {
        int n = (int) Math.round(seconds / H);
        for (int i = 0; i < n; i++) {
            p.step(H);
        }
    }

    @Test
    public void aCommandedPoseIsReachedAndTheFeedbackReadsTheServo() {
        ShovelPlant p = plant();
        p.command(ShovelPlant.unitsFor(ShovelPlant.GATE_ALPHA_DEG));
        run(p, 1.0);
        assertEquals(ShovelPlant.GATE_ALPHA_DEG, p.alphaDeg(), 0.05);
        assertEquals(0, p.onStop());
        double servo = (ShovelPlant.STOW_ALPHA_DEG - ShovelPlant.GATE_ALPHA_DEG) / ShovelPlant.SHAFT_PER_SERVO;
        assertEquals(servo, p.servoDeg(), 0.05);
        assertEquals(ShovelPlant.voltsAtServo(servo), p.feedbackV(), V_TOL);
    }

    @Test
    public void theServoRateLimitsAFullSwing() {
        ShovelPlant p = plant();
        p.command(ShovelPlant.unitsFor(ShovelPlant.INSERT_ALPHA_DEG));
        run(p, 0.1);
        double maxServo = ShovelPlant.SERVO_RATE_DEG_PER_S * 0.1;
        assertTrue("rate limited", p.servoDeg() <= maxServo + 1e-9);
        assertTrue("still swinging", p.alphaDeg() > 90.0);
    }

    @Test
    public void theInsertShoesAreAHardStop() {
        ShovelPlant p = plant();
        p.command(ShovelPlant.unitsFor(-2.0));         // a little past the shoes: under the slip torque
        run(p, 1.5);
        assertEquals(ShovelPlant.INSERT_ALPHA_DEG, p.alphaDeg(), 0.0);
        assertEquals(-1, p.onStop());
        assertEquals("no slip below the hub torque", 0.0, p.slipDeg(), 0.0);
    }

    @Test
    public void theStowPadsAreAHardStopAgainstAnyPush() {
        ShovelPlant p = plant();
        p.command(ShovelPlant.unitsFor(ShovelPlant.STOW_ALPHA_DEG));
        run(p, 0.5);
        p.hit(+3.0, 0.2);                               // a hard push toward the pads
        run(p, 0.5);
        assertEquals(ShovelPlant.STOW_ALPHA_DEG, p.alphaDeg(), 0.0);
        assertEquals(1, p.onStop());
    }

    @Test
    public void drivingHardPastTheShoesSlipsTheHubAndOnlyThePoseShowsIt() {
        ShovelPlant p = plant();
        p.command(ShovelPlant.unitsFor(-10.0));        // about 9 servo deg past: over the hub's slip torque
        run(p, 1.5);
        assertEquals(ShovelPlant.INSERT_ALPHA_DEG, p.alphaDeg(), 0.0);
        assertTrue("the hub slipped", p.slipDeg() > 1.0);
        // back to STOW, then to GATE: the pose is off by the slip left over, the feedback is not
        p.command(ShovelPlant.unitsFor(ShovelPlant.STOW_ALPHA_DEG));
        run(p, 1.0);
        p.command(ShovelPlant.unitsFor(ShovelPlant.GATE_ALPHA_DEG));
        run(p, 1.0);
        double servo = (ShovelPlant.STOW_ALPHA_DEG - ShovelPlant.GATE_ALPHA_DEG) / ShovelPlant.SHAFT_PER_SERVO;
        assertEquals("the feedback reads the servo, before the hub", ShovelPlant.voltsAtServo(servo), p.feedbackV(),
                V_TOL);
        double off = p.alphaDeg() - ShovelPlant.GATE_ALPHA_DEG;
        assertTrue("the slipped hub leaves the bail off its pose: " + off, Math.abs(off) > 2.0);
        assertEquals(ShovelPlant.SHAFT_PER_SERVO * p.slipDeg(), off, 1e-6);
    }

    @Test
    public void anOutsideTorqueOverTheHubMovesTheBailAndItStaysThere() {
        ShovelPlant p = plant();
        p.command(ShovelPlant.unitsFor(90.0));
        run(p, 1.0);
        double before = p.alphaDeg();
        p.hit(-2.0, 0.1);                               // a hit toward INSERT, over the 1.40 N m hub
        run(p, 0.5);
        assertTrue("moved toward INSERT", p.alphaDeg() < before - 1.0);
        assertTrue(p.slipDeg() != 0.0);
        double after = p.alphaDeg();
        run(p, 1.0);
        assertEquals("a slipped hub does not spring back", after, p.alphaDeg(), 1e-6);
    }

    @Test
    public void limpAtGateFallsTowardTheShoesAndBackDrivesTheServo() {
        ShovelPlant p = plant();
        p.command(ShovelPlant.unitsFor(ShovelPlant.GATE_ALPHA_DEG));
        run(p, 1.0);
        p.pwm(false);
        assertTrue(!p.powered());
        run(p, 5.0);
        assertTrue("fell from GATE: " + p.alphaDeg(), p.alphaDeg() < 5.0);
        // it settles where gravity no longer beats the back-drive friction (first order, no momentum)
        double rest = ShovelPlant.OVER_CENTER_DEG - 90.0
                - StrictMath.toDegrees(StrictMath.acos(ShovelPlant.LIMP_HOLD_NM / ShovelPlant.TAU_GRAVITY_NM));
        assertEquals("rests where gravity meets the back-drive", Math.max(0.0, rest), p.alphaDeg(), 0.2);
        double servo = (ShovelPlant.STOW_ALPHA_DEG - p.alphaDeg()) / ShovelPlant.SHAFT_PER_SERVO;
        assertEquals("the feedback follows the back-driven servo", ShovelPlant.voltsAtServo(servo), p.feedbackV(),
                V_TOL);
    }

    @Test
    public void limpAtTheStowPadsOrAtTheShoesStaysPut() {
        ShovelPlant stowed = plant();
        run(stowed, 2.0);                               // never commanded: limp
        assertEquals(ShovelPlant.STOW_ALPHA_DEG, stowed.alphaDeg(), 0.0);
        stowed.command(ShovelPlant.unitsFor(ShovelPlant.STOW_ALPHA_DEG));
        run(stowed, 0.5);
        stowed.pwm(false);
        run(stowed, 2.0);
        assertEquals("gravity holds the pads past over-center", ShovelPlant.STOW_ALPHA_DEG, stowed.alphaDeg(), 0.0);

        ShovelPlant inserted = plant();
        inserted.command(ShovelPlant.unitsFor(-2.0));
        run(inserted, 1.5);
        inserted.pwm(false);
        run(inserted, 2.0);
        assertEquals(ShovelPlant.INSERT_ALPHA_DEG, inserted.alphaDeg(), 0.0);
    }

    @Test
    public void nearOverCenterTheLimpBailIsHeldByTheBackDrive() {
        ShovelPlant p = plant();
        p.command(ShovelPlant.unitsFor(ShovelPlant.OVER_CENTER_DEG + 5.0));
        run(p, 1.0);
        double held = p.alphaDeg();
        p.pwm(false);
        run(p, 3.0);
        assertEquals("gravity under the back-drive friction: no motion", held, p.alphaDeg(), 0.0);
    }

    @Test
    public void gravityIsZeroAtOverCenterAndBoundedEverywhere() {
        assertEquals(0.0, ShovelPlant.gravityNm(ShovelPlant.OVER_CENTER_DEG), 1e-12);
        assertTrue("toward INSERT below", ShovelPlant.gravityNm(ShovelPlant.GATE_ALPHA_DEG) < 0.0);
        assertTrue("toward the pads above", ShovelPlant.gravityNm(ShovelPlant.STOW_ALPHA_DEG) > 0.0);
        for (double a = 0.0; a <= 180.0; a += 0.5) {
            assertTrue(Math.abs(ShovelPlant.gravityNm(a)) <= ShovelPlant.TAU_GRAVITY_NM + 1e-12);
        }
        assertTrue("a limp Axon does not hold the worst angle",
                ShovelPlant.TAU_GRAVITY_NM > ShovelPlant.LIMP_HOLD_NM);
    }

    @Test
    public void alphaNeverLeavesTheStops() {
        ShovelPlant p = plant();
        double[] cmds = {1.5, -0.5, ShovelPlant.unitsFor(-30.0), 0.0, 0.7, 0.2};
        for (double c : cmds) {
            p.command(c);
            for (int i = 0; i < 300; i++) {
                p.step(H);
                assertTrue(p.alphaDeg() >= ShovelPlant.INSERT_ALPHA_DEG);
                assertTrue(p.alphaDeg() <= ShovelPlant.STOW_ALPHA_DEG);
            }
        }
    }
}
