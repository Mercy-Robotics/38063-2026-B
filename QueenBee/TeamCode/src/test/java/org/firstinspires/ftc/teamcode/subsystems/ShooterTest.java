package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.CountingKineticPort;
import org.firstinspires.ftc.teamcode.io.ShooterInputs;
import org.firstinspires.ftc.teamcode.io.ShooterOutputs;
import org.junit.Test;

/**
 * Shooter (M5-PLAN.md 1.1 SUPER row): the Kinetic FLYWHEEL control fed by FlywheelSpeed, never reverse, the at-speed
 * band per piece; the hood's two-point feedback map (G10), invalid until both points are set.
 */
public class ShooterTest {
    private static final double DT = 0.02;
    private static final double FREE = QbConfig.Shooter.MOTOR_FREE_RAD_PER_S * QbConfig.Shooter.MAIN_PER_MOTOR_RATIO;

    private final Shooter s = new Shooter(null);
    private final ShooterInputs in = new ShooterInputs();
    private final ShooterOutputs out = new ShooterOutputs();
    private double t;
    private double wheel;
    private double counts;

    private void loop() {
        t += DT;
        in.connected = true;
        counts += wheel * Shooter.MAIN_COUNTS_PER_RAD * DT;
        in.wheelCounts = Math.round(counts);
        in.wheelCountsPerS = wheel * Shooter.MAIN_COUNTS_PER_RAD;
        s.read(in, t, DT);
        s.apply(in, 12.0, DT, out);
        // the wheel: a first-order lag to power times the free speed
        wheel += (out.wheelPower * FREE - wheel) * Math.min(1.0, DT / 0.25);
    }

    @Test
    public void itIsAKineticFlywheelThroughThePort() {
        CountingKineticPort port = new CountingKineticPort();
        Shooter sh = Shooter.create(port);
        assertEquals(1, port.mechanismControls);
        assertEquals(KineticMechanismControl.Type.FLYWHEEL, sh.control().type());
    }

    @Test
    public void spinsUpIntoTheBandAndNeverReverses() {
        double want = 0.6 * FREE;
        s.spin(want, false);
        boolean ready = false;
        for (int k = 0; k < 250; k++) {
            loop();
            assertTrue(out.wheelPower >= 0.0);
            ready |= s.atSpeed();
        }
        assertTrue(ready);
        assertEquals(want, s.wheelRadPerS(), want * s.readyBandPollen);
        s.spin(0.0, false);
        for (int k = 0; k < 10; k++) {
            loop();
            assertEquals(0.0, out.wheelPower, 0.0);
        }
        assertFalse(s.atSpeed());
    }

    @Test
    public void badSpeedsMeanStop() {
        s.spin(Double.NaN, false);
        assertEquals(0.0, s.targetRadPerS(), 0.0);
        s.spin(-100.0, false);
        assertEquals(0.0, s.targetRadPerS(), 0.0);
        s.spin(Double.POSITIVE_INFINITY, true);
        assertEquals(0.0, s.targetRadPerS(), 0.0);
        loop();
        assertEquals(0.0, out.wheelPower, 0.0);
    }

    @Test
    public void theHoodFeedbackIsInvalidUntilBothPointsAreSet() {
        in.hoodFeedbackV = 1.5;
        loop();
        assertFalse(s.feedbackMapSet());
        assertFalse(s.hoodFeedbackValid());
        assertTrue(Double.isNaN(s.hoodRad()));
        s.fbVAtMin = 0.5;
        s.fbVAtMax = 0.6;
        loop();
        assertFalse("too small a span", s.hoodFeedbackValid());
        s.fbVAtMax = 2.5;
        loop();
        assertTrue(s.hoodFeedbackValid());
        assertEquals((Shooter.HOOD_LOW_RAD + Shooter.HOOD_HIGH_RAD) / 2.0, s.hoodRad(), 1e-9);
        in.hoodFeedbackV = 3.2;
        loop();
        assertFalse("past a stop by more than the margin", s.hoodFeedbackValid());
        in.hoodFeedbackV = Double.NaN;
        loop();
        assertFalse(s.hoodFeedbackValid());
    }

    @Test
    public void theHoodCommandIsClampedAndMapped() {
        assertEquals(s.servoAtLowStop, s.servoFor(Shooter.HOOD_LOW_RAD), 1e-12);
        assertEquals(s.servoAtHighStop, s.servoFor(Shooter.HOOD_HIGH_RAD), 1e-12);
        s.hood(-10.0);
        assertEquals(Shooter.HOOD_SOFT_LOW_RAD, s.hoodCommandRad(), 1e-12);
        s.hood(10.0);
        assertEquals(Shooter.HOOD_SOFT_HIGH_RAD, s.hoodCommandRad(), 1e-12);
        loop();
        assertTrue(out.hoodCommanded);
        assertTrue(out.hoodPos >= 0.0 && out.hoodPos <= 1.0);
        s.stowHood();
        assertTrue(s.hoodStowed());
        assertEquals(Shooter.HOOD_HIGH_RAD, s.hoodCommandRad(), 0.0);
        s.hood(Double.NaN);
        loop();
        assertFalse(out.hoodCommanded);
    }
}
