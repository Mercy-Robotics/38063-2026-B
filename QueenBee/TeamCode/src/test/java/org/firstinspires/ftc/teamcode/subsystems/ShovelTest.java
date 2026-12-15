package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;
import org.junit.Test;

/**
 * Shovel (M5-PLAN.md 1.1 SUPER row; shovel v2 spec, PROVISIONAL [VERIFY SHOVEL-v2]): the only ShovelOutputs writer;
 * limp clears pwmEnabled; the bed angle to servo map; the feedback map invalid until both points are set; the STOW
 * reference and the INSERT reference that every DRAIN angle is measured from.
 */
public class ShovelTest {
    private static Shovel mapped() {
        Shovel s = new Shovel();
        s.fbVAtStow = 0.5;
        s.fbVAtInsert = 2.5;
        return s;
    }

    private static ShovelInputs volts(double v) {
        ShovelInputs in = new ShovelInputs();
        in.connected = true;
        in.feedbackV[0] = v;
        return in;
    }

    @Test
    public void theAngleMapRoundTrips() {
        Shovel s = new Shovel();
        for (double a = -10.0; a <= 200.0; a += 7.5) {
            assertEquals(a, s.alphaFor(s.servoDegFor(a)), 1e-9);
        }
        assertEquals(0.0, s.servoDegFor(s.stowAlphaDeg), 0.0);
        assertEquals(s.servoDegFor(s.insertAlphaDeg), s.insertServoDeg(), 0.0);
    }

    @Test
    public void limpTurnsOffThePwm() {
        Shovel s = new Shovel();
        ShovelOutputs out = new ShovelOutputs();
        s.commandAlpha(90.0);
        s.apply(out);
        assertTrue(out.commanded);
        assertTrue(out.pwmEnabled);
        s.limp();
        s.apply(out);
        assertFalse(out.commanded);
        assertFalse(out.pwmEnabled);
        s.none();
        s.apply(out);
        assertFalse(out.commanded);
        assertTrue(out.pwmEnabled);
        s.command(Double.NaN);
        assertEquals(Shovel.Drive.NONE, s.drive());
    }

    @Test
    public void theServoPositionIsClamped() {
        Shovel s = new Shovel();
        assertEquals(s.stowServoPos, s.positionFor(0.0), 1e-12);
        assertEquals(0.0, s.positionFor(1e6), 0.0);
        assertEquals(1.0, s.positionFor(-1e6), 0.0);
    }

    @Test
    public void feedbackIsInvalidUntilBothPointsAreSet() {
        Shovel s = new Shovel();
        s.read(volts(1.0), 0.02);
        assertFalse(s.feedbackOk());
        assertTrue(Double.isNaN(s.alphaDeg()));
        Shovel m = mapped();
        m.read(volts(0.5), 0.02);
        assertTrue(m.feedbackOk());
        assertEquals(m.stowAlphaDeg, m.alphaDeg(), 1e-9);
        m.read(volts(2.5), 0.02);
        assertEquals(m.insertAlphaDeg, m.alphaDeg(), 1e-9);
        m.read(volts(Double.NaN), 0.02);
        assertFalse(m.feedbackOk());
    }

    @Test
    public void theStowReferenceShiftsTheMap() {
        Shovel m = mapped();
        m.read(volts(0.6), 0.02);
        assertTrue(m.referenceStowHere());
        m.read(volts(0.6), 0.02);
        assertEquals(m.stowAlphaDeg, m.alphaDeg(), 1e-9);
        assertFalse(new Shovel().referenceStow(volts(0.6)));
    }

    @Test
    public void drainIsMeasuredFromTheInsertReference() {
        Shovel m = mapped();
        assertTrue(Double.isNaN(m.drainServoDeg(5.0)));
        m.read(volts(2.5), 0.02);
        assertTrue(m.referenceInsert());
        double ref = m.insertReferenceServoDeg();
        assertEquals(ref - 5.0 / m.shaftPerServo, m.drainServoDeg(5.0), 1e-12);
        m.commandDrainRad(Math.toRadians(5.0));
        assertEquals(ref - 5.0 / m.shaftPerServo, m.commandServoDeg(), 1e-9);
        m.forgetInsertReference();
        assertTrue(Double.isNaN(m.insertReferenceServoDeg()));
        m.read(volts(Double.NaN), 0.02);
        assertFalse("no reference without feedback", m.referenceInsert());
    }
}
