package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * TurretZero (M5-PLAN.md 1.1 SUPER row; ARCHITECTURE.md 7.3): an offset zero, the TeleOp INIT confirm on the -200 deg
 * stop, the jump watch (a jump while moving loses the zero), the arithmetic repair of an encoder reset while still,
 * and the static hand-off with its expiry. Moves the TurretHomingTest zero-holder cases.
 */
public class TurretZeroTest {
    private static final double CPR = TurretZero.COUNTS_PER_RAD;
    private static final long NS = 1_000_000_000L;

    @Test
    public void theConfirmPutsTheRawReadingOnTheNegativeStop() {
        TurretZero z = new TurretZero();
        assertFalse(z.valid());
        assertTrue(Double.isNaN(z.angleRad(0)));
        z.confirmAtStop(500);
        assertTrue(z.valid());
        assertEquals(TurretZero.Source.HAND_AT_STOP, z.source());
        assertEquals(TurretZero.Event.CONFIRMED, z.event());
        assertEquals(TurretZero.STOP_NEG_RAD, z.angleRad(500), 1e-9);
        assertEquals(TurretZero.STOP_NEG_RAD + 1.0, z.angleRad(500 + Math.round(CPR)), 1e-3);
        assertEquals(Math.toRadians(-200.0), TurretZero.STOP_NEG_RAD, 1e-9);
    }

    @Test
    public void normalMotionKeepsTheZero() {
        TurretZero z = new TurretZero();
        z.confirmAtStop(0);
        long raw = 0;
        for (int k = 0; k < 100; k++) {
            raw += Math.round(z.maxRadPerS * 0.5 * 0.02 * CPR);
            z.update(raw, true, z.maxRadPerS * 0.5, 0.5, 0.02);
            assertTrue(z.valid());
        }
    }

    @Test
    public void aJumpWhileMovingLosesTheZero() {
        TurretZero z = new TurretZero();
        z.confirmAtStop(1000);
        z.update(1010, true, 2.0, 0.6, 0.02);
        z.update(9000, true, 2.0, 0.6, 0.02);
        assertFalse(z.valid());
        assertEquals(TurretZero.Event.ZERO_LOST, z.event());
    }

    @Test
    public void aResetToZeroWhileStillIsRepaired() {
        TurretZero z = new TurretZero();
        z.confirmAtStop(1000);
        z.update(1300, true, 0.0, 0.0, 0.02);
        double before = z.angleRad(1300);
        z.update(0, true, 0.0, 0.0, 0.02);
        assertTrue(z.valid());
        assertEquals(TurretZero.Event.ZERO_REPAIRED, z.event());
        assertEquals(TurretZero.Source.REPAIRED, z.source());
        assertEquals(before, z.angleRad(0), 1e-9);
    }

    @Test
    public void aResetToZeroWhileMovingIsLost() {
        TurretZero z = new TurretZero();
        z.confirmAtStop(1000);
        z.update(1300, true, 2.0, 0.6, 0.02);
        z.update(0, true, 2.0, 0.6, 0.02);
        assertFalse(z.valid());
    }

    @Test
    public void anInvalidReadIsIgnored() {
        TurretZero z = new TurretZero();
        z.confirmAtStop(1000);
        z.update(99999, false, 0.0, 0.0, 0.02);
        assertTrue(z.valid());
        assertEquals(1000, z.lastRaw());
    }

    @Test
    public void aZeroWithNoLastRawIsLostOnTheFirstRead() {
        TurretZero z = new TurretZero();
        z.confirmAtStop(1000);
        z.forgetLastRaw();
        z.update(1000, true, 0.0, 0.0, 0.02);
        assertFalse(z.valid());
    }

    @Test
    public void theHandoffIsAcceptedWhenTheRawCountStillMatches() {
        TurretZero a = new TurretZero();
        a.confirmAtStop(700);
        a.update(1000, true, 0.0, 0.0, 0.02);
        TurretZero.Carry c = new TurretZero.Carry();
        a.writeCarry(c, 10 * NS);
        assertTrue(c.valid);
        TurretZero b = new TurretZero();
        b.acceptHandoff(c, 1000 + 5, 12 * NS);
        assertTrue(b.valid());
        assertEquals(TurretZero.Event.HANDOFF_ACCEPTED, b.event());
        assertEquals(a.angleRad(1000), b.angleRad(1000), 1e-9);
    }

    @Test
    public void aResetEncoderAtTheHandoffIsRepairedArithmetically() {
        TurretZero a = new TurretZero();
        a.confirmAtStop(700);
        a.update(1000, true, 0.0, 0.0, 0.02);
        TurretZero.Carry c = new TurretZero.Carry();
        a.writeCarry(c, 10 * NS);
        TurretZero b = new TurretZero();
        b.acceptHandoff(c, 0, 11 * NS);
        assertTrue(b.valid());
        assertEquals(TurretZero.Event.ZERO_REPAIRED, b.event());
        assertEquals(a.angleRad(1000), b.angleRad(0), 1e-9);
    }

    @Test
    public void aMovedTurretOrAnOldOrMissingHandoffIsRejected() {
        TurretZero a = new TurretZero();
        a.confirmAtStop(700);
        TurretZero.Carry c = new TurretZero.Carry();
        a.writeCarry(c, 10 * NS);
        TurretZero b = new TurretZero();
        b.acceptHandoff(c, 700 + 5000, 11 * NS);
        assertFalse(b.valid());
        assertEquals(TurretZero.Event.HANDOFF_REJECTED, b.event());
        b.acceptHandoff(c, 700, 10 * NS + (long) ((b.handoffMaxAgeS + 1.0) * NS));
        assertFalse(b.valid());
        assertEquals("static hand-off expiry", TurretZero.Event.HANDOFF_EXPIRED, b.event());
        b.acceptHandoff(c, 700, 5 * NS);
        assertEquals("a clock that ran backward", TurretZero.Event.HANDOFF_EXPIRED, b.event());
        b.acceptHandoff(null, 700, 11 * NS);
        assertEquals(TurretZero.Event.HANDOFF_REJECTED, b.event());
        c.clear();
        b.acceptHandoff(c, 700, 11 * NS);
        assertFalse(b.valid());
    }

    @Test
    public void anInvalidZeroWritesAnInvalidCarry() {
        TurretZero a = new TurretZero();
        TurretZero.Carry c = new TurretZero.Carry();
        c.valid = true;
        a.writeCarry(c, 0);
        assertFalse(c.valid);
    }

    @Test
    public void theRehomeSetsTheZeroAndInvalidateLosesIt() {
        TurretZero z = new TurretZero();
        z.setFromRehome(-300);
        assertTrue(z.valid());
        assertEquals(TurretZero.Source.REHOMED, z.source());
        assertEquals(TurretZero.STOP_NEG_RAD, z.angleRad(-300), 1e-9);
        z.invalidate();
        assertFalse(z.valid());
        assertEquals(TurretZero.Event.ZERO_LOST, z.event());
        assertEquals("the raw angle stays readable for the re-home", TurretZero.STOP_NEG_RAD, z.rawAngleRad(-300), 1e-9);
    }
}
