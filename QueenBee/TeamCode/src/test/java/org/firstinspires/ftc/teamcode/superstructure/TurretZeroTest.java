package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class TurretZeroTest {
    private static final double CPR = TurretZero.COUNTS_PER_RAD;
    private static final long NS = 1_000_000_000L;

    @Test
    public void theConfirmPutsTheRawReadingOnTheStartStop() {
        TurretZero z = new TurretZero();
        assertFalse(z.valid());
        assertTrue(Double.isNaN(z.angleRad(0)));
        z.confirmAtStop(500);
        assertTrue(z.valid());
        assertEquals(TurretZero.Source.HAND_AT_STOP, z.source());
        assertEquals(TurretZero.Event.CONFIRMED, z.event());
        assertEquals(TurretZero.STOP_POS_RAD, z.angleRad(500), 1e-9);
        assertEquals(TurretZero.STOP_POS_RAD + 1.0, z.angleRad(500 + Math.round(CPR)), 1e-3);
        assertEquals(Math.toRadians(200.0), TurretZero.STOP_POS_RAD, 1e-9);
        assertEquals(Math.toRadians(-200.0), TurretZero.STOP_NEG_RAD, 1e-9);
    }

    /** The hand sets the +200 stop and the re-home the -200 stop: one turret, so both give one zero, not 400 deg apart. */
    @Test
    public void theHandStartAndTheReHomeGiveOneZero() {
        TurretZero z = new TurretZero();
        z.confirmAtStop(500);
        double hand = z.offsetCounts();
        long other = 500 - Math.round(Math.toRadians(400.0) * CPR);
        assertEquals(TurretZero.STOP_NEG_RAD, z.angleRad(other), 1e-3);
        z.setFromRehome(other);
        assertEquals(TurretZero.STOP_NEG_RAD, z.angleRad(other), 1e-9);
        assertEquals(hand, z.offsetCounts(), 1.0);
        assertEquals(TurretZero.STOP_POS_RAD, z.angleRad(500), 1e-3);
    }

    /** With AUTO's zero, a confirm counts only within 15 deg of the start stop: 20 deg short or the other stop is kept out. */
    @Test
    public void aConfirmOnTheWrongSideOrTwentyDegreesOffIsRefused() {
        for (double deg : new double[] {180.0, -200.0, 10.0, 190.0}) {
            TurretZero.Carry c = new TurretZero.Carry();
            c.valid = true;
            c.lastRaw = 700;
            c.offsetCounts = 700 - Math.toRadians(deg) * CPR;
            TurretZero z = new TurretZero();
            z.acceptHandoff(c, 700, 0);
            assertEquals("at " + deg, deg != 190.0, z.confirmRefused(700));
        }
    }

    @Test
    public void aConfirmAwayFromTheStopKeepsAutosZero() {
        TurretZero.Carry c = new TurretZero.Carry();
        c.valid = true;
        c.lastRaw = 700;
        // AUTO left the turret at +60 deg
        c.offsetCounts = 700 - Math.toRadians(60.0) * CPR;
        TurretZero z = new TurretZero();
        z.acceptHandoff(c, 700, 0);
        z.confirmAtStop(700);
        assertEquals(Math.toRadians(60.0), z.angleRad(700), 1e-9);
        assertEquals(TurretZero.Source.HANDOFF, z.source());
        // turned onto the stop, the confirm counts again
        long atStop = Math.round(c.offsetCounts + TurretZero.STOP_POS_RAD * CPR) + 5;
        z.update(atStop, true, 0.0, 0.0, 10.0);
        z.confirmAtStop(atStop);
        assertEquals(TurretZero.Source.HAND_AT_STOP, z.source());
        assertEquals(TurretZero.STOP_POS_RAD, z.angleRad(atStop), 1e-9);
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

    /** Turning at {@code last}, then {@code gap} missing readings, then the count {@code raw}. */
    private static TurretZero afterGap(long last, int gap, long raw) {
        TurretZero z = new TurretZero();
        z.confirmAtStop(last - 300);
        z.update(last, true, 5.0, 1.0, 0.02);
        for (int k = 0; k < gap; k++) {
            z.update(0, false, Double.NaN, 1.0, 0.02);
        }
        z.update(raw, true, 5.0, 1.0, 0.02);
        return z;
    }

    @Test
    public void aTurnThroughAShortReadGapIsNoJump() {
        long turned = 9000 + Math.round(6 * 0.02 * 5.0 * CPR);
        assertTrue(afterGap(9000, 5, turned).valid());
        assertFalse("one loop is too short for it", afterGap(9000, 0, turned).valid());
        assertFalse("a long gap may hide a hub reset", afterGap(9000, 20, turned).valid());
        assertFalse("back at 0: a reset", afterGap(9000, 5, 10).valid());
    }

    /** The hub reset in the gap, then the turret coasted on: the new count alone can't tell that from a turn. */
    @Test
    public void aHubResetInAShortGapWhileMovingLosesTheZero() {
        for (int gap = 0; gap <= 7; gap++) {
            // no farther than it can turn in that time
            long most = Math.min(2000, (long) (new TurretZero().maxRadPerS * (gap + 1) * 0.02 * CPR));
            for (long coast = -most; coast <= most; coast += 20) {
                TurretZero z = afterGap(3000, gap, coast);
                assertFalse("gap " + gap + ", count " + coast, z.valid());
                assertEquals(TurretZero.Event.ZERO_LOST, z.event());
            }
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

    /** Loops of {@code power} with a count that never changes, until the zero is lost; -1 after 2 s. */
    private static int loopsToLose(double power) {
        TurretZero z = new TurretZero();
        z.confirmAtStop(1000);
        for (int k = 1; k <= 100; k++) {
            z.update(1000, true, 0.0, power, 0.02);
            if (!z.valid()) {
                assertTrue(z.encoderDead());
                assertEquals(TurretZero.Event.ZERO_LOST, z.event());
                return k;
            }
        }
        return -1;
    }

    @Test
    public void powerWithNoCountsIsADeadEncoder() {
        assertEquals(14, loopsToLose(1.0));
        assertEquals(14, loopsToLose(-0.25));
        assertEquals("the re-home's cap may stall on the stop", -1, loopsToLose(0.2));
        assertEquals("friction", -1, loopsToLose(0.1));
    }

    /** A turret left on the other stop cannot turn down from a hand zero: the re-home's power finds that. */
    @Test
    public void aHandZeroIsHeldToTheCapUntilTheTurretHasTurnedAway() {
        TurretZero z = new TurretZero();
        z.confirmAtStop(1000);
        assertTrue(z.unproven());
        for (int k = 0; k < 100 && z.valid(); k++) {
            z.update(1000, true, 0.0, -0.2, 0.02);
        }
        assertFalse("stalled at the cap", z.valid());
        z = new TurretZero();
        z.confirmAtStop(1000);
        long raw = 1000;
        for (int k = 0; k < 20; k++) {
            raw -= Math.round(Math.toRadians(0.5) * CPR);
            z.update(raw, true, -0.4, -0.2, 0.02);
        }
        assertTrue(z.valid());
        assertFalse(z.unproven());
    }

    @Test
    public void countsThatMoveAfterwardProveTheEncoder() {
        TurretZero z = new TurretZero();
        z.confirmAtStop(1000);
        assertTrue(Double.isNaN(z.oldAngleRad(1000)));
        for (int k = 0; k < 20; k++) {
            z.update(1000, true, 0.0, 0.5, 0.02);
        }
        assertTrue(z.encoderDead());
        assertEquals(TurretZero.STOP_POS_RAD, z.oldAngleRad(1000), 1e-9);
        z.update(9000, true, 0.0, 0.0, 0.02);
        assertTrue("a jump is no motion", z.encoderDead());
        for (int k = 1; k <= 4; k++) {
            z.update(9000 + 10 * k, true, 0.0, 0.0, 0.02);
        }
        assertFalse(z.encoderDead());
        assertFalse("but the zero stays lost until the stop is found", z.valid());
        assertTrue("a jump loses the old angle", Double.isNaN(z.oldAngleRad(1000)));
        z.setFromRehome(5000);
        assertEquals("and the old zero", TurretZero.STOP_NEG_RAD, z.angleRad(5000), 1e-9);
    }

    @Test
    public void aHubResetWhileHeldLosesTheOldAngle() {
        TurretZero z = new TurretZero();
        z.confirmAtStop(1000);
        for (int k = 0; k < 20; k++) {
            z.update(1000, true, 0.0, 0.5, 0.02);
        }
        z.update(1000, true, 0.0, 0.0, 0.02);
        z.update(0, true, 0.0, 0.0, 0.02);
        assertTrue(z.encoderDead());
        assertTrue(Double.isNaN(z.oldAngleRad(0)));
    }

    @Test
    public void oneLongLoopIsNoDeadEncoder() {
        TurretZero z = new TurretZero();
        z.confirmAtStop(0);
        z.update(0, true, 0.0, 1.0, 0.02);
        z.update(0, true, 0.0, 1.0, 0.4);
        assertTrue(z.valid());
    }

    @Test
    public void aSlowOrDitheringTurretIsNoDeadEncoder() {
        TurretZero z = new TurretZero();
        z.confirmAtStop(0);
        long raw = 0;
        for (int k = 0; k < 500; k++) {
            raw += k % 2 == 0 ? 5 : 0; // 2 deg/s
            z.update(raw, true, 0.0, 0.25, 0.02);
            assertTrue("slow, loop " + k, z.valid());
        }
        for (int k = 0; k < 500; k++) {
            z.update(raw, true, 0.0, k % 20 < 10 ? -0.5 : 0.5, 0.02);
            assertTrue("dither, loop " + k, z.valid());
        }
    }

    @Test
    public void anInvalidReadIsIgnored() {
        TurretZero z = new TurretZero();
        z.confirmAtStop(1000);
        z.update(99999, false, 0.0, 0.0, 0.02);
        assertTrue(z.valid());
    }

    @Test
    public void theHandoffIsAcceptedWhenTheRawCountStillMatches() {
        TurretZero a = new TurretZero();
        a.confirmAtStop(700);
        a.confirmByTags(); // a zero the turret has borne out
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
    public void aResetEncoderAtTheHandoffIsRejected() {
        TurretZero a = new TurretZero();
        a.confirmAtStop(700);
        a.confirmByTags(); // a zero the turret has borne out
        a.update(1000, true, 0.0, 0.0, 0.02);
        TurretZero.Carry c = new TurretZero.Carry();
        a.writeCarry(c, 10 * NS);
        TurretZero b = new TurretZero();
        b.acceptHandoff(c, 0, 11 * NS);
        assertFalse(b.valid());
        assertEquals(TurretZero.Event.HANDOFF_REJECTED, b.event());
    }

    @Test
    public void aMovedTurretOrAnOldOrMissingHandoffIsRejected() {
        TurretZero a = new TurretZero();
        a.confirmAtStop(700);
        a.confirmByTags();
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
    public void aHandZeroThatNeverMovedIsNotCarriedAndOneNoTagSawIsStillUntaggedInTeleOp() {
        TurretZero a = new TurretZero();
        a.confirmAtStop(700);
        a.update(700, true, 0.0, 0.0, 0.02);
        TurretZero.Carry c = new TurretZero.Carry();
        a.writeCarry(c, 10 * NS);
        assertFalse(c.valid);
        for (long raw = 700; raw >= 700 - (long) (0.2 * CPR); raw -= 5) {
            a.update(raw, true, 0.0, -0.2, 0.02);
        }
        a.writeCarry(c, 10 * NS);
        assertTrue(c.valid);
        TurretZero b = new TurretZero();
        b.acceptHandoff(c, c.lastRaw, 11 * NS);
        assertTrue(b.valid() && b.untagged());
        b.confirmByTags();
        assertFalse(b.untagged());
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
    }

    @Test
    public void onlyACheckedZeroIsHandedOffAndTheProvenRangeRestartsOnAJump() {
        TurretZero z = new TurretZero();
        z.update(0, true, 0.0, 0.0, 0.02);
        z.update(1000, true, 0.0, 0.0, 1.0);
        z.update(0, true, 0.0, 0.0, 1.0);
        z.setFromRehome(0);
        assertFalse(z.checked());
        assertEquals(TurretZero.STOP_NEG_RAD + 1000.0 / CPR, z.provenRad(), 1e-9);
        TurretZero.Carry c = new TurretZero.Carry();
        z.writeCarry(c, 0);
        assertFalse(c.valid);
        z.update(90000, true, 0.0, 0.0, 0.02);
        z.setFromRehome(90000);
        assertEquals(TurretZero.STOP_NEG_RAD, z.provenRad(), 1e-9);
        z.confirmByTags();
        assertTrue(Double.isInfinite(z.provenRad()));
        z.writeCarry(c, 0);
        assertTrue(c.valid);
    }

    /** A turret held while its zero is unchecked gets the same zero back, still unchecked. */
    @Test
    public void aHoldDoesNotCheckAZero() {
        TurretZero z = new TurretZero();
        z.update(0, true, 0.0, 0.0, 0.02);
        z.setFromRehome(0);
        for (int k = 0; k < 20; k++) {
            z.update(0, true, 0.0, 0.5, 0.02);
        }
        assertTrue(z.encoderDead());
        z.setFromRehome(50);
        assertTrue(z.valid());
        assertFalse(z.checked());
    }
}
