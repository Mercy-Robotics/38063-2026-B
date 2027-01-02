package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.junit.Test;

/**
 * The encoder (E) and current (C) table. Both: JAM with a reverse burst. E alone: JAM at a power too low to trip C,
 * else SUSPECT, then JAM. C alone: SUSPECT, then OVERLOAD (power capped, no reverse). Stale: nothing decided.
 */
public class JamRedundancyTest {
    private static final double DT = 0.02;
    private static final double EXPECTED = 100.0;

    /** Runs {@code seconds} of loops with fixed inputs; returns the time reached. */
    private static double run(JamWatch j, double t0, double seconds, double cmd, double speed, boolean oc) {
        double t = t0;
        while (t < t0 + seconds - 1e-9) {
            t += DT;
            j.update(t, cmd, EXPECTED, speed, oc, 12.0, false, false);
        }
        return t;
    }

    private static JamWatch settled() {
        JamWatch j = new JamWatch();
        run(j, 0.0, 1.0, 1.0, EXPECTED, false);
        return j;
    }

    @Test
    public void aLongInitWithATargetIsNoWheelJam() {
        SuperRig r = new SuperRig();
        r.in.match.opModeKind = MatchInputs.Kind.AUTO;
        r.req.initConfirm = true;
        r.req.countEntry = 4;
        boolean asked = false;
        for (int k = 0; k < 1500; k++) { // 30 s
            r.state.shot.feasible = true;
            r.state.shot.wheelRadPerS = 200.0;
            r.loop();
            asked |= r.sup.aim.hasSetpoints();
            assertEquals(JamWatch.Clear.NONE, r.sup.jams[3].clear());
        }
        assertTrue("the wheel has a target in INIT", asked);
    }

    @Test
    public void bothSourcesAgreeIsAJamAndAReverseBurst() {
        JamWatch j = settled();
        boolean jam = false;
        double t = 1.0;
        while (t < 2.0 && !jam) {
            t += DT;
            j.update(t, 1.0, EXPECTED, 0.0, true, 12.0, false, false);
            jam = j.event() == JamWatch.Event.JAM_BOTH;
        }
        assertTrue(jam);
        assertEquals(JamWatch.Clear.REVERSE, j.clear());
 assertEquals(-j.unjamMaxPower, j.apply(t, 1.0), 0.0);
    }

    @Test
    public void encoderAloneAtLowPowerIsAJam() {
        JamWatch j = new JamWatch();
        run(j, 0.0, 1.0, 0.3, EXPECTED, false);
        boolean jam = false;
        double t = 1.0;
        while (t < 2.0 && !jam) {
            t += DT;
            j.update(t, 0.3, EXPECTED, 0.0, false, 12.0, false, false);
            jam = j.event() == JamWatch.Event.JAM_ENC_LOW_POWER;
        }
        assertTrue(jam);
        assertEquals(0, j.disagreements());
    }

    @Test
    public void encoderAloneIsSuspectThenAJam() {
        JamWatch j = settled();
        double t = 1.0;
        boolean suspect = false;
        boolean jam = false;
        while (t < 3.0 && !jam) {
            t += DT;
            j.update(t, 1.0, EXPECTED, 0.0, false, 12.0, false, false);
            suspect |= j.result() == JamWatch.Result.SUSPECT_ENC;
            jam = j.event() == JamWatch.Event.JAM_ONE_SOURCE_ENC;
        }
        assertTrue(suspect);
        assertTrue(jam);
        assertTrue(t - 1.0 >= j.encOnlyEscalateS - 1e-6);
    }

    @Test
    public void currentAloneIsAnOverloadThatCapsPowerAndNeverReverses() {
        JamWatch j = settled();
        double t = 1.0;
        boolean overload = false;
        while (t < 4.0 && !overload) {
            t += DT;
            j.update(t, 1.0, EXPECTED, EXPECTED, true, 12.0, false, false);
            assertEquals(JamWatch.Clear.NONE, j.clear());
            overload = j.result() == JamWatch.Result.OVERLOAD;
        }
        assertTrue(overload);
        assertEquals(j.overloadCapFrac, j.apply(t, 1.0), 1e-12);
        assertEquals(-j.overloadCapFrac, j.apply(t, -1.0), 1e-12);
        assertEquals(1.0, j.apply(t + j.overloadCapS + 0.1, 1.0), 0.0);
    }

    @Test
    public void neitherIsNormalAndStaleDecidesNothing() {
        JamWatch j = settled();
        assertEquals(JamWatch.Result.NORMAL, j.result());
        assertTrue(Double.isNaN(j.overridePower()));
        double t = 1.0;
        for (int k = 0; k < 200; k++) {
            t += DT;
            j.update(t, 1.0, EXPECTED, 0.0, true, 12.0, true, false);
            assertEquals(JamWatch.Result.NORMAL, j.result());
        }
        for (int k = 0; k < 5; k++) {
            t += DT;
            j.update(t, 1.0, EXPECTED, Double.NaN, true, 12.0, false, false);
            assertEquals(JamWatch.Result.NORMAL, j.result());
        }
    }

    @Test
    public void inrushAfterAPowerStepIsMasked() {
        JamWatch j = new JamWatch();
        run(j, 0.0, 0.5, 0.0, 0.0, false);
        double t = 0.5;
        for (double end = t + j.ignoreAfterStepS - DT; t < end; ) {
            t += DT;
            j.update(t, 1.0, EXPECTED, EXPECTED, true, 12.0, false, false);
            assertEquals(JamWatch.Result.NORMAL, j.result());
        }
    }

    @Test
    public void spinUpIgnoresTheCurrentBit() {
        JamWatch j = settled();
        double t = 1.0;
        for (int k = 0; k < 200; k++) {
            t += DT;
            j.update(t, 1.0, EXPECTED, EXPECTED, true, 12.0, false, true);
            assertEquals(JamWatch.Result.NORMAL, j.result());
        }
    }

    @Test
    public void loneEpisodesAreDisagreementsAndRaiseOnce() {
        JamWatch j = settled();
        double t = 1.0;
        int raised = 0;
        for (int e = 0; e < j.disagreeLimit + 2; e++) {
            for (int k = 0; k < 20; k++) {
                t += DT;
                j.update(t, 1.0, EXPECTED, EXPECTED, true, 12.0, false, false);
            }
            for (int k = 0; k < 5; k++) {
                t += DT;
                j.update(t, 1.0, EXPECTED, EXPECTED, false, 12.0, false, false);
                raised += j.event() == JamWatch.Event.JAM_SENSOR_DISAGREE ? 1 : 0;
            }
        }
        assertTrue(j.disagreeRaised());
        assertEquals(1, raised);
    }

    @Test
    public void aBitStuckWhileStoppedIsIgnoredFromThenOn() {
        JamWatch j = new JamWatch();
        double t = run(j, 0.0, j.stuckS + 0.1, 0.0, 0.0, true);
        t = run(j, t, 2.0, 1.0, EXPECTED, true);
        assertEquals("the stuck bit never trips an overload", JamWatch.Result.NORMAL, j.result());
    }

    @Test
    public void aBurstThatSeesNoMotionAndNoCurrentMarksTheEncoder() {
        JamWatch j = settled();
        double t = 1.0;
        while (j.clear() != JamWatch.Clear.REVERSE && t < 3.0) {
            t += DT;
            j.update(t, 1.0, EXPECTED, 0.0, false, 12.0, false, false);
        }
        boolean suspect = false;
        while (j.clear() == JamWatch.Clear.REVERSE && t < 4.0) {
            t += DT;
            j.update(t, 1.0, EXPECTED, 0.0, false, 12.0, false, false);
            suspect |= j.event() == JamWatch.Event.ENCODER_SUSPECT;
        }
        assertTrue(suspect);
        assertTrue(j.encoderSuspect());
        assertEquals(JamWatch.Clear.RETRY, j.clear());
    }

    /** At 3 V a stalled indexer draws too little to trip the alert: its silence says nothing about the encoder. */
    @Test
    public void aWeakBurstWithoutMotionDoesNotBlameTheEncoder() {
        for (double burst : new double[] {0.25, 1.0}) {
            JamWatch j = settled();
            j.unjamMaxPower = burst;
            double t = 1.0;
            while (!j.bursting() && t < 3.0) {
                t = run(j, t, DT, 1.0, 0.0, true);
            }
            run(j, t, 0.4, -burst, 0.0, false);
            assertEquals("burst " + burst, burst == 1.0, j.encoderSuspect());
        }
    }

    /** The driver's own reverse straight after a stalled burst is the same stall: no second 0.2 s of it. */
    @Test
    public void aReverseAfterAStalledBurstIsNoNewTry() {
        JamWatch j = settled();
        j.reverseStallS = 0.2;
        double t = 1.0;
        while (!j.bursting() && t < 3.0) {
            t = run(j, t, DT, 1.0, 0.0, true);
        }
        while (j.bursting()) {
            t = run(j, t, DT, -0.4, 0.0, true);
        }
        run(j, t, 2 * DT, -0.4, 0.0, true);
        assertTrue(j.faulted());
    }

    @Test
    public void lettingGoOfAStalledReverseFeedsAgainButKeepsThePause() {
        JamWatch j = settled();
        j.reverseStallS = 0.2;
        double t = 1.0;
        for (int press = 1; press <= 3; press++) {
            j.clearFaultByDriver(t);
            assertFalse("press " + press, j.faulted());
            t = run(j, t, 0.4, -0.4, 0.0, false);
            assertTrue("press " + press, j.faulted());
            j.driverReverseEnded();
            assertEquals("forward after press " + press, 1.0, j.apply(t, 1.0), 0.0);
        }
        j.clearFaultByDriver(t + DT);
        assertEquals("the fourth waits", 0.0, j.apply(t, -0.4), 0.0);
        j.driverReverseEnded();
        t = run(j, t, 0.5, 1.0, EXPECTED, false);
        assertEquals(1.0, j.apply(t, 1.0), 0.0);
        t += j.reversePauseS;
        j.clearFaultByDriver(t);
        assertEquals("after the pause", -0.4, j.apply(t, -0.4), 0.0);
    }

    @Test
    public void aFaultAfterThreeTriesStaysThroughAStalledReverse() {
        JamWatch j = settled();
        j.reverseStallS = 0.2;
        double t = 1.0;
        while (!j.faulted() && t < 30.0) {
            t = run(j, t, DT, j.bursting() ? -0.4 : 1.0, 0.0, true);
        }
        j.driverReverseEnded();
        assertTrue(j.faulted());
        j.clearFaultByDriver(t);
        t = run(j, t, 0.4, -0.4, 0.0, false);
        j.driverReverseEnded();
        assertTrue("the reverse did not turn it", j.faulted());
        j.clearFaultByDriver(t);
        t = run(j, t, 0.4, -0.4, EXPECTED, false);
        t = run(j, t, 0.4, -0.4, 0.0, false);
        j.driverReverseEnded();
        assertFalse("it turned", j.faulted());
    }

    /** Feeding on and off with long rests: a motor that never turned gets no new tries, one that turned does. */
    @Test
    public void restsAloneGiveNoNewTries() {
        for (boolean turns : new boolean[] {false, true}) {
            JamWatch j = settled();
            double t = 1.0;
            for (int i = 0; i < 6; i++) {
                for (int k = 0; k < 75 && !j.bursting(); k++) {
                    t = run(j, t, DT, 1.0, 0.0, true);
                }
                t = run(j, t, 0.4, -j.unjamMaxPower, 0.0, true);
                t = run(j, t, 2.0, 0.0, 0.0, false);
                if (turns) {
                    t = run(j, t, 1.0, 1.0, EXPECTED, false);
                    t = run(j, t, 1.0, 0.0, 0.0, false);
                }
            }
            assertEquals("turned between: " + turns, !turns, j.faulted());
        }
    }

    /** A jam felt by the encoder alone, and no reverse moves it: short bursts, three tries, then a fault. */
    @Test
    public void stalledBurstsEndEarlyAndAreLimited() {
        JamWatch j = settled();
        j.reverseStallS = 0.2;
        double t = 1.0;
        double back = 0.0;
        double cmd = 1.0;
        int bursts = 0;
        while (!j.faulted() && t < 10.0) {
            t += DT;
            boolean was = j.bursting();
            j.update(t, cmd, Math.abs(cmd) * EXPECTED, 0.0, false, 12.0, false, false);
            cmd = j.apply(t, 1.0);
            bursts += j.bursting() && !was ? 1 : 0;
            back = j.bursting() ? back + DT : 0.0;
            assertTrue("a stalled burst of " + back, back <= j.reverseStallS + 2 * DT + 1e-9);
        }
        assertTrue(j.faulted());
        assertEquals(j.maxTries, bursts);
    }

    @Test
    public void aBurstEndsWithNoDataToo() {
        JamWatch j = settled();
        double t = 1.0;
        while (!j.bursting() && t < 3.0) {
            t += DT;
            j.update(t, 1.0, EXPECTED, 0.0, true, 12.0, false, false);
        }
        assertTrue(j.bursting());
        for (double end = t + j.burstS + DT; t < end; ) {
            t += DT;
            j.update(t, -0.4, EXPECTED, 0.0, false, 12.0, true, false);
        }
        assertFalse(j.bursting());
    }

    @Test
    public void tooManyTriesIsAFaultWithZeroPowerUntilInit() {
        JamWatch j = settled();
        double t = 1.0;
        while (!j.faulted() && t < 30.0) {
            t += DT;
            j.update(t, 1.0, EXPECTED, 0.0, true, 12.0, false, false);
        }
        assertTrue(j.faulted());
        assertEquals(0.0, j.apply(t, 1.0), 0.0);
        assertEquals(JamWatch.Result.JAM, j.result());
        j.resetForInit();
        assertFalse(j.faulted());
        assertEquals(1.0, j.apply(t, 1.0), 0.0);
    }
}
