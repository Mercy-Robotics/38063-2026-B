package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * JamWatch (M5-PLAN.md 1.1 SUPER row; ARCHITECTURE.md 7.2 J1): the encoder (E) and current (C) redundancy table, for
 * every EH motor (intake, indexer, lift, flywheel). E and C agree: JAM, reverse burst. E alone at a power too low to
 * trip C: JAM. E alone otherwise: SUSPECT, then JAM after the one-source time. C alone: SUSPECT, then OVERLOAD (power
 * capped, no reverse). Both stale: nothing decided. Lone episodes count as disagreements.
 */
public class JamRedundancyTest {
    private static final String[] MOTORS = {"Intake", "Indexer", "Lift", "Flywheel"};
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

    private static JamWatch settled(String name) {
        JamWatch j = new JamWatch(name, 9.2);
        run(j, 0.0, 1.0, 1.0, EXPECTED, false);
        return j;
    }

    @Test
    public void bothSourcesAgreeIsAJamAndAReverseBurst() {
        for (String m : MOTORS) {
            JamWatch j = settled(m);
            assertEquals(m, j.name());
            boolean jam = false;
            double t = 1.0;
            while (t < 2.0 && !jam) {
                t += DT;
                j.update(t, 1.0, EXPECTED, 0.0, true, 12.0, false, false);
                jam = j.event() == JamWatch.Event.JAM_BOTH;
            }
            assertTrue(m, jam);
            assertEquals(m, JamWatch.Clear.REVERSE, j.clear());
            assertTrue(m, j.clearing());
            assertEquals(m, -j.unjamMaxPower, j.apply(t, 1.0), 0.0);
        }
    }

    @Test
    public void encoderAloneAtLowPowerIsAJam() {
        for (String m : MOTORS) {
            JamWatch j = new JamWatch(m, 9.2);
            run(j, 0.0, 1.0, 0.3, EXPECTED, false);
            boolean jam = false;
            double t = 1.0;
            while (t < 2.0 && !jam) {
                t += DT;
                j.update(t, 0.3, EXPECTED, 0.0, false, 12.0, false, false);
                jam = j.event() == JamWatch.Event.JAM_ENC_LOW_POWER;
            }
            assertTrue(m, jam);
            assertEquals(m, 0, j.disagreements());
        }
    }

    @Test
    public void encoderAloneIsSuspectThenAJam() {
        for (String m : MOTORS) {
            JamWatch j = settled(m);
            double t = 1.0;
            boolean suspect = false;
            boolean jam = false;
            while (t < 3.0 && !jam) {
                t += DT;
                j.update(t, 1.0, EXPECTED, 0.0, false, 12.0, false, false);
                suspect |= j.result() == JamWatch.Result.SUSPECT_ENC;
                jam = j.event() == JamWatch.Event.JAM_ONE_SOURCE_ENC;
            }
            assertTrue(m, suspect);
            assertTrue(m, jam);
            assertTrue(m, t - 1.0 >= j.encOnlyEscalateS - 1e-6);
        }
    }

    @Test
    public void currentAloneIsAnOverloadThatCapsPowerAndNeverReverses() {
        for (String m : MOTORS) {
            JamWatch j = settled(m);
            double t = 1.0;
            boolean overload = false;
            while (t < 4.0 && !overload) {
                t += DT;
                j.update(t, 1.0, EXPECTED, EXPECTED, true, 12.0, false, false);
                assertFalse(m, j.clearing());
                overload = j.result() == JamWatch.Result.OVERLOAD;
            }
            assertTrue(m, overload);
            assertEquals(m, j.overloadCapFrac, j.apply(t, 1.0), 1e-12);
            assertEquals(m, -j.overloadCapFrac, j.apply(t, -1.0), 1e-12);
            assertEquals(m, 1.0, j.apply(t + j.overloadCapS + 0.1, 1.0), 0.0);
        }
    }

    @Test
    public void neitherIsNormalAndStaleDecidesNothing() {
        for (String m : MOTORS) {
            JamWatch j = settled(m);
            assertEquals(JamWatch.Result.NORMAL, j.result());
            assertTrue(Double.isNaN(j.overridePower()));
            double t = 1.0;
            for (int k = 0; k < 200; k++) {
                t += DT;
                j.update(t, 1.0, EXPECTED, 0.0, true, 12.0, true, false);
                assertEquals(m, JamWatch.Result.NORMAL, j.result());
            }
            for (int k = 0; k < 5; k++) {
                t += DT;
                j.update(t, 1.0, EXPECTED, Double.NaN, true, 12.0, false, false);
                assertEquals(m, JamWatch.Result.NORMAL, j.result());
            }
        }
    }

    @Test
    public void inrushAfterAPowerStepIsMasked() {
        for (String m : MOTORS) {
            JamWatch j = new JamWatch(m, 9.2);
            run(j, 0.0, 0.5, 0.0, 0.0, false);
            double t = 0.5;
            for (double end = t + j.ignoreAfterStepS - DT; t < end; ) {
                t += DT;
                j.update(t, 1.0, EXPECTED, EXPECTED, true, 12.0, false, false);
                assertEquals(m, JamWatch.Result.NORMAL, j.result());
            }
        }
    }

    @Test
    public void spinUpIgnoresTheCurrentBit() {
        JamWatch j = settled("Flywheel");
        double t = 1.0;
        for (int k = 0; k < 200; k++) {
            t += DT;
            j.update(t, 1.0, EXPECTED, EXPECTED, true, 12.0, false, true);
            assertEquals(JamWatch.Result.NORMAL, j.result());
        }
    }

    @Test
    public void loneEpisodesAreDisagreementsAndRaiseOnce() {
        JamWatch j = settled("Intake");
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
        assertEquals(JamWatch.Lone.CURRENT, j.lone());
    }

    @Test
    public void aBitStuckWhileStoppedIsIgnoredFromThenOn() {
        JamWatch j = new JamWatch("Lift", 9.2);
        double t = run(j, 0.0, j.stuckS + 0.1, 0.0, 0.0, true);
        assertTrue(j.currentIgnored());
        t = run(j, t, 2.0, 1.0, EXPECTED, true);
        assertEquals("the stuck bit never trips an overload", JamWatch.Result.NORMAL, j.result());
    }

    @Test
    public void aBurstThatSeesNoMotionAndNoCurrentMarksTheEncoder() {
        JamWatch j = settled("Indexer");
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

    @Test
    public void tooManyTriesIsAFaultWithZeroPowerUntilInit() {
        JamWatch j = settled("Intake");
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
