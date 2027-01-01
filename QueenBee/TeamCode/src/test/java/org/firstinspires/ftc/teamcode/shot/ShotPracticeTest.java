package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.shot.ShotPractice.Mark;
import org.junit.Test;

/** The mark rules on exact shots; the noisy worlds are in {@code sim/shot/ShotPracticeSimTest}. */
public class ShotPracticeTest {
    private static final int POLLEN = ShotParams.POLLEN;
    private static final int NECTAR = ShotParams.NECTAR;
    private static final int N = ShotPractice.SHOTS_PER_PIECE;
    private final ShotParams p = new ShotParams();
    private final ShotPractice fit = new ShotPractice();

    private static ShotPractice.Shot shot(int piece, double eta0, double dalphaRad) {
        ShotPractice.Shot s = new ShotPractice.Shot();
        s.piece = piece;
        s.eta0 = eta0;
        s.dalphaRad = dalphaRad;
        s.vertPerVRel = 3.0;
        s.vertPerRad = 0.3;
        s.roomUpM = 0.10;
        s.roomDownM = 0.16;
        s.sigmaVertM = 0.05;
        s.ballDiameterM = 0.07;
        return s;
    }

    /** What a shot without scatter would do when the real ratio is {@code real}. */
    private static Mark seen(ShotPractice.Shot s, double real) {
        double h = s.vertPerVRel * (real / s.eta0 - 1.0);
        double r = 0.5 * s.ballDiameterM;
        return h < -s.roomDownM - r ? Mark.SHORT : h < s.roomUpM + r ? Mark.GOOD
                : h < s.roomUpM + 2.0 * r ? Mark.HIGH : Mark.LONG;
    }

    /** All the marks of one piece; {@code wrongAt} is pressed wrong. */
    private void practice(int piece, double real, int wrongAt, Mark wrong) {
        for (int i = 0; i < N; i++) {
            ShotPractice.Shot s = shot(piece, fit.aimEta0(piece), fit.dalphaRad(piece));
            assertTrue(fit.mark(s, i == wrongAt ? wrong : seen(s, real)));
        }
    }

    @Test
    public void aFirstCalibrationIsSavedPerPiece() {
        fit.start(p);
        practice(POLLEN, 0.66, -1, null);
        assertEquals("NECTAR has no marks", p.eta0Nectar, fit.eta0(NECTAR), 0.0);
        assertEquals(N, fit.shotsLeft(NECTAR));
        practice(NECTAR, 0.80, -1, null);
        assertFalse(fit.shared());
        assertEquals(Mark.GOOD, seen(shot(POLLEN, fit.keptEta0(POLLEN), 0.0), 0.66));
        assertEquals(Mark.GOOD, seen(shot(NECTAR, fit.keptEta0(NECTAR), 0.0), 0.80));
    }

    @Test
    public void oneWrongPressAnywhereCannotSpoilTheValue() {
        for (double real : new double[] {0.68, 0.758, 0.83}) {
            for (int at = 0; at < N; at++) {
                for (Mark m : Mark.values()) {
                    fit.begin(p);
                    practice(POLLEN, real, at, m);
                    double got = fit.keptEta0(POLLEN);
                    // still shots go in from 2% fast to 5% slow (docs/FIELD-RUNBOOK.md)
                    assertTrue(real + " press " + at + " " + m + " " + got, got > 0.98 * real && got < 1.05 * real);
                }
            }
        }
    }

    @Test
    public void aMissingMarkChangesNothing() {
        fit.start(p);
        ShotPractice.Shot blind = shot(POLLEN, p.eta0Pollen, 0.0);
        blind.sigmaVertM = Double.NaN;
        assertFalse(fit.mark(blind, Mark.SHORT));
        assertEquals(p.eta0Pollen, fit.eta0(POLLEN), 0.0);
        assertEquals(N, fit.shotsLeft(POLLEN));
    }

    @Test
    public void oneSessionMovesAValueOnlySoFar() {
        fit.start(p);
        for (int i = 0; i < 10 * N; i++) {
            fit.mark(shot(POLLEN, fit.eta0(POLLEN), fit.dalphaRad(POLLEN)), Mark.LONG);
            fit.mark(shot(NECTAR, fit.eta0(NECTAR), fit.dalphaRad(NECTAR)), Mark.SHORT);
        }
        assertTrue(fit.eta0(POLLEN) <= p.eta0Pollen * (1.0 + ShotPractice.SPAN_REL) + 1e-9);
        assertTrue(fit.eta0(NECTAR) >= p.eta0Nectar * (1.0 - ShotPractice.SPAN_REL) - 1e-9);
        assertTrue(Math.abs(fit.dalphaRad(POLLEN)) <= ShotPractice.ANGLE_SPAN_RAD);
        p.eta0Pollen = 0.70;
        p.eta0Nectar = 0.68;
        fit.begin(p);
        for (int i = 0; i < 10 * N; i++) {
            fit.mark(shot(POLLEN, fit.eta0(POLLEN), 0.0), Mark.SHORT);
        }
        assertTrue(fit.eta0(POLLEN) >= 0.70 * (1.0 - ShotPractice.WEAR_SPAN_REL) - 1e-9);
    }

    @Test
    public void unlearnedNectarOnWornWheelsIsFittedAlone() {
        p.eta0Pollen = 0.70; // learned; NECTAR still has the shipped guess
        fit.start(p);
        assertFalse(fit.shared());
        practice(POLLEN, 0.64, -1, null); // the wheels wore since
        assertEquals("wear seen on POLLEN must not touch a guess", p.eta0Nectar, fit.eta0(NECTAR), 0.0);
        practice(NECTAR, 0.66, -1, null);
        assertEquals(Mark.GOOD, seen(shot(POLLEN, fit.keptEta0(POLLEN), 0.0), 0.64));
        assertEquals(Mark.GOOD, seen(shot(NECTAR, fit.keptEta0(NECTAR), 0.0), 0.66));
    }

    @Test
    public void onceBothAreLearnedWearIsShared() {
        p.eta0Pollen = 0.70;
        p.eta0Nectar = 0.68;
        fit.start(p);
        assertTrue(fit.shared());
        practice(POLLEN, 0.63, -1, null);
        assertEquals(0, fit.shotsLeft(NECTAR));
        assertEquals(fit.keptEta0(POLLEN) / 0.70, fit.keptEta0(NECTAR) / 0.68, 1e-12);
        assertTrue(fit.keptEta0(NECTAR) < 0.66);
        assertEquals("the angles stay", p.dalphaNectarRad, fit.keptDalphaRad(NECTAR), 0.0);
    }

    @Test
    public void aStoppedSessionGoesOnAndAHalfDonePieceKeepsItsOldValue() {
        fit.start(p);
        for (int i = 0; i < N - 1; i++) {
            fit.mark(shot(POLLEN, fit.eta0(POLLEN), 0.0), Mark.LONG);
        }
        fit.stop();
        assertEquals(p.eta0Pollen, fit.keptEta0(POLLEN), 0.0);
        fit.start(p);
        assertEquals(1, fit.shotsLeft(POLLEN));
        fit.stop();
        p.eta0Pollen = 0.71; // edited in Kinetic: the old marks no longer fit
        fit.start(p);
        assertEquals(N, fit.shotsLeft(POLLEN));
    }
}
