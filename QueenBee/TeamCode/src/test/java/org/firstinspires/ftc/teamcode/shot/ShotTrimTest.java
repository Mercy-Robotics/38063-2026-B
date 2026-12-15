package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.junit.Test;

/**
 * ShotTrim (SHOT-PHYSICS.md 15; M4-PLAN.md 1.1): keyed by piece, lift state, and range bin; bounded and rate-limited;
 * applied exactly once (the command divides by 1 + trimV and subtracts trimPsi, the check multiplies and adds back, so
 * the trimmed check equals the truth crossing within 1 mm); frozen under MATCH_LOCK; logged.
 */
public class ShotTrimTest {
    private static final double DEG = Math.PI / 180.0;

    @Test
    public void binsByRange() {
        assertEquals(0, ShotTrim.bin(0.2));
        assertEquals(0, ShotTrim.bin(0.6));
        assertEquals(0, ShotTrim.bin(1.09));
        assertEquals(1, ShotTrim.bin(1.1));
        assertEquals(ShotTrim.BINS - 1, ShotTrim.bin(30.0));
        assertEquals(0, ShotTrim.bin(Double.NaN));
    }

    @Test
    public void appliedOnceRoundTrips() {
        ShotParams p = ShotFixtures.freshParams();
        p.trimVPollenDown[2] = 0.02;
        p.trimPsiPollenDownRad[2] = 0.5 * DEG;
        ShotTrim t = new ShotTrim(p, false);
        double r = 1.8; // bin 2
        double cmd = t.commandSpeed(7.0, ShotParams.POLLEN, false, r);
        assertEquals(7.0 / 1.02, cmd, 1e-12);
        assertEquals(7.0, t.trueSpeed(cmd, ShotParams.POLLEN, false, r), 1e-12);
        double az = t.commandAzimuth(0.3, ShotParams.POLLEN, false, r);
        assertEquals(0.3 - 0.5 * DEG, az, 1e-15);
        assertEquals(0.3, t.trueAzimuth(az, ShotParams.POLLEN, false, r), 1e-15);
        // another key is untouched
        assertEquals(0.0, t.trimV(ShotParams.POLLEN, true, r), 0.0);
        assertEquals(0.0, t.trimV(ShotParams.NECTAR, false, r), 0.0);
        assertEquals(0.0, t.trimV(ShotParams.POLLEN, false, 0.7), 0.0);
    }

    @Test
    public void seedClampsToTheBounds() {
        ShotParams p = ShotFixtures.freshParams();
        p.trimVNectarRaised[0] = 0.5;
        p.trimPsiNectarRaisedRad[0] = -10 * DEG;
        ShotTrim t = new ShotTrim(p, false);
        assertEquals(p.trimVMaxRel, t.trimV(ShotParams.NECTAR, true, 0.7), 0.0);
        assertEquals(-p.trimPsiMaxRad, t.trimPsi(ShotParams.NECTAR, true, 0.7), 0.0);
        assertTrue(t.refitNeeded);
    }

    /** The trimmed solver's check crosses where the untrimmed one does (truth = model with the trim), within 1 mm. */
    @Test
    public void trimmedCheckEqualsTheTruthCrossing() {
        MovingShotSolverTest.Rig plain = new MovingShotSolverTest.Rig().at(1.9, 0.1, 0.4);
        plain.settleLoops(3);
        ShotParams p = ShotFixtures.freshParams();
        int b = ShotTrim.bin(1.9);
        p.trimVPollenDown[b] = 0.015;
        p.trimPsiPollenDownRad[b] = 0.4 * DEG;
        MovingShotSolverTest.Rig trimmed = new MovingShotSolverTest.Rig(p, false).at(1.9, 0.1, 0.4);
        trimmed.settleLoops(3);
        assertTrue(plain.sol.feasible && trimmed.sol.feasible);
        assertEquals(plain.sol.thetaGRad, trimmed.sol.thetaGRad, 1e-9);
        // the command carries the trim once: a lower model speed and a turned-back azimuth
        assertTrue(trimmed.sol.wheelRadPerS < plain.sol.wheelRadPerS);
        assertEquals(plain.sol.turretRad - 0.4 * DEG, trimmed.sol.turretRad, 0.05 * DEG);
        // the check (truth = trimmed model) crosses the plane at the same point
        Crossing a = plain.solver.crossing;
        Crossing c = trimmed.solver.crossing;
        double e = Math.sqrt((a.x - c.x) * (a.x - c.x) + (a.y - c.y) * (a.y - c.y) + (a.z - c.z) * (a.z - c.z));
        assertTrue("crossing differs by " + e, e < 0.001);
    }

    private static ShotRecord record(double seenLat, double seenVert) {
        ShotRecord r = new ShotRecord();
        r.solution.piece = BallType.POLLEN;
        r.solution.sigmaLat = 0.03;
        r.solution.sigmaVert = 0.04;
        r.mark(ShotRecord.RESULT_MISS, 0);
        r.seenLatM = seenLat;
        r.seenVertM = seenVert;
        return r;
    }

    @Test
    public void learnsBoundedAndRateLimited() {
        ShotParams p = ShotFixtures.freshParams();
        ShotTrim t = new ShotTrim(p, false);
        double range = 2.0;
        double vertPerV = 1.5; // m of crossing height per unit relative speed
        for (int i = 0; i < 500; i++) {
            double before = t.trimV(ShotParams.POLLEN, false, range);
            assertTrue(t.addRecord(record(0.2, 0.3), range, false, vertPerV));
            double step = t.trimV(ShotParams.POLLEN, false, range) - before;
            assertTrue("rate " + step, Math.abs(step) <= p.trimRateVRel + 1e-15);
        }
        assertEquals(p.trimVMaxRel, Math.abs(t.trimV(ShotParams.POLLEN, false, range)), 1e-12);
        assertEquals(p.trimPsiMaxRad, Math.abs(t.trimPsi(ShotParams.POLLEN, false, range)), 1e-12);
        assertTrue(t.refitNeeded);
        assertEquals(ShotParams.POLLEN, t.lastPiece);
        assertEquals(ShotTrim.bin(range), t.lastBin);
        // logged
        LogRecord rec = new LogRecord(128);
        t.write(rec);
        rec.flip();
        ShotTrim back = new ShotTrim(p, false);
        back.read(rec);
        assertEquals(t.updates, back.updates);
        assertEquals(t.lastDeltaVRel, back.lastDeltaVRel, 0.0);
        assertEquals(t.lastBin, back.lastBin);
    }

    @Test
    public void frozenUnderMatchLock() {
        ShotParams p = ShotFixtures.freshParams();
        ShotTrim t = new ShotTrim(p, true);
        assertTrue(t.frozen());
        assertFalse(t.addRecord(record(0.1, 0.1), 2.0, false, 1.5));
        assertEquals(0.0, t.trimV(ShotParams.POLLEN, false, 2.0), 0.0);
        assertEquals(0, t.updates);
    }

    @Test
    public void refusesUnusableRecords() {
        ShotTrim t = new ShotTrim(ShotFixtures.freshParams(), false);
        ShotRecord r = record(Double.NaN, 0.1);
        assertFalse(t.addRecord(r, 2.0, false, 1.5));
        r = record(0.1, 0.1);
        r.solution.piece = BallType.UNKNOWN;
        assertFalse(t.addRecord(r, 2.0, false, 1.5));
        assertFalse(t.addRecord(record(0.1, 0.1), 2.0, false, Double.NaN));
        assertFalse(t.addRecord(record(0.1, 0.1), 2.0, false, 0.0));
        ShotRecord none = new ShotRecord();
        assertFalse(t.addRecord(none, 2.0, false, 1.5));
    }
}
