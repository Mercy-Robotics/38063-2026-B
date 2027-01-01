package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.core.CountingKineticPort;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.io.IndexerInputs;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.junit.Test;

public class IndexerTest {
    private final Indexer ix = new Indexer(null);
    private final IndexerInputs in = new IndexerInputs();

    private void color(int r, int g, int b, double distMm) {
        in.s1Fresh = true;
        in.s1Red = r;
        in.s1Green = g;
        in.s1Blue = b;
        in.s1DistMm = distMm;
    }

    @Test
    public void aFailedS1ReadIsNeitherABallNorTheEndOfOne() {
        color(0, 0, 0, 0.0);
        ix.read(in, Alliance.RED, 0.0);
        assertFalse("0 mm is no ball", ix.s1Present());
        color(100, 200, 50, 20.0);
        ix.read(in, Alliance.RED, 0.02);
        assertTrue(ix.s1PassStart());
        color(100, 200, 50, Double.NaN);
        ix.read(in, Alliance.RED, 0.04);
        assertFalse("the pass goes on", ix.s1PassEnd());
        assertTrue(ix.s1Present());
        for (int i = 0; i < ix.s1LostReads; i++) {
            ix.read(in, Alliance.RED, 0.06 + 0.02 * i);
        }
        assertFalse("a run of them is an empty lane", ix.s1Present());
    }

    @Test
    public void itIsAKineticRollerThroughThePort() {
        CountingKineticPort port = new CountingKineticPort();
        Indexer i = Indexer.create(port);
        assertEquals(1, port.mechanismControls);
        assertEquals(KineticMechanismControl.Type.ROLLER, i.control().type());
    }

    @Test
    public void s2IsDebouncedWithOneEdgeEachWay() {
        double t = 0.0;
        ix.read(in, Alliance.RED, t);
        in.s2Blocked = true;
        ix.read(in, Alliance.RED, t += 0.001);
        assertFalse("not yet held for the rise time", ix.s2Blocked());
        in.s2Blocked = false;
        ix.read(in, Alliance.RED, t += 0.001);
        in.s2Blocked = true;
        ix.read(in, Alliance.RED, t += 0.001);
        ix.read(in, Alliance.RED, t += ix.s2RiseS);
        assertTrue(ix.s2Blocked());
        assertTrue(ix.s2Rising());
        ix.read(in, Alliance.RED, t += 0.001);
        assertFalse("one edge", ix.s2Rising());
        in.s2Blocked = false;
        ix.read(in, Alliance.RED, t += 0.001);
        assertTrue(ix.s2Blocked());
        ix.read(in, Alliance.RED, t += ix.s2FallS);
        assertFalse(ix.s2Blocked());
        assertTrue(ix.s2Falling());
    }

    @Test
    public void aBallPulledBackOffS2IsNotReleased() {
        IndexerOutputs out = new IndexerOutputs();
        in.s2Blocked = true;
        ix.read(in, Alliance.RED, 0.0);
        ix.read(in, Alliance.RED, 0.02);
        ix.apply(in, -0.4, 0.0, 12.0, 0.02, out);
        ix.read(in, Alliance.RED, 0.04);
        ix.apply(in, 0.9, 0.0, 12.0, 0.02, out);
        in.s2Blocked = false;
        ix.read(in, Alliance.RED, 0.06);
        ix.read(in, Alliance.RED, 0.08);
        assertFalse(ix.s2Blocked());
        assertFalse("the reverse pulled it back", ix.s2Falling());
    }

    @Test
    public void s1VotesAType() {
        color(200, 180, 10, 20.0);
        ix.read(in, Alliance.RED, 0.0);
        assertTrue(ix.s1PassStart());
        assertTrue(ix.freshSampleThisLoop());
        assertEquals(BallType.POLLEN, ix.lastSampleType());
        ix.read(in, Alliance.RED, 0.01);
        assertEquals(BallType.POLLEN, ix.vote());
        color(200, 10, 10, 20.0);
        ix.read(in, Alliance.RED, 0.02);
        ix.read(in, Alliance.RED, 0.03);
        assertEquals("2 of 4 is no majority", BallType.UNKNOWN, ix.vote());
        color(10, 10, 200, 20.0);
        ix.read(in, Alliance.RED, 0.04);
        assertEquals(BallType.UNKNOWN, ix.vote());
        ix.read(in, Alliance.RED, 0.045);
        assertEquals("opponent samples win ties (2, 2, 2)", BallType.OPPONENT_NECTAR, ix.vote());
        color(0, 0, 0, 200.0);
        ix.read(in, Alliance.RED, 0.05);
        assertTrue(ix.s1PassEnd());
        assertFalse(ix.s1Present());
        color(10, 10, 200, 20.0);
        ix.read(in, Alliance.BLUE, 0.06);
        assertEquals("a new pass resets the vote", 1, ix.voteSamples());
        assertEquals(BallType.OWN_NECTAR, ix.vote());
    }

    @Test
    public void staleOrFarReadsAreNotSamples() {
        in.s1Fresh = false;
        in.s1DistMm = 10.0;
        ix.read(in, Alliance.RED, 0.0);
        assertFalse(ix.s1Present());
        color(200, 180, 10, Double.NaN);
        ix.read(in, Alliance.RED, 0.01);
        assertFalse(ix.s1Present());
        assertEquals(BallType.UNKNOWN, ix.vote());
    }

    @Test
    public void outputsAreClampedAndNanSafe() {
        IndexerOutputs out = new IndexerOutputs();
        ix.apply(in, Double.NaN, Double.NaN, 12.0, 0.02, out);
        assertEquals(0.0, out.rollerPower, 0.0);
        assertEquals(0.0, out.gatePower, 0.0);
        ix.apply(in, 0.9, 3.0, 12.0, 0.02, out);
        assertEquals(out.maxForwardPower, out.rollerPower, 1e-12);
        assertEquals(1.0, out.gatePower, 0.0);
        assertTrue(out.s1Enabled);
        assertEquals(0.5 * ix.freeCountsPerS, ix.expectedSpeed(-0.5), 1e-9);
    }
}
