package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.junit.Test;

/**
 * Lane B placeholder (AUTONOMY.md 17): the world contracts start a match as AUTONOMY.md 4 says. Lane B replaces it with
 * the tracker, belief, camera-model, and zero-allocation tests.
 */
public class WorldContractsTest {
    @Test
    public void aFreshWorldIsTheStartOfAMatch() {
        WorldTable w = new WorldTable();
        assertEquals(0, w.ballCount());
        assertEquals(0, w.robotCount());
        assertEquals(1.0, w.fillPmf(15), 0.0);
        for (int f = 0; f < WorldView.FLOWERS; f++) {
            assertEquals(FlowerState.FULL, w.flowerState(f));
            assertEquals(4.0, w.flowerPollenMean(f), 0.0);
        }
        assertEquals(PartnerPreset.P0_UNKNOWN, w.partnerPreset());
        assertEquals(0.0, w.occupancy(-1, 0), 0.0);
    }

    @Test
    public void presetIndicesAreStable() {
        assertEquals(PartnerPreset.P0_UNKNOWN, PartnerPreset.of(-1));
        assertEquals(PartnerPreset.P6_DONOR, PartnerPreset.of(6));
        assertEquals("P6", PartnerPreset.P6_DONOR.label());
        assertEquals(BallKind.UNKNOWN, BallKind.of(99));
    }

    @Test
    public void wiringReadsThePresetAndKeepsOneView() {
        WorldStep s = WorldWiring.create(new TuningShadow());
        assertSame(s.view(), s.view());
        assertEquals(PartnerPreset.P0_UNKNOWN, s.view().partnerPreset());
    }
}
