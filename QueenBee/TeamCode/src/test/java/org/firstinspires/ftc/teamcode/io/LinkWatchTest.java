package org.firstinspires.ftc.teamcode.io;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.core.TxCounter;

public class LinkWatchTest {
    private final TxCounter tx = new TxCounter();
    private final OutputCache cache = new OutputCache(tx, 4);
    private final int ehMotor = cache.register(OutputCache.HUB_EH, OutputCache.MOTOR_THRESHOLD, 0);
    private final int chMotor = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, 1);
    private int requeues;
    private final LinkWatch watch = new LinkWatch(cache, this::requeue);

    private void requeue() {
        requeues++;
        assertTrue("dirty-marked before the re-queue", cache.dirty(ehMotor));
        assertFalse(cache.dirty(chMotor));
        assertTrue("still quarantined during the re-queue", cache.quarantined(OutputCache.HUB_EH));
        assertTrue("not OK until the re-queue is done", watch.ehLost());
    }

    @Test
    public void aThrowQuarantinesAndAGoodProbeRecoversInOrder() {
        watch.update(0.00, false, 1, true);
        watch.update(0.02, true, 1, true);
        assertEquals(HubInputs.Link.QUARANTINE, watch.state());
        assertTrue(cache.quarantined(OutputCache.HUB_EH));
        assertTrue(watch.ehLost());
        assertFalse("the first probe waits 0.5 s", watch.probeWanted(0.30));
        assertTrue(watch.probeWanted(0.55));
        watch.probeResult(0.55, false, 10_000_000L);
        assertEquals(HubInputs.Link.QUARANTINE, watch.state());
        assertFalse(watch.probeWanted(0.80));
        assertTrue(watch.probeWanted(1.10));
        watch.probeResult(1.10, true, 10_000_000L);
        assertEquals(1, requeues);
        assertEquals(HubInputs.Link.LINK_OK, watch.state());
        assertFalse(cache.quarantined(OutputCache.HUB_EH));
    }

    @Test
    public void fiveIdenticalCommandedLoopsMeanLost() {
        for (int i = 0; i < LinkWatch.FROZEN_LOOPS - 1; i++) {
            watch.update(i * 0.02, false, 42, true);
            assertEquals(HubInputs.Link.LINK_OK, watch.state());
        }
        watch.update(0.1, false, 42, true);
        assertEquals(HubInputs.Link.QUARANTINE, watch.state());
    }

    @Test
    public void noFalseAlarmWhenNothingIsCommandedOrValuesChange() {
        for (int i = 0; i < 100; i++) {
            watch.update(i * 0.02, false, 42, false);
        }
        assertEquals(HubInputs.Link.LINK_OK, watch.state());
        for (int i = 0; i < 100; i++) {
            watch.update(i * 0.02, false, i % 3, true);
        }
        assertEquals(HubInputs.Link.LINK_OK, watch.state());
        for (int i = 0; i < 4; i++) {
            watch.update(i * 0.02, false, 7, true);
        }
        watch.update(0.1, false, 7, false); // the command stops: the count restarts
        for (int i = 0; i < 4; i++) {
            watch.update(0.12 + i * 0.02, false, 7, true);
        }
        assertEquals(HubInputs.Link.LINK_OK, watch.state());
    }

    @Test
    public void aSlowProbeIsLostAndTheNextOneWaits() {
        watch.update(0.0, true, 0, true);
        watch.probeResult(0.5, true, LinkWatch.PROBE_MAX_NS + 1);
        assertEquals(HubInputs.Link.LOST_FINAL, watch.state());
        assertTrue("a slow good answer is asked again at once", watch.probeWanted(0.52));
        watch.probeResult(0.52, false, LinkWatch.PROBE_MAX_NS + 1);
        assertFalse("then 3 s later, in AUTO too", watch.probeWanted(3.4));
        assertTrue(watch.probeWanted(3.53));
        assertEquals(0, requeues);
        watch.update(11.0, false, 1, true);
        assertEquals(HubInputs.Link.LOST_FINAL, watch.state());
    }

    @Test
    public void aSlowProbeRetriesAndAGoodOneRecovers() {
        watch.update(0.0, true, 0, true);
        watch.probeResult(0.5, false, 113_000_000L);
        assertEquals(HubInputs.Link.LOST_FINAL, watch.state());
        assertFalse("the next one waits 3 s", watch.probeWanted(3.4));
        assertTrue(watch.probeWanted(3.5));
        watch.probeResult(3.5, false, 113_000_000L);
        assertEquals(HubInputs.Link.LOST_FINAL, watch.state());
        assertFalse(watch.probeWanted(6.4));
        assertEquals(0, requeues);
        watch.probeResult(6.5, true, LinkWatch.PROBE_MAX_NS + 1);
        assertEquals("a slow good answer is not trusted yet", HubInputs.Link.LOST_FINAL, watch.state());
        assertTrue("the next loop asks again", watch.probeWanted(6.52));
        watch.probeResult(6.52, true, LinkWatch.PROBE_MAX_NS + 1);
        assertEquals("a link that stays slow stays lost", HubInputs.Link.LOST_FINAL, watch.state());
        assertFalse(watch.probeWanted(6.54));
        assertEquals(0, requeues);
        watch.probeResult(9.6, true, LinkWatch.PROBE_MAX_NS + 1);
        watch.probeResult(9.62, true, 5_000_000L);
        assertEquals("a fast answer restores it", HubInputs.Link.LINK_OK, watch.state());
        assertFalse(cache.quarantined(OutputCache.HUB_EH));
        assertEquals(1, requeues);
    }

    @Test
    public void resetStartsClean() {
        watch.update(0.0, true, 0, true);
        watch.reset();
        assertEquals(HubInputs.Link.LINK_OK, watch.state());
        assertFalse(cache.quarantined(OutputCache.HUB_EH));
    }
}
