package org.firstinspires.ftc.teamcode.io;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.4 (the policy half of {@code EhLinkWatchTest}): EH_LOST on a throw or on 5 bit-identical commanded
 * loops; no false alarm with nothing commanded; QUARANTINE with one probe every 0.5 s; recovery only after the EH outputs
 * are dirty-marked and the setup is re-queued; LOST_FINAL after one probe over EH_PROBE_MAX_MS.
 */
public class LinkWatchTest {
    private final TxCounter tx = new TxCounter();
    private final OutputCache cache = new OutputCache(tx, 4);
    private final int ehMotor = cache.register(OutputCache.HUB_EH, OutputCache.MOTOR_THRESHOLD, 0);
    private final int chMotor = cache.register(OutputCache.HUB_CH, OutputCache.MOTOR_THRESHOLD, 1);
    private int requeues;
    private LinkWatch watch;
    private final LinkWatch.Recovery recovery = new LinkWatch.Recovery() {
        @Override
        public void requeueEhSetup() {
            requeues++;
            assertTrue("dirty-marked before the re-queue", cache.dirty(ehMotor));
            assertFalse(cache.dirty(chMotor));
            assertTrue("still quarantined during the re-queue", cache.quarantined(OutputCache.HUB_EH));
            assertEquals(HubInputs.Link.QUARANTINE, watch.state());
        }
    };

    {
        watch = new LinkWatch(cache, recovery);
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
        assertEquals(2, watch.probes());
        assertEquals(1, watch.recoveries());
    }

    @Test
    public void fiveIdenticalCommandedLoopsMeanLost() {
        for (int i = 0; i < LinkWatch.FROZEN_LOOPS - 1; i++) {
            watch.update(i * 0.02, false, 42, true);
            assertEquals(HubInputs.Link.LINK_OK, watch.state());
        }
        watch.update(0.1, false, 42, true);
        assertEquals(HubInputs.Link.QUARANTINE, watch.state());
        assertEquals(1, watch.losses());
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
    public void aSlowProbeIsLostFinal() {
        watch.update(0.0, true, 0, true);
        watch.probeResult(0.5, true, LinkWatch.PROBE_MAX_NS + 1);
        assertEquals(HubInputs.Link.LOST_FINAL, watch.state());
        assertFalse("probing stops", watch.probeWanted(10.0));
        assertEquals(0, requeues);
        watch.update(11.0, false, 1, true);
        assertEquals(HubInputs.Link.LOST_FINAL, watch.state());
    }

    @Test
    public void resetStartsClean() {
        watch.update(0.0, true, 0, true);
        watch.reset();
        assertEquals(HubInputs.Link.LINK_OK, watch.state());
        assertFalse(cache.quarantined(OutputCache.HUB_EH));
    }
}
