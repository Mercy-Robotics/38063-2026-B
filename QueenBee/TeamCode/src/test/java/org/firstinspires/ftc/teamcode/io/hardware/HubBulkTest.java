package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.OutputCache;

/** One clear and one counted bulk read per hub per loop, the paced battery read, and the Control Hub reset evidence. */
public class HubBulkTest extends HardwareTestBase {
    private Fakes.Hub ch;
    private Fakes.Hub eh;
    private HubIOHardware hub;
    private final HubInputs in = new HubInputs();
    private long index;

    @Before
    public void setUp() {
        ch = new Fakes.Hub();
        eh = new Fakes.Hub();
        hub = new HubIOHardware(ch, eh, loop, tx, faults, cache);
    }

    private void step() {
        clock.nowNs += 10_000_000L;
        tx.beginLoop();
        hub.beginLoop(index++, clock.nowNs * 1e-9);
        hub.updateInputs(in);
    }

    @Test
    public void bothHubsAreManualAtBuild() {
        assertTrue(ch.manual);
        assertTrue(eh.manual);
    }

    @Test
    public void oneClearAndOneBulkReadPerHubPerLoop() {
        for (int i = 0; i < 7; i++) {
            step();
        }
        assertEquals(7, ch.clears);
        assertEquals(7, eh.clears);
        assertEquals(7, ch.bulkReads);
        assertEquals(7, eh.bulkReads);
        assertEquals(2, tx.txOf(TxKind.BULK));
        assertTrue(in.chBulkOk);
        assertTrue(in.ehBulkOk);
        assertEquals(HubInputs.Link.LINK_OK, in.ehLink);
    }

    @Test
    public void theClearHappensAtStepTwoBeforeTheRead() {
        tx.beginLoop();
        hub.beginLoop(0, clock.nowNs * 1e-9);
        assertEquals(1, ch.clears);
        assertEquals(0, ch.bulkReads);
    }

    @Test
    public void theBatteryIsReadOnlyInItsPacedSlot() {
        int reads = 0;
        for (int i = 0; i < 20; i++) {
            step();
            if (in.batteryFresh) {
                reads++;
                assertEquals(12.5, in.batteryV, 0.0);
            }
        }
        assertEquals("loop mod 10 = 1", 2, reads);
    }

    @Test
    public void aFailedThenGoodChReadIsChResetEvidence() {
        CachedMotor fl = new CachedMotor(new Fakes.Motor(), "frontLeft", OutputCache.HUB_CH, false, true, Double.NaN,
                cache, faults, slow);
        hub.attach(new CachedOutput[] {fl}, new CachedOutput[0], new CachedMotor[0], new Dev.Analog[0]);
        step();
        ch.ok = false;
        step();
        assertFalse(in.chBulkOk);
        assertFalse(in.chResetSuspect);
        ch.ok = true;
        step();
        assertTrue(in.chResetSuspect);
        assertTrue("every CH output is dirty", cache.dirty(fl.channel));
        assertEquals("the CH setup is queued again", 1, slow.pending());
        step();
        assertFalse(in.chResetSuspect);
    }

    @Test
    public void aThrownBulkReadIsCaughtAndCounted() {
        ch.throwOnRead = true;
        step();
        assertFalse(in.chBulkOk);
        assertEquals(1, faults.count(hub.ch.id));
    }

    @Test
    public void aMissingExpansionHubIsLostFromInitAndQuarantined() {
        HubIOHardware noEh = new HubIOHardware(ch, null, loop, tx, faults, cache);
        noEh.beginLoop(0, clock.nowNs * 1e-9);
        noEh.updateInputs(in);
        assertEquals(HubInputs.Link.LOST_FINAL, in.ehLink);
        assertFalse(in.ehBulkOk);
        assertTrue(cache.quarantined(OutputCache.HUB_EH));
    }

    @Test
    public void theSampleStampsComeFromTheHardwareClock() {
        step();
        assertTrue(in.sampleNs > 0);
        assertTrue(in.ehSampleNs >= in.sampleNs);
        assertEquals(in.sampleNs, loop.chSampleNs);
    }
}
