package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.junit.Before;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.5 {@code EhLinkWatchTest}; ARCHITECTURE.md 7.2; M1-PLAN.md G12, G13: the hardware side of the shared
 * {@code LinkWatch}. A failed EH read or 5 frozen loops while commanded quarantines the EH (no EH write, each skip
 * counted); the 2 Hz probe runs in its paced slot, timed, with the time logged as {@code ehProbeNs}; a good probe marks
 * every EH output dirty, re-queues every EH setup, and ends the quarantine; a probe slower than 25 ms is LOST_FINAL.
 */
public class EhLinkWatchTest {
    private Fakes.FakeClock clock;
    private TxCounter tx;
    private Faults faults;
    private OutputCache cache;
    private SlowWriteQueue slow;
    private Fakes.Hub eh;
    private Fakes.Motor flyDev;
    private CachedMotor flywheel;
    private HardwareLoop loop;
    private HubIOHardware hub;
    private final HubInputs in = new HubInputs();
    private long index = 1;

    @Before
    public void setUp() {
        clock = new Fakes.FakeClock();
        tx = new TxCounter();
        faults = new Faults();
        cache = new OutputCache(tx, 8);
        slow = new SlowWriteQueue(tx, (k, d, a, v) -> { });
        eh = new Fakes.Hub();
        loop = new HardwareLoop(clock);
        hub = new HubIOHardware(new Fakes.Hub(), eh, loop, tx, faults, cache);
        flyDev = new Fakes.Motor();
        flywheel = new CachedMotor(flyDev, "flywheel", OutputCache.HUB_EH, false, false, 6.0, cache, faults, slow);
        hub.attach(new CachedOutput[0], new CachedOutput[] {flywheel}, new CachedMotor[] {flywheel},
                new Dev.Analog[0]);
    }

    /** One loop of 20 ms: step 2, step 3's hub read, and a flywheel write. */
    private void step(double flywheelPower) {
        clock.nowNs += 20_000_000L;
        tx.beginLoop();
        hub.beginLoop(index++, clock.nowNs * 1e-9);
        hub.updateInputs(in);
        flywheel.setPower(flywheelPower);
    }

    @Test
    public void aFailedEhReadQuarantinesAndSkipsEhWrites() {
        step(0.5);
        eh.ok = false;
        step(0.6);
        assertEquals(HubInputs.Link.QUARANTINE, in.ehLink);
        assertFalse(in.ehBulkOk);
        assertTrue(cache.quarantined(OutputCache.HUB_EH));
        assertEquals(1, flyDev.powers.size());
        assertEquals(1, cache.skipped(flywheel.channel));
        assertFalse("EH readings are not trusted", loop.ehOk);
    }

    @Test
    public void frozenValuesWhileCommandedQuarantine() {
        flyDev.position = 100;
        step(0.8);
        for (int i = 0; i < 6; i++) {
            step(0.8);
        }
        assertEquals(HubInputs.Link.QUARANTINE, in.ehLink);
    }

    @Test
    public void frozenValuesWhileIdleAreNormal() {
        for (int i = 0; i < 10; i++) {
            step(0.0);
        }
        assertEquals(HubInputs.Link.LINK_OK, in.ehLink);
    }

    @Test
    public void movingValuesWhileCommandedAreNormal() {
        for (int i = 0; i < 10; i++) {
            flyDev.position += 10;
            step(0.8);
        }
        assertEquals(HubInputs.Link.LINK_OK, in.ehLink);
    }

    @Test
    public void theProbeRunsAtTwoHertzInItsPacedSlotAndIsTimed() {
        step(0.5);
        eh.ok = false;
        step(0.5);
        int probes = 0;
        int readsBefore = eh.bulkReads;
        for (int i = 0; i < 60; i++) { // 1.2 s
            step(0.5);
            if (in.ehProbeThisLoop) {
                probes++;
            }
        }
        assertEquals("2 Hz", 2, probes);
        assertEquals("no EH bulk read but the probes", 2, eh.bulkReads - readsBefore);
    }

    @Test
    public void theProbeCountsAsEhProbeNotBulk() {
        step(0.5);
        eh.ok = false;
        step(0.5);
        boolean seen = false;
        for (int i = 0; i < 30 && !seen; i++) {
            step(0.5);
            if (in.ehProbeThisLoop) {
                seen = true;
                assertEquals(1, tx.txOf(TxKind.EH_PROBE));
                assertEquals("the CH bulk read only", 1, tx.txOf(TxKind.BULK));
            }
        }
        assertTrue(seen);
    }

    @Test
    public void aGoodProbeRecoversMarksDirtyAndRequeuesSetup() {
        step(0.5);
        eh.ok = false;
        step(0.5);
        eh.ok = true;
        int guard = 0;
        while (in.ehLink != HubInputs.Link.LINK_OK && guard++ < 50) {
            step(0.5);
        }
        assertEquals(HubInputs.Link.LINK_OK, in.ehLink);
        assertFalse(cache.quarantined(OutputCache.HUB_EH));
        assertEquals("motor mode and current alert queued again", 2, slow.pending());
        assertEquals("dirty: the unchanged 0.5 goes out again", 2, flyDev.powers.size());
    }

    @Test
    public void theMeasuredProbeTimeIsTheInputAndASlowProbeIsFinal() {
        step(0.5);
        eh.ok = false;
        step(0.5);
        eh.ok = true;
        clock.stepNs = 30_000_000L; // every clock read 30 ms later: the timed probe takes 30 ms
        int guard = 0;
        while (!in.ehProbeThisLoop && guard++ < 50) {
            step(0.5);
        }
        assertTrue(in.ehProbeThisLoop);
        assertEquals(30_000_000L, in.ehProbeNs);
        assertEquals(HubInputs.Link.LOST_FINAL, in.ehLink);
    }
}
