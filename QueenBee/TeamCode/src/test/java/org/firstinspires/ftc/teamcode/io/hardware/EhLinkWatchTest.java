package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.OutputCache;

/** The hub side of {@code LinkWatch}: quarantine, the timed 2 Hz probe in its paced slot, and the recovery. */
public class EhLinkWatchTest extends HardwareTestBase {
    private Fakes.Hub eh;
    private Fakes.Motor flyDev;
    private CachedMotor flywheel;
    private Fakes.Motor indexerDev;
    private CachedMotor indexer;
    private Fakes.Motor liftDev;
    private CachedMotor lift;
    private HubIOHardware hub;
    private final HubInputs in = new HubInputs();
    private long index = 1;

    @Before
    public void setUp() {
        eh = new Fakes.Hub();
        hub = new HubIOHardware(new Fakes.Hub(), eh, loop, tx, faults, cache);
        flyDev = new Fakes.Motor();
        flywheel = new CachedMotor(flyDev, "flywheel", OutputCache.HUB_EH, false, false, 6.0, cache, faults, slow);
        indexerDev = new Fakes.Motor();
        indexer = new CachedMotor(indexerDev, "indexer", OutputCache.HUB_EH, false, true, 6.0, cache, faults, slow);
        liftDev = new Fakes.Motor();
        lift = new CachedMotor(liftDev, "lift", OutputCache.HUB_EH, false, true, 6.0, cache, faults, slow);
        for (Fakes.Motor m : new Fakes.Motor[] {flyDev, indexerDev, liftDev}) {
            m.sdkFilter = clock;
        }
        hub.attach(new CachedOutput[0], new CachedOutput[] {flywheel}, new CachedMotor[] {flywheel, indexer, lift},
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

    /** The robot's loop: it commands 0 from the loop that sees the loss. */
    private void feed(double indexerPower, double liftPower) {
        clock.nowNs += 20_000_000L;
        tx.beginLoop();
        hub.beginLoop(index++, clock.nowNs * 1e-9);
        hub.updateInputs(in);
        boolean lost = in.ehLink != HubInputs.Link.LINK_OK;
        indexer.setPower(lost ? 0.0 : indexerPower);
        lift.setPower(lost ? 0.0 : liftPower);
        hub.endOutputs(false);
    }

    private static double lastPower(Fakes.Motor m) {
        return m.powers.get(m.powers.size() - 1);
    }

    /** One read fails and the hub still takes writes: the indexer and the lift stop, and nothing else is written. */
    @Test
    public void aLostLinkStopsAFeedAndALiftMoveAtOnce() {
        feed(0.8, 0.9);
        eh.ok = false;
        feed(0.8, 0.9);
        feed(0.8, 0.9);
        assertEquals(0.0, lastPower(indexerDev), 0.0);
        assertEquals(0.0, lastPower(liftDev), 0.0);
        for (int i = 0; i < 20; i++) {
            feed(0.8, 0.9);
        }
        assertEquals("one stop each before the first probe", 2, indexerDev.powers.size());
        assertEquals(2, liftDev.powers.size());
        while (!in.ehProbeThisLoop) {
            feed(0.8, 0.9);
        }
        feed(0.8, 0.9);
        assertEquals("and one more with the probe", 3, indexerDev.powers.size());
        assertEquals(3, liftDev.powers.size());
    }

    /** STOP repeats the 0 to every motor that may still run, all in its one loop. */
    @Test
    public void stopReachesALostHub() {
        feed(0.8, 0.9);
        eh.ok = false;
        for (int i = 0; i < 10; i++) {
            feed(0.8, 0.9);
        }
        int before = indexerDev.powers.size() + liftDev.powers.size();
        hub.beginLoop(index++, clock.nowNs * 1e-9);
        hub.updateInputs(in);
        indexer.setPower(0.0);
        lift.setPower(0.0);
        flywheel.setPower(0.0);
        hub.endOutputs(true);
        assertEquals(before + 2, indexerDev.powers.size() + liftDev.powers.size());
        assertEquals("never ran: no write to a dead hub", 0, flyDev.powers.size());
    }

    /** A short pull: the 0 after the recovery leaves the Control Hub, although the SDK just saw a 0. */
    @Test
    public void theRecoverySendsTheZeroAgain() {
        feed(0.8, 0.9);
        eh.ok = false;
        feed(0.8, 0.9);
        eh.ok = true;
        int before = 0;
        while (in.ehLink != HubInputs.Link.LINK_OK) {
            before = indexerDev.powers.size();
            feed(0.0, 0.0);
        }
        assertEquals(before + 1, indexerDev.powers.size());
        assertEquals(0.0, lastPower(indexerDev), 0.0);
    }

    /** A dead hub stalls the loop on each write: one stop, then the other motor waits for the next probe. */
    @Test
    public void aStopThatStallsEndsTheRound() {
        feed(0.8, 0.9);
        eh.ok = false;
        indexerDev.onWrite = () -> clock.nowNs += 100_000_000L;
        liftDev.onWrite = indexerDev.onWrite;
        for (int i = 0; i < 10; i++) {
            feed(0.8, 0.9);
        }
        assertEquals(3, indexerDev.powers.size() + liftDev.powers.size());
        while (!in.ehProbeThisLoop) {
            feed(0.8, 0.9);
        }
        feed(0.8, 0.9);
        assertEquals("the other one is next", 0.0, lastPower(liftDev), 0.0);
        assertEquals(0.0, lastPower(indexerDev), 0.0);
    }

    /** A hub that answers, but slowly: at most one stall falls between two turret commands. */
    @Test
    public void aSlowAnswerNeverPutsTwoStallsBetweenTurretCommands() {
        feed(0.8, 0.9);
        eh.ok = false;
        Runnable stall = () -> clock.nowNs += 100_000_000L;
        eh.onRead = stall;
        indexerDev.onWrite = stall;
        liftDev.onWrite = stall;
        long lastCommandNs = -1;
        long worstNs = 0;
        int probes = 0;
        for (int i = 0; i < 400; i++) {
            clock.nowNs += 20_000_000L;
            tx.beginLoop();
            hub.beginLoop(index++, clock.nowNs * 1e-9);
            hub.updateInputs(in);
            probes += in.ehProbeThisLoop ? 1 : 0;
            if (lastCommandNs >= 0) {
                worstNs = Math.max(worstNs, clock.nowNs - lastCommandNs);
            }
            lastCommandNs = clock.nowNs; // the turret's command, on the other hub
            indexer.setPower(0.0);
            lift.setPower(0.0);
            hub.endOutputs(false);
            eh.ok = true;
        }
        assertTrue("slow probes and their confirms", probes >= 4);
        assertEquals("one loop and one stall", 120_000_000L, worstNs);
        assertEquals("the stops still go out", 0.0, lastPower(indexerDev), 0.0);
        assertEquals(0.0, lastPower(liftDev), 0.0);
    }

    /** A stalled motor gives the same values each loop: that is a jam, not a lost link. */
    @Test
    public void aStalledMotorIsNotALostLink() {
        indexerDev.position = 100;
        for (int i = 0; i < 20; i++) {
            feed(0.8, 0.0);
        }
        assertEquals(HubInputs.Link.LINK_OK, in.ehLink);
    }

    @Test
    public void frozenValuesWhileCommandedQuarantine() {
        flyDev.position = 100;
        flyDev.velocity = 500.0;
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
                assertEquals(1, tx.txOf(TxKind.EH_PROBE));
                assertEquals("the CH bulk read only", 1, tx.txOf(TxKind.BULK));
            }
        }
        assertEquals("2 Hz", 2, probes);
        assertEquals("no EH bulk read but the probes", 2, eh.bulkReads - readsBefore);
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
