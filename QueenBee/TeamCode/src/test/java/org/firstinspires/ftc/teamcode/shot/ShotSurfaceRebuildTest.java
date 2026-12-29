package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.io.WorkerInputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.junit.Test;

/** On small grids, so the builds are fast; the rules do not depend on the grid. */
public class ShotSurfaceRebuildTest {
    static final double DEG = Math.PI / 180.0;
    /** 6 elevation rows: 6 chunks. */
    static final SurfaceGrid TINY = new SurfaceGrid(0.60, 0.40, 8, 0.70, 0.25, 3, 30 * DEG, 5 * DEG, 6, 2.0, 0.1, 91);
    static final SurfaceGrid TINY_LOB = new SurfaceGrid(0.25, 0.10, 4, -0.10, 0.10, 4, 73 * DEG, 2 * DEG, 4, 2.0, 0.1,
            91);
    static final double STEP_S = ShotFixtures.BUILD_STEP_S;
    static final int POLLEN = ShotSurfaceRebuild.SLOT_POLLEN;
    static final int NECTAR = ShotSurfaceRebuild.SLOT_NECTAR;
    static final int LOB = ShotSurfaceRebuild.SLOT_LOB;

    private static ShotSurface[] committed;

    /** The committed surfaces of the three slots. */
    static synchronized ShotSurface[] committed() {
        if (committed == null) {
            committed = new ShotSurface[] {
                    build(ShotParams.POLLEN, ShotFixtures.pollen(), ShotFixtures.air(),
                            ShotFixtures.spinRatio(ShotParams.POLLEN), TINY),
                    build(ShotParams.NECTAR, ShotFixtures.nectar(), ShotFixtures.air(),
                            ShotFixtures.spinRatio(ShotParams.NECTAR), TINY),
                    build(ShotParams.NECTAR, ShotFixtures.nectar(), ShotFixtures.air(),
                            ShotFixtures.spinRatio(ShotParams.NECTAR), TINY_LOB)};
        }
        return committed;
    }

    static ShotSurface build(int piece, BallSpec b, AirSpec a, double spin, SurfaceGrid g) {
        return ShotSurfaceBuilder.build(piece, b, a, spin, g, STEP_S);
    }

    static ShotSurfaceRebuild.Live committedLive() {
        ShotSurfaceRebuild.Live live = new ShotSurfaceRebuild.Live();
        set(live, ShotFixtures.pollen(), 0.0);
        set(live, ShotFixtures.nectar(), 0.0);
        live.air = ShotFixtures.air();
        return live;
    }

    /** The committed spin ratio plus {@code spinOffset}. */
    static void set(ShotSurfaceRebuild.Live live, BallSpec b, double spinOffset) {
        int piece = BallSpec.pieceIndex(b.type);
        live.diameterM[piece] = b.diameterM;
        live.massKg[piece] = b.massKg;
        live.cd[piece] = b.cd;
        live.clScale[piece] = b.clScale;
        live.spinDecayTauS[piece] = b.spinDecayTauS;
        live.spinRatio[piece] = ShotFixtures.spinRatio(piece) + spinOffset;
    }

    /** One live loop, in the robot's order. */
    static void step(ShotSurfaceRebuild r, boolean running, boolean enabled, ShotSurfaceRebuild.Live live,
                     WorkerInputs w) {
        r.collect(w);
        r.apply(w);
        r.update(running, enabled, live);
    }

    static final class Rig {
        final Alerts alerts = new Alerts();
        final ComputeWorker worker = ComputeWorker.inline(new TestClock());
        final ShotSurfaceRebuild.Carry carry;
        final ShotSurfaceRebuild rebuild;
        ShotSurfaceRebuild.Live live = committedLive();
        final WorkerInputs w = new WorkerInputs();
        boolean running;
        boolean enabled = true;

        Rig(boolean matchLock, ShotSurfaceRebuild.Carry carry) {
            this.carry = carry;
            rebuild = new ShotSurfaceRebuild(alerts, worker, matchLock, STEP_S, carry);
            ShotSurface[] c = committed();
            for (int s = 0; s < ShotSurfaceRebuild.SLOTS; s++) {
                rebuild.setCommitted(s, c[s]);
            }
        }

        Rig() {
            this(false, new ShotSurfaceRebuild.Carry());
        }

        Rig loop() {
            step(rebuild, running, enabled, live, w);
            return this;
        }

        Rig loops(int n) {
            for (int i = 0; i < n; i++) {
                loop();
            }
            return this;
        }

        int drain() {
            return worker.runInline(10_000);
        }
    }

    private interface Change {
        void apply(Rig r);
    }

    private static void assertOneRebuild(String what, int slots, Change change) {
        Rig r = new Rig().loops(2);
        assertEquals(what + ": nothing before the change", 0, r.rebuild.postCount());
        assertFalse(r.rebuild.rebuilding());
        change.apply(r);
        r.loops(5);
        assertEquals(what + " posts one rebuild", 1, r.rebuild.postCount());
        assertTrue(what, r.worker.pending(ComputeWorker.Priority.REBUILD));
        assertTrue(what, r.rebuild.rebuilding());
        assertEquals(what, slots, r.carry.job.slots);
        assertFalse(r.rebuild.notApplied());
    }

    @Test
    public void everyTriggerPostsOneRebuild() {
        int pollen = 1 << POLLEN;
        int nectarAndLob = (1 << NECTAR) | (1 << LOB);
        BallSpec p = ShotFixtures.pollen();
        BallSpec n = ShotFixtures.nectar();
        assertOneRebuild("Cd", pollen, r -> set(r.live, p.withAero(0.45, 0.0), 0.0));
        assertOneRebuild("clScale", nectarAndLob, r -> set(r.live, n.withAero(n.cd, 1.0), 0.0));
        assertOneRebuild("spin decay", pollen, r -> set(r.live, p.withSpinDecay(20.0), 0.0));
        assertOneRebuild("mass", pollen, r -> r.live.massKg[ShotParams.POLLEN] *= 1.04);
        assertOneRebuild("diameter", nectarAndLob, r -> r.live.diameterM[ShotParams.NECTAR] += 0.001);
        assertOneRebuild("event air", pollen | nectarAndLob,
                r -> r.live.air = AirSpec.fromEvent(1600.0, 20.0, AirSpec.G_STANDARD));
        assertOneRebuild("event gravity", pollen | nectarAndLob, r -> r.live.air = AirSpec.fromEvent(0.0, 20.0, 9.79));
        assertOneRebuild("spin ratio", pollen, r -> set(r.live, p, 0.0031));
    }

    @Test
    public void spinEtaThroughTheTuningViewPostsAndEtaDoesNot() {
        ShotParams p = ShotFixtures.freshParams();
        LaunchModel launch = new LaunchModel(p, ShotFixtures.pollen(), ShotFixtures.nectar());
        Rig r = new Rig();
        r.live = new ShotSurfaceRebuild.Live();
        r.live.fill(p, launch);
        r.loops(3);
        assertEquals("the committed tunables match the committed surfaces", 0, r.rebuild.postCount());
        p.eta0Pollen *= 1.01; // acts after the lookup: moves the spin ratio about 0.001
        r.live.fill(p, launch);
        r.loops(3);
        assertEquals(0, r.rebuild.postCount());
        p.eta0Pollen /= 1.01;
        p.spinEtaPollen *= 1.015; // about +0.0016: the check's nudge, not a rebuild
        r.live.fill(p, launch);
        r.loops(3);
        assertEquals(0, r.rebuild.postCount());
        p.spinEtaPollen *= 1.05 / 1.015; // about +0.0054: a rebuild
        r.live.fill(p, launch);
        r.loops(3);
        assertEquals(1, r.rebuild.postCount());
        assertEquals(1 << POLLEN, r.carry.job.slots);
        // and the event air through the tuning view
        Rig a = new Rig();
        a.live = new ShotSurfaceRebuild.Live();
        ShotParams q = ShotFixtures.freshParams();
        q.eventElevationM = 1600.0;
        a.live.fill(q, new LaunchModel(q, ShotFixtures.pollen(), ShotFixtures.nectar()));
        a.loops(2);
        assertEquals(1, a.rebuild.postCount());
        assertEquals((1 << POLLEN) | (1 << NECTAR) | (1 << LOB), a.carry.job.slots);
    }

    @Test
    public void aSmallSpinChangeOrNoChangePostsNothing() {
        Rig r = new Rig();
        set(r.live, ShotFixtures.pollen(), 0.0029);
        r.loops(10);
        assertEquals(0, r.rebuild.postCount());
        assertFalse(r.rebuild.rebuilding());
        assertFalse(r.worker.busy());
        assertEquals(0, r.alerts.activeCount());
    }

    private static void changePollenCd(Rig r, double cd) {
        set(r.live, ShotFixtures.pollen().withAero(cd, 0.0), 0.0);
    }

    @Test
    public void neverWhileAutoOrTeleOpIsRunning() {
        Rig r = new Rig();
        r.running = true;
        changePollenCd(r, 0.45);
        r.loops(20);
        assertFalse("never posted while RUNNING", r.worker.pending(ComputeWorker.Priority.REBUILD));
        assertEquals(0, r.drain());
        assertSame(committed()[POLLEN], r.rebuild.surface(POLLEN));
        assertTrue("auto-fire waits for the rebuilt values", r.rebuild.rebuilding());
    }

    @Test
    public void startCancelsKeepsTheOldSurfaceAndTheNextInitResumes() {
        ShotSurfaceRebuild.Carry carry = new ShotSurfaceRebuild.Carry();
        Rig init = new Rig(false, carry);
        changePollenCd(init, 0.45);
        init.loop();
        assertTrue(init.worker.pending(ComputeWorker.Priority.REBUILD));
        assertEquals(2, init.worker.runInline(2));
        init.loop();
        assertEquals(2, init.w.surfaceRowsDone);
        init.running = true; // START
        init.loop();
        assertFalse("START cancels", init.worker.pending(ComputeWorker.Priority.REBUILD));
        assertEquals(ComputeWorker.Outcome.CANCELLED, init.worker.lastOutcome(ComputeWorker.Priority.REBUILD));
        assertEquals(0, init.drain());
        init.loops(10);
        assertSame("the old surface stays in use", committed()[POLLEN], init.rebuild.surface(POLLEN));
        assertEquals(2, carry.rowsDone());

        // the next OpMode's INIT: a new robot, the same carry
        Rig next = new Rig(false, carry);
        changePollenCd(next, 0.45);
        next.loop();
        assertEquals("resumed, not a new job", 0, next.rebuild.postCount());
        assertTrue(next.worker.pending(ComputeWorker.Priority.REBUILD));
        assertEquals("only the unfinished rows run", TINY.thetaCount - 2, next.drain());
        next.loop();
        assertEquals(POLLEN, next.rebuild.swappedSlot());
        ShotSurface straight = build(ShotParams.POLLEN, ShotFixtures.pollen().withAero(0.45, 0.0), ShotFixtures.air(),
                ShotFixtures.spinRatio(ShotParams.POLLEN), TINY);
        assertEquals("a resumed build gives the same bytes", straight.contentCrc(),
                next.rebuild.surface(POLLEN).contentCrc());
        assertEquals(straight.inputHash(), next.rebuild.surface(POLLEN).inputHash());
        assertFalse(next.rebuild.rebuilding());
        assertNull(carry.job);
    }

    @Test
    public void surfaceRebuildingFromPostToSwapAndTheSwapOnlyAtALoopBoundary() {
        Rig r = new Rig().loops(2);
        assertFalse(r.rebuild.rebuilding());
        assertFalse(r.alerts.isActive(r.alerts.find(ShotSurfaceRebuild.REBUILDING)));
        changePollenCd(r, 0.45);
        r.loop();
        assertTrue("from the post", r.rebuild.rebuilding());
        assertTrue(r.alerts.isActive(r.alerts.find(ShotSurfaceRebuild.REBUILDING)));
        r.worker.runInline(3);
        r.loop();
        assertTrue(r.rebuild.rebuilding());
        assertFalse(r.w.surfaceSwapped);
        assertEquals(3, r.w.surfaceRowsDone);
        r.drain();
        assertSame("finished, but not swapped inside a loop", committed()[POLLEN], r.rebuild.surface(POLLEN));
        assertTrue(r.rebuild.rebuilding());
        r.loop(); // the loop boundary
        ShotSurface now = r.rebuild.surface(POLLEN);
        assertNotSame(committed()[POLLEN], now);
        assertEquals(0.45, now.ball().cd, 0.0);
        assertTrue("the swap is a logged input", r.w.surfaceSwapped);
        assertEquals(ShotParams.POLLEN, r.w.surfacePiece);
        assertEquals(now.inputHash(), r.w.surfaceInputHash);
        assertEquals(now.contentCrc(), r.w.surfaceContentCrc);
        assertEquals(1, r.w.surfaceJobSeq);
        assertEquals(TINY.thetaCount, r.w.surfaceRowsDone);
        assertEquals(POLLEN, r.rebuild.swappedSlot());
        assertFalse("to the swap", r.rebuild.rebuilding());
        assertSame(committed()[NECTAR], r.rebuild.surface(NECTAR));
        r.loop();
        assertFalse(r.w.surfaceSwapped);
        assertEquals(-1, r.rebuild.swappedSlot());
        assertEquals(1, r.rebuild.postCount());
    }

    @Test
    public void twoStaleSlotsSwapOnePerLoop() {
        Rig r = new Rig();
        set(r.live, ShotFixtures.nectar().withAero(0.45, 0.0), 0.0);
        r.loop();
        assertEquals(1, r.rebuild.postCount());
        r.drain();
        r.loop();
        assertEquals(NECTAR, r.rebuild.swappedSlot());
        assertTrue("the lob is not swapped yet", r.rebuild.rebuilding());
        r.loop();
        assertEquals(LOB, r.rebuild.swappedSlot());
        assertFalse(r.rebuild.rebuilding());
        assertEquals(0.45, r.rebuild.surface(LOB).ball().cd, 0.0);
        assertTrue(r.rebuild.surface(LOB).grid().sameAs(TINY_LOB));
    }

    @Test
    public void replaySwapsOnTheLoggedLoopFromTheLoggedFields() {
        Rig live = new Rig();
        changePollenCd(live, 0.45);
        live.loop();
        live.drain();
        LogRecord[] logged = new LogRecord[3];
        int liveSwappedAt = -1;
        for (int k = 0; k < 3; k++) {
            live.loop();
            if (live.rebuild.swappedSlot() == POLLEN) {
                liveSwappedAt = k;
            }
            logged[k] = new LogRecord(256);
            live.w.write(logged[k]);
            logged[k].flip();
        }
        assertEquals(0, liveSwappedAt);

        // replay runs no worker: the log drives the swap
        Rig replay = new Rig();
        replay.rebuild.provideReplaySurface(POLLEN, build(ShotParams.POLLEN, ShotFixtures.pollen().withAero(0.45, 0.0),
                ShotFixtures.air(), ShotFixtures.spinRatio(ShotParams.POLLEN), TINY));
        WorkerInputs in = new WorkerInputs();
        int swappedAt = -1;
        for (int k = 0; k < 3; k++) {
            in.read(logged[k]);
            replay.rebuild.apply(in);
            if (replay.rebuild.swappedSlot() == POLLEN) {
                swappedAt = k;
            }
        }
        assertEquals("the same loop as live", liveSwappedAt, swappedAt);
        assertEquals(live.rebuild.surface(POLLEN).contentCrc(), replay.rebuild.surface(POLLEN).contentCrc());
        assertEquals(0, replay.rebuild.swapMisses());

        // a replay surface that is not bit-identical is a miss, never a silent swap
        Rig bad = new Rig();
        bad.rebuild.provideReplaySurface(POLLEN, build(ShotParams.POLLEN, ShotFixtures.pollen().withAero(0.44, 0.0),
                ShotFixtures.air(), ShotFixtures.spinRatio(ShotParams.POLLEN), TINY));
        logged[0].rewind();
        in.read(logged[0]);
        bad.rebuild.apply(in);
        assertEquals(1, bad.rebuild.swapMisses());
        assertSame(committed()[POLLEN], bad.rebuild.surface(POLLEN));
    }

    @Test
    public void aNewChangeDuringARebuildReplacesTheJob() {
        Rig r = new Rig();
        changePollenCd(r, 0.45);
        r.loop();
        r.worker.runInline(2);
        changePollenCd(r, 0.40);
        r.loop();
        assertEquals(2, r.rebuild.postCount());
        r.drain();
        r.loops(2);
        assertEquals(0.40, r.rebuild.surface(POLLEN).ball().cd, 0.0);
        assertEquals(2, r.w.surfaceJobSeq);
        assertFalse(r.rebuild.rebuilding());
    }

    @Test
    public void changingBackDropsTheJob() {
        Rig r = new Rig();
        changePollenCd(r, 0.45);
        r.loop();
        r.worker.runInline(2);
        r.live = committedLive();
        r.loop();
        assertFalse(r.rebuild.rebuilding());
        assertFalse(r.worker.pending(ComputeWorker.Priority.REBUILD));
        r.drain();
        r.loops(2);
        assertSame(committed()[POLLEN], r.rebuild.surface(POLLEN));
    }

    @Test
    public void matchLockWarnsUsesTheCommittedSurfaceAndNeverRebuilds() {
        Rig r = new Rig(true, new ShotSurfaceRebuild.Carry());
        r.loops(2);
        assertFalse(r.rebuild.notApplied());
        changePollenCd(r, 0.45);
        r.loops(5);
        r.running = true;
        r.loops(5);
        assertEquals("never a rebuild under MATCH_LOCK", 0, r.rebuild.postCount());
        assertFalse(r.worker.busy());
        assertFalse("scoring stays on", r.rebuild.rebuilding());
        assertSame("the committed surface is used", committed()[POLLEN], r.rebuild.surface(POLLEN));
        int id = r.alerts.find(ShotSurfaceRebuild.NOT_APPLIED);
        assertTrue(r.alerts.isActive(id));
        assertEquals(Alerts.Level.WARNING, r.alerts.level(id));
        assertEquals("Saved shot tuning not applied: write it to code or clear it", r.alerts.detail(id));
        assertEquals("never FATAL (never above WARNING)", Alerts.Level.WARNING, r.alerts.highestActive());
        r.live = committedLive();
        r.loop();
        assertFalse(r.alerts.isActive(id));
    }

    @Test
    public void rebuildDisabledOrANonFiniteValueWarnsAndPostsNothing() {
        Rig off = new Rig();
        off.enabled = false;
        changePollenCd(off, 0.45);
        off.loops(3);
        assertEquals(0, off.rebuild.postCount());
        assertTrue(off.rebuild.notApplied());
        assertFalse(off.rebuild.rebuilding());

        Rig nan = new Rig();
        changePollenCd(nan, Double.NaN);
        nan.loops(3);
        assertEquals(0, nan.rebuild.postCount());
        assertTrue(nan.rebuild.notApplied());
        assertSame(committed()[POLLEN], nan.rebuild.surface(POLLEN));
    }

    @Test
    public void noWorkerWarnsAndNeverRebuildsOnTheLoopThread() {
        Alerts alerts = new Alerts();
        ShotSurfaceRebuild r = new ShotSurfaceRebuild(alerts, null, false, STEP_S, null);
        ShotSurface[] c = committed();
        for (int s = 0; s < ShotSurfaceRebuild.SLOTS; s++) {
            r.setCommitted(s, c[s]);
        }
        ShotSurfaceRebuild.Live live = committedLive();
        WorkerInputs w = new WorkerInputs();
        step(r, false, true, live, w);
        assertFalse(r.notApplied());
        set(live, ShotFixtures.pollen().withAero(0.45, 0.0), 0.0);
        for (int i = 0; i < 5; i++) {
            step(r, false, true, live, w);
        }
        assertEquals(0, r.postCount());
        assertFalse("scoring stays on the committed surface", r.rebuilding());
        assertTrue(r.notApplied());
        assertSame(c[POLLEN], r.surface(POLLEN));
        assertTrue(alerts.isActive(alerts.find(ShotSurfaceRebuild.NOT_APPLIED)));
    }

    @Test
    public void aFailedLoadStaysWithoutASurfaceAndIsNotRebuilt() {
        Rig r = new Rig();
        r.rebuild.setCommitted(POLLEN, null);
        changePollenCd(r, 0.45);
        r.loops(3);
        assertNull("MANUAL preset only (G20)", r.rebuild.surface(POLLEN));
        assertEquals(0, r.rebuild.postCount());
    }

    @Test
    public void theThreadedWorkerRebuildsTheSameBytes() throws Exception {
        Rig inline = new Rig();
        changePollenCd(inline, 0.45);
        inline.loop();
        inline.drain();
        inline.loop();
        ShotSurfaceRebuild.Carry carry = new ShotSurfaceRebuild.Carry();
        Alerts alerts = new Alerts();
        ComputeWorker worker = ComputeWorker.threaded(new TestClock());
        ShotSurfaceRebuild r = new ShotSurfaceRebuild(alerts, worker, false, STEP_S, carry);
        for (int s = 0; s < ShotSurfaceRebuild.SLOTS; s++) {
            r.setCommitted(s, committed()[s]);
        }
        ShotSurfaceRebuild.Live live = committedLive();
        set(live, ShotFixtures.pollen().withAero(0.45, 0.0), 0.0);
        WorkerInputs w = new WorkerInputs();
        worker.start();
        try {
            for (int i = 0; i < 20_000 && r.swappedSlot() < 0; i++) {
                step(r, false, true, live, w);
                Thread.sleep(1);
            }
        } finally {
            worker.stop(5000);
        }
        assertEquals(POLLEN, r.swappedSlot());
        assertEquals(inline.rebuild.surface(POLLEN).contentCrc(), r.surface(POLLEN).contentCrc());
    }
}
