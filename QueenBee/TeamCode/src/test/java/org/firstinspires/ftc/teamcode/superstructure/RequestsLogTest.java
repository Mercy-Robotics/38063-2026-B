package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.superstructure.Requests.ShovelAsk;
import org.firstinspires.ftc.teamcode.superstructure.Requests.Source;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.junit.Test;

/**
 * M5-PLAN.md 1.1 {@code RequestsLogTest}: {@link Requests} round-trips through a {@link LogRecord} in a fixed layout (the
 * same size empty or full), every field survives, the replayed asks give the same goal and source, and {@code copyFrom}
 * copies everything. Replay feeds the logged requests back, so a lost field would change a decision in replay.
 */
public class RequestsLogTest {
    /** The documented size: ask count, 16 ask slots of two bytes, then 20 bytes of flags and values. */
    private static final int SIZE = 4 + 2 * Requests.MAX_ASKS + 20;

    static Requests full() {
        Requests q = new Requests();
        q.setDefault(Goal.HOLD);
        q.ask(Goal.COLLECT, Source.DRIVER);
        q.ask(Goal.SCORE, Source.ASSIST);
        q.ask(Goal.PARK, Source.FORCED_PARK);
        q.ask(Goal.GENTLE_REVERSE, Source.DRIVER);
        q.ask(Goal.FLOWER, Source.AUTO);
        q.holdFire = true;
        q.jamIndexer = true;
        q.jamFlywheel = true;
        q.reverseRoller = true;
        q.gentleReverse = true;
        q.fireAsked = true;
        q.fireMode = FireMode.HAND_SHOT;
        q.presetStep = -1;
        q.presetReset = true;
        q.liftUpHold = true;
        q.shovel = ShovelAsk.MANUAL_HAND;
        q.sweepClearByDriver = true;
        q.mode = TeleOpMode.MANUAL;
        q.targetPick = 3;
        q.initConfirm = true;
        q.countEntry = 2;
        q.parkedAtSpot = true;
        return q;
    }

    static byte[] bytes(Requests q) {
        LogRecord r = new LogRecord();
        q.write(r);
        return Arrays.copyOf(r.bytes(), r.length());
    }

    static Requests roundTrip(Requests q) {
        LogRecord r = new LogRecord();
        q.write(r);
        r.flip();
        Requests back = new Requests();
        back.read(r);
        assertFalse(r.underflowed());
        assertEquals("read every byte", r.length(), r.position());
        return back;
    }

    @Test
    public void everyFieldSurvives() {
        Requests q = full();
        Requests b = roundTrip(q);
        assertArrayEquals(bytes(q), bytes(b));
        assertEquals(5, b.askCount());
        assertSame(Goal.GENTLE_REVERSE, b.goal());
        assertSame(Source.DRIVER, b.goalSource());
        assertTrue(b.forcedParkActive());
        assertSame(Goal.HOLD, b.defaultGoal());
        assertTrue(b.holdFire && b.jamIndexer && b.jamFlywheel && b.reverseRoller && b.gentleReverse);
        assertTrue(b.fireAsked && b.presetReset && b.liftUpHold && b.sweepClearByDriver && b.initConfirm
                && b.parkedAtSpot);
        assertSame(FireMode.HAND_SHOT, b.fireMode);
        assertEquals(-1, b.presetStep);
        assertSame(ShovelAsk.MANUAL_HAND, b.shovel);
        assertSame(TeleOpMode.MANUAL, b.mode);
        assertEquals(3, b.targetPick);
        assertEquals(2, b.countEntry);
        for (int i = 0; i < q.askCount(); i++) {
            assertSame(q.askGoal(i), b.askGoal(i));
            assertSame(q.askSource(i), b.askSource(i));
        }
    }

    @Test
    public void theLayoutIsFixed() {
        assertEquals(SIZE, bytes(new Requests()).length);
        assertEquals(SIZE, bytes(full()).length);
        Requests many = new Requests();
        for (int i = 0; i < Requests.MAX_ASKS + 3; i++) {
            many.ask(Goal.COLLECT, Source.DRIVER);
        }
        assertEquals(SIZE, bytes(many).length);
        Requests b = roundTrip(many);
        assertTrue("the overflow flag is logged", b.overflowed());
        assertEquals(Requests.MAX_ASKS, b.askCount());
    }

    @Test
    public void theEmptyRecordReadsAsTheClearedState() {
        Requests b = roundTrip(new Requests());
        assertArrayEquals(bytes(new Requests()), bytes(b));
        assertSame(Goal.IDLE, b.goal());
        assertTrue(b.goalIsDefault());
        assertEquals(Requests.NO_PICK, b.targetPick);
        assertEquals(Requests.NO_COUNT_ENTRY, b.countEntry);
        assertSame(ShovelAsk.NONE, b.shovel);
        assertSame(FireMode.AUTO_SCORE, b.fireMode);
    }

    @Test
    public void aStopReplaysAsAStop() {
        Requests q = new Requests();
        q.ask(Goal.SCORE, Source.DRIVER);
        q.ask(Goal.IDLE, Source.RULE);
        Requests b = roundTrip(q);
        assertSame(Goal.IDLE, b.goal());
        assertSame(Source.RULE, b.goalSource());
        assertTrue(b.stopAsked());
    }

    @Test
    public void copyFromCopiesEverything() {
        Requests q = full();
        Requests c = new Requests();
        c.ask(Goal.CHECK, Source.AUTO);
        c.copyFrom(q);
        assertArrayEquals(bytes(q), bytes(c));
        assertSame(q.goal(), c.goal());
        assertSame(q.goalSource(), c.goalSource());
    }

    @Test
    public void readingTwiceGivesTheSameState() {
        // read() starts from a cleared state, so a reused object never keeps an ask from an earlier record.
        Requests target = new Requests();
        LogRecord r = new LogRecord();
        full().write(r);
        r.flip();
        target.read(r);
        r.clear();
        new Requests().write(r);
        r.flip();
        target.read(r);
        assertArrayEquals(bytes(new Requests()), bytes(target));
    }
}
