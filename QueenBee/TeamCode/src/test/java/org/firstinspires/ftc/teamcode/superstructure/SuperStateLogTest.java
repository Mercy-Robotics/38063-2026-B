package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.game.BallQueue;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.junit.Test;

/**
 * M5-PLAN.md 1.1 {@code SuperStateLogTest}: {@link SuperState} round-trips through a {@link LogRecord} in a fixed layout
 * (the same size at its start state and fully set), every field survives, every enum value of every sub-machine
 * survives, a bad code reads as the start state, {@code clearEvents} clears only the one-loop events, and
 * {@code copyFrom} copies everything.
 */
public class SuperStateLogTest {
    static SuperState full() {
        SuperState s = new SuperState();
        s.goal = Goal.FLOWER;
        s.mode = TeleOpMode.AIM_ASSIST;
        s.index = SuperState.Index.TYPING;
        s.gate = SuperState.Gate.SLOW_FINISH;
        s.fire = SuperState.Fire.RECOVER;
        s.aim = SuperState.Aim.READY;
        s.lift = SuperState.Lift.MOVING;
        s.shovel = SuperState.Shovel.DRAIN;
        s.shovelPose = ShovelPose.DRAIN;
        s.zero = SuperState.Zero.VALID;
        s.rehome = SuperState.Rehome.VERIFY;
        s.rehomeTries = 1;
        for (int i = 0; i < SuperState.JAM_COUNT; i++) {
            SuperState.Jam j = s.jam[i];
            j.state = SuperState.JamState.values()[1 + i];
            j.tries = i + 1;
            j.disagreements = 2 * i + 1;
            j.overcurrentStuck = i % 2 == 0;
            j.encoderSuspect = i % 2 == 1;
            j.sensorDisagree = true;
            j.stateS = 0.25 * (i + 1);
        }
        s.heldCount = 3;
        s.countKnown = true;
        s.queue.addAtMouth(BallType.POLLEN, 1.5, BallQueue.Source.S1);
        s.queue.addAtMouth(BallType.OWN_NECTAR, 2.25, BallQueue.Source.POCKET);
        s.queue.addAtMouth(BallType.UNKNOWN, 3.0, BallQueue.Source.FLOWER);
        s.launchCount = 7;
        s.pocketLeft = SuperState.Pocket.EMPTY;
        s.pocketRight = SuperState.Pocket.HELD;
        s.gateFault = true;
        s.s2Fault = true;
        s.ehLost = true;
        s.rangeLatch[SuperState.Mech.HOOD.ordinal()] = true;
        s.rangeLatch[SuperState.Mech.SHOVEL.ordinal()] = true;
        s.refuse(Goal.FLOWER, Refusal.SHOVEL_POCKET);
        s.refuse(Goal.COLLECT, Refusal.COUNT_FULL);
        s.refuse(Goal.SCORE, Refusal.DOCK_TIMEOUT);
        s.ledFlags = SuperState.LED_FLOWER | SuperState.LED_EH_LOST;
        s.rumbleFlags = SuperState.RUMBLE_FIRED | SuperState.RUMBLE_FULL;
        s.feedWindowOpen = true;
        s.ballFired = true;
        s.firedPiece = BallType.OWN_NECTAR;
        s.firedTimeS = 87.125;
        s.ballStaged = true;
        s.gateKnown = true;
        s.gatePhaseRad = 1.25;
        s.gateRateRadPerS = 17.5;
        s.hoodFeedbackValid = true;
        s.hoodRad = 0.875;
        s.hoodRateRadPerS = -0.5;
        s.liftKnown = true;
        s.liftM = 0.0625;
        s.liftSpeedMps = 0.125;
        s.turretZeroValid = true;
        s.turretZeroRad = -3.25;
        s.liftZeroValid = true;
        s.liftZeroCounts = 123456789012L;
        return s;
    }

    static byte[] bytes(SuperState s) {
        LogRecord r = new LogRecord();
        s.write(r);
        assertFalse(r.overflowed());
        return Arrays.copyOf(r.bytes(), r.length());
    }

    static SuperState roundTrip(SuperState s) {
        LogRecord r = new LogRecord();
        s.write(r);
        r.flip();
        SuperState back = new SuperState();
        back.read(r);
        assertFalse(r.underflowed());
        assertEquals("read every byte", r.length(), r.position());
        return back;
    }

    @Test
    public void everyFieldSurvives() {
        SuperState s = full();
        SuperState b = roundTrip(s);
        assertArrayEquals(bytes(s), bytes(b));
        assertSame(Goal.FLOWER, b.goal);
        assertSame(TeleOpMode.AIM_ASSIST, b.mode);
        assertSame(SuperState.Gate.SLOW_FINISH, b.gate);
        assertSame(SuperState.Shovel.DRAIN, b.shovel);
        assertSame(ShovelPose.DRAIN, b.shovelPose);
        assertSame(SuperState.Rehome.VERIFY, b.rehome);
        assertSame(SuperState.JamState.JAM, b.jam(SuperState.JamMotor.LIFT).state);
        assertEquals(3, b.jam(SuperState.JamMotor.LIFT).tries);
        assertEquals(0.75, b.jam(SuperState.JamMotor.LIFT).stateS, 0.0);
        assertEquals(3, b.queue.size());
        assertSame(BallType.OWN_NECTAR, b.queue.type(1));
        assertSame(BallQueue.Source.FLOWER, b.queue.source(2));
        assertEquals(2.25, b.queue.entryS(1), 0.0);
        assertSame(SuperState.Pocket.HELD, b.pocketRight);
        assertTrue(b.gateFault && b.s2Fault && b.ehLost);
        assertTrue(b.rangeLatched(SuperState.Mech.HOOD));
        assertFalse(b.rangeLatched(SuperState.Mech.LIFT));
        assertSame(Refusal.SHOVEL_POCKET, b.refusal(Goal.FLOWER));
        assertSame(Refusal.DOCK_TIMEOUT, b.refusal(Goal.SCORE));
        assertSame(Refusal.NONE, b.refusal(Goal.PARK));
        assertSame(BallType.OWN_NECTAR, b.firedPiece);
        assertEquals(87.125, b.firedTimeS, 0.0);
        assertEquals(-3.25, b.turretZeroRad, 0.0);
        assertEquals(123456789012L, b.liftZeroCounts);
    }

    @Test
    public void theLayoutIsFixed() {
        int size = bytes(new SuperState()).length;
        assertEquals(size, bytes(full()).length);
        SuperState fullQueue = full();
        fullQueue.queue.addAtMouth(BallType.POLLEN, 4.0, BallQueue.Source.S1);
        assertEquals(size, bytes(fullQueue).length);
    }

    @Test
    public void everySubMachineStateSurvives() {
        SuperState s = new SuperState();
        for (SuperState.Index v : SuperState.Index.values()) {
            s.index = v;
            assertSame(v, roundTrip(s).index);
        }
        for (SuperState.Gate v : SuperState.Gate.values()) {
            s.gate = v;
            assertSame(v, roundTrip(s).gate);
        }
        for (SuperState.Fire v : SuperState.Fire.values()) {
            s.fire = v;
            assertSame(v, roundTrip(s).fire);
        }
        for (SuperState.Aim v : SuperState.Aim.values()) {
            s.aim = v;
            assertSame(v, roundTrip(s).aim);
        }
        for (SuperState.Lift v : SuperState.Lift.values()) {
            s.lift = v;
            assertSame(v, roundTrip(s).lift);
        }
        for (SuperState.Shovel v : SuperState.Shovel.values()) {
            s.shovel = v;
            assertSame(v, roundTrip(s).shovel);
        }
        for (ShovelPose v : ShovelPose.values()) {
            s.shovelPose = v;
            assertSame(v, roundTrip(s).shovelPose);
        }
        for (SuperState.Zero v : SuperState.Zero.values()) {
            s.zero = v;
            assertSame(v, roundTrip(s).zero);
        }
        for (SuperState.Rehome v : SuperState.Rehome.values()) {
            s.rehome = v;
            assertSame(v, roundTrip(s).rehome);
        }
        for (SuperState.JamState v : SuperState.JamState.values()) {
            s.jam[0].state = v;
            assertSame(v, roundTrip(s).jam[0].state);
        }
        for (Goal g : Goal.values()) {
            s.goal = g;
            assertSame(g, roundTrip(s).goal);
            for (Refusal r : Refusal.values()) {
                s.refuse(g, r);
                assertSame(r, roundTrip(s).refusal(g));
            }
        }
    }

    @Test
    public void aBadCodeReadsAsTheStartState() {
        LogRecord r = new LogRecord();
        full().write(r);
        byte[] b = Arrays.copyOf(r.bytes(), r.length());
        b[0] = 99; // goal
        b[2] = 99; // index
        b[7] = -5; // shovel
        LogRecord bad = new LogRecord();
        bad.load(b, 0, b.length);
        SuperState s = new SuperState();
        s.read(bad);
        assertSame(Goal.IDLE, s.goal);
        assertSame(SuperState.Index.EMPTY, s.index);
        assertSame(SuperState.Shovel.STOW, s.shovel);
        assertSame(SuperState.Gate.SLOW_FINISH, s.gate);
    }

    @Test
    public void clearEventsClearsOnlyTheOneLoopEvents() {
        SuperState s = full();
        s.clearEvents();
        assertFalse(s.ballFired);
        assertFalse(s.feedWindowOpen);
        assertSame(BallType.UNKNOWN, s.firedPiece);
        assertEquals(0, s.ledFlags);
        assertEquals(0, s.rumbleFlags);
        assertSame("the machines keep their states", SuperState.Shovel.DRAIN, s.shovel);
        assertEquals(7, s.launchCount);
        assertEquals(3, s.queue.size());
        assertTrue(s.gateFault);
    }

    @Test
    public void clearIsTheStartState() {
        SuperState s = full();
        s.clear();
        assertArrayEquals(bytes(new SuperState()), bytes(s));
        assertSame(SuperState.Zero.UNCONFIRMED, s.zero);
        assertSame(SuperState.Lift.ZERO_UNKNOWN, s.lift);
        assertSame(SuperState.Gate.UNKNOWN_PHASE, s.gate);
        assertSame(SuperState.Pocket.UNKNOWN, s.pocketLeft);
        assertFalse(s.countKnown);
    }

    @Test
    public void copyFromCopiesEverything() {
        SuperState s = full();
        SuperState c = new SuperState();
        c.copyFrom(s);
        assertArrayEquals(bytes(s), bytes(c));
        c.jam[0].tries = 99;
        assertEquals("deep copy of the jam records", 1, s.jam[0].tries);
        c.queue.clear();
        assertEquals("deep copy of the queue", 3, s.queue.size());
    }

    @Test
    public void anUnknownCountActsAsFour() {
        // G407 (PORT-MAP.md 6.3): doubt keeps the count high; the count never reads below the queue.
        SuperState s = new SuperState();
        assertEquals(BallQueue.CAPACITY, s.limitCount());
        s.countKnown = true;
        assertEquals(0, s.limitCount());
        s.queue.addAtMouth(BallType.POLLEN, 0.0, BallQueue.Source.S1);
        s.queue.addAtMouth(BallType.POLLEN, 0.0, BallQueue.Source.S1);
        s.heldCount = 1;
        assertEquals(2, s.limitCount());
        s.heldCount = 3;
        assertEquals(3, s.limitCount());
    }

    @Test
    public void theShovelPoseAxisMatchesTheClearanceMap() {
        for (ShovelPose p : ShovelPose.values()) {
            assertEquals(p.name(), p.clearance().name());
        }
        assertTrue(ShovelPose.STOW.liftMayMove() && ShovelPose.GATE.liftMayMove());
        assertFalse(ShovelPose.SWEEP.liftMayMove() || ShovelPose.INSERT.liftMayMove() || ShovelPose.DRAIN.liftMayMove());
        assertTrue(ShovelPose.SWEEP.isOut() && ShovelPose.INSERT.isOut() && ShovelPose.DRAIN.isOut());
        assertFalse(ShovelPose.STOW.isOut() || ShovelPose.GATE.isOut());
        assertSame(ShovelPose.STOW, ShovelPose.of(-1));
    }

    @Test
    public void refusalCodesAreUniqueAndStable() {
        boolean[] seen = new boolean[Refusal.MAX_CODE];
        for (Refusal r : Refusal.values()) {
            assertTrue(r.name(), r.code >= 0 && r.code < Refusal.MAX_CODE);
            assertFalse("duplicate code " + r.code, seen[r.code]);
            seen[r.code] = true;
            assertSame(r, Refusal.of(r.code));
            assertTrue(r.name() + " has Driver Station words", !r.text.isEmpty() && r.text.length() <= 40);
            assertFalse(r.name(), r.text.endsWith("."));
        }
        assertEquals("codes fit one signed log byte", true, Refusal.MAX_CODE <= 128);
        assertSame(Refusal.NONE, Refusal.of(-1));
        assertSame(Refusal.NONE, Refusal.of(Refusal.MAX_CODE));
        assertSame(Refusal.NONE, Refusal.of(39));
        assertEquals(0, Refusal.NONE.code);
        assertEquals(24, Refusal.EH_LOST.code);
        assertEquals(43, Refusal.SHOVEL_POCKET.code);
    }
}
