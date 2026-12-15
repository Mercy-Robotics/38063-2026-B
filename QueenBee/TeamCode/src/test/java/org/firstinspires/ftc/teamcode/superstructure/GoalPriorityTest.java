package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.superstructure.Requests.Source;
import org.junit.Test;

/**
 * M5-PLAN.md 1.1 {@code GoalPriorityTest}: the one priority table of PORT-MAP.md 6.6 in {@link Requests}. Rule and fault
 * stops beat the forced park, which beats every driver goal and assist (the reverse holds still work under it); jam beats
 * SCORE beats PARK beats FLOWER beats COLLECT; the turret re-home takes only the turret, never the goal; a released hold
 * falls back to the mode's default goal the same loop. The order of the asks inside a loop never changes the answer,
 * except that a tie keeps the earlier ask.
 */
public class GoalPriorityTest {
    private final Requests r = new Requests();

    @Test
    public void noAskIsTheModeDefault() {
        assertSame(Goal.IDLE, r.goal());
        assertNull(r.goalSource());
        assertTrue(r.goalIsDefault());
        r.setDefault(Goal.HOLD);
        assertSame(Goal.HOLD, r.goal());
        r.setDefault(null);
        assertSame("a null default is IDLE", Goal.IDLE, r.goal());
    }

    @Test
    public void theGoalOrderOfRow3() {
        // jam beats SCORE beats PARK beats FLOWER beats COLLECT, in every ask order
        Goal[] ordered = {Goal.EJECT_INDEXER, Goal.SCORE, Goal.PARK, Goal.FLOWER, Goal.COLLECT};
        for (int win = 0; win < ordered.length; win++) {
            for (int rot = 0; rot < ordered.length; rot++) {
                r.clear();
                for (int i = 0; i < ordered.length; i++) {
                    Goal g = ordered[(i + rot) % ordered.length];
                    if (indexOf(ordered, g) >= win) {
                        r.ask(g, Source.DRIVER);
                    }
                }
                assertSame("rotation " + rot, ordered[win], r.goal());
                assertSame(Source.DRIVER, r.goalSource());
            }
        }
        assertTrue(Goal.EJECT_FLYWHEEL.beats(Goal.SCORE));
        assertTrue(Goal.SCORE.beats(Goal.PARK));
        assertTrue(Goal.PARK.beats(Goal.FLOWER));
        assertTrue(Goal.FLOWER.beats(Goal.COLLECT));
        assertTrue(Goal.COLLECT.beats(Goal.MANUAL));
        assertTrue(Goal.MANUAL.beats(Goal.HOLD));
        assertTrue(Goal.HOLD.beats(Goal.IDLE));
        assertFalse("a tie never beats", Goal.SCORE.beats(Goal.SCORE));
        assertTrue("anything beats no goal", Goal.IDLE.beats(null));
    }

    @Test
    public void ruleAndFaultStopsBeatEverythingTheForcedParkIncluded() {
        r.ask(Goal.SCORE, Source.DRIVER);
        r.ask(Goal.PARK, Source.FORCED_PARK);
        r.ask(Goal.EJECT_INDEXER, Source.DRIVER);
        r.ask(Goal.IDLE, Source.RULE);
        assertSame(Goal.IDLE, r.goal());
        assertSame(Source.RULE, r.goalSource());
        assertTrue(r.stopAsked());
        assertTrue(r.fireHeld());

        r.clear();
        r.ask(Goal.IDLE, Source.FAULT);
        r.ask(Goal.COLLECT, Source.AUTO);
        r.ask(Goal.PARK, Source.FORCED_PARK);
        assertSame(Goal.IDLE, r.goal());
        assertSame(Source.FAULT, r.goalSource());
        assertTrue(Source.RULE.isStop() && Source.FAULT.isStop());
        assertFalse(Source.FORCED_PARK.isStop());
    }

    @Test
    public void theForcedParkBeatsEveryDriverAssistAndAutoGoal() {
        Goal[] others = {Goal.SCORE, Goal.FLOWER, Goal.COLLECT, Goal.HOLD, Goal.MANUAL, Goal.CHECK};
        Source[] sources = {Source.DRIVER, Source.ASSIST, Source.AUTO};
        for (Goal g : others) {
            for (Source s : sources) {
                r.clear();
                r.ask(g, s);
                r.ask(Goal.PARK, Source.FORCED_PARK);
                assertSame(g + " from " + s, Goal.PARK, r.goal());
                assertSame(Source.FORCED_PARK, r.goalSource());
                assertTrue(r.forcedParkActive());
                // asked after the park too
                r.clear();
                r.ask(Goal.PARK, Source.FORCED_PARK);
                r.ask(g, s);
                assertSame(Goal.PARK, r.goal());
            }
        }
    }

    @Test
    public void theReverseHoldsStillWorkUnderTheForcedPark() {
        // PORT-MAP.md 6.6 rows 2 and 5: the four reverse holds never drive, so they act during the takeover.
        Goal[] ejects = {Goal.EJECT_INDEXER, Goal.EJECT_FLYWHEEL, Goal.EJECT_ROLLER, Goal.GENTLE_REVERSE};
        for (Goal e : ejects) {
            assertTrue(e.isEject());
            r.clear();
            r.ask(Goal.PARK, Source.FORCED_PARK);
            r.ask(e, Source.DRIVER);
            assertSame(e, r.goal());
            assertSame(Source.DRIVER, r.goalSource());
            assertTrue("the forced park still owns the drive", r.forcedParkActive());
            assertTrue("an eject holds fire", r.fireHeld());
        }
        assertTrue(Goal.EJECT_INDEXER.isJamHold());
        assertTrue(Goal.EJECT_FLYWHEEL.isJamHold());
        assertFalse(Goal.EJECT_ROLLER.isJamHold());
        assertFalse(Goal.SCORE.isEject());
    }

    @Test
    public void theTurretRehomeIsNotAGoal() {
        // PORT-MAP.md 6.6 row 4: the re-home owns only the turret; it never changes the goal or holds the other machines.
        SuperState sup = new SuperState();
        r.ask(Goal.SCORE, Source.DRIVER);
        for (SuperState.Rehome h : SuperState.Rehome.values()) {
            sup.rehome = h;
            assertSame(h.name(), Goal.SCORE, r.goal());
        }
        sup.rehome = SuperState.Rehome.SEEK;
        assertTrue(sup.rehomeOwnsTurret());
        sup.rehome = SuperState.Rehome.BACK_OFF;
        assertTrue(sup.rehomeOwnsTurret());
        sup.rehome = SuperState.Rehome.WAIT_SAFE;
        assertFalse("waiting for a safe moment does not take the turret", sup.rehomeOwnsTurret());
        sup.rehome = SuperState.Rehome.VERIFY;
        assertFalse(sup.rehomeOwnsTurret());
        sup.rehome = SuperState.Rehome.IDLE;
        assertFalse(sup.rehomeOwnsTurret());
    }

    @Test
    public void aReleasedHoldFallsBackToTheDefaultTheSameLoop() {
        r.setDefault(Goal.HOLD);
        r.ask(Goal.COLLECT, Source.DRIVER);
        r.reverseRoller = true;
        assertSame(Goal.COLLECT, r.goal());
        // next loop: RB released
        r.clear();
        r.setDefault(Goal.HOLD);
        assertSame(Goal.HOLD, r.goal());
        assertTrue(r.goalIsDefault());
        assertFalse("every hold flag clears with the loop", r.reverseRoller);
        assertSame("the default resets too", Goal.IDLE, new Requests().defaultGoal());
    }

    @Test
    public void aTieKeepsTheEarlierAsk() {
        r.ask(Goal.EJECT_INDEXER, Source.ASSIST);
        r.ask(Goal.EJECT_FLYWHEEL, Source.DRIVER);
        assertSame(Goal.EJECT_INDEXER, r.goal());
        assertSame(Source.ASSIST, r.goalSource());
    }

    @Test
    public void fireIsHeldByStopsHoldsAndGoalsThatHoldFire() {
        r.ask(Goal.SCORE, Source.DRIVER);
        assertFalse(r.fireHeld());
        r.holdFire = true;
        assertTrue("HOLD FIRE", r.fireHeld());
        r.holdFire = false;
        r.jamFlywheel = true;
        assertTrue("a jam hold", r.fireHeld());
        r.clear();
        r.ask(Goal.FLOWER, Source.ASSIST);
        assertTrue("FLOWER holds fire", r.fireHeld());
        r.clear();
        r.ask(Goal.PARK, Source.FORCED_PARK);
        assertTrue("PARK while driving holds fire", r.fireHeld());
        r.parkedAtSpot = true;
        assertFalse("parked on the spot may fire", r.fireHeld());
        r.ask(Goal.IDLE, Source.RULE);
        assertTrue("but never under a stop", r.fireHeld());
    }

    @Test
    public void nullsAreIgnoredAndExtraAsksOverflow() {
        r.ask(null, Source.DRIVER);
        r.ask(Goal.SCORE, null);
        assertEquals(0, r.askCount());
        assertTrue(r.goalIsDefault());
        for (int i = 0; i < Requests.MAX_ASKS; i++) {
            r.ask(Goal.COLLECT, Source.DRIVER);
        }
        assertFalse(r.overflowed());
        r.ask(Goal.SCORE, Source.DRIVER);
        assertTrue(r.overflowed());
        assertEquals(Requests.MAX_ASKS, r.askCount());
        assertSame("a dropped ask never wins", Goal.COLLECT, r.goal());
        assertNull(r.askGoal(Requests.MAX_ASKS));
        assertNull(r.askSource(-1));
    }

    @Test
    public void codesAreStable() {
        // Append-only log orders: a renumbering would misread every old log.
        assertEquals(0, Goal.IDLE.ordinal());
        assertEquals(11, Goal.CHECK.ordinal());
        assertSame(Goal.IDLE, Goal.of(-1));
        assertSame(Goal.IDLE, Goal.of(99));
        assertSame(Goal.SCORE, Goal.of(Goal.SCORE.ordinal()));
        assertEquals(0, Source.DRIVER.ordinal());
        assertEquals(5, Source.FAULT.ordinal());
        assertSame(Source.DRIVER, Source.of(42));
    }

    private static int indexOf(Goal[] a, Goal g) {
        for (int i = 0; i < a.length; i++) {
            if (a[i] == g) {
                return i;
            }
        }
        return -1;
    }
}
