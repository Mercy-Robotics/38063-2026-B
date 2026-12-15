package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.SplittableRandom;

/**
 * {@code SimDriverTest} (M5-PLAN.md 1.1 SIM): the sim driver presses only through {@code GamepadIOSim} with the robot's
 * bindings table, with a seeded reaction delay (0.25 s +/- 0.05 s) and seeded 5% stick noise; and its hands steer the
 * sim robot (the M1 robot-centric sticks) to a pose. Ungated: it needs no superstructure.
 */
public class SimDriverTest {
    private static final long LOOP_NS = 20_000_000L;

    /** Every job the four policies and the scenarios press, by phase and mode. */
    private static final String[][] USED = {
            {"PLAY", "AUTO_SCORE", "COLLECT"}, {"PLAY", "AUTO_SCORE", "SCORE_ASSIST"},
            {"PLAY", "AUTO_SCORE", "ELEMENT_ASSIST"}, {"PLAY", "AUTO_SCORE", "PARK"},
            {"PLAY", "AUTO_SCORE", "DRIVE_FRAME"}, {"PLAY", "AIM_ASSIST", "FIRE"},
            {"PLAY", "MANUAL", "FIRE_PRESET"}, {"PLAY", "MANUAL", "LIFT_UP"}, {"PLAY", "MANUAL", "COLLECT"},
            {"PLAY", "MANUAL", "DRIVE_FRAME"},
            {"INIT", "", "ALLIANCE_RED"}, {"INIT", "", "MODE_MANUAL"}, {"INIT", "", "MODE_AIM_ASSIST"},
            {"INIT", "", "COUNT_UP"}, {"INIT", "", "COUNT_DOWN"}, {"INIT", "", "INIT_CONFIRM"},
    };

    private static SimDriver driver(long seed) {
        SimWorld.Options o = new SimWorld.Options().seed(1L);
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.IDEAL, KineticPort.NONE, new RobotHooks());
        return new SimDriver(r.parts.gamepads, new SimBindings(false), seed);
    }

    @Test
    public void everyJobThePoliciesUseHasAControl() {
        SimBindings b = new SimBindings(false);
        for (String[] u : USED) {
            SimBindings.Binding x = "INIT".equals(u[0]) ? b.init(u[2]) : b.play(u[1], u[2]);
            assertNotNull("config.Bindings has no " + String.join(" ", u), x);
        }
    }

    @Test
    public void theBindingsMatchTheDesignLayout() {
        SimBindings b = new SimBindings(false);
        SimBindings.Binding collect = b.play("AUTO_SCORE", "COLLECT");
        assertEquals(0, collect.pad);
        assertEquals(GamepadInputs.RIGHT_BUMPER, collect.bit);
        assertEquals(SimBindings.Axis.RIGHT_TRIGGER, b.play("AUTO_SCORE", "SCORE_ASSIST").axis);
        assertEquals(SimBindings.Axis.RIGHT_TRIGGER, b.play("MANUAL", "FIRE_PRESET").axis);
        assertEquals(SimBindings.Axis.LEFT_TRIGGER, b.play("AUTO_SCORE", "ELEMENT_ASSIST").axis);
        SimBindings.Binding mode = b.init("MODE_MANUAL");
        assertEquals(GamepadInputs.LEFT_BUMPER, mode.bit);
        assertEquals(1.0, mode.holdS, 0.0);
        assertEquals("the forced-park cancel is gamepad 2", 1, b.play("AUTO_SCORE", "CANCEL_FORCED_PARK").pad);
        assertEquals("no score assist in MANUAL", null, b.play("MANUAL", "SCORE_ASSIST"));
    }

    @Test
    public void aHoldReachesThePadOnlyAfterTheReactionTime() {
        SimDriver d = driver(3L);
        GamepadInputs pad = padOf(d);
        d.initPhase(false);
        long t = 0L;
        d.now(t);
        assertTrue(d.hold("COLLECT"));
        d.update(t);
        long lo = (long) ((SimDriver.REACTION_S - SimDriver.REACTION_JITTER_S) * 1e9);
        long hi = (long) ((SimDriver.REACTION_S + SimDriver.REACTION_JITTER_S) * 1e9);
        long seenAt = -1L;
        for (int i = 1; i <= 30 && seenAt < 0; i++) {
            t += LOOP_NS;
            d.update(t);
            if (pad.down(0, GamepadInputs.RIGHT_BUMPER)) {
                seenAt = t;
            }
        }
        assertTrue("never pressed", seenAt > 0);
        assertTrue("too early: " + seenAt, seenAt >= lo);
        assertTrue("too late: " + seenAt, seenAt <= hi + LOOP_NS);
        assertEquals(seenAt, d.lastDelayNs);
        d.now(t);
        d.release("COLLECT");
        d.update(t);
        assertTrue("still down inside the reaction time", pad.down(0, GamepadInputs.RIGHT_BUMPER));
        for (int i = 0; i < 20; i++) {
            t += LOOP_NS;
            d.update(t);
        }
        assertFalse(pad.down(0, GamepadInputs.RIGHT_BUMPER));
    }

    @Test
    public void theReactionDelayIsSeeded() {
        long[] a = delays(11L);
        long[] b = delays(11L);
        long[] c = delays(12L);
        for (int i = 0; i < a.length; i++) {
            assertEquals(a[i], b[i]);
            assertTrue(Math.abs(a[i] * 1e-9 - SimDriver.REACTION_S) <= SimDriver.REACTION_JITTER_S + 0.021);
        }
        boolean differ = false;
        for (int i = 0; i < a.length; i++) {
            differ |= a[i] != c[i];
        }
        assertTrue("another seed, other delays", differ);
    }

    /** Ten taps 1 s apart; the delay each took to reach the pad. */
    private static long[] delays(long seed) {
        SimDriver d = driver(seed);
        d.initPhase(false);
        long[] out = new long[10];
        long t = 0L;
        for (int k = 0; k < 10; k++) {
            d.now(t);
            if (k % 2 == 0) {
                d.hold("COLLECT");
            } else {
                d.release("COLLECT");
            }
            d.update(t);
            long applied = d.applied;
            for (int i = 0; i < 50; i++) {
                t += LOOP_NS;
                d.update(t);
                if (d.applied != applied) {
                    out[k] = d.lastDelayNs;
                    applied = d.applied;
                }
            }
        }
        return out;
    }

    @Test
    public void aPushedStickCarriesSeededNoiseAndALetGoStickReadsZero() {
        SimDriver d = driver(5L);
        GamepadInputs pad = padOf(d);
        d.initPhase(false);
        long t = 0L;
        d.now(t);
        d.sticks(0.5, 0.0, 0.0);
        d.update(t);
        for (int i = 0; i < 20; i++) {
            t += LOOP_NS;
            d.update(t);
        }
        int n = 2000;
        double sum = 0.0;
        double sq = 0.0;
        for (int i = 0; i < n; i++) {
            t += LOOP_NS;
            d.update(t);
            double fwd = -pad.leftY[0];
            sum += fwd;
            sq += fwd * fwd;
            assertEquals("no left push", 0.0, pad.leftX[0], 0.0);
        }
        double mean = sum / n;
        double sd = Math.sqrt(sq / n - mean * mean);
        assertEquals(0.5, mean, 0.01);
        assertEquals(SimDriver.STICK_NOISE, sd, 0.01);
        d.now(t);
        d.sticks(0.0, 0.0, 0.0);
        for (int i = 0; i < 20; i++) {
            t += LOOP_NS;
            d.update(t);
        }
        assertEquals(0.0, pad.leftY[0], 0.0);
    }

    @Test
    public void aTimedHoldIsHeldItsTimeThenLetGo() {
        SimDriver d = driver(7L);
        GamepadInputs pad = padOf(d);
        d.initPhase(true);
        long t = 0L;
        d.now(t);
        assertTrue(d.holdTimed("MODE_MANUAL"));
        long down = 0L;
        for (int i = 0; i < 150; i++) {
            d.update(t);
            if (pad.down(0, GamepadInputs.LEFT_BUMPER)) {
                down += LOOP_NS;
            }
            t += LOOP_NS;
            d.now(t);
        }
        double heldS = down * 1e-9;
        assertTrue("held past its 1 s: " + heldS, heldS >= 1.0);
        assertTrue("then let go: " + heldS, heldS <= 1.0 + SimDriver.HOLD_MARGIN_S + 2.0 * SimDriver.REACTION_JITTER_S + 0.05);
        assertFalse(pad.down(0, GamepadInputs.LEFT_BUMPER));
    }

    @Test
    public void theDriverHoldsNoRobotOrWorldReference() {
        for (Field f : SimDriver.class.getDeclaredFields()) {
            if (Modifier.isStatic(f.getModifiers())) {
                continue;
            }
            Class<?> t = f.getType();
            while (t.isArray()) {
                t = t.getComponentType();
            }
            boolean ok = t.isPrimitive() || t == String.class || t == GamepadInputs.class || t == SimBindings.class
                    || t == SimBindings.Binding.class || t == SplittableRandom.class;
            assertTrue("SimDriver." + f.getName() + " is a " + t.getName(), ok);
        }
    }

    @Test
    public void theDriversHandsSteerTheSimRobotToAPose() {
        // the M1 robot-centric sticks (the test's own hooks, not the TeleOp seam): checks the stick senses and driveTo
        SimWorld.Options o = Scenarios.teleopOptions(21L);
        o.start(0.6, 0.6, 0.0);
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.IDEAL, KineticPort.NONE, new RobotHooks());
        r.kind(MatchInputs.Kind.TELEOP);
        SimDriver d = new SimDriver(r.parts.gamepads, new SimBindings(false), 21L);
        TeleOpRun run = new TeleOpRun("driver-steer", 21L, r, d, DriverPolicy.idle("AUTO_SCORE", 0));
        run.init(0.5);
        run.start();
        double tx = 1.2;
        double ty = 0.9;
        double th = StrictMath.PI / 2.0;
        for (int i = 0; i < 400; i++) {
            d.now(run.nowNs());
            run.driveTo(tx, ty, th, 0.6);
            d.update(run.nowNs());
            r.loop();
        }
        assertEquals(tx, run.x(), 0.08);
        assertEquals(ty, run.y(), 0.08);
        assertEquals(0.0, TeleOpRun.wrap(th - run.heading()), StrictMath.toRadians(6.0));
        assertNotEquals("the pads were driven", 0L, d.applied);
    }

    private static GamepadInputs padOf(SimDriver d) {
        try {
            Field f = SimDriver.class.getDeclaredField("pad");
            f.setAccessible(true);
            return (GamepadInputs) f.get(d);
        } catch (ReflectiveOperationException e) {
            throw new AssertionError(e);
        }
    }
}
