package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningSnapshot;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.sim.CoastingWheel;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.telemetry.DsScreen;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** The open gate waits for the flywheel. */
public class GateWaitTest {
    private static final double DT = SuperRig.DT;
    /** A shot's wheel speed (rad/s). */
    private static final double SHOT = 195.0;
    private TuningSnapshot saved;

    @Before
    public void noTurret() {
        saved = TuningSnapshot.take();
        QbTuning.Pit.DISABLE_TURRET = true; // the rig's turret does not move: driven, it would lose its zero
    }

    @After
    public void restore() {
        saved.restore();
        TuningShadow.bump();
        GateCrank.forgetLeftOpen();
    }

    /** START in TELEOP, MANUAL shooting, with this many balls entered. */
    private static SuperRig teleOp(int balls) {
        SuperRig r = new SuperRig();
        start(r, balls);
        return r;
    }

    private static void start(SuperRig r, int balls) {
        r.state.tuning = new TuningShadow();
        r.req.initConfirm = true;
        r.req.countEntry = balls;
        r.loop();
        r.req.initConfirm = false;
        r.req.countEntry = Requests.NO_COUNT_ENTRY;
        r.in.match.phase = MatchInputs.Phase.RUNNING;
        r.in.match.started = true;
        r.loop();
    }

    private static void reads(SuperRig r, double radPerS) {
        double cps = radPerS * Shooter.MAIN_COUNTS_PER_RAD;
        r.in.shooter.wheelCounts += cps * DT;
        r.in.shooter.wheelCountsPerS = cps;
    }

    private static void ask(SuperRig r, Goal goal, boolean shot) {
        r.req.clear();
        r.req.fireMode = FireMode.MANUAL;
        r.req.fireAsked = shot;
        r.req.ask(goal, Requests.Source.DRIVER);
        r.loop();
    }

    /** The driver holds the shot for a second: the wheel has power, and its encoder reads the speed. */
    private static void shoot(SuperRig r) {
        for (int k = 0; k < 50; k++) {
            reads(r, SHOT);
            ask(r, Goal.MANUAL, true);
        }
        assertTrue("the wheel had power", r.out.shooter.wheelPower > 0.0);
    }

    /** A finished turn that ran this far past closed, as a slow loop at its end leaves it. */
    private static void leavePast(SuperRig r, double turns) {
        GateCrank g = r.sup.fire.gate;
        assertTrue(g.feed(r.ctx.tS, false));
        g.update(r.ctx.tS, 0.0, true, false);
        g.update(r.ctx.tS, (1.0 - g.releasePhase + turns) / g.rateTurnsPerS, false, false);
        assertEquals(turns, g.phase(), 1e-6);
    }

    /** A dead encoder reads 0 right after a shot: the open gate stays still for the whole coast-down, then closes. */
    @Test
    public void aDeadEncoderDoesNotTurnTheGateIntoACoastingWheel() {
        SuperRig r = teleOp(0);
        shoot(r);
        leavePast(r, 0.3);
        for (int k = 0; k < 24.9 / DT; k++) {
            reads(r, 0.0);
            ask(r, Goal.COLLECT, false);
            assertFalse("no fault after " + k * DT + " s", r.sup.gate.faulted());
            assertFalse("turned after " + k * DT + " s", r.sup.gate.closing() || r.sup.gate.closed());
            assertTrue("pushed after " + k * DT + " s", r.out.indexer.rollerPower <= 0.0);
        }
        for (int k = 0; k < 10.0 / DT; k++) {
            reads(r, 0.0);
            ask(r, Goal.COLLECT, false);
            assertFalse("the fault comes after the wait", r.sup.gate.faulted());
        }
        assertTrue(r.sup.gate.closed());
    }

    /**
     * A finger past closed on either side of nothing S2 shows: no turn while the wheel coasts, in TELEOP, whether this
     * OpMode left it or the last one did, and whether the encoder reads the coast or nothing.
     */
    @Test
    public void noPhaseTurnsTheGateBeforeTheWheelIsSlow() {
        for (double past : new double[] {0.16, 0.25, 0.32}) {
            for (boolean restored : new boolean[] {false, true}) {
                for (boolean dead : new boolean[] {false, true}) {
                    turnsOnlyOnceSlow(past, restored, dead);
                }
            }
        }
    }

    private static void turnsOnlyOnceSlow(double past, boolean restored, boolean dead) {
        String which = past + (restored ? " restored" : "") + (dead ? " dead encoder" : "");
        SuperRig r = teleOp(0);
        SuperRig next = restored ? new SuperRig() : null; // built first: building forgets the last gate
        shoot(r);
        leavePast(r, past);
        CoastingWheel wheel = new CoastingWheel(SHOT);
        double sinceS = 0.0;
        if (restored) {
            reads(r, SHOT);
            ask(r, Goal.MANUAL, true); // the OpMode ends with the wheel powered
            r.sup.gate.halt();
            sinceS = 8.0; // AUTO to TELEOP
            wheel.step(sinceS);
            next.ctx.tS = r.ctx.tS + sinceS;
            next.sup.reset(next.state, next.ctx.tS);
            start(next, 0);
            r = next;
        }
        for (double t = sinceS; t < 32.0; t += DT) {
            wheel.step(DT);
            r.in.shooter.wheelCounts = dead ? r.in.shooter.wheelCounts : wheel.counts();
            r.in.shooter.wheelCountsPerS = dead ? 0.0 : wheel.countsPerS();
            ask(r, Goal.COLLECT, false);
            assertFalse(which + ": fault at " + t, r.sup.gate.faulted());
            if (wheel.mainRadPerS() > Superstructure.CLOSE_WHEEL_RAD_PER_S || dead && t < 24.9) {
                assertFalse(which + ": turned at " + t, r.sup.gate.closing() || r.sup.gate.closed());
            }
        }
        assertTrue(which + ": closed in the end", r.sup.gate.closed());
    }

    /** The next OpMode trusts the carried phase for 30 s: after that a hand may have moved the finger. */
    @Test
    public void aCarriedGatePhaseExpires() {
        for (double gapS : new double[] {29.0, 31.0}) {
            SuperRig r = teleOp(0);
            SuperRig next = new SuperRig(); // built first: building forgets the last gate
            leavePast(r, 0.3);
            r.sup.gate.halt();
            next.ctx.tS = r.ctx.tS + gapS;
            next.sup.reset(next.state, next.ctx.tS);
            next.loop();
            assertEquals(gapS + " s", gapS < 30.0, next.sup.gate.phaseKnown());
            assertFalse(next.sup.gate.closed());
            assertFalse(next.sup.gate.mayPush());
        }
    }

    private static String screen(SuperRig r) {
        DsScreen screen = new DsScreen(r.state.tuning);
        screen.in().init = false;
        screen.in().sup = r.s();
        screen.update(0.0);
        return screen.text().toString();
    }

    /** The turret from its stop to the preset's angle, as fast as it can turn: a shot needs it on its target. */
    private static void turnTurretAhead(SuperRig r) {
        long ahead = Math.round(-TurretZero.STOP_POS_RAD * TurretZero.COUNTS_PER_RAD);
        while (r.in.turret.rawCounts > ahead) {
            r.in.turret.rawCounts = Math.max(ahead, r.in.turret.rawCounts - 50);
            ask(r, Goal.HOLD, false);
        }
    }

    /** A shot, a gate fault and Y, with three balls in the lane and none at the gate. */
    private static SuperRig retried(boolean turret) {
        QbTuning.Pit.DISABLE_TURRET = !turret;
        TuningShadow.bump();
        SuperRig r = teleOp(3);
        if (turret) {
            turnTurretAhead(r);
        }
        shoot(r);
        r.sup.fire.gate.fault();
        reads(r, SHOT);
        ask(r, Goal.EJECT_INDEXER, false);
        assertFalse(r.sup.gate.faulted());
        return r;
    }

    /** MANUAL: the driver holds the shot, is told to let go, and the lane then loads and shoots. */
    @Test
    public void aHeldShotAfterTheRetrySaysLetGoAndLoads() {
        SuperRig r = retried(true);
        CoastingWheel wheel = new CoastingWheel(SHOT);
        for (int k = 0; k < 3.0 / DT; k++) {
            reads(r, SHOT);
            ask(r, Goal.MANUAL, true);
            assertTrue(r.out.indexer.rollerPower <= 0.0);
        }
        assertTrue(screen(r), screen(r).contains("let go to load"));
        for (int k = 0; k < 27.0 / DT && !r.in.indexer.s2Blocked; k++) {
            wheel.step(DT);
            r.in.shooter.wheelCounts = wheel.counts();
            r.in.shooter.wheelCountsPerS = wheel.countsPerS();
            ask(r, Goal.HOLD, false);
            r.in.indexer.s2Blocked = r.out.indexer.rollerPower > 0.0; // the pushed ball reaches the beam
        }
        assertTrue("the lane loads", r.in.indexer.s2Blocked);
        r.state.fire.permit = true;
        for (int k = 0; k < 5.0 / DT && !r.sup.gate.closed(); k++) {
            reads(r, 1.01 * r.sup.mech.shooter.targetRadPerS()); // the counts are whole: read a little high
            ask(r, Goal.MANUAL, true);
            // the ball leaves the beam at the release point
            r.in.indexer.s2Blocked &= !(r.sup.fire.feeding() && r.sup.gate.phase() > r.sup.gate.releasePhase);
        }
        assertTrue("the shot's turn closes the gate", r.sup.gate.closed());
        assertEquals("one ball shot", 2, r.s().heldCount);
    }

    /** AUTO_SCORE asks by itself, so there is nothing to let go of: the lane loads with the wheel off. */
    @Test
    public void autoScoreLoadsAfterTheRetryWithTheWheelOff() {
        SuperRig r = retried(false);
        CoastingWheel wheel = new CoastingWheel(SHOT);
        boolean loaded = false;
        for (int k = 0; k < 27.0 / DT && !loaded; k++) {
            wheel.step(DT);
            r.in.shooter.wheelCounts = wheel.counts();
            r.in.shooter.wheelCountsPerS = wheel.countsPerS();
            r.req.clear();
            r.req.fireMode = FireMode.AUTO_SCORE;
            r.req.fireAsked = true;
            r.req.ask(Goal.HOLD, Requests.Source.DRIVER);
            r.loop();
            assertEquals("the wheel is off", 0.0, r.out.shooter.wheelPower, 0.0);
            assertFalse(screen(r).contains("let go"));
            loaded = r.out.indexer.rollerPower > 0.0;
        }
        assertTrue("the lane loads", loaded);
    }

    /** The Driver Station says why nothing moves, both for the close and for the push after Y. */
    @Test
    public void theScreenSaysTheWheelIsStopping() {
        for (boolean afterY : new boolean[] {false, true}) {
            SuperRig r = teleOp(0);
            shoot(r);
            if (afterY) {
                r.sup.fire.gate.fault();
                reads(r, SHOT);
                ask(r, Goal.EJECT_INDEXER, false);
            } else {
                leavePast(r, 0.3);
            }
            CoastingWheel wheel = new CoastingWheel(SHOT);
            for (double t = 0.0; t < 27.0; t += DT) {
                wheel.step(DT);
                r.in.shooter.wheelCounts = wheel.counts();
                r.in.shooter.wheelCountsPerS = wheel.countsPerS();
                ask(r, Goal.COLLECT, false);
                if (t < 24.9) {
                    assertTrue(screen(r), screen(r).contains("GATE OPEN: wheel stopping"));
                }
            }
            assertFalse(screen(r), screen(r).contains("GATE OPEN"));
        }
    }

    /** A setup page's longer coast-down moves the fault with it: a dead encoder never faults. */
    @Test
    public void theFaultFollowsTheMeasuredCoast() {
        SuperRig r = teleOp(0);
        r.sup.coastS = 40.0;
        shoot(r);
        leavePast(r, 0.3);
        for (double t = 0.0; t < 50.0; t += DT) {
            reads(r, 0.0);
            ask(r, Goal.COLLECT, false);
            assertFalse("no fault", r.sup.gate.faulted());
            if (t < 39.9) {
                assertFalse(r.sup.gate.closing() || r.sup.gate.closed());
            }
        }
        assertTrue(r.sup.gate.closed());
    }

    /** INIT renews nothing: the carried phase keeps ageing until START, also over an OpMode stopped in INIT. */
    @Test
    public void aCarriedGatePhaseAgesThroughInit() {
        for (double initS : new double[] {10.0, 31.0}) {
            for (boolean reopened : new boolean[] {false, true}) {
                SuperRig r = teleOp(0);
                SuperRig next = new SuperRig(); // built first: building forgets the last gate
                SuperRig third = new SuperRig();
                leavePast(r, 0.3);
                r.sup.gate.halt();
                next.ctx.tS = r.ctx.tS + 5.0;
                next.sup.reset(next.state, next.ctx.tS);
                SuperRig last = next;
                double inNextS = reopened ? initS / 2.0 : initS;
                for (double t = 0.0; t < inNextS; t += DT) {
                    next.loop();
                }
                if (reopened) {
                    third.ctx.tS = next.ctx.tS;
                    third.sup.reset(third.state, third.ctx.tS);
                    for (double t = 0.0; t < initS / 2.0; t += DT) {
                        third.loop();
                    }
                    last = third;
                }
                String which = initS + " s" + (reopened ? " reopened" : "");
                assertEquals(which, initS < 25.0, last.sup.gate.phaseKnown());
                assertFalse(which, last.sup.gate.closed());
            }
        }
    }

    /** A START within the 30 s keeps the phase for the rest of the OpMode. */
    @Test
    public void aCarriedGatePhaseIsKeptFromStart() {
        SuperRig r = teleOp(0);
        SuperRig next = new SuperRig();
        leavePast(r, 0.3);
        r.sup.gate.halt();
        next.ctx.tS = r.ctx.tS + 8.0;
        next.sup.reset(next.state, next.ctx.tS);
        start(next, 0);
        next.in.match.phase = MatchInputs.Phase.RUNNING;
        for (double t = 0.0; t < 40.0; t += DT) {
            next.loop();
        }
        assertTrue(next.sup.gate.phaseKnown());
    }

    /** After Y the push waits as long, then runs. */
    @Test
    public void aDeadEncoderDoesNotPushAfterTheRetryIntoACoastingWheel() {
        SuperRig r = teleOp(0);
        shoot(r);
        r.sup.fire.gate.fault();
        reads(r, 0.0);
        ask(r, Goal.EJECT_INDEXER, false);
        assertFalse(r.sup.gate.faulted());
        double firstPushS = Double.NaN;
        for (int k = 0; k < 27.0 / DT && Double.isNaN(firstPushS); k++) {
            reads(r, 0.0);
            ask(r, Goal.COLLECT, false);
            if (r.out.indexer.rollerPower > 0.0) {
                firstPushS = k * DT;
            }
        }
        assertTrue("first push after " + firstPushS + " s", firstPushS >= 24.9 && firstPushS <= 26.0);
    }
}
