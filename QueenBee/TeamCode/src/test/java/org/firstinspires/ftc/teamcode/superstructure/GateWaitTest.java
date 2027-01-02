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
