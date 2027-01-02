package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningSnapshot;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.shot.FireMode;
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
