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

/** A slow loop leaves the gate's phase in doubt. A robot that drives itself has nobody to press Y. */
public class GateDoubtTest {
    private static final double DT = SuperRig.DT;
    private TuningSnapshot saved;
    private double wheel;

    @Before
    public void save() {
        saved = TuningSnapshot.take();
    }

    @After
    public void restore() {
        saved.restore();
        TuningShadow.bump();
        GateCrank.forgetLeftOpen();
    }

    /** The lane's roller turns as it is driven, or the jam watch would stop it. */
    private static void roll(SuperRig r, double dt) {
        r.in.indexer.rollerCountsPerS = r.out.indexer.rollerPower * r.sup.mech.indexer.freeCountsPerS;
        r.in.indexer.rollerCounts += r.in.indexer.rollerCountsPerS * dt;
    }

    private void loop(SuperRig r, double dt) {
        double cps = wheel * Shooter.MAIN_COUNTS_PER_RAD;
        r.in.shooter.wheelCounts += cps * dt;
        r.in.shooter.wheelCountsPerS = cps;
        roll(r, dt);
        r.req.clear();
        r.req.fireMode = FireMode.MANUAL;
        r.req.fireAsked = true;
        r.req.ask(Goal.SCORE, Requests.Source.DRIVER);
        r.state.fire.permit = true;
        r.loop(dt);
    }

    /** START with this many balls, the turret turned to the preset's angle, and the wheel at its speed. */
    private SuperRig rig(MatchInputs.Kind kind, int balls) {
        SuperRig r = new SuperRig();
        r.state.tuning = new TuningShadow();
        r.in.match.opModeKind = kind;
        r.req.initConfirm = true;
        r.req.countEntry = balls;
        r.loop();
        r.req.initConfirm = false;
        r.req.countEntry = Requests.NO_COUNT_ENTRY;
        r.in.match.phase = MatchInputs.Phase.RUNNING;
        r.in.match.started = true;
        long ahead = Math.round(-TurretZero.STOP_POS_RAD * TurretZero.COUNTS_PER_RAD);
        while (r.in.turret.rawCounts > ahead) {
            r.in.turret.rawCounts = Math.max(ahead, r.in.turret.rawCounts - 50);
            roll(r, DT);
            r.loop();
        }
        wheel = 0.0;
        return r;
    }

    /**
     * One ball through the gate. The beam is first read clear in a loop of {@code edgeLoopS}, and its debounce reports
     * the edge in one of {@code reportLoopS}. The wheel dips for it if {@code dips}.
     */
    private void shot(SuperRig r, double edgeLoopS, double reportLoopS, boolean dips) {
        r.in.indexer.s2Blocked = true;
        for (int k = 0; k < 300 && !r.sup.fire.feeding(); k++) {
            wheel = 1.01 * r.sup.mech.shooter.targetRadPerS();
            loop(r, DT);
        }
        assertTrue("the lane feeds: " + r.s().fire + " " + r.s().gate, r.sup.fire.feeding());
        double atSpeed = wheel;
        double turnS = 1.0 / r.sup.gate.rateTurnsPerS;
        for (double t = DT; t < r.sup.gate.releasePhase * turnS; t += DT) {
            loop(r, DT);
        }
        r.in.indexer.s2Blocked = false;
        loop(r, edgeLoopS);
        loop(r, reportLoopS);
        for (int k = 1; k < 40; k++) {
            wheel = dips && k >= 3 && k < 8 ? 0.85 * atSpeed : atSpeed;
            loop(r, DT);
        }
    }

    /** A 20 ms loop with a single spike of 10 to 30 ms, and longer ones: the next ball is still fed, with no driver. */
    @Test
    public void aSelfDrivingRobotFeedsAgainAfterASlowLoop() {
        for (double[] slow : new double[][] {{DT, 0.03}, {DT, 0.04}, {DT, 0.05}, {0.03, DT}, {0.04, DT}, {0.05, DT},
                {0.11, DT}, {DT, 0.11}}) {
            GateCrank.forgetLeftOpen();
            SuperRig r = rig(MatchInputs.Kind.AUTO, 3);
            String which = slow[0] + "/" + slow[1] + " s";
            shot(r, slow[0], slow[1], true);
            assertFalse(which + ": stays faulted", r.sup.gate.faulted());
            shot(r, DT, DT, true);
            assertEquals(which, 1, r.s().heldCount);
        }
    }

    /**
     * The time from a slow loop to the next ball's turn, with a wheel that coasts down and a ball that reaches S2 only
     * after the lane has pushed it for 0.3 s.
     */
    private double nextShotAfter(double edgeLoopS) {
        GateCrank.forgetLeftOpen();
        SuperRig r = rig(MatchInputs.Kind.AUTO, 3);
        shot(r, edgeLoopS, DT, true);
        CoastingWheel coast = null;
        double pushedS = 0.0;
        for (double t = 40 * DT; t < 60.0; t += DT) {
            if (r.out.shooter.wheelPower > 0.0) {
                coast = null;
                wheel = 1.01 * r.sup.mech.shooter.targetRadPerS();
            } else {
                coast = coast == null ? new CoastingWheel(wheel) : coast;
                coast.step(DT);
                wheel = coast.mainRadPerS();
            }
            pushedS += r.out.indexer.rollerPower > 0.0 ? DT : 0.0;
            r.in.indexer.s2Blocked = pushedS >= 0.3 - 1e-9;
            loop(r, DT);
            if (r.sup.fire.feeding()) {
                return t;
            }
        }
        return Double.POSITIVE_INFINITY;
    }

    /** A 10 to 30 ms spike costs no wait for the wheel to stop: the finger in doubt still holds a ball. */
    @Test
    public void aSpikeCostsNoCoastDown() {
        for (double edgeLoopS : new double[] {0.03, 0.04, 0.05, 0.06, 0.11}) {
            double s = nextShotAfter(edgeLoopS);
            assertTrue(edgeLoopS + " s loop: next shot after " + s + " s", edgeLoopS > 0.1 || s < 2.0);
        }
    }

    /** The finger in doubt takes no push while the wheel still turns. */
    @Test
    public void theRetryPushesNoBallIntoACoastingWheel() {
        SuperRig r = rig(MatchInputs.Kind.AUTO, 3);
        shot(r, 0.11, DT, true);
        for (int k = 0; k < 100; k++) {
            loop(r, DT);
            assertTrue(r.out.indexer.rollerPower <= 0.0);
            assertEquals(0.0, r.out.shooter.wheelPower, 0.0);
        }
    }

    /** Twice by itself, then it stays faulted and says so. */
    @Test
    public void theThirdDoubtStaysFaulted() {
        SuperRig r = rig(MatchInputs.Kind.AUTO, 4);
        for (int n = 0; n < 3; n++) {
            shot(r, 0.11, DT, true);
        }
        for (int k = 0; k < 100; k++) {
            loop(r, DT);
            assertTrue(r.sup.gate.faulted());
        }
        DsScreen screen = new DsScreen(r.state.tuning);
        screen.in().init = false;
        screen.in().sup = r.s();
        screen.update(0.0);
        assertTrue(screen.text().toString(), screen.text().toString().contains("2 automatic retries used"));
    }

    /** A ball that left the beam and gave the wheel no dip may sit between them: no retry. */
    @Test
    public void noRetryWithABallUnaccountedFor() {
        SuperRig r = rig(MatchInputs.Kind.AUTO, 3);
        shot(r, 0.11, DT, false);
        assertTrue(r.sup.gate.faulted());
    }

    /** A stuck gate has no retry of this kind: it ends faulted. */
    @Test
    public void aStuckGateStaysFaulted() {
        SuperRig r = rig(MatchInputs.Kind.AUTO, 3);
        r.in.indexer.s2Blocked = true;
        for (int k = 0; k < 400; k++) {
            wheel = 1.01 * r.sup.mech.shooter.targetRadPerS();
            loop(r, DT);
        }
        assertTrue(r.sup.gate.faulted());
        r.in.indexer.s2Blocked = false;
        for (int k = 0; k < 200; k++) {
            loop(r, DT);
            assertTrue(r.sup.gate.faulted());
        }
    }

    /** A driver who is there still presses Y. */
    @Test
    public void aDriversTeleOpKeepsTheFaultForY() {
        SuperRig r = rig(MatchInputs.Kind.TELEOP, 3);
        shot(r, 0.11, DT, true);
        assertTrue(r.sup.gate.faulted());
    }

    /** The debounce reports the edge a loop late: the slow loop that first read the beam clear still counts. */
    @Test
    public void anEdgeFirstReadInASlowLoopIsInDoubt() {
        SuperRig r = rig(MatchInputs.Kind.TELEOP, 3);
        shot(r, 0.11, DT, true);
        assertFalse(r.sup.gate.closed());
    }
}
