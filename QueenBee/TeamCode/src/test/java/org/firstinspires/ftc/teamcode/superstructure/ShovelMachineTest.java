package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.junit.Before;
import org.junit.Test;

/** Runs on a small servo model with an analog feedback. */
public class ShovelMachineTest {
    private static final double DT = 0.02;
    private static final double SERVO_DEG_PER_S = 300.0;
    private static final double V_STOW = 0.5;
    private static final double V_INSERT = 2.5;

    private Shovel shovel;
    private ShovelMachine m;
    private ShovelMachine.In in;
    private final ShovelInputs sin = new ShovelInputs();
    private final ShovelOutputs sout = new ShovelOutputs();
    /** The model's servo angle from the STOW contact (deg). */
    private double servoDeg;
    private double t;
    private boolean feedbackDead;
    /** The servo takes its last 4 degrees to STOW slowly. */
    private boolean creeps;
    /** The STOW pads (deg): the bail stops on them. */
    private double padDeg = -1e9;

    @Before
    public void setUp() {
        shovel = new Shovel();
        shovel.fbVAtStow = V_STOW;
        shovel.fbVAtInsert = V_INSERT;
        shovel.stowServoPos = 0.93; // a measured robot: the placeholder is never powered
        m = new ShovelMachine(shovel);
        m.benchPassed = true;
        m.matchLock = false;
        in = new ShovelMachine.In();
        in.started = true;
        in.liftDown = true;
        in.atFlowerTarget = true;
        in.beyondDockM = m.deployStandoffM + m.frontSensorTolM + 0.05;
        in.sweepClear = true;
        in.pocketsKnownEmpty = true;
        in.lateralOffsetM = 0.0;
        in.yawErrRad = 0.0;
        sin.connected = true;
        m.reset(0.0);
        servoDeg = 0.0;
        t = 0.0;
    }

    private void step() {
        t += DT;
        in.tS = t;
        double ins = shovel.insertServoDeg();
        sin.feedbackV[0] = feedbackDead ? Double.NaN : V_STOW + servoDeg / ins * (V_INSERT - V_STOW);
        shovel.read(sin, DT);
        m.update(in);
        sout.safe();
        shovel.apply(sout);
        if (sout.commanded && sout.pwmEnabled) {
            double want = (sout.positionCmd - shovel.stowServoPos) * shovel.servoDegPerUnit / shovel.servoSign;
            double d = want - servoDeg;
            double max = (creeps && servoDeg < 4.0 ? 25.0 : SERVO_DEG_PER_S) * DT;
            servoDeg = Math.max(padDeg, servoDeg + (Math.abs(d) <= max ? d : Math.signum(d) * max));
        }
    }

    private void runUntil(SuperState.Shovel s, double maxS) {
        double end = t + maxS;
        while (m.state() != s && t < end) {
            step();
        }
        assertEquals(s, m.state());
    }

    private void seatStow() {
        runUntil(SuperState.Shovel.STOW, 0.1);
        for (int k = 0; k < 50 && !m.stowSeated(); k++) {
            step();
        }
        assertTrue(m.stowSeated());
    }

    @Test
    public void initMovesNothing() {
        in.started = false;
        for (int k = 0; k < 20; k++) {
            step();
            assertEquals(Shovel.Drive.NONE, shovel.drive());
        }
    }

    @Test
    public void stowHoldsShortOfTheContactAndNeverPushes() {
        for (double pad : new double[] {2.0, 0.0}) {
            setUp();
            padDeg = pad;
            servoDeg = pad;
            seatStow();
            for (int k = 0; k < 500; k++) {
                step();
                assertEquals(Shovel.Drive.HOLD_POSITION, shovel.drive());
                assertTrue(sout.pwmEnabled);
                assertEquals(pad + Shovel.STOW_HOLD_SHORT_DEG, shovel.commandServoDeg(), 0.01);
            }
            assertEquals(SuperState.Shovel.STOW, m.state());
            assertEquals(ShovelPose.STOW, m.pose());
            assertTrue(m.clearForShots());
            assertFalse(m.docked());
        }
    }

    @Test
    public void lostFeedbackKeepsTheMeasuredHold() {
        seatStow();
        step();
        double cmd = shovel.commandServoDeg();
        feedbackDead = true;
        for (int k = 0; k < 50; k++) {
            step();
        }
        assertEquals(Shovel.Drive.HOLD_POSITION, shovel.drive());
        assertEquals(cmd, shovel.commandServoDeg(), 0.0);
        assertEquals(SuperState.Shovel.STOW, m.state());
    }

    @Test
    public void theStowPlaceholderIsNeverPowered() {
        shovel.stowServoPos = HealthReport.PLACEHOLDER_SHOVEL_STOW_SERVO_POS;
        in.pullAsked = true;
        step();
        assertEquals(Refusal.SHOVEL_FAULT, m.refusal());
        in.pullAsked = false;
        in.held = 4;
        in.ballsAboard = true;
        for (int k = 0; k < 100; k++) {
            in.stopped = k > 50;
            step();
            assertFalse(sout.commanded);
            assertFalse(sout.pwmEnabled);
        }
    }

    @Test
    public void stopFreezesAMoveAndReleaseFinishesIt() {
        seatStow();
        in.opponentNectarAtMouth = true;
        for (int k = 0; k < 5; k++) {
            step();
        }
        assertEquals(SuperState.Shovel.TO_GATE, m.state());
        double at = servoDeg;
        in.stopped = true;
        for (int k = 0; k < 100; k++) {
            step();
        }
        assertEquals(at, servoDeg, 0.5);
        assertEquals(SuperState.Shovel.TO_GATE, m.state());
        assertEquals(Shovel.Drive.HOLD_POSITION, shovel.drive());
        in.stopped = false;
        runUntil(SuperState.Shovel.GATE, 3.0);
    }

    @Test
    public void aBlockedMoveNeverFaultsAndStillFaultsOnceItMayMove() {
        servoDeg = shovel.servoDegFor(4.0);
        in.blocked = true;
        for (int k = 0; k < 500; k++) {
            step();
            servoDeg = shovel.servoDegFor(4.0); // the guard sends nothing: the bail stays
            assertEquals(SuperState.Shovel.STOW, m.state());
        }
        in.blocked = false;
        for (int k = 0; k < 200 && !m.faulted(); k++) {
            step();
            servoDeg = shovel.servoDegFor(4.0); // a servo that does not turn
        }
        assertTrue(m.faulted());
    }

    @Test
    public void stopCancelsAPullAndKeepsASettledShovelAsItIs() {
        seatStow();
        step();
        Shovel.Drive seated = shovel.drive();
        in.stopped = true;
        in.pullAsked = true;
        step();
        assertEquals(SuperState.Shovel.STOW, m.state());
        assertEquals(seated, shovel.drive());
        in.stopped = false;
        in.pullAsked = false;
        in.opponentNectarAtMouth = true;
        runUntil(SuperState.Shovel.GATE, 3.0);
        step();
        double cmd = shovel.commandServoDeg();
        in.stopped = true;
        in.opponentNectarAtMouth = false;
        in.collectAsked = true;
        step();
        assertEquals(SuperState.Shovel.GATE, m.state());
        assertEquals(cmd, shovel.commandServoDeg(), 0.0);
        assertEquals(Shovel.Drive.HOLD_POSITION, shovel.drive());
    }

    @Test
    public void anOpponentNectarAtTheMouthGoesToGateAndHoldsIt() {
        seatStow();
        in.opponentNectarAtMouth = true;
        runUntil(SuperState.Shovel.GATE, 3.0);
        assertEquals(ShovelPose.GATE, m.pose());
        assertEquals(m.gateAlphaRad, shovel.alphaRad(), m.arriveBandRad);
        step();
        assertEquals("GATE is held, never limp", Shovel.Drive.HOLD_POSITION, shovel.drive());
        assertTrue(m.clearForShots());
        assertFalse("GATE is never docked", m.docked());
        in.opponentNectarAtMouth = false;
        in.collectAsked = true;
        step();
        assertEquals(SuperState.Shovel.STOW, m.state());
    }

    @Test
    public void theStowReferenceLeavesOutTheEndOfTheSwing() {
        servoDeg = 3.9;
        creeps = true;
        in.collectAsked = true;
        seatStow();
        creeps = false;
        servoDeg = shovel.insertServoDeg();
        sin.feedbackV[0] = V_INSERT;
        shovel.read(sin, DT);
        assertEquals("2 degrees off and the next swing-out never arrives", 0.0, Math.toDegrees(shovel.alphaRad()), 0.5);
    }

    @Test
    public void theFirstBallMayComeLate() {
        seatStow();
        in.pullAsked = true;
        in.intakeForward = true;
        runUntil(SuperState.Shovel.DOCK, 3.0);
        in.docked = true;
        runUntil(SuperState.Shovel.DRAIN, 2.0);
        for (double end = t + 1.5; t < end;) {
            step();
            assertEquals(SuperState.Shovel.DRAIN, m.state());
        }
        runUntil(SuperState.Shovel.HOLD, 1.0);
    }

    @Test
    public void aFullPullRunsEveryDeployState() {
        seatStow();
        in.pullAsked = true;
        step();
        assertEquals(SuperState.Shovel.SWEEP_OUT, m.state());
        assertFalse(m.clearForShots());
        runUntil(SuperState.Shovel.DOCK, 3.0);
        step();
        assertTrue(m.wantsDock());
        assertTrue(m.docked());
        in.docked = true;
        runUntil(SuperState.Shovel.SEAT, 0.5);
        runUntil(SuperState.Shovel.DRAIN, 2.0);
        assertFalse(Double.isNaN(shovel.insertReferenceServoDeg()));
        assertEquals(m.storedDrainRad(), m.drainAlphaRad(), 1e-12);
        in.intakeForward = true;
        step();
        assertEquals(ShovelPose.DRAIN, m.targetPose());
        double cmdDeg = shovel.commandServoDeg();
        assertEquals(shovel.insertReferenceServoDeg() - Math.toDegrees(m.drainAlphaRad()) / shovel.shaftPerServo,
                cmdDeg, 1e-9);
        // a stack of balls rolls in, then stops
        for (int k = 0; k < 10; k++) {
            in.ballAtRoller = true;
            step();
            in.ballAtRoller = false;
            step();
        }
        runUntil(SuperState.Shovel.HOLD, 2.0);
        runUntil(SuperState.Shovel.BACK_OFF, 2.0);
        step();
        assertTrue(m.wantsBackOff());
        in.docked = false;
        in.held = 3;
        in.ballsAboard = true;
        step();
        assertEquals(SuperState.Shovel.SWEEP_IN, m.state());
        runUntil(SuperState.Shovel.STOW, 3.0);
        assertFalse(m.faulted());
    }

    private void swingOutReady() {
        seatStow();
        in.held = 4;
        in.ballsAboard = true;
        in.atFlowerTarget = false;
        in.readyAsked = true;
        in.shotsAsked = true;
        in.beyondDockM = 0.3;
        runUntil(SuperState.Shovel.SWEEP_OUT, 0.1);
        assertFalse("no shot during the swing", m.clearForShots());
        for (int k = 0; k < 50 && !m.shotsWithShovelOut(); k++) {
            step();
        }
        assertTrue(m.clearForShots());
    }

    @Test
    public void readySwingsOutOnlyNearAFlower() {
        seatStow();
        in.readyAsked = true;
        in.beyondDockM = 1.0;
        step();
        assertEquals(SuperState.Shovel.STOW, m.state());
        in.beyondDockM = 0.1;
        step();
        assertEquals(SuperState.Shovel.STOW, m.state());
    }

    @Test
    public void readyPullsWithoutAnotherSwing() {
        swingOutReady();
        in.beyondDockM = 0.19; // inside the standoff, as the shots need
        step();
        assertTrue(m.clearForShots());
        in.held = 0;
        in.ballsAboard = false;
        in.readyAsked = false;
        in.shotsAsked = false;
        in.pullAsked = true;
        in.atFlowerTarget = true;
        step();
        assertEquals(SuperState.Shovel.DOCK, m.state());
        assertFalse(m.clearForShots());
    }

    @Test
    public void readyCancelledBesideTheFlowerBacksOffBeforeItSwingsUp() {
        swingOutReady();
        in.readyAsked = false;
        in.shotsAsked = false;
        in.beyondDockM = 0.15;
        step();
        assertEquals(SuperState.Shovel.BACK_OFF, m.state());
        in.beyondDockM = 0.2;
        step();
        assertEquals(SuperState.Shovel.SWEEP_IN, m.state());
    }

    @Test
    public void gateIsNeverTheTargetWhileDocked() {
        seatStow();
        in.pullAsked = true;
        in.intakeForward = true;
        boolean sawBackOff = false;
        for (int k = 0; k < 2000; k++) {
            SuperState.Shovel st = m.state();
            in.docked = st == SuperState.Shovel.DOCK || st == SuperState.Shovel.SEAT || st == SuperState.Shovel.DRAIN
                    || st == SuperState.Shovel.HOLD;
            step();
            sawBackOff |= m.state() == SuperState.Shovel.BACK_OFF;
            if (m.docked()) {
                assertNotEquals(ShovelPose.GATE, m.targetPose());
                assertFalse(m.clearForShots());
            }
            if (sawBackOff && m.state() == SuperState.Shovel.STOW) {
                break;
            }
        }
        assertTrue(sawBackOff);
        assertEquals(SuperState.Shovel.STOW, m.state());
    }

    @Test
    public void pullRefusalsAreNamedInOrder() {
        seatStow();
        in.disabled = true;
        assertEquals(Refusal.PIT_DISABLED, m.pullRefusal(in));
        in.disabled = false;
        m.pullEnabled = false;
        assertEquals(Refusal.FLOWER_PULL_OFF, m.pullRefusal(in));
        m.pullEnabled = true;
        m.matchLock = true;
        m.benchPassed = false;
        assertEquals("PULL_BENCH_PASSED under MATCH_LOCK", Refusal.FLOWER_BENCH_NOT_PASSED, m.pullRefusal(in));
        m.matchLock = false;
        assertEquals("off the match build the bench flag is not needed", Refusal.NONE, m.pullRefusal(in));
        in.forcedPark = true;
        assertEquals(Refusal.SHOVEL_FORCED_PARK, m.pullRefusal(in));
        in.forcedPark = false;
        in.atFlowerTarget = false;
        assertEquals(Refusal.FLOWER_NOT_TARGET, m.pullRefusal(in));
        in.atFlowerTarget = true;
        in.held = 1;
        assertEquals(Refusal.FLOWER_NOT_EMPTY, m.pullRefusal(in));
        in.held = 0;
        in.flowerNectarSeen = true;
        assertEquals(Refusal.FLOWER_NECTAR_SEEN, m.pullRefusal(in));
        in.flowerNectarSeen = false;
        in.opponentNectarOnColumn = true;
        assertEquals(Refusal.FLOWER_OPPONENT_NECTAR, m.pullRefusal(in));
        in.opponentNectarOnColumn = false;
        in.s2Fault = true;
        assertEquals(Refusal.S2_FAULT, m.pullRefusal(in));
        in.s2Fault = false;
        in.liftDown = false;
        assertEquals(Refusal.LIFT_NOT_DOWN, m.pullRefusal(in));
        in.liftDown = true;
        in.beyondDockM = 0.0;
        assertEquals(Refusal.SHOVEL_DEPLOY_STANDOFF, m.pullRefusal(in));
        in.beyondDockM = Double.NaN;
        assertEquals("no standoff reading fails closed", Refusal.SHOVEL_DEPLOY_STANDOFF, m.pullRefusal(in));
        in.beyondDockM = 1.0;
        in.pocketBall = true;
        assertEquals(Refusal.SHOVEL_POCKET, m.pullRefusal(in));
    }

    @Test
    public void thePocketInterlockStopsTheSeat() {
        seatStow();
        in.pullAsked = true;
        runUntil(SuperState.Shovel.DOCK, 3.0);
        in.docked = true;
        in.pocketsKnownEmpty = false;
        for (int k = 0; k < 20; k++) {
            step();
            assertEquals(SuperState.Shovel.DOCK, m.state());
            assertEquals(Refusal.SHOVEL_POCKET, m.refusal());
        }
    }

    @Test
    public void aMisalignedDockIsRefused() {
        seatStow();
        in.pullAsked = true;
        runUntil(SuperState.Shovel.DOCK, 3.0);
        in.docked = true;
        in.yawErrRad = 2.0 * m.dockYawTolRad;
        step();
        assertEquals(Refusal.SHOVEL_DOCK_GATE, m.refusal());
        assertEquals(SuperState.Shovel.DOCK, m.state());
    }

    @Test
    public void theStagedDrainStepsToTheCapThenToTheCeiling() {
        double a = m.storedDrainRad();
        a = m.nextStage(a);
        assertEquals(m.drainCap(), a, 1e-12);
        double prev = a;
        for (int k = 0; k < 10; k++) {
            a = m.nextStage(a);
            assertTrue(a <= ShovelMachine.STAGE_MAX_RAD + 1e-12);
            assertTrue(a >= prev);
            prev = a;
        }
        assertEquals(ShovelMachine.STAGE_MAX_RAD, a, 1e-12);
    }

    @Test
    public void aDrainThatGetsNothingStopsAtTheCeilingAndBacksOff() {
        seatStow();
        in.pullAsked = true;
        runUntil(SuperState.Shovel.DOCK, 3.0);
        in.docked = true;
        runUntil(SuperState.Shovel.DRAIN, 2.0);
        in.intakeForward = true;
        double max = 0.0;
        while (m.state() == SuperState.Shovel.DRAIN && t < 30.0) {
            step();
            max = Math.max(max, m.drainAlphaRad());
        }
        assertTrue(max <= ShovelMachine.STAGE_MAX_RAD + 1e-12);
        assertEquals(SuperState.Shovel.HOLD, m.state());
    }

    @Test
    public void theRollerComesFirst() {
        seatStow();
        in.pullAsked = true;
        runUntil(SuperState.Shovel.DOCK, 3.0);
        in.docked = true;
        runUntil(SuperState.Shovel.DRAIN, 2.0);
        in.intakeForward = false;
        step();
        assertEquals(Refusal.SHOVEL_ROLLER_OFF, m.refusal());
        assertEquals(Shovel.Drive.LIMP, shovel.drive());
    }

    @Test
    public void storedDrainIsClampedToTheActiveSet() {
        m.drainRad = Math.toRadians(20.0);
        assertEquals(m.drainHighRad, m.storedDrainRad(), 1e-12);
        m.drainRad = Math.toRadians(1.0);
        assertEquals(m.drainLowRad, m.storedDrainRad(), 1e-12);
        m.ridingSet = true;
        m.ridingDrainRad = Math.toRadians(20.0);
        assertEquals(m.ridingDrainHighRad, m.storedDrainRad(), 1e-12);
        assertEquals(m.ridingDrainCapRad, m.drainCap(), 0.0);
    }

    @Test
    public void aDockThatNeverComesTimesOut() {
        seatStow();
        in.pullAsked = true;
        runUntil(SuperState.Shovel.DOCK, 3.0);
        boolean timedOut = false;
        double end = t + m.flowerTimeoutS + 1.0;
        while (t < end && !timedOut) {
            step();
            timedOut = m.refusal() == Refusal.DOCK_TIMEOUT;
        }
        assertTrue(timedOut);
        assertEquals(SuperState.Shovel.HOLD, m.state());
    }

    @Test
    public void aBackOffThatNeverClearsFaults() {
        seatStow();
        in.pullAsked = true;
        runUntil(SuperState.Shovel.DOCK, 3.0);
        in.docked = true;
        in.pullAsked = false;
        runUntil(SuperState.Shovel.BACK_OFF, 3.0);
        runUntil(SuperState.Shovel.FAULT, m.flowerTimeoutS + 1.0);
        assertTrue(m.faulted());
        step();
        assertEquals(Shovel.Drive.LIMP, shovel.drive());
        assertEquals(Refusal.SHOVEL_FAULT, m.pullRefusal(in));
    }

    @Test
    public void cancellingBeforeTheSeatGoesBackTheWayItCame() {
        seatStow();
        in.pullAsked = true;
        step();
        step();
        in.pullAsked = false;
        step();
        assertEquals(SuperState.Shovel.SWEEP_IN, m.state());
        runUntil(SuperState.Shovel.STOW, 3.0);
    }

    @Test
    public void lostFeedbackOutOfStowFaults() {
        seatStow();
        in.pullAsked = true;
        step();
        assertEquals(SuperState.Shovel.SWEEP_OUT, m.state());
        feedbackDead = true;
        step();
        assertEquals(SuperState.Shovel.FAULT, m.state());
        assertEquals(Shovel.Drive.LIMP, shovel.drive());
    }

    @Test
    public void withoutFeedbackStowAndGateRunByTimeAndPullsAreRefused() {
        feedbackDead = true;
        step();
        double end = t + m.moveTimeoutS + 0.1;
        while (t < end) {
            step();
        }
        assertTrue(m.stowSeated());
        assertEquals("no measured contact to hold", Shovel.Drive.LIMP, shovel.drive());
        in.pullAsked = true;
        step();
        assertEquals(Refusal.SHOVEL_FAULT, m.refusal());
        in.pullAsked = false;
        in.opponentNectarAtMouth = true;
        runUntil(SuperState.Shovel.GATE, m.moveTimeoutS + 0.5);
        assertEquals(ShovelPose.GATE, m.pose());
    }

    @Test
    public void thePitSwitchLimpsAndRefuses() {
        in.disabled = true;
        in.pullAsked = true;
        step();
        assertEquals(Shovel.Drive.LIMP, shovel.drive());
        assertEquals(Refusal.PIT_DISABLED, m.refusal());
        assertEquals(SuperState.Shovel.STOW, m.state());
    }

    @Test
    public void aSlippedHubAtTheStowReferenceFaults() {
        servoDeg = 30.0;
        shovel.fbVAtStow = V_STOW;
        // the model reads 30 deg off while the servo holds the STOW command
        double end = t + 3.0;
        while (t < end && !m.faulted()) {
            t += DT;
            in.tS = t;
            sin.feedbackV[0] = V_STOW + servoDeg / shovel.insertServoDeg() * (V_INSERT - V_STOW);
            shovel.read(sin, DT);
            m.update(in);
            shovel.apply(sout);
        }
        assertTrue(m.faulted());
    }

    /** A start with the shovel down (AUTO ended in a pull): the servo needs a moment before it moves. */
    @Test
    public void aStartWithTheShovelDownStowsIt() {
        servoDeg = shovel.insertServoDeg();
        for (int k = 0; k < 15; k++) {
            double was = servoDeg;
            step();
            servoDeg = was; // not moving yet
        }
        assertFalse(m.faulted());
        for (int k = 0; k < 75; k++) {
            step();
        }
        assertFalse(m.faulted());
        assertEquals(ShovelPose.STOW, m.pose());
    }

    /** The pull's task ended before the back-off: the shovel swings in once the robot has room, with no fault. */
    @Test
    public void theBackOffEndsAfterTheDockDriveIsOver() {
        seatStow();
        in.pullAsked = true;
        runUntil(SuperState.Shovel.DOCK, 2.0);
        in.pullAsked = false;
        runUntil(SuperState.Shovel.BACK_OFF, 2.0);
        in.atFlowerTarget = false;
        in.beyondDockM = 0.0;
        for (int k = 0; k < 10; k++) {
            step();
        }
        assertEquals(SuperState.Shovel.BACK_OFF, m.state());
        in.beyondDockM = m.swingClearM;
        runUntil(SuperState.Shovel.STOW, 2.0);
        assertFalse(m.faulted());
    }
}
