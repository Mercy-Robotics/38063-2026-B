package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.junit.Before;
import org.junit.Test;

/** Runs on a small servo model with an analog feedback. */
public class ShovelMachineTest {
    private static final double DT = 0.02;
    private static final double V_STOW = 0.5;

    private Shovel shovel;
    private ShovelMachine m;
    private ShovelMachine.In in;
    private final ShovelInputs sin = new ShovelInputs();
    private final ShovelOutputs sout = new ShovelOutputs();
    /** The model's servo angle from the STOW contact (deg). */
    private double servoDeg;
    private double t;
    private boolean feedbackDead;
    private double vInsert = 2.5;
    private double servoDegPerS = 300.0;
    private double noiseV;
    private Random noise = new Random(1);
    /** The STOW pads (deg): the bail stops on them. */
    private double padDeg = -1e9;

    @Before
    public void setUp() {
        shovel = new Shovel();
        shovel.fbVAtStow = V_STOW;
        shovel.fbVAtInsert = vInsert;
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
        sin.feedbackV[0] = feedbackDead ? Double.NaN : V_STOW + servoDeg / ins * (vInsert - V_STOW)
                + noiseV * noise.nextGaussian();
        shovel.read(sin, DT);
        m.update(in);
        sout.safe();
        shovel.apply(sout);
        if (sout.commanded && sout.pwmEnabled) {
            double want = (sout.positionCmd - shovel.stowServoPos) * shovel.servoDegPerUnit / shovel.servoSign;
            double d = want - servoDeg;
            double max = servoDegPerS * DT;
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
    public void aLongInitDoesNotUseUpTheStowTime() {
        in.started = false;
        for (int k = 0; k < 300; k++) {
            step();
        }
        in.started = true;
        seatStow();
        assertFalse(m.faulted());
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

    /** The Axon's 3.3 V over 355 deg with 10 mV of noise, so 1.1 deg a reading. */
    private void noisy(long seed) {
        vInsert = V_STOW + 3.3 / 355.0 * 150.0;
        noiseV = 0.010;
        setUp();
        noise = new Random(seed);
    }

    private void toGateAndBack() {
        in.held = 4;
        runUntil(SuperState.Shovel.GATE, 1.5);
        in.held = 0;
        runUntil(SuperState.Shovel.STOW, 0.1);
    }

    @Test
    public void aNoisyFeedbackStillSeats() {
        for (long seed = 0; seed < 200; seed++) {
            noisy(seed);
            seatStow();
            toGateAndBack();
            for (int k = 0; k < 150; k++) {
                step();
                assertFalse("seed " + seed, m.faulted());
            }
            assertTrue("seed " + seed, m.stowSeated());
            assertEquals("seed " + seed, Shovel.STOW_HOLD_SHORT_DEG, shovel.commandServoDeg(), 2.0);
        }
    }

    /** Seated at STOW, or settled at GATE, with the noise of one seed. */
    private ShovelPose restAt(ShovelPose p, long seed) {
        noisy(seed);
        seatStow();
        if (p == ShovelPose.GATE) {
            in.held = 4;
            runUntil(SuperState.Shovel.GATE, 1.5);
        }
        for (int k = 0; k < 25; k++) {
            step();
        }
        assertEquals("seed " + seed, p, m.pose());
        return p;
    }

    /** The guards that read the pose, with the lift and the turret asked to move at a raised lift. */
    private void assertGuards(String what, boolean mayMove) {
        ClearanceClamp c = new ClearanceClamp();
        double hood = Math.toRadians(60.0);
        assertEquals(what, mayMove ? 0.12 : 0.10, c.clampLift(0.12, 0.10, 0.0, hood, m.pose(), m.pose()), 1e-9);
        assertEquals(what, mayMove ? 0.2 : 0.0, c.clampTurret(0.2, 0.0, 0.10, Double.NaN, hood, m.pose()), 1e-9);
        Interlocks.Facts f = new Interlocks.Facts();
        f.zeroValid = true;
        f.shovelPose = m.pose();
        assertEquals(what, mayMove ? Refusal.NONE : Refusal.LIFT_SHOVEL_OUT, new Interlocks().liftMove(f));
        assertEquals(what, m.pose() == ShovelPose.STOW ? Refusal.NONE : Refusal.SHOVEL_MOUTH_CLOSED,
                new Interlocks().collect(f, 4));
        assertEquals(what, mayMove, m.clearForShots());
    }

    @Test
    public void aNoisyShovelAtRestKeepsItsPose() {
        for (ShovelPose p : new ShovelPose[] {ShovelPose.STOW, ShovelPose.GATE}) {
            for (long seed = 0; seed < 200; seed++) {
                restAt(p, seed);
                for (int k = 0; k < 500; k++) {
                    step();
                    assertEquals(p + " seed " + seed + " loop " + k, p, m.pose());
                }
                assertGuards(p + " seed " + seed, true);
            }
        }
    }

    /** 10 deg is seen in 3 loops (60 ms), 6 deg by the average within 0.2 s. */
    @Test
    public void aBailPushedOffStowIsSeen() {
        for (double deg : new double[] {10.0, 6.0}) {
            for (long seed = 0; seed < 200; seed++) {
                restAt(ShovelPose.STOW, seed);
                servoDegPerS = 0.0;
                servoDeg = shovel.servoDegFor(180.0 - deg - 1.2);
                int loops = 0;
                while (m.pose() == ShovelPose.STOW && loops < 50) {
                    step();
                    loops++;
                }
                assertTrue(deg + " deg, seed " + seed + ": " + loops + " loops", loops <= (deg > 8.0 ? 3 : 10));
                servoDegPerS = 300.0;
            }
        }
    }

    /**
     * The bail is thrown down from GATE as hard as the slip hub allows, 35000 deg/s2 up to the servo's 800 deg/s alpha,
     * starting anywhere in a loop: the guards see it within 40 ms, or 60 ms when noise
     * hides it once.
     */
    @Test
    public void aFullSpeedSwingLeavesGateInTime() {
        int late = 0;
        for (long seed = 0; seed < 200; seed++) {
            restAt(ShovelPose.GATE, seed);
            servoDegPerS = 0.0;
            double rampS = 800.0 / 35000.0;
            double movingS = DT * (seed % 20) / 20.0;
            do {
                double upS = Math.min(movingS, rampS);
                double downDeg = 0.5 * 35000.0 * upS * upS + 800.0 * (movingS - upS);
                servoDeg = shovel.servoDegFor(Math.max(0.0, 29.0 - downDeg));
                step();
                movingS += DT;
            } while (m.pose() == ShovelPose.GATE && movingS < 1.0);
            assertTrue("seed " + seed + ": " + (movingS - DT), movingS - DT < 0.060);
            late += movingS - DT > 0.040 ? 1 : 0;
            assertGuards("seed " + seed, false);
            servoDegPerS = 300.0;
        }
        assertTrue("over 40 ms: " + late + " of 200", late <= 10);
    }

    /** A swing out of STOW never reads GATE on its way past. */
    @Test
    public void aSwingPastGateIsNotGate() {
        for (long seed = 0; seed < 200; seed++) {
            noisy(seed);
            seatStow();
            servoDegPerS = 400.0;
            in.pullAsked = true;
            runUntil(SuperState.Shovel.SWEEP_OUT, 0.5);
            int loops = 0;
            while (m.state() == SuperState.Shovel.SWEEP_OUT) {
                step();
                assertNotEquals("seed " + seed, ShovelPose.GATE, m.pose());
                assertFalse("seed " + seed + " still STOW", m.pose() == ShovelPose.STOW && ++loops > 3);
            }
            in.pullAsked = false;
            servoDegPerS = 300.0;
        }
    }

    @Test
    public void aStuckOrCreepingShovelIsFoundThroughTheNoise() {
        for (double speed : new double[] {0.0, 10.0}) {
            for (long seed = 0; seed < 50; seed++) {
                noisy(seed);
                seatStow();
                toGateAndBack();
                servoDegPerS = speed;
                for (int k = 0; k < (speed == 0.0 ? 75 : 102); k++) {
                    step();
                }
                assertFalse("seated at " + servoDeg, m.stowSeated());
                assertTrue("speed " + speed + " seed " + seed, m.faulted());
                servoDegPerS = 300.0;
            }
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
        in.held = 4;
        in.ballsAboard = true;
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
        in.held = 4;
        in.ballsAboard = true;
        runUntil(SuperState.Shovel.GATE, 3.0);
        step();
        double cmd = shovel.commandServoDeg();
        in.stopped = true;
        in.held = 0;
        in.ballsAboard = false;
        in.collectAsked = true;
        step();
        assertEquals(SuperState.Shovel.GATE, m.state());
        assertEquals(cmd, shovel.commandServoDeg(), 0.0);
        assertEquals(Shovel.Drive.HOLD_POSITION, shovel.drive());
    }

    @Test
    public void fourHeldGoesToGateAndHoldsIt() {
        seatStow();
        in.held = 4;
        in.ballsAboard = true;
        runUntil(SuperState.Shovel.GATE, 3.0);
        assertEquals(ShovelPose.GATE, m.pose());
        assertEquals(m.gateAlphaRad, shovel.alphaRad(), m.arriveBandRad);
        step();
        assertEquals("GATE is held, never limp", Shovel.Drive.HOLD_POSITION, shovel.drive());
        assertTrue(m.clearForShots());
        assertFalse("GATE is never docked", m.docked());
        in.held = 0;
        in.ballsAboard = false;
        in.collectAsked = true;
        step();
        assertEquals(SuperState.Shovel.STOW, m.state());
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
        runUntil(SuperState.Shovel.GATE, 3.0);
        assertFalse(m.faulted());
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
        in.held = 4;
        in.ballsAboard = true;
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
            sin.feedbackV[0] = V_STOW + servoDeg / shovel.insertServoDeg() * (vInsert - V_STOW);
            shovel.read(sin, DT);
            m.update(in);
            shovel.apply(sout);
        }
        assertTrue(m.faulted());
    }
}
