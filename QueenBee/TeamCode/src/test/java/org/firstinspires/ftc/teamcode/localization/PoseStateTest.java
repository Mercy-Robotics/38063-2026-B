package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.kinetic.KineticPoseEstimator;

import org.junit.Test;

import java.util.HashSet;
import java.util.Set;

/** The shared localization types: pose sigmas and copy, trust, reject codes, signals, and the seed. */
public class PoseStateTest {
    private static final double EPS = 1e-12;

    private static PoseState diag(double sx, double sy) {
        PoseState p = new PoseState();
        p.pXX = sx * sx;
        p.pYY = sy * sy;
        return p;
    }

    @Test
    public void positionSigmaIsTheLargerAxis() {
        assertEquals(0.03, diag(0.03, 0.01).positionSigmaM(), EPS);
        assertEquals(0.05, diag(0.02, 0.05).positionSigmaM(), EPS);
        PoseState p = new PoseState();
        p.pXX = 2e-4;
        p.pYY = 2e-4;
        p.pXY = 1e-4; // eigenvalues 3e-4 and 1e-4
        assertEquals(Math.sqrt(3e-4), p.positionSigmaM(), 1e-12);
        p.pHH = 4e-4;
        assertEquals(0.02, p.headingSigmaRad(), EPS);
    }

    @Test
    public void trustThresholds() {
        double locked = 0.050;
        double head = StrictMath.toRadians(1.5);
        double window = 5.0;
        double lost = 0.300;
        assertSame(Trust.LOCKED, Trust.classify(0.050, head, 5.0, false, locked, head, window, lost));
        assertSame(Trust.COASTING, Trust.classify(0.050, head, 5.01, false, locked, head, window, lost));
        assertSame(Trust.COASTING, Trust.classify(0.01, 0.0, Double.POSITIVE_INFINITY, false, locked, head, window, lost));
        assertSame(Trust.UNCERTAIN, Trust.classify(0.051, 0.0, 0.0, false, locked, head, window, lost));
        assertSame(Trust.UNCERTAIN, Trust.classify(0.01, head * 1.01, 0.0, false, locked, head, window, lost));
        assertSame(Trust.UNCERTAIN, Trust.classify(0.300, 0.0, 0.0, false, locked, head, window, lost));
        assertSame(Trust.LOST, Trust.classify(0.301, 0.0, 0.0, false, locked, head, window, lost));
        assertSame(Trust.LOST, Trust.classify(0.0, 0.0, 0.0, true, locked, head, window, lost));
        assertSame(Trust.LOST, Trust.classify(Double.NaN, 0.0, 0.0, false, locked, head, window, lost));
        assertSame(Trust.UNCERTAIN, Trust.classify(0.0, Double.NaN, 0.0, false, locked, head, window, lost));
        assertTrue(Trust.LOCKED.pathsAllowed());
        assertTrue(Trust.COASTING.pathsAllowed());
        assertFalse(Trust.UNCERTAIN.pathsAllowed());
        assertFalse(Trust.LOST.pathsAllowed());
        // PoseState.updateTrust uses its own covariance and the younger of the tag and anchor ages.
        PoseState p = diag(0.02, 0.02);
        p.pHH = 1e-6;
        p.updateTrust(false, locked, head, window, lost);
        assertSame(Trust.COASTING, p.trust);
        p.anchorAgeS = 1.0;
        p.updateTrust(false, locked, head, window, lost);
        assertSame(Trust.LOCKED, p.trust);
    }

    @Test
    public void startsLostAndResetRestoresDefaults() {
        PoseState p = new PoseState();
        assertSame(Trust.LOST, p.trust);
        assertTrue(Double.isInfinite(p.fixAgeS));
        assertSame(RejectReason.NONE, p.holdReason);
        p.xM = 1;
        p.wallFixAgeS[PoseState.FACE_REAR] = 0.2;
        p.setHold(true, RejectReason.SPIN_WATCHDOG);
        p.trust = Trust.LOCKED;
        p.setHold(false, RejectReason.SPIN_WATCHDOG);
        assertSame(RejectReason.NONE, p.holdReason);
        p.reset();
        assertSame(Trust.LOST, p.trust);
        assertEquals(0.0, p.xM, 0.0);
        assertTrue(Double.isInfinite(p.wallFixAgeS[PoseState.FACE_REAR]));
        assertFalse(p.driveHold);
        assertSame(PoseState.HeadingSource.PINPOINT, p.headingSource);
    }

    @Test
    public void rejectReasonCodesAreUnique() {
        Set<Integer> codes = new HashSet<>();
        for (RejectReason r : RejectReason.values()) {
            assertTrue("duplicate code " + r.code, codes.add(r.code));
        }
        assertEquals(0, RejectReason.NONE.code);
        // a demotion (position kept) and a hold are not refusals
        for (RejectReason r : RejectReason.values()) {
            assertFalse(r.kind == RejectReason.Kind.HOLD && r.isRefusal());
        }
        assertFalse(RejectReason.NONE.isRefusal());
        assertFalse(RejectReason.HEADING_JUMP.isRefusal());
        assertTrue(RejectReason.ODOM_JUMP.isRefusal());
    }

    @Test
    public void estimatorReasonsMatchThePinnedEstimator() {
        assertNull("ACCEPTED is not a rejection", RejectReason.fromEstimator(0));
        int count = 0;
        while (KineticPoseEstimator.reasonName(count + 1) != null) {
            count++;
            RejectReason r = RejectReason.fromEstimator(count);
            assertNotNull("no EST_ reason for estimator code " + count, r);
            assertSame(RejectReason.Kind.ESTIMATOR, r.kind);
            assertEquals(KineticPoseEstimator.reasonName(count), r.estimatorName);
            assertEquals(500 + count, r.code);
        }
        assertNull(RejectReason.fromEstimator(count + 1));
        int est = 0;
        for (RejectReason r : RejectReason.values()) {
            boolean estimator = r.kind == RejectReason.Kind.ESTIMATOR;
            est += estimator ? 1 : 0;
            assertEquals(estimator, r.estimatorName != null);
        }
        assertEquals(count, est);
    }

    @Test
    public void locSignalsClearPerLoopAndLatchTheHold() {
        LocSignals s = new LocSignals();
        s.odomAccepted = true;
        s.resetSeen = true;
        s.gyroState = GyroState.OK;
        s.raise(LocSignals.EVT_ODOM_RESET);
        assertTrue(s.raised(LocSignals.EVT_ODOM_RESET));
        s.latchHold(RejectReason.PINPOINT_LOST);
        assertTrue(s.raised(LocSignals.EVT_AUTO_HOLD));
        s.beginLoop();
        assertFalse(s.odomAccepted);
        assertFalse(s.resetSeen);
        assertEquals(0L, s.events);
        assertSame(GyroState.OK, s.gyroState); // state is kept
        assertTrue(s.hold); // the hold is latched
        s.latchHold(RejectReason.SPIN_WATCHDOG);
        assertSame("the first reason is kept", RejectReason.PINPOINT_LOST, s.holdReason);
        assertFalse("AUTO_HOLD only on the loop the hold starts", s.raised(LocSignals.EVT_AUTO_HOLD));
        s.reset();
        assertFalse(s.hold);
        assertSame(GyroState.WAITING_STILL, s.gyroState);
        // Every event bit has a distinct name.
        Set<String> names = new HashSet<>();
        for (int b = 0; b < LocSignals.EVENT_COUNT; b++) {
            assertNotNull(LocSignals.eventName(b));
            assertTrue(names.add(LocSignals.eventName(b)));
        }
        assertNull(LocSignals.eventName(LocSignals.EVENT_COUNT));
        assertTrue(LocSignals.EVENT_COUNT <= 64);
        assertTrue(GyroState.OK.allowsAuto());
        assertTrue(GyroState.NO_IMU_PODS_ONLY.allowsAuto());
        assertFalse(GyroState.REFUSED.allowsAuto());
    }

    @Test
    public void poseSeedSetBumpsTheSequence() {
        PoseSeed a = new PoseSeed();
        assertFalse(a.valid());
        long seq0 = a.seq;
        a.set(PoseSeed.Kind.START, 1.0, 2.0, 0.5, 0.003, 0.025, 0.02, 0.0, 123L);
        assertTrue(a.valid());
        assertEquals(seq0 + 1, a.seq);
        PoseSeed b = new PoseSeed();
        b.copyFrom(a);
        assertTrue(b.valid());
        assertEquals(2.0, b.yM, 0.0);
        b.clear();
        assertFalse(b.valid());
    }
}
