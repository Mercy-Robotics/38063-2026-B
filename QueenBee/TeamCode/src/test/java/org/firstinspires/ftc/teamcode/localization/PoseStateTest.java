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

/**
 * The shared localization types (M3-PLAN.md section 3, G1): PoseState's sigma helpers and copy, the Trust rule of
 * LOCALIZATION.md 7.5, the RejectReason codes against the pinned KineticPoseEstimator, LocSignals' per-loop clear and hold
 * latch, and PoseSeed.
 */
public class PoseStateTest {
    private static final double EPS = 1e-12;

    private static PoseState diag(double sx, double sy) {
        PoseState p = new PoseState();
        p.pXX = sx * sx;
        p.pYY = sy * sy;
        return p;
    }

    @Test
    public void sigmaAlongCrossKnownAnswers() {
        PoseState p = diag(0.03, 0.01);
        double[] out = new double[2];
        p.sigmaAlongCross(0.0, out); // bearing +x: along = x sigma, cross = y sigma
        assertEquals(0.03, out[0], EPS);
        assertEquals(0.01, out[1], EPS);
        p.sigmaAlongCross(0.5 * Math.PI, out); // bearing +y swaps them
        assertEquals(0.01, out[0], 1e-12);
        assertEquals(0.03, out[1], 1e-12);
        // 45 deg with a correlated covariance: u P u = (pXX + 2 pXY + pYY) / 2, v P v = (pXX - 2 pXY + pYY) / 2.
        p.pXX = 4e-4;
        p.pYY = 1e-4;
        p.pXY = 1.5e-4;
        p.sigmaAlongCross(0.25 * Math.PI, out);
        assertEquals(Math.sqrt((4e-4 + 3e-4 + 1e-4) / 2.0), out[0], 1e-12);
        assertEquals(Math.sqrt((4e-4 - 3e-4 + 1e-4) / 2.0), out[1], 1e-12);
        // Rounding below zero reads as 0, never NaN.
        PoseState z = new PoseState();
        z.pXX = -1e-20;
        z.sigmaAlongCross(0.0, out);
        assertEquals(0.0, out[0], 0.0);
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
    public void covarianceRoundTrip() {
        PoseState p = new PoseState();
        double[] in = {1, 2, 3, 2, 5, 6, 3, 6, 9};
        p.setCovariance(in);
        double[] out = new double[9];
        p.covariance(out);
        for (int i = 0; i < 9; i++) {
            assertEquals(in[i], out[i], 0.0);
        }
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
        p.headingSource = PoseState.HeadingSource.IMU;
        PoseState q = new PoseState();
        q.copyFrom(p);
        assertEquals(1.0, q.xM, 0.0);
        assertEquals(0.2, q.wallFixAgeS[PoseState.FACE_REAR], 0.0);
        assertTrue(q.driveHold);
        assertSame(RejectReason.SPIN_WATCHDOG, q.holdReason);
        assertSame(PoseState.HeadingSource.IMU, q.headingSource);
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
    public void rejectReasonCodesAreUniqueAndRoundTrip() {
        Set<Integer> codes = new HashSet<>();
        for (RejectReason r : RejectReason.values()) {
            assertTrue("duplicate code " + r.code, codes.add(r.code));
            assertSame(r, RejectReason.fromCode(r.code));
        }
        assertNull(RejectReason.fromCode(-1));
        assertNull(RejectReason.fromCode(99_999));
        assertEquals(0, RejectReason.NONE.code);
        // HEADING_JUMP is the one demotion; holds are not refusals.
        for (RejectReason r : RejectReason.values()) {
            assertEquals(r == RejectReason.HEADING_JUMP, r.isDemotion());
            if (r.isHold()) {
                assertFalse(r.isRefusal());
                assertSame(RejectReason.Kind.HOLD, r.kind);
            }
        }
        assertFalse(RejectReason.NONE.isRefusal());
        assertTrue(RejectReason.ODOM_JUMP.isRefusal());
        assertTrue(RejectReason.HEADING_DISAGREE.isHold());
    }

    @Test
    public void estimatorReasonsMatchThePinnedEstimator() {
        assertNull("ACCEPTED is not a rejection", RejectReason.fromEstimator(0));
        assertNull(RejectReason.fromEstimator(RejectReason.EST_LAST + 1));
        assertNull("the pin has exactly EST_LAST reasons", KineticPoseEstimator.reasonName(RejectReason.EST_LAST + 1));
        int est = 0;
        for (int code = RejectReason.EST_FIRST; code <= RejectReason.EST_LAST; code++) {
            RejectReason r = RejectReason.fromEstimator(code);
            assertNotNull("no EST_ reason for estimator code " + code, r);
            assertSame(RejectReason.Kind.ESTIMATOR, r.kind);
            assertEquals(KineticPoseEstimator.reasonName(code), r.estimatorName);
            assertEquals(RejectReason.EST_CODE_BASE + code, r.code);
        }
        for (RejectReason r : RejectReason.values()) {
            if (r.kind == RejectReason.Kind.ESTIMATOR) {
                est++;
                assertTrue(r.name().startsWith("EST_"));
            } else {
                assertNull(r.estimatorName);
            }
        }
        assertEquals(RejectReason.EST_LAST - RejectReason.EST_FIRST + 1, est);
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
        assertTrue(TiltState.TILT_UNKNOWN.notLevel());
        assertFalse(TiltState.LEVEL.notLevel());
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
