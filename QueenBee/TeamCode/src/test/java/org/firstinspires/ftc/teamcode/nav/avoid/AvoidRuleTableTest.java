package org.firstinspires.ftc.teamcode.nav.avoid;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.junit.Before;
import org.junit.Test;

/**
 * The rules of {@link RuleAvoider}, one case each. Our robot faces +x, so the edge to a track straight ahead is the
 * distance minus its radius minus our half side.
 */
public class AvoidRuleTableTest {
    static final double DT = 0.02;
    static final double R = 0.3;
    static final double X0 = 0.6;
    static final double Y0 = 0.5;

    private RobotState s;
    private WorldTable w;
    private RuleAvoider a;
    private AvoidResult r;
    private double t;

    @Before
    public void setUp() {
        s = new RobotState();
        s.poseValid = true;
        s.loc.trust = Trust.LOCKED;
        s.xM = X0;
        s.yM = Y0;
        s.headingRad = 0.0;
        w = new WorldTable();
        a = new RuleAvoider();
        r = new AvoidResult();
        t = 10.0;
    }

    /** Track {@code i} straight ahead (+x) at edge-to-edge {@code edge}. */
    private void ahead(int i, double edge, TrackKind kind, double vx) {
        track(i, X0 + R + StaticKeepOuts.HALF_SIDE_M + edge, Y0, kind, vx, 0.0);
    }

    private void track(int i, double x, double y, TrackKind kind, double vx, double stationaryS) {
        w.robotCount = Math.max(w.robotCount, i + 1);
        w.robotX[i] = x;
        w.robotY[i] = y;
        w.robotVx[i] = vx;
        w.robotVy[i] = 0.0;
        w.robotRadius[i] = R;
        w.robotSigma[i] = 0.0;
        w.robotKind[i] = kind;
        w.robotConf[i] = 1.0;
        w.robotStationaryS[i] = stationaryS;
    }

    private void filter(double vx, double vy, double omega) {
        a.filter(s, w, t, vx, vy, omega, r);
        t += DT;
    }

    /** Runs {@code seconds} of loops with the same command. */
    private void hold(double seconds, double vx, double vy, double omega) {
        for (double e = 0.0; e < seconds - 1e-9; e += DT) {
            filter(vx, vy, omega);
        }
    }

    @Test
    public void clearPassesTheCommand() {
        filter(0.5, 0.2, 0.3);
        assertEquals(0.5, r.vxMps, 1e-12);
        assertEquals(0.2, r.vyMps, 1e-12);
        assertEquals(0.3, r.omegaRadPerS, 1e-12);
        assertEquals(AvoidResult.CLEAR, r.reason);
        assertEquals(1.0, r.scale, 1e-12);
        assertFalse(r.repath);
    }

    @Test
    public void slowsLinearlyFromSlowToStopDistance() {
        ahead(0, 0.5, TrackKind.OPPONENT, 0.0);
        filter(0.3, 0.0, 0.0);
        double expect = (0.5 - RuleAvoider.STOP_DIST_M) / (RuleAvoider.SLOW_DIST_M - RuleAvoider.STOP_DIST_M);
        assertEquals(AvoidResult.SLOW_NEAR_ROBOT, r.reason);
        assertEquals(expect, r.scale, 1e-9);
        assertEquals(0.3 * expect, r.vxMps, 1e-9);
        assertEquals(0, r.track);
    }

    @Test
    public void stopsInsideTheStopDistance() {
        ahead(0, 0.1, TrackKind.OPPONENT, 0.0);
        filter(0.1, 0.0, 0.0);
        assertEquals(0.0, r.vxMps, 1e-12);
        assertEquals(0.0, r.scale, 1e-12);
        assertEquals(AvoidResult.SLOW_NEAR_ROBOT, r.reason);
    }

    @Test
    public void stopsOnTimeToContact() {
        ahead(0, 0.6, TrackKind.OPPONENT, -1.5);
        filter(0.3, 0.0, 0.0);
        assertEquals(AvoidResult.STOP_TIME_TO_CONTACT, r.reason);
        assertEquals(0.0, r.vxMps, 1e-12);
        assertEquals(0.6 / 1.8, r.timeToContactS, 1e-9);
    }

    @Test
    public void tracksBehindDoNotSlowUs() {
        track(0, X0 - R - StaticKeepOuts.HALF_SIDE_M - 0.1, Y0, TrackKind.OPPONENT, 0.0, 0.0);
        filter(0.3, 0.0, 0.0);
        assertEquals(0.3, r.vxMps, 1e-12);
        assertEquals(AvoidResult.CLEAR, r.reason);
    }

    @Test
    public void yieldsToThePartnerThenAsksARepath() {
        ahead(0, 0.1, TrackKind.PARTNER, 0.0);
        hold(RuleAvoider.YIELD_WAIT_S - 0.1, 0.1, 0.0, 0.0);
        assertEquals(AvoidResult.YIELD, r.reason);
        assertEquals(0.0, r.vxMps, 1e-12);
        assertFalse("no re-path before the yield wait", r.repath);
        hold(0.2, 0.1, 0.0, 0.0);
        assertTrue("a re-path after the yield wait", r.repath);
        assertEquals(AvoidResult.YIELD, r.reason);
    }

    @Test
    public void waitsShorterForAnOpponent() {
        ahead(0, 0.1, TrackKind.OPPONENT, 0.0);
        hold(RuleAvoider.OPPONENT_WAIT_S - 0.1, 0.1, 0.0, 0.0);
        assertFalse(r.repath);
        hold(0.2, 0.1, 0.0, 0.0);
        assertTrue(r.repath);
        assertTrue(RuleAvoider.OPPONENT_WAIT_S < RuleAvoider.YIELD_WAIT_S);
    }

    @Test
    public void aStationaryDefenderIsAHardKeepOut() {
        track(0, X0 + R + StaticKeepOuts.HALF_SIDE_M + 0.5, Y0, TrackKind.OPPONENT, 0.0, 5.0);
        filter(0.3, 0.3, 0.0);
        assertEquals("the part toward it is removed", 0.0, r.vxMps, 1e-9);
        assertEquals("the part past it is kept", 0.3, r.vyMps, 1e-9);
        assertTrue(r.repath);
        // a still partner is not a keep-out: it slows us instead
        setUp();
        track(0, X0 + R + StaticKeepOuts.HALF_SIDE_M + 0.5, Y0, TrackKind.PARTNER, 0.0, 5.0);
        filter(0.3, 0.3, 0.0);
        assertTrue(r.vxMps > 0.0 && r.vxMps < 0.3);
        assertEquals(r.vxMps, r.vyMps, 1e-9);
    }

    @Test
    public void pushLimitBacksOff() {
        ahead(0, 0.03, TrackKind.OPPONENT, 0.0);
        s.vxMPerS = 0.3;
        hold(RuleAvoider.PUSH_MAX_S - 0.1, 0.3, 0.0, 0.0);
        assertFalse(a.backingOff());
        hold(0.2, 0.3, 0.0, 0.0);
        assertTrue(a.backingOff());
        assertEquals(AvoidResult.PUSH_LIMIT, r.reason);
        assertEquals(-RuleAvoider.BACKOFF_MPS, r.vxMps, 1e-9);
        assertEquals(0.0, r.omegaRadPerS, 0.0);
        assertTrue(r.repath);
        // The back-off drives its distance, then hands the command back.
        hold(RuleAvoider.BACKOFF_M / RuleAvoider.BACKOFF_MPS + 2 * DT, 0.3, 0.0, 0.0);
        assertFalse(a.backingOff());
        assertEquals(1L, a.backoffs());
    }

    @Test
    public void aPinBacksOffWellInsideTheG421Limit() {
        // The push limit set past the pin time, so the pin rule acts on a stalled push.
        a = new RuleAvoider();
        a.pushMaxS = 5.0;
        ahead(0, 0.03, TrackKind.OPPONENT, 0.0);
        s.vxMPerS = 0.0;
        hold(RuleAvoider.PIN_BACKOFF_S - 0.1, 0.2, 0.0, 0.0);
        assertFalse(a.backingOff());
        hold(0.2, 0.2, 0.0, 0.0);
        assertTrue(a.backingOff());
        assertEquals(AvoidResult.PIN_BACKOFF, r.reason);
        assertEquals(-RuleAvoider.BACKOFF_MPS, r.vxMps, 1e-9);
        assertTrue("the pin back-off starts far inside 3 s", RuleAvoider.PIN_BACKOFF_S < 3.0);
    }

    @Test
    public void aHoldOrAPartnerNeverStartsAPinBackOff() {
        // A zero command (a hold, the parked robot) against an opponent: no back-off.
        ahead(0, 0.03, TrackKind.OPPONENT, 0.0);
        s.vxMPerS = 0.0;
        hold(2.0 * RuleAvoider.PIN_BACKOFF_S, 0.0, 0.0, 0.0);
        assertFalse(a.backingOff());
        assertEquals(0L, a.backoffs());
        // The partner in contact, our command into it, our robot still: no back-off either.
        setUp();
        a = new RuleAvoider();
        a.pushMaxS = 5.0;
        ahead(0, 0.03, TrackKind.PARTNER, 0.0);
        hold(2.0 * RuleAvoider.PIN_BACKOFF_S, 0.2, 0.0, 0.0);
        assertEquals("partner: no pin back-off", 0L, a.backoffs());
    }

    @Test
    public void anUnknownTrackCountsAsAnOpponentForThePin() {
        // An unclassified robot may be an opponent (G421): our still push into it backs off at the pin time.
        a = new RuleAvoider();
        a.pushMaxS = 5.0;
        ahead(0, 0.03, TrackKind.UNKNOWN, 0.0);
        s.vxMPerS = 0.0;
        hold(RuleAvoider.PIN_BACKOFF_S - 0.1, 0.2, 0.0, 0.0);
        assertFalse(a.backingOff());
        hold(0.2, 0.2, 0.0, 0.0);
        assertTrue(a.backingOff());
        assertEquals(AvoidResult.PIN_BACKOFF, r.reason);
        // A hold against it still never starts one.
        setUp();
        ahead(0, 0.03, TrackKind.UNKNOWN, 0.0);
        hold(2.0 * RuleAvoider.PIN_BACKOFF_S, 0.0, 0.0, 0.0);
        assertEquals(0L, a.backoffs());
    }

    @Test
    public void anUnknownTrackGetsTheOpponentWaitAndAWiderKeepOut() {
        // The opponent wait, not the partner's yield.
        ahead(0, 0.1, TrackKind.UNKNOWN, 0.0);
        hold(RuleAvoider.OPPONENT_WAIT_S - 0.1, 0.1, 0.0, 0.0);
        assertFalse(r.repath);
        assertTrue(r.reason != AvoidResult.YIELD);
        hold(0.2, 0.1, 0.0, 0.0);
        assertTrue("a re-path after the opponent wait", r.repath);
        // The pad: the same edge slows us more than for a known opponent.
        setUp();
        ahead(0, 0.5, TrackKind.UNKNOWN, 0.0);
        filter(0.3, 0.0, 0.0);
        double expect = (0.5 - RuleAvoider.UNKNOWN_PAD_M - RuleAvoider.STOP_DIST_M)
                / (RuleAvoider.SLOW_DIST_M - RuleAvoider.STOP_DIST_M);
        assertEquals(AvoidResult.SLOW_NEAR_ROBOT, r.reason);
        assertEquals(expect, r.scale, 1e-9);
        // A parked unknown robot is a hard keep-out, as an opponent is.
        setUp();
        track(0, X0 + R + StaticKeepOuts.HALF_SIDE_M + 0.5, Y0, TrackKind.UNKNOWN, 0.0, 5.0);
        filter(0.3, 0.3, 0.0);
        assertEquals(0.0, r.vxMps, 1e-9);
        assertTrue(r.repath);
        // The pad never starts a contact timer.
        setUp();
        ahead(0, 0.06, TrackKind.UNKNOWN, 0.0);
        s.vxMPerS = 0.3;
        hold(2.0 * RuleAvoider.PUSH_MAX_S, 0.3, 0.0, 0.0);
        assertEquals(0L, a.backoffs());
    }

    @Test
    public void aBackOffDoesNotOutliveAGapInTheCalls() {
        ahead(0, 0.03, TrackKind.OPPONENT, 0.0);
        s.vxMPerS = 0.3;
        hold(RuleAvoider.PUSH_MAX_S + 0.1, 0.3, 0.0, 0.0);
        assertTrue(a.backingOff());
        // The drive step stops calling the filter for a while (the sticks drive); the next command is elsewhere.
        t += 2.0;
        w.robotCount = 0;
        filter(0.0, 0.4, 0.0);
        assertFalse("the old back-off is dropped", a.backingOff());
        assertEquals(AvoidResult.CLEAR, r.reason);
        assertEquals(0.4, r.vyMps, 1e-9);
        assertEquals(0.0, r.vxMps, 1e-9);
    }

    @Test
    public void slidesAlongTheHiveFrame() {
        double grow = StaticKeepOuts.hiveGrowM(StaticKeepOuts.HIVE_MARGIN_M);
        s.xM = StaticKeepOuts.HIVE_CX_M - StaticKeepOuts.HIVE_HALF_X_M - grow - 0.05;
        s.yM = StaticKeepOuts.HIVE_CY_M;
        filter(0.5, 0.3, 0.0);
        assertEquals(AvoidResult.HIVE_SLIDE, r.reason);
        assertTrue("slowed, so the look-ahead ends at the edge: " + r.vxMps,
                r.vxMps * RuleAvoider.HIVE_LOOKAHEAD_S <= 0.05 + 1e-9);
        assertEquals("the part along the frame is kept", 0.3, r.vyMps, 1e-9);
        s.xM += 0.05;
        filter(0.5, 0.3, 0.0);
        assertTrue("no speed into the frame at its edge: " + r.vxMps, r.vxMps <= 1e-9);
    }

    @Test
    public void aSpotJustOutsideTheHiveFrameIsReached() {
        double edge = StaticKeepOuts.HIVE_CX_M + StaticKeepOuts.HIVE_HALF_X_M
                + StaticKeepOuts.hiveGrowM(StaticKeepOuts.HIVE_MARGIN_M);
        s.xM = edge + 0.20;
        s.yM = StaticKeepOuts.HIVE_CY_M;
        filter(-0.8, 0.0, 0.0);
        assertTrue("it used to stop dead here: " + r.vxMps, r.vxMps < -0.5);
    }

    @Test
    public void pushesBackOutOfTheGrownFrame() {
        double grow = StaticKeepOuts.hiveGrowM(StaticKeepOuts.HIVE_MARGIN_M);
        s.xM = StaticKeepOuts.HIVE_CX_M - StaticKeepOuts.HIVE_HALF_X_M - 0.5 * grow;
        s.yM = StaticKeepOuts.HIVE_CY_M;
        filter(0.0, 0.0, 0.0);
        assertEquals(AvoidResult.HIVE_SLIDE, r.reason);
        assertTrue("pushed out (-x): " + r.vxMps, r.vxMps < 0.0);
        assertTrue(-r.vxMps <= RuleAvoider.HIVE_PUSH_OUT_MAX_MPS + 1e-12);
    }

    @Test
    public void keepsOffTheLegsUnderTheFrame() {
        s.xM = StaticKeepOuts.legX(0) + 0.2;
        s.yM = StaticKeepOuts.legY(0) + 0.2;
        assertTrue(StaticKeepOuts.insideHive(s.xM, s.yM, 0.0));
        filter(-0.3, -0.3, 0.0);
        double toward = -(r.vxMps + r.vyMps) / Math.sqrt(2.0);
        assertTrue("no speed toward the leg: " + toward, toward <= 1e-9);
        assertEquals(AvoidResult.HIVE_SLIDE, r.reason);
    }

    @Test
    public void lostTrustCapsTheSpeed() {
        s.poseValid = false;
        filter(0.5, 0.0, 0.0);
        assertEquals(AvoidResult.LOST_TRUST, r.reason);
        assertEquals(0.5 * RuleAvoider.LOST_TRUST_SPEED, r.vxMps, 1e-9);
        setUp();
        s.loc.trust = Trust.LOST;
        filter(0.5, 0.0, 0.0);
        assertEquals(AvoidResult.LOST_TRUST, r.reason);
        assertEquals(0.5 * RuleAvoider.LOST_TRUST_SPEED, r.vxMps, 1e-9);
    }

    @Test
    public void withinReachOnlyTheMoveAwayIsKept() {
        ahead(0, 0.01, TrackKind.OPPONENT, 0.0);
        filter(0.0, 0.3, 0.0);
        assertEquals("no slide past a robot within reach", 0.0, Math.hypot(r.vxMps, r.vyMps), 1e-9);
        assertEquals(AvoidResult.SLOW_NEAR_ROBOT, r.reason);
        filter(-0.3, 0.2, 0.0);
        assertEquals(-0.3, r.vxMps, 1e-9);
        assertEquals(0.0, r.vyMps, 1e-9);
    }

    @Test
    public void withinReachOfAParkedRobotASlowSlidePastIsKept() {
        ahead(0, 0.01, TrackKind.OPPONENT, 0.0);
        w.robotStationaryS[0] = RuleAvoider.STATIONARY_S;
        filter(0.3, 0.9, 0.0);
        assertEquals("never into it", 0.0, r.vxMps, 1e-9);
        assertEquals(RuleAvoider.REACH_PAST_MPS, r.vyMps, 1e-9);
    }

    @Test
    public void turnsScaleNearRobotsAndTheFrame() {
        // A robot whose radius is our half diagonal away: no turn; at the free distance: the full turn.
        track(0, X0 + R + RuleAvoider.TURN_STOP_M, Y0, TrackKind.OPPONENT, 0.0, 0.0);
        filter(0.0, 0.0, 1.0);
        assertEquals(0.0, r.omegaRadPerS, 1e-9);
        setUp();
        track(0, X0 + R + RuleAvoider.TURN_FREE_M + 1e-6, Y0, TrackKind.OPPONENT, 0.0, 0.0);
        filter(0.0, 0.0, 1.0);
        assertEquals(1.0, r.omegaRadPerS, 1e-9);
        // The frame the same way.
        double c = StaticKeepOuts.HIVE_CX_M - StaticKeepOuts.HIVE_HALF_X_M;
        assertEquals(0.0, RuleAvoider.hiveTurnScale(c - RuleAvoider.TURN_STOP_M, StaticKeepOuts.HIVE_CY_M), 1e-9);
        assertEquals(1.0, RuleAvoider.hiveTurnScale(c - RuleAvoider.TURN_FREE_M - 1e-6, StaticKeepOuts.HIVE_CY_M),
                1e-9);
        double mid = RuleAvoider.hiveTurnScale(c - 0.5 * (RuleAvoider.TURN_STOP_M + RuleAvoider.TURN_FREE_M),
                StaticKeepOuts.HIVE_CY_M);
        assertEquals(0.5, mid, 1e-6);
    }

    @Test
    public void lowConfidenceTracksAreIgnored() {
        ahead(0, 0.1, TrackKind.OPPONENT, 0.0);
        w.robotConf[0] = RuleAvoider.MIN_TRACK_CONF * 0.5;
        filter(0.3, 0.0, 0.0);
        assertEquals(0.3, r.vxMps, 1e-12);
        assertEquals(AvoidResult.CLEAR, r.reason);
    }

    @Test
    public void nonFiniteInputStopsOrIsZeroed() {
        filter(Double.NaN, 0.2, Double.POSITIVE_INFINITY);
        assertEquals(0.0, r.vxMps, 0.0);
        assertEquals(0.2, r.vyMps, 1e-12);
        assertEquals(0.0, r.omegaRadPerS, 0.0);
        s.xM = Double.NaN;
        filter(0.3, 0.3, 0.3);
        assertEquals(0.0, r.vxMps, 0.0);
        assertEquals(0.0, r.vyMps, 0.0);
        assertEquals(0.0, r.scale, 0.0);
        assertEquals(AvoidResult.LOST_TRUST, r.reason);
    }
}
