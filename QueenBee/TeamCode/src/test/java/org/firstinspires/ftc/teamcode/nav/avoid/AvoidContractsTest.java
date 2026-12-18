package org.firstinspires.ftc.teamcode.nav.avoid;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.nav.PathPlanner;
import org.firstinspires.ftc.teamcode.nav.PathRequest;
import org.firstinspires.ftc.teamcode.nav.PathResult;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.junit.Test;

/**
 * The navigation contracts as lane C codes against them (AUTONOMY.md 7, 8): {@link LocalAvoider#PASS} and the
 * {@link PathPlanner.Straight} stand-in behave as written, and the {@link RuleAvoider} keeps the contract's promises
 * (every field of the result written each call, a clear result with no tracks and no HIVE, the reset clears its timers).
 * The rule table itself is {@code AvoidRuleTableTest}; the path service is {@code nav/PathServiceTest}; the override is
 * {@code autonomy/DriverOverrideTest}.
 */
public class AvoidContractsTest {
    @Test
    public void passLeavesTheCommandAlone() {
        AvoidResult r = new AvoidResult();
        LocalAvoider.PASS.filter(new RobotState(), new WorldTable(), 0.0, 0.4, -0.2, 0.1, r);
        assertEquals(0.4, r.vxMps, 0.0);
        assertEquals(-0.2, r.vyMps, 0.0);
        assertEquals(0.1, r.omegaRadPerS, 0.0);
        assertEquals(AvoidResult.CLEAR, r.reason);
    }

    @Test
    public void straightPlannerAnswersOnce() {
        PathPlanner p = new PathPlanner.Straight();
        PathRequest q = new PathRequest();
        q.seq = 3;
        q.goalXM = 1.4;
        p.request(q);
        PathResult r = new PathResult();
        assertTrue(p.poll(r));
        assertEquals(3, r.seq);
        assertEquals(1.0, r.durationS, 1e-9);
        assertFalse(p.poll(r));
    }

    @Test
    public void ruleAvoiderWritesEveryFieldEachCall() {
        RobotState s = new RobotState();
        s.poseValid = true;
        s.loc.trust = Trust.LOCKED;
        s.xM = 0.6;
        s.yM = 0.5;
        RuleAvoider a = new RuleAvoider(null);
        AvoidResult r = new AvoidResult();
        r.reason = AvoidResult.PIN_BACKOFF;
        r.track = 2;
        r.repath = true;
        r.scale = 0.1;
        r.timeToContactS = 0.2;
        a.filter(s, new WorldTable(), 1.0, 0.4, -0.2, 0.1, r);
        assertEquals(0.4, r.vxMps, 1e-12);
        assertEquals(-0.2, r.vyMps, 1e-12);
        assertEquals(0.1, r.omegaRadPerS, 1e-12);
        assertEquals(AvoidResult.CLEAR, r.reason);
        assertEquals(-1, r.track);
        assertFalse(r.repath);
        assertEquals(1.0, r.scale, 1e-12);
        assertEquals(Double.POSITIVE_INFINITY, r.timeToContactS, 0.0);
    }

    @Test
    public void resetClearsTheBackoff() {
        RobotState s = new RobotState();
        s.poseValid = true;
        s.loc.trust = Trust.LOCKED;
        s.xM = 0.6;
        s.yM = 0.5;
        WorldTable w = new WorldTable();
        w.robotCount = 1;
        w.robotX[0] = 0.6 + 0.3 + StaticKeepOuts.HALF_SIDE_M + 0.03;
        w.robotY[0] = 0.5;
        w.robotRadius[0] = 0.3;
        w.robotConf[0] = 1.0;
        w.robotKind[0] = org.firstinspires.ftc.teamcode.world.TrackKind.OPPONENT;
        RuleAvoider a = new RuleAvoider(null);
        AvoidResult r = new AvoidResult();
        // our command pushes into the opponent: the push limit backs off
        for (double t = 0.0; t < RuleAvoider.D_PUSH + 0.1 && !a.backingOff(); t += 0.02) {
            a.filter(s, w, t, 0.2, 0.0, 0.0, r);
        }
        assertTrue(a.backingOff());
        a.reset();
        assertFalse(a.backingOff());
    }
}
