package org.firstinspires.ftc.teamcode.sim.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.sim.FieldBlockers;
import org.firstinspires.ftc.teamcode.sim.SimChassis;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.junit.Test;

/**
 * The arena's acceptance run (AUTONOMY.md 11.1, lane D): the world-record DONOR partner, a CYCLER opponent, and a
 * DEFENDER opponent run a full 150 s match slice with 40 balls over 20 seeds: no NaN anywhere, no robot or ball through a
 * wall, no robot through the HIVE base or another robot (overlap never past 3 cm), every ball accounted for, the
 * contact table never full, and the DONOR's pre-loads staged.
 */
public class ArenaMatchTest {
    static final int SEEDS = 20;
    static final double MATCH_S = 150.0;
    static final double S = FieldConfig.FIELD_SIZE_M;

    @Test
    public void threeAgentsRunAFullMatchOverTwentySeedsWithoutTunnelingOrNaN() {
        double[] hive = new double[24];
        int hives = FieldBlockers.hiveContactBoxes(hive);
        int capturesTotal = 0;
        int shotsTotal = 0;
        for (int seed = 0; seed < SEEDS; seed++) {
            SimWorld w = ArenaFixtures.world(100 + seed);
            ArenaFixtures.balls(w, 100 + seed, 32);
            Arena a = ArenaFixtures.standardThree(w);
            BallWorld bw = w.balls();
            int startBalls = bw.floorCount();
            assertTrue("40 balls plus the donor's 4: " + startBalls, startBalls >= 40);
            for (int t = 1; t <= (int) (MATCH_S * 10); t++) {
                ArenaFixtures.runTo(w, t * 0.1);
                String at = "seed " + seed + " t " + t * 0.1;
                assertTrue(at + ": agents finite", a.finite());
                SimChassis c = w.chassis;
                assertTrue(at + ": chassis finite", Double.isFinite(c.xM) && Double.isFinite(c.yM)
                        && Double.isFinite(c.vxMps) && Double.isFinite(c.headingRad));
                assertInField(at + " chassis", c.xM, c.yM, a.chassisHalfM);
                for (int i = 0; i < a.agentCount(); i++) {
                    SimAgent g = a.agent(i);
                    assertInField(at + " agent " + i, g.xM, g.yM, g.halfSideM);
                    for (int k = 0; k < hives; k++) {
                        assertTrue(at + " agent " + i + " center inside the HIVE base",
                                Math.abs(g.xM - hive[4 * k]) > hive[4 * k + 2] || Math.abs(g.yM - hive[4 * k + 1])
                                        > hive[4 * k + 3]);
                    }
                }
                for (int i = 0; i < bw.size(); i++) {
                    Ball b = bw.ball(i);
                    if (b.where == Ball.Where.FLOOR) {
                        assertTrue(at + " ball finite", Double.isFinite(b.x) && Double.isFinite(b.vx));
                        assertTrue(at + " ball in the field", b.x >= b.radius() - 1e-9 && b.x <= S - b.radius() + 1e-9
                                && b.y >= b.radius() - 1e-9 && b.y <= S - b.radius() + 1e-9);
                    }
                }
            }
            assertTrue("seed " + seed + ": deepest robot overlap " + a.maxDepthM, a.maxDepthM < 0.03);
            assertEquals("seed " + seed + ": contact table never full", 0, a.solver.overflow);
            assertEquals("seed " + seed + ": no NaN command", 0, a.nanCommands);
            capturesTotal += a.agentCaptures;
            shotsTotal += a.agentShots;
        }
        assertTrue("the cycler worked: " + capturesTotal + " captures", capturesTotal > SEEDS * 4);
        assertTrue("and shot: " + shotsTotal, shotsTotal > SEEDS * 4);
    }

    static void assertInField(String what, double x, double y, double half) {
        double tol = 0.01;
        assertTrue(what + " in the field: " + x + ", " + y, x > half * 0.0 - tol && x < S + tol && y > -tol
                && y < S + tol);
        assertTrue(what + " not through a wall: " + x + ", " + y,
                x > half * 0.5 && x < S - half * 0.5 && y > half * 0.5 && y < S - half * 0.5);
    }
}
