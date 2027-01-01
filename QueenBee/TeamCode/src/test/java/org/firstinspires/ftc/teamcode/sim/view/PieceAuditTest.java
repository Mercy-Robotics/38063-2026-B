package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimChassis;
import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.ball.RobotTruth;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;
import org.junit.Test;

/** Drawn balls never jump and never sit in a solid, while robots push them around; and the check itself can fail. */
public class PieceAuditTest {
    private static final double H = 0.002;
    private final RobotTruth.Simple r = new RobotTruth.Simple();
    private final SimChassis c = new SimChassis();
    private final PieceLayout layout = new PieceLayout(HiveView.manual());
    private final PieceAudit audit = new PieceAudit();
    private BallWorld w;

    private void world(double x, double y) {
        r.x = x;
        r.y = y;
        w = new BallWorld(42L, r, SimWorld.hivesForTest(true, true), Alliance.RED, ShotTruthWorld.Kind.NOMINAL, false);
        w.physical = true;
    }

    private void run(double seconds) {
        for (int i = 0; i < Math.round(seconds / H); i++) {
            r.x += r.vx * H;
            r.y += r.vy * H;
            w.step(H, w.nowNs() + 2_000_000L);
            if (i % 10 == 0) {
                c.place(r.x, r.y, r.heading);
                c.vxMps = r.vx;
                c.vyMps = r.vy;
                layout.layout(w, w.hives(), c, null, w.nowNs());
                audit.tick(w, layout, c, w.nowNs());
            }
        }
    }

    private void clean() {
        assertTrue(audit.frames > 50);
        assertEquals(audit.report(), 0, audit.jumps);
        assertEquals(audit.report(), 0, audit.deep);
    }

    @Test
    public void aRobotPlowsARowOfBallsWhileOneRollsIntoAFlower() {
        world(1.9, 0.45);
        r.heading = -0.5 * Math.PI;
        for (int i = 0; i < 5; i++) {
            w.spawn(i % 2 == 0 ? Ball.POLLEN : Ball.NECTAR, Alliance.RED, 2.2 + 0.01 * i, 0.25 + 0.085 * i);
        }
        Ball in = w.spawn(Ball.POLLEN, Alliance.RED, FieldConfig.FLOWER_AUDIENCE_AXIS_X_M + 0.02, 0.6);
        in.vy = -1.5;
        in.uy = in.vy;
        r.vx = 1.0;
        run(0.5);
        r.vx = 0.0;
        run(2.0);
        clean();
    }

    @Test
    public void ballsHitAStandingRobotInTheAirAndOnTheTiles() {
        world(3.2, 3.2);
        w.other(0, 1.0, 0.6, 0.0, 0.0, 0.0, 0.0, 0.2286);
        Ball b = w.spawn(Ball.POLLEN, Alliance.RED, 0.5, 0.6);
        b.vx = 1.5;
        b.ux = b.vx;
        run(3.0);
        assertTrue("it bounced off the robot, " + b.x, b.x < 1.0 - 0.2286 - b.radius() + 0.003);
        clean();
    }

    @Test
    public void capturedBallsGoUpThePathWithoutAJump() {
        world(1.0, 0.8);
        w.capture().pCapture = 1.0;
        r.intakeMps = 1.0;
        r.indexerMps = 1.0;
        w.spawn(Ball.POLLEN, Alliance.RED, 1.3, 0.9);
        w.spawn(Ball.NECTAR, Alliance.RED, 1.45, 0.72);
        r.vx = 0.6;
        run(1.0);
        r.vx = 0.0;
        run(0.5);
        assertEquals(2, w.path().count());
        clean();
    }

    @Test
    public void theCheckSeesAJumpAndAnOverlap() {
        world(3.2, 3.2);
        Ball b = w.spawn(Ball.POLLEN, Alliance.RED, 0.6, 0.6);
        run(1.2);
        assertEquals(0, audit.jumps + audit.deep);
        b.x = SimTruth.wall[0] + 0.5 * b.radius();
        layout.layout(w, w.hives(), c, null, w.nowNs() + 20_000_000L);
        audit.tick(w, layout, c, w.nowNs() + 20_000_000L);
        assertEquals(1, audit.jumps);
        assertEquals(1, audit.deep);
        assertEquals(0.5 * b.radius(), audit.worstDeepM, 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M * 0.1);
    }
}
