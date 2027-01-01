package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.perception.GeometricWebcam;
import org.junit.Test;

/** The back webcam's balls share the front's memory. The mount pose here is made up. */
public class RearWebcamTest {
    private static final double X = 1.0;
    private static final double Y = 1.8;

    private static final class Rig {
        final WorldBench b = new WorldBench(5L);
        final WorldModel model;
        final GeometricWebcam rear;
        boolean alive = true;

        Rig(boolean fitted) {
            CameraModel rearCamera = new CameraModel(480, 640, 822.3, 822.3, 240.0, 320.0, -0.2, 0.1, 0.35,
                    Math.toRadians(15.0), Math.PI);
            rear = new GeometricWebcam(rearCamera, 6L, null);
            model = new WorldModel(b.tuning, b.camera, rearCamera, PartnerPreset.P0_UNKNOWN);
            b.model = model;
            b.in.rearWebcam.present = fitted;
            WebcamOutputs ask = new WebcamOutputs();
            ask.enabled = true;
            ask.mode = WebcamOutputs.MODE_BALLS;
            ask.fpsCap = 10;
            rear.apply(ask);
            b.start(MatchInputs.Kind.TELEOP);
        }

        void run(double seconds) {
            for (int i = 0; i < seconds * 50; i++) {
                if (b.in.rearWebcam.present && alive) {
                    rear.capture(b.sim, b.in.rearWebcam.balls);
                }
                b.step();
            }
        }

        /** Confident balls within 0.1 m of (x, y). */
        int near(double x, double y) {
            int n = 0;
            for (int i = 0; i < model.view().ballCount(); i++) {
                n += Math.hypot(model.view().ballXM(i) - x, model.view().ballYM(i) - y) < 0.1
                        && model.view().ballConf(i) >= 0.5 ? 1 : 0;
            }
            return n;
        }
    }

    @Test
    public void aBallOnlyTheBackCameraSeesIsRememberedWhereItLies() {
        for (boolean fitted : new boolean[] {false, true}) {
            Rig r = new Rig(fitted);
            r.b.place(X, Y, Math.PI / 2.0);
            r.b.sim.balls().spawn(Ball.POLLEN, Alliance.RED, X - 0.1, Y - 1.2);
            r.run(2.0);
            assertEquals("fitted " + fitted, fitted ? 1 : 0, r.near(X - 0.1, Y - 1.2));
        }
    }

    @Test
    public void aBallBothCamerasSeeIsOneBall() {
        Rig r = new Rig(true);
        r.b.sim.balls().spawn(Ball.POLLEN, Alliance.RED, X, Y - 1.2);
        r.b.place(X, Y, -Math.PI / 2.0);
        r.run(1.0);
        assertEquals("the front sees it", 1, r.near(X, Y - 1.2));
        r.b.place(X + 0.1, Y, Math.PI / 2.0);
        r.run(2.0);
        assertEquals(1, r.near(X, Y - 1.2));
        int all = 0;
        for (int i = 0; i < r.model.view().ballCount(); i++) {
            all += Math.hypot(r.model.view().ballXM(i) - X, r.model.view().ballYM(i) - (Y - 1.2)) < 0.4 ? 1 : 0;
        }
        assertEquals("no second copy", 1, all);
    }

    /** Far back, a small tilt of the robot moves the ball's apparent place by more than the front's matching distance. */
    @Test
    public void aFarBallBehindStaysOneBall() {
        Rig r = new Rig(true);
        r.b.place(X, 3.0, Math.PI / 2.0);
        r.b.sim.balls().spawn(Ball.POLLEN, Alliance.RED, X, 0.2);
        int worst = 0;
        for (int k = 0; k < 100; k++) {
            r.run(0.1);
            int all = 0;
            for (int i = 0; i < r.model.view().ballCount(); i++) {
                all += r.model.view().ballConf(i) >= 0.3
                        && Math.hypot(r.model.view().ballXM(i) - X, r.model.view().ballYM(i) - 0.2) < 0.6 ? 1 : 0;
            }
            worst = Math.max(worst, all);
        }
        assertEquals(1, worst);
    }

    @Test
    public void aDeadBackCameraLeavesTheFrontAlone() {
        Rig with = new Rig(true);
        Rig without = new Rig(false);
        for (Rig r : new Rig[] {with, without}) {
            r.b.place(X, Y, -Math.PI / 2.0);
            r.b.sim.balls().spawn(Ball.POLLEN, Alliance.RED, X, Y - 1.2);
            r.b.sim.balls().spawn(Ball.NECTAR, Alliance.RED, X + 0.25, Y - 1.0);
            r.run(0.5);
            r.alive = false;
            r.run(2.0);
        }
        assertTrue(with.model.view().ballCount() >= 2);
        assertEquals(without.model.view().ballCount(), with.model.view().ballCount());
        for (int i = 0; i < with.model.view().ballCount(); i++) {
            assertEquals(without.model.view().ballXM(i), with.model.view().ballXM(i), 0.0);
            assertEquals(without.model.view().ballYM(i), with.model.view().ballYM(i), 0.0);
            assertEquals(without.model.view().ballConf(i), with.model.view().ballConf(i), 0.0);
        }
    }
}
