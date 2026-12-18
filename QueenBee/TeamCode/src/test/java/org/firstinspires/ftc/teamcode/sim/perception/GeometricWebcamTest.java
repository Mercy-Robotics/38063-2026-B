package org.firstinspires.ftc.teamcode.sim.perception;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.FieldBalls;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

/**
 * The sim webcam (AUTONOMY.md 11.2): a ball's detection lands back on the ball through the same camera model, touching
 * balls merge into one blob with their count, frames arrive at the frame rate (capped by the loop) after the latency,
 * robots hide what is behind them and show their signs, and the same seed draws the same frames.
 */
public class GeometricWebcamTest {
    private final CameraModel cam = CameraModel.fromConfigAtPitch(new TuningShadow(), Math.toRadians(25.0));
    private final double[] xy = new double[2];

    private SimWorld world(long seed) {
        return new SimWorld(new SimWorld.Options().seed(seed).balls(true).alliance(Alliance.RED));
    }

    @Test
    public void aDetectionLandsBackOnTheBall() {
        SimWorld w = world(1);
        w.chassis.place(1.0, 1.0, 0.0);
        w.balls().spawn(Ball.POLLEN, Alliance.RED, 2.2, 1.1);
        GeometricWebcam g = GeometricWebcam.on(w, cam, new GeometricWebcam.Options().perfect());
        WebcamInputs f = new WebcamInputs();
        g.render(w, w.nowNs(), f);
        assertEquals(1, f.count);
        assertEquals(WebcamInputs.CLASS_POLLEN, f.detClass[0]);
        double r = FieldConfig.PIECE_POLLEN_DIAMETER_M / 2.0;
        assertTrue(cam.pixelToFloor(f.detX[0], f.detY[0], r, 1.0, 1.0, 0.0, xy));
        assertEquals(2.2, xy[0], 1e-6);
        assertEquals(1.1, xy[1], 1e-6);
        assertEquals(f.detW[0], f.detH[0], 1e-9);
    }

    @Test
    public void theGardenRowIsOneLaneOfFour() {
        SimWorld w = world(2);
        FieldBalls.garden(w.balls(), Alliance.RED);
        w.chassis.place(0.35, 1.2, -Math.PI / 2.0);
        GeometricWebcam g = GeometricWebcam.on(w, cam, new GeometricWebcam.Options().perfect());
        WebcamInputs f = new WebcamInputs();
        g.render(w, w.nowNs(), f);
        assertEquals(1, f.count);
        assertEquals(4, f.countEst[0]);
        assertEquals(WorldView.GROUP_LANE, f.groupShape[0]);
    }

    @Test
    public void framesComeAtTheCappedRateAfterTheLatency() {
        SimWorld w = world(3);
        GeometricWebcam g = GeometricWebcam.on(w, cam, new GeometricWebcam.Options().perfect().latencyMs(70));
        WebcamOutputs out = new WebcamOutputs();
        out.enabled = true;
        out.mode = WebcamOutputs.MODE_FIELD;
        out.fpsCap = 10;
        g.apply(out);
        WebcamInputs f = new WebcamInputs();
        int delivered = 0;
        long firstDeliveryNs = -1;
        for (int k = 1; k <= 100; k++) {
            w.advanceToNs(k * 20_000_000L);
            if (g.capture(w, f)) {
                delivered++;
                if (firstDeliveryNs < 0) {
                    firstDeliveryNs = w.nowNs();
                    assertEquals("stamped at capture", 70_000_000L, w.nowNs() - f.captureNs, 20_000_000L);
                }
            }
        }
        assertEquals("10 fps over 2 s", 20, delivered, 1);
        out.enabled = false;
        g.apply(out);
        long key = f.frameKey;
        for (int k = 101; k <= 150; k++) {
            w.advanceToNs(k * 20_000_000L);
            g.capture(w, f);
        }
        assertTrue("off: at most the frames in flight", f.frameKey - key <= 1);
    }

    @Test
    public void aRobotHidesTheBallBehindItAndShowsItsSign() {
        SimWorld w = world(4);
        w.chassis.place(0.5, 1.0, 0.0);
        w.balls().spawn(Ball.POLLEN, Alliance.RED, 2.4, 1.0);
        ScriptedArena arena = new ScriptedArena();
        arena.add(false, false, 1.6, 1.0, 0.0, 0.0, 0, 0, 3.6, 3.6);
        w.arena = arena;
        GeometricWebcam g = GeometricWebcam.on(w, cam, new GeometricWebcam.Options().perfect());
        WebcamInputs f = new WebcamInputs();
        arena.agent(0).headingRad = Math.PI;
        g.render(w, w.nowNs(), f);
        assertEquals("hidden", 0, f.count);
        assertTrue(f.signCount >= 1);
        assertEquals(WebcamInputs.CLASS_NECTAR_BLUE, f.signColor[0]);
        assertTrue(f.freeValid);
        // The center bins stop at the robot's near face.
        assertTrue(f.freeRowPx[16] > 0.0);
        assertTrue(cam.pixelToFloor(165, f.freeRowPx[16], 0.0, 0.5, 1.0, 0.0, xy));
        assertEquals(1.6 - 0.2286, xy[0], 0.06);
    }

    @Test
    public void theSameSeedDrawsTheSameFrames() {
        double[] a = run(7);
        double[] b = run(7);
        assertArrayEquals(a, b, 0.0);
    }

    private double[] run(long seed) {
        SimWorld w = world(seed);
        FieldBalls.looseAfterAuto(w.balls(), 11, 12);
        w.chassis.place(0.6, 0.6, 0.6);
        GeometricWebcam g = GeometricWebcam.on(w, cam, new GeometricWebcam.Options());
        WebcamInputs f = new WebcamInputs();
        double[] out = new double[200];
        int i = 0;
        for (int k = 0; k < 50 && i < out.length - 2; k++) {
            g.render(w, k * 33_000_000L, f);
            out[i++] = f.count;
            out[i++] = f.count > 0 ? f.detX[0] : -1;
        }
        return out;
    }
}
