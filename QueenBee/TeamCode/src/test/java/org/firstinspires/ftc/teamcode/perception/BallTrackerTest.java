package org.firstinspires.ftc.teamcode.perception;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

/** Confirming, decaying, splitting, and associating ball tracks. */
public class BallTrackerTest {
    private static final double RX = 0.9;
    private static final double RY = 0.9;
    private static final double RH = 0.0;
    private final CameraModel cam = CameraModel.fromConfigAtPitch(Math.toRadians(25.0));
    private final BallTracker t = new BallTracker(cam);
    private final WorldTable out = new WorldTable();
    private final WebcamInputs f = new WebcamInputs();
    private final double[] uv = new double[2];

    /** Adds the image of a ball at (x, y) to the frame for the robot at (RX, RY, RH). */
    private void ball(double x, double y, int cls) {
        double d = cls == WebcamInputs.CLASS_POLLEN ? FieldConfig.PIECE_POLLEN_DIAMETER_M
                : FieldConfig.PIECE_NECTAR_DIAMETER_M;
        assertTrue(cam.floorToPixel(x, y, d / 2.0, RX, RY, RH, uv));
        double cs = Math.cos(RH);
        double sn = Math.sin(RH);
        double px = cam.fxPx() * d / cam.depthCs(x, y, d / 2.0, RX, RY, cs, sn);
        int k = f.count++;
        f.detX[k] = uv[0];
        f.detY[k] = uv[1];
        f.detW[k] = px;
        f.detH[k] = px;
        f.detClass[k] = cls;
        f.detScore[k] = 0.9;
        f.countEst[k] = 1;
        f.groupShape[k] = WorldView.GROUP_SINGLE;
    }

    private void frame(double nowS) {
        t.ingest(f, RX, RY, RH, nowS, nowS, null);
        t.publish(out);
    }

    @Test
    public void aBallIsPublishedOnTheSecondFrame() {
        f.count = 0;
        ball(RX + 1.2, RY + 0.1, WebcamInputs.CLASS_POLLEN);
        frame(0.0);
        assertEquals(1, t.size());
        assertEquals("one frame is tentative", 0, out.ballCount());
        frame(0.033);
        assertEquals(1, out.ballCount());
        assertEquals(BallKind.POLLEN, out.ballKind(0));
        assertTrue(out.ballConf(0) >= BallTracker.CONF_CONFIRMED);
        assertEquals(RX + 1.2, out.ballXM(0), 0.03);
        assertEquals(RY + 0.1, out.ballYM(0), 0.03);
    }

    @Test
    public void aOneFrameBlobIsForgotten() {
        f.count = 0;
        ball(RX + 1.0, RY - 0.2, WebcamInputs.CLASS_NECTAR_RED);
        frame(0.0);
        f.count = 0;
        frame(0.033);
        frame(0.066);
        assertEquals(0, t.size());
    }

    @Test
    public void aTrackDecaysInViewThenOutOfView() {
        f.count = 0;
        ball(RX + 1.0, RY, WebcamInputs.CLASS_POLLEN);
        frame(0.0);
        frame(0.033);
        frame(0.066);
        f.count = 0;
        double c0 = t.conf(0);
        frame(0.216);
        assertEquals("half a half-life in view", c0 * Math.pow(0.5, 0.15 / 0.3), t.conf(0), 1e-9);
        for (int k = 0; k < 40; k++) {
            frame(0.4 + 0.033 * k);
        }
        assertEquals("unseen in view: dropped", 0, t.size());

        // Out of view: TeleOp halves in 8 s; AUTO on our half keeps it.
        BallTracker u = new BallTracker(cam);
        u.addPrior(0.6, 0.3, BallKind.POLLEN, 1.0, 0.03, WorldView.SOURCE_PRIOR_GARDEN, 1, WorldView.GROUP_LANE, 0.0);
        for (int k = 0; k < 400; k++) {
            u.decay(0.02, true, true, false);
        }
        assertEquals("AUTO, our half: no out-of-view decay", 1.0, u.conf(0), 1e-12);
        for (int k = 0; k < 1500; k++) {
            u.decay(0.02, false, true, false);
        }
        assertEquals("TeleOp: one 30 s half-life", 0.5, u.conf(0), 1e-6);
    }

    @Test
    public void touchingBallsSplitIntoTheirCount() {
        f.count = 0;
        double d = FieldConfig.PIECE_POLLEN_DIAMETER_M;
        double x0 = RX + 1.0;
        // Four in a row across the view: one lane blob as wide as all four.
        ball(x0, RY - 1.5 * d, WebcamInputs.CLASS_POLLEN);
        double u0 = f.detX[0];
        double w0 = f.detW[0];
        f.count = 0;
        ball(x0, RY + 1.5 * d, WebcamInputs.CLASS_POLLEN);
        double u1 = f.detX[0];
        f.detX[0] = 0.5 * (u0 + u1);
        f.detW[0] = Math.abs(u1 - u0) + w0;
        f.countEst[0] = 4;
        f.groupShape[0] = WorldView.GROUP_LANE;
        frame(0.0);
        frame(0.033);
        assertEquals(4, out.ballCount());
        assertEquals(out.ballGroup(0), out.ballGroup(3));
        assertEquals(WorldView.GROUP_LANE, out.ballGroupShape(0));
    }

    @Test
    public void sixteenDetectionsAssociateAgainstFortyEightTracks() {
        // 48 tracks on a 0.2 m lattice ahead of the robot, kinds rotating.
        int[] cls = {WebcamInputs.CLASS_POLLEN, WebcamInputs.CLASS_NECTAR_RED, WebcamInputs.CLASS_NECTAR_BLUE};
        BallKind[] kinds = {BallKind.POLLEN, BallKind.NECTAR_RED, BallKind.NECTAR_BLUE};
        double[] tx = new double[48];
        double[] ty = new double[48];
        for (int i = 0; i < 48; i++) {
            tx[i] = RX + 0.6 + 0.2 * (i / 8);
            ty[i] = RY - 0.7 + 0.2 * (i % 8);
            t.addPrior(tx[i], ty[i], kinds[i % 3], 0.9, 0.03, WorldView.SOURCE_PRIOR_SPILL, 10, WorldView.GROUP_CLUSTER,
                    0.0);
        }
        assertEquals(48, t.size());
        // 16 of them seen 4 cm off their prior position.
        f.count = 0;
        for (int k = 0; k < 16; k++) {
            int i = 3 * k;
            ball(tx[i] + 0.04, ty[i] - 0.02, cls[i % 3]);
        }
        t.ingest(f, RX, RY, RH, 0.0, 0.0, null);
        assertEquals("no new track: every detection found its own", 48, t.size());
        for (int k = 0; k < 16; k++) {
            int i = 3 * k;
            int found = -1;
            for (int j = 0; j < t.size(); j++) {
                if (Math.abs(t.x(j) - tx[i]) < 0.06 && Math.abs(t.y(j) - ty[i]) < 0.06 && t.kind(j) == kinds[i % 3]) {
                    found = j;
                }
            }
            assertTrue("track " + i + " kept", found >= 0);
            assertTrue("pulled toward the detection", t.x(found) > tx[i]);
        }
    }

    @Test
    public void blobsOffTheFieldOrTheWrongSizeAreRejected() {
        f.count = 0;
        ball(RX + 1.0, RY, WebcamInputs.CLASS_POLLEN);
        f.detW[0] *= 3.0;
        f.detH[0] *= 3.0;
        // A ball-sized blob just under the horizon: past the far wall.
        int k = f.count++;
        f.detX[k] = 160;
        f.detY[k] = cam.horizonRowPx() + 0.5;
        f.detW[k] = 1.0;
        f.detH[k] = 1.0;
        f.detClass[k] = WebcamInputs.CLASS_POLLEN;
        f.countEst[k] = 1;
        frame(0.0);
        assertEquals(0, t.size());
        assertEquals(2, t.rejected());
    }

    /** One blob around every ball in the frame, as touching balls give. */
    private void merge() {
        double u0 = 1e9;
        double u1 = -1e9;
        double v0 = 1e9;
        double v1 = -1e9;
        for (int k = 0; k < f.count; k++) {
            u0 = Math.min(u0, f.detX[k] - f.detW[k] / 2);
            u1 = Math.max(u1, f.detX[k] + f.detW[k] / 2);
            v0 = Math.min(v0, f.detY[k] - f.detH[k] / 2);
            v1 = Math.max(v1, f.detY[k] + f.detH[k] / 2);
        }
        f.countEst[0] = f.count;
        f.groupShape[0] = WorldView.GROUP_CLUSTER;
        f.detX[0] = (u0 + u1) / 2;
        f.detY[0] = (v0 + v1) / 2;
        f.detW[0] = u1 - u0;
        f.detH[0] = v1 - v0;
        f.count = 1;
    }

    private void diagonalRow() {
        f.count = 0;
        for (int k = 0; k < 4; k++) {
            ball(RX + 0.7 + 0.066 * k, RY - 0.05 + 0.033 * k, WebcamInputs.CLASS_POLLEN);
        }
    }

    @Test
    public void aDiagonalRowInOneBlobKeepsItsKnownBalls() {
        for (int k = 0; k < 4; k++) {
            t.addPrior(RX + 0.7 + 0.066 * k, RY - 0.05 + 0.033 * k, BallKind.POLLEN, 1.0, 0.03,
                    WorldView.SOURCE_PRIOR_GARDEN, 1, WorldView.GROUP_LANE, 0.0);
        }
        for (int i = 0; i < 60; i++) {
            diagonalRow();
            merge();
            frame(0.033 * i);
        }
        assertEquals(4, out.ballCount());
        for (int i = 0; i < 4; i++) {
            assertEquals("on the row", RY - 0.05 + (out.ballXM(i) - RX - 0.7) / 2.0, out.ballYM(i), 0.01);
        }
    }

    @Test
    public void anUnknownDiagonalRowIsOneBallAtItsCenter() {
        for (int i = 0; i < 3; i++) {
            diagonalRow();
            merge();
            frame(0.033 * i);
        }
        assertEquals(1, out.ballCount());
        assertEquals(RX + 0.8, out.ballXM(0), 0.05);
        assertEquals(RY, out.ballYM(0), 0.05);
    }

    /** AUTO's loose balls come over to TELEOP to the millimeter, still known 20 s after the last look, and no further off. */
    @Test
    public void aStillBallIsRememberedAndHandedOver() {
        BallTracker a = new BallTracker(CameraModel.fromConfig());
        a.addPrior(1.234, 3.456, BallKind.POLLEN, 1.0, 0.03, WorldView.SOURCE_PRIOR_GARDEN, 1, WorldView.GROUP_LANE, 0.0);
        a.addPrior(0.321, 0.654, BallKind.NECTAR_RED, 1.0, 0.03, WorldView.SOURCE_PRIOR_GARDEN, 1, WorldView.GROUP_LANE, 0.0);
        int[] packed = new int[24];
        assertEquals(2, a.pack(packed));
        BallTracker b = new BallTracker(CameraModel.fromConfig());
        b.unpack(packed, 2, 0.0);
        for (int k = 0; k < 1000; k++) {
            b.decay(0.02, false, true, true);
        }
        WorldTable w = new WorldTable();
        b.publish(w);
        assertEquals(2, w.ballCount());
        for (int i = 0; i < 2; i++) {
            boolean pollen = w.ballKind(i) == BallKind.POLLEN;
            assertEquals(pollen ? 1.234 : 0.321, w.ballXM(i), 1e-3);
            assertEquals(pollen ? 3.456 : 0.654, w.ballYM(i), 1e-3);
            assertTrue(w.ballConf(i) > 0.3);
            assertTrue(w.ballSigma[i] < 0.13);
        }
    }

    /** Driving over a remembered ball forgets it, and only it. */
    @Test
    public void ballsUnderTheRobotAreForgotten() {
        BallTracker a = new BallTracker(CameraModel.fromConfig());
        a.addPrior(1.0, 1.1, BallKind.POLLEN, 1.0, 0.03, WorldView.SOURCE_PRIOR_GARDEN, 1, WorldView.GROUP_LANE, 0.0);
        a.addPrior(1.0, 1.4, BallKind.POLLEN, 1.0, 0.03, WorldView.SOURCE_PRIOR_GARDEN, 1, WorldView.GROUP_LANE, 0.0);
        a.removeUnder(1.0, 1.0, 0.3, 0.2266);
        assertEquals(1, a.size());
        assertEquals(1.4, a.y(0), 1e-9);
    }
}
