package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.junit.Test;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

/**
 * Checks the camera against projections built by hand, plus latency, faults, occlusion, range, and TIPs; no sim
 * file may call the robot's tag solver.
 */
public class TagCameraTest {
    private static final double MID = FieldConfig.FIELD_SIZE_M / 2.0;
    /** A robot pose whose camera (turret 0 looks backward) faces the red audience CELL from about 1.1 m. */
    private static final double RX = FieldConfig.HIVE_RED_CENTER_X_M - QbConfig.Limelight.LENS_CAD_Y_M;
    private static final double RY = MID - FieldConfig.HIVE_TAG_ROW_UP_OUT_M - 1.1
            - (QbConfig.Turret.AXIS_X_M + QbConfig.Limelight.LENS_CAD_X_M) * -1.0;
    private static final double RH = -StrictMath.PI / 2.0;

    private static SimWorld world(double x, double y, double h) {
        SimWorld w = new SimWorld(new SimWorld.Options().seed(12).spread(false).tags(true).start(x, y, h));
        TagCamera c = w.tagCamera;
        c.cornerSigmaPx = 0.0;
        c.blurPxPerRadPerS = 0.0;
        c.latencySigmaMs = 0.0;
        c.frameDropP = 0.0;
        return w;
    }

    /** The hand-built camera: lens position and the forward, left, and up unit vectors after the roll. */
    private static final class HandCamera {
        final double[] lens = new double[3];
        final double[] fwd = new double[3];
        final double[] left = new double[3];
        final double[] up = new double[3];
        final double f = 320.0 / StrictMath.tan(StrictMath.toRadians(54.5 / 2.0));
        /** The image center: 320, 240 for the raw rolled image; 240, 320 for the portrait image turned upright. */
        final double cx;
        final double cy;

        HandCamera(TagCamera cam, double x, double y, double theta, double psi, double lift) {
            boolean upright = cam.uprightImage;
            cx = upright ? 240.0 : 320.0;
            cy = upright ? 320.0 : 240.0;
            double ox = QbConfig.Turret.AXIS_X_M + StrictMath.cos(psi) * cam.lensX - StrictMath.sin(psi) * cam.lensY;
            double oy = QbConfig.Turret.AXIS_Y_M + StrictMath.sin(psi) * cam.lensX + StrictMath.cos(psi) * cam.lensY;
            lens[0] = x + StrictMath.cos(theta) * ox - StrictMath.sin(theta) * oy;
            lens[1] = y + StrictMath.sin(theta) * ox + StrictMath.cos(theta) * oy;
            lens[2] = cam.lensZ + lift;
            double yaw = theta + StrictMath.PI + psi;
            double pitch = QbConfig.Limelight.PITCH_RAD;
            double roll = upright ? 0.0 : QbConfig.Limelight.ROLL_RAD; // the UI turns the image upright (rho = 0)
            double[] f0 = {StrictMath.cos(yaw) * StrictMath.cos(pitch), StrictMath.sin(yaw) * StrictMath.cos(pitch),
                    StrictMath.sin(pitch)};
            double[] l0 = {-StrictMath.sin(yaw), StrictMath.cos(yaw), 0.0};
            double[] u0 = {f0[1] * l0[2] - f0[2] * l0[1], f0[2] * l0[0] - f0[0] * l0[2], f0[0] * l0[1] - f0[1] * l0[0]};
            for (int i = 0; i < 3; i++) {
                fwd[i] = f0[i];
                left[i] = StrictMath.cos(roll) * l0[i] + StrictMath.sin(roll) * u0[i];
                up[i] = -StrictMath.sin(roll) * l0[i] + StrictMath.cos(roll) * u0[i];
            }
        }

        /** {px, py, txDeg, tyDeg} of a field point. */
        double[] see(double[] p) {
            double[] d = {p[0] - lens[0], p[1] - lens[1], p[2] - lens[2]};
            double vx = dot(d, fwd);
            double vy = dot(d, left);
            double vz = dot(d, up);
            double tx = StrictMath.atan2(-vy, vx);
            double ty = StrictMath.atan2(vz, vx);
            return new double[]{cx + f * StrictMath.tan(tx), cy - f * StrictMath.tan(ty), StrictMath.toDegrees(tx),
                    StrictMath.toDegrees(ty)};
        }

        static double dot(double[] a, double[] b) {
            return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        }
    }

    /** Tag {@code id}'s center and corners, from the 8.1 rule written out here (AUD UP, red audience CELL). */
    private static double[][] redAudienceTag(int id) {
        int slot = id - FieldConfig.TAG_ID_FIRST_RED_AUDIENCE;
        double along = slot == 0 ? -FieldConfig.TAG_OFFSET_ALONG_OUTER_M : slot == 1
                ? -FieldConfig.TAG_OFFSET_ALONG_INNER_M : slot == 2 ? FieldConfig.TAG_OFFSET_ALONG_INNER_M
                : FieldConfig.TAG_OFFSET_ALONG_OUTER_M;
        double cx = FieldConfig.HIVE_RED_CENTER_X_M + along;
        double cy = MID - FieldConfig.HIVE_TAG_ROW_UP_OUT_M;
        double cz = FieldConfig.HIVE_TAG_ROW_UP_Z_M;
        double h = 3.25 * 0.0254 / 2.0;            // Competition Manual TU13 9.9
        // The face leans toward the audience by the tilt: corners in the plant's order.
        double sn = StrictMath.sin(FieldConfig.HIVE_TAG_FACE_TILT_RAD);
        double cs = StrictMath.cos(FieldConfig.HIVE_TAG_FACE_TILT_RAD);
        double[][] out = new double[5][];
        out[0] = new double[]{cx, cy, cz};
        double[][] signs = {{-h, -h}, {h, -h}, {h, h}, {-h, h}};
        for (int c = 0; c < 4; c++) {
            // b = n x a with n = (0, -sn, -cs), a = (1, 0, 0): b = (0, -cs, sn).
            out[c + 1] = new double[]{cx + signs[c][0], cy - cs * signs[c][1], cz + sn * signs[c][1]};
        }
        return out;
    }

    private static int indexOf(LimelightInputs in, int id) {
        for (int i = 0; i < in.tagCount; i++) {
            if (in.tagId[i] == id) {
                return i;
            }
        }
        return -1;
    }

    @Test
    public void projectedCornersAndNoCrosshairAnglesMatchAHandBuiltCamera() {
        handBuilt(true);  // the portrait image turned upright by the Limelight UI (the robot's CameraChain, rho = 0)
        handBuilt(false); // the raw image of the 90 deg mount
    }

    private void handBuilt(boolean upright) {
        SimWorld w = world(RX, RY, RH);
        w.tagCamera.uprightImage = upright;
        w.advanceToNs(1_000_000_000L);
        LimelightInputs in = new LimelightInputs();
        w.tagCamera.read(w.nowNs(), 0, in);
        assertTrue(in.connected);
        assertTrue("tags in view", in.valid);
        HandCamera cam = new HandCamera(w.tagCamera, RX, RY, RH, 0.0, 0.0);
        for (int id = FieldConfig.TAG_ID_FIRST_RED_AUDIENCE; id < FieldConfig.TAG_ID_FIRST_RED_AUDIENCE + 4; id++) {
            int i = indexOf(in, id);
            assertTrue("tag " + id + " seen", i >= 0);
            double[][] tag = redAudienceTag(id);
            double[] center = cam.see(tag[0]);
            assertEquals("txNc of " + id, center[2], in.txNcDeg[i], 1e-6);
            assertEquals("tyNc of " + id, center[3], in.tyNcDeg[i], 1e-6);
            assertEquals("no crosshair offset: tx = txNc", in.txNcDeg[i], in.txDeg[i], 0.0);
            for (int c = 0; c < 4; c++) {
                double[] px = cam.see(tag[c + 1]);
                assertEquals("corner x " + c + " of " + id, px[0], in.cornerX[4 * i + c], 1e-6);
                assertEquals("corner y " + c + " of " + id, px[1], in.cornerY[4 * i + c], 1e-6);
            }
            assertTrue(in.taPct[i] > 0.0);
        }
    }

    @Test
    public void crosshairOffsetMovesOnlyTxTy() {
        SimWorld w = world(RX, RY, RH);
        w.tagCamera.crosshairXDeg = 1.5;
        w.tagCamera.crosshairYDeg = -0.7;
        w.advanceToNs(1_000_000_000L);
        LimelightInputs in = new LimelightInputs();
        w.tagCamera.read(w.nowNs(), 0, in);
        assertTrue(in.tagCount > 0);
        for (int i = 0; i < in.tagCount; i++) {
            assertEquals(in.txNcDeg[i] - 1.5, in.txDeg[i], 1e-12);
            assertEquals(in.tyNcDeg[i] + 0.7, in.tyDeg[i], 1e-12);
        }
    }

    @Test
    public void latencyFieldsHubStampAndFrameKeyLineUp() {
        SimWorld w = world(RX, RY, RH);
        w.advanceToNs(1_000_000_000L);
        LimelightInputs in = new LimelightInputs();
        w.tagCamera.read(w.nowNs(), 0, in);
        // 50 fps, 25 ms latency: frame 48 (captured at 960 ms) is the newest arrived at 1000 ms.
        long captureNs = in.hubStampNs - (long) StrictMath.rint((in.captureLatencyMs + in.targetingLatencyMs) * 1e6);
        assertEquals(960_000_000L, captureNs);
        assertEquals(960_000_000L, w.tagCamera.truthCaptureNs);
        assertEquals(25.0, in.captureLatencyMs + in.targetingLatencyMs, 1e-9);
        assertEquals(15.0, in.stalenessMs, 1e-9);
        assertEquals(1_000_000_000L, in.readNs);
        assertTrue("captured before it was read", captureNs < in.readNs);
        long key = in.frameKey;
        w.advanceToNs(1_004_000_000L);
        w.tagCamera.read(w.nowNs(), 0, in);
        assertEquals("the same frame until the next arrives", key, in.frameKey);
        w.advanceToNs(1_006_000_000L);
        w.tagCamera.read(w.nowNs(), 0, in);
        assertEquals("one key per frame", key + 1, in.frameKey);
    }

    @Test
    public void theFrameUsesThePoseAtCaptureTimeNotAtTheRead() {
        SimWorld w = world(RX, RY, RH);
        w.advanceToNs(500_000_000L);
        double v = 0.4;
        w.hand(v, 0.0, 0.0, 2.0, false);                   // straight ahead (robot -y) at 0.4 m/s from 0.5 s
        w.advanceToNs(1_200_000_000L);
        LimelightInputs in = new LimelightInputs();
        w.tagCamera.read(w.nowNs(), 0, in);
        long cap = w.tagCamera.truthCaptureNs;
        assertEquals(1_160_000_000L, cap);
        double moved = v * (cap - 500_000_000L) * 1e-9;
        double yCap = RY - moved;                           // heading -90 deg: forward is -y
        HandCamera atCapture = new HandCamera(w.tagCamera, RX, yCap, RH, 0.0, 0.0);
        int id = FieldConfig.TAG_ID_FIRST_RED_AUDIENCE + 1;
        int i = indexOf(in, id);
        assertTrue(i >= 0);
        double[] e = atCapture.see(redAudienceTag(id)[0]);
        assertEquals("the capture-time pose", e[2], in.txNcDeg[i], 1e-6);
        assertEquals(e[3], in.tyNcDeg[i], 1e-6);
        HandCamera atRead = new HandCamera(w.tagCamera, RX, w.chassis.yM, RH, 0.0, 0.0);
        double[] now = atRead.see(redAudienceTag(id)[0]);
        double off = Math.max(Math.abs(now[2] - in.txNcDeg[i]), Math.abs(now[3] - in.tyNcDeg[i]));
        assertTrue("not the read-time pose (16 mm later): " + off, off > 0.1);
    }

    @Test
    public void dropoutHoldsTheLastFrameAndARebootStartsTheKeysOver() {
        SimWorld w = world(RX, RY, RH);
        w.tagCamera.dropout(1.0, 1.5);
        w.tagCamera.reboot(2.0, 4.0);
        LimelightInputs in = new LimelightInputs();
        w.advanceToNs(1_200_000_000L);
        w.tagCamera.read(w.nowNs(), 0, in);
        long held = in.frameKey;
        assertEquals("the last frame before the dropout (captured at 980 ms)", 50, held);
        w.advanceToNs(1_450_000_000L);
        w.tagCamera.read(w.nowNs(), 0, in);
        assertEquals(held, in.frameKey);
        assertTrue("staleness grows", in.stalenessMs > 400.0);
        w.advanceToNs(1_600_000_000L);
        w.tagCamera.read(w.nowNs(), 0, in);
        assertTrue(in.frameKey > held);
        w.advanceToNs(3_000_000_000L);
        w.tagCamera.read(w.nowNs(), 0, in);
        assertFalse("rebooting: disconnected", in.connected);
        w.advanceToNs(4_010_000_000L);
        w.tagCamera.read(w.nowNs(), 0, in);
        assertTrue(in.connected);
        assertFalse("no frame since the reboot yet", in.valid);
        w.advanceToNs(4_100_000_000L);
        w.tagCamera.read(w.nowNs(), 0, in);
        assertTrue(in.valid);
        assertTrue("keys start over after a reboot: " + in.frameKey, in.frameKey < 10);
    }

    @Test
    public void aLatencySpikeShowsInTheLatencyFields() {
        SimWorld w = world(RX, RY, RH);
        w.tagCamera.latencySpike(1.0, 2.0, 150.0);
        LimelightInputs in = new LimelightInputs();
        w.advanceToNs(1_500_000_000L);
        w.tagCamera.read(w.nowNs(), 0, in);
        assertEquals(175.0, in.captureLatencyMs + in.targetingLatencyMs, 1e-9);
        long cap = in.hubStampNs - (long) StrictMath.rint((in.captureLatencyMs + in.targetingLatencyMs) * 1e6);
        assertEquals(w.tagCamera.truthCaptureNs, cap);
        assertTrue(in.readNs - cap > 150_000_000L);
    }

    @Test
    public void occludedFarAndEdgeOnTagsAreDropped() {
        SimWorld w = world(RX, RY, RH);
        // A partner robot between the lens and the CELL hides every tag.
        double lensY = RY + 0.0999;
        w.blockers().addBox(RX + 0.095, lensY + 0.5, 0.3, 0.05, 0.0, 0.0, 1.0, FieldBlockers.Kind.ROBOT);
        w.advanceToNs(1_000_000_000L);
        LimelightInputs in = new LimelightInputs();
        w.tagCamera.read(w.nowNs(), 0, in);
        assertEquals("occluded", -1, indexOf(in, FieldConfig.TAG_ID_FIRST_RED_AUDIENCE + 1));

        // Far away (over 3.5 m) or nearly edge-on: nothing.
        SimWorld far = world(RX, 0.3, RH);
        far.tagCamera.maxRangeM = 1.0;
        far.advanceToNs(1_000_000_000L);
        far.tagCamera.read(far.nowNs(), 0, in);
        assertEquals("too far", 0, in.tagCount);
        // From behind the leaning face, 0.6 m past the row and looking back at it: about 66 deg from its normal.
        double bx = FieldConfig.HIVE_RED_CENTER_X_M + QbConfig.Limelight.LENS_CAD_Y_M;
        double by = MID - FieldConfig.HIVE_TAG_ROW_UP_OUT_M + 0.6 - (QbConfig.Turret.AXIS_X_M + QbConfig.Limelight.LENS_CAD_X_M);
        SimWorld edge = world(bx, by, -RH);
        edge.tagCamera.edgeOnMaxDeg = 80.0;
        edge.advanceToNs(1_000_000_000L);
        edge.tagCamera.read(edge.nowNs(), 0, in);
        assertTrue("in view from there", indexOf(in, FieldConfig.TAG_ID_FIRST_RED_AUDIENCE + 1) >= 0);
        edge = world(bx, by, -RH);
        edge.tagCamera.edgeOnMaxDeg = 45.0;
        edge.advanceToNs(1_000_000_000L);
        edge.tagCamera.read(edge.nowNs(), 0, in);
        assertEquals("edge-on beyond 45 deg here", -1, indexOf(in, FieldConfig.TAG_ID_FIRST_RED_AUDIENCE + 1));
    }

    @Test
    public void aFastCameraTurnLosesTheDetections() {
        SimWorld w = world(RX, RY, RH);
        w.hand(0.0, 0.0, StrictMath.toRadians(240.0), 0.5, false);
        w.advanceToNs(300_000_000L);
        LimelightInputs in = new LimelightInputs();
        w.tagCamera.read(w.nowNs(), 0, in);
        assertEquals(0, in.tagCount);
        assertFalse(in.valid);
    }

    @Test
    public void framesTakenMidTipFlagTheMovingCell() {
        SimWorld w = world(RX, RY, RH);
        w.hives.tip(HivePlant.RED, 900_000_000L);
        w.advanceToNs(1_000_000_000L);                     // frame captured at 960 ms: mid-swing
        LimelightInputs in = new LimelightInputs();
        w.tagCamera.read(w.nowNs(), 0, in);
        assertTrue("truth flags a tag on the moving CELL", w.tagCamera.truthMovingMask != 0 || in.tagCount == 0);
        w.advanceToNs(4_000_000_000L);
        w.tagCamera.read(w.nowNs(), 0, in);
        assertEquals("settled", 0, w.tagCamera.truthMovingMask);
    }

    @Test
    public void theSimNeverCallsTheRobotsTagSolverOrCameraChain() {
        File dir = new File(SimFiles.projectRoot(), "TeamCode/src/test/java/org/firstinspires/ftc/teamcode/sim");
        List<String> bad = new ArrayList<>();
        String solver = "Tag" + "Solver";
        String chain = "Camera" + "Chain";
        for (File f : SimFiles.javaFiles(dir)) {
            if (f.getName().endsWith("Test.java")) {
                continue;
            }
            String code = SimFiles.code(SimFiles.read(f));
            if (code.contains(solver) || code.contains(chain)) {
                bad.add(f.getName());
            }
        }
        assertEquals(new ArrayList<String>(), bad);
    }
}
