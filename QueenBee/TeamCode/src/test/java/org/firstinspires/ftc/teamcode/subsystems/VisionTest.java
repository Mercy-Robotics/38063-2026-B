package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.kinetic.KineticPoseEstimator;

import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.junit.Test;

/**
 * LOCALIZATION.md 8.3 and ARCHITECTURE.md 21: frame keys, duplicates, missed frames, both capture-time forms with the
 * trim, the frame age, the tag size from the corners, and the estimator seam (built once, gates pushed by setters).
 */
public class VisionTest {
    private static final long MS = 1_000_000L;

    private static void frame(LimelightInputs in, long key, long hubNs, long readNs) {
        in.connected = true;
        in.frameKey = key;
        in.hubStampNs = hubNs;
        in.readNs = readNs;
        in.captureLatencyMs = 12.0;
        in.targetingLatencyMs = 8.0;
        in.stalenessMs = 5.0;
    }

    @Test
    public void captureTimeBothFormsAndTheTrim() {
        LimelightInputs in = new LimelightInputs();
        frame(in, 1, 1000 * MS, 1004 * MS);
        assertEquals(980 * MS, Vision.captureHubStampNs(in, 0));
        assertEquals((1004 - 25) * MS, Vision.captureStalenessNs(in, 0));
        assertEquals(983 * MS, Vision.captureHubStampNs(in, 3 * MS));
        Vision v = new Vision();
        v.setTimeSource(Vision.TIME_STALENESS, -2.0);
        v.update(in);
        assertEquals((1004 - 25 - 2) * MS, v.captureNs());
        assertEquals((980 - 2) * MS, v.captureAltNs());
        assertEquals((25 + 2) * MS, v.ageNs(in));
    }

    @Test
    public void duplicatesMissedFramesAndDisconnects() {
        LimelightInputs in = new LimelightInputs();
        Vision v = new Vision();
        long t = 1000 * MS;
        for (int k = 1; k <= 5; k++) {
            frame(in, k, t + k * 10 * MS, t + k * 10 * MS + 4 * MS);
            v.update(in);
            assertTrue(v.newFrame());
            v.update(in); // the next loop reads the same result
            assertTrue(v.duplicate());
            assertFalse(v.newFrame());
        }
        assertEquals(5, v.frames());
        assertEquals(5, v.duplicates());
        assertEquals(0, v.missed());
        frame(in, 9, t + 90 * MS, t + 94 * MS); // keys 6 to 8 never reached the loop (40 ms gap at 10 ms frames)
        v.update(in);
        assertEquals(3, v.missed());
        in.connected = false;
        v.update(in);
        assertFalse(v.newFrame());
        assertFalse(v.duplicate());
        v.clear();
        assertEquals(0, v.frames());
    }

    @Test
    public void tagSizeFromTheCorners() {
        LimelightInputs in = new LimelightInputs();
        assertTrue(Double.isNaN(Vision.tagSizePx(in, 0)));
        double[] xs = {10, 30, 30, 10};
        double[] ys = {5, 5, 25, 25};
        for (int c = 0; c < 4; c++) {
            in.cornerX[4 + c] = xs[c];
            in.cornerY[4 + c] = ys[c];
        }
        assertEquals(20.0, Vision.tagSizePx(in, 1), 1e-12);
    }

    @Test
    public void theEstimatorIsBuiltOnceAndConfiguredBySetters() {
        KineticPoseEstimator est = Vision.newEstimator(72.0, 30, 16);
        assertEquals("Fused", est.name());
        Vision.configure(est, KineticPoseEstimator.APPLY, 100, 12, 3, 90, 47, 118, 0.59, 0.003);
        est.addOdometry(0, 0, 0, 980_000_000L);
        est.addOdometry(0, 0, 0, 1_000_000_000L);
        // a tag outside 30 to 45 is refused by the estimator's allowed list
        est.visionTags(new int[] {12}, 1);
        int d = est.addVision(0.5, 0, 0, 990_000_000L, 1, 40, 1.0, 1, 1, 0.05);
        assertEquals(KineticPoseEstimator.TAG_NOT_ALLOWED, d);
    }
}
