package org.firstinspires.ftc.shared.fieldmath.analyze;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.Test;

/**
 * FL-10's tag solve on synthetic views (M2-PLAN.md 1.1 and 5.3): known tags and a known mount, the views built with the
 * inverse model. Every number is synthetic and round (tag rows at 400 mm out, 1200 and 900 mm up), never a field
 * dimension.
 */
public class TagSolveTest {
    /** The true mount; the taped one is off in yaw, forward, and left. Height and pitch are taped correctly (G9). */
    static final TagSolve.Mount TRUE_MOUNT = new TagSolve.Mount(150, -30, 250, 15, 0, 2.0);
    static final TagSolve.Mount TAPED = new TagSolve.Mount(140, -20, 250, 15, 0, 0.0);

    /** Synthetic tags: HIVE-frame centers (mm) per state. In audUp the audience CELL (y below 0) is raised. */
    static double[][] tags(String state) {
        boolean aud = state.equals("audUp");
        double s = aud ? -1 : 1;
        double z = 1200;
        return new double[][]{{-180, s * 400, z}, {-60, s * 400, z}, {60, s * 400, z}, {180, s * 400, z}};
    }

    static int id(String state, int i) {
        return (state.equals("audUp") ? 10 : 20) + i;
    }

    /**
     * Views of every tag from 12 poses on the raised CELL's side. With {@code turn} the heading varies by pose (so the
     * offsets are observable); without it every pose faces the HIVE squarely (the runbook's poses).
     */
    static List<TagSolve.View> views(boolean turn, double noiseMm, int frames, long seed) {
        Random rnd = new Random(seed);
        List<TagSolve.View> out = new ArrayList<TagSolve.View>();
        for (String state : new String[]{"audUp", "rearUp"}) {
            double side = state.equals("audUp") ? -1 : 1;
            double[][] t = tags(state);
            int pose = 0;
            for (double dist : new double[]{1000, 1500, 2000, 2500}) {
                for (double dx : new double[]{-600, 0, 600}) {
                    pose++;
                    double facing = side < 0 ? 90 : 270;
                    double heading = facing + (turn ? (pose % 3 - 1) * 20 : 0);
                    for (int f = 0; f < frames; f++) {
                        for (int i = 0; i < t.length; i++) {
                            double[] c = TagSolve.cameraSpace(t[i], dx, side * dist, heading, TRUE_MOUNT);
                            out.add(new TagSolve.View("red", state, pose, id(state, i), dx, side * dist, heading,
                                    c[0] + noiseMm / 1000.0 * rnd.nextGaussian(),
                                    c[1] + noiseMm / 1000.0 * rnd.nextGaussian(),
                                    c[2] + noiseMm / 1000.0 * rnd.nextGaussian(), 0, 0, 0));
                        }
                    }
                }
            }
        }
        return out;
    }

    @Test
    public void forwardAndInverseModelsAgree() {
        double[] p = {123, -456, 789};
        double[] c = TagSolve.cameraSpace(p, 100, -2000, 80, TRUE_MOUNT);
        TagSolve.View v = new TagSolve.View("red", "audUp", 1, 1, 100, -2000, 80, c[0], c[1], c[2], 0, 0, 0);
        double[] back = TagSolve.tagPoint(v, TRUE_MOUNT);
        for (int a = 0; a < 3; a++) {
            assertEquals(p[a], back[a], 1e-9);
        }
        // Camera space: x right, y down, z out of the lens. A point straight ahead of a level camera has only z.
        TagSolve.Mount level = new TagSolve.Mount(0, 0, 500, 0, 0, 0);
        double[] ahead = TagSolve.cameraSpace(new double[]{1000, 0, 500}, 0, 0, 0, level);
        assertEquals(0, ahead[0], 1e-12);
        assertEquals(0, ahead[1], 1e-12);
        assertEquals(1.0, ahead[2], 1e-12);
        double[] right = TagSolve.cameraSpace(new double[]{1000, -100, 400}, 0, 0, 0, level);
        assertEquals(0.1, right[0], 1e-12);
        assertEquals(0.1, right[1], 1e-12);
    }

    @Test
    public void noiseFreeViewsRecoverTagsAndMount() {
        TagSolve.Result r = TagSolve.solve(views(true, 0, 1, 1), TAPED);
        assertTrue(r.yawSolved && r.forwardSolved && r.leftSolved);
        assertEquals(TRUE_MOUNT.yawDeg, r.mount.yawDeg, 0.01);
        assertEquals(TRUE_MOUNT.forwardMm, r.mount.forwardMm, 0.1);
        assertEquals(TRUE_MOUNT.leftMm, r.mount.leftMm, 0.1);
        assertEquals(TRUE_MOUNT.upMm, r.mount.upMm, 0);
        assertEquals(8, r.tags.size());
        for (String state : new String[]{"audUp", "rearUp"}) {
            double[][] t = tags(state);
            for (int i = 0; i < t.length; i++) {
                TagSolve.Tag tag = r.tag("red", state, id(state, i));
                assertNotNull(tag);
                assertEquals(t[i][0], tag.xMm, 0.1);
                assertEquals(t[i][1], tag.yMm, 0.1);
                assertEquals(t[i][2], tag.zMm, 0.1);
                assertEquals(400, tag.outMm(), 0.1);
                assertEquals(12, tag.views);
                assertEquals(0, tag.residualMm, 0.1);
                assertEquals(state.equals("audUp") ? "aud" : "rear", tag.cell());
            }
        }
    }

    @Test
    public void squarePosesSolveTheYawAndKeepTheTapedOffsets() {
        TagSolve.Result r = TagSolve.solve(views(false, 0, 1, 1), TAPED);
        assertTrue(r.yawSolved);
        assertFalse(r.forwardSolved);
        assertFalse(r.leftSolved);
        assertEquals(TRUE_MOUNT.yawDeg, r.mount.yawDeg, 0.01);
        assertEquals(TAPED.forwardMm, r.mount.forwardMm, 1e-9);
        assertEquals(TAPED.leftMm, r.mount.leftMm, 1e-9);
        // The offset error moves every tag the same way (the tape check catches it); the spread is still zero.
        for (TagSolve.Tag tag : r.tags) {
            assertEquals(0, tag.residualMm, 0.1);
        }
    }

    @Test
    public void twoMillimeterNoiseStaysWithinTwoMillimeters() {
        TagSolve.Result r = TagSolve.solve(views(true, 2.0, 20, 7), TAPED);
        assertEquals(TRUE_MOUNT.yawDeg, r.mount.yawDeg, 0.1);
        for (String state : new String[]{"audUp", "rearUp"}) {
            double[][] t = tags(state);
            for (int i = 0; i < t.length; i++) {
                TagSolve.Tag tag = r.tag("red", state, id(state, i));
                double d = Math.sqrt(TagSolve.dist2(new double[]{tag.xMm, tag.yMm, tag.zMm}, t[i]));
                assertTrue("tag " + tag.id + " off by " + d + " mm", d < 2.0);
                assertEquals(240, tag.views);
            }
        }
    }

    @Test
    public void anOutlierFrameDoesNotMoveTheMean() {
        List<TagSolve.View> v = views(true, 0, 1, 1);
        TagSolve.View a = v.get(0);
        v.add(new TagSolve.View(a.hive, a.state, a.pose, a.id, a.dxMm, a.dyMm, a.headingDeg, a.camX + 0.5, a.camY,
                a.camZ, 0, 0, 0));
        TagSolve.Result r = TagSolve.solve(v, TAPED);
        TagSolve.Tag tag = r.tag(a.hive, a.state, a.id);
        assertEquals(13, tag.views);
        assertEquals(12, tag.used);
        assertEquals(tags(a.state)[0][0], tag.xMm, 0.1);
    }

    @Test
    public void normalPitchFollowsTheCameraPitch() {
        // A tag facing a camera pitched up 15 deg faces 15 deg down.
        double[] c = TagSolve.cameraSpace(new double[]{0, -1500, 1200}, 0, -2500, 90, TRUE_MOUNT);
        TagSolve.View v = new TagSolve.View("red", "audUp", 1, 1, 0, -2500, 90, c[0], c[1], c[2], 0, 0, 0);
        assertEquals(-15.0, TagSolve.normalPitchDeg(v, new TagSolve.Mount(150, -30, 250, 15, 0, 0)), 1e-9);
    }

    @Test
    public void pseudoSolveDropsAnUnseenDirection() {
        boolean[] seen = new boolean[3];
        double[] x = TagSolve.pseudoSolve(new double[][]{{4, 0, 0}, {0, 0, 0}, {0, 0, 1}}, new double[]{8, 5, 3}, seen);
        assertEquals(2, x[0], 1e-12);
        assertEquals(0, x[1], 1e-12);
        assertEquals(3, x[2], 1e-12);
        assertTrue(seen[0]);
        assertFalse(seen[1]);
        assertTrue(seen[2]);
    }
}
