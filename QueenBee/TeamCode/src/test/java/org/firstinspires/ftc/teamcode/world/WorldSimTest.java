package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Locale;
import java.util.SplittableRandom;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.ball.FieldBalls;
import org.firstinspires.ftc.teamcode.sim.perception.GeometricWebcam;
import org.firstinspires.ftc.teamcode.sim.perception.ScriptedArena;
import org.firstinspires.ftc.teamcode.sim.world.SimAgent;
import org.junit.Test;

/**
 * Lane B acceptance in the sim (AUTONOMY.md 15 P1 to P3), the camera re-pitched to 25 deg down, the sim webcam with its
 * default errors (pixel noise, pitch jitter, misses, seeded false blobs, 70 ms latency, 30 fps): the GARDEN line and a
 * spill cluster are found at 0.5 to 2.3 m; balls within 2.3 m and in view are tracked with at least 90 % recall and at
 * most 1 false track per 10 s; position error at about 2 m is at most 0.11 m; robot tracks stay within 0.2 m while in
 * view and get their kind from the sign color when a sign is in view (UNKNOWN otherwise, never wrong); a FLOWER check reads a drained FLOWER as RELEASED.
 */
public class WorldSimTest {
    private static final double SPILL_X = FieldConfig.HIVE_RED_CENTER_X_M;
    private static final double SPILL_Y = FieldConfig.FIELD_SIZE_M / 2.0 - 30.5 * 0.0254;

    private static int near(WorldView v, double x, double y, double r, BallKind k) {
        int best = -1;
        double b = r * r;
        for (int i = 0; i < v.ballCount(); i++) {
            if (k != null && v.ballKind(i) != k) {
                continue;
            }
            double ex = v.ballXM(i) - x;
            double ey = v.ballYM(i) - y;
            if (ex * ex + ey * ey <= b) {
                b = ex * ex + ey * ey;
                best = i;
            }
        }
        return best;
    }

    @Test
    public void findsTheGardenLineAndASpillCluster() {
        WorldBench b = new WorldBench(Alliance.RED, 21, 25.0, new GeometricWebcam.Options(), PartnerPreset.P1_LEAVE_PARK);
        BallWorld bw = b.sim.balls();
        FieldBalls.garden(bw, Alliance.RED);
        // A spill under the red HIVE's audience side: 6 POLLEN and 2 red NECTAR scattered over 0.3 m.
        SplittableRandom rng = new SplittableRandom(5);
        double[] sx = new double[8];
        double[] sy = new double[8];
        for (int k = 0; k < 8; k++) {
            double a = rng.nextDouble() * 2 * Math.PI;
            double rr = 0.08 + 0.22 * rng.nextDouble();
            sx[k] = SPILL_X + rr * Math.cos(a);
            sy[k] = SPILL_Y + rr * Math.sin(a);
            bw.spawn(k < 6 ? Ball.POLLEN : Ball.NECTAR, Alliance.RED, sx[k], sy[k]);
        }
        b.start(MatchInputs.Kind.TELEOP);

        // 1.1 m from the GARDEN, facing the audience wall.
        b.place(0.30, 1.10, -Math.PI / 2.0);
        b.run(1.0);
        WorldView v = b.model.view();
        int seen = 0;
        double d = FieldConfig.PIECE_POLLEN_DIAMETER_M;
        for (int k = 0; k < 4; k++) {
            double gx = FieldConfig.ZONE_GARDEN_RED_X_MIN_M + d / 2 + k * d;
            double gy = FieldConfig.ZONE_GARDEN_RED_Y_MIN_M + d / 2;
            int i = near(v, gx, gy, 0.08, BallKind.POLLEN);
            if (i >= 0 && v.ballSource(i) != WorldView.SOURCE_SEEN) {
                seen++;
            }
        }
        assertEquals("the GARDEN line (as a wall row or its prior confirmed)", 4, seen);

        // 1.0 to 2.0 m from the spill, facing it from the red wall side.
        b.place(SPILL_X - 1.4, SPILL_Y + 0.1, 0.0);
        b.run(1.5);
        int found = 0;
        double err = 0.0;
        for (int k = 0; k < 8; k++) {
            int i = near(v, sx[k], sy[k], 0.12, k < 6 ? BallKind.POLLEN : BallKind.NECTAR_RED);
            if (i >= 0) {
                found++;
                err += Math.hypot(v.ballXM(i) - sx[k], v.ballYM(i) - sy[k]);
            }
        }
        System.out.printf(Locale.ROOT, "WORLD spill: %d of 8 found, mean error %.3f m%n", found, err / Math.max(1, found));
        assertTrue("at least 7 of the 8 spill balls", found >= 7);
    }

    @Test
    public void ballAcceptanceAtTwentyFiveDegrees() {
        WorldBench b = new WorldBench(Alliance.RED, 31, 25.0, new GeometricWebcam.Options(), PartnerPreset.P1_LEAVE_PARK);
        BallWorld bw = b.sim.balls();
        scatterOffPath(bw, 77, 16);
        b.start(MatchInputs.Kind.TELEOP);
        CameraModel cam = b.camera;
        double[] uv = new double[2];
        double[] lens = new double[2];
        int[] inViewLoops = new int[bw.size()];
        long recallNum = 0;
        long recallDen = 0;
        int falseOnsets = 0;
        int lastFalse = 0;
        double[] err2m = new double[20_000];
        int nErr = 0;
        double t = 0.0;
        double seconds = 60.0;
        int loops = (int) (seconds / 0.02);
        for (int k = 0; k < loops; k++) {
            // A slow lap of the red half: an ellipse, heading along it, 0.5 m/s.
            double s = 0.5 * t / 1.0;
            double cx = 0.95;
            double cy = 1.7;
            double ax = 0.55;
            double ay = 1.1;
            double ang = s / 0.85;
            double x = cx + ax * Math.cos(ang);
            double y = cy + ay * Math.sin(ang);
            double h = Math.atan2(ay * Math.cos(ang), -ax * Math.sin(ang));
            long tNs = b.sim.nowNs() + WorldBench.PERIOD_NS;
            b.sim.advanceToNs(tNs);
            b.sim.chassis.place(x, y, h);
            b.sim.chassis.omegaRadPerS = 0.5 / 0.85 * 0.8;
            b.stepAt(tNs);
            t += 0.02;

            WorldView v = b.model.view();
            double cs = Math.cos(h);
            double sn = Math.sin(h);
            cam.lensCs(x, y, cs, sn, lens);
            for (int i = 0; i < bw.size(); i++) {
                Ball ball = bw.ball(i);
                boolean visible = ball.where == Ball.Where.FLOOR
                        && cam.floorToPixelCs(ball.x, ball.y, ball.radius(), x, y, cs, sn, uv)
                        && CameraModel.inImage(uv[0], uv[1], 8.0)
                        && Math.hypot(ball.x - lens[0], ball.y - lens[1]) <= 2.3;
                inViewLoops[i] = visible ? inViewLoops[i] + 1 : 0;
                if (inViewLoops[i] >= 15) { // in view 0.3 s: two frames after the latency with margin
                    recallDen++;
                    BallKind kind = ball.piece == Ball.POLLEN ? BallKind.POLLEN
                            : ball.color == Alliance.RED ? BallKind.NECTAR_RED : BallKind.NECTAR_BLUE;
                    int j = near(v, ball.x, ball.y, 0.15, kind);
                    if (j >= 0) {
                        recallNum++;
                        double range = Math.hypot(ball.x - lens[0], ball.y - lens[1]);
                        if (range >= 1.8 && range <= 2.3 && nErr < err2m.length) {
                            err2m[nErr++] = Math.hypot(v.ballXM(j) - ball.x, v.ballYM(j) - ball.y);
                        }
                    }
                }
            }
            int falseNow = 0;
            for (int j = 0; j < v.ballCount(); j++) {
                if (v.ballSource(j) != WorldView.SOURCE_SEEN && v.ballSource(j) != WorldView.SOURCE_PRIOR_WALL_ROW) {
                    continue;
                }
                boolean truth = false;
                for (int i = 0; i < bw.size() && !truth; i++) {
                    Ball ball = bw.ball(i);
                    truth = ball.where == Ball.Where.FLOOR && Math.hypot(ball.x - v.ballXM(j), ball.y - v.ballYM(j)) < 0.25;
                }
                if (!truth) {
                    falseNow++;
                }
            }
            if (falseNow > lastFalse) {
                falseOnsets += falseNow - lastFalse;
                System.out.printf(Locale.ROOT, "WORLD false track onset at %.2f s (robot %.2f, %.2f)%n", t, x, y);
            }
            lastFalse = falseNow;
        }
        double recall = recallDen > 0 ? (double) recallNum / recallDen : 0.0;
        Arrays.sort(err2m, 0, nErr);
        double mean = 0.0;
        for (int i = 0; i < nErr; i++) {
            mean += err2m[i];
        }
        mean /= Math.max(1, nErr);
        double p90 = nErr > 0 ? err2m[(int) (0.9 * (nErr - 1))] : 0.0;
        System.out.printf(Locale.ROOT,
                "WORLD balls: recall %.3f (%d samples), false tracks %d in %.0f s, error at 1.8-2.3 m mean %.3f p90 %.3f (%d)%n",
                recall, recallDen, falseOnsets, seconds, mean, p90, nErr);
        assertTrue("samples", recallDen > 1000);
        assertTrue("recall " + recall, recall >= 0.90);
        assertTrue("false tracks " + falseOnsets, falseOnsets <= seconds / 10.0);
        assertTrue("error at 2 m " + mean, nErr > 50 && mean <= 0.11);
    }

    /** Lap path of {@link #ballAcceptanceAtTwentyFiveDegrees}: an ellipse on the red half. */
    private static double pathDistance(double px, double py) {
        double best = Double.POSITIVE_INFINITY;
        for (int k = 0; k < 360; k++) {
            double a = Math.toRadians(k);
            best = Math.min(best, Math.hypot(px - (0.95 + 0.55 * Math.cos(a)), py - (1.7 + 1.1 * Math.sin(a))));
        }
        return best;
    }

    /**
     * {@code n} balls (POLLEN and both NECTARs) on the red half, at least 0.45 m from the lap path (the robot never
     * touches them, so the truth stays put) and off the HIVE frame and the FLOWERs. Seeded.
     */
    private static void scatterOffPath(BallWorld bw, long seed, int n) {
        SplittableRandom rng = new SplittableRandom(seed);
        int placed = 0;
        while (placed < n) {
            double px = 0.12 + rng.nextDouble() * 1.6;
            double py = 0.12 + rng.nextDouble() * 3.4;
            if (pathDistance(px, py) < 0.45
                    || org.firstinspires.ftc.teamcode.perception.StaticMap.inHiveFootprint(px, py, 0.1)
                    || org.firstinspires.ftc.teamcode.perception.StaticMap.nearFlower(px, py, 0.15)) {
                continue;
            }
            int kind = placed % 4;
            bw.spawn(kind < 2 ? Ball.POLLEN : Ball.NECTAR, kind == 3 ? Alliance.BLUE : Alliance.RED, px, py);
            placed++;
        }
    }

    @Test
    public void robotTracksStayOnTheRobotsWhileInView() {
        WorldBench b = new WorldBench(Alliance.RED, 41, 25.0, new GeometricWebcam.Options(), PartnerPreset.P1_LEAVE_PARK);
        ScriptedArena arena = new ScriptedArena();
        // Clear of the HIVE frame (its base bars hide what stands inside): a still partner, an opponent pacing.
        arena.add(true, true, 1.3, 0.35, 0.0, 0.0, 0, 0, 3.6, 3.6);
        arena.add(false, false, 2.4, 0.45, 0.0, 0.3, 2.4, 0.45, 2.4, 1.0);
        b.sim.arena = arena;
        b.start(MatchInputs.Kind.TELEOP);
        CameraModel cam = b.camera;
        double[] uv = new double[2];
        double[] lens = new double[2];
        int[] inView = new int[2];
        long samples = 0;
        long within = 0;
        long kindRight = 0;
        long kindWrong = 0;
        long nearSamples = 0;
        long nearRight = 0;
        double errSum = 0.0;
        // The robot turns slowly in place at the field center of the red half, sweeping both agents.
        double x = 0.45;
        double y = 0.85;
        for (int k = 0; k < 1500; k++) {
            double h = -0.35 + 0.3 * Math.sin(k * 0.02 * 0.25);
            long tNs = b.sim.nowNs() + WorldBench.PERIOD_NS;
            b.sim.advanceToNs(tNs);
            b.sim.chassis.place(x, y, h);
            b.stepAt(tNs);
            WorldView v = b.model.view();
            double cs = Math.cos(h);
            double sn = Math.sin(h);
            cam.lensCs(x, y, cs, sn, lens);
            for (int a = 0; a < 2; a++) {
                SimAgent ag = arena.agent(a);
                boolean vis = cam.floorToPixelCs(ag.xM, ag.yM, 0.0, x, y, cs, sn, uv)
                        && CameraModel.inImage(uv[0], uv[1], 20.0)
                        && Math.hypot(ag.xM - lens[0], ag.yM - lens[1]) < 2.4;
                inView[a] = vis ? inView[a] + 1 : 0;
                if (inView[a] < 25) {
                    continue;
                }
                samples++;
                double best = Double.POSITIVE_INFINITY;
                int bj = -1;
                for (int j = 0; j < v.robotCount(); j++) {
                    double e = Math.hypot(v.robotXM(j) - ag.xM, v.robotYM(j) - ag.yM);
                    if (e < best) {
                        best = e;
                        bj = j;
                    }
                }
                if (best <= 0.2) {
                    within++;
                    errSum += best;
                    TrackKind want = ag.red ? TrackKind.PARTNER : TrackKind.OPPONENT;
                    TrackKind got = v.robotKind(bj);
                    if (got == want) {
                        kindRight++;
                    } else if (got != TrackKind.UNKNOWN) {
                        kindWrong++;
                    }
                    // The signs (about 0.2 m up [est]) leave the top of a 25 deg view on far robots.
                    if (Math.hypot(ag.xM - lens[0], ag.yM - lens[1]) < 1.0) {
                        nearSamples++;
                        if (got == want) {
                            nearRight++;
                        }
                    }
                }
            }
        }
        double share = samples > 0 ? (double) within / samples : 0.0;
        System.out.printf(Locale.ROOT, "WORLD robots: %d samples, %.3f within 0.2 m (mean %.3f m), kind right %.3f%n",
                samples, share, errSum / Math.max(1, within), within > 0 ? (double) kindRight / within : 0.0);
        assertTrue("samples", samples > 200);
        assertTrue("within 0.2 m share " + share, share >= 0.9);
        System.out.printf(Locale.ROOT, "WORLD robot kinds: wrong %d, near %d right of %d%n", kindWrong, nearRight,
                nearSamples);
        assertEquals("a kind is never wrong (UNKNOWN when no sign is seen)", 0L, kindWrong);
        assertTrue("near robots", nearSamples > 100 && nearRight >= 0.9 * nearSamples);
    }

    @Test
    public void aFlowerCheckReadsADrainedFlowerAsReleased() {
        WorldBench b = new WorldBench(Alliance.RED, 51, 25.0, new GeometricWebcam.Options(), PartnerPreset.P1_LEAVE_PARK);
        b.sim.balls().drain().pollen[1] = 0; // the rear FLOWER, emptied by someone else
        b.start(MatchInputs.Kind.TELEOP);
        // 0.9 m out from the rear FLOWER, facing it.
        b.place(FieldConfig.FLOWER_REAR_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_Y_M - 0.9, Math.PI / 2.0);
        b.run(1.0);
        WorldView v = b.model.view();
        assertEquals(FlowerState.RELEASED, v.flowerState(WorldView.FLOWER_OUR_REAR));
        assertTrue(v.flowerFresh(WorldView.FLOWER_OUR_REAR));
        // A full one reads as "at least the slots in view" and stays FULL.
        assertEquals(FlowerState.FULL, v.flowerState(WorldView.FLOWER_OUR_WALL));
    }
}
