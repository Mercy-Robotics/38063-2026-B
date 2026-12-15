package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.firstinspires.ftc.teamcode.math.Kalman3;
import org.junit.Test;

/**
 * LOCALIZATION.md 18.1: with odometry noise drawn from the same model the filter assumes (7.2) and position and heading
 * measurements with the R the filter is given, the mean NIS over 2000 updates is 0.8 to 1.2 times the measurement's
 * degrees of freedom.
 */
public class PoseUncertaintyConsistencyTest {
    private static final double K_ALONG = 0.015;
    private static final double K_CROSS = 0.010;
    private static final double K_TURN = 0.003;
    private static final double K_HEAD_DIST = 0.001;

    @Test
    public void meanNisMatchesTheDegreesOfFreedom() {
        Random rnd = new Random(42);
        Kalman3 k3 = new Kalman3();
        PoseUncertainty u = new PoseUncertainty(k3);
        u.setNoise(K_ALONG, K_CROSS, K_TURN, K_HEAD_DIST, 0, 0);
        u.setFloors(0, 0);
        RangeLayer rl = new RangeLayer(u, k3);
        RangeLayer.Gate open = new RangeLayer.Gate();
        open.set(Double.POSITIVE_INFINITY, RejectReason.NONE, Double.POSITIVE_INFINITY, RejectReason.NONE);
        UpdateRecord rec = new UpdateRecord();
        double tx = 1.0;
        double ty = 1.0;
        double th = 0.3;
        double ox = 0;
        double oy = 0;
        double oh = 0;
        rl.beginLoop(ox, oy, oh);
        rl.seed(tx, ty, th);
        u.resetDiagonal(0.01, 0.01, 0.01);
        double r = 0.006 * 0.006;
        double rh = 0.004 * 0.004;
        double sum1 = 0;
        int n1 = 0;
        double sum2 = 0;
        int n2 = 0;
        for (int k = 0; k < 20000 && (n1 < 2000 || n2 < 2000); k++) {
            // true motion in the robot frame, then odometry with noise per 7.2
            double ds = 0.02;
            double dth = 0.02 * Math.sin(k * 0.01);
            double along = ds + Math.sqrt(K_ALONG * K_ALONG * ds) * rnd.nextGaussian();
            double cross = Math.sqrt(K_CROSS * K_CROSS * ds) * rnd.nextGaussian();
            double turn = dth + Math.sqrt(K_TURN * K_TURN * Math.abs(dth) + K_HEAD_DIST * K_HEAD_DIST * ds)
                    * rnd.nextGaussian();
            tx += Math.cos(th) * ds;
            ty += Math.sin(th) * ds;
            th += dth;
            double dox = Math.cos(oh) * along - Math.sin(oh) * cross;
            double doy = Math.sin(oh) * along + Math.cos(oh) * cross;
            ox += dox;
            oy += doy;
            oh += turn;
            rl.beginLoop(ox, oy, oh);
            u.predict(dox, doy, turn, 0.02, 0, rl.offsetHeadingRad(), rl.bestH());
            if (k % 5 == 0) {
                // a position row (x, then y) and a heading row, alternately
                int row = (k / 5) % 3;
                if (row == 0) {
                    rl.update1(tx + 0.006 * rnd.nextGaussian(), rl.bestX(), 1, 0, 0, r, open, rec);
                } else if (row == 1) {
                    rl.update1(ty + 0.006 * rnd.nextGaussian(), rl.bestY(), 0, 1, 0, r, open, rec);
                } else {
                    double z = th + 0.004 * rnd.nextGaussian();
                    rl.update1(org.firstinspires.ftc.teamcode.math.Angles.normalize(z - rl.bestH()), 0, 0, 0, 1, rh,
                            open, rec);
                }
                if (k > 200) {
                    sum1 += rec.d2;
                    n1++;
                }
            }
            if (k % 7 == 3 && k > 200) {
                double[] r4 = {r, 0, 0, r};
                double nx = tx + 0.006 * rnd.nextGaussian() - rl.bestX();
                double ny = ty + 0.006 * rnd.nextGaussian() - rl.bestY();
                rl.update2(nx, ny, r4, 0, 0, open, rec);
                sum2 += rec.d2;
                n2++;
            }
        }
        double nis1 = sum1 / n1;
        double nis2 = sum2 / n2;
        assertTrue("1-dof mean NIS " + nis1, nis1 >= 0.8 && nis1 <= 1.2);
        assertTrue("2-dof mean NIS " + nis2, nis2 >= 1.6 && nis2 <= 2.4);
    }
}
