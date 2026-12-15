package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.math.Angles;
import org.firstinspires.ftc.teamcode.math.Kalman3;

/**
 * The tag solve (LOCALIZATION.md 8.5): a small least-squares fit of the robot pose to the tags' no-crosshair image
 * angles, through {@link CameraChain} at the capture-time turret angle and lift height.
 *
 * <pre>
 * unknowns:  q = (x, y, theta, dphi), from the predicted pose at t_cap and dphi = 0
 * minimize:  sum_i [(tx_i - tx_hat_i)^2 + (ty_i - ty_hat_i)^2] / sigma_i^2 + (dphi / SIGMA_PITCH)^2
 *            [+ ((theta - theta_pred) / sigma_theta_pred)^2 in XY mode]
 * sigma_i^2 = SIGMA_ANG^2 + (SIGMA_MAP / r_i)^2 + (|omega_cam| (SIGMA_T + EXPOSURE / 2))^2
 * </pre>
 *
 * Gauss-Newton, exactly {@value #ITERATIONS} steps, the analytic Jacobian, a 4 x 4 Cholesky solve; then the covariance
 * {@code (J^T W J + priors)^-1} and the residual at the solution. At most {@value #MAX_TAGS} tags. FULL mode (heading
 * measured) needs two tags at least {@code fullBaselineM} apart (0.2286 m) and every tag at least {@code minTagPx}
 * across; otherwise XY (the heading held by its prior, so the solved heading is never fed back). In XY mode the heading
 * lever of 8.5 ({@code R_xy += g g^T sigma_theta^2}) is already in the (x, y) block of the covariance, because the
 * heading is an unknown with its prior, not a fixed value. No allocation after construction. Pure Java.
 */
public final class TagSolver {
    /** The solve mode. */
    public enum Mode { FULL, XY }

    /** Tags used at most (the largest by area if more). */
    public static final int MAX_TAGS = 8;
    /** Gauss-Newton steps, always. */
    public static final int ITERATIONS = 3;

    /** One frame's tags, filled in place by the caller (map points from {@code TagMap} for the believed tilt state). */
    public static final class TagObs {
        public int count;
        public final int[] id = new int[MAX_TAGS];
        /** No-crosshair tx (rad, right positive). */
        public final double[] txRad = new double[MAX_TAGS];
        /** No-crosshair ty (rad, up positive). */
        public final double[] tyRad = new double[MAX_TAGS];
        /** Tag center in the field (m). */
        public final double[] pxM = new double[MAX_TAGS];
        public final double[] pyM = new double[MAX_TAGS];
        public final double[] pzM = new double[MAX_TAGS];
        /** Tag size across in the image (px; from the corners). */
        public final double[] sizePx = new double[MAX_TAGS];

        public void clear() {
            count = 0;
        }

        /** Adds a tag; false when full. */
        public boolean add(int tagId, double txRad, double tyRad, double px, double py, double pz, double sizePx) {
            if (count >= MAX_TAGS) {
                return false;
            }
            id[count] = tagId;
            this.txRad[count] = txRad;
            this.tyRad[count] = tyRad;
            pxM[count] = px;
            pyM[count] = py;
            pzM[count] = pz;
            this.sizePx[count] = sizePx;
            count++;
            return true;
        }
    }

    /** The noise model for one solve (SI). */
    public static final class Noise {
        public double sigmaAngRad;
        public double sigmaMapM;
        public double sigmaTimeS;
        public double exposureS;
        /** The pitch prior at this frame's acceleration. */
        public double sigmaPitchRad;
        /** The camera's yaw rate in the field (robot turn plus turret rate). */
        public double omegaCamRadPerS;
        /**
         * A FULL solve whose heading sigma exceeds this is reported as XY (8.5 "the hard case"): one row of tags seen
         * face-on barely separates a sideways shift from a turn, so the heading prior conditions the solution instead
         * (one Kalman row on the solved state, no extra Gauss-Newton step). Infinite: never.
         */
        public double fullMaxHeadSigmaRad = Double.POSITIVE_INFINITY;
    }

    /** The solve result. */
    public static final class SolveResult {
        public boolean ok;
        public Mode mode;
        public int tags;
        public double xM;
        public double yM;
        public double hRad;
        public double dPitchRad;
        /** Covariance of (x, y, theta), row-major. */
        public final double[] cov9 = new double[9];
        /** Rms of the angle residuals at the solution (rad). */
        public double rmsRad;
        /** The total cost J at the solution (priors included). */
        public double cost;
        /** Mean slant range from the lens (m). */
        public double avgRangeM;
        /** Gauss-Newton steps taken (always {@link #ITERATIONS} when ok). */
        public int iterations;
    }

    private final CameraChain chain;
    private final Kalman3 k3 = new Kalman3();
    private final double[] n16 = new double[16];
    private final double[] g4 = new double[4];
    private final double[] step4 = new double[4];
    private final double[] inv16 = new double[16];
    private final double[] ang = new double[2];
    private final double[] jac = new double[8];
    private final double[] d3 = new double[3];
    private int lastIterations;

    public TagSolver(CameraChain chain) {
        this.chain = chain;
    }

    /** Gauss-Newton steps in the last solve (the operation-count gate). */
    public int lastIterations() {
        return lastIterations;
    }

    /**
     * FULL when at least two tags sit {@code fullBaselineM} or more apart and every tag is at least {@code minTagPx}
     * across; XY otherwise.
     */
    public static Mode chooseMode(TagObs obs, double fullBaselineM, double minTagPx) {
        if (obs.count < 2) {
            return Mode.XY;
        }
        for (int i = 0; i < obs.count; i++) {
            if (!(obs.sizePx[i] >= minTagPx)) {
                return Mode.XY;
            }
        }
        double base = 0.0;
        for (int i = 0; i < obs.count; i++) {
            for (int j = i + 1; j < obs.count; j++) {
                double dx = obs.pxM[i] - obs.pxM[j];
                double dy = obs.pyM[i] - obs.pyM[j];
                double dz = obs.pzM[i] - obs.pzM[j];
                double d = Math.sqrt(dx * dx + dy * dy + dz * dz);
                if (d > base) {
                    base = d;
                }
            }
        }
        return base >= fullBaselineM ? Mode.FULL : Mode.XY;
    }

    /**
     * Solves the robot pose.
     *
     * @param guessX           predicted x at t_cap (m)
     * @param sigmaHeadPredRad the heading prior in XY mode (ignored in FULL)
     * @return true when the solve converged to finite numbers with every tag in front of the camera
     */
    public boolean solve(TagObs obs, double turretRad, double liftM, double guessX, double guessY, double guessH,
                         Mode mode, double sigmaHeadPredRad, Noise noise, SolveResult out) {
        out.ok = false;
        out.mode = mode;
        out.tags = obs.count;
        out.iterations = 0;
        lastIterations = 0;
        if (obs.count < 1 || (mode == Mode.FULL && obs.count < 2)) {
            return false;
        }
        double qx = guessX;
        double qy = guessY;
        double qh = guessH;
        double qp = 0.0;
        double wPitch = 1.0 / (noise.sigmaPitchRad * noise.sigmaPitchRad);
        double wHead = mode == Mode.XY ? 1.0 / (sigmaHeadPredRad * sigmaHeadPredRad) : 0.0;
        double blur = Math.abs(noise.omegaCamRadPerS) * (noise.sigmaTimeS + noise.exposureS / 2.0);
        for (int it = 0; it < ITERATIONS; it++) {
            if (!normal(obs, turretRad, liftM, qx, qy, qh, qp, noise, blur, wPitch, wHead, guessH)) {
                return false;
            }
            if (!k3.cholSolve(n16, 4, g4, step4)) {
                return false;
            }
            qx += step4[0];
            qy += step4[1];
            qh += step4[2];
            qp += step4[3];
            lastIterations++;
        }
        if (!normal(obs, turretRad, liftM, qx, qy, qh, qp, noise, blur, wPitch, wHead, guessH)) {
            return false;
        }
        if (!k3.invertSpd(n16, 4, inv16)) {
            return false;
        }
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                out.cov9[3 * i + j] = inv16[4 * i + j];
            }
        }
        if (mode == Mode.FULL && sigmaHeadPredRad > 0 && !(Math.sqrt(out.cov9[8]) <= noise.fullMaxHeadSigmaRad)) {
            // ill-conditioned FULL: condition (x, y, theta) on the heading prior, the XY solve's answer to first order
            k3.update1(out.cov9, 0, 0, 1, sigmaHeadPredRad * sigmaHeadPredRad, Angles.normalize(guessH - qh), d3);
            qx += d3[0];
            qy += d3[1];
            qh += d3[2];
            out.mode = Mode.XY;
        }
        out.xM = qx;
        out.yM = qy;
        out.hRad = Angles.normalize(qh);
        out.dPitchRad = qp;
        out.rmsRad = Math.sqrt(sumSq / (2.0 * obs.count));
        out.cost = cost;
        out.avgRangeM = rangeSum / obs.count;
        out.iterations = lastIterations;
        out.ok = finite(qx) && finite(qy) && finite(qh) && finite(qp) && finite(out.rmsRad);
        return out.ok;
    }

    // filled by normal()
    private double sumSq;
    private double cost;
    private double rangeSum;

    /** Builds J^T W J + priors into n16 and J^T W r + prior terms into g4 at q; false if a tag is behind the camera. */
    private boolean normal(TagObs obs, double turretRad, double liftM, double qx, double qy, double qh, double qp,
                           Noise noise, double blur, double wPitch, double wHead, double hPred) {
        for (int i = 0; i < 16; i++) {
            n16[i] = 0.0;
        }
        for (int i = 0; i < 4; i++) {
            g4[i] = 0.0;
        }
        sumSq = 0.0;
        cost = 0.0;
        rangeSum = 0.0;
        for (int t = 0; t < obs.count; t++) {
            double r = chain.predictWithJacobian(qx, qy, qh, turretRad, liftM, qp, obs.pxM[t], obs.pyM[t], obs.pzM[t],
                    ang, jac);
            if (Double.isNaN(ang[0]) || !(r > 0)) {
                return false;
            }
            rangeSum += r;
            double sMap = noise.sigmaMapM / r;
            double var = noise.sigmaAngRad * noise.sigmaAngRad + sMap * sMap + blur * blur;
            double w = 1.0 / var;
            double e0 = Angles.normalize(obs.txRad[t] - ang[0]);
            double e1 = obs.tyRad[t] - ang[1];
            sumSq += e0 * e0 + e1 * e1;
            cost += (e0 * e0 + e1 * e1) * w;
            for (int a = 0; a < 4; a++) {
                g4[a] += w * (jac[a] * e0 + jac[4 + a] * e1);
                for (int b = 0; b < 4; b++) {
                    n16[4 * a + b] += w * (jac[a] * jac[b] + jac[4 + a] * jac[4 + b]);
                }
            }
        }
        n16[15] += wPitch;
        g4[3] -= wPitch * qp;
        cost += wPitch * qp * qp;
        if (wHead > 0) {
            double eh = Angles.normalize(hPred - qh);
            n16[10] += wHead;
            g4[2] += wHead * eh;
            cost += wHead * eh * eh;
        }
        return true;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
