package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.math.NormalCdf;

/**
 * The shot's error budget and P(make). The budget adds independent 1-sigma sources in quadrature: pose, heading,
 * velocity, acceleration, release timing, turret, hood, wheel, ball scatter, and the model. P(make) is the chance that
 * a 2D normal error centered on the predicted crossing lands the ball's center inside the projected opening shrunk by
 * the ball radius.
 */
public final class ShotUncertainty {
    /** 8-point Gauss-Legendre nodes and weights on [-1, 1]. */
    private static final double[] GL_X = {
            -0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498,
            0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363};
    private static final double[] GL_W = {
            0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620,
            0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763};
    public static final int MAX_PIECES = 4;
    /** Nothing past this many sigmas is integrated (its weight is under 2e-9). */
    static final double CLIP_SIGMAS = 6.0;
    static final int MAX_POINTS = ApertureCheck.MAX_PROJECTED;

    /** One candidate's 1-sigma values. Lateral is across the path, vertical is up the projected plane. */
    public static final class Budget {
        public double sigmaPosParM;
        public double sigmaPosPerpM;
        public double sigmaHeadingRad;
        public double sigmaVelMps;
        public double sigmaAccMps2;
        public double sigmaVRel;
        public double sigmaAzRad;
        public double sigmaRM;
        public double sigmaPerpM;
        public double sigmaZatRM;
        public double sigmaLatM;
        public double sigmaVertM;
    }

    private final ShotParams p;

    private final double[] su = new double[MAX_POINTS];
    private final double[] sv = new double[MAX_POINTS];
    private final double[] brk = new double[MAX_POINTS + 2];
    private final double[] pa = new double[MAX_PIECES];
    private final double[] pb = new double[MAX_PIECES];

    public ShotUncertainty(ShotParams params) {
        this.p = params;
    }

    /**
     * Fills {@code out} for one candidate. {@code phi} is the shot's ground heading, {@code vLx, vLy} the launcher's
     * velocity, and {@code dzdvS}, {@code dzdthM} the height change at the target per m/s and per rad. The extras are
     * the aim cross-check's disagreement.
     */
    public void budget(ShotInputs in, int piece, double tauS, double tofS, double rangeM, double cosPhi, double sinPhi,
                       double cosDescent, double sinDescent, double speedMps, double dzdvS, double dzdthM, double vLx,
                       double vLy, boolean cameraAim, double extraAzRad, double extraRangeM, boolean lob, Budget out) {
        double par2;
        double perp2;
        if (cameraAim) {
            par2 = p.sigmaCamPosM * p.sigmaCamPosM;
            perp2 = par2;
        } else if (in.covXX + in.covYY > 0.0) {
            par2 = cosPhi * cosPhi * in.covXX + 2.0 * cosPhi * sinPhi * in.covXY + sinPhi * sinPhi * in.covYY;
            perp2 = sinPhi * sinPhi * in.covXX - 2.0 * cosPhi * sinPhi * in.covXY + cosPhi * cosPhi * in.covYY;
            par2 = Math.max(0.0, par2);
            perp2 = Math.max(0.0, perp2);
        } else {
            double s = p.sigmaPosFixM + p.sigmaPosPerM * Math.max(0.0, in.drivenSinceFixM);
            par2 = s * s;
            perp2 = s * s;
        }
        out.sigmaPosParM = Math.sqrt(par2);
        out.sigmaPosPerpM = Math.sqrt(perp2);
        out.sigmaHeadingRad = in.covTT > 0.0 ? Math.sqrt(in.covTT) : p.sigmaHeadingRad;
        double v = Math.sqrt(in.vxMps * in.vxMps + in.vyMps * in.vyMps);
        double a = Math.sqrt(in.axMps2 * in.axMps2 + in.ayMps2 * in.ayMps2);
        out.sigmaVelMps = p.sigmaVelMps + p.sigmaVelRel * v;
        out.sigmaAccMps2 = p.sigmaAccMps2 + p.sigmaAccRel * a;
        double wheelRel = Math.max(p.sigmaWheelRel, in.wheelVarRel > 0.0 ? Math.sqrt(in.wheelVarRel) : 0.0);
        double eta = p.sigmaEtaRel(piece);
        out.sigmaVRel = Math.sqrt(eta * eta + wheelRel * wheelRel);
        double vPar = vLx * cosPhi + vLy * sinPhi;
        double vPerp = -vLx * sinPhi + vLy * cosPhi;
        double tv = tofS * out.sigmaVelMps;
        double accA = 0.5 * tauS * tauS * out.sigmaAccMps2;
        double accB = tauS * tofS * out.sigmaAccMps2;
        double tauPar = vPar * p.sigmaTauS;
        double tauPerp = vPerp * p.sigmaTauS;
        double r2 = par2 + tv * tv + tauPar * tauPar + accA * accA + accB * accB + extraRangeM * extraRangeM;
        out.sigmaRM = Math.sqrt(r2);
        double az2 = p.sigmaTurretRad * p.sigmaTurretRad + out.sigmaHeadingRad * out.sigmaHeadingRad
                + extraAzRad * extraAzRad;
        out.sigmaAzRad = Math.sqrt(az2);
        double rAz = rangeM * out.sigmaAzRad;
        double perpAll = perp2 + tv * tv + tauPerp * tauPerp + rAz * rAz + accA * accA + accB * accB;
        out.sigmaPerpM = Math.sqrt(perpAll);
        double zv = dzdvS * speedMps * out.sigmaVRel;
        double zh = dzdthM * p.sigmaHoodRad;
        out.sigmaZatRM = Math.sqrt(zv * zv + zh * zh);
        double lat2 = perpAll + p.sigmaModelLatM * p.sigmaModelLatM;
        if (lob) {
            lat2 += p.lobSeatSdM * p.lobSeatSdM;
        }
        out.sigmaLatM = Math.sqrt(lat2);
        double zc = cosDescent * out.sigmaZatRM;
        double rs = sinDescent * out.sigmaRM;
        out.sigmaVertM = Math.sqrt(zc * zc + rs * rs + p.sigmaModelVertM * p.sigmaModelVertM);
    }

    /** P(make) of a check result, whose opening is relative to the predicted crossing. */
    public double pMake(ApertureCheck.Result r, double ballRadiusM, double sigLatM, double sigVertM) {
        int n = r.polyCount;
        if (n < 3) {
            return 0.0;
        }
        if (r.shrunk) {
            for (int i = 0; i < n; i++) {
                su[i] = r.polyU[i];
                sv[i] = r.polyV[i];
            }
        } else if (!shrink(r.polyU, r.polyV, n, ballRadiusM, su, sv)) {
            return 0.0;
        }
        return pMakeRegion(su, sv, n, sigLatM, sigVertM);
    }

    /** P(make) over a convex counter-clockwise region already shrunk by the ball radius. */
    public double pMakeRegion(double[] u, double[] v, int n, double sigLatM, double sigVertM) {
        if (n < 3 || !(sigLatM > 0.0) || !(sigVertM > 0.0) || !Double.isFinite(sigLatM) || !Double.isFinite(sigVertM)) {
            return 0.0;
        }
        double xl = Double.POSITIVE_INFINITY;
        double xr = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < n; i++) {
            xl = Math.min(xl, u[i]);
            xr = Math.max(xr, u[i]);
        }
        double lo = Math.max(xl, -CLIP_SIGMAS * sigLatM);
        double hi = Math.min(xr, CLIP_SIGMAS * sigLatM);
        if (!(hi > lo)) {
            return 0.0;
        }
        // breakpoints: the clip ends and every vertex between them, sorted
        int k = 0;
        brk[k++] = lo;
        brk[k++] = hi;
        for (int i = 0; i < n && k < brk.length; i++) {
            if (u[i] > lo && u[i] < hi) {
                brk[k++] = u[i];
            }
        }
        for (int i = 1; i < k; i++) {
            double x = brk[i];
            int j = i - 1;
            while (j >= 0 && brk[j] > x) {
                brk[j + 1] = brk[j];
                j--;
            }
            brk[j + 1] = x;
        }
        int pieces = 0;
        double tol = 1e-12 * (hi - lo);
        for (int i = 0; i + 1 < k; i++) {
            if (brk[i + 1] - brk[i] > tol) {
                if (pieces < MAX_PIECES) {
                    pa[pieces] = brk[i];
                    pb[pieces] = brk[i + 1];
                    pieces++;
                } else {
                    pb[pieces - 1] = brk[i + 1]; // a fifth piece merges into the last
                }
            }
        }
        // halve the widest piece while there is room
        while (pieces < MAX_PIECES) {
            int w = 0;
            for (int i = 1; i < pieces; i++) {
                if (pb[i] - pa[i] > pb[w] - pa[w]) {
                    w = i;
                }
            }
            if (pb[w] - pa[w] < 0.5 * sigLatM) {
                break;
            }
            double mid = 0.5 * (pa[w] + pb[w]);
            for (int i = pieces; i > w + 1; i--) {
                pa[i] = pa[i - 1];
                pb[i] = pb[i - 1];
            }
            pa[w + 1] = mid;
            pb[w + 1] = pb[w];
            pb[w] = mid;
            pieces++;
        }
        double sum = 0.0;
        for (int i = 0; i < pieces; i++) {
            double half = 0.5 * (pb[i] - pa[i]);
            double mid = 0.5 * (pb[i] + pa[i]);
            double s = 0.0;
            for (int j = 0; j < 8; j++) {
                double x = mid + half * GL_X[j];
                double top = edgeAt(u, v, n, x, true);
                double bot = edgeAt(u, v, n, x, false);
                double vert = 0.0;
                if (top > bot) {
                    vert = NormalCdf.cdf(top / sigVertM) - NormalCdf.cdf(bot / sigVertM);
                }
                s += GL_W[j] * NormalCdf.pdf(x / sigLatM) * vert;
            }
            sum += half * s / sigLatM;
        }
        return sum < 0.0 ? 0.0 : (sum > 1.0 ? 1.0 : sum);
    }

    /** The height of a convex region's upper or lower boundary at {@code x}. */
    static double edgeAt(double[] u, double[] v, int n, double x, boolean top) {
        double best = top ? Double.NEGATIVE_INFINITY : Double.POSITIVE_INFINITY;
        for (int i = 0; i < n; i++) {
            int j = i + 1 == n ? 0 : i + 1;
            double u0 = u[i];
            double u1 = u[j];
            if ((x < u0 && x < u1) || (x > u0 && x > u1) || u0 == u1) {
                continue;
            }
            double y = v[i] + (v[j] - v[i]) * (x - u0) / (u1 - u0);
            best = top ? Math.max(best, y) : Math.min(best, y);
        }
        return best;
    }

    /** Moves every edge of a convex counter-clockwise polygon in by {@code d}. False when nothing is left. */
    static boolean shrink(double[] u, double[] v, int n, double d, double[] ou, double[] ov) {
        for (int i = 0; i < n; i++) {
            int prev = i == 0 ? n - 1 : i - 1;
            int next = i + 1 == n ? 0 : i + 1;
            // each edge as n . x = o, with n the inward unit normal
            double ax = u[i] - u[prev];
            double ay = v[i] - v[prev];
            double la = Math.sqrt(ax * ax + ay * ay);
            double bx = u[next] - u[i];
            double by = v[next] - v[i];
            double lb = Math.sqrt(bx * bx + by * by);
            if (!(la > 0.0) || !(lb > 0.0)) {
                return false;
            }
            double n1x = -ay / la;
            double n1y = ax / la;
            double n2x = -by / lb;
            double n2y = bx / lb;
            double o1 = n1x * u[i] + n1y * v[i] + d;
            double o2 = n2x * u[i] + n2y * v[i] + d;
            double det = n1x * n2y - n1y * n2x;
            if (Math.abs(det) < 1e-12) {
                // collinear neighbors
                ou[i] = u[i] + d * n1x;
                ov[i] = v[i] + d * n1y;
            } else {
                ou[i] = (o1 * n2y - n1y * o2) / det;
                ov[i] = (n1x * o2 - o1 * n2x) / det;
            }
        }
        return ApertureCheck.signedArea(ou, ov, n) > 0.0 && stillConvexInside(u, v, ou, ov, n);
    }

    /** False when an edge flipped or a point left the original polygon. */
    private static boolean stillConvexInside(double[] u, double[] v, double[] ou, double[] ov, int n) {
        for (int i = 0; i < n; i++) {
            int j = i + 1 == n ? 0 : i + 1;
            if (!((ou[j] - ou[i]) * (u[j] - u[i]) + (ov[j] - ov[i]) * (v[j] - v[i]) > 0.0)) {
                return false;
            }
        }
        for (int k = 0; k < n; k++) {
            for (int i = 0; i < n; i++) {
                int j = i + 1 == n ? 0 : i + 1;
                double ex = u[j] - u[i];
                double ey = v[j] - v[i];
                if (ex * (ov[k] - v[i]) - ey * (ou[k] - u[i]) < -1e-12) {
                    return false;
                }
            }
        }
        return true;
    }
}
