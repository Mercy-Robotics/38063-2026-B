package org.firstinspires.ftc.teamcode.shotfit;

import java.util.Arrays;
import java.util.List;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.firstinspires.ftc.teamcode.shot.AirSpec;
import org.firstinspires.ftc.teamcode.shot.BallSpec;
import org.firstinspires.ftc.teamcode.shot.FlightModel;

/** Point residuals of every shot, and their normal equations. Unknowns: the shared ones, then 4 per shot. */
final class ShotFitModel {
    private final List<ShotFit.Shot> shots;
    private final double[] spin;
    private final int[] cdIdx;
    private final int[] clIdx;
    private final int tauIdx;
    private final double tauFixed;
    private final int ns;
    private final int[] rowStart;
    private final FlightModel[] fm = new FlightModel[2];
    private final Vec3 w = new Vec3();
    private final double[] prev = new double[6];
    private final double[] cur = new double[6];

    ShotFitModel(List<ShotFit.Shot> shots, double[] spin, AirSpec air, int[] cdIdx, int[] clIdx, int tauIdx,
                 double tauFixed, int ns) {
        this.shots = shots;
        this.spin = spin;
        this.cdIdx = cdIdx;
        this.clIdx = clIdx;
        this.tauIdx = tauIdx;
        this.tauFixed = tauFixed;
        this.ns = ns;
        rowStart = new int[shots.size() + 1];
        for (int i = 0; i < shots.size(); i++) {
            rowStart[i + 1] = rowStart[i] + 2 * shots.get(i).usable();
        }
        BallSpec dummy = new BallSpec(BallType.POLLEN, 0.07, 0.025, 0.635, 0.5, 0.0, 0.0, 0, 0);
        for (int p = 0; p < 2; p++) {
            fm[p] = new FlightModel(dummy, air, ShotFit.STEP_S, 1);
            fm[p].setRecordHistory(false);
            fm[p].setStopBelowFloor(false);
        }
    }

    int residualCount() {
        return rowStart[shots.size()];
    }

    double shotRms(int i, double[] r) {
        double s = 0;
        int n = 0;
        for (int j = rowStart[i]; j < rowStart[i + 1]; j++) {
            s += r[j] * r[j];
            n++;
        }
        return Math.sqrt(s / Math.max(1, n));
    }

    /** Returns the sum of squares. */
    double residuals(double[] par, double[] r) {
        double ssr = 0;
        for (int i = 0; i < shots.size(); i++) {
            ssr += shotResiduals(i, par, r);
        }
        return ssr;
    }

    /** Model minus tracked, into r at the shot's rows; returns their sum of squares. */
    double shotResiduals(int i, double[] par, double[] r) {
        ShotFit.Shot s = shots.get(i);
        int p = s.piece;
        double cd = par[cdIdx[p]];
        double cl = clIdx[p] >= 0 ? par[clIdx[p]] : 0.0;
        double tau = tauIdx >= 0 ? par[tauIdx] : tauFixed;
        FlightModel f = fm[p];
        f.setBall(ShotFit.ball(s, cd, cl, tau), f.air());
        int o = ns + 4 * i;
        double vx = par[o + 2] * Math.cos(par[o + 3]);
        double vz = par[o + 2] * Math.sin(par[o + 3]);
        FlightModel.backspin(vx, 0.0, vz, spin[i], w);
        f.setLaunch(par[o], 0.0, par[o + 1], vx, 0.0, vz, w.x, w.y, w.z);
        double t0 = s.t[0];
        f.state(cur);
        double tCur = 0.0;
        int row = rowStart[i];
        double ss = 0;
        for (int j = 0; j < s.t.length; j++) {
            if ("blur".equals(s.flag[j])) {
                continue;
            }
            double tj = s.t[j] - t0;
            while (tCur < tj - 1e-12) {
                System.arraycopy(cur, 0, prev, 0, 6);
                f.step();
                f.state(cur);
                tCur += ShotFit.STEP_S;
            }
            double xm;
            double zm;
            if (tj <= 0.0) {
                xm = cur[0];
                zm = cur[2];
            } else {
                // cubic Hermite between prev (tCur - h) and cur (tCur)
                double u = (tj - (tCur - ShotFit.STEP_S)) / ShotFit.STEP_S;
                double u2 = u * u;
                double u3 = u2 * u;
                double h00 = 2 * u3 - 3 * u2 + 1;
                double h10 = u3 - 2 * u2 + u;
                double h01 = -2 * u3 + 3 * u2;
                double h11 = u3 - u2;
                xm = h00 * prev[0] + h10 * ShotFit.STEP_S * prev[3] + h01 * cur[0] + h11 * ShotFit.STEP_S * cur[3];
                zm = h00 * prev[2] + h10 * ShotFit.STEP_S * prev[5] + h01 * cur[2] + h11 * ShotFit.STEP_S * cur[5];
            }
            double ex = xm - s.x[j];
            double ez = zm - s.z[j];
            r[row++] = ex;
            r[row++] = ez;
            ss += ex * ex + ez * ez;
        }
        return ss;
    }

    /** J^T J and J^T r by forward differences; a shot's own unknowns touch only its rows. */
    void normalEquations(double[] par, double[] r, double[][] a, double[] grad) {
        int np = par.length;
        for (double[] row : a) {
            Arrays.fill(row, 0.0);
        }
        Arrays.fill(grad, 0.0);
        int m = r.length;
        // shared columns over all rows
        double[][] js = new double[ns][m];
        double[] rp = new double[m];
        for (int c = 0; c < ns; c++) {
            double h = step(c);
            double keep = par[c];
            par[c] = keep + h;
            residuals(par, rp);
            par[c] = keep;
            for (int k = 0; k < m; k++) {
                js[c][k] = (rp[k] - r[k]) / h;
            }
        }
        for (int c = 0; c < ns; c++) {
            for (int d = c; d < ns; d++) {
                double s = 0;
                for (int k = 0; k < m; k++) {
                    s += js[c][k] * js[d][k];
                }
                a[c][d] = s;
                a[d][c] = s;
            }
            double g = 0;
            for (int k = 0; k < m; k++) {
                g += js[c][k] * r[k];
            }
            grad[c] = g;
        }
        // each shot's own 4 columns over its rows
        double[][] jo = new double[4][];
        for (int i = 0; i < shots.size(); i++) {
            int r0 = rowStart[i];
            int r1 = rowStart[i + 1];
            int o = ns + 4 * i;
            for (int q = 0; q < 4; q++) {
                double h = q < 2 ? 1e-5 : (q == 2 ? 1e-4 : 1e-5);
                double keep = par[o + q];
                par[o + q] = keep + h;
                shotResiduals(i, par, rp);
                par[o + q] = keep;
                jo[q] = new double[r1 - r0];
                for (int k = r0; k < r1; k++) {
                    jo[q][k - r0] = (rp[k] - r[k]) / h;
                }
            }
            for (int q = 0; q < 4; q++) {
                for (int q2 = q; q2 < 4; q2++) {
                    double s = 0;
                    for (int k = 0; k < r1 - r0; k++) {
                        s += jo[q][k] * jo[q2][k];
                    }
                    a[o + q][o + q2] = s;
                    a[o + q2][o + q] = s;
                }
                double g = 0;
                for (int k = 0; k < r1 - r0; k++) {
                    g += jo[q][k] * r[r0 + k];
                }
                grad[o + q] = g;
                for (int c = 0; c < ns; c++) {
                    double s = 0;
                    for (int k = 0; k < r1 - r0; k++) {
                        s += js[c][r0 + k] * jo[q][k];
                    }
                    a[c][o + q] = s;
                    a[o + q][c] = s;
                }
            }
        }
        if (np != ns + 4 * shots.size()) {
            throw new IllegalStateException("parameter count");
        }
    }

    private double step(int c) {
        return c == tauIdx ? 1e-2 : 1e-4;
    }
}
