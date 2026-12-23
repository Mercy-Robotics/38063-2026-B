package org.firstinspires.ftc.teamcode.shot;

/**
 * Builds a {@link ShotSurface} one elevation row at a time, so a build can pause between rows; the bytes do not depend
 * on the chunks. For each launch speed it flies one run and notes where it comes down through each height, then inverts
 * distance to speed per range. Any change to the math needs new {@code BUILDER_VERSION}, {@code BLOCK_VERSION}, and
 * asset files.
 */
public final class ShotSurfaceBuilder {
    /** A 5 s flight at 2 ms. */
    public static final int MAX_STEPS = 2500;
    public static final double MAX_TIME_S = 5.0;
    /** A run stops this far past the grid's last range (m). */
    public static final double PAST_RANGE_M = 1.0;

    private final int piece;
    private final BallSpec ball;
    private final AirSpec air;
    private final double spinRatio;
    private final SurfaceGrid grid;
    private final double stepS;
    private final FlightModel flight;
    private final float[] data;
    // crossings of the current row: [v][dz]
    private final double[] xs;
    private final double[] tofs;
    private final double[] descents;
    private final double[] speeds;
    private final double[] prevState = new double[6];
    private final double[] curState = new double[6];
    private final Crossing crossing = new Crossing();

    private int rowsDone;

    public ShotSurfaceBuilder(int piece, BallSpec ball, AirSpec air, double spinRatio, SurfaceGrid grid, double stepS) {
        this.piece = piece;
        this.ball = ball;
        this.air = air;
        this.spinRatio = spinRatio;
        this.grid = grid;
        this.stepS = stepS;
        this.flight = new FlightModel(ball, air, stepS, MAX_STEPS);
        flight.setStopBelowFloor(false);
        flight.setRecordHistory(false);
        this.data = new float[grid.cells() * ShotSurface.FIELDS];
        int n = grid.vCount * grid.dzCount;
        xs = new double[n];
        tofs = new double[n];
        descents = new double[n];
        speeds = new double[n];
    }

    public static ShotSurface build(int piece, BallSpec ball, AirSpec air, double spinRatio, SurfaceGrid grid,
                                    double stepS) {
        ShotSurfaceBuilder b = new ShotSurfaceBuilder(piece, ball, air, spinRatio, grid, stepS);
        b.runRows(Integer.MAX_VALUE);
        return b.finish();
    }

    public int rowsDone() {
        return rowsDone;
    }

    public boolean done() {
        return rowsDone >= grid.thetaCount;
    }

    /** Builds up to {@code maxRows} more rows and returns how many. */
    public int runRows(int maxRows) {
        int built = 0;
        while (built < maxRows && rowsDone < grid.thetaCount) {
            buildRow(rowsDone);
            rowsDone++;
            built++;
        }
        return built;
    }

    /** Fills the elevation derivatives and hands over the surface. Once, after the last row. */
    public ShotSurface finish() {
        if (!done()) {
            throw new IllegalStateException("ShotSurfaceBuilder: " + rowsDone + " of " + grid.thetaCount + " rows built");
        }
        fillElevationDerivative();
        return new ShotSurface(piece, grid, ball, air, spinRatio, stepS, data);
    }

    private void buildRow(int it) {
        double theta = grid.theta(it);
        double c = StrictMath.cos(theta);
        double s = StrictMath.sin(theta);
        int nDz = grid.dzCount;
        double dzMin = grid.dzStartM;
        double xStop = grid.rEndM() + PAST_RANGE_M;
        for (int iv = 0; iv < grid.vCount; iv++) {
            int o = iv * nDz;
            for (int j = 0; j < nDz; j++) {
                xs[o + j] = Double.NaN;
                tofs[o + j] = Double.NaN;
                descents[o + j] = Double.NaN;
                speeds[o + j] = Double.NaN;
            }
            double v = grid.v(iv);
            double w = spinRatio * v / ball.radiusM;
            // along +x, so backspin is about -y
            flight.setLaunch(0.0, 0.0, 0.0, v * c, 0.0, v * s, 0.0, -w, 0.0);
            flight.state(curState);
            while (flight.lastStepCount() < MAX_STEPS) {
                System.arraycopy(curState, 0, prevState, 0, 6);
                double tPrev = flight.t();
                flight.step();
                flight.state(curState);
                if (curState[5] < 0.0 || prevState[5] < 0.0) {
                    for (int j = 0; j < nDz; j++) {
                        double h = grid.dz(j);
                        if (prevState[2] > h && curState[2] <= h && xs[o + j] != xs[o + j]) {
                            FlightModel.hermiteCrossing(prevState, tPrev, curState, flight.t(), 0.0, 0.0, h, 0.0, 0.0,
                                    1.0, crossing);
                            xs[o + j] = crossing.x;
                            tofs[o + j] = crossing.tS;
                            descents[o + j] = crossing.descentRad();
                            speeds[o + j] = crossing.speed();
                        }
                    }
                }
                if ((curState[5] < 0.0 && curState[2] < dzMin) || curState[0] > xStop || flight.t() > MAX_TIME_S) {
                    break;
                }
            }
        }
        // per height and range: the slowest pair of speeds whose distances bracket the range
        for (int j = 0; j < nDz; j++) {
            for (int ir = 0; ir < grid.rCount; ir++) {
                double r = grid.r(ir);
                int cell = ((it * nDz + j) * grid.rCount + ir) * ShotSurface.FIELDS;
                boolean found = false;
                for (int iv = 0; iv + 1 < grid.vCount; iv++) {
                    int a = iv * nDz + j;
                    int b = a + nDz;
                    double xa = xs[a];
                    double xb = xs[b];
                    if (xa != xa || xb != xb || !(xb > xa)) {
                        continue;
                    }
                    if (xa <= r && r <= xb) {
                        double f = (r - xa) / (xb - xa);
                        double desc = descents[a] + f * (descents[b] - descents[a]);
                        double dxdv = (xb - xa) / grid.vStepMps;
                        data[cell + ShotSurface.F_VG] = (float) (grid.v(iv) + f * grid.vStepMps);
                        data[cell + ShotSurface.F_TOF] = (float) (tofs[a] + f * (tofs[b] - tofs[a]));
                        data[cell + ShotSurface.F_DESCENT] = (float) desc;
                        data[cell + ShotSurface.F_ARRIVE] = (float) (speeds[a] + f * (speeds[b] - speeds[a]));
                        data[cell + ShotSurface.F_DZDV] = (float) (StrictMath.tan(desc) * dxdv);
                        data[cell + ShotSurface.F_DZDTH] = Float.NaN; // filled in finish()
                        found = true;
                        break;
                    }
                }
                if (!found) {
                    for (int f = 0; f < ShotSurface.FIELDS; f++) {
                        data[cell + f] = Float.NaN;
                    }
                }
            }
        }
    }

    private void fillElevationDerivative() {
        int nDz = grid.dzCount;
        int nR = grid.rCount;
        int nTh = grid.thetaCount;
        int fs = ShotSurface.FIELDS;
        int strideTheta = nDz * nR * fs;
        double h = grid.thetaStepRad;
        for (int it = 0; it < nTh; it++) {
            for (int j = 0; j < nDz; j++) {
                for (int ir = 0; ir < nR; ir++) {
                    int cell = ((it * nDz + j) * nR + ir) * fs;
                    float vg = data[cell + ShotSurface.F_VG];
                    if (vg != vg) {
                        continue;
                    }
                    double vPrev = it > 0 ? data[cell - strideTheta + ShotSurface.F_VG] : Double.NaN;
                    double vNext = it + 1 < nTh ? data[cell + strideTheta + ShotSurface.F_VG] : Double.NaN;
                    double dvdth;
                    if (vPrev == vPrev && vNext == vNext) {
                        dvdth = (vNext - vPrev) / (2.0 * h);
                    } else if (vNext == vNext) {
                        dvdth = (vNext - vg) / h;
                    } else if (vPrev == vPrev) {
                        dvdth = (vg - vPrev) / h;
                    } else {
                        dvdth = Double.NaN;
                    }
                    data[cell + ShotSurface.F_DZDTH] = (float) (-data[cell + ShotSurface.F_DZDV] * dvdth);
                }
            }
        }
    }
}
