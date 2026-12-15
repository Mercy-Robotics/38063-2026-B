package org.firstinspires.ftc.teamcode.shot;

/**
 * Builds a {@link ShotSurface} (SHOT-PHYSICS.md 8.2), deterministically and in chunks of one elevation row:
 * <ol>
 *   <li>For each elevation thetaG and each launch speed V of the sweep, one RK4 run from the origin with backspin
 *   {@code Sspin0 V / r_b}. Along the run, each dz row's downward crossing (cubic Hermite between the steps) gives the
 *   horizontal distance, flight time, descent, and speed there.</li>
 *   <li>For each (dz, R): the first pair of neighboring speeds whose distances bracket R (the smallest V; a row that is
 *   not monotone takes it and is counted in {@link #notMonotoneCount}); linear interpolation in V. {@code dzdvS =
 *   tan(descent) dx/dV}.</li>
 *   <li>After all rows: {@code dzdthM = -dzdvS dV/dthetaG} at fixed R and dz, central differences (one-sided at the
 *   grid ends or next to a NaN row).</li>
 * </ol>
 * Cells the ball cannot pass down through are NaN. The cancel flag is checked between rows only (the one rebuild rule):
 * a cancelled build keeps its finished rows and {@link #resume} continues from the first unfinished one, so a chunked,
 * cancelled, resumed build gives the same bytes as a straight one. Allocates only at construction.
 */
public final class ShotSurfaceBuilder {
    /** Steps per run on the builder side (a 5 s flight at 2 ms). */
    public static final int MAX_STEPS = 2500;
    /** The longest flight the builder follows (s). */
    public static final double MAX_TIME_S = 5.0;
    /** A run stops once its x passes the grid's last range by this much (m): later crossings are further out still. */
    public static final double PAST_RANGE_M = 1.0;

    private final int piece;
    private final BallSpec ball;
    private final AirSpec air;
    private final double spinRatio;
    private final SurfaceGrid grid;
    private final double stepS;
    private final FlightModel flight;
    private final float[] data;
    // per row: [v][dz] crossings
    private final double[] xs;
    private final double[] tofs;
    private final double[] descents;
    private final double[] speeds;
    private final double[] prevState = new double[6];
    private final double[] curState = new double[6];
    private final Crossing crossing = new Crossing();

    private int rowsDone;
    private int notMonotone;
    private volatile boolean cancelRequested;
    private ShotSurface result;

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

    /** Builds a whole surface in one call. */
    public static ShotSurface build(int piece, BallSpec ball, AirSpec air, double spinRatio, SurfaceGrid grid,
                                    double stepS) {
        ShotSurfaceBuilder b = new ShotSurfaceBuilder(piece, ball, air, spinRatio, grid, stepS);
        b.runRows(Integer.MAX_VALUE);
        return b.finish();
    }

    /** Asks the build to stop before its next row (any thread). */
    public void cancel() {
        cancelRequested = true;
    }

    /** Clears a cancel so {@link #runRows} continues from the first unfinished row. */
    public void resume() {
        cancelRequested = false;
    }

    public boolean cancelled() {
        return cancelRequested;
    }

    /** Elevation rows finished. */
    public int rowsDone() {
        return rowsDone;
    }

    public int rowCount() {
        return grid.thetaCount;
    }

    public boolean done() {
        return rowsDone >= grid.thetaCount;
    }

    /** Rows where the distance was not monotone in V (the smallest bracketing V was taken). */
    public int notMonotoneCount() {
        return notMonotone;
    }

    /**
     * Builds up to {@code maxRows} more rows, checking the cancel flag before each. Returns the rows built by this call.
     */
    public int runRows(int maxRows) {
        int built = 0;
        while (built < maxRows && rowsDone < grid.thetaCount) {
            if (cancelRequested) {
                break;
            }
            buildRow(rowsDone);
            rowsDone++;
            built++;
        }
        return built;
    }

    /** Finishes the elevation derivatives and returns the surface (once; later calls return the same one). */
    public ShotSurface finish() {
        if (result != null) {
            return result;
        }
        if (!done()) {
            throw new IllegalStateException("ShotSurfaceBuilder: " + rowsDone + " of " + grid.thetaCount + " rows built");
        }
        fillElevationDerivative();
        result = new ShotSurface(piece, grid, ball, air, spinRatio, stepS, data);
        return result;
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
            // launch along +x: backspin axis normalize(v x z_hat) = -y
            flight.setLaunch(0.0, 0.0, 0.0, v * c, 0.0, v * s, 0.0, -w, 0.0);
            flight.state(curState);
            double tPrev;
            while (flight.lastStepCount() < MAX_STEPS) {
                System.arraycopy(curState, 0, prevState, 0, 6);
                tPrev = flight.t();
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
        // invert x(V) = R per dz row
        for (int j = 0; j < nDz; j++) {
            boolean monotone = true;
            double lastX = Double.NaN;
            for (int iv = 0; iv < grid.vCount; iv++) {
                double x = xs[iv * nDz + j];
                if (x == x && lastX == lastX && x < lastX) {
                    monotone = false;
                }
                if (x == x) {
                    lastX = x;
                }
            }
            if (!monotone) {
                notMonotone++;
            }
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
                        data[cell + ShotSurface.F_DZDTH] = Float.NaN; // filled after all rows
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
