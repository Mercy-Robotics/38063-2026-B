package org.firstinspires.ftc.teamcode.world;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.perception.StaticMap;

/**
 * The coarse robot occupancy grid, each cell 0 (free or unknown) to 1 (occupied), stored straight into the published
 * {@link WorldTable#grid}. A hit raises a cell, a free ray lowers it fast, and one row per loop decays. Cells inside the
 * HIVE frame or on a FLOWER base are never marked.
 */
public final class OccupancyGrid {
    /** ln 2: exp(-LN2 t / T) allocates nothing on any JVM; StrictMath.pow does. */
    private static final double LN2 = 0.6931471805599453;

    public static final int N = WorldView.GRID_N;
    public static final double CELL_M = StaticMap.SIZE_M / N;
    /** A hit moves a cell this share of the way to 1. */
    public static final double HIT_GAIN = 0.5;
    /** A free ray keeps this share of a cell's value. */
    public static final double FREE_KEEP = 0.6;
    /** Ray march step (m). */
    public static final double STEP_M = CELL_M * 0.5;
    private static final double HALF_LIFE_S = 2.0;
    private static final double INV_CELL = 1.0 / CELL_M;

    private final double[] cells;
    private final boolean[] staticCell = new boolean[N * N];
    private final double[] rowDecayS = new double[N];
    private final int[] lowered = new int[N * N];
    private int frame = 1;

    /** A grid over {@code cells}, row-major, N x N. */
    public OccupancyGrid(double[] cells) {
        this.cells = cells;
        for (int iy = 0; iy < N; iy++) {
            for (int ix = 0; ix < N; ix++) {
                double cx = (ix + 0.5) * CELL_M;
                double cy = (iy + 0.5) * CELL_M;
                staticCell[iy * N + ix] = StaticMap.inHiveFootprint(cx, cy, -0.02) || StaticMap.nearFlower(cx, cy, 0.0);
            }
        }
        clear(0.0);
    }

    public void clear(double nowS) {
        Arrays.fill(cells, 0.0);
        Arrays.fill(rowDecayS, nowS);
    }

    private static int cell(double xM) {
        return (int) Math.floor(xM / CELL_M);
    }

    /** Starts a frame's rays: a cell is lowered at most once per frame, however many rays cross it. */
    public void beginFrame() {
        frame++;
        if (frame == Integer.MAX_VALUE) {
            frame = 1;
            Arrays.fill(lowered, 0);
        }
    }

    /** Evidence of a robot at (x, y). */
    public void hit(double xM, double yM) {
        int ix = cell(xM);
        int iy = cell(yM);
        if (ix < 0 || iy < 0 || ix >= N || iy >= N || staticCell[iy * N + ix]) {
            return;
        }
        int i = iy * N + ix;
        cells[i] += HIT_GAIN * (1.0 - cells[i]);
    }

    /**
     * The camera saw floor from (x0, y0) to (x1, y1): lowers every cell on the segment, except the end cell when
     * {@code endIsHit} (the obstacle itself).
     */
    public void freeRay(double x0, double y0, double x1, double y1, boolean endIsHit) {
        double ex = x1 - x0;
        double ey = y1 - y0;
        double len = Math.sqrt(ex * ex + ey * ey);
        int steps = (int) (len / STEP_M);
        int endX = cell(x1);
        int endY = cell(y1);
        int lastX = Integer.MIN_VALUE;
        int lastY = Integer.MIN_VALUE;
        double inv = steps == 0 ? 0.0 : 1.0 / steps;
        for (int s = 0; s <= steps; s++) {
            double t = steps == 0 ? 1.0 : s * inv;
            double px = x0 + t * ex;
            double py = y0 + t * ey;
            if (px < 0.0 || py < 0.0) {
                continue;
            }
            int ix = (int) (px * INV_CELL);
            int iy = (int) (py * INV_CELL);
            if ((ix == lastX && iy == lastY) || ix >= N || iy >= N) {
                continue;
            }
            lastX = ix;
            lastY = iy;
            if (endIsHit && ix == endX && iy == endY) {
                continue;
            }
            int i = iy * N + ix;
            if (lowered[i] != frame) {
                lowered[i] = frame;
                cells[i] *= FREE_KEEP;
            }
        }
    }

    /** Decays row {@code loopIndex mod N} for the time since it last decayed. */
    public void decayRow(long loopIndex, double nowS) {
        int r = (int) Math.floorMod(loopIndex, (long) N);
        double dt = nowS - rowDecayS[r];
        rowDecayS[r] = nowS;
        if (dt <= 0.0) {
            return;
        }
        double keep = StrictMath.exp(-LN2 * (dt / HALF_LIFE_S));
        int base = r * N;
        for (int ix = 0; ix < N; ix++) {
            cells[base + ix] *= keep;
        }
    }
}
