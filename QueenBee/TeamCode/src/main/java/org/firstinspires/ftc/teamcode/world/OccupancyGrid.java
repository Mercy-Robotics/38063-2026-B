package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.perception.StaticMap;

/**
 * The coarse robot occupancy grid (AUTONOMY.md 4.2): {@link WorldView#GRID_N} x {@link WorldView#GRID_N} cells of 6 in
 * on the manual's 144 in field, each 0 (free or unknown) to 1 (occupied), stored straight into the
 * {@link WorldTable#grid} the world publishes. A hit raises a cell toward 1, a free ray through it lowers it fast ("faster
 * for cells just seen empty"), and every cell decays with half-life {@code World.GRID_HALF_LIFE_S}, one row per loop
 * (time-sliced). Cells inside the HIVE frame or on a FLOWER base are static and never marked. Pure, allocation-free.
 */
public final class OccupancyGrid {
    /** ln 2: half-life decays use exp(-LN2 t / T), which allocates nothing on any JVM (StrictMath.pow does). */
    private static final double LN2 = 0.6931471805599453;

    public static final int N = WorldView.GRID_N;
    public static final double CELL_M = StaticMap.SIZE_M / N;
    /** A hit moves a cell this share of the way to 1. */
    public static final double HIT_GAIN = 0.5;
    /** A free ray keeps this share of a cell's value. */
    public static final double FREE_KEEP = 0.6;
    /** Ray march step (m). */
    public static final double STEP_M = CELL_M * 0.5;
    private static final double INV_CELL = 1.0 / CELL_M;

    private final double[] cells;
    private final boolean[] staticCell = new boolean[N * N];
    private final double[] rowDecayS = new double[N];
    private final int[] lowered = new int[N * N];
    private int frame = 1;
    private double halfLifeS = 2.0;

    /** A grid over {@code cells} (the world table's array, length N x N). Setup only. */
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

    public void setHalfLife(double halfLifeS) {
        this.halfLifeS = Math.max(0.05, halfLifeS);
    }

    public void clear(double nowS) {
        for (int i = 0; i < cells.length; i++) {
            cells[i] = 0.0;
        }
        for (int r = 0; r < N; r++) {
            rowDecayS[r] = nowS;
        }
    }

    public static int cellX(double xM) {
        return (int) Math.floor(xM / CELL_M);
    }

    public static boolean inGrid(int ix, int iy) {
        return ix >= 0 && iy >= 0 && ix < N && iy < N;
    }

    public boolean isStatic(int ix, int iy) {
        return !inGrid(ix, iy) || staticCell[iy * N + ix];
    }

    public double get(int ix, int iy) {
        return inGrid(ix, iy) ? cells[iy * N + ix] : 0.0;
    }

    /** Starts a frame's rays: a cell is lowered at most once per frame, however many rays cross it. */
    public void beginFrame() {
        frame++;
        if (frame == Integer.MAX_VALUE) {
            frame = 1;
            for (int i = 0; i < lowered.length; i++) {
                lowered[i] = 0;
            }
        }
    }

    /** Evidence of a robot at (x, y). */
    public void hit(double xM, double yM) {
        int ix = cellX(xM);
        int iy = cellX(yM);
        if (isStatic(ix, iy)) {
            return;
        }
        int i = iy * N + ix;
        cells[i] += HIT_GAIN * (1.0 - cells[i]);
    }

    /**
     * The camera saw floor from (x0, y0) to (x1, y1): every cell the segment crosses is lowered, except the end cell when
     * {@code endIsHit} (the obstacle itself). Each cell at most once per frame ({@link #beginFrame}). At most
     * {@code 2 x length / CELL_M} steps.
     */
    public void freeRay(double x0, double y0, double x1, double y1, boolean endIsHit) {
        double ex = x1 - x0;
        double ey = y1 - y0;
        double len = Math.sqrt(ex * ex + ey * ey);
        int steps = (int) (len / STEP_M);
        int endX = cellX(x1);
        int endY = cellX(y1);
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

    /** Decays one row (the loop's turn: {@code loopIndex mod N}) for the time since that row last decayed. */
    public void decayRow(long loopIndex, double nowS) {
        int r = (int) (loopIndex % N);
        if (r < 0) {
            r += N;
        }
        double dt = nowS - rowDecayS[r];
        rowDecayS[r] = nowS;
        if (dt <= 0.0) {
            return;
        }
        double keep = StrictMath.exp(-LN2 * (dt / halfLifeS));
        int base = r * N;
        for (int ix = 0; ix < N; ix++) {
            cells[base + ix] *= keep;
        }
    }
}
