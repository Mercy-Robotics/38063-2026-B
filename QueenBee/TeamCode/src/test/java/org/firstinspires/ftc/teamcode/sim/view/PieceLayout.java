package org.firstinspires.ftc.teamcode.sim.view;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimChassis;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.ball.FlowerDrain;
import org.firstinspires.ftc.teamcode.sim.ball.Hives;
import org.firstinspires.ftc.teamcode.sim.ball.IndexerPath;
import org.firstinspires.ftc.teamcode.sim.ball.IntakeCapture;

/**
 * Where the view draws every ball (SIM-3D-DESIGN 3.5), per kind (POLLEN, red NECTAR, blue NECTAR), with view-assigned
 * ids and a state code. Frame P, meters; orientation as a quaternion in the P axes.
 * <ul>
 * <li>FLOOR: the ball world's x, y, z = radius, rolled by {@link RollIntegrator}.</li>
 * <li>FLIGHT: on its true path ({@link FlightTrack}); the ball world keeps only the landing point.</li>
 * <li>PATH: the 1-D path position mapped through a robot-frame polyline (mouth, elbow, column top) and the true
 * chassis pose [est: the polyline heights are {@code QbConfig.Indexer} CAD values, VERIFY; the lift is not added].</li>
 * <li>BED, CELL, FLOWER: synthesized from counts (RULE mode keeps no ball slot for them): the shovel bed as a stack at
 * the robot's front; each CELL's contents on rest spots on the CELL bottom, turned with the HIVE about its pivot
 * ({@link HiveView#ride}); each FLOWER's POLLEN stacked on its axis. Rest spots are manual-value placements [est].</li>
 * </ul>
 * Ids: a ball slot keeps one view id while it stays in play; a slot that lands in a CELL hands its id to that CELL's
 * synthesized ball of its kind; spilled, drained, and new balls get fresh ids; synthesized balls beyond the handed ids
 * get fresh ids from {@link #SYNTH_ID_BASE}. A viewer must not smooth across an id change. Ids are unique per frame.
 */
public final class PieceLayout {
    public static final int POLLEN = 0;
    public static final int NECTAR_RED = 1;
    public static final int NECTAR_BLUE = 2;
    public static final int KINDS = 3;
    public static final String[] KIND_NAMES = {"Pollen", "NectarRed", "NectarBlue"};

    /** State codes (SIM-3D-DESIGN 3.3 {@code Sim/Pieces/<Kind>State}). */
    public static final int FLOOR = 1;
    public static final int PATH = 2;
    public static final int BED = 3;
    public static final int FLIGHT = 4;
    public static final int CELL = 5;
    public static final int FLOWER = 6;

    /** Balls per kind at most in one frame. */
    public static final int CAPACITY = 256;
    /** First id of balls the view makes up (CELL, FLOWER, and bed balls with no handed id). */
    public static final int SYNTH_ID_BASE = 100000;
    /** CELL balls per row along the CELL's width, from the manual opening width and the NECTAR size. */
    static final int CELL_ROW = Math.max(1, (int) (FieldConfig.HIVE_CELL_OPENING_WIDTH_M
            / FieldConfig.PIECE_NECTAR_DIAMETER_M));
    /** Most balls kept per synthesized list. */
    static final int LIST_MAX = 32;

    // ---- the frame's output, per kind
    public final int[] n = new int[KINDS];
    /** x, y, z (P, m) per ball. */
    public final double[][] pos = new double[KINDS][3 * CAPACITY];
    /** w, x, y, z (P axes) per ball. */
    public final double[][] quat = new double[KINDS][4 * CAPACITY];
    public final int[][] ids = new int[KINDS][CAPACITY];
    public final int[][] state = new int[KINDS][CAPACITY];

    private final HiveView hiveView;
    private final RollIntegrator roll = new RollIntegrator(BallWorld.CAPACITY);
    private final Ball.Where[] prevWhere = new Ball.Where[BallWorld.CAPACITY];
    private final int[] slotId = new int[BallWorld.CAPACITY];
    private int nextSlotId = 1;
    private int nextSynthId = SYNTH_ID_BASE;
    /** Synthesized id lists: [hive][0 audience, 1 rear][kind], FLOWER [flower], and the bed. */
    private final int[][][][] cellIds = new int[2][2][KINDS][LIST_MAX];
    private final int[][][] cellIdCount = new int[2][2][KINDS];
    private final int[][] flowerIds = new int[FlowerDrain.FLOWERS][LIST_MAX];
    private final int[] flowerIdCount = new int[FlowerDrain.FLOWERS];
    private final int[] bedIds = new int[LIST_MAX];
    private final int[] bedIdCount = new int[1];
    private final int[] contents = new int[3];
    private final double[] tmp = new double[3];

    public PieceLayout(HiveView hiveView) {
        this.hiveView = hiveView;
        for (int i = 0; i < prevWhere.length; i++) {
            prevWhere[i] = Ball.Where.NONE;
        }
    }

    /** The kind of a ball slot. */
    public static int kindOf(Ball b) {
        if (b.piece == Ball.POLLEN) {
            return POLLEN;
        }
        return b.color == Alliance.RED ? NECTAR_RED : NECTAR_BLUE;
    }

    static double radius(int kind) {
        return 0.5 * (kind == POLLEN ? FieldConfig.PIECE_POLLEN_DIAMETER_M : FieldConfig.PIECE_NECTAR_DIAMETER_M);
    }

    private static boolean inPlay(Ball.Where w) {
        return w == Ball.Where.FLOOR || w == Ball.Where.PATH || w == Ball.Where.BED || w == Ball.Where.FLIGHT;
    }

    /**
     * Lays out every ball at {@code tNs}: the ball world's slots, then the synthesized CELL, FLOWER, and bed balls.
     * {@code chassis} is the true robot pose (PATH and bed balls ride it); {@code tracks} may be null (FLIGHT balls are
     * then drawn at their landing point).
     */
    public void layout(BallWorld w, Hives hives, SimChassis chassis, FlightTrack tracks, long tNs) {
        for (int k = 0; k < KINDS; k++) {
            n[k] = 0;
        }
        for (int i = 0; i < w.size(); i++) {
            Ball b = w.ball(i);
            Ball.Where now = b.where;
            Ball.Where prev = prevWhere[i];
            if (prev == Ball.Where.FLIGHT && now == Ball.Where.CELL && b.landsInCell) {
                boolean aud = hives.audUpAt(b.landHive, b.landNs);
                push(cellIds[b.landHive][aud ? 0 : 1][kindOf(b)], cellIdCount[b.landHive][aud ? 0 : 1], kindOf(b),
                        slotId[i]);
            }
            if (inPlay(now) && !inPlay(prev)) {
                slotId[i] = nextSlotId++;
                roll.reset(i);
            }
            prevWhere[i] = now;
            if (!inPlay(now)) {
                continue;
            }
            int k = kindOf(b);
            double r = b.radius();
            switch (now) {
                case FLOOR:
                    roll.roll(i, b.x, b.y, r);
                    add(k, b.x, b.y, r, i, slotId[i], FLOOR);
                    break;
                case FLIGHT:
                    if (tracks != null && tracks.covers(i, tNs)) {
                        tracks.at(i, tNs, tmp);
                    } else {
                        tmp[0] = b.x;
                        tmp[1] = b.y;
                        tmp[2] = r;
                    }
                    roll.carry(i, tmp[0], tmp[1]);
                    add(k, tmp[0], tmp[1], tmp[2], i, slotId[i], FLIGHT);
                    break;
                case PATH:
                    pathPoint(b.s, r, chassis, tmp);
                    roll.carry(i, tmp[0], tmp[1]);
                    add(k, tmp[0], tmp[1], tmp[2], i, slotId[i], PATH);
                    break;
                default: // BED
                    bedPoint(0, r, chassis, tmp);
                    roll.carry(i, tmp[0], tmp[1]);
                    add(k, tmp[0], tmp[1], tmp[2], i, slotId[i], BED);
                    break;
            }
        }
        for (int hive = 0; hive < 2; hive++) {
            double s = hives.tipStateAt(hive, tNs);
            for (int side = 0; side < 2; side++) {
                hives.cellContents(hive, side == 0, tNs, contents);
                int placed = 0;
                for (int k = 0; k < KINDS; k++) {
                    int[] list = cellIds[hive][side][k];
                    fit(list, cellIdCount[hive][side], k, contents[k]);
                    for (int j = 0; j < contents[k]; j++) {
                        cellPoint(hive, side == 0, placed++, radius(k), s, tmp);
                        add(k, tmp[0], tmp[1], tmp[2], -1, list[Math.min(j, LIST_MAX - 1)], CELL);
                    }
                }
            }
        }
        FlowerDrain drain = w.drain();
        for (int f = 0; f < FlowerDrain.FLOWERS; f++) {
            int count = Math.max(0, drain.pollen[f]);
            fit(flowerIds[f], flowerIdCount, f, count);
            double r = radius(POLLEN);
            for (int j = 0; j < count; j++) {
                add(POLLEN, drain.axisX[f], drain.axisY[f], FieldConfig.FLOWER_BASE_PLATE_TOP_M + r + 2.0 * r * j, -1,
                        flowerIds[f][Math.min(j, LIST_MAX - 1)], FLOWER);
            }
        }
        int bed = Math.max(0, drain.bedBalls);
        fit(bedIds, bedIdCount, 0, bed);
        for (int j = 0; j < bed; j++) {
            bedPoint(j, radius(POLLEN), chassis, tmp);
            add(POLLEN, tmp[0], tmp[1], tmp[2], -1, bedIds[Math.min(j, LIST_MAX - 1)], BED);
        }
    }

    /** Appends {@code id} to a list (counts in {@code counts[k]}), dropping the oldest when full. */
    private static void push(int[] list, int[] counts, int k, int id) {
        if (counts[k] == LIST_MAX) {
            System.arraycopy(list, 1, list, 0, LIST_MAX - 1);
            counts[k]--;
        }
        list[counts[k]++] = id;
    }

    /** Makes a list exactly {@code want} long: drops the newest past it, or adds fresh synthesized ids. */
    private void fit(int[] list, int[] counts, int k, int want) {
        want = Math.min(want, LIST_MAX);
        if (counts[k] > want) {
            counts[k] = want;
        }
        while (counts[k] < want) {
            list[counts[k]++] = nextSynthId++;
        }
    }

    private void add(int k, double x, double y, double z, int slot, int id, int st) {
        int j = n[k];
        if (j >= CAPACITY) {
            return;
        }
        pos[k][3 * j] = x;
        pos[k][3 * j + 1] = y;
        pos[k][3 * j + 2] = z;
        if (slot >= 0) {
            quat[k][4 * j] = roll.w(slot);
            quat[k][4 * j + 1] = roll.x(slot);
            quat[k][4 * j + 2] = roll.y(slot);
            quat[k][4 * j + 3] = roll.z(slot);
        } else {
            quat[k][4 * j] = 1.0;
            quat[k][4 * j + 1] = 0.0;
            quat[k][4 * j + 2] = 0.0;
            quat[k][4 * j + 3] = 0.0;
        }
        ids[k][j] = id;
        state[k][j] = st;
        n[k] = j + 1;
    }

    /** The orientation of a ball slot now (w, x, y, z), for tests. */
    public double rollW(int slot) {
        return roll.w(slot);
    }

    /** The view id of ball slot {@code i}. */
    public int slotId(int i) {
        return slotId[i];
    }

    /**
     * A PATH ball at path position {@code s} (m from the mouth): mouth (front edge, floor ball height) to the elbow
     * (column shaft) along the lane, then up the column to the top, in the robot frame; then the true chassis pose.
     */
    static void pathPoint(double s, double r, SimChassis c, double[] out) {
        double x0 = IntakeCapture.HALF_LENGTH_M;
        double z0 = r;
        double x1 = QbConfig.Indexer.COLUMN_SHAFT_X_M;
        double z1 = QbConfig.Indexer.COLUMN_SHAFT_Z_M;
        double z2 = QbConfig.Indexer.COLUMN_TOP_Z_M;
        double xr;
        double zr;
        if (s <= IndexerPath.LANE_END_S) {
            double u = Math.max(0.0, s) / IndexerPath.LANE_END_S;
            xr = x0 + u * (x1 - x0);
            zr = z0 + u * (z1 - z0);
        } else {
            double u = Math.min(1.0, (s - IndexerPath.LANE_END_S) / (IndexerPath.LAUNCH_S - IndexerPath.LANE_END_S));
            xr = x1;
            zr = z1 + u * (z2 - z1);
        }
        robotToField(c, xr, 0.0, zr, out);
    }

    /** The {@code j}-th bed ball: a stack just ahead of the robot's front [est]. */
    static void bedPoint(int j, double r, SimChassis c, double[] out) {
        robotToField(c, IntakeCapture.HALF_LENGTH_M + r, 0.0, r + 2.0 * r * j, out);
    }

    private static void robotToField(SimChassis c, double xr, double yr, double zr, double[] out) {
        double cs = StrictMath.cos(c.headingRad);
        double sn = StrictMath.sin(c.headingRad);
        out[0] = c.xM + cs * xr - sn * yr;
        out[1] = c.yM + sn * xr + cs * yr;
        out[2] = zr;
    }

    /**
     * The {@code j}-th rest spot in a CELL at tip state {@code s}: rows of {@link #CELL_ROW} along x across the CELL,
     * centered on the HIVE, resting on the CELL bottom (the up tag row's height, {@code hive.tagRowUp}) when that CELL
     * is up, layers stacked by one NECTAR diameter; then turned with the HIVE from its up stop to {@code s}. The blue
     * HIVE's spots are the half-turn image of the red one's (a row fills from the other end), as the field is.
     */
    void cellPoint(int hive, boolean audience, int j, double r, double s, double[] out) {
        double[] pivot = tmpPivot;
        HiveView.pivotP(hive, pivot);
        double d = FieldConfig.PIECE_NECTAR_DIAMETER_M;
        int row = j / CELL_ROW;
        int col = j % CELL_ROW;
        double x = pivot[0] + (hive == Hives.BLUE ? -1.0 : 1.0) * (col - 0.5 * (CELL_ROW - 1)) * d;
        double y = pivot[1] + (audience ? -1.0 : 1.0) * FieldConfig.HIVE_TAG_ROW_UP_OUT_M;
        double z = FieldConfig.HIVE_TAG_ROW_UP_Z_M + r + row * d;
        hiveView.ride(hive, audience ? 1.0 : -1.0, s, x, y, z, out, 0);
    }

    private final double[] tmpPivot = new double[3];
}
