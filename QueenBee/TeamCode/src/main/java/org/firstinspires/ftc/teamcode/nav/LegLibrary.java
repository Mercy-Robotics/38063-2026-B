package org.firstinspires.ftc.teamcode.nav;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.avoid.Detour;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;

/**
 * The leg library (AUTO-PLANNER.md 10.1; AUTONOMY.md 7): named key nodes for one alliance and one stored leg per
 * ordered node pair (route length around the HIVE frame, HIVE corners turned, and the drive times with the lift down and
 * up). Built at INIT from the game manual's field numbers ({@link #build}) or loaded from a {@code legs.bin} image
 * ({@link #decode}; {@link #encode} writes it). The leg shape is the {@link Detour} route; live paths (Kinetic) replace
 * it on the worker, and the library stays the cache and the time table behind {@link LegGraph}. Queries never allocate.
 * <p>
 * Node positions are game-manual geometry only (no CAD numbers): the three TeleOp score spots for each up CELL (from the
 * HIVE aim point at the default range and spread, as {@code teleop/ShotSpots} computes them), the GARDEN and LOADING
 * ZONE fronts, the two FLOWER standoffs on our side, the four corners around the HIVE, and the audience and rear centers.
 * BLUE nodes are the RED ones turned a half turn ({@code FieldFrames.flip}).
 */
public final class LegLibrary {
    public static final int SCORE_AUD_0 = 0;
    public static final int SCORE_AUD_1 = 1;
    public static final int SCORE_AUD_2 = 2;
    public static final int SCORE_REAR_0 = 3;
    public static final int SCORE_REAR_1 = 4;
    public static final int SCORE_REAR_2 = 5;
    public static final int GARDEN_FRONT = 6;
    public static final int LOADING_FRONT = 7;
    public static final int FLOWER_WALL = 8;
    public static final int FLOWER_REAR = 9;
    public static final int CORNER_AUD_WALL = 10;
    public static final int CORNER_REAR_WALL = 11;
    public static final int CORNER_AUD_FAR = 12;
    public static final int CORNER_REAR_FAR = 13;
    public static final int CENTER_AUD = 14;
    public static final int CENTER_REAR = 15;
    /** Nodes per alliance. */
    public static final int NODES = 16;
    /** Node names (logs, docs). */
    private static final String[] NAMES = {"scoreAud0", "scoreAud1", "scoreAud2", "scoreRear0", "scoreRear1",
        "scoreRear2", "gardenFront", "loadingFront", "flowerWall", "flowerRear", "cornerAudWall", "cornerRearWall",
        "cornerAudFar", "cornerRearFar", "centerAud", "centerRear"};
    /** {@code legs.bin} magic and version. */
    public static final int MAGIC = 0x51424C47; // "QBLG"
    public static final int VERSION = 1;

    /** The score spot range and spread (the {@code teleop/ShotSpots} defaults). */
    static final double SCORE_RANGE_M = 0.99;
    static final double SCORE_SPREAD_RAD = 0.5;
    /** Standoff from a wall-mounted element to our center (m): half our length plus a 4 in gap [TUNE]. */
    static final double STANDOFF_M = StaticKeepOuts.HALF_SIDE_M + 0.1016;

    private final Alliance alliance;
    private final double[] nx = new double[NODES];
    private final double[] ny = new double[NODES];
    private final double[] nh = new double[NODES];
    /** [from * NODES + to]. */
    private final float[] lengthM = new float[NODES * NODES];
    private final byte[] corners = new byte[NODES * NODES];
    private final float[] timeDownS = new float[NODES * NODES];
    private final float[] timeUpS = new float[NODES * NODES];
    private final double hiveGrow;

    private LegLibrary(Alliance alliance, double hiveGrow) {
        this.alliance = alliance;
        this.hiveGrow = hiveGrow;
    }

    /**
     * Builds the library for {@code alliance} around the HIVE frame grown by {@code hiveGrow} (m), timing each leg with
     * {@code times} (INIT; allocates the tables once).
     */
    public static LegLibrary build(Alliance alliance, double hiveGrow, LegGraph.Profile times) {
        LegLibrary lib = new LegLibrary(alliance, hiveGrow);
        lib.placeNodes();
        Detour d = new Detour();
        for (int a = 0; a < NODES; a++) {
            for (int b = 0; b < NODES; b++) {
                int k = a * NODES + b;
                if (a == b) {
                    continue;
                }
                d.plan(lib.nx[a], lib.ny[a], lib.nx[b], lib.ny[b], hiveGrow);
                lib.lengthM[k] = (float) d.length();
                lib.corners[k] = (byte) d.corners();
                double dh = Math.abs(FieldFrames.wrapRad(lib.nh[b] - lib.nh[a]));
                lib.timeDownS[k] = (float) times.timeS(d.length(), d.corners(), dh, false);
                lib.timeUpS[k] = (float) times.timeS(d.length(), d.corners(), dh, true);
            }
        }
        return lib;
    }

    private void placeNodes() {
        double out = FieldConfig.HIVE_AIM_OUT_M;
        double rx = FieldConfig.HIVE_RED_CENTER_X_M;
        for (int up = 0; up < 2; up++) {
            boolean audienceUp = up == 0;
            double ry = audienceUp ? FieldFrames.HALF_M - out : FieldFrames.HALF_M + out;
            double outAngle = audienceUp ? -0.5 * Math.PI : 0.5 * Math.PI;
            double towardWall = audienceUp ? -1.0 : 1.0;
            for (int i = 0; i < 3; i++) {
                double ang = outAngle + towardWall * (i - 1) * SCORE_SPREAD_RAD;
                set(up * 3 + i, rx + SCORE_RANGE_M * StrictMath.cos(ang), ry + SCORE_RANGE_M * StrictMath.sin(ang), ang);
            }
        }
        double gardenX = 0.5 * (FieldConfig.ZONE_GARDEN_RED_X_MIN_M + FieldConfig.ZONE_GARDEN_RED_X_MAX_M);
        set(GARDEN_FRONT, gardenX, FieldConfig.ZONE_GARDEN_RED_Y_MAX_M + STANDOFF_M + 0.15, -0.5 * Math.PI);
        double loadY = 0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M);
        set(LOADING_FRONT, FieldConfig.ZONE_LOADING_RED_X_MAX_M + STANDOFF_M, loadY, Math.PI);
        set(FLOWER_WALL, FieldConfig.FLOWER_RED_WALL_AXIS_X_M + STANDOFF_M + 0.15, FieldConfig.FLOWER_RED_WALL_AXIS_Y_M,
                Math.PI);
        set(FLOWER_REAR, FieldConfig.FLOWER_REAR_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_Y_M - STANDOFF_M - 0.15,
                0.5 * Math.PI);
        double c = FieldFrames.HALF_M;
        double gx = StaticKeepOuts.HIVE_HALF_X_M + hiveGrow + 0.15;
        double gy = StaticKeepOuts.HIVE_HALF_Y_M + hiveGrow + 0.15;
        set(CORNER_AUD_WALL, c - gx, c - gy, 0.0);
        set(CORNER_REAR_WALL, c - gx, c + gy, 0.0);
        set(CORNER_AUD_FAR, c + gx, c - gy, Math.PI);
        set(CORNER_REAR_FAR, c + gx, c + gy, Math.PI);
        set(CENTER_AUD, c, c - gy, 0.0);
        set(CENTER_REAR, c, c + gy, 0.0);
        if (alliance == Alliance.BLUE) {
            double[] t = new double[3];
            for (int i = 0; i < NODES; i++) {
                FieldFrames.flip(nx[i], ny[i], nh[i], t);
                nx[i] = t[0];
                ny[i] = t[1];
                nh[i] = FieldFrames.wrapRad(t[2]);
            }
        }
    }

    private void set(int i, double x, double y, double h) {
        nx[i] = x;
        ny[i] = y;
        nh[i] = FieldFrames.wrapRad(h);
    }

    // --------------------------------------------------------------------------------------------- queries (no alloc)

    public Alliance alliance() {
        return alliance;
    }

    public double hiveGrow() {
        return hiveGrow;
    }

    public double nodeX(int i) {
        return nx[i];
    }

    public double nodeY(int i) {
        return ny[i];
    }

    public double nodeHeading(int i) {
        return nh[i];
    }

    public static String name(int i) {
        return i >= 0 && i < NODES ? NAMES[i] : "?";
    }

    /** Stored route length from node {@code a} to node {@code b} (m; 0 for a == b). */
    public double lengthM(int a, int b) {
        return lengthM[a * NODES + b];
    }

    /** HIVE corners the stored leg turns at. */
    public int corners(int a, int b) {
        return corners[a * NODES + b];
    }

    /** Stored drive time (s). */
    public double timeS(int a, int b, boolean liftUp) {
        int k = a * NODES + b;
        return liftUp ? timeUpS[k] : timeDownS[k];
    }

    /** The node nearest (x, y), or -1 when none is within {@code maxM}. */
    public int nearest(double x, double y, double maxM) {
        int best = -1;
        double bestD = maxM;
        for (int i = 0; i < NODES; i++) {
            double d = StrictMath.hypot(nx[i] - x, ny[i] - y);
            if (d <= bestD) {
                bestD = d;
                best = i;
            }
        }
        return best;
    }

    // ------------------------------------------------------------------------------------------------ legs.bin image

    /** The {@code legs.bin} image (header: magic, version, alliance, node count, HIVE grow; then nodes and legs). */
    public byte[] encode() {
        int n2 = NODES * NODES;
        ByteBuffer b = ByteBuffer.allocate(4 * 4 + 8 + NODES * 24 + n2 * 13).order(ByteOrder.LITTLE_ENDIAN);
        b.putInt(MAGIC).putInt(VERSION).putInt(alliance.ordinal()).putInt(NODES).putDouble(hiveGrow);
        for (int i = 0; i < NODES; i++) {
            b.putDouble(nx[i]).putDouble(ny[i]).putDouble(nh[i]);
        }
        for (int k = 0; k < n2; k++) {
            b.putFloat(lengthM[k]).put(corners[k]).putFloat(timeDownS[k]).putFloat(timeUpS[k]);
        }
        return b.array();
    }

    /** Reads a {@link #encode} image; throws IllegalArgumentException on a bad header (INIT refuses the cache). */
    public static LegLibrary decode(byte[] image) {
        ByteBuffer b = ByteBuffer.wrap(image).order(ByteOrder.LITTLE_ENDIAN);
        if (image.length < 24 || b.getInt() != MAGIC) {
            throw new IllegalArgumentException("legs.bin: bad magic");
        }
        if (b.getInt() != VERSION) {
            throw new IllegalArgumentException("legs.bin: version mismatch");
        }
        int a = b.getInt();
        if (a < 0 || a >= Alliance.values().length || b.getInt() != NODES) {
            throw new IllegalArgumentException("legs.bin: node list mismatch");
        }
        LegLibrary lib = new LegLibrary(Alliance.values()[a], b.getDouble());
        if (b.remaining() != NODES * 24 + NODES * NODES * 13) {
            throw new IllegalArgumentException("legs.bin: size mismatch");
        }
        for (int i = 0; i < NODES; i++) {
            lib.nx[i] = b.getDouble();
            lib.ny[i] = b.getDouble();
            lib.nh[i] = b.getDouble();
        }
        for (int k = 0; k < NODES * NODES; k++) {
            lib.lengthM[k] = b.getFloat();
            lib.corners[k] = b.get();
            lib.timeDownS[k] = b.getFloat();
            lib.timeUpS[k] = b.getFloat();
        }
        return lib;
    }
}
