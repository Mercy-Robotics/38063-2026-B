package org.firstinspires.ftc.teamcode.shot;

/** Why the solver found no shot: the bits of {@code ShotSolution.noShotBits}, logged. Never renumber. */
public final class NoShotReason {
    public static final int OUT_OF_RANGE_NEAR = 1;
    public static final int OUT_OF_RANGE_FAR = 1 << 1;
    public static final int OUT_OF_SURFACE = 1 << 2;
    public static final int HOOD_LIMIT_LOW = 1 << 3;
    public static final int HOOD_LIMIT_HIGH = 1 << 4;
    public static final int WHEEL_LIMIT = 1 << 5;
    public static final int TURRET_LIMIT = 1 << 6;
    public static final int WRONG_SIDE = 1 << 7;
    public static final int OFF_AXIS = 1 << 8;
    public static final int DESCENT = 1 << 9;
    public static final int ARRIVAL = 1 << 10;
    /** The arc hits the HIVE frame. */
    public static final int BLOCKED = 1 << 11;
    /** The release point did not settle in 3 passes. */
    public static final int NOT_CONVERGED = 1 << 12;
    public static final int NO_TARGET = 1 << 13;

    private NoShotReason() {
    }

    /** The lowest set bit, or 0. */
    public static int first(int bits) {
        return bits & -bits;
    }

    public static String name(int bit) {
        switch (bit) {
            case 0:
                return "NONE";
            case OUT_OF_RANGE_NEAR:
                return "OUT_OF_RANGE_NEAR";
            case OUT_OF_RANGE_FAR:
                return "OUT_OF_RANGE_FAR";
            case OUT_OF_SURFACE:
                return "OUT_OF_SURFACE";
            case HOOD_LIMIT_LOW:
                return "HOOD_LIMIT_LOW";
            case HOOD_LIMIT_HIGH:
                return "HOOD_LIMIT_HIGH";
            case WHEEL_LIMIT:
                return "WHEEL_LIMIT";
            case TURRET_LIMIT:
                return "TURRET_LIMIT";
            case WRONG_SIDE:
                return "WRONG_SIDE";
            case OFF_AXIS:
                return "OFF_AXIS";
            case DESCENT:
                return "DESCENT";
            case ARRIVAL:
                return "ARRIVAL";
            case BLOCKED:
                return "BLOCKED";
            case NOT_CONVERGED:
                return "NOT_CONVERGED";
            case NO_TARGET:
                return "NO_TARGET";
            default:
                return "?";
        }
    }
}
