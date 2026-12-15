package org.firstinspires.ftc.teamcode.shot;

/**
 * Why the solver found no shot (SHOT-PHYSICS.md 9.7): 14 bits in {@code ShotSolution.noShotBits}, each set when it
 * blocked every candidate. The fire gate shows {@code NO_SOLUTION} with {@link #first} as its sub-reason. Out of range
 * is refused, never clamped.
 */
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
    /** The arc hits an obstacle (the HIVE frame). */
    public static final int BLOCKED = 1 << 11;
    /** The release-point fixed point did not settle in 3 passes. */
    public static final int NOT_CONVERGED = 1 << 12;
    public static final int NO_TARGET = 1 << 13;

    /** The number of bits. */
    public static final int COUNT = 14;
    /** Every bit. */
    public static final int ALL = (1 << COUNT) - 1;

    private NoShotReason() {
    }

    /** The lowest set bit of {@code bits} (0 when none). */
    public static int first(int bits) {
        return bits & -bits;
    }

    /** The bit at index {@code i} (0 to 13). */
    public static int bit(int i) {
        return 1 << i;
    }

    /** The name of one bit (a constant string, no allocation); "NONE" for 0, "?" for anything else. */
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
