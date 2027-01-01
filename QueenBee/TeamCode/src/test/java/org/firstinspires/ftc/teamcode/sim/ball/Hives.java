package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;

/**
 * The HIVEs as the ball world sees them: which CELL is up, swinging, and its contents with the tip rule (8
 * POLLEN-equivalents, NECTAR 5/3) [VERIFY].
 */
public interface Hives {
    int RED = 0;
    int BLUE = 1;

    /**
     * HIVE half swing from level (rad), {@code hive.halfSwing} in data/field.json [MEASURE]. Only the sim view
     * reads it.
     */
    double HALF_SWING_RAD = FieldConfig.HIVE_HALF_SWING_RAD;

    /** True when {@code hive}'s audience-side CELL is up at {@code tNs} (a state counts once its swing ends). */
    boolean audUpAt(int hive, long tNs);

    /** True while {@code hive} swings or settles. */
    boolean movingAt(int hive, long tNs);

    /** A ball came to rest in the up CELL; returns true when it tips, passing the old contents to {@code spill}. */
    boolean addToUpCell(int hive, int piece, Alliance color, long tNs, Spill spill);

    /** Balls in {@code hive}'s up CELL now: POLLEN plus NECTAR. */
    int upCellCount(int hive, long tNs);

    /** TIPs of {@code hive} caused by balls (ball-world tips). */
    int tipsBy(int hive);

    /** Tip state: +1 at AUD UP, -1 at REAR UP, between during a swing; never past a stop. */
    default double tipStateAt(int hive, long tNs) {
        return audUpAt(hive, tNs) ? 1.0 : -1.0;
    }

    /** One CELL's contents (POLLEN, red, blue NECTAR) into {@code out}. */
    default void cellContents(int hive, boolean audience, long tNs, int[] out) {
        out[0] = audUpAt(hive, tNs) == audience ? upCellCount(hive, tNs) : 0;
        out[1] = 0;
        out[2] = 0;
    }

    /** The live bodies take over from the timed swing and the count rule. */
    default void attach(AirPhysics live) {
    }

    /** Receives a tipped CELL's contents. */
    interface Spill {
        void spill(int hive, boolean audienceSide, int pollen, int redNectar, int blueNectar, long tNs);
    }

    /** The alliance a HIVE belongs to (the red HIVE is red's). */
    static Alliance owner(int hive) {
        return hive == RED ? Alliance.RED : Alliance.BLUE;
    }
}
