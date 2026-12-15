package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;

/**
 * The HIVEs as the ball world sees them ({@code sim/HivePlant} implements it): which CELL is up, whether a HIVE is
 * swinging, and the up CELL's contents with the tip rule (TEST-PLAN.md 6.5: 8 POLLEN-equivalents, NECTAR 5/3, the
 * starting up CELL holds 3 NECTAR of its HIVE's color [VERIFY on a real HIVE, FL-11]).
 */
public interface Hives {
    int RED = 0;
    int BLUE = 1;

    /**
     * The HIVE's half swing, level to either stop (rad): {@code hive.halfSwing} in data/field.json, 30 deg [MEASURE on a
     * real HIVE, FL-11], the stop of Kinetic's viewer contract (G47: +/-0.5236 rad) with no manual basis (the manual
     * gives two stable states and no angle). Only the sim view reads it (SIM-3D-DESIGN 3.3: the view draws a HIVE at
     * the tip state s times this angle). It replaced an interim value derived from the two field.json tag rows, which
     * sit at different radii from the pivot and so are not one rigid point (the rigid tag-row fix, MV-1a part 2, is
     * still open; the simulated camera's tags still follow the two rows).
     */
    double HALF_SWING_RAD = FieldConfig.HIVE_HALF_SWING_RAD;

    /** True when {@code hive}'s audience-side CELL is up at {@code tNs} (a state counts once its swing ends). */
    boolean audUpAt(int hive, long tNs);

    /** True while {@code hive} swings or settles. */
    boolean movingAt(int hive, long tNs);

    /**
     * A ball came to rest in {@code hive}'s up CELL at {@code tNs}. Returns true when it tips the HIVE; the old up CELL's
     * contents are then passed to {@code spill} (POLLEN, red NECTAR, blue NECTAR) and the CELL empties.
     */
    boolean addToUpCell(int hive, int piece, Alliance color, long tNs, Spill spill);

    /** Balls in {@code hive}'s up CELL now: POLLEN plus NECTAR. */
    int upCellCount(int hive, long tNs);

    /** TIPs of {@code hive} caused by balls (ball-world tips). */
    int tipsBy(int hive);

    /**
     * The normalized tip state s of {@code hive} at {@code tNs} (SIM-3D-DESIGN 3.3, {@code Sim/Hive/<c>/Tip}): +1 at the
     * AUD UP stop (audience-side CELL up), -1 at the REAR UP stop, between them during a swing, and a small bounce back
     * toward level while it settles (never past a stop). The default is the settled state only.
     */
    default double tipStateAt(int hive, long tNs) {
        return audUpAt(hive, tNs) ? 1.0 : -1.0;
    }

    /**
     * Fills {@code out} with one CELL's contents of {@code hive}: POLLEN, red NECTAR, blue NECTAR; the audience-side
     * CELL when {@code audience}, else the rear one. The default reports the up CELL's count as POLLEN.
     */
    default void cellContents(int hive, boolean audience, long tNs, int[] out) {
        out[0] = audUpAt(hive, tNs) == audience ? upCellCount(hive, tNs) : 0;
        out[1] = 0;
        out[2] = 0;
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
