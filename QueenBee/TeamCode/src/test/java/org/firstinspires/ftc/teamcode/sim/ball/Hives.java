package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.game.Alliance;

/**
 * The HIVEs as the ball world sees them ({@code sim/HivePlant} implements it): which CELL is up, whether a HIVE is
 * swinging, and the up CELL's contents with the tip rule (TEST-PLAN.md 6.5: 8 POLLEN-equivalents, NECTAR 5/3, the
 * starting up CELL holds 3 NECTAR of its HIVE's color [VERIFY on a real HIVE, FL-11]).
 */
public interface Hives {
    int RED = 0;
    int BLUE = 1;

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

    /** Receives a tipped CELL's contents. */
    interface Spill {
        void spill(int hive, boolean audienceSide, int pollen, int redNectar, int blueNectar, long tNs);
    }

    /** The alliance a HIVE belongs to (the red HIVE is red's). */
    static Alliance owner(int hive) {
        return hive == RED ? Alliance.RED : Alliance.BLUE;
    }
}
