package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;

import java.util.SplittableRandom;

/**
 * Ball layouts from the game manual only (manual 10.3.1 staging; positions from the generated {@code FieldConfig} zones,
 * never from field CAD):
 * <ul>
 * <li>each GARDEN: 4 POLLEN in a line against the wall from the GARDEN's corner (the blue GARDEN is the red one's
 * half-turn image);</li>
 * <li>each robot: 4 POLLEN preloaded (ours go into the path; a partner's are not modeled);</li>
 * <li>each FLOWER: 4 POLLEN ({@link FlowerDrain}); each starting up CELL: 3 NECTAR ({@code HivePlant});</li>
 * <li>each ALLIANCE AREA: 5 NECTAR ({@link HumanPlayer}).</li>
 * </ul>
 * {@link #looseAfterAuto} adds POLLEN scattered by AUTO for a TeleOp-start layout [est].
 */
public final class FieldBalls {
    /** POLLEN per GARDEN and per robot preload (manual 10.3.1). */
    public static final int GARDEN_POLLEN = 4;
    public static final int PRELOAD = 4;

    private FieldBalls() {
    }

    /** The manual's match-start layout on the floor and in our robot ({@code preload} balls, 0 to 4). */
    public static void matchStart(BallWorld w, int preload) {
        garden(w, Alliance.RED);
        garden(w, Alliance.BLUE);
        for (int i = 0; i < preload; i++) {
            w.preload(Ball.POLLEN, Alliance.RED);
        }
    }

    /** 4 POLLEN in a line against the audience wall from the GARDEN's outer corner. */
    public static void garden(BallWorld w, Alliance a) {
        double r = 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M;
        double d = FieldConfig.PIECE_POLLEN_DIAMETER_M;
        for (int k = 0; k < GARDEN_POLLEN; k++) {
            double x = FieldConfig.ZONE_GARDEN_RED_X_MIN_M + r + k * d;
            double y = FieldConfig.ZONE_GARDEN_RED_Y_MIN_M + r;
            if (a == Alliance.BLUE) {
                x = FieldConfig.FIELD_SIZE_M - x;
                y = FieldConfig.FIELD_SIZE_M - y;
            }
            w.spawn(Ball.POLLEN, Alliance.RED, x, y);
        }
    }

    /**
     * {@code n} POLLEN scattered on our half of the field away from the HIVEs and the walls (what AUTO left) [est]:
     * seeded, the same layout for the same seed.
     */
    public static void looseAfterAuto(BallWorld w, long seed, int n) {
        SplittableRandom rng = new SplittableRandom(seed);
        double size = FieldConfig.FIELD_SIZE_M;
        double margin = 0.30;
        int placed = 0;
        int tries = 0;
        while (placed < n && tries < 200) {
            tries++;
            double x = margin + rng.nextDouble() * (size / 2.0 - margin);
            double y = margin + rng.nextDouble() * (size - 2.0 * margin);
            if (nearHive(x, y, 0.15)) {
                continue;
            }
            w.spawn(Ball.POLLEN, Alliance.RED, x, y);
            placed++;
        }
    }

    /** True when (x, y) is within {@code pad} of either HIVE's frame footprint. */
    public static boolean nearHive(double x, double y, double pad) {
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        double hx = FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 + pad;
        double hy = FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 + pad;
        return Math.abs(y - mid) <= hy && (Math.abs(x - FieldConfig.HIVE_RED_CENTER_X_M) <= hx
                || Math.abs(x - FieldConfig.HIVE_BLUE_CENTER_X_M) <= hx);
    }
}
