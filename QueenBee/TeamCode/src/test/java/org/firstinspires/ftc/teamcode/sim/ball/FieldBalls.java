package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;

import java.util.SplittableRandom;

/**
 * Ball layouts from manual 10.3.1 and {@code FieldConfig} zones, never field CAD: 4 POLLEN per GARDEN, FLOWER, and
 * our preload; 3 NECTAR per starting up CELL; 5 NECTAR per ALLIANCE AREA.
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

    /** {@code n} seeded POLLEN on our half, clear of the HIVEs and walls [est]. */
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
