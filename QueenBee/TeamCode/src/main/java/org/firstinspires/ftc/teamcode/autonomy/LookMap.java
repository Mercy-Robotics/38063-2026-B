package org.firstinspires.ftc.teamcode.autonomy;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * Where the webcam has not looked for a while, and the heading that shows the most of it. The camera is fixed to the
 * body, so a drive that is free to turn can look on its way without a stop. Field frame F, SI. No allocation after
 * construction.
 */
public final class LookMap {
    static final int N = 12;
    private static final double CELL_M = FieldFrames.SIZE_M / N;
    /** Half the webcam's horizontal view (rad): 320 px at fx 386. */
    static final double HALF_FOV_RAD = StrictMath.atan(160.0 / 386.3);
    /** The floor the camera places balls on, from the lens (m). */
    private static final double NEAR_M = 0.4;
    private static final double FAR_M = 2.3;
    /** A cell is worth no more after this long unseen (s): out-of-view ball tracks have lost half by then. */
    static final double AGE_S = 30.0;
    /** Balls come to rest against the walls: a wall cell counts this much more [est]. */
    private static final double WALL_WEIGHT = 2.0;
    static final int HEADINGS = 8;
    /** A turn away from the present heading costs this much of the value, per rad [est]. */
    private static final double TURN_COST = 0.15;

    private final double[] seenS = new double[N * N];

    public LookMap() {
        Arrays.fill(seenS, -AGE_S);
    }

    /** A frame from the robot at (x, y, h) at {@code tS}. */
    public void see(double x, double y, double h, double tS) {
        double lx = x + QbConfig.Webcam.CENTER_X_M * StrictMath.cos(h);
        double ly = y + QbConfig.Webcam.CENTER_X_M * StrictMath.sin(h);
        for (int i = 0; i < N * N; i++) {
            if (inView(i, lx, ly, h)) {
                seenS[i] = tS;
            }
        }
    }

    /** A spill lands around (x, y): balls nobody has seen yet. */
    public void spill(double x, double y, double radiusM) {
        for (int i = 0; i < N * N; i++) {
            if (StrictMath.hypot(centerX(i) - x, centerY(i) - y) < radiusM) {
                seenS[i] = Double.NEGATIVE_INFINITY;
            }
        }
    }

    /** The heading at (x, y) with the most unseen floor in view, less the turn from {@code h}. */
    public double heading(double x, double y, double h, double tS) {
        double best = -1.0;
        double pick = h;
        for (int k = 0; k < HEADINGS; k++) {
            double at = k * 2.0 * Math.PI / HEADINGS;
            double score = value(x, y, at, tS) / (1.0 + TURN_COST * Math.abs(FieldFrames.wrapRad(at - h)));
            if (score > best) {
                best = score;
                pick = at;
            }
        }
        return FieldFrames.wrapRad(pick);
    }

    private double value(double x, double y, double h, double tS) {
        double lx = x + QbConfig.Webcam.CENTER_X_M * StrictMath.cos(h);
        double ly = y + QbConfig.Webcam.CENTER_X_M * StrictMath.sin(h);
        double sum = 0.0;
        for (int i = 0; i < N * N; i++) {
            if (inView(i, lx, ly, h)) {
                int col = i % N;
                int row = i / N;
                boolean wall = col == 0 || col == N - 1 || row == 0 || row == N - 1;
                sum += Math.min(AGE_S, tS - seenS[i]) * (wall ? WALL_WEIGHT : 1.0);
            }
        }
        return sum;
    }

    // shortcut: the HIVE frame and robots hide nothing here; add their shadows if the robot looks "through" them
    private static boolean inView(int i, double lx, double ly, double h) {
        double dx = centerX(i) - lx;
        double dy = centerY(i) - ly;
        double d = StrictMath.hypot(dx, dy);
        return d > NEAR_M && d < FAR_M && Math.abs(FieldFrames.wrapRad(StrictMath.atan2(dy, dx) - h)) < HALF_FOV_RAD;
    }

    private static double centerX(int i) {
        return (i % N + 0.5) * CELL_M;
    }

    private static double centerY(int i) {
        return (i / N + 0.5) * CELL_M;
    }
}
