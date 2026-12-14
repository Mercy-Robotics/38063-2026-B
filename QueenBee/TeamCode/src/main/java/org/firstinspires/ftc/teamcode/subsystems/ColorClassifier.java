package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.QbTuning.BallColor;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * Types a ball from one S1 color sample (concept-H.md 5: one sample with a short integration at peak proximity).
 * POLLEN is yellow; NECTAR is red or blue, and "own" depends on the alliance. Thresholds are bench items.
 */
@PortedFrom("skeleton:logic/sensing/ColorClassifier.java")
public final class ColorClassifier {
    private ColorClassifier() {
    }

    /**
     * @param hueDeg     hue 0 to 360
     * @param saturation 0 to 1
     */
    public static BallType classify(double hueDeg, double saturation, Alliance alliance) {
        if (Double.isNaN(hueDeg) || Double.isNaN(saturation) || saturation < BallColor.MIN_SATURATION) {
            return BallType.UNKNOWN;
        }
        double h = ((hueDeg % 360.0) + 360.0) % 360.0;
        if (h >= BallColor.YELLOW_HUE_MIN && h <= BallColor.YELLOW_HUE_MAX) {
            return BallType.POLLEN;
        }
        boolean red = h <= BallColor.RED_HUE_MAX || h >= BallColor.RED_HUE_MIN_WRAP;
        boolean blue = h >= BallColor.BLUE_HUE_MIN && h <= BallColor.BLUE_HUE_MAX;
        if (red) {
            return alliance == Alliance.RED ? BallType.OWN_NECTAR : BallType.OPPONENT_NECTAR;
        }
        if (blue) {
            return alliance == Alliance.BLUE ? BallType.OWN_NECTAR : BallType.OPPONENT_NECTAR;
        }
        return BallType.UNKNOWN;
    }

    /** RGB (any scale) to hue in degrees and saturation 0 to 1: {hue, saturation}. */
    public static double[] hueSaturation(double r, double g, double b) {
        double max = Math.max(r, Math.max(g, b));
        double min = Math.min(r, Math.min(g, b));
        double d = max - min;
        if (max <= 0) {
            return new double[]{Double.NaN, 0.0};
        }
        double sat = d / max;
        if (d == 0) {
            return new double[]{0.0, 0.0};
        }
        double h;
        if (max == r) {
            h = 60.0 * (((g - b) / d) % 6.0);
        } else if (max == g) {
            h = 60.0 * (((b - r) / d) + 2.0);
        } else {
            h = 60.0 * (((r - g) / d) + 4.0);
        }
        if (h < 0) {
            h += 360.0;
        }
        return new double[]{h, sat};
    }
}
