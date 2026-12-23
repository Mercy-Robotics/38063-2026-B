package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;

/** Types a ball from one S1 color sample: POLLEN is yellow, and NECTAR is red or blue. */
public final class ColorClassifier {
    public double yellowHueMin = 40.0;
    public double yellowHueMax = 90.0;
    public double redHueMax = 20.0;
    public double redHueMinWrap = 335.0;
    public double blueHueMin = 190.0;
    public double blueHueMax = 250.0;
    public double minSaturation = 0.25;

    /**
     * @param hue 0 to 360
     * @param saturation 0 to 1
     */
    public BallType classify(double hue, double saturation, Alliance alliance) {
        if (Double.isNaN(hue) || Double.isNaN(saturation) || saturation < minSaturation) {
            return BallType.UNKNOWN;
        }
        double h = ((hue % 360.0) + 360.0) % 360.0;
        if (h >= yellowHueMin && h <= yellowHueMax) {
            return BallType.POLLEN;
        }
        boolean red = h <= redHueMax || h >= redHueMinWrap;
        boolean blue = h >= blueHueMin && h <= blueHueMax;
        if (red) {
            return alliance == Alliance.RED ? BallType.OWN_NECTAR : BallType.OPPONENT_NECTAR;
        }
        if (blue) {
            return alliance == Alliance.BLUE ? BallType.OWN_NECTAR : BallType.OPPONENT_NECTAR;
        }
        return BallType.UNKNOWN;
    }

    /** RGB in any scale. */
    public BallType classifyRgb(double r, double g, double b, Alliance alliance) {
        double max = Math.max(r, Math.max(g, b));
        double min = Math.min(r, Math.min(g, b));
        if (!(max > 0.0)) {
            return BallType.UNKNOWN;
        }
        double d = max - min;
        double h;
        if (d == 0.0) {
            h = 0.0;
        } else if (max == r) {
            h = 60.0 * (((g - b) / d) % 6.0);
        } else if (max == g) {
            h = 60.0 * (((b - r) / d) + 2.0);
        } else {
            h = 60.0 * (((r - g) / d) + 4.0);
        }
        if (h < 0.0) {
            h += 360.0;
        }
        return classify(h, d / max, alliance);
    }
}
