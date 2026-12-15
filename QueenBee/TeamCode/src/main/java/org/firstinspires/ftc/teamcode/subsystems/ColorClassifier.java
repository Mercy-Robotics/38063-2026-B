package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;

/**
 * Types a ball from one S1 color sample (concept-H.md 5: one sample with a short integration at peak proximity; the vote
 * over a pass is {@code Indexer}'s). POLLEN is yellow; NECTAR is red or blue, and "own" depends on the alliance. The hue
 * bands are {@code QbTuning.BallColor} tunables read through the step-3 view ({@link #fill}) [TUNE, bench items].
 * Allocation-free.
 */
@PortedFrom("skeleton:logic/sensing/ColorClassifier.java")
public final class ColorClassifier {
    public double yellowHueMin = 40.0;
    public double yellowHueMax = 90.0;
    public double redHueMax = 20.0;
    public double redHueMinWrap = 335.0;
    public double blueHueMin = 190.0;
    public double blueHueMax = 250.0;
    public double minSaturation = 0.25;

    private int[] slots;

    private static final String[] NAMES = {
            "BallColor.YELLOW_HUE_MIN", "BallColor.YELLOW_HUE_MAX", "BallColor.RED_HUE_MAX", "BallColor.RED_HUE_MIN_WRAP",
            "BallColor.BLUE_HUE_MIN", "BallColor.BLUE_HUE_MAX", "BallColor.MIN_SATURATION"};

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        yellowHueMin = Superstructure.read(v, slots[0], yellowHueMin);
        yellowHueMax = Superstructure.read(v, slots[1], yellowHueMax);
        redHueMax = Superstructure.read(v, slots[2], redHueMax);
        redHueMinWrap = Superstructure.read(v, slots[3], redHueMinWrap);
        blueHueMin = Superstructure.read(v, slots[4], blueHueMin);
        blueHueMax = Superstructure.read(v, slots[5], blueHueMax);
        minSaturation = Superstructure.read(v, slots[6], minSaturation);
    }

    /**
     * @param hue        hue 0 to 360 (degrees of the color wheel)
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

    /** One RGB sample (any scale) typed, allocation-free. */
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

    /** RGB (any scale) to hue in degrees and saturation 0 to 1: {hue, saturation}. Allocates (tests and tools only). */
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
