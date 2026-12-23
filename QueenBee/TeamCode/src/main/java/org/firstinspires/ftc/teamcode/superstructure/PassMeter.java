package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * The length of an S1 pass in lane-roller encoder travel. Two touching balls make one long pass, which counts as two. A
 * pass pushed by the intake while the lane is stopped shows little travel, so it counts as one; S2 is the backup.
 */
public final class PassMeter {
    /** Single-ball pass length (counts). MEASURE */
    public double passLenPollenTicks = 43.0;
    public double passLenNectarTicks = 55.0;
    /** Longer than this times the single length is two balls. */
    public double doublePassFactor = 1.5;

    private static final String[] NAMES = {"Count.PASS_LEN_POLLEN_TICKS", "Count.PASS_LEN_NECTAR_TICKS"};
    private final Tunables tunables = new Tunables(NAMES);
    private boolean open;
    private double startTicks;

    public void fill(TuningView v) {
        if (tunables.use(v)) {
            passLenPollenTicks = tunables.get(0, passLenPollenTicks);
            passLenNectarTicks = tunables.get(1, passLenNectarTicks);
        }
    }

    public void onStart(double ticks) {
        open = !Double.isNaN(ticks);
        startTicks = ticks;
    }

    /** UNKNOWN uses the POLLEN length. */
    public double singleLength(BallType type) {
        return type != null && type.isNectar() ? passLenNectarTicks : passLenPollenTicks;
    }

    /** Returns true if the pass was two touching balls. */
    public boolean onEnd(double ticks, BallType type) {
        if (!open) {
            return false;
        }
        open = false;
        return !Double.isNaN(ticks) && Math.abs(ticks - startTicks) > doublePassFactor * singleLength(type);
    }

    public void reset() {
        open = false;
    }

    public boolean open() {
        return open;
    }
}
