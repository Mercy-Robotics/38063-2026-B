package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * S1 pass length in lane-roller encoder travel (proposal/sensors.md "Entry", rule 4; ARCHITECTURE.md 10.2). S1 sits on
 * the section the indexer roller drives, so the roller's travel between the S1 pass start and end is the pass length.
 * Two touching balls make one long pass: longer than {@link #doublePassFactor} times the bench-measured single-ball
 * length for the type, and the pass end adds one more ball.
 * <p>
 * Limit: a pass pushed by the intake while the lane is stopped shows little travel, so two touching balls then count as
 * one; S2 (the count authority at the gate) and the stuck-clear rule are the backup. The lengths are
 * {@code QbTuning.Count} tunables read through the view (bench items [MEASURE]). Pure, allocation-free.
 */
@PortedFrom("skeleton:logic/indexer/PassMeter.java")
public final class PassMeter {
    /** Single-ball pass length, POLLEN (counts) [MEASURE]. */
    public double passLenPollenTicks = 43.0;
    /** Single-ball pass length, NECTAR (counts) [MEASURE]. */
    public double passLenNectarTicks = 55.0;
    /** Longer than this times the single length is two balls [TUNE]. */
    public double doublePassFactor = 1.5;

    private int[] slots;
    private boolean open;
    private double startTicks;
    private double lastLength = Double.NaN;

    private static final String[] NAMES = {"Count.PASS_LEN_POLLEN_TICKS", "Count.PASS_LEN_NECTAR_TICKS", "Count.DOUBLE_PASS_FACTOR"};

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        passLenPollenTicks = Superstructure.read(v, slots[0], passLenPollenTicks);
        passLenNectarTicks = Superstructure.read(v, slots[1], passLenNectarTicks);
        doublePassFactor = Superstructure.read(v, slots[2], doublePassFactor);
    }

    /** An S1 pass start at this roller encoder reading. */
    public void onStart(double ticks) {
        open = !Double.isNaN(ticks);
        startTicks = ticks;
    }

    /** The pass length so far (counts), NaN if no pass is open. */
    public double travel(double ticks) {
        return open ? Math.abs(ticks - startTicks) : Double.NaN;
    }

    /** The single-ball pass length for a type (UNKNOWN uses the POLLEN length, the low and safe side). */
    public double singleLength(BallType type) {
        return type != null && type.isNectar() ? passLenNectarTicks : passLenPollenTicks;
    }

    /** An S1 pass end. Returns true if the pass was two touching balls (add one). */
    public boolean onEnd(double ticks, BallType type) {
        if (!open) {
            return false;
        }
        open = false;
        if (Double.isNaN(ticks)) {
            lastLength = Double.NaN;
            return false;
        }
        lastLength = Math.abs(ticks - startTicks);
        return lastLength > doublePassFactor * singleLength(type);
    }

    public void reset() {
        open = false;
        lastLength = Double.NaN;
    }

    public boolean open() {
        return open;
    }

    /** The last closed pass's length (counts) for the log. */
    public double lastLength() {
        return lastLength;
    }
}
