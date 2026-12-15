package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.io.LedOutputs;

/**
 * The goBILDA RGB indicator (CH servo 5; PORT-MAP.md 6.7): the only writer of {@link LedOutputs}. It runs
 * {@link LedPattern} on this loop's conditions and writes the position and the pattern id (the {@link LedPattern.Light}
 * ordinal shown). The LED is one of the outputs allowed in INIT (ARCHITECTURE.md 5.1). Allocation-free.
 */
public final class Leds {
    private final LedPattern pattern;
    private final LedPattern.In in = new LedPattern.In();

    public Leds(TuningView view) {
        pattern = new LedPattern(view);
    }

    /** This loop's conditions: clear them, fill them, then {@link #write}. */
    public LedPattern.In in() {
        return in;
    }

    /** Runs the table and the limiter and writes the indicator. */
    public void write(double tS, LedOutputs out) {
        out.pos = pattern.update(in, tS);
        out.pattern = pattern.shownLight().ordinal();
    }

    public LedPattern pattern() {
        return pattern;
    }
}
