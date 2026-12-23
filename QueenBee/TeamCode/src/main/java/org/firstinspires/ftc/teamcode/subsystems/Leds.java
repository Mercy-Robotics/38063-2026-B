package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.io.LedOutputs;

/** The RGB indicator: the only writer of {@link LedOutputs}. It is allowed in INIT. */
public final class Leds {
    private final LedPattern pattern = new LedPattern();
    private final LedPattern.In in = new LedPattern.In();

    /** Clear and fill this each loop, then call {@link #write}. */
    public LedPattern.In in() {
        return in;
    }

    public void write(double tS, LedOutputs out) {
        out.pos = pattern.update(in, tS);
        out.pattern = pattern.shownLight().ordinal();
    }

    public LedPattern pattern() {
        return pattern;
    }
}
