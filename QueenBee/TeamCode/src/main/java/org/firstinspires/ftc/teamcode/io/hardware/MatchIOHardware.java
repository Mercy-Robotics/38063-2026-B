package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchIO;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * The OpMode phase, kind, and alliance on the robot (ARCHITECTURE.md 6.2), read once at step 3 from the shell's
 * {@link MatchSource}. A missing source reads as {@link MatchInputs.Phase#INIT} (the safe phase). A source that throws
 * keeps the last good reading (INIT before the first one): a failed read in the middle of a match must not drop a
 * running robot back to INIT for a loop (that would stop the mechanism writes and restagger START). The failed reads are
 * counted. Never throws.
 */
public final class MatchIOHardware implements MatchIO {
    private final MatchSource source;
    private final HardwareLoop loop;
    private long readFaults;

    MatchIOHardware(MatchSource source, HardwareLoop loop) {
        this.source = source;
        this.loop = loop;
    }

    @Override
    public void updateInputs(MatchInputs in) {
        if (source == null) {
            in.phase = MatchInputs.Phase.INIT;
            in.started = false;
            in.stopRequested = false;
            loop.phase = in.phase;
            return;
        }
        try {
            MatchInputs.Phase p = source.phase();
            MatchInputs.Kind k = source.kind();
            in.phase = p == null ? MatchInputs.Phase.INIT : p;
            in.started = source.started();
            in.stopRequested = source.stopRequested();
            if (k != null) {
                in.opModeKind = k;
            }
            Alliance a = source.alliance();
            if (a != null) {
                in.alliance = a;
            }
        } catch (Throwable t) {
            readFaults++; // keep the last good phase (INIT before the first good read)
        }
        loop.phase = in.phase;
    }

    /** Reads of the source that threw (each kept the last good phase). */
    long readFaults() {
        return readFaults;
    }
}
