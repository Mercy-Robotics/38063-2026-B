package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchIO;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * The OpMode phase, kind, and alliance from the shell's {@link MatchSource}. A missing source reads INIT, the safe phase. A
 * source that throws keeps the last good reading: a failed read must not drop a running robot back to INIT for a loop.
 */
public final class MatchIOHardware implements MatchIO {
    private final MatchSource source;
    private final HardwareLoop loop;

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
            // keep the last good phase (INIT before the first good read)
        }
        loop.phase = in.phase;
        loop.teleOp = in.opModeKind == MatchInputs.Kind.TELEOP;
    }
}
