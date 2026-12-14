package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchIO;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/** The OpMode's phase, set by the {@link MatchRunner} (INIT, then START, then STOP). */
public final class MatchIOSim implements MatchIO {
    MatchInputs.Phase phase = MatchInputs.Phase.INIT;
    MatchInputs.Kind kind = MatchInputs.Kind.TELEOP;
    Alliance alliance = Alliance.RED;

    MatchIOSim() {
    }

    @Override
    public void updateInputs(MatchInputs in) {
        in.phase = phase;
        in.started = phase != MatchInputs.Phase.INIT;
        in.stopRequested = phase == MatchInputs.Phase.STOPPED;
        in.opModeKind = kind;
        in.alliance = alliance;
    }
}
