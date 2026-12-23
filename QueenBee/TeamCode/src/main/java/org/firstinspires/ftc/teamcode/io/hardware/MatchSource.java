package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/** The OpMode phase, from the OpMode shell. With no source the robot stays in INIT, so nothing moves. */
public interface MatchSource {
    MatchInputs.Phase phase();

    boolean started();

    boolean stopRequested();

    MatchInputs.Kind kind();

    default Alliance alliance() {
        return Alliance.RED;
    }
}
