package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * Where the OpMode phase comes from on the robot: the OpMode shell implements it over its {@code opModeIsActive},
 * {@code isStarted}, and {@code isStopRequested} (M5). With no source the robot stays in {@link MatchInputs.Phase#INIT},
 * so nothing moves.
 */
public interface MatchSource {
    MatchInputs.Phase phase();

    boolean started();

    boolean stopRequested();

    MatchInputs.Kind kind();

    /** The alliance the OpMode runs for (logged in {@code MatchInputs}); RED unless the shell's chooser says otherwise. */
    default Alliance alliance() {
        return Alliance.RED;
    }
}
