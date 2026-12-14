package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.config.MatchLock;
import org.firstinspires.ftc.teamcode.kinetic.KineticSetup;

/**
 * Queen Bee AUTO, M0 shell: no robot code yet (rebuilt in M6). It already follows the match rules that
 * {@code arch/MatchOpModeCompetitionTest} locks: in a {@link MatchLock#MATCH_LOCK} build, {@code init()} turns on Kinetic
 * competition mode (R704, README A13), and {@code stop()} never turns it off, because the AUTO-to-TeleOp transition is part
 * of the match. {@code loop()} calls {@code Kinetic.loop()} last.
 */
@Autonomous(name = "QB Auto", group = "Queen Bee", preselectTeleOp = "QB TeleOp")
public class QbAuto extends OpMode {
    @Override
    public void init() {
        if (MatchLock.MATCH_LOCK) {
            Kinetic.competitionMode(true);
        }
        KineticSetup.once();
        telemetry.addLine("Queen Bee M0: no robot code yet");
        telemetry.update();
    }

    @Override
    public void loop() {
        telemetry.addLine("Queen Bee M0: no robot code yet");
        telemetry.update();
        Kinetic.loop();
    }

    @Override
    public void stop() {
        // Never turns competition mode off: the AUTO-to-TeleOp transition is part of the match (R704).
    }
}
