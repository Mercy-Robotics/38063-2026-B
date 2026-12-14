package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.MatchLock;
import org.firstinspires.ftc.teamcode.kinetic.KineticSetup;

/**
 * Queen Bee TeleOp, M0 shell: no robot code yet (rebuilt on the IO pattern in M5). It already follows the match rules that
 * {@code arch/MatchOpModeCompetitionTest} locks: in a {@link MatchLock#MATCH_LOCK} build, {@code init()} turns on Kinetic
 * competition mode (R704, README A13), and this is the only match OpMode whose {@code stop()} may turn it off again.
 * {@code loop()} calls {@code Kinetic.loop()} last.
 */
@TeleOp(name = "QB TeleOp", group = "Queen Bee")
public class QbTeleOp extends OpMode {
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
        if (MatchLock.MATCH_LOCK) {
            // The match is over: clear only this code's own competition-mode request (the Driver Station flag file stays).
            Kinetic.competitionMode(false);
        }
    }
}
