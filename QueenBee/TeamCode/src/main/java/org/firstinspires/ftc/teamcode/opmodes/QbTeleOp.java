package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.MatchLock;

/**
 * Queen Bee TeleOp (M5): a shell over {@link TeleOpRunner} (the production {@code Robot} with the TeleOp program and
 * the superstructure; mode picked in INIT, AUTO_SCORE by default). It follows the match rules that
 * {@code arch/MatchOpModeCompetitionTest} locks: in a {@link MatchLock#MATCH_LOCK} build, {@code init()} turns on Kinetic
 * competition mode first (R704, README A13), and this TeleOp's {@code stop()} may turn it off again. {@code loop()} calls
 * {@code Kinetic.loop()} last.
 */
@TeleOp(name = "QB TeleOp", group = "Queen Bee")
public class QbTeleOp extends OpMode {
    private final TeleOpRunner run = new TeleOpRunner(Bindings.OpMode.QB_TELEOP, "QB TeleOp");

    @Override
    public void init() {
        if (MatchLock.MATCH_LOCK) {
            Kinetic.competitionMode(true);
        }
        run.init(this);
    }

    @Override
    public void init_loop() {
        run.loop();
        Kinetic.loop();
    }

    @Override
    public void start() {
        run.start();
    }

    @Override
    public void loop() {
        run.loop();
        Kinetic.loop();
    }

    @Override
    public void stop() {
        run.stop();
        if (MatchLock.MATCH_LOCK) {
            // The match is over: clear only this code's own competition-mode request (the Driver Station flag file stays).
            Kinetic.competitionMode(false);
        }
    }
}
