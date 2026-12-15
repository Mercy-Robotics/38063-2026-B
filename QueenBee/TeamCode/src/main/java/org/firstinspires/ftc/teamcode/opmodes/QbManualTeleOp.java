package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.MatchLock;

/**
 * Queen Bee MANUAL TeleOp (M5, decision P7): the StarterBot layout, MANUAL from INIT (RS 1 s still switches), as a shell
 * over {@link TeleOpRunner}. The same match rules as {@code QbTeleOp}: competition mode first in {@code init()} under
 * {@link MatchLock#MATCH_LOCK}, cleared only by a TeleOp {@code stop()}, and {@code Kinetic.loop()} last in
 * {@code loop()} ({@code arch/MatchOpModeCompetitionTest}).
 */
@TeleOp(name = "QB Manual TeleOp", group = "Queen Bee")
public class QbManualTeleOp extends OpMode {
    private final TeleOpRunner run = new TeleOpRunner(Bindings.OpMode.QB_MANUAL_TELEOP, "QB Manual TeleOp");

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
