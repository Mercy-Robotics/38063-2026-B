package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.MatchLock;

/** The TeleOp with the StarterBot layout, MANUAL from INIT. */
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
            // The match is over: clears only this code's own request.
            Kinetic.competitionMode(false);
        }
    }
}
