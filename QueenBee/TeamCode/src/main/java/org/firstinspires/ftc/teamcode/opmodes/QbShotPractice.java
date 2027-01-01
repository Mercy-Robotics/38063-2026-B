package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.MatchLock;

/** AIM_ASSIST with a mark for every shot: it fits {@code Shot.ETA0_*} and {@code Shot.DALPHA_*_DEG}. */
@TeleOp(name = "QB Shot Practice", group = "Queen Bee Tuning")
public class QbShotPractice extends OpMode {
    private final TeleOpRunner run = new TeleOpRunner(Bindings.OpMode.QB_SHOT_PRACTICE, "QB Shot Practice");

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
    }
}
