package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertSame;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.teleop.TeleOpRig;
import org.junit.After;
import org.junit.Test;

public class TeleOpRunnerTest {
    @After
    public void forget() {
        RobotRunner.ALLIANCE_CARRY.picked = null;
    }

    /** The runner is the match source: what it says is what the intent reads next loop. */
    private static void loop(TeleOpRunner run, TeleOpRig r) {
        r.in.match.alliance = run.alliance();
        r.step();
    }

    @Test
    public void teleOpStartsWithAutosAllianceAndTheDriverCanChangeIt() {
        RobotRunner.ALLIANCE_CARRY.picked = Alliance.BLUE;
        TeleOpRunner run = new TeleOpRunner(Bindings.OpMode.QB_TELEOP, "QB TeleOp");
        TeleOpRig r = new TeleOpRig();
        run.adopt(r.prog);
        loop(run, r);
        assertSame(Alliance.BLUE, r.intent().alliance());
        r.hold(0, GamepadInputs.DPAD_LEFT);
        loop(run, r);
        r.releaseAll().play();
        loop(run, r);
        assertSame(Alliance.RED, r.intent().alliance());
        assertSame(Alliance.RED, run.alliance());
    }
}
