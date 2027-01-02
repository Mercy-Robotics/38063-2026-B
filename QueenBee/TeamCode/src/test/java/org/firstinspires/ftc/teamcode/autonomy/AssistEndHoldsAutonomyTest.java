package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertSame;

import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.nav.NavDriveStep;
import org.firstinspires.ftc.teamcode.nav.PathService;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.teleop.TeleOpDrive;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.firstinspires.ftc.teamcode.teleop.TeleOpRig;
import org.firstinspires.ftc.teamcode.teleop.TestView;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.junit.Test;

public class AssistEndHoldsAutonomyTest {
    private TeleOpRig rig;
    private AutonomousTeleOp teleOp;

    private void run(double seconds) {
        for (int i = (int) Math.round(seconds / TeleOpRig.DT); i > 0; i--) {
            rig.ctx.tS += TeleOpRig.DT;
            rig.ctx.dtS = TeleOpRig.DT;
            rig.ctx.dtCappedS = TeleOpRig.DT;
            rig.s.requests.clear();
            teleOp.update(rig.in, rig.s, rig.ctx, rig.s.requests);
        }
    }

    @Test
    public void autonomousWaitsForRtAfterTheAssistEnds() {
        TestView view = new TestView().setBoolean("Autonomy.ENABLED", true);
        rig = new TeleOpRig(Bindings.OpMode.QB_TELEOP, view);
        rig.hold(0, GamepadInputs.RIGHT_BUMPER).run(1.2);
        rig.releaseAll().step();
        assertSame(TeleOpMode.AUTONOMOUS, rig.intent().mode());
        rig.play().pose(1.0, 0.7, 0.0);
        teleOp = new AutonomousTeleOp(rig.intent(), (TeleOpDrive) rig.prog.driveStep(), WorldStep.NONE, null,
                new RulePlanner(LegTimes.STRAIGHT, new ShotSpots()), new BasicTaskExecution(),
                new NavDriveStep(new TestView(), new PathService()));
        rig.rt(1.0);
        run(0.1);
        assertSame(Assists.Kind.SCORE_SPOT, rig.intent().assists().kind());
        run(2.0); // it never moves: the assist ends, RT still held
        assertSame(Assists.Kind.NONE, rig.intent().assists().kind());
        assertSame(AutonomousTeleOp.State.ASSIST, teleOp.state());
        rig.rt(0.0);
        run(0.1);
        assertNotSame(AutonomousTeleOp.State.ASSIST, teleOp.state());
    }
}
