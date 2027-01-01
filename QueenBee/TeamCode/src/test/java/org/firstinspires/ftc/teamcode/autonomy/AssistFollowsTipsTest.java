package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.nav.NavDriveStep;
import org.firstinspires.ftc.teamcode.nav.PathService;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.teleop.TeleOpDrive;
import org.firstinspires.ftc.teamcode.teleop.TeleOpRig;
import org.firstinspires.ftc.teamcode.teleop.TestView;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

/** The score spot assist (RT) drives to the side whose CELL is up, and keeps that target while it drives. */
public class AssistFollowsTipsTest {
    private final WorldTable world = new WorldTable();
    private TeleOpRig rig;
    private AutonomousTeleOp teleOp;

    private void start(Alliance alliance) {
        rig = new TeleOpRig();
        if (alliance == Alliance.BLUE) {
            rig.hold(0, GamepadInputs.DPAD_RIGHT).step();
            rig.releaseAll().step();
        }
        assertEquals(alliance, rig.intent().alliance());
        rig.play();
        world.worldVersion = 1;
        world.ourUpIsAudience = alliance == Alliance.RED; // the match starts: RED audience side, BLUE rear
        WorldStep step = new WorldStep() {
            @Override
            public void update(Inputs in, RobotState state, LoopContext ctx) {
            }

            @Override
            public WorldView view() {
                return world;
            }
        };
        teleOp = new AutonomousTeleOp(rig.intent(), (TeleOpDrive) rig.prog.driveStep(), step, null, new RulePlanner(LegTimes.STRAIGHT, new ShotSpots()),
                new BasicTaskExecution(), new NavDriveStep(new TestView(), new PathService()));
        rig.pose(1.0, 1.0, 0.0);
        loop();
    }

    private void loop() {
        rig.ctx.tS += TeleOpRig.DT;
        rig.ctx.dtS = TeleOpRig.DT;
        rig.ctx.dtCappedS = TeleOpRig.DT;
        rig.s.requests.clear();
        teleOp.update(rig.in, rig.s, rig.ctx, rig.s.requests);
    }

    /** True when the assist's spot is on the audience side of the field. */
    private boolean spotOnAudienceSide() {
        assertEquals(Assists.Kind.SCORE_SPOT, rig.intent().assists().kind());
        return rig.prog.shotSpots().y(1) < FieldFrames.HALF_M;
    }

    private void press() {
        rig.rt(1.0);
        loop();
    }

    private void release() {
        rig.rt(0.0);
        loop();
    }

    @Test
    public void afterOneTipRedGoesToTheSideWhoseCellIsUp() {
        afterOneTip(Alliance.RED);
    }

    @Test
    public void afterOneTipBlueGoesToTheSideWhoseCellIsUp() {
        afterOneTip(Alliance.BLUE);
    }

    private void afterOneTip(Alliance a) {
        start(a);
        press();
        assertEquals(a + " at the start", world.ourUpIsAudience, spotOnAudienceSide());
        release();
        world.ourUpIsAudience = !world.ourUpIsAudience;
        press();
        assertEquals(a + " after a TIP", world.ourUpIsAudience, spotOnAudienceSide());
    }

    @Test
    public void aTipDuringADriveDoesNotMoveTheTargetUntilTheNextPress() {
        for (Alliance a : Alliance.values()) {
            start(a);
            press();
            boolean first = spotOnAudienceSide();
            world.ourUpIsAudience = !world.ourUpIsAudience;
            world.midTip = true;
            loop();
            assertEquals(a + " held", first, spotOnAudienceSide());
            // the pose goes bad and comes back with the button still held
            rig.s.loc.trust = Trust.LOST;
            loop();
            rig.s.loc.trust = Trust.LOCKED;
            loop();
            assertEquals(a + " resumed", first, spotOnAudienceSide());
            release();
            press();
            assertTrue(a + " pressed again", first != spotOnAudienceSide());
        }
    }
}
