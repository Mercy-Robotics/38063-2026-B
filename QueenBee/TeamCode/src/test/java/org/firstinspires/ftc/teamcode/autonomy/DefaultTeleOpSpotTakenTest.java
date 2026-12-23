package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.nav.LegGraph;
import org.firstinspires.ftc.teamcode.nav.NavDriveStep;
import org.firstinspires.ftc.teamcode.nav.PathService;
import org.firstinspires.ftc.teamcode.teleop.ForcedPark;
import org.firstinspires.ftc.teamcode.teleop.ParkSpotChooser;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.firstinspires.ftc.teamcode.teleop.TeleOpRig;
import org.firstinspires.ftc.teamcode.world.RobotTracks;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

/** The default TeleOp, not only the AUTONOMOUS mode, sends the forced park off a spot a robot stands on. */
public class DefaultTeleOpSpotTakenTest {
    /** A world with fixed robot tracks. */
    static final class FixedWorld implements WorldStep {
        final WorldTable table = new WorldTable();

        @Override
        public void update(Inputs in, RobotState state, LoopContext ctx) {
        }

        @Override
        public WorldView view() {
            return table;
        }

        void robot(double x, double y) {
            table.robotCount = 1;
            table.robotX[0] = x;
            table.robotY[0] = y;
            table.robotRadius[0] = RobotTracks.ROBOT_RADIUS_M;
            table.robotKind[0] = TrackKind.PARTNER;
            table.robotConf[0] = 1.0;
            table.robotStationaryS[0] = 5.0;
        }
    }

    /** One loop with the production request source; the robot reads as moving, so no stall re-targets the park. */
    private static void step(TeleOpRig r, AutonomousTeleOp a) {
        r.s.vxMPerS = 0.5;
        r.ctx.tS += TeleOpRig.DT;
        r.ctx.dtS = TeleOpRig.DT;
        r.ctx.dtCappedS = TeleOpRig.DT;
        r.ctx.loopIndex++;
        r.s.requests.clear();
        a.update(r.in, r.s, r.ctx, r.s.requests);
        r.prog.drive().step(r.in, r.s, r.ctx, r.drive);
    }

    @Test
    public void aRobotOnTheChosenSpotSendsTheParkToAFreeOne() {
        TeleOpRig r = new TeleOpRig();
        FixedWorld world = new FixedWorld();
        AutonomousTeleOp auto = new AutonomousTeleOp(r.intent(), r.prog.drive(), world, null,
                new RulePlanner(new LegGraph(r.view), new ShotSpots()), new BasicTaskExecution(),
                new NavDriveStep(r.view, new PathService()));
        r.pose(0.6, 1.0, 0.0).play();
        step(r, auto);
        assertNotEquals(TeleOpMode.AUTONOMOUS, r.intent().mode());
        ForcedPark f = r.intent().forcedPark();
        f.start(r.ctx.tS + 12.0 - ForcedPark.TELE_LENGTH_S);
        double end = r.ctx.tS + 12.0;
        while (f.state() != ForcedPark.State.DRIVING && r.ctx.tS < end) {
            step(r, auto);
        }
        assertSame(ForcedPark.State.DRIVING, f.state());
        int spot = f.spot();
        // a partner track stands on our spot, far from us
        double[] p = new double[3];
        ParkSpots.pose(Alliance.RED, spot, 0, p);
        world.robot(p[0], p[1]);
        boolean retargeted = false;
        for (int i = 0; i < 100 && !(retargeted && f.state() == ForcedPark.State.DRIVING); i++) {
            step(r, auto);
            retargeted |= f.state() == ForcedPark.State.RETARGET;
        }
        assertTrue("the park re-targets", retargeted);
        assertSame(ForcedPark.State.DRIVING, f.state());
        assertTrue("another spot in the zone", f.spot() != spot && f.spot() != ParkSpotChooser.NONE);
    }
}
