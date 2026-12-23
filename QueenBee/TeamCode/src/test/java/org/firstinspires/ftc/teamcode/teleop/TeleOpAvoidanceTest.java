package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.nav.avoid.AvoidResult;
import org.firstinspires.ftc.teamcode.nav.avoid.RuleAvoider;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

/**
 * Where {@code TeleOpDrive} runs the avoider: only in the AUTONOMOUS mode, and never on the
 * forced park's PARKED hold. Each case runs a rig with the {@link RuleAvoider} wired next to a twin without it, loop
 * for loop, and compares the wheel powers.
 */
public class TeleOpAvoidanceTest {
    private static final double X0 = 0.6;
    private static final double Y0 = 1.0;
    private static final double R = 0.3;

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

        /** Track 0 at (x, y), still for {@code stillS}. */
        void robot(double x, double y, TrackKind kind, double stillS) {
            table.robotCount = 1;
            table.robotX[0] = x;
            table.robotY[0] = y;
            table.robotVx[0] = 0.0;
            table.robotVy[0] = 0.0;
            table.robotRadius[0] = R;
            table.robotSigma[0] = 0.0;
            table.robotKind[0] = kind;
            table.robotConf[0] = 1.0;
            table.robotStationaryS[0] = stillS;
        }
    }

    /** A rig in INIT with {@code mode} picked, then PLAY with the forced park due {@code leftS} before the end. */
    private static TeleOpRig rig(TeleOpMode mode, double leftS) {
        TeleOpRig r = new TeleOpRig();
        r.intent().modes().pickInInit(mode);
        r.pose(X0, Y0, 0.0).play().step();
        ForcedPark fp = r.intent().forcedPark();
        fp.start(r.ctx.tS + leftS - ForcedPark.TELE_LENGTH_S);
        return r;
    }

    private static void stepBoth(TeleOpRig a, TeleOpRig b) {
        a.step();
        b.step();
    }

    private static void assertSamePowers(String what, TeleOpRig a, TeleOpRig b) {
        for (int i = 0; i < DriveOutputs.WHEELS; i++) {
            assertEquals(what + " wheel " + i, b.drive.power(i), a.drive.power(i), 0.0);
        }
    }

    /** Both rigs to {@code s}; false when it never came. */
    private static boolean untilBoth(TeleOpRig a, TeleOpRig b, ForcedPark.State s, double maxS) {
        double end = a.ctx.tS + maxS;
        while (a.ctx.tS < end) {
            stepBoth(a, b);
            if (a.intent().forcedPark().state() == s && b.intent().forcedPark().state() == s) {
                return true;
            }
        }
        return false;
    }

    @Test
    public void aPartnerAgainstOurParkedRobotNeverMovesIt() {
        TeleOpRig a = rig(TeleOpMode.AUTONOMOUS, 12.0);
        TeleOpRig ref = rig(TeleOpMode.AUTONOMOUS, 12.0);
        assertSame(TeleOpMode.AUTONOMOUS, a.intent().mode());
        RuleAvoider avoider = new RuleAvoider();
        FixedWorld world = new FixedWorld();
        a.prog.drive().setAvoidance(avoider, world);
        assertTrue(untilBoth(a, ref, ForcedPark.State.DRIVING, 12.0));
        ForcedPark f = a.intent().forcedPark();
        ForcedPark g = ref.intent().forcedPark();
        assertEquals(g.goalX(), f.goalX(), 0.0);
        a.pose(f.goalX(), f.goalY(), f.goalHeading());
        ref.pose(f.goalX(), f.goalY(), f.goalHeading());
        assertTrue(untilBoth(a, ref, ForcedPark.State.PARKED, 1.0));
        // a partner parked against our nose (edge to edge 2 cm, inside the contact distance), still the whole time
        double d = R + StaticKeepOuts.HALF_SIDE_M + 0.02;
        world.robot(f.goalX() + d * Math.cos(f.goalHeading()), f.goalY() + d * Math.sin(f.goalHeading()),
                TrackKind.PARTNER, 5.0);
        for (int i = 0; i < (int) Math.round(2.0 / TeleOpRig.DT); i++) {
            stepBoth(a, ref);
            assertSame(ForcedPark.State.PARKED, f.state());
            assertSamePowers("PARKED hold", a, ref);
            assertEquals("the hold is not filtered", AvoidResult.CLEAR, a.prog.drive().avoid().reason);
        }
        assertEquals("no back-off while parked", 0L, avoider.backoffs());
    }

    @Test
    public void theAvoiderDoesNotHoldThePushBesideAPartnerOff() {
        TeleOpRig a = rig(TeleOpMode.AUTONOMOUS, 12.0);
        TeleOpRig ref = rig(TeleOpMode.AUTONOMOUS, 12.0);
        FixedWorld world = new FixedWorld();
        a.prog.drive().setAvoidance(new RuleAvoider(), world);
        double[] mid = new double[3];
        ParkSpots.pose(Alliance.RED, ParkSpots.MID, 0, mid);
        world.robot(mid[0], mid[1], TrackKind.PARTNER, 5.0);
        double y = mid[1] - 9.0 * 0.0254 - StaticKeepOuts.HALF_SIDE_M - ParkPush.LANE_GAP_M;
        boolean pushed = false;
        while (a.ctx.tS < a.intent().forcedPark().teleEndS()) {
            for (TeleOpRig r : new TeleOpRig[] {a, ref}) {
                r.pose(mid[0], y, 0.0);
                for (int k = 0; k < ParkSpots.COUNT; k++) {
                    r.intent().forcedPark().spotTaken(k, mid[0], mid[1], false, r.s, r.ctx.tS);
                }
            }
            stepBoth(a, ref);
            assertSamePowers("beside the partner", a, ref);
            assertEquals(AvoidResult.CLEAR, a.prog.drive().avoid().reason);
            pushed |= a.intent().forcedPark().state() == ForcedPark.State.PUSHING;
        }
        assertTrue("it pushed", pushed);
    }

    @Test
    public void onlyTheAutonomousModeFiltersMachineCommands() {
        for (TeleOpMode mode : new TeleOpMode[] {TeleOpMode.AUTO_SCORE, TeleOpMode.AUTONOMOUS}) {
            TeleOpRig a = rig(mode, 12.0);
            TeleOpRig ref = rig(mode, 12.0);
            RuleAvoider avoider = new RuleAvoider();
            FixedWorld world = new FixedWorld();
            a.prog.drive().setAvoidance(avoider, world);
            assertTrue(untilBoth(a, ref, ForcedPark.State.DRIVING, 12.0));
            // an opponent parked right on the way to the spot, inside the stop distance
            ForcedPark f = a.intent().forcedPark();
            double dx = f.goalX() - X0;
            double dy = f.goalY() - Y0;
            double n = Math.hypot(dx, dy);
            double c = R + StaticKeepOuts.HALF_DIAGONAL_M + 0.05;
            world.robot(X0 + dx / n * c, Y0 + dy / n * c, TrackKind.OPPONENT, 0.0);
            boolean differed = false;
            for (int i = 0; i < 50; i++) {
                stepBoth(a, ref);
                if (mode != TeleOpMode.AUTONOMOUS) {
                    assertSamePowers(mode + ": unfiltered", a, ref);
                    assertEquals(AvoidResult.CLEAR, a.prog.drive().avoid().reason);
                } else {
                    for (int w = 0; w < DriveOutputs.WHEELS; w++) {
                        differed |= a.drive.power(w) != ref.drive.power(w);
                    }
                }
            }
            if (mode == TeleOpMode.AUTONOMOUS) {
                assertTrue("the AUTONOMOUS mode filters the forced park's drive", differed);
            }
        }
    }
}
