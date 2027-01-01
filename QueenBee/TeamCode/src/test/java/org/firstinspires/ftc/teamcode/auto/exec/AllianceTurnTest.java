package org.firstinspires.ftc.teamcode.auto.exec;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerConfig;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.auto.routes.TaskScripts;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.DockControllerTest;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.RuleGuards;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.localization.PoseState;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.math.Pose2;
import org.firstinspires.ftc.teamcode.shot.FireReasons;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;
import org.firstinspires.ftc.teamcode.shot.ShotStep;
import org.firstinspires.ftc.teamcode.sim.SimShotSurfaces;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.teleop.TeleOpRig;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;
import org.firstinspires.ftc.teamcode.world.WorldModel;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/** What moves the robot or fires a ball: BLUE must do what RED does, turned half a turn. */
public class AllianceTurnTest {
    private static final double S = FieldFrames.SIZE_M;

    @Test
    public void theTurretAndHoodAimTheSameInTheTurnedWorld() {
        double cx = FieldConfig.HIVE_RED_CENTER_X_M;
        double[][] poses = {{cx, 0.5, 0.5 * Math.PI}, {cx - 0.4, 0.7, 1.0}, {cx, S - 0.5, -0.5 * Math.PI},
                {cx - 0.4, S - 0.7, -1.0}};
        int solved = 0;
        for (boolean up : new boolean[] {true, false}) {
            for (double[] p : poses) {
                Aim r = new Aim(Alliance.RED, up, p);
                Aim b = new Aim(Alliance.BLUE, up, p);
                String at = "up " + up + " at " + p[0] + ", " + p[1];
                assertEquals(at, r.sol.feasible, b.sol.feasible);
                assertEquals(at, TagMap.HIVE_RED, r.step.goalHive());
                assertEquals(at, TagMap.HIVE_BLUE, b.step.goalHive());
                if (r.sol.feasible) {
                    solved++;
                    assertEquals(at + " turret", r.sol.turretRad, b.sol.turretRad, 1e-6);
                    assertEquals(at + " hood", r.sol.hoodRad, b.sol.hoodRad, 1e-6);
                    assertEquals(at + " wheel", r.sol.wheelRadPerS, b.sol.wheelRadPerS, 1e-6);
                }
            }
        }
        assertTrue("shots were solved: " + solved, solved >= 2);
    }

    /** A shot step with a fresh fix at a RED pose, or at the turned one with the turned HIVE state. */
    private static final class Aim {
        final ShotStep step = new ShotStep(ShotParams.defaults(), null, new Alerts(), null, false, null,
                SimShotSurfaces.COMMITTED);
        final ShotSolution sol = new ShotSolution();

        Aim(Alliance a, boolean redUpAudience, double[] red) {
            boolean blue = a == Alliance.BLUE;
            Inputs io = new Inputs();
            io.match.alliance = a;
            io.match.phase = MatchInputs.Phase.RUNNING;
            io.match.opModeKind = MatchInputs.Kind.TELEOP;
            PoseState pose = new PoseState();
            pose.xM = blue ? S - red[0] : red[0];
            pose.yM = blue ? S - red[1] : red[1];
            pose.headingRad = blue ? FieldFrames.wrapRad(red[2] + Math.PI) : red[2];
            pose.fixAgeS = 0.1;
            pose.trust = Trust.LOCKED;
            HiveModel hives = new HiveModel();
            hives.assume(blue ? TagMap.HIVE_BLUE : TagMap.HIVE_RED, blue != redUpAudience);
            LoopContext ctx = new LoopContext();
            FireReasons fire = new FireReasons();
            for (int i = 0; i < 20; i++) {
                ctx.nowNs += 20_000_000L;
                ctx.tS += 0.02;
                step.update(io, pose, true, true, false, hives, ctx, false, 0.0, sol, fire);
            }
        }
    }

    private static TeleOpRig rig(Alliance a, double[] red) {
        TeleOpRig r = new TeleOpRig();
        if (a == Alliance.BLUE) {
            r.hold(0, GamepadInputs.DPAD_RIGHT).step();
            r.releaseAll().step();
        }
        assertEquals(a, r.intent().alliance());
        r.play().step();
        boolean blue = a == Alliance.BLUE;
        r.pose(blue ? S - red[0] : red[0], blue ? S - red[1] : red[1],
                blue ? FieldFrames.wrapRad(red[2] + Math.PI) : red[2]).step();
        return r;
    }

    /** Presses the same control on both robots and compares the robot-frame commands for one second. */
    private static void sameAssist(Assists.Kind kind, double[] red) {
        TeleOpRig r = rig(Alliance.RED, red);
        TeleOpRig b = rig(Alliance.BLUE, red);
        for (TeleOpRig rig : new TeleOpRig[] {r, b}) {
            if (kind == Assists.Kind.SCORE_SPOT) {
                rig.rt(1.0);
            } else if (kind == Assists.Kind.FLOWER) {
                rig.lt(1.0);
            } else {
                rig.hold(0, GamepadInputs.DPAD_DOWN);
            }
        }
        double moved = 0.0;
        for (int i = 0; i < 50; i++) {
            Requests qr = r.step();
            Requests qb = b.step();
            Assists x = r.intent().assists();
            Assists y = b.intent().assists();
            String at = kind + " from " + red[0] + ", " + red[1] + " loop " + i;
            assertSame(at, x.kind(), y.kind());
            assertSame(at, x.refusal(), y.refusal());
            assertSame(at, qr.goal(), qb.goal());
            assertEquals(at + " forward", x.forward(), y.forward(), 1e-6);
            assertEquals(at + " left", x.left(), y.left(), 1e-6);
            assertEquals(at + " turn", x.turn(), y.turn(), 1e-6);
            moved += Math.abs(x.forward()) + Math.abs(x.left()) + Math.abs(x.turn());
        }
        assertTrue(kind + " from " + red[0] + ", " + red[1] + " moves", moved > 0.0);
    }

    @Test
    public void theScoreSpotAssistTurnsWithTheField() {
        sameAssist(Assists.Kind.SCORE_SPOT, new double[] {1.0, 0.7, 0.0});
        sameAssist(Assists.Kind.SCORE_SPOT, new double[] {0.6, 2.8, 2.0});
    }

    @Test
    public void theFlowerDockTurnsWithTheField() {
        double[] axis = new double[2];
        for (int i = 0; i < 2; i++) {
            Assists.flowerAxis(Alliance.RED, i, axis);
            double[] n = DockControllerTest.wallNormal(axis);
            sameAssist(Assists.Kind.FLOWER,
                    new double[] {axis[0] - n[0] * 0.6, axis[1] - n[1] * 0.6, Math.atan2(n[1], n[0])});
        }
    }

    @Test
    public void theParkAssistTurnsWithTheField() {
        sameAssist(Assists.Kind.PARK, new double[] {0.6, 1.0, 0.0});
        sameAssist(Assists.Kind.PARK, new double[] {1.4, 3.0, -2.0});
    }

    /** The field goals of one script step from the script's start, up to 3 s with the robot put on each goal. */
    private static List<double[]> goals(Task task, Pose2 start, boolean blue) {
        TaskExecutor ex = new TaskExecutor(PlannerConfig.defaults());
        WorldSnapshot snap = new WorldSnapshot();
        snap.clearToStart();
        snap.partnerPreset = PartnerPreset.P6_DONOR.ordinal();
        ex.bind(snap, blue);
        Alliance a = blue ? Alliance.BLUE : Alliance.RED;
        Pose2 p = a.fromRed(start, FieldPoints.SIZE_IN);
        RobotState s = new RobotState();
        s.xM = FieldFrames.toMeters(p.x);
        s.yM = FieldFrames.toMeters(p.y);
        s.headingRad = p.heading;
        s.sup.heldCount = 4;
        s.sup.countKnown = true;
        Inputs in = new Inputs();
        LoopContext ctx = new LoopContext();
        ctx.dtS = 0.01;
        Requests req = new Requests();
        DriveGoal goal = new DriveGoal();
        List<double[]> out = new ArrayList<>();
        ex.start(task);
        TaskExecution.Status st = TaskExecution.Status.RUNNING;
        for (int i = 0; i < 300 && st == TaskExecution.Status.RUNNING; i++) {
            req.clear();
            ctx.tS += ctx.dtS;
            st = ex.tick(in, s, ctx, req, goal);
            out.add(new double[] {goal.mode, goal.goalXM, goal.goalYM, goal.goalHeadingRad});
            if (goal.mode == DriveGoal.MODE_POSE) {
                s.xM = goal.goalXM;
                s.yM = goal.goalYM;
                s.headingRad = goal.goalHeadingRad;
            }
        }
        return out;
    }

    @Test
    public void everyScriptedRouteStartsAndDrivesTurned() {
        int poseGoals = 0;
        for (int c = 0; c < TaskScripts.all().size(); c++) {
            Pose2 start = TaskScripts.startPoseIn(TaskScripts.all().get(c));
            Pose2 turned = Alliance.BLUE.fromRed(start, FieldPoints.SIZE_IN);
            assertEquals(FieldPoints.SIZE_IN - start.x, turned.x, 1e-9);
            assertEquals(FieldPoints.SIZE_IN - start.y, turned.y, 1e-9);
            assertEquals(0.0, FieldFrames.wrapRad(turned.heading - start.heading - Math.PI), 1e-9);
            for (int k = 0; k < TaskScripts.all().get(c).length(); k++) {
                Task task = new Task();
                TaskScripts.all().get(c).step(k, task);
                List<double[]> r = goals(task, start, false);
                List<double[]> b = goals(task, start, true);
                String at = TaskScripts.all().get(c).id() + " step " + k + " " + task.kind;
                assertEquals(at, r.size(), b.size());
                for (int i = 0; i < r.size(); i++) {
                    assertEquals(at, r.get(i)[0], b.get(i)[0], 0.0);
                    if (r.get(i)[0] == DriveGoal.MODE_POSE) {
                        poseGoals++;
                        assertEquals(at + " x", S - r.get(i)[1], b.get(i)[1], 1e-6);
                        assertEquals(at + " y", S - r.get(i)[2], b.get(i)[2], 1e-6);
                        assertEquals(at + " heading", 0.0,
                                FieldFrames.wrapRad(b.get(i)[3] - r.get(i)[3] - Math.PI), 1e-6);
                    }
                }
            }
        }
        assertTrue("the routes drive", poseGoals > 0);
    }

    @Test
    public void theTipFallZoneAndTheG402HalfTurnWithTheField() {
        RuleGuards.In red = new RuleGuards.In();
        RuleGuards.In blue = new RuleGuards.In();
        red.auto = blue.auto = true;
        red.running = blue.running = true;
        red.poseValid = blue.poseValid = true;
        blue.alliance = Alliance.BLUE;
        int inside = 0;
        int crossed = 0;
        for (double x = 0.2; x < S; x += 0.23) {
            for (double y = 0.2; y < S; y += 0.23) {
                for (boolean up : new boolean[] {true, false}) {
                    boolean in = AutoDriveStep.inFallZone(true, up, x, y, 0.7);
                    assertEquals(x + ", " + y + " up " + up, in,
                            AutoDriveStep.inFallZone(false, !up, S - x, S - y, 0.7 + Math.PI));
                    inside += in ? 1 : 0;
                }
                red.xM = x;
                red.yM = y;
                red.headingRad = 0.7;
                red.vxMps = 0.8;
                blue.xM = S - x;
                blue.yM = S - y;
                blue.headingRad = 0.7 + Math.PI;
                blue.vxMps = -0.8;
                assertEquals(x + ", " + y, RuleGuards.crossesCenter(red), RuleGuards.crossesCenter(blue));
                crossed += RuleGuards.crossesCenter(red) ? 1 : 0;
            }
        }
        assertTrue("both zones were sampled inside", inside > 0 && crossed > 0);
    }

    private static WorldView atStart(Alliance a, PartnerPreset p) {
        WorldModel w = new WorldModel(p);
        Inputs in = new Inputs();
        in.match.alliance = a;
        in.match.phase = MatchInputs.Phase.INIT;
        w.update(in, new RobotState(), new LoopContext());
        return w.view();
    }

    private static String ball(double x, double y, BallKind k, double conf) {
        return String.format("%.4f %.4f %s %.3f", x, y, k, conf);
    }

    @Test
    public void theHiveStartSideAndTheStartPriorsTurnWithTheField() {
        for (PartnerPreset p : PartnerPreset.values()) {
            WorldView r = atStart(Alliance.RED, p);
            WorldView b = atStart(Alliance.BLUE, p);
            assertTrue("RED starts audience up", r.ourUpIsAudience());
            assertTrue("BLUE starts rear up", !b.ourUpIsAudience());
            assertTrue(p + " seeds the field", r.ballCount() > 0);
            assertEquals(p.toString(), r.ballCount(), b.ballCount());
            List<String> turned = new ArrayList<>();
            List<String> got = new ArrayList<>();
            for (int i = 0; i < r.ballCount(); i++) {
                BallKind k = r.ballKind(i) == BallKind.NECTAR_RED ? BallKind.NECTAR_BLUE
                        : r.ballKind(i) == BallKind.NECTAR_BLUE ? BallKind.NECTAR_RED : r.ballKind(i);
                turned.add(ball(S - r.ballXM(i), S - r.ballYM(i), k, r.ballConf(i)));
                got.add(ball(b.ballXM(i), b.ballYM(i), b.ballKind(i), b.ballConf(i)));
            }
            turned.sort(null);
            got.sort(null);
            assertEquals(p.toString(), turned, got);
        }
    }
}
