package org.firstinspires.ftc.teamcode.sim.auto;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.autonomy.AutonomousTeleOp;
import org.firstinspires.ftc.teamcode.autonomy.RulePlanner;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.world.WorldView;

/** Where the self-driving TELEOP's 120 s go. {@code -Dtasks=true} also prints every task as it ends. */
final class TimeBudget {
    enum Use { SEARCH, TO_BALL, COLLECT, FLOWER, TO_SPOT, WAIT_NEXT_CELL, WAIT_TO_SHOOT, SHOOTING, PARK, OTHER }

    private static final boolean TASKS = Boolean.getBoolean("tasks");
    private final double[] useS = new double[Use.values().length];
    private final int[] tasks = new int[TaskKind.values().length];
    private double stillS;
    private double lastS = Double.NaN;
    private double lastShotS = -9.0;
    private int launches = -1;
    private String task = "";
    private double taskS;
    private int taskHeld;

    void tick(MatchRunner r, AutonomousTeleOp a, WorldView seen, double tS) {
        if (!(tS > 0.0)) {
            return;
        }
        double dt = Double.isNaN(lastS) ? 0.0 : tS - lastS;
        lastS = tS;
        int n = r.world.balls().launcher().launches;
        if (n != launches) {
            lastShotS = launches < 0 ? lastShotS : tS;
            launches = n;
        }
        RobotState s = r.robot.state();
        double v = Math.hypot(r.world.chassis.vxMps, r.world.chassis.vyMps);
        stillS += v < 0.05 ? dt : 0.0;
        TaskExecution e = a.executor();
        Task t = e.current();
        boolean pull = a.intent().assists().kind() != Assists.Kind.NONE;
        Use u = Use.OTHER;
        if (pull || t.kind == TaskKind.FLOWER_PULL) {
            u = Use.FLOWER;
        } else if (t.kind == TaskKind.SCAN) {
            u = Use.SEARCH;
        } else if (t.kind == TaskKind.PARK) {
            u = Use.PARK;
        } else if (t.kind == TaskKind.SHOOT) {
            u = tS - lastShotS < 0.5 ? Use.SHOOTING : v > 0.15 ? Use.TO_SPOT
                    : s.shot.nextCell ? Use.WAIT_NEXT_CELL : Use.WAIT_TO_SHOOT;
        } else if (t.kind == TaskKind.COLLECT_SEEN) {
            u = Math.hypot(t.xM - s.xM, t.yM - s.yM) < 0.3 ? Use.COLLECT : Use.TO_BALL;
        }
        useS[u.ordinal()] += dt;
        String now = (pull ? "PULL " + a.intent().assists().kind() : t.kind + " " + t.targetId) + (t.onTheMove ? " moving" : "")
                + String.format(Locale.ROOT, " -> (%.2f, %.2f, %.0f)", t.xM, t.yM, Math.toDegrees(t.headingRad));
        if (!now.equals(task)) {
            tasks[t.kind.ordinal()]++;
            if (TASKS) {
                System.out.printf(Locale.ROOT, "    %5.1f %4.1fs %s %s held %d->%d | now at (%.2f, %.2f) balls %d%n", taskS, tS - taskS, task,
                        e.status(), taskHeld, s.sup.heldCount, s.xM, s.yM, known(seen));
            }
            task = now;
            taskS = tS;
            taskHeld = s.sup.heldCount;
        }
        if (TASKS && v < 0.05 && !pull && u != Use.SHOOTING && (int) (tS * 2.0) != (int) ((tS - dt) * 2.0)) {
            org.firstinspires.ftc.teamcode.nav.avoid.AvoidResult av = a.drive().avoid();
            StringBuilder b = new StringBuilder();
            for (int i = 0; i < seen.robotCount(); i++) {
                b.append(String.format(Locale.ROOT, " %s (%.2f, %.2f) %.2f", seen.robotKind(i), seen.robotXM(i), seen.robotYM(i), seen.robotConf(i)));
            }
            System.out.printf(Locale.ROOT, "      still %.1f avoid %d x%.2f nav %b f %.2f l %.2f t %.2f cap %.2f path %d | believed (%.2f, %.2f, %.0f) %s blocked %b %s | true (%.2f, %.2f, %.0f) | lift %s %.3f |%s%n", tS, av.reason, av.scale,
                    a.nav().active(), a.nav().forward(), a.nav().left(), a.nav().turn(), a.nav().speedCap(), a.nav().path().segmentCount, s.xM, s.yM, Math.toDegrees(s.headingRad), s.loc.trust,
                    s.loc.pathBlocked, s.loc.pathBlockReason, r.world.chassis.xM, r.world.chassis.yM, Math.toDegrees(r.world.chassis.headingRad), s.sup.lift, s.sup.liftM, b);
        }
        if (TASKS && t.kind == TaskKind.SHOOT && u != Use.SHOOTING && s.sup.heldCount > 0 && (int) (tS * 2.0) != (int) ((tS - dt) * 2.0)) {
            System.out.printf(Locale.ROOT, "      shot %.1f held %d at (%.2f, %.2f, %.0f) v %.2f %s feasible %b p %.2f next %b bits %x turret %.0f | %s lift %.3f index %s shovel %s refuse %s true held %d | believes %s up, true %s up, tip left %.1f%n", tS, s.sup.heldCount, s.xM, s.yM,
                    Math.toDegrees(s.headingRad), v, s.fire.permit ? "PERMIT" : s.fire.first(), s.shot.feasible, s.shot.pMake, s.shot.nextCell, s.shot.noShotBits, Math.toDegrees(s.shot.turretRad), s.sup.aim,
                    s.sup.liftM, s.sup.index, s.sup.shovel, s.sup.refusal[org.firstinspires.ftc.teamcode.superstructure.Goal.SCORE.ordinal()], r.world.balls().controlled(), seen.ourUpIsAudience() ? "audience" : "rear", r.world.hives().audUpAt(0, r.world.nowNs()) ? "audience" : "rear", 0.0);
        }
        if (TASKS && pull && (int) (tS * 5.0) != (int) ((tS - dt) * 5.0)) {
            SuperState q = s.sup;
            System.out.printf(Locale.ROOT, "      pull %.1f shovel %s %s dock %s pockets %s %s index %s held %d refuse %s at (%.3f, %.3f, %.1f) v %.2f%n", tS, q.shovel, q.refusal[org.firstinspires.ftc.teamcode.superstructure.Goal.FLOWER.ordinal()],
                    a.intent().assists().dock().state() + String.format(" lat %.3f yaw %.2f", a.intent().assists().dock().lateralM(), Math.toDegrees(a.intent().assists().dock().yawRad())), q.pocketLeft, q.pocketRight,
                    q.index, q.heldCount, a.intent().assists().refusal(), s.xM, s.yM, Math.toDegrees(s.headingRad), v);
        }
    }

    private static int known(WorldView w) {
        int k = 0;
        for (int i = 0; i < w.ballCount(); i++) {
            k += w.ballConf(i) >= RulePlanner.MIN_BALL_CONF ? 1 : 0;
        }
        return k;
    }

    void print(int teleTips) {
        StringBuilder b = new StringBuilder("BUDGET");
        for (Use u : Use.values()) {
            b.append(String.format(Locale.ROOT, " %s %.1f", u, useS[u.ordinal()]));
        }
        b.append(String.format(Locale.ROOT, " | standing %.1f | %d TELEOP TIPs, %.1f s each | tasks", stillS, teleTips, 120.0 / Math.max(1, teleTips)));
        for (TaskKind k : TaskKind.values()) {
            if (tasks[k.ordinal()] > 0) {
                b.append(' ').append(k).append('=').append(tasks[k.ordinal()]);
            }
        }
        System.out.println(b);
    }
}
