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
import org.firstinspires.ftc.teamcode.world.BallKind;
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
    private boolean shooting;
    private String ball = "";
    private int trips;
    private int single;
    private int partLoads;
    private int nearLeft;
    private int crowdLeft;
    private int picked;
    private int pickups;
    private int gone;
    private double emptyS;
    private double runS;
    private SuperState.Shovel shovelWas = SuperState.Shovel.STOW;
    private int swings;
    private int ontoBall;
    private int lastTruth;
    private double truthS;
    private double offAtS;
    private double settledS;
    private double offS;
    private int cell = -9;
    private boolean side;
    private int load;
    private String lane = "";
    private int lastOpp;
    /** From the start of each SHOOT leg, and from its last stop, to its first shot. */
    private boolean legWaits;
    private double arriveS = Double.NaN;
    private int legs;
    private double toShotS;
    private double arriveWaitS;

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
            if (legWaits) {
                legWaits = false;
                legs++;
                toShotS += tS - taskS;
                arriveWaitS += Double.isNaN(arriveS) ? 0.0 : tS - arriveS;
                if (TASKS) {
                    System.out.printf(Locale.ROOT, "      first shot %.2f s after the leg starts, %.2f s after it stops%n", tS - taskS, Double.isNaN(arriveS) ? 0.0 : tS - arriveS);
                }
            }
        }
        RobotState s = r.robot.state();
        double v = Math.hypot(r.world.chassis.vxMps, r.world.chassis.vyMps);
        if (v > 0.15) {
            arriveS = Double.NaN; // still on the way
        } else if (Double.isNaN(arriveS)) {
            arriveS = tS;
        }
        int truth = r.world.balls().controlled();
        int opp = r.world.balls().opponentNectar();
        if (TASKS && opp != lastOpp) {
            System.out.printf(Locale.ROOT, "OPPONENT %.3f %d%n", tS, opp);
            lastOpp = opp;
        }
        if (TASKS && truth != lastTruth) {
            System.out.printf(Locale.ROOT, "TRUE %.3f %d held %d%n", tS, truth, s.sup.heldCount);
        }
        if (TASKS && truth > 0 && (truth != s.sup.heldCount || r.world.balls().path().ball(truth > r.world.balls().path().count() ? 0 : r.world.balls().path().count() - 1) != null)) {
            StringBuilder b = new StringBuilder();
            for (int i = 0; i < r.world.balls().path().count(); i++) {
                b.append(String.format(Locale.ROOT, " %.3f%s", r.world.balls().path().ball(i).s, r.world.balls().path().ball(i).piece == 0 ? "" : "n"));
            }
            String p = b.toString();
            if (!p.equals(lane)) {
                System.out.printf(Locale.ROOT, "LANE %.3f held %d s1 %b s2 %b %s%n", tS, s.sup.heldCount, s.sup.s2Fault, s.sup.ballStaged, p);
                lane = p;
            }
        }
        swing(r, s, tS);
        runS += dt;
        emptyS += truth == 0 && v > 0.15 ? dt : 0.0;
        picked += Math.max(0, truth - Math.max(0, lastTruth));
        if (truth != lastTruth) {
            lastTruth = truth;
            truthS = tS;
        } else if (tS - truthS > 1.0) {
            settledS += dt;
            if (truth != s.sup.heldCount) {
                offS += dt;
                if (TASKS && offAtS != truthS) {
                    offAtS = truthS;
                    System.out.printf(Locale.ROOT, "      miscount %.1f true %d held %d known %b%n", tS, truth, s.sup.heldCount, s.sup.countKnown);
                }
            }
        }
        int c = r.robot.shotStep().cells().thirds();
        boolean up = seen.ourUpIsAudience();
        if (TASKS && (c != cell || up != side)) {
            System.out.printf(Locale.ROOT, "      count %.2f %d -> %d believes %s up, true %s%n", tS, cell, c, up ? "audience" : "rear",
                    r.world.hives().audUpAt(0, r.world.nowNs()) ? "audience" : "rear");
            cell = c;
            side = up;
        }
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
                System.out.printf(Locale.ROOT, "    %5.1f %4.1fs %s %s held %d->%d true %d | now at (%.2f, %.2f) balls %d%s%n", taskS, tS - taskS, task,
                        e.status(), taskHeld, s.sup.heldCount, r.world.balls().controlled(), s.xM, s.yM, known(seen), ball);
            }
            if (t.kind == TaskKind.SHOOT && !shooting && s.sup.heldCount > 0) {
                trips++;
                left(r, s, seen, tS);
                single += r.world.balls().controlled() == 1 ? 1 : 0;
                load += r.world.balls().controlled();
            }
            shooting = t.kind == TaskKind.SHOOT;
            if (t.kind == TaskKind.COLLECT_SEEN) {
                pickups++;
                gone += off(r, t) > 0.3 ? 1 : 0;
            }
            ball = t.kind != TaskKind.COLLECT_SEEN ? "" : String.format(Locale.ROOT, " | plan %.1f s, ball was %.2f off, conf %.2f", t.durationS, off(r, t),
                    t.targetId >= 0 ? seen.ballConf(t.targetId) : 0.0);
            task = now;
            taskS = tS;
            legWaits = t.kind == TaskKind.SHOOT && !pull;
            arriveS = Double.NaN;
            taskHeld = s.sup.heldCount;
        }
        if (TASKS && v > 0.05 && !pull && (int) (tS * 2.0) != (int) ((tS - dt) * 2.0)) {
            org.firstinspires.ftc.teamcode.nav.avoid.AvoidResult av = a.drive().avoid();
            System.out.printf(Locale.ROOT, "      go %.1f %s %s (%.2f, %.2f, %.0f) v %.2f goal mode %d cmd f %.2f l %.2f t %.2f avoid %d x%.2f path %d repaths %d |%s%n", tS, t.kind, u, s.xM, s.yM,
                    Math.toDegrees(s.headingRad), v, a.nav().path().segmentCount, a.nav().forward(), a.nav().left(), a.nav().turn(), av.reason, av.scale, a.nav().path().segmentCount, a.nav().repaths(), tracks(seen));
        }
        if (TASKS && v < 0.05 && !pull && u != Use.SHOOTING && (int) (tS * 2.0) != (int) ((tS - dt) * 2.0)) {
            org.firstinspires.ftc.teamcode.nav.avoid.AvoidResult av = a.drive().avoid();
            System.out.printf(Locale.ROOT, "      still %.1f avoid %d x%.2f nav %b f %.2f l %.2f t %.2f cap %.2f path %d | believed (%.2f, %.2f, %.0f) %s blocked %b %s | true (%.2f, %.2f, %.0f) | lift %s %.3f |%s%n", tS, av.reason, av.scale,
                    a.nav().active(), a.nav().forward(), a.nav().left(), a.nav().turn(), a.nav().speedCap(), a.nav().path().segmentCount, s.xM, s.yM, Math.toDegrees(s.headingRad), s.loc.trust,
                    s.loc.pathBlocked, s.loc.pathBlockReason, r.world.chassis.xM, r.world.chassis.yM, Math.toDegrees(r.world.chassis.headingRad), s.sup.lift, s.sup.liftM, tracks(seen));
        }
        if (TASKS && t.kind == TaskKind.SHOOT && u != Use.SHOOTING && s.sup.heldCount > 0 && (int) (tS * 2.0) != (int) ((tS - dt) * 2.0)) {
            System.out.printf(Locale.ROOT, "      ahead %.1f %s cold %b %s asked %b %.2f s, feasible %b raise %.2f bits %x wheel %.0f hood %.0f | now %b raise %.2f wheel %.0f | wheel is %.0f hood %.0f%n", tS, s.shotAhead.piece, s.shotAhead.coldStart, s.sup.lift, s.requests.ahead, s.requests.aheadS, s.shotAhead.feasible, s.shotAhead.liftAdviceScore, s.shotAhead.noShotBits, s.shotAhead.wheelRadPerS, Math.toDegrees(s.shotAhead.hoodRad), s.shot.feasible, s.shot.liftAdviceScore, s.shot.wheelRadPerS, r.robot.shotStep().inputs().wheelRadPerS, Math.toDegrees(s.sup.hoodRad));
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

    /** The shovel swings out: does a real ball lie under it? */
    void swing(MatchRunner r, RobotState s, double tS) {
        if (s.sup.shovel == SuperState.Shovel.SWEEP_OUT && shovelWas != SuperState.Shovel.SWEEP_OUT) {
            swings++;
            double c = Math.cos(r.world.chassis.headingRad);
            double n = Math.sin(r.world.chassis.headingRad);
            for (int i = 0; i < r.world.balls().size(); i++) {
                org.firstinspires.ftc.teamcode.sim.ball.Ball b = r.world.balls().ball(i);
                double dx = b.x - r.world.chassis.xM;
                double dy = b.y - r.world.chassis.yM;
                double ahead = c * dx + n * dy;
                if (b.where == org.firstinspires.ftc.teamcode.sim.ball.Ball.Where.FLOOR && ahead > 0.0 && ahead < 0.374 + 0.03
                        && Math.abs(c * dy - n * dx) < 0.205 + 0.03) {
                    ontoBall++; // also printed in AUTO, which has no summary line
                    System.out.printf(Locale.ROOT, "SWING ONTO A BALL at %.2f: ball (%.2f, %.2f), %.2f ahead, %.2f left%n", tS, b.x, b.y, ahead, c * dy - n * dx);
                    break;
                }
            }
        }
        shovelWas = s.sup.shovel;
    }

    /** Goes to score with room left: was a known ball close by, and did its neighbors overfill the robot? */
    private void left(MatchRunner r, RobotState s, WorldView w, double tS) {
        int room = RulePlanner.CAPACITY - s.sup.heldCount;
        if (room <= 0) {
            return;
        }
        partLoads++;
        double best = 9.0;
        int crowd = 0;
        int near = -1;
        for (int i = 0; i < w.ballCount(); i++) {
            if (w.ballKind(i) != BallKind.POLLEN && w.ballKind(i) != BallKind.NECTAR_RED) {
                continue; // the robot plays red here
            }
            double d = Math.hypot(w.ballXM(i) - s.xM, w.ballYM(i) - s.yM);
            if (w.ballConf(i) >= RulePlanner.MIN_BALL_CONF && d < best) {
                best = d;
                near = i;
                crowd = 0;
                for (int j = 0; j < w.ballCount(); j++) {
                    crowd += w.ballConf(j) >= RulePlanner.MIN_BALL_CONF
                            && Math.hypot(w.ballXM(j) - w.ballXM(i), w.ballYM(j) - w.ballYM(i)) < 0.35 ? 1 : 0;
                }
            }
        }
        nearLeft += best < 1.2 ? 1 : 0;
        crowdLeft += best < 1.2 && crowd > room ? 1 : 0;
        System.out.printf(Locale.ROOT, "LEFT %.1f held %d true %d known %d nearest %.2f at (%.2f, %.2f) conf %.2f, a real ball %.2f off, %d around it%n", tS, s.sup.heldCount,
                r.world.balls().controlled(), known(w), best, near < 0 ? 0.0 : w.ballXM(near), near < 0 ? 0.0 : w.ballYM(near), near < 0 ? 0.0 : w.ballConf(near),
                near < 0 ? 9.0 : realOff(r, w.ballXM(near), w.ballYM(near)), crowd);
    }

    /** From a pickup's ball to the nearest real one on the floor (m). */
    private static double off(MatchRunner r, Task t) {
        double bx = t.xM + RulePlanner.APPROACH_M * Math.cos(t.headingRad);
        double by = t.yM + RulePlanner.APPROACH_M * Math.sin(t.headingRad);
        return realOff(r, bx, by);
    }

    private static double realOff(MatchRunner r, double bx, double by) {
        double best = 9.0;
        for (int i = 0; i < r.world.balls().size(); i++) {
            org.firstinspires.ftc.teamcode.sim.ball.Ball b = r.world.balls().ball(i);
            best = b.where == org.firstinspires.ftc.teamcode.sim.ball.Ball.Where.FLOOR ? Math.min(best, Math.hypot(b.x - bx, b.y - by)) : best;
        }
        return best;
    }

    private static String tracks(WorldView seen) {
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < seen.robotCount(); i++) {
            b.append(String.format(Locale.ROOT, " %s (%.2f, %.2f) %.2f", seen.robotKind(i), seen.robotXM(i), seen.robotYM(i), seen.robotConf(i)));
        }
        return b.toString();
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
        b.append(String.format(Locale.ROOT, " | first shot %.2f s after the stop, %.2f s after the leg starts, %d legs", arriveWaitS / Math.max(1, legs), toShotS / Math.max(1, legs), legs));
        b.append(String.format(Locale.ROOT, " | count off %.1f of %.1f s | standing %.1f | %.1f balls per trip, %d trips | %d TELEOP TIPs, %.1f s each | tasks", offS, settledS, stillS, load / (double) Math.max(1, trips), trips, teleTips, 120.0 / Math.max(1, teleTips)));
        for (TaskKind k : TaskKind.values()) {
            if (tasks[k.ordinal()] > 0) {
                b.append(' ').append(k).append('=').append(tasks[k.ordinal()]);
            }
        }
        System.out.println(b);
        System.out.printf(Locale.ROOT, "FLOW picked up %d = %.1f per min | driving empty %.1f s | trips %d, for one ball %d | pickups planned %d, ball not there %d | left part full %d, known ball under 1.2 m %d, more around it than room %d | shovel swings %d, onto a ball %d%n",
                picked, 60.0 * picked / Math.max(1.0, runS), emptyS, trips, single, pickups, gone, partLoads, nearLeft, crowdLeft, swings, ontoBall);
    }
}
