package org.firstinspires.ftc.teamcode.sim.auto;

import java.util.Locale;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.IndexerPath;
import org.firstinspires.ftc.teamcode.sim.ball.S1Model;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/** The true balls in the lane against the robot's queue, and each ball that leaves: its type, its permit, and its result. Read only. */
final class BallLog {
    private static final boolean TRACE = Boolean.getBoolean("lane");
    private final Ball[] was = new Ball[IndexerPath.MAX];
    private int wasCount;
    private String last = "";
    private String head = ".";
    private SuperState.Fire fire = SuperState.Fire.IDLE;
    private String turnHead = ".";
    private boolean turnPermit;
    private String turnWhy = "";
    private double turnS = Double.NaN;
    private int turnBalls;
    private double permitS = Double.NEGATIVE_INFINITY;
    private final Ball[] flying = new Ball[64];
    private final int[] shots = new int[64];
    private int n;
    /** S1 readings of each ball in the lane that gave a type, by its id. */
    private final int[] typed = new int[512];
    private int typedCount;

    void tick(SimWorld w, RobotState q) {
        double t = w.nowNs() * 1e-9;
        SuperState u = q.sup;
        IndexerPath path = w.balls().path();
        S1Model s1 = w.balls().s1();
        if (s1.typedCount != typedCount && s1.typed != null) {
            typed[s1.typed.id & 511]++;
        }
        typedCount = s1.typedCount;
        if (q.fire.permit) {
            permitS = t;
        }
        if (u.fire == SuperState.Fire.FEED_ONE && fire != u.fire) {
            turnHead = head;
            turnPermit = q.fire.permit || t - permitS < 0.03;
            turnWhy = String.valueOf(q.fire.first());
            turnS = t;
            turnBalls = 0;
        }
        for (int i = 0; i < wasCount; i++) {
            Ball b = was[i];
            if (b.where == Ball.Where.FLIGHT && b.shot) {
                boolean feed = u.fire == SuperState.Fire.FEED_ONE || fire == SuperState.Fire.FEED_ONE || t - turnS < 0.45;
                turnBalls++;
                String how = !feed ? "NO_TURN" : turnBalls > 1 ? "SECOND" : turnPermit ? "OK" : "NO_PERMIT";
                n++;
                System.out.printf(Locale.ROOT, "LEFT %.3f n %d id %d true %s queue %s turn %s %s typed %d since %.2f permit %.2f ago | fire %s gate %s index %s aim %s goal %s held %d known %b lift %.2f v %.2f sol %b turret %.1f hood %.1f wheel %.0f finger %.0f open %b turns %d why %s%n",
                        t, n, b.id, letter(b), head, turnHead, how, typed[b.id & 511], t - turnS, t - permitS, u.fire, u.gate, u.index, u.aim, u.goal, u.heldCount, u.countKnown,
                        w.liftM(), Math.hypot(w.chassis.vxMps, w.chassis.vyMps), q.shot.feasible,
                        Math.toDegrees(Math.IEEEremainder(w.turretRad() - q.shot.turretRad, 2 * Math.PI)), Math.toDegrees(u.hoodRad - q.shot.hoodRad),
                        w.flywheelMainRadPerS() - q.shot.wheelRadPerS, Math.toDegrees(w.balls().gate().phaseRad()),
                        w.balls().gate().open(), w.balls().gate().openings, turnWhy);
                flying[n & 63] = b;
                shots[n & 63] = n;
                typed[b.id & 511] = 0;
            }
        }
        for (int i = 0; i < flying.length; i++) {
            Ball b = flying[i];
            if (b != null && b.where != Ball.Where.FLIGHT) {
                System.out.printf(Locale.ROOT, "LAND n %d %s%n", shots[i], b.where == Ball.Where.HIVE || b.where == Ball.Where.CELL ? "MADE" : "MISS " + b.where);
                flying[i] = null;
            }
        }
        wasCount = path.count();
        StringBuilder s = new StringBuilder();
        for (int i = 0; i < wasCount; i++) {
            was[i] = path.ball(i);
            s.append(letter(was[i]));
        }
        s.append(" queue ");
        for (int i = 0; i < u.queue.size(); i++) {
            s.append(u.queue.type(i).letter());
        }
        s.append(u.countKnown ? "" : "?");
        fire = u.fire;
        head = u.queue.size() > 0 ? String.valueOf(u.queue.type(0).letter()) : ".";
        String now = s.toString();
        if (TRACE && !now.equals(last)) {
            StringBuilder at = new StringBuilder();
            for (int i = 0; i < wasCount; i++) {
                at.append(String.format(Locale.ROOT, " %.3f/%d", was[i].s - IndexerPath.S1_S, typed[was[i].id & 511]));
            }
            System.out.printf(Locale.ROOT, "LANE %.3f true %s | %s %s %s |%s | s1 %.0f%n", t, now, u.index, u.fire, u.goal, at, s1.distMm);
        }
        last = now;
    }

    private static char letter(Ball b) {
        return b.piece == Ball.POLLEN ? 'P' : b.color == Alliance.RED ? 'N' : 'X';
    }
}
