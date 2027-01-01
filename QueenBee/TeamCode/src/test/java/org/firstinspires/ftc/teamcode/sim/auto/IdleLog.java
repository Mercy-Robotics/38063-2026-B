package org.firstinspires.ftc.teamcode.sim.auto;

import java.util.LinkedHashMap;
import java.util.Map;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.AutoRequestSource;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/** What the robot does in every moment of AUTO, and the named wait when it stands still. Read only. */
final class IdleLog {
    private static final double STILL_MPS = 0.05;
    private static final double STILL_RPS = 0.1;
    private final Map<String, Double> sums = new LinkedHashMap<>();
    private String key = "";
    private double fromS;
    private double lastS;
    private int launches;
    private int volleys;
    /** Since the robot has stood at its spot with a ball aboard, by task; NaN: no volley waits. */
    private double readyS = Double.NaN;
    private int volleyTask = -1;

    void tick(SimWorld w, RobotState q, AutoRequestSource src) {
        double t = src.matchTimeS();
        if (t >= 30.0) {
            return;
        }
        TaskKind task = src.executor().current() == null ? null : src.executor().current().kind;
        boolean runs = src.executor().status() == TaskExecution.Status.RUNNING;
        boolean still = Math.hypot(w.chassis.vxMps, w.chassis.vyMps) < STILL_MPS && Math.abs(w.chassis.omegaRadPerS) < STILL_RPS;
        SuperState u = q.sup;
        boolean fires = runs && q.requests.fireAsked;
        String k;
        if (!still) {
            k = "drives";
        } else if (!runs) {
            k = "no task";
        } else if (fires && u.heldCount > 0) {
            k = "shoots, waits for " + fireWait(w, q);
        } else if (task == TaskKind.FLOWER_PULL) {
            k = "FLOWER " + u.shovel;
        } else {
            k = "stands, holds " + u.heldCount;
        }
        k = task + ": " + k;
        sums.merge(k, t - lastS, Double::sum);
        lastS = t;
        if (!k.equals(key)) {
            line(t);
            key = k;
            fromS = t;
        }
        // a volley: from the first moment it stands with a counted ball and may shoot, to its first ball
        int n = w.balls().launcher().launches;
        boolean ready = fires && still && u.heldCount > 0;
        if (ready && Double.isNaN(readyS) && volleyTask != src.tasksStarted()) {
            readyS = t;
        }
        if (n != launches) {
            launches = n;
            if (!Double.isNaN(readyS)) {
                volleyTask = src.tasksStarted();
                System.out.printf("VOLLEY %d %s ready %.2f first %.2f wait %.2f%n", ++volleys, task, readyS, t, t - readyS);
            }
            readyS = Double.NaN;
        }
    }

    private void line(double t) {
        if (t - fromS >= 0.05) {
            System.out.printf("IDLE %5.2f-%5.2f %.2f %s%n", fromS, t, t - fromS, key);
        }
    }

    private static String fireWait(SimWorld w, RobotState q) {
        SuperState u = q.sup;
        if (u.fire != SuperState.Fire.IDLE) {
            return u.fire == SuperState.Fire.RECOVER ? "recovery" : "the feed";
        }
        if (!u.ballStaged) {
            return "a staged ball";
        }
        if (u.aim == SuperState.Aim.READY) {
            return "fire check " + (q.fire.permit ? "clamp" : q.fire.first());
        }
        if (u.lift == SuperState.Lift.MOVING) {
            return "the lift";
        }
        if (Math.abs(q.shot.wheelRadPerS - w.flywheelMainRadPerS()) > 0.02 * q.shot.wheelRadPerS) {
            return "spin-up";
        }
        return Math.abs(u.hoodRad - q.shot.hoodRad) > Math.toRadians(0.9) ? "the hood" : "the turret";
    }

    void end() {
        line(lastS);
        sums.forEach((k, v) -> System.out.printf("IDLESUM %.2f %s%n", v, k));
    }
}
