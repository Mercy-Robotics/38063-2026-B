package org.firstinspires.ftc.teamcode.sim.auto;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.AutoDriveStep;
import org.firstinspires.ftc.teamcode.auto.exec.AutoRequestSource;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.SpillFallZone;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScript;
import org.firstinspires.ftc.teamcode.auto.routes.TaskScripts;
import org.firstinspires.ftc.teamcode.sim.SimWorld;

/**
 * Times every AUTO leg and prints it beside the world record's (ROUTE.md, +/- 0.5 s), counts G409 and the waits for it,
 * and measures how far the robot passes its park target. Read only.
 */
final class LegClock {
    /** What a step's times are taken from. */
    static final int START = 0;
    static final int ACT = 1;
    static final int FIRST_SHOT = 2;
    static final int LAST_SHOT = 3;
    static final int END = 4;
    private static final int MARKS = 5;
    /** No second TIP starts this soon after one (s). */
    private static final double TIP_AGAIN_S = 3.0;
    private static final int STEPS = 24;

    private static final String[] NAMES = {"pre-loads (TIP 1)", "GARDEN", "drive to the rear FLOWER", "bank at the rear",
            "rear pull", "rear volley (TIP 2)", "drive to the wall FLOWER", "wall pull", "back out, audience volley",
            "partner row", "audience volley (TIP 3)", "PARK"};
    /** Record start and end (s), our script step, and the marks that start and end the leg. */
    private static final double[][] RECORD = {{0.4, 3.9, 0, START, LAST_SHOT}, {3.9, 6.0, 1, START, END},
            {6.0, 7.7, 2, START, FIRST_SHOT}, {7.7, 9.9, 2, FIRST_SHOT, LAST_SHOT}, {10.1, 13.6, 3, START, END},
            {14.1, 16.1, 3, FIRST_SHOT, LAST_SHOT}, {16.6, 18.1, 4, START, ACT}, {18.1, 20.2, 4, ACT, END},
            {20.7, 23.2, 5, START, LAST_SHOT}, {23.7, 25.1, 6, START, END}, {25.7, 28.2, 7, START, LAST_SHOT},
            {28.6, 29.6, 8, START, END}};
    private static final double[] RECORD_TIPS = {3.9, 17.4, 30.9};

    final AutoReferee ref = new AutoReferee(0.0);
    double fallWaitS;
    int fallHolds;
    private final double[][] at = new double[STEPS][MARKS];
    private final double[] tipS = new double[AutoReferee.MAX_TIPS];
    private int tips;
    private int step = -1;
    private int launches;
    private int tasks;
    private boolean moving;
    private boolean audUp = true;
    private boolean holding;
    private double lastS;
    // the park: the travel direction near the target, and the farthest past it
    private double ux = Double.NaN;
    private double uy;
    private double px = Double.NaN;
    private double py;
    private double overTrueM;
    private double overEstM;
    private double offTrueM = Double.NaN;
    private String park = "PARK never ran";

    LegClock() {
        for (double[] m : at) {
            java.util.Arrays.fill(m, Double.NaN);
        }
    }

    void mark(int s, int what, double t) {
        if (s >= 0 && s < STEPS && (what == LAST_SHOT || what == END || Double.isNaN(at[s][what]))) {
            at[s][what] = t;
        }
    }

    void tick(AutoRequestSource src, AutoDriveStep drive, SimWorld w, RobotState q) {
        double t = src.matchTimeS();
        if (src.tasksStarted() != tasks) {
            tasks = src.tasksStarted();
            step = src.director().scriptIndex() - 1;
            mark(step, START, t);
        }
        if (src.executor().status() == TaskExecution.Status.RUNNING) {
            mark(step, END, t);
            if (src.executor().phase() == 1) {
                mark(step, ACT, t);
            }
        }
        int n = w.balls().launcher().launches;
        if (n != launches) {
            launches = n;
            mark(step, FIRST_SHOT, t);
            mark(step, LAST_SHOT, t);
        }
        // a ball landing rocks it a little: a TIP starts once it has left its stop
        boolean now = w.balls().hives().movingAt(FullMatch.HIVE, w.nowNs()) && Math.abs(w.balls().hives().tipStateAt(FullMatch.HIVE, w.nowNs())) < 0.8;
        if (now && !moving && (tips == 0 || t - tipS[tips - 1] > TIP_AGAIN_S)) { // one swing can stop and go: count it once
            if (tips < tipS.length) {
                tipS[tips++] = t;
            }
            ref.fallWindow(t, t + SpillFallZone.FALL_S, FullMatch.AL == Alliance.RED ? audUp : !audUp); // the referee is RED frame
        } else if (!now) {
            audUp = w.balls().hives().audUpAt(FullMatch.HIVE, w.nowNs());
        }
        moving = now;
        ref.pose(t, FullMatch.flip(w.chassis.xM), FullMatch.flip(w.chassis.yM), FullMatch.flipH(w.chassis.headingRad));
        if (drive.fallHolding()) {
            fallWaitS += t - lastS;
            fallHolds += holding ? 0 : 1;
        }
        holding = drive.fallHolding();
        lastS = t;
        park(src.executor().current(), t, w, q);
    }

    private void park(Task task, double t, SimWorld w, RobotState q) {
        if (task.kind == TaskKind.PARK && tasks != 0 && Double.isNaN(px)) {
            px = task.xM;
            py = task.yM;
        }
        if (Double.isNaN(px)) {
            return;
        }
        double ex = FullMatch.flip(q.xM) - px; // the task is in the RED frame
        double ey = FullMatch.flip(q.yM) - py;
        double tx = FullMatch.flip(w.chassis.xM) - px;
        double ty = FullMatch.flip(w.chassis.yM) - py;
        double d = Math.hypot(ex, ey);
        if (Double.isNaN(ux)) {
            if (d > 0.30 || d < 1e-6) {
                offTrueM = Math.hypot(tx, ty);
                park = String.format("PARK not reached: %.0f mm from the target", offTrueM * 1000);
                return;
            }
            ux = -ex / d;
            uy = -ey / d;
        }
        overEstM = Math.max(overEstM, ex * ux + ey * uy);
        overTrueM = Math.max(overTrueM, tx * ux + ty * uy);
        offTrueM = Math.hypot(tx, ty);
        park = String.format("PARK overshoot %.0f mm (%.0f mm by the robot's own pose), at the end %.0f mm from the target",
                overTrueM * 1000, overEstM * 1000, offTrueM * 1000);
    }

    void print(TaskScript script) {
        boolean record = script != null && TaskScripts.THREE_TIP_RECORD.equals(script.id());
        System.out.println("LEG                          record         ours          behind at the end");
        if (record) {
            for (int i = 0; i < RECORD.length; i++) {
                double[] r = RECORD[i];
                double a = at[(int) r[2]][(int) r[3]];
                double b = at[(int) r[2]][(int) r[4]];
                System.out.printf("%2d %-25s %4.1f-%4.1f   %5.1f-%5.1f   %+5.1f%n", i + 1, NAMES[i], r[0], r[1], a, b, b - r[1]);
            }
        } else if (script != null) {
            Task k = new Task();
            for (int i = 0; i < script.length() && i < STEPS; i++) {
                script.step(i, k);
                System.out.printf("%2d %-25s     -       %5.1f-%5.1f%n", i + 1, k.kind, at[i][START], at[i][END]);
            }
        }
        for (int i = 0; i < Math.max(tips, record ? RECORD_TIPS.length : 0); i++) {
            System.out.printf("   TIP %d starts              %4s          %5s%n", i + 1, i < RECORD_TIPS.length ? RECORD_TIPS[i] : "-",
                    i < tips ? String.format("%.1f", tipS[i]) : "none");
        }
        System.out.println(park);
    }
}
