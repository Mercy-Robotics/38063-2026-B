package org.firstinspires.ftc.teamcode.telemetry;

import com.kinetic.Kinetic;
import com.kinetic.KineticRoles;
import com.kinetic.RoutePlan;

import org.firstinspires.ftc.teamcode.auto.exec.AutoRequestSource;
import org.firstinspires.ftc.teamcode.auto.exec.TaskExecution;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScript;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.config.Topics;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.math.Pose2;

/**
 * The picked AUTO on Kinetic's field and the running task as command events. Practice only. The planner has no fixed
 * route, so only its start shows.
 */
public final class AutoDisplay {
    /** The first line of AUTO's INIT screen: the hand confirm is the only quick turret zero AUTO has. */
    public static String turretLine(SuperState sup, boolean init) {
        if (sup.zero == SuperState.Zero.INVALID) {
            return "TURRET CONFIRM REFUSED: the tags or the encoder disagree. Turn it LEFT to its stop, hold RS again; or the robot stands crooked on its start.";
        }
        if (sup.turretUntagged) {
            return init ? "Turret set by hand, no tag yet." : "TURRET NOT CHECKED BY A TAG";
        }
        return sup.zero == SuperState.Zero.VALID ? "Turret confirmed."
                : "TURRET NOT CONFIRMED: turn it LEFT (counter-clockwise from above) to its stop, lift DOWN, hold RS 1 s."
                + " Without it AUTO does not shoot for about 20 s.";
    }

    private static final String ROUTE = "Auto";

    /** The route step of each script step; a step with no fixed pose keeps the one before it. */
    private int[] routeStep = new int[0];
    private int shownTask = -1;
    private TaskExecution.Status shownStatus;

    /** On a new pick in INIT only (it allocates). {@code script}: null = the planner; its poses are RED meters. */
    public void route(TaskScript script, String title, Alliance alliance, Pose2 startIn) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        RoutePlan r = Kinetic.route(ROUTE, Topics.FRAME_PEDRO).name(title)
                .alliance(alliance == Alliance.BLUE ? "blue" : "red")
                .start(startIn.x, startIn.y, startIn.heading);
        int n = script == null ? 0 : script.length();
        routeStep = new int[n];
        Pose2 last = startIn;
        for (int i = 0; i < n; i++) {
            Task t = new Task();
            script.step(i, t);
            if (!Double.isNaN(t.xM) && !Double.isNaN(t.yM)) {
                Pose2 p = alliance.fromRed(new Pose2(FieldFrames.toInches(t.xM), FieldFrames.toInches(t.yM),
                        t.headingRad), FieldPoints.SIZE_IN);
                r.drive(new double[]{last.x, last.y, p.x, p.y}, t.kind.name());
                last = p;
            }
            routeStep[i] = r.size() - 1;
        }
        r.end(last.x, last.y, last.heading).send();
        Kinetic.routeStep(ROUTE, -1);
    }

    public void update(AutoRequestSource source) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        TaskExecution.Status status = source.executor().status();
        if (source.tasksStarted() == shownTask && status == shownStatus) {
            return;
        }
        shownTask = source.tasksStarted();
        shownStatus = status;
        String kind = source.executor().current().kind.name();
        boolean running = status == TaskExecution.Status.RUNNING;
        // The director's index is already past the running step.
        int step = source.choiceScript() == null ? -1 : source.director().scriptIndex() - 1;
        Kinetic.routeStep(ROUTE, running && step >= 0 && step < routeStep.length ? routeStep[step] : -1);
        Kinetic.topic("Commands/Running").role(KineticRoles.COMMANDS_RUNNING)
                .put(running ? new String[]{kind} : new String[0]);
        Kinetic.topic("Commands/Event").role(KineticRoles.COMMAND_EVENT)
                .put((running ? "start " : "end ") + kind + (running ? "" : " " + status.name()));
    }
}
