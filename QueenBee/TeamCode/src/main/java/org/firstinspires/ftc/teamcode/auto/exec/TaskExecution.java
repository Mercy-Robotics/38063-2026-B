package org.firstinspires.ftc.teamcode.auto.exec;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;

/**
 * Runs one task at a time (AUTO-PLANNER.md 13; AUTONOMY.md 6.5): its command tree turns the task into this loop's
 * {@link Requests} and {@link DriveGoal}. Lane A implements it ({@code TaskExecutor}); the AUTO request source and lane
 * C's autonomous TeleOp both drive tasks only through it. Main thread; {@link #tick} allocates nothing. Contract file:
 * only the integrator changes it.
 */
public interface TaskExecution {
    enum Status { IDLE, RUNNING, SUCCEEDED, FAILED, ABORTED }

    /** Starts {@code task} (copied), aborting any running task first. */
    void start(Task task);

    /** One loop of the running task: fills {@code req} (Robot cleared it) and {@code goal}; returns the status after it. */
    Status tick(Inputs in, RobotState state, LoopContext ctx, Requests req, DriveGoal goal);

    /** Stops the running task at once (its trees leave the mechanisms safe). */
    void abort();

    Status status();

    /** The running (or last) task. */
    Task current();
}
