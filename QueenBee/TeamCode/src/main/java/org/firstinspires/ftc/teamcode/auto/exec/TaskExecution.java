package org.firstinspires.ftc.teamcode.auto.exec;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;

/** Runs one task at a time, turning it into this loop's {@link Requests} and {@link DriveGoal}. Main thread. */
public interface TaskExecution {
    enum Status { IDLE, RUNNING, SUCCEEDED, FAILED, ABORTED }

    /** Starts {@code task} (copied), dropping any running task first. */
    void start(Task task);

    /** One loop of the running task: fills {@code req} (Robot cleared it) and {@code goal}. No allocation. */
    Status tick(Inputs in, RobotState state, LoopContext ctx, Requests req, DriveGoal goal);

    void abort();

    Status status();

    /** The running (or last) task. */
    Task current();
}
