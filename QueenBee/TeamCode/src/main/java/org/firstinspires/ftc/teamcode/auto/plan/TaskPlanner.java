package org.firstinspires.ftc.teamcode.auto.plan;

/** The planner as the executors see it. Main-thread calls only; none allocates or blocks. */
public interface TaskPlanner {
    /** Posts a plan job on a copy of {@code snapshot}. */
    void post(WorldSnapshot snapshot, Horizon horizon);

    /** Copies the newest finished plan into {@code out}; false if none is newer than the last poll. */
    boolean poll(PlanResult out);

    /** A job is pending or running. */
    boolean busy();
}
