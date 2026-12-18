package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * The planner as the executors see it (AUTONOMY.md 6.5; lane A implements it over {@code HorizonSearch} on the compute
 * worker's PLAN priority). Main-thread calls only; none allocates or blocks. Contract file: only the integrator changes
 * it.
 */
public interface TaskPlanner {
    /** Posts a plan job on a copy of {@code snapshot} (the caller may reuse its object at once). */
    void post(WorldSnapshot snapshot, Horizon horizon);

    /** Copies the newest finished plan into {@code out}; false (and {@code out} untouched) if none is newer than the last poll. */
    boolean poll(PlanResult out);

    /** A job is pending or running. */
    boolean busy();
}
