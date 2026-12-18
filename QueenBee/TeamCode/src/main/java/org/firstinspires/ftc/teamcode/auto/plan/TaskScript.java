package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * A Mode 2 route as a fixed list of tasks (AUTO-PLANNER.md 2; the routes in {@code auto/routes} implement it). The
 * director runs the steps in order with the reflexes of {@link AutoDirector}: a SHOOT retargets to the actual up
 * CELL, a step that cannot run is skipped, and the park guard preempts. RED frame. Steps are written into a caller's
 * task, so a script allocates nothing at run time.
 */
public interface TaskScript {
    /** The script's id (lower case, generic: no team named). */
    String id();

    /** A one-line title for the INIT screen. */
    String title();

    /** Steps in the script. */
    int length();

    /** Writes step {@code i} into {@code out}. */
    void step(int i, Task out);
}
