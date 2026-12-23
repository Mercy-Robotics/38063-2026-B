package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * A Mode 2 route: a fixed list of tasks, RED frame. The director retargets a SHOOT to the actual up CELL, skips a step
 * that cannot run, and lets the park guard preempt.
 */
public interface TaskScript {
    /** Lower case and generic (no team named). */
    String id();

    String title();

    int length();

    /** Writes step {@code i} into {@code out}; no allocation. */
    void step(int i, Task out);
}
