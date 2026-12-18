package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * One task with its parameters (AUTO-PLANNER.md 6; AUTONOMY.md 6): mutable, preallocated, copied by value. Field meters,
 * radians, match seconds. Contract file: only the integrator changes it.
 */
public final class Task {
    public TaskKind kind = TaskKind.PARK;
    /** Source, spot, FLOWER, or park-spot index (meaning by kind; -1 = none). */
    public int targetId = -1;
    /** Goal pose of the task's drive (the shot spot, the pickup start, the dock, the park spot). */
    public double xM;
    public double yM;
    public double headingRad;
    /** Balls to fire (SHOOT) or expected to collect (COLLECT_*). */
    public int count;
    /** SHOOT on the move along the leg to the goal (the last volley into PARK, AUTONOMY.md 6.1 item 4). */
    public boolean onTheMove;
    /** Latest end time the task may run to (its time box; s). */
    public double deadlineS;
    /** Planned duration (mean, s) and expected points. */
    public double durationS;
    public double expectedPts;

    /** Back to the default task (PARK, no target). */
    public void clear() {
        kind = TaskKind.PARK;
        targetId = -1;
        xM = 0.0;
        yM = 0.0;
        headingRad = 0.0;
        count = 0;
        onTheMove = false;
        deadlineS = 0.0;
        durationS = 0.0;
        expectedPts = 0.0;
    }

    /** Copies every field of {@code o}. */
    public void copyFrom(Task o) {
        kind = o.kind;
        targetId = o.targetId;
        xM = o.xM;
        yM = o.yM;
        headingRad = o.headingRad;
        count = o.count;
        onTheMove = o.onTheMove;
        deadlineS = o.deadlineS;
        durationS = o.durationS;
        expectedPts = o.expectedPts;
    }
}
