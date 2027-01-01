package org.firstinspires.ftc.teamcode.auto.plan;

/** One task with its parameters: mutable, preallocated, copied by value. Field meters, radians, match seconds. */
public final class Task {
    public TaskKind kind = TaskKind.PARK;
    /** Source, spot, FLOWER, or park-spot index by kind; -1 = none. */
    public int targetId = -1;
    /** Goal pose of the task's drive. */
    public double xM;
    public double yM;
    public double headingRad;
    /** Balls to fire (SHOOT) or expected to collect (COLLECT_*). */
    public int count;
    /** COLLECT_*: the capture drive goes on this far past the first ball, to the last one of its lane (m). */
    public double laneM;
    /** SHOOT while driving to the goal. */
    public boolean onTheMove;
    /** SHOOT: where the next pickup starts, to roll toward while shooting; NaN = none. */
    public double nextXM = Double.NaN;
    public double nextYM = Double.NaN;
    /** Latest end time (s). */
    public double deadlineS;
    /** Planned mean (s). */
    public double durationS;
    public double expectedPts;

    public void clear() {
        kind = TaskKind.PARK;
        targetId = -1;
        xM = 0.0;
        yM = 0.0;
        headingRad = 0.0;
        count = 0;
        laneM = 0.0;
        onTheMove = false;
        nextXM = Double.NaN;
        nextYM = Double.NaN;
        deadlineS = 0.0;
        durationS = 0.0;
        expectedPts = 0.0;
    }

    public void copyFrom(Task o) {
        kind = o.kind;
        targetId = o.targetId;
        xM = o.xM;
        yM = o.yM;
        headingRad = o.headingRad;
        count = o.count;
        laneM = o.laneM;
        onTheMove = o.onTheMove;
        nextXM = o.nextXM;
        nextYM = o.nextYM;
        deadlineS = o.deadlineS;
        durationS = o.durationS;
        expectedPts = o.expectedPts;
    }
}
