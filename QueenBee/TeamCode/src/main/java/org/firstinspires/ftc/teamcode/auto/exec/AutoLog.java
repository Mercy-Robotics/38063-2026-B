package org.firstinspires.ftc.teamcode.auto.exec;

/**
 * The AUTO's Kinetic records (published through {@code KineticPort.inputs}, a no-op in competition mode): the plan
 * record under {@code Auto/Plan/Next} (the running task, its expected points, the last plan's node count and compute
 * time, whether the rule fallback chose it, and the horizon) and the task record under {@code Auto/Task/Status}. Plain
 * public fields, preallocated, written in place every loop.
 */
public final class AutoLog {
    /** 1 = planner, 2 = script. */
    public int mode;
    public int scriptStep;
    /** The running (or last) task's {@code TaskKind} ordinal and target. */
    public int nextKind = -1;
    public int nextTarget = -1;
    public double expectedPts;
    /** The last plan's nodes and compute time (ms). */
    public int nodes;
    public double computeMs;
    /** The running task came from the rule fallback; fallbacks and plans used this match. */
    public boolean fallback;
    public int fallbacks;
    public int plans;
    /** The last re-plan trigger code. */
    public int reason;
    /** The {@code Horizon} ordinal. */
    public int horizon;
    public boolean parking;
    /** AUTO time (s). */
    public double matchS;

    /** The executor's record. */
    public static final class TaskStatus {
        /** The {@code TaskExecution.Status} ordinal. */
        public int status;
        /** 0 = leg, 1 = action, 2 = done. */
        public int phase;
        public double distToGoalM = Double.NaN;
        public int started;
    }
}
