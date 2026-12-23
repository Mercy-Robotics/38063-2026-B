package org.firstinspires.ftc.teamcode.auto.exec;

/** The AUTO's Kinetic records, written in place every loop. */
public final class AutoLog {
    /** 1 = planner, 2 = script. */
    public int mode;
    public int scriptStep;
    /** The running (or last) task's {@code TaskKind} ordinal and target. */
    public int nextKind = -1;
    public int nextTarget = -1;
    public double expectedPts;
    /** Of the last plan (ms). */
    public int nodes;
    public double computeMs;
    /** Whether the rule fallback chose the running task, and the counts this match. */
    public boolean fallback;
    public int fallbacks;
    public int plans;
    /** The last re-plan trigger code. */
    public int reason;
    /** The {@code Horizon} ordinal. */
    public int horizon;
    public boolean parking;
    public double matchS;

    public static final class TaskStatus {
        /** The {@code TaskExecution.Status} ordinal. */
        public int status;
        /** 0 = leg, 1 = action, 2 = done. */
        public int phase;
        public double distToGoalM = Double.NaN;
        public int started;
    }
}
