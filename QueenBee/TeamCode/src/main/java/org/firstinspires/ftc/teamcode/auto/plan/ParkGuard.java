package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * The AUTO park guard: past the latest park start the director preempts whatever runs and parks, in every mode. The
 * hard backstop behind the planner's own park check. Pure, allocation-free.
 */
public final class ParkGuard {
    private ParkGuard() {
    }

    /** The latest park start (s AUTO time) from a pose, with the scorer bound to the current snapshot. */
    public static double latestStartS(TaskScorer sc, double x, double y, double h) {
        PlannerConfig c = sc.cfg();
        return sc.parkDeadline() - sc.parkCostP90(x, y, h) - c.guardLeadS;
    }

    public static boolean due(TaskScorer sc, double tS, double x, double y, double h) {
        return tS >= latestStartS(sc, x, y, h);
    }
}
