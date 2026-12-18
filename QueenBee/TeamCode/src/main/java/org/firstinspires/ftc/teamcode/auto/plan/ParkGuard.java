package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * The AUTO park guard (AUTO-PLANNER.md 12.2): the latest time the drive to PARK may start from a pose, 30 s less the
 * end-stop margin, the park margin, the p90 drive time to the nearest free park spot, the settle time, and the guard's
 * lead. Past it the director preempts whatever runs and parks, in every mode (the planner's plans already keep the park
 * reachable; the guard is the hard backstop). Pure, allocation-free.
 */
public final class ParkGuard {
    private ParkGuard() {
    }

    /** The latest park start (s AUTO time) from a pose, with the scorer bound to the current snapshot. */
    public static double latestStartS(TaskScorer sc, double x, double y, double h) {
        PlannerConfig c = sc.cfg();
        return sc.parkDeadline() - sc.parkCostP90(x, y, h) - c.guardLeadS;
    }

    /** True when the park must start now. */
    public static boolean due(TaskScorer sc, double tS, double x, double y, double h) {
        return tS >= latestStartS(sc, x, y, h);
    }
}
