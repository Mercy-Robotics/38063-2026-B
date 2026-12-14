package org.firstinspires.ftc.teamcode.sim;

/**
 * One actuator input with its landing time (TEST-PLAN.md 6.2: "writes land at their own times"). A sim IO's write
 * sets {@link #schedule}; the world applies the value when its clock reaches that time, ending a physics sub-step
 * exactly there. Plain fields, no allocation.
 */
final class SimCommand {
    /** No pending write. */
    static final long NONE = Long.MAX_VALUE;

    /** The value the plant uses now. */
    double value;
    private double pending;
    private long pendingAtNs = NONE;

    SimCommand(double initial) {
        value = initial;
    }

    /** Lands {@code v} at {@code atNs} (sim clock). A later write before landing replaces it. */
    void schedule(double v, long atNs) {
        pending = v;
        pendingAtNs = atNs;
    }

    /** The time of the pending write, or {@link #NONE}. */
    long pendingAtNs() {
        return pendingAtNs;
    }

    /** Applies the pending write if its time has come. */
    void land(long nowNs) {
        if (pendingAtNs <= nowNs) {
            value = pending;
            pendingAtNs = NONE;
        }
    }
}
