package org.firstinspires.ftc.teamcode.sim.shot;

/**
 * The switch for the shot sim gates (M4-PLAN.md 1.2, G17): the grid tests that run the solver and the fire gate against
 * the truth world call {@code Assume.assumeTrue(ShotSimGate.WIRED)}, so they are skipped until CORE phase B wires
 * {@code ShotStep} into {@code Robot} and the {@code SolverPolicy} adapter exists (then {@link #WIRED} turns true). The
 * truth-model and fit tests do not use it.
 */
public final class ShotSimGate {
    private ShotSimGate() {
    }

    /** True once CORE phase B has wired the shot solver into {@code Robot} and the sim policy (M4 INTEGRATE). */
    public static final boolean WIRED = true;
}
