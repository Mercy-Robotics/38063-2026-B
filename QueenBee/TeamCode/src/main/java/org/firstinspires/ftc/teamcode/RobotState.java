package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * The per-loop shared state (the template's name, Queen Bee's contents), filled in place by {@link Robot}: the pose
 * views as primitives (SI, Pedro field frame), the match phase, the loops since START, and the trust flag stub. Logic
 * reads it; only {@link Robot} writes it.
 */
public final class RobotState {
    /** Field pose (m, m, rad) from step 5 (M1: odometry only). */
    public double xM;
    public double yM;
    public double headingRad;
    /** Field velocity (m/s, m/s, rad/s). */
    public double vxMPerS;
    public double vyMPerS;
    public double omegaRadPerS;
    /** The pose was seeded in this OpMode. */
    public boolean poseValid;
    /** This loop's odometry reading was used (false: the pose was held). */
    public boolean poseUsedThisLoop;
    /** The seed landed on this loop: no path may start on it (AUTO-SPIN start rule). */
    public boolean poseSeededThisLoop;
    /** Loop index of the seed, or -1. */
    public long poseSeededLoop = -1;
    /**
     * Trust flag stub (M3's {@code QbLocalizer} sets the real one): seeded, and this loop's reading was used (a held pose
     * is not trusted), and the fusion step did not fail.
     */
    public boolean poseTrusted;
    /** The match phase from {@code MatchInputs}. */
    public MatchInputs.Phase matchPhase = MatchInputs.Phase.INIT;
    /** 0 before START; 1 on the first RUNNING loop, then 2, 3, ... (staggered enables). */
    public long loopsSinceStart;
    /** The drive is sticks-only for the rest of the OpMode (a drive step threw). */
    public boolean sticksOnly;
    /**
     * The tunables as of step 3 ({@link TuningView}; set once by {@code Robot}, null in a bare test state). Logic reads
     * tunables here, never from the live {@code QbTuning} statics that Kinetic writes on its own thread.
     */
    public TuningView tuning;
}
