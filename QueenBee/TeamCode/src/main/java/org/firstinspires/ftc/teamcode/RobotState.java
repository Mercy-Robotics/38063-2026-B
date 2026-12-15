package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.localization.PoseState;
import org.firstinspires.ftc.teamcode.shot.FireReasons;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/**
 * The per-loop shared state (the template's name, Queen Bee's contents), filled in place by {@link Robot}: the
 * localization output {@link #loc} (M3) with the M1 pose fields kept as its mirrors (G10), the Pedro view, the match
 * phase, the loops since START, the AUTO path-start permit, the shot answer and fire-gate record (M4), and this loop's
 * {@link #requests} and the superstructure's {@link #sup} (M5). Logic reads it; only {@link Robot} writes it (the
 * request source fills {@link #requests} at step 7 and the superstructure fills {@link #sup} at step 9, through
 * {@code Robot}). Pure: it imports only pure packages ({@code ArchitectureTest}), so the pure step packages may read it.
 */
public final class RobotState {
    /** The localization output (LOCALIZATION.md 11.1; {@code QbLocalizer} fills it in step 5, with the drive hold). */
    public final PoseState loc = new PoseState();
    /** Field pose (m, m, rad) from step 5: the best pose of {@link #loc} (a mirror, G10). */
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
     * Seeded, and this loop's reading was used (a held pose is not trusted), and the fusion step did not fail. The 7.5
     * trust state is {@code loc.trust}.
     */
    public boolean poseTrusted;
    /**
     * The Pedro view (LOCALIZATION.md 11.3): the best pose slewed at {@code PEDRO_SLEW_*} while a path runs, snapped
     * between paths. {@code PedroBridge} follows this, never the raw best pose.
     */
    public double pedroXM;
    public double pedroYM;
    public double pedroHeadingRad;
    /**
     * The driver's field-centric heading (LOCALIZATION.md 8.8, 6.4; {@code PoseViews.driverHeadingRad}): set at the seed,
     * then it follows the odometry heading (the IMU heading in IMU mode); vision never moves it. NaN before the seed.
     */
    public double driverHeadingRad = Double.NaN;
    /**
     * A path may start this loop (G11): always outside AUTO; in AUTO from the loop after the START assert, and never while
     * {@code loc.driveHold} is set.
     */
    public boolean pathStartAllowed = true;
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
    /**
     * This loop's shot answer (SHOT-PHYSICS.md 9; {@code ShotStep} fills it in step 8 from M4 phase B, compute only:
     * no gate command until M5). Cleared (infeasible) until then.
     */
    public final ShotSolution shot = new ShotSolution();
    /** This loop's fire-gate record (SHOT-PHYSICS.md 12): blocking reasons, sub-reasons, and confidence terms. */
    public final FireReasons fire = new FireReasons();
    /**
     * This loop's asks (M5-PLAN.md 3.3): cleared at step 7, filled by {@code RobotHooks.requests}, read by the
     * superstructure (step 9) and the TeleOp drive (step 10).
     */
    public final Requests requests = new Requests();
    /**
     * The superstructure's state after step 9 (M5-PLAN.md 3.3): sub-machines, count and queue, faults, refusals, fire
     * events, and the turret and lift zeros. Its start state until SUPER's superstructure runs.
     */
    public final SuperState sup = new SuperState();
}
