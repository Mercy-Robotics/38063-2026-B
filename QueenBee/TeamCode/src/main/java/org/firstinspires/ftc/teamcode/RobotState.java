package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.localization.PoseState;
import org.firstinspires.ftc.teamcode.shot.FireReasons;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/** The per-loop shared state, filled in place by {@link Robot}. Logic reads it; only {@link Robot} writes it. */
public final class RobotState {
    /** The localization output; the pose fields below mirror it. */
    public final PoseState loc = new PoseState();
    /** The best field pose (m, m, rad). */
    public double xM;
    public double yM;
    public double headingRad;
    /** Field velocity (m/s, m/s, rad/s). */
    public double vxMPerS;
    public double vyMPerS;
    public double omegaRadPerS;
    /** The pose was seeded in this OpMode. */
    public boolean poseValid;
    /** This loop's odometry reading was used; false means the pose was held. */
    public boolean poseUsedThisLoop;
    /** The seed landed on this loop: no path may start on it. */
    public boolean poseSeededThisLoop;
    /** Loop index of the seed, or -1. */
    public long poseSeededLoop = -1;
    /** Seeded, this loop's reading was used, and the fusion step did not fail. */
    public boolean poseTrusted;
    /**
     * The best pose, slewed while a path runs and snapped between paths. The path follower uses this, never the raw
     * best pose.
     */
    public double pedroXM;
    public double pedroYM;
    public double pedroHeadingRad;
    /**
     * The field-centric heading: set at the seed, then follows the odometry (or the IMU in IMU mode); vision never
     * moves it. NaN before the seed.
     */
    public double driverHeadingRad = Double.NaN;
    /**
     * A path may start this loop. In AUTO only after the START assert, and never while {@code loc.driveHold} is set.
     */
    public boolean pathStartAllowed = true;
    public MatchInputs.Phase matchPhase = MatchInputs.Phase.INIT;
    /** 0 before START, then 1, 2, 3, ... */
    public long loopsSinceStart;
    /** {@code TagUpdate.Out.turretResidRad}: NaN unless the tags just measured an unchecked turret zero. */
    public double turretResidRad = Double.NaN;
    /** {@code TagUpdate.Out.tagView}. */
    public int tagView;
    /** The drive is sticks-only for the rest of the OpMode (a drive step threw). */
    public boolean sticksOnly;
    /**
     * The tunables as of step 3. Logic never reads the live {@code QbTuning} statics, which Kinetic writes on its own
     * thread.
     */
    public TuningView tuning;
    public final ShotSolution shot = new ShotSolution();
    public final FireReasons fire = new FireReasons();
    public final Requests requests = new Requests();
    public final SuperState sup = new SuperState();
}
