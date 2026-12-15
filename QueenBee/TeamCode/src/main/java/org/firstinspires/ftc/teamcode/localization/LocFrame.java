package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.LiftInputs;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.TurretInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;

/**
 * Everything step 5 reads (LOCALIZATION.md 16, {@code FieldPoseEstimator.update}; M3-PLAN.md 3.1): references to this
 * loop's logged inputs, the turret and lift zero flags, {@code HiveModel} (its state from the previous loop: step 6 runs
 * after step 5, section 4), last loop's {@code DriveOutputs} (contact anchors, the slip test, the spin watchdog), the
 * guards' {@link LocSignals}, the loop time, and the step-3 tuning view. {@code Robot} wires the references once; the
 * owners fill the objects in place every loop. Nothing here allocates.
 */
public final class LocFrame {
    public OdometryInputs odometry;
    public ImuInputs imu;
    public TurretInputs turret;
    public LiftInputs lift;
    public WallSensorInputs walls;
    public LimelightInputs limelight;
    /** Match phase, OpMode kind (AUTO or TeleOp), and alliance. */
    public MatchInputs match;
    /** The turret zero is VALID (the camera yaw is known, 8.4). */
    public boolean turretZeroValid;
    /** The lift zero is known (the camera height is known, 8.4). */
    public boolean liftZeroKnown;
    /** The Expansion Hub link is lost (the lift encoder and the right and rear wall sensors with it). */
    public boolean ehLost;
    /** The HIVE tilt states as of the previous loop. */
    public HiveModel hives;
    /** Last loop's drive command (anchors push test, DRIVE_BLOCKED and PUSHED, SpinWatchdog). */
    public DriveOutputs drive;
    /** The guards' outputs this loop (G1). */
    public LocSignals signals;
    /** The loop time (never a clock). */
    public LoopContext ctx;
    /** The step-3 tunables. */
    public TuningView tuning;

    /** True while the AUTO OpMode is running (after START). */
    public boolean autoRunning() {
        return match != null && match.opModeKind == MatchInputs.Kind.AUTO && match.phase == MatchInputs.Phase.RUNNING;
    }

    /** True in INIT (before START). */
    public boolean inInit() {
        return match == null || match.phase == MatchInputs.Phase.INIT;
    }

    /** True when the camera pose is known (turret zero VALID, lift zero known, Expansion Hub up; 8.4). */
    public boolean cameraPoseKnown() {
        return turretZeroValid && liftZeroKnown && !ehLost;
    }
}
