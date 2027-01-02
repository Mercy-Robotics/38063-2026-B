package org.firstinspires.ftc.teamcode.localization;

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

/** Everything step 5 reads this loop. {@code hives} and {@code drive} still hold last loop's values. */
public final class LocFrame {
    public OdometryInputs odometry;
    public ImuInputs imu;
    public TurretInputs turret;
    public LiftInputs lift;
    public WallSensorInputs walls;
    public LimelightInputs limelight;
    public MatchInputs match;
    /** The turret zero is valid, so the camera yaw is known. */
    public boolean turretZeroValid;
    /** False: a re-home found the zero with nothing to check it. Its tags check it, and do not move the pose. */
    public boolean turretZeroChecked = true;
    /** A hand zero no tag has been compared with: one tag's bearing judges it, and a good one loses no pose fix. */
    public boolean turretZeroUntagged;
    /** The lift zero is known, so the camera height is known. */
    public boolean liftZeroKnown;
    /** The Expansion Hub link is lost: the lift encoder and the right and rear wall sensors with it. */
    public boolean ehLost;
    public HiveModel hives;
    public DriveOutputs drive;
    public LocSignals signals;
    public LoopContext ctx;

    public boolean inInit() {
        return match.phase == MatchInputs.Phase.INIT;
    }

    /** The camera pose is known. */
    public boolean cameraPoseKnown() {
        return turretZeroValid && liftZeroKnown && !ehLost;
    }
}
