package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Every logged input of one loop, in the order of {@code LogSchema} and {@code config/Topics.inputsGroup}. */
public final class Inputs implements LogFields {
    public static final int GROUPS = 20;

    public final HubInputs hub = new HubInputs();
    public final DriveInputs drive = new DriveInputs();
    public final OdometryInputs odometry = new OdometryInputs();
    public final ImuInputs imu = new ImuInputs();
    public final TurretInputs turret = new TurretInputs();
    public final ShooterInputs shooter = new ShooterInputs();
    public final LiftInputs lift = new LiftInputs();
    public final IndexerInputs indexer = new IndexerInputs();
    public final IntakeInputs intake = new IntakeInputs();
    public final ShovelInputs shovel = new ShovelInputs();
    public final WallSensorInputs walls = new WallSensorInputs();
    public final LimelightInputs limelight = new LimelightInputs();
    public final WebcamInputs webcam = new WebcamInputs();
    public final LedInputs led = new LedInputs();
    public final GamepadInputs gamepad = new GamepadInputs();
    public final MatchInputs match = new MatchInputs();
    public final TimingInputs timing = new TimingInputs();
    public final TuningInputs tuning = new TuningInputs();
    public final WorkerInputs worker = new WorkerInputs();
    public final RearWebcamInputs rearWebcam = new RearWebcamInputs();

    private final transient LogFields[] groups = {
            hub, drive, odometry, imu, turret, shooter, lift, indexer, intake, shovel, walls, limelight,
            webcam, led, gamepad, match, timing, tuning, worker, rearWebcam};

    /** Group {@code i} (0 to {@link #GROUPS} - 1), in log order. */
    public LogFields group(int i) {
        return groups[i];
    }

    @Override
    public void write(LogRecord r) {
        for (int i = 0; i < GROUPS; i++) {
            groups[i].write(r);
        }
    }

    @Override
    public void read(LogRecord r) {
        for (int i = 0; i < GROUPS; i++) {
            groups[i].read(r);
        }
    }
}
