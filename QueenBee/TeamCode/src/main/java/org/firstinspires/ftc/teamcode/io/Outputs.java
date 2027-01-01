package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** What the logic asked for this loop, in the order of {@code LogSchema}; each IO's write cache decides what goes out. */
public final class Outputs implements LogFields {
    public static final int GROUPS = 15;

    public final DriveOutputs drive = new DriveOutputs();
    public final OdometryOutputs odometry = new OdometryOutputs();
    public final ImuOutputs imu = new ImuOutputs();
    public final TurretOutputs turret = new TurretOutputs();
    public final ShooterOutputs shooter = new ShooterOutputs();
    public final LiftOutputs lift = new LiftOutputs();
    public final IndexerOutputs indexer = new IndexerOutputs();
    public final IntakeOutputs intake = new IntakeOutputs();
    public final ShovelOutputs shovel = new ShovelOutputs();
    public final WallSensorOutputs walls = new WallSensorOutputs();
    public final LimelightOutputs limelight = new LimelightOutputs();
    public final WebcamOutputs webcam = new WebcamOutputs();
    public final LedOutputs led = new LedOutputs();
    public final GamepadOutputs gamepad = new GamepadOutputs();
    public final RearWebcamOutputs rearWebcam = new RearWebcamOutputs();

    private final transient LogFields[] groups = {
            drive, odometry, imu, turret, shooter, lift, indexer, intake, shovel, walls, limelight, webcam,
            led, gamepad, rearWebcam};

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

    /** Every mechanism output safe: zero powers, no servo position sent. */
    public void safeMechanisms() {
        safePowers();
        shovel.safe();
    }

    /** As {@link #safeMechanisms}, but the shovel's output stays. */
    public void safePowers() {
        turret.safe();
        shooter.safe();
        lift.safe();
        indexer.safe();
        intake.safe();
    }

    /**
     * Zero drive, every mechanism safe, every one-shot request off. The LED, the Limelight pipeline, and the gamepad LED
     * color keep their last value (displays, not motion).
     */
    public void safeDefaults() {
        drive.safe();
        safeMechanisms();
        odometry.safe();
        imu.safe();
        walls.safe();
        webcam.safe();
        rearWebcam.safe();
        gamepad.safe();
    }
}
