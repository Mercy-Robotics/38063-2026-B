package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Every output of one loop (ARCHITECTURE.md 6.1): what the logic asked for. Reset to safe defaults at step 9, set by
 * the logic in steps 9 to 11, sent at step 13 (each IO's cache decides what goes out), logged whole at step 14.
 */
public final class Outputs {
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

    /** Every mechanism output safe: zero powers, no servo position sent (the shovel's {@code commanded} false). */
    public void safeMechanisms() {
        turret.safe();
        shooter.safe();
        lift.safe();
        indexer.safe();
        intake.safe();
        shovel.safe();
    }

    /**
     * Step 9's defaults: zero drive, every mechanism safe, every one-shot request off. The LED, the Limelight
     * pipeline, and the gamepad LED color keep their last value (they are displays, not motion).
     */
    public void safeDefaults() {
        drive.safe();
        safeMechanisms();
        odometry.safe();
        imu.safe();
        walls.safe();
        webcam.safe();
        gamepad.safe();
    }

    public void write(LogRecord r) {
        drive.write(r);
        odometry.write(r);
        imu.write(r);
        turret.write(r);
        shooter.write(r);
        lift.write(r);
        indexer.write(r);
        intake.write(r);
        shovel.write(r);
        walls.write(r);
        limelight.write(r);
        webcam.write(r);
        led.write(r);
        gamepad.write(r);
    }

    public void read(LogRecord r) {
        drive.read(r);
        odometry.read(r);
        imu.read(r);
        turret.read(r);
        shooter.read(r);
        lift.read(r);
        indexer.read(r);
        intake.read(r);
        shovel.read(r);
        walls.read(r);
        limelight.read(r);
        webcam.read(r);
        led.read(r);
        gamepad.read(r);
    }
}
