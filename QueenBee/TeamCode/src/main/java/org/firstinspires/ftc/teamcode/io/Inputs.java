package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Every logged input of one loop (ARCHITECTURE.md 6.1, 15): the 16 IO inputs, then timing, tuning, and worker. Filled in
 * place at step 3 in the fixed read order, logged whole at step 4, replayed whole. {@link #group} gives the objects in
 * the same order as {@code config/Topics.inputsGroup} for the publisher's rotating slices.
 */
public final class Inputs {
    /** Groups in {@link #group} order (the 16 IOs, then timing, tuning, worker). */
    public static final int GROUPS = 19;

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

    /** The inputs object of group {@code i} (0 to {@link #GROUPS} - 1), in log order. */
    public Object group(int i) {
        switch (i) {
            case 0: return hub;
            case 1: return drive;
            case 2: return odometry;
            case 3: return imu;
            case 4: return turret;
            case 5: return shooter;
            case 6: return lift;
            case 7: return indexer;
            case 8: return intake;
            case 9: return shovel;
            case 10: return walls;
            case 11: return limelight;
            case 12: return webcam;
            case 13: return led;
            case 14: return gamepad;
            case 15: return match;
            case 16: return timing;
            case 17: return tuning;
            case 18: return worker;
            default: throw new IndexOutOfBoundsException("group " + i);
        }
    }

    /** Writes every group in order. */
    public void write(LogRecord r) {
        hub.write(r);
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
        match.write(r);
        timing.write(r);
        tuning.write(r);
        worker.write(r);
    }

    /** Reads every group in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        hub.read(r);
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
        match.read(r);
        timing.read(r);
        tuning.read(r);
        worker.read(r);
    }
}
