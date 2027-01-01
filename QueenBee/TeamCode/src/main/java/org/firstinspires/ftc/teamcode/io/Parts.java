package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.TxCounter;

/**
 * One robot's IOs for one world: hardware, sim, replay, or scripted test fakes. {@code Robot} never knows which. Every IO
 * of a world shares its transaction counter, fault table, and slow-write queue.
 */
public interface Parts {
    HubIO hub();

    DriveIO drive();

    OdometryIO odometry();

    ImuIO imu();

    TurretIO turret();

    ShooterIO shooter();

    LiftIO lift();

    IndexerIO indexer();

    IntakeIO intake();

    ShovelIO shovel();

    WallSensorIO walls();

    LimelightIO limelight();

    WebcamIO webcam();

    RearWebcamIO rearWebcam();

    LedIO led();

    GamepadIO gamepads();

    MatchIO match();

    /** At most one write per loop, run by {@code Robot} at the end of the write step. */
    SlowWriteQueue slowWrites();

    TxCounter tx();

    Faults faults();

    /** Build findings (a missing device builds a no-op IO and a finding). */
    HealthReport health();

    /** True for replay: {@code Robot} then takes timing, tuning, and worker from {@link #readExtras}. */
    default boolean replaysExtras() {
        return false;
    }

    default void readExtras(TimingInputs timing, TuningInputs tuning, WorkerInputs worker) {
    }

    /** OpMode stop: frees what the world holds open. Never throws. */
    default void close() {
    }
}
