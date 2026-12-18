package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.TxCounter;

/**
 * One robot's IOs for one world (ARCHITECTURE.md 6.3): {@code HardwareParts} (real IOs from the generated
 * {@code Ports}), {@code SimParts} (sim IOs over one {@code SimWorld}), {@code ReplayParts} (IOs filled from a log), and
 * {@code FakeParts} (scripted IOs for unit tests). {@code Robot} never knows which world it runs in. Every IO of a
 * world counts its transactions into {@link #tx()}, its faults into {@link #faults()}, and its slow writes go through
 * {@link #slowWrites()}; {@link #health()} holds the build findings.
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

    LedIO led();

    GamepadIO gamepads();

    MatchIO match();

    /** The world's slow-write queue (at most one write per loop, run by {@code Robot} at the end of step 13). */
    SlowWriteQueue slowWrites();

    /** The world's transaction counter. */
    TxCounter tx();

    /** The world's per-device fault table. */
    Faults faults();

    /** Build findings (a missing device builds a no-op IO and a finding). */
    HealthReport health();

    /**
     * True for a world that replays the logged timing, tuning, and worker inputs (ReplayParts): {@code Robot} then
     * takes them from {@link #readExtras} and applies the tuning changes, instead of computing them.
     */
    default boolean replaysExtras() {
        return false;
    }

    /** Fills the logged timing, tuning, and worker inputs of this loop (only when {@link #replaysExtras}). */
    default void readExtras(TimingInputs timing, TuningInputs tuning, WorkerInputs worker) {
    }

    /** OpMode stop: frees what the world holds open (the webcam's vision portal). Never throws. Default: nothing. */
    default void close() {
    }
}
