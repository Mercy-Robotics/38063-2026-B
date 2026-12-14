package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.io.OdometryIO;
import org.firstinspires.ftc.teamcode.io.Parts;

/**
 * The real hardware world over plain fakes, for tests outside this package (the device adapters are package-private):
 * {@code arch/OdometryWrittenOnceTest} counts what reaches the fake Pinpoint.
 */
public final class HardwareFixture {
    private final Fakes.Source src = new Fakes.Source();
    private final Fakes.FakeClock clock = new Fakes.FakeClock();
    private final HardwareParts parts;

    /** A full robot of fakes; {@code match} null stays in INIT. */
    public HardwareFixture(MatchSource match) {
        parts = new HardwareParts(src, clock, match);
    }

    public Parts parts() {
        return parts;
    }

    public OdometryIO odometry() {
        return parts.odometry();
    }

    /** The hardware clock (advance it between loops). */
    public Clock clock() {
        return clock;
    }

    public void advanceMs(double ms) {
        clock.nowNs += (long) (ms * 1e6);
    }

    /** {@code resetPosAndIMU} calls that reached the Pinpoint (the one position write). */
    public int pinpointResets() {
        return src.pinpoint.resets;
    }

    /** {@code recalibrateIMU} calls that reached the Pinpoint (a gyro zero, no position change). */
    public int pinpointRecalibrations() {
        return src.pinpoint.recalibrations;
    }

    /** Every write that reached the Pinpoint, in order. */
    public int pinpointWrites() {
        return src.pinpoint.writes.size();
    }
}
