package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.core.IntentSource;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.drive.SticksDrive;
import org.firstinspires.ftc.teamcode.logging.InputRecorder;

/**
 * What {@link Robot} runs at steps 4, 7, 10, and 14 (G7): an {@link IntentSource} (default none), a {@link DriveStep}
 * (default {@link SticksDrive}, also the fallback), and an {@link InputRecorder} (default none). SIM plugs in
 * {@code PedroBridge} as the drive step; LOG plugs in {@code InputLog} as the recorder; the production wiring
 * ({@code Robot.create}) comes with the match programs (M5, M6). Immutable; {@code with...} returns a copy.
 */
public final class RobotHooks {
    public final IntentSource intent;
    public final DriveStep drive;
    public final InputRecorder recorder;

    /** The safe defaults: no intent, sticks drive, no recorder. */
    public RobotHooks() {
        this(null, null, null);
    }

    /** Any null takes its default. */
    public RobotHooks(IntentSource intent, DriveStep drive, InputRecorder recorder) {
        this.intent = intent != null ? intent : IntentSource.NONE;
        this.drive = drive != null ? drive : new SticksDrive();
        this.recorder = recorder != null ? recorder : InputRecorder.NONE;
    }

    public RobotHooks withIntent(IntentSource i) {
        return new RobotHooks(i, drive, recorder);
    }

    public RobotHooks withDrive(DriveStep d) {
        return new RobotHooks(intent, d, recorder);
    }

    public RobotHooks withRecorder(InputRecorder r) {
        return new RobotHooks(intent, drive, r);
    }
}
