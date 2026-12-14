package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.ImuIO;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.ImuOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code ImuIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Imu} record; outputs recorded, never sent. */
public final class ImuIOReplay extends LogBackedIO implements ImuIO {
    public ImuIOReplay(ReplayParts parts) {
        super(parts, "Imu", "Imu");
    }

    @Override
    public void updateInputs(ImuInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(ImuOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
