package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.OdometryIO;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code OdometryIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Odometry} record; outputs recorded, never sent. */
public final class OdometryIOReplay extends LogBackedIO implements OdometryIO {
    public OdometryIOReplay(ReplayParts parts) {
        super(parts, "Odometry", "Odometry");
    }

    @Override
    public void updateInputs(OdometryInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(OdometryOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
