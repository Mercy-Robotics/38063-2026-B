package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.WallSensorIO;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code WallSensorIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/WallSensor} record; outputs recorded, never sent. */
public final class WallSensorIOReplay extends LogBackedIO implements WallSensorIO {
    public WallSensorIOReplay(ReplayParts parts) {
        super(parts, "WallSensor", "WallSensor");
    }

    @Override
    public void updateInputs(WallSensorInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(WallSensorOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
