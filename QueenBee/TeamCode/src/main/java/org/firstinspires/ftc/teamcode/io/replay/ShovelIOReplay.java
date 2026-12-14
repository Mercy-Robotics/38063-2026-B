package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.ShovelIO;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code ShovelIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Shovel} record; outputs recorded, never sent. */
public final class ShovelIOReplay extends LogBackedIO implements ShovelIO {
    public ShovelIOReplay(ReplayParts parts) {
        super(parts, "Shovel", "Shovel");
    }

    @Override
    public void updateInputs(ShovelInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(ShovelOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
