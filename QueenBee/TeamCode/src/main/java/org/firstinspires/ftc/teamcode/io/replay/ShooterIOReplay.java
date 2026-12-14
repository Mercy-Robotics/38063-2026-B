package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.ShooterIO;
import org.firstinspires.ftc.teamcode.io.ShooterInputs;
import org.firstinspires.ftc.teamcode.io.ShooterOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code ShooterIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Shooter} record; outputs recorded, never sent. */
public final class ShooterIOReplay extends LogBackedIO implements ShooterIO {
    public ShooterIOReplay(ReplayParts parts) {
        super(parts, "Shooter", "Shooter");
    }

    @Override
    public void updateInputs(ShooterInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(ShooterOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
