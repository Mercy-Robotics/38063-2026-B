package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.TurretIO;
import org.firstinspires.ftc.teamcode.io.TurretInputs;
import org.firstinspires.ftc.teamcode.io.TurretOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code TurretIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Turret} record; outputs recorded, never sent. */
public final class TurretIOReplay extends LogBackedIO implements TurretIO {
    public TurretIOReplay(ReplayParts parts) {
        super(parts, "Turret", "Turret");
    }

    @Override
    public void updateInputs(TurretInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(TurretOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
