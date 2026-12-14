package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.GamepadIO;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.GamepadOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code GamepadIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Gamepad} record; outputs recorded, never sent. */
public final class GamepadIOReplay extends LogBackedIO implements GamepadIO {
    public GamepadIOReplay(ReplayParts parts) {
        super(parts, "Gamepad", "Gamepad");
    }

    @Override
    public void updateInputs(GamepadInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(GamepadOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
