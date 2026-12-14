package org.firstinspires.ftc.teamcode.io;

/**
 * Driver Station gamepads (PORT-MAP.md 15). The sim's {@code SimDriver} scripts them.
 */
public interface GamepadIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(GamepadInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Never throws. */
    void applyOutputs(GamepadOutputs out);
}
