package org.firstinspires.ftc.teamcode.io;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Gamepad rumble and LED color, per pad. */
public final class GamepadOutputs implements LogFields {
    public final int[] rumbleMs = new int[GamepadInputs.PADS]; // 0 = none this loop
    public final int[] ledRgb = new int[GamepadInputs.PADS]; // 0xRRGGBB

    @Override
    public void write(LogRecord r) {
        r.putInts(rumbleMs, GamepadInputs.PADS);
        r.putInts(ledRgb, GamepadInputs.PADS);
    }

    @Override
    public void read(LogRecord r) {
        r.getInts(rumbleMs, GamepadInputs.PADS);
        r.getInts(ledRgb, GamepadInputs.PADS);
    }

    /** The safe default: nothing moves. */
    public void safe() {
        Arrays.fill(rumbleMs, 0);
    }
}
