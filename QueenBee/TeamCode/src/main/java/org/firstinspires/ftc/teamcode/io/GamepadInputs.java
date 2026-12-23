package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Both Driver Station gamepads; index 0 is gamepad 1. Sticks as the SDK gives them (up is negative y). */
public final class GamepadInputs implements LogFields {
    public static final int PADS = 2;
    public static final int A = 1;
    public static final int B = 1 << 1;
    public static final int X = 1 << 2;
    public static final int Y = 1 << 3;
    public static final int LEFT_BUMPER = 1 << 4;
    public static final int RIGHT_BUMPER = 1 << 5;
    public static final int DPAD_UP = 1 << 6;
    public static final int DPAD_DOWN = 1 << 7;
    public static final int DPAD_LEFT = 1 << 8;
    public static final int DPAD_RIGHT = 1 << 9;
    public static final int BACK = 1 << 10;
    public static final int START = 1 << 11;
    public static final int GUIDE = 1 << 12;
    public static final int LEFT_STICK_BUTTON = 1 << 13;
    public static final int RIGHT_STICK_BUTTON = 1 << 14;
    public static final int TOUCHPAD = 1 << 15;

    public final double[] leftX = new double[PADS];
    public final double[] leftY = new double[PADS];
    public final double[] rightX = new double[PADS];
    public final double[] rightY = new double[PADS];
    public final double[] leftTrigger = new double[PADS];
    public final double[] rightTrigger = new double[PADS];
    public final int[] buttons = new int[PADS]; // bits: A, B, and so on
    public final boolean[] connected = new boolean[PADS];

    @Override
    public void write(LogRecord r) {
        r.putDoubles(leftX, PADS);
        r.putDoubles(leftY, PADS);
        r.putDoubles(rightX, PADS);
        r.putDoubles(rightY, PADS);
        r.putDoubles(leftTrigger, PADS);
        r.putDoubles(rightTrigger, PADS);
        r.putInts(buttons, PADS);
        r.putBools(connected, PADS);
    }

    @Override
    public void read(LogRecord r) {
        r.getDoubles(leftX, PADS);
        r.getDoubles(leftY, PADS);
        r.getDoubles(rightX, PADS);
        r.getDoubles(rightY, PADS);
        r.getDoubles(leftTrigger, PADS);
        r.getDoubles(rightTrigger, PADS);
        r.getInts(buttons, PADS);
        r.getBools(connected, PADS);
    }

    /** True when every bit of {@code button} is down on pad {@code pad} (0 or 1). */
    public boolean down(int pad, int button) {
        return (buttons[pad] & button) == button;
    }
}
