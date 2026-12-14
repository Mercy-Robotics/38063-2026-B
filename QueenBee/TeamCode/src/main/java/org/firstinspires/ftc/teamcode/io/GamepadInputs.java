package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Both Driver Station gamepads (PORT-MAP.md 15): per pad, 4 stick axes, 2 triggers, a button bit mask, and connected.
 * Index 0 is gamepad 1. Sticks as the SDK gives them (up is negative y).
 */
public final class GamepadInputs {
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

    /** Per pad: left stick x, -1 to 1. */
    public final double[] leftX = new double[2];
    /** Per pad: left stick y, -1 to 1 (up is negative). */
    public final double[] leftY = new double[2];
    /** Per pad: right stick x. */
    public final double[] rightX = new double[2];
    /** Per pad: right stick y. */
    public final double[] rightY = new double[2];
    /** Per pad: left trigger, 0 to 1. */
    public final double[] leftTrigger = new double[2];
    /** Per pad: right trigger, 0 to 1. */
    public final double[] rightTrigger = new double[2];
    /** Per pad: button bits ({@link #A} and so on). */
    public final int[] buttons = new int[2];
    /** Per pad: connected. */
    public final boolean[] connected = new boolean[2];

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putDoubles(leftX, 2);
        r.putDoubles(leftY, 2);
        r.putDoubles(rightX, 2);
        r.putDoubles(rightY, 2);
        r.putDoubles(leftTrigger, 2);
        r.putDoubles(rightTrigger, 2);
        r.putInts(buttons, 2);
        r.putBools(connected, 2);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        r.getDoubles(leftX, 2);
        r.getDoubles(leftY, 2);
        r.getDoubles(rightX, 2);
        r.getDoubles(rightY, 2);
        r.getDoubles(leftTrigger, 2);
        r.getDoubles(rightTrigger, 2);
        r.getInts(buttons, 2);
        r.getBools(connected, 2);
    }

    /** True when every bit of {@code button} is down on pad {@code pad} (0 or 1). */
    public boolean down(int pad, int button) {
        return (buttons[pad] & button) == button;
    }
}
