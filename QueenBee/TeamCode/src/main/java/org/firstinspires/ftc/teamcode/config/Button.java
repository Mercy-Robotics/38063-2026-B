package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * Gamepad buttons the controls can use (see {@code Controls}), named like the Xbox labels.
 * PlayStation: cross = A, circle = B, square = X, triangle = Y, options = Menu, share = View.
 */
@PortedFrom("skeleton:config/Button.java")
public enum Button {
    // Direction pad.
    DPAD_UP,
    DPAD_DOWN,
    DPAD_LEFT,
    DPAD_RIGHT,
    // Face buttons (right-hand cluster).
    A,
    B,
    X,
    Y,
    // Bumpers above the triggers.
    LEFT_BUMPER,
    RIGHT_BUMPER,
    // Pressing a stick down (LS, RS).
    LEFT_STICK_BUTTON,
    RIGHT_STICK_BUTTON,
    // Middle buttons: BACK = View, START = Menu, GUIDE = the Xbox button (SDK names).
    BACK,
    START,
    GUIDE,
    // The analog triggers count as pressed past QbTuning.Driving.TRIGGER_THRESHOLD (added last: Kinetic keeps the older names).
    LEFT_TRIGGER,
    RIGHT_TRIGGER;

    /** An Xbox button with its plain name first: "A", "left bumper (LB)", "Menu (Start)". */
    public String label() {
        switch (this) {
            case A:
                return "A";
            case B:
                return "B";
            case X:
                return "X";
            case Y:
                return "Y";
            case DPAD_UP:
                return "D-pad up";
            case DPAD_DOWN:
                return "D-pad down";
            case DPAD_LEFT:
                return "D-pad left";
            case DPAD_RIGHT:
                return "D-pad right";
            case LEFT_BUMPER:
                return "left bumper (LB)";
            case RIGHT_BUMPER:
                return "right bumper (RB)";
            case LEFT_STICK_BUTTON:
                return "left stick button (LS)";
            case RIGHT_STICK_BUTTON:
                return "right stick button (RS)";
            case BACK:
                return "View (Back)";
            case START:
                return "Menu (Start)";
            case GUIDE:
                return "Xbox button";
            case LEFT_TRIGGER:
                return "left trigger (LT)";
            case RIGHT_TRIGGER:
                return "right trigger (RT)";
            default:
                return name();
        }
    }

    /** The short Xbox name for a Driver Station line: "LB", "RB", "LT", "RT", "LS", "RS", "View", "Menu"; the others as {@link #label()}. */
    public String shortLabel() {
        switch (this) {
            case LEFT_BUMPER:
                return "LB";
            case RIGHT_BUMPER:
                return "RB";
            case LEFT_TRIGGER:
                return "LT";
            case RIGHT_TRIGGER:
                return "RT";
            case LEFT_STICK_BUTTON:
                return "LS";
            case RIGHT_STICK_BUTTON:
                return "RS";
            case BACK:
                return "View";
            case START:
                return "Menu";
            default:
                return label();
        }
    }
}
