package org.firstinspires.ftc.teamcode.queenbee.hardware;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.queenbee.config.Button;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants;

/** Reads a {@link Button} from a gamepad (triggers count past Driving.TRIGGER_THRESHOLD). */
public final class Pads {
    private Pads() {
    }

    public static boolean down(Gamepad g, Button b) {
        if (g == null || b == null) {
            return false;
        }
        double t = QueenBeeConstants.Driving.TRIGGER_THRESHOLD;
        switch (b) {
            case A:
                return g.a;
            case B:
                return g.b;
            case X:
                return g.x;
            case Y:
                return g.y;
            case DPAD_UP:
                return g.dpad_up;
            case DPAD_DOWN:
                return g.dpad_down;
            case DPAD_LEFT:
                return g.dpad_left;
            case DPAD_RIGHT:
                return g.dpad_right;
            case LEFT_BUMPER:
                return g.left_bumper;
            case RIGHT_BUMPER:
                return g.right_bumper;
            case LEFT_STICK_BUTTON:
                return g.left_stick_button;
            case RIGHT_STICK_BUTTON:
                return g.right_stick_button;
            case BACK:
                return g.back;
            case START:
                return g.start;
            case GUIDE:
                return g.guide;
            case LEFT_TRIGGER:
                return g.left_trigger > t;
            case RIGHT_TRIGGER:
                return g.right_trigger > t;
            default:
                return false;
        }
    }

    /** Either gamepad. */
    public static boolean either(Gamepad g1, Gamepad g2, Button b) {
        return down(g1, b) || down(g2, b);
    }
}
