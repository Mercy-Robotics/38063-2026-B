package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.math.Angles;
import org.firstinspires.ftc.teamcode.math.Pose2;

/**
 * The field turns half a turn between alliances (no mirror). Data is written for RED; {@link #fromRed} converts it for
 * BLUE.
 */
public enum Alliance {
    RED,
    BLUE;

    public Alliance opposite() {
        return this == RED ? BLUE : RED;
    }

    /** {@code fieldSize} and the coordinate share one unit. */
    public double fromRedX(double redX, double fieldSize) {
        return this == RED ? redX : fieldSize - redX;
    }

    public double fromRedY(double redY, double fieldSize) {
        return this == RED ? redY : fieldSize - redY;
    }

    public Pose2 fromRed(Pose2 red, double fieldSize) {
        if (this == RED) {
            return red;
        }
        return new Pose2(fieldSize - red.x, fieldSize - red.y, Angles.opposite(red.heading));
    }
}
