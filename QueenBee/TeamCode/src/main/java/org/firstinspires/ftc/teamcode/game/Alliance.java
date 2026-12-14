package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.math.Angles;
import org.firstinspires.ftc.teamcode.math.Pose2;

/**
 * The two alliances. The field is rotated half a turn (not mirrored): data is written for RED, and {@link #fromRed} converts it for BLUE
 * as {@code (size - x, size - y, heading + 180 deg)}. Route poses are written for RED and go through it for BLUE.
 */
@PortedFrom("skeleton:logic/field/Alliance.java")
public enum Alliance {
    RED,
    BLUE;

    /** The other alliance. */
    public Alliance opposite() {
        return this == RED ? BLUE : RED;
    }

    /** RED-frame x to this alliance's x. {@code fieldSize} is the field width, in inches. */
    public double fromRedX(double redX, double fieldSize) {
        return this == RED ? redX : fieldSize - redX;
    }

    /** RED-frame y to this alliance's y. {@code fieldSize} is the field depth, in inches. */
    public double fromRedY(double redY, double fieldSize) {
        return this == RED ? redY : fieldSize - redY;
    }

    /** RED-frame pose to this alliance's pose. */
    public Pose2 fromRed(Pose2 red, double fieldSize) {
        if (this == RED) {
            return red;
        }
        return new Pose2(fieldSize - red.x, fieldSize - red.y, Angles.opposite(red.heading));
    }

    /** The inverse of {@link #fromRed}; a half turn undoes itself, so it is the same operation. */
    public Pose2 toRed(Pose2 own, double fieldSize) {
        return fromRed(own, fieldSize);
    }
}
