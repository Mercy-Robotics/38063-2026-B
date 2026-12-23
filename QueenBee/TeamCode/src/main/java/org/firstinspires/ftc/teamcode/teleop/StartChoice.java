package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/** The TeleOp start pose, stepped by RT in INIT. NONE seeds nothing: the assists refuse until the pose is trusted. */
public final class StartChoice {
    /** Press order. Code order is the log order: append only. */
    public enum Option { NONE, AUTO, START_PLACE }

    private Option option = Option.NONE;
    private boolean driverChose;
    private boolean autoAvailable;

    /** Whether an AUTO hand-off exists; with one and no driver press, AUTO is the default. */
    public void setAutoAvailable(boolean available) {
        autoAvailable = available;
        if (!driverChose) {
            option = available ? Option.AUTO : Option.NONE;
        } else if (option == Option.AUTO && !available) {
            option = Option.NONE;
        }
    }

    private static final Option[] OPTIONS = Option.values();

    /** The next choice; AUTO is skipped without a hand-off. */
    public void next() {
        driverChose = true;
        do {
            option = OPTIONS[(option.ordinal() + 1) % OPTIONS.length];
        } while (option == Option.AUTO && !autoAvailable);
    }

    public Option option() {
        return option;
    }

    /** A new OpMode. */
    public void reset() {
        option = Option.NONE;
        driverChose = false;
        autoAvailable = false;
    }

    /**
     * Back against the alliance wall rail, centered on the LOADING ZONE, facing away from the wall: a placement the
     * drivers can repeat without a jig (VERIFY with them). {@code out} receives x, y, heading (F).
     */
    public static void startPlace(Alliance alliance, double[] out) {
        double x = FieldConfig.FIELD_RAIL_INSET_M + QbConfig.Size.EXTENT_REAR_M;
        double y = 0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M);
        if (alliance == Alliance.BLUE) {
            FieldFrames.flip(x, y, 0.0, out);
        } else {
            out[0] = x;
            out[1] = y;
            out[2] = 0.0;
        }
    }

    public boolean seeds() {
        return option == Option.START_PLACE;
    }

    public String label() {
        switch (option) {
            case AUTO:
                return "AUTO";
            case START_PLACE:
                return "START PLACE";
            default:
                return "NONE";
        }
    }
}
