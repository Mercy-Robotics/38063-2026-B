package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;

/**
 * The TeleOp start pose (PORT-MAP.md 6.3 RT in INIT; StarterBot {@code StartChoice}; M5-PLAN.md G25): NONE, AUTO, or
 * START PLACE, stepped by RT presses. AUTO (the AUTO hand-off) is M6, so it is skipped while
 * {@link #setAutoAvailable} is false (always in M5). A driver's press keeps the choice through an alliance change.
 * <p>
 * START PLACE is the hand placement the drivers can repeat without a jig: the robot's back against the alliance wall
 * rail, centered on the LOADING ZONE, facing away from the wall (from the {@code FieldConfig} zone and rail keys and the
 * robot's rear extent) [VERIFY with the drivers]. NONE seeds nothing (the localizer waits for a fix; the assists refuse
 * until the pose is trusted). Field frame F, meters, radians. Pure, allocation-free.
 */
public final class StartChoice {
    /** The choices in press order. Code order is the log order: append only. */
    public enum Option { NONE, AUTO, START_PLACE }

    private Option option = Option.NONE;
    private boolean driverChose;
    private boolean autoAvailable;

    /** Whether a fresh AUTO hand-off exists (M6); with one and no driver press, AUTO is the default. */
    public void setAutoAvailable(boolean available) {
        autoAvailable = available;
        if (!driverChose) {
            option = available ? Option.AUTO : Option.NONE;
        } else if (option == Option.AUTO && !available) {
            option = Option.NONE;
        }
    }

    private static final Option[] OPTIONS = Option.values();

    /** RT pressed in INIT: the next choice (AUTO skipped when there is no hand-off). */
    public void next() {
        driverChose = true;
        Option[] all = OPTIONS;
        int i = option.ordinal();
        do {
            i = (i + 1) % all.length;
        } while (all[i] == Option.AUTO && !autoAvailable);
        option = all[i];
    }

    public Option option() {
        return option;
    }

    public boolean autoAvailable() {
        return autoAvailable;
    }

    /** A new OpMode. */
    public void reset() {
        option = Option.NONE;
        driverChose = false;
        autoAvailable = false;
    }

    /** START PLACE for {@code alliance} into {@code out[0..2]} (F: x, y, heading). */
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

    /** True when the choice seeds a pose (START PLACE; AUTO in M6). */
    public boolean seeds() {
        return option == Option.START_PLACE;
    }

    /** The short INIT label. */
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
