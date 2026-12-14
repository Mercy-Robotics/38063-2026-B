package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * SUPERSEDED by PORT-MAP.md 6 (mode changes are 1 s holds, not toggles; intake and indexer jobs are gamepad 1 only since
 * 2026-12-12): do not wire it; M5 {@code Bindings} replaces it (M0 review, rules m5).
 * <p>
 * Gamepad labels for Kinetic's Controllers page, one map per OpMode, built from {@link Controls} so a remapped button moves its
 * label too. Pure Java (the skeleton sent the rows through {@code kinetic.KineticBridge}, deleted in M0). Control ids are
 * the SDK names in lower case ("right_bumper", "dpad_up"), which Kinetic's control names accept.
 */
@PortedFrom("skeleton:logic/telemetry/ControlSheet.java")
public final class ControlSheet {
    /** Driver Station names (the name in each @TeleOp and @Autonomous line). */
    public static final String TELEOP = "Queen Bee TeleOp";
    public static final String AUTO = "Queen Bee Auto";

    /** Which gamepad a row is for. */
    public enum Pad { DRIVER, EITHER, INIT }

    /** One label row. */
    public static final class Row {
        public final Pad pad;
        public final String control;
        public final String action;

        Row(Pad pad, String control, String action) {
            this.pad = pad;
            this.control = control;
            this.action = action;
        }
    }

    /** One map. */
    public static final class Sheet {
        public final String opMode;
        public final List<Row> rows = new ArrayList<>();

        Sheet(String opMode) {
            this.opMode = opMode;
        }

        Sheet add(Pad pad, String control, String action) {
            rows.add(new Row(pad, control, action));
            return this;
        }

        Sheet add(Pad pad, Button b, String action) {
            return add(pad, id(b), action);
        }
    }

    private ControlSheet() {
    }

    /** The Kinetic control id of a button. */
    public static String id(Button b) {
        return b.name().toLowerCase(Locale.US);
    }

    public static List<Sheet> all() {
        List<Sheet> list = new ArrayList<>();
        list.add(teleOp());
        list.add(auto());
        return Collections.unmodifiableList(list);
    }

    static Sheet teleOp() {
        Sheet s = new Sheet(TELEOP);
        s.add(Pad.DRIVER, "left_stick", "Drive (field-centric)");
        s.add(Pad.DRIVER, "right_stick_x", "Turn");
        s.add(Pad.DRIVER, Controls.SLOW_MODE_BUTTON, "Slow drive (hold)");
        s.add(Pad.EITHER, Controls.INTAKE_BUTTON, "Intake (hold; stops at 4)");
        s.add(Pad.DRIVER, Controls.FIRE_BUTTON, "Fire (hold; each ball fires when every check passes)");
        s.add(Pad.DRIVER, Controls.ASSIST_BUTTON, "Mode assist (FLOWER: run the FLOWER tool)");
        s.add(Pad.EITHER, Controls.UNJAM_INDEXER_BUTTON, "Unjam indexer (hold); with B for 1 s: purge check");
        s.add(Pad.EITHER, Controls.UNJAM_SHOOTER_BUTTON, "Unjam shooter (hold); with Y for 1 s: purge check");
        s.add(Pad.EITHER, Controls.REVERSE_INTAKE_BUTTON, "Intake reverse, fast (hold)");
        s.add(Pad.EITHER, Controls.GENTLE_REVERSE_BUTTON, "Intake reverse, gentle (hold)");
        s.add(Pad.DRIVER, Controls.HEADING_RESET_BUTTON, "Reset heading (hold)");
        s.add(Pad.DRIVER, Controls.DRIVE_MODE_BUTTON, "Field-centric or robot-centric");
        s.add(Pad.EITHER, Controls.HAND_SHOOT_BUTTON, "Hand shoot (MANUAL: range step farther)");
        s.add(Pad.EITHER, Controls.PARK_BUTTON, "Park: lower the lift (MANUAL: range step nearer)");
        s.add(Pad.DRIVER, Controls.POLLEN_MODE_BUTTON, "POLLEN mode (MANUAL: reset the range; hold 1 s: re-home the turret)");
        s.add(Pad.DRIVER, Controls.NECTAR_MODE_BUTTON, "NECTAR mode (MANUAL: lift up or down; hold 1 s: re-home)");
        s.add(Pad.DRIVER, Controls.FLOWER_MODE_BUTTON, "FLOWER mode");
        s.add(Pad.DRIVER, Controls.MANUAL_MODE_BUTTON, "MANUAL mode");
        s.add(Pad.INIT, Controls.ALLIANCE_RED_BUTTON, "Alliance RED");
        s.add(Pad.INIT, Controls.ALLIANCE_BLUE_BUTTON, "Alliance BLUE");
        s.add(Pad.INIT, Controls.COUNT_UP_BUTTON, "Balls in the robot: one more");
        s.add(Pad.INIT, Controls.COUNT_DOWN_BUTTON, "Balls in the robot: one fewer");
        return s;
    }

    static Sheet auto() {
        Sheet s = new Sheet(AUTO);
        s.add(Pad.INIT, Controls.MENU_PREVIOUS_ROUTE_BUTTON, "Previous route");
        s.add(Pad.INIT, Controls.MENU_NEXT_ROUTE_BUTTON, "Next route");
        s.add(Pad.INIT, Controls.ALLIANCE_RED_BUTTON, "Alliance RED");
        s.add(Pad.INIT, Controls.ALLIANCE_BLUE_BUTTON, "Alliance BLUE");
        return s;
    }
}
