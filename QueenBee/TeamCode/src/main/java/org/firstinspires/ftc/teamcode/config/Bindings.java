// STUDENTS: the one controls table (PORT-MAP.md 6). Change a row here; BindingsTest, ControlsCarryOverTest, and
// ControlsDocsTest then say what else moved (run the docs writer: -Pqb.writeControls=true).
package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.core.EdgeButton;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The one controls table (PORT-MAP.md 6.1 to 6.5; M5-PLAN.md G26): one {@link Row} per (OpMode, phase, mode, control)
 * with the pad, the kind (hold, press, 1 s hold, axis), the job, a label of 12 characters or fewer, the booklet text,
 * and the StarterBot job it replaces. Everything about the controls comes from here: the TeleOp mapping
 * ({@link Reader}, the only class that reads gamepads), the {@code Kinetic.controls} labels ({@link #labels}), and
 * {@code docs/CONTROLS.md} plus the golden sheet ({@link #controlsMarkdown}, {@link #goldenSheet}; written by
 * {@code ControlsDocsTest} under {@code -Pqb.writeControls=true}). It replaces the skeleton's {@code Controls} and
 * {@code ControlSheet}.
 * <p>
 * Rules (PORT-MAP.md 6.1, BindingsTest): the StarterBot layout is kept; new jobs only on D-pad left, D-pad right, the
 * stick presses, and the free gamepad 2 controls (the target picker and the forced-park cancel); every action after PLAY
 * is a hold, except Menu (field or robot centric, P9), the two picker presses (6.2.6), and the three MANUAL preset steps
 * (the StarterBot Manual layout, P4); mode changes are 1 s holds; A, B, and Menu are never used in INIT; intake and
 * indexer jobs are gamepad 1 only (user decision 2026-12-12).
 * <p>
 * Pure Java. The table is built once (class init); the {@link Reader} allocates nothing per loop.
 */
@PortedFrom("skeleton:logic/telemetry/ControlSheet.java")
public final class Bindings {
    private Bindings() {
    }

    /** A 1 s hold (mode changes, the INIT confirm, the forced-park cancel; PORT-MAP.md 6.1). */
    public static final double LONG_HOLD_S = 1.0; // FINAL (design: 1 s, PORT-MAP.md 6.1)
    /** The heading reset hold (View, gamepad 1; StarterBot Driving.HEADING_RESET_HOLD_SEC). */
    public static final double HEADING_HOLD_S = 0.5; // FINAL (StarterBot value)
    /** Labels on the Controllers page and the Driver Station help line: at most this many characters. */
    public static final int LABEL_MAX = 12;

    /** The OpModes whose controls live here, with their Driver Station names. */
    public enum OpMode {
        QB_TELEOP("QB TeleOp"),
        QB_MANUAL_TELEOP("QB Manual TeleOp"),
        QB_AUTO("QB Auto");

        public final String driverStationName;

        OpMode(String driverStationName) {
            this.driverStationName = driverStationName;
        }
    }

    /** When a row works. */
    public enum Phase { INIT, PLAY }

    /** Which gamepad: 1 only, 2 only, or either. */
    public enum Pad {
        ONE("1"),
        TWO("2"),
        EITHER("either");

        public final String text;

        Pad(String text) {
            this.text = text;
        }

        /** True when gamepad index {@code pad} (0 or 1) works this row. */
        public boolean covers(int pad) {
            return this == EITHER || (pad == 0 ? this == ONE : this == TWO);
        }
    }

    /** How a control is used. */
    public enum Kind {
        HOLD("hold", "hold"),
        PRESS("press", "press"),
        /** Held {@link #LONG_HOLD_S}: acts once per hold. */
        HOLD_1S("hold 1 s", "hold"),
        /** Held {@link #HEADING_HOLD_S}: acts once per hold. */
        HOLD_HALF_S("hold 0.5 s", "hold"),
        AXIS("axis", "axis");

        public final String text;
        /** The {@code KineticControls} mode word. */
        public final String kinetic;

        Kind(String text, String kinetic) {
            this.text = text;
            this.kinetic = kinetic;
        }

        /** A hold of any length (or a stick): the house rule's "hold, not toggle". */
        public boolean isHoldLike() {
            return this == HOLD || this == HOLD_1S || this == HOLD_HALF_S || this == AXIS;
        }

        /** The hold time that fires a timed hold (0 for the others). */
        public double holdS() {
            return this == HOLD_1S ? LONG_HOLD_S : this == HOLD_HALF_S ? HEADING_HOLD_S : 0.0;
        }
    }

    /** Every control of an Xbox-style pad, with its {@link GamepadInputs} bit (0 for sticks and triggers). */
    public enum Control {
        LEFT_STICK("Left stick", "left_stick", 0),
        RIGHT_STICK_X("Right stick X", "right_stick_x", 0),
        LEFT_TRIGGER("LT", "left_trigger", 0),
        RIGHT_TRIGGER("RT", "right_trigger", 0),
        DPAD_UP("D-pad up", "dpad_up", GamepadInputs.DPAD_UP),
        DPAD_DOWN("D-pad down", "dpad_down", GamepadInputs.DPAD_DOWN),
        DPAD_LEFT("D-pad left", "dpad_left", GamepadInputs.DPAD_LEFT),
        DPAD_RIGHT("D-pad right", "dpad_right", GamepadInputs.DPAD_RIGHT),
        A("A", "a", GamepadInputs.A),
        B("B", "b", GamepadInputs.B),
        X("X", "x", GamepadInputs.X),
        Y("Y", "y", GamepadInputs.Y),
        LEFT_BUMPER("LB", "left_bumper", GamepadInputs.LEFT_BUMPER),
        RIGHT_BUMPER("RB", "right_bumper", GamepadInputs.RIGHT_BUMPER),
        LEFT_STICK_BUTTON("LS press", "left_stick_button", GamepadInputs.LEFT_STICK_BUTTON),
        RIGHT_STICK_BUTTON("RS press", "right_stick_button", GamepadInputs.RIGHT_STICK_BUTTON),
        VIEW("View", "back", GamepadInputs.BACK),
        MENU("Menu", "start", GamepadInputs.START),
        GUIDE("Xbox button", "guide", GamepadInputs.GUIDE);

        public final String shortName;
        /** The Kinetic control id (the SDK field name). */
        public final String kineticId;
        public final int bit;

        Control(String shortName, String kineticId, int bit) {
            this.shortName = shortName;
            this.kineticId = kineticId;
            this.bit = bit;
        }

        /** A stick (an axis, never a button). */
        public boolean isStick() {
            return this == LEFT_STICK || this == RIGHT_STICK_X;
        }
    }

    /** What a row does. {@code teleop/DriverIntent} turns each into a {@code Requests} field. */
    public enum Job {
        // after PLAY, every mode
        DRIVE, TURN, SLOW, COLLECT, INDEXER_BACK, FLYWHEEL_BACK, ROLLER_BACK, GENTLE_REVERSE, DRIVE_FRAME,
        HEADING_RESET, CANCEL_FORCED_PARK,
        // after PLAY, AUTO_SCORE and AIM_ASSIST
        SCORE_ASSIST, FIRE, ELEMENT_ASSIST, HAND_SHOT, PARK, HOLD_FIRE, TO_MANUAL, PICK_PREVIOUS, PICK_NEXT,
        // after PLAY, MANUAL
        FIRE_PRESET, SHOVEL_BY_HAND, PRESET_FARTHER, PRESET_NEARER, PRESET_RESET, LIFT_UP, BACK_FROM_MANUAL,
        // INIT (TeleOp)
        ALLIANCE_RED, ALLIANCE_BLUE, START_POSE_NEXT, MODE_AUTO_SCORE, MODE_AIM_ASSIST, MODE_MANUAL, COUNT_UP,
        COUNT_DOWN, INIT_CONFIRM,
        // INIT (AUTO, AutoSelector, M6)
        SET_PREVIOUS, SET_NEXT, ROUTE_PREVIOUS, ROUTE_NEXT, OPTIONS_PAGE, CHECKER_LINES, PLACED_OVERRIDE,
        // AUTONOMY.md 9 (appended): the AUTONOMOUS mode's INIT pick and the gamepad 2 intent hints (decision AU-2)
        MODE_AUTONOMOUS, HINT_PARTNER_FLOWER, HINT_PARTNER_FACE, HINT_DEFENDER, HINT_FLOWER_TAKEN
    }

    /** One row of the table. */
    public static final class Row {
        public final OpMode opMode;
        public final Phase phase;
        /** The TeleOp modes it works in, a bit mask over {@link TeleOpMode#ordinal()} (INIT rows: every mode). */
        public final int modes;
        public final Control control;
        public final Pad pad;
        public final Kind kind;
        public final Job job;
        /** The Controllers page and Driver Station label (12 characters or fewer). */
        public final String label;
        /** The booklet and {@code docs/CONTROLS.md} text. */
        public final String booklet;
        /** The StarterBot job on this control in the matching OpMode and phase, or "" (the control was free). */
        public final String starterBot;
        /** Why this row differs from the StarterBot (place, pad, or kind), or "" when it does not. */
        public final String reason;

        Row(OpMode opMode, Phase phase, int modes, Control control, Pad pad, Kind kind, Job job, String label,
            String booklet, String starterBot, String reason) {
            this.opMode = opMode;
            this.phase = phase;
            this.modes = modes;
            this.control = control;
            this.pad = pad;
            this.kind = kind;
            this.job = job;
            this.label = label;
            this.booklet = booklet;
            this.starterBot = starterBot;
            this.reason = reason;
        }

        /** True in mode {@code m}. */
        public boolean in(TeleOpMode m) {
            return (modes & bit(m)) != 0;
        }

        @Override
        public String toString() {
            return opMode.driverStationName + " " + phase + " " + modeText(modes) + " " + control.shortName + " (pad "
                    + pad.text + ", " + kind.text + "): " + job;
        }
    }

    /** One {@code Kinetic.controls} label: gamepad (1 or 2), control id, action, mode word, INIT only. */
    public static final class Label {
        public final int gamepad;
        public final String control;
        public final String action;
        public final String kind;
        public final boolean initOnly;

        Label(int gamepad, String control, String action, String kind, boolean initOnly) {
            this.gamepad = gamepad;
            this.control = control;
            this.action = action;
            this.kind = kind;
            this.initOnly = initOnly;
        }

        @Override
        public String toString() {
            return gamepad + " " + control + " " + kind + (initOnly ? " init" : "") + " " + action;
        }
    }

    // ------------------------------------------------------------------------------------------------ mode masks

    /** The mask bit of one mode. */
    public static int bit(TeleOpMode m) {
        return 1 << m.ordinal();
    }

    static final int AS = 1 << TeleOpMode.AUTO_SCORE.ordinal();
    static final int AA = 1 << TeleOpMode.AIM_ASSIST.ordinal();
    static final int MN = 1 << TeleOpMode.MANUAL.ordinal();
    static final int AU = 1 << TeleOpMode.AUTONOMOUS.ordinal();
    static final int ALL = AS | AA | MN | AU;
    /** The aiming modes: the assists, the hand shot, HOLD FIRE, and the picker work here (AUTONOMOUS too, AUTONOMY.md 9). */
    static final int AUTO_MODES = AS | AA | AU;
    /** RT is the score spot assist (the robot fires on its own). */
    static final int SCORE_MODES = AS | AU;

    static String modeText(int modes) {
        if (modes == ALL) {
            return "all modes";
        }
        StringBuilder sb = new StringBuilder();
        for (TeleOpMode m : TeleOpMode.values()) {
            if ((modes & bit(m)) != 0) {
                if (sb.length() > 0) {
                    sb.append(", ");
                }
                sb.append(m.name());
            }
        }
        return sb.toString();
    }

    // ------------------------------------------------------------------------------------------------ the table

    private static final String SB_PAD = "intake and indexer jobs on gamepad 1 only (user decision 2026-12-12)";
    private static final String SB_HOLD_MODE = "mode changes are 1 s holds (PORT-MAP.md 6.1, decision 3)";
    private static final List<Row> ROWS;

    static {
        List<Row> t = new ArrayList<>();
        teleOp(t, OpMode.QB_TELEOP);
        teleOp(t, OpMode.QB_MANUAL_TELEOP);
        auto(t);
        ROWS = Collections.unmodifiableList(t);
    }

    private static void add(List<Row> t, OpMode o, Phase ph, int modes, Control c, Pad p, Kind k, Job j, String label,
                            String booklet, String sb, String reason) {
        t.add(new Row(o, ph, modes, c, p, k, j, label, booklet, sb, reason));
    }

    /** The PLAY and INIT rows of a TeleOp (PORT-MAP.md 6.2, 6.3); the MANUAL TeleOp (P7) runs MANUAL only. */
    private static void teleOp(List<Row> t, OpMode o) {
        boolean full = o == OpMode.QB_TELEOP;
        int all = full ? ALL : MN;
        Phase p = Phase.PLAY;
        // StarterBot jobs: the competition TeleOp (BioBuzzRobot) for AUTO_SCORE and AIM_ASSIST rows, the Manual TeleOp
        // for MANUAL rows (PORT-MAP.md 6.2 column 4)
        add(t, o, p, all, Control.LEFT_STICK, Pad.ONE, Kind.AXIS, Job.DRIVE, "Drive",
                "Drive, field-centric by default. A hard push (over 0.6 for 0.15 s) takes over from any assist except the"
                        + " forced park; you then drive robot-centric until you let go of the assist button.",
                "Drive (field-centric by default)", "");
        add(t, o, p, all, Control.RIGHT_STICK_X, Pad.ONE, Kind.AXIS, Job.TURN, "Turn",
                "Turn (right = clockwise). The turret keeps aiming while the robot turns.", "Turn (right = clockwise)", "");
        if (full) {
            add(t, o, p, SCORE_MODES, Control.RIGHT_TRIGGER, Pad.ONE, Kind.HOLD, Job.SCORE_ASSIST, "Score spot",
                    "Score assist: drive to the best score spot; the robot keeps firing on its own. Let go: you drive.",
                    "Auto-score: drive, aim, shoot until you let go", "");
            add(t, o, p, AA, Control.RIGHT_TRIGGER, Pad.ONE, Kind.HOLD, Job.FIRE, "Fire",
                    "Fire one ball per passing gate check while held.",
                    "Auto-score: drive, aim, shoot until you let go", "AIM_ASSIST: the driver fires (ARCHITECTURE.md 12)");
        }
        add(t, o, p, MN, Control.RIGHT_TRIGGER, Pad.ONE, Kind.HOLD, Job.FIRE_PRESET, "Fire preset",
                "Fire the preset: wheel and hood from the preset, turret at 0 deg (out the back); feeds when at speed"
                        + " and the robot is still.",
                "SHOOT: flywheel spins up, feeds when fast enough", "RT on gamepad 1 only (PORT-MAP.md 6.2)");
        if (full) {
            add(t, o, p, AUTO_MODES, Control.LEFT_TRIGGER, Pad.ONE, Kind.HOLD, Job.ELEMENT_ASSIST, "FLOWER pull",
                    "Element assist at the nearest element: the FLOWER pull (M5; GARDEN corner and LOADING ZONE catch"
                            + " come with M7). Empty robot, lift down. Let go: the shovel holds, then backs off.",
                    "FLOWER assist: line up, wiggle the POLLEN out", "");
        }
        add(t, o, p, MN, Control.LEFT_TRIGGER, Pad.ONE, Kind.HOLD, Job.SHOVEL_BY_HAND, "Shovel",
                "Shovel by hand at a FLOWER only (never a floor scoop): hold = deploy and insert; still 0.3 s = drain;"
                        + " let go = retract and stow. Empty robot only.",
                "", "new job on the StarterBot Manual TeleOp's free LT (PORT-MAP.md 6.2, shovel v2)");
        add(t, o, p, all, Control.LEFT_BUMPER, Pad.ONE, Kind.HOLD, Job.SLOW, "Slow drive",
                "Slow drive (40%).", "Slow drive (40% speed)",
                "gamepad 1 only in every mode (PORT-MAP.md 6.2; the Manual TeleOp had either pad)");
        add(t, o, p, all, Control.RIGHT_BUMPER, Pad.ONE, Kind.HOLD, Job.COLLECT, "Collect",
                "COLLECT: intake and index; stops at 4 held (G407); opponent NECTAR is rejected at the mouth (G408).",
                "INTAKE: roller and corner servos pull POLLEN in", SB_PAD);
        if (full) {
            add(t, o, p, AUTO_MODES, Control.DPAD_UP, Pad.EITHER, Kind.HOLD, Job.HAND_SHOT, "Hand shot",
                    "Hand shot: turret to 0 deg, preset wheel and hood; feeds while held when at speed and still."
                            + " Still needs a recent fix.",
                    "SHOOT by hand at 1125 ticks/s", "");
            add(t, o, p, AUTO_MODES, Control.DPAD_DOWN, Pad.ONE, Kind.HOLD, Job.PARK, "Park",
                    "Park assist: lift down and shovel stowed first, then drive into the own LOADING ZONE."
                            + " Needs Position: KNOWN.",
                    "Park assist: drive into own LOADING ZONE", "");
            add(t, o, p, AUTO_MODES, Control.DPAD_LEFT, Pad.ONE, Kind.HOLD, Job.HOLD_FIRE, "Hold fire",
                    "HOLD FIRE: no shot while held (vetoes auto-fire and RT).", "", "");
        }
        add(t, o, p, MN, Control.DPAD_UP, Pad.EITHER, Kind.PRESS, Job.PRESET_FARTHER, "Preset far",
                "Preset one step farther.", "Shoot speed +25 ticks/s", "");
        add(t, o, p, MN, Control.DPAD_DOWN, Pad.EITHER, Kind.PRESS, Job.PRESET_NEARER, "Preset near",
                "Preset one step nearer.", "Shoot speed -25 ticks/s", "");
        add(t, o, p, MN, Control.DPAD_LEFT, Pad.EITHER, Kind.PRESS, Job.PRESET_RESET, "Preset 39in",
                "Preset back to 39 in.", "Shoot speed back to 1125 ticks/s", "");
        add(t, o, p, MN, Control.DPAD_RIGHT, Pad.ONE, Kind.HOLD, Job.LIFT_UP, "Lift up",
                "Lift up while held (only under 0.3 m/s); let go = down.", "", "");
        if (full) {
            add(t, o, p, AUTO_MODES, Control.RIGHT_STICK_BUTTON, Pad.ONE, Kind.HOLD_1S, Job.TO_MANUAL, "To MANUAL",
                    "Hold 1 s: switch to MANUAL (one long rumble).", "", "");
            add(t, o, p, MN, Control.RIGHT_STICK_BUTTON, Pad.ONE, Kind.HOLD_1S, Job.BACK_FROM_MANUAL, "Back to mode",
                    "Hold 1 s: back to the mode picked in INIT.", "", "");
        }
        add(t, o, p, all, Control.Y, Pad.ONE, Kind.HOLD, Job.INDEXER_BACK, "Indexer back",
                "Indexer backward (jam); beats shooting and holds fire.", "Feeder backward slowly (clear a jam)", SB_PAD);
        add(t, o, p, all, Control.B, Pad.EITHER, Kind.HOLD, Job.FLYWHEEL_BACK, "Wheel back",
                "Flywheel backward (jam, both rollers through the belt); brakes on release; holds fire.",
                "Flywheel backward slowly (clear a jam)", "");
        add(t, o, p, all, Control.A, Pad.ONE, Kind.HOLD, Job.ROLLER_BACK, "Roller back",
                "Intake roller backward (a ball out of the mouth); a GATE shovel goes to STOW first.",
                "Intake roller backward (push POLLEN out)", SB_PAD);
        add(t, o, p, all, Control.X, Pad.ONE, Kind.HOLD, Job.GENTLE_REVERSE, "Gentle rev",
                "Gentle reverse: roller and vectoring wheels backward at 0.3 (pushes a pocket ball out).",
                "Corner servos backward (push POLLEN out)", SB_PAD);
        add(t, o, p, all, Control.MENU, Pad.ONE, Kind.PRESS, Job.DRIVE_FRAME, "Field/robot",
                "Press: field-centric or robot-centric (1 buzz = field, 2 blips = robot).",
                "Switch field-centric / robot-centric", "");
        add(t, o, p, all, Control.VIEW, Pad.ONE, Kind.HOLD_HALF_S, Job.HEADING_RESET, "Set heading",
                "Hold 0.5 s with the front away from you: set the field heading. Only when no assist runs.",
                "Set heading: robot faces away from you (hold 0.5 s)", "");
        add(t, o, p, all, Control.VIEW, Pad.TWO, Kind.HOLD_1S, Job.CANCEL_FORCED_PARK, "Cancel park",
                "Hold 1 s after 1:00: cancel the forced park for this match (U2a); the PARK NOW cue still fires.",
                "", "");
        if (full) {
            add(t, o, p, AUTO_MODES, Control.LEFT_BUMPER, Pad.TWO, Kind.PRESS, Job.PICK_PREVIOUS, "Pick prev",
                    "Target picker: previous target (shown on line 5); RT, LT, or D-pad down runs it.", "", "");
            add(t, o, p, AUTO_MODES, Control.RIGHT_BUMPER, Pad.TWO, Kind.PRESS, Job.PICK_NEXT, "Pick next",
                    "Target picker: next target; clears after 10 s unused or when its action ends.", "",
                    "gamepad 2 RB is free once intake is gamepad 1 only (user decision 2026-12-12)");
        }
        if (full) {
            // AUTONOMY.md 9, decision AU-2: gamepad 2 tells the AUTONOMOUS robot what the drive team sees (TeleOp only)
            add(t, o, p, AU, Control.DPAD_LEFT, Pad.TWO, Kind.PRESS, Job.HINT_PARTNER_FLOWER, "Partner FLWR",
                    "AUTONOMOUS hint: the partner is going to the FLOWER nearest it; the robot leaves that FLOWER and"
                            + " its lane alone for a while.", "", "new (AUTONOMY.md 9, decision AU-2)");
            add(t, o, p, AU, Control.DPAD_RIGHT, Pad.TWO, Kind.PRESS, Job.HINT_PARTNER_FACE, "Partner face",
                    "AUTONOMOUS hint: the partner is shooting at our up CELL's face; the robot scores from the other"
                            + " spots for a while.", "", "new (AUTONOMY.md 9, decision AU-2)");
            add(t, o, p, AU, Control.DPAD_DOWN, Pad.TWO, Kind.PRESS, Job.HINT_DEFENDER, "Defender",
                    "AUTONOMOUS hint: a defender is on us; the robot treats the nearest opponent as a hard keep-out"
                            + " for a while.", "", "new (AUTONOMY.md 9, decision AU-2)");
            add(t, o, p, AU, Control.Y, Pad.TWO, Kind.PRESS, Job.HINT_FLOWER_TAKEN, "FLOWER taken",
                    "AUTONOMOUS hint: the FLOWER nearest the robot has been pulled; it is skipped for a while.", "",
                    "new (AUTONOMY.md 9, decision AU-2)");
        }
        // INIT (gamepad 1, PORT-MAP.md 6.3); A, B, and Menu are never used in INIT
        Phase i = Phase.INIT;
        add(t, o, i, ALL, Control.DPAD_LEFT, Pad.ONE, Kind.PRESS, Job.ALLIANCE_RED, "RED",
                "Alliance RED (the gamepad light shows it).", full ? "Alliance RED" : "", full ? "" : "new in the MANUAL TeleOp");
        add(t, o, i, ALL, Control.DPAD_RIGHT, Pad.ONE, Kind.PRESS, Job.ALLIANCE_BLUE, "BLUE",
                "Alliance BLUE (the gamepad light shows it).", full ? "Alliance BLUE" : "",
                full ? "" : "new in the MANUAL TeleOp");
        add(t, o, i, ALL, Control.RIGHT_TRIGGER, Pad.ONE, Kind.PRESS, Job.START_POSE_NEXT, "Start pose",
                "Next start pose: NONE, START PLACE (AUTO comes with the M6 hand-off).",
                full ? "Next START POSE choice" : "", full ? "" : "new in the MANUAL TeleOp");
        if (full) {
            add(t, o, i, ALL, Control.Y, Pad.ONE, Kind.HOLD_1S, Job.MODE_AUTO_SCORE, "AUTO_SCORE",
                    "Hold 1 s: mode AUTO_SCORE (default; 1 blip).", "", SB_HOLD_MODE);
            add(t, o, i, ALL, Control.X, Pad.ONE, Kind.HOLD_1S, Job.MODE_AIM_ASSIST, "AIM_ASSIST",
                    "Hold 1 s: mode AIM_ASSIST (2 blips).", "", SB_HOLD_MODE);
            add(t, o, i, ALL, Control.LEFT_BUMPER, Pad.ONE, Kind.HOLD_1S, Job.MODE_MANUAL, "MANUAL",
                    "Hold 1 s: mode MANUAL (1 long rumble).", "", SB_HOLD_MODE);
            add(t, o, i, ALL, Control.RIGHT_BUMPER, Pad.ONE, Kind.HOLD_1S, Job.MODE_AUTONOMOUS, "AUTONOMOUS",
                    "Hold 1 s: mode AUTONOMOUS (only when Autonomy.ENABLED): the robot drives, collects, scores, and"
                            + " parks; a hard stick push takes over, sticks idle hands it back.", "", SB_HOLD_MODE);
        }
        add(t, o, i, ALL, Control.DPAD_UP, Pad.ONE, Kind.PRESS, Job.COUNT_UP, "Balls +1",
                "Ball count +1 (only when no fresh AUTO hand-off).", "", "skeleton INIT count entry (PORT-MAP.md 6.3)");
        add(t, o, i, ALL, Control.DPAD_DOWN, Pad.ONE, Kind.PRESS, Job.COUNT_DOWN, "Balls -1",
                "Ball count -1 (only when no fresh AUTO hand-off).", "", "skeleton INIT count entry (PORT-MAP.md 6.3)");
        add(t, o, i, ALL, Control.RIGHT_STICK_BUTTON, Pad.ONE, Kind.HOLD_1S, Job.INIT_CONFIRM, "Zero confirm",
                "Hold 1 s, hands off, turret on its ZERO stop: store the turret zero and arm the gyro zero (taken on"
                        + " the first still second).",
                "", "the INIT confirm (TurretZero, GyroGuard; AUTO-SPIN)");
    }

    /** The AUTO INIT rows (PORT-MAP.md 6.4; AutoSelector reads them in M6). */
    private static void auto(List<Row> t) {
        OpMode o = OpMode.QB_AUTO;
        Phase i = Phase.INIT;
        add(t, o, i, ALL, Control.LEFT_BUMPER, Pad.ONE, Kind.PRESS, Job.SET_PREVIOUS, "Set prev",
                "Previous set: ADAPTIVE (Mode 1), SELF TIP, PARTNER TIP, NO TIP.", "Previous set", "");
        add(t, o, i, ALL, Control.RIGHT_BUMPER, Pad.ONE, Kind.PRESS, Job.SET_NEXT, "Set next",
                "Next set.", "Next set", "");
        add(t, o, i, ALL, Control.DPAD_UP, Pad.ONE, Kind.PRESS, Job.ROUTE_PREVIOUS, "Route prev",
                "Previous route in the set (ADAPTIVE: previous start spot).", "Previous route", "");
        add(t, o, i, ALL, Control.DPAD_DOWN, Pad.ONE, Kind.PRESS, Job.ROUTE_NEXT, "Route next",
                "Next route in the set (ADAPTIVE: next start spot).", "Next route", "");
        add(t, o, i, ALL, Control.DPAD_LEFT, Pad.ONE, Kind.PRESS, Job.ALLIANCE_RED, "RED",
                "Alliance RED.", "Alliance RED", "");
        add(t, o, i, ALL, Control.DPAD_RIGHT, Pad.ONE, Kind.PRESS, Job.ALLIANCE_BLUE, "BLUE",
                "Alliance BLUE.", "Alliance BLUE", "");
        add(t, o, i, ALL, Control.Y, Pad.ONE, Kind.PRESS, Job.OPTIONS_PAGE, "Options",
                "Options page on or off (partner preset, task switches, PARK or HIDE end).", "",
                "new AUTO options page (PORT-MAP.md 6.4)");
        add(t, o, i, ALL, Control.RIGHT_STICK_BUTTON, Pad.ONE, Kind.HOLD_1S, Job.INIT_CONFIRM, "Zero confirm",
                "Hold 1 s on the ZERO stop: store the turret zero; arms the gyro zero on the first still second.", "",
                "the INIT confirm (TurretZero, GyroGuard; AUTO-SPIN)");
        add(t, o, i, ALL, Control.X, Pad.ONE, Kind.HOLD_1S, Job.CHECKER_LINES, "Route check",
                "Hold 1 s: show the route's checker lines (WARN and ERROR).", "", "new (PORT-MAP.md 6.4)");
        add(t, o, i, ALL, Control.LEFT_STICK_BUTTON, Pad.ONE, Kind.HOLD_1S, Job.PLACED_OVERRIDE, "Override",
                "Hold 1 s: arm despite a failed PLACED check (logged with the offset).", "", "new (PORT-MAP.md 6.4)");
    }

    /** Every row, in table order. */
    public static List<Row> rows() {
        return ROWS;
    }

    /** The rows of one OpMode and phase. */
    public static List<Row> rows(OpMode o, Phase ph) {
        List<Row> out = new ArrayList<>();
        for (Row r : ROWS) {
            if (r.opMode == o && r.phase == ph) {
                out.add(r);
            }
        }
        return out;
    }

    /** The row that does {@code job} in this OpMode, phase, and mode, or null. */
    public static Row rowFor(OpMode o, Phase ph, TeleOpMode m, Job job) {
        for (Row r : ROWS) {
            if (r.opMode == o && r.phase == ph && r.in(m) && r.job == job) {
                return r;
            }
        }
        return null;
    }

    // ------------------------------------------------------------------------------------------------ Kinetic labels

    /**
     * The {@code Kinetic.controls} labels of one OpMode in one mode (INIT rows first marked INIT only, then PLAY), one per
     * gamepad: an "either" row gives a gamepad 1 and a gamepad 2 label. {@code KineticSetup} declares them at INIT and on a
     * mode change only (it allocates).
     */
    public static List<Label> labels(OpMode o, TeleOpMode m) {
        List<Label> out = new ArrayList<>();
        for (Phase ph : new Phase[]{Phase.INIT, Phase.PLAY}) {
            for (Row r : ROWS) {
                if (r.opMode != o || r.phase != ph || !r.in(m)) {
                    continue;
                }
                for (int pad = 0; pad < 2; pad++) {
                    if (r.pad.covers(pad)) {
                        out.add(new Label(pad + 1, r.control.kineticId, r.label, r.kind.kinetic, ph == Phase.INIT));
                    }
                }
            }
        }
        return out;
    }

    // ------------------------------------------------------------------------------------------------ docs

    /** The text of {@code docs/CONTROLS.md} (ControlsDocsTest keeps the file equal to it). */
    public static String controlsMarkdown() {
        StringBuilder sb = new StringBuilder();
        sb.append("# Queen Bee controls\n\n");
        sb.append("Generated from `QueenBee/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/Bindings.java`")
                .append(" by `ControlsDocsTest`; do not edit by hand. Rewrite it with\n")
                .append("`.\\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests \"*ControlsDocsTest\"")
                .append(" -Pqb.writeControls=true`.\n\n");
        sb.append("Xbox names: Menu = START, View = BACK. Pad \"either\" = gamepad 1 or 2. Every action after PLAY is a")
                .append(" hold, except Menu,\nthe gamepad 2 target picker presses, and the MANUAL preset steps.")
                .append(" Mode changes are 1 s holds. A, B, and Menu are never\nused in INIT.")
                .append(" QB Auto is Queen Bee's own OpMode, not a Kinetic auto OpMode, so Kinetic's competition-mode\n")
                .append("INIT picker (gamepad 1 D-pad up and down for the auto, X for blue, B for red) never runs in it;")
                .append(" its INIT rows below are\nthe only INIT controls (KINETIC-PLAN.md 0.6).\n");
        for (OpMode o : OpMode.values()) {
            sb.append("\n## ").append(o.driverStationName).append("\n");
            for (Phase ph : Phase.values()) {
                List<Row> rs = rows(o, ph);
                if (rs.isEmpty()) {
                    continue;
                }
                sb.append("\n### ").append(ph == Phase.INIT ? "INIT" : "After PLAY").append("\n\n");
                sb.append("| Control | Pad | Kind | Modes | Label | What it does | StarterBot job |\n");
                sb.append("|---|---|---|---|---|---|---|\n");
                for (Row r : rs) {
                    sb.append("| ").append(r.control.shortName)
                            .append(" | ").append(r.pad.text)
                            .append(" | ").append(r.kind.text)
                            .append(" | ").append(o == OpMode.QB_AUTO || ph == Phase.INIT ? "" : modeText(r.modes))
                            .append(" | ").append(r.label)
                            .append(" | ").append(r.booklet)
                            .append(" | ").append(r.starterBot.isEmpty() ? "(free)" : r.starterBot)
                            .append(r.reason.isEmpty() ? "" : "; changed: " + r.reason)
                            .append(" |\n");
                }
            }
        }
        return sb.toString();
    }

    /**
     * The golden label sheet: every {@link #labels} line of every OpMode and mode, one per line
     * ({@code test/resources/controls/golden-sheet.txt}).
     */
    public static String goldenSheet() {
        StringBuilder sb = new StringBuilder();
        for (OpMode o : OpMode.values()) {
            for (TeleOpMode m : TeleOpMode.values()) {
                if (o != OpMode.QB_TELEOP && m != TeleOpMode.MANUAL) {
                    continue; // the MANUAL TeleOp runs MANUAL only; AUTO has one INIT sheet
                }
                for (Label l : labels(o, m)) {
                    sb.append(o.driverStationName).append(" | ").append(o == OpMode.QB_AUTO ? "-" : m.name())
                            .append(" | ").append(l).append('\n');
                }
            }
        }
        return sb.toString();
    }

    // ------------------------------------------------------------------------------------------------ the reader

    /**
     * The only gamepad reader (PORT-MAP.md 6.1). Each loop {@link #update} reads both pads once; the getters answer for
     * a {@link Job} by its row in the current OpMode, phase, and mode (a job with no row there is never down). A button
     * held when the OpMode starts needs a release first ({@link EdgeButton}). Triggers count as pressed past
     * {@code Driving.TRIGGER_THRESHOLD} (the step-3 tuning view). A disconnected pad reads as released and centered.
     * Allocation-free after construction.
     */
    public static final class Reader {
        private static final Control[] CONTROLS = Control.values();
        private static final Job[] JOBS = Job.values();
        private static final Phase[] PHASES = Phase.values();
        private static final TeleOpMode[] MODES = TeleOpMode.values();

        private final OpMode opMode;
        private final TuningView view;
        private final int slotTrigger;
        /** [phase][mode][job] the row, or null. */
        private final Row[][][] table;
        private final EdgeButton[][] edges = new EdgeButton[2][CONTROLS.length];
        private final GamepadInputs last = new GamepadInputs();
        private Row[] active;
        private double tS;
        private double lastTS;

        public Reader(OpMode opMode, TuningView view) {
            this.opMode = opMode;
            this.view = view;
            this.slotTrigger = view == null ? -1 : view.slotOf("Driving.TRIGGER_THRESHOLD", 0);
            table = new Row[PHASES.length][MODES.length][JOBS.length];
            for (Row r : ROWS) {
                if (r.opMode != opMode) {
                    continue;
                }
                for (TeleOpMode m : MODES) {
                    if (r.in(m)) {
                        table[r.phase.ordinal()][m.ordinal()][r.job.ordinal()] = r;
                    }
                }
            }
            for (int p = 0; p < 2; p++) {
                for (int c = 0; c < CONTROLS.length; c++) {
                    edges[p][c] = new EdgeButton();
                }
            }
            active = table[Phase.INIT.ordinal()][TeleOpMode.AUTO_SCORE.ordinal()];
        }

        public OpMode opMode() {
            return opMode;
        }

        /** One loop: both pads, this phase and mode, the loop time. */
        public void update(GamepadInputs g, Phase phase, TeleOpMode mode, double nowS) {
            lastTS = tS;
            tS = nowS;
            active = table[phase.ordinal()][mode.ordinal()];
            double thr = slotTrigger >= 0 ? view.getDouble(slotTrigger) : 0.3;
            for (int p = 0; p < 2; p++) {
                boolean on = g.connected[p];
                last.connected[p] = on;
                last.leftX[p] = on ? finite(g.leftX[p]) : 0.0;
                last.leftY[p] = on ? finite(g.leftY[p]) : 0.0;
                last.rightX[p] = on ? finite(g.rightX[p]) : 0.0;
                last.rightY[p] = on ? finite(g.rightY[p]) : 0.0;
                last.leftTrigger[p] = on ? finite(g.leftTrigger[p]) : 0.0;
                last.rightTrigger[p] = on ? finite(g.rightTrigger[p]) : 0.0;
                last.buttons[p] = on ? g.buttons[p] : 0;
                for (int c = 0; c < CONTROLS.length; c++) {
                    Control ctl = CONTROLS[c];
                    boolean down;
                    if (ctl == Control.LEFT_TRIGGER) {
                        down = last.leftTrigger[p] > thr;
                    } else if (ctl == Control.RIGHT_TRIGGER) {
                        down = last.rightTrigger[p] > thr;
                    } else if (ctl.isStick()) {
                        down = false;
                    } else {
                        down = (last.buttons[p] & ctl.bit) != 0;
                    }
                    edges[p][c].update(down, nowS);
                }
            }
        }

        private static double finite(double v) {
            return Double.isNaN(v) || Double.isInfinite(v) ? 0.0 : Math.max(-1.0, Math.min(1.0, v));
        }

        /** The row for {@code j} now, or null. */
        public Row row(Job j) {
            return active[j.ordinal()];
        }

        /** True while the job's control is held (any pad its row allows). */
        public boolean down(Job j) {
            Row r = active[j.ordinal()];
            if (r == null || r.control.isStick()) {
                return false;
            }
            int c = r.control.ordinal();
            return (r.pad.covers(0) && edges[0][c].down()) || (r.pad.covers(1) && edges[1][c].down());
        }

        /** True on the loop the job's control went down (a press edge; either pad its row allows). */
        public boolean pressed(Job j) {
            Row r = active[j.ordinal()];
            if (r == null || r.control.isStick()) {
                return false;
            }
            int c = r.control.ordinal();
            return (r.pad.covers(0) && edges[0][c].pressed()) || (r.pad.covers(1) && edges[1][c].pressed());
        }

        /** Seconds the job's control has been held (the longest of the pads its row allows; 0 when up). */
        public double heldS(Job j) {
            Row r = active[j.ordinal()];
            if (r == null || r.control.isStick()) {
                return 0.0;
            }
            int c = r.control.ordinal();
            double h = 0.0;
            if (r.pad.covers(0)) {
                h = Math.max(h, edges[0][c].heldFor(tS));
            }
            if (r.pad.covers(1)) {
                h = Math.max(h, edges[1][c].heldFor(tS));
            }
            return h;
        }

        /**
         * True on the one loop a timed hold ({@link Kind#HOLD_1S}, {@link Kind#HOLD_HALF_S}) reaches its time; a press
         * row fires on its press edge; a plain hold fires on its press edge too.
         */
        public boolean fired(Job j) {
            Row r = active[j.ordinal()];
            return r != null && fired(j, r.kind.holdS());
        }

        /**
         * As {@link #fired(Job)} with the hold time {@code needS} (a tunable such as {@code TeleOp.MODE_HOLD_S}) in place
         * of the row's documented time; 0 or less fires on the press edge.
         */
        public boolean fired(Job j, double needS) {
            Row r = active[j.ordinal()];
            if (r == null || r.control.isStick()) {
                return false;
            }
            double need = Double.isNaN(needS) ? r.kind.holdS() : needS;
            if (need <= 0.0) {
                return pressed(j);
            }
            int c = r.control.ordinal();
            boolean f = false;
            for (int p = 0; p < 2; p++) {
                if (!r.pad.covers(p) || !edges[p][c].down()) {
                    continue;
                }
                double now = edges[p][c].heldFor(tS);
                double before = edges[p][c].heldFor(lastTS);
                f |= now >= need && (before < need || edges[p][c].pressed());
            }
            return f;
        }

        /** Gamepad {@code pad} (0 or 1) is connected. */
        public boolean connected(int pad) {
            return last.connected[pad];
        }

        /** Drive stick forward (+1 = up), robot or field frame as the mixer decides; 0 without a DRIVE row. */
        public double driveForward() {
            return row(Job.DRIVE) == null ? 0.0 : -last.leftY[0];
        }

        /** Drive stick left (+1 = left). */
        public double driveLeft() {
            return row(Job.DRIVE) == null ? 0.0 : -last.leftX[0];
        }

        /** Turn stick, counter-clockwise positive (+1 = full left). */
        public double turnCcw() {
            return row(Job.TURN) == null ? 0.0 : -last.rightX[0];
        }

        /** Any button or trigger of pad {@code pad} other than {@code except} is down (the tuning stop rule). */
        public boolean anyDown(int pad, Control except) {
            for (int c = 0; c < CONTROLS.length; c++) {
                if (CONTROLS[c] != except && !CONTROLS[c].isStick() && edges[pad][c].down()) {
                    return true;
                }
            }
            return false;
        }

        /** The raw down state of one control on one pad (tests and the INIT screen). */
        public boolean controlDown(int pad, Control c) {
            return edges[pad][c.ordinal()].down();
        }
    }

}
