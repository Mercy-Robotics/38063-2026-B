package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.core.EdgeButton;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;

import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;

/**
 * The one controls table: a {@link Row} per control, with its pad, kind, job, label, and help text. The {@link Reader},
 * the Kinetic labels, and {@code docs/CONTROLS.md} all come from it. After a change, rerun the tests with
 * {@code -Pqb.writeControls=true} and review the diff.
 * Rules: every action after PLAY is a hold, except Menu, the target picker, the MANUAL presets, the gamepad 2
 * hints, and the practice marks. Mode changes are 1 s holds. A, B, and Menu are never used in INIT. Intake and indexer jobs are on gamepad 1
 * only.
 */
public final class Bindings {
    private static final double TRIGGER_THRESHOLD = 0.3;

    private Bindings() {
    }

    public static final double LONG_HOLD_S = 1.0;
    public static final double HEADING_HOLD_S = 0.5;

    public enum OpMode {
        QB_TELEOP("QB TeleOp"),
        QB_MANUAL_TELEOP("QB Manual TeleOp"),
        QB_AUTO("QB Auto"),
        QB_SHOT_PRACTICE("QB Shot Practice");

        public final String driverStationName;

        OpMode(String driverStationName) {
            this.driverStationName = driverStationName;
        }
    }

    public enum Phase { INIT, PLAY }

    public enum Pad {
        ONE("1"),
        TWO("2"),
        EITHER("either");

        public final String text;

        Pad(String text) {
            this.text = text;
        }

        public boolean covers(int pad) {
            return this == EITHER || (pad == 0 ? this == ONE : this == TWO);
        }
    }

    public enum Kind {
        HOLD("hold", "hold"),
        PRESS("press", "press"),
        HOLD_1S("hold 1 s", "hold"),
        HOLD_HALF_S("hold 0.5 s", "hold"),
        AXIS("axis", "axis");

        public final String text;
        public final String kinetic;

        Kind(String text, String kinetic) {
            this.text = text;
            this.kinetic = kinetic;
        }

        public double holdS() {
            return this == HOLD_1S ? LONG_HOLD_S : this == HOLD_HALF_S ? HEADING_HOLD_S : 0.0;
        }
    }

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
        /** The SDK field name. */
        public final String kineticId;
        public final int bit;

        Control(String shortName, String kineticId, int bit) {
            this.shortName = shortName;
            this.kineticId = kineticId;
            this.bit = bit;
        }

        public boolean isStick() {
            return this == LEFT_STICK || this == RIGHT_STICK_X;
        }
    }

    public enum Job {
        DRIVE, TURN, SLOW, COLLECT, INDEXER_BACK, FLYWHEEL_BACK, ROLLER_BACK, GENTLE_REVERSE, DRIVE_FRAME,
        HEADING_RESET, CANCEL_FORCED_PARK,
        SCORE_ASSIST, FIRE, ELEMENT_ASSIST, HAND_SHOT, PARK, HOLD_FIRE, TO_MANUAL, PICK_PREVIOUS, PICK_NEXT,
        FIRE_PRESET, SHOVEL_BY_HAND, PRESET_FARTHER, PRESET_NEARER, PRESET_RESET, LIFT_UP, BACK_FROM_MANUAL,
        ALLIANCE_RED, ALLIANCE_BLUE, START_POSE_NEXT, MODE_AUTO_SCORE, MODE_AIM_ASSIST, MODE_MANUAL, COUNT_UP,
        COUNT_DOWN, INIT_CONFIRM, FLOWER_CHECK,
        SET_PREVIOUS, SET_NEXT, ROUTE_PREVIOUS, ROUTE_NEXT, OPTIONS_PAGE, CHECKER_LINES, PLACED_OVERRIDE,
        MODE_AUTONOMOUS, HINT_PARTNER_FACE, HINT_DEFENDER,
        MARK_SHORT, MARK_GOOD, MARK_LONG, MARK_TOP_EDGE, MARK_SKIP
    }

    public static final class Row {
        public final OpMode opMode;
        public final Phase phase;
        /** A bit mask over {@link TeleOpMode}; INIT rows work in every mode. */
        public final int modes;
        public final Control control;
        public final Pad pad;
        public final Kind kind;
        public final Job job;
        public final String label;
        public final String booklet;

        Row(OpMode opMode, Phase phase, int modes, Control control, Pad pad, Kind kind, Job job, String label,
            String booklet) {
            this.opMode = opMode;
            this.phase = phase;
            this.modes = modes;
            this.control = control;
            this.pad = pad;
            this.kind = kind;
            this.job = job;
            this.label = label;
            this.booklet = booklet;
        }

        public boolean in(TeleOpMode m) {
            return (modes & bit(m)) != 0;
        }

        @Override
        public String toString() {
            return opMode.driverStationName + " " + phase + " " + modeText(modes) + " " + control.shortName + " (pad "
                    + pad.text + ", " + kind.text + "): " + job;
        }
    }

    /** One Kinetic controls label; gamepad is 1 or 2. */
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

    public static int bit(TeleOpMode m) {
        return 1 << m.ordinal();
    }

    private static final int AS = bit(TeleOpMode.AUTO_SCORE);
    private static final int AA = bit(TeleOpMode.AIM_ASSIST);
    private static final int MN = bit(TeleOpMode.MANUAL);
    private static final int AU = bit(TeleOpMode.AUTONOMOUS);
    private static final int ALL = AS | AA | MN | AU;
    /** The modes where the robot aims. */
    private static final int AUTO_MODES = AS | AA | AU;
    /** RT drives to the score spot, and the robot fires on its own. */
    private static final int SCORE_MODES = AS | AU;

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

    private static final List<Row> ROWS;

    static {
        List<Row> t = new ArrayList<>();
        teleOp(t, OpMode.QB_TELEOP);
        teleOp(t, OpMode.QB_MANUAL_TELEOP);
        auto(t);
        practice(t);
        ROWS = Collections.unmodifiableList(t);
    }

    private static void add(List<Row> t, OpMode o, Phase ph, int modes, Control c, Pad p, Kind k, Job j, String label,
                            String booklet) {
        t.add(new Row(o, ph, modes, c, p, k, j, label, booklet));
    }

    /** The Manual TeleOp has only the MANUAL rows. */
    private static void teleOp(List<Row> t, OpMode o) {
        boolean full = o == OpMode.QB_TELEOP;
        int all = full ? ALL : MN;
        Phase p = Phase.PLAY;
        add(t, o, p, all, Control.LEFT_STICK, Pad.ONE, Kind.AXIS, Job.DRIVE, "Drive",
                "Drive, field-centric by default. A hard push (over 0.6 for 0.15 s) takes over from any assist"
                        + " except the forced park; you then drive robot-centric until you let go of the assist button.");
        add(t, o, p, all, Control.RIGHT_STICK_X, Pad.ONE, Kind.AXIS, Job.TURN, "Turn",
                "Turn (right = clockwise). The turret keeps aiming while the robot turns.");
        if (full) {
            add(t, o, p, SCORE_MODES, Control.RIGHT_TRIGGER, Pad.ONE, Kind.HOLD, Job.SCORE_ASSIST, "Score spot",
                    "Score assist: drive to the best score spot; the robot keeps firing on its own. Let go: you"
                            + " drive.");
            add(t, o, p, AA, Control.RIGHT_TRIGGER, Pad.ONE, Kind.HOLD, Job.FIRE, "Fire",
                    "Fire one ball per passing gate check while held.");
        }
        add(t, o, p, MN, Control.RIGHT_TRIGGER, Pad.ONE, Kind.HOLD, Job.FIRE_PRESET, "Fire preset",
                "Fire the preset: wheel and hood from the preset, turret at 0 deg (out the back); feeds when at"
                        + " speed and the robot is still.");
        if (full) {
            add(t, o, p, AUTO_MODES, Control.LEFT_TRIGGER, Pad.ONE, Kind.HOLD, Job.ELEMENT_ASSIST, "FLOWER pull",
                    "Element assist: the FLOWER pull at the nearest FLOWER. Empty robot, lift down. Let go: the"
                            + " shovel holds, then backs off.");
        }
        add(t, o, p, MN, Control.LEFT_TRIGGER, Pad.ONE, Kind.HOLD, Job.SHOVEL_BY_HAND, "Shovel",
                "Shovel by hand at a FLOWER only (never a floor scoop): hold = deploy and insert; still 0.3 s ="
                        + " drain; let go = retract and stow. Empty robot only.");
        add(t, o, p, all, Control.LEFT_BUMPER, Pad.ONE, Kind.HOLD, Job.SLOW, "Slow drive",
                "Slow drive (40%).");
        add(t, o, p, all, Control.RIGHT_BUMPER, Pad.ONE, Kind.HOLD, Job.COLLECT, "Collect",
                "COLLECT: intake and index; stops at 4 held (G407); opponent NECTAR is rejected at the mouth (G408).");
        if (full) {
            add(t, o, p, AUTO_MODES, Control.DPAD_UP, Pad.EITHER, Kind.HOLD, Job.HAND_SHOT, "Hand shot",
                    "Hand shot: turret to 0 deg, preset wheel and hood; feeds while held when at speed and still."
                            + " Still needs a recent fix.");
            add(t, o, p, AUTO_MODES, Control.DPAD_DOWN, Pad.ONE, Kind.HOLD, Job.PARK, "Park",
                    "Park assist: lift down and shovel stowed first, then drive into the own LOADING ZONE. Needs"
                            + " Position: KNOWN.");
            add(t, o, p, AUTO_MODES, Control.DPAD_LEFT, Pad.ONE, Kind.HOLD, Job.HOLD_FIRE, "Hold fire",
                    "HOLD FIRE: no shot while held (vetoes auto-fire and RT).");
        }
        add(t, o, p, MN, Control.DPAD_UP, Pad.EITHER, Kind.PRESS, Job.PRESET_FARTHER, "Preset far",
                "Preset one step farther.");
        add(t, o, p, MN, Control.DPAD_DOWN, Pad.EITHER, Kind.PRESS, Job.PRESET_NEARER, "Preset near",
                "Preset one step nearer.");
        add(t, o, p, MN, Control.DPAD_LEFT, Pad.EITHER, Kind.PRESS, Job.PRESET_RESET, "Preset 39in",
                "Preset back to 39 in, robot center to the CELL aim point.");
        add(t, o, p, MN, Control.DPAD_RIGHT, Pad.ONE, Kind.HOLD, Job.LIFT_UP, "Lift up",
                "Lift up while held (only under 0.3 m/s); let go = down.");
        if (full) {
            add(t, o, p, AUTO_MODES, Control.RIGHT_STICK_BUTTON, Pad.ONE, Kind.HOLD_1S, Job.TO_MANUAL, "To MANUAL",
                    "Hold 1 s: switch to MANUAL (one long rumble).");
            add(t, o, p, MN, Control.RIGHT_STICK_BUTTON, Pad.ONE, Kind.HOLD_1S, Job.BACK_FROM_MANUAL, "Back to mode",
                    "Hold 1 s: back to the mode picked in INIT.");
        }
        add(t, o, p, all, Control.Y, Pad.ONE, Kind.HOLD, Job.INDEXER_BACK, "Indexer back",
                "Indexer backward (jam); beats shooting and holds fire.");
        add(t, o, p, all, Control.B, Pad.EITHER, Kind.HOLD, Job.FLYWHEEL_BACK, "Wheel back",
                "Flywheel backward (jam, both rollers through the belt); brakes on release; holds fire.");
        add(t, o, p, all, Control.A, Pad.ONE, Kind.HOLD, Job.ROLLER_BACK, "Roller back",
                "Intake roller backward (a ball out of the mouth); a GATE shovel goes to STOW first.");
        add(t, o, p, all, Control.X, Pad.ONE, Kind.HOLD, Job.GENTLE_REVERSE, "Gentle rev",
                "Gentle reverse: roller and vectoring wheels backward at 0.3 (pushes a pocket ball out).");
        add(t, o, p, all, Control.MENU, Pad.ONE, Kind.PRESS, Job.DRIVE_FRAME, "Field/robot",
                "Press: field-centric or robot-centric (1 buzz = field, 2 blips = robot).");
        add(t, o, p, all, Control.VIEW, Pad.ONE, Kind.HOLD_HALF_S, Job.HEADING_RESET, "Set heading",
                "Hold 0.5 s with the front away from you: set the field heading. Only when no assist runs.");
        add(t, o, p, all, Control.VIEW, Pad.TWO, Kind.HOLD_1S, Job.CANCEL_FORCED_PARK, "Cancel park",
                "Hold 1 s after 1:00: cancel the forced park for this match; the PARK NOW cue still fires.");
        if (full) {
            add(t, o, p, AUTO_MODES, Control.LEFT_BUMPER, Pad.TWO, Kind.PRESS, Job.PICK_PREVIOUS, "Pick prev",
                    "Target picker: previous target (shown on line 5); RT, LT, or D-pad down runs it.");
            add(t, o, p, AUTO_MODES, Control.RIGHT_BUMPER, Pad.TWO, Kind.PRESS, Job.PICK_NEXT, "Pick next",
                    "Target picker: next target; clears after 10 s unused or when its action ends.");
            add(t, o, p, AU, Control.DPAD_RIGHT, Pad.TWO, Kind.PRESS, Job.HINT_PARTNER_FACE, "Partner face",
                    "AUTONOMOUS hint: the partner is shooting at our up CELL's face; the robot scores from the other"
                            + " spots for a while.");
            add(t, o, p, AU, Control.DPAD_DOWN, Pad.TWO, Kind.PRESS, Job.HINT_DEFENDER, "Defender",
                    "AUTONOMOUS hint: a defender is on us; the robot treats the nearest opponent as a hard keep-out"
                            + " for a while.");
        }
        Phase i = Phase.INIT;
        add(t, o, i, ALL, Control.DPAD_LEFT, Pad.ONE, Kind.PRESS, Job.ALLIANCE_RED, "RED",
                "Alliance RED (the gamepad light shows it).");
        add(t, o, i, ALL, Control.DPAD_RIGHT, Pad.ONE, Kind.PRESS, Job.ALLIANCE_BLUE, "BLUE",
                "Alliance BLUE (the gamepad light shows it).");
        add(t, o, i, ALL, Control.RIGHT_TRIGGER, Pad.ONE, Kind.PRESS, Job.START_POSE_NEXT, "Start pose",
                "Next start pose: NONE, START PLACE.");
        if (full) {
            add(t, o, i, ALL, Control.Y, Pad.ONE, Kind.HOLD_1S, Job.MODE_AUTO_SCORE, "AUTO_SCORE",
                    "Hold 1 s: mode AUTO_SCORE (default; 1 blip).");
            add(t, o, i, ALL, Control.X, Pad.ONE, Kind.HOLD_1S, Job.MODE_AIM_ASSIST, "AIM_ASSIST",
                    "Hold 1 s: mode AIM_ASSIST (2 blips).");
            add(t, o, i, ALL, Control.LEFT_BUMPER, Pad.ONE, Kind.HOLD_1S, Job.MODE_MANUAL, "MANUAL",
                    "Hold 1 s: mode MANUAL (1 long rumble).");
            add(t, o, i, ALL, Control.RIGHT_BUMPER, Pad.ONE, Kind.HOLD_1S, Job.MODE_AUTONOMOUS, "AUTONOMOUS",
                    "Hold 1 s: mode AUTONOMOUS (only when Autonomy.ENABLED): the robot drives, collects, scores, and"
                            + " parks; a hard stick push takes over, sticks idle hands it back.");
        }
        add(t, o, i, ALL, Control.DPAD_UP, Pad.ONE, Kind.PRESS, Job.COUNT_UP, "Balls +1",
                "Ball count +1 (only when no fresh AUTO hand-off).");
        add(t, o, i, ALL, Control.DPAD_DOWN, Pad.ONE, Kind.PRESS, Job.COUNT_DOWN, "Balls -1",
                "Ball count -1 (only when no fresh AUTO hand-off).");
        add(t, o, i, ALL, Control.RIGHT_STICK_BUTTON, Pad.ONE, Kind.HOLD_1S, Job.INIT_CONFIRM, "Zero confirm",
                "Hold 1 s, hands off, turret on its ZERO stop: store the turret zero and arm the gyro zero (taken on"
                        + " the first still second).");
        flowerCheck(t, o);
    }

    /** AIM_ASSIST without its drives, and the D-pad marks each shot. */
    private static void practice(List<Row> t) {
        OpMode o = OpMode.QB_SHOT_PRACTICE;
        Set<Job> kept = EnumSet.of(Job.DRIVE, Job.TURN, Job.SLOW, Job.COLLECT, Job.FIRE, Job.INDEXER_BACK,
                Job.FLYWHEEL_BACK, Job.ROLLER_BACK, Job.GENTLE_REVERSE, Job.DRIVE_FRAME, Job.HEADING_RESET,
                Job.ALLIANCE_RED, Job.ALLIANCE_BLUE, Job.START_POSE_NEXT, Job.COUNT_UP, Job.COUNT_DOWN,
                Job.INIT_CONFIRM);
        for (Row r : new ArrayList<>(t)) {
            if (r.opMode == OpMode.QB_TELEOP && r.in(TeleOpMode.AIM_ASSIST) && kept.contains(r.job)) {
                add(t, o, r.phase, AA, r.control, r.pad, r.kind, r.job, r.label, r.booklet);
            }
        }
        Phase p = Phase.PLAY;
        add(t, o, p, AA, Control.DPAD_DOWN, Pad.EITHER, Kind.PRESS, Job.MARK_SHORT, "Short",
                "The ball fell short or hit below the opening.");
        add(t, o, p, AA, Control.DPAD_RIGHT, Pad.EITHER, Kind.PRESS, Job.MARK_GOOD, "Good",
                "The ball went in, also when it popped back out.");
        add(t, o, p, AA, Control.DPAD_UP, Pad.EITHER, Kind.PRESS, Job.MARK_LONG, "Long",
                "The ball flew over the CELL.");
        add(t, o, p, AA, Control.DPAD_LEFT, Pad.EITHER, Kind.PRESS, Job.MARK_TOP_EDGE, "Top edge",
                "The ball hit the top edge and dropped in front. It is too fast, not short.");
        add(t, o, p, AA, Control.LEFT_TRIGGER, Pad.EITHER, Kind.PRESS, Job.MARK_SKIP, "Skip",
                "No mark: it missed to the side, hit another ball, or nobody saw it.");
    }

    private static void flowerCheck(List<Row> t, OpMode o) {
        add(t, o, Phase.INIT, ALL, Control.LEFT_TRIGGER, Pad.ONE, Kind.HOLD_1S, Job.FLOWER_CHECK, "FLOWER check",
                "Hold 1 s: camera FLOWER check on or off (shown in INIT): off if any FLOWER pipe is yellow. Kept until"
                        + " the app restarts.");
    }

    private static void auto(List<Row> t) {
        OpMode o = OpMode.QB_AUTO;
        Phase i = Phase.INIT;
        add(t, o, i, ALL, Control.LEFT_BUMPER, Pad.ONE, Kind.PRESS, Job.SET_PREVIOUS, "Set prev",
                "Previous set: ADAPTIVE (Mode 1), SELF TIP, PARTNER TIP, NO TIP.");
        add(t, o, i, ALL, Control.RIGHT_BUMPER, Pad.ONE, Kind.PRESS, Job.SET_NEXT, "Set next",
                "Next set.");
        add(t, o, i, ALL, Control.DPAD_UP, Pad.ONE, Kind.PRESS, Job.ROUTE_PREVIOUS, "Route prev",
                "Previous route in the set (ADAPTIVE: previous start spot).");
        add(t, o, i, ALL, Control.DPAD_DOWN, Pad.ONE, Kind.PRESS, Job.ROUTE_NEXT, "Route next",
                "Next route in the set (ADAPTIVE: next start spot).");
        add(t, o, i, ALL, Control.DPAD_LEFT, Pad.ONE, Kind.PRESS, Job.ALLIANCE_RED, "RED",
                "Alliance RED.");
        add(t, o, i, ALL, Control.DPAD_RIGHT, Pad.ONE, Kind.PRESS, Job.ALLIANCE_BLUE, "BLUE",
                "Alliance BLUE.");
        add(t, o, i, ALL, Control.Y, Pad.ONE, Kind.PRESS, Job.OPTIONS_PAGE, "Options",
                "Options page on or off (partner preset, task switches, PARK or HIDE end).");
        add(t, o, i, ALL, Control.RIGHT_STICK_BUTTON, Pad.ONE, Kind.HOLD_1S, Job.INIT_CONFIRM, "Zero confirm",
                "Hold 1 s on the ZERO stop: store the turret zero; arms the gyro zero on the first still second.");
        add(t, o, i, ALL, Control.X, Pad.ONE, Kind.HOLD_1S, Job.CHECKER_LINES, "Route check",
                "Hold 1 s: show the route's checker lines (WARN and ERROR).");
        add(t, o, i, ALL, Control.LEFT_STICK_BUTTON, Pad.ONE, Kind.HOLD_1S, Job.PLACED_OVERRIDE, "Override",
                "Hold 1 s: arm despite a failed PLACED check (logged with the offset).");
        flowerCheck(t, o);
    }

    public static List<Row> rows() {
        return ROWS;
    }

    public static List<Row> rows(OpMode o, Phase ph) {
        List<Row> out = new ArrayList<>();
        for (Row r : ROWS) {
            if (r.opMode == o && r.phase == ph) {
                out.add(r);
            }
        }
        return out;
    }

    /** The row for a job, or null. */
    public static Row rowFor(OpMode o, Phase ph, TeleOpMode m, Job job) {
        for (Row r : ROWS) {
            if (r.opMode == o && r.phase == ph && r.in(m) && r.job == job) {
                return r;
            }
        }
        return null;
    }

    /**
     * INIT labels first; a row for either pad gives one label per gamepad. Allocates: call at INIT and on a mode
     * change.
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

    /**
     * The only gamepad reader; allocation-free after construction. A job with no row in the current phase and mode is
     * never down. A button held when the OpMode starts needs a release first. A disconnected pad reads as released and
     * centered.
     */
    public static final class Reader {
        private static final Control[] CONTROLS = Control.values();
        private static final Job[] JOBS = Job.values();
        private static final Phase[] PHASES = Phase.values();
        private static final TeleOpMode[] MODES = TeleOpMode.values();

        /** [phase][mode][job]; null = no row. */
        private final Row[][][] table;
        private final EdgeButton[][] edges = new EdgeButton[2][CONTROLS.length];
        private final GamepadInputs last = new GamepadInputs();
        private Row[] active;
        private double tS;
        private double lastTS;

        public Reader(OpMode opMode) {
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

        public void update(GamepadInputs g, Phase phase, TeleOpMode mode, double nowS) {
            lastTS = tS;
            tS = nowS;
            active = table[phase.ordinal()][mode.ordinal()];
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
                        down = last.leftTrigger[p] > TRIGGER_THRESHOLD;
                    } else if (ctl == Control.RIGHT_TRIGGER) {
                        down = last.rightTrigger[p] > TRIGGER_THRESHOLD;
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
            return Double.isFinite(v) ? Math.max(-1.0, Math.min(1.0, v)) : 0.0;
        }

        public Row row(Job j) {
            return active[j.ordinal()];
        }

        /** The job's control is held. */
        public boolean down(Job j) {
            Row r = active[j.ordinal()];
            if (r == null || r.control.isStick()) {
                return false;
            }
            int c = r.control.ordinal();
            return (r.pad.covers(0) && edges[0][c].down()) || (r.pad.covers(1) && edges[1][c].down());
        }

        /** The one loop where the job's control went down. */
        public boolean pressed(Job j) {
            Row r = active[j.ordinal()];
            if (r == null || r.control.isStick()) {
                return false;
            }
            int c = r.control.ordinal();
            return (r.pad.covers(0) && edges[0][c].pressed()) || (r.pad.covers(1) && edges[1][c].pressed());
        }

        /** The longest hold of the pads its row allows (s); 0 when up. */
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

        /** The one loop where a timed hold reaches its time; other rows fire on the press edge. */
        public boolean fired(Job j) {
            Row r = active[j.ordinal()];
            if (r == null || r.control.isStick()) {
                return false;
            }
            double need = r.kind.holdS();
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

        public boolean connected(int pad) {
            return last.connected[pad];
        }

        /** +1 = up */
        public double driveForward() {
            return row(Job.DRIVE) == null ? 0.0 : -last.leftY[0];
        }

        /** +1 = left */
        public double driveLeft() {
            return row(Job.DRIVE) == null ? 0.0 : -last.leftX[0];
        }

        /** +1 = full left */
        public double turnCcw() {
            return row(Job.TURN) == null ? 0.0 : -last.rightX[0];
        }

        /** Any other button or trigger on the pad is down. */
        public boolean anyDown(int pad, Control except) {
            for (int c = 0; c < CONTROLS.length; c++) {
                if (CONTROLS[c] != except && !CONTROLS[c].isStick() && edges[pad][c].down()) {
                    return true;
                }
            }
            return false;
        }
    }
}
