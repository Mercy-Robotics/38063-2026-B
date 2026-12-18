package org.firstinspires.ftc.teamcode.logging;

/**
 * The viewer contract agreed with Kinetic (request G47, 2026-12-15): the entry names, types, and metadata that Kinetic's
 * 3D page and AdvantageScope both read from one WPILOG. One root, {@code AScope/}; WPILib structs; meters and radians in
 * the FTC field-center frame ({@link AScopeFrame}, the one place the frame conversion lives).
 * <pre>
 * AScope/Field/Robot                    struct:Pose2d          estimated pose (a ghost when Truth exists)
 * AScope/Field/Truth                    struct:Pose2d          true pose (the solid robot; sim logs only)
 * AScope/Field/Pieces/pollen            struct:Pose3d[]        every POLLEN
 * AScope/Field/Pieces/nectar/Red, Blue  struct:Pose3d[]        every red and every blue NECTAR
 * AScope/Field/Elements/hiveRed, Blue   double                 the HIVE's angle about its pivot axis, rad
 * AScope/Field/Shots/TrueArc            struct:Translation3d[] the last ball's true flight
 * AScope/Field/Shots/Predicted          struct:Translation3d[] the shot solver's predicted arc while a ball is held
 * AScope/Match/Phase                    string                 auto, transition, teleop, endgame, ended
 * /DriverStation/Enabled                boolean                AdvantageScope's timeline: true in auto, teleop, endgame
 * /DriverStation/Autonomous             boolean                AdvantageScope's timeline: true in auto
 * </pre>
 * The two {@code /DriverStation/*} booleans are AdvantageScope's own names (leading slash): it shades the timeline green
 * where both are true (auto) and blue where only {@code Enabled} is (teleop). They follow {@link #PHASE} exactly
 * ({@link #enabled}, {@link #autonomous}), so the bands and the phase string always agree.
 * The HIVE angle: right-hand rule about the axis pointing from the red HIVE's pivot toward the blue HIVE's pivot (+x in
 * the Pedro frame, +Y in the FTC center frame); 0 = level; the stops are +/- {@code hive.halfSwing} (30 deg =
 * 0.5236 rad). A negative angle raises the audience-side CELL. At match start the red HIVE is at -0.5236 (its audience
 * CELL up) and the blue HIVE at +0.5236 (its rear, scoring, CELL up).
 * <p>
 * Every contract entry carries JSON metadata with its role (and {@code "frame":"ftc"} on every spatial entry); the
 * {@code /DriverStation/*} booleans carry none, as WPILib's own. Later: {@code AScope/Field/Robot/Components}
 * ({@code Pose3d[]}, robot-relative) for the moving parts (MV-2).
 * <p>
 * Main code since the hub writer (docs/SIM-VIEW.md 6): the robot's input log ({@link AScopeView}) and the sim's view
 * recorder share these names. The robot writes only {@link #ROBOT}, {@link #PREDICTED_ARC}, {@link #PHASE}, and the two
 * booleans; pieces and HIVEs are unknown on the robot, so their entries are absent (Kinetic keeps its staged pieces and
 * the start tilt). Both writers are adapters until Kinetic's {@code KineticView} API (1.10.0) writes these entries.
 */
public final class AScopeContract {
    private AScopeContract() {
    }

    public static final String ROOT = "AScope/";
    public static final String ROBOT = "AScope/Field/Robot";
    public static final String TRUTH = "AScope/Field/Truth";
    public static final String PIECES = "AScope/Field/Pieces/";
    public static final String HIVE_RED = "AScope/Field/Elements/hiveRed";
    public static final String HIVE_BLUE = "AScope/Field/Elements/hiveBlue";
    public static final String SHOTS = "AScope/Field/Shots/";
    public static final String TRUE_ARC = SHOTS + "TrueArc";
    public static final String PREDICTED_ARC = SHOTS + "Predicted";
    public static final String PHASE = "AScope/Match/Phase";
    /** Robot-relative moving parts (MV-2, not written yet; robot-CAD joint poses stay local until R1). */
    public static final String COMPONENTS = ROBOT + "/Components";

    /** The piece entries, in the sim's {@code PieceLayout.KIND_NAMES} order (POLLEN, red NECTAR, blue NECTAR). */
    public static final String[] PIECE_NAMES = {PIECES + "pollen", PIECES + "nectar/Red", PIECES + "nectar/Blue"};
    /** The HIVE entries by {@code Hives.RED}, {@code Hives.BLUE}. */
    public static final String[] HIVE_NAMES = {HIVE_RED, HIVE_BLUE};

    // ------------------------------------------------------------------------------------------------ metadata

    public static final String FRAME = "ftc";
    public static final String META_TRUTH = meta("truthPose", null, null, null);
    public static final String META_ROBOT = meta("estimatedPose", null, null, null);
    public static final String[] META_PIECES = {meta("gamePieces", "element", "pollen", null),
            meta("gamePieces", "element", "nectar", "red"), meta("gamePieces", "element", "nectar", "blue")};
    public static final String[] META_HIVES = {meta("fieldComponent", "component", "hiveRed", null),
            meta("fieldComponent", "component", "hiveBlue", null)};
    public static final String META_SHOT = meta("shotPath", null, null, null);
    /** The phase entry's role (not spatial, so no frame); the contract lists no role for it, so this one is ours. */
    public static final String META_PHASE = "{\"role\":\"matchPhase\"}";

    /** AdvantageScope's enabled flag (leading slash, WPILib's Driver Station logging name). */
    public static final String DS_ENABLED = "/DriverStation/Enabled";
    /** AdvantageScope's autonomous flag (leading slash). */
    public static final String DS_AUTONOMOUS = "/DriverStation/Autonomous";
    /** The booleans' metadata: none, as WPILib writes them. */
    public static final String META_DS = "";

    /** {@code {"role":r[,"<key>":v][,"alliance":a],"frame":"ftc"}}. */
    static String meta(String role, String key, String value, String alliance) {
        StringBuilder sb = new StringBuilder("{\"role\":\"").append(role).append('"');
        if (key != null) {
            sb.append(",\"").append(key).append("\":\"").append(value).append('"');
        }
        if (alliance != null) {
            sb.append(",\"alliance\":\"").append(alliance).append('"');
        }
        return sb.append(",\"frame\":\"").append(FRAME).append("\"}").toString();
    }

    // ------------------------------------------------------------------------------------------------ phase

    public static final String AUTO = "auto";
    public static final String TRANSITION = "transition";
    public static final String TELEOP = "teleop";
    public static final String ENDGAME = "endgame";
    public static final String ENDED = "ended";

    /**
     * TELEOP seconds left at which {@link #ENDGAME} starts: the final 0:20 (BIOBUZZ, manual Table 9-1; Kinetic's pack
     * {@code final20}). The sim's {@code MatchTimeline.ENDGAME_LEFT_S} is the same number ({@code AScopeContractTest}
     * checks).
     */
    public static final double ENDGAME_LEFT_S = 20.0;

    /**
     * TELEOP seconds left at which FLOWER scoring opens (the 1:00 cue, manual 10.1 and G426, with all remaining
     * NECTAR). A moment, not a phase: written as one {@link #MARK_KIND} mark in {@code Kinetic/Marks}
     * ({@link #FLOWER_LABEL}, {@link #FLOWER_DATA}), never as a {@link #PHASE} value.
     */
    public static final double FLOWER_OPENS_LEFT_S = 60.0;

    /** The {@code Kinetic/Marks} kind of the match marks (as the sim's phase marks). */
    public static final String MARK_KIND = "practice";
    /** The FLOWER-opens mark's label. */
    public static final String FLOWER_LABEL = "FLOWER OPENS";
    /** The FLOWER-opens mark's data: no {@code "phase"} key, so phase readers skip it. */
    public static final String FLOWER_DATA = "{\"cue\":\"flowerOpens\",\"leftS\":60}";

    /**
     * True for the one loop where TELEOP crosses {@link #FLOWER_OPENS_LEFT_S}: {@code teleop} running, {@code leftS} at
     * or under it, and {@code prevLeftS} (the previous loop's, or above the mark before TELEOP) above it.
     */
    public static boolean flowerOpens(boolean teleop, double prevLeftS, double leftS) {
        return teleop && leftS <= FLOWER_OPENS_LEFT_S && prevLeftS > FLOWER_OPENS_LEFT_S;
    }

    /**
     * The phase string, or null before the match (INIT): {@link #ENDED} once ended, else {@link #ENDGAME} or
     * {@link #TELEOP} while TELEOP runs ({@code teleopLeftS} at or under {@link #ENDGAME_LEFT_S} is the endgame), else
     * {@link #TRANSITION}, else {@link #AUTO}.
     */
    public static String phase(boolean auto, boolean transition, boolean teleop, double teleopLeftS, boolean ended) {
        if (ended) {
            return ENDED;
        }
        if (teleop) {
            return teleopLeftS <= ENDGAME_LEFT_S ? ENDGAME : TELEOP;
        }
        if (transition) {
            return TRANSITION;
        }
        return auto ? AUTO : null;
    }

    /** {@link #DS_ENABLED} for a phase string from {@link #phase}: true in auto, teleop, and endgame. */
    public static boolean enabled(String phase) {
        return AUTO.equals(phase) || TELEOP.equals(phase) || ENDGAME.equals(phase);
    }

    /** {@link #DS_AUTONOMOUS} for a phase string from {@link #phase}: true in auto only. */
    public static boolean autonomous(String phase) {
        return AUTO.equals(phase);
    }
}
