package org.firstinspires.ftc.teamcode.logging;

/**
 * The entry names, types, and metadata that Kinetic's 3D page and AdvantageScope both read from one WPILOG. Meters and
 * radians in the FTC field-center frame ({@link AScopeFrame}); the hub log and the sim's view recorder share them.
 * <pre>
 * AScope/Field/Robot                    struct:Pose2d          estimated pose
 * AScope/Field/Truth                    struct:Pose2d          true pose (sim)
 * AScope/Field/Pieces/pollen            struct:Pose3d[]        every POLLEN (sim)
 * AScope/Field/Pieces/nectar/Red, Blue  struct:Pose3d[]        every NECTAR (sim)
 * AScope/Field/Elements/hiveRed, Blue   double                 HIVE angle, rad (sim)
 * AScope/Field/Shots/TrueArc            struct:Translation3d[] the last ball's true flight (sim)
 * AScope/Field/Shots/Predicted          struct:Translation3d[] the shot solver's arc while a ball is held
 * AScope/Field/Partner, Opponents       struct:Pose3d, []      the other robots' true poses (sim)
 * AScope/Field/Tracks/Robots            struct:Pose3d[]        the world model's robot tracks (belief)
 * AScope/Field/Tracks/Balls/&lt;kind&gt;      struct:Translation3d[] the world model's balls (belief)
 * AScope/Field/Path/Active              struct:Translation3d[] the active drive path
 * AScope/Field/Robot/Components         struct:Pose3d[]        robot-relative moving parts (with a rig installed)
 * AScope/Match/Phase                    string                 auto, transition, teleop, endgame, ended
 * /DriverStation/Enabled, Autonomous    boolean                AdvantageScope's timeline bands, from the phase
 * </pre>
 * HIVE angle: right-hand rule about the axis from the red HIVE's pivot toward the blue one (+x in the Pedro frame); 0 is
 * level, the stops are +/- {@code hive.halfSwing}, and a negative angle raises the audience-side CELL.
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
    /** Written only with a component rig installed. */
    public static final String COMPONENTS = ROBOT + "/Components";
    public static final String PARTNER = "AScope/Field/Partner";
    public static final String OPPONENTS = "AScope/Field/Opponents";
    public static final String TRACKS = "AScope/Field/Tracks/";
    public static final String TRACK_ROBOTS = TRACKS + "Robots";
    /** The {@code world.BallKind} values, in ordinal order. */
    public static final int TRACK_BALL_KINDS = 4;
    private static final String[] TRACK_BALL_NAMES = {TRACKS + "Balls/pollen", TRACKS + "Balls/nectar/Red",
            TRACKS + "Balls/nectar/Blue", TRACKS + "Balls/unknown"};
    public static final String PATH_ACTIVE = "AScope/Field/Path/Active";
    public static final int COMPONENT_COUNT = 5;
    private static final String[] COMPONENT_NAMES = {"turret", "hood", "lift", "shovel", "intake"};
    public static final int COMPONENT_TURRET = 0;
    public static final int COMPONENT_HOOD = 1;
    public static final int COMPONENT_LIFT = 2;
    public static final int COMPONENT_SHOVEL = 3;
    public static final int COMPONENT_INTAKE = 4;

    /** In the sim's {@code PieceLayout.KIND_NAMES} order. */
    public static final String[] PIECE_NAMES = {PIECES + "pollen", PIECES + "nectar/Red", PIECES + "nectar/Blue"};
    public static final String[] HIVE_NAMES = {HIVE_RED, HIVE_BLUE};

    public static final String FRAME = "ftc";
    public static final String META_TRUTH = meta("truthPose", null, null, null);
    public static final String META_ROBOT = meta("estimatedPose", null, null, null);
    public static final String[] META_PIECES = {meta("gamePieces", "element", "pollen", null),
            meta("gamePieces", "element", "nectar", "red"), meta("gamePieces", "element", "nectar", "blue")};
    public static final String[] META_HIVES = {meta("fieldComponent", "component", "hiveRed", null),
            meta("fieldComponent", "component", "hiveBlue", null)};
    public static final String META_SHOT = meta("shotPath", null, null, null);
    public static final String META_PARTNER = meta("partnerPose", null, null, null);
    public static final String META_OPPONENTS = meta("opponentPoses", null, null, null);
    public static final String META_TRACK_ROBOTS = meta("trackedRobots", null, null, null);
    private static final String[] META_TRACK_BALLS = {meta("trackedPieces", "element", "pollen", null),
            meta("trackedPieces", "element", "nectar", "red"), meta("trackedPieces", "element", "nectar", "blue"),
            meta("trackedPieces", "element", "unknown", null)};
    public static final String META_PATH = meta("activePath", null, null, null);

    /** The entry of a {@code world.BallKind} ordinal. */
    public static String trackBallName(int kind) {
        return TRACK_BALL_NAMES[kind];
    }

    public static String trackBallMeta(int kind) {
        return META_TRACK_BALLS[kind];
    }

    public static String componentName(int i) {
        return COMPONENT_NAMES[i];
    }

    /** Robot-relative, so {@code "frame":"robot"}. */
    public static final String META_COMPONENTS =
            "{\"role\":\"robotComponents\",\"order\":\"turret,hood,lift,shovel,intake\",\"frame\":\"robot\"}";
    public static final String META_PHASE = "{\"role\":\"matchPhase\"}";

    public static final String DS_ENABLED = "/DriverStation/Enabled";
    public static final String DS_AUTONOMOUS = "/DriverStation/Autonomous";
    /** None, as WPILib writes them. */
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

    public static final String AUTO = "auto";
    public static final String TRANSITION = "transition";
    public static final String TELEOP = "teleop";
    public static final String ENDGAME = "endgame";
    public static final String ENDED = "ended";

    /** TELEOP seconds left at which {@link #ENDGAME} starts (manual Table 9-1). */
    public static final double ENDGAME_LEFT_S = 20.0;

    /** TELEOP seconds left at which FLOWER scoring opens (manual 10.1, G426): a mark, not a phase. */
    public static final double FLOWER_OPENS_LEFT_S = 60.0;

    public static final String MARK_KIND = "practice";
    public static final String FLOWER_LABEL = "FLOWER OPENS";
    /** No {@code "phase"} key, so phase readers skip it. */
    public static final String FLOWER_DATA = "{\"cue\":\"flowerOpens\",\"leftS\":60}";

    /** True for the one loop where a running TELEOP crosses {@link #FLOWER_OPENS_LEFT_S}. */
    public static boolean flowerOpens(boolean teleop, double prevLeftS, double leftS) {
        return teleop && leftS <= FLOWER_OPENS_LEFT_S && prevLeftS > FLOWER_OPENS_LEFT_S;
    }

    /** The phase string, or null before the match (INIT). */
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

    public static boolean enabled(String phase) {
        return AUTO.equals(phase) || TELEOP.equals(phase) || ENDGAME.equals(phase);
    }

    public static boolean autonomous(String phase) {
        return AUTO.equals(phase);
    }
}
