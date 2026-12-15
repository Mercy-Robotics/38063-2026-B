package org.firstinspires.ftc.teamcode.sim.view;

import org.firstinspires.ftc.teamcode.sim.ball.MatchTimeline;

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
 * </pre>
 * The HIVE angle: right-hand rule about the axis pointing from the red HIVE's pivot toward the blue HIVE's pivot (+x in
 * the Pedro frame, +Y in the FTC center frame); 0 = level; the stops are +/- {@code hive.halfSwing} (30 deg =
 * 0.5236 rad). A negative angle raises the audience-side CELL. At match start the red HIVE is at -0.5236 (its audience
 * CELL up) and the blue HIVE at +0.5236 (its rear, scoring, CELL up).
 * <p>
 * Every entry carries JSON metadata with its role (and {@code "frame":"ftc"} on every spatial entry). Later:
 * {@code AScope/Field/Robot/Components} ({@code Pose3d[]}, robot-relative) for the moving parts (MV-2).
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

    /** The piece entries, in {@link PieceLayout#KIND_NAMES} order (POLLEN, red NECTAR, blue NECTAR). */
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
    /**
     * The phase entry's role (not spatial, so no frame); the contract lists no role for it, so this one is ours and still
     * needs Kinetic's agreement (with the {@link #ENDGAME_LEFT_S} boundary).
     */
    public static final String META_PHASE = "{\"role\":\"matchPhase\"}";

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
     * TELEOP seconds left at which {@link #ENDGAME} starts: the 1:00 cue (manual 10.1, G426). The manual defines no
     * ENDGAME period, so this boundary is the team's own definition (not the usual FTC 30 s); like {@link #META_PHASE},
     * it still needs Kinetic's agreement.
     */
    public static final double ENDGAME_LEFT_S = MatchTimeline.ENDGAME_LEFT_S;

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
}
