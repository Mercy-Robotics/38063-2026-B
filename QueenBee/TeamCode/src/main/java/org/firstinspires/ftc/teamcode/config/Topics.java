package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * Topic names and roles Queen Bee publishes, from research/05-kinetic-contract.md (Kinetic 1.8.1). Roles are what the Kinetic app
 * matches; the names follow its "usual names" so the default tabs fill in. Keep these stable: layouts and recordings use them.
 */
@PortedFrom("skeleton:logic/telemetry/Topics.java")
public final class Topics {
    private Topics() {
    }

    // ---- roles (strings equal to KineticRoles in Kinetic 1.8.1) ----
    public static final String ROLE_GAME_PIECE = "gamePiece";
    public static final String ROLE_HELD_COUNT = "heldCount";
    public static final String ROLE_LAUNCH_COUNT = "launchCount";
    public static final String META_ELEMENT = "element";

    // ---- pose and drive ----
    /** Odometry name: Kinetic sends Field/Robot, Robot/Velocity, Robot/HeadingDeg. */
    public static final String ODOMETRY = "Robot";

    // ---- game counts (G407) ----
    public static final String HAS_PIECE = "Intake/HasPiece";
    public static final String HELD_POLLEN = "Indexer/HeldPollen";
    public static final String HELD_NECTAR = "Indexer/HeldNectar";
    /** Balls of unknown type (also counted in HeldPollen, so the heldCount topics add up to held). */
    public static final String HELD_UNKNOWN = "Indexer/HeldUnknown";
    public static final String HELD = "Indexer/Held";
    public static final String LIMIT_COUNT = "Indexer/LimitCount";
    public static final String UNCONFIRMED = "Indexer/Unconfirmed";
    public static final String MIX = "Indexer/Mix";
    public static final String SUSPECT = "Indexer/Suspect";
    public static final String SHOTS = "Shooter/Shots";
    /** The shot step's answer each loop ({@code ShotSolution}'s scalars; M4, SHOT-PHYSICS.md 19). */
    public static final String SHOT_SOLUTION = "Shot/Solution";
    /** The fire gate's record each loop ({@code FireReasons}: blocking set, first reason, confidence terms; M4). */
    public static final String SHOT_FIRE = "Shot/Fire";

    // ---- subsystem states ----
    public static final String MODE = "Robot/Mode";
    public static final String INTAKE_STATE = "Intake/State";
    public static final String ESCAPEMENT = "Indexer/Escapement";
    public static final String INDEXER_STATE = "Indexer/State";
    public static final String FLOWER_STATE = "Flower/State";
    public static final String FLOWER_REASON = "Flower/Reason";
    public static final String FLOWER_PULLS = "Flower/Pulls";
    public static final String FIRE_BLOCK = "Shooter/FireBlock";
    public static final String RANGE_IN = "Shooter/RangeIn";
    public static final String TURRET_HOMED = "Turret/Homed";
    /** Hard-stop homing state: IDLE, HOMING, DONE, or FAULT (see {@link #homeState}). */
    public static final String TURRET_HOME_STATE = "Turret/HomeState";
    public static final String LIFT_HOME_STATE = "Lift/HomeState";
    public static final String AUTO_STEP = "Auto/Step";

    // ---- sensors ----
    public static final String S1_MM = "Sensors/S1Mm";
    public static final String S1_HUE = "Sensors/S1Hue";
    public static final String S2_STAGED = "Sensors/S2BeamBroken";
    public static final String S3_MM = "Sensors/S3Mm";
    /** Wall distance sensors (decision 14). */
    public static final String WALL_FRONT_MM = "Sensors/WallFrontMm";
    public static final String WALL_LEFT_MM = "Sensors/WallLeftMm";
    public static final String WALL_RIGHT_MM = "Sensors/WallRightMm";
    public static final String WALL_REAR_MM = "Sensors/WallRearMm";

    // ---- Limelight and drift (decisions 13 to 15) ----
    public static final String VISION_FIX_AGE = "Vision/FixAgeSec";
    public static final String VISION_AIM_TRIM = "Vision/AimTrimDeg";
    public static final String VISION_REJECT = "Vision/Reject";
    public static final String DRIFT_WALL = "Drift/Wall";
    public static final String DRIFT_TAGS = "Drift/Tags";
    public static final String DRIFT_CONTACT = "Drift/Contact";

    // ---- mechanisms (Setpoint, Measured, AtTarget under each) ----
    /** Named "Shooter" so Kinetic's Flywheel tuner and Shot table find it. Units rpm. */
    public static final String MECH_SHOOTER = "Shooter";
    public static final String MECH_TURRET = "Turret";
    public static final String MECH_HOOD = "Hood";
    public static final String MECH_LIFT = "Lift";
    public static final String MECH_FLOWER_SWING = "FlowerSwing";

    // ---- IO inputs groups (M1): telemetry/Publisher sends one per loop in rotation through Kinetic.inputs; the order is
    // io/Inputs.group's ----
    public static final String INPUTS_HUB = "Inputs/Hub";
    public static final String INPUTS_DRIVE = "Inputs/Drive";
    public static final String INPUTS_ODOMETRY = "Inputs/Odometry";
    public static final String INPUTS_IMU = "Inputs/Imu";
    public static final String INPUTS_TURRET = "Inputs/Turret";
    public static final String INPUTS_SHOOTER = "Inputs/Shooter";
    public static final String INPUTS_LIFT = "Inputs/Lift";
    public static final String INPUTS_INDEXER = "Inputs/Indexer";
    public static final String INPUTS_INTAKE = "Inputs/Intake";
    public static final String INPUTS_SHOVEL = "Inputs/Shovel";
    public static final String INPUTS_WALLS = "Inputs/Walls";
    public static final String INPUTS_LIMELIGHT = "Inputs/Limelight";
    public static final String INPUTS_WEBCAM = "Inputs/Webcam";
    public static final String INPUTS_LED = "Inputs/Led";
    public static final String INPUTS_GAMEPAD = "Inputs/Gamepad";
    public static final String INPUTS_MATCH = "Inputs/Match";
    public static final String INPUTS_TIMING = "Inputs/Timing";
    public static final String INPUTS_TUNING = "Inputs/Tuning";
    public static final String INPUTS_WORKER = "Inputs/Worker";
    /** Inputs groups (the same count as {@code io.Inputs.GROUPS}). */
    public static final int INPUTS_GROUPS = 19;

    /**
     * Queen Bee's loop health group: {@code Loop/<field>} (ARCHITECTURE.md 5.7). Kinetic's own {@code Robot/LoopMs},
     * {@code LoopMsP95}, and {@code LoopMsMax} stay Kinetic's.
     */
    public static final String LOOP = "Loop";

    // ---- autonomy (AUTONOMY.md 17): one block per lane; a lane asks the integrator for a new name ----
    // lane A: the planner and the AUTO executor
    /** The chosen next task, its expected points, and the plan's node count and compute time. */
    public static final String PLAN_NEXT = "Auto/Plan/Next";
    public static final String PLAN_NODES = "Auto/Plan/Nodes";
    public static final String PLAN_COMPUTE_MS = "Auto/Plan/ComputeMs";
    public static final String PLAN_FALLBACK = "Auto/Plan/Fallback";
    public static final String PLAN_HORIZON = "Auto/Plan/Horizon";
    public static final String TASK_STATUS = "Auto/Task/Status";
    // lane B: perception and the world model
    public static final String WEBCAM_DETECTIONS = "Vision/Webcam/Detections";
    public static final String WEBCAM_FRAME_AGE = "Vision/Webcam/FrameAgeSec";
    public static final String WEBCAM_PROC_MS = "Vision/Webcam/ProcMs";
    public static final String WORLD_BALLS = "World/Balls";
    public static final String WORLD_ROBOTS = "World/Robots";
    public static final String WORLD_FLOWERS = "World/Flowers";
    public static final String WORLD_FILL_MEAN = "World/FillMeanEq";
    public static final String WORLD_VERSION = "World/Version";
    // lane C: autonomy, paths, avoidance
    public static final String AUTONOMY_STATE = "Autonomy/State";
    public static final String AUTONOMY_OVERRIDE = "Autonomy/DriverOverride";
    public static final String AVOID_SCALE = "Avoid/Scale";
    public static final String AVOID_REASON = "Avoid/Reason";
    public static final String NAV_PATH_STATE = "Nav/PathState";
    public static final String NAV_REPATHS = "Nav/Repaths";

    /** The sim's true pose (ARCHITECTURE.md 19): a pose topic in the Pedro frame with no role; robot code never reads it. */
    public static final String FIELD_TRUTH = "Field/Truth";
    /** Pedro's field frame name for pose topics. */
    public static final String FRAME_PEDRO = "pedro";

    /** The topic name of inputs group {@code i}, in {@code io.Inputs.group} order. */
    public static String inputsGroup(int i) {
        switch (i) {
            case 0: return INPUTS_HUB;
            case 1: return INPUTS_DRIVE;
            case 2: return INPUTS_ODOMETRY;
            case 3: return INPUTS_IMU;
            case 4: return INPUTS_TURRET;
            case 5: return INPUTS_SHOOTER;
            case 6: return INPUTS_LIFT;
            case 7: return INPUTS_INDEXER;
            case 8: return INPUTS_INTAKE;
            case 9: return INPUTS_SHOVEL;
            case 10: return INPUTS_WALLS;
            case 11: return INPUTS_LIMELIGHT;
            case 12: return INPUTS_WEBCAM;
            case 13: return INPUTS_LED;
            case 14: return INPUTS_GAMEPAD;
            case 15: return INPUTS_MATCH;
            case 16: return INPUTS_TIMING;
            case 17: return INPUTS_TUNING;
            case 18: return INPUTS_WORKER;
            default: throw new IndexOutOfBoundsException("inputs group " + i);
        }
    }

    // ---- home-state values ----
    public static final String HOME_IDLE = "IDLE";
    public static final String HOME_HOMING = "HOMING";
    public static final String HOME_DONE = "DONE";
    public static final String HOME_FAULT = "FAULT";

    /** The one home-state word for a mechanism: FAULT wins, then HOMING, then DONE (homed at its stop), else IDLE. */
    public static String homeState(boolean faulted, boolean homing, boolean homedAtStop) {
        if (faulted) {
            return HOME_FAULT;
        }
        if (homing) {
            return HOME_HOMING;
        }
        return homedAtStop ? HOME_DONE : HOME_IDLE;
    }
}
