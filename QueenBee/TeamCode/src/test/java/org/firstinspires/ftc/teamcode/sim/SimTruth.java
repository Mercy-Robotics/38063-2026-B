package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

import java.util.SplittableRandom;

/**
 * The simulator's own true field and its contact values; robot code never reads them. Each value has a range and a source:
 * MODEL (the official FIRST field model), MANUAL, FAC (the published Field Acceptance Checklist), GUESS, DATASHEET, CAD
 * (our robot's), or MEASURED. {@link #draw} moves the walls, FLOWERs, and HIVE frame by setup errors; seed 0 is the perfect
 * field. The robot only knows the perfect field of {@code FieldConfig}.
 */
public final class SimTruth {
    private SimTruth() {
    }

    // ---- setup error, each uniform within +/- its value
    /** Each wall, in or out (m). GUESS. */
    public static final double WALL_ERR_M = 0.010;
    /** Each FLOWER along and off its wall (m). GUESS; it clips to the wall. */
    public static final double FLOWER_ALONG_ERR_M = 0.015;
    public static final double FLOWER_OFF_ERR_M = 0.005;
    /** FLOWER top height (m). FAC 1.7: 0.25 in. */
    public static final double FLOWER_TOP_ERR_M = 0.00635;
    /** Each FLOWER turned about its tube (rad). Range 0 to 5 deg, GUESS. */
    public static final double FLOWER_TURN_ERR_RAD = StrictMath.toRadians(3.0);
    /** The HIVE frame's place (m) and turn (rad); both HIVEs and their tags ride on it. GUESS. */
    public static final double HIVE_ERR_M = 0.015;
    public static final double HIVE_TURN_ERR_RAD = StrictMath.toRadians(1.0);
    /** HIVE height (m). FAC 1.13: 0.5 in at the CELL lip. */
    public static final double HIVE_HEIGHT_ERR_M = 0.0127;

    // ---- drawn field (F frame, m)
    /** Inner wall faces: x low, x high, y low, y high. */
    public static final double[] wall = new double[4];
    /** FLOWER axes: red wall, rear, blue wall, audience. */
    public static final double[] flowerX = new double[4];
    public static final double[] flowerY = new double[4];
    /** Each FLOWER's turn about its tube (rad, counterclockwise; 0 = square to its wall). */
    public static final double[] flowerTurn = new double[4];
    public static double tubeTopZ;
    /** HIVE frame center, turn, and pivot height. */
    public static double frameX;
    public static double frameY;
    public static double frameCos;
    public static double frameSin;
    public static double pivotZ;

    // ---- FLOWER shape, MODEL (m)
    public static final double TUBE_R = 0.0482;
    public static final double RING_R = FieldConfig.FLOWER_RING_RADIUS_M;
    public static final double MID_R = 0.0443;
    public static final double LOW_R = 0.0381;
    public static final double MID_LO_Z = 0.104;
    public static final double MID_HI_Z = 0.108;
    /**
     * The two 1 in square posts on the wall side of the retrieval opening: center from the axis toward the wall and along
     * it, turn (rad), and half the side without the rounded corners and their radius. The sides and the front are open.
     */
    public static final double POST_BACK_M = 0.04635;
    public static final double POST_ALONG_M = 0.03185;
    public static final double POST_TURN_RAD = 0.4817;
    public static final double POST_HALF_M = 0.0090;
    public static final double POST_ROUND_M = 0.0037;

    // ---- HIVE shape, MODEL (m); body frame: a along the beam from the pivot, b up
    public static final double BACK_A = 0.242;
    public static final double LIP_A = 0.544;
    public static final double ROOF_A = 0.5178;
    public static final double FLOOR_B = -0.038;
    public static final double HALF_W = 0.2535;
    public static final double SIDE_B = 0.166;
    public static final double PEAK_B = 0.3262;
    /** The front frame under the roof's edge, from ROOF_A to LIP_A: it is lower than the roof at the sides. */
    public static final double CAP_SIDE_B = 0.154;
    public static final double CAP_PEAK_B = 0.3259;
    /** The bar along each upper side corner: its lower inner face (two edges: x, b), and its ends. */
    public static final double[][] CORNER_BAR = {{0.2415, 0.1587}, {0.2453, 0.1548}};
    public static final double[] CORNER_BAR_A = {0.2583, 0.5245};
    /** Frame bars {ax, ay, az, bx, by, bz, radius}: two feet, four leaning legs, the pivot tube. */
    public static final double[][] BARS = {
            {-0.603, -0.470, 0.027, -0.603, 0.470, 0.027, 0.0265}, {0.603, -0.470, 0.027, 0.603, 0.470, 0.027, 0.0265},
            {-0.609, -0.477, 0.0, -0.323, -0.011, 1.052, 0.016}, {-0.609, 0.477, 0.0, -0.323, 0.011, 1.052, 0.016},
            {0.609, -0.477, 0.0, 0.323, -0.011, 1.052, 0.016}, {0.609, 0.477, 0.0, 0.323, 0.011, 1.052, 0.016},
            {-0.305, 0.0, 1.053, 0.305, 0.0, 1.053, 0.013}};
    /** The two cross panels between the legs. */
    public static final double[][][] PANELS = {
            {{-0.383, -0.107, 0.867}, {0.383, -0.107, 0.867}, {0.383, -0.041, 1.016}, {-0.383, -0.041, 1.016}},
            {{-0.383, 0.107, 0.867}, {0.383, 0.107, 0.867}, {0.383, 0.041, 1.016}, {-0.383, 0.041, 1.016}}};
    /** Staged NECTAR along the red pivot (blue is the half turn), and the GARDEN POLLEN row, MODEL (m). */
    public static final double STAGE_X0 = -0.2096;
    public static final double STAGE_PITCH = 0.0919;
    public static final double GARDEN_X0 = 0.0692;
    public static final double GARDEN_Y = 0.0692;
    public static final double GARDEN_PITCH = 0.0734;

    // ---- HIVE motion
    /** Turning inertia about the pivot (kg m^2). Range 0.15 to 0.8, GUESS; with the drag it gives the filmed
     * release-to-settled times (MEASURED from films: 3.9 s at tipping weight, 2.2 to 2.5 s with 9 or more). */
    public static final double HIVE_INERTIA = Double.parseDouble(System.getProperty("hiveI", "0.37"));
    /** Weight times center height (N m). Range 0.88 to 0.93, GUESS fitted with the makers' ball masses to the official checklist:
     * 7 POLLEN stay, 8 tip, and 3 NECTAR + 3 POLLEN tip. */
    public static final double HIVE_TOPPLE_NM = Double.parseDouble(System.getProperty("hiveK", "0.89"));
    /** Pivot drag (N m s). Range 0 to 1.5, GUESS. */
    public static final double PIVOT_DRAG = Double.parseDouble(System.getProperty("hiveD", "0.4"));
    /** End damper spring (N m / rad, range 30 to 200) and damping (N m s / rad, range 2 to 10), GUESS. */
    public static final double STOP_K = 60.0;
    public static final double STOP_C = 5.0;

    // ---- balls
    // Arrays are {POLLEN, NECTAR}; triples are {least, likely, most}, drawn per match by ShotTruthWorld. Nobody has measured
    // the real balls: sizes and weights are the maker's, the rest comes from similar balls with holes or is a GUESS.
    /** Mass (kg). DATASHEET (0.055 and 0.091 lb). */
    public static final double POLLEN_KG = 0.0249;
    public static final double NECTAR_KG = 0.0413;
    public static final double[][] BALL_KG = {{0.024, POLLEN_KG, 0.027}, {0.040, NECTAR_KG, 0.043}};
    /** Diameter (m). MODEL (the maker's); NECTAR is 91.44 mm in the MANUAL, which is the size other bodies meet. */
    public static final double[][] BALL_D_M = {{0.0706, 0.07112, 0.0716}, {0.09144, 0.0917, 0.09195}};
    /** Inertia over m r^2 of a hollow ball with its 26 holes. MODEL (0.628 to 0.638 and 0.635 to 0.637). */
    public static final double[] BALL_K = {0.633, 0.636};
    /** Drag coefficient, constant over 3 to 12 m/s. MEASURED on an indoor pickleball (26 holes); NECTAR GUESS. */
    public static final double[][] BALL_CD = {{0.40, 0.47, 0.60}, {0.42, 0.52, 0.65}};
    /** Lift grows by this per spin ratio (r w / v) up to a cap for backspin and one for topspin. GUESS from two pickleball
     * studies that disagree; neither goes past a spin ratio of 0.3. */
    public static final double LIFT_SLOPE = 0.4;
    public static final double[] LIFT_BACK = {0.0, 0.18, 0.30};
    public static final double[] LIFT_TOP = {0.05, 0.25, 0.35};
    /** Spin lost in flight (1/s). GUESS. */
    public static final double[] SPIN_LOSS = {0.01, 0.05, 0.15};
    /** Restitution on the foam tiles, and on plastic sheet: walls, CELL, FLOWER, and frame. GUESS from pickleball and floorball rules. */
    public static final double[] TILE_COR = {0.45, 0.55, 0.70};
    public static final double[] PLASTIC_COR = {0.55, 0.65, 0.75};
    /** Friction on the tiles, on the polycarbonate walls, and on other plastic. GUESS. */
    public static final double[] TILE_MU = {0.35, 0.5, 0.8};
    public static final double[] WALL_MU = {0.2, 0.3, 0.4};
    public static final double[] PLASTIC_MU = {0.15, 0.25, 0.35};
    /** Rolling resistance on the tiles, share of weight. GUESS. */
    public static final double[] TILE_CRR = {0.02, 0.04, 0.12};
    /** From the kicker to the shooter's wheels: the ball's speed as a share of the kicker's surface (it slips), and the rub on
     * the guides as a share of g. GUESS. */
    public static final double[] KICK_SHARE = {0.85, 0.95, 1.0};
    public static final double[] CLIMB_RUB = {0.0, 0.1, 0.3};
    /** Rolling resistance on plastic and between balls. GUESS, 0.002 to 0.01. */
    public static final double HARD_CRR = 0.005;
    /** Stiffness of a ball squeezed between two flats (N/m). CALC: a thin polyethylene shell (Reissner, two poles in
     * series) with the maker's 1.8 and 2.2 mm walls, modulus 250 MPa, gives 28000 to 32000, less for the holes. Range 15000
     * to 90000 (150 to 900 MPa); nobody has squeezed one. */
    public static final double BALL_STIFFNESS = Double.parseDouble(System.getProperty("ballK", "25000"));
    /** A squeezed ball that gets free leaves no faster than this (m/s). GUESS, 1 to 4: most of the squeeze is lost in
     * friction on the way out. */
    public static final double SQUEEZE_MPS = 2.0;
    /** Time for field staff to put back a ball that left the field (s). Range 2 to 10, GUESS. */
    public static final double RETURN_S = 4.0;

    /** A person lets a ball go this far above the tiles (m). Range 0.02 to 0.2, GUESS. */
    public static final double HAND_M = 0.05;
    /** A bumped FLOWER shakes: its tube's first speed as a share of the robot's (range 0.02 to 0.3), its frequency (Hz, 4 to
     * 15), and how fast that dies out (s, 0.05 to 0.3), GUESS. */
    public static final double SHAKE_SHARE = 0.1;
    public static final double SHAKE_HZ = 8.0;
    public static final double SHAKE_DECAY_S = 0.12;
    /** Another robot's height (m): the largest at the start, MANUAL R102. */
    public static final double OTHER_TOP_M = 0.4572;

    // ---- our robot, CAD (robot frame, m)
    public static final double BASE_TOP_M = 0.30;
    /** The intake and its shields across the front. */
    public static final double FRONT_X0_M = 0.05;
    public static final double FRONT_TOP_M = 0.41;
    /** The turret and its deck, which ride the lift. */
    public static final double DECK_X0_M = -0.223;
    public static final double DECK_X1_M = 0.045;
    public static final double DECK_HALF_Y_M = 0.155;
    public static final double DECK_TOP_M = 0.4552;
    /** Shovel bail pivot (x, z), and the bed's rear and tip about it at 0 deg. */
    public static final double BAIL_X_M = 0.2163;
    public static final double BAIL_Z_M = 0.147;
    public static final double BED_REAR_M = -0.0078;
    public static final double BED_TIP_M = 0.0627;
    public static final double BED_DOWN_M = -0.1343;
    public static final double BED_HALF_Y_M = 0.205;
    /** The bed's side walls: outer face, rear and front end, and the top edge (it rises from the rear to BED_WALL_KNEE_M). */
    public static final double BED_WALL_OUT_Y_M = 0.21045;
    public static final double BED_WALL_REAR_M = -0.0093;
    public static final double BED_WALL_KNEE_M = 0.0237;
    public static final double BED_WALL_TIP_M = 0.0637;
    public static final double BED_WALL_REAR_TOP_M = -0.1117;
    public static final double BED_WALL_TOP_M = -0.1017;
    /** The mouth roller reaches this far to each side. CAD: the outer faces of its two mecanum wheels. */
    public static final double ROLLER_HALF_Y_M = 0.1986;
    /** Beside the roller, only the side skirts reach ball height: their front end and inner face. CAD, +/- 1.5 mm. */
    public static final double SKIRT_X_M = 0.197;
    public static final double SKIRT_Y_M = 0.222;
    /** The mouth roller's axle at rest (x, z). CAD. */
    public static final double ROLLER_X_M = 0.16535;
    public static final double ROLLER_Z_M = 0.10533;
    /** The roller's pull on a ball it touches (N): its 15 N down-springs (CAD) times friction 0.6 (GUESS, 0.4 to 0.9). */
    public static final double ROLLER_PULL_N = 9.0;

    static {
        draw(Long.getLong("fieldSeed", 0L));
    }

    /** The field with setup error {@code seed}; 0 is perfect. */
    public static void draw(long seed) {
        SplittableRandom r = new SplittableRandom(seed);
        double k = seed == 0 ? 0.0 : 1.0;
        double size = FieldConfig.FIELD_SIZE_M;
        double in = FieldConfig.FIELD_RAIL_INSET_M;
        for (int i = 0; i < 4; i++) {
            wall[i] = (i % 2 == 0 ? in : size - in) + k * u(r, WALL_ERR_M);
        }
        double[] x = {FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_X_M,
                FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, FieldConfig.FLOWER_AUDIENCE_AXIS_X_M};
        double[] y = {FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, FieldConfig.FLOWER_REAR_AXIS_Y_M,
                FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M, FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M};
        for (int f = 0; f < 4; f++) {
            double along = k * u(r, FLOWER_ALONG_ERR_M);
            double off = k * u(r, FLOWER_OFF_ERR_M);
            boolean side = f % 2 == 0;
            flowerX[f] = x[f] + (side ? off + wall[f == 0 ? 0 : 1] - (f == 0 ? in : size - in) : along);
            flowerY[f] = y[f] + (side ? along : off + wall[f == 3 ? 2 : 3] - (f == 3 ? in : size - in));
        }
        tubeTopZ = FieldConfig.FLOWER_TOP_RING_TOP_M + k * u(r, FLOWER_TOP_ERR_M);
        frameX = 0.5 * size + k * u(r, HIVE_ERR_M);
        frameY = 0.5 * size + k * u(r, HIVE_ERR_M);
        double turn = k * u(r, HIVE_TURN_ERR_RAD);
        frameCos = StrictMath.cos(turn);
        frameSin = StrictMath.sin(turn);
        pivotZ = FieldConfig.HIVE_PIVOT_Z_M + k * u(r, HIVE_HEIGHT_ERR_M);
        for (int f = 0; f < 4; f++) {
            flowerTurn[f] = k * u(r, FLOWER_TURN_ERR_RAD);
        }
    }

    private static double u(SplittableRandom r, double half) {
        return half * (2.0 * r.nextDouble() - 1.0);
    }

    /** A field point in the HIVE frame's axes (origin at its center). */
    public static double toFrameX(double x, double y) {
        return frameCos * (x - frameX) + frameSin * (y - frameY);
    }

    public static double toFrameY(double x, double y) {
        return -frameSin * (x - frameX) + frameCos * (y - frameY);
    }

    /** A point in the HIVE frame's axes on the field. */
    public static double fieldX(double u, double v) {
        return frameX + frameCos * u - frameSin * v;
    }

    public static double fieldY(double u, double v) {
        return frameY + frameSin * u + frameCos * v;
    }
}
