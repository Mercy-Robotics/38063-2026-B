// Change a device name ONLY together with the Driver Station configuration (robot-config/QueenBee.xml, generated from PORTS) and
// the connector labels (docs/ports.md, also generated from PORTS). PortDocsTest fails until both files match this class.
package org.firstinspires.ftc.teamcode.queenbee.config;

import static org.firstinspires.ftc.teamcode.queenbee.config.Port.Hub.CH;
import static org.firstinspires.ftc.teamcode.queenbee.config.Port.Hub.EH;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Device names (they must match the Driver Station robot configuration exactly) and the port plan {@link #PORTS}, the single
 * source for the hub ports, the connector labels (rule 21: label = configuration name), the module disconnects (rule 15: one
 * shared QB-MECHANISM disconnect per module, or for a drive module one latched disconnect per motor named for it), the
 * generated robot configuration, and docs/ports.md. Ports were first taken from proposal/h/summary.json and concept-H.md
 * section 6 (2026-12-09). CH = Control Hub, EH = Expansion Hub. There are no limit or zero switches (rule 20): every mechanism
 * homes against a hard stop.
 */
public final class HardwareNames {
    private HardwareNames() {
    }

    // ---- motors (8 of 8); ports in PORTS ----
    /** Drive front left. Its encoder port carries the turret Through Bore, see {@link #TURRET_ENCODER}. */
    public static final String FRONT_LEFT_MOTOR = "frontLeft";
    /** Drive back left. */
    public static final String BACK_LEFT_MOTOR = "backLeft";
    /** Drive front right. */
    public static final String FRONT_RIGHT_MOTOR = "frontRight";
    /** Drive back right. */
    public static final String BACK_RIGHT_MOTOR = "backRight";
    /** The only shooter motor (5203 1:1). */
    public static final String FLYWHEEL = "flywheel";
    /** Lift (5203 13.7:1). */
    public static final String LIFT = "lift";
    /** Intake roller, mecanum ends, vectoring wheels. */
    public static final String INTAKE = "intake";
    /** Indexer: L1, L2, E, pinch C, kicker. */
    public static final String INDEXER = "indexer";

    /**
     * The turret REV Through Bore is wired to the front-left motor's encoder port, which the SDK reads through that motor. So the
     * turret angle is {@code frontLeft.getCurrentPosition()}. Never STOP_AND_RESET_ENCODER the front-left motor after the turret
     * is homed. The drive motors' own encoders are not connected (concept-H.md section 6). Its lead is labeled
     * "frontLeft (enc: turret)".
     */
    public static final String TURRET_ENCODER = FRONT_LEFT_MOTOR;

    // ---- servos (7 of 8, plus the LED) ----
    /** Turret A, goBILDA 25-4 continuous. */
    public static final String TURRET_A = "turretA";
    /** Turret B, goBILDA 25-4 continuous. */
    public static final String TURRET_B = "turretB";
    /** Hood Axon MINI MK2. */
    public static final String HOOD = "hood";
    /** Gate and escapement, goBILDA 25-4. */
    public static final String GATE = "gate";
    /** Visor Axon MINI MK2. */
    public static final String VISOR = "visor";
    /** goBILDA RGB indicator (driver LED). */
    public static final String LED = "led";
    /** FLOWER swing Axon MINI MK2. */
    public static final String FLOWER_SWING = "flowerSwing";
    /** FLOWER bolt and post Axon MINI MK2 (27 mm drum, 3:1). */
    public static final String FLOWER_BOLT = "flowerBolt";

    // ---- sensors ----
    /** S1 REV Color Sensor V3 (funnel floor). */
    public static final String S1_COLOR = "s1Color";
    /** S2 IR break-beam receiver (column); the emitter takes power from a spare digital connector. */
    public static final String S2_BEAM = "s2Beam";
    /** S3 goBILDA analog laser. */
    public static final String S3_LASER = "s3Laser";
    /** Visor Axon feedback (shares the s3Laser analog connector through a Y lead). */
    public static final String VISOR_FEEDBACK = "visorFeedback";
    /** Hood Axon feedback. */
    public static final String HOOD_FEEDBACK = "hoodFeedback";
    /** FLOWER swing Axon feedback. */
    public static final String FLOWER_SWING_FEEDBACK = "flowerSwingFeedback";
    /** FLOWER bolt Axon feedback. */
    public static final String FLOWER_BOLT_FEEDBACK = "flowerBoltFeedback";
    /** goBILDA Pinpoint V2 with two pods. */
    public static final String PINPOINT = "pinpoint";
    /** The Control Hub's built-in IMU. */
    public static final String IMU = "imu";
    /** Limelight 3A on the turret (option B, decision 12): AprilTag aim trim, pose fixes, and the fire permit's fix. */
    public static final String LIMELIGHT = "limelight";
    /** Front UVC webcam (ball color, G408 guard, FLOWER NECTAR check). */
    public static final String WEBCAM = "Webcam 1";
    /**
     * Wall distance sensors, one per side (decision 14; logic.field.WallRanging). Front: REV 2m Distance Sensor on CH I2C 2,
     * because only three analog channels are free. Left, right, and rear: goBILDA 3124-0001-0001 lasers in analog mode, each on
     * the free second channel of a connector another device already uses (a labeled Y lead at the hub). No analog channel is
     * spare now: the planned way to add more is an I2C analog expander on a spare EH I2C bus (EH I2C 0 to 3 are free). The front
     * sensor stays on CH I2C 2 (an EH bus would free no extra bus overall and add the hub-to-hub hop to each read).
     */
    public static final String WALL_FRONT = "wallFront";
    public static final String WALL_LEFT = "wallLeft";
    public static final String WALL_RIGHT = "wallRight";
    public static final String WALL_REAR = "wallRear";

    // ---- configuration device types (Driver Station XML tags, FTC SDK 12.0) ----
    static final String GOBILDA_MOTOR = "goBILDA5202SeriesMotor";
    static final String SERVO = "Servo";
    static final String CR_SERVO = "ContinuousRotationServo";
    static final String DIGITAL = "DigitalDevice";
    static final String ANALOG = "AnalogInput";
    static final String COLOR_V3 = "RevColorSensorV3";
    /** REV 2m Distance Sensor (Rev2mDistanceSensor in the FTC SDK 12.0). */
    static final String REV_2M = "REV_VL53L0X_RANGE_SENSOR";
    static final String PINPOINT_TAG = "goBILDAPinpoint";
    /** Control Hubs with the BHI260AP IMU; an older hub with the BNO055 uses "LynxEmbeddedIMU" [VERIFY on the hub]. */
    static final String CH_IMU = "ControlHubImuBHI260AP";

    // ---- modules (rules 4, 14, and 15) and their locking disconnects ----
    /** A lead that plugs straight into a hub: allowed only for a {@link #CHASSIS_MODULES} lead (the hubs are on the chassis). */
    static final String NO_DISCONNECT = "";
    /** Left drive module: the printed parallel plates with both left wheels and motors (research/08; the CAD's drive_left). */
    static final String DRIVE_LEFT = "DRIVE_LEFT";
    /** Right drive module, the mirror of {@link #DRIVE_LEFT} (the CAD's drive_right). */
    static final String DRIVE_RIGHT = "DRIVE_RIGHT";
    /** Hub-side electronics on the chassis (Pinpoint, driver LED, built-in IMU): no module disconnect. */
    static final String ELECTRONICS = "ELECTRONICS";
    /** Chassis-mounted sensors (front webcam, the four wall distance sensors): no module disconnect. */
    static final String SENSING = "SENSING";
    /**
     * The only modules whose leads may plug straight into a hub: they are fixed to the chassis that carries both hubs, so no
     * lead crosses a module boundary. Every other module's leads leave through a labeled, locking disconnect (rule 15,
     * checked by {@link ModuleWiring}).
     */
    public static final List<String> CHASSIS_MODULES = Collections.unmodifiableList(Arrays.asList(ELECTRONICS, SENSING));

    private static Port p(String name, String xmlTag, Port.Hub hub, Port.Kind kind, int channel, String part, String job,
                          String module, String disconnect, String note) {
        return new Port(name, xmlTag, hub, kind, channel, part, job, module, disconnect, "", false, note);
    }

    /** A motor's encoder lead (goBILDA 5203: separate encoder cable), labeled "name (enc)". */
    private static Port enc(String motor, Port.Hub hub, int channel, String module, String disconnect) {
        return new Port(motor, null, hub, Port.Kind.ENCODER, channel, "goBILDA 5203 encoder", "Motor encoder", module, disconnect,
                "enc", false, "Same configuration entry as the motor");
    }

    /**
     * The port plan, one row per lead. The single source: robot-config/QueenBee.xml and docs/ports.md are generated from it
     * ({@code PortDocs}), and PortDocsTest fails if either file differs.
     */
    public static final Port[] PORTS = {
            // ---- DRIVE: two mirrored side modules (research/08). Each motor's power lead leaves its module through its own
            // latched JST VH 2-pin disconnect labeled with the motor's configuration name (rules 15 and 21), as the CAD's
            // drive_left module does for frontLeft. The drive encoders are not connected (concept-H.md section 6). ----
            p(FRONT_LEFT_MOTOR, GOBILDA_MOTOR, CH, Port.Kind.MOTOR, 0, "goBILDA 5203 19.2:1 (312 rpm)", "Drive FL",
                    DRIVE_LEFT, FRONT_LEFT_MOTOR, "Power lead only: the encoder port carries the turret Through Bore"),
            p(BACK_LEFT_MOTOR, GOBILDA_MOTOR, CH, Port.Kind.MOTOR, 1, "goBILDA 5203 19.2:1 (312 rpm)", "Drive BL",
                    DRIVE_LEFT, BACK_LEFT_MOTOR, "Power lead only (encoder not connected)"),
            p(FRONT_RIGHT_MOTOR, GOBILDA_MOTOR, CH, Port.Kind.MOTOR, 2, "goBILDA 5203 19.2:1 (312 rpm)", "Drive FR",
                    DRIVE_RIGHT, FRONT_RIGHT_MOTOR, "Power lead only (encoder not connected)"),
            p(BACK_RIGHT_MOTOR, GOBILDA_MOTOR, CH, Port.Kind.MOTOR, 3, "goBILDA 5203 19.2:1 (312 rpm)", "Drive BR",
                    DRIVE_RIGHT, BACK_RIGHT_MOTOR, "Power lead only (encoder not connected)"),
            // ---- TURRET (rides the lift; leads run through the lift cable chain) ----
            p(TURRET_A, CR_SERVO, CH, Port.Kind.SERVO, 0, "goBILDA 25-4 continuous", "Turret (through SPM 1)",
                    "TURRET", "QB-TURRET", ""),
            p(TURRET_B, CR_SERVO, CH, Port.Kind.SERVO, 1, "goBILDA 25-4 continuous", "Turret (through SPM 2)",
                    "TURRET", "QB-TURRET", ""),
            new Port(TURRET_ENCODER, null, CH, Port.Kind.ENCODER, 0, "REV Through Bore on a 64T gear",
                    "Turret angle and hard-stop homing (read through frontLeft)", "TURRET", "QB-TURRET", "enc: turret", false,
                    "Same configuration entry as the frontLeft motor; never reset this encoder"),
            // ---- SHOOTER (rides the lift) ----
            p(FLYWHEEL, GOBILDA_MOTOR, EH, Port.Kind.MOTOR, 0, "goBILDA 5203 1:1", "Flywheel (top roller belted at 0.900)",
                    "SHOOTER", "QB-SHOOTER", ""),
            enc(FLYWHEEL, EH, 0, "SHOOTER", "QB-SHOOTER"),
            p(HOOD, SERVO, CH, Port.Kind.SERVO, 2, "Axon MINI MK2", "Hood 45 to 80 deg (through SPM 3)",
                    "SHOOTER", "QB-SHOOTER", ""),
            p(HOOD_FEEDBACK, ANALOG, CH, Port.Kind.ANALOG, 2, "Axon feedback", "Hood angle",
                    "SHOOTER", "QB-SHOOTER", "Y lead with wallLeft on CH analog 2-3"),
            p(LIMELIGHT, null, CH, Port.Kind.USB, 3, "Limelight 3A, portrait, 36 deg up", "AprilTags: aim trim, pose fix, fire permit "
                            + "(on the turret, option B)", "SHOOTER", "QB-SHOOTER",
                    "High-flex USB-C through the lift cable chain and the turret U-loop; add it with Scan on the Driver Station"),
            // ---- LIFT ----
            p(LIFT, GOBILDA_MOTOR, EH, Port.Kind.MOTOR, 1, "goBILDA 5203 13.7:1", "Lift, 150 mm, homes on its lower stop",
                    "LIFT", "QB-LIFT", ""),
            enc(LIFT, EH, 1, "LIFT", "QB-LIFT"),
            // ---- (the Limelight rides the turret with the shooter: see SHOOTER below) ----
            // ---- INTAKE ----
            p(INTAKE, GOBILDA_MOTOR, EH, Port.Kind.MOTOR, 2, "goBILDA 5203 5.2:1", "Roller, mecanum ends, vectoring wheels",
                    "INTAKE", "QB-INTAKE", ""),
            enc(INTAKE, EH, 2, "INTAKE", "QB-INTAKE"),
            p(VISOR, SERVO, CH, Port.Kind.SERVO, 4, "Axon MINI MK2", "Visor: closed, FLOWER, open (through SPM 4)",
                    "INTAKE", "QB-INTAKE", ""),
            p(S3_LASER, ANALOG, CH, Port.Kind.ANALOG, 0, "goBILDA analog laser", "S3: FLOWER ball, visor check, wall stop",
                    "INTAKE", "QB-INTAKE", "Y lead with visorFeedback on CH analog 0-1"),
            p(VISOR_FEEDBACK, ANALOG, CH, Port.Kind.ANALOG, 1, "Axon feedback", "Visor angle",
                    "INTAKE", "QB-INTAKE", "Y lead with s3Laser on CH analog 0-1"),
            // ---- INDEXER ----
            p(INDEXER, GOBILDA_MOTOR, EH, Port.Kind.MOTOR, 3, "goBILDA 5203 3.7:1 (5203-2402-0003)", "L1, L2, E, pinch C, kicker",
                    "INDEXER", "QB-INDEXER", ""),
            enc(INDEXER, EH, 3, "INDEXER", "QB-INDEXER"),
            p(GATE, SERVO, CH, Port.Kind.SERVO, 3, "goBILDA 25-4", "Gate and escapement (plain 5 V port)",
                    "INDEXER", "QB-INDEXER", ""),
            p(S1_COLOR, COLOR_V3, CH, Port.Kind.I2C, 1, "REV Color Sensor V3", "S1: entry count and type",
                    "INDEXER", "QB-INDEXER", ""),
            p(S2_BEAM, DIGITAL, CH, Port.Kind.DIGITAL, 3, "IR break-beam receiver", "S2: P1 staged, shot edges, jam rule",
                    "INDEXER", "QB-INDEXER", "Signal on the connector's second channel; pull-up"),
            new Port(S2_BEAM, null, CH, Port.Kind.DIGITAL, 4, "IR break-beam emitter", "S2 emitter power (3.3 V)",
                    "INDEXER", "QB-INDEXER", "emitter power", true, "No configuration entry (power only)"),
            // ---- FLOWER ----
            p(FLOWER_SWING, SERVO, EH, Port.Kind.SERVO, 0, "Axon MINI MK2", "FLOWER swing (through SPM 5)",
                    "FLOWER", "QB-FLOWER", ""),
            p(FLOWER_BOLT, SERVO, EH, Port.Kind.SERVO, 1, "Axon MINI MK2, 27 mm drum 3:1", "FLOWER bolt and post (through SPM 6)",
                    "FLOWER", "QB-FLOWER", ""),
            p(FLOWER_SWING_FEEDBACK, ANALOG, EH, Port.Kind.ANALOG, 0, "Axon feedback", "Swing angle",
                    "FLOWER", "QB-FLOWER", "Y lead with wallRight on EH analog 0-1"),
            p(FLOWER_BOLT_FEEDBACK, ANALOG, EH, Port.Kind.ANALOG, 2, "Axon feedback", "Bolt angle",
                    "FLOWER", "QB-FLOWER", "Y lead with wallRear on EH analog 2-3"),
            // ---- ELECTRONICS and SENSING on the chassis (CHASSIS_MODULES: the leads plug straight into the hubs) ----
            p(PINPOINT, PINPOINT_TAG, CH, Port.Kind.I2C, 3, "goBILDA Pinpoint V2, 2 pods", "Pose",
                    ELECTRONICS, NO_DISCONNECT, "On the belly; the pods plug into the Pinpoint"),
            p(LED, SERVO, CH, Port.Kind.SERVO, 5, "goBILDA RGB indicator", "Driver LED (plain 5 V port)",
                    ELECTRONICS, NO_DISCONNECT, ""),
            p(IMU, CH_IMU, CH, Port.Kind.BUILT_IN, 0, "Control Hub IMU", "Heading cross-check, tilt",
                    ELECTRONICS, NO_DISCONNECT, "Inside the Control Hub: no lead"),
            p(WEBCAM, null, CH, Port.Kind.USB, 2, "UVC webcam", "Ball color, G408 guard",
                    SENSING, NO_DISCONNECT, "Front frame; add it with Scan on the Driver Station"),
            // Wall distance sensors (decision 14). Only CH analog 3, EH analog 1, and EH analog 3 are free (S3, the visor, the
            // hood, and both FLOWER Axons use the other five channels), so the front sensor is a REV 2m on the spare I2C bus.
            p(WALL_FRONT, REV_2M, CH, Port.Kind.I2C, 2, "REV 2m Distance Sensor (REV-31-1505)", "Front wall range",
                    SENSING, NO_DISCONNECT, "Read only when square to a wall, at most every 50 ms [VERIFY position in CAD]"),
            p(WALL_LEFT, ANALOG, CH, Port.Kind.ANALOG, 3, "goBILDA laser 3124-0001-0001, analog", "Left wall range",
                    SENSING, NO_DISCONNECT, "Y lead with hoodFeedback on CH analog 2-3 [VERIFY position in CAD]"),
            p(WALL_RIGHT, ANALOG, EH, Port.Kind.ANALOG, 1, "goBILDA laser 3124-0001-0001, analog", "Right wall range",
                    SENSING, NO_DISCONNECT, "Y lead with flowerSwingFeedback on EH analog 0-1 [VERIFY position in CAD]"),
            p(WALL_REAR, ANALOG, EH, Port.Kind.ANALOG, 3, "goBILDA laser 3124-0001-0001, analog", "Rear wall range",
                    SENSING, NO_DISCONNECT, "Y lead with flowerBoltFeedback on EH analog 2-3 [VERIFY position in CAD]"),
    };
}
