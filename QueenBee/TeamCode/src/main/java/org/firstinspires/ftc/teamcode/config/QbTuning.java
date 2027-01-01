package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticTunable;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The live Kinetic tunables, in the order you tune the robot (docs/TUNING.md); after tuning, copy the value here. Loop
 * code reads them through {@link TuningView}. MEASURE = measure it on the robot; VERIFY = check it on the robot.
 */
public final class QbTuning {
    private QbTuning() {
    }

    /** Flywheel: set kV first, then kS, then kP. */
    public static final class Shooter {
        private Shooter() {
        }

        @KineticTunable(label = "kV", units = "V/(rad/s)", min = 0, max = 0.2, step = 0.0005,
                description = "Flywheel velocity feedforward. Higher = more power per speed.")
        public static double KV = 12.0
                / (QbConfig.Shooter.MOTOR_FREE_RAD_PER_S * QbConfig.Shooter.MAIN_PER_MOTOR_RATIO);

        @KineticTunable(label = "kS", units = "V", min = 0, max = 3, step = 0.01,
                description = "Flywheel static feedforward. Higher = more push to start spinning.")
        public static double KS = 0.0;

        @KineticTunable(label = "kP", units = "V/(rad/s)", min = 0, max = 1, step = 0.001,
                description = "Flywheel speed feedback. Higher = a firmer speed hold.")
        public static double KP = 0.0;

        @KineticTunable(label = "Ready band, POLLEN", min = 0.005, max = 0.1, step = 0.005,
                description = "Flywheel ready within this fraction of the target speed for POLLEN. Higher = a looser speed check.")
        public static double READY_BAND_POLLEN = 0.02;

        @KineticTunable(label = "Ready band, NECTAR", min = 0.005, max = 0.1, step = 0.005,
                description = "Flywheel ready within this fraction of the target speed for NECTAR. Higher = a looser speed check.")
        public static double READY_BAND_NECTAR = 0.03;
    }

    /** Measure both end stops on the bench. */
    public static final class Hood {
        private Hood() {
        }

        @KineticTunable(label = "Servo at low stop", min = 0, max = 1, step = 0.005,
                description = "Hood servo position on the low stop. Higher = the map starts higher.", whileRunning = false)
        public static double SERVO_AT_LOW_STOP = 0.30; // MEASURE

        @KineticTunable(label = "Servo at high stop", min = 0, max = 1, step = 0.005,
                description = "Hood servo position on the high stop. Higher = the map ends higher.", whileRunning = false)
        public static double SERVO_AT_HIGH_STOP = 0.30
                + QbConfig.Hood.RATIO * (QbConfig.Hood.STOP_HIGH_RAD - QbConfig.Hood.STOP_LOW_RAD) / Math.toRadians(355.0); // MEASURE

        @KineticTunable(label = "Feedback volts at low stop", units = "V", min = 0, max = 3.3, step = 0.001,
                description = "Hood feedback volts on the low stop (0 = not measured). Higher = maps a higher reading to the low stop.", whileRunning = false)
        public static double FB_V_AT_MIN = 0.0; // MEASURE

        @KineticTunable(label = "Feedback volts at high stop", units = "V", min = 0, max = 3.3, step = 0.001,
                description = "Hood feedback volts on the high stop (0 = not measured). Higher = maps a higher reading to the high stop.", whileRunning = false)
        public static double FB_V_AT_MAX = 0.0; // MEASURE
    }

    /** Raise kP until it holds, add kD to stop overshoot, then kS. */
    public static final class Turret {
        private Turret() {
        }

        @KineticTunable(label = "kP", units = "power/deg", min = 0, max = 0.1, step = 0.001,
                description = "Turret position gain. Higher = a stronger correction.")
        public static double KP = 0.025;

        @KineticTunable(label = "kD", units = "power/(deg/s)", min = 0, max = 0.005, step = 0.0001,
                description = "Turret damping gain. Higher = more damping.")
        public static double KD = 0.002;

        @KineticTunable(label = "kS", units = "power", min = 0, max = 0.3, step = 0.005,
                description = "Static friction feedforward. Higher = a bigger push to start moving.")
        public static double KS = 0.06;

        @KineticTunable(label = "Field-lock kV", units = "V/(deg/s)", min = 0, max = 0.2, step = 0.001,
                description = "Turret volts per deg/s of the field-lock rate. Higher = leads the chassis turn more.")
        public static double KV_V_PER_DEG_S = 0.024;

        @KineticTunable(label = "Full-power speed", units = "deg/s", min = 250, max = 700, step = 5,
                description = "Measured turret speed at power 1.0. Too low = the turret can hit its hard stops.")
        public static double FREE_DEG_PER_S = 507.0; // MEASURE
    }

    /** kG first (it should hold still), then kP, then the heights. */
    public static final class Lift {
        private Lift() {
        }

        @KineticTunable(label = "kG", units = "power", min = 0, max = 0.3, step = 0.005,
                description = "Constant up bias against gravity. Higher = more up bias.")
        public static double KG = 0.04;

        @KineticTunable(label = "kP", units = "power/mm", min = 0, max = 0.1, step = 0.001,
                description = "Lift position gain. Higher = a stronger correction.")
        public static double KP_PER_MM = 0.01;

        @KineticTunable(label = "Down height", units = "mm", min = 2, max = 148, step = 1,
                description = "Lift target when lowered. Higher = the lowered lift sits higher.", whileRunning = false)
        public static double DOWN_MM = 2.0;

        @KineticTunable(label = "Up height", units = "mm", min = 2, max = 148, step = 1,
                description = "Lift target when raised. Higher = raises higher.", whileRunning = false)
        public static double UP_MM = 125.0;

        @KineticTunable(label = "Profile speed", units = "m/s", min = 0.05, max = 1.5, step = 0.01,
                description = "Lift motion-profile cruise speed. Higher = a faster move.")
        public static double PROFILE_MAX_MPS = 0.48;
    }

    public static final class Intake {
        private Intake() {
        }

        @KineticTunable(label = "Roller power", units = "power", min = 0, max = 1, step = 0.05,
                description = "Intake roller power while collecting. Higher = a faster roller.")
        public static double ROLLER_POWER = 0.65;
    }

    public static final class Indexer {
        private Indexer() {
        }

        @KineticTunable(label = "Forward power", units = "power", min = 0, max = 1, step = 0.05,
                description = "Indexer power forward. Higher = feeds faster, up to the motor's 10 V limit.")
        public static double FORWARD_POWER = 1.0;

        @KineticTunable(label = "Direction verified",
                description = "Set true only after QB Gate Tuning LB turned the indexer backward. false = 3 V at most both ways, too slow to shoot.", whileRunning = false)
        public static boolean DIRECTION_VERIFIED = false; // MEASURE VERIFY
    }

    /** Run one ball of each type past S1 and copy the pass length. */
    public static final class Count {
        private Count() {
        }

        @KineticTunable(label = "Pass length, POLLEN", units = "ticks", min = 10, max = 150, step = 1,
                description = "S1 pass length of one POLLEN in indexer ticks. Higher = a longer pass counts as one ball.")
        public static double PASS_LEN_POLLEN_TICKS = 43.0; // MEASURE

        @KineticTunable(label = "Pass length, NECTAR", units = "ticks", min = 10, max = 150, step = 1,
                description = "S1 pass length of one NECTAR in indexer ticks. Higher = a longer pass counts as one ball.")
        public static double PASS_LEN_NECTAR_TICKS = 55.0; // MEASURE
    }

    public static final class Gate {
        private Gate() {
        }

        @KineticTunable(label = "Feed power", units = "power", min = 0.1, max = 1, step = 0.05,
                description = "Gate servo power for a feed. Higher = a faster turn.")
        public static double FEED_POWER = 1.0;

        @KineticTunable(label = "Turn time POLLEN", units = "s", min = 0.1, max = 1.5, step = 0.01,
                description = "Nominal crank turn time with a POLLEN. Higher = waits longer for the S2 edge.")
        public static double TURN_POLLEN_S = 0.35; // VERIFY

        @KineticTunable(label = "Turn time NECTAR", units = "s", min = 0.1, max = 1.5, step = 0.01,
                description = "Nominal crank turn time with a NECTAR. Higher = waits longer for the S2 edge.")
        public static double TURN_NECTAR_S = 0.5; // VERIFY
    }

    /** Find the open stop and the sign before the clamped angle. */
    public static final class Escapement {
        private Escapement() {
        }

        @KineticTunable(label = "Open stop servo position", min = 0, max = 1, step = 0.001,
                description = "Servo position with the pads on the open stop. Higher = shifts both angles toward higher positions.", whileRunning = false)
        public static double OPEN_STOP_SERVO_POS = 0.5; // MEASURE

        @KineticTunable(label = "Servo sign", min = -1, max = 1, step = 2,
                description = "Servo direction from open toward clamped, +1 or -1. Flip it when the bench shows the pads moving the wrong way.", whileRunning = false)
        public static int SERVO_SIGN = 1; // VERIFY

        @KineticTunable(label = "Clamped angle", units = "deg", min = 6, max = 12.3, step = 0.1,
                description = "Pad angle when clamped, from the open stop. Higher = a firmer clamp.", whileRunning = false)
        public static double CLAMPED_DEG = 12.3; // VERIFY
    }

    /** Find STOW first; run the bench test before PULL_BENCH_PASSED. */
    public static final class Shovel {
        private Shovel() {
        }

        @KineticTunable(label = "STOW servo position", min = 0, max = 1, step = 0.001,
                description = "Servo position at the STOW contact. Higher = shifts every pose toward higher positions.", whileRunning = false)
        public static double STOW_SERVO_POS = 0.95; // MEASURE VERIFY

        @KineticTunable(label = "Feedback volts at STOW", units = "V", min = 0, max = 3.3, step = 0.001,
                description = "Feedback volts at the STOW contact (0 = not measured). Higher = maps a higher reading to STOW.", whileRunning = false)
        public static double FB_V_AT_STOW = 0.0; // MEASURE VERIFY

        @KineticTunable(label = "Feedback volts at INSERT", units = "V", min = 0, max = 3.3, step = 0.001,
                description = "Feedback volts at INSERT (0 = not measured). Higher = maps a higher reading to INSERT.", whileRunning = false)
        public static double FB_V_AT_INSERT = 0.0; // MEASURE

        @KineticTunable(label = "GATE alpha", units = "deg", min = 15, max = 60, step = 0.25,
                description = "Bail angle at GATE (the ball gate). Higher = the gate sits higher.", whileRunning = false)
        public static double GATE_ALPHA_DEG = 29.0; // VERIFY

        @KineticTunable(label = "DRAIN", units = "deg", min = 4, max = 13, step = 0.25,
                description = "DRAIN tilt from INSERT. Higher = a steeper tilt, balls roll sooner.")
        public static double DRAIN_DEG = 13.0; // VERIFY

        @KineticTunable(label = "Pull bench passed",
                description = "Set true only after the shovel bench test passes. false = FLOWER pulls refused under match lock.", whileRunning = false)
        public static boolean PULL_BENCH_PASSED = false; // MEASURE VERIFY
    }

    public static final class TeleOp {
        private TeleOp() {
        }

        @KineticTunable(label = "Stick deadband", min = 0, max = 0.3, step = 0.01,
                description = "Left-stick radial deadband. Higher = a bigger dead zone.")
        public static double STICK_DEADBAND = 0.05;

        @KineticTunable(label = "Turn scale", min = 0.1, max = 1, step = 0.05,
                description = "Scale on the shaped turn stick. Higher = a faster turn.")
        public static double TURN_SCALE = 0.9;

        @KineticTunable(label = "Speed: slow hold", min = 0.1, max = 1, step = 0.05,
                description = "Speed limit while slow is held. Higher = faster in slow mode.")
        public static double SPEED_SLOW_HOLD = 0.4;
    }

    /** Tip limits. The range tops are ceilings: never raise them. */
    public static final class DriveAccel {
        private DriveAccel() {
        }

        @KineticTunable(label = "Cap, lift down", units = "g", min = 0.05, max = 0.328, step = 0.002,
                description = "Acceleration and braking cap with the lift down. Higher = quicker, closer to tipping.")
        public static double CAP_LIFT_DOWN_G = 0.328;

        @KineticTunable(label = "Cap, lift up", units = "g", min = 0.05, max = 0.284, step = 0.002,
                description = "Acceleration and braking cap with the lift up. Higher = quicker, closer to tipping.")
        public static double CAP_LIFT_UP_G = 0.284;
    }

    /** Pedro path following. The gains apply when the follower is built (next INIT). */
    public static final class DrivePath {
        private DrivePath() {
        }

        @KineticTunable(label = "Heading kP", units = "power/rad", min = 0, max = 20, step = 0.01,
                description = "Path heading gain. Higher = a stronger turn correction.", whileRunning = false)
        public static double HEADING_KP = 4.363295253364479;

        @KineticTunable(label = "Forward kP (near)", units = "power/in", min = 0, max = 2, step = 0.001,
                description = "Path forward gain near the target. Higher = a stronger correction.", whileRunning = false)
        public static double FORWARD_KP_NEAR = 0.08109085448904974;

        @KineticTunable(label = "Strafe kP (near)", units = "power/in", min = 0, max = 2, step = 0.001,
                description = "Path sideways gain near the target. Higher = a stronger correction.", whileRunning = false)
        public static double STRAFE_KP_NEAR = 0.09700523207617369;

        @KineticTunable(label = "Leg settle time", units = "s", min = 0, max = 1, step = 0.01,
                description = "Time on target before a drive leg counts as arrived. Higher = a calmer stop, a slower leg.")
        public static double LEG_SETTLE_S = 0.10;
    }

    /** Camera and wall-laser trust. */
    public static final class Loc {
        private Loc() {
        }

        @KineticTunable(label = "Tag angle sigma", units = "deg", min = 0.01, max = 2, step = 0.01,
                description = "Per-tag image angle noise. Higher = trusts tag angles less.")
        public static double SIGMA_ANG_DEG = 0.1; // MEASURE

        @KineticTunable(label = "Max tag range", units = "m", min = 0.5, max = 6, step = 0.1,
                description = "Tags farther than this are ignored. Higher = uses farther tags.")
        public static double MAX_TAG_RANGE_M = 3.0;

        @KineticTunable(label = "Wall gain", units = "mm/V (front mm/mm)", min = 0, max = 2000, step = 0.0001,
                description = "Range per reading for each face (front, left, rear, right). Higher = longer ranges.", whileRunning = false)
        public static double[] WALL_GAIN = {1.0, 303.0303, 303.0303, 303.0303}; // MEASURE
    }

    public static final class World {
        private World() {
        }

        @KineticTunable(label = "Wall-beam robot range", units = "m", min = 0, max = 1.5, step = 0.05,
                description = "A wall laser reading up to this range can be a robot. 0 = off (until the lasers are calibrated).")
        public static double WALL_ROBOT_RANGE_M = 0.0; // MEASURE

        @KineticTunable(label = "Partner preset", min = 0, max = 7, step = 1,
                description = "Partner preset P0 to P7 (0 = unknown, the safe default).", whileRunning = false)
        public static int PARTNER_PRESET = 0;
    }

    /** Shot trims, after the shooter, hood, turret, and localization are tuned. */
    public static final class Shot {
        private Shot() {
        }

        @KineticTunable(label = "Preset hood", units = "deg", min = 46, max = 79, step = 0.5,
                description = "Hand-shot hood angle. Higher = a steeper shot.")
        public static double PRESET_HOOD_DEG = 60.0;

        @KineticTunable(label = "Preset wheel, POLLEN", units = "rad/s", min = 50, max = 400, step = 1,
                description = "Hand-shot main-shaft speed for POLLEN. Higher = a longer shot.")
        public static double PRESET_POLLEN_WHEEL_RAD_PER_S = 237.0;

        @KineticTunable(label = "Preset wheel, NECTAR", units = "rad/s", min = 50, max = 400, step = 1,
                description = "Hand-shot main-shaft speed for NECTAR. Higher = a longer shot.")
        public static double PRESET_NECTAR_WHEEL_RAD_PER_S = 246.0;

        @KineticTunable(label = "Exit speed ratio, POLLEN", min = 0.5, max = 1.0, step = 0.001,
                description = "POLLEN exit speed over wheel surface speed. If shots land long, raise it.")
        public static double ETA0_POLLEN = 0.758; // MEASURE

        @KineticTunable(label = "Exit speed ratio, NECTAR", min = 0.5, max = 1.0, step = 0.001,
                description = "NECTAR exit speed over wheel surface speed. If shots land long, raise it.")
        public static double ETA0_NECTAR = 0.730; // MEASURE

        @KineticTunable(label = "Launch angle offset, POLLEN", units = "deg", min = -5, max = 5, step = 0.05,
                description = "POLLEN launch angle minus the hood's geometric angle. Higher = the ball leaves steeper.")
        public static double DALPHA_POLLEN_DEG = 0.0; // MEASURE

        @KineticTunable(label = "Launch angle offset, NECTAR", units = "deg", min = -5, max = 5, step = 0.05,
                description = "NECTAR launch angle minus the hood's geometric angle. Higher = the ball leaves steeper.")
        public static double DALPHA_NECTAR_DEG = 0.0; // MEASURE

        @KineticTunable(label = "Turret azimuth offset", units = "deg", min = -5, max = 5, step = 0.05,
                description = "Turns every shot. Higher = shots go more counter-clockwise.")
        public static double DPSI_DEG = 0.0; // MEASURE

        @KineticTunable(label = "Command to release, POLLEN", units = "s", min = 0.02, max = 0.4, step = 0.005,
                description = "POLLEN time from the gate command to release, lift down. Higher = more lead for motion.")
        public static double CMD_TO_RELEASE_POLLEN_S = 0.15; // MEASURE

        @KineticTunable(label = "Command to release, NECTAR", units = "s", min = 0.02, max = 0.4, step = 0.005,
                description = "NECTAR time from the gate command to release, lift down. Higher = more lead for motion.")
        public static double CMD_TO_RELEASE_NECTAR_S = 0.15; // MEASURE

        @KineticTunable(label = "Calibration stage", min = 0, max = 4, step = 1,
                description = "Shot calibration stage reached, 0 (C0) to 4 (C4). AUTO_SCORE and AUTO fire from 2 (C2).", whileRunning = false)
        public static int CAL_STAGE = 0; // MEASURE

        @KineticTunable(label = "Auto-fire min P", min = 0, max = 1, step = 0.01,
                description = "AUTO_SCORE fires at or above this P(make). Higher = fires less often, surer.")
        public static double AUTO_FIRE_MIN_P = 0.70;

        @KineticTunable(label = "Wheel speed spread", min = 0, max = 0.05, step = 0.001,
                description = "Least share of error assumed in the measured wheel speed. Higher = fires less often.")
        public static double SIGMA_WHEEL_REL = 0.01; // MEASURE

        @KineticTunable(label = "Extra spread, sideways", units = "m", min = 0, max = 0.1, step = 0.001,
                description = "Sideways spread at the CELL that the other terms do not explain. Higher = fires less often.")
        public static double SIGMA_MODEL_LAT_M = 0.020; // MEASURE

        @KineticTunable(label = "Extra spread, height", units = "m", min = 0, max = 0.1, step = 0.001,
                description = "Height spread at the CELL that the other terms do not explain. Higher = fires less often.")
        public static double SIGMA_MODEL_VERT_M = 0.030; // MEASURE
    }

    public static final class Autonomy {
        private Autonomy() {
        }

        @KineticTunable(label = "Autonomous TeleOp",
                description = "true = the AUTONOMOUS mode is offered in INIT; false = hidden.", whileRunning = false)
        public static boolean ENABLED = false;
    }

    /** Switches that turn a broken mechanism off. All false for a match. */
    public static final class Pit {
        private Pit() {
        }

        @KineticTunable(label = "Disable lift",
                description = "Lift off (held down, no power). false = normal; true = off.", whileRunning = false)
        public static boolean DISABLE_LIFT = false;

        @KineticTunable(label = "Disable shovel",
                description = "Shovel limp at STOW, every FLOWER pull refused. false = normal; true = off.", whileRunning = false)
        public static boolean DISABLE_SHOVEL = false;

        @KineticTunable(label = "Disable webcam",
                description = "Webcam checks off (the NECTAR guards refuse instead). false = normal; true = off.", whileRunning = false)
        public static boolean DISABLE_WEBCAM = false;

        @KineticTunable(label = "Disable forced park",
                description = "Endgame cue only, no takeover. false = normal; true = cue only.", whileRunning = false)
        public static boolean DISABLE_FORCED_PARK = false;

        @KineticTunable(label = "Disable intake",
                description = "Intake roller off. false = normal; true = off.", whileRunning = false)
        public static boolean DISABLE_INTAKE = false;

        @KineticTunable(label = "Disable indexer",
                description = "Indexer and gate off (no feeding). false = normal; true = off.", whileRunning = false)
        public static boolean DISABLE_INDEXER = false;

        @KineticTunable(label = "Disable shooter",
                description = "Flywheel off (no shots). false = normal; true = off.", whileRunning = false)
        public static boolean DISABLE_SHOOTER = false;

        @KineticTunable(label = "Disable turret",
                description = "Turret at zero power (shots refused). false = normal; true = off.", whileRunning = false)
        public static boolean DISABLE_TURRET = false;

        @KineticTunable(label = "Disable hood",
                description = "Hood held at stow (shots refused). false = normal; true = off.", whileRunning = false)
        public static boolean DISABLE_HOOD = false;

        @KineticTunable(label = "Disable FLOWER check",
                description = "Camera FLOWER check off, for yellow FLOWER pipes. Holding LT 1 s in INIT also flips it. false = normal; true = off.", whileRunning = false)
        public static boolean DISABLE_FLOWER_CHECK = false;
    }

    /** Kinetic's built-in tests, read once at startup by {@code kinetic/KineticSetup}. */
    public static final class KineticTests {
        private KineticTests() {
        }

        /** Output cap of Kinetic's mechanism tests. */
        public static final double MAX_POWER = 1.0;
        /** true = a test runs only while its button is held. */
        public static final boolean REQUIRE_HOLD = false;
    }
}
