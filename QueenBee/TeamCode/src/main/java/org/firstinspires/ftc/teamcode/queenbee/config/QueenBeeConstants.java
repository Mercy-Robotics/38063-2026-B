// STUDENTS tune this file. Every number is a design estimate from concepts/concept-H.md and proposal/h/spec-*.md
// (2026-12-09). Nothing is built or tested yet: [VERIFY] = measure on the robot, [TUNE] = set on the bench.
package org.firstinspires.ftc.teamcode.queenbee.config;

/**
 * Queen Bee (concept H) constants, one nested class per subsystem. Pure Java: the logic classes and the unit tests read these
 * fields directly. {@code public static} non-final fields are meant to be tuned (Kinetic can register this class as tunables
 * once its library is installed); {@code static final} fields are geometry or rules that must not change at run time.
 * <p>
 * Robot frame (mm): origin on the floor at the footprint center, +x forward (intake), +y left, +z up.
 * Field frame (in): Pedro, 0 to 144, RED frame (see {@code logic.field.Alliance}).
 */
public final class QueenBeeConstants {
    private QueenBeeConstants() {
    }

    /** Whole-robot numbers (concept-H.md section 1). */
    public static final class Robot {
        private Robot() {
        }

        /** Start footprint, shield faces at +/-226 mm. */
        public static final double WIDTH_MM = 452.0;
        public static final double LENGTH_MM = 452.0;
        public static final double WIDTH_IN = WIDTH_MM / 25.4;
        public static final double LENGTH_IN = LENGTH_MM / 25.4;
        /** Center to the front shield face (mm). */
        public static final double FRONT_EXTENT_MM = 226.0;
        /** In play with the FLOWER tool on its far stop (R105 limit 609.6 mm): 602.3 mm. */
        public static final double MAX_LENGTH_MM = 602.3;
        /**
         * Rule 23: the approved mass ceiling (kg). It is a limit, not the build plan: the plan must keep a 10 percent reserve under
         * it ({@link #MASS_BUDGET_KG}). The per-module mass table lives in bom/ (BOM.md, "Est. mass" column) [VERIFY: weigh].
         */
        public static final double MASS_LIMIT_KG = 17.1;
        /** Rule 23: build target with the 10 percent reserve, 15.39 kg. */
        public static final double MASS_BUDGET_KG = MASS_LIMIT_KG * 0.9;
    }

    /** Driver feel (team TeleOp values). */
    public static final class Driving {
        private Driving() {
        }

        /** A trigger counts as pressed past this travel (team Driving.TRIGGER_THRESHOLD). */
        public static double TRIGGER_THRESHOLD = 0.3;
        /** LB held: drive and turn scale (team Driving.SLOW_MODE_SCALE). */
        public static double SLOW_MODE_SCALE = 0.4;
        /** Start field-centric (Menu switches). */
        public static boolean FIELD_CENTRIC_START = true;
        /** Hold View this long to set the field heading (s). */
        public static double HEADING_RESET_HOLD_SEC = 0.5;
        /** A hard left-stick push (over this for {@link #ASSIST_CANCEL_SEC}) cancels any assist. */
        public static double ASSIST_CANCEL_STICK = 0.6;
        public static double ASSIST_CANCEL_SEC = 0.15;
    }

    /** Drive base: B's printed parallel-plate mecanum, goBILDA 5203 312 rpm, 104 mm GripForce wheels. */
    public static final class Drive {
        private Drive() {
        }

        /** Wheel diameter (mm) [VERIFY SKU]. */
        public static final double WHEEL_DIAMETER_MM = 104.0;
        /** Wheelbase 225 mm (x +65 and -160), track 376 mm. */
        public static final double WHEELBASE_MM = 225.0;
        public static final double TRACK_MM = 376.0;
        /** Planning top speed (m/s) and the raised-lift path limit (0.28 g). */
        public static double MAX_SPEED_MPS = 1.4;
        /** "Still" for lift moves and the FLOWER post: under 0.3 m/s (concept-H.md 4 and 5). */
        public static double STILL_SPEED_MPS = 0.3;
        /** While the lift is raised the sticks are scaled by this (safe choice, see README). [TUNE] */
        public static double RAISED_DRIVE_SCALE = 0.5;
        /** Pinpoint pod offsets (mm) from the tracking point [VERIFY in CAD]. */
        public static double PINPOINT_X_POD_OFFSET_MM = -84.0;
        public static double PINPOINT_Y_POD_OFFSET_MM = -168.0;
        /** Auto go-to-pose gains (placeholder until Pedro is tuned). [TUNE] */
        public static double GOTO_KP_PER_IN = 0.06;
        public static double GOTO_KP_PER_RAD = 1.2;
        public static double GOTO_MAX_POWER = 0.6;
        public static double GOTO_TOLERANCE_IN = 1.0;
        public static double GOTO_TOLERANCE_DEG = 3.0;
    }

    /**
     * TeleOp acceleration and braking cap (decision 11, old-biobuzz-review M4): the commanded chassis velocity is slew-limited
     * so neither speeding up nor braking asks for more than the cap, which is the tip limit divided by 1.25 (0.56 g lift down,
     * 0.45 g lift up [calc]). The cap is interpolated linearly with the lift height ({@code logic.drive.AccelLimiter}).
     */
    public static final class DriveAccel {
        private DriveAccel() {
        }

        /** Turn the cap off (false) only on the bench. */
        public static boolean ENABLED = true;
        /** Cap with the lift on its lower stop (g). [TUNE: confirm on the bench with the built robot] */
        public static double CAP_LIFT_DOWN_G = 0.45;
        /** Cap with the lift fully raised (g). [TUNE] */
        public static double CAP_LIFT_UP_G = 0.36;
        /**
         * Chassis speed at full drive power (m/s), to turn a power step into an acceleration. 312 rpm on 104 mm wheels is 1.70
         * m/s free; loaded about 1.5 [VERIFY: measure]. The allowed power step is cap x g x dt / this, so a value that is too LOW
         * allows more acceleration than the cap; err high.
         */
        public static double FULL_POWER_SPEED_MPS = 1.6;
        /**
         * Braking cap (g) with the lift down and fully raised: used when the commanded field velocity shrinks (letting go of the
         * sticks, slowing, reversing). Same as the acceleration cap by default. [TUNE with the driver]
         */
        public static double BRAKE_CAP_LIFT_DOWN_G = 0.45;
        public static double BRAKE_CAP_LIFT_UP_G = 0.36;
        /** Turn command slew (power per second); 0 or less turns the turn slew off. [TUNE] */
        public static double TURN_SLEW_PER_SEC = 4.0;
        /** A loop longer than this (s) is treated as this long, so a stalled loop never allows a big step. */
        public static double MAX_DT_SEC = 0.1;
        /** Standard gravity (m/s^2). */
        public static final double G_MPS2 = 9.80665;
    }

    /** Intake: 96 mm floating roller, mecanum ends, vectoring wheels on one 5203 5.2:1 (concept-H.md 2.2). */
    public static final class Intake {
        private Intake() {
        }

        public static double ROLLER_POWER = 1.0;
        /** A held: roller backward (ball out). */
        public static double ROLLER_REVERSE_POWER = -0.8;
        /** X held: intake backward slowly so a pocket ball rolls out gently (G405). */
        public static double GENTLE_REVERSE_POWER = -0.4;
        /** S1 last-line reject: intake-only reverse at limited power, about 1 m/s ball speed (G405). [TUNE] */
        public static double REJECT_REVERSE_POWER = -0.45;
        /** Reject ends on this timeout (never on "S1 clears"). */
        public static double REJECT_SEC = 0.5;
        /** FULL: intake-only reverse pulse with the visor open (skipped for NNNN and NNNP). */
        public static double FULL_PULSE_SEC = 0.2;
        public static double FULL_PULSE_POWER = -0.5;
        /** Hold power that keeps a 4th ball under the roller still (NNNN, NNNP). [TUNE] */
        public static double HOLD_POWER = 0.08;
        /** Closing at 4 waits until the roller current is under this and this long since the last pickup. [TUNE] */
        public static double CLOSE_MAX_CURRENT_A = 2.5;
        public static double CLOSE_AFTER_PICKUP_SEC = 0.25;
        /** Intake jam: over-current held this long (s), then reverse this long. */
        public static double JAM_OVERCURRENT_SEC = 0.15;
        public static double JAM_REVERSE_SEC = 0.25;
        /** Over-current alert threshold (A) [TUNE]. */
        public static double OVERCURRENT_A = 6.0;
        /** FLOWER mouth case: run the intake this long. */
        public static double MOUTH_RUN_SEC = 0.3;
    }

    /** Visor: one rigid frame on an Axon MINI MK2 with feedback (ports: HardwareNames.PORTS). */
    public static final class Visor {
        private Visor() {
        }

        /**
         * Servo positions for the three heights [VERIFY with the linkage]. Bottom edge z 3 / 80 / 118 mm. Every write is clamped to
         * {@link #VISOR_MIN_POS} to {@link #VISOR_MAX_POS} ({@code logic.control.SoftLimits}).
         */
        public static double CLOSED_POS = 0.15;
        public static double FLOWER_POS = 0.50;
        public static double OPEN_POS = 0.85;
        /** Soft limits (rule 20): servo positions just inside the linkage's printed stops [VERIFY on the linkage]. Not tunable. */
        public static final double VISOR_MIN_POS = 0.12;
        public static final double VISOR_MAX_POS = 0.88;
        /** Feedback angle (deg) expected at each height [VERIFY], and the tolerance. */
        public static double CLOSED_DEG = 54.0;
        public static double FLOWER_DEG = 180.0;
        public static double OPEN_DEG = 306.0;
        public static double TOLERANCE_DEG = 6.0;
        /** Judged moved after this long even without feedback (fallback only). */
        public static double MOVE_SEC = 0.15;
        /** S3 second visor-closed check (mm). */
        public static double S3_CLOSED_MIN_MM = 95.0;
        public static double S3_CLOSED_MAX_MM = 106.0;
    }

    /** Indexer: one 5203 3.7:1 (5203-2402-0003, 1,620 rpm; L1, L2, E, pinch C, kicker), gate 25-4 servo with the rocker escapement. */
    public static final class Indexer {
        private Indexer() {
        }

        public static double FORWARD_POWER = 0.9;
        public static double REVERSE_POWER = -0.6;
        /** Y held: indexer backward (jam). Never above Controls.UNJAM_MAX_POWER. */
        public static double UNJAM_POWER = -0.45;
        /**
         * One ball length on the indexer encoder (ticks) [VERIFY on the bench]. 3.7:1 (5203-2402-0003) = 103.8 ticks per output
         * turn [VERIFY], so the old 13.7:1 estimate of 160 scales to 43.
         */
        public static double BALL_LENGTH_TICKS = 43.0;
        /** Gate servo: closed and open (finger slides 68 mm) [VERIFY]. Clamped to the gate soft limits below. */
        public static double GATE_CLOSED_POS = 0.10;
        public static double GATE_OPEN_POS = 0.62;
        /** Soft limits (rule 20): servo positions just inside the 68 mm finger slide's ends [VERIFY on the slider]. Not tunable. */
        public static final double GATE_MIN_POS = 0.08;
        public static final double GATE_MAX_POS = 0.64;
        /** Gate open time per ball, then the window to collect the shot events (s). */
        public static double GATE_OPEN_SEC = 0.12;
        public static double SHOT_WINDOW_SEC = 0.30;
        public static double SHOT_WINDOW_LATE_SEC = 0.50;
        /** P1 still staged this long after the gate opened: misfeed. */
        public static double MISFEED_SEC = 0.20;
        /** Jam rule: P1 empty this long with the indexer running and held of 1 or more. */
        public static double JAM_P1_EMPTY_SEC = 0.6;
        /** Unjam cycles before the purge check. */
        public static int UNJAM_CYCLES = 2;
        public static double UNJAM_REVERSE_SEC = 0.25;
        public static double UNJAM_FORWARD_SEC = 0.4;
        /** Purge check length (s). */
        public static double PURGE_SEC = 1.0;
        /**
         * Purge check currents (A): the no-load baselines of the intake and indexer motors with an empty robot, and the margin a
         * reading may rise above them. Measure them on the bench with an empty robot [VERIFY]. A reading above baseline plus
         * margin, or no reading at all, fails the purge (a ball wedged and slipping in the lane loads the motor).
         */
        public static double PURGE_INTAKE_BASELINE_A = 1.0;
        public static double PURGE_INDEXER_BASELINE_A = 0.8;
        public static double PURGE_CURRENT_MARGIN_A = 0.6;
        /** Current readings in the first part of the purge are skipped (motor start-up). [TUNE] */
        public static double PURGE_CURRENT_SKIP_SEC = 0.25;
        /** Indexer over-current alert (A), for the re-anchor settle check. [TUNE] */
        public static double OVERCURRENT_A = 5.0;
    }

    /** Ball count (G407) and type (S1). */
    public static final class Count {
        private Count() {
        }

        /** G407: never CONTROL more than 4 balls. */
        public static final int MAX_BALLS = 4;
        /** Clamp for the held count. */
        public static final int HELD_CLAMP = 5;
        /** A FLOWER token or a return token that no S1 edge used within this long (s). */
        public static double TOKEN_TIMEOUT_SEC = 1.0;
        /** S1 on below this proximity distance (mm), off above the second value (hysteresis). [TUNE] */
        public static double S1_ON_MM = 30.0;
        public static double S1_OFF_MM = 45.0;
        public static double S1_DEBOUNCE_SEC = 0.015;
        /** S1 steady "on" this long with the indexer commanded forward: a ball rests at S1, so 4 are held. */
        public static double S1_REST_SEC = 0.3;
        /** Unclear hue: reject as opponent (costs at most one own ball, never a G408). */
        public static boolean REJECT_UNCLEAR = true;
        /**
         * The intake roller at this power or more feeds a ball over S1 even while the indexer is stopped, so that S1 edge counts.
         * Must stay above {@code Intake.HOLD_POWER}. [TUNE]
         */
        public static double FEED_MIN_ROLLER_POWER = 0.3;
        /**
         * Single-ball S1 pass length in L1 encoder travel (indexer ticks), per type. Bench-measured [VERIFY]. Scaled from the old
         * 13.7:1 estimates (160 and 205) to the 3.7:1 motor's 103.8 ticks per output turn.
         */
        public static double PASS_LEN_POLLEN_TICKS = 43.0;
        public static double PASS_LEN_NECTAR_TICKS = 55.0;
        /** A pass longer than this many single-ball lengths is two touching balls: +1 at the falling edge (sensors.md rule 4). */
        public static double DOUBLE_PASS_FACTOR = 1.5;
        /** Re-anchor rule 1: P1 full and steady this long, gate closed, no over-current, held 0: held becomes 1. */
        public static double REANCHOR_SETTLE_SEC = 0.6;
        /** S3 reads a ball in the left pocket below this (mm), clear above the second value. GARDEN only. [VERIFY on the bench] */
        public static double S3_POCKET_ON_MM = 90.0;
        public static double S3_POCKET_OFF_MM = 100.0;
        /** A pocket entry S1 has not counted within this long stops counting early (S1 still counts it when it comes). */
        public static double POCKET_EARLY_SEC = 3.0;
        /** The AUTO count is carried into TeleOp only if TeleOp INIT starts within this long of AUTO STOP. [TUNE] */
        public static double HANDOFF_MAX_SEC = 120.0;
    }

    /** S1 color thresholds (REV Color Sensor V3, hue in degrees). [TUNE on the bench with real balls] */
    public static final class BallColor {
        private BallColor() {
        }

        /** POLLEN is yellow (am-5851). */
        public static double YELLOW_HUE_MIN = 40.0;
        public static double YELLOW_HUE_MAX = 90.0;
        /** Red NECTAR hue wraps 0 (am-5852 red). */
        public static double RED_HUE_MAX = 20.0;
        public static double RED_HUE_MIN_WRAP = 335.0;
        /** Blue NECTAR (am-5852 blue). */
        public static double BLUE_HUE_MIN = 190.0;
        public static double BLUE_HUE_MAX = 250.0;
        /** Below this saturation the hue is unclear. */
        public static double MIN_SATURATION = 0.25;
    }

    /** Lift: B's Viper-Slide rails, 150 mm, 5203 13.7:1 on a 16T HTD5 belt. */
    public static final class Lift {
        private Lift() {
        }

        /** 384.5 ticks per output turn / 80 mm per turn = 4.8 ticks per mm [VERIFY]. */
        public static double TICKS_PER_MM = 4.8;
        /** Travel between the printed hard stops (R105). */
        public static final double TRAVEL_MM = 150.0;
        /** Soft limits (rule 20): every target is clamped to 0 to SOFT_MAX_MM, and no upward power is given at or above it. */
        public static final double SOFT_MIN_MM = 0.0;
        public static final double SOFT_MAX_MM = TRAVEL_MM - 4.0;
        public static double DOWN_MM = 0.0;
        /** Raised height. Requests are clamped to {@link #SOFT_MAX_MM}, so the lift never drives into its top stop. */
        public static double UP_MM = SOFT_MAX_MM;
        /** At target within this (mm); "down" and "raised" for the shot table within the same band. */
        public static double TOLERANCE_MM = 4.0;
        public static double KP_PER_MM = 0.02;
        /** Spring-balanced (90%): a small up bias. [TUNE] */
        public static double KG = 0.04;
        public static double MAX_POWER = 0.9;
        /**
         * Hard-stop homing (rule 20, no switches): drive down slowly; once {@link #HOME_SPINUP_SEC} has passed, an encoder speed
         * under {@link #HOME_STALL_TICKS_PER_SEC} held for {@link #HOME_STALL_SEC} is the lower stop, and the zero is set there.
         * No stall within {@link #HOME_TIMEOUT_SEC} is a FAULT.
         */
        public static double HOME_POWER = -0.2;
        public static double HOME_STALL_TICKS_PER_SEC = 5.0;
        public static double HOME_STALL_SEC = 0.3;
        /** Start-up grace: no stall is declared this soon after the homing starts (the motor is still starting). */
        public static double HOME_SPINUP_SEC = 0.2;
        public static double HOME_TIMEOUT_SEC = 3.0;
        /** A zero carried from the last OpMode is kept only if it puts the lift within this of its lower stop (mm). */
        public static double CARRY_TOLERANCE_MM = 6.0;
        /** Encoder check: this much power or more held this long with under {@link #MOTION_MIN_TICKS} of travel is a FAULT. */
        public static double MOTION_CHECK_POWER = 0.3;
        public static double MOTION_CHECK_SEC = 0.6;
        public static double MOTION_MIN_TICKS = 3.0;
        /** Wait this long after a lift move before spinning up the flywheel (brownout stagger). */
        public static double SPINUP_STAGGER_SEC = 0.2;
        /** A stick push over this while raised lowers the lift (if the sheds are clear). [TUNE] */
        public static double LOWER_ON_STICK = 0.7;
        /** A hard brake lowers the lift: the sticks drop under {@link #BRAKE_STICK} while the robot moves faster than this (m/s). [TUNE] */
        public static double BRAKE_SPEED_MPS = 0.5;
        public static double BRAKE_STICK = 0.15;
    }

    /** Turret: goBILDA gear-driven turret, two 25-4 continuous servos, REV Through Bore on a 64T gear. */
    public static final class Turret {
        private Turret() {
        }

        /** 8192 counts x 176 / 64 = 22,528 counts per turret turn (0.016 deg per count). */
        public static final double COUNTS_PER_REV = 22528.0;
        /**
         * Floating stop ring at +/-200 deg; soft limits +/-190; idle tracking +/-185. The limits in use never exceed
         * HARD_LIMIT_DEG - SOFT_MARGIN_DEG, whatever SOFT_LIMIT_DEG and IDLE_LIMIT_DEG are tuned to ({@code TurretWrap.softLimit()}).
         */
        public static final double HARD_LIMIT_DEG = 200.0;
        /** The soft limit always stays at least this far inside the hard stop (deg). Not tunable. */
        public static final double SOFT_MARGIN_DEG = 10.0;
        public static double SOFT_LIMIT_DEG = 190.0;
        public static double IDLE_LIMIT_DEG = 185.0;
        /** A target change bigger than this is a "flip" (no fire until settled). */
        public static double FLIP_DEG = 90.0;
        /** Fire gate: within this of the bearing. */
        public static double AIM_TOLERANCE_DEG = 2.0;
        /** CR-servo PD (power per deg) plus static friction. [TUNE] */
        public static double KP = 0.02;
        public static double KD = 0.0006;
        public static double KS = 0.06;
        public static double MAX_POWER = 1.0;
        /*
         * Zeroing (decision 16, 2026-12-09): no potentiometer and no homing move in AUTO INIT. Before the match the team turns
         * the turret by hand against ONE hard stop, the ZERO stop (called the left stop in the code: the floating shoe on the
         * -200 deg end wall, HOME_STOP_DEG; turning toward -200 is clockwise seen from above [VERIFY with ENCODER_SIGN on the
         * robot]; label that stop shoe ZERO on the robot), and INIT zeros the encoder there with no motion
         * (TurretZero.setByHandAtStop). The pre-match checklist line PREMATCH_CHECK says so on the Driver Station. The stall homing below is kept only as the driver's fallback in TeleOp
         * (MANUAL, hold D-pad left 1 s), never started by itself.
         *
         * Stall homing (rule 20: no zero switch). logic.turret.TurretHoming: a short probe proves the Through Bore moves, then
         * the turret drives slowly into its negative stop ring; a stall seen on the Through Bore is the stop, the zero is set to
         * HOME_STOP_DEG there, and the turret backs off to HOME_STOP_DEG + HOME_BACKOFF_DEG (inside the soft limit).
         */
        /** The pre-match checklist line (Driver Station INIT telemetry and the README). */
        public static final String PREMATCH_CHECK = "Turret turned fully clockwise (seen from above) onto its marked ZERO stop?";
        /**
         * In play, a stall that is not a homing (power at least this with the Through Bore under HOME_STALL_DEG_PER_SEC for
         * STALL_WATCH_SEC) means the turret hit something, possibly a stop because the hand zero was wrong: the Driver Station
         * shows a warning to re-home, turret power is cut to 0, and auto-fire is blocked until a re-home. Measured as total
         * travel under STALL_WATCH_MIN_MOVE_DEG over STALL_WATCH_SEC (not a per-loop speed). [TUNE]
         */
        public static double STALL_WATCH_POWER = 0.3;
        public static double STALL_WATCH_SEC = 0.4;
        public static double STALL_WATCH_MIN_MOVE_DEG = 1.0;
        /**
         * Speed taper near the soft limits (concept-H.md 5): within TAPER_ZONE_DEG of a soft limit a command toward it is capped at
         * TAPER_MAX_POWER and cut while the turret already turns toward it faster than TAPER_MAX_DEG_PER_SEC. [TUNE: set
         * TAPER_MAX_POWER so the turret runs at about 90 deg/s]
         */
        public static double TAPER_ZONE_DEG = 30.0;
        public static double TAPER_MAX_DEG_PER_SEC = 90.0;
        public static double TAPER_MAX_POWER = 0.35;
        /** Homing power (0 to 1, both servos). Slow. [TUNE] */
        public static double HOME_POWER = 0.15;
        /** Stall: Through Bore speed under this (deg/s) held for {@link #HOME_STALL_SEC}. */
        public static double HOME_STALL_DEG_PER_SEC = 2.0;
        public static double HOME_STALL_SEC = 0.3;
        /** Start-up grace (s): no stall is declared this soon after the seek starts. */
        public static double HOME_SPINUP_SEC = 0.3;
        /** Probe: the Through Bore must move this far (deg) within HOME_SPINUP_SEC + HOME_MOVE_MARGIN_SEC, or it is a FAULT. */
        public static double HOME_PROBE_DEG = 3.0;
        public static double HOME_MOVE_MARGIN_SEC = 0.5;
        /** No stall within this (s) after the seek starts is a FAULT. Covers a full 400 deg slow sweep. [TUNE] */
        public static double HOME_TIMEOUT_SEC = 12.0;
        /**
         * True turret angle at the left (negative) stop, where the shoe sits on the -200 deg end wall (deg): -HARD_LIMIT_DEG plus the
         * measured stop offset (the TPU face preload; 0 until measured) [VERIFY in CAD and on the robot]. The hand zero and the
         * stall homing both use it. Not tunable at run time.
         */
        public static final double HOME_STOP_OFFSET_DEG = 0.0;
        public static final double HOME_STOP_DEG = -HARD_LIMIT_DEG + HOME_STOP_OFFSET_DEG;
        /** After the zero, back off this far from the stop (deg); the target is clamped inside the soft limit. */
        public static double HOME_BACKOFF_DEG = 15.0;
        /** A driver re-home that finds the stop more than this (deg) from the hand zero shows a warning. */
        public static double HOME_INIT_MISMATCH_DEG = 2.0;
        /** The shot leaves the turret rearward at turret 0 (stowed pose: shooting rearward). */
        public static double SHOT_FORWARD_AT_ZERO_DEG = 180.0;
        /** Encoder direction (+1 or -1) [VERIFY]. */
        public static int ENCODER_SIGN = 1;
    }

    /** Hood: Axon MINI MK2 on a 4:1 sector, 45 to 80 deg between printed stops. */
    public static final class Hood {
        private Hood() {
        }

        /** Printed hard stops (deg). */
        public static final double MIN_DEG = 45.0;
        public static final double MAX_DEG = 80.0;
        /** Soft limits (rule 20): every shot command stays this far inside the stops, so the Axon never stalls on one. */
        public static final double SOFT_MIN_DEG = 45.5;
        public static final double SOFT_MAX_DEG = 79.5;
        /** Stow pose (R103: rests on the 80 deg stop). The one documented exception to the hood soft limits: stow seats on the stop. */
        public static final double STOW_DEG = 80.0;
        /** Servo position at 45 and at 80 deg [VERIFY]. 35 deg of hood = 140 deg of servo. */
        public static double POS_AT_45 = 0.89;
        public static double POS_AT_80 = 0.11;
        /** Feedback angle (servo deg) at 45 and 80 [VERIFY]. */
        public static double FB_DEG_AT_45 = 320.0;
        public static double FB_DEG_AT_80 = 40.0;
        /** Fire gate: hood within this (deg). */
        public static double TOLERANCE_DEG = 1.0;
    }

    /** Shooter: one 5203 1:1 flywheel motor, belted top roller at a 0.900 surface ratio. */
    public static final class Shooter {
        private Shooter() {
        }

        /** 28 counts per main-shaft turn (5203 1:1). */
        public static final double TICKS_PER_REV = 28.0;
        /** Fire gates: within 2% (POLLEN) or 3% (NECTAR) of the target. */
        public static double READY_BAND_POLLEN = 0.02;
        public static double READY_BAND_NECTAR = 0.03;
        /** Wait at least this long in band after a NECTAR shot (recovery 0.15 to 0.3 s). */
        public static double NECTAR_RECOVERY_SEC = 0.15;
        /** After a POLLEN shot (POLLEN to POLLEN about 0.1 s). */
        public static double POLLEN_RECOVERY_SEC = 0.05;
        /** With one unconfirmed ball, the flywheel must be steady this long. */
        public static double STEADY_SEC = 0.2;
        /** Idle speed whenever a ball is held (rpm). */
        public static double IDLE_RPM = 1500.0;
        /** Speed window for the estimate (s). 100 ms resolves 0.9% at 2,450 rpm. */
        public static double SPEED_WINDOW_SEC = 0.1;
        /** Feedforward (power per rpm at 12 V) and P (power per rpm). [TUNE] */
        public static double KV = 1.0 / 5800.0;
        public static double KS = 0.03;
        public static double KP = 0.0006;
        public static double NOMINAL_VOLTS = 12.0;
        /** Fire gate: the robot under this speed (m/s). [TUNE] */
        public static double FIRE_MAX_SPEED_MPS = 0.5;
        /** B held: flywheel backward (jam). */
        public static double UNJAM_POWER = -0.4;
        /** Dip detection: speed below (1 - k) x the pre-gate speed for 2 samples. */
        public static double DIP_FRACTION_POLLEN = 0.04;
        public static double DIP_FRACTION_NECTAR = 0.06;
        /** Manual mode range steps (in) for D-pad up and down. */
        public static double MANUAL_RANGE_IN = 60.0;
        public static double MANUAL_RANGE_STEP_IN = 20.0;

        /*
         * Shot tables (model numbers from spec-shooter.md section 10; fill them from bench shots).
         * Rows: {range in, hood deg, rpm}. Exit speed = 0.80 x main surface speed [VERIFY].
         * Encoder ticks/s = rpm x 28 / 60.
         */
        /** POLLEN, lift down (release z 425 to 446). The Kinetic Shot table widget picks SHOT_TABLE first. */
        public static double[][] SHOT_TABLE = {
                {40, 70, 1717},
                {60, 63, 1845},
                {80, 59, 1993},
                {100, 55, 2143},
                {120, 52, 2297},
                {140, 49, 2454},
        };
        /** POLLEN, lift raised (release z 577 to 597). */
        public static double[][] SHOT_TABLE_RAISED = {
                {40, 67, 1615},
                {60, 61, 1765},
                {80, 56, 1921},
                {100, 53, 2081},
                {120, 50, 2241},
                {140, 47, 2405},
        };
        /** NECTAR, lift down. */
        public static double[][] SHOT_TABLE_NECTAR = {
                {40, 70, 1713},
                {60, 63, 1840},
                {80, 59, 1987},
                {100, 55, 2136},
                {120, 52, 2288},
                {140, 49, 2444},
        };
        /** NECTAR, lift raised. */
        public static double[][] SHOT_TABLE_NECTAR_RAISED = {
                {40, 67, 1611},
                {60, 61, 1760},
                {80, 56, 1915},
                {100, 53, 2074},
                {120, 50, 2233},
                {140, 47, 2395},
        };
    }

    /**
     * FLOWER tool: stationary swing-rake v2.1 (concept-H.md section 4). Swing angle b in deg: 0 = far stop, 29.60 = pull end,
     * 28.60 = relief, 35.14 = stow. Servo 1 swings; servo 2 drives the bolt and post.
     */
    public static final class Flower {
        private Flower() {
        }

        public static final double FAR_STOP_DEG = 0.0;
        /**
         * Command a small preload into the far stop (the documented hard-stop seating exception to the swing soft limits). Every swing
         * command is clamped to FAR_STOP_DEG - MAX_PRELOAD_DEG up to STOW_DEG ({@code SoftLimits.flowerSwingDeg}).
         */
        public static double FAR_STOP_CMD_DEG = -0.3;
        /** The largest preload past the far stop any command may ask for (deg). Not tunable. */
        public static final double MAX_PRELOAD_DEG = 0.5;
        public static final double PULL_END_DEG = 29.60;
        public static final double RELIEF_DEG = 28.60;
        public static final double STOW_DEG = 35.14;
        /** Swing feedback within this of a target (deg). */
        public static double SWING_TOLERANCE_DEG = 0.5;
        /** Bolt feedback within this of a target (deg of servo). */
        public static double BOLT_TOLERANCE_DEG = 3.0;
        /** Swing servo position at b = 0 and b = 35.14 (direct on P1) [VERIFY]. */
        public static double SWING_POS_AT_0 = 0.30;
        public static double SWING_POS_AT_STOW = 0.42;
        /** Swing feedback (servo deg) at b = 0 and b = 35.14 [VERIFY]. */
        public static double SWING_FB_AT_0 = 108.0;
        public static double SWING_FB_AT_STOW = 151.2;
        /** Bolt servo: bolt in (spring follows), bolt out, post up (158 mm) [VERIFY]. */
        public static double BOLT_IN_POS = 0.20;
        public static double BOLT_OUT_POS = 0.38;
        public static double POST_UP_POS = 0.95;
        /** Soft limits (rule 20): drum positions just inside the bolt-in and post-up ends of the line travel [VERIFY]. Not tunable. */
        public static final double BOLT_MIN_POS = 0.18;
        public static final double BOLT_MAX_POS = 0.97;
        public static double BOLT_IN_FB_DEG = 72.0;
        public static double BOLT_OUT_FB_DEG = 136.0;
        public static double POST_UP_FB_DEG = 342.0;
        /** Cycle times (s): bolt in 0.10, pull 0.30, relief and bolt out 0.15, return 0.28. */
        public static double BOLT_IN_SEC = 0.10;
        public static double PULL_SEC = 0.30;
        public static double RELIEF_SEC = 0.03;
        public static double HANDOFF_SEC = 0.15;
        public static double RETURN_SEC = 0.28;
        /** Timeouts for the Axon confirmations (s). */
        public static double DEPLOY_TIMEOUT_SEC = 0.8;
        public static double SWING_OUT_TIMEOUT_SEC = 0.40;
        public static double STOW_TIMEOUT_SEC = 1.0;
        public static double VISOR_TIMEOUT_SEC = 0.6;
        public static double SEAT_TIMEOUT_SEC = 2.0;
        /** Deploy only within this of the seat (mm) and below Drive.STILL_SPEED_MPS. */
        public static double DEPLOY_MAX_DISTANCE_MM = 300.0;
        /** G410: pulls lock when this much match time is left (s). */
        public static double PULL_LOCK_SEC_LEFT = 60.0;
        /** S3 seat target (mm, median of 5) and tolerance [calibrate]. */
        public static double SEAT_TARGET_MM = 159.0;
        public static double SEAT_TOLERANCE_MM = 3.0;
        /** S3 CHECK bands (mm): POLLEN present 152 to 170; empty 190 or more; ball at the mouth 40 to 120. [bench] */
        public static double S3_PRESENT_MIN_MM = 152.0;
        public static double S3_PRESENT_MAX_MM = 170.0;
        public static double S3_EMPTY_MIN_MM = 190.0;
        public static double S3_MOUTH_MIN_MM = 40.0;
        public static double S3_MOUTH_MAX_MM = 120.0;
        /** A reading under S3_PRESENT_MIN_MM (and above the mouth band) is a short reading: NECTAR at the bottom, abort. */
        /** S3 settled: within this for this long. */
        public static double S3_SETTLE_MM = 4.0;
        public static double S3_SETTLE_SEC = 0.06;
        /** Ball follow during a pull: S3 under this by this fraction of the pull. */
        public static double FOLLOW_MAX_MM = 125.0;
        public static double FOLLOW_BY_FRACTION = 0.6;
        /** No-follow pulls retried before STOW. */
        public static int PULL_RETRIES = 1;
        /** Lag test: swing feedback more than this behind the profile (deg) = jam. [TUNE] */
        public static double LAG_JAM_DEG = 6.0;
        /** Robot pushed during the loop: more than this (mm, deg) = abort. */
        public static double PUSHED_MM = 3.0;
        public static double PUSHED_DEG = 0.5;
    }

    /** Sensor scales: S3 goBILDA analog laser [VERIFY datasheet scale], Axon feedback, S2 polarity. */
    public static final class Sensors {
        private Sensors() {
        }

        /** Analog laser: mm per volt and offset [VERIFY]. */
        public static double S3_MM_PER_VOLT = 1000.0 / 3.3;
        public static double S3_OFFSET_MM = 0.0;
        /** Axon analog feedback: 0 to 3.3 V over 360 deg [VERIFY]. */
        public static double AXON_VOLTS_FULL = 3.3;
        /** S2 break-beam: true when the beam is broken (ball staged). Flip if the receiver is active-low [VERIFY]. */
        public static boolean S2_BROKEN_IS_LOW = true;
    }

    /** Vision: Limelight 3A (AprilTags) and the front webcam (ball color). */
    public static final class Vision {
        private Vision() {
        }

        public static int LIMELIGHT_PIPELINE = 0;
        /** Results older than this are dropped (ms, the SDK's staleness: time since the hub received the result). */
        public static double MAX_STALENESS_MS = 100.0;
        /** Webcam: opponent NECTAR predicted within this of the mouth closes the visor (mm). */
        public static double OPPONENT_GUARD_MM = 600.0;

        /*
         * Limelight 3A mount: option B, ON THE TURRET (decision 12). It turns with the turret and rides the lift, so its pose in
         * the robot frame is a function of the turret angle and the lift height (logic.vision.LimelightGeometry). Numbers are the
         * eval's option B (proposal/h/eval-distance-sensors-and-limelight.md section 5): outboard of shooter side plate L, lens
         * about 100 mm lateral from the shot line, near the turret axis along it, z about 425 lowered and 575 raised, portrait,
         * pitched 35 to 37 deg up. [VERIFY all: the H generator still shows option A; measure on the bench]
         */
        /** Lens position at turret 0 relative to the turret axis, robot frame (mm): along x (the shot points -x at turret 0). */
        public static double CAMERA_AT_TURRET0_X_MM = 0.0;
        /** Lens position at turret 0 relative to the turret axis, robot frame (mm): along y (side plate L is at +y). [VERIFY] */
        public static double CAMERA_AT_TURRET0_Y_MM = 100.0;
        /** Lens height with the lift on its lower stop (mm); the lift height is added. [VERIFY] */
        public static double CAMERA_Z_LOWERED_MM = 425.0;
        /** Camera yaw at turret 0 in the robot frame (deg): it looks along the shot, which leaves rearward at turret 0. */
        public static double CAMERA_YAW_AT_TURRET0_DEG = 180.0;
        /** Camera pitch up from horizontal (deg); decision 13: 35 to 37. [VERIFY] */
        public static double CAMERA_PITCH_DEG = 36.0;
        /** Portrait mount (decision 13). Documentation flag: the 90 deg roll is undone by {@link #RAW_TXTY_ROLL_DEG}. */
        public static final boolean PORTRAIT = true;
        /**
         * Roll (deg) the code must undo on the reported tx and ty: 0 when the Limelight OS image-orientation setting already turns
         * the portrait image upright, +90 or -90 when it does not (eval bench test 9). [VERIFY]
         */
        public static double RAW_TXTY_ROLL_DEG = 0.0;
        /** Limelight tx is positive when the target is right of the crosshair (+1). Flip if the bench shows the other sign [VERIFY]. */
        public static double TX_SIGN = 1.0;

        /* Latency (decision 15): a frame was captured (staleness + capture latency + targeting latency + this) ago. */
        /** USB transfer and parse time not in the Limelight's own latencies (ms). [VERIFY: eval bench test 5] */
        public static double EXTRA_LATENCY_MS = 5.0;
        /** Pose, turret, and lift history kept for the capture-time lookup (s). */
        public static double HISTORY_SEC = 0.6;
        /** Frames older than this at processing are dropped (s). */
        public static double MAX_FRAME_AGE_SEC = 0.25;
        /** Frames are dropped while the camera turns faster than this in the field (deg/s; chassis plus turret). [TUNE] */
        public static double MAX_CAMERA_YAW_RATE_DEG_PER_SEC = 60.0;
        /** Frames captured within this long after a lift move are dropped (s). */
        public static double LIFT_MOVE_REJECT_SEC = 0.5;

        /* Tag checks (decision 15). */
        /**
         * HIVE state from relative evidence: each own tag's measured elevation is compared with BOTH HIVE states (its CELL up or
         * down; about 6 to 14 deg apart at 120 to 40 in). The tag votes for the nearer state if it wins by HIVE_STATE_MARGIN_DEG.
         * A tag farther than ELEVATION_GATE_DEG from both states is a bad detection and is dropped. This loose gate does not decide
         * the state, so a few inches of odometry range error or a degree of pitch error does not lock the fix out.
         */
        public static double ELEVATION_GATE_DEG = 8.0;
        public static double HIVE_STATE_MARGIN_DEG = 2.0;
        /** Consecutive frames whose tags all vote for the other HIVE state before the tracker reports a tip (hysteresis). */
        public static int HIVE_FLIP_FRAMES = 3;
        /** Own UP-CELL tags in one frame whose bearing errors spread more than this (deg) reject the frame. */
        public static double BEARING_SPREAD_MAX_DEG = 3.0;

        /* Aim trim: the measured, pitch-corrected tag bearing minus the bearing the pose and turret predict, at capture time. */
        /** Add the trim to the pose aim. */
        public static boolean USE_AIM_TRIM = true;
        /** Low-pass time constant (s): the trim moves 1 - exp(-dt/tau) of the way per frame, dt = time since the last frame. [TUNE] */
        public static double AIM_TRIM_TAU_SEC = 0.3;
        /** Sanity clamp on the trim (deg). [TUNE] */
        public static double MAX_AIM_TRIM_DEG = 5.0;
        /**
         * A mean UP CELL bearing error above this (deg) gives NO fix and latches "turret zero suspect" (a turret not on its stop at
         * INIT, or on the wrong stop): auto-fire is blocked until a re-home or a frame back inside the limit. Never below
         * MAX_AIM_TRIM_DEG in effect.
         */
        public static double ZERO_SUSPECT_DEG = 5.0;
        /** A frame within this (deg) counts as a passed zero check (INIT screen; clears "zero unverified" in TeleOp). */
        public static double ZERO_CHECK_OK_DEG = 2.0;
        /** The trim is dropped after a pose correction larger than this (in): its position part was measured on the old pose. */
        public static double AIM_TRIM_DROP_CORRECTION_IN = 1.0;
        /** The trim is applied only while the robot is within this (in) of where the last fix was taken. [TUNE] */
        public static double AIM_TRIM_MAX_MOVE_IN = 12.0;

        /*
         * Pose from the tags: the camera position where the tag bearing lines cross (known camera yaw from the odometry heading and
         * the turret angle at capture time), so the range comes from the angular spacing of the tags and not from their elevation
         * (insensitive to CAMERA_PITCH_DEG). Not the built-in botpose.
         */
        /**
         * Correct the pose from good tag fits. OFF until the bench tests calibrate the mount (pitch, roll, latency): the fix and the
         * drift (Drift/Tags) are still measured and shown.
         */
        public static boolean USE_TAG_POSE = false;
        /** Tag pose corrections only while the chassis turns slower than this (deg/s) and accelerates less than this (m/s^2). */
        public static double TAG_POSE_MAX_TURN_DEG_PER_SEC = 90.0;
        public static double TAG_POSE_MAX_ACCEL_MPS2 = 1.5;
        /** The tag bearings must spread at least this much (deg) for the crossing to give a range. */
        public static double MIN_BEARING_SPREAD_FOR_POSE_DEG = 3.0;
        /** Fraction of the position error taken per correction (0 to 1). [TUNE] */
        public static double TAG_POSE_GAIN = 0.25;
        /** Tags needed for a pose fit. */
        public static int MIN_TAGS_FOR_POSE = 2;
        /** Fit residual (RMS, in) above which the fit is rejected. [TUNE] */
        public static double MAX_FIT_RESIDUAL_IN = 2.0;
        /** A fit this far (in) from the pose is rejected as a bad fit, not drift. */
        public static double MAX_POSE_JUMP_IN = 12.0;
        /** At most one pose correction per this long (s). */
        public static double TAG_POSE_PERIOD_SEC = 0.2;

        /* Fire permit (decision 13): fire only with a recent Limelight fix (an accepted frame with own UP-CELL tags). */
        public static boolean REQUIRE_FIX_TO_FIRE = true;
        /** The fix must have been captured within this long (s). [TUNE] */
        public static double FIX_WINDOW_SEC = 3.0;
        /**
         * PROPOSAL (needs the user's OK; off = decision 13 as written): AUTO's first volley may fire without a fix while the robot
         * is still within AUTO_PRELOAD_EXEMPT_IN of its start pose (a known pose, hand-zeroed turret).
         */
        public static boolean AUTO_PRELOAD_EXEMPT = false;
        public static double AUTO_PRELOAD_EXEMPT_IN = 2.0;
        /**
         * PROPOSAL (needs the user's OK; off = decision 13 as written): in TeleOp a press of Controls.VISION_OVERRIDE_BUTTON (gamepad
         * 2) toggles a driver override that lets aimed shots fire without a recent fix.
         */
        public static boolean TELEOP_OVERRIDE_ALLOWED = false;
        /** AUTO tip model: after a tip volley the fire permit waits this long (s) for the CELL to swing and settle ("not mid-tip"). */
        public static double TIP_SETTLE_SEC = 2.1;
    }

    /**
     * Wall distance sensors on all four sides (decision 14) and the wall relocalization ({@code logic.field.WallRanging}).
     * Left, right, and rear: goBILDA Laser Distance Sensor 3124-0001-0001 in analog mode (0 to 1,000 mm on 0 to 3.3 V). Front:
     * REV 2m Distance Sensor (REV-31-1505) on I2C, because only three analog channels are free (see HardwareNames). Each sits
     * behind a printed +/-5 deg aperture tube at z 160 to 190. Positions are the sensor faces in the robot frame (mm), from the
     * eval's reserved pockets (right and rear) and their mirrors [VERIFY all in CAD].
     */
    public static final class Wall {
        private Wall() {
        }

        /**
         * Use the wall readings to correct the pose (they are read, gated, and recorded as Drift/Wall either way). OFF until eval
         * bench test 2 (clear panels) passes and the sensor positions are measured in CAD.
         */
        public static boolean ENABLED = false;

        public static double FRONT_X_MM = 210.0;
        public static double FRONT_Y_MM = -130.0;
        public static double LEFT_X_MM = 85.0;
        public static double LEFT_Y_MM = 205.0;
        public static double RIGHT_X_MM = 85.0;
        public static double RIGHT_Y_MM = -205.0;
        public static double REAR_X_MM = -210.0;
        public static double REAR_Y_MM = -120.0;
        /** goBILDA analog laser: mm per volt and offset [VERIFY datasheet scale; same as S3]. */
        public static double MM_PER_VOLT = 1000.0 / 3.3;
        public static double OFFSET_MM = 0.0;
        /** Readings outside this band are ignored (mm). The +/-5 deg tube keeps the beam above balls from 50 to 950 mm. */
        public static double MIN_MM = 50.0;
        public static double MAX_MM = 900.0;
        /** A face counts as square to a wall within this heading band (deg). [TUNE: eval bench gate is +/-10] */
        public static double SQUARE_BAND_DEG = 8.0;
        /** Only below this chassis speed (m/s) and turn rate (deg/s): at 0.1 m/s the median's 2-loop lag is under about 3 mm. */
        public static double MAX_SPEED_MPS = 0.1;
        public static double MAX_TURN_DEG_PER_SEC = 30.0;
        /**
         * A reading this far (mm) from what the pose predicts is rejected (beam through a clear panel, a robot, a ball). Narrow on
         * purpose: anything steady inside the gate would otherwise pull the pose onto it. [TUNE after the bench]
         */
        public static double GATE_MM = 50.0;
        /** Two consecutive medians must agree within this (mm) before a fix (a steady reading). */
        public static double AGREE_MM = 5.0;
        /** Largest correction per fix (mm) and in total from one face while the robot stays still (mm, reset when it moves). */
        public static double MAX_STEP_MM = 10.0;
        public static double MAX_PER_STILL_MM = 30.0;
        /** Median of this many readings per face. */
        public static int MEDIAN_N = 3;
        /** Fraction of the axis error taken per fix (0 to 1). [TUNE] */
        public static double FIX_GAIN = 0.5;
        /** At most one fix per face per this long (s). */
        public static double FIX_PERIOD_SEC = 0.1;
        /** The front REV 2m is read over I2C at most this often (s), and only when armed, so each read finds a sample ready. */
        public static double FRONT_I2C_PERIOD_SEC = 0.05;
        /** Extra margin (in) around each reject zone along the wall. */
        public static double ZONE_MARGIN_IN = 2.0;
        /**
         * Clear-panel stretches where a bench test shows the beam reading through the perimeter (field frame: wall code 0 red
         * x=0, 1 blue x=SIZE, 2 audience y=0, 3 rear y=SIZE; then from and to along the wall, in). Empty until eval bench test 2
         * on a real perimeter. The gate above already rejects a read-through that lands far from the wall. [VERIFY]
         */
        public static double[][] TRANSPARENT_ZONES_IN = {};
    }

    /** Contact re-anchors (decision 15): a stall against a wall at a known station sets the pose axes that contact fixes. */
    public static final class Anchor {
        private Anchor() {
        }

        public static boolean ENABLED = true;
        /** The pose must be this close (in) to the anchor on each fixed axis, and the heading within ANCHOR_HEADING_DEG. */
        public static double WINDOW_IN = 4.0;
        public static double HEADING_DEG = 10.0;
        /**
         * Heading is corrected only at the two-wall GARDEN corner, and only when the odometry heading is already within this
         * (deg) of the corner heading and the turn rate stayed under HEADING_STILL_DEG_PER_SEC for the whole stall. A one-wall
         * contact (LOADING ZONE) never sets heading: a bumper corner on the wall can stall several degrees off square.
         */
        public static double HEADING_FIX_MAX_DEG = 2.0;
        public static double HEADING_STILL_DEG_PER_SEC = 2.0;
        /** Stalled: chassis speed under this (m/s) with a drive command pushing into each contact face of at least PUSH_MIN. */
        public static double STALL_SPEED_MPS = 0.05;
        public static double PUSH_MIN = 0.08;
        /** Held this long (s). */
        public static double STALL_SEC = 0.3;
        /** The LOADING ZONE anchor applies only this far (in) inside the zone's ends along the wall. */
        public static double LZ_MARGIN_IN = 2.0;
        /** The AUTO GARDEN step aims this far (in) into both walls so the drive pushes the robot into the corner. */
        public static double GARDEN_PUSH_IN = 3.0;
    }

    /** Match timing (manual 10.5). */
    public static final class Match {
        private Match() {
        }

        public static final double AUTO_SEC = 30.0;
        public static final double TELEOP_SEC = 120.0;
    }

    /** Driver LED (goBILDA RGB indicator): positions per color [VERIFY on the indicator's chart]. */
    public static final class Led {
        private Led() {
        }

        public static double OFF = 0.0;
        public static double WHITE = 1.0;
        public static double GREEN = 0.5;
        public static double AMBER = 0.333;
        public static double ORANGE = 0.333;
        public static double PURPLE = 0.722;
        /** R202 and R613: never blink faster than 5 Hz. */
        public static final double MIN_HALF_PERIOD_SEC = 0.1;
    }
}
