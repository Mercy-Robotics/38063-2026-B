package org.firstinspires.ftc.shared.fieldmath;

/**
 * Every section and key name of {@code data/fieldlab.json} (M2-PLAN.md 3.3, G1) and the fixed-bin rules of its
 * distributions. The file keeps {@code {"schema": 1, "note": ..., "values": {...}}}; sections sit under {@code values}.
 * Each section has a {@link Meta} object. "Dist" below means a {@link Distribution} object; "number", "text", "bool",
 * and "list" are plain JSON values. FIELDLAB writes the card files, ANALYZE turns them into these sections, and the
 * sim and budget tests read them, all through these names.
 */
public final class FieldLabKeys {
    private FieldLabKeys() {
    }

    /** Top level. */
    public static final String SCHEMA = "schema";
    public static final String NOTE = "note";
    public static final String VALUES = "values";
    /** The schema number this code reads and writes (G1). */
    public static final int SCHEMA_VERSION = 1;
    /** The file, relative to the repo root ({@code code/}). */
    public static final String FILE = "data/fieldlab.json";

    // ------------------------------------------------------------------------------------------------------ sections

    public static final String TX_COSTS = "txCostsMs";
    public static final String LOOP_PERIOD = "loopPeriodMs";
    public static final String CPU_FACTOR = "cpuFactor";
    public static final String LIMELIGHT = "limelight";
    public static final String HIVE_TAGS = "hiveTags";
    public static final String SD_STALL = "sdStall";
    public static final String PINPOINT_FACTS = "pinpointFacts";

    /** The sections M2's cards write, in file order. */
    public static final String[] M2_SECTIONS = {TX_COSTS, LOOP_PERIOD, CPU_FACTOR, LIMELIGHT, HIVE_TAGS, SD_STALL,
            PINPOINT_FACTS};

    /** Names reserved for later cards (TEST-PLAN.md 8.3), never written in M2. */
    public static final String[] RESERVED_SECTIONS = {"fieldCheck", "pinpoint", "drive", "impact", "wallSensors",
            "hiveTip", "balls", "videoSync", "kineticCost"};

    /** The card that fills each M2 section, in {@link #M2_SECTIONS} order. */
    public static final String[] M2_SECTION_CARDS = {"FL-01", "FL-02", "FL-03", "FL-09", "FL-10", "FL-15", "FL-16"};

    // ---------------------------------------------------------------------------------------------------- bin rules

    /** Transaction costs ({@code txCostsMs} distributions): 0.1 ms bins, 200 bins (20 ms, then the overflow bin). */
    public static final double COST_BIN_MS = 0.1;
    public static final int COST_BINS = 200;
    /** Loop periods and other loop-scale times: 1 ms bins, 200 bins, as {@code LoopTimer}. */
    public static final double LOOP_BIN_MS = 1.0;
    public static final int LOOP_BINS = 200;
    /**
     * Slow events ({@code txCostsMs.ehTimeout.*}, {@code txCostsMs.i2cFail.*.ms}, {@code pinpointFacts.resetMs} and
     * {@code recalibrateMs}): 10 ms bins, 200 bins.
     */
    public static final double SLOW_BIN_MS = 10.0;
    public static final int SLOW_BINS = 200;
    /** Millimeter errors ({@code hiveTags.tapeCheckMm}, absolute values): 1 mm bins, 50 bins. */
    public static final double MM_BIN = 1.0;
    public static final int MM_BINS = 50;

    // ----------------------------------------------------------------------------------------------------------- meta

    /** The {@code meta} object of every section. */
    public static final class Meta {
        private Meta() {
        }

        public static final String KEY = "meta";
        /** ISO date of the run, for example 2027-01-03. */
        public static final String DATE = "date";
        /** 2 or 3 capital initials (never a name or an address). */
        public static final String BY = "by";
        /** A short label for where it ran, such as {@code shop}. */
        public static final String FIELD = "field";
        /** {@code FL-xx/N}: the card and its procedure version. */
        public static final String METHOD = "method";
        public static final String SDK = "sdk";
        /** The hub firmware. */
        public static final String HUB = "hub";
        /** The FieldLab build's commit. */
        public static final String FIELDLAB = "fieldlab";
        /** Samples behind the section (a number). */
        public static final String SAMPLES = "samples";
        /** A list of {@code {file, sha256}} for the raw card files (kept outside the repo, G14). */
        public static final String RAW = "raw";
        public static final String RAW_FILE = "file";
        public static final String RAW_SHA256 = "sha256";

        public static final String[] ALL = {DATE, BY, FIELD, METHOD, SDK, HUB, FIELDLAB, SAMPLES, RAW};
    }

    // ----------------------------------------------------------------------------------------------- FL-01 txCostsMs

    /** {@code txCostsMs} (FL-01). Every kind is a Dist on the cost bins. */
    public static final class Tx {
        private Tx() {
        }

        public static final String BULK_CH = "bulkCH";
        public static final String BULK_EH = "bulkEH";
        public static final String I2C_PINPOINT = "i2cPinpoint";
        public static final String I2C_IMU = "i2cImu";
        public static final String I2C_COLOR_V3 = "i2cColorV3";
        public static final String I2C_REV2M_STATUS = "i2cRev2mStatus";
        public static final String I2C_REV2M_RANGE = "i2cRev2mRange";
        public static final String WRITE_MOTOR_CH = "writeMotorCH";
        public static final String WRITE_MOTOR_EH = "writeMotorEH";
        public static final String WRITE_SERVO = "writeServo";
        public static final String WRITE_CR_SERVO = "writeCrServo";
        public static final String MODE_CHANGE = "modeChange";
        public static final String BATTERY_READ = "batteryRead";
        public static final String CURRENT_READ = "currentRead";

        /** The 14 per-kind cost keys, in file order. */
        public static final String[] KINDS = {BULK_CH, BULK_EH, I2C_PINPOINT, I2C_IMU, I2C_COLOR_V3, I2C_REV2M_STATUS,
                I2C_REV2M_RANGE, WRITE_MOTOR_CH, WRITE_MOTOR_EH, WRITE_SERVO, WRITE_CR_SERVO, MODE_CHANGE, BATTERY_READ,
                CURRENT_READ};

        /** Object: SDK {@code getDistance} times (Dist, cost bins) back to back and 20, 33, and 50 ms apart. */
        public static final String REV2M_GET_DISTANCE = "rev2mGetDistance";
        public static final String BACK_TO_BACK = "back2back";
        public static final String GAP20 = "gap20";
        public static final String GAP33 = "gap33";
        public static final String GAP50 = "gap50";
        public static final String[] REV2M_GAPS = {BACK_TO_BACK, GAP20, GAP33, GAP50};
        /** Text, optional: why the register path could not be timed (then the two register kinds are absent). */
        public static final String REV2M_NOTE = "rev2mNote";

        /** Object: the EH cable pull. {@code bulk}, {@code setPower}, {@code reconnect}: Dist on the slow bins. */
        public static final String EH_TIMEOUT = "ehTimeout";
        public static final String EH_BULK = "bulk";
        public static final String EH_SET_POWER = "setPower";
        public static final String EH_RECONNECT = "reconnect";
        /** Bool: a probe on a side thread stalls CH transactions. */
        public static final String EH_SIDE_THREAD_STALLS_CH = "sideThreadStallsCH";

        /** Object: one failed read per device, each {@code {ms: Dist (slow bins), reported: text}}. */
        public static final String I2C_FAIL = "i2cFail";
        public static final String FAIL_PINPOINT = "pinpoint";
        public static final String FAIL_COLOR_V3 = "colorV3";
        public static final String FAIL_REV2M = "rev2m";
        public static final String[] FAIL_DEVICES = {FAIL_PINPOINT, FAIL_COLOR_V3, FAIL_REV2M};
        public static final String FAIL_MS = "ms";
        public static final String FAIL_REPORTED = "reported";
        /**
         * The {@code reported} values: an exception, all zeros, the last good read repeated, or other values than the
         * last good read (garbage). FL-01 writes the exception as {@code exception <Type>}; the first word counts.
         */
        public static final String REPORTED_EXCEPTION = "exception";
        public static final String REPORTED_ZEROS = "zeros";
        public static final String REPORTED_STALE = "stale";
        public static final String REPORTED_CHANGED = "changed";
        public static final String[] REPORTED = {REPORTED_EXCEPTION, REPORTED_ZEROS, REPORTED_STALE, REPORTED_CHANGED};

        /** Bool (J1): the over-current bit is in the bulk data. */
        public static final String OVER_CURRENT_BIT_IN_BULK = "overCurrentBitInBulk";
    }

    // -------------------------------------------------------------------------------------------- FL-02 loopPeriodMs

    /** {@code loopPeriodMs} (FL-02). Every Dist is on the loop bins. */
    public static final class Loop {
        private Loop() {
        }

        /** The three mixes, each an object of variants. */
        public static final String EMPTY = "empty";
        public static final String QUIET = "quiet";
        public static final String BUSY = "busy";
        public static final String[] MIXES = {EMPTY, QUIET, BUSY};
        /** Variants: a Kinetic laptop connected, or competition mode on. Each is a Dist. */
        public static final String LAPTOP = "laptop";
        public static final String COMPETITION = "competition";
        public static final String[] VARIANTS = {LAPTOP, COMPETITION};

        /** Number: the loop floor T, the EMPTY p50 (competition variant when measured, else laptop). */
        public static final String FLOOR_MS = "floorMs";

        /** Object: QUIET loops over p50 + threshold. */
        public static final String SPIKES = "spikes";
        /** Number (ms over the QUIET p50). */
        public static final String SPIKE_THRESHOLD_MS = "thresholdMs";
        /** Number: spikes per loop. */
        public static final String SPIKE_RATE_PER_LOOP = "ratePerLoop";
        /** Dist: spike size (ms over the p50). */
        public static final String SPIKE_SIZE_MS = "sizeMs";

        /** Object: GC. */
        public static final String GC = "gc";
        /** Dist: each GC pause the runtime reports. */
        public static final String GC_PAUSE_MS = "pauseMs";
        /** Number: loops over 40 ms within 50 ms of a GC. */
        public static final String GC_OVERRUNS_NEAR = "overrunsNearGc";

        /** Object: the worker thread in BUSY. Dist each. */
        public static final String WORKER = "worker";
        public static final String WORKER_PLAN_MS = "planMs";
        public static final String WORKER_PATHFINDER_MS = "pathfinderMs";

        /** Object: thread facts. Cgroups are text; priorities are numbers. */
        public static final String THREADS = "threads";
        public static final String MAIN_CGROUP = "mainCgroup";
        public static final String WORKER_CGROUP = "workerCgroup";
        public static final String MAIN_PRIORITY = "mainPriority";
        public static final String WORKER_PRIORITY = "workerPriority";

        /** Object: the loop periods of the first 2 s after START. Dist each. */
        public static final String FIRST_TWO_S = "firstTwoS";
        public static final String WARM = "warm";
        public static final String COLD = "cold";
    }

    // ----------------------------------------------------------------------------------------------- FL-03 cpuFactor

    /** {@code cpuFactor} (FL-03, G2): hub ns per call; F = hub ns / laptop ns is computed by the test that uses it. */
    public static final class Cpu {
        private Cpu() {
        }

        /** Object: kernel id to number (ns per call, the median over the runs). */
        public static final String HUB_NS_PER_CALL = "hubNsPerCall";
        /** Object: kernel id to number ((max - min) / median of the runs, percent). */
        public static final String SPREAD_PCT = "spreadPct";
        /** The kernel ids, as {@code Kernel.id()} returns them. */
        public static final String[] KERNELS = {"K1", "K2", "K3", "K4", "K5", "K6", "K7"};

        /** Object: the pathfinder kernel's parts. Numbers. */
        public static final String K7 = "k7";
        public static final String K7_GRID_BUILD_MS = "gridBuildMs";
        public static final String K7_CALL_MS = "callMs";
        public static final String K7_BYTES_PER_CALL = "bytesPerCall";

        /** Number (reported only): the laptop shot-surface rebuild time times K6's F. */
        public static final String SURFACE_REBUILD_ESTIMATE_S = "surfaceRebuildEstimateS";
    }

    // ----------------------------------------------------------------------------------------------- FL-09 limelight

    /** {@code limelight} (FL-09). Latency Dists are on the loop bins. */
    public static final class Limelight {
        private Limelight() {
        }

        /** Object: Dist each. */
        public static final String LATENCY_MS = "latencyMs";
        public static final String CAPTURE = "capture";
        public static final String TARGETING = "targeting";
        public static final String STALENESS = "staleness";
        public static final String TOTAL = "total";
        public static final String[] LATENCY_PARTS = {CAPTURE, TARGETING, STALENESS, TOTAL};

        /** Dist: the absolute gap between the two capture-time forms (LOCALIZATION.md 8.3). */
        public static final String CAPTURE_FORM_GAP_MS = "captureFormGapMs";

        /** Object: frames per second (numbers) with 1, 2, and 4 tags in view. */
        public static final String FPS = "fps";
        public static final String TAGS1 = "tags1";
        public static final String TAGS2 = "tags2";
        public static final String TAGS4 = "tags4";

        /** Object: turn rate (deg/s, as a key) to {@code {detectRate, bearingSigmaDeg}} (numbers). */
        public static final String TURN = "turn";
        public static final String[] TURN_RATES = {"30", "60", "90", "180"};
        public static final String DETECT_RATE = "detectRate";
        public static final String BEARING_SIGMA_DEG = "bearingSigmaDeg";
    }

    // ------------------------------------------------------------------------------------------------ FL-10 hiveTags

    /**
     * {@code hiveTags} (FL-10), all HIVE-local (M2-PLAN.md 5.1): {@code <hive>.<state>.<tag id>} holds one tag's pose
     * (numbers; mm and deg).
     */
    public static final class Hive {
        private Hive() {
        }

        public static final String RED = "red";
        public static final String BLUE = "blue";
        public static final String[] HIVES = {RED, BLUE};
        public static final String AUD_UP = "audUp";
        public static final String REAR_UP = "rearUp";
        public static final String[] STATES = {AUD_UP, REAR_UP};

        /** Per tag. */
        public static final String ALONG_MM = "alongMm";
        public static final String OUT_MM = "outMm";
        public static final String Z_MM = "zMm";
        public static final String NORMAL_PITCH_DEG = "normalPitchDeg";
        public static final String VIEWS = "views";
        public static final String RESIDUAL_MM = "residualMm";
        public static final String[] TAG_KEYS = {ALONG_MM, OUT_MM, Z_MM, NORMAL_PITCH_DEG, VIEWS, RESIDUAL_MM};

        /** Object: the row fit (mm), each a 2-number list. */
        public static final String ROW_FIT = "rowFit";
        /** [out, z] of the up CELL's tag row. */
        public static final String TAG_ROW_UP = "tagRowUp";
        /** [out, z] of the down CELL's tag row. */
        public static final String TAG_ROW_DOWN = "tagRowDown";
        /** [inner, outer] tag centers from the sticker center, along. */
        public static final String OFFSET_ALONG = "offsetAlong";

        /** Object: per CELL, the tag ids from -along to +along (number lists). */
        public static final String ID_ORDER = "idOrder";
        public static final String CELL_RED_AUD = "redAud";
        public static final String CELL_RED_REAR = "redRear";
        public static final String CELL_BLUE_AUD = "blueAud";
        public static final String CELL_BLUE_REAR = "blueRear";
        public static final String[] CELLS = {CELL_RED_AUD, CELL_RED_REAR, CELL_BLUE_AUD, CELL_BLUE_REAR};

        /** Dist (mm bins): |solved - tape| per tag center. */
        public static final String TAPE_CHECK_MM = "tapeCheckMm";

        /** Object: the camera mount; yaw and forward, left solved, the rest taped (G9). Numbers. */
        public static final String MOUNT = "mount";
        public static final String MOUNT_YAW_DEG = "yawDeg";
        public static final String MOUNT_FORWARD_MM = "forwardMm";
        public static final String MOUNT_LEFT_MM = "leftMm";
        public static final String MOUNT_UP_MM = "upMm";
        public static final String MOUNT_PITCH_DEG = "pitchDeg";
        public static final String MOUNT_ROLL_DEG = "rollDeg";
        public static final String[] MOUNT_KEYS = {MOUNT_YAW_DEG, MOUNT_FORWARD_MM, MOUNT_LEFT_MM, MOUNT_UP_MM,
                MOUNT_PITCH_DEG, MOUNT_ROLL_DEG};
    }

    // -------------------------------------------------------------------------------------------------- FL-15 sdStall

    /** {@code sdStall} (FL-15): {@code good} and {@code slow} storage, each an object. */
    public static final class Sd {
        private Sd() {
        }

        public static final String GOOD = "good";
        public static final String SLOW = "slow";
        public static final String[] CASES = {GOOD, SLOW};
        /** Dist (loop bins). */
        public static final String WRITE_MS = "writeMs";
        /** Dist (loop bins). */
        public static final String FSYNC_MS = "fsyncMs";
        /** Number. */
        public static final String LONGEST_MS = "longestMs";
        /** Number. */
        public static final String STALLS_PER_MIN = "stallsPerMin";
    }

    // ------------------------------------------------------------------------------------------- FL-16 pinpointFacts

    /** {@code pinpointFacts} (FL-16). Answer objects hold counts per answer. */
    public static final class Pinpoint {
        private Pinpoint() {
        }

        /** Text. */
        public static final String FIRMWARE = "firmware";
        /** Bool. */
        public static final String CRC_ON = "crcOn";
        /** Dist (slow bins). */
        public static final String RESET_MS = "resetMs";
        /** Dist (slow bins). */
        public static final String RECALIBRATE_MS = "recalibrateMs";
        /** Object of counts: {@code kept}, {@code zeroed}. */
        public static final String HEADING_AFTER_RECALIBRATE = "headingAfterRecalibrate";
        public static final String KEPT = "kept";
        public static final String ZEROED = "zeroed";
        /** Object of counts: {@code kept}, {@code dropped}. */
        public static final String WRITE_DURING_CALIBRATING = "writeDuringCalibrating";
        public static final String DROPPED = "dropped";
        /** Object of counts: {@code settingsKept}, {@code settingsLost}. */
        public static final String AFTER_POWER_CYCLE = "afterPowerCycle";
        public static final String SETTINGS_KEPT = "settingsKept";
        public static final String SETTINGS_LOST = "settingsLost";
        /** Number: heading change per degree turned during a zero (step 6). */
        public static final String TURN_DURING_ZERO = "turnDuringZeroDegPerDeg";
        /** Object of counts: {@code badReadFault}, {@code zeroPose}. */
        public static final String UNPLUG_WITH_CRC = "unplugWithCrc";
        public static final String BAD_READ_FAULT = "badReadFault";
        public static final String ZERO_POSE = "zeroPose";
        /** Object of numbers: drift (deg) after 30 s and 150 s still. */
        public static final String IMU_DRIFT_DEG = "imuDriftDeg";
        public static final String S30 = "s30";
        public static final String S150 = "s150";
    }
}
