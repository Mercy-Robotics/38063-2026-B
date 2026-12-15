package org.firstinspires.ftc.shared.fieldmath;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * The card files (M2-PLAN.md 3.4): where they live, how they are named, the header keys every hub file carries, and the
 * exact columns of each card. FIELDLAB writes them through {@link CsvTable.Writer} (with {@link #types}); ANALYZE reads
 * them with {@link CsvTable#parse} and checks them with {@link #missingHeader} and {@link #columnsMatch}. Times are ns
 * unless the column name says otherwise.
 */
public final class CardFormat {
    private CardFormat() {
    }

    /** The folder on the hub. */
    public static final String HUB_DIR = "/sdcard/FIRST/fieldlab/";

    public static final String FL00 = "FL-00";
    public static final String FL01 = "FL-01";
    public static final String FL02 = "FL-02";
    public static final String FL03 = "FL-03";
    public static final String FL09 = "FL-09";
    public static final String FL10 = "FL-10";
    public static final String FL15 = "FL-15";
    public static final String FL16 = "FL-16";
    /** The cards that write a hub file, in order. */
    public static final String[] CARDS = {FL00, FL01, FL02, FL03, FL09, FL10, FL15, FL16};

    // ---------------------------------------------------------------------------------------------------- the header

    public static final String H_CARD = "card";
    /** {@code FL-xx/N}: the card and its procedure version. */
    public static final String H_METHOD = "method";
    /** The FieldLab build's commit. */
    public static final String H_FIELDLAB = "fieldlab";
    public static final String H_SDK = "sdk";
    /** The hub firmware. */
    public static final String H_HUB = "hub";
    /** The run number (as in the file name). */
    public static final String H_RUN = "run";
    /** The start time, ISO local date and time on the hub clock. */
    public static final String H_START = "start";
    /** The card's step or mode (for example {@code cost}, {@code QUIET}, {@code all}). */
    public static final String H_MODE = "mode";
    /** The keys every hub card file carries. */
    public static final String[] REQUIRED_HEADER = {H_CARD, H_METHOD, H_FIELDLAB, H_SDK, H_HUB, H_RUN, H_START, H_MODE};
    /** FL-02 adds the thread facts. */
    public static final String[] FL02_EXTRA_HEADER = {"mainCgroup", "workerCgroup", "mainPriority", "workerPriority"};

    /** Optional header keys some cards add after the required ones (never required). */
    public static final String H_MISSING = "missing";
    public static final String H_SKIPPED_OPS = "skippedOps";
    /** How the run ended: {@code done}, or why it stopped. */
    public static final String H_END = "end";
    public static final String H_END_DONE = "done";
    /** FL-09 and FL-10: the Limelight pipeline index. */
    public static final String H_PIPELINE = "pipeline";
    /** FL-09 part d: the probed turn rate per unit power. */
    public static final String H_PROBE_DPS_PER_POWER = "probeDpsPerPower";
    /**
     * FL-09 part d: the heading offset from the sweep center (deg) within which the tags are in the camera's view; a
     * part-d frame farther out is not counted as a missed detection.
     */
    public static final String H_IN_VIEW_DEG = "inViewDeg";
    /** Rows a full buffer dropped ({@link CsvTable.Writer#dropped()}); present only when above 0. */
    public static final String H_DROPPED_ROWS = "droppedRows";
    /** FL-15: the record size of the file. */
    public static final String H_RECORD_BYTES = "recordBytes";
    /** FL-15: records the writer's ring dropped (a stall longer than the ring holds). */
    public static final String H_RECORDS_DROPPED = "dropped";
    /** FL-03: {@link #CHECKSUMS_OK}, or the kernel ids whose run checksum differed from the laptop's pin. */
    public static final String H_CHECKSUMS = "checksums";
    public static final String CHECKSUMS_OK = "ok";

    // --------------------------------------------------------------------------------------------------- the columns

    public static final String[] FL00_COLUMNS = {"device", "type", "present", "detail"};
    /** {@code section} is one of {@link #FL01_SECTIONS}. */
    public static final String[] FL01_COLUMNS = {"section", "kind", "i", "ns", "note"};
    public static final String FL01_COST = "cost";
    public static final String FL01_REV2M_GAP = "rev2mGap";
    public static final String FL01_EH_TIMEOUT = "ehTimeout";
    public static final String FL01_I2C_FAIL = "i2cFail";
    public static final String FL01_FLAG = "flag";
    public static final String[] FL01_SECTIONS = {FL01_COST, FL01_REV2M_GAP, FL01_EH_TIMEOUT, FL01_I2C_FAIL, FL01_FLAG};
    public static final String[] FL02_COLUMNS = {"mix", "variant", "loop", "tNs", "periodNs", "gcCountDelta",
            "gcBlockMsDelta", "workerNs", "pathNs"};
    public static final String[] FL03_COLUMNS = {"kernel", "run", "calls", "ns", "bytes"};
    public static final String[] FL09_COLUMNS = {"part", "turnDps", "i", "readNs", "hubStampNs", "captureMs",
            "targetingMs", "stalenessMs", "frameKey", "nTags", "id", "txDeg", "tyDeg", "valid", "measuredDps", "offDeg"};
    /** The Limelight's target pose in camera space (m and deg; the axis convention is a [VERIFY] constant). */
    public static final String[] FL10_COLUMNS = {"pose", "hive", "hiveState", "frame", "readNs", "frameKey", "id",
            "camX", "camY", "camZ", "camRoll", "camPitch", "camYaw"};
    public static final String[] FL15_COLUMNS = {"card", "i", "tNs", "bytes", "writeNs", "fsyncNs"};
    public static final String[] FL16_COLUMNS = {"step", "trial", "key", "value"};

    /** The FL-10 laptop files typed from the tape sheet (no header lines; one column line). */
    public static final String FL10_POSES_FILE = "FL-10_poses.csv";
    public static final String[] FL10_POSES_COLUMNS = {"pose", "hive", "hiveState", "dxMm", "dyMm", "headingDeg"};
    public static final String FL10_CAMERA_FILE = "FL-10_camera.csv";
    public static final String[] FL10_CAMERA_COLUMNS = {"forwardMm", "leftMm", "upMm", "pitchDeg", "rollDeg", "yawDeg"};
    public static final String FL10_TAPE_FILE = "FL-10_tape.csv";
    public static final String[] FL10_TAPE_COLUMNS = {"hive", "hiveState", "id", "dxMm", "dyMm", "zMm"};

    // ---------------------------------------------------------------------------------------- the row vocabulary
    // The words FIELDLAB writes into the rows and ANALYZE reads back (the cross-package contract; FieldLabRowsTest in
    // analyze/ writes rows the way the cards do and checks the analysis). Section keys come from FieldLabKeys; the
    // words below never reach fieldlab.json.

    /**
     * FL-01: a row with {@code i} = {@value} is not a sample: a missing device (the note starts with
     * {@link #FL01_NOTE_ABSENT}) or a step that stopped early. A sample row whose {@code note} is not empty is a failed
     * call (the note names the exception); the analyzer counts it and leaves it out of the times.
     */
    public static final long FL01_NOT_A_SAMPLE = -1L;
    public static final String FL01_NOTE_ABSENT = "absent";
    /** FL-01 {@code ehTimeout}/{@code bulk} rows: the read's outcome; the failing reads are the {@code fail} rows. */
    public static final String FL01_EH_OK = "ok";
    public static final String FL01_EH_FAIL = "fail";
    /** FL-01 {@code ehTimeout} context rows: CH bulk times before and during the side-thread probe, and its calls. */
    public static final String FL01_CH_BASELINE = "chBaseline";
    public static final String FL01_CH_SIDE_PROBE = "chSideProbe";
    public static final String FL01_SIDE_PROBE_CALLS = "sideProbeCalls";
    /** FL-01 {@code flag} context rows: the CH bulk reference and the {@code isOverCurrent()} call after it. */
    public static final String FL01_BULK_CH_REF = "bulkCHRef";
    public static final String FL01_OVER_CURRENT_AFTER_BULK = "isOverCurrentAfterBulk";
    /** The FL-01 kinds that are context for a verdict, not {@code txCostsMs} keys. */
    public static final String[] FL01_CONTEXT_KINDS = {FL01_CH_BASELINE, FL01_CH_SIDE_PROBE, FL01_SIDE_PROBE_CALLS,
            FL01_BULK_CH_REF, FL01_OVER_CURRENT_AFTER_BULK};

    /**
     * FL-02: the {@code mix} column is a {@code TxMix} name ({@code EMPTY}, {@code QUIET}, {@code BUSY}) with the
     * variant {@code laptop} or {@code competition}, or {@value} (FL-02 First Two Seconds) with {@code warm} or
     * {@code cold}. Each run's first row ({@code loop} 0) has {@code periodNs} 0: it starts the clock and is not a
     * period.
     */
    public static final String FL02_MIX_FIRST_TWO_S = "FIRST2S";

    /** FL-03: K7's grid build, a kernel row of its own ({@code ns} for {@code calls} builds; equals the kernel id). */
    public static final String FL03_K7_GRID = "K7grid";

    /** FL-09 parts. Part c is written {@code c1}, {@code c2}, {@code c4}: the tag count the step asked for. */
    public static final String FL09_PART_A = "a";
    public static final String FL09_PART_C = "c";
    public static final String FL09_PART_D = "d";
    /** FL-09: the {@code id} of the one row a frame with no tag gets. */
    public static final long FL09_NO_TAG = -1L;
    /**
     * FL-09 part d: the nominal turn rates, deg/s, in run order. The analyzer files each frame under the rate its
     * measured rate ({@code measuredDps}, the hub IMU's at the read) is within {@link #FL09_RATE_BAND} of.
     */
    public static final double[] FL09_TURN_RATES = {30.0, 60.0, 90.0, 180.0};
    /** FL-09 part d: a measured rate within this fraction of a nominal rate counts as that rate [est]. */
    public static final double FL09_RATE_BAND = 0.10;

    /** FL-10: the mode of the one file a session writes (saved again after every pose). */
    public static final String FL10_MODE_POSES = "poses";

    /** FL-16: a step that threw (the value names the exception). */
    public static final String FL16_ERROR = "error";
    /** FL-16: a zero that never reached READY (the value in place of a time or an answer). */
    public static final String FL16_TIMEOUT = "timeout";
    /** FL-16 step 2: appended to a time when the Pinpoint never showed CALIBRATING. */
    public static final String FL16_NO_CALIBRATING_SEEN = "noCalibratingSeen";
    /** FL-16 step 7 (with CRC on): the reads counted during the pull; the answers are counts under the answer keys. */
    public static final String FL16_READS = "reads";
    /** FL-16 step 8: the Pinpoint's own heading drift beside the IMU's ({@code pinpointDriftDeg.s30}, ...). */
    public static final String FL16_PINPOINT_DRIFT_DEG = "pinpointDriftDeg";
    /** FL-16 step 8: true when the robot moved during the still drift run. */
    public static final String FL16_MOVED = "moved";
    /** FL-16 context keys beside the {@code pinpointFacts} keys. */
    public static final String FL16_STATUS_AT_WRITE = "statusAtWrite";
    public static final String FL16_X_OFFSET_BEFORE = "xOffsetBefore";
    public static final String FL16_X_OFFSET_AFTER = "xOffsetAfter";
    public static final String FL16_Y_OFFSET_BEFORE = "yOffsetBefore";
    public static final String FL16_Y_OFFSET_AFTER = "yOffsetAfter";
    public static final String FL16_YAW_SCALAR_BEFORE = "yawScalarBefore";
    public static final String FL16_YAW_SCALAR_AFTER = "yawScalarAfter";
    /** FL-16 step 6: the hand rate (X pod ticks per second), the zero's time, the heading 1 s after still, the drift. */
    public static final String FL16_HAND_RATE_TICKS_PER_S = "handRateTicksPerS";
    public static final String FL16_ZERO_MS = "zeroMs";
    public static final String FL16_HEADING_AT_STILL_DEG = "headingAtStillDeg";
    public static final String FL16_DRIFT_DEG_PER_S = "driftDegPerS";
    public static final String[] FL16_CONTEXT_KEYS = {FL16_ERROR, FL16_READS, FL16_MOVED, FL16_STATUS_AT_WRITE,
            FL16_X_OFFSET_BEFORE, FL16_X_OFFSET_AFTER, FL16_Y_OFFSET_BEFORE, FL16_Y_OFFSET_AFTER, FL16_YAW_SCALAR_BEFORE,
            FL16_YAW_SCALAR_AFTER, FL16_HAND_RATE_TICKS_PER_S, FL16_ZERO_MS, FL16_HEADING_AT_STILL_DEG,
            FL16_DRIFT_DEG_PER_S};

    private static final char[] FL00_TYPES = "ssss".toCharArray();
    private static final char[] FL01_TYPES = "sslls".toCharArray();
    private static final char[] FL02_TYPES = "sslllllll".toCharArray();
    private static final char[] FL03_TYPES = "sllll".toCharArray();
    private static final char[] FL09_TYPES = "sdllldddlllddldd".toCharArray();
    private static final char[] FL10_TYPES = "lsslllldddddd".toCharArray();
    private static final char[] FL15_TYPES = "slllll".toCharArray();
    private static final char[] FL16_TYPES = "llss".toCharArray();

    /** The columns of a hub card ({@code FL-00} ... {@code FL-16}); a copy. */
    public static String[] columns(String card) {
        return spec(card, true).clone();
    }

    /**
     * The {@link CsvTable.Writer} column types of a hub card: {@code present} and FL-15's {@code card} are text
     * ({@code true}/{@code false}, the storage case); FL-09's {@code valid} is 0 or 1; {@code turnDps} and the ms and deg
     * columns are doubles; every other count, index, and ns column is a long.
     */
    public static char[] types(String card) {
        String[] cols = spec(card, true);
        char[] t;
        if (FL00.equals(card)) {
            t = FL00_TYPES;
        } else if (FL01.equals(card)) {
            t = FL01_TYPES;
        } else if (FL02.equals(card)) {
            t = FL02_TYPES;
        } else if (FL03.equals(card)) {
            t = FL03_TYPES;
        } else if (FL09.equals(card)) {
            t = FL09_TYPES;
        } else if (FL10.equals(card)) {
            t = FL10_TYPES;
        } else if (FL15.equals(card)) {
            t = FL15_TYPES;
        } else {
            t = FL16_TYPES;
        }
        if (t.length != cols.length) {
            throw new IllegalStateException(card + ": " + t.length + " types for " + cols.length + " columns");
        }
        return t.clone();
    }

    /** A writer for a hub card with room for {@code capacity} rows. */
    public static CsvTable.Writer writer(String card, int capacity) {
        return new CsvTable.Writer(columns(card), types(card), capacity);
    }

    /** The header keys a hub card file must hold: {@link #REQUIRED_HEADER}, plus {@link #FL02_EXTRA_HEADER} for FL-02. */
    public static String[] requiredHeader(String card) {
        spec(card, true);
        if (!FL02.equals(card)) {
            return REQUIRED_HEADER.clone();
        }
        String[] out = new String[REQUIRED_HEADER.length + FL02_EXTRA_HEADER.length];
        System.arraycopy(REQUIRED_HEADER, 0, out, 0, REQUIRED_HEADER.length);
        System.arraycopy(FL02_EXTRA_HEADER, 0, out, REQUIRED_HEADER.length, FL02_EXTRA_HEADER.length);
        return out;
    }

    /** The required header keys a file lacks (empty when complete), and a {@code card} value that names another card. */
    public static List<String> missingHeader(String card, Map<String, String> header) {
        List<String> out = new ArrayList<String>();
        for (String k : requiredHeader(card)) {
            String v = header.get(k);
            if (v == null || v.isEmpty()) {
                out.add(k);
            }
        }
        String c = header.get(H_CARD);
        if (c != null && !c.isEmpty() && !c.equals(card)) {
            out.add(H_CARD + " (is " + c + ", expected " + card + ")");
        }
        return out;
    }

    /** True when a table's columns are exactly the card's, in order. */
    public static boolean columnsMatch(String card, CsvTable t) {
        String[] want = spec(card, false);
        String[] got = t.columns();
        if (want.length != got.length) {
            return false;
        }
        for (int i = 0; i < want.length; i++) {
            if (!want[i].equals(got[i])) {
                return false;
            }
        }
        return true;
    }

    // ------------------------------------------------------------------------------------------------- file names

    private static final Pattern FILE = Pattern.compile("(FL-\\d\\d)_(\\d{8})_(\\d+)\\.csv");

    /** {@code FL-xx_<yyyymmdd>_<run>.csv}, for example {@code FL-01_20270103_2.csv}. */
    public static String fileName(String card, String yyyymmdd, int run) {
        spec(card, true);
        if (yyyymmdd == null || !yyyymmdd.matches("\\d{8}")) {
            throw new IllegalArgumentException("date must be yyyymmdd: " + yyyymmdd);
        }
        if (run < 1) {
            throw new IllegalArgumentException("run numbers start at 1: " + run);
        }
        return card + "_" + yyyymmdd + "_" + run + ".csv";
    }

    /** True when {@code fileName} is a hub file of {@code card}. */
    public static boolean matches(String card, String fileName) {
        Matcher m = FILE.matcher(fileName);
        return m.matches() && m.group(1).equals(card);
    }

    /** The card of a hub file name, or null. */
    public static String cardOf(String fileName) {
        Matcher m = FILE.matcher(fileName);
        return m.matches() ? m.group(1) : null;
    }

    /** The {@code yyyymmdd} of a hub file name, or null. */
    public static String dateOf(String fileName) {
        Matcher m = FILE.matcher(fileName);
        return m.matches() ? m.group(2) : null;
    }

    /** The run number of a hub file name, or -1. */
    public static int runOf(String fileName) {
        Matcher m = FILE.matcher(fileName);
        return m.matches() ? Integer.parseInt(m.group(3)) : -1;
    }

    /** The next run number for a date given the names already in the folder (1 when none). */
    public static int nextRun(String card, String yyyymmdd, String[] existingNames) {
        int max = 0;
        if (existingNames != null) {
            for (String n : existingNames) {
                Matcher m = FILE.matcher(n);
                if (m.matches() && m.group(1).equals(card) && m.group(2).equals(yyyymmdd)) {
                    max = Math.max(max, Integer.parseInt(m.group(3)));
                }
            }
        }
        return max + 1;
    }

    private static String[] spec(String card, boolean hubOnly) {
        if (FL00.equals(card)) {
            return FL00_COLUMNS;
        }
        if (FL01.equals(card)) {
            return FL01_COLUMNS;
        }
        if (FL02.equals(card)) {
            return FL02_COLUMNS;
        }
        if (FL03.equals(card)) {
            return FL03_COLUMNS;
        }
        if (FL09.equals(card)) {
            return FL09_COLUMNS;
        }
        if (FL10.equals(card)) {
            return FL10_COLUMNS;
        }
        if (FL15.equals(card)) {
            return FL15_COLUMNS;
        }
        if (FL16.equals(card)) {
            return FL16_COLUMNS;
        }
        if (!hubOnly) {
            if (FL10_POSES_FILE.equals(card)) {
                return FL10_POSES_COLUMNS;
            }
            if (FL10_CAMERA_FILE.equals(card)) {
                return FL10_CAMERA_COLUMNS;
            }
            if (FL10_TAPE_FILE.equals(card)) {
                return FL10_TAPE_COLUMNS;
            }
        }
        throw new IllegalArgumentException("unknown card '" + card + "'");
    }
}
