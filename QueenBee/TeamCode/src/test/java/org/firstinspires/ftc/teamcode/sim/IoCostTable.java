package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.core.TxKind;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * The hub cost table (ARCHITECTURE.md 19.1 item 5): per-transaction costs and the main-thread compute time that
 * {@link SimTiming} charges in CHARGED mode. FieldLab measures the real table once and stores it in
 * {@code data/fieldlab.json} (M2). Until then that file's {@code values} block is empty and the ARCHITECTURE.md 5.7
 * <b>middle case</b> is used (bulk 2.5 ms, I2C 3.0 ms, write 1.0 ms), and every run summary says "estimated costs".
 */
public final class IoCostTable {
    /** Middle case, ms (ARCHITECTURE.md 5.7) [est, MEASURE in FieldLab FL-01]. */
    static final double BULK_MS = 2.5;
    static final double I2C_MS = 3.0;
    static final double WRITE_MS = 1.0;
    static final double SLOW_WRITE_MS = 6.0;     // mode, PIDF, direction: 4 to 8 ms (ARCHITECTURE.md 5.6)
    /** Compute on the main thread, match build (ARCHITECTURE.md 5.7 total) [est]. */
    static final double COMPUTE_MS = 3.6;

    private final double[] costMs = new double[TxKind.values().length];
    /** True when the table came from FieldLab measurements; false = the estimated middle case. */
    public final boolean measured;
    /** Where the table came from, for the run summary. */
    public final String source;

    private IoCostTable(boolean measured, String source) {
        this.measured = measured;
        this.source = source;
        costMs[TxKind.BULK.ordinal()] = BULK_MS;
        costMs[TxKind.WRITE.ordinal()] = WRITE_MS;
        costMs[TxKind.I2C_READ.ordinal()] = I2C_MS;
        costMs[TxKind.I2C_STATUS_POLL.ordinal()] = I2C_MS;
        costMs[TxKind.I2C_RANGE_READ.ordinal()] = I2C_MS;
        costMs[TxKind.SLOW_WRITE.ordinal()] = SLOW_WRITE_MS;
        costMs[TxKind.EH_PROBE.ordinal()] = BULK_MS;
        costMs[TxKind.CURRENT_READ.ordinal()] = I2C_MS;
    }

    /** The cost of one transaction of a kind, ms (the median; {@link SimTiming} adds the jitter). */
    public double costMs(TxKind kind) {
        return costMs[kind.ordinal()];
    }

    /** Compute time per loop on the main thread, ms (the median). */
    public double computeMs() {
        return COMPUTE_MS;
    }

    /** The estimated middle case, without reading a file. */
    public static IoCostTable middleCase() {
        return new IoCostTable(false, "estimated costs (ARCHITECTURE.md 5.7 middle case)");
    }

    /**
     * Reads {@code data/fieldlab.json} (found by walking up from the working folder). An empty {@code values} block,
     * or a missing file, gives the middle case. A filled block is not read yet (its reader comes with FieldLab, M2), so
     * it also gives the middle case and says so.
     */
    public static IoCostTable load() {
        File f = find();
        if (f == null) {
            return new IoCostTable(false, "estimated costs (data/fieldlab.json not found)");
        }
        try {
            String text = new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
            Matcher m = Pattern.compile("\"values\"\\s*:\\s*\\{\\s*\\}").matcher(text);
            if (m.find()) {
                return middleCase();
            }
            return new IoCostTable(false, "estimated costs (data/fieldlab.json has values; its reader is M2)");
        } catch (Exception e) {
            return new IoCostTable(false, "estimated costs (data/fieldlab.json unreadable)");
        }
    }

    private static File find() {
        File dir = new File("").getAbsoluteFile();
        for (int i = 0; i < 6 && dir != null; i++) {
            File f = new File(dir, "data/fieldlab.json");
            if (f.isFile()) {
                return f;
            }
            dir = dir.getParentFile();
        }
        return null;
    }
}
