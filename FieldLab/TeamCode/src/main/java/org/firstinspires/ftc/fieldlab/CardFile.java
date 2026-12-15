package org.firstinspires.ftc.fieldlab;

import com.qualcomm.robotcore.util.Version;

import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * One card run's file (M2-PLAN.md 3.4, 4.2): {@code /sdcard/FIRST/fieldlab/FL-xx_<yyyymmdd>_<run>.csv}, the next free run
 * number of the day, the required header keys of {@link CardFormat}, and the card's columns. The card buffers its rows
 * in {@link #rows()} (preallocated, allocation-free while timing) and calls {@link #write(String)} after the timed part,
 * so writing never lands inside a measurement. Raw files are pulled to the laptop's {@code fieldlab-runs/} (never
 * committed, G14).
 */
public final class CardFile {
    /** The card procedure version written as {@code method = FL-xx/N}; raise it when a card's steps change. */
    public static final int METHOD_VERSION = 1;

    private final File dir;
    private final String card;
    private final String date;
    private final String start;
    private final CsvTable.Writer rows;
    private final Map<String, String> extra = new LinkedHashMap<>();
    private String sdk;
    private String hub = "?";
    private String fieldlab;
    private int run;
    private File written;

    /** A file for {@code card} in the hub folder, dated today, with room for {@code capacity} rows. */
    public static CardFile open(String card, int capacity) {
        Date now = new Date();
        return new CardFile(new File(CardFormat.HUB_DIR), card,
                new SimpleDateFormat("yyyyMMdd", Locale.US).format(now),
                new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss", Locale.US).format(now), capacity);
    }

    /**
     * @param dir the folder (created on write)
     * @param card the card id, for example {@code FL-01}
     * @param yyyymmdd the date in the file name
     * @param start the start time for the header (ISO local date and time)
     * @param capacity rows to preallocate
     */
    public CardFile(File dir, String card, String yyyymmdd, String start, int capacity) {
        this.dir = dir;
        this.card = card;
        this.date = yyyymmdd;
        this.start = start;
        this.rows = CardFormat.writer(card, capacity);
        this.run = CardFormat.nextRun(card, yyyymmdd, dir.list());
        this.sdk = sdkVersion();
        this.fieldlab = FieldLabBuild.COMMIT;
    }

    private static String sdkVersion() {
        try {
            return Version.getLibraryVersion();
        } catch (Throwable t) {
            return "?";
        }
    }

    /** The rows: set cells by column index ({@link CardFormat#columns(String)} order). */
    public CsvTable.Writer rows() {
        return rows;
    }

    public String card() {
        return card;
    }

    /** The run number the file will get (the next free one when written). */
    public int run() {
        return run;
    }

    /** The file name the run will get, for the screen. */
    public String name() {
        return CardFormat.fileName(card, date, run);
    }

    /** The hub firmware line for the header ({@link Devices#firmwareLine()}). */
    public CardFile hub(String firmware) {
        hub = firmware == null || firmware.isEmpty() ? "?" : firmware;
        return this;
    }

    /** Overrides the SDK and build stamps (tests). */
    CardFile stamps(String sdkVersion, String commit) {
        sdk = sdkVersion;
        fieldlab = commit;
        return this;
    }

    /** An extra header key (FL-02's thread facts, a pipeline index, ...); written after the required keys. */
    public CardFile put(String key, String value) {
        extra.put(key, value == null ? "" : value);
        return this;
    }

    /** The header the file will carry for a mode: the required keys of {@link CardFormat}, then the extras. */
    public Map<String, String> header(String mode) {
        Map<String, String> h = new LinkedHashMap<>();
        h.put(CardFormat.H_CARD, card);
        h.put(CardFormat.H_METHOD, card + "/" + METHOD_VERSION);
        h.put(CardFormat.H_FIELDLAB, fieldlab);
        h.put(CardFormat.H_SDK, sdk);
        h.put(CardFormat.H_HUB, hub);
        h.put(CardFormat.H_RUN, Integer.toString(run));
        h.put(CardFormat.H_START, start);
        h.put(CardFormat.H_MODE, mode == null || mode.isEmpty() ? "all" : mode);
        for (Map.Entry<String, String> e : extra.entrySet()) {
            if (!h.containsKey(e.getKey())) {
                h.put(e.getKey(), e.getValue());
            }
        }
        if (rows.dropped() > 0) {
            h.put(CardFormat.H_DROPPED_ROWS, Long.toString(rows.dropped()));
        }
        return h;
    }

    /**
     * Writes the header and every buffered row (after the timed part; allocates). Takes the next free run number if
     * another file took this one meanwhile. Returns the file. Writing twice writes a second run.
     */
    public File write(String mode) throws IOException {
        if (!dir.isDirectory() && !dir.mkdirs()) {
            throw new IOException("cannot create " + dir);
        }
        run = Math.max(run, CardFormat.nextRun(card, date, dir.list()));
        File f = new File(dir, name());
        writeSynced(f, mode);
        written = f;
        run = run + 1;
        return f;
    }

    /**
     * Writes the file again under the same run (FL-10 saves after each pose so a crash loses at most one pose); the
     * first call picks the run as {@link #write(String)} does.
     */
    public File save(String mode) throws IOException {
        if (written == null) {
            File f = write(mode);
            run = run - 1;
            return f;
        }
        writeSynced(written, mode);
        return written;
    }

    /**
     * Writes the header and rows, then flushes and fsyncs, so a power cycle right after (the runbook's session end) or a
     * crash between FL-10 poses never loses a file the screen called written.
     */
    private void writeSynced(File f, String mode) throws IOException {
        try (FileOutputStream out = new FileOutputStream(f);
             Writer w = new OutputStreamWriter(out, StandardCharsets.UTF_8)) {
            rows.write(w, header(mode));
            w.flush();
            out.getFD().sync();
        }
    }

    /** The last file written, or null. */
    public File written() {
        return written;
    }
}
