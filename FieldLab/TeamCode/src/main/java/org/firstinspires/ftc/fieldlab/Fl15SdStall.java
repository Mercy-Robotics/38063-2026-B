package org.firstinspires.ftc.fieldlab;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Sd;

import java.io.File;
import java.util.Locale;

/**
 * FL-15 SD Stall (Read, nothing moves; TEST-PLAN.md 8.4 FL-15, M2-PLAN.md 4.3, FIELDLAB-RUNBOOK.md 3.4): 600-byte and
 * then 2,000-byte records at 50 Hz for 10 minutes each through {@link SdWriterCopy} (the log writer's write and
 * {@code fsync} pattern, G8), {@code fsync} every 1 s, to {@code /sdcard} (the Control Hub's internal storage, where
 * Queen Bee logs: the {@code good} case; it has no card slot, so the {@code slow} case runs only if the team ever logs
 * to other storage). One FL-15 file per record size (mode {@code good/600}, {@code good/2000}); each row is one writer
 * pass: {@code card} = the storage case, {@code tNs} from the phase start, the bytes written, the write and the
 * {@code fsync} time (0 when the pass did not sync). The scratch file is deleted after each phase.
 */
@TeleOp(name = "FL-15 SD Stall", group = "FieldLab")
public class Fl15SdStall extends FieldLabOpMode {
    public static final int[] RECORD_BYTES = {600, 2000};
    public static final double PHASE_S = 600.0;
    public static final double RATE_HZ = 50.0;
    public static final double SYNC_PERIOD_S = 1.0;
    /** Ring: 4 s of records [est]; a full ring drops records (counted in the header). */
    static final double RING_S = 4.0;
    static final int MAX_PASSES = 80_000;

    private int phase;
    private SdWriterCopy writer;
    private File scratch;
    private long phaseStartNs;
    private long nextRecordNs;
    private boolean stopping;
    private boolean done;
    private final StringBuilder results = new StringBuilder();

    @Override
    protected String card() {
        return "FL-15 SD Stall";
    }

    @Override
    protected FieldLabGuard.Kind kind() {
        return FieldLabGuard.Kind.READ;
    }

    @Override
    protected void onLoop(long nowNs) {
        if (done || !guard.running()) {
            return;
        }
        if (writer == null) {
            startPhase(nowNs);
            return;
        }
        if (!stopping) {
            while (nowNs - nextRecordNs >= 0) {
                writer.offer(nextRecordNs);
                nextRecordNs += (long) (1e9 / RATE_HZ);
            }
            if (seconds(phaseStartNs, nowNs) >= PHASE_S) {
                stopping = true;
                writer.requestStop();
            }
        } else if (writer.stopped()) {
            endPhase();
        }
    }

    private void startPhase(long nowNs) {
        int bytes = RECORD_BYTES[phase];
        try {
            scratch = new File(CardFormat.HUB_DIR, "fl15-scratch-" + bytes + ".bin");
            writer = new SdWriterCopy(new SdWriterCopy.FileSink(scratch), bytes,
                    (int) (bytes * RATE_HZ * RING_S), MAX_PASSES, System::nanoTime, SYNC_PERIOD_S);
        } catch (Exception e) {
            results.append("Phase ").append(bytes).append(" B: cannot open the scratch file: ")
                    .append(e.getMessage()).append('\n');
            done = true;
            return;
        }
        writer.start();
        phaseStartNs = nowNs;
        nextRecordNs = nowNs;
        stopping = false;
    }

    private void endPhase() {
        int bytes = RECORD_BYTES[phase];
        CardFile file = CardFile.open(CardFormat.FL15, writer.passes() + 4).hub(dev.firmwareLine());
        CsvTable.Writer w = file.rows();
        for (int i = 0; i < writer.passes(); i++) {
            if (w.row() >= 0) {
                w.set(0, Sd.GOOD).set(1, i).set(2, writer.passStartNs(i) - phaseStartNs).set(3, writer.passBytes(i))
                        .set(4, writer.passWriteNs(i)).set(5, writer.passSyncNs(i));
            }
        }
        file.put(CardFormat.H_RECORD_BYTES, Integer.toString(bytes));
        file.put("rateHz", String.format(Locale.US, "%.0f", RATE_HZ));
        file.put("syncPeriodS", String.format(Locale.US, "%.1f", SYNC_PERIOD_S));
        file.put("storage", "internal /sdcard");
        file.put("offered", Long.toString(writer.offered()));
        file.put(CardFormat.H_RECORDS_DROPPED, Long.toString(writer.dropped()));
        file.put("failed", writer.failed() ? writer.failure() : "no");
        try {
            File out = file.write(Sd.GOOD + "/" + bytes);
            results.append(String.format(Locale.US, "%d B: wrote %s (%d passes, %d dropped)%n", bytes, out.getName(),
                    writer.passes(), writer.dropped()));
            screen.file(out.getName());
        } catch (Exception e) {
            results.append(bytes).append(" B: FILE NOT WRITTEN: ").append(e.getMessage()).append('\n');
        }
        if (scratch != null && !scratch.delete()) {
            results.append("scratch file not deleted: ").append(scratch.getName()).append('\n');
        }
        writer = null;
        phase++;
        if (phase >= RECORD_BYTES.length) {
            done = true;
        }
    }

    @Override
    protected void onGuardStop() {
        stopWriter();
    }

    @Override
    protected void onStop() {
        stopWriter();
    }

    private void stopWriter() {
        if (writer != null && !done) {
            writer.requestStop();
            try {
                writer.awaitStop(5_000L);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            endPhase();
            done = true;
        }
    }

    @Override
    protected void onScreen() {
        if (writer != null) {
            screen.step(RECORD_BYTES[phase] + "-byte records at 50 Hz");
            screen.progress(String.format(Locale.US, "%.0f of %.0f s, %d records, %d dropped",
                    seconds(phaseStartNs, System.nanoTime()), PHASE_S, writer.offered(), writer.dropped()));
        } else {
            screen.step(done ? "done" : started() ? "starting" : "INIT, then START; do not pull files while it runs");
        }
        for (String l : results.toString().split("\n")) {
            if (!l.isEmpty()) {
                screen.line(l);
            }
        }
    }
}
