package org.firstinspires.ftc.fieldlab;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.shared.bench.BenchRunner;
import org.firstinspires.ftc.shared.bench.Kernel;
import org.firstinspires.ftc.shared.bench.Kernels;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;

import java.io.File;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicReferenceArray;

/**
 * FL-03 CPU Factor (Read, nothing moves; TEST-PLAN.md 8.4 FL-03, M2-PLAN.md 4.3 and G3): K1 to K7 (and K7's grid
 * build) by {@link BenchRunner} with the same per-kernel call counts as the laptop's {@code BenchKernelsTest}, 20 runs
 * each after the kernel's warm-up. The kernels run on a background thread so the OpMode loop stays responsive; X, B,
 * BACK, or the Driver Station's stop ends the run after the current run of the current kernel (never a whole kernel),
 * and the bench thread itself writes the partial file, so {@code stop()} never waits on the bench (it joins for at most
 * {@link #STOP_JOIN_MS}). Rows {@code kernel,run,calls,ns,bytes} (bytes per run from the hub's allocation counter when
 * it works, else -1).
 */
@TeleOp(name = "FL-03 CPU Factor", group = "FieldLab")
public class Fl03CpuFactor extends FieldLabOpMode {
    public static final int RUNS = 20;
    /** The longest {@code stop()} waits for the bench thread to write its partial file, ms. */
    static final long STOP_JOIN_MS = 500L;

    private volatile boolean cancel;
    private volatile int kernelAt;
    private volatile boolean finished;
    private volatile String result = "";
    /** Written on the bench thread, read on the OpMode thread (an atomic array publishes each line safely). */
    private final AtomicReferenceArray<String> lines = new AtomicReferenceArray<>(Kernels.IDS.length);
    private Thread bench;

    @Override
    protected String card() {
        return "FL-03 CPU Factor";
    }

    @Override
    protected FieldLabGuard.Kind kind() {
        return FieldLabGuard.Kind.READ;
    }

    @Override
    protected void onLoop(long nowNs) {
        if (bench == null && guard.running()) {
            final CardFile file = CardFile.open(CardFormat.FL03, Kernels.IDS.length * RUNS + 8).hub(dev.firmwareLine());
            screen.file(file.name());
            bench = new Thread(() -> runAll(file), "FlBench");
            bench.setDaemon(true);
            bench.start();
        }
    }

    private void runAll(CardFile file) {
        BenchRunner.AllocMeter meter = HubAlloc.meter();
        CsvTable.Writer w = file.rows();
        Kernel[] all = Kernels.all();
        StringBuilder mismatched = new StringBuilder();
        for (int k = 0; k < all.length && !cancel; k++) {
            kernelAt = k;
            BenchRunner.Result r = BenchRunner.run(all[k], RUNS, meter, () -> cancel);
            if (r.runs() == 0) {
                break; // cancelled before the first run of this kernel
            }
            if (!r.checksumsOk()) {
                mismatched.append(mismatched.length() == 0 ? "" : " ").append(r.id);
            }
            for (int run = 0; run < r.runs(); run++) {
                if (w.row() >= 0) {
                    w.set(0, r.id).set(1, run).set(2, r.callsPerRun).set(3, r.runNs[run]).set(4, r.runBytes[run]);
                }
            }
            lines.set(k, String.format(Locale.US, "%s: %.0f ns/call, spread %.1f%%%s%s", r.id, r.medianNsPerCall(),
                    r.spreadPct(), r.checksumsOk() ? "" : " CHECKSUM MISMATCH",
                    r.runs() < RUNS ? " (" + r.runs() + " of " + RUNS + " runs)" : ""));
        }
        // The hub ran the laptop's work only when every checksum equals the pin (ANALYZE warns otherwise).
        file.put(CardFormat.H_CHECKSUMS, mismatched.length() == 0 ? CardFormat.CHECKSUMS_OK : mismatched.toString());
        file.put("allocMeter", meter == null ? "none" : "Debug.getThreadAllocSize");
        file.put("runsPerKernel", Integer.toString(RUNS));
        file.put("threadPriority", Integer.toString(Thread.currentThread().getPriority()));
        try {
            File out = file.write(cancel ? "partial" : "all");
            result = "Wrote " + out.getName() + (cancel ? " (stopped early)" : "");
        } catch (Exception e) {
            result = "FILE NOT WRITTEN: " + e.getMessage();
        }
        finished = true;
    }

    @Override
    protected void onGuardStop() {
        cancel = true;
    }

    @Override
    protected void onStop() {
        cancel = true;
        if (bench != null) {
            try {
                bench.join(STOP_JOIN_MS); // the current run ends, then the bench thread writes the file itself
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
    }

    @Override
    protected void onScreen() {
        if (bench == null) {
            screen.step(started() ? "starting" : "INIT, then START; leave it alone until done");
        } else {
            screen.step(finished ? "done" : "kernel " + (kernelAt + 1) + " of " + Kernels.IDS.length + " ("
                    + Kernels.IDS[kernelAt] + ")");
        }
        for (int k = 0; k < lines.length(); k++) {
            String l = lines.get(k);
            if (l != null) {
                screen.line(l);
            }
        }
        if (!result.isEmpty()) {
            screen.line(result);
        }
    }

    /** The hub's per-thread allocation counter as a {@link BenchRunner.AllocMeter}, or null when it does not count. */
    static final class HubAlloc {
        private HubAlloc() {
        }

        @SuppressWarnings("deprecation")
        static BenchRunner.AllocMeter meter() {
            try {
                android.os.Debug.startAllocCounting();
                long a = android.os.Debug.getThreadAllocSize();
                byte[] probe = new byte[4096];
                long b = android.os.Debug.getThreadAllocSize();
                if (probe.length > 0 && b - a >= 4096) {
                    return android.os.Debug::getThreadAllocSize;
                }
            } catch (Throwable t) {
                // No counter on this runtime.
            }
            return null;
        }
    }
}
