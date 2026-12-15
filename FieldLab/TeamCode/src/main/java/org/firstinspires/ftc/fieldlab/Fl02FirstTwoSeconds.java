package org.firstinspires.ftc.fieldlab;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.shared.bench.Kernel;
import org.firstinspires.ftc.shared.bench.Kernels;
import org.firstinspires.ftc.shared.bench.TxMix;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Loop;

import java.io.File;

/**
 * FL-02 First Two Seconds (Read; TEST-PLAN.md 8.4 FL-02, M2-PLAN.md 4.3, FIELDLAB-RUNBOOK.md 3.5 step 3): the loop
 * periods of the first 2 s after START, over 20 runs that alternate by themselves between a kernel warm-up in INIT
 * ({@code warm}: K1 to K5's warm-up calls) and none ({@code cold}). The loop runs the QUIET mix with every write on the
 * spare ports (spares-only: the CH motor writes go to the CH spare CR servo), so nothing moves and no countdown delays
 * the first loop. Rows are FL-02 rows with {@code mix} = {@code FIRST2S} and {@code variant} = {@code warm} or
 * {@code cold}; the header's {@code mode} is {@code firstTwoS/warm} or {@code firstTwoS/cold}.
 */
@TeleOp(name = "FL-02 First Two Seconds", group = "FieldLab")
public class Fl02FirstTwoSeconds extends FieldLabOpMode {
    static final double RECORD_S = 2.0;
    static final String MIX = CardFormat.FL02_MIX_FIRST_TWO_S;
    /** The kernels warmed in INIT on a warm run [est: K1 to K5, the loop-thread kernels]. */
    static final int WARM_KERNELS = 5;

    /** Runs since the app started: even = warm, odd = cold (the alternation survives between OpMode runs). */
    private static int runs;

    private boolean warm;
    private MixRunner runner;
    private CardFile file;
    private LoopRecorder rec;
    private long loop;
    private boolean done;
    private String result = "";
    private int mainTid = -1;
    private long warmNs;

    @Override
    protected String card() {
        return "FL-02 First Two Seconds";
    }

    @Override
    protected FieldLabGuard.Kind kind() {
        return FieldLabGuard.Kind.READ;
    }

    @Override
    protected boolean readsPinpoint() {
        return true;
    }

    @Override
    protected void onInit() {
        warm = runs % 2 == 0;
        runs++;
        runner = new MixRunner(dev, guard, true);
        file = CardFile.open(CardFormat.FL02, 4_000).hub(dev.firmwareLine());
        String variant = warm ? Loop.WARM : Loop.COLD;
        rec = new LoopRecorder(file.rows(), MIX, variant);
        if (warm) {
            long t0 = System.nanoTime();
            Kernel[] all = Kernels.all();
            for (int k = 0; k < WARM_KERNELS && k < all.length; k++) {
                all[k].setup();
                for (int i = 0; i < all[k].warmupCalls(); i++) {
                    all[k].call(i % all[k].callsPerRun());
                }
            }
            warmNs = System.nanoTime() - t0;
        }
        screen.file(file.name());
    }

    @Override
    protected void onLoop(long nowNs) {
        if (done || !guard.running()) {
            return;
        }
        if (loop == 0) {
            mainTid = ThreadFacts.myTid();
        }
        rec.record(nowNs, 0L, 0L);
        runner.run(TxMix.QUIET, loop++);
        if (rec.elapsedS(nowNs) >= RECORD_S) {
            done = true;
            dev.zeroAll();
            write(CardFormat.H_END_DONE);
        }
    }

    private void write(String how) {
        String variant = warm ? Loop.WARM : Loop.COLD;
        file.put(Loop.MAIN_CGROUP, ThreadFacts.cgroup(mainTid));
        file.put(Loop.WORKER_CGROUP, "none");
        file.put(Loop.MAIN_PRIORITY, ThreadFacts.priority(mainTid, null));
        file.put(Loop.WORKER_PRIORITY, "none");
        file.put("trial", Integer.toString(runs));
        file.put("warmupMs", Long.toString(warmNs / 1_000_000L));
        file.put("writes", "spares");
        file.put(CardFormat.H_MISSING, runner.missing());
        file.put(CardFormat.H_END, how);
        try {
            File out = file.write(Loop.FIRST_TWO_S + "/" + variant);
            result = "Wrote " + out.getName() + " (" + variant + ", " + rec.loops() + " loops). Stop, then INIT again.";
            screen.file(out.getName());
        } catch (Exception e) {
            result = "FILE NOT WRITTEN: " + e.getMessage();
        }
    }

    @Override
    protected void onGuardStop() {
        if (!done && loop > 0) {
            done = true;
            write("stopped: " + guard.stopReason());
        }
    }

    @Override
    protected void onScreen() {
        screen.step((warm ? "warm" : "cold") + " run " + runs + " (the next run is " + (warm ? "cold" : "warm") + ")");
        if (!result.isEmpty()) {
            screen.line(result);
        } else {
            screen.line("INIT, wait 5 s, START, wait 3 s, stop. Repeat 20 times.");
        }
    }
}
