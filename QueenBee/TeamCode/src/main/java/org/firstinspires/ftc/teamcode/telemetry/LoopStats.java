package org.firstinspires.ftc.teamcode.telemetry;

import com.kinetic.KineticInput;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.LoopSection;
import org.firstinspires.ftc.teamcode.core.LoopTimer;
import org.firstinspires.ftc.teamcode.core.TxCounter;

/**
 * The {@code Loop/*} group (ARCHITECTURE.md 5.7): loop health from {@link LoopTimer} and {@link TxCounter}, published by
 * {@link Publisher} every loop with {@code Kinetic.inputs}. Diagnostics only. Filled in place; allocation-free.
 */
public final class LoopStats {
    public long loopIndex;
    @KineticInput(units = "ms") public double dtMs;
    @KineticInput(units = "ms") public double periodMs;
    @KineticInput(units = "ms") public int p50Ms;
    @KineticInput(units = "ms") public int p95Ms;
    @KineticInput(units = "ms") public int p99Ms;
    @KineticInput(units = "ms") public double maxMs;
    public long softOverruns;
    public long hardOverruns;
    public LoopSection slowest = LoopSection.CLOCK;
    public int txTotal;

    /** Copies this loop's numbers. */
    public void fill(LoopContext ctx, LoopTimer timer, TxCounter tx) {
        loopIndex = ctx.loopIndex;
        dtMs = ctx.dtS * 1000.0;
        periodMs = timer.lastPeriodNs() * 1e-6;
        p50Ms = timer.p50Ms();
        p95Ms = timer.p95Ms();
        p99Ms = timer.p99Ms();
        maxMs = timer.maxNs() * 1e-6;
        softOverruns = timer.softOverruns();
        hardOverruns = timer.hardOverruns();
        slowest = timer.lastSlowest();
        txTotal = tx.txTotal();
    }
}
