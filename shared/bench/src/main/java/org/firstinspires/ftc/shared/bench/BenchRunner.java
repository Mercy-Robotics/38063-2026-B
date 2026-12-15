package org.firstinspires.ftc.shared.bench;

import java.util.Arrays;

/**
 * Times a {@link Kernel} (M2-PLAN.md 3.2): {@code setup()}, the warm-up calls, then {@code runs} runs of
 * {@code callsPerRun()} calls each, nanoseconds per run. The one {@code System.nanoTime} user in {@code shared/}. The
 * timed loop allocates nothing: every result array is made before the first run. Bytes per run come from an optional
 * {@link AllocMeter} the caller supplies (the laptop's ThreadMXBean, the hub's own counter), because
 * {@code java.lang.management} does not exist on the hub.
 */
public final class BenchRunner {
    private BenchRunner() {
    }

    /** Bytes allocated so far by the current thread, or a negative number when unknown. */
    public interface AllocMeter {
        long threadAllocatedBytes();
    }

    /** Asked between runs (and every {@link #CANCEL_CHECK_CALLS} warm-up calls): true ends the kernel early. */
    public interface Cancel {
        boolean cancelled();
    }

    /** Warm-up calls between two cancel checks. */
    public static final int CANCEL_CHECK_CALLS = 64;

    /** One kernel's runs. */
    public static final class Result {
        public final String id;
        public final int callsPerRun;
        /** Nanoseconds per run. */
        public final long[] runNs;
        /** Bytes allocated per run; -1 each without a meter. */
        public final long[] runBytes;
        /** The checksum of each run. */
        public final long[] checksums;
        public final long expectedChecksum;

        Result(String id, int callsPerRun, int runs, long expectedChecksum) {
            this.id = id;
            this.callsPerRun = callsPerRun;
            this.runNs = new long[runs];
            this.runBytes = new long[runs];
            this.checksums = new long[runs];
            this.expectedChecksum = expectedChecksum;
        }

        public int runs() {
            return runNs.length;
        }

        /** A copy holding only the first {@code n} runs (a cancelled kernel). */
        Result first(int n) {
            if (n >= runNs.length) {
                return this;
            }
            Result r = new Result(id, callsPerRun, n, expectedChecksum);
            System.arraycopy(runNs, 0, r.runNs, 0, n);
            System.arraycopy(runBytes, 0, r.runBytes, 0, n);
            System.arraycopy(checksums, 0, r.checksums, 0, n);
            return r;
        }

        /** Nanoseconds per call of run {@code r}. */
        public double nsPerCall(int r) {
            return (double) runNs[r] / callsPerRun;
        }

        /** The median over the runs of ns per call (nearest rank: the lower middle for an even count). */
        public double medianNsPerCall() {
            double[] v = new double[runNs.length];
            for (int r = 0; r < v.length; r++) {
                v[r] = nsPerCall(r);
            }
            Arrays.sort(v);
            return v[(v.length + 1) / 2 - 1];
        }

        /** Run-to-run spread: (max - min) / median of ns per call, percent (FL-03 accepts under 10% [est]). */
        public double spreadPct() {
            double min = Double.POSITIVE_INFINITY;
            double max = 0;
            for (int r = 0; r < runNs.length; r++) {
                min = Math.min(min, nsPerCall(r));
                max = Math.max(max, nsPerCall(r));
            }
            return (max - min) / medianNsPerCall() * 100;
        }

        /** True when every run's checksum equals the kernel's expected checksum. */
        public boolean checksumsOk() {
            for (long c : checksums) {
                if (c != expectedChecksum) {
                    return false;
                }
            }
            return true;
        }

        /** The smallest bytes per call over the runs, or -1 without a meter. */
        public double minBytesPerCall() {
            long best = Long.MAX_VALUE;
            for (long b : runBytes) {
                if (b < 0) {
                    return -1;
                }
                best = Math.min(best, b);
            }
            return (double) best / callsPerRun;
        }
    }

    /** Sets up and times {@code k}: its warm-up calls, then {@code runs} runs. {@code meter} may be null. */
    public static Result run(Kernel k, int runs, AllocMeter meter) {
        return run(k, runs, meter, null);
    }

    /**
     * As {@link #run(Kernel, int, AllocMeter)}, but {@code cancel} (may be null) is asked before each run and during
     * the warm-up: once it says true, the result holds only the runs completed so far (possibly none), so a stopped
     * FL-03 ends within one run instead of one kernel.
     */
    public static Result run(Kernel k, int runs, AllocMeter meter, Cancel cancel) {
        if (runs < 1) {
            throw new IllegalArgumentException("at least one run");
        }
        k.setup();
        Result res = new Result(k.id(), k.callsPerRun(), runs, k.expectedChecksum());
        long sink = 0;
        int warm = k.warmupCalls();
        for (int i = 0; i < warm; i++) {
            if (cancel != null && i % CANCEL_CHECK_CALLS == 0 && cancel.cancelled()) {
                return res.first(0);
            }
            sink += k.call(i % k.callsPerRun());
        }
        int calls = k.callsPerRun();
        for (int r = 0; r < runs; r++) {
            if (cancel != null && cancel.cancelled()) {
                Blackhole.consume(sink);
                return res.first(r);
            }
            long b0 = meter == null ? -1 : meter.threadAllocatedBytes();
            long t0 = System.nanoTime();
            long sum = 0;
            for (int i = 0; i < calls; i++) {
                sum += k.call(i);
            }
            long t1 = System.nanoTime();
            long b1 = meter == null ? -1 : meter.threadAllocatedBytes();
            res.runNs[r] = t1 - t0;
            res.runBytes[r] = b0 < 0 || b1 < 0 ? -1 : b1 - b0;
            res.checksums[r] = sum;
        }
        Blackhole.consume(sink);
        return res;
    }

    /** The checksum of one run without timing (setup is the caller's). */
    public static long checksum(Kernel k) {
        long sum = 0;
        for (int i = 0; i < k.callsPerRun(); i++) {
            sum += k.call(i);
        }
        return sum;
    }

    /** Keeps a value alive so the JIT cannot drop the warm-up. */
    static final class Blackhole {
        static volatile long sink;

        static void consume(long v) {
            sink = v;
        }

        private Blackhole() {
        }
    }
}
