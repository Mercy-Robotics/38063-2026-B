package org.firstinspires.ftc.teamcode.logging;

import java.lang.reflect.Method;

/**
 * Bytes allocated by the current thread (TEST-PLAN.md 3.6: the template's ThreadMXBean method, read by reflection
 * because the Android compile classpath lacks {@code java.lang.management}). The reflective read itself allocates about
 * 1.6 KB, so {@link #measure} subtracts the calibrated cost of an empty measurement.
 */
public final class AllocMeter {
    private final Object bean;
    private final Method bytes;
    private long overhead;

    private AllocMeter(Object bean, Method bytes) {
        this.bean = bean;
        this.bytes = bytes;
    }

    /** A meter, or null where the JVM cannot report per-thread allocation. */
    public static AllocMeter create() {
        try {
            Object bean = Class.forName("java.lang.management.ManagementFactory").getMethod("getThreadMXBean")
                    .invoke(null);
            Class<?> sun = Class.forName("com.sun.management.ThreadMXBean");
            if (!sun.isInstance(bean) || !(Boolean) sun.getMethod("isThreadAllocatedMemorySupported").invoke(bean)) {
                return null;
            }
            sun.getMethod("setThreadAllocatedMemoryEnabled", boolean.class).invoke(bean, true);
            AllocMeter m = new AllocMeter(bean, sun.getMethod("getThreadAllocatedBytes", long.class));
            long best = Long.MAX_VALUE;
            Runnable empty = () -> { };
            for (int i = 0; i < 200; i++) {
                best = Math.min(best, m.window(empty));
            }
            m.overhead = best;
            return m;
        } catch (ReflectiveOperationException | RuntimeException e) {
            return null;
        }
    }

    private long raw() {
        try {
            return (Long) bytes.invoke(bean, Thread.currentThread().getId());
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException(e);
        }
    }

    /** Bytes {@code work} allocated on this thread, the meter's own cost removed. */
    public long measure(Runnable work) {
        return Math.max(0, window(work) - overhead);
    }

    /**
     * Steady-state bytes of {@code work}: measures up to {@code maxWindows} windows and returns the first that allocated
     * nothing, or the smallest. The desktop JVM's tiered JIT can allocate while it compiles and deoptimizes during the
     * first windows after a warm-up (seen: tens of KB once, then 0); {@code windows} receives every window's bytes.
     */
    public long steadyState(Runnable work, int maxWindows, long[] windows) {
        long best = Long.MAX_VALUE;
        for (int w = 0; w < maxWindows; w++) {
            long b = measure(work);
            if (windows != null && w < windows.length) {
                windows[w] = b;
            }
            best = Math.min(best, b);
            if (b == 0) {
                break;
            }
        }
        return best;
    }

    private long window(Runnable work) {
        long a = raw();
        work.run();
        long b = raw();
        return b - a;
    }
}
