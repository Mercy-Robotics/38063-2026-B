package org.firstinspires.ftc.shared.bench;

import java.lang.reflect.Method;

/**
 * The laptop's {@link BenchRunner.AllocMeter}: the current thread's allocated bytes from the ThreadMXBean, read by
 * reflection (the Android compile classpath lacks {@code java.lang.management}). Null where the JVM cannot report it.
 */
final class ThreadAlloc implements BenchRunner.AllocMeter {
    private final Object bean;
    private final Method bytes;
    private final long id;
    /** Bytes an empty window reports (the reflective reads' own cost), the smallest of 200. */
    private long overhead;

    private ThreadAlloc(Object bean, Method bytes) {
        this.bean = bean;
        this.bytes = bytes;
        this.id = Thread.currentThread().getId();
    }

    static ThreadAlloc create() {
        try {
            Object bean = Class.forName("java.lang.management.ManagementFactory").getMethod("getThreadMXBean")
                    .invoke(null);
            Class<?> sun = Class.forName("com.sun.management.ThreadMXBean");
            if (!sun.isInstance(bean) || !(Boolean) sun.getMethod("isThreadAllocatedMemorySupported").invoke(bean)) {
                return null;
            }
            sun.getMethod("setThreadAllocatedMemoryEnabled", boolean.class).invoke(bean, true);
            ThreadAlloc m = new ThreadAlloc(bean, sun.getMethod("getThreadAllocatedBytes", long.class));
            long best = Long.MAX_VALUE;
            for (int i = 0; i < 200; i++) {
                long a = m.threadAllocatedBytes();
                long b = m.threadAllocatedBytes();
                best = Math.min(best, b - a);
            }
            m.overhead = best;
            return m;
        } catch (ReflectiveOperationException | RuntimeException e) {
            return null;
        }
    }

    /** The meter's own bytes per window (subtract it from a window's difference). */
    long overhead() {
        return overhead;
    }

    /** Bytes {@code calls} calls of a set-up kernel allocate, the meter's cost removed (never below 0). */
    long window(Kernel k, int first, int calls) {
        long a = threadAllocatedBytes();
        long sink = 0;
        for (int i = 0; i < calls; i++) {
            sink += k.call((first + i) % k.callsPerRun());
        }
        long b = threadAllocatedBytes();
        last = sink;
        return Math.max(0, b - a - overhead);
    }

    static volatile long last;

    @Override
    public long threadAllocatedBytes() {
        try {
            return (Long) bytes.invoke(bean, id);
        } catch (ReflectiveOperationException e) {
            return -1;
        }
    }
}
