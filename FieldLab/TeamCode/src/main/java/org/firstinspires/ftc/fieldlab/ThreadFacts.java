package org.firstinspires.ftc.fieldlab;

import java.io.BufferedReader;
import java.io.FileReader;
import java.io.IOException;

/**
 * Thread and runtime facts for FL-02 (TEST-PLAN.md 8.4): a thread's CPU group ({@code /proc/self/task/<tid>/cgroup}),
 * its Linux priority, and the ART GC counters ({@code art.gc.*}). Every call is safe off the hub: a missing file or
 * counter gives "?" or -1.
 */
final class ThreadFacts {
    private ThreadFacts() {
    }

    /** The calling thread's Linux thread id, or -1. */
    static int myTid() {
        try {
            return android.os.Process.myTid();
        } catch (Throwable t) {
            return -1;
        }
    }

    /** The Linux (nice) priority of a thread, or "?". Also the Java priority of the calling thread when asked. */
    static String priority(int tid, Thread javaThread) {
        String nice;
        try {
            nice = Integer.toString(android.os.Process.getThreadPriority(tid));
        } catch (Throwable t) {
            nice = "?";
        }
        return "nice " + nice + " java " + (javaThread == null ? "?" : Integer.toString(javaThread.getPriority()));
    }

    /** The cgroup lines of a thread joined with ';' (no commas), or "?". */
    static String cgroup(int tid) {
        if (tid < 0) {
            return "?";
        }
        StringBuilder b = new StringBuilder();
        try (BufferedReader r = new BufferedReader(new FileReader("/proc/self/task/" + tid + "/cgroup"))) {
            for (String line; (line = r.readLine()) != null; ) {
                b.append(b.length() == 0 ? "" : ";").append(line.trim().replace(',', ' '));
            }
        } catch (IOException | RuntimeException e) {
            return "?";
        }
        return b.length() == 0 ? "?" : b.toString();
    }

    /** An ART runtime counter as a long ("art.gc.gc-count", "art.gc.blocking-gc-time" in ms), or -1. */
    static long gcStat(String name) {
        try {
            String v = android.os.Debug.getRuntimeStat(name);
            return v == null ? -1L : Long.parseLong(v.trim());
        } catch (Throwable t) {
            return -1L;
        }
    }

    static final String GC_COUNT = "art.gc.gc-count";
    static final String GC_BLOCKING_TIME_MS = "art.gc.blocking-gc-time";
}
