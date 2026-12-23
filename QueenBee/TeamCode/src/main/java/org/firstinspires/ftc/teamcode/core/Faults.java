package org.firstinspires.ftc.teamcode.core;

/**
 * Per-device fault counters and connected flags for the INIT report, Robot Check, and the Driver Station. A hardware IO
 * counts every caught SDK exception here instead of throwing. Allocation-free after registration.
 */
public final class Faults {
    public static final int CAPACITY = 64;

    private final String[] names = new String[CAPACITY];
    private final long[] counts = new long[CAPACITY];
    private final boolean[] connected = new boolean[CAPACITY];
    private int size;

    /** Registers a device as connected and returns its id. Not for the loop path. */
    public int register(String device) {
        for (int i = 0; i < size; i++) {
            if (names[i].equals(device)) {
                return i;
            }
        }
        if (size >= CAPACITY) {
            throw new IllegalStateException("more than " + CAPACITY + " devices");
        }
        names[size] = device;
        connected[size] = true;
        return size++;
    }

    public void fault(int id) {
        counts[id]++;
        connected[id] = false;
    }

    public void setConnected(int id, boolean on) {
        connected[id] = on;
    }

    public boolean connected(int id) {
        return connected[id];
    }

    public long count(int id) {
        return counts[id];
    }

    public String name(int id) {
        return names[id];
    }

    public int size() {
        return size;
    }

    public long total() {
        long n = 0;
        for (int i = 0; i < size; i++) {
            n += counts[i];
        }
        return n;
    }
}
