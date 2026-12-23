package org.firstinspires.ftc.teamcode.core;

/**
 * Named, leveled, edge-triggered alerts: only a raise or a clear edge writes an event, so a lasting condition costs one
 * line. Allocation-free after registration.
 */
public final class Alerts {
    /** Most severe last. */
    public enum Level { INFO, WARNING, ERROR }

    public static final int CAPACITY = 128;
    public static final int EVENT_CAPACITY = 64;

    private static final Level[] LEVELS = Level.values();

    private final String[] names = new String[CAPACITY];
    private final Level[] levels = new Level[CAPACITY];
    private final boolean[] active = new boolean[CAPACITY];
    private final String[] details = new String[CAPACITY];
    private int count;
    private long loopIndex;

    private final int[] eventId = new int[EVENT_CAPACITY];
    private final boolean[] eventRaised = new boolean[EVENT_CAPACITY];
    private final long[] eventLoop = new long[EVENT_CAPACITY];
    private int eventNext;
    private long eventTotal;

    /** Registers an alert, or returns the id it already has. Not for the loop path. */
    public int register(String name, Level level) {
        int id = find(name);
        if (id >= 0) {
            return id;
        }
        if (count >= CAPACITY) {
            throw new IllegalStateException("more than " + CAPACITY + " alerts");
        }
        names[count] = name;
        levels[count] = level;
        return count++;
    }

    /** The id of a registered alert, or -1. */
    public int find(String name) {
        for (int i = 0; i < count; i++) {
            if (names[i].equals(name)) {
                return i;
            }
        }
        return -1;
    }

    public void setLoop(long loopIndex) {
        this.loopIndex = loopIndex;
    }

    public void raise(int id) {
        if (!active[id]) {
            active[id] = true;
            event(id, true);
        }
    }

    /** Raises an alert; the detail text is kept only on the edge. */
    public void raise(int id, String detail) {
        if (!active[id]) {
            details[id] = detail;
        }
        raise(id);
    }

    public void clear(int id) {
        if (active[id]) {
            active[id] = false;
            event(id, false);
        }
    }

    public void set(int id, boolean on) {
        if (on) {
            raise(id);
        } else {
            clear(id);
        }
    }

    /** Clears every alert without an event. */
    public void resetOpMode() {
        for (int i = 0; i < count; i++) {
            active[i] = false;
            details[i] = null;
        }
    }

    public boolean isActive(int id) {
        return active[id];
    }

    public int size() {
        return count;
    }

    public String name(int id) {
        return names[id];
    }

    public Level level(int id) {
        return levels[id];
    }

    public String detail(int id) {
        return details[id];
    }

    public int activeCount() {
        int n = 0;
        for (int i = 0; i < count; i++) {
            if (active[i]) {
                n++;
            }
        }
        return n;
    }

    /** The most severe active level, or null. */
    public Level highestActive() {
        Level best = null;
        for (int i = 0; i < count; i++) {
            if (active[i] && (best == null || levels[i].ordinal() > best.ordinal())) {
                best = levels[i];
            }
        }
        return best;
    }

    /** Fills {@code out} with the active ids, most severe first, then by registration order; returns the count. */
    public int activeSorted(int[] out) {
        int n = 0;
        for (int lv = LEVELS.length - 1; lv >= 0; lv--) {
            for (int i = 0; i < count && n < out.length; i++) {
                if (active[i] && levels[i].ordinal() == lv) {
                    out[n++] = i;
                }
            }
        }
        return n;
    }

    public long eventTotal() {
        return eventTotal;
    }

    public int eventCount() {
        return (int) Math.min(eventTotal, EVENT_CAPACITY);
    }

    /** Alert id of event {@code i}, oldest first. */
    public int eventId(int i) {
        return eventId[ringIndex(i)];
    }

    public boolean eventRaised(int i) {
        return eventRaised[ringIndex(i)];
    }

    public long eventLoop(int i) {
        return eventLoop[ringIndex(i)];
    }

    private int ringIndex(int i) {
        int n = eventCount();
        return (int) ((eventNext - n + i + EVENT_CAPACITY) % EVENT_CAPACITY);
    }

    private void event(int id, boolean raised) {
        eventId[eventNext] = id;
        eventRaised[eventNext] = raised;
        eventLoop[eventNext] = loopIndex;
        eventNext = (eventNext + 1) % EVENT_CAPACITY;
        eventTotal++;
    }
}
