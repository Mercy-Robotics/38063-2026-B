package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * The balls in the robot in physical order: index 0 is the head (at the gate, fired next), the last is nearest the
 * mouth. {@code IndexMachine} decides what enters and leaves.
 */
public final class BallQueue {
    /** G407: never CONTROL more than 4 balls. */
    public static final int CAPACITY = 4;

    /** Where a ball's entry came from. Code order is the log order: append only. */
    public enum Source {
        /** S1 saw it enter past the roller. */
        S1,
        /** S3, the left corner pocket sensor, saw it before S1. */
        POCKET,
        /** Pulled from a FLOWER by the shovel. */
        FLOWER,
        /** A pre-load seeded at INIT. */
        PRELOAD,
        /** Carried over from AUTO. */
        HANDOFF,
        /** The driver's INIT count entry. */
        DRIVER;

        private static final Source[] VALUES = values();

        static Source of(int ordinal) {
            return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : S1;
        }
    }

    private static final BallType[] TYPES = BallType.values();

    private final BallType[] type = new BallType[CAPACITY];
    private final double[] entryS = new double[CAPACITY];
    private final Source[] source = new Source[CAPACITY];
    private int size;

    public BallQueue() {
        clear();
    }

    public void clear() {
        for (int i = 0; i < CAPACITY; i++) {
            clearSlot(i);
        }
        size = 0;
    }

    private void clearSlot(int i) {
        type[i] = BallType.UNKNOWN;
        entryS[i] = 0.0;
        source[i] = Source.S1;
    }

    public int size() {
        return size;
    }

    public boolean isEmpty() {
        return size == 0;
    }

    /** False when full. A null type is kept as UNKNOWN. */
    public boolean addAtMouth(BallType t, double nowS, Source from) {
        if (size >= CAPACITY) {
            return false;
        }
        type[size] = t == null ? BallType.UNKNOWN : t;
        entryS[size] = nowS;
        source[size] = from == null ? Source.S1 : from;
        size++;
        return true;
    }

    public BallType removeHead() {
        if (size == 0) {
            return null;
        }
        BallType t = type[0];
        for (int i = 1; i < size; i++) {
            type[i - 1] = type[i];
            entryS[i - 1] = entryS[i];
            source[i - 1] = source[i];
        }
        clearSlot(--size);
        return t;
    }

    public BallType removeAtMouth() {
        if (size == 0) {
            return null;
        }
        BallType t = type[size - 1];
        clearSlot(--size);
        return t;
    }

    /** Null when empty. */
    public BallType head() {
        return size == 0 ? null : type[0];
    }

    public BallType type(int i) {
        return i >= 0 && i < size ? type[i] : null;
    }

    public double entryS(int i) {
        return i >= 0 && i < size ? entryS[i] : Double.NaN;
    }

    public Source source(int i) {
        return i >= 0 && i < size ? source[i] : null;
    }

    /** False outside the queue. */
    public boolean setType(int i, BallType t) {
        if (i < 0 || i >= size || t == null) {
            return false;
        }
        type[i] = t;
        return true;
    }

    public void fillUnknown(int n, double nowS, Source from) {
        clear();
        int m = Math.max(0, Math.min(CAPACITY, n));
        for (int i = 0; i < m; i++) {
            addAtMouth(BallType.UNKNOWN, nowS, from);
        }
    }

    public void copyFrom(BallQueue o) {
        for (int i = 0; i < CAPACITY; i++) {
            type[i] = o.type[i];
            entryS[i] = o.entryS[i];
            source[i] = o.source[i];
        }
        size = o.size;
    }

    /** One letter per slot, head first; '.' for an empty slot. */
    public void appendLetters(StringBuilder sb) {
        for (int i = 0; i < CAPACITY; i++) {
            if (i > 0) {
                sb.append(' ');
            }
            sb.append(i < size ? type[i].letter() : '.');
        }
    }

    /** A fixed size: every slot is written. */
    public void write(LogRecord r) {
        r.putInt(size);
        for (int i = 0; i < CAPACITY; i++) {
            r.putEnum(type[i]);
            r.putDouble(entryS[i]);
            r.putEnum(source[i]);
        }
    }

    public void read(LogRecord r) {
        size = r.getCount(CAPACITY);
        for (int i = 0; i < CAPACITY; i++) {
            BallType t = r.getEnum(TYPES);
            type[i] = t == null ? BallType.UNKNOWN : t;
            entryS[i] = r.getDouble();
            source[i] = Source.of(r.getByte());
        }
    }
}
