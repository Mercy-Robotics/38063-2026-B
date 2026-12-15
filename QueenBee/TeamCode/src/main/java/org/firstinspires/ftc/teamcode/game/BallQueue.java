package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * The balls in the robot in physical order (ARCHITECTURE.md 10.2; the queue part of the skeleton {@code BallCounter}):
 * index 0 is the head (at the gate, fired next), the last index is nearest the mouth. Up to {@link #CAPACITY} typed balls
 * (G407), each with its type, entry time, and source; UNKNOWN is kept as a ball (it counts and fires on both piece
 * checks). Preallocated, no allocation per loop; {@link #write} and {@link #read} give a fixed-size log record.
 * <p>
 * This class only keeps the order. Who counts (S2 is the count authority), who types (S1, and the second sample at P1),
 * and when a ball leaves are {@code IndexMachine}'s decisions.
 */
public final class BallQueue {
    /** G407: never CONTROL more than 4 balls. */
    public static final int CAPACITY = 4;

    /** Where a ball's entry came from. Code order is the log order: append only. */
    public enum Source {
        /** S1 saw it enter past the roller. */
        S1,
        /** The left corner pocket sensor (S3) saw it before S1. */
        POCKET,
        /** Pulled from a FLOWER by the shovel (the transitive stack). */
        FLOWER,
        /** A pre-load seeded at INIT. */
        PRELOAD,
        /** Carried over from AUTO (the hand-off). */
        HANDOFF,
        /** The driver's INIT count entry (types UNKNOWN). */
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

    /** Empties the queue. */
    public void clear() {
        for (int i = 0; i < CAPACITY; i++) {
            type[i] = BallType.UNKNOWN;
            entryS[i] = 0.0;
            source[i] = Source.S1;
        }
        size = 0;
    }

    public int size() {
        return size;
    }

    public boolean isEmpty() {
        return size == 0;
    }

    public boolean isFull() {
        return size >= CAPACITY;
    }

    /**
     * A ball entered at the mouth end (the tail). False when full: the queue never holds a 5th ball (the count
     * authority decides what a 5th edge means). A null type is kept as UNKNOWN.
     */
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

    /** The head ball left through the gate (fired). Returns its type, or null when empty. */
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
        size--;
        type[size] = BallType.UNKNOWN;
        entryS[size] = 0.0;
        source[size] = Source.S1;
        return t;
    }

    /** The mouth-end ball left backward (a reverse or a reject). Returns its type, or null when empty. */
    public BallType removeAtMouth() {
        if (size == 0) {
            return null;
        }
        size--;
        BallType t = type[size];
        type[size] = BallType.UNKNOWN;
        entryS[size] = 0.0;
        source[size] = Source.S1;
        return t;
    }

    /** The head ball's type (the one at the gate), or null when empty. */
    public BallType head() {
        return size == 0 ? null : type[0];
    }

    /** The type at {@code i} (0 = head), or null outside the queue. */
    public BallType type(int i) {
        return i >= 0 && i < size ? type[i] : null;
    }

    public double entryS(int i) {
        return i >= 0 && i < size ? entryS[i] : Double.NaN;
    }

    public Source source(int i) {
        return i >= 0 && i < size ? source[i] : null;
    }

    /** Types the ball at {@code i} (typing recovery: the second S1 sample at P1 types the head). False outside the queue. */
    public boolean setType(int i, BallType t) {
        if (i < 0 || i >= size || t == null) {
            return false;
        }
        type[i] = t;
        return true;
    }

    /** Balls still UNKNOWN. */
    public int unknownCount() {
        int n = 0;
        for (int i = 0; i < size; i++) {
            if (type[i] == BallType.UNKNOWN) {
                n++;
            }
        }
        return n;
    }

    /** Replaces the contents with {@code n} UNKNOWN balls (0 to 4) from {@code from} (an INIT entry or a fallback). */
    public void fillUnknown(int n, double nowS, Source from) {
        clear();
        int m = Math.max(0, Math.min(CAPACITY, n));
        for (int i = 0; i < m; i++) {
            addAtMouth(BallType.UNKNOWN, nowS, from);
        }
    }

    /** Copies every field of {@code o}. */
    public void copyFrom(BallQueue o) {
        for (int i = 0; i < CAPACITY; i++) {
            type[i] = o.type[i];
            entryS[i] = o.entryS[i];
            source[i] = o.source[i];
        }
        size = o.size;
    }

    /**
     * The Driver Station line 2 letters in physical order, head first, one per slot (PORT-MAP.md 6.7: {@code P N ? .}):
     * the type's letter for a ball, {@code '.'} for an empty slot. No allocation.
     */
    public void appendLetters(StringBuilder sb) {
        for (int i = 0; i < CAPACITY; i++) {
            if (i > 0) {
                sb.append(' ');
            }
            sb.append(i < size ? type[i].letter() : '.');
        }
    }

    /** Writes the count, then all {@link #CAPACITY} slots (type, entry time, source): a fixed size. */
    public void write(LogRecord r) {
        r.putInt(size);
        for (int i = 0; i < CAPACITY; i++) {
            r.putEnum(type[i]);
            r.putDouble(entryS[i]);
            r.putEnum(source[i]);
        }
    }

    /** Reads what {@link #write} wrote. */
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
