package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * One practice shot with a known result (SHOT-PHYSICS.md 15): the full {@link ShotInputs}, the solution with the
 * check's prediction, the operator's result and miss direction, and the ball lot and age (championship S9), so an eta
 * drift from worn balls shows in the log instead of hiding in the trims. Preallocated; {@link #write} and {@link #read}
 * round-trip through a {@link LogRecord}. Only {@link ShotTrim} learns from it, and only outside {@code MATCH_LOCK}.
 */
public final class ShotRecord {
    /** Result codes (the operator's gamepad marks, section 15). */
    public static final int RESULT_NONE = 0;
    public static final int RESULT_MADE = 1;
    public static final int RESULT_MISS = 2;

    /** Miss directions (bits; a miss may be long and left). */
    public static final int MISS_LONG = 1;
    public static final int MISS_SHORT = 1 << 1;
    public static final int MISS_LEFT = 1 << 2;
    public static final int MISS_RIGHT = 1 << 3;

    public final ShotInputs inputs = new ShotInputs();
    public final ShotSolution solution = new ShotSolution();
    public int result;
    public int missBits;
    /**
     * The seen offset from the predicted crossing, when measured (tracked video or a marked board): lateral (m, +right
     * of the shot as the shooter sees it, the check's +e1) and vertical (m, +up the projected opening). NaN when only the
     * direction is known.
     */
    public double seenLatM = Double.NaN;
    public double seenVertM = Double.NaN;
    /** The ball lot number and the session's shot count on it (ball age, S9). */
    public int ballLot;
    public int ballShotCount;
    /** The lot's first-use date as yyyymmdd (0 unknown). */
    public int ballFirstUseDate;

    public void clear() {
        inputs.reset();
        solution.clear();
        result = RESULT_NONE;
        missBits = 0;
        seenLatM = Double.NaN;
        seenVertM = Double.NaN;
        ballLot = 0;
        ballShotCount = 0;
        ballFirstUseDate = 0;
    }

    /** Fills the record from this loop's inputs and solution (the result comes later). */
    public void capture(ShotInputs in, ShotSolution s) {
        inputs.copyFrom(in);
        solution.copyFrom(s);
        result = RESULT_NONE;
        missBits = 0;
        seenLatM = Double.NaN;
        seenVertM = Double.NaN;
    }

    /** The operator's mark. */
    public void mark(int resultCode, int missDirectionBits) {
        result = resultCode;
        missBits = result == RESULT_MISS ? missDirectionBits : 0;
    }

    public void copyFrom(ShotRecord o) {
        inputs.copyFrom(o.inputs);
        solution.copyFrom(o.solution);
        result = o.result;
        missBits = o.missBits;
        seenLatM = o.seenLatM;
        seenVertM = o.seenVertM;
        ballLot = o.ballLot;
        ballShotCount = o.ballShotCount;
        ballFirstUseDate = o.ballFirstUseDate;
    }

    public void write(LogRecord r) {
        inputs.write(r);
        solution.write(r);
        r.putByte(result);
        r.putByte(missBits);
        r.putDouble(seenLatM);
        r.putDouble(seenVertM);
        r.putInt(ballLot);
        r.putInt(ballShotCount);
        r.putInt(ballFirstUseDate);
    }

    public void read(LogRecord r) {
        inputs.read(r);
        solution.read(r);
        result = r.getByte();
        missBits = r.getByte();
        seenLatM = r.getDouble();
        seenVertM = r.getDouble();
        ballLot = r.getInt();
        ballShotCount = r.getInt();
        ballFirstUseDate = r.getInt();
    }
}
