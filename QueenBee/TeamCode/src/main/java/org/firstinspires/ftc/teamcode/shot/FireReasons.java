package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * The fire gate's record for one loop (SHOT-PHYSICS.md 12.2 to 12.4; written by {@code FireGate}, logged every loop):
 * the set of blocking {@link FireReason}s as a bit set, each reason's sub-reason, the first reason (the one the Driver
 * Station shows), the mode, and the confidence terms. Preallocated; {@link #clear} and {@link #block} allocate nothing.
 * <p>
 * Sub-reasons are the {@code SUB_*} codes below; for {@link FireReason#NO_SOLUTION} the sub-reason is the first
 * {@link NoShotReason} bit. The confidence is {@code 100 cbrt(pMake qFix qPose)} when no hard gate blocks, else 0
 * (a geometric mean: any zero blocks).
 */
public final class FireReasons {
    public static final int SUB_NONE = 0;
    /** UNCALIBRATED: calibration stage under C2. */
    public static final int SUB_STAGE = 1;
    /** UNCALIBRATED: the F2 lob bench gate is not recorded. */
    public static final int SUB_LOB_BENCH = 2;
    /** UNCALIBRATED: the FLOWER ring depth is unmeasured. */
    public static final int SUB_RING_DEPTH = 3;
    /** NO_RECENT_FIX: only an untrusted pose and no camera-relative aim (G23). */
    public static final int SUB_POSE_UNTRUSTED = 4;
    /** NO_BALL_STAGED: an untyped ball whose two piece checks do not both pass. */
    public static final int SUB_TYPE_UNKNOWN = 5;
    /** RULE_LOCK: a NECTAR arc near a FLOWER axis before the unlock (G410). */
    public static final int SUB_FLOWER_PATH_CONFLICT = 6;
    /** RULE_LOCK: the lob before the G410 unlock. */
    public static final int SUB_G410_LOB = 7;
    /** RULE_LOCK: not our up CELL (G417). */
    public static final int SUB_G417 = 8;
    /** RULE_LOCK: the G403 window. */
    public static final int SUB_G403 = 9;
    /** RULE_LOCK: the G404 window. */
    public static final int SUB_G404 = 10;
    /** A sensor-fed term is older than its limit. */
    public static final int SUB_STALE = 11;
    /** A sensor-fed term is missing (never read, or non-finite and cleared by ShotInputs.validate). */
    public static final int SUB_MISSING = 12;
    /** A source reports a fault. */
    public static final int SUB_FAULT = 13;
    /** HOOD_OFF_TARGET: the stall-release flag is set. */
    public static final int SUB_STALL_RELEASE = 14;
    /** TURRET_OFF_TARGET: the needed turret rate is over its limit. */
    public static final int SUB_TURRET_RATE = 15;
    /** TILTED: LOCALIZATION.md's TILT_UNKNOWN. */
    public static final int SUB_TILT_UNKNOWN = 16;
    /** ROCKING: an empty or short rate history while the IMU is read every loop. */
    public static final int SUB_SHORT_HISTORY = 17;
    /** TOO_FAST: the radial speed limit. */
    public static final int SUB_RADIAL = 18;
    /** A gate or lift state not yet supplied (M5 sources, G4). */
    public static final int SUB_UNKNOWN_STATE = 19;
    /** OUTSIDE_ENVELOPE: the release point is outside the field. */
    public static final int SUB_RELEASE_OUTSIDE = 20;
    /** HIVE_TIPPING: a tag on a moving CELL (camera-relative aim). */
    public static final int SUB_TAG_ON_MOVING_CELL = 21;
    /** RULE_LOCK: a lob whose head is not our own NECTAR (POLLEN, an opponent NECTAR, or untyped; 7.5). */
    public static final int SUB_LOB_PIECE = 22;

    /** Blocking reasons, bit {@code FireReason.code}. */
    public long blocking;
    /** The first blocking reason's code (lowest code), or -1. */
    public int firstCode = -1;
    /** Per reason code: its sub-reason (0 when not blocking). */
    public final int[] sub = new int[FireReason.COUNT];
    /** The mode the gate evaluated ({@code FireMode.code}), or -1. */
    public int modeCode = -1;
    /** The gate permits a shot this loop. */
    public boolean permit;
    /** The confidence terms (12.2) and the threshold used. */
    public double pMake;
    public double qFix;
    public double qPose;
    public double confidence;
    public double minP;
    /** Loops in a row the AUTO_SCORE thresholds held (the 2-loop rule). */
    public int loopsOk;
    /** A volley is open (the keep threshold applies). */
    public boolean inVolley;

    /** Empties the record for a new loop (keeps nothing). */
    public void clear() {
        blocking = 0L;
        firstCode = -1;
        for (int i = 0; i < sub.length; i++) {
            sub[i] = 0;
        }
        modeCode = -1;
        permit = false;
        pMake = 0.0;
        qFix = 0.0;
        qPose = 0.0;
        confidence = 0.0;
        minP = 0.0;
        loopsOk = 0;
        inVolley = false;
    }

    /** Adds a blocking reason with its sub-reason (the first sub-reason set for a reason is kept). */
    public void block(FireReason r, int subReason) {
        if ((blocking & r.bit()) == 0L) {
            blocking |= r.bit();
            sub[r.code] = subReason;
        }
        if (firstCode < 0 || r.code < firstCode) {
            firstCode = r.code;
        }
    }

    /** Adds a blocking reason with no sub-reason. */
    public void block(FireReason r) {
        block(r, SUB_NONE);
    }

    /** Clears exactly one reason (an override names the one reason it clears; SHOT-PHYSICS.md 12.3). */
    public void clearReason(FireReason r) {
        if ((blocking & r.bit()) == 0L) {
            return;
        }
        blocking &= ~r.bit();
        sub[r.code] = 0;
        firstCode = blocking == 0L ? -1 : Long.numberOfTrailingZeros(blocking);
    }

    public boolean isBlocked(FireReason r) {
        return (blocking & r.bit()) != 0L;
    }

    /** True when nothing blocks. */
    public boolean none() {
        return blocking == 0L;
    }

    /** The number of blocking reasons. */
    public int count() {
        return Long.bitCount(blocking);
    }

    /** The first blocking reason, or null. */
    public FireReason first() {
        return FireReason.of(firstCode);
    }

    /** The sub-reason of a reason (0 when it does not block). */
    public int subOf(FireReason r) {
        return sub[r.code];
    }

    /** Copies another record into this one. */
    public void copyFrom(FireReasons o) {
        blocking = o.blocking;
        firstCode = o.firstCode;
        System.arraycopy(o.sub, 0, sub, 0, sub.length);
        modeCode = o.modeCode;
        permit = o.permit;
        pMake = o.pMake;
        qFix = o.qFix;
        qPose = o.qPose;
        confidence = o.confidence;
        minP = o.minP;
        loopsOk = o.loopsOk;
        inVolley = o.inVolley;
    }

    /**
     * Writes the record (about 40 bytes plus 4 per blocking reason): the bit set, then the sub-reason of each blocking
     * reason in code order, then the scalars.
     */
    public void write(LogRecord r) {
        r.putLong(blocking);
        for (int i = 0; i < FireReason.COUNT; i++) {
            if ((blocking & (1L << i)) != 0L) {
                r.putInt(sub[i]);
            }
        }
        r.putInt(firstCode);
        r.putInt(modeCode);
        r.putBool(permit);
        r.putBool(inVolley);
        r.putInt(loopsOk);
        r.putInt(Float.floatToRawIntBits((float) pMake));
        r.putInt(Float.floatToRawIntBits((float) qFix));
        r.putInt(Float.floatToRawIntBits((float) qPose));
        r.putInt(Float.floatToRawIntBits((float) confidence));
        r.putInt(Float.floatToRawIntBits((float) minP));
    }

    /** Reads what {@link #write} wrote (the probabilities and confidence come back float-rounded). */
    public void read(LogRecord r) {
        blocking = r.getLong();
        for (int i = 0; i < FireReason.COUNT; i++) {
            sub[i] = (blocking & (1L << i)) != 0L ? r.getInt() : 0;
        }
        firstCode = r.getInt();
        modeCode = r.getInt();
        permit = r.getBool();
        inVolley = r.getBool();
        loopsOk = r.getInt();
        pMake = Float.intBitsToFloat(r.getInt());
        qFix = Float.intBitsToFloat(r.getInt());
        qPose = Float.intBitsToFloat(r.getInt());
        confidence = Float.intBitsToFloat(r.getInt());
        minP = Float.intBitsToFloat(r.getInt());
    }
}
