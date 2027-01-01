package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The fire gate's record for one loop: the blocking reasons with their sub-reasons, and the confidence terms. */
public final class FireReasons {
    public static final int SUB_NONE = 0;
    /** UNCALIBRATED: calibration stage under C2. */
    public static final int SUB_STAGE = 1;
    /** UNCALIBRATED: the lob bench test has not passed. */
    public static final int SUB_LOB_BENCH = 2;
    /** UNCALIBRATED: the FLOWER ring depth is unmeasured. */
    public static final int SUB_RING_DEPTH = 3;
    /** NO_RECENT_FIX: an untrusted pose and no camera aim. */
    public static final int SUB_POSE_UNTRUSTED = 4;
    /** NO_BALL_STAGED: an untyped ball whose two piece checks do not both pass. */
    public static final int SUB_TYPE_UNKNOWN = 5;
    /** RULE_LOCK: a NECTAR arc near a FLOWER axis before the G410 unlock. */
    public static final int SUB_FLOWER_PATH_CONFLICT = 6;
    /** RULE_LOCK: the lob before the G410 unlock. */
    public static final int SUB_G410_LOB = 7;
    /** RULE_LOCK: not our up CELL (G417). */
    public static final int SUB_G417 = 8;
    public static final int SUB_G403 = 9;
    public static final int SUB_G404 = 10;
    /** The reading is older than its limit. */
    public static final int SUB_STALE = 11;
    /** Never read, or non-finite. */
    public static final int SUB_MISSING = 12;
    public static final int SUB_FAULT = 13;
    /** HOOD_OFF_TARGET: the stall-release flag is set. */
    public static final int SUB_STALL_RELEASE = 14;
    /** TURRET_OFF_TARGET: the needed turret rate is over its limit. */
    public static final int SUB_TURRET_RATE = 15;
    public static final int SUB_TILT_UNKNOWN = 16;
    /** ROCKING: a short rate history while the IMU is read every loop. */
    public static final int SUB_SHORT_HISTORY = 17;
    /** TOO_FAST: the radial speed limit. */
    public static final int SUB_RADIAL = 18;
    public static final int SUB_UNKNOWN_STATE = 19;
    /** OUTSIDE_ENVELOPE: the release point is outside the field. */
    public static final int SUB_RELEASE_OUTSIDE = 20;
    /** HIVE_TIPPING: a tag on a moving CELL (camera aim). */
    public static final int SUB_TAG_ON_MOVING_CELL = 21;
    /** RULE_LOCK: a lob whose head is not our own NECTAR. */
    public static final int SUB_LOB_PIECE = 22;
    /** HIVE_TIPPING: enough balls are in the up CELL or in the air. */
    public static final int SUB_TIP_DUE = 23;

    /** Bit {@code FireReason.code} per blocking reason. */
    public long blocking;
    /** The lowest blocking code, or -1. */
    public int firstCode = -1;
    /** Sub-reason by reason code. */
    public final int[] sub = new int[FireReason.COUNT];
    /** {@code FireMode.code}, or -1. */
    public int modeCode = -1;
    public boolean permit;
    public double pMake;
    public double qFix;
    public double qPose;
    public double confidence;
    public double minP;
    /** Loops in a row the AUTO_SCORE thresholds held. */
    public int loopsOk;
    /** A volley is open, so the lower keep threshold applies. */
    public boolean inVolley;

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

    /** The first sub-reason set for a reason is kept. */
    public void block(FireReason r, int subReason) {
        if ((blocking & r.bit()) == 0L) {
            blocking |= r.bit();
            sub[r.code] = subReason;
        }
        if (firstCode < 0 || r.code < firstCode) {
            firstCode = r.code;
        }
    }

    public void block(FireReason r) {
        block(r, SUB_NONE);
    }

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

    public boolean none() {
        return blocking == 0L;
    }

    public int count() {
        return Long.bitCount(blocking);
    }

    public FireReason first() {
        return FireReason.of(firstCode);
    }

    public int subOf(FireReason r) {
        return sub[r.code];
    }

    /** The bit set, the sub-reason of each blocking reason, then the rest. The replay log compares these bytes. */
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
}
