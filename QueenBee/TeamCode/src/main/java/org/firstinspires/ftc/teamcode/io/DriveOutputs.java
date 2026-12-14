package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * The four drive powers the logic asked for (ARCHITECTURE.md 6.2), in {@code Ports} motor order (CH motors 0 to 3: FL,
 * BL, FR, BR; the order of {@code drive/MecanumMath}). The only way in is a setter, and the setter is the NaN guard
 * (ARCHITECTURE.md 7.2, AUTO-SPIN C5): a NaN or infinite power is written as 0 and {@code DRIVE_NAN} latches once per
 * OpMode with the source that sent it (Pedro's own {@code CachedMotor} would keep the last power).
 */
public final class DriveOutputs {
    /** Who set the powers this loop ({@code POSE_HOLD}: a path held zero power on an untrusted pose). */
    public enum Source { NONE, STICKS, PEDRO, ASSIST, POSE_HOLD }

    public static final int FL = 0;
    public static final int BL = 1;
    public static final int FR = 2;
    public static final int BR = 3;
    public static final int WHEELS = 4;

    private static final Source[] SOURCE_VALUES = Source.values();

    private final double[] power = new double[WHEELS];
    /**
     * Zero-power behavior BRAKE (true) or FLOAT. BRAKE is the drive's behavior: no Queen Bee code sets FLOAT (a change is
     * a slow mode write, and a coasting robot after a stop or a fault is unsafe; ARCHITECTURE.md 5.6, 7.2).
     */
    public boolean brake = true;
    /** Who set the powers this loop. */
    public Source source = Source.NONE;
    private boolean nanLatched;
    private Source nanSource = Source.NONE;
    private int nanCount;
    private transient boolean nanEvent;

    /** Sets one wheel; NaN or infinite becomes 0 and is latched. */
    public void set(int wheel, double p, Source src) {
        source = src;
        if (Double.isNaN(p) || Double.isInfinite(p)) {
            power[wheel] = 0.0;
            nanCount++;
            if (!nanLatched) {
                nanLatched = true;
                nanSource = src;
                nanEvent = true;
            }
        } else {
            power[wheel] = p;
        }
    }

    /** Sets all four wheels in {@code Ports} order. */
    public void setAll(double fl, double bl, double fr, double br, Source src) {
        set(FL, fl, src);
        set(BL, bl, src);
        set(FR, fr, src);
        set(BR, br, src);
    }

    public double power(int wheel) {
        return power[wheel];
    }

    /** All four powers exactly 0, source NONE. */
    public void zero() {
        for (int i = 0; i < WHEELS; i++) {
            power[i] = 0.0;
        }
        source = Source.NONE;
    }

    /** The safe default: zero power with BRAKE. */
    public void safe() {
        zero();
        brake = true;
    }

    /** True when every power is exactly 0. */
    public boolean isZero() {
        for (int i = 0; i < WHEELS; i++) {
            if (power[i] != 0.0) {
                return false;
            }
        }
        return true;
    }

    /** {@code DRIVE_NAN} latched in this OpMode. */
    public boolean nanLatched() {
        return nanLatched;
    }

    /** The source of the first NaN in this OpMode. */
    public Source nanSource() {
        return nanSource;
    }

    /** NaN or infinite powers written as 0 in this OpMode. */
    public int nanCount() {
        return nanCount;
    }

    /** True once, on the loop the latch was first set (the caller logs one {@code DRIVE_NAN} line). */
    public boolean takeNanEvent() {
        boolean e = nanEvent;
        nanEvent = false;
        return e;
    }

    /** A new OpMode: the latch clears. */
    public void resetOpMode() {
        nanLatched = false;
        nanSource = Source.NONE;
        nanCount = 0;
        nanEvent = false;
        zero();
    }

    public void write(LogRecord r) {
        r.putDoubles(power, WHEELS);
        r.putBool(brake);
        r.putEnum(source);
        r.putBool(nanLatched);
        r.putEnum(nanSource);
        r.putInt(nanCount);
    }

    /** Reads the logged powers exactly as written (replay bypasses the guard: the logged values are already guarded). */
    public void read(LogRecord r) {
        r.getDoubles(power, WHEELS);
        brake = r.getBool();
        source = orNone(r.getEnum(SOURCE_VALUES));
        nanLatched = r.getBool();
        nanSource = orNone(r.getEnum(SOURCE_VALUES));
        nanCount = r.getInt();
    }

    private static Source orNone(Source s) {
        return s == null ? Source.NONE : s;
    }
}
