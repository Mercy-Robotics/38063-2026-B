package org.firstinspires.ftc.teamcode.io;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * The four drive powers the logic asked for, in {@code Ports} order (CH motors 0 to 3). The setter is the NaN guard: a NaN
 * or infinite power is written as 0, and the first one latches with the source that sent it.
 */
public final class DriveOutputs implements LogFields {
    /** Who set the powers ({@code POSE_HOLD}: a path held at zero power on an untrusted pose). */
    public enum Source { NONE, STICKS, PEDRO, ASSIST, POSE_HOLD }

    public static final int FL = 0;
    public static final int BL = 1;
    public static final int FR = 2;
    public static final int BR = 3;
    public static final int WHEELS = 4;

    private static final Source[] SOURCE_VALUES = Source.values();

    private final double[] power = new double[WHEELS];
    /** Always true: FLOAT costs a slow mode write, and a coasting robot after a stop or a fault is unsafe. */
    public boolean brake = true;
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

    public void setAll(double fl, double bl, double fr, double br, Source src) {
        set(FL, fl, src);
        set(BL, bl, src);
        set(FR, fr, src);
        set(BR, br, src);
    }

    public double power(int wheel) {
        return power[wheel];
    }

    public void zero() {
        Arrays.fill(power, 0.0);
        source = Source.NONE;
    }

    /** The safe default: zero power with BRAKE. */
    public void safe() {
        zero();
        brake = true;
    }

    public boolean isZero() {
        for (int i = 0; i < WHEELS; i++) {
            if (power[i] != 0.0) {
                return false;
            }
        }
        return true;
    }

    public boolean nanLatched() {
        return nanLatched;
    }

    /** The source of the first NaN in this OpMode. */
    public Source nanSource() {
        return nanSource;
    }

    public int nanCount() {
        return nanCount;
    }

    /** True once, on the loop the latch was first set. */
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

    @Override
    public void write(LogRecord r) {
        r.putDoubles(power, WHEELS);
        r.putBool(brake);
        r.putEnum(source);
        r.putBool(nanLatched);
        r.putEnum(nanSource);
        r.putInt(nanCount);
    }

    @Override
    public void read(LogRecord r) {
        r.getDoubles(power, WHEELS);
        brake = r.getBool();
        source = r.getEnum(SOURCE_VALUES, Source.NONE);
        nanLatched = r.getBool();
        nanSource = r.getEnum(SOURCE_VALUES, Source.NONE);
        nanCount = r.getInt();
    }
}
