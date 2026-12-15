package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.math.Vec3;

/**
 * The drift-time lead for AUTO Mode 2 table and lane shots (SHOT-PHYSICS.md 10.1, championship S5): no vector solve,
 * but the shot still leads for the robot's motion. It aims at {@code C - v_L T}, where {@code v_L} is the launcher
 * velocity of 9.3 (Pinpoint velocity stays good without a pose fix) and {@code T} the drift time of the table shot to
 * that led point, read from the surface at the shot's fixed elevation; the wheel speed is the surface's speed for the
 * range to the led point. The led point and its drift time are found by a 3-pass fixed point (the one-pass lead from
 * the current distance grows wrong with radial speed; radial motion keeps its own lower limit, 10.3).
 * <p>
 * The drift time is the range over the launch's horizontal ground speed, {@code R / (V cos thetaG)}, not the flight
 * time: drag slows a sideways velocity exactly as it slows the horizontal one ({@code dv_h/dt = -k|v| v_h}), so the
 * extra sideways travel is {@code v_L} times the integral of {@code v_h(t)/v_h(0)}, which is {@code R / v_h(0)}. With
 * the flight time the lead overshoots by about 2 cm at 2 m and 0.5 m/s sideways (docs/m4 handoffs: a deviation from
 * 10.1's wording that keeps its 1 cm agreement).
 * <p>
 * The preset hand shot and MANUAL's preset shots are declined from S5: they stay still-only, feeding only under
 * 3 in/s and 15 deg/s (PORT-MAP.md 6.2), checked by {@link #stillEnough}. Pure Java, SI; allocation-free.
 */
public final class DriftLead {
    /** The preset shots' still limit: 3 in/s (PORT-MAP.md 6.2), in m/s. */
    public static final double STILL_MAX_SPEED_MPS = 3.0 * 0.0254;
    /** The preset shots' still limit: 15 deg/s (PORT-MAP.md 6.2), in rad/s. */
    public static final double STILL_MAX_YAW_RAD_PER_S = Math.toRadians(15.0);
    /** Fixed-point passes on the led point. */
    public static final int PASSES = 3;

    private final SurfaceSample sample = new SurfaceSample();

    /** The led aim point of the last {@link #lead} (frame F, m). */
    public final Vec3 aim = new Vec3();
    /** The table shot's ground speed, flight time, and range to the led point from the last {@link #lead}. */
    public double vgMps;
    public double tofS;
    public double rangeM;
    /** The drift time {@code R / (V cos thetaG)} the last {@link #lead} used (s). */
    public double driftS;
    /** The {@link NoShotReason} bit when the last {@link #lead} failed (0 on success). */
    public int reason;

    /**
     * Leads a fixed-elevation shot from release point {@code (px, py, pz)} with launcher velocity {@code (vLx, vLy, vLz)}
     * at target {@code (cx, cy, cz)}; false when the surface has no value for the led point (see {@link #reason}).
     */
    public boolean lead(ShotSurface surface, double px, double py, double pz, double vLx, double vLy, double vLz,
                        double cx, double cy, double cz, double thetaGRad) {
        double ax = cx;
        double ay = cy;
        double az = cz;
        reason = 0;
        double cosTheta = StrictMath.cos(thetaGRad);
        for (int pass = 0; pass < PASSES; pass++) {
            double dx = ax - px;
            double dy = ay - py;
            double r = Math.sqrt(dx * dx + dy * dy);
            if (!surface.lookup(r, az - pz, thetaGRad, sample)) {
                reason = sample.reason == 0 ? NoShotReason.OUT_OF_SURFACE : sample.reason;
                return false;
            }
            double vh = sample.vgMps * cosTheta;
            double t = vh > 1e-6 ? r / vh : sample.tofS;
            driftS = t;
            ax = cx - vLx * t;
            ay = cy - vLy * t;
            az = cz - vLz * t;
        }
        double dx = ax - px;
        double dy = ay - py;
        rangeM = Math.sqrt(dx * dx + dy * dy);
        if (!surface.lookup(rangeM, az - pz, thetaGRad, sample)) {
            reason = sample.reason == 0 ? NoShotReason.OUT_OF_SURFACE : sample.reason;
            return false;
        }
        vgMps = sample.vgMps;
        tofS = sample.tofS;
        aim.set(ax, ay, az);
        return true;
    }

    /** The preset shots' still-only rule (PORT-MAP.md 6.2): under 3 in/s and 15 deg/s, with a valid velocity. */
    public static boolean stillEnough(ShotInputs in) {
        if (!in.velocityValid) {
            return false;
        }
        double v = Math.sqrt(in.vxMps * in.vxMps + in.vyMps * in.vyMps);
        return v < STILL_MAX_SPEED_MPS && Math.abs(in.omegaRadPerS) < STILL_MAX_YAW_RAD_PER_S;
    }
}
