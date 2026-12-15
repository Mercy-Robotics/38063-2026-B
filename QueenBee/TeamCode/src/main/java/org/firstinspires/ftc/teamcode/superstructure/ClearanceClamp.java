package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.generated.ClearanceMap;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The two-way clamps over the generated {@link ClearanceMap} (ARCHITECTURE.md 10.5; M5-PLAN.md 4.1). Every loop, after
 * the machines and {@link Interlocks}, the superstructure passes each mechanism's wanted setpoint through a clamp that
 * reads the <b>other</b> mechanisms' measured positions:
 * <ul>
 *   <li><b>Clamp A, the lift</b> ({@link #clampLift}): walks the lift's path from the measured height toward the
 *       target, at the measured turret, hood, and shovel pose, and at the shovel's in-flight command when it differs.</li>
 *   <li><b>Clamp B, the turret, hood, and shovel</b> ({@link #clampTurret}, {@link #clampHood}, {@link #shovelAllowed}):
 *       each walks its own path at the measured lift height and at the lift's clamped command (clamp A runs first), so
 *       a lift move and a shovel move asked on the same loop never both pass.</li>
 * </ul>
 * <b>Walks:</b> one {@link ClearanceMap#allowed} look-up per grid step (the map's own step; each look-up also checks the
 * snap neighbours), at most a window of steps per loop ({@link #LIFT_WINDOW}, {@link #TURRET_WINDOW},
 * {@link #HOOD_WINDOW}); the clamp returns the farthest point it checked that passed (the target itself once it is
 * inside the window), so a mechanism advances at most one window per loop and the next loop checks the next window.
 * The first failing step stops the walk there.
 * <p>
 * <b>Fails closed:</b> a NaN or infinite measured position, or a target, returns NaN, which the caller turns into a
 * hold (no motion); a position off the map's grid is refused by the map. The visor axis has no rule since shovel v2
 * (the GATE pose is the ball gate) and is always checked at {@link #VISOR}. A move between STOW and GATE is the TO_GATE
 * swing above the front face and is checked at both ends; a move to or from SWEEP, INSERT, or DRAIN also checks the
 * SWEEP cell (the swing over the front face) [VERIFY SHOVEL-v2 against the CAD clearance grid, CG4].
 * <p>
 * Cell-check budget ({@code ClearanceOpCountTest}): {@link #checks} counts the look-ups since {@link #beginLoop}; the
 * windows keep a loop at {@link #MAX_CHECKS_PER_LOOP} or fewer (TEST-PLAN.md 6, 64 [est]). Allocation-free.
 */
public final class ClearanceClamp {
    /** The visor axis value every look-up uses (no visor rule since shovel v2). */
    public static final ClearanceMap.Visor VISOR = ClearanceMap.Visor.CLOSED;
    /** Lift grid steps walked per loop (each at up to two shovel poses). */
    public static final int LIFT_WINDOW = 8;
    /** Turret grid steps walked per loop (each at up to two lift heights). */
    public static final int TURRET_WINDOW = 6;
    /** Hood grid steps walked per loop (each at up to two lift heights). */
    public static final int HOOD_WINDOW = 4;
    /** Lift heights sampled for a shovel move (the measured height to the lift's clamped command). */
    public static final int SHOVEL_LIFT_SAMPLES = 4;
    /** The per-loop budget (TEST-PLAN.md 6: 64 cell checks or fewer [est]). */
    public static final int MAX_CHECKS_PER_LOOP = 64;

    private static final double LIFT_STEP_M = ClearanceMap.LIFT_STEP_M;
    /** The map's turret step (rad): its grid spans the two hard stops, +/-200 deg ({@code ClearanceClampTest}). */
    static final double TURRET_STEP_RAD = 2.0 * Math.abs(QbConfig.Turret.ZERO_STOP_RAD) / (ClearanceMap.TURRET_STEPS - 1);
    /** The map's hood step (rad): its grid spans the hood stops ({@code ClearanceClampTest}). */
    static final double HOOD_STEP_RAD = (QbConfig.Hood.STOP_HIGH_RAD - QbConfig.Hood.STOP_LOW_RAD)
            / (ClearanceMap.HOOD_STEPS - 1);

    private int checks;
    private int loopMax;

    /** Starts a loop's count. */
    public void beginLoop() {
        loopMax = Math.max(loopMax, checks);
        checks = 0;
    }

    /** Look-ups since {@link #beginLoop}. */
    public int checks() {
        return checks;
    }

    /** The most look-ups any finished loop used. */
    public int maxChecks() {
        return Math.max(loopMax, checks);
    }

    private boolean ok(double liftM, double turretRad, double hoodRad, ShovelPose shovel) {
        checks++;
        return shovel != null && ClearanceMap.allowed(liftM, turretRad, hoodRad, shovel.clearance(), VISOR);
    }

    private static boolean finite(double x) {
        return !Double.isNaN(x) && !Double.isInfinite(x);
    }

    /**
     * Clamp A: the lift setpoint (m) allowed this loop, walking from the measured height {@code liftNowM}; NaN = hold.
     * {@code shovelCmd} is the shovel's in-flight command (null or equal to the measured pose = no second check).
     */
    public double clampLift(double targetM, double liftNowM, double turretNowRad, double hoodNowRad,
                            ShovelPose shovelNow, ShovelPose shovelCmd) {
        if (!finite(targetM) || !finite(liftNowM) || !finite(turretNowRad) || !finite(hoodNowRad) || shovelNow == null) {
            return Double.NaN;
        }
        // The commanded shovel pose counts only while the lift stands where that pose is allowed (the shovel may be
        // on its way there). Where it is not, guardShovel holds the shovel, so the lift may move toward clearance.
        ShovelPose second = shovelCmd != null && shovelCmd != shovelNow
                && ok(liftNowM, turretNowRad, hoodNowRad, shovelCmd) ? shovelCmd : null;
        return walk(targetM, liftNowM, LIFT_STEP_M, LIFT_WINDOW, turretNowRad, hoodNowRad, shovelNow, second);
    }

    /** Clamp B: the turret setpoint (rad) allowed this loop at the measured lift and its clamped command; NaN = hold. */
    public double clampTurret(double targetRad, double turretNowRad, double liftNowM, double liftCmdM, double hoodNowRad,
                              ShovelPose shovelNow) {
        if (!finite(targetRad) || !finite(turretNowRad) || !finite(liftNowM) || !finite(hoodNowRad)
                || shovelNow == null) {
            return Double.NaN;
        }
        return walkOther(targetRad, turretNowRad, TURRET_STEP_RAD, TURRET_WINDOW, 1, liftNowM, liftCmdM, hoodNowRad,
                turretNowRad, shovelNow);
    }

    /** Clamp B: the hood setpoint (rad) allowed this loop at the measured lift and its clamped command; NaN = hold. */
    public double clampHood(double targetRad, double hoodNowRad, double liftNowM, double liftCmdM, double turretNowRad,
                            ShovelPose shovelNow) {
        if (!finite(targetRad) || !finite(hoodNowRad) || !finite(liftNowM) || !finite(turretNowRad)
                || shovelNow == null) {
            return Double.NaN;
        }
        return walkOther(targetRad, hoodNowRad, HOOD_STEP_RAD, HOOD_WINDOW, 2, liftNowM, liftCmdM, hoodNowRad,
                turretNowRad, shovelNow);
    }

    /**
     * Clamp B: true when the shovel may go from {@code now} to {@code target} at the measured turret and hood and every
     * lift height from the measured one to the lift's clamped command ({@code liftCmdM}; NaN = the lift holds).
     */
    public boolean shovelAllowed(ShovelPose target, ShovelPose now, double liftNowM, double liftCmdM,
                                 double turretNowRad, double hoodNowRad) {
        if (target == null || now == null || !finite(liftNowM) || !finite(turretNowRad) || !finite(hoodNowRad)) {
            return false;
        }
        double liftEnd = finite(liftCmdM) ? liftCmdM : liftNowM;
        boolean sweep = target.isOut() || now.isOut();
        int n = Math.abs(liftEnd - liftNowM) < 1e-9 ? 1 : SHOVEL_LIFT_SAMPLES;
        for (int i = 0; i < n; i++) {
            double l = n == 1 ? liftNowM : liftNowM + (liftEnd - liftNowM) * i / (n - 1);
            if (!ok(l, turretNowRad, hoodNowRad, target)) {
                return false;
            }
            if (sweep && target != ShovelPose.SWEEP && !ok(l, turretNowRad, hoodNowRad, ShovelPose.SWEEP)) {
                return false;
            }
        }
        return true;
    }

    /** The lift walk: each step at the measured shovel pose and, when set, the in-flight one. */
    private double walk(double target, double now, double step, int window, double turretRad,
                        double hoodRad, ShovelPose a, ShovelPose b) {
        double d = target - now;
        if (Math.abs(d) < 1e-12) {
            return target;
        }
        double dir = d > 0 ? 1.0 : -1.0;
        double best = now;
        for (int i = 1; i <= window; i++) {
            double p = now + dir * step * i;
            boolean last = dir * (target - p) <= 0.0;
            if (last) {
                p = target;
            }
            if (!ok(p, turretRad, hoodRad, a) || (b != null && !ok(p, turretRad, hoodRad, b))) {
                return best;
            }
            best = p;
            if (last) {
                return target;
            }
        }
        return best;
    }

    /** The turret or hood walk: each step at the measured lift and, when it differs, the lift's clamped command. */
    private double walkOther(double target, double now, double step, int window, int axis, double liftNowM,
                             double liftCmdM, double hoodNowRad, double turretNowRad, ShovelPose shovel) {
        double d = target - now;
        if (Math.abs(d) < 1e-12) {
            return target;
        }
        boolean twoLifts = finite(liftCmdM) && Math.abs(liftCmdM - liftNowM) > 1e-9;
        double dir = d > 0 ? 1.0 : -1.0;
        double best = now;
        for (int i = 1; i <= window; i++) {
            double p = now + dir * step * i;
            boolean last = dir * (target - p) <= 0.0;
            if (last) {
                p = target;
            }
            double t = axis == 1 ? p : turretNowRad;
            double h = axis == 2 ? p : hoodNowRad;
            if (!ok(liftNowM, t, h, shovel) || (twoLifts && !ok(liftCmdM, t, h, shovel))) {
                return best;
            }
            best = p;
            if (last) {
                return target;
            }
        }
        return best;
    }
}
