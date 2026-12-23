package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.HiveModel;

/**
 * The shot sim scenarios (TEST-PLAN.md 6.10; M4-PLAN.md 6): spots and counts for the still grid, the moving grid, and
 * the nightly mismatch run, with a small PR set and the full nightly set chosen by {@code qb.simSet}.
 * <ul>
 * <li>{@code shots-still-grid}: the field-reachable spots ({@link #FIELD_SPOTS}): ranges 1.0 to 2.0 m in 0.25 m steps
 * and bearings -45 to +45 deg in 15 deg steps off the CELL's axis, kept only where the turret axis sits on the field
 * (half the robot's width from every wall), the turret need spread over -60..+60 deg, both pieces; nightly 200 shots
 * per piece (TEST-PLAN.md 6.10), PR 36.</li>
 * <li>{@code shots-moving-grid}: the same spots moving at {@link #CAP_SHARE} of the starting caps (TEST-PLAN.md 6.10:
 * 0.5 m/s and 60 deg/s): across the line of sight at 0.9 x {@code SOTM_MAX_SPEED_MPS}, along it at 0.9 x
 * {@code SOTM_MAX_RADIAL_MPS}, and turning at 0.9 x {@code SOTM_MAX_YAW_DEG_PER_S}. Exactly at a cap the sensor noise
 * refuses about half the shots ({@code TOO_FAST}, {@code TURNING_TOO_FAST}), and along the line 0.5 m/s is over the
 * radial cap, so it could never fire (M4 review); nightly 200 per piece, PR 24.</li>
 * <li>{@code shots-mismatch}: the still grid in the {@link ShotTruthWorld.Kind#MISMATCH} world (nightly report).</li>
 * </ul>
 */
public final class ShotScenarios {
    private static final ShotParams SHIPPED = new ShotParams();
    private ShotScenarios() {
    }

    /**
     * The designed grid (TEST-PLAN.md 6.10: 1.0 to 3.5 m, bearings -30, 0, +30 deg). M4 INTEGRATE found most of it off
     * the field: our up CELL faces a wall about 1.4 m away (the HIVE pivot at mid-field, {@code HIVE_AIM_OUT_M} out), so
     * every release point past about 1.2 m straight out is outside the field and the gate refuses it
     * ({@code OUTSIDE_ENVELOPE}, correctly). The still and moving grids use {@link #FIELD_SPOTS} instead; these arrays stay
     * for the reports that sweep range without the field (docs/m4/M4-REPORT.md).
     */
    public static final double[] RANGES_M = {1.0, 1.5, 2.0, 2.5, 3.0, 3.5};
    public static final double[] BEARINGS_DEG = {-30.0, 0.0, 30.0};
    /** The field-reachable grid's candidate ranges (m) and bearings (deg). */
    private static final double[] FIELD_RANGES_M = {1.0, 1.25, 1.5, 1.75, 2.0};
    /**
     * Bearings stop at 45 deg: at 60 deg the solver finds no clear aperture through the tilted opening
     * ({@code NO_SOLUTION}), although the truth's CELL still catches some of those balls (the oracle makes them).
     */
    private static final double[] FIELD_BEARINGS_DEG = {-45.0, -30.0, -15.0, 0.0, 15.0, 30.0, 45.0};
    /** The reachable {range m, bearing deg} spots, range-major (see the class comment). */
    public static final double[][] FIELD_SPOTS = fieldSpots();
    public static final double[] TURRET_NEED_DEG = {-60.0, -20.0, 20.0, 60.0};
    /** The moving grid's share of each starting cap (inside the caps, so the noise does not decide). */
    public static final double CAP_SHARE = 0.9;
    public static final double MOVING_SPEED_MPS = CAP_SHARE * SHIPPED.sotmMaxSpeedMps;
    public static final double MOVING_RADIAL_MPS = CAP_SHARE * SHIPPED.sotmMaxRadialMps;
    public static final double MOVING_YAW_DEG_S = CAP_SHARE * 60.0;

    public static boolean nightly() {
        return "nightly".equals(System.getProperty("qb.simSet", "pr"));
    }

    /** Shots per piece for the still grid: 200 nightly, the given PR count otherwise. */
    public static int stillPerPiece(int prCount) {
        return nightly() ? 200 : prCount;
    }

    /** Fills {@code spot} for still shot {@code i} of a piece (cycles the field spots, then the turret need). */
    public static ShotRig.Spot still(int i, int piece, ShotRig.Spot spot) {
        int n = FIELD_SPOTS.length;
        double r = FIELD_SPOTS[i % n][0];
        double b = FIELD_SPOTS[i % n][1];
        double t = TURRET_NEED_DEG[(i / n + i) % TURRET_NEED_DEG.length];
        return spot.set(r, StrictMath.toRadians(b), StrictMath.toRadians(t), piece);
    }

    /** The candidate spots whose turret axis is on the field with half the robot's width to spare (either tilt). */
    private static double[][] fieldSpots() {
        CellContact.Cell cell = ShotRig.fieldCell(HiveModel.FIT_AUD_UP);
        double out = StrictMath.atan2(cell.ny, cell.nx);
        double m = 0.5 * QbConfig.Size.PLAY_WIDTH_M;
        double hi = FieldConfig.FIELD_SIZE_M - m;
        double[][] tmp = new double[FIELD_RANGES_M.length * FIELD_BEARINGS_DEG.length][];
        int k = 0;
        for (double r : FIELD_RANGES_M) {
            for (double b : FIELD_BEARINGS_DEG) {
                double a = out + StrictMath.toRadians(b);
                double x = cell.aimX + r * StrictMath.cos(a);
                double y = cell.aimY + r * StrictMath.sin(a);
                if (x >= m && x <= hi && y >= m && y <= hi) {
                    tmp[k++] = new double[] {r, b};
                }
            }
        }
        double[][] spots = new double[k][];
        System.arraycopy(tmp, 0, spots, 0, k);
        return spots;
    }

    /**
     * Fills {@code spot} for moving shot {@code i}: the motion cycles across the line of sight (both ways), along it
     * (toward, away), and a yaw (both ways), each inside its cap ({@link #CAP_SHARE}).
     */
    public static ShotRig.Spot moving(ShotRig rig, int i, int piece, ShotRig.Spot spot) {
        still(i, piece, spot);
        int mode = (i / 3) % 6;
        double a = rig.outwardAngleRad() + spot.bearingRad;     // from the aim point out to the robot
        double ax = StrictMath.cos(a);
        double ay = StrictMath.sin(a);
        double v = MOVING_SPEED_MPS;
        double vr = MOVING_RADIAL_MPS;
        switch (mode) {
            case 0:
                return spot.moving(-ay * v, ax * v, 0);
            case 1:
                return spot.moving(ay * v, -ax * v, 0);
            case 2:
                return spot.moving(-ax * vr, -ay * vr, 0);
            case 3:
                return spot.moving(ax * vr, ay * vr, 0);
            case 4:
                return spot.moving(0, 0, StrictMath.toRadians(MOVING_YAW_DEG_S));
            default:
                return spot.moving(0, 0, -StrictMath.toRadians(MOVING_YAW_DEG_S));
        }
    }

    /** Runs {@code perPiece} still shots of each piece and returns the table. */
    public static ShotMonteCarlo runStill(String name, ShotRig rig, ShotPolicy policy, int perPiece) {
        ShotMonteCarlo mc = new ShotMonteCarlo(name);
        ShotRig.Spot spot = new ShotRig.Spot();
        ShotRig.ShotRecord rec = new ShotRig.ShotRecord();
        for (int p = 0; p < 2; p++) {
            for (int i = 0; i < perPiece; i++) {
                rig.shoot(policy, still(i, p, spot), rec);
                mc.add(rec);
            }
        }
        return mc;
    }

    /** Runs {@code perPiece} moving shots of each piece and returns the table. */
    public static ShotMonteCarlo runMoving(String name, ShotRig rig, ShotPolicy policy, int perPiece) {
        ShotMonteCarlo mc = new ShotMonteCarlo(name);
        ShotRig.Spot spot = new ShotRig.Spot();
        ShotRig.ShotRecord rec = new ShotRig.ShotRecord();
        for (int p = 0; p < 2; p++) {
            for (int i = 0; i < perPiece; i++) {
                rig.shoot(policy, moving(rig, i, p, spot), rec);
                mc.add(rec);
            }
        }
        return mc;
    }

    /**
     * The robot's solver policy (CORE phase B adds {@code sim.shot.SolverPolicy} with a public constructor taking the
     * rig; G17). Reached by name so this package compiles before it exists; returns null when absent.
     */
    public static ShotPolicy solverPolicy(ShotRig rig) {
        try {
            Class<?> c = Class.forName("org.firstinspires.ftc.teamcode.sim.shot.SolverPolicy");
            try {
                return (ShotPolicy) c.getConstructor(ShotRig.class).newInstance(rig);
            } catch (NoSuchMethodException e) {
                return (ShotPolicy) c.getConstructor().newInstance();
            }
        } catch (ClassNotFoundException e) {
            return null;
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("SolverPolicy could not be built", e);
        }
    }
}
