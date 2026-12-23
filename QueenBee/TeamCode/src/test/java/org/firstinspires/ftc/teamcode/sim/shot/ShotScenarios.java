package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.HiveModel;

/** Spots and counts for the still and moving grids; {@code qb.simSet} picks the small or the nightly set. */
public final class ShotScenarios {
    private static final ShotParams SHIPPED = new ShotParams();

    private ShotScenarios() {
    }

    /** Candidate ranges (m) and bearings (deg) of {@link #FIELD_SPOTS}. */
    private static final double[] FIELD_RANGES_M = {1.0, 1.25, 1.5, 1.75, 2.0};
    /** Past 45 deg the solver finds no clear aperture through the tilted opening. */
    private static final double[] FIELD_BEARINGS_DEG = {-45.0, -30.0, -15.0, 0.0, 15.0, 30.0, 45.0};
    /** The reachable {range m, bearing deg} spots, range-major. */
    public static final double[][] FIELD_SPOTS = fieldSpots();
    public static final double[] TURRET_NEED_DEG = {-60.0, -20.0, 20.0, 60.0};
    /** The moving grid's share of each starting cap: at a cap the sensor noise would decide. */
    public static final double CAP_SHARE = 0.9;
    public static final double MOVING_SPEED_MPS = CAP_SHARE * SHIPPED.sotmMaxSpeedMps;
    public static final double MOVING_RADIAL_MPS = CAP_SHARE * SHIPPED.sotmMaxRadialMps;
    public static final double MOVING_YAW_DEG_S = CAP_SHARE * 60.0;

    public static boolean nightly() {
        return "nightly".equals(System.getProperty("qb.simSet", "pr"));
    }

    /** 200 nightly, else the given count. */
    public static int stillPerPiece(int prCount) {
        return nightly() ? 200 : prCount;
    }

    /** Cycles the field spots, then the turret need. */
    public static ShotRig.Spot still(int i, int piece, ShotRig.Spot spot) {
        int n = FIELD_SPOTS.length;
        double r = FIELD_SPOTS[i % n][0];
        double b = FIELD_SPOTS[i % n][1];
        double t = TURRET_NEED_DEG[(i / n + i) % TURRET_NEED_DEG.length];
        return spot.set(r, StrictMath.toRadians(b), StrictMath.toRadians(t), piece);
    }

    /** The turret axis on the field with half the robot's width to spare, for either tilt. */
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

    /** Cycles motion across the line of sight, along it, and a yaw, both ways each. */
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
}
