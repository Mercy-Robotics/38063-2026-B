package org.firstinspires.ftc.teamcode.shot;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.math.Vec3;

/** What the shot aims at, filled in place by {@code HiveModel.target} or {@link FlowerTarget}. SI units, frame F. */
public final class ShotTarget {
    public static final int KIND_NONE = 0;
    public static final int KIND_HIVE_CELL = 1;
    public static final int KIND_FLOWER_TOP = 2;
    public static final int MAX_POLY = 5;
    public static final int MAX_OBSTACLES = 8;

    /** False: none armed, or mid-tip. */
    public boolean valid;
    public int kind;
    /** Which CELL or FLOWER (the filler's own id). */
    public int id = -1;
    public final Vec3 aim = new Vec3();
    /** The opening's outward unit normal; the ball enters against it. */
    public final Vec3 normal = new Vec3();
    /** Unit axes in the plane: across, and up the opening. */
    public final Vec3 widthAxis = new Vec3();
    public final Vec3 heightAxis = new Vec3();
    /** The lip point, (0, 0) of the polygon. */
    public final Vec3 origin = new Vec3();
    /** Width and height above the lip, counter-clockwise. */
    public final double[] polyW = new double[MAX_POLY];
    public final double[] polyH = new double[MAX_POLY];
    public int polyCount;
    /** FLOWER cylinder. Depth 0 is a thin edge. */
    public double ringRadiusM;
    public double ringTopZM;
    public double ringDepthM;
    /** Capsules from A to B. */
    public final double[] obsAx = new double[MAX_OBSTACLES];
    public final double[] obsAy = new double[MAX_OBSTACLES];
    public final double[] obsAz = new double[MAX_OBSTACLES];
    public final double[] obsBx = new double[MAX_OBSTACLES];
    public final double[] obsBy = new double[MAX_OBSTACLES];
    public final double[] obsBz = new double[MAX_OBSTACLES];
    public final double[] obsRadius = new double[MAX_OBSTACLES];
    public int obstacleCount;
    /** Largest angle between the ball's horizontal travel and the inward normal. */
    public double approachLimitRad;
    /** The limits of the make check. */
    public double descentMinRad;
    public double descentMaxRad;
    public double betaMinRad;
    public double arriveMaxMps;

    public void clear() {
        valid = false;
        kind = KIND_NONE;
        id = -1;
        aim.zero();
        normal.zero();
        widthAxis.zero();
        heightAxis.zero();
        origin.zero();
        Arrays.fill(polyW, 0.0);
        Arrays.fill(polyH, 0.0);
        polyCount = 0;
        ringRadiusM = 0.0;
        ringTopZM = 0.0;
        ringDepthM = 0.0;
        Arrays.fill(obsAx, 0.0);
        Arrays.fill(obsAy, 0.0);
        Arrays.fill(obsAz, 0.0);
        Arrays.fill(obsBx, 0.0);
        Arrays.fill(obsBy, 0.0);
        Arrays.fill(obsBz, 0.0);
        Arrays.fill(obsRadius, 0.0);
        obstacleCount = 0;
        approachLimitRad = 0.0;
        descentMinRad = 0.0;
        descentMaxRad = 0.0;
        betaMinRad = 0.0;
        arriveMaxMps = 0.0;
    }

    /** False when full. */
    public boolean addPolyPoint(double w, double h) {
        if (polyCount >= MAX_POLY) {
            return false;
        }
        polyW[polyCount] = w;
        polyH[polyCount] = h;
        polyCount++;
        return true;
    }

    /** False when full. */
    public boolean addObstacle(double ax, double ay, double az, double bx, double by, double bz, double radiusM) {
        if (obstacleCount >= MAX_OBSTACLES) {
            return false;
        }
        int i = obstacleCount++;
        obsAx[i] = ax;
        obsAy[i] = ay;
        obsAz[i] = az;
        obsBx[i] = bx;
        obsBy[i] = by;
        obsBz[i] = bz;
        obsRadius[i] = radiusM;
        return true;
    }

    public void copyFrom(ShotTarget o) {
        valid = o.valid;
        kind = o.kind;
        id = o.id;
        aim.set(o.aim);
        normal.set(o.normal);
        widthAxis.set(o.widthAxis);
        heightAxis.set(o.heightAxis);
        origin.set(o.origin);
        System.arraycopy(o.polyW, 0, polyW, 0, MAX_POLY);
        System.arraycopy(o.polyH, 0, polyH, 0, MAX_POLY);
        polyCount = o.polyCount;
        ringRadiusM = o.ringRadiusM;
        ringTopZM = o.ringTopZM;
        ringDepthM = o.ringDepthM;
        System.arraycopy(o.obsAx, 0, obsAx, 0, MAX_OBSTACLES);
        System.arraycopy(o.obsAy, 0, obsAy, 0, MAX_OBSTACLES);
        System.arraycopy(o.obsAz, 0, obsAz, 0, MAX_OBSTACLES);
        System.arraycopy(o.obsBx, 0, obsBx, 0, MAX_OBSTACLES);
        System.arraycopy(o.obsBy, 0, obsBy, 0, MAX_OBSTACLES);
        System.arraycopy(o.obsBz, 0, obsBz, 0, MAX_OBSTACLES);
        System.arraycopy(o.obsRadius, 0, obsRadius, 0, MAX_OBSTACLES);
        obstacleCount = o.obstacleCount;
        approachLimitRad = o.approachLimitRad;
        descentMinRad = o.descentMinRad;
        descentMaxRad = o.descentMaxRad;
        betaMinRad = o.betaMinRad;
        arriveMaxMps = o.arriveMaxMps;
    }

    /** A HIVE CELL becomes its HIVE's other CELL, as it is when up: the mirror image about the pivot plane. */
    public void toOtherCell() {
        id ^= 1;
        aim.y = FieldConfig.FIELD_SIZE_M - aim.y;
        origin.y = FieldConfig.FIELD_SIZE_M - origin.y;
        normal.y = -normal.y;
        heightAxis.y = -heightAxis.y;
    }

    public boolean sameTargetAs(ShotTarget o) {
        return valid == o.valid && kind == o.kind && id == o.id;
    }
}
