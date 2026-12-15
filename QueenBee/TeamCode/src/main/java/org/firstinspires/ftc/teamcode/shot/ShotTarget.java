package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.math.Vec3;

/**
 * What the shot aims at (SHOT-PHYSICS.md 7.1, 7.5, 19), filled in place by {@code HiveModel.target} or
 * {@code FlowerTarget}: the aim point and the opening's plane axes, then either the CELL opening polygon (at most
 * {@link #MAX_POLY} points, in (width, height above the lip) meters of the plane) or the FLOWER cylinder (radius, top z,
 * depth), the obstacles as capsules (at most {@link #MAX_OBSTACLES}), and the limits the make check reads. Preallocated;
 * {@link #copyFrom} serves the feed-window latch (9.3). Field frame F, SI.
 */
public final class ShotTarget {
    public static final int KIND_NONE = 0;
    public static final int KIND_HIVE_CELL = 1;
    public static final int KIND_FLOWER_TOP = 2;
    /** Opening polygon points (the CELL pentagon). */
    public static final int MAX_POLY = 5;
    /** Obstacle capsules (the HIVE frame legs; G7). */
    public static final int MAX_OBSTACLES = 8;

    /** False when there is no target (none armed, mid-tip: SHOT-PHYSICS.md 7.4). */
    public boolean valid;
    /** {@link #KIND_HIVE_CELL} or {@link #KIND_FLOWER_TOP}. */
    public int kind;
    /** Which CELL or FLOWER (an id the caller defines; {@code loc.setGoalCell} follows it). */
    public int id = -1;
    /** The aim point C, field frame (m). */
    public final Vec3 aim = new Vec3();
    /** The opening plane's outward unit normal (the ball enters against it); +z for the FLOWER top. */
    public final Vec3 normal = new Vec3();
    /** Unit axes in the plane: width (lateral) and height (up the plane). */
    public final Vec3 widthAxis = new Vec3();
    public final Vec3 heightAxis = new Vec3();
    /** The lip point: the polygon's (0, 0) in the plane (field frame, m). */
    public final Vec3 origin = new Vec3();
    /** Polygon points in plane coordinates (m): width and height above the lip, counter-clockwise. */
    public final double[] polyW = new double[MAX_POLY];
    public final double[] polyH = new double[MAX_POLY];
    public int polyCount;
    /** FLOWER cylinder: inner radius, top-face z, and depth below the top face (0 = thin edge, the placeholder). */
    public double ringRadiusM;
    public double ringTopZM;
    public double ringDepthM;
    /** The backstop height above the ring top (m), for the lob's long-ball catch. */
    public double backstopHeightM;
    /** Obstacles: capsules from A to B with a radius (m). */
    public final double[] obsAx = new double[MAX_OBSTACLES];
    public final double[] obsAy = new double[MAX_OBSTACLES];
    public final double[] obsAz = new double[MAX_OBSTACLES];
    public final double[] obsBx = new double[MAX_OBSTACLES];
    public final double[] obsBy = new double[MAX_OBSTACLES];
    public final double[] obsBz = new double[MAX_OBSTACLES];
    public final double[] obsRadius = new double[MAX_OBSTACLES];
    public int obstacleCount;
    /** Largest angle between the ball's horizontal travel and the inward normal (rad). */
    public double approachLimitRad;
    /** Descent window, entry angle floor, and arrival speed ceiling of the make check (7.2). */
    public double descentMinRad;
    public double descentMaxRad;
    public double betaMinRad;
    public double arriveMaxMps;

    /** No target. */
    public void clear() {
        valid = false;
        kind = KIND_NONE;
        id = -1;
        aim.zero();
        normal.zero();
        widthAxis.zero();
        heightAxis.zero();
        origin.zero();
        for (int i = 0; i < MAX_POLY; i++) {
            polyW[i] = 0.0;
            polyH[i] = 0.0;
        }
        polyCount = 0;
        ringRadiusM = 0.0;
        ringTopZM = 0.0;
        ringDepthM = 0.0;
        backstopHeightM = 0.0;
        for (int i = 0; i < MAX_OBSTACLES; i++) {
            obsAx[i] = 0.0;
            obsAy[i] = 0.0;
            obsAz[i] = 0.0;
            obsBx[i] = 0.0;
            obsBy[i] = 0.0;
            obsBz[i] = 0.0;
            obsRadius[i] = 0.0;
        }
        obstacleCount = 0;
        approachLimitRad = 0.0;
        descentMinRad = 0.0;
        descentMaxRad = 0.0;
        betaMinRad = 0.0;
        arriveMaxMps = 0.0;
    }

    /** Appends a polygon point; false when full. */
    public boolean addPolyPoint(double w, double h) {
        if (polyCount >= MAX_POLY) {
            return false;
        }
        polyW[polyCount] = w;
        polyH[polyCount] = h;
        polyCount++;
        return true;
    }

    /** Appends an obstacle capsule; false when full. */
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

    /** Copies every field of {@code o} (the feed-window latch). */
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
        backstopHeightM = o.backstopHeightM;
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

    /** True when {@code o} is the same target (kind and id), for the cold-start rule on a target change (9.5). */
    public boolean sameTargetAs(ShotTarget o) {
        return valid == o.valid && kind == o.kind && id == o.id;
    }
}
