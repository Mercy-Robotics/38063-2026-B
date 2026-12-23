package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * Shared shot fixtures on the committed tunables. The surfaces are built once per test JVM; the coarse grid is for fast
 * tests.
 */
public final class ShotFixtures {
    public static final double BUILD_STEP_S = 0.002;
    public static final double CHECK_STEP_S = 0.005;

    private static final double DEG = Math.PI / 180.0;

    private static ShotParams params;
    private static ShotSurface hivePollen;
    private static ShotSurface hiveNectar;
    private static ShotSurface lobNectar;
    private static ShotSurface coarsePollen;
    private static ShotSurface coarseNectar;

    private ShotFixtures() {
    }

    /** Shared: never modify it; take {@link #freshParams} to change values. */
    public static synchronized ShotParams params() {
        if (params == null) {
            params = ShotParams.defaults();
        }
        return params;
    }

    public static ShotParams freshParams() {
        return ShotParams.defaults();
    }

    public static BallSpec pollen() {
        return BallSpec.of(BallType.POLLEN, params());
    }

    public static BallSpec nectar() {
        return BallSpec.of(BallType.OWN_NECTAR, params());
    }

    public static BallSpec ball(int piece) {
        return piece == ShotParams.NECTAR ? nectar() : pollen();
    }

    public static AirSpec air() {
        return AirSpec.of(params());
    }

    public static LaunchModel launch() {
        return new LaunchModel(params(), pollen(), nectar());
    }

    public static double spinRatio(int piece) {
        return launch().spinRatio0(piece);
    }

    /** A coarse grid with the HIVE grid's bounds. */
    public static SurfaceGrid coarseGrid() {
        return new SurfaceGrid(0.60, 0.20, 20, 0.70, 0.25, 3, 15 * DEG, 5 * DEG, 15, 2.0, 0.05, 181);
    }

    public static synchronized ShotSurface hive(int piece) {
        if (piece == ShotParams.NECTAR) {
            if (hiveNectar == null) {
                hiveNectar = build(piece, SurfaceGrid.hive());
            }
            return hiveNectar;
        }
        if (hivePollen == null) {
            hivePollen = build(piece, SurfaceGrid.hive());
        }
        return hivePollen;
    }

    public static synchronized ShotSurface lob() {
        if (lobNectar == null) {
            lobNectar = build(ShotParams.NECTAR, SurfaceGrid.lob());
        }
        return lobNectar;
    }

    public static synchronized ShotSurface coarse(int piece) {
        if (piece == ShotParams.NECTAR) {
            if (coarseNectar == null) {
                coarseNectar = build(piece, coarseGrid());
            }
            return coarseNectar;
        }
        if (coarsePollen == null) {
            coarsePollen = build(piece, coarseGrid());
        }
        return coarsePollen;
    }

    public static ShotSurface build(int piece, SurfaceGrid grid) {
        return ShotSurfaceBuilder.build(piece, ball(piece), air(), spinRatio(piece), grid, BUILD_STEP_S);
    }

    /**
     * The height (m) where a ball launched from the origin with the surface's backspin crosses x = {@code rangeM}; NaN
     * if it never does.
     */
    public static double heightAtRange(ShotSurface s, double thetaRad, double vMps, double rangeM, double stepS) {
        FlightModel f = new FlightModel(s.ball(), s.air(), stepS, 2000);
        f.setStopBelowFloor(false);
        double c = StrictMath.cos(thetaRad);
        double sn = StrictMath.sin(thetaRad);
        double w = s.spinRatio() * vMps / s.ball().radiusM;
        f.setLaunch(0, 0, 0, vMps * c, 0, vMps * sn, 0, -w, 0);
        Crossing out = new Crossing();
        if (!f.runToPlane(rangeM, 0, 0, -1, 0, 0, 5.0, out)) {
            return Double.NaN;
        }
        return out.z;
    }
}
